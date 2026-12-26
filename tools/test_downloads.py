"""Offline controls for the pinned public input downloader."""
import hashlib
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from urllib.error import HTTPError

import compatibility

URL = "https://github.com/pzfreo/partup/blob/" + "a" * 40 + "/design.part"


def unavailable():
    return HTTPError(URL, 503, "Backend.max_conn reached", {}, io.BytesIO())


@patch("compatibility.time.sleep")
@patch("compatibility.urllib.request.urlopen")
class DownloadTests(unittest.TestCase):
    def test_recovers_after_three_busy_responses(self, request, sleep):
        request.side_effect = [unavailable(), unavailable(), unavailable(), io.BytesIO(b"ok")]
        self.assertEqual(compatibility.fetch(URL), b"ok")
        self.assertEqual(request.call_count, 4)
        self.assertEqual(sleep.call_count, 3)
        for delay, call in zip([1, 2, 4], sleep.call_args_list):
            self.assertTrue(delay <= call.args[0] <= delay * 1.5)

    def test_respects_retry_after(self, request, sleep):
        busy = HTTPError(URL, 429, "Busy", {"Retry-After": "15"}, io.BytesIO())
        request.side_effect = [busy, io.BytesIO(b"ok")]
        self.assertEqual(compatibility.fetch(URL), b"ok")
        sleep.assert_called_once_with(15)

    def test_missing_input_fails_immediately(self, request, sleep):
        request.side_effect = HTTPError(URL, 404, "Missing", {}, io.BytesIO())
        with self.assertRaises(HTTPError):
            compatibility.fetch(URL)
        sleep.assert_not_called()

    def test_exhaustion_fails(self, request, sleep):
        request.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            compatibility.fetch(URL)
        self.assertEqual(request.call_count, 7)
        self.assertEqual(sleep.call_count, 6)

    def test_integrity_still_required_after_retry(self, request, sleep):
        request.side_effect = [unavailable(), io.BytesIO(b"wrong")]
        with TemporaryDirectory() as directory:
            with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                compatibility.stage_input((0, ("verified", "0" * 64, URL)), Path(directory), None)
            self.assertEqual(list(Path(directory).iterdir()), [])
        self.assertEqual(request.call_count, 2)

    def test_cache_populates_reuses_and_revalidates_by_digest(self, request, sleep):
        payload = b"partdown 2 part \"Cached\" {}"
        digest = hashlib.sha256(payload).hexdigest()
        request.side_effect = [io.BytesIO(payload), io.BytesIO(payload), io.BytesIO(b"still-bad")]
        with TemporaryDirectory() as tmp:
            cache = Path(tmp) / "cache"
            cache.mkdir()
            r1 = Path(tmp) / "r1"
            r2 = Path(tmp) / "r2"
            r3 = Path(tmp) / "r3"
            r4 = Path(tmp) / "r4"
            for r in (r1, r2, r3, r4):
                r.mkdir()

            # First call fetches and caches by digest.
            s1 = compatibility.stage_input((0, ("verified", digest, URL)), r1, None, cache)
            self.assertEqual(s1.read_bytes(), payload)
            self.assertEqual(request.call_count, 1)
            self.assertTrue((cache / digest).is_file())

            # Second call hits cache without issuing a network request.
            s2 = compatibility.stage_input((0, ("verified", digest, URL)), r2, None, cache)
            self.assertEqual(s2.read_bytes(), payload)
            self.assertEqual(request.call_count, 1)

            # Corrupt cache entry triggers re-fetch, repairs cache, and enforces SHA-256.
            (cache / digest).write_bytes(b"corrupt")
            s3 = compatibility.stage_input((0, ("verified", digest, URL)), r3, None, cache)
            self.assertEqual(s3.read_bytes(), payload)
            self.assertEqual((cache / digest).read_bytes(), payload)
            self.assertEqual(request.call_count, 2)

            # Corrupt cache + bad re-fetch raises SHA-256 mismatch without staging.
            (cache / digest).write_bytes(b"corrupt")
            with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                compatibility.stage_input((0, ("verified", digest, URL)), r4, None, cache)
            self.assertEqual(list(r4.iterdir()), [])
            self.assertEqual(request.call_count, 3)


class ProbeAndStepPathTests(unittest.TestCase):
    def test_step_path_avoids_suffix_collisions(self):
        root = Path("/tmp/designs")
        paths = [
            compatibility.step_path_for(root / name)
            for name in ("foo.part", "foo.part.txt", "foo.asm", "foo.asm.txt")
        ]
        self.assertEqual(len(set(paths)), len(paths))
        self.assertTrue(all(p.name.endswith(".step") for p in paths))

    @patch("compatibility.subprocess.run")
    def test_probe_handles_empty_stderr(self, run):
        for stdout, expected_stage, prefix in (
            ("kernel\n", "parsed", "kernel:"),
            ("parsed\n", "parsed", "stage parsed"),
        ):
            run.return_value = type("Completed", (), {"stdout": stdout, "stderr": "", "returncode": 0})()
            stage, reason = compatibility.probe(Path("a.part"), Path("a.part.step"))
            self.assertEqual(stage, expected_stage)
            self.assertTrue(reason.startswith(prefix), reason)

    @patch("compatibility.urllib.request.urlopen")
    def test_fetch_rejects_payload_over_5_mib(self, urlopen):
        class SizedResponse:
            def __init__(self, size):
                self.size = size

            def __enter__(self):
                return self

            def __exit__(self, *_):
                return False

            def read(self, n):
                return b"x" * min(n, self.size)

        urlopen.return_value = SizedResponse(compatibility.MAX_FETCH_BYTES + 1)
        with self.assertRaisesRegex(ValueError, "exceeds"):
            compatibility.fetch(URL)
        self.assertEqual(urlopen.call_count, 1)

        urlopen.reset_mock()
        urlopen.return_value = SizedResponse(compatibility.MAX_FETCH_BYTES)
        self.assertEqual(len(compatibility.fetch(URL)), compatibility.MAX_FETCH_BYTES)
        self.assertEqual(urlopen.call_count, 1)

        self.assertTrue(compatibility.PROBE.is_absolute())
        self.assertTrue(compatibility.VERIFY.is_absolute())


if __name__ == "__main__":
    unittest.main()
