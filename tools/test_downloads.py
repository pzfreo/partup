"""Offline controls for the pinned public input downloader."""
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


if __name__ == "__main__":
    unittest.main()
