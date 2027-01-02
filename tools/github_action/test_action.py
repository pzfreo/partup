#!/usr/bin/env python3
"""End-to-end test suite for the zero-config PartUp GitHub Action.

Run against a locally built ``partup`` binary:
  PARTUP_BIN=/path/to/partup python3 -B tools/github_action/test_action.py
or:
  python3 -B tools/github_action/test_action.py --partup target/debug/partup
"""

from __future__ import annotations

import argparse
import base64
import csv
import io
import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest
import urllib.error
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from typing import Optional
from unittest import mock

ACTION_DIR = Path(__file__).resolve().parent
REPO_ROOT = ACTION_DIR.parent.parent
if str(ACTION_DIR) not in sys.path:
    sys.path.insert(0, str(ACTION_DIR))

import discovery  # noqa: E402
import git_ops  # noqa: E402
import markdown_report  # noqa: E402
import playground  # noqa: E402
import run as action_run  # noqa: E402
import stl_to_3mf  # noqa: E402

# Minimal valid 1x1 PNG bytes for mock specify-pmi visual diff output
TINY_PNG = base64.b64decode(
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII="
)

PARTUP_BIN_PATH: str = ""


def _resolve_partup_bin() -> str:
    global PARTUP_BIN_PATH
    if PARTUP_BIN_PATH:
        return PARTUP_BIN_PATH
    env_bin = os.environ.get("PARTUP_BIN", "").strip()
    if env_bin:
        PARTUP_BIN_PATH = env_bin
        return PARTUP_BIN_PATH
    for cand in (
        REPO_ROOT / "target" / "debug" / "partup",
        REPO_ROOT / "target" / "release" / "partup",
        Path("/tmp/partup-target-action/debug/partup"),
    ):
        if cand.is_file():
            PARTUP_BIN_PATH = str(cand)
            return PARTUP_BIN_PATH
    found = shutil.which("partup")
    if found:
        PARTUP_BIN_PATH = found
        return PARTUP_BIN_PATH
    raise RuntimeError(
        "Could not locate partup binary. Pass --partup PATH or set PARTUP_BIN."
    )


def _find_node() -> Optional[str]:
    for cand in ("/opt/homebrew/bin/node", "/usr/local/bin/node", shutil.which("node")):
        if not cand or not Path(cand).is_file():
            continue
        try:
            probe = subprocess.run(
                [str(cand), "-e", "new DecompressionStream('deflate-raw')"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
            )
            if probe.returncode == 0:
                return str(cand)
        except OSError:
            continue
    return None


def _git(cwd: Path, *args: str) -> subprocess.CompletedProcess:
    env = os.environ.copy()
    env.update(
        {
            "GIT_AUTHOR_NAME": "Test User",
            "GIT_AUTHOR_EMAIL": "test@example.com",
            "GIT_COMMITTER_NAME": "Test User",
            "GIT_COMMITTER_EMAIL": "test@example.com",
        }
    )
    return subprocess.run(
        ["git", *args],
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=True,
        env=env,
    )


BRACKET_BASE = """partdown 3
part "Mounting Bracket" {
    material "Aluminum 6061-T6" (density: 2.7 g/cm3)
    made by machine
    designation "BRK-100"
    color "#8E9AA6"
    param width = 40 mm in 25..60 mm "Bracket width"
    sketch base_sk on xy {
        outline = rect(width, 24 mm, corner: 2 mm)
    }
    plate = extrude(base_sk, 10 mm)
    tap = hole(plate.top, at: [0, 0], thread: "M4")
    datum A = face(plate.bottom)
}
"""

BRACKET_HEAD = """partdown 3
part "Mounting Bracket" {
    material "Stainless Steel 304" (density: 8.0 g/cm3)
    made by machine
    designation "BRK-100-REV2"
    color "#8E9AA6"
    param width = 48 mm in 25..60 mm "Bracket width"
    sketch base_sk on xy {
        outline = rect(width, 24 mm, corner: 2 mm)
    }
    plate = extrude(base_sk, 12 mm)
    tap = hole(plate.top, at: [0, 0], thread: "M5")
    datum A = face(plate.bottom)
}
"""

PIN_PART = """partdown 2
part "Guide Pin" {
    color "#CAA64E"
    sketch s on xy { c = circle(d: 6) }
    shaft = extrude(s, 20)
    frame base = place(shaft.bottom, at: [0, 0])
}
"""

BLOCK_PART = """partdown 2
part "Guide Block" {
    color "#667C94"
    sketch s on xy { r = rect(24, 24) }
    body = extrude(s, 10)
    bore = hole(body.top, at: [0, 0], d: 6.4)
    frame seat = axis(bore, at: body.top)
}
"""

MINI_ASM = """partdown 2
assembly "Mini Slide" {
    use blk = part("block.part")
    use pin = part("pin.part")
    joint slide = prismatic(blk.seat, pin.base, same_way: true, limit: 0..10 mm, at: 2 mm)
    pose home = [slide: 0 mm]
    pose extended = [slide: 8 mm]
}
"""


class TestPartUpGitHubAction(unittest.TestCase):
    def test_discovery_and_dependency_graph(self) -> None:
        with tempfile.TemporaryDirectory(prefix="partup-disc-") as td:
            root = Path(td)
            (root / "parts").mkdir()
            (root / "node_modules").mkdir()
            (root / "build").mkdir()
            (root / "parts" / "a.part").write_text(
                'partdown 2\npart "A" {\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, 5)\n}\n',
                encoding="utf-8",
            )
            (root / "parts" / "b.part.txt").write_text(
                'partdown 2\npart "B" {\n  sketch s on xy { r = rect(12, 12) }\n  b = extrude(s, 5)\n}\n',
                encoding="utf-8",
            )
            (root / "top.asm.txt").write_text(
                'partdown 2\nassembly "Top" {\n  use a = part("parts/a.part")\n  use b = part("parts/b.part.txt")\n}\n',
                encoding="utf-8",
            )
            # Should be excluded by defaults
            (root / "node_modules" / "ignored.part").write_text(BRACKET_BASE, encoding="utf-8")
            (root / "build" / "ignored2.part").write_text(BRACKET_BASE, encoding="utf-8")

            found = discovery.discover_designs(root, output_dir="build")
            rels = [d.rel_path for d in found]
            self.assertEqual(rels, ["parts/a.part", "parts/b.part.txt", "top.asm.txt"])

            by_rel = {d.rel_path: d for d in found}
            self.assertEqual(by_rel["parts/a.part"].kind, "part")
            self.assertEqual(by_rel["parts/b.part.txt"].kind, "part")
            self.assertEqual(by_rel["top.asm.txt"].kind, "assembly")
            self.assertEqual(by_rel["top.asm.txt"].depends_on, ["parts/a.part", "parts/b.part.txt"])
            self.assertEqual(by_rel["parts/a.part"].used_by, ["top.asm.txt"])

            # Transitive impact: changing parts/a.part affects both parts/a.part and top.asm.txt
            affected = discovery.find_affected_designs(found, ["parts/a.part"])
            self.assertEqual(affected, ["parts/a.part", "top.asm.txt"])

    def test_playground_deeplink_interop(self) -> None:
        sample = 'partdown 3\npart "Spacer Ø12 ±0.05" {\n  sketch s on xy { r = rect(20 mm, 10 mm) }\n  b = extrude(s, 5 mm)\n}\n'
        url = playground.build_playground_url(sample)
        self.assertIsNotNone(url)
        assert url is not None
        self.assertIn("#code=z:", url)

        hash_part = url[url.index("#") :]
        self.assertEqual(playground.decode_code_hash(hash_part), sample)

        # Assemblies and local-import parts are skipped
        self.assertIsNone(playground.build_playground_url(sample, is_assembly=True))
        self.assertIsNone(playground.build_playground_url(sample, has_local_imports=True))
        self.assertIsNone(playground.build_playground_url(sample, base_url="none"))
        self.assertIsNone(playground.build_playground_url(sample, max_url_chars=30))

        # Cross-language verification against web/share.js in Node.js when available
        node_bin = _find_node()
        if node_bin:
            share_js = (REPO_ROOT / "web" / "share.js").resolve().as_uri()
            js_code = (
                f"import {{ decodeCodeHash }} from {json.dumps(share_js)};"
                f"const res = await decodeCodeHash({json.dumps(hash_part)});"
                "process.stdout.write(res.source);"
            )
            proc = subprocess.run(
                [node_bin, "--input-type=module", "-e", js_code],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=True,
            )
            self.assertEqual(
                proc.stdout,
                sample,
                "Python #code=z:... hash must decode bit-for-bit identically in web/share.js",
            )

    def test_stl_to_3mf_fallback(self) -> None:
        partup_bin = _resolve_partup_bin()
        with tempfile.TemporaryDirectory(prefix="partup-3mf-") as td:
            root = Path(td)
            part_file = root / "box.part"
            stl_file = root / "box.stl"
            out_3mf = root / "box.3mf"
            part_file.write_text(BRACKET_BASE, encoding="utf-8")

            subprocess.run(
                [partup_bin, "build", str(part_file), "-o", str(stl_file), "--format", "stl", "--force"],
                check=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            verts, tris = stl_to_3mf.stl_to_3mf(
                stl_file,
                out_3mf,
                name="Mounting Bracket",
                color="steel",
                material="Aluminum 6061-T6",
            )
            self.assertGreater(verts, 8)
            self.assertGreater(tris, 12)
            self.assertTrue(out_3mf.is_file())

            with zipfile.ZipFile(out_3mf, "r") as zf:
                names = set(zf.namelist())
                self.assertIn("[Content_Types].xml", names)
                self.assertIn("_rels/.rels", names)
                self.assertIn("3D/3dmodel.model", names)
                model_xml = zf.read("3D/3dmodel.model").decode("utf-8")

            root_el = ET.fromstring(model_xml)
            self.assertEqual(root_el.attrib.get("unit"), "millimeter")
            self.assertIn("#8E9AA6", model_xml)

    def test_annotations_and_markdown_truncation_and_sticky_api(self) -> None:
        ann = action_run.format_gha_annotation(
            "error",
            "line1\nline2 100%",
            file="parts/foo:bar,baz.part",
            line=12,
            col=4,
            title="PartUp E_SYNTAX",
        )
        self.assertEqual(
            ann,
            "::error file=parts/foo%3Abar%2Cbaz.part,line=12,col=4,title=PartUp E_SYNTAX::line1%0Aline2 100%25",
        )

        # Verify 65KB truncation guard on a huge synthetic report (350 parts)
        huge_designs = []
        for i in range(350):
            huge_designs.append(
                {
                    "rel_path": f"parts/very_long_component_name_{i:04d}.part",
                    "name": f"Long Engineering Component Name Number {i:04d}",
                    "kind": "part",
                    "ok": True,
                    "material": "Aluminum 6061-T6 Anodized",
                    "designation": f"PN-{i:05d}-REV-A",
                    "mass_g": 42.5 + i,
                    "dimensions_mm": [100.0, 50.0, 12.5],
                    "threads": ["M4x0.7-6H", "M5x0.8-6H"],
                    "playground_url": "https://pzfreo.github.io/partup/playground/#code=z:" + ("A" * 160),
                }
            )
        huge_report = {
            "formats": ["step", "stl", "3mf"],
            "summary": {
                "parts_built": 350,
                "assemblies_built": 0,
                "failed_count": 0,
                "audit_enabled": True,
                "audit_errors": 0,
                "audit_warnings": 0,
                "bounds_passed": 0,
                "bounds_failed": 0,
                "total_mass_g": 12345.6,
            },
            "designs": huge_designs,
            "diffs": [],
            "bounds_checks": [],
        }
        md = markdown_report.render_markdown_report(huge_report, for_pr_comment=True)
        self.assertTrue(md.startswith(markdown_report.STICKY_MARKER))
        self.assertLessEqual(len(md), markdown_report.MAX_GITHUB_COMMENT_CHARS)
        self.assertIn("truncated", md.lower())

        # Verify sticky comment POST (new) then PATCH (existing) via mocked urlopen
        calls = []

        class _FakeResp:
            def __init__(self, status: int, body: object) -> None:
                self.status = status
                self._raw = json.dumps(body).encode("utf-8")

            def read(self) -> bytes:
                return self._raw

            def __enter__(self) -> "_FakeResp":
                return self

            def __exit__(self, *args: object) -> None:
                return None

        stored_comments: list[dict] = []

        def fake_urlopen(req, timeout=30):  # type: ignore[no-untyped-def]
            method = req.get_method()
            url = req.full_url
            payload = json.loads(req.data.decode("utf-8")) if req.data else None
            calls.append((method, url, payload))
            if method == "GET":
                return _FakeResp(200, stored_comments)
            if method == "POST":
                item = {"id": 777, "body": payload["body"]}
                stored_comments.append(item)
                return _FakeResp(201, item)
            if method == "PATCH":
                stored_comments[0]["body"] = payload["body"]
                return _FakeResp(200, stored_comments[0])
            raise AssertionError(f"Unexpected method {method}")

        with mock.patch("urllib.request.urlopen", side_effect=fake_urlopen):
            ok1, err1 = markdown_report.upsert_pr_comment(
                api_url="https://api.github.com",
                repository="owner/repo",
                pr_number=7,
                token="ghs_test",
                body=f"{markdown_report.STICKY_MARKER}\nFirst",
            )
            self.assertTrue(ok1, err1)
            ok2, err2 = markdown_report.upsert_pr_comment(
                api_url="https://api.github.com",
                repository="owner/repo",
                pr_number=7,
                token="ghs_test",
                body=f"{markdown_report.STICKY_MARKER}\nUpdated",
            )
            self.assertTrue(ok2, err2)

        self.assertEqual([c[0] for c in calls], ["GET", "POST", "GET", "PATCH"])
        self.assertIn("/issues/comments/777", calls[3][1])
        self.assertIn("Updated", stored_comments[0]["body"])

    def test_end_to_end_pr_workflow_and_previews(self) -> None:
        partup_bin = _resolve_partup_bin()
        with tempfile.TemporaryDirectory(prefix="partup-e2e-") as td:
            root = Path(td)
            origin_bare = root / "origin.git"
            seed_repo = root / "seed"
            checkout_repo = root / "checkout"
            mock_bin_dir = root / "mock_bin"
            mock_bin_dir.mkdir()

            # Create mock specify-pmi executable
            mock_specify = mock_bin_dir / "specify-pmi"
            mock_specify.write_text(
                "#!/usr/bin/env python3\n"
                "import base64, json, sys\n"
                "from pathlib import Path\n"
                "if '--version' in sys.argv:\n"
                "    print('specify-pmi 0.9.0-mock')\n"
                "    sys.exit(0)\n"
                "out_idx = sys.argv.index('-o') + 1\n"
                "out_dir = Path(sys.argv[out_idx])\n"
                "out_dir.mkdir(parents=True, exist_ok=True)\n"
                "(out_dir / 'report.md').write_text('### PMI Diff\\n- Tapped hole changed `M4` -> `M5`\\n- Material changed `6061-T6` -> `304`\\n', encoding='utf-8')\n"
                "(out_dir / 'report.json').write_text(json.dumps({'changed': True, 'thread_changes': ['M4->M5']}), encoding='utf-8')\n"
                f"(out_dir / 'model.png').write_bytes(base64.b64decode({json.dumps(base64.b64encode(TINY_PNG).decode('ascii'))}))\n",
                encoding="utf-8",
            )
            mock_specify.chmod(mock_specify.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)

            # Set up bare origin + base & PR commits
            origin_bare.mkdir()
            _git(origin_bare, "init", "--bare")
            seed_repo.mkdir()
            _git(seed_repo, "init")
            _git(seed_repo, "checkout", "-b", "main")
            _git(seed_repo, "remote", "add", "origin", str(origin_bare))

            (seed_repo / "bracket.part").write_text(BRACKET_BASE, encoding="utf-8")
            (seed_repo / "pin.part").write_text(PIN_PART, encoding="utf-8")
            (seed_repo / "block.part").write_text(BLOCK_PART, encoding="utf-8")
            (seed_repo / "mini.asm").write_text(MINI_ASM, encoding="utf-8")
            _git(seed_repo, "add", ".")
            _git(seed_repo, "commit", "-m", "initial CAD designs")
            base_sha = _git(seed_repo, "rev-parse", "HEAD").stdout.strip()
            _git(seed_repo, "push", "-u", "origin", "main")

            # Seed an unrelated PR's preview image on _partup-previews to test isolation
            other_png = root / "other.png"
            other_png.write_bytes(TINY_PNG)
            ok_seed_prev, _, err_seed_prev = git_ops.publish_preview_images(
                seed_repo,
                preview_branch="_partup-previews",
                pr_key="pr-99",
                short_sha="deadbeef",
                images={"renders/other.png": other_png},
                repository="acme/robot",
            )
            self.assertTrue(ok_seed_prev, err_seed_prev)

            # Create PR branch modifying bracket.part
            _git(seed_repo, "checkout", "-b", "feat/m5-bracket")
            (seed_repo / "bracket.part").write_text(BRACKET_HEAD, encoding="utf-8")
            _git(seed_repo, "add", "bracket.part")
            _git(seed_repo, "commit", "-m", "upgrade bracket to M5 stainless")
            _git(seed_repo, "push", "-u", "origin", "feat/m5-bracket")

            # Shallow clone (fetch-depth: 1) simulating default actions/checkout@v4!
            _git(
                root,
                "clone",
                "--depth=1",
                "--branch",
                "feat/m5-bracket",
                f"file://{origin_bare}",
                str(checkout_repo),
            )
            self.assertFalse(
                git_ops.has_commit(checkout_repo, base_sha),
                "Shallow checkout must not contain base_sha before auto-fetch",
            )

            event_path = root / "event.json"
            event_path.write_text(
                json.dumps(
                    {
                        "action": "synchronize",
                        "number": 42,
                        "pull_request": {
                            "number": 42,
                            "base": {"sha": base_sha},
                        },
                    }
                ),
                encoding="utf-8",
            )
            gha_output = root / "github_output.txt"
            gha_summary = root / "github_summary.md"

            env = os.environ.copy()
            env.update(
                {
                    "GITHUB_WORKSPACE": str(checkout_repo),
                    "GITHUB_EVENT_NAME": "pull_request",
                    "GITHUB_EVENT_PATH": str(event_path),
                    "GITHUB_REPOSITORY": "acme/robot",
                    "GITHUB_SERVER_URL": "https://github.com",
                    "GITHUB_API_URL": "https://api.github.com",
                    "GITHUB_OUTPUT": str(gha_output),
                    "GITHUB_STEP_SUMMARY": str(gha_summary),
                    "GITHUB_REF": "refs/pull/42/merge",
                    "PARTUP_BIN": partup_bin,
                    "SPECIFY_BIN": str(mock_specify),
                    "INPUT_FORMATS": "step,stl,3mf",
                    "INPUT_OUTPUT_DIR": "build",
                    "INPUT_COMMENT": "false",  # REST API tested in dedicated unit test
                    "INPUT_PREVIEW_BRANCH": "_partup-previews",
                    "INPUT_SPECIFY_DIFF": "true",
                    "INPUT_AUDIT": "true",
                    "INPUT_VERIFY_BOUNDS": "true",
                    "PARTUP_RELEASE_ZIP": "true",
                }
            )

            proc = subprocess.run(
                [sys.executable, "-B", str(ACTION_DIR / "run.py")],
                cwd=str(checkout_repo),
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            self.assertEqual(
                proc.returncode,
                0,
                f"run.py failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}",
            )

            out_dir = checkout_repo / "build"
            # Verify all exported formats & renders
            for rel_artifact in (
                "step/bracket.step",
                "stl/bracket.stl",
                "3mf/bracket.3mf",
                "renders/bracket.sheet.png",
                "renders/bracket.cutout.png",
                "step/mini.step",
                "stl/mini.stl",
                "3mf/mini.3mf",
                "renders/mini.sheet.png",
                "renders/mini.explode.png",
                "renders/mini.pose-home.png",
                "renders/mini.pose-extended.png",
                "diffs/bracket.partup-diff.png",
                "diffs/bracket-specify/report.md",
                "diffs/bracket-specify/model.png",
                "bom.csv",
                "report.json",
                "summary.md",
                "partup-release-bundle.zip",
            ):
                p = out_dir / rel_artifact
                self.assertTrue(p.is_file(), f"Missing expected build output: {rel_artifact}")
                self.assertGreater(p.stat().st_size, 0, f"Empty output: {rel_artifact}")

            # Verify PNG signature on rendered sheet
            self.assertTrue(
                (out_dir / "renders/bracket.sheet.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
            )
            # Verify STEP header & AP242 thread/material
            step_text = (out_dir / "step/bracket.step").read_text(encoding="utf-8")
            self.assertIn("ISO-10303-21;", step_text)
            self.assertIn("AP242", step_text)

            # Verify report.json structure & diffs
            report = json.loads((out_dir / "report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["summary"]["parts_built"], 3)
            self.assertEqual(report["summary"]["assemblies_built"], 1)
            self.assertEqual(report["summary"]["failed_count"], 0)
            self.assertEqual(report["affected_designs"], ["bracket.part"])

            # Verify bounds checks ran on bracket.part's `width` (25 and 60)
            bounds = report["bounds_checks"]
            self.assertEqual(len(bounds), 2)
            self.assertTrue(all(b["ok"] for b in bounds))
            self.assertEqual({b["value"] for b in bounds}, {25.0, 60.0})

            # Verify PR diff payload (partup diff + specify-pmi diff)
            self.assertEqual(len(report["diffs"]), 1)
            bdiff = report["diffs"][0]
            self.assertEqual(bdiff["rel_path"], "bracket.part")
            self.assertEqual(bdiff["status"], "modified")
            self.assertGreater(bdiff["partup_diff"]["delta_volume_mm3"], 100.0)
            self.assertGreater(bdiff["delta_mass_g"], 50.0)
            self.assertIn("M4` -> `M5", bdiff["specify_report_md"])

            # Verify BOM CSV contents
            with open(out_dir / "bom.csv", "r", encoding="utf-8") as fh:
                rows = {row["path"]: row for row in csv.DictReader(fh)}
            self.assertIn("bracket.part", rows)
            self.assertIn("mini.asm", rows)
            self.assertIn("M5", rows["bracket.part"]["threads"])
            self.assertIn("#code=z:", rows["bracket.part"]["playground_url"])
            self.assertEqual(rows["mini.asm"]["playground_url"], "")

            # Verify GITHUB_OUTPUT & GITHUB_STEP_SUMMARY
            out_kv = dict(
                line.split("=", 1)
                for line in gha_output.read_text(encoding="utf-8").splitlines()
                if "=" in line
            )
            self.assertEqual(out_kv["parts-built"], "3")
            self.assertEqual(out_kv["assemblies-built"], "1")
            self.assertEqual(out_kv["failed-count"], "0")
            self.assertEqual(out_kv["release-zip"], "build/partup-release-bundle.zip")

            summary_text = gha_summary.read_text(encoding="utf-8")
            self.assertIn("Changed Designs & Engineering Diffs", summary_text)
            self.assertIn("specify-pmi diff", summary_text)
            self.assertIn("blob/_partup-previews/pr-42/", summary_text)
            self.assertIn("?raw=true", summary_text)

            # Verify working tree stayed on feat/m5-bracket with zero dirty tracked files!
            cur_branch = _git(checkout_repo, "rev-parse", "--abbrev-ref", "HEAD").stdout.strip()
            self.assertEqual(cur_branch, "feat/m5-bracket")
            diff_tracked = _git(checkout_repo, "diff", "--name-only").stdout.strip()
            self.assertEqual(diff_tracked, "")

            # Verify _partup-previews on origin has BOTH pr-42/ AND preserved pr-99/!
            tree_files = _git(
                origin_bare, "ls-tree", "-r", "--name-only", "refs/heads/_partup-previews"
            ).stdout.splitlines()
            self.assertIn("pr-99/deadbeef/renders/other.png", tree_files)
            self.assertTrue(any(f.startswith("pr-42/") and f.endswith("bracket.sheet.png") for f in tree_files))
            self.assertTrue(any(f.startswith("pr-42/") and f.endswith("model.png") for f in tree_files))

            # Verify PR-closed cleanup prunes pr-42/ while keeping pr-99/!
            cleanup_proc = subprocess.run(
                [sys.executable, "-B", str(ACTION_DIR / "run.py"), "--cleanup"],
                cwd=str(checkout_repo),
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            self.assertEqual(cleanup_proc.returncode, 0, cleanup_proc.stderr)
            tree_after = _git(
                origin_bare, "ls-tree", "-r", "--name-only", "refs/heads/_partup-previews"
            ).stdout.splitlines()
            self.assertIn("pr-99/deadbeef/renders/other.png", tree_after)
            self.assertFalse(any(f.startswith("pr-42/") for f in tree_after))

    def test_failed_part_emits_inline_error_annotation(self) -> None:
        partup_bin = _resolve_partup_bin()
        with tempfile.TemporaryDirectory(prefix="partup-fail-") as td:
            root = Path(td)
            (root / "broken.part").write_text(
                'partdown 2\npart "Broken" {\n  bad = unknown_fn(1, 2)\n}\n',
                encoding="utf-8",
            )
            env = os.environ.copy()
            env.update(
                {
                    "GITHUB_WORKSPACE": str(root),
                    "PARTUP_BIN": partup_bin,
                    "INPUT_FORMATS": "step",
                    "INPUT_COMMENT": "false",
                    "INPUT_PREVIEW_BRANCH": "",
                    "INPUT_SPECIFY_DIFF": "false",
                    "INPUT_FAIL_ON_ERROR": "true",
                }
            )
            proc = subprocess.run(
                [sys.executable, "-B", str(ACTION_DIR / "run.py")],
                cwd=str(root),
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn("::error file=broken.part,line=3", proc.stdout)

    def test_symlink_escape_stem_collision_and_anchored_output_dir(self) -> None:
        with tempfile.TemporaryDirectory(prefix="partup-sec-") as td:
            root = Path(td) / "repo"
            outside = Path(td) / "outside"
            root.mkdir()
            outside.mkdir()
            secret = outside / "secret.part"
            secret.write_text('partdown 2\npart "Secret" {}\n', encoding="utf-8")

            # Symlinked file & symlinked directory escaping repo_root must be ignored
            (root / "evil.part").symlink_to(secret)
            (root / "evil_dir").symlink_to(outside, target_is_directory=True)
            if Path("/etc/hosts").is_file():
                (root / "hosts.part").symlink_to(Path("/etc/hosts"))

            # Colliding rel_stems: actuator.part + actuator.asm + foo.part + foo.part.txt
            (root / "actuator.part").write_text(
                'partdown 2\npart "Actuator // URL http://example.com" {\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, 5)\n}\n',
                encoding="utf-8",
            )
            (root / "actuator.asm").write_text(
                'partdown 2\nassembly "Actuator Asm" {\n  use a = part("actuator.part")\n}\n',
                encoding="utf-8",
            )
            (root / "foo.part").write_text('partdown 2\npart "Foo1" {}\n', encoding="utf-8")
            (root / "foo.part.txt").write_text('partdown 2\npart "Foo2" {}\n', encoding="utf-8")

            # Anchored output_dir exclusion: root/cad-out/ skipped, root/sub/cad-out/ kept
            (root / "cad-out").mkdir()
            (root / "cad-out" / "generated.part").write_text('partdown 2\npart "Gen" {}\n', encoding="utf-8")
            (root / "sub" / "cad-out").mkdir(parents=True)
            (root / "sub" / "cad-out" / "kept.part").write_text('partdown 2\npart "Kept" {}\n', encoding="utf-8")

            found = discovery.discover_designs(root, output_dir="cad-out")
            rels = [d.rel_path for d in found]
            self.assertNotIn("evil.part", rels)
            self.assertNotIn("hosts.part", rels)
            self.assertNotIn("evil_dir/secret.part", rels)
            self.assertNotIn("cad-out/generated.part", rels)
            self.assertIn("sub/cad-out/kept.part", rels)

            by_rel = {d.rel_path: d for d in found}
            self.assertEqual(by_rel["actuator.part"].declared_name, "Actuator // URL http://example.com")
            self.assertEqual(by_rel["actuator.part"].output_stem, "actuator-part")
            self.assertEqual(by_rel["actuator.asm"].output_stem, "actuator-asm")
            self.assertEqual(by_rel["foo.part"].output_stem, "foo-part")
            self.assertEqual(by_rel["foo.part.txt"].output_stem, "foo-part-txt")
            # All output stems must be strictly unique
            stems = [d.output_stem for d in found]
            self.assertEqual(len(stems), len(set(stems)))

            # output_dir == repo_root must be rejected cleanly
            partup_bin = _resolve_partup_bin()
            env = os.environ.copy()
            env.update(
                {
                    "GITHUB_WORKSPACE": str(root),
                    "PARTUP_BIN": partup_bin,
                    "INPUT_OUTPUT_DIR": ".",
                    "INPUT_COMMENT": "false",
                    "INPUT_PREVIEW_BRANCH": "",
                }
            )
            proc = subprocess.run(
                [sys.executable, "-B", str(ACTION_DIR / "run.py")],
                cwd=str(root),
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn("output-dir cannot be the repository root", proc.stdout)

    def test_git_auth_redaction_and_detached_head_commit_outputs(self) -> None:
        with tempfile.TemporaryDirectory(prefix="partup-gitops-") as td:
            root = Path(td)
            origin_bare = root / "origin.git"
            seed = root / "seed"
            pr_wt = root / "pr_checkout"
            origin_bare.mkdir()
            _git(origin_bare, "init", "--bare")

            # Test build_git_auth_env + redact_git_error on an HTTPS remote
            https_repo = root / "https_repo"
            https_repo.mkdir()
            _git(https_repo, "init")
            _git(https_repo, "remote", "add", "origin", "https://github.com/acme/robot.git")
            with mock.patch.dict(
                os.environ,
                {
                    "GIT_CONFIG_COUNT": "1",
                    "GIT_CONFIG_KEY_0": "safe.directory",
                    "GIT_CONFIG_VALUE_0": "*",
                },
            ):
                auth_env = git_ops.build_git_auth_env(
                    https_repo, token="ghs_SuperSecret123", server_url="https://github.com"
                )
            self.assertEqual(auth_env["GIT_CONFIG_COUNT"], "3")
            self.assertEqual(auth_env["GIT_CONFIG_KEY_1"], "http.https://github.com/.extraheader")
            self.assertEqual(auth_env["GIT_CONFIG_VALUE_1"], "")
            self.assertTrue(auth_env["GIT_CONFIG_VALUE_2"].startswith("AUTHORIZATION: basic "))

            b64_tok = base64.b64encode(b"x-access-token:ghs_SuperSecret123").decode("ascii")
            leaked = f"fatal: https://user:ghs_SuperSecret123@github.com/acme/robot.git {b64_tok}"
            redacted = git_ops.redact_git_error(leaked, "ghs_SuperSecret123")
            self.assertNotIn("ghs_SuperSecret123", redacted)
            self.assertNotIn(b64_tok, redacted)
            self.assertIn("https://***@github.com/acme/robot.git", redacted)

            # Reject unsafe git tree path segments
            with self.assertRaises(ValueError):
                git_ops._build_tree_from_entries(https_repo, {"../escape.png": ("100644", "0" * 40)})
            with self.assertRaises(ValueError):
                git_ops._build_tree_from_entries(https_repo, {".git/config": ("100644", "0" * 40)})

            # Test detached-HEAD commit_outputs_to_branch (simulating PR merge ref) + idempotency
            seed.mkdir()
            _git(seed, "init")
            _git(seed, "checkout", "-b", "main")
            _git(seed, "remote", "add", "origin", str(origin_bare))
            (seed / "README.md").write_text("# CAD\n", encoding="utf-8")
            _git(seed, "add", ".")
            _git(seed, "commit", "-m", "init")
            _git(seed, "push", "-u", "origin", "main")

            _git(seed, "checkout", "-b", "feat/outputs")
            (seed / "part.part").write_text(PIN_PART, encoding="utf-8")
            _git(seed, "add", ".")
            _git(seed, "commit", "-m", "add part")
            pr_sha = _git(seed, "rev-parse", "HEAD").stdout.strip()
            _git(seed, "push", "-u", "origin", "feat/outputs")

            _git(root, "clone", f"file://{origin_bare}", str(pr_wt))
            _git(pr_wt, "checkout", "--detach", pr_sha)
            out_dir = pr_wt / "cad-build"
            out_dir.mkdir()
            (out_dir / "part.stl").write_bytes(b"solid test\nendsolid test\n")

            ok1, err1 = git_ops.commit_outputs_to_branch(
                pr_wt, out_dir, target_branch="feat/outputs"
            )
            self.assertTrue(ok1, err1)
            head_after_1 = _git(origin_bare, "rev-parse", "refs/heads/feat/outputs").stdout.strip()
            self.assertNotEqual(head_after_1, pr_sha)
            tree_files = _git(
                origin_bare, "ls-tree", "-r", "--name-only", "refs/heads/feat/outputs"
            ).stdout.splitlines()
            self.assertIn("cad-build/part.stl", tree_files)

            # Second run with identical outputs must be idempotent (no new commit)
            ok2, err2 = git_ops.commit_outputs_to_branch(
                pr_wt, out_dir, target_branch="feat/outputs"
            )
            self.assertTrue(ok2, err2)
            head_after_2 = _git(origin_bare, "rev-parse", "refs/heads/feat/outputs").stdout.strip()
            self.assertEqual(head_after_2, head_after_1)

    def test_3mf_xml_escaping_csv_sanitization_and_diff_report_keys(self) -> None:
        partup_bin = _resolve_partup_bin()
        with tempfile.TemporaryDirectory(prefix="partup-edge-") as td:
            root = Path(td)
            part_file = root / "box.part"
            stl_file = root / "box.stl"
            out_3mf = root / "box.3mf"
            part_file.write_text(PIN_PART, encoding="utf-8")
            subprocess.run(
                [partup_bin, "build", str(part_file), "-o", str(stl_file), "--format", "stl", "--force"],
                check=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            # Special XML characters & control char must still produce valid XML
            stl_to_3mf.stl_to_3mf(
                stl_file,
                out_3mf,
                name='Bracket "A" & \'B\' <1>\x07',
                color="#8E9AA6",
                material='Al "6061" & T6',
            )
            with zipfile.ZipFile(out_3mf, "r") as zf:
                xml_str = zf.read("3D/3dmodel.model").decode("utf-8")
            ET.fromstring(xml_str)
            self.assertIn("&quot;A&quot;", xml_str)
            self.assertNotIn("\x07", xml_str)

            # CSV formula injection neutralization
            bom_path = root / "bom.csv"
            action_run.write_bom_csv(
                [
                    {
                        "rel_path": "p.part",
                        "name": "=CMD|' /C calc'!A0",
                        "kind": "part",
                        "ok": True,
                        "material": "+SUM(1,2)",
                        "designation": "@HYPERLINK",
                        "threads": ["-M4"],
                    }
                ],
                bom_path,
            )
            with open(bom_path, "r", encoding="utf-8") as fh:
                row = next(csv.DictReader(fh))
            self.assertEqual(row["name"], "'=CMD|' /C calc'!A0")
            self.assertEqual(row["material"], "'+SUM(1,2)")
            self.assertEqual(row["designation"], "'@HYPERLINK")
            self.assertEqual(row["threads"], "'-M4")

            # Markdown diff uses `differences` + `pmi_diff.needs_review` + `base_build_failed` + added asm + clean footer
            rep = {
                "partup_version": "partup 0.2.35",
                "specify_version": "specify-pmi 0.9.0",
                "formats": ["step"],
                "preview_urls": {
                    "renders/a.sheet.png": "https://example.com/a.sheet.png",
                    "renders/a.explode.png": "https://example.com/a.explode.png",
                    "renders/b.sheet.png": "https://example.com/b.sheet.png",
                },
                "summary": {"parts_built": 1, "assemblies_built": 1, "failed_count": 0},
                "designs": [
                    {
                        "rel_path": "a.asm",
                        "name": "Asm A",
                        "kind": "assembly",
                        "ok": True,
                        "render_keys": {"sheet": "renders/a.sheet.png", "explode": "renders/a.explode.png"},
                    },
                    {
                        "rel_path": "b.part",
                        "name": "Part B",
                        "kind": "part",
                        "ok": True,
                        "render_keys": {"sheet": "renders/b.sheet.png"},
                    },
                ],
                "diffs": [
                    {"rel_path": "a.asm", "status": "added"},
                    {"rel_path": "b.part", "status": "modified", "base_build_failed": True},
                    {
                        "rel_path": "b.part",
                        "status": "modified",
                        "partup_diff": {
                            "unchanged": False,
                            "delta_volume_mm3": 12.3,
                            "analysis": {
                                "differences": [{"summary": "Bore diameter grew 4 -> 5 mm"}],
                                "pmi_diff": {
                                    "has_pmi_changes": True,
                                    "changed": [{"old_summary": "M4", "new_summary": "M5"}],
                                    "needs_review": [{"summary": "Datum A", "reason": "face split"}],
                                },
                            },
                        },
                    },
                ],
            }
            md = markdown_report.render_markdown_report(rep, for_pr_comment=True)
            self.assertIn("Exploded View", md)
            self.assertIn("Base branch revision failed to compile", md)
            self.assertIn("Bore diameter grew 4 -> 5 mm", md)
            self.assertIn("M4 → M5", md)
            self.assertIn("Datum A (face split)", md)
            self.assertIn("PartUp `0.2.35`", md)
            self.assertNotIn("PartUp `partup 0.2.35`", md)

            # Transient URLError in _github_api_request degrades cleanly to (0, ...)
            with mock.patch("urllib.request.urlopen", side_effect=urllib.error.URLError("offline")):
                ok_c, err_c = markdown_report.upsert_pr_comment(
                    api_url="https://api.github.com",
                    repository="owner/repo",
                    pr_number=1,
                    token="tok",
                    body="hi",
                )
            self.assertFalse(ok_c)
            self.assertIn("offline", str(err_c))

            # Playground oversized decode cap before base64 decode
            with self.assertRaises(ValueError):
                playground.decode_code_hash("#code=b:" + ("A" * 5000), max_bytes=1024)

            # Unrelated bare `specify` binary without STEP/PMI help is rejected
            fake_bin = root / "specify"
            fake_bin.write_text("#!/bin/sh\necho 'unrelated tool'\nexit 0\n", encoding="utf-8")
            fake_bin.chmod(0o755)
            with mock.patch.dict(os.environ, {"SPECIFY_BIN": "", "PATH": str(root)}):
                sbin, _sver = action_run.resolve_specify_bin()
            self.assertIsNone(sbin)


def main() -> int:
    parser = argparse.ArgumentParser(description="Run PartUp GitHub Action test suite")
    parser.add_argument("--partup", default="", help="Path to partup binary")
    args, remaining = parser.parse_known_args()
    if args.partup:
        os.environ["PARTUP_BIN"] = args.partup
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestPartUpGitHubAction)
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
