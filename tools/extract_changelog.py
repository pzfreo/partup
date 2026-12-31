#!/usr/bin/env python3
"""Extract release notes for a specific version from CHANGELOG.md.

Usage:
    python3 tools/extract_changelog.py <version-or-tag> [changelog-path]

Example:
    python3 tools/extract_changelog.py v0.2.30
    python3 tools/extract_changelog.py 0.2.30 CHANGELOG.md
"""

from __future__ import annotations

import pathlib
import re
import sys


def extract_version_notes(changelog_text: str, raw_version: str) -> str:
    version = raw_version.strip()
    if version.startswith("v"):
        version = version[1:]
    if not version:
        raise ValueError("version argument must not be empty")

    target_re = re.compile(rf"^## {re.escape(version)}\s*$")
    next_heading_re = re.compile(r"^## ")

    lines = changelog_text.splitlines()
    start_idx: int | None = None
    for idx, line in enumerate(lines):
        if target_re.match(line):
            start_idx = idx + 1
            break

    if start_idx is None:
        raise ValueError(f"section '## {version}' not found in changelog")

    body_lines: list[str] = []
    for line in lines[start_idx:]:
        if next_heading_re.match(line):
            break
        body_lines.append(line)

    body = "\n".join(body_lines).strip()
    if not body:
        raise ValueError(f"section '## {version}' is empty in changelog")
    return body


def main(argv: list[str]) -> int:
    if len(argv) not in (2, 3):
        print(
            "usage: python3 tools/extract_changelog.py <version-or-tag> [changelog-path]",
            file=sys.stderr,
        )
        return 2

    raw_version = argv[1]
    changelog_path = pathlib.Path(argv[2]) if len(argv) == 3 else pathlib.Path("CHANGELOG.md")
    try:
        text = changelog_path.read_text(encoding="utf-8")
    except OSError as exc:
        print(f"error: failed to read {changelog_path}: {exc}", file=sys.stderr)
        return 1

    try:
        notes = extract_version_notes(text, raw_version)
    except ValueError as exc:
        print(f"error: {exc} ({changelog_path})", file=sys.stderr)
        return 1

    sys.stdout.buffer.write((notes + "\n").encode("utf-8"))
    sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
