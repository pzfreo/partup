"""Build every named Partdown 2 reference file in a temporary directory."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1] / "docs/guide/partdown-2/reference"


def sources():
    files = {}
    for page in sorted(ROOT.glob("*.md")):
        text = page.read_text(encoding="utf-8")
        blocks = re.findall(r"\*\*`([\w-]+\.(?:part|asm|stl\.txt))`\*\*\n\n```text\n(.*?)\n```", text, re.S)
        if len(blocks) != text.count("```text\n"):
            raise ValueError(f"Unlabelled example in {page}")
        for name, source in blocks:
            if name in files:
                raise ValueError(f"Duplicate example {name}")
            files[name] = source + "\n"
    if not files:
        raise ValueError("Missing reference examples")
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("compiler", nargs="?", default="partup")
    parser.add_argument("--archive", type=Path)
    args = parser.parse_args()
    files = sources()
    if not args.archive:
        with zipfile.ZipFile(ROOT / "examples.zip") as archive:
            if sorted(archive.namelist()) != sorted(files) or any(
                archive.read(name) != source.encode("utf-8") for name, source in files.items()
            ):
                raise SystemExit("Refresh examples.zip using --archive after editing the reference")
    failures = []
    examples = [name for name in files if name.endswith((".part", ".asm"))]
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        for name, source in files.items():
            (root / name).write_text(source, encoding="utf-8")
        for name in examples:
            output = root / (name + ".step")
            result = subprocess.run(
                [args.compiler, "build", root / name, "-o", output],
                capture_output=True, text=True, timeout=180,
            )
            if result.returncode or not output.exists() or b"MANIFOLD_SOLID_BREP" not in output.read_bytes():
                failures.append(name)
                print(name, result.stderr, flush=True)
    if failures:
        raise SystemExit(f"{len(failures)} of {len(examples)} failed")
    print(f"Built {len(examples)} examples")
    if args.archive:
        with zipfile.ZipFile(args.archive, "w") as archive:
            for name, source in sorted(files.items()):
                archive.writestr(zipfile.ZipInfo(name), source, zipfile.ZIP_DEFLATED)


if __name__ == "__main__":
    main()
