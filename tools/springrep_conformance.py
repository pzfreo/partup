"""Score SpringRep or test external STEP files with Springcraft's unchanged runner."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

SUITE = "3.1.1"
KERNEL = "2.6.1"
GENERATED = 5184
NIST = 33


def score(report, names=None):
    kernel = report["kernel"]
    if (report["suite"] != SUITE or report["contract"] != SUITE or
            kernel["name"] != "springrep" or kernel["version"] != KERNEL or
            kernel["tolerance"] != 1e-7 or report["tolerance"] != 1e-7):
        raise ValueError("unexpected suite, kernel version or tolerance")
    rows = report["cases"]
    if len({r["id"] for r in rows}) != len(rows):
        raise ValueError("duplicate case ID")
    reads = [r for r in rows if r["test"] == "step/read-nist"]
    if names is None:
        if report["time_limit_ms"] != 120000:
            raise ValueError("unexpected standard timeout")
        if len(reads) != NIST or len(rows) != GENERATED + NIST:
            raise ValueError("incomplete standard run")
    elif len(reads) != len(rows) or Counter(r["file"] for r in reads) != Counter(names):
        raise ValueError("STEP run did not cover the requested files exactly once")
    for row in reads:
        if row["outcome"] == "pass":
            checked = {c["clause"] for c in row["checks"] if c["ok"]}
            if not {"Q1", "Q2"} <= checked:
                raise ValueError(f"missing read or validity check for {row['file']}")
    counts = Counter(row["outcome"] for row in rows)
    label = "SpringRep standard suite" if names is None else "Custom STEP read and validity"
    seconds = report["time_limit_ms"] / 1000
    print(f"{label} ({seconds:g}s per call): {counts['pass']}/{len(rows)} passed, {dict(counts)}")
    for row in rows:
        if row["outcome"] != "pass":
            detail = row.get("why") or row.get("error") or [op.get("error") for op in row.get("ops", []) if op.get("error")]
            detail = detail or [c["detail"] for c in row.get("checks", []) if not c["ok"]]
            print(row.get("file", row["id"]), row["test"], row["outcome"], str(detail)[:500])
    return counts["pass"] == len(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", default="target/release/brep-conformance")
    parser.add_argument("--adapter", default="target/release/springrep-adapter")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=1)
    parser.add_argument("--step-timeout", type=int, default=None, metavar="SECONDS",
                        help="override the per-call timeout for a custom STEP run only")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--nist", type=Path, help="standard suite with upstream NIST directory")
    mode.add_argument("--steps", type=Path, help="custom run on exports 0.step through 99.step")
    args = parser.parse_args()
    if args.out.exists() or args.threads < 1:
        parser.error("choose a new report path and a positive thread count")
    command = [args.suite, "--adapter", args.adapter, "--threads", str(args.threads), "--out", args.out]
    if args.step_timeout is not None:
        if not args.steps or args.step_timeout < 1:
            parser.error("--step-timeout requires --steps and a positive number of seconds")
        command += ["--timeout", str(args.step_timeout)]
    names = None
    with tempfile.TemporaryDirectory() as tmp:
        if args.steps:
            # Reuse the file-driven test. These files are not NIST inputs.
            directory = Path(tmp)
            names = [f"{i:03}.step" for i in range(100)]
            for i, name in enumerate(names):
                source = args.steps / f"{i}.step"
                if not source.is_file():
                    parser.error(f"missing export {source}")
                try:
                    (directory / name).symlink_to(source.resolve())
                except OSError:
                    shutil.copyfile(source, directory / name)
            (directory / "validation.json").write_text(json.dumps({name: {} for name in names}))
            command += ["--family", "step/read-nist", "--nist", directory]
        else:
            command += ["--nist", args.nist]
        subprocess.run(command, check=True)
    # The upstream command exits successfully even when a case fails.
    if not score(json.loads(args.out.read_text()), names):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
