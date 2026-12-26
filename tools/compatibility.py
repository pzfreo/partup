"""Run the compatibility probe and independent verifier against the pinned manifest."""
import argparse
import concurrent.futures
import hashlib
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import tempfile
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
STAGES = ["input", "preamble", "parsed", "evaluated", "exported", "verified"]
PROBE = ROOT / "target/release/examples/probe"
VERIFY = ROOT / "verify/target/release/partup-verify"
MANIFEST = Path(__file__).with_name("designs.tsv")
MAX_FETCH_BYTES = 5_242_880
PIN = re.compile(
    r"https://github.com/([\w.-]+/[\w.-]+)/blob/([a-f0-9]{40}|[a-f0-9]{64})/([\w./-]+)"
)


def fetch(url):
    repo, ref, path = PIN.fullmatch(url).groups()
    raw = f"https://raw.githubusercontent.com/{repo}/{ref}/{path}"
    # A congested raw-content backend can stay busy beyond a few seconds.
    # Stagger retries across workers and independent workflow runs.
    for delay in (1, 2, 4, 8, 16, 32, None):
        try:
            with urllib.request.urlopen(raw, timeout=20) as response:
                data = response.read(MAX_FETCH_BYTES + 1)
                if len(data) > MAX_FETCH_BYTES:
                    raise ValueError(f"{url}: response exceeds {MAX_FETCH_BYTES} byte limit")
                return data
        except OSError as error:
            retry_after = ""
            if isinstance(error, urllib.error.HTTPError):
                error.close()
                if error.code not in {408, 429, 500, 502, 503, 504}:
                    raise
                retry_after = (error.headers or {}).get("Retry-After", "")
            if delay is None:
                raise
            wait = delay + random.uniform(0, delay / 2)
            if retry_after.isdecimal():
                if int(retry_after) > 120:
                    raise
                wait = max(wait, int(retry_after))
            print(f"{url}: {error}. Retrying in {wait:.1f}s", file=sys.stderr)
            time.sleep(wait)


def first_line(text, fallback):
    lines = text.strip().splitlines()
    return lines[0] if lines else fallback


def probe(source, step):
    run = subprocess.run([PROBE, source, step], capture_output=True,
                         check=True, text=True, timeout=420)
    stage, *measurements = run.stdout.split()
    if stage == "kernel":
        return "parsed", first_line(run.stderr, "kernel: stage failed without diagnostics")[:200]
    if stage == "exported":
        if len(measurements) < 9:
            raise ValueError("invalid reference measurements")
        readback = subprocess.run([VERIFY, "--inspect", step, *measurements],
                                  capture_output=True, text=True, timeout=420)
        if readback.returncode:
            return "exported", readback.stderr.strip()[:400]
        return "verified", ""
    if stage not in STAGES[:4]:
        raise ValueError("invalid probe stage")
    return stage, first_line(run.stderr, f"stage {stage} failed without diagnostics")[:160]


def stage_input(item, root, offline, cache=None):
    index, (_, digest, url) = item
    cache_hit = False
    if offline:
        data = (offline / str(index)).read_bytes()
    elif cache:
        cached = cache / digest
        if cached.is_file():
            data = cached.read_bytes()
            if hashlib.sha256(data).hexdigest() == digest:
                cache_hit = True
            else:
                data = fetch(url)
        else:
            data = fetch(url)
    else:
        data = fetch(url)
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"SHA-256 mismatch for {url}")
    if cache and not offline and not cache_hit:
        cached = cache / digest
        tmp_path = cache / f".{digest}.{os.getpid()}.{index}.tmp"
        tmp_path.write_bytes(data)
        os.replace(tmp_path, cached)
    # Sibling imports share only their original repository, revision and directory.
    group, name = url.rsplit("/", 1)
    if name in ("", ".", ".."):
        raise ValueError("invalid design name")
    directory = root / hashlib.sha256(group.encode()).hexdigest()
    directory.mkdir(exist_ok=True)
    source = directory / name
    with source.open("xb") as f:
        f.write(data)
    return source


def step_path_for(source):
    return source.with_name(source.name + ".step")


def run_case(item):
    source, (baseline, _, _) = item
    try:
        stage, reason = probe(source, step_path_for(source))
        return stage, reason, stage == "exported" or STAGES.index(stage) < STAGES.index(baseline)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        return "error", str(error), True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--offline", type=Path, help="directory of inputs numbered 0..99 and dependencies 100..129 and asset 130")
    parser.add_argument("--cache", type=Path, help="content-addressed SHA-256 cache directory for downloaded inputs")
    parser.add_argument("--keep-steps", type=Path, help="new directory for verified numbered design exports")
    args = parser.parse_args()
    if args.offline and args.cache:
        raise ValueError("specify at most one of --offline and --cache")
    if args.cache:
        args.cache.mkdir(parents=True, exist_ok=True)
    rows = [line.split("\t") for line in MANIFEST.read_text().splitlines()]
    if len(rows) != 100:
        raise ValueError("expected 100 designs")
    if len({row[2] for row in rows}) != 100 or len({row[1] for row in rows}) != 100:
        raise ValueError("duplicate design")
    deps = [line.split("\t") for line in MANIFEST.with_name("dependencies.tsv").read_text().splitlines()]
    if len(deps) != 30:
        raise ValueError("expected 30 dependencies")
    all_rows = rows + deps
    asset = MANIFEST.with_name("assets.tsv").read_text().strip().split("\t")
    for stage, digest, url in all_rows + [asset]:
        if stage not in STAGES or not PIN.fullmatch(url) or not re.fullmatch("[a-f0-9]{64}", digest):
            raise ValueError("invalid manifest row")

    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        # Original controls include semantic PMI and both M7 controls.
        for name in ("blank", "coupon", "mount", "flange", "roller", "hub", "elbow", "bushing", "jig", "rail", "fin"):
            if probe(ROOT / "examples" / f"{name}.part", root / f"{name}.step")[0] != "verified":
                raise RuntimeError(f"failed positive control: {name}")
        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
            sources = list(pool.map(lambda item: stage_input(item, root, args.offline, args.cache), enumerate(all_rows)))
            stage_input((len(all_rows), asset), root, args.offline, args.cache)
        workers = max(1, min(os.cpu_count() or 4, 8))
        with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
            all_results = list(pool.map(run_case, zip(sources, all_rows)))
            results, extra = all_results[:len(rows)], all_results[len(rows):]
        if args.keep_steps:
            args.keep_steps.mkdir()
            for index, (stage, _, _) in enumerate(results):
                if stage == "verified":
                    shutil.copyfile(step_path_for(sources[index]), args.keep_steps / f"{index}.step")

    counts = [sum(stage in STAGES[i:] for stage, _, _ in results) for i in range(len(STAGES))]
    failures = sum(failed for _, _, failed in all_results)
    summary = ["## Partdown 2 public sample", "", "| Stage | Files out of 100 |", "|---|---:|"]
    for label, total in zip(("Tested", "Declaration check or compiled assembly",
                             "Full parse", "IR evaluation", "STEP export", "Verified STEP"), counts):
        summary.append(f"| {label} | {total} |")
    groups = {"Language or evaluation": [], "Geometry kernel or STEP writer": [],
              "Independent verification": [], "Infrastructure": []}
    for index, (stage, reason, _) in enumerate(results):
        if stage == "verified":
            continue
        if stage == "error":
            group = "Infrastructure"
        elif stage == "exported":
            group = "Independent verification"
        elif stage == "evaluated" or reason.startswith("kernel:"):
            group = "Geometry kernel or STEP writer"
        else:
            group = "Language or evaluation"
        groups[group].append(index)
    verified_deps = sum(stage == "verified" for stage, _, _ in extra)
    summary.extend(["", f"Separate dependencies passing STEP readback: {verified_deps}/{len(deps)}."])
    summary.extend(["", f"Regressions or errors: {failures}. Positive controls excluded.", "",
                    "### First failure by category", ""])
    for group, indices in groups.items():
        summary.append(f"- {group} — {len(indices)}")
    summary.extend(["", "### Independently verified exports", ""])
    for (_, _, url), (stage, _, _) in zip(rows, results):
        if stage == "verified":
            summary.append(f"- [{url.rsplit('/', 1)[-1]}]({url})")
    print("\n".join(summary))
    if os.getenv("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as report:
            print("\n".join(summary), file=report)
    for index, (stage, reason, failed) in enumerate(all_results):
        print(f"{index:02d} {stage} {'FAIL' if failed else ''} {reason!r}")
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
