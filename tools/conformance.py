"""Audit one directory or compare two directories of numbered STEP exports."""
import argparse
from pathlib import Path
import json
import subprocess
import struct
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
VERIFY = ROOT / "verify/target/release/partup-verify"
MANIFEST = Path(__file__).with_name("designs.tsv")


def check(first, second=None):
    args = [VERIFY, "--audit", first] if second is None else [VERIFY, "--compare", first, second]
    try:
        p = subprocess.run(args, text=True, capture_output=True, timeout=900)
        return p.returncode == 0, (p.stdout if p.returncode == 0 else p.stderr).strip()[:1000]
    except (OSError, subprocess.SubprocessError) as exc:
        return False, str(exc)


def controls(cli):
    # Both diagonals have the same mass, area, centroid, extents and hole sizes.
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        def build(name, diagonal, *extra):
            source = root / f"{name}.part"
            step = root / f"{name}.step"
            source.write_text(f'''partdown 2 part "Coupon" {{
              sketch s on xy {{ outline = rect(30, 18) }}
              block = extrude(s, 3)
              holes = hole(block.top, at: [[-8, {diagonal}], [8, {-diagonal}]], d: 3)
            }}''')
            subprocess.run([cli, "build", source, "-o", step, *extra], check=True)
            return step

        original = build("original", 4)
        other_schema = build("other", 4, "--ap242")
        reflected = build("reflected", -4)
        for a, b, expected in [(original, other_schema, True), (original, reflected, False)]:
            passed, detail = check(a, b)
            if passed != expected or (not expected and "boundary sample" not in detail):
                raise RuntimeError(f"unexpected control result: {detail}")
            print(f"control {b.name} matched={passed} {detail}")
        # Same boundary with six analytic faces and twelve triangles.
        vertices = [(x, y, z) for z in (0, 4)
                    for x, y in [(-5, -5), (5, -5), (5, 5), (-5, 5)]]
        with (root / "box.stl").open("wb") as f:
            f.write(struct.pack("<80sI", b"box", 12))
            for a, b, c, d in [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4),
                               (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]:
                for u, v, w in [(a, b, c), (a, c, d)]:
                    f.write(struct.pack("<12fH", 0, 0, 0, *vertices[u],
                                        *vertices[v], *vertices[w], 0))
        for name, body in [("box", "sketch s on xy { p=rect(10,10) } b=extrude(s,4)"),
                           ("mesh", 'b=import("box.stl")')]:
            source = root / f"{name}.part"
            source.write_text(f'partdown 2 part "Box" {{ {body} }}')
            subprocess.run([cli, "build", source], check=True)
        passed, detail = check(root / "box.step", root / "mesh.step")
        if not passed or "6 vs 12 faces" not in detail:
            raise RuntimeError(f"unexpected face split result: {detail}")
        print(f"control split faces: {detail}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("first", nargs="?", type=Path)
    parser.add_argument("second", nargs="?", type=Path)
    parser.add_argument("--controls", type=Path, metavar="PARTUP_CLI")
    args = parser.parse_args()
    if args.controls:
        controls(args.controls)
        if not args.first:
            return
    if not args.first:
        parser.error("provide at least one export directory")
    rows = MANIFEST.read_text().splitlines()
    if len(rows) != 100:
        parser.error("expected 100 cases")
    count = 0
    for index, row in enumerate(rows):
        _, digest, url = row.split("\t")
        name = f"{index}.step"
        first = args.first / name
        second = args.second / name if args.second else None
        if not first.is_file() or (second and not second.is_file()):
            passed, detail = False, "missing export"
        else:
            passed, detail = check(first, second)
        print(json.dumps(dict(index=index, source=url, sha256=digest, passed=passed,
                              detail=detail)), flush=True)
        count += int(passed)
    print(f"{count}/100 {'sampled matches' if args.second else 'audits passed'}", file=sys.stderr)
    if count != 100:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
