"""Install a built wheel in an empty venv and exercise its CLI outside the checkout."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import venv


def main(directory):
    wheel, = Path(directory).resolve().glob("partup-*.whl")
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        venv.create(root / "env", with_pip=True)
        bin_dir = root / "env" / ("Scripts" if os.name == "nt" else "bin")
        python = bin_dir / ("python.exe" if os.name == "nt" else "python")
        cli = bin_dir / ("partup.exe" if os.name == "nt" else "partup")
        subprocess.run([python, "-m", "pip", "install", "--no-index", wheel], cwd=root, check=True)

        def run(*args):
            return subprocess.check_output([cli, *args], cwd=root, text=True, encoding="utf-8")

        version = run("--version").strip()
        assert version.startswith("partup "), version
        print(version)
        assert "build" in run("--help")
        (root / "plate.part").write_text(run("example", "jig"), encoding="utf-8")
        assert "34 x 18 x 6" in run("check", "plate.part")
        info = json.loads(run("info", "plate.part", "--set", "pitch=26", "--json"))
        assert info["dimensions_mm"] == [40, 18, 6]
        run("build", "plate.part", "--set", "pitch=26")
        output = (root / "plate.step").read_bytes()
        assert b"MANIFOLD_SOLID_BREP" in output
        assert subprocess.run([cli, "build", "plate.part"], cwd=root).returncode == 1
        assert (root / "plate.step").read_bytes() == output
        (root / "seat.part").write_text(run("example", "bearing"), encoding="utf-8")
        run("build", "seat.part", "-o", "seat.stp")
        assert b"AP242_MANAGED" in (root / "seat.stp").read_bytes()


if __name__ == "__main__":
    main(sys.argv[1])
