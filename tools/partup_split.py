#!/usr/bin/env python3
"""Geometry-only AP214 exporter for readers sensitive to periodic trims."""

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


def needs_split(data):
    # Only inspect SpringRep's generated, one-record-per-line AP214.
    # A torus closed in both directions has two seams. Ignore whole
    # surfaces with no trimming edge shared with another face.
    surfaces = dict(
        re.findall(rb"^#(\d+)=(TOROIDAL_SURFACE|SURFACE_OF_REVOLUTION)\(", data, re.M)
    )
    if not surfaces:
        return False
    owners = dict(re.findall(rb"^#(\d+)=PCURVE\('',#(\d+),", data, re.M))
    seams = {}
    trimmed = set()
    for kind, a, b in re.findall(
        rb"^#\d+=(SEAM|SURFACE)_CURVE\('',#\d+,\(#(\d+),#(\d+)\)", data, re.M
    ):
        if kind == b"SEAM":
            owner = owners.get(a)
            seams[owner] = seams.get(owner, 0) + 1
        else:
            trimmed.update((owners.get(a), owners.get(b)))
    return any(
        s in trimmed and seams.get(s, 0) >= (2 if kind == b"TOROIDAL_SURFACE" else 1)
        for s, kind in surfaces.items()
    )


def split(source, destination):
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.Interface import Interface_Static
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideClosed
    from OCP.STEPControl import STEPControl_Reader, STEPControl_Writer, STEPControl_AsIs
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    def read(path):
        reader = STEPControl_Reader()
        if reader.ReadFile(str(path)) != IFSelect_RetDone:
            raise ValueError("STEP read failed")
        roots = reader.NbRootsForTransfer()
        if not roots or reader.TransferRoots() != roots:
            raise ValueError("STEP transfer failed")
        return reader.OneShape()

    def solids(shape):
        it = TopExp_Explorer(shape, TopAbs_SOLID)
        count = 0
        while it.More():
            count += 1
            it.Next()
        return count

    shape = read(source)
    divider = ShapeUpgrade_ShapeDivideClosed(shape)
    if not divider.Perform():
        return source
    writer = STEPControl_Writer()
    if not Interface_Static.SetCVal_s("write.step.schema", "AP214IS"):
        raise ValueError("cannot select AP214")
    writer.SetTolerance(1e-7)  # same length uncertainty as SpringRep (mm)
    if writer.Transfer(divider.Result(), STEPControl_AsIs) != IFSelect_RetDone:
        raise ValueError("cannot transfer split faces")
    if writer.Write(str(destination)) != IFSelect_RetDone:
        raise ValueError("cannot write split faces")
    result = read(destination)
    count = solids(shape)
    if not count or solids(result) != count or not BRepCheck_Analyzer(result).IsValid():
        print("warning: split failed topology checks, retaining native STEP", file=sys.stderr)
        return source
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["build"])
    parser.add_argument("source")
    parser.add_argument("-o", "--output", type=Path, required=True)
    parser.add_argument("--set", action="append", default=[])
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "native.step"
        cmd = [os.environ.get("PARTUP") or os.environ.get("UPPART", "partup"), "build", args.source, "-o", path]
        for assignment in args.set:
            cmd.extend(["--set", assignment])
        status = subprocess.run(cmd, stdout=subprocess.DEVNULL).returncode
        if status:
            return status
        data = path.read_bytes()
        if b"\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN" in data and needs_split(data):
            data = split(path, Path(tmp) / "split.step").read_bytes()
        with args.output.open("xb") as out:
            out.write(data)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        sys.exit(f"STEP export failed: {exc}")
