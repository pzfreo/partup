#!/usr/bin/env python3
"""Independent OpenCASCADE (OCP) STEP B-rep & watertight-mesh gate for PartUp.

Verifies two orthogonal requirements in an external CAD kernel (OpenCASCADE):
  1. Untouched imported STEP geometry (3D curves, freeform NURBS 2D PCURVEs,
     and loose vertices) stays unmoved across zero-edit passthrough and
     selective feature edits, without inflating file-wide STEP uncertainty
     from inaccurate analytic-surface PCURVEs.
  2. Every exported STEP solid transfers cleanly into OpenCASCADE, meshes
     within a bounded wall-clock timeout with zero missing face triangulations,
     forms a closed 2-manifold welded triangle surface (0 open edges,
     0 non-manifold edges), and preserves solid volume.

Modes:
  --controls          Run fast procedural synthetic controls + bundled examples
                      (offline, <15s; suitable for every PR).
  --public-corpus     Also verify zero-edit STEP passthrough across the 32
                      pinned public ODC-BY editing inputs cached outside the
                      repository (see PROVENANCE.md).
"""

from __future__ import annotations

import argparse
import collections
import concurrent.futures
import hashlib
import json
import math
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PARTUP = Path(os.environ.get("PARTUP", ROOT / "target/debug/partup"))
HF_COMMIT = "f76f965585817c621d6ea0d150d745adf670e66e"
HF_URL_TEMPLATE = (
    f"https://huggingface.co/datasets/HuggingAI4Engineering/cadgenbench-data"
    f"/resolve/{HF_COMMIT}/{{fid}}/input.step"
)
MAX_STEP_FETCH_BYTES = 50_000_000

# Pinned SHA-256 digests for the 32 public ODC-BY input.step files recorded in PROVENANCE.md.
PUBLIC_32_INPUTS: tuple[tuple[str, str], ...] = (
    ("201", "07441b9091f7bb766e569d558fc6f2329c31383a870d79642e5123034d9a5c4c"),
    ("202", "661210dec702f8347603884bec0476da0a1af5376a55bf842c45ba25181e2860"),
    ("203", "2a029868cd4517774379695ec5c5928a98a7d10ff999520c0dbce6c3cf79935e"),
    ("204", "fd0538f5035022fb749438f2dd121c2632c046ac05f3d48c224750e79b5ede3e"),
    ("205", "ec01cc4fff0e9c24aa8a1e74c5f0c12f1a313592db7ce0825bbee1adc3600bc3"),
    ("206", "7f32ef2ce2202caafd7565499f5de82ebcf16128b13917ca0acc31ee4765a867"),
    ("207", "0b2c689b1ec09c362c334a9b6c9714a5e4d658295f7f16078f5588472721dd26"),
    ("208", "15235cc9364c4e8b24f209c362311ee3948a7db5d9471fa0d6597862a8d9e4fa"),
    ("209", "41294ea679a2e90a7d6a746bf761cb438c0dbebd110a6dd96d712f565e7c6457"),
    ("211", "a1f6609f6304b4ccc55b6179bc3e8b1cd7bf2861798fb3610c2d118787cc054f"),
    ("212", "c3f10f89ccbfeaa9dd3e2436359031b02fd4a3860ed6481616635b2ddd4206c3"),
    ("214", "2acb151d7de97ee3d3e78ca4bccc5005baab0d4c6f1b312b93b3c398d34813c8"),
    ("215", "ec440459fa79496a99bfd6cb38106ffa9829192a35063165d70b4bd26743662f"),
    ("217", "dbced691a5f8558611d55978d11660667d60de7adf83869fb9c2cb0e05438c51"),
    ("218", "c8f8106974826cf1ed5b29fb5bd5a75ec61db5016149d88e400fd34a83f6f371"),
    ("224", "3dcb8bae39fbaab48bdf54adfd584f3ef9b9ab4d6a43eff55b9d907eb4bae4ac"),
    ("225", "10f21b8094cc5278e003110ed71e73d82e1a9521b11e6c8436772e719ac11b0a"),
    ("229", "988171a9ea7fd363bfc15764174ae589c8a460eb5d1097b33268de39602a3a30"),
    ("230", "1b7adf1523cfcb9a51d23d4d7ba1a9e8075f8ad971e83cea3d28044eca11436f"),
    ("231", "b57a535a8a874f1cae643a812c915f31d4a8cdf6807c0560d290a3354904a81b"),
    ("238", "614b3004651ca70199acfa51e6a2784781dbb4b19f9a6cea05a59ffa1e5e9785"),
    ("240", "255103154d94829412e3850d4174635a1742ba42979d8b3488885c47af066dfb"),
    ("241", "80fb0fbffea33913b71ac99af89b14bc2930b0f8d3cd9d454aea54d986213a7d"),
    ("242", "543d217a6913a3009946192e775a25475c4cd4b1def66c12ff8942030809d848"),
    ("243", "4d57202dd151423930d469be8d5d76c508aae127dbf7c5530790cdc23fe629f0"),
    ("244", "b5c88b6e86debd49f7efd42d89b2047f5f75efb8c0fb841dbf71d395f5dd3d56"),
    ("245", "034d4dec7b699002d09eb45de66bd5e6971a91304589e67b105df0cbb7e40084"),
    ("246", "b2cb041326ed3b30894426accd00574b7827114193fc9891776ed769da5fac7f"),
    ("247", "bc1239c1df5a8b8949f1bb0fc6f9e11d83bc34388d4b351ec2e534b2dab43941"),
    ("248", "e63db92e6db0612a5eaa09d958d35f1552b55b5ac6655154d3ab26b33fcd1b66"),
    ("249", "0afb7f1989a04638462efb24fcc612bd35ee886522f144a9d91741a7389d77ca"),
    ("250", "273b54c5fb859b15c2a8b4be32959db713e2beb90e9ffbb7ccdb37d150ac45ab"),
)


def _ocp_static(obj: object, name: str):
    """Resolve an OCCT static/namespace call across both OCP 7.x (`*_s`) and OCP 8.x."""
    fn = getattr(obj, f"{name}_s", None)
    return fn if fn is not None else getattr(obj, name)


def _occt_step_volume(step_path: Path) -> float:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader

    reader = STEPControl_Reader()
    if reader.ReadFile(str(step_path)) != IFSelect_RetDone:
        return 0.0
    reader.TransferRoots()
    shp = reader.OneShape()
    if shp.IsNull():
        return 0.0
    gp = GProp_GProps()
    _ocp_static(BRepGProp, "VolumeProperties")(shp, gp)
    return float(gp.Mass())


def _occt_validate_worker(step_path: str, strict_brep: bool, ref_step_path: str | None = None) -> dict:
    """Validate a single STEP file in-process using OpenCASCADE (OCP)."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRep import BRep_Tool
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    p = Path(step_path)
    if not p.is_file() or p.stat().st_size == 0:
        return {"ok": False, "error": "empty or missing STEP file"}

    reader = STEPControl_Reader()
    if reader.ReadFile(str(p)) != IFSelect_RetDone:
        return {"ok": False, "error": "STEPControl_Reader failed to read file"}
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape.IsNull():
        return {"ok": False, "error": "transferred shape is null"}

    solids = 0
    exp_s = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp_s.More():
        solids += 1
        exp_s.Next()
    if solids == 0:
        return {"ok": False, "error": "STEP contains 0 TopAbs_SOLID entities"}

    brep_ok = bool(BRepCheck_Analyzer(shape, False).IsValid())
    if strict_brep and not brep_ok:
        return {"ok": False, "error": "BRepCheck_Analyzer reported invalid B-rep"}

    gprops = GProp_GProps()
    _ocp_static(BRepGProp, "VolumeProperties")(shape, gprops)
    volume = float(gprops.Mass())
    if not math.isfinite(volume) or volume <= 0.0:
        return {"ok": False, "error": f"non-positive OCCT volume {volume}"}

    bbox = Bnd_Box()
    _ocp_static(BRepBndLib, "Add")(shape, bbox)
    diag = math.sqrt(max(0.0, float(bbox.SquareExtent())))
    base_defl = min(0.5, max(1e-3, 0.0025 * diag))
    weld_tol = min(1e-6, max(1e-7, 1e-8 * diag))
    weld_tol2 = weld_tol * weld_tol
    inv_q = 1.0 / weld_tol

    to_face = _ocp_static(TopoDS, "Face")
    clean_mesh = _ocp_static(BRepTools, "Clean")
    get_tri = _ocp_static(BRep_Tool, "Triangulation")

    last_issue = ""
    for scale in (1.0, 0.25, 0.0625, 0.03125):
        defl = base_defl * scale
        clean_mesh(shape)
        mesher = BRepMesh_IncrementalMesh(shape, defl, False, 0.5, True)
        mesher.Perform()

        missing_faces: list[int] = []
        cell_buckets: dict[tuple[int, int, int], list[int]] = {}
        welded_pts: list[tuple[float, float, float]] = []
        edge_counts: collections.Counter[tuple[int, int]] = collections.Counter()
        dir_counts: collections.Counter[tuple[int, int]] = collections.Counter()
        tri_count = 0
        face_idx = 0

        exp_f = TopExp_Explorer(shape, TopAbs_FACE)
        while exp_f.More():
            face_idx += 1
            face = to_face(exp_f.Current())
            loc = TopLoc_Location()
            tri = get_tri(face, loc)
            if tri is None or tri.NbTriangles() == 0:
                missing_faces.append(face_idx)
                exp_f.Next()
                continue

            trsf = loc.Transformation()
            has_trsf = not loc.IsIdentity()
            nb_nodes = tri.NbNodes()
            node_ids = [0] * (nb_nodes + 1)
            for ni in range(1, nb_nodes + 1):
                pt = tri.Node(ni)
                if has_trsf:
                    pt = pt.Transformed(trsf)
                px, py, pz = pt.X(), pt.Y(), pt.Z()
                cx, cy, cz = int(math.floor(px * inv_q)), int(math.floor(py * inv_q)), int(math.floor(pz * inv_q))
                vid: int | None = None
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for dz in (-1, 0, 1):
                            for cand_id in cell_buckets.get((cx + dx, cy + dy, cz + dz), ()):
                                qx, qy, qz = welded_pts[cand_id]
                                if (px - qx) ** 2 + (py - qy) ** 2 + (pz - qz) ** 2 <= weld_tol2:
                                    vid = cand_id
                                    break
                            if vid is not None:
                                break
                        if vid is not None:
                            break
                    if vid is not None:
                        break
                if vid is None:
                    vid = len(welded_pts)
                    welded_pts.append((px, py, pz))
                    cell_buckets.setdefault((cx, cy, cz), []).append(vid)
                node_ids[ni] = vid

            rev = (face.Orientation() == TopAbs_REVERSED) ^ (has_trsf and bool(trsf.IsNegative()))
            face_tris: collections.Counter[tuple[int, int, int]] = collections.Counter()
            for ti in range(1, tri.NbTriangles() + 1):
                t = tri.Triangle(ti)
                n1, n2, n3 = t.Get()
                if rev:
                    n2, n3 = n3, n2
                v1, v2, v3 = node_ids[n1], node_ids[n2], node_ids[n3]
                if v1 == v2 or v2 == v3 or v1 == v3:
                    continue
                mv = min(v1, v2, v3)
                ct = (
                    (v1, v2, v3)
                    if mv == v1
                    else ((v2, v3, v1) if mv == v2 else (v3, v1, v2))
                )
                opp = (ct[0], ct[2], ct[1])
                if face_tris[opp] > 0:
                    face_tris[opp] -= 1
                else:
                    face_tris[ct] += 1
            face_net = 0
            for (v1, v2, v3), cnt in face_tris.items():
                if cnt <= 0:
                    continue
                face_net += cnt
                tri_count += cnt
                for a, b in ((v1, v2), (v2, v3), (v3, v1)):
                    dir_counts[(a, b)] += cnt
                    e_key = (a, b) if a < b else (b, a)
                    edge_counts[e_key] += cnt
            if face_net == 0:
                missing_faces.append(face_idx)
            exp_f.Next()

        if missing_faces:
            last_issue = (
                f"face #{missing_faces[0]} missing triangulation "
                f"({len(missing_faces)}/{face_idx} missing at defl={defl:.6g} mm)"
            )
            continue

        open_edges = sum(1 for c in edge_counts.values() if c == 1)
        non_manifold = sum(1 for c in edge_counts.values() if c > 2)
        bad_winding = sum(
            1 for (a, b) in edge_counts if dir_counts[(a, b)] != dir_counts[(b, a)]
        )
        if tri_count == 0:
            last_issue = f"0 non-degenerate triangles at defl={defl:.6g} mm"
            continue
        if open_edges == 0 and non_manifold == 0 and bad_winding == 0:
            res_dict = {
                "ok": True,
                "solids": solids,
                "faces": face_idx,
                "triangles": tri_count,
                "volume_mm3": volume,
                "brep_valid": brep_ok,
                "deflection_mm": defl,
            }
            if ref_step_path:
                res_dict["ref_volume_mm3"] = _occt_step_volume(Path(ref_step_path))
            return res_dict
        last_issue = (
            f"mesh non-watertight at defl={defl:.6g} mm: "
            f"open_edges={open_edges}, non_manifold_edges={non_manifold}, "
            f"bad_winding_edges={bad_winding} (faces={face_idx}, tris={tri_count})"
        )

    return {"ok": False, "error": last_issue, "volume_mm3": volume, "brep_valid": brep_ok}


def validate_step_subprocess(
    step_path: Path,
    *,
    timeout_s: float = 90.0,
    strict_brep: bool = False,
    ref_step_path: Path | None = None,
) -> dict:
    """Run _occt_validate_worker in a child process with a hard wall-clock timeout."""
    cmd = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--worker-step",
        str(step_path),
    ]
    if strict_brep:
        cmd.append("--worker-strict-brep")
    if ref_step_path is not None:
        cmd.extend(["--worker-ref-step", str(ref_step_path)])
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired:
        return {
            "ok": False,
            "error": f"OCCT BRepMesh timed out after {timeout_s:.0f}s",
        }
    if proc.returncode != 0:
        return {
            "ok": False,
            "error": f"OCCT worker exited {proc.returncode}: {proc.stderr.strip()[:240]}",
        }
    lines = [ln for ln in proc.stdout.splitlines() if ln.startswith("{")]
    if not lines:
        return {"ok": False, "error": f"no JSON from OCCT worker: {proc.stdout[:200]}"}
    return json.loads(lines[-1])


def step_uncertainty(step_text: str) -> float | None:
    m = re.search(
        r"UNCERTAINTY_MEASURE_WITH_UNIT\(\s*LENGTH_MEASURE\(\s*([-+0-9.Ee]+)\s*\)",
        step_text,
    )
    return float(m.group(1)) if m else None


def build_part(partup: Path, part_file: Path, out_step: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(partup), "build", str(part_file), "--force", "-o", str(out_step)],
        capture_output=True,
        text=True,
        timeout=180,
    )


def _mutate_loose_freeform_box(
    base_step: str,
) -> tuple[str, tuple[float, float, float], tuple[tuple[float, float], tuple[float, float]]]:
    """Inject a locally loose corner vertex and bowed quadratic 3D B-spline + 2D PCURVEs
    on a two-NURBS-face 20x20x10 mm box under a tight 1.E-7 header uncertainty."""
    step_text = base_step.replace("'springrep'", "'external-cad-exporter'")
    pts3d: dict[int, tuple[float, float, float]] = {}
    vpoints: dict[int, int] = {}
    bspline_surfs: list[tuple[int, bool, list[int], tuple[float, float], tuple[float, float]]] = []
    ctx_2d: int | None = None
    max_id = 0

    for line in step_text.splitlines():
        m = re.match(r"^#(\d+)\s*=\s*(.+);$", line.strip())
        if not m:
            continue
        eid, rhs = int(m.group(1)), m.group(2)
        max_id = max(max_id, eid)
        cm = re.match(r"^CARTESIAN_POINT\('',\(([^()]+)\)\)$", rhs)
        if cm:
            vals = [float(x) for x in cm.group(1).split(",")]
            if len(vals) == 3:
                pts3d[eid] = (vals[0], vals[1], vals[2])
        vm = re.match(r"^VERTEX_POINT\('',#(\d+)\)$", rhs)
        if vm:
            vpoints[eid] = int(vm.group(1))
        if ctx_2d is None and rhs.startswith("DEFINITIONAL_REPRESENTATION("):
            refs = [int(x) for x in re.findall(r"#(\d+)", rhs)]
            if refs:
                ctx_2d = refs[-1]

    for line in step_text.splitlines():
        m = re.match(r"^#(\d+)\s*=\s*(.+);$", line.strip())
        if not m:
            continue
        eid, rhs = int(m.group(1)), m.group(2)
        if "B_SPLINE_SURFACE" in rhs:
            refs = [int(x) for x in re.findall(r"#(\d+)", rhs) if int(x) in pts3d]
            knot_lists = re.findall(r"\(([-+0-9.Ee]+,[-+0-9.Ee]+)\)", rhs)
            if len(refs) == 4 and len(knot_lists) >= 2:
                uk = tuple(float(x) for x in knot_lists[-2].split(","))
                vk = tuple(float(x) for x in knot_lists[-1].split(","))
                is_top = all(abs(pts3d[r][2] - 10.0) < 1e-6 for r in refs)
                bspline_surfs.append((eid, is_top, refs, (uk[0], uk[1]), (vk[0], vk[1])))

    top_sid, _, top_refs, top_uk, top_vk = next(s for s in bspline_surfs if s[1])
    front_sid, _, fr_refs, fr_uk, fr_vk = next(s for s in bspline_surfs if not s[1])
    assert ctx_2d is not None

    def dist(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
        return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))

    def corner_uv(
        refs: list[int],
        uk: tuple[float, float],
        vk: tuple[float, float],
        target_3d: tuple[float, float, float],
    ) -> tuple[float, float]:
        # Bilinear 2x2 net `((#p00,#p01),(#p10,#p11))` maps iu in {0,1} -> uk[iu], iv in {0,1} -> vk[iv].
        best_ij = min(
            ((0, 0, refs[0]), (0, 1, refs[1]), (1, 0, refs[2]), (1, 1, refs[3])),
            key=lambda item: dist(pts3d[item[2]], target_3d),
        )
        return (uk[best_ij[0]], vk[best_ij[1]])

    def nudged_mid_uv(
        a_uv: tuple[float, float],
        b_uv: tuple[float, float],
        uk: tuple[float, float],
        vk: tuple[float, float],
        frac: float,
    ) -> tuple[float, float]:
        um, vm = 0.5 * (a_uv[0] + b_uv[0]), 0.5 * (a_uv[1] + b_uv[1])
        uc, vc = 0.5 * (uk[0] + uk[1]), 0.5 * (vk[0] + vk[1])
        return (um + frac * (uc - um), vm + frac * (vc - vm))

    p001 = (0.0, 0.0, 10.0)
    p101 = (20.0, 0.0, 10.0)
    corner_vp_ids = [
        vid for vid, pid in vpoints.items() if pid in pts3d and dist(pts3d[pid], p001) < 1e-6
    ]
    assert corner_vp_ids

    target_sc = None
    rev = False
    for line in step_text.splitlines():
        m = re.match(r"^#(\d+)\s*=\s*EDGE_CURVE\('',#(\d+),#(\d+),#(\d+),", line.strip())
        if not m:
            continue
        v1, v2, gid = int(m.group(2)), int(m.group(3)), int(m.group(4))
        p1, p2 = pts3d.get(vpoints.get(v1, -1)), pts3d.get(vpoints.get(v2, -1))
        if p1 and p2:
            if dist(p1, p001) < 1e-6 and dist(p2, p101) < 1e-6:
                target_sc, rev = gid, False
                break
            if dist(p1, p101) < 1e-6 and dist(p2, p001) < 1e-6:
                target_sc, rev = gid, True
                break
    assert target_sc is not None

    v4_pt = (-0.022, 0.014, 10.018)
    start_3d, end_3d = (p101, p001) if rev else (p001, p101)
    ctrl = (
        [(20.0, 0.0, 10.0), (10.0, 0.024, 10.020), (-0.008, 0.009, 10.007)]
        if rev
        else [(-0.008, 0.009, 10.007), (10.0, 0.024, 10.020), (20.0, 0.0, 10.0)]
    )
    t_uv0 = corner_uv(top_refs, top_uk, top_vk, start_3d)
    t_uv2 = corner_uv(top_refs, top_uk, top_vk, end_3d)
    t_uv1 = nudged_mid_uv(t_uv0, t_uv2, top_uk, top_vk, 0.0016)
    f_uv0 = corner_uv(fr_refs, fr_uk, fr_vk, start_3d)
    f_uv2 = corner_uv(fr_refs, fr_uk, fr_vk, end_3d)
    f_uv1 = nudged_mid_uv(f_uv0, f_uv2, fr_uk, fr_vk, 0.0030)
    top_mid_tok = f"{t_uv1[0]:.6g},{t_uv1[1]:.6g}"
    fr_mid_tok = f"{f_uv1[0]:.6g},{f_uv1[1]:.6g}"

    ids = list(range(max_id + 1, max_id + 18))
    (
        c0, c1, c2, bs3d, t0, t1, t2, bs_top, dr_top, pc_top,
        f0, f1, f2, bs_fr, dr_fr, pc_fr, v_cp,
    ) = ids
    extra = (
        f"#{v_cp}=CARTESIAN_POINT('',({v4_pt[0]:.6f},{v4_pt[1]:.6f},{v4_pt[2]:.6f}));\n"
        f"#{c0}=CARTESIAN_POINT('',({ctrl[0][0]:.6f},{ctrl[0][1]:.6f},{ctrl[0][2]:.6f}));\n"
        f"#{c1}=CARTESIAN_POINT('',({ctrl[1][0]:.6f},{ctrl[1][1]:.6f},{ctrl[1][2]:.6f}));\n"
        f"#{c2}=CARTESIAN_POINT('',({ctrl[2][0]:.6f},{ctrl[2][1]:.6f},{ctrl[2][2]:.6f}));\n"
        f"#{bs3d}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{c0},#{c1},#{c2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n"
        f"#{t0}=CARTESIAN_POINT('',({t_uv0[0]:.6g},{t_uv0[1]:.6g}));\n"
        f"#{t1}=CARTESIAN_POINT('',({top_mid_tok}));\n"
        f"#{t2}=CARTESIAN_POINT('',({t_uv2[0]:.6g},{t_uv2[1]:.6g}));\n"
        f"#{bs_top}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{t0},#{t1},#{t2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n"
        f"#{dr_top}=DEFINITIONAL_REPRESENTATION('',(#{bs_top}),#{ctx_2d});\n"
        f"#{pc_top}=PCURVE('',#{top_sid},#{dr_top});\n"
        f"#{f0}=CARTESIAN_POINT('',({f_uv0[0]:.6g},{f_uv0[1]:.6g}));\n"
        f"#{f1}=CARTESIAN_POINT('',({fr_mid_tok}));\n"
        f"#{f2}=CARTESIAN_POINT('',({f_uv2[0]:.6g},{f_uv2[1]:.6g}));\n"
        f"#{bs_fr}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{f0},#{f1},#{f2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n"
        f"#{dr_fr}=DEFINITIONAL_REPRESENTATION('',(#{bs_fr}),#{ctx_2d});\n"
        f"#{pc_fr}=PCURVE('',#{front_sid},#{dr_fr});\n"
        "ENDSEC;"
    )

    out_lines = []
    for line in step_text.splitlines():
        replaced = False
        for vid in corner_vp_ids:
            if line.startswith(f"#{vid}=VERTEX_POINT("):
                out_lines.append(f"#{vid}=VERTEX_POINT('',#{v_cp});")
                replaced = True
                break
        if replaced:
            continue
        if line.startswith(f"#{target_sc}=SURFACE_CURVE("):
            out_lines.append(
                f"#{target_sc}=SURFACE_CURVE('',#{bs3d},(#{pc_top},#{pc_fr}),.CURVE_3D.);"
            )
        else:
            out_lines.append(line)
    joined = "\n".join(out_lines) + "\n"
    pos = joined.rfind("ENDSEC;")
    return joined[:pos] + extra + joined[pos + len("ENDSEC;") :], v4_pt, (t_uv1, f_uv1)


def run_controls(partup: Path) -> None:
    print(f"=== Running OCCT synthetic & example controls with {partup} ===", flush=True)
    with tempfile.TemporaryDirectory(prefix="partup_occt_ctrl_") as tmp:
        td = Path(tmp)

        # 1. Bundled PartUp example parts must export strict-BRepCheck + watertight OCCT solids.
        for name in ("blank", "coupon", "flange", "roller", "hub", "bushing"):
            part_file = ROOT / "examples" / f"{name}.part"
            out_step = td / f"{name}.step"
            b = build_part(partup, part_file, out_step)
            if b.returncode != 0:
                raise RuntimeError(f"example {name} build failed: {b.stderr}")
            info = json.loads(
                subprocess.check_output(
                    [str(partup), "info", str(part_file), "--json"], text=True
                )
            )
            expected_vol = float(info["volume_mm3"])
            res = validate_step_subprocess(out_step, timeout_s=30.0, strict_brep=True)
            if not res.get("ok"):
                raise RuntimeError(f"example {name} failed OCCT validation: {res}")
            drift_pct = abs(res["volume_mm3"] - expected_vol) / expected_vol * 100.0
            if drift_pct > 0.05:
                raise RuntimeError(
                    f"example {name} OCCT volume {res['volume_mm3']:.3f} drifted {drift_pct:.4f}% from {expected_vol:.3f}"
                )
            print(
                f"  [example:{name:<8s}] PASS  faces={res['faces']} tris={res['triangles']} dVol={drift_pct:.4f}%",
                flush=True,
            )

        # 2. Two-NURBS-face freeform box -> loose freeform edge + 2D PCURVEs -> passthrough & edit.
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
        from OCP.BRepBuilderAPI import BRepBuilderAPI_NurbsConvert
        from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
        from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopoDS import TopoDS

        raw_box = BRepPrimAPI_MakeBox(20.0, 20.0, 10.0).Shape()
        sew = BRepBuilderAPI_Sewing(1e-6)
        exp = TopExp_Explorer(raw_box, TopAbs_FACE)
        from OCP.Bnd import Bnd_Box
        from OCP.BRepBndLib import BRepBndLib

        to_face = _ocp_static(TopoDS, "Face")
        to_shell = _ocp_static(TopoDS, "Shell")
        add_bbox = _ocp_static(BRepBndLib, "Add")
        while exp.More():
            f = to_face(exp.Current())
            bb = Bnd_Box()
            add_bbox(f, bb)
            cmin, cmax = bb.CornerMin(), bb.CornerMax()
            z0, z1 = cmin.Z(), cmax.Z()
            y0, y1 = cmin.Y(), cmax.Y()
            is_top = abs(z0 - 10.0) < 1e-4 and abs(z1 - 10.0) < 1e-4
            is_front = abs(y0) < 1e-4 and abs(y1) < 1e-4
            if is_top or is_front:
                f = to_face(BRepBuilderAPI_NurbsConvert(f, False).Shape())
            sew.Add(f)
            exp.Next()
        sew.Perform()
        sewn = sew.SewedShape()
        sh_exp = TopExp_Explorer(sewn, TopAbs_SHELL)
        solid_maker = BRepBuilderAPI_MakeSolid(to_shell(sh_exp.Current()))
        clean_nurbs_step = td / "clean_nurbs_base.step"
        writer = STEPControl_Writer()
        writer.Transfer(solid_maker.Solid(), STEPControl_AsIs)
        writer.Write(str(clean_nurbs_step))

        # Re-save once via partup so entity layout is canonical Part 21, then inject loose edge/PCURVEs.
        wrap_clean = td / "wrap_clean.part"
        wrap_clean.write_text('partdown 2\npart "W" {\n  s = import("clean_nurbs_base.step")\n}\n')
        canon_step = td / "canon_nurbs.step"
        b0 = build_part(partup, wrap_clean, canon_step)
        if b0.returncode != 0:
            raise RuntimeError(f"canon_nurbs build failed: {b0.stderr}")

        loose_step_text, v4_pt, (t_uv1, f_uv1) = _mutate_loose_freeform_box(
            canon_step.read_text()
        )
        loose_in = td / "loose_in.step"
        loose_in.write_text(loose_step_text)

        def has_cartesian_point(txt: str, target: tuple[float, ...], tol: float = 1e-6) -> bool:
            for cm in re.finditer(r"CARTESIAN_POINT\('',\(([^()]+)\)\)", txt):
                vals = [float(x) for x in cm.group(1).split(",")]
                if len(vals) == len(target) and all(abs(a - b) <= tol for a, b in zip(vals, target)):
                    return True
            return False

        for label, part_body in (
            ("loose_passthrough", '  stock = import("loose_in.step")\n'),
            (
                "loose_selective_edit",
                '  stock = import("loose_in.step")\n'
                "  sketch sk on xy(10) { r = rect(5, 5, center: [14, 14]) }\n"
                "  p = cut(sk, depth: 3, down: true)\n"
                "  f = fillet(edges(near: [10, 20, 0]), 1.5)\n",
            ),
        ):
            pf = td / f"{label}.part"
            pf.write_text(f'partdown 2\npart "{label}" {{\n{part_body}}}\n')
            out_s = td / f"{label}.step"
            bp = build_part(partup, pf, out_s)
            if bp.returncode != 0:
                raise RuntimeError(f"{label} failed to build: {bp.stderr}")
            out_txt = out_s.read_text()
            if not (
                has_cartesian_point(out_txt, v4_pt)
                and has_cartesian_point(out_txt, (10.0, 0.024, 10.020))
                and has_cartesian_point(out_txt, t_uv1)
                and has_cartesian_point(out_txt, f_uv1)
            ):
                raise RuntimeError(f"{label} did not preserve untouched loose vertex / B-spline / PCURVE")
            res = validate_step_subprocess(out_s, timeout_s=30.0)
            if not res.get("ok"):
                raise RuntimeError(f"{label} failed OCCT validation: {res}")
            print(f"  [control:{label:<21s}] PASS  faces={res['faces']} tris={res['triangles']}", flush=True)

        # 3. Sloppy analytic-surface PCURVE under tight 2.E-4 header uncertainty with micro-fillets.
        micro_src = """partdown 2
part "MicroFilletBore" {
  sketch b on xy { r = rect(24, 24) }
  body = extrude(b, 10)
  h = hole(body.top, at: [[0, 0]], d: 8)
  f = fillet(edges(body.top), 0.25)
}
"""
        micro_part = td / "micro.part"
        micro_part.write_text(micro_src)
        micro_base = td / "micro_base.step"
        bm = build_part(partup, micro_part, micro_base)
        if bm.returncode != 0:
            raise RuntimeError(f"micro_base build failed: {bm.stderr}")
        m_txt = (
            micro_base.read_text()
            .replace("'springrep'", "'external-cad-exporter'")
            .replace("LENGTH_MEASURE(1.E-7)", "LENGTH_MEASURE(2.E-4)")
        )
        # Perturb the R = 4.0 mm bore CYLINDRICAL_SURFACE 2D PCURVE LINE origin by +0.012 rad so
        # `S(pcurve(t))` strays ~0.048 mm tangentially from the exact 3D circle.
        cyl_sids = [
            int(m.group(1))
            for m in re.finditer(
                r"^#(\d+)=CYLINDRICAL_SURFACE\([^;]*,\s*4\.(?:0*)?\s*\);",
                m_txt,
                flags=re.M,
            )
        ]
        assert cyl_sids, "expected R=4 CYLINDRICAL_SURFACE in MicroFilletBore"
        target_pc_pt = None
        for m in re.finditer(rf"^#\d+=PCURVE\('',#{cyl_sids[0]},#(\d+)\);", m_txt, flags=re.M):
            dr_id = int(m.group(1))
            dm = re.search(rf"^#{dr_id}=DEFINITIONAL_REPRESENTATION\('',\(#(\d+)\),", m_txt, flags=re.M)
            if dm:
                ln_id = int(dm.group(1))
                lm = re.search(rf"^#{ln_id}=LINE\('',#(\d+),", m_txt, flags=re.M)
                if lm:
                    target_pc_pt = int(lm.group(1))
                    break
        assert target_pc_pt is not None
        pm = re.search(rf"^#{target_pc_pt}=CARTESIAN_POINT\('',\(([^,]+),([^)]+)\)\);", m_txt, flags=re.M)
        assert pm is not None
        u_bad = float(pm.group(1)) + 0.012  # 0.012 rad * R4 mm = 0.048 mm tangential error!
        v_orig = float(pm.group(2))
        max_mid = max(int(x) for x in re.findall(r"#(\d+)", m_txt))
        new_pt_id = max_mid + 1
        m_txt = re.sub(
            rf"^({re.escape(f'#{ln_id}=LINE(')}'',)#{target_pc_pt},",
            rf"\g<1>#{new_pt_id},",
            m_txt,
            count=1,
            flags=re.M,
        )
        end_i = m_txt.rfind("ENDSEC;")
        m_txt = (
            m_txt[:end_i]
            + f"#{new_pt_id}=CARTESIAN_POINT('',({u_bad:.8f},{v_orig:.8f}));\n"
            + m_txt[end_i:]
        )
        sloppy_in = td / "sloppy_analytic.step"
        sloppy_in.write_text(m_txt)
        sloppy_wrap = td / "sloppy_wrap.part"
        sloppy_wrap.write_text('partdown 2\npart "SloppyWrap" {\n  s = import("sloppy_analytic.step")\n}\n')
        sloppy_out = td / "sloppy_out.step"
        bs = build_part(partup, sloppy_wrap, sloppy_out)
        if bs.returncode != 0:
            raise RuntimeError(f"sloppy_wrap build failed: {bs.stderr}")
        unc_out = step_uncertainty(sloppy_out.read_text())
        if unc_out is None or unc_out > 2.5e-4:
            raise RuntimeError(
                f"sloppy analytic PCURVE inflated global STEP uncertainty to {unc_out} (expected <= 2.5e-4 mm)"
            )
        res_s = validate_step_subprocess(sloppy_out, timeout_s=20.0)
        if not res_s.get("ok"):
            raise RuntimeError(f"sloppy_wrap failed OCCT validation: {res_s}")
        print(
            f"  [control:sloppy_analytic_pcurve] PASS  unc={unc_out:.2e} faces={res_s['faces']} tris={res_s['triangles']}",
            flush=True,
        )

        # 4. Two-hemisphere sphere + localized bore cut (#309 split meridian seam).
        hemi_src = """partdown 2
part "SplitSeamSphere" {
  sketch n_sk on xz {
    p = path([0, 0], line([10, 0]), arc([0, 10], through: [7.0710678118654755, 7.0710678118654755]), line([0, 0]))
  }
  north = revolve(n_sk, axis: y)
  sketch s_sk on xz {
    p = path([0, -10], arc([10, 0], through: [7.0710678118654755, -7.0710678118654755]), line([0, 0]), line([0, -10]))
  }
  south = revolve(s_sk, axis: y)
  sketch bore_sk on yz(-12) { c = circle(d: 6) }
  bore = cut(bore_sk, depth: 8)
}
"""
        hemi_part = td / "hemi.part"
        hemi_part.write_text(hemi_src)
        hemi_step = td / "hemi.step"
        bh = build_part(partup, hemi_part, hemi_step)
        if bh.returncode != 0:
            raise RuntimeError(f"hemi build failed: {bh.stderr}")
        res_h = validate_step_subprocess(hemi_step, timeout_s=20.0, strict_brep=True)
        if not res_h.get("ok"):
            raise RuntimeError(f"split_seam_sphere failed OCCT validation: {res_h}")
        print(
            f"  [control:split_seam_sphere    ] PASS  faces={res_h['faces']} tris={res_h['triangles']}",
            flush=True,
        )


def _fetch_verified(
    fid: str,
    digest: str,
    dest: Path,
    cache_dir: Path | None,
    local_dir: Path | None,
) -> None:
    if local_dir is not None:
        cand = local_dir / fid / "input.step"
        if cand.is_file() and hashlib.sha256(cand.read_bytes()).hexdigest() == digest:
            shutil.copy2(cand, dest)
            return

    if cache_dir is not None:
        cache_dir.mkdir(parents=True, exist_ok=True)
        cached = cache_dir / f"{fid}_{digest[:16]}.step"
        if cached.is_file() and hashlib.sha256(cached.read_bytes()).hexdigest() == digest:
            shutil.copy2(cached, dest)
            return
    else:
        cached = None

    url = HF_URL_TEMPLATE.format(fid=fid)
    data = b""
    for delay in (1, 2, 4, 8, 16, 32, None):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "partup-occt-ci/1.0"})
            with urllib.request.urlopen(req, timeout=45) as resp:
                data = resp.read(MAX_STEP_FETCH_BYTES + 1)
                if len(data) > MAX_STEP_FETCH_BYTES:
                    raise ValueError(f"{url} exceeds {MAX_STEP_FETCH_BYTES} bytes")
                break
        except OSError as err:
            retry_after: float | None = None
            if isinstance(err, urllib.error.HTTPError):
                hdr = err.headers.get("Retry-After") if err.headers is not None else None
                err.close()
                if err.code not in {408, 429, 500, 502, 503, 504}:
                    raise
                if hdr is not None:
                    try:
                        retry_after = min(120.0, max(1.0, float(hdr)))
                    except ValueError:
                        retry_after = None
            if delay is None:
                raise
            wait = retry_after if retry_after is not None else (delay + random.uniform(0.0, 0.5 * delay))
            print(f"  [{fid}] download retry in {wait:.1f}s ({err})", file=sys.stderr, flush=True)
            time.sleep(wait)

    got = hashlib.sha256(data).hexdigest()
    if got != digest:
        raise ValueError(f"SHA-256 mismatch for {url}: expected {digest}, got {got}")
    if cached is not None:
        tmp = cache_dir / f".{fid}.{os.getpid()}.tmp"
        tmp.write_bytes(data)
        os.replace(tmp, cached)
    dest.write_bytes(data)


def _check_corpus_item(
    item: tuple[str, str],
    partup: Path,
    cache_dir: Path | None,
    local_dir: Path | None,
    timeout_s: float,
    vol_tol_pct: float,
) -> dict:
    fid, digest = item
    t0 = time.monotonic()
    with tempfile.TemporaryDirectory(prefix=f"partup_occt_{fid}_") as tmp:
        td = Path(tmp)
        in_step = td / "input.step"
        _fetch_verified(fid, digest, in_step, cache_dir, local_dir)
        part_f = td / "pass.part"
        out_step = td / "pass.step"
        part_f.write_text('partdown 2\npart "Passthrough" {\n  stock = import("input.step")\n}\n')

        try:
            bp = build_part(partup, part_f, out_step)
        except subprocess.TimeoutExpired:
            return {"fid": fid, "ok": False, "error": "partup build timed out after 180s"}
        if bp.returncode != 0 or not out_step.is_file():
            return {"fid": fid, "ok": False, "error": f"partup build failed: {bp.stderr.strip()[:200]}"}

        occt = validate_step_subprocess(
            out_step, timeout_s=timeout_s, strict_brep=False, ref_step_path=in_step
        )
        elapsed = round(time.monotonic() - t0, 2)
        if not occt.get("ok"):
            return {"fid": fid, "ok": False, "elapsed_s": elapsed, "error": occt.get("error", "OCCT failed")}

        in_vol_raw = float(occt.get("ref_volume_mm3") or 0.0)
        if not math.isfinite(in_vol_raw) or abs(in_vol_raw) <= 0.0:
            return {
                "fid": fid,
                "ok": False,
                "elapsed_s": elapsed,
                "error": f"invalid OCCT reference volume {in_vol_raw} on input.step",
            }
        in_vol = abs(in_vol_raw)
        out_vol = float(occt["volume_mm3"])
        vol_drift = (out_vol - in_vol) / in_vol * 100.0
        if abs(vol_drift) > vol_tol_pct:
            return {
                "fid": fid,
                "ok": False,
                "elapsed_s": elapsed,
                "error": f"OCCT volume drift {vol_drift:+.4f}% exceeds +/-{vol_tol_pct:.2f}%",
            }
        return {
            "fid": fid,
            "ok": True,
            "faces": occt["faces"],
            "triangles": occt["triangles"],
            "vol_drift_pct": round(vol_drift, 4),
            "elapsed_s": elapsed,
        }


def run_public_corpus(
    partup: Path,
    cache_dir: Path | None,
    local_dir: Path | None,
    jobs: int,
    timeout_s: float,
    vol_tol_pct: float,
) -> None:
    print(
        f"\n=== Running 32-solid public STEP passthrough OCCT gate (jobs={jobs}, timeout={timeout_s:.0f}s) ===",
        flush=True,
    )
    results: list[dict] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futs = [
            pool.submit(_check_corpus_item, item, partup, cache_dir, local_dir, timeout_s, vol_tol_pct)
            for item in PUBLIC_32_INPUTS
        ]
        for fut in concurrent.futures.as_completed(futs):
            r = fut.result()
            results.append(r)
            if r["ok"]:
                print(
                    f"  [{r['fid']}] PASS  faces={r['faces']:<4d} tris={r['triangles']:<7d} "
                    f"dVol={r['vol_drift_pct']:+.4f}% ({r['elapsed_s']:.1f}s)",
                    flush=True,
                )
            else:
                print(f"  [{r['fid']}] FAIL  {r['error']} ({r.get('elapsed_s', 0):.1f}s)", flush=True)

    results.sort(key=lambda x: int(x["fid"]))
    fails = [r for r in results if not r["ok"]]
    print(f"\nPublic STEP OCCT round-trip summary: {len(results) - len(fails)}/{len(results)} PASS", flush=True)
    if fails:
        raise SystemExit(1)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--partup", type=Path, default=DEFAULT_PARTUP)
    ap.add_argument("--controls", action="store_true", help="Run synthetic + example OCCT controls")
    ap.add_argument("--public-corpus", action="store_true", help="Run 32-input public STEP passthrough OCCT gate")
    ap.add_argument("--cache", type=Path, default=None, help="Cache directory for downloaded public STEP inputs")
    ap.add_argument("--local-fixture-cache", type=Path, default=None, help="Optional pre-populated <dir>/<id>/input.step")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--mesh-timeout", type=float, default=90.0)
    ap.add_argument("--vol-tol-pct", type=float, default=0.5)
    ap.add_argument("--worker-step", type=Path, default=None, help=argparse.SUPPRESS)
    ap.add_argument("--worker-ref-step", type=Path, default=None, help=argparse.SUPPRESS)
    ap.add_argument("--worker-strict-brep", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.worker_step is not None:
        res = _occt_validate_worker(
            str(args.worker_step),
            args.worker_strict_brep,
            str(args.worker_ref_step) if args.worker_ref_step else None,
        )
        print(json.dumps(res), flush=True)
        return 0

    partup = args.partup.resolve()
    if not partup.is_file():
        print(f"ERROR: partup binary not found: {partup}", file=sys.stderr)
        return 2

    run_ctrl = args.controls or not args.public_corpus
    if run_ctrl:
        run_controls(partup)
    if args.public_corpus:
        run_public_corpus(
            partup,
            args.cache,
            args.local_fixture_cache,
            args.jobs,
            args.mesh_timeout,
            args.vol_tol_pct,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
