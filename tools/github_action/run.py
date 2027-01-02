#!/usr/bin/env python3
"""Zero-config PartUp GitHub Action orchestrator (100% Python stdlib).

Discovers Partdown ``.part`` / ``.asm`` files, builds STEP / STL / 3MF exports
and multi-view technical renders, runs geometric/DFM audits and parametric
bounds checks, computes base-vs-head ``partup diff`` + ``specify-pmi diff`` on
pull requests, publishes preview PNGs atomically to an orphan branch
(``_partup-previews``) without touching the working tree, emits inline GitHub
file/line annotations, writes ``bom.csv`` & ``report.json``, and posts/updates
a sticky PR engineering review comment.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

# Ensure sibling modules import cleanly whether invoked as script or module
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from discovery import DesignFile, discover_designs, find_affected_designs, is_safe_repo_file  # noqa: E402
from git_ops import (  # noqa: E402
    checkout_base_worktree,
    commit_outputs_to_branch,
    get_changed_files,
    get_short_sha,
    prune_pr_previews,
    publish_preview_images,
)
from markdown_report import (  # noqa: E402
    MAX_GITHUB_COMMENT_CHARS,
    render_markdown_report,
    upsert_pr_comment,
)
from playground import DEFAULT_PLAYGROUND_URL, build_playground_url  # noqa: E402
from stl_to_3mf import stl_to_3mf  # noqa: E402

VALID_FORMATS = ("step", "stl", "3mf")
MAX_AUTO_BOUNDS_PARTS = 20
MAX_POSE_RENDERS = 4


def _env_bool(name: str, default: bool) -> bool:
    raw = os.environ.get(name)
    if raw is None or raw.strip() == "":
        return default
    return raw.strip().lower() in ("1", "true", "yes", "on")


def _parse_formats(raw: str) -> List[str]:
    out: List[str] = []
    for tok in (raw or "").replace(";", ",").replace(" ", ",").split(","):
        cleaned = tok.strip().lower()
        if cleaned in VALID_FORMATS and cleaned not in out:
            out.append(cleaned)
    return out


# ---------------------------------------------------------------------------
# GitHub Actions workflow commands & outputs
# ---------------------------------------------------------------------------


def escape_gha_data(value: str) -> str:
    return (
        str(value)
        .replace("%", "%25")
        .replace("\r", "%0D")
        .replace("\n", "%0A")
    )


def escape_gha_property(value: str) -> str:
    return (
        escape_gha_data(value)
        .replace(":", "%3A")
        .replace(",", "%2C")
    )


def format_gha_annotation(
    level: str,
    message: str,
    *,
    file: Optional[str] = None,
    line: Optional[int] = None,
    col: Optional[int] = None,
    title: Optional[str] = None,
) -> str:
    props: List[str] = []
    if file:
        props.append(f"file={escape_gha_property(file)}")
    if line is not None and line > 0:
        props.append(f"line={int(line)}")
    if col is not None and col > 0:
        props.append(f"col={int(col)}")
    if title:
        props.append(f"title={escape_gha_property(title)}")
    prop_str = (" " + ",".join(props)) if props else ""
    return f"::{level}{prop_str}::{escape_gha_data(message)}"


def emit_annotation(
    level: str,
    message: str,
    *,
    file: Optional[str] = None,
    line: Optional[int] = None,
    col: Optional[int] = None,
    title: Optional[str] = None,
) -> None:
    print(
        format_gha_annotation(level, message, file=file, line=line, col=col, title=title),
        flush=True,
    )


def write_github_outputs(outputs: Dict[str, str]) -> None:
    out_path = os.environ.get("GITHUB_OUTPUT")
    if not out_path:
        return
    with open(out_path, "a", encoding="utf-8") as fh:
        for key, val in outputs.items():
            text = str(val)
            if "\n" in text:
                delim = "PARTUP_EOF_9F3A"
                while delim in text:
                    delim += "X"
                fh.write(f"{key}<<{delim}\n{text}\n{delim}\n")
            else:
                fh.write(f"{key}={text}\n")


def write_step_summary(markdown: str) -> None:
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if not summary_path:
        return
    with open(summary_path, "a", encoding="utf-8") as fh:
        fh.write(markdown)
        if not markdown.endswith("\n"):
            fh.write("\n")


# ---------------------------------------------------------------------------
# Subprocess wrappers for `partup` & `specify-pmi`
# ---------------------------------------------------------------------------


def _parse_json_output(stdout: str) -> Optional[Dict[str, Any]]:
    text = (stdout or "").strip()
    if not text:
        return None
    try:
        parsed = json.loads(text)
        return parsed if isinstance(parsed, dict) else None
    except json.JSONDecodeError:
        # Try parsing last JSON object line in case stray log preceded stdout
        for line in reversed(text.splitlines()):
            s = line.strip()
            if s.startswith("{") and s.endswith("}"):
                try:
                    parsed = json.loads(s)
                    if isinstance(parsed, dict):
                        return parsed
                except json.JSONDecodeError:
                    continue
    return None


def run_partup(
    partup_bin: str,
    args: Sequence[str],
    *,
    cwd: Path,
) -> Tuple[int, Optional[Dict[str, Any]], str, str]:
    proc = subprocess.run(
        [partup_bin, *args],
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    payload = _parse_json_output(proc.stdout)
    return proc.returncode, payload, proc.stdout, proc.stderr


def probe_partup(partup_bin: str, cwd: Path) -> Tuple[str, bool, bool]:
    """Return ``(version_string, supports_native_3mf, supports_format_3mf)``."""
    ver_proc = subprocess.run(
        [partup_bin, "--version"],
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=False,
    )
    version = ver_proc.stdout.strip() or "unknown"
    help_proc = subprocess.run(
        [partup_bin, "build", "--help"],
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=False,
    )
    help_text = help_proc.stdout + "\n" + help_proc.stderr
    supports_3mf = "--3mf" in help_text
    supports_format_3mf = bool(re.search(r"--format[^\n]*\b3mf\b", help_text))
    return version, supports_3mf, supports_format_3mf


def resolve_specify_bin() -> Tuple[Optional[str], Optional[str]]:
    candidate = os.environ.get("SPECIFY_BIN", "").strip()
    via_bare_specify = False
    if candidate:
        if Path(candidate).is_file() or shutil.which(candidate):
            bin_path = candidate
        else:
            return None, None
    else:
        bin_path = shutil.which("specify-pmi")
        if not bin_path:
            bin_path = shutil.which("specify")
            via_bare_specify = bool(bin_path)
        if not bin_path:
            return None, None

    try:
        if via_bare_specify:
            # Guard against unrelated CLIs named `specify` on PATH
            help_proc = subprocess.run(
                [bin_path, "diff", "--help"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            help_out = (help_proc.stdout + "\n" + help_proc.stderr).lower()
            if help_proc.returncode != 0 or not ("step" in help_out or "pmi" in help_out):
                return None, None

        ver_proc = subprocess.run(
            [bin_path, "--version"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            check=False,
        )
    except OSError:
        return None, None

    version = (ver_proc.stdout.strip() or ver_proc.stderr.strip() or "installed").splitlines()[0]
    return bin_path, version


# ---------------------------------------------------------------------------
# Event metadata loading
# ---------------------------------------------------------------------------


@dataclass
class ActionConfig:
    repo_root: Path
    output_dir: Path
    paths: str
    exclude: str
    formats: List[str]
    comment: bool
    preview_branch: str
    commit_outputs: bool
    specify_diff: bool
    audit: bool
    fail_on_error: bool
    fail_on_audit: bool
    verify_bounds: bool
    playground_url: str
    partup_bin: str
    artifact_name: str
    github_token: str
    event_name: str
    event_payload: Dict[str, Any]
    repository: str
    server_url: str
    api_url: str
    git_ref: str
    cleanup_only: bool


def load_event_payload() -> Dict[str, Any]:
    event_path = os.environ.get("GITHUB_EVENT_PATH", "").strip()
    if not event_path or not Path(event_path).is_file():
        return {}
    try:
        return json.loads(Path(event_path).read_text(encoding="utf-8"))
    except Exception:
        return {}


def load_config(argv: Optional[Sequence[str]] = None) -> ActionConfig:
    parser = argparse.ArgumentParser(description="PartUp GitHub Action runner")
    parser.add_argument("--repo-root", default=os.environ.get("GITHUB_WORKSPACE") or os.getcwd())
    parser.add_argument("--output-dir", default=os.environ.get("INPUT_OUTPUT_DIR") or "build")
    parser.add_argument("--partup-bin", default=os.environ.get("PARTUP_BIN") or os.environ.get("INPUT_PARTUP_BIN") or "partup")
    parser.add_argument("--cleanup", action="store_true", help="Only prune previews for a closed PR")
    ns = parser.parse_args(argv)

    repo_root = Path(ns.repo_root).resolve()
    raw_out = Path(ns.output_dir)
    output_dir = raw_out if raw_out.is_absolute() else (repo_root / raw_out)
    formats = _parse_formats(os.environ.get("INPUT_FORMATS", "step,stl,3mf"))
    event_payload = load_event_payload()

    return ActionConfig(
        repo_root=repo_root,
        output_dir=output_dir,
        paths=os.environ.get("INPUT_PATHS", ""),
        exclude=os.environ.get("INPUT_EXCLUDE", ""),
        formats=formats,
        comment=_env_bool("INPUT_COMMENT", True),
        preview_branch=os.environ.get("INPUT_PREVIEW_BRANCH", "_partup-previews").strip(),
        commit_outputs=_env_bool("INPUT_COMMIT_OUTPUTS", False),
        specify_diff=_env_bool("INPUT_SPECIFY_DIFF", True),
        audit=_env_bool("INPUT_AUDIT", True),
        fail_on_error=_env_bool("INPUT_FAIL_ON_ERROR", True),
        fail_on_audit=_env_bool("INPUT_FAIL_ON_AUDIT", False),
        verify_bounds=_env_bool("INPUT_VERIFY_BOUNDS", True),
        playground_url=os.environ.get("INPUT_PLAYGROUND_URL", DEFAULT_PLAYGROUND_URL),
        partup_bin=ns.partup_bin,
        artifact_name=os.environ.get("INPUT_ARTIFACT_NAME", "partup-build").strip(),
        github_token=os.environ.get("INPUT_GITHUB_TOKEN") or os.environ.get("GITHUB_TOKEN") or "",
        event_name=os.environ.get("GITHUB_EVENT_NAME", "").strip(),
        event_payload=event_payload,
        repository=os.environ.get("GITHUB_REPOSITORY", "").strip(),
        server_url=os.environ.get("GITHUB_SERVER_URL", "https://github.com").strip(),
        api_url=os.environ.get("GITHUB_API_URL", "https://api.github.com").strip(),
        git_ref=os.environ.get("GITHUB_REF", "").strip(),
        cleanup_only=bool(ns.cleanup) or _env_bool("PARTUP_ACTION_CLEANUP", False),
    )


def _pr_context(cfg: ActionConfig) -> Tuple[Optional[int], Optional[str], Optional[str]]:
    """Return ``(pr_number, base_sha, action)`` when running on a PR event."""
    pr = cfg.event_payload.get("pull_request")
    if not isinstance(pr, dict):
        return None, None, cfg.event_payload.get("action")
    num = pr.get("number") or cfg.event_payload.get("number")
    base_sha = (pr.get("base") or {}).get("sha")
    action = cfg.event_payload.get("action")
    try:
        pr_num = int(num) if num is not None else None
    except (TypeError, ValueError):
        pr_num = None
    return pr_num, (str(base_sha) if base_sha else None), (str(action) if action else None)


# ---------------------------------------------------------------------------
# Build, Audit, Info, Survey, Bounds, & Diff execution
# ---------------------------------------------------------------------------


def _rel_display_path(file_str: Optional[str], fallback_rel: str, repo_root: Path) -> str:
    if not file_str:
        return fallback_rel
    p = Path(file_str)
    if p.is_absolute():
        try:
            return p.resolve().relative_to(repo_root).as_posix()
        except ValueError:
            return fallback_rel
    return file_str.replace("\\", "/")


def _emit_diagnostics(
    payload: Optional[Dict[str, Any]],
    rel_path: str,
    repo_root: Path,
    *,
    stderr_fallback: str = "",
) -> Tuple[List[Dict[str, Any]], List[str]]:
    errors: List[Dict[str, Any]] = []
    warnings: List[str] = []
    if payload:
        for err in payload.get("errors") or []:
            if isinstance(err, dict):
                e_file = _rel_display_path(err.get("file"), rel_path, repo_root)
                e_line = err.get("line")
                e_col = err.get("column")
                e_code = err.get("code") or "E_PARTUP"
                e_msg = str(err.get("message") or "PartUp build failed")
                e_hint = err.get("hint")
                full_msg = f"{e_msg} (Hint: {e_hint})" if e_hint else e_msg
                emit_annotation(
                    "error",
                    full_msg,
                    file=e_file,
                    line=e_line if isinstance(e_line, int) else None,
                    col=e_col if isinstance(e_col, int) else None,
                    title=f"PartUp {e_code}",
                )
                errors.append(
                    {
                        "file": e_file,
                        "line": e_line,
                        "column": e_col,
                        "code": e_code,
                        "message": e_msg,
                        "hint": e_hint,
                    }
                )
        for w in payload.get("warnings") or []:
            if isinstance(w, str) and w.strip():
                warnings.append(w.strip())
    if not errors and stderr_fallback.strip():
        msg = stderr_fallback.strip().splitlines()[0]
        emit_annotation("error", msg, file=rel_path, title="PartUp Error")
        errors.append({"file": rel_path, "code": "E_PARTUP", "message": msg})
    return errors, warnings


def _cutout_spec_from_bbox(
    bbox_min: Optional[Sequence[float]],
    bbox_max: Optional[Sequence[float]],
) -> str:
    if bbox_min and bbox_max and len(bbox_min) == 3 and len(bbox_max) == 3:
        cx = 0.5 * (float(bbox_min[0]) + float(bbox_max[0]))
        cy = 0.5 * (float(bbox_min[1]) + float(bbox_max[1]))
        cz = 0.5 * (float(bbox_min[2]) + float(bbox_max[2]))
        return f"+x={cx:.3f},-y={cy:.3f},+z={cz:.3f}"
    return "+x,-y,+z"


def _safe_filename_segment(name: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "_", name).strip("_")
    return cleaned or "pose"


def build_design(
    design: DesignFile,
    cfg: ActionConfig,
    *,
    supports_native_3mf: bool,
    supports_format_3mf: bool,
    need_temp_step_for_diff: bool,
    temp_dir: Path,
) -> Tuple[Dict[str, Any], Dict[str, Path]]:
    """Build a single design and return ``(design_record, {render_key: png_path})``."""
    rel = design.rel_path
    stem = design.output_stem
    out = cfg.output_dir

    want_step = "step" in cfg.formats
    want_stl = "stl" in cfg.formats
    want_3mf = "3mf" in cfg.formats

    step_path = (out / "step" / f"{stem}.step") if want_step else (
        (temp_dir / "head_step" / f"{stem}.step") if need_temp_step_for_diff else None
    )
    stl_path = (out / "stl" / f"{stem}.stl") if want_stl else (
        (temp_dir / "tmp_stl" / f"{stem}.stl") if (want_3mf and not supports_native_3mf) else None
    )
    threemf_path = (out / "3mf" / f"{stem}.3mf") if want_3mf else None
    sheet_png = out / "renders" / f"{stem}.sheet.png"
    cutout_png = out / "renders" / f"{stem}.cutout.png"
    explode_png = out / "renders" / f"{stem}.explode.png"

    for p in (step_path, stl_path, threemf_path, sheet_png):
        if p is not None:
            p.parent.mkdir(parents=True, exist_ok=True)

    render_files: Dict[str, Path] = {}
    render_keys: Dict[str, str] = {}
    outputs_written: Dict[str, str] = {}

    # 1. Primary single-pass `partup build`
    build_args: List[str] = ["build", str(design.abs_path)]
    if step_path is not None:
        build_args.extend(["-o", str(step_path)])
        if stl_path is not None:
            build_args.extend(["--stl", str(stl_path)])
        if threemf_path is not None and supports_native_3mf:
            build_args.extend(["--3mf", str(threemf_path)])
    elif stl_path is not None:
        build_args.extend(["-o", str(stl_path), "--format", "stl"])
        if threemf_path is not None and supports_native_3mf:
            build_args.extend(["--3mf", str(threemf_path)])
    elif threemf_path is not None and supports_native_3mf:
        build_args.extend(["-o", str(threemf_path)])
        if supports_format_3mf:
            build_args.extend(["--format", "3mf"])
    else:
        # Formats empty: fall back to `partup check` (and render sheet separately below)
        build_args = ["check", str(design.abs_path)]

    if build_args[0] == "build":
        build_args.extend(["--render", str(sheet_png), "--view", "sheet", "--info", "--force"])
    if cfg.audit:
        build_args.append("--audit")
    build_args.append("--json")

    rc, build_json, _stdout, stderr = run_partup(cfg.partup_bin, build_args, cwd=cfg.repo_root)
    errors, warnings = _emit_diagnostics(build_json, rel, cfg.repo_root, stderr_fallback=stderr)
    ok = rc == 0 and bool(build_json and build_json.get("ok", True)) and not errors

    record: Dict[str, Any] = {
        "rel_path": rel,
        "rel_stem": design.rel_stem,
        "output_stem": stem,
        "kind": design.kind,
        "ok": ok,
        "name": (build_json or {}).get("name") or design.declared_name or stem,
        "depends_on": design.depends_on,
        "used_by": design.used_by,
        "color": design.color,
        "material_hint": design.material_hint,
        "designation_hint": design.designation_hint,
        "bought_hint": design.bought_hint,
        "print_hint": design.print_hint,
        "errors": errors,
        "warnings": warnings,
        "outputs": outputs_written,
        "render_keys": render_keys,
        "threads": list(design.thread_hints),
        "pmi_counts": {},
    }

    if not ok:
        return record, render_files

    # When formats was empty (`partup check`), render sheet preview explicitly
    if build_args[0] == "check":
        sh_rc, _, _, _ = run_partup(
            cfg.partup_bin,
            [
                "render",
                str(design.abs_path),
                "-o",
                str(sheet_png),
                "--view",
                "sheet",
                "--force",
                "--json",
            ],
            cwd=cfg.repo_root,
        )
        if sh_rc != 0 and sheet_png.is_file():
            sheet_png.unlink()

    if want_step and step_path and step_path.is_file():
        outputs_written["step"] = step_path.relative_to(out).as_posix()
    if step_path and step_path.is_file():
        record["_step_abs_path"] = str(step_path)
    if want_stl and stl_path and stl_path.is_file():
        outputs_written["stl"] = stl_path.relative_to(out).as_posix()
    if sheet_png.is_file():
        key = f"renders/{stem}.sheet.png"
        render_files[key] = sheet_png
        render_keys["sheet"] = key
        outputs_written["sheet_png"] = key

    # 2. Fallback STL -> 3MF conversion when installed partup predates native --3mf
    if threemf_path is not None:
        if supports_native_3mf and threemf_path.is_file():
            outputs_written["3mf"] = threemf_path.relative_to(out).as_posix()
            record["3mf_generator"] = "partup-native"
        elif stl_path is not None and stl_path.is_file():
            try:
                verts, tris = stl_to_3mf(
                    stl_path,
                    threemf_path,
                    name=record["name"],
                    color=design.color,
                    material=design.material_hint,
                )
                outputs_written["3mf"] = threemf_path.relative_to(out).as_posix()
                record["3mf_generator"] = "python-stl-fallback"
                record["3mf_stats"] = {"vertices": verts, "triangles": tris}
            except Exception as exc:
                emit_annotation(
                    "warning",
                    f"3MF fallback conversion failed: {exc}",
                    file=rel,
                    title="PartUp 3MF",
                )

    # Copy build metrics
    if build_json:
        for k in (
            "partdown_version",
            "dimensions_mm",
            "bbox_min_mm",
            "bbox_max_mm",
            "volume_mm3",
            "solids",
            "faces",
            "topology",
            "mass_g",
            "mass_lb",
            "density_kg_m3",
            "center_of_mass_mm",
            "mass_coverage",
            "procurement",
            "audit",
        ):
            if k in build_json and build_json[k] is not None:
                record[k] = build_json[k]

    # 3. `partup info --json` for parameters (with range bounds), poses, has_pmi, procurement
    info_rc, info_json, _, _ = run_partup(
        cfg.partup_bin, ["info", str(design.abs_path), "--json"], cwd=cfg.repo_root
    )
    if info_rc == 0 and info_json:
        record["parameters"] = info_json.get("parameters") or []
        record["has_pmi"] = bool(info_json.get("has_pmi", False))
        if info_json.get("poses"):
            record["poses"] = info_json["poses"]
        if info_json.get("procurement") and not record.get("procurement"):
            record["procurement"] = info_json["procurement"]
        if info_json.get("mass_g") is not None and record.get("mass_g") is None:
            record["mass_g"] = info_json["mass_g"]
        if info_json.get("density_kg_m3") is not None and record.get("density_kg_m3") is None:
            record["density_kg_m3"] = info_json["density_kg_m3"]

    proc = record.get("procurement") or {}
    if proc.get("designation"):
        record["designation"] = proc["designation"]
    elif design.designation_hint:
        record["designation"] = design.designation_hint

    # Extract material name from procurement primary route if present
    routes = proc.get("routes") or []
    if routes and isinstance(routes[0], dict):
        rmat = routes[0].get("material") or routes[0].get("planned_material")
        if isinstance(rmat, dict) and rmat.get("name"):
            record["material"] = rmat["name"]
    if not record.get("material") and design.material_hint:
        record["material"] = design.material_hint

    # 4. Run `partup audit --assembly --json` explicitly on assemblies when audit enabled and not present
    if cfg.audit and not record.get("audit"):
        audit_args = ["audit", str(design.abs_path), "--json"]
        if design.kind == "assembly":
            audit_args.insert(2, "--assembly")
        a_rc, a_json, _, _ = run_partup(cfg.partup_bin, audit_args, cwd=cfg.repo_root)
        if a_rc == 0 and a_json:
            record["audit"] = a_json

    # Emit inline GitHub annotations for audit findings
    audit_data = record.get("audit") or {}
    for aw in audit_data.get("warnings") or []:
        if not isinstance(aw, dict):
            continue
        sev = str(aw.get("severity") or "warning").lower()
        gh_level = "error" if sev == "error" else "warning"
        code = aw.get("code") or "AUDIT"
        msg = aw.get("message") or ""
        emit_annotation(
            gh_level,
            f"[{code}] {msg}",
            file=rel,
            title=f"PartUp Audit ({code})",
        )

    # 5. Fast `partup survey` on built STEP for AP242 semantic PMI & threads
    if design.kind == "part" and step_path and step_path.is_file():
        s_rc, s_json, _, _ = run_partup(
            cfg.partup_bin, ["survey", str(step_path), "--json"], cwd=cfg.repo_root
        )
        if s_rc == 0 and s_json:
            pmi = s_json.get("pmi") or {}
            if pmi.get("material"):
                record["material"] = pmi["material"]
            if pmi.get("has_pmi"):
                record["has_pmi"] = True
            survey_threads = [
                t.get("summary")
                for t in (pmi.get("threads") or [])
                if isinstance(t, dict) and t.get("summary")
            ]
            if survey_threads:
                record["threads"] = survey_threads
            record["pmi_counts"] = {
                "datums": len(pmi.get("datums") or []),
                "dimensions": len(pmi.get("dimensions") or []),
                "tolerances": len(pmi.get("tolerances") or []),
                "threads": len(pmi.get("threads") or []),
            }

    # 6. Additional renders: cutaway for parts, exploded + declared poses for assemblies
    if design.kind == "part":
        cut_spec = _cutout_spec_from_bbox(record.get("bbox_min_mm"), record.get("bbox_max_mm"))
        c_rc, _, _, _ = run_partup(
            cfg.partup_bin,
            [
                "render",
                str(design.abs_path),
                "-o",
                str(cutout_png),
                "--view",
                "iso",
                "--cutout",
                cut_spec,
                "--force",
                "--json",
            ],
            cwd=cfg.repo_root,
        )
        if c_rc == 0 and cutout_png.is_file():
            key = f"renders/{stem}.cutout.png"
            render_files[key] = cutout_png
            render_keys["cutout"] = key
            outputs_written["cutout_png"] = key
    else:
        # Assembly exploded view
        e_rc, _, _, _ = run_partup(
            cfg.partup_bin,
            [
                "render",
                str(design.abs_path),
                "-o",
                str(explode_png),
                "--view",
                "iso",
                "--explode",
                "0.35",
                "--force",
                "--json",
            ],
            cwd=cfg.repo_root,
        )
        if e_rc == 0 and explode_png.is_file():
            key = f"renders/{stem}.explode.png"
            render_files[key] = explode_png
            render_keys["explode"] = key
            outputs_written["explode_png"] = key

        # Verify all declared poses and render up to MAX_POSE_RENDERS
        poses = record.get("poses") or {}
        if isinstance(poses, dict) and poses:
            pcheck_rc, pcheck_json, _, pcheck_err = run_partup(
                cfg.partup_bin,
                ["check", str(design.abs_path), "--pose", "all", "--json"],
                cwd=cfg.repo_root,
            )
            if pcheck_rc != 0:
                p_errs, _ = _emit_diagnostics(
                    pcheck_json, rel, cfg.repo_root, stderr_fallback=pcheck_err
                )
                record["errors"].extend(p_errs)
                record["ok"] = False

            for pose_name in sorted(poses.keys())[:MAX_POSE_RENDERS]:
                safe_pose = _safe_filename_segment(pose_name)
                pose_png = out / "renders" / f"{stem}.pose-{safe_pose}.png"
                pose_png.parent.mkdir(parents=True, exist_ok=True)
                pr_rc, _, _, _ = run_partup(
                    cfg.partup_bin,
                    [
                        "render",
                        str(design.abs_path),
                        "--pose",
                        pose_name,
                        "-o",
                        str(pose_png),
                        "--view",
                        "iso",
                        "--force",
                        "--json",
                    ],
                    cwd=cfg.repo_root,
                )
                if pr_rc == 0 and pose_png.is_file():
                    key = f"renders/{stem}.pose-{safe_pose}.png"
                    render_files[key] = pose_png
                    render_keys[f"pose:{pose_name}"] = key

    # 7. 1-click 3D Playground deep-link for standalone `.part` files (never follow symlinks)
    source_text = ""
    if is_safe_repo_file(cfg.repo_root / design.rel_path, cfg.repo_root):
        try:
            source_text = design.abs_path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            source_text = ""
    pg_url = (
        build_playground_url(
            source_text,
            base_url=cfg.playground_url,
            is_assembly=(design.kind == "assembly"),
            has_local_imports=bool(design.local_imports),
        )
        if source_text
        else None
    )
    if pg_url:
        record["playground_url"] = pg_url

    return record, render_files


def verify_parameter_bounds(
    designs: Sequence[DesignFile],
    records_by_rel: Dict[str, Dict[str, Any]],
    affected_rels: Set[str],
    cfg: ActionConfig,
) -> List[Dict[str, Any]]:
    """Test declared ``param`` ``min`` and ``max`` bounds via ``partup check --set``."""
    if not cfg.verify_bounds:
        return []

    part_designs = [d for d in designs if d.kind == "part"]
    if affected_rels:
        targets = [d for d in part_designs if d.rel_path in affected_rels]
    elif len(part_designs) <= MAX_AUTO_BOUNDS_PARTS:
        targets = part_designs
    else:
        targets = []

    results: List[Dict[str, Any]] = []
    for design in targets:
        rec = records_by_rel.get(design.rel_path)
        if not rec or not rec.get("ok"):
            continue
        for param in rec.get("parameters") or []:
            if not isinstance(param, dict):
                continue
            rng = param.get("range")
            if not isinstance(rng, list) or len(rng) != 2:
                continue
            p_name = str(param.get("name") or "").strip()
            if not p_name:
                continue
            default_val = param.get("default")
            lo, hi = rng[0], rng[1]
            for bound_label, bound_val in (("min", lo), ("max", hi)):
                if default_val is not None and bound_val == default_val:
                    # Default already built cleanly above
                    results.append(
                        {
                            "rel_path": design.rel_path,
                            "param": p_name,
                            "bound": bound_label,
                            "value": bound_val,
                            "ok": True,
                            "skipped_equals_default": True,
                        }
                    )
                    continue
                rc, payload, _, stderr = run_partup(
                    cfg.partup_bin,
                    ["check", str(design.abs_path), "--set", f"{p_name}={bound_val}", "--json"],
                    cwd=cfg.repo_root,
                )
                ok = rc == 0 and bool(payload and payload.get("ok", True))
                err_msg: Optional[str] = None
                if not ok:
                    if payload and payload.get("errors"):
                        first = payload["errors"][0]
                        err_msg = str(first.get("message") or "Parameter bound check failed")
                        emit_annotation(
                            "warning",
                            f"Parametric bound `{p_name}={bound_val}` ({bound_label}) failed: {err_msg}",
                            file=design.rel_path,
                            line=first.get("line") if isinstance(first.get("line"), int) else None,
                            col=first.get("column") if isinstance(first.get("column"), int) else None,
                            title="PartUp Param Bounds",
                        )
                    else:
                        err_msg = (stderr.strip() or "Check failed").splitlines()[0]
                        emit_annotation(
                            "warning",
                            f"Parametric bound `{p_name}={bound_val}` ({bound_label}) failed: {err_msg}",
                            file=design.rel_path,
                            title="PartUp Param Bounds",
                        )
                results.append(
                    {
                        "rel_path": design.rel_path,
                        "param": p_name,
                        "bound": bound_label,
                        "value": bound_val,
                        "ok": ok,
                        "error": err_msg,
                    }
                )
    return results


def run_pr_diffs(
    designs: Sequence[DesignFile],
    records_by_rel: Dict[str, Dict[str, Any]],
    affected_rels: Sequence[str],
    base_sha: str,
    cfg: ActionConfig,
    *,
    specify_bin: Optional[str],
    temp_dir: Path,
) -> Tuple[List[Dict[str, Any]], Dict[str, Path]]:
    """Compile affected designs at ``base_sha`` and run ``partup diff`` + ``specify-pmi diff``."""
    diffs: List[Dict[str, Any]] = []
    diff_images: Dict[str, Path] = {}
    if not affected_rels:
        return diffs, diff_images

    by_rel = {d.rel_path: d for d in designs}
    diffs_dir = cfg.output_dir / "diffs"
    diffs_dir.mkdir(parents=True, exist_ok=True)

    with checkout_base_worktree(
        cfg.repo_root, base_sha, token=cfg.github_token, server_url=cfg.server_url
    ) as base_wt:
        for rel in affected_rels:
            design = by_rel.get(rel)
            head_rec = records_by_rel.get(rel)
            if not design or not head_rec or not head_rec.get("ok"):
                continue

            head_step_str = head_rec.get("_step_abs_path")
            head_step = Path(head_step_str) if head_step_str else None
            base_src = (base_wt / rel) if base_wt else None

            if not base_wt or not base_src or not is_safe_repo_file(base_src, base_wt):
                diffs.append(
                    {
                        "rel_path": rel,
                        "status": "added",
                    }
                )
                continue

            if not head_step or not head_step.is_file():
                continue

            stem = design.output_stem
            base_step = temp_dir / "base_step" / f"{stem}.step"
            base_step.parent.mkdir(parents=True, exist_ok=True)
            b_rc, b_json, _, _ = run_partup(
                cfg.partup_bin,
                ["build", str(base_src), "-o", str(base_step), "--info", "--force", "--json"],
                cwd=base_wt,
            )
            if b_rc != 0 or not base_step.is_file():
                diffs.append(
                    {
                        "rel_path": rel,
                        "status": "modified",
                        "base_build_failed": True,
                    }
                )
                continue

            diff_entry: Dict[str, Any] = {
                "rel_path": rel,
                "status": "modified",
            }
            base_mass = (b_json or {}).get("mass_g")
            head_mass = head_rec.get("mass_g")
            if base_mass is not None and head_mass is not None:
                diff_entry["delta_mass_g"] = float(head_mass) - float(base_mass)

            # 1. `partup diff` (volume/bbox/surfaces/ranked features/PMI + visual PNG)
            pdiff_png = diffs_dir / f"{stem}.partup-diff.png"
            pdiff_png.parent.mkdir(parents=True, exist_ok=True)
            d_rc, d_json, _, _ = run_partup(
                cfg.partup_bin,
                [
                    "diff",
                    str(base_step),
                    str(head_step),
                    "--render",
                    str(pdiff_png),
                    "--view",
                    "iso",
                    "--force",
                    "--json",
                ],
                cwd=cfg.repo_root,
            )
            if d_rc == 0 and d_json:
                diff_entry["partup_diff"] = d_json
            if pdiff_png.is_file():
                key = f"diffs/{stem}.partup-diff.png"
                diff_images[key] = pdiff_png
                diff_entry["partup_diff_image_key"] = key

            # 2. `specify-pmi diff` (when enabled & binary available)
            if cfg.specify_diff and specify_bin:
                spec_dir = diffs_dir / f"{stem}-specify"
                shutil.rmtree(spec_dir, ignore_errors=True)
                spec_dir.mkdir(parents=True, exist_ok=True)
                try:
                    sp = subprocess.run(
                        [specify_bin, "diff", str(base_step), str(head_step), "-o", str(spec_dir)],
                        cwd=str(cfg.repo_root),
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        text=True,
                        check=False,
                    )
                    diff_entry["specify_exit_code"] = sp.returncode
                    if sp.returncode == 0:
                        rep_md = spec_dir / "report.md"
                        if rep_md.is_file():
                            diff_entry["specify_report_md"] = rep_md.read_text(
                                encoding="utf-8", errors="replace"
                            )
                        rep_json = spec_dir / "report.json"
                        if rep_json.is_file():
                            try:
                                diff_entry["specify_report"] = json.loads(
                                    rep_json.read_text(encoding="utf-8", errors="replace")
                                )
                            except json.JSONDecodeError:
                                pass
                        model_png = spec_dir / "model.png"
                        if model_png.is_file():
                            key = f"diffs/{stem}-specify/model.png"
                            diff_images[key] = model_png
                            diff_entry["specify_image_key"] = key
                except OSError as exc:
                    emit_annotation(
                        "warning",
                        f"Could not execute specify-pmi diff: {exc}",
                        file=rel,
                        title="PartUp Specify Diff",
                    )

            diffs.append(diff_entry)

    return diffs, diff_images


# ---------------------------------------------------------------------------
# BOM CSV, JSON Report, & Release Bundle
# ---------------------------------------------------------------------------


def _sanitize_csv_text(value: str) -> str:
    """Guard against spreadsheet formula injection in free-text CSV cells."""
    if value and value[0] in ("=", "+", "-", "@", "\t", "\r"):
        return "'" + value
    return value


def write_bom_csv(designs_records: Sequence[Dict[str, Any]], bom_path: Path) -> None:
    bom_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "path",
        "name",
        "kind",
        "status",
        "bought",
        "material",
        "designation",
        "density_kg_m3",
        "mass_g",
        "volume_mm3",
        "size_x_mm",
        "size_y_mm",
        "size_z_mm",
        "solids",
        "faces",
        "threads",
        "has_pmi",
        "step_file",
        "stl_file",
        "threemf_file",
        "playground_url",
    ]
    with open(bom_path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for d in designs_records:
            dims = d.get("dimensions_mm") or [None, None, None]
            proc = d.get("procurement") or {}
            outs = d.get("outputs") or {}
            writer.writerow(
                {
                    "path": _sanitize_csv_text(str(d.get("rel_path", ""))),
                    "name": _sanitize_csv_text(str(d.get("name", ""))),
                    "kind": d.get("kind", ""),
                    "status": "ok" if d.get("ok") else "failed",
                    "bought": bool(proc.get("bought") or d.get("bought_hint")),
                    "material": _sanitize_csv_text(str(d.get("material") or d.get("material_hint") or "")),
                    "designation": _sanitize_csv_text(
                        str(d.get("designation") or d.get("designation_hint") or "")
                    ),
                    "density_kg_m3": d.get("density_kg_m3") if d.get("density_kg_m3") is not None else "",
                    "mass_g": f"{d['mass_g']:.3f}" if d.get("mass_g") is not None else "",
                    "volume_mm3": f"{d['volume_mm3']:.3f}" if d.get("volume_mm3") is not None else "",
                    "size_x_mm": f"{dims[0]:.3f}" if dims[0] is not None else "",
                    "size_y_mm": f"{dims[1]:.3f}" if dims[1] is not None else "",
                    "size_z_mm": f"{dims[2]:.3f}" if dims[2] is not None else "",
                    "solids": d.get("solids") if d.get("solids") is not None else "",
                    "faces": d.get("faces") if d.get("faces") is not None else "",
                    "threads": _sanitize_csv_text("; ".join(d.get("threads") or [])),
                    "has_pmi": bool(d.get("has_pmi")),
                    "step_file": outs.get("step", ""),
                    "stl_file": outs.get("stl", ""),
                    "threemf_file": outs.get("3mf", ""),
                    "playground_url": d.get("playground_url", ""),
                }
            )


def build_release_bundle(output_dir: Path, zip_path: Path) -> Path:
    zip_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_zip = zip_path.with_suffix(".zip.tmp")
    with zipfile.ZipFile(tmp_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for file_path in sorted(output_dir.rglob("*")):
            if not file_path.is_file():
                continue
            if file_path.resolve() in (zip_path.resolve(), tmp_zip.resolve()):
                continue
            rel = file_path.relative_to(output_dir).as_posix()
            zf.write(file_path, arcname=rel)
    tmp_zip.replace(zip_path)
    return zip_path


# ---------------------------------------------------------------------------
# Main entrypoint
# ---------------------------------------------------------------------------


def main(argv: Optional[Sequence[str]] = None) -> int:
    cfg = load_config(argv)
    pr_number, base_sha, pr_action = _pr_context(cfg)

    # Cleanup mode or PR closed event: prune stale pr-<N>/ previews and exit cleanly
    if cfg.cleanup_only or (cfg.event_name == "pull_request" and pr_action == "closed"):
        if pr_number is not None and cfg.preview_branch:
            ok, err = prune_pr_previews(
                cfg.repo_root,
                preview_branch=cfg.preview_branch,
                pr_key=f"pr-{pr_number}",
                token=cfg.github_token,
                server_url=cfg.server_url,
            )
            if not ok and err:
                emit_annotation(
                    "warning",
                    f"Could not prune previews for PR #{pr_number} on {cfg.preview_branch}: {err}",
                    title="PartUp Preview Cleanup",
                )
        return 0

    if cfg.output_dir.resolve() == cfg.repo_root.resolve():
        emit_annotation(
            "error",
            "output-dir cannot be the repository root directory.",
            title="PartUp Configuration",
        )
        return 1

    try:
        partup_version, supports_native_3mf, supports_format_3mf = probe_partup(
            cfg.partup_bin, cfg.repo_root
        )
    except FileNotFoundError:
        emit_annotation(
            "error",
            f"Could not find partup executable '{cfg.partup_bin}'. Ensure partup is installed or set partup-bin.",
            title="PartUp Missing",
        )
        return 1
    specify_bin, specify_version = resolve_specify_bin() if cfg.specify_diff else (None, None)

    rel_out_dir = ""
    try:
        rel_out_dir = cfg.output_dir.resolve().relative_to(cfg.repo_root.resolve()).as_posix()
    except ValueError:
        rel_out_dir = ""

    designs = discover_designs(
        cfg.repo_root,
        paths_input=cfg.paths,
        exclude_input=cfg.exclude,
        output_dir=rel_out_dir,
    )

    cfg.output_dir.mkdir(parents=True, exist_ok=True)
    if not designs:
        emit_annotation(
            "warning",
            "No .part or .asm files discovered in repository.",
            title="PartUp Discovery",
        )

    # Determine PR changed files & affected designs
    affected_rels: List[str] = []
    if base_sha:
        changed_files = get_changed_files(
            cfg.repo_root,
            base_sha,
            "HEAD",
            token=cfg.github_token,
            server_url=cfg.server_url,
        )
        affected_rels = find_affected_designs(designs, changed_files)
    affected_set = set(affected_rels)

    records: List[Dict[str, Any]] = []
    records_by_rel: Dict[str, Dict[str, Any]] = {}
    all_preview_images: Dict[str, Path] = {}

    with tempfile.TemporaryDirectory(prefix="partup-action-") as tmp_str:
        tmp_dir = Path(tmp_str)

        for design in designs:
            need_tmp_step = bool(base_sha and design.rel_path in affected_set)
            rec, imgs = build_design(
                design,
                cfg,
                supports_native_3mf=supports_native_3mf,
                supports_format_3mf=supports_format_3mf,
                need_temp_step_for_diff=need_tmp_step,
                temp_dir=tmp_dir,
            )
            records.append(rec)
            records_by_rel[design.rel_path] = rec
            all_preview_images.update(imgs)

        # Parametric min/max bounds checks
        bounds_checks = verify_parameter_bounds(designs, records_by_rel, affected_set, cfg)

        # Base vs Head PR diffs (`partup diff` + `specify-pmi diff`)
        diffs: List[Dict[str, Any]] = []
        if base_sha and affected_rels:
            diffs, diff_imgs = run_pr_diffs(
                designs,
                records_by_rel,
                affected_rels,
                base_sha,
                cfg,
                specify_bin=specify_bin,
                temp_dir=tmp_dir,
            )
            all_preview_images.update(diff_imgs)

    # Strip internal temporary fields before serializing report.json
    for rec in records:
        rec.pop("_step_abs_path", None)

    # Publish preview PNGs to orphan branch (`_partup-previews`) on PRs (or when preview_branch set)
    preview_urls: Dict[str, str] = {}
    preview_note: Optional[str] = None
    if cfg.preview_branch and all_preview_images and (pr_number is not None or os.environ.get("PARTUP_FORCE_PUBLISH_PREVIEWS") == "true"):
        short_sha = get_short_sha(cfg.repo_root, "HEAD")
        pr_key = f"pr-{pr_number}" if pr_number is not None else "branch"
        ok_pub, urls, pub_err = publish_preview_images(
            cfg.repo_root,
            preview_branch=cfg.preview_branch,
            pr_key=pr_key,
            short_sha=short_sha,
            images=all_preview_images,
            repository=cfg.repository,
            server_url=cfg.server_url,
            token=cfg.github_token,
        )
        if ok_pub:
            preview_urls = urls
        elif pub_err:
            preview_note = (
                f"Inline preview images skipped (could not push to `{cfg.preview_branch}`; "
                "ensure `contents: write` or view renders in workflow artifact)"
            )
            emit_annotation(
                "warning",
                f"Could not push preview PNGs to '{cfg.preview_branch}': {pub_err}",
                title="PartUp Previews",
            )

    # Compute summary counts
    parts_built = sum(1 for r in records if r.get("ok") and r.get("kind") == "part")
    assemblies_built = sum(1 for r in records if r.get("ok") and r.get("kind") == "assembly")
    failed_count = sum(1 for r in records if not r.get("ok"))

    audit_errors = 0
    audit_warnings = 0
    for r in records:
        for aw in (r.get("audit") or {}).get("warnings") or []:
            if isinstance(aw, dict):
                if str(aw.get("severity") or "").lower() == "error":
                    audit_errors += 1
                else:
                    audit_warnings += 1

    bounds_passed = sum(1 for b in bounds_checks if b.get("ok"))
    bounds_failed = sum(1 for b in bounds_checks if not b.get("ok"))

    # Sum leaf part masses, falling back to assembly masses when no leaf parts declare density
    part_masses = [
        float(r["mass_g"])
        for r in records
        if r.get("ok") and r.get("kind") == "part" and r.get("mass_g") is not None
    ]
    asm_masses = [
        float(r["mass_g"])
        for r in records
        if r.get("ok") and r.get("kind") == "assembly" and r.get("mass_g") is not None
    ]
    if part_masses:
        total_mass_g: Optional[float] = round(sum(part_masses), 3)
    elif asm_masses:
        total_mass_g = round(sum(asm_masses), 3)
    else:
        total_mass_g = None

    bom_path = cfg.output_dir / "bom.csv"
    write_bom_csv(records, bom_path)

    report: Dict[str, Any] = {
        "schema_version": 1,
        "partup_version": partup_version,
        "supports_native_3mf": supports_native_3mf,
        "specify_version": specify_version,
        "formats": cfg.formats,
        "artifact_name": cfg.artifact_name,
        "preview_branch": cfg.preview_branch,
        "preview_note": preview_note,
        "preview_urls": preview_urls,
        "affected_designs": affected_rels,
        "summary": {
            "parts_built": parts_built,
            "assemblies_built": assemblies_built,
            "failed_count": failed_count,
            "audit_enabled": cfg.audit,
            "audit_errors": audit_errors,
            "audit_warnings": audit_warnings,
            "bounds_passed": bounds_passed,
            "bounds_failed": bounds_failed,
            "total_mass_g": total_mass_g,
        },
        "designs": records,
        "diffs": diffs,
        "bounds_checks": bounds_checks,
    }

    report_path = cfg.output_dir / "report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    summary_md = render_markdown_report(report, for_pr_comment=False)
    summary_md_path = cfg.output_dir / "summary.md"
    summary_md_path.write_text(summary_md, encoding="utf-8")

    # Build release bundle ZIP on tags or release events
    release_zip_rel = ""
    if cfg.git_ref.startswith("refs/tags/") or cfg.event_name == "release" or _env_bool("PARTUP_RELEASE_ZIP", False):
        zip_path = build_release_bundle(cfg.output_dir, cfg.output_dir / "partup-release-bundle.zip")
        try:
            release_zip_rel = zip_path.resolve().relative_to(cfg.repo_root).as_posix()
        except ValueError:
            release_zip_rel = str(zip_path)

    # Write $GITHUB_STEP_SUMMARY
    write_step_summary(summary_md)

    # Post/update sticky PR comment
    if cfg.comment and pr_number is not None and cfg.github_token and cfg.repository:
        pr_body = render_markdown_report(
            report, for_pr_comment=True, max_chars=MAX_GITHUB_COMMENT_CHARS
        )
        ok_comment, comment_err = upsert_pr_comment(
            api_url=cfg.api_url,
            repository=cfg.repository,
            pr_number=pr_number,
            token=cfg.github_token,
            body=pr_body,
        )
        if not ok_comment and comment_err:
            emit_annotation(
                "warning",
                f"Could not post PR comment (ensure `pull-requests: write`): {comment_err}",
                title="PartUp PR Comment",
            )

    # Optional commit-outputs back to PR branch (e.g. for GitHub's native 3D STL viewer)
    if cfg.commit_outputs:
        pr_obj = cfg.event_payload.get("pull_request") if isinstance(cfg.event_payload, dict) else None
        head_repo = ((pr_obj or {}).get("head") or {}).get("repo") or {}
        head_full_name = str(head_repo.get("full_name") or "").strip()
        pr_head_ref = str(((pr_obj or {}).get("head") or {}).get("ref") or "").strip()
        is_fork_pr = bool(
            pr_number is not None
            and head_full_name
            and cfg.repository
            and head_full_name.lower() != cfg.repository.lower()
        )
        if is_fork_pr:
            emit_annotation(
                "warning",
                "commit-outputs skipped for fork pull request.",
                title="PartUp Commit Outputs",
            )
        else:
            target_branch = os.environ.get("GITHUB_HEAD_REF", "").strip() or pr_head_ref
            ok_commit, commit_err = commit_outputs_to_branch(
                cfg.repo_root,
                cfg.output_dir,
                target_branch=target_branch,
                token=cfg.github_token,
                server_url=cfg.server_url,
            )
            if not ok_commit and commit_err:
                emit_annotation(
                    "warning",
                    f"Could not commit build outputs: {commit_err}",
                    title="PartUp Commit Outputs",
                )

    def _to_rel_str(p: Path) -> str:
        try:
            return p.resolve().relative_to(cfg.repo_root).as_posix()
        except ValueError:
            return str(p)

    write_github_outputs(
        {
            "parts-built": str(parts_built),
            "assemblies-built": str(assemblies_built),
            "failed-count": str(failed_count),
            "output-dir": _to_rel_str(cfg.output_dir),
            "bom-path": _to_rel_str(bom_path),
            "report-json": _to_rel_str(report_path),
            "summary-markdown": _to_rel_str(summary_md_path),
            "release-zip": release_zip_rel,
        }
    )

    if cfg.fail_on_error and failed_count > 0:
        return 1
    if cfg.fail_on_audit and audit_errors > 0:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
