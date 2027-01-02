"""Markdown report generation (PR comments + GITHUB_STEP_SUMMARY) and sticky PR comment API."""

from __future__ import annotations

import json
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Dict, List, Optional, Sequence, Tuple

STICKY_MARKER = "<!-- partup-action-sticky -->"
MAX_GITHUB_COMMENT_CHARS = 65000  # GitHub hard limit is 65,536 chars


def _md_escape(text: str) -> str:
    return (
        str(text)
        .replace("|", "\\|")
        .replace("\r", " ")
        .replace("\n", " ")
        .strip()
    )


def _fmt_num(val: Optional[float], digits: int = 1) -> str:
    if val is None:
        return "—"
    try:
        num = float(val)
    except (TypeError, ValueError):
        return "—"
    if abs(num) < 0.5 * (10 ** (-digits)):
        num = 0.0
    return f"{num:.{digits}f}"


def _fmt_signed(val: Optional[float], digits: int = 1, unit: str = "") -> str:
    if val is None:
        return "—"
    try:
        num = float(val)
    except (TypeError, ValueError):
        return "—"
    sign = "+" if num > 0 else ""
    suffix = f" {unit}" if unit else ""
    return f"{sign}{num:.{digits}f}{suffix}"


def _fmt_dims(dims: Optional[Sequence[float]]) -> str:
    if not dims or len(dims) != 3:
        return "—"
    return f"{dims[0]:.1f} × {dims[1]:.1f} × {dims[2]:.1f}"


def _fmt_procurement(item: Dict[str, Any]) -> str:
    proc = item.get("procurement") or {}
    if proc.get("bought"):
        note = proc.get("note") or proc.get("bought_stock")
        return f"Bought ({note})" if note else "Bought"
    routes = proc.get("routes") or []
    if routes:
        primary = routes[0]
        steps = primary.get("steps") or []
        parts: List[str] = []
        for st in steps:
            name = st.get("process") or st.get("name")
            if name:
                detail_bits: List[str] = []
                if st.get("infill_percent") is not None:
                    detail_bits.append(f"{st['infill_percent']}% infill")
                if st.get("layer_mm") is not None:
                    detail_bits.append(f"{st['layer_mm']}mm layer")
                if st.get("walls") is not None:
                    detail_bits.append(f"{st['walls']}w")
                if detail_bits:
                    parts.append(f"{name} ({', '.join(detail_bits)})")
                else:
                    parts.append(str(name))
        if primary.get("sheet_thickness_mm") is not None:
            parts.append(f"{primary['sheet_thickness_mm']}mm sheet")
        if parts:
            return " → ".join(parts)
    if item.get("bought_hint"):
        return "Bought"
    if item.get("print_hint"):
        return "3D Printed"
    return "Assembly" if item.get("kind") == "assembly" else "Fabricated"


def _fmt_threads_pmi(item: Dict[str, Any]) -> str:
    bits: List[str] = []
    threads = item.get("threads") or []
    if threads:
        shown = threads[:3]
        more = f" +{len(threads) - 3}" if len(threads) > 3 else ""
        bits.append("Threads: " + ", ".join(shown) + more)
    pmi_counts = item.get("pmi_counts") or {}
    datums = pmi_counts.get("datums", 0)
    tols = pmi_counts.get("tolerances", 0)
    dims = pmi_counts.get("dimensions", 0)
    if datums or tols or dims:
        sub: List[str] = []
        if datums:
            sub.append(f"{datums} datum{'s' if datums != 1 else ''}")
        if dims:
            sub.append(f"{dims} dim{'s' if dims != 1 else ''}")
        if tols:
            sub.append(f"{tols} tol{'s' if tols != 1 else ''}")
        bits.append("PMI: " + ", ".join(sub))
    elif item.get("has_pmi"):
        bits.append("AP242 PMI")
    return "; ".join(bits) if bits else "—"


def _img_md(url: Optional[str], alt: str, width: int = 380) -> str:
    if not url:
        return "_Preview unavailable_"
    safe_alt = _md_escape(alt).replace('"', "&quot;")
    return f'<img src="{url}" alt="{safe_alt}" width="{width}" />'


def render_markdown_report(
    report: Dict[str, Any],
    *,
    for_pr_comment: bool = False,
    max_chars: int = MAX_GITHUB_COMMENT_CHARS,
) -> str:
    """Render a scannable GitHub Markdown engineering summary for PR comments or step summaries."""
    summary = report.get("summary") or {}
    designs: List[Dict[str, Any]] = report.get("designs") or []
    diffs: List[Dict[str, Any]] = report.get("diffs") or []
    preview_urls: Dict[str, str] = report.get("preview_urls") or {}
    bounds_checks: List[Dict[str, Any]] = report.get("bounds_checks") or []
    formats: List[str] = report.get("formats") or []

    parts_built = int(summary.get("parts_built", 0))
    assemblies_built = int(summary.get("assemblies_built", 0))
    failed_count = int(summary.get("failed_count", 0))
    audit_errors = int(summary.get("audit_errors", 0))
    audit_warnings = int(summary.get("audit_warnings", 0))
    bounds_passed = int(summary.get("bounds_passed", 0))
    bounds_failed = int(summary.get("bounds_failed", 0))
    total_mass_g = summary.get("total_mass_g")

    status_icon = "❌" if failed_count > 0 else ("⚠️" if audit_errors > 0 or bounds_failed > 0 else "✅")
    status_label = (
        f"{failed_count} build failure{'s' if failed_count != 1 else ''}"
        if failed_count > 0
        else ("Built with warnings" if (audit_errors > 0 or audit_warnings > 0 or bounds_failed > 0) else "All designs verified")
    )

    lines: List[str] = []
    if for_pr_comment:
        lines.append(STICKY_MARKER)
    lines.append(f"## {status_icon} PartUp CAD Build — {status_label}")
    lines.append("")

    # Compact metrics strip
    meta_bits: List[str] = [
        f"**Parts:** {parts_built}",
        f"**Assemblies:** {assemblies_built}",
        f"**Formats:** `{', '.join(formats) or 'none'}`",
    ]
    if total_mass_g is not None and total_mass_g > 0:
        meta_bits.append(f"**Total Mass:** {total_mass_g:.1f} g")
    if summary.get("audit_enabled"):
        if audit_errors == 0 and audit_warnings == 0:
            meta_bits.append("**Audit:** Clean")
        else:
            meta_bits.append(f"**Audit:** {audit_errors} err / {audit_warnings} warn")
    if bounds_passed + bounds_failed > 0:
        meta_bits.append(f"**Param Bounds:** {bounds_passed}/{bounds_passed + bounds_failed} pass")
    lines.append(" · ".join(meta_bits))
    lines.append("")

    # Build failures section first so reviewers see blockers immediately
    failed_designs = [d for d in designs if not d.get("ok")]
    if failed_designs:
        lines.append("### ❌ Build Failures")
        lines.append("")
        for d in failed_designs:
            lines.append(f"- **`{_md_escape(d['rel_path'])}`**")
            for err in (d.get("errors") or [])[:5]:
                loc = ""
                if err.get("line"):
                    loc = f" (line {err['line']}:{err.get('column') or 1})"
                code = f"`{err['code']}` " if err.get("code") else ""
                lines.append(f"  - {code}{_md_escape(err.get('message', 'Build failed'))}{loc}")
                if err.get("hint"):
                    lines.append(f"    - _Hint:_ {_md_escape(err['hint'])}")
        lines.append("")

    # PR Changed Designs & Engineering Diffs
    if diffs:
        lines.append("### 🔍 Changed Designs & Engineering Diffs")
        lines.append("")
        design_by_rel = {d["rel_path"]: d for d in designs}
        for diff in diffs:
            rel = diff.get("rel_path", "")
            d_info = design_by_rel.get(rel, {})
            title = d_info.get("name") or rel
            status = diff.get("status", "modified")
            lines.append(f"#### `{_md_escape(rel)}` — {_md_escape(title)} ({status})")
            lines.append("")

            if status == "added":
                rkeys = d_info.get("render_keys") or {}
                sheet_url = preview_urls.get(rkeys.get("sheet", ""))
                if d_info.get("kind") == "assembly":
                    second_label = "Exploded View"
                    second_url = preview_urls.get(rkeys.get("explode", ""))
                else:
                    second_label = "Cutaway"
                    second_url = preview_urls.get(rkeys.get("cutout", ""))
                if sheet_url or second_url:
                    lines.append(f"| Orthographic Sheet | {second_label} |")
                    lines.append("| :---: | :---: |")
                    lines.append(
                        f"| {_img_md(sheet_url, f'{title} sheet')} | {_img_md(second_url, f'{title} {second_label.lower()}')} |"
                    )
                    lines.append("")
            elif diff.get("base_build_failed"):
                lines.append("_Base branch revision failed to compile (fixed in this PR)._")
                lines.append("")
                sheet_url = preview_urls.get((d_info.get("render_keys") or {}).get("sheet", ""))
                if sheet_url:
                    lines.append("| Current Orthographic Sheet |")
                    lines.append("| :---: |")
                    lines.append(f"| {_img_md(sheet_url, f'{title} sheet')} |")
                    lines.append("")
            else:
                # Deltas summary line
                delta_bits: List[str] = []
                pdiff = diff.get("partup_diff") or {}
                if pdiff.get("unchanged") is True:
                    delta_bits.append("Geometry unchanged")
                else:
                    if pdiff.get("delta_volume_mm3") is not None:
                        delta_bits.append(
                            f"ΔVolume `{_fmt_signed(pdiff['delta_volume_mm3'], 1, 'mm³')}`"
                        )
                    if diff.get("delta_mass_g") is not None:
                        delta_bits.append(
                            f"ΔMass `{_fmt_signed(diff['delta_mass_g'], 2, 'g')}`"
                        )
                    if pdiff.get("delta_faces") is not None:
                        df_val = int(pdiff["delta_faces"])
                        delta_bits.append(f"ΔFaces `{df_val:+d}`")
                    if pdiff.get("delta_solids") is not None and int(pdiff["delta_solids"]) != 0:
                        ds_val = int(pdiff["delta_solids"])
                        delta_bits.append(f"ΔSolids `{ds_val:+d}`")
                    db_min = pdiff.get("delta_bbox_min_mm")
                    db_max = pdiff.get("delta_bbox_max_mm")
                    if db_min and db_max and len(db_min) == 3 and len(db_max) == 3:
                        d_ext = [db_max[i] - db_min[i] for i in range(3)]
                        if any(abs(v) > 1e-3 for v in d_ext):
                            delta_bits.append(
                                f"ΔSize `({d_ext[0]:+.2f}, {d_ext[1]:+.2f}, {d_ext[2]:+.2f}) mm`"
                            )
                if delta_bits:
                    lines.append(" · ".join(delta_bits))
                    lines.append("")

                # Side-by-side visual diff + current sheet/cutout
                diff_img_url = preview_urls.get(diff.get("specify_image_key") or "") or preview_urls.get(
                    diff.get("partup_diff_image_key") or ""
                )
                diff_img_label = (
                    "Visual Diff (`specify-pmi`)"
                    if preview_urls.get(diff.get("specify_image_key") or "")
                    else "Visual Diff (`partup diff`)"
                )
                sheet_url = preview_urls.get(d_info.get("render_keys", {}).get("sheet", ""))
                if diff_img_url or sheet_url:
                    lines.append(f"| {diff_img_label} | Current Orthographic Sheet |")
                    lines.append("| :---: | :---: |")
                    lines.append(
                        f"| {_img_md(diff_img_url, f'{title} diff')} | {_img_md(sheet_url, f'{title} sheet')} |"
                    )
                    lines.append("")

                # Ranked feature / PMI changes from partup diff
                analysis = pdiff.get("analysis") or {}
                ranked_changes = analysis.get("differences") or analysis.get("ranked_changes") or []
                pmi_diff = analysis.get("pmi_diff") or {}
                if ranked_changes or pmi_diff.get("has_pmi_changes") or pmi_diff.get("needs_review"):
                    lines.append("<details>")
                    lines.append("<summary>Feature &amp; PMI changes (<code>partup diff</code>)</summary>")
                    lines.append("")
                    for ch in ranked_changes[:12]:
                        if isinstance(ch, dict):
                            desc = ch.get("summary") or ch.get("description") or json.dumps(ch)
                            lines.append(f"- {_md_escape(desc)}")
                        else:
                            lines.append(f"- {_md_escape(str(ch))}")
                    for key in ("added", "removed", "changed", "needs_review"):
                        for item in (pmi_diff.get(key) or [])[:10]:
                            if isinstance(item, dict):
                                if key == "changed" and item.get("old_summary") and item.get("new_summary"):
                                    txt = f"{item['old_summary']} → {item['new_summary']}"
                                else:
                                    txt = item.get("summary") or ""
                                if key == "needs_review" and item.get("reason"):
                                    txt = f"{txt} ({item['reason']})" if txt else str(item["reason"])
                            else:
                                txt = str(item)
                            label = "needs review" if key == "needs_review" else key
                            lines.append(f"- PMI {label}: {_md_escape(txt or '')}")
                    lines.append("")
                    lines.append("</details>")
                    lines.append("")

                # specify-pmi report.md excerpt
                spec_md = (diff.get("specify_report_md") or "").strip()
                if spec_md:
                    excerpt = spec_md if len(spec_md) <= 3500 else (spec_md[:3500].rstrip() + "\n\n_(truncated — see workflow artifact for full `specify-pmi` report)_")
                    lines.append("<details open>")
                    lines.append("<summary><code>specify-pmi diff</code> Engineering Review</summary>")
                    lines.append("")
                    lines.append(excerpt)
                    lines.append("")
                    lines.append("</details>")
                    lines.append("")

    # Visual Renders Gallery (for non-diffed designs, or assembly explode/poses)
    gallery_items: List[Dict[str, Any]] = []
    diffed_rels = {df.get("rel_path") for df in diffs}
    for d in designs:
        if not d.get("ok"):
            continue
        rkeys = d.get("render_keys") or {}
        has_any_url = any(preview_urls.get(v) for v in rkeys.values())
        if not has_any_url:
            continue
        # On PRs, highlight assemblies with explode/poses or newly built items; on push show up to 8
        if diffs and d["rel_path"] in diffed_rels and d.get("kind") != "assembly":
            continue
        gallery_items.append(d)

    if gallery_items:
        lines.append("### 🖼️ Visual Renders")
        lines.append("")
        for d in gallery_items[:8]:
            title = d.get("name") or d["rel_path"]
            rkeys = d.get("render_keys") or {}
            cols: List[Tuple[str, str]] = []
            if preview_urls.get(rkeys.get("sheet", "")):
                cols.append(("Orthographic Sheet", preview_urls[rkeys["sheet"]]))
            if d.get("kind") == "assembly" and preview_urls.get(rkeys.get("explode", "")):
                cols.append(("Exploded View", preview_urls[rkeys["explode"]]))
            elif preview_urls.get(rkeys.get("cutout", "")):
                cols.append(("Cutaway", preview_urls[rkeys["cutout"]]))
            for k, v in sorted(rkeys.items()):
                if k.startswith("pose:") and preview_urls.get(v) and len(cols) < 4:
                    cols.append((f"Pose `{k[5:]}`", preview_urls[v]))
            if cols:
                lines.append(f"**`{_md_escape(d['rel_path'])}`** — {_md_escape(title)}")
                lines.append("")
                lines.append("| " + " | ".join(c[0] for c in cols) + " |")
                lines.append("| " + " | ".join(":---:" for _ in cols) + " |")
                lines.append(
                    "| " + " | ".join(_img_md(c[1], f"{title} {c[0]}", width=340) for c in cols) + " |"
                )
                lines.append("")

    # Bill of Materials & Manufacturing Spec Table
    if designs:
        lines.append("### 📋 Bill of Materials & Manufacturing Spec")
        lines.append("")
        lines.append(
            "| Design | Process / Procurement | Material | Designation | Mass (g) | Envelope (mm) | Threads & PMI | 3D |"
        )
        lines.append("| :--- | :--- | :--- | :--- | ---: | :---: | :--- | :---: |")
        for d in designs:
            icon = "✅" if d.get("ok") else "❌"
            label = f"{icon} `{_md_escape(d['rel_path'])}`"
            if d.get("name") and d["name"] != d["rel_path"]:
                label += f"<br>{_md_escape(d['name'])}"
            proc_txt = _md_escape(_fmt_procurement(d))
            mat_txt = _md_escape(d.get("material") or d.get("material_hint") or "—")
            desig_txt = _md_escape(d.get("designation") or d.get("designation_hint") or "—")
            mass_txt = _fmt_num(d.get("mass_g"), 1)
            env_txt = _fmt_dims(d.get("dimensions_mm"))
            pmi_txt = _md_escape(_fmt_threads_pmi(d))
            pg_url = d.get("playground_url")
            pg_cell = f"[Open]({pg_url})" if pg_url else "—"
            lines.append(
                f"| {label} | {proc_txt} | {mat_txt} | {desig_txt} | {mass_txt} | {env_txt} | {pmi_txt} | {pg_cell} |"
            )
        lines.append("")

    # Collapsible Audit & DFM Findings
    audit_rows: List[str] = []
    for d in designs:
        audit = d.get("audit") or {}
        for w in audit.get("warnings") or []:
            sev = str(w.get("severity") or "warning").upper()
            code = w.get("code") or "AUDIT"
            msg = w.get("message") or ""
            audit_rows.append(f"- **{sev}** `{_md_escape(d['rel_path'])}` [`{code}`]: {_md_escape(msg)}")
    if audit_rows:
        lines.append("<details>")
        lines.append(f"<summary>🔎 Audit &amp; DFM Findings ({len(audit_rows)})</summary>")
        lines.append("")
        lines.extend(audit_rows[:80])
        if len(audit_rows) > 80:
            lines.append(f"- _… and {len(audit_rows) - 80} more findings in `report.json`_")
        lines.append("")
        lines.append("</details>")
        lines.append("")

    # Collapsible Parametric Range Verification
    if bounds_checks:
        lines.append("<details>")
        lines.append(
            f"<summary>📐 Parametric Bounds Verification ({bounds_passed}/{bounds_passed + bounds_failed} passed)</summary>"
        )
        lines.append("")
        lines.append("| Design | Parameter | Bound | Value | Result |")
        lines.append("| :--- | :--- | :---: | ---: | :---: |")
        for bc in bounds_checks[:100]:
            res_icon = "✅ Pass" if bc.get("ok") else f"❌ {_md_escape(bc.get('error') or 'Fail')}"
            lines.append(
                f"| `{_md_escape(bc['rel_path'])}` | `{_md_escape(bc['param'])}` | {bc['bound']} | {bc['value']} | {res_icon} |"
            )
        if len(bounds_checks) > 100:
            lines.append(f"\n_… and {len(bounds_checks) - 100} more checks in `report.json`_")
        lines.append("")
        lines.append("</details>")
        lines.append("")

    # Footer
    footer_bits: List[str] = []
    if report.get("partup_version"):
        pv = str(report["partup_version"]).strip()
        if pv.lower().startswith("partup "):
            pv = pv[7:].strip()
        footer_bits.append(f"PartUp `{pv}`")
    if report.get("specify_version"):
        sv = str(report["specify_version"]).strip()
        if sv.lower().startswith("specify-pmi "):
            sv = sv[12:].strip()
        footer_bits.append(f"specify-pmi `{sv}`")
    if report.get("artifact_name"):
        footer_bits.append(f"Artifact: `{report['artifact_name']}`")
    if report.get("preview_note"):
        footer_bits.append(str(report["preview_note"]))
    if footer_bits:
        lines.append("---")
        lines.append("<sub>" + " · ".join(footer_bits) + "</sub>")

    rendered = "\n".join(lines).strip() + "\n"
    if len(rendered) <= max_chars:
        return rendered

    # Graceful truncation below GitHub's 65,536-character PR comment limit
    trunc_notice = (
        "\n\n---\n"
        "> **Note:** Output was truncated to stay within GitHub's comment size limit. "
        "Download the workflow artifact (`report.json`, `bom.csv`, `renders/`, `diffs/`) for full details.\n"
    )
    budget = max(512, max_chars - len(trunc_notice))
    cut = rendered[:budget]
    # Trim cleanly to the last newline so we don't break a Markdown table row or HTML tag mid-line
    last_nl = cut.rfind("\n")
    if last_nl > budget // 2:
        cut = cut[:last_nl]
    # Close any open <details> tag so GitHub renders cleanly
    open_details = cut.count("<details") - cut.count("</details>")
    if open_details > 0:
        cut += "\n" + ("</details>\n" * open_details)
    result = cut.rstrip() + trunc_notice
    if len(result) > max_chars:
        result = result[: max_chars - 1] + "\n"
    return result


# ---------------------------------------------------------------------------
# GitHub REST API sticky PR comment client (pure stdlib urllib.request)
# ---------------------------------------------------------------------------


def _github_api_request(
    method: str,
    url: str,
    token: str,
    payload: Optional[Dict[str, Any]] = None,
) -> Tuple[int, Any]:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {
        "Authorization": f"Bearer {token}",
        "Accept": "application/vnd.github+json",
        "X-GitHub-Api-Version": "2022-11-28",
        "User-Agent": "partup-github-action",
    }
    if data is not None:
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=30) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            return resp.status, (json.loads(raw) if raw else None)
    except urllib.error.HTTPError as err:
        raw = err.read().decode("utf-8", errors="replace")
        try:
            parsed = json.loads(raw)
        except Exception:
            parsed = {"message": raw}
        return err.code, parsed
    except (urllib.error.URLError, TimeoutError, OSError, ValueError) as err:
        return 0, {"message": str(err)}


def upsert_pr_comment(
    *,
    api_url: str,
    repository: str,
    pr_number: int,
    token: str,
    body: str,
    marker: str = STICKY_MARKER,
) -> Tuple[bool, Optional[str]]:
    """Create or update the sticky PartUp PR comment containing ``marker``."""
    if not token or not repository or not pr_number:
        return False, "Missing GitHub API token, repository, or PR number"

    base = (api_url or "https://api.github.com").rstrip("/")
    existing_id: Optional[int] = None

    for page in range(1, 11):
        list_url = (
            f"{base}/repos/{repository}/issues/{pr_number}/comments"
            f"?per_page=100&page={page}"
        )
        status, data = _github_api_request("GET", list_url, token)
        if status < 200 or status >= 300 or not isinstance(data, list):
            msg = data.get("message") if isinstance(data, dict) else str(data)
            return False, f"Failed to list PR comments (HTTP {status}): {msg}"
        for comment in data:
            if isinstance(comment, dict) and marker in str(comment.get("body") or ""):
                existing_id = int(comment["id"])
                break
        if existing_id is not None or len(data) < 100:
            break

    if existing_id is not None:
        patch_url = f"{base}/repos/{repository}/issues/comments/{existing_id}"
        status, data = _github_api_request("PATCH", patch_url, token, {"body": body})
        if 200 <= status < 300:
            return True, None
        msg = data.get("message") if isinstance(data, dict) else str(data)
        return False, f"Failed to update PR comment #{existing_id} (HTTP {status}): {msg}"

    post_url = f"{base}/repos/{repository}/issues/{pr_number}/comments"
    status, data = _github_api_request("POST", post_url, token, {"body": body})
    if 200 <= status < 300:
        return True, None
    msg = data.get("message") if isinstance(data, dict) else str(data)
    return False, f"Failed to create PR comment (HTTP {status}): {msg}"
