//! CLI human and JSON formatting for `partup survey` and ranked `partup diff`.

use partup::{PmiDiffReport, RankedDiffReport, SurveyPmiItem, SurveyReport};
use serde_json::{Value, json};
use std::path::Path;

fn pmi_item_json(item: &SurveyPmiItem) -> Value {
    json!({
        "kind": item.kind,
        "summary": item.summary,
        "faces": item.faces,
        "feature_ids": item.feature_ids,
        "datums": item.datums,
    })
}

pub(crate) const DEFAULT_COMPACT_SURVEY_LIMIT: usize = 50;
pub(crate) const DEFAULT_COMPACT_DIFF_LIMIT: usize = 10;

fn effective_limit(compact: bool, limit: Option<usize>, compact_default: usize) -> Option<usize> {
    match limit {
        Some(0) => None,
        Some(n) => Some(n),
        None if compact => Some(compact_default),
        None => None,
    }
}

pub(crate) fn survey_payload_json(
    file: &Path,
    report: &SurveyReport,
    warnings: &[String],
    compact: bool,
    limit: Option<usize>,
) -> Value {
    let mut all_warnings = warnings.to_vec();
    all_warnings.extend(report.warnings.iter().cloned());
    let cap = effective_limit(compact, limit, DEFAULT_COMPACT_SURVEY_LIMIT);
    let take_cap = |len: usize| cap.map_or(len, |c| len.min(c));

    let hole_groups_len = take_cap(report.hole_summary.groups.len());
    let repeated_len = take_cap(report.repeated_features.len());
    let features_len = take_cap(report.features.len());
    let truncated = hole_groups_len < report.hole_summary.groups.len()
        || repeated_len < report.repeated_features.len()
        || features_len < report.features.len();

    if compact {
        let mut payload = json!({
            "ok": true,
            "command": "survey",
            "file": file.to_string_lossy(),
            "name": report.name,
            "solids": report.solids,
            "faces": report.faces,
            "hole_summary": {
                "through_count": report.hole_summary.through_count,
                "blind_count": report.hole_summary.blind_count,
                "unknown_count": report.hole_summary.unknown_count,
                "groups_total": report.hole_summary.groups.len(),
                "groups_returned": hole_groups_len,
                "groups": report.hole_summary.groups.iter().take(hole_groups_len).map(|g| json!({
                    "kind": g.kind,
                    "through": g.through,
                    "diameter_mm": g.diameter_mm,
                    "axis": g.axis,
                    "count": g.count,
                })).collect::<Vec<_>>(),
            },
            "repeated_features_total": report.repeated_features.len(),
            "repeated_features_returned": repeated_len,
            "repeated_features": report.repeated_features.iter().take(repeated_len).map(|p| json!({
                "kind": p.kind,
                "count": p.count,
                "summary": p.summary,
            })).collect::<Vec<_>>(),
            "features_total": report.features.len(),
            "features_returned": features_len,
            "features": report.features.iter().take(features_len).map(|f| json!({
                "id": f.id,
                "category": f.category,
                "summary": f.summary,
            })).collect::<Vec<_>>(),
            "pmi": {
                "has_pmi": report.pmi.has_pmi,
                "material": report.pmi.material,
                "datums": report.pmi.datums.len(),
                "dimensions": report.pmi.dimensions.len(),
                "tolerances": report.pmi.tolerances.len(),
            },
            "truncated": truncated,
            "warnings": all_warnings.iter().take(10).collect::<Vec<_>>(),
            "errors": [],
        });
        if truncated {
            payload
                .as_object_mut()
                .unwrap()
                .insert("hint".into(), json!("Pass --limit 0 for full list"));
        }
        return payload;
    }

    let mut payload = json!({
        "ok": true,
        "command": "survey",
        "file": file.to_string_lossy(),
        "name": report.name,
        "schema_version": report.schema_version,
        "solids": report.solids,
        "faces": report.faces,
        "face_accounting": {
            "feature": report.face_accounting.feature_faces,
            "body": report.face_accounting.body_faces,
            "supporting": report.face_accounting.supporting_faces,
            "refused": report.face_accounting.refused_faces,
            "unexplained": report.face_accounting.unexplained_faces,
        },
        "hole_summary": {
            "through_count": report.hole_summary.through_count,
            "blind_count": report.hole_summary.blind_count,
            "unknown_count": report.hole_summary.unknown_count,
            "groups": report.hole_summary.groups.iter().take(hole_groups_len).map(|g| json!({
                "kind": g.kind,
                "through": g.through,
                "diameter_mm": g.diameter_mm,
                "axis": g.axis,
                "count": g.count,
                "feature_ids": g.feature_ids,
            })).collect::<Vec<_>>(),
        },
        "coaxial_stacks": crate::coaxial_stacks_json(&report.coaxial_stacks),
        "blend_chains": crate::blend_chains_json(&report.blend_chains),
        "cavity_pairings": crate::cavity_pairings_json(&report.cavity_pairings),
        "features": report.features.iter().take(features_len).map(|f| json!({
            "id": f.id,
            "category": f.category,
            "family": f.family,
            "summary": f.summary,
            "evidence_status": f.evidence_status,
            "faces": f.faces,
            "parameters": f.parameters,
            "pmi": f.pmi.iter().map(pmi_item_json).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
        "repeated_features": report.repeated_features.iter().take(repeated_len).map(|p| json!({
            "id": p.id,
            "kind": p.kind,
            "count": p.count,
            "summary": p.summary,
            "members": p.members,
            "faces": p.faces,
        })).collect::<Vec<_>>(),
        "pmi": {
            "has_pmi": report.pmi.has_pmi,
            "standards": report.pmi.standards,
            "material": report.pmi.material,
            "general_tolerances": report.pmi.general_tolerances,
            "datums": report.pmi.datums.iter().map(|d| json!({
                "label": d.label,
                "summary": d.summary,
                "faces": d.faces,
                "feature_ids": d.feature_ids,
            })).collect::<Vec<_>>(),
            "dimensions": report.pmi.dimensions.iter().map(pmi_item_json).collect::<Vec<_>>(),
            "tolerances": report.pmi.tolerances.iter().map(pmi_item_json).collect::<Vec<_>>(),
            "threads": report.pmi.threads.iter().map(pmi_item_json).collect::<Vec<_>>(),
            "surface_textures": report.pmi.surface_textures.iter().map(pmi_item_json).collect::<Vec<_>>(),
            "notes": report.pmi.notes.iter().map(pmi_item_json).collect::<Vec<_>>(),
            "findings": report.pmi.findings,
        },
        "warnings": all_warnings,
        "errors": [],
    });
    if truncated {
        let map = payload.as_object_mut().unwrap();
        if let Some(hs) = map.get_mut("hole_summary").and_then(|v| v.as_object_mut()) {
            hs.insert(
                "groups_total".into(),
                json!(report.hole_summary.groups.len()),
            );
            hs.insert("groups_returned".into(), json!(hole_groups_len));
        }
        map.insert("features_total".into(), json!(report.features.len()));
        map.insert("features_returned".into(), json!(features_len));
        map.insert(
            "repeated_features_total".into(),
            json!(report.repeated_features.len()),
        );
        map.insert("repeated_features_returned".into(), json!(repeated_len));
        map.insert("truncated".into(), json!(true));
        map.insert("hint".into(), json!("Pass --limit 0 for full list"));
    }
    payload
}

pub(crate) fn print_survey(
    file: &Path,
    report: &SurveyReport,
    warnings: &[String],
    as_json: bool,
    compact: bool,
    limit: Option<usize>,
) {
    if as_json {
        println!(
            "{}",
            survey_payload_json(file, report, warnings, compact, limit)
        );
        return;
    }
    let mut all_warnings = warnings.to_vec();
    all_warnings.extend(report.warnings.iter().cloned());
    let cap = effective_limit(false, limit, DEFAULT_COMPACT_SURVEY_LIMIT);

    println!(
        "{} ({} solid{}, {} faces; accounting: {} feature, {} body, {} supporting, {} refused, {} unexplained)",
        report.name,
        report.solids,
        if report.solids == 1 { "" } else { "s" },
        report.faces,
        report.face_accounting.feature_faces,
        report.face_accounting.body_faces,
        report.face_accounting.supporting_faces,
        report.face_accounting.refused_faces,
        report.face_accounting.unexplained_faces,
    );
    let hs = &report.hole_summary;
    if hs.through_count + hs.blind_count + hs.unknown_count > 0 {
        let unk = if hs.unknown_count > 0 {
            format!(", {} unclassified", hs.unknown_count)
        } else {
            String::new()
        };
        println!(
            "  hole_summary: {} through, {} blind{unk}",
            hs.through_count, hs.blind_count
        );
    }
    if !report.coaxial_stacks.is_empty() {
        println!("\nCoaxial stacks ({}):", report.coaxial_stacks.len());
        crate::print_coaxial_stacks_human(&report.coaxial_stacks);
    }
    if !report.blend_chains.is_empty() {
        println!("\nBlend chains ({}):", report.blend_chains.len());
        crate::print_blend_chains_human(&report.blend_chains);
    }
    if !report.cavity_pairings.is_empty() {
        println!("\nCavity pairings ({}):", report.cavity_pairings.len());
        crate::print_cavity_pairings_human(&report.cavity_pairings);
    }

    if !report.repeated_features.is_empty() {
        let total = report.repeated_features.len();
        let shown = cap.map_or(total, |c| total.min(c));
        println!("\nRepeated features ({total}):");
        for p in report.repeated_features.iter().take(shown) {
            println!("  {}  [{}]", p.summary, p.id);
        }
        if shown < total {
            println!("  ... (showing {shown} of {total}; pass --limit 0 for all)");
        }
    }

    let groups: &[(&str, &[&str])] = &[
        ("Holes", &["hole"]),
        ("Bosses & ribs", &["boss"]),
        ("Pockets & slots", &["pocket", "slot", "groove", "step"]),
        ("Fillets & chamfers", &["fillet", "chamfer"]),
        (
            "Body & other",
            &["body", "turned", "freeform", "spring", "other"],
        ),
    ];
    let mut remaining = cap;
    let mut shown_features = 0usize;
    for (title, cats) in groups {
        let items: Vec<_> = report
            .features
            .iter()
            .filter(|f| cats.contains(&f.category.as_str()))
            .collect();
        if items.is_empty() {
            continue;
        }
        let take_n = match remaining {
            Some(0) => 0,
            Some(rem) => items.len().min(rem),
            None => items.len(),
        };
        if take_n == 0 {
            continue;
        }
        if let Some(rem) = &mut remaining {
            *rem -= take_n;
        }
        shown_features += take_n;
        println!("\n{title} ({}):", items.len());
        for f in items.into_iter().take(take_n) {
            let pmi_note = if f.pmi.is_empty() {
                String::new()
            } else {
                let tags = f
                    .pmi
                    .iter()
                    .map(|p| p.summary.as_str())
                    .collect::<Vec<_>>()
                    .join("; ");
                format!("  [PMI: {tags}]")
            };
            let trust = if f.evidence_status == "verified" {
                ""
            } else {
                " (unproved)"
            };
            println!("  {}  [{}]{trust}{pmi_note}", f.summary, f.id);
        }
    }
    if cap.is_some() && shown_features < report.features.len() {
        println!(
            "  ... (showing {shown_features} of {} features; pass --limit 0 for all)",
            report.features.len()
        );
    }

    if report.pmi.has_pmi || !report.pmi.findings.is_empty() {
        println!("\nAP242 PMI:");
        if let Some(mat) = &report.pmi.material {
            println!("  Material: {mat}");
        }
        for gt in &report.pmi.general_tolerances {
            println!("  General tolerance: {gt}");
        }
        for d in &report.pmi.datums {
            println!("  {} (faces {:?})", d.summary, d.faces);
        }
        for item in report
            .pmi
            .dimensions
            .iter()
            .chain(&report.pmi.tolerances)
            .chain(&report.pmi.threads)
            .chain(&report.pmi.surface_textures)
            .chain(&report.pmi.notes)
        {
            if item.feature_ids.is_empty() {
                println!("  {}", item.summary);
            } else {
                println!("  {}  [on {}]", item.summary, item.feature_ids.join(", "));
            }
        }
        for finding in &report.pmi.findings {
            println!("  Finding: {finding}");
        }
    }

    for w in &all_warnings {
        eprintln!("warning: {w}");
    }
}

pub(crate) fn ranked_diff_compact_json(ranked: &RankedDiffReport, limit: Option<usize>) -> Value {
    let cap = effective_limit(true, limit, DEFAULT_COMPACT_DIFF_LIMIT);
    let shown = cap.map_or(ranked.differences.len(), |c| {
        ranked.differences.len().min(c)
    });
    let truncated = shown < ranked.differences.len();
    let mut payload = json!({
        "verdict": ranked.verdict,
        "aligned": ranked.aligned,
        "max_surface_deviation_mm": ranked.max_surface_deviation_mm,
        "difference_count": ranked.differences.len(),
        "differences_returned": shown,
        "differences": ranked.differences.iter().take(shown).map(|d| json!({
            "rank": d.rank,
            "category": d.category,
            "summary": d.summary,
            "max_deviation_mm": d.max_deviation_mm,
            "location_mm": d.location_mm,
        })).collect::<Vec<_>>(),
        "has_pmi_changes": ranked.pmi_diff.has_pmi_changes,
    });
    if truncated {
        payload
            .as_object_mut()
            .unwrap()
            .insert("truncated".into(), json!(true));
    }
    payload
}

pub(crate) fn ranked_diff_json(ranked: &RankedDiffReport, limit: Option<usize>) -> Value {
    let cap = effective_limit(false, limit, DEFAULT_COMPACT_DIFF_LIMIT);
    let shown = cap.map_or(ranked.differences.len(), |c| {
        ranked.differences.len().min(c)
    });
    let truncated = shown < ranked.differences.len();
    let mut payload = json!({
        "verdict": ranked.verdict,
        "aligned": ranked.aligned,
        "symmetric_tie": ranked.symmetric_tie,
        "alignment_note": ranked.alignment_note,
        "max_surface_deviation_mm": ranked.max_surface_deviation_mm,
        "max_deviation_point_mm": ranked.max_deviation_point_mm,
        "other_faces_context_skipped": ranked.other_faces_context_skipped,
        "differences": ranked.differences.iter().take(shown).map(|d| json!({
            "rank": d.rank,
            "kind": d.kind,
            "category": d.category,
            "summary": d.summary,
            "feature_old": d.feature_old,
            "feature_new": d.feature_new,
            "max_deviation_mm": d.max_deviation_mm,
            "area_mm2": d.area_mm2,
            "location_mm": d.location_mm,
            "changes": d.changes,
        })).collect::<Vec<_>>(),
        "pmi_diff": pmi_diff_json(&ranked.pmi_diff),
    });
    if truncated {
        let map = payload.as_object_mut().unwrap();
        map.insert("difference_count".into(), json!(ranked.differences.len()));
        map.insert("differences_returned".into(), json!(shown));
        map.insert("truncated".into(), json!(true));
    }
    payload
}

fn pmi_diff_json(pmi: &PmiDiffReport) -> Value {
    let item = |i: &partup::PmiDiffItem| {
        json!({
            "kind": i.kind,
            "summary": i.summary,
            "old_summary": i.old_summary,
            "new_summary": i.new_summary,
            "feature_ids": i.feature_ids,
        })
    };
    json!({
        "has_pmi_changes": pmi.has_pmi_changes,
        "added": pmi.added.iter().map(item).collect::<Vec<_>>(),
        "removed": pmi.removed.iter().map(item).collect::<Vec<_>>(),
        "changed": pmi.changed.iter().map(item).collect::<Vec<_>>(),
        "needs_review": pmi.needs_review.iter().map(|r| json!({
            "kind": r.kind,
            "summary": r.summary,
            "feature_ids": r.feature_ids,
            "reason": r.reason,
        })).collect::<Vec<_>>(),
    })
}

pub(crate) fn print_ranked_diff_human(ranked: &RankedDiffReport, limit: Option<usize>) {
    let cap = effective_limit(false, limit, DEFAULT_COMPACT_DIFF_LIMIT);
    if let Some(note) = &ranked.alignment_note {
        println!("  Alignment     {note}");
    }
    if ranked.max_surface_deviation_mm > 1e-4 {
        if let Some(pt) = ranked.max_deviation_point_mm {
            println!(
                "  Max deviation {:.3} mm at [{:.2}, {:.2}, {:.2}]",
                ranked.max_surface_deviation_mm, pt[0], pt[1], pt[2]
            );
        } else {
            println!("  Max deviation {:.3} mm", ranked.max_surface_deviation_mm);
        }
    }
    if !ranked.differences.is_empty() {
        let total = ranked.differences.len();
        let shown = cap.map_or(total, |c| total.min(c));
        println!("  Ranked differences (largest first, {total}):");
        for d in ranked.differences.iter().take(shown) {
            let loc = d
                .location_mm
                .map(|p| format!(" @ [{:.1}, {:.1}, {:.1}]", p[0], p[1], p[2]))
                .unwrap_or_default();
            println!(
                "    {}. [{}] {} (dev={:.3} mm, area={:.1} mm²){loc}",
                d.rank, d.category, d.summary, d.max_deviation_mm, d.area_mm2
            );
        }
        if shown < total {
            println!("    ... (showing {shown} of {total}; pass --limit 0 for all)");
        }
    }
    if ranked.pmi_diff.has_pmi_changes {
        println!("  PMI changes:");
        for item in &ranked.pmi_diff.changed {
            println!("    ~ {}", item.summary);
        }
        for item in &ranked.pmi_diff.removed {
            println!("    - {}", item.summary);
        }
        for item in &ranked.pmi_diff.added {
            println!("    + {}", item.summary);
        }
        for rev in &ranked.pmi_diff.needs_review {
            println!("    ! review {}: {}", rev.summary, rev.reason);
        }
    }
}
