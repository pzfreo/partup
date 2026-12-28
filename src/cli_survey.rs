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

pub(crate) fn print_survey(
    file: &Path,
    report: &SurveyReport,
    warnings: &[String],
    as_json: bool,
    compact: bool,
) {
    let mut all_warnings = warnings.to_vec();
    all_warnings.extend(report.warnings.iter().cloned());

    if as_json && compact {
        let payload = json!({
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
                "groups": report.hole_summary.groups.iter().map(|g| json!({
                    "kind": g.kind,
                    "through": g.through,
                    "diameter_mm": g.diameter_mm,
                    "axis": g.axis,
                    "count": g.count,
                })).collect::<Vec<_>>(),
            },
            "repeated_features": report.repeated_features.iter().map(|p| json!({
                "kind": p.kind,
                "count": p.count,
                "summary": p.summary,
            })).collect::<Vec<_>>(),
            "features": report.features.iter().map(|f| json!({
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
            "warnings": all_warnings.iter().take(10).collect::<Vec<_>>(),
            "errors": [],
        });
        println!("{payload}");
        return;
    }

    if as_json {
        let payload = json!({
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
                "groups": report.hole_summary.groups.iter().map(|g| json!({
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
            "features": report.features.iter().map(|f| json!({
                "id": f.id,
                "category": f.category,
                "family": f.family,
                "summary": f.summary,
                "evidence_status": f.evidence_status,
                "faces": f.faces,
                "parameters": f.parameters,
                "pmi": f.pmi.iter().map(pmi_item_json).collect::<Vec<_>>(),
            })).collect::<Vec<_>>(),
            "repeated_features": report.repeated_features.iter().map(|p| json!({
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
        println!("{payload}");
        return;
    }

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
        println!("\nRepeated features ({}):", report.repeated_features.len());
        for p in &report.repeated_features {
            println!("  {}  [{}]", p.summary, p.id);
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
    for (title, cats) in groups {
        let items: Vec<_> = report
            .features
            .iter()
            .filter(|f| cats.contains(&f.category.as_str()))
            .collect();
        if items.is_empty() {
            continue;
        }
        println!("\n{title} ({}):", items.len());
        for f in items {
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

pub(crate) fn ranked_diff_compact_json(ranked: &RankedDiffReport) -> Value {
    json!({
        "verdict": ranked.verdict,
        "aligned": ranked.aligned,
        "max_surface_deviation_mm": ranked.max_surface_deviation_mm,
        "difference_count": ranked.differences.len(),
        "differences": ranked.differences.iter().take(10).map(|d| json!({
            "rank": d.rank,
            "category": d.category,
            "summary": d.summary,
            "max_deviation_mm": d.max_deviation_mm,
            "location_mm": d.location_mm,
        })).collect::<Vec<_>>(),
        "has_pmi_changes": ranked.pmi_diff.has_pmi_changes,
    })
}

pub(crate) fn ranked_diff_json(ranked: &RankedDiffReport) -> Value {
    json!({
        "verdict": ranked.verdict,
        "aligned": ranked.aligned,
        "symmetric_tie": ranked.symmetric_tie,
        "alignment_note": ranked.alignment_note,
        "max_surface_deviation_mm": ranked.max_surface_deviation_mm,
        "max_deviation_point_mm": ranked.max_deviation_point_mm,
        "other_faces_context_skipped": ranked.other_faces_context_skipped,
        "differences": ranked.differences.iter().map(|d| json!({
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
    })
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

pub(crate) fn print_ranked_diff_human(ranked: &RankedDiffReport) {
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
        println!(
            "  Ranked differences (largest first, {}):",
            ranked.differences.len()
        );
        for d in &ranked.differences {
            let loc = d
                .location_mm
                .map(|p| format!(" @ [{:.1}, {:.1}, {:.1}]", p[0], p[1], p[2]))
                .unwrap_or_default();
            println!(
                "    {}. [{}] {} (dev={:.3} mm, area={:.1} mm²){loc}",
                d.rank, d.category, d.summary, d.max_deviation_mm, d.area_mm2
            );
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
