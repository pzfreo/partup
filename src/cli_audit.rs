//! CLI formatting and check-report helpers for `partup audit` and `partup check`.

use partup::{AuditReport, AuditSeverity, CheckResult, HealReport, Location, TopologySummary};
use serde_json::{Value, json};
use std::path::Path;

pub fn resolve_check_line_col(
    source: Option<&str>,
    byte: Option<usize>,
) -> (Option<usize>, Option<usize>) {
    let (Some(src), Some(b)) = (source, byte) else {
        return (None, None);
    };
    let loc = Location {
        byte: Some(b),
        ..Default::default()
    };
    match loc.resolve_line_col(src) {
        Some((line, col)) => (Some(line), Some(col)),
        None => (None, None),
    }
}

pub fn check_result_json(check: &CheckResult, source: Option<&str>) -> Value {
    let (line, column) = resolve_check_line_col(source, check.byte);
    json!({
        "name": check.name,
        "kind": check.kind,
        "passed": check.passed,
        "measured": check.measured,
        "limit": check.limit,
        "unit": check.unit,
        "detail": check.detail,
        "location_mm": check.location_mm,
        "line": line,
        "column": column,
    })
}

pub fn failed_check_diagnostics(
    file: &Path,
    source: Option<&str>,
    checks: &[CheckResult],
) -> Vec<Value> {
    checks
        .iter()
        .filter(|c| !c.passed)
        .map(|c| {
            let (line, column) = resolve_check_line_col(source, c.byte);
            json!({
                "file": file.to_string_lossy(),
                "code": "E_MODEL",
                "line": line,
                "column": column,
                "message": c.detail,
            })
        })
        .collect()
}

pub fn topology_json(topology: &TopologySummary) -> Value {
    json!({
        "solids": topology.solids,
        "shells": topology.shells,
        "genus": topology.genus,
        "voids": topology.voids,
        "per_solid": topology
            .per_solid
            .iter()
            .map(|s| json!({
                "genus": s.genus,
                "voids": s.voids,
                "faces": s.faces,
            }))
            .collect::<Vec<_>>(),
    })
}

pub fn audit_report_json(report: &AuditReport) -> Value {
    let min_wall = report.min_wall.as_ref().map(|w| {
        json!({
            "min_thickness_mm": w.min_thickness_mm,
            "points_mm": w.points_mm,
            "faces": w.faces,
            "method": w.method,
        })
    });
    let warnings: Vec<Value> = report
        .warnings
        .iter()
        .map(|w| {
            json!({
                "code": w.code,
                "severity": w.severity.as_str(),
                "message": w.message,
                "count": w.count,
                "measured_mm": w.measured_mm,
                "threshold_mm": w.threshold_mm,
                "location_mm": w.location_mm,
                "bbox_mm": w.bbox_mm,
                "faces": w.faces,
                "edges": w.edges,
                "feature": w.feature,
            })
        })
        .collect();
    json!({
        "passed": report.passed,
        "solid_valid": report.solid_valid,
        "solids": report.solids,
        "faces": report.faces,
        "topology": topology_json(&report.topology),
        "min_wall": min_wall,
        "warnings": warnings,
    })
}

pub struct AuditView<'a> {
    pub file: &'a Path,
    pub name: &'a str,
    pub report: &'a AuditReport,
    pub checks: &'a [CheckResult],
    pub source: Option<&'a str>,
    pub load_warnings: &'a [String],
    pub strict: bool,
    pub as_json: bool,
}

pub fn print_audit(v: &AuditView<'_>) -> bool {
    let checks_passed = v.checks.iter().all(|c| c.passed);
    let strict_ok = !v.strict || (v.report.passed && checks_passed);
    if v.as_json {
        let mut errors = Vec::new();
        if !strict_ok {
            for w in &v.report.warnings {
                errors.push(json!({
                    "file": v.file.to_string_lossy(),
                    "code": "E_AUDIT",
                    "line": null,
                    "column": null,
                    "message": format!("[{}] {}", w.code, w.message),
                }));
            }
            errors.extend(failed_check_diagnostics(v.file, v.source, v.checks));
        }
        let mut payload = audit_report_json(v.report);
        let map = payload.as_object_mut().unwrap();
        map.insert("ok".into(), json!(strict_ok));
        map.insert("passed".into(), json!(v.report.passed && checks_passed));
        map.insert("command".into(), json!("audit"));
        map.insert("file".into(), json!(v.file.to_string_lossy()));
        map.insert("name".into(), json!(v.name));
        if !v.load_warnings.is_empty() {
            map.insert("load_warnings".into(), json!(v.load_warnings));
        }
        if !v.checks.is_empty() {
            map.insert(
                "checks".into(),
                json!(
                    v.checks
                        .iter()
                        .map(|c| check_result_json(c, v.source))
                        .collect::<Vec<_>>()
                ),
            );
        }
        map.insert("errors".into(), json!(errors));
        println!("{payload}");
        return strict_ok;
    }

    let status = if v.report.passed && checks_passed {
        "OK"
    } else {
        "WARN"
    };
    println!(
        "{} [{status}]: {} solid(s), {} face(s), valid={}",
        v.name, v.report.solids, v.report.faces, v.report.solid_valid
    );
    println!("  topology: {}", v.report.topology.format_short());
    if let Some(w) = &v.report.min_wall {
        println!(
            "  min_wall: {:.4} mm ({}, faces #{} and #{})",
            w.min_thickness_mm, w.method, w.faces[0], w.faces[1]
        );
    }
    if !v.report.warnings.is_empty() {
        println!("Warnings ({}):", v.report.warnings.len());
        for w in &v.report.warnings {
            let loc = w
                .location_mm
                .map(|[x, y, z]| format!(" at [{x:.2}, {y:.2}, {z:.2}]"))
                .unwrap_or_default();
            let refs = match (w.faces.is_empty(), w.edges.is_empty()) {
                (false, false) => format!(" (faces {:?}, edges {:?})", w.faces, w.edges),
                (false, true) => format!(" (faces {:?})", w.faces),
                (true, false) => format!(" (edges {:?})", w.edges),
                (true, true) => String::new(),
            };
            println!(
                "  [{}] {}: {}{}{}",
                w.severity.as_str(),
                w.code,
                w.message,
                loc,
                refs
            );
        }
    }
    print_checks_human(v.checks, v.source);
    strict_ok
}

pub fn print_checks_human(checks: &[CheckResult], source: Option<&str>) {
    if checks.is_empty() {
        return;
    }
    println!("Checks ({}):", checks.len());
    for c in checks {
        let status = if c.passed { "PASS" } else { "FAIL" };
        let loc = match resolve_check_line_col(source, c.byte) {
            (Some(l), Some(col)) => format!(" (line {l}:{col})"),
            _ => String::new(),
        };
        println!("  [{status}] {}: {}{}", c.name, c.detail, loc);
    }
}

pub fn append_cli_checks(
    checks: &mut Vec<CheckResult>,
    solids: usize,
    wall: Option<&partup::WallMeasurement>,
    min_wall_req: Option<f64>,
    max_solids_req: Option<usize>,
) {
    if let Some(limit) = min_wall_req {
        let (passed, measured, location_mm, detail) = match wall {
            Some(w) => {
                let mid = [
                    0.5 * (w.points_mm[0][0] + w.points_mm[1][0]),
                    0.5 * (w.points_mm[0][1] + w.points_mm[1][1]),
                    0.5 * (w.points_mm[0][2] + w.points_mm[1][2]),
                ];
                let ok = w.min_thickness_mm + 1e-6 >= limit;
                let msg = if ok {
                    format!(
                        "min_wall is {:.4} mm (>= {:.4} mm)",
                        w.min_thickness_mm, limit
                    )
                } else {
                    format!(
                        "min_wall is {:.4} mm below {:.4} mm between faces #{} and #{}",
                        w.min_thickness_mm, limit, w.faces[0], w.faces[1]
                    )
                };
                (ok, Some(w.min_thickness_mm), Some(mid), msg)
            }
            None => (
                false,
                None,
                None,
                format!("min_wall could not be measured (need at least {limit} mm)"),
            ),
        };
        checks.push(CheckResult {
            name: format!("min_wall >= {limit} mm"),
            kind: "min_wall".into(),
            passed,
            measured,
            limit: Some(limit),
            unit: Some("mm".into()),
            detail,
            location_mm,
            byte: None,
        });
    }
    if let Some(limit) = max_solids_req {
        let passed = solids <= limit;
        let detail = if passed {
            format!("solids is {solids} (<= {limit})")
        } else {
            format!("solids is {solids} above {limit}")
        };
        checks.push(CheckResult {
            name: format!("solids <= {limit}"),
            kind: "max_solids".into(),
            passed,
            measured: Some(solids as f64),
            limit: Some(limit as f64),
            unit: None,
            detail,
            location_mm: None,
            byte: None,
        });
    }
}

fn heal_defects_json(report: &AuditReport) -> Value {
    let mut base = audit_report_json(report);
    let fatal_count = report
        .warnings
        .iter()
        .filter(|w| w.severity == AuditSeverity::Error)
        .count();
    let defects: Vec<Value> = report
        .warnings
        .iter()
        .map(|w| {
            json!({
                "kind": w.code,
                "severity": w.severity.as_str(),
                "count": w.count.unwrap_or(1),
                "message": w.message,
                "face_ids": w.faces,
                "edge_ids": w.edges,
                "location_mm": w.location_mm,
                "bbox_mm": w.bbox_mm,
            })
        })
        .collect();
    let map = base.as_object_mut().unwrap();
    map.insert("fatal_count".into(), json!(fatal_count));
    map.insert("defects".into(), json!(defects));
    base
}

pub fn print_heal(
    input: &Path,
    output: &Path,
    report: &HealReport,
    strict: bool,
    as_json: bool,
) -> bool {
    let strict_ok = !strict || report.clean;
    if as_json {
        let mut errors = Vec::new();
        if !strict_ok {
            for w in &report.defects_after.warnings {
                if w.severity == AuditSeverity::Error {
                    errors.push(json!({
                        "file": output.to_string_lossy(),
                        "code": "E_HEAL",
                        "line": null,
                        "column": null,
                        "message": format!("[{}] {}", w.code, w.message),
                        "location_mm": w.location_mm,
                        "bbox_mm": w.bbox_mm,
                        "face_ids": w.faces,
                        "edge_ids": w.edges,
                    }));
                }
            }
            if errors.is_empty() {
                errors.push(json!({
                    "file": output.to_string_lossy(),
                    "code": "E_HEAL",
                    "line": null,
                    "column": null,
                    "message": "healed STEP still failed strict post-export audit",
                }));
            }
        }
        let metrics_before = report.metrics_before.as_ref().map(|m| {
            json!({
                "volume_mm3": m.volume_mm3,
                "bbox_min_mm": m.bbox_min_mm,
                "bbox_max_mm": m.bbox_max_mm,
                "faces": m.faces,
                "solids": m.solids,
            })
        });
        let payload = json!({
            "ok": strict_ok,
            "command": "heal",
            "input": input.to_string_lossy(),
            "output": output.to_string_lossy(),
            "name": report.name,
            "changed": report.changed,
            "clean": report.clean,
            "actions": report.actions,
            "max_displacement_mm": report.max_displacement_mm,
            "delta_volume_mm3": report.delta_volume_mm3,
            "delta_bbox_mm": report.delta_bbox_mm,
            "metrics_before": metrics_before,
            "metrics_after": {
                "volume_mm3": report.metrics_after.volume_mm3,
                "bbox_min_mm": report.metrics_after.bbox_min_mm,
                "bbox_max_mm": report.metrics_after.bbox_max_mm,
                "faces": report.metrics_after.faces,
                "solids": report.metrics_after.solids,
            },
            "import_diagnostics": {
                "rejected": report.import_diagnostics.rejected,
                "healed": report.import_diagnostics.healed_count,
                "healed_max_moved_mm": report.import_diagnostics.healed_max_moved_mm,
                "healed_max_surfaces_mm": report.import_diagnostics.healed_max_surfaces_mm,
                "tolerant": report.import_diagnostics.tolerant_count,
                "tolerant_max_mm": report.import_diagnostics.tolerant_max_mm,
                "crossed": report.import_diagnostics.crossed_count,
                "turned_bounds": report.import_diagnostics.turned_bounds_count,
                "placement_adjustments": report.import_diagnostics.placement_adjustments_count,
                "placement_max_moved_mm": report.import_diagnostics.placement_max_moved_mm,
            },
            "defects_before": heal_defects_json(&report.defects_before),
            "defects_after": heal_defects_json(&report.defects_after),
            "warnings": report.warnings,
            "errors": errors,
        });
        println!("{payload}");
        return strict_ok;
    }

    let status = if report.clean {
        "CLEAN"
    } else {
        "RESIDUAL DEFECTS"
    };
    println!(
        "Healed {} -> {} [{status}] (changed={}, max_move={:.4} mm, actions={:?})",
        input.display(),
        output.display(),
        report.changed,
        report.max_displacement_mm,
        report.actions,
    );
    println!(
        "  After: {} solid(s), {} face(s), volume={:.4} mm³ (delta {:+.4} mm³)",
        report.metrics_after.solids,
        report.metrics_after.faces,
        report.metrics_after.volume_mm3,
        report.delta_volume_mm3,
    );
    for w in &report.defects_after.warnings {
        let loc = w
            .location_mm
            .map(|[x, y, z]| format!(" at [{x:.2}, {y:.2}, {z:.2}]"))
            .unwrap_or_default();
        println!(
            "  [{}] {}: {}{}",
            w.severity.as_str(),
            w.code,
            w.message,
            loc
        );
    }
    strict_ok
}
