//! Opt-in geometric and topological STEP healing pipeline (`partup heal`)
//! and tolerant-aware round-trip STEP verification (`partup build --verify`).
//!
//! Ordered from least invasive to more invasive:
//! 1. Standard `springrep` geometric & topology healing (`step::read_with(strict: false)`).
//! 2. Progressive open-shell sewing fallback (`step::sew`) when Pass 1 leaves open
//!    boundaries or unclosed single-solid sheet faces.
//! 3. Targeted local cleanup (pcurve re-trimming / micro-edge collapse) when defects
//!    remain after Passes 1 and 2.
//!
//! Every repair step is guarded against exceeding `--max-move` (measured cumulatively
//! against the original input geometry), dropping major faces, or corrupting solid
//! volume, and the actual written AP214 STEP output is verified via round-trip
//! readback + full B-rep and tessellation audit.

use crate::audit::{
    AuditOptions, AuditReport, AuditSeverity, AuditWarning, audit_brep, audit_brep_with_lazy_step,
};
use crate::{Error, Result};
use springrep::{math::Vec3, measure, step, topo::Brep};
use std::collections::HashMap;

/// Options controlling `partup heal` repair passes and displacement guardrails.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealOptions {
    /// Initial sewing tolerance in mm for Pass 2 open-shell fallback (default `1e-3`).
    pub tolerance_mm: f64,
    /// Maximum allowed geometric displacement in mm during repair (default `0.5`).
    pub max_move_mm: f64,
}

impl Default for HealOptions {
    fn default() -> Self {
        Self {
            tolerance_mm: 1e-3,
            max_move_mm: 0.5,
        }
    }
}

/// Summary geometric metrics for a STEP solid before or after healing.
#[derive(Debug, Clone, PartialEq)]
pub struct HealMetrics {
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub faces: usize,
    pub solids: usize,
}

/// Diagnostics reported directly by `springrep::step::read` during Pass 1.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct ImportDiagnostics {
    pub rejected: Vec<String>,
    pub healed_count: usize,
    pub healed_max_moved_mm: f64,
    pub healed_max_surfaces_mm: f64,
    pub tolerant_count: usize,
    pub tolerant_max_mm: f64,
    pub crossed_count: usize,
    pub turned_bounds_count: usize,
    pub placement_adjustments_count: usize,
    pub placement_max_moved_mm: f64,
}

/// Complete report from running [`heal_step`].
#[derive(Debug, Clone)]
pub struct HealReport {
    pub name: String,
    pub step_output: String,
    pub changed: bool,
    pub clean: bool,
    pub actions: Vec<String>,
    pub max_displacement_mm: f64,
    pub delta_volume_mm3: f64,
    pub delta_bbox_mm: [f64; 3],
    pub metrics_before: Option<HealMetrics>,
    pub metrics_after: HealMetrics,
    pub import_diagnostics: ImportDiagnostics,
    pub defects_before: AuditReport,
    pub defects_after: AuditReport,
    pub warnings: Vec<String>,
}

fn clean_zero(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v }
}

fn arr_clean(v: Vec3) -> [f64; 3] {
    [clean_zero(v.x), clean_zero(v.y), clean_zero(v.z)]
}

fn validity_audit_options() -> AuditOptions {
    AuditOptions {
        min_wall_mm: 0.0,
        min_fillet_mm: 0.0,
        max_solids: None,
        check_interpenetration: false,
    }
}

fn metrics_of(brep: &Brep) -> Option<HealMetrics> {
    if brep.face_count() == 0 {
        return None;
    }
    let bb = measure::bbox(brep);
    let bmin = arr_clean(bb.min);
    let bmax = arr_clean(bb.max);
    if !bmin.iter().all(|v| v.is_finite()) || !bmax.iter().all(|v| v.is_finite()) {
        return None;
    }
    let solids = crate::audit::outer_solid_count(brep);
    let vol = if solids > 0 {
        let v = measure::volume(brep);
        if v.is_finite() { v } else { 0.0 }
    } else {
        0.0
    };
    let area = measure::area(brep);
    Some(HealMetrics {
        volume_mm3: clean_zero(vol),
        area_mm2: if area.is_finite() { area.max(0.0) } else { 0.0 },
        bbox_min_mm: bmin,
        bbox_max_mm: bmax,
        faces: brep.face_count(),
        solids,
    })
}

fn collect_import_diagnostics(imp: &step::Import) -> ImportDiagnostics {
    let mut diag = ImportDiagnostics {
        rejected: imp.rejected.clone(),
        healed_count: imp.healed.len(),
        tolerant_count: imp.tolerant.len(),
        crossed_count: imp.crossed.len(),
        turned_bounds_count: imp.turned_bounds.len(),
        placement_adjustments_count: imp.placement_adjustments.len(),
        ..Default::default()
    };
    for h in &imp.healed {
        if h.moved.is_finite() {
            diag.healed_max_moved_mm = diag.healed_max_moved_mm.max(h.moved);
        }
        if h.surfaces.is_finite() {
            diag.healed_max_surfaces_mm = diag.healed_max_surfaces_mm.max(h.surfaces);
        }
    }
    for t in &imp.tolerant {
        if t.largest.is_finite() {
            diag.tolerant_max_mm = diag.tolerant_max_mm.max(t.largest);
        }
    }
    for p in &imp.placement_adjustments {
        if p.moved.is_finite() {
            diag.placement_max_moved_mm = diag.placement_max_moved_mm.max(p.moved);
        }
    }
    diag
}

pub(crate) fn import_needs_gap_audit(imp: &step::Import) -> bool {
    let mut max_healed = 0.0_f64;
    let mut max_tolerant = 0.0_f64;
    let mut max_placement = 0.0_f64;
    let mut non_finite = false;
    for h in &imp.healed {
        if !h.moved.is_finite() || !h.surfaces.is_finite() {
            non_finite = true;
        } else {
            max_healed = max_healed.max(h.moved).max(h.surfaces);
        }
    }
    for t in &imp.tolerant {
        if !t.largest.is_finite() {
            non_finite = true;
        } else {
            max_tolerant = max_tolerant.max(t.largest);
        }
    }
    for p in &imp.placement_adjustments {
        if !p.moved.is_finite() {
            non_finite = true;
        } else {
            max_placement = max_placement.max(p.moved);
        }
    }
    let multi_solid_healed = !imp.healed.is_empty() && imp.brep.solid_ids().count() > 1;
    non_finite
        || !imp.rejected.is_empty()
        || !imp.crossed.is_empty()
        || multi_solid_healed
        || (max_healed + max_tolerant) > 1e-3
        || max_placement > 1e-3
}

/// Extract raw unhealed 3D coordinates of `VERTEX_POINT` entities (and count
/// `MANIFOLD_SOLID_BREP` / `ADVANCED_FACE` entities) directly from ISO 10303-21 bytes.
/// Runs in linear time with zero healing side effects so Pass 2/3 displacements can
/// always be measured against the true original input vertices.
fn scan_raw_step_geometry(bytes: &[u8]) -> (Vec<Vec3>, usize, usize) {
    let Ok(text) = std::str::from_utf8(bytes) else {
        return (Vec::new(), 0, 0);
    };
    let mut cartesian: HashMap<u64, Vec3> = HashMap::new();
    let mut vertex_refs: Vec<u64> = Vec::new();
    let mut solid_entities = 0usize;
    let mut face_entities = 0usize;

    for raw_stmt in text.split(';') {
        let s = raw_stmt.trim();
        let Some(rest) = s.strip_prefix('#') else {
            continue;
        };
        let Some((id_str, rhs)) = rest.split_once('=') else {
            continue;
        };
        let Ok(id) = id_str.trim().parse::<u64>() else {
            continue;
        };
        let rhs = rhs.trim();
        if let Some(after) = rhs.strip_prefix("CARTESIAN_POINT") {
            if let Some(open1) = after.find('(')
                && let Some(open2_rel) = after[open1 + 1..].find('(')
            {
                let start = open1 + 1 + open2_rel + 1;
                if let Some(end_rel) = after[start..].find(')') {
                    let mut coords = [0.0_f64; 3];
                    let mut n = 0usize;
                    for tok in after[start..start + end_rel].split(',') {
                        if n >= 3 {
                            n = 4;
                            break;
                        }
                        if let Ok(v) = tok.trim().parse::<f64>()
                            && v.is_finite()
                        {
                            coords[n] = v;
                            n += 1;
                        }
                    }
                    if n == 3 {
                        cartesian.insert(id, Vec3::new(coords[0], coords[1], coords[2]));
                    }
                }
            }
        } else if let Some(after) = rhs.strip_prefix("VERTEX_POINT") {
            if let Some(hash_pos) = after.find('#') {
                let tail = &after[hash_pos + 1..];
                let end = tail
                    .find(|c: char| !c.is_ascii_digit())
                    .unwrap_or(tail.len());
                if let Ok(cp_id) = tail[..end].parse::<u64>() {
                    vertex_refs.push(cp_id);
                }
            }
        } else if rhs.starts_with("MANIFOLD_SOLID_BREP") || rhs.starts_with("BREP_WITH_VOIDS") {
            solid_entities += 1;
        } else if rhs.starts_with("ADVANCED_FACE") {
            face_entities += 1;
        }
    }

    let pts = vertex_refs
        .into_iter()
        .filter_map(|cp_id| cartesian.get(&cp_id).copied())
        .collect();
    (pts, solid_entities, face_entities)
}

fn brep_vertices(brep: &Brep) -> Vec<Vec3> {
    brep.vertex_ids()
        .map(|v| brep.vertex(v).point)
        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        .collect()
}

fn bbox_of_points(pts: &[Vec3]) -> Option<([f64; 3], [f64; 3])> {
    if pts.is_empty() {
        return None;
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &p in pts {
        lo[0] = lo[0].min(p.x);
        lo[1] = lo[1].min(p.y);
        lo[2] = lo[2].min(p.z);
        hi[0] = hi[0].max(p.x);
        hi[1] = hi[1].max(p.y);
        hi[2] = hi[2].max(p.z);
    }
    if lo.iter().all(|v| v.is_finite()) && hi.iter().all(|v| v.is_finite()) {
        Some((
            [clean_zero(lo[0]), clean_zero(lo[1]), clean_zero(lo[2])],
            [clean_zero(hi[0]), clean_zero(hi[1]), clean_zero(hi[2])],
        ))
    } else {
        None
    }
}

/// Directed Hausdorff vertex distance `max_{a in A} min_{b in B} ||a - b||`,
/// computed in O(|A| + |B|) time using a 27-neighbor spatial grid with cell size
/// `search_radius`. Returns `f64::INFINITY` if any point in `A` has no neighbor in `B`
/// within `search_radius` (immediately proving displacement exceeds `search_radius`).
fn directed_vertex_shift_bounded(pts_a: &[Vec3], pts_b: &[Vec3], search_radius: f64) -> f64 {
    if pts_a.is_empty() || pts_b.is_empty() {
        return 0.0;
    }
    let cell = search_radius.max(1e-4);
    const MAX_CELL_COORD: f64 = 1e15;
    let mut grid: HashMap<(i64, i64, i64), Vec<Vec3>> = HashMap::with_capacity(pts_b.len());
    let mut overflow_b = false;
    for &p in pts_b {
        let fx = (p.x / cell).floor();
        let fy = (p.y / cell).floor();
        let fz = (p.z / cell).floor();
        if fx.abs() > MAX_CELL_COORD || fy.abs() > MAX_CELL_COORD || fz.abs() > MAX_CELL_COORD {
            overflow_b = true;
            break;
        }
        grid.entry((fx as i64, fy as i64, fz as i64))
            .or_default()
            .push(p);
    }
    if overflow_b {
        return f64::INFINITY;
    }

    let r2_bound = cell * cell;
    let mut worst_d2 = 0.0_f64;
    for &a in pts_a {
        let fx = (a.x / cell).floor();
        let fy = (a.y / cell).floor();
        let fz = (a.z / cell).floor();
        if fx.abs() > MAX_CELL_COORD || fy.abs() > MAX_CELL_COORD || fz.abs() > MAX_CELL_COORD {
            return f64::INFINITY;
        }
        let cx = fx as i64;
        let cy = fy as i64;
        let cz = fz as i64;
        let mut best_d2 = f64::INFINITY;
        for dx in -1_i64..=1 {
            for dy in -1_i64..=1 {
                for dz in -1_i64..=1 {
                    let (Some(nx), Some(ny), Some(nz)) =
                        (cx.checked_add(dx), cy.checked_add(dy), cz.checked_add(dz))
                    else {
                        continue;
                    };
                    if let Some(bucket) = grid.get(&(nx, ny, nz)) {
                        for &b in bucket {
                            let d = a - b;
                            let d2 = d.dot(d);
                            if d2 < best_d2 {
                                best_d2 = d2;
                            }
                        }
                    }
                }
            }
        }
        if best_d2 > r2_bound {
            // No neighbor within `cell`: exact global distance is guaranteed > `search_radius`.
            return f64::INFINITY;
        }
        if best_d2 > worst_d2 {
            worst_d2 = best_d2;
        }
    }
    worst_d2.sqrt()
}

/// Bidirectional Hausdorff vertex shift between `orig` and `cand` (catches both
/// moved vertices and collapsed vertices), bounded in O(V) time by `max_move_mm`.
fn bidirectional_vertex_shift(orig: &[Vec3], cand: &[Vec3], max_move_mm: f64) -> f64 {
    let search_r = max_move_mm + 1e-6;
    let d_ab = directed_vertex_shift_bounded(orig, cand, search_r);
    if !d_ab.is_finite() || d_ab > search_r {
        return d_ab;
    }
    let d_ba = directed_vertex_shift_bounded(cand, orig, search_r);
    d_ab.max(d_ba)
}

fn defect_score(report: &AuditReport, rejected_count: usize) -> (usize, usize, usize, usize) {
    let fatal = rejected_count
        + report
            .warnings
            .iter()
            .filter(|w| w.severity == AuditSeverity::Error)
            .count();
    let open = report
        .warnings
        .iter()
        .filter(|w| w.code == "open_mesh_edges")
        .map(|w| w.count.unwrap_or(1))
        .sum();
    let non_manifold = report
        .warnings
        .iter()
        .filter(|w| {
            matches!(
                w.code.as_str(),
                "non_manifold_mesh_edges" | "non_manifold_mesh_vertices"
            )
        })
        .map(|w| w.count.unwrap_or(1))
        .sum();
    let total = rejected_count + report.warnings.len();
    (fatal, open, non_manifold, total)
}

fn bbox_delta_vec(before: &HealMetrics, after: &HealMetrics) -> [f64; 3] {
    [
        clean_zero(
            (after.bbox_min_mm[0] - before.bbox_min_mm[0])
                .abs()
                .max((after.bbox_max_mm[0] - before.bbox_max_mm[0]).abs()),
        ),
        clean_zero(
            (after.bbox_min_mm[1] - before.bbox_min_mm[1])
                .abs()
                .max((after.bbox_max_mm[1] - before.bbox_max_mm[1]).abs()),
        ),
        clean_zero(
            (after.bbox_min_mm[2] - before.bbox_min_mm[2])
                .abs()
                .max((after.bbox_max_mm[2] - before.bbox_max_mm[2]).abs()),
        ),
    ]
}

fn has_micro_edges(brep: &Brep) -> bool {
    for eid in brep.edge_ids() {
        let e = brep.edge(eid);
        // Skip degenerate pole edges and closed periodic edges (e.g. full circles where start == end).
        if e.is_degenerate() || e.start == e.end {
            continue;
        }
        let p0 = brep.vertex(e.start).point;
        let p1 = brep.vertex(e.end).point;
        let chord = (p1 - p0).norm();
        let vtol = brep
            .vertex_tolerance(e.start)
            .max(brep.vertex_tolerance(e.end))
            .max(springrep::tol::LINEAR);
        if chord < vtol {
            // Also verify midpoint stays close so a nearly-closed arc isn't mistaken for a micro-edge.
            let near_mid = e.curve.as_ref().is_none_or(|c| {
                let mid = c.eval(0.5 * (e.range.0 + e.range.1));
                (mid - p0).norm() < vtol * 2.0
            });
            if near_mid {
                return true;
            }
        }
    }
    false
}

fn passes_volume_and_face_guard(
    baseline: Option<&HealMetrics>,
    cand: &HealMetrics,
    max_move_mm: f64,
) -> bool {
    if cand.faces == 0 {
        return false;
    }
    let Some(base) = baseline else {
        return true;
    };
    // Never degrade from a closed solid to zero closed solids.
    if base.solids > 0 && cand.solids == 0 {
        return false;
    }
    // Never silently drop major faces (>20% or below 4 faces) just to pass audit.
    if base.faces >= 4 {
        let max_drop = (base.faces / 5).max(1);
        if cand.faces < 4 || cand.faces < base.faces.saturating_sub(max_drop) {
            return false;
        }
    }
    // Bounding-box shift must stay within --max-move.
    let db = bbox_delta_vec(base, cand);
    if db.iter().any(|&d| d > max_move_mm + 1e-6) {
        return false;
    }
    // When baseline had positive closed volume, bound volume drift strictly by max_move_mm.
    if base.solids > 0 && base.volume_mm3 > 1e-6 {
        let dv = (cand.volume_mm3 - base.volume_mm3).abs();
        let allowed = if max_move_mm == 0.0 {
            1e-5 * base.volume_mm3.max(1.0)
        } else {
            let geom_bound = max_move_mm * base.area_mm2.max(1.0) * 1.5;
            geom_bound.min(base.volume_mm3 * 0.25).max(1e-5)
        };
        if dv > allowed + 1e-6 {
            return false;
        }
    }
    true
}

fn append_rejected_warnings(report: &mut AuditReport, rejected: &[String]) {
    for msg in rejected.iter().take(8) {
        report.warnings.push(AuditWarning {
            code: "step_rejected".into(),
            severity: AuditSeverity::Error,
            message: format!("STEP entity rejected: {msg}"),
            count: Some(1),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
    }
    if !rejected.is_empty() {
        report.passed = false;
        report.solid_valid = false;
    }
}

fn needs_sewing(report: &AuditReport, has_candidate: bool, rejected: &[String]) -> bool {
    if !has_candidate || !rejected.is_empty() || report.solids == 0 {
        return true;
    }
    report.warnings.iter().any(|w| {
        matches!(
            w.code.as_str(),
            "open_mesh_edges" | "empty_solid" | "solid_invalid"
        )
    })
}

fn build_preflight_haecceity_report(bytes: &[u8], rejected: &[String]) -> AuditReport {
    let mut warnings = Vec::new();
    for msg in rejected.iter().take(8) {
        warnings.push(AuditWarning {
            code: "step_rejected".into(),
            severity: AuditSeverity::Error,
            message: format!("STEP entity rejected: {msg}"),
            count: Some(1),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
    }
    #[cfg(any(feature = "ap242", feature = "survey"))]
    let (faces, solids) = if let Ok(part) = haecceity::step::read_step(bytes) {
        let meshes = part.mesh(0.25, 0.35);
        let open = haecceity::mesh::open_edges(&meshes);
        let total_open: usize = open.iter().copied().sum();
        if total_open > 0 {
            let affected: Vec<usize> = open
                .iter()
                .enumerate()
                .filter_map(|(i, &c)| (c > 0).then_some(i))
                .collect();
            let mut obbox: Option<[[f64; 3]; 2]> = None;
            for &fi in &affected {
                if let Some(Ok(fm)) = meshes.get(fi) {
                    for &[x, y, z] in &fm.points {
                        if x.is_finite() && y.is_finite() && z.is_finite() {
                            match &mut obbox {
                                Some([lo, hi]) => {
                                    lo[0] = lo[0].min(x);
                                    lo[1] = lo[1].min(y);
                                    lo[2] = lo[2].min(z);
                                    hi[0] = hi[0].max(x);
                                    hi[1] = hi[1].max(y);
                                    hi[2] = hi[2].max(z);
                                }
                                None => obbox = Some([[x, y, z], [x, y, z]]),
                            }
                        }
                    }
                }
            }
            let loc = obbox.map(|[lo, hi]| {
                [
                    clean_zero(0.5 * (lo[0] + hi[0])),
                    clean_zero(0.5 * (lo[1] + hi[1])),
                    clean_zero(0.5 * (lo[2] + hi[2])),
                ]
            });
            warnings.push(AuditWarning {
                code: "open_mesh_edges".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "unhealed STEP shell has {total_open} open boundary edge(s) across {} face(s)",
                    affected.len()
                ),
                count: Some(total_open),
                measured_mm: None,
                threshold_mm: None,
                location_mm: loc,
                bbox_mm: obbox,
                faces: affected,
                edges: Vec::new(),
                feature: None,
            });
        }
        (part.faces.len(), part.solids.len())
    } else {
        (0, 0)
    };
    #[cfg(not(any(feature = "ap242", feature = "survey")))]
    let (faces, solids) = {
        let _ = bytes;
        (0usize, 0usize)
    };
    AuditReport {
        passed: warnings.is_empty(),
        solid_valid: false,
        solids,
        faces,
        topology: crate::TopologySummary::default(),
        min_wall: None,
        inter_solid_min_clearance_mm: None,
        touching_pairs: 0,
        interfering_pairs: 0,
        warnings,
    }
}

/// Verify written STEP bytes by round-tripping through `springrep::step` and running
/// the full B-rep + tessellation + mesh manifoldness audit.
///
/// Tolerant solids that require local vertex/edge tolerances (`strict: true` rejects
/// gaps `> 1e-7 mm` while `strict: false` reads a valid watertight solid) emit
/// non-fatal `AuditSeverity::Warning` entries (`step_roundtrip_unstrict` /
/// `step_roundtrip_tolerant`) without marking `solid_valid = false` or failing `clean`.
/// Only real fatal defects (`step_rejected` on tolerant read, `solid_invalid`,
/// `empty_solid`, `self_intersection`, `untriangulated_faces`,
/// `fine_tessellation_failed`, `non_manifold_mesh_edges`, `non_manifold_mesh_vertices`,
/// and verified `open_mesh_edges`) fail `clean`.
pub fn verify_step_roundtrip(
    bytes: &[u8],
    name: &str,
) -> Result<(bool, AuditReport, Option<HealMetrics>)> {
    let v_opts = validity_audit_options();
    let strict_res = step::read_with(bytes, name, &step::ReadOptions::default().strict(true));
    let mut strict_notices: Vec<String> = Vec::new();
    let (
        reread_brep,
        reread_rejected,
        reread_crossed,
        reread_tolerant,
        reread_healed_max_mm,
        reread_needs_gap_audit,
    ) = match strict_res {
        Ok(imp) if imp.brep.face_count() > 0 && imp.rejected.is_empty() => {
            let needs_gap = import_needs_gap_audit(&imp);
            (
                Some(imp.brep),
                imp.rejected,
                imp.crossed.len(),
                imp.tolerant.len(),
                0.0_f64,
                needs_gap,
            )
        }
        Ok(imp) => {
            strict_notices.extend(imp.rejected.iter().cloned());
            // Tolerant read (`strict: false`) validates real-world STEP solids that use local
            // tolerances (which `springrep::step::write` records in header uncertainty) while still
            // catching broken exports whose gaps exceed their declared `1.E-7` uncertainty.
            match step::read_with(bytes, name, &step::ReadOptions::default().strict(false)) {
                Ok(fb) => {
                    let diag = collect_import_diagnostics(&fb);
                    let moved = diag.healed_max_moved_mm.max(diag.healed_max_surfaces_mm);
                    let needs_gap = import_needs_gap_audit(&fb);
                    (
                        (fb.brep.face_count() > 0).then_some(fb.brep),
                        fb.rejected,
                        fb.crossed.len(),
                        fb.tolerant.len(),
                        moved,
                        needs_gap,
                    )
                }
                Err(_) => {
                    let needs_gap = import_needs_gap_audit(&imp);
                    (
                        (imp.brep.face_count() > 0).then_some(imp.brep),
                        imp.rejected,
                        imp.crossed.len(),
                        imp.tolerant.len(),
                        0.0_f64,
                        needs_gap,
                    )
                }
            }
        }
        Err(e) => {
            return Err(Error::export(format!("STEP round-trip read failed: {e}")));
        }
    };

    let mut report = if let Some(ref b) = reread_brep {
        let mut rep = audit_brep_with_lazy_step(
            b,
            None,
            Some(bytes),
            || None,
            reread_needs_gap_audit,
            &v_opts,
        );
        append_rejected_warnings(&mut rep, &reread_rejected);
        rep
    } else {
        build_preflight_haecceity_report(bytes, &reread_rejected)
    };
    // Distinguish genuine tolerant STEP solids (`reread_tolerant > 0` or sub-micron roundoff)
    // from broken exported STEPs that required significant geometric healing (`> 1e-3 mm`) on readback.
    if reread_tolerant == 0 && reread_healed_max_mm > 1e-3 {
        report.warnings.push(AuditWarning {
            code: "step_roundtrip_healed".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "exported STEP required {reread_healed_max_mm:.4} mm geometric healing on readback"
            ),
            count: Some(1),
            measured_mm: Some(reread_healed_max_mm),
            threshold_mm: Some(1e-3),
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
        report.passed = false;
        report.solid_valid = false;
    } else {
        for msg in strict_notices.iter().take(4) {
            if !reread_rejected.contains(msg) {
                report.warnings.push(AuditWarning {
                    code: "step_roundtrip_unstrict".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "exported STEP required local tolerances on readback (strict read notice: {msg})"
                    ),
                    count: Some(1),
                    measured_mm: None,
                    threshold_mm: None,
                    location_mm: None,
                    bbox_mm: None,
                    faces: Vec::new(),
                    edges: Vec::new(),
                    feature: None,
                });
                report.passed = false;
            }
        }
    }
    if reread_tolerant > 0 {
        report.warnings.push(AuditWarning {
            code: "step_roundtrip_tolerant".into(),
            severity: AuditSeverity::Warning,
            message: format!(
                "exported STEP uses local tolerances on {reread_tolerant} solid(s) during readback"
            ),
            count: Some(reread_tolerant),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
        report.passed = false;
    }
    if reread_crossed > 0
        && !report
            .warnings
            .iter()
            .any(|w| w.code == "self_intersection")
    {
        report.warnings.push(AuditWarning {
            code: "self_intersection".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "exported STEP reported {reread_crossed} crossed face pair(s) on readback"
            ),
            count: Some(reread_crossed),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
        report.passed = false;
        report.solid_valid = false;
    }

    let metrics = reread_brep.as_ref().and_then(metrics_of);
    let clean = report.solid_valid
        && !report.has_errors()
        && reread_rejected.is_empty()
        && reread_crossed == 0;
    Ok((clean, report, metrics))
}

/// Verify exported STEP bytes against the built B-rep solid:
/// 1. Round-trips the STEP bytes via [`verify_step_roundtrip`].
/// 2. Audits the built B-rep itself for B-rep validity, self-crossings, and mesh
///    manifoldness (so non-manifold built solids that STEP splits into separate
///    `MANIFOLD_SOLID_BREP`s on export cannot slip past `--verify`).
/// 3. Compares `(solids, voids)` topology and solid volume between the built B-rep
///    and the STEP read-back, failing with `step_topology_drift` or
///    `step_roundtrip_volume_drift` if STEP export/read-back changes either.
pub(crate) fn verify_brep_step_roundtrip(
    built: &Brep,
    bytes: &[u8],
    name: &str,
) -> Result<(bool, AuditReport, Option<HealMetrics>)> {
    let (rt_clean, mut report, metrics) = verify_step_roundtrip(bytes, name)?;
    let v_opts = validity_audit_options();
    // Pass `None` for raw STEP bytes because `verify_step_roundtrip` above already ran
    // haecceity on `(reread_brep, bytes)`; reusing `bytes` here would duplicate gap
    // checks on tolerant solids and mismatch solid indices on multi-outer or hierarchical
    // assembly exports.
    let built_report = audit_brep_with_lazy_step(built, None, None, || None, false, &v_opts);

    if !built_report.solid_valid {
        report.solid_valid = false;
        report.passed = false;
    }
    for w in built_report.warnings {
        if !report
            .warnings
            .iter()
            .any(|existing| existing.code == w.code && existing.message == w.message)
        {
            if w.severity == AuditSeverity::Error {
                report.solid_valid = false;
            }
            report.passed = false;
            report.warnings.push(w);
        }
    }

    let built_topo = &built_report.topology;
    let readback_topo = &report.topology;
    if built_topo.solids != readback_topo.solids || built_topo.voids != readback_topo.voids {
        report.warnings.push(AuditWarning {
            code: "step_topology_drift".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "STEP round-trip changed topology: built solid has {} solid(s), {} void(s) but STEP read-back has {} solid(s), {} void(s)",
                built_topo.solids, built_topo.voids, readback_topo.solids, readback_topo.voids
            ),
            count: Some(1),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
        report.solid_valid = false;
        report.passed = false;
    }

    let built_solids = crate::audit::outer_solid_count(built);
    if built_solids > 0
        && let Some(ref m) = metrics
    {
        let exp_vol = measure::volume(built);
        let vol_drifted = exp_vol.is_finite()
            && exp_vol > 1e-9
            && (!m.volume_mm3.is_finite() || {
                let diff = (m.volume_mm3 - exp_vol).abs();
                let rel = diff / exp_vol;
                rel > 1e-3 && diff > 1e-6
            });
        if m.solids == 0 || vol_drifted {
            let rel_pct = if exp_vol.is_finite() && exp_vol > 1e-9 && m.volume_mm3.is_finite() {
                ((m.volume_mm3 - exp_vol).abs() / exp_vol) * 100.0
            } else {
                100.0
            };
            report.warnings.push(AuditWarning {
                code: "step_roundtrip_volume_drift".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "exported STEP round-trip volume {:.6} mm^3 drifted {:.3}% from built {:.6} mm^3 (solids={})",
                    m.volume_mm3, rel_pct, exp_vol, m.solids,
                ),
                count: Some(1),
                measured_mm: None,
                threshold_mm: None,
                location_mm: None,
                bbox_mm: None,
                faces: Vec::new(),
                edges: Vec::new(),
                feature: None,
            });
            report.solid_valid = false;
            report.passed = false;
        }
    }

    let clean = rt_clean && report.solid_valid && !report.has_errors();
    Ok((clean, report, metrics))
}

/// Run the opt-in multi-pass STEP healing pipeline on raw STEP bytes and verify
/// the resulting AP214 STEP via round-trip readback + full audit.
pub fn heal_step(bytes: &[u8], name: &str, options: &HealOptions) -> Result<HealReport> {
    if !options.tolerance_mm.is_finite() || options.tolerance_mm <= 0.0 {
        return Err(Error::usage(
            "heal --tolerance must be a positive finite length in mm",
        ));
    }
    if !options.max_move_mm.is_finite() || options.max_move_mm < 0.0 {
        return Err(Error::usage(
            "heal --max-move must be a non-negative finite length in mm",
        ));
    }

    let v_opts = validity_audit_options();
    let mut warnings = Vec::new();
    let mut actions: Vec<String> = Vec::new();

    // 0. Scan raw input STEP vertex coordinates & entity counts before any healing runs.
    let (raw_vertices, raw_solid_entities, raw_face_entities) = scan_raw_step_geometry(bytes);

    // 1. Pre-flight: strict read (unhealed) + Pass 1 standard healing read.
    let strict_res = step::read_with(bytes, name, &step::ReadOptions::default().strict(true));
    let pass1_res = step::read_with(bytes, name, &step::ReadOptions::default().strict(false));

    let import_diagnostics = match &pass1_res {
        Ok(imp) => collect_import_diagnostics(imp),
        Err(e) => ImportDiagnostics {
            rejected: vec![e.to_string()],
            ..Default::default()
        },
    };

    let (strict_brep, strict_rejected, strict_needs_gap_audit) = match strict_res {
        Ok(imp) => {
            let needs_gap = import_needs_gap_audit(&imp);
            (
                (imp.brep.face_count() > 0).then_some(imp.brep),
                imp.rejected,
                needs_gap,
            )
        }
        Err(e) => (None, vec![e.to_string()], true),
    };

    let (pass1_brep, pass1_rejected) = match pass1_res {
        Ok(imp) => (
            (imp.brep.face_count() > 0).then_some(imp.brep),
            imp.rejected,
        ),
        Err(e) => (None, vec![e.to_string()]),
    };

    let mut defects_before = if let Some(ref sb) = strict_brep {
        let mut rep = audit_brep_with_lazy_step(
            sb,
            None,
            Some(bytes),
            || None,
            strict_needs_gap_audit,
            &v_opts,
        );
        append_rejected_warnings(&mut rep, &strict_rejected);
        rep
    } else {
        build_preflight_haecceity_report(bytes, &strict_rejected)
    };
    if strict_brep.is_none() && defects_before.warnings.is_empty() && !pass1_rejected.is_empty() {
        append_rejected_warnings(&mut defects_before, &pass1_rejected);
    }

    // Build baseline metrics strictly from unhealed pre-flight geometry (never from post-Pass-1 brep).
    let strict_metrics = strict_brep.as_ref().and_then(metrics_of);
    let metrics_before = strict_metrics.clone().or_else(|| {
        let (bmin, bmax) = bbox_of_points(&raw_vertices)?;
        Some(HealMetrics {
            volume_mm3: 0.0,
            area_mm2: 0.0,
            bbox_min_mm: bmin,
            bbox_max_mm: bmax,
            faces: raw_face_entities.max(defects_before.faces),
            solids: 0,
        })
    });

    // Reference vertices for true cumulative displacement checks across Passes 1–3.
    let orig_vertices: Vec<Vec3> = if let Some(ref sb) = strict_brep {
        brep_vertices(sb)
    } else {
        raw_vertices
    };

    let input_solid_count = strict_brep
        .as_ref()
        .map(crate::audit::outer_solid_count)
        .or_else(|| pass1_brep.as_ref().map(crate::audit::outer_solid_count))
        .unwrap_or(0)
        .max(raw_solid_entities);

    // 2. Pass 1 selection — standard springrep healing (strict: false).
    let pass1_disp = import_diagnostics
        .healed_max_moved_mm
        .max(import_diagnostics.healed_max_surfaces_mm)
        .max(import_diagnostics.placement_max_moved_mm);

    let mut best_brep: Option<Brep> = None;
    let mut best_audit: Option<AuditReport> = None;
    let mut best_rejected: Vec<String> = Vec::new();
    let mut max_displacement_mm = 0.0_f64;
    let pass1_exceeded_max_move = pass1_disp > options.max_move_mm + 1e-9;

    if let Some(ref sb) = strict_brep
        && strict_rejected.is_empty()
        && !defects_before.has_errors()
        && import_diagnostics.healed_count == 0
        && import_diagnostics.turned_bounds_count == 0
        && import_diagnostics.tolerant_count == 0
        && import_diagnostics.placement_adjustments_count == 0
    {
        // Input is already completely clean under strict read!
        best_brep = Some(sb.clone());
        best_audit = Some(defects_before.clone());
    } else if let Some(pb) = pass1_brep {
        let p1_metrics = metrics_of(&pb);
        let guard_ok = p1_metrics.as_ref().is_some_and(|cm| {
            passes_volume_and_face_guard(strict_metrics.as_ref(), cm, options.max_move_mm)
        });
        if !pass1_exceeded_max_move && guard_ok {
            let mut rep = audit_brep(&pb, None, None, &v_opts);
            append_rejected_warnings(&mut rep, &pass1_rejected);
            if import_diagnostics.healed_count > 0 {
                actions.push("step_heal".into());
            }
            if import_diagnostics.turned_bounds_count > 0 {
                actions.push("turned_bounds".into());
            }
            if import_diagnostics.placement_adjustments_count > 0 {
                actions.push("placement_adjustments".into());
            }
            max_displacement_mm = max_displacement_mm.max(pass1_disp);
            best_brep = Some(pb);
            best_audit = Some(rep);
            best_rejected = pass1_rejected.clone();
        } else {
            if pass1_exceeded_max_move {
                warnings.push(format!(
                    "Pass 1 healing displacement ({pass1_disp:.4} mm) exceeded --max-move ({:.4} mm); skipped",
                    options.max_move_mm
                ));
            } else {
                warnings.push(
                    "Pass 1 healing failed face/volume guardrail against baseline; skipped".into(),
                );
            }
            if let Some(sb) = strict_brep.clone() {
                best_brep = Some(sb);
                best_audit = Some(defects_before.clone());
                best_rejected = strict_rejected.clone();
            }
        }
    } else if let Some(sb) = strict_brep.clone() {
        best_brep = Some(sb);
        best_audit = Some(defects_before.clone());
        best_rejected = strict_rejected.clone();
    }

    // 3. Pass 2 — Open-shell sewing fallback (only on single-solid / open-shell inputs
    //    when Pass 1 left open boundaries or failed, and never as a bypass around --max-move).
    let run_sew = !pass1_exceeded_max_move
        && input_solid_count <= 1
        && match &best_audit {
            Some(rep) => needs_sewing(rep, best_brep.is_some(), &best_rejected),
            None => true,
        };
    if run_sew {
        let cap = options.max_move_mm.min(0.1);
        let mut schedule = Vec::new();
        if options.tolerance_mm <= options.max_move_mm {
            schedule.push(options.tolerance_mm);
            if cap > options.tolerance_mm {
                let mid = (options.tolerance_mm * 10.0).min(cap);
                if (mid - options.tolerance_mm).abs() > 1e-9 {
                    schedule.push(mid);
                }
                if (cap - *schedule.last().unwrap()).abs() > 1e-9 {
                    schedule.push(cap);
                }
            }
        } else if options.max_move_mm > 0.0 {
            schedule.push(cap);
        }

        for tol in schedule {
            let Ok(sewn) = step::sew(bytes, tol) else {
                continue;
            };
            let Some(cand_metrics) = metrics_of(&sewn) else {
                continue;
            };
            if !passes_volume_and_face_guard(
                metrics_before.as_ref(),
                &cand_metrics,
                options.max_move_mm,
            ) {
                continue;
            }
            let sewn_verts = brep_vertices(&sewn);
            let disp = if !orig_vertices.is_empty() {
                bidirectional_vertex_shift(&orig_vertices, &sewn_verts, options.max_move_mm)
            } else if let Some(ref mb) = metrics_before {
                let db = bbox_delta_vec(mb, &cand_metrics);
                db[0].max(db[1]).max(db[2]).max(tol)
            } else {
                tol
            };
            if !disp.is_finite() || disp > options.max_move_mm + 1e-6 {
                warnings.push(format!(
                    "Pass 2 sew (tol {tol:.4} mm) displaced geometry beyond --max-move ({:.4} mm); skipped",
                    options.max_move_mm
                ));
                continue;
            }
            let cand_audit = audit_brep(&sewn, None, None, &v_opts);
            let better = match &best_audit {
                None => true,
                Some(cur) => defect_score(&cand_audit, 0) < defect_score(cur, best_rejected.len()),
            };
            if better {
                max_displacement_mm = max_displacement_mm.max(disp);
                best_brep = Some(sewn);
                best_audit = Some(cand_audit);
                best_rejected.clear();
                if !actions.iter().any(|a| a == "sew") {
                    actions.push("sew".into());
                }
                if best_audit
                    .as_ref()
                    .is_some_and(|r| r.solid_valid && !r.has_errors())
                {
                    break;
                }
            }
        }
    }

    // 4. Pass 3 — Targeted local cleanup (pcurve re-trim / micro-edge collapse) when defects remain.
    if let Some(ref cur_brep) = best_brep.clone()
        && let Some(ref cur_audit) = best_audit.clone()
        && cur_audit.has_errors()
    {
        let micro_present = has_micro_edges(cur_brep);
        let needs_retrim = cur_audit.warnings.iter().any(|w| {
            matches!(
                w.code.as_str(),
                "fine_tessellation_failed"
                    | "untriangulated_faces"
                    | "solid_invalid"
                    | "open_mesh_edges"
            )
        });
        if (micro_present || needs_retrim)
            && let Ok(stripped) = step::write_with(
                cur_brep,
                name,
                &step::WriteOptions::default().pcurves(false),
            )
        {
            let mut candidates: Vec<(Brep, &'static str, f64)> = Vec::new();
            if let Ok(re_imp) = step::read_with(
                stripped.as_bytes(),
                name,
                &step::ReadOptions::default().strict(false),
            ) && re_imp.brep.face_count() > 0
                && re_imp.rejected.is_empty()
            {
                let d = collect_import_diagnostics(&re_imp);
                let local_move = d.healed_max_moved_mm.max(d.healed_max_surfaces_mm);
                candidates.push((re_imp.brep, "pcurve_retrim", local_move));
            }
            if micro_present && input_solid_count <= 1 {
                let collapse_tol = options.tolerance_mm.min(options.max_move_mm).max(1e-5);
                if collapse_tol <= options.max_move_mm
                    && let Ok(collapsed) = step::sew(stripped.as_bytes(), collapse_tol)
                {
                    candidates.push((collapsed, "collapse_micro_edges", 0.0));
                }
            }

            let mut best_pass3_score = defect_score(cur_audit, best_rejected.len());
            let mut chosen: Option<(Brep, &'static str, f64)> = None;
            for (cand, action, local_move) in candidates {
                let Some(cm) = metrics_of(&cand) else {
                    continue;
                };
                if !passes_volume_and_face_guard(metrics_before.as_ref(), &cm, options.max_move_mm)
                {
                    continue;
                }
                let cand_verts = brep_vertices(&cand);
                let cumulative_move = if !orig_vertices.is_empty() {
                    bidirectional_vertex_shift(&orig_vertices, &cand_verts, options.max_move_mm)
                        .max(local_move)
                } else {
                    max_displacement_mm + local_move
                };
                if !cumulative_move.is_finite() || cumulative_move > options.max_move_mm + 1e-6 {
                    continue;
                }
                let ca = audit_brep(&cand, None, None, &v_opts);
                let score = defect_score(&ca, 0);
                if score < best_pass3_score {
                    best_pass3_score = score;
                    chosen = Some((cand, action, cumulative_move));
                    if score.0 == 0 {
                        break;
                    }
                }
            }
            if let Some((cand, action, cumulative_move)) = chosen {
                max_displacement_mm = max_displacement_mm.max(cumulative_move);
                best_brep = Some(cand);
                if !actions.iter().any(|a| a == action) {
                    actions.push(action.into());
                }
            }
        }
    }

    let Some(final_brep) = best_brep else {
        let reason = if pass1_exceeded_max_move {
            format!(
                "healing displacement ({pass1_disp:.4} mm) exceeds --max-move ({:.4} mm)",
                options.max_move_mm
            )
        } else if !import_diagnostics.rejected.is_empty() {
            import_diagnostics
                .rejected
                .iter()
                .take(4)
                .cloned()
                .collect::<Vec<_>>()
                .join("; ")
        } else {
            "STEP file contains no healable geometry".into()
        };
        return Err(Error::model(format!("STEP heal failed: {reason}")));
    };

    // 5. Write AP214 STEP and run post-flight round-trip audit on the actual written bytes.
    let step_output = step::write(&final_brep, name).map_err(|e| Error::export(e.to_string()))?;
    let (clean, defects_after, reread_metrics) =
        verify_step_roundtrip(step_output.as_bytes(), name)?;

    let metrics_after = reread_metrics
        .or_else(|| metrics_of(&final_brep))
        .ok_or_else(|| Error::export("healed STEP contains no valid geometry"))?;

    let (delta_volume_mm3, delta_bbox_mm) = match &metrics_before {
        Some(mb) => {
            let dv = if mb.solids > 0 {
                clean_zero(metrics_after.volume_mm3 - mb.volume_mm3)
            } else {
                0.0
            };
            (dv, bbox_delta_vec(mb, &metrics_after))
        }
        None => (0.0, [0.0, 0.0, 0.0]),
    };

    let changed = !actions.is_empty()
        || import_diagnostics.tolerant_count > 0
        || delta_volume_mm3.abs() > 1e-9
        || delta_bbox_mm.iter().any(|&d| d > 1e-9)
        || defects_before.warnings.len() != defects_after.warnings.len();

    Ok(HealReport {
        name: name.to_owned(),
        step_output,
        changed,
        clean,
        actions,
        max_displacement_mm: clean_zero(max_displacement_mm),
        delta_volume_mm3,
        delta_bbox_mm,
        metrics_before,
        metrics_after,
        import_diagnostics,
        defects_before,
        defects_after,
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bidirectional_vertex_shift_detects_collapsed_vertices() {
        // Collapsing vertex B=(1.0, 0, 0) onto A=(0, 0, 0) leaves only A in `cand`.
        // One-way cand->orig would report 0.0, whereas bidirectional must detect 1.0 mm!
        let orig = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)];
        let cand = vec![Vec3::new(0.0, 0.0, 0.0)];
        let shift_within = bidirectional_vertex_shift(&orig, &cand, 2.0);
        assert!((shift_within - 1.0).abs() < 1e-9, "got {shift_within}");
        let shift_over = bidirectional_vertex_shift(&orig, &cand, 0.5);
        assert!(!shift_over.is_finite() || shift_over > 0.5);
    }

    #[test]
    fn has_micro_edges_ignores_closed_circle_edges() {
        let cyl = crate::compile(
            &crate::parse(
                r#"partdown 2 part "Cyl" { sketch s on xy { p = circle(d: 10) } b = extrude(s, 8) }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert!(!has_micro_edges(cyl.solid()));
    }

    #[test]
    fn verify_step_roundtrip_distinguishes_submicron_tolerance_from_large_readback_healing() {
        let step = crate::compile(
            &crate::parse(
                r#"partdown 2 part "Box" { sketch s on xy { p = rect(20, 10) } b = extrude(s, 6) }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap()
        .export_step()
        .unwrap();

        let perturb = |dx: f64| -> String {
            let cp_id = step
                .lines()
                .find_map(|line| {
                    let pos = line.find("VERTEX_POINT(")?;
                    let hash = line[pos..].find('#')?;
                    let rest = &line[pos + hash..];
                    let end = rest.find([')', ',', ' ']).unwrap_or(rest.len());
                    Some(rest[..end].to_owned())
                })
                .expect("VERTEX_POINT");
            let prefix = format!("{cp_id}=");
            let mut out = String::with_capacity(step.len() + 32);
            let mut done = false;
            for line in step.lines() {
                if !done
                    && line.trim_start().starts_with(&prefix)
                    && line.contains("CARTESIAN_POINT")
                {
                    let first = line.find('(').unwrap();
                    let second = line[first + 1..].find('(').unwrap();
                    let open = first + 1 + second + 1;
                    let close = open + line[open..].find(')').unwrap();
                    let coords: Vec<f64> = line[open..close]
                        .split(',')
                        .map(|s| s.trim().parse::<f64>().unwrap())
                        .collect();
                    out.push_str(&format!(
                        "{}{:.9},{:.9},{:.9}{}\n",
                        &line[..open],
                        coords[0] + dx,
                        coords[1],
                        coords[2],
                        &line[close..]
                    ));
                    done = true;
                } else {
                    out.push_str(line);
                    out.push('\n');
                }
            }
            assert!(done);
            out
        };

        // 1. Small 0.0005 mm local tolerance (fails strict 1e-7 mm read, within 1e-3 mm):
        //    emits non-fatal Warning and keeps clean == true, solid_valid == true.
        let mild_step = perturb(0.0005);
        let (clean_mild, rep_mild, metrics_mild) =
            verify_step_roundtrip(mild_step.as_bytes(), "mild_tolerant").unwrap();
        assert!(
            clean_mild,
            "mild tolerant STEP must pass clean with warning: {:?}",
            rep_mild.warnings
        );
        assert!(rep_mild.solid_valid);
        assert!(!rep_mild.has_errors());
        assert!(metrics_mild.is_some());
        assert!(
            rep_mild.warnings.iter().any(|w| {
                w.code == "step_roundtrip_unstrict" && w.severity == AuditSeverity::Warning
            }),
            "expected non-fatal step_roundtrip_unstrict warning: {:?}",
            rep_mild.warnings
        );

        // 2. Broken unhealed 0.005 mm gap (not a tolerant solid; requires 0.005 mm healing):
        //    must still fail clean with AuditSeverity::Error `step_roundtrip_healed`.
        let gapped_step = perturb(0.005);
        let (clean_gap, rep_gap, _) =
            verify_step_roundtrip(gapped_step.as_bytes(), "broken_gapped").unwrap();
        assert!(!clean_gap);
        assert!(!rep_gap.solid_valid);
        assert!(
            rep_gap.warnings.iter().any(|w| {
                w.code == "step_roundtrip_healed" && w.severity == AuditSeverity::Error
            }),
            "expected fatal step_roundtrip_healed error: {:?}",
            rep_gap.warnings
        );
    }

    #[test]
    fn verify_brep_step_roundtrip_catches_volume_drift_and_micro_solids() {
        let build = |w: f64, d: f64, h: f64| {
            crate::compile(
                &crate::parse(&format!(
                    r#"partdown 2 part "B" {{ sketch s on xy {{ p = rect({w}, {d}) }} b = extrude(s, {h}) }}"#
                ))
                .unwrap(),
                &Default::default(),
            )
            .unwrap()
        };

        // 1. Drifted-volume box (20x10x6 built vs 20x10x8 STEP bytes) must fail with
        //    `step_roundtrip_volume_drift` (AuditSeverity::Error).
        let built_box = build(20.0, 10.0, 6.0);
        let drifted_step = build(20.0, 10.0, 8.0).export_step().unwrap();
        let (clean, rep, _) = built_box
            .verify_step_roundtrip(drifted_step.as_bytes())
            .unwrap();
        assert!(!clean);
        assert!(!rep.solid_valid);
        assert!(!rep.passed);
        assert!(
            rep.warnings.iter().any(|w| {
                w.code == "step_roundtrip_volume_drift" && w.severity == AuditSeverity::Error
            }),
            "expected fatal step_roundtrip_volume_drift: {:?}",
            rep.warnings
        );

        // 2. Micro-solid (~0.08^3 = 5.12e-4 mm^3) verified against a half-volume box STEP
        //    must still trigger `step_roundtrip_volume_drift` (diff = 2.56e-4 > 1e-6).
        let micro_built = build(0.08, 0.08, 0.08);
        let micro_half_step = build(0.08, 0.08, 0.04).export_step().unwrap();
        let (clean_m, rep_m, _) = micro_built
            .verify_step_roundtrip(micro_half_step.as_bytes())
            .unwrap();
        assert!(!clean_m);
        assert!(!rep_m.solid_valid);
        assert!(!rep_m.passed);
        assert!(
            rep_m.warnings.iter().any(|w| {
                w.code == "step_roundtrip_volume_drift" && w.severity == AuditSeverity::Error
            }),
            "expected fatal step_roundtrip_volume_drift on micro-solid: {:?}",
            rep_m.warnings
        );

        // 3. Empty / zero-solid Brep (`built_solids == 0`) must NOT falsely trigger
        //    `step_roundtrip_volume_drift`.
        let empty = Brep::new();
        let (_, rep_e, _) =
            verify_brep_step_roundtrip(&empty, drifted_step.as_bytes(), "empty").unwrap();
        assert!(
            !rep_e
                .warnings
                .iter()
                .any(|w| w.code == "step_roundtrip_volume_drift"),
            "zero-solid Brep must not emit step_roundtrip_volume_drift: {:?}",
            rep_e.warnings
        );
    }
}
