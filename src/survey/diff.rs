//! Feature-level, spatial-deviation, and semantic-PMI revision diffing
//! ranked largest difference first.

use super::{
    PmiDiffReport, RankedDiffReport, RankedDifference, describe_record, family_category,
    load_quiddity_pair, pmi,
};
use crate::Result;
use haecceity::{
    brep::Part,
    cloud::{FaceProbe, KdTree},
    geom::{Bounds, Surface, V3},
};
use quiddity::{
    correspondence::{self, Alignment, Class, Correspondence, Entry},
    recognition::{self, Record},
};
use serde_json::{Map, Value, json};
use std::collections::{BTreeMap, BTreeSet};

fn apply_alignment(align: &Alignment, p: V3) -> V3 {
    if !align.found {
        return p;
    }
    let r = align.rotation;
    let t = align.translation;
    [
        r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2] + t[0],
        r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2] + t[1],
        r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2] + t[2],
    ]
}

fn part_bounds(part: &Part) -> Option<([f64; 3], [f64; 3])> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for s in 0..part.solids.len() {
        let bb = part.solid_bounds(s);
        for k in 0..3 {
            lo[k] = lo[k].min(bb.min[k]);
            hi[k] = hi[k].max(bb.max[k]);
        }
    }
    if !lo[0].is_finite() {
        for f in 0..part.faces.len() {
            let bb = part.face_bounds(f);
            for k in 0..3 {
                lo[k] = lo[k].min(bb.min[k]);
                hi[k] = hi[k].max(bb.max[k]);
            }
        }
    }
    if lo.iter().all(|v| v.is_finite()) && hi.iter().all(|v| v.is_finite()) {
        Some((lo, hi))
    } else {
        None
    }
}

/// Returns `true` iff `align.found` is set and the rigid motion moves every bounding-box
/// corner of `part` by at most `1e-5 mm` with rotation within `1e-6` of the identity matrix.
fn is_aligned_identity(align: &Alignment, part: &Part) -> bool {
    if !align.found {
        return false;
    }
    const ROT_EPS: f64 = 1e-6;
    const DISP_EPS: f64 = 1e-5;
    let r = align.rotation;
    let rot_ok = (0..3).all(|i| {
        (0..3).all(|j| {
            let target = if i == j { 1.0 } else { 0.0 };
            (r[i][j] - target).abs() <= ROT_EPS
        })
    });
    if !rot_ok {
        return false;
    }
    if let Some((lo, hi)) = part_bounds(part) {
        for ix in 0..2 {
            let x = if ix == 0 { lo[0] } else { hi[0] };
            for iy in 0..2 {
                let y = if iy == 0 { lo[1] } else { hi[1] };
                for iz in 0..2 {
                    let z = if iz == 0 { lo[2] } else { hi[2] };
                    let p = [x, y, z];
                    let q = apply_alignment(align, p);
                    let dx = q[0] - p[0];
                    let dy = q[1] - p[1];
                    let dz = q[2] - p[2];
                    if (dx * dx + dy * dy + dz * dz).sqrt() > DISP_EPS {
                        return false;
                    }
                }
            }
        }
        true
    } else {
        align.translation.iter().all(|v| v.abs() <= DISP_EPS)
    }
}

fn sample_raw_part(part: &Part, deflection: f64) -> Vec<Vec<V3>> {
    let mut per_face = Vec::with_capacity(part.faces.len());
    for f in 0..part.faces.len() {
        let raw = part.face_cloud(f, deflection);
        let pts: Vec<V3> = raw
            .into_iter()
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .collect();
        per_face.push(pts);
    }
    per_face
}

fn build_tree(clouds: &[Vec<V3>]) -> KdTree {
    let total: usize = clouds.iter().map(Vec::len).sum();
    let mut all = Vec::with_capacity(total);
    for pts in clouds {
        all.extend_from_slice(pts);
    }
    KdTree::new(&all)
}

fn transform_clouds(raw: &[Vec<V3>], align: &Alignment) -> (Vec<Vec<V3>>, KdTree) {
    let total: usize = raw.iter().map(Vec::len).sum();
    let mut per_face = Vec::with_capacity(raw.len());
    let mut all = Vec::with_capacity(total);
    for pts in raw {
        let mut out = Vec::with_capacity(pts.len());
        for &p in pts {
            let q = apply_alignment(align, p);
            out.push(q);
            all.push(q);
        }
        per_face.push(out);
    }
    let tree = KdTree::new(&all);
    (per_face, tree)
}

struct SurfaceDeviation {
    dev_a: Vec<(f64, Option<[f64; 3]>)>,
    dev_b: Vec<(f64, Option<[f64; 3]>)>,
    global_max_dev: f64,
    global_max_pt: Option<[f64; 3]>,
    mean_dev_mm: f64,
}

struct DeviationContext<'a> {
    raw_clouds_a: Vec<Vec<V3>>,
    clouds_b: Vec<Vec<V3>>,
    areas_a: Vec<f64>,
    areas_b: Vec<f64>,
    total_area: f64,
    tree_a_id: KdTree,
    tree_b: KdTree,
    probes_a: TargetProbes<'a>,
    probes_b: TargetProbes<'a>,
}

impl<'a> DeviationContext<'a> {
    fn new(part_a: &'a Part, part_b: &'a Part, deflection: f64) -> Self {
        let raw_clouds_a = sample_raw_part(part_a, deflection);
        let clouds_b = sample_raw_part(part_b, deflection);
        let tree_a_id = build_tree(&raw_clouds_a);
        let tree_b = build_tree(&clouds_b);
        let areas_a: Vec<f64> = (0..part_a.faces.len())
            .map(|f| face_area(part_a, f))
            .collect();
        let areas_b: Vec<f64> = (0..part_b.faces.len())
            .map(|f| face_area(part_b, f))
            .collect();
        let total_area = areas_a.iter().sum::<f64>() + areas_b.iter().sum::<f64>();
        Self {
            raw_clouds_a,
            clouds_b,
            areas_a,
            areas_b,
            total_area,
            tree_a_id,
            tree_b,
            probes_a: TargetProbes::new(part_a),
            probes_b: TargetProbes::new(part_b),
        }
    }

    fn evaluate(&mut self, align: Option<&Alignment>) -> SurfaceDeviation {
        let transformed_a = align.map(|a| transform_clouds(&self.raw_clouds_a, a));
        let (clouds_a, tree_a): (&[Vec<V3>], &KdTree) = match &transformed_a {
            Some((clouds, tree)) => (clouds.as_slice(), tree),
            None => (self.raw_clouds_a.as_slice(), &self.tree_a_id),
        };
        let mut dev_a = vec![(0.0_f64, None); self.raw_clouds_a.len()];
        let mut dev_b = vec![(0.0_f64, None); self.clouds_b.len()];
        let mut global_max_dev = 0.0_f64;
        let mut global_max_pt: Option<[f64; 3]> = None;
        let mut area_weighted_dev = 0.0_f64;

        for (f, pts) in clouds_a.iter().enumerate() {
            let (d, pt) = face_max_deviation(pts, &mut self.probes_b, &self.tree_b, None);
            dev_a[f] = (d, pt);
            area_weighted_dev += d * self.areas_a.get(f).copied().unwrap_or(0.0);
            if d > global_max_dev {
                global_max_dev = d;
                global_max_pt = pt;
            }
        }
        for (f, pts) in self.clouds_b.iter().enumerate() {
            let (d, pt) = face_max_deviation(pts, &mut self.probes_a, tree_a, align);
            dev_b[f] = (d, pt);
            area_weighted_dev += d * self.areas_b.get(f).copied().unwrap_or(0.0);
            if d > global_max_dev {
                global_max_dev = d;
                global_max_pt = pt;
            }
        }

        let mean_dev_mm = if self.total_area > 0.0 {
            area_weighted_dev / self.total_area
        } else {
            0.0
        };
        SurfaceDeviation {
            dev_a,
            dev_b,
            global_max_dev,
            global_max_pt,
            mean_dev_mm,
        }
    }
}

/// Returns `true` when `candidate` achieves strictly better surface fit than `baseline`
/// (comparing area-normalized mean deviation in mm first, then max deviation in mm),
/// or ties on both metrics when `prefer_on_tie` is set.
fn deviation_is_better(
    candidate: &SurfaceDeviation,
    baseline: &SurfaceDeviation,
    prefer_on_tie: bool,
) -> bool {
    const EPS: f64 = 1e-4;
    if candidate.mean_dev_mm + EPS < baseline.mean_dev_mm {
        return true;
    }
    if baseline.mean_dev_mm + EPS < candidate.mean_dev_mm {
        return false;
    }
    if candidate.global_max_dev + EPS < baseline.global_max_dev {
        return true;
    }
    if baseline.global_max_dev + EPS < candidate.global_max_dev {
        return false;
    }
    prefer_on_tie
}

/// Returns `true` when the file frame (`dev_id`) should beat a non-identity alignment (`dev_al`).
/// For symmetric ties, standard `deviation_is_better(..., true)` applies; for unique non-symmetric
/// alignments, require strictly smaller mean deviation AND no increase in max deviation so a
/// protruding new feature on a genuinely rotated part cannot override the true rigid transform.
fn identity_beats_alignment(
    dev_id: &SurfaceDeviation,
    dev_al: &SurfaceDeviation,
    symmetric: bool,
) -> bool {
    const EPS: f64 = 1e-4;
    if symmetric {
        deviation_is_better(dev_id, dev_al, true)
    } else {
        dev_id.mean_dev_mm + EPS < dev_al.mean_dev_mm
            && dev_id.global_max_dev <= dev_al.global_max_dev + EPS
    }
}

fn part_diag(part: &Part) -> f64 {
    let Some((lo, hi)) = part_bounds(part) else {
        return 10.0;
    };
    let dx = hi[0] - lo[0];
    let dy = hi[1] - lo[1];
    let dz = hi[2] - lo[2];
    (dx * dx + dy * dy + dz * dz).sqrt().max(1.0)
}

struct TargetProbes<'a> {
    part: &'a Part,
    bounds: Vec<Bounds>,
    probes: Vec<Option<FaceProbe<'a>>>,
}

impl<'a> TargetProbes<'a> {
    fn new(part: &'a Part) -> Self {
        let bounds = (0..part.faces.len()).map(|f| part.face_bounds(f)).collect();
        let probes = (0..part.faces.len()).map(|_| None).collect();
        Self {
            part,
            bounds,
            probes,
        }
    }

    fn exact_distance(&mut self, q: V3, upper_bound: f64) -> f64 {
        let mut best = upper_bound;
        for f in 0..self.bounds.len() {
            if self.bounds[f].contains(q, best) {
                let probe = self.probes[f].get_or_insert_with(|| FaceProbe::new(self.part, f));
                let d = probe.distance(q);
                if d.is_finite() && d < best {
                    best = d;
                }
            }
        }
        best
    }
}

/// Directed max distance from sampled points of one face to the target `Part`,
/// using `target_tree` as an upper-bound filter and lazily cached `FaceProbe`s
/// so planar interior points never drop genuine protruding deviations.
fn face_max_deviation(
    pts: &[V3],
    target: &mut TargetProbes<'_>,
    target_tree: &KdTree,
    align_target: Option<&Alignment>,
) -> (f64, Option<[f64; 3]>) {
    if pts.is_empty() || target.bounds.is_empty() {
        return (0.0, None);
    }
    let mut best_d = 0.0_f64;
    let mut best_p: Option<[f64; 3]> = None;

    let mut candidates: Vec<(f64, V3)> = Vec::new();
    for &p in pts {
        let d = target_tree.nearest(p).1;
        if d.is_finite() && d > 1e-4 {
            candidates.push((d, p));
        }
    }
    if candidates.is_empty() {
        return (0.0, None);
    }
    candidates.sort_by(|a, b| b.0.total_cmp(&a.0));

    let to_target = |q: V3| -> V3 {
        let Some(a) = align_target.filter(|a| a.found) else {
            return q;
        };
        let d = [
            q[0] - a.translation[0],
            q[1] - a.translation[1],
            q[2] - a.translation[2],
        ];
        let r = a.rotation;
        [
            r[0][0] * d[0] + r[1][0] * d[1] + r[2][0] * d[2],
            r[0][1] * d[0] + r[1][1] * d[1] + r[2][1] * d[2],
            r[0][2] * d[0] + r[1][2] * d[1] + r[2][2] * d[2],
        ]
    };

    for (approx_d, q) in candidates {
        if approx_d <= best_d {
            break;
        }
        let exact_d = target.exact_distance(to_target(q), approx_d);
        if exact_d > best_d {
            best_d = exact_d;
            best_p = Some(q);
        }
    }
    (best_d, best_p)
}

fn face_area(part: &Part, face: usize) -> f64 {
    part.face_mass(face)
        .map(|m| m[0])
        .filter(|a| a.is_finite() && *a >= 0.0)
        .unwrap_or(0.0)
}

fn face_center(part: &Part, face: usize) -> Option<[f64; 3]> {
    let bb = part.face_bounds(face);
    if !bb.min.iter().all(|v| v.is_finite()) || !bb.max.iter().all(|v| v.is_finite()) {
        return None;
    }
    Some([
        0.5 * (bb.min[0] + bb.max[0]),
        0.5 * (bb.min[1] + bb.max[1]),
        0.5 * (bb.min[2] + bb.max[2]),
    ])
}

fn faces_bbox_center(part: &Part, faces: &[usize]) -> Option<[f64; 3]> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &f in faces {
        if f >= part.faces.len() {
            continue;
        }
        let bb = part.face_bounds(f);
        if bb.min.iter().all(|v| v.is_finite()) && bb.max.iter().all(|v| v.is_finite()) {
            for k in 0..3 {
                lo[k] = lo[k].min(bb.min[k]);
                hi[k] = hi[k].max(bb.max[k]);
            }
        }
    }
    if !lo[0].is_finite() {
        return None;
    }
    Some([
        0.5 * (lo[0] + hi[0]),
        0.5 * (lo[1] + hi[1]),
        0.5 * (lo[2] + hi[2]),
    ])
}

fn format_change_value(v: &Value) -> String {
    match v {
        Value::Number(n) => n
            .as_f64()
            .map(|x| format!("{x:.3}"))
            .unwrap_or_else(|| n.to_string()),
        Value::String(s) => s.clone(),
        Value::Array(arr) if arr.len() == 3 && arr.iter().all(|x| x.is_f64()) => {
            format!(
                "[{:.2}, {:.2}, {:.2}]",
                arr[0].as_f64().unwrap_or(0.0),
                arr[1].as_f64().unwrap_or(0.0),
                arr[2].as_f64().unwrap_or(0.0)
            )
        }
        other => other.to_string(),
    }
}

fn format_position_delta(ch: &correspondence::Change) -> Option<String> {
    let (Some(oa), Some(na)) = (ch.old.as_array(), ch.new.as_array()) else {
        return None;
    };
    if oa.len() != 3 || na.len() != 3 {
        return None;
    }
    let dx = na[0].as_f64().unwrap_or(0.) - oa[0].as_f64().unwrap_or(0.);
    let dy = na[1].as_f64().unwrap_or(0.) - oa[1].as_f64().unwrap_or(0.);
    let dz = na[2].as_f64().unwrap_or(0.) - oa[2].as_f64().unwrap_or(0.);
    let mut axes = Vec::new();
    let max_c = dx.abs().max(dy.abs()).max(dz.abs());
    if max_c > 1e-4 {
        if dx.abs() > 0.1 * max_c {
            axes.push(format!("X {dx:+.2}"));
        }
        if dy.abs() > 0.1 * max_c {
            axes.push(format!("Y {dy:+.2}"));
        }
        if dz.abs() > 0.1 * max_c {
            axes.push(format!("Z {dz:+.2}"));
        }
        return Some(format!("moved {} mm", axes.join(", ")));
    }
    None
}

fn entry_changes_value(entry: &Entry<String>) -> Value {
    let mut map = serde_json::to_value(&entry.changes)
        .ok()
        .and_then(|v| v.as_object().cloned())
        .unwrap_or_default();
    if !map.contains_key("position")
        && let Some(pos) = &entry.unaligned_position
        && let Ok(v) = serde_json::to_value(pos)
    {
        map.insert("position".into(), v);
    }
    Value::Object(map)
}

fn describe_feature_changes(entry: &Entry<String>) -> String {
    let mut bits = Vec::new();
    let mut described_pos = false;
    for (k, ch) in &entry.changes {
        if k == "position"
            && let Some(msg) = format_position_delta(ch)
        {
            bits.push(msg);
            described_pos = true;
            continue;
        }
        bits.push(format!(
            "{k} {} -> {}",
            format_change_value(&ch.old),
            format_change_value(&ch.new)
        ));
    }
    if !described_pos
        && let Some(pos) = &entry.unaligned_position
        && let Some(msg) = format_position_delta(pos)
    {
        bits.push(msg);
        described_pos = true;
    }
    if !described_pos && bits.is_empty() && entry.moved == Some(true) {
        bits.push("moved".into());
    }
    bits.join("; ")
}

fn face_surface_label(part: &Part, face: usize) -> String {
    let Some(f) = part.faces.get(face) else {
        return "surface".into();
    };
    match &f.surface {
        Surface::Plane { frame } => {
            let n = frame.z;
            format!("plane [{:.2}, {:.2}, {:.2}]", n[0], n[1], n[2])
        }
        Surface::Cylinder { radius, .. } => format!("cylinder Ø{:.2} mm", 2.0 * radius),
        Surface::Cone { semi_angle, .. } => {
            format!("cone ({:.1}°)", semi_angle.to_degrees())
        }
        Surface::Torus { minor, .. } => format!("torus R{minor:.2} mm"),
        Surface::Sphere { radius, .. } => format!("sphere R{radius:.2} mm"),
        _ => "surface".into(),
    }
}

/// Compute a ranked feature-, face-, spatial-, and PMI-level diff between two STEP models.
pub fn diff_step_bytes_ranked(bytes_a: &[u8], bytes_b: &[u8]) -> Result<RankedDiffReport> {
    let (loaded_a, loaded_b) = load_quiddity_pair(bytes_a, bytes_b)?;

    let rec_a = correspondence::recognise(&loaded_a.part);
    let rec_b = correspondence::recognise(&loaded_b.part);
    let doc_a = recognition::document(&rec_a, loaded_a.part.faces.len());
    let doc_b = recognition::document(&rec_b, loaded_b.part.faces.len());
    let mut corr: Correspondence =
        correspondence::correspond(&rec_a.fingerprints, &rec_b.fingerprints)
            .map_err(|e| crate::Error::model(format!("correspondence failed: {e}")))?;

    let recs_a: BTreeMap<&str, &Record> = doc_a
        .records
        .iter()
        .filter(|r| !r.is_refusal())
        .map(|r| (r.id.as_str(), r))
        .collect();
    let recs_b: BTreeMap<&str, &Record> = doc_b
        .records
        .iter()
        .filter(|r| !r.is_refusal())
        .map(|r| (r.id.as_str(), r))
        .collect();

    let face_to_feat_a = super::build_face_to_features(&doc_a);
    let face_to_feat_b = super::build_face_to_features(&doc_b);

    // Sample both solids in their native frames once; transform A's point cloud per candidate
    // alignment so we never accept a spurious symmetry rotation that worsens geometric fit
    // over the file frame (identity).
    let diag = part_diag(&loaded_a.part).max(part_diag(&loaded_b.part));
    let deflection = (diag / 120.0).clamp(0.05, 1.0);
    let mut dev_ctx = DeviationContext::new(&loaded_a.part, &loaded_b.part, deflection);

    let orig_symmetric = corr.alignment.symmetric;
    let mut used_file_frame_override = false;
    let mut use_identity =
        !corr.alignment.found || is_aligned_identity(&corr.alignment, &loaded_a.part);
    let mut surf_dev = dev_ctx.evaluate(if use_identity {
        None
    } else {
        Some(&corr.alignment)
    });

    // When default correspondence selects a non-identity rigid transform, evaluate the file frame
    // (identity) too so a spurious symmetry rotation never degrades geometric fit over identity.
    let mut cached_identity_dev = if !use_identity {
        Some(dev_ctx.evaluate(None))
    } else {
        None
    };
    let identity_initially_wins = cached_identity_dev.as_ref().is_some_and(|id_dev| {
        identity_beats_alignment(id_dev, &surf_dev, corr.alignment.symmetric)
    });

    // Probe wider anchor candidates (>4 repeated features such as bolt-circle bosses/holes)
    // whenever identity beat/tied a non-identity default alignment OR a symmetric alignment
    // still leaves noticeable geometric deviation. Accept the wider alignment whenever it
    // improves geometric fit (or yields an aligned identity that ties a non-identity alignment).
    if identity_initially_wins || (corr.alignment.symmetric && surf_dev.global_max_dev > 1e-3) {
        let mut wider_th = correspondence::Thresholds::default();
        wider_th.anchor_candidates = wider_th.anchor_candidates.max(16);
        wider_th.file_placement = if identity_initially_wins { 0.5 } else { 1.0 };
        if let Ok(wider_corr) =
            correspondence::correspond_with(&rec_a.fingerprints, &rec_b.fingerprints, &wider_th)
            && wider_corr.alignment.found
        {
            let wider_is_id = is_aligned_identity(&wider_corr.alignment, &loaded_a.part);
            let wider_dev = if wider_is_id {
                cached_identity_dev
                    .take()
                    .unwrap_or_else(|| dev_ctx.evaluate(None))
            } else {
                dev_ctx.evaluate(Some(&wider_corr.alignment))
            };
            if deviation_is_better(&wider_dev, &surf_dev, wider_is_id && !use_identity) {
                corr = wider_corr;
                surf_dev = wider_dev;
                use_identity = wider_is_id;
            } else if wider_is_id {
                cached_identity_dev = Some(wider_dev);
            }
        }
    }

    // If the chosen alignment is still non-identity and the file frame beats it, fall back to
    // file-frame correspondence with full placement weight (only switching when correspond_with
    // succeeds so `corr` and `surf_dev` always stay synchronized).
    if !use_identity {
        let id_dev = cached_identity_dev
            .take()
            .unwrap_or_else(|| dev_ctx.evaluate(None));
        if identity_beats_alignment(&id_dev, &surf_dev, corr.alignment.symmetric) {
            let mut frame_th = correspondence::Thresholds::default();
            frame_th.min_inliers = usize::MAX;
            frame_th.unaligned_placement = 1.0;
            if let Ok(frame_corr) =
                correspondence::correspond_with(&rec_a.fingerprints, &rec_b.fingerprints, &frame_th)
            {
                corr = frame_corr;
                surf_dev = id_dev;
                use_identity = true;
                used_file_frame_override = true;
            }
        }
    }

    let effective_align: Option<&Alignment> = if use_identity {
        None
    } else {
        Some(&corr.alignment)
    };
    let SurfaceDeviation {
        dev_a,
        dev_b,
        global_max_dev,
        global_max_pt,
        ..
    } = surf_dev;

    let carried_old_faces: BTreeSet<usize> = corr
        .faces
        .iter()
        .filter(|f| f.class == Class::Carried && f.moved != Some(true))
        .map(|f| f.old)
        .collect();
    let carried_new_faces: BTreeSet<usize> = corr
        .faces
        .iter()
        .filter(|f| f.class == Class::Carried && f.moved != Some(true))
        .filter_map(|f| f.new)
        .collect();

    let max_dev_over =
        |faces: &[usize], devs: &[(f64, Option<[f64; 3]>)]| -> (f64, Option<[f64; 3]>) {
            let mut best_d = 0.0_f64;
            let mut best_p = None;
            for &f in faces {
                if let Some(&(d, pt)) = devs.get(f)
                    && d > best_d
                {
                    best_d = d;
                    best_p = pt;
                }
            }
            (best_d, best_p)
        };

    let sum_area = |part: &Part, faces: &[usize]| -> f64 {
        faces
            .iter()
            .filter(|&&f| f < part.faces.len())
            .map(|&f| face_area(part, f))
            .sum()
    };

    // Track replacements so we present replaced pairs once rather than orphan + new separately.
    let replaced_old: BTreeMap<&str, &str> = corr
        .replacements
        .iter()
        .map(|r| (r.old.as_str(), r.new.as_str()))
        .collect();
    let replaced_new: BTreeSet<&str> = corr.replacements.iter().map(|r| r.new.as_str()).collect();

    let mut diffs: Vec<(f64, RankedDifference)> = Vec::new();
    let mut claimed_old_faces: BTreeSet<usize> = BTreeSet::new();
    let mut claimed_new_faces: BTreeSet<usize> = BTreeSet::new();
    let mut changed_new_features: BTreeMap<String, String> = BTreeMap::new();
    let mut changed_new_faces: BTreeMap<usize, String> = BTreeMap::new();

    for entry in &corr.features {
        if let Some(&new_id) = replaced_old.get(entry.old.as_str()) {
            let old_rec = recs_a.get(entry.old.as_str());
            let new_rec = recs_b.get(new_id);
            let old_faces = old_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
            let new_faces = new_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
            claimed_old_faces.extend(old_faces);
            claimed_new_faces.extend(new_faces);
            let (da, pa) = max_dev_over(old_faces, &dev_a);
            let (db, pb) = max_dev_over(new_faces, &dev_b);
            let (max_dev, pt) = if db >= da { (db, pb) } else { (da, pa) };
            let area = sum_area(&loaded_a.part, old_faces).max(sum_area(&loaded_b.part, new_faces));
            let old_desc = old_rec
                .map(|r| describe_record(r))
                .unwrap_or_else(|| entry.old.clone());
            let new_desc = new_rec
                .map(|r| describe_record(r))
                .unwrap_or_else(|| new_id.to_string());
            let summary = format!("replaced {old_desc} with {new_desc}");
            changed_new_features.insert(new_id.to_string(), summary.clone());
            let cat = new_rec
                .or(old_rec)
                .map(|r| family_category(&r.family))
                .unwrap_or("other");
            let loc = pt.or_else(|| faces_bbox_center(&loaded_b.part, new_faces));
            let score = impact_score(max_dev, area, 1.15);
            diffs.push((
                score,
                RankedDifference {
                    rank: 0,
                    kind: "feature_replaced".into(),
                    category: cat.into(),
                    summary,
                    feature_old: Some(entry.old.clone()),
                    feature_new: Some(new_id.to_string()),
                    max_deviation_mm: max_dev,
                    area_mm2: area,
                    location_mm: loc,
                    changes: json!({ "replaced_with": new_id }),
                },
            ));
            continue;
        }

        match entry.class {
            Class::Carried => {
                if entry.moved == Some(true)
                    && let Some(new_id) = &entry.new
                    && let Some(new_rec) = recs_b.get(new_id.as_str())
                {
                    let old_faces = recs_a
                        .get(entry.old.as_str())
                        .map(|r| r.faces.as_slice())
                        .unwrap_or(&[]);
                    let new_faces = new_rec.faces.as_slice();
                    claimed_old_faces.extend(old_faces);
                    claimed_new_faces.extend(new_faces);
                    let (da, pa) = max_dev_over(old_faces, &dev_a);
                    let (db, pb) = max_dev_over(new_faces, &dev_b);
                    let (max_dev, pt) = if db >= da { (db, pb) } else { (da, pa) };
                    let area = sum_area(&loaded_b.part, new_faces);
                    let detail = describe_feature_changes(entry);
                    let summary = if detail.is_empty() {
                        format!("{} moved", describe_record(new_rec))
                    } else {
                        format!("{}: {detail}", describe_record(new_rec))
                    };
                    changed_new_features.insert(new_id.clone(), summary.clone());
                    let loc = pt.or_else(|| faces_bbox_center(&loaded_b.part, new_faces));
                    let score = impact_score(max_dev, area, 1.0);
                    diffs.push((
                        score,
                        RankedDifference {
                            rank: 0,
                            kind: "feature_adapted".into(),
                            category: family_category(&new_rec.family).into(),
                            summary,
                            feature_old: Some(entry.old.clone()),
                            feature_new: Some(new_id.clone()),
                            max_deviation_mm: max_dev,
                            area_mm2: area,
                            location_mm: loc,
                            changes: entry_changes_value(entry),
                        },
                    ));
                }
            }
            Class::Adapted => {
                let old_rec = recs_a.get(entry.old.as_str());
                let new_rec = entry.new.as_deref().and_then(|id| recs_b.get(id));
                let old_faces = old_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
                let new_faces = new_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
                claimed_old_faces.extend(old_faces);
                claimed_new_faces.extend(new_faces);
                let (da, pa) = max_dev_over(old_faces, &dev_a);
                let (db, pb) = max_dev_over(new_faces, &dev_b);
                let (max_dev, pt) = if db >= da { (db, pb) } else { (da, pa) };
                let area =
                    sum_area(&loaded_a.part, old_faces).max(sum_area(&loaded_b.part, new_faces));
                let base = new_rec
                    .or(old_rec)
                    .map(|r| describe_record(r))
                    .unwrap_or_else(|| entry.old.clone());
                let detail = describe_feature_changes(entry);
                let summary = if detail.is_empty() {
                    format!("{base} changed")
                } else {
                    format!("{base}: {detail}")
                };
                if let Some(nid) = &entry.new {
                    changed_new_features.insert(nid.clone(), summary.clone());
                }
                let cat = new_rec
                    .or(old_rec)
                    .map(|r| family_category(&r.family))
                    .unwrap_or("other");
                let loc = pt.or_else(|| faces_bbox_center(&loaded_b.part, new_faces));
                let score = impact_score(max_dev, area, 1.0);
                diffs.push((
                    score,
                    RankedDifference {
                        rank: 0,
                        kind: "feature_adapted".into(),
                        category: cat.into(),
                        summary,
                        feature_old: Some(entry.old.clone()),
                        feature_new: entry.new.clone(),
                        max_deviation_mm: max_dev,
                        area_mm2: area,
                        location_mm: loc,
                        changes: entry_changes_value(entry),
                    },
                ));
            }
            Class::Orphaned => {
                let old_rec = recs_a.get(entry.old.as_str());
                let old_faces = old_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
                claimed_old_faces.extend(old_faces);
                let (max_dev, pt) = max_dev_over(old_faces, &dev_a);
                let area = sum_area(&loaded_a.part, old_faces);
                let desc = old_rec
                    .map(|r| describe_record(r))
                    .unwrap_or_else(|| entry.old.clone());
                let cat = old_rec
                    .map(|r| family_category(&r.family))
                    .unwrap_or("other");
                let loc = pt.or_else(|| {
                    faces_bbox_center(&loaded_a.part, old_faces)
                        .map(|p| effective_align.map_or(p, |a| apply_alignment(a, p)))
                });
                let score = impact_score(max_dev, area, 1.1);
                diffs.push((
                    score,
                    RankedDifference {
                        rank: 0,
                        kind: "feature_removed".into(),
                        category: cat.into(),
                        summary: format!("removed {desc}"),
                        feature_old: Some(entry.old.clone()),
                        feature_new: None,
                        max_deviation_mm: max_dev,
                        area_mm2: area,
                        location_mm: loc,
                        changes: Value::Null,
                    },
                ));
            }
            Class::Ambiguous => {
                let old_rec = recs_a.get(entry.old.as_str());
                let old_faces = old_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
                claimed_old_faces.extend(old_faces);
                let (max_dev, pt) = max_dev_over(old_faces, &dev_a);
                let old_area = sum_area(&loaded_a.part, old_faces);
                let old_faces_carried = !old_faces.is_empty()
                    && old_faces.iter().all(|f| carried_old_faces.contains(f));
                let cands_carried_zero_dev = !entry.candidates.is_empty()
                    && entry.candidates.iter().all(|cid| {
                        recs_b.get(cid.as_str()).is_some_and(|r| {
                            r.faces.len() == old_faces.len()
                                && !r.faces.is_empty()
                                && r.faces.iter().all(|f| carried_new_faces.contains(f))
                                && max_dev_over(&r.faces, &dev_b).0 <= 1e-4
                                && (sum_area(&loaded_b.part, &r.faces) - old_area).abs()
                                    <= 1e-3 * old_area.max(1.0)
                        })
                    });
                if old_faces_carried && max_dev <= 1e-4 && cands_carried_zero_dev {
                    // All faces of this feature and every candidate matched cleanly as carried
                    // with equal face count, equal area, and zero geometric deviation (symmetric
                    // recognizer axis tie, not a geometric difference).
                    continue;
                }
                let area = old_area;
                let desc = old_rec
                    .map(|r| describe_record(r))
                    .unwrap_or_else(|| entry.old.clone());
                let cat = old_rec
                    .map(|r| family_category(&r.family))
                    .unwrap_or("other");
                let summary = format!(
                    "ambiguous match for {desc} (candidates: {})",
                    entry.candidates.join(", ")
                );
                for cand in &entry.candidates {
                    changed_new_features.insert(cand.clone(), summary.clone());
                }
                let score = impact_score(max_dev, area, 0.9);
                diffs.push((
                    score,
                    RankedDifference {
                        rank: 0,
                        kind: "feature_ambiguous".into(),
                        category: cat.into(),
                        summary,
                        feature_old: Some(entry.old.clone()),
                        feature_new: None,
                        max_deviation_mm: max_dev,
                        area_mm2: area,
                        location_mm: pt,
                        changes: json!({ "candidates": entry.candidates }),
                    },
                ));
            }
            Class::New | _ => {}
        }
    }

    for new_id in &corr.new_features {
        if replaced_new.contains(new_id.as_str()) {
            continue;
        }
        let new_rec = recs_b.get(new_id.as_str());
        let new_faces = new_rec.map(|r| r.faces.as_slice()).unwrap_or(&[]);
        claimed_new_faces.extend(new_faces);
        let (max_dev, pt) = max_dev_over(new_faces, &dev_b);
        let area = sum_area(&loaded_b.part, new_faces);
        let desc = new_rec
            .map(|r| describe_record(r))
            .unwrap_or_else(|| new_id.clone());
        let cat = new_rec
            .map(|r| family_category(&r.family))
            .unwrap_or("other");
        let loc = pt.or_else(|| faces_bbox_center(&loaded_b.part, new_faces));
        let summary = format!("added {desc}");
        changed_new_features.insert(new_id.clone(), summary.clone());
        let score = impact_score(max_dev, area, 1.1);
        diffs.push((
            score,
            RankedDifference {
                rank: 0,
                kind: "feature_added".into(),
                category: cat.into(),
                summary,
                feature_old: None,
                feature_new: Some(new_id.clone()),
                max_deviation_mm: max_dev,
                area_mm2: area,
                location_mm: loc,
                changes: Value::Null,
            },
        ));
    }

    // Add unrepresented face changes (`other_faces`), skipping faces already covered by
    // changed features or pure trimmed context faces (same surface, only boundary trimmed).
    let mut context_skipped = 0usize;
    for f_entry in &corr.faces {
        if claimed_old_faces.contains(&f_entry.old)
            || f_entry
                .new
                .is_some_and(|nf| claimed_new_faces.contains(&nf))
        {
            continue;
        }
        match f_entry.class {
            Class::Carried => {
                if f_entry.moved == Some(true)
                    && let Some(nf) = f_entry.new.filter(|&i| i < loaded_b.part.faces.len())
                {
                    let (da, pa) = dev_a.get(f_entry.old).copied().unwrap_or((0.0, None));
                    let (db, pb) = dev_b.get(nf).copied().unwrap_or((0.0, None));
                    let (max_dev, pt) = if db >= da { (db, pb) } else { (da, pa) };
                    let area = face_area(&loaded_b.part, nf);
                    let label = face_surface_label(&loaded_b.part, nf);
                    let summary = format!("{label} (face #{nf}) moved");
                    changed_new_faces.insert(nf, summary.clone());
                    let loc = pt.or_else(|| face_center(&loaded_b.part, nf));
                    let score = impact_score(max_dev, area, 0.9);
                    diffs.push((
                        score,
                        RankedDifference {
                            rank: 0,
                            kind: "face_changed".into(),
                            category: "face".into(),
                            summary,
                            feature_old: Some(format!("face/{}", f_entry.old)),
                            feature_new: Some(format!("face/{nf}")),
                            max_deviation_mm: max_dev,
                            area_mm2: area,
                            location_mm: loc,
                            changes: Value::Null,
                        },
                    ));
                }
            }
            Class::Adapted => {
                if f_entry.trimmed && f_entry.moved != Some(true) {
                    context_skipped += 1;
                    continue;
                }
                let Some(nf) = f_entry.new.filter(|&i| i < loaded_b.part.faces.len()) else {
                    continue;
                };
                let (da, pa) = dev_a.get(f_entry.old).copied().unwrap_or((0.0, None));
                let (db, pb) = dev_b.get(nf).copied().unwrap_or((0.0, None));
                let (max_dev, pt) = if db >= da { (db, pb) } else { (da, pa) };
                let area =
                    face_area(&loaded_a.part, f_entry.old).max(face_area(&loaded_b.part, nf));
                let mut detail = Vec::new();
                let mut ch = Map::new();
                if let Some(off) = f_entry.offset {
                    detail.push(format!("moved {off:+.2} mm along normal"));
                    ch.insert("offset_mm".into(), json!(off));
                }
                if let Some(tilt) = f_entry.tilt {
                    detail.push(format!("tilted {tilt:.2}°"));
                    ch.insert("tilt_deg".into(), json!(tilt));
                }
                if let Some(am) = f_entry.axis_move {
                    detail.push(format!(
                        "axis shifted [{:+.2}, {:+.2}, {:+.2}] mm",
                        am[0], am[1], am[2]
                    ));
                    ch.insert("axis_move_mm".into(), json!(am));
                }
                let label = face_surface_label(&loaded_b.part, nf);
                let summary = if detail.is_empty() {
                    format!("{label} (face #{nf}) changed")
                } else {
                    format!("{label} (face #{nf}) {}", detail.join(", "))
                };
                changed_new_faces.insert(nf, summary.clone());
                let loc = pt.or_else(|| face_center(&loaded_b.part, nf));
                let score = impact_score(max_dev, area, 0.95);
                diffs.push((
                    score,
                    RankedDifference {
                        rank: 0,
                        kind: "face_changed".into(),
                        category: "face".into(),
                        summary,
                        feature_old: Some(format!("face/{}", f_entry.old)),
                        feature_new: Some(format!("face/{nf}")),
                        max_deviation_mm: max_dev,
                        area_mm2: area,
                        location_mm: loc,
                        changes: Value::Object(ch),
                    },
                ));
            }
            Class::Ambiguous => {
                let (max_dev, pt) = dev_a.get(f_entry.old).copied().unwrap_or((0.0, None));
                let area = face_area(&loaded_a.part, f_entry.old);
                let label = face_surface_label(&loaded_a.part, f_entry.old);
                let cands = f_entry
                    .candidates
                    .iter()
                    .map(|c| format!("#{c}"))
                    .collect::<Vec<_>>()
                    .join(", ");
                let summary = format!(
                    "ambiguous {label} (face #{}, candidates: {cands})",
                    f_entry.old
                );
                for &c in &f_entry.candidates {
                    changed_new_faces.insert(c, summary.clone());
                }
                let loc = pt.or_else(|| {
                    face_center(&loaded_a.part, f_entry.old)
                        .map(|p| effective_align.map_or(p, |a| apply_alignment(a, p)))
                });
                let score = impact_score(max_dev, area, 0.8);
                diffs.push((
                    score,
                    RankedDifference {
                        rank: 0,
                        kind: "face_ambiguous".into(),
                        category: "face".into(),
                        summary,
                        feature_old: Some(format!("face/{}", f_entry.old)),
                        feature_new: None,
                        max_deviation_mm: max_dev,
                        area_mm2: area,
                        location_mm: loc,
                        changes: json!({ "candidates": f_entry.candidates }),
                    },
                ));
            }
            Class::Orphaned => {
                let (max_dev, pt) = dev_a.get(f_entry.old).copied().unwrap_or((0.0, None));
                let area = face_area(&loaded_a.part, f_entry.old);
                let label = face_surface_label(&loaded_a.part, f_entry.old);
                let loc = pt.or_else(|| {
                    face_center(&loaded_a.part, f_entry.old)
                        .map(|p| effective_align.map_or(p, |a| apply_alignment(a, p)))
                });
                let score = impact_score(max_dev, area, 0.85);
                diffs.push((
                    score,
                    RankedDifference {
                        rank: 0,
                        kind: "face_removed".into(),
                        category: "face".into(),
                        summary: format!(
                            "removed {label} (face #{}, area {area:.2} mm²)",
                            f_entry.old
                        ),
                        feature_old: Some(format!("face/{}", f_entry.old)),
                        feature_new: None,
                        max_deviation_mm: max_dev,
                        area_mm2: area,
                        location_mm: loc,
                        changes: Value::Null,
                    },
                ));
            }
            Class::New | _ => {}
        }
    }

    for &nf in &corr.new_faces {
        if claimed_new_faces.contains(&nf) || nf >= loaded_b.part.faces.len() {
            continue;
        }
        let (max_dev, pt) = dev_b.get(nf).copied().unwrap_or((0.0, None));
        let area = face_area(&loaded_b.part, nf);
        let label = face_surface_label(&loaded_b.part, nf);
        let summary = format!("added {label} (face #{nf}, area {area:.2} mm²)");
        changed_new_faces.insert(nf, summary.clone());
        let loc = pt.or_else(|| face_center(&loaded_b.part, nf));
        let score = impact_score(max_dev, area, 0.85);
        diffs.push((
            score,
            RankedDifference {
                rank: 0,
                kind: "face_added".into(),
                category: "face".into(),
                summary,
                feature_old: None,
                feature_new: Some(format!("face/{nf}")),
                max_deviation_mm: max_dev,
                area_mm2: area,
                location_mm: loc,
                changes: Value::Null,
            },
        ));
    }

    // Sort strictly largest impact first (deterministic tie-break by area, then summary).
    diffs.sort_by(|a, b| {
        b.0.total_cmp(&a.0)
            .then_with(|| b.1.area_mm2.total_cmp(&a.1.area_mm2))
            .then_with(|| a.1.summary.cmp(&b.1.summary))
    });
    let differences: Vec<RankedDifference> = diffs
        .into_iter()
        .enumerate()
        .map(|(i, (_, mut d))| {
            d.rank = i + 1;
            d
        })
        .collect();

    // Extract and diff AP242 semantic PMI reusing the already-parsed part definitions.
    let pmi_a = pmi::extract_pmi_with_defs(
        bytes_a,
        loaded_a.part_defs.as_deref(),
        loaded_a.pmi_part_index,
        &face_to_feat_a,
    );
    let pmi_b = pmi::extract_pmi_with_defs(
        bytes_b,
        loaded_b.part_defs.as_deref(),
        loaded_b.pmi_part_index,
        &face_to_feat_b,
    );
    let pmi_diff: PmiDiffReport = pmi::diff_pmi(
        &pmi_a,
        &pmi_b,
        &corr.face_map(),
        &changed_new_features,
        &changed_new_faces,
    );

    let symmetric_tie = if corr.alignment.found {
        corr.alignment.symmetric
    } else {
        used_file_frame_override && orig_symmetric
    };
    let all_faces_carried = corr.new_faces.is_empty()
        && corr
            .faces
            .iter()
            .all(|f| f.class == Class::Carried && f.moved != Some(true));
    let geometrically_unchanged = differences.is_empty()
        && corr.new_features.is_empty()
        && all_faces_carried
        && global_max_dev <= 1e-4;
    let verdict = if !geometrically_unchanged {
        "changed"
    } else {
        match corr.verdict {
            correspondence::Verdict::Unchanged => "unchanged",
            correspondence::Verdict::Symmetric => "symmetric",
            correspondence::Verdict::Changed => {
                if !use_identity && symmetric_tie {
                    "symmetric"
                } else {
                    "unchanged"
                }
            }
            _ => "changed",
        }
    }
    .to_string();

    let alignment_note = if !corr.alignment.found {
        if used_file_frame_override && orig_symmetric {
            Some("compared in file frames (symmetric tie fallback)".into())
        } else {
            Some("compared in file frames (no unique rigid alignment found)".into())
        }
    } else if corr.alignment.symmetric {
        if use_identity {
            Some("matched in file frame (symmetric part)".into())
        } else {
            Some("aligned via rigid transform (symmetric tie)".into())
        }
    } else {
        None
    };

    Ok(RankedDiffReport {
        verdict,
        aligned: corr.alignment.found,
        symmetric_tie,
        alignment_note,
        max_surface_deviation_mm: global_max_dev,
        max_deviation_point_mm: global_max_pt,
        other_faces_context_skipped: context_skipped,
        differences,
        pmi_diff,
    })
}

/// Impact score combining surface deviation (mm) and affected area (mm²) so the largest
/// geometric changes consistently float to the top.
fn impact_score(max_dev_mm: f64, area_mm2: f64, weight: f64) -> f64 {
    let dev = if max_dev_mm.is_finite() {
        max_dev_mm.max(0.0)
    } else {
        0.0
    };
    let area = if area_mm2.is_finite() {
        area_mm2.max(0.0)
    } else {
        0.0
    };
    weight * (dev * area + 10.0 * dev + 0.05 * area)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    fn ngon_poly_6dp(n: usize, across: f64, cx: f64, cy: f64, start_deg: f64) -> String {
        let r_in = across / 2.0;
        let r_out = r_in / (std::f64::consts::PI / n as f64).cos();
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let a = (start_deg + (i as f64 + 0.5) * 360.0 / n as f64).to_radians();
            let x = ((cx + r_out * a.cos()) * 1e6).round() / 1e6;
            let y = ((cy + r_out * a.sin()) * 1e6).round() / 1e6;
            pts.push(format!("[{x}, {y}]"));
        }
        format!("polygon([{}])", pts.join(", "))
    }

    fn build_24gon_8boss_explicit(boss_count: usize) -> String {
        let outer = ngon_poly_6dp(24, 200.0, 0.0, 0.0, 90.0);
        let inner = ngon_poly_6dp(24, 140.0, 0.0, 0.0, 90.0);
        let mut bosses = String::new();
        for i in 0..boss_count {
            let a = (22.5 + i as f64 * 45.0).to_radians();
            let cx = 80.0 * a.cos();
            let cy = 80.0 * a.sin();
            let hex = ngon_poly_6dp(6, 12.0, cx, cy, 90.0);
            bosses.push_str(&format!(
                "  sketch b{i} on xz(10) {{ outline = {hex} }}\n  boss_{i} = extrude(b{i}, 5)\n"
            ));
        }
        format!(
            "partdown 2\npart \"SymExplicit\" {{\n  sketch base_plan on xz(0) {{ outline = {outer} }}\n  base = extrude(base_plan, 10)\n{bosses}  sketch pocket_plan on xz(10) {{ outline = {inner} }}\n  pocket = cut(pocket_plan, depth: 6)\n}}"
        )
    }

    const SRC_24GON_8BOSS_A: &str = r#"partdown 2
part "SymParametric" {
  sketch base_plan on xz(0) { s = ngon(24, across: 200) - ngon(24, across: 140) }
  base = extrude(base_plan, 10)
  sketch plate_plan on xz(0) { p = ngon(24, across: 150) }
  plate = extrude(plate_plan, 4)
  sketch boss_plan on xz(10) { b = repeat(ngon(6, across: 12), at: ring(center: [0, 0], d: 160, count: 8, start: 22.5 deg)) }
  bosses = extrude(boss_plan, 5)
}"#;

    #[test]
    fn symmetric_tie_prefers_file_frame_for_identical_24gon_with_8_bosses() {
        let src_b = build_24gon_8boss_explicit(8);
        let a =
            crate::compile(&crate::parse(SRC_24GON_8BOSS_A).unwrap(), &BTreeMap::new()).unwrap();
        let b = crate::compile(&crate::parse(&src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        let report = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert!(
            report.max_surface_deviation_mm < 1e-4,
            "expected <1e-4 mm deviation in file frame, got {} (diffs: {:?})",
            report.max_surface_deviation_mm,
            report.differences
        );
        assert_eq!(report.verdict, "unchanged");
        assert!(
            report.differences.is_empty(),
            "expected no false moved bosses or feature diffs, got: {:?}",
            report.differences
        );
        assert_eq!(
            report.alignment_note.as_deref(),
            Some("matched in file frame (symmetric part)")
        );
    }

    #[test]
    fn symmetric_tie_prefers_file_frame_when_one_boss_removed() {
        let src_b = build_24gon_8boss_explicit(7);
        let a =
            crate::compile(&crate::parse(SRC_24GON_8BOSS_A).unwrap(), &BTreeMap::new()).unwrap();
        let b = crate::compile(&crate::parse(&src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        let report = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert_eq!(report.verdict, "changed");
        assert!(
            (report.max_surface_deviation_mm - 5.0).abs() < 0.1,
            "expected ~5 mm deviation for the single removed boss, got {}",
            report.max_surface_deviation_mm
        );
        let removed_bosses: Vec<_> = report
            .differences
            .iter()
            .filter(|d| d.category == "boss" && d.kind == "feature_removed")
            .collect();
        let moved_bosses: Vec<_> = report
            .differences
            .iter()
            .filter(|d| d.category == "boss" && d.kind == "feature_adapted")
            .collect();
        assert_eq!(
            removed_bosses.len(),
            1,
            "expected exactly 1 removed boss, got {:?}",
            report.differences
        );
        assert!(
            moved_bosses.is_empty(),
            "expected zero falsely rotated/moved bosses, got {:?}",
            moved_bosses
        );
        assert!(report.aligned);
        assert!(report.symmetric_tie);
        assert_eq!(
            report.alignment_note.as_deref(),
            Some("matched in file frame (symmetric part)")
        );
    }

    #[test]
    fn non_identity_symmetric_alignment_does_not_claim_file_frame() {
        let src_a = r#"partdown 2
part "RotSymA" {
  sketch s on xy { r = rect(40, 20) }
  bar = extrude(s, 10)
  h = hole(bar.top, at: [0, 0], d: 8)
}"#;
        let src_b = r#"partdown 2
part "RotSymB" {
  sketch s on xy { r = rect(20, 40) }
  bar = extrude(s, 10)
  h = hole(bar.top, at: [0, 0], d: 8)
}"#;
        let a = crate::compile(&crate::parse(src_a).unwrap(), &BTreeMap::new()).unwrap();
        let b = crate::compile(&crate::parse(src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        let report = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert!(
            report.max_surface_deviation_mm < 1e-3,
            "expected aligned 90° rotated bar to match within 1e-3 mm, got {}",
            report.max_surface_deviation_mm
        );
        assert!(report.aligned);
        assert!(
            report.symmetric_tie,
            "expected symmetric tie for 90° rotated rectangular bar with central bore"
        );
        assert_eq!(
            report.alignment_note.as_deref(),
            Some("aligned via rigid transform (symmetric tie)"),
            "non-identity symmetric alignment must not claim file frame"
        );
    }

    #[test]
    fn rotated_asymmetric_part_with_protruding_pin_keeps_rigid_alignment() {
        // Asymmetric L-plate rotated 90° around Z in B, plus a tall Ø4×30 mm protruding pin.
        // Under exact 90° rigid alignment, bulk mean_dev is tiny (pin only) even though max_dev
        // at the pin tip (30 mm) exceeds the unrotated plate's max_dev (~20 mm).
        let src_a = r#"partdown 2
part "AsymPlateA" {
  sketch s on xy { p = rect(100, 60) - move(rect(40, 30), by: [30, 15]) }
  plate = extrude(s, 10)
  h1 = hole(plate.top, at: [-30, -15], d: 8)
  h2 = hole(plate.top, at: [-10, 15], d: 6)
}"#;
        let src_b = r#"partdown 2
part "AsymPlateB" {
  sketch s on xy { p = turn(rect(100, 60) - move(rect(40, 30), by: [30, 15]), 90 deg) }
  plate = extrude(s, 10)
  h1 = hole(plate.top, at: [15, -30], d: 8)
  h2 = hole(plate.top, at: [-15, -10], d: 6)
  sketch pin_s on yz(30) { c = move(circle(d: 4), by: [0, 5]) }
  pin = extrude(pin_s, 30)
}"#;
        let a = crate::compile(&crate::parse(src_a).unwrap(), &BTreeMap::new()).unwrap();
        let b = crate::compile(&crate::parse(src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        let report = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert_eq!(report.verdict, "changed");
        assert!(report.aligned);
        assert!(!report.symmetric_tie);
        assert!(
            report.alignment_note.is_none(),
            "unique rigid alignment must not be overridden to file frame: {:?}",
            report.alignment_note
        );
        // The protruding 30 mm pin is the primary difference (not 20 mm misaligned plate faces).
        assert!(
            (report.max_surface_deviation_mm - 30.0).abs() < 1.0,
            "expected ~30 mm deviation from protruding pin under 90° alignment, got {}",
            report.max_surface_deviation_mm
        );
    }

    #[test]
    fn rotated_24gon_with_8_bosses_finds_true_15deg_rotation() {
        let src_a = r#"partdown 2
part "Rot24A" {
  sketch base_plan on xz(0) { s = ngon(24, across: 200) - ngon(24, across: 140) }
  base = extrude(base_plan, 10)
  sketch plate_plan on xz(0) { p = ngon(24, across: 150) }
  plate = extrude(plate_plan, 4)
  sketch boss_plan on xz(10) {
    b = repeat(ngon(6, across: 12), at: ring(center: [0, 0], d: 160, count: 8, start: 22.5 deg))
  }
  bosses = extrude(boss_plan, 5)
}"#;
        // Identical 24-gon + 8 bosses rotated 15° around Y (explicitly shifted start angle
        // and rotated hexes so the rotated geometry is exact).
        let outer = ngon_poly_6dp(24, 200.0, 0.0, 0.0, 105.0);
        let inner = ngon_poly_6dp(24, 140.0, 0.0, 0.0, 105.0);
        let mut bosses = String::new();
        for i in 0..8 {
            let a = (37.5 + i as f64 * 45.0).to_radians();
            let cx = 80.0 * a.cos();
            let cy = 80.0 * a.sin();
            let hex = ngon_poly_6dp(6, 12.0, cx, cy, 105.0);
            bosses.push_str(&format!(
                "  sketch b{i} on xz(10) {{ outline = {hex} }}\n  boss_{i} = extrude(b{i}, 5)\n"
            ));
        }
        let src_b = format!(
            "partdown 2\npart \"Rot24B\" {{\n  sketch base_plan on xz(0) {{ outline = {outer} }}\n  base = extrude(base_plan, 10)\n{bosses}  sketch pocket_plan on xz(10) {{ outline = {inner} }}\n  pocket = cut(pocket_plan, depth: 6)\n}}"
        );

        let a = crate::compile(&crate::parse(src_a).unwrap(), &BTreeMap::new()).unwrap();
        let b = crate::compile(&crate::parse(&src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        let report = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert!(
            report.max_surface_deviation_mm < 1e-3,
            "expected wider-anchor alignment to recover exact 15° rotation (<1e-3 mm), got {} (note: {:?})",
            report.max_surface_deviation_mm,
            report.alignment_note
        );
        assert_eq!(report.verdict, "symmetric");
        assert_eq!(
            report.alignment_note.as_deref(),
            Some("aligned via rigid transform (symmetric tie)")
        );
    }

    #[test]
    fn shortened_through_hole_is_never_suppressed_as_unchanged() {
        // Two symmetric holes on a plate; in B one hole is shortened by a milled step so its
        // cylindrical wall is a geometric subset of the old cylinder (`dev_b == 0`) while its
        // face is `Class::Adapted`. Must report `changed` and retain the difference.
        let src_a = r#"partdown 2
part "ShortHoleA" {
  sketch s on xy { r = rect(60, 30) }
  plate = extrude(s, 10)
  h1 = hole(plate.top, at: [-15, 0], d: 8)
  h2 = hole(plate.top, at: [15, 0], d: 8)
}"#;
        let src_b = r#"partdown 2
part "ShortHoleB" {
  sketch s on xy { r = rect(60, 30) }
  plate = extrude(s, 10)
  sketch step_s on plate.top { r = move(rect(30, 30), by: [15, 0]) }
  step = cut(step_s, depth: 4)
  h1 = hole(plate.top, at: [-15, 0], d: 8)
  h2 = hole(step.floor, at: [15, 0], d: 8)
}"#;
        let a = crate::compile(&crate::parse(src_a).unwrap(), &BTreeMap::new()).unwrap();
        let b = crate::compile(&crate::parse(src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        let report = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert_eq!(report.verdict, "changed");
        assert!(report.max_surface_deviation_mm > 3.5);
        assert!(
            !report.differences.is_empty(),
            "expected step and shortened hole differences"
        );
    }

    #[test]
    fn deviation_is_better_prefers_mean_deviation_and_handles_ties() {
        let mk = |mean: f64, max: f64| SurfaceDeviation {
            dev_a: vec![],
            dev_b: vec![],
            global_max_dev: max,
            global_max_pt: None,
            mean_dev_mm: mean,
        };
        // Smaller mean_dev wins even when max_dev is larger (protruding added pin case).
        assert!(deviation_is_better(&mk(0.1, 30.0), &mk(5.0, 20.0), false));
        assert!(!deviation_is_better(&mk(5.0, 20.0), &mk(0.1, 30.0), false));
        // Non-symmetric identity override requires BOTH smaller mean_dev AND non-worse max_dev.
        assert!(!identity_beats_alignment(
            &mk(5.0, 20.0),
            &mk(0.1, 30.0),
            false
        ));
        assert!(identity_beats_alignment(
            &mk(0.0, 0.0),
            &mk(1.0, 5.0),
            false
        ));
        // Exact tie respects `prefer_on_tie`.
        assert!(deviation_is_better(&mk(0.0, 0.0), &mk(0.0, 0.0), true));
        assert!(!deviation_is_better(&mk(0.0, 0.0), &mk(0.0, 0.0), false));
    }
}
