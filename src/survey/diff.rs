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

fn part_diag(part: &Part) -> f64 {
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
    if !lo[0].is_finite() {
        return 10.0;
    }
    let dx = hi[0] - lo[0];
    let dy = hi[1] - lo[1];
    let dz = hi[2] - lo[2];
    (dx * dx + dy * dy + dz * dz).sqrt().max(1.0)
}

fn sample_part(
    part: &Part,
    align: Option<&Alignment>,
    deflection: f64,
) -> (Vec<Vec<V3>>, Vec<V3>, KdTree) {
    let mut per_face = Vec::with_capacity(part.faces.len());
    let mut all = Vec::new();
    for f in 0..part.faces.len() {
        let raw = part.face_cloud(f, deflection);
        let mut pts = Vec::with_capacity(raw.len());
        for p in raw {
            if p.iter().all(|v| v.is_finite()) {
                let q = align.map_or(p, |a| apply_alignment(a, p));
                pts.push(q);
                all.push(q);
            }
        }
        per_face.push(pts);
    }
    let tree = KdTree::new(&all);
    (per_face, all, tree)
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

fn describe_feature_changes(entry: &Entry<String>) -> String {
    let mut bits = Vec::new();
    for (k, ch) in &entry.changes {
        if k == "position"
            && let (Some(oa), Some(na)) = (ch.old.as_array(), ch.new.as_array())
            && oa.len() == 3
            && na.len() == 3
        {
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
                bits.push(format!("moved {} mm", axes.join(", ")));
                continue;
            }
        }
        bits.push(format!(
            "{k} {} -> {}",
            format_change_value(&ch.old),
            format_change_value(&ch.new)
        ));
    }
    if bits.is_empty() && entry.moved == Some(true) {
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
    let corr: Correspondence = correspondence::correspond(&rec_a.fingerprints, &rec_b.fingerprints)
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

    // Sample both solids in B's coordinate frame (transforming A by `corr.alignment` when aligned).
    let diag = part_diag(&loaded_a.part).max(part_diag(&loaded_b.part));
    let deflection = (diag / 120.0).clamp(0.05, 1.0);
    let (clouds_a, _all_a, tree_a) = sample_part(&loaded_a.part, Some(&corr.alignment), deflection);
    let (clouds_b, _all_b, tree_b) = sample_part(&loaded_b.part, None, deflection);

    let mut probes_a = TargetProbes::new(&loaded_a.part);
    let mut probes_b = TargetProbes::new(&loaded_b.part);

    let mut dev_a = vec![(0.0_f64, None); loaded_a.part.faces.len()];
    let mut dev_b = vec![(0.0_f64, None); loaded_b.part.faces.len()];
    let mut global_max_dev = 0.0_f64;
    let mut global_max_pt: Option<[f64; 3]> = None;

    for (f, pts) in clouds_a.iter().enumerate() {
        let (d, pt) = face_max_deviation(pts, &mut probes_b, &tree_b, None);
        dev_a[f] = (d, pt);
        if d > global_max_dev {
            global_max_dev = d;
            global_max_pt = pt;
        }
    }
    for (f, pts) in clouds_b.iter().enumerate() {
        let (d, pt) = face_max_deviation(pts, &mut probes_a, &tree_a, Some(&corr.alignment));
        dev_b[f] = (d, pt);
        if d > global_max_dev {
            global_max_dev = d;
            global_max_pt = pt;
        }
    }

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
                    let summary = format!("{} moved", describe_record(new_rec));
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
                            changes: serde_json::to_value(&entry.changes).unwrap_or(Value::Null),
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
                        changes: serde_json::to_value(&entry.changes).unwrap_or(Value::Null),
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
                        .map(|p| apply_alignment(&corr.alignment, p))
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
                let area = sum_area(&loaded_a.part, old_faces);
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
                        .map(|p| apply_alignment(&corr.alignment, p))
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
                        .map(|p| apply_alignment(&corr.alignment, p))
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

    let verdict = match corr.verdict {
        correspondence::Verdict::Unchanged => "unchanged",
        correspondence::Verdict::Symmetric => "symmetric",
        correspondence::Verdict::Changed => "changed",
        _ => "changed",
    }
    .to_string();

    let alignment_note = if !corr.alignment.found {
        Some("compared in file frames (no unique rigid alignment found)".into())
    } else if corr.alignment.symmetric {
        Some("matched in file frame (symmetric part)".into())
    } else {
        None
    };

    Ok(RankedDiffReport {
        verdict,
        aligned: corr.alignment.found,
        symmetric_tie: corr.alignment.symmetric,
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
