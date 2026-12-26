//! Post-build geometric quality audit and wall-thickness measurement.
//!
//! Surfaces non-fatal warnings about thin walls, suspect/tiny fillets, sliver
//! faces, vanished finishes, disconnected solids, and B-rep/mesh topology gaps
//! even when a build or STEP import succeeds.

use crate::Model;
use crate::ir::Operation;
use springrep::{
    check,
    geom::Surface,
    math::{Aabb, Vec3},
    measure, mesh,
    topo::{Brep, FaceId},
};
use std::collections::{BTreeMap, BTreeSet};

/// Thresholds controlling geometric and manufacturability warnings in [`audit_brep`].
#[derive(Debug, Clone, PartialEq)]
pub struct AuditOptions {
    /// Minimum acceptable wall thickness in mm (values `<= 0` disable thin-wall warnings).
    pub min_wall_mm: f64,
    /// Minimum acceptable fillet/blend radius in mm (values `<= 0` disable tiny-fillet warnings).
    pub min_fillet_mm: f64,
    /// Maximum expected disconnected solids before warning (`Some(1)` by default; `None` disables,
    /// e.g., for multi-component assemblies).
    pub max_solids: Option<usize>,
}

impl Default for AuditOptions {
    fn default() -> Self {
        Self {
            min_wall_mm: 0.8,
            min_fillet_mm: 0.15,
            max_solids: Some(1),
        }
    }
}

impl AuditOptions {
    /// Default thresholds tuned for multi-solid assemblies (`max_solids: None`).
    pub fn for_assembly() -> Self {
        Self {
            max_solids: None,
            ..Self::default()
        }
    }
}

/// Severity of an [`AuditWarning`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuditSeverity {
    Error,
    Warning,
}

impl AuditSeverity {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
        }
    }
}

/// A single geometric or DFM finding produced by [`audit_brep`].
#[derive(Debug, Clone, PartialEq)]
pub struct AuditWarning {
    pub code: String,
    pub severity: AuditSeverity,
    pub message: String,
    pub measured_mm: Option<f64>,
    pub threshold_mm: Option<f64>,
    pub location_mm: Option<[f64; 3]>,
    pub faces: Vec<usize>,
    pub feature: Option<String>,
}

/// Thinnest solid wall measured between two opposing boundary faces.
#[derive(Debug, Clone, PartialEq)]
pub struct WallMeasurement {
    pub min_thickness_mm: f64,
    pub points_mm: [[f64; 3]; 2],
    pub faces: [usize; 2],
    pub method: &'static str,
}

/// Structured audit report for a compiled Partdown design or loaded STEP file.
#[derive(Debug, Clone, PartialEq)]
pub struct AuditReport {
    /// True iff no warnings or errors were reported.
    pub passed: bool,
    /// True iff `springrep::check::check` and `self_crossings` found no errors and `solids > 0`.
    pub solid_valid: bool,
    pub solids: usize,
    pub faces: usize,
    pub min_wall: Option<WallMeasurement>,
    pub warnings: Vec<AuditWarning>,
}

#[derive(Clone, Copy)]
struct Tri {
    v0: Vec3,
    e1: Vec3,
    e2: Vec3,
    normal: Vec3,
    face_idx: usize,
}

struct FaceMeshGroup {
    bb_min: Vec3,
    bb_max: Vec3,
    tris: Vec<Tri>,
}

fn clean_zero(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v }
}

fn arr_clean(v: Vec3) -> [f64; 3] {
    [clean_zero(v.x), clean_zero(v.y), clean_zero(v.z)]
}

fn bbox_center(bb: &Aabb) -> [f64; 3] {
    arr_clean((bb.min + bb.max) * 0.5)
}

fn build_face_mesh_groups(brep: &Brep, face_index: &BTreeMap<FaceId, usize>) -> Vec<FaceMeshGroup> {
    let diag = measure::bbox(brep).diagonal();
    let tol = (diag * 1e-3).clamp(0.02, 0.25);
    let built = mesh::tessellate(brep, &mesh::MeshOptions::within(tol))
        .or_else(|_| mesh::tessellate(brep, &mesh::MeshOptions::within((tol * 4.0).max(0.25))));
    let Ok(m) = built else {
        return Vec::new();
    };
    let mut groups = Vec::with_capacity(m.faces.len());
    for (fid, range) in &m.faces {
        let Some(&fidx) = face_index.get(fid) else {
            continue;
        };
        let mut bb_min = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut bb_max = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut tris = Vec::with_capacity(range.len());
        for &[i0, i1, i2] in &m.triangles[range.clone()] {
            let v0 = m.positions[i0 as usize];
            let v1 = m.positions[i1 as usize];
            let v2 = m.positions[i2 as usize];
            let e1 = v1 - v0;
            let e2 = v2 - v0;
            let Some(normal) = e1.cross(e2).unit() else {
                continue;
            };
            for v in [v0, v1, v2] {
                bb_min = Vec3::new(bb_min.x.min(v.x), bb_min.y.min(v.y), bb_min.z.min(v.z));
                bb_max = Vec3::new(bb_max.x.max(v.x), bb_max.y.max(v.y), bb_max.z.max(v.z));
            }
            tris.push(Tri {
                v0,
                e1,
                e2,
                normal,
                face_idx: fidx,
            });
        }
        if !tris.is_empty() {
            groups.push(FaceMeshGroup {
                bb_min,
                bb_max,
                tris,
            });
        }
    }
    groups
}

fn ray_hits_aabb(origin: Vec3, dir: Vec3, bb_min: Vec3, bb_max: Vec3, max_t: f64) -> bool {
    let mut tmin = 0.0_f64;
    let mut tmax = max_t;
    for (o, d, lo, hi) in [
        (origin.x, dir.x, bb_min.x, bb_max.x),
        (origin.y, dir.y, bb_min.y, bb_max.y),
        (origin.z, dir.z, bb_min.z, bb_max.z),
    ] {
        if d.abs() < 1e-15 {
            if o < lo - 1e-7 || o > hi + 1e-7 {
                return false;
            }
        } else {
            let inv = 1.0 / d;
            let mut t0 = (lo - o) * inv;
            let mut t1 = (hi - o) * inv;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            tmin = tmin.max(t0);
            tmax = tmax.min(t1);
            if tmax < tmin - 1e-7 {
                return false;
            }
        }
    }
    tmax >= 0.0
}

fn ray_triangle(origin: Vec3, dir: Vec3, tri: &Tri) -> Option<f64> {
    let h = dir.cross(tri.e2);
    let a = tri.e1.dot(h);
    if a.abs() < 1e-12 {
        return None;
    }
    let f = 1.0 / a;
    let s = origin - tri.v0;
    let u = f * s.dot(h);
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = s.cross(tri.e1);
    let v = f * dir.dot(q);
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = f * tri.e2.dot(q);
    (t > 1e-9).then_some(t)
}

/// Deterministic ray-parity point-in-solid test against the tessellated solid.
fn mesh_contains(groups: &[FaceMeshGroup], p: Vec3) -> bool {
    // Two irrational directions; majority/agreement avoids edge grazing anomalies.
    const DIRS: [Vec3; 3] = [
        Vec3 {
            x: 0.819_152_044_288_991_8,
            y: 0.371_390_676_354_103_7,
            z: 0.436_817_816_290_096_9,
        },
        Vec3 {
            x: -0.417_319_487_231_915_2,
            y: 0.785_112_893_124_452_1,
            z: 0.457_648_553_129_187_6,
        },
        Vec3 {
            x: 0.312_487_192_384_112_9,
            y: -0.589_123_784_129_834_2,
            z: 0.745_174_332_184_912_3,
        },
    ];
    let mut inside_votes = 0usize;
    for dir in DIRS {
        let mut hits = Vec::new();
        for g in groups {
            if !ray_hits_aabb(p, dir, g.bb_min, g.bb_max, f64::INFINITY) {
                continue;
            }
            for tri in &g.tris {
                if let Some(t) = ray_triangle(p, dir, tri) {
                    hits.push(t);
                }
            }
        }
        hits.sort_by(|a, b| a.total_cmp(b));
        // Deduplicate hits that land right on a shared triangle edge.
        let mut unique = 0usize;
        let mut last = f64::NEG_INFINITY;
        for t in hits {
            if t - last > 1e-6 {
                unique += 1;
                last = t;
            }
        }
        if unique % 2 == 1 {
            inside_votes += 1;
        }
    }
    inside_votes >= 2
}

fn segment_inside_solid(groups: &[FaceMeshGroup], a: Vec3, b: Vec3) -> bool {
    if groups.is_empty() {
        return false;
    }
    for frac in [0.25, 0.5, 0.75] {
        let pt = a + (b - a) * frac;
        if !mesh_contains(groups, pt) {
            return false;
        }
    }
    true
}

fn face_is_concave_cylinder(brep: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> bool {
    if let Some(&(p, n_out)) = measure::face_samples(brep, fid, 1).first() {
        let q = p - origin;
        let radial = q - axis * q.dot(axis);
        if radial.norm() > 1e-12 {
            return n_out.dot(radial) < 0.0;
        }
    }
    brep.face(fid).reversed
}

fn cylinder_axial_span(brep: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> (f64, f64) {
    let (lo, hi) = measure::face_extent(brep, fid, axis);
    let base = origin.dot(axis);
    (lo - base, hi - base)
}

fn plane_outward_normal(brep: &Brep, fid: FaceId, p: &springrep::geom::Plane) -> Vec3 {
    let raw = if brep.face(fid).reversed {
        -p.frame.z
    } else {
        p.frame.z
    };
    raw.unit().unwrap_or(p.frame.z)
}

struct PlaneFace {
    id: FaceId,
    idx: usize,
    origin: Vec3,
    normal: Vec3,
    bb: Aabb,
    samples: Vec<Vec3>,
}

struct CylFace {
    id: FaceId,
    idx: usize,
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    span: (f64, f64),
    concave: bool,
}

fn consider_candidate(
    best: &mut Option<WallMeasurement>,
    thickness: f64,
    a: Vec3,
    b: Vec3,
    fa: usize,
    fb: usize,
    method: &'static str,
) {
    if !thickness.is_finite() || thickness <= 1e-5 {
        return;
    }
    if best
        .as_ref()
        .is_none_or(|cur| thickness < cur.min_thickness_mm)
    {
        *best = Some(WallMeasurement {
            min_thickness_mm: thickness,
            points_mm: [arr_clean(a), arr_clean(b)],
            faces: [fa, fb],
            method,
        });
    }
}

fn refine_ray_hit(brep: &Brep, fid: FaceId, origin: Vec3, dir: Vec3, t_mesh: f64) -> f64 {
    match &brep.face(fid).surface {
        Surface::Plane(p) => {
            let denom = dir.dot(p.frame.z);
            if denom.abs() > 1e-12 {
                let t = (p.frame.origin - origin).dot(p.frame.z) / denom;
                if t.is_finite() && t > 1e-6 && (t - t_mesh).abs() < 0.5 * t_mesh.max(1.0) {
                    return t;
                }
            }
        }
        Surface::Cylinder(c) => {
            let axis = c.frame.z.unit().unwrap_or(c.frame.z);
            let oc = origin - c.frame.origin;
            let d_perp = dir - axis * dir.dot(axis);
            let oc_perp = oc - axis * oc.dot(axis);
            let a = d_perp.dot(d_perp);
            if a > 1e-12 {
                let b = 2.0 * oc_perp.dot(d_perp);
                let cc = oc_perp.dot(oc_perp) - c.radius * c.radius;
                let disc = b * b - 4.0 * a * cc;
                if disc >= 0.0 {
                    let s = disc.sqrt();
                    let r1 = (-b - s) / (2.0 * a);
                    let r2 = (-b + s) / (2.0 * a);
                    let pick = [r1, r2]
                        .into_iter()
                        .filter(|&t| t.is_finite() && t > 1e-6)
                        .min_by(|x, y| (x - t_mesh).abs().total_cmp(&(y - t_mesh).abs()));
                    if let Some(t) = pick
                        && (t - t_mesh).abs() < 0.5 * t_mesh.max(1.0)
                    {
                        return t;
                    }
                }
            }
        }
        Surface::Sphere(s) => {
            let oc = origin - s.frame.origin;
            let a = dir.dot(dir);
            let b = 2.0 * oc.dot(dir);
            let cc = oc.dot(oc) - s.radius * s.radius;
            let disc = b * b - 4.0 * a * cc;
            if disc >= 0.0 && a > 1e-12 {
                let sq = disc.sqrt();
                let r1 = (-b - sq) / (2.0 * a);
                let r2 = (-b + sq) / (2.0 * a);
                let pick = [r1, r2]
                    .into_iter()
                    .filter(|&t| t.is_finite() && t > 1e-6)
                    .min_by(|x, y| (x - t_mesh).abs().total_cmp(&(y - t_mesh).abs()));
                if let Some(t) = pick
                    && (t - t_mesh).abs() < 0.5 * t_mesh.max(1.0)
                {
                    return t;
                }
            }
        }
        _ => {}
    }
    t_mesh
}

/// Estimate the minimum solid wall thickness of `brep` in mm.
///
/// Combines exact analytic pair checks (opposed parallel planes, concentric
/// cylinders, holes near planar walls, and hole-to-hole webs) with an inward
/// raycast over sampled B-rep faces so general oblique/curved walls are also
/// detected without false positives at sharp corners or across air gaps.
pub(crate) fn measure_min_wall(brep: &Brep) -> Option<WallMeasurement> {
    if brep.solid_ids().next().is_none() || brep.face_count() == 0 {
        return None;
    }
    let face_ids: Vec<FaceId> = brep.face_ids().collect();
    let face_index: BTreeMap<FaceId, usize> = face_ids
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();
    let groups = build_face_mesh_groups(brep, &face_index);
    if groups.is_empty() {
        return None;
    }

    let mut planes = Vec::new();
    let mut cyls = Vec::new();
    let mut all_samples: Vec<(usize, Vec<(Vec3, Vec3)>)> = Vec::with_capacity(face_ids.len());

    for (idx, &fid) in face_ids.iter().enumerate() {
        let face = brep.face(fid);
        let samples = measure::face_samples(brep, fid, 6);
        match &face.surface {
            Surface::Plane(p) => {
                let normal = plane_outward_normal(brep, fid, p);
                let mut pts: Vec<Vec3> = samples.iter().map(|&(pt, _)| pt).collect();
                let centroid = measure::face_centroid(brep, fid);
                if centroid.x.is_finite() && centroid.y.is_finite() && centroid.z.is_finite() {
                    pts.push(centroid);
                }
                planes.push(PlaneFace {
                    id: fid,
                    idx,
                    origin: p.frame.origin,
                    normal,
                    bb: measure::face_bbox(brep, fid),
                    samples: pts,
                });
            }
            Surface::Cylinder(c) => {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let concave = face_is_concave_cylinder(brep, fid, c.frame.origin, axis);
                let span = cylinder_axial_span(brep, fid, c.frame.origin, axis);
                cyls.push(CylFace {
                    id: fid,
                    idx,
                    origin: c.frame.origin,
                    axis,
                    radius: c.radius,
                    span,
                    concave,
                });
            }
            _ => {}
        }
        all_samples.push((idx, samples));
    }

    let mut best: Option<WallMeasurement> = None;

    // 1. Analytic opposed parallel planar faces.
    for i in 0..planes.len() {
        for j in (i + 1)..planes.len() {
            let a = &planes[i];
            let b = &planes[j];
            if a.normal.dot(b.normal) > -1.0 + 1e-6 {
                continue;
            }
            let thickness = (a.origin - b.origin).dot(a.normal);
            if thickness <= 1e-5
                || best
                    .as_ref()
                    .is_some_and(|cur| thickness >= cur.min_thickness_mm)
            {
                continue;
            }
            // Quick 3D AABB overlap after projecting onto the plane normal.
            let expanded_min = Vec3::new(
                a.bb.min.x.max(b.bb.min.x),
                a.bb.min.y.max(b.bb.min.y),
                a.bb.min.z.max(b.bb.min.z),
            );
            let expanded_max = Vec3::new(
                a.bb.max.x.min(b.bb.max.x),
                a.bb.max.y.min(b.bb.max.y),
                a.bb.max.z.min(b.bb.max.z),
            );
            // Check plane-projected overlap using both sample sets + overlap center.
            let mut verified = None;
            for &pt in &a.samples {
                let other = pt - a.normal * thickness;
                if let Some((hit_id, dist)) = measure::face_at(brep, other)
                    && hit_id == b.id
                    && dist <= 1e-4
                    && segment_inside_solid(&groups, pt, other)
                {
                    verified = Some((pt, other));
                    break;
                }
            }
            if verified.is_none() {
                for &pt in &b.samples {
                    let other = pt - b.normal * thickness;
                    if let Some((hit_id, dist)) = measure::face_at(brep, other)
                        && hit_id == a.id
                        && dist <= 1e-4
                        && segment_inside_solid(&groups, other, pt)
                    {
                        verified = Some((other, pt));
                        break;
                    }
                }
            }
            if verified.is_none() {
                let mid_overlap = (expanded_min + expanded_max) * 0.5;
                let pa = mid_overlap - a.normal * (mid_overlap - a.origin).dot(a.normal);
                let pb = pa - a.normal * thickness;
                if let (Some((ha, da)), Some((hb, db))) =
                    (measure::face_at(brep, pa), measure::face_at(brep, pb))
                    && ha == a.id
                    && da <= 1e-4
                    && hb == b.id
                    && db <= 1e-4
                    && segment_inside_solid(&groups, pa, pb)
                {
                    verified = Some((pa, pb));
                }
            }
            if let Some((pa, pb)) = verified {
                consider_candidate(
                    &mut best,
                    thickness,
                    pa,
                    pb,
                    a.idx,
                    b.idx,
                    "analytic_plane_pair",
                );
            }
        }
    }

    // 2. Analytic concentric cylindrical walls & parallel hole-to-hole webs.
    for i in 0..cyls.len() {
        for j in (i + 1)..cyls.len() {
            let a = &cyls[i];
            let b = &cyls[j];
            let dot = a.axis.dot(b.axis);
            if dot.abs() < 1.0 - 1e-6 {
                continue;
            }
            let axis = a.axis;
            let sign_b = if dot >= 0.0 { 1.0 } else { -1.0 };
            let b_offset = (b.origin - a.origin).dot(axis);
            let b_span = if sign_b > 0.0 {
                (b.span.0 + b_offset, b.span.1 + b_offset)
            } else {
                (-b.span.1 + b_offset, -b.span.0 + b_offset)
            };
            let z_lo = a.span.0.max(b_span.0);
            let z_hi = a.span.1.min(b_span.1);
            if z_hi <= z_lo + 1e-5 {
                continue;
            }
            let delta = b.origin - a.origin;
            let perp = delta - axis * delta.dot(axis);
            let axis_dist = perp.norm();
            let z_mid = 0.5 * (z_lo + z_hi);

            if axis_dist <= 1e-5 && a.concave != b.concave {
                // Concentric inner/outer cylindrical wall (e.g. boss bore or tube).
                let (inner, outer) = if a.concave { (a, b) } else { (b, a) };
                let thickness = outer.radius - inner.radius;
                if thickness <= 1e-5
                    || best
                        .as_ref()
                        .is_some_and(|cur| thickness >= cur.min_thickness_mm)
                {
                    continue;
                }
                let u = axis.any_perpendicular();
                let v = axis.cross(u);
                let center = a.origin + axis * z_mid;
                for k in 0..8 {
                    let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                    let dir = u * ang.cos() + v * ang.sin();
                    let p_in = center + dir * inner.radius;
                    let p_out = center + dir * outer.radius;
                    if let (Some((hi, di)), Some((ho, do_))) =
                        (measure::face_at(brep, p_in), measure::face_at(brep, p_out))
                        && hi == inner.id
                        && di <= 1e-4
                        && ho == outer.id
                        && do_ <= 1e-4
                        && segment_inside_solid(&groups, p_in, p_out)
                    {
                        consider_candidate(
                            &mut best,
                            thickness,
                            p_in,
                            p_out,
                            inner.idx,
                            outer.idx,
                            "analytic_concentric_cylinder",
                        );
                        break;
                    }
                }
            } else if a.concave && b.concave && axis_dist > 1e-5 {
                // Parallel hole-to-hole web.
                let thickness = axis_dist - a.radius - b.radius;
                if thickness <= 1e-5
                    || best
                        .as_ref()
                        .is_some_and(|cur| thickness >= cur.min_thickness_mm)
                {
                    continue;
                }
                let dir = perp / axis_dist;
                let ca = a.origin + axis * z_mid;
                let cb = ca + perp;
                let pa = ca + dir * a.radius;
                let pb = cb - dir * b.radius;
                if let (Some((ha, da)), Some((hb, db))) =
                    (measure::face_at(brep, pa), measure::face_at(brep, pb))
                    && ha == a.id
                    && da <= 1e-4
                    && hb == b.id
                    && db <= 1e-4
                    && segment_inside_solid(&groups, pa, pb)
                {
                    consider_candidate(
                        &mut best,
                        thickness,
                        pa,
                        pb,
                        a.idx,
                        b.idx,
                        "analytic_hole_to_hole",
                    );
                }
            }
        }
    }

    // 3. Analytic concave cylinder (hole) to parallel outer planar wall.
    for c in &cyls {
        if !c.concave {
            continue;
        }
        for p in &planes {
            if c.axis.dot(p.normal).abs() > 1e-6 {
                continue;
            }
            let d_plane = (p.origin - c.origin).dot(p.normal);
            let thickness = d_plane - c.radius;
            if thickness <= 1e-5
                || best
                    .as_ref()
                    .is_some_and(|cur| thickness >= cur.min_thickness_mm)
            {
                continue;
            }
            let (p_lo, p_hi) = measure::face_extent(brep, p.id, c.axis);
            let base = c.origin.dot(c.axis);
            let z_lo = c.span.0.max(p_lo - base);
            let z_hi = c.span.1.min(p_hi - base);
            if z_hi <= z_lo + 1e-5 {
                continue;
            }
            let z_mid = 0.5 * (z_lo + z_hi);
            let center = c.origin + c.axis * z_mid;
            let p_cyl = center + p.normal * c.radius;
            let p_wall = center + p.normal * d_plane;
            if let (Some((hc, dc)), Some((hp, dp))) = (
                measure::face_at(brep, p_cyl),
                measure::face_at(brep, p_wall),
            ) && hc == c.id
                && dc <= 1e-4
                && hp == p.id
                && dp <= 1e-4
                && segment_inside_solid(&groups, p_cyl, p_wall)
            {
                consider_candidate(
                    &mut best,
                    thickness,
                    p_cyl,
                    p_wall,
                    c.idx,
                    p.idx,
                    "analytic_hole_to_plane",
                );
            }
        }
    }

    // 4. General inward-raycast pass over sampled B-rep face points.
    // Find the FIRST exit hit across all faces (including the same face for convex
    // cylinders, spheres, tori, and closed splines) so the ray can never leap across
    // an air gap, then accept only when that first exit opposes `n_out` (`dot <= -0.5`).
    let eps = 1e-4;
    for (src_idx, samples) in &all_samples {
        for &(pt, n_out) in samples {
            let Some(n_out) = n_out.unit() else {
                continue;
            };
            let dir = -n_out;
            let origin = pt + dir * eps;
            let mut max_t = best
                .as_ref()
                .map_or(f64::INFINITY, |cur| cur.min_thickness_mm - eps);
            if max_t <= eps {
                continue;
            }
            let mut nearest: Option<(f64, usize, Vec3)> = None;
            for g in &groups {
                if !ray_hits_aabb(origin, dir, g.bb_min, g.bb_max, max_t) {
                    continue;
                }
                for tri in &g.tris {
                    // Only consider exiting triangles (`tri.normal · dir > 0`); ignore
                    // front-facing entry hits on inscribed convex chords near the origin.
                    if tri.normal.dot(dir) <= 0.0 {
                        continue;
                    }
                    if let Some(t) = ray_triangle(origin, dir, tri)
                        && t > eps
                        && t < max_t
                    {
                        max_t = t;
                        nearest = Some((t, tri.face_idx, tri.normal));
                    }
                }
            }
            if let Some((t_mesh, hit_idx, hit_normal)) = nearest
                && hit_normal.dot(n_out) <= -0.5
            {
                let hit_fid = face_ids[hit_idx];
                let t = refine_ray_hit(brep, hit_fid, origin, dir, t_mesh);
                let thickness = t + eps;
                let hit_pt = origin + dir * t;
                if segment_inside_solid(&groups, pt, hit_pt) {
                    consider_candidate(
                        &mut best,
                        thickness,
                        pt,
                        hit_pt,
                        *src_idx,
                        hit_idx,
                        "inward_raycast",
                    );
                }
            }
        }
    }

    best
}

fn finish_feature_names(model: &Model) -> Vec<String> {
    let mut out = Vec::new();
    for op in &model.following {
        match op {
            Operation::Finish { name, .. }
            | Operation::EdgeFinish { name, .. }
            | Operation::WallFinish { name, .. }
            | Operation::PointFinish { name, .. } => {
                // Split multi-cap finishes emit synthetic `name#i` operations; track the base name.
                let base = name.split('#').next().unwrap_or(name).to_owned();
                if !out.contains(&base) {
                    out.push(base);
                }
            }
            _ => {}
        }
    }
    out
}

fn surface_kind_name(s: &Surface) -> &'static str {
    match s {
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
        Surface::Nurbs(_) => "nurbs",
        Surface::Extrusion(_) => "extrusion",
        Surface::Revolution(_) => "revolution",
        _ => "surface",
    }
}

fn cylinder_arc_sweep_rad(brep: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> Option<f64> {
    let u = axis.any_perpendicular();
    let v = axis.cross(u);
    let mut angles = Vec::new();
    for &lp in &brep.face(fid).loops {
        for &co in &brep.lp(lp).coedges {
            let e = brep.edge(brep.coedge(co).edge);
            if let Some(c) = &e.curve {
                for frac in [0.0, 0.25, 0.5, 0.75, 1.0] {
                    let t = e.range.0 + frac * (e.range.1 - e.range.0);
                    let p = c.eval(t) - origin;
                    let r = p - axis * p.dot(axis);
                    if r.norm() > 1e-9 {
                        angles.push(r.dot(v).atan2(r.dot(u)));
                    }
                }
            }
        }
    }
    if angles.len() < 2 {
        return None;
    }
    angles.sort_by(|a, b| a.total_cmp(b));
    let mut max_gap = 0.0_f64;
    for pair in angles.windows(2) {
        max_gap = max_gap.max(pair[1] - pair[0]);
    }
    let wrap_gap = (angles[0] + std::f64::consts::TAU) - *angles.last().unwrap();
    max_gap = max_gap.max(wrap_gap);
    Some((std::f64::consts::TAU - max_gap).max(0.0))
}

#[cfg(any(feature = "ap242", feature = "survey"))]
fn audit_step_with_haecceity(bytes: &[u8], warnings: &mut Vec<AuditWarning>) {
    let Ok(part) = haecceity::step::read_step(bytes) else {
        return;
    };
    let meshes = part.mesh(0.25, 0.35);
    let open = haecceity::mesh::open_edges(&meshes);
    let total_open: usize = open.iter().copied().sum();
    if total_open > 0 {
        let affected_faces: Vec<usize> = open
            .iter()
            .enumerate()
            .filter_map(|(i, &count)| (count > 0).then_some(i))
            .collect();
        warnings.push(AuditWarning {
            code: "open_mesh_edges".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "tessellated STEP shell has {total_open} open boundary edge(s) across {} face(s)",
                affected_faces.len()
            ),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            faces: affected_faces,
            feature: None,
        });
    }
    for s in 0..part.solids.len() {
        if let Some(gaps) = part.solid_gaps(s) {
            if let Some(edge_gap) = gaps.largest_gap
                && edge_gap > 1e-3
            {
                warnings.push(AuditWarning {
                    code: "edge_gap".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "solid {s} has edge-to-face gap of {edge_gap:.4} mm (> 0.001 mm)"
                    ),
                    measured_mm: Some(edge_gap),
                    threshold_mm: Some(1e-3),
                    location_mm: None,
                    faces: Vec::new(),
                    feature: None,
                });
            }
            if let Some(corner_gap) = gaps.largest_corner_gap
                && corner_gap > 1e-3
            {
                warnings.push(AuditWarning {
                    code: "corner_gap".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "solid {s} has vertex-to-edge corner gap of {corner_gap:.4} mm (> 0.001 mm)"
                    ),
                    measured_mm: Some(corner_gap),
                    threshold_mm: Some(1e-3),
                    location_mm: None,
                    faces: Vec::new(),
                    feature: None,
                });
            }
        }
    }
}

/// Audit a B-rep solid (and optional IR model / STEP bytes) for solid validity,
/// thin walls, suspect/tiny fillets, sliver faces, and vanished finishes.
pub(crate) fn audit_brep(
    brep: &Brep,
    model: Option<&Model>,
    raw_step: Option<&[u8]>,
    options: &AuditOptions,
) -> AuditReport {
    let mut warnings = Vec::new();
    let solids = brep.solid_ids().count();
    let faces = brep.face_count();

    // 1. Solid count and per-solid B-rep topological/geometric validity.
    // Validate each solid individually when multiple solids share one B-rep (e.g., assemblies
    // or multi-part STEPs) so touching components are not falsely flagged as self-intersecting.
    let (check_issues, crossing_count) = if solids <= 1 {
        (check::check(brep), check::self_crossings(brep).len())
    } else {
        let mut issues = Vec::new();
        let mut crossings = 0usize;
        for sid in brep.solid_ids() {
            let single = springrep::boolean::solids_of(brep, &[sid]);
            issues.extend(check::check(&single));
            crossings += check::self_crossings(&single).len();
        }
        (issues, crossings)
    };
    let solid_valid = solids > 0 && check_issues.is_empty() && crossing_count == 0;

    if solids == 0 {
        warnings.push(AuditWarning {
            code: "empty_solid".into(),
            severity: AuditSeverity::Error,
            message: "geometry contains no closed solids".into(),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            faces: Vec::new(),
            feature: None,
        });
    } else if let Some(max_solids) = options.max_solids
        && solids > max_solids
    {
        warnings.push(AuditWarning {
            code: "disconnected_solids".into(),
            severity: AuditSeverity::Warning,
            message: format!(
                "geometry contains {solids} disconnected solids (expected at most {max_solids})"
            ),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            faces: Vec::new(),
            feature: None,
        });
    }

    for issue in check_issues.iter().take(8) {
        warnings.push(AuditWarning {
            code: "solid_invalid".into(),
            severity: AuditSeverity::Error,
            message: format!("B-rep validity issue: {issue}"),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            faces: Vec::new(),
            feature: None,
        });
    }
    if crossing_count > 0 {
        warnings.push(AuditWarning {
            code: "self_intersection".into(),
            severity: AuditSeverity::Error,
            message: format!("B-rep has {crossing_count} self-crossing face pair(s)"),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            faces: Vec::new(),
            feature: None,
        });
    }

    // 2. Haecceity edge/corner gap and open-mesh checks when STEP bytes are available.
    #[cfg(any(feature = "ap242", feature = "survey"))]
    if let Some(bytes) = raw_step {
        audit_step_with_haecceity(bytes, &mut warnings);
    }
    #[cfg(not(any(feature = "ap242", feature = "survey")))]
    let _ = raw_step;

    // 3. Per-face surface, sliver, and fillet checks.
    let finish_names: BTreeSet<String> = model
        .map(|m| finish_feature_names(m).into_iter().collect())
        .unwrap_or_default();
    let mut surviving_finishes: BTreeSet<String> = BTreeSet::new();

    for (idx, fid) in brep.face_ids().enumerate() {
        let face = brep.face(fid);
        let mut face_finish: Option<String> = None;
        for name in &face.names {
            let base = name.feature.split('#').next().unwrap_or(&name.feature);
            if finish_names.contains(base) {
                surviving_finishes.insert(base.to_owned());
                face_finish.get_or_insert_with(|| base.to_owned());
            }
        }
        let area = measure::face_area(brep, fid).max(0.0);
        let bb = measure::face_bbox(brep, fid);
        let diag = bb.diagonal();
        let center = bbox_center(&bb);
        let kind = surface_kind_name(&face.surface);

        // Sliver / degenerate face check (report effective width in mm).
        let tiny_area = area < 1e-4;
        let high_aspect = area < 1.0 && diag > 1e-3 && (diag * diag) / area > 250.0;
        if tiny_area || high_aspect {
            let eff_width_mm = if diag > 1e-9 {
                area / diag
            } else {
                area.sqrt()
            };
            let thresh_mm = if tiny_area { 1e-2 } else { diag / 250.0 };
            warnings.push(AuditWarning {
                code: "sliver_face".into(),
                severity: AuditSeverity::Warning,
                message: format!(
                    "face #{idx} ({kind}) is a sliver or near-degenerate patch (area {area:.5} mm², diag {diag:.3} mm, eff width {eff_width_mm:.5} mm)"
                ),
                measured_mm: Some(eff_width_mm),
                threshold_mm: Some(thresh_mm),
                location_mm: Some(center),
                faces: vec![idx],
                feature: face_finish.clone(),
            });
        }

        // Suspect / tiny fillet check.
        match &face.surface {
            Surface::Torus(t) => {
                if t.minor >= t.major - 1e-6 {
                    warnings.push(AuditWarning {
                        code: "suspect_fillet".into(),
                        severity: AuditSeverity::Error,
                        message: format!(
                            "face #{idx} (torus) is self-intersecting (minor radius {:.4} mm >= major radius {:.4} mm)",
                            t.minor, t.major
                        ),
                        measured_mm: Some(t.minor),
                        threshold_mm: Some(t.major),
                        location_mm: Some(center),
                        faces: vec![idx],
                        feature: face_finish.clone(),
                    });
                } else if options.min_fillet_mm > 0.0 && t.minor < options.min_fillet_mm {
                    warnings.push(AuditWarning {
                        code: "suspect_fillet".into(),
                        severity: AuditSeverity::Warning,
                        message: format!(
                            "face #{idx} (torus fillet) has tiny radius {:.4} mm (< {:.3} mm)",
                            t.minor, options.min_fillet_mm
                        ),
                        measured_mm: Some(t.minor),
                        threshold_mm: Some(options.min_fillet_mm),
                        location_mm: Some(center),
                        faces: vec![idx],
                        feature: face_finish.clone(),
                    });
                }
            }
            Surface::Cylinder(c)
                if options.min_fillet_mm > 0.0 && c.radius < options.min_fillet_mm =>
            {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let is_partial_blend = face_finish.is_some()
                    || cylinder_arc_sweep_rad(brep, fid, c.frame.origin, axis)
                        .is_some_and(|sweep| sweep < 175.0_f64.to_radians());
                if is_partial_blend {
                    warnings.push(AuditWarning {
                        code: "suspect_fillet".into(),
                        severity: AuditSeverity::Warning,
                        message: format!(
                            "face #{idx} (cylindrical fillet) has tiny radius {:.4} mm (< {:.3} mm)",
                            c.radius, options.min_fillet_mm
                        ),
                        measured_mm: Some(c.radius),
                        threshold_mm: Some(options.min_fillet_mm),
                        location_mm: Some(center),
                        faces: vec![idx],
                        feature: face_finish.clone(),
                    });
                }
            }
            _ => {}
        }
    }

    // 4. Vanished finish check (a declared fillet/chamfer with zero surviving faces).
    if let Some(m) = model {
        for fname in finish_feature_names(m) {
            if !surviving_finishes.contains(&fname) {
                warnings.push(AuditWarning {
                    code: "vanished_finish".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "finish '{fname}' has no surviving faces in the final solid (possibly removed by a later cut)"
                    ),
                    measured_mm: None,
                    threshold_mm: None,
                    location_mm: None,
                    faces: Vec::new(),
                    feature: Some(fname),
                });
            }
        }
    }

    // 5. Thin-wall check.
    let min_wall = measure_min_wall(brep);
    if options.min_wall_mm > 0.0
        && let Some(ref wall) = min_wall
        && wall.min_thickness_mm + 1e-6 < options.min_wall_mm
    {
        let mid = [
            0.5 * (wall.points_mm[0][0] + wall.points_mm[1][0]),
            0.5 * (wall.points_mm[0][1] + wall.points_mm[1][1]),
            0.5 * (wall.points_mm[0][2] + wall.points_mm[1][2]),
        ];
        warnings.push(AuditWarning {
            code: "thin_wall".into(),
            severity: AuditSeverity::Warning,
            message: format!(
                "minimum wall thickness is {:.4} mm (< {:.3} mm) between faces #{} and #{}",
                wall.min_thickness_mm, options.min_wall_mm, wall.faces[0], wall.faces[1]
            ),
            measured_mm: Some(wall.min_thickness_mm),
            threshold_mm: Some(options.min_wall_mm),
            location_mm: Some(mid),
            faces: wall.faces.to_vec(),
            feature: None,
        });
    }

    let passed = warnings.is_empty();
    AuditReport {
        passed,
        solid_valid,
        solids,
        faces,
        min_wall,
        warnings,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compile, parse};

    #[test]
    fn measures_exact_analytic_walls_for_plate_tube_edge_hole_and_web() {
        // 1. Thin plate: 20 x 15 x 0.6 mm -> min_wall = 0.6 mm.
        let plate = compile(
            &parse(r#"partdown 2 part "Plate" { sketch s on xy { p = rect(20, 15) } b = extrude(s, 0.6) }"#).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep = plate.audit(&AuditOptions::default());
        let w = rep.min_wall.as_ref().unwrap();
        assert!(
            (w.min_thickness_mm - 0.6).abs() < 1e-6,
            "expected 0.6 mm plate wall, got {}",
            w.min_thickness_mm
        );
        assert!(rep.warnings.iter().any(|x| x.code == "thin_wall"));

        // 2. Hollow tube: R_out = 10, R_in = 9.5 -> radial wall = 0.5 mm (height 12 mm).
        let tube = compile(
            &parse(r#"partdown 2 part "Tube" { sketch s on xy { p = circle(r: 10) - circle(r: 9.5) } b = extrude(s, 12) }"#).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_t = tube.audit(&AuditOptions::default());
        let wt = rep_t.min_wall.as_ref().unwrap();
        assert!(
            (wt.min_thickness_mm - 0.5).abs() < 1e-6,
            "expected 0.5 mm tube wall, got {}",
            wt.min_thickness_mm
        );
        assert_eq!(wt.method, "analytic_concentric_cylinder");

        // 3. Hole near plate edge: 20 x 20 x 10 block, d=6 hole (r=3) at x=6.4 -> edge wall = 10 - 6.4 - 3 = 0.6 mm.
        let edge_hole = compile(
            &parse(
                r#"partdown 2 part "EdgeHole" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                h = hole(b.top, at: [6.4, 0], d: 6)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_eh = edge_hole.audit(&AuditOptions::default());
        let weh = rep_eh.min_wall.as_ref().unwrap();
        assert!(
            (weh.min_thickness_mm - 0.6).abs() < 1e-6,
            "expected 0.6 mm hole-to-edge wall, got {}",
            weh.min_thickness_mm
        );
        assert_eq!(weh.method, "analytic_hole_to_plane");

        // 4. Two close holes: 30 x 20 x 10 block, d=6 holes at x = -3.25 and +3.25 -> web = 6.5 - 6 = 0.5 mm.
        let two_holes = compile(
            &parse(
                r#"partdown 2 part "Web" {
                sketch s on xy { p = rect(30, 20) }
                b = extrude(s, 10)
                h = hole(b.top, at: [[-3.25, 0], [3.25, 0]], d: 6)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_web = two_holes.audit(&AuditOptions::default());
        let wweb = rep_web.min_wall.as_ref().unwrap();
        assert!(
            (wweb.min_thickness_mm - 0.5).abs() < 1e-6,
            "expected 0.5 mm hole-to-hole web, got {}",
            wweb.min_thickness_mm
        );
        assert_eq!(wweb.method, "analytic_hole_to_hole");

        // 5. Single-face convex pin: d = 0.4 mm, h = 15 mm -> diameter 0.4 mm is detected via inward raycast.
        let pin = compile(
            &parse(
                r#"partdown 2 part "ThinPin" {
                sketch s on xy { p = circle(d: 0.4) }
                b = extrude(s, 15)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_pin = pin.audit(&AuditOptions::default());
        let wpin = rep_pin.min_wall.as_ref().unwrap();
        assert!(
            (wpin.min_thickness_mm - 0.4).abs() < 1e-5,
            "expected 0.4 mm pin diameter, got {}",
            wpin.min_thickness_mm
        );
        assert!(rep_pin.warnings.iter().any(|x| x.code == "thin_wall"));
    }

    #[test]
    fn audit_flags_tiny_fillet_vanished_finish_and_clean_part() {
        // Tiny fillet radius 0.1 mm (< default 0.15 mm) triggers suspect_fillet.
        let tiny_fillet = compile(
            &parse(
                r#"partdown 2 part "TinyFillet" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                f = fillet(edges(b.top, b.sides), 0.1)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep = tiny_fillet.audit(&AuditOptions::default());
        assert!(
            rep.warnings.iter().any(|w| w.code == "suspect_fillet"),
            "expected suspect_fillet warning, got: {:?}",
            rep.warnings
        );

        // Vanished finish: fillet on top cap subsequently shaved off by a top cut.
        let vanished = compile(
            &parse(
                r#"partdown 2 part "Vanished" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                f = fillet(edges(b.top, b.sides), 1)
                sketch shave on xy(11) { q = rect(24, 24) }
                c = cut(shave, depth: 3)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_v = vanished.audit(&AuditOptions::default());
        assert!(
            rep_v
                .warnings
                .iter()
                .any(|w| w.code == "vanished_finish" && w.feature.as_deref() == Some("f")),
            "expected vanished_finish warning, got: {:?}",
            rep_v.warnings
        );

        // Clean thick filleted block passes audit with zero warnings.
        let clean = compile(
            &parse(
                r#"partdown 2 part "Clean" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                f = fillet(edges(b.top, b.sides), 1.5)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_c = clean.audit(&AuditOptions::default());
        assert!(
            rep_c.passed,
            "expected clean audit, got: {:?}",
            rep_c.warnings
        );
        assert!(rep_c.solid_valid);
    }
}
