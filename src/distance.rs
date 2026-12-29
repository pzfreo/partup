//! Exact, read-only point-to-edge and point-to-face distance queries over
//! trimmed B-rep solids (#274).
//!
//! Unlike `inspect --near --radius` (which prunes by 3D face AABBs for fast
//! discovery), this module computes exact minimum Euclidean distances to
//! bounded edge curves and trimmed faces (respecting endpoints, outer loops,
//! and inner hole loops), with zero hidden authoring snap or extension
//! tolerance. If any candidate entity cannot be evaluated reliably, the query
//! reports [`QueryStatus::Indeterminate`] with explicit reasons rather than
//! guessing.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use springrep::{
    distance::{Nearest, Selection},
    geom::{Curve, Surface},
    math::{Aabb, Vec2, Vec3},
    measure,
    profile::region::{Geom, Loop, Region, Seg},
    topo::{Brep, EdgeId, FaceId},
};

/// Distance threshold (in mm) below which two hits are considered tied for
/// nearest entity (1 nm — far tighter than `springrep::tol::LINEAR` = 1e-7 mm
/// and `10 * LINEAR` = 1e-6 mm, while absorbing shared-edge FP roundoff).
pub const EXACT_TIE_TOLERANCE_MM: f64 = 1e-9;

/// Entity kind requested for an exact distance query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DistanceKind {
    Edge,
    Face,
    Both,
}

impl DistanceKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Edge => "edge",
            Self::Face => "face",
            Self::Both => "both",
        }
    }

    pub fn parse(raw: &str) -> std::result::Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "edge" | "edges" => Ok(Self::Edge),
            "face" | "faces" => Ok(Self::Face),
            "both" | "all" => Ok(Self::Both),
            other => Err(format!(
                "unknown exact distance kind '{other}' (expected 'edge', 'face', or 'both')"
            )),
        }
    }

    pub fn include_edges(self) -> bool {
        matches!(self, Self::Edge | Self::Both)
    }

    pub fn include_faces(self) -> bool {
        matches!(self, Self::Face | Self::Both)
    }
}

/// Completeness verdict for an exact distance query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QueryStatus {
    /// Every candidate entity was evaluated reliably; an empty hit list proves
    /// no entity of the requested kind lies within `radius_mm`.
    Complete,
    /// At least one candidate entity could not be evaluated reliably (e.g.
    /// missing curve/surface geometry, non-finite bounds/projection, or solver
    /// failure). Callers must not treat an empty hit list as a proven refusal
    /// when `status == QueryStatus::Indeterminate`.
    Indeterminate,
}

impl QueryStatus {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Complete => "complete",
            Self::Indeterminate => "indeterminate",
        }
    }
}

/// Exact distance hit on a bounded B-rep edge.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeDistanceHit {
    pub edge_id: usize,
    pub distance_mm: f64,
    pub closest_point_mm: [f64; 3],
    pub parameter: f64,
    /// Interior point on the edge safe to pass to `edges(near: [...])`.
    pub midpoint_mm: [f64; 3],
    pub start_mm: [f64; 3],
    pub end_mm: [f64; 3],
    pub curve_kind: &'static str,
    pub sharp: bool,
    pub selectable: bool,
    pub adjacent_face_ids: Vec<usize>,
}

/// Exact distance hit on a trimmed B-rep face.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceDistanceHit {
    pub face_id: usize,
    pub distance_mm: f64,
    pub closest_point_mm: [f64; 3],
    pub uv: [f64; 2],
    /// Verified strictly interior point on the trimmed face safe to pass to
    /// `<feature>.near([...])`, even when the closest point lies on a shared edge.
    pub interior_point_mm: Option<[f64; 3]>,
    pub on_boundary: bool,
    pub surface_kind: &'static str,
    pub feature_names: Vec<String>,
    pub face_tags: Vec<String>,
}

/// Complete machine-readable report for an exact trimmed distance query.
#[derive(Debug, Clone, PartialEq)]
pub struct DistanceQueryReport {
    pub status: QueryStatus,
    pub reasons: Vec<String>,
    pub point_mm: [f64; 3],
    pub radius_mm: f64,
    pub tie_tolerance_mm: f64,
    pub kind: DistanceKind,
    pub edges: Vec<EdgeDistanceHit>,
    pub faces: Vec<FaceDistanceHit>,
    pub nearest_edge_distance_mm: Option<f64>,
    pub nearest_edge_ids: Vec<usize>,
    pub edge_tie: bool,
    pub nearest_face_distance_mm: Option<f64>,
    pub nearest_face_ids: Vec<usize>,
    pub face_tie: bool,
}

fn arr(v: Vec3) -> [f64; 3] {
    [clean_zero(v.x), clean_zero(v.y), clean_zero(v.z)]
}

fn clean_zero(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v }
}

fn vec3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn vec3_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn aabb_distance_to_point(bb: &Aabb, p: Vec3) -> f64 {
    let dx = if p.x < bb.min.x {
        bb.min.x - p.x
    } else if p.x > bb.max.x {
        p.x - bb.max.x
    } else {
        0.0
    };
    let dy = if p.y < bb.min.y {
        bb.min.y - p.y
    } else if p.y > bb.max.y {
        p.y - bb.max.y
    } else {
        0.0
    };
    let dz = if p.z < bb.min.z {
        bb.min.z - p.z
    } else if p.z > bb.max.z {
        p.z - bb.max.z
    } else {
        0.0
    };
    dx.hypot(dy).hypot(dz)
}

fn curve_kind_name(c: &Curve) -> &'static str {
    match c {
        Curve::Line(_) => "line",
        Curve::Circle(_) => "circle",
        Curve::Ellipse(_) => "ellipse",
        Curve::BSpline(_) => "bspline",
        Curve::Nurbs(_) => "nurbs",
        Curve::Intersection(_) => "intersection",
    }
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
        Surface::Ruled(_) => "ruled",
    }
}

fn is_seam_edge(body: &Brep, edge_id: EdgeId) -> bool {
    let uses = body.edge_uses(edge_id);
    uses.len() == 2 && body.coedge_face(uses[0]) == body.coedge_face(uses[1])
}

fn is_sharp_edge(body: &Brep, edge_id: EdgeId, mid: Vec3) -> bool {
    let &[u0, u1] = body.edge_uses(edge_id) else {
        return false;
    };
    let (fa, fb) = (body.coedge_face(u0), body.coedge_face(u1));
    if fa == fb {
        return false;
    }
    let normal = |fid| {
        let f = body.face(fid);
        let uv = f.surface.project(mid);
        let n = f.surface.normal(uv.x, uv.y);
        let n = if f.reversed { -n } else { n };
        n.unit()
    };
    let (Some(na), Some(nb)) = (normal(fa), normal(fb)) else {
        return false;
    };
    na.cross(nb).norm() > springrep::tol::ANGULAR || na.dot(nb) < 0.0
}

#[derive(Clone, Copy)]
struct EdgeEval {
    distance_mm: f64,
    closest_point: Vec3,
    parameter: f64,
}

/// Per-query cache keyed to a fixed `(point, cutoff_mm)` pair so cached
/// pruned (`None`) entries can never be reused for a different point or wider
/// cutoff.
struct EdgeEvalCache {
    point: Vec3,
    cutoff_mm: Option<f64>,
    entries: BTreeMap<EdgeId, Option<EdgeEval>>,
}

impl EdgeEvalCache {
    fn new(point: Vec3, cutoff_mm: Option<f64>) -> Self {
        Self {
            point,
            cutoff_mm,
            entries: BTreeMap::new(),
        }
    }

    fn matches(&self, point: Vec3, cutoff_mm: Option<f64>) -> bool {
        self.point.x == point.x
            && self.point.y == point.y
            && self.point.z == point.z
            && self.cutoff_mm == cutoff_mm
    }
}

/// Sound convex-hull lower bound for B-spline/NURBS curves. Returns `None` when
/// no sound lower bound can be established (so the caller evaluates directly).
fn curve_convex_hull_lb(curve: &Curve, p: Vec3) -> std::result::Result<Option<f64>, String> {
    match curve {
        Curve::BSpline(bs) => {
            let pts = bs.control_points();
            if pts.is_empty() {
                return Err("B-spline curve has no control points".into());
            }
            let mut bb = Aabb::EMPTY;
            for &pt in pts {
                if !vec3_finite(pt) {
                    return Err("B-spline curve has non-finite control point".into());
                }
                bb.add(pt);
            }
            Ok(Some(aabb_distance_to_point(&bb, p)))
        }
        Curve::Nurbs(ns) => {
            let pts = ns.control_points();
            if pts.is_empty() {
                return Err("NURBS curve has no control points".into());
            }
            if let Some(weights) = ns.weights() {
                if pts.len() != weights.len() {
                    return Err("NURBS curve has malformed control net".into());
                }
                for &w in weights {
                    if !w.is_finite() || w <= 0.0 {
                        return Err("NURBS curve has non-finite or non-positive weight".into());
                    }
                }
            }
            let mut bb = Aabb::EMPTY;
            for &pt in pts {
                if !vec3_finite(pt) {
                    return Err("NURBS curve has non-finite control point".into());
                }
                bb.add(pt);
            }
            Ok(Some(aabb_distance_to_point(&bb, p)))
        }
        _ => Ok(None),
    }
}

/// 1D golden-section + guarded Newton refinement of `||curve.eval(t) - p||` on `[lo, hi]`.
fn refine_curve_bracket(
    curve: &Curve,
    p: Vec3,
    mut lo: f64,
    mut hi: f64,
) -> Option<(f64, Vec3, f64)> {
    const INV_PHI: f64 = 0.618_033_988_749_894_9;
    if !lo.is_finite() || !hi.is_finite() || hi < lo {
        return None;
    }
    let eval = |t: f64| -> Option<(Vec3, f64)> {
        let q = curve.eval(t);
        if !vec3_finite(q) {
            return None;
        }
        let d = q.dist(p);
        d.is_finite().then_some((q, d))
    };
    let mut best_t = 0.5 * (lo + hi);
    let (mut best_q, mut best_d) = eval(best_t)?;
    for cand_t in [lo, hi, curve.project(p, lo, hi).clamp(lo, hi)] {
        if let Some((q, d)) = eval(cand_t)
            && d < best_d
        {
            best_t = cand_t;
            best_q = q;
            best_d = d;
        }
    }
    if hi - lo <= 1e-14 {
        return Some((best_t, best_q, best_d));
    }
    let mut c = hi - INV_PHI * (hi - lo);
    let mut d_pt = lo + INV_PHI * (hi - lo);
    let mut fc = eval(c)?.1;
    let mut fd = eval(d_pt)?.1;
    for _ in 0..48 {
        if (hi - lo) <= 1e-13 * (1.0 + lo.abs().max(hi.abs())) {
            break;
        }
        if fc < fd {
            hi = d_pt;
            d_pt = c;
            fd = fc;
            c = hi - INV_PHI * (hi - lo);
            fc = eval(c)?.1;
        } else {
            lo = c;
            c = d_pt;
            fc = fd;
            d_pt = lo + INV_PHI * (hi - lo);
            fd = eval(d_pt)?.1;
        }
    }
    let mid = 0.5 * (lo + hi);
    if let Some((q, d)) = eval(mid)
        && d < best_d
    {
        best_t = mid;
        best_q = q;
        best_d = d;
    }
    let mut t = best_t;
    for _ in 0..4 {
        let (q, d1) = curve.d1(t);
        if !vec3_finite(q) || !vec3_finite(d1) {
            break;
        }
        let denom = d1.dot(d1);
        if !denom.is_finite() || denom <= 1e-24 {
            break;
        }
        let step = (p - q).dot(d1) / denom;
        if !step.is_finite() {
            break;
        }
        let t_next = (t + step).clamp(lo, hi);
        if let Some((qn, dn)) = eval(t_next)
            && dn < best_d
        {
            best_t = t_next;
            best_q = qn;
            best_d = dn;
            t = t_next;
        } else {
            break;
        }
    }
    Some((best_t, best_q, best_d))
}

fn collect_spline_samples(knots: &[f64], t_lo: f64, t_hi: f64) -> Vec<f64> {
    let mut breaks = vec![t_lo];
    for &k in knots {
        if k.is_finite()
            && k > t_lo + 1e-12
            && k < t_hi - 1e-12
            && breaks.last().is_none_or(|&prev| k - prev > 1e-12)
        {
            breaks.push(k);
        }
    }
    breaks.push(t_hi);
    let spans = breaks.len().saturating_sub(1).max(1);
    let per_span = (32 / spans).clamp(8, 32);
    let mut ts = Vec::with_capacity(spans * per_span + 1);
    for w in breaks.windows(2) {
        let (a, b) = (w[0], w[1]);
        for i in 0..per_span {
            let frac = i as f64 / per_span as f64;
            ts.push(a + (b - a) * frac);
        }
    }
    ts.push(t_hi);
    ts
}

fn refine_sampled_minima(
    curve: &Curve,
    p: Vec3,
    ts: &[f64],
    ds: &[f64],
    t_lo: f64,
    t_hi: f64,
    consider: &mut impl FnMut(f64) -> std::result::Result<(), String>,
) -> std::result::Result<(), String> {
    let n = ts.len();
    if n >= 2 {
        // Check endpoint intervals so minima near t_lo or t_hi (including closed
        // periodic curves near t = 0 / TAU) are always bracket-refined.
        if ds[0] <= ds[1]
            && let Some((tr, _, _)) = refine_curve_bracket(curve, p, ts[0], ts[1])
        {
            consider(tr)?;
        }
        if ds[n - 1] <= ds[n - 2]
            && let Some((tr, _, _)) = refine_curve_bracket(curve, p, ts[n - 2], ts[n - 1])
        {
            consider(tr)?;
        }
    }
    if n >= 3 {
        for i in 1..(n - 1) {
            if ds[i] <= ds[i - 1]
                && ds[i] <= ds[i + 1]
                && let Some((tr, _, _)) = refine_curve_bracket(curve, p, ts[i - 1], ts[i + 1])
            {
                consider(tr)?;
            }
        }
    }
    let tp = curve.project(p, t_lo, t_hi);
    if tp.is_finite() {
        consider(tp)?;
    }
    Ok(())
}

/// Exact minimum Euclidean distance from `p` to the bounded curve of `edge_id`.
/// When `cutoff_mm` is `Some(c)` and a mathematically sound convex-hull lower
/// bound proves the curve lies strictly farther than `c`, returns `Ok(None)`.
fn exact_edge_distance(
    body: &Brep,
    edge_id: EdgeId,
    edge_idx: usize,
    p: Vec3,
    cutoff_mm: Option<f64>,
) -> std::result::Result<Option<EdgeEval>, String> {
    let edge = body.edge(edge_id);
    let Some(curve) = edge.curve.as_ref() else {
        return Err(format!("edge #{edge_idx} is missing curve geometry"));
    };
    let (a, b_end) = edge.range;
    let (t_lo, t_hi) = (a.min(b_end), a.max(b_end));
    if !t_lo.is_finite() || !t_hi.is_finite() || t_hi < t_lo {
        return Err(format!("edge #{edge_idx} has invalid parameter range"));
    }

    if let Some(cutoff) = cutoff_mm
        && let Some(lb) = curve_convex_hull_lb(curve, p)?
        && lb > cutoff + 1e-9
    {
        return Ok(None);
    }

    let mut best: Option<EdgeEval> = None;
    let mut consider = |t: f64| -> std::result::Result<(), String> {
        let tc = t.clamp(t_lo, t_hi);
        let q = curve.eval(tc);
        if !vec3_finite(q) {
            return Err(format!("edge #{edge_idx} evaluated to non-finite point"));
        }
        let d = q.dist(p);
        if !d.is_finite() {
            return Err(format!("edge #{edge_idx} produced non-finite distance"));
        }
        if best.is_none_or(|b| d < b.distance_mm) {
            best = Some(EdgeEval {
                distance_mm: d,
                closest_point: q,
                parameter: tc,
            });
        }
        Ok(())
    };

    consider(t_lo)?;
    consider(t_hi)?;

    match curve {
        Curve::Line(line) => {
            let dir_sq = line.dir.dot(line.dir);
            if !dir_sq.is_finite() || dir_sq <= 1e-24 {
                return Err(format!("edge #{edge_idx} has degenerate line direction"));
            }
            let t_raw = (p - line.origin).dot(line.dir) / dir_sq;
            if t_raw.is_finite() {
                consider(t_raw)?;
            }
        }
        Curve::Circle(c) => {
            if !c.radius.is_finite() || c.radius <= 0.0 {
                return Err(format!("edge #{edge_idx} has invalid circle radius"));
            }
            let v = p - c.frame.origin;
            let vx = v.dot(c.frame.x);
            let vy = v.dot(c.frame.y);
            let r_xy = vx.hypot(vy);
            if r_xy > 1e-12 {
                let theta = vy.atan2(vx);
                let k_start = ((t_lo - theta) / TAU).ceil() as i64;
                let k_end = ((t_hi - theta) / TAU).floor() as i64;
                for k in k_start..=k_end.min(k_start + 4) {
                    consider(theta + (k as f64) * TAU)?;
                }
            } else {
                consider(0.5 * (t_lo + t_hi))?;
            }
            let tp = curve.project(p, t_lo, t_hi);
            if tp.is_finite() {
                consider(tp)?;
            }
        }
        Curve::Ellipse(_) => {
            let n = 64usize;
            let mut ts = Vec::with_capacity(n + 1);
            let mut ds = Vec::with_capacity(n + 1);
            for i in 0..=n {
                let t = t_lo + (t_hi - t_lo) * (i as f64 / n as f64);
                let q = curve.eval(t);
                if !vec3_finite(q) {
                    return Err(format!("edge #{edge_idx} ellipse evaluated non-finite"));
                }
                let d = q.dist(p);
                if !d.is_finite() {
                    return Err(format!(
                        "edge #{edge_idx} ellipse produced non-finite distance"
                    ));
                }
                ts.push(t);
                ds.push(d);
                consider(t)?;
            }
            refine_sampled_minima(curve, p, &ts, &ds, t_lo, t_hi, &mut consider)?;
        }
        Curve::BSpline(bs) => {
            let ts = collect_spline_samples(bs.knots(), t_lo, t_hi);
            eval_sampled_curve(curve, edge_idx, p, &ts, t_lo, t_hi, &mut consider)?;
        }
        Curve::Nurbs(ns) => {
            let ts = collect_spline_samples(ns.knots(), t_lo, t_hi);
            eval_sampled_curve(curve, edge_idx, p, &ts, t_lo, t_hi, &mut consider)?;
        }
        Curve::Intersection(ic) => {
            let ts = collect_spline_samples(ic.approx.knots(), t_lo, t_hi);
            eval_sampled_curve(curve, edge_idx, p, &ts, t_lo, t_hi, &mut consider)?;
        }
    }

    best.ok_or_else(|| format!("edge #{edge_idx} could not be evaluated"))
        .map(Some)
}

fn eval_sampled_curve(
    curve: &Curve,
    edge_idx: usize,
    p: Vec3,
    ts: &[f64],
    t_lo: f64,
    t_hi: f64,
    consider: &mut impl FnMut(f64) -> std::result::Result<(), String>,
) -> std::result::Result<(), String> {
    let mut ds = Vec::with_capacity(ts.len());
    for &t in ts {
        let q = curve.eval(t);
        if !vec3_finite(q) {
            return Err(format!("edge #{edge_idx} curve evaluated non-finite"));
        }
        let d = q.dist(p);
        if !d.is_finite() {
            return Err(format!(
                "edge #{edge_idx} curve produced non-finite distance"
            ));
        }
        ds.push(d);
        consider(t)?;
    }
    refine_sampled_minima(curve, p, ts, &ds, t_lo, t_hi, consider)
}

/// Sound analytical or convex-hull lower bound on Euclidean distance from `p`
/// to the entire supporting surface of `face_id`. Returns `Ok(None)` when no
/// guaranteed lower bound is available (caller evaluates the face directly).
fn surface_lower_bound(
    surface: &Surface,
    face_idx: usize,
    p: Vec3,
) -> std::result::Result<Option<f64>, String> {
    match surface {
        Surface::Plane(pl) => {
            let Some(z) = pl.frame.z.unit() else {
                return Err(format!("face #{face_idx} plane has degenerate normal"));
            };
            let d = (p - pl.frame.origin).dot(z).abs();
            if !d.is_finite() {
                return Err(format!(
                    "face #{face_idx} plane produced non-finite distance"
                ));
            }
            Ok(Some(d))
        }
        Surface::Cylinder(c) => {
            if !c.radius.is_finite() || c.radius <= 0.0 {
                return Err(format!("face #{face_idx} cylinder has invalid radius"));
            }
            let Some(z) = c.frame.z.unit() else {
                return Err(format!("face #{face_idx} cylinder has degenerate axis"));
            };
            let v = p - c.frame.origin;
            let r = (v - z * v.dot(z)).norm();
            let d = (r - c.radius).abs();
            if !d.is_finite() {
                return Err(format!(
                    "face #{face_idx} cylinder produced non-finite distance"
                ));
            }
            Ok(Some(d))
        }
        Surface::Sphere(s) => {
            if !s.radius.is_finite() || s.radius <= 0.0 {
                return Err(format!("face #{face_idx} sphere has invalid radius"));
            }
            let d = ((p - s.frame.origin).norm() - s.radius).abs();
            if !d.is_finite() {
                return Err(format!(
                    "face #{face_idx} sphere produced non-finite distance"
                ));
            }
            Ok(Some(d))
        }
        Surface::Cone(c) => {
            if !c.radius.is_finite() || c.radius < 0.0 || !c.half_angle.is_finite() {
                return Err(format!("face #{face_idx} cone has invalid parameters"));
            }
            let Some(z) = c.frame.z.unit() else {
                return Err(format!("face #{face_idx} cone has degenerate axis"));
            };
            let v = p - c.frame.origin;
            let h = v.dot(z);
            let r = (v - z * h).norm();
            let ca = c.half_angle.cos();
            let sa = c.half_angle.sin();
            let d_pos = ((r - c.radius) * ca - h * sa).abs();
            let d_neg = ((-r - c.radius) * ca - h * sa).abs();
            let d = d_pos.min(d_neg);
            if !d.is_finite() {
                return Err(format!(
                    "face #{face_idx} cone produced non-finite distance"
                ));
            }
            Ok(Some(d))
        }
        Surface::Torus(t) => {
            if !t.major.is_finite() || t.major < 0.0 || !t.minor.is_finite() || t.minor <= 0.0 {
                return Err(format!("face #{face_idx} torus has invalid radii"));
            }
            let Some(z) = t.frame.z.unit() else {
                return Err(format!("face #{face_idx} torus has degenerate axis"));
            };
            let v = p - t.frame.origin;
            let h = v.dot(z);
            let r = (v - z * h).norm();
            let d_pos = ((r - t.major).hypot(h) - t.minor).abs();
            let d_neg = ((r + t.major).hypot(h) - t.minor).abs();
            let d = d_pos.min(d_neg);
            if !d.is_finite() {
                return Err(format!(
                    "face #{face_idx} torus produced non-finite distance"
                ));
            }
            Ok(Some(d))
        }
        Surface::Nurbs(n) => {
            let pts = n.control_points();
            if pts.is_empty() {
                return Err(format!(
                    "face #{face_idx} NURBS surface has no control points"
                ));
            }
            if let Some(weights) = n.weights() {
                if pts.len() != weights.len() {
                    return Err(format!(
                        "face #{face_idx} NURBS surface has malformed weights"
                    ));
                }
                for &w in weights {
                    if !w.is_finite() || w <= 0.0 {
                        return Err(format!(
                            "face #{face_idx} NURBS surface has non-finite or non-positive weight"
                        ));
                    }
                }
            }
            let mut bb = Aabb::EMPTY;
            for &pt in pts {
                if !vec3_finite(pt) {
                    return Err(format!(
                        "face #{face_idx} NURBS surface has non-finite control point"
                    ));
                }
                bb.add(pt);
            }
            Ok(Some(aabb_distance_to_point(&bb, p)))
        }
        Surface::Extrusion(_) | Surface::Revolution(_) | Surface::Ruled(_) => Ok(None),
    }
}

fn project_surface_point(body: &Brep, face_id: FaceId, pt: Vec3) -> [f64; 2] {
    let face = body.face(face_id);
    let uv = match &face.surface {
        Surface::Plane(pl) => Vec2::new(
            (pt - pl.frame.origin).dot(pl.frame.x),
            (pt - pl.frame.origin).dot(pl.frame.y),
        ),
        Surface::Revolution(_) => {
            let (lo, hi) = measure::face_uv_bounds(body, face_id);
            if lo.x.is_finite() && hi.x.is_finite() && lo.y.is_finite() && hi.y.is_finite() {
                face.surface
                    .project_near(pt, Vec2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y)))
            } else {
                face.surface.project(pt)
            }
        }
        s => s.project(pt),
    };
    [
        if uv.x.is_finite() {
            clean_zero(uv.x)
        } else {
            0.0
        },
        if uv.y.is_finite() {
            clean_zero(uv.y)
        } else {
            0.0
        },
    ]
}

fn sample_planar_curve(
    curve: &Curve,
    t0: f64,
    t1: f64,
    project: &impl Fn(Vec3) -> Vec2,
    chord_tol: f64,
    depth: usize,
    out: &mut Vec<Seg>,
) -> std::result::Result<(), String> {
    let v0 = curve.eval(t0);
    let v1 = curve.eval(t1);
    let tm = 0.5 * (t0 + t1);
    let vm = curve.eval(tm);
    if !vec3_finite(v0) || !vec3_finite(v1) || !vec3_finite(vm) {
        return Err("planar boundary curve evaluated to non-finite point".into());
    }
    let p0 = project(v0);
    let p1 = project(v1);
    let pm = project(vm);
    let seg_mid = (p0 + p1) * 0.5;
    let err = (pm - seg_mid).norm();
    let chord_len = (p1 - p0).norm();
    let near_query = seg_mid.norm() <= 4.0 * chord_len + err + chord_tol;
    let max_depth = if near_query { 16 } else { 8 };
    let tol = if near_query { chord_tol } else { 0.25 };
    if depth < 3 || (depth < max_depth && err > tol) {
        sample_planar_curve(curve, t0, tm, project, chord_tol, depth + 1, out)?;
        sample_planar_curve(curve, tm, t1, project, chord_tol, depth + 1, out)?;
        return Ok(());
    }
    if chord_len > 1e-12 {
        out.push(Seg {
            geom: Geom::Line { a: p0, b: p1 },
            names: Default::default(),
        });
    }
    Ok(())
}

enum PlanarContainment {
    Inside,
    OnBoundary,
    Outside,
    /// Query lies close to a non-analytic planar boundary curve (ellipse/spline);
    /// delegate to the kernel's exact per-face `Nearest::of` solver instead of
    /// relying on polygonalization.
    DelegateKernel,
}

/// Minimum exact Euclidean distance from `q` to the geometric boundary loops of
/// `face_id` (skipping interior parametric seam edges).
fn face_boundary_distance(
    body: &Brep,
    face_id: FaceId,
    q: Vec3,
    edge_indices: &BTreeMap<EdgeId, usize>,
    cutoff_mm: Option<f64>,
    mut cache: Option<&mut EdgeEvalCache>,
) -> std::result::Result<Option<(f64, Vec3)>, String> {
    let mut best: Option<(f64, Vec3)> = None;
    for &lp in &body.face(face_id).loops {
        for &co in &body.lp(lp).coedges {
            let eid = body.coedge(co).edge;
            let edge = body.edge(eid);
            // A parametric seam edge (used twice by the same face) is an
            // interior UV cut on a periodic surface, not a geometric boundary.
            if is_seam_edge(body, eid) {
                continue;
            }
            if edge.is_degenerate() {
                let vp = body.vertex(edge.start).point;
                if !vec3_finite(vp) {
                    return Err("degenerate edge has non-finite vertex".into());
                }
                let d = vp.dist(q);
                if cutoff_mm.is_none_or(|c| d <= c) && best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, vp));
                }
                continue;
            }
            let eidx = edge_indices.get(&eid).copied().unwrap_or(0);
            let eval = if let Some(ref mut c) = cache
                && c.matches(q, cutoff_mm)
            {
                if let Some(&cached) = c.entries.get(&eid) {
                    cached
                } else {
                    let computed = exact_edge_distance(body, eid, eidx, q, cutoff_mm)?;
                    c.entries.insert(eid, computed);
                    computed
                }
            } else {
                exact_edge_distance(body, eid, eidx, q, cutoff_mm)?
            };
            if let Some(ev) = eval
                && cutoff_mm.is_none_or(|c| ev.distance_mm <= c)
                && best.is_none_or(|(bd, _)| ev.distance_mm < bd)
            {
                best = Some((ev.distance_mm, ev.closest_point));
            }
        }
    }
    Ok(best)
}

/// Exact 2D trimmed-face containment test for a point `q` lying on a planar face.
/// Respects outer loops and all inner hole loops using exact `Line` and `Arc`
/// primitives; delegates to the kernel solver whenever `q` lies close to a
/// non-analytic curved boundary edge.
fn planar_point_in_face(
    body: &Brep,
    face_id: FaceId,
    face_idx: usize,
    q: Vec3,
    edge_indices: &BTreeMap<EdgeId, usize>,
) -> std::result::Result<PlanarContainment, String> {
    let face = body.face(face_id);
    let Surface::Plane(plane) = &face.surface else {
        return Ok(PlanarContainment::DelegateKernel);
    };
    let frame = &plane.frame;
    if (q - frame.origin).dot(frame.z).abs() > springrep::tol::LINEAR {
        return Ok(PlanarContainment::Outside);
    }
    let project = |v: Vec3| Vec2::new((v - q).dot(frame.x), (v - q).dot(frame.y));
    let mut region = Region::default();
    for &lp in &face.loops {
        let mut segs = Vec::new();
        for &co in &body.lp(lp).coedges {
            let usage = body.coedge(co);
            let e = body.edge(usage.edge);
            if e.is_degenerate() || is_seam_edge(body, usage.edge) {
                continue;
            }
            let eidx = edge_indices.get(&usage.edge).copied().unwrap_or(0);
            match &e.curve {
                Some(Curve::Line(_)) => {
                    let pa = body.vertex(body.coedge_start(co)).point;
                    let pb = body.vertex(body.coedge_end(co)).point;
                    if !vec3_finite(pa) || !vec3_finite(pb) {
                        return Err(format!(
                            "face #{face_idx} has non-finite line boundary vertex"
                        ));
                    }
                    let geom = Geom::Line {
                        a: project(pa),
                        b: project(pb),
                    };
                    if geom.closest(Vec2::ZERO).0 <= 1e-14 {
                        return Ok(PlanarContainment::OnBoundary);
                    }
                    segs.push(Seg {
                        geom,
                        names: Default::default(),
                    });
                }
                Some(curve @ Curve::Circle(circle)) => {
                    let (a, b_end) = if usage.reversed {
                        (e.range.1, e.range.0)
                    } else {
                        e.range
                    };
                    let c = project(circle.frame.origin);
                    let start = project(curve.eval(a)) - c;
                    let geom = Geom::Arc {
                        c,
                        r: circle.radius,
                        a0: start.y.atan2(start.x),
                        sweep: (b_end - a) * circle.frame.z.dot(frame.z).signum(),
                    };
                    if geom.closest(Vec2::ZERO).0 <= 1e-14 {
                        return Ok(PlanarContainment::OnBoundary);
                    }
                    segs.push(Seg {
                        geom,
                        names: Default::default(),
                    });
                }
                Some(curve) => {
                    let Some(ev) = exact_edge_distance(body, usage.edge, eidx, q, None)? else {
                        return Err(format!(
                            "face #{face_idx} boundary edge #{eidx} could not be evaluated"
                        ));
                    };
                    if ev.distance_mm <= 1e-14 {
                        return Ok(PlanarContainment::OnBoundary);
                    }
                    // When close to a non-analytic planar boundary (ellipse/spline),
                    // delegate to the exact kernel per-face solver so polygonal chord
                    // sagitta can never flip winding.
                    if ev.distance_mm < 1e-4 {
                        return Ok(PlanarContainment::DelegateKernel);
                    }
                    let (a, b_t) = if usage.reversed {
                        (e.range.1, e.range.0)
                    } else {
                        e.range
                    };
                    let chord_tol = (ev.distance_mm * 0.1).clamp(1e-9, 1e-3);
                    sample_planar_curve(curve, a, b_t, &project, chord_tol, 0, &mut segs)?;
                }
                None => {
                    return Err(format!(
                        "face #{face_idx} boundary edge #{eidx} is missing curve geometry"
                    ));
                }
            }
        }
        region.loops.push(Loop { segs });
    }
    Ok(if region.contains(Vec2::ZERO) {
        PlanarContainment::Inside
    } else {
        PlanarContainment::Outside
    })
}

/// Evaluate exact distance from `p` to a single trimmed face `face_id` using
/// `springrep::distance::Nearest::of(body, &Selection::face(face_id))` —
/// completely independent of all other faces in the B-rep, using exact
/// `face_domain` and deflection-bounded mesh-seeded Newton refinement.
fn exact_face_distance_kernel<'a>(
    body: &'a Brep,
    face_id: FaceId,
    face_idx: usize,
    p: Vec3,
) -> std::result::Result<(Nearest<'a>, f64, Vec3), String> {
    let nearest = Nearest::of(body, &Selection::face(face_id))
        .map_err(|e| format!("face #{face_idx} exact distance setup failed: {e}"))?;
    let closest = nearest
        .to(p)
        .map_err(|e| format!("face #{face_idx} exact distance solve failed: {e}"))?;
    if !closest.distance.is_finite() || !vec3_finite(closest.on_b) {
        return Err(format!(
            "face #{face_idx} exact distance returned non-finite result"
        ));
    }
    Ok((nearest, closest.distance, closest.on_b))
}

/// Find a verified strictly-interior witness point on `face_id` suitable for
/// `<feature>.near([...])`, maximizing clearance from boundary loops.
fn verified_interior_point(
    body: &Brep,
    face_id: FaceId,
    face_idx: usize,
    preferred: Option<Vec3>,
    nearest_opt: Option<&Nearest<'_>>,
    edge_indices: &BTreeMap<EdgeId, usize>,
) -> Option<[f64; 3]> {
    let min_clearance = 10.0 * springrep::tol::LINEAR;
    let is_planar = matches!(body.face(face_id).surface, Surface::Plane(_));

    let eval_cand = |cand: Vec3| -> Option<(bool, f64)> {
        if !vec3_finite(cand) {
            return None;
        }
        let bd = face_boundary_distance(body, face_id, cand, edge_indices, None, None)
            .ok()
            .flatten()
            .map_or(f64::INFINITY, |(d, _)| d);
        if bd <= min_clearance {
            return None;
        }
        let on_face = if is_planar {
            matches!(
                planar_point_in_face(body, face_id, face_idx, cand, edge_indices),
                Ok(PlanarContainment::Inside)
            )
        } else if let Some(nearest) = nearest_opt {
            nearest
                .to(cand)
                .is_ok_and(|c| c.distance.is_finite() && c.distance <= springrep::tol::LINEAR)
        } else {
            matches!(
                measure::face_at(body, cand),
                Some((hit, gap)) if hit == face_id && gap <= springrep::tol::LINEAR
            )
        };
        if !on_face {
            return None;
        }
        // Prefer points that also resolve uniquely via global `measure::face_at`
        // (matching `<feature>.near(...)` semantics).
        let unique_pick = matches!(
            measure::face_at(body, cand),
            Some((hit, gap)) if hit == face_id && gap <= springrep::tol::LINEAR
        );
        Some((unique_pick, bd))
    };

    if let Some(pref) = preferred
        && let Some((true, _)) = eval_cand(pref)
    {
        return Some(arr(pref));
    }

    let mut best: Option<(bool, f64, Vec3)> = None;
    let mut consider = |pt: Vec3| {
        if let Some((unique_pick, clear)) = eval_cand(pt)
            && best.is_none_or(|(bu, bc, _)| (unique_pick, clear) > (bu, bc))
        {
            best = Some((unique_pick, clear, pt));
        }
    };
    if let Some(pref) = preferred {
        consider(pref);
    }
    consider(measure::face_centroid(body, face_id));
    for &(sp, _) in &measure::face_samples(body, face_id, 5) {
        consider(sp);
    }
    best.map(|(_, _, pt)| arr(pt))
}

fn collect_face_names(body: &Brep, face_id: FaceId) -> (Vec<String>, Vec<String>) {
    let mut features = BTreeSet::new();
    let mut tags = BTreeSet::new();
    for n in &body.face(face_id).names {
        if !n.feature.is_empty() {
            features.insert(n.feature.clone());
            if !n.face.is_empty() {
                tags.insert(format!("{}.{}", n.feature, n.face));
            }
        }
    }
    (features.into_iter().collect(), tags.into_iter().collect())
}

/// Run an exact trimmed-entity distance query against a B-rep solid.
pub(crate) fn query_exact_distance(
    body: &Brep,
    point: [f64; 3],
    radius_mm: f64,
    kind: DistanceKind,
) -> DistanceQueryReport {
    let mut reasons = Vec::new();
    let make_indeterminate = |reasons: Vec<String>| DistanceQueryReport {
        status: QueryStatus::Indeterminate,
        reasons,
        point_mm: point,
        radius_mm,
        tie_tolerance_mm: EXACT_TIE_TOLERANCE_MM,
        kind,
        edges: Vec::new(),
        faces: Vec::new(),
        nearest_edge_distance_mm: None,
        nearest_edge_ids: Vec::new(),
        edge_tie: false,
        nearest_face_distance_mm: None,
        nearest_face_ids: Vec::new(),
        face_tie: false,
    };

    if !point.iter().all(|v| v.is_finite()) {
        return make_indeterminate(vec!["query point contains non-finite coordinates".into()]);
    }
    if !radius_mm.is_finite() || radius_mm < 0.0 {
        return make_indeterminate(vec![
            "query radius_mm must be finite and non-negative".into(),
        ]);
    }
    if body.face_count() == 0 {
        return make_indeterminate(vec!["B-rep solid contains no faces".into()]);
    }

    let p = vec3(point);
    // When caller requests exact zero radius, allow IEEE-754 machine roundoff
    // (~1e-14 mm) from trigonometric/Newton evaluation; for any positive radius
    // compare strictly against `radius_mm` with zero hidden tolerance inflation.
    let match_radius = if radius_mm == 0.0 {
        1e-14 * (1.0 + p.norm())
    } else {
        radius_mm
    };
    let face_indices: BTreeMap<FaceId, usize> =
        body.face_ids().enumerate().map(|(i, id)| (id, i)).collect();
    let edge_indices: BTreeMap<EdgeId, usize> =
        body.edge_ids().enumerate().map(|(i, id)| (id, i)).collect();
    let edge_cutoff = Some(match_radius + 1e-9);
    let mut edge_eval_cache = EdgeEvalCache::new(p, edge_cutoff);

    let mut edge_hits = Vec::new();
    if kind.include_edges() {
        for (edge_idx, eid) in body.edge_ids().enumerate() {
            let edge = body.edge(eid);
            let uses = body.edge_uses(eid);
            if edge.is_degenerate() || uses.is_empty() || is_seam_edge(body, eid) {
                continue;
            }
            let eval = match exact_edge_distance(body, eid, edge_idx, p, edge_cutoff) {
                Ok(ev) => {
                    edge_eval_cache.entries.insert(eid, ev);
                    ev
                }
                Err(reason) => {
                    reasons.push(reason);
                    continue;
                }
            };
            let Some(ev) = eval else {
                continue;
            };
            if ev.distance_mm > match_radius {
                continue;
            }
            let Some(curve) = edge.curve.as_ref() else {
                reasons.push(format!("edge #{edge_idx} is missing curve geometry"));
                continue;
            };
            let (a, b_end) = edge.range;
            let (t_lo, t_hi) = (a.min(b_end), a.max(b_end));
            let mid = curve.eval(0.5 * (t_lo + t_hi));
            let start = body.vertex(edge.start).point;
            let end = body.vertex(edge.end).point;
            if !vec3_finite(mid) || !vec3_finite(start) || !vec3_finite(end) {
                reasons.push(format!(
                    "edge #{edge_idx} has non-finite endpoint or midpoint"
                ));
                continue;
            }
            let mut adj: Vec<usize> = uses
                .iter()
                .filter_map(|&co| face_indices.get(&body.coedge_face(co)).copied())
                .collect();
            adj.sort_unstable();
            adj.dedup();
            edge_hits.push(EdgeDistanceHit {
                edge_id: edge_idx,
                distance_mm: clean_zero(ev.distance_mm),
                closest_point_mm: arr(ev.closest_point),
                parameter: clean_zero(ev.parameter),
                midpoint_mm: arr(mid),
                start_mm: arr(start),
                end_mm: arr(end),
                curve_kind: curve_kind_name(curve),
                sharp: is_sharp_edge(body, eid, mid),
                selectable: uses.len() == 2 && adj.len() == 2,
                adjacent_face_ids: adj,
            });
        }
    }

    let mut face_hits = Vec::new();
    if kind.include_faces() {
        for (face_idx, fid) in body.face_ids().enumerate() {
            let face = body.face(fid);
            if face.loops.is_empty() {
                reasons.push(format!("face #{face_idx} has no boundary loops"));
                continue;
            }
            let lb = match surface_lower_bound(&face.surface, face_idx, p) {
                Ok(lb) => lb,
                Err(reason) => {
                    reasons.push(reason);
                    continue;
                }
            };
            if lb.is_some_and(|d| d > match_radius + 1e-12) {
                continue;
            }

            // Exact minimum distance to trimmed geometric boundary loops (excluding interior UV seams).
            let boundary_hit = match face_boundary_distance(
                body,
                fid,
                p,
                &edge_indices,
                edge_cutoff,
                Some(&mut edge_eval_cache),
            ) {
                Ok(hit) => hit,
                Err(reason) => {
                    reasons.push(format!("face #{face_idx}: {reason}"));
                    continue;
                }
            };

            let mut kernel_nearest: Option<Nearest<'_>> = None;
            let chosen: Option<(f64, Vec3, [f64; 2], bool)> = match &face.surface {
                Surface::Plane(pl) => {
                    let u = (p - pl.frame.origin).dot(pl.frame.x);
                    let v = (p - pl.frame.origin).dot(pl.frame.y);
                    let q = pl.frame.origin + pl.frame.x * u + pl.frame.y * v;
                    let d_proj = q.dist(p);
                    if !u.is_finite() || !v.is_finite() || !vec3_finite(q) || !d_proj.is_finite() {
                        reasons.push(format!(
                            "face #{face_idx} plane projection produced non-finite value"
                        ));
                        continue;
                    }
                    let uvi = [clean_zero(u), clean_zero(v)];
                    match planar_point_in_face(body, fid, face_idx, q, &edge_indices) {
                        Ok(PlanarContainment::Inside) => match boundary_hit {
                            Some((db, qb)) if db < d_proj - 1e-12 => {
                                Some((db, qb, project_surface_point(body, fid, qb), true))
                            }
                            Some((db, _)) if db <= d_proj + 1e-12 => {
                                Some((d_proj.min(db), q, uvi, true))
                            }
                            _ => Some((d_proj, q, uvi, false)),
                        },
                        Ok(PlanarContainment::OnBoundary) => {
                            // `q` itself lies on the closed boundary of the face; retain the
                            // smaller of `d_proj` and `boundary_hit` so `radius = 0` or tight
                            // `10*eps` queries never lose a true boundary point.
                            match boundary_hit {
                                Some((db, qb)) if db < d_proj => {
                                    Some((db, qb, project_surface_point(body, fid, qb), true))
                                }
                                _ => Some((d_proj, q, uvi, true)),
                            }
                        }
                        Ok(PlanarContainment::Outside) => boundary_hit
                            .map(|(db, qb)| (db, qb, project_surface_point(body, fid, qb), true)),
                        Ok(PlanarContainment::DelegateKernel) => {
                            let (nearest, kd, kq) =
                                match exact_face_distance_kernel(body, fid, face_idx, p) {
                                    Ok(res) => res,
                                    Err(reason) => {
                                        reasons.push(reason);
                                        continue;
                                    }
                                };
                            kernel_nearest = Some(nearest);
                            let on_bd = boundary_hit.is_some_and(|(db, _)| db <= kd + 1e-9);
                            let uv = project_surface_point(body, fid, kq);
                            Some((kd, kq, uv, on_bd))
                        }
                        Err(reason) => {
                            reasons.push(reason);
                            continue;
                        }
                    }
                }
                _ => {
                    // For all non-planar faces (Cylinder, Cone, Sphere, Torus,
                    // Nurbs, Extrusion, Revolution, Ruled), evaluate the face's
                    // own exact trimmed domain via `springrep::distance::Nearest::of`
                    // independently of every other face in the B-rep.
                    let (nearest, kd, kq) = match exact_face_distance_kernel(body, fid, face_idx, p)
                    {
                        Ok(res) => res,
                        Err(reason) => {
                            reasons.push(reason);
                            continue;
                        }
                    };
                    kernel_nearest = Some(nearest);
                    let on_bd = boundary_hit.is_some_and(|(db, _)| db <= kd + 1e-9)
                        || face_boundary_distance(body, fid, kq, &edge_indices, Some(1e-9), None)
                            .ok()
                            .flatten()
                            .is_some_and(|(d, _)| d <= 1e-9);
                    let uv = project_surface_point(body, fid, kq);
                    Some((kd, kq, uv, on_bd))
                }
            };

            let Some((dist, closest, uv, on_boundary)) = chosen else {
                continue;
            };
            if dist > match_radius {
                continue;
            }

            let interior_point_mm = verified_interior_point(
                body,
                fid,
                face_idx,
                (!on_boundary).then_some(closest),
                kernel_nearest.as_ref(),
                &edge_indices,
            );
            let (feature_names, face_tags) = collect_face_names(body, fid);
            face_hits.push(FaceDistanceHit {
                face_id: face_idx,
                distance_mm: clean_zero(dist),
                closest_point_mm: arr(closest),
                uv,
                interior_point_mm,
                on_boundary,
                surface_kind: surface_kind_name(&face.surface),
                feature_names,
                face_tags,
            });
        }
    }

    edge_hits.sort_by(|a, b| {
        a.distance_mm
            .total_cmp(&b.distance_mm)
            .then_with(|| a.edge_id.cmp(&b.edge_id))
    });
    face_hits.sort_by(|a, b| {
        a.distance_mm
            .total_cmp(&b.distance_mm)
            .then_with(|| a.face_id.cmp(&b.face_id))
    });

    let nearest_edge_distance_mm = edge_hits.first().map(|h| h.distance_mm);
    let nearest_edge_ids: Vec<usize> = match nearest_edge_distance_mm {
        Some(min_d) => edge_hits
            .iter()
            .filter(|h| h.distance_mm <= min_d + EXACT_TIE_TOLERANCE_MM)
            .map(|h| h.edge_id)
            .collect(),
        None => Vec::new(),
    };
    let nearest_face_distance_mm = face_hits.first().map(|h| h.distance_mm);
    let nearest_face_ids: Vec<usize> = match nearest_face_distance_mm {
        Some(min_d) => face_hits
            .iter()
            .filter(|h| h.distance_mm <= min_d + EXACT_TIE_TOLERANCE_MM)
            .map(|h| h.face_id)
            .collect(),
        None => Vec::new(),
    };

    let status = if reasons.is_empty() {
        QueryStatus::Complete
    } else {
        QueryStatus::Indeterminate
    };

    DistanceQueryReport {
        status,
        reasons,
        point_mm: point,
        radius_mm: clean_zero(radius_mm),
        tie_tolerance_mm: EXACT_TIE_TOLERANCE_MM,
        kind,
        edges: edge_hits,
        faces: face_hits,
        nearest_edge_distance_mm,
        edge_tie: nearest_edge_ids.len() > 1,
        nearest_edge_ids,
        nearest_face_distance_mm,
        face_tie: nearest_face_ids.len() > 1,
        nearest_face_ids,
    }
}
