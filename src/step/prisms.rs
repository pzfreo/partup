//! Exact 2D planar-Boolean recovery for parallel-axis spline prism differences.
//!
//! When two parallel-axis extrusions with cubic B-spline walls meet at a very
//! small angle (e.g. `1e-6` rad), 3D B-rep subtraction can either reject a
//! valid transverse corner as self-intersecting (#169) or silently drop thin
//! remaining regions in the overlap band (#168). Solving the cross-section
//! difference `P_a \ P_b` directly in the perpendicular plane and sewing the
//! stepped walls and caps preserves exact curves, vertices, and face names.

use super::*;
use springrep::{
    geom::{BSpline, Curve, NurbsSurface, Surface},
    math::{Vec2, Vec3},
    sew::{Piece, Span},
    tol::LINEAR,
    topo::{Brep, FaceName},
};
use std::collections::{BTreeMap, BTreeSet};

const TANGENT_EPS: f64 = 1e-9;
const POINT_SNAP: f64 = 1e-7;
const PARAM_EPS: f64 = 1e-9;

#[derive(Clone)]
enum Seg2D {
    Line(Vec2, Vec2),
    Spline(BSpline),
}

impl Seg2D {
    fn start(&self) -> Vec2 {
        match self {
            Self::Line(a, _) => *a,
            Self::Spline(s) => to_2d(s.eval(s.domain().0)),
        }
    }

    fn end(&self) -> Vec2 {
        match self {
            Self::Line(_, b) => *b,
            Self::Spline(s) => to_2d(s.eval(s.domain().1)),
        }
    }

    fn domain(&self) -> (f64, f64) {
        match self {
            Self::Line(..) => (0., 1.),
            Self::Spline(s) => s.domain(),
        }
    }

    fn eval(&self, t: f64) -> Vec2 {
        match self {
            Self::Line(a, b) => *a + (*b - *a) * t,
            Self::Spline(s) => to_2d(s.eval(t)),
        }
    }

    fn tangent(&self, t: f64) -> Vec2 {
        match self {
            Self::Line(a, b) => *b - *a,
            Self::Spline(s) => to_2d(s.eval_ders(t, 1)[1]),
        }
    }

    fn midpoint(&self) -> Vec2 {
        let (t0, t1) = self.domain();
        self.eval(0.5 * (t0 + t1))
    }

    fn reversed(&self) -> Option<Self> {
        match self {
            Self::Line(a, b) => Some(Self::Line(*b, *a)),
            Self::Spline(s) => Some(Self::Spline(reverse_bspline(s)?)),
        }
    }

    fn subsegment(
        &self,
        t0: f64,
        t1: f64,
        snap_start: Option<Vec2>,
        snap_end: Option<Vec2>,
    ) -> Option<Self> {
        match self {
            Self::Line(a, b) => {
                let p0 = snap_start.unwrap_or(*a + (*b - *a) * t0);
                let p1 = snap_end.unwrap_or(*a + (*b - *a) * t1);
                if p0.dist(p1) <= LINEAR * 0.1 {
                    return None;
                }
                Some(Self::Line(p0, p1))
            }
            Self::Spline(s) => {
                let mut sub = trim_cubic_bspline(s, t0, t1)?;
                if snap_start.is_some() || snap_end.is_some() {
                    let mut poles = sub.control_points().to_vec();
                    if let Some(p0) = snap_start {
                        poles[0] = Vec3::new(p0.x, p0.y, 0.);
                    }
                    if let Some(p1) = snap_end {
                        *poles.last_mut().unwrap() = Vec3::new(p1.x, p1.y, 0.);
                    }
                    sub = BSpline::new(3, sub.knots().to_vec(), poles).ok()?;
                }
                if sub.eval(sub.domain().0).dist(sub.eval(sub.domain().1)) <= LINEAR * 0.1
                    && (sub.domain().1 - sub.domain().0) <= 1e-12
                {
                    return None;
                }
                Some(Self::Spline(sub))
            }
        }
    }

    fn bezier_spans(&self) -> Option<Vec<(f64, f64, [Vec2; 4])>> {
        match self {
            Self::Line(a, b) => {
                let d = *b - *a;
                Some(vec![(0., 1., [*a, *a + d / 3., *a + d * (2. / 3.), *b])])
            }
            Self::Spline(s) => {
                let mut out = Vec::new();
                let ks = s.knots();
                let (d0, d1) = s.domain();
                let eps = 1e-12 * (d1 - d0).max(1.);
                for pair in ks.windows(2) {
                    if pair[1] <= pair[0] + eps || pair[1] <= d0 + eps || pair[0] >= d1 - eps {
                        continue;
                    }
                    let lo = pair[0].max(d0);
                    let hi = pair[1].min(d1);
                    let span = trim_cubic_bspline(s, lo, hi)?;
                    if span.control_points().len() != 4 {
                        return None;
                    }
                    let p = span.control_points();
                    out.push((lo, hi, [to_2d(p[0]), to_2d(p[1]), to_2d(p[2]), to_2d(p[3])]));
                }
                if out.is_empty() {
                    return None;
                }
                Some(out)
            }
        }
    }
}

#[derive(Clone)]
struct LabeledSeg {
    seg: Seg2D,
    names: BTreeSet<FaceName>,
}

struct Basis {
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    axis: Vec3,
}

impl Basis {
    fn from_axis(origin: Vec3, axis: Vec3) -> Option<Self> {
        let axis = axis.unit()?;
        let seed = if axis.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        let u = (seed - axis * seed.dot(axis)).unit()?;
        let v = axis.cross(u).unit()?;
        Some(Self { origin, u, v, axis })
    }

    fn to_2d(&self, p: Vec3) -> Vec2 {
        let d = p - self.origin;
        Vec2::new(d.dot(self.u), d.dot(self.v))
    }

    fn to_3d(&self, p: Vec2, w: f64) -> Vec3 {
        self.origin + self.u * p.x + self.v * p.y + self.axis * w
    }
}

struct Prism2D {
    z0: f64,
    z1: f64,
    bottom_names: BTreeSet<FaceName>,
    top_names: BTreeSet<FaceName>,
    segs: Vec<LabeledSeg>,
    has_spline: bool,
}

fn to_2d(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.y)
}

fn cross2(a: Vec2, b: Vec2) -> f64 {
    a.x * b.y - a.y * b.x
}

fn bezier_eval(p: &[Vec2; 4], t: f64) -> Vec2 {
    let s = 1. - t;
    p[0] * (s * s * s) + p[1] * (3. * s * s * t) + p[2] * (3. * s * t * t) + p[3] * (t * t * t)
}

fn bezier_d1(p: &[Vec2; 4], t: f64) -> Vec2 {
    let s = 1. - t;
    (p[1] - p[0]) * (3. * s * s) + (p[2] - p[1]) * (6. * s * t) + (p[3] - p[2]) * (3. * t * t)
}

pub(super) fn bezier_split(p: &[Vec2; 4]) -> ([Vec2; 4], [Vec2; 4]) {
    let m01 = (p[0] + p[1]) * 0.5;
    let m12 = (p[1] + p[2]) * 0.5;
    let m23 = (p[2] + p[3]) * 0.5;
    let m012 = (m01 + m12) * 0.5;
    let m123 = (m12 + m23) * 0.5;
    let mid = (m012 + m123) * 0.5;
    ([p[0], m01, m012, mid], [mid, m123, m23, p[3]])
}

fn bezier_bbox(p: &[Vec2; 4]) -> (Vec2, Vec2) {
    let mut lo = p[0];
    let mut hi = p[0];
    for &q in &p[1..] {
        lo = Vec2::new(lo.x.min(q.x), lo.y.min(q.y));
        hi = Vec2::new(hi.x.max(q.x), hi.y.max(q.y));
    }
    (lo, hi)
}

fn boxes_overlap(a: (Vec2, Vec2), b: (Vec2, Vec2), pad: f64) -> bool {
    a.0.x - pad <= b.1.x && a.1.x + pad >= b.0.x && a.0.y - pad <= b.1.y && a.1.y + pad >= b.0.y
}

fn bezier_tangent_flat(p: &[Vec2; 4]) -> bool {
    let d0 = p[1] - p[0];
    let d1 = p[2] - p[1];
    let d2 = p[3] - p[2];
    let ds: Vec<Vec2> = [d0, d1, d2]
        .into_iter()
        .filter(|d| d.norm() > 1e-12)
        .map(|d| d / d.norm())
        .collect();
    if ds.len() < 2 {
        return true;
    }
    // cos(15 deg) ≈ 0.9659
    for i in 0..ds.len() {
        for j in i + 1..ds.len() {
            if ds[i].dot(ds[j]) < 0.966 {
                return false;
            }
        }
    }
    true
}

/// Insert interior knot `t` into a clamped cubic B-spline until its multiplicity is at least 3.
fn insert_cubic_knot_to_3(knots: &mut Vec<f64>, poles: &mut Vec<Vec3>, t: f64) -> Option<usize> {
    const P: usize = 3;
    let n = poles.len();
    if knots.len() != n + P + 1 || n < 4 {
        return None;
    }
    let d0 = knots[P];
    let d1 = knots[n];
    let eps = 1e-12 * (d1 - d0).max(1.);
    if !(t > d0 + eps && t < d1 - eps) {
        return None;
    }
    let mut k = (P..n).rfind(|&i| knots[i] <= t + eps)?;
    // Snap to an existing interior knot (strictly below `n`) and advance to its last copy.
    let t_use = if (knots[k] - t).abs() <= eps {
        knots[k]
    } else if k + 1 < n && (knots[k + 1] - t).abs() <= eps {
        k += 1;
        knots[k]
    } else {
        t
    };
    while k + 1 < n && (knots[k + 1] - t_use).abs() <= eps {
        k += 1;
    }
    let mut s = 0usize;
    let mut idx = k;
    while idx >= P && (knots[idx] - t_use).abs() <= eps {
        s += 1;
        if idx == 0 {
            break;
        }
        idx -= 1;
    }
    while s < P {
        let mut next_poles = Vec::with_capacity(poles.len() + 1);
        next_poles.extend_from_slice(&poles[..=k - P]);
        for i in (k - P + 1)..=(k - s) {
            let denom = knots[i + P] - knots[i];
            if denom <= 0. || !denom.is_finite() {
                return None;
            }
            let alpha = ((t_use - knots[i]) / denom).clamp(0., 1.);
            next_poles.push(poles[i - 1] * (1. - alpha) + poles[i] * alpha);
        }
        for i in (k - s + 1)..=poles.len() {
            next_poles.push(poles[i - 1]);
        }
        knots.insert(k + 1, t_use);
        *poles = next_poles;
        k += 1;
        s += 1;
    }
    // Return first index of the interior knot `t_use`.
    let first = (P..knots.len() - P).find(|&i| (knots[i] - t_use).abs() <= eps)?;
    Some(first)
}

/// Extract an exact clamped cubic B-spline restricted to `[t0, t1] ⊆ curve.domain()`.
pub(super) fn trim_cubic_bspline(curve: &BSpline, t0: f64, t1: f64) -> Option<BSpline> {
    if curve.degree() != 3 || !t0.is_finite() || !t1.is_finite() || t1 <= t0 {
        return None;
    }
    let (d0, d1) = curve.domain();
    let eps = 1e-12 * (d1 - d0).max(1.);
    let t0 = t0.clamp(d0, d1);
    let t1 = t1.clamp(d0, d1);
    if t1 - t0 <= eps {
        return None;
    }
    let mut knots = curve.knots().to_vec();
    let mut poles = curve.control_points().to_vec();
    if t0 > d0 + eps {
        let ia = insert_cubic_knot_to_3(&mut knots, &mut poles, t0)?;
        if ia == 0 || ia > poles.len() {
            return None;
        }
        let u_start = knots[ia];
        poles = poles[ia - 1..].to_vec();
        let mut next_k = Vec::with_capacity(knots.len() - ia + 1);
        next_k.push(u_start);
        next_k.extend_from_slice(&knots[ia..]);
        knots = next_k;
    }
    if t1 < d1 - eps {
        let ib = insert_cubic_knot_to_3(&mut knots, &mut poles, t1)?;
        if ib < 4 || ib > poles.len() || ib + 3 > knots.len() {
            return None;
        }
        let u_end = knots[ib];
        poles.truncate(ib);
        knots.truncate(ib + 3);
        knots.push(u_end);
    }
    if knots.len() != poles.len() + 4 {
        return None;
    }
    BSpline::new(3, knots, poles).ok()
}

fn reverse_bspline(curve: &BSpline) -> Option<BSpline> {
    let (d0, d1) = curve.domain();
    let poles: Vec<Vec3> = curve.control_points().iter().rev().copied().collect();
    let knots: Vec<f64> = curve.knots().iter().rev().map(|&k| d0 + d1 - k).collect();
    BSpline::new(curve.degree(), knots, poles).ok()
}

fn find_prism_axis(b: &Brep) -> Option<Vec3> {
    // Prefer a planar cap named "start" or "end".
    for id in b.face_ids() {
        let f = b.face(id);
        if let Surface::Plane(p) = &f.surface
            && f.names
                .iter()
                .any(|n| matches!(n.face.as_str(), "start" | "end"))
        {
            return p.frame.z.unit();
        }
    }
    // Fallback: ruling direction of any extrusion wall.
    for id in b.face_ids() {
        if let Surface::Extrusion(ext) = &b.face(id).surface {
            return ext.dir.unit();
        }
    }
    None
}

fn has_curved_wall(b: &Brep) -> bool {
    b.face_ids().any(|id| {
        matches!(
            b.face(id).surface,
            Surface::Extrusion(_) | Surface::Nurbs(_)
        )
    })
}

fn extract_prism(b: &Brep, basis: &Basis) -> Option<Prism2D> {
    if b.solid_ids().count() != 1 {
        return None;
    }
    let mut bottom: Option<(f64, springrep::topo::FaceId)> = None;
    let mut top: Option<(f64, springrep::topo::FaceId)> = None;
    let mut has_spline = false;

    for id in b.face_ids() {
        let f = b.face(id);
        match &f.surface {
            Surface::Plane(p) => {
                let n = util::plane_normal(f, p);
                let dot = n.dot(basis.axis);
                if dot.abs() >= 1. - 1e-10 {
                    if f.loops.len() != 1 {
                        return None;
                    }
                    let z = (p.frame.origin - basis.origin).dot(basis.axis);
                    if dot < 0. {
                        if bottom.is_some() {
                            return None;
                        }
                        bottom = Some((z, id));
                    } else {
                        if top.is_some() {
                            return None;
                        }
                        top = Some((z, id));
                    }
                } else if dot.abs() > 1e-10 {
                    return None;
                }
            }
            Surface::Extrusion(ext) => {
                let d = ext.dir.unit()?;
                if d.dot(basis.axis).abs() < 1. - 1e-10 {
                    return None;
                }
                match &ext.curve {
                    Curve::BSpline(s) if s.degree() == 3 => has_spline = true,
                    Curve::Nurbs(nc) if nc.degree() == 3 && nc.weights().is_none() => {
                        has_spline = true;
                    }
                    Curve::Line(_) => {}
                    _ => return None,
                }
            }
            Surface::Nurbs(ns) => {
                if ns.degrees() != (3, 1)
                    || ns.weights().is_some()
                    || ns.knots().1.len() != 4
                    || !ns.control_points().len().is_multiple_of(2)
                {
                    return None;
                }
                for pair in ns.control_points().as_chunks::<2>().0 {
                    let a2 = basis.to_2d(pair[0]);
                    let b2 = basis.to_2d(pair[1]);
                    if a2.dist(b2) > LINEAR {
                        return None;
                    }
                }
                has_spline = true;
            }
            _ => return None,
        }
    }

    let (z0, bottom_id) = bottom?;
    let (z1, top_id) = top?;
    if z1 - z0 <= LINEAR {
        return None;
    }

    let coedges = &b.lp(b.face(top_id).loops[0]).coedges;
    let mut segs = Vec::with_capacity(coedges.len());
    for &cid in coedges {
        let ce = b.coedge(cid);
        let partner = b.partner(cid)?;
        let wall_id = b.coedge_face(partner);
        let names = b.face(wall_id).names.clone();
        let edge = b.edge(ce.edge);
        let p_start = basis.to_2d(b.vertex(b.coedge_start(cid)).point);
        let p_end = basis.to_2d(b.vertex(b.coedge_end(cid)).point);
        let seg = match edge.curve.as_ref()? {
            Curve::Line(_) => Seg2D::Line(p_start, p_end),
            Curve::BSpline(s) if s.degree() == 3 => {
                let poles_2d: Vec<Vec3> = s
                    .control_points()
                    .iter()
                    .map(|&p| {
                        let q = basis.to_2d(p);
                        Vec3::new(q.x, q.y, 0.)
                    })
                    .collect();
                let flat = BSpline::new(3, s.knots().to_vec(), poles_2d).ok()?;
                let trimmed = trim_cubic_bspline(&flat, edge.range.0, edge.range.1)?;
                let oriented = if !ce.reversed {
                    trimmed
                } else {
                    reverse_bspline(&trimmed)?
                };
                if to_2d(oriented.eval(oriented.domain().0)).dist(p_start) > 10. * LINEAR
                    || to_2d(oriented.eval(oriented.domain().1)).dist(p_end) > 10. * LINEAR
                {
                    return None;
                }
                Seg2D::Spline(oriented)
            }
            Curve::Nurbs(nc) if nc.degree() == 3 && nc.weights().is_none() => {
                let poles_2d: Vec<Vec3> = nc
                    .control_points()
                    .iter()
                    .map(|&p| {
                        let q = basis.to_2d(p);
                        Vec3::new(q.x, q.y, 0.)
                    })
                    .collect();
                let flat = BSpline::new(3, nc.knots().to_vec(), poles_2d).ok()?;
                let trimmed = trim_cubic_bspline(&flat, edge.range.0, edge.range.1)?;
                let oriented = if !ce.reversed {
                    trimmed
                } else {
                    reverse_bspline(&trimmed)?
                };
                if to_2d(oriented.eval(oriented.domain().0)).dist(p_start) > 10. * LINEAR
                    || to_2d(oriented.eval(oriented.domain().1)).dist(p_end) > 10. * LINEAR
                {
                    return None;
                }
                Seg2D::Spline(oriented)
            }
            _ => return None,
        };
        segs.push(LabeledSeg { seg, names });
    }
    if segs.len() < 2 || b.face_ids().count() != segs.len() + 2 {
        return None;
    }
    // Verify CCW orientation via signed area; reverse if CW.
    let area = loop_signed_area(&segs)?;
    if !area.is_finite() || area.abs() <= LINEAR * LINEAR {
        return None;
    }
    if area < 0. {
        segs.reverse();
        for s in &mut segs {
            s.seg = s.seg.reversed()?;
        }
    }
    Some(Prism2D {
        z0,
        z1,
        bottom_names: b.face(bottom_id).names.clone(),
        top_names: b.face(top_id).names.clone(),
        segs,
        has_spline,
    })
}

fn seg_signed_area(seg: &Seg2D) -> Option<f64> {
    match seg {
        Seg2D::Line(a, b) => Some(cross2(*a, *b) * 0.5),
        Seg2D::Spline(_) => {
            let mut sum = 0.;
            for (_, _, [p0, p1, p2, p3]) in seg.bezier_spans()? {
                // Exact Green's theorem integral ½ ∫₀¹ (x y' - y x') dt for a cubic Bézier.
                sum += (6. * cross2(p0, p1)
                    + 3. * cross2(p0, p2)
                    + cross2(p0, p3)
                    + 3. * cross2(p1, p2)
                    + 3. * cross2(p1, p3)
                    + 6. * cross2(p2, p3))
                    / 20.;
            }
            Some(sum)
        }
    }
}

fn loop_signed_area(segs: &[LabeledSeg]) -> Option<f64> {
    let mut sum = 0.;
    for s in segs {
        sum += seg_signed_area(&s.seg)?;
    }
    Some(sum)
}

fn wall_loop_signed_area(edges: &[WallEdge]) -> Option<f64> {
    let mut sum = 0.;
    for e in edges {
        sum += seg_signed_area(&e.seg)?;
    }
    Some(sum)
}

/// Find real roots in `[0, 1]` of scalar cubic Bezier `c[0..4]`.
fn scalar_cubic_roots(c: [f64; 4]) -> Vec<f64> {
    fn rec(c: [f64; 4], t0: f64, t1: f64, depth: usize, orig: &[f64; 4], out: &mut Vec<f64>) {
        let lo = c[0].min(c[1]).min(c[2]).min(c[3]);
        let hi = c[0].max(c[1]).max(c[2]).max(c[3]);
        if lo > 1e-12 || hi < -1e-12 {
            return;
        }
        if depth >= 16 || (t1 - t0) < 1e-6 {
            let mut t = 0.5 * (t0 + t1);
            for _ in 0..16 {
                let s = 1. - t;
                let f = orig[0] * s * s * s
                    + orig[1] * 3. * s * s * t
                    + orig[2] * 3. * s * t * t
                    + orig[3] * t * t * t;
                let df = (orig[1] - orig[0]) * 3. * s * s
                    + (orig[2] - orig[1]) * 6. * s * t
                    + (orig[3] - orig[2]) * 3. * t * t;
                if f.abs() < 1e-14 {
                    break;
                }
                if df.abs() < 1e-18 {
                    break;
                }
                t -= f / df;
            }
            if (-1e-8..=1. + 1e-8).contains(&t) {
                let tc = t.clamp(0., 1.);
                let s = 1. - tc;
                let f = orig[0] * s * s * s
                    + orig[1] * 3. * s * s * tc
                    + orig[2] * 3. * s * tc * tc
                    + orig[3] * tc * tc * tc;
                if f.abs() <= 1e-9 && !out.iter().any(|&r| (r - tc).abs() < 1e-7) {
                    out.push(tc);
                }
            }
            return;
        }
        let m01 = 0.5 * (c[0] + c[1]);
        let m12 = 0.5 * (c[1] + c[2]);
        let m23 = 0.5 * (c[2] + c[3]);
        let m012 = 0.5 * (m01 + m12);
        let m123 = 0.5 * (m12 + m23);
        let mid = 0.5 * (m012 + m123);
        let tm = 0.5 * (t0 + t1);
        rec([c[0], m01, m012, mid], t0, tm, depth + 1, orig, out);
        rec([mid, m123, m23, c[3]], tm, t1, depth + 1, orig, out);
    }
    let mut out = Vec::new();
    rec(c, 0., 1., 0, &c, &mut out);
    out.sort_by(f64::total_cmp);
    out
}

fn line_line_intersections(a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2) -> Vec<(f64, f64, Vec2)> {
    let da = a1 - a0;
    let db = b1 - b0;
    let na = da.norm();
    let nb = db.norm();
    if na <= 1e-12 || nb <= 1e-12 {
        return vec![];
    }
    let det = cross2(da, db);
    if det.abs() <= TANGENT_EPS * na * nb {
        return vec![];
    }
    let diff = b0 - a0;
    let u = cross2(diff, db) / det;
    let v = cross2(diff, da) / det;
    if (-PARAM_EPS..=1. + PARAM_EPS).contains(&u) && (-PARAM_EPS..=1. + PARAM_EPS).contains(&v) {
        let uc = u.clamp(0., 1.);
        let vc = v.clamp(0., 1.);
        let pa = a0 + da * uc;
        let pb = b0 + db * vc;
        if pa.dist(pb) > 1e-8 {
            return vec![];
        }
        vec![(uc, vc, (pa + pb) * 0.5)]
    } else {
        vec![]
    }
}

fn line_bezier_intersections(a0: Vec2, a1: Vec2, bez: &[Vec2; 4]) -> Vec<(f64, f64, Vec2)> {
    let da = a1 - a0;
    let na2 = da.dot(da);
    if na2 <= 1e-24 {
        return vec![];
    }
    let na = na2.sqrt();
    let n = Vec2::new(-da.y / na, da.x / na);
    let c = [
        (bez[0] - a0).dot(n),
        (bez[1] - a0).dot(n),
        (bez[2] - a0).dot(n),
        (bez[3] - a0).dot(n),
    ];
    let mut out = Vec::new();
    for v in scalar_cubic_roots(c) {
        let q = bezier_eval(bez, v);
        let u = (q - a0).dot(da) / na2;
        if (-PARAM_EPS..=1. + PARAM_EPS).contains(&u) {
            let tan_b = bezier_d1(bez, v);
            let nb = tan_b.norm();
            if nb > 1e-12 && cross2(da / na, tan_b / nb).abs() > TANGENT_EPS {
                let uc = u.clamp(0., 1.);
                let p = (a0 + da * uc + q) * 0.5;
                if (a0 + da * uc).dist(q) <= 1e-8 {
                    out.push((uc, v, p));
                }
            }
        }
    }
    out
}

fn refine_1d_closest(bez: &[Vec2; 4], target: Vec2, mut t: f64) -> f64 {
    for _ in 0..8 {
        let q = bezier_eval(bez, t);
        let dq = bezier_d1(bez, t);
        let denom = dq.dot(dq);
        if denom <= 1e-24 {
            break;
        }
        let step = (q - target).dot(dq) / denom;
        let nt = (t - step).clamp(0., 1.);
        if (nt - t).abs() <= 1e-14 {
            t = nt;
            break;
        }
        t = nt;
    }
    t
}

fn newton_bezier_bezier(
    a: &[Vec2; 4],
    b: &[Vec2; 4],
    mut u: f64,
    mut v: f64,
) -> Option<(f64, f64, Vec2)> {
    for _ in 0..24 {
        let fa = bezier_eval(a, u);
        let fb = bezier_eval(b, v);
        let f = fa - fb;
        let res = f.norm();
        let da = bezier_d1(a, u);
        let db = bezier_d1(b, v);
        // Solve da * du - db * dv = -f  =>  da * du + (-db) * dv = -f
        let det = cross2(da, -db);
        if !det.is_finite() || det.abs() <= 1e-20 {
            if res <= 1e-13 {
                break;
            }
            return None;
        }
        let du = cross2(-f, -db) / det;
        let dv = cross2(da, -f) / det;
        if !du.is_finite() || !dv.is_finite() {
            return None;
        }
        if res <= 1e-13 && du.abs() <= 1e-12 && dv.abs() <= 1e-12 {
            break;
        }
        // Damped step so we stay inside the basin of convergence.
        let mut step = 1.0;
        let mut improved = false;
        for _ in 0..8 {
            let nu = u + step * du;
            let nv = v + step * dv;
            if (-0.1..=1.1).contains(&nu) && (-0.1..=1.1).contains(&nv) {
                let nres = (bezier_eval(a, nu) - bezier_eval(b, nv)).norm();
                if nres < res
                    || (nres <= 1e-13 && (nu - u).abs() <= 1e-12 && (nv - v).abs() <= 1e-12)
                {
                    u = nu;
                    v = nv;
                    improved = true;
                    break;
                }
            }
            step *= 0.5;
        }
        if !improved {
            break;
        }
    }
    if !(-1e-7..=1. + 1e-7).contains(&u) || !(-1e-7..=1. + 1e-7).contains(&v) {
        return None;
    }
    let mut uc = u.clamp(0., 1.);
    let mut vc = v.clamp(0., 1.);
    if uc != u {
        vc = refine_1d_closest(b, bezier_eval(a, uc), vc);
    } else if vc != v {
        uc = refine_1d_closest(a, bezier_eval(b, vc), uc);
    }
    let pa = bezier_eval(a, uc);
    let pb = bezier_eval(b, vc);
    if pa.dist(pb) > 1e-8 {
        return None;
    }
    let ta = bezier_d1(a, uc);
    let tb = bezier_d1(b, vc);
    let na = ta.norm();
    let nb = tb.norm();
    if na <= 1e-12 || nb <= 1e-12 || cross2(ta / na, tb / nb).abs() <= TANGENT_EPS {
        return None;
    }
    Some((uc, vc, (pa + pb) * 0.5))
}

fn bezier_bezier_intersections(a: &[Vec2; 4], b: &[Vec2; 4]) -> Option<Vec<(f64, f64, Vec2)>> {
    struct Ctx<'a> {
        orig_a: &'a [Vec2; 4],
        orig_b: &'a [Vec2; 4],
        nodes: usize,
        out: Vec<(f64, f64, Vec2)>,
    }
    impl Ctx<'_> {
        fn push_seed(&mut self, u: f64, v: f64) {
            if let Some((ur, vr, p)) = newton_bezier_bezier(self.orig_a, self.orig_b, u, v)
                && !self.out.iter().any(|&(ou, ov, op)| {
                    ((ou - ur).abs() < 1e-7 && (ov - vr).abs() < 1e-7) || op.dist(p) < 1e-7
                })
            {
                self.out.push((ur, vr, p));
            }
        }
        fn visit(
            &mut self,
            sa: [Vec2; 4],
            ua: (f64, f64),
            sb: [Vec2; 4],
            vb: (f64, f64),
            depth: usize,
        ) -> bool {
            let (ua0, ua1) = ua;
            let (vb0, vb1) = vb;
            self.nodes += 1;
            if self.nodes > 80_000 {
                return false;
            }
            let ba = bezier_bbox(&sa);
            let bb = bezier_bbox(&sb);
            if !boxes_overlap(ba, bb, 1e-10) {
                return true;
            }
            let both_small = (ua1 - ua0) <= 0.0625 && (vb1 - vb0) <= 0.0625;
            if (depth >= 8 && both_small && bezier_tangent_flat(&sa) && bezier_tangent_flat(&sb))
                || depth >= 13
            {
                self.push_seed(0.5 * (ua0 + ua1), 0.5 * (vb0 + vb1));
                self.push_seed(ua0, vb0);
                self.push_seed(ua1, vb1);
                return true;
            }
            if depth == 4 {
                self.push_seed(0.5 * (ua0 + ua1), 0.5 * (vb0 + vb1));
            }
            let da = (ba.1 - ba.0).norm();
            let db = (bb.1 - bb.0).norm();
            if da >= db {
                let (al, ar) = bezier_split(&sa);
                let um = 0.5 * (ua0 + ua1);
                self.visit(al, (ua0, um), sb, (vb0, vb1), depth + 1)
                    && self.visit(ar, (um, ua1), sb, (vb0, vb1), depth + 1)
            } else {
                let (bl, br) = bezier_split(&sb);
                let vm = 0.5 * (vb0 + vb1);
                self.visit(sa, (ua0, ua1), bl, (vb0, vm), depth + 1)
                    && self.visit(sa, (ua0, ua1), br, (vm, vb1), depth + 1)
            }
        }
    }
    let mut ctx = Ctx {
        orig_a: a,
        orig_b: b,
        nodes: 0,
        out: Vec::new(),
    };
    if !ctx.visit(*a, (0., 1.), *b, (0., 1.), 0) {
        return None;
    }
    // Also seed endpoints directly in case a crossing sits right near a curve endpoint.
    for u in [0., 0.5, 1.] {
        for v in [0., 0.5, 1.] {
            ctx.push_seed(u, v);
        }
    }
    Some(ctx.out)
}

fn seg_seg_intersections(a: &Seg2D, b: &Seg2D) -> Option<Vec<(f64, f64, Vec2)>> {
    match (a, b) {
        (Seg2D::Line(a0, a1), Seg2D::Line(b0, b1)) => {
            Some(line_line_intersections(*a0, *a1, *b0, *b1))
        }
        (Seg2D::Line(a0, a1), Seg2D::Spline(_)) => {
            let mut out = Vec::new();
            for (v0, v1, bez) in b.bezier_spans()? {
                for (u, v_loc, p) in line_bezier_intersections(*a0, *a1, &bez) {
                    let v = v0 + (v1 - v0) * v_loc;
                    if !out
                        .iter()
                        .any(|&(_, _, op): &(f64, f64, Vec2)| op.dist(p) < 1e-7)
                    {
                        out.push((u, v, p));
                    }
                }
            }
            Some(out)
        }
        (Seg2D::Spline(_), Seg2D::Line(b0, b1)) => {
            let mut out = Vec::new();
            for (u0, u1, bez) in a.bezier_spans()? {
                for (v, u_loc, p) in line_bezier_intersections(*b0, *b1, &bez) {
                    let u = u0 + (u1 - u0) * u_loc;
                    if !out
                        .iter()
                        .any(|&(_, _, op): &(f64, f64, Vec2)| op.dist(p) < 1e-7)
                    {
                        out.push((u, v, p));
                    }
                }
            }
            Some(out)
        }
        (Seg2D::Spline(_), Seg2D::Spline(_)) => {
            let mut out = Vec::new();
            let spans_a = a.bezier_spans()?;
            let spans_b = b.bezier_spans()?;
            for &(u0, u1, ba) in &spans_a {
                for &(v0, v1, bb) in &spans_b {
                    for (ul, vl, p) in bezier_bezier_intersections(&ba, &bb)? {
                        let u = u0 + (u1 - u0) * ul;
                        let v = v0 + (v1 - v0) * vl;
                        if !out
                            .iter()
                            .any(|&(_, _, op): &(f64, f64, Vec2)| op.dist(p) < 1e-7)
                        {
                            out.push((u, v, p));
                        }
                    }
                }
            }
            Some(out)
        }
    }
}

fn min_dist_to_seg(seg: &Seg2D, pt: Vec2) -> Option<f64> {
    match seg {
        Seg2D::Line(a, b) => {
            let d = *b - *a;
            let l2 = d.dot(d);
            Some(if l2 <= 1e-24 {
                pt.dist(*a)
            } else {
                let t = ((pt - *a).dot(d) / l2).clamp(0., 1.);
                pt.dist(*a + d * t)
            })
        }
        Seg2D::Spline(_) => {
            let mut best = f64::INFINITY;
            for (_, _, bez) in seg.bezier_spans()? {
                let mut best_t = 0.;
                for k in 0..=32 {
                    let t = k as f64 / 32.;
                    let d = pt.dist(bezier_eval(&bez, t));
                    if d < best {
                        best = d;
                        best_t = t;
                    }
                }
                let t = refine_1d_closest(&bez, pt, best_t);
                let nd = pt.dist(bezier_eval(&bez, t));
                if nd < best {
                    best = nd;
                }
            }
            best.is_finite().then_some(best)
        }
    }
}

/// Exact 2D ray-casting point-in-loop test. Returns `None` if `pt` lies on the boundary.
fn point_in_loop(segs: &[LabeledSeg], pt: Vec2) -> Option<bool> {
    let mut min_d = f64::INFINITY;
    let mut max_r = 1.0_f64;
    for s in segs {
        min_d = min_d.min(min_dist_to_seg(&s.seg, pt)?);
        max_r = max_r.max(pt.dist(s.seg.start())).max(pt.dist(s.seg.end()));
    }
    if !min_d.is_finite() || min_d <= 1e-10 {
        return None;
    }
    let ray_len = max_r * 4. + 100.;
    let v_clear = 1e-6_f64.min(min_d * 0.25);
    for phi in [0.0_f64, 0.3713, 1.1937, 2.0719, 2.8141, 4.1273] {
        let dir = Vec2::new(phi.cos(), phi.sin());
        let ray_end = pt + dir * ray_len;
        let mut crossings = 0usize;
        let mut ambiguous = false;

        // Avoid passing near any loop vertex.
        for s in segs {
            let v = s.seg.start() - pt;
            let along = v.dot(dir);
            if along > -v_clear {
                let perp = cross2(v, dir).abs();
                if perp <= v_clear {
                    ambiguous = true;
                    break;
                }
            }
        }
        if ambiguous {
            continue;
        }
        for s in segs {
            match &s.seg {
                Seg2D::Line(a, b) => {
                    let da = ray_end - pt;
                    let db = *b - *a;
                    let na = da.norm();
                    let nb = db.norm();
                    if nb <= 1e-12 {
                        continue;
                    }
                    let det = cross2(da, db);
                    if det.abs() <= 1e-6 * na * nb {
                        let dist_ray = cross2(*a - pt, dir).abs();
                        if dist_ray <= v_clear {
                            ambiguous = true;
                            break;
                        }
                        continue;
                    }
                    let diff = *a - pt;
                    let u = cross2(diff, db) / det;
                    let v = cross2(diff, da) / det;
                    if u > 0. && u < 1. && v > 1e-9 && v < 1. - 1e-9 {
                        crossings += 1;
                    } else if u > 0. && u < 1. && (-1e-7..=1. + 1e-7).contains(&v) {
                        ambiguous = true;
                        break;
                    }
                }
                Seg2D::Spline(_) => {
                    let n = Vec2::new(-dir.y, dir.x);
                    for (_, _, bez) in s.seg.bezier_spans()? {
                        let c = [
                            (bez[0] - pt).dot(n),
                            (bez[1] - pt).dot(n),
                            (bez[2] - pt).dot(n),
                            (bez[3] - pt).dot(n),
                        ];
                        for v in scalar_cubic_roots(c) {
                            let q = bezier_eval(&bez, v);
                            let along = (q - pt).dot(dir);
                            if along <= 0. {
                                continue;
                            }
                            let tb = bezier_d1(&bez, v);
                            let nb = tb.norm();
                            if nb <= 1e-12 || cross2(dir, tb / nb).abs() < 1e-4 {
                                ambiguous = true;
                                break;
                            }
                            if v <= 1e-7 || v >= 1. - 1e-7 {
                                ambiguous = true;
                                break;
                            }
                            crossings += 1;
                        }
                        if ambiguous {
                            break;
                        }
                    }
                }
            }
            if ambiguous {
                break;
            }
        }
        if !ambiguous {
            return Some(crossings % 2 == 1);
        }
    }
    None
}

#[derive(Clone)]
struct SplitSeg {
    seg: Seg2D,
    names: BTreeSet<FaceName>,
    /// For `A`: true iff outside B. For `B`: true iff inside A.
    keep_diff: bool,
}

fn split_all(prism: &Prism2D, cuts: &[Vec<(f64, Vec2)>]) -> Option<Vec<SplitSeg>> {
    let mut out = Vec::new();
    for (idx, item) in prism.segs.iter().enumerate() {
        let (d0, d1) = item.seg.domain();
        let mut pts: Vec<(f64, Option<Vec2>)> = vec![(d0, None), (d1, None)];
        for &(t, p) in &cuts[idx] {
            if t > d0 + 1e-9 * (d1 - d0) && t < d1 - 1e-9 * (d1 - d0) {
                pts.push((t, Some(p)));
            } else if (t - d0).abs() <= 1e-9 * (d1 - d0) {
                pts[0].1 = Some(p);
            } else if (t - d1).abs() <= 1e-9 * (d1 - d0) {
                pts[1].1 = Some(p);
            }
        }
        pts.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut dedup: Vec<(f64, Option<Vec2>)> = Vec::with_capacity(pts.len());
        for (t, p) in pts {
            if let Some(last) = dedup.last_mut()
                && (t - last.0).abs() <= 1e-9 * (d1 - d0)
            {
                if last.1.is_none() {
                    last.1 = p;
                }
                continue;
            }
            dedup.push((t, p));
        }
        for pair in dedup.windows(2) {
            let sub = item
                .seg
                .subsegment(pair[0].0, pair[1].0, pair[0].1, pair[1].1)?;
            out.push(SplitSeg {
                seg: sub,
                names: item.names.clone(),
                keep_diff: false,
            });
        }
    }
    Some(out)
}

#[derive(Clone)]
struct WallEdge {
    seg: Seg2D,
    names: BTreeSet<FaceName>,
    /// Index into `a_subs` if this edge comes from `A`, or `None` if from `B`.
    a_idx: Option<usize>,
    /// Index into `b_subs` if this edge comes from `B` (reversed in diff, forward in inter).
    b_idx: Option<usize>,
}

fn stitch_loops(edges: Vec<WallEdge>) -> Option<Vec<Vec<WallEdge>>> {
    // Reject any pinch vertex (in-degree > 1 or out-degree > 1) up front regardless of edge order.
    for i in 0..edges.len() {
        let si = edges[i].seg.start();
        let ei = edges[i].seg.end();
        for other in &edges[i + 1..] {
            if other.seg.start().dist(si) <= POINT_SNAP || other.seg.end().dist(ei) <= POINT_SNAP {
                return None;
            }
        }
    }
    let mut used = vec![false; edges.len()];
    let mut loops = Vec::new();
    for start in 0..edges.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut chain = vec![edges[start].clone()];
        let origin = chain[0].seg.start();
        loop {
            let cur_end = chain.last().unwrap().seg.end();
            if cur_end.dist(origin) <= POINT_SNAP && chain.len() >= 2 {
                break;
            }
            let mut next = None;
            let mut best_d = POINT_SNAP;
            let mut matches_in_snap = 0usize;
            for (i, cand) in edges.iter().enumerate() {
                if used[i] {
                    continue;
                }
                let d = cand.seg.start().dist(cur_end);
                if d <= POINT_SNAP {
                    matches_in_snap += 1;
                    if matches_in_snap > 1 {
                        return None;
                    }
                    if d <= best_d {
                        best_d = d;
                        next = Some(i);
                    }
                }
            }
            let idx = next?;
            used[idx] = true;
            chain.push(edges[idx].clone());
        }
        loops.push(chain);
    }
    if loops.is_empty() {
        return None;
    }
    Some(loops)
}

fn build_wall_piece(
    basis: &Basis,
    seg: &Seg2D,
    z_lo: f64,
    z_hi: f64,
    label: &str,
) -> Option<Piece> {
    match seg {
        Seg2D::Line(a, b) => {
            let v0 = basis.to_3d(*a, z_lo);
            let v1 = basis.to_3d(*b, z_lo);
            let v2 = basis.to_3d(*b, z_hi);
            let v3 = basis.to_3d(*a, z_hi);
            Piece::planar(
                vec![vec![
                    Span::line(v0, v1).ok()?,
                    Span::line(v1, v2).ok()?,
                    Span::line(v2, v3).ok()?,
                    Span::line(v3, v0).ok()?,
                ]],
                label,
            )
            .ok()
        }
        Seg2D::Spline(s) => {
            let poles = s.control_points();
            let mut net = Vec::with_capacity(poles.len() * 2);
            for &p in poles {
                let p2 = to_2d(p);
                net.push(basis.to_3d(p2, z_lo));
                net.push(basis.to_3d(p2, z_hi));
            }
            let surf = NurbsSurface::new(
                (3, 1),
                (s.knots().to_vec(), vec![0., 0., 1., 1.]),
                (poles.len(), 2),
                net,
                None,
            )
            .ok()?;
            Piece::whole(surf, label).ok()
        }
    }
}

/// Returns `true` when `try_boolean(a, b, Cut)` returned `out` that silently dropped
/// the entire overlap band of two parallel-axis spline prisms even though `P_a \ P_b`
/// contains provably surviving exterior material (#168).
pub(super) fn dropped_parallel_difference(a: &Brep, b: &Brep, out: &Brep) -> bool {
    if !has_curved_wall(a) && !has_curved_wall(b) {
        return false;
    }
    let Some(axis) = find_prism_axis(a) else {
        return false;
    };
    let Some(basis) = Basis::from_axis(Vec3::ZERO, axis) else {
        return false;
    };
    let (Some(pa), Some(pb)) = (extract_prism(a, &basis), extract_prism(b, &basis)) else {
        return false;
    };
    if !pa.has_spline && !pb.has_spline {
        return false;
    }
    let (z0, z1) = (pa.z0, pa.z1);
    let (w0, w1) = (pb.z0, pb.z1);
    // Check axial recess/through-cut configuration where `out` claims the overlap band vanished.
    let out_extents = |body: &Brep| -> Option<(f64, f64)> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for vid in body.vertex_ids() {
            let h = (body.vertex(vid).point - basis.origin).dot(basis.axis);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        (lo <= hi).then_some((lo, hi))
    };
    let claimed_empty_overlap = if w0 > z0 + LINEAR && w0 < z1 - LINEAR && w1 >= z1 - LINEAR {
        out_extents(out).is_some_and(|(_, hi)| hi <= w0 + 10. * LINEAR)
    } else if w0 <= z0 + LINEAR && w1 > z0 + LINEAR && w1 < z1 - LINEAR {
        out_extents(out).is_some_and(|(lo, _)| lo >= w1 - 10. * LINEAR)
    } else if w0 <= z0 + LINEAR && w1 >= z1 - LINEAR {
        out.solid_ids().next().is_none()
    } else {
        false
    };
    if !claimed_empty_overlap {
        return false;
    }
    // Check whether any vertex or interior-nudged boundary point of P_a lies strictly outside P_b.
    for item in &pa.segs {
        let p = item.seg.start();
        if point_in_loop(&pb.segs, p) == Some(false) && min_dist_to_loop(&pb.segs, p) > 10. * LINEAR
        {
            return true;
        }
        let (t0, t1) = item.seg.domain();
        for frac in [0.25, 0.5, 0.75] {
            let t = t0 + (t1 - t0) * frac;
            let q = item.seg.eval(t);
            let tan = item.seg.tangent(t);
            let n = tan.norm();
            if n > 1e-12 {
                // Inward normal for CCW loop: (-ty, tx) / n.
                let inward = Vec2::new(-tan.y / n, tan.x / n);
                let sample = q + inward * (20. * LINEAR);
                if point_in_loop(&pa.segs, sample) == Some(true)
                    && point_in_loop(&pb.segs, sample) == Some(false)
                    && min_dist_to_loop(&pb.segs, sample) > 10. * LINEAR
                {
                    return true;
                }
            }
        }
    }
    false
}

fn min_dist_to_loop(segs: &[LabeledSeg], pt: Vec2) -> f64 {
    segs.iter()
        .filter_map(|s| min_dist_to_seg(&s.seg, pt))
        .fold(f64::INFINITY, f64::min)
}

/// Construct the exact difference `a \ b` for two parallel-axis spline extrusions
/// (top recess, bottom recess, or through cut).
pub(super) fn recover_difference(a: &Brep, b: &Brep) -> Option<Brep> {
    if !has_curved_wall(a) && !has_curved_wall(b) {
        return None;
    }
    let raw_axis = find_prism_axis(a)?;
    let init_basis = Basis::from_axis(Vec3::ZERO, raw_axis)?;
    let pa0 = extract_prism(a, &init_basis)?;
    let pb0 = extract_prism(b, &init_basis)?;
    if !pa0.has_spline && !pb0.has_spline {
        return None;
    }

    // Normalize axial configuration into either top-recess (`z0 < w0 < z1 <= w1`)
    // or through-cut (`w0 <= z0 && w1 >= z1`). For bottom-recess, flip `axis`.
    let flip = pb0.z0 <= pa0.z0 + LINEAR && pb0.z1 > pa0.z0 + LINEAR && pb0.z1 < pa0.z1 - LINEAR;
    let basis = if flip {
        Basis::from_axis(Vec3::ZERO, -raw_axis)?
    } else {
        init_basis
    };
    let pa = if flip { extract_prism(a, &basis)? } else { pa0 };
    let pb = if flip { extract_prism(b, &basis)? } else { pb0 };

    let (z0, z1) = (pa.z0, pa.z1);
    let (w0, w1) = (pb.z0, pb.z1);
    let top_recess = w0 > z0 + LINEAR && w0 < z1 - LINEAR && w1 >= z1 - LINEAR;
    let through_cut = w0 <= z0 + LINEAR && w1 >= z1 - LINEAR;
    if !top_recess && !through_cut {
        return None;
    }

    // Step 1: Compute all exact transverse 2D intersections between ∂P_a and ∂P_b.
    let mut cuts_a: Vec<Vec<(f64, Vec2)>> = vec![Vec::new(); pa.segs.len()];
    let mut cuts_b: Vec<Vec<(f64, Vec2)>> = vec![Vec::new(); pb.segs.len()];
    let mut total_intersections = 0usize;
    for (ia, sa) in pa.segs.iter().enumerate() {
        for (ib, sb) in pb.segs.iter().enumerate() {
            for (u, v, p) in seg_seg_intersections(&sa.seg, &sb.seg)? {
                cuts_a[ia].push((u, p));
                cuts_b[ib].push((v, p));
                total_intersections += 1;
            }
        }
    }
    if total_intersections < 2 {
        return None;
    }

    let mut a_subs = split_all(&pa, &cuts_a)?;
    let mut b_subs = split_all(&pb, &cuts_b)?;

    // Step 2: Classify every sub-segment strictly inside/outside the other loop.
    for sub in &mut a_subs {
        let inside_b = point_in_loop(&pb.segs, sub.seg.midpoint())?;
        sub.keep_diff = !inside_b;
    }
    for sub in &mut b_subs {
        let inside_a = point_in_loop(&pa.segs, sub.seg.midpoint())?;
        sub.keep_diff = inside_a;
    }

    // Require genuine overlap (at least one piece removed and at least one surviving piece).
    let any_a_outside = a_subs.iter().any(|s| s.keep_diff);
    let any_a_inside = a_subs.iter().any(|s| !s.keep_diff);
    let any_b_inside = b_subs.iter().any(|s| s.keep_diff);
    if !any_a_outside || (!any_a_inside && !any_b_inside) {
        return None;
    }

    // Step 3: Stitch P_a \ P_b loops (and P_a ∩ P_b floor loops for top_recess).
    let mut diff_edges = Vec::new();
    for (idx, s) in a_subs.iter().enumerate() {
        if s.keep_diff {
            diff_edges.push(WallEdge {
                seg: s.seg.clone(),
                names: s.names.clone(),
                a_idx: Some(idx),
                b_idx: None,
            });
        }
    }
    for (idx, s) in b_subs.iter().enumerate() {
        if s.keep_diff {
            diff_edges.push(WallEdge {
                seg: s.seg.reversed()?,
                names: s.names.clone(),
                a_idx: None,
                b_idx: Some(idx),
            });
        }
    }
    let diff_loops = stitch_loops(diff_edges)?;
    let mut diff_area = 0.;
    for dloop in &diff_loops {
        let a_loop = wall_loop_signed_area(dloop)?;
        if !a_loop.is_finite() || a_loop <= LINEAR * LINEAR {
            return None;
        }
        diff_area += a_loop;
    }
    let pa_area = loop_signed_area(&pa.segs)?;

    let mut inter_edges = Vec::new();
    for (idx, s) in a_subs.iter().enumerate() {
        if !s.keep_diff {
            inter_edges.push(WallEdge {
                seg: s.seg.clone(),
                names: s.names.clone(),
                a_idx: Some(idx),
                b_idx: None,
            });
        }
    }
    for (idx, s) in b_subs.iter().enumerate() {
        if s.keep_diff {
            inter_edges.push(WallEdge {
                seg: s.seg.clone(),
                names: s.names.clone(),
                a_idx: None,
                b_idx: Some(idx),
            });
        }
    }
    let inter_loops = stitch_loops(inter_edges)?;
    let mut inter_area = 0.;
    for iloop in &inter_loops {
        let a_loop = wall_loop_signed_area(iloop)?;
        if !a_loop.is_finite() || a_loop <= LINEAR * LINEAR {
            return None;
        }
        inter_area += a_loop;
    }
    if ((diff_area + inter_area) - pa_area).abs() > 1e-5 * pa_area.max(1.) {
        return None;
    }

    let mut pieces = Vec::new();
    let mut labels: BTreeMap<String, BTreeSet<FaceName>> = BTreeMap::new();
    let mut next_label = |names: &BTreeSet<FaceName>| -> String {
        let key = format!("f{}", labels.len());
        labels.insert(key.clone(), names.clone());
        key
    };

    if top_recess {
        // 1. Lower walls on [z0, w0] for all sub-segments of A (conformal at z = w0).
        let mut lower_walls = Vec::with_capacity(a_subs.len());
        for s in &a_subs {
            let lbl = next_label(&s.names);
            let wall = build_wall_piece(&basis, &s.seg, z0, w0, &lbl)?;
            lower_walls.push(wall);
        }
        // Bottom cap at z = z0 (normal -axis => CW = reversed A loop).
        let bottom_loop: Vec<Span> = lower_walls
            .iter()
            .rev()
            .map(|w| util::reverse_span(&w.loops()[0][0]))
            .collect();
        let bot_lbl = next_label(&pa.bottom_names);
        pieces.push(Piece::planar(vec![bottom_loop], &bot_lbl).ok()?);

        // 2. Upper walls on [w0, z1] + top caps at z = z1 for every loop of P_a \ P_b.
        let mut upper_b_walls: BTreeMap<usize, Span> = BTreeMap::new();
        for dloop in &diff_loops {
            let mut top_loop = Vec::with_capacity(dloop.len());
            for edge in dloop {
                let lbl = next_label(&edge.names);
                let wall = build_wall_piece(&basis, &edge.seg, w0, z1, &lbl)?;
                // Top edge of wall is loops()[0][2] (running backwards along seg); reverse for CCW top cap.
                top_loop.push(util::reverse_span(&wall.loops()[0][2]));
                if let Some(bi) = edge.b_idx {
                    // Bottom edge of reversed-B wall runs along reversed B; reversing gives forward B for floor.
                    upper_b_walls.insert(bi, util::reverse_span(&wall.loops()[0][0]));
                }
                pieces.push(wall);
            }
            let top_lbl = next_label(&pa.top_names);
            pieces.push(Piece::planar(vec![top_loop], &top_lbl).ok()?);
        }

        // 3. Step floor(s) at z = w0 (normal +axis => CCW = forward inter_loops).
        for iloop in &inter_loops {
            let mut floor_loop = Vec::with_capacity(iloop.len());
            for edge in iloop {
                if let Some(ai) = edge.a_idx {
                    floor_loop.push(util::reverse_span(&lower_walls[ai].loops()[0][2]));
                } else {
                    let bi = edge.b_idx?;
                    floor_loop.push(upper_b_walls.get(&bi)?.clone());
                }
            }
            let floor_lbl = next_label(&pb.bottom_names);
            pieces.push(Piece::planar(vec![floor_loop], &floor_lbl).ok()?);
        }

        pieces.extend(lower_walls);
        let mut out =
            util::sew_valid_solid(&pieces, "prism_diff", "invalid prism difference").ok()?;
        let expected_vol = pa_area * (w0 - z0) + diff_area * (z1 - w0);
        let actual_vol = measure::volume(&out);
        if actual_vol <= 0. || (actual_vol - expected_vol).abs() > 1e-4 * expected_vol.max(1.) {
            return None;
        }
        util::restore_face_names(&mut out, &labels);
        Some(out)
    } else {
        // Through-cut: sew each loop in diff_loops as an independent validated solid on [z0, z1].
        let mut out = Brep::new();
        for dloop in &diff_loops {
            let mut loop_pieces = Vec::with_capacity(dloop.len() + 2);
            let mut bottom_loop = Vec::with_capacity(dloop.len());
            let mut top_loop = Vec::with_capacity(dloop.len());
            for edge in dloop {
                let lbl = next_label(&edge.names);
                let wall = build_wall_piece(&basis, &edge.seg, z0, z1, &lbl)?;
                bottom_loop.push(util::reverse_span(&wall.loops()[0][0]));
                top_loop.push(util::reverse_span(&wall.loops()[0][2]));
                loop_pieces.push(wall);
            }
            bottom_loop.reverse();
            let bot_lbl = next_label(&pa.bottom_names);
            let top_lbl = next_label(&pa.top_names);
            loop_pieces.push(Piece::planar(vec![bottom_loop], &bot_lbl).ok()?);
            loop_pieces.push(Piece::planar(vec![top_loop], &top_lbl).ok()?);
            let part =
                util::sew_valid_solid(&loop_pieces, "prism_diff", "invalid prism difference")
                    .ok()?;
            out.append(&part);
        }
        if out.solid_ids().count() != diff_loops.len() || !springrep::check::check(&out).is_empty()
        {
            return None;
        }
        let expected_vol = diff_area * (z1 - z0);
        let actual_vol = measure::volume(&out);
        if actual_vol <= 0. || (actual_vol - expected_vol).abs() > 1e-4 * expected_vol.max(1.) {
            return None;
        }
        util::restore_face_names(&mut out, &labels);
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trim_cubic_bspline_handles_multi_knots_and_large_domains() {
        // C¹ joined 2-span cubic on a large domain [0, 4096] with a double interior knot at 2048.
        let knots = vec![0., 0., 0., 0., 2048., 2048., 4096., 4096., 4096., 4096.];
        let poles = vec![
            Vec3::new(0., 0., 0.),
            Vec3::new(700., 500., 0.),
            Vec3::new(1400., 800., 0.),
            Vec3::new(2700., 800., 0.),
            Vec3::new(3400., 400., 0.),
            Vec3::new(4096., 0., 0.),
        ];
        let curve = BSpline::new(3, knots, poles).unwrap();
        // Trim right across the double knot (including near-double-knot snap) and verify exactness.
        let sub = trim_cubic_bspline(&curve, 2048. - 1e-13, 4096. - 1e-13).unwrap();
        assert_eq!(sub.control_points().len(), 4);
        assert_eq!(sub.knots().len(), 8);
        for k in 0..=8 {
            let t = 2048. + (4096. - 2048.) * (k as f64 / 8.);
            assert!(sub.eval(t).dist(curve.eval(t)) < 1e-9);
        }
        let spans = Seg2D::Spline(curve).bezier_spans().unwrap();
        assert_eq!(spans.len(), 2);
    }

    #[test]
    fn stitch_loops_rejects_pinch_vertex_regardless_of_order() {
        // Two squares sharing the origin (0, 0) — a figure-8 pinch vertex must return None
        // regardless of which outgoing edge at (0, 0) appears first.
        let mk = |a: [f64; 2], b: [f64; 2]| WallEdge {
            seg: Seg2D::Line(Vec2::new(a[0], a[1]), Vec2::new(b[0], b[1])),
            names: BTreeSet::new(),
            a_idx: None,
            b_idx: None,
        };
        let edges_a = vec![
            mk([0., 0.], [1., 0.]),
            mk([1., 0.], [1., 1.]),
            mk([1., 1.], [0., 0.]),
            mk([0., 0.], [-1., 0.]),
            mk([-1., 0.], [-1., -1.]),
            mk([-1., -1.], [0., 0.]),
        ];
        let mut edges_b = edges_a.clone();
        edges_b.swap(0, 3);
        assert!(stitch_loops(edges_a).is_none());
        assert!(stitch_loops(edges_b).is_none());
    }

    #[test]
    fn seg_signed_area_matches_exact_parabolic_integral() {
        // Cubic Bezier of y = t² on x = t ∈ [0, 1] closed by line (1,1) -> (0,0):
        // area = ∫₀¹ (x - x²) dx = 1/6.
        let bez = BSpline::new(
            3,
            vec![0., 0., 0., 0., 1., 1., 1., 1.],
            vec![
                Vec3::new(0., 0., 0.),
                Vec3::new(1. / 3., 0., 0.),
                Vec3::new(2. / 3., 1. / 3., 0.),
                Vec3::new(1., 1., 0.),
            ],
        )
        .unwrap();
        let a_curve = seg_signed_area(&Seg2D::Spline(bez)).unwrap();
        let a_chord = seg_signed_area(&Seg2D::Line(Vec2::new(1., 1.), Vec2::new(0., 0.))).unwrap();
        assert!(((a_curve + a_chord) - 1. / 6.).abs() < 1e-14);
    }
}
