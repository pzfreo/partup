//! Mitered pocket-rim fillet where two convex cubic walls meet at sharp tips (#171).
//!
//! Along a concave pocket rim bounded by two smooth convex cubic walls meeting at
//! sharp corners, extending both walls slightly past each tip and offsetting them
//! outward by `d(θ) = r (1 - cos θ)` at height `z(θ) = -r + r sin θ` produces two
//! regular offset curves that intersect transversely along a sharp 3D miter crease.
//! Fitting each rolling-ball surface as an exact tensor-product cubic B-spline over
//! the reparameterized miter domain shares bit-identical miter edges and wall seams.

use super::finish::Fallback;
use super::util::{restore_face_names, reverse_span, sew_valid_solid};
use super::*;
use springrep::{
    geom::{BSpline, Curve, NurbsSurface, Surface},
    math::{Vec2, Vec3},
    sew::{Piece, Span},
    tol::LINEAR,
    topo::{Brep, EdgeId, FaceId, FaceName},
};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::FRAC_PI_2;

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

fn cross2(a: Vec2, b: Vec2) -> f64 {
    a.x * b.y - a.y * b.x
}

/// Exact single-span 2D cubic polynomial `C(t) = p + v t + ½ e t² + ⅙ j t³` on `[0, h]`.
#[derive(Clone, Copy)]
struct PolyCubic {
    h: f64,
    p: Vec2,
    v: Vec2,
    e: Vec2,
    j: Vec2,
}

impl PolyCubic {
    fn eval(&self, t: f64) -> Vec2 {
        self.p + self.v * t + self.e * (0.5 * t * t) + self.j * (t * t * t / 6.)
    }

    fn d1(&self, t: f64) -> Vec2 {
        self.v + self.e * t + self.j * (0.5 * t * t)
    }

    fn d2(&self, t: f64) -> Vec2 {
        self.e + self.j * t
    }

    fn is_strictly_convex(&self) -> bool {
        let w = self.d1(self.h);
        let d = self.d2(self.h);
        let b0 = cross2(self.v, self.e);
        let b1 = b0 + 0.5 * self.h * cross2(self.v, self.j);
        let b2 = cross2(w, d);
        b0 > 1e-12 && b1 > 1e-12 && b2 > 1e-12
    }
}

/// Smooth convex 2D piecewise-cubic curve `C(t)` on `[0, h]` (oriented CCW around the
/// pocket interior so `N(t) = (C'(t).y, -C'(t).x) / |C'(t)|` points outward into the solid),
/// with exact analytic cubic continuation past `t = 0` and `t = h` using the end spans.
struct PlanarCubic {
    h: f64,
    spans: Vec<(f64, PolyCubic)>,
}

impl PlanarCubic {
    #[cfg(test)]
    fn from_single(poly: PolyCubic) -> Self {
        Self {
            h: poly.h,
            spans: vec![(0., poly)],
        }
    }

    fn span_for(&self, t: f64) -> (f64, &PolyCubic) {
        if t <= 0. {
            return (t, &self.spans[0].1);
        }
        if t >= self.h {
            let (t0, ref poly) = *self.spans.last().unwrap();
            return (t - t0, poly);
        }
        let idx = self
            .spans
            .partition_point(|(t0, _)| *t0 <= t)
            .saturating_sub(1);
        let (t0, ref poly) = self.spans[idx];
        (t - t0, poly)
    }

    fn eval(&self, t: f64) -> Vec2 {
        let (lt, poly) = self.span_for(t);
        poly.eval(lt)
    }

    fn d1(&self, t: f64) -> Vec2 {
        let (lt, poly) = self.span_for(t);
        poly.d1(lt)
    }

    fn d2(&self, t: f64) -> Vec2 {
        let (lt, poly) = self.span_for(t);
        poly.d2(lt)
    }

    /// Outward-from-pocket unit normal and signed curvature `κ = (C' × C'') / |C'|³`.
    fn normal_and_kappa(&self, t: f64) -> Option<(Vec2, Vec2, f64)> {
        let c1 = self.d1(t);
        let s2 = c1.dot(c1);
        if !s2.is_finite() || s2 <= 1e-24 {
            return None;
        }
        let s = s2.sqrt();
        let n = Vec2::new(c1.y / s, -c1.x / s);
        let c2 = self.d2(t);
        let kappa = cross2(c1, c2) / (s * s2);
        Some((c1, n, kappa))
    }

    /// Outward-offset point `γ(t, d) = C(t) + d N(t)` and tangent `∂γ/∂t = C'(t) (1 + d κ)`.
    fn offset_and_d1(&self, t: f64, d: f64) -> Option<(Vec2, Vec2, f64)> {
        let (c1, n, kappa) = self.normal_and_kappa(t)?;
        let factor = 1. + d * kappa;
        if !factor.is_finite() || factor <= 0.05 {
            return None;
        }
        Some((self.eval(t) + n * d, c1 * factor, factor))
    }
}

fn extract_planar_cubic(
    curve: &Curve,
    range: (f64, f64),
    reverse: bool,
    basis: &Basis,
    w_expected: f64,
) -> Option<PlanarCubic> {
    let (a, b) = if reverse {
        (range.1, range.0)
    } else {
        (range.0, range.1)
    };
    let h = b - a;
    if !h.is_finite() || h.abs() <= 1e-12 {
        return None;
    }
    let sign = h.signum();
    let total_len = h.abs();
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    let mut raw_cuts = vec![lo];
    raw_cuts.extend(curve.breakpoints(lo, hi));
    raw_cuts.push(hi);
    // Deduplicate near-coincident breakpoints while always keeping exact `hi`.
    let mut cuts = Vec::with_capacity(raw_cuts.len());
    for u in raw_cuts {
        if cuts
            .last()
            .is_none_or(|&prev: &f64| (u - prev).abs() > 1e-12)
        {
            cuts.push(u);
        }
    }
    if let Some(last) = cuts.last_mut() {
        *last = hi;
    }
    if cuts.len() < 2 {
        return None;
    }
    if sign < 0. {
        cuts.reverse();
    }

    let sample = |u: f64| -> Option<(Vec2, Vec2, Vec2)> {
        let (p3, v3, e3) = curve.d2(u);
        if ((p3 - basis.origin).dot(basis.axis) - w_expected).abs() > LINEAR {
            return None;
        }
        let p = basis.to_2d(p3);
        let v = Vec2::new(v3.dot(basis.u), v3.dot(basis.v)) * sign;
        let e = Vec2::new(e3.dot(basis.u), e3.dot(basis.v));
        Some((p, v, e))
    };

    let mut spans = Vec::with_capacity(cuts.len() - 1);
    let mut t_acc = 0.;
    for pair in cuts.windows(2) {
        let ua = pair[0];
        let ub = pair[1];
        let span_len = (ub - ua).abs();
        if span_len <= 1e-12 {
            continue;
        }
        // Sample derivatives at quarter points strictly inside the span: exact for cubic
        // polynomials and immune to ULP underflow near knot boundaries.
        let eps = 0.25 * span_len;
        let (_, v_start, e_start) = sample(ua + (ub - ua).signum() * eps)?;
        let (_, _, e_end) = sample(ub - (ub - ua).signum() * eps)?;
        let j = (e_end - e_start) / (span_len - 2. * eps);
        // Extrapolate exact start-of-span values back by `eps` along the cubic polynomial.
        let e0 = e_start - j * eps;
        let v0 = v_start - e0 * eps - j * (0.5 * eps * eps);
        let p0 = basis.to_2d(curve.eval(ua));
        let poly = PolyCubic {
            h: span_len,
            p: p0,
            v: v0,
            e: e0,
            j,
        };
        // Verify this cubic reproduces the span within LINEAR and is strictly convex.
        for k in 0..=4 {
            let frac = k as f64 / 4.;
            let u = ua + (ub - ua) * frac;
            let pt3 = curve.eval(u);
            if ((pt3 - basis.origin).dot(basis.axis) - w_expected).abs() > LINEAR {
                return None;
            }
            if poly.eval(frac * span_len).dist(basis.to_2d(pt3)) > LINEAR {
                return None;
            }
        }
        if !poly.is_strictly_convex() {
            return None;
        }
        // Require C² continuity across interior knots so the rolling-ball offset stays smooth.
        if let Some((_, prev)) = spans.last() {
            let prev: &PolyCubic = prev;
            if prev.eval(prev.h).dist(poly.p) > LINEAR
                || prev.d1(prev.h).dist(poly.v) > 1e-6 * prev.d1(prev.h).norm().max(1.)
                || prev.d2(prev.h).dist(poly.e) > 1e-5 * prev.d2(prev.h).norm().max(1.)
            {
                return None;
            }
        }
        spans.push((t_acc, poly));
        t_acc += span_len;
    }
    if spans.is_empty() || (t_acc - total_len).abs() > 1e-9 {
        return None;
    }
    Some(PlanarCubic { h: t_acc, spans })
}

/// Solve the miter crease intersection `γ_end(t, d_q) = γ_start(s, d_q)` at arbitrary `v_params ∈ [0, 1]`.
fn solve_miter_tip(
    c_end: &PlanarCubic,
    c_start: &PlanarCubic,
    r: f64,
    v_params: &[f64],
) -> Option<Vec<(f64, f64, Vec2)>> {
    let mut out = Vec::with_capacity(v_params.len());
    let mut t = c_end.h;
    let mut s = 0.;
    let p0 = c_end.eval(t);
    if p0.dist(c_start.eval(s)) > LINEAR {
        return None;
    }
    out.push((t, s, (p0 + c_start.eval(s)) * 0.5));

    let solve_step = |d: f64, t_init: f64, s_init: f64| -> Option<(f64, f64, Vec2)> {
        let mut ti = t_init;
        let mut si = s_init;
        for _ in 0..24 {
            let (pe, de, _) = c_end.offset_and_d1(ti, d)?;
            let (ps, ds, _) = c_start.offset_and_d1(si, d)?;
            let f = pe - ps;
            let res = f.norm();
            let det = cross2(de, -ds);
            if !det.is_finite() || det.abs() <= 1e-18 {
                return None;
            }
            let dt = cross2(-f, -ds) / det;
            let dsi = cross2(de, -f) / det;
            if !dt.is_finite() || !dsi.is_finite() {
                return None;
            }
            if res <= 1e-13 && dt.abs() <= 1e-12 && dsi.abs() <= 1e-12 {
                break;
            }
            let mut step = 1.;
            let mut improved = false;
            for _ in 0..8 {
                let nt = ti + step * dt;
                let ns = si + step * dsi;
                if let (Some((npe, _, _)), Some((nps, _, _))) =
                    (c_end.offset_and_d1(nt, d), c_start.offset_and_d1(ns, d))
                {
                    let nres = (npe - nps).norm();
                    if nres < res
                        || (nres <= 1e-13 && (nt - ti).abs() <= 1e-12 && (ns - si).abs() <= 1e-12)
                    {
                        ti = nt;
                        si = ns;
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
        let (pe, de, _) = c_end.offset_and_d1(ti, d)?;
        let (ps, ds, _) = c_start.offset_and_d1(si, d)?;
        if pe.dist(ps) > 1e-10 {
            return None;
        }
        let ne = de.norm();
        let ns = ds.norm();
        if ne <= 1e-12 || ns <= 1e-12 || cross2(de / ne, ds / ns) <= 1e-4 {
            return None;
        }
        // Miter extends c_end past `h` and c_start before `0`.
        let tol_e = 1e-10 * c_end.h.max(1.);
        let tol_s = 1e-10 * c_start.h.max(1.);
        if ti < c_end.h - tol_e || si > tol_s {
            return None;
        }
        // Guard against runaway extrapolation beyond reasonable local extension.
        if (ti - c_end.h) > c_end.h * 2. || (-si) > c_start.h * 2. {
            return None;
        }
        Some((ti, si, (pe + ps) * 0.5))
    };

    for pair in v_params.windows(2) {
        let theta_prev = pair[0] * FRAC_PI_2;
        let theta_cur = pair[1] * FRAC_PI_2;
        for sub in 1..=2 {
            let th = theta_prev + (theta_cur - theta_prev) * (sub as f64 / 2.);
            let d = r * (1. - th.cos());
            let (nt, ns, pt) = solve_step(d, t, s)?;
            t = nt;
            s = ns;
            if sub == 2 {
                out.push((t, s, pt));
            }
        }
    }
    Some(out)
}

/// Uniform `[0, 1]` grid with extra half-step stations near `0` and `1` so
/// not-a-knot cubic end spans match interior span widths (`O(h⁴)` uniform accuracy).
fn refined_params(n: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity(n + 3);
    out.push(0.);
    out.push(0.5 / n as f64);
    for i in 1..n {
        out.push(i as f64 / n as f64);
    }
    out.push(1. - 0.5 / n as f64);
    out.push(1.);
    out
}

/// Refine `u` stations near any interior `C²` spline knot of `c` (where `C'''` can jump)
/// so local span width shrinks and interpolation stays below `LINEAR / 2`.
fn refined_u_params(nu: usize, c: &PlanarCubic, t_start_cw: &[f64], t_end_cw: &[f64]) -> Vec<f64> {
    let mut pts = refined_params(nu);
    if c.spans.len() <= 1 {
        return pts;
    }
    let h = 1. / nu as f64;
    let delta = 0.2 * h;
    for &(t_k, _) in &c.spans[1..] {
        let mut u_min = 1.0_f64;
        let mut u_max = 0.0_f64;
        for (&ts, &te) in t_start_cw.iter().zip(t_end_cw.iter()) {
            let denom = ts - te;
            if denom.abs() > 1e-12 {
                let u = ((ts - t_k) / denom).clamp(0., 1.);
                u_min = u_min.min(u);
                u_max = u_max.max(u);
            }
        }
        if u_min <= u_max {
            let lo = (u_min - delta).max(delta);
            let hi = (u_max + delta).min(1. - delta);
            let steps = (((hi - lo) / delta).ceil() as usize).clamp(2, 16);
            for k in 0..=steps {
                pts.push(lo + (hi - lo) * (k as f64 / steps as f64));
            }
        }
    }
    pts.sort_by(f64::total_cmp);
    // Merge points closer than 0.05 * h while keeping exact endpoints 0 and 1.
    let min_gap = 0.05 * h;
    let mut out = Vec::with_capacity(pts.len());
    for u in pts {
        if out.is_empty() {
            out.push(0.);
        } else if (1. - u) < min_gap {
            continue;
        } else if u - *out.last().unwrap() >= min_gap {
            out.push(u);
        }
    }
    out.push(1.);
    out
}

/// Interpolate a `u_params.len() × v_params.len()` grid of 3D points `grid[p][q]`
/// into an exact clamped bicubic `NurbsSurface` via two passes of `BSpline::interpolate_at`.
fn interpolate_bicubic(
    grid: &[Vec<Vec3>],
    u_params: &[f64],
    v_params: &[f64],
) -> Option<NurbsSurface> {
    let nu_pts = u_params.len();
    let nv_pts = v_params.len();

    // Pass 1: interpolate each constant-v column along u.
    let mut u_knots = Vec::new();
    let mut nu_cp = 0usize;
    let mut col_poles: Vec<Vec<Vec3>> = Vec::new();
    for q in 0..nv_pts {
        let pts: Vec<Vec3> = (0..nu_pts).map(|p| grid[p][q]).collect();
        let curve = BSpline::interpolate_at(&pts, u_params).ok()?;
        let cp = curve.control_points();
        if q == 0 {
            u_knots = curve.knots().to_vec();
            nu_cp = cp.len();
            col_poles = vec![vec![Vec3::ZERO; nv_pts]; nu_cp];
        } else if cp.len() != nu_cp {
            return None;
        }
        for p in 0..nu_cp {
            col_poles[p][q] = cp[p];
        }
    }

    // Pass 2: interpolate each constant-u row along v.
    let mut v_knots = Vec::new();
    let mut nv_cp = 0usize;
    let mut net = Vec::new();
    for row in &col_poles {
        let curve = BSpline::interpolate_at(row, v_params).ok()?;
        let cp = curve.control_points();
        if v_knots.is_empty() {
            v_knots = curve.knots().to_vec();
            nv_cp = cp.len();
            net.reserve(nu_cp * nv_cp);
        } else if cp.len() != nv_cp {
            return None;
        }
        net.extend_from_slice(cp);
    }

    NurbsSurface::new((3, 3), (u_knots, v_knots), (nu_cp, nv_cp), net, None).ok()
}

fn edge_span(b: &Brep, cid: springrep::topo::CoedgeId) -> Option<Span> {
    let co = b.coedge(cid);
    let edge = b.edge(co.edge);
    let curve = edge.curve.as_ref()?.clone();
    let s = Span::new(curve, edge.range.0, edge.range.1);
    Some(if co.reversed { reverse_span(&s) } else { s })
}

/// Adaptively sample a parametric 2D curve on `[a.0, b.0]` until chord sagitta <= `tol`
/// (appending points for `[a.0, b.0)` without duplicating `b.1`).
fn sample_curve_2d_adaptive(
    eval: &impl Fn(f64) -> Vec2,
    a: (f64, Vec2),
    b: (f64, Vec2),
    tol: f64,
    depth: u8,
    out: &mut Vec<Vec2>,
) {
    let tm = 0.5 * (a.0 + b.0);
    let pm = eval(tm);
    let mid_chord = (a.1 + b.1) * 0.5;
    if depth >= 12 || (depth >= 2 && pm.dist(mid_chord) <= tol) {
        out.push(a.1);
        return;
    }
    sample_curve_2d_adaptive(eval, a, (tm, pm), tol, depth + 1, out);
    sample_curve_2d_adaptive(eval, (tm, pm), b, tol, depth + 1, out);
}

/// Sample a loop on `top_face` into a 2D polyline in `basis` accurate to `0.5 * LINEAR`.
fn sample_loop_2d(b: &Brep, lp_id: springrep::topo::LoopId, basis: &Basis) -> Option<Vec<Vec2>> {
    let coedges = &b.lp(lp_id).coedges;
    let mut poly: Vec<Vec2> = Vec::new();
    for &cid in coedges {
        let co = b.coedge(cid);
        let edge = b.edge(co.edge);
        let curve = edge.curve.as_ref()?;
        let (t0, t1) = if co.reversed {
            (edge.range.1, edge.range.0)
        } else {
            (edge.range.0, edge.range.1)
        };
        if matches!(curve, Curve::Line(_)) {
            poly.push(basis.to_2d(curve.eval(t0)));
        } else {
            let eval = |t: f64| basis.to_2d(curve.eval(t));
            let p0 = eval(t0);
            let p1 = eval(t1);
            sample_curve_2d_adaptive(&eval, (t0, p0), (t1, p1), 0.5 * LINEAR, 0, &mut poly);
        }
    }
    (poly.len() >= 3).then_some(poly)
}

fn segments_intersect_2d(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let min_ab_x = a.x.min(b.x);
    let max_ab_x = a.x.max(b.x);
    let min_cd_x = c.x.min(d.x);
    let max_cd_x = c.x.max(d.x);
    if max_ab_x < min_cd_x - LINEAR || max_cd_x < min_ab_x - LINEAR {
        return false;
    }
    let min_ab_y = a.y.min(b.y);
    let max_ab_y = a.y.max(b.y);
    let min_cd_y = c.y.min(d.y);
    let max_cd_y = c.y.max(d.y);
    if max_ab_y < min_cd_y - LINEAR || max_cd_y < min_ab_y - LINEAR {
        return false;
    }
    let ab = b - a;
    let cd = d - c;
    let o1 = cross2(ab, c - a);
    let o2 = cross2(ab, d - a);
    let o3 = cross2(cd, a - c);
    let o4 = cross2(cd, b - c);
    if (o1 > 0. && o2 < 0. || o1 < 0. && o2 > 0.) && (o3 > 0. && o4 < 0. || o3 < 0. && o4 > 0.) {
        return true;
    }
    let on_seg = |p: Vec2, q: Vec2, r: Vec2| -> bool {
        let pq = q - p;
        let l2 = pq.dot(pq);
        if l2 <= 1e-24 {
            return r.dist(p) <= LINEAR;
        }
        let t = ((r - p).dot(pq) / l2).clamp(0., 1.);
        r.dist(p + pq * t) <= LINEAR
    };
    on_seg(a, b, c) || on_seg(a, b, d) || on_seg(c, d, a) || on_seg(c, d, b)
}

fn polylines_intersect_2d(p: &[Vec2], q: &[Vec2]) -> bool {
    let np = p.len();
    let nq = q.len();
    for i in 0..np {
        let a = p[i];
        let b = p[(i + 1) % np];
        for j in 0..nq {
            let c = q[j];
            let d = q[(j + 1) % nq];
            if segments_intersect_2d(a, b, c, d) {
                return true;
            }
        }
    }
    false
}

fn signed_area_2d(poly: &[Vec2]) -> f64 {
    let mut area = 0.;
    let n = poly.len();
    for i in 0..n {
        area += cross2(poly[i], poly[(i + 1) % n]);
    }
    0.5 * area
}

/// Return `(inside, min_dist_to_boundary)` for a 2D point relative to a simple closed polyline.
fn classify_point_in_poly(poly: &[Vec2], pt: Vec2) -> (bool, f64) {
    let mut inside = false;
    let mut min_dist = f64::INFINITY;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let c = poly[(i + 1) % n];
        let d = c - a;
        let l2 = d.dot(d);
        let dist = if l2 <= 1e-24 {
            pt.dist(a)
        } else {
            let t = ((pt - a).dot(d) / l2).clamp(0., 1.);
            pt.dist(a + d * t)
        };
        min_dist = min_dist.min(dist);
        if ((a.y > pt.y) != (c.y > pt.y)) && (pt.x < a.x + (c.x - a.x) * (pt.y - a.y) / (c.y - a.y))
        {
            inside = !inside;
        }
    }
    (inside, min_dist)
}

fn is_vertical_cubic_wall(b: &Brep, face_id: FaceId, basis: &Basis) -> bool {
    match &b.face(face_id).surface {
        Surface::Extrusion(ext) => {
            ext.dir
                .unit()
                .is_some_and(|d| d.dot(basis.axis).abs() >= 1. - 1e-10)
                && matches!(
                    &ext.curve,
                    Curve::BSpline(s) if s.degree() == 3
                )
        }
        Surface::Nurbs(ns) => {
            ns.degrees() == (3, 1)
                && ns.weights().is_none()
                && ns.knots().1.len() == 4
                && ns.control_points().len().is_multiple_of(2)
                && ns
                    .control_points()
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .all(|pair| basis.to_2d(pair[0]).dist(basis.to_2d(pair[1])) <= LINEAR)
        }
        _ => false,
    }
}

pub(super) fn finish(b: &Brep, ids: &[EdgeId], r: f64, name: &str) -> Fallback {
    let &[e0, e1] = ids else {
        return Fallback::NotApplicable;
    };
    if e0 == e1 || b.solid_ids().count() != 1 || !r.is_finite() || r <= LINEAR {
        return Fallback::NotApplicable;
    }

    // 1. Find the unique planar cap face shared by both selected edges.
    let faces_of = |eid: EdgeId| -> Vec<FaceId> {
        b.edge_uses(eid)
            .iter()
            .map(|&co| b.coedge_face(co))
            .collect()
    };
    let f0 = faces_of(e0);
    let f1 = faces_of(e1);
    let mut shared_planes = f0
        .iter()
        .copied()
        .filter(|id| f1.contains(id) && matches!(b.face(*id).surface, Surface::Plane(_)));
    let Some(top_id) = shared_planes.next() else {
        return Fallback::NotApplicable;
    };
    if shared_planes.next().is_some() {
        return Fallback::NotApplicable;
    }
    let top_face = b.face(top_id);
    if top_face.loops.len() < 2 {
        return Fallback::NotApplicable;
    }
    let Surface::Plane(top_plane) = &top_face.surface else {
        return Fallback::NotApplicable;
    };
    let axis = util::plane_normal(top_face, top_plane);
    let Some(basis) = Basis::from_axis(top_plane.frame.origin, axis) else {
        return Fallback::NotApplicable;
    };

    // 2. Locate the 2-edge inner pocket opening loop on `top_face` (skipping outer loop 0).
    let mut hole_idx = None;
    for (idx, &lp_id) in top_face.loops.iter().enumerate().skip(1) {
        let cs = &b.lp(lp_id).coedges;
        if let &[ca, cb] = cs.as_slice() {
            let ea = b.coedge(ca).edge;
            let eb = b.coedge(cb).edge;
            if (ea == e0 && eb == e1) || (ea == e1 && eb == e0) {
                hole_idx = Some(idx);
                break;
            }
        }
    }
    let Some(hole_idx) = hole_idx else {
        return Fallback::NotApplicable;
    };
    let hole_coedges = &b.lp(top_face.loops[hole_idx]).coedges;
    // Reverse order of the CW inner hole loop on `top_face` to obtain CCW pocket curves `[C_0, C_1]`.
    let pocket_cids = [hole_coedges[1], hole_coedges[0]];
    let mut wall_ids = [top_id; 2];
    let mut cubics = Vec::with_capacity(2);
    for (i, &cid) in pocket_cids.iter().enumerate() {
        let Some(partner) = b.partner(cid) else {
            return Fallback::NotApplicable;
        };
        let wid = b.coedge_face(partner);
        if wid == top_id || !is_vertical_cubic_wall(b, wid, &basis) {
            return Fallback::NotApplicable;
        }
        wall_ids[i] = wid;
        let co = b.coedge(cid);
        let edge = b.edge(co.edge);
        let Some(curve) = edge.curve.as_ref() else {
            return Fallback::NotApplicable;
        };
        // `co` runs CW around the pocket on `top_face`; reversing it gives CCW around the pocket.
        let Some(poly) = extract_planar_cubic(curve, edge.range, !co.reversed, &basis, 0.) else {
            return Fallback::NotApplicable;
        };
        cubics.push(poly);
    }
    if wall_ids[0] == wall_ids[1] {
        return Fallback::NotApplicable;
    }
    let [c0, c1]: [PlanarCubic; 2] = cubics.try_into().ok().unwrap();

    // Verify closed 2-curve pocket loop with genuine sharp corners at both tips.
    if c0.eval(c0.h).dist(c1.eval(0.)) > LINEAR || c1.eval(c1.h).dist(c0.eval(0.)) > LINEAR {
        return Fallback::NotApplicable;
    }
    let sharp = |a: &PlanarCubic, b: &PlanarCubic| -> bool {
        let ta = a.d1(a.h);
        let tb = b.d1(0.);
        let na = ta.norm();
        let nb = tb.norm();
        na > 1e-12 && nb > 1e-12 && cross2(ta / na, tb / nb) > 1e-4
    };
    if !sharp(&c0, &c1) || !sharp(&c1, &c0) {
        return Fallback::NotApplicable;
    }

    // 3. Locate the planar face closing the bottom of `wall_ids`: either a blind pocket floor
    //    (single loop, normal `+axis`) or a through-pocket underside face (`>= 2` loops, normal `-axis`).
    enum BottomKind {
        BlindFloor { face_id: FaceId },
        ThroughFace { face_id: FaceId, hole_idx: usize },
    }
    let matches_wall_pair = |lp_id: springrep::topo::LoopId| -> bool {
        let cs = &b.lp(lp_id).coedges;
        if cs.len() != 2 {
            return false;
        }
        let mut seen = [false, false];
        for &c in cs {
            if let Some(partner) = b.partner(c) {
                let pf = b.coedge_face(partner);
                if pf == wall_ids[0] {
                    seen[0] = true;
                } else if pf == wall_ids[1] {
                    seen[1] = true;
                }
            }
        }
        seen[0] && seen[1]
    };
    let mut bottom_candidates = b.face_ids().filter_map(|fid| {
        if fid == top_id || fid == wall_ids[0] || fid == wall_ids[1] {
            return None;
        }
        let f = b.face(fid);
        let Surface::Plane(p) = &f.surface else {
            return None;
        };
        let n_dot = util::plane_normal(f, p).dot(basis.axis);
        if n_dot >= 1. - 1e-10 && f.loops.len() == 1 && matches_wall_pair(f.loops[0]) {
            return Some(BottomKind::BlindFloor { face_id: fid });
        }
        if n_dot <= -1. + 1e-10 && f.loops.len() >= 2 {
            let idx = f
                .loops
                .iter()
                .enumerate()
                .skip(1)
                .find_map(|(i, &lp_id)| matches_wall_pair(lp_id).then_some(i))?;
            return Some(BottomKind::ThroughFace {
                face_id: fid,
                hole_idx: idx,
            });
        }
        None
    });
    let Some(bottom_kind) = bottom_candidates.next() else {
        return Fallback::NotApplicable;
    };
    if bottom_candidates.next().is_some() {
        return Fallback::NotApplicable;
    }
    let floor_id = match bottom_kind {
        BottomKind::BlindFloor { face_id } | BottomKind::ThroughFace { face_id, .. } => face_id,
    };
    let Surface::Plane(floor_plane) = &b.face(floor_id).surface else {
        return Fallback::NotApplicable;
    };
    let z_floor = (floor_plane.frame.origin - basis.origin).dot(basis.axis);
    let depth = -z_floor;
    if depth <= LINEAR {
        return Fallback::NotApplicable;
    }

    // Confirm each pocket wall is a clean 4-edge face partnering exclusively with
    // `top_id` (1), `floor_id` (1), and the opposing wall `wall_ids[1 - i]` (2).
    for (i, &wid) in wall_ids.iter().enumerate() {
        let other_wid = wall_ids[1 - i];
        let wf = b.face(wid);
        if wf.loops.len() != 1 || b.lp(wf.loops[0]).coedges.len() != 4 {
            return Fallback::NotApplicable;
        }
        let (mut n_top, mut n_floor, mut n_other) = (0usize, 0usize, 0usize);
        for &cid in &b.lp(wf.loops[0]).coedges {
            let Some(partner) = b.partner(cid) else {
                return Fallback::NotApplicable;
            };
            let pf = b.coedge_face(partner);
            if pf == top_id {
                n_top += 1;
            } else if pf == floor_id {
                n_floor += 1;
            } else if pf == other_wid {
                n_other += 1;
            } else {
                return Fallback::NotApplicable;
            }
        }
        if n_top != 1 || n_floor != 1 || n_other != 2 {
            return Fallback::NotApplicable;
        }
    }

    // Partition `top_face`'s other loops into its unique CCW outer loop and any sibling inner holes.
    let mut outer_poly = None;
    let mut sibling_holes = Vec::new();
    for (idx, &lp_id) in top_face.loops.iter().enumerate() {
        if idx == hole_idx {
            continue;
        }
        let Some(poly) = sample_loop_2d(b, lp_id, &basis) else {
            return Fallback::NotApplicable;
        };
        if signed_area_2d(&poly) > 0. {
            if outer_poly.is_some() {
                return Fallback::NotApplicable;
            }
            outer_poly = Some(poly);
        } else {
            sibling_holes.push(poly);
        }
    }
    let Some(outer_poly) = outer_poly else {
        return Fallback::NotApplicable;
    };

    // From this point on, the solid matches a 2-cubic sharp-tip pocket; build the mitered fillet.
    let build = || -> StepResult<Brep> {
        if depth <= r + LINEAR {
            return Err("fillet radius exceeds pocket depth".into());
        }

        // Adapt grid resolution until exact rolling-ball surface error < LINEAR / 2 everywhere.
        let mut fitted = None;
        for (nu, nv) in [(24usize, 24usize), (40, 28), (56, 36), (72, 44)] {
            let v_params = refined_params(nv);
            let Some(tip0) = solve_miter_tip(&c0, &c1, r, &v_params) else {
                return Err("mitered pocket fillet fails at tip".into());
            };
            let Some(tip1) = solve_miter_tip(&c1, &c0, r, &v_params) else {
                return Err("mitered pocket fillet fails at tip".into());
            };

            // Verify every slice has positive parameter span between its two miter tips.
            let span_tol0 = 1e-6 * c0.h.max(1.);
            let span_tol1 = 1e-6 * c1.h.max(1.);
            let mut valid_span = true;
            for q in 0..v_params.len() {
                if tip0[q].0 <= tip1[q].1 + span_tol0 || tip1[q].0 <= tip0[q].1 + span_tol1 {
                    valid_span = false;
                    break;
                }
            }
            if !valid_span {
                return Err("fillet radius consumes pocket wall".into());
            }

            // Wall 0 runs CW from tip0 (`c0.h` -> `tip0[q].0`) down to tip1 (`0` -> `tip1[q].1`).
            // Wall 1 runs CW from tip1 (`c1.h` -> `tip1[q].0`) down to tip0 (`0` -> `tip0[q].1`).
            let build_surf = |c: &PlanarCubic,
                              t_start_cw: &[f64],
                              t_end_cw: &[f64],
                              m_start_cw: &[Vec2],
                              m_end_cw: &[Vec2]|
             -> Option<(NurbsSurface, Vec<Vec3>, Vec<f64>)> {
                let u_params = refined_u_params(nu, c, t_start_cw, t_end_cw);
                let nu_pts = u_params.len();
                let nv_pts = v_params.len();
                let mut grid = vec![vec![Vec3::ZERO; nv_pts]; nu_pts];
                for (q, &vq) in v_params.iter().enumerate() {
                    let th = vq * FRAC_PI_2;
                    let d = r * (1. - th.cos());
                    let z = -r + r * th.sin();
                    for (p, &up) in u_params.iter().enumerate() {
                        let pt2 = if p == 0 {
                            m_start_cw[q]
                        } else if p + 1 == nu_pts {
                            m_end_cw[q]
                        } else {
                            let t = t_start_cw[q] * (1. - up) + t_end_cw[q] * up;
                            c.offset_and_d1(t, d)?.0
                        };
                        grid[p][q] = basis.to_3d(pt2, z);
                    }
                }
                let surf = interpolate_bicubic(&grid, &u_params, &v_params)?;
                // Verify geometric rolling-ball accuracy using full second-order Newton
                // projection onto O(t) = (C(t) + r N(t), -r) (exact perpendicular error
                // |dist(got, O(t*)) - r|, singularity-free at θ = 0 and θ = π/2).
                let check_point = |u: f64, v: f64, t_init: f64| -> bool {
                    let got = surf.eval(u, v);
                    let got_2d = basis.to_2d(got);
                    let mut t = t_init;
                    for _ in 0..8 {
                        let Some((c1, n, kappa)) = c.normal_and_kappa(t) else {
                            return false;
                        };
                        let factor = 1. + r * kappa;
                        if !factor.is_finite() || factor <= 0.05 {
                            return false;
                        }
                        let o2 = c.eval(t) + n * r;
                        let do2 = c1 * factor;
                        let diff = o2 - got_2d;
                        let grad = diff.dot(do2);
                        let gn = do2.dot(do2);
                        let full = gn - diff.dot(n) * factor * kappa * c1.dot(c1);
                        let denom = if full > 1e-24 { full } else { gn };
                        if denom <= 1e-24 {
                            break;
                        }
                        let step = grad / denom;
                        t -= step;
                        if step.abs() <= 1e-13 * c.h.max(1.) {
                            break;
                        }
                    }
                    let Some((o2, _, _)) = c.offset_and_d1(t, r) else {
                        return false;
                    };
                    let center = basis.to_3d(o2, -r);
                    (got.dist(center) - r).abs() <= LINEAR * 0.5
                };
                for q in 0..nv_pts - 1 {
                    let v = 0.5 * (v_params[q] + v_params[q + 1]);
                    let t_s = 0.5 * (t_start_cw[q] + t_start_cw[q + 1]);
                    let t_e = 0.5 * (t_end_cw[q] + t_end_cw[q + 1]);
                    // Check interior cell midpoints and both miter-crease boundaries (u = 0, u = 1).
                    if !check_point(0., v, t_s) || !check_point(1., v, t_e) {
                        return None;
                    }
                    for p in 0..nu_pts - 1 {
                        let u = 0.5 * (u_params[p] + u_params[p + 1]);
                        if !check_point(u, v, t_s * (1. - u) + t_e * u) {
                            return None;
                        }
                    }
                }
                // Check bottom wall seam (v = 0) and top lip (v = 1) midpoints directly.
                for p in 0..nu_pts - 1 {
                    let u = 0.5 * (u_params[p] + u_params[p + 1]);
                    let t0 = t_start_cw[0] * (1. - u) + t_end_cw[0] * u;
                    let t1 = t_start_cw[nv_pts - 1] * (1. - u) + t_end_cw[nv_pts - 1] * u;
                    if !check_point(u, 0., t0) || !check_point(u, 1., t1) {
                        return None;
                    }
                }
                // Extract the bottom edge (`v = 0`) control points & u_knots for bit-exact wall sewing.
                let u_knots = surf.knots().0.to_vec();
                let nu_cp = surf.knots().0.len() - 4;
                let nv_cp = surf.knots().1.len() - 4;
                let cp = surf.control_points();
                let bottom_poles: Vec<Vec3> = (0..nu_cp).map(|p| cp[p * nv_cp]).collect();
                Some((surf, bottom_poles, u_knots))
            };

            let t0_s: Vec<f64> = tip0.iter().map(|x| x.0).collect();
            let t0_e: Vec<f64> = tip1.iter().map(|x| x.1).collect();
            let m0_s: Vec<Vec2> = tip0.iter().map(|x| x.2).collect();
            let m0_e: Vec<Vec2> = tip1.iter().map(|x| x.2).collect();

            let t1_s: Vec<f64> = tip1.iter().map(|x| x.0).collect();
            let t1_e: Vec<f64> = tip0.iter().map(|x| x.1).collect();
            let m1_s: Vec<Vec2> = tip1.iter().map(|x| x.2).collect();
            let m1_e: Vec<Vec2> = tip0.iter().map(|x| x.2).collect();

            if let (Some(s0), Some(s1)) = (
                build_surf(&c0, &t0_s, &t0_e, &m0_s, &m0_e),
                build_surf(&c1, &t1_s, &t1_e, &m1_s, &m1_e),
            ) {
                fitted = Some((s0, s1));
                break;
            }
        }
        let Some(((surf0, bot0, uk0), (surf1, bot1, uk1))) = fitted else {
            return Err("mitered pocket fillet surface fit exceeded tolerance".into());
        };

        // Verify expanded top lip stays strictly inside `top_face`'s outer loop, strictly outside
        // every sibling hole, swallows neither outer notches nor sibling holes, and crosses no edge.
        let mut lip_poly = Vec::new();
        for surf in [&surf0, &surf1] {
            let eval = |u: f64| basis.to_2d(surf.eval(u, 1.));
            let p0 = eval(0.);
            let p1 = eval(1.);
            sample_curve_2d_adaptive(&eval, (0., p0), (1., p1), 0.5 * LINEAR, 0, &mut lip_poly);
        }
        if lip_poly.len() < 3 {
            return Err("degenerate fillet top lip".into());
        }
        let clearance = 10. * LINEAR;
        for &lip_pt in &lip_poly {
            let (inside_outer, dist_outer) = classify_point_in_poly(&outer_poly, lip_pt);
            if !inside_outer || dist_outer <= clearance {
                return Err("fillet exceeds pocket clearance".into());
            }
            for hole in &sibling_holes {
                let (inside_hole, dist_hole) = classify_point_in_poly(hole, lip_pt);
                if inside_hole || dist_hole <= clearance {
                    return Err("fillet exceeds pocket clearance".into());
                }
            }
        }
        for &pt in &outer_poly {
            let (inside_lip, dist_lip) = classify_point_in_poly(&lip_poly, pt);
            if inside_lip || dist_lip <= clearance {
                return Err("fillet exceeds pocket clearance".into());
            }
        }
        if polylines_intersect_2d(&lip_poly, &outer_poly) {
            return Err("fillet exceeds pocket clearance".into());
        }
        for hole in &sibling_holes {
            for &pt in hole {
                let (inside_lip, dist_lip) = classify_point_in_poly(&lip_poly, pt);
                if inside_lip || dist_lip <= clearance {
                    return Err("fillet exceeds pocket clearance".into());
                }
            }
            if polylines_intersect_2d(&lip_poly, hole) {
                return Err("fillet exceeds pocket clearance".into());
            }
        }

        let mut pieces = Vec::new();
        let mut labels: BTreeMap<String, BTreeSet<FaceName>> = BTreeMap::new();
        let mut next_label = |names: &BTreeSet<FaceName>| -> String {
            let key = format!("f{}", labels.len());
            labels.insert(key.clone(), names.clone());
            key
        };

        let round_names = BTreeSet::from([FaceName::new(name, "round")]);
        let round_lbl0 = next_label(&round_names);
        let round_lbl1 = next_label(&round_names);
        let fillet0 = Piece::whole(surf0, &round_lbl0)?;
        let fillet1 = Piece::whole(surf1, &round_lbl1)?;

        // Build trimmed vertical walls from `z = -depth` up to `z = -r` sharing bit-exact top seams.
        let mut make_wall = |bot_poles: &[Vec3], uk: Vec<f64>, wid: FaceId| -> StepResult<Piece> {
            let mut net = Vec::with_capacity(bot_poles.len() * 2);
            for &p in bot_poles {
                let p2 = basis.to_2d(p);
                net.push(basis.to_3d(p2, -depth));
                net.push(p);
            }
            let surf = NurbsSurface::new(
                (3, 1),
                (uk, vec![0., 0., 1., 1.]),
                (bot_poles.len(), 2),
                net,
                None,
            )?;
            let lbl = next_label(&b.face(wid).names);
            Ok(Piece::whole(surf, &lbl)?)
        };
        let wall0 = make_wall(&bot0, uk0, wall_ids[0])?;
        let wall1 = make_wall(&bot1, uk1, wall_ids[1])?;

        let [wall0_bot, _, _, _] = wall0.loops()[0].as_slice() else {
            return Err("degenerate pocket wall boundary".into());
        };
        let [wall1_bot, _, _, _] = wall1.loops()[0].as_slice() else {
            return Err("degenerate pocket wall boundary".into());
        };
        let [_, _, fillet0_top, _] = fillet0.loops()[0].as_slice() else {
            return Err("degenerate fillet boundary".into());
        };
        let [_, _, fillet1_top, _] = fillet1.loops()[0].as_slice() else {
            return Err("degenerate fillet boundary".into());
        };

        // Bottom closing face at `z = -depth`: either a blind pocket floor or a through-pocket underside face.
        let wall_bottom_loop = vec![reverse_span(wall1_bot), reverse_span(wall0_bot)];
        let floor_lbl = next_label(&b.face(floor_id).names);
        match bottom_kind {
            BottomKind::BlindFloor { .. } => {
                pieces.push(Piece::planar(vec![wall_bottom_loop], &floor_lbl)?);
            }
            BottomKind::ThroughFace {
                hole_idx: b_idx, ..
            } => {
                let bf = b.face(floor_id);
                let mut bottom_loops = Vec::with_capacity(bf.loops.len());
                for (idx, &lp_id) in bf.loops.iter().enumerate() {
                    if idx == b_idx {
                        bottom_loops.push(wall_bottom_loop.clone());
                    } else {
                        let spans: Vec<Span> = b
                            .lp(lp_id)
                            .coedges
                            .iter()
                            .map(|&cid| {
                                edge_span(b, cid).ok_or_else(|| "missing bottom edge".into())
                            })
                            .collect::<StepResult<_>>()?;
                        bottom_loops.push(spans);
                    }
                }
                pieces.push(Piece::planar(bottom_loops, &floor_lbl)?);
            }
        }

        // Top face at `z = 0`: keep all non-pocket loops verbatim, replace pocket loop with CW top lips.
        let mut top_loops = Vec::with_capacity(top_face.loops.len());
        for (idx, &lp_id) in top_face.loops.iter().enumerate() {
            if idx == hole_idx {
                top_loops.push(vec![reverse_span(fillet0_top), reverse_span(fillet1_top)]);
            } else {
                let spans: Vec<Span> = b
                    .lp(lp_id)
                    .coedges
                    .iter()
                    .map(|&cid| edge_span(b, cid).ok_or_else(|| "missing top edge".into()))
                    .collect::<StepResult<_>>()?;
                top_loops.push(spans);
            }
        }
        let top_lbl = next_label(&top_face.names);
        pieces.push(Piece::planar(top_loops, &top_lbl)?);

        pieces.push(wall0);
        pieces.push(wall1);
        pieces.push(fillet0);
        pieces.push(fillet1);

        // Copy all remaining untouched faces of `b` verbatim.
        for fid in b.face_ids() {
            if fid == top_id || fid == floor_id || fid == wall_ids[0] || fid == wall_ids[1] {
                continue;
            }
            let f = b.face(fid);
            let mut loops = Vec::with_capacity(f.loops.len());
            for &lp_id in &f.loops {
                let spans: Vec<Span> = b
                    .lp(lp_id)
                    .coedges
                    .iter()
                    .map(|&cid| edge_span(b, cid).ok_or_else(|| "missing face edge".into()))
                    .collect::<StepResult<_>>()?;
                loops.push(spans);
            }
            let lbl = next_label(&f.names);
            pieces.push(Piece::bounded(f.surface.clone(), loops, &lbl));
        }

        let mut out = sew_valid_solid(&pieces, name, "invalid mitered pocket fillet")?;
        restore_face_names(&mut out, &labels);
        Ok(out)
    };
    Fallback::from_result(build())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parabolic_miter_surface_converges_within_tolerance() {
        let basis = Basis::from_axis(Vec3::ZERO, Vec3::Z).unwrap();
        let c0 = PlanarCubic::from_single(PolyCubic {
            h: 10.,
            p: Vec2::new(5., 0.),
            v: Vec2::new(-1., 1.),
            e: Vec2::new(0., -0.2),
            j: Vec2::ZERO,
        });
        let c1 = PlanarCubic::from_single(PolyCubic {
            h: 10.,
            p: Vec2::new(-5., 0.),
            v: Vec2::new(1., -1.),
            e: Vec2::new(0., 0.2),
            j: Vec2::ZERO,
        });
        let r = 1.0;
        let u_params = refined_params(40);
        let v_params = refined_params(28);
        let tip0 = solve_miter_tip(&c0, &c1, r, &v_params).expect("tip0");
        let tip1 = solve_miter_tip(&c1, &c0, r, &v_params).expect("tip1");
        // Verify top-lip miter tip lies symmetrically on y = 0 with x > 5.
        let top_tip = tip0.last().unwrap().2;
        assert!(top_tip.y.abs() < 1e-10);
        assert!(top_tip.x < -5. && top_tip.x > -6.5);
        assert!((tip1.last().unwrap().2.x + top_tip.x).abs() < 1e-10);

        let t0_s: Vec<f64> = tip0.iter().map(|x| x.0).collect();
        let t0_e: Vec<f64> = tip1.iter().map(|x| x.1).collect();
        let m0_s: Vec<Vec2> = tip0.iter().map(|x| x.2).collect();
        let m0_e: Vec<Vec2> = tip1.iter().map(|x| x.2).collect();
        let nu_pts = u_params.len();
        let nv_pts = v_params.len();
        let mut grid = vec![vec![Vec3::ZERO; nv_pts]; nu_pts];
        for (q, &vq) in v_params.iter().enumerate() {
            let th = vq * FRAC_PI_2;
            let d = r * (1. - th.cos());
            let z = -r + r * th.sin();
            for (p, &up) in u_params.iter().enumerate() {
                let pt2 = if p == 0 {
                    m0_s[q]
                } else if p + 1 == nu_pts {
                    m0_e[q]
                } else {
                    let t = t0_s[q] * (1. - up) + t0_e[q] * up;
                    c0.offset_and_d1(t, d).unwrap().0
                };
                grid[p][q] = basis.to_3d(pt2, z);
            }
        }
        let surf = interpolate_bicubic(&grid, &u_params, &v_params).expect("interp");
        let mut max_err = 0.0_f64;
        for q in 0..nv_pts - 1 {
            let v = 0.5 * (v_params[q] + v_params[q + 1]);
            let t_s = 0.5 * (t0_s[q] + t0_s[q + 1]);
            let t_e = 0.5 * (t0_e[q] + t0_e[q + 1]);
            for p in 0..nu_pts - 1 {
                let u = 0.5 * (u_params[p] + u_params[p + 1]);
                let got = surf.eval(u, v);
                let got_2d = basis.to_2d(got);
                let mut t = t_s * (1. - u) + t_e * u;
                for _ in 0..6 {
                    let (o2, do2, _) = c0.offset_and_d1(t, r).unwrap();
                    let denom = do2.dot(do2);
                    if denom <= 1e-24 {
                        break;
                    }
                    t -= (o2 - got_2d).dot(do2) / denom;
                }
                let (o2, _, _) = c0.offset_and_d1(t, r).unwrap();
                let center = basis.to_3d(o2, -r);
                max_err = max_err.max((got.dist(center) - r).abs());
            }
        }
        assert!(max_err < LINEAR * 0.5, "max_err = {max_err:.3e}");
    }

    #[test]
    fn multi_span_spline_miter_accuracy() {
        let basis = Basis::from_axis(Vec3::ZERO, Vec3::Z).unwrap();
        let pts0 = [
            Vec3::new(5., 0., 0.),
            Vec3::new(2.5, 1.875, 0.),
            Vec3::new(0., 2.5, 0.),
            Vec3::new(-2.5, 1.875, 0.),
            Vec3::new(-5., 0., 0.),
        ];
        let pts1: Vec<Vec3> = pts0
            .iter()
            .rev()
            .map(|p| Vec3::new(p.x, -p.y, 0.))
            .collect();
        let bs0 = BSpline::interpolate(&pts0).unwrap();
        let bs1 = BSpline::interpolate(&pts1).unwrap();
        let r0 = (*bs0.knots().first().unwrap(), *bs0.knots().last().unwrap());
        let r1 = (*bs1.knots().first().unwrap(), *bs1.knots().last().unwrap());
        let s0 = Curve::BSpline(bs0);
        let s1 = Curve::BSpline(bs1);
        let c0 = extract_planar_cubic(&s0, r0, false, &basis, 0.).unwrap();
        let c1 = extract_planar_cubic(&s1, r1, false, &basis, 0.).unwrap();
        let r = 1.0;
        let v_params = refined_params(36);
        let tip0 = solve_miter_tip(&c0, &c1, r, &v_params).expect("tip0");
        let tip1 = solve_miter_tip(&c1, &c0, r, &v_params).expect("tip1");
        let t0_s: Vec<f64> = tip0.iter().map(|x| x.0).collect();
        let t0_e: Vec<f64> = tip1.iter().map(|x| x.1).collect();
        let m0_s: Vec<Vec2> = tip0.iter().map(|x| x.2).collect();
        let m0_e: Vec<Vec2> = tip1.iter().map(|x| x.2).collect();
        let u_params = refined_u_params(56, &c0, &t0_s, &t0_e);
        let nu_pts = u_params.len();
        let nv_pts = v_params.len();
        let mut grid = vec![vec![Vec3::ZERO; nv_pts]; nu_pts];
        for (q, &vq) in v_params.iter().enumerate() {
            let th = vq * FRAC_PI_2;
            let d = r * (1. - th.cos());
            let z = -r + r * th.sin();
            for (p, &up) in u_params.iter().enumerate() {
                let pt2 = if p == 0 {
                    m0_s[q]
                } else if p + 1 == nu_pts {
                    m0_e[q]
                } else {
                    let t = t0_s[q] * (1. - up) + t0_e[q] * up;
                    c0.offset_and_d1(t, d).unwrap().0
                };
                grid[p][q] = basis.to_3d(pt2, z);
            }
        }
        let surf = interpolate_bicubic(&grid, &u_params, &v_params).expect("interp");
        let mut max_err = 0.0_f64;
        let mut worst = (0usize, 0usize);
        for q in 0..nv_pts - 1 {
            let v = 0.5 * (v_params[q] + v_params[q + 1]);
            let t_s = 0.5 * (t0_s[q] + t0_s[q + 1]);
            let t_e = 0.5 * (t0_e[q] + t0_e[q + 1]);
            for p in 0..nu_pts - 1 {
                let u = 0.5 * (u_params[p] + u_params[p + 1]);
                let got = surf.eval(u, v);
                let got_2d = basis.to_2d(got);
                let mut t = t_s * (1. - u) + t_e * u;
                for _ in 0..6 {
                    let (o2, do2, _) = c0.offset_and_d1(t, r).unwrap();
                    let denom = do2.dot(do2);
                    if denom <= 1e-24 {
                        break;
                    }
                    t -= (o2 - got_2d).dot(do2) / denom;
                }
                let (o2, _, _) = c0.offset_and_d1(t, r).unwrap();
                let center = basis.to_3d(o2, -r);
                let err = (got.dist(center) - r).abs();
                if err > max_err {
                    max_err = err;
                    worst = (p, q);
                }
            }
        }
        assert!(
            max_err < LINEAR * 0.5,
            "spans={} max_err={max_err:.3e} worst={worst:?}",
            c0.spans.len()
        );
    }
}
