//! Smooth multi-section circular lofts and exact analytic two-section circular lofts (#114).
//!
//! For all-circle lofts:
//! - Two coaxial circles (or 3+ coaxial circles with collinear radii) lower directly to exact
//!   analytic `springrep::primitive::cylinder` or `cone` solids with `start`/`end`/`side` names.
//! - Multi-section (`n >= 3`) circular lofts (and non-coaxial or tilted two-section circular
//!   lofts) are constructed as three 120-degree degree-`(2, p_v)` rational NURBS patches with
//!   constant circumferential weights `[1.0, 0.5, 1.0]` and exact clamped not-a-knot B-spline
//!   interpolation across sections (`p_v = (n - 1).min(3)`): quadratic Bezier for `n = 3` and
//!   `C^2` cubic not-a-knot B-spline with `n - 4` simple interior knots for `n >= 4`.
//! - Parallel section planes use normalized axial plane-offset parameterization so every
//!   `v = const` isoparametric curve lies in a plane parallel to the sections and forms an exact
//!   circle of center `C(v)` and radius `R(v)`. Tilted planes use normalized cumulative center
//!   chord length with rotation-minimizing parallel transport of the section basis.

use std::f64::consts::{FRAC_PI_3, TAU};

use springrep::geom::{NurbsSurface, Surface};
use springrep::math::{Frame, Vec3};
use springrep::sew::{Piece, Span};
use springrep::topo::{Brep, FaceName};

use super::{StepResult, circle_section};
use crate::ir::Section;

struct CircleStation {
    center: Vec3,
    radius: f64,
    normal: Vec3,
    e1: Vec3,
    e2: Vec3,
}

/// Evaluate all B-spline basis functions of `degree` on clamped `knots` at `t`.
pub(super) fn bspline_basis(degree: usize, knots: &[f64], t: f64) -> Vec<f64> {
    let n = knots.len() - degree - 1;
    let end = knots[n];
    let mut b: Vec<f64> = (0..knots.len() - 1)
        .map(|i| {
            let inside = knots[i] <= t && t < knots[i + 1];
            let at_end = t >= end && knots[i] < end && knots[i + 1] >= end;
            if inside || at_end { 1.0 } else { 0.0 }
        })
        .collect();
    for d in 1..=degree {
        for i in 0..knots.len() - 1 - d {
            let l = knots[i + d] - knots[i];
            let r = knots[i + d + 1] - knots[i + 1];
            let a = if l > 0.0 {
                (t - knots[i]) / l * b[i]
            } else {
                0.0
            };
            let c = if r > 0.0 {
                (knots[i + d + 1] - t) / r * b[i + 1]
            } else {
                0.0
            };
            b[i] = a + c;
        }
    }
    b.truncate(n);
    b
}

/// Clamped not-a-knot knot vector on `params` (strictly increasing in `[0, 1]`).
pub(super) fn not_a_knot_vector(params: &[f64]) -> (usize, Vec<f64>) {
    let n = params.len();
    let p = (n - 1).min(3);
    let mut knots = vec![params[0]; p + 1];
    if p == 3 && n > 4 {
        knots.extend_from_slice(&params[2..n - 2]);
    }
    knots.extend(std::iter::repeat_n(params[n - 1], p + 1));
    (p, knots)
}

/// Dense LU factorization with partial pivoting for small collocation systems.
pub(super) struct DenseLu {
    n: usize,
    lu: Vec<f64>,
    piv: Vec<usize>,
}

impl DenseLu {
    pub(super) fn factor(mut a: Vec<f64>, n: usize) -> Option<Self> {
        let mut piv: Vec<usize> = (0..n).collect();
        for k in 0..n {
            let mut best = k;
            let mut best_val = a[k * n + k].abs();
            for i in (k + 1)..n {
                let v = a[i * n + k].abs();
                if v > best_val {
                    best_val = v;
                    best = i;
                }
            }
            if best_val <= 1e-14 || !best_val.is_finite() {
                return None;
            }
            if best != k {
                piv.swap(k, best);
                for j in 0..n {
                    a.swap(k * n + j, best * n + j);
                }
            }
            let diag = a[k * n + k];
            for i in (k + 1)..n {
                let f = a[i * n + k] / diag;
                a[i * n + k] = f;
                for j in (k + 1)..n {
                    a[i * n + j] -= f * a[k * n + j];
                }
            }
        }
        Some(Self { n, lu: a, piv })
    }

    pub(super) fn solve_scalar(&self, rhs: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut x: Vec<f64> = self.piv.iter().map(|&p| rhs[p]).collect();
        for i in 0..n {
            for j in 0..i {
                x[i] -= self.lu[i * n + j] * x[j];
            }
        }
        for i in (0..n).rev() {
            for j in (i + 1)..n {
                x[i] -= self.lu[i * n + j] * x[j];
            }
            x[i] /= self.lu[i * n + i];
        }
        x
    }

    pub(super) fn solve_vec3(&self, rhs: &[Vec3]) -> Vec<Vec3> {
        let xs = self.solve_scalar(&rhs.iter().map(|p| p.x).collect::<Vec<_>>());
        let ys = self.solve_scalar(&rhs.iter().map(|p| p.y).collect::<Vec<_>>());
        let zs = self.solve_scalar(&rhs.iter().map(|p| p.z).collect::<Vec<_>>());
        (0..self.n)
            .map(|i| Vec3::new(xs[i], ys[i], zs[i]))
            .collect()
    }
}

fn eval_scalar_spline(degree: usize, knots: &[f64], ctrl: &[f64], t: f64) -> f64 {
    bspline_basis(degree, knots, t)
        .iter()
        .zip(ctrl)
        .map(|(&b, &c)| b * c)
        .sum()
}

fn eval_scalar_deriv(degree: usize, knots: &[f64], ctrl: &[f64], t: f64) -> f64 {
    if degree == 0 {
        return 0.0;
    }
    let dctrl: Vec<f64> = (0..ctrl.len() - 1)
        .map(|i| {
            let denom = knots[i + degree + 1] - knots[i + 1];
            if denom > 0.0 {
                degree as f64 * (ctrl[i + 1] - ctrl[i]) / denom
            } else {
                0.0
            }
        })
        .collect();
    eval_scalar_spline(degree - 1, &knots[1..knots.len() - 1], &dctrl, t)
}

fn eval_vec3_spline(degree: usize, knots: &[f64], ctrl: &[Vec3], t: f64) -> Vec3 {
    bspline_basis(degree, knots, t)
        .iter()
        .zip(ctrl)
        .fold(Vec3::ZERO, |acc, (&b, &c)| acc + c * b)
}

/// Rotate vector `v` by the minimal rotation carrying unit `from` to unit `to`.
fn parallel_transport(v: Vec3, from: Vec3, to: Vec3) -> Vec3 {
    let axis = from.cross(to);
    let sin_a = axis.norm();
    let cos_a = from.dot(to);
    let raw = if sin_a <= 1e-12 {
        v
    } else {
        v * cos_a + axis.cross(v) + axis * (axis.dot(v) / (1.0 + cos_a))
    };
    let proj = raw - to * raw.dot(to);
    proj.unit().unwrap_or_else(|| arbitrary_perp(to))
}

fn arbitrary_perp(n: Vec3) -> Vec3 {
    let seed = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    (seed - n * seed.dot(n)).unit().unwrap_or(Vec3::Z)
}

pub(super) fn reverse_span(s: &Span) -> Span {
    Span::new(s.curve.clone(), s.t1, s.t0)
}

fn normalize_analytic_loft_names(solid: &mut Brep, feature: &str) {
    solid.rename_faces(|n| {
        if n.feature != feature {
            return vec![n.clone()];
        }
        let role = match n.face.as_str() {
            "bottom" | "start" => FaceName::START,
            "top" | "end" => FaceName::END,
            "side" => FaceName::SIDE,
            other => {
                return vec![
                    FaceName::new(feature, FaceName::SIDE),
                    FaceName::new(feature, other),
                ];
            }
        };
        vec![FaceName::new(feature, role)]
    });
}

struct ParsedStations {
    stations: Vec<CircleStation>,
    parallel: bool,
    params: Vec<f64>,
}

fn parse_stations(items: &[(Frame, &Section)]) -> Option<StepResult<ParsedStations>> {
    if items.len() < 2 {
        return None;
    }
    let mut raw = Vec::with_capacity(items.len());
    for (frame, section) in items {
        let (c2, r) = circle_section(section)?;
        raw.push((*frame, c2, r));
    }

    for (_, _, r) in &raw {
        if !r.is_finite() || *r <= springrep::tol::LINEAR {
            return Some(Err("circular loft requires positive radii".into()));
        }
    }

    let centers: Vec<Vec3> = raw.iter().map(|(f, c2, _)| f.at(c2[0], c2[1])).collect();
    let Some(along) = (centers[centers.len() - 1] - centers[0]).unit() else {
        return Some(Err("a loft's first and last sections share a centre".into()));
    };

    for (f, _, _) in &raw {
        if f.z.dot(along).abs() <= springrep::tol::ANGULAR {
            return Some(Err(
                "a loft section's plane contains the loft direction".into()
            ));
        }
    }

    let n0_ref = raw[0].0.z;
    let parallel = raw
        .iter()
        .all(|(f, _, _)| f.z.cross(n0_ref).norm() <= springrep::tol::ANGULAR);

    let mut normals = Vec::with_capacity(raw.len());
    if parallel {
        let dir_n = if n0_ref.dot(along) >= 0.0 {
            n0_ref
        } else {
            -n0_ref
        };
        let offsets: Vec<f64> = centers
            .iter()
            .map(|&c| (c - centers[0]).dot(dir_n))
            .collect();
        if !offsets
            .windows(2)
            .all(|w| w[1] - w[0] > springrep::tol::LINEAR)
        {
            return Some(Err(
                "a loft's parallel sections do not come in order across their planes".into(),
            ));
        }
        normals.resize(raw.len(), dir_n);
    } else {
        let first_n = if n0_ref.dot(along) >= 0.0 {
            n0_ref
        } else {
            -n0_ref
        };
        normals.push(first_n);
        for k in 1..raw.len() {
            let prev = normals[k - 1];
            let cand = raw[k].0.z;
            let step = centers[k] - centers[k - 1];
            let nk = if cand.dot(prev).abs() <= springrep::tol::ANGULAR {
                if step.dot(cand) >= 0.0 { cand } else { -cand }
            } else if cand.dot(prev) >= 0.0 {
                cand
            } else {
                -cand
            };
            if step.norm() <= springrep::tol::LINEAR
                || step.dot(prev) <= springrep::tol::LINEAR
                || step.dot(nk) <= springrep::tol::LINEAR
            {
                return Some(Err(
                    "a loft's sections do not advance cleanly along the loft".into(),
                ));
            }
            normals.push(nk);
        }
    }

    // Build rotation-minimizing orthonormal frames along the loft.
    let x0 = raw[0].0.x;
    let e1_0 = (x0 - normals[0] * x0.dot(normals[0]))
        .unit()
        .unwrap_or_else(|| arbitrary_perp(normals[0]));
    let e2_0 = normals[0].cross(e1_0);

    let mut stations = Vec::with_capacity(raw.len());
    stations.push(CircleStation {
        center: centers[0],
        radius: raw[0].2,
        normal: normals[0],
        e1: e1_0,
        e2: e2_0,
    });
    for k in 1..raw.len() {
        let prev = &stations[k - 1];
        let nk = normals[k];
        let e1 = if parallel {
            prev.e1
        } else {
            parallel_transport(prev.e1, prev.normal, nk)
        };
        let e2 = nk.cross(e1);
        stations.push(CircleStation {
            center: centers[k],
            radius: raw[k].2,
            normal: nk,
            e1,
            e2,
        });
    }

    // Spanwise station parameters in [0, 1].
    let params = if parallel {
        let dir_n = stations[0].normal;
        let total = (stations[stations.len() - 1].center - stations[0].center).dot(dir_n);
        if total <= springrep::tol::LINEAR {
            return Some(Err("a loft has zero axial span".into()));
        }
        let mut ts: Vec<f64> = stations
            .iter()
            .map(|s| ((s.center - stations[0].center).dot(dir_n) / total).clamp(0.0, 1.0))
            .collect();
        ts[0] = 0.0;
        *ts.last_mut().unwrap() = 1.0;
        ts
    } else {
        let mut acc = vec![0.0; stations.len()];
        for k in 1..stations.len() {
            acc[k] = acc[k - 1] + (stations[k].center - stations[k - 1].center).norm();
        }
        let total = *acc.last().unwrap();
        if total <= springrep::tol::LINEAR {
            return Some(Err("a loft has zero chord span".into()));
        }
        let mut ts: Vec<f64> = acc.iter().map(|&d| (d / total).clamp(0.0, 1.0)).collect();
        ts[0] = 0.0;
        *ts.last_mut().unwrap() = 1.0;
        ts
    };

    Some(Ok(ParsedStations {
        stations,
        parallel,
        params,
    }))
}

fn build_from_stations(
    stations: &[CircleStation],
    parallel: bool,
    params: &[f64],
    feature: &str,
) -> StepResult<Brep> {
    build_from_stations_extended(stations, parallel, params, feature, 0.0, 0.0)
}

/// Build a degree-(2, 1) cylindrical extension collar around a circular end station so
/// an open-ended cavity tool pierces the stock cap cleanly without coplanar grazing.
fn build_end_extension_sides(
    st: &CircleStation,
    shift: Vec3,
    is_start: bool,
) -> StepResult<(Vec<Piece>, Vec<Span>)> {
    let u_knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let v_knots = vec![0.0, 0.0, 1.0, 1.0];
    let c_a = if is_start {
        st.center + shift
    } else {
        st.center
    };
    let c_b = if is_start {
        st.center
    } else {
        st.center + shift
    };

    let mut pieces = Vec::with_capacity(3);
    let mut cap_spans = Vec::with_capacity(3);
    for patch in 0..3 {
        let th0 = patch as f64 * (TAU / 3.0);
        let th1 = (patch + 1) as f64 * (TAU / 3.0);
        let th_mid = th0 + FRAC_PI_3;
        let (c0, s0) = (th0.cos(), th0.sin());
        let (cm, sm) = (th_mid.cos(), th_mid.sin());
        let (c1, s1) = (th1.cos(), th1.sin());
        let d0 = (st.e1 * c0 + st.e2 * s0) * st.radius;
        let d1 = (st.e1 * cm + st.e2 * sm) * (2.0 * st.radius);
        let d2 = (st.e1 * c1 + st.e2 * s1) * st.radius;

        let net = vec![c_a + d0, c_b + d0, c_a + d1, c_b + d1, c_a + d2, c_b + d2];
        let weights = vec![1.0, 1.0, 0.5, 0.5, 1.0, 1.0];
        let surf = NurbsSurface::new(
            (2, 1),
            (u_knots.clone(), v_knots.clone()),
            (3, 2),
            net,
            Some(weights),
        )?;
        let piece = Piece::whole(surf, FaceName::SIDE)?;
        let [bot, _, top, _] = piece.loops()[0].as_slice() else {
            return Err("degenerate circular loft extension boundary".into());
        };
        cap_spans.push(if is_start { bot.clone() } else { top.clone() });
        pieces.push(piece);
    }
    Ok((pieces, cap_spans))
}

fn build_from_stations_extended(
    stations: &[CircleStation],
    parallel: bool,
    params: &[f64],
    feature: &str,
    extend_start: f64,
    extend_end: f64,
) -> StepResult<Brep> {
    let n = stations.len();
    if n < 2 {
        return Err("loft requires at least two sections".into());
    }

    // Analytic fast path: coaxial circles with linearly varying (or constant) radius.
    if parallel {
        let c0 = stations[0].center;
        let r0 = stations[0].radius;
        let n0 = stations[0].normal;
        let c_last = stations[n - 1].center;
        let r_last = stations[n - 1].radius;
        let h = (c_last - c0).dot(n0);
        let coaxial = stations.iter().all(|s| {
            let d = s.center - c0;
            (d - n0 * d.dot(n0)).norm() <= springrep::tol::LINEAR
        });
        let linear_radius = stations.iter().zip(params).all(|(s, &t)| {
            let expected = r0 + (r_last - r0) * t;
            (s.radius - expected).abs() <= springrep::tol::LINEAR
        });
        if coaxial && linear_radius && h > springrep::tol::LINEAR {
            if extend_start <= 0.0 && extend_end <= 0.0 {
                let frame = Frame::new(c0, n0, stations[0].e1)?;
                let mut solid = if (r_last - r0).abs() <= springrep::tol::LINEAR {
                    springrep::primitive::cylinder(&frame, r0, h, feature)?
                } else {
                    springrep::primitive::cone(&frame, r0, r_last, h, feature)?
                };
                normalize_analytic_loft_names(&mut solid, feature);
                return Ok(solid);
            }
            let slope = (r_last - r0) / h;
            let min_ext = springrep::tol::LINEAR * 10.0;
            let min_r = springrep::tol::LINEAR * 10.0;
            let max_ext_start = if extend_start <= 0.0 {
                0.0
            } else if slope > 0.0 {
                ((r0 - min_r) / slope).clamp(0.0, extend_start)
            } else {
                extend_start
            };
            let max_ext_end = if extend_end <= 0.0 {
                0.0
            } else if slope < 0.0 {
                ((r_last - min_r) / (-slope)).clamp(0.0, extend_end)
            } else {
                extend_end
            };
            let start_ok = extend_start <= 0.0 || max_ext_start > min_ext;
            let end_ok = extend_end <= 0.0 || max_ext_end > min_ext;
            let r_start = r0 - slope * max_ext_start;
            let r_end = r_last + slope * max_ext_end;
            if start_ok && end_ok && r_start >= min_r && r_end >= min_r {
                let origin = c0 - n0 * max_ext_start;
                let total_h = h + max_ext_start + max_ext_end;
                let frame = Frame::new(origin, n0, stations[0].e1)?;
                let mut solid = if (r_end - r_start).abs() <= springrep::tol::LINEAR {
                    springrep::primitive::cylinder(&frame, r_start, total_h, feature)?
                } else {
                    springrep::primitive::cone(&frame, r_start, r_end, total_h, feature)?
                };
                normalize_analytic_loft_names(&mut solid, feature);
                return Ok(solid);
            }
        }
    }

    // Build exact clamped not-a-knot B-spline collocation matrix along v.
    let (deg_v, v_knots) = not_a_knot_vector(params);
    let mut mat = vec![0.0; n * n];
    for (row, &t) in params.iter().enumerate() {
        let basis = bspline_basis(deg_v, &v_knots, t);
        for (col, &val) in basis.iter().enumerate() {
            mat[row * n + col] = val;
        }
    }
    let lu = DenseLu::factor(mat, n)
        .ok_or_else(|| "singular circular loft interpolation system".to_string())?;

    // Guard against collapsed waist (negative or near-zero interpolated radius) on every
    // station interval (not just knot spans, which omit the second and second-to-last stations).
    let radii_ctrl = lu.solve_scalar(&stations.iter().map(|s| s.radius).collect::<Vec<_>>());
    for span in params.windows(2) {
        for sub in 0..=16 {
            let t = span[0] + (span[1] - span[0]) * (sub as f64 / 16.0);
            if eval_scalar_spline(deg_v, &v_knots, &radii_ctrl, t) <= springrep::tol::LINEAR {
                return Err("smooth circular loft collapses between sections".into());
            }
        }
    }

    // Three 120-degree exact rational quadratic circular arc patches (weights [1, 0.5, 1]).
    let u_knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let mut pieces = Vec::with_capacity(11);
    let mut bottom_spans = Vec::with_capacity(3);
    let mut top_spans = Vec::with_capacity(3);
    for arc_idx in 0..3 {
        let th0 = arc_idx as f64 * (TAU / 3.0);
        let th_mid = th0 + FRAC_PI_3;
        let th1 = (arc_idx + 1) as f64 * (TAU / 3.0);

        let (c0, s0) = (th0.cos(), th0.sin());
        let (cm, sm) = (th_mid.cos(), th_mid.sin());
        let (c1, s1) = (th1.cos(), th1.sin());

        let rail0: Vec<Vec3> = stations
            .iter()
            .map(|st| st.center + (st.e1 * c0 + st.e2 * s0) * st.radius)
            .collect();
        let rail1: Vec<Vec3> = stations
            .iter()
            .map(|st| st.center + (st.e1 * cm + st.e2 * sm) * (2.0 * st.radius))
            .collect();
        let rail2: Vec<Vec3> = stations
            .iter()
            .map(|st| st.center + (st.e1 * c1 + st.e2 * s1) * st.radius)
            .collect();

        let q0 = lu.solve_vec3(&rail0);
        let q1 = lu.solve_vec3(&rail1);
        let q2 = lu.solve_vec3(&rail2);

        // Verify station interpolation accuracy on both boundary rails.
        for (k, &t) in params.iter().enumerate() {
            if eval_vec3_spline(deg_v, &v_knots, &q0, t).dist(rail0[k]) > 1e-9
                || eval_vec3_spline(deg_v, &v_knots, &q2, t).dist(rail2[k]) > 1e-9
            {
                return Err(
                    "smooth circular loft interpolation residual exceeded tolerance".into(),
                );
            }
        }

        let mut net = Vec::with_capacity(3 * n);
        net.extend_from_slice(&q0);
        net.extend_from_slice(&q1);
        net.extend_from_slice(&q2);

        let mut weights = Vec::with_capacity(3 * n);
        weights.extend(std::iter::repeat_n(1.0, n));
        weights.extend(std::iter::repeat_n(0.5, n));
        weights.extend(std::iter::repeat_n(1.0, n));

        let surf = NurbsSurface::new(
            (2, deg_v),
            (u_knots.clone(), v_knots.clone()),
            (3, n),
            net,
            Some(weights),
        )?;
        let piece = Piece::whole(surf, FaceName::SIDE)?;
        let [bot, _, top, _] = piece.loops()[0].as_slice() else {
            return Err("degenerate circular loft patch boundary".into());
        };
        bottom_spans.push(bot.clone());
        top_spans.push(top.clone());
        pieces.push(piece);
    }

    if extend_start > 0.0 {
        let (ext_sides, ext_cap) =
            build_end_extension_sides(&stations[0], -stations[0].normal * extend_start, true)?;
        pieces.extend(ext_sides);
        bottom_spans = ext_cap;
    }
    if extend_end > 0.0 {
        let last = &stations[n - 1];
        let (ext_sides, ext_cap) =
            build_end_extension_sides(last, last.normal * extend_end, false)?;
        pieces.extend(ext_sides);
        top_spans = ext_cap;
    }

    // Start cap at v = 0 (outward normal -n_0 -> reverse bottom spans in reverse arc order).
    let start_loop = vec![
        reverse_span(&bottom_spans[2]),
        reverse_span(&bottom_spans[1]),
        reverse_span(&bottom_spans[0]),
    ];
    // End cap at v = 1 (outward normal +n_{n-1}; Piece::whole top spans run u=1->0, so reverse).
    let end_loop = vec![
        reverse_span(&top_spans[0]),
        reverse_span(&top_spans[1]),
        reverse_span(&top_spans[2]),
    ];

    pieces.push(Piece::planar(vec![start_loop], FaceName::START)?);
    pieces.push(Piece::planar(vec![end_loop], FaceName::END)?);

    let solid = springrep::sew::sew(&pieces, springrep::tol::LINEAR, feature)?;
    if solid.solid_ids().count() != 1 || !springrep::check::check(&solid).is_empty() {
        return Err("invalid smooth circular loft solid".into());
    }
    Ok(solid)
}

/// If every section in `items` is a simple circle, build either an exact analytic
/// cylinder/cone (coaxial linear-radius) or—when `smooth_multi` is true—a smooth
/// `C^2` rational circular loft.
pub(super) fn try_build(
    items: &[(Frame, &Section)],
    smooth_multi: bool,
    feature: &str,
) -> Option<StepResult<Brep>> {
    let parsed = parse_stations(items)?;
    let ParsedStations {
        stations,
        parallel,
        params,
    } = match parsed {
        Ok(v) => v,
        Err(e) => return Some(Err(e)),
    };
    if !smooth_multi && stations.len() >= 3 {
        // Still use exact analytic cylinder/cone when coaxial and linear-radius,
        // otherwise preserve ruled multi-section behavior for subtractive loft cuts.
        let n = stations.len();
        let c0 = stations[0].center;
        let r0 = stations[0].radius;
        let n0 = stations[0].normal;
        let r_last = stations[n - 1].radius;
        let coaxial = parallel
            && stations.iter().all(|s| {
                let d = s.center - c0;
                (d - n0 * d.dot(n0)).norm() <= springrep::tol::LINEAR
            });
        let linear_radius = stations.iter().zip(&params).all(|(s, &t)| {
            let expected = r0 + (r_last - r0) * t;
            (s.radius - expected).abs() <= springrep::tol::LINEAR
        });
        if !(coaxial && linear_radius) {
            return None;
        }
    }
    Some(build_from_stations(&stations, parallel, &params, feature))
}

/// Build the smooth inner cavity tool for `loft_shell` on a multi-section circular loft,
/// offsetting each station's radius by the local meridian normal setback `wall * sqrt(1 + (dR/dz)^2)`.
/// Open ends are extended slightly past the stock end cap so Boolean subtraction pierces cleanly.
pub(super) fn try_build_shell_cavity(
    items: &[(Frame, &Section)],
    wall: f64,
    open_start: bool,
    open_end: bool,
    feature: &str,
) -> Option<StepResult<Brep>> {
    let parsed = parse_stations(items)?;
    Some(parsed.and_then(|mut p| {
        let n = p.stations.len();
        if p.parallel {
            let c0 = p.stations[0].center;
            let n0 = p.stations[0].normal;
            let total_h = (p.stations[n - 1].center - c0).dot(n0);
            let coaxial = p.stations.iter().all(|s| {
                let d = s.center - c0;
                (d - n0 * d.dot(n0)).norm() <= springrep::tol::LINEAR
            });
            if coaxial && total_h > springrep::tol::LINEAR {
                let (deg_v, v_knots) = not_a_knot_vector(&p.params);
                let mut mat = vec![0.0; n * n];
                for (row, &t) in p.params.iter().enumerate() {
                    let basis = bspline_basis(deg_v, &v_knots, t);
                    for (col, &val) in basis.iter().enumerate() {
                        mat[row * n + col] = val;
                    }
                }
                let lu = DenseLu::factor(mat, n)
                    .ok_or_else(|| "singular circular loft shell system".to_string())?;
                let r_ctrl =
                    lu.solve_scalar(&p.stations.iter().map(|s| s.radius).collect::<Vec<_>>());
                for (st, &t) in p.stations.iter_mut().zip(&p.params) {
                    let dr_dz = eval_scalar_deriv(deg_v, &v_knots, &r_ctrl, t) / total_h;
                    let inset = wall * (1.0 + dr_dz * dr_dz).sqrt();
                    st.radius -= inset;
                    if st.radius <= springrep::tol::LINEAR {
                        return Err("inset breaks loft".into());
                    }
                }
                // Verify the interpolated inner cavity remains strictly inside the outer wall
                // and positive across every station interval.
                let inner_r_ctrl =
                    lu.solve_scalar(&p.stations.iter().map(|s| s.radius).collect::<Vec<_>>());
                for span in p.params.windows(2) {
                    for sub in 0..=16 {
                        let t = span[0] + (span[1] - span[0]) * (sub as f64 / 16.0);
                        let r_out = eval_scalar_spline(deg_v, &v_knots, &r_ctrl, t);
                        let r_in = eval_scalar_spline(deg_v, &v_knots, &inner_r_ctrl, t);
                        if r_in <= springrep::tol::LINEAR || r_out - r_in <= springrep::tol::LINEAR
                        {
                            return Err("inset breaks loft".into());
                        }
                    }
                }
            } else {
                for st in &mut p.stations {
                    st.radius -= wall;
                    if st.radius <= springrep::tol::LINEAR {
                        return Err("inset breaks loft".into());
                    }
                }
            }
        } else {
            for st in &mut p.stations {
                st.radius -= wall;
                if st.radius <= springrep::tol::LINEAR {
                    return Err("inset breaks loft".into());
                }
            }
        }
        let ext = (wall * 0.5).clamp(0.5, 2.0);
        build_from_stations_extended(
            &p.stations,
            p.parallel,
            &p.params,
            feature,
            if open_start { ext } else { 0.0 },
            if open_end { ext } else { 0.0 },
        )
    }))
}

/// True if every face of `solid` uses an analytic surface (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`).
pub(super) fn is_analytic_solid(solid: &Brep) -> bool {
    solid.face_ids().all(|id| {
        matches!(
            solid.face(id).surface,
            Surface::Plane(_)
                | Surface::Cylinder(_)
                | Surface::Cone(_)
                | Surface::Sphere(_)
                | Surface::Torus(_)
        )
    })
}
