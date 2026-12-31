//! Compact C⁶ degree-(7, 2) rational NURBS helical sweep for circular sections (#206).
//!
//! A helical screw motion of any profile point `P₀` is linear in `(cos(φ), sin(φ), θ, 1)`,
//! so solving two 1D banded Greville-collocation systems for `cos` and `sin` at degree 7
//! produces an exact clamped simple-knot helical surface with ~12–16 rows per turn
//! (~10–13× smaller than piecewise high-multiplicity patches) while staying within
//! `LINEAR / 10` everywhere.

use super::util::{reverse_span, sew_valid_solid};
use springrep::{
    geom::{NurbsSurface, Plane, Surface},
    math::{Frame, Vec3},
    profile::{Profile, Segment},
    sew::Piece,
    tol::{ANGULAR, LINEAR},
    topo::Brep,
};
use std::f64::consts::TAU;

const DEG: usize = 7;
const BW: usize = DEG;
const BAND_WIDTH: usize = 3 * BW + 1;

/// Evaluate the `DEG + 1` non-zero degree-7 B-spline basis functions at `t ∈ [0, 1]`,
/// returning `(first_basis_index, values)`.
fn basis_row(knots: &[f64], n_ctrl: usize, t: f64) -> (usize, [f64; DEG + 1]) {
    let span = if t >= knots[n_ctrl] {
        n_ctrl - 1
    } else if t <= knots[DEG] {
        DEG
    } else {
        let mut lo = DEG;
        let mut hi = n_ctrl;
        while lo + 1 < hi {
            let mid = (lo + hi) / 2;
            if t < knots[mid] {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        lo
    };

    let mut n = [0.0; DEG + 1];
    let mut left = [0.0; DEG + 1];
    let mut right = [0.0; DEG + 1];
    n[0] = 1.0;
    for j in 1..=DEG {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let denom = right[r + 1] + left[j - r];
            let temp = if denom > 0.0 { n[r] / denom } else { 0.0 };
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    (span - DEG, n)
}

/// Solve a banded linear system `A * [x0, x1] = [rhs0, rhs1]` of half-bandwidth `BW`
/// using partial pivoting in `O(n * BW²)`.
fn solve_banded_pair(
    mut band: Vec<[f64; BAND_WIDTH]>,
    mut rhs0: Vec<f64>,
    mut rhs1: Vec<f64>,
) -> Option<(Vec<f64>, Vec<f64>)> {
    let n = band.len();
    for k in 0..n {
        let r_end = (k + BW).min(n - 1);
        let c_end = (k + 2 * BW).min(n - 1);

        // Find pivot in column `k` among rows `k..=r_end`.
        let mut piv = k;
        let mut piv_abs = band[k][BW].abs();
        for (r, row) in band.iter().enumerate().take(r_end + 1).skip(k + 1) {
            let v = row[k + BW - r].abs();
            if v > piv_abs {
                piv_abs = v;
                piv = r;
            }
        }
        if !piv_abs.is_finite() || piv_abs < 1e-14 {
            return None;
        }
        if piv != k {
            for j in k..=c_end {
                let ck = j + BW - k;
                let cp = j + BW - piv;
                let tmp = band[k][ck];
                band[k][ck] = band[piv][cp];
                band[piv][cp] = tmp;
            }
            rhs0.swap(k, piv);
            rhs1.swap(k, piv);
        }

        let diag = band[k][BW];
        for r in (k + 1)..=r_end {
            let factor = band[r][k + BW - r] / diag;
            if factor == 0.0 {
                continue;
            }
            band[r][k + BW - r] = 0.0;
            for j in (k + 1)..=c_end {
                band[r][j + BW - r] -= factor * band[k][j + BW - k];
            }
            rhs0[r] -= factor * rhs0[k];
            rhs1[r] -= factor * rhs1[k];
        }
    }

    let mut x0 = vec![0.0; n];
    let mut x1 = vec![0.0; n];
    for k in (0..n).rev() {
        let c_end = (k + 2 * BW).min(n - 1);
        let mut s0 = rhs0[k];
        let mut s1 = rhs1[k];
        for j in (k + 1)..=c_end {
            let a = band[k][j + BW - k];
            s0 -= a * x0[j];
            s1 -= a * x1[j];
        }
        let diag = band[k][BW];
        x0[k] = s0 / diag;
        x1[k] = s1 / diag;
        if !x0[k].is_finite() || !x1[k].is_finite() {
            return None;
        }
    }
    Some((x0, x1))
}

struct HelicalFit {
    knots: Vec<f64>,
    cos_poles: Vec<f64>,
    sin_poles: Vec<f64>,
    theta_poles: Vec<f64>,
}

/// Fit `cos(sign * angle * u)`, `sin(sign * angle * u)`, and exact `angle * u`
/// on `u ∈ [0, 1]` using a clamped uniform degree-7 B-spline verified to `< LINEAR * 0.1`
/// at radius `r_max`.
fn fit_helical_trig(turns: f64, sign: f64, r_max: f64) -> Option<HelicalFit> {
    let total_angle = turns * TAU;
    let phi_total = sign * total_angle;
    let tol = LINEAR * 0.1;

    for spans_per_turn in [12usize, 16, 20, 24, 32, 48, 64] {
        let m = ((turns * spans_per_turn as f64).ceil() as usize).max(8);
        let n_ctrl = m + DEG;
        let mut knots = Vec::with_capacity(n_ctrl + DEG + 1);
        knots.extend(std::iter::repeat_n(0.0, DEG + 1));
        for k in 1..m {
            knots.push(k as f64 / m as f64);
        }
        knots.extend(std::iter::repeat_n(1.0, DEG + 1));

        let mut greville = Vec::with_capacity(n_ctrl);
        let mut band = vec![[0.0; BAND_WIDTH]; n_ctrl];
        let mut rhs_cos = Vec::with_capacity(n_ctrl);
        let mut rhs_sin = Vec::with_capacity(n_ctrl);

        for i in 0..n_ctrl {
            let tau = if i == 0 {
                0.0
            } else if i + 1 == n_ctrl {
                1.0
            } else {
                knots[i + 1..=i + DEG].iter().sum::<f64>() / DEG as f64
            };
            greville.push(tau);
            let (start, vals) = basis_row(&knots, n_ctrl, tau);
            for (k, &v) in vals.iter().enumerate() {
                let col = start + k;
                let idx = col + BW - i;
                band[i][idx] = v;
            }
            let (s, c) = (phi_total * tau).sin_cos();
            rhs_cos.push(c);
            rhs_sin.push(s);
        }

        let Some((cos_poles, sin_poles)) = solve_banded_pair(band, rhs_cos, rhs_sin) else {
            continue;
        };

        // Verify exact endpoint interpolation and dense interior accuracy across all `m` spans.
        let mut ok = (cos_poles[0] - 1.0).abs() <= 1e-13
            && sin_poles[0].abs() <= 1e-13
            && (cos_poles[n_ctrl - 1] - phi_total.cos()).abs() <= 1e-13
            && (sin_poles[n_ctrl - 1] - phi_total.sin()).abs() <= 1e-13;
        if ok {
            let sub = 4usize;
            'check: for span_idx in 0..m {
                for s in 1..=sub {
                    let u = (span_idx as f64 + s as f64 / (sub as f64 + 1.0)) / m as f64;
                    let (start, vals) = basis_row(&knots, n_ctrl, u);
                    let mut c_got = 0.0;
                    let mut s_got = 0.0;
                    for (k, &w) in vals.iter().enumerate() {
                        c_got += w * cos_poles[start + k];
                        s_got += w * sin_poles[start + k];
                    }
                    let (s_exp, c_exp) = (phi_total * u).sin_cos();
                    if r_max * (c_got - c_exp).hypot(s_got - s_exp) > tol {
                        ok = false;
                        break 'check;
                    }
                }
            }
        }
        if ok {
            let theta_poles = greville.into_iter().map(|t| t * total_angle).collect();
            return Some(HelicalFit {
                knots,
                cos_poles,
                sin_poles,
                theta_poles,
            });
        }
    }
    None
}

/// Build a compact C⁶ degree-(7, 2) rational NURBS helical sweep for a single closed
/// circular profile over `turns >= 2.0`, falling back to `None` if unsupported or
/// validation fails.
pub(super) fn try_circle_helix(
    profile: &Profile,
    base: &Frame,
    helix: &springrep::sweep::Helix,
    turns: f64,
    feature: &str,
) -> Option<Brep> {
    if turns < 2.0 || !turns.is_finite() || !helix.rise.is_finite() || helix.rise <= 0.0 {
        return None;
    }
    let [lp] = profile.loops.as_slice() else {
        return None;
    };
    let [seg] = lp.segments.as_slice() else {
        return None;
    };
    if seg.names.len() > 1 {
        return None;
    }
    let (center, radius) = match &seg.segment {
        Segment::Circle { center, radius, .. } => (*center, *radius),
        Segment::Arc {
            center,
            radius,
            sweep,
            ..
        } if (sweep.abs() - TAU).abs() < 1e-9 => (*center, *radius),
        _ => return None,
    };
    if !radius.is_finite() || radius <= LINEAR {
        return None;
    }
    let origin = helix.origin;
    let axis_u = helix.axis.unit()?;
    let rise = helix.rise;
    let sign = helix.sign;

    let c0 = base.at(center.x, center.y);
    let e1 = base.x;
    let e2 = base.y;
    let n0 = base.z;

    // Match `springrep::sweep::helix`'s plane-vs-axis classification and coil self-intersection
    // guards so invalid multi-turn coils fall back and are rejected instead of slipping through
    // adjacent-face-only B-rep checks.
    let dc0 = c0 - origin;
    let r_center = dc0 - axis_u * dc0.dot(axis_u);
    let pitch = rise * TAU;
    let cross_na = n0.cross(axis_u).norm();
    let dot_na = n0.dot(axis_u).abs();
    let is_square = cross_na <= ANGULAR;
    let is_through = dot_na <= ANGULAR && dc0.dot(n0).abs() <= LINEAR;
    if is_square {
        if rise <= LINEAR {
            return None;
        }
    } else if is_through {
        if r_center.norm() <= radius + LINEAR || pitch <= 2.0 * radius + LINEAR {
            return None;
        }
    } else {
        return None;
    }

    // Exact analytic non-fold-over check: `vel(p)·n0` is affine over the circle with minimum
    // magnitude `|vn| - radius * ||n0 × axis_u||`.
    let v_center = axis_u * rise + axis_u.cross(r_center) * sign;
    let vn = v_center.dot(n0);
    let v_max = rise.hypot(r_center.norm() + radius);
    if vn.abs() - radius * cross_na <= 1e-6 * v_max.max(LINEAR) {
        return None;
    }

    let r_max = r_center.norm() + radius;
    let fit = fit_helical_trig(turns, sign, r_max)?;
    let n_u = fit.cos_poles.len();

    // Reverse circumferential traversal when helix advances along `+n0` so `∂u × ∂v` points outward.
    let v_dir = if vn > 0.0 { -1.0 } else { 1.0 };
    let arc_step = v_dir * (TAU / 3.0);

    // Three 120° degree-(7, 2) rational patches (`w = [1, 0.5, 1]`, zero self-seams).
    let mut pieces = Vec::with_capacity(5);
    let mut start_spans = Vec::with_capacity(3);
    let mut end_spans = Vec::with_capacity(3);
    let v_knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];

    for q in 0..3 {
        let a0 = q as f64 * arc_step;
        let a1 = a0 + 0.5 * arc_step;
        let a2 = a0 + arc_step;
        let p_arc = [
            c0 + e1 * (radius * a0.cos()) + e2 * (radius * a0.sin()),
            c0 + e1 * (2.0 * radius * a1.cos()) + e2 * (2.0 * radius * a1.sin()),
            c0 + e1 * (radius * a2.cos()) + e2 * (radius * a2.sin()),
        ];

        // Precompute `(z0, r0, q0)` for the 3 rational poles of this 120° arc.
        let mut z0 = [0.0; 3];
        let mut r0 = [Vec3::ZERO; 3];
        let mut q0 = [Vec3::ZERO; 3];
        for j in 0..3 {
            let d = p_arc[j] - origin;
            z0[j] = d.dot(axis_u);
            r0[j] = d - axis_u * z0[j];
            q0[j] = axis_u.cross(r0[j]);
        }

        let mut net = Vec::with_capacity(n_u * 3);
        let mut weights = Vec::with_capacity(n_u * 3);
        for i in 0..n_u {
            let ci = fit.cos_poles[i];
            let si = fit.sin_poles[i];
            let shift = rise * fit.theta_poles[i];
            for j in 0..3 {
                net.push(origin + axis_u * (z0[j] + shift) + r0[j] * ci + q0[j] * si);
            }
            weights.push(1.0);
            weights.push(0.5);
            weights.push(1.0);
        }

        let surf = NurbsSurface::new(
            (DEG, 2),
            (fit.knots.clone(), v_knots.clone()),
            (n_u, 3),
            net,
            Some(weights),
        )
        .ok()?;

        // Confirm outward normal at start mid-arc.
        let p_mid = c0 + e1 * (radius * a1.cos()) + e2 * (radius * a1.sin());
        let surf_wrap = Surface::Nurbs(Box::new(surf.clone()));
        if surf_wrap.normal(0.0, 0.5).dot(p_mid - c0) <= 0.0 {
            return None;
        }

        let side_role = seg
            .names
            .iter()
            .next()
            .map(String::as_str)
            .unwrap_or("side");
        let piece = Piece::whole(surf, side_role).ok()?;
        let [_, s1, _, s3] = piece.loops()[0].as_slice() else {
            return None;
        };
        start_spans.push(reverse_span(s3));
        end_spans.push(reverse_span(s1));
        pieces.push(piece);
    }
    end_spans.reverse();

    let rot = |v: Vec3, phi: f64| -> Vec3 {
        let (s, c) = phi.sin_cos();
        let a = axis_u * v.dot(axis_u);
        let r = v - a;
        a + r * c + axis_u.cross(r) * s
    };
    let total_angle = turns * TAU;
    let phi_total = sign * total_angle;
    let start_n = if vn > 0.0 { -n0 } else { n0 };
    let end_n = rot(-start_n, phi_total);
    let e1_end = rot(e1, phi_total);
    let c_end = origin + axis_u * (dc0.dot(axis_u) + rise * total_angle) + rot(r_center, phi_total);
    let start_frame = Frame::new(c0, start_n, e1).ok()?;
    let end_frame = Frame::new(c_end, end_n, e1_end).ok()?;

    pieces.push(Piece::bounded(
        Surface::Plane(Plane { frame: start_frame }),
        vec![start_spans],
        "start",
    ));
    pieces.push(Piece::bounded(
        Surface::Plane(Plane { frame: end_frame }),
        vec![end_spans],
        "end",
    ));

    sew_valid_solid(&pieces, feature, "invalid compact helical sweep").ok()
}

/// Build a compact C⁶ degree-(7, 1) polynomial NURBS helical solid by sweeping a
/// simple meridian-plane polygon `(r, z)` (with all `r > 0`) along a helix around
/// `(origin, axis_u)` with radial start direction `u_dir` (perpendicular to `axis_u`).
#[allow(clippy::too_many_arguments)]
pub(super) fn build_polygon_helix(
    origin: Vec3,
    axis_u: Vec3,
    u_dir: Vec3,
    poly_rz: &[(f64, f64)],
    rise: f64,
    sign: f64,
    turns: f64,
    feature: &str,
) -> super::StepResult<Brep> {
    if poly_rz.len() < 3
        || !turns.is_finite()
        || turns <= 0.0
        || !rise.is_finite()
        || rise <= LINEAR
    {
        return Err(format!("{feature}: invalid helical thread cutter parameters").into());
    }
    let v_dir = axis_u.cross(u_dir);

    // Ensure CCW orientation in `(r, z)` first, then flip for left-handed helices (`sign < 0`)
    // so `∂u × ∂v` always points strictly outward from the cutter interior.
    let mut signed_area2 = 0.0;
    let mut r_max = 0.0_f64;
    let mut rc = 0.0;
    let mut zc = 0.0;
    for i in 0..poly_rz.len() {
        let (r0, z0) = poly_rz[i];
        let (r1, z1) = poly_rz[(i + 1) % poly_rz.len()];
        if !r0.is_finite() || !z0.is_finite() || r0 <= LINEAR {
            return Err(format!("{feature}: thread cutter crosses cylinder axis").into());
        }
        signed_area2 += r0 * z1 - r1 * z0;
        r_max = r_max.max(r0);
        rc += r0;
        zc += z0;
    }
    if signed_area2.abs() <= LINEAR * LINEAR {
        return Err(format!("{feature}: degenerate thread groove cross-section").into());
    }
    rc /= poly_rz.len() as f64;
    zc /= poly_rz.len() as f64;

    let mut verts: Vec<(f64, f64)> = poly_rz.to_vec();
    let want_ccw = sign >= 0.0;
    if (signed_area2 > 0.0) != want_ccw {
        verts.reverse();
    }

    let fit = fit_helical_trig(turns, sign, r_max)
        .ok_or_else(|| format!("{feature}: failed to fit helical thread trajectory"))?;
    let n_u = fit.cos_poles.len();
    let v_knots = vec![0.0, 0.0, 1.0, 1.0];

    let p_centroid = origin + u_dir * rc + axis_u * zc;
    let mut pieces = Vec::with_capacity(verts.len() + 2);
    let mut start_spans = Vec::with_capacity(verts.len());
    let mut end_spans = Vec::with_capacity(verts.len());

    for idx in 0..verts.len() {
        let (ra, za) = verts[idx];
        let (rb, zb) = verts[(idx + 1) % verts.len()];
        let r0_a = u_dir * ra;
        let q0_a = v_dir * ra;
        let r0_b = u_dir * rb;
        let q0_b = v_dir * rb;

        let mut net = Vec::with_capacity(n_u * 2);
        for i in 0..n_u {
            let ci = fit.cos_poles[i];
            let si = fit.sin_poles[i];
            let shift = rise * fit.theta_poles[i];
            net.push(origin + axis_u * (za + shift) + r0_a * ci + q0_a * si);
            net.push(origin + axis_u * (zb + shift) + r0_b * ci + q0_b * si);
        }

        let surf = NurbsSurface::new(
            (DEG, 1),
            (fit.knots.clone(), v_knots.clone()),
            (n_u, 2),
            net,
            None,
        )?;

        let p_mid = origin + u_dir * (0.5 * (ra + rb)) + axis_u * (0.5 * (za + zb));
        let surf_wrap = Surface::Nurbs(Box::new(surf.clone()));
        if surf_wrap.normal(0.0, 0.5).dot(p_mid - p_centroid) <= 0.0 {
            return Err(format!("{feature}: inverted helical thread cutter surface").into());
        }

        let piece = Piece::whole(surf, "thread")?;
        let [_, s1, _, s3] = piece.loops()[0].as_slice() else {
            return Err(format!("{feature}: unexpected helical patch loop count").into());
        };
        start_spans.push(reverse_span(s3));
        end_spans.push(reverse_span(s1));
        pieces.push(piece);
    }
    end_spans.reverse();

    let rot = |v: Vec3, phi: f64| -> Vec3 {
        let (s, c) = phi.sin_cos();
        let a = axis_u * v.dot(axis_u);
        let r = v - a;
        a + r * c + axis_u.cross(r) * s
    };
    let total_angle = turns * TAU;
    let phi_total = sign * total_angle;
    let start_n = -v_dir * sign;
    let end_n = rot(v_dir * sign, phi_total);
    let end_centroid = origin + axis_u * (zc + rise * total_angle) + rot(u_dir * rc, phi_total);
    let start_frame = Frame::new(p_centroid, start_n, u_dir)?;
    let end_frame = Frame::new(end_centroid, end_n, rot(u_dir, phi_total))?;

    pieces.push(Piece::bounded(
        Surface::Plane(Plane { frame: start_frame }),
        vec![start_spans],
        "start",
    ));
    pieces.push(Piece::bounded(
        Surface::Plane(Plane { frame: end_frame }),
        vec![end_spans],
        "end",
    ));

    sew_valid_solid(&pieces, feature, "invalid helical thread cutter")
}
