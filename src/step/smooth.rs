//! Interpolation for open, mixed line/spline, and periodic plot spline paths.
use super::*;
use crate::ir::PathRun;
use springrep::geom::BSpline;

// Recover a single cubic only when de Casteljau subdivision reproduces
// both input control polygons. The two tangent lengths at the join are
// proportional to the two parameter intervals of the parent curve.
fn parent(a: &BSpline, b: &BSpline) -> Option<BSpline> {
    let [p, u, v, m] = *a.control_points() else {
        return None;
    };
    let [n, w, x, q] = *b.control_points() else {
        return None;
    };
    let l = m.dist(v);
    let r = w.dist(n);
    let t = l / (l + r);
    if !(0. < t && t < 1.) {
        return None;
    }
    let h = p + (u - p) / t;
    let k = q + (x - q) / (1. - t);
    let lerp = |a: Vec3, b: Vec3| a + (b - a) * t;
    let mid = lerp(h, k);
    let left = lerp(lerp(p, h), mid);
    let right = lerp(mid, lerp(k, q));
    let join = lerp(left, right);
    let scale = p.dist(q).max(p.dist(h)).max(k.dist(q)).max(1.);
    let tol = (512. * f64::EPSILON * scale).min(springrep::tol::LINEAR);
    if ![
        (lerp(p, h), u),
        (left, v),
        (join, m),
        (join, n),
        (right, w),
        (lerp(k, q), x),
    ]
    .iter()
    .all(|(a, b)| a.dist(*b) <= tol)
    {
        return None;
    }
    BSpline::new(3, vec![0., 0., 0., 0., 1., 1., 1., 1.], vec![p, h, k, q]).ok()
}

pub(super) type Aliases = std::collections::BTreeMap<String, Vec<String>>;

pub(super) fn outline(runs: &[PathRun], aliases: Option<&mut Aliases>) -> StepResult<Profile> {
    enum RawSeg {
        Line(Vec2, Vec2, String),
        Arc(Vec2, f64, f64, f64, String),
        Spline(BSpline, String),
    }
    let mut raw = Vec::with_capacity(runs.len());
    for (i, run) in runs.iter().enumerate() {
        let label = format!("curve_{i}");
        if let Some(arc) = &run.arc {
            raw.push(RawSeg::Arc(
                Vec2::new(arc.center[0], arc.center[1]),
                arc.radius,
                arc.start,
                arc.sweep,
                label,
            ));
        } else if let [a, b] = run.points.as_slice() {
            raw.push(RawSeg::Line(
                Vec2::new(a[0], a[1]),
                Vec2::new(b[0], b[1]),
                label,
            ));
        } else {
            raw.push(RawSeg::Spline(interpolate(runs, i)?, label));
        }
    }
    let merge_pair = |a: &BSpline, b: &BSpline| -> Option<BSpline> {
        parent(a, b).or_else(|| merge_c2_cubic_splines(a, b))
    };
    let final_segs = if let Some(names) = aliases {
        // Merge consecutive C²/C³-continuous cubic splines (recovering a single parent
        // cubic on exact C³ subdivision, or a simple-knot C² multi-span spline when
        // third derivatives jump) while retaining all merged curve aliases and never
        // collapsing a closed all-spline loop below two edges.
        let mut merged: Vec<RawSeg> = Vec::with_capacity(raw.len());
        let mut remaining = raw.len();
        for seg in raw {
            remaining -= 1;
            if let RawSeg::Spline(next, next_label) = &seg
                && merged.len() + 1 + remaining > 2
                && let Some(RawSeg::Spline(prev, prev_label)) = merged.last_mut()
                && let Some(combined) = merge_pair(prev, next)
            {
                *prev = combined;
                names
                    .entry(prev_label.clone())
                    .or_default()
                    .push(next_label.clone());
                continue;
            }
            merged.push(seg);
        }
        if merged.len() > 2
            && let (
                Some(RawSeg::Spline(last, last_label)),
                Some(RawSeg::Spline(first, first_label)),
            ) = (merged.last(), merged.first())
            && let Some(combined) = merge_pair(last, first)
        {
            let absorbed_label = last_label.clone();
            let kept_label = first_label.clone();
            let extra = names.remove(&absorbed_label).unwrap_or_default();
            let entry = names.entry(kept_label).or_default();
            entry.push(absorbed_label);
            entry.extend(extra);
            if let Some(RawSeg::Spline(first_mut, _)) = merged.first_mut() {
                *first_mut = combined;
            }
            merged.pop();
        }
        merged
    } else {
        raw
    };
    let edges = final_segs
        .into_iter()
        .map(|seg| match seg {
            RawSeg::Line(a, b, label) => NamedSegment::line(a, b, &label),
            RawSeg::Arc(center, radius, start, sweep, label) => {
                NamedSegment::arc(center, radius, start, sweep, &label)
            }
            RawSeg::Spline(curve, label) => NamedSegment::new(
                springrep::profile::Segment::Spline {
                    curve,
                    reversed: false,
                },
                label,
            ),
        })
        .collect();
    Ok(Profile::outline(edges).normalized()?)
}

pub(crate) fn interpolate_runs(runs: &[PathRun], i: usize) -> crate::Result<BSpline> {
    interpolate(runs, i).map_err(|e| e.into_error())
}

/// Chord-length-parameterized C² natural cubic B-spline (`S''(t_0) = S''(t_n) = 0`)
/// through 3D stations, matching evidenced Partdown 2 spatial
/// `tube(along: spline([...]), d: ...)` end-cap tangents and shared across
/// spatial spline tubes and cuts (#261).
pub(super) fn interpolate_natural_cubic(pts: &[Vec3]) -> StepResult<BSpline> {
    let m = pts.len();
    if m < 2 {
        return Err("spline requires at least two stations".into());
    }
    let n = m - 1;
    let mut h = Vec::with_capacity(n);
    let mut s = Vec::with_capacity(m);
    s.push(0.0);
    for pair in pts.windows(2) {
        let d = pair[0].dist(pair[1]);
        if !d.is_finite() || d <= springrep::tol::LINEAR {
            return Err("spline stations must be distinct".into());
        }
        h.push(d);
        s.push(s[s.len() - 1] + d);
    }
    if m == 2 {
        return Ok(BSpline::new(1, vec![0.0, 0.0, s[1], s[1]], pts.to_vec())?);
    }
    // Solve the strictly diagonally dominant (n - 1) × (n - 1) natural cubic system
    // for interior second derivatives M[1..n] (with M[0] = M[n] = 0).
    let inner = n - 1;
    let mut lower = vec![0.0; inner];
    let mut diag = vec![0.0; inner];
    let mut upper = vec![0.0; inner];
    let mut rhs_x = vec![0.0; inner];
    let mut rhs_y = vec![0.0; inner];
    let mut rhs_z = vec![0.0; inner];
    for k in 0..inner {
        let h_prev = h[k];
        let h_next = h[k + 1];
        if k > 0 {
            lower[k] = h_prev / 6.0;
        }
        diag[k] = (h_prev + h_next) / 3.0;
        if k + 1 < inner {
            upper[k] = h_next / 6.0;
        }
        let slope_next = (pts[k + 2] - pts[k + 1]) / h_next;
        let slope_prev = (pts[k + 1] - pts[k]) / h_prev;
        let diff = slope_next - slope_prev;
        rhs_x[k] = diff.x;
        rhs_y[k] = diff.y;
        rhs_z[k] = diff.z;
    }
    let mx = solve_tridiagonal(&lower, &diag, &upper, &rhs_x)?;
    let my = solve_tridiagonal(&lower, &diag, &upper, &rhs_y)?;
    let mz = solve_tridiagonal(&lower, &diag, &upper, &rhs_z)?;
    let m1 = Vec3::new(mx[0], my[0], mz[0]);
    let m_last = Vec3::new(mx[inner - 1], my[inner - 1], mz[inner - 1]);

    let d0 = (pts[1] - pts[0]) / h[0] - m1 * (h[0] / 6.0);
    let dn = (pts[n] - pts[n - 1]) / h[n - 1] + m_last * (h[n - 1] / 6.0);

    interpolate_cubic_ends(pts, &h, &s, d0, dn)
}

/// Chord-length C² cubic with a unit directed start tangent and zero end
/// second derivative. The rectangular swept section supplies the tangent.
pub(super) fn interpolate_clamped_start_cubic(pts: &[Vec3], start: Vec3) -> StepResult<BSpline> {
    if pts.len() < 2 {
        return Err("clamped spline requires two stations".into());
    }
    let n = pts.len() - 1;
    let mut h = Vec::with_capacity(n);
    let mut s = vec![0.];
    for pair in pts.windows(2) {
        let d = pair[0].dist(pair[1]);
        if !d.is_finite() || d <= springrep::tol::LINEAR {
            return Err("spline stations must be distinct".into());
        }
        h.push(d);
        s.push(s[s.len() - 1] + d);
    }
    // Unknown second derivatives M[0..n], with M[n] = 0.
    let mut lower = vec![0.; n];
    let mut diag = vec![0.; n];
    let mut upper = vec![0.; n];
    let mut rhs = vec![Vec3::ZERO; n];
    diag[0] = h[0] / 3.;
    if n > 1 {
        upper[0] = h[0] / 6.;
    }
    rhs[0] = (pts[1] - pts[0]) / h[0] - start;
    for i in 1..n {
        lower[i] = h[i - 1] / 6.;
        diag[i] = (h[i - 1] + h[i]) / 3.;
        if i + 1 < n {
            upper[i] = h[i] / 6.;
        }
        rhs[i] = (pts[i + 1] - pts[i]) / h[i] - (pts[i] - pts[i - 1]) / h[i - 1];
    }
    let solve = |component: fn(Vec3) -> f64| {
        solve_tridiagonal(
            &lower,
            &diag,
            &upper,
            &rhs.iter().copied().map(component).collect::<Vec<_>>(),
        )
    };
    let mx = solve(|p| p.x)?;
    let my = solve(|p| p.y)?;
    let mz = solve(|p| p.z)?;
    let last = Vec3::new(mx[n - 1], my[n - 1], mz[n - 1]);
    let end = (pts[n] - pts[n - 1]) / h[n - 1] + last * (h[n - 1] / 6.);
    interpolate_cubic_ends(pts, &h, &s, start, end)
}

fn interpolate_cubic_ends(
    pts: &[Vec3],
    h: &[f64],
    s: &[f64],
    d0: Vec3,
    dn: Vec3,
) -> StepResult<BSpline> {
    let m = pts.len();
    let n = m - 1;
    // Clamped cubic knot vector: [s[0]×4, s[1], ..., s[n-1], s[n]×4].
    let mut t = Vec::with_capacity(m + 6);
    t.extend_from_slice(&[s[0]; 4]);
    t.extend_from_slice(&s[1..n]);
    t.extend_from_slice(&[s[n]; 4]);

    let mut c = vec![Vec3::ZERO; m + 2];
    c[0] = pts[0];
    c[1] = pts[0] + d0 * (h[0] / 3.0);
    c[m] = pts[n] - dn * (h[n - 1] / 3.0);
    c[m + 1] = pts[n];

    // Recover interior control points c[2..m] from exact simple-knot basis weights.
    // Compute the diagonal Cox-de Boor weight directly as a positive sum to avoid
    // catastrophic cancellation under extreme adjacent chord-length ratios.
    let mut u_fac = vec![0.0; m];
    for j in 1..m - 1 {
        let k = j + 3;
        let span = t[k + 1] - t[k - 1];
        let left = (t[k + 1] - t[k]).powi(2) / (span * (t[k + 1] - t[k - 2]));
        let right = (t[k] - t[k - 1]).powi(2) / (span * (t[k + 2] - t[k - 1]));
        let mid = ((t[k] - t[k - 2]) * (t[k + 1] - t[k]) / (t[k + 1] - t[k - 2])
            + (t[k + 2] - t[k]) * (t[k] - t[k - 1]) / (t[k + 2] - t[k - 1]))
            / span;
        let pivot = mid - left * u_fac[j - 1];
        if !pivot.is_finite() || pivot <= 0.0 {
            return Err("singular spline interpolation".into());
        }
        c[j + 1] = (pts[j] - c[j] * left) / pivot;
        u_fac[j] = right / pivot;
    }
    for j in (1..m - 1).rev() {
        c[j + 1] = c[j + 1] - c[j + 2] * u_fac[j];
    }

    let result = BSpline::new(3, t, c)?;
    for (j, &p) in pts.iter().enumerate() {
        if result.eval(s[j]).dist(p) > springrep::tol::LINEAR {
            return Err("natural spline misses station".into());
        }
    }
    Ok(result)
}

pub(super) fn interpolate(runs: &[PathRun], i: usize) -> StepResult<BSpline> {
    let run = &runs[i];
    let pts = run
        .points
        .iter()
        .map(|p| Vec3::new(p[0], p[1], 0.))
        .collect::<Vec<_>>();
    if !run.smooth_start && !run.smooth_end && pts.len() >= 4 {
        let mut params = Vec::with_capacity(pts.len());
        params.push(0.);
        for pair in pts.windows(2) {
            let d = pair[0].dist(pair[1]);
            if !d.is_finite() || d <= springrep::tol::LINEAR {
                return Err("spline stations must be distinct".into());
            }
            params.push(params[params.len() - 1] + d.sqrt());
        }
        return Ok(BSpline::interpolate_at(&pts, &params)?);
    }
    let base = BSpline::interpolate_bessel(&pts)?;
    if !run.smooth_start && !run.smooth_end {
        return Ok(base);
    }
    let direction = |j: usize, at_end: bool| -> StepResult<Vec3> {
        let neighbour = &runs[j % runs.len()];
        if let Some(arc) = &neighbour.arc {
            let theta = if at_end {
                arc.start + arc.sweep
            } else {
                arc.start
            };
            let sign = arc.sweep.signum();
            return Ok(Vec3::new(-theta.sin() * sign, theta.cos() * sign, 0.));
        }
        let [a, b] = neighbour.points.as_slice() else {
            return Err("smooth endpoint needs a line or arc neighbour".into());
        };
        Vec3::new(b[0] - a[0], b[1] - a[1], 0.)
            .unit()
            .ok_or_else(|| "degenerate tangent".into())
    };
    let t = base.knots();
    let mut c = base.control_points().to_vec();
    let n = pts.len();
    // Rotate only the requested end derivatives. Preserve the Bessel speed
    // and the opposite boundary condition, then refit all interior samples.
    if run.smooth_start {
        c[1] = c[0] + direction(i + runs.len() - 1, true)? * c[0].dist(c[1]);
    }
    if run.smooth_end {
        c[n] = c[n + 1] - direction(i + 1, false)? * c[n + 1].dist(c[n]);
    }
    // At each simple interior knot the three nonzero cubic basis
    // weights give one row of a tridiagonal system for c[2..n].
    let mut upper = vec![0.; n];
    for j in 1..n - 1 {
        let k = j + 3;
        let span = t[k + 1] - t[k - 1];
        let left = (t[k + 1] - t[k]).powi(2) / (span * (t[k + 1] - t[k - 2]));
        let right = (t[k] - t[k - 1]).powi(2) / (span * (t[k + 2] - t[k - 1]));
        let pivot = 1. - left - right - left * upper[j - 1];
        if !pivot.is_finite() || pivot <= 0. {
            return Err("singular spline interpolation".into());
        }
        c[j + 1] = (pts[j] - c[j] * left) / pivot;
        upper[j] = right / pivot;
    }
    for j in (1..n - 1).rev() {
        c[j + 1] = c[j + 1] - c[j + 2] * upper[j];
    }
    let result = BSpline::new(3, t.to_vec(), c)?;
    for (j, &p) in pts.iter().enumerate() {
        if result.eval(t[j + 3]).dist(p) > springrep::tol::LINEAR {
            return Err("smooth spline misses station".into());
        }
    }
    Ok(result)
}

/// Solve a strictly diagonally dominant tridiagonal system `T x = d` using the Thomas algorithm.
fn solve_tridiagonal(
    lower: &[f64],
    diag: &[f64],
    upper: &[f64],
    rhs: &[f64],
) -> StepResult<Vec<f64>> {
    let n = diag.len();
    let mut c = vec![0.; n];
    let mut d = vec![0.; n];
    if !diag[0].is_finite() || diag[0].abs() <= 1e-30 {
        return Err("singular spline system".into());
    }
    c[0] = upper[0] / diag[0];
    d[0] = rhs[0] / diag[0];
    for i in 1..n {
        let denom = diag[i] - lower[i] * c[i - 1];
        if !denom.is_finite() || denom.abs() <= 1e-30 {
            return Err("singular spline system".into());
        }
        c[i] = if i + 1 < n { upper[i] / denom } else { 0. };
        d[i] = (rhs[i] - lower[i] * d[i - 1]) / denom;
    }
    let mut x = vec![0.; n];
    x[n - 1] = d[n - 1];
    for i in (0..n - 1).rev() {
        x[i] = d[i] - c[i] * x[i + 1];
    }
    Ok(x)
}

/// Solve a cyclic tridiagonal system `A x = rhs` via Sherman-Morrison (`A = T + u v^T`).
fn solve_cyclic_tridiagonal(
    lower: &[f64],
    diag: &[f64],
    upper: &[f64],
    rhs: &[f64],
) -> StepResult<Vec<f64>> {
    let n = diag.len();
    let gamma = -diag[0];
    if !gamma.is_finite() || gamma == 0. {
        return Err("singular periodic spline system".into());
    }
    let mut t_diag = diag.to_vec();
    t_diag[0] -= gamma;
    t_diag[n - 1] -= upper[n - 1] * lower[0] / gamma;

    let mut u_vec = vec![0.; n];
    u_vec[0] = gamma;
    u_vec[n - 1] = upper[n - 1];

    let y = solve_tridiagonal(lower, &t_diag, upper, rhs)?;
    let z = solve_tridiagonal(lower, &t_diag, upper, &u_vec)?;

    let v_last = lower[0] / gamma;
    let denom = 1. + z[0] + v_last * z[n - 1];
    if !denom.is_finite() || denom.abs() <= 1e-30 {
        return Err("singular periodic spline system".into());
    }
    let factor = (y[0] + v_last * y[n - 1]) / denom;
    Ok((0..n).map(|i| y[i] - factor * z[i]).collect())
}

/// Periodic centripetal (`α = 0.5`) C² cubic spline through cyclic 2D stations,
/// split into two smooth clamped cubic B-spline edges so the closed profile has
/// clean two-edge topology without a single-edge seam singularity.
pub(crate) fn periodic_centripetal(points: &[[f64; 2]]) -> crate::Result<[BSpline; 2]> {
    periodic_centripetal_inner(points).map_err(|e| e.into_error())
}

fn periodic_centripetal_inner(points: &[[f64; 2]]) -> StepResult<[BSpline; 2]> {
    let n = points.len();
    if n < 3 {
        return Err("periodic spline requires at least three stations".into());
    }
    let pts: Vec<Vec3> = points.iter().map(|&[x, y]| Vec3::new(x, y, 0.)).collect();
    let mut h = Vec::with_capacity(n);
    for i in 0..n {
        let dist = pts[i].dist(pts[(i + 1) % n]);
        if !dist.is_finite() || dist <= springrep::tol::LINEAR {
            return Err("periodic spline stations must be distinct".into());
        }
        h.push(dist.sqrt());
    }

    // Match periodic first and second derivatives:
    //   b M[i-1] + 2(a+b) M[i] + a M[i+1] = 3((b/a)(P[i]-P[i-1]) + (a/b)(P[i+1]-P[i]))
    let mut lower = Vec::with_capacity(n);
    let mut diag = Vec::with_capacity(n);
    let mut upper = Vec::with_capacity(n);
    let mut rhs_x = Vec::with_capacity(n);
    let mut rhs_y = Vec::with_capacity(n);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let next = (i + 1) % n;
        let a = h[prev];
        let b = h[i];
        lower.push(b);
        diag.push(2. * (a + b));
        upper.push(a);
        let rhs = ((pts[i] - pts[prev]) * (b / a) + (pts[next] - pts[i]) * (a / b)) * 3.;
        rhs_x.push(rhs.x);
        rhs_y.push(rhs.y);
    }
    let mx = solve_cyclic_tridiagonal(&lower, &diag, &upper, &rhs_x)?;
    let my = solve_cyclic_tridiagonal(&lower, &diag, &upper, &rhs_y)?;
    let tangents: Vec<Vec3> = (0..n).map(|i| Vec3::new(mx[i], my[i], 0.)).collect();

    let build_half = |start: usize, count: usize| -> StepResult<BSpline> {
        let mut u = Vec::with_capacity(count + 1);
        u.push(0.);
        for k in 0..count {
            u.push(u[k] + h[(start + k) % n]);
        }
        let mut knots = Vec::with_capacity(count + 7);
        knots.extend([0.; 4]);
        knots.extend_from_slice(&u[1..count]);
        knots.extend([u[count]; 4]);

        let end_idx = (start + count) % n;
        let mut poles = vec![Vec3::ZERO; count + 3];
        poles[0] = pts[start % n];
        poles[1] = pts[start % n] + tangents[start % n] * (u[1] / 3.);
        poles[count + 1] = pts[end_idx] - tangents[end_idx] * ((u[count] - u[count - 1]) / 3.);
        poles[count + 2] = pts[end_idx];

        let interior = count - 1;
        if interior > 0 {
            let mut sub = Vec::with_capacity(interior);
            let mut mid_diag = Vec::with_capacity(interior);
            let mut sup = Vec::with_capacity(interior);
            let mut bx = Vec::with_capacity(interior);
            let mut by = Vec::with_capacity(interior);
            for m_idx in 0..interior {
                let j = m_idx + 1;
                let k = j + 3;
                let span = knots[k + 1] - knots[k - 1];
                let left =
                    (knots[k + 1] - knots[k]).powi(2) / (span * (knots[k + 1] - knots[k - 2]));
                let right =
                    (knots[k] - knots[k - 1]).powi(2) / (span * (knots[k + 2] - knots[k - 1]));
                let mut rhs = pts[(start + j) % n];
                if m_idx == 0 {
                    rhs -= poles[1] * left;
                }
                if m_idx + 1 == interior {
                    rhs -= poles[count + 1] * right;
                }
                sub.push(left);
                mid_diag.push(1. - left - right);
                sup.push(right);
                bx.push(rhs.x);
                by.push(rhs.y);
            }
            let cx = solve_tridiagonal(&sub, &mid_diag, &sup, &bx)?;
            let cy = solve_tridiagonal(&sub, &mid_diag, &sup, &by)?;
            for m_idx in 0..interior {
                poles[m_idx + 2] = Vec3::new(cx[m_idx], cy[m_idx], 0.);
            }
        }

        let curve = BSpline::new(3, knots, poles)?;
        // Confirm exact station interpolation on this half.
        for (k, &uk) in u.iter().enumerate() {
            let i = (start + k) % n;
            if curve.eval(uk).dist(pts[i]) > springrep::tol::LINEAR {
                return Err("periodic spline misses station".into());
            }
        }
        Ok(curve)
    };

    let mid = n / 2;
    Ok([build_half(0, mid)?, build_half(mid, n - mid)?])
}

/// Remove one copy of interior knot `knots[r]` (current multiplicity `mult` in `1..=3`)
/// from a clamped cubic (`degree == 3`) B-spline if the resulting curve stays within `tol`
/// (verified via the exact convex-hull pole reinsertion bound).
fn remove_cubic_knot(
    knots: &mut Vec<f64>,
    poles: &mut Vec<Vec3>,
    r: usize,
    mult: usize,
    tol: f64,
) -> bool {
    const P: usize = 3;
    if !(1..=3).contains(&mult)
        || knots.len() != poles.len() + P + 1
        || r < P + 1
        || r + P + 1 >= knots.len()
    {
        return false;
    }
    let u = knots[r];
    match mult {
        3 => {
            let denom = knots[r + 1] - knots[r - 3];
            if denom <= 0. || !denom.is_finite() {
                return false;
            }
            let alpha = (u - knots[r - 3]) / denom;
            if !(alpha > 0. && alpha < 1.) {
                return false;
            }
            let expected = poles[r - 4] * (1. - alpha) + poles[r - 2] * alpha;
            if expected.dist(poles[r - 3]) > tol {
                return false;
            }
            knots.remove(r);
            poles.remove(r - 3);
            true
        }
        2 => {
            let d0 = knots[r + 1] - knots[r - 3];
            let d1 = knots[r + 2] - knots[r - 2];
            if d0 <= 0. || d1 <= 0. || !d0.is_finite() || !d1.is_finite() {
                return false;
            }
            let a0 = (u - knots[r - 3]) / d0;
            let a1 = (u - knots[r - 2]) / d1;
            if !(a0 > 1e-9 && a0 < 1. && a1 > 0. && 1. - a1 > 1e-9) {
                return false;
            }
            let q_left = (poles[r - 3] - poles[r - 4] * (1. - a0)) / a0;
            let q_right = (poles[r - 2] - poles[r - 1] * a1) / (1. - a1);
            let q_mid = if a0 >= 1. - a1 { q_left } else { q_right };
            if !q_mid.x.is_finite() || !q_mid.y.is_finite() || !q_mid.z.is_finite() {
                return false;
            }
            let p0_chk = poles[r - 4] * (1. - a0) + q_mid * a0;
            let p1_chk = q_mid * (1. - a1) + poles[r - 1] * a1;
            if p0_chk.dist(poles[r - 3]) > tol || p1_chk.dist(poles[r - 2]) > tol {
                return false;
            }
            knots.remove(r);
            poles[r - 3] = q_mid;
            poles.remove(r - 2);
            true
        }
        1 => {
            let d0 = knots[r + 1] - knots[r - 3];
            let d1 = knots[r + 2] - knots[r - 2];
            let d2 = knots[r + 3] - knots[r - 1];
            if d0 <= 0.
                || d1 <= 0.
                || d2 <= 0.
                || !d0.is_finite()
                || !d1.is_finite()
                || !d2.is_finite()
            {
                return false;
            }
            let a0 = (u - knots[r - 3]) / d0;
            let a1 = (u - knots[r - 2]) / d1;
            let a2 = (u - knots[r - 1]) / d2;
            if !(a0 > 1e-6 && a0 < 1. && a1 > 0. && a1 < 1. && a2 > 0. && 1. - a2 > 1e-6) {
                return false;
            }
            let q0 = (poles[r - 3] - poles[r - 4] * (1. - a0)) / a0;
            let q1 = (poles[r - 1] - poles[r] * a2) / (1. - a2);
            if !q0.x.is_finite()
                || !q0.y.is_finite()
                || !q0.z.is_finite()
                || !q1.x.is_finite()
                || !q1.y.is_finite()
                || !q1.z.is_finite()
            {
                return false;
            }
            let p1_chk = q0 * (1. - a1) + q1 * a1;
            if p1_chk.dist(poles[r - 2]) > tol {
                return false;
            }
            knots.remove(r);
            poles[r - 3] = q0;
            poles[r - 2] = q1;
            poles.remove(r - 1);
            true
        }
        _ => false,
    }
}

/// Merge two consecutive clamped cubic B-splines when they meet with exact `C²`
/// continuity (up to affine knot rescaling). If the join is `C³` (same underlying
/// cubic polynomial), the redundant interior knot is also removed completely.
pub(super) fn merge_c2_cubic_splines(a: &BSpline, b: &BSpline) -> Option<BSpline> {
    if a.degree() != 3 || b.degree() != 3 {
        return None;
    }
    let ka = a.knots();
    let kb = b.knots();
    let pa = a.control_points();
    let pb = b.control_points();
    if pa.len() < 4 || pb.len() < 4 || ka.len() != pa.len() + 4 || kb.len() != pb.len() + 4 {
        return None;
    }
    let (u0, u1) = a.domain();
    let (v0, v1) = b.domain();
    if !(u1 > u0 && v1 > v0) {
        return None;
    }
    // Require clamped endpoints on both splines.
    if ka[..4].iter().any(|&k| (k - u0).abs() > 1e-12)
        || ka[ka.len() - 4..].iter().any(|&k| (k - u1).abs() > 1e-12)
        || kb[..4].iter().any(|&k| (k - v0).abs() > 1e-12)
        || kb[kb.len() - 4..].iter().any(|&k| (k - v1).abs() > 1e-12)
    {
        return None;
    }

    let da = a.eval_ders(u1, 1);
    let db = b.eval_ders(v0, 1);
    let tol = springrep::tol::LINEAR;
    if da[0].dist(db[0]) > tol {
        return None;
    }
    let na = da[1].norm();
    let nb = db[1].norm();
    if !na.is_finite() || !nb.is_finite() || na <= 1e-12 || nb <= 1e-12 {
        return None;
    }
    // Require tight unit-tangent alignment before attempting C² knot removal.
    let cos = (da[1] / na).dot(db[1] / nb);
    if !cos.is_finite() || cos < 1. - 1e-10 {
        return None;
    }
    let scale = na / nb;
    if !scale.is_finite() || scale <= 1e-9 || scale >= 1e9 {
        return None;
    }

    // Build C⁰ concatenation with knot `u1` at multiplicity 3 (last index `r`).
    let mut knots = Vec::with_capacity(ka.len() + kb.len() - 5);
    knots.extend_from_slice(&ka[..ka.len() - 1]);
    let r = knots.len() - 1;
    for &v in &kb[4..] {
        knots.push(u1 + (v - v0) / scale);
    }
    let mut poles = Vec::with_capacity(pa.len() + pb.len() - 1);
    poles.extend_from_slice(pa);
    poles.extend_from_slice(&pb[1..]);

    // Must achieve at least C² (multiplicity 3 -> 2 -> 1) within LINEAR tolerance.
    if !remove_cubic_knot(&mut knots, &mut poles, r, 3, tol) {
        return None;
    }
    if !remove_cubic_knot(&mut knots, &mut poles, r - 1, 2, tol) {
        return None;
    }
    let verify_merged = |candidate: &BSpline| -> bool {
        let (m0, m1) = candidate.domain();
        let check_span = |orig: &BSpline, kslice: &[f64], map_u: &dyn Fn(f64) -> f64| -> bool {
            for pair in kslice.windows(2) {
                if pair[1] <= pair[0] + 1e-12 {
                    continue;
                }
                for step in 0..=4 {
                    let t = pair[0] + (pair[1] - pair[0]) * (step as f64 / 4.);
                    let mu = map_u(t).clamp(m0, m1);
                    let dist = candidate.eval(mu).dist(orig.eval(t));
                    if !dist.is_finite() || dist > tol {
                        return false;
                    }
                }
            }
            true
        };
        check_span(a, ka, &|t| t) && check_span(b, kb, &|v| u1 + (v - v0) / scale)
    };
    let c2 = BSpline::new(3, knots.clone(), poles.clone()).ok()?;
    if !verify_merged(&c2) {
        return None;
    }
    // Opportunistically collapse C³ redundant joins (identical polynomial) to 0 multiplicity,
    // retaining the verified C² merge if removing the last knot exceeds tolerance.
    if remove_cubic_knot(&mut knots, &mut poles, r - 2, 1, tol)
        && let Ok(c3) = BSpline::new(3, knots, poles)
        && verify_merged(&c3)
    {
        return Some(c3);
    }
    Some(c2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn tangent_continuity_alone_does_not_remove_a_join() {
        let span = |start: f64, end_height: f64| {
            let mut poles = (0..4)
                .map(|i| Vec3::new(start + f64::from(i), 0., 0.))
                .collect::<Vec<_>>();
            poles[3].y = end_height;
            BSpline::new(3, vec![0., 0., 0., 0., 1., 1., 1., 1.], poles).unwrap()
        };
        // Equal position and first two derivatives, different third derivative.
        assert!(parent(&span(0., 0.), &span(3., 0.001)).is_none());
    }

    fn verify_periodic_c2(pts: &[[f64; 2]]) {
        let n = pts.len();
        let mid = n / 2;
        let [a, b] = periodic_centripetal(pts).unwrap();

        // Simple interior knots give minimal control nets and full C2 smoothness in SpringRep.
        assert_eq!(a.control_points().len(), mid + 3);
        assert_eq!(a.knots().len(), mid + 7);
        assert_eq!(b.control_points().len(), (n - mid) + 3);
        assert_eq!(b.knots().len(), (n - mid) + 7);
        for curve in [&a, &b] {
            let ks = curve.knots();
            for pair in ks[3..ks.len() - 3].windows(2) {
                assert!(pair[1] > pair[0] + 1e-12, "interior knots must be simple");
            }
        }

        // Exact C0, C1, and C2 continuity across both half-loop seams.
        let (a0, a1) = a.domain();
        let (b0, b1) = b.domain();
        let da0 = a.eval_ders(a0, 2);
        let da1 = a.eval_ders(a1, 2);
        let db0 = b.eval_ders(b0, 2);
        let db1 = b.eval_ders(b1, 2);
        for (order, tol) in [(0, 1e-12), (1, 1e-11), (2, 1e-10)] {
            assert!(
                da1[order].dist(db0[order]) < tol,
                "n={n}: C{order} mismatch at mid seam"
            );
            assert!(
                da0[order].dist(db1[order]) < tol,
                "n={n}: C{order} mismatch at start seam"
            );
        }

        // Verify exact station interpolation and C2 continuity at every interior knot.
        let mut h = Vec::with_capacity(n);
        for i in 0..n {
            let p = Vec3::new(pts[i][0], pts[i][1], 0.);
            let q = Vec3::new(pts[(i + 1) % n][0], pts[(i + 1) % n][1], 0.);
            h.push(p.dist(q).sqrt());
        }
        for (curve, start, count) in [(&a, 0, mid), (&b, mid, n - mid)] {
            let mut u = 0.;
            for k in 0..=count {
                let p = Vec3::new(pts[(start + k) % n][0], pts[(start + k) % n][1], 0.);
                assert!(curve.eval(u).dist(p) < 1e-12, "n={n}: missed station");
                if k > 0 && k < count {
                    let eps = 1e-6 * h[(start + k - 1) % n].min(h[(start + k) % n]);
                    let dl = curve.eval_ders(u - eps, 2);
                    let dr = curve.eval_ders(u + eps, 2);
                    assert!(dl[1].dist(dr[1]) < 1e-4, "n={n}: C1 jump at interior knot");
                    assert!(dl[2].dist(dr[2]) < 1e-3, "n={n}: C2 jump at interior knot");
                }
                if k < count {
                    u += h[(start + k) % n];
                }
            }
        }
    }

    #[test]
    fn periodic_centripetal_simple_knots_and_c2_continuity() {
        // Minimum odd n = 3 (1-span + 2-span halves) and odd n = 5.
        verify_periodic_c2(&[[10., 0.], [-4., 8.], [-6., -7.]]);
        verify_periodic_c2(&[[10., 0.], [3., 9.], [-8., 5.], [-7., -6.], [4., -8.]]);

        // Even non-uniform lobed polar curve (n = 18).
        let n = 18;
        let pts: Vec<[f64; 2]> = (0..n)
            .map(|i| {
                let t = TAU * (i as f64 / n as f64) + 0.08 * (TAU * i as f64 / n as f64).sin();
                let r = 12. + 2.5 * (3. * t).cos();
                [r * t.cos(), r * t.sin()]
            })
            .collect();
        verify_periodic_c2(&pts);
    }

    #[test]
    fn four_point_centripetal_matches_exact_lagrange_and_knot_spacing() {
        let pts = [[0., 0.], [3., 1.], [6., 5.], [7., 10.]];
        let runs = vec![
            PathRun {
                points: pts.to_vec(),
                smooth_start: false,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
            PathRun {
                points: vec![[7., 10.], [0., 0.]],
                smooth_start: false,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
        ];
        let curve = interpolate(&runs, 0).unwrap();
        assert_eq!(curve.degree(), 3);

        // Centripetal (α = 0.5) parameters u_k = Σ sqrt(|P_{j+1} - P_j|).
        let mut u = vec![0.];
        for pair in pts.windows(2) {
            let d = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            u.push(u.last().unwrap() + d.sqrt());
        }
        let u_end = *u.last().unwrap();
        let (t0, t1) = curve.domain();
        assert!((t0 - 0.).abs() < 1e-12);
        assert!((t1 - u_end).abs() < 1e-12);

        // Unique degree-3 Lagrange polynomial through (u_k, P_k) agrees at 0, 1/3, 2/3, 1
        // of every chord interval.
        let lagrange = |t: f64| -> Vec3 {
            let mut acc = Vec3::ZERO;
            for j in 0..4 {
                let mut basis = 1.;
                for k in 0..4 {
                    if k != j {
                        basis *= (t - u[k]) / (u[j] - u[k]);
                    }
                }
                acc += Vec3::new(pts[j][0], pts[j][1], 0.) * basis;
            }
            acc
        };
        for span in u.windows(2) {
            for frac in [0., 1. / 3., 2. / 3., 1.] {
                let t = span[0] + frac * (span[1] - span[0]);
                let err = curve.eval(t).dist(lagrange(t));
                assert!(err < 1e-12, "t={t}: Lagrange discrepancy {err}");
            }
        }

        // Duplicate adjacent station is rejected explicitly.
        let bad = vec![PathRun {
            points: vec![[0., 0.], [3., 1.], [3., 1.], [7., 10.]],
            smooth_start: false,
            smooth_end: false,
            centripetal: false,
            arc: None,
        }];
        assert!(interpolate(&bad, 0).is_err());

        // Smooth endpoint constraint preserves the adjoining line direction.
        let smooth_runs = vec![
            PathRun {
                points: vec![[-4., 0.], [0., 0.]],
                smooth_start: false,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
            PathRun {
                points: pts.to_vec(),
                smooth_start: true,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
            PathRun {
                points: vec![[7., 10.], [-4., 0.]],
                smooth_start: false,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
        ];
        let smooth_curve = interpolate(&smooth_runs, 1).unwrap();
        let d0 = smooth_curve.eval_ders(smooth_curve.domain().0, 1)[1];
        assert!(
            d0.y.abs() < 1e-12 * d0.x.abs() && d0.x > 0.,
            "smooth:start must align tangent with +X line, got {d0:?}"
        );
    }

    #[test]
    fn v2_and_v3_open_splines_use_centripetal_not_a_knot() {
        let pts = vec![
            [24., 3.],
            [22., 6.],
            [17., 7.],
            [14., 9.],
            [11., 10.],
            [8., 8.],
            [5., 7.],
            [1., 6.],
            [0., 4.],
        ];
        let v3_runs = vec![
            PathRun {
                points: pts.clone(),
                smooth_start: false,
                smooth_end: false,
                centripetal: true,
                arc: None,
            },
            PathRun {
                points: vec![[0., 4.], [24., 3.]],
                smooth_start: false,
                smooth_end: false,
                centripetal: true,
                arc: None,
            },
        ];
        let v2_runs = vec![
            PathRun {
                points: pts.clone(),
                smooth_start: false,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
            PathRun {
                points: vec![[0., 4.], [24., 3.]],
                smooth_start: false,
                smooth_end: false,
                centripetal: false,
                arc: None,
            },
        ];
        let c3 = interpolate(&v3_runs, 0).unwrap();
        let c2 = interpolate(&v2_runs, 0).unwrap();
        assert_eq!(c3.degree(), 3);

        // Centripetal cumulative parameters u_k = Σ sqrt(|P_{k+1} - P_k|).
        let mut u = vec![0.];
        for pair in pts.windows(2) {
            let d = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            u.push(u.last().unwrap() + d.sqrt());
        }
        // Not-a-knot omits u[1] and u[n-2] as interior knots, so distinct knots are
        // [u[0], u[2], u[3], ..., u[n-3], u[n-1]].
        let knots = c3.knots();
        let distinct: Vec<f64> = knots[3..knots.len() - 3].to_vec();
        let expected_knots: Vec<f64> = std::iter::once(u[0])
            .chain(u[2..u.len() - 2].iter().copied())
            .chain(std::iter::once(*u.last().unwrap()))
            .collect();
        assert_eq!(distinct.len(), expected_knots.len());
        for (got, exp) in distinct.iter().zip(&expected_knots) {
            assert!((got - exp).abs() < 1e-11, "knot mismatch: {got} vs {exp}");
        }
        // Every station is interpolated exactly.
        for (&tk, &[x, y]) in u.iter().zip(&pts) {
            assert!(
                c3.eval(tk).dist(Vec3::new(x, y, 0.)) < 1e-11,
                "missed station at {tk}"
            );
        }
        // Both Partdown 2 and Partdown 3 unconstrained multi-station open path splines use
        // centripetal not-a-knot cubic interpolation.
        assert!(
            (c2.domain().1 - c3.domain().1).abs() < 1e-12,
            "expected V2 and V3 centripetal domains to match: {:?} vs {:?}",
            c2.domain(),
            c3.domain()
        );
        for (&tk, &[x, y]) in u.iter().zip(&pts) {
            assert!(
                c2.eval(tk).dist(Vec3::new(x, y, 0.)) < 1e-11,
                "V2 missed station at {tk}"
            );
        }
    }

    #[test]
    fn merge_c2_cubic_splines_handles_c3_collapse_c2_jerk_and_creases() {
        // Two spans of the same quadratic y = 4 - x²/8 split at x = 0 (C³ join).
        let poly = |x: f64| Vec3::new(x, 4. - x * x / 8., 0.);
        let dpoly = |x: f64| Vec3::new(1., -x / 4., 0.);
        let cubic_from = |a: f64, b: f64| {
            let h = (b - a) / 3.;
            BSpline::new(
                3,
                vec![0., 0., 0., 0., 1., 1., 1., 1.],
                vec![
                    poly(a),
                    poly(a) + dpoly(a) * h,
                    poly(b) - dpoly(b) * h,
                    poly(b),
                ],
            )
            .unwrap()
        };
        let left = cubic_from(-4., 0.);
        let right = cubic_from(0., 0.5);
        let collapsed = merge_c2_cubic_splines(&left, &right).expect("C³ spans should merge");
        assert_eq!(
            collapsed.knots().len(),
            8,
            "redundant C³ join should collapse to a single Bezier span"
        );
        assert_eq!(collapsed.control_points().len(), 4);

        // Two C² spans with a nonzero third-derivative jump at x = 0:
        // left: y = 4 - x²/8, right: y = 4 - x²/8 - 0.2 x³.
        let right_jerk = {
            let b = 1.0;
            let p0 = Vec3::new(0., 4., 0.);
            let v0 = Vec3::new(1., 0., 0.);
            let p1 = Vec3::new(b, 4. - b * b / 8. - 0.2 * b * b * b, 0.);
            let v1 = Vec3::new(1., -b / 4. - 0.6 * b * b, 0.);
            let h = b / 3.;
            BSpline::new(
                3,
                vec![0., 0., 0., 0., 1., 1., 1., 1.],
                vec![p0, p0 + v0 * h, p1 - v1 * h, p1],
            )
            .unwrap()
        };
        let joined = merge_c2_cubic_splines(&left, &right_jerk).expect("C² spans should merge");
        assert_eq!(
            joined.knots().len(),
            9,
            "C² join with jerk jump must retain one simple interior knot"
        );
        assert_eq!(joined.control_points().len(), 5);
        let (t0, t1) = joined.domain();
        for i in 0..=20 {
            let t = t0 + (t1 - t0) * (i as f64 / 20.);
            let p = joined.eval(t);
            let y_exp = 4. - p.x * p.x / 8. - if p.x > 0. { 0.2 * p.x.powi(3) } else { 0. };
            assert!(
                (p.y - y_exp).abs() < 1e-11,
                "x={}: {} vs {}",
                p.x,
                p.y,
                y_exp
            );
        }

        // Sharp C⁰ crease must not merge.
        let sharp = BSpline::new(
            3,
            vec![0., 0., 0., 0., 1., 1., 1., 1.],
            vec![
                Vec3::new(0., 4., 0.),
                Vec3::new(0.2, 4.5, 0.),
                Vec3::new(0.4, 4.8, 0.),
                Vec3::new(0.6, 5.0, 0.),
            ],
        )
        .unwrap();
        assert!(merge_c2_cubic_splines(&left, &sharp).is_none());

        // C¹ but non-C² curvature jump must not merge.
        let c1_only = BSpline::new(
            3,
            vec![0., 0., 0., 0., 1., 1., 1., 1.],
            vec![
                Vec3::new(0., 4., 0.),
                Vec3::new(1. / 3., 4., 0.),
                Vec3::new(2. / 3., 3.5, 0.),
                Vec3::new(1., 2.5, 0.),
            ],
        )
        .unwrap();
        assert!(merge_c2_cubic_splines(&left, &c1_only).is_none());
    }

    #[test]
    fn outline_preserves_at_least_two_edges_on_smooth_closed_spline_loop() {
        // Construct a 3-span closed loop where every join is C²-continuous:
        // upper parabola split into two C³ spans + one closing lower parabola (with sharp tips)
        // AND a 3-span symmetric oval where consecutive spans meet smoothly.
        let run = |points: Vec<[f64; 2]>| PathRun {
            points,
            smooth_start: false,
            smooth_end: false,
            centripetal: false,
            arc: None,
        };
        // 3 spans: two C³ halves of y = 2.5 - x²/10 from (5,0) to (-5,0) plus one lower span
        // from (-5,0) back to (5,0). Merging the upper two leaves 2 edges (never collapses to 1).
        let runs = vec![
            run(vec![
                [5., 0.],
                [4.289068727800332, 0.6603889448205238],
                [3.624811567321541, 1.1860741101411953],
                [3., 1.6],
            ]),
            run(vec![
                [3., 1.6],
                [0.43103051622107147, 2.4814212694086195],
                [-2.0297496812726243, 2.088011623137368],
                [-5., 0.],
            ]),
            run(vec![[-5., 0.], [0., -2.5], [5., 0.]]),
        ];
        let mut aliases = Aliases::new();
        let prof = outline(&runs, Some(&mut aliases)).unwrap();
        assert_eq!(prof.loops.len(), 1);
        assert_eq!(
            prof.loops[0].segments.len(),
            2,
            "3-span loop with one C³ join should merge to 2 edges, never 1"
        );
        assert_eq!(
            aliases.get("curve_0").map(Vec::as_slice),
            Some(&["curve_1".to_string()][..])
        );
    }

    #[test]
    fn clamped_start_cubic_matches_independent_equal_chord_system() {
        let pts = [Vec3::ZERO, Vec3::new(3., 0., 4.), Vec3::new(0., 0., 8.)];
        let start = Vec3::new(0., 0., 1.);
        let curve =
            springrep::geom::Curve::BSpline(interpolate_clamped_start_cubic(&pts, start).unwrap());
        // Chord intervals h=5; independent solution of the two-equation
        // second-derivative system with the final natural condition.
        assert!(curve.d1(0.).1.dist(start) < 1e-12);
        assert!(curve.d2(0.).2.dist(Vec3::new(108. / 175., 0., -24. / 175.)) < 1e-12);
        assert!(curve.d2(5.).2.dist(Vec3::new(-18. / 35., 0., 6. / 175.)) < 1e-12);
        assert!(curve.d2(10.).2.norm() < 1e-12);
        assert!(curve.eval(2.5).dist(Vec3::new(75. / 56., 0., 121. / 56.)) < 1e-12);
        for (index, point) in pts.iter().enumerate() {
            assert!(curve.eval(index as f64 * 5.).dist(*point) < 1e-12);
        }
    }

    #[test]
    fn interpolate_natural_cubic_matches_exact_end_tangents_and_zero_curvature() {
        // 5-station spatial control from #261.
        let pts = [
            Vec3::new(0., 0., 0.),
            Vec3::new(8., 0., 0.),
            Vec3::new(18., 2., 0.),
            Vec3::new(24., 2., 0.),
            Vec3::new(30., 1., 0.),
        ];
        let curve = springrep::geom::Curve::BSpline(interpolate_natural_cubic(&pts).unwrap());
        let (t0, t1) = match &curve {
            springrep::geom::Curve::BSpline(b) => b.domain(),
            _ => unreachable!(),
        };
        let mut s = 0.0;
        for (i, &p) in pts.iter().enumerate() {
            if i > 0 {
                s += pts[i - 1].dist(p);
            }
            assert!(
                curve.eval(s).dist(p) < 1e-12,
                "station {i} residual {:?}",
                curve.eval(s).dist(p)
            );
        }
        // End second derivatives must vanish (natural cubic boundary condition).
        let (_, _, d2_start) = curve.d2(t0);
        let (_, _, d2_end) = curve.d2(t1);
        assert!(d2_start.norm() < 1e-11, "start d2: {d2_start:?}");
        assert!(d2_end.norm() < 1e-11, "end d2: {d2_end:?}");

        let start_tan = curve.d1(t0).1.unit().unwrap();
        let end_tan = curve.d1(t1).1.unit().unwrap();
        assert!(
            start_tan.dist(Vec3::new(0.99823332, -0.05941590, 0.)) < 1e-7,
            "start_tan: {start_tan:?}"
        );
        assert!(
            end_tan.dist(Vec3::new(0.98093087, -0.19435696, 0.)) < 1e-7,
            "end_tan: {end_tan:?}"
        );

        // 3-station non-planar 3D spline also has zero end curvature.
        let pts3 = [
            Vec3::new(0., 0., 0.),
            Vec3::new(6., 2., 3.),
            Vec3::new(14., -1., 5.),
        ];
        let b3 = interpolate_natural_cubic(&pts3).unwrap();
        let (a, b) = b3.domain();
        let c3 = springrep::geom::Curve::BSpline(b3);
        assert!(c3.d2(a).2.norm() < 1e-11);
        assert!(c3.d2(b).2.norm() < 1e-11);
        assert!(c3.eval(pts3[0].dist(pts3[1])).dist(pts3[1]) < 1e-12);

        // 4-station truly 3D spline (inner == 2, non-zero mz): check zero end curvature
        // and C² continuity across both interior knots.
        let pts4 = [
            Vec3::new(0., 0., 0.),
            Vec3::new(5., 1., 2.),
            Vec3::new(12., -2., 6.),
            Vec3::new(20., 3., 4.),
        ];
        let b4 = interpolate_natural_cubic(&pts4).unwrap();
        let (a4, z4) = b4.domain();
        let c4 = springrep::geom::Curve::BSpline(b4);
        assert!(c4.d2(a4).2.norm() < 1e-11);
        assert!(c4.d2(z4).2.norm() < 1e-11);
        let mut s4 = 0.0;
        for (i, &p) in pts4.iter().enumerate() {
            if i > 0 {
                s4 += pts4[i - 1].dist(p);
            }
            assert!(c4.eval(s4).dist(p) < 1e-12);
            if i > 0 && i + 1 < pts4.len() {
                let eps = 1e-7;
                assert!(c4.d2(s4 - eps).2.dist(c4.d2(s4 + eps).2) < 1e-4);
            }
        }

        // Extreme adjacent chord-length ratio (1e-3 vs 100.0) stays accurate without cancellation.
        let pts_ratio = [
            Vec3::new(0., 0., 0.),
            Vec3::new(1e-3, 0., 0.),
            Vec3::new(100.001, 5., 2.),
            Vec3::new(100.002, 5.001, 2.),
        ];
        let b_ratio = interpolate_natural_cubic(&pts_ratio).unwrap();
        let (ar, zr) = b_ratio.domain();
        let c_ratio = springrep::geom::Curve::BSpline(b_ratio);
        assert!(c_ratio.d2(ar).2.norm() < 1e-7);
        assert!(c_ratio.d2(zr).2.norm() < 1e-7);

        // 2-station spline produces exact straight line; 0, 1, or duplicate stations fail.
        let c2 = interpolate_natural_cubic(&[Vec3::ZERO, Vec3::new(0., 0., 10.)]).unwrap();
        assert!(c2.eval(5.).dist(Vec3::new(0., 0., 5.)) < 1e-12);
        assert!(interpolate_natural_cubic(&[]).is_err());
        assert!(interpolate_natural_cubic(&[Vec3::ZERO]).is_err());
        assert!(interpolate_natural_cubic(&[Vec3::ZERO, Vec3::ZERO]).is_err());
    }
}
