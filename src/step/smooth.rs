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

pub(super) type Aliases = std::collections::BTreeMap<String, String>;

pub(super) fn outline(runs: &[PathRun], mut aliases: Option<&mut Aliases>) -> StepResult<Profile> {
    let mut edges = vec![];
    let mut i = 0;
    while i < runs.len() {
        let run = &runs[i];
        let label = format!("curve_{i}");
        if let [a, b] = run.points.as_slice() {
            edges.push(NamedSegment::line(
                Vec2::new(a[0], a[1]),
                Vec2::new(b[0], b[1]),
                &label,
            ));
        } else {
            let mut curve = interpolate(runs, i)?;
            let cubic =
                |run: &PathRun| run.points.len() == 4 && !run.smooth_start && !run.smooth_end;
            if let Some(names) = aliases.as_deref_mut()
                && cubic(run)
                && runs.get(i + 1).is_some_and(cubic)
                && let Some(full) = parent(&curve, &interpolate(runs, i + 1)?)
            {
                i += 1;
                names.insert(label.clone(), format!("curve_{i}"));
                curve = full;
            }
            edges.push(NamedSegment::new(
                springrep::profile::Segment::Spline {
                    curve,
                    reversed: false,
                },
                label,
            ));
        }
        i += 1;
    }
    Ok(Profile::outline(edges).normalized()?)
}

pub(super) fn interpolate(runs: &[PathRun], i: usize) -> StepResult<BSpline> {
    let run = &runs[i];
    let pts = run
        .points
        .iter()
        .map(|p| Vec3::new(p[0], p[1], 0.))
        .collect::<Vec<_>>();
    if !run.smooth_start && !run.smooth_end && pts.len() == 4 {
        let mut params = Vec::with_capacity(4);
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
    let direction = |j: usize| -> StepResult<Vec3> {
        let [a, b] = runs[j % runs.len()].points.as_slice() else {
            return Err("smooth endpoint needs a line neighbour".into());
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
        c[1] = c[0] + direction(i + runs.len() - 1)? * c[0].dist(c[1]);
    }
    if run.smooth_end {
        c[n] = c[n + 1] - direction(i + 1)? * c[n + 1].dist(c[n]);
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
        return Err("singular periodic spline system".into());
    }
    c[0] = upper[0] / diag[0];
    d[0] = rhs[0] / diag[0];
    for i in 1..n {
        let denom = diag[i] - lower[i] * c[i - 1];
        if !denom.is_finite() || denom.abs() <= 1e-30 {
            return Err("singular periodic spline system".into());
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
pub(super) fn periodic_centripetal(points: &[[f64; 2]]) -> StepResult<[BSpline; 2]> {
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
            },
            PathRun {
                points: vec![[7., 10.], [0., 0.]],
                smooth_start: false,
                smooth_end: false,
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
        }];
        assert!(interpolate(&bad, 0).is_err());

        // Smooth endpoint constraint preserves the adjoining line direction.
        let smooth_runs = vec![
            PathRun {
                points: vec![[-4., 0.], [0., 0.]],
                smooth_start: false,
                smooth_end: false,
            },
            PathRun {
                points: pts.to_vec(),
                smooth_start: true,
                smooth_end: false,
            },
            PathRun {
                points: vec![[7., 10.], [-4., 0.]],
                smooth_start: false,
                smooth_end: false,
            },
        ];
        let smooth_curve = interpolate(&smooth_runs, 1).unwrap();
        let d0 = smooth_curve.eval_ders(smooth_curve.domain().0, 1)[1];
        assert!(
            d0.y.abs() < 1e-12 * d0.x.abs() && d0.x > 0.,
            "smooth:start must align tangent with +X line, got {d0:?}"
        );
    }
}
