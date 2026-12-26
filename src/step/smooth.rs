//! Clamped chord-length interpolation for mixed line/spline paths.
use super::*;
use crate::ir::PathRun;
use springrep::geom::BSpline;
pub(super) fn interpolate(runs: &[PathRun], i: usize) -> StepResult<BSpline> {
    let run = &runs[i];
    let pts = run
        .points
        .iter()
        .map(|p| Vec3::new(p[0], p[1], 0.))
        .collect::<Vec<_>>();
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
