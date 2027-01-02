//! Closed cubic tensor interpolation through parallel sampled rings.
use super::StepResult;
use super::circular_loft::{DenseLu, bspline_basis};
use super::util::{reverse_span, sew_valid_solid};
use springrep::geom::NurbsSurface;
use springrep::math::Vec3;
use springrep::sew::Piece;
use springrep::topo::{Brep, FaceName};

fn parameters(rows: &[Vec<Vec3>], longitudinal: bool) -> StepResult<Vec<f64>> {
    let n = if longitudinal {
        rows.len()
    } else {
        rows[0].len()
    };
    let m = if longitudinal {
        rows[0].len()
    } else {
        rows.len()
    };
    let point = |i: usize, j: usize| if longitudinal { rows[i][j] } else { rows[j][i] };
    let mut params = vec![0.];
    for i in 1..n {
        let step: f64 = (0..m)
            .map(|j| (point(i, j) - point(i - 1, j)).norm().sqrt())
            .sum();
        if step <= 0. || !step.is_finite() {
            return Err("sew grid stations must advance".into());
        }
        params.push(params[i - 1] + step);
    }
    let total = params[n - 1];
    for t in &mut params {
        *t /= total;
    }
    if params.windows(2).any(|w| w[1] - w[0] <= 1e-12) {
        return Err("sew grid knot spacing is unresolved".into());
    }
    Ok(params)
}

fn knots(params: &[f64]) -> Vec<f64> {
    let mut out = vec![0.; 4];
    out.extend_from_slice(&params[1..params.len() - 1]);
    out.extend([1.; 4]);
    out
}

// Differentiation uses scaled control-point differences on the
// lower-degree spline with a trimmed knot vector.
fn derivative_basis(knots: &[f64], t: f64, order: usize) -> Vec<f64> {
    let degree = 3 - order;
    let mut weights = bspline_basis(degree, &knots[order..knots.len() - order], t);
    for i in (0..order).rev() {
        let p = 3 - i;
        let mut expanded = vec![0.; weights.len() + 1];
        for (j, &w) in weights.iter().enumerate() {
            let scale = p as f64 / (knots[j + p + i + 1] - knots[j + i + 1]);
            expanded[j] -= scale * w;
            expanded[j + 1] += scale * w;
        }
        weights = expanded;
    }
    weights
}

fn interpolation(params: &[f64], knots: &[f64], closed: bool) -> StepResult<DenseLu> {
    let n = params.len() + 2;
    let mut rows: Vec<Vec<f64>> = params.iter().map(|&t| bspline_basis(3, knots, t)).collect();
    let difference = |a: f64, b: f64, order| {
        derivative_basis(knots, a, order)
            .into_iter()
            .zip(derivative_basis(knots, b, order))
            .map(|(x, y)| x - y)
            .collect::<Vec<_>>()
    };
    if closed {
        rows.push(difference(0., 1., 1));
        rows.push(difference(0., 1., 2));
    } else {
        let midpoint = |i: usize| (params[i] + params[i + 1]) * 0.5;
        rows.push(difference(midpoint(0), midpoint(1), 3));
        rows.push(difference(
            midpoint(params.len() - 3),
            midpoint(params.len() - 2),
            3,
        ));
    }
    for row in &mut rows[params.len()..] {
        let scale = row.iter().map(|x| x.abs()).fold(0., f64::max);
        if !scale.is_finite() || scale == 0. {
            return Err("singular sew grid endpoint constraint".into());
        }
        for x in row {
            *x /= scale;
        }
    }
    DenseLu::factor(rows.into_iter().flatten().collect(), n)
        .ok_or_else(|| "singular sew grid interpolation".into())
}

fn solve(lu: &DenseLu, data: impl IntoIterator<Item = Vec3>) -> Vec<Vec3> {
    let mut rhs: Vec<Vec3> = data.into_iter().collect();
    rhs.extend([Vec3::ZERO; 2]);
    lu.solve_vec3(&rhs)
}

struct Grid {
    rows: Vec<Vec<Vec3>>,
    axis: usize,
    origin: Vec3,
}

fn closed_rows(raw: &[Vec<[f64; 3]>], periodic_plot: bool) -> StepResult<Grid> {
    if !(4..=256).contains(&raw.len())
        || !(5..=256).contains(&raw[0].len())
        || raw.len() * raw[0].len() > 16_384
        || raw.iter().any(|r| r.len() != raw[0].len())
    {
        return Err(
            "expected a bounded rectangular sew grid of at least four closed sections".into(),
        );
    }
    if raw.iter().flatten().flatten().any(|x| !x.is_finite()) {
        return Err("sew grid coordinates must be finite".into());
    }
    let axis = (0..3)
        .find(|&a| {
            raw.iter().all(|r| r.iter().all(|p| p[a] == r[0][a]))
                && (raw.windows(2).all(|w| w[1][0][a] > w[0][0][a])
                    || raw.windows(2).all(|w| w[1][0][a] < w[0][0][a]))
        })
        .ok_or("sew grid requires ordered parallel principal sections")?;
    let origin = Vec3::from_array(raw[0][0]);
    let mut rows = Vec::new();
    for r in raw {
        let n = r.len();
        let first = Vec3::from_array(r[0]);
        let extent = r
            .iter()
            .map(|&p| (Vec3::from_array(p) - first).norm())
            .fold(0., f64::max);
        // Check exact evaluated coordinates before any translation.
        // Subtracting a common origin can erase a real sub-ULP gap.
        // Only a proven periodic plot may normalize its numeric seam.
        let raw_gap = (Vec3::from_array(r[n - 1]) - first).norm();
        if r[n - 1] != r[0] && (!periodic_plot || raw_gap > 64. * f64::EPSILON * extent) {
            return Err("sew section does not close".into());
        }
        if r.windows(2).any(|w| {
            (Vec3::from_array(w[1]) - Vec3::from_array(w[0])).norm() <= springrep::tol::LINEAR
        }) {
            return Err("sew smooth section has repeated or unresolved adjacent stations".into());
        }
        let mut row: Vec<_> = r.iter().map(|&p| Vec3::from_array(p) - origin).collect();
        row[n - 1] = row[0];
        if row
            .windows(2)
            .any(|w| (w[1] - w[0]).norm() <= springrep::tol::LINEAR)
        {
            return Err("sew smooth section has repeated or unresolved adjacent stations".into());
        }
        rows.push(row);
    }
    Ok(Grid { rows, axis, origin })
}

// Convert the cubic basis on one knot span to Bernstein form, from its
// values at local parameters 0, 1/3, 2/3 and 1.
fn bezier_basis(knots: &[f64], a: f64, b: f64) -> [Vec<f64>; 4] {
    let f: [Vec<f64>; 4] =
        std::array::from_fn(|i| bspline_basis(3, knots, a + (b - a) * i as f64 / 3.));
    let n = f[0].len();
    std::array::from_fn(|j| {
        (0..n)
            .map(|i| match j {
                0 => f[0][i],
                1 => (18. * f[1][i] - 9. * f[2][i] - 5. * f[0][i] + 2. * f[3][i]) / 6.,
                2 => (18. * f[2][i] - 9. * f[1][i] - 5. * f[3][i] + 2. * f[0][i]) / 6.,
                _ => f[3][i],
            })
            .collect()
    })
}

const BINOMIAL: [[f64; 7]; 7] = [
    [1., 0., 0., 0., 0., 0., 0.],
    [1., 1., 0., 0., 0., 0., 0.],
    [1., 2., 1., 0., 0., 0., 0.],
    [1., 3., 3., 1., 0., 0., 0.],
    [1., 4., 6., 4., 1., 0., 0.],
    [1., 5., 10., 10., 5., 1., 0.],
    [1., 6., 15., 20., 15., 6., 1.],
];

// Bernstein product of the radial vector and its transverse derivative.
// Positive signed cross product proves continuous angular advance.
fn angular_controls(p: &[[Vec3; 4]; 4], axis: usize, sign: f64) -> [[f64; 6]; 7] {
    let mut out = [[0.; 6]; 7];
    for i in 0..4 {
        for j in 0..4 {
            for k in 0..4 {
                for l in 0..3 {
                    let u = BINOMIAL[3][i] * BINOMIAL[3][k] / BINOMIAL[6][i + k];
                    let v = BINOMIAL[3][j] * BINOMIAL[2][l] / BINOMIAL[5][j + l];
                    out[i + k][j + l] +=
                        sign * u * v * p[i][j].cross((p[k][l + 1] - p[k][l]) * 3.)[axis];
                }
            }
        }
    }
    out
}

fn split_curve<const N: usize>(a: [f64; N]) -> ([f64; N], [f64; N]) {
    let mut work = a;
    let mut left = [0.; N];
    let mut right = [0.; N];
    left[0] = work[0];
    right[N - 1] = work[N - 1];
    for n in 1..N {
        for i in 0..N - n {
            work[i] = (work[i] + work[i + 1]) * 0.5;
        }
        left[n] = work[0];
        right[N - 1 - n] = work[N - 1 - n];
    }
    (left, right)
}

fn positive_patch(a: [[f64; 6]; 7], margin: f64, depth: usize, budget: &mut usize) -> bool {
    if *budget == 0 {
        return false;
    }
    *budget -= 1;
    if a.iter().flatten().all(|&v| v > margin) {
        return true;
    }
    if depth == 0
        || [a[0][0], a[0][5], a[6][0], a[6][5]]
            .iter()
            .any(|&v| v <= margin)
    {
        return false;
    }
    let mut left = [[0.; 6]; 7];
    let mut right = [[0.; 6]; 7];
    if depth.is_multiple_of(2) {
        for j in 0..6 {
            let (l, r) = split_curve(std::array::from_fn::<_, 7, _>(|i| a[i][j]));
            for i in 0..7 {
                left[i][j] = l[i];
                right[i][j] = r[i];
            }
        }
    } else {
        for i in 0..7 {
            (left[i], right[i]) = split_curve(a[i]);
        }
    }
    positive_patch(left, margin, depth - 1, budget)
        && positive_patch(right, margin, depth - 1, budget)
}

struct Tensor<'a> {
    net: &'a [Vec3],
    centers: &'a [Vec3],
    up: &'a [f64],
    vp: &'a [f64],
    uk: &'a [f64],
    vk: &'a [f64],
    axis: usize,
}

fn validate(t: Tensor<'_>) -> StepResult<()> {
    let Tensor {
        net,
        centers,
        up,
        vp,
        uk,
        vk,
        axis,
    } = t;
    let nu = up.len() + 2;
    let nv = vp.len() + 2;
    let advance = (net[(nu - 1) * nv][axis] - net[0][axis]).signum();
    for i in 0..nu - 1 {
        if advance * (net[(i + 1) * nv][axis] - net[i * nv][axis]) <= 0. {
            return Err("sew grid longitudinal interpolation does not advance continuously".into());
        }
    }
    // The sampled mean of each distinct ring yields a continuous
    // center curve; subtract its controls before angular products.
    let mut radial = Vec::with_capacity(net.len());
    for (row, &center) in net.chunks_exact(nv).zip(centers) {
        radial.extend(row.iter().map(|&p| {
            let mut q = (p - center).to_array();
            q[axis] = 0.;
            Vec3::from_array(q)
        }));
    }
    let first: Vec<_> = vp
        .iter()
        .map(|&v| {
            bspline_basis(3, vk, v)
                .iter()
                .zip(&radial[..nv])
                .fold(Vec3::ZERO, |a, (&w, &p)| a + p * w)
        })
        .collect();
    let mut angle = 0.;
    for w in first.windows(2) {
        angle += w[0].cross(w[1])[axis].atan2(w[0].dot(w[1]));
    }
    let sign = angle.signum();
    if (angle.abs() - std::f64::consts::TAU).abs() > 1e-8 {
        return Err("sew section does not have a single winding".into());
    }
    let mut budget = 100_000;
    for u in up.windows(2) {
        let ub = bezier_basis(uk, u[0], u[1]);
        let along: [Vec<Vec3>; 4] = std::array::from_fn(|i| {
            (0..nv)
                .map(|v| (0..nu).fold(Vec3::ZERO, |a, j| a + radial[j * nv + v] * ub[i][j]))
                .collect()
        });
        for v in vp.windows(2) {
            let vb = bezier_basis(vk, v[0], v[1]);
            let patch: [[Vec3; 4]; 4] = std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..nv).fold(Vec3::ZERO, |a, k| a + along[i][k] * vb[j][k]))
            });
            let scale = patch.iter().flatten().map(|p| p.norm()).fold(0., f64::max);
            let margin = scale * scale * 1024. * f64::EPSILON;
            if !positive_patch(
                angular_controls(&patch, axis, sign),
                margin,
                12,
                &mut budget,
            ) {
                return Err("sew section angular advance is crossed or unresolved".into());
            }
            // Each initial knot interval lies in an open radial
            // half-plane, excluding an unobserved full turn.
            if u[0] == 0. {
                let normal = patch[0][0].unit().ok_or("sew section radial origin")?
                    + patch[0][3].unit().ok_or("sew section radial origin")?;
                if patch[0]
                    .iter()
                    .any(|p| p.dot(normal) <= scale * 64. * f64::EPSILON)
                {
                    return Err("sew initial section radial arc is unresolved".into());
                }
            }
        }
    }
    Ok(())
}

pub(super) fn build(raw: &[Vec<[f64; 3]>], periodic_plot: bool, name: &str) -> StepResult<Brep> {
    let Grid { rows, axis, origin } = closed_rows(raw, periodic_plot)?;
    let up = parameters(&rows, true)?;
    let vp = parameters(&rows, false)?;
    let uk = knots(&up);
    let vk = knots(&vp);
    let lu = interpolation(&up, &uk, false)?;
    let lv = interpolation(&vp, &vk, true)?;
    let nu = up.len() + 2;
    let nv = vp.len() + 2;
    let columns: Vec<_> = (0..vp.len())
        .map(|j| solve(&lu, rows.iter().map(|r| r[j])))
        .collect();
    let mut net = Vec::with_capacity(nu * nv);
    let mut centers = Vec::with_capacity(nu);
    for i in 0..nu {
        let mut row = solve(&lv, columns.iter().map(|r| r[i]));
        // A constant transverse function interpolates exactly. Make
        // the common axial control explicit for the planar caps.
        for p in &mut row {
            let mut xyz = p.to_array();
            xyz[axis] = columns[0][i][axis];
            *p = Vec3::from_array(xyz);
        }
        row[nv - 1] = row[0];
        let mut center = columns[..vp.len() - 1]
            .iter()
            .fold(Vec3::ZERO, |a, r| a + r[i])
            / (vp.len() - 1) as f64;
        let mut xyz = center.to_array();
        xyz[axis] = row[0][axis];
        center = Vec3::from_array(xyz);
        centers.push(center);
        net.extend(row);
    }
    // Certify the actual represented world control net, after the
    // final translation. It may lose a separation in a distant frame.
    let world_net: Vec<_> = net.iter().map(|&p| p + origin).collect();
    let represented: Vec<_> = world_net.iter().map(|&p| p - origin).collect();
    validate(Tensor {
        net: &represented,
        centers: &centers,
        up: &up,
        vp: &vp,
        uk: &uk,
        vk: &vk,
        axis,
    })?;
    let surface = NurbsSurface::new((3, 3), (uk, vk), (nu, nv), world_net, None)?;
    let scale = net.iter().map(|p| p.norm()).fold(0., f64::max);
    for (i, &u) in up.iter().enumerate() {
        for (j, &v) in vp.iter().enumerate() {
            if (surface.eval(u, v) - origin - rows[i][j]).norm()
                > springrep::tol::LINEAR.min(scale * 1e-10)
            {
                return Err("sew grid interpolation does not reproduce the stations".into());
            }
        }
    }
    let side = Piece::whole(surface, FaceName::SIDE)?;
    let [_, end, _, start] = side.loops()[0].as_slice() else {
        return Err("sew section boundary is degenerate".into());
    };
    let start = Piece::planar(vec![vec![reverse_span(start)]], FaceName::START)?;
    let end = Piece::planar(vec![vec![reverse_span(end)]], FaceName::END)?;
    sew_valid_solid(&[side, start, end], name, "invalid closed sewn grid")
}
