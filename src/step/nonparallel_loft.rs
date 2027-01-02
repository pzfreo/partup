//! Continuous local orientation certificate for ordered polygon loft rails.
use super::StepResult;
use springrep::{
    geom::BSpline,
    math::{Frame, Vec2, Vec3},
};

fn cubic_controls(curve: &BSpline, a: f64, b: f64, origin: Vec3) -> [Vec3; 4] {
    let [p, dp, _] = curve.eval_ders(a, 1);
    let [q, dq, _] = curve.eval_ders(b, 1);
    [
        p - origin,
        p - origin + dp * ((b - a) / 3.),
        q - origin - dq * ((b - a) / 3.),
        q - origin,
    ]
}

fn cross(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

// The same ordered vertex indices must give interior ears in every
// source polygon. Select the ear with the greatest smallest signed area
// to keep the triangulation away from degeneracy across sections.
fn common_triangles(polygons: &[Vec<Vec2>]) -> Option<Vec<[usize; 3]>> {
    let n = polygons[0].len();
    let signed_area: f64 = polygons[0]
        .iter()
        .zip(polygons[0].iter().cycle().skip(1))
        .map(|(a, b)| a.x * b.y - a.y * b.x)
        .sum();
    let mut indices: Vec<_> = (0..n).collect();
    if signed_area < 0. {
        indices.reverse();
    }
    let mut triangles = Vec::with_capacity(n - 2);
    while indices.len() >= 3 {
        let m = indices.len();
        let mut best = None;
        for i in 0..m {
            let tri = [indices[(i + m - 1) % m], indices[i], indices[(i + 1) % m]];
            let mut min_area = f64::INFINITY;
            for poly in polygons {
                let [a, b, c] = tri.map(|j| poly[j]);
                let area = cross(a, b, c);
                if area <= 1e-12
                    || indices.iter().any(|&j| {
                        !tri.contains(&j)
                            && cross(a, b, poly[j]) >= -1e-12
                            && cross(b, c, poly[j]) >= -1e-12
                            && cross(c, a, poly[j]) >= -1e-12
                    })
                {
                    min_area = 0.;
                    break;
                }
                min_area = min_area.min(area);
            }
            if min_area > 0. && best.is_none_or(|(score, _, _)| min_area > score) {
                best = Some((min_area, i, tri));
            }
        }
        let (_, i, tri) = best?;
        triangles.push(tri);
        if m == 3 {
            break;
        }
        indices.remove(i);
    }
    Some(triangles)
}

fn positive(coefficients: &[f64], margin: f64, depth: u32) -> bool {
    if coefficients.iter().all(|&x| x > margin) {
        return true;
    }
    let n = coefficients.len();
    if depth == 24 || coefficients[0] <= margin || coefficients[n - 1] <= margin {
        return false;
    }
    // Bernstein coefficients enclose the polynomial. Subdivide when its
    // hull straddles zero instead of treating a loose hull as a fold.
    let mut row = coefficients.to_vec();
    let mut left = vec![row[0]];
    let mut right = vec![row[n - 1]];
    for k in (1..n).rev() {
        for j in 0..k {
            row[j] = (row[j] + row[j + 1]) * 0.5;
        }
        left.push(row[0]);
        right.push(row[k - 1]);
    }
    right.reverse();
    positive(&left, margin, depth + 1) && positive(&right, margin, depth + 1)
}

/// Determinant of the interpolated triangular cross-section map.
/// F(t,s,w)=P(t)+s(Q(t)-P(t))+w(R(t)-P(t)). Its Jacobian is affine
/// in s,w, so proving its sign at all three vertices proves it over
/// the triangle. Each such determinant is a degree-eight polynomial.
fn jacobian(u: [Vec3; 4], v: [Vec3; 4], vertex: [Vec3; 4], width: f64) -> [f64; 9] {
    const C3: [f64; 4] = [1., 3., 3., 1.];
    const C2: [f64; 3] = [1., 2., 1.];
    const C8: [f64; 9] = [1., 8., 28., 56., 70., 56., 28., 8., 1.];
    let d: [Vec3; 3] = std::array::from_fn(|k| (vertex[k + 1] - vertex[k]) * (3. / width));
    let mut coeff = [0.; 9];
    for i in 0..4 {
        for j in 0..4 {
            for k in 0..3 {
                let n = i + j + k;
                coeff[n] += u[i].cross(v[j]).dot(d[k]) * C3[i] * C3[j] * C2[k] / C8[n];
            }
        }
    }
    coeff
}

fn hull(mut points: Vec<Vec2>) -> Vec<Vec2> {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    points.dedup();
    if points.len() < 3 {
        return points;
    }
    let build = |ps: &[Vec2]| {
        let mut h: Vec<Vec2> = Vec::new();
        for &p in ps {
            while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], p) <= 0. {
                h.pop();
            }
            h.push(p);
        }
        h
    };
    let mut lower = build(&points);
    points.reverse();
    let mut upper = build(&points);
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn projected_separate(a: &[[Vec3; 4]], b: &[[Vec3; 4]], frame: &Frame) -> bool {
    let project = |controls: &[[Vec3; 4]]| -> Vec<Vec2> {
        controls
            .iter()
            .flatten()
            .map(|p| Vec2::new(p.dot(frame.x), p.dot(frame.z)))
            .collect()
    };
    let a = project(a);
    let b = project(b);
    let axes = |h: &[Vec2]| -> Vec<Vec2> {
        h.iter()
            .zip(h.iter().cycle().skip(1))
            .filter_map(|(p, q)| {
                let d = *q - *p;
                let l = d.norm();
                (l > 0.).then(|| Vec2::new(-d.y / l, d.x / l))
            })
            .collect()
    };
    let margin = a.iter().chain(&b).map(|p| p.norm()).fold(0., f64::max) * 64. * f64::EPSILON
        + 4. * springrep::tol::LINEAR;
    let bounds = |ps: &[Vec2], dir: Vec2| {
        ps.iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                let v = p.dot(dir);
                (lo.min(v), hi.max(v))
            })
    };
    // Hull edges only suggest candidate axes; test both intervals against
    // every original control point so no hull filtering can conceal a point.
    axes(&hull(a.clone()))
        .into_iter()
        .chain(axes(&hull(b.clone())))
        .any(|dir| {
            let (al, ah) = bounds(&a, dir);
            let (bl, bh) = bounds(&b, dir);
            ah + margin < bl || bh + margin < al
        })
}

fn split_controls(controls: &[[Vec3; 4]]) -> [Vec<[Vec3; 4]>; 2] {
    let mut left = Vec::with_capacity(controls.len());
    let mut right = Vec::with_capacity(controls.len());
    for &[a, b, c, d] in controls {
        let p = (a + b) * 0.5;
        let q = (b + c) * 0.5;
        let r = (c + d) * 0.5;
        let s = (p + q) * 0.5;
        let t = (q + r) * 0.5;
        let m = (s + t) * 0.5;
        left.push([a, p, s, m]);
        right.push([m, t, r, d]);
    }
    [left, right]
}

fn separated_spans(a: &[[Vec3; 4]], b: &[[Vec3; 4]], frame: &Frame, depth: u32) -> bool {
    if projected_separate(a, b, frame) {
        return true;
    }
    if depth == 12 {
        return false;
    }
    let extent = |c: &[[Vec3; 4]]| {
        c.iter()
            .map(|v| v.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
            .fold(0., f64::max)
    };
    if extent(a) >= extent(b) {
        split_controls(a)
            .iter()
            .all(|c| separated_spans(c, b, frame, depth + 1))
    } else {
        split_controls(b)
            .iter()
            .all(|c| separated_spans(a, c, frame, depth + 1))
    }
}

pub(super) fn validate(rails: &[BSpline], params: &[f64], frames: &[Frame]) -> StepResult<()> {
    let polygons: Vec<Vec<Vec2>> = params
        .iter()
        .zip(frames)
        .map(|(&t, frame)| {
            rails
                .iter()
                .map(|rail| {
                    let p = frame.to_local(rail.eval(t));
                    Vec2::new(p.x, p.y)
                })
                .collect()
        })
        .collect();
    let triangles = common_triangles(&polygons)
        .ok_or("nonparallel loft sections have no common nondegenerate triangulation")?;
    let origin = rails[0].eval(params[0]);
    let mut orientation = None;
    let mut spans = Vec::new();
    for span in params.windows(2) {
        let width = span[1] - span[0];
        let controls: Vec<_> = rails
            .iter()
            .map(|r| cubic_controls(r, span[0], span[1], origin))
            .collect();
        for &[i, j, k] in &triangles {
            let [a, b, c] = [controls[i], controls[j], controls[k]];
            let u = std::array::from_fn(|i| b[i] - a[i]);
            let v = std::array::from_fn(|i| c[i] - a[i]);
            for vertex in [a, b, c] {
                let mut coeff = jacobian(u, v, vertex, width);
                let sign = *orientation.get_or_insert(coeff[0].signum());
                for x in &mut coeff {
                    *x *= sign;
                }
                let margin = coeff.iter().map(|x| x.abs()).fold(0., f64::max) * 1e-12
                    + springrep::tol::LINEAR.powi(3);
                if !positive(&coeff, margin, 0) {
                    return Err(
                        "nonparallel loft has a folded or unresolved cubic section trajectory"
                            .into(),
                    );
                }
            }
        }
        spans.push(controls);
    }
    // Distinct non-neighboring swept spans must be separated in the plane
    // perpendicular to the common section Y axis. Each triangular
    // interpolation cell is contained in its vertex control hull.
    for (i, a) in spans.iter().enumerate() {
        for b in spans.iter().skip(i + 2) {
            if !separated_spans(a, b, &frames[0], 0) {
                return Err(
                    "nonparallel loft has overlapping or unresolved nonadjacent sections".into(),
                );
            }
        }
    }
    Ok(())
}
