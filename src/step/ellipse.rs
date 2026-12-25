//! Split elliptical rims analytically, retaining rational quadratics.
use super::*;
use crate::ir::{Oval, Point};
use std::f64::consts::{FRAC_PI_2, TAU};

type Piece = (Vec2, Vec2, NamedSegment);

fn inside(e: &Oval, p: Vec2) -> bool {
    ((p.x - e.center[0]) / e.radii[0]).hypot((p.y - e.center[1]) / e.radii[1]) < 1.
}

fn rim(e: &Oval, hole: bool, clip: Option<[Point; 2]>, pieces: &mut Vec<Piece>) -> Result6<()> {
    let [x, y] = e.center;
    let [a, b] = e.radii;
    let point = |t: f64| Vec2::new(x + a * t.cos(), y + b * t.sin());
    let mut angles: Vec<_> = (0..=4).map(|i| i as f64 * FRAC_PI_2).collect();
    if let Some(bounds) = clip {
        for [u, v] in bounds {
            for (ratio, phase) in [((u - x) / a, 0.), ((v - y) / b, FRAC_PI_2)] {
                if ratio.abs() < 1. {
                    let t = ratio.acos();
                    angles.extend([(phase + t).rem_euclid(TAU), (phase - t).rem_euclid(TAU)]);
                }
            }
        }
    }
    angles.sort_by(f64::total_cmp);
    angles.dedup_by(|u, v| (*u - *v).abs() <= springrep::tol::ANGULAR);
    for pair in angles.windows(2) {
        let mid = (pair[0] + pair[1]) / 2.;
        let m = point(mid);
        if let Some([[l, d], [r, u]]) = clip
            && (m.x < l || m.x > r || m.y < d || m.y > u)
        {
            continue;
        }
        let w = ((pair[1] - pair[0]) / 2.).cos();
        let pole = Vec2::new(x + a * mid.cos() / w, y + b * mid.sin() / w);
        let (mut p, mut q) = (point(pair[0]), point(pair[1]));
        if hole {
            std::mem::swap(&mut p, &mut q);
        }
        let curve = springrep::geom::NurbsCurve::new(
            2,
            vec![0., 0., 0., 1., 1., 1.],
            [p, pole, q].map(|v| Vec3::new(v.x, v.y, 0.)).to_vec(),
            Some(vec![1., w, 1.]),
        )?;
        let seg = NamedSegment::new(
            springrep::profile::Segment::Nurbs {
                curve,
                reversed: false,
            },
            format!("{}_{}", if hole { "inner" } else { "outer" }, pieces.len()),
        );
        pieces.push((p, q, seg));
    }
    Ok(())
}

// Traverse a rectangle counterclockwise. The ellipse equation gives the
// two possible crossings on each supporting line directly.
fn sides(outer: &Oval, inner: Option<&Oval>, bounds: [Point; 2], pieces: &mut Vec<Piece>) {
    for (axis, k) in [(0, 0), (1, 1), (0, 1), (1, 0)] {
        let fixed = bounds[k][1 - axis];
        let (lo, hi) = (bounds[0][axis], bounds[1][axis]);
        let point = |s| {
            if axis == 0 {
                Vec2::new(s, fixed)
            } else {
                Vec2::new(fixed, s)
            }
        };
        let mut cuts = vec![lo, hi];
        for e in std::iter::once(outer).chain(inner) {
            let h = (fixed - e.center[1 - axis]) / e.radii[1 - axis];
            if h.abs() <= 1. {
                let delta = e.radii[axis] * (1. - h * h).sqrt();
                for t in [e.center[axis] - delta, e.center[axis] + delta] {
                    if lo < t && t < hi {
                        cuts.push(t);
                    }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        if axis != k {
            cuts.reverse();
        }
        for pair in cuts.windows(2) {
            let mid = point((pair[0] + pair[1]) / 2.);
            if inside(outer, mid) && !inner.is_some_and(|e| inside(e, mid)) {
                let (p, q) = (point(pair[0]), point(pair[1]));
                pieces.push((
                    p,
                    q,
                    NamedSegment::line(p, q, &format!("clip_{}", pieces.len())),
                ));
            }
        }
    }
}

pub(super) fn profiles(
    outer: &Oval,
    inner: Option<&Oval>,
    clip: Option<[Point; 2]>,
) -> Result6<Vec<Profile>> {
    let mut pieces = vec![];
    let mut holes = vec![];
    rim(outer, false, clip, &mut pieces)?;
    if let Some(e) = inner {
        if clip.is_none_or(|bounds| {
            (0..2).all(|i| {
                bounds[0][i] < e.center[i] - e.radii[i] && e.center[i] + e.radii[i] < bounds[1][i]
            })
        }) {
            let mut ring = vec![];
            rim(e, true, None, &mut ring)?;
            holes.push(ProfileLoop {
                segments: ring.into_iter().rev().map(|(_, _, s)| s).collect(),
            });
        } else {
            rim(e, true, clip, &mut pieces)?;
        }
    }
    if let Some(bounds) = clip {
        sides(outer, inner, bounds, &mut pieces);
    }
    let mut profiles = vec![];
    while let Some((start, mut end, first)) = pieces.pop() {
        let mut segments = vec![first];
        while start.dist(end) > springrep::tol::LINEAR {
            let mut hits = pieces
                .iter()
                .enumerate()
                .filter(|(_, piece)| piece.0.dist(end) <= springrep::tol::LINEAR);
            let (index, _) = hits.next().ok_or("open ellipse boundary")?;
            if hits.next().is_some() {
                return Err("ambiguous ellipse boundary".into());
            }
            let (_, next, segment) = pieces.swap_remove(index);
            end = next;
            segments.push(segment);
        }
        profiles.push(
            Profile::outline(segments)
                .with_holes(std::mem::take(&mut holes))
                .normalized()?,
        );
    }
    if profiles.is_empty() {
        return Err("empty ellipse intersection".into());
    }
    Ok(profiles)
}

// E(t) - d N(t) has derivative E'(t)(1-d*kappa(t)). Match position,
// tangent and second derivative at each knot. Both ends of a drafted
// pull use the same parameter and knots, so rulings follow the normals.
pub(super) fn parallel(e: &Oval, d: f64) -> Result6<Profile> {
    // Fixed subdivision keeps the knot vectors identical across a loft.
    const N: usize = 64;
    let n = N;
    let [a, b] = e.radii;
    if d >= a.min(b).powi(2) / a.max(b) {
        return Err("ellipse inset reaches the minimum curvature radius".into());
    }
    let h = FRAC_PI_2 / n as f64;
    let jet = |t: f64| {
        let (s, c) = t.sin_cos();
        let speed = (a * s).hypot(b * c);
        let k = d * a * b / speed.powi(3);
        let p = Vec3::new(a * c, b * s, 0.);
        let v = Vec3::new(-a * s, b * c, 0.);
        let normal = Vec3::new(b * c, a * s, 0.) * (1. / speed);
        let acc = v * (3. * k * (a * a - b * b) * s * c / speed.powi(2)) - p * (1. - k);
        (
            Vec3::new(e.center[0], e.center[1], 0.) + p - normal * d,
            v * ((1. - k) * h),
            acc * (h * h),
        )
    };
    let mut edges = vec![];
    for q in 0..4 {
        let mut poles = vec![];
        let mut knots = vec![0.; 6];
        for i in 0..n {
            let t = (q * n + i) as f64 * h;
            let (p, v, w) = jet(t);
            let (end, u, z) = jet(t + h);
            if i == 0 {
                poles.push(p);
            } else {
                knots.extend([i as f64 / n as f64; 5]);
            }
            poles.extend([
                p + v * 0.2,
                p + v * 0.4 + w * 0.05,
                end - u * 0.4 + z * 0.05,
                end - u * 0.2,
                end,
            ]);
        }
        knots.extend([1.; 6]);
        let curve = springrep::geom::NurbsCurve::new(5, knots, poles, None)?;
        for i in 0..n * 4 {
            let t = i as f64 / (n * 4) as f64;
            if curve.eval(t).dist(jet((q as f64 + t) * FRAC_PI_2).0) > springrep::tol::LINEAR * 0.01
            {
                return Err("ellipse parallel exceeds interpolation budget".into());
            }
        }
        edges.push(NamedSegment::new(
            springrep::profile::Segment::Nurbs {
                curve,
                reversed: false,
            },
            format!("quarter_{q}"),
        ));
    }
    Ok(Profile::outline(edges).normalized()?)
}
