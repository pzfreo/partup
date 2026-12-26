//! Split elliptical rims analytically, retaining rational quadratics.
use super::*;
use crate::ir::{Oval, Point};
use std::f64::consts::{FRAC_PI_2, TAU};

type Piece = (Vec2, Vec2, NamedSegment);

fn inside(e: &Oval, p: Vec2) -> bool {
    ((p.x - e.center[0]) / e.radii[0]).hypot((p.y - e.center[1]) / e.radii[1]) < 1.
}

enum Rim {
    Outside,
    Inside,
    Hole,
}
fn rim(e: &Oval, mode: Rim, clip: Option<[Point; 2]>, pieces: &mut Vec<Piece>) -> StepResult<()> {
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
            && (m.x < l || m.x > r || m.y < d || m.y > u) != matches!(mode, Rim::Outside)
        {
            continue;
        }
        let w = ((pair[1] - pair[0]) / 2.).cos();
        let pole = Vec2::new(x + a * mid.cos() / w, y + b * mid.sin() / w);
        let (mut p, mut q) = (point(pair[0]), point(pair[1]));
        let hole = matches!(mode, Rim::Hole);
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
fn sides(outer: Option<&Oval>, inner: Option<&Oval>, bounds: [Point; 2], pieces: &mut Vec<Piece>) {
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
        for e in outer.into_iter().chain(inner) {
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
            if outer.is_none_or(|e| inside(e, mid)) && !inner.is_some_and(|e| inside(e, mid)) {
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
    outer: Option<&Oval>,
    inner: Option<&Oval>,
    clip: Option<[Point; 2]>,
) -> StepResult<Vec<Profile>> {
    let mut pieces = vec![];
    let mut holes = vec![];
    if let Some(e) = outer {
        rim(e, Rim::Inside, clip, &mut pieces)?;
    }
    if let Some(e) = inner {
        if clip.is_none_or(|bounds| {
            (0..2).all(|i| {
                bounds[0][i] < e.center[i] - e.radii[i] && e.center[i] + e.radii[i] < bounds[1][i]
            })
        }) {
            let mut ring = vec![];
            rim(e, Rim::Hole, None, &mut ring)?;
            holes.push(ProfileLoop {
                segments: ring.into_iter().rev().map(|(_, _, s)| s).collect(),
            });
        } else {
            rim(e, Rim::Hole, clip, &mut pieces)?;
        }
    }
    if let Some(bounds) = clip {
        sides(outer, inner, bounds, &mut pieces);
    }
    assemble(pieces, holes)
}

// A union keeps the outside spans of each operand, both oriented CCW.
// Reuse the subtraction side test, but never reverse the elliptical rim.
pub(super) fn union(e: &Oval, bounds: [Point; 2]) -> StepResult<Vec<Profile>> {
    let mut pieces = vec![];
    rim(e, Rim::Outside, Some(bounds), &mut pieces)?;
    sides(None, Some(e), bounds, &mut pieces);
    assemble(pieces, vec![])
}

fn assemble(mut pieces: Vec<Piece>, mut holes: Vec<ProfileLoop>) -> StepResult<Vec<Profile>> {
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
pub(super) fn parallel(e: &Oval, d: f64) -> StepResult<Profile> {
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

// Equal concentric ellipses intersect along the bisectors of their axes.
// Split both at these rays instead of classifying nearly coincident faces.
pub(super) fn recess(m: &Model, f: &SweepFeature) -> StepResult<Brep> {
    use springrep::{
        geom::{Curve, NurbsCurve, NurbsSurface},
        sew::{Piece, Span, sew},
    };
    let (
        Section::Ellipse { center, radii },
        Section::Ellipse {
            center: c,
            radii: b,
        },
        Motion::Placed(frame),
    ) = (&m.first.section, &f.section, &f.motion)
    else {
        return Err("ellipse stock and placed tool required".into());
    };
    let [a, b0] = *radii;
    let top = m.first.base + m.first.height;
    let z = frame.origin[2] + f.base;
    if m.first.motion != Motion::Linear
        || m.first.plane != crate::ir::Plane::Xy
        || m.hole.is_some()
        || f.op != Boolean::Cut
        || frame.z != [0., 0., 1.]
        || radii != b
        || a == b0
        || z <= m.first.base
        || z >= top
        || z + f.height < top
        || *c != [0., 0.]
        || frame.origin[..2] != center[..]
    {
        return Err("not a concentric recess".into());
    }
    let angle = frame.x[1].atan2(frame.x[0]);
    let [x, y] = *center;
    let mut pieces = vec![];
    let mut bottom = vec![];
    let mut floor = vec![];
    for i in 0..4 {
        let theta = angle / 2. + i as f64 * FRAC_PI_2;
        let arc = |rot: f64, h: f64| -> StepResult<NurbsCurve> {
            let param = |v: f64| (a * (v - rot).sin()).atan2(b0 * (v - rot).cos());
            let t = param(theta);
            let end = t + (param(theta + FRAC_PI_2) - t).rem_euclid(TAU);
            let mid = (t + end) * 0.5;
            let w = ((end - t) * 0.5).cos();
            let p = |u: f64, k: f64| {
                let (s, c) = rot.sin_cos();
                let (i, j) = (a * u.cos() / k, b0 * u.sin() / k);
                Vec3::new(x + i * c - j * s, y + i * s + j * c, h)
            };
            Ok(NurbsCurve::new(
                2,
                vec![0., 0., 0., 1., 1., 1.],
                vec![p(t, 1.), p(mid, w), p(end, 1.)],
                Some(vec![1., w, 1.]),
            )?)
        };
        let wall = |rot, h, k, role: &str| -> StepResult<Piece> {
            let curve = arc(rot, h)?;
            let net = curve
                .control_points()
                .iter()
                .flat_map(|&p| [p, Vec3::new(p.x, p.y, k)])
                .collect();
            let weights = curve
                .weights()
                .unwrap()
                .iter()
                .flat_map(|&w| [w, w])
                .collect();
            Ok(Piece::whole(
                NurbsSurface::new(
                    (2, 1),
                    (curve.knots().to_vec(), vec![0., 0., 1., 1.]),
                    (3, 2),
                    net,
                    Some(weights),
                )?,
                role,
            )?)
        };
        let span = |rot, h| -> StepResult<Span> {
            Ok(Span::new(Curve::Nurbs(Box::new(arc(rot, h)?)), 0., 1.))
        };
        bottom.push(span(0., m.first.base)?);
        let mid = arc(0., z)?.eval(0.5) - Vec3::new(x, y, z);
        let (s, c) = angle.sin_cos();
        let outside = ((mid.x * c + mid.y * s) / a).hypot((mid.y * c - mid.x * s) / b0) > 1.;
        pieces.push(wall(0., m.first.base, z, "outer")?);
        if outside {
            pieces.push(wall(0., z, top, "outer")?);
            pieces.push(wall(angle, z, top, "side")?);
            let mut inner = span(angle, top)?;
            std::mem::swap(&mut inner.t0, &mut inner.t1);
            pieces.push(Piece::planar(vec![vec![span(0., top)?, inner]], "end")?);
        }
        floor.push(span(if outside { angle } else { 0. }, z)?);
    }
    pieces.push(Piece::planar(vec![bottom], "start")?);
    pieces.push(Piece::planar(vec![floor], "floor")?);
    let mut out = sew(&pieces, springrep::tol::LINEAR, &f.feature)?;
    out.rename_faces(|n| {
        let mut k = n.clone();
        if matches!(k.face.as_str(), "outer" | "start" | "end") {
            k.feature = m.first.feature.clone()
        }
        [k]
    });
    if out.solid_ids().count() != 1 || !springrep::check::check(&out).is_empty() {
        return Err("invalid recess".into());
    }
    Ok(out)
}
