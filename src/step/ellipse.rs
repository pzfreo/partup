//! Split elliptical rims analytically, retaining exact analytic ellipse arcs.
use super::*;
use crate::ir::{Oval, Point};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

type Piece = (Vec2, Vec2, NamedSegment);

pub(super) fn segment(
    center: [f64; 2],
    radii: [f64; 2],
    angle: f64,
    start: f64,
    sweep: f64,
) -> springrep::profile::Segment {
    let [a, b] = radii;
    let (rotation, major, minor, shift) = if a >= b {
        (angle, a, b, 0.)
    } else {
        (angle + FRAC_PI_2, b, a, FRAC_PI_2)
    };
    springrep::profile::Segment::Ellipse {
        center: Vec2::new(center[0], center[1]),
        rotation,
        major,
        minor,
        start: start - shift,
        sweep,
    }
}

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
    let hole = matches!(mode, Rim::Hole);
    let mut angles: Vec<f64> = Vec::new();
    if let Some([[l, d], [r, u]]) = clip {
        let tol = springrep::tol::LINEAR;
        for coord in [l, r] {
            let ratio = (coord - x) / a;
            if ratio.abs() < 1. {
                let t = ratio.acos();
                for cand in [t.rem_euclid(TAU), (-t).rem_euclid(TAU)] {
                    let py = y + b * cand.sin();
                    if py >= d - tol && py <= u + tol {
                        angles.push(cand);
                    }
                }
            }
        }
        for coord in [d, u] {
            let ratio = (coord - y) / b;
            if ratio.abs() < 1. {
                let t = ratio.acos();
                for cand in [
                    (FRAC_PI_2 + t).rem_euclid(TAU),
                    (FRAC_PI_2 - t).rem_euclid(TAU),
                ] {
                    let px = x + a * cand.cos();
                    if px >= l - tol && px <= r + tol {
                        angles.push(cand);
                    }
                }
            }
        }
    }
    angles.sort_by(f64::total_cmp);
    angles.dedup_by(|u, v| (*u - *v).abs() <= springrep::tol::ANGULAR);
    if angles.len() > 1 && (angles[0] + TAU) - *angles.last().unwrap() <= springrep::tol::ANGULAR {
        angles.pop();
    }
    let keep = |m: Vec2| {
        clip.is_none_or(|[[l, d], [r, u]]| {
            (m.x < l || m.x > r || m.y < d || m.y > u) == matches!(mode, Rim::Outside)
        })
    };
    let cardinal_tangent = || {
        let Some([[l, d], [r, u]]) = clip else {
            return false;
        };
        let tol = springrep::tol::LINEAR;
        let x_touch = ((l - (x + a)).abs() <= tol || (r - (x - a)).abs() <= tol)
            && d <= y + tol
            && u >= y - tol;
        let y_touch = ((d - (y + b)).abs() <= tol || (u - (y - b)).abs() <= tol)
            && l <= x + tol
            && r >= x - tol;
        x_touch || y_touch
    };
    let push_closed = |pieces: &mut Vec<Piece>| -> StepResult<()> {
        if hole && clip.is_some() {
            return Err("ambiguous ellipse boundary".into());
        }
        if matches!(mode, Rim::Outside) && cardinal_tangent() {
            return Err("ambiguous ellipse boundary".into());
        }
        let p = point(0.);
        let seg = NamedSegment::new(
            segment(e.center, e.radii, 0., 0., if hole { -TAU } else { TAU }),
            format!("{}_{}", if hole { "inner" } else { "outer" }, pieces.len()),
        );
        pieces.push((p, p, seg));
        Ok(())
    };
    if angles.is_empty() {
        if keep(point(FRAC_PI_4)) {
            push_closed(pieces)?;
        }
        return Ok(());
    }
    let n = angles.len();
    let kept: Vec<bool> = (0..n)
        .map(|i| {
            let t0 = angles[i];
            let t1 = if i + 1 < n {
                angles[i + 1]
            } else {
                angles[0] + TAU
            };
            keep(point((t0 + t1) / 2.))
        })
        .collect();
    if kept.iter().all(|&k| !k) {
        return Ok(());
    }
    if kept.iter().all(|&k| k) {
        if matches!(mode, Rim::Outside) && n == 1 {
            return Err("ambiguous ellipse boundary".into());
        }
        return push_closed(pieces);
    }
    // Merge maximal contiguous runs of kept intervals (wrapping around n - 1 -> 0)
    // so phantom crossings near a corner cannot split a single arc into micro-segments.
    let first_start = (0..n)
        .find(|&i| kept[i] && !kept[(i + n - 1) % n])
        .expect("mixed kept flags have a false -> true transition");
    let mut offset = 0;
    while offset < n {
        let idx = (first_start + offset) % n;
        if !kept[idx] {
            offset += 1;
            continue;
        }
        let run_start = idx;
        while offset < n && kept[(first_start + offset) % n] {
            offset += 1;
        }
        let run_end = (first_start + offset) % n;
        let t0 = angles[run_start];
        let t1 = if angles[run_end] > t0 {
            angles[run_end]
        } else {
            angles[run_end] + TAU
        };
        let (p, q, start, sweep) = if hole {
            (point(t1), point(t0), t1, -(t1 - t0))
        } else {
            (point(t0), point(t1), t0, t1 - t0)
        };
        let seg = NamedSegment::new(
            segment(e.center, e.radii, 0., start, sweep),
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
        let outline = Profile::outline(segments);
        if outline.loops[0].signed_area2() <= 0. {
            return Err("ambiguous ellipse boundary".into());
        }
        profiles.push(
            outline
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
pub(super) fn is_near_parallel_recess(m: &Model, f: &SweepFeature) -> bool {
    if m.first.motion != Motion::Linear {
        return false;
    }
    let (Section::Ellipse { radii, .. }, Section::Ellipse { radii: b, .. }, Motion::Placed(frame)) =
        (&m.first.section, &f.section, &f.motion)
    else {
        return false;
    };
    if radii != b || radii[0] == radii[1] || f.op != Boolean::Cut {
        return false;
    }
    let norm = frame.x[0].hypot(frame.x[1]);
    let sin = if norm > 0. {
        frame.x[1].abs() / norm
    } else {
        0.
    };
    sin > springrep::tol::ANGULAR && sin <= 1e-2
}

pub(super) fn recess(m: &Model, f: &SweepFeature) -> StepResult<Brep> {
    use springrep::{
        geom::{Curve, NurbsCurve, NurbsSurface},
        sew::{Piece, Span},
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
        || frame.x[1].abs() <= springrep::tol::ANGULAR * frame.x[0].hypot(frame.x[1])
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
            let inner = util::reverse_span(&span(angle, top)?);
            pieces.push(Piece::planar(vec![vec![span(0., top)?, inner]], "end")?);
        }
        floor.push(span(if outside { angle } else { 0. }, z)?);
    }
    pieces.push(Piece::planar(vec![bottom], "start")?);
    pieces.push(Piece::planar(vec![floor], "floor")?);
    let mut out = util::sew_valid_solid(&pieces, &f.feature, "invalid recess")?;
    out.rename_faces(|n| {
        let mut k = n.clone();
        if matches!(k.face.as_str(), "outer" | "start" | "end") {
            k.feature = m.first.feature.clone()
        }
        [k]
    });
    Ok(out)
}
