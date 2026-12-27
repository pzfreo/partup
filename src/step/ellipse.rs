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

use super::finish::Fallback;
use super::util::{outward_plane_normal, restore_face_names, reverse_span, sew_valid_solid};
use springrep::{
    geom::{Curve, Ellipse as GeomEllipse, NurbsSurface, Surface},
    math::Vec3,
    sew::{Piece as SewPiece, Span},
    tol::{ANGULAR, LINEAR},
    topo::{Brep, CoedgeId, EdgeId, FaceId, FaceName, LoopId},
};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::FRAC_1_SQRT_2;

enum WallKind {
    PurePeriodic {
        wall_id: FaceId,
        wall_loop_idx: usize,
    },
    SplitFaces {
        wall_faces: Vec<FaceId>,
        seam_angles: Vec<f64>,
    },
}

struct EllipticLoop {
    plane_id: FaceId,
    plane_loop_idx: usize,
    origin: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
    w_axis: Vec3,
    major: f64,
    minor: f64,
    /// `+1.0` when `plane_id` lies outside the ellipse (boss foot / hole rim),
    /// `-1.0` when `plane_id` lies inside the ellipse (boss top rim / pocket floor).
    dir: f64,
    /// `true` when the dihedral corner is concave (`plane_normal · w_axis > 0`).
    concave: bool,
    loop_edges: BTreeSet<EdgeId>,
    wall_kind: WallKind,
}

impl EllipticLoop {
    fn ellipse_point(&self, theta: f64) -> Vec3 {
        let (s, c) = theta.sin_cos();
        self.origin + self.x_axis * (self.major * c) + self.y_axis * (self.minor * s)
    }

    fn outward_normal(&self, theta: f64) -> Vec3 {
        let (s, c) = theta.sin_cos();
        let speed = (self.major * s).hypot(self.minor * c);
        (self.x_axis * (self.minor * c) + self.y_axis * (self.major * s)) * (1. / speed)
    }

    fn offset_point(&self, theta: f64, r: f64) -> Vec3 {
        self.ellipse_point(theta) + self.outward_normal(theta) * (self.dir * r)
    }

    fn angle_of(&self, p: Vec3) -> f64 {
        let d = p - self.origin;
        (d.dot(self.y_axis) / self.minor)
            .atan2(d.dot(self.x_axis) / self.major)
            .rem_euclid(TAU)
    }

    fn swap_v(&self) -> bool {
        self.concave != (self.dir < 0.)
    }

    /// Position, first derivative, and second derivative (scaled by `h` and `h^2`)
    /// of `E(t) - d * n_e(t)` along the ellipse parameter `t`.
    fn jet(&self, theta: f64, d: f64, h: f64) -> (Vec3, Vec3, Vec3) {
        let (s, c) = theta.sin_cos();
        let a = self.major;
        let b = self.minor;
        let speed = (a * s).hypot(b * c);
        let k = d * a * b / speed.powi(3);
        let p = self.x_axis * (a * c) + self.y_axis * (b * s);
        let v = -self.x_axis * (a * s) + self.y_axis * (b * c);
        let normal = (self.x_axis * (b * c) + self.y_axis * (a * s)) * (1. / speed);
        let acc = v * (3. * k * (a * a - b * b) * s * c / speed.powi(2)) - p * (1. - k);
        (
            self.origin + p - normal * d,
            v * ((1. - k) * h),
            acc * (h * h),
        )
    }
}

fn edge_span(b: &Brep, cid: CoedgeId) -> Option<Span> {
    let co = b.coedge(cid);
    let edge = b.edge(co.edge);
    let curve = edge.curve.as_ref()?.clone();
    let s = Span::new(curve, edge.range.0, edge.range.1);
    Some(if co.reversed { reverse_span(&s) } else { s })
}

fn sample_loop_2d(body: &Brep, lp_id: LoopId, origin: Vec3, u: Vec3, v: Vec3) -> Option<Vec<Vec2>> {
    const TARGET_SAGITTA: f64 = 1e-4;
    let mut poly = Vec::new();
    for &cid in &body.lp(lp_id).coedges {
        let co = body.coedge(cid);
        let edge = body.edge(co.edge);
        let curve = edge.curve.as_ref()?;
        let (t0, t1) = if co.reversed {
            (edge.range.1, edge.range.0)
        } else {
            edge.range
        };
        let dt = (t1 - t0).abs();
        let steps = match curve {
            Curve::Line(_) => 1usize,
            Curve::Circle(c) => {
                ((dt * (c.radius / (8. * TARGET_SAGITTA)).sqrt()).ceil() as usize).clamp(64, 1024)
            }
            Curve::Ellipse(e) => {
                ((dt * (e.major / (8. * TARGET_SAGITTA)).sqrt()).ceil() as usize).clamp(64, 1024)
            }
            Curve::BSpline(_) | Curve::Nurbs(_) => 256,
            _ => 128,
        };
        for i in 0..steps {
            let frac = i as f64 / steps as f64;
            let p = curve.eval(t0 + (t1 - t0) * frac) - origin;
            poly.push(Vec2::new(p.dot(u), p.dot(v)));
        }
    }
    if poly.len() < 3 {
        return None;
    }
    Some(poly)
}

fn poly_signed_area(poly: &[Vec2]) -> f64 {
    let n = poly.len();
    let mut sum = 0.;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        sum += a.x * b.y - a.y * b.x;
    }
    0.5 * sum
}

fn point_to_poly_distance(p: Vec2, poly: &[Vec2]) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let ab = b - a;
        let len2 = ab.x * ab.x + ab.y * ab.y;
        let t = if len2 > 0. {
            ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / len2
        } else {
            0.
        }
        .clamp(0., 1.);
        let q = Vec2::new(a.x + ab.x * t, a.y + ab.y * t);
        best = best.min(p.dist(q));
    }
    best
}

fn point_in_poly(p: Vec2, poly: &[Vec2]) -> bool {
    let n = poly.len();
    let mut inside = false;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if (a.y > p.y) != (b.y > p.y) {
            let x_cross = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if p.x < x_cross {
                inside = !inside;
            }
        }
    }
    inside
}

fn segments_intersect_2d(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let orient = |p: Vec2, q: Vec2, r: Vec2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    (o1 * o2 < 0.) && (o3 * o4 < 0.)
}

fn polys_cross_2d(a: &[Vec2], b: &[Vec2]) -> bool {
    let na = a.len();
    let nb = b.len();
    for i in 0..na {
        let a0 = a[i];
        let a1 = a[(i + 1) % na];
        let (ax_lo, ax_hi) = (a0.x.min(a1.x), a0.x.max(a1.x));
        let (ay_lo, ay_hi) = (a0.y.min(a1.y), a0.y.max(a1.y));
        for j in 0..nb {
            let b0 = b[j];
            let b1 = b[(j + 1) % nb];
            if ax_hi < b0.x.min(b1.x)
                || ax_lo > b0.x.max(b1.x)
                || ay_hi < b0.y.min(b1.y)
                || ay_lo > b0.y.max(b1.y)
            {
                continue;
            }
            if segments_intersect_2d(a0, a1, b0, b1) {
                return true;
            }
        }
    }
    false
}

fn poly_min_distance(a: &[Vec2], b: &[Vec2]) -> f64 {
    if polys_cross_2d(a, b) {
        return 0.;
    }
    let mut best = f64::INFINITY;
    for &p in a {
        best = best.min(point_to_poly_distance(p, b));
    }
    for &p in b {
        best = best.min(point_to_poly_distance(p, a));
    }
    best
}

fn ellipses_match_in_plane(
    a: &GeomEllipse,
    b: &GeomEllipse,
    plane_origin: Vec3,
    plane_z: Vec3,
) -> bool {
    let tol = LINEAR * 10.;
    let proj = |p: Vec3| p - plane_z * (p - plane_origin).dot(plane_z);
    if proj(a.frame.origin).dist(proj(b.frame.origin)) > tol {
        return false;
    }
    if (a.major - b.major).abs() > tol || (a.minor - b.minor).abs() > tol {
        return false;
    }
    if (a.major - a.minor).abs() > LINEAR && a.frame.x.dot(b.frame.x).abs() < 1. - 1e-8 {
        return false;
    }
    true
}

/// Build one exact degree-`(5, 2)` rational rolling-ball NURBS fillet patch
/// spanning `theta ∈ [t0, t1]` (`0 < t1 - t0 <= π/2`).
fn build_fillet_patch(
    info: &EllipticLoop,
    t0: f64,
    t1: f64,
    r: f64,
    label: &str,
) -> StepResult<SewPiece> {
    let d_offset = -info.dir * r;
    let swap_v = info.swap_v();
    for n in [32usize, 64, 128] {
        let h = (t1 - t0) / n as f64;
        let mut knots_u = vec![0.; 6];
        let mut row_a = Vec::with_capacity(5 * n + 1);
        let mut row_b = Vec::with_capacity(5 * n + 1);
        let mut row_d = Vec::with_capacity(5 * n + 1);
        for i in 0..n {
            let ta = t0 + i as f64 * h;
            let tb = t0 + (i + 1) as f64 * h;
            let (pa, va, wa) = info.jet(ta, 0., h);
            let (pb, vb, wb) = info.jet(tb, 0., h);
            let (da, dva, dwa) = info.jet(ta, d_offset, h);
            let (db, dvb, dwb) = info.jet(tb, d_offset, h);
            if i == 0 {
                row_b.push(pa);
                row_a.push(pa + info.w_axis * r);
                row_d.push(da);
            } else {
                knots_u.extend([i as f64 / n as f64; 5]);
            }
            let b_seg = [
                pa + va * 0.2,
                pa + va * 0.4 + wa * 0.05,
                pb - vb * 0.4 + wb * 0.05,
                pb - vb * 0.2,
                pb,
            ];
            let d_seg = [
                da + dva * 0.2,
                da + dva * 0.4 + dwa * 0.05,
                db - dvb * 0.4 + dwb * 0.05,
                db - dvb * 0.2,
                db,
            ];
            for p in b_seg {
                row_b.push(p);
                row_a.push(p + info.w_axis * r);
            }
            row_d.extend(d_seg);
        }
        knots_u.extend([1.; 6]);
        let nu = row_b.len();
        let mut net = Vec::with_capacity(nu * 3);
        let mut weights = Vec::with_capacity(nu * 3);
        for i in 0..nu {
            if swap_v {
                net.push(row_d[i]);
                net.push(row_b[i]);
                net.push(row_a[i]);
            } else {
                net.push(row_a[i]);
                net.push(row_b[i]);
                net.push(row_d[i]);
            }
            weights.push(1.);
            weights.push(FRAC_1_SQRT_2);
            weights.push(1.);
        }
        let surf = NurbsSurface::new(
            (5, 2),
            (knots_u, vec![0., 0., 0., 1., 1., 1.]),
            (nu, 3),
            net,
            Some(weights),
        )?;
        // Verify both contact curves and mid-arc rolling-ball radius against exact analytic values.
        let mut ok = true;
        let samples = n * 4;
        for s in 0..=samples {
            let u = s as f64 / samples as f64;
            let theta = t0 + (t1 - t0) * u;
            let exact_p = info.ellipse_point(theta);
            let exact_a = exact_p + info.w_axis * r;
            let exact_d = info.offset_point(theta, r);
            let ball_center = exact_d + info.w_axis * r;
            let (got_a, got_d) = if swap_v {
                (surf.eval(u, 1.), surf.eval(u, 0.))
            } else {
                (surf.eval(u, 0.), surf.eval(u, 1.))
            };
            if got_a.dist(exact_a) > LINEAR * 0.05 || got_d.dist(exact_d) > LINEAR * 0.05 {
                ok = false;
                break;
            }
            let mid = surf.eval(u, 0.5);
            if (mid.dist(ball_center) - r).abs() > LINEAR * 0.1 {
                ok = false;
                break;
            }
        }
        if ok {
            return Ok(SewPiece::whole(surf, label)?);
        }
    }
    Err("elliptic fillet exceeds interpolation budget".into())
}

fn split_angles_for_loop(seam_angles: &[f64]) -> Vec<f64> {
    if seam_angles.is_empty() {
        return vec![0., FRAC_PI_2, std::f64::consts::PI, 3. * FRAC_PI_2];
    }
    let mut seams: Vec<f64> = seam_angles.iter().map(|a| a.rem_euclid(TAU)).collect();
    seams.sort_by(f64::total_cmp);
    seams.dedup_by(|a, b| (*a - *b).abs() <= ANGULAR);
    if seams.len() > 1 && (seams[0] + TAU) - *seams.last().unwrap() <= ANGULAR {
        seams.pop();
    }
    // Preserve every seam angle verbatim and subdivide any arc > π/2 evenly.
    let mut out = Vec::new();
    for i in 0..seams.len() {
        let a = seams[i];
        let b = if i + 1 < seams.len() {
            seams[i + 1]
        } else {
            seams[0] + TAU
        };
        let parts = ((b - a) / FRAC_PI_2).ceil().max(1.) as usize;
        for k in 0..parts {
            out.push((a + (b - a) * (k as f64 / parts as f64)).rem_euclid(TAU));
        }
    }
    out.sort_by(f64::total_cmp);
    out
}

fn trim_vertical_seam_span_multi(
    body: &Brep,
    cid: CoedgeId,
    edits: &[(Vec3, Vec3)],
    r: f64,
) -> Option<Span> {
    let co = body.coedge(cid);
    let edge = body.edge(co.edge);
    let Some(Curve::Line(line)) = &edge.curve else {
        return None;
    };
    let dir_unit = line.dir.unit()?;
    let p0 = line.origin + line.dir * edge.range.0;
    let p1 = line.origin + line.dir * edge.range.1;
    let (mut t0, mut t1) = edge.range;
    let mut touched = false;
    for &(origin, w_axis) in edits {
        if dir_unit.dot(w_axis).abs() < 1. - 1e-9 {
            continue;
        }
        let w0 = (p0 - origin).dot(w_axis);
        let w1 = (p1 - origin).dot(w_axis);
        let rate = line.dir.dot(w_axis);
        if w0.abs() <= LINEAR * 10. && w1 > r + LINEAR {
            t0 = edge.range.0 + (r - w0) / rate;
            touched = true;
        } else if w1.abs() <= LINEAR * 10. && w0 > r + LINEAR {
            t1 = edge.range.1 + (r - w1) / rate;
            touched = true;
        }
    }
    if !touched {
        return None;
    }
    let orig_dt = edge.range.1 - edge.range.0;
    let new_dt = t1 - t0;
    if new_dt * orig_dt <= 0.
        || (line.origin + line.dir * t0).dist(line.origin + line.dir * t1) <= LINEAR
    {
        return None;
    }
    let span = Span::new(Curve::Line(line.clone()), t0, t1);
    Some(if co.reversed {
        reverse_span(&span)
    } else {
        span
    })
}

/// Analytic rolling-ball fillet along closed loops where an extruded elliptic wall
/// meets a perpendicular planar face (boss foot, hole rim, boss top rim, pocket floor; #198).
pub(super) fn finish(body: &Brep, edges: &[EdgeId], r: f64, name: &str) -> Fallback {
    if edges.is_empty() || !r.is_finite() || r <= LINEAR {
        return Fallback::NotApplicable;
    }
    let mut solids = body.solid_ids();
    let Some(sid) = solids.next() else {
        return Fallback::NotApplicable;
    };
    if solids.next().is_some() || body.solid(sid).shells.len() != 1 {
        return Fallback::NotApplicable;
    }

    let selected_set: BTreeSet<EdgeId> = edges.iter().copied().collect();

    // Group selected edges by `(plane_id, plane_loop_idx)` and verify elliptic-wall-to-plane structure.
    struct EdgeMatch {
        wall_id: FaceId,
        wall_ellipse: GeomEllipse,
    }
    let mut grouped: BTreeMap<(FaceId, usize), Vec<(EdgeId, EdgeMatch)>> = BTreeMap::new();
    for &eid in &selected_set {
        let e = body.edge(eid);
        if e.is_degenerate() {
            return Fallback::NotApplicable;
        }
        let Some(Curve::Ellipse(e_ell)) = &e.curve else {
            return Fallback::NotApplicable;
        };
        let uses = body.edge_uses(eid);
        if uses.len() != 2 {
            return Fallback::NotApplicable;
        }
        let f0 = body.coedge_face(uses[0]);
        let f1 = body.coedge_face(uses[1]);
        if f0 == f1 {
            return Fallback::NotApplicable;
        }
        let (plane_id, plane_co, wall_id) = match (&body.face(f0).surface, &body.face(f1).surface) {
            (Surface::Plane(_), Surface::Extrusion(_)) => (f0, uses[0], f1),
            (Surface::Extrusion(_), Surface::Plane(_)) => (f1, uses[1], f0),
            _ => return Fallback::NotApplicable,
        };
        let Surface::Plane(plane) = &body.face(plane_id).surface else {
            return Fallback::NotApplicable;
        };
        let Surface::Extrusion(ext) = &body.face(wall_id).surface else {
            return Fallback::NotApplicable;
        };
        let Curve::Ellipse(w_ell) = &ext.curve else {
            return Fallback::NotApplicable;
        };
        let Some(ext_dir) = ext.dir.unit() else {
            return Fallback::NotApplicable;
        };
        if ext_dir.dot(plane.frame.z).abs() < 1. - 1e-9
            || w_ell.frame.z.dot(plane.frame.z).abs() < 1. - 1e-9
            || w_ell.major <= LINEAR
            || w_ell.minor <= LINEAR
        {
            return Fallback::NotApplicable;
        }
        if (e_ell.frame.origin - plane.frame.origin)
            .dot(plane.frame.z)
            .abs()
            > LINEAR * 10.
            || !ellipses_match_in_plane(e_ell, w_ell, plane.frame.origin, plane.frame.z)
        {
            return Fallback::NotApplicable;
        }
        let Some(plane_loop_idx) = body
            .face(plane_id)
            .loops
            .iter()
            .position(|&lp| body.lp(lp).coedges.contains(&plane_co))
        else {
            return Fallback::NotApplicable;
        };
        grouped
            .entry((plane_id, plane_loop_idx))
            .or_default()
            .push((
                eid,
                EdgeMatch {
                    wall_id,
                    wall_ellipse: w_ell.clone(),
                },
            ));
    }

    if grouped.is_empty() {
        return Fallback::NotApplicable;
    }

    // Validate each loop's topology, frame, orientation, and wall clearance.
    let mut loops_to_fillet: Vec<EllipticLoop> = Vec::with_capacity(grouped.len());
    for ((plane_id, plane_loop_idx), matches) in grouped {
        let plane_face = body.face(plane_id);
        let Some(plane_n) = outward_plane_normal(plane_face) else {
            return Fallback::NotApplicable;
        };
        let Surface::Plane(plane) = &plane_face.surface else {
            return Fallback::NotApplicable;
        };
        let plane_lp = body.lp(plane_face.loops[plane_loop_idx]);
        let loop_edges: BTreeSet<EdgeId> = plane_lp
            .coedges
            .iter()
            .map(|&cid| body.coedge(cid).edge)
            .collect();
        if loop_edges.len() != matches.len()
            || !loop_edges.iter().all(|id| selected_set.contains(id))
        {
            return Fallback::NotApplicable;
        }
        let ref_ell = &matches[0].1.wall_ellipse;
        if !matches.iter().all(|(_, m)| {
            ellipses_match_in_plane(&m.wall_ellipse, ref_ell, plane.frame.origin, plane.frame.z)
        }) {
            return Fallback::NotApplicable;
        }
        let wall_ids: BTreeSet<FaceId> = matches.iter().map(|(_, m)| m.wall_id).collect();
        let origin = ref_ell.frame.origin
            - plane_n * (ref_ell.frame.origin - plane.frame.origin).dot(plane_n);

        // Determine which side of `plane` the wall faces occupy.
        let mut max_pos = 0.0f64;
        let mut max_neg = 0.0f64;
        for &wid in &wall_ids {
            for &lp_id in &body.face(wid).loops {
                for &cid in &body.lp(lp_id).coedges {
                    let co = body.coedge(cid);
                    if loop_edges.contains(&co.edge) {
                        continue;
                    }
                    let edge = body.edge(co.edge);
                    let Some(curve) = &edge.curve else {
                        return Fallback::NotApplicable;
                    };
                    for k in 0..=8 {
                        let t = edge.range.0 + (edge.range.1 - edge.range.0) * (k as f64 / 8.);
                        let w = (curve.eval(t) - origin).dot(plane_n);
                        if w > max_pos {
                            max_pos = w;
                        }
                        if -w > max_neg {
                            max_neg = -w;
                        }
                    }
                }
            }
        }
        let w_axis = if max_pos > LINEAR && max_neg <= LINEAR * 10. {
            plane_n
        } else if max_neg > LINEAR && max_pos <= LINEAR * 10. {
            -plane_n
        } else {
            return Fallback::NotApplicable;
        };
        let concave = plane_n.dot(w_axis) > 0.;
        let Some(x_axis) = ref_ell.frame.x.unit() else {
            return Fallback::NotApplicable;
        };
        let Some(y_axis) = w_axis.cross(x_axis).unit() else {
            return Fallback::NotApplicable;
        };
        if ref_ell.frame.y.dot(y_axis).abs() < 1. - 1e-9 {
            return Fallback::NotApplicable;
        }

        // Determine `dir` (+1 outward from ellipse on plane, -1 inward toward ellipse on plane).
        let mut dir_opt: Option<f64> = None;
        let mut sample_theta = None;
        for &cid in &plane_lp.coedges {
            let co = body.coedge(cid);
            let edge = body.edge(co.edge);
            let Some(Curve::Ellipse(e_ell)) = &edge.curve else {
                return Fallback::NotApplicable;
            };
            let t_mid = 0.5 * (edge.range.0 + edge.range.1);
            let p_mid = edge.curve.as_ref().unwrap().eval(t_mid);
            let (s, c) = t_mid.sin_cos();
            let raw_t = -e_ell.frame.x * (e_ell.major * s) + e_ell.frame.y * (e_ell.minor * c);
            let dt = edge.range.1 - edge.range.0;
            let sign = if co.reversed {
                -dt.signum()
            } else {
                dt.signum()
            };
            let Some(t_co) = (raw_t * sign).unit() else {
                return Fallback::NotApplicable;
            };
            let in_plane = plane_n.cross(t_co);
            let d_mid = p_mid - origin;
            let theta = (d_mid.dot(y_axis) / ref_ell.minor)
                .atan2(d_mid.dot(x_axis) / ref_ell.major)
                .rem_euclid(TAU);
            let (st, ct) = theta.sin_cos();
            let Some(n_e) = (x_axis * (ref_ell.minor * ct) + y_axis * (ref_ell.major * st)).unit()
            else {
                return Fallback::NotApplicable;
            };
            let dot = in_plane.dot(n_e);
            if dot.abs() < 0.99 {
                return Fallback::NotApplicable;
            }
            let d = if dot > 0. { 1. } else { -1. };
            if let Some(prev) = dir_opt
                && prev != d
            {
                return Fallback::NotApplicable;
            }
            dir_opt = Some(d);
            sample_theta = Some((
                theta,
                matches
                    .iter()
                    .find(|(id, _)| *id == co.edge)
                    .unwrap()
                    .1
                    .wall_id,
            ));
        }
        let Some(dir) = dir_opt else {
            return Fallback::NotApplicable;
        };
        let Some((theta_check, sample_wall)) = sample_theta else {
            return Fallback::NotApplicable;
        };

        // Cross-check wall outward normal consistency at a small step up the wall.
        {
            let wf = body.face(sample_wall);
            let (st, ct) = theta_check.sin_cos();
            let n_e = (x_axis * (ref_ell.minor * ct) + y_axis * (ref_ell.major * st))
                .unit()
                .unwrap();
            let probe = origin
                + x_axis * (ref_ell.major * ct)
                + y_axis * (ref_ell.minor * st)
                + w_axis * (max_pos.max(max_neg) * 0.1).min(0.05);
            let uv = wf.surface.project(probe);
            let mut wn = wf.surface.normal(uv.x, uv.y);
            if wf.reversed {
                wn = -wn;
            }
            let expected_sign = if concave { dir } else { -dir };
            if wn.dot(n_e) * expected_sign < 0.99 {
                return Fallback::NotApplicable;
            }
        }

        // Check curvature limit for inward fillets (`dir < 0`).
        let min_curv_radius =
            ref_ell.minor.min(ref_ell.major).powi(2) / ref_ell.major.max(ref_ell.minor);
        if dir < 0. && r >= min_curv_radius - LINEAR {
            return Fallback::Rejected(
                format!(
                    "{name}: fillet radius {r} exceeds minimum ellipse curvature radius {min_curv_radius:.6}"
                )
                .into(),
            );
        }

        // Classify wall topology (`PurePeriodic` vs `SplitFaces`) and verify wall height > r.
        let mut wall_kind = None;
        if wall_ids.len() == 1 {
            let wid = *wall_ids.iter().next().unwrap();
            let wf = body.face(wid);
            if wf.loops.len() >= 2
                && let Some(wall_loop_idx) = wf.loops.iter().position(|&lp_id| {
                    let es: BTreeSet<EdgeId> = body
                        .lp(lp_id)
                        .coedges
                        .iter()
                        .map(|&cid| body.coedge(cid).edge)
                        .collect();
                    es == loop_edges && body.lp(lp_id).coedges.len() == loop_edges.len()
                })
            {
                let mut min_other_w = f64::INFINITY;
                for (li, &lp_id) in wf.loops.iter().enumerate() {
                    if li == wall_loop_idx {
                        continue;
                    }
                    for &cid in &body.lp(lp_id).coedges {
                        let edge = body.edge(body.coedge(cid).edge);
                        let Some(curve) = &edge.curve else {
                            return Fallback::NotApplicable;
                        };
                        let steps = if matches!(curve, Curve::Line(_)) {
                            1usize
                        } else {
                            64usize
                        };
                        for k in 0..=steps {
                            let t = edge.range.0
                                + (edge.range.1 - edge.range.0) * (k as f64 / steps as f64);
                            let w = (curve.eval(t) - origin).dot(w_axis);
                            min_other_w = min_other_w.min(w);
                        }
                    }
                }
                if min_other_w <= r + LINEAR {
                    return Fallback::Rejected(
                        format!("{name}: fillet radius {r} exceeds elliptic wall height").into(),
                    );
                }
                wall_kind = Some(WallKind::PurePeriodic {
                    wall_id: wid,
                    wall_loop_idx,
                });
            }
        }
        let wall_kind = match wall_kind {
            Some(k) => k,
            None => {
                // Verify split-face elliptic walls with vertical line seam edges, and
                // include all endpoint angles of `loop_edges` so every split vertex aligns.
                let mut seam_angles = Vec::new();
                for &eid in &loop_edges {
                    let edge = body.edge(eid);
                    if let Some(curve) = &edge.curve {
                        for t in [edge.range.0, edge.range.1] {
                            let d = curve.eval(t) - origin;
                            seam_angles.push(
                                (d.dot(y_axis) / ref_ell.minor)
                                    .atan2(d.dot(x_axis) / ref_ell.major)
                                    .rem_euclid(TAU),
                            );
                        }
                    }
                }
                let mut height_failed = false;
                let mut ok = true;
                for &wid in &wall_ids {
                    let wf = body.face(wid);
                    for &lp_id in &wf.loops {
                        for &cid in &body.lp(lp_id).coedges {
                            let co = body.coedge(cid);
                            if loop_edges.contains(&co.edge) {
                                continue;
                            }
                            let edge = body.edge(co.edge);
                            let Some(curve) = &edge.curve else {
                                ok = false;
                                break;
                            };
                            let p0 = curve.eval(edge.range.0);
                            let p1 = curve.eval(edge.range.1);
                            let w0 = (p0 - origin).dot(w_axis);
                            let w1 = (p1 - origin).dot(w_axis);
                            if w0.abs() <= LINEAR * 10. || w1.abs() <= LINEAR * 10. {
                                let Some(Curve::Line(line)) = &edge.curve else {
                                    ok = false;
                                    break;
                                };
                                let Some(du) = line.dir.unit() else {
                                    ok = false;
                                    break;
                                };
                                if du.dot(w_axis).abs() < 1. - 1e-9 {
                                    ok = false;
                                    break;
                                }
                                let other_w = if w0.abs() <= LINEAR * 10. { w1 } else { w0 };
                                if other_w <= r + LINEAR {
                                    height_failed = true;
                                }
                                let p_base = if w0.abs() <= LINEAR * 10. { p0 } else { p1 };
                                let d = p_base - origin;
                                seam_angles.push(
                                    (d.dot(y_axis) / ref_ell.minor)
                                        .atan2(d.dot(x_axis) / ref_ell.major)
                                        .rem_euclid(TAU),
                                );
                            } else {
                                let steps = if matches!(curve, Curve::Line(_)) {
                                    1usize
                                } else {
                                    64usize
                                };
                                for k in 0..=steps {
                                    let t = edge.range.0
                                        + (edge.range.1 - edge.range.0) * (k as f64 / steps as f64);
                                    if (curve.eval(t) - origin).dot(w_axis) <= r + LINEAR {
                                        height_failed = true;
                                    }
                                }
                            }
                        }
                        if !ok {
                            break;
                        }
                    }
                    if !ok {
                        break;
                    }
                }
                if !ok {
                    return Fallback::NotApplicable;
                }
                if height_failed {
                    return Fallback::Rejected(
                        format!("{name}: fillet radius {r} exceeds elliptic wall height").into(),
                    );
                }
                WallKind::SplitFaces {
                    wall_faces: wall_ids.into_iter().collect(),
                    seam_angles,
                }
            }
        };

        loops_to_fillet.push(EllipticLoop {
            plane_id,
            plane_loop_idx,
            origin,
            x_axis,
            y_axis,
            w_axis,
            major: ref_ell.major,
            minor: ref_ell.minor,
            dir,
            concave,
            loop_edges,
            wall_kind,
        });
    }

    // If two filleted loops share the same periodic wall face (e.g. both bottom & top of one boss),
    // verify the wall height exceeds `2r`.
    {
        let mut per_wall: BTreeMap<FaceId, Vec<&EllipticLoop>> = BTreeMap::new();
        for lp in &loops_to_fillet {
            match &lp.wall_kind {
                WallKind::PurePeriodic { wall_id, .. } => {
                    per_wall.entry(*wall_id).or_default().push(lp);
                }
                WallKind::SplitFaces { wall_faces, .. } => {
                    for &wid in wall_faces {
                        per_wall.entry(wid).or_default().push(lp);
                    }
                }
            }
        }
        for (_, group) in per_wall {
            if group.len() > 2 {
                return Fallback::NotApplicable;
            }
            if group.len() == 2 {
                let (a, b) = (group[0], group[1]);
                if a.w_axis.dot(b.w_axis) > -1. + 1e-9 {
                    return Fallback::NotApplicable;
                }
                let sep = (b.origin - a.origin).dot(a.w_axis);
                if sep <= 2. * r + LINEAR {
                    return Fallback::Rejected(
                        format!("{name}: opposing elliptic fillets collide on shared wall").into(),
                    );
                }
            }
        }
    }

    // Validate plane-face clearance for every affected plane face (no boundary/hole crossings).
    let mut loops_by_plane: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
    for (idx, lp) in loops_to_fillet.iter().enumerate() {
        loops_by_plane.entry(lp.plane_id).or_default().push(idx);
    }
    for (&plane_id, indices) in &loops_by_plane {
        let plane_face = body.face(plane_id);
        let Surface::Plane(plane) = &plane_face.surface else {
            return Fallback::NotApplicable;
        };
        let u = plane.frame.x;
        let v = plane.frame.y;
        let p_orig = plane.frame.origin;

        let mut orig_polys = Vec::with_capacity(plane_face.loops.len());
        for &lp_id in &plane_face.loops {
            let Some(poly) = sample_loop_2d(body, lp_id, p_orig, u, v) else {
                return Fallback::NotApplicable;
            };
            orig_polys.push(poly);
        }
        let outer_idx = orig_polys
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| {
                poly_signed_area(a)
                    .abs()
                    .total_cmp(&poly_signed_area(b).abs())
            })
            .map(|(i, _)| i)
            .unwrap_or(0);

        let modified_loop_indices: BTreeSet<usize> = indices
            .iter()
            .map(|&i| loops_to_fillet[i].plane_loop_idx)
            .collect();

        let mut d_polys: Vec<(usize, f64, Vec<Vec2>)> = Vec::with_capacity(indices.len());
        for &i in indices {
            let lp = &loops_to_fillet[i];
            if (lp.dir > 0.) == (lp.plane_loop_idx == outer_idx) {
                return Fallback::NotApplicable;
            }
            let n_samples =
                ((TAU * ((lp.major + r) / (8. * 1e-4)).sqrt()).ceil() as usize).clamp(256, 1024);
            let mut d_poly = Vec::with_capacity(n_samples);
            for k in 0..n_samples {
                let theta = k as f64 * (TAU / n_samples as f64);
                let q = lp.offset_point(theta, r) - p_orig;
                d_poly.push(Vec2::new(q.dot(u), q.dot(v)));
            }
            // Check clearance against every unmodified loop of `plane_face`.
            for (li, other_poly) in orig_polys.iter().enumerate() {
                if modified_loop_indices.contains(&li) {
                    continue;
                }
                if poly_min_distance(&d_poly, other_poly) <= LINEAR * 10. {
                    return Fallback::Rejected(
                        format!(
                            "{name}: elliptic fillet radius {r} does not fit on supporting face"
                        )
                        .into(),
                    );
                }
                if lp.dir > 0. {
                    if li == outer_idx {
                        if !d_poly.iter().all(|&p| point_in_poly(p, other_poly)) {
                            return Fallback::Rejected(
                                format!(
                                    "{name}: elliptic fillet radius {r} extends past supporting face"
                                )
                                .into(),
                            );
                        }
                    } else if d_poly.iter().any(|&p| point_in_poly(p, other_poly))
                        || other_poly.iter().any(|&p| point_in_poly(p, &d_poly))
                    {
                        return Fallback::Rejected(
                            format!(
                                "{name}: elliptic fillet radius {r} intersects adjacent feature"
                            )
                            .into(),
                        );
                    }
                } else if !other_poly.iter().all(|&p| point_in_poly(p, &d_poly)) {
                    return Fallback::Rejected(
                        format!(
                            "{name}: elliptic fillet radius {r} intersects inner feature on face"
                        )
                        .into(),
                    );
                }
            }
            d_polys.push((lp.plane_loop_idx, lp.dir, d_poly));
        }

        // Check pairwise clearance between multiple filleted loops on the same plane face.
        for a in 0..d_polys.len() {
            for b in (a + 1)..d_polys.len() {
                let (li_a, dir_a, ref poly_a) = d_polys[a];
                let (li_b, dir_b, ref poly_b) = d_polys[b];
                if poly_min_distance(poly_a, poly_b) <= LINEAR * 10. {
                    return Fallback::Rejected(
                        format!("{name}: elliptic fillets collide on supporting face").into(),
                    );
                }
                if dir_a > 0. && dir_b > 0. {
                    if poly_a.iter().any(|&p| point_in_poly(p, poly_b))
                        || poly_b.iter().any(|&p| point_in_poly(p, poly_a))
                    {
                        return Fallback::Rejected(
                            format!("{name}: elliptic fillets overlap on supporting face").into(),
                        );
                    }
                } else if li_a == outer_idx && dir_a < 0. {
                    if !poly_b.iter().all(|&p| point_in_poly(p, poly_a)) {
                        return Fallback::Rejected(
                            format!("{name}: elliptic fillets collide on supporting face").into(),
                        );
                    }
                } else if li_b == outer_idx
                    && dir_b < 0.
                    && !poly_a.iter().all(|&p| point_in_poly(p, poly_b))
                {
                    return Fallback::Rejected(
                        format!("{name}: elliptic fillets collide on supporting face").into(),
                    );
                }
            }
        }
    }

    // Build all fillet NURBS patches, replace trimmed loops, copy untouched faces, and sew.
    let build = || -> StepResult<Brep> {
        let mut pieces: Vec<SewPiece> = Vec::new();
        let mut labels: BTreeMap<String, BTreeSet<FaceName>> = BTreeMap::new();
        let mut next_label = |names: &BTreeSet<FaceName>| -> String {
            let key = format!("f{}", labels.len());
            labels.insert(key.clone(), names.clone());
            key
        };
        let round_names = BTreeSet::from([FaceName::new(name, "round")]);

        struct SplitWallEdit<'a> {
            lp: &'a EllipticLoop,
            patch_wall_spans: Vec<Span>,
        }
        let mut loop_replacements: BTreeMap<(FaceId, usize), Vec<Span>> = BTreeMap::new();
        let mut split_wall_edits: BTreeMap<FaceId, Vec<SplitWallEdit<'_>>> = BTreeMap::new();

        for lp in &loops_to_fillet {
            let split_angles = match &lp.wall_kind {
                WallKind::PurePeriodic { .. } => split_angles_for_loop(&[]),
                WallKind::SplitFaces { seam_angles, .. } => split_angles_for_loop(seam_angles),
            };
            let m = split_angles.len();
            let swap_v = lp.swap_v();

            let mut patch_wall_spans: Vec<Span> = Vec::with_capacity(m);
            let mut patch_plane_spans: Vec<Span> = Vec::with_capacity(m);

            for k in 0..m {
                let t0 = split_angles[k];
                let t1 = if k + 1 < m {
                    split_angles[k + 1]
                } else {
                    split_angles[0] + TAU
                };
                let lbl = next_label(&round_names);
                let patch = build_fillet_patch(lp, t0, t1, r, &lbl)?;
                let [s0, _, s2, _] = patch.loops()[0].as_slice() else {
                    return Err("degenerate elliptic fillet patch boundary".into());
                };
                if swap_v {
                    // v=0 is plane (u: 0->1), v=1 is wall (u: 1->0)
                    patch_plane_spans.push(reverse_span(s0));
                    patch_wall_spans.push(reverse_span(s2));
                } else {
                    // v=0 is wall (u: 0->1), v=1 is plane (u: 1->0)
                    patch_wall_spans.push(reverse_span(s0));
                    patch_plane_spans.push(reverse_span(s2));
                }
                pieces.push(patch);
            }

            if swap_v {
                patch_plane_spans.reverse();
            } else {
                patch_wall_spans.reverse();
            }

            loop_replacements.insert((lp.plane_id, lp.plane_loop_idx), patch_plane_spans);

            match &lp.wall_kind {
                WallKind::PurePeriodic {
                    wall_id,
                    wall_loop_idx,
                } => {
                    loop_replacements.insert((*wall_id, *wall_loop_idx), patch_wall_spans);
                }
                WallKind::SplitFaces { wall_faces, .. } => {
                    for &wid in wall_faces {
                        split_wall_edits
                            .entry(wid)
                            .or_default()
                            .push(SplitWallEdit {
                                lp,
                                patch_wall_spans: patch_wall_spans.clone(),
                            });
                    }
                }
            }
        }

        // Rebuild split wall faces once, applying all edits targeting each face (supports 1 or 2 opposing ends).
        let mut split_wall_replacements: BTreeMap<FaceId, Vec<Vec<Span>>> = BTreeMap::new();
        for (wid, edits) in split_wall_edits {
            let wf = body.face(wid);
            let seam_specs: Vec<(Vec3, Vec3)> =
                edits.iter().map(|e| (e.lp.origin, e.lp.w_axis)).collect();
            let mut new_loops = Vec::with_capacity(wf.loops.len());
            for &lp_id in &wf.loops {
                let mut spans = Vec::new();
                for &cid in &body.lp(lp_id).coedges {
                    let co = body.coedge(cid);
                    if let Some(edit) = edits.iter().find(|e| e.lp.loop_edges.contains(&co.edge)) {
                        let edge = body.edge(co.edge);
                        let curve = edge
                            .curve
                            .as_ref()
                            .ok_or("missing elliptic wall edge curve")?;
                        let (p_start, p_end) = if co.reversed {
                            (curve.eval(edge.range.1), curve.eval(edge.range.0))
                        } else {
                            (curve.eval(edge.range.0), curve.eval(edge.range.1))
                        };
                        let start_r = p_start + edit.lp.w_axis * r;
                        let end_r = p_end + edit.lp.w_axis * r;
                        let a_start = edit.lp.angle_of(p_start);
                        let a_end = edit.lp.angle_of(p_end);
                        let wall_spans = &edit.patch_wall_spans;
                        let Some(first_idx) = wall_spans
                            .iter()
                            .position(|s| s.curve.eval(s.t0).dist(start_r) <= LINEAR * 10.)
                        else {
                            return Err(format!(
                                "cannot match split elliptic wall seam ({a_start:.4}..{a_end:.4})"
                            )
                            .into());
                        };
                        let mut idx = first_idx;
                        let mut matched_end = false;
                        for _ in 0..wall_spans.len() {
                            let s = &wall_spans[idx];
                            spans.push(s.clone());
                            if s.curve.eval(s.t1).dist(end_r) <= LINEAR * 10. {
                                matched_end = true;
                                break;
                            }
                            idx = (idx + 1) % wall_spans.len();
                        }
                        if !matched_end {
                            return Err(format!(
                                "unclosed split elliptic wall seam ({a_start:.4}..{a_end:.4})"
                            )
                            .into());
                        }
                    } else if let Some(trimmed) =
                        trim_vertical_seam_span_multi(body, cid, &seam_specs, r)
                    {
                        spans.push(trimmed);
                    } else {
                        spans.push(edge_span(body, cid).ok_or("missing split elliptic wall edge")?);
                    }
                }
                new_loops.push(spans);
            }
            split_wall_replacements.insert(wid, new_loops);
        }

        // Emit all original faces with replaced loops where modified, untouched otherwise.
        for fid in body.face_ids() {
            let f = body.face(fid);
            let loops = if let Some(rebuilt) = split_wall_replacements.remove(&fid) {
                rebuilt
            } else {
                let mut face_loops = Vec::with_capacity(f.loops.len());
                for (li, &lp_id) in f.loops.iter().enumerate() {
                    if let Some(rep) = loop_replacements.remove(&(fid, li)) {
                        face_loops.push(rep);
                    } else {
                        let spans: Vec<Span> = body
                            .lp(lp_id)
                            .coedges
                            .iter()
                            .map(|&cid| {
                                edge_span(body, cid).ok_or_else(|| "missing face edge".into())
                            })
                            .collect::<StepResult<_>>()?;
                        face_loops.push(spans);
                    }
                }
                face_loops
            };
            let lbl = next_label(&f.names);
            pieces.push(SewPiece::bounded(f.surface.clone(), loops, &lbl));
        }

        let mut out = sew_valid_solid(&pieces, name, "invalid elliptic fillet")?;
        restore_face_names(&mut out, &labels);
        Ok(out)
    };
    Fallback::from_result(build())
}
