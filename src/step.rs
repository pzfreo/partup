mod bevel;
mod cap_finish;
mod cavity;
pub(crate) use cavity::check_bounds;
mod circular_loft;
mod closed_tube;
#[cfg(feature = "experimental")]
mod edit;
mod ellipse;
mod finish;
mod helix;
mod horn;
mod lens;
mod loft_clean;
mod miter;
mod nonparallel_loft;
mod parabola;
mod partition;
#[cfg(feature = "experimental")]
mod precision;
mod prism;
mod prisms;
mod rectangle_cell;
mod revolve;
pub(crate) mod rib;
mod ridge;
mod rolling;
mod scallop;
pub(crate) mod select;
mod separated;
mod sew_grid;
mod sheet_import;
mod shell_inset;
mod skin;
pub(crate) mod smooth;
mod support;
mod thread;
mod transition;
mod util;
mod wrap;
use crate::{Model, Section};
use finish::{
    Fallback, bevel_base, blend_options_fallback, circle_section, reseamed_cylinder_union,
    reseamed_drill, reseamed_fillet, retry_meridians, sequential_component_finish,
};
use springrep::{
    boolean::difference,
    math::{Frame, Vec2, Vec3},
    profile::{NamedSegment, Profile, ProfileLoop},
    step,
    sweep::extrude,
};
pub(crate) use support::{
    DrillPoints, SupportCache, has_surviving_cylinder, inspect_with,
    resolve_extrusion_thickness_caps, resolve_pmi_cylinder, surviving_cylinder_faces,
    witnessed_face_plane,
};
use support::{coplanar_support_plane, direction, topology, verify_drill_cap};

/// Fast conservative bounding box that is a guaranteed superset of `measure::bbox(b)`.
/// Uses vertex points, analytic circle/ellipse extremes, in-domain NURBS curve/surface
/// control-point convex hulls, and memoized `measure::face_bbox` for curved analytic/ruled
/// surfaces—avoiding nonlinear NURBS surface extrema searches (`tight_or_loose_bbox`) at
/// sites that only need conservative tool sizing or broadphase culling.
pub(crate) fn hull_bbox(b: &Brep) -> springrep::math::Aabb {
    use springrep::geom::Curve;
    use springrep::math::Aabb;
    let mut bb = Aabb::EMPTY;
    for v in b.vertex_ids() {
        bb.add(b.vertex(v).point);
    }
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let in_domain = |(r0, r1): (f64, f64), (d0, d1): (f64, f64)| -> bool {
        let lo = r0.min(r1);
        let hi = r0.max(r1);
        let eps = 1e-9 * (1.0 + (d1 - d0).abs());
        lo >= d0 - eps && hi <= d1 + eps
    };
    let mut has_intersection_curve = false;
    for e in b.edge_ids() {
        let edge = b.edge(e);
        match &edge.curve {
            None | Some(Curve::Line(_)) => {}
            Some(Curve::BSpline(s)) if in_domain(edge.range, s.domain()) => {
                for &p in s.control_points() {
                    bb.add(p);
                }
            }
            Some(Curve::Nurbs(n)) if in_domain(edge.range, n.domain()) => {
                for &p in n.control_points() {
                    bb.add(p);
                }
            }
            Some(Curve::Intersection(c)) if in_domain(edge.range, c.approx.domain()) => {
                has_intersection_curve = true;
                for &p in c.approx.control_points() {
                    bb.add(p);
                }
            }
            Some(c) => {
                for ax in axes {
                    for t in c.extremes(ax, edge.range.0, edge.range.1) {
                        bb.add(c.eval(t));
                    }
                }
            }
        }
    }
    for f in b.face_ids() {
        match &b.face(f).surface {
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Extrusion(_) => {
            }
            Surface::Nurbs(n) => {
                for &p in n.control_points() {
                    bb.add(p);
                }
            }
            Surface::Sphere(_) | Surface::Torus(_) | Surface::Revolution(_) | Surface::Ruled(_) => {
                bb.union(&measure::face_bbox(b, f));
            }
        }
    }
    if !bb.is_empty() {
        let base_pad = 1e-9 * (1.0 + bb.diagonal());
        let pad = if has_intersection_curve {
            base_pad.max(1e-5)
        } else {
            base_pad
        };
        let v = Vec3::new(pad, pad, pad);
        bb.min -= v;
        bb.max += v;
    }
    bb
}

fn segment(edge: &crate::ir::Edge, name: &str) -> NamedSegment {
    use crate::ir::Edge;
    let uv = |[x, y]: [f64; 2]| Vec2::new(x, y);
    match *edge {
        Edge::Line(a, b) => NamedSegment::line(uv(a), uv(b), name),
        // The sweep kernel requires a closed segment for a one-edge loop.
        Edge::Arc {
            center,
            radius,
            sweep,
            ..
        } if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9 => NamedSegment::new(
            springrep::profile::Segment::Circle {
                center: uv(center),
                radius,
                ccw: sweep > 0.,
            },
            name,
        ),
        Edge::Arc {
            center,
            radius,
            start,
            sweep,
        } => NamedSegment::arc(uv(center), radius, start, sweep, name),
        _ => unreachable!("unsupported edge variant"),
    }
}
pub(crate) fn profile(island: &crate::ir::Island) -> Profile {
    let loops = island
        .iter()
        .enumerate()
        .map(|(i, boundary)| {
            let segments = boundary
                .iter()
                .enumerate()
                .map(|(j, e)| segment(e, &format!("edge_{i}_{j}")))
                .collect();
            ProfileLoop { segments }
        })
        .collect();
    Profile { loops }
}

use crate::ir::{Boolean, Measurements, Motion, Operation, SweepFeature, Topology};
use crate::{Error, ErrorKind};
use springrep::{boolean, geom::Surface, measure, topo::Brep};
use std::collections::{BTreeMap, BTreeSet};

/// Internal error wrapper inside `src/step/` so `?` converts `springrep` and
/// message diagnostics into `crate::Error` without leaking `springrep` into
/// the public `Error` trait surface.
#[derive(Debug)]
struct StepError(Error);

impl StepError {
    fn into_error(self) -> Error {
        self.0
    }

    fn context(self, prefix: impl std::fmt::Display) -> Self {
        Self(self.0.context(prefix))
    }
}

impl std::fmt::Display for StepError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.fmt(f)
    }
}

impl From<Error> for StepError {
    fn from(err: Error) -> Self {
        Self(err)
    }
}

impl From<&str> for StepError {
    fn from(msg: &str) -> Self {
        Self(Error::kernel(msg))
    }
}

impl From<String> for StepError {
    fn from(msg: String) -> Self {
        Self(Error::kernel(msg))
    }
}

impl From<springrep::Error> for StepError {
    fn from(err: springrep::Error) -> Self {
        Self(Error::kernel(err.to_string()))
    }
}

type StepResult<T> = std::result::Result<T, StepError>;

fn vector([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}
fn array(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
// On regular polygonal rails, a rounded station can tilt a whole miter
// plane. Recover the common tangents only if every station (including
// partial end legs) is within the kernel's linear tolerance.
fn regular_rail(points: &[[f64; 3]]) -> Option<Vec<[f64; 3]>> {
    use std::f64::consts::TAU;
    if points.len() < 4 || points.iter().any(|p| p[2] != points[0][2]) {
        return None;
    }
    let a = vector(points[1]) - vector(points[0]);
    let b = vector(points[2]) - vector(points[1]);
    let turn = a.cross(b).z.atan2(a.dot(b));
    let sides = (TAU / turn).round();
    if !(3.0..=4096.).contains(&sides.abs()) {
        return None;
    }
    let step = TAU / sides;
    let normal = (a.x.atan2(-a.y) + std::f64::consts::PI) / step;
    let start = normal.round() * step;
    let at = |t: f64| Vec3::new(t.cos(), t.sin(), 0.);
    let r = vector(points[0]).dot(at(start)).round();
    if r.abs() < 1. {
        return None;
    }
    let mut out = Vec::new();
    for (i, &p) in points.iter().enumerate() {
        let angle = start + i as f64 * step;
        let q = vector(p);
        let v = if i == 0 || i + 1 == points.len() {
            let n = at(if i == 0 { angle } else { angle - step });
            q + n * (r - q.dot(n))
        } else {
            at(angle - step / 2.) * (r / (step / 2.).cos()) + Vec3::new(0., 0., p[2])
        };
        if (v - q).norm() > springrep::tol::LINEAR {
            return None;
        }
        out.push(array(v))
    }
    Some(out)
}
/// Checks whether spline stations are collinear along the first segment.
/// Rejects collinear self-reversals (which would otherwise silently fold onto
/// a shortened straight line) and returns `Some((dir, total_span))` only when
/// every station lies within `tol::LINEAR` of the line and advances strictly.
fn collinear_spline_direction(pts: &[Vec3]) -> StepResult<Option<(Vec3, f64)>> {
    if pts.len() < 2 {
        return Err("spline requires at least two stations".into());
    }
    let dir = (pts[1] - pts[0])
        .unit()
        .ok_or("spline stations must be distinct")?;
    let end_span = (pts[pts.len() - 1] - pts[0]).norm();
    let max_perp = pts[2..]
        .iter()
        .map(|&p| (p - pts[0]).cross(dir).norm())
        .fold(0.0_f64, f64::max);
    let near_line = max_perp <= springrep::tol::LINEAR.max(springrep::tol::ANGULAR * end_span);
    if near_line
        && pts
            .windows(2)
            .any(|pair| (pair[1] - pair[0]).dot(dir) <= springrep::tol::LINEAR)
    {
        return Err("spline reverses direction".into());
    }
    if max_perp <= springrep::tol::LINEAR {
        Ok(Some((dir, (pts[pts.len() - 1] - pts[0]).dot(dir))))
    } else {
        Ok(None)
    }
}

fn sweep_closed_spline_tube(
    profile: &Profile,
    points: &[Vec3],
    radius: f64,
    name: &str,
) -> StepResult<Brep> {
    use springrep::geom::{BSpline, Curve};
    let original = BSpline::interpolate_periodic(points)?;
    let domain = original.domain();
    let path = Curve::BSpline(original.clone());
    closed_tube::validate(&original, radius)?;
    // The following period represents the exact same locus. Using its
    // parameter range avoids a whole-domain zero-displacement straight
    // shortcut and enables the kernel's periodic circular seam correction.
    let range = (domain.1, domain.1 + (domain.1 - domain.0));
    let z = path
        .d1(range.0)
        .1
        .unit()
        .ok_or("degenerate spline tangent")?;
    let start = Frame::new(points[0], z, z.any_perpendicular())?;
    let attempt =
        |path: &Curve| springrep::sweep::along_curve(profile, &start, path, range, 0., name);
    let failure = match attempt(&path) {
        Ok(body) => return Ok(body),
        Err(err) if is_sweep_fit_limit(&err) => err,
        Err(err) => return Err(err.into()),
    };

    // Refining a periodic cubic by inserting a parameter and its exact point
    // preserves the unique interpolant. This concentrates kernel fitting
    // intervals in difficult spans without changing the specified rail.
    let mut params = vec![domain.0];
    params.extend(original.breakpoints(domain.0, domain.1));
    params.push(domain.1);
    let mut stations = points.to_vec();
    let mut scores = Vec::new();
    for w in params.windows(2) {
        let mut tangents = Vec::new();
        for j in 0..=16 {
            let t = w[0] + (w[1] - w[0]) * f64::from(j) / 16.;
            tangents.push(path.d1(t).1.unit().ok_or("degenerate spline tangent")?);
        }
        let score = tangents
            .windows(3)
            .map(|x| (x[0] - x[1] * 2. + x[2]).norm())
            .fold(0., f64::max);
        scores.push((score, (w[0] + w[1]) * 0.5));
    }
    scores.sort_by(|a, b| b.0.total_cmp(&a.0));
    // Try extra exact knots in the most difficult original spans. The
    // kernel's fitting error limit is unchanged, and attempts are bounded.
    for (_, mid) in scores.into_iter().take(4) {
        let i = params.partition_point(|&t| t < mid);
        if i == 0 || i == params.len() || params[i] == mid {
            continue;
        }
        params.insert(i, mid);
        stations.insert(i, original.eval(mid));
        let refined = BSpline::interpolate_periodic_at(&stations, &params)?;
        // Cubic coefficient equivalence follows from comparing four points
        // in each refined span. Reject numerically unstable refinement.
        for w in params.windows(2) {
            for k in 0..4 {
                let t = w[0] + (w[1] - w[0]) * f64::from(k) / 3.;
                if original.eval(t).dist(refined.eval(t)) > springrep::tol::LINEAR / 8. {
                    return Err("unstable periodic spline refinement".into());
                }
            }
        }
        match attempt(&Curve::BSpline(refined)) {
            Ok(body) => return Ok(body),
            Err(err) if is_sweep_fit_limit(&err) => {}
            Err(err) => return Err(err.into()),
        }
    }
    Err(failure.into())
}

fn is_sweep_fit_limit(err: &springrep::Error) -> bool {
    if !matches!(err, springrep::Error::Numerical(_)) {
        return false;
    }
    let msg = err.to_string();
    msg.contains("path sweep misses its profile") || msg.contains("fit limit")
}

fn spline_split_param(path: &springrep::geom::Curve, (t0, t1): (f64, f64)) -> f64 {
    let mid = 0.5 * (t0 + t1);
    let eps = 1e-9 * (t1 - t0);
    if let springrep::geom::Curve::BSpline(bs) = path
        && let Some(&knot) = bs
            .knots()
            .iter()
            .filter(|&&k| k > t0 + eps && k < t1 - eps)
            .min_by(|a, b| (*a - mid).abs().total_cmp(&(*b - mid).abs()))
    {
        return knot;
    }
    mid
}

fn end_frame_of_sweep_chunk(
    chunk: &Brep,
    start_frame: &Frame,
    path: &springrep::geom::Curve,
    range: (f64, f64),
) -> Option<Frame> {
    use springrep::geom::Surface;
    use std::collections::BTreeSet;

    let mut start_cap = None;
    let mut end_cap = None;
    for fid in chunk.face_ids() {
        let f = chunk.face(fid);
        if f.names.iter().any(|n| n.face == "start") {
            if start_cap.replace(fid).is_some() {
                return None;
            }
        } else if f.names.iter().any(|n| n.face == "end") && end_cap.replace(fid).is_some() {
            return None;
        }
    }
    let (start_fid, end_fid) = (start_cap?, end_cap?);
    let start_face = chunk.face(start_fid);
    let end_face = chunk.face(end_fid);
    let Surface::Plane(end_plane) = &end_face.surface else {
        return None;
    };
    let n_end = util::plane_normal(end_face, end_plane);
    let start_tan = path.d1(range.0).1;
    let z_end = if start_frame.z.dot(start_tan) < 0.0 {
        -n_end
    } else {
        n_end
    };

    let cap_verts = |fid| -> BTreeSet<_> {
        let mut verts = BTreeSet::new();
        for &lp in &chunk.face(fid).loops {
            for &cid in &chunk.lp(lp).coedges {
                let edge = chunk.edge(chunk.coedge(cid).edge);
                verts.insert(edge.start);
                verts.insert(edge.end);
            }
        }
        verts
    };
    let start_verts = cap_verts(start_fid);
    let end_verts = cap_verts(end_fid);

    let mut seen_start = BTreeSet::new();
    let mut pairs = Vec::new();
    for eid in chunk.edge_ids() {
        let e = chunk.edge(eid);
        let (vs, ve) = if start_verts.contains(&e.start) && end_verts.contains(&e.end) {
            (e.start, e.end)
        } else if start_verts.contains(&e.end) && end_verts.contains(&e.start) {
            (e.end, e.start)
        } else {
            continue;
        };
        if seen_start.insert(vs) {
            pairs.push((chunk.vertex(vs).point, chunk.vertex(ve).point));
        }
    }
    if pairs.len() == 1 {
        let (p0, p1) = (path.d1(range.0).0, path.d1(range.1).0);
        if (p0 - pairs[0].0).norm() > 1e-6 {
            pairs.push((p0, p1));
        } else {
            let outer_circle = |f: &springrep::topo::Face| -> Option<Vec3> {
                let lp = *f.loops.first()?;
                let [cid] = chunk.lp(lp).coedges.as_slice() else {
                    return None;
                };
                match &chunk.edge(chunk.coedge(*cid).edge).curve {
                    Some(springrep::geom::Curve::Circle(c)) => Some(c.frame.origin),
                    _ => None,
                }
            };
            if let (Some(cs), Some(ce)) = (outer_circle(start_face), outer_circle(end_face)) {
                pairs.push((cs, ce));
            }
        }
    }
    if pairs.len() < 2 {
        return None;
    }
    let (v1_s, v1_e) = pairs[0];
    let (v2_s, v2_e) = pairs[1..]
        .iter()
        .copied()
        .max_by(|(a, _), (b, _)| (*a - v1_s).norm().total_cmp(&(*b - v1_s).norm()))?;

    let d1 = v1_s - start_frame.origin;
    let u1 = d1.dot(start_frame.x);
    let v1 = d1.dot(start_frame.y);
    let ds = v2_s - v1_s;
    let du = ds.dot(start_frame.x);
    let dv = ds.dot(start_frame.y);
    let len = du.hypot(dv);
    if len <= 1e-6 {
        return None;
    }
    let de = v2_e - v1_e;
    let e_hat = (de - z_end * de.dot(z_end)).unit()?;
    let x_b = (e_hat * (du / len) - z_end.cross(e_hat) * (dv / len)).unit()?;
    let y_b = z_end.cross(x_b);
    let origin_b = v1_e - x_b * u1 - y_b * v1;
    let frame_b = Frame::new(origin_b, z_end, x_b).ok()?;
    for &(ps, pe) in &pairs {
        let ds = ps - start_frame.origin;
        let mapped =
            frame_b.origin + frame_b.x * ds.dot(start_frame.x) + frame_b.y * ds.dot(start_frame.y);
        if (mapped - pe).norm() > 1e-5 {
            return None;
        }
    }
    Some(frame_b)
}

// Half of the larger neighbouring representable spacing bounds an
// input coordinate's rounding cell, including at binary binades.
fn coordinate_cell(value: f64) -> f64 {
    (value.next_up() - value).max(value - value.next_down()) * 0.5
}

// A centred, straight-sided rectangular section that starts on a skew
// chord constrains the initial rail tangent to its directed normal.
fn clamped_section_tangent(profile: &Profile, sketch: &Frame, pts: &[Vec3]) -> Option<Vec3> {
    let [outline] = profile.loops.as_slice() else {
        return None;
    };
    if outline.segments.len() != 4 || pts.len() < 2 {
        return None;
    }
    let mut corners = [Vec2::ZERO; 4];
    for (corner, segment) in corners.iter_mut().zip(&outline.segments) {
        let springrep::profile::Segment::Line { a, .. } = segment.segment else {
            return None;
        };
        *corner = a;
    }
    // Canonicalize the cyclic order for classification only. This
    // makes even boundary cases invariant under starting index or
    // winding; the actual profile and its source labels are unchanged.
    let order = |a: Vec2, b: Vec2| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y));
    let start = (0..4).min_by(|&i, &j| order(corners[i], corners[j]))?;
    let forward = order(corners[(start + 1) % 4], corners[(start + 3) % 4]).is_lt();
    let corners: [Vec2; 4] =
        std::array::from_fn(|i| corners[(start + i * if forward { 1 } else { 3 }) % 4]);
    let linear = springrep::tol::LINEAR;
    // Retain finite, resolvable input coordinates and represented
    // nondegenerate sides. Orthogonality and opposite-side equality
    // are resolved solely by the exact joint-cell feasibility test.
    // A normalized dot estimate can amplify a rounded short side's
    // input error onto a long side and reject a valid thin rectangle.
    if corners
        .iter()
        .flat_map(|p| [coordinate_cell(p.x), coordinate_cell(p.y)])
        .any(|error| !error.is_finite() || error > linear)
        || (0..4).any(|i| {
            let length = (corners[(i + 1) % 4] - corners[i]).norm();
            !length.is_finite() || length <= linear
        })
    {
        return None;
    }
    if !rectangle_cell::centered(corners, sketch, pts[0]) {
        return None;
    }
    let chord = (pts[1] - pts[0]).unit()?;
    let advance = chord.dot(sketch.z);
    if advance.abs() <= springrep::tol::ANGULAR
        || chord.cross(sketch.z).norm() <= springrep::tol::ANGULAR
    {
        return None;
    }
    Some(sketch.z * advance.signum())
}

/// A two-station clamped cubic is planar; its rotation-minimizing
/// frame preserves the section's support along the inward curvature
/// normal throughout the bend. Check that continuous support against
/// the smallest radius, not just the sampled stations of the sweep.
fn check_two_station_curvature(
    profile: &Profile,
    sketch: &Frame,
    pts: &[Vec3],
    tangent: Vec3,
) -> StepResult<()> {
    let chord = pts[1] - pts[0];
    let length = chord.norm();
    let d = chord / length;
    let inward = (d - tangent * d.dot(tangent))
        .unit()
        .ok_or("cannot determine two-station bend direction")?;
    let base = (sketch.origin - pts[0]).dot(inward);
    let ux = sketch.x.dot(inward);
    let uy = sketch.y.dot(inward);
    let mut support = f64::NEG_INFINITY;
    for segment in &profile.loops[0].segments {
        let springrep::profile::Segment::Line { a, .. } = segment.segment else {
            return Err("expected rectangular two-station section".into());
        };
        support = support.max((base + a.x * ux + a.y * uy).abs());
    }

    // Normalize lengths by the chord. For q=1-t, the velocity is
    // k+b*q² and acceleration is -2*b*q. Set s=q². Curvature squared
    // is proportional to s/(aa+bb*s+cc*s²)^3. Its derivative has
    // numerator aa-2*bb*s-5*cc*s², with exactly one positive root.
    let k = d * 1.5 - tangent * 0.5;
    let b = (tangent - d) * 1.5;
    let aa = k.dot(k);
    let bb = 2. * k.dot(b);
    let cc = b.dot(b);
    let discriminant = (bb * bb + 5. * cc * aa).sqrt();
    let root = if bb >= 0. {
        aa / (bb + discriminant)
    } else {
        (discriminant - bb) / (5. * cc)
    };
    let s = root.clamp(0., 1.);
    let speed = (k + b * s).norm();
    let inverse_radius = 2. * k.cross(b).norm() * s.sqrt() / (speed * speed * speed);
    let ratio = (support / length) * inverse_radius;
    // A small arithmetic guard rejects numerically unresolved equality;
    // the actual represented profile and all other tolerances are unchanged.
    if !ratio.is_finite() || ratio >= 1. - 64. * f64::EPSILON {
        return Err("two-station spline section reaches or exceeds the minimum bend radius".into());
    }
    Ok(())
}

#[cfg(test)]
#[test]
fn translated_rectangle_rejects_resolvable_skew_and_center_displacement() {
    let frame = Frame::new(Vec3::ZERO, Vec3::new(0., 0., 1.), Vec3::new(1., 0., 0.)).unwrap();
    let center = 1234.5;
    let corners = [
        Vec2::new(center - 0.00034, -0.00026),
        Vec2::new(center + 0.00034, -0.00026),
        Vec2::new(center + 0.00034, 0.00026),
        Vec2::new(center - 0.00034, 0.00026),
    ];
    let profile = |points: [Vec2; 4]| {
        Profile::outline(
            (0..4)
                .map(|i| {
                    NamedSegment::new(
                        springrep::profile::Segment::Line {
                            a: points[i],
                            b: points[(i + 1) % 4],
                        },
                        format!("edge_{i}"),
                    )
                })
                .collect(),
        )
    };
    let pts = [
        Vec3::new(center, 0., 0.),
        Vec3::new(center + 3., 0., 4.),
        Vec3::new(center, 0., 8.),
    ];
    assert!(clamped_section_tangent(&profile(corners), &frame, &pts).is_some());
    let mut skew = corners;
    for (i, point) in skew.iter_mut().enumerate() {
        point.x += if i < 2 { -1e-9 } else { 1e-9 };
    }
    assert!(clamped_section_tangent(&profile(skew), &frame, &pts).is_none());
    let mut displaced_vertex = corners;
    displaced_vertex[3].x += 1e-9;
    assert!(clamped_section_tangent(&profile(displaced_vertex), &frame, &pts).is_none());
    let mut displaced_center = pts;
    displaced_center[0].x += 1e-9;
    assert!(clamped_section_tangent(&profile(corners), &frame, &displaced_center).is_none());

    // A small but representable Y displacement cannot be excused by
    // unrelated large X-coordinate rounding. The result must also be
    // identical under a cyclic permutation of the same outline.
    let x = 10000.;
    let mut skew_y = [
        Vec2::new(x - 0.012, -0.008),
        Vec2::new(x + 0.012, -0.008),
        Vec2::new(x + 0.012, 0.008),
        Vec2::new(x - 0.012, 0.008 + 8e-12),
    ];
    let rail = [
        Vec3::new(x, 2e-12, 0.),
        Vec3::new(x + 3., 2e-12, 4.),
        Vec3::new(x, 2e-12, 8.),
    ];
    for _ in 0..4 {
        assert!(clamped_section_tangent(&profile(skew_y), &frame, &rail).is_none());
        skew_y.rotate_left(1);
    }
    let x = 1e6;
    let p = Profile::rect(Vec2::new(x, 0.), 0.6, 0.3);
    let rail = [
        Vec3::new(x, 6e-10, 0.),
        Vec3::new(x + 3., 6e-10, 4.),
        Vec3::new(x, 6e-10, 8.),
    ];
    assert!(clamped_section_tangent(&p, &frame, &rail).is_none());

    // Exact decimal half-edges (0.84,1.12), (-.000096,.000072).
    // The previous normalized dot prefilter loses the valid thin
    // rectangle at these independently translated coordinates.
    let thin = profile([
        Vec2::new(747693.929096, 1226884.496928),
        Vec2::new(747695.609096, 1226886.736928),
        Vec2::new(747695.608904, 1226886.737072),
        Vec2::new(747693.928904, 1226884.497072),
    ]);
    let rail = [
        Vec3::new(747694.769, 1226885.617, 0.),
        Vec3::new(747697.769, 1226885.617, 4.),
        Vec3::new(747694.769, 1226885.617, 8.),
    ];
    assert_eq!(
        clamped_section_tangent(&thin, &frame, &rail),
        Some(Vec3::new(0., 0., 1.))
    );
}

struct SplineSweepSpec<'a> {
    profile: &'a Profile,
    path: &'a springrep::geom::Curve,
    name: &'a str,
    with_options: bool,
}

fn sweep_spline_chunks(
    spec: &SplineSweepSpec<'_>,
    start: &Frame,
    range: (f64, f64),
    depth: usize,
    chunks: &mut Vec<Brep>,
) -> StepResult<Option<Frame>> {
    let attempt = if spec.with_options {
        springrep::sweep::along_curve_with(
            spec.profile,
            start,
            spec.path,
            range,
            &springrep::sweep::SweepOptions::default(),
            spec.name,
        )
    } else {
        springrep::sweep::along_curve(spec.profile, start, spec.path, range, 0., spec.name)
    };
    match attempt {
        Ok(chunk) => {
            let next_frame = end_frame_of_sweep_chunk(&chunk, start, spec.path, range);
            chunks.push(chunk);
            Ok(next_frame)
        }
        Err(err) if is_sweep_fit_limit(&err) && depth < 8 => {
            let mid = spline_split_param(spec.path, range);
            if mid <= range.0 + 1e-12 || mid >= range.1 - 1e-12 {
                return Err(err.into());
            }
            let mid_frame = sweep_spline_chunks(spec, start, (range.0, mid), depth + 1, chunks)?
                .ok_or_else(|| err.to_string())?;
            sweep_spline_chunks(spec, &mid_frame, (mid, range.1), depth + 1, chunks)
        }
        Err(err) => Err(err.into()),
    }
}

fn sweep_along_spline(
    profile: &Profile,
    start: &Frame,
    path: &springrep::geom::Curve,
    range: (f64, f64),
    name: &str,
    with_options: bool,
) -> StepResult<Brep> {
    use springrep::sew::{Piece, Span};
    let spec = SplineSweepSpec {
        profile,
        path,
        name,
        with_options,
    };
    let mut chunks = Vec::new();
    sweep_spline_chunks(&spec, start, range, 0, &mut chunks)?;
    if chunks.len() == 1 {
        return Ok(chunks.pop().unwrap());
    }
    let (p_start, t_start) = path.d1(range.0);
    let (p_end, t_end) = path.d1(range.1);
    let closed_loop = (p_end - p_start).norm() <= springrep::tol::LINEAR
        && t_start
            .unit()
            .zip(t_end.unit())
            .is_some_and(|(a, b)| a.dot(b) > 1.0 - springrep::tol::ANGULAR);
    let last_idx = chunks.len() - 1;
    let mut pieces = Vec::new();
    let mut labels = BTreeMap::new();
    for (idx, chunk) in chunks.iter().enumerate() {
        for fid in chunk.face_ids() {
            let f = chunk.face(fid);
            if (closed_loop || idx > 0) && f.names.iter().any(|n| n.face == "start") {
                continue;
            }
            if (closed_loop || idx < last_idx) && f.names.iter().any(|n| n.face == "end") {
                continue;
            }
            let loops: Vec<Vec<Span>> = f
                .loops
                .iter()
                .map(|&lp| {
                    chunk
                        .lp(lp)
                        .coedges
                        .iter()
                        .filter_map(|&cid| {
                            let c = chunk.coedge(cid);
                            let edge = chunk.edge(c.edge);
                            let curve = edge.curve.clone()?;
                            let (a, b) = edge.range;
                            Some(if c.reversed {
                                Span::new(curve, b, a)
                            } else {
                                Span::new(curve, a, b)
                            })
                        })
                        .collect()
                })
                .collect();
            let lbl = format!("c{}", labels.len());
            labels.insert(lbl.clone(), f.names.clone());
            pieces.push(Piece::bounded(f.surface.clone(), loops, &lbl));
        }
    }
    let mut out = util::sew_valid_solid(
        &pieces,
        name,
        "chunked spline sweep produced an invalid solid",
    )?;
    util::restore_face_names(&mut out, &labels);
    Ok(out)
}

fn along_path(
    points: &[[f64; 3]],
    bend: Option<f64>,
    profile: &Profile,
    name: &str,
    section: Option<&crate::ir::Frame>,
) -> StepResult<Brep> {
    use springrep::sweep::{Leg, along};
    let rail = if bend.is_none() && section.is_some() {
        regular_rail(points)
    } else {
        None
    };
    let points = rail.as_deref().unwrap_or(points);
    let segments: Vec<_> = points
        .windows(2)
        .map(|p| vector(p[1]) - vector(p[0]))
        .collect();
    let mut dir = segments[0].unit().ok_or("zero length tube segment")?;
    let mut profile = profile.clone();
    let first = vector(points[0]);
    let x = if let Some(s) = section {
        use springrep::profile::Segment;
        let (z, x) = (vector(s.z), vector(s.x));
        let delta = first - vector(s.origin);
        if delta.dot(z).abs() > 1e-5 || z.cross(dir).norm() > 1e-7 {
            return Err("path must start on and normal to its sketch plane".into());
        }
        // Express the sketch in the moving frame, including paths opposing the sketch normal.
        let sign = z.dot(dir).signum();
        let offset = Vec2::new(delta.dot(x), delta.dot(z.cross(x)));
        let map = |p: Vec2| Vec2::new(p.x - offset.x, sign * (p.y - offset.y));
        for edge in profile.loops.iter_mut().flat_map(|l| l.segments.iter_mut()) {
            match &mut edge.segment {
                Segment::Line { a, b } => {
                    *a = map(*a);
                    *b = map(*b);
                }
                Segment::Circle { center, ccw, .. } => {
                    *center = map(*center);
                    if sign < 0. {
                        *ccw = !*ccw;
                    }
                }
                Segment::Arc {
                    center,
                    start,
                    sweep,
                    ..
                } => {
                    *center = map(*center);
                    *start *= sign;
                    *sweep *= sign;
                }
                Segment::Ellipse {
                    center,
                    rotation,
                    start,
                    sweep,
                    ..
                } => {
                    *center = map(*center);
                    if sign < 0. {
                        *rotation = -*rotation;
                        *start = -*start;
                        *sweep = -*sweep;
                    }
                }
                _ => return Err("path sweep needs lines, arcs and ellipses".into()),
            }
        }
        profile = profile.normalized()?;
        x
    } else {
        dir.any_perpendicular()
    };
    let base = Frame::new(first, dir, x)?;
    let mut legs = vec![];
    let mut remaining = segments[0].norm();
    for (i, next) in segments[1..].iter().enumerate() {
        let heading = next.unit().ok_or("zero length tube segment")?;
        let cross = dir.cross(heading);
        let angle = cross.norm().atan2(dir.dot(heading));
        if angle < 1e-12 {
            remaining += next.norm();
            continue;
        }
        let axis = cross.unit().ok_or("tube reverses direction")?;
        // tan(theta/2) from the unnormalised outgoing vector. This keeps
        // exact tangent endpoints exact, including right angles and 3:4:5
        // runs. Use the reciprocal identity for obtuse turns.
        let trim = bend.map_or(0., |radius| {
            let cross = dir.cross(*next).norm();
            let dot = dir.dot(*next);
            if dot >= 0. {
                radius * cross / (next.norm() + dot)
            } else {
                radius * (next.norm() - dot) / cross
            }
        });
        // Subtracting decimal stations and computing a half-angle can
        // put exact tangency a few ulps on either side of zero. Bound
        // cancellation locally, never using a modelling tolerance as slack.
        let residual = |run: f64, station: usize| -> StepResult<f64> {
            let gap = run - trim;
            if trim > 0. {
                let scale = points[station]
                    .iter()
                    .zip(&points[station + 1])
                    .filter(|(a, b)| a != b)
                    .fold(0_f64, |s, (a, b)| s.max(a.abs()).max(b.abs()));
                let roundoff = f64::EPSILON * (scale + 4. * run.max(trim));
                if gap.abs() <= roundoff && gap.abs() < springrep::tol::LINEAR {
                    return Ok(0.);
                }
            }
            if gap < 0. {
                return Err("tube bend exceeds straight run".into());
            }
            Ok(gap)
        };
        let straight = residual(remaining, i)?;
        remaining = residual(next.norm(), i + 1)?;
        if straight > 0. {
            legs.push(Leg::Line { length: straight });
        }
        legs.push(if let Some(radius) = bend {
            Leg::Arc {
                radius,
                angle,
                axis,
            }
        } else {
            Leg::Miter { angle, axis }
        });
        dir = heading;
    }
    if remaining > 0. {
        legs.push(Leg::Line { length: remaining });
    }
    Ok(along(&profile, &base, &legs, name)?)
}
fn ellipse_profile(center: [f64; 2], radii: [f64; 2], angle: f64) -> StepResult<Profile> {
    let seg = NamedSegment::new(
        ellipse::segment(center, radii, angle, 0., std::f64::consts::TAU),
        "outer",
    );
    Ok(Profile::outline(vec![seg]).normalized()?)
}
fn profiles_for(section: &Section) -> StepResult<Vec<Profile>> {
    let mut profiles = match section {
        Section::InsetEllipse(e, d) => vec![ellipse::parallel(e, *d)?],
        Section::Ellipse { center, radii } => vec![ellipse_profile(*center, *radii, 0.)?],
        Section::OrientedEllipses(items) => items
            .iter()
            .map(|(o, a)| ellipse_profile(o.center, o.radii, *a))
            .collect::<StepResult<Vec<_>>>()?,
        Section::RectUnion(r, e) => ellipse::union(e, *r)?,
        Section::NotchedRect(r, e) => ellipse::profiles(None, Some(e), Some(*r))?,
        Section::EllipticRegion { outer, inner, clip } => {
            ellipse::profiles(Some(outer), inner.as_ref(), *clip)?
        }
        Section::SplinePath(runs) => vec![smooth::outline(runs, None)?],
        Section::PeriodicSpline(points) => {
            let [first, second] = smooth::periodic_centripetal(points)?;
            let edges = [first, second]
                .into_iter()
                .enumerate()
                .map(|(i, curve)| {
                    NamedSegment::new(
                        springrep::profile::Segment::Spline {
                            curve,
                            reversed: false,
                        },
                        format!("curve_{i}"),
                    )
                })
                .collect();
            vec![Profile::outline(edges).normalized()?]
        }
        Section::Rectangle { width, depth, bore } => {
            let mut p = Profile::rect(Vec2::ZERO, *width, *depth);
            if let Some(d) = bore {
                p = p.with_holes(Profile::named_circle(Vec2::ZERO, *d, "bore").loops);
            }
            vec![p]
        }
        Section::Circle { diameter } => vec![Profile::circle(Vec2::ZERO, *diameter)],
        Section::Contours(islands) => islands.iter().map(profile).collect(),
        _ => return Err("unsupported section variant".into()),
    };
    if let Section::Contours(islands) = section
        && let [island] = islands.as_slice()
        && let [boundary] = island.as_slice()
        && let [
            crate::ir::Edge::Arc {
                center,
                radius,
                sweep,
                ..
            },
        ] = boundary.as_slice()
        && (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9
    {
        profiles = vec![Profile::circle(
            Vec2::new(center[0], center[1]),
            2. * radius,
        )];
    }
    Ok(profiles)
}
// Keep the face roles, but scope them to the importing feature. Internal
// names of the sibling can collide with unrelated features in this part.
fn imported(model: &Model, feature: &str) -> StepResult<Brep> {
    imported_with(model, feature, None)
}

fn imported_with(
    model: &Model,
    feature: &str,
    siblings: Option<&support::SiblingSolids>,
) -> StepResult<Brep> {
    let mut dummy = Vec::new();
    imported_with_warnings(model, feature, siblings, false, &mut dummy)
}

fn imported_with_warnings(
    model: &Model,
    feature: &str,
    siblings: Option<&support::SiblingSolids>,
    local_coords: bool,
    warnings: &mut Vec<String>,
) -> StepResult<Brep> {
    let prefix_imported_warning = |w: &str| {
        if local_coords {
            format!("in imported part '{feature}' (component-local coordinates): {w}")
        } else {
            format!("in imported part '{feature}': {w}")
        }
    };
    let mut solid = if let Some((cached, cached_warnings)) =
        siblings.and_then(|s| s.get_with_warnings(model))
    {
        warnings.extend(cached_warnings.iter().map(|w| prefix_imported_warning(w)));
        cached.clone()
    } else {
        let (built, built_warnings) = build_allowing_empty_with_warnings(model)?;
        warnings.extend(built_warnings.iter().map(|w| prefix_imported_warning(w)));
        built
    };
    if solid.solid_ids().next().is_none() {
        return Ok(solid);
    }
    solid.rename_faces(|n| {
        let mut face = n.clone();
        face.feature = feature.to_owned();
        [face]
    });
    Ok(solid)
}
fn apply_origin_scale(
    mut solid: Brep,
    origin: Option<&crate::ir::Frame>,
    scale: Option<[f64; 3]>,
) -> StepResult<Brep> {
    if (origin.is_none() && scale.is_none()) || solid.solid_ids().next().is_none() {
        return Ok(solid);
    }
    let (x, y, z, p) = match origin {
        Some(f) => {
            let x = vector(f.x);
            let z = vector(f.z);
            let y = z.cross(x);
            (x, y, z, vector(f.origin))
        }
        None => (Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO),
    };
    let Some([sx, sy, sz]) = scale else {
        solid.transform_similar(
            [array(x), array(y), array(z)],
            -Vec3::new(p.dot(x), p.dot(y), p.dot(z)),
        )?;
        return Ok(solid);
    };
    let a = springrep::edit::Affine {
        m: [
            [sx * x.x, sx * x.y, sx * x.z],
            [sy * y.x, sy * y.y, sy * y.z],
            [sz * z.x, sz * z.y, sz * z.z],
        ],
        t: Vec3::new(-sx * p.dot(x), -sy * p.dot(y), -sz * p.dot(z)),
    };
    let out = springrep::edit::affine(&solid, &a)?;
    if out.solid_ids().next().is_none() || !springrep::check::check(&out).is_empty() {
        return Err("invalid scaled import solid".into());
    }
    Ok(out)
}
fn attach(solid: &mut Brep, f: &crate::ir::Frame) -> StepResult<()> {
    if solid.solid_ids().next().is_none() {
        return Ok(());
    }
    // Express imported geometry relative to its source attachment frame.
    let x = vector(f.x);
    let z = vector(f.z);
    let y = z.cross(x);
    let p = vector(f.origin);
    solid.transform_similar(
        [f.x, array(y), f.z],
        -Vec3::new(p.dot(x), p.dot(y), p.dot(z)),
    )?;
    Ok(())
}
fn frames_parallel(a: &Frame, b: &Frame) -> bool {
    a.x.dot(b.x) > 1. - 1e-12 && a.z.dot(b.z) > 1. - 1e-12
}

/// Build a ruled loft. When all sections are identical and translated monotonically
/// along their shared normal, lower directly to an exact analytic extrusion so curved
/// corners stay exact cylinders rather than rational ruled NURBS patches that Boolean
/// sewing can merge onto a shorter patch (#149). For other multi-section ruled lofts,
/// drop strictly redundant collinear identical interior sections.
fn build_loft(
    items: &[(Frame, &Section)],
    smooth_circular: bool,
    feature: &str,
) -> StepResult<Brep> {
    if let Some(res) = circular_loft::try_build(items, smooth_circular, feature) {
        return res;
    }
    if items.len() >= 2 {
        let (f0, s0) = &items[0];
        let all_equal_parallel = items
            .iter()
            .skip(1)
            .all(|(f, s)| *s == *s0 && frames_parallel(f0, f));
        if all_equal_parallel {
            let mut heights = Vec::with_capacity(items.len());
            let mut coaxial = true;
            for (f, _) in items {
                let delta = f.origin - f0.origin;
                let h = delta.dot(f0.z);
                if (delta - f0.z * h).norm() > springrep::tol::LINEAR {
                    coaxial = false;
                    break;
                }
                heights.push(h);
            }
            if coaxial {
                let inc = heights
                    .windows(2)
                    .all(|w| w[1] > w[0] + springrep::tol::LINEAR);
                let dec = heights
                    .windows(2)
                    .all(|w| w[1] < w[0] - springrep::tol::LINEAR);
                if inc || dec {
                    let mut shapes = profiles_for(s0)?;
                    if shapes.len() != 1 {
                        return Err("loft requires one island per section".into());
                    }
                    let profile = shapes.remove(0);
                    let total = heights[heights.len() - 1];
                    let mut solid = extrude(&profile, f0, total, feature)?;
                    // Match `springrep::loft::loft` face naming: `start`/`end` on the
                    // first/last sections and `side` (plus any segment name) on walls.
                    solid.rename_faces(|n| {
                        if n.feature != feature {
                            return vec![n.clone()];
                        }
                        if n.face == "start" || n.face == "end" || n.face == "side" {
                            vec![n.clone()]
                        } else {
                            vec![springrep::topo::FaceName::new(feature, "side"), n.clone()]
                        }
                    });
                    return Ok(solid);
                }
            }
        }
    }

    // When all sections are identical, parallel, and collinear (oblique straight prism),
    // collapse redundant interior stations so the two-section loft stays exact without
    // distorting genuinely curved multi-section smooth lofts.
    let mut keep: Vec<usize> = (0..items.len()).collect();
    if items.len() >= 3 {
        let (f0, s0) = &items[0];
        let (fl, sl) = items.last().unwrap();
        let span = fl.origin - f0.origin;
        let len2 = span.norm2();
        let all_equal_collinear = *s0 == *sl
            && frames_parallel(f0, fl)
            && len2 > springrep::tol::LINEAR * springrep::tol::LINEAR
            && items.iter().skip(1).take(items.len() - 2).all(|(fc, sc)| {
                if *sc != *s0 || !frames_parallel(f0, fc) {
                    return false;
                }
                let t = (fc.origin - f0.origin).dot(span) / len2;
                (fc.origin - (f0.origin + span * t)).norm() <= springrep::tol::LINEAR
            })
            && items.windows(2).all(|w| {
                let dz = (w[1].0.origin - w[0].0.origin).dot(f0.z);
                dz.abs() > springrep::tol::LINEAR
                    && dz.signum() == (fl.origin - f0.origin).dot(f0.z).signum()
            });
        if all_equal_collinear {
            keep = vec![0, items.len() - 1];
        }
    }

    let mut levels = Vec::with_capacity(keep.len());
    for idx in keep {
        let (basis, s) = &items[idx];
        let mut shapes = profiles_for(s)?;
        if shapes.len() != 1 {
            return Err("loft requires one island per section".into());
        }
        levels.push(springrep::loft::Section::new(shapes.remove(0), *basis));
    }
    if levels.len() >= 3 {
        loft_clean::build_smooth_loft(&levels, feature)
    } else {
        loft_clean::build_ruled_loft(&levels, feature)
    }
}

fn sweep(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
) -> StepResult<Brep> {
    sweep_with(model, hole, target, None)
}

fn sweep_with(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
    siblings: Option<&support::SiblingSolids>,
) -> StepResult<Brep> {
    let mut dummy = Vec::new();
    sweep_with_body_warnings(model, hole, target, siblings, "", &mut dummy)
}

fn sweep_with_warnings(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
    siblings: Option<&support::SiblingSolids>,
    warnings: &mut Vec<String>,
) -> StepResult<Brep> {
    sweep_with_body_warnings(model, hole, target, siblings, "", warnings)
}

fn sweep_with_body(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
    siblings: Option<&support::SiblingSolids>,
    current_body: &str,
) -> StepResult<Brep> {
    let mut dummy = Vec::new();
    sweep_with_body_warnings(model, hole, target, siblings, current_body, &mut dummy)
}

fn sweep_with_body_warnings(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
    siblings: Option<&support::SiblingSolids>,
    current_body: &str,
    warnings: &mut Vec<String>,
) -> StepResult<Brep> {
    #[cfg(not(feature = "experimental"))]
    if matches!(model.motion, Motion::StepFile(..) | Motion::Precision(..)) {
        return Err(Error::feature_disabled(crate::EXPERIMENTAL_DISABLED).into());
    }
    #[cfg(feature = "experimental")]
    if let Motion::StepFile(data, sew) = &model.motion {
        return match sew {
            Some(d) => Ok(step::sew(data, *d)?),
            None => {
                let (stock, w) = read_step_part_with_warnings(data, &model.feature, None, None)?;
                warnings.extend(w);
                Ok(stock)
            }
        };
    }
    #[cfg(feature = "experimental")]
    if let Motion::Precision(data) = &model.motion {
        return precision::make(data, &model.feature);
    }
    if let Motion::StepStock(data, pose) = &model.motion {
        let (mut stock, w) =
            read_step_part_with_warnings(data, &model.feature, pose.as_deref(), None)?;
        warnings.extend(w);
        if let Some(f) = pose {
            attach(&mut stock, f)?;
        }
        return Ok(stock);
    }
    if let Motion::StepStockScaled {
        data,
        origin,
        scale,
    } = &model.motion
    {
        let (stock, w) =
            read_step_part_with_warnings(data, &model.feature, origin.as_deref(), Some(*scale))?;
        warnings.extend(w);
        return apply_origin_scale(stock, origin.as_deref(), Some(*scale));
    }
    if let Motion::StepSheet {
        data,
        origin,
        scale,
        thick_front,
        thick_back,
    } = &model.motion
    {
        let sheet = sheet_import::read_step_sheet(data, &model.feature)?;
        let (front, back) = match scale {
            Some([sx, sy, sz]) => {
                if (sx - sy).abs() > 1e-12 || (sy - sz).abs() > 1e-12 {
                    return Err("thickened STEP import does not support non-uniform scale".into());
                }
                (*thick_front / *sx, *thick_back / *sx)
            }
            None => (*thick_front, *thick_back),
        };
        let solid = if front > springrep::tol::LINEAR && back > springrep::tol::LINEAR {
            // Offset to `-back` and thicken in one pass by `front + back` to avoid a
            // coincident mid-surface Boolean union (and split NURBS side walls) when
            // thickening symmetrically on both sides.
            springrep::sheet::offset(&sheet, -back, &model.feature)
                .and_then(|shifted| {
                    springrep::sheet::thicken(
                        &shifted,
                        front + back,
                        0.0,
                        springrep::sheet::Corners::Sharp,
                        &model.feature,
                    )
                })
                .or_else(|_| {
                    springrep::sheet::thicken(
                        &sheet,
                        front,
                        back,
                        springrep::sheet::Corners::Sharp,
                        &model.feature,
                    )
                })?
        } else {
            springrep::sheet::thicken(
                &sheet,
                front,
                back,
                springrep::sheet::Corners::Sharp,
                &model.feature,
            )?
        };
        if origin.is_some() || scale.is_some() {
            return apply_origin_scale(solid, origin.as_deref(), *scale);
        }
        return Ok(solid);
    }
    if let Motion::SewGrid {
        rows,
        periodic_plot,
    } = &model.motion
    {
        return sew_grid::build(rows, *periodic_plot, &model.feature);
    }
    if let Motion::CurvedSkin {
        rows,
        thick_front,
        thick_back,
    } = &model.motion
    {
        return skin::build_skin(rows, *thick_front, *thick_back, &model.feature);
    }
    if let Motion::CurvedSurfaceCut { rows, toward } = &model.motion {
        return skin::build_surface_cut(
            rows,
            *toward,
            target.ok_or("surface cut requires stock")?,
            &model.feature,
        );
    }
    if let Motion::Wrap {
        target: wrap_target,
        placement,
    } = &model.motion
    {
        return wrap::build_wrapped(
            model,
            target.ok_or("wrap requires an existing stock solid")?,
            wrap_target,
            placement.as_deref(),
            current_body,
        );
    }
    if let Motion::Mesh(facets) = &model.motion {
        return mesh_solid_direct(facets);
    }
    if let Motion::Imported(m) = &model.motion {
        return imported_with_warnings(m, &model.feature, siblings, false, warnings);
    }
    if let Motion::ImportedScaled {
        model: sub,
        origin,
        scale,
    } = &model.motion
    {
        let local_coords = origin.is_some() || scale.is_some();
        let stock = imported_with_warnings(sub, &model.feature, siblings, local_coords, warnings)?;
        return apply_origin_scale(stock, origin.as_deref(), *scale);
    }
    let frame = |w: f64| {
        if let Some(f) = match &model.motion {
            Motion::Placed(f) | Motion::PlacedBore(f) | Motion::PlacedThrough(f) => Some(f),
            Motion::Revolve { placement, .. }
            | Motion::Draft { placement, .. }
            | Motion::Helix { placement, .. } => placement.as_deref(),
            _ => None,
        } {
            return Frame::new(vector(f.origin) + vector(f.z) * w, vector(f.z), vector(f.x));
        }
        Frame::new(
            vector(model.plane.world([0., 0.], w)),
            vector(model.plane.world([0., 0.], 1.)),
            vector(model.plane.world([1., 0.], 0.)),
        )
    };
    let (start, height) = if let Motion::PlacedBore(p) | Motion::PlacedThrough(p) = &model.motion {
        // Project the whole bounding box. Opposite min/max corners alone
        // fail for axes with mixed signs.
        let bb = hull_bbox(target.ok_or("placed cut requires a target")?);
        let z = vector(p.z);
        let mid = ((bb.min + bb.max) * 0.5 - vector(p.origin)).dot(z);
        let half = (bb.max - bb.min).dot(Vec3::new(z.x.abs(), z.y.abs(), z.z.abs())) * 0.5;
        if matches!(model.motion, Motion::PlacedBore(_)) {
            // Move only the entry past the stock. Depth fixes the blind floor relative to the datum.
            (model.base, model.height + (mid + half).max(0.) + 1.)
        } else {
            (mid - half - 1., 2. * half + 2.)
        }
    } else if model.motion == Motion::Through {
        let bb = hull_bbox(target.ok_or("through cut requires a target")?);
        let a = model.plane.local(array(bb.min))[2];
        let b = model.plane.local(array(bb.max))[2];
        (a.min(b) - 1., (a - b).abs() + 2.)
    } else {
        (model.base, model.height)
    };
    let base = frame(start)?;
    if let Motion::LoftToPoint { frame, apex } = &model.motion {
        let mut shapes = profiles_for(&model.section)?;
        if shapes.len() != 1 {
            return Err("loft requires one island per section".into());
        }
        let basis = Frame::new(vector(frame.origin), vector(frame.z), vector(frame.x))?;
        let level = springrep::loft::Section::new(shapes.remove(0), basis);
        return Ok(springrep::loft::loft_to_point(
            &[level],
            vector(*apex),
            true,
            &model.feature,
        )?);
    }
    if let Motion::PlacedPolygonLoft { sections } = &model.motion {
        let mut levels = Vec::with_capacity(sections.len());
        for (f, s) in sections {
            let basis = Frame::new(vector(f.origin), vector(f.z), vector(f.x))?;
            let mut profiles = profiles_for(s)?;
            if profiles.len() != 1 {
                return Err("placed polygon loft requires one island per section".into());
            }
            levels.push(springrep::loft::Section::new(profiles.remove(0), basis));
        }
        return loft_clean::build_nonparallel_polygon_loft(&levels, &model.feature);
    }
    if let Motion::PlacedLoft { sections } = &model.motion {
        let mut items = Vec::with_capacity(sections.len());
        for (f, s) in sections {
            let basis = Frame::new(vector(f.origin), vector(f.z), vector(f.x))?;
            items.push((basis, s));
        }
        return build_loft(&items, true, &model.feature);
    }
    if let Motion::Loft { sections } = &model.motion {
        let mut items = Vec::with_capacity(sections.len());
        for (w, s) in sections {
            items.push((frame(*w)?, s));
        }
        return build_loft(&items, true, &model.feature);
    }
    if let Motion::Draft { angle, down, .. } = model.motion
        && let Section::Ellipse { center, radii } = model.section
    {
        if hole.is_some() {
            return Err("secondary bore on drafted ellipse".into());
        }
        let e = crate::ir::Oval { center, radii };
        let d = height * angle.tan();
        let (lo, hi) = if down { (d, 0.) } else { (0., d) };
        let sections = [
            springrep::loft::Section::new(ellipse::parallel(&e, lo)?, base),
            springrep::loft::Section::new(ellipse::parallel(&e, hi)?, frame(start + height)?),
        ];
        return Ok(springrep::loft::loft(&sections, true, &model.feature)?);
    }
    let mut aliases = smooth::Aliases::new();
    let profiles = match (&model.section, &model.motion) {
        (
            Section::SplinePath(runs),
            Motion::Linear | Motion::Placed(_) | Motion::Revolve { .. },
        ) => vec![smooth::outline(runs, Some(&mut aliases))?],
        _ => profiles_for(&model.section)?,
    };
    if let Motion::Helix { turns, pitch, .. } = model.motion {
        // Each boundary segment sweeps a surface whose control net grows
        // with angular travel. Keep all previously accepted short sweeps,
        // including complex sections, and budget longer ones by total work.
        let segments = profiles
            .iter()
            .flat_map(|p| &p.loops)
            .try_fold(0usize, |n, lp| n.checked_add(lp.segments.len()))
            .ok_or("helix section size overflow")?;
        if segments == 0 || (turns > 100. && turns > 1024. / segments as f64) {
            return Err(format!(
                "helix sweep exceeds resource budget ({turns} turns, {segments} boundary segments)"
            )
            .into());
        }
        if !(pitch * turns).is_finite() {
            return Err("helix travel overflow".into());
        }
    }
    if let Motion::Tube {
        points,
        bend,
        bore,
        spline,
    } = &model.motion
    {
        let mut profile = profiles.into_iter().next().ok_or("missing tube profile")?;
        if let Some(d) = bore {
            profile = profile.with_holes(Profile::named_circle(Vec2::ZERO, *d, "bore").loops);
        }
        if *spline {
            let pts = points.iter().copied().map(vector).collect::<Vec<_>>();
            let _ = collinear_spline_direction(&pts)?;
            if pts.first() == pts.last() {
                if bore.is_some() {
                    return Err("closed spline tube with bore is not supported".into());
                }
                let Section::Circle { diameter } = model.section else {
                    return Err("closed spline tube requires a circular section".into());
                };
                return sweep_closed_spline_tube(
                    &profile,
                    &pts[..pts.len() - 1],
                    diameter * 0.5,
                    &model.feature,
                );
            }
            let curve = smooth::interpolate_natural_cubic(&pts)?;
            let range = curve.domain();
            let path = springrep::geom::Curve::BSpline(curve);
            let z = path
                .d1(range.0)
                .1
                .unit()
                .ok_or("degenerate spline tangent")?;
            let start = Frame::new(pts[0], z, z.any_perpendicular())?;
            return sweep_along_spline(&profile, &start, &path, range, &model.feature, false);
        }
        return along_path(points, *bend, &profile, &model.feature, None);
    }
    if let Motion::Path {
        frame,
        points,
        bend,
        spline,
    } = &model.motion
    {
        let [profile] = profiles.as_slice() else {
            return Err("path sweep requires one region".into());
        };
        if *spline {
            let pts = points.iter().copied().map(vector).collect::<Vec<_>>();
            let sketch = Frame::new(vector(frame.origin), vector(frame.z), vector(frame.x))?;
            let delta = pts[0] - sketch.origin;
            if delta.dot(sketch.z).abs() > 1e-5 {
                return Err("path must start on its sketch plane".into());
            }
            let collinear = collinear_spline_direction(&pts)?;
            if let Some((dir, _)) = collinear
                && sketch.z.cross(dir).norm() <= springrep::tol::ANGULAR
            {
                let dist = (pts[pts.len() - 1] - pts[0]).dot(sketch.z);
                return Ok(springrep::sweep::extrude(
                    profile,
                    &sketch,
                    dist,
                    &model.feature,
                )?);
            }
            // A two-station spline with a skew first chord is still a
            // cubic when the rectangular section fixes its initial
            // normal. Longer genuinely collinear paths retain their
            // existing treatment; normal-aligned paths returned above.
            let curve = if (collinear.is_none() || pts.len() == 2)
                && let Some(tangent) = clamped_section_tangent(profile, &sketch, &pts)
            {
                if pts.len() == 2 {
                    check_two_station_curvature(profile, &sketch, &pts, tangent)?;
                }
                smooth::interpolate_clamped_start_cubic(&pts, tangent)?
            } else {
                smooth::interpolate_natural_cubic(&pts)?
            };
            let range = curve.domain();
            let path = springrep::geom::Curve::BSpline(curve);
            return sweep_along_spline(profile, &sketch, &path, range, &model.feature, true);
        }
        return along_path(points, *bend, profile, &model.feature, Some(frame));
    }
    // Classify meridian segments before placement. Subtracting world-space
    // endpoints of a short axial line can turn a cylinder into a shallow cone.
    let (base, placement) = if let Motion::Revolve {
        placement: Some(_), ..
    } = model.motion
    {
        let local = Frame::new(Vec3::ZERO, Vec3::new(0., 0., 1.), Vec3::new(1., 0., 0.))?;
        let (x, y, z) = (base.x, base.y, base.z);
        let placement = springrep::math::Transform::rigid(
            [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]],
            base.origin,
        )?;
        (local, Some(placement))
    } else {
        (base, None)
    };
    let mut solids = profiles.iter().map(|p| match model.motion {
        Motion::Helix {
            origin,
            axis,
            pitch,
            left,
            turns,
            ..
        } => {
            let h = springrep::sweep::Helix {
                origin: vector(origin),
                axis: vector(axis),
                rise: pitch / std::f64::consts::TAU,
                sign: if left { -1. } else { 1. },
            };
            if let Some(compact) = helix::try_circle_helix(p, &base, &h, turns, &model.feature) {
                Ok(compact)
            } else {
                springrep::sweep::helix(p, &base, &h, turns * std::f64::consts::TAU, &model.feature)
            }
        }
        Motion::Revolve {
            origin,
            direction,
            radians,
            ..
        } => {
            if let Some(sphere) =
                revolve::diameter_disc(p, &base, origin, direction, radians, &model.feature)
            {
                sphere
            } else {
                springrep::sweep::revolve(
                    p,
                    &base,
                    base.at(origin[0], origin[1]),
                    base.dir_to_world(Vec3::new(direction[0], direction[1], 0.)),
                    radians,
                    &model.feature,
                )
            }
        }
        Motion::Draft { angle, down, .. } => {
            let blank = extrude(p, &base, height, &model.feature)?;
            let walls = blank
                .face_ids()
                .filter(|&id| {
                    blank
                        .face(id)
                        .names
                        .iter()
                        .any(|n| !matches!(n.face.as_str(), "start" | "end"))
                })
                .collect::<Vec<_>>();
            let neutral = if down {
                Frame::new(base.origin + base.z * height, -base.z, base.x)?
            } else {
                base
            };
            springrep::edit::draft(&blank, &walls, &neutral, angle)
        }
        _ => extrude(p, &base, height, &model.feature),
    });
    let mut solid = solids.next().ok_or("empty profile")??;
    for s in solids {
        solid.append(&s?);
    }
    if !aliases.is_empty() {
        for id in solid.face_ids().collect::<Vec<_>>() {
            let mut names = solid.face(id).names.clone();
            for name in &solid.face(id).names {
                if let Some(extras) = aliases.get(&name.face) {
                    for second in extras {
                        let mut alias = name.clone();
                        alias.face = second.clone();
                        names.insert(alias);
                    }
                }
            }
            solid.set_face_names(id, names);
        }
    }
    if let Some(placement) = placement {
        solid.transform(&placement);
    }
    if let Some(h) = hole {
        let tool = extrude(
            &Profile::circle(Vec2::new(h.center[0], h.center[1]), h.diameter),
            &frame(start - 1.)?,
            height + 2.,
            &h.name,
        )?;
        solid = difference(&solid, &tool)?;
    }
    Ok(solid)
}
// Before the first boolean, a complete turn without a secondary bore
// is invariant under rotation about its axis. Move its parametric seam
// away from a coincident cutting plane, leaving the tool in world space.
fn retry_revolution_cut(m: &Model, stock: &Brep, tool: &Brep, op: Boolean) -> Option<Brep> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    if op != Boolean::Cut
        || m.hole.is_some()
        || !matches!(m.first.motion, Motion::Revolve { radians, .. } if radians.abs() == TAU)
    {
        return None;
    }
    let (origin, axis) = stock
        .face_ids()
        .find_map(|id| match &stock.face(id).surface {
            Surface::Revolution(r) => Some((r.origin, r.axis)),
            _ => None,
        })?;
    let mut rotated = stock.clone();
    rotated.transform(&springrep::math::Transform::rotation(
        origin, axis, FRAC_PI_2,
    ));
    combine(&rotated, tool, op).ok()
}

// Select the opposite half-ray only after establishing that the
// original finite cutter has no material intersection. The normal
// directed legacy ray still takes precedence when both sides contain
// stock or when the intersection cannot be resolved.
fn occupied_side_drill(
    stock: &Brep,
    bounds: springrep::math::Aabb,
    entry: &Frame,
    radius: f64,
    reach: f64,
    name: &str,
) -> StepResult<Brep> {
    let backward = springrep::primitive::cylinder(entry, radius, reach, name)?;
    let normal = -entry.z;
    // Conservative stock box support in the opposite direction.
    let extreme = Vec3::new(
        if normal.x >= 0. {
            bounds.max.x
        } else {
            bounds.min.x
        },
        if normal.y >= 0. {
            bounds.max.y
        } else {
            bounds.min.y
        },
        if normal.z >= 0. {
            bounds.max.z
        } else {
            bounds.min.z
        },
    );
    if (extreme - entry.origin).dot(normal) <= 0. {
        return Ok(backward);
    }
    let other = Frame::new(entry.origin, normal, entry.x)?;
    let forward = springrep::primitive::cylinder(&other, radius, reach, name)?;
    if !aabb_intersects(&bounds, &hull_bbox(&forward), 0.) {
        return Ok(backward);
    }
    if !aabb_intersects(&bounds, &hull_bbox(&backward), 0.)
        || boolean_result(stock, &backward, Boolean::Intersect)
            .is_ok_and(|hit| hit.solid_ids().next().is_none())
    {
        Ok(forward)
    } else {
        Ok(backward)
    }
}

fn combine(a: &Brep, b: &Brep, op: Boolean) -> StepResult<Brep> {
    let result = boolean_result(a, b, op)?;
    if result.solid_ids().next().is_none() {
        return Err("boolean removed all material".into());
    }
    Ok(result)
}

fn each_solid_valid(body: &Brep) -> bool {
    body.solid_ids().next().is_some() && springrep::check::check_each(body).is_empty()
}

fn solid_bbox(b: &Brep, sid: springrep::topo::SolidId) -> springrep::math::Aabb {
    let mut bb = springrep::math::Aabb::EMPTY;
    for fid in b.solid_faces(sid) {
        bb.union(&measure::face_bbox(b, fid));
    }
    bb
}

fn aabb_intersects(a: &springrep::math::Aabb, b: &springrep::math::Aabb, eps: f64) -> bool {
    !a.is_empty()
        && !b.is_empty()
        && a.min.x <= b.max.x + eps
        && b.min.x <= a.max.x + eps
        && a.min.y <= b.max.y + eps
        && b.min.y <= a.max.y + eps
        && a.min.z <= b.max.z + eps
        && b.min.z <= a.max.z + eps
}

fn max_entity_tol(b: &Brep) -> f64 {
    let (vs, es) = b.tolerant();
    vs.iter()
        .map(|&(_, t)| t)
        .chain(es.iter().map(|&(_, t)| t))
        .fold(springrep::tol::LINEAR, f64::max)
}

fn has_spline_wall(body: &Brep) -> bool {
    use springrep::geom::Curve;
    body.face_ids().any(|id| match &body.face(id).surface {
        Surface::Nurbs(_) => true,
        Surface::Extrusion(e) => matches!(e.curve, Curve::BSpline(_) | Curve::Nurbs(_)),
        _ => false,
    })
}

/// Group `parts` into subsets whose members are strictly AABB-apart beyond both
/// `springrep::boolean::snap` grazing reach (`1e-4` mm) and local vertex/edge tolerances.
fn apart_groups_safe(parts: &[&Brep]) -> Vec<Vec<usize>> {
    let info: Vec<(springrep::math::Aabb, f64)> = parts
        .iter()
        .map(|p| (hull_bbox(p), max_entity_tol(p)))
        .collect();
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for (i, (bb, tol)) in info.iter().enumerate() {
        if bb.is_empty() {
            continue;
        }
        let target = groups.iter_mut().find(|g| {
            g.iter().all(|&j| {
                let (other_bb, other_tol) = &info[j];
                let margin = 2.0 * (tol + other_tol) + 1e-3;
                !aabb_intersects(bb, other_bb, margin)
            })
        });
        match target {
            Some(g) => g.push(i),
            None => groups.push(vec![i]),
        }
    }
    groups
}

fn gather_parts(parts: &[&Brep], indices: &[usize]) -> Brep {
    let mut out = Brep::new();
    for &i in indices {
        out.append(parts[i]);
    }
    out
}

fn try_union_all(parts: &[&Brep]) -> Option<Brep> {
    if parts.len() < 2 {
        return None;
    }
    let groups = apart_groups_safe(parts);
    let mut iter = groups.into_iter();
    let first = iter.next()?;
    let mut out = gather_parts(parts, &first);
    for g in iter {
        let batch = gather_parts(parts, &g);
        out = boolean_result(&out, &batch, Boolean::Add).ok()?;
    }
    if out.solid_ids().next().is_none() || cavity::has_slit(&out) {
        return None;
    }
    Some(out)
}

fn try_difference_all(target: &Brep, tools: &[&Brep]) -> Option<Brep> {
    if tools.len() < 2 || has_spline_wall(target) || tools.iter().any(|t| has_spline_wall(t)) {
        return None;
    }
    let check_rev =
        revolve::has_revolution(target) || tools.iter().any(|t| revolve::has_revolution(t));
    let solid_ids: Vec<_> = target.solid_ids().collect();
    if solid_ids.len() > 1 {
        let target_tol = max_entity_tol(target);
        let tool_boxes: Vec<(springrep::math::Aabb, f64)> = tools
            .iter()
            .map(|t| (hull_bbox(t), max_entity_tol(t)))
            .collect();
        let mut touched = Vec::new();
        let mut untouched = Vec::new();
        for sid in solid_ids {
            let sbb = solid_bbox(target, sid);
            let hits = tool_boxes.iter().any(|(tbb, ttol)| {
                let margin = 2.0 * (target_tol + *ttol) + 1e-3;
                aabb_intersects(&sbb, tbb, margin)
            });
            if hits {
                touched.push(sid);
            } else {
                untouched.push(sid);
            }
        }
        if !untouched.is_empty() {
            if touched.is_empty() {
                return (!cavity::has_slit(target)).then(|| target.clone());
            }
            let sub = boolean::solids_of(target, &touched);
            let mut out = boolean::difference_all(&sub, tools).ok()?;
            // If `sub` emptied, fall back to sequential so `scaled_boolean` sliver
            // recovery still runs when applicable.
            out.solid_ids().next()?;
            out.append(&boolean::solids_of(target, &untouched));
            if cavity::has_slit(&out) || (check_rev && revolve::has_off_seam_revolution(&out)) {
                return None;
            }
            return Some(out);
        }
    }
    let out = boolean::difference_all(target, tools).ok()?;
    if out.solid_ids().next().is_none()
        || cavity::has_slit(&out)
        || (check_rev && revolve::has_off_seam_revolution(&out))
    {
        return None;
    }
    Some(out)
}

fn is_batchable_sweep(f: &SweepFeature, batch_op: Boolean, needed: &BTreeSet<&str>) -> bool {
    if f.op != batch_op || f.support.is_some() || needed.contains(f.feature.as_str()) {
        return false;
    }
    match batch_op {
        Boolean::Cut => !matches!(
            f.motion,
            Motion::Wrap { .. }
                | Motion::StepSheet { .. }
                | Motion::SewGrid { .. }
                | Motion::CurvedSkin { .. }
                | Motion::CurvedSurfaceCut { .. }
        ),
        Boolean::Add => !matches!(
            f.motion,
            Motion::Wrap { .. }
                | Motion::Through
                | Motion::PlacedThrough(_)
                | Motion::PlacedBore(_)
                | Motion::Imported(_)
                | Motion::ImportedScaled { .. }
                | Motion::StepStock(..)
                | Motion::StepStockScaled { .. }
                | Motion::StepSheet { .. }
                | Motion::SewGrid { .. }
                | Motion::CurvedSkin { .. }
                | Motion::CurvedSurfaceCut { .. }
                | Motion::Mesh(_)
        ),
        Boolean::Intersect => false,
    }
}

fn transform_imported_point(
    pt: Vec3,
    origin: Option<&crate::ir::Frame>,
    scale: Option<[f64; 3]>,
) -> Vec3 {
    let (x, y, z, p) = match origin {
        Some(f) => {
            let x = vector(f.x);
            let z = vector(f.z);
            let y = z.cross(x);
            (x, y, z, vector(f.origin))
        }
        None => (Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO),
    };
    let d = pt - p;
    let local = Vec3::new(d.dot(x), d.dot(y), d.dot(z));
    match scale {
        Some([sx, sy, sz]) => Vec3::new(sx * local.x, sy * local.y, sz * local.z),
        None => local,
    }
}

pub(crate) fn format_refitted_edge_warnings(
    feature: Option<&str>,
    refitted: &[step::RefittedEdge],
) -> Vec<String> {
    format_refitted_edge_warnings_transformed(feature, refitted, None, None)
}

fn format_refitted_edge_warnings_transformed(
    feature: Option<&str>,
    refitted: &[step::RefittedEdge],
    origin: Option<&crate::ir::Frame>,
    scale: Option<[f64; 3]>,
) -> Vec<String> {
    let scale_factor = scale.map_or(1.0, |[sx, sy, sz]| sx.abs().max(sy.abs()).max(sz.abs()));
    refitted
        .iter()
        .map(|r| {
            let p0 = transform_imported_point(r.endpoints[0], origin, scale);
            let p1 = transform_imported_point(r.endpoints[1], origin, scale);
            let fine = p0.dist(p1) < 0.05;
            let fmt_pt = |p: Vec3| {
                let tol = if fine { 5e-7 } else { 5e-5 };
                let clean = |v: f64| if v.abs() < tol { 0.0 } else { v };
                if fine {
                    format!("({:.4}, {:.4}, {:.4})", clean(p.x), clean(p.y), clean(p.z))
                } else {
                    format!("({:.2}, {:.2}, {:.2})", clean(p.x), clean(p.y), clean(p.z))
                }
            };
            let edge_desc = if r.closed {
                if r.edge_step_id > 0 {
                    format!(
                        "closed edge #{} through {} and {}",
                        r.edge_step_id,
                        fmt_pt(p0),
                        fmt_pt(p1)
                    )
                } else {
                    format!("closed edge through {} and {}", fmt_pt(p0), fmt_pt(p1))
                }
            } else if r.edge_step_id > 0 {
                format!(
                    "edge #{} ({} to {})",
                    r.edge_step_id,
                    fmt_pt(p0),
                    fmt_pt(p1)
                )
            } else {
                format!("edge ({} to {})", fmt_pt(p0), fmt_pt(p1))
            };
            let moved = r.moved * scale_factor;
            let dist_str = if moved >= 1e-4 {
                format!("{moved:.4} mm")
            } else {
                format!("{moved:.2e} mm")
            };
            match feature {
                Some(feat) if !feat.is_empty() => format!(
                    "STEP import '{feat}' refitted {edge_desc} by {dist_str} ({})",
                    r.reason
                ),
                _ => format!(
                    "STEP import refitted {edge_desc} by {dist_str} ({})",
                    r.reason
                ),
            }
        })
        .collect()
}

/// Read a STEP file via `springrep::step::read_with(..., preserve: true)` so untouched faces,
/// 3D curves, 2D trimming `PCURVE`s, and vertex coordinates are preserved verbatim, returning
/// warnings for any edges that had to be refitted and preserving multi-solid slit/apart fallback.
fn read_step_part_with_warnings(
    data: &[u8],
    name: &str,
    origin: Option<&crate::ir::Frame>,
    scale: Option<[f64; 3]>,
) -> StepResult<(Brep, Vec<String>)> {
    let raw = step::read_with(data, name, &step::ReadOptions::default().preserve(true))?;
    if !raw.rejected.is_empty() {
        return Err(springrep::Error::InvalidResult(raw.rejected).into());
    }
    let warnings =
        format_refitted_edge_warnings_transformed(Some(name), &raw.refitted_edges, origin, scale);
    let solid_ids: Vec<_> = raw.brep.solid_ids().collect();
    if solid_ids.is_empty() {
        return Ok((boolean::union_all(&[])?, warnings));
    }
    if solid_ids.len() == 1 {
        return Ok((raw.brep, warnings));
    }
    let pieces: Vec<Brep> = solid_ids
        .iter()
        .map(|&s| boolean::solids_of(&raw.brep, &[s]))
        .collect();
    let refs: Vec<&Brep> = pieces.iter().collect();
    let part = match boolean::union_all(&refs) {
        Ok(brep) if !cavity::has_slit(&brep) => return Ok((brep, warnings)),
        other => other,
    };
    if !cavity::has_slit(&raw.brep) {
        // When `union_all` succeeded with a slit, verify exact volume and surface-area parity
        // first (O(N)) so genuinely overlapping or face-to-face touching solids bail out early.
        let allow_touching = match &part {
            Ok(merged) => {
                let (ar, vr) = measure::area_and_volume(&raw.brep);
                let (am, vm) = measure::area_and_volume(merged);
                let diag = measure::bbox(&raw.brep).diagonal();
                let vol_ok = (vm - vr).abs() <= springrep::tol::LINEAR * ar.max(1.);
                let area_ok = (am - ar).abs() <= springrep::tol::LINEAR * diag.max(1.);
                if !(vol_ok && area_ok) {
                    return Ok((part?, warnings));
                }
                true
            }
            // Without merged area parity, never accept `Meeting::Touching` (which includes
            // positive-area face-to-face contact); only recover strictly apart solids.
            Err(_) => false,
        };
        if springrep::check::check_each(&raw.brep).is_empty() {
            let bboxes: Vec<_> = solid_ids
                .iter()
                .map(|&id| solid_bbox(&raw.brep, id))
                .collect();
            let mut pairs_ok = true;
            'pairs: for i in 0..solid_ids.len() {
                for j in (i + 1)..solid_ids.len() {
                    if !aabb_intersects(&bboxes[i], &bboxes[j], springrep::tol::LINEAR) {
                        continue;
                    }
                    let ok = match springrep::overlap::between(&pieces[i], &pieces[j]) {
                        Ok(springrep::overlap::Meeting::Apart(_)) => true,
                        Ok(springrep::overlap::Meeting::Touching) => allow_touching,
                        _ => false,
                    };
                    if !ok {
                        pairs_ok = false;
                        break 'pairs;
                    }
                }
            }
            if pairs_ok {
                return Ok((raw.brep, warnings));
            }
        }
    }
    Ok((part?, warnings))
}

// Fallback when a multi-solid operand fails a combined boolean (e.g., a spline
// tube bridging two previously disjoint solids, #229): fold single-solid booleans
// sequentially using exact set-algebra associativity/distributivity.
fn recover_multi_solid_boolean(a: &Brep, b: &Brep, op: Boolean) -> Option<Brep> {
    let a_ids: Vec<_> = a.solid_ids().collect();
    let b_ids: Vec<_> = b.solid_ids().collect();
    if a_ids.is_empty() || b_ids.is_empty() || (a_ids.len() <= 1 && b_ids.len() <= 1) {
        return None;
    }
    let a_parts: Vec<Brep> = a_ids
        .iter()
        .map(|&id| boolean::solids_of(a, &[id]))
        .collect();
    let b_parts: Vec<Brep> = b_ids
        .iter()
        .map(|&id| boolean::solids_of(b, &[id]))
        .collect();
    let margin = 2.0 * (max_entity_tol(a) + max_entity_tol(b)) + 1e-3;
    match op {
        Boolean::Add => {
            let add_two = |x: &Brep, y: &Brep| -> Option<Brep> {
                boolean_result_inner(x, y, Boolean::Add)
                    .or_else(|_| boolean_result_inner(y, x, Boolean::Add))
                    .ok()
            };
            // Keep components as separate single-solid Breps so every kernel union
            // runs on a single solid vs a single solid, merging touching components
            // transitively as bridging solids arrive.
            let fold_single = |items: &[Brep]| -> Option<Brep> {
                let mut components: Vec<(Brep, springrep::math::Aabb)> = Vec::new();
                for item in items {
                    let mut cur = item.clone();
                    let mut cur_bb = hull_bbox(&cur);
                    let mut i = 0;
                    while i < components.len() {
                        if aabb_intersects(&components[i].1, &cur_bb, margin) {
                            let (other, _) = components.swap_remove(i);
                            cur = add_two(&cur, &other)?;
                            if cur.solid_ids().count() > 1 {
                                let parts: Vec<Brep> = cur
                                    .solid_ids()
                                    .map(|id| boolean::solids_of(&cur, &[id]))
                                    .collect();
                                for p in parts {
                                    let bb = hull_bbox(&p);
                                    components.push((p, bb));
                                }
                                cur = Brep::new();
                                break;
                            }
                            cur_bb = hull_bbox(&cur);
                            i = 0;
                        } else {
                            i += 1;
                        }
                    }
                    if cur.solid_ids().next().is_some() {
                        components.push((cur, cur_bb));
                    }
                }
                let mut out = Brep::new();
                for (comp, _) in components {
                    out.append(&comp);
                }
                each_solid_valid(&out).then_some(out)
            };
            let mut fwd: Vec<Brep> = Vec::with_capacity(a_parts.len() + b_parts.len());
            if b_parts.len() == 1 {
                fwd.push(b_parts[0].clone());
                fwd.extend(a_parts.iter().cloned());
                if let Some(res) = fold_single(&fwd) {
                    return Some(res);
                }
                let mut rev = Vec::with_capacity(fwd.len());
                rev.push(b_parts[0].clone());
                rev.extend(a_parts.into_iter().rev());
                return fold_single(&rev);
            }
            if a_parts.len() == 1 {
                fwd.push(a_parts[0].clone());
                fwd.extend(b_parts.iter().cloned());
                if let Some(res) = fold_single(&fwd) {
                    return Some(res);
                }
                let mut rev = Vec::with_capacity(fwd.len());
                rev.push(a_parts[0].clone());
                rev.extend(b_parts.into_iter().rev());
                return fold_single(&rev);
            }
            fwd.extend(b_parts.iter().cloned());
            fwd.extend(a_parts.iter().cloned());
            if let Some(res) = fold_single(&fwd) {
                return Some(res);
            }
            let mut rev = Vec::with_capacity(fwd.len());
            rev.extend(a_parts);
            rev.extend(b_parts);
            fold_single(&rev)
        }
        Boolean::Cut => {
            let b_bbs: Vec<_> = b_parts.iter().map(hull_bbox).collect();
            let mut out = Brep::new();
            for s in &a_parts {
                let mut cur = s.clone();
                for (tool, tool_bb) in b_parts.iter().zip(&b_bbs) {
                    if !aabb_intersects(&hull_bbox(&cur), tool_bb, margin) {
                        continue;
                    }
                    cur = boolean_result_inner(&cur, tool, Boolean::Cut).ok()?;
                    if cur.solid_ids().next().is_none() {
                        break;
                    }
                }
                if cur.solid_ids().next().is_some() {
                    if !each_solid_valid(&cur) {
                        return None;
                    }
                    out.append(&cur);
                }
            }
            (out.solid_ids().next().is_none() || each_solid_valid(&out)).then_some(out)
        }
        Boolean::Intersect => {
            let a_bbs: Vec<_> = a_parts.iter().map(hull_bbox).collect();
            let b_bbs: Vec<_> = b_parts.iter().map(hull_bbox).collect();
            let mut out = Brep::new();
            for (s, s_bb) in a_parts.iter().zip(&a_bbs) {
                for (tool, tool_bb) in b_parts.iter().zip(&b_bbs) {
                    if !aabb_intersects(s_bb, tool_bb, margin) {
                        continue;
                    }
                    let piece = boolean_result_inner(s, tool, Boolean::Intersect).ok()?;
                    if piece.solid_ids().next().is_some() {
                        if !each_solid_valid(&piece) {
                            return None;
                        }
                        out.append(&piece);
                    }
                }
            }
            (out.solid_ids().next().is_none() || each_solid_valid(&out)).then_some(out)
        }
    }
}

// Empty is a valid intermediate set for independent sweep operations.
fn boolean_result(a: &Brep, b: &Brep, op: Boolean) -> StepResult<Brep> {
    let solid_ids: Vec<_> = a.solid_ids().collect();
    if solid_ids.len() > 1 && b.solid_ids().next().is_some() {
        let bb_b = hull_bbox(b);
        // Exceed springrep's grazing snap reach (1e-4 mm) and local vertex/edge tolerances
        // so only strictly disjoint solids bypass the boolean kernel.
        let margin = 2.0 * (max_entity_tol(a) + max_entity_tol(b)) + 1e-3;
        let mut touched = Vec::new();
        let mut untouched = Vec::new();
        for sid in solid_ids {
            if aabb_intersects(&solid_bbox(a, sid), &bb_b, margin) {
                touched.push(sid);
            } else {
                untouched.push(sid);
            }
        }
        if !untouched.is_empty() {
            if touched.is_empty() {
                return Ok(match op {
                    Boolean::Cut => a.clone(),
                    Boolean::Intersect => Brep::new(),
                    Boolean::Add => {
                        let mut out = a.clone();
                        out.append(b);
                        out
                    }
                });
            }
            let sub_a = boolean::solids_of(a, &touched);
            let mut out = boolean_result_inner(&sub_a, b, op)
                .or_else(|err| recover_multi_solid_boolean(&sub_a, b, op).ok_or(err))?;
            if op != Boolean::Intersect {
                out.append(&boolean::solids_of(a, &untouched));
            }
            return Ok(out);
        }
    }
    boolean_result_inner(a, b, op).or_else(|err| recover_multi_solid_boolean(a, b, op).ok_or(err))
}

fn boolean_result_inner(a: &Brep, b: &Brep, op: Boolean) -> StepResult<Brep> {
    if let Some(exact) = revolve::coaxial_congruent_boolean(a, b, op) {
        return Ok(exact);
    }
    let has_rev = revolve::has_revolution(a) || revolve::has_revolution(b);
    match try_boolean(a, b, op) {
        Ok(out) => {
            if op == Boolean::Cut
                && prisms::dropped_parallel_difference(a, b, &out)
                && let Some(recovered) = prisms::recover_difference(a, b)
            {
                return Ok(recovered);
            }
            if has_rev
                && out.solid_ids().next().is_some()
                && (!each_solid_valid(&out) || revolve::has_off_seam_revolution(&out))
                && let Some(recovered) =
                    revolve::recover_revolution_boolean(a, b, op, true, try_boolean)
            {
                return Ok(recovered);
            }
            Ok(out)
        }
        Err(err) => {
            if op == Boolean::Cut
                && let Some(recovered) = prisms::recover_difference(a, b)
            {
                return Ok(recovered);
            }
            if has_rev
                && let Some(recovered) =
                    revolve::recover_revolution_boolean(a, b, op, false, try_boolean)
            {
                return Ok(recovered);
            }
            separated::recover(a, b, op)
                .or_else(|| separated::recover_bounded_boolean(a, b, op))
                .ok_or(err)
        }
    }
}

fn try_boolean(a: &Brep, b: &Brep, op: Boolean) -> StepResult<Brep> {
    if a.solid_ids().next().is_none() {
        return Ok(match op {
            Boolean::Add => b.clone(),
            Boolean::Cut | Boolean::Intersect => a.clone(),
        });
    }
    if b.solid_ids().next().is_none() {
        return Ok(match op {
            Boolean::Add | Boolean::Cut => a.clone(),
            Boolean::Intersect => b.clone(),
        });
    }
    let result = match op {
        Boolean::Add => {
            let out =
                boolean::union(a, b).or_else(|err| recover_touching_union(a, b).ok_or(err))?;
            // Two solids touching externally along a zero-area line or point can cause
            // `boolean::union` to emit a retraced planar slit inner wire. Preserve both
            // valid closed shells directly when overlap and area prove pure external contact.
            if cavity::has_slit(&out)
                && !cavity::has_slit(a)
                && !cavity::has_slit(b)
                && matches!(
                    springrep::overlap::between(a, b),
                    Ok(springrep::overlap::Meeting::Touching)
                )
            {
                let (aa, va) = measure::area_and_volume(a);
                let (ab, vb) = measure::area_and_volume(b);
                let (ao, vo) = measure::area_and_volume(&out);
                let diag = measure::bbox(a).diagonal() + measure::bbox(b).diagonal();
                if (vo - (va + vb)).abs() <= springrep::tol::LINEAR * (aa + ab)
                    && (ao - (aa + ab)).abs() <= springrep::tol::LINEAR * diag
                    && each_solid_valid(a)
                    && each_solid_valid(b)
                {
                    let mut joined = a.clone();
                    joined.append(b);
                    return Ok(joined);
                }
            }
            return Ok(out);
        }
        Boolean::Cut => difference(a, b)?,
        Boolean::Intersect => boolean::intersection(a, b)?,
    };
    if result.solid_ids().next().is_none()
        && let Some(recovered) = scaled_boolean(a, b, op)
    {
        return Ok(recovered);
    }
    Ok(result)
}

// An enclosing cutter leaves no sliver to recover. Scaling a very large
// cutter can lose its containment relation and return the original stock.
// Prove containment for polyhedra only. Every stock vertex must be strictly
// behind every outward support plane, even allowing for arithmetic roundoff.
fn strictly_enclosed(stock: &Brep, tool: &Brep) -> bool {
    use springrep::geom::Curve;
    if tool.solid_ids().count() != 1
        || tool.face_ids().count() != 6
        || tool.vertex_ids().count() != 8
        || tool.edge_ids().count() != 12
        || stock.vertex_ids().next().is_none()
        || ![stock, tool].iter().all(|b| {
            b.edge_ids()
                .all(|i| matches!(b.edge(i).curve, Some(Curve::Line(_))))
                && b.face_ids()
                    .all(|i| matches!(b.face(i).surface, Surface::Plane(_)))
        })
    {
        return false;
    }
    tool.face_ids().all(|i| {
        let face = tool.face(i);
        let Surface::Plane(p) = &face.surface else {
            return false;
        };
        let [l] = face.loops.as_slice() else {
            return false;
        };
        let edges = &tool.lp(*l).coedges;
        if edges.len() != 4 {
            return false;
        }
        let n = util::plane_normal(face, p);
        let behind = |q: Vec3| {
            let margin = 64. * f64::EPSILON * (1. + q.norm() + p.frame.origin.norm());
            (q - p.frame.origin).dot(n) < -margin
        };
        tool.vertex_ids().all(|v| {
            edges.iter().any(|&e| tool.coedge_start(e) == v) || behind(tool.vertex(v).point)
        }) && stock.vertex_ids().all(|v| behind(stock.vertex(v).point))
    })
}

// A short edge at a shared interface can be lost to absolute coincidence
// tests. Only retry when the bounding boxes meet along a plane, so the
// interiors are disjoint and the union volume must be exactly additive.
fn recover_touching_union(a: &Brep, b: &Brep) -> Option<Brep> {
    if a.solid_ids().count() != 1 || b.solid_ids().count() != 1 {
        return None;
    }
    let (x, y) = (measure::bbox(a), measure::bbox(b));
    let overlap =
        |lo: f64, hi: f64, other_lo: f64, other_hi: f64| hi.min(other_hi) - lo.max(other_lo);
    let widths = [
        overlap(x.min.x, x.max.x, y.min.x, y.max.x),
        overlap(x.min.y, x.max.y, y.min.y, y.max.y),
        overlap(x.min.z, x.max.z, y.min.z, y.max.z),
    ];
    if !widths.contains(&0.) || widths.iter().filter(|&&w| w > 0.).count() != 2 {
        return None;
    }
    let out = scaled_boolean(a, b, Boolean::Add)?;
    if !util::is_valid_single_solid(&out) {
        return None;
    }
    let expected = measure::volume(a) + measure::volume(b);
    let (area, volume) = measure::area_and_volume(&out);
    (area.is_finite() && (volume - expected).abs() <= springrep::tol::LINEAR * area).then_some(out)
}

// SpringRep uses an absolute coincidence tolerance. An empty difference or
// intersection can hide a thin overlap. Only retry analytic primitives, with
// a smaller scale for curved faces to limit intersection conditioning errors.
// Powers of two keep the unit conversion exact in floating point.
fn scaled_boolean(a: &Brep, b: &Brep, op: Boolean) -> Option<Brep> {
    if op == Boolean::Cut && strictly_enclosed(a, b) {
        return None;
    }
    let mut scale = 131072.;
    for body in [a, b] {
        for id in body.face_ids() {
            match body.face(id).surface {
                Surface::Plane(_) => (),
                Surface::Cylinder(_) => scale = 32.,
                _ => return None,
            }
        }
    }
    let resize = |body: &mut Brep, s: f64| {
        body.transform_similar([[s, 0., 0.], [0., s, 0.], [0., 0., s]], Vec3::ZERO)
            .ok()
    };
    let (mut x, mut y) = (a.clone(), b.clone());
    resize(&mut x, scale)?;
    resize(&mut y, scale)?;
    let mut out = match op {
        Boolean::Cut => difference(&x, &y).ok()?,
        Boolean::Intersect => boolean::intersection(&x, &y).ok()?,
        Boolean::Add => boolean::union(&x, &y).ok()?,
    };
    out.solid_ids().next()?;
    if !springrep::check::check(&out).is_empty() {
        return None;
    }
    resize(&mut out, 1. / scale)?;
    let volume = measure::volume(&out);
    (volume.is_finite() && volume > 0.).then_some(out)
}

struct LoftShellSpec<'a> {
    plane_kind: crate::ir::Plane,
    sections: &'a [(f64, &'a Section)],
    open_start: bool,
    open_end: bool,
    single_loft_feature: bool,
    wall: f64,
    name: &'a str,
}

// Section-normal wall thickness for ruled, circular, and stacked axial lofts.
// Open ends extend slightly past the stock end cap so Boolean subtraction pierces cleanly;
// closed ends are trimmed back by `wall` to preserve the requested floor/roof thickness.
fn loft_shell_from_stations(stock: &Brep, spec: &LoftShellSpec<'_>) -> StepResult<Brep> {
    let LoftShellSpec {
        plane_kind,
        sections,
        open_start,
        open_end,
        single_loft_feature,
        wall,
        name,
    } = *spec;
    if sections.len() < 2 {
        return Err("expected loft with at least two sections".into());
    }
    if !open_start && !open_end {
        return Err("loft shell requires at least one open end".into());
    }
    let a = sections[0].0;
    let b = sections.last().unwrap().0;
    let depth = (b - a).abs();
    if depth <= springrep::tol::LINEAR || ((!open_start || !open_end) && wall >= depth) {
        return Err("wall consumes loft".into());
    }
    let dir = (b - a).signum();
    let plane = |w| {
        Frame::new(
            vector(plane_kind.world([0., 0.], w)),
            vector(plane_kind.world([0., 0.], 1.)),
            vector(plane_kind.world([1., 0.], 0.)),
        )
    };
    let ext = (wall * 0.5).clamp(0.5, 2.0);
    let items: Vec<(Frame, &Section)> = sections
        .iter()
        .map(|(w, s)| Ok((plane(*w)?, *s)))
        .collect::<StepResult<_>>()?;
    let tool = if single_loft_feature
        && let Some(res) =
            circular_loft::try_build_shell_cavity(&items, wall, open_start, open_end, name)
    {
        res?
    } else if single_loft_feature
        && sections.len() >= 3
        && let Some(res) = loft_clean::try_build_normal_offset_loft_cavity(
            stock,
            &loft_clean::LoftCavitySpec {
                axis: vector(plane_kind.world([0., 0.], 1.)),
                start_w: a,
                end_w: b,
                wall,
                open_start,
                open_end,
            },
            name,
        )
    {
        res?
    } else {
        let mut inner_profiles = Vec::with_capacity(sections.len());
        for (_, s) in sections {
            let profiles = profiles_for(s)?;
            let [profile] = profiles.as_slice() else {
                return Err("expected one loft section".into());
            };
            if profile.loops.len() != 1 {
                return Err("expected a simple loft outline".into());
            }
            let mut inner = springrep::profile::region::Region::of(profile)?
                .offset(-wall)?
                .profiles()?;
            if inner.len() != 1 || inner[0].loops.len() != 1 {
                return Err("inset breaks loft".into());
            }
            inner_profiles.push(inner.remove(0));
        }
        let mut levels = Vec::with_capacity(sections.len() + 2);
        if open_start {
            levels.push(springrep::loft::Section::new(
                inner_profiles[0].clone(),
                plane(a - dir * ext)?,
            ));
        }
        for ((w, _), prof) in sections.iter().zip(inner_profiles.iter()) {
            levels.push(springrep::loft::Section::new(prof.clone(), plane(*w)?));
        }
        if open_end {
            levels.push(springrep::loft::Section::new(
                inner_profiles.last().unwrap().clone(),
                plane(b + dir * ext)?,
            ));
        }
        loft_clean::build_ruled_loft(&levels, name)?
    };

    let bb = hull_bbox(stock);
    let size = (bb.max - bb.min).norm() + 1.;
    let [x, y, _] = plane_kind.local(array((bb.max + bb.min) * 0.5));
    let mut cavity = tool;
    let trim_end = |cav: &Brep, closed_w: f64, inward_dir: f64| -> StepResult<Brep> {
        // Trim away everything from `closed_w - inward_dir * size` up to `closed_w + inward_dir * wall`.
        let lo = (closed_w - inward_dir * size).min(closed_w + inward_dir * wall);
        let hi = (closed_w - inward_dir * size).max(closed_w + inward_dir * wall);
        let trim = extrude(
            &Profile::rect(Vec2::new(x, y), size * 2., size * 2.),
            &plane(lo)?,
            hi - lo,
            "end_trim",
        )?;
        Ok(difference(cav, &trim)?)
    };
    if !open_start {
        cavity = trim_end(&cavity, a, dir)?;
    }
    if !open_end {
        cavity = trim_end(&cavity, b, -dir)?;
    }
    let out = difference(stock, &cavity)?;
    if out.solid_ids().count() != 1
        || !each_solid_valid(&out)
        || measure::volume(&out) >= measure::volume(stock)
    {
        return Err("invalid loft shell".into());
    }
    Ok(out)
}

/// Detect whether `m.first` + `m.following[..op_index]` forms a continuous, strictly monotone
/// axial stack of additive `Linear`/`Loft` features on one parallel plane family, and whether
/// `open_faces` selects only the stack's start and/or end planar caps (#246).
fn try_stacked_loft_shell(
    stock: &Brep,
    m: &Model,
    op_index: usize,
    open_faces: &[springrep::topo::FaceId],
    wall: f64,
    name: &str,
) -> Option<StepResult<Brep>> {
    if m.hole.is_some() || open_faces.is_empty() {
        return None;
    }
    let plane_kind = m.first.plane;
    let mut features: Vec<&SweepFeature> = Vec::with_capacity(op_index + 1);
    features.push(&m.first);
    for op in &m.following[..op_index] {
        let Operation::Sweep(f) = op else {
            return None;
        };
        if f.op != Boolean::Add || f.plane != plane_kind {
            return None;
        }
        features.push(f.as_ref());
    }

    // Collect axial station pairs from every feature in the stack.
    let mut raw_segments: Vec<Vec<(f64, &Section)>> = Vec::with_capacity(features.len());
    for f in &features {
        match &f.motion {
            Motion::Linear if f.height.abs() > springrep::tol::LINEAR => {
                raw_segments.push(vec![(f.base, &f.section), (f.base + f.height, &f.section)]);
            }
            Motion::Loft { sections } if sections.len() >= 2 => {
                raw_segments.push(sections.iter().map(|(w, s)| (*w, s)).collect());
            }
            _ => return None,
        }
    }

    // Orient every segment along the first segment's axial direction and verify strict
    // continuity at feature junctions (no horizontal step ledges skipped).
    let dir = (raw_segments[0].last()?.0 - raw_segments[0][0].0).signum();
    if dir == 0.0 {
        return None;
    }
    let mut stations: Vec<(f64, &Section)> = Vec::new();
    for mut seg in raw_segments {
        let seg_dir = (seg.last()?.0 - seg[0].0).signum();
        if seg_dir == 0.0 {
            return None;
        }
        if seg_dir != dir {
            seg.reverse();
        }
        if !seg
            .windows(2)
            .all(|w| (w[1].0 - w[0].0) * dir > springrep::tol::LINEAR)
        {
            return None;
        }
        if let Some(&(prev_w, prev_s)) = stations.last() {
            let (next_w, next_s) = seg[0];
            if (next_w - prev_w).abs() > springrep::tol::LINEAR || next_s != prev_s {
                return None;
            }
            stations.extend_from_slice(&seg[1..]);
        } else {
            stations.extend(seg);
        }
    }
    if stations.len() < 2 {
        return None;
    }

    let axis = vector(plane_kind.world([0., 0.], 1.)) * dir;
    let w_start = stations[0].0;
    let w_end = stations.last()?.0;
    let p_start = vector(plane_kind.world([0., 0.], w_start));
    let p_end = vector(plane_kind.world([0., 0.], w_end));

    let mut open_start = false;
    let mut open_end = false;
    for &fid in open_faces {
        let face = stock.face(fid);
        let Surface::Plane(pl) = &face.surface else {
            return None;
        };
        let n = util::plane_normal(face, pl);
        let at_start =
            n.dot(-axis) > 1.0 - 1e-6 && (pl.frame.origin - p_start).dot(axis).abs() <= 1e-5;
        let at_end = n.dot(axis) > 1.0 - 1e-6 && (pl.frame.origin - p_end).dot(axis).abs() <= 1e-5;
        if at_start {
            open_start = true;
        } else if at_end {
            open_end = true;
        } else {
            return None;
        }
    }
    if !open_start && !open_end {
        return None;
    }
    let single_loft_feature = features.len() == 1 && matches!(m.first.motion, Motion::Loft { .. });
    // Never fit one global spline or ruled circle cavity across kinked multi-feature
    // circular stacks (`extrude(circle) + loft(circles) + extrude(circle)`).
    if !single_loft_feature && stations.iter().all(|(_, s)| circle_section(s).is_some()) {
        return None;
    }
    Some(loft_shell_from_stations(
        stock,
        &LoftShellSpec {
            plane_kind,
            sections: &stations,
            open_start,
            open_end,
            single_loft_feature,
            wall,
            name,
        },
    ))
}

// A bounded pad can fit even when moving the entire plane would collapse
// a distant corner. The slab starts on the selected plane. Adjacent stock
// may cover part of its footprint, but the union must bury the whole base.
fn bounded_pad(
    solid: &Brep,
    id: springrep::topo::FaceId,
    mask: &SweepFeature,
    down: bool,
    by: f64,
    (feature, side): (&str, &str),
    name: &str,
) -> StepResult<Brep> {
    let face = solid.face(id);
    let Surface::Plane(p) = &face.surface else {
        return Err("expected a planar pad".into());
    };
    let normal = util::plane_normal(face, p);
    let axis = vector(mask.plane.world([0., 0.], 1.));
    let cosine = normal.dot(if down { -axis } else { axis });
    if cosine <= springrep::tol::ANGULAR {
        return Err("mask must project out through the selected side".into());
    }
    // A witness can disambiguate ordinary offsets. After clipping, only
    // the originating edge label survives, so it must be unique here.
    let selected = |b: &Brep| {
        b.face_ids()
            .filter(|&i| {
                b.face(i)
                    .names
                    .iter()
                    .any(|n| n.feature == feature && n.face == side)
            })
            .count()
    };
    if selected(solid) != 1 {
        return Err("ambiguous planar pad support".into());
    }
    let prism = offset_prism(solid, mask, down, by / cosine)?;
    let check = |tool: &Brep| -> StepResult<()> {
        let trimmed = boolean_result(solid, tool, Boolean::Intersect)?;
        if trimmed.solid_ids().next().is_none() {
            return Err(format!("{name}: offset mask misses the added layer").into());
        }
        if selected(&trimmed) != 1 {
            return Err("expected one selected face per pad".into());
        }
        Ok(())
    };
    if prism.solid_ids().count() == 1 {
        check(&prism)?;
    } else if let Section::Contours(islands) = &mask.section {
        let mut tool = mask.clone();
        for island in islands {
            tool.section = Section::Contours(vec![island.clone()]);
            check(&offset_prism(solid, &tool, down, by / cosine)?)?;
        }
    } else {
        return Err("expected separate polygon pad masks".into());
    }
    let bb = hull_bbox(&prism);
    let center = (bb.min + bb.max) * 0.5;
    let origin = center + normal * (p.frame.origin - center).dot(normal);
    let frame = Frame::new(origin, normal, p.frame.x)?;
    let size = (bb.max - bb.min).norm() + 1.;
    let slab = extrude(
        &Profile::rect(Vec2::ZERO, size, size),
        &frame,
        by,
        &mask.feature,
    )?;
    let patch = boolean_result(&slab, &prism, Boolean::Intersect)?;
    if patch.solid_ids().next().is_none() {
        return Err(format!("{name}: offset mask misses the added layer").into());
    }
    let result = combine(solid, &patch, Boolean::Add).map_err(|e| e.context(name))?;
    if result.face_ids().any(|f| {
        result
            .face(f)
            .names
            .iter()
            .any(|n| n.feature == mask.feature && n.face == "start")
    }) {
        return Err("unsupported overhanging pad".into());
    }
    Ok(result)
}

fn offset_prism(body: &Brep, mask: &SweepFeature, down: bool, extra: f64) -> StepResult<Brep> {
    let bb = hull_bbox(body);
    let mut tool = mask.clone();
    let axis = vector(tool.plane.world([0., 0.], 1.));
    tool.height = (bb.min - tool.base * axis)
        .norm()
        .max((bb.max - tool.base * axis).norm())
        + 1.
        + extra;
    if down {
        tool.base -= tool.height
    }
    sweep(&tool, None, None)
}

#[derive(Debug)]
pub(crate) struct BuildError {
    pub(crate) op_index: Option<usize>,
    pub(crate) error: Error,
}

pub(crate) fn build(m: &Model) -> crate::Result<Brep> {
    build_located(m).map_err(|e| e.error)
}

type BuildOutput = (
    Brep,
    Option<Topology>,
    usize,
    crate::cache::CheckpointScope,
    Vec<(Option<usize>, String)>,
);

fn build_allowing_empty_with_warnings(m: &Model) -> crate::Result<(Brep, Vec<String>)> {
    build_located_with_cache_opt(m, crate::LanguageVersion::V2, None, true, None)
        .map(|(b, _, _, _, w)| (b, w.into_iter().map(|(_, msg)| msg).collect()))
        .map_err(|e| e.error)
}

pub(crate) fn build_located(m: &Model) -> Result<Brep, BuildError> {
    build_located_with_cache(m, crate::LanguageVersion::V2, None).map(|(b, ..)| b)
}

pub(crate) fn build_located_with_cache(
    m: &Model,
    version: crate::LanguageVersion,
    incremental: Option<&mut crate::cache::IncrementalCache>,
) -> Result<BuildOutput, BuildError> {
    build_located_with_cache_opt(m, version, incremental, false, None)
}

/// Returns `true` only when a subtractive sketch cut tool is strictly disjoint
/// from the stock and produced no faces in `after` (never mistaking a tiny real
/// cut for a miss).
fn cut_missed_stock(stock: &Brep, tool: &Brep, after: &Brep, feature: &str) -> bool {
    if stock.solid_ids().next().is_none() || tool.solid_ids().next().is_none() {
        return false;
    }
    if after
        .face_ids()
        .any(|id| after.face(id).names.iter().any(|n| n.feature == feature))
    {
        return false;
    }
    let bb_stock = hull_bbox(stock);
    let bb_tool = hull_bbox(tool);
    if !aabb_intersects(&bb_stock, &bb_tool, 0.0) {
        return true;
    }
    let s_ids: Vec<_> = stock.solid_ids().collect();
    let t_ids: Vec<_> = tool.solid_ids().collect();
    if s_ids.len() == 1 && t_ids.len() == 1 {
        return matches!(
            springrep::overlap::between(stock, tool),
            Ok(springrep::overlap::Meeting::Apart(_))
        );
    }
    for sid in &s_ids {
        let s_part = boolean::solids_of(stock, &[*sid]);
        for tid in &t_ids {
            let t_part = boolean::solids_of(tool, &[*tid]);
            if !matches!(
                springrep::overlap::between(&s_part, &t_part),
                Ok(springrep::overlap::Meeting::Apart(_))
            ) {
                return false;
            }
        }
    }
    true
}

fn format_sweep_axis(v: Vec3) -> String {
    let eps = 1.0 - 1e-6;
    if v.x > eps {
        "+X".into()
    } else if v.x < -eps {
        "-X".into()
    } else if v.y > eps {
        "+Y".into()
    } else if v.y < -eps {
        "-Y".into()
    } else if v.z > eps {
        "+Z".into()
    } else if v.z < -eps {
        "-Z".into()
    } else {
        let clean = |c: f64| if c.abs() < 1e-9 { 0.0 } else { c };
        format!("[{:.3}, {:.3}, {:.3}]", clean(v.x), clean(v.y), clean(v.z))
    }
}

/// Format the warning emitted when a subtractive sketch cut misses stock, appending an
/// inline opposite-normal hint when sweeping the same depth along the opposite sketch
/// normal would remove material from `stock` (#335).
fn format_missed_cut_warning(
    stock: &Brep,
    f: &SweepFeature,
    siblings: Option<&support::SiblingSolids>,
    current_body: &str,
) -> String {
    let base_msg = format!("cut '{}' missed stock and removed no material", f.feature);
    if f.sweep_dir == 0
        || !f.height.is_finite()
        || f.height <= 0.0
        || !matches!(
            f.motion,
            Motion::Linear | Motion::Placed(_) | Motion::Draft { .. }
        )
    {
        return base_msg;
    }
    let normal_raw = match &f.motion {
        Motion::Placed(frame) => vector(frame.z),
        Motion::Draft {
            placement: Some(frame),
            ..
        } => vector(frame.z),
        _ => vector(f.plane.world([0.0, 0.0], 1.0)),
    };
    let Some(plane_normal) = normal_raw.unit() else {
        return base_msg;
    };
    let mut probe = f.clone();
    if f.sweep_dir < 0 {
        probe.base = f.base + f.height;
    } else {
        probe.base = f.base - f.height;
    }
    if let Motion::Draft { ref mut down, .. } = probe.motion {
        *down = !*down;
    }
    let Ok(probe_tool) = sweep_with_body(&probe, None, Some(stock), siblings, current_body) else {
        return base_msg;
    };
    if probe_tool.solid_ids().next().is_none() {
        return base_msg;
    }
    if !aabb_intersects(&hull_bbox(stock), &hull_bbox(&probe_tool), 0.0) {
        return base_msg;
    }
    let hits_stock = springrep::boolean::intersection(stock, &probe_tool)
        .ok()
        .is_some_and(|hit| {
            hit.solid_ids().next().is_some()
                && springrep::measure::mass_properties(&hit).volume > 1e-6
        });
    if !hits_stock {
        return base_msg;
    }
    let actual_cut = if f.sweep_dir < 0 {
        -plane_normal
    } else {
        plane_normal
    };
    let (cut_dir, opp_dir) = if f.support.is_some() {
        (
            format_sweep_axis(actual_cut),
            format_sweep_axis(-actual_cut),
        )
    } else if f.sweep_dir < 0 {
        (
            format!("-normal ({})", format_sweep_axis(-plane_normal)),
            format!("+normal ({})", format_sweep_axis(plane_normal)),
        )
    } else {
        (
            format!("+normal ({})", format_sweep_axis(plane_normal)),
            format!("-normal ({})", format_sweep_axis(-plane_normal)),
        )
    };
    format!(
        "{base_msg} (hint: cut advances along {cut_dir}, while stock was found along {opp_dir}; sketch on the opposite entry plane or flip the frame normal)"
    )
}

fn can_continue_empty_after(next: Option<&Operation>, allow_empty: bool) -> bool {
    match next {
        Some(Operation::Combine { .. } | Operation::CutTool { .. }) => true,
        Some(Operation::Sweep(next)) => {
            next.support.is_none()
                && !matches!(
                    next.motion,
                    Motion::Through
                        | Motion::PlacedThrough(_)
                        | Motion::PlacedBore(_)
                        | Motion::CurvedSurfaceCut { .. }
                        | Motion::Wrap { .. }
                )
        }
        None => allow_empty,
        _ => false,
    }
}

enum DirectMeshOutcome {
    Built(Box<Brep>),
    /// Fatal semantic defect (e.g. inside-out closed component) that must not be
    /// silently flipped or masked by voxel reconstruction.
    Rejected(String),
    /// Mesh is open, non-manifold, or failed direct B-rep conversion and may try
    /// voxel reconstruction fallback.
    NeedsFallback(String),
}

fn build_component_mesh_solid(
    welded_pos: &[Vec3],
    tri_indices: &[usize],
    clean_tris: &[[usize; 3]],
    reverse_winding: bool,
) -> StepResult<Brep> {
    let mut remap: std::collections::HashMap<usize, u32> =
        std::collections::HashMap::with_capacity(tri_indices.len());
    let mut pts: Vec<Vec3> = Vec::with_capacity(tri_indices.len());
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(tri_indices.len());
    for &ti in tri_indices {
        let [a, b, c] = clean_tris[ti];
        let mut map_v = |idx: usize| -> StepResult<u32> {
            if let Some(&local) = remap.get(&idx) {
                return Ok(local);
            }
            let local = u32::try_from(pts.len())
                .map_err(|_| StepError::from("STL mesh vertex count exceeds 32-bit index limit"))?;
            pts.push(welded_pos[idx]);
            remap.insert(idx, local);
            Ok(local)
        };
        let la = map_v(a)?;
        let lb = map_v(b)?;
        let lc = map_v(c)?;
        if reverse_winding {
            tris.push([la, lc, lb]);
        } else {
            tris.push([la, lb, lc]);
        }
    }
    Ok(springrep::mesh::solid(&pts, &tris)?)
}

fn mesh_solid_direct_outcome(facets: &[[[f64; 3]; 3]]) -> DirectMeshOutcome {
    let Some(vert_count) = facets
        .len()
        .checked_mul(3)
        .filter(|&n| u32::try_from(n).is_ok())
    else {
        return DirectMeshOutcome::Rejected(
            "STL mesh vertex count exceeds 32-bit index limit".into(),
        );
    };

    // Weld vertices within springrep::tol::LINEAR using a bounded spatial hash grid
    // and drop zero-area triangles before checking 2-manifold edge pairing.
    let tol = springrep::tol::LINEAR;
    let tol2 = tol * tol;
    let cell = 2.0 * tol;
    const MAX_CELL_COORD: f64 = 1e15;

    let mut grid: std::collections::HashMap<(i64, i64, i64), Vec<usize>> =
        std::collections::HashMap::with_capacity(facets.len());
    let mut welded_pos: Vec<Vec3> = Vec::with_capacity(facets.len() / 2 + 4);

    let mut weld = |p: Vec3| -> Option<(usize, Vec3)> {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        let fx = (p.x / cell).floor();
        let fy = (p.y / cell).floor();
        let fz = (p.z / cell).floor();
        if fx.abs() > MAX_CELL_COORD || fy.abs() > MAX_CELL_COORD || fz.abs() > MAX_CELL_COORD {
            let id = welded_pos.len();
            welded_pos.push(p);
            return Some((id, p));
        }
        let cx = fx as i64;
        let cy = fy as i64;
        let cz = fz as i64;
        let mut best: Option<(f64, usize)> = None;
        for dx in -1_i64..=1 {
            for dy in -1_i64..=1 {
                for dz in -1_i64..=1 {
                    let (Some(nx), Some(ny), Some(nz)) =
                        (cx.checked_add(dx), cy.checked_add(dy), cz.checked_add(dz))
                    else {
                        continue;
                    };
                    if let Some(bucket) = grid.get(&(nx, ny, nz)) {
                        for &cand in bucket {
                            let d = welded_pos[cand] - p;
                            let d2 = d.dot(d);
                            if d2 <= tol2 && best.is_none_or(|(bd2, _)| d2 < bd2) {
                                best = Some((d2, cand));
                            }
                        }
                    }
                }
            }
        }
        if let Some((_, cand)) = best {
            return Some((cand, welded_pos[cand]));
        }
        let id = welded_pos.len();
        welded_pos.push(p);
        grid.entry((cx, cy, cz)).or_default().push(id);
        Some((id, p))
    };

    let mut clean_tris: Vec<[usize; 3]> = Vec::with_capacity(facets.len());
    for facet in facets {
        let (Some((a, pa)), Some((b, pb)), Some((c, pc))) = (
            weld(vector(facet[0])),
            weld(vector(facet[1])),
            weld(vector(facet[2])),
        ) else {
            return DirectMeshOutcome::Rejected("STL mesh contains non-finite coordinates".into());
        };
        if a == b || b == c || c == a {
            continue;
        }
        let area2 = (pb - pa).cross(pc - pa).norm();
        if !area2.is_finite() || area2 <= 1e-18 {
            continue;
        }
        clean_tris.push([a, b, c]);
    }
    if clean_tris.len() < 4 {
        return DirectMeshOutcome::NeedsFallback(
            "STL mesh has fewer than 4 non-degenerate triangles".into(),
        );
    }

    let components = match mesh_components(welded_pos.len(), &clean_tris) {
        Ok(components) => components,
        Err(message) => return DirectMeshOutcome::NeedsFallback(message),
    };
    // Fast path: single closed oriented 2-manifold sheet.
    if components.len() == 1 {
        let (vol, _, _) = mesh_component_stats(&welded_pos, &clean_tris, &components[0]);
        if vol < -1e-12 {
            return DirectMeshOutcome::Rejected("STL mesh component is turned inside out".into());
        }
        if vol <= 1e-12 {
            return DirectMeshOutcome::Rejected("STL mesh component has near-zero volume".into());
        }
        let mut points = Vec::with_capacity(vert_count);
        let mut triangles = Vec::with_capacity(facets.len());
        for (i, facet) in facets.iter().enumerate() {
            let base = (i * 3) as u32;
            points.push(vector(facet[0]));
            points.push(vector(facet[1]));
            points.push(vector(facet[2]));
            triangles.push([base, base + 1, base + 2]);
        }
        return match springrep::mesh::solid(&points, &triangles) {
            Ok(b) => DirectMeshOutcome::Built(Box::new(b)),
            Err(e) => DirectMeshOutcome::NeedsFallback(e.to_string()),
        };
    }

    build_mesh_components(&welded_pos, &clean_tris, components, false)
}

// A closed indexed surface consists of edge-connected, consistently oriented
// sheets. A disconnected fan at a vertex is not a manifold surface. The raw
// STL converter supplies its welded indices; sampled surfaces supply their
// existing indices directly.
fn mesh_components(
    vertex_count: usize,
    clean_tris: &[[usize; 3]],
) -> std::result::Result<Vec<Vec<usize>>, String> {
    #[derive(Clone, Copy)]
    struct EdgeSlot {
        t0: usize,
        fwd0: bool,
        t1: usize,
        fwd1: bool,
        over: bool,
    }

    let mut edge_map: std::collections::HashMap<(usize, usize), EdgeSlot> =
        std::collections::HashMap::with_capacity(clean_tris.len() * 3 / 2 + 8);
    for (ti, &[a, b, c]) in clean_tris.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let (key, fwd) = if u < v {
                ((u, v), true)
            } else {
                ((v, u), false)
            };
            edge_map
                .entry(key)
                .and_modify(|slot| {
                    if slot.t1 == usize::MAX {
                        slot.t1 = ti;
                        slot.fwd1 = fwd;
                    } else {
                        slot.over = true;
                    }
                })
                .or_insert(EdgeSlot {
                    t0: ti,
                    fwd0: fwd,
                    t1: usize::MAX,
                    fwd1: false,
                    over: false,
                });
        }
    }

    let mut open_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    let mut inconsistent_edges = 0usize;
    for slot in edge_map.values() {
        if slot.over {
            non_manifold_edges += 1;
        } else if slot.t1 == usize::MAX {
            open_edges += 1;
        } else if slot.fwd0 == slot.fwd1 {
            inconsistent_edges += 1;
        }
    }
    if open_edges > 0 || non_manifold_edges > 0 || inconsistent_edges > 0 {
        return Err(format!(
            "STL mesh is not a closed oriented 2-manifold ({open_edges} open edge(s), {non_manifold_edges} non-manifold edge(s), {inconsistent_edges} inconsistently oriented edge(s))"
        ));
    }

    // Verify each welded vertex has a single connected 1-ring triangle fan so
    // vertex-pinched shells (sharing a vertex but zero edges) are not silently split
    // into separate solids that hide `non_manifold_mesh_vertices`.
    let mut vert_deg = vec![0usize; vertex_count];
    let mut seed_tri = vec![usize::MAX; vertex_count];
    for (ti, &[a, b, c]) in clean_tris.iter().enumerate() {
        for v in [a, b, c] {
            vert_deg[v] += 1;
            if seed_tri[v] == usize::MAX {
                seed_tri[v] = ti;
            }
        }
    }
    let mut non_manifold_verts = 0usize;
    for (v, &deg) in vert_deg.iter().enumerate() {
        if deg == 0 {
            continue;
        }
        let seed = seed_tri[v];
        let mut cur = seed;
        let mut steps = 0usize;
        while steps < deg {
            let [a, b, c] = clean_tris[cur];
            let next_v = if a == v {
                b
            } else if b == v {
                c
            } else {
                a
            };
            let key = if v < next_v { (v, next_v) } else { (next_v, v) };
            let Some(slot) = edge_map.get(&key) else {
                break;
            };
            cur = if slot.t0 == cur { slot.t1 } else { slot.t0 };
            steps += 1;
            if cur == seed {
                break;
            }
        }
        if cur != seed || steps != deg {
            non_manifold_verts += 1;
        }
    }
    if non_manifold_verts > 0 {
        return Err(format!(
            "STL mesh has {non_manifold_verts} non-manifold vertex/vertices with >1 disconnected triangle fan"
        ));
    }

    // Partition triangles into connected 2-manifold components across 2-use opposite-direction edges.
    let mut comp_of = vec![usize::MAX; clean_tris.len()];
    let mut components: Vec<Vec<usize>> = Vec::new();
    let mut queue = std::collections::VecDeque::new();
    for start in 0..clean_tris.len() {
        if comp_of[start] != usize::MAX {
            continue;
        }
        let cid = components.len();
        comp_of[start] = cid;
        queue.push_back(start);
        let mut tris = Vec::new();
        while let Some(ti) = queue.pop_front() {
            tris.push(ti);
            let [a, b, c] = clean_tris[ti];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let key = if u < v { (u, v) } else { (v, u) };
                if let Some(slot) = edge_map.get(&key) {
                    let nb = if slot.t0 == ti { slot.t1 } else { slot.t0 };
                    if nb != usize::MAX && comp_of[nb] == usize::MAX {
                        comp_of[nb] = cid;
                        queue.push_back(nb);
                    }
                }
            }
        }
        components.push(tris);
    }

    Ok(components)
}

fn mesh_component_stats(
    welded_pos: &[Vec3],
    clean_tris: &[[usize; 3]],
    tris: &[usize],
) -> (f64, Vec3, Vec3) {
    let p_ref = welded_pos[clean_tris[tris[0]][0]];
    let mut vol6 = 0.0_f64;
    let mut bmin = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut bmax = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &ti in tris {
        let [a, b, c] = clean_tris[ti];
        let pa = welded_pos[a];
        let pb = welded_pos[b];
        let pc = welded_pos[c];
        for p in [pa, pb, pc] {
            bmin = Vec3::new(bmin.x.min(p.x), bmin.y.min(p.y), bmin.z.min(p.z));
            bmax = Vec3::new(bmax.x.max(p.x), bmax.y.max(p.y), bmax.z.max(p.z));
        }
        vol6 += (pa - p_ref).dot((pb - p_ref).cross(pc - p_ref));
    }
    (vol6 / 6.0, bmin, bmax)
}

// Preserve the established raw STL recovery and volume tolerance. For a
// compiler-generated sampled surface, a cavity must attach as a distinct
// enclosed shell and retain its signed volume.
fn build_mesh_components(
    welded_pos: &[Vec3],
    clean_tris: &[[usize; 3]],
    components: Vec<Vec<usize>>,
    sampled: bool,
) -> DirectMeshOutcome {
    // Multi-component path: separate exterior solids (V > 0) and interior void cavities (V < 0).
    struct CompInfo {
        tris: Vec<usize>,
        vol: f64,
        bmin: Vec3,
        bmax: Vec3,
    }
    let mut outers: Vec<CompInfo> = Vec::new();
    let mut voids: Vec<CompInfo> = Vec::new();
    for tris in components {
        let (vol, bmin, bmax) = mesh_component_stats(welded_pos, clean_tris, &tris);
        if if sampled {
            !vol.is_finite() || vol == 0.
        } else {
            vol.abs() <= 1e-12
        } {
            return DirectMeshOutcome::Rejected("STL mesh component has near-zero volume".into());
        }
        let info = CompInfo {
            tris,
            vol,
            bmin,
            bmax,
        };
        if vol > 0.0 {
            outers.push(info);
        } else {
            voids.push(info);
        }
    }
    if outers.is_empty() {
        return DirectMeshOutcome::Rejected("STL mesh component is turned inside out".into());
    }

    let outer_count = outers.len();
    let void_count = voids.len();
    let signed_volume = outers.iter().chain(&voids).map(|c| c.vol).sum::<f64>();
    let absolute_volume = outers
        .iter()
        .chain(&voids)
        .map(|c| c.vol.abs())
        .sum::<f64>();
    // Sort exteriors smallest-volume first so each void attaches to its tightest enclosing body.
    outers.sort_by(|a, b| a.vol.total_cmp(&b.vol));

    struct BuiltOuter {
        brep: Brep,
        bmin: Vec3,
        bmax: Vec3,
        vol: f64,
    }
    let mut built_outers: Vec<BuiltOuter> = Vec::with_capacity(outers.len());
    for outer in &outers {
        match build_component_mesh_solid(welded_pos, &outer.tris, clean_tris, false) {
            Ok(brep) => built_outers.push(BuiltOuter {
                brep,
                bmin: outer.bmin,
                bmax: outer.bmax,
                vol: outer.vol,
            }),
            Err(e) => return DirectMeshOutcome::NeedsFallback(e.to_string()),
        }
    }

    let aabb_encloses = |outer_min: Vec3, outer_max: Vec3, inner_min: Vec3, inner_max: Vec3| {
        const EPS: f64 = 1e-5;
        outer_min.x - EPS <= inner_min.x
            && outer_min.y - EPS <= inner_min.y
            && outer_min.z - EPS <= inner_min.z
            && outer_max.x + EPS >= inner_max.x
            && outer_max.y + EPS >= inner_max.y
            && outer_max.z + EPS >= inner_max.z
    };

    for void_comp in &voids {
        let void_abs_vol = void_comp.vol.abs();
        let void_brep =
            match build_component_mesh_solid(welded_pos, &void_comp.tris, clean_tris, true) {
                Ok(b) => b,
                Err(e) => return DirectMeshOutcome::NeedsFallback(e.to_string()),
            };
        let mut attached = false;
        let mut bool_err: Option<String> = None;
        for outer in &mut built_outers {
            if outer.vol <= void_abs_vol
                || !aabb_encloses(outer.bmin, outer.bmax, void_comp.bmin, void_comp.bmax)
            {
                continue;
            }
            let vol_before = measure::volume(&outer.brep);
            match springrep::boolean::difference(&outer.brep, &void_brep) {
                Ok(diff) => {
                    let vol_after = measure::volume(&diff);
                    let removed = vol_before - vol_after;
                    let valid = if sampled {
                        let before = crate::audit::topology_of(&outer.brep);
                        let after = crate::audit::topology_of(&diff);
                        let tolerance = 1e-8 * void_abs_vol + 128. * f64::EPSILON * vol_before;
                        (removed - void_abs_vol).abs() <= tolerance
                            && after.solids == before.solids
                            && after.shells == before.shells + 1
                            && after.voids == before.voids + 1
                    } else {
                        (removed - void_abs_vol).abs() <= 1e-2 * void_abs_vol.max(1e-3)
                    };
                    if valid {
                        outer.brep = diff;
                        outer.vol = vol_after;
                        attached = true;
                        break;
                    }
                }
                Err(e) => {
                    bool_err = Some(e.to_string());
                }
            }
        }
        if !attached {
            if let Some(err) = bool_err {
                return DirectMeshOutcome::NeedsFallback(format!(
                    "failed to subtract interior void cavity from STL solid: {err}"
                ));
            }
            return DirectMeshOutcome::Rejected("STL mesh component is turned inside out".into());
        }
    }

    let mut iter = built_outers.into_iter();
    let mut combined = iter.next().unwrap().brep;
    for outer in iter {
        combined.append(&outer.brep);
    }
    let issues = springrep::check::check(&combined);
    if !issues.is_empty() {
        return DirectMeshOutcome::NeedsFallback(format!(
            "STL solid failed B-rep validation: {}",
            issues[0]
        ));
    }
    if sampled {
        let topology = crate::audit::topology_of(&combined);
        if topology.solids != outer_count
            || topology.voids != void_count
            || topology.shells != outer_count + void_count
            || (measure::volume(&combined) - signed_volume).abs() > 1e-8 * absolute_volume
        {
            return DirectMeshOutcome::Rejected(
                "sampled mesh lost a material or void shell".into(),
            );
        }
    }
    DirectMeshOutcome::Built(Box::new(combined))
}

// The original whole-mesh builder welds coincident coordinates at LINEAR.
// Distinct component indices must not conceal a physical point pinch when
// those sheets are now constructed in separate B-reps.
fn sampled_components_touch(
    points: &[Vec3],
    triangles: &[[usize; 3]],
    components: &[Vec<usize>],
) -> bool {
    use std::collections::HashMap;
    let mut owners = vec![usize::MAX; points.len()];
    for (owner, component) in components.iter().enumerate() {
        for &face in component {
            for index in triangles[face] {
                owners[index] = owner;
            }
        }
    }
    let tolerance = springrep::tol::LINEAR;
    let cell = |value: f64| (value / tolerance).floor() as i64;
    let mut cells = HashMap::<[i64; 3], Vec<usize>>::new();
    for (index, (&point, &owner)) in points.iter().zip(&owners).enumerate() {
        if owner == usize::MAX {
            continue;
        }
        let key = [cell(point.x), cell(point.y), cell(point.z)];
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let (Some(x), Some(y), Some(z)) = (
                        key[0].checked_add(dx),
                        key[1].checked_add(dy),
                        key[2].checked_add(dz),
                    ) else {
                        continue;
                    };
                    if cells.get(&[x, y, z]).is_some_and(|indices| {
                        indices.iter().any(|&other| {
                            owners[other] != owner && (point - points[other]).norm() <= tolerance
                        })
                    }) {
                        return true;
                    }
                }
            }
        }
        cells.entry(key).or_default().push(index);
    }
    false
}

fn sampled_mesh_solid(points: &[Vec3], triangles: &[[u32; 3]]) -> StepResult<Brep> {
    let indexed: Vec<_> = triangles.iter().map(|t| t.map(|i| i as usize)).collect();
    if indexed.is_empty() {
        return Err("sampled sculpt mesh has no boundary triangles".into());
    }
    let mut components = mesh_components(points.len(), &indexed).map_err(|message| {
        StepError::from(format!(
            "unresolved sampled boundary at this sampling detail: {}",
            message.replace("STL mesh", "sampled sculpt mesh")
        ))
    })?;
    if components.len() == 1 {
        // Preserve the original indexed single-shell conversion.
        return Ok(springrep::mesh::solid(points, triangles)?);
    }
    if sampled_components_touch(points, &indexed, &components) {
        return Err(
            "unresolved contact between sampled boundary sheets at this sampling detail".into(),
        );
    }
    // Preserve face order within each sampled component rather than using
    // breadth-first traversal order.
    for component in &mut components {
        component.sort_unstable();
    }
    match build_mesh_components(points, &indexed, components, true) {
        DirectMeshOutcome::Built(brep) => Ok(*brep),
        DirectMeshOutcome::Rejected(message) | DirectMeshOutcome::NeedsFallback(message) => {
            Err(message.replace("STL", "sampled sculpt mesh").into())
        }
    }
}

fn mesh_solid_direct(facets: &[[[f64; 3]; 3]]) -> StepResult<Brep> {
    match mesh_solid_direct_outcome(facets) {
        DirectMeshOutcome::Built(b) => Ok(*b),
        DirectMeshOutcome::Rejected(msg) | DirectMeshOutcome::NeedsFallback(msg) => Err(msg.into()),
    }
}

pub(crate) fn mesh_brep_direct_only(facets: &[[[f64; 3]; 3]]) -> std::result::Result<Brep, String> {
    match mesh_solid_direct_outcome(facets) {
        DirectMeshOutcome::Built(brep) => Ok(*brep),
        DirectMeshOutcome::Rejected(msg) | DirectMeshOutcome::NeedsFallback(msg) => Err(msg),
    }
}

pub(crate) fn mesh_brep_from_facets(
    facets: &[[[f64; 3]; 3]],
) -> crate::Result<(Brep, Vec<String>, Vec<crate::AuditWarning>)> {
    match mesh_solid_direct_outcome(facets) {
        DirectMeshOutcome::Built(brep) => Ok((*brep, Vec::new(), Vec::new())),
        DirectMeshOutcome::Rejected(msg) => Err(Error::model(msg)),
        DirectMeshOutcome::NeedsFallback(direct_err) => {
            let brep = sculpt::reconstruct_mesh(facets).map_err(|reconstruct_err| {
                Error::model(format!(
                    "failed to build solid from STL mesh: {direct_err}; voxel reconstruction fallback also failed: {reconstruct_err}"
                ))
            })?;
            let raw_defects = crate::audit::analyze_raw_facets_warnings(facets, Some(&direct_err));
            Ok((
                brep,
                vec![format!(
                    "STL mesh was reconstructed via voxel fallback after direct B-rep conversion failed ({direct_err})"
                )],
                raw_defects,
            ))
        }
    }
}

pub(crate) fn build_located_with_cache_opt(
    m: &Model,
    version: crate::LanguageVersion,
    mut incremental: Option<&mut crate::cache::IncrementalCache>,
    allow_empty: bool,
    siblings: Option<&support::SiblingSolids>,
) -> Result<BuildOutput, BuildError> {
    use crate::cache::CheckpointScope;
    let first_err = |e: StepError| BuildError {
        op_index: None,
        error: e.into_error(),
    };
    let mut prebuilt_mesh: Option<Brep> = None;
    let needs_mesh_sample = if let Motion::Mesh(facets) = &m.first.motion {
        match mesh_solid_direct_outcome(facets) {
            DirectMeshOutcome::Built(b) => {
                prebuilt_mesh = Some(*b);
                false
            }
            DirectMeshOutcome::Rejected(msg) => {
                return Err(BuildError {
                    op_index: None,
                    error: Error::model(msg),
                });
            }
            DirectMeshOutcome::NeedsFallback(_) => true,
        }
    } else {
        false
    };
    if matches!(m.first.motion, Motion::Limbs(..)) || needs_mesh_sample {
        if let Some(inc) = incremental.as_deref_mut() {
            inc.record_fallback_fresh();
            inc.record_executed(1 + m.following.len());
        }
        return sculpt::sample(m)
            .map(|b| (b, None, 0, CheckpointScope::Any, Vec::new()))
            .map_err(first_err);
    }
    if matches!(m.first.motion, Motion::Sculpt { .. }) {
        if let Some(inc) = incremental.as_deref_mut() {
            inc.record_fallback_fresh();
            inc.record_executed(1 + m.following.len());
        }
        return sculpt::build(m)
            .map(|b| (b, None, 0, CheckpointScope::Any, Vec::new()))
            .map_err(first_err);
    }
    let cacheable_stock = !matches!(m.first.motion, Motion::Mesh(_));
    let hashes = if cacheable_stock && incremental.is_some() {
        crate::cache::prefix_hashes(version, &m.first, &m.hole, &m.following)
    } else {
        Vec::new()
    };
    // Only retain operands explicitly referenced by subsequent solid expressions.
    let needed: BTreeSet<&str> = m
        .following
        .iter()
        .flat_map(|op| match op {
            Operation::Pattern { inputs, .. } | Operation::Mirror { inputs, .. } => {
                inputs.iter().map(String::as_str).collect()
            }
            Operation::Combine { left, right, .. } => vec![left.as_str(), right.as_str()],
            _ => vec![],
        })
        .collect();

    let (
        mut solid,
        mut named,
        mut feature_kinds,
        start_index,
        cached_topo,
        reused_steps,
        mut last_scope,
        mut op_warnings,
    ) = if cacheable_stock
        && let Some(inc) = incremental.as_deref_mut()
        && let Some(hit) = inc.lookup_longest(m, version, &hashes, &needed)
    {
        let topo = if hit.prefix_len == m.following.len() {
            hit.topology
        } else {
            None
        };
        let reused = if hit.from_prior_compile {
            1 + hit.prefix_len
        } else {
            0
        };
        (
            hit.solid,
            hit.named,
            hit.feature_kinds,
            hit.prefix_len,
            topo,
            reused,
            hit.scope,
            hit.warnings,
        )
    } else {
        if !cacheable_stock && let Some(inc) = incremental.as_deref_mut() {
            inc.record_fallback_fresh();
        }
        if let Some(inc) = incremental.as_deref_mut() {
            inc.record_executed(1);
        }
        let mut first_raw_warnings = Vec::new();
        let solid = match prebuilt_mesh.take() {
            Some(b) => b,
            None => sweep_with_warnings(
                &m.first,
                m.hole.as_ref(),
                None,
                siblings,
                &mut first_raw_warnings,
            )
            .map_err(first_err)?,
        };
        let initial_warnings: Vec<(Option<usize>, String)> = first_raw_warnings
            .into_iter()
            .map(|msg| (None, msg))
            .collect();
        if solid.solid_ids().next().is_none()
            && !can_continue_empty_after(m.following.first(), allow_empty)
        {
            return Err(first_err(
                format!("{}: boolean removed all material", m.first.feature).into(),
            ));
        }
        let mut named: BTreeMap<String, Brep> = BTreeMap::new();
        let feature_kinds: BTreeMap<String, Boolean> = BTreeMap::new();
        if needed.contains(m.first.feature.as_str()) {
            named.insert(m.first.feature.clone(), solid.clone());
        }
        if cacheable_stock && let Some(inc) = incremental.as_deref_mut() {
            inc.store(
                version,
                m,
                0,
                hashes[0],
                &solid,
                &named,
                &feature_kinds,
                None,
                &initial_warnings,
                CheckpointScope::Any,
            );
        }
        (
            solid,
            named,
            feature_kinds,
            0,
            None,
            0,
            CheckpointScope::Any,
            initial_warnings,
        )
    };

    let mut op_index = start_index;
    let mut prev_solid: Option<Brep> = None;
    let mut skip_cut_batch_until = 0usize;
    while op_index < m.following.len() {
        // When not populating per-op incremental checkpoints, batch consecutive
        // independent pairwise-apart pure-Cut or pure-Add sweeps into one boolean.
        if incremental.is_none()
            && solid.solid_ids().next().is_some()
            && let Operation::Sweep(first_sweep) = &m.following[op_index]
            && matches!(first_sweep.op, Boolean::Cut | Boolean::Add)
            && is_batchable_sweep(first_sweep, first_sweep.op, &needed)
            && !(op_index == 0 && ellipse::is_near_parallel_recess(m, first_sweep))
            && !(first_sweep.op == Boolean::Cut && has_spline_wall(&solid))
        {
            let batch_op = first_sweep.op;
            let mut run_end = op_index + 1;
            while run_end < m.following.len() {
                if let Operation::Sweep(next_sweep) = &m.following[run_end]
                    && is_batchable_sweep(next_sweep, batch_op, &needed)
                {
                    run_end += 1;
                } else {
                    break;
                }
            }
            if run_end - op_index >= 2 {
                // Greedily collect the longest prefix of pairwise-apart tools so
                // operation order and face-name ownership remain invariant.
                let mut tools: Vec<Brep> = Vec::with_capacity(run_end - op_index);
                let mut tool_warnings: Vec<Vec<String>> = Vec::with_capacity(run_end - op_index);
                let mut tool_boxes: Vec<springrep::math::Aabb> =
                    Vec::with_capacity(run_end - op_index);
                let mut tool_tols: Vec<f64> = Vec::with_capacity(run_end - op_index);
                for op in &m.following[op_index..run_end] {
                    let Operation::Sweep(f) = op else {
                        unreachable!()
                    };
                    let mut tw = Vec::new();
                    let Ok(tool) = sweep_with_warnings(f, None, Some(&solid), siblings, &mut tw)
                    else {
                        break;
                    };
                    if tool.solid_ids().next().is_none()
                        || (batch_op == Boolean::Cut && has_spline_wall(&tool))
                    {
                        break;
                    }
                    let bb = hull_bbox(&tool);
                    let tol = max_entity_tol(&tool);
                    let overlaps_prev =
                        tool_boxes
                            .iter()
                            .zip(&tool_tols)
                            .any(|(prev_bb, &prev_tol)| {
                                let margin = 2.0 * (tol + prev_tol) + 1e-3;
                                aabb_intersects(prev_bb, &bb, margin)
                            });
                    if overlaps_prev {
                        break;
                    }
                    tools.push(tool);
                    tool_warnings.push(tw);
                    tool_boxes.push(bb);
                    tool_tols.push(tol);
                }
                if tools.len() >= 2 {
                    let batched_result = match batch_op {
                        Boolean::Cut => {
                            let refs: Vec<&Brep> = tools.iter().collect();
                            try_difference_all(&solid, &refs)
                        }
                        Boolean::Add => {
                            // `tools` are already verified pairwise apart beyond snap reach;
                            // gather them once and unite with `solid` via `boolean_result` so
                            // `snap::snapped` and touching-union recovery still apply to `solid`.
                            let mut gathered = Brep::new();
                            for tool in &tools {
                                gathered.append(tool);
                            }
                            boolean_result(&solid, &gathered, Boolean::Add)
                                .ok()
                                .filter(|out| {
                                    out.solid_ids().next().is_some() && !cavity::has_slit(out)
                                })
                        }
                        Boolean::Intersect => None,
                    };
                    if let Some(next) = batched_result {
                        for (k, tw) in tool_warnings.into_iter().enumerate() {
                            for msg in tw {
                                op_warnings.push((Some(op_index + k), msg));
                            }
                        }
                        if batch_op == Boolean::Cut {
                            for (k, tool) in tools.iter().enumerate() {
                                if let Operation::Sweep(f) = &m.following[op_index + k]
                                    && cut_missed_stock(&solid, tool, &next, &f.feature)
                                {
                                    op_warnings.push((
                                        Some(op_index + k),
                                        format_missed_cut_warning(
                                            &solid,
                                            f,
                                            siblings,
                                            &m.first.feature,
                                        ),
                                    ));
                                }
                            }
                        }
                        solid = next;
                        prev_solid = None;
                        last_scope = CheckpointScope::Any;
                        op_index += tools.len();
                        continue;
                    }
                }
            }
        }
        // Batch consecutive independent pairwise-apart imported cuts (`cut(import: ...)`).
        if incremental.is_none()
            && op_index >= skip_cut_batch_until
            && solid.solid_ids().next().is_some()
            && !has_spline_wall(&solid)
            && let Operation::CutTool {
                name,
                op: Boolean::Cut,
                ..
            } = &m.following[op_index]
            && !needed.contains(name.as_str())
        {
            let mut run_end = op_index + 1;
            while run_end < m.following.len() {
                if let Operation::CutTool {
                    name,
                    op: Boolean::Cut,
                    ..
                } = &m.following[run_end]
                    && !needed.contains(name.as_str())
                {
                    run_end += 1;
                } else {
                    break;
                }
            }
            // Leave the final cut unbatched if immediately followed by a fillet so `prev_solid`
            // remains available for `reseamed_drill`.
            if matches!(
                m.following.get(run_end),
                Some(Operation::EdgeFinish {
                    fillet: true,
                    along: None,
                    ..
                })
            ) && run_end > op_index
            {
                run_end -= 1;
            }
            if run_end - op_index >= 2 {
                let mut tools: Vec<Brep> = Vec::with_capacity(run_end - op_index);
                let mut tool_warnings: Vec<Vec<String>> = Vec::with_capacity(run_end - op_index);
                let mut tool_boxes: Vec<springrep::math::Aabb> =
                    Vec::with_capacity(run_end - op_index);
                let mut tool_tols: Vec<f64> = Vec::with_capacity(run_end - op_index);
                for op in &m.following[op_index..run_end] {
                    let Operation::CutTool {
                        name, tool, pose, ..
                    } = op
                    else {
                        unreachable!()
                    };
                    let mut tw = Vec::new();
                    let Ok(mut built) =
                        imported_with_warnings(tool, name, siblings, pose.is_some(), &mut tw)
                    else {
                        break;
                    };
                    if let Some(f) = pose
                        && attach(&mut built, f).is_err()
                    {
                        break;
                    }
                    if built.solid_ids().next().is_none() || has_spline_wall(&built) {
                        break;
                    }
                    let bb = hull_bbox(&built);
                    let tol = max_entity_tol(&built);
                    let overlaps_prev =
                        tool_boxes
                            .iter()
                            .zip(&tool_tols)
                            .any(|(prev_bb, &prev_tol)| {
                                let margin = 2.0 * (tol + prev_tol) + 1e-3;
                                aabb_intersects(prev_bb, &bb, margin)
                            });
                    if overlaps_prev {
                        break;
                    }
                    tools.push(built);
                    tool_warnings.push(tw);
                    tool_boxes.push(bb);
                    tool_tols.push(tol);
                }
                if tools.len() >= 2 {
                    let refs: Vec<&Brep> = tools.iter().collect();
                    if let Some(next) = try_difference_all(&solid, &refs) {
                        for (k, tw) in tool_warnings.into_iter().enumerate() {
                            for msg in tw {
                                op_warnings.push((Some(op_index + k), msg));
                            }
                        }
                        solid = next;
                        prev_solid = None;
                        last_scope = CheckpointScope::Any;
                        op_index += tools.len();
                        continue;
                    }
                    skip_cut_batch_until = op_index + tools.len();
                }
            }
        }
        let op = &m.following[op_index];
        let saved_before_op = if matches!(
            m.following.get(op_index + 1),
            Some(Operation::EdgeFinish {
                fillet: true,
                along: None,
                ..
            })
        ) && (matches!(
            op,
            Operation::Sweep(f)
                if f.op == Boolean::Cut
                    && matches!(
                        f.motion,
                        Motion::Tube {
                            bore: None,
                            spline: false,
                            ..
                        }
                    )
        ) || matches!(
            op,
            Operation::CutTool {
                op: Boolean::Cut,
                pose: None,
                ..
            }
        )) {
            Some(solid.clone())
        } else {
            None
        };
        if let Some(inc) = incremental.as_deref_mut() {
            inc.record_executed(1);
        }
        // A named expression supplies both operands. An independent sweep
        // can also follow an empty set. Never export it or use it as support.
        let can_continue_empty =
            can_continue_empty_after(m.following.get(op_index + 1), allow_empty);
        let mut scope = CheckpointScope::Any;
        let is_non_terminal = op_index + 1 < m.following.len();
        let prev_name = if op_index == 0 {
            m.first.feature.as_str()
        } else {
            m.following[op_index - 1].feature_name()
        };
        let current_body = prev_name.split('#').next().unwrap_or(prev_name);
        solid = (|| -> StepResult<Brep> {
            let next = match op {
            Operation::DraftFaces {
                name,
                faces,
                radians,
                neutral,
            } => {
                let ids = select::resolve_unique_faces(&solid, name, faces, current_body)?;
                let frame = Frame::new(
                    vector(neutral.origin),
                    vector(neutral.z),
                    vector(neutral.x),
                )?;
                let out = springrep::edit::draft(&solid, &ids, &frame, *radians)?;
                if out.solid_ids().count() != solid.solid_ids().count()
                    || !springrep::check::check(&out).is_empty()
                {
                    return Err("invalid drafted solid".into());
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::OffsetFaces { name, faces, by } => {
                let ids = select::resolve_unique_faces(&solid, name, faces, current_body)?;
                let out = if *by == 0.0 {
                    solid.clone()
                } else {
                    let map: std::collections::HashMap<_, _> =
                        ids.into_iter().map(|id| (id, *by)).collect();
                    let out = offset_faces_bounded(&solid, &map, name)?;
                    if out.solid_ids().count() < solid.solid_ids().count()
                        || !springrep::check::check(&out).is_empty()
                    {
                        return Err(format!("{name}: invalid offset solid").into());
                    }
                    out
                };
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::MoveFaces { name, faces, by } => {
                let ids = select::resolve_unique_faces(&solid, name, faces, current_body)?;
                let out = if *by == [0.0, 0.0, 0.0] {
                    solid.clone()
                } else {
                    let motion = springrep::math::Transform::rigid(
                        [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
                        vector(*by),
                    )?;
                    let out = springrep::edit::move_faces_by(&solid, &ids, &motion)?;
                    if out.solid_ids().count() < solid.solid_ids().count()
                        || !springrep::check::check(&out).is_empty()
                    {
                        return Err(format!("{name}: invalid moved solid").into());
                    }
                    out
                };
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::DeleteFaces { name, faces } => {
                let ids = select::resolve_unique_faces(&solid, name, faces, current_body)?;
                let out = springrep::edit::delete_faces(&solid, &ids)?;
                if out.solid_ids().count() != solid.solid_ids().count()
                    || !springrep::check::check(&out).is_empty()
                {
                    return Err(format!("{name}: invalid solid after deleting faces").into());
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::Thread {
                name,
                target,
                from,
                pitch,
                left,
                depth,
                angle_rad,
                root,
                turns,
                starts,
            } => {
                let out = thread::apply_thread(
                    &solid,
                    name,
                    target,
                    from.as_ref(),
                    *pitch,
                    *left,
                    *depth,
                    *angle_rad,
                    *root,
                    *turns,
                    *starts,
                    current_body,
                )?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::VariableFillet {
                name,
                edges,
                radii,
                points,
            } => {
                let mut selected = vec![];
                let mut seen = BTreeSet::new();
                let mut pending_warnings = Vec::new();
                for set in edges {
                    selected.extend(
                        select::resolve_with_warnings(&solid, name, set, &mut pending_warnings)?
                            .into_iter()
                            .filter(|id| seen.insert(*id)),
                    );
                }
                let [edge_id] = selected.as_slice() else {
                    return Err(format!("{name}: variable fillet requires one edge").into());
                };
                if radii.len() != points.len() || radii.len() < 2 {
                    return Err(format!("{name}: variable fillet requires matching stations").into());
                }
                let out = if radii.len() == 2 {
                    let p0 = vector(points[0]);
                    let p1 = vector(points[1]);
                    if p0.dist(p1) <= springrep::tol::LINEAR {
                        return Err(
                            format!("{name}: variable fillet endpoints must be distinct").into(),
                        );
                    }
                    let edge = solid.edge(*edge_id);
                    let matched_from = if edge.start != edge.end {
                        let a = solid.vertex(edge.start).point;
                        let b = solid.vertex(edge.end).point;
                        if p0.dist(a) <= springrep::tol::LINEAR
                            && p1.dist(b) <= springrep::tol::LINEAR
                        {
                            Some(a)
                        } else if p0.dist(b) <= springrep::tol::LINEAR
                            && p1.dist(a) <= springrep::tol::LINEAR
                        {
                            Some(b)
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    if let Some(from_pt) = matched_from {
                        match springrep::blend::fillet_variable_section(
                            &solid, *edge_id, from_pt, radii[0], radii[1], name,
                        ) {
                            Ok(out) => out,
                            Err(springrep::Error::Unsupported(_)) => {
                                springrep::blend::fillet_variable(
                                    &solid, *edge_id, from_pt, radii[0], radii[1], name,
                                )?
                            }
                            Err(err) => return Err(err.into()),
                        }
                    } else {
                        let stations = [(p0, radii[0]), (p1, radii[1])];
                        springrep::blend::fillet_with(
                            &solid,
                            springrep::blend::Edges::Ids(&[*edge_id]),
                            springrep::blend::Radius::Piecewise {
                                stations: &stations,
                            },
                            &springrep::blend::FilletOptions::default(),
                            name,
                        )?
                    }
                } else {
                    let stations: Vec<_> = points
                        .iter()
                        .zip(radii.iter())
                        .map(|(&p, &r)| (vector(p), r))
                        .collect();
                    springrep::blend::fillet_with(
                        &solid,
                        springrep::blend::Edges::Ids(&[*edge_id]),
                        springrep::blend::Radius::Piecewise {
                            stations: &stations,
                        },
                        &springrep::blend::FilletOptions::default(),
                        name,
                    )?
                };
                if out.solid_ids().next().is_none() || !springrep::check::check(&out).is_empty() {
                    return Err(format!("{name}: invalid variable fillet solid").into());
                }
                for msg in pending_warnings {
                    op_warnings.push((Some(op_index), msg));
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::FullRound {
                name,
                sides,
                middle,
            } => {
                let ids = select::resolve_unique_faces(
                    &solid,
                    name,
                    &[sides[0].clone(), sides[1].clone(), middle.clone()],
                    current_body,
                )?;
                let out = springrep::blend::full_round(&solid, ids[0], ids[2], ids[1], name)?;
                if out.solid_ids().next().is_none() || !springrep::check::check(&out).is_empty() {
                    return Err(format!("{name}: invalid full round solid").into());
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::ChamferAlong {
                name,
                edges,
                first,
                second,
                angle_rad,
                along,
            } => {
                use springrep::blend::{ChamferOptions, ChamferSize, Edges, chamfer_with};
                let mut selected = vec![];
                let mut seen = BTreeSet::new();
                let mut pending_warnings = Vec::new();
                for set in edges {
                    selected.extend(
                        select::resolve_with_warnings(&solid, name, set, &mut pending_warnings)?
                            .into_iter()
                            .filter(|id| seen.insert(*id)),
                    );
                }
                let face = select::resolve_face(&solid, name, along, current_body)?;
                let size = match (second, angle_rad) {
                    (Some(other), None) => ChamferSize::Two(*first, *other),
                    (None, Some(angle)) => ChamferSize::DistanceAngle {
                        distance: *first,
                        angle: *angle,
                    },
                    _ => return Err(format!("{name}: invalid chamfer specification").into()),
                };
                let out = chamfer_with(
                    &solid,
                    Edges::OnFace(&selected, face),
                    size,
                    &ChamferOptions::default(),
                    name,
                )?;
                if out.solid_ids().next().is_none() || !springrep::check::check(&out).is_empty() {
                    return Err(format!("{name}: invalid chamfered solid").into());
                }
                for msg in pending_warnings {
                    op_warnings.push((Some(op_index), msg));
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::DraftCaps {
                name,
                caps,
                radians,
                neutral_z,
            } => {
                let mut selected = BTreeSet::new();
                for (feature, role) in caps {
                    let mut matching = solid.face_ids().filter(|&f| {
                        solid
                            .face(f)
                            .names
                            .iter()
                            .any(|n| n.feature == *feature && n.face == *role)
                    });
                    let id = matching
                        .next()
                        .ok_or_else(|| format!("missing draft cap {feature}.{role}"))?;
                    if matching.next().is_some() || !selected.insert(id) {
                        return Err(
                            format!("ambiguous or repeated draft cap {feature}.{role}").into()
                        );
                    }
                    if !matches!(&solid.face(id).surface,Surface::Plane(p) if p.frame.z.z.abs()<=springrep::tol::ANGULAR)
                    {
                        return Err("draft requires vertical planar caps".into());
                    }
                }
                let neutral = Frame::new(Vec3::Z * *neutral_z, Vec3::Z, Vec3::X)?;
                let out = springrep::edit::draft(
                    &solid,
                    &selected.into_iter().collect::<Vec<_>>(),
                    &neutral,
                    *radians,
                )?;
                if out.solid_ids().count() != solid.solid_ids().count()
                    || !springrep::check::check(&out).is_empty()
                {
                    return Err("invalid drafted solid".into());
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::SewCut { name, rails } => {
                let cutter = sewn_tool(rails, name)?;
                let out = combine(&solid, &cutter, Boolean::Cut)?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), cutter);
                }
                out
            }
            Operation::Split {
                name,
                plane,
                at,
                positive,
            } => {
                let bb = hull_bbox(&solid);
                let size = (bb.max - bb.min).norm() + 1.;
                let [x, y, z] = plane.local(array((bb.min + bb.max) * 0.5));
                let h = size + (z - at).abs();
                let frame = Frame::new(
                    vector(plane.world([x, y], if *positive { *at } else { at - h })),
                    vector(plane.world([0., 0.], 1.)),
                    vector(plane.world([1., 0.], 0.)),
                )?;
                let tool = extrude(
                    &Profile::rect(Vec2::ZERO, size * 2., size * 2.),
                    &frame,
                    h,
                    name,
                )?;
                let result = combine(&solid, &tool, Boolean::Intersect)?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), result.clone());
                }
                result
            }
            Operation::FrameCut { name, frame } => {
                let bb = hull_bbox(&solid);
                let size = (bb.max - bb.min).norm() + 1.;
                let center = (bb.min + bb.max) * 0.5;
                let normal = vector(frame.z);
                let signed = normal.dot(center - vector(frame.origin));
                let plane_center = center - normal * signed;
                let h = size + signed.abs();
                let tool_frame = Frame::new(
                    plane_center - normal * h,
                    normal,
                    vector(frame.x),
                )?;
                let tool = extrude(
                    &Profile::rect(Vec2::ZERO, size * 2., size * 2.),
                    &tool_frame,
                    h,
                    name,
                )?;
                let result = combine(&solid, &tool, Boolean::Intersect)?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), result.clone());
                }
                result
            }
            #[cfg(not(feature = "experimental"))]
            Operation::DirectEdit { .. } | Operation::PointFinish { .. } => {
                return Err(Error::feature_disabled(crate::EXPERIMENTAL_DISABLED).into());
            }
            #[cfg(feature = "experimental")]
            Operation::DirectEdit {
                name,
                action,
                points,
                values,
            } => {
                let out = edit::apply(&solid, name, action, points, values)?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            #[cfg(feature = "experimental")]
            Operation::PointFinish {
                name,
                points,
                radius,
                fillet,
            } => {
                // Resolve against the current trimmed topology, before changing any edges.
                let mut selected = Vec::new();
                for point in points {
                    let id = select::edge(&solid, name, *point)?;
                    // An edge set may have several witnesses on the same curve.
                    // Resolve every point and preserve first occurrence order.
                    if !selected.contains(&id) {
                        selected.push(id);
                    }
                }
                let out = if *fillet {
                    springrep::blend::fillet_edges(&solid, &selected, *radius, name)
                } else {
                    springrep::blend::chamfer_edges(&solid, &selected, *radius, name)
                }?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::EdgeFinish {
                along,
                stop_at_ends,
                name,
                edges,
                radius,
                fillet,
            } => {
                // Resolve every operand against the same pre-finish topology.
                let mut selected = vec![];
                let mut seen = BTreeSet::new();
                let mut pending_warnings = Vec::new();
                for set in edges {
                    selected.extend(
                        select::resolve_with_warnings(&solid, name, set, &mut pending_warnings)?
                            .into_iter()
                            .filter(|id| seen.insert(*id)),
                    );
                }
                if *stop_at_ends {
                    select::require_stops(&solid, &seen, *fillet)?;
                }
                // A planar cap can end on two trims of one ruled parabola.
                // Keep the original selection checks and reselect on the joined wall.
                let out = if let Some((other, owner, role)) = along {
                    use springrep::blend::{ChamferSize, Edges, chamfer_with};
                    let mut faces = solid.face_ids().filter(|&id| {
                        solid
                            .face(id)
                            .names
                            .iter()
                            .any(|n| n.feature == *owner && n.face == *role)
                    });
                    let face = faces.next().ok_or("missing chamfer reference face")?;
                    if faces.next().is_some()
                        || selected.iter().any(|&edge| {
                            !solid
                                .edge_uses(edge)
                                .iter()
                                .any(|&c| solid.coedge_face(c) == face)
                        })
                    {
                        return Err(
                            "along must identify one face incident to every selected edge".into(),
                        );
                    }
                    chamfer_with(
                        &solid,
                        Edges::OnFace(&selected, face),
                        ChamferSize::Two(*radius, *other),
                        &Default::default(),
                        name,
                    )?
                } else if !*stop_at_ends
                    && pending_warnings.is_empty()
                    && let [crate::ir::EdgeSet::Near(w)] = edges.as_slice()
                    && let Ok(rebuilt) = parabola::finish(&solid, *w, *radius, name, *fillet)
                {
                    rebuilt
                } else if *fillet {
                    springrep::blend::fillet_edges(&solid, &selected, *radius, name).or_else(
                        |err| {
                            rolling::finish(&solid, &selected, *radius, name)
                                .or_else(|| {
                                    bevel::finish(m, op_index, &solid, &selected, *radius, name)
                                })
                                .or_else(|| {
                                    ridge::finish(m, op_index, &solid, &selected, *radius, name)
                                })
                                .or_else(|| {
                                    let fb = lens::finish(m, &solid, &selected, *radius, name);
                                    if matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::TerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    let fb = miter::finish(&solid, &selected, *radius, name);
                                    if is_non_terminal && matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::NonTerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| ellipse::finish(&solid, &selected, *radius, name))
                                .or_else(|| prism::finish(&solid, edges, *radius, name, true))
                                .or_else(|| {
                                    let fb = reseamed_fillet(m, edges, *radius, name);
                                    if matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::TerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    let fb = reseamed_drill(
                                        m,
                                        op_index,
                                        &named,
                                        prev_solid.as_ref(),
                                        edges,
                                        *radius,
                                        name,
                                    );
                                    if is_non_terminal && matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::NonTerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    let fb = reseamed_cylinder_union(m, op_index, &named);
                                    if is_non_terminal && matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::NonTerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    let fb = retry_meridians(m);
                                    if matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::TerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    blend_options_fallback(
                                        &solid,
                                        &selected,
                                        *radius,
                                        name,
                                        true,
                                        *stop_at_ends,
                                        &err,
                                    )
                                })
                                .or_else(|| {
                                    sequential_component_finish(
                                        &solid,
                                        &selected,
                                        *radius,
                                        name,
                                        true,
                                        *stop_at_ends,
                                        &err,
                                    )
                                })
                                .finish(err)
                        },
                    )?
                } else {
                    springrep::blend::chamfer_edges(&solid, &selected, *radius, name).or_else(
                        |err| {
                            transition::chamfer(&solid, &selected, *radius, name)
                                .or_else(|| {
                                    if !*stop_at_ends && matches!(&err, springrep::Error::Unsupported(_)) {
                                        transition::rounded_rim_chamfer(&solid, &selected, *radius, name)
                                    } else {
                                        Fallback::NotApplicable
                                    }
                                })
                                .or_else(|| prism::finish(&solid, edges, *radius, name, false))
                                .or_else(|| match bevel_base(m, op_index, *radius) {
                                    Ok(body) => {
                                        scope = CheckpointScope::TerminalOnly;
                                        Fallback::applied(body)
                                    }
                                    Err(_) => Fallback::NotApplicable,
                                })
                                .or_else(|| {
                                    let fb = reseamed_cylinder_union(m, op_index, &named);
                                    if is_non_terminal && matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::NonTerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    let fb = retry_meridians(m);
                                    if matches!(fb, Fallback::Applied(_)) {
                                        scope = CheckpointScope::TerminalOnly;
                                    }
                                    fb
                                })
                                .or_else(|| {
                                    blend_options_fallback(
                                        &solid,
                                        &selected,
                                        *radius,
                                        name,
                                        false,
                                        *stop_at_ends,
                                        &err,
                                    )
                                })
                                .or_else(|| {
                                    sequential_component_finish(
                                        &solid,
                                        &selected,
                                        *radius,
                                        name,
                                        false,
                                        *stop_at_ends,
                                        &err,
                                    )
                                })
                                .finish(err)
                        },
                    )?
                };
                for msg in pending_warnings {
                    op_warnings.push((Some(op_index), msg));
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::WallFinish {
                name,
                base,
                cut,
                radius,
                fillet,
            } => {
                let mut edges = vec![];
                let floor = measure::bbox(&solid).min.z;
                for id in solid.edge_ids() {
                    let mut bottom = false;
                    let mut wall = false;
                    for u in solid.edge_uses(id) {
                        let face = solid.face(solid.coedge_face(*u));
                        bottom |= face.names.iter().any(|n| n.feature == *base)
                            && matches!(&face.surface,Surface::Plane(p) if p.frame.z.z.abs()>1.-1e-9&&(p.frame.origin.z-floor).abs()<1e-7);
                        wall |= face
                            .names
                            .iter()
                            .any(|n| n.feature == *cut && n.face != "start" && n.face != "end");
                    }
                    if bottom && wall {
                        edges.push(id);
                    }
                }
                if edges.is_empty() {
                    return Err("missing wall intersection".into());
                }
                let out = if *fillet {
                    springrep::blend::fillet_edges(&solid, &edges, *radius, name)
                } else {
                    springrep::blend::chamfer_edges(&solid, &edges, *radius, name)
                }?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), out.clone());
                }
                out
            }
            Operation::CutTool {
                name,
                tool,
                pose,
                op,
            } => {
                let mut pending_warnings = Vec::new();
                let mut tool = imported_with_warnings(
                    tool,
                    name,
                    siblings,
                    pose.is_some(),
                    &mut pending_warnings,
                )?;
                if let Some(f) = pose {
                    attach(&mut tool, f)?;
                }
                let mut out = boolean_result(&solid, &tool, *op)?;
                let empty = out.solid_ids().next().is_none()
                    || (*op == Boolean::Intersect && {
                        let vol = measure::volume(&out);
                        !vol.is_finite() || vol <= springrep::tol::LINEAR.powi(3)
                    });
                if empty {
                    if !can_continue_empty {
                        return Err(format!("{name}: boolean removed all material").into());
                    }
                    out = Brep::new();
                }
                for msg in pending_warnings {
                    op_warnings.push((Some(op_index), msg));
                }
                feature_kinds.insert(name.clone(), *op);
                if needed.contains(name.as_str()) {
                    named.insert(
                        name.clone(),
                        if *op == Boolean::Intersect {
                            out.clone()
                        } else {
                            tool
                        },
                    );
                }
                out
            }
            Operation::Pattern {
                name,
                inputs,
                count,
                increment,
            } => {
                if inputs.is_empty() {
                    return Err("empty pattern".into());
                }
                let mut kind = None;
                let mut input_tools = Vec::with_capacity(inputs.len());
                for input in inputs {
                    let action = m.sweeps().find(|s| s.feature == *input).map_or_else(
                        || feature_kinds.get(input).copied().unwrap_or(Boolean::Add),
                        |s| s.op,
                    );
                    if action == Boolean::Intersect
                        || kind.replace(action).is_some_and(|old| old != action)
                    {
                        return Err("pattern requires like additive or subtractive features".into());
                    }
                    let tool = named.get(input).ok_or("missing pattern input")?;
                    if tool.solid_ids().next().is_some() {
                        input_tools.push(tool);
                    }
                }
                let action = kind.ok_or("empty pattern")?;
                feature_kinds.insert(name.clone(), action);
                if input_tools.is_empty() {
                    if needed.contains(name.as_str()) {
                        named.insert(name.clone(), Brep::new());
                    }
                    return Ok(solid);
                }
                let seed = if let [only] = input_tools.as_slice() {
                    (*only).clone()
                } else if let Some(merged) = try_union_all(&input_tools) {
                    merged
                } else {
                    let mut iter = input_tools.into_iter();
                    let mut group = iter.next().ok_or("empty pattern")?.clone();
                    for tool in iter {
                        group = combine(&group, tool, Boolean::Add)?;
                    }
                    group
                };
                let mut copies = Vec::with_capacity(count.saturating_sub(1));
                for i in 1..*count {
                    use crate::ir::PatternStep;
                    use springrep::math::Transform;
                    let mut copy = seed.clone();
                    copy.transform(&match increment {
                        PatternStep::Rotate(axis, step) => {
                            let mut dir = [0.; 3];
                            dir[*axis] = 1.;
                            Transform::rotation(Vec3::ZERO, vector(dir), *step * i as f64)
                        }
                        PatternStep::Offsets(points) => Transform::translation(vector(
                            *points.get(i - 1).ok_or("missing solid offset")?,
                        )),
                        PatternStep::Translate(by) => {
                            Transform::translation(vector(*by) * i as f64)
                        }
                        _ => return Err("unsupported pattern step".into()),
                    });
                    copy.rename_faces(|n| {
                        let mut k = n.clone();
                        k.feature = name.clone();
                        [k]
                    });
                    copies.push(copy);
                }
                let batched = if copies.len() >= 2 {
                    match action {
                        Boolean::Cut => {
                            let refs: Vec<&Brep> = copies.iter().collect();
                            if apart_groups_safe(&refs).len() == 1 {
                                try_difference_all(&solid, &refs)
                            } else {
                                None
                            }
                        }
                        Boolean::Add => {
                            let refs: Vec<&Brep> = copies.iter().collect();
                            if apart_groups_safe(&refs).len() == 1 {
                                let mut gathered = Brep::new();
                                for copy in &copies {
                                    gathered.append(copy);
                                }
                                boolean_result(&solid, &gathered, Boolean::Add)
                                    .ok()
                                    .filter(|out| {
                                        out.solid_ids().next().is_some() && !cavity::has_slit(out)
                                    })
                            } else {
                                let mut parts: Vec<&Brep> = Vec::with_capacity(copies.len() + 1);
                                parts.push(&solid);
                                parts.extend(copies.iter());
                                try_union_all(&parts)
                            }
                        }
                        Boolean::Intersect => None,
                    }
                } else {
                    None
                };
                let result = if let Some(next) = batched {
                    next
                } else {
                    let mut acc = solid;
                    for copy in &copies {
                        acc = combine(&acc, copy, action)?;
                    }
                    acc
                };
                if needed.contains(name.as_str()) {
                    let pattern = if copies.len() >= 2 {
                        let mut parts: Vec<&Brep> = Vec::with_capacity(copies.len() + 1);
                        parts.push(&seed);
                        parts.extend(copies.iter());
                        if let Some(merged) = try_union_all(&parts) {
                            merged
                        } else {
                            let mut acc = seed;
                            for copy in &copies {
                                acc = combine(&acc, copy, Boolean::Add)?;
                            }
                            acc
                        }
                    } else {
                        let mut acc = seed;
                        for copy in &copies {
                            acc = combine(&acc, copy, Boolean::Add)?;
                        }
                        acc
                    };
                    named.insert(name.clone(), pattern);
                }
                result
            }
            Operation::Drill(p) => {
                if p.placement.is_none()
                    && !(p.coplanar_witness && p.witness.is_some() && p.support.ends_with(".near"))
                    && !topology(&solid, m).faces.contains_key(&p.support)
                {
                    return Err(format!("missing hole support {}", p.support).into());
                }
                if let Some(point) = p.witness {
                    verify_drill_cap(&solid, p, point, m, op_index)?;
                }
                feature_kinds.insert(p.name.clone(), Boolean::Cut);
                let mut result = solid;
                let mut tools = Brep::new();
                let sign = if p.top { -1. } else { 1. };
                let bb = hull_bbox(&result);
                let diagonal = (bb.max - bb.min).norm();
                let can_template =
                    p.centers.len() >= 2 && (p.depth.is_some() || p.placement.is_none());
                let mut template: Option<(Vec3, Brep)> = None;
                let mut built_tools = Vec::with_capacity(p.centers.len());
                for &center in &p.centers {
                    let (origin, entry, through) = if let Some(f) = &p.placement {
                        let x = vector(f.x);
                        let z = vector(f.z);
                        let origin = vector(f.origin) + x * center[0] + z.cross(x) * center[1];
                        // A frame origin can be outside the stock.
                        let reach = (origin - bb.min).norm() + diagonal + 1.;
                        (origin, Frame::new(origin, -z, x)?, reach)
                    } else {
                        let origin = vector(p.plane.world(center, p.start));
                        (
                            origin,
                            Frame::new(
                                origin,
                                vector(p.plane.world([0., 0.], sign)),
                                vector(p.plane.world([1., 0.], 0.)),
                            )?,
                            diagonal + 1.,
                        )
                    };
                    let tool = if let Some((base_origin, base_tool)) = &template {
                        let mut copy = base_tool.clone();
                        copy.transform(&springrep::math::Transform::translation(
                            origin - *base_origin,
                        ));
                        copy
                    } else {
                        let radius = p.diameter / 2.;
                        let total_depth = p.depth.unwrap_or(through);
                        let mut tool = if let Some(d) = p.countersink {
                            let half = p
                                .countersink_angle_rad
                                .unwrap_or(std::f64::consts::FRAC_PI_2)
                                * 0.5;
                            let sink_depth = (d / 2. - radius) / half.tan();
                            let cone = springrep::primitive::cone(
                                &entry,
                                d / 2.,
                                radius,
                                sink_depth,
                                &p.name,
                            )?;
                            if total_depth <= sink_depth + springrep::tol::LINEAR {
                                cone
                            } else {
                                let pilot = springrep::primitive::cylinder(
                                    &entry,
                                    radius,
                                    total_depth,
                                    &p.name,
                                )?;
                                combine(&pilot, &cone, Boolean::Add)?
                            }
                        } else if p.occupied_side {
                            occupied_side_drill(&result, bb, &entry, radius, total_depth, &p.name)?
                        } else {
                            springrep::primitive::cylinder(&entry, radius, total_depth, &p.name)?
                        };
                        if let Some([d, h]) = p.counterbore {
                            let head =
                                springrep::primitive::cylinder(&entry, d / 2., h, &p.name)?;
                            tool = combine(&tool, &head, Boolean::Add)?;
                        }
                        if can_template {
                            template = Some((origin, tool.clone()));
                        }
                        tool
                    };
                    built_tools.push(tool);
                }
                let mut batched = false;
                if built_tools.len() >= 2 && !has_spline_wall(&result) {
                    let tool_refs: Vec<&Brep> = built_tools.iter().collect();
                    if apart_groups_safe(&tool_refs).len() == 1 {
                        let mut probe_prefix = "__partup_drill_".to_string();
                        while result.face_ids().any(|id| {
                            result
                                .face(id)
                                .names
                                .iter()
                                .any(|n| n.feature.starts_with(&probe_prefix))
                        }) {
                            probe_prefix.push('_');
                        }
                        let probes: Vec<Brep> = built_tools
                            .iter()
                            .enumerate()
                            .map(|(i, t)| {
                                let mut probe = t.clone();
                                let tag = format!("{probe_prefix}{i}");
                                probe.rename_faces(|n| {
                                    let mut k = n.clone();
                                    k.feature = tag.clone();
                                    [k]
                                });
                                probe
                            })
                            .collect();
                        let probe_refs: Vec<&Brep> = probes.iter().collect();
                        if let Some(mut next) = try_difference_all(&result, &probe_refs) {
                            let mut hit = BTreeSet::new();
                            for fid in next.face_ids() {
                                for n in &next.face(fid).names {
                                    if let Some(idx) = n
                                        .feature
                                        .strip_prefix(&probe_prefix)
                                        .and_then(|s| s.parse::<usize>().ok())
                                    {
                                        hit.insert(idx);
                                    }
                                }
                            }
                            let mut all_hit = true;
                            for (i, tool) in built_tools.iter().enumerate() {
                                if !hit.contains(&i)
                                    && !matches!(
                                        springrep::overlap::between(&result, tool),
                                        Ok(springrep::overlap::Meeting::Shared(_))
                                    )
                                {
                                    all_hit = false;
                                    break;
                                }
                            }
                            if !all_hit || measure::volume(&next) >= measure::volume(&result) {
                                return Err(format!("{}: hole misses stock", p.name).into());
                            }
                            next.rename_faces(|n| {
                                let mut k = n.clone();
                                if k.feature.starts_with(&probe_prefix) {
                                    k.feature = p.name.clone();
                                }
                                [k]
                            });
                            result = next;
                            if needed.contains(p.name.as_str()) {
                                for tool in &built_tools {
                                    tools.append(tool);
                                }
                            }
                            batched = true;
                        }
                    }
                }
                if !batched {
                    for tool in built_tools {
                        let next = combine(&result, &tool, Boolean::Cut)?;
                        if measure::volume(&next) >= measure::volume(&result) {
                            return Err(format!("{}: hole misses stock", p.name).into());
                        }
                        result = next;
                        if needed.contains(p.name.as_str()) {
                            tools.append(&tool);
                        }
                    }
                }
                if needed.contains(p.name.as_str()) {
                    named.insert(p.name.clone(), tools);
                }
                result
            }
            Operation::FaceOffset {
                name,
                feature,
                index,
                near,
                by,
                mask,
                down,
            } => {
                let side = format!("edge_0_{index}");
                let witness = near
                    .map(|p| measure::face_at(&solid, vector(p)).ok_or("missing offset witness"))
                    .transpose()?;
                let mut ids = solid.face_ids().filter(|&id| {
                    witness.is_none_or(|(i, _)| i == id)
                        && solid
                            .face(id)
                            .names
                            .iter()
                            .any(|n| n.feature == *feature && n.face == side)
                });
                let id = ids.next().ok_or("missing offset side")?;
                if ids.next().is_some() {
                    return Err("ambiguous offset side".into());
                }
                let result = if *by == 0. {
                    solid.clone()
                } else {
                    match springrep::edit::thicken(&solid, &[id], *by) {
                        Ok(layer) => {
                            let prism = offset_prism(&layer, mask, *down, 0.)?;
                            let patch = boolean_result(&layer, &prism, Boolean::Intersect)?;
                            if patch.solid_ids().next().is_none() {
                                let layer_kind = if *by > 0. { "added" } else { "removed" };
                                return Err(format!(
                                    "{name}: offset mask misses the {layer_kind} layer"
                                )
                                .into());
                            }
                            combine(
                                &solid,
                                &patch,
                                if *by > 0. { Boolean::Add } else { Boolean::Cut },
                            )
                            .map_err(|e| e.context(name))?
                        }
                        Err(
                            springrep::Error::Unsupported(_) | springrep::Error::InvalidInput(_),
                        ) if *by > 0. && matches!(solid.face(id).surface, Surface::Plane(_)) => {
                            bounded_pad(&solid, id, mask, *down, *by, (feature, &side), name)?
                        }
                        Err(err) => return Err(err.into()),
                    }
                };
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), result.clone());
                }
                result
            }
            Operation::Shell {
                except,
                name,
                feature: _,
                caps,
                witnesses,
                wall,
            } => {
                let mut faces = vec![];
                for (feat, cap) in caps
                    .iter()
                    .map(|(f, c)| (f.as_str(), c.as_str()))
                    .chain(except.iter().map(|(f, c, _)| (f.as_str(), c.as_str())))
                {
                    let mut matches = solid.face_ids().filter(|&id| {
                        let face = solid.face(id);
                        let role = util::outward_plane_normal(face)
                            .and_then(|n| direction(array(n)));
                        if let Some(keys) = cap.strip_prefix("label.") {
                            return face.names.iter().any(|f| {
                                f.feature == feat && keys.split('|').any(|key| f.face == key)
                            });
                        }
                        face.names.iter().any(|f| {
                            f.feature == feat
                                && (f.face == cap
                                    || role == Some(cap)
                                    || (role.is_none()
                                        && ((cap == "top" && f.face == "end")
                                            || (cap == "bottom" && f.face == "start"))))
                        })
                    });
                    let id = matches.next().ok_or("missing shell opening")?;
                    if matches.next().is_some() || faces.contains(&id) {
                        return Err("ambiguous or duplicate shell opening".into());
                    }
                    if cap.starts_with("label.") && !matches!(solid.face(id).surface, Surface::Plane(_)) {
                        return Err("named shell side must be planar".into());
                    }
                    faces.push(id);
                }
                let walls = faces.split_off(caps.len());
                for (feat, point) in witnesses {
                    // The immediately preceding finish names the current body.
                    // Its surviving planar caps retain their original face names.
                    let on_result = matches!(
                        m.following[..op_index].last(),
                        Some(
                            Operation::EdgeFinish { name, .. }
                                | Operation::Finish { name, .. }
                                | Operation::WallFinish { name, .. }
                        ) if name == feat
                    );
                    let id = select::shell_face(
                        &solid,
                        (!on_result).then_some(feat.as_str()),
                        vector(*point),
                    )?;
                    if faces.contains(&id) {
                        return Err("duplicate shell opening".into());
                    }
                    faces.push(id);
                }
                // For non-analytic multi-section lofts at op_index == 0 with no wall exceptions,
                // prefer `try_stacked_loft_shell` directly (which builds exact 3D-normal-offset
                // smooth cavities in milliseconds rather than stalling in kernel NURBS shelling).
                if except.is_empty()
                    && op_index == 0
                    && !circular_loft::is_analytic_solid(&solid)
                    && matches!(m.first.motion, Motion::Loft { .. })
                    && let Some(res) =
                        try_stacked_loft_shell(&solid, m, op_index, &faces, *wall, name)
                {
                    let shelled = res?;
                    if needed.contains(name.as_str()) {
                        named.insert(name.clone(), shelled.clone());
                    }
                    return Ok(shelled);
                }
                let mut result = match springrep::edit::shell(
                    &solid,
                    &faces,
                    *wall,
                    springrep::edit::Wall::Inward,
                    name,
                ) {
                    Ok(res) => res,
                    Err(err) => {
                        if faces.is_empty()
                            && op_index == 0
                            && m.hole.is_none()
                            && let Some(recovered) =
                                revolve::closed_shell_cavity(&solid, &m.first, *wall, name)
                        {
                            recovered?
                        } else if except.is_empty()
                            && caps.len() == 1
                            && caps[0].1.starts_with("label.")
                            && let Some(recovered) =
                                shell_inset::cavity(&solid, m, op_index, &faces, *wall, name)
                        {
                            recovered?
                        } else if !matches!(err, springrep::Error::InvalidInput(_))
                            && except.is_empty()
                            && let Some(recovered) =
                                try_stacked_loft_shell(&solid, m, op_index, &faces, *wall, name)
                        {
                            recovered?
                        } else {
                            return Err(err.into());
                        }
                    }
                };
                if faces.is_empty() {
                    // The kernel can return unchanged stock if a thick wall
                    // consumes its cavity. Require a new closed inner boundary
                    // on every body, including when stock already has voids.
                    if result.solid_ids().count() != solid.solid_ids().count()
                        || result.solid_ids().next().is_none()
                        || result.solid_ids().any(|id| {
                            let body = result.solid(id);
                            // springrep stores the `body.outer` exterior shells first
                            // and any void/cavity shells after them.
                            !body.shells.iter().skip(body.outer).any(|&shell| {
                                let faces = &result.shell(shell).faces;
                                !faces.is_empty()
                                    && faces.iter().all(|&f| {
                                        result
                                            .face(f)
                                            .names
                                            .iter()
                                            .any(|n| n.feature == *name && n.face == "inner")
                                    })
                            })
                        })
                    {
                        return Err("closed shell requires a surviving cavity in each solid".into());
                    }
                }
                let mut changes = std::collections::HashMap::new();
                for (id, (_, _, target)) in walls.into_iter().zip(except) {
                    if faces.contains(&id) {
                        return Err("shell exception selects opening".into());
                    }
                    let outer = solid.face(id);
                    let Surface::Plane(p) = &outer.surface else {
                        return Err("shell exception requires planar wall".into());
                    };
                    let n = if outer.reversed {
                        -p.frame.z
                    } else {
                        p.frame.z
                    };
                    let mut ids = result.face_ids().filter(|&i| {
                        let inner = result.face(i);
                        let Surface::Plane(q) = &inner.surface else {
                            return false;
                        };
                        let normal = if inner.reversed {
                            -q.frame.z
                        } else {
                            q.frame.z
                        };
                        inner
                            .names
                            .iter()
                            .any(|f| f.feature == *name && f.face == "inner")
                            && normal.dot(n) < -1. + 1e-9
                            && ((q.frame.origin - p.frame.origin).dot(n) + wall).abs() < 1e-7
                    });
                    let i = ids.next().ok_or("missing shell inner wall")?;
                    if ids.next().is_some() {
                        return Err("ambiguous shell inner wall".into());
                    }
                    if target != wall {
                        changes.insert(i, target - wall);
                    }
                }
                if !changes.is_empty() {
                    result = offset_faces_bounded(&result, &changes, name)?;
                }
                for (i, (_, kind)) in caps.iter().enumerate() {
                    if kind.starts_with("label.") {
                        shell_inset::validate_opening(&solid, &result, &faces, faces[i])?;
                    }
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), result.clone());
                }
                result
            }
            Operation::Mirror {
                name,
                inputs,
                plane,
            } => {
                let mut kind = None;
                let mut mirrored = Vec::with_capacity(inputs.len());
                let [x, y, z] = plane.world([0., 0.], 1.).map(|v| 1. - 2. * v.abs());
                for input in inputs {
                    let mut tool = named.get(input).ok_or("missing mirror operand")?.clone();
                    let op = m.sweeps().find(|s| s.feature == *input).map_or_else(
                        || feature_kinds.get(input).copied().unwrap_or(Boolean::Add),
                        |f| f.op,
                    );
                    if kind.replace(op).is_some_and(|k| k != op) || op == Boolean::Intersect {
                        return Err("mirror requires like additive or subtractive features".into());
                    }
                    tool.transform_similar([[x, 0., 0.], [0., y, 0.], [0., 0., z]], Vec3::ZERO)?;
                    // Keep the ordinary mirror label and the direct reflected
                    // child's face identity. Reuse the source role so later
                    // copies/relabels still collapse to the same ordinary roles.
                    let child = format!("{name}.{input}");
                    tool.rename_faces(|n| {
                        let mut label = n.clone();
                        label.feature = name.clone();
                        let descendant = (n.feature == *input).then(|| {
                            let mut descendant = label.clone();
                            descendant.feature = child.clone();
                            descendant
                        });
                        std::iter::once(label).chain(descendant)
                    });
                    if tool.solid_ids().next().is_some() {
                        mirrored.push(tool);
                    }
                }
                if inputs.is_empty() {
                    return Err("empty mirror".into());
                }
                let op = kind.ok_or("missing mirror kind")?;
                if mirrored.is_empty() {
                    feature_kinds.insert(name.clone(), op);
                    if needed.contains(name.as_str()) {
                        named.insert(name.clone(), Brep::new());
                    }
                    return Ok(solid);
                }
                let tool = if mirrored.len() == 1 {
                    mirrored.pop().ok_or("empty mirror")?
                } else {
                    let refs: Vec<&Brep> = mirrored.iter().collect();
                    if let Some(merged) = try_union_all(&refs) {
                        merged
                    } else {
                        let mut iter = mirrored.into_iter();
                        let mut acc = iter.next().ok_or("empty mirror")?;
                        for item in iter {
                            acc = combine(&acc, &item, Boolean::Add)?;
                        }
                        acc
                    }
                };
                feature_kinds.insert(name.clone(), op);
                let result = combine(&solid, &tool, op)?;
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), tool);
                }
                result
            }
            Operation::Finish {
                name,
                feature,
                caps,
                radius,
                fillet,
            } => {
                let mut seen = BTreeSet::new();
                let mut selected = Vec::new();
                let face_matches_cap = |face: &springrep::topo::Face, cap: &str| -> bool {
                    if !face.names.iter().any(|n| n.feature == *feature) {
                        return false;
                    }
                    let dir = util::outward_plane_normal(face).and_then(|n| direction(array(n)));
                    match cap {
                        "start" | "end" => face
                            .names
                            .iter()
                            .any(|n| n.feature == *feature && n.face == cap),
                        "top" => {
                            dir == Some("top")
                                || (dir.is_none()
                                    && face
                                        .names
                                        .iter()
                                        .any(|n| n.feature == *feature && n.face == "end"))
                        }
                        "bottom" => {
                            dir == Some("bottom")
                                || (dir.is_none()
                                    && face
                                        .names
                                        .iter()
                                        .any(|n| n.feature == *feature && n.face == "start"))
                        }
                        other => {
                            dir == Some(other)
                                || face
                                    .names
                                    .iter()
                                    .any(|n| n.feature == *feature && n.face == other)
                        }
                    }
                };
                for id in solid.edge_ids() {
                    let e = solid.edge(id);
                    if e.is_degenerate() {
                        continue;
                    }
                    let uses = solid.edge_uses(id);
                    if caps.is_empty() {
                        let owned = uses.iter().any(|u| {
                            solid
                                .face(solid.coedge_face(*u))
                                .names
                                .iter()
                                .any(|n| n.feature == *feature)
                        });
                        if owned && matches!(e.curve, Some(springrep::geom::Curve::Circle(_))) {
                            selected.push(id);
                        }
                    } else if let &[u0, u1] = uses {
                        let f0 = solid.face(solid.coedge_face(u0));
                        let f1 = solid.face(solid.coedge_face(u1));
                        let f0_owned = f0.names.iter().any(|n| n.feature == *feature);
                        let f1_owned = f1.names.iter().any(|n| n.feature == *feature);
                        if !(f0_owned && f1_owned) {
                            continue;
                        }
                        for cap in caps {
                            let m0 = face_matches_cap(f0, cap);
                            let m1 = face_matches_cap(f1, cap);
                            if m0 ^ m1 {
                                seen.insert(cap);
                                selected.push(id);
                                break;
                            }
                        }
                    }
                }
                if selected.is_empty() || seen.len() != caps.len() {
                    return Err(format!("missing or duplicate edge selection for {feature}").into());
                }
                let finish_ctx = cap_finish::CapFinishCtx {
                    m,
                    op_index,
                    solid: &solid,
                    selected: &selected,
                    feature,
                    caps,
                    radius: *radius,
                    fillet: *fillet,
                    name,
                    version,
                    siblings,
                };
                let result = if *fillet {
                    match springrep::blend::fillet_edges(&solid, &selected, *radius, name) {
                        Ok(body) => body,
                        Err(e) => ellipse::finish(&solid, &selected, *radius, name)
                            .or_else(|| cap_finish::overlapping_circle_union_finish(&finish_ctx))
                            .or_else(|| {
                                blend_options_fallback(
                                    &solid, &selected, *radius, name, true, false, &e,
                                )
                            })
                            .or_else(|| {
                                sequential_component_finish(
                                    &solid, &selected, *radius, name, true, false, &e,
                                )
                            })
                            .or_else(|| cap_finish::pre_cut_cap_finish(&finish_ctx, &e))
                            .finish(e)?,
                    }
                } else {
                    let chamfer_fallbacks = |e: springrep::Error| {
                        cap_finish::overlapping_circle_union_finish(&finish_ctx)
                            .or_else(|| {
                                if matches!(&e, springrep::Error::Unsupported(_)) {
                                    transition::rounded_rim_chamfer(&solid, &selected, *radius, name)
                                } else {
                                    Fallback::NotApplicable
                                }
                            })
                            .or_else(|| cap_finish::spline_cap_chamfer(&finish_ctx, &e))
                            .or_else(|| {
                                blend_options_fallback(
                                    &solid, &selected, *radius, name, false, false, &e,
                                )
                            })
                            .or_else(|| {
                                sequential_component_finish(
                                    &solid, &selected, *radius, name, false, false, &e,
                                )
                            })
                            .or_else(|| cap_finish::pre_cut_cap_finish(&finish_ctx, &e))
                            .finish(e)
                    };
                    match springrep::blend::chamfer_edges(&solid, &selected, *radius, name) {
                        Ok(body) => body,
                        Err(e)
                            if op_index + 1 == m.following.len()
                                && feature == &m.first.feature
                                && caps == &["end"] =>
                        {
                            match scallop::bevel(m, *radius, name) {
                                Ok(body) => {
                                    scope = CheckpointScope::TerminalOnly;
                                    body
                                }
                                Err(_) => chamfer_fallbacks(e)?,
                            }
                        }
                        Err(e)
                            if op_index + 1 == m.following.len()
                                && feature == &m.first.feature
                                && caps == &["start"] =>
                        {
                            match bevel_base(m, op_index, *radius) {
                                Ok(body) => {
                                    scope = CheckpointScope::TerminalOnly;
                                    body
                                }
                                Err(_) => chamfer_fallbacks(e)?,
                            }
                        }
                        Err(e) => chamfer_fallbacks(e)?,
                    }
                };
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), result.clone());
                }
                result
            }
            Operation::Sweep(f) => {
                let original_feature = &f.feature;
                let mut adjusted;
                let mut f = f.as_ref();
                if let Some(key) = &f.support {
                    let t = topology(&solid, m);
                    // A transverse extrusion clipped from both sides may have
                    // lost its end cap but retain its horizontal roof.
                    if !t.faces.contains_key(key)
                        && f.plane != crate::ir::Plane::Xy
                        && let Some(id) = key.strip_suffix(".top")
                        && f.motion == Motion::Linear
                        && let Some(stock) = m.sweeps().find(|s| s.feature == id)
                    {
                        let roof = measure::bbox(&solid).max.z;
                        let count = solid.face_ids().filter(|&i| {
                            let face = solid.face(i);
                            matches!(&face.surface, Surface::Plane(p) if (p.frame.origin.z - roof).abs() < 1e-7 && util::plane_normal(face, p).z > 1. - 1e-9)
                            && face.names.iter().any(|n|n.feature==id)
                        }).count();
                        if count != 1 {
                            return Err(
                                format!("expected a unique horizontal roof for {key}").into()
                            );
                        }
                        adjusted = f.clone();
                        adjusted.plane = crate::ir::Plane::Xy;
                        adjusted.base += roof - (stock.base + stock.height);
                        f = &adjusted;
                    } else if let Err(err) = t.face(key)
                        && !(t.faces.get(key).is_some_and(|&c| c > 1)
                            && coplanar_support_plane(&solid, m, key).is_some())
                    {
                        return Err(err.into());
                    }
                }
                let mut pending_warnings = Vec::new();
                let tool = sweep_with_body_warnings(
                    f,
                    None,
                    Some(&solid),
                    siblings,
                    current_body,
                    &mut pending_warnings,
                )
                .map_err(|e| e.context(&f.feature))?;
                let result = if op_index == 0 && ellipse::is_near_parallel_recess(m, f) {
                    ellipse::recess(m, f)
                        .or_else(|_| boolean_result(&solid, &tool, f.op))
                        .map_err(|e| e.context(&f.feature))?
                } else {
                    boolean_result(&solid, &tool, f.op)
                        .or_else(|err| {
                            if op_index == 0 {
                                ellipse::recess(m, f)
                                    .ok()
                                    .or_else(|| horn::sector(m, &solid, &tool, f))
                                    .or_else(|| retry_revolution_cut(m, &solid, &tool, f.op))
                                    .ok_or(err)
                            } else {
                                Err(err)
                            }
                        })
                        .map_err(|e| e.context(&f.feature))?
                };
                for msg in pending_warnings {
                    op_warnings.push((Some(op_index), msg));
                }
                if f.op == Boolean::Cut
                    && !matches!(
                        f.motion,
                        Motion::PlacedBore(_) | Motion::CurvedSurfaceCut { .. }
                    )
                    && cut_missed_stock(&solid, &tool, &result, &f.feature)
                {
                    op_warnings.push((
                        Some(op_index),
                        format_missed_cut_warning(&solid, f, siblings, current_body),
                    ));
                }
                if result.solid_ids().next().is_none()
                    && (!can_continue_empty
                        || (f.op == Boolean::Add && tool.solid_ids().next().is_some()))
                {
                    return Err(format!("{}: boolean removed all material", f.feature).into());
                }
                if needed.contains(f.feature.as_str()) {
                    named.insert(
                        original_feature.clone(),
                        if f.op == Boolean::Intersect {
                            result.clone()
                        } else {
                            tool
                        },
                    );
                }
                result
            }
            #[cfg(not(feature = "experimental"))]
            Operation::Combine { .. } => {
                return Err(Error::feature_disabled(crate::EXPERIMENTAL_DISABLED).into());
            }
            #[cfg(feature = "experimental")]
            Operation::Combine {
                name,
                op,
                left,
                right,
            } => {
                let a = named.get(left).ok_or("missing left operand")?;
                let b = named.get(right).ok_or("missing right operand")?;
                let result = boolean_result(a, b, *op).map_err(|e| e.context(name))?;
                if result.solid_ids().next().is_none() && !can_continue_empty {
                    return Err(format!("{name}: boolean removed all material").into());
                }
                if needed.contains(name.as_str()) {
                    named.insert(name.clone(), result.clone());
                }
                result
            }
            _ => return Err("unsupported operation".into()),
        };
            Ok(next)
        })()
        .map_err(|e| BuildError {
            op_index: Some(op_index),
            error: e.into_error(),
        })?;
        last_scope = scope;
        if cacheable_stock && let Some(inc) = incremental.as_deref_mut() {
            inc.store(
                version,
                m,
                op_index + 1,
                hashes[op_index + 1],
                &solid,
                &named,
                &feature_kinds,
                None,
                &op_warnings,
                scope,
            );
        }
        prev_solid = saved_before_op;
        op_index += 1;
    }
    if solid.solid_ids().next().is_none() && !allow_empty {
        let feature = m
            .following
            .last()
            .map_or(m.first.feature.as_str(), |op| op.feature_name());
        return Err(BuildError {
            op_index: m.following.len().checked_sub(1),
            error: Error::model(format!("{feature}: boolean removed all material")),
        });
    }
    Ok((solid, cached_topo, reused_steps, last_scope, op_warnings))
}
/// Default wall-clock budget for direct face `offset(...)` re-trimming before bailing out with an
/// actionable `E_MODEL` diagnostic (overridable via `PARTUP_OFFSET_TIMEOUT_MS` for tests).
#[cfg(not(target_arch = "wasm32"))]
const DEFAULT_OFFSET_TIMEOUT_MS: u64 = 12_000;

fn offset_faces_bounded(
    solid: &Brep,
    map: &std::collections::HashMap<springrep::topo::FaceId, f64>,
    name: &str,
) -> StepResult<Brep> {
    #[cfg(target_arch = "wasm32")]
    {
        let _ = name;
        Ok(springrep::edit::offset_faces(solid, map)?)
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        struct TimerGuard {
            done: std::sync::Arc<(std::sync::Mutex<bool>, std::sync::Condvar)>,
            handle: Option<std::thread::JoinHandle<()>>,
        }
        impl Drop for TimerGuard {
            fn drop(&mut self) {
                let (lock, cvar) = &*self.done;
                let mut finished = lock.lock().unwrap_or_else(|e| e.into_inner());
                *finished = true;
                cvar.notify_one();
                drop(finished);
                if let Some(handle) = self.handle.take() {
                    let _ = handle.join();
                }
            }
        }

        let timeout_ms = std::env::var("PARTUP_OFFSET_TIMEOUT_MS")
            .ok()
            .and_then(|v| v.parse::<u64>().ok())
            .unwrap_or(DEFAULT_OFFSET_TIMEOUT_MS);
        let ctx = springrep::ctx::Ctx::new();
        let res = if timeout_ms == 0 {
            ctx.cancel();
            springrep::ctx::edit::offset_faces(&ctx, solid, map)
        } else {
            let cancel = ctx.clone();
            let done =
                std::sync::Arc::new((std::sync::Mutex::new(false), std::sync::Condvar::new()));
            let done_timer = std::sync::Arc::clone(&done);
            let deadline = std::time::Duration::from_millis(timeout_ms);
            let handle = std::thread::spawn(move || {
                let (lock, cvar) = &*done_timer;
                let guard = lock.lock().unwrap_or_else(|e| e.into_inner());
                let (finished, _) = cvar
                    .wait_timeout_while(guard, deadline, |finished| !*finished)
                    .unwrap_or_else(|e| e.into_inner());
                if !*finished {
                    cancel.cancel();
                }
            });
            let _guard = TimerGuard {
                done,
                handle: Some(handle),
            };
            springrep::ctx::edit::offset_faces(&ctx, solid, map)
        };
        match res {
            Ok(out) => Ok(out),
            Err(springrep::Error::Canceled) => Err(Error::model(format!(
                "{name}: direct face offset exceeded {:.1}s while re-trimming adjacent faces; \
                 use an additive extrude(...) or subtractive cut(...) on that face instead",
                timeout_ms as f64 / 1000.0
            ))
            .into()),
            Err(err) => Err(err.into()),
        }
    }
}

fn motion_has_step_import(motion: &Motion) -> bool {
    match motion {
        Motion::StepStock(..) | Motion::StepStockScaled { .. } | Motion::StepFile(..) => true,
        Motion::Imported(sub) | Motion::ImportedScaled { model: sub, .. } => {
            model_has_step_import(sub)
        }
        _ => false,
    }
}

fn model_has_step_import(m: &Model) -> bool {
    motion_has_step_import(&m.first.motion)
        || m.following.iter().any(|op| match op {
            Operation::Sweep(f) => motion_has_step_import(&f.motion),
            Operation::CutTool { tool, .. } => model_has_step_import(tool),
            _ => false,
        })
}

fn spring_step_from(m: &Model, body: &Brep, partition_geometry: bool) -> crate::Result<String> {
    if let Some(text) =
        cavity::write(m, body).map_err(|e| e.into_error().with_kind(ErrorKind::Export))?
    {
        return Ok(text);
    }
    check_bounds(body)?;
    // PMI references unique source faces. Partition geometry-only exports,
    // skipping models with imported STEP geometry so untouched faces and edges
    // keep their original surfaces, 3D curves, and 2D trimming pcurves verbatim
    // even when selective feature edits modify another part of the solid.
    if partition_geometry
        && !model_has_step_import(m)
        && let Some(divided) = partition::partition(body)
        && let Ok(text) = step::write(&divided, &m.name)
    {
        return Ok(text);
    }
    step::write(body, &m.name).map_err(|e| Error::export(e.to_string()))
}
pub(crate) fn has_ap242_metadata(model: &Model) -> bool {
    let m = &model.metadata;
    !m.threads.is_empty()
        || m.material
            .as_ref()
            .is_some_and(|mat| !mat.name.trim().is_empty())
        || m.designation.as_ref().is_some_and(|d| !d.trim().is_empty())
        || m.mass_g.is_some_and(|g| g.is_finite() && g > 0.0)
}

pub(crate) fn can_auto_ap242(model: &Model, body: &Brep) -> bool {
    if model_has_step_import(model) || model.uses_facets() {
        return false;
    }
    let mut solids = body.solid_ids();
    let Some(sid) = solids.next() else {
        return false;
    };
    if solids.next().is_some() {
        return false;
    }
    crate::audit::outer_solid_count(body) == 1 && body.solid(sid).shells.len() == 1
}

pub(crate) fn will_export_ap242(model: &Model, body: &Brep) -> bool {
    !model.pmi.is_empty()
        || (cfg!(feature = "ap242") && has_ap242_metadata(model) && can_auto_ap242(model, body))
}

pub(crate) fn export_ap214_from(model: &Model, body: &Brep) -> crate::Result<String> {
    spring_step_from(model, body, true)
}
pub(crate) fn export_step_from_with_uuids(
    model: &Model,
    body: &Brep,
    policy: &UuidPolicy,
) -> crate::Result<String> {
    if will_export_ap242(model, body) {
        export_ap242_from(model, body, policy)
    } else {
        spring_step_from(model, body, true)
    }
}
pub(crate) fn export_step_from(model: &Model, body: &Brep) -> crate::Result<String> {
    export_step_from_with_uuids(model, body, &UuidPolicy::default())
}
pub fn export_step(model: &Model) -> crate::Result<String> {
    if !model.pmi.is_empty() {
        export_ap242(model)
    } else {
        let body = build(model)?;
        export_step_from(model, &body)
    }
}

/// Stable identifiers for AP242 exports.
#[derive(Default, Debug, Clone, PartialEq, Eq)]
pub enum UuidPolicy {
    /// Derive the part namespace from its name under PartUp's fixed UUID.
    #[default]
    PartName,
    /// Use this UUID directly as the part namespace.
    Namespace(String),
    Disabled,
}

pub(crate) fn export_ap242_from(
    model: &Model,
    body: &Brep,
    policy: &UuidPolicy,
) -> crate::Result<String> {
    #[cfg(feature = "ap242")]
    {
        if let Some(tagged) = crate::ap242::tagged_size_body(model, body)? {
            return crate::ap242::convert(model, spring_step_from(model, &tagged, false)?, policy);
        }
        if cavity::write(model, body)
            .map_err(|e| e.into_error().with_kind(ErrorKind::Export))?
            .is_none()
            && !model_has_step_import(model)
        {
            check_bounds(body)?;
            if let Some(divided) = partition::partition(body)
                && let Ok(text) = step::write(&divided, &model.name)
                && let Ok(ap242) = crate::ap242::convert(model, text, policy)
            {
                return Ok(ap242);
            }
        }
        crate::ap242::convert(model, spring_step_from(model, body, false)?, policy)
    }
    #[cfg(not(feature = "ap242"))]
    {
        let _ = (model, body, policy);
        Err(Error::feature_disabled(
            "rebuild with the ap242 feature to export semantic PMI",
        ))
    }
}

pub fn export_ap242(model: &Model) -> crate::Result<String> {
    export_ap242_with_uuids(model, &UuidPolicy::default())
}

pub fn export_ap242_with_uuids(model: &Model, policy: &UuidPolicy) -> crate::Result<String> {
    #[cfg(feature = "ap242")]
    {
        let body = build(model)?;
        export_ap242_from(model, &body, policy)
    }
    #[cfg(not(feature = "ap242"))]
    {
        let _ = (model, policy);
        Err(Error::feature_disabled(
            "rebuild with the ap242 feature to export semantic PMI",
        ))
    }
}

// The same uniform parameter grid on each interpolant makes adjacent
// ruled strips share the entire rail, including its knot vector.
fn sewn_tool(rails: &[Vec<[f64; 3]>], name: &str) -> StepResult<Brep> {
    use springrep::{
        geom::{BSpline, NurbsSurface},
        sew::{Piece, Span, sew},
    };
    let n = rails[0].len();
    let knots = (0..n)
        .map(|i| i as f64 / (n - 1) as f64)
        .collect::<Vec<_>>();
    let curves = rails
        .iter()
        .map(|r| {
            BSpline::interpolate_at(&r.iter().copied().map(vector).collect::<Vec<_>>(), &knots)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut pieces = vec![];
    let pairs = curves.iter().zip(curves.iter().cycle().skip(1));
    for (i, (a, b)) in pairs.enumerate() {
        let net = a
            .control_points()
            .iter()
            .zip(b.control_points())
            .flat_map(|(&x, &y)| [x, y])
            .collect();
        let surface = NurbsSurface::new(
            (a.degree(), 1),
            (a.knots().to_vec(), vec![0., 0., 1., 1.]),
            (a.control_points().len(), 2),
            net,
            None,
        )?;
        pieces.push(Piece::whole(surface, &format!("strip_{i}"))?);
    }
    for k in [0, n - 1] {
        let edges = rails
            .iter()
            .zip(rails.iter().cycle().skip(1))
            .map(|(a, b)| Span::line(vector(a[k]), vector(b[k])))
            .collect::<Result<Vec<_>, _>>()?;
        pieces.push(Piece::planar(
            vec![edges],
            if k == 0 { "start" } else { "end" },
        )?);
    }
    Ok(sew(&pieces, 1e-6, name)?)
}

mod sculpt;

#[cfg(test)]
mod rail_tests {
    use super::regular_rail;
    #[test]
    fn rounded_tangent_intersections() {
        // Three sides of an octagon of apothem 10, clipped at the ends.
        let mut p = [
            [10., 0., 0.],
            [10., 4.1421356, 0.],
            [4.1421356, 10., 0.],
            [0., 10., 0.],
        ];
        let v = regular_rail(&p).unwrap();
        assert!((v[1][1] - 10. * (2_f64.sqrt() - 1.)).abs() < 1e-12);
        assert_eq!(v[0], p[0]);
        p[2][0] += 0.000001;
        assert!(regular_rail(&p).is_none());
    }

    #[test]
    fn hull_bbox_is_conservative_superset_across_surface_kinds() {
        use super::hull_bbox;
        use springrep::measure;

        // Empty Brep stays empty.
        assert!(hull_bbox(&springrep::topo::Brep::new()).is_empty());

        // Cover Plane, Cylinder, Cone, Sphere (full + trimmed shallow cap), Torus
        // (full + trimmed corner fillet), Extrusion (ellipse), Revolution (ellipse),
        // Ruled (polygonal loft), rational NURBS (multi-section circular loft), and
        // non-rational NURBS (curved skin).
        let samples = [
            "partdown 2 part \"Box\" { sketch s on xy { p = rect(12, 8) } b = extrude(s, 5) }",
            "partdown 2 part \"Cyl\" { sketch s on xy { p = circle(d: 10) } b = extrude(s, 6) }",
            "partdown 2 part \"Cone\" { sketch s0 on xy { p = circle(r: 6) } sketch s1 on xy(10) { p = circle(r: 3) } b = loft([s0, s1]) }",
            "partdown 2 part \"Sph\" { sketch s on xz { p = path([0, -5], arc([0, 5], center: [0, 0], way: ccw)) } b = revolve(s, axis: y) }",
            "partdown 2 part \"Tor\" { sketch s on xz { p = circle(r: 2, center: [8, 0]) } b = revolve(s, axis: y) }",
            "partdown 2 part \"Fillet\" { sketch s on xy { p = rect(20, 20) } b = extrude(s, 10) f = fillet(edges(b.top), 2) }",
            "partdown 2 part \"EllipseExt\" { sketch s on xy { p = ellipse(18, 8) } b = extrude(s, 5) }",
            "partdown 2 part \"EllipseRev\" { sketch s on xz { p = ellipse(6, 4, center: [10, 0]) } b = revolve(s, axis: y) }",
            "partdown 2 part \"PolyLoft\" { sketch s0 on xy { p = rect(10, 10) } sketch s1 on xy(8) { p = rect(6, 12) } b = loft([s0, s1]) }",
            "partdown 2 part \"CircLoft\" { sketch s0 on xy { p = circle(r: 5) } sketch s1 on xy(6) { p = circle(r: 3, center: [2, 0]) } sketch s2 on xy(12) { p = circle(r: 4, center: [0, 1]) } b = loft([s0, s1, s2]) }",
            "partdown 3 part \"Nurbs\" { let g = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [10 mm * u, 10 mm * v, 3 mm - u * u * 1 mm])) s = skin(g, thick: 1 mm) }",
        ];
        for src in samples {
            let ast = crate::parse(src).unwrap();
            let compiled = crate::compile(&ast, &Default::default()).unwrap();
            let (_, brep, _) = compiled.into_parts_and_warnings();
            let exact = measure::bbox(&brep);
            let hull = hull_bbox(&brep);
            assert!(!hull.is_empty(), "empty hull for {src}");
            assert!(
                hull.min.x <= exact.min.x && hull.max.x >= exact.max.x,
                "x not superset for {src}: hull={hull:?} exact={exact:?}"
            );
            assert!(
                hull.min.y <= exact.min.y && hull.max.y >= exact.max.y,
                "y not superset for {src}: hull={hull:?} exact={exact:?}"
            );
            assert!(
                hull.min.z <= exact.min.z && hull.max.z >= exact.max.z,
                "z not superset for {src}: hull={hull:?} exact={exact:?}"
            );
        }

        // Shallow trimmed spherical cap (radius 50 mm, sliced to top 2 mm) must stay tight
        // rather than inflating to the full 100 mm parent sphere diameter.
        let cap_src = r#"partdown 2 part "ShallowCap" {
            sketch s on xz { p = path([0, -50], arc([0, 50], center: [0, 0], way: ccw)) }
            b = revolve(s, axis: y)
            sketch c on xy(48) { p = rect(120, 120) }
            t = cut(c, depth: 108)
        }"#;
        let ast = crate::parse(cap_src).unwrap();
        let compiled = crate::compile(&ast, &Default::default()).unwrap();
        let (_, brep, _) = compiled.into_parts_and_warnings();
        let exact = measure::bbox(&brep);
        assert!(
            (exact.max.z - exact.min.z - 2.0).abs() < 1e-4,
            "unexpected cap height: {exact:?}"
        );
        let hull = hull_bbox(&brep);
        assert!(hull.min.x <= exact.min.x && hull.max.x >= exact.max.x);
        assert!(hull.min.y <= exact.min.y && hull.max.y >= exact.max.y);
        assert!(hull.min.z <= exact.min.z && hull.max.z >= exact.max.z);
        assert!(
            (hull.max.z - hull.min.z) < 4.0,
            "trimmed spherical cap hull blew up to full sphere: {hull:?}"
        );
    }
}

#[cfg(test)]
mod sampled_mesh_tests {
    use super::{Vec3, sampled_mesh_solid};

    #[test]
    fn separate_indices_cannot_hide_a_geometrically_pinched_boundary() {
        let points = [
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
            Vec3::ZERO,
            -Vec3::X,
            -Vec3::Y,
            -Vec3::Z,
        ];
        // Two outward tetrahedra in opposite octants. Their independent
        // vertex indices refer to the same physical origin, a point-only
        // material contact with two disconnected surface fans.
        let faces = [
            [0, 2, 1],
            [0, 1, 3],
            [0, 3, 2],
            [1, 2, 3],
            [4, 5, 6],
            [4, 7, 5],
            [4, 6, 7],
            [5, 7, 6],
        ];
        assert!(sampled_mesh_solid(&points, &faces).is_err());
        // A translation gives a true positive separation and two solids.
        let mut separated = points;
        for p in &mut separated[4..] {
            *p -= Vec3::X * 0.1;
        }
        let solid = sampled_mesh_solid(&separated, &faces).unwrap();
        assert_eq!(solid.solid_ids().count(), 2);
    }
}
