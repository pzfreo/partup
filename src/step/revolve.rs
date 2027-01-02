//! Coaxial axisymmetric revolution Boolean handling and seam-collision recovery (#200).
//!
//! Two full-turn surfaces of revolution sharing the exact same 3D symmetry axis but
//! built from rotated starting meridian frames represent identical 3D point sets
//! (or coaxial axisymmetric solids whose seam meridians are misaligned). Detecting
//! congruent coaxial axisymmetric solids avoids coincident-seam SSI corruption, and
//! rotating an axisymmetric operand's seam recovers invalid revolution Booleans.

use super::util::outward_plane_normal;
use super::{Boolean, StepResult, each_solid_valid};
use springrep::{
    geom::{Curve, Surface},
    math::{Frame, Transform, Vec2, Vec3},
    measure,
    profile::{NamedSegment, Profile, Segment},
    tol::LINEAR,
    topo::{Brep, FaceId},
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, TAU};

/// A full circular disc revolved around an exact in-plane diameter
/// occupies the same closed ball as its positive radial semicircle.
/// Sweep that meridian instead of the doubly covered full disk.
pub(super) fn diameter_disc(
    profile: &Profile,
    plane: &Frame,
    origin: [f64; 2],
    direction: [f64; 2],
    radians: f64,
    feature: &str,
) -> Option<springrep::Result<Brep>> {
    let [outline] = profile.loops.as_slice() else {
        return None;
    };
    let [edge] = outline.segments.as_slice() else {
        return None;
    };
    let Segment::Circle { center, radius, .. } = edge.segment else {
        return None;
    };
    let centered = (origin == [center.x, center.y])
        || (direction[0] == 0. && direction[1].abs() == 1. && origin[0] == center.x)
        || (direction[1] == 0. && direction[0].abs() == 1. && origin[1] == center.y);
    if !centered || radians.abs() != TAU {
        return None;
    }
    let build = || {
        let axis = plane
            .dir_to_world(Vec3::new(direction[0], direction[1], 0.))
            .unit()
            .ok_or_else(|| {
                springrep::Error::InvalidInput("revolve axis has no direction".into())
            })?;
        let center = plane.at(center.x, center.y);
        let meridian = Frame::new(center, plane.z, axis.cross(plane.z))?;
        let half = Profile::outline(vec![
            NamedSegment {
                names: edge.names.clone(),
                segment: Segment::Arc {
                    center: Vec2::ZERO,
                    radius,
                    start: -FRAC_PI_2,
                    sweep: std::f64::consts::PI,
                },
            },
            NamedSegment {
                names: Default::default(),
                segment: Segment::Line {
                    a: Vec2::new(0., radius),
                    b: Vec2::new(0., -radius),
                },
            },
        ]);
        springrep::sweep::revolve(&half, &meridian, center, axis, radians, feature)
    };
    Some(build())
}

struct AxisymmetricInfo {
    /// Canonical point on the symmetry axis closest to the world origin.
    origin: Vec3,
    /// Unit symmetry axis direction.
    axis: Vec3,
    /// Unit radial vector perpendicular to `axis` marking a reference meridian.
    meridian_u: Vec3,
}

fn canonical_origin(p: Vec3, axis: Vec3) -> Vec3 {
    p - axis * p.dot(axis)
}

fn is_on_axis(p: Vec3, origin: Vec3, axis: Vec3) -> bool {
    (p - origin).cross(axis).norm() <= LINEAR * 10.
}

fn is_full_coaxial_circle(
    body: &Brep,
    eid: springrep::topo::EdgeId,
    origin: Vec3,
    axis: Vec3,
) -> bool {
    let e = body.edge(eid);
    let Some(Curve::Circle(c)) = &e.curve else {
        return false;
    };
    c.frame.z.dot(axis).abs() >= 1. - 1e-10
        && is_on_axis(c.frame.origin, origin, axis)
        && (e.range.1 - e.range.0).abs() >= TAU - 1e-6
}

fn is_self_seam_or_pole(body: &Brep, fid: FaceId, eid: springrep::topo::EdgeId) -> bool {
    let e = body.edge(eid);
    if e.is_degenerate() {
        return true;
    }
    let uses = body.edge_uses(eid);
    uses.len() == 2 && body.coedge_face(uses[0]) == fid && body.coedge_face(uses[1]) == fid
}

/// Returns `true` when `body` contains at least one `Surface::Revolution` face.
pub(super) fn has_revolution(body: &Brep) -> bool {
    body.face_ids()
        .any(|id| matches!(body.face(id).surface, Surface::Revolution(_)))
}

/// Returns `true` when any `Surface::Revolution` face carries a non-degenerate `u`-seam
/// edge whose coedge pcurves lie off `u ≡ 0 (mod 2π)`. Parallel-circle `v`-seams and
/// interior slits (where `|Δu| ≉ 2π`) are ignored. External STEP readers reject
/// revolution `u`-seam curves shifted away from `u = 0` / `2π`.
pub(super) fn has_off_seam_revolution(body: &Brep) -> bool {
    for fid in body.face_ids() {
        let f = body.face(fid);
        let Surface::Revolution(rev) = &f.surface else {
            continue;
        };
        let Some(axis) = rev.axis.unit() else {
            continue;
        };
        for &lp in &f.loops {
            for &cid in &body.lp(lp).coedges {
                let eid = body.coedge(cid).edge;
                let e = body.edge(eid);
                if e.is_degenerate() {
                    continue;
                }
                let uses = body.edge_uses(eid);
                // Deduplicate self-seam edges on `fid` by visiting only the first coedge use.
                if uses.len() != 2
                    || uses[0] != cid
                    || body.coedge_face(uses[0]) != fid
                    || body.coedge_face(uses[1]) != fid
                {
                    continue;
                }
                let Some(curve) = &e.curve else {
                    continue;
                };
                let ts: Vec<f64> = (1..=5)
                    .map(|k| e.range.0 + (e.range.1 - e.range.0) * (k as f64 / 6.))
                    .collect();
                let sample_uvs = |c| {
                    if body.coedge(c).reversed {
                        let rev_ts: Vec<f64> = ts.iter().rev().copied().collect();
                        let mut uvs = body.coedge_uvs(c, &rev_ts);
                        uvs.reverse();
                        uvs
                    } else {
                        body.coedge_uvs(c, &ts)
                    }
                };
                let uv0 = sample_uvs(uses[0]);
                let uv1 = sample_uvs(uses[1]);
                if uv0.len() != ts.len() || uv1.len() != ts.len() {
                    continue;
                }
                for ((&t, &u0), &u1) in ts.iter().zip(&uv0).zip(&uv1) {
                    if !(u0.x.is_finite() && u1.x.is_finite()) {
                        continue;
                    }
                    let p = curve.eval(t);
                    let d = p - rev.origin;
                    let r = (d - axis * d.dot(axis)).norm();
                    if r <= LINEAR * 100. {
                        continue;
                    }
                    // Only `u`-seams have coedges separated by `±2π` in `u`.
                    if ((u0.x - u1.x).abs() - TAU).abs() > 0.1 {
                        continue;
                    }
                    let du = u0.x.rem_euclid(TAU);
                    if du.min(TAU - du) > 1e-4 {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// Verify that `body` is a single-shell, strictly axisymmetric full-turn solid
/// containing at least one `Surface::Revolution` face, and extract its symmetry
/// axis and a reference radial meridian direction.
fn axisymmetric_info(body: &Brep) -> Option<AxisymmetricInfo> {
    let mut solids = body.solid_ids();
    let sid = solids.next()?;
    if solids.next().is_some() || body.solid(sid).shells.len() != 1 {
        return None;
    }

    // Seed symmetry axis from the first `Surface::Revolution` face.
    let (raw_origin, raw_axis, seed_fid) = body.face_ids().find_map(|fid| {
        if let Surface::Revolution(r) = &body.face(fid).surface {
            Some((r.origin, r.axis, fid))
        } else {
            None
        }
    })?;
    let axis = raw_axis.unit()?;
    let origin = canonical_origin(raw_origin, axis);

    // Every face must be coaxial and cover a full 2π turn (no partial-sector cuts).
    for fid in body.face_ids() {
        let f = body.face(fid);
        match &f.surface {
            Surface::Revolution(r) => {
                if r.axis.unit()?.dot(axis).abs() < 1. - 1e-10
                    || !is_on_axis(r.origin, origin, axis)
                {
                    return None;
                }
            }
            Surface::Cylinder(c) => {
                if c.frame.z.dot(axis).abs() < 1. - 1e-10
                    || !is_on_axis(c.frame.origin, origin, axis)
                {
                    return None;
                }
            }
            Surface::Cone(c) => {
                if c.frame.z.dot(axis).abs() < 1. - 1e-10
                    || !is_on_axis(c.frame.origin, origin, axis)
                {
                    return None;
                }
            }
            Surface::Sphere(s) => {
                if !is_on_axis(s.frame.origin, origin, axis) {
                    return None;
                }
            }
            Surface::Torus(t) => {
                if t.frame.z.dot(axis).abs() < 1. - 1e-10
                    || !is_on_axis(t.frame.origin, origin, axis)
                {
                    return None;
                }
            }
            Surface::Plane(p) => {
                if p.frame.z.dot(axis).abs() < 1. - 1e-10 {
                    return None;
                }
                for &lp in &f.loops {
                    for &cid in &body.lp(lp).coedges {
                        if !is_full_coaxial_circle(body, body.coedge(cid).edge, origin, axis) {
                            return None;
                        }
                    }
                }
                continue;
            }
            _ => return None,
        }
        // Every boundary edge of a curved axisymmetric face must be a self-seam, pole,
        // or full coaxial circle.
        for &lp in &f.loops {
            for &cid in &body.lp(lp).coedges {
                let eid = body.coedge(cid).edge;
                if !is_self_seam_or_pole(body, fid, eid)
                    && !is_full_coaxial_circle(body, eid, origin, axis)
                {
                    return None;
                }
            }
        }
    }

    // Pick a unit radial vector perpendicular to `axis` from the seed revolution face,
    // preferring self-seam meridian edges over circular boundary rims.
    let f = body.face(seed_fid);
    let pick_radial = |seams_only: bool| -> Option<Vec3> {
        let mut best_rad = Vec3::ZERO;
        let mut best_norm = 0.0f64;
        for &lp in &f.loops {
            for &cid in &body.lp(lp).coedges {
                let eid = body.coedge(cid).edge;
                let e = body.edge(eid);
                if e.is_degenerate() {
                    continue;
                }
                if seams_only && !is_self_seam_or_pole(body, seed_fid, eid) {
                    continue;
                }
                let Some(curve) = &e.curve else { continue };
                for k in 0..=16 {
                    let t = e.range.0 + (e.range.1 - e.range.0) * (k as f64 / 16.);
                    let d = curve.eval(t) - origin;
                    let rad = d - axis * d.dot(axis);
                    let rn = rad.norm();
                    if rn > best_norm {
                        best_norm = rn;
                        best_rad = rad;
                    }
                }
            }
        }
        (best_norm > LINEAR).then(|| best_rad.unit()).flatten()
    };
    let meridian_u = pick_radial(true).or_else(|| pick_radial(false))?;
    Some(AxisymmetricInfo {
        origin,
        axis,
        meridian_u,
    })
}

struct FaceSamples {
    points: Vec<(Vec3, Option<Vec3>)>,
    z_min: f64,
    z_max: f64,
}

/// Pick an interior UV projection hint on `fid` strictly away from any revolution axis
/// so `Surface::project_near` resolves double-cover onto the trimmed half of `fid`.
fn surface_project_hint(body: &Brep, fid: FaceId) -> Option<Vec2> {
    let (lo, hi) = measure::face_uv_bounds(body, fid);
    if !(lo.x.is_finite() && hi.x.is_finite() && lo.y.is_finite() && hi.y.is_finite()) {
        return None;
    }
    let mut hint = Vec2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y));
    let f = body.face(fid);
    if let Surface::Revolution(r) = &f.surface
        && let Some(axis) = r.axis.unit()
    {
        let mut best_r = -1.0f64;
        for k in 0..8 {
            let v = lo.y + (hi.y - lo.y) * (k as f64 + 0.5) / 8.;
            let p = f.surface.eval(hint.x, v);
            let d = p - r.origin;
            let rad = (d - axis * d.dot(axis)).norm();
            if rad > best_r {
                best_r = rad;
                hint.y = v;
            }
        }
    }
    Some(hint)
}

/// Sample trimmed interior points (with outward normals away from poles) and exact
/// axial extent `[z_min, z_max]` for one curved face of an axisymmetric solid.
fn sample_curved_face(body: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> Option<FaceSamples> {
    let raw = measure::face_samples(body, fid, 6);
    if raw.is_empty() {
        return None;
    }
    let (z_min, z_max) = measure::face_extent(body, fid, axis);
    if !z_min.is_finite() || !z_max.is_finite() {
        return None;
    }
    let points = raw
        .into_iter()
        .map(|(p, n)| {
            let d = p - origin;
            let rad = (d - axis * d.dot(axis)).norm();
            let normal = if rad > LINEAR * 100. { n.unit() } else { None };
            (p, normal)
        })
        .collect();
    Some(FaceSamples {
        points,
        z_min,
        z_max,
    })
}

fn planar_loop_radii(body: &Brep, fid: FaceId) -> Option<Vec<f64>> {
    let f = body.face(fid);
    let mut radii = Vec::with_capacity(f.loops.len());
    for &lp in &f.loops {
        let [cid] = body.lp(lp).coedges.as_slice() else {
            return None;
        };
        let Some(Curve::Circle(c)) = &body.edge(body.coedge(*cid).edge).curve else {
            return None;
        };
        radii.push(c.radius);
    }
    radii.sort_by(f64::total_cmp);
    Some(radii)
}

fn faces_geometrically_equal(
    a: &Brep,
    fa: FaceId,
    b: &Brep,
    fb: FaceId,
    origin: Vec3,
    axis: Vec3,
) -> bool {
    let tol = LINEAR * 10.;
    match (&a.face(fa).surface, &b.face(fb).surface) {
        (Surface::Plane(pa), Surface::Plane(pb)) => {
            let (Some(na), Some(nb)) = (
                outward_plane_normal(a.face(fa)),
                outward_plane_normal(b.face(fb)),
            ) else {
                return false;
            };
            if na.dot(nb) < 1. - 1e-8 {
                return false;
            }
            let za = (pa.frame.origin - origin).dot(axis);
            let zb = (pb.frame.origin - origin).dot(axis);
            if (za - zb).abs() > tol {
                return false;
            }
            let (Some(ra), Some(rb)) = (planar_loop_radii(a, fa), planar_loop_radii(b, fb)) else {
                return false;
            };
            ra.len() == rb.len() && ra.iter().zip(&rb).all(|(x, y)| (x - y).abs() <= tol)
        }
        (Surface::Plane(_), _) | (_, Surface::Plane(_)) => false,
        _ => {
            let (Some(sa), Some(sb)) = (
                sample_curved_face(a, fa, origin, axis),
                sample_curved_face(b, fb, origin, axis),
            ) else {
                return false;
            };
            if (sa.z_min - sb.z_min).abs() > tol || (sa.z_max - sb.z_max).abs() > tol {
                return false;
            }
            let fits_on = |samples: &[(Vec3, Option<Vec3>)], target: &Brep, tfid: FaceId| -> bool {
                let Some(hint) = surface_project_hint(target, tfid) else {
                    return false;
                };
                let tf = target.face(tfid);
                samples.iter().all(|&(p, n_opt)| {
                    // Use `project_near` with an interior off-axis UV hint so double-covered
                    // surfaces (e.g. `Surface::Revolution` of an axis-crossing ellipse, cones,
                    // spindle tori) always project onto `tfid`'s trimmed sheet and orientation.
                    let uv = tf.surface.project_near(p, hint);
                    if tf.surface.eval(uv.x, uv.y).dist(p) > tol {
                        return false;
                    }
                    if let Some(na) = n_opt {
                        let mut nb = tf.surface.normal(uv.x, uv.y);
                        if tf.reversed {
                            nb = -nb;
                        }
                        let Some(nb) = nb.unit() else {
                            return false;
                        };
                        if na.dot(nb) < 1. - 1e-5 {
                            return false;
                        }
                    }
                    true
                })
            };
            fits_on(&sa.points, b, fb) && fits_on(&sb.points, a, fa)
        }
    }
}

fn match_geometrically_equal_faces(
    a: &Brep,
    b: &Brep,
    origin: Vec3,
    axis: Vec3,
) -> Option<Vec<(FaceId, FaceId)>> {
    let a_faces: Vec<FaceId> = a.face_ids().collect();
    let b_faces: Vec<FaceId> = b.face_ids().collect();
    if a_faces.len() != b_faces.len() {
        return None;
    }
    let mut used = vec![false; b_faces.len()];
    let mut pairs = Vec::with_capacity(a_faces.len());
    for &fa in &a_faces {
        let pos = b_faces.iter().enumerate().position(|(i, &fb)| {
            !used[i] && faces_geometrically_equal(a, fa, b, fb, origin, axis)
        })?;
        used[pos] = true;
        pairs.push((fa, b_faces[pos]));
    }
    Some(pairs)
}

/// If `a` and `b` are valid coaxial full-turn axisymmetric solids representing the
/// exact same 3D point set (differing only in starting meridian angle), evaluate
/// `Add`, `Intersect`, or `Cut` analytically without invoking coincident-seam SSI.
pub(super) fn coaxial_congruent_boolean(a: &Brep, b: &Brep, op: Boolean) -> Option<Brep> {
    let info_a = axisymmetric_info(a)?;
    let info_b = axisymmetric_info(b)?;
    if info_a.axis.dot(info_b.axis).abs() < 1. - 1e-10
        || !is_on_axis(info_b.origin, info_a.origin, info_a.axis)
    {
        return None;
    }
    if a.face_ids().count() != b.face_ids().count() {
        return None;
    }
    let (aa, va) = measure::area_and_volume(a);
    let (ab, vb) = measure::area_and_volume(b);
    let diag = measure::bbox(a).diagonal().max(1.);
    if (va - vb).abs() > LINEAR * aa.max(1.) * 10. || (aa - ab).abs() > LINEAR * diag * 100. {
        return None;
    }
    if !each_solid_valid(a) || !each_solid_valid(b) {
        return None;
    }

    // Align `b`'s reference meridian onto `+info_a.meridian_u` (and `-info_a.meridian_u`
    // in case the profile was revolved from the opposite half-plane).
    for target_u in [info_a.meridian_u, -info_a.meridian_u] {
        let sin_a = info_b.meridian_u.cross(target_u).dot(info_a.axis);
        let cos_a = info_b.meridian_u.dot(target_u);
        let angle = sin_a.atan2(cos_a);
        let mut b_rot = b.clone();
        if angle.abs() > 1e-12 {
            b_rot.transform(&Transform::rotation(info_a.origin, info_a.axis, angle));
        }
        if let Some(pairs) = match_geometrically_equal_faces(a, &b_rot, info_a.origin, info_a.axis)
        {
            return match op {
                Boolean::Add | Boolean::Intersect => {
                    let a_bad = has_off_seam_revolution(a);
                    let b_bad = has_off_seam_revolution(b);
                    if a_bad && b_bad {
                        return None;
                    }
                    let mut out = if a_bad { b.clone() } else { a.clone() };
                    for (fa, fb) in pairs {
                        let (keep, other_body, other_fid) =
                            if a_bad { (fb, a, fa) } else { (fa, b, fb) };
                        let mut merged = out.face(keep).names.clone();
                        merged.extend(other_body.face(other_fid).names.iter().cloned());
                        out.set_face_names(keep, merged);
                    }
                    Some(out)
                }
                Boolean::Cut => Some(Brep::new()),
            };
        }
    }
    None
}

/// Recover a failed or invalid Boolean when at least one operand is a strictly
/// axisymmetric full-turn solid of revolution by rotating its invariant seam away
/// from the collision.
pub(super) fn recover_revolution_boolean(
    a: &Brep,
    b: &Brep,
    op: Boolean,
    require_non_empty: bool,
    run: impl Fn(&Brep, &Brep, Boolean) -> StepResult<Brep>,
) -> Option<Brep> {
    let a_non_empty = a.solid_ids().next().is_some();
    let b_non_empty = b.solid_ids().next().is_some();
    let (aa, va) = if a_non_empty {
        measure::area_and_volume(a)
    } else {
        (0., 0.)
    };
    let (ab, vb) = if b_non_empty {
        measure::area_and_volume(b)
    } else {
        (0., 0.)
    };
    let vol_tol = LINEAR * (aa + ab).max(1.) * 100.;
    let must_keep = require_non_empty || (op == Boolean::Add && (a_non_empty || b_non_empty));

    let valid_result = |out: &Brep| -> bool {
        if out.solid_ids().next().is_none() {
            return !must_keep;
        }
        if !each_solid_valid(out) || has_off_seam_revolution(out) {
            return false;
        }
        let vo = measure::volume(out);
        if !vo.is_finite() || vo <= 0. {
            return false;
        }
        match op {
            Boolean::Add => vo + vol_tol >= va.max(vb) && vo <= va + vb + vol_tol,
            Boolean::Cut => vo <= va + vol_tol,
            Boolean::Intersect => vo <= va.min(vb) + vol_tol,
        }
    };

    let info_a = axisymmetric_info(a);
    let info_b = axisymmetric_info(b);

    // If both are coaxial, try non-coincident seam offsets first so seams never collide.
    if let (Some(ia), Some(ib)) = (&info_a, &info_b)
        && ia.axis.dot(ib.axis).abs() >= 1. - 1e-10
        && is_on_axis(ib.origin, ia.origin, ia.axis)
    {
        let align = ib
            .meridian_u
            .cross(ia.meridian_u)
            .dot(ia.axis)
            .atan2(ib.meridian_u.dot(ia.meridian_u));
        for delta in [align + FRAC_PI_2, align + FRAC_PI_3, align + 0.7] {
            let mut b_rot = b.clone();
            b_rot.transform(&Transform::rotation(ia.origin, ia.axis, delta));
            if let Ok(out) = run(a, &b_rot, op)
                && valid_result(&out)
            {
                return Some(out);
            }
        }
    }

    if let Some(ib) = &info_b {
        for angle in [FRAC_PI_2, FRAC_PI_3, 0.7] {
            let mut b_rot = b.clone();
            b_rot.transform(&Transform::rotation(ib.origin, ib.axis, angle));
            if let Ok(out) = run(a, &b_rot, op)
                && valid_result(&out)
            {
                return Some(out);
            }
        }
    }

    if let Some(ia) = &info_a {
        for angle in [FRAC_PI_2, FRAC_PI_3, 0.7] {
            let mut a_rot = a.clone();
            a_rot.transform(&Transform::rotation(ia.origin, ia.axis, angle));
            if let Ok(out) = run(&a_rot, b, op)
                && valid_result(&out)
            {
                return Some(out);
            }
        }
    }

    None
}

#[derive(Clone, Copy)]
enum MeridianSeg {
    Line {
        a: Vec2,
        b: Vec2,
    },
    Arc {
        c: Vec2,
        r: f64,
        a0: f64,
        sweep: f64,
    },
}

impl MeridianSeg {
    fn start(self) -> Vec2 {
        match self {
            Self::Line { a, .. } => a,
            Self::Arc { c, r, a0, .. } => c + Vec2::new(a0.cos(), a0.sin()) * r,
        }
    }
    fn end(self) -> Vec2 {
        match self {
            Self::Line { b, .. } => b,
            Self::Arc { c, r, a0, sweep } => {
                let t = a0 + sweep;
                c + Vec2::new(t.cos(), t.sin()) * r
            }
        }
    }
    fn eval(self, u: f64) -> Vec2 {
        match self {
            Self::Line { a, b } => a + (b - a) * u,
            Self::Arc { c, r, a0, sweep } => {
                let t = a0 + sweep * u;
                c + Vec2::new(t.cos(), t.sin()) * r
            }
        }
    }
    fn reversed(self) -> Self {
        match self {
            Self::Line { a, b } => Self::Line { a: b, b: a },
            Self::Arc { c, r, a0, sweep } => Self::Arc {
                c,
                r,
                a0: a0 + sweep,
                sweep: -sweep,
            },
        }
    }
    fn signed_area(self) -> f64 {
        let a = self.start();
        let b = self.end();
        let tri = 0.5 * (a.x * b.y - a.y * b.x);
        match self {
            Self::Line { .. } => tri,
            Self::Arc { r, sweep, .. } => tri + 0.5 * r * r * (sweep - sweep.sin()),
        }
    }
    fn dist_to(self, p: Vec2) -> f64 {
        match self {
            Self::Line { a, b } => {
                let ab = b - a;
                let len2 = ab.dot(ab);
                if len2 <= 1e-24 {
                    return p.dist(a);
                }
                let t = ((p - a).dot(ab) / len2).clamp(0., 1.);
                p.dist(a + ab * t)
            }
            Self::Arc { c, r, a0, sweep } => {
                let d = p - c;
                let norm = d.norm();
                if norm > 1e-12 {
                    let ang = d.y.atan2(d.x);
                    let delta = if sweep > 0. {
                        (ang - a0).rem_euclid(TAU)
                    } else {
                        -((a0 - ang).rem_euclid(TAU))
                    };
                    if (sweep > 0. && delta <= sweep) || (sweep < 0. && delta >= sweep) {
                        return (norm - r).abs();
                    }
                }
                p.dist(self.start()).min(p.dist(self.end()))
            }
        }
    }
}

#[derive(Clone, Copy)]
enum OffsetCarrier {
    Line { a: Vec2, dir: Vec2 },
    Circle { c: Vec2, r: f64, ccw: bool },
}

fn intersect_axis(carrier: OffsetCarrier, ref_pt: Vec2) -> Option<Vec2> {
    match carrier {
        OffsetCarrier::Line { a, dir } => {
            if dir.x.abs() <= 1e-12 {
                return None;
            }
            let t = -a.x / dir.x;
            Some(Vec2::new(0., a.y + t * dir.y))
        }
        OffsetCarrier::Circle { c, r, .. } => {
            let disc = r * r - c.x * c.x;
            if disc <= LINEAR * LINEAR {
                return None;
            }
            let dy = disc.sqrt();
            let p1 = Vec2::new(0., c.y + dy);
            let p2 = Vec2::new(0., c.y - dy);
            Some(if p1.dist(ref_pt) <= p2.dist(ref_pt) {
                p1
            } else {
                p2
            })
        }
    }
}

fn intersect_carriers(c0: OffsetCarrier, c1: OffsetCarrier, hint: Vec2) -> Option<Vec2> {
    let mut cands = Vec::new();
    match (c0, c1) {
        (OffsetCarrier::Line { a: a0, dir: d0 }, OffsetCarrier::Line { a: a1, dir: d1 }) => {
            let denom = d0.x * d1.y - d0.y * d1.x;
            if denom.abs() > 1e-12 {
                let rhs = a1 - a0;
                let t = (rhs.x * d1.y - rhs.y * d1.x) / denom;
                cands.push(a0 + d0 * t);
            }
        }
        (OffsetCarrier::Line { a, dir }, OffsetCarrier::Circle { c, r, .. })
        | (OffsetCarrier::Circle { c, r, .. }, OffsetCarrier::Line { a, dir }) => {
            let f = a - c;
            let b = f.dot(dir);
            let disc = b * b - (f.dot(f) - r * r);
            if disc >= -1e-9 * r.max(1.) {
                let s = disc.max(0.).sqrt();
                cands.push(a + dir * (-b + s));
                cands.push(a + dir * (-b - s));
            }
        }
        (
            OffsetCarrier::Circle { c: c0, r: r0, .. },
            OffsetCarrier::Circle { c: c1, r: r1, .. },
        ) => {
            let delta = c1 - c0;
            let d = delta.norm();
            if d > 1e-12 && d <= r0 + r1 + 1e-7 && d >= (r0 - r1).abs() - 1e-7 {
                let a = (r0 * r0 - r1 * r1 + d * d) / (2. * d);
                let h2 = r0 * r0 - a * a;
                if h2 >= -1e-9 * r0.max(1.) {
                    let h = h2.max(0.).sqrt();
                    let u = delta / d;
                    let mid = c0 + u * a;
                    let perp = Vec2::new(-u.y, u.x);
                    cands.push(mid + perp * h);
                    cands.push(mid - perp * h);
                }
            }
        }
    }
    cands
        .into_iter()
        .min_by(|p, q| p.dist(hint).total_cmp(&q.dist(hint)))
}

/// Exact analytic inward-parallel meridian cavity fallback for closed `shell(wall: d)`
/// on full-turn line-and-arc revolutions (e.g. tangent two-arc egg/ogive revolutions
/// whose inner meridian meets the axis at a pointed pole, #211).
pub(super) fn closed_shell_cavity(
    solid: &Brep,
    first: &crate::ir::SweepFeature,
    wall: f64,
    name: &str,
) -> Option<StepResult<Brep>> {
    use crate::ir::{Edge, Motion, Section};
    use springrep::math::Frame;
    use springrep::profile::{NamedSegment, Profile};

    let Motion::Revolve {
        ref placement,
        origin,
        direction,
        radians,
    } = first.motion
    else {
        return None;
    };
    if (radians.abs() - TAU).abs() > 1e-9 || wall <= LINEAR {
        return None;
    }
    let Section::Contours(islands) = &first.section else {
        return None;
    };
    if islands.len() != 1 || islands[0].len() != 1 {
        return None;
    }
    let orig = Vec2::new(origin[0], origin[1]);
    let unit2 = |v: Vec2| {
        let n = v.norm();
        (n > 1e-12 && n.is_finite()).then(|| v / n)
    };
    let e_z = unit2(Vec2::new(direction[0], direction[1]))?;
    let mut e_r = Vec2::new(e_z.y, -e_z.x);
    let to_rz = |p: [f64; 2], er: Vec2| -> Vec2 {
        let d = Vec2::new(p[0], p[1]) - orig;
        Vec2::new(d.dot(er), d.dot(e_z))
    };
    let mut min_r = f64::INFINITY;
    let mut max_r = f64::NEG_INFINITY;
    for edge in &islands[0][0] {
        match *edge {
            Edge::Line(a, b) => {
                for p in [a, b] {
                    let r = to_rz(p, e_r).x;
                    min_r = min_r.min(r);
                    max_r = max_r.max(r);
                }
            }
            Edge::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                for k in 0..=4 {
                    let t = start + sweep * (k as f64 / 4.);
                    let p = [center[0] + radius * t.cos(), center[1] + radius * t.sin()];
                    let r = to_rz(p, e_r).x;
                    min_r = min_r.min(r);
                    max_r = max_r.max(r);
                }
            }
            _ => return None,
        }
    }
    if min_r < -LINEAR && max_r > LINEAR {
        return None;
    }
    if min_r < -LINEAR {
        e_r = -e_r;
    }
    let det = e_r.x * e_z.y - e_r.y * e_z.x;
    let mut loop_segs: Vec<MeridianSeg> = Vec::new();
    for edge in &islands[0][0] {
        match *edge {
            Edge::Line(a, b) => {
                let pa = to_rz(a, e_r);
                let pb = to_rz(b, e_r);
                if pa.dist(pb) > LINEAR {
                    loop_segs.push(MeridianSeg::Line { a: pa, b: pb });
                }
            }
            Edge::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let c = to_rz(center, e_r);
                let p0 = to_rz(
                    [
                        center[0] + radius * start.cos(),
                        center[1] + radius * start.sin(),
                    ],
                    e_r,
                );
                let a0 = (p0.y - c.y).atan2(p0.x - c.x);
                let s = if det >= 0. { sweep } else { -sweep };
                loop_segs.push(MeridianSeg::Arc {
                    c,
                    r: radius,
                    a0,
                    sweep: s,
                });
            }
            _ => return None,
        }
    }
    let area: f64 = loop_segs.iter().map(|s| s.signed_area()).sum();
    if area.abs() <= LINEAR {
        return None;
    }
    if area < 0. {
        loop_segs.reverse();
        for s in &mut loop_segs {
            *s = s.reversed();
        }
    }

    // Extract the single contiguous non-axis meridian chain from bottom pole to top pole.
    let is_axis_seg = |s: MeridianSeg| matches!(s, MeridianSeg::Line { a, b } if a.x.abs() <= LINEAR && b.x.abs() <= LINEAR);
    let n = loop_segs.len();
    let mut outer = Vec::new();
    if let Some(axis_idx) = loop_segs.iter().position(|&s| is_axis_seg(s)) {
        for k in 1..n {
            let s = loop_segs[(axis_idx + k) % n];
            if is_axis_seg(s) {
                return None;
            }
            outer.push(s);
        }
    } else {
        // Loop already closes on axis without an explicit axis edge (rare); rotate to start on axis.
        let start_idx = loop_segs.iter().position(|s| s.start().x.abs() <= LINEAR)?;
        for k in 0..n {
            outer.push(loop_segs[(start_idx + k) % n]);
        }
    }
    if outer.is_empty()
        || outer.first()?.start().x.abs() > LINEAR
        || outer.last()?.end().x.abs() > LINEAR
        || outer.first()?.start().dist(outer.last()?.end()) <= LINEAR
    {
        return None;
    }

    // Compute exact inward offset carrier + un-trimmed offset endpoints for each segment.
    let mut carriers = Vec::with_capacity(outer.len());
    let mut raw_ends = Vec::with_capacity(outer.len());
    for &seg in &outer {
        match seg {
            MeridianSeg::Line { a, b } => {
                let d = unit2(b - a)?;
                let n_in = Vec2::new(-d.y, d.x);
                let oa = a + n_in * wall;
                let ob = b + n_in * wall;
                carriers.push(OffsetCarrier::Line { a: oa, dir: d });
                raw_ends.push((oa, ob));
            }
            MeridianSeg::Arc { c, r, a0, sweep } => {
                let r_in = if sweep > 0. { r - wall } else { r + wall };
                if r_in <= LINEAR {
                    return None;
                }
                let t1 = a0 + sweep;
                let oa = c + Vec2::new(a0.cos(), a0.sin()) * r_in;
                let ob = c + Vec2::new(t1.cos(), t1.sin()) * r_in;
                carriers.push(OffsetCarrier::Circle {
                    c,
                    r: r_in,
                    ccw: sweep > 0.,
                });
                raw_ends.push((oa, ob));
            }
        }
    }

    // Compute inner vertices: start pole on r=0, interior joins, end pole on r=0.
    // Break pole tie-breaks against a slightly interior point so concave arcs tangent
    // to the axis pick the interior pole rather than the exterior one.
    let mut verts = Vec::with_capacity(outer.len() + 1);
    let p_start = intersect_axis(carriers[0], outer[0].eval(1e-3))?;
    verts.push(p_start);
    for i in 1..outer.len() {
        let prev_end = raw_ends[i - 1].1;
        let next_start = raw_ends[i].0;
        let v = if prev_end.dist(next_start) <= 1e-6 {
            (prev_end + next_start) * 0.5
        } else {
            let hint = (prev_end + next_start) * 0.5;
            intersect_carriers(carriers[i - 1], carriers[i], hint)?
        };
        if v.x <= LINEAR {
            return None;
        }
        verts.push(v);
    }
    let p_end = intersect_axis(*carriers.last()?, outer.last()?.eval(1. - 1e-3))?;
    verts.push(p_end);
    if p_end.y <= p_start.y + LINEAR {
        return None;
    }

    // Build trimmed inner meridian segments in (r, z) and validate clearance from outer meridian.
    let mut inner_rz = Vec::with_capacity(outer.len());
    for i in 0..outer.len() {
        let a = verts[i];
        let b = verts[i + 1];
        if a.dist(b) <= LINEAR {
            return None;
        }
        let seg = match carriers[i] {
            OffsetCarrier::Line { dir, .. } => {
                if (b - a).dot(dir) <= LINEAR {
                    return None;
                }
                MeridianSeg::Line { a, b }
            }
            OffsetCarrier::Circle { c, r, ccw } => {
                let a0 = (a.y - c.y).atan2(a.x - c.x);
                let a1 = (b.y - c.y).atan2(b.x - c.x);
                let sweep = if ccw {
                    (a1 - a0).rem_euclid(TAU)
                } else {
                    -((a0 - a1).rem_euclid(TAU))
                };
                let orig_sweep = match outer[i] {
                    MeridianSeg::Arc { sweep: s, .. } => s.abs(),
                    MeridianSeg::Line { .. } => return None,
                };
                if sweep.abs() <= 1e-9
                    || sweep.abs() >= TAU - 1e-6
                    || sweep.abs() > orig_sweep + std::f64::consts::PI * 0.5
                {
                    return None;
                }
                MeridianSeg::Arc { c, r, a0, sweep }
            }
        };
        for k in 0..=8 {
            let pt = seg.eval(k as f64 / 8.);
            if k > 0 && k < 8 && pt.x <= LINEAR {
                return None;
            }
            let min_d = outer
                .iter()
                .map(|o| o.dist_to(pt))
                .fold(f64::INFINITY, f64::min);
            if min_d < wall - 1e-4 {
                return None;
            }
        }
        inner_rz.push(seg);
    }

    // Map inner meridian back to sketch (u, v) and build the cavity Profile.
    let to_uv = |p: Vec2| orig + e_r * p.x + e_z * p.y;
    let mut profile_edges = Vec::with_capacity(inner_rz.len() + 1);
    for seg in &inner_rz {
        match *seg {
            MeridianSeg::Line { a, b } => {
                profile_edges.push(NamedSegment::line(
                    to_uv(a),
                    to_uv(b),
                    springrep::topo::FaceName::INNER,
                ));
            }
            MeridianSeg::Arc { c, r, a0: _, sweep } => {
                let cu = to_uv(c);
                let pu = to_uv(seg.start());
                let uv_a0 = (pu.y - cu.y).atan2(pu.x - cu.x);
                let uv_sweep = if det >= 0. { sweep } else { -sweep };
                profile_edges.push(NamedSegment::arc(
                    cu,
                    r,
                    uv_a0,
                    uv_sweep,
                    springrep::topo::FaceName::INNER,
                ));
            }
        }
    }
    profile_edges.push(NamedSegment::line(to_uv(p_end), to_uv(p_start), "axis"));

    let build = || -> StepResult<Brep> {
        let profile = Profile::outline(profile_edges).normalized()?;
        let base_world = if let Some(f) = placement {
            let z = Vec3::new(f.z[0], f.z[1], f.z[2]);
            let o = Vec3::new(f.origin[0], f.origin[1], f.origin[2]) + z * first.base;
            Frame::new(o, z, Vec3::new(f.x[0], f.x[1], f.x[2]))?
        } else {
            let w = first.plane.world([0., 0.], first.base);
            let z = first.plane.world([0., 0.], 1.);
            let x = first.plane.world([1., 0.], 0.);
            Frame::new(
                Vec3::new(w[0], w[1], w[2]),
                Vec3::new(z[0], z[1], z[2]),
                Vec3::new(x[0], x[1], x[2]),
            )?
        };
        let (base, xform) = if placement.is_some() {
            let local = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X)?;
            let (x, y, z) = (base_world.x, base_world.y, base_world.z);
            let t = Transform::rigid(
                [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]],
                base_world.origin,
            )?;
            (local, Some(t))
        } else {
            (base_world, None)
        };
        let axis_origin_3d = base.origin + base.x * origin[0] + base.y * origin[1];
        let axis_dir_3d = (base.x * direction[0] + base.y * direction[1])
            .unit()
            .ok_or("zero revolution axis")?;
        let mut cavity =
            springrep::sweep::revolve(&profile, &base, axis_origin_3d, axis_dir_3d, TAU, name)?;
        if let Some(t) = xform {
            cavity.transform(&t);
        }
        if !springrep::check::check(&cavity).is_empty() {
            return Err("invalid revolution cavity".into());
        }
        let v_solid = measure::volume(solid);
        let a_solid = measure::area(solid);
        let v_cav = measure::volume(&cavity);
        if v_cav <= LINEAR || v_cav >= v_solid - LINEAR {
            return Err("degenerate revolution cavity".into());
        }
        let out = springrep::boolean::difference(solid, &cavity)?;
        if !springrep::check::check(&out).is_empty() {
            return Err("invalid shelled revolution".into());
        }
        if (measure::volume(&out) - (v_solid - v_cav)).abs() > LINEAR * a_solid.max(1.) * 10. {
            return Err("shelled revolution volume mismatch".into());
        }
        Ok(out)
    };
    Some(build())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tilted_spheroid(angle: f64, a_diam: f64, b_diam: f64, flip_axis: bool) -> Brep {
        let cross = |u: [f64; 3], v: [f64; 3]| {
            [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ]
        };
        let unit = |v: [f64; 3]| {
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            [v[0] / n, v[1] / n, v[2] / n]
        };
        let raw_y = unit([-0.2, 0.9, 0.35]);
        let y_axis = if flip_axis {
            [-raw_y[0], -raw_y[1], -raw_y[2]]
        } else {
            raw_y
        };
        let u0 = unit(cross(y_axis, [0., 0., 1.]));
        let w0 = unit(cross(y_axis, u0));
        let (s, c) = angle.sin_cos();
        let x = [
            u0[0] * c + w0[0] * s,
            u0[1] * c + w0[1] * s,
            u0[2] * c + w0[2] * s,
        ];
        let z = unit(cross(x, y_axis));
        let src = format!(
            r#"partdown 2 part "S" {{
  sketch s on place(origin: [1.5, -2.25, 0.75], z: [{:.16}, {:.16}, {:.16}], x: [{:.16}, {:.16}, {:.16}]) {{
    p = ellipse({a_diam}, {b_diam}) & rect({}, {b_diam}, center: [{}, 0])
  }}
  solid0 = revolve(s, axis: y, at: 0)
}}
"#,
            z[0],
            z[1],
            z[2],
            x[0],
            x[1],
            x[2],
            a_diam / 2.,
            a_diam / 4.
        );
        let parsed = crate::parse(&src).unwrap();
        let compiled = crate::compile(&parsed, &Default::default()).unwrap();
        crate::step::build(compiled.model()).unwrap()
    }

    #[test]
    fn coaxial_congruent_boolean_hits_analytic_path_on_rotated_spheroids() {
        let a = tilted_spheroid(0.25, 12., 6., false);
        let b = tilted_spheroid(1.75, 12., 6., false);
        let b_flip = tilted_spheroid(2.1, 12., 6., true);
        let smaller = tilted_spheroid(1.75, 10., 6., false);

        for (lhs, rhs) in [(&a, &b), (&b, &a), (&a, &b_flip)] {
            for op in [Boolean::Intersect, Boolean::Add] {
                let out = coaxial_congruent_boolean(lhs, rhs, op)
                    .expect("congruent tilted spheroids must hit analytic path");
                assert!(!has_off_seam_revolution(&out));
                assert!(each_solid_valid(&out));
            }
            let cut = coaxial_congruent_boolean(lhs, rhs, Boolean::Cut)
                .expect("congruent tilted spheroids cut must hit analytic path");
            assert!(cut.solid_ids().next().is_none());
        }
        assert!(coaxial_congruent_boolean(&a, &smaller, Boolean::Intersect).is_none());
    }

    #[test]
    fn closed_meridian_torus_and_partial_revolution_are_not_flagged_off_seam() {
        let build_src = |src: &str| {
            let parsed = crate::parse(src).unwrap();
            let compiled = crate::compile(&parsed, &Default::default()).unwrap();
            crate::step::build(compiled.model()).unwrap()
        };

        // Closed meridian offset from axis has both a meridian u-seam and a parallel circle v-seam.
        let torus = build_src(
            r#"partdown 2 part "EllipticTorus" {
  sketch s on xy { e = ellipse(4, 2, center: [10, 0]) }
  ring = revolve(s, axis: y, at: 0)
}"#,
        );
        assert!(has_revolution(&torus));
        assert!(
            !has_off_seam_revolution(&torus),
            "valid closed-meridian revolution must not be flagged off-seam on its v-seam"
        );

        // Cutting a slot through the elliptic torus remains valid and clean on STEP round-trip.
        let notched = build_src(
            r#"partdown 2 part "NotchedTorus" {
  sketch s on xy { e = ellipse(4, 2, center: [10, 0]) }
  ring = revolve(s, axis: y, at: 0)
  sketch c on xy { b = rect(6, 6, center: [10, 0]) }
  notch = cut(c, depth: 4, from: -2)
}"#,
        );
        assert!(each_solid_valid(&notched));
        assert!(!has_off_seam_revolution(&notched));

        // Partial-sector revolution must also pass without false positives.
        let partial = build_src(
            r#"partdown 2 part "HalfSpheroid" {
  sketch s on xy { p = ellipse(12, 6) & rect(6, 6, center: [3, 0]) }
  half = revolve(s, axis: y, at: 0, angle: 180 deg)
}"#,
        );
        assert!(has_revolution(&partial));
        assert!(!has_off_seam_revolution(&partial));
        assert!(axisymmetric_info(&partial).is_none());
    }

    #[test]
    fn off_seam_revolution_detects_general_and_pi_u_shifts() {
        use std::f64::consts::PI;

        // 1. Raw SSI intersection of two rotated tilted spheroids produces an off-seam u-seam.
        let a = tilted_spheroid(0.25, 12., 6., false);
        let b = tilted_spheroid(1.25, 12., 6., false);
        assert!(!has_off_seam_revolution(&a));
        let raw_hit = [(&a, &b), (&b, &a)].iter().any(|(lhs, rhs)| {
            springrep::boolean::intersection(lhs, rhs)
                .is_ok_and(|raw| has_off_seam_revolution(&raw))
        });
        assert!(raw_hit, "expected raw rotated-spheroid SSI to go off-seam");

        // 2. Explicit u-seam shifted by both `1.0 rad` and exact `π` on a full-ellipse
        //    barrel (`Surface::Revolution(Curve::Ellipse)` bounded by two caps, no poles).
        let barrel_src = r#"partdown 2 part "Barrel" {
  sketch s on xy {
    p = ellipse(12, 8) & rect(6, 4, center: [3, 0])
  }
  b = revolve(s, axis: y, at: 0)
}"#;
        let barrel = {
            let p = crate::parse(barrel_src).unwrap();
            let c = crate::compile(&p, &Default::default()).unwrap();
            crate::step::build(c.model()).unwrap()
        };
        assert!(!has_off_seam_revolution(&barrel));
        let rev_fid = barrel
            .face_ids()
            .find(|&id| matches!(barrel.face(id).surface, Surface::Revolution(_)))
            .expect("expected Surface::Revolution face");
        let (origin, axis) = match &barrel.face(rev_fid).surface {
            Surface::Revolution(r) => (r.origin, r.axis.unit().unwrap()),
            _ => unreachable!(),
        };

        for shift in [1.0_f64, PI] {
            let rot = Transform::rotation(origin, axis, -shift);
            let mut pieces = Vec::new();
            for fid in barrel.face_ids() {
                let f = barrel.face(fid);
                let surf = if fid == rev_fid {
                    f.surface.transformed(&rot)
                } else {
                    f.surface.clone()
                };
                let mut loops = Vec::new();
                for &lp in &f.loops {
                    let mut spans = Vec::new();
                    for &cid in &barrel.lp(lp).coedges {
                        let co = barrel.coedge(cid);
                        let e = barrel.edge(co.edge);
                        if let Some(c) = &e.curve {
                            let (t0, t1) = if co.reversed {
                                (e.range.1, e.range.0)
                            } else {
                                (e.range.0, e.range.1)
                            };
                            spans.push(springrep::sew::Span {
                                curve: c.clone(),
                                t0,
                                t1,
                            });
                        }
                    }
                    loops.push(spans);
                }
                pieces.push(springrep::sew::Piece::bounded(surf, loops, "off"));
            }
            let sewn = springrep::sew::sew(&pieces, LINEAR, "off")
                .expect("expected off-seam barrel to sew");
            assert!(
                has_off_seam_revolution(&sewn),
                "expected off-seam detection for u shift = {shift}"
            );
        }
    }

    #[test]
    fn faces_geometrically_equal_handles_high_eccentricity_reversed_and_asymmetric_vases() {
        // 1. High-eccentricity 20:1 oblate spheroid: analytic Curve::Ellipse vs STEP-roundtripped
        //    Curve::Nurbs twin must still match via `project_near`.
        let flat_a = tilted_spheroid(0.3, 40., 2., false);
        let flat_b = tilted_spheroid(1.6, 40., 2., false);
        let step = springrep::step::write(&flat_b, "flat").unwrap();
        let flat_b_nurbs = springrep::step::read_part(step.as_bytes(), "flat").unwrap();
        assert!(
            coaxial_congruent_boolean(&flat_a, &flat_b_nurbs, Boolean::Intersect).is_some(),
            "20:1 oblate spheroid analytic vs STEP-roundtripped NURBS twin must match"
        );

        // 2. Thin flat oblate spheroid (100:1) vs an opposite-oriented inner cavity face on the
        //    exact same surface must be rejected by `faces_geometrically_equal`.
        let src_cavity = r#"partdown 2 part "Cavity" {
  sketch b on xy { r = rect(60, 60) }
  box0 = extrude(b, 10, from: -5)
  sketch s on xy { p = ellipse(40, 0.4) & rect(20, 0.4, center: [10, 0]) }
  cav = cut(s, axis: y, at: 0)
}"#;
        let cavity_brep = {
            let p = crate::parse(src_cavity).unwrap();
            let c = crate::compile(&p, &Default::default()).unwrap();
            crate::step::build(c.model()).unwrap()
        };
        let solid_thin = {
            let p = crate::parse(
                r#"partdown 2 part "Thin" {
  sketch s on xy { p = ellipse(40, 0.4) & rect(20, 0.4, center: [10, 0]) }
  s0 = revolve(s, axis: y, at: 0)
}"#,
            )
            .unwrap();
            let c = crate::compile(&p, &Default::default()).unwrap();
            crate::step::build(c.model()).unwrap()
        };
        let fa = solid_thin.face_ids().next().unwrap();
        let fb_cav = cavity_brep
            .face_ids()
            .find(|&id| matches!(cavity_brep.face(id).surface, Surface::Revolution(_)))
            .expect("expected inward revolution cavity face");
        let ia = axisymmetric_info(&solid_thin).unwrap();
        assert!(
            !faces_geometrically_equal(&solid_thin, fa, &cavity_brep, fb_cav, ia.origin, ia.axis),
            "outward thin spheroid face must never match opposite-oriented inner cavity face"
        );

        // 3. Multi-face asymmetric spline vase (rotated & anti-parallel axis matches; axially
        //    inverted z -> -z does NOT match).
        let make_vase = |angle: f64, invert_profile: bool, flip_axis: bool| {
            let (s, c) = angle.sin_cos();
            let (z, x) = if flip_axis {
                ([-s, c, 0.], [c, s, 0.])
            } else {
                ([s, -c, 0.], [c, s, 0.])
            };
            let pts = if invert_profile {
                // Axially inverted vase (wide at y = 0, narrow at y = 6): same volume/bbox,
                // different 3D shape.
                "path([0, 0], line([4, 0]), spline([[3.2, 2], [2.4, 4], [2, 6]]), line([0, 6]))"
            } else if flip_axis {
                // Reversed y-axis: place the same 3D solid (`z ∈ [0, 6]`) using negative local y.
                "path([0, 0], line([2, 0]), spline([[2.4, -2], [3.2, -4], [4, -6]]), line([0, -6]))"
            } else {
                "path([0, 0], line([2, 0]), spline([[2.4, 2], [3.2, 4], [4, 6]]), line([0, 6]))"
            };
            let src = format!(
                r#"partdown 2 part "Vase" {{
  sketch p on place(origin: [0, 0, 0], z: [{:.16}, {:.16}, {:.16}], x: [{:.16}, {:.16}, {:.16}]) {{
    outline = {pts}
  }}
  v = revolve(p, axis: y, at: 0)
}}"#,
                z[0], z[1], z[2], x[0], x[1], x[2]
            );
            let parsed = crate::parse(&src).unwrap();
            let compiled = crate::compile(&parsed, &Default::default()).unwrap();
            crate::step::build(compiled.model()).unwrap()
        };
        let vase_a = make_vase(0.2, false, false);
        let vase_b = make_vase(1.4, false, false);
        let vase_flip = make_vase(1.9, false, true);
        let vase_inv = make_vase(0.2, true, false);
        assert!(coaxial_congruent_boolean(&vase_a, &vase_b, Boolean::Intersect).is_some());
        assert!(coaxial_congruent_boolean(&vase_a, &vase_flip, Boolean::Intersect).is_some());
        assert!(coaxial_congruent_boolean(&vase_a, &vase_inv, Boolean::Intersect).is_none());
    }
}
