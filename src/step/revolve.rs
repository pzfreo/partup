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
    math::{Transform, Vec3},
    measure,
    tol::LINEAR,
    topo::{Brep, FaceId},
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, TAU};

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
                let tf = target.face(tfid);
                samples.iter().all(|&(p, n_opt)| {
                    let uv = tf.surface.project(p);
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
            return Some(match op {
                Boolean::Add | Boolean::Intersect => {
                    let mut out = a.clone();
                    for (fa, fb) in pairs {
                        let mut merged = out.face(fa).names.clone();
                        merged.extend(b.face(fb).names.iter().cloned());
                        out.set_face_names(fa, merged);
                    }
                    out
                }
                Boolean::Cut => Brep::new(),
            });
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
        if !each_solid_valid(out) {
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
