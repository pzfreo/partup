//! Recover a failed meridian split at the singular point of a horn torus.
use super::*;

// One meridian plane cuts off a half. A second perpendicular meridian
// cuts off a quadrant. All remaining half-spaces must contain the horn.
pub(super) fn sector(m: &Model, stock: &Brep, tool: &Brep, cut: &SweepFeature) -> Option<Brep> {
    use std::f64::consts::{PI, TAU};
    let Motion::Revolve {
        ref placement,
        radians,
        ..
    } = m.first.motion
    else {
        return None;
    };
    if cut.op != Boolean::Cut
        || (radians.abs() - TAU).abs() > springrep::tol::ANGULAR
        || m.hole.is_some()
        || stock.face_ids().count() != 1
        || tool.solid_ids().count() != 1
        || tool.face_ids().count() != 6
        || tool.vertex_ids().count() != 8
        || tool.edge_ids().count() != 12
        || !tool
            .edge_ids()
            .all(|id| matches!(tool.edge(id).curve, Some(springrep::geom::Curve::Line(_))))
    {
        return None;
    }
    let Surface::Torus(t) = &stock.face(stock.face_ids().next()?).surface else {
        return None;
    };
    if (t.major - t.minor).abs() > springrep::tol::LINEAR {
        return None;
    }
    let normal = vector(
        placement
            .as_ref()
            .map_or_else(|| m.first.plane.world([0., 0.], 1.), |p| p.z),
    );
    let mut cross = None;
    let mut split = None;
    for id in tool.face_ids() {
        let f = tool.face(id);
        let Surface::Plane(plane) = &f.surface else {
            return None;
        };
        let [lp] = f.loops.as_slice() else {
            return None;
        };
        if tool.lp(*lp).coedges.len() != 4 {
            return None;
        }
        let n = if f.reversed {
            -plane.frame.z
        } else {
            plane.frame.z
        };
        // Every face must support the whole cutter. Reject non-convex tools.
        if tool
            .vertex_ids()
            .any(|v| (tool.vertex(v).point - plane.frame.origin).dot(n) > springrep::tol::LINEAR)
        {
            return None;
        }
        let d = (t.frame.origin - plane.frame.origin).dot(n);
        if d.abs() <= springrep::tol::LINEAR && n.cross(normal).norm() <= springrep::tol::ANGULAR {
            if split.is_some() {
                return None;
            }
            split = Some((n, f.names.clone()));
        } else if d.abs() <= springrep::tol::LINEAR
            && n.dot(normal).abs() <= springrep::tol::ANGULAR
            && n.dot(t.frame.z).abs() <= springrep::tol::ANGULAR
        {
            if cross.is_some() {
                return None;
            }
            cross = Some((n, f.names.clone()));
        } else if d + t.major * n.cross(t.frame.z).norm() + t.minor > springrep::tol::LINEAR {
            return None;
        }
    }
    let (keep, names) = split?;
    let mut turn = m.first.clone();
    let span = if cross.is_some() { 1.5 * PI } else { PI };
    for angle in [span, -span] {
        if let Motion::Revolve { radians, .. } = &mut turn.motion {
            *radians = angle;
        }
        let mut body = sweep(&turn, None, None).ok()?;
        let mass = measure::mass_properties(&body);
        let offset = mass.centre - t.frame.origin;
        if offset.dot(keep) <= 0. || cross.as_ref().is_some_and(|(n, _)| offset.dot(*n) <= 0.) {
            continue;
        }
        if !mass.volume.is_finite()
            || body.solid_ids().count() != 1
            || !springrep::check::check(&body).is_empty()
            || (mass.volume - span * PI * t.major * t.minor * t.minor).abs()
                > springrep::tol::LINEAR * measure::area_and_volume(&body).0
        {
            return None;
        }
        body.rename_faces(|name| {
            if name.face == "end"
                && let Some((_, other)) = &cross
            {
                other.clone()
            } else if matches!(name.face.as_str(), "start" | "end") {
                names.clone()
            } else {
                BTreeSet::from([name.clone()])
            }
        });
        return Some(body);
    }
    None
}
