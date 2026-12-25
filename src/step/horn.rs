//! Recover a failed meridian split at the singular point of a horn torus.
use super::*;

// A box removes precisely half the horn when one outward plane is the
// generating sketch plane and every other half-space contains the torus.
// Reuse the same meridian for a half-turn, retaining the point on the axis.
pub(super) fn half(m: &Model, stock: &Brep, tool: &Brep, cut: &SweepFeature) -> Option<Brep> {
    use std::f64::consts::{PI, TAU};
    let Motion::Revolve {
        placement: None,
        radians,
        ..
    } = m.motion
    else {
        return None;
    };
    if cut.op != Boolean::Cut
        || radians.abs() != TAU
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
    if t.major != t.minor {
        return None;
    }
    let normal = vector(m.plane.world([0., 0.], 1.));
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
            .any(|v| (tool.vertex(v).point - plane.frame.origin).dot(n) > 0.)
        {
            return None;
        }
        let d = (t.frame.origin - plane.frame.origin).dot(n);
        if d == 0. && n.cross(normal).norm() == 0. {
            if split.is_some() {
                return None;
            }
            split = Some((n, f.names.clone()));
        } else if d + t.major * n.cross(t.frame.z).norm() + t.minor > 0. {
            return None;
        }
    }
    let (keep, names) = split?;
    let mut turn = m.first.clone();
    for angle in [PI, -PI] {
        if let Motion::Revolve { radians, .. } = &mut turn.motion {
            *radians = angle;
        }
        let mut body = sweep(&turn, None, None).ok()?;
        let mass = measure::mass_properties(&body);
        if (mass.centre - t.frame.origin).dot(keep) <= 0. {
            continue;
        }
        if !mass.volume.is_finite()
            || body.solid_ids().count() != 1
            || !springrep::check::check(&body).is_empty()
            || (mass.volume - PI * PI * t.major * t.minor * t.minor).abs()
                > springrep::tol::LINEAR * measure::area_and_volume(&body).0
        {
            return None;
        }
        body.rename_faces(|name| {
            if matches!(name.face.as_str(), "start" | "end") {
                names.clone()
            } else {
                BTreeSet::from([name.clone()])
            }
        });
        return Some(body);
    }
    None
}
