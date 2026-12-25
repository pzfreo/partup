use super::*;
use crate::ir::EdgeSet;
use springrep::topo::EdgeId;
pub(super) fn edge(b: &Brep, name: &str, point: [f64; 3]) -> Result6<EdgeId> {
    let p = vector(point);
    let mut matches = b.edge_ids().filter(|&id| {
        let edge = b.edge(id);
        let Some(curve) = &edge.curve else {
            return false;
        };
        let uses = b.edge_uses(id);
        if edge.is_degenerate()
            || uses.len() != 2
            || b.coedge_face(uses[0]) == b.coedge_face(uses[1])
        {
            return false;
        }
        let (a, b) = edge.range;
        let t = curve.project(p, a.min(b), a.max(b));
        curve.eval(t).dist(p) <= springrep::tol::LINEAR
    });
    let id = matches
        .next()
        .ok_or_else(|| format!("{name}: no edge at {point:?}"))?;
    if matches.next().is_some() {
        return Err(format!("{name}: ambiguous edge at {point:?}").into());
    }
    Ok(id)
}

pub(super) fn resolve(b: &Brep, name: &str, set: &EdgeSet<[f64; 3]>) -> Result6<Vec<EdgeId>> {
    use springrep::pick;
    let filter = match set {
        EdgeSet::Near(p) => return Ok(vec![edge(b, name, *p)?]),
        EdgeSet::Faces {
            convex: Some(want), ..
        }
        | EdgeSet::Shared {
            convex: Some(want), ..
        } => Some((
            *want,
            pick::convex_edges(b)?.into_iter().collect::<BTreeSet<_>>(),
        )),
        _ => None,
    };
    let mut selected = vec![];
    for id in b.edge_ids() {
        let &[a, c] = b.edge_uses(id) else { continue };
        let (a, c) = (b.coedge_face(a), b.coedge_face(c));
        if a == c || b.edge(id).is_degenerate() {
            continue;
        }
        let has = |face, feature: &str, lateral: bool| {
            b.face(face).names.iter().any(|n| {
                n.feature == feature && (!lateral || !matches!(n.face.as_str(), "start" | "end"))
            })
        };
        let belongs = |face, group: &crate::ir::FaceGroup| {
            let f = b.face(face);
            if group.0.is_empty() {
                return true;
            }
            let orientation = if let Surface::Plane(p) = &f.surface {
                direction(array(if f.reversed { -p.frame.z } else { p.frame.z }))
            } else {
                None
            };
            group.0.iter().any(|(feature, role)| {
                f.names.iter().any(|n| {
                    if n.feature != *feature {
                        return false;
                    }
                    match role.as_str() {
                        "" => true,
                        "sides" | "walls" => !matches!(n.face.as_str(), "start" | "end"),
                        "start" | "end" => n.face == *role,
                        r => orientation == Some(r),
                    }
                })
            })
        };
        let matches = match set {
            EdgeSet::Faces { first, second, .. } => {
                (belongs(a, first) && belongs(c, second))
                    || (belongs(c, first) && belongs(a, second))
            }
            EdgeSet::Vertical(f) => {
                has(a, f, false)
                    && has(c, f, false)
                    && matches!(&b.edge(id).curve,Some(springrep::geom::Curve::Line(l)) if l.dir.x.hypot(l.dir.y)<1e-10)
            }
            EdgeSet::All(f) => has(a, f, false) && has(c, f, false),
            EdgeSet::Shared {
                first,
                second,
                lateral,
                ..
            } => {
                (has(a, first, *lateral) && has(c, second, *lateral))
                    || (has(c, first, *lateral) && has(a, second, *lateral))
            }
            EdgeSet::Near(_) => unreachable!(),
        };
        if !matches {
            continue;
        }
        if let Some((want, convex)) = &filter {
            if convex.contains(&id) != *want {
                continue;
            }
            // A smooth junction is neither convex nor concave.
            let e = b.edge(id);
            let Some(curve) = &e.curve else { continue };
            let p = curve.eval((e.range.0 + e.range.1) * 0.5);
            let normal = |face| {
                let s = &b.face(face).surface;
                let uv = s.project(p);
                s.normal(uv.x, uv.y)
            };
            if normal(a).cross(normal(c)).norm() <= springrep::tol::ANGULAR {
                continue;
            }
        }
        selected.push(id);
    }
    if selected.is_empty() {
        return Err(format!("{name}: no matching edges").into());
    }
    Ok(selected)
}
