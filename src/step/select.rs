use super::*;
use crate::ir::{EdgeSet, FaceTarget};
use springrep::topo::{EdgeId, FaceId};

pub(crate) fn resolve_face_id(
    b: &Brep,
    name: &str,
    target: &FaceTarget,
    current_body: &str,
) -> crate::Result<FaceId> {
    resolve_face(b, name, target, current_body).map_err(|e| e.0)
}

pub(super) fn resolve_face(
    b: &Brep,
    name: &str,
    target: &FaceTarget,
    current_body: &str,
) -> StepResult<FaceId> {
    match target {
        FaceTarget::Near { feature, point } => {
            let p = vector(*point);
            let feature_filter = (feature != current_body).then_some(feature.as_str());
            let (id, dist) = measure::face_at(b, p).ok_or_else(|| {
                Error::kernel(format!("{name}: no trimmed face at {point:?}"))
                    .with_nearest(crate::inspect::nearest_faces(b, *point, feature_filter, 5))
            })?;
            if dist > springrep::tol::LINEAR {
                return Err(
                    Error::kernel(format!("{name}: no trimmed face at {point:?}"))
                        .with_nearest(crate::inspect::nearest_faces(b, *point, feature_filter, 5))
                        .into(),
                );
            }
            let on_boundary_edge = b.edge_ids().any(|eid| {
                let edge = b.edge(eid);
                let Some(curve) = &edge.curve else {
                    return false;
                };
                if edge.is_degenerate() {
                    return false;
                }
                let uses = b.edge_uses(eid);
                let mut first_face = None;
                let separates_faces = uses.iter().any(|&co| {
                    let f = b.coedge_face(co);
                    match first_face {
                        None => {
                            first_face = Some(f);
                            false
                        }
                        Some(prev) => prev != f,
                    }
                });
                if !separates_faces {
                    return false;
                }
                let (a, b_end) = edge.range;
                let t = curve.project(p, a.min(b_end), a.max(b_end));
                curve.eval(t).dist(p) <= springrep::tol::LINEAR
            });
            if on_boundary_edge {
                return Err(Error::kernel(format!(
                    "{name}: ambiguous face selection on edge at {point:?}"
                ))
                .with_nearest(crate::inspect::nearest_faces(b, *point, feature_filter, 5))
                .into());
            }
            if feature != current_body && !b.face(id).names.iter().any(|n| n.feature == *feature) {
                return Err(Error::kernel(format!(
                    "{name}: face at {point:?} does not belong to {feature}"
                ))
                .with_nearest(crate::inspect::nearest_faces(b, *point, Some(feature), 5))
                .into());
            }
            Ok(id)
        }
        FaceTarget::Named { feature, role } => {
            let mut matching = matching_named_faces(b, feature, role);
            let id = matching
                .next()
                .ok_or_else(|| format!("{name}: missing face {feature}.{role}"))?;
            if matching.next().is_some() {
                return Err(format!("{name}: ambiguous face {feature}.{role}").into());
            }
            Ok(id)
        }
        _ => Err(format!("{name}: unsupported face target").into()),
    }
}

fn matching_named_faces<'a>(
    b: &'a Brep,
    feature: &'a str,
    role: &'a str,
) -> impl Iterator<Item = FaceId> + 'a {
    b.face_ids().filter(move |&f| {
        let face = b.face(f);
        let orientation = util::outward_plane_normal(face).and_then(|n| direction(array(n)));
        face.names.iter().any(|n| {
            if n.feature != feature {
                return false;
            }
            match role {
                "start" | "end" => n.face == role,
                "sides" | "walls" => !matches!(n.face.as_str(), "start" | "end"),
                "wall" => {
                    matches!(n.face.as_str(), "wall" | "side" | "bore")
                        || (!matches!(n.face.as_str(), "start" | "end")
                            && matches!(face.surface, Surface::Cylinder(_)))
                }
                "top" => orientation == Some("top") || (orientation.is_none() && n.face == "end"),
                "bottom" => {
                    orientation == Some("bottom") || (orientation.is_none() && n.face == "start")
                }
                r if r.starts_with("label.") => r[6..].split('|').any(|k| n.face == k),
                r => orientation == Some(r) || n.face == r,
            }
        })
    })
}

/// All surviving fragments of one named planar PMI face must share an oriented plane.
pub(crate) fn planar_pmi_faces(
    solid: &Brep,
    feature: &str,
    role: &str,
) -> crate::Result<Vec<FaceId>> {
    let ids: Vec<_> = matching_named_faces(solid, feature, role).collect();
    let mut support: Option<(Vec3, Vec3)> = None;
    for &id in &ids {
        let face = solid.face(id);
        let Surface::Plane(plane) = &face.surface else {
            return Err(Error::model(format!(
                "{feature}.{role}: expected planar PMI face"
            )));
        };
        let normal = if face.reversed {
            -plane.frame.z
        } else {
            plane.frame.z
        };
        if let Some((origin, reference)) = support {
            if (normal - reference).norm() > springrep::tol::ANGULAR
                || reference.dot(plane.frame.origin - origin).abs() > springrep::tol::LINEAR
            {
                return Err(Error::model(format!(
                    "{feature}.{role}: ambiguous noncoplanar PMI faces"
                )));
            }
        } else {
            support = Some((plane.frame.origin, normal));
        }
    }
    if ids.is_empty() {
        return Err(Error::model(format!("missing face {feature}.{role}")));
    }
    Ok(ids)
}

pub(crate) fn resolve_face_set_for_render(
    b: &Brep,
    target: &FaceTarget,
) -> crate::Result<Vec<FaceId>> {
    resolve_face_set(b, "color", target, "").map_err(|e| e.0)
}

/// Resolve a `FaceTarget` into one or more matching faces (for example, seam-split
/// coaxial cylindrical fragments of one named wall or a `near(...)` pick on a split
/// cylindrical surface).
pub(super) fn resolve_face_set(
    b: &Brep,
    name: &str,
    target: &FaceTarget,
    current_body: &str,
) -> StepResult<Vec<FaceId>> {
    match target {
        FaceTarget::Named { feature, role } => {
            let ids: Vec<FaceId> = matching_named_faces(b, feature, role).collect();
            if ids.is_empty() {
                return Err(format!("{name}: missing face {feature}.{role}").into());
            }
            Ok(ids)
        }
        FaceTarget::Near { feature, .. } => {
            let id = resolve_face(b, name, target, current_body)?;
            let mut ids = vec![id];
            if let Surface::Cylinder(c) = &b.face(id).surface
                && let Some(axis) = c.frame.z.unit()
            {
                let origin = c.frame.origin - axis * c.frame.origin.dot(axis);
                let ref_sense = cylinder_outward_sense(b, id, c.frame.origin, axis);
                let ref_names: BTreeSet<(&str, &str)> = b
                    .face(id)
                    .names
                    .iter()
                    .filter(|n| feature == current_body || n.feature == *feature)
                    .map(|n| (n.feature.as_str(), n.face.as_str()))
                    .collect();
                // Traverse only across shared boundary edges so seam-split halves of
                // the picked cylindrical wall merge while axially disconnected coaxial
                // bands (e.g. separated by a relief groove) stay distinct.
                let mut visited = BTreeSet::from([id]);
                let mut queue = std::collections::VecDeque::from([id]);
                while let Some(cur) = queue.pop_front() {
                    for &lp in &b.face(cur).loops {
                        for &co in &b.lp(lp).coedges {
                            let eid = b.coedge(co).edge;
                            for &u in b.edge_uses(eid) {
                                let other = b.coedge_face(u);
                                if !visited.insert(other) {
                                    continue;
                                }
                                let face = b.face(other);
                                let Surface::Cylinder(oc) = &face.surface else {
                                    continue;
                                };
                                if (oc.radius - c.radius).abs() > 1e-3 {
                                    continue;
                                }
                                let Some(oaxis) = oc.frame.z.unit() else {
                                    continue;
                                };
                                if axis.cross(oaxis).norm() > 1e-4 {
                                    continue;
                                }
                                let d = oc.frame.origin - origin;
                                let perp = (d - axis * d.dot(axis)).norm();
                                if perp > 1e-3 {
                                    continue;
                                }
                                if cylinder_outward_sense(b, other, oc.frame.origin, oaxis)
                                    != ref_sense
                                {
                                    continue;
                                }
                                let shares_name = face.names.iter().any(|n| {
                                    ref_names.contains(&(n.feature.as_str(), n.face.as_str()))
                                });
                                if shares_name {
                                    ids.push(other);
                                    queue.push_back(other);
                                }
                            }
                        }
                    }
                }
            }
            Ok(ids)
        }
        _ => Err(format!("{name}: unsupported face target").into()),
    }
}

pub(super) fn cylinder_outward_sense(b: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> bool {
    if let Some(&(p, n_out)) = measure::face_samples(b, fid, 1).first() {
        let q = p - origin;
        let radial = q - axis * q.dot(axis);
        if radial.norm() > 1e-12 {
            return n_out.dot(radial) >= 0.0;
        }
    }
    !b.face(fid).reversed
}

pub(super) fn resolve_unique_faces(
    b: &Brep,
    name: &str,
    targets: &[FaceTarget],
    current_body: &str,
) -> StepResult<Vec<FaceId>> {
    let mut ids = Vec::with_capacity(targets.len());
    let mut seen = BTreeSet::new();
    for target in targets {
        let id = resolve_face(b, name, target, current_body)?;
        if !seen.insert(id) {
            return Err(format!("{name}: duplicate face selection").into());
        }
        ids.push(id);
    }
    Ok(ids)
}
fn is_horizontal_edge(edge: &springrep::topo::Edge) -> bool {
    use springrep::geom::Curve;
    let Some(curve) = &edge.curve else {
        return false;
    };
    match curve {
        Curve::Line(l) => l.dir.z.abs() <= 1e-10,
        Curve::Circle(c) => c.frame.z.x.hypot(c.frame.z.y) <= 1e-10,
        Curve::Ellipse(e) => e.frame.z.x.hypot(e.frame.z.y) <= 1e-10,
        other => {
            let (t0, t1) = edge.range;
            let z0 = other.eval(t0).z;
            (1..=16).all(|k| {
                let t = t0 + (t1 - t0) * (k as f64 / 16.0);
                (other.eval(t).z - z0).abs() <= springrep::tol::LINEAR
            })
        }
    }
}

/// Maximum witness-point rounding offset accepted by `edges(near: ...)` / `edges(at: ...)`
/// when a single physical edge is unambiguously nearest (#201).
const NEAR_EDGE_TOL: f64 = 1e-3;

/// Maximum supporting-line residual accepted when recovering a missed `edges(near:)`
/// pick along a unique sharp straight edge's local extension (#273).
const NEAR_EDGE_CONTINUATION_LINE_TOL_MM: f64 = 10.0 * springrep::tol::LINEAR;

/// Engineering guard for the maximum endpoint overrun accepted when recovering a
/// missed `edges(near:)` pick along a unique sharp straight edge's local extension (#273).
/// Kept separate from numerical precision so distant misses are always refused.
pub(crate) const NEAR_EDGE_CONTINUATION_MAX_OVERRUN_MM: f64 = 1.0;

fn is_sharp_manifold_edge(b: &Brep, id: EdgeId, mid: Vec3) -> bool {
    let &[u0, u1] = b.edge_uses(id) else {
        return false;
    };
    let (a, c) = (b.coedge_face(u0), b.coedge_face(u1));
    if a == c {
        return false;
    }
    let normal = |face_id| {
        let f = b.face(face_id);
        let uv = f.surface.project(mid);
        let n = f.surface.normal(uv.x, uv.y);
        let n = if f.reversed { -n } else { n };
        n.unit()
    };
    let (Some(na), Some(nc)) = (normal(a), normal(c)) else {
        return false;
    };
    na.cross(nc).norm() > springrep::tol::ANGULAR || na.dot(nc) < 0.0
}

pub(super) fn edge(b: &Brep, name: &str, point: [f64; 3]) -> StepResult<EdgeId> {
    edge_with_continuation(b, name, point, None).map(|(id, _)| id)
}

pub(super) fn edge_with_continuation(
    b: &Brep,
    name: &str,
    point: [f64; 3],
    max_overrun_mm: Option<f64>,
) -> StepResult<(EdgeId, Option<String>)> {
    let p = vector(point);
    let mut best: Option<(EdgeId, f64)> = None;
    let mut second = f64::INFINITY;
    for id in b.edge_ids() {
        let edge = b.edge(id);
        let Some(curve) = &edge.curve else {
            continue;
        };
        let uses = b.edge_uses(id);
        if edge.is_degenerate()
            || uses.len() != 2
            || b.coedge_face(uses[0]) == b.coedge_face(uses[1])
        {
            continue;
        }
        let (a, b_end) = edge.range;
        let t = curve.project(p, a.min(b_end), a.max(b_end));
        let d = curve.eval(t).dist(p);
        if !d.is_finite() {
            continue;
        }
        match best {
            None => best = Some((id, d)),
            Some((_, bd)) if d < bd => {
                second = bd;
                best = Some((id, d));
            }
            Some(_) if d < second => {
                second = d;
            }
            _ => {}
        }
    }
    if let Some((id, d)) = best
        && d.is_finite()
        && d <= NEAR_EDGE_TOL
    {
        if second <= d * 10. + springrep::tol::LINEAR {
            return Err(
                Error::kernel(format!("{name}: ambiguous edge at {point:?}"))
                    .with_nearest(crate::inspect::nearest_edges(b, point, 5))
                    .into(),
            );
        }
        return Ok((id, None));
    }

    // On a true finite miss, optionally recover a unique sharp straight edge whose
    // extended supporting line contains `point` within numerical tolerance and whose
    // nearer endpoint lies within `max_overrun_mm` (#273).
    if let Some(max_overrun) = max_overrun_mm
        && max_overrun > 0.0
        && point.iter().all(|v| v.is_finite())
    {
        let mut candidates = Vec::new();
        for (edge_idx, id) in b.edge_ids().enumerate() {
            let edge = b.edge(id);
            let Some(curve @ springrep::geom::Curve::Line(line)) = &edge.curve else {
                continue;
            };
            let uses = b.edge_uses(id);
            if edge.is_degenerate()
                || uses.len() != 2
                || b.coedge_face(uses[0]) == b.coedge_face(uses[1])
            {
                continue;
            }
            let (a, b_end) = edge.range;
            let (t_lo, t_hi) = (a.min(b_end), a.max(b_end));
            if !t_lo.is_finite() || !t_hi.is_finite() || t_hi <= t_lo {
                continue;
            }
            let mid = curve.eval(0.5 * (t_lo + t_hi));
            if !is_sharp_manifold_edge(b, id, mid) {
                continue;
            }
            let Some(dir) = line.dir.unit() else {
                continue;
            };
            let t_inf = (p - line.origin).dot(dir);
            let q_inf = line.origin + dir * t_inf;
            let perp_dist = q_inf.dist(p);
            if !perp_dist.is_finite() || perp_dist > NEAR_EDGE_CONTINUATION_LINE_TOL_MM {
                continue;
            }
            let p_lo = curve.eval(t_lo);
            let p_hi = curve.eval(t_hi);
            let overrun = q_inf.dist(p_lo).min(q_inf.dist(p_hi));
            if !overrun.is_finite() || overrun > max_overrun {
                continue;
            }
            let t_clamped = curve.project(p, t_lo, t_hi);
            let finite_miss = curve.eval(t_clamped).dist(p);
            let start = b.vertex(edge.start).point;
            let end = b.vertex(edge.end).point;
            candidates.push((edge_idx, id, finite_miss, start, end, mid));
        }
        if candidates.len() == 1 {
            let (edge_idx, id, finite_miss, start, end, mid) = candidates[0];
            let warning = format!(
                "edges(near: [{:.6}, {:.6}, {:.6}]) missed by {:.6} mm; using trimmed line extension of edge #{edge_idx} ([{:.6}, {:.6}, {:.6}] -> [{:.6}, {:.6}, {:.6}]); try [{:.6}, {:.6}, {:.6}]",
                point[0],
                point[1],
                point[2],
                finite_miss,
                start.x,
                start.y,
                start.z,
                end.x,
                end.y,
                end.z,
                mid.x,
                mid.y,
                mid.z,
            );
            return Ok((id, Some(warning)));
        }
        if candidates.len() > 1 {
            return Err(
                Error::kernel(format!("{name}: ambiguous edge at {point:?}"))
                    .with_nearest(crate::inspect::nearest_edges(b, point, 5))
                    .into(),
            );
        }
    }

    Err(Error::kernel(format!("{name}: no edge at {point:?}"))
        .with_nearest(crate::inspect::nearest_edges(b, point, 5))
        .into())
}

pub(super) fn resolve_with_warnings(
    b: &Brep,
    name: &str,
    set: &EdgeSet<[f64; 3]>,
    warnings: &mut Vec<String>,
) -> StepResult<Vec<EdgeId>> {
    if let EdgeSet::Near(p) = set {
        let (id, warning) =
            edge_with_continuation(b, name, *p, Some(NEAR_EDGE_CONTINUATION_MAX_OVERRUN_MM))?;
        if let Some(w) = warning {
            warnings.push(w);
        }
        return Ok(vec![id]);
    }
    resolve(b, name, set)
}

// A plane/cylinder straight generator with continuously coincident outward
// normals is a smooth junction, not a physical edge for an implicit blend.
fn tangent_plane_cylinder_generator(b: &Brep, id: EdgeId, a: FaceId, c: FaceId) -> bool {
    let edge = b.edge(id);
    let Some(springrep::geom::Curve::Line(line)) = &edge.curve else {
        return false;
    };
    let (plane, cylinder) = match (&b.face(a).surface, &b.face(c).surface) {
        (Surface::Plane(p), Surface::Cylinder(c)) | (Surface::Cylinder(c), Surface::Plane(p)) => {
            (p, c)
        }
        _ => return false,
    };
    if line.dir.dot(plane.frame.z).abs() > springrep::tol::ANGULAR
        || line.dir.cross(cylinder.frame.z).norm() > springrep::tol::ANGULAR
    {
        return false;
    }
    // The cylinder normal is constant along its generator. Check both
    // trim corners and the midpoint against the actual analytic surfaces
    // as well, so an approximate line cannot hide a changing normal.
    for t in [
        edge.range.0,
        (edge.range.0 + edge.range.1) * 0.5,
        edge.range.1,
    ] {
        let point = line.origin + line.dir * t;
        let normal = |id| {
            let f = b.face(id);
            let uv = f.surface.project(point);
            if f.surface.eval(uv.x, uv.y).dist(point) > springrep::tol::LINEAR {
                return None;
            }
            let n = f.surface.normal(uv.x, uv.y);
            Some(if f.reversed { -n } else { n })
        };
        let (Some(u), Some(v)) = (normal(a), normal(c)) else {
            return false;
        };
        if u.dot(v) <= 0. || u.cross(v).norm() > springrep::tol::ANGULAR {
            return false;
        }
    }
    true
}

pub(super) fn resolve(b: &Brep, name: &str, set: &EdgeSet<[f64; 3]>) -> StepResult<Vec<EdgeId>> {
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
    let implicit_lateral_pair = match set {
        EdgeSet::Faces {
            first,
            second,
            convex: None,
        } => {
            let lateral = |role: &str| matches!(role, "sides" | "wall" | "walls");
            matches!((first.0.as_slice(), second.0.as_slice()), ([(a, ar)], [(c, cr)]) if a != c && lateral(ar) && lateral(cr))
        }
        // The original sides/walls operand order lowers to Shared.
        // Its implicit lateral meaning is identical to the reversed
        // order, which lowers to Faces above.
        EdgeSet::Shared {
            first,
            second,
            lateral: true,
            convex: None,
        } => first != second,
        _ => false,
    };
    if let EdgeSet::Faces { first, second, .. } = set {
        for (feature, role) in first.0.iter().chain(&second.0) {
            if let Some(key) = role.strip_prefix("label.") {
                let matching: Vec<FaceId> =
                    b.face_ids()
                        .filter(|&id| {
                            b.face(id).names.iter().any(|n| {
                                n.feature == *feature && key.split('|').any(|k| n.face == k)
                            })
                        })
                        .collect();
                let valid = match matching.len() {
                    0 => false,
                    1 => true,
                    _ => {
                        // Allow seam-split non-planar (e.g. revolved cylindrical/conical)
                        // faces that form a single edge-connected surface, while keeping
                        // planar walls split by a later cut rejected as ambiguous.
                        let all_curved = matching
                            .iter()
                            .all(|&id| !matches!(b.face(id).surface, Surface::Plane(_)));
                        if !all_curved {
                            false
                        } else {
                            let set_ids: BTreeSet<FaceId> = matching.iter().copied().collect();
                            let mut seen = BTreeSet::from([matching[0]]);
                            let mut q = std::collections::VecDeque::from([matching[0]]);
                            while let Some(cur) = q.pop_front() {
                                for &lp in &b.face(cur).loops {
                                    for &co in &b.lp(lp).coedges {
                                        for &u in b.edge_uses(b.coedge(co).edge) {
                                            let nb = b.coedge_face(u);
                                            if set_ids.contains(&nb) && seen.insert(nb) {
                                                q.push_back(nb);
                                            }
                                        }
                                    }
                                }
                            }
                            seen.len() == set_ids.len()
                        }
                    }
                };
                if !valid {
                    return Err(format!("missing or ambiguous side of {feature}").into());
                }
            }
        }
    }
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
            let orientation = util::outward_plane_normal(f).and_then(|n| direction(array(n)));
            group.0.iter().any(|(feature, role)| {
                f.names.iter().any(|n| {
                    if n.feature != *feature {
                        return false;
                    }
                    match role.as_str() {
                        "" => true,
                        "sides" | "wall" | "walls" => !matches!(n.face.as_str(), "start" | "end"),
                        "start" | "end" => n.face == *role,
                        "top" => {
                            orientation == Some("top") || (orientation.is_none() && n.face == "end")
                        }
                        "bottom" => {
                            orientation == Some("bottom")
                                || (orientation.is_none() && n.face == "start")
                        }
                        r if r.starts_with("label.") => r[6..].split('|').any(|k| n.face == k),
                        r => orientation == Some(r),
                    }
                })
            })
        };
        let matches = match set {
            EdgeSet::Circular(g) => {
                matches!(b.edge(id).curve, Some(springrep::geom::Curve::Circle(_)))
                    && (belongs(a, g) || belongs(c, g))
            }
            EdgeSet::Faces { first, second, .. } => {
                (belongs(a, first) && belongs(c, second))
                    || (belongs(c, first) && belongs(a, second))
            }
            EdgeSet::Vertical(f) => {
                has(a, f, false)
                    && has(c, f, false)
                    && matches!(&b.edge(id).curve,Some(springrep::geom::Curve::Line(l)) if l.dir.x.hypot(l.dir.y)<1e-10)
            }
            EdgeSet::Horizontal(f) => {
                has(a, f, false) && has(c, f, false) && is_horizontal_edge(b.edge(id))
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
            _ => return Err("unsupported edge set".into()),
        };
        if !matches {
            continue;
        }
        if let Some((want, convex)) = &filter
            && convex.contains(&id) != *want
        {
            continue;
        }
        if implicit_lateral_pair && tangent_plane_cylinder_generator(b, id, a, c) {
            continue;
        }
        // A straight trim on a cone or cylinder follows a generator,
        // so its normal is constant along the trim. A midpoint alone
        // cannot establish tangency on arbitrary curved intersections.
        let ruled = |f| {
            matches!(
                b.face(f).surface,
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_)
            )
        };
        let seam_candidate = (matches!(set, EdgeSet::All(_))
            && matches!(b.edge(id).curve, Some(springrep::geom::Curve::Line(_)))
            && ruled(a)
            && ruled(c))
            || (matches!(set, EdgeSet::Horizontal(_))
                && matches!(
                    b.edge(id).curve,
                    Some(springrep::geom::Curve::Line(_) | springrep::geom::Curve::Circle(_))
                ));
        if filter.is_some() || seam_candidate {
            // A smooth junction is neither convex nor concave.
            let e = b.edge(id);
            let Some(curve) = &e.curve else { continue };
            let p = curve.eval((e.range.0 + e.range.1) * 0.5);
            let normal = |face| {
                let f = b.face(face);
                let uv = f.surface.project(p);
                let n = f.surface.normal(uv.x, uv.y);
                if f.reversed { -n } else { n }
            };
            let (u, v) = (normal(a), normal(c));
            if (filter.is_some() || u.dot(v) > 0.) && u.cross(v).norm() <= springrep::tol::ANGULAR {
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

// Project each oriented trim into the face plane. Signed winding handles
// lines, circular segments, whole circles, ellipses, splines, and internal loops.
pub(super) fn shell_face(
    b: &Brep,
    feature: Option<&str>,
    p: Vec3,
) -> StepResult<springrep::topo::FaceId> {
    fn sample_planar_curve(
        curve: &springrep::geom::Curve,
        t0: f64,
        t1: f64,
        project: &impl Fn(Vec3) -> Vec2,
        chord_tol: f64,
        depth: usize,
        out: &mut Vec<springrep::profile::region::Seg>,
    ) {
        use springrep::profile::region::{Geom, Seg};
        let p0 = project(curve.eval(t0));
        let p1 = project(curve.eval(t1));
        let tm = 0.5 * (t0 + t1);
        let pm = project(curve.eval(tm));
        let seg_mid = (p0 + p1) * 0.5;
        let err = (pm - seg_mid).norm();
        let chord_len = (p1 - p0).norm();
        // Refine deeply (up to 14 levels) only near the witness point (`Vec2::ZERO`) so
        // large ellipses/splines stay both fast and exact down to sub-micron clearances.
        let near_witness = seg_mid.norm() <= 4.0 * chord_len + err + chord_tol;
        let max_depth = if near_witness { 14 } else { 8 };
        let tol = if near_witness { chord_tol } else { 0.25 };
        // Always split at least to depth 3 (8 spans) so periodic/closed curves like full
        // ellipses cannot collapse to a zero-length chord, then refine until within tol.
        if depth < 3 || (depth < max_depth && err > tol) {
            sample_planar_curve(curve, t0, tm, project, chord_tol, depth + 1, out);
            sample_planar_curve(curve, tm, t1, project, chord_tol, depth + 1, out);
            return;
        }
        if chord_len > 1e-12 {
            out.push(Seg {
                geom: Geom::Line { a: p0, b: p1 },
                names: Default::default(),
            });
        }
    }

    let mut selected = None;
    'face: for id in b.face_ids() {
        let face = b.face(id);
        if feature.is_some_and(|key| !face.names.iter().any(|n| n.feature == key)) {
            continue;
        }
        let Surface::Plane(plane) = &face.surface else {
            continue;
        };
        let frame = &plane.frame;
        if (p - frame.origin).dot(frame.z).abs() > springrep::tol::LINEAR {
            continue;
        }
        use springrep::{
            geom::Curve,
            profile::region::{Geom, Loop, Region, Seg},
        };
        let project = |v: Vec3| Vec2::new((v - p).dot(frame.x), (v - p).dot(frame.y));
        let mut region = Region::default();
        for &lp in &face.loops {
            let mut segs = vec![];
            for &co in &b.lp(lp).coedges {
                let usage = b.coedge(co);
                let e = b.edge(usage.edge);
                match &e.curve {
                    Some(Curve::Line(_)) => {
                        let geom = Geom::Line {
                            a: project(b.vertex(b.coedge_start(co)).point),
                            b: project(b.vertex(b.coedge_end(co)).point),
                        };
                        if geom.closest(Vec2::ZERO).0 <= springrep::tol::LINEAR {
                            return Err(Error::kernel("shell witness on boundary")
                                .with_nearest(crate::inspect::nearest_faces(
                                    b,
                                    array(p),
                                    feature,
                                    5,
                                ))
                                .into());
                        }
                        segs.push(Seg {
                            geom,
                            names: Default::default(),
                        });
                    }
                    Some(curve @ Curve::Circle(circle)) => {
                        let (a, b_end) = if usage.reversed {
                            (e.range.1, e.range.0)
                        } else {
                            e.range
                        };
                        let c = project(circle.frame.origin);
                        let start = project(curve.eval(a)) - c;
                        let geom = Geom::Arc {
                            c,
                            r: circle.radius,
                            a0: start.y.atan2(start.x),
                            sweep: (b_end - a) * circle.frame.z.dot(frame.z).signum(),
                        };
                        if geom.closest(Vec2::ZERO).0 <= springrep::tol::LINEAR {
                            return Err(Error::kernel("shell witness on boundary")
                                .with_nearest(crate::inspect::nearest_faces(
                                    b,
                                    array(p),
                                    feature,
                                    5,
                                ))
                                .into());
                        }
                        segs.push(Seg {
                            geom,
                            names: Default::default(),
                        });
                    }
                    Some(curve) => {
                        let (lo, hi) = (e.range.0.min(e.range.1), e.range.0.max(e.range.1));
                        let u_near = curve.project(p, lo, hi);
                        let d_exact = curve.eval(u_near).dist(p);
                        if d_exact <= springrep::tol::LINEAR {
                            return Err(Error::kernel("shell witness on boundary")
                                .with_nearest(crate::inspect::nearest_faces(
                                    b,
                                    array(p),
                                    feature,
                                    5,
                                ))
                                .into());
                        }
                        let (a, b_t) = if usage.reversed {
                            (e.range.1, e.range.0)
                        } else {
                            e.range
                        };
                        let chord_tol = (d_exact * 0.2).clamp(1e-7, 0.25);
                        sample_planar_curve(curve, a, b_t, &project, chord_tol, 0, &mut segs);
                    }
                    None => continue 'face,
                }
            }
            region.loops.push(Loop { segs });
        }
        if region.contains(Vec2::ZERO) && selected.replace(id).is_some() {
            return Err(Error::kernel("ambiguous shell witness")
                .with_nearest(crate::inspect::nearest_faces(b, array(p), feature, 5))
                .into());
        }
    }
    selected.ok_or_else(|| {
        Error::kernel("missing planar shell opening at witness")
            .with_nearest(crate::inspect::nearest_faces(b, array(p), feature, 5))
            .into()
    })
}

// The native finish can extend along a tangent or shallow turn. Only pass
// run_on:false to it when no unselected edge can continue the selected set.
pub(super) fn require_stops(b: &Brep, selected: &BTreeSet<EdgeId>, fillet: bool) -> StepResult<()> {
    let limit = if fillet {
        springrep::blend::FilletOptions::default().chain_angle
    } else {
        springrep::blend::ChamferOptions::default().chain_angle
    };
    let mut directions = BTreeMap::new();
    for id in b.edge_ids() {
        let edge = b.edge(id);
        if edge.start == edge.end || edge.is_degenerate() {
            continue;
        }
        let &[a, c] = b.edge_uses(id) else { continue };
        if b.coedge_face(a) == b.coedge_face(c) {
            continue;
        }
        let curve = edge.curve.as_ref().ok_or("missing edge geometry")?;
        for (vertex, v) in [
            (edge.start, curve.d1(edge.range.0).1),
            (edge.end, -curve.d1(edge.range.1).1),
        ] {
            let d = v.unit().ok_or("indeterminate edge tangent")?;
            directions
                .entry(vertex)
                .or_insert_with(Vec::new)
                .push((selected.contains(&id), d));
        }
    }
    for group in directions.values() {
        for &(picked, d) in group {
            if picked
                && group
                    .iter()
                    .any(|&(other, v)| !other && -v.dot(d) >= limit.cos())
            {
                return Err("run_on:false cannot stop within a tangent or shallow chain".into());
            }
        }
    }
    Ok(())
}

/// An exact geometric hit must not fall through to approximate near
/// recovery when it lies on a trim edge or a different surface.
pub(crate) fn has_exact_surface_hit(solid: &Brep, point: [f64; 3]) -> bool {
    measure::face_at(solid, vector(point))
        .is_some_and(|(_, distance)| distance <= springrep::tol::LINEAR)
}

/// Resolve an interior, feature-scoped size witness against the final stock.
pub(crate) fn size_witness(
    solid: &Brep,
    name: &str,
    feature: &str,
    role: &str,
    point: [f64; 3],
) -> crate::Result<(FaceId, f64, bool)> {
    let target = FaceTarget::Near {
        feature: feature.to_owned(),
        point,
    };
    let id = resolve_face_id(solid, name, &target, "")?;
    if role != "near" && !matching_named_faces(solid, feature, role).any(|f| f == id) {
        return Err(Error::model(format!(
            "{name}: selected face does not match {feature}.{role}"
        )));
    }
    let face = solid.face(id);
    let Surface::Cylinder(c) = &face.surface else {
        return Err(Error::model(format!(
            "{name}: size witness requires a cylindrical face"
        )));
    };
    if matches!(role, "wall" | "walls") && !face.reversed {
        return Err(Error::model(format!(
            "{name}: selected face does not match internal {feature}.{role}"
        )));
    }
    Ok((id, 2. * c.radius, face.reversed))
}

/// All surviving named wall fragments of a straight circular subtraction must
/// still lie on the original cutter cylinder. A later edit may have changed
/// their shape, radius or axis, making a single unqualified dimension ambiguous.
pub(crate) fn straight_size_wall_group(
    solid: &Brep,
    name: &str,
    feature: &str,
    role: &str,
    diameter: f64,
    axis: [[f64; 3]; 2],
) -> crate::Result<()> {
    let origin = vector(axis[0]);
    let direction = (vector(axis[1]) - origin)
        .unit()
        .ok_or_else(|| Error::model("invalid size cutter axis"))?;
    let mut faces = matching_named_faces(solid, feature, role).peekable();
    if faces.peek().is_none() {
        return Err(Error::model(format!(
            "{name}: no surviving cylindrical face for {feature}.{role}"
        )));
    }
    for id in faces {
        let face = solid.face(id);
        let Surface::Cylinder(c) = &face.surface else {
            return Err(Error::model(format!(
                "{name}: size wall group contains a noncylindrical face"
            )));
        };
        let displacement = c.frame.origin - origin;
        if !face.reversed
            || (2. * c.radius - diameter).abs() > 1e-6
            || direction.cross(c.frame.z).norm() > 1e-9
            || direction.cross(displacement).norm() > 1e-6
        {
            return Err(Error::model(format!(
                "{name}: size wall group must share one internal cylinder"
            )));
        }
    }
    Ok(())
}
