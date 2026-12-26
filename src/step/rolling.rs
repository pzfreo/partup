//! Equal-radius fillets on convex polyhedra with trihedral vertices.
//! Offset the selected supports to locate the ball centres. Their normal
//! cones give exactly the cylindrical sectors and spherical triangles.
use super::*;
use springrep::{
    geom::{Circle, Curve, Cylinder, Sphere},
    sew::{Piece, Span, sew},
    tol::{ANGULAR, LINEAR},
    topo::{EdgeId, FaceId},
};

fn arc(center: Vec3, u: Vec3, v: Vec3, radius: f64) -> StepResult<Span> {
    let axis = u.cross(v);
    let frame = Frame::new(center, axis, u)?;
    Ok(Span::new(
        Curve::Circle(Circle { frame, radius }),
        0.,
        axis.norm().atan2(u.dot(v)),
    ))
}

pub(super) fn finish(body: &Brep, edges: &[EdgeId], r: f64, name: &str) -> Fallback {
    if body.solid_ids().count() != 1 || edges.len() < 3 || body.face_ids().count() > 128 {
        return Fallback::NotApplicable;
    }
    let mut planes = BTreeMap::new();
    let mut incident = BTreeMap::new();
    for id in body.face_ids() {
        let face = body.face(id);
        let (Surface::Plane(p), [lp]) = (&face.surface, face.loops.as_slice()) else {
            return Fallback::NotApplicable;
        };
        let n = if face.reversed { -p.frame.z } else { p.frame.z };
        if body
            .vertex_ids()
            .any(|v| (body.vertex(v).point - p.frame.origin).dot(n) > LINEAR)
        {
            return Fallback::NotApplicable;
        }
        planes.insert(id, (n, p.frame.origin));
        for &co in &body.lp(*lp).coedges {
            if !matches!(body.edge(body.coedge(co).edge).curve, Some(Curve::Line(_))) {
                return Fallback::NotApplicable;
            }
            incident
                .entry(body.coedge_start(co))
                .or_insert_with(Vec::new)
                .push(id);
        }
    }
    let normal = |id: FaceId| planes[&id].0;
    let mut supports = BTreeSet::new();
    for &e in edges {
        for &co in body.edge_uses(e) {
            supports.insert(body.coedge_face(co));
        }
    }
    for e in body.edge_ids() {
        if body
            .edge_uses(e)
            .iter()
            .all(|&co| supports.contains(&body.coedge_face(co)))
            != edges.contains(&e)
        {
            return Fallback::NotApplicable;
        }
    }
    let mut corners = Vec::new();
    for (&v, faces) in &incident {
        let [a, b, c] = faces.as_slice() else {
            return Fallback::NotApplicable;
        };
        let mut ns: Vec<_> = faces
            .iter()
            .filter(|f| supports.contains(f))
            .map(|&f| normal(f))
            .collect();
        if ns.len() < 2 {
            continue;
        }
        if ns.len() == 2 {
            let Some(end) = faces.iter().find(|f| !supports.contains(f)) else {
                return Fallback::NotApplicable;
            };
            if ns.iter().any(|n| n.dot(normal(*end)).abs() > ANGULAR) {
                return Fallback::NotApplicable;
            }
        }
        let [x, y, z] = [*a, *b, *c].map(normal);
        let det = x.dot(y.cross(z));
        if det.abs() <= ANGULAR {
            return Fallback::NotApplicable;
        }
        if ns.len() == 3 && det < 0. {
            ns.swap(1, 2);
        }
        corners.push((v, faces, [*a, *b, *c], [x, y, z], det, ns));
    }

    let build = || -> StepResult<Brep> {
        let mut centers = BTreeMap::new();
        let mut pieces = vec![];
        for (v, faces, [a, b, c], [x, y, z], det, ns) in corners {
            let p = body.vertex(v).point;
            let shift = |id, d: Vec3| {
                if supports.contains(&id) {
                    d
                } else {
                    Vec3::ZERO
                }
            };
            let center = p
                - (shift(a, y.cross(z)) + shift(b, z.cross(x)) + shift(c, x.cross(y))) * (r / det);
            // Require the inset to retain its incidence graph.
            for (&id, &(n, o)) in &planes {
                let gap = if supports.contains(&id) { r } else { 0. };
                if !faces.contains(&id) && (o - center).dot(n) <= gap + LINEAR {
                    return Err("fillet consumes support".into());
                }
            }
            centers.insert(v, center);
            if ns.len() == 3 {
                let (u, v, w) = (ns[0], ns[1], ns[2]);
                let frame = Frame::new(center, (u + v + w).cross(u), u + v + w)?;
                let spans = vec![
                    arc(center, u, v, r)?,
                    arc(center, v, w, r)?,
                    arc(center, w, u, r)?,
                ];
                pieces.push(Piece::bounded(
                    Surface::Sphere(Sphere { frame, radius: r }),
                    vec![spans],
                    "corner",
                ));
            }
        }
        for &edge in edges {
            let [i, j] = body.edge_uses(edge) else {
                return Err("missing supports".into());
            };
            let (mut u, mut v) = (normal(body.coedge_face(*i)), normal(body.coedge_face(*j)));
            let e = body.edge(edge);
            let (&p, &q) = (
                centers.get(&e.start).ok_or("missing first centre")?,
                centers.get(&e.end).ok_or("missing last centre")?,
            );
            let axis = q - p;
            if axis.dot(body.vertex(e.end).point - body.vertex(e.start).point) <= 0. {
                return Err("collapsed blend".into());
            }
            if u.cross(v).dot(axis) < 0. {
                std::mem::swap(&mut u, &mut v);
            }
            let frame = Frame::new(p, axis, u + v)?;
            let spans = vec![
                arc(p, u, v, r)?,
                Span::line(p + v * r, q + v * r)?,
                arc(q, v, u, r)?,
                Span::line(q + u * r, p + u * r)?,
            ];
            pieces.push(Piece::bounded(
                Surface::Cylinder(Cylinder { frame, radius: r }),
                vec![spans],
                "round",
            ));
        }
        let mut labels = BTreeMap::new();
        for id in body.face_ids() {
            let f = body.face(id);
            let ring = &body.lp(f.loops[0]).coedges;
            let mut spans = vec![];
            let contact = |co| -> StepResult<Vec3> {
                let other = body.coedge_face(body.partner(co).ok_or("open edge")?);
                Ok(normal(if supports.contains(&id) { id } else { other }))
            };
            for (i, &co) in ring.iter().enumerate() {
                let a = body.coedge_start(co);
                let b = body.coedge_end(co);
                let n = contact(co)?;
                if !supports.contains(&id)
                    && let Some(&p) = centers.get(&a)
                {
                    let prev = contact(ring[(i + ring.len() - 1) % ring.len()])?;
                    spans.push(arc(p, prev, n, r)?);
                }
                let point = |v| centers.get(&v).map_or(body.vertex(v).point, |&p| p + n * r);
                spans.push(Span::line(point(a), point(b))?);
            }
            let label = labels.len().to_string();
            labels.insert(label.clone(), f.names.clone());
            pieces.push(Piece::planar(vec![spans], &label)?);
        }
        let mut out = sew(&pieces, LINEAR, name)?;
        if out.solid_ids().count() != 1
            || !springrep::check::check(&out).is_empty()
            || measure::volume(&out) >= measure::volume(body)
        {
            return Err("invalid rolling fillet".into());
        }
        out.rename_faces(|f| {
            labels
                .get(&f.face)
                .cloned()
                .unwrap_or_else(|| BTreeSet::from([f.clone()]))
        });
        Ok(out)
    };
    Fallback::from_result(build())
}
