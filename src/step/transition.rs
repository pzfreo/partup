//! Equal setbacks at a straight seam between a plane and a bilinear patch.
use super::*;
use springrep::{
    geom::{Curve, NurbsSurface},
    sew::{Piece, Span},
    tol::{ANGULAR, LINEAR},
    topo::{EdgeId, FaceId},
};

// Bernstein coefficients of 1,t,...,t⁴ over [a,b]. At pole i take
// the symmetric multi-affine form with i arguments b and the rest a.
fn powers(a: f64, b: f64, i: usize) -> [f64; 5] {
    let mut e = [1., 0., 0., 0., 0.];
    for j in 0..4 {
        let t = if j < i { b } else { a };
        for k in (1..=j + 1).rev() {
            e[k] += t * e[k - 1];
        }
    }
    [1., e[1] / 4., e[2] / 6., e[3] / 4., e[4]]
}

pub(super) fn chamfer(body: &Brep, selected: &[EdgeId], d: f64, name: &str) -> Fallback {
    let &[edge] = selected else {
        return Fallback::NotApplicable;
    };
    if body.solid_ids().count() != 1
        || !body
            .edge_ids()
            .all(|id| matches!(body.edge(id).curve, Some(Curve::Line(_))))
    {
        return Fallback::NotApplicable;
    }
    let &[a, b] = body.edge_uses(edge) else {
        return Fallback::NotApplicable;
    };
    let (mut flat, mut patch) = (body.coedge_face(a), body.coedge_face(b));
    if matches!(body.face(flat).surface, Surface::Nurbs(_)) {
        std::mem::swap(&mut flat, &mut patch)
    }
    let Surface::Nurbs(s) = &body.face(patch).surface else {
        return Fallback::NotApplicable;
    };
    if s.counts() != (2, 2) || s.weights().is_some() {
        return Fallback::NotApplicable;
    }
    let vertices = |id: FaceId| -> Option<Vec<_>> {
        let [lp] = body.face(id).loops.as_slice() else {
            return None;
        };
        Some(
            body.lp(*lp)
                .coedges
                .iter()
                .map(|&c| body.coedge_start(c))
                .collect(),
        )
    };
    let point = |id| body.vertex(id).point;
    let ends = [body.edge(edge).start, body.edge(edge).end];
    let [p, q] = ends.map(point);
    let Some(along) = (q - p).unit() else {
        return Fallback::NotApplicable;
    };
    let opposite = |id| -> Option<_> {
        let v = vertices(id)?;
        if v.len() != 4 {
            return None;
        }
        let mut far = ends;
        for (k, end) in ends.iter().enumerate() {
            let j = v.iter().position(|u| u == end)?;
            far[k] = if ends.contains(&v[(j + 1) % 4]) {
                v[(j + 3) % 4]
            } else {
                v[(j + 1) % 4]
            };
        }
        Some(far)
    };
    let (Some(left), Some(right)) = (opposite(flat), opposite(patch)) else {
        return Fallback::NotApplicable;
    };
    let Some(x) = (p - point(left[0])).unit() else {
        return Fallback::NotApplicable;
    };
    let Some(z) = x.cross(along).unit() else {
        return Fallback::NotApplicable;
    };
    let width = (point(right[0]) - p).dot(x);
    if width <= LINEAR || x.dot(along).abs() > ANGULAR {
        return Fallback::NotApplicable;
    }
    let mut slope = [0.; 2];
    let mut left_spans = [0.; 2];
    for k in 0..2 {
        let l = point(ends[k]) - point(left[k]);
        let r = point(right[k]) - point(ends[k]);
        let span = l.dot(x);
        if span <= LINEAR
            || l.cross(x).norm() > LINEAR
            || (r.dot(x) - width).abs() > LINEAR
            || r.dot(along).abs() > LINEAR
        {
            return Fallback::NotApplicable;
        }
        left_spans[k] = span;
        slope[k] = r.dot(z) / width;
    }
    let [m, n] = slope;
    if m * n >= 0. {
        return Fallback::NotApplicable;
    }
    for id in body.face_ids() {
        if id == patch {
            continue;
        }
        if !matches!(body.face(id).surface, Surface::Plane(_)) {
            return Fallback::NotApplicable;
        }
        let Some(v) = vertices(id) else {
            return Fallback::NotApplicable;
        };
        if id != flat {
            for (i, &vertex) in v.iter().enumerate() {
                if let Some(k) = ends.iter().position(|u| *u == vertex) {
                    for j in [(i + v.len() - 1) % v.len(), (i + 1) % v.len()] {
                        if v[j] != left[k] && v[j] != right[k] {
                            return Fallback::NotApplicable;
                        }
                    }
                }
            }
        }
    }

    let build = || -> StepResult<Brep> {
        if width <= d || left_spans.iter().any(|&span| span <= d) {
            return Err("invalid setback".into());
        }
        // Let t = tan(angle/2). Slope = 2t/(1-t²) varies linearly along
        // the seam. The unit ruling is ((1-t²)x + 2tz)/(1+t²). Use the
        // common weight 1-t⁴ to represent all three rails exactly.
        let [a, b] = slope.map(|v| v / (1. + v.hypot(1.)));
        let mut rails = Vec::new();
        let mut weights = vec![];
        for i in 0..=4 {
            let [_, t, t2, t3, t4] = powers(a, b, i);
            let w = 1. - t4;
            let u = (2. * (t + t3) / w - m) / (n - m);
            let center = p + (q - p) * u;
            let dir = (x * (1. - 2. * t2 + t4) + z * (2. * (t - t3))) / w;
            rails.push([
                center - x * d,
                center + dir * d,
                point(right[0]) + (point(right[1]) - point(right[0])) * u,
            ]);
            weights.extend([w, w]);
        }
        let mut pieces = vec![];
        let mut labels = std::collections::BTreeMap::new();
        for id in body.face_ids() {
            let key = labels.len().to_string();
            labels.insert(key.clone(), body.face(id).names.clone());
            if id == patch {
                for (i, role) in [(0, "chamfer"), (1, key.as_str())] {
                    let net = rails.iter().flat_map(|r| [r[i], r[i + 1]]).collect();
                    let s = NurbsSurface::new(
                        (4, 1),
                        ([vec![0.; 5], vec![1.; 5]].concat(), vec![0., 0., 1., 1.]),
                        (5, 2),
                        net,
                        Some(weights.clone()),
                    )?;
                    pieces.push(Piece::whole(s, role)?);
                }
                continue;
            }
            let v = vertices(id).ok_or("expected simple boundary")?;
            let mut polygon = vec![];
            for (i, &vertex) in v.iter().enumerate() {
                if let Some(k) = ends.iter().position(|u| *u == vertex) {
                    let contacts = rails[4 * k];
                    if id == flat {
                        polygon.push(contacts[0]);
                        continue;
                    }
                    for j in [(i + v.len() - 1) % v.len(), (i + 1) % v.len()] {
                        if v[j] == left[k] {
                            polygon.push(contacts[0])
                        } else if v[j] == right[k] {
                            polygon.push(contacts[1])
                        } else {
                            return Err("unexpected end face".into());
                        }
                    }
                } else {
                    polygon.push(point(vertex))
                }
            }
            let spans = polygon
                .iter()
                .zip(polygon.iter().cycle().skip(1))
                .map(|(&a, &b)| Span::line(a, b))
                .collect::<Result<Vec<_>, _>>()?;
            pieces.push(Piece::planar(vec![spans], &key)?);
        }
        let mut out = util::sew_valid_solid(&pieces, name, "invalid chamfer")?;
        util::restore_face_names(&mut out, &labels);
        Ok(out)
    };
    Fallback::from_result(build())
}
// A straight convex extreme edge may terminate at a miter of two
// existing perpendicular, equal-radius cylindrical fillets. The two
// selected plane supports bound the whole solid, and only the four
// certified endpoint cylinders may enter its equal-setback wedge.
// Intersect the stock with the exact bevel halfspace.
pub(super) fn rounded_rim_chamfer(
    body: &Brep,
    selected: &[EdgeId],
    distance: f64,
    name: &str,
) -> Fallback {
    use springrep::math::Aabb;
    if body.solid_ids().count() != 1
        || selected.is_empty()
        || !distance.is_finite()
        || distance <= LINEAR
    {
        return Fallback::NotApplicable;
    }
    let bound = hull_bbox(body);
    let upper = |b: Aabb, n: Vec3| {
        (0..3)
            .map(|i| n[i] * if n[i] >= 0. { b.max[i] } else { b.min[i] })
            .sum::<f64>()
    };
    let cardinal = |n: Vec3| [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z].contains(&n);
    let plan = |edge: EdgeId| -> Option<(Vec3, Vec3, Vec3, f64)> {
        let e = body.edge(edge);
        let Some(Curve::Line(_)) = e.curve else {
            return None;
        };
        let [u, v] = body.edge_uses(edge) else {
            return None;
        };
        let adjacent = [body.coedge_face(*u), body.coedge_face(*v)];
        let outward = |id| {
            let f = body.face(id);
            let Surface::Plane(p) = &f.surface else {
                return None;
            };
            Some(if f.reversed { -p.frame.z } else { p.frame.z })
        };
        let normals = [outward(adjacent[0])?, outward(adjacent[1])?];
        let [n0, n1] = normals;
        if !cardinal(n0) || !cardinal(n1) || n0.dot(n1) != 0. {
            return None;
        }
        let ends = [body.vertex(e.start).point, body.vertex(e.end).point];
        let along = (ends[1] - ends[0]).unit()?;
        if !cardinal(along) || along.dot(n0) != 0. || along.dot(n1) != 0. {
            return None;
        }
        let support = [n0.dot(ends[0]), n1.dot(ends[0])];
        if (0..2).any(|i| {
            upper(bound, normals[i]) > support[i] + LINEAR
                || support[i] - (-upper(bound, -normals[i])) <= distance
        }) {
            return None;
        }
        let mut allowed: BTreeSet<_> = adjacent.into_iter().collect();
        let mut radius: Option<f64> = None;
        for (vertex, point) in [(e.start, ends[0]), (e.end, ends[1])] {
            let mut faces = BTreeSet::new();
            for id in body.edge_ids() {
                let other = body.edge(id);
                if other.start == vertex || other.end == vertex {
                    faces.extend(body.edge_uses(id).iter().map(|&co| body.coedge_face(co)));
                }
            }
            for a in adjacent {
                faces.remove(&a);
            }
            if faces.len() != 2 {
                return None;
            }
            let mut matched = [false; 2];
            for face in faces {
                let f = body.face(face);
                let Surface::Cylinder(c) = &f.surface else {
                    return None;
                };
                let r = c.radius;
                if f.reversed || r <= distance || radius.is_some_and(|old| (r - old).abs() > LINEAR)
                {
                    return None;
                }
                radius = Some(r);
                let axis = c.frame.z;
                let radial = point - c.frame.origin - axis * (point - c.frame.origin).dot(axis);
                let i = (0..2).find(|&i| {
                    axis.dot(normals[1 - i]).abs() >= 1. - ANGULAR
                        && radial.dist(normals[i] * r) <= LINEAR
                })?;
                if matched[i] || !allowed.insert(face) {
                    return None;
                }
                matched[i] = true;
            }
            if !matched.into_iter().all(|v| v) {
                return None;
            }
        }
        let r = radius?;
        let lo = along.dot(ends[0]).min(along.dot(ends[1]));
        let hi = along.dot(ends[0]).max(along.dot(ends[1]));
        if (upper(bound, along) - hi - r).abs() > LINEAR
            || (upper(bound, -along) + lo - r).abs() > LINEAR
        {
            return None;
        }
        let normal = (n0 + n1).unit()?;
        let offset = (support[0] + support[1] - distance) / 2_f64.sqrt();
        // A conservative per-face box must rule out every unrelated
        // face from the wedge's open removed halfspace.
        for f in body.face_ids() {
            if !allowed.contains(&f)
                && upper(measure::face_bbox(body, f), normal) >= offset - LINEAR
            {
                return None;
            }
        }
        Some((normal, along, ends[0], offset))
    };
    let Some(plans) = selected
        .iter()
        .map(|&id| plan(id))
        .collect::<Option<Vec<_>>>()
    else {
        return Fallback::NotApplicable;
    };
    // Multiple wedges must be opposite side setbacks sharing one
    // supporting plane, with a strictly positive remaining stock width.
    if plans.len() > 2 {
        return Fallback::NotApplicable;
    }
    if let [a, b] = plans.as_slice()
        && (a.0.dot(b.0).abs() > ANGULAR
            || a.1.dot(b.1).abs() < 1. - ANGULAR
            || (a.0 - b.0)
                .unit()
                .is_none_or(|across| across.dot(a.2 - b.2) <= 2. * distance))
    {
        return Fallback::NotApplicable;
    }
    let build = || -> StepResult<Brep> {
        let mut out = body.clone();
        let size = (bound.max - bound.min).norm() + 1.;
        let center = (bound.min + bound.max) * 0.5;
        for (normal, along, _, offset) in plans {
            let signed = normal.dot(center) - offset;
            let h = size + signed.abs();
            let frame = Frame::new(center - normal * (signed + h), normal, along)?;
            let clip = extrude(
                &Profile::rect(Vec2::ZERO, size * 2., size * 2.),
                &frame,
                h,
                name,
            )?;
            out = combine(&out, &clip, Boolean::Intersect)?;
        }
        if !super::util::is_valid_single_solid(&out)
            || measure::volume(&out) >= measure::volume(body)
        {
            return Err("invalid bounded rounded-rim bevel".into());
        }
        Ok(out)
    };
    match build() {
        Ok(out) => Fallback::applied(out),
        Err(_) => Fallback::NotApplicable,
    }
}
