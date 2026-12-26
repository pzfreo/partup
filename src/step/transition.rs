//! Equal setbacks at a straight seam between a plane and a bilinear patch.
use super::*;
use springrep::{
    geom::{Curve, NurbsSurface},
    sew::{Piece, Span, sew},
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
        let mut out = sew(&pieces, LINEAR, name)?;
        if out.solid_ids().count() != 1 || !springrep::check::check(&out).is_empty() {
            return Err("invalid chamfer".into());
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
