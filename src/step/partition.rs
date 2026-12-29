//! Partition periodic trims for STEP exchange only.
use super::*;
use springrep::{
    geom::Curve,
    sew::{self, Piece, Span},
    tol,
    topo::FaceId,
};

fn plane(b: &Brep, i: FaceId) -> Option<(Vec3, Vec3)> {
    let f = b.face(i);
    if !matches!(f.surface, Surface::Torus(_) | Surface::Revolution(_)) {
        return None;
    }
    // A seam uses an edge twice on the same face. Only consider faces
    // with an actual boundary shared with a neighbouring face as well.
    let mut seams = BTreeSet::new();
    let mut trim = false;
    let mut pole = false;
    for &l in &f.loops {
        for &c in &b.lp(l).coedges {
            let edge = b.coedge(c).edge;
            if b.edge(edge).is_degenerate() {
                pole = true;
                continue;
            }
            if b.coedge_face(b.partner(c)?) == i {
                seams.insert(edge);
            } else {
                trim = true
            }
        }
    }

    if !trim {
        return None;
    }
    match &f.surface {
        Surface::Torus(t) if seams.len() >= 2 => Some((t.frame.origin, t.frame.z)),
        Surface::Revolution(r) if pole && !seams.is_empty() => {
            let Curve::Circle(c) = &r.curve else {
                return None;
            };
            // Divide a pole-bearing arc spanning its equator. Leave small
            // caps alone, including cuts close to the tip.
            let mut sides = [false; 2];
            for &l in &f.loops {
                for &co in &b.lp(l).coedges {
                    let z = (b.vertex(b.coedge_start(co)).point - c.frame.origin).dot(r.axis);
                    if z.abs() > tol::LINEAR {
                        sides[usize::from(z > 0.)] = true
                    }
                }
            }
            sides
                .iter()
                .all(|&s| s)
                .then_some((r.origin, r.axis.cross(c.frame.z)))
        }
        _ => None,
    }
}

// Never sew disconnected solids together. A single plane per solid
// bounds the extra work and avoids repeatedly trimming the same face.
// Never split-and-resew a tolerant solid (e.g. an imported STEP solid),
// which would strip stored pcurves and local tolerances across untouched faces.
pub(super) fn partition(b: &Brep) -> Option<Brep> {
    let (vt, et) = b.tolerant();
    if !vt.is_empty() || !et.is_empty() {
        return None;
    }
    let mut replacements = BTreeMap::new();
    for id in b.solid_ids() {
        if b.solid(id).shells.len() != 1 {
            continue;
        }
        if let Some((origin, normal)) = b.solid_faces(id).into_iter().find_map(|i| plane(b, i)) {
            let original = boolean::solids_of(b, &[id]);
            if let Some(divided) = divide(&original, origin, normal)
                && preserves(&original, &divided)
            {
                replacements.insert(id, divided);
            }
        }
    }
    if replacements.is_empty() {
        return None;
    }
    let mut result = Brep::new();
    for id in b.solid_ids() {
        let part = replacements
            .remove(&id)
            .unwrap_or_else(|| boolean::solids_of(b, &[id]));
        result.append(&part);
    }
    Some(result)
}

// Split by complementary half-spaces. The new caps coincide in full.
// Imprinting matches their edge subdivisions before we discard both
// copies of each contact and sew the remaining exterior along the cut.
fn divide(b: &Brep, origin: Vec3, normal: Vec3) -> Option<Brep> {
    let (a, d) = boolean::split(b, origin, normal).ok()?;
    let im = boolean::imprint(&[&a, &d], boolean::Glue::Full).ok()?;
    if im.contacts.is_empty() {
        return None;
    }
    let mut pieces = Vec::new();
    let mut names = Vec::new();
    for (k, part) in im.parts.iter().enumerate() {
        for i in part.face_ids() {
            if im.contacts.iter().any(|c| c.a == (k, i) || c.b == (k, i)) {
                continue;
            }
            let f = part.face(i);
            let loops = f
                .loops
                .iter()
                .map(|&l| {
                    part.lp(l)
                        .coedges
                        .iter()
                        .filter_map(|&e| {
                            let c = part.coedge(e);
                            let edge = part.edge(c.edge);
                            // Degenerate pole edges have no span.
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
            names.push(f.names.clone());
            pieces.push(Piece::bounded(
                f.surface.clone(),
                loops,
                &pieces.len().to_string(),
            ));
        }
    }
    let mut out = sew::sew(&pieces, tol::LINEAR, "patch").ok()?;
    // Piece labels survive sewing even when face order changes.
    for i in out.face_ids() {
        let index = out.face(i).names.first()?.face.parse::<usize>().ok()?;
        out.set_face_names(i, names.get(index)?.clone());
    }
    Some(out)
}

// Reject a changed component, tunnel or cavity count. Scale the
// kernel's linear resolution by length for area and area for volume.
fn preserves(b: &Brep, out: &Brep) -> bool {
    if out.solid_ids().count() != 1
        || measure::betti(b) != measure::betti(out)
        || !b.name_counts().keys().eq(out.name_counts().keys())
    {
        return false;
    }
    let p = measure::bbox(b);
    let q = measure::bbox(out);
    let (a0, v0) = measure::area_and_volume(b);
    let (a1, v1) = measure::area_and_volume(out);
    p.min.dist(q.min) <= tol::LINEAR
        && p.max.dist(q.max) <= tol::LINEAR
        && (a1 - a0).abs() <= tol::LINEAR * p.diagonal()
        && (v1 - v0).abs() <= tol::LINEAR * a0
        && measure::mass_properties(b)
            .centre
            .dist(measure::mass_properties(out).centre)
            <= tol::LINEAR
}
