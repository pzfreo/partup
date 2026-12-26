//! A bevel ridge ends on the cap and on two vertical walls. Trim the
//! tangent cylinder on those three planes, splitting the wall trim at
//! the common generator in the bisecting plane.
use super::*;
use springrep::{
    geom::{Curve, Cylinder, Ellipse},
    sew::{Piece, Span, sew},
    tol::{ANGULAR, LINEAR},
    topo::EdgeId,
};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};

fn reverse(s: &Span) -> Span {
    Span::new(s.curve.clone(), s.t1, s.t0)
}
// Oblique plane section of a cylinder, along the shorter arc.
fn trim(o: Vec3, k: Vec3, r: f64, n: Vec3, a: Vec3, b: Vec3) -> StepResult<Span> {
    let d = n.dot(k);
    if d.abs() <= ANGULAR {
        return Err("parallel trim".into());
    }
    let center = o + k * ((a - o).dot(n) / d);
    let frame = Frame::new(center, n, k - n * d)?;
    let major = r / d.abs();
    let angle = |p: Vec3| ((p - center).dot(frame.y) / r).atan2((p - center).dot(frame.x) / major);
    let start = angle(a);
    let delta = angle(b) - start;
    let end = start + delta - TAU * (delta / TAU).round();
    let curve = Curve::Ellipse(Ellipse {
        frame,
        major,
        minor: r,
    });
    if curve.eval(start).dist(a) > LINEAR || curve.eval(end).dist(b) > LINEAR {
        return Err("inexact cylinder section".into());
    }
    Ok(Span::new(curve, start, end))
}
pub(super) fn finish(
    m: &Model,
    index: usize,
    b: &Brep,
    ids: &[EdgeId],
    r: f64,
    name: &str,
) -> Fallback {
    let [
        Operation::Finish {
            fillet: false,
            caps,
            ..
        },
    ] = &m.following[..index]
    else {
        return Fallback::NotApplicable;
    };
    if ids.is_empty()
        || caps.len() != 1
        || m.first.motion != Motion::Linear
        || b.solid_ids().count() != 1
    {
        return Fallback::NotApplicable;
    }
    let normal = |f| -> Option<Vec3> {
        let face = b.face(f);
        let Surface::Plane(p) = &face.surface else {
            return None;
        };
        Some(if face.reversed { -p.frame.z } else { p.frame.z })
    };
    let mut used = BTreeSet::new();
    let mut incident = BTreeMap::new();
    for id in b.edge_ids() {
        let e = b.edge(id);
        for v in [e.start, e.end] {
            incident.entry(v).or_insert_with(Vec::new).push(id);
        }
    }
    let mut matched = Vec::with_capacity(ids.len());
    for &id in ids {
        let edge = b.edge(id);
        let [ca, cb] = b.edge_uses(id) else {
            return Fallback::NotApplicable;
        };
        let faces = [b.coedge_face(*ca), b.coedge_face(*cb)];
        let (Some(n0), Some(n1)) = (normal(faces[0]), normal(faces[1])) else {
            return Fallback::NotApplicable;
        };
        let ns = [n0, n1];
        let (mut a, mut z) = (edge.start, edge.end);
        if incident[&a].len() == 4 {
            std::mem::swap(&mut a, &mut z)
        }
        if incident[&a].len() != 3
            || incident[&z].len() != 4
            || !used.insert(a)
            || !used.insert(z)
            || !matches!(edge.curve, Some(Curve::Line(_)))
        {
            return Fallback::NotApplicable;
        }
        let pa = b.vertex(a).point;
        let pz = b.vertex(z).point;
        let Some(k) = (pz - pa).unit() else {
            return Fallback::NotApplicable;
        };
        let adjacent = |v, f| -> Option<_> {
            let es = incident[&v]
                .iter()
                .copied()
                .filter(|&e| e != id && b.edge_uses(e).iter().any(|&c| b.coedge_face(c) == f))
                .collect::<Vec<_>>();
            let [e] = es.as_slice() else {
                return None;
            };
            let other = b
                .edge_uses(*e)
                .iter()
                .map(|&c| b.coedge_face(c))
                .find(|&x| x != f)?;
            Some((*e, other))
        };
        let (Some((u, cap)), Some((v, cap2)), Some((s, w)), Some((t, h))) = (
            adjacent(a, faces[0]),
            adjacent(a, faces[1]),
            adjacent(z, faces[0]),
            adjacent(z, faces[1]),
        ) else {
            return Fallback::NotApplicable;
        };
        let Some(wall) = incident[&z]
            .iter()
            .copied()
            .find(|e| ![id, s, t].contains(e))
        else {
            return Fallback::NotApplicable;
        };
        let (Some(nc), Some(nw0), Some(nw1)) = (normal(cap), normal(w), normal(h)) else {
            return Fallback::NotApplicable;
        };
        let nw = [nw0, nw1];
        if cap != cap2
            || w == h
            || nc.dot(k) >= -ANGULAR
            || (0..2).any(|i| {
                nw[i].dot(nc).abs() > ANGULAR
                    || (ns[i] - (nw[i] + nc) * FRAC_1_SQRT_2).norm() > ANGULAR
            })
        {
            return Fallback::NotApplicable;
        }
        let far = |e, v| {
            let e = b.edge(e);
            b.vertex(if e.start == v { e.end } else { e.start }).point
        };
        // The cap edge runs into the exterior half-space of the other
        // support at a reentrant corner. Its ball centre is outside.
        let side = (far(u, a) - pa).dot(ns[1]);
        let sign = side.signum();
        if side.abs() <= LINEAR
            || sign * (far(v, a) - pa).dot(ns[0]) <= LINEAR
            || nw.iter().any(|n| n.dot(k).abs() <= ANGULAR)
        {
            return Fallback::NotApplicable;
        }
        let sum = ns[0] + ns[1];
        let Some(bisector) = sum.unit() else {
            return Fallback::NotApplicable;
        };
        let shift = sum * (sign * r / (1. + ns[0].dot(ns[1])));
        let offset = |n: Vec3, plane: Vec3| {
            let q = shift - n * (sign * r);
            q - k * (q.dot(plane) / k.dot(plane))
        };
        let join = pz + offset(bisector, nw[0]);
        if (join - pz).dot(nw[1]).abs() > LINEAR {
            return Fallback::NotApplicable;
        }
        matched.push((
            id, faces, ns, a, z, pa, pz, k, u, v, s, t, cap, w, h, wall, nc, nw, sign, shift,
            bisector, join,
        ));
    }

    let build = || -> StepResult<Brep> {
        let mut points = BTreeMap::new();
        let mut arcs = BTreeMap::new();
        let mut pieces = vec![];
        let mut contacts = BTreeMap::new();
        for (
            id,
            faces,
            ns,
            a,
            z,
            pa,
            pz,
            k,
            u,
            v,
            s,
            t,
            cap,
            w,
            h,
            wall,
            nc,
            nw,
            sign,
            shift,
            bisector,
            join,
        ) in matched
        {
            let offset = |n: Vec3, plane: Vec3| {
                let q = shift - n * (sign * r);
                q - k * (q.dot(plane) / k.dot(plane))
            };
            points.insert((wall, z), join);
            let mut start = [pa; 2];
            let mut end = [pz; 2];
            for i in 0..2 {
                start[i] = pa + offset(ns[i], nc);
                end[i] = pz + offset(ns[i], nw[i]);
                if (end[i] - start[i]).dot(k) <= LINEAR {
                    return Err("spent ridge".into());
                }
                points.insert(([u, v][i], a), start[i]);
                points.insert(([s, t][i], z), end[i]);
                contacts.insert((faces[i], id), (a, start[i], end[i]));
            }
            let o = pa + shift;
            let lip = trim(o, k, r, nc, start[0], start[1])?;
            let left = trim(o, k, r, nw[0], end[0], join)?;
            let right = trim(o, k, r, nw[1], join, end[1])?;
            pieces.push(Piece::bounded(
                Surface::Cylinder(Cylinder {
                    frame: Frame::new(o, k, bisector)?,
                    radius: r,
                }),
                vec![vec![
                    lip.clone(),
                    Span::line(start[1], end[1])?,
                    reverse(&right),
                    reverse(&left),
                    Span::line(end[0], start[0])?,
                ]],
                "round",
            ));
            arcs.insert((cap, a), lip);
            arcs.insert((w, z), left);
            arcs.insert((h, z), right);
        }
        let mut labels = BTreeMap::new();
        for f in b.face_ids() {
            let face = b.face(f);
            let mut loops = vec![];
            for &l in &face.loops {
                let mut spans = vec![];
                for &c in &b.lp(l).coedges {
                    let co = b.coedge(c);
                    let id = co.edge;
                    let e = b.edge(id);
                    let a = b.coedge_start(c);
                    let z = b.coedge_end(c);
                    let mut p = points.get(&(id, a)).copied().unwrap_or(b.vertex(a).point);
                    let mut q = points.get(&(id, z)).copied().unwrap_or(b.vertex(z).point);
                    if let Some(&(first, x, y)) = contacts.get(&(f, id)) {
                        (p, q) = if a == first { (x, y) } else { (y, x) };
                    }
                    if let Some(s) = arcs.get(&(f, a)) {
                        spans.push(if s.curve.eval(s.t1).dist(p) <= LINEAR {
                            s.clone()
                        } else {
                            reverse(s)
                        })
                    }
                    if contacts.contains_key(&(f, id))
                        || points.contains_key(&(id, a))
                        || points.contains_key(&(id, z))
                    {
                        let d = b.vertex(z).point - b.vertex(a).point;
                        if !matches!(e.curve, Some(Curve::Line(_)))
                            || (q - p).dot(d) <= LINEAR * d.norm()
                            || d.cross(q - p).norm() > LINEAR * d.norm()
                        {
                            return Err("invalid contact trim".into());
                        }
                        spans.push(Span::line(p, q)?)
                    } else {
                        let s = Span::new(
                            e.curve.clone().ok_or("degenerate trim")?,
                            e.range.0,
                            e.range.1,
                        );
                        spans.push(if co.reversed { reverse(&s) } else { s })
                    }
                }
                loops.push(spans);
            }
            let label = labels.len().to_string();
            labels.insert(label.clone(), face.names.clone());
            pieces.push(Piece::bounded(face.surface.clone(), loops, &label));
        }
        let mut out = sew(&pieces, LINEAR, name)?;
        if out.solid_ids().count() != 1 || !springrep::check::check(&out).is_empty() {
            return Err("invalid ridge".into());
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
