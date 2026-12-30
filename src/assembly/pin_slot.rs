//! Verify a closure only after the joint tree independently positions both parts.
use super::{Brep, Frames, Result, Surface, v};
use crate::Error;
use springrep::{
    geom::Curve,
    math::Vec3,
    tol::{ANGULAR, LINEAR},
    topo::{FaceId, LoopId},
};
use std::{
    collections::BTreeMap,
    f64::consts::{PI, TAU},
};

struct Opening {
    ends: [f64; 2],
    height: f64,
    radius: f64,
    walls: Vec<FaceId>,
}

// Both openings must share the same four straight-through walls.
fn opening(b: &Brep, lp: LoopId, origin: Vec3, x: Vec3, z: Vec3) -> Option<Opening> {
    let edges = &b.lp(lp).coedges;
    if edges.len() != 4 {
        return None;
    }
    let mut walls = vec![];
    let mut arcs = vec![];
    for &co in edges {
        let wall = b.coedge_face(b.partner(co)?);
        if walls.contains(&wall) {
            return None;
        }
        walls.push(wall);
        let edge = b.edge(b.coedge(co).edge);
        match (edge.curve.as_ref()?, &b.face(wall).surface) {
            (Curve::Circle(c), Surface::Cylinder(side))
                if side.frame.z.cross(z).norm() <= ANGULAR
                    && b.face(wall).reversed
                    && ((edge.range.1 - edge.range.0).abs() - PI).abs() <= ANGULAR
                    && b.face(wall).loops.len() == 1 =>
            {
                arcs.push((c.frame.origin - origin, c.radius))
            }
            (Curve::Line(_), Surface::Plane(side))
                if side.frame.z.cross(z.cross(x)).norm() <= ANGULAR
                    && b.face(wall).loops.len() == 1 => {}
            _ => return None,
        }
    }
    let [(a, r), (b, s)] = arcs[..] else {
        return None;
    };
    if (r - s).abs() > LINEAR
        || a.dot(z.cross(x)).abs() > LINEAR
        || b.dot(z.cross(x)).abs() > LINEAR
    {
        return None;
    }
    let mut ends = [a.dot(x), b.dot(x)];
    ends.sort_by(f64::total_cmp);
    if ends[0] > LINEAR || ends[1] < -LINEAR {
        return None;
    }
    Some(Opening {
        ends,
        height: a.dot(z),
        radius: r,
        walls,
    })
}

fn pin_extent(b: &Brep, origin: Vec3, z: Vec3) -> Result<(f64, [f64; 2])> {
    let mut matches = b.face_ids().filter_map(|i| {
        let face = b.face(i);
        let Surface::Cylinder(c) = &face.surface else {
            return None;
        };
        if face.reversed
            || c.frame.z.cross(z).norm() > ANGULAR
            || (c.frame.origin - origin).cross(z).norm() > LINEAR
            || face.loops.len() != 1
        {
            return None;
        }
        let mut heights = vec![];
        for &co in &b.lp(face.loops[0]).coedges {
            let e = b.edge(b.coedge(co).edge);
            match e.curve.as_ref()? {
                Curve::Circle(end) if ((e.range.1 - e.range.0).abs() - TAU).abs() <= ANGULAR => {
                    heights.push((end.frame.origin - origin).dot(z))
                }
                Curve::Line(_) if b.coedge_face(b.partner(co)?) == i => {}
                _ => return None,
            }
        }
        let mut heights: [f64; 2] = heights.try_into().ok()?;
        heights.sort_by(f64::total_cmp);
        Some((c.radius, heights))
    });
    let pin = matches
        .next()
        .ok_or_else(|| Error::model("no full cylindrical pin on frame axis"))?;
    if matches.next().is_some() {
        return Err(Error::model("ambiguous pin axis"));
    }
    Ok(pin)
}

pub(super) fn verify(
    frames: &Frames,
    placed: &BTreeMap<String, Brep>,
    leaves: &BTreeMap<String, Brep>,
    slot: &str,
    pin: &str,
    same_way: bool,
) -> Result<()> {
    let endpoint = |id: &str| {
        let (part, _) = id
            .rsplit_once('.')
            .ok_or_else(|| Error::model("expected component.frame"))?;
        let body = leaves
            .get(part)
            .or_else(|| placed.get(part))
            .or_else(|| id.split_once('.').and_then(|(root, _)| placed.get(root)))
            .ok_or_else(|| Error::model(format!("missing component {part}")))?;
        Ok::<_, Error>((
            body,
            frames
                .get(id)
                .ok_or_else(|| Error::model(format!("missing frame {id}")))?,
        ))
    };
    let (plate, a) = endpoint(slot)?;
    let (peg, b) = endpoint(pin)?;
    if std::ptr::eq(plate, peg) {
        return Err(Error::model("expected separate components"));
    }
    let (o, x, z) = (v(a.origin), v(a.x), v(a.z));
    let p = v(b.origin);
    if (v(b.z) - if same_way { z } else { -z }).norm() > ANGULAR {
        return Err(Error::model("axis direction disagrees with same_way"));
    }
    let delta = p - o;
    if delta.dot(z.cross(x)).abs() > LINEAR {
        return Err(Error::model("pin is off the slot centreline"));
    }
    let mut openings = vec![];
    for i in plate.face_ids() {
        let face = plate.face(i);
        if matches!(&face.surface,Surface::Plane(s) if s.frame.z.cross(z).norm()<=ANGULAR) {
            openings.extend(
                face.loops
                    .iter()
                    .skip(1)
                    .filter_map(|&lp| opening(plate, lp, o, x, z)),
            );
        }
    }
    let [low, high] = openings.as_slice() else {
        return Err(Error::model("expected one through slot on the frame axis"));
    };
    if !low.walls.iter().all(|w| high.walls.contains(w)) {
        return Err(Error::model("unmatched slot walls"));
    }
    let (radius, [start, end]) = pin_extent(peg, p, z)?;
    let offset = delta.dot(z);
    if end + offset <= low.height.min(high.height) + LINEAR
        || start + offset >= low.height.max(high.height) - LINEAR
    {
        return Err(Error::model("no axial engagement"));
    }
    let travel = delta.dot(x);
    if (travel - travel.clamp(low.ends[0], low.ends[1])).abs() + radius > low.radius + LINEAR {
        return Err(Error::model("pin exceeds slot width or travel"));
    }
    Ok(())
}
