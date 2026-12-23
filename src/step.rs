use crate::{Model, Section};
use springrep::{
    boolean::difference,
    math::{Frame, Vec2, Vec3},
    profile::{NamedSegment, Profile, ProfileLoop},
    step,
    sweep::extrude,
};

fn segment(edge: &crate::ir::Edge, name: &str) -> NamedSegment {
    use crate::ir::Edge;
    let uv = |[x, y]: [f64; 2]| Vec2::new(x, y);
    match *edge {
        Edge::Line(a, b) => NamedSegment::line(uv(a), uv(b), name),
        // The sweep kernel requires a closed segment for a one-edge loop.
        Edge::Arc {
            center,
            radius,
            sweep,
            ..
        } if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9 => NamedSegment::new(
            springrep::profile::Segment::Circle {
                center: uv(center),
                radius,
                ccw: sweep > 0.,
            },
            name,
        ),
        Edge::Arc {
            center,
            radius,
            start,
            sweep,
        } => NamedSegment::arc(uv(center), radius, start, sweep, name),
    }
}
fn profile(island: &crate::ir::Island) -> Profile {
    let loops = island
        .iter()
        .enumerate()
        .map(|(i, boundary)| {
            let segments = boundary
                .iter()
                .enumerate()
                .map(|(j, e)| segment(e, &format!("edge_{i}_{j}")))
                .collect();
            ProfileLoop { segments }
        })
        .collect();
    Profile { loops }
}

use crate::ir::{Boolean, Measurements, Motion, Operation, SweepFeature, Topology};
use springrep::{boolean, geom::Surface, measure, topo::Brep};
use std::collections::{BTreeMap, BTreeSet};
type Result6<T> = Result<T, Box<dyn std::error::Error>>;

fn vector([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}
fn array(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
fn sweep(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
) -> Result6<Brep> {
    let frame = |w| {
        Frame::new(
            vector(model.plane.world([0., 0.], w)),
            vector(model.plane.world([0., 0.], 1.)),
            vector(model.plane.world([1., 0.], 0.)),
        )
    };
    let (start, height) = if model.motion == Motion::Through {
        let bb = measure::bbox(target.ok_or("through cut requires a target")?);
        let a = model.plane.local(array(bb.min))[2];
        let b = model.plane.local(array(bb.max))[2];
        (a.min(b) - 1., (a - b).abs() + 2.)
    } else {
        (model.base, model.height)
    };
    let base = frame(start)?;
    let mut profiles = match &model.section {
        Section::Rectangle { width, depth, bore } => {
            let mut p = Profile::rect(Vec2::ZERO, *width, *depth);
            if let Some(d) = bore {
                p = p.with_holes(Profile::named_circle(Vec2::ZERO, *d, "bore").loops);
            }
            vec![p]
        }
        Section::Circle { diameter } => vec![Profile::circle(Vec2::ZERO, *diameter)],
        Section::Contours(islands) => islands.iter().map(profile).collect(),
    };
    if let Section::Contours(islands) = &model.section
        && let [island] = islands.as_slice()
        && let [boundary] = island.as_slice()
        && let [
            crate::ir::Edge::Arc {
                center,
                radius,
                sweep,
                ..
            },
        ] = boundary.as_slice()
        && (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9
    {
        profiles = vec![Profile::circle(
            Vec2::new(center[0], center[1]),
            2. * radius,
        )];
    }
    let mut solids = profiles.iter().map(|p| match model.motion {
        Motion::Revolve {
            origin,
            direction,
            radians,
        } => springrep::sweep::revolve(
            p,
            &base,
            vector(model.plane.world(origin, start)),
            vector(model.plane.world(direction, 0.)),
            radians,
            &model.feature,
        ),
        _ => extrude(p, &base, height, &model.feature),
    });
    let mut solid = solids.next().ok_or("empty profile")??;
    for s in solids {
        solid.append(&s?);
    }
    if let Some(h) = hole {
        let tool = extrude(
            &Profile::circle(Vec2::new(h.center[0], h.center[1]), h.diameter),
            &frame(start - 1.)?,
            height + 2.,
            &h.name,
        )?;
        solid = difference(&solid, &tool)?;
    }
    Ok(solid)
}
fn combine(a: &Brep, b: &Brep, op: Boolean) -> Result6<Brep> {
    let result = match op {
        Boolean::Add => boolean::union(a, b)?,
        Boolean::Cut => difference(a, b)?,
        Boolean::Intersect => boolean::intersection(a, b)?,
    };
    if result.solid_ids().next().is_none() {
        return Err("boolean removed all material".into());
    }
    Ok(result)
}
fn build(m: &Model) -> Result6<Brep> {
    let mut solid = sweep(&m.first, m.hole.as_ref(), None)?;
    // Only retain operands explicitly referenced by subsequent solid expressions.
    let needed: BTreeSet<_> = m
        .following
        .iter()
        .flat_map(|op| match op {
            Operation::Combine { left, right, .. } => vec![left, right],
            _ => vec![],
        })
        .collect();
    let mut named = BTreeMap::new();
    if needed.contains(&m.feature) {
        named.insert(&m.feature, solid.clone());
    }
    for op in &m.following {
        solid = match op {
            Operation::Sweep(f) => {
                if let Some(key) = &f.support {
                    topology(&solid, m).face(key)?;
                }
                let tool =
                    sweep(f, None, Some(&solid)).map_err(|e| format!("{}: {e}", f.feature))?;
                let result =
                    combine(&solid, &tool, f.op).map_err(|e| format!("{}: {e}", f.feature))?;
                if needed.contains(&f.feature) {
                    named.insert(&f.feature, tool);
                }
                result
            }
            Operation::Combine {
                name,
                op,
                left,
                right,
            } => {
                let a = named.get(left).ok_or("missing left operand")?;
                let b = named.get(right).ok_or("missing right operand")?;
                let result = combine(a, b, *op)?;
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
        }
    }
    Ok(solid)
}
fn topology(b: &Brep, m: &Model) -> Topology {
    let mut t = Topology::default();
    let mut labels = BTreeMap::new();
    for id in b.face_ids() {
        let f = b.face(id);
        t.face_count += 1;
        if let Surface::Cylinder(c) = &f.surface {
            let z = c.frame.z;
            let q = c.frame.origin - z * c.frame.origin.dot(z);
            t.cylinders.push([c.radius, z.x, z.y, z.z, q.x, q.y, q.z]);
        }
        let mut keys = BTreeSet::new();
        let plane = if let Surface::Plane(p) = &f.surface {
            Some(crate::ir::Frame {
                origin: array(p.frame.origin),
                x: array(p.frame.x),
                z: array(if f.reversed { -p.frame.z } else { p.frame.z }),
            })
        } else {
            None
        };
        for name in &f.names {
            keys.insert(name.to_string());
            let alias = match name.face.as_str() {
                "start" => Some("bottom"),
                "end" => Some("top"),
                "side" => Some("wall"),
                _ => None,
            };
            if let Some(role) = alias {
                keys.insert(format!("{}.{role}", name.feature));
            }
            if let Some(p) = &plane
                && let Some(feature) = m.sweeps().find(|s| s.feature == name.feature)
                && let Motion::Revolve { direction, .. } = feature.motion
            {
                let dot = vector(feature.plane.world(direction, 0.)).dot(vector(p.z));
                if dot.abs() > 1. - 1e-9 {
                    keys.insert(format!(
                        "{}.{}",
                        name.feature,
                        if dot > 0. { "top" } else { "bottom" }
                    ));
                }
            }
        }
        for key in &keys {
            *t.faces.entry(key.clone()).or_default() += 1;
            if let Some(p) = &plane {
                t.planes.insert(key.clone(), p.clone());
            }
        }
        labels.insert(id, keys);
    }
    t.planes.retain(|k, _| t.faces.get(k) == Some(&1));
    for edge in b.edge_ids() {
        let adjacent: BTreeSet<_> = b
            .edge_uses(edge)
            .iter()
            .map(|c| b.coedge_face(*c))
            .collect();
        let mut pairs = BTreeSet::new();
        for a in &adjacent {
            for z in adjacent.range((std::ops::Bound::Excluded(a), std::ops::Bound::Unbounded)) {
                for x in &labels[a] {
                    for y in &labels[z] {
                        if x != y {
                            pairs.insert((x.min(y).clone(), x.max(y).clone()));
                        }
                    }
                }
            }
        }
        let e = b.edge(edge);
        if e.is_degenerate() {
            continue;
        }
        for key in pairs {
            t.edges
                .entry(key)
                .or_default()
                .push(crate::ir::EdgeLocation {
                    start: array(b.vertex(e.start).point),
                    end: array(b.vertex(e.end).point),
                });
        }
    }
    t
}
pub(crate) fn inspect(m: &mut Model) -> Result<(), String> {
    let b = build(m).map_err(|e| format!("kernel: {e}"))?;
    m.topology = topology(&b, m);
    if !m.following.is_empty() || m.motion != Motion::Linear {
        let bb = measure::bbox(&b);
        let mass = measure::mass_properties(&b);
        m.evaluated = Some(Measurements {
            dimensions: array(bb.max - bb.min),
            centroid: array(mass.centre),
            volume: mass.volume,
            solids: b.solid_ids().count(),
            diameters: Vec::new(),
        });
    }
    Ok(())
}
fn spring_step(m: &Model) -> Result6<String> {
    Ok(step::write(&build(m)?, &m.name)?)
}
pub fn export_step(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
    if model.pmi.is_empty() {
        spring_step(model)
    } else {
        export_ap242(model)
    }
}

pub fn export_ap242(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
    #[cfg(feature = "ap242")]
    {
        crate::ap242::convert(model, spring_step(model)?)
    }
    #[cfg(not(feature = "ap242"))]
    {
        let _ = model;
        Err("rebuild with the ap242 feature to export semantic PMI".into())
    }
}
