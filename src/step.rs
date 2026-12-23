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
fn along_path(
    points: &[[f64; 3]],
    bend: Option<f64>,
    profile: &Profile,
    name: &str,
    section: Option<&crate::ir::Frame>,
) -> Result6<Brep> {
    use springrep::sweep::{Leg, along};
    let segments: Vec<_> = points
        .windows(2)
        .map(|p| vector(p[1]) - vector(p[0]))
        .collect();
    let mut dir = segments[0].unit().ok_or("zero length tube segment")?;
    let mut profile = profile.clone();
    let first = vector(points[0]);
    let x = if let Some(s) = section {
        use springrep::profile::Segment;
        let (z, x) = (vector(s.z), vector(s.x));
        let delta = first - vector(s.origin);
        if delta.dot(z).abs() > 1e-5 || z.cross(dir).norm() > 1e-7 {
            return Err("path must start on and normal to its sketch plane".into());
        }
        // Express the sketch in the moving frame, including paths opposing the sketch normal.
        let sign = z.dot(dir).signum();
        let offset = Vec2::new(delta.dot(x), delta.dot(z.cross(x)));
        let map = |p: Vec2| Vec2::new(p.x - offset.x, sign * (p.y - offset.y));
        for edge in profile.loops.iter_mut().flat_map(|l| l.segments.iter_mut()) {
            match &mut edge.segment {
                Segment::Line { a, b } => {
                    *a = map(*a);
                    *b = map(*b);
                }
                Segment::Circle { center, ccw, .. } => {
                    *center = map(*center);
                    if sign < 0. {
                        *ccw = !*ccw;
                    }
                }
                Segment::Arc {
                    center,
                    start,
                    sweep,
                    ..
                } => {
                    *center = map(*center);
                    *start *= sign;
                    *sweep *= sign;
                }
                _ => return Err("path sweep needs lines and circular arcs".into()),
            }
        }
        profile = profile.normalized()?;
        x
    } else {
        dir.any_perpendicular()
    };
    let base = Frame::new(first, dir, x)?;
    let mut legs = vec![];
    let mut remaining = segments[0].norm();
    for next in &segments[1..] {
        let heading = next.unit().ok_or("zero length tube segment")?;
        let cross = dir.cross(heading);
        let angle = cross.norm().atan2(dir.dot(heading));
        if angle < 1e-12 {
            remaining += next.norm();
            continue;
        }
        let axis = cross.unit().ok_or("tube reverses direction")?;
        let trim = bend.unwrap_or(0.) * (angle / 2.).tan();
        if remaining <= trim || next.norm() <= trim {
            return Err("tube bend exceeds straight run".into());
        }
        legs.push(Leg::Line {
            length: remaining - trim,
        });
        legs.push(if let Some(radius) = bend {
            Leg::Arc {
                radius,
                angle,
                axis,
            }
        } else {
            Leg::Miter { angle, axis }
        });
        remaining = next.norm() - trim;
        dir = heading;
    }
    legs.push(Leg::Line { length: remaining });
    Ok(along(&profile, &base, &legs, name)?)
}
fn profiles_for(section: &Section) -> Result6<Vec<Profile>> {
    let mut profiles = match section {
        Section::SplinePath(runs) => {
            let mut edges = vec![];
            for (i, run) in runs.iter().enumerate() {
                let label = format!("curve_{i}");
                if let [a, b] = run.as_slice() {
                    edges.push(NamedSegment::line(
                        Vec2::new(a[0], a[1]),
                        Vec2::new(b[0], b[1]),
                        &label,
                    ));
                } else {
                    let pts = run
                        .iter()
                        .map(|p| Vec3::new(p[0], p[1], 0.))
                        .collect::<Vec<_>>();
                    let curve = springrep::geom::BSpline::interpolate_bessel(&pts)?;
                    edges.push(NamedSegment::new(
                        springrep::profile::Segment::Spline {
                            curve,
                            reversed: false,
                        },
                        label,
                    ));
                }
            }
            vec![Profile::outline(edges).normalized()?]
        }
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
    if let Section::Contours(islands) = section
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
    Ok(profiles)
}
fn sweep(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
) -> Result6<Brep> {
    let frame = |w: f64| {
        if let Motion::Placed(f) = &model.motion {
            return Frame::new(vector(f.origin) + vector(f.z) * w, vector(f.z), vector(f.x));
        }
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
    if let Motion::Loft { sections } = &model.motion {
        let mut levels = vec![];
        for (w, s) in sections {
            let mut shapes = profiles_for(s)?;
            if shapes.len() != 1 {
                return Err("loft requires one island per section".into());
            }
            levels.push(springrep::loft::Section::new(shapes.remove(0), frame(*w)?));
        }
        return Ok(springrep::loft::loft(&levels, true, &model.feature)?);
    }
    let profiles = profiles_for(&model.section)?;
    if let Motion::Tube { points, bend } = &model.motion {
        return along_path(points, *bend, &profiles[0], &model.feature, None);
    }
    if let Motion::Path {
        frame,
        points,
        bend,
    } = &model.motion
    {
        let [profile] = profiles.as_slice() else {
            return Err("path sweep requires one region".into());
        };
        return along_path(points, *bend, profile, &model.feature, Some(frame));
    }
    let mut solids = profiles.iter().map(|p| match model.motion {
        Motion::Helix {
            origin,
            axis,
            pitch,
            turns,
        } => springrep::sweep::helix(
            p,
            &base,
            &springrep::sweep::Helix {
                origin: vector(origin),
                axis: vector(axis),
                rise: pitch / std::f64::consts::TAU,
                sign: 1.,
            },
            turns * std::f64::consts::TAU,
            &model.feature,
        ),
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
            Operation::Spin { inputs, .. } | Operation::Mirror { inputs, .. } => {
                inputs.iter().collect()
            }
            Operation::Combine { left, right, .. } => vec![left, right],
            _ => vec![],
        })
        .collect();
    let mut named = BTreeMap::new();
    let mut mirrored_kinds = BTreeMap::new();
    if needed.contains(&m.feature) {
        named.insert(&m.feature, solid.clone());
    }
    for op in &m.following {
        solid = match op {
            Operation::Spin {
                name,
                inputs,
                count,
                axis,
            } => {
                let mut group = None;
                for input in inputs {
                    if !m
                        .sweeps()
                        .any(|s| s.feature == *input && s.op == Boolean::Add)
                    {
                        return Err("spin requires additive sweeps".into());
                    }
                    let tool = named.get(input).ok_or("missing spin input")?;
                    group = Some(if let Some(prev) = group {
                        combine(&prev, tool, Boolean::Add)?
                    } else {
                        tool.clone()
                    });
                }
                let seed = group.ok_or("empty spin")?;
                let mut direction = [0.; 3];
                direction[*axis] = 1.;
                let mut result = solid;
                let mut pattern = seed.clone();
                for i in 1..*count {
                    let mut copy = seed.clone();
                    copy.transform(&springrep::math::Transform::rotation(
                        Vec3::ZERO,
                        vector(direction),
                        std::f64::consts::TAU * i as f64 / *count as f64,
                    ));
                    copy.rename_faces(|n| {
                        let mut k = n.clone();
                        k.feature = name.clone();
                        [k]
                    });
                    result = combine(&result, &copy, Boolean::Add)?;
                    if needed.contains(name) {
                        pattern = combine(&pattern, &copy, Boolean::Add)?;
                    }
                }
                if needed.contains(name) {
                    named.insert(name, pattern);
                }
                result
            }
            Operation::Drill(p) => {
                let t = topology(&solid, m);
                if !t.faces.contains_key(&p.support) {
                    return Err(format!("missing hole support {}", p.support).into());
                }
                mirrored_kinds.insert(p.name.clone(), Boolean::Cut);
                let mut result = solid;
                let mut tools = Brep::new();
                let sign = if p.top { -1. } else { 1. };
                let bb = measure::bbox(&result);
                let through = (bb.max - bb.min).norm() + 1.;
                for &center in &p.centers {
                    let frame = |w| {
                        Frame::new(
                            vector(p.plane.world(center, w)),
                            vector(p.plane.world([0., 0.], sign)),
                            vector(p.plane.world([1., 0.], 0.)),
                        )
                    };
                    let radius = p.diameter / 2.;
                    let mut tool = springrep::primitive::cylinder(
                        &frame(p.start)?,
                        radius,
                        p.depth.unwrap_or(through),
                        &p.name,
                    )?;
                    if let Some(d) = p.countersink {
                        let cone = springrep::primitive::cone(
                            &frame(p.start)?,
                            d / 2.,
                            radius,
                            d / 2. - radius,
                            &p.name,
                        )?;
                        tool = combine(&tool, &cone, Boolean::Add)?;
                    }
                    let next = combine(&result, &tool, Boolean::Cut)?;
                    if measure::volume(&next) >= measure::volume(&result) {
                        return Err(format!("{}: hole misses stock", p.name).into());
                    }
                    result = next;
                    if needed.contains(&p.name) {
                        tools.append(&tool);
                    }
                }
                if needed.contains(&p.name) {
                    named.insert(&p.name, tools);
                }
                result
            }
            Operation::Shell {
                name,
                feature,
                cap,
                wall,
            } => {
                // Only planar shells have a bounded, tested inward offset here.
                if solid
                    .face_ids()
                    .any(|id| !matches!(solid.face(id).surface, Surface::Plane(_)))
                {
                    return Err("shell currently requires planar faces".into());
                }
                let faces: Vec<_> = solid
                    .face_ids()
                    .filter(|&id| {
                        solid
                            .face(id)
                            .names
                            .iter()
                            .any(|f| f.feature == *feature && f.face == *cap)
                    })
                    .collect();
                if faces.len() != 1 {
                    return Err("shell needs one opening".into());
                }
                let result = springrep::edit::shell(
                    &solid,
                    &faces,
                    *wall,
                    springrep::edit::Wall::Inward,
                    name,
                )?;
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
            Operation::Mirror {
                name,
                inputs,
                plane,
            } => {
                let mut combined = None;
                let mut kind = None;
                for input in inputs {
                    let mut tool = named.get(input).ok_or("missing mirror operand")?.clone();
                    let op = m.sweeps().find(|s| s.feature == *input).map_or_else(
                        || mirrored_kinds.get(input).copied().unwrap_or(Boolean::Add),
                        |f| f.op,
                    );
                    if kind.replace(op).is_some_and(|k| k != op) || op == Boolean::Intersect {
                        return Err("mirror requires like additive or subtractive features".into());
                    }
                    let [x, y, z] = plane.world([0., 0.], 1.).map(|v| 1. - 2. * v.abs());
                    tool.transform_similar([[x, 0., 0.], [0., y, 0.], [0., 0., z]], Vec3::ZERO)?;
                    tool.rename_faces(|n| {
                        let mut label = n.clone();
                        label.feature = name.clone();
                        [label]
                    });
                    combined = Some(if let Some(prev) = combined {
                        combine(&prev, &tool, Boolean::Add)?
                    } else {
                        tool
                    });
                }
                let tool = combined.ok_or("empty mirror")?;
                let op = kind.ok_or("missing mirror kind")?;
                mirrored_kinds.insert(name.clone(), op);
                let result = combine(&solid, &tool, op)?;
                if needed.contains(name) {
                    named.insert(name, tool);
                }
                result
            }
            Operation::Finish {
                name,
                feature,
                caps,
                radius,
                fillet,
            } => {
                let mut seen = BTreeSet::new();
                let mut selected = Vec::new();
                for id in solid.edge_ids() {
                    let e = solid.edge(id);
                    if e.is_degenerate() {
                        continue;
                    }
                    let roles: Vec<_> = solid
                        .edge_uses(id)
                        .iter()
                        .flat_map(|u| &solid.face(solid.coedge_face(*u)).names)
                        .filter(|n| n.feature == *feature)
                        .map(|n| n.face.as_str())
                        .collect();
                    if caps.is_empty() {
                        if !roles.is_empty()
                            && matches!(e.curve, Some(springrep::geom::Curve::Circle(_)))
                        {
                            selected.push(id);
                        }
                    } else if roles.iter().any(|r| !matches!(*r, "start" | "end")) {
                        for cap in caps {
                            if roles.contains(&cap.as_str()) {
                                seen.insert(cap);
                                selected.push(id);
                                break;
                            }
                        }
                    }
                }
                if selected.is_empty() || seen.len() != caps.len() {
                    return Err(format!("missing or duplicate edge selection for {feature}").into());
                }
                let result = if *fillet {
                    springrep::blend::fillet_edges(&solid, &selected, *radius, name)
                } else {
                    springrep::blend::chamfer_edges(&solid, &selected, *radius, name)
                }?;
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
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
                    let key = format!(
                        "{}.{}",
                        name.feature,
                        if dot > 0. { "top" } else { "bottom" }
                    );
                    let entry = t
                        .extremities
                        .entry(key.clone())
                        .or_insert_with(|| p.clone());
                    if (vector(p.origin) - vector(entry.origin)).dot(vector(p.z)) > 0. {
                        *entry = p.clone();
                    }
                    keys.insert(key);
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
    if !m.following.is_empty()
        || m.motion != Motion::Linear
        || matches!(m.section, Section::SplinePath(_))
    {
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
