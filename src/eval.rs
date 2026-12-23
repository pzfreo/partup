#[path = "planar.rs"]
mod planar;
use crate::{ast::*, ir::*};
use std::collections::BTreeMap;

#[path = "math.rs"]
mod math;
use math::*;
pub(crate) fn check_bindings(items: &[Binding]) -> Result<(), String> {
    bindings(items, &Default::default()).map(|_| ())
}
fn bindings(
    items: &[Binding],
    overrides: &BTreeMap<String, f64>,
) -> Result<(Env, Vec<Parameter>), String> {
    let mut env = Env::new();
    let mut parameters = vec![];
    for b in items {
        if env.contains_key(&b.name) || env.contains_key(&format!("{}.x", b.name)) {
            return Err(format!("duplicate binding {}", b.name));
        }
        if let (BindingKind::Let, ExprKind::Pair(pair)) = (&b.kind, &b.value.kind) {
            for (axis, e) in ["x", "y"].iter().zip(pair.iter()) {
                env.insert(format!("{}.{axis}", b.name), eval(e, &env)?);
            }
            continue;
        }
        let val = match &b.kind {
            BindingKind::Let => eval(&b.value, &env)?,
            BindingKind::Parameter { kind, range, label } => {
                let default = typed(&b.value, &env, *kind)?;
                let bounded = range.is_some();
                let range = if let Some([a, b]) = range {
                    [typed(a, &env, *kind)?, typed(b, &env, *kind)?]
                } else {
                    [f64::NEG_INFINITY, f64::INFINITY]
                };
                let n = *overrides.get(&b.name).unwrap_or(&default);
                let value = parameter(n, *kind)?;
                for v in [default, n] {
                    if !(range[0]..=range[1]).contains(&v) {
                        return Err(format!("{}: {v} outside range {range:?}", b.name));
                    }
                }
                parameters.push(Parameter {
                    name: b.name.clone(),
                    label: label.clone(),
                    range,
                    default,
                    kind: *kind,
                    value: n,
                    bounded,
                });
                value
            }
        };
        env.insert(b.name.clone(), val);
    }
    for id in overrides.keys() {
        if !parameters.iter().any(|p| p.name == *id) {
            return Err(format!("unknown parameter {id}"));
        }
    }
    Ok((env, parameters))
}
fn cap_key(face: &FaceRef) -> Result<(String, bool), String> {
    let top = match face.role.as_str() {
        "top" | "end" => true,
        "bottom" | "start" => false,
        _ => return Err("expected top or bottom cap".into()),
    };
    Ok((
        format!("{}.{}", face.feature, if top { "top" } else { "bottom" }),
        top,
    ))
}

fn xyz(v: &[Expr; 3], env: &Env) -> Result<[f64; 3], String> {
    Ok([
        length(&v[0], env)?,
        length(&v[1], env)?,
        length(&v[2], env)?,
    ])
}
fn history(part: &Part, env: &mut Env) -> Result<(SweepFeature, Vec<Operation>), String> {
    let mut sketches = BTreeMap::new();
    let mut features = BTreeMap::<String, (Plane, f64, f64)>::new();
    let mut names = std::collections::BTreeSet::new();
    let mut first = None;
    let mut following = vec![];
    let len = |v: &Option<Expr>, env: &Env| {
        v.as_ref()
            .map(|e| length(e, env))
            .transpose()
            .map(|n| n.unwrap_or(0.))
    };
    for item in &part.history {
        match item {
            Statement::Let(id, expr) => {
                if env.contains_key(id) || env.contains_key(&format!("{id}.x")) {
                    return Err(format!("duplicate binding {id}"));
                }
                if let ExprKind::Pair(pair) = &expr.kind {
                    for (axis, e) in ["x", "y"].iter().zip(pair.iter()) {
                        env.insert(format!("{id}.{axis}"), eval(e, env)?);
                    }
                } else {
                    env.insert(id.clone(), eval(expr, env)?);
                }
            }
            Statement::Sketch(s) => {
                let (plane, offset, sign, support) = match &s.support {
                    Support::Plane(p) => (*p, len(&s.offset, env)?, 1., None),
                    Support::Face(face) => {
                        let (key, top) = cap_key(face)?;
                        let &(plane, base, h) = features
                            .get(&face.feature)
                            .ok_or_else(|| format!("unknown linear support {key}"))?;
                        let sign = if top { 1. } else { -1. };
                        (
                            plane,
                            base + if top { h } else { 0. } + sign * len(&s.offset, env)?,
                            sign,
                            Some(key),
                        )
                    }
                };
                if sketches
                    .insert(
                        s.name.clone(),
                        (s, plane, offset, sign, support, planar::section(s, env)?),
                    )
                    .is_some()
                {
                    return Err(format!("duplicate sketch {}", s.name));
                }
            }
            Statement::Loft { name, sections } => {
                if !(2..=128).contains(&sections.len()) || !names.insert(name.clone()) {
                    return Err("invalid loft".into());
                }
                let (s, plane, base, _, _, section) =
                    sketches.get(&sections[0]).ok_or("missing loft sketch")?;
                let mut levels = vec![];
                for id in sections {
                    let (_, p, w, _, support, shape) =
                        sketches.get(id).ok_or("missing loft section")?;
                    if p != plane || support.is_some() {
                        return Err("expected parallel independent loft planes".into());
                    }
                    levels.push((*w, shape.clone()));
                }
                let f = SweepFeature {
                    feature: name.clone(),
                    sketch: s.name.clone(),
                    profile: s.profile_name.clone(),
                    section: section.clone(),
                    plane: *plane,
                    base: *base,
                    height: 0.,
                    motion: Motion::Loft { sections: levels },
                    op: Boolean::Add,
                    support: None,
                };
                if first.is_none() {
                    first = Some(f);
                } else {
                    following.push(Operation::Sweep(Box::new(f)));
                }
            }
            Statement::Shell { name, open, wall } => {
                let (_, top) = cap_key(open)?;
                let wall = length(wall, env)?;
                if wall <= 0. || !names.contains(&open.feature) || !names.insert(name.clone()) {
                    return Err("invalid shell".into());
                }
                following.push(Operation::Shell {
                    name: name.clone(),
                    feature: open.feature.clone(),
                    cap: if top { "end" } else { "start" }.into(),
                    wall,
                });
            }
            Statement::Mirror {
                name,
                inputs,
                plane,
            } => {
                if inputs.iter().any(|s| !names.contains(s)) || !names.insert(name.clone()) {
                    return Err("invalid mirror".into());
                }
                following.push(Operation::Mirror {
                    name: name.clone(),
                    inputs: inputs.clone(),
                    plane: *plane,
                });
            }
            Statement::Tube {
                name,
                points,
                diameter,
                bend,
                cut,
            } => {
                let points = points
                    .iter()
                    .map(|v| xyz(v, env))
                    .collect::<Result<Vec<_>, _>>()?;
                let diameter = length(diameter, env)?;
                let bend = bend.as_ref().map(|e| length(e, env)).transpose()?;
                if points.len() < 2
                    || diameter <= 0.
                    || bend.is_some_and(|b| b <= diameter / 2.)
                    || !names.insert(name.clone())
                    || (*cut && first.is_none())
                {
                    return Err(format!("invalid tube {name}"));
                }
                let f = SweepFeature {
                    feature: name.clone(),
                    sketch: String::new(),
                    profile: name.clone(),
                    section: Section::Circle { diameter },
                    plane: Plane::Xy,
                    base: 0.,
                    height: 0.,
                    motion: Motion::Tube { points, bend },
                    op: if *cut { Boolean::Cut } else { Boolean::Add },
                    support: None,
                };
                if first.is_none() {
                    first = Some(f);
                } else {
                    following.push(Operation::Sweep(Box::new(f)));
                }
            }
            Statement::Finish {
                name,
                feature,
                caps,
                radius,
                fillet,
            } => {
                let radius = length(radius, env)?;
                if radius <= 0. || !names.contains(feature) || !names.insert(name.clone()) {
                    return Err(format!("invalid edge finish {name} on {feature}"));
                }
                following.push(Operation::Finish {
                    name: name.clone(),
                    feature: feature.clone(),
                    caps: caps.clone(),
                    radius,
                    fillet: *fillet,
                });
            }
            Statement::Boolean {
                name,
                op,
                left,
                right,
            } => {
                if !names.contains(left) || !names.contains(right) {
                    return Err("boolean operands must be earlier named solids".into());
                }
                if !names.insert(name.clone()) {
                    return Err(format!("duplicate feature {name}"));
                }
                following.push(Operation::Combine {
                    name: name.clone(),
                    op: *op,
                    left: left.clone(),
                    right: right.clone(),
                });
            }
            Statement::Sweep(decl) => {
                if !names.insert(decl.name.clone()) {
                    return Err(format!("duplicate feature {}", decl.name));
                }
                let (s, plane, offset, sign, support, section) = sketches
                    .get(&decl.sketch)
                    .ok_or_else(|| format!("unknown sketch {}", decl.sketch))?;
                let (base, height, motion) = if let Some((pitch, turns, about)) = &decl.helix {
                    let Some(Placement::Explicit { origin, z, .. }) = part
                        .frames
                        .iter()
                        .find(|f| f.name == *about)
                        .map(|f| &f.definition)
                    else {
                        return Err("helix requires an explicit axis frame".into());
                    };
                    let pitch = length(pitch, env)?;
                    let turns = scalar(turns, env)?;
                    if pitch <= 0. || !(0.0..=100.).contains(&turns) || turns == 0. {
                        return Err("invalid helix pitch or turn count".into());
                    }
                    let axis = unit([
                        scalar(&z[0], env)?,
                        scalar(&z[1], env)?,
                        scalar(&z[2], env)?,
                    ])?;
                    (
                        *offset,
                        0.,
                        Motion::Helix {
                            axis,
                            origin: xyz(origin, env)?,
                            pitch,
                            turns,
                        },
                    )
                } else if let Some(axis) = &decl.axis {
                    let at = len(&decl.at, env)?;
                    let (origin, direction) = match axis {
                        Axis::X => ([0., at], [1., 0.]),
                        Axis::Y => ([at, 0.], [0., 1.]),
                        Axis::Vector(v) => {
                            let (x, y) = (scalar(&v[0], env)?, scalar(&v[1], env)?);
                            let n = x.hypot(y);
                            if n == 0. || !n.is_finite() {
                                return Err("invalid revolution axis".into());
                            }
                            ([-y / n * at, x / n * at], [x / n, y / n])
                        }
                    };
                    let degrees = decl
                        .angle
                        .as_ref()
                        .map(|e| typed(e, env, ParameterType::Angle))
                        .transpose()?
                        .unwrap_or(360.);
                    if degrees == 0. || degrees.abs() > 360. {
                        return Err("turn must be nonzero and at most 360 degrees".into());
                    }
                    (
                        *offset,
                        0.,
                        Motion::Revolve {
                            origin,
                            direction,
                            radians: degrees.to_radians(),
                        },
                    )
                } else if let Some(height) = &decl.height {
                    let h = length(height, env)?;
                    if h <= 0. {
                        return Err("expected positive sweep depth".into());
                    }
                    // A depth cut sinks into the supporting plane. An explicit
                    // from value starts a positive interval at that offset.
                    let inward = decl.from.is_none() && decl.op != Boolean::Add;
                    let dir = if inward { -sign } else { *sign };
                    let start = offset + sign * len(&decl.from, env)?;
                    let base = match decl.sweep {
                        Sweep::Both => start - h / 2.,
                        Sweep::Down if dir > 0. => start - h,
                        Sweep::Up if dir < 0. => start - h,
                        _ => start,
                    };
                    features.insert(decl.name.clone(), (*plane, base, h));
                    (base, h, Motion::Linear)
                } else {
                    (*offset, 0., Motion::Through)
                };
                if !base.is_finite() || !(base + height).is_finite() {
                    return Err("invalid sweep bounds".into());
                }
                let f = SweepFeature {
                    feature: decl.name.clone(),
                    sketch: s.name.clone(),
                    profile: s.profile_name.clone(),
                    section: section.clone(),
                    plane: *plane,
                    base,
                    height,
                    motion,
                    op: decl.op,
                    support: support.clone(),
                };
                if first.is_none() {
                    if f.op != Boolean::Add {
                        return Err("cannot cut without a solid".into());
                    }
                    first = Some(f);
                } else {
                    following.push(Operation::Sweep(Box::new(f)))
                }
            }
        }
    }
    for (targets, _) in &part.metadata.targeted_colors {
        for key in targets {
            let feature = key.split_once('.').map_or(key.as_str(), |(id, _)| id);
            if !names.contains(feature) && !part.hole.as_ref().is_some_and(|h| h.name == feature) {
                return Err(format!("unknown color target {key}"));
            }
        }
    }
    Ok((first.ok_or("missing solid operation")?, following))
}
pub fn evaluate(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<Model, String> {
    let (mut env, parameters) = bindings(&part.bindings, overrides)?;
    let (first, mut following) = history(part, &mut env)?;
    let section = &first.section;
    let dim = |e: &Expr| {
        let n = length(e, &env)?;
        if n <= 0. {
            Err(format!(
                "byte {}: expected positive dimension",
                e.span.start
            ))
        } else {
            Ok(n)
        }
    };
    let mut through = None;
    if let Some(hole) = &part.hole {
        let center = [length(&hole.at[0], &env)?, length(&hole.at[1], &env)?];
        let d = dim(&hole.diameter)?;
        if hole.name == first.feature
            || following.iter().any(|op| match op {
                Operation::Sweep(f) => f.feature == hole.name,
                Operation::Mirror { name, .. }
                | Operation::Shell { name, .. }
                | Operation::Finish { name, .. }
                | Operation::Combine { name, .. } => *name == hole.name,
            })
        {
            return Err("duplicate hole name".into());
        }
        if !following.is_empty() {
            let (key, top) = cap_key(&hole.support)?;
            let f = std::iter::once(&first)
                .chain(following.iter().filter_map(|op| match op {
                    Operation::Sweep(f) => Some(f.as_ref()),
                    _ => None,
                }))
                .find(|f| f.feature == hole.support.feature && f.motion == Motion::Linear)
                .ok_or("unknown hole support")?;
            let section = Section::Contours(vec![vec![vec![Edge::Arc {
                center,
                radius: d / 2.,
                start: 0.,
                sweep: std::f64::consts::TAU,
            }]]]);
            let tool = SweepFeature {
                feature: hole.name.clone(),
                sketch: hole.name.clone(),
                profile: hole.name.clone(),
                section,
                plane: f.plane,
                base: f.base + if top { f.height } else { 0. },
                height: 0.,
                motion: Motion::Through,
                op: Boolean::Cut,
                support: Some(key),
            };
            following.push(Operation::Sweep(Box::new(tool)));
        } else {
            if hole.support.feature != first.feature
                || hole.support.role != "top"
                || first.motion != Motion::Linear
            {
                return Err("hole requires the extrusion's top face".into());
            }
            let Section::Rectangle {
                width,
                depth,
                bore: None,
            } = section
            else {
                return Err("named hole requires a plain rectangle".into());
            };
            if center[0].abs() + d / 2. >= width / 2. || center[1].abs() + d / 2. >= depth / 2. {
                return Err("hole must lie strictly inside plate".into());
            }
            through = Some(ThroughHole {
                name: hole.name.clone(),
                center,
                diameter: d,
            });
        }
    }
    let hole_name = through.as_ref().map(|h| &h.name);
    let mut pmi = Requirements::default();
    let mut names = std::collections::BTreeSet::new();
    for req in &part.requirements {
        if !names.insert(&req.name) {
            return Err(format!("duplicate requirement {}", req.name));
        }
        let face = &req.target;
        let wall = Some(&face.feature) == hole_name && face.role == "wall";
        match &req.kind {
            RequirementKind::Datum if matches!(face.role.as_str(), "top" | "bottom") => {
                let cap = if face.role == "top" {
                    Cap::Top
                } else {
                    Cap::Bottom
                };
                if pmi
                    .datums
                    .iter()
                    .any(|d| d.feature == face.feature && d.cap == cap)
                {
                    return Err("duplicate datum face".into());
                }
                pmi.datums.push(DatumFace {
                    feature: face.feature.clone(),
                    name: req.name.clone(),
                    cap,
                });
            }
            RequirementKind::Fit(class) if wall && class == "H7" && pmi.h7.is_none() => {
                pmi.h7 = Some(req.name.clone())
            }
            RequirementKind::Position { within, datum } if wall && pmi.position.is_none() => {
                let index = pmi
                    .datums
                    .iter()
                    .position(|d| &d.name == datum)
                    .ok_or_else(|| format!("unknown datum {datum}"))?;
                pmi.position = Some(PositionZone {
                    name: req.name.clone(),
                    diameter: dim(within)?,
                    datum: index,
                });
            }
            _ => {
                return Err(format!(
                    "{}: unsupported or duplicate requirement on {}.{} (use top/bottom for datums, a named hole wall for H7 or position)",
                    req.name, face.feature, face.role
                ));
            }
        }
    }
    let mut model = Model {
        first,
        following,
        topology: Topology::default(),
        evaluated: None,
        frames: Default::default(),
        metadata: part.metadata.clone(),
        hole: through,
        pmi,
        name: part.name.clone(),
        parameters,
    };
    crate::step::inspect(&mut model)?;
    for datum in &model.pmi.datums {
        let role = if datum.cap == Cap::Top {
            "top"
        } else {
            "bottom"
        };
        let key = format!("{}.{role}", datum.feature);
        model.topology.face(&key)?;
        if !model
            .sweeps()
            .any(|f| f.feature == datum.feature && f.motion == Motion::Linear)
        {
            return Err("datum requires a linear sweep cap".into());
        }
    }
    model.frames = frames(part, &env, &model)?;
    let m = model.measurements();
    if m.volume <= 0.
        || !m.volume.is_finite()
        || !m.centroid.iter().all(|x| x.is_finite())
        || !m.dimensions.iter().all(|x| x.is_finite() && *x > 0.)
    {
        return Err("invalid sketch measurements".into());
    }
    Ok(model)
}

fn unit(v: [f64; 3]) -> Result<[f64; 3], String> {
    let norm = v[0].hypot(v[1]).hypot(v[2]);
    if norm == 0. || !norm.is_finite() {
        return Err("invalid frame direction".into());
    }
    Ok(v.map(|a| a / norm))
}
fn frames(part: &Part, env: &Env, model: &Model) -> Result<BTreeMap<String, Frame>, String> {
    let mut out = BTreeMap::new();
    let direction = |v: &[Expr; 3]| {
        unit([
            scalar(&v[0], env)?,
            scalar(&v[1], env)?,
            scalar(&v[2], env)?,
        ])
    };
    let cap = |face: &FaceRef| -> Result<Frame, String> {
        let (key, _) = cap_key(face)?;
        model.topology.face(&key)?;
        model
            .topology
            .planes
            .get(&key)
            .cloned()
            .ok_or_else(|| format!("not a planar cap: {key}"))
    };
    for decl in &part.frames {
        let frame = match &decl.definition {
            Placement::Explicit { origin, z, x } => {
                let origin = [
                    length(&origin[0], env)?,
                    length(&origin[1], env)?,
                    length(&origin[2], env)?,
                ];
                let z = direction(z)?;
                let x = if let Some(v) = x {
                    direction(v)?
                } else if z[0].abs() < 0.9 {
                    [1., 0., 0.]
                } else {
                    [0., 1., 0.]
                };
                let dot = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
                if dot.abs() > 1. - 1e-12 {
                    return Err("parallel frame directions".into());
                }
                let x = unit(std::array::from_fn(|i| x[i] - dot * z[i]))?;
                Frame { origin, x, z }
            }
            Placement::Face { support, at } => {
                let mut f = cap(support)?;
                if !(2..=3).contains(&at.len()) {
                    return Err("expected 2 or 3 coordinates".into());
                }
                let a = length(&at[0], env)?;
                let b = length(&at[1], env)?;
                let k =
                    f.z.iter()
                        .position(|v| v.abs() > 1. - 1e-8)
                        .ok_or("oblique frame needs explicit placement")?;
                if at.len() == 3 {
                    let point = [a, b, length(&at[2], env)?];
                    if (point[k] - f.origin[k]).abs() > 1e-8 {
                        return Err("point outside frame plane".into());
                    }
                    f.origin = point;
                } else {
                    f.origin = match k {
                        0 => [f.origin[0], a, b],
                        1 => [a, f.origin[1], b],
                        _ => [a, b, f.origin[2]],
                    };
                }
                f
            }
            Placement::Axis {
                hole: name,
                support,
            } => {
                let h = model
                    .hole
                    .as_ref()
                    .filter(|h| h.name == *name)
                    .ok_or_else(|| format!("unknown hole {name}"))?;
                let mut f = cap(support)?;
                f.origin = model.plane.world(h.center, model.plane.local(f.origin)[2]);
                f
            }
        };
        if out.insert(decl.name.clone(), frame).is_some() {
            return Err(format!("duplicate frame {}", decl.name));
        }
    }
    Ok(out)
}
