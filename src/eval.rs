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
pub fn evaluate(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<Model, String> {
    let (env, parameters) = bindings(&part.bindings, overrides)?;
    if part.solid.sketch != part.sketch.name {
        return Err(format!("unknown sketch {}", part.solid.sketch));
    }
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
    let section = planar::section(&part.sketch, &env)?;
    let plane = part.sketch.plane;
    let height = dim(&part.solid.height)?;
    let offset = part
        .sketch
        .offset
        .as_ref()
        .map(|e| length(e, &env))
        .transpose()?
        .unwrap_or(0.);
    let base = offset
        - match part.solid.sweep {
            Sweep::Up => 0.,
            Sweep::Both => height / 2.,
            Sweep::Down => height,
        };
    if !base.is_finite() || !(base + height).is_finite() {
        return Err("invalid sweep bounds".into());
    }
    let mut through = None;
    if let Some(hole) = &part.hole {
        if hole.support.feature != part.solid.name
            || hole.support.role != "top"
            || hole.name == part.solid.name
        {
            return Err("hole requires a distinct name and the extrusion's .top face".into());
        }
        let Section::Rectangle {
            width,
            depth,
            bore: None,
        } = section
        else {
            return Err("named hole requires a plain rectangle".into());
        };
        let center = [length(&hole.at[0], &env)?, length(&hole.at[1], &env)?];
        let d = dim(&hole.diameter)?;
        if center[0].abs() + d / 2. >= width / 2. || center[1].abs() + d / 2. >= depth / 2. {
            return Err("hole must lie strictly inside plate".into());
        }
        through = Some(ThroughHole {
            name: hole.name.clone(),
            center,
            diameter: d,
        });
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
            RequirementKind::Datum
                if face.feature == part.solid.name
                    && matches!(face.role.as_str(), "top" | "bottom") =>
            {
                let cap = if face.role == "top" {
                    Cap::Top
                } else {
                    Cap::Bottom
                };
                if pmi.datums.iter().any(|d| d.cap == cap) {
                    return Err("duplicate datum face".into());
                }
                pmi.datums.push(DatumFace {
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
    let model = Model {
        plane,
        base,
        frames: frames(part, &env, through.as_ref(), height, base)?,
        metadata: part.metadata.clone(),
        sketch: part.sketch.name.clone(),
        profile: part.sketch.profile_name.clone(),
        hole: through,
        pmi,
        name: part.name.clone(),
        parameters,
        section,
        height,
        feature: part.solid.name.clone(),
    };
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
fn frames(
    part: &Part,
    env: &Env,
    hole: Option<&ThroughHole>,
    height: f64,
    base: f64,
) -> Result<BTreeMap<String, Frame>, String> {
    let mut out = BTreeMap::new();
    let direction = |v: &[Expr; 3]| {
        unit([
            scalar(&v[0], env)?,
            scalar(&v[1], env)?,
            scalar(&v[2], env)?,
        ])
    };
    let plane = part.sketch.plane;
    let cap = |face: &FaceRef| -> Result<Frame, String> {
        let top = match face.role.as_str() {
            "top" | "end" => true,
            "bottom" | "start" => false,
            _ => return Err("expected a planar extrusion cap".into()),
        };
        if face.feature != part.solid.name {
            return Err(format!("unknown support {}", face.feature));
        }
        Ok(Frame {
            origin: plane.world([0., 0.], base + if top { height } else { 0. }),
            z: plane.world([0., 0.], if top { 1. } else { -1. }),
            x: plane.world([1., 0.], 0.),
        })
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
                let w = plane.local(f.origin)[2];
                let a = length(&at[0], env)?;
                let b = length(&at[1], env)?;
                f.origin = if at.len() == 3 {
                    [a, b, length(&at[2], env)?]
                } else {
                    plane.world([a, b], w)
                };
                if (plane.local(f.origin)[2] - w).abs() > 1e-8 {
                    return Err("point outside frame plane".into());
                }
                f
            }
            Placement::Axis {
                hole: name,
                support,
            } => {
                let h = hole
                    .filter(|h| h.name == *name)
                    .ok_or_else(|| format!("unknown hole {name}"))?;
                let mut f = cap(support)?;
                f.origin = plane.world(h.center, plane.local(f.origin)[2]);
                f
            }
        };
        if out.insert(decl.name.clone(), frame).is_some() {
            return Err(format!("duplicate frame {}", decl.name));
        }
    }
    Ok(out)
}
