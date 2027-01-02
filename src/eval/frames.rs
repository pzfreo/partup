//! Named frame evaluation, radial pitch recovery, and assembly frame/binding adapters.
use super::*;

pub(super) fn unit(v: [f64; 3]) -> Result<[f64; 3]> {
    let norm = v[0].hypot(v[1]).hypot(v[2]);
    if norm == 0. || !norm.is_finite() {
        return Err(Error::model("invalid frame direction"));
    }
    Ok(v.map(|a| a / norm))
}
// A rounded radial frame can tilt an entire mounting face. Recover a
// tangent and a simple pitch only when they reproduce *all* the supplied
// direction cosines rounded to seven decimal places.
fn radial_frame(origin: [f64; 3], x: [f64; 3], z: [f64; 3]) -> Option<Frame> {
    let r = origin[0].hypot(origin[1]);
    if r == 0. || x[2] != 0. || z[2] == 0. || z[2].abs() >= 1. {
        return None;
    }
    let (c, s) = (origin[0] / r, origin[1] / r);
    let agrees = |given: [f64; 3], exact: [f64; 3]| {
        given
            .iter()
            .zip(exact)
            .all(|(v, w)| *v == (w * 1e7).round() / 1e7)
    };
    let tangent = [-s, c, 0.];
    if !agrees(x, tangent) {
        return None;
    }
    let slope = z[2] / z[0].hypot(z[1]);
    for run in 1..=64 {
        let run = run as f64;
        let rise = (slope * run).round();
        if rise.abs() > 64. {
            break;
        }
        let len = run.hypot(rise);
        let axis = [run * c / len, run * s / len, rise / len];
        if agrees(z, axis) {
            return Some(Frame {
                origin,
                x: tangent,
                z: axis,
            });
        }
    }
    None
}
pub(super) fn explicit_frame(place: &Placement, env: &Env) -> Result<Frame> {
    let direction = |v: &[Expr; 3]| -> Result<[f64; 3]> {
        Ok([
            scalar(&v[0], env)?,
            scalar(&v[1], env)?,
            scalar(&v[2], env)?,
        ])
    };
    match place {
        Placement::Explicit { origin, z, x } => {
            let origin = [
                length(&origin[0], env)?,
                length(&origin[1], env)?,
                length(&origin[2], env)?,
            ];
            let raw_z = direction(z)?;
            let z = unit(raw_z)?;
            let x = if let Some(v) = x {
                let raw_x = direction(v)?;
                if let Some(f) = radial_frame(origin, raw_x, raw_z) {
                    return Ok(f);
                }
                unit(raw_x)?
            } else if z[0].abs() < 0.9 {
                [1., 0., 0.]
            } else {
                [0., 1., 0.]
            };
            let dot = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
            if dot.abs() > 1. - 1e-12 {
                return Err(Error::model("parallel frame directions"));
            }
            let x = unit(std::array::from_fn(|i| x[i] - dot * z[i]))?;
            Ok(Frame { origin, x, z })
        }
        _ => Err(Error::model("expected explicit frame")),
    }
}
fn spin_frames(
    seed: &Placement,
    count: &Expr,
    axis: usize,
    step: Option<&Expr>,
    env: &Env,
) -> Result<Vec<Frame>> {
    let n = typed(count, env, ParameterType::Count)?;
    if !(1. ..=1024.).contains(&n) || n.fract() != 0. {
        return Err(Error::model("invalid frame count"));
    }
    let f = explicit_frame(seed, env)?;
    let step = step
        .map(|angle| typed(angle, env, ParameterType::Angle))
        .transpose()?
        .map(|degrees| (degrees % 360.).to_radians());
    let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
    Ok((0..n as usize)
        .map(|i| {
            let angle = match step {
                Some(step) => step * i as f64,
                None => std::f64::consts::TAU * i as f64 / n,
            };
            let (s, c) = angle.sin_cos();
            let rotate = |mut v: [f64; 3]| {
                (v[a], v[b]) = (c * v[a] - s * v[b], s * v[a] + c * v[b]);
                v
            };
            Frame {
                origin: rotate(f.origin),
                x: rotate(f.x),
                z: rotate(f.z),
            }
        })
        .collect())
}
/// Translate the existing drilling basis along its inward direction,
/// preserving its historical centers and face-local tangent basis.
fn translated_drill_frames(p: &crate::ir::DrillPattern, depth: f64) -> Vec<Frame> {
    use springrep::math::Vec3;
    let v = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let a = |v: Vec3| [v.x, v.y, v.z];
    let (origin, x, z) = if let Some(frame) = &p.placement {
        (v(frame.origin), v(frame.x), v(frame.z))
    } else {
        let sign = if p.top { 1. } else { -1. };
        (
            v(p.plane.world([0., 0.], p.start)),
            v(p.plane.world([1., 0.], 0.)),
            v(p.plane.world([0., 0.], sign)),
        )
    };
    let y = if p.placement.is_some() {
        z.cross(x)
    } else {
        v(p.plane.world([0., 1.], 0.))
    };
    // Principal-face drilling already transforms the stored centers into
    // sketch coordinates. Its lower XZ/YZ face reverses the local U basis,
    // while the lower XY face reverses V. Explicit placements own their basis.
    let seat_x = if p.placement.is_none() && !p.top && p.plane != Plane::Xy {
        -x
    } else {
        x
    };
    p.centers
        .iter()
        .map(|[dx, dy]| Frame {
            origin: a(origin + x * *dx + y * *dy - z * depth),
            x: a(seat_x),
            z: a(z),
        })
        .collect()
}

/// The counterbore pattern uses a single actual common floor plane. Validate
/// every complete annular floor against its originally drilled center, radii
/// and outward normal before emitting the existing ordered set of axes.
fn counterbore_frames(
    p: &crate::ir::DrillPattern,
    index: Option<usize>,
    solid: &springrep::topo::Brep,
) -> Result<Vec<Frame>> {
    use springrep::{
        geom::{Curve, Surface},
        math::Vec3,
        tol::LINEAR,
    };
    let [diameter, depth] = p
        .counterbore
        .ok_or_else(|| Error::model("axis requires a counterbore floor"))?;
    if index.is_some_and(|i| i >= p.centers.len()) {
        return Err(Error::model("counterbore floor index out of range"));
    }
    let v = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let floor = |center: Vec3, z: Vec3| {
        let mut matching = solid.face_ids().filter(|&id| {
            let face = solid.face(id);
            let Surface::Plane(plane) = &face.surface else {
                return false;
            };
            let normal = if face.reversed {
                -plane.frame.z
            } else {
                plane.frame.z
            };
            if normal.dist(z) > 1e-9
                || z.dot(plane.frame.origin - center).abs() > LINEAR
                || !face.names.iter().any(|n| n.feature == p.name)
                || face.loops.len() != 2
            {
                return false;
            }
            face.loops
                .iter()
                .zip([diameter / 2., p.diameter / 2.])
                .all(|(&lp, radius)| {
                    let mut angle = 0.;
                    for &cid in &solid.lp(lp).coedges {
                        let edge = solid.edge(solid.coedge(cid).edge);
                        let Some(Curve::Circle(circle)) = &edge.curve else {
                            return false;
                        };
                        if circle.frame.origin.dist(center) > LINEAR
                            || (circle.radius - radius).abs() > LINEAR
                            || circle.frame.z.dot(z).abs() < 1. - 1e-10
                        {
                            return false;
                        }
                        angle += (edge.range.1 - edge.range.0).abs();
                    }
                    (angle - std::f64::consts::TAU).abs() < 1e-8
                })
        });
        matching.next().is_some() && matching.next().is_none()
    };
    let frames = translated_drill_frames(p, depth);
    for frame in &frames {
        if !floor(v(frame.origin), v(frame.z)) {
            return Err(Error::model(
                "axis requires a surviving unique complete counterbore floor",
            ));
        }
    }
    Ok(frames)
}

/// The near witness selects the historical entry support, never a single
/// center and never a fresh pick on the final geometry (it can be in a bore).
fn near_drill_frames(
    p: &crate::ir::DrillPattern,
    witness: [f64; 3],
    solid: &springrep::topo::Brep,
) -> Result<Vec<Frame>> {
    use springrep::{math::Vec3, tol::LINEAR};
    let v = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    if p.placement.is_some()
        || p.witness
            .is_none_or(|point| v(point).dist(v(witness)) > LINEAR)
    {
        return Err(Error::model(
            "axis near support must repeat the original planar hole witness",
        ));
    }
    let frames = translated_drill_frames(p, 0.);
    if !surviving_entry_circles(p, &frames, solid, None) {
        return Err(Error::model(
            "axis near requires every original entry circle to survive on its support plane",
        ));
    }
    Ok(frames)
}

// Require complete surviving entry circles with actual adjacent planar and
// hole faces. A qualified side additionally requires that plane's historical
// feature and canonical face label, not merely a coincident plane.
fn surviving_entry_circles(
    p: &DrillPattern,
    frames: &[Frame],
    solid: &springrep::topo::Brep,
    entry_key: Option<(&str, &str)>,
) -> bool {
    use springrep::{
        geom::{Curve, Surface},
        math::Vec3,
        tol::LINEAR,
    };
    let v = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let radius = p
        .counterbore
        .map(|[d, _]| d)
        .or(p.countersink)
        .unwrap_or(p.diameter)
        / 2.;
    // A complete drilled entry circle must survive on the historical plane.
    // The edge can consist of seam fragments and may belong to any of the
    // coplanar support fragments the original hole declaration validated.
    for frame in frames {
        let center = v(frame.origin);
        let normal = v(frame.z);
        let mut angle = 0.;
        for id in solid.edge_ids() {
            let edge = solid.edge(id);
            let Some(Curve::Circle(circle)) = &edge.curve else {
                continue;
            };
            if circle.frame.origin.dist(center) > LINEAR
                || (circle.radius - radius).abs() > LINEAR
                || circle.frame.z.dot(normal).abs() < 1. - 1e-10
            {
                continue;
            }
            let &[a, b] = solid.edge_uses(id) else {
                continue;
            };
            let on_entry = |id| {
                let face = solid.face(solid.coedge_face(id));
                let Surface::Plane(plane) = &face.surface else {
                    return false;
                };
                if entry_key.is_some_and(|(feature, role)| {
                    !face
                        .names
                        .iter()
                        .any(|name| name.feature == feature && name.face == role)
                }) {
                    return false;
                }
                let n = if face.reversed {
                    -plane.frame.z
                } else {
                    plane.frame.z
                };
                n.dist(normal) < 1e-9 && normal.dot(plane.frame.origin - center).abs() <= LINEAR
            };
            let on_hole = |id| {
                let face = solid.face(solid.coedge_face(id));
                !matches!(face.surface, Surface::Plane(_))
                    && face.names.iter().any(|name| name.feature == p.name)
            };
            if (on_entry(a) && on_hole(b)) || (on_entry(b) && on_hole(a)) {
                angle += (edge.range.1 - edge.range.0).abs();
            }
        }
        if (angle - std::f64::consts::TAU).abs() >= 1e-8 {
            return false;
        }
    }
    true
}

fn drill_axis_frames(p: &DrillPattern, offset: f64, sign: f64) -> impl Iterator<Item = Frame> + '_ {
    p.centers.iter().map(move |&pt| Frame {
        origin: p.plane.world(pt, offset),
        x: p.plane.world([1., 0.], 0.),
        z: p.plane.world([0., 0.], sign),
    })
}

fn project_face_pair(mut f: Frame, a: f64, b: f64) -> Result<Frame> {
    let k =
        f.z.iter()
            .position(|v| v.abs() > 1. - 1e-8)
            .ok_or_else(|| Error::model("oblique frame needs explicit placement"))?;
    let plane = [Plane::Yz, Plane::Xz, Plane::Xy][k];
    let lower = plane.local(f.z)[2] < 0.;
    let (a, b) = if lower {
        if k == 2 { (a, -b) } else { (-a, b) }
    } else {
        (a, b)
    };
    f.origin = match k {
        0 => [f.origin[0], a, b],
        1 => [a, f.origin[1], b],
        _ => [a, b, f.origin[2]],
    };
    Ok(f)
}

// A small angular error can still be significant across a long placement span.
fn project_collection_pair(f: &Frame, a: f64, b: f64) -> Result<Frame> {
    let projected = project_face_pair(f.clone(), a, b)?;
    let distance: f64 = projected
        .origin
        .iter()
        .zip(f.origin)
        .zip(f.z)
        .map(|((p, o), n)| (p - o) * n)
        .sum();
    if !distance.is_finite() || distance.abs() > springrep::tol::LINEAR {
        return Err(Error::model("oblique frame needs explicit placement"));
    }
    Ok(projected)
}

fn frame_x(f: &mut Frame, x: Option<&[Expr; 3]>, env: &Env, orthogonal: bool) -> Result<()> {
    if let Some(dir) = x {
        let dir = unit([
            scalar(&dir[0], env)?,
            scalar(&dir[1], env)?,
            scalar(&dir[2], env)?,
        ])?;
        let dot: f64 = dir.iter().zip(f.z).map(|(a, b)| a * b).sum();
        if dot.abs() > 1. - 1e-12 {
            return Err(Error::model("parallel frame directions"));
        }
        if orthogonal && dot.abs() > springrep::tol::ANGULAR {
            return Err(Error::model("axis x direction must be orthogonal to z"));
        }
        f.x = unit(std::array::from_fn(|i| dir[i] - dot * f.z[i]))?;
    }
    Ok(())
}

fn axis_x(mut frames: Vec<Frame>, x: Option<&[Expr; 3]>, env: &Env) -> Result<Vec<Frame>> {
    for frame in &mut frames {
        frame_x(frame, x, env, true)?;
    }
    Ok(frames)
}

type Frames = (BTreeMap<String, Frame>, BTreeMap<String, Vec<Frame>>);
pub(super) fn frames(
    part: &Part,
    env: &Env,
    model: &Model,
    solid: &springrep::topo::Brep,
    reversed: &BTreeSet<String>,
    frame_side_keys: &BTreeMap<(String, String), String>,
) -> Result<Frames> {
    let mut sets = BTreeMap::new();
    let mut out = BTreeMap::new();
    let side_key = |face: &FaceRef| frame_side_keys.get(&(face.feature.clone(), face.role.clone()));
    let qualified_drill = |hole: &str| {
        part.history.iter().find_map(|statement| match statement {
            Statement::Drill { name, support, .. }
                if name == hole
                    && support
                        .role
                        .starts_with(&format!("side.{}.edge.", support.feature)) =>
            {
                Some(support)
            }
            _ => None,
        })
    };
    let cap = |face: &FaceRef| -> Result<Frame> {
        let key = if let Some(key) = side_key(face) {
            key.clone()
        } else if transverse(face) {
            format!("{}.{}", face.feature, face.role)
        } else {
            cap_key(face, reversed)?.0
        };
        model.topology.face(&key).map_err(Error::model)?;
        model
            .topology
            .planes
            .get(&key)
            .cloned()
            .ok_or_else(|| Error::model(format!("not a planar cap: {key}")))
    };
    let mut seen = BTreeSet::new();
    for (frame_idx, decl) in part.frames.iter().enumerate() {
        let frame_span = part.frame_spans.get(frame_idx).copied();
        (|| -> Result<()> {
            if !seen.insert(&decl.name) {
                return Err(Error::model(format!("duplicate frame {}", decl.name)));
            }
            if let Placement::Axis {
                hole,
                support,
                counterbore_index,
                near,
                x,
            } = &decl.definition
                && let Some(p) = model.following.iter().find_map(|o| match o {
                    Operation::Drill(p) if &p.name == hole => Some(p),
                    _ => None,
                })
            {
                let original = qualified_drill(hole);
                if original.is_some() || side_key(support).is_some() {
                    let Some(key) = side_key(support) else {
                        return Err(Error::model("qualified axis must repeat the original drilling side"));
                    };
                    if original != Some(support) || p.placement.is_some() || key != &p.support || near.is_some() || counterbore_index.is_some() {
                        return Err(Error::model("qualified axis must repeat the original drilling side"));
                    }
                    cap(support)?;
                    let entry_key = key.rsplit_once('.').ok_or_else(|| Error::model("missing qualified drilling side"))?;
                    let frames = translated_drill_frames(p, 0.);
                    if !surviving_entry_circles(p, &frames, solid, Some(entry_key)) {
                        return Err(Error::model("qualified axis requires every original entry circle to survive on the named side"));
                    }
                    let sign = if p.top {1.} else {-1.};
                    let group = drill_axis_frames(p, p.start, sign).collect();
                    sets.insert(decl.name.clone(), axis_x(group, x.as_deref(), env)?);
                    return Ok(());
                }
                if let Some(point) = near {
                    // The resolved drilling support key may reverse start/end
                    // or turn a floor into a cap name. Match the declaration
                    // identity before using the historical evaluated witness.
                    let repeated_support = part.history.iter().any(|statement| {
                        matches!(statement, Statement::Drill {
                            name, support: original, witness: Some(_), ..
                        } if name == hole && original == support)
                    });
                    if !repeated_support {
                        return Err(Error::model(
                            "axis near support must repeat the original planar hole witness",
                        ));
                    }
                    let group = near_drill_frames(p, xyz(point, env)?, solid)?;
                    sets.insert(decl.name.clone(), axis_x(group, x.as_deref(), env)?);
                    return Ok(());
                }
                if support.role == "counterbore_floor" {
                    if support.feature != *hole {
                        return Err(Error::model(
                            "counterbore axis support must be on the same hole pattern",
                        ));
                    }
                    let group = counterbore_frames(p, *counterbore_index, solid)?;
                    sets.insert(decl.name.clone(), axis_x(group, x.as_deref(), env)?);
                    return Ok(());
                }
                if let Some(frame) = &p.placement {
                    let mut target = cap(support)?;
                    let basis_x = frame.x;
                    let [a, b, c] = basis_x;
                    let [u, v, w] = frame.z;
                    let y = [v * c - w * b, w * a - u * c, u * b - v * a];
                    let dot =
                        |d: [f64; 3]| -> f64 { d.iter().zip(frame.z).map(|(i, j)| i * j).sum() };
                    let along = dot(std::array::from_fn(|i| frame.origin[i] - target.origin[i]));
                    if dot(target.z).abs() < 1. - 1e-12
                        || along < 0.
                        || p.depth.is_some_and(|h| along > h)
                    {
                        return Err(Error::model("axis outside drilled span"));
                    }
                    target.x = basis_x;
                    let group = p
                        .centers
                        .iter()
                        .map(|[dx, dy]| Frame {
                            origin: std::array::from_fn(|i| {
                                frame.origin[i] + basis_x[i] * dx + y[i] * dy - frame.z[i] * along
                            }),
                            ..target.clone()
                        })
                        .collect();
                    sets.insert(decl.name.clone(), axis_x(group, x.as_deref(), env)?);
                    return Ok(());
                }
                let mut sign = if p.top { 1. } else { -1. };
                let offset = if support.feature == *hole && support.role == "floor" {
                    p.start
                        - sign
                            * p.depth
                                .ok_or_else(|| Error::model("through hole has no floor"))?
                } else {
                    let key = if support.role == "floor" {
                        floor_key(support, &model.following, reversed)?
                    } else if transverse(support) {
                        format!("{}.{}", support.feature, support.role)
                    } else {
                        cap_key(support, reversed)?.0
                    };
                    if key == p.support {
                        p.start
                    } else {
                        let f =
                            model.topology.planes.get(&key).ok_or_else(|| {
                                Error::model("axis requires a unique planar support")
                            })?;
                        let [a, b, z] = p.plane.local(f.z);
                        let w = p.plane.local(f.origin)[2];
                        let along = (p.start - w) * sign;
                        if a.hypot(b) > 1e-10 || along < 0. || p.depth.is_some_and(|h| along > h) {
                            return Err(Error::model("axis outside drilled span"));
                        }
                        sign = z.signum();
                        w
                    }
                };
                let group = drill_axis_frames(p, offset, sign).collect();
                sets.insert(decl.name.clone(), axis_x(group, x.as_deref(), env)?);
                return Ok(());
            }
            let frame = match &decl.definition {
                Placement::Track(_) => return Ok(()),
                Placement::Explicit { .. } => explicit_frame(&decl.definition, env)?,
                Placement::Spin {
                    seed,
                    count,
                    axis,
                    step,
                } => {
                    sets.insert(
                        decl.name.clone(),
                        spin_frames(seed, count, *axis, step.as_deref(), env)?,
                    );
                    return Ok(());
                }
                Placement::Face {
                    support,
                    near,
                    at,
                    x,
                } => {
                    if side_key(support).is_some() && near.is_some() {
                        return Err(Error::model("qualified side placement requires the unique original face"));
                    }
                    let mut f = if support.role == "counterbore_floor"
                        && matches!(at, FacePlacementPoints::Collection(_))
                        && near.is_none()
                    {
                        let drill = model.following.iter().find_map(|op| match op {
                            Operation::Drill(p) if p.name == support.feature => Some(p),
                            _ => None,
                        }).ok_or_else(|| Error::model("unknown counterbore pattern"))?;
                        let floors = counterbore_frames(drill, None, solid)?;
                        floors.into_iter().next().ok_or_else(|| Error::model("missing counterbore floor"))?
                    } else if let Some(pt) = near {
                        let point = xyz(pt, env)?;
                        let resolved_role = if support.role == "near" {
                            None
                        } else if support.role == "floor" {
                            if let Some(positive) = model.following.iter().find_map(|o| match o {
                                Operation::Split { name, positive, .. }
                                    if *name == support.feature =>
                                {
                                    Some(*positive)
                                }
                                _ => None,
                            }) {
                                Some(if positive { "start" } else { "end" })
                            } else if finite_floor(&model.following, &support.feature) {
                                Some(if reversed.contains(&support.feature) {
                                    "start"
                                } else {
                                    "end"
                                })
                            } else {
                                return Err(Error::model(format!(
                                    "{}.floor requires a trimming split or blind cut",
                                    support.feature
                                )));
                            }
                        } else if support.role == "start" && reversed.contains(&support.feature) {
                            Some("end")
                        } else if support.role == "end" && reversed.contains(&support.feature) {
                            Some("start")
                        } else {
                            Some(support.role.as_str())
                        };
                        crate::step::witnessed_face_plane(
                            solid,
                            &support.feature,
                            resolved_role,
                            point,
                        )?
                    } else if support.role == "floor" {
                        let Some(Operation::Split {
                            plane: Plane::Xy,
                            at,
                            positive,
                            ..
                        }) = model.following.iter().find(
                            |o| matches!(o,Operation::Split{name,..} if *name==support.feature),
                        )
                        else {
                            return Err(Error::model("missing planar split"));
                        };
                        Frame {
                            origin: [0., 0., *at],
                            x: [1., 0., 0.],
                            z: [0., 0., if *positive { -1. } else { 1. }],
                        }
                    } else if side_key(support).is_some() {
                        cap(support)?
                    } else {
                        let key = if transverse(support) {
                            format!("{}.{}", support.feature, support.role)
                        } else {
                            cap_key(support, reversed)?.0
                        };
                        if let Some(end) = model.topology.extremities.get(&key) {
                            end.clone()
                        } else {
                            cap(support)?
                        }
                    };
                    let qualified = side_key(support).is_some();
                    let exactly_cardinal = f.z.iter().position(|v| v.abs() == 1.)
                        .filter(|&k| f.z[(k + 1) % 3] == 0. && f.z[(k + 2) % 3] == 0.);
                    let at = match at {
                        FacePlacementPoints::Coordinates(at) => at,
                        FacePlacementPoints::Collection(pattern) => {
                            // Test the transverse components directly: a dot product near one
                            // can conceal a tilt that changes the heights of distinct points.
                            let cardinal = (0..3).any(|k| {
                                f.z[(k + 1) % 3].hypot(f.z[(k + 2) % 3])
                                    <= springrep::tol::ANGULAR
                            });
                            if !cardinal || (qualified && exactly_cardinal.is_none()) {
                                return Err(Error::model("oblique frame needs explicit placement"));
                            }
                            if let Transform::Named(name) = pattern.as_ref()
                                && env.contains_key(&format!("{name}.$0"))
                            {
                                if support.role == "counterbore_floor" {
                                    return Err(Error::model("expected counterbore floor point collection"));
                                }
                                let pair = Transform::NamedPairs(vec![PlacementPair::Named(name.clone(), frame_span.unwrap_or(0))]);
                                let points = planar::centers(&pair, env)?;
                                let [a, b] = points[0];
                                f = project_collection_pair(&f, a, b)?;
                                frame_x(&mut f, x.as_deref(), env, false)?;
                                out.insert(decl.name.clone(), f);
                                return Ok(());
                            }
                            let points = planar::centers(pattern, env)?;
                            frame_x(&mut f, x.as_deref(), env, false)?;
                            let group = points.into_iter().map(|[a, b]| project_collection_pair(&f, a, b)).collect::<Result<Vec<_>>>()?;
                            sets.insert(decl.name.clone(), group);
                            return Ok(());
                        }
                    };
                    if !(2..=3).contains(&at.len()) {
                        return Err(Error::model("expected 2 or 3 coordinates"));
                    }
                    let a = length(&at[0], env)?;
                    let b = length(&at[1], env)?;
                    let cardinal = if qualified {
                        exactly_cardinal
                    } else {
                        f.z.iter().position(|v| v.abs() > 1. - 1e-8)
                    };
                    if at.len() == 3 {
                        // A world-space anchor is projected orthogonally onto the support plane.
                        let point = [a, b, length(&at[2], env)?];
                        if qualified {
                            f = project_sketch_frame(f, point)?;
                        } else if let Some(k) = cardinal {
                            let mut projected = point;
                            projected[k] = f.origin[k];
                            f.origin = projected;
                        } else {
                            let dist: f64 = point
                                .iter()
                                .zip(f.origin)
                                .zip(f.z)
                                .map(|((p, o), n)| (p - o) * n)
                                .sum();
                            f.origin = std::array::from_fn(|i| point[i] - dist * f.z[i]);
                        }
                    } else {
                        if qualified && cardinal.is_none() {
                            return Err(Error::model("oblique frame needs explicit placement"));
                        }
                        f = project_face_pair(f, a, b)?;
                    }
                    frame_x(&mut f, x.as_deref(), env, false)?;
                    f
                }
                Placement::AxisUnion { holes, support } => {
                    let (key, top) = cap_key(support, reversed)?;
                    let face = cap(support)?;
                    let sign = if top { 1. } else { -1. };
                    let mut group = Vec::new();
                    for name in holes {
                        if qualified_drill(name).is_some() || side_key(support).is_some() {
                            return Err(Error::model("qualified axis must repeat the original drilling side"));
                        }
                        let p = model
                            .following
                            .iter()
                            .find_map(|op| match op {
                                Operation::Drill(p) if &p.name == name => Some(p),
                                _ => None,
                            })
                            .ok_or_else(|| Error::model(format!("unknown hole pattern {name}")))?;
                        let [a, b, z] = p.plane.local(face.z);
                        let w = p.plane.local(face.origin)[2];
                        if p.support != key
                            || p.placement.is_some()
                            || p.witness.is_some()
                            || p.top != top
                            || a.hypot(b) > 1e-10
                            || z.signum() != sign
                            || (w - p.start).abs() > springrep::tol::LINEAR
                        {
                            return Err(Error::model(format!(
                                "combined axis hole {name} requires the same direct planar entry cap"
                            )));
                        }
                        group.extend(drill_axis_frames(p, p.start, sign));
                    }
                    sets.insert(decl.name.clone(), group);
                    return Ok(());
                }
                Placement::Axis {
                    hole: name,
                    support,
                    near,
                    x,
                    ..
                } => {
                    if support.role == "counterbore_floor" {
                        return Err(Error::model("axis requires a surviving counterbore floor"));
                    }
                    if near.is_some() || support.role == "near" {
                        return Err(Error::model(
                            "axis near requires a verified historical planar hole witness",
                        ));
                    }
                    let h = model
                        .hole
                        .as_ref()
                        .filter(|h| h.name == *name)
                        .ok_or_else(|| Error::model(format!("unknown hole {name}")))?;
                    let mut f = cap(support)?;
                    let [a, b, _] = model.first.plane.local(f.z);
                    if a.hypot(b) > 1e-10 {
                        return Err(Error::model("axis outside drilled span"));
                    }
                    f.origin = model
                        .first
                        .plane
                        .world(h.center, model.first.plane.local(f.origin)[2]);
                    frame_x(&mut f, x.as_deref(), env, true)?;
                    f
                }
            };
            if out.insert(decl.name.clone(), frame).is_some() {
                return Err(Error::model(format!("duplicate frame {}", decl.name)));
            }
            Ok(())
        })()
        .map_err(|e| e.with_byte_opt(frame_span))?;
    }
    Ok((out, sets))
}

pub(crate) fn assembly_binding(
    env: &mut Env,
    b: &Binding,
    overrides: &Overrides,
) -> Result<Option<Parameter>> {
    let mut supplied = BTreeMap::new();
    if let Some(value) = overrides.get(&b.name) {
        supplied.insert(b.name.clone(), *value);
    }
    let (next, mut params, special) =
        bindings(std::slice::from_ref(b), &supplied, std::mem::take(env))?;
    if !special.world.is_empty() || !special.formulas.is_empty() || !special.grids.is_empty() {
        return Err(Error::model("unsupported assembly binding"));
    }
    *env = next;
    Ok(params.pop())
}
pub(crate) fn assembly_frame(place: &Placement, env: &Env) -> Result<Frame> {
    explicit_frame(place, env)
}

#[cfg(test)]
mod frame_tests {
    use super::radial_frame;
    #[test]
    fn rounded_radial_pitch_requires_all_six_cosines() {
        let origin = [10., 10., 3.];
        let t = (std::f64::consts::FRAC_1_SQRT_2 * 1e7).round() / 1e7;
        let x = [-t, t, 0.];
        let mut z = [0.5656854, 0.5656854, 0.6];
        let f = radial_frame(origin, x, z).unwrap();
        assert_eq!(f.origin, origin);
        assert!((f.z[0] - 0.8 / 2_f64.sqrt()).abs() < 1e-14);
        z[0] += 0.0000001;
        assert!(radial_frame(origin, x, z).is_none());
        assert!(radial_frame(origin, [0., 1., 0.], z).is_none());
    }
}
