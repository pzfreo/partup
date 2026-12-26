mod planar;
use crate::{Error, Result, ast::*, ir::*};
use std::collections::{BTreeMap, BTreeSet};

mod math;
use math::*;
pub(crate) use math::{Env, Overrides, numeric_overrides};
/// Diagnostic only: validate declarations and binding defaults through the
/// first sketch keyword or tube opening. No geometry or frame resolution is attempted.
pub fn check_preamble(source: &str) -> Result<()> {
    let preamble = crate::parser::preamble_declarations(source)?;
    let (env, _, _) = bindings(&preamble.bindings, &Default::default(), Env::new())
        .map_err(|e| e.resolve_byte(source))?;
    if let Some(com) = &preamble.center_of_mass {
        xyz(com, &env).map_err(|e| e.resolve_byte(source))?;
    }
    Ok(())
}
type Formulas<'a> = BTreeMap<String, (&'a [String], &'a Profile, Env)>;
#[derive(Default)]
struct Special<'a> {
    formulas: Formulas<'a>,
    world: BTreeMap<String, Vec<[f64; 3]>>,
    grids: BTreeMap<String, Vec<Vec<[f64; 3]>>>,
}

fn bind_special<'a>(
    name: &str,
    expr: &'a Expr,
    env: &mut Env,
    special: &mut Special<'a>,
) -> Result<bool> {
    if env.defined(name)
        || env.contains_key(name)
        || env.contains_key(&format!("{name}.x"))
        || env.contains_key(&format!("{name}.0.x"))
        || special.formulas.contains_key(name)
        || special.world.contains_key(name)
        || special.grids.contains_key(name)
    {
        return Err(Error::model(format!("duplicate binding {name}")));
    }
    match &expr.kind {
        ExprKind::Function(params, body) => env.define(name, params, body),
        ExprKind::WorldPoints(pts) => {
            let values = pts
                .iter()
                .map(|p| xyz(p, env))
                .collect::<Result<Vec<_>>>()?;
            special.world.insert(name.into(), values);
        }
        ExprKind::PlotGrid(axes, point) => {
            let [(row, outer), (column, inner)] = axes.as_ref();
            fn stations(e: &[Expr; 3], env: &Env) -> Result<Vec<f64>> {
                let a = scalar(&e[0], env)?;
                let b = scalar(&e[1], env)?;
                let n = typed(&e[2], env, ParameterType::Count)? as usize;
                if !(2..=8192).contains(&n) || a == b {
                    return Err(Error::model("invalid plot grid range"));
                }
                Ok((0..n)
                    .map(|i| a + (b - a) * i as f64 / (n - 1) as f64)
                    .collect())
            }
            let values = stations(outer, env)?;
            let mut rows: Vec<Vec<[f64; 3]>> = Vec::new();
            let mut scope = env.clone();
            for v in &values {
                scope.insert(row.clone(), parameter(*v, ParameterType::Ratio)?);
                let columns = stations(inner, &scope)?;
                if columns.len() * values.len() > 16384
                    || rows.first().is_some_and(|r| r.len() != columns.len())
                {
                    return Err(Error::model("expected bounded rectangular grid"));
                }
                let mut local = scope.clone();
                let mut points = Vec::new();
                for u in columns {
                    local.insert(column.clone(), parameter(u, ParameterType::Ratio)?);
                    points.push(xyz(point, &local)?);
                }
                rows.push(points);
            }
            special.grids.insert(name.into(), rows);
        }
        ExprKind::Grid(rows) => {
            let points = rows
                .iter()
                .map(|row| row.iter().map(|p| xyz(p, env)).collect::<Result<Vec<_>>>())
                .collect::<Result<Vec<_>>>()?;
            special.grids.insert(name.into(), points);
        }
        ExprKind::List(items) => {
            for (i, e) in items.iter().enumerate() {
                let field = match i {
                    0 => "x".into(),
                    1 => "y".into(),
                    2 => "z".into(),
                    _ => i.to_string(),
                };
                env.insert(format!("{name}.{field}"), eval(e, env)?);
            }
        }
        ExprKind::Triple(p) => {
            for (k, e) in ["x", "y", "z"].iter().zip(p.iter()) {
                env.insert(format!("{name}.{k}"), eval(e, env)?);
            }
        }
        ExprKind::Formula(args, body) => {
            if let Profile::Point(p) = body.as_ref() {
                for (axis, e) in ["x", "y"].iter().zip(p) {
                    env.define(&format!("{name}.{axis}"), args, e);
                }
            }
            special
                .formulas
                .insert(name.into(), (args, body, env.clone()));
        }
        ExprKind::Pattern(t) => {
            for (i, p) in planar::centers(t, env)?.iter().enumerate() {
                for (axis, n) in ["x", "y"].iter().zip(p) {
                    env.insert(
                        format!("{name}.{i}.{axis}"),
                        parameter(*n, ParameterType::Length)?,
                    );
                }
            }
        }
        ExprKind::Points(pts) => {
            for (i, p) in pts.iter().enumerate() {
                for (axis, e) in ["x", "y"].iter().zip(p.iter()) {
                    env.insert(format!("{name}.{i}.{axis}"), eval(e, env)?);
                }
            }
        }
        ExprKind::Pair(pair) => {
            for (axis, e) in ["x", "y"].iter().zip(pair.iter()) {
                env.insert(format!("{name}.{axis}"), eval(e, env)?);
            }
        }
        _ => return Ok(false),
    }
    Ok(true)
}
fn bindings<'a>(
    items: &'a [Binding],
    overrides: &Overrides,
    mut env: Env,
) -> Result<(Env, Vec<Parameter>, Special<'a>)> {
    let mut special = Special::default();

    let mut parameters = vec![];
    for b in items {
        if bind_special(&b.name, &b.value, &mut env, &mut special)? {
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
                let n = match overrides.get(&b.name) {
                    Some(v) => v
                        .for_kind(*kind)
                        .map_err(|e| e.context(format!("override {}", b.name)))?,
                    None => default,
                };
                let value = parameter(n, *kind)?;
                for v in [default, n] {
                    if !(range[0]..=range[1]).contains(&v) {
                        return Err(Error::model(format!(
                            "{}: {v} outside range {range:?}",
                            b.name
                        ))
                        .with_byte(b.value.span.start));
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
            return Err(Error::model(format!("unknown parameter {id}")));
        }
    }
    Ok((env, parameters, special))
}
// Linear tools are stored with positive height. Only start/end follow
// the original sweep direction. Top/bottom stay in plane coordinates.
fn cap_key(face: &FaceRef, reversed: &BTreeSet<String>) -> Result<(String, bool)> {
    let top = match face.role.as_str() {
        "top" => true,
        "bottom" => false,
        "end" => !reversed.contains(&face.feature),
        "start" => reversed.contains(&face.feature),
        _ => return Err(Error::model("expected top or bottom cap")),
    };
    Ok((
        format!("{}.{}", face.feature, if top { "top" } else { "bottom" }),
        top,
    ))
}

fn xyz(v: &[Expr; 3], env: &Env) -> Result<[f64; 3]> {
    Ok([
        length(&v[0], env)?,
        length(&v[1], env)?,
        length(&v[2], env)?,
    ])
}
// An affine rectangular net defines the same planar patch under uniform
// interpolation and Bernstein evaluation. Check every sample before reducing.
fn grid_section(rows: &[Vec<[f64; 3]>], toward: Option<[f64; 3]>) -> Result<(Frame, Section)> {
    use springrep::math::Vec3;
    let point = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let array = |v: Vec3| [v.x, v.y, v.z];
    let n = rows.first().map_or(0, Vec::len);
    if rows.len() < 2 || n < 2 || rows.iter().any(|r| r.len() != n) {
        return Err(Error::model("invalid skin grid"));
    }
    let o = point(rows[0][0]);
    let u = point(rows[0][n - 1]) - o;
    let v = point(rows[rows.len() - 1][0]) - o;
    use springrep::tol::{ANGULAR, LINEAR};
    let x = point(unit(array(u))?);
    let along_v = point(unit(array(v))?);
    let cross = x.cross(along_v);
    if cross.norm() <= ANGULAR {
        return Err(Error::model("skin requires independent axes"));
    }
    let mut z = point(unit(array(cross))?);
    // A single increasing parameter sequence for each axis must explain
    // every point. Unequal spacing cannot hide a folded or warped cell.
    let stations = |samples: Vec<f64>| -> Result<Vec<f64>> {
        if samples.windows(2).any(|w| w[1] - w[0] <= LINEAR) {
            return Err(Error::model("skin grid stations must advance"));
        }
        Ok(samples)
    };
    let us = stations(rows[0].iter().map(|p| (point(*p) - o).dot(x)).collect())?;
    let vs = stations(
        rows.iter()
            .map(|row| (point(row[0]) - o).dot(along_v))
            .collect(),
    )?;
    for (row, t) in rows.iter().zip(vs) {
        for (p, s) in row.iter().zip(&us) {
            let expected = o + x * *s + along_v * t;
            if point(*p).dist(expected) > LINEAR {
                return Err(Error::model("skin requires a planar parallelogram grid"));
            }
        }
    }
    if let Some(dir) = toward {
        let dot = z.dot(point(dir));
        if dot.abs() <= ANGULAR {
            return Err(Error::model("surface cut direction lies in the plane"));
        }
        if dot < 0. {
            z = -z;
        }
    }
    let frame = Frame {
        origin: array(o + (u + v) * 0.5),
        x: array(x),
        z: array(z),
    };
    let width = u.norm();
    let rise = v.dot(z.cross(x));
    let depth = rise.abs();
    if depth <= LINEAR {
        return Err(Error::model("skin grid is too narrow"));
    }
    // Orient the section counterclockwise even when the cut normal flips.
    let shear = v.dot(x) * rise.signum();
    let section = if shear.abs() <= LINEAR && x.dot(along_v).abs() <= ANGULAR {
        Section::Rectangle {
            width,
            depth,
            bore: None,
        }
    } else {
        let a = [(-width - shear) / 2., -depth / 2.];
        let b = [(width - shear) / 2., -depth / 2.];
        let c = [-a[0], -a[1]];
        let d = [-b[0], -b[1]];
        Section::Contours(vec![vec![vec![
            Edge::Line(a, b),
            Edge::Line(b, c),
            Edge::Line(c, d),
            Edge::Line(d, a),
        ]]])
    };
    Ok((frame, section))
}

fn coil_motion(c: &Coil, env: &Env, wire: f64) -> Result<Motion> {
    let f = match &c.axis {
        Some(p) => explicit_frame(p, env)?,
        None => Frame {
            origin: [0.; 3],
            x: [1., 0., 0.],
            z: [0., 0., 1.],
        },
    };
    let radius = length(&c.diameter, env)? / 2.;
    let pitch = length(&c.pitch, env)?;
    let turns = scalar(&c.turns, env)?;
    if radius <= wire / 2. || pitch <= 0. || turns <= 0. || turns > 100. {
        return Err(Error::model("invalid coil dimensions"));
    }
    // The wire section is normal to the helix derivative at zero.
    let x = f.x;
    let z = f.z;
    let y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    let section = Frame {
        origin: std::array::from_fn(|i| f.origin[i] + radius * x[i]),
        x,
        z: unit(std::array::from_fn(|i| {
            radius * y[i] + pitch / std::f64::consts::TAU * z[i]
        }))?,
    };
    Ok(Motion::Helix {
        placement: Some(Box::new(section)),
        origin: f.origin,
        axis: z,
        left: false,
        pitch,
        turns,
    })
}
fn transverse(face: &FaceRef) -> bool {
    matches!(
        face.role.as_str(),
        "left" | "right" | "front" | "back" | "floor"
    )
}
fn finite_floor(ops: &[Operation], feature: &str) -> bool {
    ops.iter().any(|op| {
        matches!(op, Operation::Sweep(s) if s.feature == feature
            && s.op == Boolean::Cut && s.height > 0.
            && matches!(s.motion, Motion::Linear | Motion::Placed(_) | Motion::Draft { .. }))
    })
}
fn floor_key(
    face: &FaceRef,
    following: &[Operation],
    reversed: &BTreeSet<String>,
) -> Result<String> {
    if !following.iter().any(|op| {
        matches!(op,Operation::Sweep(s)
        if s.feature==face.feature && s.op==Boolean::Cut && s.motion==Motion::Linear)
    }) {
        return Err(Error::model("floor requires a blind cut"));
    }
    let role = if reversed.contains(&face.feature) {
        "bottom"
    } else {
        "top"
    };
    Ok(format!("{}.{role}", face.feature))
}

fn support_position(
    face: &FaceRef,
    first: Option<&SweepFeature>,
    following: &[Operation],
    reversed: &BTreeSet<String>,
    drills: Option<&[[f64; 2]]>,
    cache: &mut crate::step::SupportCache,
) -> Result<(String, Plane, f64, bool)> {
    let first = first.ok_or_else(|| Error::model("missing stock for support"))?;
    let key = if face.role == "floor" {
        floor_key(face, following, reversed)?
    } else {
        format!("{}.{}", face.feature, face.role)
    };
    let f = cache.plane(first, following, &key, drills)?;
    for plane in [Plane::Xy, Plane::Xz, Plane::Yz] {
        let [x, y, z] = plane.local(f.z);
        if x.hypot(y) < 1e-10 {
            return Ok((key, plane, plane.local(f.origin)[2], z > 0.));
        }
    }
    Err(Error::model("expected a principal support plane"))
}

fn slab_geometry(
    slab: &Slab,
    env: &Env,
    formulas: &Formulas,
) -> Result<(Section, f64, f64, Plane)> {
    let h = length(&slab.thickness, env)?;
    let r = length(&slab.radius, env)?;
    if h <= 0. || r < 0. {
        return Err(Error::model("invalid slab dimensions"));
    }
    if r > h / 2. {
        return Err(Error::model(format!(
            "slab round {r} mm exceeds half the {h} mm thickness (maximum {} mm)",
            h / 2.
        )));
    }
    let Support::Plane(plane) = slab.outline.support else {
        return Err(Error::model("invalid slab support"));
    };
    Ok((planar::section(&slab.outline, env, formulas)?, h, r, plane))
}
fn resolve_brush(
    item: &SculptItem,
    env: &Env,
    formulas: &Formulas,
    default: f64,
    depth: usize,
    budget: &mut usize,
) -> Result<crate::ir::Brush> {
    if depth > 24 || *budget == 0 {
        return Err(Error::model("sculpt expansion limit"));
    }
    *budget -= 1;
    let b = match item {
        SculptItem::Cut(..) => return Err(Error::model("cuts require the outer sculpt list")),
        SculptItem::Slab(slab) => {
            let (section, height, radius, plane) = slab_geometry(slab, env, formulas)?;
            return Ok(crate::ir::Brush {
                slab: Some(Box::new(BrushSlab {
                    section,
                    height,
                    radius,
                    plane,
                })),
                origin: [0.; 3],
                stations: vec![],
                children: vec![],
                turn: [0.; 3],
                by: None,
                pair: false,
                blend: default,
            });
        }
        SculptItem::Call(id, args) => {
            let Some((params, Profile::SculptGroup(group), captured)) = formulas.get(id) else {
                return Err(Error::model(format!("expected sculpt group formula {id}")));
            };
            if params.len() != args.len() {
                return Err(Error::model("invalid sculpt formula arity"));
            }
            let mut local = captured.clone();
            for (param, arg) in params.iter().zip(args) {
                local.insert(param.clone(), eval(arg, env)?);
            }
            return resolve_brush(group, &local, formulas, default, depth + 1, budget);
        }
        SculptItem::Group(items, pair, value, at) => {
            let blend = value
                .as_ref()
                .map(|e| length(e, env))
                .transpose()?
                .unwrap_or(default);
            if blend < 0. {
                return Err(Error::model("invalid group blend"));
            }
            let children = items
                .iter()
                .map(|child| resolve_brush(child, env, formulas, blend, depth + 1, budget))
                .collect::<Result<Vec<_>>>()?;
            if *pair && children.iter().any(has_pair) {
                return Err(Error::model("nested sculpt pairs unsupported"));
            }
            return Ok(crate::ir::Brush {
                origin: at
                    .as_ref()
                    .map(|p| xyz(p, env))
                    .transpose()?
                    .unwrap_or_default(),
                slab: None,
                children,
                pair: *pair,
                blend,
                by: None,
                turn: [0.; 3],
                stations: vec![],
            });
        }
        SculptItem::Shape(b) => b,
    };
    let blend = b
        .blend
        .as_ref()
        .map(|e| length(e, env))
        .transpose()?
        .unwrap_or(default);
    let by = b.by.as_ref().map(|e| length(e, env)).transpose()?;
    if b.centers.len() != b.sizes.len() || blend < 0. {
        return Err(Error::model("invalid limb dimensions"));
    }
    let mut turn = [0.; 3];
    if let Some(t) = &b.turn {
        for (a, e) in turn.iter_mut().zip(t.iter()) {
            *a = typed(e, env, ParameterType::Angle)?.to_radians();
        }
    }
    let mut stations = vec![];
    for (c, d) in b.centers.iter().zip(&b.sizes) {
        let mut radii = [0.; 3];
        for (k, r) in radii.iter_mut().enumerate() {
            let diameter = match d.as_slice() {
                [
                    Expr {
                        kind: ExprKind::Reference(id),
                        ..
                    },
                ] if b.centers.len() == 1 && !env.contains_key(id) => {
                    let key = format!("{id}.{}", ["x", "y", "z"][k]);
                    env.get(&key)
                        .ok_or_else(|| Error::model(format!("unknown brush diameter {id}")))?
                        .for_kind(ParameterType::Length)?
                }
                _ => length(&d[k % d.len()], env)?,
            };
            *r = diameter / 2.;
            if *r <= 0. {
                return Err(Error::model("invalid brush diameter"));
            }
        }
        stations.push((xyz(c, env)?, radii));
    }
    Ok(crate::ir::Brush {
        origin: [0.; 3],
        slab: None,
        stations,
        turn,
        by,
        blend,
        pair: b.pair,
        children: vec![],
    })
}
fn has_pair(b: &crate::ir::Brush) -> bool {
    b.pair || b.children.iter().any(has_pair)
}
struct HistoryResult {
    first: SweepFeature,
    first_span: Option<usize>,
    following: Vec<Operation>,
    op_spans: Vec<Option<usize>>,
    metadata: crate::ir::Metadata,
    reversed: BTreeSet<String>,
    cache: crate::step::SupportCache,
}
fn history<'a>(
    part: &'a Part,
    env: &mut Env,
    mut special: Special<'a>,
    overrides: &Overrides,
    parameters: &mut Vec<Parameter>,
    loader: Option<&mut imports::Loader<'_>>,
) -> Result<HistoryResult> {
    let mut reversed = BTreeSet::new();
    let mut cache = crate::step::SupportCache::default();
    let mut loader = loader;
    let root = loader.as_ref().map(|l| l.root);
    let defaults = BTreeMap::new();
    let mut tools = BTreeMap::new();
    for import in &part.imports {
        tools.insert(
            &import.alias,
            (
                &import.file,
                env.arguments
                    .get(&import.alias)
                    .cloned()
                    .unwrap_or_default(),
            ),
        );
    }
    let mut sketches = BTreeMap::new();
    let mut placed = BTreeMap::new();
    let mut features = BTreeMap::<String, (Plane, f64, f64)>::new();
    let mut names = std::collections::BTreeSet::new();
    let mut first = None;
    let mut first_span = None;
    let mut following = vec![];
    let mut op_spans = vec![];
    let len = |v: &Option<Expr>, env: &Env| {
        v.as_ref()
            .map(|e| length(e, env))
            .transpose()
            .map(|n| n.unwrap_or(0.))
    };
    for (stmt_idx, item) in part.history.iter().enumerate() {
        let span = part.history_spans.get(stmt_idx).copied();
        let had_first = first.is_some();
        (|| -> Result<()> {
            match item {
                Statement::Rib {
                    name,
                    ends,
                    plane,
                    offset,
                    thickness,
                } => {
                    let width = length(thickness, env)?;
                    if width <= 0. || !names.insert(name.clone()) {
                        return Err(Error::model(
                            "rib requires positive thickness and a unique name",
                        ));
                    }
                    let mid = len(offset, env)?;
                    let point = |a: &Coord| -> Result<[f64; 2]> {
                        Ok([length(&a[0], env)?, length(&a[1], env)?])
                    };
                    let section = cache.rib_section(
                        first
                            .as_ref()
                            .ok_or_else(|| Error::model("rib needs stock"))?,
                        &following,
                        *plane,
                        mid,
                        width,
                        [point(&ends[0])?, point(&ends[1])?],
                    )?;
                    following.push(Operation::Sweep(Box::new(SweepFeature {
                        feature: name.clone(),
                        sketch: name.clone(),
                        profile: name.clone(),
                        section,
                        plane: *plane,
                        base: mid - width / 2.,
                        height: width,
                        motion: Motion::Linear,
                        op: Boolean::Add,
                        support: None,
                    })));
                }
                Statement::DraftCaps(name, faces, args) => {
                    if first.is_none() || !names.insert(name.clone()) {
                        return Err(Error::model("draft requires stock and a unique name"));
                    }
                    let radians = typed(&args[0], env, ParameterType::Angle)?.to_radians();
                    if !(0.0 < radians && radians < std::f64::consts::FRAC_PI_2) {
                        return Err(Error::model(
                            "expected a positive draft angle below 90 degrees",
                        ));
                    }
                    let neutral_z = length(&args[1], env)?;
                    let caps = faces
                        .iter()
                        .map(|face| (face.feature.clone(), face.role.clone()))
                        .collect();
                    following.push(Operation::DraftCaps {
                        name: name.clone(),
                        caps,
                        radians,
                        neutral_z,
                    });
                }
                Statement::SurfaceCut(name, grid, toward) => {
                    if first.is_none() || !names.insert(name.clone()) {
                        return Err(Error::model("surface cut requires stock and a unique name"));
                    }
                    let points = special
                        .grids
                        .get(grid)
                        .ok_or_else(|| Error::model("unknown surface grid"))?;
                    let dir = unit([
                        scalar(&toward[0], env)?,
                        scalar(&toward[1], env)?,
                        scalar(&toward[2], env)?,
                    ])?;
                    let (frame, section) = grid_section(points, Some(dir))
                        .map_err(|e| Error::model(e.message().replace("skin", "surface cut")))?;
                    // A blind cutter with its floor at the datum extends from
                    // that plane past the entire stock along the chosen normal.
                    following.push(Operation::Sweep(Box::new(SweepFeature {
                        feature: name.clone(),
                        sketch: grid.clone(),
                        profile: grid.clone(),
                        section,
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        motion: Motion::PlacedBore(frame),
                        op: Boolean::Cut,
                        support: None,
                    })));
                }
                Statement::Skin(name, grid, thickness) => {
                    let points = special
                        .grids
                        .get(grid)
                        .ok_or_else(|| Error::model("unknown skin grid"))?;
                    let height = length(thickness, env)?;
                    if height <= 0. || !names.insert(name.clone()) {
                        return Err(Error::model("invalid skin feature or thickness"));
                    }
                    let (frame, section) = grid_section(points, None)?;
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: grid.clone(),
                        profile: grid.clone(),
                        section,
                        plane: Plane::Xy,
                        // grid_section points along inner × outer, the negative
                        // normal for the grid's outer-then-inner parameter order.
                        base: match part.version {
                            crate::LanguageVersion::V2 => -height / 2.,
                            crate::LanguageVersion::V3 => 0.,
                        },
                        height,
                        motion: Motion::Placed(frame),
                        op: Boolean::Add,
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f)
                    } else {
                        following.push(Operation::Sweep(Box::new(f)))
                    }
                }
                Statement::Sculpt(name, d) => {
                    let height = length(&d.thickness, env)?;
                    let radius = length(&d.radius, env)?;
                    let origin = xyz(&d.origin, env)?;
                    let center = xyz(&d.center, env)?;
                    let diameters = xyz(&d.diameters, env)?;
                    let default_blend = length(&d.default_blend, env)?;
                    let blend = if let Some(b) = &d.blend {
                        length(b, env)?
                    } else {
                        default_blend
                    };
                    let detail = length(&d.detail, env)?;
                    if first.is_some()
                        || !names.insert(name.clone())
                        || height <= 0.
                        || radius < 0.
                        || radius > height * 0.5
                        || diameters.iter().any(|n| *n <= 0.)
                        || detail <= 0.
                        || blend < 0.
                        || default_blend < 0.
                    {
                        return Err(Error::model("invalid sculpt dimensions or placement"));
                    }
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: d.outline.name.clone(),
                        profile: name.clone(),
                        section: planar::section(&d.outline, env, &special.formulas)?,
                        plane: Plane::Xy,
                        base: origin[2] - height * 0.5,
                        height,
                        motion: Motion::Sculpt {
                            origin,
                            radius,
                            center,
                            diameters,
                            blend,
                            detail,
                        },
                        op: Boolean::Add,
                        support: None,
                    });
                }
                Statement::Sew(name, strips) => {
                    if first.is_none()
                        || !names.insert(name.clone())
                        || !(3..=16).contains(&strips.len())
                    {
                        return Err(Error::model("expected closed ruled tool"));
                    }
                    let plot = |expr: &Expr| -> Result<Vec<[f64; 3]>> {
                        let ExprKind::Call(id, args) = &expr.kind else {
                            return Err(Error::model("expected plot call"));
                        };
                        let (params, Profile::Plot { var, range, point }, captured) = special
                            .formulas
                            .get(id)
                            .ok_or_else(|| Error::model("unknown plot"))?
                        else {
                            return Err(Error::model("expected plot formula"));
                        };
                        if params.len() != args.len() || params.contains(var) {
                            return Err(Error::model("invalid plot arguments"));
                        }
                        let mut local = captured.clone();
                        for (k, v) in params.iter().zip(args) {
                            local.insert(k.clone(), eval(v, env)?);
                        }
                        let a = scalar(&range[0], &local)?;
                        let b = scalar(&range[1], &local)?;
                        let n = typed(&range[2], &local, ParameterType::Count)? as usize;
                        if !(4..=512).contains(&n) || a >= b {
                            return Err(Error::model("invalid plot range"));
                        }
                        (0..n)
                            .map(|i| {
                                let t = a + (b - a) * i as f64 / (n - 1) as f64;
                                local.insert(var.clone(), parameter(t, ParameterType::Ratio)?);
                                xyz(point, &local)
                            })
                            .collect()
                    };
                    let mut rails = vec![];
                    for (i, [a, _]) in strips.iter().enumerate() {
                        let pts = plot(a)?;
                        if pts != plot(&strips[(i + strips.len() - 1) % strips.len()][1])?
                            || rails
                                .first()
                                .is_some_and(|v: &Vec<[f64; 3]>| v.len() != pts.len())
                        {
                            return Err(Error::model("disconnected plot strips"));
                        }

                        rails.push(pts);
                    }
                    following.push(Operation::SewCut {
                        name: name.clone(),
                        rails,
                    });
                }
                Statement::Limbs(name, brushes, settings, seed) => {
                    let default = length(&settings[0], env)?;
                    let detail = length(&settings[1], env)?;
                    if first.is_some()
                        || !names.insert(name.clone())
                        || default < 0.
                        || detail <= 0.
                        || brushes.is_empty()
                    {
                        return Err(Error::model("invalid sculpt"));
                    }
                    let mut budget = 4096;
                    let mut out = Vec::new();
                    for item in brushes {
                        let empty = seed.is_none() && out.is_empty();
                        let op = match item {
                            SculptItem::Slab(slab) => {
                                let (section, height, radius, plane) =
                                    slab_geometry(slab, env, &special.formulas)?;
                                SculptOp::Slab {
                                    section: Box::new(section),
                                    height,
                                    radius,
                                    plane,
                                    blend: default,
                                }
                            }
                            SculptItem::Cut(tools, blend) => {
                                let blend = length(blend, env)?;
                                if empty || blend < 0. {
                                    return Err(Error::model("invalid sculpt cut"));
                                }
                                let mut boxes = vec![];
                                for t in tools {
                                    let half = xyz(&t.size, env)?.map(|d| d / 2.);
                                    if half.iter().any(|&d| d <= 0.) {
                                        return Err(Error::model("invalid slab tool size"));
                                    }
                                    let mut turn = [0.; 3];
                                    for (angle, e) in turn.iter_mut().zip(t.turn.iter()) {
                                        *angle = typed(e, env, ParameterType::Angle)?.to_radians();
                                    }
                                    boxes.push(BoxTool {
                                        half,
                                        turn,
                                        at: xyz(&t.at, env)?,
                                        pair: t.pair,
                                    });
                                }
                                SculptOp::Cut(boxes, blend)
                            }
                            _ => {
                                let b = resolve_brush(
                                    item,
                                    env,
                                    &special.formulas,
                                    default,
                                    0,
                                    &mut budget,
                                )?;
                                if empty && b.by.is_some() {
                                    return Err(Error::model("invalid sculpt"));
                                }
                                SculptOp::Paint(b)
                            }
                        };
                        out.push(op);
                    }
                    let (section, height, round, plane) = if let Some(slab) = seed {
                        let (section, h, r, p) = slab_geometry(slab, env, &special.formulas)?;
                        (section, h, Some(r), p)
                    } else {
                        (Section::Contours(vec![]), 0., None, Plane::Xy)
                    };
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section,
                        plane,
                        base: -height / 2.,
                        height,
                        motion: Motion::Limbs(out, detail, round),
                        op: Boolean::Add,
                        support: None,
                    });
                }
                #[cfg(feature = "experimental")]
                Statement::StepFile(name, path, sew) => {
                    if first.is_some() || !names.insert(name.clone()) {
                        return Err(Error::model("STEP import requires empty stock"));
                    }
                    if sew.is_some_and(|d| d <= 0.) {
                        return Err(Error::model("expected positive sewing tolerance"));
                    }
                    let data = imports::step_file(
                        root.ok_or_else(|| Error::model("STEP requires path"))?,
                        path,
                    )?;
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        motion: Motion::StepFile(data, *sew),
                        op: Boolean::Add,
                        support: None,
                    });
                }
                Statement::StepStock(name, path, origin) => {
                    if first.is_some() || !names.insert(name.clone()) {
                        return Err(Error::model("STEP import requires empty stock"));
                    }
                    let pose = match origin {
                        None => None,
                        Some(StepOrigin::Point(p)) => Some(Frame {
                            origin: xyz(p, env)?,
                            x: [1., 0., 0.],
                            z: [0., 0., 1.],
                        }),
                        Some(StepOrigin::Frame(p)) => Some(explicit_frame(p, env)?),
                    };
                    let data = imports::step_file(
                        root.ok_or_else(|| Error::model("STEP requires path"))?,
                        path,
                    )?;
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        motion: Motion::StepStock(data, pose.map(Box::new)),
                        op: Boolean::Add,
                        support: None,
                    });
                }
                Statement::Mesh(name, path) => {
                    if first.is_some() || !names.insert(name.clone()) {
                        return Err(Error::model("mesh import requires empty stock"));
                    }
                    let facets = imports::stl(
                        root.ok_or_else(|| Error::model("mesh requires path"))?,
                        path,
                    )?;
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        motion: Motion::Mesh(facets),
                        op: Boolean::Add,
                        support: None,
                    });
                }
                Statement::Import(name, id) => {
                    if first.is_some() || !names.insert(name.clone()) {
                        return Err(Error::model("import requires empty stock"));
                    }
                    let (file, args) = match id {
                        PartRef::File(file) => (file, &defaults),
                        PartRef::Alias(alias) => {
                            let import = part
                                .imports
                                .iter()
                                .find(|i| &i.alias == alias)
                                .ok_or_else(|| Error::model("unknown part"))?;
                            (
                                &import.file,
                                &tools
                                    .get(alias)
                                    .ok_or_else(|| Error::model("unknown part"))?
                                    .1,
                            )
                        }
                    };
                    let model = loader
                        .as_deref_mut()
                        .ok_or_else(|| Error::model("import requires a path"))?
                        .geometry(file, args)?;
                    if !model.pmi.is_empty() {
                        return Err(Error::model("cannot flatten imported PMI"));
                    }
                    let mut f = model.first.clone();
                    f.feature = name.clone();
                    f.motion = Motion::Imported(Box::new(model));
                    first = Some(f);
                }
                Statement::WallFinish(name, base, cut, radius, fillet) => {
                    let radius = length(radius, env)?;
                    if !names.contains(base)
                        || !names.contains(cut)
                        || !names.insert(name.clone())
                        || radius <= 0.
                    {
                        return Err(Error::model("invalid wall finish"));
                    }
                    following.push(Operation::WallFinish {
                        name: name.clone(),
                        base: base.clone(),
                        cut: cut.clone(),
                        radius,
                        fillet: *fillet,
                    });
                }
                Statement::Split(name, plane, offset, half) => {
                    let side = scalar(half, env)?;
                    if first.is_none() || !names.insert(name.clone()) || !(side == 0. || side == 1.)
                    {
                        return Err(Error::model("expected split half 0 or 1 and solid stock"));
                    }
                    following.push(Operation::Split {
                        name: name.clone(),
                        plane: *plane,
                        at: len(offset, env)?,
                        positive: side == 1.,
                    });
                }
                Statement::Tool(id, file, params) => {
                    let mut overrides = BTreeMap::new();
                    for (k, e) in params {
                        if overrides.insert(k.clone(), eval(e, env)?).is_some() {
                            return Err(Error::model("duplicate tool override"));
                        }
                    }
                    if tools.insert(id, (file, overrides)).is_some() {
                        return Err(Error::model("duplicate tool"));
                    }
                }
                Statement::CutTool(name, id, pose) => {
                    if first.is_none() || !names.insert(name.clone()) {
                        return Err(Error::model("invalid imported cut"));
                    }
                    let (file, overrides) = match id {
                        PartRef::File(file) => (file, &defaults),
                        PartRef::Alias(alias) => {
                            let (file, args) = tools
                                .get(alias)
                                .ok_or_else(|| Error::model("unknown tool"))?;
                            (*file, args)
                        }
                    };
                    let tool = loader
                        .as_deref_mut()
                        .ok_or_else(|| Error::model("tool requires source path"))?
                        .geometry(file, overrides)?;
                    following.push(Operation::CutTool {
                        name: name.clone(),
                        tool: Box::new(tool),
                        pose: pose.as_ref().map(|p| explicit_frame(p, env)).transpose()?,
                    });
                }
                Statement::Parameter(b) => {
                    if parameters.iter().any(|p| p.name == b.name) {
                        return Err(Error::model(format!("duplicate parameter {}", b.name)));
                    }
                    parameters.push(
                        assembly_binding(env, b, overrides)?
                            .ok_or_else(|| Error::model("expected parameter"))?,
                    );
                }
                Statement::Let(id, expr) => {
                    if !bind_special(id, expr, env, &mut special)? {
                        env.insert(id.clone(), eval(expr, env)?);
                    }
                }
                Statement::Drill {
                    witness,
                    station,
                    name,
                    support,
                    at,
                    diameter,
                    depth,
                    sink,
                    bore,
                } => {
                    if support.role.starts_with("side.edge.") {
                        return Err(Error::model(
                            "indexed side hole needs a verified drilling frame",
                        ));
                    }
                    let diameter = length(diameter, env)?;
                    let depth = depth.as_ref().map(|e| length(e, env)).transpose()?;
                    let counterbore = if let Some(pair) = bore {
                        let d = length(&pair[0], env)?;
                        let h = length(&pair[1], env)?;
                        if d <= diameter || h <= 0. || depth.is_some_and(|v| h >= v) {
                            return Err(Error::model("invalid counterbore"));
                        }
                        Some([d, h])
                    } else {
                        None
                    };
                    let countersink = sink.as_ref().map(|e| length(e, env)).transpose()?;
                    if !names.insert(name.clone())
                        || diameter <= 0.
                        || depth.is_some_and(|d| d <= 0.)
                        || countersink.is_some_and(|d| {
                            d <= diameter || depth.is_some_and(|h| h < (d - diameter) / 2.)
                        })
                    {
                        return Err(Error::model(format!("invalid hole pattern {name}")));
                    }
                    let world = if let Transform::Named(id) = at.as_ref() {
                        special.world.get(id)
                    } else {
                        None
                    };
                    let floor_points = if support.role == "floor"
                        && world.is_none()
                        && !matches!(at.as_ref(), Transform::World(_))
                    {
                        Some(planar::centers(at, env)?)
                    } else {
                        None
                    };
                    let (key, plane, start, top, placement) = if support.role.is_empty() {
                        let frame = if let Some(w) = station {
                            let plane = match support.feature.as_str() {
                                "xy" => Plane::Xy,
                                "xz" => Plane::Xz,
                                _ => Plane::Yz,
                            };
                            Frame {
                                origin: plane.world([0., 0.], length(w, env)?),
                                z: plane.world([0., 0.], 1.),
                                x: plane.world([1., 0.], 0.),
                            }
                        } else {
                            let def = part
                                .frames
                                .iter()
                                .find(|f| f.name == support.feature)
                                .ok_or_else(|| Error::model("unknown drill frame"))?;
                            explicit_frame(&def.definition, env)?
                        };
                        if first.is_none()
                            || world.is_some()
                            || matches!(at.as_ref(), Transform::World(_))
                        {
                            return Err(Error::model("unsupported frame drill"));
                        }
                        // Keep the simple blind sweep available to sampled stocks.
                        if let Some(h) = depth
                            && countersink.is_none()
                            && counterbore.is_none()
                        {
                            let [a, b, c] = frame.x;
                            let [u, v, w] = frame.z;
                            let y = [v * c - w * b, w * a - u * c, u * b - v * a];
                            for [dx, dy] in planar::centers(at, env)? {
                                let mut f = frame.clone();
                                for (i, o) in f.origin.iter_mut().enumerate() {
                                    *o += dx * frame.x[i] + dy * y[i]
                                }
                                following.push(Operation::Sweep(Box::new(SweepFeature {
                                    feature: name.clone(),
                                    sketch: support.feature.clone(),
                                    profile: name.clone(),
                                    section: Section::Circle { diameter },
                                    plane: Plane::Xy,
                                    base: -h,
                                    height: h,
                                    motion: Motion::PlacedBore(f),
                                    op: Boolean::Cut,
                                    support: None,
                                })));
                            }
                            return Ok(());
                        }
                        (support.feature.clone(), Plane::Xy, 0., true, Some(frame))
                    } else if transverse(support) {
                        let (key, plane, w, top) = support_position(
                            support,
                            first.as_ref(),
                            &following,
                            &reversed,
                            floor_points.as_deref(),
                            &mut cache,
                        )?;
                        (key, plane, w, top, None)
                    } else {
                        let (key, top) = cap_key(support, &reversed)?;
                        let &(plane, base, height) = features
                            .get(&support.feature)
                            .ok_or_else(|| Error::model("unknown hole support"))?;
                        if height <= 0. {
                            return Err(Error::model("drilling requires an ascending support"));
                        }
                        (key, plane, base + if top { height } else { 0. }, top, None)
                    };
                    let mut centers = if let Some(points) = floor_points {
                        points
                    } else if let Some(points) = world {
                        points
                            .iter()
                            .map(|&p| {
                                let [x, y, _] = plane.local(p);
                                [x, y]
                            })
                            .collect()
                    } else if let Transform::World(points) = at.as_ref() {
                        if points.len() > 1024 {
                            return Err(Error::model("too many hole locations"));
                        }
                        points
                            .iter()
                            .map(|v| {
                                let [u, v, _] = plane.local(xyz(v, env)?);
                                Ok([u, v])
                            })
                            .collect::<Result<Vec<_>>>()?
                    } else {
                        planar::centers(at, env)?
                    };
                    if !top && world.is_none() && !matches!(at.as_ref(), Transform::World(_)) {
                        for pt in &mut centers {
                            let axis = usize::from(!transverse(support));
                            pt[axis] = -pt[axis];
                        }
                    }
                    for (i, p) in centers.iter().enumerate() {
                        if centers[..i].iter().any(|q| {
                            (q[0] - p[0]).hypot(q[1] - p[1])
                                < counterbore
                                    .map(|p| p[0])
                                    .or(countersink)
                                    .unwrap_or(diameter)
                        }) {
                            return Err(Error::model("overlapping holes"));
                        }
                    }
                    following.push(Operation::Drill(DrillPattern {
                        witness: witness.as_ref().map(|p| xyz(p, env)).transpose()?,
                        name: name.clone(),
                        support: key,
                        plane,
                        placement,
                        start,
                        top,
                        centers,
                        diameter,
                        depth,
                        countersink,
                        counterbore,
                    }));
                }
                Statement::Sketch(s) => {
                    let (plane, offset, sign, support) = match &s.support {
                        Support::Frame(id) => {
                            let def = part
                                .frames
                                .iter()
                                .find(|f| &f.name == id)
                                .ok_or_else(|| Error::model("unknown sketch frame"))?;
                            placed.insert(s.name.clone(), explicit_frame(&def.definition, env)?);
                            (Plane::Xy, len(&s.offset, env)?, 1., None)
                        }
                        Support::Placed(def) => {
                            placed.insert(s.name.clone(), explicit_frame(def, env)?);
                            (Plane::Xy, len(&s.offset, env)?, 1., None)
                        }
                        Support::Plane(p) => (*p, len(&s.offset, env)?, 1., None),
                        Support::Face(face) if transverse(face) => {
                            let (key, plane, w, top) = support_position(
                                face,
                                first.as_ref(),
                                &following,
                                &reversed,
                                None,
                                &mut cache,
                            )?;
                            let sign = if top { 1. } else { -1. };
                            (plane, w + sign * len(&s.offset, env)?, sign, Some(key))
                        }
                        Support::Face(face) => {
                            let (key, top) = cap_key(face, &reversed)?;
                            let &(plane, base, h) =
                                features.get(&face.feature).ok_or_else(|| {
                                    Error::model(format!("unknown linear support {key}"))
                                })?;
                            let sign = if top { h.signum() } else { -h.signum() };
                            (
                                plane,
                                base + if top { h } else { 0. } + sign * len(&s.offset, env)?,
                                sign,
                                Some(key),
                            )
                        }
                    };
                    // Only an untouched linear cap has exactly the original section
                    // in these sketch coordinates. A side face needs another projection.
                    let boundary = match (&s.support, &first) {
                        (Support::Face(face), Some(stock))
                            if following.is_empty()
                                && face.feature == stock.feature
                                && stock.motion == Motion::Linear
                                && stock.plane == plane =>
                        {
                            Some(&stock.section)
                        }
                        _ => None,
                    };
                    if sketches
                        .insert(
                            s.name.clone(),
                            (
                                s,
                                plane,
                                offset,
                                sign,
                                support,
                                planar::supported_section(s, env, &special.formulas, boundary)?,
                            ),
                        )
                        .is_some()
                    {
                        return Err(Error::model(format!("duplicate sketch {}", s.name)));
                    }
                }
                Statement::PathSweep {
                    name,
                    sketch,
                    points,
                    bend,
                } => {
                    let (s, plane, base, _, support, section) = sketches
                        .get(sketch)
                        .ok_or_else(|| Error::model("missing sweep section"))?;
                    let points = points
                        .iter()
                        .map(|v| xyz(v, env))
                        .collect::<Result<Vec<_>>>()?;
                    let bend = bend
                        .as_ref()
                        .map(|e| length(e, env))
                        .transpose()?
                        .unwrap_or(0.);
                    if points.len() < 2
                        || bend < 0.
                        || !names.insert(name.clone())
                        || support.is_some()
                    {
                        return Err(Error::model("invalid sweep or support"));
                    }
                    let mut frame = placed.get(sketch).cloned().unwrap_or_else(|| Frame {
                        origin: [0.; 3],
                        x: plane.world([1., 0.], 0.),
                        z: plane.world([0., 0.], 1.),
                    });
                    for i in 0..3 {
                        frame.origin[i] += frame.z[i] * base;
                    }
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: sketch.clone(),
                        profile: s.profile_name.clone(),
                        section: section.clone(),
                        plane: *plane,
                        base: *base,
                        height: 0.,
                        motion: Motion::Path {
                            frame,
                            points,
                            bend: (bend > 0.).then_some(bend),
                        },
                        op: Boolean::Add,
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)));
                    }
                }
                Statement::Loft {
                    name,
                    sections,
                    cut,
                } => {
                    if *cut && first.is_none() {
                        return Err(Error::model("loft cut requires stock"));
                    }
                    if !(2..=128).contains(&sections.len()) || !names.insert(name.clone()) {
                        return Err(Error::model("invalid loft"));
                    }
                    let (s, plane, base, _, _, section) = sketches
                        .get(&sections[0])
                        .ok_or_else(|| Error::model("missing loft sketch"))?;
                    let explicit = sections.iter().any(|id| placed.contains_key(id));
                    let mut frames = Vec::new();
                    let mut levels = Vec::new();
                    let mut heights = Vec::new();
                    let mut normal = None;
                    for id in sections {
                        let (_, p, w, _, support, shape) = sketches
                            .get(id)
                            .ok_or_else(|| Error::model("missing loft section"))?;
                        if support.is_some() || (!explicit && p != plane) {
                            return Err(Error::model("expected parallel independent loft planes"));
                        }
                        if explicit {
                            let mut frame = placed.get(id).cloned().unwrap_or_else(|| Frame {
                                origin: [0.; 3],
                                x: p.world([1., 0.], 0.),
                                z: p.world([0., 0.], 1.),
                            });
                            let axis = *normal.get_or_insert(frame.z);
                            if frame.z.iter().zip(axis).any(|(a, b)| (a - b).abs() > 1e-12) {
                                return Err(Error::model(
                                    "expected parallel independent loft planes",
                                ));
                            }
                            frame.origin =
                                std::array::from_fn(|i| frame.origin[i] + w * frame.z[i]);
                            heights.push(
                                frame
                                    .origin
                                    .iter()
                                    .zip(axis)
                                    .map(|(a, b)| a * b)
                                    .sum::<f64>(),
                            );
                            frames.push((frame, shape.clone()));
                        } else {
                            heights.push(*w);
                            levels.push((*w, shape.clone()));
                        }
                    }
                    let end = *heights.last().unwrap();
                    if heights
                        .windows(2)
                        .any(|v| (v[1] - v[0]) * (end - heights[0]) <= 0.)
                    {
                        return Err(Error::model("loft sections must advance monotonically"));
                    }
                    let motion = if explicit {
                        // Off-axis caps cannot be described by an offset in the first sketch plane.
                        Motion::PlacedLoft { sections: frames }
                    } else {
                        features.insert(name.clone(), (*plane, *base, end - base));
                        Motion::Loft { sections: levels }
                    };
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: s.name.clone(),
                        profile: s.profile_name.clone(),
                        section: section.clone(),
                        plane: *plane,
                        base: *base,
                        height: 0.,
                        motion,
                        op: if *cut { Boolean::Cut } else { Boolean::Add },
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)));
                    }
                }
                Statement::FaceOffset {
                    name,
                    feature,
                    profile,
                    polygon,
                    index,
                    near,
                    by,
                    within,
                    down,
                } => {
                    let target = first
                        .iter()
                        .chain(following.iter().filter_map(|op| {
                            if let Operation::Sweep(f) = op {
                                Some(f.as_ref())
                            } else {
                                None
                            }
                        }))
                        .find(|f| f.feature == *feature && f.profile == *profile)
                        .ok_or_else(|| Error::model("unknown offset feature or profile"))?;
                    if !matches!(&target.section,Section::Contours(items) if items.len()==1)
                        || !names.insert(name.clone())
                    {
                        return Err(Error::model(
                            "expected a single offset profile and unique feature name",
                        ));
                    }
                    let source = sketches
                        .get(&target.sketch)
                        .ok_or_else(|| Error::model("unknown offset sketch"))?
                        .0;
                    let side = planar::side_index(
                        source,
                        env,
                        &special.formulas,
                        &target.section,
                        *polygon,
                        *index,
                    )?;
                    let (s, plane, base, sign, support, section) = sketches
                        .get(within)
                        .ok_or_else(|| Error::model("unknown offset mask"))?;
                    if support.is_some() || placed.contains_key(within) {
                        return Err(Error::model("offset needs an independent coordinate plane"));
                    }
                    let mask = SweepFeature {
                        feature: name.clone(),
                        sketch: within.clone(),
                        profile: s.profile_name.clone(),
                        section: section.clone(),
                        plane: *plane,
                        base: *base,
                        height: 1.,
                        motion: Motion::Linear,
                        op: Boolean::Intersect,
                        support: None,
                    };
                    following.push(Operation::FaceOffset {
                        name: name.clone(),
                        feature: feature.clone(),
                        index: side,
                        near: near.as_ref().map(|p| xyz(p, env)).transpose()?,
                        by: length(by, env)?,
                        mask: Box::new(mask),
                        down: *down != (*sign < 0.),
                    });
                }
                Statement::Shell {
                    name,
                    open,
                    wall,
                    except,
                } => {
                    // A closed shell acts on the current solid. No face lookup is
                    // needed, so the initial stock supplies the history owner.
                    let feature = if let Some((face, _)) = open.first() {
                        face.feature.clone()
                    } else {
                        first
                            .as_ref()
                            .ok_or_else(|| Error::model("closed shell requires stock"))?
                            .feature
                            .clone()
                    };
                    let mut caps = vec![];
                    let mut witnesses = vec![];
                    let role = |open: &FaceRef| -> Result<String> {
                        let cap = if transverse(open) && open.role != "floor" {
                            open.role.clone()
                        } else if cap_key(open, &reversed)?.1 {
                            "end".into()
                        } else {
                            "start".into()
                        };
                        Ok(cap)
                    };
                    for (open, point) in open {
                        if open.feature != feature {
                            return Err(Error::model("shell openings must share a feature"));
                        }
                        if let Some(p) = point {
                            witnesses.push(xyz(p, env)?);
                            continue;
                        }
                        caps.push(role(open)?);
                    }
                    let mut overrides = vec![];
                    for (face, value) in except {
                        let value = length(value, env)?;
                        if face.feature != feature || value <= 0. {
                            return Err(Error::model("invalid shell exception"));
                        }
                        overrides.push((role(face)?, value));
                    }
                    let wall = length(wall, env)?;
                    if wall <= 0. || !names.contains(&feature) || !names.insert(name.clone()) {
                        return Err(Error::model("invalid shell"));
                    }
                    following.push(Operation::Shell {
                        except: overrides,
                        name: name.clone(),
                        feature,
                        caps,
                        witnesses,
                        wall,
                    });
                }
                Statement::Copies {
                    name,
                    inputs,
                    offsets,
                } => {
                    if inputs.is_empty()
                        || inputs.iter().any(|id| !names.contains(id))
                        || !names.insert(name.clone())
                    {
                        return Err(Error::model("invalid solid pattern"));
                    }
                    // The source is already present in the operation history.
                    // Permit one explicit identity without duplicating the seed.
                    let mut copies = Vec::new();
                    for offset in offsets {
                        let p = xyz(offset, env)?;
                        if copies.contains(&p) {
                            return Err(Error::model("duplicate solid offset"));
                        }
                        copies.push(p);
                    }
                    copies.retain(|p| *p != [0.; 3]);
                    if copies.is_empty() || copies.len() >= 256 {
                        return Err(Error::model("invalid solid pattern size"));
                    }
                    following.push(Operation::Pattern {
                        name: name.clone(),
                        inputs: inputs.clone(),
                        count: copies.len() + 1,
                        increment: PatternStep::Offsets(copies),
                    });
                }
                Statement::Spin {
                    name,
                    inputs,
                    count,
                    ..
                }
                | Statement::Repeat {
                    name,
                    inputs,
                    count,
                    ..
                } => {
                    let count = typed(count, env, ParameterType::Count)?;
                    if !(2. ..=256.).contains(&count)
                        || inputs.is_empty()
                        || inputs.iter().any(|s| !names.contains(s))
                        || !names.insert(name.clone())
                    {
                        return Err(Error::model("invalid solid pattern"));
                    }
                    following.push(Operation::Pattern {
                        name: name.clone(),
                        inputs: inputs.clone(),
                        count: count as usize,
                        increment: match item {
                            Statement::Spin { axis, step, .. } if *axis < 3 => PatternStep::Rotate(
                                *axis,
                                step.as_ref()
                                    .map(|e| typed(e, env, ParameterType::Angle))
                                    .transpose()?
                                    .unwrap_or(360. / count)
                                    .to_radians(),
                            ),
                            Statement::Repeat { by, .. } => PatternStep::Translate(xyz(by, env)?),
                            _ => return Err(Error::model("invalid pattern axis")),
                        },
                    });
                }
                Statement::Mirror {
                    name,
                    inputs,
                    plane,
                } => {
                    if inputs.iter().any(|s| !names.contains(s)) || !names.insert(name.clone()) {
                        return Err(Error::model("invalid mirror"));
                    }
                    following.push(Operation::Mirror {
                        name: name.clone(),
                        inputs: inputs.clone(),
                        plane: *plane,
                    });
                }
                Statement::Tube {
                    coil,
                    spline,
                    wall,
                    name,
                    points,
                    diameter,
                    bend,
                    cut,
                } => {
                    let points = points
                        .iter()
                        .map(|v| xyz(v, env))
                        .collect::<Result<Vec<_>>>()?;
                    let diameter = length(diameter, env)?;
                    let bend = bend.as_ref().map(|e| length(e, env)).transpose()?;
                    let bore = wall
                        .as_ref()
                        .map(|w| length(w, env).map(|w| diameter - 2. * w))
                        .transpose()?;
                    if bore.is_some_and(|d| d <= 0. || d >= diameter) {
                        return Err(Error::model("invalid tube wall"));
                    }
                    if (points.len() < 2 && coil.is_none())
                        || (*spline && bend.is_some())
                        || diameter <= 0.
                        || bend.is_some_and(|b| b <= diameter / 2.)
                        || !names.insert(name.clone())
                        || (*cut && first.is_none())
                    {
                        return Err(Error::model(format!("invalid tube {name}")));
                    }
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: name.clone(),
                        section: Section::Circle { diameter },
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        motion: if let Some(c) = coil {
                            if bend.is_some() || bore.is_some() {
                                return Err(Error::model("unsupported coil option"));
                            }
                            coil_motion(c, env, diameter)?
                        } else {
                            Motion::Tube {
                                points,
                                bend,
                                bore,
                                spline: *spline,
                            }
                        },
                        op: if *cut { Boolean::Cut } else { Boolean::Add },
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)));
                    }
                }
                #[cfg(feature = "experimental")]
                Statement::Precision(name, data) => {
                    if !names.insert(name.clone()) {
                        return Err(Error::model(format!("duplicate sweep {name}")));
                    }
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: name.clone(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        motion: Motion::Precision(data.clone()),
                        op: Boolean::Add,
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f)
                    } else {
                        following.push(Operation::Sweep(Box::new(f)))
                    }
                }
                #[cfg(feature = "experimental")]
                Statement::DirectEdit {
                    name,
                    action,
                    points,
                    values,
                } => {
                    if first.is_none() || !names.insert(name.clone()) {
                        return Err(Error::model(format!("invalid direct edit {name}")));
                    }
                    following.push(Operation::DirectEdit {
                        name: name.clone(),
                        action: action.clone(),
                        points: points.iter().map(|v| xyz(v, env)).collect::<Result<_>>()?,
                        values: values
                            .iter()
                            .map(|v| scalar(v, env))
                            .collect::<Result<_>>()?,
                    });
                }
                #[cfg(feature = "experimental")]
                Statement::PointFinish {
                    name,
                    points,
                    radius,
                    fillet,
                } => {
                    let radius = length(radius, env)?;
                    if first.is_none()
                        || points.is_empty()
                        || radius <= 0.
                        || !names.insert(name.clone())
                    {
                        return Err(Error::model(format!("invalid point edge finish {name}")));
                    }
                    following.push(Operation::PointFinish {
                        name: name.clone(),
                        points: points.iter().map(|v| xyz(v, env)).collect::<Result<_>>()?,
                        radius,
                        fillet: *fillet,
                    });
                }
                Statement::EdgeFinish {
                    along,
                    stop_at_ends,
                    name,
                    edges,
                    radius,
                    fillet,
                } => {
                    let radius = length(radius, env)?;
                    let mut selected = Vec::new();
                    let resolve = |g: &FaceGroup| -> Result<FaceGroup> {
                        let mut out = g.clone();
                        for (id, role) in &mut out.0 {
                            if !names.contains(id) {
                                return Err(Error::model(format!("unknown feature {id}")));
                            }
                            if let Some(query) = role.strip_prefix("side.") {
                                let (profile, member) = query
                                    .split_once('.')
                                    .ok_or_else(|| Error::model("missing profile member"))?;
                                let f = first
                                    .iter()
                                    .chain(following.iter().filter_map(|op| {
                                        if let Operation::Sweep(f) = op {
                                            Some(f.as_ref())
                                        } else {
                                            None
                                        }
                                    }))
                                    .find(|s| s.feature == *id)
                                    .ok_or_else(|| Error::model("expected extrusion"))?;
                                if f.profile != profile
                                    || !matches!(f.motion, Motion::Linear | Motion::Placed(_))
                                {
                                    return Err(Error::model("expected original extruded profile"));
                                }
                                let (sketch, ..) = sketches
                                    .get(&f.sketch)
                                    .ok_or_else(|| Error::model("missing sketch"))?;
                                let key = planar::named_side(
                                    sketch,
                                    env,
                                    &special.formulas,
                                    &f.section,
                                    member,
                                )?;
                                *role = format!("label.{key}");
                                continue;
                            }
                            if role == "floor" {
                                if !finite_floor(&following, id) {
                                    return Err(Error::model(format!(
                                        "{id}.floor requires a finite cut"
                                    )));
                                }
                                *role = "end".into();
                            }
                            match role.as_str() {
                                "top" => *role = "end".into(),
                                "bottom" => *role = "start".into(),
                                "start" if reversed.contains(id) => *role = "end".into(),
                                "end" if reversed.contains(id) => *role = "start".into(),
                                _ => {}
                            }
                        }
                        Ok(out)
                    };
                    for set in edges {
                        selected.push(match set {
                            EdgeSet::Circular(g) => EdgeSet::Circular(resolve(g)?),
                            EdgeSet::Faces {
                                first,
                                second,
                                convex,
                            } => EdgeSet::Faces {
                                first: resolve(first)?,
                                second: resolve(second)?,
                                convex: *convex,
                            },
                            EdgeSet::Near(p) if first.is_some() => EdgeSet::Near(xyz(p, env)?),
                            EdgeSet::Vertical(id) if names.contains(id) => {
                                EdgeSet::Vertical(id.clone())
                            }
                            EdgeSet::All(id) if names.contains(id) => EdgeSet::All(id.clone()),
                            EdgeSet::Shared {
                                first,
                                second,
                                lateral,
                                convex,
                            } if first != second
                                && names.contains(first)
                                && names.contains(second) =>
                            {
                                EdgeSet::Shared {
                                    first: first.clone(),
                                    second: second.clone(),
                                    lateral: *lateral,
                                    convex: *convex,
                                }
                            }
                            _ => {
                                return Err(Error::model(format!(
                                    "invalid edge selection for {name}"
                                )));
                            }
                        });
                    }
                    let along = if let Some(pair) = along {
                        let other = length(&pair.0, env)?;
                        let faces = resolve(&pair.1)?;
                        let [(owner, role)] = faces.0.as_slice() else {
                            return Err(Error::model("along requires one face"));
                        };
                        if other <= 0. || !matches!(role.as_str(), "start" | "end") {
                            return Err(Error::model(
                                "expected positive setback and a cap for along",
                            ));
                        }
                        Some((other, owner.clone(), role.clone()))
                    } else {
                        None
                    };
                    if radius <= 0. || !names.insert(name.clone()) {
                        return Err(Error::model(format!("invalid edge finish {name}")));
                    }
                    following.push(Operation::EdgeFinish {
                        along,
                        stop_at_ends: *stop_at_ends,
                        name: name.clone(),
                        edges: selected,
                        radius,
                        fillet: *fillet,
                    });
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
                        return Err(Error::model(format!(
                            "invalid edge finish {name} on {feature}"
                        )));
                    }
                    if caps == &["floor"] && !finite_floor(&following, feature) {
                        return Err(Error::model("floor requires a finite cut"));
                    }
                    following.push(Operation::Finish {
                        name: name.clone(),
                        feature: feature.clone(),
                        caps: caps
                            .iter()
                            .map(|c| {
                                let c = if c == "floor" { "end" } else { c.as_str() };
                                if reversed.contains(feature) {
                                    if c == "start" {
                                        "end".into()
                                    } else {
                                        "start".into()
                                    }
                                } else {
                                    c.to_owned()
                                }
                            })
                            .collect(),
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
                        return Err(Error::model(
                            "boolean operands must be earlier named solids",
                        ));
                    }
                    if !names.insert(name.clone()) {
                        return Err(Error::model(format!("duplicate feature {name}")));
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
                        return Err(Error::model(format!("duplicate feature {}", decl.name)));
                    }
                    let (s, plane, offset, sign, support, section) = sketches
                        .get(&decl.sketch)
                        .ok_or_else(|| Error::model(format!("unknown sketch {}", decl.sketch)))?;
                    let placement = placed.get(&decl.sketch);
                    if placement.is_some()
                        && decl.op != Boolean::Cut
                        && decl.height.is_none()
                        && decl.axis.is_none()
                        && decl.helix.is_none()
                    {
                        return Err(Error::model(
                            "placed sketches require finite linear motion, revolution or helix",
                        ));
                    }
                    let (base, height, motion) = if let Some(key) = &decl.wrap {
                        let h = len(&decl.height, env)?;
                        if first.is_none()
                            || h <= 0.
                            || !names.contains(key)
                            || placement.is_some()
                            || support.is_some()
                            || !matches!(decl.sweep, Sweep::Up)
                            || decl.from.is_some()
                        {
                            return Err(Error::model("invalid wrap support or height"));
                        }
                        (*offset, h, Motion::Wrap(key.clone()))
                    } else if let Some((pitch, turns, about, left)) = &decl.helix {
                        let (origin, axis) = match part
                            .frames
                            .iter()
                            .find(|f| f.name == *about)
                            .map(|f| &f.definition)
                        {
                            Some(Placement::Explicit { origin, z, .. }) => (
                                xyz(origin, env)?,
                                unit([
                                    scalar(&z[0], env)?,
                                    scalar(&z[1], env)?,
                                    scalar(&z[2], env)?,
                                ])?,
                            ),
                            None => (
                                [0.; 3],
                                match about.as_str() {
                                    "x" => [1., 0., 0.],
                                    "y" => [0., 1., 0.],
                                    "z" => [0., 0., 1.],
                                    _ => return Err(Error::model("unknown helix axis")),
                                },
                            ),
                            _ => return Err(Error::model("helix requires an explicit axis frame")),
                        };
                        let pitch = length(pitch, env)?;
                        let turns = scalar(turns, env)?;
                        if pitch <= 0. {
                            return Err(Error::model("helix pitch must be positive"));
                        }
                        if !turns.is_finite() || turns <= 0. {
                            return Err(Error::model(format!(
                                "helix turn count {turns} must be finite and positive"
                            )));
                        }
                        (
                            *offset,
                            0.,
                            Motion::Helix {
                                placement: placement.cloned().map(Box::new),
                                axis,
                                origin,
                                pitch,
                                left: *left,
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
                                    return Err(Error::model("invalid revolution axis"));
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
                            return Err(Error::model(
                                "turn must be nonzero and at most 360 degrees",
                            ));
                        }
                        // About local +y a positive turn carries +x toward the
                        // sketch normal (#36). Apply that convention before any
                        // placement so rigid rotations preserve the sector (#95).
                        let radians = degrees.to_radians();
                        let radians = if direction[0] == 0. && degrees.abs() < 360. {
                            -radians
                        } else {
                            radians
                        };
                        (
                            *offset,
                            0.,
                            Motion::Revolve {
                                placement: placement.cloned().map(Box::new),
                                origin,
                                direction,
                                radians,
                            },
                        )
                    } else if let Some(height) = &decl.height {
                        let h = length(height, env)?;
                        if h <= 0. {
                            return Err(Error::model("expected positive sweep depth")
                                .with_byte(height.span.start));
                        }
                        // R070: ordinary cuts measure both from and depth inward.
                        // Keep existing offset conventions for centred, reversed
                        // and outside cuts until their combinations are settled.
                        let dir = match decl.op {
                            Boolean::Add => *sign,
                            Boolean::Cut if matches!(decl.sweep, Sweep::Up) => -sign,
                            _ if decl.from.is_some() => *sign,
                            _ => -sign,
                        };
                        let start = offset + dir * len(&decl.from, env)?;
                        if matches!(decl.sweep, Sweep::Down) && dir > 0.
                            || matches!(decl.sweep, Sweep::Up) && dir < 0.
                        {
                            reversed.insert(decl.name.clone());
                        }
                        let base = match decl.sweep {
                            Sweep::Both => start - h / 2.,
                            Sweep::Down if dir > 0. => start - h,
                            Sweep::Up if dir < 0. => start - h,
                            _ => start,
                        };
                        if let Some(frame) = placement {
                            (base, h, Motion::Placed(frame.clone()))
                        } else {
                            features.insert(decl.name.clone(), (*plane, base, h));
                            (base, h, Motion::Linear)
                        }
                    } else {
                        (
                            *offset,
                            0.,
                            placement
                                .cloned()
                                .map_or(Motion::Through, Motion::PlacedThrough),
                        )
                    };
                    let motion = if let Some(e) = &decl.draft {
                        let angle = typed(e, env, ParameterType::Angle)?.to_radians();
                        if !matches!(motion, Motion::Linear | Motion::Placed(_))
                            || matches!(decl.sweep, Sweep::Both)
                            || angle.abs() >= std::f64::consts::FRAC_PI_2
                        {
                            return Err(Error::model(
                                "draft needs one linear pull below 90 degrees",
                            ));
                        }
                        if angle == 0. {
                            motion
                        } else {
                            Motion::Draft {
                                placement: placement.cloned().map(Box::new),
                                angle,
                                down: reversed.contains(&decl.name),
                            }
                        }
                    } else {
                        motion
                    };
                    if !base.is_finite() || !(base + height).is_finite() {
                        return Err(Error::model("invalid sweep bounds"));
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
                            return Err(Error::model("cannot cut without a solid"));
                        }
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)))
                    }
                }
            }
            Ok(())
        })()
        .map_err(|e| e.with_byte_opt(span))?;
        if !had_first && first.is_some() {
            first_span = span;
        }
        while op_spans.len() < following.len() {
            op_spans.push(span);
        }
    }
    for (targets, _) in &part.metadata.targeted_colors {
        for key in targets {
            let feature = key.split_once('.').map_or(key.as_str(), |(id, _)| id);
            if !names.contains(feature) && !part.hole.as_ref().is_some_and(|h| h.name == feature) {
                return Err(Error::model(format!("unknown color target {key}")));
            }
        }
    }
    let mut metadata = part.metadata.clone();
    for (frame_idx, frame) in part.frames.iter().enumerate() {
        let frame_span = part.frame_spans.get(frame_idx).copied();
        let Placement::Track(id) = &frame.definition else {
            continue;
        };
        let (sketch, plane, offset, _, _, section) = sketches.get(id).ok_or_else(|| {
            Error::model(format!("unknown track sketch {id}")).with_byte_opt(frame_span)
        })?;
        if !matches!(sketch.support, Support::Plane(_)) {
            return Err(
                Error::model("track requires a principal-plane sketch").with_byte_opt(frame_span)
            );
        }
        let (center, radius) = match section {
            Section::Circle { diameter } => ([0., 0.], diameter / 2.),
            Section::Contours(islands) if islands.len() == 1 && islands[0].len() == 1 => {
                let [
                    Edge::Arc {
                        center,
                        radius,
                        sweep,
                        ..
                    },
                ] = islands[0][0].as_slice()
                else {
                    return Err(Error::model("track requires one circle").with_byte_opt(frame_span));
                };
                if sweep.abs() != std::f64::consts::TAU {
                    return Err(Error::model("track requires one circle").with_byte_opt(frame_span));
                }
                (*center, *radius)
            }
            _ => {
                return Err(Error::model("track requires one circle").with_byte_opt(frame_span));
            }
        };
        metadata.tracks.insert(
            frame.name.clone(),
            crate::ir::CircularTrack {
                sketch: id.clone(),
                center_mm: plane.world(center, *offset),
                normal: plane.world([0., 0.], 1.),
                radius_mm: radius,
            },
        );
    }
    Ok(HistoryResult {
        first: first.ok_or_else(|| Error::model("missing solid operation"))?,
        first_span,
        following,
        op_spans,
        metadata,
        reversed,
        cache,
    })
}
pub fn evaluate(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<Model> {
    if !part.imports.is_empty() {
        return Err(Error::model(
            "imports require evaluate_at with a source path",
        ));
    }
    compile(part, overrides).map(crate::Compiled::into_model)
}
pub fn compile(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<crate::Compiled> {
    if !part.imports.is_empty() {
        return Err(Error::model(
            "imports require compile_at with a source path",
        ));
    }
    resolve(part, &numeric_overrides(overrides), Env::new(), None)
}
mod imports;
pub(crate) use imports::compile_component;
pub use imports::{compile_at, evaluate_at};
fn resolve(
    part: &Part,
    overrides: &Overrides,
    env: Env,
    loader: Option<&mut imports::Loader<'_>>,
) -> Result<crate::Compiled> {
    let early = overrides
        .iter()
        .filter(|(id, _)| {
            !part
                .history
                .iter()
                .any(|s| matches!(s,Statement::Parameter(b) if b.name==**id))
        })
        .map(|(k, v)| (k.clone(), *v))
        .collect();
    let (mut env, mut parameters, special) = bindings(&part.bindings, &early, env)?;
    let HistoryResult {
        first,
        first_span,
        mut following,
        mut op_spans,
        metadata,
        reversed,
        cache,
    } = history(part, &mut env, special, overrides, &mut parameters, loader)?;
    let section = &first.section;
    let dim = |e: &Expr| {
        let n = length(e, &env)?;
        if n <= 0. {
            Err(Error::model("expected positive dimension").with_byte(e.span.start))
        } else {
            Ok(n)
        }
    };
    let mut through = None;
    if let Some(hole) = &part.hole {
        (|| -> Result<()> {
            let center = [length(&hole.at[0], &env)?, length(&hole.at[1], &env)?];
            let d = dim(&hole.diameter)?;
            if hole.name == first.feature
                || following.iter().any(|op| op.feature_name() == hole.name)
            {
                return Err(Error::model("duplicate hole name"));
            }
            if !following.is_empty() {
                let (key, top) = cap_key(&hole.support, &reversed)?;
                let f = std::iter::once(&first)
                    .chain(following.iter().filter_map(|op| match op {
                        Operation::Sweep(f) => Some(f.as_ref()),
                        _ => None,
                    }))
                    .find(|f| f.feature == hole.support.feature && f.motion == Motion::Linear)
                    .ok_or_else(|| Error::model("unknown hole support"))?;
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
                op_spans.push(part.hole_span);
            } else {
                if hole.support.feature != first.feature
                    || hole.support.role != "top"
                    || first.motion != Motion::Linear
                {
                    return Err(Error::model("hole requires the extrusion's top face"));
                }
                let radius = d / 2.;
                let inside = match section {
                    Section::Rectangle {
                        width,
                        depth,
                        bore: None,
                    } => {
                        center[0].abs() + radius < width / 2.
                            && center[1].abs() + radius < depth / 2.
                    }
                    Section::Contours(islands) if islands.len() == 1 && islands[0].len() == 1 => {
                        // Preserve the same strict clearance on exact lines and
                        // circular arcs, including translated and rounded plates.
                        let profile = crate::step::profile(&islands[0]);
                        let region = springrep::profile::region::Region::of(&profile)
                            .map_err(|e| Error::model(e.to_string()))?;
                        let point = springrep::math::Vec2::new(center[0], center[1]);
                        region.segs().all(|s| s.geom.closest(point).0 > radius)
                            && region.contains(point)
                    }
                    _ => {
                        return Err(Error::model(
                            "named hole requires a single unperforated plate outline",
                        ));
                    }
                };
                if !inside {
                    return Err(Error::model("hole must lie strictly inside plate"));
                }
                through = Some(ThroughHole {
                    name: hole.name.clone(),
                    center,
                    diameter: d,
                });
            }
            Ok(())
        })()
        .map_err(|e| e.with_byte_opt(part.hole_span))?;
    }
    let hole_name = through.as_ref().map(|h| &h.name);
    let mut pmi = Requirements::default();
    let mut datum_spans = Vec::new();
    let mut names = std::collections::BTreeSet::new();
    for (req_idx, req) in part.requirements.iter().enumerate() {
        let req_span = part.requirement_spans.get(req_idx).copied();
        (|| -> Result<()> {
            if !names.insert(&req.name) {
                return Err(Error::model(format!("duplicate requirement {}", req.name)));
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
                        return Err(Error::model("duplicate datum face"));
                    }
                    pmi.datums.push(DatumFace {
                        feature: face.feature.clone(),
                        name: req.name.clone(),
                        cap,
                    });
                    datum_spans.push(req_span);
                }
                RequirementKind::Fit(class) if wall && class == "H7" && pmi.h7.is_none() => {
                    pmi.h7 = Some(req.name.clone())
                }
                RequirementKind::Position { within, datum } if wall && pmi.position.is_none() => {
                    let index = pmi
                        .datums
                        .iter()
                        .position(|d| &d.name == datum)
                        .ok_or_else(|| Error::model(format!("unknown datum {datum}")))?;
                    pmi.position = Some(PositionZone {
                        name: req.name.clone(),
                        diameter: dim(within)?,
                        datum: index,
                    });
                }
                _ => {
                    return Err(Error::model(format!(
                        "{}: unsupported or duplicate requirement on {}.{} (use top/bottom for datums, a named hole wall for H7 or position)",
                        req.name, face.feature, face.role
                    )));
                }
            }
            Ok(())
        })()
        .map_err(|e| e.with_byte_opt(req_span))?;
    }
    let mut model = Model {
        first,
        following,
        topology: Topology::default(),
        evaluated: None,
        frames: Default::default(),
        frame_sets: Default::default(),
        metadata,
        hole: through,
        pmi,
        name: part.name.clone(),
        parameters,
    };
    if let Some(com) = &part.center_of_mass {
        model.metadata.center_of_mass_mm = Some(xyz(com, &env)?);
    }
    for (&index, point) in &part.color_points {
        model
            .metadata
            .color_points_mm
            .insert(index, xyz(point, &env)?);
    }
    let solid = crate::step::inspect(&mut model, cache).map_err(|err| {
        let span = match err.op_index {
            Some(i) => op_spans.get(i).copied().flatten(),
            None => {
                if model
                    .hole
                    .as_ref()
                    .is_some_and(|h| err.error.message().contains(&h.name))
                {
                    part.hole_span.or(first_span)
                } else {
                    first_span
                }
            }
        };
        err.error.with_byte_opt(span)
    })?;
    for (axis, e) in &part.size_limits {
        let limit = length(e, &env)?;
        let actual = model.measurements().dimensions[*axis];
        if actual > limit {
            return Err(Error::model(format!(
                "size.{} is {actual} above {limit}",
                ["x", "y", "z"][*axis]
            ))
            .with_byte(e.span.start));
        }
    }
    for (datum, &span) in model.pmi.datums.iter().zip(&datum_spans) {
        let role = if datum.cap == Cap::Top {
            "top"
        } else {
            "bottom"
        };
        let key = format!("{}.{role}", datum.feature);
        model
            .topology
            .face(&key)
            .map_err(|e| Error::model(e).with_byte_opt(span))?;
        if !model
            .sweeps()
            .any(|f| f.feature == datum.feature && f.motion == Motion::Linear)
        {
            return Err(Error::model("datum requires a linear sweep cap").with_byte_opt(span));
        }
    }
    let (single, sets) = frames(part, &env, &model, &reversed)?;
    model.frames = single;
    model.frame_sets = sets;
    let m = model.measurements();
    if m.volume <= 0.
        || !m.volume.is_finite()
        || !m.centroid.iter().all(|x| x.is_finite())
        || !m.dimensions.iter().all(|x| x.is_finite() && *x > 0.)
    {
        return Err(Error::model("invalid sketch measurements"));
    }
    Ok(crate::Compiled::new(model, solid))
}

fn unit(v: [f64; 3]) -> Result<[f64; 3]> {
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
fn explicit_frame(place: &Placement, env: &Env) -> Result<Frame> {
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
fn spin_frames(seed: &Placement, count: &Expr, axis: usize, env: &Env) -> Result<Vec<Frame>> {
    let n = typed(count, env, ParameterType::Count)?;
    if !(1. ..=1024.).contains(&n) || n.fract() != 0. {
        return Err(Error::model("invalid frame count"));
    }
    let f = explicit_frame(seed, env)?;
    let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
    Ok((0..n as usize)
        .map(|i| {
            let (s, c) = (std::f64::consts::TAU * i as f64 / n).sin_cos();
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
type Frames = (BTreeMap<String, Frame>, BTreeMap<String, Vec<Frame>>);
fn frames(part: &Part, env: &Env, model: &Model, reversed: &BTreeSet<String>) -> Result<Frames> {
    let mut sets = BTreeMap::new();
    let mut out = BTreeMap::new();
    let cap = |face: &FaceRef| -> Result<Frame> {
        let key = if transverse(face) {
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
            if let Placement::Axis { hole, support } = &decl.definition
                && let Some(p) = model.following.iter().find_map(|o| match o {
                    Operation::Drill(p) if &p.name == hole => Some(p),
                    _ => None,
                })
            {
                if let Some(frame) = &p.placement {
                    let mut target = cap(support)?;
                    let x = frame.x;
                    let [a, b, c] = x;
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
                    target.x = x;
                    let group = p
                        .centers
                        .iter()
                        .map(|[dx, dy]| Frame {
                            origin: std::array::from_fn(|i| {
                                frame.origin[i] + x[i] * dx + y[i] * dy - frame.z[i] * along
                            }),
                            ..target.clone()
                        })
                        .collect();
                    sets.insert(decl.name.clone(), group);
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
                let group = p
                    .centers
                    .iter()
                    .map(|&pt| Frame {
                        origin: p.plane.world(pt, offset),
                        x: p.plane.world([1., 0.], 0.),
                        z: p.plane.world([0., 0.], sign),
                    })
                    .collect();
                sets.insert(decl.name.clone(), group);
                return Ok(());
            }
            let frame = match &decl.definition {
                Placement::Track(_) => return Ok(()),
                Placement::Explicit { .. } => explicit_frame(&decl.definition, env)?,
                Placement::Spin { seed, count, axis } => {
                    sets.insert(decl.name.clone(), spin_frames(seed, count, *axis, env)?);
                    return Ok(());
                }
                Placement::Face { support, at, x } => {
                    let (mut f, top) = if support.role == "floor" {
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
                        (
                            Frame {
                                origin: [0., 0., *at],
                                x: [1., 0., 0.],
                                z: [0., 0., if *positive { -1. } else { 1. }],
                            },
                            !*positive,
                        )
                    } else {
                        let (key, top) = if transverse(support) {
                            (format!("{}.{}", support.feature, support.role), true)
                        } else {
                            cap_key(support, reversed)?
                        };
                        let f = if let Some(end) = model.topology.extremities.get(&key) {
                            end.clone()
                        } else {
                            cap(support)?
                        };
                        (f, top)
                    };
                    if !(2..=3).contains(&at.len()) {
                        return Err(Error::model("expected 2 or 3 coordinates"));
                    }
                    let a = length(&at[0], env)?;
                    let b = length(&at[1], env)?;
                    let k = f
                        .z
                        .iter()
                        .position(|v| v.abs() > 1. - 1e-8)
                        .ok_or_else(|| Error::model("oblique frame needs explicit placement"))?;
                    if at.len() == 3 {
                        // A world-space anchor is projected onto the support plane.
                        let mut point = [a, b, length(&at[2], env)?];
                        point[k] = f.origin[k];
                        f.origin = point;
                    } else {
                        let b = if top { b } else { -b };
                        f.origin = match k {
                            0 => [f.origin[0], a, b],
                            1 => [a, f.origin[1], b],
                            _ => [a, b, f.origin[2]],
                        };
                    }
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
                        f.x = unit(std::array::from_fn(|i| dir[i] - dot * f.z[i]))?;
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
                        .ok_or_else(|| Error::model(format!("unknown hole {name}")))?;
                    let mut f = cap(support)?;
                    f.origin = model
                        .first
                        .plane
                        .world(h.center, model.first.plane.local(f.origin)[2]);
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
