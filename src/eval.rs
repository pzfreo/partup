mod frames;
mod planar;
mod sculpt;
use crate::{Error, Result, ast::*, ir::*};
pub(crate) use frames::{assembly_binding, assembly_frame};
use frames::{explicit_frame, frames, unit};
use sculpt::{grid_section, resolve_brush, slab_geometry};
use std::collections::{BTreeMap, BTreeSet};

mod math;
use math::*;
pub(crate) use math::{Env, Overrides, Value, numeric_overrides};
/// Diagnostic only: validate declarations and binding defaults through the
/// first sketch keyword or tube opening. No geometry or frame resolution is attempted.
pub fn check_preamble(source: &str) -> Result<()> {
    let preamble = crate::parser::preamble_declarations(source)?;
    let (env, _, _, _) = bindings_with_guards(
        &preamble.bindings,
        &preamble.scalar_guards,
        &[],
        &Default::default(),
        Env::new(),
        true,
        false,
    )
    .map_err(|e| e.resolve_byte(source))?;
    if let Some(com) = &preamble.center_of_mass {
        xyz(com, &env).map_err(|e| e.resolve_byte(source))?;
    }
    Ok(())
}
// Pick an actual section point as the local reference for a complete
// revolution. The axis anchor should remain close to the section even
// when both user-supplied endpoints are many orders of magnitude away.
fn section_reference(section: &Section) -> Point {
    match section {
        Section::InsetEllipse(oval, _)
        | Section::NotchedRect(_, oval)
        | Section::RectUnion(_, oval) => oval.center,
        Section::OrientedEllipses(items) => items.first().map_or([0.; 2], |(oval, _)| oval.center),
        Section::EllipticRegion { outer, .. } => outer.center,
        Section::SplinePath(runs) => runs
            .first()
            .and_then(|run| run.points.first())
            .copied()
            .unwrap_or([0.; 2]),
        Section::PeriodicSpline(points) => points.first().copied().unwrap_or([0.; 2]),
        Section::Ellipse { center, .. } => *center,
        Section::Contours(islands) => match islands
            .first()
            .and_then(|island| island.first())
            .and_then(|outline| outline.first())
        {
            Some(crate::ir::Edge::Line(a, _)) => *a,
            Some(crate::ir::Edge::Arc { center, .. }) => *center,
            _ => [0.; 2],
        },
        _ => [0.; 2],
    }
}

fn two_point_revolve_axis(a: Point, b: Point, reference: Point) -> Result<(Point, Point)> {
    use num_rational::BigRational as Rational;
    use num_traits::{Signed, ToPrimitive, Zero};
    let invalid = || Error::model("invalid or unrepresentable two-point revolution axis");
    let pair = |[x, y]: Point| -> Result<[Rational; 2]> {
        Ok([
            Rational::from_float(x).ok_or_else(invalid)?,
            Rational::from_float(y).ok_or_else(invalid)?,
        ])
    };
    let a = pair(a)?;
    let b = pair(b)?;
    let reference = pair(reference)?;
    let d = [&b[0] - &a[0], &b[1] - &a[1]];
    let major = usize::from(d[1].abs() > d[0].abs());
    if d[major].is_zero() {
        return Err(invalid());
    }
    let minor = 1 - major;
    // Use the exact dyadic input coordinates to project the reference
    // onto the line. This avoids far-endpoint cancellation and yields
    // the identical rational point for either endpoint order.
    let t = (&d[0] * (&reference[0] - &a[0]) + &d[1] * (&reference[1] - &a[1]))
        / (&d[0] * &d[0] + &d[1] * &d[1]);
    let origin_exact = [&a[0] + &t * &d[0], &a[1] + &t * &d[1]];
    let origin = [
        origin_exact[0].to_f64().ok_or_else(invalid)?,
        origin_exact[1].to_f64().ok_or_else(invalid)?,
    ];
    // Canonical positive dominant component for a complete turn.
    // Form the exact ratio before converting, so huge endpoint
    // differences need never be represented as a floating vector.
    let ratio = (&d[minor] / &d[major]).to_f64().ok_or_else(invalid)?;
    let norm = 1.0_f64.hypot(ratio);
    let mut direction = [0.; 2];
    direction[major] = 1. / norm;
    direction[minor] = ratio / norm;
    if origin.into_iter().chain(direction).any(|v| !v.is_finite()) {
        return Err(invalid());
    }
    Ok((origin, direction))
}

type Formulas<'a> = BTreeMap<String, (&'a [String], &'a Profile, Env)>;
#[derive(Default)]
struct Special<'a> {
    formulas: Formulas<'a>,
    world: BTreeMap<String, Vec<[f64; 3]>>,
    grids: BTreeMap<String, Vec<Vec<[f64; 3]>>>,
    periodic_plots: BTreeSet<String>,
}

fn ensure_binding_available(name: &str, env: &Env, special: &Special<'_>) -> Result<()> {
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
    Ok(())
}

fn pair_formula_call(expr: &Expr, special: &Special<'_>) -> bool {
    matches!(&expr.kind, ExprKind::Call(name, _) if matches!(special.formulas.get(name), Some((_, Profile::Point(_), _))))
}

fn collection_selection(expr: &Expr, env: &Env, special: &Special<'_>) -> bool {
    match &expr.kind {
        ExprKind::Reference(source) => {
            !env.contains_key(source) && env.contains_key(&format!("{source}.$0"))
        }
        ExprKind::Index(source, _) => env.contains_key(&format!("{source}.0.x")),
        ExprKind::Select(items, _) => items.iter().all(|item| {
            matches!(
                item.kind,
                ExprKind::Pair(_) | ExprKind::Triple(_) | ExprKind::List(_)
            )
        }),
        _ => pair_formula_call(expr, special),
    }
}

fn bind_special<'a>(
    name: &str,
    expr: &'a Expr,
    env: &mut Env,
    special: &mut Special<'a>,
) -> Result<bool> {
    ensure_binding_available(name, env, special).map_err(|err| err.with_byte(expr.span.start))?;
    match &expr.kind {
        ExprKind::Reference(source)
            if !env.contains_key(source) && env.contains_key(&format!("{source}.$0")) =>
        {
            let target_prefix = format!("{name}.");
            if env.values.keys().any(|key| key.starts_with(&target_prefix)) {
                return Err(
                    Error::model(format!("duplicate binding {name}")).with_byte(expr.span.start)
                );
            }
            let prefix = format!("{source}.");
            let values: Vec<_> = env
                .values
                .iter()
                .filter_map(|(key, value)| {
                    key.strip_prefix(&prefix)
                        .map(|suffix| (format!("{name}.{suffix}"), *value))
                })
                .collect();
            env.values.extend(values);
        }
        ExprKind::Select(items, index)
            if items.iter().all(|item| {
                matches!(
                    item.kind,
                    ExprKind::Pair(_) | ExprKind::Triple(_) | ExprKind::List(_)
                )
            }) =>
        {
            let i = typed(index, env, ParameterType::Count)?;
            if i < 0. || i >= items.len() as f64 {
                return Err(Error::model("index outside list").with_byte(expr.span.start));
            }
            let rows = items
                .iter()
                .map(|item| {
                    let row: &[Expr] = match &item.kind {
                        ExprKind::Pair(pair) => pair.as_slice(),
                        ExprKind::Triple(triple) => triple.as_slice(),
                        ExprKind::List(list) => list.as_slice(),
                        _ => unreachable!(),
                    };
                    row.iter()
                        .map(|component| eval(component, env))
                        .collect::<Result<Vec<_>>>()
                })
                .collect::<Result<Vec<_>>>()?;
            let mut selected = rows[i as usize].clone();
            let mut dimensions = Vec::new();
            for row in &rows {
                for (component, value) in row.iter().enumerate() {
                    if let Some(previous) = dimensions.get_mut(component) {
                        merge_selection_dimension(previous, *value, expr.span.start)?;
                    } else {
                        dimensions.push(*value);
                    }
                }
            }
            for (value, other) in selected.iter_mut().zip(dimensions) {
                if rows.len() > 1 {
                    merge_selection_dimension(value, other, expr.span.start)?;
                }
            }
            for (j, value) in selected.into_iter().enumerate() {
                let axis = match j {
                    0 => "x".into(),
                    1 => "y".into(),
                    2 => "z".into(),
                    _ => j.to_string(),
                };
                env.insert(format!("{name}.{axis}"), value);
                env.insert(format!("{name}.${j}"), value);
            }
        }
        ExprKind::Index(source, index) if env.contains_key(&format!("{source}.0.x")) => {
            let i = typed(index, env, ParameterType::Count)?;
            if i < 0. {
                return Err(Error::model("index outside list").with_byte(expr.span.start));
            }
            let mut values = vec![];
            for axis in ["x", "y", "z"] {
                if env.contains_key(&format!("{source}.{}.{axis}", i as usize)) {
                    values.push((
                        axis,
                        selected_point_component(env, source, i as usize, axis, expr.span.start)?,
                    ));
                }
            }
            if values.is_empty() {
                return Err(Error::model("index outside list").with_byte(expr.span.start));
            }
            for (j, (axis, value)) in values.into_iter().enumerate() {
                env.insert(format!("{name}.{axis}"), value);
                env.insert(format!("{name}.${j}"), value);
            }
        }
        ExprKind::Call(formula, args) if pair_formula_call(expr, special) => {
            let component = |axis| {
                call(&format!("{formula}.{axis}"), args, env)
                    .map_err(|error| error.with_byte(expr.span.start))
            };
            let values = [component("x")?, component("y")?];
            for (i, (axis, value)) in ["x", "y"].iter().zip(values).enumerate() {
                env.insert(format!("{name}.{axis}"), value);
                env.insert(format!("{name}.${i}"), value);
            }
        }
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
            fn stations(e: &[Expr; 3], env: &Env) -> Result<(Vec<Value>, bool, ParameterType)> {
                let (a, b, kind) = plot_bounds(&e[0], &e[1], env)?;
                let n = typed(&e[2], env, ParameterType::Count)? as usize;
                if !(2..=8192).contains(&n) || a == b {
                    return Err(Error::model("invalid plot grid range"));
                }
                let span = b - a;
                let values = (0..n)
                    .map(|i| parameter(a + span * i as f64 / (n - 1) as f64, kind))
                    .collect::<Result<Vec<_>>>()?;
                // Error-free TwoDiff: span+residual is the exact
                // represented endpoint difference. A rounded partial
                // turn must not certify periodic closure.
                let a_virtual = b - span;
                let b_virtual = span + a_virtual;
                let residual = (b - b_virtual) + (a_virtual - a);
                let full_turn = span.abs() == 360. && residual == 0.;
                Ok((values, full_turn, kind))
            }
            let (values, _, _) = stations(outer, env)?;
            let mut rows: Vec<Vec<[f64; 3]>> = Vec::new();
            let mut scope = env.clone();
            let mut periodic = true;
            let mut proof_kind = None;
            for v in &values {
                scope.insert(row.clone(), *v);
                // Reuse the evaluated inner range, preserving the
                // existing scalar formula expansion budget exactly.
                let (columns, full_turn, kind) = stations(inner, &scope)?;
                periodic &= full_turn && proof_kind.is_none_or(|k| k == kind);
                proof_kind = Some(kind);
                if columns.len() * values.len() > 16384
                    || rows.first().is_some_and(|r| r.len() != columns.len())
                {
                    return Err(Error::model("expected bounded rectangular grid"));
                }
                let mut local = scope.clone();
                let mut points = Vec::new();
                for u in columns {
                    local.insert(column.clone(), u);
                    points.push(xyz(point, &local)?);
                }
                rows.push(points);
            }
            // A proof is needed only when the evaluated full-turn grid
            // has a nonexact seam. Evaluate the original grid first, so
            // its formula budget and errors precede symbolic analysis.
            // The proof depends on the fixed lexical formula scope and
            // the inner bound dimension, not the row's scalar value.
            if periodic
                && rows.iter().any(|row| row.first() != row.last())
                && let Some(kind) = proof_kind
                && point
                    .iter()
                    .all(|e| math::repeating_plot_endpoint(e, &scope, column, kind))
            {
                special.periodic_plots.insert(name.into());
            }
            special.grids.insert(name.into(), rows);
        }
        ExprKind::SewPlotRows(axis, points) => {
            let (name_of_station, bounds) = axis.as_ref();
            let (a, b, kind) = plot_bounds(&bounds[0], &bounds[1], env)?;
            let count = typed(&bounds[2], env, ParameterType::Count)? as usize;
            if !(4..=256).contains(&count) || count * points.len() > 16_384 || a == b {
                return Err(Error::model("invalid sew plot grid range").with_byte(expr.span.start));
            }
            let mut scope = env.clone();
            let mut rows = Vec::with_capacity(count);
            for i in 0..count {
                let value = parameter(a + (b - a) * i as f64 / (count - 1) as f64, kind)?;
                scope.insert(name_of_station.clone(), value);
                rows.push(
                    points
                        .iter()
                        .map(|p| xyz(p, &scope))
                        .collect::<Result<Vec<_>>>()?,
                );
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
            let values = items
                .iter()
                .map(|e| eval(e, env))
                .collect::<Result<Vec<_>>>()?;
            for (i, value) in values.into_iter().enumerate() {
                let field = match i {
                    0 => "x".into(),
                    1 => "y".into(),
                    2 => "z".into(),
                    _ => i.to_string(),
                };
                env.insert(format!("{name}.{field}"), value);
                env.insert(format!("{name}.${i}"), value);
            }
        }
        ExprKind::Triple(p) => {
            let values = p.iter().map(|e| eval(e, env)).collect::<Result<Vec<_>>>()?;
            for (i, (k, value)) in ["x", "y", "z"].iter().zip(values).enumerate() {
                env.insert(format!("{name}.{k}"), value);
                env.insert(format!("{name}.${i}"), value);
            }
        }
        ExprKind::Formula(args, body) => {
            let components = match body.as_ref() {
                Profile::Point(p) => p.as_slice(),
                Profile::WorldPoint(p) => p.as_slice(),
                _ => &[],
            };
            for (axis, e) in ["x", "y", "z"].iter().zip(components) {
                env.define(&format!("{name}.{axis}"), args, e);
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
            if matches!(t.as_ref(), Transform::Plot(..)) {
                env.plotted.insert(name.into());
            }
        }
        ExprKind::Points(pts) => {
            let values = pts
                .iter()
                .map(|p| Ok([eval(&p[0], env)?, eval(&p[1], env)?]))
                .collect::<Result<Vec<_>>>()?;
            for (i, p) in values.into_iter().enumerate() {
                for (axis, value) in ["x", "y"].iter().zip(p) {
                    env.insert(format!("{name}.{i}.{axis}"), value);
                }
            }
        }
        ExprKind::Pair(pair) => {
            let values = pair
                .iter()
                .map(|e| eval(e, env))
                .collect::<Result<Vec<_>>>()?;
            for (i, (axis, value)) in ["x", "y"].iter().zip(values).enumerate() {
                env.insert(format!("{name}.{axis}"), value);
                env.insert(format!("{name}.${i}"), value);
            }
        }
        _ => return Ok(false),
    }
    Ok(true)
}
fn scalar_guard(guard: &ScalarGuard, env: &Env) -> Result<CheckResult> {
    let name = &guard.name;
    let target = Expr {
        kind: ExprKind::Reference(name.clone()),
        span: guard.target_byte..guard.target_byte + name.len(),
    };
    let actual = length(&target, env)?;
    let limit = length(&guard.limit, env)?;
    let passed = actual <= limit;
    let detail = if passed {
        format!("{name} is {actual} mm (<= {limit} mm)")
    } else {
        format!("{name} is {actual} mm above {limit} mm")
    };
    Ok(CheckResult {
        name: format!("{name} <= {limit} mm"),
        kind: "scalar_max".into(),
        passed,
        measured: Some(actual),
        limit: Some(limit),
        unit: Some("mm".into()),
        detail,
        location_mm: None,
        byte: Some(guard.byte),
    })
}
fn bindings<'a>(
    items: &'a [Binding],
    overrides: &Overrides,
    env: Env,
) -> Result<(Env, Vec<Parameter>, Special<'a>)> {
    let (env, parameters, special, _) =
        bindings_with_guards(items, &[], &[], overrides, env, false, false)?;
    Ok((env, parameters, special))
}
fn bindings_with_guards<'a>(
    items: &'a [Binding],
    guards: &[ScalarGuard],
    imports: &[Import],
    overrides: &Overrides,
    mut env: Env,
    enforce_checks: bool,
    ordered: bool,
) -> Result<(Env, Vec<Parameter>, Special<'a>, Vec<CheckResult>)> {
    let mut special = Special::default();
    let mut checks = vec![];
    // For guarded declarations, reveal preloaded sibling values in source order
    // through the last guard. This also constrains values computed by earlier
    // bindings and environments captured by scalar formulas. Unguarded parts
    // retain the existing declaration-loader behavior.
    let mut hidden_imports = Vec::new();
    let mass_index = items
        .iter()
        .position(|b| matches!(b.kind, BindingKind::Mass));
    let ordered_scope = ordered || ordered_preamble(items, guards);
    if ordered_scope {
        for import in imports {
            let prefix = format!("{}.", import.alias);
            let names: Vec<_> = env
                .values
                .keys()
                .filter(|name| name.starts_with(&prefix))
                .cloned()
                .collect();
            let values: Vec<_> = names
                .into_iter()
                .filter_map(|name| env.values.remove(&name).map(|value| (name, value)))
                .collect();
            hidden_imports.push(values);
        }
    }
    let mut hidden_imports = hidden_imports.into_iter();
    let mut visible_imports = 0;
    let mut reveal_imports = |count: usize, env: &mut Env| -> Result<()> {
        let count = count.min(imports.len());
        for import in &imports[visible_imports.min(count)..count] {
            if let Some(values) = hidden_imports.next() {
                if let Some(binding) = items
                    .iter()
                    .take(import.preceding)
                    .find(|b| b.name == import.alias)
                {
                    return Err(Error::model(format!("duplicate binding {}", binding.name))
                        .with_byte(binding.value.span.start));
                }
                env.values.extend(values);
            }
        }
        visible_imports = count;
        Ok(())
    };
    let mut guards = guards.iter().peekable();
    let mut parameters = vec![];
    for (index, item) in items
        .iter()
        .map(Some)
        .chain(std::iter::once(None))
        .enumerate()
    {
        while guards
            .peek()
            .is_some_and(|guard| guard.preceding_bindings == index)
        {
            let guard = guards.next().unwrap();
            reveal_imports(guard.preceding_imports, &mut env)?;
            let check = scalar_guard(guard, &env)?;
            if enforce_checks && !check.passed {
                return Err(Error::model(check.detail).with_byte_opt(check.byte));
            }
            checks.push(check);
        }
        let count = if ordered || guards.peek().is_some() || mass_index.is_some_and(|m| index <= m)
        {
            imports.partition_point(|import| import.preceding <= index)
        } else {
            imports.len()
        };
        reveal_imports(count, &mut env)?;
        let Some(b) = item else { break };
        if matches!(b.kind, BindingKind::Mass) {
            env.mass_g = Some(declared_mass(&b.value, &env)?);
            continue;
        }
        let collection_binding = collection_selection(&b.value, &env, &special);
        if (ordered_scope || collection_binding)
            && imports[..count].iter().any(|import| import.alias == b.name)
        {
            return Err(
                Error::model(format!("duplicate binding {}", b.name)).with_byte(b.value.span.start)
            );
        }
        let declaration_byte = ordered_scope.then_some(b.value.span.start);
        if matches!(b.kind, BindingKind::Let) {
            if bind_special(&b.name, &b.value, &mut env, &mut special)
                .map_err(|e| e.with_byte_opt(declaration_byte))?
            {
                continue;
            }
        } else {
            ensure_binding_available(&b.name, &env, &special)
                .map_err(|e| e.with_byte_opt(declaration_byte))?;
        }
        let val = match &b.kind {
            BindingKind::Let => eval(&b.value, &env)?,
            BindingKind::Mass => unreachable!("mass evaluated above"),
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
    if guards.peek().is_some() {
        return Err(Error::model("invalid scalar guard scope"));
    }
    Ok((env, parameters, special, checks))
}
// Linear tools are stored with positive height. Only start/end follow
// the original sweep direction. Top/bottom select world ±Z faces.
fn cap_key(face: &FaceRef, reversed: &BTreeSet<String>) -> Result<(String, bool)> {
    match face.role.as_str() {
        "top" => Ok((format!("{}.top", face.feature), true)),
        "bottom" => Ok((format!("{}.bottom", face.feature), false)),
        "end" => {
            let high = !reversed.contains(&face.feature);
            Ok((
                format!("{}.{}", face.feature, if high { "end" } else { "start" }),
                high,
            ))
        }
        "start" => {
            let high = reversed.contains(&face.feature);
            Ok((
                format!("{}.{}", face.feature, if high { "end" } else { "start" }),
                high,
            ))
        }
        _ => Err(Error::model("expected top or bottom cap")),
    }
}

fn needs_topology_support(face: &FaceRef, features: &BTreeMap<String, (Plane, f64, f64)>) -> bool {
    if transverse(face) {
        return true;
    }
    match face.role.as_str() {
        "top" | "bottom" => features
            .get(&face.feature)
            .is_none_or(|&(plane, _, _)| plane != Plane::Xy),
        "start" | "end" => !features.contains_key(&face.feature),
        _ => false,
    }
}

fn parse_iso286_fit(class: &str) -> Option<bool> {
    const LETTERS: &[&str] = &[
        "A", "B", "C", "CD", "D", "E", "EF", "F", "FG", "G", "H", "JS", "J", "K", "M", "N", "P",
        "R", "S", "T", "U", "V", "X", "Y", "Z", "ZA", "ZB", "ZC",
    ];
    const GRADES: &[&str] = &[
        "01", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13", "14", "15",
        "16", "17", "18",
    ];
    let split = class.find(|c: char| c.is_ascii_digit())?;
    let (dev, grade) = class.split_at(split);
    if dev.is_empty() || !GRADES.contains(&grade) {
        return None;
    }
    let is_hole = if dev.chars().all(|c| c.is_ascii_uppercase()) {
        true
    } else if dev.chars().all(|c| c.is_ascii_lowercase()) {
        false
    } else {
        return None;
    };
    let upper = dev.to_ascii_uppercase();
    LETTERS.contains(&upper.as_str()).then_some(is_hole)
}

fn single_circle_diameter(section: &Section) -> Option<f64> {
    match section {
        Section::Circle { diameter } => Some(*diameter),
        Section::Contours(islands) if islands.len() == 1 && islands[0].len() == 1 => {
            match islands[0][0].as_slice() {
                [Edge::Arc { radius, sweep, .. }]
                    if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9 =>
                {
                    Some(2. * radius)
                }
                _ => None,
            }
        }
        _ => None,
    }
}

fn cylindrical_shaft_diameter(f: &SweepFeature) -> Option<f64> {
    if f.op != Boolean::Add {
        return None;
    }
    match &f.motion {
        Motion::Tube {
            points,
            spline: false,
            bend: None,
            bore: None,
        } if points.len() == 2 => match f.section {
            Section::Circle { diameter } => Some(diameter),
            _ => None,
        },
        Motion::Linear | Motion::Placed(_) => single_circle_diameter(&f.section),
        _ => None,
    }
}

fn cylindrical_bore_diameter(f: &SweepFeature) -> Option<f64> {
    if f.op != Boolean::Cut {
        return None;
    }
    match &f.motion {
        Motion::Linear
        | Motion::Through
        | Motion::Placed(_)
        | Motion::PlacedBore(_)
        | Motion::PlacedThrough(_) => single_circle_diameter(&f.section),
        _ => None,
    }
}

fn is_identity_frame(f: &Frame) -> bool {
    let close = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (*x - y).abs() <= 1e-12);
    close(f.origin, [0., 0., 0.]) && close(f.x, [1., 0., 0.]) && close(f.z, [0., 0., 1.])
}

fn eval_face_target_basic(
    target: &FaceTargetExpr,
    env: &Env,
    names: &BTreeSet<String>,
    reversed: &BTreeSet<String>,
    following: &[Operation],
) -> Result<FaceTarget> {
    match target {
        FaceTargetExpr::Near { feature, point } => {
            if !names.contains(feature) {
                return Err(Error::model(format!("unknown feature {feature}")));
            }
            Ok(FaceTarget::Near {
                feature: feature.clone(),
                point: xyz(point, env)?,
            })
        }
        FaceTargetExpr::Named(face) => {
            if !names.contains(&face.feature) {
                return Err(Error::model(format!("unknown feature {}", face.feature)));
            }
            if face.role.starts_with("side.") {
                return Err(Error::model(format!(
                    "expected planar rim face, got {}.{}",
                    face.feature, face.role
                )));
            }
            if face.role == "floor" {
                if !finite_floor(following, &face.feature) {
                    return Err(Error::model(format!(
                        "{}.floor requires a finite cut",
                        face.feature
                    )));
                }
                let role = if reversed.contains(&face.feature) {
                    "start"
                } else {
                    "end"
                };
                return Ok(FaceTarget::Named {
                    feature: face.feature.clone(),
                    role: role.to_owned(),
                });
            }
            let role = match face.role.as_str() {
                "start" if reversed.contains(&face.feature) => "end",
                "end" if reversed.contains(&face.feature) => "start",
                other => other,
            };
            Ok(FaceTarget::Named {
                feature: face.feature.clone(),
                role: role.to_owned(),
            })
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn eval_face_target<'a>(
    target: &FaceTargetExpr,
    env: &Env,
    first: Option<&SweepFeature>,
    names: &BTreeSet<String>,
    reversed: &BTreeSet<String>,
    following: &[Operation],
    sketches: &BTreeMap<String, EvaluatedSketch<'a>>,
    sketch_supports: &BTreeMap<String, Section>,
    svg_files: &BTreeMap<String, String>,
    formulas: &Formulas<'a>,
) -> Result<FaceTarget> {
    if let FaceTargetExpr::Named(face) = target
        && let Some(query) = face.role.strip_prefix("side.")
    {
        if !names.contains(&face.feature) {
            return Err(Error::model(format!("unknown feature {}", face.feature)));
        }
        let keys = resolve_named_side_keys(
            &face.feature,
            query,
            env,
            first,
            following,
            sketches,
            sketch_supports,
            svg_files,
            formulas,
            None,
        )?;
        return Ok(FaceTarget::Named {
            feature: face.feature.clone(),
            role: format!("label.{}", keys.join("|")),
        });
    }
    eval_face_target_basic(target, env, names, reversed, following)
}

fn xyz(v: &[Expr; 3], env: &Env) -> Result<[f64; 3]> {
    Ok([
        length(&v[0], env)?,
        length(&v[1], env)?,
        length(&v[2], env)?,
    ])
}

fn expr_list_slice(e: &Expr) -> Option<&[Expr]> {
    match &e.kind {
        ExprKind::List(items) => Some(items.as_slice()),
        ExprKind::Triple(items) => Some(items.as_slice()),
        ExprKind::Pair(items) => Some(items.as_slice()),
        _ => None,
    }
}

fn eval_coil_pitch_and_turns(
    pitch_expr: &Expr,
    turns_expr: &Expr,
    env: &Env,
) -> Result<(f64, f64)> {
    let pitch_items = expr_list_slice(pitch_expr);
    let turns_items = expr_list_slice(turns_expr);
    if pitch_items.is_none() && turns_items.is_none() {
        return Ok((length(pitch_expr, env)?, scalar(turns_expr, env)?));
    }
    let pitches = match pitch_items {
        Some(items) => items
            .iter()
            .map(|e| length(e, env))
            .collect::<Result<Vec<_>>>()?,
        None => vec![length(pitch_expr, env)?],
    };
    let turn_spans = match turns_items {
        Some(items) => items
            .iter()
            .map(|e| scalar(e, env))
            .collect::<Result<Vec<_>>>()?,
        None => vec![scalar(turns_expr, env)?],
    };
    if pitches.is_empty()
        || turn_spans.is_empty()
        || pitches.iter().any(|&p| !p.is_finite() || p <= 0.)
        || turn_spans.iter().any(|&t| !t.is_finite() || t <= 0.)
    {
        return Err(Error::model("invalid coil dimensions"));
    }
    if pitch_items.is_some()
        && turns_items.is_some()
        && pitches.len() != turn_spans.len() + 1
        && pitches.len() != turn_spans.len()
    {
        return Err(Error::model(
            "incompatible piecewise helix pitch and turn list lengths",
        ));
    }
    let p0 = pitches[0];
    let tol = 1e-9 * p0.max(1.0);
    if pitches.iter().any(|&p| (p - p0).abs() > tol) {
        return Err(Error::model(
            "varying piecewise helix pitch is not yet supported",
        ));
    }
    let total_turns: f64 = turn_spans.iter().sum();
    Ok((p0, total_turns))
}

fn coil_motion(c: &Coil, part: &Part, env: &Env, wire: f64) -> Result<Motion> {
    let f = match &c.axis {
        Some(CoilAxis::Placed(p)) => explicit_frame(p, env)?,
        Some(CoilAxis::Named(about)) => match part
            .frames
            .iter()
            .find(|f| f.name == *about)
            .map(|f| &f.definition)
        {
            Some(p @ Placement::Explicit { .. }) => explicit_frame(p, env)?,
            Some(_) => return Err(Error::model("helix requires an explicit axis frame")),
            None => match about.as_str() {
                "x" => Frame {
                    origin: [0.; 3],
                    x: [0., 1., 0.],
                    z: [1., 0., 0.],
                },
                "y" => Frame {
                    origin: [0.; 3],
                    x: [1., 0., 0.],
                    z: [0., 1., 0.],
                },
                "z" => Frame {
                    origin: [0.; 3],
                    x: [1., 0., 0.],
                    z: [0., 0., 1.],
                },
                _ => return Err(Error::model("unknown helix axis")),
            },
        },
        None => Frame {
            origin: [0.; 3],
            x: [1., 0., 0.],
            z: [0., 0., 1.],
        },
    };
    let radius = length(&c.diameter, env)? / 2.;
    let (pitch, turns) = eval_coil_pitch_and_turns(&c.pitch, &c.turns, env)?;
    if radius <= wire / 2. || pitch <= 0. || !turns.is_finite() || turns <= 0. || turns > 100. {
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
    let hand_sign = if c.left { -1. } else { 1. };
    let section = Frame {
        origin: std::array::from_fn(|i| f.origin[i] + radius * x[i]),
        x,
        z: unit(std::array::from_fn(|i| {
            hand_sign * radius * y[i] + pitch / std::f64::consts::TAU * z[i]
        }))?,
    };
    Ok(Motion::Helix {
        placement: Some(Box::new(section)),
        origin: f.origin,
        axis: z,
        left: c.left,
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
type EvaluatedSketch<'a> = (&'a Sketch, Plane, f64, f64, Option<String>, Section);

fn collect_profile_svgs<'a>(
    p: &'a Profile,
    formulas: &Formulas<'a>,
    visited: &mut BTreeSet<&'a str>,
    out: &mut BTreeSet<String>,
) {
    match p {
        Profile::Import { file, .. } => {
            out.insert(file.clone());
        }
        Profile::Combine(a, _, b) => {
            collect_profile_svgs(a, formulas, visited, out);
            collect_profile_svgs(b, formulas, visited, out);
        }
        Profile::Offset(a, _) | Profile::Round(a, _) => {
            collect_profile_svgs(a, formulas, visited, out);
        }
        Profile::Transform(a, t) => {
            collect_profile_svgs(a, formulas, visited, out);
            if let Transform::Spread { field, .. } = t.as_ref() {
                collect_profile_svgs(field, formulas, visited, out);
            }
        }
        Profile::Formula(id, _) => {
            if visited.insert(id.as_str())
                && let Some((_, body, _)) = formulas.get(id)
            {
                collect_profile_svgs(body, formulas, visited, out);
            }
        }
        _ => {}
    }
}

fn collect_sculpt_svgs<'a>(
    item: &'a SculptItem,
    formulas: &Formulas<'a>,
    visited: &mut BTreeSet<&'a str>,
    out: &mut BTreeSet<String>,
) {
    match item {
        SculptItem::Slab(slab) => {
            for (_, p) in &slab.outline.profiles {
                collect_profile_svgs(p, formulas, visited, out);
            }
        }
        SculptItem::Group(items, ..) => {
            for child in items {
                collect_sculpt_svgs(child, formulas, visited, out);
            }
        }
        SculptItem::SharpCut(item, _) => collect_sculpt_svgs(item, formulas, visited, out),
        SculptItem::Call(id, _) => {
            if visited.insert(id.as_str())
                && let Some((_, Profile::SculptGroup(group), _)) = formulas.get(id)
            {
                collect_sculpt_svgs(group, formulas, visited, out);
            }
        }
        _ => {}
    }
}

fn load_sculpt_svgs<'a>(
    item: &'a SculptItem,
    formulas: &Formulas<'a>,
    loader: &mut Option<&mut imports::Loader>,
    svg_files: &mut BTreeMap<String, String>,
) -> Result<()> {
    let mut needed = BTreeSet::new();
    let mut visited = BTreeSet::new();
    collect_sculpt_svgs(item, formulas, &mut visited, &mut needed);
    for file in needed {
        if svg_files.contains_key(&file) {
            continue;
        }
        let Some(ldr) = loader.as_deref_mut() else {
            return Err(Error::io(format!(
                "SVG import '{file}' requires a source file path"
            )));
        };
        let text = ldr.svg_file(&file)?;
        svg_files.insert(file, text);
    }
    Ok(())
}

fn load_sketch_svgs<'a>(
    sketch: &'a Sketch,
    formulas: &Formulas<'a>,
    loader: &mut Option<&mut imports::Loader>,
    svg_files: &mut BTreeMap<String, String>,
) -> Result<()> {
    let mut needed = BTreeSet::new();
    let mut visited = BTreeSet::new();
    for (_, p) in &sketch.profiles {
        collect_profile_svgs(p, formulas, &mut visited, &mut needed);
    }
    for file in needed {
        if svg_files.contains_key(&file) {
            continue;
        }
        let Some(ldr) = loader.as_deref_mut() else {
            return Err(Error::io(format!(
                "SVG import '{file}' requires a source file path"
            )));
        };
        let text = ldr.svg_file(&file)?;
        svg_files.insert(file, text);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn resolve_named_side_keys<'a>(
    id: &str,
    query: &str,
    env: &Env,
    first: Option<&SweepFeature>,
    following: &[Operation],
    sketches: &BTreeMap<String, EvaluatedSketch<'a>>,
    sketch_supports: &BTreeMap<String, Section>,
    svg_files: &BTreeMap<String, String>,
    formulas: &Formulas<'a>,
    indexed_context: Option<&str>,
) -> Result<Vec<String>> {
    let f = first
        .into_iter()
        .chain(following.iter().filter_map(|op| {
            if let Operation::Sweep(f) = op {
                Some(f.as_ref())
            } else {
                None
            }
        }))
        .find(|s| s.feature == id)
        .ok_or_else(|| Error::model("expected extrusion or revolution"))?;
    if !matches!(
        f.motion,
        Motion::Linear
            | Motion::Placed(_)
            | Motion::Through
            | Motion::PlacedThrough(_)
            | Motion::Revolve { .. }
    ) {
        return Err(Error::model(
            "expected original extruded or revolved profile",
        ));
    }
    let &(sketch, plane, _, sign, ..) = sketches
        .get(&f.sketch)
        .ok_or_else(|| Error::model("missing sketch"))?;
    if sketch.profile_name != f.profile {
        return Err(Error::model(
            "expected original extruded or revolved profile",
        ));
    }
    let (profile, member): (&str, &str) = if (query.starts_with("edge.")
        || query.starts_with("seg."))
        && (indexed_context.is_none() || query.matches('.').count() == 1)
    {
        let wants_edge = query.starts_with("edge.");
        let matches_kind = |p: &Profile| {
            if wants_edge {
                matches!(p, Profile::Polygon(..) | Profile::BoundPolygon(..))
            } else {
                matches!(p, Profile::Path(_, _, None))
            }
        };
        if let Some(context) = indexed_context
            && sketch
                .profiles
                .iter()
                .filter(|(_, p)| matches_kind(p))
                .count()
                != 1
        {
            return Err(Error::model(format!(
                "ambiguous or missing indexed {context} source profile"
            )));
        }
        let primary_matches = sketch
            .profiles
            .iter()
            .any(|(n, p)| n == &sketch.profile_name && matches_kind(p));
        let chosen = if primary_matches {
            sketch.profile_name.as_str()
        } else {
            let mut cands = sketch
                .profiles
                .iter()
                .filter(|(_, p)| matches_kind(p))
                .map(|(n, _)| n.as_str());
            match (cands.next(), cands.next()) {
                (Some(only), None) => only,
                _ => sketch.profile_name.as_str(),
            }
        };
        (chosen, query)
    } else if !query.contains('.') {
        (sketch.profile_name.as_str(), query)
    } else {
        query
            .split_once('.')
            .ok_or_else(|| Error::model("missing profile member"))?
    };
    let mirror =
        (matches!(sketch.support, Support::Face(_)) && sign < 0.).then_some(plane != Plane::Xy);
    planar::named_sides(
        sketch,
        env,
        formulas,
        sketch_supports.get(&f.sketch),
        svg_files,
        &f.section,
        profile,
        member,
        mirror,
    )
}

#[allow(clippy::too_many_arguments)]
fn resolve_face_group<'a>(
    g: &FaceGroup,
    env: &Env,
    first: Option<&SweepFeature>,
    following: &[Operation],
    names: &BTreeSet<String>,
    reversed: &BTreeSet<String>,
    sketches: &BTreeMap<String, EvaluatedSketch<'a>>,
    sketch_supports: &BTreeMap<String, Section>,
    svg_files: &BTreeMap<String, String>,
    formulas: &Formulas<'a>,
) -> Result<FaceGroup> {
    let mut out = Vec::with_capacity(g.0.len());
    for (id, role) in &g.0 {
        if !names.contains(id) {
            return Err(Error::model(format!("unknown feature {id}")));
        }
        if let Some(query) = role.strip_prefix("side.") {
            let keys = resolve_named_side_keys(
                id,
                query,
                env,
                first,
                following,
                sketches,
                sketch_supports,
                svg_files,
                formulas,
                None,
            )?;
            for key in keys {
                if out.len() >= 256 {
                    return Err(Error::model("face group limit"));
                }
                out.push((id.clone(), format!("label.{key}")));
            }
            continue;
        }
        let mut resolved = role.clone();
        if resolved == "floor" {
            if !finite_floor(following, id) {
                return Err(Error::model(format!("{id}.floor requires a finite cut")));
            }
            resolved = "end".into();
        }
        let linear_plane = first
            .into_iter()
            .chain(following.iter().filter_map(|op| {
                if let Operation::Sweep(f) = op {
                    Some(f.as_ref())
                } else {
                    None
                }
            }))
            .find(|s| s.feature == *id && s.motion == Motion::Linear)
            .map(|s| s.plane);
        match resolved.as_str() {
            "top" if linear_plane == Some(Plane::Xy) => resolved = "end".into(),
            "bottom" if linear_plane == Some(Plane::Xy) => resolved = "start".into(),
            "start" if reversed.contains(id) => resolved = "end".into(),
            "end" if reversed.contains(id) => resolved = "start".into(),
            _ => {}
        }
        if out.len() >= 256 {
            return Err(Error::model("face group limit"));
        }
        out.push((id.clone(), resolved));
    }
    Ok(FaceGroup(out))
}

#[allow(clippy::too_many_arguments)]
fn eval_edge_set<'a>(
    set: &EdgeSet<Box<[Expr; 3]>>,
    name: &str,
    env: &Env,
    first: Option<&SweepFeature>,
    following: &[Operation],
    names: &BTreeSet<String>,
    reversed: &BTreeSet<String>,
    sketches: &BTreeMap<String, EvaluatedSketch<'a>>,
    sketch_supports: &BTreeMap<String, Section>,
    svg_files: &BTreeMap<String, String>,
    formulas: &Formulas<'a>,
) -> Result<EdgeSet<[f64; 3]>> {
    let resolve = |g: &FaceGroup| {
        resolve_face_group(
            g,
            env,
            first,
            following,
            names,
            reversed,
            sketches,
            sketch_supports,
            svg_files,
            formulas,
        )
    };
    match set {
        EdgeSet::Circular(g) => Ok(EdgeSet::Circular(resolve(g)?)),
        EdgeSet::Faces {
            first: f,
            second,
            convex,
        } => Ok(EdgeSet::Faces {
            first: resolve(f)?,
            second: resolve(second)?,
            convex: *convex,
        }),
        EdgeSet::Near(p) if first.is_some() => Ok(EdgeSet::Near(xyz(p, env)?)),
        EdgeSet::Vertical(id) if names.contains(id) => Ok(EdgeSet::Vertical(id.clone())),
        EdgeSet::Horizontal(id) if names.contains(id) => Ok(EdgeSet::Horizontal(id.clone())),
        EdgeSet::All(id) if names.contains(id) => Ok(EdgeSet::All(id.clone())),
        EdgeSet::Shared {
            first: f,
            second,
            lateral,
            convex,
        } if f != second && names.contains(f) && names.contains(second) => Ok(EdgeSet::Shared {
            first: f.clone(),
            second: second.clone(),
            lateral: *lateral,
            convex: *convex,
        }),
        _ => Err(Error::model(format!("invalid edge selection for {name}"))),
    }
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
        "start"
    } else {
        "end"
    };
    Ok(format!("{}.{role}", face.feature))
}

pub(super) fn mirror_section(section: Section, flip_x: bool) -> Section {
    let map_pt = |[u, v]: [f64; 2]| if flip_x { [-u, v] } else { [u, -v] };
    let map_angle = |a: f64| if flip_x { std::f64::consts::PI - a } else { -a };
    let map_oval = |o: crate::ir::Oval| crate::ir::Oval {
        center: map_pt(o.center),
        radii: o.radii,
    };
    let map_rect = |[a, b]: [[f64; 2]; 2]| {
        let p = map_pt(a);
        let q = map_pt(b);
        [
            [p[0].min(q[0]), p[1].min(q[1])],
            [p[0].max(q[0]), p[1].max(q[1])],
        ]
    };
    match section {
        Section::Rectangle { .. } | Section::Circle { .. } => section,
        Section::Ellipse { center, radii } => Section::Ellipse {
            center: map_pt(center),
            radii,
        },
        Section::InsetEllipse(o, d) => Section::InsetEllipse(map_oval(o), d),
        Section::OrientedEllipses(items) => Section::OrientedEllipses(
            items
                .into_iter()
                .map(|(o, angle)| (map_oval(o), -angle))
                .collect(),
        ),
        Section::NotchedRect(rect, o) => Section::NotchedRect(map_rect(rect), map_oval(o)),
        Section::RectUnion(rect, o) => Section::RectUnion(map_rect(rect), map_oval(o)),
        Section::EllipticRegion { outer, inner, clip } => Section::EllipticRegion {
            outer: map_oval(outer),
            inner: inner.map(map_oval),
            clip: clip.map(map_rect),
        },
        Section::PeriodicSpline(mut pts) => {
            for p in &mut pts {
                *p = map_pt(*p);
            }
            pts.reverse();
            Section::PeriodicSpline(pts)
        }
        Section::SplinePath(runs) => Section::SplinePath(
            runs.into_iter()
                .rev()
                .map(|r| crate::ir::PathRun {
                    points: r.points.into_iter().rev().map(map_pt).collect(),
                    smooth_start: r.smooth_end,
                    smooth_end: r.smooth_start,
                    centripetal: r.centripetal,
                    arc: r.arc.map(|a| crate::ir::ArcRun {
                        center: map_pt(a.center),
                        radius: a.radius,
                        start: map_angle(a.start + a.sweep),
                        sweep: a.sweep,
                    }),
                })
                .collect(),
        ),
        Section::Contours(islands) => Section::Contours(
            islands
                .into_iter()
                .map(|island| {
                    island
                        .into_iter()
                        .map(|lp| {
                            lp.into_iter()
                                .rev()
                                .map(|edge| match edge {
                                    crate::ir::Edge::Line(a, b) => {
                                        crate::ir::Edge::Line(map_pt(b), map_pt(a))
                                    }
                                    crate::ir::Edge::Arc {
                                        center,
                                        radius,
                                        start,
                                        sweep,
                                    } => crate::ir::Edge::Arc {
                                        center: map_pt(center),
                                        radius,
                                        start: map_angle(start + sweep),
                                        sweep,
                                    },
                                    other => other,
                                })
                                .collect()
                        })
                        .collect()
                })
                .collect(),
        ),
        other => other,
    }
}

fn support_position(
    face: &FaceRef,
    first: Option<&SweepFeature>,
    following: &[Operation],
    reversed: &BTreeSet<String>,
    drills: Option<crate::step::DrillPoints<'_>>,
    witness: Option<[f64; 3]>,
    cache: &mut crate::step::SupportCache,
) -> Result<(String, Plane, f64, bool)> {
    let first = first.ok_or_else(|| Error::model("missing stock for support"))?;
    let key = if face.role == "floor" {
        floor_key(face, following, reversed)?
    } else {
        format!("{}.{}", face.feature, face.role)
    };
    let f = cache.plane(first, following, &key, drills, witness)?;
    let (plane, w, top) =
        principal_support(&f).ok_or_else(|| Error::model("expected a principal support plane"))?;
    Ok((key, plane, w, top))
}

fn principal_support(frame: &Frame) -> Option<(Plane, f64, bool)> {
    for plane in [Plane::Xy, Plane::Xz, Plane::Yz] {
        let [x, y, z] = plane.local(frame.z);
        if x.hypot(y) < 1e-10 {
            return Some((plane, plane.local(frame.origin)[2], z > 0.));
        }
    }
    None
}

// Orthogonally project the chosen world point (or the world origin)
// onto the resolved plane. Its orientation comes from the existing
// feature and support, never from the position of the anchor.
fn project_sketch_frame(mut frame: Frame, anchor: [f64; 3]) -> Result<Frame> {
    // A cardinal projection is an exact coordinate replacement. Never
    // subtract a distant normal coordinate and then add it back.
    if let Some(axis) =
        (0..3).find(|&i| frame.z[i].abs() == 1. && (0..3).all(|j| i == j || frame.z[j] == 0.))
    {
        let normal = frame.origin[axis];
        frame.origin = anchor;
        frame.origin[axis] = normal;
        return Ok(frame);
    }
    let dot =
        |a: [f64; 3], b: [f64; 3]| -> f64 { a[0].mul_add(b[0], a[1].mul_add(b[1], a[2] * b[2])) };
    let delta = std::array::from_fn(|i| frame.origin[i] - anchor[i]);
    let d = dot(delta, frame.z);
    let projected = std::array::from_fn(|i| d.mul_add(frame.z[i], anchor[i]));
    // An oblique projection uses subtraction, a dot product, and a
    // scaled addition. Reject unresolved cancellation in its normal
    // coordinate, rather than silently locating a sketch off-plane.
    // Zero normal coefficients impose no precision constraint on an
    // otherwise large tangential coordinate.
    let error_scale = (0..3)
        .map(|i| frame.z[i].abs() * (delta[i].abs() + anchor[i].abs() + (d * frame.z[i]).abs()))
        .sum::<f64>()
        + d.abs();
    let residual = dot(
        std::array::from_fn(|i| projected[i] - frame.origin[i]),
        frame.z,
    )
    .abs();
    if !error_scale.is_finite()
        || !residual.is_finite()
        || residual + 32. * f64::EPSILON * error_scale > springrep::tol::LINEAR
    {
        return Err(Error::model(
            "oblique sketch anchor projection cannot resolve the support plane",
        ));
    }
    frame.origin = projected;
    Ok(frame)
}

struct HistoryResult<'c> {
    first: SweepFeature,
    first_span: Option<usize>,
    following: Vec<Operation>,
    op_spans: Vec<Option<usize>>,
    metadata: crate::ir::Metadata,
    reversed: BTreeSet<String>,
    cache: crate::step::SupportCache<'c>,
    frame_side_keys: BTreeMap<(String, String), String>,
}
fn history<'a, 'c>(
    part: &'a Part,
    env: &mut Env,
    mut special: Special<'a>,
    overrides: &Overrides,
    parameters: &mut Vec<Parameter>,
    loader: Option<&mut imports::Loader<'_>>,
    incremental: Option<&'c mut crate::cache::IncrementalCache>,
) -> Result<HistoryResult<'c>> {
    env.version = part.version;
    let mut reversed = BTreeSet::new();
    let mut cache = crate::step::SupportCache::with_incremental(part.version, incremental);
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
    let mut sketch_supports = BTreeMap::new();
    let mut svg_files = BTreeMap::new();
    let mut placed = BTreeMap::new();
    let mut features = BTreeMap::<String, (Plane, f64, f64)>::new();
    let mut names = std::collections::BTreeSet::new();
    let mut first = None;
    let mut first_span = None;
    let mut following = vec![];
    let mut op_spans = vec![];
    let mut edge_bindings: BTreeMap<String, Vec<EdgeSet<[f64; 3]>>> = BTreeMap::new();
    let ordered_scope = part.has_ordered_declarations();
    let imported_alias = |id: &str| ordered_scope && part.imports.iter().any(|i| i.alias == id);
    let len = |v: &Option<Expr>, env: &Env| {
        v.as_ref()
            .map(|e| length(e, env))
            .transpose()
            .map(|n| n.unwrap_or(0.))
    };
    let eval_scale = |s: &Option<ImportScale>, env: &Env| -> Result<Option<[f64; 3]>> {
        let Some(spec) = s else {
            return Ok(None);
        };
        let [sx, sy, sz] = match spec {
            ImportScale::Axes(arr) => [
                scalar(&arr[0], env)?,
                scalar(&arr[1], env)?,
                scalar(&arr[2], env)?,
            ],
            ImportScale::Uniform(e) => {
                if let ExprKind::Reference(id) = &e.kind
                    && !env.contains_key(id)
                    && env.contains_key(&format!("{id}.x"))
                    && env.contains_key(&format!("{id}.y"))
                    && env.contains_key(&format!("{id}.z"))
                {
                    let axis = |suffix: &str| {
                        let ref_expr = Expr {
                            span: e.span.clone(),
                            kind: ExprKind::Reference(format!("{id}.{suffix}")),
                        };
                        scalar(&ref_expr, env)
                    };
                    [axis("x")?, axis("y")?, axis("z")?]
                } else {
                    let v = scalar(e, env)?;
                    [v, v, v]
                }
            }
        };
        if !sx.is_finite() || !sy.is_finite() || !sz.is_finite() || sx <= 0. || sy <= 0. || sz <= 0.
        {
            return Err(Error::model(
                "import scale factors must be positive finite numbers",
            ));
        }
        Ok(Some([sx, sy, sz]))
    };
    const MAX_EDGE_SETS: usize = 256;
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
                        sweep_dir: 0,
                        motion: Motion::Linear,
                        op: Boolean::Add,
                        support: None,
                    })));
                }
                Statement::LetEdges(id, terms) => {
                    if env.contains_key(id)
                        || env.contains_key(&format!("{id}.x"))
                        || env.contains_key(&format!("{id}.0.x"))
                        || special.world.contains_key(id)
                        || special.grids.contains_key(id)
                        || special.formulas.contains_key(id)
                        || edge_bindings.contains_key(id)
                    {
                        return Err(Error::model(format!("duplicate binding {id}")));
                    }
                    let mut expanded = Vec::new();
                    for term in terms {
                        match term {
                            EdgeTerm::Alias(alias) => {
                                let Some(sets) = edge_bindings.get(alias) else {
                                    return Err(Error::model(format!(
                                        "unknown edge selection {alias}"
                                    )));
                                };
                                if expanded.len() + sets.len() > MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                expanded.extend(sets.iter().cloned());
                            }
                            EdgeTerm::Set(set) => {
                                if expanded.len() >= MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                expanded.push(eval_edge_set(
                                    set,
                                    id,
                                    env,
                                    first.as_ref(),
                                    &following,
                                    &names,
                                    &reversed,
                                    &sketches,
                                    &sketch_supports,
                                    &svg_files,
                                    &special.formulas,
                                )?);
                            }
                        }
                    }
                    edge_bindings.insert(id.clone(), expanded);
                }
                Statement::DraftFaces {
                    name,
                    faces,
                    angle,
                    neutral,
                } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("draft requires stock and a unique name"));
                    }
                    let radians = typed(angle, env, ParameterType::Angle)?.to_radians();
                    if !radians.is_finite()
                        || radians == 0.0
                        || radians.abs() >= std::f64::consts::FRAC_PI_2
                    {
                        return Err(Error::model(
                            "expected a nonzero draft angle below 90 degrees",
                        ));
                    }
                    let frame = match neutral {
                        DraftNeutral::Xy(z) => Frame {
                            origin: [0., 0., length(z, env)?],
                            x: [1., 0., 0.],
                            z: [0., 0., 1.],
                        },
                        DraftNeutral::Frame(frame_name) => {
                            let def = part
                                .frames
                                .iter()
                                .find(|f| f.name == *frame_name)
                                .ok_or_else(|| {
                                    Error::model(format!("unknown draft frame {frame_name}"))
                                })?;
                            explicit_frame(&def.definition, env)?
                        }
                    };
                    let mut targets = Vec::with_capacity(faces.len());
                    for f in faces {
                        targets.push(eval_face_target(
                            f,
                            env,
                            first.as_ref(),
                            &names,
                            &reversed,
                            &following,
                            &sketches,
                            &sketch_supports,
                            &svg_files,
                            &special.formulas,
                        )?);
                    }
                    names.insert(name.clone());
                    following.push(Operation::DraftFaces {
                        name: name.clone(),
                        faces: targets,
                        radians,
                        neutral: frame,
                    });
                }
                Statement::OffsetFaces { name, faces, by } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("offset requires stock and a unique name"));
                    }
                    let by = length(by, env)?;
                    let mut targets = Vec::with_capacity(faces.len());
                    for f in faces {
                        targets.push(eval_face_target(
                            f,
                            env,
                            first.as_ref(),
                            &names,
                            &reversed,
                            &following,
                            &sketches,
                            &sketch_supports,
                            &svg_files,
                            &special.formulas,
                        )?);
                    }
                    names.insert(name.clone());
                    following.push(Operation::OffsetFaces {
                        name: name.clone(),
                        faces: targets,
                        by,
                    });
                }
                Statement::MoveFaces { name, faces, by } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("move requires stock and a unique name"));
                    }
                    let by = xyz(by, env)?;
                    let mut targets = Vec::with_capacity(faces.len());
                    for f in faces {
                        targets.push(eval_face_target(
                            f,
                            env,
                            first.as_ref(),
                            &names,
                            &reversed,
                            &following,
                            &sketches,
                            &sketch_supports,
                            &svg_files,
                            &special.formulas,
                        )?);
                    }
                    names.insert(name.clone());
                    following.push(Operation::MoveFaces {
                        name: name.clone(),
                        faces: targets,
                        by,
                    });
                }
                Statement::DeleteFaces { name, faces } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("delete requires stock and a unique name"));
                    }
                    let mut targets = Vec::with_capacity(faces.len());
                    for f in faces {
                        targets.push(eval_face_target(
                            f,
                            env,
                            first.as_ref(),
                            &names,
                            &reversed,
                            &following,
                            &sketches,
                            &sketch_supports,
                            &svg_files,
                            &special.formulas,
                        )?);
                    }
                    names.insert(name.clone());
                    following.push(Operation::DeleteFaces {
                        name: name.clone(),
                        faces: targets,
                    });
                }
                Statement::Thread {
                    name,
                    target,
                    from,
                    pitch,
                    left,
                    depth,
                    angle,
                    root,
                    turns,
                    starts,
                } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("thread requires stock and a unique name"));
                    }
                    let target_face = eval_face_target(
                        target,
                        env,
                        first.as_ref(),
                        &names,
                        &reversed,
                        &following,
                        &sketches,
                        &sketch_supports,
                        &svg_files,
                        &special.formulas,
                    )?;
                    let from_face = from
                        .as_ref()
                        .map(|f| {
                            eval_face_target(
                                f,
                                env,
                                first.as_ref(),
                                &names,
                                &reversed,
                                &following,
                                &sketches,
                                &sketch_supports,
                                &svg_files,
                                &special.formulas,
                            )
                        })
                        .transpose()?;
                    let pitch_mm = length(pitch, env)?;
                    if !pitch_mm.is_finite() || pitch_mm <= 0. {
                        return Err(Error::model(format!(
                            "thread {name} requires positive pitch"
                        )));
                    }
                    let depth_mm = depth.as_ref().map(|e| length(e, env)).transpose()?;
                    if let Some(d) = depth_mm
                        && (!d.is_finite() || d <= 0.)
                    {
                        return Err(Error::model(format!(
                            "thread {name} requires positive depth"
                        )));
                    }
                    let angle_rad = angle
                        .as_ref()
                        .map(|e| typed(e, env, ParameterType::Angle).map(f64::to_radians))
                        .transpose()?;
                    if let Some(a) = angle_rad
                        && (!a.is_finite() || a <= 0. || a >= std::f64::consts::PI)
                    {
                        return Err(Error::model(format!(
                            "thread {name} flank angle must be strictly between 0 and 180 deg"
                        )));
                    }
                    let root_mm = root.as_ref().map(|e| length(e, env)).transpose()?;
                    if let Some(r) = root_mm
                        && (!r.is_finite() || r < 0.)
                    {
                        return Err(Error::model(format!(
                            "thread {name} root width must be nonnegative"
                        )));
                    }
                    let turns_val = turns.as_ref().map(|e| scalar(e, env)).transpose()?;
                    if let Some(t) = turns_val
                        && (!t.is_finite() || t <= 0.)
                    {
                        return Err(Error::model(format!(
                            "thread {name} turns must be positive"
                        )));
                    }
                    let starts_val = if let Some(s) = starts {
                        let count = typed(s, env, ParameterType::Count)?;
                        if count.fract() != 0. || !(1. ..=16.).contains(&count) {
                            return Err(Error::model(format!(
                                "thread {name} starts must be an integer in 1..=16"
                            )));
                        }
                        count as usize
                    } else {
                        1
                    };
                    let alpha = angle_rad.unwrap_or(std::f64::consts::FRAC_PI_3);
                    let tan_half = (alpha * 0.5).tan();
                    let d = depth_mm.unwrap_or(5. * pitch_mm / (16. * tan_half));
                    let w_root = root_mm.unwrap_or_else(|| {
                        (0.94 * pitch_mm - 2. * d * tan_half).clamp(0.0, 0.125 * pitch_mm)
                    });
                    let w_open = w_root + 2. * d * tan_half;
                    if !w_open.is_finite()
                        || w_open <= springrep::tol::LINEAR
                        || w_open >= pitch_mm - 1e-4
                    {
                        return Err(Error::model(format!(
                            "thread {name} groove width ({w_open:.3} mm) must be strictly less than pitch ({pitch_mm:.3} mm)"
                        )));
                    }
                    names.insert(name.clone());
                    following.push(Operation::Thread {
                        name: name.clone(),
                        target: target_face,
                        from: from_face,
                        pitch: pitch_mm,
                        left: *left,
                        depth: depth_mm,
                        angle_rad,
                        root: root_mm,
                        turns: turns_val,
                        starts: starts_val,
                    });
                }
                Statement::VariableFillet {
                    name,
                    edges,
                    radii,
                    points,
                } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model(
                            "variable fillet requires stock and a unique name",
                        ));
                    }
                    let mut selected = Vec::new();
                    for term in edges {
                        match term {
                            EdgeTerm::Alias(alias) => {
                                let Some(sets) = edge_bindings.get(alias) else {
                                    return Err(Error::model(format!(
                                        "unknown edge selection {alias}"
                                    )));
                                };
                                if selected.len() + sets.len() > MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                selected.extend(sets.iter().cloned());
                            }
                            EdgeTerm::Set(set) => {
                                if selected.len() >= MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                selected.push(eval_edge_set(
                                    set,
                                    name,
                                    env,
                                    first.as_ref(),
                                    &following,
                                    &names,
                                    &reversed,
                                    &sketches,
                                    &sketch_supports,
                                    &svg_files,
                                    &special.formulas,
                                )?);
                            }
                        }
                    }
                    let mut eval_radii = Vec::with_capacity(radii.len());
                    for r in radii {
                        let v = length(r, env)?;
                        if !v.is_finite() || v <= 0. {
                            return Err(Error::model("variable fillet requires positive radii"));
                        }
                        eval_radii.push(v);
                    }
                    let mut eval_points = Vec::with_capacity(points.len());
                    for p in points {
                        eval_points.push(xyz(p, env)?);
                    }
                    names.insert(name.clone());
                    following.push(Operation::VariableFillet {
                        name: name.clone(),
                        edges: selected,
                        radii: eval_radii,
                        points: eval_points,
                    });
                }
                Statement::FullRound {
                    name,
                    sides,
                    middle,
                } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("full round requires stock and a unique name"));
                    }
                    let side_a = eval_face_target(
                        &sides[0],
                        env,
                        first.as_ref(),
                        &names,
                        &reversed,
                        &following,
                        &sketches,
                        &sketch_supports,
                        &svg_files,
                        &special.formulas,
                    )?;
                    let side_b = eval_face_target(
                        &sides[1],
                        env,
                        first.as_ref(),
                        &names,
                        &reversed,
                        &following,
                        &sketches,
                        &sketch_supports,
                        &svg_files,
                        &special.formulas,
                    )?;
                    let mid = eval_face_target(
                        middle,
                        env,
                        first.as_ref(),
                        &names,
                        &reversed,
                        &following,
                        &sketches,
                        &sketch_supports,
                        &svg_files,
                        &special.formulas,
                    )?;
                    names.insert(name.clone());
                    following.push(Operation::FullRound {
                        name: name.clone(),
                        sides: [side_a, side_b],
                        middle: mid,
                    });
                }
                Statement::ChamferAlong {
                    name,
                    edges,
                    first: d1,
                    second: d2,
                    angle,
                    along,
                } => {
                    if first.is_none() || names.contains(name) {
                        return Err(Error::model("chamfer requires stock and a unique name"));
                    }
                    let d1_val = length(d1, env)?;
                    if !d1_val.is_finite() || d1_val <= 0. {
                        return Err(Error::model("expected positive chamfer distance"));
                    }
                    let d2_val = d2
                        .as_ref()
                        .map(|e| {
                            let v = length(e, env)?;
                            if !v.is_finite() || v <= 0. {
                                return Err(Error::model("expected positive chamfer distance"));
                            }
                            Ok(v)
                        })
                        .transpose()?;
                    let angle_rad = angle
                        .as_ref()
                        .map(|e| {
                            let rad = typed(e, env, ParameterType::Angle)?.to_radians();
                            if !rad.is_finite() || !(0.0 < rad && rad < std::f64::consts::FRAC_PI_2)
                            {
                                return Err(Error::model(
                                    "expected a positive chamfer angle below 90 degrees",
                                ));
                            }
                            Ok(rad)
                        })
                        .transpose()?;
                    let mut selected = Vec::new();
                    for term in edges {
                        match term {
                            EdgeTerm::Alias(alias) => {
                                let Some(sets) = edge_bindings.get(alias) else {
                                    return Err(Error::model(format!(
                                        "unknown edge selection {alias}"
                                    )));
                                };
                                if selected.len() + sets.len() > MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                selected.extend(sets.iter().cloned());
                            }
                            EdgeTerm::Set(set) => {
                                if selected.len() >= MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                selected.push(eval_edge_set(
                                    set,
                                    name,
                                    env,
                                    first.as_ref(),
                                    &following,
                                    &names,
                                    &reversed,
                                    &sketches,
                                    &sketch_supports,
                                    &svg_files,
                                    &special.formulas,
                                )?);
                            }
                        }
                    }
                    let along_target = eval_face_target(
                        along,
                        env,
                        first.as_ref(),
                        &names,
                        &reversed,
                        &following,
                        &sketches,
                        &sketch_supports,
                        &svg_files,
                        &special.formulas,
                    )?;
                    names.insert(name.clone());
                    following.push(Operation::ChamferAlong {
                        name: name.clone(),
                        edges: selected,
                        first: d1_val,
                        second: d2_val,
                        angle_rad,
                        along: along_target,
                    });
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
                    if grid_section(points, None).is_ok() {
                        let (frame, section) = grid_section(points, Some(dir)).map_err(|e| {
                            Error::model(e.message().replace("skin", "surface cut"))
                        })?;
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
                            sweep_dir: 0,
                            motion: Motion::PlacedBore(frame),
                            op: Boolean::Cut,
                            support: None,
                        })));
                    } else {
                        following.push(Operation::Sweep(Box::new(SweepFeature {
                            feature: name.clone(),
                            sketch: grid.clone(),
                            profile: grid.clone(),
                            section: Section::Contours(vec![]),
                            plane: Plane::Xy,
                            base: 0.,
                            height: 0.,
                            sweep_dir: 0,
                            motion: Motion::CurvedSurfaceCut {
                                rows: points.clone(),
                                toward: dir,
                            },
                            op: Boolean::Cut,
                            support: None,
                        })));
                    }
                }
                Statement::Skin {
                    name,
                    grid,
                    thickness,
                    cut,
                    inside,
                } => {
                    if *cut && first.is_none() {
                        return Err(Error::model("skin cut requires stock"));
                    }
                    let points = special
                        .grids
                        .get(grid)
                        .ok_or_else(|| Error::model("unknown skin grid"))?;
                    let height = length(thickness, env)?;
                    if height <= 0. || !names.insert(name.clone()) {
                        return Err(Error::model("invalid skin feature or thickness"));
                    }
                    let f = if let Ok((frame, section)) = grid_section(points, None) {
                        SweepFeature {
                            feature: name.clone(),
                            sketch: grid.clone(),
                            profile: grid.clone(),
                            section,
                            plane: Plane::Xy,
                            // grid_section points along inner × outer, the negative
                            // normal for the grid's outer-then-inner parameter order.
                            base: if *inside || part.version == crate::LanguageVersion::V3 {
                                0.
                            } else {
                                -height / 2.
                            },
                            height,
                            sweep_dir: 0,
                            motion: Motion::Placed(frame),
                            op: if *cut { Boolean::Cut } else { Boolean::Add },
                            support: None,
                        }
                    } else {
                        let (thick_front, thick_back) =
                            if *inside || part.version == crate::LanguageVersion::V3 {
                                (height, 0.)
                            } else {
                                (height / 2., height / 2.)
                            };
                        SweepFeature {
                            feature: name.clone(),
                            sketch: grid.clone(),
                            profile: grid.clone(),
                            section: Section::Contours(vec![]),
                            plane: Plane::Xy,
                            base: 0.,
                            height,
                            sweep_dir: 0,
                            motion: Motion::CurvedSkin {
                                rows: points.clone(),
                                thick_front,
                                thick_back,
                            },
                            op: if *cut { Boolean::Cut } else { Boolean::Add },
                            support: None,
                        }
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
                    load_sketch_svgs(&d.outline, &special.formulas, &mut loader, &mut svg_files)?;
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: d.outline.name.clone(),
                        profile: name.clone(),
                        section: planar::section(&d.outline, env, &special.formulas, &svg_files)?,
                        plane: Plane::Xy,
                        base: origin[2] - height * 0.5,
                        height,
                        sweep_dir: 0,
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
                Statement::SewGrid { name, grid, cut } => {
                    if (*cut && first.is_none()) || !names.insert(name.clone()) {
                        return Err(Error::model("sew requires a unique name and existing stock for cutting"));
                    }
                    let rows = special.grids.get(grid).ok_or_else(|| Error::model("unknown sew grid"))?;
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: grid.clone(),
                        profile: grid.clone(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        sweep_dir: 0,
                        motion: Motion::SewGrid {
                            rows: rows.clone(),
                            periodic_plot: special.periodic_plots.contains(grid),
                        },
                        op: if *cut { Boolean::Cut } else { Boolean::Add },
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)))
                    }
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
                        let (a, b, kind) = plot_bounds(&range[0], &range[1], &local)?;
                        let n = typed(&range[2], &local, ParameterType::Count)? as usize;
                        if !(4..=512).contains(&n) || a >= b {
                            return Err(Error::model("invalid plot range"));
                        }
                        (0..n)
                            .map(|i| {
                                let t = a + (b - a) * i as f64 / (n - 1) as f64;
                                local.insert(var.clone(), parameter(t, kind)?);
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
                                load_sketch_svgs(
                                    &slab.outline,
                                    &special.formulas,
                                    &mut loader,
                                    &mut svg_files,
                                )?;
                                let g = slab_geometry(slab, env, &special.formulas, &svg_files)?;
                                let blend = g.blend.unwrap_or(default);
                                if g.turn == [0.; 3] && g.at == [0.; 3] && !g.pair {
                                    SculptOp::Slab {
                                        section: Box::new(g.section),
                                        height: g.height,
                                        radius: g.radius,
                                        plane: g.plane,
                                        blend,
                                    }
                                } else {
                                    SculptOp::Paint(crate::ir::Brush {
                                        origin: g.at,
                                        slab: Some(Box::new(BrushSlab {
                                            section: g.section,
                                            plane: g.plane,
                                            height: g.height,
                                            radius: g.radius,
                                        })),
                                        pair: g.pair,
                                        children: vec![],
                                        stations: vec![],
                                        turn: g.turn,
                                        by: None,
                                        blend,
                                    })
                                }
                            }
                            SculptItem::SharpCut(item, blend) => {
                                let blend = blend.as_ref().map(|e| length(e, env)).transpose()?.unwrap_or(default);
                                if empty || blend != 0. {
                                    return Err(Error::model("single-brush sculpt cut requires preceding material and zero cut blend"));
                                }
                                if let SculptItem::Slab(slab) = item.as_ref()
                                    && !matches!(slab.outline.profiles.as_slice(), [(_, Profile::Rect(..) | Profile::Circle(..))])
                                {
                                    return Err(Error::model("unsupported sharp slab cutter outline"));
                                }
                                load_sculpt_svgs(item, &special.formulas, &mut loader, &mut svg_files)?;
                                let brush = resolve_brush(item, env, &special.formulas, &svg_files, 0., 0, &mut budget)?;
                                if brush.blend != 0. || brush.by.is_some() || !brush.children.is_empty() {
                                    return Err(Error::model("unsupported sharp sculpt cutter modifier"));
                                }
                                SculptOp::SharpCut(brush)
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
                                load_sculpt_svgs(
                                    item,
                                    &special.formulas,
                                    &mut loader,
                                    &mut svg_files,
                                )?;
                                let b = resolve_brush(
                                    item,
                                    env,
                                    &special.formulas,
                                    &svg_files,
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
                        load_sketch_svgs(
                            &slab.outline,
                            &special.formulas,
                            &mut loader,
                            &mut svg_files,
                        )?;
                        let g = slab_geometry(slab, env, &special.formulas, &svg_files)?;
                        (g.section, g.height, Some(g.radius), g.plane)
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
                        sweep_dir: 0,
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
                    let max_import_bytes = loader.as_deref().and_then(|l| l.max_import_bytes);
                    let data = imports::step_file(
                        root.ok_or_else(|| Error::model("STEP requires path"))?,
                        path,
                        max_import_bytes,
                    )?;
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        sweep_dir: 0,
                        motion: Motion::StepFile(data, *sew),
                        op: Boolean::Add,
                        support: None,
                    });
                }
                Statement::StepStock {
                    name,
                    path,
                    origin,
                    scale,
                    thick,
                    side,
                } => {
                    if !names.insert(name.clone()) {
                        return Err(Error::model(format!("duplicate feature {name}")));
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
                    let scale = eval_scale(scale, env)?;
                    let max_import_bytes = loader.as_deref().and_then(|l| l.max_import_bytes);
                    let data = imports::step_file(
                        root.ok_or_else(|| Error::model("STEP requires path"))?,
                        path,
                        max_import_bytes,
                    )?;
                    let motion = if let Some(thick_expr) = thick {
                        let t = length(thick_expr, env)?;
                        if !t.is_finite() || t <= 0. {
                            return Err(Error::model(
                                "import thickness must be a positive finite length",
                            ));
                        }
                        let (thick_front, thick_back) = match side {
                            Some(ThickSide::Inside) => (0., t),
                            Some(ThickSide::Outside) => (t, 0.),
                            Some(ThickSide::Both) | None => (t / 2., t / 2.),
                        };
                        Motion::StepSheet {
                            data,
                            origin: pose.map(Box::new),
                            scale,
                            thick_front,
                            thick_back,
                        }
                    } else {
                        match scale {
                            Some(s) => Motion::StepStockScaled {
                                data,
                                origin: pose.map(Box::new),
                                scale: s,
                            },
                            None => Motion::StepStock(data, pose.map(Box::new)),
                        }
                    };
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        sweep_dir: 0,
                        motion,
                        op: Boolean::Add,
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)));
                    }
                }
                Statement::Mesh {
                    name,
                    path,
                    origin,
                    scale,
                } => {
                    if first.is_some() || !names.insert(name.clone()) {
                        return Err(Error::model("mesh import requires empty stock"));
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
                    let scale = eval_scale(scale, env)?;
                    if pose.as_ref().is_some_and(|f| !is_identity_frame(f))
                        || scale.is_some_and(|s| s.iter().any(|&v| (v - 1.).abs() > 1e-12))
                    {
                        return Err(Error::model(
                            "mesh import does not support non-identity origin or scale",
                        ));
                    }
                    let max_import_bytes = loader.as_deref().and_then(|l| l.max_import_bytes);
                    let max_stl_triangles = loader.as_deref().and_then(|l| l.max_stl_triangles);
                    let facets = imports::stl(
                        root.ok_or_else(|| Error::model("mesh requires path"))?,
                        path,
                        max_import_bytes,
                        max_stl_triangles,
                    )?;
                    first = Some(SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane: Plane::Xy,
                        base: 0.,
                        height: 0.,
                        sweep_dir: 0,
                        motion: Motion::Mesh(facets),
                        op: Boolean::Add,
                        support: None,
                    });
                }
                Statement::Import {
                    name,
                    source: id,
                    origin,
                    scale,
                } => {
                    if !names.insert(name.clone()) {
                        return Err(Error::model(format!("duplicate feature {name}")));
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
                    let scale = eval_scale(scale, env)?;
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
                    let (model, solid, sib_warnings) = loader
                        .as_deref_mut()
                        .ok_or_else(|| Error::model("import requires a path"))?
                        .geometry(file, args)?
                        .into_parts_and_warnings();
                    let op_sib_warnings = sib_warnings
                        .into_iter()
                        .skip(model.metadata.warnings.len())
                        .map(|w| w.message)
                        .collect();
                    cache.insert_sibling(&model, solid, op_sib_warnings);
                    if !model.pmi.is_empty() {
                        return Err(Error::model("cannot flatten imported PMI"));
                    }
                    let plane = if first.is_none() && pose.is_none() && scale.is_none() {
                        model.first.plane
                    } else {
                        Plane::Xy
                    };
                    let motion = if pose.is_some() || scale.is_some() {
                        Motion::ImportedScaled {
                            model: Box::new(model),
                            origin: pose.map(Box::new),
                            scale,
                        }
                    } else {
                        Motion::Imported(Box::new(model))
                    };
                    let f = SweepFeature {
                        feature: name.clone(),
                        sketch: String::new(),
                        profile: String::new(),
                        section: Section::Contours(vec![]),
                        plane,
                        base: 0.,
                        height: 0.,
                        sweep_dir: 0,
                        motion,
                        op: Boolean::Add,
                        support: None,
                    };
                    if first.is_none() {
                        first = Some(f);
                    } else {
                        following.push(Operation::Sweep(Box::new(f)));
                    }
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
                Statement::FrameCut(name, frame_name) => {
                    if first.is_none() || !names.insert(name.clone()) {
                        return Err(Error::model("expected frame cut with solid stock"));
                    }
                    let def = part.frames.iter().find(|f| f.name == *frame_name)
                        .ok_or_else(|| Error::model(format!("unknown cut frame {frame_name}")))?;
                    let frame = explicit_frame(&def.definition, env)?;
                    following.push(Operation::FrameCut { name: name.clone(), frame });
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
                    if tools.contains_key(id) {
                        return Err(Error::model("duplicate tool"));
                    }
                    let requested: Vec<_> = part.qualified_placement_members.iter().filter(|(alias, _)| alias == id).map(|(_, member)| member.as_str()).collect();
                    if !requested.is_empty() {
                        ensure_binding_available(id, env, &special)?;
                        loader.as_deref_mut()
                            .ok_or_else(|| Error::model("tool requires source path"))?
                            .placement_declarations(id, file, &overrides, env, &requested)?;
                    }
                    tools.insert(id, (file, overrides));
                }
                Statement::CutTool {
                    name,
                    source: id,
                    pose,
                    outside,
                } => {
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
                    let (tool, solid, sib_warnings) = loader
                        .as_deref_mut()
                        .ok_or_else(|| Error::model("tool requires source path"))?
                        .geometry(file, overrides)?
                        .into_parts_and_warnings();
                    let op_sib_warnings = sib_warnings
                        .into_iter()
                        .skip(tool.metadata.warnings.len())
                        .map(|w| w.message)
                        .collect();
                    cache.insert_sibling(&tool, solid, op_sib_warnings);
                    following.push(Operation::CutTool {
                        name: name.clone(),
                        tool: Box::new(tool),
                        pose: pose.as_ref().map(|p| explicit_frame(p, env)).transpose()?,
                        op: if *outside {
                            Boolean::Intersect
                        } else {
                            Boolean::Cut
                        },
                    });
                }
                Statement::Mass(expr) => {
                    env.mass_g = Some(declared_mass(expr, env)?);
                }
                Statement::Parameter(b) => {
                    if imported_alias(&b.name) || (part.qualified_placement_members.iter().any(|(alias, _)| alias == &b.name) && tools.contains_key(&b.name)) {
                        return Err(Error::model(format!("duplicate binding {}", b.name)).with_byte(b.value.span.start));
                    }
                    if parameters.iter().any(|p| p.name == b.name) {
                        return Err(Error::model(format!("duplicate parameter {}", b.name)));
                    }
                    parameters.push(
                        assembly_binding(env, b, overrides)?
                            .ok_or_else(|| Error::model("expected parameter"))?,
                    );
                }
                Statement::Let(id, expr) => {
                    if edge_bindings.contains_key(id) || imported_alias(id) || (part.qualified_placement_members.iter().any(|(alias, _)| alias == id) && tools.contains_key(id)) || (collection_selection(expr, env, &special) && part.imports.iter().any(|import| &import.alias == id)) {
                        return Err(Error::model(format!("duplicate binding {id}")).with_byte(expr.span.start));
                    }
                    if !bind_special(id, expr, env, &mut special)? {
                        env.insert(id.clone(), eval(expr, env)?);
                    }
                }
                Statement::Drill {
                    witness,
                    station,
                    placement: inline_place,
                    name,
                    support,
                    at,
                    diameter,
                    depth,
                    sink,
                    sink_angle,
                    bore,
                } => {
                    let qualified_side = support.role.strip_prefix("side.")
                        .filter(|query| query.starts_with(&format!("{}.edge.", support.feature)));
                    if support.role.starts_with("side.edge.") && qualified_side.is_none() {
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
                    let countersink_angle_rad = sink_angle
                        .as_ref()
                        .map(|e| typed(e, env, ParameterType::Angle).map(f64::to_radians))
                        .transpose()?;
                    if let Some(rad) = countersink_angle_rad
                        && (countersink.is_none()
                            || !rad.is_finite()
                            || rad <= 0.
                            || rad >= std::f64::consts::PI)
                    {
                        return Err(Error::model(format!("invalid countersink angle on {name}")));
                    }
                    let sink_depth = countersink.map(|d| {
                        let half =
                            countersink_angle_rad.unwrap_or(std::f64::consts::FRAC_PI_2) * 0.5;
                        (d / 2. - diameter / 2.) / half.tan()
                    });
                    if !names.insert(name.clone())
                        || diameter <= 0.
                        || depth.is_some_and(|d| d <= 0.)
                        || countersink.is_some_and(|d| {
                            let h_sink = sink_depth.unwrap_or(0.);
                            d <= diameter
                                || !h_sink.is_finite()
                                || h_sink <= springrep::tol::LINEAR
                                || depth.is_some_and(|h| h + springrep::tol::LINEAR < h_sink)
                        })
                    {
                        return Err(Error::model(format!("invalid hole pattern {name}")));
                    }
                    let world = if let Transform::Named(id) = at.as_ref() {
                        special.world.get(id)
                    } else {
                        None
                    };
                    let local_points = if !support.role.is_empty()
                        && world.is_none()
                        && !matches!(at.as_ref(), Transform::World(_))
                    {
                        Some(planar::centers(at, env)?)
                    } else {
                        None
                    };
                    let world_eval = if !support.role.is_empty()
                        && world.is_none()
                        && let Transform::World(points) = at.as_ref()
                    {
                        if points.len() > 1024 {
                            return Err(Error::model("too many hole locations"));
                        }
                        Some(
                            points
                                .iter()
                                .map(|v| xyz(v, env))
                                .collect::<Result<Vec<_>>>()?,
                        )
                    } else {
                        None
                    };
                    let drill_points = if let Some(pts) = local_points.as_deref() {
                        Some(crate::step::DrillPoints::Local(pts))
                    } else if let Some(pts) = world {
                        Some(crate::step::DrillPoints::World(pts))
                    } else {
                        world_eval.as_deref().map(crate::step::DrillPoints::World)
                    };
                    let mut witness_pt = witness.as_ref().map(|p| xyz(p, env)).transpose()?;
                    let (key, plane, start, top, placement) = if support.role.is_empty() {
                        let frame = if let Some(def) = inline_place {
                            explicit_frame(def, env)?
                        } else if let Some(w) = station {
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
                                    sweep_dir: 0,
                                    motion: Motion::PlacedBore(f),
                                    op: Boolean::Cut,
                                    support: None,
                                })));
                            }
                            return Ok(());
                        }
                        (support.feature.clone(), Plane::Xy, 0., true, Some(frame))
                    } else if let Some(query) = qualified_side {
                        if world_eval.is_none() || depth.is_some() || countersink.is_some() || counterbore.is_some() {
                            return Err(Error::model("qualified indexed side hole requires world points and a plain through drill"));
                        }
                        let keys = resolve_named_side_keys(
                            &support.feature, query, env, first.as_ref(), &following,
                            &sketches, &sketch_supports, &svg_files, &special.formulas,
                            Some("drilling support"),
                        )?;
                        let [label] = keys.as_slice() else {
                            return Err(Error::model("expected a unique planar drilling side"));
                        };
                        let key = format!("{}.{}", support.feature,label);
                        let stock = first.as_ref().ok_or_else(|| Error::model("missing stock for support"))?;
                        let frame = cache.unique_plane(stock, &following, &key)?;
                        let (plane, w, top) = principal_support(&frame)
                            .filter(|(plane, _, _)| {
                                let [a, b, z] = plane.local(frame.z);
                                a == 0. && b == 0. && z.abs() == 1.
                            })
                            .ok_or_else(|| Error::model("expected a principal drilling support plane"))?;
                        let points = world_eval.as_deref().ok_or_else(|| Error::model("qualified indexed side hole requires world points"))?;
                        let point = *points.first().ok_or_else(|| Error::model("expected drilling points"))?;
                        if points.iter().any(|&point| (plane.local(point)[2] - w).abs() > springrep::tol::LINEAR) {
                            return Err(Error::model("qualified side drilling point is outside the selected plane"));
                        }
                        // The ordinary named-face witness validator checks every
                        // centre against the same actual surviving face fragment.
                        witness_pt = Some(point);
                        (key, plane, w, top, None)
                    } else if support.role == "near" || needs_topology_support(support, &features) {
                        let (key, plane, w, top) = support_position(
                            support,
                            first.as_ref(),
                            &following,
                            &reversed,
                            drill_points,
                            witness_pt,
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
                    let mut centers = if let Some(points) = local_points {
                        points
                    } else if let Some(points) = world {
                        points
                            .iter()
                            .map(|&p| {
                                let [x, y, _] = plane.local(p);
                                [x, y]
                            })
                            .collect()
                    } else if let Some(points) = world_eval {
                        points
                            .into_iter()
                            .map(|p| {
                                let [u, v, _] = plane.local(p);
                                [u, v]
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
                            let axis = usize::from(plane == Plane::Xy);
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
                        witness: witness_pt,
                        coplanar_witness: witness.is_some()
                            && matches!(support.role.as_str(), "near" | "floor"),
                        name: name.clone(),
                        support: key,
                        plane,
                        occupied_side: placement.is_some()
                            && station.is_none()
                            && depth.is_none()
                            && countersink.is_none()
                            && counterbore.is_none(),
                        placement,
                        start,
                        top,
                        centers,
                        diameter,
                        depth,
                        countersink,
                        countersink_angle_rad,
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
                        Support::Face(face)
                            if needs_topology_support(face, &features)
                                || s.anchor.is_some()
                                || s.support_witness.is_some()
                                || face.role.starts_with("side.") =>
                        {
                            let stock = first.as_ref().ok_or_else(|| Error::model("missing stock for support"))?;
                            let (key, mut frame) = if let Some(witness) = &s.support_witness {
                                cache.witnessed_sketch_plane(
                                    stock,
                                    &following,
                                    &face.feature,
                                    xyz(witness, env)?,
                                )?
                            } else {
                                let key = if let Some(query) = face.role.strip_prefix("side.") {
                                    let keys = resolve_named_side_keys(
                                        &face.feature, query, env, first.as_ref(), &following,
                                        &sketches, &sketch_supports, &svg_files, &special.formulas,
                                        Some("sketch support"),
                                    )?;
                                    let [label] = keys.as_slice() else {
                                        return Err(Error::model("expected a unique planar sketch side"));
                                    };
                                    format!("{}.{}", face.feature, label)
                                } else if face.role == "floor" {
                                    if !finite_floor(&following, &face.feature) {
                                        return Err(Error::model("floor requires a blind cut"));
                                    }
                                    let role = if reversed.contains(&face.feature) { "start" } else { "end" };
                                    format!("{}.{role}", face.feature)
                                } else if matches!(face.role.as_str(), "start" | "end") {
                                    cap_key(face, &reversed)?.0
                                } else {
                                    format!("{}.{}", face.feature, face.role)
                                };
                                let frame = cache.plane(stock, &following, &key, None, None)?;
                                (key, frame)
                            };
                            let principal = principal_support(&frame);
                            // New projected supports use the legacy principal
                            // basis only for an actual cardinal normal.
                            let cardinal = principal.filter(|_| {
                                frame.z.iter().filter(|&&z| z.abs() == 1.).count() == 1
                                    && frame.z.iter().all(|z| *z == 0. || z.abs() == 1.)
                            });
                            let anchor = match &s.anchor {
                                Some(SketchAnchor::World(p)) => Some(xyz(p, env)?),
                                Some(SketchAnchor::Planar(p)) => {
                                    if cardinal.is_none() || [length(&p[0], env)?, length(&p[1], env)?] != [0., 0.] {
                                        return Err(Error::model("expected a world point or zero principal sketch anchor"));
                                    }
                                    None
                                }
                                None => None,
                            };
                            if let Some((plane, w, top)) = principal
                                && anchor.is_none()
                                && s.support_witness.is_none()
                                && !face.role.starts_with("side.")
                            {
                                let sign = if top { 1. } else { -1. };
                                (plane, w + sign * len(&s.offset, env)?, sign, Some(key))
                            } else {
                                if let Some((plane, _, top)) = cardinal {
                                    // Match the established right-handed physical cap basis.
                                    let x = if !top && plane != Plane::Xy { -1. } else { 1. };
                                    frame.x = plane.world([x, 0.], 0.);
                                } else if key.rsplit_once('.').is_none_or(|(_, role)| !matches!(role, "start" | "end" | "top" | "bottom")) {
                                    // Oblique sides of principal extrusions inherit the
                                    // extrusion axis as their horizontal tangent.
                                    let source = first.iter().chain(following.iter().filter_map(|op| {
                                        if let Operation::Sweep(f) = op { Some(f.as_ref()) } else { None }
                                    })).find(|f| f.feature == face.feature && f.motion == Motion::Linear)
                                        .ok_or_else(|| Error::model("unknown oriented oblique sketch side"))?;
                                    let x = source.plane.world([0., 0.], 1.);
                                    if x.into_iter().zip(frame.z).map(|(a,b)| a*b).sum::<f64>().abs() > 1e-10 {
                                        return Err(Error::model("unknown oriented oblique sketch side"));
                                    }
                                    frame.x = x;
                                }
                                let frame = project_sketch_frame(frame, anchor.unwrap_or([0.; 3]))?;
                                placed.insert(s.name.clone(), frame);
                                (Plane::Xy, len(&s.offset, env)?, 1., Some(key))
                            }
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
                                && !placed.contains_key(&s.name)
                                && face.feature == stock.feature
                                && stock.motion == Motion::Linear
                                && stock.plane == plane =>
                        {
                            Some(&stock.section)
                        }
                        _ => None,
                    };
                    // Right-handed local face frames mirror `v` on negative `xy` (`bottom`: +X,-Y)
                    // and `u` on negative `xz`/`yz` (`back`: -X,+Z; `left`: -Y,+Z), matching `hole` (#235).
                    let mirror_face = matches!(s.support, Support::Face(_)) && sign < 0.;
                    let flip_x = plane != Plane::Xy;
                    let mirrored_boundary = boundary
                        .filter(|_| mirror_face)
                        .map(|b| mirror_section(b.clone(), flip_x));
                    let effective_boundary = if mirror_face {
                        mirrored_boundary.as_ref()
                    } else {
                        boundary
                    };
                    load_sketch_svgs(s, &special.formulas, &mut loader, &mut svg_files)?;
                    let mut section = planar::supported_section(
                        s,
                        env,
                        &special.formulas,
                        effective_boundary,
                        &svg_files,
                    )?;
                    if mirror_face {
                        section = mirror_section(section, flip_x);
                    }
                    if let Some(boundary) = effective_boundary {
                        sketch_supports.insert(s.name.clone(), boundary.clone());
                    }
                    if sketches
                        .insert(s.name.clone(), (s, plane, offset, sign, support, section))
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
                    spline,
                } => {
                    let (s, plane, base, _, support, section) = sketches
                        .get(sketch)
                        .ok_or_else(|| Error::model("missing sweep section"))?;
                    let points = points
                        .iter()
                        .map(|v| xyz(v, env))
                        .collect::<Result<Vec<_>>>()?;
                    let bend = bend.as_ref().map(|e| length(e, env)).transpose()?;
                    if *spline && bend.is_some() {
                        return Err(Error::model("bend is not supported on spline sweeps"));
                    }
                    if points.len() < 2
                        || bend.is_some_and(|b| b < 0.)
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
                        sweep_dir: 0,
                        motion: Motion::Path {
                            frame,
                            points,
                            bend: bend.filter(|&b| b > 0.),
                            spline: *spline,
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
                    to,
                    op,
                } => {
                    if *op != Boolean::Add && first.is_none() {
                        return Err(Error::model("loft cut requires stock"));
                    }
                    if let Some(apex_expr) = to {
                        if *op == Boolean::Add {
                            return Err(Error::model("point loft is only supported in cuts"));
                        }
                        if sections.len() != 1 || !names.insert(name.clone()) {
                            return Err(Error::model("point loft requires one section"));
                        }
                        let id = &sections[0];
                        let (s, plane, base, _, support, section) = sketches
                            .get(id)
                            .ok_or_else(|| Error::model("missing loft sketch"))?;
                        if support.is_some() {
                            return Err(Error::model("expected independent loft plane"));
                        }
                        let mut frame = placed.get(id).cloned().unwrap_or_else(|| Frame {
                            origin: [0.; 3],
                            x: plane.world([1., 0.], 0.),
                            z: plane.world([0., 0.], 1.),
                        });
                        frame.origin = std::array::from_fn(|i| frame.origin[i] + base * frame.z[i]);
                        let apex = xyz(apex_expr, env)?;
                        let dist: f64 = (0..3)
                            .map(|i| (apex[i] - frame.origin[i]) * frame.z[i])
                            .sum();
                        if !dist.is_finite() || dist.abs() <= 1e-7 {
                            return Err(Error::model("loft apex must lie off the section plane"));
                        }
                        following.push(Operation::Sweep(Box::new(SweepFeature {
                            feature: name.clone(),
                            sketch: s.name.clone(),
                            profile: s.profile_name.clone(),
                            section: section.clone(),
                            plane: *plane,
                            base: *base,
                            height: 0.,
                            sweep_dir: 0,
                            motion: Motion::LoftToPoint { frame, apex },
                            op: *op,
                            support: None,
                        })));
                        return Ok(());
                    }
                    if !(2..=128).contains(&sections.len()) || !names.insert(name.clone()) {
                        return Err(Error::model("invalid loft"));
                    }
                    let (s, plane, base, _, _, section) = sketches
                        .get(&sections[0])
                        .ok_or_else(|| Error::model("missing loft sketch"))?;
                    let explicit = sections.iter().any(|id| placed.contains_key(id));
                    let is_single_circle = |shape: &Section| match shape {
                        Section::Circle { .. } => true,
                        Section::Contours(islands) => match islands.as_slice() {
                            [island] => match island.as_slice() {
                                [ring] => matches!(
                                    ring.as_slice(),
                                    [crate::ir::Edge::Arc { sweep, .. }]
                                        if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9
                                ),
                                _ => false,
                            },
                            _ => false,
                        },
                        _ => false,
                    };
                    let allow_tilted = *op == Boolean::Add
                        && sections.len() >= 3
                        && sections.iter().all(|id| {
                            sketches
                                .get(id)
                                .is_some_and(|(_, _, _, _, _, shape)| is_single_circle(shape))
                        });
                    let allow_tilted_polygon = *op == Boolean::Add
                        && sections.len() >= 4
                        && sections.iter().all(|id| {
                            placed.contains_key(id)
                                && sketches.get(id).is_some_and(|(_, _, _, _, _, shape)| {
                                    matches!(shape, Section::Contours(islands)
                                        if matches!(islands.as_slice(), [island]
                                            if matches!(island.as_slice(), [ring]
                                                if ring.len() >= 3 && ring.iter().all(|e| matches!(e, crate::ir::Edge::Line(..))))))
                                })
                        });
                    let mut frames = Vec::new();
                    let mut levels = Vec::new();
                    let mut heights = Vec::new();
                    let mut normal = None;
                    let mut all_parallel = true;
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
                                if !allow_tilted && !allow_tilted_polygon {
                                    return Err(Error::model(
                                        "expected parallel independent loft planes",
                                    ));
                                }
                                all_parallel = false;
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
                    if all_parallel {
                        if heights
                            .windows(2)
                            .any(|v| (v[1] - v[0]) * (end - heights[0]) <= 0.)
                        {
                            return Err(Error::model("loft sections must advance monotonically"));
                        }
                    } else if !allow_tilted_polygon {
                        for pair in frames.windows(2) {
                            let (fa, _) = &pair[0];
                            let (fb, _) = &pair[1];
                            let dot_n: f64 = fa.z.iter().zip(fb.z).map(|(a, b)| a * b).sum();
                            let step: [f64; 3] =
                                std::array::from_fn(|i| fb.origin[i] - fa.origin[i]);
                            let proj_a: f64 = step.iter().zip(fa.z).map(|(a, b)| a * b).sum();
                            let proj_b: f64 = step.iter().zip(fb.z).map(|(a, b)| a * b).sum();
                            if dot_n <= 1e-9 || proj_a <= 1e-7 || proj_b <= 1e-7 {
                                return Err(Error::model(
                                    "tilted loft sections must advance along consistent normals",
                                ));
                            }
                        }
                    }
                    let motion = if !all_parallel && allow_tilted_polygon {
                        Motion::PlacedPolygonLoft { sections: frames }
                    } else if explicit {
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
                        sweep_dir: 0,
                        motion,
                        op: *op,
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
                        .find(|f| {
                            f.feature == *feature
                                && f.profile == *profile
                                && !f.profile.is_empty()
                                && !matches!(
                                    f.motion,
                                    Motion::Imported(_)
                                        | Motion::ImportedScaled { .. }
                                        | Motion::StepStock(..)
                                        | Motion::StepStockScaled { .. }
                                        | Motion::StepSheet { .. }
                                        | Motion::Mesh(_)
                                )
                        })
                        .ok_or_else(|| Error::model("unknown offset feature or profile"))?;
                    if !matches!(&target.section,Section::Contours(items) if items.len()==1)
                        || !names.insert(name.clone())
                    {
                        return Err(Error::model(
                            "expected a single offset profile and unique feature name",
                        ));
                    }
                    let &(source, target_plane, _, target_sign, ..) = sketches
                        .get(&target.sketch)
                        .ok_or_else(|| Error::model("unknown offset sketch"))?;
                    let target_mirror = (matches!(source.support, Support::Face(_))
                        && target_sign < 0.)
                        .then_some(target_plane != Plane::Xy);
                    let side = planar::side_index(
                        source,
                        env,
                        &special.formulas,
                        &target.section,
                        *polygon,
                        *index,
                        target_mirror,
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
                        sweep_dir: 0,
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
                        if !names.contains(&open.feature) {
                            return Err(Error::model(format!("unknown feature {}", open.feature)));
                        }
                        if open.role == "floor" {
                            if let Some(positive) = following.iter().find_map(|op| match op {
                                Operation::Split { name, positive, .. }
                                    if *name == open.feature =>
                                {
                                    Some(*positive)
                                }
                                _ => None,
                            }) {
                                return Ok(if positive { "start" } else { "end" }.into());
                            }
                            if finite_floor(&following, &open.feature) {
                                return Ok(if reversed.contains(&open.feature) {
                                    "start"
                                } else {
                                    "end"
                                }
                                .into());
                            }
                            return Err(Error::model(format!(
                                "{}.floor requires a trimming split or blind cut",
                                open.feature
                            )));
                        }
                        let cap = match open.role.as_str() {
                            "left" | "right" | "front" | "back" | "top" | "bottom" => {
                                open.role.clone()
                            }
                            _ => {
                                if cap_key(open, &reversed)?.1 {
                                    "end".into()
                                } else {
                                    "start".into()
                                }
                            }
                        };
                        Ok(cap)
                    };
                    for (open, point) in open {
                        if !names.contains(&open.feature) {
                            return Err(Error::model(format!("unknown feature {}", open.feature)));
                        }
                        if let Some(p) = point {
                            witnesses.push((open.feature.clone(), xyz(p, env)?));
                            continue;
                        }
                        let opening_role = if let Some(query) = open.role.strip_prefix("side.") {
                            let keys = resolve_named_side_keys(
                                &open.feature,
                                query,
                                env,
                                first.as_ref(),
                                &following,
                                &sketches,
                                &sketch_supports,
                                &svg_files,
                                &special.formulas,
                                Some("shell opening"),
                            )?;
                            format!("label.{}", keys.join("|"))
                        } else {
                            role(open)?
                        };
                        caps.push((open.feature.clone(), opening_role));
                    }
                    let mut overrides = vec![];
                    for (face, value) in except {
                        let value = length(value, env)?;
                        if !names.contains(&face.feature) || value <= 0. {
                            return Err(Error::model("invalid shell exception"));
                        }
                        overrides.push((face.feature.clone(), role(face)?, value));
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
                    let raw: Vec<[f64; 3]> = match offsets {
                        SolidOffsets::Inline(list) => list
                            .iter()
                            .map(|offset| xyz(offset, env))
                            .collect::<Result<Vec<_>>>()?,
                        SolidOffsets::Named(id) => special
                            .world
                            .get(id)
                            .ok_or_else(|| Error::model(format!("unknown world point list {id}")))?
                            .clone(),
                    };
                    if raw.len() > 256 {
                        return Err(Error::model("solid pattern limit"));
                    }
                    let mut copies = Vec::new();
                    for p in raw {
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
                    list,
                } => {
                    if inputs.iter().any(|s| !names.contains(s)) || !names.insert(name.clone()) {
                        return Err(Error::model("invalid mirror"));
                    }
                    if *list {
                        let mut additive = BTreeSet::new();
                        if let Some(f) = &first
                            && f.op == Boolean::Add
                        {
                            additive.insert(f.feature.as_str());
                        }
                        for op in &following {
                            let is_additive = match op {
                                Operation::Sweep(f) => f.op == Boolean::Add,
                                Operation::Pattern { inputs, .. }
                                | Operation::Mirror { inputs, .. } => {
                                    !inputs.is_empty() && inputs.iter().all(|id| additive.contains(id.as_str()))
                                }
                                _ => false,
                            };
                            if is_additive {
                                additive.insert(op.feature_name());
                            }
                        }
                        if !inputs.iter().all(|id| additive.contains(id.as_str())) {
                            return Err(Error::model("mirror list requires additive sweeps or patterns"));
                        }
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
                    station_formula,
                    diameter,
                    bend,
                    cut,
                } => {
                    let points = if let Some(call) = station_formula {
                        let ExprKind::Call(id, args) = &call.kind else {
                            return Err(Error::model("expected spatial station list formula call").with_byte(call.span.start));
                        };
                        let Some((params, Profile::WorldPointList(stations), captured)) = special.formulas.get(id) else {
                            return Err(Error::model("expected spatial station list formula").with_byte(call.span.start));
                        };
                        if args.len() != params.len() || stations.len() < 2 {
                            return Err(Error::model("invalid spatial station formula arity or path length").with_byte(call.span.start));
                        }
                        let mut local = captured.clone();
                        for (param, arg) in params.iter().zip(args) {
                            local.bind_formal(param, eval(arg, env)?);
                        }
                        stations.iter().map(|station| xyz(station, &local)).collect::<Result<Vec<_>>>()?
                    } else {
                        points.iter().map(|v| xyz(v, env)).collect::<Result<Vec<_>>>()?
                    };
                    let diameter = length(diameter, env)?;
                    let bend = bend.as_ref().map(|e| length(e, env)).transpose()?;
                    // A two-point straight tube has no interior corner; accept explicit `bend: 0`.
                    let bend = if !*spline && points.len() == 2 && bend == Some(0.) {
                        None
                    } else {
                        bend
                    };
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
                        sweep_dir: 0,
                        motion: if let Some(c) = coil {
                            if bend.is_some() || bore.is_some() {
                                return Err(Error::model("unsupported coil option"));
                            }
                            coil_motion(c, part, env, diameter)?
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
                        sweep_dir: 0,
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
                    for term in edges {
                        match term {
                            EdgeTerm::Alias(alias) => {
                                let Some(sets) = edge_bindings.get(alias) else {
                                    return Err(Error::model(format!(
                                        "unknown edge selection {alias}"
                                    )));
                                };
                                if selected.len() + sets.len() > MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                selected.extend(sets.iter().cloned());
                            }
                            EdgeTerm::Set(set) => {
                                if selected.len() >= MAX_EDGE_SETS {
                                    return Err(Error::model("edge selector limit"));
                                }
                                selected.push(eval_edge_set(
                                    set,
                                    name,
                                    env,
                                    first.as_ref(),
                                    &following,
                                    &names,
                                    &reversed,
                                    &sketches,
                                    &sketch_supports,
                                    &svg_files,
                                    &special.formulas,
                                )?);
                            }
                        }
                    }
                    let along = if let Some(pair) = along {
                        let other = length(&pair.0, env)?;
                        let faces = resolve_face_group(
                            &pair.1,
                            env,
                            first.as_ref(),
                            &following,
                            &names,
                            &reversed,
                            &sketches,
                            &sketch_supports,
                            &svg_files,
                            &special.formulas,
                        )?;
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
                    let is_xy_linear = features
                        .get(feature)
                        .is_some_and(|&(plane, _, _)| plane == Plane::Xy);
                    following.push(Operation::Finish {
                        name: name.clone(),
                        feature: feature.clone(),
                        caps: caps
                            .iter()
                            .map(|c| match c.as_str() {
                                "floor" => {
                                    if reversed.contains(feature) {
                                        "start".into()
                                    } else {
                                        "end".into()
                                    }
                                }
                                "top" if is_xy_linear => "end".into(),
                                "bottom" if is_xy_linear => "start".into(),
                                "start" if reversed.contains(feature) => "end".into(),
                                "end" if reversed.contains(feature) => "start".into(),
                                other => other.to_owned(),
                            })
                            .collect(),
                        radius,
                        fillet: *fillet,
                    });
                }
                #[cfg(feature = "experimental")]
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
                    let (base, height, sweep_dir, motion) = if let Some(wrap_expr) = &decl.wrap {
                        if first.is_none() {
                            return Err(Error::model("wrap requires an existing solid"));
                        }
                        if decl.draft.is_some() {
                            return Err(Error::model("wrap cannot be combined with draft"));
                        }
                        if decl.helix.is_some()
                            || decl.axis.is_some()
                            || decl.angle.is_some()
                            || decl.at.is_some()
                        {
                            return Err(Error::model("conflicting wrap options"));
                        }
                        if decl.op == Boolean::Intersect {
                            return Err(Error::model("wrap does not support outside"));
                        }
                        if !matches!(decl.sweep, Sweep::Up) {
                            return Err(Error::model("wrap does not support both or down"));
                        }
                        if decl.from.is_some() {
                            return Err(Error::model("wrap does not support from"));
                        }
                        if support.is_some() {
                            return Err(Error::model("wrap requires a plane or frame sketch"));
                        }
                        let Some(height_expr) = &decl.height else {
                            return Err(Error::model("wrap requires positive height or depth"));
                        };
                        let h = length(height_expr, env)?;
                        if h <= 0. {
                            return Err(Error::model("wrap requires positive height or depth")
                                .with_byte(height_expr.span.start));
                        }
                        let target = match wrap_expr {
                            WrapTargetExpr::Named(face) => {
                                if face.feature == decl.name || !names.contains(&face.feature) {
                                    return Err(Error::model(format!(
                                        "unknown feature {}",
                                        face.feature
                                    )));
                                }
                                let role = match face.role.as_str() {
                                    "start" if reversed.contains(&face.feature) => "end",
                                    "end" if reversed.contains(&face.feature) => "start",
                                    other => other,
                                };
                                WrapTarget::Named {
                                    feature: face.feature.clone(),
                                    role: role.to_owned(),
                                }
                            }
                            WrapTargetExpr::Near { feature, point } => {
                                if *feature == decl.name || !names.contains(feature) {
                                    return Err(Error::model(format!(
                                        "unknown feature {feature}"
                                    )));
                                }
                                WrapTarget::Near {
                                    feature: feature.clone(),
                                    point: xyz(point, env)?,
                                }
                            }
                            WrapTargetExpr::Side {
                                feature,
                                profile,
                                member,
                            } => {
                                if *feature == decl.name || !names.contains(feature) {
                                    return Err(Error::model(format!(
                                        "unknown feature {feature}"
                                    )));
                                }
                                let query = match profile {
                                    Some(p) => format!("{p}.{member}"),
                                    None => member.clone(),
                                };
                                let labels = resolve_named_side_keys(
                                    feature,
                                    &query,
                                    env,
                                    first.as_ref(),
                                    &following,
                                    &sketches,
                                    &sketch_supports,
                                    &svg_files,
                                    &special.formulas,
                                    None,
                                )?;
                                WrapTarget::Labels {
                                    feature: feature.clone(),
                                    labels,
                                }
                            }
                        };
                        (
                            *offset,
                            h,
                            0,
                            Motion::Wrap {
                                target,
                                placement: placement.cloned().map(Box::new),
                            },
                        )
                    } else if let Some((pitch, turns, about, left)) = &decl.helix {
                        let (axis_definition, axis_name) = match about {
                            CoilAxis::Placed(p) => {
                                explicit_frame(p, env)?;
                                (Some(p.as_ref()), None)
                            }
                            CoilAxis::Named(name) => (
                                part.frames
                                    .iter()
                                    .find(|f| f.name == *name)
                                    .map(|f| &f.definition),
                                Some(name.as_str()),
                            ),
                        };
                        let (origin, axis) = match axis_definition {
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
                                match axis_name {
                                    Some("x") => [1., 0., 0.],
                                    Some("y") => [0., 1., 0.],
                                    Some("z") => [0., 0., 1.],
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
                            0,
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
                        let (mut origin, mut direction) = match axis {
                            Axis::X => ([0., at], [1., 0.]),
                            Axis::Y => ([at, 0.], [0., 1.]),
                            Axis::Line([first, second]) => {
                                if decl.at.is_some() {
                                    return Err(Error::model("a two-point revolution axis already specifies its origin"));
                                }
                                let a = [length(&first[0], env)?, length(&first[1], env)?];
                                let b = [length(&second[0], env)?, length(&second[1], env)?];
                                two_point_revolve_axis(a, b, section_reference(section))?
                            }
                            Axis::Vector(v) => {
                                let (x, y) = (scalar(&v[0], env)?, scalar(&v[1], env)?);
                                let n = x.hypot(y);
                                if n == 0. || !n.is_finite() {
                                    return Err(Error::model("invalid revolution axis"));
                                }
                                ([-y / n * at, x / n * at], [x / n, y / n])
                            }
                        };
                        let mirror_face = support.is_some() && *sign < 0.;
                        if mirror_face {
                            if *plane != Plane::Xy {
                                origin[0] = -origin[0];
                                direction[0] = -direction[0];
                            } else {
                                origin[1] = -origin[1];
                                direction[1] = -direction[1];
                            }
                        }
                        let degrees = decl
                            .angle
                            .as_ref()
                            .map(|e| typed(e, env, ParameterType::Angle))
                            .transpose()?
                            .unwrap_or(360.);
                        if matches!(axis, Axis::Line(_)) && degrees.abs() != 360. {
                            return Err(Error::model("two-point revolution axes currently support only complete turns"));
                        }
                        if degrees == 0. || degrees.abs() > 360. {
                            return Err(Error::model(
                                "turn must be nonzero and at most 360 degrees",
                            ));
                        }
                        // About local +y a positive turn carries +x toward the
                        // sketch normal (#36). Apply that convention before any
                        // placement so rigid rotations preserve the sector (#95).
                        // For mirrored face sketches, `(origin, direction)` is
                        // already mapped into the right-handed face frame, so
                        // `radians` keeps its sign without double-flipping.
                        let radians = degrees.to_radians();
                        let radians = if direction[0] == 0. && degrees.abs() < 360. {
                            -radians
                        } else {
                            radians
                        };
                        (
                            *offset,
                            0.,
                            0,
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
                        let (base, sweep_dir) = match decl.sweep {
                            Sweep::Both => (start - h / 2., 0_i8),
                            Sweep::Down if dir > 0. => (start - h, -1_i8),
                            Sweep::Up if dir < 0. => (start - h, -1_i8),
                            _ => (start, 1_i8),
                        };
                        if let Some(frame) = placement {
                            (base, h, sweep_dir, Motion::Placed(frame.clone()))
                        } else {
                            features.insert(decl.name.clone(), (*plane, base, h));
                            (base, h, sweep_dir, Motion::Linear)
                        }
                    } else {
                        (
                            *offset,
                            0.,
                            0_i8,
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
                        sweep_dir,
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
    let mut metadata = part.metadata.clone();
    for (decl_idx, (targets, _)) in part.metadata.targeted_colors.iter().enumerate() {
        for (target_idx, key) in targets.iter().enumerate() {
            let feature = key.split_once('.').map_or(key.as_str(), |(id, _)| id);
            if !names.contains(feature) && !part.hole.as_ref().is_some_and(|h| h.name == feature) {
                return Err(Error::model(format!("unknown color target {key}"))
                    .with_byte_opt(part.color_side_spans.get(&(decl_idx, target_idx)).copied()));
            }
            if let Some((parent, child)) = key
                .strip_suffix(".sides")
                .and_then(|path| path.split_once('.'))
            {
                let is_direct_child = following.iter().any(|op| {
                    matches!(op, Operation::Mirror { name, inputs, .. } if name == parent && inputs.iter().any(|input| input == child))
                });
                if !is_direct_child {
                    return Err(Error::model(format!(
                        "unknown direct mirror child {parent}.{child}"
                    ))
                    .with_byte_opt(part.color_side_spans.get(&(decl_idx, target_idx)).copied()));
                }
            }
            if let Some((_, selector)) = key
                .split_once(".side(")
                .or_else(|| key.split_once(".wall("))
            {
                let query = selector
                    .trim_end_matches(')')
                    .replace('[', ".")
                    .replace(']', "");
                let labels = resolve_named_side_keys(
                    feature,
                    &query,
                    env,
                    first.as_ref(),
                    &following,
                    &sketches,
                    &sketch_supports,
                    &svg_files,
                    &special.formulas,
                    Some("color"),
                )
                .map_err(|error| {
                    error.with_byte_opt(part.color_side_spans.get(&(decl_idx, target_idx)).copied())
                })?;
                metadata
                    .color_side_labels
                    .insert((decl_idx, target_idx), labels);
            }
        }
    }
    // Preserve local scalar rate declarations as evaluated metadata. Imported
    // bindings and temporary sketch values stay in their existing scope.
    let binding_names = part
        .bindings
        .iter()
        .filter_map(|b| matches!(b.kind, BindingKind::Let).then_some(b.name.as_str()))
        .chain(part.history.iter().filter_map(|statement| match statement {
            Statement::Let(name, _) => Some(name.as_str()),
            _ => None,
        }));
    for name in binding_names {
        if let Some(rate) = env
            .get(name)
            .and_then(|value| value.angular_speed_deg_per_s())
        {
            metadata
                .angular_speeds_deg_per_s
                .insert(name.to_owned(), rate);
        }
    }
    if env.mass_g.is_some() {
        metadata.mass_g = env.mass_g;
    }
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
    let mut frame_side_keys = BTreeMap::new();
    for (index, frame) in part.frames.iter().enumerate() {
        let support = match &frame.definition {
            Placement::Face { support, .. } | Placement::Axis { support, .. } => support,
            _ => continue,
        };
        let Some(query) = support.role.strip_prefix("side.") else {
            continue;
        };
        if !query.starts_with(&format!("{}.edge.", support.feature)) {
            continue;
        }
        let keys = resolve_named_side_keys(
            &support.feature,
            query,
            env,
            first.as_ref(),
            &following,
            &sketches,
            &sketch_supports,
            &svg_files,
            &special.formulas,
            Some("frame support"),
        )
        .map_err(|e| e.with_byte_opt(part.frame_spans.get(index).copied()))?;
        let [label] = keys.as_slice() else {
            return Err(Error::model("expected a unique planar frame side")
                .with_byte_opt(part.frame_spans.get(index).copied()));
        };
        frame_side_keys.insert(
            (support.feature.clone(), support.role.clone()),
            format!("{}.{}", support.feature, label),
        );
    }
    Ok(HistoryResult {
        frame_side_keys,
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
    resolve(
        part,
        &numeric_overrides(overrides),
        Env::new(),
        None,
        true,
        None,
        false,
    )
}
/// Compile a part without short-circuiting on failing design-stated checks so
/// callers can inspect all pass/fail results in `compiled.model().checks`.
pub fn compile_report(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<crate::Compiled> {
    if !part.imports.is_empty() {
        return Err(Error::model(
            "imports require compile_at_report with a source path",
        ));
    }
    resolve(
        part,
        &numeric_overrides(overrides),
        Env::new(),
        None,
        false,
        None,
        false,
    )
}
pub(crate) fn compile_with_cache(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    cache: &mut crate::cache::IncrementalCache,
) -> Result<crate::Compiled> {
    cache.begin_compile();
    if !part.imports.is_empty() {
        cache.finish_compile(0);
        return Err(Error::model(
            "imports require compile_at with a source path",
        ));
    }
    let res = resolve(
        part,
        &numeric_overrides(overrides),
        Env::new(),
        None,
        true,
        Some(cache),
        false,
    );
    cache.ensure_finished();
    res
}
pub(crate) fn compile_report_with_cache(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    cache: &mut crate::cache::IncrementalCache,
) -> Result<crate::Compiled> {
    cache.begin_compile();
    if !part.imports.is_empty() {
        cache.finish_compile(0);
        return Err(Error::model(
            "imports require compile_at_report with a source path",
        ));
    }
    let res = resolve(
        part,
        &numeric_overrides(overrides),
        Env::new(),
        None,
        false,
        Some(cache),
        false,
    );
    cache.ensure_finished();
    res
}
mod imports;
pub use imports::{
    CompileOptions, compile_at, compile_at_report, compile_at_report_with_options,
    compile_at_with_options, evaluate_at,
};
pub(crate) use imports::{
    compile_at_report_with_cache, compile_at_report_with_cache_options, compile_at_with_cache,
    compile_component, component_scalars, resolve_sibling_file, validate_sibling_name,
};
fn resolve(
    part: &Part,
    overrides: &Overrides,
    mut env: Env,
    loader: Option<&mut imports::Loader<'_>>,
    enforce_checks: bool,
    mut incremental: Option<&mut crate::cache::IncrementalCache>,
    allow_empty: bool,
) -> Result<crate::Compiled> {
    env.version = part.version;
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
    let (mut env, mut parameters, special, mut checks) = bindings_with_guards(
        &part.bindings,
        &part.scalar_guards,
        &part.imports,
        &early,
        env,
        enforce_checks,
        part.has_late_mass(),
    )?;
    let HistoryResult {
        first,
        first_span,
        mut following,
        mut op_spans,
        metadata,
        reversed,
        mut cache,
        frame_side_keys,
    } = match history(
        part,
        &mut env,
        special,
        overrides,
        &mut parameters,
        loader,
        incremental.as_deref_mut(),
    ) {
        Ok(res) => res,
        Err(err) => {
            if let Some(inc) = incremental {
                inc.finish_compile(0);
            }
            return Err(err);
        }
    };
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
    let mut single_bores = BTreeMap::<String, f64>::new();
    let mut sweep_counts = BTreeMap::<String, usize>::new();
    for op in &following {
        if let Operation::Sweep(s) = op {
            *sweep_counts.entry(s.feature.clone()).or_default() += 1;
        }
    }
    for op in &following {
        match op {
            Operation::Drill(d) if d.centers.len() == 1 => {
                single_bores.insert(d.name.clone(), d.diameter);
            }
            Operation::Sweep(s) if sweep_counts.get(s.feature.as_str()) == Some(&1) => {
                if let Some(d) = cylindrical_bore_diameter(s) {
                    single_bores.insert(s.feature.clone(), d);
                }
            }
            _ => {}
        }
    }
    if let Some(hole) = &part.hole {
        (|| -> Result<()> {
            let center = [length(&hole.at[0], &env)?, length(&hole.at[1], &env)?];
            let d = dim(&hole.diameter)?;
            if hole.name == first.feature
                || following.iter().any(|op| op.feature_name() == hole.name)
            {
                return Err(Error::model("duplicate hole name"));
            }
            let direct_plate_section = matches!(section, Section::Rectangle { bore: None, .. })
                || matches!(
                    section,
                    Section::Contours(islands) if islands.len() == 1 && islands[0].len() == 1
                );
            let direct_cap = following.is_empty()
                && !reversed.contains(&first.feature)
                && hole.support.feature == first.feature
                && first.motion == Motion::Linear
                && ((first.plane == Plane::Xy && hole.support.role == "top")
                    || (direct_plate_section && hole.support.role == "end"));
            let mut use_direct = direct_cap;
            if use_direct {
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
                    if hole.support.role == "end" {
                        use_direct = false;
                    } else {
                        return Err(Error::model("hole must lie strictly inside plate"));
                    }
                } else {
                    single_bores.insert(hole.name.clone(), d);
                    through = Some(ThroughHole {
                        name: hole.name.clone(),
                        center,
                        diameter: d,
                    });
                }
            }
            if !use_direct {
                let linear_cap = std::iter::once(&first)
                    .chain(following.iter().filter_map(|op| match op {
                        Operation::Sweep(f) => Some(f.as_ref()),
                        _ => None,
                    }))
                    .find(|f| {
                        f.feature == hole.support.feature
                            && f.motion == Motion::Linear
                            && (matches!(hole.support.role.as_str(), "start" | "end")
                                || (f.plane == Plane::Xy
                                    && matches!(hole.support.role.as_str(), "top" | "bottom")))
                    });
                if let Some(f) = linear_cap {
                    let (key, top) = cap_key(&hole.support, &reversed)?;
                    let mut c = center;
                    if !top {
                        let axis = usize::from(f.plane == Plane::Xy);
                        c[axis] = -c[axis];
                    }
                    let section = Section::Contours(vec![vec![vec![Edge::Arc {
                        center: c,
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
                        sweep_dir: 0,
                        motion: Motion::Through,
                        op: Boolean::Cut,
                        support: Some(key),
                    };
                    following.push(Operation::Sweep(Box::new(tool)));
                } else {
                    let single = [center];
                    let (key, plane, start, top) = support_position(
                        &hole.support,
                        Some(&first),
                        &following,
                        &reversed,
                        Some(crate::step::DrillPoints::Local(&single)),
                        None,
                        &mut cache,
                    )?;
                    let mut c = center;
                    if !top {
                        let axis = usize::from(plane == Plane::Xy);
                        c[axis] = -c[axis];
                    }
                    following.push(Operation::Drill(DrillPattern {
                        witness: None,
                        coplanar_witness: false,
                        occupied_side: false,
                        name: hole.name.clone(),
                        support: key,
                        plane,
                        placement: None,
                        start,
                        top,
                        centers: vec![c],
                        diameter: d,
                        depth: None,
                        countersink: None,
                        countersink_angle_rad: None,
                        counterbore: None,
                    }));
                }
                single_bores.insert(hole.name.clone(), d);
                op_spans.push(part.hole_span);
            }
            Ok(())
        })()
        .map_err(|e| e.with_byte_opt(part.hole_span))?;
    }
    let mut cylindrical_shafts = BTreeMap::<String, f64>::new();
    for s in std::iter::once(&first).chain(following.iter().filter_map(|op| match op {
        Operation::Sweep(f) => Some(f.as_ref()),
        _ => None,
    })) {
        if let Some(d) = cylindrical_shaft_diameter(s) {
            cylindrical_shafts.insert(s.feature.clone(), d);
        }
    }
    let mut size_bores = single_bores.clone();
    let mut straight_size_axes = BTreeMap::new();
    for op in &following {
        if let Operation::Sweep(s) = op
            && s.op == Boolean::Cut
            && sweep_counts.get(s.feature.as_str()) == Some(&1)
            && let Motion::Tube {
                points,
                spline: false,
                bend: None,
                bore: None,
            } = &s.motion
            && points.len() == 2
            && let Some(diameter) = single_circle_diameter(&s.section)
        {
            size_bores.insert(s.feature.clone(), diameter);
            straight_size_axes.insert(s.feature.clone(), [points[0], points[1]]);
        }
    }
    let hole_name = through.as_ref().map(|h| h.name.clone());
    let mut model = Model {
        first,
        following,
        topology: Topology::default(),
        evaluated: None,
        checks: Vec::new(),
        frames: Default::default(),
        frame_sets: Default::default(),
        metadata,
        hole: through,
        pmi: Requirements::default(),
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
    let (solid, op_warnings) =
        crate::step::inspect_with(&mut model, cache, allow_empty).map_err(|err| {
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
    for (&(decl_idx, target_idx), labels) in &model.metadata.color_side_labels {
        let key = &model.metadata.targeted_colors[decl_idx].0[target_idx];
        let feature = key.split_once('.').expect("indexed side target").0;
        for label in labels {
            model
                .topology
                .face(&format!("{feature}.{label}"))
                .map_err(|message| {
                    Error::model(message)
                        .with_byte_opt(part.color_side_spans.get(&(decl_idx, target_idx)).copied())
                })?;
        }
    }
    for (&(decl_idx, target_idx), &byte) in &part.color_side_spans {
        let key = &model.metadata.targeted_colors[decl_idx].0[target_idx];
        if let Some(feature) = key.strip_suffix(".sides").filter(|path| path.contains('.')) {
            let target = crate::ir::FaceTarget::Named {
                feature: feature.to_owned(),
                role: "sides".to_owned(),
            };
            crate::step::select::resolve_face_set_for_render(&solid, &target)
                .map_err(|error| error.with_byte_opt(Some(byte)))?;
        }
    }
    let mut build_warnings: Vec<crate::BuildWarning> = model
        .metadata
        .warnings
        .iter()
        .enumerate()
        .map(|(i, message)| crate::BuildWarning {
            message: message.clone(),
            byte: part.warning_spans.get(i).copied(),
        })
        .collect();
    for (suffix, description) in [
        (".side(", "indexed side colors"),
        (".wall(", "indexed wall colors"),
        (".sides", "mirror descendant side colors"),
    ] {
        if let Some((_, &byte)) =
            part.color_side_spans
                .iter()
                .find(|((decl_idx, target_idx), _)| {
                    model.metadata.targeted_colors[*decl_idx].0[*target_idx].contains(suffix)
                })
        {
            build_warnings.push(crate::BuildWarning {
                message: format!("{description} are retained in the IR and previews; STEP export omits face appearance"),
                byte: Some(byte),
            });
        }
    }
    if let Some(byte) = part.procurement_span {
        build_warnings.push(crate::BuildWarning {
            message: "procurement intent is retained in the IR and omitted from STEP exports"
                .into(),
            byte: Some(byte),
        });
    }
    build_warnings.extend(op_warnings.into_iter().map(|(op_idx, message)| {
        let byte = match op_idx {
            Some(i) => op_spans.get(i).copied().flatten(),
            None => first_span,
        };
        crate::BuildWarning { message, byte }
    }));
    for (idx, (axis, e)) in part.size_limits.iter().enumerate() {
        let limit = length(e, &env)?;
        let actual = model.measurements().dimensions[*axis];
        let axis_name = ["x", "y", "z"][*axis];
        let passed = actual <= limit;
        let detail = if passed {
            format!("size.{axis_name} is {actual:.4} mm (<= {limit:.4} mm)")
        } else {
            format!("size.{axis_name} is {actual} above {limit}")
        };
        let byte = Some(
            part.size_limit_spans
                .get(idx)
                .copied()
                .unwrap_or(e.span.start),
        );
        checks.push(crate::ir::CheckResult {
            name: format!("size.{axis_name} <= {limit} mm"),
            kind: "size_max".into(),
            passed,
            measured: Some(actual),
            limit: Some(limit),
            unit: Some("mm".into()),
            detail,
            location_mm: None,
            byte,
        });
    }
    if !part.min_wall_limits.is_empty() {
        let wall = crate::audit::measure_min_wall(&solid);
        for (e, span) in &part.min_wall_limits {
            let limit = length(e, &env)?;
            if !limit.is_finite() || limit <= 0. {
                return Err(Error::model("expected positive minimum wall thickness")
                    .with_byte(e.span.start));
            }
            let (passed, measured, location_mm, detail) = match &wall {
                Some(w) => {
                    let mid = [
                        0.5 * (w.points_mm[0][0] + w.points_mm[1][0]),
                        0.5 * (w.points_mm[0][1] + w.points_mm[1][1]),
                        0.5 * (w.points_mm[0][2] + w.points_mm[1][2]),
                    ];
                    let ok = w.min_thickness_mm + 1e-6 >= limit;
                    let msg = if ok {
                        format!(
                            "min_wall is {:.4} mm (>= {:.4} mm)",
                            w.min_thickness_mm, limit
                        )
                    } else {
                        format!(
                            "min_wall is {:.4} mm below {:.4} mm between faces #{} and #{}",
                            w.min_thickness_mm, limit, w.faces[0], w.faces[1]
                        )
                    };
                    (ok, Some(w.min_thickness_mm), Some(mid), msg)
                }
                None => (
                    false,
                    None,
                    None,
                    format!("min_wall could not be measured (need at least {limit} mm)"),
                ),
            };
            checks.push(crate::ir::CheckResult {
                name: format!("min_wall >= {limit} mm"),
                kind: "min_wall".into(),
                passed,
                measured,
                limit: Some(limit),
                unit: Some("mm".into()),
                detail,
                location_mm,
                byte: Some(*span),
            });
        }
    }
    if !part.capacity_limits.is_empty() {
        let mut feature_names = BTreeSet::new();
        feature_names.insert(model.first.feature.clone());
        for op in &model.following {
            feature_names.insert(op.feature_name().to_owned());
        }
        if let Some(h) = &model.hole {
            feature_names.insert(h.name.clone());
        }
        let current_body = model
            .following
            .last()
            .map(|op| op.feature_name().to_owned())
            .unwrap_or_else(|| model.first.feature.clone());
        for (target_expr, limit_expr, span) in &part.capacity_limits {
            let target = eval_face_target_basic(
                target_expr,
                &env,
                &feature_names,
                &reversed,
                &model.following,
            )
            .map_err(|e| e.with_byte(*span))?;
            let limit_mm3 = typed(limit_expr, &env, ParameterType::Volume)?;
            if !limit_mm3.is_finite() || limit_mm3 <= 0. {
                return Err(Error::model("expected positive capacity limit")
                    .with_byte(limit_expr.span.start));
            }
            let cap = crate::capacity::measure_capacity(&solid, &model, &target, &current_body)
                .map_err(|e| e.with_byte(*span))?;
            let actual_mm3 = cap.volume_mm3;
            let target_label = match target_expr {
                FaceTargetExpr::Named(f) => format!("{}.{}", f.feature, f.role),
                FaceTargetExpr::Near { feature, .. } => format!("{feature}.near(...)"),
            };
            let passed = actual_mm3 + 1e-3 >= limit_mm3;
            let actual_ml = actual_mm3 / 1000.0;
            let limit_ml = limit_mm3 / 1000.0;
            let detail = if passed {
                format!(
                    "capacity({target_label}) is {actual_ml:.3} mL ({actual_mm3:.1} mm3) (>= {limit_ml:.3} mL)"
                )
            } else {
                format!(
                    "capacity({target_label}) is {actual_ml:.3} mL ({actual_mm3:.1} mm3) below {limit_ml:.3} mL"
                )
            };
            checks.push(crate::ir::CheckResult {
                name: format!("capacity({target_label}) >= {limit_ml:.3} mL"),
                kind: "capacity".into(),
                passed,
                measured: Some(actual_mm3),
                limit: Some(limit_mm3),
                unit: Some("mm3".into()),
                detail,
                location_mm: None,
                byte: Some(*span),
            });
        }
    }
    model.checks = checks;
    if enforce_checks && let Some(failed) = model.checks.iter().find(|c| !c.passed) {
        return Err(Error::model(failed.detail.clone()).with_byte_opt(failed.byte));
    }
    let current_body = model
        .following
        .last()
        .map(|op| op.feature_name().to_owned())
        .unwrap_or_else(|| model.first.feature.clone());
    let mut pmi = Requirements::default();
    let mut req_names = BTreeSet::new();
    let mut used_datum_faces = BTreeSet::new();
    let mut used_flatness_faces = BTreeSet::new();
    let mut used_size_faces = BTreeSet::new();
    let mut used_thickness = BTreeSet::new();
    let same_cyl_target = |a: Option<([f64; 3], [f64; 3])>,
                           da: f64,
                           span_a: Option<[f64; 2]>,
                           b: Option<([f64; 3], [f64; 3])>,
                           db: f64,
                           span_b: Option<[f64; 2]>|
     -> bool {
        match (a, b) {
            (Some((pa, dir_a)), Some((pb, dir_b))) => {
                if (da - db).abs() > 1e-3 {
                    return false;
                }
                let cross = [
                    dir_a[1] * dir_b[2] - dir_a[2] * dir_b[1],
                    dir_a[2] * dir_b[0] - dir_a[0] * dir_b[2],
                    dir_a[0] * dir_b[1] - dir_a[1] * dir_b[0],
                ];
                if cross[0].hypot(cross[1]).hypot(cross[2]) > 1e-4 {
                    return false;
                }
                let diff = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
                let dot = diff[0] * dir_a[0] + diff[1] * dir_a[1] + diff[2] * dir_a[2];
                let perp = [
                    diff[0] - dir_a[0] * dot,
                    diff[1] - dir_a[1] * dot,
                    diff[2] - dir_a[2] * dot,
                ];
                if perp[0].hypot(perp[1]).hypot(perp[2]) > 1e-3 {
                    return false;
                }
                if let (Some([a0, a1]), Some([b0, b1])) = (span_a, span_b) {
                    let sign =
                        if dir_a[0] * dir_b[0] + dir_a[1] * dir_b[1] + dir_a[2] * dir_b[2] < 0.0 {
                            -1.0
                        } else {
                            1.0
                        };
                    let (b0, b1) = if sign < 0.0 { (-b1, -b0) } else { (b0, b1) };
                    let (b0, b1) = (b0 + dot, b1 + dot);
                    if a1 < b0 - 1e-3 || b1 < a0 - 1e-3 {
                        return false;
                    }
                }
                true
            }
            _ => true,
        }
    };
    for (req_idx, req) in part.requirements.iter().enumerate() {
        let req_span = part.requirement_spans.get(req_idx).copied();
        (|| -> Result<()> {
            if !req_names.insert(&req.name) {
                return Err(Error::model(format!("duplicate requirement {}", req.name)));
            }
            let resolve_cap = |face: &FaceRef, kind_label: &str| -> Result<Cap> {
                match face.role.as_str() {
                    "top" => Ok(Cap::Top),
                    "bottom" => Ok(Cap::Bottom),
                    "start" => Ok(if reversed.contains(&face.feature) {
                        Cap::End
                    } else {
                        Cap::Start
                    }),
                    "end" => Ok(if reversed.contains(&face.feature) {
                        Cap::Start
                    } else {
                        Cap::End
                    }),
                    _ => Err(Error::model(format!(
                        "{}: unsupported {kind_label} target {}.{} (use a planar cap: top, bottom, start, or end)",
                        req.name, face.feature, face.role
                    ))),
                }
            };
            // Resolve a size target (cylindrical diameter or inferred extrusion thickness).
            struct ResolvedSizeTarget {
                feature: String,
                role: String,
                diameter: f64,
                internal: bool,
                near: Option<[f64; 3]>,
                witness: Option<[f64; 3]>,
                axis: Option<([f64; 3], [f64; 3])>,
                axial_span: Option<[f64; 2]>,
                thickness: bool,
                faces: Vec<springrep::topo::FaceId>,
            }
            let resolve_size_target = |target: &PmiTargetExpr,
                                       label: &str|
             -> Result<ResolvedSizeTarget> {
                match target {
                    PmiTargetExpr::Near {
                        feature,
                        role,
                        point,
                    } => {
                        let pt = xyz(point, &env)?;
                        let role_name = role.clone().unwrap_or_else(|| "near".to_owned());
                        // An exact interior historical face witness preserves the
                        // independently evidenced face identity, including inner
                        // cylindrical side faces. The generalized upstream
                        // resolver supplies the connected cylinder and owner.
                        let exact = crate::step::select::size_witness(
                            &solid, &req.name, feature, &role_name, pt,
                        ).ok();
                        let cyl = crate::step::resolve_pmi_cylinder(
                            &solid,
                            feature,
                            if exact.is_some() { None } else { role.as_deref() },
                            Some(pt),
                            &current_body,
                        )?;
                        if exact.is_none() && crate::step::select::has_exact_surface_hit(&solid, pt) {
                            // Current-body aliases may identify an earlier owning
                            // feature. Validate its actual trimmed interior as well.
                            let (_, diameter, internal) = crate::step::select::size_witness(
                                &solid, &req.name, &cyl.owner_feature, &role_name, pt,
                            )?;
                            if (cyl.diameter - diameter).abs() > 1e-6 || cyl.internal != internal {
                                return Err(Error::model("size witness does not identify the resolved cylinder"));
                            }
                        }
                        if let Some((_, diameter, internal)) = exact
                            && ((cyl.diameter - diameter).abs() > 1e-6 || cyl.internal != internal)
                        {
                            return Err(Error::model("size witness does not identify the resolved cylinder"));
                        }
                        Ok(ResolvedSizeTarget {
                            feature: cyl.owner_feature,
                            role: role_name,
                            diameter: cyl.diameter,
                            internal: cyl.internal,
                            near: Some(pt),
                            witness: (exact.is_some() && cyl.faces.len() == 1).then_some(pt),
                            axis: Some((cyl.axis_point, cyl.axis_dir)),
                            axial_span: Some(cyl.axial_span),
                            thickness: false,
                            faces: cyl.faces,
                        })
                    }
                    PmiTargetExpr::Named(face) => {
                        if matches!(face.role.as_str(), "wall" | "walls")
                            && let Some(&diameter) = size_bores.get(&face.feature)
                        {
                            if let Some(&axis) = straight_size_axes.get(&face.feature) {
                                crate::step::select::straight_size_wall_group(
                                    &solid, &req.name, &face.feature, &face.role, diameter, axis,
                                )?;
                            }
                            let faces = crate::step::surviving_cylinder_faces(
                                &solid, &face.feature, diameter, true,
                            );
                            if faces.is_empty() {
                                return Err(Error::model(format!(
                                    "{}: no surviving cylindrical face for {}.{}",
                                    req.name, face.feature, face.role
                                )));
                            }
                            Ok(ResolvedSizeTarget {
                                feature: face.feature.clone(),
                                role: face.role.clone(),
                                diameter,
                                internal: true,
                                near: None,
                                witness: None,
                                axis: None,
                                axial_span: None,
                                thickness: false,
                                faces,
                            })
                        } else if face.role == "sides"
                            && let Some(&diameter) = cylindrical_shafts.get(&face.feature)
                        {
                            let faces = crate::step::surviving_cylinder_faces(
                                &solid, &face.feature, diameter, false,
                            );
                            if faces.is_empty() {
                                return Err(Error::model(format!(
                                    "{}: no surviving cylindrical face for {}.{}",
                                    req.name, face.feature, face.role
                                )));
                            }
                            Ok(ResolvedSizeTarget {
                                feature: face.feature.clone(),
                                role: face.role.clone(),
                                diameter,
                                internal: false,
                                near: None,
                                witness: None,
                                axis: None,
                                axial_span: None,
                                thickness: false,
                                faces,
                            })
                        } else if face.role == "end"
                            && let Some(sweep) = model.sweeps().find(|f| {
                                f.feature == face.feature
                                    && f.op == Boolean::Add
                                    && f.motion == Motion::Linear
                                    && f.height > 0.
                            })
                        {
                            let sep = crate::step::resolve_extrusion_thickness_caps(
                                &solid,
                                &face.feature,
                                sweep.height,
                            )?;
                            Ok(ResolvedSizeTarget {
                                feature: face.feature.clone(),
                                role: "end".to_owned(),
                                diameter: sep,
                                internal: false,
                                near: None,
                                witness: None,
                                axis: None,
                                axial_span: None,
                                thickness: true,
                                faces: Vec::new(),
                            })
                        } else if matches!(face.role.as_str(), "wall" | "walls" | "sides") {
                            let cyl = crate::step::resolve_pmi_cylinder(
                                &solid,
                                &face.feature,
                                Some(face.role.as_str()),
                                None,
                                &current_body,
                            )
                            .map_err(|err| {
                                if err.message().contains("ambiguous") {
                                    Error::model(format!("{}: {}", req.name, err.message()))
                                } else {
                                    Error::model(format!(
                                        "{}: unsupported {label} target {}.{} (use a named hole wall, cylindrical feature sides, .near([...]), or extrusion .end)",
                                        req.name, face.feature, face.role
                                    ))
                                }
                            })?;
                            Ok(ResolvedSizeTarget {
                                feature: cyl.owner_feature,
                                role: face.role.clone(),
                                diameter: cyl.diameter,
                                internal: cyl.internal,
                                near: None,
                                witness: None,
                                axis: Some((cyl.axis_point, cyl.axis_dir)),
                                axial_span: Some(cyl.axial_span),
                                thickness: false,
                                faces: cyl.faces,
                            })
                        } else {
                            Err(Error::model(format!(
                                "{}: unsupported {label} target {}.{} (use a named hole wall, cylindrical feature sides, .near([...]), or extrusion .end)",
                                req.name, face.feature, face.role
                            )))
                        }
                    }
                }
            };
            match &req.kind {
                RequirementKind::Datum => {
                    let PmiTargetExpr::Named(face) = &req.target else {
                        return Err(Error::model(format!("{}: datum target must be a named planar face", req.name)));
                    };
                    let cap = if face.role == "front" { Cap::Front } else { resolve_cap(face, "datum")? };
                    let role = match cap {
                        Cap::Top => "top",
                        Cap::Bottom => "bottom",
                        Cap::Start => "start",
                        Cap::End => "end",
                        Cap::Front => "front",
                    };
                    let ids = crate::step::select::planar_pmi_faces(&solid, &face.feature, role)?;
                    if ids.iter().any(|id| used_datum_faces.contains(id)) {
                        return Err(Error::model("duplicate datum face"));
                    }
                    used_datum_faces.extend(ids.iter().copied());
                    if !model.sweeps().any(|f| {
                        f.feature == face.feature && f.op == Boolean::Add && f.motion == Motion::Linear
                            && (matches!(f.plane, Plane::Xy | Plane::Xz) || matches!(cap, Cap::Start | Cap::End))
                    }) {
                        return Err(Error::model("datum requires a linear sweep plane"));
                    }
                    pmi.datums.push(DatumFace {
                        feature: face.feature.clone(),
                        name: req.name.clone(),
                        cap,
                        face_count: ids.len(),
                    });
                }
                RequirementKind::Fit(class) => {
                    let Some(is_hole_class) = parse_iso286_fit(class) else {
                        return Err(Error::model(format!(
                            "{}: unsupported ISO 286 fit class {class:?}",
                            req.name
                        )));
                    };
                    let t = resolve_size_target(&req.target, "size fit")?;
                    if (t.thickness && !used_thickness.insert(t.feature.clone()))
                        || t.faces.iter().any(|id| used_size_faces.contains(id))
                    {
                        return Err(Error::model(format!(
                            "{}: duplicate size fit on {}.{}",
                            req.name, t.feature, t.role
                        )));
                    }
                    if t.internal && !is_hole_class {
                        return Err(Error::model(format!(
                            "{}: hole fit on {}.{} requires an uppercase ISO 286 hole class (got {class:?})",
                            req.name, t.feature, t.role
                        )));
                    }
                    if !t.internal && is_hole_class {
                        return Err(Error::model(format!(
                            "{}: external fit on {}.{} requires a lowercase ISO 286 shaft class (got {class:?})",
                            req.name, t.feature, t.role
                        )));
                    }
                    if !t.thickness
                        && t.internal
                        && hole_name.as_deref() == Some(t.feature.as_str())
                        && class == "H7"
                        && pmi.h7.is_none()
                    {
                        pmi.h7 = Some(req.name.clone());
                    }
                    used_size_faces.extend(t.faces);
                    pmi.fits.push(SizeFit {
                        name: req.name.clone(),
                        feature: t.feature,
                        role: t.role,
                        class: class.clone(),
                        diameter: t.diameter,
                        internal: t.internal,
                        near: t.near,
                        witness: t.witness,
                        axis: t.axis,
                        axial_span: t.axial_span,
                        thickness: t.thickness,
                    });
                }
                RequirementKind::PlusMinus { plus, minus } => {
                    let plus_raw = length(plus, &env)?;
                    let minus_raw = length(minus, &env)?;
                    let plus_mm = if plus_raw == 0.0 { 0.0 } else { plus_raw };
                    let minus_mm = if minus_raw == 0.0 { 0.0 } else { minus_raw };
                    if !plus_mm.is_finite()
                        || !minus_mm.is_finite()
                        || plus_mm + minus_mm <= 0.
                    {
                        return Err(Error::model(format!(
                            "{}: plus/minus size tolerance requires finite deviations with a positive tolerance band (plus + minus > 0)",
                            req.name
                        )));
                    }
                    let t = resolve_size_target(&req.target, "plus/minus size")?;
                    if t.diameter - minus_mm <= 0. {
                        return Err(Error::model(format!(
                            "{}: lower size limit ({:.4} mm) must be positive",
                            req.name,
                            t.diameter - minus_mm
                        )));
                    }
                    if (t.thickness && !used_thickness.insert(t.feature.clone()))
                        || t.faces.iter().any(|id| used_size_faces.contains(id))
                    {
                        return Err(Error::model(format!(
                            "{}: duplicate size tolerance on {}.{}",
                            req.name, t.feature, t.role
                        )));
                    }
                    used_size_faces.extend(t.faces);
                    pmi.size_deviations.push(SizeDeviation {
                        name: req.name.clone(),
                        feature: t.feature,
                        role: t.role,
                        diameter: t.diameter,
                        plus: plus_mm,
                        minus: minus_mm,
                        internal: t.internal,
                        near: t.near,
                        witness: t.witness,
                        axis: t.axis,
                        axial_span: t.axial_span,
                        thickness: t.thickness,
                    });
                }
                RequirementKind::Position { within, datum, secondary_datum } => {
                    let (feature, role, witness) = match &req.target {
                        PmiTargetExpr::Named(face) => (face.feature.clone(), face.role.clone(), None),
                        PmiTargetExpr::Near { feature, role: Some(role), point } =>
                            (feature.clone(), role.clone(), Some(xyz(point, &env)?)),
                        _ => return Err(Error::model(format!("{}: position target must be a named hole wall", req.name))),
                    };
                    if !matches!(role.as_str(), "wall" | "walls") {
                        return Err(Error::model(format!("{}: unsupported position target {}.{} (use a named hole wall)", req.name, feature, role)));
                    }
                    let bore_diameter = if let Some(point) = witness {
                        let (_, diameter, internal) = crate::step::select::size_witness(&solid, &req.name, &feature, &role, point)?;
                        if !internal {
                            return Err(Error::model(format!("{}: position witness requires an internal cylindrical wall", req.name)));
                        }
                        diameter
                    } else {
                        let diameter = *single_bores.get(&feature).ok_or_else(|| Error::model(format!("{}: unsupported position target {}.{} (use a named hole wall)", req.name, feature, role)))?;
                        if !crate::step::has_surviving_cylinder(&solid, &feature, diameter, true) {
                            return Err(Error::model(format!("{}: no surviving cylindrical face for {}.wall", req.name, feature)));
                        }
                        diameter
                    };
                    if pmi.position.is_some() {
                        return Err(Error::model(format!("{}: duplicate position tolerance on {}.{}", req.name, feature, role)));
                    }
                    let index = |name: &str| pmi.datums.iter().position(|d| d.name == name)
                        .ok_or_else(|| Error::model(format!("unknown datum {name}")));
                    let primary = index(datum)?;
                    let secondary = secondary_datum.as_deref().map(index).transpose()?;
                    if secondary == Some(primary) {
                        return Err(Error::model("duplicate position datum"));
                    }
                    pmi.position = Some(PositionZone { name: req.name.clone(), feature, diameter: dim(within)?, bore_diameter, role, witness, datum: primary, secondary_datum: secondary });
                }
                RequirementKind::Flatness { within } => {
                    let PmiTargetExpr::Named(face) = &req.target else {
                        return Err(Error::model(format!("{}: flatness target must be a named planar cap", req.name)));
                    };
                    let cap = resolve_cap(face, "flatness")?;
                    let role = match cap {
                        Cap::Top => "top",
                        Cap::Bottom => "bottom",
                        Cap::Start => "start",
                        Cap::End => "end",
                        Cap::Front => "front",
                    };
                    let ids = crate::step::select::planar_pmi_faces(&solid, &face.feature, role)?;
                    if ids.iter().any(|id| used_flatness_faces.contains(id)) {
                        return Err(Error::model(format!("{}: duplicate flatness tolerance on {}.{}", req.name, face.feature, role)));
                    }
                    used_flatness_faces.extend(ids.iter().copied());
                    if !model.sweeps().any(|f| {
                        f.feature == face.feature && f.op == Boolean::Add && f.motion == Motion::Linear
                            && (matches!(f.plane, Plane::Xy | Plane::Xz) || matches!(cap, Cap::Start | Cap::End))
                    }) {
                        return Err(Error::model("flatness requires a linear sweep cap"));
                    }
                    if ids.len() > 1 {
                        build_warnings.push(crate::BuildWarning {
                            message: format!("{}: coplanar flatness face group retained; COMMON_ZONE modifier semantics are not established", req.name),
                            byte: req_span,
                        });
                    }
                    pmi.flatness.push(FlatnessZone {
                        name: req.name.clone(), feature: face.feature.clone(), cap, within: dim(within)?, face_count: ids.len(),
                    });
                }
                RequirementKind::Thread {
                    spec,
                    class,
                    hand,
                    length: len_expr,
                } => {
                    let parsed = crate::threads::parse_thread_spec(spec).map_err(Error::model)?;
                    if let Some(cls) = class
                        && !crate::threads::is_valid_fit_class(cls)
                    {
                        return Err(Error::model(format!(
                            "{}: invalid thread fit class {cls:?}",
                            req.name
                        )));
                    }
                    let len_mm = if let Some(e) = len_expr {
                        Some(dim(e)?)
                    } else {
                        None
                    };
                    let (feature, role, near, cyl) = match &req.target {
                        PmiTargetExpr::Near {
                            feature,
                            role,
                            point,
                        } => {
                            let pt = xyz(point, &env)?;
                            let cyl = crate::step::resolve_pmi_cylinder(
                                &solid,
                                feature,
                                role.as_deref(),
                                Some(pt),
                                &current_body,
                            )?;
                            (
                                cyl.owner_feature.clone(),
                                role.clone().unwrap_or_else(|| "near".to_owned()),
                                Some(pt),
                                cyl,
                            )
                        }
                        PmiTargetExpr::Named(face) => {
                            if !matches!(face.role.as_str(), "sides" | "wall" | "walls") {
                                return Err(Error::model(format!(
                                    "{}: thread PMI target {}.{} must be a cylindrical shaft or bore",
                                    req.name, face.feature, face.role
                                )));
                            }
                            let cyl = crate::step::resolve_pmi_cylinder(
                                &solid,
                                &face.feature,
                                Some(face.role.as_str()),
                                None,
                                &current_body,
                            )?;
                            (cyl.owner_feature.clone(), face.role.clone(), None, cyl)
                        }
                    };
                    let tol = (0.02 * parsed.major_mm).clamp(1e-3, 0.1);
                    if !cyl.internal {
                        if (cyl.diameter - parsed.major_mm).abs() > tol {
                            return Err(Error::model(format!(
                                "{}: external thread {spec} expects shaft diameter {:.3} mm (found {:.3} mm on {feature}.{role})",
                                req.name, parsed.major_mm, cyl.diameter
                            )));
                        }
                    } else if (cyl.diameter - parsed.pilot_mm).abs() > tol
                        && (cyl.diameter - parsed.minor_diameter_mm).abs() > tol
                    {
                        return Err(Error::model(format!(
                            "{}: internal thread {spec} expects pilot/minor bore diameter {:.3} mm or {:.3} mm (found {:.3} mm on {feature}.{role})",
                            req.name, parsed.pilot_mm, parsed.minor_diameter_mm, cyl.diameter
                        )));
                    }
                    let axis = Some((cyl.axis_point, cyl.axis_dir));
                    let axial_span = Some(cyl.axial_span);
                    if pmi.threads.iter().any(|t| {
                        t.feature == feature
                            && t.internal == cyl.internal
                            && same_cyl_target(
                                t.axis,
                                t.diameter,
                                t.axial_span,
                                axis,
                                cyl.diameter,
                                axial_span,
                            )
                    }) {
                        return Err(Error::model(format!(
                            "{}: duplicate thread tolerance on {feature}.{role}",
                            req.name
                        )));
                    }
                    pmi.threads.push(ThreadRequirement {
                        name: req.name.clone(),
                        feature,
                        role,
                        spec: spec.clone(),
                        class: class.clone(),
                        left: *hand,
                        length: len_mm,
                        diameter: cyl.diameter,
                        internal: cyl.internal,
                        near,
                        axis,
                        axial_span,
                    });
                }
            }
            Ok(())
        })()
        .map_err(|e| e.with_byte_opt(req_span))?;
    }
    model.pmi = pmi;
    let (single, sets) = frames(part, &env, &model, &solid, &reversed, &frame_side_keys)?;
    model.frames = single;
    model.frame_sets = sets;
    if !(allow_empty && solid.solid_ids().next().is_none()) {
        let m = model.measurements();
        if m.volume <= 0.
            || !m.volume.is_finite()
            || !m.centroid.iter().all(|x| x.is_finite())
            || !m.dimensions.iter().all(|x| x.is_finite() && *x > 0.)
        {
            return Err(Error::model("invalid sketch measurements"));
        }
    }
    Ok(crate::Compiled::new(model, solid, build_warnings))
}
