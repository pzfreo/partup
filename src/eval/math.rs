//! Numeric evaluation. Bare literals acquire context on addition and assignment.
use crate::{Error, Result, ast::*, ir::ParameterType};
use std::collections::BTreeMap;

// Dimension powers: length, angle, mass, force, time.
type Dimension = [i32; 5];
const LENGTH: Dimension = [1, 0, 0, 0, 0];
const AREA: Dimension = [2, 0, 0, 0, 0];
const VOLUME: Dimension = [3, 0, 0, 0, 0];
const ANGLE: Dimension = [0, 1, 0, 0, 0];
const ANGULAR_SPEED: Dimension = [0, 1, 0, 0, -1];
const MASS: Dimension = [0, 0, 1, 0, 0];
const FORCE: Dimension = [0, 0, 0, 1, 0];
const TORQUE: Dimension = [1, 0, 0, 1, 0];
const LINEAR_STIFFNESS: Dimension = [-1, 0, 0, 1, 0];
const ANGULAR_STIFFNESS: Dimension = [1, -1, 0, 1, 0];
const SCALAR: Dimension = [0, 0, 0, 0, 0];
#[derive(Debug, Clone, Copy)]
pub(crate) struct Value {
    n: f64,
    dim: Option<Dimension>,
    // A bare operand in a length quotient can also denote millimetres.
    // Keep the ordinary scaling interpretation until a use requires the other.
    alternate: Option<Dimension>,
    pitch: bool,
    // A scalar quotient can denote length at a direct length consumer.
    // Do not propagate this context through ordinary products.
    contextual_length: bool,
}
pub(crate) type Overrides = BTreeMap<String, Value>;

// Public numeric overrides (including --set) take their units from the
// declaration. Source expressions keep their dimensions until binding.
pub(crate) fn numeric_overrides(raw: &BTreeMap<String, f64>) -> Overrides {
    raw.iter()
        .map(|(key, &n)| {
            (
                key.clone(),
                Value {
                    n,
                    pitch: false,
                    contextual_length: false,
                    alternate: None,
                    dim: None,
                },
            )
        })
        .collect()
}

impl Value {
    /// Deterministic key representation with `-0.0` normalized to `+0.0`.
    pub(crate) fn canonical_key(self) -> String {
        let n = if self.n == 0.0 { 0.0 } else { self.n };
        format!(
            "{n:?}|{:?}|{:?}|{}|{}",
            self.dim, self.alternate, self.pitch, self.contextual_length
        )
    }

    pub(super) fn angular_speed_deg_per_s(self) -> Option<f64> {
        (self.dim == Some(ANGULAR_SPEED)).then_some(self.n)
    }

    pub(crate) fn as_f64(self) -> f64 {
        self.n
    }

    pub(crate) fn for_kind(self, kind: ParameterType) -> Result<f64> {
        let expected = parameter(self.n, kind)?;
        if (kind == ParameterType::Count && self.pitch)
            || (kind == ParameterType::Length && self.contextual_length)
        {
            return Ok(self.n);
        }
        if self.dim.is_some() && self.dim != expected.dim && self.alternate != expected.dim {
            return Err(Error::model(format!("expected {kind}")));
        }
        Ok(self.n)
    }

    pub(crate) fn for_force_n(self) -> Result<f64> {
        if self.dim != Some(FORCE) {
            return Err(Error::model("expected force in N"));
        }
        if !self.n.is_finite() || self.n < 0.0 {
            return Err(Error::model("expected finite nonnegative force in N"));
        }
        Ok(self.n)
    }

    pub(crate) fn for_torque_nm(self) -> Result<f64> {
        if self.dim != Some(TORQUE) {
            return Err(Error::model("expected torque in Nm"));
        }
        let nm = self.n / 1000.0;
        if !nm.is_finite() || nm < 0.0 {
            return Err(Error::model("expected finite nonnegative torque in Nm"));
        }
        Ok(nm)
    }

    pub(crate) fn for_linear_stiffness_n_per_mm(self) -> Result<f64> {
        if self.dim != Some(LINEAR_STIFFNESS) {
            return Err(Error::model("expected linear stiffness in N/mm or N/m"));
        }
        if !self.n.is_finite() || self.n < 0.0 {
            return Err(Error::model(
                "expected finite nonnegative linear stiffness in N/mm or N/m",
            ));
        }
        Ok(self.n)
    }

    pub(crate) fn for_angular_stiffness_nm_per_deg(self) -> Result<f64> {
        if self.dim != Some(ANGULAR_STIFFNESS) {
            return Err(Error::model(
                "expected angular stiffness in Nm/deg or Nm/rad",
            ));
        }
        let nm_per_deg = self.n / 1000.0;
        if !nm_per_deg.is_finite() || nm_per_deg < 0.0 {
            return Err(Error::model(
                "expected finite nonnegative angular stiffness in Nm/deg or Nm/rad",
            ));
        }
        Ok(nm_per_deg)
    }

    /// Infer the most specific [`ParameterType`] and numeric value for stub
    /// scaffolding, along with whether the expression carried an explicit
    /// physical or scalar dimension.
    pub(crate) fn inferred_parameter(self) -> (ParameterType, f64, bool) {
        match self.dim {
            Some(LENGTH) => (ParameterType::Length, self.n, true),
            Some(AREA) => (ParameterType::Area, self.n, true),
            Some(VOLUME) => (ParameterType::Volume, self.n, true),
            Some(ANGLE) => (ParameterType::Angle, self.n, true),
            Some(ANGULAR_SPEED) => (ParameterType::AngularSpeed, self.n, true),
            Some(MASS) => (ParameterType::Mass, self.n, true),
            Some(SCALAR) => {
                if self.n.fract() == 0.0 && self.n.abs() <= 9_007_199_254_740_991.0 {
                    (ParameterType::Count, self.n, true)
                } else {
                    (ParameterType::Ratio, self.n, true)
                }
            }
            None => (ParameterType::Length, self.n, false),
            Some(_) => (ParameterType::Ratio, self.n, true),
        }
    }
}

type DeferredScalars = std::sync::Arc<dyn Fn(&str) -> Result<Option<Value>> + Send + Sync>;

#[derive(Clone)]
pub(crate) struct Env {
    component_scalars: BTreeMap<String, DeferredScalars>,
    pub(super) version: crate::LanguageVersion,
    pub(super) arguments: BTreeMap<String, Overrides>,
    pub(super) values: BTreeMap<String, Value>,
    pub(super) mass_g: Option<f64>,
    pub(super) plotted: std::collections::BTreeSet<String>,
    functions: BTreeMap<String, std::sync::Arc<Function>>,
    calls: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    depth: usize,
}
impl Default for Env {
    fn default() -> Self {
        Self {
            version: crate::LanguageVersion::V2,
            component_scalars: BTreeMap::new(),
            arguments: BTreeMap::new(),
            values: BTreeMap::new(),
            mass_g: None,
            plotted: std::collections::BTreeSet::new(),
            functions: BTreeMap::new(),
            calls: std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            depth: 0,
        }
    }
}
struct Function {
    params: Vec<String>,
    body: std::sync::Arc<Expr>,
    captured: Env,
}
impl Env {
    pub(super) fn get(&self, key: &str) -> Option<&Value> {
        self.values.get(key)
    }
    pub(super) fn contains_key(&self, key: &str) -> bool {
        self.values.contains_key(key)
    }
    pub(super) fn insert(&mut self, key: String, v: Value) -> Option<Value> {
        self.values.insert(key, v)
    }
    pub(super) fn bind_formal(&mut self, name: &str, value: Value) {
        let prefix = format!("{name}.");
        self.values.retain(|key, _| !key.starts_with(&prefix));
        self.functions
            .retain(|key, _| key != name && !key.starts_with(&prefix));
        self.component_scalars.remove(name);
        self.plotted.remove(name);
        self.insert(name.into(), value);
    }
    pub(super) fn new() -> Self {
        Self::default()
    }
    pub(super) fn defined(&self, name: &str) -> bool {
        self.functions.contains_key(name)
    }
    pub(super) fn define(&mut self, name: &str, params: &[String], body: &std::sync::Arc<Expr>) {
        let f = Function {
            params: params.to_owned(),
            body: body.clone(),
            captured: self.clone(),
        };
        self.functions.insert(name.into(), std::sync::Arc::new(f));
    }
    pub(crate) fn defer_component_scalars(
        &mut self,
        alias: String,
        load: impl Fn() -> Result<BTreeMap<String, Value>> + Send + Sync + 'static,
    ) {
        let cached = std::sync::OnceLock::new();
        self.component_scalars.insert(
            alias,
            std::sync::Arc::new(move |member| match cached.get_or_init(&load) {
                Ok(values) => Ok(values.get(member).copied()),
                Err(error) => Err(error.clone()),
            }),
        );
    }
    fn scalar_reference(&self, name: &str) -> Result<Option<Value>> {
        if let Some(value) = self.get(name) {
            return Ok(Some(*value));
        }
        if let Some((alias, member)) = name.split_once('.')
            && let Some(load) = self.component_scalars.get(alias)
        {
            return load(member);
        }
        Ok(None)
    }
    pub(crate) fn argument(&self, e: &Expr) -> Result<Value> {
        eval(e, self)
    }
    pub(crate) fn typed(&self, e: &Expr, k: ParameterType) -> Result<f64> {
        typed(e, self, k)
    }
}
fn compatible(x: Value, y: Value) -> Result<Option<Dimension>> {
    if matches!((x.dim,y.dim),(Some(a),Some(b)) if a!=b) {
        if x.alternate == y.dim {
            return Ok(y.dim);
        }
        if y.alternate == x.dim {
            return Ok(x.dim);
        }
        if (x.contextual_length && y.dim == Some(LENGTH))
            || (y.contextual_length && x.dim == Some(LENGTH))
        {
            return Ok(Some(LENGTH));
        }
        return Err(Error::model("incompatible dimensions"));
    }
    Ok(x.dim.or(y.dim))
}
pub(super) fn merge_selection_dimension(
    value: &mut Value,
    other: Value,
    byte: usize,
) -> Result<()> {
    value.dim = compatible(*value, other).map_err(|err| err.with_byte(byte))?;
    value.alternate = None;
    value.pitch = false;
    value.contextual_length = false;
    Ok(())
}
pub(super) fn selected_point_component(
    env: &Env,
    name: &str,
    row: usize,
    field: &str,
    byte: usize,
) -> Result<Value> {
    let mut value = *env
        .get(&format!("{name}.{row}.{field}"))
        .ok_or_else(|| Error::model("index outside list").with_byte(byte))?;
    for other in 0.. {
        if !env.contains_key(&format!("{name}.{other}.x")) {
            break;
        }
        if other != row
            && let Some(alternative) = env.get(&format!("{name}.{other}.{field}"))
        {
            merge_selection_dimension(&mut value, *alternative, byte)?;
        }
    }
    Ok(value)
}
fn combine(a: Dimension, b: Dimension, divide: bool) -> Result<Dimension> {
    let mut d = SCALAR;
    for i in 0..d.len() {
        d[i] = if divide {
            a[i].checked_sub(b[i])
        } else {
            a[i].checked_add(b[i])
        }
        .ok_or_else(|| Error::model("dimension overflow"))?;
    }
    Ok(d)
}
fn product(x: Value, y: Value, divide: bool) -> Result<Value> {
    if divide && y.n == 0. {
        return Err(Error::model("division by zero"));
    }
    let mut dim = None;
    if x.dim.is_some() || y.dim.is_some() {
        let a = x.dim.unwrap_or(SCALAR);
        let b = y.dim.unwrap_or(SCALAR);
        let d = combine(a, b, divide)?;
        // Scaling an untyped literal by a dimensionless factor leaves it
        // contextual. A ratio of two typed lengths is still a strict scalar.
        if d != SCALAR || (x.dim.is_some() && (divide || y.dim.is_some())) {
            dim = Some(d);
        }
    }
    let alternate = match (x.dim, y.dim) {
        (None, Some(LENGTH)) if divide => Some(SCALAR),
        _ if x.alternate.is_some() || y.alternate.is_some() => Some(combine(
            x.alternate.or(x.dim).unwrap_or(SCALAR),
            y.alternate.or(y.dim).unwrap_or(SCALAR),
            divide,
        )?),
        _ => None,
    };
    Ok(Value {
        // A pitch is contextual at count bindings and floor. Propagating this
        // alternative into products would turn width*(width/2) into a length.
        pitch: divide && x.dim == Some(LENGTH) && y.dim.is_none(),
        contextual_length: false,
        alternate,
        n: if divide { x.n / y.n } else { x.n * y.n },
        dim,
    })
}
// A bare radius may multiply a typed length in a squared-length sum inside
// sqrt. Restrict this alternative to a direct literal or untyped binding;
// ordinary multiplication, and roots of individual lengths, are unchanged.
fn squared_length_term(expr: &Expr, env: &Env) -> Result<Value> {
    let ExprKind::Binary(left, Op::Multiply, right) = &expr.kind else {
        return eval(expr, env);
    };
    let (x, y) = (eval(left, env)?, eval(right, env)?);
    let contextual = |term: &Expr, value: Value| {
        value.dim.is_none() && matches!(term.kind, ExprKind::Number(_) | ExprKind::Reference(_))
    };
    let mut value = product(x, y, false).map_err(|err| err.with_byte(expr.span.start))?;
    if value.alternate.is_none()
        && ((x.dim == Some(LENGTH) && contextual(right, y))
            || (y.dim == Some(LENGTH) && contextual(left, x)))
    {
        value.alternate = Some(AREA);
    }
    if !value.n.is_finite() {
        return Err(Error::model("non-finite result").with_byte(expr.span.start));
    }
    Ok(value)
}

fn sqrt_argument(expr: &Expr, env: &Env) -> Result<Value> {
    let ExprKind::Binary(left, op @ (Op::Add | Op::Subtract), right) = &expr.kind else {
        return eval(expr, env);
    };
    let (x, y) = (
        squared_length_term(left, env)?,
        squared_length_term(right, env)?,
    );
    let value = Value {
        n: if *op == Op::Add { x.n + y.n } else { x.n - y.n },
        dim: compatible(x, y).map_err(|err| err.with_byte(expr.span.start))?,
        alternate: None,
        pitch: false,
        contextual_length: false,
    };
    if !value.n.is_finite() {
        return Err(Error::model("non-finite result").with_byte(expr.span.start));
    }
    Ok(value)
}

// In a product divided by a sum or difference of the same two bindings,
// a bare operand takes the typed length's unit in the denominator. The
// corresponding numerator can consistently use that unit as well.
fn matching_length_quotient(numerator: &Expr, denominator: &Expr, env: &Env) -> bool {
    let ExprKind::Binary(a, Op::Multiply, b) = &numerator.kind else {
        return false;
    };
    let ExprKind::Binary(c, Op::Add | Op::Subtract, d) = &denominator.kind else {
        return false;
    };
    let [
        ExprKind::Reference(a),
        ExprKind::Reference(b),
        ExprKind::Reference(c),
        ExprKind::Reference(d),
    ] = [&a.kind, &b.kind, &c.kind, &d.kind]
    else {
        return false;
    };
    if !((a == c && b == d) || (a == d && b == c)) {
        return false;
    }
    matches!(
        (env.get(a).map(|v| v.dim), env.get(b).map(|v| v.dim)),
        (Some(Some(LENGTH)), Some(None)) | (Some(None), Some(Some(LENGTH)))
    )
}

fn reserve_call(calls: &std::sync::atomic::AtomicUsize) -> bool {
    use std::sync::atomic::Ordering::Relaxed;
    let mut current = calls.load(Relaxed);
    while current < 65536 {
        match calls.compare_exchange_weak(current, current + 1, Relaxed, Relaxed) {
            Ok(_) => return true,
            Err(next) => current = next,
        }
    }
    false
}
pub(super) fn call(name: &str, args: &[Expr], env: &Env) -> Result<Value> {
    if let Some(f) = env.functions.get(name) {
        if f.params.len() != args.len() || env.depth >= 24 || !reserve_call(&env.calls) {
            return Err(Error::model(
                "invalid scalar formula arity or expansion limit",
            ));
        }
        let mut local = f.captured.clone();
        local.depth = env.depth + 1;
        for (k, arg) in f.params.iter().zip(args) {
            local.bind_formal(k, eval(arg, env)?);
        }
        return eval(&f.body, &local);
    }
    match (name, args) {
        ("sin" | "cos" | "tan", [a]) => {
            let deg = typed(a, env, ParameterType::Angle)?;
            let r = deg.to_radians();
            let n = match name {
                "sin" => r.sin(),
                "cos" => r.cos(),
                _ if deg.rem_euclid(180.) == 90. => return Err(Error::model("undefined tangent")),
                _ => r.tan(),
            };
            Ok(Value {
                n,
                pitch: false,
                contextual_length: false,
                alternate: None,
                dim: Some(SCALAR),
            })
        }
        ("atan2", [a, b]) => {
            let (y, x) = (eval(a, env)?, eval(b, env)?);
            compatible(y, x)?;
            if y.n == 0. && x.n == 0. {
                return Err(Error::model("undefined atan2"));
            }
            Ok(Value {
                n: y.n.atan2(x.n).to_degrees(),
                pitch: false,
                contextual_length: false,
                alternate: None,
                dim: Some(ANGLE),
            })
        }
        ("asin" | "acos" | "atan", [a]) => {
            let n = scalar(a, env)?;
            let r = match name {
                "asin" => n.asin(),
                "acos" => n.acos(),
                _ => n.atan(),
            };
            Ok(Value {
                n: r.to_degrees(),
                pitch: false,
                contextual_length: false,
                alternate: None,
                dim: Some(ANGLE),
            })
        }
        ("sqrt", [a]) => {
            let v = sqrt_argument(a, env)?;
            if v.n < 0. || v.dim.is_some_and(|d| d.iter().any(|p| p % 2 != 0)) {
                return Err(Error::model("invalid square root"));
            }
            Ok(Value {
                n: v.n.sqrt(),
                pitch: false,
                contextual_length: false,
                alternate: None,
                dim: v.dim.map(|d| d.map(|p| p / 2)),
            })
        }
        ("round", [a]) => {
            let v = eval(a, env)?;
            if v.dim.is_some_and(|d| d != SCALAR) && v.alternate != Some(SCALAR) {
                return Err(Error::model("round requires a scalar"));
            }
            if v.n.fract().abs() == 0.5 {
                return Err(Error::model("round midpoint rule is unspecified"));
            }
            Ok(Value {
                n: v.n.round(),
                dim: v.dim.map(|_| SCALAR),
                pitch: false,
                contextual_length: false,
                alternate: None,
            })
        }
        ("floor" | "ceil", [a]) => {
            let v = eval(a, env)?;
            // Floor can quantize a length by a contextual bare pitch, just
            // as a count binding can. Ceiling retains its existing scalar rules.
            if v.dim.is_some_and(|d| d != SCALAR)
                && v.alternate != Some(SCALAR)
                && !(name == "floor" && v.pitch)
            {
                return Err(Error::model(format!("{name} requires a scalar")));
            }
            Ok(Value {
                n: if name == "floor" {
                    v.n.floor()
                } else {
                    v.n.ceil()
                },
                dim: v.dim.map(|_| SCALAR),
                pitch: false,
                contextual_length: false,
                alternate: None,
            })
        }
        ("abs", [a]) => {
            let v = eval(a, env)?;
            Ok(Value { n: v.n.abs(), ..v })
        }
        ("min" | "max", [first, rest @ ..]) if !rest.is_empty() => {
            let mut acc = eval(first, env)?;
            for item in rest {
                let y = eval(item, env)?;
                let dim = compatible(acc, y)?;
                let alternate = match (acc.dim, y.dim) {
                    (_, None) => acc.alternate,
                    (None, _) => y.alternate,
                    _ if acc.alternate == y.alternate => acc.alternate,
                    _ => None,
                };
                acc = Value {
                    n: if name == "min" {
                        acc.n.min(y.n)
                    } else {
                        acc.n.max(y.n)
                    },
                    pitch: false,
                    contextual_length: false,
                    alternate,
                    dim,
                };
            }
            Ok(acc)
        }
        _ => Err(Error::model(format!(
            "unknown function or wrong argument count: {name}"
        ))),
    }
}
pub(super) fn eval(e: &Expr, env: &Env) -> Result<Value> {
    let err = |msg: &str| Error::model(msg).with_byte(e.span.start);
    let v = match &e.kind {
        ExprKind::Number(n) => Value {
            n: *n,
            pitch: false,
            contextual_length: false,
            alternate: None,
            dim: None,
        },
        ExprKind::RateOrDivision { rate, division } => {
            let expression = if env.contains_key("s") {
                division.as_ref().map_err(Clone::clone)?
            } else {
                rate
            };
            eval(expression, env)?
        }
        ExprKind::Quantity(n, u) => {
            let (n, d) = match u {
                Unit::Mm => (*n, LENGTH),
                Unit::Cm => (n * 10., LENGTH),
                Unit::Metre => (n * 1000., LENGTH),
                Unit::Inch => (n * 25.4, LENGTH),
                Unit::Mm2 => (*n, AREA),
                Unit::Mm3 => (*n, VOLUME),
                Unit::Cm3 | Unit::Ml => (n * 1000., VOLUME),
                Unit::Litre => (n * 1_000_000., VOLUME),
                Unit::Degree => (*n, ANGLE),
                Unit::DegreePerSecond => (*n, ANGULAR_SPEED),
                Unit::Radian => (n.to_degrees(), ANGLE),
                Unit::Gram => (*n, MASS),
                Unit::Kilogram => (n * 1000., MASS),
                Unit::Newton => (*n, FORCE),
                Unit::NewtonMetre => (n * 1000., TORQUE),
                Unit::NewtonPerMm => (*n, LINEAR_STIFFNESS),
                Unit::NewtonPerMetre => (n * 0.001, LINEAR_STIFFNESS),
                Unit::NewtonMetrePerDeg => (n * 1000., ANGULAR_STIFFNESS),
                Unit::NewtonMetrePerRad => {
                    (n * 1000. * std::f64::consts::PI / 180., ANGULAR_STIFFNESS)
                }
            };
            Value {
                n,
                pitch: false,
                contextual_length: false,
                alternate: None,
                dim: Some(d),
            }
        }
        ExprKind::Call(name, args) => {
            call(name, args, env).map_err(|s| s.with_byte(e.span.start))?
        }
        ExprKind::PointComponent(id, args) => {
            call(id, args, env).map_err(|s| s.with_byte(e.span.start))?
        }
        ExprKind::List(_)
        | ExprKind::Triple(_)
        | ExprKind::Function(..)
        | ExprKind::WorldPoints(_)
        | ExprKind::PlotGrid(..)
        | ExprKind::SewPlotRows(..)
        | ExprKind::Grid(_)
        | ExprKind::Pattern(_)
        | ExprKind::Points(_)
        | ExprKind::Formula(..)
        | ExprKind::Pair(_) => {
            return Err(err("expected scalar expression"));
        }
        ExprKind::Select(values, index) => {
            let i = typed(index, env, ParameterType::Count)?;
            if i < 0. || i >= values.len() as f64 {
                return Err(err("index outside list"));
            }
            let mut selected = eval(&values[i as usize], env)?;
            for (j, item) in values.iter().enumerate() {
                if j == i as usize {
                    continue;
                }
                let value = eval(item, env)?;
                selected.dim =
                    compatible(selected, value).map_err(|s| s.with_byte(e.span.start))?;
                selected.alternate = None;
                selected.pitch = false;
                selected.contextual_length = false;
            }
            selected
        }
        ExprKind::TripleComponent(name, axis) => {
            // Tuple bindings register their scalar components under numeric
            // keys; require exactly three, including unselected alternatives.
            if !(0..3).all(|i| env.contains_key(&format!("{name}.${i}")))
                || env.contains_key(&format!("{name}.$3"))
            {
                return Err(err(&format!("expected bound coordinate triple {name}")));
            }
            *env.get(&format!("{name}.${axis}"))
                .ok_or_else(|| err("expected coordinate triple component"))?
        }
        ExprKind::IndexedCoordinate(name, index, axis) => {
            let i = typed(index, env, ParameterType::Count)?;
            if i < 0. {
                return Err(err("index outside list"));
            }
            let field = ["x", "y"][*axis];
            selected_point_component(env, name, i as usize, field, e.span.start)?
        }
        ExprKind::IndexComponent(name, index, axis) => {
            let i = typed(index, env, ParameterType::Count)?;
            let j = typed(axis, env, ParameterType::Count)?;
            if i < 0. || j < 0. {
                return Err(err("index outside list"));
            }
            let field = match j as usize {
                0 => "x".into(),
                1 => "y".into(),
                2 => "z".into(),
                _ => (j as usize).to_string(),
            };
            if matches!(index.kind, ExprKind::Number(_)) && matches!(axis.kind, ExprKind::Number(_))
            {
                *env.get(&format!("{name}.{}.{field}", i as usize))
                    .ok_or_else(|| err("index outside list"))?
            } else {
                // Select the complete row before selecting its component.
                let mut row = Vec::new();
                for axis in ["x", "y", "z"] {
                    if env.contains_key(&format!("{name}.{}.{axis}", i as usize)) {
                        row.push(selected_point_component(
                            env,
                            name,
                            i as usize,
                            axis,
                            e.span.start,
                        )?);
                    }
                }
                let mut value = *row
                    .get(j as usize)
                    .ok_or_else(|| err("index outside list"))?;
                if !matches!(axis.kind, ExprKind::Number(_)) {
                    for (component, other) in row.into_iter().enumerate() {
                        if component != j as usize {
                            merge_selection_dimension(&mut value, other, e.span.start)?;
                        }
                    }
                }
                value
            }
        }
        ExprKind::Index(name, index) => {
            let i = typed(index, env, ParameterType::Count)?;
            let field = match i as usize {
                0 => "x".into(),
                1 => "y".into(),
                2 => "z".into(),
                _ => (i as usize).to_string(),
            };
            let component = format!("{name}.{field}");
            if let Some(value) = env
                .get(&component)
                .filter(|_| matches!(index.kind, ExprKind::Number(_)))
            {
                // Retain the legacy literal coordinate accessor.
                *value
            } else if env.contains_key(&format!("{name}.$0")) {
                if i < 0. {
                    return Err(err("index outside list"));
                }
                let mut value = *env
                    .get(&format!("{name}.${}", i as usize))
                    .ok_or_else(|| err("index outside list"))?;
                let mut j = 0usize;
                while let Some(item) = env.get(&format!("{name}.${j}")) {
                    if j != i as usize {
                        value.dim =
                            compatible(value, *item).map_err(|s| s.with_byte(e.span.start))?;
                        value.alternate = None;
                        value.pitch = false;
                        value.contextual_length = false;
                    }
                    j += 1;
                }
                value
            } else if matches!(index.kind, ExprKind::Number(_)) {
                return Err(err(&format!("unknown binding {component}")));
            } else {
                return Err(err(&format!("unknown list {name}")));
            }
        }
        ExprKind::Reference(id) if id == "pi" && !env.contains_key(id) => Value {
            n: std::f64::consts::PI,
            pitch: false,
            contextual_length: false,
            alternate: None,
            dim: None,
        },
        ExprKind::Reference(id) => env
            .scalar_reference(id)
            .map_err(|error| error.with_byte(e.span.start))?
            .ok_or_else(|| err(&format!("unknown binding {id}")))?,
        ExprKind::Negate(a) => {
            let x = eval(a, env)?;
            Value { n: -x.n, ..x }
        }
        ExprKind::Binary(a, op, b) => {
            let (x, y) = (eval(a, env)?, eval(b, env)?);
            match op {
                Op::Add | Op::Subtract => Value {
                    n: if *op == Op::Add { x.n + y.n } else { x.n - y.n },
                    pitch: false,
                    contextual_length: false,
                    alternate: None,
                    dim: compatible(x, y).map_err(|s| s.with_byte(e.span.start))?,
                },
                Op::Multiply | Op::Divide => {
                    let divide = *op == Op::Divide;
                    let mut value = product(x, y, divide).map_err(|s| s.with_byte(e.span.start))?;
                    if divide
                        && value.dim == Some(SCALAR)
                        && value.alternate.is_none()
                        && matching_length_quotient(a, b, env)
                    {
                        value.contextual_length = true;
                    }
                    value
                }
            }
        }
    };
    if !v.n.is_finite() {
        return Err(err("non-finite result"));
    }
    Ok(v)
}
pub(super) fn parameter(n: f64, kind: ParameterType) -> Result<Value> {
    if !n.is_finite()
        || (kind == ParameterType::Count && (n.fract() != 0. || n.abs() > 9007199254740991.))
    {
        return Err(Error::model(format!("invalid {kind:?} value {n}")));
    }
    let d = match kind {
        ParameterType::Length => LENGTH,
        ParameterType::Area => AREA,
        ParameterType::Volume => VOLUME,
        ParameterType::Angle => ANGLE,
        ParameterType::AngularSpeed => ANGULAR_SPEED,
        ParameterType::Mass => MASS,
        _ => SCALAR,
    };
    Ok(Value {
        n,
        pitch: false,
        contextual_length: false,
        alternate: None,
        dim: Some(d),
    })
}
pub(super) fn typed(e: &Expr, env: &Env, kind: ParameterType) -> Result<f64> {
    eval(e, env)?
        .for_kind(kind)
        .map_err(|err| err.with_byte(e.span.start))
}
pub(super) fn declared_mass(e: &Expr, env: &Env) -> Result<f64> {
    let value = eval(e, env)?;
    if value.dim != Some(MASS) && value.alternate != Some(MASS) {
        return Err(Error::model("expected mass in g or kg").with_byte(e.span.start));
    }
    if value.n <= 0. {
        return Err(Error::model("expected positive value").with_byte(e.span.start));
    }
    Ok(value.n)
}
pub(super) fn length(e: &Expr, env: &Env) -> Result<f64> {
    typed(e, env, ParameterType::Length)
}
// Plot parameters are either ratios or angles. Bare bounds acquire the
// other bound's context; explicitly incompatible quantities remain errors.
// Establish an inclusive full-turn seam before treating differing
// floating trigonometric endpoint coordinates as roundoff. The symbolic
// classes describe only the endpoint difference: a repeated value, one
// angular turn, or a ratio that differs by 360. Scalar formulas use the
// same lexical captured environments as evaluation.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Endpoint {
    Repeats,
    AngleTurn,
    RatioTurn,
    Unknown,
}

fn endpoint(
    expr: &Expr,
    env: &Env,
    formals: &BTreeMap<String, Endpoint>,
    depth: usize,
) -> Endpoint {
    use Endpoint::*;
    if depth >= 24 {
        return Unknown;
    }
    let classify = |e| endpoint(e, env, formals, depth);
    let one_degree = |e: &Expr| matches!(e.kind, ExprKind::Quantity(1., Unit::Degree));
    match &expr.kind {
        ExprKind::Number(_) | ExprKind::Quantity(..) => Repeats,
        ExprKind::Reference(name) => formals.get(name).copied().unwrap_or(Repeats),
        ExprKind::Index(name, index)
            if !formals.contains_key(name) && classify(index) == Repeats =>
        {
            Repeats
        }
        ExprKind::Negate(e) => classify(e),
        ExprKind::Binary(a, op, b) => {
            let left = classify(a);
            let right = classify(b);
            match (left, op, right) {
                (Repeats, _, Repeats) => Repeats,
                (RatioTurn, Op::Multiply, Repeats) if one_degree(b) => AngleTurn,
                (Repeats, Op::Multiply, RatioTurn) if one_degree(a) => AngleTurn,
                (AngleTurn, Op::Add | Op::Subtract, Repeats)
                | (Repeats, Op::Add | Op::Subtract, AngleTurn) => AngleTurn,
                _ => Unknown,
            }
        }
        ExprKind::Call(name, args) => {
            let classes: Vec<_> = args.iter().map(classify).collect();
            if classes.iter().all(|&c| c == Repeats) {
                Repeats
            } else if let Some(f) = env.functions.get(name) {
                if f.params.len() != classes.len() {
                    return Unknown;
                }
                let bindings = f.params.iter().cloned().zip(classes).collect();
                // Mirror scalar invocation's lexical hiding of an
                // exact formal name and its member namespace. The
                // placeholder values are never evaluated by the proof.
                let mut local = f.captured.clone();
                for name in &f.params {
                    local.bind_formal(
                        name,
                        Value {
                            n: 0.,
                            dim: Some(SCALAR),
                            pitch: false,
                            contextual_length: false,
                            alternate: None,
                        },
                    );
                }
                endpoint(&f.body, &local, &bindings, depth + 1)
            } else if matches!(name.as_str(), "sin" | "cos") && classes == [AngleTurn] {
                Repeats
            } else {
                Unknown
            }
        }
        _ => Unknown,
    }
}

pub(super) fn repeating_plot_endpoint(
    expr: &Expr,
    env: &Env,
    variable: &str,
    kind: ParameterType,
) -> bool {
    let class = match kind {
        ParameterType::Angle => Endpoint::AngleTurn,
        ParameterType::Ratio => Endpoint::RatioTurn,
        _ => return false,
    };
    let formals = BTreeMap::from([(variable.to_owned(), class)]);
    endpoint(expr, env, &formals, 0) == Endpoint::Repeats
}

pub(super) fn plot_bounds(a: &Expr, b: &Expr, env: &Env) -> Result<(f64, f64, ParameterType)> {
    let start = eval(a, env)?;
    let end = eval(b, env)?;
    let kind = if start.dim == Some(ANGLE) || end.dim == Some(ANGLE) {
        ParameterType::Angle
    } else {
        ParameterType::Ratio
    };
    Ok((
        start
            .for_kind(kind)
            .map_err(|err| err.with_byte(a.span.start))?,
        end.for_kind(kind)
            .map_err(|err| err.with_byte(b.span.start))?,
        kind,
    ))
}

pub(super) fn scalar(e: &Expr, env: &Env) -> Result<f64> {
    typed(e, env, ParameterType::Ratio)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn expr(kind: ExprKind) -> Expr {
        Expr { span: 0..1, kind }
    }

    #[test]
    fn dimensional_arithmetic_and_pitch_ratio() {
        let env = Env::new();
        let len = expr(ExprKind::Quantity(10., Unit::Mm));
        let cm = expr(ExprKind::Quantity(1.5, Unit::Cm));
        let sum = expr(ExprKind::Binary(Box::new(len), Op::Add, Box::new(cm)));
        assert_eq!(length(&sum, &env).unwrap(), 25.);

        // Length divided by bare number acts as a pitch for Count bindings.
        let pitch = expr(ExprKind::Binary(
            Box::new(expr(ExprKind::Quantity(12., Unit::Mm))),
            Op::Divide,
            Box::new(expr(ExprKind::Number(3.))),
        ));
        assert_eq!(typed(&pitch, &env, ParameterType::Count).unwrap(), 4.);
        assert_eq!(length(&pitch, &env).unwrap(), 4.);

        // Incompatible dimensions fail.
        let bad = expr(ExprKind::Binary(
            Box::new(expr(ExprKind::Quantity(5., Unit::Mm))),
            Op::Add,
            Box::new(expr(ExprKind::Quantity(10., Unit::Degree))),
        ));
        assert!(
            eval(&bad, &env)
                .unwrap_err()
                .message()
                .contains("incompatible")
        );
    }

    #[test]
    fn builtins_reject_singular_and_midpoint_inputs() {
        let env = Env::new();
        let tan90 = expr(ExprKind::Call(
            "tan".into(),
            vec![expr(ExprKind::Quantity(90., Unit::Degree))],
        ));
        assert!(
            eval(&tan90, &env)
                .unwrap_err()
                .message()
                .contains("undefined tangent")
        );

        let atan0 = expr(ExprKind::Call(
            "atan2".into(),
            vec![expr(ExprKind::Number(0.)), expr(ExprKind::Number(0.))],
        ));
        assert!(
            eval(&atan0, &env)
                .unwrap_err()
                .message()
                .contains("undefined atan2")
        );

        let half = expr(ExprKind::Call(
            "round".into(),
            vec![expr(ExprKind::Number(2.5))],
        ));
        assert!(
            eval(&half, &env)
                .unwrap_err()
                .message()
                .contains("midpoint")
        );

        let sqrt_len = expr(ExprKind::Call(
            "sqrt".into(),
            vec![expr(ExprKind::Quantity(4., Unit::Mm))],
        ));
        assert!(eval(&sqrt_len, &env).is_err());
    }

    #[test]
    fn point_component_errors_preserve_byte_span() {
        let env = Env::new();
        let e = Expr {
            kind: ExprKind::PointComponent("bogus".into(), vec![].into()),
            span: 42..47,
        };
        let err = eval(&e, &env).unwrap_err();
        assert_eq!(err.byte_offset(), Some(42));
        assert!(
            err.to_string().starts_with("byte 42: "),
            "expected byte offset prefix on PointComponent error, got: {err}"
        );

        // An inner argument failure keeps its own byte offset instead of double-prefixing.
        let inner_bad = || Expr {
            kind: ExprKind::Reference("missing".into()),
            span: 50..57,
        };
        let call_with_bad_arg = Expr {
            kind: ExprKind::Call("sin".into(), vec![inner_bad()]),
            span: 42..58,
        };
        let err = eval(&call_with_bad_arg, &env).unwrap_err();
        assert_eq!(err.byte_offset(), Some(50));
        assert_eq!(err.to_string(), "byte 50: unknown binding missing");
        let point_with_bad_arg = Expr {
            kind: ExprKind::PointComponent("sin".into(), vec![inner_bad()].into()),
            span: 42..58,
        };
        let err = eval(&point_with_bad_arg, &env).unwrap_err();
        assert_eq!(err.byte_offset(), Some(50));
        assert_eq!(err.to_string(), "byte 50: unknown binding missing");
    }

    #[test]
    fn physics_units_and_dimensional_conversions() {
        let env = Env::new();
        let force = eval(&expr(ExprKind::Quantity(5.0, Unit::Newton)), &env).unwrap();
        assert!((force.for_force_n().unwrap() - 5.0).abs() < 1e-12);
        assert!(force.for_torque_nm().is_err());

        let torque = eval(&expr(ExprKind::Quantity(0.15, Unit::NewtonMetre)), &env).unwrap();
        assert!((torque.for_torque_nm().unwrap() - 0.15).abs() < 1e-12);
        assert!(torque.for_force_n().is_err());

        // 5 N * 30 mm = 0.15 Nm
        let lever = expr(ExprKind::Binary(
            Box::new(expr(ExprKind::Quantity(5.0, Unit::Newton))),
            Op::Multiply,
            Box::new(expr(ExprKind::Quantity(30.0, Unit::Mm))),
        ));
        assert!((eval(&lever, &env).unwrap().for_torque_nm().unwrap() - 0.15).abs() < 1e-12);

        // 500 N/m == 0.5 N/mm
        let k_m = eval(&expr(ExprKind::Quantity(500.0, Unit::NewtonPerMetre)), &env).unwrap();
        assert!((k_m.for_linear_stiffness_n_per_mm().unwrap() - 0.5).abs() < 1e-12);
        assert!(k_m.for_angular_stiffness_nm_per_deg().is_err());

        // 1.8 Nm/rad == 1.8 * pi / 180 Nm/deg
        let k_rad = eval(
            &expr(ExprKind::Quantity(1.8, Unit::NewtonMetrePerRad)),
            &env,
        )
        .unwrap();
        let expected = 1.8 * std::f64::consts::PI / 180.0;
        assert!((k_rad.for_angular_stiffness_nm_per_deg().unwrap() - expected).abs() < 1e-12);
        assert!(k_rad.for_linear_stiffness_n_per_mm().is_err());
    }

    #[test]
    fn env_is_send_and_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<Env>();
    }
}
