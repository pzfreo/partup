//! Numeric evaluation. Bare literals acquire context on addition and assignment.
use crate::{ast::*, ir::ParameterType};
use std::collections::BTreeMap;

type Dimension = [i32; 2];
const LENGTH: Dimension = [1, 0];
const ANGLE: Dimension = [0, 1];
const SCALAR: Dimension = [0, 0];
#[derive(Clone, Copy)]
pub(crate) struct Value {
    n: f64,
    dim: Option<Dimension>,
}
pub(crate) type Overrides = BTreeMap<String, Value>;

// Public numeric overrides (including --set) take their units from the
// declaration. Source expressions keep their dimensions until binding.
pub(crate) fn numeric_overrides(raw: &BTreeMap<String, f64>) -> Overrides {
    raw.iter()
        .map(|(key, &n)| (key.clone(), Value { n, dim: None }))
        .collect()
}

impl Value {
    pub(super) fn for_kind(self, kind: ParameterType) -> Result<f64, String> {
        let expected = parameter(self.n, kind)?;
        if self.dim.is_some() && self.dim != expected.dim {
            return Err(format!("expected {kind:?}"));
        }
        Ok(self.n)
    }
}

#[derive(Default, Clone)]
pub(crate) struct Env {
    pub(super) arguments: BTreeMap<String, Overrides>,
    pub(super) values: BTreeMap<String, Value>,
    functions: BTreeMap<String, std::rc::Rc<Function>>,
    calls: std::rc::Rc<std::cell::Cell<usize>>,
    depth: usize,
}
struct Function {
    params: Vec<String>,
    body: std::sync::Arc<Expr>,
    captured: Env,
}
impl Env {
    pub(super) fn insert(&mut self, key: String, v: Value) -> Option<Value> {
        self.values.insert(key, v)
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
        self.functions.insert(name.into(), std::rc::Rc::new(f));
    }
    pub(crate) fn argument(&self, e: &Expr) -> Result<Value, String> {
        eval(e, self)
    }
    pub(crate) fn typed(&self, e: &Expr, k: ParameterType) -> Result<f64, String> {
        typed(e, self, k)
    }
}
impl std::ops::Deref for Env {
    type Target = BTreeMap<String, Value>;
    fn deref(&self) -> &Self::Target {
        &self.values
    }
}
impl std::ops::DerefMut for Env {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.values
    }
}
fn compatible(x: Value, y: Value) -> Result<Option<Dimension>, String> {
    if matches!((x.dim,y.dim),(Some(a),Some(b)) if a!=b) {
        return Err("incompatible dimensions".into());
    }
    Ok(x.dim.or(y.dim))
}
fn product(x: Value, y: Value, divide: bool) -> Result<Value, String> {
    if divide && y.n == 0. {
        return Err("division by zero".into());
    }
    let mut dim = None;
    if x.dim.is_some() || y.dim.is_some() {
        let a = x.dim.unwrap_or(SCALAR);
        let b = y.dim.unwrap_or(SCALAR);
        let mut d = SCALAR;
        for i in 0..2 {
            d[i] = if divide {
                a[i].checked_sub(b[i])
            } else {
                a[i].checked_add(b[i])
            }
            .ok_or("dimension overflow")?;
        }
        // Scaling an untyped literal by a dimensionless factor leaves it
        // contextual. A ratio of two typed lengths is still a strict scalar.
        if d != SCALAR || (x.dim.is_some() && (divide || y.dim.is_some())) {
            dim = Some(d);
        }
    }
    Ok(Value {
        n: if divide { x.n / y.n } else { x.n * y.n },
        dim,
    })
}
fn call(name: &str, args: &[Expr], env: &Env) -> Result<Value, String> {
    if let Some(f) = env.functions.get(name) {
        if f.params.len() != args.len() || env.depth >= 24 || env.calls.get() >= 65536 {
            return Err("invalid scalar formula arity or expansion limit".into());
        }
        env.calls.set(env.calls.get() + 1);
        let mut local = f.captured.clone();
        local.depth = env.depth + 1;
        for (k, arg) in f.params.iter().zip(args) {
            local.insert(k.clone(), eval(arg, env)?);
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
                _ if deg.rem_euclid(180.) == 90. => return Err("undefined tangent".into()),
                _ => r.tan(),
            };
            Ok(Value {
                n,
                dim: Some(SCALAR),
            })
        }
        ("atan2", [a, b]) => {
            let (y, x) = (eval(a, env)?, eval(b, env)?);
            compatible(y, x)?;
            if y.n == 0. && x.n == 0. {
                return Err("undefined atan2".into());
            }
            Ok(Value {
                n: y.n.atan2(x.n).to_degrees(),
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
                dim: Some(ANGLE),
            })
        }
        ("sqrt", [a]) => {
            let v = eval(a, env)?;
            if v.n < 0. || v.dim.is_some_and(|d| d.iter().any(|p| p % 2 != 0)) {
                return Err("invalid square root".into());
            }
            Ok(Value {
                n: v.n.sqrt(),
                dim: v.dim.map(|d| d.map(|p| p / 2)),
            })
        }
        ("floor", [a]) => {
            let v = eval(a, env)?;
            if v.dim.is_some_and(|d| d != SCALAR) {
                return Err("floor requires a scalar".into());
            }
            Ok(Value {
                n: v.n.floor(),
                ..v
            })
        }
        ("abs", [a]) => {
            let v = eval(a, env)?;
            Ok(Value { n: v.n.abs(), ..v })
        }
        ("min" | "max", [a, b]) => {
            let (x, y) = (eval(a, env)?, eval(b, env)?);
            Ok(Value {
                n: if name == "min" {
                    x.n.min(y.n)
                } else {
                    x.n.max(y.n)
                },
                dim: compatible(x, y)?,
            })
        }
        _ => Err(format!("unknown function or wrong argument count: {name}")),
    }
}
pub(super) fn eval(e: &Expr, env: &Env) -> Result<Value, String> {
    let err = |msg: &str| format!("byte {}: {msg}", e.span.start);
    let v = match &e.kind {
        ExprKind::Number(n) => Value { n: *n, dim: None },
        ExprKind::Quantity(n, u) => {
            let (n, d) = match u {
                Unit::Mm => (*n, LENGTH),
                Unit::Cm => (n * 10., LENGTH),
                Unit::Metre => (n * 1000., LENGTH),
                Unit::Degree => (*n, ANGLE),
                Unit::Radian => (n.to_degrees(), ANGLE),
            };
            Value { n, dim: Some(d) }
        }
        ExprKind::Call(name, args) => call(name, args, env).map_err(|s| err(&s))?,
        ExprKind::PointComponent(id, args) => call(id, args, env)?,
        ExprKind::List(_)
        | ExprKind::Triple(_)
        | ExprKind::Function(..)
        | ExprKind::WorldPoints(_)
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
                selected.dim = compatible(selected, value).map_err(|msg| err(&msg))?;
            }
            selected
        }
        ExprKind::Reference(id) if id == "pi" && !env.contains_key(id) => Value {
            n: std::f64::consts::PI,
            dim: None,
        },
        ExprKind::Reference(id) => *env
            .get(id)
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
                    dim: compatible(x, y).map_err(|s| err(&s))?,
                },
                Op::Multiply | Op::Divide => {
                    product(x, y, *op == Op::Divide).map_err(|s| err(&s))?
                }
            }
        }
    };
    if !v.n.is_finite() {
        return Err(err("non-finite result"));
    }
    Ok(v)
}
pub(super) fn parameter(n: f64, kind: ParameterType) -> Result<Value, String> {
    if !n.is_finite()
        || (kind == ParameterType::Count && (n.fract() != 0. || n.abs() > 9007199254740991.))
    {
        return Err(format!("invalid {kind:?} value {n}"));
    }
    let d = match kind {
        ParameterType::Length => LENGTH,
        ParameterType::Angle => ANGLE,
        _ => SCALAR,
    };
    Ok(Value { n, dim: Some(d) })
}
pub(super) fn typed(e: &Expr, env: &Env, kind: ParameterType) -> Result<f64, String> {
    eval(e, env)?
        .for_kind(kind)
        .map_err(|reason| format!("byte {}: {reason}", e.span.start))
}
pub(super) fn length(e: &Expr, env: &Env) -> Result<f64, String> {
    typed(e, env, ParameterType::Length)
}
pub(super) fn scalar(e: &Expr, env: &Env) -> Result<f64, String> {
    typed(e, env, ParameterType::Ratio)
}
