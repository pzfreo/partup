use crate::{Parameter, ast::*};
use std::collections::BTreeMap;

#[derive(Debug)]
pub enum Section {
    Rectangle {
        width: f64,
        depth: f64,
        bore: Option<f64>,
    },
    Circle {
        diameter: f64,
    },
}
#[derive(Debug)]
pub struct Model {
    pub name: String,
    pub parameters: Vec<Parameter>,
    pub section: Section,
    pub height: f64,
    pub feature: String,
}
impl Model {
    pub fn dimensions(&self) -> [f64; 3] {
        match self.section {
            Section::Rectangle { width, depth, .. } => [width, depth, self.height],
            Section::Circle { diameter } => [diameter, diameter, self.height],
        }
    }
}

// A literal can acquire length context on addition. In a product it is a scalar.
#[derive(Clone, Copy)]
struct Value {
    n: f64,
    power: Option<i32>,
}
type Env = BTreeMap<String, Value>;
fn eval(e: &Expr, env: &Env) -> Result<Value, String> {
    let err = |msg: &str| format!("byte {}: {msg}", e.span.start);
    let v = match &e.kind {
        ExprKind::Number(n) => Value { n: *n, power: None },
        ExprKind::Reference(id) => *env
            .get(id)
            .ok_or_else(|| err(&format!("unknown binding {id}")))?,
        ExprKind::Negate(a) => {
            let x = eval(a, env)?;
            Value { n: -x.n, ..x }
        }
        ExprKind::Binary(a, op, b) => {
            let x = eval(a, env)?;
            let y = eval(b, env)?;
            match op {
                Op::Add | Op::Subtract => {
                    if matches!((x.power,y.power),(Some(i),Some(j)) if i!=j) {
                        return Err(err("incompatible dimensions"));
                    }
                    Value {
                        n: if *op == Op::Add { x.n + y.n } else { x.n - y.n },
                        power: x.power.or(y.power),
                    }
                }
                Op::Multiply | Op::Divide => {
                    let div = *op == Op::Divide;
                    if div && y.n == 0. {
                        return Err(err("division by zero"));
                    }
                    let power = if x.power.is_none() && y.power.is_none() {
                        None
                    } else {
                        let i = x.power.unwrap_or(0);
                        let j = y.power.unwrap_or(0);
                        Some(
                            if div {
                                i.checked_sub(j)
                            } else {
                                i.checked_add(j)
                            }
                            .ok_or_else(|| err("dimension overflow"))?,
                        )
                    };
                    Value {
                        n: if div { x.n / y.n } else { x.n * y.n },
                        power,
                    }
                }
            }
        }
    };
    if !v.n.is_finite() {
        return Err(err("non-finite result"));
    }
    Ok(v)
}
fn length(e: &Expr, env: &Env) -> Result<f64, String> {
    let v = eval(e, env)?;
    if !matches!(v.power, None | Some(1)) {
        return Err(format!("byte {}: expected length", e.span.start));
    }
    Ok(v.n)
}
pub fn evaluate(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<Model, String> {
    let mut env = Env::new();
    let mut parameters = vec![];
    for b in &part.bindings {
        if env.contains_key(&b.name) {
            return Err(format!("duplicate binding {}", b.name));
        }
        let val = match &b.kind {
            BindingKind::Let => eval(&b.value, &env)?,
            BindingKind::Length { range, label } => {
                let default = length(&b.value, &env)?;
                let range = [length(&range[0], &env)?, length(&range[1], &env)?];
                let n = *overrides.get(&b.name).unwrap_or(&default);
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
                });
                Value { n, power: Some(1) }
            }
        };
        env.insert(b.name.clone(), val);
    }
    for id in overrides.keys() {
        if !parameters.iter().any(|p| p.name == *id) {
            return Err(format!("unknown parameter {id}"));
        }
    }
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
    let section = match &part.sketch.profile {
        Profile::Rectangle { width, depth } => Section::Rectangle {
            width: dim(width)?,
            depth: dim(depth)?,
            bore: None,
        },
        Profile::Circle { diameter } => Section::Circle {
            diameter: dim(diameter)?,
        },
        Profile::BoredRectangle {
            width,
            depth,
            diameter,
        } => {
            let (width, depth, d) = (dim(width)?, dim(depth)?, dim(diameter)?);
            if d >= width.min(depth) {
                return Err("bore must lie strictly inside rectangle".into());
            }
            Section::Rectangle {
                width,
                depth,
                bore: Some(d),
            }
        }
    };
    Ok(Model {
        name: part.name.clone(),
        parameters,
        section,
        height: dim(&part.solid.height)?,
        feature: part.solid.name.clone(),
    })
}
