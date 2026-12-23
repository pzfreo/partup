use crate::ast::*;
struct Reader<'a> {
    nodes: usize,
    source: &'a str,
    rest: &'a str,
}

impl<'a> Reader<'a> {
    fn face_ref(&mut self) -> Result<FaceRef, String> {
        let feature = self.ident()?.into();
        self.expect(".")?;
        Ok(FaceRef {
            feature,
            role: self.ident()?.into(),
        })
    }
    fn hole(&mut self) -> Result<Hole, String> {
        let name = self.ident()?.into();
        for t in ["=", "hole", "("] {
            self.expect(t)?;
        }
        let support = self.face_ref()?;
        for t in [",", "at", ":", "["] {
            self.expect(t)?;
        }
        let x = self.expr()?;
        self.expect(",")?;
        let y = self.expr()?;
        for t in ["]", ",", "d", ":"] {
            self.expect(t)?;
        }
        let diameter = self.expr()?;
        self.expect(")")?;
        Ok(Hole {
            name,
            support,
            at: [x, y],
            diameter,
        })
    }
    fn requirement(&mut self, datum: bool) -> Result<Requirement, String> {
        let name = self.ident()?.into();
        self.expect("=")?;
        let op = self.ident()?;
        self.expect("(")?;
        let target = self.face_ref()?;
        let kind = match (datum, op) {
            (true, "face") => RequirementKind::Datum,
            (false, "size") => {
                for t in [",", "fit", ":"] {
                    self.expect(t)?;
                }
                RequirementKind::Fit(self.string()?)
            }
            (false, "position") => {
                for t in [",", "within", ":"] {
                    self.expect(t)?;
                }
                let within = self.expr()?;
                for t in [",", "from", ":", "["] {
                    self.expect(t)?;
                }
                let datum = self.ident()?.into();
                self.expect("]")?;
                RequirementKind::Position { within, datum }
            }
            _ => return Err(self.error("unsupported PMI declaration")),
        };
        self.expect(")")?;
        Ok(Requirement { name, target, kind })
    }
    fn skip(&mut self) {
        loop {
            self.rest = self.rest.trim_start();
            if !self.rest.starts_with("//") {
                break;
            }
            self.rest = self.rest.split_once('\n').map_or("", |(_, tail)| tail);
        }
    }

    fn error(&self, message: &str) -> String {
        let prefix = &self.source[..self.source.len() - self.rest.len()];
        let line = prefix.bytes().filter(|&b| b == b'\n').count() + 1;
        let column = prefix.rsplit('\n').next().unwrap_or("").chars().count() + 1;
        format!("{line}:{column}: {message}")
    }

    fn take(&mut self, token: &str) -> bool {
        self.skip();
        let Some(tail) = self.rest.strip_prefix(token) else {
            return false;
        };
        if token.ends_with(ident_char) && tail.starts_with(ident_char) {
            return false;
        }
        self.rest = tail;
        true
    }
    fn expect(&mut self, token: &str) -> Result<(), String> {
        self.take(token)
            .then_some(())
            .ok_or_else(|| self.error(&format!("expected {token:?}")))
    }
    fn ident(&mut self) -> Result<&'a str, String> {
        self.skip();
        if !self
            .rest
            .starts_with(|c: char| c.is_ascii_alphabetic() || c == '_')
        {
            return Err(self.error("expected identifier"));
        }
        let n = self
            .rest
            .find(|c| !ident_char(c))
            .unwrap_or(self.rest.len());
        let (word, tail) = self.rest.split_at(n);
        self.rest = tail;
        Ok(word)
    }
    fn string(&mut self) -> Result<String, String> {
        self.expect("\"")?;
        let (s, tail) = self
            .rest
            .split_once('"')
            .ok_or_else(|| self.error("unterminated string"))?;
        if s.contains(['\\', '\n', '\r']) {
            return Err(self.error("unsupported string escape or line break"));
        }
        self.rest = tail;
        Ok(s.to_owned())
    }
    fn number(&mut self) -> Result<f64, String> {
        self.skip();
        let digits = |s: &str| s.bytes().take_while(u8::is_ascii_digit).count();
        let mut n = digits(self.rest);
        if n == 0 {
            return Err(self.error("expected unsigned decimal"));
        }
        if self.rest[n..].starts_with('.') && !self.rest[n..].starts_with("..") {
            let places = digits(&self.rest[n + 1..]);
            if places == 0 {
                return Err(self.error("expected fractional digits"));
            }
            n += 1 + places;
        }
        let (value, tail) = self.rest.split_at(n);
        if tail.starts_with(ident_char) {
            return Err(self.error("unexpected numeric suffix"));
        }
        let v = value
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .ok_or_else(|| self.error("invalid number"))?;
        self.rest = tail;
        Ok(v)
    }
    fn offset(&self) -> usize {
        self.source.len() - self.rest.len()
    }
    fn expr(&mut self) -> Result<Expr, String> {
        self.binary(0, 0)
    }
    fn binary(&mut self, min: u8, depth: usize) -> Result<Expr, String> {
        if depth == 0 {
            self.nodes = 0;
        }
        self.nodes += 1;
        if self.nodes > 128 || depth > 64 {
            return Err(self.error("expression nesting limit"));
        }
        self.skip();
        let start = self.offset();
        let kind = if self.take("-") {
            ExprKind::Negate(Box::new(self.binary(3, depth + 1)?))
        } else if self.take("(") {
            let inner = self.binary(0, depth + 1)?;
            self.expect(")")?;
            inner.kind
        } else if self.rest.starts_with(|c: char| c.is_ascii_digit()) {
            ExprKind::Number(self.number()?)
        } else {
            ExprKind::Reference(self.ident()?.into())
        };
        let mut lhs = Expr {
            span: start..self.offset(),
            kind,
        };
        let mut count = 0;
        loop {
            self.skip();
            let (op, prec) = match self.rest.as_bytes().first() {
                Some(b'+') => (Op::Add, 1),
                Some(b'-') => (Op::Subtract, 1),
                Some(b'*') => (Op::Multiply, 2),
                Some(b'/') => (Op::Divide, 2),
                _ => break,
            };
            if prec < min {
                break;
            }
            count += 1;
            if count > 64 {
                return Err(self.error("too many operators"));
            }
            self.rest = &self.rest[1..];
            let rhs = self.binary(prec + 1, depth + 1)?;
            lhs = Expr {
                span: start..rhs.span.end,
                kind: ExprKind::Binary(Box::new(lhs), op, Box::new(rhs)),
            };
        }
        Ok(lhs)
    }
    fn circle(&mut self) -> Result<Expr, String> {
        self.expect("circle")?;
        self.expect("(")?;
        self.expect("d")?;
        self.expect(":")?;
        let d = self.expr()?;
        self.expect(")")?;
        Ok(d)
    }
    fn profile(&mut self) -> Result<Profile, String> {
        if !self.take("rect") {
            return Ok(Profile::Circle {
                diameter: self.circle()?,
            });
        }
        self.expect("(")?;
        let width = self.expr()?;
        self.expect(",")?;
        let depth = self.expr()?;
        self.expect(")")?;
        if self.take("-") {
            Ok(Profile::BoredRectangle {
                width,
                depth,
                diameter: self.circle()?,
            })
        } else {
            Ok(Profile::Rectangle { width, depth })
        }
    }
}
fn ident_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}
pub fn parse(source: &str) -> Result<Part, String> {
    let mut r = Reader {
        source,
        rest: source,
        nodes: 0,
    };
    r.expect("partdown")?;
    r.expect("2")?;
    r.expect("part")?;
    let name = r.string()?;
    r.expect("{")?;
    let mut bindings = vec![];
    loop {
        let param = r.take("param");
        if !param && !r.take("let") {
            break;
        }
        let id = r.ident()?.to_owned();
        if param {
            r.expect(":")?;
            r.expect("length")?;
        }
        r.expect("=")?;
        let value = r.expr()?;
        let kind = if param {
            r.expect("in")?;
            let low = r.expr()?;
            r.expect("..")?;
            let high = r.expr()?;
            BindingKind::Length {
                range: [Box::new(low), Box::new(high)],
                label: r.string()?,
            }
        } else {
            BindingKind::Let
        };
        bindings.push(Binding {
            name: id,
            value,
            kind,
        });
    }
    r.expect("sketch")?;
    let id = r.ident()?.into();
    r.expect("on")?;
    r.expect("xy")?;
    r.expect("{")?;
    let profile_name = r.ident()?.into();
    r.expect("=")?;
    let profile = r.profile()?;
    r.expect("}")?;
    let sketch = Sketch {
        name: id,
        profile_name,
        profile,
    };
    let feature = r.ident()?.into();
    r.expect("=")?;
    r.expect("extrude")?;
    r.expect("(")?;
    let target = r.ident()?.into();
    r.expect(",")?;
    let height = r.expr()?;
    r.expect(")")?;
    let solid = Extrusion {
        name: feature,
        sketch: target,
        height,
    };
    let mut hole = None;
    let mut requirements = vec![];
    while !r.take("}") {
        if r.take("datum") {
            requirements.push(r.requirement(true)?);
        } else if r.take("tolerance") {
            requirements.push(r.requirement(false)?);
        } else if hole.is_none() && requirements.is_empty() {
            hole = Some(r.hole()?);
        } else {
            return Err(r.error("expected datum, tolerance or closing brace"));
        }
    }
    r.skip();
    if !r.rest.is_empty() {
        return Err(r.error("unexpected trailing input"));
    }
    Ok(Part {
        name,
        bindings,
        sketch,
        solid,
        hole,
        requirements,
    })
}
