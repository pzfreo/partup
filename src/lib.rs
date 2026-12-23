//! Independent, deliberately narrow Partdown 2 front end.

#[derive(Debug, PartialEq)]
pub struct Parameter {
    pub name: String,
    pub default: f64,
    pub range: [f64; 2],
    pub label: String,
}

#[derive(Debug, PartialEq)]
pub struct Blank {
    pub name: String,
    pub parameters: Vec<Parameter>,
    /// Width, depth and extrusion distance at default parameter values, in mm.
    pub dimensions: [f64; 3],
}

struct Reader<'a> {
    source: &'a str,
    rest: &'a str,
}

impl<'a> Reader<'a> {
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
    fn length(&mut self, params: &[Parameter]) -> Result<f64, String> {
        self.skip();
        let v = if self.rest.starts_with(|c: char| c.is_ascii_digit()) {
            self.number()?
        } else {
            let id = self.ident()?;
            params
                .iter()
                .find(|p| p.name == id)
                .ok_or_else(|| self.error(&format!("unknown parameter {id}")))?
                .default
        };
        if v <= 0. {
            return Err(self.error("expected positive dimension"));
        }
        Ok(v)
    }
}

fn ident_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}

/// Parse the complete rectangular blank subset. No kernel operations are performed.
pub fn parse_blank(source: &str) -> Result<Blank, String> {
    let mut r = Reader {
        source,
        rest: source,
    };
    r.expect("partdown")?;
    r.expect("2")?;
    r.expect("part")?;
    let name = r.string()?;
    r.expect("{")?;
    let mut parameters = Vec::<Parameter>::new();
    while r.take("param") {
        let id = r.ident()?;
        if parameters.iter().any(|p| p.name == id) {
            return Err(r.error("duplicate parameter"));
        }
        r.expect(":")?;
        r.expect("length")?;
        r.expect("=")?;
        let default = r.number()?;
        r.expect("in")?;
        let low = r.number()?;
        r.expect("..")?;
        let high = r.number()?;
        if !(low..=high).contains(&default) {
            return Err(r.error("default outside range"));
        }
        parameters.push(Parameter {
            name: id.into(),
            default,
            range: [low, high],
            label: r.string()?,
        });
    }
    r.expect("sketch")?;
    let sketch = r.ident()?;
    r.expect("on")?;
    r.expect("xy")?;
    r.expect("{")?;
    r.ident()?;
    r.expect("=")?;
    r.expect("rect")?;
    r.expect("(")?;
    let width = r.length(&parameters)?;
    r.expect(",")?;
    let depth = r.length(&parameters)?;
    r.expect(")")?;
    r.expect("}")?;
    r.ident()?;
    r.expect("=")?;
    r.expect("extrude")?;
    r.expect("(")?;
    r.expect(sketch)?;
    r.expect(",")?;
    let height = r.length(&parameters)?;
    r.expect(")")?;
    r.expect("}")?;
    r.skip();
    if !r.rest.is_empty() {
        return Err(r.error("unexpected trailing input"));
    }
    Ok(Blank {
        name,
        parameters,
        dimensions: [width, depth, height],
    })
}
