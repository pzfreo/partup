mod version;
pub(crate) use version::document;
pub use version::{DocumentHeader, DocumentKind, LanguageVersion, document_header};
mod declarations;
#[cfg(feature = "experimental")]
mod precision;
mod sculpt;
mod selectors;
mod sketch;
use crate::ast::*;
use crate::ir::{Metadata, ParameterType};
use crate::{Error, Result};
pub(crate) struct Reader<'a> {
    version: LanguageVersion,
    nodes: usize,
    rate_suffixes: usize,
    legacy_rate_division: bool,
    parameter_default: Option<bool>,
    mass_units: bool,
    in_binding: Option<InBinding>,
    formulas: std::collections::BTreeMap<String, usize>,
    world_formulas: std::collections::BTreeSet<String>,
    source: &'a str,
    rest: &'a str,
    context: Vec<String>,
    qualified_placement_members: Vec<(String, String)>,
    qualified_scalar_members: Vec<(String, String, usize)>,
}

#[derive(Clone, Copy)]
enum InBinding {
    Value,
    Function(usize),
}
impl InBinding {
    fn from_expr(expr: &Expr) -> Self {
        match &expr.kind {
            ExprKind::Function(args, _) => Self::Function(args.len()),
            _ => Self::Value,
        }
    }

    fn accepts(self, expr: &Expr) -> bool {
        match (self, &leading_expr(expr).kind) {
            (
                Self::Value,
                ExprKind::Reference(name)
                | ExprKind::Index(name, _)
                | ExprKind::IndexComponent(name, _, _),
            ) => name == "in" || name.starts_with("in."),
            (Self::Function(arity), ExprKind::Call(name, args)) => {
                name == "in" && args.len() == arity
            }
            _ => false,
        }
    }
}

// Lookahead examines the leading source operand, independently of evaluation.
// Both readings of a compact rate share that operand; either can represent it.
fn leading_expr(mut expr: &Expr) -> &Expr {
    loop {
        expr = match &expr.kind {
            ExprKind::Binary(left, _, _) => left,
            ExprKind::RateOrDivision { rate, division } => division.as_ref().unwrap_or(rate),
            _ => return expr,
        };
    }
}

#[derive(Clone, Copy)]
pub(super) struct Snapshot<'a> {
    rest: &'a str,
    nodes: usize,
    context_len: usize,
    rate_suffixes: usize,
    qualified_placements_len: usize,
    qualified_scalars_len: usize,
}

impl<'a> Reader<'a> {
    pub(super) fn snapshot(&self) -> Snapshot<'a> {
        Snapshot {
            rest: self.rest,
            nodes: self.nodes,
            context_len: self.context.len(),
            rate_suffixes: self.rate_suffixes,
            qualified_placements_len: self.qualified_placement_members.len(),
            qualified_scalars_len: self.qualified_scalar_members.len(),
        }
    }

    pub(super) fn restore(&mut self, snap: Snapshot<'a>) {
        self.rest = snap.rest;
        self.nodes = snap.nodes;
        self.rate_suffixes = snap.rate_suffixes;
        self.context.truncate(snap.context_len);
        self.qualified_placement_members
            .truncate(snap.qualified_placements_len);
        self.qualified_scalar_members
            .truncate(snap.qualified_scalars_len);
    }

    pub(super) fn in_context<T>(
        &mut self,
        ctx: impl Into<String>,
        f: impl FnOnce(&mut Self) -> Result<T>,
    ) -> Result<T> {
        self.context.push(ctx.into());
        let res = f(self);
        self.context.pop();
        res
    }

    pub(super) fn try_parse<T>(&mut self, f: impl FnOnce(&mut Self) -> Result<T>) -> Option<T> {
        let snap = self.snapshot();
        match f(self) {
            Ok(value) => Some(value),
            Err(_) => {
                self.restore(snap);
                None
            }
        }
    }

    fn new(source: &'a str) -> Self {
        Self {
            source,
            rest: source,
            version: LanguageVersion::V2,
            nodes: 0,
            rate_suffixes: 0,
            legacy_rate_division: false,
            parameter_default: None,
            mass_units: false,
            in_binding: None,
            formulas: Default::default(),
            world_formulas: Default::default(),
            context: Vec::new(),
            qualified_placement_members: Vec::new(),
            qualified_scalar_members: Vec::new(),
        }
    }

    pub(crate) fn byte_offset(&self) -> usize {
        self.source.len() - self.rest.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.rest.is_empty()
    }

    fn plot_range(&mut self) -> Result<(String, [Expr; 3])> {
        self.expect("(")?;
        let var = self.ident()?.to_string();
        let mut values = vec![];
        for key in ["from", "to", "count", "at"] {
            self.expect(",")?;
            self.expect(key)?;
            self.expect(":")?;
            if key != "at" {
                values.push(self.expr()?);
            }
        }
        Ok((var, values.try_into().unwrap()))
    }
    fn discard_formal_scalar_requests(&mut self, start: Snapshot<'_>, args: &[String]) {
        let references = self
            .qualified_scalar_members
            .split_off(start.qualified_scalars_len);
        self.qualified_scalar_members.extend(
            references
                .into_iter()
                .filter(|(alias, _, _)| !args.contains(alias)),
        );
    }
    fn binding_value(&mut self, name: &str) -> Result<Expr> {
        let start = self.offset();
        let mark = self.snapshot();
        self.skip();
        if self.rest.starts_with('[')
            && let Some(selected) = self.try_parse(|r| {
            r.expect("[")?;
            r.expect("[")?;
            r.restore(mark);
            let e = r.expr()?;
            if matches!(&e.kind, ExprKind::Select(items, _) if items.iter().all(|item| matches!(item.kind, ExprKind::Pair(_) | ExprKind::Triple(_) | ExprKind::List(_)))) {
                Ok(e)
            } else {
                Err(r.error("expected selected list"))
            }
        }) {
            return Ok(selected);
        }
        if self.take("[") && self.take("[") {
            self.skip();
            if self.rest.starts_with('[') && self.try_parse(|r| r.unindexed_triple()).is_some() {
                self.restore(mark);
                self.expect("[")?;
                self.expect("[")?;
                let mut rows = vec![];
                let mut count = 0;
                loop {
                    let mut row = vec![];
                    loop {
                        count += 1;
                        if count > 16384 {
                            return Err(self.error("skin grid point limit"));
                        }
                        row.push(*self.triple()?);
                        if !self.take(",") {
                            break;
                        }
                    }
                    self.expect("]")?;
                    if row.len() < 2 || rows.first().is_some_and(|r: &Vec<_>| r.len() != row.len())
                    {
                        return Err(self.error("expected rectangular skin grid"));
                    }
                    rows.push(row);
                    if !self.take(",") {
                        break;
                    }
                    self.expect("[")?;
                }
                self.expect("]")?;
                if rows.len() < 2 {
                    return Err(self.error("skin requires at least two rows"));
                }
                return Ok(Expr {
                    span: start..self.offset(),
                    kind: ExprKind::Grid(rows),
                });
            }
        }
        self.restore(mark);
        if self.take("[") {
            let inner = self.snapshot();
            if self.take("[") {
                self.restore(inner);
                if let Some(p) = self.try_parse(|r| r.unindexed_triple()) {
                    let mut points = vec![*p];
                    while self.take(",") {
                        if points.len() >= 1024 {
                            return Err(self.error("world point limit"));
                        }
                        points.push(*self.triple()?);
                    }
                    self.expect("]")?;
                    return Ok(Expr {
                        span: start..self.offset(),
                        kind: ExprKind::WorldPoints(points),
                    });
                }
            }
        }
        self.restore(mark);
        if self.take("plot") {
            let outer = self.plot_range()?;
            if self.take("plot") {
                let inner = self.plot_range()?;
                let p = self.triple()?;
                self.expect(")")?;
                self.expect(")")?;
                return Ok(Expr {
                    span: start..self.offset(),
                    kind: ExprKind::PlotGrid(Box::new([outer, inner]), p),
                });
            }
        }
        self.restore(mark);
        if (self.take("grid")
            || self.take("row")
            || self.take("ring")
            || self.take("mirrored")
            || self.take("plot"))
            && self.take("(")
        {
            self.restore(mark);
            let p = self.placements()?;
            return Ok(Expr {
                span: start..self.offset(),
                kind: ExprKind::Pattern(Box::new(p)),
            });
        }
        self.restore(mark);
        if !self.take("formula") {
            if self.take("[") && self.take("[") {
                self.restore(mark);
                if let Some(pts) = self.try_parse(|r| r.points()) {
                    return Ok(Expr {
                        span: start..self.offset(),
                        kind: ExprKind::Points(pts),
                    });
                }
            }
            self.restore(mark);
            return self.expr();
        }
        self.expect("(")?;
        let mut args = vec![];
        while !self.take("is") {
            let key = self.ident()?.to_owned();
            if args.contains(&key) {
                return Err(self.error("duplicate formula parameter"));
            }
            args.push(key);
            self.expect(",")?;
        }
        self.expect(":")?;
        self.skip();
        // Scalar formula bodies share ordinary expression parsing. Leave
        // profile calls and literal points to the existing profile grammar.
        let start_body = self.snapshot();
        let head = self.ident().ok();
        self.restore(start_body);
        if !head.is_some_and(|k| self.formulas.contains_key(k))
            && matches!(
                head,
                Some(
                    "sqrt"
                        | "sin"
                        | "cos"
                        | "tan"
                        | "asin"
                        | "acos"
                        | "atan"
                        | "atan2"
                        | "abs"
                        | "min"
                        | "max"
                        | "floor"
                )
            )
        {
            let expr = self.expr()?;
            self.expect(")")?;
            self.discard_formal_scalar_requests(start_body, &args);
            return Ok(Expr {
                span: start..self.offset(),
                kind: ExprKind::Function(args, std::sync::Arc::new(expr)),
            });
        }
        if !self.rest.starts_with('[')
            && !matches!(
                head,
                Some(
                    "circle"
                        | "rect"
                        | "ellipse"
                        | "polygon"
                        | "ngon"
                        | "gear"
                        | "path"
                        | "stroke"
                        | "slot"
                        | "move"
                        | "turn"
                        | "rotate"
                        | "mirror"
                        | "repeat"
                        | "spin"
                        | "plot"
                        | "offset"
                        | "spline"
                        | "group"
                )
            )
            && !head.is_some_and(|k| self.formulas.contains_key(k))
            && let Some(expr) = self.try_parse(|r| {
                let expr = r.expr()?;
                // Reject profile `round(shape, r)` (2+ args) while allowing scalar `round(x)`
                // and parameters named `round` (`formula(round, is: round + 1)`).
                if head == Some("round")
                    && matches!(&leading_expr(&expr).kind, ExprKind::Call(n, a) if n == "round" && a.len() != 1)
                {
                    return Err(r.error("expected profile round"));
                }
                r.expect(")")?;
                Ok(expr)
            })
        {
            self.discard_formal_scalar_requests(start_body, &args);
            return Ok(Expr {
                span: start..self.offset(),
                kind: ExprKind::Function(args, std::sync::Arc::new(expr)),
            });
        }
        let body = if head == Some("group") {
            Profile::SculptGroup(Box::new(self.sculpt_item(0)?))
        } else if self.take("plot") {
            let (var, range) = self.plot_range()?;
            let point = self.triple()?;
            self.expect(")")?;
            Profile::Plot {
                var,
                range: Box::new(range),
                point,
            }
        } else if self.rest.starts_with('[') {
            if let Some(points) = self.try_parse(|r| {
                r.expect("[")?;
                let mut points = Vec::new();
                loop {
                    r.skip();
                    if !r.rest.starts_with('[') {
                        return Err(r.error("expected spatial station triple"));
                    }
                    points.push(*r.unindexed_triple()?);
                    if points.len() > 256 {
                        return Err(r.error("tube path limit"));
                    }
                    if !r.take(",") {
                        break;
                    }
                }
                r.expect("]")?;
                Ok(points)
            }) {
                Profile::WorldPointList(points)
            } else if let Some(point) = self.try_parse(|r| r.unindexed_triple()) {
                Profile::WorldPoint((*point).map(std::sync::Arc::new))
            } else {
                Profile::Point((*self.coord()?).map(std::sync::Arc::new))
            }
        } else {
            self.shape(0, 0)?
        };
        self.expect(")")?;
        if self.formulas.insert(name.into(), args.len()).is_some() {
            return Err(self.error("duplicate formula"));
        }
        if matches!(body, Profile::WorldPoint(_)) {
            self.world_formulas.insert(name.into());
        }
        self.discard_formal_scalar_requests(start_body, &args);
        Ok(Expr {
            span: start..self.offset(),
            kind: ExprKind::Formula(args, Box::new(body)),
        })
    }
    pub(crate) fn skip(&mut self) {
        loop {
            self.rest = self.rest.trim_start();
            if !self.rest.starts_with("//") {
                break;
            }
            self.rest = self.rest.split_once('\n').map_or("", |(_, tail)| tail);
        }
    }

    pub(crate) fn error(&self, message: &str) -> Error {
        self.error_at(self.offset(), message)
    }
    pub(super) fn error_at(&self, offset: usize, message: &str) -> Error {
        Error::syntax(message).at_offset(self.source, offset)
    }

    pub(super) fn take_unit(&mut self, unit: &str) -> bool {
        let saved = self.rest;
        if self.mass_units && matches!(unit, "g" | "kg") {
            self.skip();
        }
        let trimmed = self.rest.trim_start_matches([' ', '\t']);
        let Some(tail) = trimmed.strip_prefix(unit) else {
            self.rest = saved;
            return false;
        };
        if tail.starts_with(ident_char) {
            self.rest = saved;
            return false;
        }
        // Do not consume a following statement or named-argument identifier
        // (e.g. `let d = 4 g = tube(...)` or `layer: 0.2 walls: 3`) as a unit.
        let after = if self.mass_units && matches!(unit, "g" | "kg") {
            self.rest = tail;
            self.skip();
            self.rest
        } else {
            tail.trim_start_matches([' ', '\t'])
        };
        if after.starts_with(['=', ':', '(']) {
            self.rest = saved;
            return false;
        }
        self.rest = tail;
        true
    }

    fn take_area_unit(&mut self) -> bool {
        // An attached suffix is a quantity, never a following identifier.
        if let Some(tail) = self.rest.strip_prefix("mm2")
            && !tail.starts_with(ident_char)
        {
            self.rest = tail;
            return true;
        }
        let before = self.snapshot();
        if !self.take_unit("mm2") {
            return false;
        }
        // A separated identifier can name a following feature even when
        // the assignment token is separated from the name by a comment.
        let after = self.snapshot();
        self.skip();
        let following_identifier = self.rest.starts_with(['=', ':', '(']);
        self.restore(after);
        if following_identifier {
            self.restore(before);
            return false;
        }
        true
    }

    fn take_rate_unit(&mut self) -> bool {
        if self.legacy_rate_division {
            return false;
        }
        let before = self.snapshot();
        if !self.take_unit("deg/s") {
            return false;
        }
        // Qualified or indexed identifiers belong to the legacy expression.
        let qualified = self.rest.starts_with('.') && !self.rest.starts_with("..");
        let after = self.snapshot();
        self.skip();
        let continued_reference = self.rest.starts_with(['[', '(']);
        self.restore(after);
        if qualified || continued_reference {
            self.restore(before);
            return false;
        }
        self.rate_suffixes += 1;
        true
    }
    pub(super) fn take_inch_unit(&mut self) -> bool {
        if self.version != LanguageVersion::V3 {
            return false;
        }
        if self.take_unit("inch") {
            return true;
        }
        // The attached spelling is lexically a quantity even before a
        // parenthesis. The spaced spelling may be a range keyword.
        if let Some(tail) = self.rest.strip_prefix("in")
            && !tail.starts_with(ident_char)
        {
            self.rest = tail;
            return true;
        }
        let before = self.snapshot();
        if !self.take_unit("in") {
            return false;
        }
        let after = self.snapshot();
        self.skip();
        let following_identifier = self.rest.starts_with(['=', ':', '(']);
        self.restore(after);
        if following_identifier {
            self.restore(before);
            return false;
        }
        if let Some(typed) = self.parameter_default {
            // Probe both readings of the range separator without recursively
            // probing inside a bound. An untyped bare default cannot infer
            // a parameter dimension, so a viable repeated keyword wins.
            self.parameter_default = None;
            let repeated = self.take("in") && self.expr().is_ok() && self.take("..");
            self.restore(after);
            let legacy = self.expr();
            let range = legacy.is_ok_and(|bound| {
                (!repeated || (typed && self.in_binding.is_some_and(|b| b.accepts(&bound))))
                    && self.take("..")
            });
            self.parameter_default = Some(typed);
            self.restore(if range { before } else { after });
            return !range;
        }
        true
    }

    fn require_experimental(&self) -> Result<()> {
        if cfg!(feature = "experimental") {
            Ok(())
        } else {
            Err(Error::feature_disabled(crate::EXPERIMENTAL_DISABLED)
                .at_offset(self.source, self.offset()))
        }
    }

    pub(crate) fn take(&mut self, token: &str) -> bool {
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
    // Some declaration keywords also name features when followed by an assignment.
    fn take_declaration(&mut self, token: &str) -> bool {
        let mark = self.snapshot();
        if !self.take(token) {
            return false;
        }
        self.skip();
        if self.rest.starts_with('=') {
            self.restore(mark);
            return false;
        }
        true
    }
    pub(crate) fn expect(&mut self, token: &str) -> Result<()> {
        self.take(token).then_some(()).ok_or_else(|| {
            if matches!(token, ")" | ",")
                && let Some(ctx) = self.context.last()
            {
                self.error(&format!("expected {token:?} in {ctx}"))
            } else {
                self.error(&format!("expected {token:?}"))
            }
        })
    }
    pub(crate) fn ident(&mut self) -> Result<&'a str> {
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
    fn part_ref(&mut self) -> Result<PartRef> {
        self.skip();
        if self.rest.starts_with('"') {
            self.string().map(PartRef::File)
        } else {
            Ok(PartRef::Alias(self.ident()?.to_owned()))
        }
    }
    pub(crate) fn string(&mut self) -> Result<String> {
        self.expect("\"")?;
        let mut text = String::new();
        loop {
            let end = self
                .rest
                .find(['"', '\\', '\n', '\r'])
                .ok_or_else(|| self.error("unterminated string"))?;
            text.push_str(&self.rest[..end]);
            self.rest = &self.rest[end..];
            if let Some(tail) = self.rest.strip_prefix('"') {
                self.rest = tail;
                return Ok(text);
            }
            self.rest = self
                .rest
                .strip_prefix("\\\"")
                .ok_or_else(|| self.error("unsupported string escape or line break"))?;
            text.push('"');
        }
    }
    pub(crate) fn number(&mut self) -> Result<f64> {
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
        if self.rest[n..].starts_with(['e', 'E']) {
            n += 1;
            if self.rest[n..].starts_with(['+', '-']) {
                n += 1;
            }
            let places = digits(&self.rest[n..]);
            if places == 0 {
                return Err(self.error("expected exponent digits"));
            }
            n += places;
        }
        let (value, tail) = self.rest.split_at(n);
        if tail.starts_with(ident_char)
            && ![
                "deg", "rad", "mm2", "mm3", "cm3", "mm", "cm", "mL", "m", "L", "inch", "kg", "g",
                "Nm", "N", "in",
            ]
            .iter()
            .any(|unit| {
                (*unit != "in" || self.version == LanguageVersion::V3)
                    && tail
                        .strip_prefix(unit)
                        .is_some_and(|t| !t.starts_with(ident_char))
            })
        {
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
    pub(crate) fn expr(&mut self) -> Result<Expr> {
        self.binary(0, 0)
    }
    fn expr_or_list(&mut self) -> Result<Expr> {
        self.skip();
        if self.rest.starts_with('[') {
            let start = self.offset();
            if let Some(items) = self.try_parse(|r| {
                r.expect("[")?;
                let mut items = Vec::new();
                if !r.take("]") {
                    loop {
                        items.push(r.expr()?);
                        if !r.take(",") {
                            break;
                        }
                    }
                    r.expect("]")?;
                }
                r.skip();
                if r.rest.starts_with(['[', '+', '-', '*', '/']) {
                    return Err(r.error("not a plain list"));
                }
                Ok(items)
            }) {
                return Ok(Expr {
                    span: start..self.offset(),
                    kind: ExprKind::List(items),
                });
            }
        }
        self.expr()
    }
    fn binary(&mut self, min: u8, depth: usize) -> Result<Expr> {
        if min != 0 || self.legacy_rate_division {
            return self.binary_inner(min, depth);
        }
        let before = self.snapshot();
        let rate = self.binary_inner(min, depth)?;
        if self.rate_suffixes == before.rate_suffixes {
            return Ok(rate);
        }
        // Preserve the old parse of the whole precedence tier. A bound
        // divisor may change association (e.g. a / 90deg/s), and nested
        // expression scopes already carry their own alternatives.
        let after = self.snapshot();
        self.restore(before);
        self.legacy_rate_division = true;
        let division = self.binary_inner(min, depth).and_then(|division| {
            if self.rest.len() == after.rest.len() {
                Ok(Box::new(division))
            } else {
                Err(self.error("unexpected continuation of compact degree division"))
            }
        });
        self.legacy_rate_division = false;
        self.restore(after);
        self.rate_suffixes = before.rate_suffixes;
        Ok(Expr {
            span: rate.span.clone(),
            kind: ExprKind::RateOrDivision {
                rate: Box::new(rate),
                division,
            },
        })
    }
    fn binary_inner(&mut self, min: u8, depth: usize) -> Result<Expr> {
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
        } else if self.take("[") {
            let mut values = vec![self.binary(0, depth + 1)?];
            while self.take(",") {
                values.push(self.binary(0, depth + 1)?);
            }
            self.expect("]")?;
            if self.take("[") {
                let index = self.binary(0, depth + 1)?;
                self.expect("]")?;
                ExprKind::Select(values, std::sync::Arc::new(index))
            } else if values.iter().all(|e| matches!(e.kind, ExprKind::Pair(_))) {
                ExprKind::Points(
                    values
                        .into_iter()
                        .map(|e| match e.kind {
                            ExprKind::Pair(p) => p,
                            _ => unreachable!(),
                        })
                        .collect(),
                )
            } else if values.len() > 3 {
                ExprKind::List(values)
            } else if values.len() == 3 {
                ExprKind::Triple(Box::new(values.try_into().unwrap()))
            } else {
                ExprKind::Pair(Box::new(
                    values
                        .try_into()
                        .map_err(|_| self.error("expected coordinate pair"))?,
                ))
            }
        } else if self.rest.starts_with(|c: char| c.is_ascii_digit()) {
            let n = self.number()?;
            let rest = self.rest;
            let unit = if self.take_inch_unit() {
                if !(n * 25.4).is_finite() {
                    return Err(self.error("inch length overflow"));
                }
                Some(Unit::Inch)
            } else if self.take_area_unit() {
                Some(Unit::Mm2)
            } else if self.take_unit("mm3") {
                Some(Unit::Mm3)
            } else if self.take_unit("cm3") {
                Some(Unit::Cm3)
            } else if self.take_unit("mL") {
                Some(Unit::Ml)
            } else if self.take_unit("L") {
                Some(Unit::Litre)
            } else if self.take_unit("mm") {
                Some(Unit::Mm)
            } else if self.take_unit("cm") {
                Some(Unit::Cm)
            } else if self.take_unit("m") {
                Some(Unit::Metre)
            } else if self.take_rate_unit() {
                Some(Unit::DegreePerSecond)
            } else if self.take_unit("deg") {
                Some(Unit::Degree)
            } else if self.take_unit("rad") {
                Some(Unit::Radian)
            } else if self.take_unit("kg") {
                Some(Unit::Kilogram)
            } else if self.take_unit("g") {
                Some(Unit::Gram)
            } else if self.take_unit("Nm/deg") {
                Some(Unit::NewtonMetrePerDeg)
            } else if self.take_unit("Nm/rad") {
                Some(Unit::NewtonMetrePerRad)
            } else if self.take_unit("Nm") {
                Some(Unit::NewtonMetre)
            } else if self.take_unit("N/mm") {
                Some(Unit::NewtonPerMm)
            } else if self.take_unit("N/m") {
                Some(Unit::NewtonPerMetre)
            } else if self.take_unit("N") {
                Some(Unit::Newton)
            } else {
                self.rest = rest;
                None
            };
            unit.map_or(ExprKind::Number(n), |u| ExprKind::Quantity(n, u))
        } else {
            let id = self.ident()?;
            let rest = self.rest;
            if self.take("(") {
                if self.take(")") {
                    ExprKind::Call(id.into(), vec![])
                } else {
                    let mut args = vec![self.binary(0, depth + 1)?];
                    while self.take(",") {
                        args.push(self.binary(0, depth + 1)?);
                    }
                    self.expect(")")?;
                    ExprKind::Call(id.into(), args)
                }
            } else {
                self.rest = rest;
                let id = if self.rest.starts_with('.') && !self.rest.starts_with("..") {
                    self.expect(".")?;
                    format!("{id}.{}", self.ident()?)
                } else {
                    id.to_owned()
                };
                let end = self.rest;
                if self.take("[") {
                    let index = self.binary(0, depth + 1)?;
                    self.expect("]")?;
                    if self.take("[") {
                        let axis = self.binary(0, depth + 1)?;
                        self.expect("]")?;
                        ExprKind::IndexComponent(id, Box::new(index), Box::new(axis))
                    } else if let ExprKind::Number(n) = index.kind {
                        if n.fract() != 0. || n > 1023. {
                            return Err(self.error("invalid point index"));
                        }
                        ExprKind::Index(id, Box::new(index))
                    } else {
                        ExprKind::Index(id, Box::new(index))
                    }
                } else {
                    self.rest = end;
                    if let Some((alias, member)) = id.split_once('.') {
                        self.qualified_scalar_members.push((
                            alias.to_owned(),
                            member.to_owned(),
                            start,
                        ));
                    }
                    ExprKind::Reference(id)
                }
            }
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
}
pub(super) fn ident_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}
pub(crate) fn apply_range_unit(low: &mut Expr, high: &Expr) {
    if let Some(unit) = literal_unit(high) {
        apply_unit_to_bare_literal(low, unit);
    }
}
fn literal_unit(e: &Expr) -> Option<Unit> {
    match &e.kind {
        ExprKind::Quantity(_, u) => Some(*u),
        ExprKind::Negate(inner) => literal_unit(inner),
        ExprKind::RateOrDivision { rate, .. } => literal_unit(rate),
        _ => None,
    }
}
fn apply_unit_to_bare_literal(e: &mut Expr, unit: Unit) {
    // Degrees per second are canonical; a bare lower bound already acquires
    // the declared type. The compact upper expression may be legacy division.
    if unit == Unit::DegreePerSecond {
        return;
    }
    match &mut e.kind {
        ExprKind::Number(n) => e.kind = ExprKind::Quantity(*n, unit),
        ExprKind::Negate(inner) => apply_unit_to_bare_literal(inner, unit),
        _ => {}
    }
}
struct Header {
    version: LanguageVersion,
    imports: Vec<Import>,
    import_spans: Vec<usize>,
    name: String,
    metadata: Metadata,
    center_of_mass: Option<Box<[Expr; 3]>>,
    color_side_spans: std::collections::BTreeMap<(usize, usize), usize>,
    color_points: std::collections::BTreeMap<(usize, usize), [Expr; 3]>,
    bindings: Vec<Binding>,
    scalar_guards: Vec<ScalarGuard>,
    frames: Vec<FrameDecl>,
    frame_spans: Vec<usize>,
    warning_spans: Vec<usize>,
    procurement_span: Option<usize>,
}
pub(crate) fn binding(r: &mut Reader, version: LanguageVersion, param: bool) -> Result<Binding> {
    let id = r.ident()?.to_owned();
    r.skip();
    let ty = if param && (version.requires_parameter_type() || !r.rest.starts_with('=')) {
        r.expect(":")?;
        Some(match r.ident()? {
            "length" => ParameterType::Length,
            "angle" => ParameterType::Angle,
            "angular_speed" => ParameterType::AngularSpeed,
            "count" => ParameterType::Count,
            "ratio" => ParameterType::Ratio,
            "mass" => ParameterType::Mass,
            "area" => ParameterType::Area,
            "volume" => ParameterType::Volume,
            _ => return Err(r.error("unsupported parameter type")),
        })
    } else {
        None
    };
    r.expect("=")?;
    let value = if param {
        r.parameter_default = Some(ty.is_some());
        let result = r.expr();
        r.parameter_default = None;
        result?
    } else {
        r.binding_value(&id)?
    };
    let kind = if param {
        let kind = ty
            .or_else(|| version.inferred_parameter(&value))
            .ok_or_else(|| {
                r.error_at(
                    value.span.start,
                    "cannot infer parameter type: use an explicit type or a literal with a length, angle, angular speed, mass, area, or volume unit",
                )
            })?;
        let range = if r.take("in") {
            let mut low = r.expr()?;
            r.expect("..")?;
            let high = r.expr()?;
            if let Some(unit) = literal_unit(&high) {
                apply_unit_to_bare_literal(&mut low, unit);
            }
            Some([Box::new(low), Box::new(high)])
        } else {
            None
        };
        r.skip();
        let label = if r.rest.starts_with('"') {
            r.string()?
        } else {
            id.clone()
        };
        BindingKind::Parameter { kind, range, label }
    } else {
        BindingKind::Let
    };
    if id == "in" {
        r.in_binding = Some(InBinding::from_expr(&value));
    }
    Ok(Binding {
        name: id,
        value,
        kind,
    })
}
fn header(source: &str) -> Result<(Header, Reader<'_>)> {
    let (doc, mut r) = version::document(source)?;
    if doc.kind != DocumentKind::Part {
        return Err(r.error("expected part, found assembly"));
    }
    let version = doc.version;
    let name = r.string()?;
    r.expect("{")?;
    let mut bindings = vec![];
    let mut scalar_guards = vec![];
    let mut imports = vec![];
    let mut import_spans = vec![];
    let mut metadata = Metadata::default();
    let mut center_of_mass = None;
    let mut color_side_spans = Default::default();
    let mut color_points = Default::default();
    let mut frames = vec![];
    let mut frame_spans = vec![];
    let mut warning_spans = vec![];
    let mut procurement_span = None;
    let mut mass_seen = false;
    loop {
        r.skip();
        let stmt_start = r.byte_offset();
        if r.take_declaration("mass") {
            if mass_seen {
                return Err(r.error("duplicate property"));
            }
            mass_seen = true;
            if let Some(value) = r.mass_expression(&mut metadata)? {
                bindings.push(Binding {
                    name: String::new(),
                    value,
                    kind: BindingKind::Mass,
                });
            }
            continue;
        }
        if r.metadata(
            &mut metadata,
            &mut color_points,
            &mut color_side_spans,
            &mut center_of_mass,
            &mut warning_spans,
            &mut procurement_span,
            stmt_start,
        )? {
            continue;
        }
        if r.take_declaration("frame") {
            frames.push(r.frame()?);
            frame_spans.push(stmt_start);
            continue;
        }
        if r.take("use") {
            let key = r.ident()?.to_owned();
            r.expect("=")?;
            r.expect("part")?;
            r.expect("(")?;
            let path = r.string()?;
            let mut arguments = vec![];
            while r.take(",") {
                let name = r.ident()?.to_owned();
                r.expect(":")?;
                arguments.push((name, r.expr()?));
            }
            r.expect(")")?;
            if imports.iter().any(|i: &Import| i.alias == key) {
                return Err(r.error("duplicate import alias"));
            }
            imports.push(Import {
                alias: key,
                file: path,
                arguments,
                preceding: bindings.len(),
            });
            import_spans.push(stmt_start);
            continue;
        }
        if r.take("check") {
            r.skip();
            let target_byte = r.byte_offset();
            let name = r.ident()?.to_owned();
            r.expect("<=")?;
            scalar_guards.push(ScalarGuard {
                name,
                limit: r.expr()?,
                byte: stmt_start,
                target_byte,
                preceding_bindings: bindings.len(),
                preceding_imports: imports.len(),
            });
            continue;
        }
        let param = r.take("param");
        if !param && !r.take("let") {
            break;
        }
        bindings.push(binding(&mut r, version, param)?);
    }
    Ok((
        Header {
            version,
            imports,
            import_spans,
            name,
            metadata,
            center_of_mass,
            color_points,
            color_side_spans,
            bindings,
            scalar_guards,
            frames,
            frame_spans,
            warning_spans,
            procurement_span,
        },
        r,
    ))
}
// Only these opening operations can start the supported solid history.
// Keep the reader at the beginning of the body for the shared parser.
fn first_operation_gate(r: &mut Reader<'_>) -> Result<()> {
    let mark = r.snapshot();
    let result = (|| {
        if !r.take("sketch") {
            r.ident()?;
            r.expect("=")?;
            if r.take("precisionSweep") || r.take("readStep") {
                r.require_experimental()?;
            } else if !r.take("import") && !r.take("sculpt") && !r.take("skin") && !r.take("sew") {
                r.expect("tube")?;
            }
            r.expect("(")?;
        }
        Ok(())
    })();
    r.restore(mark);
    result
}

pub(crate) struct Preamble {
    pub bindings: Vec<Binding>,
    pub scalar_guards: Vec<ScalarGuard>,
    pub center_of_mass: Option<Box<[Expr; 3]>>,
}
pub(crate) fn preamble_declarations(source: &str) -> Result<Preamble> {
    let (head, mut r) = header(source)?;
    first_operation_gate(&mut r)?;
    Ok(Preamble {
        bindings: head.bindings,
        scalar_guards: head.scalar_guards,
        center_of_mass: head.center_of_mass,
    })
}
pub fn parse(source: &str) -> Result<Part> {
    parse_tracking_declarations(source, &mut DeclarationProgress::default(), false, &[], &[])
}

#[derive(Default)]
struct DeclarationProgress {
    end: Option<usize>,
    point_end: Option<usize>,
    requested_scalar_seen: bool,
    header_points: bool,
    declaration_error: bool,
    strict_body: bool,
}

fn parse_tracking_declarations(
    source: &str,
    progress: &mut DeclarationProgress,
    declaration_read: bool,
    requested_points: &[&str],
    requested_scalars: &[&str],
) -> Result<Part> {
    let (
        Header {
            version,
            imports,
            import_spans,
            name,
            mut metadata,
            mut center_of_mass,
            mut color_points,
            mut color_side_spans,
            bindings,
            scalar_guards,
            mut frames,
            mut frame_spans,
            mut warning_spans,
            mut procurement_span,
        },
        mut r,
    ) = header(source)?;
    let mut mass_seen =
        metadata.mass_g.is_some() || bindings.iter().any(|b| matches!(b.kind, BindingKind::Mass));
    let mut ordered_scope = ordered_preamble(&bindings, &scalar_guards);
    progress.strict_body = mass_seen || ordered_scope || progress.header_points;
    let first_gate_error = first_operation_gate(&mut r).err();
    if let Some(error) = &first_gate_error
        && !(declaration_read && progress.strict_body)
    {
        return Err(error.clone());
    }
    // When a strict sibling read encounters a non-stock first operation,
    // use the actual statement parser to distinguish a malformed known
    // operation from a genuine unsupported construct. A successfully parsed
    // operation still has to satisfy the original first-stock restriction.

    let mut history = vec![];
    let mut history_spans = vec![];
    let mut edge_lets = std::collections::BTreeSet::new();
    let mut hole: Option<Hole> = None;
    let mut hole_span: Option<usize> = None;
    let mut requirements = vec![];
    let mut requirement_spans = vec![];
    let mut size_limits = vec![];
    let mut size_limit_spans = vec![];
    let mut min_wall_limits = vec![];
    let mut capacity_limits = vec![];
    const HISTORY_LIMIT: usize = 1024;
    loop {
        if history.len() > HISTORY_LIMIT {
            return Err(r.error(&format!(
                "feature history limit exceeded ({} entries, maximum {HISTORY_LIMIT})",
                history.len()
            )));
        }
        r.skip();
        let stmt_start = r.byte_offset();
        let previous_history_len = history.len();
        // Keep the reached declaration prefix available to the sibling loader
        // if a later geometry statement cannot be parsed.
        let mark = r.snapshot();
        let declaration = r.take("param") || r.take_declaration("mass");
        r.restore(mark);
        let mark = r.snapshot();
        let reached_binding =
            (progress.header_points || progress.point_end.is_some()) && r.take("let");
        r.restore(mark);
        let mark = r.snapshot();
        let requested_binding = !requested_scalars.is_empty()
            && r.take("let")
            && r.ident()
                .is_ok_and(|name| requested_scalars.contains(&name));
        r.restore(mark);
        // A malformed requested binding must retain its child diagnostic.
        // Only a successfully parsed scalar value makes later syntax strict;
        // a literal pair can be read through the existing legacy fallback.
        progress.declaration_error = declaration || reached_binding || requested_binding;
        // Once a mass, late typed declaration, or planar point-list declaration
        // has been reached, only explicitly unsupported geometry permits fallback.
        progress.strict_body |= declaration || progress.point_end.is_some();
        if r.take("}") {
            break;
        }
        'stmt: {
            if r.take_declaration("frame") {
                frames.push(r.frame()?);
                frame_spans.push(stmt_start);
            } else if r.take("use") {
                let id = r.ident()?.to_string();
                r.expect("=")?;
                r.expect("part")?;
                r.expect("(")?;
                let file = r.string()?;
                let mut params = vec![];
                while r.take(",") {
                    let k = r.ident()?.to_string();
                    r.expect(":")?;
                    params.push((k, r.expr()?));
                }
                r.expect(")")?;
                history.push(Statement::Tool(id, file, params));
            } else if r.take_declaration("mass") {
                if mass_seen {
                    return Err(r.error("duplicate property"));
                }
                mass_seen = true;
                let value = r.mass_expression(&mut metadata)?;
                if let Some(value) = value {
                    history.push(Statement::Mass(value));
                } else {
                    break 'stmt;
                }
            } else if r.metadata(
                &mut metadata,
                &mut color_points,
                &mut color_side_spans,
                &mut center_of_mass,
                &mut warning_spans,
                &mut procurement_span,
                stmt_start,
            )? {
                break 'stmt;
            } else if r.take("check") {
                if r.take("min_wall") {
                    r.expect(">=")?;
                    min_wall_limits.push((r.expr()?, stmt_start));
                } else if r.take("capacity") {
                    r.expect("(")?;
                    let target = r.face_target()?;
                    r.expect(")")?;
                    r.expect(">=")?;
                    capacity_limits.push((target, r.expr()?, stmt_start));
                } else {
                    r.expect("size")?;
                    r.expect(".")?;
                    let axis = match r.ident()? {
                        "x" => 0,
                        "y" => 1,
                        "z" => 2,
                        _ => return Err(r.error("expected size axis")),
                    };
                    r.expect("<=")?;
                    size_limits.push((axis, r.expr()?));
                    size_limit_spans.push(stmt_start);
                }
            } else if r.take("datum") {
                requirements.push(r.requirement(true)?);
                requirement_spans.push(stmt_start);
            } else if r.take("tolerance") {
                requirements.push(r.requirement(false)?);
                requirement_spans.push(stmt_start);
            } else if !requirements.is_empty() {
                return Err(r.error("features must precede PMI"));
            } else if let Some(pending) = hole.take() {
                // Only a terminal single hole needs the dedicated PMI representation.
                // Emit an earlier one in order, then revisit the unconsumed statement.
                let pending_span = hole_span.take().unwrap_or(stmt_start);
                history.push(Statement::Drill {
                    witness: None,
                    station: None,
                    placement: None,
                    name: pending.name,
                    support: pending.support,
                    at: Box::new(Transform::Repeat(vec![Box::new(pending.at)])),
                    diameter: pending.diameter,
                    depth: None,
                    sink: None,
                    sink_angle: None,
                    bore: None,
                });
                history_spans.push(pending_span);
                break 'stmt;
            } else if r.take("param") {
                history.push(Statement::Parameter(Box::new(binding(
                    &mut r, version, true,
                )?)));
            } else if r.take("let") {
                let id = r.ident()?.to_owned();
                r.expect("=")?;
                let mark = r.snapshot();
                let starts_edges = (r.take("edges") && r.take("(")) || {
                    r.restore(mark);
                    r.ident().is_ok_and(|tok| edge_lets.contains(tok))
                };
                r.restore(mark);
                if starts_edges {
                    let terms = r
                        .edge_terms(true, &edge_lets)?
                        .ok_or_else(|| r.error("expected edge selector"))?;
                    edge_lets.insert(id.clone());
                    history.push(Statement::LetEdges(id, terms));
                } else {
                    edge_lets.remove(&id);
                    let value = r.binding_value(&id)?;
                    if id == "in" {
                        r.in_binding = Some(InBinding::from_expr(&value));
                    }
                    history.push(Statement::Let(id, value));
                }
            } else if r.take("sketch") {
                let s = sketch(&mut r)?;
                if let Support::Frame(key) = &s.support
                    && !frames.iter().any(|f| f.name == *key)
                {
                    return Err(r.error("unknown sketch frame").with_unsupported_body());
                }
                for (name, shape) in &s.profiles {
                    if let Profile::Text { value, font, .. } = shape {
                        metadata
                            .lettering
                            .insert(format!("{}.{name}", s.name), (font.clone(), value.clone()));
                    }
                }
                history.push(Statement::Sketch(s));
            } else {
                let name = r.ident()?.to_owned();
                r.expect("=")?;
                let op = r.ident()?;
                r.expect("(")?;
                r.context.push(format!("{op}(...)"));
                match op {
                    "rib" => {
                        use crate::ir::Plane;
                        r.expect("[")?;
                        let a = r.coord()?;
                        r.expect(",")?;
                        let b = r.coord()?;
                        r.expect("]")?;
                        r.arg("on")?;
                        let plane = match r.ident()? {
                            "xy" => Plane::Xy,
                            "xz" => Plane::Xz,
                            "yz" => Plane::Yz,
                            _ => return Err(r.error("expected rib plane").with_unsupported_body()),
                        };
                        let offset = if r.take("(") {
                            let n = r.expr()?;
                            r.expect(")")?;
                            Some(n)
                        } else {
                            None
                        };
                        r.arg("thickness")?;
                        let thickness = r.expr()?;
                        r.expect(")")?;
                        history.push(Statement::Rib {
                            name,
                            ends: [a, b],
                            plane,
                            offset,
                            thickness,
                        });
                    }
                    "draft" => {
                        let faces = r.face_targets()?;
                        for token in [",", "angle", ":"] {
                            r.expect(token)?;
                        }
                        let angle = r.expr()?;
                        for token in [",", "from", ":"] {
                            r.expect(token)?;
                        }
                        let xy_mark = r.snapshot();
                        let neutral = if r.take("xy") && r.take("(") {
                            let z = r.expr()?;
                            r.expect(")")?;
                            DraftNeutral::Xy(z)
                        } else {
                            r.restore(xy_mark);
                            DraftNeutral::Frame(r.ident()?.to_owned())
                        };
                        r.expect(")")?;
                        history.push(Statement::DraftFaces {
                            name,
                            faces,
                            angle,
                            neutral,
                        });
                    }
                    "sew" => {
                        r.expect("[")?;
                        let mark = r.snapshot();
                        let grid = if r.take("plot") && r.take("(") {
                            r.restore(mark);
                            let start = r.offset();
                            r.expect("plot")?;
                            let axis = r.plot_range()?;
                            r.expect("[")?;
                            let mut row = vec![*r.triple()?];
                            while r.take(",") {
                                if row.len() >= 256 {
                                    return Err(r.error("sew section point limit"));
                                }
                                row.push(*r.triple()?);
                            }
                            r.expect("]")?;
                            r.expect(")")?;
                            let key = format!("sew:{name}");
                            history.push(Statement::Let(
                                key.clone(),
                                Expr {
                                    span: start..r.offset(),
                                    kind: ExprKind::SewPlotRows(Box::new(axis), row),
                                },
                            ));
                            key
                        } else {
                            r.restore(mark);
                            r.ident()?.to_owned()
                        };
                        r.expect("]")?;
                        r.expect(")")?;
                        history.push(Statement::SewGrid {
                            name,
                            grid,
                            cut: false,
                        });
                    }
                    "skin" => {
                        r.skip();
                        let grid = if version == LanguageVersion::V3 && r.rest.starts_with('[') {
                            // Share the named-grid limits and coordinate evaluation.
                            // A colon cannot occur in a user identifier.
                            let key = format!("skin:{name}");
                            let value = r.binding_value(&key)?;
                            if !matches!(value.kind, ExprKind::Grid(_)) {
                                return Err(r.error("expected a rectangular skin grid"));
                            }
                            history.push(Statement::Let(key.clone(), value));
                            key
                        } else {
                            r.ident()?.to_owned()
                        };
                        r.expect(",")?;
                        r.expect("thick")?;
                        r.expect(":")?;
                        let thickness = r.expr()?;
                        let mut inside = false;
                        if version == LanguageVersion::V3 && r.take(",") {
                            r.expect("side")?;
                            r.expect(":")?;
                            let side = r.ident()?;
                            if side == "inside" {
                                inside = true;
                            } else {
                                return Err(r
                                    .error(&format!("unsupported skin side {side}"))
                                    .with_unsupported_body());
                            }
                        }
                        r.expect(")")?;
                        history.push(Statement::Skin {
                            name,
                            grid,
                            thickness,
                            cut: false,
                            inside,
                        });
                    }
                    "sculpt" => {
                        r.expect("[")?;
                        if let Some(placed) = r.try_parse(|r| r.placed_sculpt(&name)) {
                            history.push(Statement::Sculpt(name, Box::new(placed)));
                        } else {
                            let seed = r.try_parse(|r| {
                                r.expect("slab")?;
                                r.expect("(")?;
                                let slab = r.slab(&name, false)?;
                                if slab.turn.is_some()
                                    || slab.at.is_some()
                                    || slab.pair
                                    || slab.blend.is_some()
                                {
                                    return Err(r.error("transformed slab uses brush path"));
                                }
                                r.expect(")")?;
                                r.expect(",")?;
                                r.skip();
                                if r.rest.starts_with(']') {
                                    return Err(r.error("single slab uses brush list"));
                                }
                                Ok(Box::new(slab))
                            });
                            let brushes = r.sculpt_list(0)?;
                            let mut blend = None;
                            let mut detail = None;
                            while r.take(",") {
                                match r.ident()? {
                                    "blend" if blend.is_none() => {
                                        r.expect(":")?;
                                        blend = Some(r.expr()?);
                                    }
                                    "detail" if detail.is_none() => {
                                        r.expect(":")?;
                                        detail = Some(r.expr()?);
                                    }
                                    _ => return Err(r.error("invalid or duplicate sculpt option")),
                                }
                            }
                            let Some(detail) = detail else {
                                return Err(r.error("missing sculpt detail"));
                            };
                            if blend.is_none()
                                && brushes
                                    .iter()
                                    .any(|item| matches!(item, SculptItem::SharpCut(_, None)))
                            {
                                return Err(r.error("omitted single-brush cut blend requires an explicit zero sculpt blend"));
                            }
                            let blend = blend.unwrap_or_else(|| Expr {
                                span: r.offset()..r.offset(),
                                kind: ExprKind::Number(0.),
                            });
                            r.expect(")")?;
                            history.push(Statement::Limbs(
                                name,
                                brushes,
                                Box::new([blend, detail]),
                                seed,
                            ));
                        }
                    }
                    "import" => {
                        let source = r.part_ref()?;
                        let mut origin = None;
                        let mut scale = None;
                        let mut thick = None;
                        let mut side = None;
                        while r.take(",") {
                            if r.take("origin") {
                                if origin.is_some() {
                                    return Err(r.error("duplicate import origin"));
                                }
                                r.expect(":")?;
                                origin = Some(if r.take("place") {
                                    r.expect("(")?;
                                    r.expect("origin")?;
                                    let place = r.explicit_place()?;
                                    r.expect(")")?;
                                    StepOrigin::Frame(Box::new(place))
                                } else {
                                    StepOrigin::Point(r.triple()?)
                                });
                            } else if r.take("scale") {
                                if scale.is_some() {
                                    return Err(r.error("duplicate import scale"));
                                }
                                r.expect(":")?;
                                r.skip();
                                scale = Some(if r.rest.starts_with('[') {
                                    ImportScale::Axes(r.triple()?)
                                } else {
                                    ImportScale::Uniform(r.expr()?)
                                });
                            } else if r.take("thick") {
                                if thick.is_some() {
                                    return Err(r.error("duplicate import thick"));
                                }
                                r.expect(":")?;
                                thick = Some(r.expr()?);
                            } else if r.take("side") {
                                if side.is_some() {
                                    return Err(r.error("duplicate import side"));
                                }
                                r.expect(":")?;
                                side = Some(match r.ident()? {
                                    "inside" => ThickSide::Inside,
                                    "outside" => ThickSide::Outside,
                                    "both" => ThickSide::Both,
                                    other => {
                                        return Err(r.error(&format!(
                                            "unsupported import side {other} (expected inside, outside, or both)"
                                        )));
                                    }
                                });
                            } else {
                                return Err(r.error("expected origin, scale, thick, or side"));
                            }
                        }
                        r.expect(")")?;
                        if side.is_some() && thick.is_none() {
                            return Err(r.error("import side requires thick"));
                        }
                        let statement = match source {
                            PartRef::File(path)
                                if path.ends_with(".step") || path.ends_with(".stp") =>
                            {
                                Statement::StepStock {
                                    name,
                                    path,
                                    origin,
                                    scale,
                                    thick,
                                    side,
                                }
                            }
                            PartRef::File(path)
                                if path.len() >= 4
                                    && path.as_bytes()[path.len() - 4..]
                                        .eq_ignore_ascii_case(b".stl") =>
                            {
                                if thick.is_some() {
                                    return Err(r.error("mesh import does not support thick"));
                                }
                                Statement::Mesh {
                                    name,
                                    path,
                                    origin,
                                    scale,
                                }
                            }
                            source => {
                                if thick.is_some() {
                                    return Err(
                                        r.error("thick is only supported on STEP surface imports")
                                    );
                                }
                                Statement::Import {
                                    name,
                                    source,
                                    origin,
                                    scale,
                                }
                            }
                        };
                        history.push(statement);
                    }
                    "split" | "cut"
                        if op == "split" || {
                            let rest = r.rest;
                            let yes = (r.take("below") || r.take("above")) && r.take(":");
                            r.rest = rest;
                            yes
                        } =>
                    {
                        let how = r.ident()?;
                        r.expect(":")?;
                        let plane = match r.ident()? {
                            "xy" => crate::ir::Plane::Xy,
                            "yz" => crate::ir::Plane::Yz,
                            "xz" => crate::ir::Plane::Xz,
                            frame
                                if op == "cut"
                                    && how == "above"
                                    && frames.iter().any(|f| f.name == frame) =>
                            {
                                r.expect(")")?;
                                history.push(Statement::FrameCut(name, frame.to_owned()));
                                break 'stmt;
                            }
                            _ => {
                                return Err(r
                                    .error("expected principal plane")
                                    .with_unsupported_body());
                            }
                        };
                        let offset = if r.take("(") {
                            let e = r.expr()?;
                            r.expect(")")?;
                            Some(e)
                        } else {
                            None
                        };
                        let half = if op == "split" {
                            if how != "by" {
                                return Err(r.error("expected by"));
                            }
                            r.expect(",")?;
                            r.expect("half")?;
                            r.expect(":")?;
                            r.expr()?
                        } else {
                            Expr {
                                span: r.offset()..r.offset(),
                                kind: ExprKind::Number(if how == "below" { 1. } else { 0. }),
                            }
                        };
                        r.expect(")")?;
                        history.push(Statement::Split(name, plane, offset, half));
                    }
                    "cut"
                        if {
                            let before = r.rest;
                            let yes = r.take("surface") && r.take(":");
                            if !yes {
                                r.rest = before;
                            }
                            yes
                        } =>
                    {
                        let grid = r.ident()?.to_owned();
                        for k in [",", "toward", ":"] {
                            r.expect(k)?;
                        }
                        let direction = r.triple()?;
                        r.expect(")")?;
                        history.push(Statement::SurfaceCut(name, grid, direction));
                    }
                    "cut"
                        if version == LanguageVersion::V3 && {
                            let before = r.rest;
                            let yes = r.take("skin") && r.take(":");
                            if !yes {
                                r.rest = before;
                            }
                            yes
                        } =>
                    {
                        r.skip();
                        let grid = if r.rest.starts_with('[') {
                            let key = format!("skin:{name}");
                            let value = r.binding_value(&key)?;
                            if !matches!(value.kind, ExprKind::Grid(_)) {
                                return Err(r.error("expected a rectangular skin grid"));
                            }
                            history.push(Statement::Let(key.clone(), value));
                            key
                        } else {
                            r.ident()?.to_owned()
                        };
                        r.expect(",")?;
                        r.expect("thick")?;
                        r.expect(":")?;
                        let thickness = r.expr()?;
                        let mut inside = false;
                        if version == LanguageVersion::V3 && r.take(",") {
                            r.expect("side")?;
                            r.expect(":")?;
                            let side = r.ident()?;
                            if side == "inside" {
                                inside = true;
                            } else {
                                return Err(r
                                    .error(&format!("unsupported skin side {side}"))
                                    .with_unsupported_body());
                            }
                        }
                        r.expect(")")?;
                        history.push(Statement::Skin {
                            name,
                            grid,
                            thickness,
                            cut: true,
                            inside,
                        });
                    }
                    "cut" if r.take("sew") => {
                        r.expect(":")?;
                        r.expect("[")?;
                        r.skip();
                        if !r.rest.starts_with('[') {
                            let grid = r.ident()?.to_owned();
                            r.expect("]")?;
                            r.expect(")")?;
                            history.push(Statement::SewGrid {
                                name,
                                grid,
                                cut: true,
                            });
                            break 'stmt;
                        }
                        let mut strips = vec![];
                        loop {
                            r.expect("[")?;
                            let a = r.expr()?;
                            r.expect(",")?;
                            let b = r.expr()?;
                            r.expect("]")?;
                            strips.push([a, b]);
                            if !r.take(",") {
                                break;
                            }
                        }
                        r.expect("]")?;
                        r.expect(")")?;
                        history.push(Statement::Sew(name, strips));
                    }
                    "cut" if r.take("import") => {
                        r.expect(":")?;
                        let source = r.part_ref()?;
                        let mut pose = None;
                        let mut outside = false;
                        let mut seen_outside = false;
                        while r.take(",") {
                            match r.ident()? {
                                "origin" if pose.is_none() => {
                                    for token in [":", "place", "(", "origin"] {
                                        r.expect(token)?
                                    }
                                    pose = Some(r.explicit_place()?);
                                    r.expect(")")?;
                                }
                                "outside" if !seen_outside => {
                                    seen_outside = true;
                                    r.expect(":")?;
                                    if r.take("true") {
                                        outside = true;
                                    } else {
                                        r.expect("false")?;
                                    }
                                }
                                _ => return Err(r.error("invalid import cut option")),
                            }
                        }
                        r.expect(")")?;
                        history.push(Statement::CutTool {
                            name,
                            source,
                            pose,
                            outside,
                        });
                    }
                    "loft" | "cut"
                        if op == "loft" || {
                            let rest = r.rest;
                            let ok = r.take("loft") && r.take(":");
                            r.rest = rest;
                            ok
                        } =>
                    {
                        if op == "cut" {
                            r.expect("loft")?;
                            r.expect(":")?;
                        }
                        r.expect("[")?;
                        let mut sections = vec![];
                        loop {
                            sections.push(r.ident()?.to_owned());
                            if !r.take(",") {
                                break;
                            }
                        }
                        r.expect("]")?;
                        let mut to = None;
                        let mut outside = false;
                        let mut seen_outside = false;
                        if op == "cut" {
                            while r.take(",") {
                                match r.ident()? {
                                    "to" if to.is_none() => {
                                        r.expect(":")?;
                                        to = Some(r.triple()?);
                                    }
                                    "outside" if !seen_outside => {
                                        seen_outside = true;
                                        r.expect(":")?;
                                        if r.take("true") {
                                            outside = true;
                                        } else {
                                            r.expect("false")?;
                                        }
                                    }
                                    _ => return Err(r.error("invalid loft cut option")),
                                }
                            }
                        }
                        r.expect(")")?;
                        let loft_op = if op != "cut" {
                            Boolean::Add
                        } else if outside {
                            Boolean::Intersect
                        } else {
                            Boolean::Cut
                        };
                        history.push(Statement::Loft {
                            name,
                            sections,
                            to,
                            op: loft_op,
                        });
                    }
                    "offset" => {
                        let mark = r.snapshot();
                        let is_masked_side =
                            r.ident().is_ok() && r.take(".") && r.take("side") && r.take("(");
                        r.restore(mark);
                        if !is_masked_side {
                            let faces = r.face_targets()?;
                            for t in [",", "by", ":"] {
                                r.expect(t)?;
                            }
                            let by = r.expr()?;
                            r.expect(")")?;
                            history.push(Statement::OffsetFaces { name, faces, by });
                            break 'stmt;
                        }
                        let feature = r.ident()?.to_owned();
                        for t in [".", "side", "("] {
                            r.expect(t)?;
                        }
                        let profile = r.ident()?.to_owned();
                        r.expect(".")?;
                        let polygon = match r.ident()? {
                            "edge" => true,
                            "seg" => false,
                            _ => return Err(r.error("expected polygon edge or path segment")),
                        };
                        r.expect("[")?;
                        let index = r.number()?;
                        if index.fract() != 0. || index > usize::MAX as f64 {
                            return Err(r.error("expected segment index"));
                        }
                        r.expect("]")?;
                        r.expect(")")?;
                        let near = if r.take(".") {
                            r.expect("near")?;
                            r.expect("(")?;
                            let p = r.triple()?;
                            r.expect(")")?;
                            Some(p)
                        } else {
                            None
                        };
                        for t in [",", "by", ":"] {
                            r.expect(t)?;
                        }
                        let by = r.expr()?;
                        for t in [",", "within", ":"] {
                            r.expect(t)?;
                        }
                        let within = r.ident()?.to_owned();
                        let down = if r.take(",") {
                            r.expect("down")?;
                            r.expect(":")?;
                            match r.ident()? {
                                "true" => true,
                                "false" => false,
                                _ => return Err(r.error("expected boolean")),
                            }
                        } else {
                            false
                        };
                        r.expect(")")?;
                        history.push(Statement::FaceOffset {
                            name,
                            feature,
                            profile,
                            polygon,
                            index: index as usize,
                            near,
                            by,
                            within,
                            down,
                        });
                    }
                    "move" => {
                        let faces = r.face_targets()?;
                        for t in [",", "by", ":"] {
                            r.expect(t)?;
                        }
                        let by = r.triple()?;
                        r.expect(")")?;
                        history.push(Statement::MoveFaces { name, faces, by });
                    }
                    "delete" => {
                        let faces = r.face_targets()?;
                        r.expect(")")?;
                        history.push(Statement::DeleteFaces { name, faces });
                    }
                    "shell" => {
                        if r.take("wall") {
                            r.expect(":")?;
                            let wall = r.expr()?;
                            r.expect(")")?;
                            history.push(Statement::Shell {
                                name,
                                open: Vec::new(),
                                except: Vec::new(),
                                wall,
                            });
                            break 'stmt;
                        }
                        r.expect("open")?;
                        r.expect(":")?;
                        let mut open = vec![];
                        loop {
                            if open.len() >= 64 {
                                return Err(r.error("shell opening limit"));
                            }
                            match r.shell_face_target()? {
                                FaceTargetExpr::Named(face) => open.push((face, None)),
                                FaceTargetExpr::Near { feature, point } => {
                                    open.push((
                                        FaceRef {
                                            feature,
                                            role: "near".into(),
                                        },
                                        Some(point),
                                    ));
                                }
                            }
                            if !r.take("+") {
                                break;
                            }
                        }
                        for t in [",", "wall", ":"] {
                            r.expect(t)?;
                        }
                        let wall = r.expr()?;
                        let mut except = vec![];
                        if r.take(",") {
                            for t in ["except", ":", "["] {
                                r.expect(t)?;
                            }
                            loop {
                                if except.len() >= 64 {
                                    return Err(r.error("shell exception limit"));
                                }
                                r.expect("[")?;
                                let face = r.face_ref()?;
                                r.expect(",")?;
                                except.push((face, r.expr()?));
                                r.expect("]")?;
                                if !r.take(",") {
                                    break;
                                }
                            }
                            r.expect("]")?;
                        }
                        r.expect(")")?;
                        history.push(Statement::Shell {
                            name,
                            open,
                            wall,
                            except,
                        });
                    }
                    "spin" | "repeat" | "mirror" => {
                        let mut inputs = vec![];
                        let list = op == "mirror" && r.take("[");
                        loop {
                            let input = r.ident()?.to_owned();
                            if list && inputs.contains(&input) {
                                return Err(r.error("duplicate mirror list operand"));
                            }
                            inputs.push(input);
                            if !r.take(if list { "," } else { "+" }) {
                                break;
                            }
                        }
                        if list {
                            r.expect("]")?;
                        }
                        if op != "mirror" {
                            r.expect(",")?;
                            if op == "repeat" && r.take("at") {
                                r.expect(":")?;
                                let offsets = if r.take("[") {
                                    let mut offsets = vec![];
                                    loop {
                                        if offsets.len() >= 256 {
                                            return Err(r.error("solid pattern limit"));
                                        }
                                        offsets.push(*r.triple()?);
                                        if !r.take(",") {
                                            break;
                                        }
                                    }
                                    r.expect("]")?;
                                    SolidOffsets::Inline(offsets)
                                } else {
                                    SolidOffsets::Named(r.ident()?.to_owned())
                                };
                                r.expect(")")?;
                                history.push(Statement::Copies {
                                    name,
                                    inputs,
                                    offsets,
                                });
                                break 'stmt;
                            }
                            r.expect("count")?;
                            r.expect(":")?;
                            let count = r.expr()?;
                            if op == "repeat" {
                                for t in [",", "by", ":"] {
                                    r.expect(t)?;
                                }
                                let by = r.triple()?;
                                history.push(Statement::Repeat {
                                    name,
                                    inputs,
                                    count,
                                    by,
                                });
                            } else {
                                let (mut axis, mut step) = (None, None);
                                while r.take(",") {
                                    let key = r.ident()?;
                                    r.expect(":")?;
                                    match key {
                                        "step" if step.is_none() => step = Some(r.expr()?),
                                        "about" if axis.is_none() => {
                                            axis = Some(match r.ident()? {
                                                "x" => 0,
                                                "y" => 1,
                                                "z" => 2,
                                                _ => return Err(r.error("expected principal axis")),
                                            })
                                        }
                                        _ => return Err(r.error("invalid spin option")),
                                    }
                                }
                                history.push(Statement::Spin {
                                    name,
                                    inputs,
                                    count,
                                    axis: axis.ok_or_else(|| r.error("missing spin axis"))?,
                                    step,
                                });
                            }
                            r.expect(")")?;
                        } else {
                            for t in [",", "across", ":"] {
                                r.expect(t)?;
                            }
                            use crate::ir::Plane;
                            let plane = match r.ident()? {
                                "xy" => Plane::Xy,
                                "xz" => Plane::Xz,
                                "yz" => Plane::Yz,
                                _ => {
                                    return Err(r
                                        .error("expected coordinate plane")
                                        .with_unsupported_body());
                                }
                            };
                            r.expect(")")?;
                            history.push(Statement::Mirror {
                                name,
                                inputs,
                                plane,
                                list,
                            });
                        }
                    }
                    "sweep"
                        if {
                            let rest = r.rest;
                            let helix = r.ident().is_ok()
                                && r.take(",")
                                && r.take("along")
                                && r.take(":")
                                && r.take("helix");
                            r.rest = rest;
                            helix
                        } =>
                    {
                        history.push(Statement::Sweep(Box::new(sweep(&mut r, name, op)?)))
                    }
                    "sweep" | "tube" | "cut"
                        if op != "cut" || {
                            let rest = r.rest;
                            let yes = r.take("along") && r.take(":");
                            r.rest = rest;
                            yes
                        } =>
                    {
                        let sketch = if op == "sweep" {
                            let id = r.ident()?.to_owned();
                            r.expect(",")?;
                            Some(id)
                        } else {
                            None
                        };
                        let positional =
                            version == LanguageVersion::V3 && op == "tube" && r.take("spline");
                        if !positional {
                            r.expect("along")?;
                            r.expect(":")?;
                        }
                        let coil = if !positional && sketch.is_none() && r.take("helix") {
                            r.expect("(")?;
                            let (mut diameter, mut pitch, mut turns, mut axis, mut left) =
                                (None, None, None, None, None);
                            loop {
                                r.skip();
                                let key_start = r.offset();
                                let key = r.ident()?;
                                r.expect(":")?;
                                match key {
                                    "d" if diameter.is_none() => diameter = Some(r.expr()?),
                                    "pitch" if pitch.is_none() => pitch = Some(r.expr_or_list()?),
                                    "turns" if turns.is_none() => turns = Some(r.expr_or_list()?),
                                    "about" if axis.is_none() => {
                                        if r.take("place") {
                                            r.expect("(")?;
                                            r.expect("origin")?;
                                            let p = r.explicit_place()?;
                                            r.expect(")")?;
                                            axis = Some(CoilAxis::Placed(Box::new(p)));
                                        } else {
                                            axis = Some(CoilAxis::Named(r.ident()?.to_owned()));
                                        }
                                    }
                                    "hand" if left.is_none() => {
                                        let is_left = if r.take("left") {
                                            true
                                        } else {
                                            r.expect("right")?;
                                            false
                                        };
                                        left = Some(is_left);
                                    }
                                    _ => {
                                        return Err(r.error_at(
                                            key_start,
                                            "unknown or duplicate tube helix option",
                                        ));
                                    }
                                }
                                if !r.take(",") {
                                    break;
                                }
                            }
                            r.expect(")")?;
                            let diameter =
                                diameter.ok_or_else(|| r.error("missing helix diameter"))?;
                            let pitch = pitch.ok_or_else(|| r.error("missing helix pitch"))?;
                            let turns = turns.ok_or_else(|| r.error("missing helix turns"))?;
                            Some(Box::new(Coil {
                                diameter,
                                pitch,
                                turns,
                                axis,
                                left: left.unwrap_or(false),
                            }))
                        } else {
                            None
                        };
                        let spline = positional || (coil.is_none() && r.take("spline"));
                        let mut points = vec![];
                        let mut station_formula = None;
                        if coil.is_none() {
                            if spline {
                                r.expect("(")?;
                            }
                            r.skip();
                            if spline && op == "tube" && !r.rest.starts_with('[') {
                                let call = r.expr()?;
                                if !matches!(&call.kind, ExprKind::Call(_, _)) {
                                    return Err(r.error_at(
                                        call.span.start,
                                        "expected spatial station list formula call",
                                    ));
                                }
                                station_formula = Some(Box::new(call));
                            } else {
                                r.expect("[")?;
                                loop {
                                    points.push(*r.triple()?);
                                    if points.len() > 256 {
                                        return Err(r.error("tube path limit"));
                                    }
                                    if !r.take(",") {
                                        break;
                                    }
                                }
                                r.expect("]")?;
                            }
                            if spline {
                                r.expect(")")?;
                            }
                        }
                        let diameter = if sketch.is_none() {
                            for t in [",", "d", ":"] {
                                r.expect(t)?;
                            }
                            Some(r.expr()?)
                        } else {
                            None
                        };
                        let (mut bend, mut wall) = (None, None);
                        while r.take(",") {
                            let field = match r.ident()? {
                                "bend" if bend.is_none() => &mut bend,
                                "wall" if sketch.is_none() && wall.is_none() => &mut wall,
                                _ => return Err(r.error("invalid tube option")),
                            };
                            r.expect(":")?;
                            *field = Some(r.expr()?);
                        }
                        r.expect(")")?;
                        if let Some(sketch) = sketch {
                            history.push(Statement::PathSweep {
                                name,
                                sketch,
                                points,
                                bend,
                                spline,
                            });
                        } else {
                            history.push(Statement::Tube {
                                coil,
                                spline,
                                wall,
                                name,
                                points,
                                station_formula,
                                diameter: diameter.unwrap(),
                                bend,
                                cut: op == "cut",
                            });
                        }
                    }
                    #[cfg(not(feature = "experimental"))]
                    "readStep" | "precisionSweep" | "directEdit" => {
                        r.require_experimental()?;
                    }
                    #[cfg(feature = "experimental")]
                    "readStep" => {
                        let path = r.string()?;
                        let sew = if r.take(",") {
                            r.expect("sew")?;
                            r.expect(":")?;
                            Some(r.literal()?)
                        } else {
                            None
                        };
                        r.expect(")")?;
                        history.push(Statement::StepFile(name, path, sew));
                    }
                    #[cfg(feature = "experimental")]
                    "precisionSweep" => {
                        history.push(Statement::Precision(name, Box::new(r.precision()?)));
                    }
                    #[cfg(feature = "experimental")]
                    "directEdit" => {
                        let action = r.ident()?.to_owned();
                        for token in [",", "at", ":", "["] {
                            r.expect(token)?;
                        }
                        let mut points = Vec::new();
                        if !r.take("]") {
                            loop {
                                if points.len() >= 256 {
                                    return Err(r.error("direct edit point limit"));
                                }
                                points.push(*r.triple()?);
                                if r.take("]") {
                                    break;
                                }
                                r.expect(",")?;
                            }
                        }
                        for token in [",", "values", ":", "["] {
                            r.expect(token)?;
                        }
                        let mut values = Vec::new();
                        if !r.take("]") {
                            loop {
                                if values.len() >= 256 {
                                    return Err(r.error("direct edit parameter limit"));
                                }
                                values.push(r.expr()?);
                                if r.take("]") {
                                    break;
                                }
                                r.expect(",")?;
                            }
                        }
                        r.expect(")")?;
                        history.push(Statement::DirectEdit {
                            name,
                            action,
                            points,
                            values,
                        });
                    }
                    "fillet" | "chamfer" => {
                        let full_mark = r.snapshot();
                        if op == "fillet" && r.take("between") && r.take(":") {
                            r.expect("[")?;
                            let side_a = r.face_target()?;
                            r.expect(",")?;
                            let side_b = r.face_target()?;
                            for t in ["]", ",", "full", ":"] {
                                r.expect(t)?;
                            }
                            let middle = r.face_target()?;
                            r.expect(")")?;
                            history.push(Statement::FullRound {
                                name,
                                sides: Box::new([side_a, side_b]),
                                middle,
                            });
                            break 'stmt;
                        }
                        r.restore(full_mark);
                        // Try generalized edge-term list for two-distance chamfer, distance-angle
                        // chamfer, variable-radius fillet, and let-bound edge aliases first.
                        let edge_mark = r.snapshot();
                        let starts_with_alias = {
                            let m = r.snapshot();
                            let yes = r.ident().is_ok_and(|id| edge_lets.contains(id));
                            r.restore(m);
                            yes
                        };
                        let parsed_terms = if starts_with_alias {
                            r.edge_terms(true, &edge_lets)?
                        } else {
                            r.edge_terms(true, &edge_lets).ok().flatten()
                        };
                        if let Some(terms) = parsed_terms
                            && r.take(",")
                        {
                            let list_mark = r.snapshot();
                            if r.take("[") {
                                // Scan up to 128 items (matching `Reader::binary`'s expression
                                // budget) before deciding whether a trailing `[` makes this an
                                // inline indexed scalar expression such as `[1, 2][style]`.
                                let mut items = vec![r.expr()?];
                                while r.take(",") {
                                    if items.len() >= 128 {
                                        return Err(r.error("expression limit"));
                                    }
                                    items.push(r.expr()?);
                                }
                                r.expect("]")?;
                                let after_close = r.snapshot();
                                if r.take("[") {
                                    // Indexed scalar size expression such as `[1, 2][style]`
                                    // (not a two-distance chamfer or variable-radius list).
                                    r.restore(list_mark);
                                } else if op == "chamfer" {
                                    r.restore(after_close);
                                    if items.len() != 2 {
                                        return Err(r.error(
                                            "two-distance chamfer requires exactly two distances",
                                        ));
                                    }
                                    let mut it = items.into_iter();
                                    let first = it.next().unwrap();
                                    let second = it.next().unwrap();
                                    for t in [",", "along", ":"] {
                                        r.expect(t)?;
                                    }
                                    let along = r.face_target()?;
                                    r.expect(")")?;
                                    history.push(Statement::ChamferAlong {
                                        name,
                                        edges: terms,
                                        first,
                                        second: Some(second),
                                        angle: None,
                                        along,
                                    });
                                    break 'stmt;
                                } else {
                                    r.restore(after_close);
                                    if items.len() > 64 {
                                        return Err(r.error("variable fillet station limit"));
                                    }
                                    if items.len() < 2 {
                                        return Err(
                                            r.error("variable fillet requires at least two radii")
                                        );
                                    }
                                    for t in [",", "at", ":", "["] {
                                        r.expect(t)?;
                                    }
                                    let mut points = vec![*r.triple()?];
                                    while r.take(",") {
                                        if points.len() >= 64 {
                                            return Err(r.error("variable fillet station limit"));
                                        }
                                        points.push(*r.triple()?);
                                    }
                                    r.expect("]")?;
                                    r.expect(")")?;
                                    if points.len() != items.len() {
                                        return Err(r.error(
                                            "variable fillet radii and points count mismatch",
                                        ));
                                    }
                                    history.push(Statement::VariableFillet {
                                        name,
                                        edges: terms,
                                        radii: items,
                                        points,
                                    });
                                    break 'stmt;
                                }
                            }
                            if op == "chamfer" {
                                let ang_mark = r.snapshot();
                                if let Ok(first) = r.expr()
                                    && r.take(",")
                                    && r.take("angle")
                                {
                                    r.expect(":")?;
                                    let angle = r.expr()?;
                                    for t in [",", "along", ":"] {
                                        r.expect(t)?;
                                    }
                                    let along = r.face_target()?;
                                    r.expect(")")?;
                                    history.push(Statement::ChamferAlong {
                                        name,
                                        edges: terms,
                                        first,
                                        second: None,
                                        angle: Some(angle),
                                        along,
                                    });
                                    break 'stmt;
                                }
                                r.restore(ang_mark);
                            }
                            if starts_with_alias {
                                let radius = r.expr()?;
                                let stop_at_ends = r.take(",");
                                if stop_at_ends {
                                    r.expect("run_on")?;
                                    r.expect(":")?;
                                    r.expect("false")?;
                                }
                                r.expect(")")?;
                                history.push(Statement::EdgeFinish {
                                    along: None,
                                    stop_at_ends,
                                    name,
                                    edges: terms,
                                    radius,
                                    fillet: op == "fillet",
                                });
                                break 'stmt;
                            }
                        }
                        r.restore(edge_mark);
                        r.expect("edges")?;
                        r.expect("(")?;
                        let feature = r.ident()?.to_owned();
                        if feature == "at" && r.take(":") {
                            r.require_experimental()?;
                            #[cfg(feature = "experimental")]
                            {
                                r.expect("[")?;
                                let mut points = vec![];
                                loop {
                                    points.push(*r.triple()?);
                                    if points.len() > 256 {
                                        return Err(r.error("edge selector limit"));
                                    }
                                    if !r.take(",") {
                                        break;
                                    }
                                }
                                r.expect("]")?;
                                r.expect(")")?;
                                r.expect(",")?;
                                let radius = r.expr()?;
                                r.expect(")")?;
                                history.push(Statement::PointFinish {
                                    name,
                                    points,
                                    radius,
                                    fillet: op == "fillet",
                                });
                                break 'stmt;
                            }
                        }
                        if let Some(first) = r.edge_set(false, &feature)? {
                            let mut edges = vec![EdgeTerm::Set(first)];
                            r.expect(")")?;
                            while r.take("+") {
                                if edges.len() >= 256 {
                                    return Err(r.error("edge selector limit"));
                                }
                                if r.take("edges") {
                                    r.expect("(")?;
                                    let key = r.ident()?;
                                    edges.push(EdgeTerm::Set(r.edge_set(true, key)?.ok_or_else(
                                        || {
                                            r.error("unsupported combined edge selector")
                                                .with_unsupported_body()
                                        },
                                    )?));
                                    r.expect(")")?;
                                } else {
                                    let alias = r.ident()?;
                                    if !edge_lets.contains(alias) {
                                        return Err(r
                                            .error("unsupported combined edge selector")
                                            .with_unsupported_body());
                                    }
                                    edges.push(EdgeTerm::Alias(alias.to_owned()));
                                }
                            }
                            r.expect(",")?;
                            let radius = r.expr()?;
                            let stop_at_ends = r.take(",");
                            if stop_at_ends {
                                r.expect("run_on")?;
                                r.expect(":")?;
                                r.expect("false")?;
                            }
                            r.expect(")")?;
                            history.push(Statement::EdgeFinish {
                                along: None,
                                stop_at_ends,
                                name,
                                edges,
                                radius,
                                fillet: op == "fillet",
                            });
                            break 'stmt;
                        }
                        let mut caps = vec![];
                        if r.take(".") {
                            loop {
                                caps.push(
                                    match r.ident()? {
                                        "start" => "start",
                                        "end" => "end",
                                        "top" => "top",
                                        "bottom" => "bottom",
                                        "front" => "front",
                                        "back" => "back",
                                        "left" => "left",
                                        "right" => "right",
                                        "floor" if caps.is_empty() => "floor",
                                        _ => return Err(r.error("expected cap")),
                                    }
                                    .to_string(),
                                );
                                if !r.take("+") {
                                    break;
                                }
                                r.expect(&feature)?;
                                r.expect(".")?;
                            }
                            if caps.iter().any(|c| c == "floor") && caps != ["floor"] {
                                return Err(r.error("floor requires walls"));
                            }
                            if caps != ["floor"] && r.take(")") {
                                let mut ends = vec![(feature, caps)];
                                while r.take("+") {
                                    r.expect("edges")?;
                                    r.expect("(")?;
                                    let k = r.ident()?.to_string();
                                    r.expect(".")?;
                                    let c = r.ident()?;
                                    if !matches!(
                                        c,
                                        "start"
                                            | "end"
                                            | "top"
                                            | "bottom"
                                            | "front"
                                            | "back"
                                            | "left"
                                            | "right"
                                    ) {
                                        return Err(r.error("expected start or end"));
                                    }
                                    r.expect(")")?;
                                    ends.push((k, vec![c.to_owned()]));
                                }
                                r.expect(",")?;
                                let start = r.rest;
                                let radius = r.expr()?;
                                r.expect(")")?;
                                let mut last = Some(radius);
                                for (i, (feature, caps)) in ends.into_iter().rev().enumerate() {
                                    let radius = if let Some(e) = last.take() {
                                        e
                                    } else {
                                        let rest = r.rest;
                                        r.rest = start;
                                        let value = r.expr()?;
                                        r.rest = rest;
                                        value
                                    };
                                    history.push(Statement::Finish {
                                        name: if i == 0 {
                                            name.clone()
                                        } else {
                                            format!("{name}#{i}")
                                        },
                                        feature,
                                        caps,
                                        radius,
                                        fillet: op == "fillet",
                                    });
                                }
                                break 'stmt;
                            }
                            r.expect(",")?;
                            let other = r.ident()?.to_owned();
                            r.expect(".")?;
                            if feature != other {
                                if !matches!(caps.as_slice(), [c] if c == "start" || c == "bottom")
                                {
                                    return Err(r.error("expected bottom cap"));
                                }
                                r.expect("walls")?;
                                r.expect(")")?;
                                r.expect(",")?;
                                let radius = r.expr()?;
                                r.expect(")")?;
                                history.push(Statement::WallFinish(
                                    name,
                                    feature,
                                    other,
                                    radius,
                                    op == "fillet",
                                ));
                                break 'stmt;
                            }
                            r.expect(if caps == ["floor"] { "walls" } else { "sides" })?;
                        } else {
                            r.expect(",")?;
                            r.expect("circular")?;
                        }
                        r.expect(")")?;
                        r.expect(",")?;
                        let radius = r.expr()?;
                        r.expect(")")?;
                        history.push(Statement::Finish {
                            name,
                            feature,
                            caps,
                            radius,
                            fillet: op == "fillet",
                        });
                    }
                    "hole" => {
                        let feature = r.ident()?.to_string();
                        let (placement, station) = if feature == "place" && r.take("(") {
                            r.expect("origin")?;
                            let p = r.explicit_place()?;
                            r.expect(")")?;
                            (Some(Box::new(p)), None)
                        } else if matches!(feature.as_str(), "xy" | "xz" | "yz") && r.take("(") {
                            let w = r.expr()?;
                            r.expect(")")?;
                            (None, Some(w))
                        } else {
                            (None, None)
                        };
                        let mut unsupported_named_side = None;
                        let role = if placement.is_none() && station.is_none() && r.take(".") {
                            let role = r.ident()?;
                            if role == "side" && r.take("(") {
                                r.skip();
                                let side_start = r.byte_offset();
                                if let Some(member) =
                                    r.try_parse(|r| r.qualified_original_edge(&feature))
                                {
                                    member
                                } else if let Some(member) = r.try_parse(|r| {
                                    let profile = r.ident()?;
                                    r.expect(".")?;
                                    let member = r.ident()?;
                                    if !matches!(member, "top" | "bottom" | "left" | "right") {
                                        return Err(r.error("expected named profile side"));
                                    }
                                    r.expect(")")?;
                                    Ok(format!("side.{profile}.{member}"))
                                }) {
                                    unsupported_named_side = Some(side_start);
                                    member
                                } else {
                                    r.expect("edge")?;
                                    r.expect("[")?;
                                    let n = r.number()?;
                                    if n.fract() != 0. || n > 1023. {
                                        return Err(r.error("invalid side index"));
                                    }
                                    r.expect("]")?;
                                    r.expect(")")?;
                                    format!("side.edge.{n}")
                                }
                            } else {
                                role.to_string()
                            }
                        } else {
                            String::new()
                        };
                        let witness = if role == "near" {
                            r.expect("(")?;
                            let point = r.triple()?;
                            r.expect(")")?;
                            Some(point)
                        } else if matches!(
                            role.as_str(),
                            "top"
                                | "bottom"
                                | "start"
                                | "end"
                                | "right"
                                | "left"
                                | "front"
                                | "back"
                                | "floor"
                        ) && r.take(".")
                        {
                            r.expect("near")?;
                            r.expect("(")?;
                            let point = r.triple()?;
                            r.expect(")")?;
                            Some(point)
                        } else {
                            None
                        };
                        let support = FaceRef { feature, role };
                        let before = r.snapshot();
                        for t in [",", "at", ":"] {
                            r.expect(t)?;
                        }
                        let start = r.snapshot();
                        let named_pairs = r.try_parse(|r| r.named_pair_placements());
                        let mut simple = named_pairs.is_none() && r.take("[") && !r.take("[") && {
                            let mark = r.snapshot();
                            let is_formula = r.ident().is_ok_and(|id| r.formulas.contains_key(id))
                                && r.take("(");
                            r.restore(mark);
                            !is_formula
                        };
                        let mut at = if let Some(pairs) = named_pairs {
                            pairs
                        } else if simple {
                            r.restore(start);
                            if let Some(c) = r.try_parse(|r| r.coord()) {
                                Transform::Repeat(vec![c])
                            } else {
                                simple = false;
                                Transform::World(vec![*r.triple()?])
                            }
                        } else {
                            r.restore(before);
                            r.pattern()?
                        };
                        r.expect(",")?;
                        let diameter = if r.take("thread") {
                            r.expect(":")?;
                            let start = r.offset();
                            let designation = r.string()?.to_string();
                            let spec = crate::threads::parse_thread_spec(&designation)
                                .map_err(|msg| r.error(&msg))?;
                            metadata.threads.insert(name.clone(), designation);
                            Expr {
                                span: start..r.offset(),
                                kind: ExprKind::Quantity(spec.pilot_mm, Unit::Mm),
                            }
                        } else {
                            r.expect("d")?;
                            r.expect(":")?;
                            r.expr()?
                        };
                        let (mut depth, mut sink, mut sink_angle) = (None, None, None);
                        let (mut cb, mut cb_depth) = (None, None);
                        while r.take(",") {
                            let key = r.ident()?;
                            r.expect(":")?;
                            match key {
                                "depth" if depth.is_none() => depth = Some(r.expr()?),
                                "countersink_d" if sink.is_none() => sink = Some(r.expr()?),
                                "countersink_angle" if sink_angle.is_none() => {
                                    sink_angle = Some(r.expr()?)
                                }
                                "counterbore_d" if cb.is_none() => cb = Some(r.expr()?),
                                "counterbore_depth" if cb_depth.is_none() => {
                                    cb_depth = Some(r.expr()?)
                                }
                                _ => return Err(r.error("invalid hole option")),
                            }
                        }
                        r.expect(")")?;
                        if sink_angle.is_some() && sink.is_none() {
                            return Err(r.error("countersink_angle requires countersink_d"));
                        }
                        let bore = match (cb, cb_depth) {
                            (None, None) => None,
                            (Some(d), Some(h)) if sink.is_none() => Some(Box::new([d, h])),
                            _ => return Err(r.error("expected counterbore diameter and depth")),
                        };
                        if let Some(byte) = unsupported_named_side {
                            return Err(r
                                .error_at(byte, "unsupported named profile side hole support")
                                .with_unsupported_body());
                        }
                        if simple
                            && witness.is_none()
                            && bore.is_none()
                            && depth.is_none()
                            && sink.is_none()
                            && matches!(support.role.as_str(), "top" | "end")
                        {
                            let Transform::Repeat(coords) = &mut at else {
                                unreachable!()
                            };
                            hole = Some(Hole {
                                name,
                                support,
                                at: *coords.remove(0),
                                diameter,
                            });
                            hole_span = Some(stmt_start);
                        } else {
                            history.push(Statement::Drill {
                                witness,
                                station,
                                placement,
                                name,
                                support,
                                at: Box::new(at),
                                diameter,
                                depth,
                                sink,
                                sink_angle,
                                bore,
                            });
                        }
                    }
                    "thread" => {
                        let target = r.face_target()?;
                        let mut pitch = None;
                        let mut from = None;
                        let mut left = None;
                        let mut depth = None;
                        let mut angle = None;
                        let mut root = None;
                        let mut turns = None;
                        let mut starts = None;
                        while r.take(",") {
                            let key = r.ident()?;
                            r.expect(":")?;
                            match key {
                                "pitch" if pitch.is_none() => pitch = Some(r.expr()?),
                                "from" if from.is_none() => from = Some(r.face_target()?),
                                "hand" if left.is_none() => {
                                    left = Some(match r.ident()? {
                                        "right" => false,
                                        "left" => true,
                                        _ => {
                                            return Err(
                                                r.error("expected right or left for thread hand")
                                            );
                                        }
                                    });
                                }
                                "depth" if depth.is_none() => depth = Some(r.expr()?),
                                "angle" if angle.is_none() => angle = Some(r.expr()?),
                                "root" if root.is_none() => root = Some(r.expr()?),
                                "turns" if turns.is_none() => turns = Some(r.expr()?),
                                "starts" if starts.is_none() => starts = Some(r.expr()?),
                                _ => {
                                    return Err(r.error("unknown or duplicate thread option"));
                                }
                            }
                        }
                        r.expect(")")?;
                        let pitch = pitch.ok_or_else(|| r.error("thread requires pitch"))?;
                        history.push(Statement::Thread {
                            name,
                            target,
                            from,
                            pitch,
                            left: left.unwrap_or(false),
                            depth,
                            angle,
                            root,
                            turns,
                            starts,
                        });
                    }
                    "extrude" | "revolve" | "cut" => {
                        history.push(Statement::Sweep(Box::new(sweep(&mut r, name, op)?)))
                    }
                    "union" | "difference" | "intersection" => {
                        r.require_experimental()?;
                        #[cfg(feature = "experimental")]
                        {
                            let left = r.ident()?.into();
                            r.expect(",")?;
                            let right = r.ident()?.into();
                            r.expect(")")?;
                            let op = match op {
                                "union" => Boolean::Add,
                                "difference" => Boolean::Cut,
                                _ => Boolean::Intersect,
                            };
                            history.push(Statement::Boolean {
                                name,
                                op,
                                left,
                                right,
                            });
                        }
                    }
                    _ => {
                        return Err(r
                            .error(&format!("unsupported solid operation {op}"))
                            .with_unsupported_body());
                    }
                }
            }
        }
        if let Some(error) = first_gate_error {
            return Err(error);
        }
        let new_statements = &history[previous_history_len..];
        progress.requested_scalar_seen |= new_statements.iter().any(|statement| {
            matches!(statement, Statement::Let(name, value) if requested_scalars.contains(&name.as_str()) && scalar_export_expression(value))
        });
        ordered_scope |= new_statements
            .iter()
            .any(|s| matches!(s, Statement::Mass(_)));
        let reached_let = new_statements
            .iter()
            .any(|s| matches!(s, Statement::Let(..)));
        if declaration
            || ((ordered_scope
                || progress.end.is_some()
                || progress.point_end.is_some()
                || progress.header_points)
                && reached_let)
        {
            progress.end = Some(r.byte_offset());
        }
        if new_statements
            .iter()
            .any(|statement| point_list_declaration(statement, requested_points))
        {
            progress.point_end = Some(r.byte_offset());
        }
        progress.declaration_error = false;
        r.context.clear();
        while history_spans.len() < history.len() {
            history_spans.push(stmt_start);
        }
    }
    if let Some(error) = first_gate_error {
        return Err(error);
    }
    debug_assert_eq!(history.len(), history_spans.len());
    r.skip();
    if !r.rest.is_empty() {
        progress.declaration_error = true;
        return Err(r.error("unexpected trailing input"));
    }
    Ok(Part {
        version,
        imports,
        qualified_placement_members: r.qualified_placement_members,
        qualified_scalar_members: r.qualified_scalar_members,
        import_spans,
        name,
        metadata,
        center_of_mass,
        frames,
        frame_spans,
        color_points,
        color_side_spans,
        bindings,
        scalar_guards,
        history,
        history_spans,
        hole,
        hole_span,
        requirements,
        requirement_spans,
        size_limits,
        size_limit_spans,
        min_wall_limits,
        capacity_limits,
        warning_spans,
        procurement_span,
    })
}

fn sketch(r: &mut Reader) -> Result<Sketch> {
    let id = r.ident()?.into();
    r.expect("on")?;
    use crate::ir::Plane;
    let support_start = r.rest;
    let key = r.ident()?;
    let mut witnessed_side = None;
    let mut support_witness = None;
    let support = if key == "place" {
        r.expect("(")?;
        r.expect("origin")?;
        let place = r.explicit_place()?;
        r.expect(")")?;
        Support::Placed(Box::new(place))
    } else if r.take(".") {
        let role = r.ident()?;
        if role == "sides" && r.take(".") {
            let start = r.byte_offset();
            r.expect("near")?;
            r.expect("(")?;
            r.unindexed_triple()?;
            r.expect(")")?;
            witnessed_side = Some(start);
        }
        r.skip();
        if role == "near" || role == "side" && r.rest.starts_with('(') {
            // Reuse the exact side selector and world witness grammar.
            r.rest = support_start;
            match r.shell_face_target()? {
                FaceTargetExpr::Named(face) => Support::Face(face),
                FaceTargetExpr::Near { feature, point } => {
                    support_witness = Some(point);
                    Support::Face(FaceRef {
                        feature,
                        role: "near".into(),
                    })
                }
            }
        } else {
            Support::Face(FaceRef {
                feature: key.into(),
                role: role.into(),
            })
        }
    } else {
        if !matches!(key, "xy" | "xz" | "yz") {
            Support::Frame(key.into())
        } else {
            Support::Plane(match key {
                "xy" => Plane::Xy,
                "xz" => Plane::Xz,
                "yz" => Plane::Yz,
                _ => unreachable!(),
            })
        }
    };
    let offset = if r.take("(") {
        let n = r.expr()?;
        r.expect(")")?;
        Some(n)
    } else {
        None
    };
    let anchor = if r.take("at") {
        if !matches!(support, Support::Face(_)) {
            return Err(r.error("sketch at requires a physical face support"));
        }
        r.skip();
        if r.rest.starts_with('[')
            && let Some(pair) = r.try_parse(|r| r.coord())
        {
            Some(SketchAnchor::Planar(pair))
        } else {
            Some(SketchAnchor::World(r.triple()?))
        }
    } else {
        None
    };
    r.expect("{")?;
    let mut profiles = vec![];
    loop {
        let name = r.ident()?.to_owned();
        r.expect("=")?;
        profiles.push((name, r.shape(0, 0)?));
        if r.take("}") {
            break;
        }
    }
    if let Some(start) = witnessed_side {
        return Err(r
            .error_at(start, "unsupported witnessed sketch support")
            .with_unsupported_body());
    }
    let profile_name = profiles.last().unwrap().0.clone();
    Ok(Sketch {
        name: id,
        support,
        offset,
        support_witness,
        anchor,
        profile_name,
        profiles,
    })
}

use crate::ir::Boolean;

fn sweep(r: &mut Reader, name: String, kind: &str) -> Result<SweepDecl> {
    let sketch = r.ident()?.to_owned();
    let mut result = SweepDecl {
        draft: None,
        wrap: None,
        helix: None,
        name,
        sketch,
        sweep: Sweep::Up,
        op: if kind == "cut" {
            Boolean::Cut
        } else {
            Boolean::Add
        },
        height: None,
        from: None,
        axis: None,
        at: None,
        angle: None,
    };
    let mut seen = std::collections::BTreeSet::new();
    if kind == "extrude" {
        r.expect(",")?;
        let mark = r.rest;
        if !(r.take("height") && r.take(":")) {
            r.rest = mark;
        }
        result.height = Some(r.expr()?);
        seen.insert("height");
    }
    while r.take(",") {
        let key = r.ident()?;
        if !seen.insert(key) {
            return Err(r.error("duplicate sweep option"));
        }
        r.expect(":")?;
        match key {
            "draft" if matches!(kind, "extrude" | "cut") => result.draft = Some(r.expr()?),
            "wrap" if matches!(kind, "extrude" | "cut") => {
                result.wrap = Some(r.wrap_target()?);
            }
            "down" | "both" if kind != "revolve" => {
                if seen.contains("both") && seen.contains("down") {
                    return Err(r.error("conflicting sweep directions"));
                }
                if r.take("true") {
                    result.sweep = if key == "down" {
                        Sweep::Down
                    } else {
                        Sweep::Both
                    };
                } else {
                    r.expect("false")?;
                }
            }
            "along" if matches!(kind, "cut" | "sweep") => {
                for t in ["helix", "(", "pitch", ":"] {
                    r.expect(t)?;
                }
                let pitch = r.expr()?;
                for t in [",", "turns", ":"] {
                    r.expect(t)?;
                }
                let turns = r.expr()?;
                for t in [",", "about", ":"] {
                    r.expect(t)?;
                }
                let axis_name = r.ident()?.to_owned();
                let about = if axis_name == "place" && r.take("(") {
                    r.expect("origin")?;
                    let placement = r.explicit_place()?;
                    r.expect(")")?;
                    CoilAxis::Placed(Box::new(placement))
                } else {
                    CoilAxis::Named(axis_name)
                };
                let left = if r.take(",") {
                    r.expect("hand")?;
                    r.expect(":")?;
                    if r.take("left") {
                        true
                    } else {
                        r.expect("right")?;
                        false
                    }
                } else {
                    false
                };
                r.expect(")")?;
                result.helix = Some((pitch, turns, about, left));
            }
            "from" if kind != "revolve" => result.from = Some(r.expr()?),
            "depth" if kind == "cut" => result.height = Some(r.expr()?),
            "outside" if kind == "cut" => {
                if r.take("true") {
                    result.op = Boolean::Intersect
                } else {
                    r.expect("false")?;
                }
            }
            "axis" if kind != "extrude" => {
                result.axis = Some(if r.take("x") {
                    Axis::X
                } else if r.take("y") {
                    Axis::Y
                } else if let Some(line) = r.try_parse(|r| {
                    r.expect("[")?;
                    r.skip();
                    if !r.rest.starts_with('[') {
                        return Err(r.error("expected two planar axis points"));
                    }
                    let first = r.coord()?;
                    r.expect(",")?;
                    r.skip();
                    if !r.rest.starts_with('[') {
                        return Err(r.error("expected two planar axis points"));
                    }
                    let second = r.coord()?;
                    r.expect("]")?;
                    r.skip();
                    if r.rest.starts_with('[') {
                        return Err(r.error("expected two unindexed planar axis points"));
                    }
                    Ok([first, second])
                }) {
                    Axis::Line(line)
                } else {
                    Axis::Vector(r.coord()?)
                })
            }
            "at" if kind != "extrude" => result.at = Some(r.expr()?),
            "angle" if kind != "extrude" => result.angle = Some(r.expr()?),
            _ => {
                return Err(r
                    .error(&format!("unsupported {kind} option {key}"))
                    .with_unsupported_body());
            }
        }
    }
    r.expect(")")?;
    if kind == "cut"
        && result.wrap.is_none()
        && result.draft.is_some()
        && (result.height.is_none()
            || result.op != crate::ir::Boolean::Cut
            || matches!(result.sweep, Sweep::Both))
    {
        return Err(r.error("draft requires a one-sided finite cut"));
    }
    if result.helix.is_some() && seen.len() != 1 {
        return Err(r.error("conflicting helix options"));
    }
    if result.axis.is_some() {
        if ["from", "depth", "both", "down"]
            .iter()
            .any(|k| seen.contains(k))
        {
            return Err(r.error("linear options on revolve"));
        }
    } else if kind == "revolve" || result.angle.is_some() || result.at.is_some() {
        return Err(r.error("missing revolution axis"));
    } else if result.wrap.is_none()
        && result.height.is_none()
        && (seen.contains("from")
            || seen.contains("down")
            || (seen.contains("both") && !matches!(result.sweep, Sweep::Both)))
    {
        // A through cut already extends to both sides of the sketch.
        return Err(r.error("direction or start requires depth"));
    }
    Ok(result)
}

fn point_list_value(value: &Expr) -> bool {
    matches!(value.kind, ExprKind::Points(_) | ExprKind::Pattern(_))
}

fn point_list_declaration(statement: &Statement, requested_points: &[&str]) -> bool {
    matches!(statement, Statement::Let(name, value) if requested_points.contains(&name.as_str()) && point_list_value(value))
}

fn scalar_export_expression(value: &Expr) -> bool {
    match &value.kind {
        ExprKind::Select(values, _) => !values.iter().all(|value| {
            matches!(
                value.kind,
                ExprKind::Pair(_) | ExprKind::Triple(_) | ExprKind::List(_)
            )
        }),
        ExprKind::Number(_)
        | ExprKind::Quantity(..)
        | ExprKind::Reference(_)
        | ExprKind::Negate(_)
        | ExprKind::Binary(..)
        | ExprKind::RateOrDivision { .. }
        | ExprKind::Call(..)
        | ExprKind::PointComponent(..)
        | ExprKind::Index(..)
        | ExprKind::IndexComponent(..)
        | ExprKind::IndexedCoordinate(..)
        | ExprKind::TripleComponent(..) => true,
        _ => false,
    }
}

pub(crate) struct Declarations {
    pub imports: Vec<Import>,
    pub bindings: Vec<Binding>,
    pub guards: Vec<ScalarGuard>,
    pub scalar_members: Vec<(String, String, usize)>,
    pub ordered_scalar: bool,
}

fn declaration_members(
    references: Vec<(String, String, usize)>,
    bindings: &[Binding],
    guards: &[ScalarGuard],
    imports: &[Import],
) -> Vec<(String, String, usize)> {
    references.into_iter().filter(|(_, _, byte)| {
        bindings.iter().any(|b| b.value.span.contains(byte) || matches!(&b.kind, BindingKind::Parameter { range: Some(range), .. } if range.iter().any(|e| e.span.contains(byte))))
            || guards.iter().any(|g| g.limit.span.contains(byte))
            || imports.iter().any(|i| i.arguments.iter().any(|(_, e)| e.span.contains(byte)))
    }).collect()
}

pub(crate) fn declarations_of(
    source: &str,
    requested_points: &[&str],
    requested_scalars: &[&str],
) -> Result<Declarations> {
    let (h, mut r) = header(source)?;
    let opening = r.rest;
    let header_members = r.qualified_scalar_members.clone();
    if r.take("}") {
        r.skip();
        if !r.rest.is_empty() {
            return Err(r.error("unexpected trailing input"));
        }
        return Ok(Declarations {
            scalar_members: header_members,
            imports: h.imports,
            bindings: h.bindings,
            guards: h.scalar_guards,
            ordered_scalar: false,
        });
    }
    if !r.take("sketch") {
        r.ident()?;
        r.expect("=")?;
        r.ident()?;
        r.expect("(")?;
    }
    if opening.trim().is_empty() {
        return Err(Error::syntax("missing imported declarations"));
    }
    // Late parameters may depend on earlier lets. Read actual statements
    // in order, without building any child geometry. Keep declaration-only
    // imports available for siblings whose bodies are outside the subset.
    let mut progress = DeclarationProgress {
        header_points: h
            .bindings
            .iter()
            .any(|b| requested_points.contains(&b.name.as_str()) && point_list_value(&b.value)),
        ..Default::default()
    };
    let parsed = match parse_tracking_declarations(
        source,
        &mut progress,
        true,
        requested_points,
        requested_scalars,
    ) {
        Ok(part) => Some((part, None)),
        Err(error)
            if progress.declaration_error
                || (progress.requested_scalar_seen && !progress.strict_body)
                || (progress.strict_body && !error.is_unsupported_body()) =>
        {
            return Err(error);
        }
        Err(_) => progress
            .end
            .max(progress.point_end)
            .map(|end| parse(&format!("{}\n}}", &source[..end])).map(|part| (part, Some(end))))
            .transpose()?,
    };
    if let Some((part, remaining)) = parsed {
        let ordered = part.has_ordered_declarations()
            || progress.point_end.is_some()
            || progress.header_points
            || part
                .history
                .iter()
                .any(|s| matches!(s, Statement::Parameter(_)));
        // Late scalar exports require the complete provider syntax to parse.
        // Only evaluation is bounded by the last requested declaration.
        let mut last_requested = None;
        for (index, statement) in part.history.iter().enumerate() {
            let Statement::Let(name, value) = statement else {
                continue;
            };
            if !requested_scalars.contains(&name.as_str()) || !scalar_export_expression(value) {
                continue;
            }
            let mut declarations = part
                .bindings
                .iter()
                .filter(|b| b.name == *name)
                .map(|b| b.value.span.start)
                .chain(
                    part.imports
                        .iter()
                        .zip(&part.import_spans)
                        .filter(|(i, _)| i.alias == *name)
                        .map(|(_, span)| *span),
                )
                .chain(part.history.iter().zip(&part.history_spans).filter_map(
                    |(statement, span)| {
                        let declaration = match statement {
                            Statement::Let(id, _)
                            | Statement::LetEdges(id, _)
                            | Statement::Tool(id, ..) => id,
                            Statement::Parameter(binding) => &binding.name,
                            _ => return None,
                        };
                        (declaration == name).then_some(*span)
                    },
                ));
            declarations.next();
            if let Some(byte) = declarations.next() {
                return Err(Error::model(format!("duplicate binding {name}")).with_byte(byte));
            }
            last_requested = Some(index + 1);
        }
        let ordered_scalar = last_requested.is_some() && !ordered;
        if !ordered && !ordered_scalar {
            let mut bindings = h.bindings;
            legacy_point_bindings(opening, &mut bindings);
            return Ok(Declarations {
                scalar_members: header_members,
                imports: h.imports,
                bindings,
                guards: h.scalar_guards,
                ordered_scalar: false,
            });
        }
        let mut items = part.bindings;
        let count = if ordered {
            part.history.len()
        } else {
            last_requested.unwrap_or(part.history.len())
        };
        for (index, statement) in part.history.into_iter().enumerate() {
            // Literal point pairs also belong to the legacy sibling export
            // repertoire. Retain them from the fully parsed tail without
            // evaluating any intervening scalar or geometry declarations.
            if index >= count
                && !matches!(&statement, Statement::Let(_, value) if literal_point_pair(value))
            {
                continue;
            }
            match statement {
                Statement::Parameter(b) => items.push(*b),
                Statement::Mass(value) => items.push(Binding {
                    name: String::new(),
                    value,
                    kind: BindingKind::Mass,
                }),
                Statement::Let(name, value) => items.push(Binding {
                    name,
                    value,
                    kind: BindingKind::Let,
                }),
                _ => {}
            }
        }
        if let Some(end) = remaining {
            legacy_point_bindings(&source[end..], &mut items);
        }
        let scalar_members = declaration_members(
            part.qualified_scalar_members,
            &items,
            &part.scalar_guards,
            &part.imports,
        );
        return Ok(Declarations {
            imports: part.imports,
            bindings: items,
            guards: part.scalar_guards,
            scalar_members,
            ordered_scalar,
        });
    }
    let mut bindings = h.bindings;
    legacy_point_bindings(opening, &mut bindings);
    Ok(Declarations {
        scalar_members: header_members,
        imports: h.imports,
        bindings,
        guards: h.scalar_guards,
        ordered_scalar: false,
    })
}

fn literal_point_pair(value: &Expr) -> bool {
    let ExprKind::Pair(pair) = &value.kind else {
        return false;
    };
    pair.iter().all(|v| {
        matches!(v.kind, ExprKind::Number(_))
            || matches!(&v.kind, ExprKind::Negate(x) if matches!(x.kind, ExprKind::Number(_)))
    })
}

// Preserve the established declaration-only fallback for literal point pairs,
// including those beyond an unsupported geometry statement.
fn legacy_point_bindings(source: &str, bindings: &mut Vec<Binding>) {
    for line in source.lines() {
        let mut q = Reader::new(line);
        if q.take("let")
            && let Ok(key) = q.ident()
            && q.take("=")
            && q.rest.trim_start().starts_with('[')
            && let Ok(value) = q.expr()
            && literal_point_pair(&value)
        {
            q.skip();
            if q.rest.is_empty() {
                bindings.push(Binding {
                    name: key.to_owned(),
                    kind: BindingKind::Let,
                    value,
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Reader;

    #[test]
    fn try_parse_restores_rest_and_node_budget_on_backtrack() {
        let mut r = Reader::new("1 + 2 + 3 + ?");
        r.nodes = 5;
        let result = r.try_parse(|r| {
            let _ = r.expr()?;
            r.expect(")")
        });
        assert!(result.is_none());
        assert_eq!(r.rest, "1 + 2 + 3 + ?");
        assert_eq!(r.nodes, 5);
    }

    #[test]
    fn stroke_width_syntax_error_is_not_swallowed_by_backtracking() {
        let src = r#"partdown 2 part "BadStroke" {
            sketch s on xy { p = stroke([[0, 0], [10, 0]], width: 1 + ) }
            b = extrude(s, 2)
        }"#;
        let err = super::parse(src).unwrap_err();
        assert!(
            !err.message().contains("expected indexed points"),
            "stroke width syntax error should not backtrack into coord: {err}"
        );
    }

    #[test]
    fn actionable_arc_via_and_enclosing_construct_diagnostics() {
        // arc(..., via: ...) hints to use 'through:' instead of 'via:'.
        let via_src = r#"partdown 2 part "Via" {
            sketch s on xy { p = path([0, 0], arc([10, 0], via: [5, 5]), line([0, 0])) }
            b = extrude(s, 2)
        }"#;
        let err = super::parse(via_src).unwrap_err();
        assert!(
            err.message()
                .contains("expected through, center or radius (hint: use 'through:', not 'via:')"),
            "unexpected via error: {err}"
        );

        // Missing ')' inside path(...) names path(...) as the enclosing construct.
        let path_paren = r#"partdown 2 part "PathParen" {
            sketch s on xy { p = path([0, 0], line([10, 0]), line([0, 10]) }
            b = extrude(s, 2)
        }"#;
        let err = super::parse(path_paren).unwrap_err();
        assert!(
            err.message().contains("expected \")\" in path(...)"),
            "unexpected path paren error: {err}"
        );

        // Missing ',' inside arc(...) names arc(...) as the enclosing construct.
        let arc_comma = r#"partdown 2 part "ArcComma" {
            sketch s on xy { p = path([0, 0], arc([10, 0] radius: 5)) }
            b = extrude(s, 2)
        }"#;
        let err = super::parse(arc_comma).unwrap_err();
        assert!(
            err.message().contains("expected \",\" in arc(...)"),
            "unexpected arc comma error: {err}"
        );

        // Missing ')' inside a feature call names the feature call.
        let feat_paren = r#"partdown 2 part "FeatParen" {
            sketch s on xy { p = rect(10, 10) }
            b = extrude(s, 4
        }"#;
        let err = super::parse(feat_paren).unwrap_err();
        assert!(
            err.message().contains("expected \")\" in extrude(...)"),
            "unexpected feature paren error: {err}"
        );

        // Unequal arc radii reports exact start radius, end radius, delta, and guidance.
        let arc_radii = r#"partdown 2 part "BadRadii" {
            sketch s on xy { p = path([0, 0], arc([10, 0], center: [5.001, 0], way: ccw), line([0, 0])) }
            b = extrude(s, 2)
        }"#;
        let ast = super::parse(arc_radii).unwrap();
        let err = crate::evaluate(&ast, &Default::default()).unwrap_err();
        let msg = err.message();
        assert!(
            msg.contains("unequal arc radii:")
                && msg.contains("5.0010 mm")
                && msg.contains("4.9990 mm")
                && msg.contains("delta 0.0020 mm")
                && msg.contains("arc(end, radius: R)"),
            "unexpected unequal arc radii message: {msg}"
        );

        // Sub-micron mismatch (> 1e-7 mm) uses 7-decimal precision so delta is never printed as 0.
        let tiny_radii = r#"partdown 2 part "TinyRadii" {
            sketch s on xy { p = path([0, 0], arc([10, 0], center: [5.0000002, 0], way: ccw), line([0, 0])) }
            b = extrude(s, 2)
        }"#;
        let tiny_err =
            crate::evaluate(&super::parse(tiny_radii).unwrap(), &Default::default()).unwrap_err();
        assert!(
            tiny_err.message().contains("delta 0.0000004 mm"),
            "unexpected tiny arc delta message: {}",
            tiny_err.message()
        );
    }
}
