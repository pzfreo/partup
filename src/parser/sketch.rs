use super::Reader;
use crate::Result as R;
use crate::ast::*;

impl Reader<'_> {
    pub(super) fn arg(&mut self, key: &str) -> R<()> {
        self.expect(",")?;
        self.expect(key)?;
        self.expect(":")
    }
    pub(super) fn coord(&mut self) -> R<Coord> {
        // A coordinate pair may itself contain scalar list selections.
        if let Some(pair) = self.try_parse(|r| {
            r.expect("[")?;
            let x = r.expr()?;
            r.expect(",")?;
            let y = r.expr()?;
            r.expect("]")?;
            r.skip();
            if r.rest.starts_with('[') {
                return Err(r.error("expected coordinate pair"));
            }
            Ok(Box::new([x, y]))
        }) {
            return Ok(pair);
        }
        let saved = self.rest;
        let nested = self.take("[") && self.take("[");
        self.rest = saved;
        if nested {
            let expr = self.expr()?;
            let ExprKind::Select(points, index) = expr.kind else {
                return Err(self.error("expected indexed points"));
            };
            let mut axes = [vec![], vec![]];
            for p in points {
                let ExprKind::Pair(pair) = p.kind else {
                    return Err(self.error("expected coordinate pair"));
                };
                let [x, y] = *pair;
                axes[0].push(x);
                axes[1].push(y);
            }
            return Ok(Box::new(axes.map(|values| Expr {
                span: expr.span.clone(),
                kind: ExprKind::Select(values, index.clone()),
            })));
        }
        if self.take("[") {
            let x = self.expr()?;
            self.expect(",")?;
            let y = self.expr()?;
            self.expect("]")?;
            Ok(Box::new([x, y]))
        } else {
            let start = self.offset();
            let mut name = self.ident()?.to_string();
            if self.formulas.contains_key(&name) && self.take("(") {
                if self.world_formulas.contains(&name) {
                    return Err(self.error("expected two-coordinate point formula"));
                }
                return self.point_formula_components(&name, start, ["x", "y"]);
            }
            if self.take(".") {
                name.push('.');
                name.push_str(self.ident()?);
            }
            if self.take("[") {
                let index = self.expr()?;
                self.expect("]")?;
                if let ExprKind::Number(n) = index.kind {
                    if n.fract() != 0. || n > 1023. {
                        return Err(self.error("invalid point index"));
                    }
                    name.push_str(&format!(".{n}"));
                } else {
                    let span = start..self.offset();
                    let index = std::sync::Arc::new(index);
                    return Ok(Box::new([0., 1.].map(|axis| Expr {
                        span: span.clone(),
                        kind: ExprKind::IndexedCoordinate(
                            name.clone(),
                            index.clone(),
                            axis as usize,
                        ),
                    })));
                }
            }
            Ok(Box::new(["x", "y"].map(|axis| Expr {
                span: start..self.offset(),
                kind: ExprKind::Reference(format!("{name}.{axis}")),
            })))
        }
    }
    // Preserve bare scalar coordinates and indexed alternatives; a mixed
    // collection or singleton name has unambiguous list syntax.
    pub(super) fn named_pair_placements(&mut self) -> R<Transform> {
        self.expect("[")?;
        let mut pairs = Vec::new();
        let mut named = false;
        let mut literal = false;
        loop {
            self.skip();
            let start = self.offset();
            let pair = if self.take("[") {
                let x = self.expr()?;
                self.expect(",")?;
                let y = self.expr()?;
                self.expect("]")?;
                literal = true;
                PlacementPair::Literal(Box::new([x, y]))
            } else {
                named = true;
                PlacementPair::Named(self.ident()?.to_owned(), start)
            };
            pairs.push(pair);
            if !self.take(",") {
                break;
            }
        }
        self.expect("]")?;
        self.skip();
        if !named || (!literal && pairs.len() != 1) || self.rest.starts_with('[') {
            return Err(self.error("expected named and literal drilling pairs"));
        }
        Ok(Transform::NamedPairs(pairs))
    }
    pub(super) fn points(&mut self) -> R<Vec<Coord>> {
        self.expect("[")?;
        let mut pts = vec![self.coord()?];
        while self.take(",") {
            pts.push(self.coord()?);
        }
        self.expect("]")?;
        Ok(pts)
    }
    fn options2d(&mut self, corner: bool, turn: bool) -> R<Options> {
        let mut o = Options::default();
        while self.take(",") {
            let k = self.ident()?;
            self.expect(":")?;
            match k {
                "center" if o.center.is_none() => o.center = Some(self.coord()?),
                "turn" if turn && o.turn.is_none() => o.turn = Some(self.expr()?),
                "corner" if corner && o.corners.is_empty() => {
                    if self.take("[") {
                        o.corners.push(self.expr()?);
                        while self.take(",") {
                            o.corners.push(self.expr()?);
                        }
                        self.expect("]")?;
                        if self.take("[") {
                            let index = self.expr()?;
                            self.expect("]")?;
                            o.corners = vec![Expr {
                                span: index.span.clone(),
                                kind: ExprKind::Select(o.corners, std::sync::Arc::new(index)),
                            }];
                        }
                    } else {
                        o.corners.push(self.expr()?);
                    }
                }
                _ => return Err(self.error("unknown or duplicate profile option")),
            }
        }
        Ok(o)
    }
    fn way(&mut self) -> R<bool> {
        self.arg("way")?;
        if self.take("cw") {
            Ok(true)
        } else {
            self.expect("ccw")?;
            Ok(false)
        }
    }
    fn spline_samples(&mut self) -> R<Transform> {
        self.skip();
        if self.rest.starts_with('[') {
            Ok(Transform::Repeat(self.points()?))
        } else {
            let mark = self.snapshot();
            if self.take("plot") && self.take("(") {
                self.restore(mark);
                return self.placements();
            }
            self.restore(mark);
            Ok(Transform::Named(self.ident()?.to_owned()))
        }
    }
    fn path2d(&mut self, stroke: bool) -> R<Profile> {
        self.skip();
        if stroke
            && !self.rest.starts_with('[')
            && let Some(path) = self.try_parse(|r| {
                let path = r.placements()?;
                r.arg("width")?;
                Ok(path)
            })
        {
            return Ok(Profile::BoundStroke(Box::new(path), self.expr()?));
        }
        // A stroke may begin with either a point list or a single point followed by path steps.
        if stroke
            && self.rest.starts_with('[')
            && let Some(pts) = self.try_parse(|r| {
                let pts = r.points()?;
                r.arg("width")?;
                Ok(pts)
            })
        {
            let mut pts = pts.into_iter();
            return Ok(Profile::Path(
                pts.next().ok_or_else(|| self.error("empty stroke"))?,
                pts.map(Step::Line).collect(),
                Some(self.expr()?),
            ));
        }
        let first = self.coord()?;
        let mut steps = vec![];
        while self.take(",") {
            if stroke && self.take("width") {
                self.expect(":")?;
                return Ok(Profile::Path(first, steps, Some(self.expr()?)));
            }
            let kind = self.ident()?;
            self.expect("(")?;
            let step = self.in_context(format!("{kind}(...)"), |r| {
                if kind == "spline" {
                    let points = r.spline_samples()?;
                    let (start, end) = if r.take(",") {
                        r.expect("smooth")?;
                        r.expect(":")?;
                        match r.ident()? {
                            "start" => (true, false),
                            "end" => (false, true),
                            "both" => (true, true),
                            _ => return Err(r.error("expected start, end or both")),
                        }
                    } else {
                        (false, false)
                    };
                    r.expect(")")?;
                    return Ok(Step::Spline(Box::new(points), start, end));
                }
                let end = r.coord()?;
                let step = match kind {
                    "line" => Step::Line(end),
                    "arc" => {
                        r.expect(",")?;
                        let spec = r.ident()?;
                        r.expect(":")?;
                        Step::Arc(
                            end,
                            match spec {
                                "through" => ArcSpec::Through(r.coord()?),
                                "center" => ArcSpec::Center(r.coord()?, r.way()?),
                                "radius" => ArcSpec::Radius(r.expr()?, r.way()?),
                                "via" => {
                                    return Err(r.error(
                                        "expected through, center or radius (hint: use 'through:', not 'via:')",
                                    ));
                                }
                                _ => return Err(r.error("expected through, center or radius")),
                            },
                        )
                    }
                    _ => return Err(r.error("expected line or arc")),
                };
                r.expect(")")?;
                Ok(step)
            })?;
            steps.push(step);
        }
        if stroke {
            return Err(self.error("missing stroke width"));
        }
        Ok(Profile::Path(first, steps, None))
    }
    pub(super) fn pattern(&mut self) -> R<Transform> {
        self.arg("at")?;
        self.placements()
    }
    pub(super) fn placements(&mut self) -> R<Transform> {
        self.skip();
        let mark = self.snapshot();
        if let Some(choice) = self.try_parse(|r| {
            r.expect("[")?;
            r.skip();
            if !r.rest.starts_with('[') {
                return Err(r.error("expected literal placement alternatives"));
            }
            let mut choices = vec![r.positions_item()?];
            while r.take(",") {
                if choices.len() >= 128 {
                    return Err(r.error("pattern choice limit"));
                }
                choices.push(r.positions_item()?);
            }
            r.expect("]")?;
            r.expect("[")?;
            let index = r.expr()?;
            r.expect("]")?;
            Ok(Transform::LiteralChoice(choices, index))
        }) {
            return Ok(choice);
        }
        if self.take("[") {
            self.skip();
            if !self.rest.starts_with('[') {
                let ahead = self.snapshot();
                // An indexed point such as spots[1] starts a coordinate
                // list. Bare array names may instead form a choice of lists.
                let point = self.ident().is_ok_and(|id| {
                    self.take("[") || (self.formulas.contains_key(id) && self.take("("))
                });
                self.restore(ahead);
                if point {
                    self.restore(mark);
                    return self.positions_item();
                }
                let mut choices = vec![];
                loop {
                    choices.push(self.positions_item()?);
                    if choices.len() > 128 {
                        return Err(self.error("pattern choice limit"));
                    }
                    if !self.take(",") {
                        break;
                    }
                }
                self.expect("]")?;
                if self.take("[") {
                    let index = self.expr()?;
                    self.expect("]")?;
                    return Ok(Transform::Choice(choices, index));
                }
            }
        }
        self.restore(mark);
        self.positions_item()
    }
    fn positions_item(&mut self) -> R<Transform> {
        self.skip();
        if self.rest.starts_with('[') {
            if let Some(p) = self.try_parse(|r| r.points()) {
                return Ok(Transform::Repeat(p));
            }
            self.expect("[")?;
            let mut pts = vec![*self.triple()?];
            while self.take(",") {
                pts.push(*self.triple()?);
            }
            self.expect("]")?;
            return Ok(Transform::World(pts));
        }
        let start = self.offset();
        let k = self.ident()?;
        if self.take(".") {
            let member = self.ident()?;
            self.qualified_placement_members
                .push((k.to_owned(), member.to_owned()));
            return Ok(Transform::QualifiedPoints(format!("{k}.{member}"), start));
        }
        if !self.take("(") {
            return Ok(Transform::Named(k.into()));
        }
        let pattern = match k {
            "mirrored" => {
                self.skip();
                let points = if self.rest.starts_with('[') {
                    Transform::Repeat(self.points()?)
                } else {
                    Transform::Named(self.ident()?.into())
                };
                self.arg("across")?;
                let axis = self.ident()?;
                if !matches!(axis, "x" | "y" | "both") {
                    return Err(self.error("invalid mirror axis"));
                }
                Transform::Mirrored(Box::new(points), axis.into())
            }
            "plot" => {
                let var = self.ident()?.into();
                self.arg("from")?;
                let a = self.expr()?;
                self.arg("to")?;
                let b = self.expr()?;
                self.arg("count")?;
                let n = self.expr()?;
                self.arg("at")?;
                Transform::Plot(var, Box::new([a, b, n]), self.coord()?)
            }
            "row" => {
                self.expect("from")?;
                self.expect(":")?;
                let a = self.coord()?;
                self.arg("to")?;
                let b = self.coord()?;
                self.arg("count")?;
                Transform::Row(a, b, self.expr()?)
            }
            "grid" => {
                let (mut center, mut count, mut step) = (None, None, None);
                loop {
                    self.skip();
                    let key_start = self.offset();
                    let key = self.ident()?;
                    self.expect(":")?;
                    match key {
                        "center" if center.is_none() => center = Some(self.coord()?),
                        "count" if count.is_none() => count = Some(self.coord()?),
                        "step" if step.is_none() => step = Some(self.coord()?),
                        _ => {
                            return Err(
                                self.error_at(key_start, "unknown or duplicate grid option")
                            );
                        }
                    }
                    if !self.take(",") {
                        break;
                    }
                }
                let center = center.ok_or_else(|| self.error("missing grid center"))?;
                let count = count.ok_or_else(|| self.error("missing grid count"))?;
                let step = step.ok_or_else(|| self.error("missing grid step"))?;
                Transform::Grid(center, count, step)
            }
            "ring" => {
                let c = if self.take("center") {
                    self.expect(":")?;
                    let c = self.coord()?;
                    self.arg("d")?;
                    c
                } else {
                    let offset = self.offset();
                    self.expect("d")?;
                    self.expect(":")?;
                    Box::new([0., 0.].map(|n| Expr {
                        span: offset..offset,
                        kind: ExprKind::Number(n),
                    }))
                };
                let d = self.expr()?;
                self.arg("count")?;
                let n = self.expr()?;
                let mut start = None;
                let mut step = None;
                while self.take(",") {
                    let key = self.ident()?;
                    self.expect(":")?;
                    match key {
                        "start" if start.is_none() => start = Some(self.expr()?),
                        "step" if step.is_none() => step = Some(self.expr()?),
                        _ => return Err(self.error("unknown or duplicate ring option")),
                    }
                }
                Transform::Ring(c, d, n, start, step)
            }
            _ => return Err(self.error("unsupported pattern").with_unsupported_body()),
        };
        self.expect(")")?;
        Ok(pattern)
    }
    pub(super) fn shape(&mut self, depth: usize, prec: u8) -> R<Profile> {
        if depth > 32 {
            return Err(self.error("profile depth exceeded"));
        }
        let mut lhs = if self.take("(") {
            let p = self.shape(depth + 1, 0)?;
            self.expect(")")?;
            p
        } else {
            let kind = self.ident()?;
            if !self.take("(") {
                Profile::Reference(kind.into())
            } else {
                self.in_context(format!("{kind}(...)"), |r| r.shape_call(kind, depth))?
            }
        };
        for _ in 0..128 {
            let (op, p) = if prec < 2 && self.take("&") {
                (Op::Multiply, 2)
            } else if prec < 2 && self.take("*") {
                self.require_experimental()?;
                (Op::Multiply, 2)
            } else if prec < 1 && self.take("+") {
                (Op::Add, 1)
            } else if prec < 1 && self.take("-") {
                (Op::Subtract, 1)
            } else {
                return Ok(lhs);
            };
            lhs = Profile::Combine(Box::new(lhs), op, Box::new(self.shape(depth + 1, p)?));
        }
        Err(self.error("too many profile operators"))
    }
    fn shape_call(&mut self, kind: &str, depth: usize) -> R<Profile> {
        let p = match kind {
            "text" => {
                let value = self.string()?;
                self.arg("height")?;
                let height = self.expr()?;
                self.arg("font")?;
                let font = self.ident()?.to_owned();
                self.arg("at")?;
                let at = self.coord()?;
                let align = if self.take(",") {
                    self.expect("align")?;
                    self.expect(":")?;
                    self.skip();
                    let value_start = self.offset();
                    match self.ident()? {
                        "left" => TextAlign::Left,
                        "center" => TextAlign::Center,
                        "right" => TextAlign::Right,
                        _ => return Err(self.error_at(value_start, "invalid text alignment")),
                    }
                } else {
                    TextAlign::Left
                };
                Profile::Text {
                    value,
                    height,
                    font,
                    at,
                    align,
                }
            }
            "gear" => {
                let teeth = self.expr()?;
                self.arg("module")?;
                let module = self.expr()?;
                let (mut backlash, mut turn, mut pressure) = (None, None, None);
                let (mut shift, mut cone) = (None, None);
                let (mut arcs, mut inside) = (None, None);
                let mut first_unsupported = None;
                while self.take(",") {
                    self.skip();
                    let opt_start = self.snapshot();
                    let k = self.ident()?;
                    self.expect(":")?;
                    match k {
                        "pressure_angle" if pressure.is_none() => pressure = Some(self.expr()?),
                        "backlash" if backlash.is_none() => backlash = Some(self.expr()?),
                        "turn" if turn.is_none() => turn = Some(self.expr()?),
                        "shift" if shift.is_none() => shift = Some(self.expr()?),
                        "cone" if cone.is_none() => cone = Some(self.expr()?),
                        "arcs" if arcs.is_none() => {
                            let val = self.take("true");
                            if !val {
                                self.expect("false")?;
                            }
                            first_unsupported.get_or_insert(opt_start);
                            arcs = Some(val);
                        }
                        "inside" if inside.is_none() => {
                            let val = self.take("true");
                            if !val {
                                self.expect("false")?;
                            }
                            first_unsupported.get_or_insert(opt_start);
                            inside = Some(val);
                        }
                        _ => return Err(self.error("invalid gear option")),
                    }
                }
                if let Some(pos) = first_unsupported {
                    self.restore(pos);
                    let msg = match (arcs, inside) {
                        (Some(true), Some(true)) | (Some(false), Some(false)) => {
                            "unsupported internal gear arcs convention"
                        }
                        (Some(true), Some(false)) | (Some(_), None) => {
                            "unsupported gear arcs convention"
                        }
                        (Some(false), Some(true)) | (None, Some(_)) => {
                            "unsupported internal gear option"
                        }
                        (None, None) => unreachable!(),
                    };
                    return Err(self.error(msg).with_unsupported_body());
                }
                Profile::Gear(Box::new(GearSpec {
                    teeth,
                    module,
                    backlash,
                    pressure,
                    turn,
                    shift,
                    cone,
                }))
            }
            "import" => {
                let file = self.string()?;
                let (mut width, mut height, mut at, mut turn) = (None, None, None, None);
                while self.take(",") {
                    let key = self.ident()?;
                    self.expect(":")?;
                    match key {
                        "width" if width.is_none() => width = Some(self.expr()?),
                        "height" if height.is_none() => height = Some(self.expr()?),
                        "at" if at.is_none() => at = Some(self.coord()?),
                        "turn" if turn.is_none() => turn = Some(self.expr()?),
                        _ => {
                            return Err(
                                self.error(&format!("invalid or duplicate import option {key}"))
                            );
                        }
                    }
                }
                Profile::Import {
                    file,
                    width,
                    height,
                    at,
                    turn,
                }
            }
            "outline" => Profile::Outline,
            "rect" => {
                let w = self.expr()?;
                self.expect(",")?;
                Profile::Rect(w, self.expr()?, self.options2d(true, true)?)
            }
            "ellipse" => {
                let w = self.expr()?;
                self.expect(",")?;
                Profile::Ellipse(w, self.expr()?, self.options2d(false, false)?.center)
            }
            "circle" => {
                let radius = self.take("r");
                if !radius {
                    self.expect("d")?;
                }
                self.expect(":")?;
                Profile::Circle(self.expr()?, radius, self.options2d(false, false)?)
            }
            "ngon" => {
                let n = self.expr()?;
                self.arg("across")?;
                Profile::Ngon(n, self.expr()?, self.options2d(true, true)?)
            }
            "polygon"
                if {
                    self.skip();
                    !self.rest.starts_with('[')
                } =>
            {
                Profile::BoundPolygon(Box::new(self.placements()?), self.options2d(true, true)?)
            }
            "polygon" => {
                self.expect("[")?;
                let mut v = vec![];
                loop {
                    let start = self.rest;
                    if let Ok(id) = self.ident()
                        && self.take("(")
                    {
                        let mut args = vec![self.expr()?];
                        while self.take(",") {
                            args.push(self.expr()?);
                        }
                        self.expect(")")?;
                        v.push(Vertex::Call(id.into(), args));
                    } else {
                        self.rest = start;
                        v.push(Vertex::Direct(self.coord()?))
                    }
                    if !self.take(",") {
                        break;
                    }
                }
                self.expect("]")?;
                Profile::Polygon(v, self.options2d(true, true)?)
            }
            "offset" => {
                let child = self.shape(depth + 1, 0)?;
                self.expect(",")?;
                Profile::Offset(Box::new(child), self.expr()?)
            }
            "round" => {
                let child = self.shape(depth + 1, 0)?;
                self.expect(",")?;
                Profile::Round(Box::new(child), self.expr()?)
            }
            "spline" => Profile::SplineRegion(Box::new(self.spline_samples()?)),
            "path" | "stroke" => self.path2d(kind == "stroke")?,
            "slot" => {
                self.expect("from")?;
                self.expect(":")?;
                let a = self.coord()?;
                self.arg("to")?;
                let b = self.coord()?;
                self.arg("width")?;
                let w = self.expr()?;
                let end = if self.take(",") {
                    self.expect("end_width")?;
                    self.expect(":")?;
                    Some(self.expr()?)
                } else {
                    None
                };
                Profile::Slot(a, b, w, end)
            }
            "move" | "turn" | "rotate" | "mirror" | "repeat" | "spin" => {
                let p = self.shape(depth + 1, 0)?;
                let t = match kind {
                    "move" => {
                        self.expect(",")?;
                        self.skip();
                        if !self.rest.starts_with('[') {
                            self.expect("by")?;
                            self.expect(":")?;
                        }
                        Transform::Move(self.coord()?)
                    }
                    "turn" | "rotate" => {
                        self.expect(",")?;
                        Transform::Turn(self.expr()?)
                    }
                    "mirror" => {
                        self.arg("across")?;
                        let x = self.take("x");
                        if !x {
                            self.expect("y")?;
                        }
                        Transform::Mirror(x)
                    }
                    "spin" => {
                        self.arg("count")?;
                        let n = self.expr()?;
                        let step = if self.take(",") {
                            self.expect("step")?;
                            self.expect(":")?;
                            Some(self.expr()?)
                        } else {
                            None
                        };
                        Transform::Spin(n, step)
                    }
                    _ => {
                        self.arg("at")?;
                        let mark = self.snapshot();
                        if self.take("spread") && self.take("(") {
                            let field = Box::new(self.shape(depth + 1, 0)?);
                            let (mut step, mut margin, mut stagger, mut center) =
                                (None, None, None, None);
                            while self.take(",") {
                                let key = self.ident()?;
                                self.expect(":")?;
                                match key {
                                    "step" if step.is_none() => step = Some(self.expr()?),
                                    "margin" if margin.is_none() => margin = Some(self.expr()?),
                                    "stagger" if stagger.is_none() => {
                                        let val = self.take("true");
                                        if !val {
                                            self.expect("false")?;
                                        }
                                        stagger = Some(val);
                                    }
                                    "center" if center.is_none() => center = Some(self.coord()?),
                                    "jitter" => {
                                        return Err(self
                                            .error("unsupported spread option jitter")
                                            .with_unsupported_body());
                                    }
                                    _ => {
                                        return Err(self.error(&format!(
                                            "invalid or duplicate spread option {key}"
                                        )));
                                    }
                                }
                            }
                            self.expect(")")?;
                            let step = step.ok_or_else(|| self.error("spread requires step"))?;
                            Transform::Spread {
                                field,
                                step,
                                margin,
                                stagger: stagger.unwrap_or(false),
                                center,
                            }
                        } else {
                            self.restore(mark);
                            self.placements()?
                        }
                    }
                };
                Profile::Transform(Box::new(p), Box::new(t))
            }
            _ if self.formulas.contains_key(kind) => {
                let mut args = vec![];
                for i in 0..self.formulas[kind] {
                    if i > 0 {
                        self.expect(",")?;
                    }
                    args.push(self.expr()?);
                }
                Profile::Formula(kind.into(), args)
            }
            _ => {
                return Err(self
                    .error(&format!("unsupported profile {kind}"))
                    .with_unsupported_body());
            }
        };
        self.expect(")")?;
        Ok(p)
    }
}
