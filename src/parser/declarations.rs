//! Part-level declarations.
use super::Reader;
use crate::{Result, ast::*, ir::*};

impl Reader<'_> {
    fn set<T>(&self, slot: &mut Option<T>, value: T) -> Result<()> {
        if slot.is_some() {
            return Err(self.error("duplicate property"));
        }
        *slot = Some(value);
        Ok(())
    }
    fn positive(&mut self) -> Result<f64> {
        let n = self.number()?;
        if n <= 0. {
            return Err(self.error("expected positive value"));
        }
        Ok(n)
    }
    fn material(&mut self) -> Result<Material> {
        let mut m = Material {
            name: self.string()?,
            ..Default::default()
        };
        if self.take("(") {
            loop {
                let key = self.ident()?;
                self.expect(":")?;
                let value = self.positive()?;
                match key {
                    "density" => {
                        let value = if self.take("kg/m3") {
                            value / 1e6
                        } else if self.take("g/cm3") {
                            value / 1e3
                        } else {
                            self.expect("g/mm3")?;
                            value
                        };
                        self.set(&mut m.density_g_mm3, value)?;
                    }
                    "modulus" => {
                        let value = if self.take("GPa") {
                            value * 1000.
                        } else {
                            self.expect("MPa")?;
                            value
                        };
                        if !value.is_finite() {
                            return Err(self.error("modulus overflow"));
                        }
                        self.set(&mut m.modulus_mpa, value)?;
                    }
                    "yield" => {
                        self.expect("MPa")?;
                        self.set(&mut m.yield_mpa, value)?;
                    }
                    "ultimate" => {
                        self.expect("MPa")?;
                        self.set(&mut m.ultimate_mpa, value)?;
                    }
                    _ => return Err(self.error("unsupported material property")),
                }
                if !self.take(",") {
                    break;
                }
            }
            self.expect(")")?;
        }
        Ok(m)
    }
    fn rgb(&mut self) -> Result<String> {
        let color = self.string()?;
        if color.len() != 7
            || !color.starts_with('#')
            || !color[1..].bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err(self.error("expected #RRGGBB"));
        }
        Ok(color)
    }
    fn route(&mut self) -> Result<Route> {
        self.expect("by")?;
        let mut route = Route::default();
        loop {
            self.skip();
            let name = if self.rest.starts_with('"') {
                self.string()?
            } else {
                self.ident()?.into()
            };
            let mut step = Process {
                name,
                ..Default::default()
            };
            if self.take("(") {
                loop {
                    let k = self.ident()?;
                    self.expect(":")?;
                    match k {
                        "walls" => {
                            let n = self.positive()?;
                            if n.fract() != 0. || n > u32::MAX as f64 {
                                return Err(self.error("invalid wall count"));
                            }
                            self.set(&mut step.walls, n as u32)?;
                        }
                        "layer" => {
                            let mut n = self.positive()?;
                            if self.take_unit("mm") {
                                // already in mm
                            } else if self.take_inch_unit() {
                                n *= 25.4;
                                if !n.is_finite() {
                                    return Err(self.error("inch length overflow"));
                                }
                            } else {
                                let trimmed = self.rest.trim_start_matches([' ', '\t']);
                                if trimmed.starts_with(|c: char| c.is_ascii_alphabetic()) {
                                    let len = trimmed
                                        .find(|c: char| !super::ident_char(c))
                                        .unwrap_or(trimmed.len());
                                    let after = trimmed[len..].trim_start_matches([' ', '\t']);
                                    if !after.starts_with(':') {
                                        return Err(self.error("unsupported layer height unit"));
                                    }
                                }
                            }
                            self.set(&mut step.layer_mm, n)?;
                        }
                        "infill" => {
                            let n = self.number()?;
                            let _ = self.take("%");
                            if !(0. ..=100.).contains(&n) {
                                return Err(self.error("invalid infill percentage"));
                            }
                            self.set(&mut step.infill_percent, n)?;
                        }
                        "multicolor" | "supports" | "in_place" => {
                            let value = self.take("true");
                            if !value {
                                self.expect("false")?;
                            }
                            let slot = match k {
                                "supports" => &mut step.supports,
                                "multicolor" => &mut step.multicolor,
                                _ => &mut step.in_place,
                            };
                            self.set(slot, value)?;
                        }
                        "piece" => {
                            let value = self.string()?;
                            self.set(&mut step.piece, value)?;
                        }
                        "process" => {
                            let value = self.string()?;
                            self.set(&mut step.process, value)?
                        }
                        _ => return Err(self.error("unsupported process property")),
                    }
                    if !self.take(",") {
                        break;
                    }
                }
                self.expect(")")?;
            }
            if step.name == "cut" && self.take("from") {
                step.stock = Some(self.ident()?.into());
            }
            route.steps.push(step);
            if !self.take("then") {
                break;
            }
        }
        if self.take("as") {
            route.label = Some(self.string()?);
        }
        while self.take(",") {
            if self.take("material") {
                {
                    let value = self.material()?;
                    self.set(&mut route.material, value)?
                };
            } else if self.take("sheet") {
                let mut value = self.positive()?;
                if self.take_inch_unit() {
                    value *= 25.4;
                } else if self.take_unit("mm") {
                    // millimetres
                } else if self.take_unit("cm") {
                    value *= 10.;
                } else if self.take_unit("m") {
                    value *= 1000.;
                } else {
                    return Err(self.error("expected sheet thickness length unit"));
                }
                if !value.is_finite() {
                    return Err(self.error("sheet thickness overflow"));
                }
                self.set(&mut route.sheet_thickness_mm, value)?;
            } else if self.take("planned") {
                self.expect("material")?;
                let value = self.material()?;
                self.set(&mut route.planned_material, value)?;
            } else if self.take("color") {
                let value = self.rgb()?;
                self.set(&mut route.color, value)?;
            } else {
                self.expect("warning")?;
                {
                    let value = self.string()?;
                    self.set(&mut route.warning, value)?
                };
            }
        }
        if self.take("as") {
            let label = self.string()?;
            self.set(&mut route.label, label)?;
        }
        Ok(route)
    }
    /// Literal mass remains available directly in parsed metadata. Calculated
    /// mass is retained as a source-ordered expression for evaluation.
    pub(super) fn mass_expression(&mut self, metadata: &mut Metadata) -> Result<Option<Expr>> {
        self.mass_units = true;
        let result = self.expr();
        self.mass_units = false;
        let value = result?;
        let grams = match value.kind {
            ExprKind::Quantity(n, Unit::Gram) => n,
            ExprKind::Quantity(n, Unit::Kilogram) => n * 1000.,
            ExprKind::Number(_) | ExprKind::Quantity(_, _) => {
                return Err(self.error_at(value.span.start, "expected mass in g or kg"));
            }
            _ => return Ok(Some(value)),
        };
        if grams <= 0. {
            return Err(self.error_at(value.span.start, "expected positive value"));
        }
        if !grams.is_finite() {
            return Err(self.error_at(value.span.start, "mass overflow"));
        }
        self.set(&mut metadata.mass_g, grams)?;
        Ok(None)
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) fn metadata(
        &mut self,
        m: &mut Metadata,
        points: &mut std::collections::BTreeMap<(usize, usize), [Expr; 3]>,
        color_side_spans: &mut std::collections::BTreeMap<(usize, usize), usize>,
        com: &mut Option<Box<[Expr; 3]>>,
        warning_spans: &mut Vec<usize>,
        procurement_span: &mut Option<usize>,
        stmt_start: usize,
    ) -> Result<bool> {
        if self.take("material") {
            {
                let value = self.material()?;
                self.set(&mut m.material, value)?
            };
        } else if self.take("planned") {
            self.expect("material")?;
            let value = self.material()?;
            self.set(&mut m.planned_material, value)?;
        } else if self.take("com") {
            let values = self.triple()?;
            self.set(com, values)?;
        } else if self.take("color") {
            self.skip();
            let mut targets = Vec::new();
            if !self.rest.starts_with('"') {
                loop {
                    self.skip();
                    let target_start = self.byte_offset();
                    let mut key = self.ident()?.to_owned();
                    if self.take(".") {
                        key.push('.');
                        let role = self.ident()?;
                        key.push_str(role);
                        if self.take(".") {
                            self.expect("sides")?;
                            key.push_str(".sides");
                            color_side_spans
                                .insert((m.targeted_colors.len(), targets.len()), target_start);
                        } else if matches!(role, "side" | "wall") && self.take("(") {
                            let first = self.ident()?;
                            key.push('(');
                            key.push_str(first);
                            let member = if self.take(".") {
                                let member = self.ident()?;
                                key.push('.');
                                key.push_str(member);
                                member
                            } else {
                                first
                            };
                            if !matches!(member, "edge" | "seg") {
                                return Err(
                                    self.error("expected indexed polygon edge or path segment")
                                );
                            }
                            self.expect("[")?;
                            self.skip();
                            let digits = self.rest.bytes().take_while(u8::is_ascii_digit).count();
                            let (literal, rest) = self.rest.split_at(digits);
                            let index = literal
                                .parse::<usize>()
                                .ok()
                                .filter(|&n| n <= 1023)
                                .ok_or_else(|| self.error("invalid side index"))?;
                            self.rest = rest;
                            self.expect("]")?;
                            self.expect(")")?;
                            if role == "wall" {
                                key.push_str(&format!("[{literal}])"));
                            } else {
                                key.push_str(&format!("[{index}])"));
                            }
                            color_side_spans
                                .insert((m.targeted_colors.len(), targets.len()), target_start);
                        } else if role == "near" && self.take("(") {
                            let point = self.color_near_point()?;
                            self.expect(")")?;
                            points.insert((m.targeted_colors.len(), targets.len()), *point);
                        }
                    }
                    targets.push(key);
                    if !self.take("+") {
                        break;
                    }
                }
            }
            let color = self.rgb()?;
            if targets.is_empty() {
                self.set(&mut m.color, color)?;
            } else {
                m.targeted_colors.push((targets, color));
            }
        } else if self.take("designation") {
            {
                let value = self.string()?;
                self.set(&mut m.designation, value)?
            };
        } else if self.take_declaration("warning") {
            let value = self.string()?;
            m.warnings.push(value);
            warning_spans.push(stmt_start);
        } else if self.take("bought") {
            let v3 = self.version == crate::LanguageVersion::V3;
            if m.bought
                || m.alternative_bought
                || (!m.routes.is_empty() && (!v3 || m.routes.len() != 1))
            {
                return Err(self.error_at(stmt_start, "conflicting procurement declarations"));
            }
            m.bought = true;
            m.bought_stock = !m.routes.is_empty();
            self.skip();
            if v3 && self.rest.starts_with('"') {
                if m.bought_stock {
                    return Err(self.error("procurement note on bought stock is unsupported"));
                }
                m.procurement_note = Some(self.string()?);
            }
            *procurement_span = Some(stmt_start);
        } else {
            let alternative = self.take("or");
            if !alternative && !self.take("made") {
                return Ok(false);
            }
            if !alternative && self.version == crate::LanguageVersion::V3 && self.take("bought") {
                if m.bought || m.alternative_bought || !m.routes.is_empty() {
                    return Err(self.error_at(stmt_start, "conflicting procurement declarations"));
                }
                m.bought = true;
                *procurement_span = Some(stmt_start);
                return Ok(true);
            }
            if alternative && self.take("bought") {
                if m.bought || m.alternative_bought || m.routes.is_empty() {
                    return Err(self.error_at(stmt_start, "invalid procurement alternative"));
                }
                m.alternative_bought = true;
                *procurement_span = Some(stmt_start);
                return Ok(true);
            }
            if alternative {
                self.expect("made")?;
            }
            if alternative != (m.bought || !m.routes.is_empty()) {
                return Err(
                    self.error("expected one primary manufacturing route before alternatives")
                );
            }
            let route = self.route()?;
            if route.sheet_thickness_mm.is_some() && procurement_span.is_none() {
                *procurement_span = Some(stmt_start);
            }
            m.routes.push(route);
        }
        Ok(true)
    }
    pub(super) fn vector(&mut self) -> Result<Vec<Expr>> {
        self.expect("[")?;
        let a = self.expr()?;
        self.expect(",")?;
        let mut entries = vec![a, self.expr()?];
        if self.take(",") {
            entries.push(self.expr()?);
        }
        self.expect("]")?;
        Ok(entries)
    }
    pub(super) fn unindexed_triple(&mut self) -> Result<Box<[Expr; 3]>> {
        let point = self.triple()?;
        self.skip();
        if self.rest.starts_with('[') {
            return Err(self.error("expected unindexed triple"));
        }
        Ok(point)
    }
    pub(super) fn point_formula_components<const N: usize>(
        &mut self,
        name: &str,
        start: usize,
        axes: [&str; N],
    ) -> Result<Box<[Expr; N]>> {
        let mut args = vec![];
        if !self.take(")") {
            loop {
                args.push(self.expr()?);
                if !self.take(",") {
                    break;
                }
            }
            self.expect(")")?;
        }
        let args = std::sync::Arc::new(args);
        Ok(Box::new(axes.map(|axis| Expr {
            span: start..self.offset(),
            kind: ExprKind::PointComponent(format!("{name}.{axis}"), args.clone()),
        })))
    }
    /// A color witness may select an ordered list of three-coordinate rows.
    /// Retain ordinary triple parsing for the existing literal/name forms.
    fn color_near_point(&mut self) -> Result<Box<[Expr; 3]>> {
        if let Some(point) = self.try_parse(|r| {
            let expr = r.expr()?;
            let ExprKind::Select(rows, index) = expr.kind else {
                return Err(r.error("expected indexed color points"));
            };
            let mut axes: [Vec<Expr>; 3] = std::array::from_fn(|_| Vec::new());
            for row in rows {
                let components = match row.kind {
                    ExprKind::Reference(name) if !name.contains('.') => {
                        [0, 1, 2].map(|axis| Expr {
                            span: row.span.clone(),
                            kind: ExprKind::TripleComponent(name.clone(), axis),
                        })
                    }
                    ExprKind::Triple(components) => *components,
                    _ => {
                        return Err(
                            r.error_at(row.span.start, "expected three-coordinate color point")
                        );
                    }
                };
                for (axis, component) in axes.iter_mut().zip(components) {
                    axis.push(component);
                }
            }
            Ok(Box::new(axes.map(|values| Expr {
                span: expr.span.clone(),
                kind: ExprKind::Select(values, index.clone()),
            })))
        }) {
            return Ok(point);
        }
        self.triple()
    }
    pub(super) fn triple(&mut self) -> Result<Box<[Expr; 3]>> {
        self.skip();
        if !self.rest.starts_with('[') {
            let start = self.offset();
            let id = self.ident()?;
            if self.world_formulas.contains(id) && self.take("(") {
                return self.point_formula_components(id, start, ["x", "y", "z"]);
            }
            return Ok(Box::new(["x", "y", "z"].map(|axis| Expr {
                span: start..self.offset(),
                kind: ExprKind::Reference(format!("{id}.{axis}")),
            })));
        }
        self.vector()?
            .try_into()
            .map(Box::new)
            .map_err(|_| self.error("expected three coordinates"))
    }
    pub(crate) fn explicit_place(&mut self) -> Result<Placement> {
        self.expect(":")?;
        let origin = self.triple()?;
        self.skip();
        if self.rest.starts_with(')') {
            let span = self.offset()..self.offset();
            let direction = |xyz: [f64; 3]| {
                Box::new(xyz.map(|component| Expr {
                    span: span.clone(),
                    kind: ExprKind::Number(component),
                }))
            };
            return Ok(Placement::Explicit {
                origin,
                z: direction([0., 0., 1.]),
                x: Some(direction([1., 0., 0.])),
            });
        }
        for token in [",", "z", ":"] {
            self.expect(token)?;
        }
        let z = self.triple()?;
        let x = if self.take(",") {
            self.expect("x")?;
            self.expect(":")?;
            Some(self.triple()?)
        } else {
            None
        };
        Ok(Placement::Explicit { origin, z, x })
    }
    pub(crate) fn frame(&mut self) -> Result<FrameDecl> {
        let name = self.ident()?.into();
        self.expect("=")?;
        let definition = if self.take("track") {
            self.expect("(")?;
            Placement::Track(self.ident()?.into())
        } else if self.take("spin") {
            for t in ["(", "place", "(", "origin"] {
                self.expect(t)?;
            }
            let seed = Box::new(self.explicit_place()?);
            for t in [")", ",", "count", ":"] {
                self.expect(t)?;
            }
            let count = self.expr()?;
            self.expect(",")?;
            let mut step = if self.take("step") {
                self.expect(":")?;
                let step = self.expr()?;
                self.expect(",")?;
                Some(Box::new(step))
            } else {
                None
            };
            self.expect("about")?;
            self.expect(":")?;
            let axis = match self.ident()? {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                _ => return Err(self.error("expected spin axis")),
            };
            if step.is_none() && self.take(",") {
                self.expect("step")?;
                self.expect(":")?;
                step = Some(Box::new(self.expr()?));
            }
            Placement::Spin {
                seed,
                count,
                axis,
                step,
            }
        } else if self.take("axis") {
            self.expect("(")?;
            let mut holes = vec![self.ident()?.to_owned()];
            while self.take("+") {
                let name = self.ident()?.to_owned();
                if holes.contains(&name) {
                    return Err(self.error("duplicate hole in combined axis"));
                }
                holes.push(name);
            }
            for token in [",", "at", ":"] {
                self.expect(token)?;
            }
            let feature = self.ident()?.to_owned();
            let counterbore_index = if self.take("[") {
                self.skip();
                let digits = self.rest.bytes().take_while(u8::is_ascii_digit).count();
                let (literal, rest) = self.rest.split_at(digits);
                let index = literal
                    .parse::<usize>()
                    .ok()
                    .ok_or_else(|| self.error("invalid counterbore floor index"))?;
                self.rest = rest;
                self.expect("]")?;
                Some(index)
            } else {
                None
            };
            self.expect(".")?;
            let mut role = self.ident()?.to_owned();
            if role == "side" && self.take("(") {
                role = self.qualified_original_edge(&feature)?;
            }
            if counterbore_index.is_some() && role != "counterbore_floor" {
                return Err(self.error("indexed axis support requires counterbore_floor"));
            }
            let near = if role == "near" || self.take(".") {
                if role != "near" {
                    if role == "counterbore_floor" {
                        return Err(self.error("counterbore floor axis does not take a witness"));
                    }
                    self.expect("near")?;
                }
                self.expect("(")?;
                let point = self.triple()?;
                self.expect(")")?;
                Some(point)
            } else {
                None
            };
            let support = FaceRef { feature, role };
            if holes.len() == 1 {
                Placement::Axis {
                    hole: holes.pop().unwrap(),
                    support,
                    counterbore_index,
                    near,
                    x: if self.take(",") {
                        self.expect("x")?;
                        self.expect(":")?;
                        Some(self.triple()?)
                    } else {
                        None
                    },
                }
            } else {
                if counterbore_index.is_some()
                    || near.is_some()
                    || !matches!(support.role.as_str(), "top" | "bottom" | "start" | "end")
                {
                    return Err(self.error("combined axis requires a common direct planar cap"));
                }
                Placement::AxisUnion { holes, support }
            }
        } else {
            self.expect("place")?;
            self.expect("(")?;
            if self.take("origin") {
                self.explicit_place()?
            } else {
                let mut support = self.face_ref()?;
                if support.role == "side" && self.take("(") {
                    support.role = self.qualified_original_edge(&support.feature)?;
                }
                let near = if support.role == "near" {
                    self.expect("(")?;
                    let pt = self.triple()?;
                    self.expect(")")?;
                    Some(pt)
                } else if self.take(".") {
                    self.expect("near")?;
                    self.expect("(")?;
                    let pt = self.triple()?;
                    self.expect(")")?;
                    Some(pt)
                } else {
                    None
                };
                for token in [",", "at", ":"] {
                    self.expect(token)?;
                }
                // A complete explicit list of world coordinates denotes multiple
                // frames, which this declaration evaluator cannot yet represent.
                let start = self.byte_offset();
                if self
                    .try_parse(|r| {
                        r.expect("[")?;
                        r.skip();
                        if !r.rest.starts_with('[') {
                            return Err(r.error("expected frame array"));
                        }
                        r.unindexed_triple()?;
                        while r.take(",") {
                            r.skip();
                            if !r.rest.starts_with('[') {
                                return Err(r.error("expected frame array coordinate"));
                            }
                            r.unindexed_triple()?;
                        }
                        r.expect("]")?;
                        if r.take(",") {
                            r.expect("x")?;
                            r.expect(":")?;
                            r.triple()?;
                        }
                        r.expect(")")?;
                        Ok(())
                    })
                    .is_some()
                {
                    return Err(self
                        .error_at(start, "unsupported face frame array")
                        .with_unsupported_body());
                }
                self.skip();
                let at = if self.rest.starts_with('[') {
                    if let Some(points) = self.try_parse(|r| {
                        r.expect("[")?;
                        let mut points = Vec::new();
                        loop {
                            r.skip();
                            if !r.rest.starts_with('[') {
                                return Err(r.error("expected planar point collection"));
                            }
                            points.push(r.coord()?);
                            if !r.take(",") {
                                break;
                            }
                        }
                        r.expect("]")?;
                        r.skip();
                        if !r.rest.starts_with([',', ')']) {
                            return Err(r.error("expected end of point collection"));
                        }
                        Ok(points)
                    }) {
                        FacePlacementPoints::Collection(Box::new(Transform::Repeat(points)))
                    } else {
                        FacePlacementPoints::Coordinates(self.vector()?)
                    }
                } else {
                    let pattern = self.placements()?;
                    if !matches!(
                        pattern,
                        Transform::Named(_) | Transform::Row(..) | Transform::Grid(..)
                    ) {
                        return Err(self.error_at(start, "expected planar point collection"));
                    }
                    FacePlacementPoints::Collection(Box::new(pattern))
                };
                Placement::Face {
                    support,
                    near,
                    at,
                    x: if self.take(",") {
                        self.expect("x")?;
                        self.expect(":")?;
                        Some(self.triple()?)
                    } else {
                        None
                    },
                }
            }
        };
        self.expect(")")?;
        Ok(FrameDecl { name, definition })
    }
}
