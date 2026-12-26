//! Part-level declarations. Numeric manufacturing properties are literals.
use super::Reader;
use crate::{ast::*, ir::*};

impl Reader<'_> {
    fn set<T>(&self, slot: &mut Option<T>, value: T) -> Result<(), String> {
        if slot.is_some() {
            return Err(self.error("duplicate property"));
        }
        *slot = Some(value);
        Ok(())
    }
    fn positive(&mut self) -> Result<f64, String> {
        let n = self.number()?;
        if n <= 0. {
            return Err(self.error("expected positive value"));
        }
        Ok(n)
    }
    fn material(&mut self) -> Result<Material, String> {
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
                        self.expect("MPa")?;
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
    fn rgb(&mut self) -> Result<String, String> {
        let color = self.string()?;
        if color.len() != 7
            || !color.starts_with('#')
            || !color[1..].bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err(self.error("expected #RRGGBB"));
        }
        Ok(color)
    }
    fn route(&mut self) -> Result<Route, String> {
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
                            let n = self.positive()?;
                            self.set(&mut step.layer_mm, n)?;
                        }
                        "infill" => {
                            let n = self.number()?;
                            if n > 100. {
                                return Err(self.error("invalid infill percentage"));
                            }
                            self.set(&mut step.infill_percent, n)?;
                        }
                        "multicolor" | "supports" => {
                            let value = self.take("true");
                            if !value {
                                self.expect("false")?;
                            }
                            self.set(
                                if k == "supports" {
                                    &mut step.supports
                                } else {
                                    &mut step.multicolor
                                },
                                value,
                            )?;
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
    pub(super) fn metadata(
        &mut self,
        m: &mut Metadata,
        points: &mut std::collections::BTreeMap<(usize, usize), [Expr; 3]>,
    ) -> Result<bool, String> {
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
            let mut p = [0.; 3];
            for (i, e) in values.iter().enumerate() {
                p[i] = crate::eval::Env::default().typed(e, crate::ir::ParameterType::Length)?;
            }
            self.set(&mut m.center_of_mass_mm, p)?;
        } else if self.take("mass") {
            let n = self.positive()?;
            let g = if self.take("kg") {
                n * 1000.
            } else {
                self.expect("g")?;
                n
            };
            if !g.is_finite() {
                return Err(self.error("mass overflow"));
            }
            self.set(&mut m.mass_g, g)?;
        } else if self.take("color") {
            self.skip();
            let mut targets = Vec::new();
            if !self.rest.starts_with('"') {
                loop {
                    let mut key = self.ident()?.to_owned();
                    if self.take(".") {
                        key.push('.');
                        let role = self.ident()?;
                        key.push_str(role);
                        if role == "near" && self.take("(") {
                            let point = self.triple()?;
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
        } else if self.take("bought") {
            if m.bought || !m.routes.is_empty() {
                return Err(self.error("conflicting procurement declarations"));
            }
            m.bought = true;
        } else {
            let alternative = self.take("or");
            if !alternative && !self.take("made") {
                return Ok(false);
            }
            if alternative && self.take("bought") {
                if m.bought || m.alternative_bought || m.routes.is_empty() {
                    return Err(self.error("invalid procurement alternative"));
                }
                m.alternative_bought = true;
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
            m.routes.push(self.route()?);
        }
        Ok(true)
    }
    fn vector(&mut self) -> Result<Vec<Expr>, String> {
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
    pub(super) fn triple(&mut self) -> Result<Box<[Expr; 3]>, String> {
        self.skip();
        if !self.rest.starts_with('[') {
            let start = self.offset();
            let id = self.ident()?;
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
    pub(super) fn explicit_place(&mut self) -> Result<Placement, String> {
        self.expect(":")?;
        let origin = self.triple()?;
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
    pub(super) fn frame(&mut self) -> Result<FrameDecl, String> {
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
            for t in [",", "about", ":"] {
                self.expect(t)?;
            }
            let axis = match self.ident()? {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                _ => return Err(self.error("expected spin axis")),
            };
            Placement::Spin { seed, count, axis }
        } else if self.take("axis") {
            self.expect("(")?;
            let hole = self.ident()?.into();
            for token in [",", "at", ":"] {
                self.expect(token)?;
            }
            Placement::Axis {
                hole,
                support: self.face_ref()?,
            }
        } else {
            self.expect("place")?;
            self.expect("(")?;
            if self.take("origin") {
                self.explicit_place()?
            } else {
                let support = self.face_ref()?;
                for token in [",", "at", ":"] {
                    self.expect(token)?;
                }
                Placement::Face {
                    support,
                    at: self.vector()?,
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
