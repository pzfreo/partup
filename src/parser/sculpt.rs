//! Sculpt, slab, and raised-brush grammar parsers.
use super::Reader;
use crate::{Result, ast::*};

impl Reader<'_> {
    pub(super) fn slab(&mut self, name: &str, placed: bool) -> Result<Slab> {
        let shape = self.shape(0, 0)?;
        self.expect(",")?;
        let thickness = self.expr()?;
        let mut plane = None;
        let mut radius = None;
        let mut turn = None;
        let mut at = None;
        let mut pair = None;
        let mut blend = None;
        while self.take(",") {
            let key = self.ident()?;
            self.expect(":")?;
            match key {
                "on" if plane.is_none() => {
                    plane = Some(match self.ident()? {
                        "xy" => crate::ir::Plane::Xy,
                        "yz" if !placed => crate::ir::Plane::Yz,
                        "xz" if !placed => crate::ir::Plane::Xz,
                        _ => {
                            return Err(self
                                .error("unsupported slab plane")
                                .with_unsupported_body());
                        }
                    });
                }
                "round" if radius.is_none() => radius = Some(self.expr()?),
                "turn" if !placed && turn.is_none() => turn = Some(self.triple()?),
                "at" if !placed && at.is_none() => at = Some(self.triple()?),
                "pair" if !placed && pair.is_none() => {
                    pair = Some(if self.take("true") {
                        true
                    } else {
                        self.expect("false")?;
                        false
                    });
                }
                "blend" if !placed && blend.is_none() => blend = Some(self.expr()?),
                _ => return Err(self.error("invalid or duplicate slab option")),
            }
        }
        let Some(plane) = plane else {
            return Err(self.error("missing slab plane"));
        };
        let radius = radius.unwrap_or_else(|| Expr {
            span: self.offset()..self.offset(),
            kind: ExprKind::Number(0.),
        });
        let outline = Sketch {
            name: name.to_owned(),
            profile_name: name.to_owned(),
            profiles: vec![(name.to_owned(), shape)],
            support: Support::Plane(plane),
            offset: None,
            support_witness: None,
            anchor: None,
        };
        Ok(Slab {
            outline,
            thickness,
            radius,
            turn,
            at,
            pair: pair.unwrap_or(false),
            blend,
        })
    }
    pub(super) fn placed_sculpt(&mut self, name: &str) -> Result<Sculpt> {
        for k in ["group", "(", "[", "slab", "("] {
            self.expect(k)?;
        }
        let Slab {
            outline,
            thickness,
            radius,
            ..
        } = self.slab(name, true)?;
        for k in [")", "]", ",", "at", ":"] {
            self.expect(k)?;
        }
        let origin = self.triple()?;
        for k in [")", ",", "ball", "("] {
            self.expect(k)?;
        }
        let center = self.triple()?;
        for k in [",", "d", ":"] {
            self.expect(k)?;
        }
        let diameters = self.triple()?;
        let blend = if self.take(",") {
            self.expect("blend")?;
            self.expect(":")?;
            Some(self.expr()?)
        } else {
            None
        };
        for k in [")", "]", ",", "blend", ":"] {
            self.expect(k)?;
        }
        let default_blend = self.expr()?;
        for k in [",", "detail", ":"] {
            self.expect(k)?;
        }
        let detail = self.expr()?;
        self.expect(")")?;
        Ok(Sculpt {
            outline,
            thickness,
            radius,
            origin,
            center,
            diameters,
            blend,
            default_blend,
            detail,
        })
    }
    pub(super) fn sculpt_list(&mut self, depth: usize) -> Result<Vec<SculptItem>> {
        if depth > 12 {
            return Err(self.error("sculpt nesting limit"));
        }
        let mut items = vec![];
        while !self.take("]") {
            items.push(self.sculpt_item(depth)?);
            if !self.take(",") {
                self.expect("]")?;
                break;
            }
        }
        if items.is_empty() {
            return Err(self.error("empty sculpt group"));
        }
        Ok(items)
    }
    fn sculpt_options(
        &mut self,
        mut origin: Option<&mut Option<Box<[Expr; 3]>>>,
        mut turn: Option<&mut Option<Box<[Expr; 3]>>>,
    ) -> Result<(bool, Option<Expr>)> {
        let mut pair = None;
        let mut blend = None;
        while self.take(",") {
            if pair.is_none() && self.take("pair") {
                self.expect(":")?;
                pair = Some(if self.take("true") {
                    true
                } else {
                    self.expect("false")?;
                    false
                });
            } else if blend.is_none() && self.take("blend") {
                self.expect(":")?;
                blend = Some(self.expr()?);
            } else if let Some(slot) = origin.as_mut()
                && self.take("at")
            {
                self.expect(":")?;
                **slot = Some(self.triple()?);
                origin = None;
            } else if let Some(slot) = turn.as_mut()
                && self.take("turn")
            {
                self.expect(":")?;
                **slot = Some(self.triple()?);
                turn = None;
            } else {
                return Err(self.error("invalid or duplicate sculpt option"));
            }
        }
        self.expect(")")?;
        Ok((pair.unwrap_or(false), blend))
    }
    fn sculpt_cut(&mut self) -> Result<SculptItem> {
        self.expect("(")?;
        if !self.take("[") {
            let item = self.sculpt_item(1)?;
            if !matches!(item, SculptItem::Shape(_) | SculptItem::Slab(_)) {
                return Err(self.error("expected a single ball, limb or slab cutter"));
            }
            let blend = if self.take(",") {
                self.expect("blend")?;
                self.expect(":")?;
                Some(self.expr()?)
            } else {
                None
            };
            self.expect(")")?;
            return Ok(SculptItem::SharpCut(Box::new(item), blend));
        }
        let mut tools = vec![];
        loop {
            for k in ["slab", "(", "rect", "("] {
                self.expect(k)?;
            }
            let width = self.expr()?;
            self.expect(",")?;
            let depth = self.expr()?;
            self.expect(")")?;
            self.expect(",")?;
            let height = self.expr()?;
            for k in [",", "on", ":", "xy", ",", "turn", ":"] {
                self.expect(k)?;
            }
            let turn = self.triple()?;
            for k in [",", "at", ":"] {
                self.expect(k)?;
            }
            let at = self.triple()?;
            let (pair, blend) = self.sculpt_options(None, None)?;
            if blend.is_some() {
                return Err(self.error("set blend on the sculpt cut"));
            }
            tools.push(SlabTool {
                size: [width, depth, height],
                turn,
                at,
                pair,
            });
            if !self.take(",") {
                break;
            }
        }
        for k in ["]", ",", "blend", ":"] {
            self.expect(k)?;
        }
        let blend = self.expr()?;
        self.expect(")")?;
        Ok(SculptItem::Cut(tools, blend))
    }
    pub(super) fn sculpt_item(&mut self, depth: usize) -> Result<SculptItem> {
        if self.take("slab") {
            self.expect("(")?;
            let slab = self.slab("slab", false)?;
            self.expect(")")?;
            return Ok(SculptItem::Slab(Box::new(slab)));
        }
        if depth == 0 && self.take("cut") {
            return self.sculpt_cut();
        }
        if self.take("group") {
            self.expect("(")?;
            self.expect("[")?;
            let children = self.sculpt_list(depth + 1)?;
            let mut origin = None;
            let mut turn = None;
            let (pair, blend) = self.sculpt_options(Some(&mut origin), Some(&mut turn))?;
            return Ok(SculptItem::Group(children, pair, blend, origin, turn));
        }
        let start = self.rest;
        let key = self.ident()?;
        if self.formulas.contains_key(key) && !matches!(key, "ball" | "limb" | "raise") {
            self.expect("(")?;
            let mut args = vec![];
            for i in 0..self.formulas[key] {
                if i != 0 {
                    self.expect(",")?;
                }
                args.push(self.expr()?);
            }
            self.expect(")")?;
            return Ok(SculptItem::Call(key.into(), args));
        }
        self.rest = start;
        let r = self;
        let raised = r.take("raise");
        if raised {
            r.expect("(")?;
        }
        let ball = r.take("ball");
        if !ball {
            r.expect("limb")?;
        }
        r.expect("(")?;
        let mut centers = vec![];
        let mut sizes = vec![];
        if ball {
            centers.push(*r.triple()?);
        } else {
            r.expect("[")?;
            loop {
                centers.push(*r.triple()?);
                if !r.take(",") {
                    break;
                }
            }
            r.expect("]")?;
        }
        for k in [",", "d", ":"] {
            r.expect(k)?;
        }
        let uniform_size = if ball {
            r.skip();
            sizes.push(if r.rest.starts_with('[') {
                Vec::from(*r.triple()?)
            } else {
                vec![r.expr()?]
            });
            true
        } else if r.take("[") {
            loop {
                r.skip();
                sizes.push(if r.rest.starts_with('[') {
                    Vec::from(*r.triple()?)
                } else {
                    vec![r.expr()?]
                });
                if !r.take(",") {
                    break;
                }
            }
            r.expect("]")?;
            sizes.len() == 1 && sizes[0].len() == 3
        } else {
            sizes.push(vec![r.expr()?]);
            true
        };
        let turn = if ball && raised && r.take(",") {
            r.expect("turn")?;
            r.expect(":")?;
            Some(r.triple()?)
        } else {
            None
        };
        let by = if raised {
            for k in [")", ",", "by", ":"] {
                r.expect(k)?;
            }
            Some(r.expr()?)
        } else {
            None
        };
        let (pair, blend) = r.sculpt_options(None, None)?;
        if raised && (pair || depth > 0) {
            return Err(r.error("raise requires the outer sculpt list"));
        }
        Ok(SculptItem::Shape(Box::new(Brush {
            centers,
            sizes,
            uniform_size,
            turn,
            by,
            blend,
            pair,
        })))
    }
}
