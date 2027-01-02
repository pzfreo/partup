//! Face/edge selector and PMI requirement grammar parsers.
use super::Reader;
use crate::{Result, ast::*};

impl Reader<'_> {
    pub(super) fn face_group(&mut self, id: &str) -> Result<crate::ir::FaceGroup> {
        let mut id = id.to_owned();
        let mut group = vec![];
        loop {
            let role = if self.take(".") { self.ident()? } else { "" };
            if matches!(role, "side" | "wall") && self.take("(") {
                let first = self.ident()?;
                let spec = if matches!(first, "edge" | "seg") && self.take("[") {
                    let n = self.number()?;
                    if n.fract() != 0. || !(0. ..=1023.).contains(&n) {
                        return Err(self.error("invalid side index"));
                    }
                    self.expect("]")?;
                    format!("side.{first}.{n}")
                } else if self.take(".") {
                    let member = self.ident()?;
                    let key = if matches!(member, "edge" | "seg") {
                        self.expect("[")?;
                        let n = self.number()?;
                        if n.fract() != 0. || !(0. ..=1023.).contains(&n) {
                            return Err(self.error("invalid side index"));
                        }
                        self.expect("]")?;
                        format!("{member}.{n}")
                    } else {
                        member.to_owned()
                    };
                    format!("side.{first}.{key}")
                } else {
                    format!("side.{first}")
                };
                self.expect(")")?;
                group.push((id, spec));
            } else {
                if !matches!(
                    role,
                    "" | "top"
                        | "bottom"
                        | "start"
                        | "end"
                        | "left"
                        | "right"
                        | "front"
                        | "back"
                        | "wall"
                        | "walls"
                        | "floor"
                        | "sides"
                ) {
                    return Err(self.error("expected face group"));
                }
                group.push((id, role.to_owned()));
            }
            if !self.take("+") {
                break;
            }
            if group.len() >= 256 {
                return Err(self.error("face group limit"));
            }
            id = self.ident()?.to_owned();
        }
        Ok(crate::ir::FaceGroup(group))
    }
    fn grouped_edges(
        &mut self,
        combined: bool,
        id: &str,
    ) -> Result<Option<crate::ir::EdgeSet<Box<[Expr; 3]>>>> {
        let a = self.face_group(id)?;
        let mut b = crate::ir::FaceGroup(vec![]);
        let mut convex = None;
        if self.take(",") {
            let other = self.ident()?;
            match other {
                "circular"
                    if a.0.iter().all(|(_, role)| {
                        matches!(role.as_str(), "start" | "end" | "top" | "bottom")
                    }) =>
                {
                    return Ok(Some(crate::ir::EdgeSet::Circular(a)));
                }
                "circular" => return Ok(None),
                "convex" | "concave" => convex = Some(other == "convex"),
                _ => {
                    b = self.face_group(other)?;
                    convex = self.edge_filter()?;
                }
            }
        }
        self.skip();
        if !self.rest.starts_with(')') {
            return Ok(None);
        }
        // Keep the dedicated pocket-floor construction for its own walls.
        if !combined
            && convex.is_none()
            && !self.rest[1..].trim_start().starts_with('+')
            && matches!(a.0.as_slice(), [(_,role)] if role=="floor")
            && matches!(b.0.as_slice(), [(owner,role)] if owner==id && role=="walls")
        {
            return Ok(None);
        }
        // Preserve the existing cap-specific bevel and pocket construction.
        if !combined
            && !self.rest[1..].trim_start().starts_with('+')
            && convex.is_none()
            && a.0
                .iter()
                .all(|(f, r)| f == id && matches!(r.as_str(), "start" | "end" | "top" | "bottom"))
            && (b.0.is_empty()
                || (b.0.len() == 1
                    && ((b.0[0].0 == id && b.0[0].1 == "sides")
                        || (a.0.len() == 1
                            && matches!(a.0[0].1.as_str(), "bottom" | "start")
                            && b.0[0].1 == "walls"))))
        {
            return Ok(None);
        }
        if a.0.len() == 1
            && b.0.len() == 1
            && ((a.0[0].1.is_empty() && b.0[0].1.is_empty())
                || (a.0[0].1 == "sides" && b.0[0].1 == "walls"))
        {
            return Ok(None);
        }
        Ok(Some(crate::ir::EdgeSet::Faces {
            first: a,
            second: b,
            convex,
        }))
    }
    // Leave cap and circular selectors for the existing finish grammar.
    pub(super) fn edge_set(
        &mut self,
        combined: bool,
        feature: &str,
    ) -> Result<Option<crate::ir::EdgeSet<Box<[Expr; 3]>>>> {
        use crate::ir::EdgeSet;
        self.skip();
        if self.rest.starts_with(')') {
            return Ok(Some(EdgeSet::All(feature.into())));
        }
        if feature == "near" && self.take(":") {
            return Ok(Some(EdgeSet::Near(self.triple()?)));
        }
        let mark = self.snapshot();
        if let Ok(Some(group)) = self.grouped_edges(combined, feature) {
            return Ok(Some(group));
        }
        self.restore(mark);
        let lateral = self.take(".");
        if lateral && !self.take("sides") {
            self.restore(mark);
            return Ok(None);
        }
        self.expect(",")?;
        let second = self.ident()?;
        if !lateral && second == "vertical" {
            return Ok(Some(EdgeSet::Vertical(feature.into())));
        }
        if !lateral && second == "horizontal" {
            return Ok(Some(EdgeSet::Horizontal(feature.into())));
        }
        if !lateral && second == "circular" {
            self.restore(mark);
            return Ok(None);
        }
        if lateral {
            self.expect(".")?;
            self.expect("walls")?;
        }
        Ok(Some(EdgeSet::Shared {
            first: feature.into(),
            second: second.into(),
            lateral,
            convex: self.edge_filter()?,
        }))
    }
    fn edge_filter(&mut self) -> Result<Option<bool>> {
        if !self.take(",") {
            return Ok(None);
        }
        match self.ident()? {
            "convex" => Ok(Some(true)),
            "concave" => Ok(Some(false)),
            _ => Err(self.error("expected convex or concave")),
        }
    }
    // A same-feature qualified original polygon edge is distinct from
    // the historical unqualified side form and other profile selectors.
    pub(super) fn qualified_original_edge(&mut self, feature: &str) -> Result<String> {
        let qualifier = self.ident()?;
        if qualifier != feature {
            return Err(self.error("expected same-feature original edge qualifier"));
        }
        self.expect(".")?;
        self.expect("edge")?;
        self.expect("[")?;
        let index = self.target_side_index(true)?;
        self.expect("]")?;
        self.expect(")")?;
        Ok(format!("side.{feature}.edge.{index}"))
    }
    pub(super) fn face_ref(&mut self) -> Result<FaceRef> {
        let feature = self.ident()?.into();
        self.expect(".")?;
        Ok(FaceRef {
            feature,
            role: self.ident()?.into(),
        })
    }
    pub(super) fn face_target(&mut self) -> Result<FaceTargetExpr> {
        self.face_target_with_index(false)
    }
    pub(super) fn shell_face_target(&mut self) -> Result<FaceTargetExpr> {
        self.face_target_with_index(true)
    }
    fn face_target_with_index(&mut self, exact: bool) -> Result<FaceTargetExpr> {
        let mut face = self.face_ref()?;
        if face.role == "near" {
            self.expect("(")?;
            let point = self.triple()?;
            self.expect(")")?;
            Ok(FaceTargetExpr::Near {
                feature: face.feature,
                point,
            })
        } else if matches!(face.role.as_str(), "side" | "wall") && self.take("(") {
            let first = self.ident()?;
            let role = if matches!(first, "edge" | "seg") && self.take("[") {
                let n = self.target_side_index(exact)?;
                self.expect("]")?;
                format!("side.{first}.{n}")
            } else if self.take(".") {
                let member = self.ident()?;
                let key = if matches!(member, "edge" | "seg") {
                    self.expect("[")?;
                    let n = self.target_side_index(exact)?;
                    self.expect("]")?;
                    format!("{member}.{n}")
                } else {
                    member.to_owned()
                };
                format!("side.{first}.{key}")
            } else {
                format!("side.{first}")
            };
            self.expect(")")?;
            face.role = role;
            Ok(FaceTargetExpr::Named(face))
        } else {
            Ok(FaceTargetExpr::Named(face))
        }
    }
    fn target_side_index(&mut self, exact: bool) -> Result<String> {
        if exact {
            self.skip();
            let digits = self.rest.bytes().take_while(u8::is_ascii_digit).count();
            let (literal, rest) = self.rest.split_at(digits);
            let index = literal
                .parse::<usize>()
                .ok()
                .filter(|&n| n <= 1023)
                .ok_or_else(|| self.error("invalid side index"))?;
            self.rest = rest;
            return Ok(index.to_string());
        }
        let n = self.number()?;
        if n.fract() != 0. || !(0. ..=1023.).contains(&n) {
            return Err(self.error("invalid side index"));
        }
        Ok(n.to_string())
    }
    pub(super) fn wrap_target(&mut self) -> Result<WrapTargetExpr> {
        let face = self.face_ref()?;
        if face.role == "near" {
            self.expect("(")?;
            let point = self.triple()?;
            self.expect(")")?;
            Ok(WrapTargetExpr::Near {
                feature: face.feature,
                point,
            })
        } else if matches!(face.role.as_str(), "side" | "wall") && self.take("(") {
            let first = self.ident()?;
            if matches!(first, "edge" | "seg") && self.take("[") {
                let n = self.number()?;
                if n < 0. || n.fract() != 0. || n > 1023. {
                    return Err(self.error("invalid side index"));
                }
                self.expect("]")?;
                self.expect(")")?;
                Ok(WrapTargetExpr::Side {
                    feature: face.feature,
                    profile: None,
                    member: format!("{first}.{n}"),
                })
            } else if !self.take(".") {
                self.expect(")")?;
                Ok(WrapTargetExpr::Side {
                    feature: face.feature,
                    profile: None,
                    member: first.to_owned(),
                })
            } else {
                let profile = first.to_owned();
                let member = self.ident()?;
                let key = if matches!(member, "edge" | "seg") {
                    self.expect("[")?;
                    let n = self.number()?;
                    if n < 0. || n.fract() != 0. || n > 1023. {
                        return Err(self.error("invalid side index"));
                    }
                    self.expect("]")?;
                    format!("{member}.{n}")
                } else {
                    member.to_owned()
                };
                self.expect(")")?;
                Ok(WrapTargetExpr::Side {
                    feature: face.feature,
                    profile: Some(profile),
                    member: key,
                })
            }
        } else {
            Ok(WrapTargetExpr::Named(face))
        }
    }
    pub(super) fn face_targets(&mut self) -> Result<Vec<FaceTargetExpr>> {
        let mut out = vec![self.face_target()?];
        while self.take("+") {
            if out.len() >= 256 {
                return Err(self.error("face selector limit"));
            }
            out.push(self.face_target()?);
        }
        Ok(out)
    }
    pub(super) fn edge_terms(
        &mut self,
        combined: bool,
        edge_lets: &std::collections::BTreeSet<String>,
    ) -> Result<Option<Vec<EdgeTerm>>> {
        let parse_one = |r: &mut Reader<'_>, comb: bool| -> Result<Option<EdgeTerm>> {
            if r.take("edges") {
                r.expect("(")?;
                let key = r.ident()?.to_owned();
                let Some(set) = r.edge_set(comb, &key)? else {
                    return Ok(None);
                };
                r.expect(")")?;
                Ok(Some(EdgeTerm::Set(set)))
            } else {
                let mark = r.snapshot();
                if let Ok(id) = r.ident()
                    && edge_lets.contains(id)
                {
                    return Ok(Some(EdgeTerm::Alias(id.to_owned())));
                }
                r.restore(mark);
                Ok(None)
            }
        };
        let Some(first) = parse_one(self, combined)? else {
            return Ok(None);
        };
        let mut terms = vec![first];
        while self.take("+") {
            if terms.len() >= 256 {
                return Err(self.error("edge selector limit"));
            }
            let term = parse_one(self, true)?.ok_or_else(|| {
                self.error("unsupported combined edge selector")
                    .with_unsupported_body()
            })?;
            terms.push(term);
        }
        Ok(Some(terms))
    }
    fn pmi_target(&mut self) -> Result<PmiTargetExpr> {
        let face = self.face_ref()?;
        if face.role == "near" {
            self.expect("(")?;
            let point = self.triple()?;
            self.expect(")")?;
            Ok(PmiTargetExpr::Near {
                feature: face.feature,
                role: None,
                point,
            })
        } else if self.take(".") {
            self.expect("near")?;
            if !matches!(face.role.as_str(), "side" | "sides" | "walls" | "wall") {
                return Err(self
                    .error("unsupported size witness role")
                    .with_unsupported_body());
            }
            self.expect("(")?;
            let point = self.triple()?;
            self.expect(")")?;
            Ok(PmiTargetExpr::Near {
                feature: face.feature,
                role: Some(face.role),
                point,
            })
        } else {
            Ok(PmiTargetExpr::Named(face))
        }
    }
    pub(super) fn requirement(&mut self, datum: bool) -> Result<Requirement> {
        let name = self.ident()?.into();
        self.expect("=")?;
        let op = self.ident()?;
        if !datum && op == "thread" {
            self.require_experimental()?;
        }
        self.expect("(")?;
        let target = self.pmi_target()?;
        let kind = match (datum, op) {
            (true, "face") => RequirementKind::Datum,
            (false, "size") => {
                self.expect(",")?;
                if self.take("plus") {
                    self.expect(":")?;
                    let plus = self.expr()?;
                    for t in [",", "minus", ":"] {
                        self.expect(t)?;
                    }
                    let minus = self.expr()?;
                    RequirementKind::PlusMinus { plus, minus }
                } else if self.take("minus") {
                    self.expect(":")?;
                    let minus = self.expr()?;
                    for t in [",", "plus", ":"] {
                        self.expect(t)?;
                    }
                    let plus = self.expr()?;
                    RequirementKind::PlusMinus { plus, minus }
                } else {
                    self.expect("fit")?;
                    self.expect(":")?;
                    RequirementKind::Fit(self.string()?)
                }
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
                let secondary_datum = if self.take(",") {
                    Some(self.ident()?.into())
                } else {
                    None
                };
                self.expect("]")?;
                RequirementKind::Position {
                    within,
                    datum,
                    secondary_datum,
                }
            }
            (false, "flatness") => {
                for t in [",", "within", ":"] {
                    self.expect(t)?;
                }
                let within = self.expr()?;
                RequirementKind::Flatness { within }
            }
            (false, "thread") => {
                self.expect(",")?;
                let spec = self.string()?;
                let mut class = None;
                let mut hand = None;
                let mut length = None;
                while self.take(",") {
                    let key = self.ident()?;
                    self.expect(":")?;
                    match key {
                        "class" if class.is_none() => class = Some(self.string()?),
                        "hand" if hand.is_none() => {
                            hand = Some(match self.ident()? {
                                "right" => false,
                                "left" => true,
                                _ => {
                                    return Err(
                                        self.error("expected right or left for thread hand")
                                    );
                                }
                            });
                        }
                        "length" if length.is_none() => length = Some(self.expr()?),
                        _ => return Err(self.error("unknown or duplicate thread PMI option")),
                    }
                }
                RequirementKind::Thread {
                    spec,
                    class,
                    hand,
                    length,
                }
            }
            _ => {
                return Err(self
                    .error("unsupported PMI declaration")
                    .with_unsupported_body());
            }
        };
        self.expect(")")?;
        Ok(Requirement { name, target, kind })
    }
}
