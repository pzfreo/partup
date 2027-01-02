//! Per-file language selection. Normalize version-specific syntax before
//! passing the shared AST to evaluation and geometry.
use super::Reader;
use crate::Result;
use crate::ast::{Expr, ExprKind, Unit};
use crate::ir::ParameterType;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum LanguageVersion {
    V2 = 2,
    V3 = 3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DocumentKind {
    Part,
    Assembly,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DocumentHeader {
    pub version: LanguageVersion,
    pub kind: DocumentKind,
}

/// Inspect the file's own declaration without parsing its body.
pub fn document_header(source: &str) -> Result<DocumentHeader> {
    document(source).map(|(header, _)| header)
}

pub(crate) fn document(source: &str) -> Result<(DocumentHeader, Reader<'_>)> {
    let mut r = Reader::new(source);
    r.expect("partdown")?;
    r.skip();
    let token = r
        .rest
        .split(|c: char| c.is_whitespace() || c == '/')
        .next()
        .unwrap_or("");
    let version = match token {
        "2" => LanguageVersion::V2,
        "3" => LanguageVersion::V3,
        _ => {
            let shown: String = token.chars().take(24).collect();
            return Err(r.error(&format!(
                "unsupported Partdown version {shown:?} (expected 2 or 3)"
            )));
        }
    };
    r.version = version;
    r.rest = &r.rest[token.len()..];
    let kind = if r.take("assembly") {
        DocumentKind::Assembly
    } else {
        r.expect("part")?;
        DocumentKind::Part
    };
    Ok((DocumentHeader { version, kind }, r))
}

impl LanguageVersion {
    pub(super) fn requires_parameter_type(self) -> bool {
        match self {
            Self::V2 => true,
            Self::V3 => false,
        }
    }

    pub(super) fn inferred_parameter(self, value: &Expr) -> Option<ParameterType> {
        let mut expr = value;
        loop {
            expr = match &expr.kind {
                ExprKind::Negate(inner) => inner,
                ExprKind::RateOrDivision { rate, .. } => rate,
                _ => break,
            };
        }
        match (self, &expr.kind) {
            (Self::V3, ExprKind::Quantity(_, Unit::Mm | Unit::Cm | Unit::Metre | Unit::Inch)) => {
                Some(ParameterType::Length)
            }
            (Self::V3, ExprKind::Quantity(_, Unit::Degree | Unit::Radian)) => {
                Some(ParameterType::Angle)
            }
            (Self::V3, ExprKind::Quantity(_, Unit::DegreePerSecond)) => {
                Some(ParameterType::AngularSpeed)
            }
            (Self::V3, ExprKind::Quantity(_, Unit::Gram | Unit::Kilogram)) => {
                Some(ParameterType::Mass)
            }
            (Self::V3, ExprKind::Quantity(_, Unit::Mm2)) => Some(ParameterType::Area),
            (Self::V3, ExprKind::Quantity(_, Unit::Mm3 | Unit::Cm3 | Unit::Ml | Unit::Litre)) => {
                Some(ParameterType::Volume)
            }
            _ => None,
        }
    }
}
