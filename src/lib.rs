//! Independent, deliberately narrow Partdown 2 front end.

#[derive(Debug, Clone, PartialEq)]
pub struct Parameter {
    pub name: String,
    pub default: f64,
    pub range: [f64; 2],
    pub label: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Blank {
    pub name: String,
    pub parameters: Vec<Parameter>,
    /// Width, depth and extrusion distance at default parameter values, in mm.
    pub dimensions: [f64; 3],
}

pub mod ast;
mod eval;
mod parser;
mod step;
pub use eval::{Model, Requirements, Section, evaluate};
pub use parser::parse;
pub use step::{export_ap242, export_step};
#[cfg(feature = "ap242")]
mod ap242;

pub fn parse_blank(source: &str) -> Result<Blank, String> {
    let model = evaluate(&parse(source)?, &Default::default())?;
    if !model.pmi.is_empty() || !matches!(model.section, Section::Rectangle { bore: None, .. }) {
        return Err("expected plain rectangular blank".into());
    }
    Ok(Blank {
        name: model.name.clone(),
        parameters: model.parameters.clone(),
        dimensions: model.dimensions(),
    })
}
