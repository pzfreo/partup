//! Independent Partdown front end with per-file language selection.

pub use ir::{Model, Parameter, Requirements, Section};
pub use partup_ir as ir;
#[derive(Debug, Clone, PartialEq)]
pub struct Blank {
    pub name: String,
    pub parameters: Vec<Parameter>,
    /// World-axis extents at default parameter values, in mm.
    pub dimensions: [f64; 3],
}

const EXPERIMENTAL_DISABLED: &str = "PartUp extension requires the Cargo feature `experimental`";

pub mod ast;
mod eval;
mod parser;
mod step;
pub use eval::{evaluate, evaluate_at};
pub use parser::{
    DocumentHeader, DocumentKind, LanguageVersion, check_preamble, document_header, parse,
};
pub use step::{UuidPolicy, export_ap242, export_ap242_with_uuids, export_step};
#[cfg(feature = "ap242")]
mod ap242;

pub fn parse_blank(source: &str) -> Result<Blank, String> {
    let model = evaluate(&parse(source)?, &Default::default())?;
    if !model.following.is_empty()
        || model.motion != ir::Motion::Linear
        || model.hole.is_some()
        || !model.pmi.is_empty()
        || !matches!(model.section, Section::Rectangle { bore: None, .. })
    {
        return Err("expected plain rectangular blank".into());
    }
    Ok(Blank {
        name: model.name.clone(),
        parameters: model.parameters.clone(),
        dimensions: model.dimensions(),
    })
}
pub use parser::assembly::{
    Assembly, Relationship, compile_assembly, compile_assembly_with, is_assembly,
};
mod render;
pub use render::render_png;
