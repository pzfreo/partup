//! Evaluated design in mm, degrees and grams. Contains no kernel handles or syntax nodes.
//! A named through-hole is an operation on the extrusion, distinct from a profile void.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParameterType {
    Length,
    Angle,
    Count,
    Ratio,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Metadata {
    pub material: Option<Material>,
    pub color: Option<String>,
    pub mass_g: Option<f64>,
    pub bought: bool,
    pub designation: Option<String>,
    /// Primary route first, followed by alternatives in declaration order.
    pub routes: Vec<Route>,
}
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Material {
    pub name: String,
    pub density_g_mm3: Option<f64>,
    pub modulus_mpa: Option<f64>,
    pub ultimate_mpa: Option<f64>,
}
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Route {
    pub steps: Vec<Process>,
    pub material: Option<Material>,
    pub label: Option<String>,
    pub warning: Option<String>,
}
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Process {
    pub name: String,
    pub process: Option<String>,
    pub walls: Option<u32>,
    pub infill_percent: Option<f64>,
}
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub origin: [f64; 3],
    pub x: [f64; 3],
    pub z: [f64; 3],
}
#[derive(Debug, Clone, PartialEq)]
pub struct ThroughHole {
    pub name: String,
    pub center: [f64; 2],
    pub diameter: f64,
}
#[derive(Debug, Clone, PartialEq)]
pub struct Parameter {
    pub name: String,
    pub kind: ParameterType,
    pub default: f64,
    pub value: f64,
    pub bounded: bool,
    pub range: [f64; 2],
    pub label: String,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Section {
    Rectangle {
        width: f64,
        depth: f64,
        bore: Option<f64>,
    },
    Circle {
        diameter: f64,
    },
}
#[derive(Debug, Clone, PartialEq)]
pub struct Model {
    pub metadata: Metadata,
    pub frames: std::collections::BTreeMap<String, Frame>,
    pub sketch: String,
    pub profile: String,
    pub hole: Option<ThroughHole>,
    pub pmi: Requirements,
    pub name: String,
    pub parameters: Vec<Parameter>,
    pub section: Section,
    pub height: f64,
    pub feature: String,
}
impl Model {
    pub fn dimensions(&self) -> [f64; 3] {
        match self.section {
            Section::Rectangle { width, depth, .. } => [width, depth, self.height],
            Section::Circle { diameter } => [diameter, diameter, self.height],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cap {
    Top,
    Bottom,
}
#[derive(Debug, Clone, PartialEq)]
pub struct DatumFace {
    pub name: String,
    pub cap: Cap,
}
#[derive(Debug, Clone, PartialEq)]
pub struct PositionZone {
    pub name: String,
    pub diameter: f64,
    /// Index in Requirements::datums.
    pub datum: usize,
}
/// Both tolerances target the one named through-hole's wall.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Requirements {
    pub datums: Vec<DatumFace>,
    /// Name of the H7 fit declaration.
    pub h7: Option<String>,
    pub position: Option<PositionZone>,
}
impl Requirements {
    pub fn is_empty(&self) -> bool {
        self.datums.is_empty() && self.h7.is_none() && self.position.is_none()
    }
}
