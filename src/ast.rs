//! Syntax nodes retain original names and zero-based UTF-8 byte ranges.
use std::ops::Range;

#[derive(Debug, PartialEq)]
pub struct Part {
    pub name: String,
    pub bindings: Vec<Binding>,
    pub sketch: Sketch,
    pub solid: Extrusion,
    pub hole: Option<Hole>,
    pub requirements: Vec<Requirement>,
}
#[derive(Debug, PartialEq)]
pub struct Binding {
    pub name: String,
    pub value: Expr,
    pub kind: BindingKind,
}
#[derive(Debug, PartialEq)]
pub enum BindingKind {
    Let,
    Length {
        range: [Box<Expr>; 2],
        label: String,
    },
}
#[derive(Debug, PartialEq)]
pub struct Sketch {
    pub name: String,
    pub profile_name: String,
    pub profile: Profile,
}
#[derive(Debug, PartialEq)]
pub enum Profile {
    Rectangle {
        width: Expr,
        depth: Expr,
    },
    Circle {
        diameter: Expr,
    },
    BoredRectangle {
        width: Expr,
        depth: Expr,
        diameter: Expr,
    },
}
#[derive(Debug, PartialEq)]
pub struct Extrusion {
    pub name: String,
    pub sketch: String,
    pub height: Expr,
}
#[derive(Debug, PartialEq)]
pub struct Expr {
    pub span: Range<usize>,
    pub kind: ExprKind,
}
#[derive(Debug, PartialEq)]
pub enum ExprKind {
    Number(f64),
    Reference(String),
    Negate(Box<Expr>),
    Binary(Box<Expr>, Op, Box<Expr>),
}
#[derive(Debug, PartialEq, Clone, Copy)]
pub enum Op {
    Add,
    Subtract,
    Multiply,
    Divide,
}

#[derive(Debug, PartialEq)]
pub struct FaceRef {
    pub feature: String,
    pub role: String,
}
#[derive(Debug, PartialEq)]
pub struct Hole {
    pub name: String,
    pub support: FaceRef,
    pub at: [Expr; 2],
    pub diameter: Expr,
}
#[derive(Debug, PartialEq)]
pub struct Requirement {
    pub name: String,
    pub target: FaceRef,
    pub kind: RequirementKind,
}
#[derive(Debug, PartialEq)]
pub enum RequirementKind {
    Datum,
    Fit(String),
    Position { within: Expr, datum: String },
}
