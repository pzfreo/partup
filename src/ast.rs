//! Syntax nodes retain original names and zero-based UTF-8 byte ranges.
use std::ops::Range;

#[derive(Debug, PartialEq)]
pub struct Part {
    pub imports: Vec<(String, String)>,
    pub name: String,
    pub metadata: crate::ir::Metadata,
    pub frames: Vec<FrameDecl>,
    pub bindings: Vec<Binding>,
    pub history: Vec<Statement>,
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
    Parameter {
        kind: crate::ir::ParameterType,
        range: Option<[Box<Expr>; 2]>,
        label: String,
    },
}
#[derive(Debug, PartialEq)]
pub struct Brush {
    pub centers: Vec<[Expr; 3]>,
    pub sizes: Vec<Vec<Expr>>,
    pub turn: Option<Box<[Expr; 3]>>,
    pub by: Option<Expr>,
    pub blend: Option<Expr>,
}
#[derive(Debug, PartialEq)]
pub struct Sculpt {
    pub outline: Sketch,
    pub thickness: Expr,
    pub radius: Expr,
    pub origin: Box<[Expr; 3]>,
    pub center: Box<[Expr; 3]>,
    pub diameters: Box<[Expr; 3]>,
    pub blend: Option<Expr>,
    pub default_blend: Expr,
    pub detail: Expr,
}
#[derive(Debug, PartialEq)]
pub struct Sketch {
    pub name: String,
    pub profile_name: String,
    pub profiles: Vec<(String, Profile)>,
    pub support: Support,
    pub offset: Option<Expr>,
}
#[derive(Debug, PartialEq)]
pub enum Profile {
    Plot {
        var: String,
        range: Box<[Expr; 3]>,
        point: Box<[Expr; 3]>,
    },
    Gear {
        teeth: Expr,
        module: Expr,
        backlash: Option<Expr>,
        turn: Option<Expr>,
    },
    Formula(String, Vec<Expr>),
    Reference(String),
    Rect(Expr, Expr, Options),
    Ellipse(Expr, Expr, Option<Coord>),
    Circle(Expr, bool, Options),
    Point(Coord),
    Round(Box<Profile>, Expr),
    Polygon(Vec<Vertex>, Options),
    BoundPolygon(String, Options),
    Ngon(Expr, Expr, Options),
    Path(Coord, Vec<Step>, Option<Expr>),
    Slot(Coord, Coord, Expr, Option<Expr>),
    Combine(Box<Profile>, Op, Box<Profile>),
    Transform(Box<Profile>, Box<Transform>),
}
#[derive(Debug, PartialEq, Default)]
pub struct Options {
    pub center: Option<Coord>,
    pub corners: Vec<Expr>,
    pub turn: Option<Expr>,
}
#[derive(Debug, PartialEq)]
pub enum Vertex {
    Direct(Coord),
    Call(String, Vec<Expr>),
}
pub type Coord = Box<[Expr; 2]>;
#[derive(Debug, PartialEq)]
pub enum Step {
    Spline(Box<Transform>),
    Line(Coord),
    Arc(Coord, ArcSpec),
}
#[derive(Debug, PartialEq)]
pub enum ArcSpec {
    Through(Coord),
    Center(Coord, bool),
    Radius(Expr, bool),
}
#[derive(Debug, PartialEq)]
pub enum Transform {
    World(Vec<[Expr; 3]>),
    Named(String),
    Move(Coord),
    Turn(Expr),
    Mirror(bool),
    Spin(Expr),
    Repeat(Vec<Coord>),
    Row(Coord, Coord, Expr),
    Grid(Coord, Coord, Coord),
    Ring(Coord, Expr, Expr, Option<Expr>, Option<Expr>),
}
#[derive(Debug, PartialEq)]
pub enum Sweep {
    Up,
    Down,
    Both,
}
#[derive(Debug, PartialEq)]
pub enum Support {
    Frame(String),
    Placed(Box<Placement>),
    Plane(crate::ir::Plane),
    Face(FaceRef),
}
#[derive(Debug, PartialEq)]
pub enum Statement {
    Skin(String, String, Expr),
    EdgeFinish {
        name: String,
        edges: Vec<crate::ir::EdgeSet<Box<[Expr; 3]>>>,
        radius: Expr,
        fillet: bool,
    },
    Limbs(String, Vec<Brush>, Box<[Expr; 2]>),
    Mesh(String, String),
    #[cfg(feature = "experimental")]
    StepFile(String, String, Option<f64>),
    #[cfg(feature = "experimental")]
    Precision(String, Box<crate::ir::precise::Precision>),
    Sculpt(String, Box<Sculpt>),
    Sew(String, Vec<[Expr; 2]>),
    Import(String, String),
    Split(String, crate::ir::Plane, Option<Expr>, Expr),
    #[cfg(feature = "experimental")]
    DirectEdit {
        name: String,
        action: String,
        points: Vec<[Expr; 3]>,
        values: Vec<Expr>,
    },
    #[cfg(feature = "experimental")]
    PointFinish {
        name: String,
        points: Vec<[Expr; 3]>,
        radius: Expr,
        fillet: bool,
    },
    WallFinish(String, String, String, Expr, bool),
    Tool(String, String, Vec<(String, Expr)>),
    CutTool(String, String, Option<Placement>),
    PathSweep {
        name: String,
        sketch: String,
        points: Vec<[Expr; 3]>,
        bend: Option<Expr>,
    },
    Spin {
        name: String,
        inputs: Vec<String>,
        count: Expr,
        axis: usize,
    },
    Drill {
        name: String,
        support: FaceRef,
        at: Box<Transform>,
        diameter: Expr,
        depth: Option<Expr>,
        sink: Option<Expr>,
        bore: Option<Coord>,
    },
    Mirror {
        name: String,
        inputs: Vec<String>,
        plane: crate::ir::Plane,
    },
    Shell {
        name: String,
        open: FaceRef,
        wall: Expr,
    },
    Loft {
        cut: bool,
        name: String,
        sections: Vec<String>,
    },
    Tube {
        name: String,
        points: Vec<[Expr; 3]>,
        diameter: Expr,
        bend: Option<Expr>,
        cut: bool,
    },
    Finish {
        name: String,
        feature: String,
        caps: Vec<String>,
        radius: Expr,
        fillet: bool,
    },
    Let(String, Expr),
    Sketch(Sketch),
    Sweep(Box<SweepDecl>),
    Boolean {
        name: String,
        op: crate::ir::Boolean,
        left: String,
        right: String,
    },
}
#[derive(Debug, PartialEq)]
pub enum Axis {
    X,
    Y,
    Vector(Coord),
}
#[derive(Debug, PartialEq)]
pub struct SweepDecl {
    pub wrap: Option<String>,
    pub helix: Option<(Expr, Expr, String)>,
    pub name: String,
    pub sketch: String,
    pub sweep: Sweep,
    pub op: crate::ir::Boolean,
    pub height: Option<Expr>,
    pub from: Option<Expr>,
    pub axis: Option<Axis>,
    pub at: Option<Expr>,
    pub angle: Option<Expr>,
}
#[derive(Debug, PartialEq)]
pub struct Expr {
    pub span: Range<usize>,
    pub kind: ExprKind,
}
#[derive(Debug, PartialEq)]
pub enum ExprKind {
    Grid(Vec<Vec<[Expr; 3]>>),
    Pattern(Box<Transform>),
    Formula(Vec<String>, Box<Profile>),
    Points(Vec<Coord>),
    Number(f64),
    Quantity(f64, Unit),
    Call(String, Vec<Expr>),
    Select(Vec<Expr>, Box<Expr>),
    Pair(Box<[Expr; 2]>),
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

#[derive(Debug, PartialEq)]
pub enum Unit {
    Mm,
    Cm,
    Metre,
    Degree,
    Radian,
}
#[derive(Debug, PartialEq)]
pub struct FrameDecl {
    pub name: String,
    pub definition: Placement,
}
#[derive(Debug, PartialEq)]
pub enum Placement {
    Explicit {
        origin: Box<[Expr; 3]>,
        z: Box<[Expr; 3]>,
        x: Option<Box<[Expr; 3]>>,
    },
    Face {
        support: FaceRef,
        at: Vec<Expr>,
    },
    Axis {
        hole: String,
        support: FaceRef,
    },
}
