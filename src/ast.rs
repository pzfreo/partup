//! Syntax nodes retain original names and zero-based UTF-8 byte ranges.
use std::ops::Range;

#[derive(Debug, PartialEq)]
pub struct Import {
    pub alias: String,
    pub file: String,
    pub arguments: Vec<(String, Expr)>,
    pub preceding: usize,
}
#[derive(Debug, PartialEq)]
pub enum StepOrigin {
    Point(Box<[Expr; 3]>),
    Frame(Box<Placement>),
}
#[derive(Debug, PartialEq)]
pub enum ImportScale {
    Uniform(Expr),
    Axes(Box<[Expr; 3]>),
}
#[derive(Debug, PartialEq, Clone, Copy)]
pub enum ThickSide {
    Inside,
    Outside,
    Both,
}
#[derive(Debug, PartialEq)]
pub struct Part {
    /// Bare qualified expression references and their source locations.
    pub qualified_scalar_members: Vec<(String, String, usize)>,
    pub version: crate::LanguageVersion,
    pub imports: Vec<Import>,
    /// Alias and member pairs referenced by qualified planar placement expressions.
    pub qualified_placement_members: Vec<(String, String)>,
    pub name: String,
    pub metadata: crate::ir::Metadata,
    /// Unevaluated `com` declaration; resolved into `Model::metadata.center_of_mass_mm` during evaluation.
    pub center_of_mass: Option<Box<[Expr; 3]>>,
    /// Source locations for indexed and direct mirror descendant side selectors.
    pub color_side_spans: std::collections::BTreeMap<(usize, usize), usize>,
    pub color_points: std::collections::BTreeMap<(usize, usize), [Expr; 3]>,
    pub frames: Vec<FrameDecl>,
    pub bindings: Vec<Binding>,
    /// Length upper-bound guards within the declaration preamble.
    pub scalar_guards: Vec<ScalarGuard>,
    pub history: Vec<Statement>,
    /// Zero-based UTF-8 byte offset of each entry in `history`.
    pub history_spans: Vec<usize>,
    /// Zero-based UTF-8 byte offset of each entry in `frames`.
    pub frame_spans: Vec<usize>,
    /// Zero-based UTF-8 byte offset of each entry in `requirements`.
    pub requirement_spans: Vec<usize>,
    /// Zero-based UTF-8 byte offset of each entry in `imports`.
    pub import_spans: Vec<usize>,
    /// Zero-based UTF-8 byte offset of `hole`, if present.
    pub hole_span: Option<usize>,
    pub hole: Option<Hole>,
    pub requirements: Vec<Requirement>,
    pub size_limits: Vec<(usize, Expr)>,
    /// Zero-based UTF-8 byte offset of each entry in `size_limits`.
    pub size_limit_spans: Vec<usize>,
    /// Declared `check min_wall >= <expr>` rules paired with their byte offsets.
    pub min_wall_limits: Vec<(Expr, usize)>,
    /// Declared `check capacity(<face>) >= <expr>` rules paired with their byte offsets.
    pub capacity_limits: Vec<(FaceTargetExpr, Expr, usize)>,
    /// Zero-based UTF-8 byte offset of each part-level `warning "..."` entry in `metadata.warnings`.
    pub warning_spans: Vec<usize>,
    /// Byte offset of the purchased component, stock or alternative declaration.
    pub procurement_span: Option<usize>,
}
impl Part {
    /// Ordered scalar declarations also reserve sibling aliases throughout
    /// reached late bindings, regardless of whether the body builds geometry.
    pub(crate) fn has_ordered_declarations(&self) -> bool {
        ordered_preamble(&self.bindings, &self.scalar_guards) || self.has_late_mass()
    }

    pub(crate) fn has_late_mass(&self) -> bool {
        self.history.iter().any(|s| matches!(s, Statement::Mass(_)))
    }
}

pub(crate) fn ordered_preamble(bindings: &[Binding], guards: &[ScalarGuard]) -> bool {
    !guards.is_empty() || bindings.iter().any(|b| matches!(b.kind, BindingKind::Mass))
}

#[derive(Debug, PartialEq)]
pub struct ScalarGuard {
    pub name: String,
    pub limit: Expr,
    pub byte: usize,
    pub target_byte: usize,
    pub preceding_bindings: usize,
    pub preceding_imports: usize,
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
    /// A source-ordered mass declaration (no user-visible binding name).
    Mass,
    Parameter {
        kind: crate::ir::ParameterType,
        range: Option<[Box<Expr>; 2]>,
        label: String,
    },
}
#[derive(Debug, PartialEq)]
pub struct SlabTool {
    pub size: [Expr; 3],
    pub turn: Box<[Expr; 3]>,
    pub at: Box<[Expr; 3]>,
    pub pair: bool,
}
#[derive(Debug, PartialEq)]
pub enum SculptItem {
    Slab(Box<Slab>),
    Cut(Vec<SlabTool>, Expr),
    SharpCut(Box<SculptItem>, Option<Expr>),
    Shape(Box<Brush>),
    Group(
        Vec<SculptItem>,
        bool,
        Option<Expr>,
        Option<Box<[Expr; 3]>>,
        Option<Box<[Expr; 3]>>,
    ),
    Call(String, Vec<Expr>),
}
#[derive(Debug, PartialEq)]
pub struct Brush {
    pub pair: bool,
    pub centers: Vec<[Expr; 3]>,
    pub sizes: Vec<Vec<Expr>>,
    /// The sole size describes every centre, rather than one station.
    pub uniform_size: bool,
    pub turn: Option<Box<[Expr; 3]>>,
    pub by: Option<Expr>,
    pub blend: Option<Expr>,
}
#[derive(Debug, PartialEq)]
pub struct Slab {
    pub outline: Sketch,
    pub thickness: Expr,
    pub radius: Expr,
    pub turn: Option<Box<[Expr; 3]>>,
    pub at: Option<Box<[Expr; 3]>>,
    pub pair: bool,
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
    pub support_witness: Option<Box<[Expr; 3]>>,
    pub anchor: Option<SketchAnchor>,
}
#[derive(Debug, PartialEq)]
pub enum SketchAnchor {
    World(Box<[Expr; 3]>),
    Planar(Coord),
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TextAlign {
    Left,
    Center,
    Right,
}
#[derive(Debug, PartialEq)]
pub enum Profile {
    Outline,
    SculptGroup(Box<SculptItem>),
    Text {
        value: String,
        height: Expr,
        font: String,
        at: Coord,
        align: TextAlign,
    },
    Plot {
        var: String,
        range: Box<[Expr; 3]>,
        point: Box<[Expr; 3]>,
    },
    Gear(Box<GearSpec>),
    Import {
        file: String,
        width: Option<Expr>,
        height: Option<Expr>,
        at: Option<Coord>,
        turn: Option<Expr>,
    },
    Formula(String, Vec<Expr>),
    Reference(String),
    Rect(Expr, Expr, Options),
    Ellipse(Expr, Expr, Option<Coord>),
    Circle(Expr, bool, Options),
    Point([std::sync::Arc<Expr>; 2]),
    WorldPoint([std::sync::Arc<Expr>; 3]),
    WorldPointList(Vec<[Expr; 3]>),
    Offset(Box<Profile>, Expr),
    Round(Box<Profile>, Expr),
    Polygon(Vec<Vertex>, Options),
    BoundPolygon(Box<Transform>, Options),
    BoundStroke(Box<Transform>, Expr),
    Ngon(Expr, Expr, Options),
    SplineRegion(Box<Transform>),
    Path(Coord, Vec<Step>, Option<Expr>),
    Slot(Coord, Coord, Expr, Option<Expr>),
    Combine(Box<Profile>, Op, Box<Profile>),
    Transform(Box<Profile>, Box<Transform>),
}
#[derive(Debug, PartialEq)]
pub struct GearSpec {
    pub teeth: Expr,
    pub module: Expr,
    pub backlash: Option<Expr>,
    pub pressure: Option<Expr>,
    pub turn: Option<Expr>,
    pub shift: Option<Expr>,
    pub cone: Option<Expr>,
    pub arcs: Option<bool>,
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
    Spline(Box<Transform>, bool, bool),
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
pub enum PlacementPair {
    Literal(Coord),
    Named(String, usize),
}
#[derive(Debug, PartialEq)]
pub enum Transform {
    Choice(Vec<Transform>, Expr),
    LiteralChoice(Vec<Transform>, Expr),
    World(Vec<[Expr; 3]>),
    Named(String),
    QualifiedPoints(String, usize),
    Move(Coord),
    Turn(Expr),
    Mirror(bool),
    Spin(Expr, Option<Expr>),
    Mirrored(Box<Transform>, String),
    Plot(String, Box<[Expr; 3]>, Coord),
    Repeat(Vec<Coord>),
    NamedPairs(Vec<PlacementPair>),
    Spread {
        field: Box<Profile>,
        step: Expr,
        margin: Option<Expr>,
        stagger: bool,
        center: Option<Coord>,
    },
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
pub enum CoilAxis {
    Placed(Box<Placement>),
    Named(String),
}
#[derive(Debug, PartialEq)]
pub struct Coil {
    pub diameter: Expr,
    pub pitch: Expr,
    pub turns: Expr,
    pub axis: Option<CoilAxis>,
    pub left: bool,
}
#[derive(Debug, PartialEq)]
pub enum SolidOffsets {
    Inline(Vec<[Expr; 3]>),
    Named(String),
}
#[derive(Debug, PartialEq)]
pub enum PartRef {
    Alias(String),
    File(String),
}
#[derive(Debug, PartialEq)]
pub enum FaceTargetExpr {
    Named(FaceRef),
    Near {
        feature: String,
        point: Box<[Expr; 3]>,
    },
}
#[derive(Debug, PartialEq)]
pub enum WrapTargetExpr {
    Named(FaceRef),
    Near {
        feature: String,
        point: Box<[Expr; 3]>,
    },
    Side {
        feature: String,
        profile: Option<String>,
        member: String,
    },
}
#[derive(Debug, PartialEq)]
pub enum EdgeTerm {
    Set(crate::ir::EdgeSet<Box<[Expr; 3]>>),
    Alias(String),
}
#[derive(Debug, PartialEq)]
pub enum DraftNeutral {
    Xy(Expr),
    Frame(String),
}
#[derive(Debug, PartialEq)]
pub enum Statement {
    Mass(Expr),
    Rib {
        name: String,
        ends: [Coord; 2],
        plane: crate::ir::Plane,
        offset: Option<Expr>,
        thickness: Expr,
    },
    LetEdges(String, Vec<EdgeTerm>),
    DraftCaps(String, Vec<FaceRef>, Box<[Expr; 2]>),
    DraftFaces {
        name: String,
        faces: Vec<FaceTargetExpr>,
        angle: Expr,
        neutral: DraftNeutral,
    },
    OffsetFaces {
        name: String,
        faces: Vec<FaceTargetExpr>,
        by: Expr,
    },
    MoveFaces {
        name: String,
        faces: Vec<FaceTargetExpr>,
        by: Box<[Expr; 3]>,
    },
    DeleteFaces {
        name: String,
        faces: Vec<FaceTargetExpr>,
    },
    Thread {
        name: String,
        target: FaceTargetExpr,
        from: Option<FaceTargetExpr>,
        pitch: Expr,
        left: bool,
        depth: Option<Expr>,
        angle: Option<Expr>,
        root: Option<Expr>,
        turns: Option<Expr>,
        starts: Option<Expr>,
    },
    VariableFillet {
        name: String,
        edges: Vec<EdgeTerm>,
        radii: Vec<Expr>,
        points: Vec<[Expr; 3]>,
    },
    FullRound {
        name: String,
        sides: Box<[FaceTargetExpr; 2]>,
        middle: FaceTargetExpr,
    },
    ChamferAlong {
        name: String,
        edges: Vec<EdgeTerm>,
        first: Expr,
        second: Option<Expr>,
        angle: Option<Expr>,
        along: FaceTargetExpr,
    },
    Skin {
        name: String,
        grid: String,
        thickness: Expr,
        cut: bool,
        inside: bool,
    },
    SurfaceCut(String, String, Box<[Expr; 3]>),
    EdgeFinish {
        along: Option<Box<(Expr, crate::ir::FaceGroup)>>,
        stop_at_ends: bool,
        name: String,
        edges: Vec<EdgeTerm>,
        radius: Expr,
        fillet: bool,
    },
    Limbs(String, Vec<SculptItem>, Box<[Expr; 2]>, Option<Box<Slab>>),
    Mesh {
        name: String,
        path: String,
        origin: Option<StepOrigin>,
        scale: Option<ImportScale>,
    },
    StepStock {
        name: String,
        path: String,
        origin: Option<StepOrigin>,
        scale: Option<ImportScale>,
        thick: Option<Expr>,
        side: Option<ThickSide>,
    },
    #[cfg(feature = "experimental")]
    StepFile(String, String, Option<f64>),
    #[cfg(feature = "experimental")]
    Precision(String, Box<crate::ir::precise::Precision>),
    Sculpt(String, Box<Sculpt>),
    Sew(String, Vec<[Expr; 2]>),
    SewGrid {
        name: String,
        grid: String,
        cut: bool,
    },
    Import {
        name: String,
        source: PartRef,
        origin: Option<StepOrigin>,
        scale: Option<ImportScale>,
    },
    Split(String, crate::ir::Plane, Option<Expr>, Expr),
    FrameCut(String, String),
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
    CutTool {
        name: String,
        source: PartRef,
        pose: Option<Placement>,
        outside: bool,
    },
    PathSweep {
        name: String,
        sketch: String,
        points: Vec<[Expr; 3]>,
        bend: Option<Expr>,
        spline: bool,
    },
    Copies {
        name: String,
        inputs: Vec<String>,
        offsets: SolidOffsets,
    },
    Repeat {
        name: String,
        inputs: Vec<String>,
        count: Expr,
        by: Box<[Expr; 3]>,
    },
    Spin {
        name: String,
        inputs: Vec<String>,
        count: Expr,
        axis: usize,
        step: Option<Expr>,
    },
    Drill {
        witness: Option<Box<[Expr; 3]>>,
        station: Option<Expr>,
        placement: Option<Box<Placement>>,
        name: String,
        support: FaceRef,
        at: Box<Transform>,
        diameter: Expr,
        depth: Option<Expr>,
        sink: Option<Expr>,
        sink_angle: Option<Expr>,
        bore: Option<Coord>,
    },
    Mirror {
        name: String,
        inputs: Vec<String>,
        plane: crate::ir::Plane,
        list: bool,
    },
    FaceOffset {
        name: String,
        feature: String,
        profile: String,
        polygon: bool,
        index: usize,
        near: Option<Box<[Expr; 3]>>,
        by: Expr,
        within: String,
        down: bool,
    },
    Shell {
        name: String,
        open: Vec<(FaceRef, Option<Box<[Expr; 3]>>)>,
        except: Vec<(FaceRef, Expr)>,
        wall: Expr,
    },
    Loft {
        op: crate::ir::Boolean,
        name: String,
        sections: Vec<String>,
        to: Option<Box<[Expr; 3]>>,
    },
    Parameter(Box<Binding>),
    Tube {
        coil: Option<Box<Coil>>,
        spline: bool,
        wall: Option<Expr>,
        name: String,
        points: Vec<[Expr; 3]>,
        station_formula: Option<Box<Expr>>,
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
    #[cfg(feature = "experimental")]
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
    Line([Coord; 2]),
}
#[derive(Debug, PartialEq)]
pub struct SweepDecl {
    pub draft: Option<Expr>,
    pub wrap: Option<WrapTargetExpr>,
    pub helix: Option<(Expr, Expr, CoilAxis, bool)>,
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
    Function(Vec<String>, std::sync::Arc<Expr>),
    List(Vec<Expr>),
    Triple(Box<[Expr; 3]>),
    PointComponent(String, std::sync::Arc<Vec<Expr>>),
    WorldPoints(Vec<[Expr; 3]>),
    Grid(Vec<Vec<[Expr; 3]>>),
    PlotGrid(Box<[(String, [Expr; 3]); 2]>, Box<[Expr; 3]>),
    SewPlotRows(Box<(String, [Expr; 3])>, Vec<[Expr; 3]>),
    Pattern(Box<Transform>),
    Formula(Vec<String>, Box<Profile>),
    Points(Vec<Coord>),
    Number(f64),
    Quantity(f64, Unit),
    /// Both parses of a compact deg/s expression, resolved in scalar scope.
    RateOrDivision {
        rate: Box<Expr>,
        division: crate::Result<Box<Expr>>,
    },
    Call(String, Vec<Expr>),
    Select(Vec<Expr>, std::sync::Arc<Expr>),
    Index(String, Box<Expr>),
    IndexComponent(String, Box<Expr>, Box<Expr>),
    IndexedCoordinate(String, std::sync::Arc<Expr>, usize),
    TripleComponent(String, usize),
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
pub enum PmiTargetExpr {
    Named(FaceRef),
    Near {
        feature: String,
        role: Option<String>,
        point: Box<[Expr; 3]>,
    },
}
#[derive(Debug, PartialEq)]
pub struct Requirement {
    pub name: String,
    pub target: PmiTargetExpr,
    pub kind: RequirementKind,
}
#[derive(Debug, PartialEq)]
pub enum RequirementKind {
    Datum,
    Fit(String),
    PlusMinus {
        plus: Expr,
        minus: Expr,
    },
    Position {
        within: Expr,
        datum: String,
        secondary_datum: Option<String>,
    },
    Flatness {
        within: Expr,
    },
    Thread {
        spec: String,
        class: Option<String>,
        hand: Option<bool>,
        length: Option<Expr>,
    },
}

#[derive(Debug, PartialEq, Clone, Copy)]
pub enum Unit {
    Mm,
    Cm,
    Metre,
    Inch,
    Mm2,
    Mm3,
    Cm3,
    Ml,
    Litre,
    Degree,
    DegreePerSecond,
    Radian,
    Gram,
    Kilogram,
    Newton,
    NewtonMetre,
    NewtonPerMm,
    NewtonPerMetre,
    NewtonMetrePerDeg,
    NewtonMetrePerRad,
}
#[derive(Debug, PartialEq)]
pub struct FrameDecl {
    pub name: String,
    pub definition: Placement,
}
#[derive(Debug, PartialEq)]
pub enum FacePlacementPoints {
    Coordinates(Vec<Expr>),
    Collection(Box<Transform>),
}
#[derive(Debug, PartialEq)]
pub enum Placement {
    Track(String),
    Spin {
        seed: Box<Placement>,
        count: Expr,
        axis: usize,
        step: Option<Box<Expr>>,
    },
    Explicit {
        origin: Box<[Expr; 3]>,
        z: Box<[Expr; 3]>,
        x: Option<Box<[Expr; 3]>>,
    },
    Face {
        x: Option<Box<[Expr; 3]>>,
        support: FaceRef,
        near: Option<Box<[Expr; 3]>>,
        at: FacePlacementPoints,
    },
    AxisUnion {
        holes: Vec<String>,
        support: FaceRef,
    },
    Axis {
        hole: String,
        support: FaceRef,
        counterbore_index: Option<usize>,
        near: Option<Box<[Expr; 3]>>,
        x: Option<Box<[Expr; 3]>>,
    },
}
