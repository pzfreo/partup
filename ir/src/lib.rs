//! Evaluated design in mm, degrees and grams. Contains no kernel handles or syntax nodes.
//! A named through-hole is an operation on the extrusion, distinct from a profile void.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParameterType {
    Length,
    Angle,
    AngularSpeed,
    Count,
    Ratio,
    Mass,
    Area,
    Volume,
}
impl ParameterType {
    /// Stable wire-format name used in CLI JSON output and diagnostics.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Length => "Length",
            Self::Angle => "Angle",
            Self::AngularSpeed => "AngularSpeed",
            Self::Count => "Count",
            Self::Ratio => "Ratio",
            Self::Mass => "Mass",
            Self::Area => "Area",
            Self::Volume => "Volume",
        }
    }
}
impl std::fmt::Display for ParameterType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// A circular track in world coordinates, with no implied follower pose.
#[derive(Debug, Clone, PartialEq)]
pub struct CircularTrack {
    pub sketch: String,
    pub center_mm: [f64; 3],
    pub normal: [f64; 3],
    pub radius_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Metadata {
    pub tracks: std::collections::BTreeMap<String, CircularTrack>,
    /// Named scalar angular-rate bindings in degrees per second.
    pub angular_speeds_deg_per_s: std::collections::BTreeMap<String, f64>,
    /// Direct text profiles indexed by sketch and profile, with their face and literal.
    pub lettering: std::collections::BTreeMap<String, (String, String)>,
    /// Declared internal thread by feature. The solid contains the pilot only.
    pub threads: std::collections::BTreeMap<String, String>,
    pub material: Option<Material>,
    /// Future material intent, separate from the current material and explicit mass.
    pub planned_material: Option<Material>,
    pub color: Option<String>,
    /// World-space witnesses in mm keyed by (colour declaration, target) indices
    /// in targeted_colors. Metadata only, without selecting or colouring STEP faces.
    pub color_points_mm: std::collections::BTreeMap<(usize, usize), [f64; 3]>,
    /// Evaluated generating face labels for indexed side colors, keyed by target.
    pub color_side_labels: std::collections::BTreeMap<(usize, usize), Vec<String>>,
    pub targeted_colors: Vec<(Vec<String>, String)>,
    pub center_of_mass_mm: Option<[f64; 3]>,
    pub mass_g: Option<f64>,
    /// A purchased component or stock for the primary fabrication route.
    pub bought: bool,
    /// True when bought stock is processed by the primary manufacturing route.
    pub bought_stock: bool,
    /// Literal procurement note, separate from the designation.
    pub procurement_note: Option<String>,
    pub alternative_bought: bool,
    pub designation: Option<String>,
    /// Primary fabrication route first (unless the component itself is bought),
    /// followed by alternative fabrication routes in declaration order.
    pub routes: Vec<Route>,
    /// Part-level author warnings declared via `warning "..."`.
    pub warnings: Vec<String>,
}
impl Metadata {
    /// Primary fabrication route, if fabrication is the primary procurement intent.
    pub fn primary_route(&self) -> Option<&Route> {
        if self.bought && !self.bought_stock {
            None
        } else {
            self.routes.first()
        }
    }
}
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Material {
    pub name: String,
    pub density_g_mm3: Option<f64>,
    pub modulus_mpa: Option<f64>,
    pub yield_mpa: Option<f64>,
    pub ultimate_mpa: Option<f64>,
}
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Route {
    pub color: Option<String>,
    pub steps: Vec<Process>,
    /// Declared sheet stock thickness in millimetres, specific to this route.
    pub sheet_thickness_mm: Option<f64>,
    pub material: Option<Material>,
    /// Future material intent, separate from the current material and explicit mass.
    pub planned_material: Option<Material>,
    pub label: Option<String>,
    pub warning: Option<String>,
}
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Process {
    pub name: String,
    pub stock: Option<String>,
    pub supports: Option<bool>,
    pub multicolor: Option<bool>,
    pub in_place: Option<bool>,
    pub piece: Option<String>,
    pub process: Option<String>,
    pub walls: Option<u32>,
    pub infill_percent: Option<f64>,
    pub layer_mm: Option<f64>,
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
pub struct Oval {
    pub center: Point,
    pub radii: Point,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ArcRun {
    pub center: Point,
    pub radius: f64,
    pub start: f64,
    pub sweep: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PathRun {
    pub points: Vec<Point>,
    pub smooth_start: bool,
    pub smooth_end: bool,
    /// Use centripetal not-a-knot cubic interpolation for unconstrained open splines
    /// (established for Partdown 3 multi-station path splines).
    pub centripetal: bool,
    /// Optional circular arc geometry when this run represents `arc(...)` in a mixed path.
    pub arc: Option<ArcRun>,
}
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum Section {
    InsetEllipse(Oval, f64),
    OrientedEllipses(Vec<(Oval, f64)>),
    NotchedRect([Point; 2], Oval),
    RectUnion([Point; 2], Oval),
    EllipticRegion {
        outer: Oval,
        inner: Option<Oval>,
        /// Lower and upper corners of the rectangular intersection.
        clip: Option<[Point; 2]>,
    },
    /// A closed boundary. Two points denote a line, longer runs interpolate a cubic.
    SplinePath(Vec<PathRun>),
    /// A closed periodic centripetal (`α = 0.5`) C² cubic spline through cyclic stations.
    PeriodicSpline(Vec<Point>),
    Ellipse {
        center: Point,
        radii: Point,
    },
    Contours(Vec<Island>),
    Rectangle {
        width: f64,
        depth: f64,
        bore: Option<f64>,
    },
    Circle {
        diameter: f64,
    },
}
/// Outcome of a single design-stated or CLI-requested verification check.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckResult {
    pub name: String,
    pub kind: String,
    pub passed: bool,
    pub measured: Option<f64>,
    pub limit: Option<f64>,
    pub unit: Option<String>,
    pub detail: String,
    pub location_mm: Option<[f64; 3]>,
    pub byte: Option<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Model {
    pub metadata: Metadata,
    pub frames: std::collections::BTreeMap<String, Frame>,
    pub frame_sets: std::collections::BTreeMap<String, Vec<Frame>>,
    pub hole: Option<ThroughHole>,
    pub pmi: Requirements,
    pub name: String,
    pub parameters: Vec<Parameter>,
    pub first: SweepFeature,
    pub following: Vec<Operation>,
    pub topology: Topology,
    pub evaluated: Option<Measurements>,
    pub checks: Vec<CheckResult>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boolean {
    Add,
    Cut,
    Intersect,
}
#[derive(Debug, Clone, PartialEq)]
pub struct BoxTool {
    pub half: [f64; 3],
    pub turn: [f64; 3],
    pub at: [f64; 3],
    pub pair: bool,
}
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum SculptOp {
    Paint(Brush),
    Slab {
        section: Box<Section>,
        plane: Plane,
        height: f64,
        radius: f64,
        blend: f64,
    },
    Cut(Vec<BoxTool>, f64),
    SharpCut(Brush),
}
#[derive(Debug, Clone, PartialEq)]
pub struct BrushSlab {
    pub section: Section,
    pub plane: Plane,
    pub height: f64,
    pub radius: f64,
}
#[derive(Debug, Clone, PartialEq)]
pub struct Brush {
    pub origin: [f64; 3],
    pub slab: Option<Box<BrushSlab>>,
    pub pair: bool,
    pub children: Vec<Brush>,
    pub stations: Vec<([f64; 3], [f64; 3])>,
    pub turn: [f64; 3],
    pub by: Option<f64>,
    pub blend: f64,
}
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum Motion {
    StepStock(std::sync::Arc<[u8]>, Option<Box<Frame>>),
    StepStockScaled {
        data: std::sync::Arc<[u8]>,
        origin: Option<Box<Frame>>,
        scale: [f64; 3],
    },
    StepSheet {
        data: std::sync::Arc<[u8]>,
        origin: Option<Box<Frame>>,
        scale: Option<[f64; 3]>,
        thick_front: f64,
        thick_back: f64,
    },
    /// Closed cubic tensor-product surface through parallel sampled rings.
    SewGrid {
        rows: Vec<Vec<[f64; 3]>>,
        periodic_plot: bool,
    },
    /// Smooth interpolating B-spline sheet thickened along its normal.
    CurvedSkin {
        rows: Vec<Vec<[f64; 3]>>,
        thick_front: f64,
        thick_back: f64,
    },
    /// Smooth interpolating B-spline surface cutting stock along `toward`.
    CurvedSurfaceCut {
        rows: Vec<Vec<[f64; 3]>>,
        toward: [f64; 3],
    },
    StepFile(std::sync::Arc<[u8]>, Option<f64>),
    Precision(Box<precise::Precision>),
    /// Brushes, sampling interval and optional rounding of the seed slab.
    Limbs(Vec<SculptOp>, f64, Option<f64>),
    Mesh(Vec<[[f64; 3]; 3]>),
    Sculpt {
        origin: [f64; 3],
        radius: f64,
        center: [f64; 3],
        diameters: [f64; 3],
        blend: f64,
        detail: f64,
    },
    Wrap {
        target: WrapTarget,
        placement: Option<Box<Frame>>,
    },
    Imported(Box<Model>),
    ImportedScaled {
        model: Box<Model>,
        origin: Option<Box<Frame>>,
        scale: Option<[f64; 3]>,
    },
    Path {
        frame: Frame,
        points: Vec<[f64; 3]>,
        bend: Option<f64>,
        spline: bool,
    },
    Placed(Frame),
    /// Drill floor at base, extended outwards to clear the whole stock.
    PlacedBore(Frame),
    PlacedLoft {
        sections: Vec<(Frame, Section)>,
    },
    PlacedPolygonLoft {
        sections: Vec<(Frame, Section)>,
    },
    LoftToPoint {
        frame: Frame,
        apex: [f64; 3],
    },
    Loft {
        sections: Vec<(f64, Section)>,
    },
    Draft {
        placement: Option<Box<Frame>>,
        angle: f64,
        down: bool,
    },
    PlacedThrough(Frame),
    Tube {
        spline: bool,
        bore: Option<f64>,
        points: Vec<[f64; 3]>,
        bend: Option<f64>,
    },
    Helix {
        placement: Option<Box<Frame>>,
        origin: [f64; 3],
        axis: [f64; 3],
        left: bool,
        pitch: f64,
        turns: f64,
    },
    Linear,
    Through,
    Revolve {
        /// Optional sketch basis. Axis coordinates remain local to the sketch.
        placement: Option<Box<Frame>>,
        origin: Point,
        direction: Point,
        radians: f64,
    },
}
#[derive(Debug, Clone, PartialEq)]
pub struct SweepFeature {
    pub feature: String,
    pub sketch: String,
    pub profile: String,
    pub section: Section,
    pub plane: Plane,
    /// Lower linear coordinate or the revolution's sketch offset.
    pub base: f64,
    /// Positive for finite linear sweeps only.
    pub height: f64,
    /// Signed sweep direction relative to the sketch normal (`-1` = `-normal` from `base + height`
    /// toward `base`, `+1` = `+normal` from `base` toward `base + height`, `0` = symmetric/through/other).
    pub sweep_dir: i8,
    pub motion: Motion,
    pub op: Boolean,
    pub support: Option<String>,
}
#[derive(Debug, Clone, PartialEq)]
pub struct DrillPattern {
    /// Interior world point selecting the cap or plane before drilling.
    pub witness: Option<[f64; 3]>,
    /// An unqualified feature or floor witness may select coplanar fragments
    /// owned by that same feature. Named directional witnesses select one face.
    pub coplanar_witness: bool,
    /// Explicit entry plane for local centres, otherwise use the named cap.
    pub placement: Option<Frame>,
    /// A plain depthless drill on an explicit placed frame may use the
    /// opposite half-ray when the normal-directed historical ray has
    /// no stock intersection.
    pub occupied_side: bool,
    pub name: String,
    pub support: String,
    pub plane: Plane,
    pub start: f64,
    pub top: bool,
    pub centers: Vec<Point>,
    pub diameter: f64,
    pub depth: Option<f64>,
    pub countersink: Option<f64>,
    pub countersink_angle_rad: Option<f64>,
    pub counterbore: Option<[f64; 2]>,
}
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum PatternStep {
    Offsets(Vec<[f64; 3]>),
    Translate([f64; 3]),
    Rotate(usize, f64),
}
#[derive(Debug, Clone, PartialEq)]
pub struct FaceGroup(pub Vec<(String, String)>);
#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum EdgeSet<P> {
    Circular(FaceGroup),
    Faces {
        first: FaceGroup,
        second: FaceGroup,
        convex: Option<bool>,
    },
    Near(P),
    Vertical(String),
    Horizontal(String),
    All(String),
    Shared {
        first: String,
        second: String,
        lateral: bool,
        convex: Option<bool>,
    },
}

#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum FaceTarget {
    /// Named feature + role (e.g. `block.start`, `block.end`, `block.top`).
    Named { feature: String, role: String },
    /// Point-picked face on a feature (e.g. `stock.near([x, y, z])`).
    Near { feature: String, point: [f64; 3] },
}

#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum WrapTarget {
    /// Named feature + role (e.g. `stand.sides`, `bore.walls`, `bore.wall`).
    Named { feature: String, role: String },
    /// Resolved profile side/wall face label(s) from `.side(...)` or `.wall(...)`.
    Labels {
        feature: String,
        labels: Vec<String>,
    },
    /// Point-picked face on a feature (`feat.near([x, y, z])`).
    Near { feature: String, point: [f64; 3] },
}

#[non_exhaustive]
#[derive(Debug, Clone, PartialEq)]
pub enum Operation {
    DraftCaps {
        name: String,
        caps: Vec<(String, String)>,
        radians: f64,
        neutral_z: f64,
    },
    /// General face draft about an explicit neutral frame.
    DraftFaces {
        name: String,
        faces: Vec<FaceTarget>,
        radians: f64,
        neutral: Frame,
    },
    /// Direct face offset along outward face normals (without a cutting mask).
    OffsetFaces {
        name: String,
        faces: Vec<FaceTarget>,
        by: f64,
    },
    /// Direct rigid translation of selected faces.
    MoveFaces {
        name: String,
        faces: Vec<FaceTarget>,
        by: [f64; 3],
    },
    /// Direct deletion and healing of selected faces.
    DeleteFaces {
        name: String,
        faces: Vec<FaceTarget>,
    },
    /// Cut a helical thread groove into a cylindrical wall face (or coaxial face set).
    Thread {
        name: String,
        target: FaceTarget,
        from: Option<FaceTarget>,
        pitch: f64,
        left: bool,
        depth: Option<f64>,
        angle_rad: Option<f64>,
        root: Option<f64>,
        turns: Option<f64>,
        starts: usize,
    },
    /// Variable-radius fillet along an edge/chain with ordered (radius, point) stations.
    VariableFillet {
        name: String,
        edges: Vec<EdgeSet<[f64; 3]>>,
        radii: Vec<f64>,
        points: Vec<[f64; 3]>,
    },
    /// Full-round fillet between two flanking faces replacing a middle face.
    FullRound {
        name: String,
        sides: [FaceTarget; 2],
        middle: FaceTarget,
    },
    /// Two-distance or distance-angle chamfer measured along an explicit reference face.
    ChamferAlong {
        name: String,
        edges: Vec<EdgeSet<[f64; 3]>>,
        first: f64,
        second: Option<f64>,
        angle_rad: Option<f64>,
        along: FaceTarget,
    },
    EdgeFinish {
        along: Option<(f64, String, String)>,
        stop_at_ends: bool,
        name: String,
        edges: Vec<EdgeSet<[f64; 3]>>,
        radius: f64,
        fillet: bool,
    },
    SewCut {
        name: String,
        rails: Vec<Vec<[f64; 3]>>,
    },
    Split {
        name: String,
        plane: Plane,
        at: f64,
        positive: bool,
    },
    FrameCut {
        name: String,
        frame: Frame,
    },
    DirectEdit {
        name: String,
        action: String,
        points: Vec<[f64; 3]>,
        values: Vec<f64>,
    },
    /// World-space witnesses on distinct edges of the current body.
    PointFinish {
        name: String,
        points: Vec<[f64; 3]>,
        radius: f64,
        fillet: bool,
    },
    WallFinish {
        name: String,
        base: String,
        cut: String,
        radius: f64,
        fillet: bool,
    },
    CutTool {
        name: String,
        tool: Box<Model>,
        pose: Option<Frame>,
        op: Boolean,
    },
    Pattern {
        name: String,
        inputs: Vec<String>,
        count: usize,
        increment: PatternStep,
    },
    Drill(DrillPattern),
    Mirror {
        name: String,
        inputs: Vec<String>,
        plane: Plane,
    },
    FaceOffset {
        name: String,
        feature: String,
        index: usize,
        near: Option<[f64; 3]>,
        by: f64,
        mask: Box<SweepFeature>,
        down: bool,
    },
    Shell {
        name: String,
        /// Primary/anchor feature for IR history (especially for closed shells with no openings).
        feature: String,
        caps: Vec<(String, String)>,
        witnesses: Vec<(String, [f64; 3])>,
        except: Vec<(String, String, f64)>,
        wall: f64,
    },
    Finish {
        name: String,
        feature: String,
        caps: Vec<String>,
        radius: f64,
        fillet: bool,
    },
    Sweep(Box<SweepFeature>),
    Combine {
        name: String,
        op: Boolean,
        left: String,
        right: String,
    },
}
impl Operation {
    /// Feature name introduced by this operation.
    pub fn feature_name(&self) -> &str {
        match self {
            Self::Drill(d) => &d.name,
            Self::Sweep(f) => &f.feature,
            Self::Pattern { name, .. }
            | Self::Mirror { name, .. }
            | Self::FaceOffset { name, .. }
            | Self::Shell { name, .. }
            | Self::EdgeFinish { name, .. }
            | Self::Finish { name, .. }
            | Self::DirectEdit { name, .. }
            | Self::PointFinish { name, .. }
            | Self::WallFinish { name, .. }
            | Self::DraftCaps { name, .. }
            | Self::DraftFaces { name, .. }
            | Self::OffsetFaces { name, .. }
            | Self::MoveFaces { name, .. }
            | Self::DeleteFaces { name, .. }
            | Self::Thread { name, .. }
            | Self::VariableFillet { name, .. }
            | Self::FullRound { name, .. }
            | Self::ChamferAlong { name, .. }
            | Self::SewCut { name, .. }
            | Self::Split { name, .. }
            | Self::FrameCut { name, .. }
            | Self::CutTool { name, .. }
            | Self::Combine { name, .. } => name,
        }
    }
}
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeLocation {
    pub start: [f64; 3],
    pub end: [f64; 3],
}
/// Stable keys are generating face names or pairs of adjacent face names.
/// Values count surviving fragments, never kernel handles.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Topology {
    pub face_count: usize,
    /// Cylinder radius, unit axis, and closest point on its line to world zero.
    pub cylinders: Vec<[f64; 7]>,
    pub faces: std::collections::BTreeMap<String, usize>,
    pub edges: std::collections::BTreeMap<(String, String), Vec<EdgeLocation>>,
    pub planes: std::collections::BTreeMap<String, Frame>,
    /// Axial extremities for placement only. Face selection still requires uniqueness.
    pub extremities: std::collections::BTreeMap<String, Frame>,
}
impl Topology {
    pub fn face(&self, key: &str) -> Result<(), String> {
        match self.faces.get(key) {
            Some(1) => Ok(()),
            None => Err(format!("missing face {key}")),
            Some(n) => Err(format!("ambiguous face {key}: {n} fragments")),
        }
    }
    pub fn edge(&self, a: &str, b: &str) -> Result<&EdgeLocation, String> {
        let pair = if a < b {
            (a.to_owned(), b.to_owned())
        } else {
            (b.to_owned(), a.to_owned())
        };
        match self.edges.get(&pair).map(Vec::as_slice) {
            Some([edge]) => Ok(edge),
            None => Err(format!("missing edge between {a} and {b}")),
            Some(items) => Err(format!(
                "ambiguous edge between {a} and {b}: {} fragments",
                items.len()
            )),
        }
    }
}
impl Model {
    /// Includes imported mesh stock, which may require sampled reconstruction.
    pub fn uses_facets(&self) -> bool {
        fn motion_uses_facets(motion: &Motion) -> bool {
            match motion {
                Motion::Limbs(..) | Motion::Sculpt { .. } | Motion::Mesh(_) => true,
                Motion::Imported(m) | Motion::ImportedScaled { model: m, .. } => m.uses_facets(),
                _ => false,
            }
        }
        self.sweeps().any(|f| motion_uses_facets(&f.motion))
            || self.following.iter().any(|op| match op {
                Operation::CutTool { tool, .. } => tool.uses_facets(),
                Operation::FaceOffset { mask, .. } => motion_uses_facets(&mask.motion),
                _ => false,
            })
    }
    pub fn sweeps(&self) -> impl Iterator<Item = &SweepFeature> {
        std::iter::once(&self.first).chain(self.following.iter().filter_map(|op| match op {
            Operation::Sweep(f) => Some(f.as_ref()),
            _ => None,
        }))
    }
    pub fn dimensions(&self) -> [f64; 3] {
        self.measurements().dimensions
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cap {
    Top,
    Bottom,
    Start,
    End,
    Front,
}
#[derive(Debug, Clone, PartialEq)]
pub struct DatumFace {
    pub feature: String,
    pub name: String,
    pub cap: Cap,
    pub face_count: usize,
}
#[derive(Debug, Clone, PartialEq)]
pub struct SizeFit {
    pub name: String,
    pub feature: String,
    pub role: String,
    /// Exact interior surface witness for export tagging, when resolved to a single face.
    pub witness: Option<[f64; 3]>,
    pub class: String,
    pub diameter: f64,
    pub internal: bool,
    /// Witness point in mm when selected via `.near(...)` / `.sides.near(...)`.
    pub near: Option<[f64; 3]>,
    /// Resolved cylinder `(axis_point, axis_dir)` in mm for exact face disambiguation.
    pub axis: Option<([f64; 3], [f64; 3])>,
    /// Resolved cylinder axial span `[t_min, t_max]` along `axis_dir` relative to `axis_point`.
    pub axial_span: Option<[f64; 2]>,
    /// True when this size dimension measures linear extrusion thickness across start/end caps.
    pub thickness: bool,
}
#[derive(Debug, Clone, PartialEq)]
pub struct PositionZone {
    pub name: String,
    pub feature: String,
    pub diameter: f64,
    pub bore_diameter: f64,
    pub role: String,
    pub witness: Option<[f64; 3]>,
    /// Primary and optional secondary datum indices in Requirements::datums.
    pub datum: usize,
    pub secondary_datum: Option<usize>,
}
#[derive(Debug, Clone, PartialEq)]
pub struct SizeDeviation {
    pub name: String,
    pub feature: String,
    pub role: String,
    /// Exact interior surface witness for export tagging, when resolved to a single face.
    pub witness: Option<[f64; 3]>,
    pub diameter: f64,
    pub plus: f64,
    pub minus: f64,
    pub internal: bool,
    /// Witness point in mm when selected via `.near(...)` / `.sides.near(...)`.
    pub near: Option<[f64; 3]>,
    /// Resolved cylinder `(axis_point, axis_dir)` in mm for exact face disambiguation.
    pub axis: Option<([f64; 3], [f64; 3])>,
    /// Resolved cylinder axial span `[t_min, t_max]` along `axis_dir` relative to `axis_point`.
    pub axial_span: Option<[f64; 2]>,
    /// True when this size dimension measures linear extrusion thickness across start/end caps.
    pub thickness: bool,
}
#[derive(Debug, Clone, PartialEq)]
pub struct FlatnessZone {
    pub name: String,
    pub feature: String,
    pub cap: Cap,
    pub within: f64,
    pub face_count: usize,
}
#[derive(Debug, Clone, PartialEq)]
pub struct ThreadRequirement {
    pub name: String,
    pub feature: String,
    pub role: String,
    pub spec: String,
    pub class: Option<String>,
    pub left: Option<bool>,
    pub length: Option<f64>,
    pub diameter: f64,
    pub internal: bool,
    pub near: Option<[f64; 3]>,
    pub axis: Option<([f64; 3], [f64; 3])>,
    pub axial_span: Option<[f64; 2]>,
}
/// Declared datums, ISO 286 size fits, bilateral/asymmetric size deviations,
/// positional tolerances, flatness form tolerances, and semantic thread callouts.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Requirements {
    pub datums: Vec<DatumFace>,
    /// Name of the H7 fit declaration on the primary through-hole (legacy accessor).
    pub h7: Option<String>,
    /// All declared ISO 286 size fits (internal bores, external shafts, or extrusion thickness).
    pub fits: Vec<SizeFit>,
    /// Declared plus/minus size tolerances (internal bores, external shafts, or extrusion thickness).
    pub size_deviations: Vec<SizeDeviation>,
    pub position: Option<PositionZone>,
    /// Declared planar flatness form tolerances.
    pub flatness: Vec<FlatnessZone>,
    /// Declared semantic thread callouts on shafts or bores (experimental).
    pub threads: Vec<ThreadRequirement>,
}
impl Requirements {
    pub fn is_empty(&self) -> bool {
        self.datums.is_empty()
            && self.h7.is_none()
            && self.fits.is_empty()
            && self.size_deviations.is_empty()
            && self.position.is_none()
            && self.flatness.is_empty()
            && self.threads.is_empty()
    }
}

pub type Point = [f64; 2];
/// Oriented boundaries, outer first and subsequent loops clockwise.
pub type Island = Vec<Vec<Edge>>;
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub enum Edge {
    Line(Point, Point),
    Arc {
        center: Point,
        radius: f64,
        start: f64,
        sweep: f64,
    },
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Plane {
    Xy,
    Xz,
    Yz,
}
impl Plane {
    pub fn world(self, [u, v]: Point, w: f64) -> [f64; 3] {
        match self {
            Self::Xy => [u, v, w],
            Self::Xz => [u, -w, v],
            Self::Yz => [w, u, v],
        }
    }
    pub fn local(self, [x, y, z]: [f64; 3]) -> [f64; 3] {
        match self {
            Self::Xy => [x, y, z],
            Self::Xz => [x, z, -y],
            Self::Yz => [y, z, x],
        }
    }
}
#[derive(Debug, Clone, PartialEq)]
pub struct Measurements {
    pub dimensions: [f64; 3],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub centroid: [f64; 3],
    pub volume: f64,
    pub diameters: Vec<f64>,
    pub solids: usize,
}
impl Model {
    /// Compute analytical measurements when the model is already evaluated or
    /// its section has a closed-form 2D formula. Returns `None` for unbuilt
    /// specialized sections or degenerate/empty contours.
    pub fn try_measurements(&self) -> Option<Measurements> {
        if let Some(m) = &self.evaluated {
            return Some(m.clone());
        }
        use std::f64::consts::{PI, TAU};
        let mut area = 0.;
        let mut moment = [0.; 2];
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut include = |p: Point| {
            for i in 0..2 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        };
        let mut diameters = vec![];
        let mut solids = 1;
        match &self.first.section {
            Section::Ellipse {
                center: [x, y],
                radii: [a, b],
            } => {
                include([x - a, y - b]);
                include([x + a, y + b]);
                area = PI * a * b;
                moment = [x * area, y * area];
            }
            Section::InsetEllipse(..)
            | Section::OrientedEllipses(_)
            | Section::SplinePath(_)
            | Section::PeriodicSpline(_)
            | Section::NotchedRect(..)
            | Section::RectUnion(..)
            | Section::EllipticRegion { .. } => {
                return None;
            }
            Section::Rectangle { width, depth, bore } => {
                include([-width / 2., -depth / 2.]);
                include([width / 2., depth / 2.]);
                area = width * depth;
                if let Some(d) = bore {
                    area -= PI * d * d / 4.;
                    diameters.push(*d);
                }
            }
            Section::Circle { diameter: d } => {
                include([-d / 2., -d / 2.]);
                include([d / 2., d / 2.]);
                area = PI * d * d / 4.;
            }
            Section::Contours(islands) => {
                solids = islands.len();
                for island in islands {
                    for boundary in island {
                        // Use a nearby triangle origin to avoid cancellation on translated outlines.
                        let origin = match boundary.first() {
                            Some(Edge::Line(a, _)) => *a,
                            Some(Edge::Arc { center, .. }) => *center,
                            None => continue,
                        };
                        for edge in boundary {
                            let (a, b) = match *edge {
                                Edge::Line(a, b) => (a, b),
                                Edge::Arc {
                                    center: c,
                                    radius: r,
                                    start: t,
                                    sweep: s,
                                } => {
                                    let point = |angle: f64| {
                                        [c[0] + r * angle.cos(), c[1] + r * angle.sin()]
                                    };
                                    for k in 0..4 {
                                        let angle = k as f64 * PI / 2.;
                                        if ((angle - t) * s.signum()).rem_euclid(TAU) <= s.abs() {
                                            include(point(angle));
                                        }
                                    }
                                    if (s + TAU).abs() < 1e-8 {
                                        diameters.push(2. * r);
                                    }
                                    let seg = r * r * (s - s.sin()) / 2.;
                                    let mid = t + s / 2.;
                                    let radial = 2. * (r * (s / 2.).sin()).powi(3) / 3.;
                                    area += seg;
                                    moment[0] += seg * c[0] + radial * mid.cos();
                                    moment[1] += seg * c[1] + radial * mid.sin();
                                    (point(t), point(t + s))
                                }
                            };
                            include(a);
                            include(b);
                            let tri = ((a[0] - origin[0]) * (b[1] - origin[1])
                                - (b[0] - origin[0]) * (a[1] - origin[1]))
                                / 2.;
                            area += tri;
                            for i in 0..2 {
                                moment[i] += tri * (a[i] + b[i] + origin[i]) / 3.;
                            }
                        }
                    }
                }
            }
        }
        if let Some(h) = &self.hole {
            let removed = PI * h.diameter.powi(2) / 4.;
            area -= removed;
            for (v, c) in moment.iter_mut().zip(h.center) {
                *v -= removed * c;
            }
            diameters.push(h.diameter);
        }
        if !area.is_finite()
            || area <= 0.
            || !self.first.base.is_finite()
            || !self.first.height.is_finite()
            || lo.iter().chain(&hi).any(|v| !v.is_finite())
        {
            return None;
        }
        let volume = area * self.first.height;
        let centroid = self.first.plane.world(
            moment.map(|v| v / area),
            self.first.base + self.first.height / 2.,
        );
        let p0 = self.first.plane.world(lo, self.first.base);
        let p1 = self
            .first
            .plane
            .world(hi, self.first.base + self.first.height);
        let bbox_min = std::array::from_fn(|k| p0[k].min(p1[k]));
        let bbox_max = std::array::from_fn(|k| p0[k].max(p1[k]));
        let dimensions = self
            .first
            .plane
            .world([hi[0] - lo[0], hi[1] - lo[1]], self.first.height)
            .map(f64::abs);
        if !volume.is_finite()
            || centroid
                .iter()
                .chain(&bbox_min)
                .chain(&bbox_max)
                .chain(&dimensions)
                .any(|v| !v.is_finite())
        {
            return None;
        }
        Some(Measurements {
            volume,
            centroid,
            dimensions,
            bbox_min,
            bbox_max,
            diameters,
            solids,
        })
    }

    /// Integrate signed triangles plus the segment between each arc and its chord.
    /// Returns zeroed measurements when the section requires kernel evaluation
    /// or has no finite non-zero area.
    pub fn measurements(&self) -> Measurements {
        self.try_measurements().unwrap_or(Measurements {
            dimensions: [0.; 3],
            bbox_min: [0.; 3],
            bbox_max: [0.; 3],
            centroid: [0.; 3],
            volume: 0.,
            diameters: vec![],
            solids: 0,
        })
    }
}
pub mod precise;

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{PI, TAU};

    fn sweep(section: Section, plane: Plane, base: f64, height: f64) -> Model {
        Model {
            metadata: Metadata::default(),
            frames: Default::default(),
            frame_sets: Default::default(),
            hole: None,
            pmi: Requirements::default(),
            name: "Test".into(),
            parameters: vec![],
            first: SweepFeature {
                feature: "body".into(),
                sketch: "s".into(),
                profile: "p".into(),
                section,
                plane,
                base,
                height,
                sweep_dir: 0,
                motion: Motion::Linear,
                op: Boolean::Add,
                support: None,
            },
            following: vec![],
            topology: Topology::default(),
            evaluated: None,
            checks: Vec::new(),
        }
    }

    #[test]
    fn plane_world_and_local_are_inverses() {
        for plane in [Plane::Xy, Plane::Xz, Plane::Yz] {
            let p = [3.5, -2.25, 7.75];
            let local = plane.local(p);
            assert_eq!(plane.world([local[0], local[1]], local[2]), p);
        }
    }

    #[test]
    fn topology_face_and_edge_lookup() {
        let mut t = Topology::default();
        t.faces.insert("a.top".into(), 1);
        t.faces.insert("a.split".into(), 2);
        assert!(t.face("a.top").is_ok());
        assert!(t.face("missing").unwrap_err().contains("missing"));
        assert!(t.face("a.split").unwrap_err().contains("ambiguous"));

        let loc = EdgeLocation {
            start: [0., 0., 0.],
            end: [1., 0., 0.],
        };
        t.edges
            .insert(("a.top".into(), "b.side".into()), vec![loc.clone()]);
        assert_eq!(t.edge("a.top", "b.side").unwrap(), &loc);
        assert_eq!(t.edge("b.side", "a.top").unwrap(), &loc);
        assert!(t.edge("a.top", "missing").is_err());
    }

    #[test]
    fn analytic_measurements_cover_primitives_holes_and_arcs() {
        let mut plate = sweep(
            Section::Rectangle {
                width: 10.,
                depth: 6.,
                bore: None,
            },
            Plane::Xy,
            1.,
            4.,
        );
        plate.hole = Some(ThroughHole {
            name: "h".into(),
            center: [2., 0.],
            diameter: 2.,
        });
        let m = plate.measurements();
        let expected_area = 60. - PI;
        assert!((m.volume - expected_area * 4.).abs() < 1e-10);
        assert_eq!(m.dimensions, [10., 6., 4.]);
        assert_eq!(m.bbox_min, [-5., -3., 1.]);
        assert_eq!(m.bbox_max, [5., 3., 5.]);
        assert!((m.centroid[0] - (-2. * PI / expected_area)).abs() < 1e-10);
        assert!((m.centroid[2] - 3.).abs() < 1e-10);
        assert_eq!(m.diameters, vec![2.]);

        // Semicircle in contours checks arc segment area and centroid moment.
        let semi = sweep(
            Section::Contours(vec![vec![vec![
                Edge::Line([-2., 0.], [2., 0.]),
                Edge::Arc {
                    center: [0., 0.],
                    radius: 2.,
                    start: 0.,
                    sweep: PI,
                },
            ]]]),
            Plane::Xy,
            0.,
            3.,
        );
        let sm = semi.measurements();
        assert!((sm.volume - 6. * PI).abs() < 1e-10);
        assert!((sm.centroid[1] - 8. / (3. * PI)).abs() < 1e-10);
        assert_eq!(sm.dimensions, [4., 2., 3.]);

        // Clockwise full circular hole records diameter.
        let ring = sweep(
            Section::Contours(vec![vec![
                vec![Edge::Arc {
                    center: [0., 0.],
                    radius: 4.,
                    start: 0.,
                    sweep: TAU,
                }],
                vec![Edge::Arc {
                    center: [0., 0.],
                    radius: 1.,
                    start: 0.,
                    sweep: -TAU,
                }],
            ]]),
            Plane::Xz,
            0.,
            2.,
        );
        let rm = ring.measurements();
        assert!((rm.volume - 30. * PI).abs() < 1e-10);
        assert_eq!(rm.diameters, vec![2.]);
        assert_eq!(rm.dimensions, [8., 2., 8.]);
        assert_eq!(rm.bbox_min, [-4., -2., -4.]);
        assert_eq!(rm.bbox_max, [4., 0., 4.]);
    }

    #[test]
    fn unbuilt_specialized_and_empty_sections_return_finite_zero_measurements() {
        let specialized = sweep(Section::OrientedEllipses(vec![]), Plane::Xy, 0., 5.);
        assert_eq!(specialized.try_measurements(), None);
        let sm = specialized.measurements();
        assert_eq!(sm.volume, 0.);
        assert_eq!(sm.solids, 0);
        assert!(sm.dimensions.iter().all(|v| v.is_finite() && *v == 0.));
        assert!(sm.centroid.iter().all(|v| v.is_finite() && *v == 0.));
        assert!(sm.bbox_min.iter().all(|v| v.is_finite() && *v == 0.));
        assert!(sm.bbox_max.iter().all(|v| v.is_finite() && *v == 0.));

        let empty_contours = sweep(Section::Contours(vec![]), Plane::Xy, 0., 5.);
        assert_eq!(empty_contours.try_measurements(), None);
        let em = empty_contours.measurements();
        assert_eq!(em.volume, 0.);
        assert_eq!(em.solids, 0);
        assert!(em.dimensions.iter().all(|v| v.is_finite()));
        assert!(em.centroid.iter().all(|v| v.is_finite()));

        // Non-empty contour with finite bounds but zero signed area.
        let zero_area = sweep(
            Section::Contours(vec![vec![vec![
                Edge::Line([0., 0.], [5., 0.]),
                Edge::Line([5., 0.], [0., 0.]),
            ]]]),
            Plane::Xy,
            0.,
            5.,
        );
        assert_eq!(zero_area.try_measurements(), None);
        let zm = zero_area.measurements();
        assert_eq!(zm.volume, 0.);
        assert!(zm.centroid.iter().all(|v| v.is_finite()));

        // Negative net area (oversized bore) is also rejected safely.
        let negative_area = sweep(
            Section::Rectangle {
                width: 2.,
                depth: 2.,
                bore: Some(10.),
            },
            Plane::Xy,
            0.,
            5.,
        );
        assert_eq!(negative_area.try_measurements(), None);
        assert_eq!(negative_area.measurements().volume, 0.);
    }

    #[test]
    fn parameter_type_wire_names_and_uses_facets_following_sweeps() {
        assert_eq!(ParameterType::Length.as_str(), "Length");
        assert_eq!(ParameterType::Angle.as_str(), "Angle");
        assert_eq!(ParameterType::Count.as_str(), "Count");
        assert_eq!(ParameterType::Ratio.as_str(), "Ratio");
        assert_eq!(ParameterType::Mass.as_str(), "Mass");
        assert_eq!(ParameterType::Volume.as_str(), "Volume");
        assert_eq!(format!("{}", ParameterType::Length), "Length");

        let mut m = sweep(
            Section::Rectangle {
                width: 10.,
                depth: 10.,
                bore: None,
            },
            Plane::Xy,
            0.,
            5.,
        );
        assert!(!m.uses_facets());
        m.following.push(Operation::Sweep(Box::new(SweepFeature {
            feature: "mesh_add".into(),
            sketch: String::new(),
            profile: String::new(),
            section: Section::Rectangle {
                width: 1.,
                depth: 1.,
                bore: None,
            },
            plane: Plane::Xy,
            base: 0.,
            height: 1.,
            sweep_dir: 0,
            motion: Motion::Mesh(vec![]),
            op: Boolean::Add,
            support: None,
        })));
        assert!(m.uses_facets());
    }
}
