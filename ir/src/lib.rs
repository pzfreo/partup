//! Evaluated design in mm, degrees and grams. Contains no kernel handles or syntax nodes.
//! A named through-hole is an operation on the extrusion, distinct from a profile void.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParameterType {
    Length,
    Angle,
    Count,
    Ratio,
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
    pub targeted_colors: Vec<(Vec<String>, String)>,
    pub center_of_mass_mm: Option<[f64; 3]>,
    pub mass_g: Option<f64>,
    pub bought: bool,
    pub alternative_bought: bool,
    pub designation: Option<String>,
    /// Primary route first, followed by alternatives in declaration order.
    pub routes: Vec<Route>,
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
pub struct PathRun {
    pub points: Vec<Point>,
    pub smooth_start: bool,
    pub smooth_end: bool,
}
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
}
/// Backward-compatible access to the original sweep's fields.
impl std::ops::Deref for Model {
    type Target = SweepFeature;
    fn deref(&self) -> &Self::Target {
        &self.first
    }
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
#[derive(Debug, Clone, PartialEq)]
pub enum Motion {
    StepStock(std::sync::Arc<[u8]>, Option<Box<Frame>>),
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
    Wrap(String),
    Imported(Box<Model>),
    Path {
        frame: Frame,
        points: Vec<[f64; 3]>,
        bend: Option<f64>,
    },
    Placed(Frame),
    /// Drill floor at base, extended outwards to clear the whole stock.
    PlacedBore(Frame),
    PlacedLoft {
        sections: Vec<(Frame, Section)>,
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
    pub motion: Motion,
    pub op: Boolean,
    pub support: Option<String>,
}
#[derive(Debug, Clone, PartialEq)]
pub struct DrillPattern {
    /// Interior world point selecting a single cap fragment before drilling.
    pub witness: Option<[f64; 3]>,
    /// Explicit entry plane for local centres, otherwise use the named cap.
    pub placement: Option<Frame>,
    pub name: String,
    pub support: String,
    pub plane: Plane,
    pub start: f64,
    pub top: bool,
    pub centers: Vec<Point>,
    pub diameter: f64,
    pub depth: Option<f64>,
    pub countersink: Option<f64>,
    pub counterbore: Option<[f64; 2]>,
}
#[derive(Debug, Clone, PartialEq)]
pub enum PatternStep {
    Offsets(Vec<[f64; 3]>),
    Translate([f64; 3]),
    Rotate(usize, f64),
}
#[derive(Debug, Clone, PartialEq)]
pub struct FaceGroup(pub Vec<(String, String)>);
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
    All(String),
    Shared {
        first: String,
        second: String,
        lateral: bool,
        convex: Option<bool>,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub enum Operation {
    DraftCaps {
        name: String,
        caps: Vec<(String, String)>,
        radians: f64,
        neutral_z: f64,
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
        feature: String,
        caps: Vec<String>,
        witnesses: Vec<[f64; 3]>,
        except: Vec<(String, f64)>,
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
        match &self.motion {
            Motion::Limbs(..) | Motion::Sculpt { .. } | Motion::Mesh(_) => true,
            Motion::Imported(m) => m.uses_facets(),
            _ => self
                .following
                .iter()
                .any(|op| matches!(op,Operation::CutTool{tool,..} if tool.uses_facets())),
        }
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
}
#[derive(Debug, Clone, PartialEq)]
pub struct DatumFace {
    pub feature: String,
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

pub type Point = [f64; 2];
/// Oriented boundaries, outer first and subsequent loops clockwise.
pub type Island = Vec<Vec<Edge>>;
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
    pub centroid: [f64; 3],
    pub volume: f64,
    pub diameters: Vec<f64>,
    pub solids: usize,
}
impl Model {
    /// Integrate signed triangles plus the segment between each arc and its chord.
    pub fn measurements(&self) -> Measurements {
        if let Some(m) = &self.evaluated {
            return m.clone();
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
        match &self.section {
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
            | Section::NotchedRect(..)
            | Section::RectUnion(..)
            | Section::EllipticRegion { .. } => {
                unreachable!("measurements require a built model")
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
        Measurements {
            volume: area * self.height,
            centroid: self
                .plane
                .world(moment.map(|v| v / area), self.base + self.height / 2.),
            dimensions: self
                .plane
                .world([hi[0] - lo[0], hi[1] - lo[1]], self.height)
                .map(f64::abs),
            diameters,
            solids,
        }
    }
}
pub mod precise;
