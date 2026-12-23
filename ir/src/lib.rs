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
    pub plane: Plane,
    /// Lower sweep coordinate along the sketch normal, in mm.
    pub base: f64,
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
#[derive(Debug)]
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
