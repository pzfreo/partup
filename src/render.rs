//! Deterministic, headless orthographic preview with multi-view presets and
//! optional half-space section clipping. All distances are in model units until
//! the projection is fitted to the image.
use crate::{Error, Result};
use flate2::{Compression, write::ZlibEncoder};
use springrep::{math::Vec3, mesh, topo::Brep};
use std::io::Write;

const SIZE: usize = 768;
const PANEL_SIZE: usize = SIZE / 2;
const BG: [u8; 3] = [246, 248, 250];
const WHITE_BG: [u8; 3] = [255, 255, 255];
const OUTLINE: [u8; 3] = [26, 57, 82];
const LINE_ART_INK: [u8; 3] = [20, 32, 46];
const LINE_ART_CAP: [u8; 3] = [234, 238, 242];
const HIDDEN_SHADED_RGB: [u8; 3] = [110, 128, 146];
const HIDDEN_LINE_ART_RGB: [u8; 3] = [148, 158, 170];
const GRID_MINOR_RGB: [u8; 3] = [224, 230, 236];
const GRID_AXIS_RGB: [u8; 3] = [188, 198, 210];
const SURFACE_RGB: [f64; 3] = [91., 171., 217.];
const CUT_RGB: [f64; 3] = [214., 128., 84.];
const BACKFACE_RGB: [f64; 3] = [68., 118., 150.];
const DIFF_UNCHANGED_RGB: [f64; 3] = [178., 185., 194.];
const DIFF_ADDED_RGB: [f64; 3] = [44., 178., 110.];
const DIFF_REMOVED_RGB: [f64; 3] = [224., 72., 66.];
const DIFF_REMOVED_GHOST_RGB: [f64; 3] = [232., 102., 94.];
const BORDER_RGB: [u8; 3] = [180, 190, 200];
const LABEL_RGB: [u8; 3] = [44, 62, 80];

/// Deterministic, colourblind-aware CAD categorical palette (0..=255 RGB) for
/// distinguishing components in multi-component assembly previews.
pub(crate) const ASSEMBLY_PALETTE: [[f64; 3]; 10] = [
    [91., 162., 214.],  // slate blue
    [230., 159., 72.],  // warm amber
    [76., 178., 154.],  // sage teal
    [216., 104., 92.],  // terracotta coral
    [152., 126., 208.], // soft violet
    [208., 184., 96.],  // sand ochre
    [72., 186., 212.],  // cerulean cyan
    [206., 112., 156.], // rose berry
    [136., 176., 94.],  // olive moss
    [144., 156., 172.], // cool pewter
];

/// Parse a Partdown hex (`#RRGGBB` / `#RGB`) or common named colour into linear
/// `[r, g, b]` in `0.0..=1.0`.
pub(crate) fn parse_color_rgb(spec: &str) -> Option<[f64; 3]> {
    let s = spec.trim();
    if let Some(hex) = s.strip_prefix('#') {
        if hex.len() == 6 && hex.is_ascii() {
            let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
            let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
            let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
            return Some([r as f64 / 255.0, g as f64 / 255.0, b as f64 / 255.0]);
        }
        if hex.len() == 3 && hex.is_ascii() {
            let r = u8::from_str_radix(&hex[0..1], 16).ok()? * 17;
            let g = u8::from_str_radix(&hex[1..2], 16).ok()? * 17;
            let b = u8::from_str_radix(&hex[2..3], 16).ok()? * 17;
            return Some([r as f64 / 255.0, g as f64 / 255.0, b as f64 / 255.0]);
        }
        return None;
    }
    let rgb = match s.to_ascii_lowercase().as_str() {
        "red" => [214, 69, 65],
        "green" => [68, 168, 96],
        "blue" => [66, 135, 214],
        "yellow" => [236, 204, 68],
        "orange" => [234, 140, 56],
        "amber" => [230, 159, 72],
        "purple" | "violet" => [148, 108, 206],
        "cyan" => [64, 186, 212],
        "teal" => [56, 158, 148],
        "sage" => [124, 168, 138],
        "magenta" => [198, 78, 162],
        "pink" => [226, 132, 168],
        "coral" => [216, 104, 92],
        "white" => [242, 244, 246],
        "black" => [34, 38, 44],
        "gray" | "grey" => [138, 144, 152],
        "slate" => [102, 124, 148],
        "silver" | "aluminum" | "aluminium" => [186, 194, 202],
        "steel" => [142, 154, 166],
        "titanium" => [132, 138, 146],
        "gold" => [218, 180, 68],
        "brass" => [202, 166, 78],
        "bronze" => [174, 122, 68],
        "copper" => [196, 114, 78],
        "brown" => [138, 92, 62],
        "sand" => [208, 184, 128],
        "navy" => [44, 74, 128],
        "indigo" => [82, 92, 184],
        "olive" => [128, 148, 72],
        "lime" => [148, 198, 68],
        "maroon" => [138, 48, 56],
        _ => return None,
    };
    Some([
        rgb[0] as f64 / 255.0,
        rgb[1] as f64 / 255.0,
        rgb[2] as f64 / 255.0,
    ])
}

/// Camera preset for deterministic orthographic previews.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum RenderView {
    #[default]
    Iso,
    IsoBack,
    IsoBottom,
    Front,
    Back,
    Right,
    Left,
    Top,
    Bottom,
    Sheet,
}

impl RenderView {
    pub fn parse(spec: &str) -> Result<Self> {
        match spec.trim() {
            "iso" => Ok(Self::Iso),
            "iso-back" => Ok(Self::IsoBack),
            "iso-bottom" => Ok(Self::IsoBottom),
            "front" => Ok(Self::Front),
            "back" => Ok(Self::Back),
            "right" => Ok(Self::Right),
            "left" => Ok(Self::Left),
            "top" => Ok(Self::Top),
            "bottom" => Ok(Self::Bottom),
            "sheet" => Ok(Self::Sheet),
            _ => Err(Error::usage(format!(
                "unknown view '{spec}' (expected iso, iso-back, iso-bottom, front, back, right, left, top, bottom, or sheet)"
            ))),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Iso => "iso",
            Self::IsoBack => "iso-back",
            Self::IsoBottom => "iso-bottom",
            Self::Front => "front",
            Self::Back => "back",
            Self::Right => "right",
            Self::Left => "left",
            Self::Top => "top",
            Self::Bottom => "bottom",
            Self::Sheet => "sheet",
        }
    }

    pub fn is_orthographic(self) -> bool {
        matches!(
            self,
            Self::Front | Self::Back | Self::Right | Self::Left | Self::Top | Self::Bottom
        )
    }

    fn camera(self) -> (Vec3, Vec3) {
        match self {
            Self::Iso => (Vec3::new(4., -6., 4.), Vec3::new(6., 4., 0.)),
            Self::IsoBack => (Vec3::new(-4., 6., 4.), Vec3::new(-6., -4., 0.)),
            Self::IsoBottom => (Vec3::new(4., -6., -4.), Vec3::new(6., 4., 0.)),
            Self::Front => (Vec3::new(0., -1., 0.), Vec3::new(1., 0., 0.)),
            Self::Back => (Vec3::new(0., 1., 0.), Vec3::new(-1., 0., 0.)),
            Self::Right => (Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.)),
            Self::Left => (Vec3::new(-1., 0., 0.), Vec3::new(0., -1., 0.)),
            Self::Top => (Vec3::new(0., 0., 1.), Vec3::new(1., 0., 0.)),
            Self::Bottom => (Vec3::new(0., 0., -1.), Vec3::new(-1., 0., 0.)),
            Self::Sheet => Self::Iso.camera(),
        }
    }
}

/// Principal world axis for section clipping and slicing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClipAxis {
    X,
    Y,
    Z,
}

impl ClipAxis {
    pub fn parse(spec: &str) -> Result<Self> {
        match spec.trim() {
            "x" => Ok(Self::X),
            "y" => Ok(Self::Y),
            "z" => Ok(Self::Z),
            _ => Err(Error::usage(format!(
                "invalid axis '{spec}' (expected x, y, or z)"
            ))),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::X => "x",
            Self::Y => "y",
            Self::Z => "z",
        }
    }

    /// Labels of the two perpendicular axes in canonical order.
    pub fn plane_axes(self) -> [&'static str; 2] {
        match self {
            Self::X => ["y", "z"],
            Self::Y => ["x", "z"],
            Self::Z => ["x", "y"],
        }
    }

    fn coord(self, p: Vec3) -> f64 {
        match self {
            Self::X => p.x,
            Self::Y => p.y,
            Self::Z => p.z,
        }
    }

    fn cross_coords(self, p: Vec3) -> [f64; 2] {
        match self {
            Self::X => [p.y, p.z],
            Self::Y => [p.x, p.z],
            Self::Z => [p.x, p.y],
        }
    }
}

/// One cross-section measurement along a principal world axis.
#[derive(Debug, Clone, PartialEq)]
pub struct CrossSection {
    /// Coordinate in mm along the sliced axis.
    pub station_mm: f64,
    /// Cross-section area in mm².
    pub area_mm2: f64,
    /// 2D bounding-box extents in mm along the two perpendicular axes
    /// (`[y, z]` for X, `[x, z]` for Y, `[x, y]` for Z).
    pub extents_mm: [f64; 2],
}

/// Default number of stations for `--slices <axis>`.
pub const DEFAULT_SLICE_COUNT: usize = 11;

/// Parse `<axis>[:<count>]` for `partup info --slices`.
pub fn parse_slice_spec(spec: &str) -> Result<(ClipAxis, usize)> {
    let s = spec.trim();
    match s.split_once(':') {
        Some((axis_str, count_str)) => {
            let axis = ClipAxis::parse(axis_str)?;
            let count = count_str
                .parse::<usize>()
                .ok()
                .filter(|&n| (1..=512).contains(&n))
                .ok_or_else(|| {
                    Error::usage(format!(
                        "invalid slice count in '{spec}' (expected integer in 1..=512)"
                    ))
                })?;
            Ok((axis, count))
        }
        None => Ok((ClipAxis::parse(s)?, DEFAULT_SLICE_COUNT)),
    }
}

pub(crate) fn slice_profile(
    body: &Brep,
    axis: ClipAxis,
    count: usize,
) -> Result<Vec<CrossSection>> {
    Ok(slice_profile_report(body, axis, count)?.0)
}

pub(crate) fn slice_profile_report(
    body: &Brep,
    axis: ClipAxis,
    count: usize,
) -> Result<(Vec<CrossSection>, Vec<String>)> {
    if !(1..=512).contains(&count) {
        return Err(Error::usage("slice count must be in 1..=512"));
    }
    let bb = springrep::measure::bbox(body);
    let lo = axis.coord(bb.min);
    let hi = axis.coord(bb.max);
    let span = hi - lo;
    if !(span.is_finite() && span > 0.) {
        return Err(Error::render("empty solid extent along slice axis"));
    }
    let mesh = tessellate_body_with_fallback(body)?;
    let (vertices, triangles, mut warnings) = (mesh.positions, mesh.triangles, mesh.warnings);
    if !warnings.is_empty() {
        warnings.push(
            "slice cross-section areas used fallback tessellation and may be approximate".into(),
        );
    }
    let eps = span * 1e-4;
    let mut stations = Vec::with_capacity(count);
    for i in 0..count {
        let station = if count == 1 {
            (lo + hi) * 0.5
        } else {
            let t = i as f64 / (count - 1) as f64;
            (lo + eps) + t * (span - 2. * eps)
        };
        stations.push(station);
    }
    Ok((
        mesh_sections(&vertices, &triangles, axis, &stations),
        warnings,
    ))
}

// Visit each triangle in mesh order so each station retains the full scan's
// summation order. Only the accumulators scale with the number of stations.
fn mesh_sections(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    axis: ClipAxis,
    stations: &[f64],
) -> Vec<CrossSection> {
    let mut plane = ClipPlane {
        axis,
        offset: 0.,
        keep_negative: true,
    };
    let basis = plane.plane_basis();
    let mut sections = vec![SectionSum::default(); stations.len()];
    for tri in triangles {
        let v = tri.map(|i| vertices[i as usize]);
        let [a, b, c] = v.map(|p| axis.coord(p));
        // Strictly negative distances are inside. A crossing therefore
        // needs min < station <= max, including duplicate rounded stations.
        let low = a.min(b).min(c);
        let high = a.max(b).max(c);
        if low == high {
            continue;
        }
        let start = stations.partition_point(|&s| s <= low);
        let end = stations.partition_point(|&s| s <= high);
        for i in start..end {
            plane.offset = stations[i];
            if let Some((segment, points)) = slice_triangle(v, plane, basis) {
                sections[i].add(axis, segment, points);
            }
        }
    }
    sections
        .into_iter()
        .zip(stations)
        .map(|(sum, &station)| sum.finish(station))
        .collect()
}

#[derive(Clone, Default)]
struct SectionSum {
    twice_area: f64,
    bounds: Option<([f64; 2], [f64; 2])>,
}
impl SectionSum {
    fn add(&mut self, axis: ClipAxis, (a, b): Segment2, points: [Vec3; 2]) {
        self.twice_area += a[0] * b[1] - a[1] * b[0];
        for p in points {
            let uv = axis.cross_coords(p);
            let (lo, hi) = self.bounds.get_or_insert((uv, uv));
            for k in 0..2 {
                lo[k] = lo[k].min(uv[k]);
                hi[k] = hi[k].max(uv[k]);
            }
        }
    }
    fn finish(self, station_mm: f64) -> CrossSection {
        let area = self.twice_area * 0.5;
        CrossSection {
            station_mm,
            area_mm2: if area > 0. { area } else { 0. },
            extents_mm: self
                .bounds
                .map_or([0.; 2], |(lo, hi)| [hi[0] - lo[0], hi[1] - lo[1]]),
        }
    }
}

/// Half-space section clipping plane along a world axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClipPlane {
    /// Principal world axis.
    pub axis: ClipAxis,
    /// Plane coordinate in mm along `axis`.
    pub offset: f64,
    /// When `true` (default), keep `p[axis] <= offset` so the cut face faces `+axis`.
    /// When `false`, keep `p[axis] >= offset` so the cut face faces `-axis`.
    pub keep_negative: bool,
}

impl ClipPlane {
    pub fn parse(spec: &str) -> Result<Self> {
        let s = spec.trim();
        let (keep_negative, rest) = if let Some(r) = s.strip_prefix('-') {
            (false, r)
        } else if let Some(r) = s.strip_prefix('+') {
            (true, r)
        } else {
            (true, s)
        };
        let (axis_str, offset) = match rest.split_once('=') {
            Some((a, val)) => {
                let n = val
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite())
                    .ok_or_else(|| Error::usage(format!("invalid clip offset in '{spec}'")))?;
                (a, if n == 0.0 { 0.0 } else { n })
            }
            None => (rest, 0.0),
        };
        let axis = match axis_str {
            "x" => ClipAxis::X,
            "y" => ClipAxis::Y,
            "z" => ClipAxis::Z,
            _ => {
                return Err(Error::usage(format!(
                    "invalid clip spec '{spec}' (expected [+-]x|y|z[=<mm>])"
                )));
            }
        };
        Ok(Self {
            axis,
            offset,
            keep_negative,
        })
    }

    pub fn to_spec(self) -> String {
        let axis = self.axis.as_str();
        let sign = if self.keep_negative { "" } else { "-" };
        if self.offset == 0.0 {
            format!("{sign}{axis}")
        } else {
            format!("{sign}{axis}={}", self.offset)
        }
    }

    /// Outward normal pointing out of the kept half-space (from kept to discarded).
    fn normal(self) -> Vec3 {
        let s = if self.keep_negative { 1. } else { -1. };
        match self.axis {
            ClipAxis::X => Vec3::new(s, 0., 0.),
            ClipAxis::Y => Vec3::new(0., s, 0.),
            ClipAxis::Z => Vec3::new(0., 0., s),
        }
    }

    /// Signed distance positive on the discarded side, `<= 0` on the kept side.
    fn signed_distance(self, p: Vec3) -> f64 {
        let coord = self.axis.coord(p);
        if self.keep_negative {
            coord - self.offset
        } else {
            self.offset - coord
        }
    }

    /// Flip the half-space orientation across the same plane.
    fn flipped(self) -> Self {
        Self {
            axis: self.axis,
            offset: self.offset,
            keep_negative: !self.keep_negative,
        }
    }

    /// Orthonormal 2D basis `(e1, e2)` on the plane such that `e1 × e2 = normal`.
    fn plane_basis(self) -> (Vec3, Vec3) {
        let n = self.normal();
        let (e1, e2) = match self.axis {
            ClipAxis::X => (Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)),
            ClipAxis::Y => (Vec3::new(0., 0., 1.), Vec3::new(1., 0., 0.)),
            ClipAxis::Z => (Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.)),
        };
        if e1.cross(e2).dot(n) > 0. {
            (e1, e2)
        } else {
            (e2, e1)
        }
    }
}

/// Subtractive 2-plane (3/4 quadrant) or 3-plane (7/8 octant) cutaway wedge.
///
/// Removes the intersection of the planes' discarded half-spaces
/// (`∀ plane ∈ planes: plane.signed_distance(p) > 0`), keeping the remaining
/// 270° (3/4) or 7/8 of the solid intact with perpendicular section caps.
#[derive(Debug, Clone, PartialEq)]
pub struct Cutout {
    pub planes: Vec<ClipPlane>,
}

impl Cutout {
    /// Parse a comma-separated list of 2 or 3 perpendicular plane specs
    /// (for example `"+x,-y"`, `"+x=0,-y=0"`, or `"+x,-y,+z=30"`).
    pub fn parse(spec: &str) -> Result<Self> {
        let s = spec.trim();
        if s.is_empty() {
            return Err(Error::usage(
                "invalid cutout spec '' (expected 2 or 3 comma-separated planes on distinct axes, e.g. '+x,-y')",
            ));
        }
        let mut planes = Vec::new();
        for part in s.split(',') {
            let trimmed = part.trim();
            if trimmed.is_empty() {
                return Err(Error::usage(format!(
                    "invalid cutout spec '{spec}' (empty plane entry; expected e.g. '+x,-y')"
                )));
            }
            planes.push(ClipPlane::parse(trimmed)?);
        }
        let cutout = Self { planes };
        cutout.validate_with_spec(Some(spec))?;
        Ok(cutout)
    }

    pub fn to_spec(&self) -> String {
        self.planes
            .iter()
            .map(|p| p.to_spec())
            .collect::<Vec<_>>()
            .join(",")
    }

    fn validate_with_spec(&self, spec: Option<&str>) -> Result<()> {
        let ctx = spec.map(|s| format!(" '{s}'")).unwrap_or_default();
        if !(2..=3).contains(&self.planes.len()) {
            return Err(Error::usage(format!(
                "invalid cutout spec{ctx}: expected 2 or 3 comma-separated planes on distinct axes (got {})",
                self.planes.len()
            )));
        }
        let mut seen = [false; 3];
        for &pl in &self.planes {
            if !pl.offset.is_finite() {
                return Err(Error::usage(format!(
                    "invalid cutout spec{ctx}: non-finite plane offset"
                )));
            }
            let idx = match pl.axis {
                ClipAxis::X => 0,
                ClipAxis::Y => 1,
                ClipAxis::Z => 2,
            };
            if seen[idx] {
                return Err(Error::usage(format!(
                    "invalid cutout spec{ctx}: duplicate axis '{}' (cutout planes must lie on distinct perpendicular axes)",
                    pl.axis.as_str()
                )));
            }
            seen[idx] = true;
        }
        Ok(())
    }

    fn normalized(&self) -> Self {
        Self {
            planes: self
                .planes
                .iter()
                .map(|&p| ClipPlane {
                    offset: if p.offset == 0.0 { 0.0 } else { p.offset },
                    ..p
                })
                .collect(),
        }
    }

    /// True iff `p` lies strictly inside the removed wedge intersection.
    fn removes(&self, p: Vec3) -> bool {
        self.planes.iter().all(|pl| pl.signed_distance(p) > 1e-9)
    }
}

/// Optional close-up camera framing target in world coordinates (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RenderFocus {
    /// Center point and half-extent radius (mm) around a region of interest.
    PointRadius { center: [f64; 3], radius: f64 },
    /// Axis-aligned 3D focus bounding box `[min, max]` in mm.
    Box { min: [f64; 3], max: [f64; 3] },
}

impl RenderFocus {
    /// Construct a point + positive radius focus target.
    pub fn point_radius(center: [f64; 3], radius: f64) -> Result<Self> {
        if !center.iter().all(|c| c.is_finite()) {
            return Err(Error::usage("focus center coordinates must be finite"));
        }
        if !(radius.is_finite() && radius > 0.0) {
            return Err(Error::usage(format!(
                "focus radius must be positive and finite, got {radius}"
            )));
        }
        Ok(Self::PointRadius { center, radius })
    }

    /// Construct an axis-aligned box focus target.
    pub fn from_box(min: [f64; 3], max: [f64; 3]) -> Result<Self> {
        if !min.iter().chain(max.iter()).all(|c| c.is_finite()) {
            return Err(Error::usage("focus box coordinates must be finite"));
        }
        for i in 0..3 {
            if min[i] > max[i] {
                return Err(Error::usage(format!(
                    "focus box min[{}] ({}) exceeds max[{}] ({})",
                    i, min[i], i, max[i]
                )));
            }
        }
        let diag =
            ((max[0] - min[0]).powi(2) + (max[1] - min[1]).powi(2) + (max[2] - min[2]).powi(2))
                .sqrt();
        if !(diag.is_finite() && diag > 0.0) {
            return Err(Error::usage("focus box must have non-zero extent"));
        }
        Ok(Self::Box { min, max })
    }

    /// Parse `X0,Y0,Z0,X1,Y1,Z1` for `partup render --box`.
    pub fn parse_box(spec: &str) -> Result<Self> {
        let parts: Vec<&str> = spec.split(',').collect();
        if parts.len() != 6 {
            return Err(Error::usage(format!(
                "expected X0,Y0,Z0,X1,Y1,Z1 box coordinates, got '{spec}'"
            )));
        }
        let mut vals = [0.0; 6];
        for (slot, part) in vals.iter_mut().zip(parts) {
            *slot = part
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|n| n.is_finite())
                .ok_or_else(|| {
                    Error::usage(format!("invalid box coordinate '{part}' in '{spec}'"))
                })?;
        }
        Self::from_box([vals[0], vals[1], vals[2]], [vals[3], vals[4], vals[5]])
    }

    fn corners(self) -> [Vec3; 8] {
        let (lo, hi) = match self {
            Self::PointRadius { center, radius } => (
                [center[0] - radius, center[1] - radius, center[2] - radius],
                [center[0] + radius, center[1] + radius, center[2] + radius],
            ),
            Self::Box { min, max } => (min, max),
        };
        [
            Vec3::new(lo[0], lo[1], lo[2]),
            Vec3::new(hi[0], lo[1], lo[2]),
            Vec3::new(lo[0], hi[1], lo[2]),
            Vec3::new(hi[0], hi[1], lo[2]),
            Vec3::new(lo[0], lo[1], hi[2]),
            Vec3::new(hi[0], lo[1], hi[2]),
            Vec3::new(lo[0], hi[1], hi[2]),
            Vec3::new(hi[0], hi[1], hi[2]),
        ]
    }
}

/// Options for deterministic orthographic previews.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct RenderOptions {
    pub view: RenderView,
    pub clips: Vec<ClipPlane>,
    /// Optional subtractive 2-plane (3/4 quadrant) or 3-plane (7/8 octant) cutaway wedges.
    pub cutouts: Vec<Cutout>,
    /// Optional close-up camera focus region (with ~15% framing padding).
    pub focus: Option<RenderFocus>,
    /// Optional B-rep feature-edge overlay override.
    /// When `None`, edges are drawn automatically on orthographic views (`front`, `back`,
    /// `right`, `left`, `top`, `bottom`, `sheet`) and in `line_art`/`hidden_lines` modes,
    /// and omitted on default isometric views for backward-compatible output.
    pub edges: Option<bool>,
    /// Draw occluded B-rep feature edges as dashed faint hidden lines.
    pub hidden_lines: bool,
    /// Render crisp white-background technical line art (silhouettes + feature edges)
    /// without shaded surface fill.
    pub line_art: bool,
    /// Draw a calibrated world-space coordinate grid (on orthographic views) and scale bar.
    pub grid: bool,
    /// Optional exact scale in millimetres per output pixel (positive and finite).
    /// When set, overrides auto-fit framing and draws a scale bar.
    pub mm_per_px: Option<f64>,
    /// Visual exploded-view separation factor (`0.0..=10.0`; `0.0` = assembled).
    /// Applies to multi-component assembly previews during rendering only;
    /// never mutates exported STEP or STL geometry.
    pub explode: f64,
    /// Assign deterministic distinct CAD palette colours to uncolored disconnected
    /// outer solids when rendering a multi-solid `.part`, `.step`, or `.stl` model.
    pub color_by_solid: bool,
}

/// Result of rendering a preview image, including any non-fatal fallback warnings.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RenderOutput {
    pub png: Vec<u8>,
    pub warnings: Vec<String>,
}

pub fn render_png(model: &crate::Model) -> Result<Vec<u8>> {
    let solid = crate::step::build(model)?;
    render_model_with(model, &solid, &RenderOptions::default())
}

pub fn render_png_with(model: &crate::Model, options: &RenderOptions) -> Result<Vec<u8>> {
    let solid = crate::step::build(model)?;
    render_model_with(model, &solid, options)
}

#[allow(dead_code)]
pub(crate) fn render(body: &Brep) -> Result<Vec<u8>> {
    render_with(body, &RenderOptions::default())
}

/// Triangle mesh and B-rep feature edges extracted from a [`Preview`] for
/// interactive 3D rendering (for example WebGL or native GPU viewports).
///
/// Vertices are split across distinct B-rep faces so curved surfaces carry
/// smooth per-face area-weighted normals while sharp CAD edges remain crisp.
#[derive(Debug, Clone, PartialEq)]
pub struct PreviewMesh {
    /// Interleaved vertex positions in millimetres (`[x, y, z, ...]`).
    pub positions: Vec<f32>,
    /// Interleaved outward unit vertex normals (`[nx, ny, nz, ...]`), matching `positions`.
    pub normals: Vec<f32>,
    /// Triangle vertex indices (three indices per triangle).
    pub indices: Vec<u32>,
    /// Interleaved B-rep feature-edge endpoints (`[ax, ay, az, bx, by, bz, ...]`).
    pub edges: Vec<f32>,
    /// Non-fatal tessellation fallback warnings, if any.
    pub warnings: Vec<String>,
}

/// Per-component slice of a tessellated [`Preview`] carrying display colour and
/// visual explosion offset without duplicating or mutating base mesh storage.
#[derive(Clone, Debug)]
pub(crate) struct PreviewGroup {
    pub(crate) vertex_range: std::ops::Range<usize>,
    pub(crate) tri_range: std::ops::Range<usize>,
    pub(crate) edge_range: std::ops::Range<usize>,
    /// Optional base surface colour in `0.0..=255.0` RGB. `None` uses default `SURFACE_RGB`/`CUT_RGB`.
    pub(crate) color_rgb: Option<[f64; 3]>,
    /// Translation vector in mm applied at `explode = 1.0`.
    pub(crate) explode_vec: Vec3,
}

/// Input descriptor for one placed component in an assembly preview.
pub(crate) struct AssemblyPreviewPart<'a> {
    pub(crate) body: &'a Brep,
    /// Optional base surface colour in `0.0..=255.0` RGB.
    pub(crate) color_rgb: Option<[f64; 3]>,
    /// Optional per-outer-solid colours in `0.0..=255.0` RGB (for multi-body imported STEP components).
    pub(crate) solid_colors: Vec<Option<[f64; 3]>>,
    /// Optional per-face overriding colours in `0.0..=255.0` RGB (from `targeted_colors` or STEP `face_colours`).
    pub(crate) face_colors: Vec<(springrep::topo::FaceId, [f64; 3])>,
    /// Translation vector in mm applied at `explode = 1.0`.
    pub(crate) explode_vec: Vec3,
}

struct ResolvedRenderColors {
    tri_colors: Option<Vec<Option<[f64; 3]>>>,
    group_colors: Vec<Option<[f64; 3]>>,
}
/// Reuse it across views and clips. Preparing a new solid requires a new
/// preview. Dropping the preview releases its mesh.
pub struct Preview {
    positions: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    face_ranges: Vec<std::ops::Range<usize>>,
    face_colors: Vec<(std::ops::Range<usize>, [f64; 3])>,
    edge_segments: Vec<[Vec3; 2]>,
    groups: Vec<PreviewGroup>,
    warnings: Vec<String>,
}

impl Preview {
    pub(crate) fn into_raw_mesh(self) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        (self.positions, self.triangles)
    }

    /// Render a view from this mesh. Clipping and visual explosion never
    /// mutate this preview or affect later views or STL exports.
    pub fn render_png_with(&self, options: &RenderOptions) -> Result<Vec<u8>> {
        validate_render_options(options)?;
        let (verts_storage, edges_storage);
        let (positions, edge_segments): (&[Vec3], &[[Vec3; 2]]) =
            if options.explode > 0.0 && !self.groups.is_empty() {
                let mut v = self.positions.clone();
                let mut e = self.edge_segments.clone();
                for g in &self.groups {
                    let shift = g.explode_vec * options.explode;
                    if shift.norm() > 0.0 {
                        for p in &mut v[g.vertex_range.clone()] {
                            *p += shift;
                        }
                        for seg in &mut e[g.edge_range.clone()] {
                            seg[0] += shift;
                            seg[1] += shift;
                        }
                    }
                }
                verts_storage = v;
                edges_storage = e;
                (&verts_storage, &edges_storage)
            } else {
                (&self.positions, &self.edge_segments)
            };
        let resolved = self.resolve_colors(options.color_by_solid);
        render_mesh(
            positions,
            &self.triangles,
            resolved.tri_colors.as_deref(),
            &self.groups,
            &resolved.group_colors,
            edge_segments,
            options,
        )
    }

    fn resolve_colors(&self, color_by_solid: bool) -> ResolvedRenderColors {
        let use_solid_palette = color_by_solid && self.groups.len() >= 2;
        let eff_group_colors: Vec<Option<[f64; 3]>> = self
            .groups
            .iter()
            .enumerate()
            .map(|(idx, g)| {
                g.color_rgb.or_else(|| {
                    use_solid_palette.then_some(ASSEMBLY_PALETTE[idx % ASSEMBLY_PALETTE.len()])
                })
            })
            .collect();
        if eff_group_colors.iter().all(Option::is_none) && self.face_colors.is_empty() {
            return ResolvedRenderColors {
                tri_colors: None,
                group_colors: eff_group_colors,
            };
        }
        let mut colors = vec![None; self.triangles.len()];
        for (g, &col) in self.groups.iter().zip(&eff_group_colors) {
            if col.is_none() {
                continue;
            }
            let start = g.tri_range.start.min(colors.len());
            let end = g.tri_range.end.min(colors.len());
            for slot in &mut colors[start..end] {
                *slot = col;
            }
        }
        for (range, rgb) in &self.face_colors {
            let start = range.start.min(colors.len());
            let end = range.end.min(colors.len());
            for slot in &mut colors[start..end] {
                *slot = Some(*rgb);
            }
        }
        ResolvedRenderColors {
            tri_colors: Some(colors),
            group_colors: eff_group_colors,
        }
    }

    /// Return a new [`Preview`] with component meshes visually separated by
    /// `factor` (`0.0..=10.0`). Does not affect the underlying B-rep solid.
    pub fn exploded(&self, factor: f64) -> Result<Self> {
        if !(factor.is_finite() && (0.0..=10.0).contains(&factor)) {
            return Err(Error::usage(format!(
                "explode factor must be finite and within 0.0..=10.0, got {factor}"
            )));
        }
        let mut positions = self.positions.clone();
        let mut edge_segments = self.edge_segments.clone();
        let mut groups = self.groups.clone();
        if factor > 0.0 {
            for g in &mut groups {
                let shift = g.explode_vec * factor;
                if shift.norm() > 0.0 {
                    for p in &mut positions[g.vertex_range.clone()] {
                        *p += shift;
                    }
                    for seg in &mut edge_segments[g.edge_range.clone()] {
                        seg[0] += shift;
                        seg[1] += shift;
                    }
                }
                g.explode_vec = Vec3::ZERO;
            }
        }
        Ok(Self {
            positions,
            triangles: self.triangles.clone(),
            face_ranges: self.face_ranges.clone(),
            face_colors: self.face_colors.clone(),
            edge_segments,
            groups,
            warnings: self.warnings.clone(),
        })
    }

    /// Per-component display colours in linear `0.0..=1.0` RGB when this preview
    /// represents an assembly with per-component colour coding.
    pub fn group_colors(&self) -> Vec<Option<[f32; 3]>> {
        self.groups
            .iter()
            .map(|g| {
                g.color_rgb.map(|c| {
                    [
                        (c[0] / 255.0) as f32,
                        (c[1] / 255.0) as f32,
                        (c[2] / 255.0) as f32,
                    ]
                })
            })
            .collect()
    }

    /// Render a view and include the warnings from preparing this mesh.
    pub fn render_png_report(&self, options: &RenderOptions) -> Result<RenderOutput> {
        Ok(RenderOutput {
            png: self.render_png_with(options)?,
            warnings: self.warnings.clone(),
        })
    }

    /// Encode this prepared mesh directly to binary or ASCII STL without
    /// re-tessellating the B-rep.
    pub fn export_stl(&self, name: &str, ascii: bool) -> Result<crate::StlExport> {
        crate::stl::encode_stl(
            &self.positions,
            &self.triangles,
            name,
            ascii,
            &self.warnings,
        )
    }

    /// Extract a GPU-ready triangle mesh with smooth per-face vertex normals
    /// and crisp B-rep feature-edge line segments.
    pub fn mesh(&self) -> PreviewMesh {
        use std::collections::HashMap;

        let mut out_positions: Vec<f32> = Vec::with_capacity(self.positions.len() * 3);
        let mut out_normals: Vec<f32> = Vec::with_capacity(self.positions.len() * 3);
        let mut out_indices: Vec<u32> = Vec::with_capacity(self.triangles.len() * 3);

        let mut append_face = |tris: &[[u32; 3]]| {
            if tris.is_empty() {
                return;
            }
            let mut local_map: HashMap<u32, usize> = HashMap::new();
            let mut local_pos: Vec<Vec3> = Vec::new();
            let mut local_norm: Vec<Vec3> = Vec::new();
            let mut local_tris: Vec<[usize; 3]> = Vec::with_capacity(tris.len());

            for &[ia, ib, ic] in tris {
                let Some(&pa) = self.positions.get(ia as usize) else {
                    continue;
                };
                let Some(&pb) = self.positions.get(ib as usize) else {
                    continue;
                };
                let Some(&pc) = self.positions.get(ic as usize) else {
                    continue;
                };
                if !(pa.x.is_finite()
                    && pa.y.is_finite()
                    && pa.z.is_finite()
                    && pb.x.is_finite()
                    && pb.y.is_finite()
                    && pb.z.is_finite()
                    && pc.x.is_finite()
                    && pc.y.is_finite()
                    && pc.z.is_finite())
                {
                    continue;
                }
                let area_n = (pb - pa).cross(pc - pa);
                if !(area_n.x.is_finite() && area_n.y.is_finite() && area_n.z.is_finite()) {
                    continue;
                }
                let mut get_local = |idx: u32, p: Vec3| -> usize {
                    *local_map.entry(idx).or_insert_with(|| {
                        let k = local_pos.len();
                        local_pos.push(p);
                        local_norm.push(Vec3::new(0., 0., 0.));
                        k
                    })
                };
                let la = get_local(ia, pa);
                let lb = get_local(ib, pb);
                let lc = get_local(ic, pc);
                local_norm[la] += area_n;
                local_norm[lb] += area_n;
                local_norm[lc] += area_n;
                local_tris.push([la, lb, lc]);
            }

            // Seam welding within the same B-rep face: average normals of
            // coincident vertices (e.g. along a closed cylinder/torus seam)
            // when they agree in orientation. Check 3x3x3 neighbor cells so
            // coordinates near a quantization half-integer boundary never split.
            const WELD_CELL: f64 = 1e-5;
            const WELD_TOL_SQ: f64 = 1e-10;
            let mut buckets: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
            let mut cell_keys: Vec<Option<[i64; 3]>> = Vec::with_capacity(local_pos.len());
            for (k, p) in local_pos.iter().enumerate() {
                let cx = p.x / WELD_CELL;
                let cy = p.y / WELD_CELL;
                let cz = p.z / WELD_CELL;
                if cx.is_finite()
                    && cy.is_finite()
                    && cz.is_finite()
                    && cx.abs() < 4.5e15
                    && cy.abs() < 4.5e15
                    && cz.abs() < 4.5e15
                {
                    let key = [cx.floor() as i64, cy.floor() as i64, cz.floor() as i64];
                    buckets.entry(key).or_default().push(k);
                    cell_keys.push(Some(key));
                } else {
                    cell_keys.push(None);
                }
            }
            let raw_norms = local_norm.clone();
            for (i, cell) in cell_keys.iter().enumerate() {
                let Some([gx, gy, gz]) = *cell else {
                    continue;
                };
                let ni = raw_norms[i];
                let ni_len = ni.norm();
                if !(ni_len.is_finite() && ni_len > 1e-18) {
                    continue;
                }
                let ni_u = ni * (1.0 / ni_len);
                let pi = local_pos[i];
                let mut sum = ni;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            let Some(group) = buckets.get(&[gx + dx, gy + dy, gz + dz]) else {
                                continue;
                            };
                            for &j in group {
                                if i == j {
                                    continue;
                                }
                                let dp = local_pos[j] - pi;
                                if dp.x * dp.x + dp.y * dp.y + dp.z * dp.z > WELD_TOL_SQ {
                                    continue;
                                }
                                let nj = raw_norms[j];
                                let nj_len = nj.norm();
                                if nj_len.is_finite()
                                    && nj_len > 1e-18
                                    && ni_u.dot(nj * (1.0 / nj_len)) > 0.25
                                {
                                    sum += nj;
                                }
                            }
                        }
                    }
                }
                local_norm[i] = sum;
            }

            let base = (out_positions.len() / 3) as u32;
            for (p, n) in local_pos.iter().zip(local_norm.iter()) {
                out_positions.push(p.x as f32);
                out_positions.push(p.y as f32);
                out_positions.push(p.z as f32);
                let len = n.norm();
                let u = if len > 1e-18 && len.is_finite() {
                    *n * (1.0 / len)
                } else {
                    Vec3::new(0., 0., 1.)
                };
                out_normals.push(u.x as f32);
                out_normals.push(u.y as f32);
                out_normals.push(u.z as f32);
            }
            for [la, lb, lc] in local_tris {
                out_indices.push(base + la as u32);
                out_indices.push(base + lb as u32);
                out_indices.push(base + lc as u32);
            }
        };

        if self.face_ranges.is_empty() {
            append_face(&self.triangles);
        } else {
            let mut covered = vec![false; self.triangles.len()];
            for range in &self.face_ranges {
                let start = range.start.min(self.triangles.len());
                let end = range.end.min(self.triangles.len());
                if start < end {
                    append_face(&self.triangles[start..end]);
                    for flag in &mut covered[start..end] {
                        *flag = true;
                    }
                }
            }
            let leftover: Vec<[u32; 3]> = self
                .triangles
                .iter()
                .enumerate()
                .filter_map(|(i, &t)| (!covered[i]).then_some(t))
                .collect();
            if !leftover.is_empty() {
                append_face(&leftover);
            }
        }

        let mut edges = Vec::with_capacity(self.edge_segments.len() * 6);
        for &[a, b] in &self.edge_segments {
            edges.push(a.x as f32);
            edges.push(a.y as f32);
            edges.push(a.z as f32);
            edges.push(b.x as f32);
            edges.push(b.y as f32);
            edges.push(b.z as f32);
        }

        PreviewMesh {
            positions: out_positions,
            normals: out_normals,
            indices: out_indices,
            edges,
            warnings: self.warnings.clone(),
        }
    }
}

fn extract_feature_edges(body: &Brep, span: f64) -> Vec<[Vec3; 2]> {
    let opts = mesh::MeshOptions::new((span / 3000.).max(1e-4), 0.12);
    let mut segments = Vec::new();
    for eid in body.edge_ids() {
        let edge = body.edge(eid);
        if edge.is_degenerate() {
            continue;
        }
        let uses = body.edge_uses(eid);
        if uses.len() == 2 && body.coedge_face(uses[0]) == body.coedge_face(uses[1]) {
            continue;
        }
        if let Some(curve) = &edge.curve {
            let ts = mesh::edge_params(curve, edge.range.0, edge.range.1, &opts);
            let mut prev: Option<Vec3> = None;
            for t in ts {
                let p = curve.eval(t);
                if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                    prev = None;
                    continue;
                }
                if let Some(a) = prev {
                    segments.push([a, p]);
                }
                prev = Some(p);
            }
        } else {
            let a = body.vertex(edge.start).point;
            let b = body.vertex(edge.end).point;
            if a.x.is_finite()
                && a.y.is_finite()
                && a.z.is_finite()
                && b.x.is_finite()
                && b.y.is_finite()
                && b.z.is_finite()
            {
                segments.push([a, b]);
            }
        }
    }
    segments
}

struct TessellatedMesh {
    positions: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    face_ranges: Vec<(springrep::topo::FaceId, std::ops::Range<usize>)>,
    warnings: Vec<String>,
}

fn tessellate_raw_with_fallback(body: &Brep, span: f64) -> Result<TessellatedMesh> {
    let fine_err = match mesh::tessellate(body, &mesh::MeshOptions::new(span / 3000., 0.12)) {
        Ok(m) => {
            return Ok(TessellatedMesh {
                positions: m.positions,
                triangles: m.triangles,
                face_ranges: m.faces,
                warnings: Vec::new(),
            });
        }
        Err(e) => e.to_string(),
    };
    for (div, ang) in [(800., 0.25), (200., 0.45)] {
        if let Ok(m) = mesh::tessellate(body, &mesh::MeshOptions::new(span / div, ang))
            && !m.triangles.is_empty()
        {
            return Ok(TessellatedMesh {
                positions: m.positions,
                triangles: m.triangles,
                face_ranges: m.faces,
                warnings: vec![format!(
                    "preview fallback: used coarser tessellation after fine tessellation failed ({fine_err})"
                )],
            });
        }
    }
    let (positions, triangles, face_ranges, skipped, total) = fallback_tessellate_faces(body, span);
    if triangles.is_empty() {
        return Err(Error::render(fine_err));
    }
    let warning = if skipped.is_empty() {
        format!(
            "preview fallback: triangulated {total} face(s) individually after kernel tessellation failed ({fine_err})"
        )
    } else {
        let preview_ids: Vec<String> = skipped.iter().take(8).map(|i| i.to_string()).collect();
        let suffix = if skipped.len() > 8 { ", ..." } else { "" };
        format!(
            "preview fallback: triangulated {}/{total} faces individually after kernel tessellation failed (skipped {} face(s): {}{suffix}; {fine_err})",
            total - skipped.len(),
            skipped.len(),
            preview_ids.join(", ")
        )
    };
    Ok(TessellatedMesh {
        positions,
        triangles,
        face_ranges,
        warnings: vec![warning],
    })
}

pub(crate) struct RawStlMesh {
    pub(crate) positions: Vec<Vec3>,
    pub(crate) triangles: Vec<[u32; 3]>,
    pub(crate) warnings: Vec<String>,
}

pub(crate) fn tessellate_mesh_default(body: &Brep) -> Result<RawStlMesh> {
    let span = springrep::measure::bbox(body).diagonal();
    if !(span.is_finite() && span > 0.) {
        return Err(Error::export("cannot export STL: empty solid"));
    }
    let m = tessellate_raw_with_fallback(body, span).map_err(|e| Error::export(e.message()))?;
    Ok(RawStlMesh {
        positions: m.positions,
        triangles: m.triangles,
        warnings: m.warnings,
    })
}

pub(crate) fn tessellate_mesh_with_tol(body: &Brep, tol_mm: f64) -> Result<RawStlMesh> {
    if !(tol_mm.is_finite() && (1e-5..=1e6).contains(&tol_mm)) {
        return Err(Error::export(
            "mesh tolerance must be between 1e-5 and 1e6 mm",
        ));
    }
    let span = springrep::measure::bbox(body).diagonal();
    if !(span.is_finite() && span > 0.) {
        return Err(Error::export("cannot export STL: empty solid"));
    }
    match mesh::tessellate(body, &mesh::MeshOptions::within(tol_mm)) {
        Ok(m) if !m.triangles.is_empty() => Ok(RawStlMesh {
            positions: m.positions,
            triangles: m.triangles,
            warnings: Vec::new(),
        }),
        Ok(_) => Err(Error::export(format!(
            "tessellation at mesh tolerance {tol_mm} mm produced no triangles"
        ))),
        Err(first_err) => match mesh::tessellate(body, &mesh::MeshOptions::new(tol_mm, 0.25)) {
            Ok(m) if !m.triangles.is_empty() => Ok(RawStlMesh {
                positions: m.positions,
                triangles: m.triangles,
                warnings: Vec::new(),
            }),
            _ => Err(Error::export(format!(
                "tessellation at mesh tolerance {tol_mm} mm failed: {first_err}"
            ))),
        },
    }
}

pub(crate) fn rgb01_to_255(c: [f64; 3]) -> [f64; 3] {
    [
        (c[0] * 255.0).clamp(0.0, 255.0),
        (c[1] * 255.0).clamp(0.0, 255.0),
        (c[2] * 255.0).clamp(0.0, 255.0),
    ]
}

fn shell_bbox_min_max(body: &Brep, shell_id: springrep::topo::ShellId) -> Option<(Vec3, Vec3)> {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut any = false;
    for &fid in &body.shell(shell_id).faces {
        let bb = springrep::measure::face_bbox(body, fid);
        if bb.min.x.is_finite()
            && bb.min.y.is_finite()
            && bb.min.z.is_finite()
            && bb.max.x.is_finite()
            && bb.max.y.is_finite()
            && bb.max.z.is_finite()
        {
            lo = Vec3::new(lo.x.min(bb.min.x), lo.y.min(bb.min.y), lo.z.min(bb.min.z));
            hi = Vec3::new(hi.x.max(bb.max.x), hi.y.max(bb.max.y), hi.z.max(bb.max.z));
            any = true;
        }
    }
    any.then_some((lo, hi))
}

fn bbox_encloses(outer: (Vec3, Vec3), inner: (Vec3, Vec3)) -> bool {
    const EPS: f64 = 1e-5;
    outer.0.x <= inner.0.x + EPS
        && outer.0.y <= inner.0.y + EPS
        && outer.0.z <= inner.0.z + EPS
        && outer.1.x + EPS >= inner.1.x
        && outer.1.y + EPS >= inner.1.y
        && outer.1.z + EPS >= inner.1.z
}

fn bbox_vol((lo, hi): (Vec3, Vec3)) -> f64 {
    (hi.x - lo.x).max(0.0) * (hi.y - lo.y).max(0.0) * (hi.z - lo.z).max(0.0)
}

/// Partition a B-rep's faces by disconnected outer solid (assigning any void
/// shells to their tightest enclosing outer shell, matching `audit::topology_of`).
fn partition_outer_solids(
    body: &Brep,
) -> Vec<(
    Option<springrep::topo::SolidId>,
    Vec<springrep::topo::FaceId>,
)> {
    use std::collections::HashSet;
    let mut out: Vec<(
        Option<springrep::topo::SolidId>,
        Vec<springrep::topo::FaceId>,
    )> = Vec::new();
    let mut covered: HashSet<springrep::topo::FaceId> = HashSet::new();

    for sid in body.solid_ids() {
        let solid = body.solid(sid);
        let n_outer = solid.outer.min(solid.shells.len());
        let (outer_shells, void_shells) = solid.shells.split_at(n_outer);
        if n_outer == 1 {
            let mut faces = Vec::new();
            for &sh_id in &solid.shells {
                for &fid in &body.shell(sh_id).faces {
                    covered.insert(fid);
                    faces.push(fid);
                }
            }
            out.push((Some(sid), faces));
        } else if n_outer > 1 {
            let base = out.len();
            let outer_bbs: Vec<Option<(Vec3, Vec3)>> = outer_shells
                .iter()
                .map(|&sh_id| shell_bbox_min_max(body, sh_id))
                .collect();
            for &sh_id in outer_shells {
                let faces = body.shell(sh_id).faces.clone();
                for &fid in &faces {
                    covered.insert(fid);
                }
                out.push((Some(sid), faces));
            }
            for &v_sh in void_shells {
                let v_bb = shell_bbox_min_max(body, v_sh);
                let host = v_bb
                    .and_then(|vbb| {
                        outer_bbs
                            .iter()
                            .enumerate()
                            .filter_map(|(k, obb)| {
                                let obb = (*obb)?;
                                bbox_encloses(obb, vbb).then_some((k, bbox_vol(obb)))
                            })
                            .min_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)))
                            .map(|(k, _)| k)
                    })
                    .unwrap_or(0);
                for &fid in &body.shell(v_sh).faces {
                    covered.insert(fid);
                    out[base + host].1.push(fid);
                }
            }
        } else if !void_shells.is_empty() {
            let mut faces = Vec::new();
            for &sh_id in void_shells {
                for &fid in &body.shell(sh_id).faces {
                    covered.insert(fid);
                    faces.push(fid);
                }
            }
            out.push((Some(sid), faces));
        }
    }

    let leftover: Vec<springrep::topo::FaceId> = body
        .face_ids()
        .filter(|fid| !covered.contains(fid))
        .collect();
    if !leftover.is_empty() {
        out.push((None, leftover));
    }
    out
}

/// Resolved display colours for a compiled Partdown `.part` model (linear `0.0..=1.0` RGB).
pub(crate) struct ResolvedModelColors {
    pub(crate) base_color: Option<[f64; 3]>,
    pub(crate) solid_colors: Vec<Option<[f64; 3]>>,
    pub(crate) face_colors: Vec<(springrep::topo::FaceId, [f64; 3])>,
}

fn nearest_face_of_feature(
    body: &Brep,
    feature: &str,
    point: [f64; 3],
) -> Option<springrep::topo::FaceId> {
    let p = Vec3::new(point[0], point[1], point[2]);
    let matching: Vec<springrep::topo::FaceId> = body
        .face_ids()
        .filter(|&fid| body.face(fid).names.iter().any(|n| n.feature == feature))
        .collect();
    let candidates = if matching.is_empty() {
        body.face_ids().collect::<Vec<_>>()
    } else {
        matching
    };
    let mut best: Option<(springrep::topo::FaceId, f64)> = None;
    for fid in candidates {
        let face = body.face(fid);
        let mut d_min = f64::INFINITY;
        for &(sample, _) in &springrep::measure::face_samples(body, fid, 4) {
            let d = sample.dist(p);
            if d.is_finite() {
                d_min = d_min.min(d);
            }
        }
        let uv = face.surface.project(p);
        let proj = face.surface.eval(uv.x, uv.y);
        if proj.x.is_finite() && proj.y.is_finite() && proj.z.is_finite() {
            let bb = springrep::measure::face_bbox(body, fid);
            const PAD: f64 = 1e-2;
            if proj.x >= bb.min.x - PAD
                && proj.x <= bb.max.x + PAD
                && proj.y >= bb.min.y - PAD
                && proj.y <= bb.max.y + PAD
                && proj.z >= bb.min.z - PAD
                && proj.z <= bb.max.z + PAD
            {
                let dp = proj.dist(p);
                if dp.is_finite() {
                    d_min = d_min.min(dp);
                }
            }
        }
        if d_min.is_finite() && best.is_none_or(|(_, bd)| d_min < bd) {
            best = Some((fid, d_min));
        }
    }
    best.map(|(fid, _)| fid)
}

/// Resolve part-level, imported STEP stock, and face-level `targeted_colors`
/// declarations on a compiled Partdown model against its B-rep faces.
pub(crate) fn resolve_model_colors(model: &crate::Model, body: &Brep) -> ResolvedModelColors {
    use std::collections::HashMap;

    let mut base_color = model
        .metadata
        .color
        .as_deref()
        .or_else(|| {
            model
                .metadata
                .primary_route()
                .and_then(|r| r.color.as_deref())
        })
        .and_then(parse_color_rgb);
    let mut solid_colors: Vec<Option<[f64; 3]>> = Vec::new();
    let mut face_map: HashMap<springrep::topo::FaceId, [f64; 3]> = HashMap::new();

    // Inherit STEP body & face colours when wrapping an imported STEP stock without
    // an overriding part-level `color` declaration.
    if base_color.is_none() {
        let embedded_step: Option<&[u8]> = match &model.first.motion {
            crate::ir::Motion::StepStock(data, _)
            | crate::ir::Motion::StepStockScaled { data, .. } => Some(data.as_ref()),
            #[cfg(feature = "experimental")]
            crate::ir::Motion::StepFile(data, None) => Some(data.as_ref()),
            _ => None,
        };
        if let Some(bytes) = embedded_step
            && let Ok(import) = springrep::step::read_with(
                bytes,
                &model.first.feature,
                &springrep::step::ReadOptions::default().preserve(true),
            )
        {
            let imp_solid_cols: HashMap<springrep::topo::SolidId, [f64; 3]> = import
                .bodies
                .iter()
                .filter_map(|b| b.colour.map(|c| (b.solid, c)))
                .collect();
            if model.following.is_empty() && model.hole.is_none() {
                let imp_outers = partition_outer_solids(&import.brep);
                let body_outers = partition_outer_solids(body);

                // Build a unique `(feature, face)` name bridge from `import.brep` to `body`
                // because `step::read_part` (`union_all_in`) can permute apart-grouped solids
                // relative to `step::read` when >= 3 disjoint solids have partial AABB overlap.
                let unique_face_names =
                    |b: &Brep| -> HashMap<(String, String), Option<springrep::topo::FaceId>> {
                        let mut m: HashMap<(String, String), Option<springrep::topo::FaceId>> =
                            HashMap::new();
                        for fid in b.face_ids() {
                            for n in &b.face(fid).names {
                                let key = (n.feature.clone(), n.face.clone());
                                match m.get_mut(&key) {
                                    None => {
                                        m.insert(key, Some(fid));
                                    }
                                    Some(slot) if *slot != Some(fid) => {
                                        *slot = None;
                                    }
                                    Some(_) => {}
                                }
                            }
                        }
                        m
                    };
                let imp_by_name = unique_face_names(&import.brep);
                let body_by_name = unique_face_names(body);
                let mut imp_to_body: HashMap<springrep::topo::FaceId, springrep::topo::FaceId> =
                    HashMap::new();
                let mut body_to_imp: HashMap<springrep::topo::FaceId, springrep::topo::FaceId> =
                    HashMap::new();
                for (key, imp_slot) in &imp_by_name {
                    if let (Some(imp_fid), Some(Some(body_fid))) = (imp_slot, body_by_name.get(key))
                    {
                        imp_to_body.insert(*imp_fid, *body_fid);
                        body_to_imp.insert(*body_fid, *imp_fid);
                    }
                }
                let mut imp_face_solid: HashMap<springrep::topo::FaceId, springrep::topo::SolidId> =
                    HashMap::new();
                for &(sid_opt, ref fids) in &imp_outers {
                    if let Some(sid) = sid_opt {
                        for &fid in fids {
                            imp_face_solid.insert(fid, sid);
                        }
                    }
                }

                if imp_outers.len() == body_outers.len() && !body_outers.is_empty() {
                    solid_colors = body_outers
                        .iter()
                        .enumerate()
                        .map(|(k, (_, body_fids))| {
                            let matched_sid = body_fids
                                .iter()
                                .find_map(|bfid| body_to_imp.get(bfid))
                                .and_then(|ifid| imp_face_solid.get(ifid).copied())
                                .or_else(|| imp_outers.get(k).and_then(|(sid, _)| *sid));
                            matched_sid.and_then(|id| imp_solid_cols.get(&id).copied())
                        })
                        .collect();
                    if solid_colors.len() == 1 {
                        base_color = solid_colors[0];
                    }
                } else if let Some(first_col) = import.bodies.iter().find_map(|b| b.colour) {
                    base_color = Some(first_col);
                }
                let imp_faces: Vec<springrep::topo::FaceId> = import.brep.face_ids().collect();
                let body_faces: Vec<springrep::topo::FaceId> = body.face_ids().collect();
                if !import.face_colours.is_empty() {
                    let imp_index: HashMap<springrep::topo::FaceId, usize> = imp_faces
                        .iter()
                        .enumerate()
                        .map(|(i, &fid)| (fid, i))
                        .collect();
                    for &(imp_fid, col) in &import.face_colours {
                        if let Some(&body_fid) = imp_to_body.get(&imp_fid) {
                            face_map.insert(body_fid, col);
                        } else if imp_faces.len() == body_faces.len()
                            && let Some(&idx) = imp_index.get(&imp_fid)
                        {
                            face_map.insert(body_faces[idx], col);
                        }
                    }
                }
            } else if let Some(first_col) = import.bodies.iter().find_map(|b| b.colour) {
                base_color = Some(first_col);
            }
        }
    }

    // Apply face-level `targeted_colors` in declaration order (later declarations win).
    for (decl_idx, (targets, color_spec)) in model.metadata.targeted_colors.iter().enumerate() {
        let Some(rgb) = parse_color_rgb(color_spec) else {
            continue;
        };
        for (target_idx, key) in targets.iter().enumerate() {
            if let Some(feature) = key.strip_suffix(".sides").filter(|path| path.contains('.')) {
                let target = crate::ir::FaceTarget::Named {
                    feature: feature.to_owned(),
                    role: "sides".to_owned(),
                };
                if let Ok(fids) = crate::step::select::resolve_face_set_for_render(body, &target) {
                    for fid in fids {
                        face_map.insert(fid, rgb);
                    }
                }
            } else if let Some((feature, role)) = key.split_once('.') {
                if let Some(labels) = model
                    .metadata
                    .color_side_labels
                    .get(&(decl_idx, target_idx))
                {
                    let target = crate::ir::FaceTarget::Named {
                        feature: feature.to_owned(),
                        role: format!("label.{}", labels.join("|")),
                    };
                    if let Ok(fids) =
                        crate::step::select::resolve_face_set_for_render(body, &target)
                    {
                        for fid in fids {
                            face_map.insert(fid, rgb);
                        }
                    }
                } else if role == "near" {
                    if let Some(&point) =
                        model.metadata.color_points_mm.get(&(decl_idx, target_idx))
                    {
                        let target = crate::ir::FaceTarget::Near {
                            feature: feature.to_owned(),
                            point,
                        };
                        match crate::step::select::resolve_face_set_for_render(body, &target) {
                            Ok(fids) if !fids.is_empty() => {
                                for fid in fids {
                                    face_map.insert(fid, rgb);
                                }
                            }
                            _ => {
                                if let Some(fid) = nearest_face_of_feature(body, feature, point) {
                                    face_map.insert(fid, rgb);
                                }
                            }
                        }
                    }
                } else {
                    for mapped_role in resolve_color_face_roles(model, feature, role) {
                        let target = crate::ir::FaceTarget::Named {
                            feature: feature.to_owned(),
                            role: mapped_role.to_owned(),
                        };
                        if let Ok(fids) =
                            crate::step::select::resolve_face_set_for_render(body, &target)
                        {
                            for fid in fids {
                                face_map.insert(fid, rgb);
                            }
                        }
                    }
                }
            } else {
                for fid in body.face_ids() {
                    if body.face(fid).names.iter().any(|n| n.feature == *key) {
                        face_map.insert(fid, rgb);
                    }
                }
            }
        }
    }

    let face_colors: Vec<(springrep::topo::FaceId, [f64; 3])> = body
        .face_ids()
        .filter_map(|fid| face_map.get(&fid).map(|&c| (fid, c)))
        .collect();

    ResolvedModelColors {
        base_color,
        solid_colors,
        face_colors,
    }
}

/// Map a Partdown face role (`floor`, `start`, `end`, etc.) to the internal B-rep face role(s)
/// accounting for subtractive cut sense (`sweep_dir`) and blind drill floors, matching `eval.rs`.
fn resolve_color_face_roles<'a>(
    model: &'a crate::Model,
    feature: &str,
    role: &'a str,
) -> Vec<&'a str> {
    let sweep = if model.first.feature == feature {
        Some(&model.first)
    } else {
        model.following.iter().find_map(|op| match op {
            crate::ir::Operation::Sweep(sf) if sf.feature == feature => Some(sf.as_ref()),
            _ => None,
        })
    };
    if let Some(sf) = sweep {
        return match role {
            "floor" => {
                if sf.op != crate::ir::Boolean::Cut {
                    vec!["floor"]
                } else if sf.sweep_dir < 0 || matches!(sf.motion, crate::ir::Motion::PlacedBore(_))
                {
                    vec!["start", "floor"]
                } else if sf.sweep_dir > 0 {
                    vec!["end", "floor"]
                } else {
                    vec!["floor"]
                }
            }
            "start" if sf.sweep_dir < 0 => vec!["end"],
            "end" if sf.sweep_dir < 0 => vec!["start"],
            _ => vec![role],
        };
    }
    let is_blind_drill = model.following.iter().any(|op| {
        matches!(
            op,
            crate::ir::Operation::Drill(dp) if dp.name == feature && dp.depth.is_some()
        )
    });
    if is_blind_drill && role == "floor" {
        return vec!["end", "floor"];
    }
    vec![role]
}

fn tessellate_body_colored(
    body: &Brep,
    default_color_255: Option<[f64; 3]>,
    per_outer_colors_255: &[Option<[f64; 3]>],
    face_colors_255: &[(springrep::topo::FaceId, [f64; 3])],
) -> Result<Preview> {
    use std::collections::HashMap;
    let span = springrep::measure::bbox(body).diagonal();
    if !(span.is_finite() && span > 0.) {
        return Err(Error::render("empty solid"));
    }
    let edge_segments = extract_feature_edges(body, span);
    let m = tessellate_raw_with_fallback(body, span)?;
    let face_color_map: HashMap<springrep::topo::FaceId, [f64; 3]> =
        face_colors_255.iter().copied().collect();
    let outer_solids = partition_outer_solids(body);

    if outer_solids.len() <= 1 {
        let solid_col = per_outer_colors_255
            .first()
            .copied()
            .flatten()
            .or(default_color_255);
        let mut face_ranges = Vec::with_capacity(m.face_ranges.len());
        let mut face_colors = Vec::new();
        for (fid, range) in m.face_ranges {
            if let Some(&rgb) = face_color_map.get(&fid)
                && !range.is_empty()
            {
                face_colors.push((range.clone(), rgb));
            }
            face_ranges.push(range);
        }
        let groups = vec![PreviewGroup {
            vertex_range: 0..m.positions.len(),
            tri_range: 0..m.triangles.len(),
            edge_range: 0..edge_segments.len(),
            color_rgb: solid_col,
            explode_vec: Vec3::ZERO,
        }];
        return Ok(Preview {
            positions: m.positions,
            triangles: m.triangles,
            face_ranges,
            face_colors,
            edge_segments,
            groups,
            warnings: m.warnings,
        });
    }

    // Multi-solid B-rep: group triangles contiguously per outer solid so
    // `--color-by-solid`, per-body STEP colours, and per-solid section caps work
    // cleanly across `.part`, `.step`, and `.stl`.
    let mut face_to_group: HashMap<springrep::topo::FaceId, usize> = HashMap::new();
    for (g_idx, (_, faces)) in outer_solids.iter().enumerate() {
        for &fid in faces {
            face_to_group.insert(fid, g_idx);
        }
    }
    let mut bucket_faces: Vec<Vec<(springrep::topo::FaceId, std::ops::Range<usize>)>> =
        vec![Vec::new(); outer_solids.len()];
    let mut covered = vec![false; m.triangles.len()];
    for (fid, range) in m.face_ranges {
        let start = range.start.min(m.triangles.len());
        let end = range.end.min(m.triangles.len());
        if start < end {
            for flag in &mut covered[start..end] {
                *flag = true;
            }
            let g_idx = face_to_group.get(&fid).copied().unwrap_or(0);
            bucket_faces[g_idx].push((fid, start..end));
        }
    }
    let mut triangles = Vec::with_capacity(m.triangles.len());
    let mut face_ranges = Vec::new();
    let mut face_colors = Vec::new();
    let mut groups = Vec::with_capacity(outer_solids.len());
    for (g_idx, entries) in bucket_faces.into_iter().enumerate() {
        let g_start = triangles.len();
        for (fid, old_range) in entries {
            let f_start = triangles.len();
            triangles.extend_from_slice(&m.triangles[old_range]);
            let f_end = triangles.len();
            if f_start < f_end {
                face_ranges.push(f_start..f_end);
                if let Some(&rgb) = face_color_map.get(&fid) {
                    face_colors.push((f_start..f_end, rgb));
                }
            }
        }
        if g_idx == 0 {
            let leftover_start = triangles.len();
            for (idx, &tri) in m.triangles.iter().enumerate() {
                if !covered[idx] {
                    triangles.push(tri);
                }
            }
            if triangles.len() > leftover_start {
                face_ranges.push(leftover_start..triangles.len());
            }
        }
        let g_end = triangles.len();
        if g_start < g_end {
            let solid_col = per_outer_colors_255
                .get(g_idx)
                .copied()
                .flatten()
                .or(default_color_255);
            groups.push(PreviewGroup {
                vertex_range: 0..0,
                tri_range: g_start..g_end,
                edge_range: 0..0,
                color_rgb: solid_col,
                explode_vec: Vec3::ZERO,
            });
        }
    }

    Ok(Preview {
        positions: m.positions,
        triangles,
        face_ranges,
        face_colors,
        edge_segments,
        groups,
        warnings: m.warnings,
    })
}

pub(crate) fn tessellate_body_with_fallback(body: &Brep) -> Result<Preview> {
    tessellate_body_colored(body, None, &[], &[])
}

pub(crate) fn tessellate_model_with_fallback(model: &crate::Model, body: &Brep) -> Result<Preview> {
    let resolved = resolve_model_colors(model, body);
    let default_col = resolved.base_color.map(rgb01_to_255);
    let solid_cols: Vec<Option<[f64; 3]>> = resolved
        .solid_colors
        .into_iter()
        .map(|c| c.map(rgb01_to_255))
        .collect();
    let face_cols: Vec<(springrep::topo::FaceId, [f64; 3])> = resolved
        .face_colors
        .into_iter()
        .map(|(fid, c)| (fid, rgb01_to_255(c)))
        .collect();
    tessellate_body_colored(body, default_col, &solid_cols, &face_cols)
}

pub(crate) fn tessellate_step_with_fallback(
    body: &Brep,
    bodies: &[springrep::step::Body],
    face_colours: &[(springrep::topo::FaceId, [f64; 3])],
) -> Result<Preview> {
    use std::collections::HashMap;
    let solid_color_map: HashMap<springrep::topo::SolidId, [f64; 3]> = bodies
        .iter()
        .filter_map(|b| b.colour.map(|c| (b.solid, rgb01_to_255(c))))
        .collect();
    let outer_solids = partition_outer_solids(body);
    let per_outer_cols: Vec<Option<[f64; 3]>> = outer_solids
        .iter()
        .map(|(sid, _)| sid.and_then(|id| solid_color_map.get(&id).copied()))
        .collect();
    let face_cols: Vec<(springrep::topo::FaceId, [f64; 3])> = face_colours
        .iter()
        .map(|&(fid, c)| (fid, rgb01_to_255(c)))
        .collect();
    tessellate_body_colored(body, None, &per_outer_cols, &face_cols)
}

pub(crate) fn tessellate_assembly_with_fallback(
    parts: &[AssemblyPreviewPart<'_>],
) -> Result<Preview> {
    use std::collections::HashMap;
    let mut positions = Vec::new();
    let mut triangles = Vec::new();
    let mut face_ranges = Vec::new();
    let mut face_colors = Vec::new();
    let mut edge_segments = Vec::new();
    let mut groups = Vec::with_capacity(parts.len());
    let mut warnings = Vec::new();

    for part in parts {
        let span = springrep::measure::bbox(part.body).diagonal();
        if !(span.is_finite() && span > 0.) {
            continue;
        }
        let part_edges = extract_feature_edges(part.body, span);
        let m = tessellate_raw_with_fallback(part.body, span)?;
        let v_start = positions.len();
        let t_start = triangles.len();
        let e_start = edge_segments.len();
        let v_end = v_start
            .checked_add(m.positions.len())
            .ok_or_else(|| Error::render("assembly preview vertex count overflow"))?;
        let _ = u32::try_from(v_end)
            .map_err(|_| Error::render("assembly preview vertex count overflow"))?;
        let v_base = v_start as u32;
        positions.extend(m.positions);
        edge_segments.extend(part_edges);
        let e_end = edge_segments.len();
        for w in m.warnings {
            if !warnings.contains(&w) {
                warnings.push(w);
            }
        }
        let face_color_map: HashMap<springrep::topo::FaceId, [f64; 3]> =
            part.face_colors.iter().copied().collect();

        let multi_solid_colored =
            part.solid_colors.len() >= 2 && part.solid_colors.iter().any(Option::is_some);
        if multi_solid_colored {
            let outer_solids = partition_outer_solids(part.body);
            if outer_solids.len() >= 2 {
                let mut face_to_group: HashMap<springrep::topo::FaceId, usize> = HashMap::new();
                for (g_idx, (_, faces)) in outer_solids.iter().enumerate() {
                    for &fid in faces {
                        face_to_group.insert(fid, g_idx);
                    }
                }
                let mut bucket_faces: Vec<Vec<(springrep::topo::FaceId, std::ops::Range<usize>)>> =
                    vec![Vec::new(); outer_solids.len()];
                let mut covered = vec![false; m.triangles.len()];
                for (fid, range) in m.face_ranges {
                    let s = range.start.min(m.triangles.len());
                    let e = range.end.min(m.triangles.len());
                    if s < e {
                        for flag in &mut covered[s..e] {
                            *flag = true;
                        }
                        let g_idx = face_to_group.get(&fid).copied().unwrap_or(0);
                        bucket_faces[g_idx].push((fid, s..e));
                    }
                }
                let mut first_sub = true;
                for (g_idx, entries) in bucket_faces.into_iter().enumerate() {
                    let g_start = triangles.len();
                    for (fid, old_range) in entries {
                        let f_start = triangles.len();
                        triangles.extend(
                            m.triangles[old_range]
                                .iter()
                                .map(|&[a, b, c]| [a + v_base, b + v_base, c + v_base]),
                        );
                        let f_end = triangles.len();
                        if f_start < f_end {
                            face_ranges.push(f_start..f_end);
                            if let Some(&rgb) = face_color_map.get(&fid) {
                                face_colors.push((f_start..f_end, rgb));
                            }
                        }
                    }
                    if g_idx == 0 {
                        let leftover_start = triangles.len();
                        for (idx, &[a, b, c]) in m.triangles.iter().enumerate() {
                            if !covered[idx] {
                                triangles.push([a + v_base, b + v_base, c + v_base]);
                            }
                        }
                        if triangles.len() > leftover_start {
                            face_ranges.push(leftover_start..triangles.len());
                        }
                    }
                    let g_end = triangles.len();
                    if g_start < g_end {
                        let col = part
                            .solid_colors
                            .get(g_idx)
                            .copied()
                            .flatten()
                            .or(part.color_rgb);
                        groups.push(PreviewGroup {
                            vertex_range: if first_sub { v_start..v_end } else { 0..0 },
                            tri_range: g_start..g_end,
                            edge_range: if first_sub { e_start..e_end } else { 0..0 },
                            color_rgb: col,
                            explode_vec: if first_sub {
                                part.explode_vec
                            } else {
                                Vec3::ZERO
                            },
                        });
                        first_sub = false;
                    }
                }
                continue;
            }
        }

        triangles.extend(
            m.triangles
                .into_iter()
                .map(|[a, b, c]| [a + v_base, b + v_base, c + v_base]),
        );
        for (fid, r) in m.face_ranges {
            let shifted = (r.start + t_start)..(r.end + t_start);
            if let Some(&rgb) = face_color_map.get(&fid)
                && !shifted.is_empty()
            {
                face_colors.push((shifted.clone(), rgb));
            }
            face_ranges.push(shifted);
        }
        groups.push(PreviewGroup {
            vertex_range: v_start..v_end,
            tri_range: t_start..triangles.len(),
            edge_range: e_start..e_end,
            color_rgb: part.color_rgb,
            explode_vec: part.explode_vec,
        });
    }

    if triangles.is_empty() {
        return Err(Error::render("empty solid"));
    }

    Ok(Preview {
        positions,
        triangles,
        face_ranges,
        face_colors,
        edge_segments,
        groups,
        warnings,
    })
}

pub(crate) fn render_with(body: &Brep, options: &RenderOptions) -> Result<Vec<u8>> {
    Ok(render_report(body, options)?.png)
}

pub(crate) fn render_report(body: &Brep, options: &RenderOptions) -> Result<RenderOutput> {
    let mesh = tessellate_body_with_fallback(body)?;
    let png = mesh.render_png_with(options)?;
    Ok(RenderOutput {
        png,
        warnings: mesh.warnings,
    })
}

pub(crate) fn render_model_with(
    model: &crate::Model,
    body: &Brep,
    options: &RenderOptions,
) -> Result<Vec<u8>> {
    Ok(render_model_report(model, body, options)?.png)
}

pub(crate) fn render_model_report(
    model: &crate::Model,
    body: &Brep,
    options: &RenderOptions,
) -> Result<RenderOutput> {
    let mesh = tessellate_model_with_fallback(model, body)?;
    let png = mesh.render_png_with(options)?;
    Ok(RenderOutput {
        png,
        warnings: mesh.warnings,
    })
}

pub(crate) fn render_step_with(
    body: &Brep,
    bodies: &[springrep::step::Body],
    face_colours: &[(springrep::topo::FaceId, [f64; 3])],
    options: &RenderOptions,
) -> Result<Vec<u8>> {
    Ok(render_step_report(body, bodies, face_colours, options)?.png)
}

pub(crate) fn render_step_report(
    body: &Brep,
    bodies: &[springrep::step::Body],
    face_colours: &[(springrep::topo::FaceId, [f64; 3])],
    options: &RenderOptions,
) -> Result<RenderOutput> {
    let mesh = tessellate_step_with_fallback(body, bodies, face_colours)?;
    let png = mesh.render_png_with(options)?;
    Ok(RenderOutput {
        png,
        warnings: mesh.warnings,
    })
}

/// Render a visual geometric diff PNG comparing solid `a` (baseline) against solid `b`
/// (candidate): unchanged surfaces render neutrally, added material (`B \ A`) highlights
/// in green, and removed material (`A \ B`) highlights in coral-red.
pub(crate) fn render_diff_report(
    a: &Brep,
    b: &Brep,
    options: &RenderOptions,
) -> Result<RenderOutput> {
    validate_render_options(options)?;
    let pa = tessellate_body_with_fallback(a)?;
    let pb = tessellate_body_with_fallback(b)?;
    let mut warnings = pa.warnings.clone();
    warnings.extend(pb.warnings.iter().cloned());
    let png = render_diff_meshes(&pa, &pb, options)?;
    Ok(RenderOutput { png, warnings })
}

fn unwrap_periodic(prev: f64, val: f64, period: Option<f64>) -> f64 {
    let Some(p) = period.filter(|&p| p > 0.) else {
        return val;
    };
    val - p * ((val - prev) / p).round()
}

fn signed_area_2d(poly: &[[f64; 2]]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.;
    }
    let mut a = 0.;
    for i in 0..n {
        let p = poly[i];
        let q = poly[(i + 1) % n];
        a += p[0] * q[1] - q[0] * p[1];
    }
    0.5 * a
}

fn point_in_tri_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let cross = |o: [f64; 2], u: [f64; 2], v: [f64; 2]| {
        (u[0] - o[0]) * (v[1] - o[1]) - (u[1] - o[1]) * (v[0] - o[0])
    };
    let c1 = cross(a, b, p);
    let c2 = cross(b, c, p);
    let c3 = cross(c, a, p);
    c1 >= -1e-12 && c2 >= -1e-12 && c3 >= -1e-12
}

fn segments_properly_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let orient = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    ((o1 > 1e-12 && o2 < -1e-12) || (o1 < -1e-12 && o2 > 1e-12))
        && ((o3 > 1e-12 && o4 < -1e-12) || (o3 < -1e-12 && o4 > 1e-12))
}

fn bridge_clear(outer: &[[f64; 2]], h_pt: [f64; 2], o_idx: usize) -> bool {
    let op = outer[o_idx];
    let n = outer.len();
    for i in 0..n {
        let j = (i + 1) % n;
        if i == o_idx || j == o_idx {
            continue;
        }
        if segments_properly_intersect(h_pt, op, outer[i], outer[j]) {
            return false;
        }
    }
    true
}

/// Bridge inner hole polygons into a CCW outer loop at each hole's rightmost vertex.
fn bridge_holes_2d(mut outer: Vec<[f64; 2]>, mut holes: Vec<Vec<[f64; 2]>>) -> Vec<[f64; 2]> {
    // Process holes from rightmost maximum-X to leftmost so bridges do not cross earlier holes.
    holes.sort_by(|a, b| {
        let ax = a.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        let bx = b.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        bx.total_cmp(&ax)
    });
    for hole in holes {
        if hole.len() < 3 {
            continue;
        }
        let Some((h_idx, &h_pt)) = hole
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a[0].total_cmp(&b[0]))
        else {
            continue;
        };
        // Prefer the closest visible outer vertex to the right, then any visible vertex,
        // before falling back to nearest overall.
        let mut best_right = None;
        let mut best_right_dist = f64::INFINITY;
        let mut best_any = None;
        let mut best_any_dist = f64::INFINITY;
        for (oi, &op) in outer.iter().enumerate() {
            let d = (op[0] - h_pt[0]).hypot(op[1] - h_pt[1]);
            if bridge_clear(&outer, h_pt, oi) {
                if op[0] + 1e-12 >= h_pt[0] && d < best_right_dist {
                    best_right_dist = d;
                    best_right = Some(oi);
                }
                if d < best_any_dist {
                    best_any_dist = d;
                    best_any = Some(oi);
                }
            }
        }
        let Some(o_idx) = best_right.or(best_any).or_else(|| {
            outer
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    (a[0] - h_pt[0])
                        .hypot(a[1] - h_pt[1])
                        .total_cmp(&(b[0] - h_pt[0]).hypot(b[1] - h_pt[1]))
                })
                .map(|(i, _)| i)
        }) else {
            continue;
        };
        let mut merged = Vec::with_capacity(outer.len() + hole.len() + 2);
        merged.extend_from_slice(&outer[..=o_idx]);
        for k in 0..hole.len() {
            merged.push(hole[(h_idx + k) % hole.len()]);
        }
        merged.push(hole[h_idx]);
        merged.push(outer[o_idx]);
        merged.extend_from_slice(&outer[o_idx + 1..]);
        outer = merged;
    }
    outer
}

/// Simple ear-clipping triangulation of a 2D CCW polygon; returns triangle index triples.
fn ear_clip_2d(poly: &[[f64; 2]]) -> Option<Vec<[usize; 3]>> {
    let n = poly.len();
    if n < 3 {
        return None;
    }
    let mut idx: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n - 2);
    let mut guard = 0usize;
    let max_steps = n.saturating_mul(n).saturating_add(16);
    while idx.len() > 3 && guard < max_steps {
        guard += 1;
        let m = idx.len();
        let mut clipped = false;
        for i in 0..m {
            let a_i = idx[(i + m - 1) % m];
            let b_i = idx[i];
            let c_i = idx[(i + 1) % m];
            let (a, b, c) = (poly[a_i], poly[b_i], poly[c_i]);
            let cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if cross <= 1e-12 {
                continue;
            }
            let contains_other = idx.iter().any(|&k| {
                k != a_i
                    && k != b_i
                    && k != c_i
                    && poly[k] != a
                    && poly[k] != b
                    && poly[k] != c
                    && point_in_tri_2d(poly[k], a, b, c)
            });
            if !contains_other {
                tris.push([a_i, b_i, c_i]);
                idx.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            // Try removing a collinear ear before giving up.
            let pos = (0..m).find(|&i| {
                let a = poly[idx[(i + m - 1) % m]];
                let b = poly[idx[i]];
                let c = poly[idx[(i + 1) % m]];
                ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() <= 1e-12
            })?;
            idx.remove(pos);
        }
    }
    if idx.len() == 3 {
        tris.push([idx[0], idx[1], idx[2]]);
        Some(tris)
    } else {
        None
    }
}

fn sample_face_loop_uvs(
    body: &Brep,
    face: &springrep::topo::Face,
    lp_id: springrep::topo::LoopId,
    opts: &mesh::MeshOptions,
) -> Option<Vec<[f64; 2]>> {
    if body.is_vertex_loop(lp_id) {
        return None;
    }
    let u_per = face.surface.u_period();
    let v_per = face.surface.v_period();
    let mut pts: Vec<[f64; 2]> = Vec::new();
    for &co_id in &body.lp(lp_id).coedges {
        let co = body.coedge(co_id);
        let edge = body.edge(co.edge);
        if edge.is_degenerate() {
            continue;
        }
        let mut ts = if let Some(curve) = &edge.curve {
            mesh::edge_params(curve, edge.range.0, edge.range.1, opts)
        } else {
            vec![edge.range.0, edge.range.1]
        };
        if co.reversed {
            ts.reverse();
        }
        let uvs = body.coedge_uvs(co_id, &ts);
        if uvs.is_empty() {
            continue;
        }
        // Skip the last point of each coedge because the next coedge begins there.
        let take = if uvs.len() > 1 { uvs.len() - 1 } else { 1 };
        for uv in &uvs[..take] {
            if !(uv.x.is_finite() && uv.y.is_finite()) {
                return None;
            }
            let mut p = [uv.x, uv.y];
            if let Some(&prev) = pts.last() {
                p[0] = unwrap_periodic(prev[0], p[0], u_per);
                p[1] = unwrap_periodic(prev[1], p[1], v_per);
                if (p[0] - prev[0]).hypot(p[1] - prev[1]) <= 1e-11 {
                    continue;
                }
            }
            pts.push(p);
        }
    }
    while pts.len() >= 2
        && (pts[0][0] - pts.last().unwrap()[0]).hypot(pts[0][1] - pts.last().unwrap()[1]) <= 1e-11
    {
        pts.pop();
    }
    (pts.len() >= 3).then_some(pts)
}

fn interp_periodic_ring_v(ring: &[[f64; 2]], u: f64, u_per: f64) -> f64 {
    if ring.is_empty() {
        return 0.0;
    }
    if ring.len() == 1 {
        return ring[0][1];
    }
    let u0 = ring[0][0];
    let target = u0 + (u - u0).rem_euclid(u_per);
    for w in ring.windows(2) {
        let (a, b) = (w[0], w[1]);
        if target >= a[0] - 1e-12 && target <= b[0] + 1e-12 {
            let span = b[0] - a[0];
            let t = if span.abs() > 1e-12 {
                ((target - a[0]) / span).clamp(0.0, 1.0)
            } else {
                0.0
            };
            return a[1] + (b[1] - a[1]) * t;
        }
    }
    // Wrap across the closing gap between last and first + u_per.
    let last = *ring.last().unwrap();
    let first = [ring[0][0] + u_per, ring[0][1]];
    let span = first[0] - last[0];
    let t = if span.abs() > 1e-12 {
        ((target - last[0]) / span).clamp(0.0, 1.0)
    } else {
        0.0
    };
    last[1] + (first[1] - last[1]) * t
}

type FallbackTessellation = (
    Vec<Vec3>,
    Vec<[u32; 3]>,
    Vec<(springrep::topo::FaceId, std::ops::Range<usize>)>,
    Vec<usize>,
    usize,
);

fn fallback_tessellate_faces(body: &Brep, span: f64) -> FallbackTessellation {
    let opts = mesh::MeshOptions::new((span / 600.).max(1e-4), 0.25);
    let mut positions = Vec::new();
    let mut triangles = Vec::new();
    let mut face_ranges = Vec::new();
    let mut skipped = Vec::new();
    let mut total = 0usize;

    for (face_idx, face_id) in body.face_ids().enumerate() {
        total += 1;
        let face = body.face(face_id);
        let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
        let mut bad_loop = false;
        for &lp_id in &face.loops {
            if body.is_vertex_loop(lp_id) {
                continue;
            }
            match sample_face_loop_uvs(body, face, lp_id, &opts) {
                Some(poly) => loops.push(poly),
                None => {
                    bad_loop = true;
                    break;
                }
            }
        }
        if bad_loop || loops.is_empty() {
            skipped.push(face_idx);
            continue;
        }
        // Seamless periodic faces (e.g., a full cylindrical bore with top and bottom rings)
        // have two open loops spanning one full u-period; triangulate them as a phase-aligned quad strip.
        if let Some(u_per) = face.surface.u_period()
            && loops.len() == 2
            && loops.iter().all(|lp| {
                let du = (lp.last().unwrap()[0] - lp[0][0]).abs();
                (du - u_per).abs() < 0.25 * u_per
            })
        {
            let mut a = loops.remove(0);
            let mut b = loops.remove(0);
            if a.last().unwrap()[0] < a[0][0] {
                a.reverse();
            }
            if b.last().unwrap()[0] < b[0][0] {
                b.reverse();
            }
            let n = a.len().max(b.len()).max(16);
            let u_start = a[0][0];
            let mut pa = Vec::with_capacity(n);
            let mut pb = Vec::with_capacity(n);
            let mut valid = true;
            for i in 0..n {
                let u = u_start + (i as f64 / n as f64) * u_per;
                let va = interp_periodic_ring_v(&a, u, u_per);
                let vb = interp_periodic_ring_v(&b, u, u_per);
                let p1 = face.surface.eval(u, va);
                let p2 = face.surface.eval(u, vb);
                if !(p1.x.is_finite()
                    && p1.y.is_finite()
                    && p1.z.is_finite()
                    && p2.x.is_finite()
                    && p2.y.is_finite()
                    && p2.z.is_finite())
                {
                    valid = false;
                    break;
                }
                pa.push(p1);
                pb.push(p2);
            }
            if !valid {
                skipped.push(face_idx);
                continue;
            }
            let base_a = positions.len() as u32;
            positions.extend(pa);
            let base_b = positions.len() as u32;
            positions.extend(pb);
            let va0 = interp_periodic_ring_v(&a, u_start, u_per);
            let vb0 = interp_periodic_ring_v(&b, u_start, u_per);
            let a_higher_v = va0 > vb0;
            let flip = face.reversed ^ a_higher_v;
            let tri_start = triangles.len();
            for i in 0..n {
                let j = (i + 1) % n;
                let (i0, i1, j0, j1) = (
                    base_a + i as u32,
                    base_a + j as u32,
                    base_b + i as u32,
                    base_b + j as u32,
                );
                if flip {
                    triangles.push([i0, j0, i1]);
                    triangles.push([i1, j0, j1]);
                } else {
                    triangles.push([i0, i1, j0]);
                    triangles.push([i1, j1, j0]);
                }
            }
            face_ranges.push((face_id, tri_start..triangles.len()));
            continue;
        }
        // Largest absolute-area loop is the outer boundary; remaining loops are holes.
        let Some((outer_pos, _)) = loops
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| signed_area_2d(a).abs().total_cmp(&signed_area_2d(b).abs()))
        else {
            skipped.push(face_idx);
            continue;
        };
        let mut outer = loops.remove(outer_pos);
        let outer_area = signed_area_2d(&outer);
        if !outer_area.is_finite() || outer_area.abs() <= 1e-12 {
            skipped.push(face_idx);
            continue;
        }
        if outer_area < 0. {
            outer.reverse();
        }
        let mut holes = Vec::with_capacity(loops.len());
        for mut h in loops {
            let ha = signed_area_2d(&h);
            if !ha.is_finite() || ha.abs() <= 1e-12 {
                continue;
            }
            if ha > 0. {
                h.reverse();
            }
            holes.push(h);
        }
        let combined = if holes.is_empty() {
            outer
        } else {
            bridge_holes_2d(outer, holes)
        };
        let Some(local_tris) = ear_clip_2d(&combined) else {
            skipped.push(face_idx);
            continue;
        };
        let base = positions.len() as u32;
        let mut valid_verts = true;
        let mut face_pts = Vec::with_capacity(combined.len());
        for &[u, v] in &combined {
            let p = face.surface.eval(u, v);
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                valid_verts = false;
                break;
            }
            face_pts.push(p);
        }
        if !valid_verts {
            skipped.push(face_idx);
            continue;
        }
        positions.extend(face_pts);
        let tri_start = triangles.len();
        for [i, j, k] in local_tris {
            let tri = if face.reversed {
                [base + i as u32, base + k as u32, base + j as u32]
            } else {
                [base + i as u32, base + j as u32, base + k as u32]
            };
            triangles.push(tri);
        }
        face_ranges.push((face_id, tri_start..triangles.len()));
    }
    (positions, triangles, face_ranges, skipped, total)
}

fn dedup_clips(clips: &[ClipPlane]) -> Result<Vec<ClipPlane>> {
    let mut unique = Vec::with_capacity(clips.len());
    for &c in clips {
        if !c.offset.is_finite() {
            return Err(Error::usage("invalid non-finite clip offset"));
        }
        let norm = ClipPlane {
            offset: if c.offset == 0.0 { 0.0 } else { c.offset },
            ..c
        };
        if !unique.contains(&norm) {
            unique.push(norm);
        }
    }
    Ok(unique)
}

fn dedup_cutouts(cutouts: &[Cutout]) -> Result<Vec<Cutout>> {
    let mut unique = Vec::with_capacity(cutouts.len());
    for co in cutouts {
        co.validate_with_spec(None)?;
        let norm = co.normalized();
        if !unique.contains(&norm) {
            unique.push(norm);
        }
    }
    Ok(unique)
}

fn clip_segment_against_clips(mut a: Vec3, mut b: Vec3, clips: &[ClipPlane]) -> Option<[Vec3; 2]> {
    for &plane in clips {
        let da = plane.signed_distance(a);
        let db = plane.signed_distance(b);
        if da > 1e-9 && db > 1e-9 {
            return None;
        }
        if da <= 1e-9 && db <= 1e-9 {
            continue;
        }
        let denom = da - db;
        let t = if denom.abs() > 0. {
            (da / denom).clamp(0., 1.)
        } else {
            0.5
        };
        let mid = a + (b - a) * t;
        if da > 1e-9 {
            a = mid;
        } else {
            b = mid;
        }
    }
    (a.dist(b) > 1e-9).then_some([a, b])
}

/// Remove the open convex wedge `{ p : ∀ pl ∈ cutout.planes, pl.signed_distance(p) > 0 }`
/// from 3D segment `[a, b]`, appending 0, 1, or 2 disjoint surviving sub-segments.
fn clip_segment_against_cutout(a: Vec3, b: Vec3, cutout: &Cutout, out: &mut Vec<[Vec3; 2]>) {
    let mut t_lo = 0.0_f64;
    let mut t_hi = 1.0_f64;
    for &plane in &cutout.planes {
        let da = plane.signed_distance(a);
        let db = plane.signed_distance(b);
        if da <= 1e-9 && db <= 1e-9 {
            if a.dist(b) > 1e-9 {
                out.push([a, b]);
            }
            return;
        }
        if da > 1e-9 && db > 1e-9 {
            continue;
        }
        let denom = da - db;
        let t = if denom.abs() > 0.0 {
            (da / denom).clamp(0.0, 1.0)
        } else {
            0.5
        };
        if da > 1e-9 {
            t_hi = t_hi.min(t);
        } else {
            t_lo = t_lo.max(t);
        }
        if t_lo >= t_hi - 1e-9 {
            if a.dist(b) > 1e-9 {
                out.push([a, b]);
            }
            return;
        }
    }
    if t_lo > 1e-9 {
        let mid = a + (b - a) * t_lo;
        if a.dist(mid) > 1e-9 {
            out.push([a, mid]);
        }
    }
    if t_hi < 1.0 - 1e-9 {
        let mid = a + (b - a) * t_hi;
        if mid.dist(b) > 1e-9 {
            out.push([mid, b]);
        }
    }
}

fn clip_segment_against_all(
    a: Vec3,
    b: Vec3,
    clips: &[ClipPlane],
    cutouts: &[Cutout],
    skip_cutout: Option<usize>,
    out: &mut Vec<[Vec3; 2]>,
) {
    let Some(initial) = clip_segment_against_clips(a, b, clips) else {
        return;
    };
    let mut cur = vec![initial];
    let mut next = Vec::new();
    for (idx, co) in cutouts.iter().enumerate() {
        if skip_cutout == Some(idx) {
            continue;
        }
        next.clear();
        for &[s0, s1] in &cur {
            clip_segment_against_cutout(s0, s1, co, &mut next);
        }
        std::mem::swap(&mut cur, &mut next);
        if cur.is_empty() {
            return;
        }
    }
    out.extend(cur);
}

fn validate_render_options(options: &RenderOptions) -> Result<()> {
    for c in &options.clips {
        if !c.offset.is_finite() {
            return Err(Error::usage("invalid non-finite clip offset"));
        }
    }
    for co in &options.cutouts {
        co.validate_with_spec(None)?;
    }
    if let Some(focus) = options.focus {
        match focus {
            RenderFocus::PointRadius { center, radius } => {
                RenderFocus::point_radius(center, radius)?;
            }
            RenderFocus::Box { min, max } => {
                RenderFocus::from_box(min, max)?;
            }
        }
    }
    if let Some(mm_per_px) = options.mm_per_px
        && !(mm_per_px.is_finite() && (1e-9..=1e9).contains(&mm_per_px))
    {
        return Err(Error::usage(format!(
            "mm-per-px must be finite and within 1e-9..=1e9, got {mm_per_px}"
        )));
    }
    if !(options.explode.is_finite() && (0.0..=10.0).contains(&options.explode)) {
        return Err(Error::usage(format!(
            "explode factor must be finite and within 0.0..=10.0, got {}",
            options.explode
        )));
    }
    Ok(())
}

fn clip_preview_edges(
    edge_segments: &[[Vec3; 2]],
    cut_caps: &[CutCap],
    clips: &[ClipPlane],
    cutouts: &[Cutout],
) -> Vec<[Vec3; 2]> {
    let mut out = Vec::with_capacity(edge_segments.len());
    for &[a, b] in edge_segments {
        clip_segment_against_all(a, b, clips, cutouts, None, &mut out);
    }
    for cap in cut_caps {
        out.extend_from_slice(&cap.outline_edges);
    }
    out
}

fn render_mesh(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    tri_colors: Option<&[Option<[f64; 3]>]>,
    groups: &[PreviewGroup],
    effective_group_colors: &[Option<[f64; 3]>],
    edge_segments: &[[Vec3; 2]],
    options: &RenderOptions,
) -> Result<Vec<u8>> {
    for &tri in triangles {
        if tri.iter().any(|&i| i as usize >= vertices.len()) {
            return Err(Error::render("invalid mesh index"));
        }
    }
    validate_render_options(options)?;
    let clips = dedup_clips(&options.clips)?;
    let cutouts = dedup_cutouts(&options.cutouts)?;
    let clipped_storage;
    let (verts, tris, active_tri_colors, cut_caps) = if clips.is_empty() && cutouts.is_empty() {
        (vertices, triangles, tri_colors, Vec::new())
    } else {
        clipped_storage = clip_mesh(
            vertices,
            triangles,
            tri_colors,
            groups,
            effective_group_colors,
            &clips,
            &cutouts,
        );
        (
            clipped_storage.0.as_slice(),
            clipped_storage.1.as_slice(),
            clipped_storage.2.as_deref(),
            clipped_storage.3,
        )
    };
    if tris.is_empty() {
        return Err(Error::render("no visible faces"));
    }
    let clipped_edges_storage;
    let active_edges: &[[Vec3; 2]] = if clips.is_empty() && cutouts.is_empty() {
        edge_segments
    } else {
        clipped_edges_storage = clip_preview_edges(edge_segments, &cut_caps, &clips, &cutouts);
        &clipped_edges_storage
    };
    if options.view == RenderView::Sheet {
        render_sheet(
            verts,
            tris,
            active_tri_colors,
            active_edges,
            &cut_caps,
            &clips,
            &cutouts,
            options,
        )
    } else {
        let show_edges = options.edges.unwrap_or_else(|| {
            options.view.is_orthographic() || options.line_art || options.hidden_lines
        });
        let pixels = rasterize_panel(
            verts,
            tris,
            active_tri_colors,
            if show_edges || options.hidden_lines {
                active_edges
            } else {
                &[]
            },
            &cut_caps,
            &clips,
            &cutouts,
            options.view,
            options,
            show_edges,
            SIZE,
        )?;
        encode_rgb(SIZE, SIZE, &pixels).map_err(|e| Error::render(e.to_string()))
    }
}

pub(crate) type Segment2 = ([f64; 2], [f64; 2]);

struct CutCap {
    plane: ClipPlane,
    e1: Vec3,
    e2: Vec3,
    /// Oriented 2D boundary segments `(a, b)` in `(e1, e2)` coordinates from the
    /// original closed mesh, CCW when viewed from `+plane.normal()`.
    bands: Vec<Vec<Segment2>>,
    /// Boundary box `[min_u, min_v, max_u, max_v]` for winding queries.
    uv_bounds: [f64; 4],
    /// 3D points bounding the active exposed portion of this cap for screen scans.
    bounds_points_3d: Vec<Vec3>,
    /// Clipped 3D section outline segments (plus internal re-entrant corner creases)
    /// for crisp `--edges`, `--hidden-lines`, and `--line-art` rendering.
    outline_edges: Vec<[Vec3; 2]>,
    /// Sibling planes from the owning [`Cutout`]: a point `p` on `plane` is active
    /// iff every sibling satisfies `sib.signed_distance(p) >= -1e-9`.
    cutout_siblings: Vec<ClipPlane>,
    /// Index of the owning [`Cutout`] in `cutouts` when this cap belongs to a cutout.
    cutout_index: Option<usize>,
    /// Optional component/solid base RGB colour (`0.0..=255.0`); `None` uses default `CUT_RGB`.
    color_rgb: Option<[f64; 3]>,
}

/// Extract oriented 2D cross-section segments of a closed triangle mesh on the
/// interior limit (`d -> 0-`) of `plane`, viewed from `+plane.normal()`.
pub(crate) fn slice_plane_segments(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    plane: ClipPlane,
) -> (Vec<Segment2>, Vec<Vec3>) {
    let basis = plane.plane_basis();
    let mut segments = Vec::new();
    let mut points_3d = Vec::new();
    for tri in triangles {
        if let Some((segment, points)) =
            slice_triangle(tri.map(|i| vertices[i as usize]), plane, basis)
        {
            segments.push(segment);
            points_3d.extend(points);
        }
    }
    (segments, points_3d)
}

fn slice_triangle(
    v: [Vec3; 3],
    plane: ClipPlane,
    (e1, e2): (Vec3, Vec3),
) -> Option<(Segment2, [Vec3; 2])> {
    let project_2d = |p: Vec3| [p.dot(e1), p.dot(e2)];
    let d = [
        plane.signed_distance(v[0]),
        plane.signed_distance(v[1]),
        plane.signed_distance(v[2]),
    ];
    // Classify strictly on the kept side (`d < 0`) so boundary/step faces
    // on the discarded side never produce phantom cut caps.
    let inside = [d[0] < 0., d[1] < 0., d[2] < 0.];
    let count = inside.iter().filter(|&&b| b).count();
    if count == 0 || count == 3 {
        return None;
    }
    let (a, b, c, da, db, dc, one_inside) = if count == 1 {
        let k = inside.iter().position(|&b| b).unwrap();
        (
            v[k],
            v[(k + 1) % 3],
            v[(k + 2) % 3],
            d[k],
            d[(k + 1) % 3],
            d[(k + 2) % 3],
            true,
        )
    } else {
        let k = inside.iter().position(|&b| !b).unwrap();
        (
            v[k],
            v[(k + 1) % 3],
            v[(k + 2) % 3],
            d[k],
            d[(k + 1) % 3],
            d[(k + 2) % 3],
            false,
        )
    };
    let lerp = |p0: Vec3, p1: Vec3, d0: f64, d1: f64| {
        let denom = d0 - d1;
        let t = if denom.abs() > 0. {
            (d0 / denom).clamp(0., 1.)
        } else {
            0.5
        };
        p0 + (p1 - p0) * t
    };
    // Entering edge (outside -> inside) to exiting edge (inside -> outside)
    // yields a CCW loop when viewed from +plane.normal().
    let (enter, exit) = if one_inside {
        (lerp(c, a, dc, da), lerp(a, b, da, db))
    } else {
        (lerp(a, b, da, db), lerp(c, a, dc, da))
    };
    let p0 = project_2d(enter);
    let p1 = project_2d(exit);
    ((p1[0] - p0[0]).hypot(p1[1] - p0[1]) > 1e-12).then_some(((p0, p1), [enter, exit]))
}

type ClippedMesh = (
    Vec<Vec3>,
    Vec<[u32; 3]>,
    Option<Vec<Option<[f64; 3]>>>,
    Vec<CutCap>,
);

fn third_axis(a: ClipAxis, b: ClipAxis) -> ClipAxis {
    match (a, b) {
        (ClipAxis::X, ClipAxis::Y) | (ClipAxis::Y, ClipAxis::X) => ClipAxis::Z,
        (ClipAxis::X, ClipAxis::Z) | (ClipAxis::Z, ClipAxis::X) => ClipAxis::Y,
        _ => ClipAxis::X,
    }
}

fn axis_unit(axis: ClipAxis) -> Vec3 {
    match axis {
        ClipAxis::X => Vec3::new(1., 0., 0.),
        ClipAxis::Y => Vec3::new(0., 1., 0.),
        ClipAxis::Z => Vec3::new(0., 0., 1.),
    }
}

/// Compute 3D intervals along the intersection line `plane_r ∩ plane_s` inside a
/// solid's 2D cross-section on `plane_r`, returning `(cap_bounds_segments, reentrant_crease_segments)`.
#[allow(clippy::too_many_arguments)]
fn cutout_intersection_segments(
    plane_r: ClipPlane,
    plane_s: ClipPlane,
    e1: Vec3,
    e2: Vec3,
    segments: &[Segment2],
    bands: &[Vec<Segment2>],
    uv_bounds: [f64; 4],
    extra_clips: &[ClipPlane],
    cutouts: &[Cutout],
    cutout_index: usize,
) -> (Vec<[Vec3; 2]>, Vec<[Vec3; 2]>) {
    let t_axis = third_axis(plane_r.axis, plane_s.axis);
    let t_hat = axis_unit(t_axis);
    let origin =
        axis_unit(plane_r.axis) * plane_r.offset + axis_unit(plane_s.axis) * plane_s.offset;
    let u0 = origin.dot(e1);
    let v0 = origin.dot(e2);
    let du = t_hat.dot(e1);
    let dv = t_hat.dot(e2);
    let vertical_in_uv = du.abs() < 0.5;
    let phi = |q: [f64; 2]| if vertical_in_uv { q[0] - u0 } else { q[1] - v0 };
    let w_of = |q: [f64; 2]| {
        if vertical_in_uv {
            (q[1] - v0) / dv
        } else {
            (q[0] - u0) / du
        }
    };
    let mut crossings = Vec::new();
    for &(a, b) in segments {
        let pa = phi(a);
        let pb = phi(b);
        if (pa <= 0.0 && pb > 0.0) || (pb <= 0.0 && pa > 0.0) {
            let denom = pa - pb;
            if denom.abs() > 0.0 {
                let frac = (pa / denom).clamp(0.0, 1.0);
                let w = w_of(a) + frac * (w_of(b) - w_of(a));
                if w.is_finite() {
                    crossings.push(w);
                }
            }
        }
    }
    if crossings.len() < 2 {
        return (Vec::new(), Vec::new());
    }
    crossings.sort_by(f64::total_cmp);

    let span = ((uv_bounds[2] - uv_bounds[0]).max(uv_bounds[3] - uv_bounds[1])).max(1.0);
    let nudge = (span * 1e-6).clamp(1e-6, 1e-3);
    let s_norm = plane_s.normal();
    let is_inside = |p: Vec3| {
        let u = p.dot(e1);
        let v = p.dot(e2);
        let row = band(v, uv_bounds, bands.len());
        winding_nonzero(&bands[row], uv_bounds, u, v)
    };

    let mut bound_segs = Vec::new();
    let mut crease_segs = Vec::new();
    for win in crossings.windows(2) {
        let (w0, w1) = (win[0], win[1]);
        if w1 - w0 <= 1e-7 {
            continue;
        }
        let pm = origin + t_hat * (0.5 * (w0 + w1));
        let active_side = is_inside(pm + s_norm * nudge);
        if !active_side {
            continue;
        }
        let kept_side = is_inside(pm - s_norm * nudge);
        let p0 = origin + t_hat * w0;
        let p1 = origin + t_hat * w1;
        let mut clipped = Vec::new();
        clip_segment_against_all(
            p0,
            p1,
            extra_clips,
            cutouts,
            Some(cutout_index),
            &mut clipped,
        );
        if kept_side {
            crease_segs.extend_from_slice(&clipped);
        }
        bound_segs.extend(clipped);
    }
    (bound_segs, crease_segs)
}

#[allow(clippy::too_many_arguments)]
fn build_cut_cap(
    vertices: &[Vec3],
    tris: &[[u32; 3]],
    plane: ClipPlane,
    color_rgb: Option<[f64; 3]>,
    cutout_siblings: Vec<ClipPlane>,
    cutout_index: Option<usize>,
    plane_idx_in_cutout: usize,
    all_cutout_planes: &[ClipPlane],
    clips: &[ClipPlane],
    cutouts: &[Cutout],
) -> Option<CutCap> {
    let (e1, e2) = plane.plane_basis();
    let (segments, points_3d) = slice_plane_segments(vertices, tris, plane);
    if segments.is_empty() {
        return None;
    }
    let mut uv_bounds = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    for &(a, b) in &segments {
        uv_bounds[0] = uv_bounds[0].min(a[0]).min(b[0]);
        uv_bounds[1] = uv_bounds[1].min(a[1]).min(b[1]);
        uv_bounds[2] = uv_bounds[2].max(a[0]).max(b[0]);
        uv_bounds[3] = uv_bounds[3].max(a[1]).max(b[1]);
    }
    let bands = segment_bands(segments.clone(), uv_bounds);

    // Build half-space constraints for clipping the cap's boundary edges:
    // keep all global `clips` AND all `sib.signed_distance(p) >= 0` (`sib.flipped()`).
    let mut boundary_clips: Vec<ClipPlane> =
        Vec::with_capacity(clips.len() + cutout_siblings.len());
    for &c in clips {
        if c != plane {
            boundary_clips.push(c);
        }
    }
    for &sib in &cutout_siblings {
        boundary_clips.push(sib.flipped());
    }

    let mut outline_edges = Vec::new();
    for &[a, b] in points_3d.as_chunks::<2>().0 {
        clip_segment_against_all(
            a,
            b,
            &boundary_clips,
            cutouts,
            cutout_index,
            &mut outline_edges,
        );
    }

    let mut bounds_points_3d = Vec::with_capacity(outline_edges.len() * 2);
    for &[a, b] in &outline_edges {
        bounds_points_3d.push(a);
        bounds_points_3d.push(b);
    }

    // For a Cutout cap, also compute intersection intervals with every sibling plane so:
    // 1. `bounds_points_3d` tightly covers any exposed corner on the intersection line, and
    // 2. each internal re-entrant corner crease (`plane_r ∩ plane_s`, for `r < s`) is emitted
    //    once in `outline_edges` for crisp `--edges`, `--hidden-lines`, and `--line-art`.
    if let Some(c_idx) = cutout_index {
        for (s_idx, &plane_s) in all_cutout_planes.iter().enumerate() {
            if s_idx == plane_idx_in_cutout {
                continue;
            }
            let mut extra_clips: Vec<ClipPlane> = Vec::with_capacity(clips.len() + 1);
            for &c in clips {
                if c != plane && c != plane_s {
                    extra_clips.push(c);
                }
            }
            for (t_idx, &plane_t) in all_cutout_planes.iter().enumerate() {
                if t_idx != plane_idx_in_cutout && t_idx != s_idx {
                    extra_clips.push(plane_t.flipped());
                }
            }
            let (bound_segs, crease_segs) = cutout_intersection_segments(
                plane,
                plane_s,
                e1,
                e2,
                &segments,
                &bands,
                uv_bounds,
                &extra_clips,
                cutouts,
                c_idx,
            );
            for &[a, b] in &bound_segs {
                bounds_points_3d.push(a);
                bounds_points_3d.push(b);
            }
            if plane_idx_in_cutout < s_idx {
                outline_edges.extend(crease_segs);
            }
        }
    }

    if bounds_points_3d.is_empty() {
        return None;
    }

    Some(CutCap {
        plane,
        e1,
        e2,
        bands,
        uv_bounds,
        bounds_points_3d,
        outline_edges,
        cutout_siblings,
        cutout_index,
        color_rgb,
    })
}

fn clip_mesh(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    tri_colors: Option<&[Option<[f64; 3]>]>,
    groups: &[PreviewGroup],
    effective_group_colors: &[Option<[f64; 3]>],
    clips: &[ClipPlane],
    cutouts: &[Cutout],
) -> ClippedMesh {
    let has_colors = tri_colors.is_some();
    let use_groups = !groups.is_empty()
        && (groups.len() >= 2 || effective_group_colors.iter().any(Option::is_some));

    // Collect cut-cap loops from the original closed mesh so each plane's
    // cross-section consists of closed loops even when multiple planes intersect.
    // Slice each solid/component group separately so every solid carries its own
    // tinted section cap and independent internal crease lines.
    let mut caps = Vec::with_capacity(clips.len() + cutouts.len() * 2);
    let mut emit_plane_caps = |plane: ClipPlane,
                               siblings: Vec<ClipPlane>,
                               cutout_index: Option<usize>,
                               plane_idx: usize,
                               all_cutout_planes: &[ClipPlane]| {
        if use_groups {
            for (g_idx, g) in groups.iter().enumerate() {
                let start = g.tri_range.start.min(triangles.len());
                let end = g.tri_range.end.min(triangles.len());
                if start < end {
                    let col = effective_group_colors.get(g_idx).copied().flatten();
                    if let Some(cap) = build_cut_cap(
                        vertices,
                        &triangles[start..end],
                        plane,
                        col,
                        siblings.clone(),
                        cutout_index,
                        plane_idx,
                        all_cutout_planes,
                        clips,
                        cutouts,
                    ) {
                        caps.push(cap);
                    }
                }
            }
        } else if let Some(cap) = build_cut_cap(
            vertices,
            triangles,
            plane,
            None,
            siblings,
            cutout_index,
            plane_idx,
            all_cutout_planes,
            clips,
            cutouts,
        ) {
            caps.push(cap);
        }
    };

    for &plane in clips {
        emit_plane_caps(plane, Vec::new(), None, 0, &[]);
    }
    for (c_idx, co) in cutouts.iter().enumerate() {
        for (p_idx, &plane) in co.planes.iter().enumerate() {
            let siblings: Vec<ClipPlane> = co
                .planes
                .iter()
                .enumerate()
                .filter_map(|(k, &pl)| (k != p_idx).then_some(pl))
                .collect();
            emit_plane_caps(plane, siblings, Some(c_idx), p_idx, &co.planes);
        }
    }

    // Sequentially clip exterior triangles against every half-space clip, then
    // partition into mutually disjoint convex slabs for each subtractive cutout.
    let mut current: Vec<([Vec3; 3], Option<[f64; 3]>)> = triangles
        .iter()
        .enumerate()
        .map(|(idx, &[a, b, c])| {
            let col = tri_colors.and_then(|tc| tc[idx]);
            (
                [
                    vertices[a as usize],
                    vertices[b as usize],
                    vertices[c as usize],
                ],
                col,
            )
        })
        .collect();
    let mut next = Vec::new();
    for &plane in clips {
        next.clear();
        for &(tri, col) in &current {
            clip_triangle_against_plane(tri, col, plane, &mut next);
        }
        std::mem::swap(&mut current, &mut next);
    }
    for co in cutouts {
        next.clear();
        let mut remainder: Vec<([Vec3; 3], Option<[f64; 3]>)> = Vec::new();
        let mut next_rem: Vec<([Vec3; 3], Option<[f64; 3]>)> = Vec::new();
        for &(tri, col) in &current {
            // Slab 0: P_0 <= 0 (kept directly)
            clip_triangle_against_plane(tri, col, co.planes[0], &mut next);
            // Remainder enters P_0 >= 0
            remainder.clear();
            clip_triangle_against_plane(tri, col, co.planes[0].flipped(), &mut remainder);
            for (k, &plane_k) in co.planes.iter().enumerate().skip(1) {
                if remainder.is_empty() {
                    break;
                }
                for &(rtri, rcol) in &remainder {
                    clip_triangle_against_plane(rtri, rcol, plane_k, &mut next);
                }
                if k + 1 < co.planes.len() {
                    next_rem.clear();
                    for &(rtri, rcol) in &remainder {
                        clip_triangle_against_plane(rtri, rcol, plane_k.flipped(), &mut next_rem);
                    }
                    std::mem::swap(&mut remainder, &mut next_rem);
                }
            }
        }
        std::mem::swap(&mut current, &mut next);
    }

    let mut out_verts = Vec::with_capacity(current.len() * 3);
    let mut out_tris = Vec::with_capacity(current.len());
    let mut out_colors = has_colors.then(|| Vec::with_capacity(current.len()));
    for ([a, b, c], col) in current {
        let base = out_verts.len() as u32;
        out_verts.push(a);
        out_verts.push(b);
        out_verts.push(c);
        out_tris.push([base, base + 1, base + 2]);
        if let Some(ref mut cols) = out_colors {
            cols.push(col);
        }
    }
    (out_verts, out_tris, out_colors, caps)
}

/// Derive a distinct darkened/cross-toned section-cap shade from a solid's base
/// RGB colour (`0.0..=255.0`) so cut faces contrast clearly against both lit
/// exterior surfaces and adjacent solids without washing out toward white.
fn section_cap_rgb(rgb: [f64; 3]) -> [f64; 3] {
    let lum = (rgb[0] + rgb[1] + rgb[2]) / 3.0;
    let target_lum = if lum < 64.0 {
        (lum * 1.15 + 26.0).min(96.0)
    } else {
        lum * 0.72
    };
    let sat_boost = 1.18;
    [
        (target_lum + (rgb[0] - lum) * sat_boost).clamp(16.0, 240.0),
        (target_lum + (rgb[1] - lum) * sat_boost).clamp(16.0, 240.0),
        (target_lum + (rgb[2] - lum) * sat_boost).clamp(16.0, 240.0),
    ]
}

fn cap_point_active(cap: &CutCap, p: Vec3, clips: &[ClipPlane], cutouts: &[Cutout]) -> bool {
    if cap
        .cutout_siblings
        .iter()
        .any(|&sib| sib.signed_distance(p) < -1e-9)
    {
        return false;
    }
    if clips
        .iter()
        .any(|&other| other != cap.plane && other.signed_distance(p) > 1e-9)
    {
        return false;
    }
    if cutouts
        .iter()
        .enumerate()
        .any(|(idx, co)| cap.cutout_index != Some(idx) && co.removes(p))
    {
        return false;
    }
    true
}

fn clip_triangle_against_plane(
    tri: [Vec3; 3],
    color: Option<[f64; 3]>,
    plane: ClipPlane,
    out: &mut Vec<([Vec3; 3], Option<[f64; 3]>)>,
) {
    let d = [
        plane.signed_distance(tri[0]),
        plane.signed_distance(tri[1]),
        plane.signed_distance(tri[2]),
    ];
    // Coplanar triangles survive only when their outward normal agrees with
    // the clip plane's outward normal (the solid lies on the kept side).
    if d.iter().all(|&x| x.abs() <= 1e-12) {
        let normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
        if normal.dot(plane.normal()) > 0. {
            out.push((tri, color));
        }
        return;
    }
    let inside = [d[0] < 0., d[1] < 0., d[2] < 0.];
    let count = inside.iter().filter(|&&b| b).count();
    if count == 0 {
        return;
    }
    if count == 3 {
        out.push((tri, color));
        return;
    }
    let lerp = |p0: Vec3, p1: Vec3, d0: f64, d1: f64| {
        let denom = d0 - d1;
        let t = if denom.abs() > 0. {
            (d0 / denom).clamp(0., 1.)
        } else {
            0.5
        };
        p0 + (p1 - p0) * t
    };
    if count == 1 {
        let k = inside.iter().position(|&b| b).unwrap();
        let (a, b, c) = (tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]);
        let (da, db, dc) = (d[k], d[(k + 1) % 3], d[(k + 2) % 3]);
        let p_ab = lerp(a, b, da, db);
        let p_ca = lerp(c, a, dc, da);
        out.push(([a, p_ab, p_ca], color));
    } else {
        let k = inside.iter().position(|&b| !b).unwrap();
        let (a, b, c) = (tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]);
        let (da, db, dc) = (d[k], d[(k + 1) % 3], d[(k + 2) % 3]);
        let p_ab = lerp(a, b, da, db);
        let p_ca = lerp(c, a, dc, da);
        out.push(([b, c, p_ca], color));
        out.push(([b, p_ca, p_ab], color));
    }
}

fn segment_bands(segments: Vec<Segment2>, bounds: [f64; 4]) -> Vec<Vec<Segment2>> {
    // A winding crossing can only involve segments spanning the sample's
    // v coordinate. Both endpoints are included to keep tie handling exact.
    // Bound the index to three segment copies per input on average.
    let mut count = 64;
    while count > 1
        && segments
            .iter()
            .map(|&(a, b)| band(a[1], bounds, count).abs_diff(band(b[1], bounds, count)) + 1)
            .sum::<usize>()
            > segments.len() * 3
    {
        count /= 2;
    }
    let mut bands = vec![Vec::new(); count];
    for (a, b) in segments {
        let lo = band(a[1].min(b[1]), bounds, count);
        let hi = band(a[1].max(b[1]), bounds, count);
        for row in &mut bands[lo..=hi] {
            row.push((a, b));
        }
    }
    bands
}

fn band(v: f64, bounds: [f64; 4], count: usize) -> usize {
    (((v - bounds[1]) / (bounds[3] - bounds[1]) * count as f64) as usize).min(count - 1)
}

fn winding_nonzero(segments: &[Segment2], uv_bounds: [f64; 4], u: f64, v: f64) -> bool {
    if u < uv_bounds[0] || u > uv_bounds[2] || v < uv_bounds[1] || v > uv_bounds[3] {
        return false;
    }
    let mut winding = 0i32;
    for &(a, b) in segments {
        if a[1] <= v {
            if b[1] > v && (b[0] - a[0]) * (v - a[1]) - (u - a[0]) * (b[1] - a[1]) > 0. {
                winding += 1;
            }
        } else if b[1] <= v && (b[0] - a[0]) * (v - a[1]) - (u - a[0]) * (b[1] - a[1]) < 0. {
            winding -= 1;
        }
    }
    winding != 0
}

// Intersect the row with the triangle's three inward half-planes.
// These bounds only prune candidates. The original barycentric test below
// still decides coverage, including shared edges and the depth tie order.
fn row_span(
    mut span: std::ops::Range<usize>,
    edges: &[(Vec3, Vec3); 3],
    y: f64,
    margin: f64,
) -> std::ops::Range<usize> {
    for &(p, d) in edges {
        // Horizontal edges cannot narrow the row. Skip almost horizontal
        // ones too, to avoid amplifying roundoff.
        if d.y.abs() < 1e-6 {
            continue;
        }
        // cross(d, sample - p) >= -margin, with sample.x = i + 0.5.
        let boundary = p.x + ((y - p.y) * d.x + margin) / d.y;
        if d.y > 0. {
            span.end = span.end.min(boundary.ceil() as usize);
        } else {
            span.start = span.start.max(boundary as usize);
        }
    }
    span
}

/// Liang-Barsky clip of a 2D segment `(a, b)` against `[0, lim] × [0, lim]`.
/// Returns clipped `(t0, t1)` in `[0, 1]` when any portion enters the viewport.
fn clip_2d_viewport(a: Vec3, b: Vec3, lim: f64) -> Option<(f64, f64)> {
    if !(a.x.is_finite() && a.y.is_finite() && b.x.is_finite() && b.y.is_finite()) {
        return None;
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p, q) in [(-dx, a.x), (dx, lim - a.x), (-dy, a.y), (dy, lim - a.y)] {
        if p.abs() <= 1e-12 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return None;
                }
                t0 = t0.max(r);
            } else {
                if r < t0 {
                    return None;
                }
                t1 = t1.min(r);
            }
        }
    }
    (t0 <= t1).then_some((t0, t1))
}

fn blend_rgb(dst: [u8; 3], src: [u8; 3], alpha: f64) -> [u8; 3] {
    let inv = 1.0 - alpha;
    [
        (dst[0] as f64 * inv + src[0] as f64 * alpha).round() as u8,
        (dst[1] as f64 * inv + src[1] as f64 * alpha).round() as u8,
        (dst[2] as f64 * inv + src[2] as f64 * alpha).round() as u8,
    ]
}

fn nice_step_mm(target: f64) -> f64 {
    if !(target.is_finite() && target > 0.0) {
        return 1.0;
    }
    let exp = target.log10().floor();
    let base = 10.0_f64.powf(exp);
    let frac = target / base;
    let mult = if frac <= 1.0 {
        1.0
    } else if frac <= 2.0 {
        2.0
    } else if frac <= 5.0 {
        5.0
    } else {
        10.0
    };
    mult * base
}

/// Largest `{1, 2, 5} × 10^k <= target`, guaranteeing `bar_px ∈ [0.4 * max_px, max_px]`.
fn nice_step_floor_mm(target: f64) -> Option<f64> {
    if !(target.is_finite() && target > 0.0) {
        return None;
    }
    let exp = target.log10().floor();
    let base = 10.0_f64.powf(exp);
    if !(base.is_finite() && base > 0.0) {
        return None;
    }
    let frac = target / base;
    let mult = if frac >= 5.0 {
        5.0
    } else if frac >= 2.0 {
        2.0
    } else {
        1.0
    };
    let step = mult * base;
    (step.is_finite() && step > 0.0).then_some(step)
}

fn format_mm_label(mm: f64) -> Option<String> {
    if !(mm.is_finite() && (1e-4..1e9).contains(&mm)) {
        return None;
    }
    if mm >= 0.5 && (mm - mm.round()).abs() < 1e-6 {
        Some(format!("{}MM", mm.round() as i64))
    } else if mm >= 0.01 {
        let s = format!("{mm:.2}");
        let s = s.trim_end_matches('0').trim_end_matches('.');
        (!s.is_empty()).then(|| format!("{s}MM"))
    } else {
        let s = format!("{mm:.4}");
        let s = s.trim_end_matches('0').trim_end_matches('.');
        (!s.is_empty()).then(|| format!("{s}MM"))
    }
}

fn compute_camera_fit(
    points: &[Vec3],
    project: &impl Fn(Vec3) -> Vec3,
    focus: Option<RenderFocus>,
    mm_per_px: Option<f64>,
    panel_size: usize,
) -> Result<(f64, f64, f64)> {
    let n = 2 * panel_size;
    let (cx, cy, auto_scale) = if let Some(target) = focus {
        let corners = target.corners().map(project);
        let lo_x = corners.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        let hi_x = corners
            .iter()
            .map(|p| p.x)
            .fold(f64::NEG_INFINITY, f64::max);
        let lo_y = corners.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        let hi_y = corners
            .iter()
            .map(|p| p.y)
            .fold(f64::NEG_INFINITY, f64::max);
        let cx = (lo_x + hi_x) * 0.5;
        let cy = (lo_y + hi_y) * 0.5;
        let span_xy = (hi_x - lo_x).max(hi_y - lo_y);
        let scale = n as f64 / (span_xy * 1.15);
        (cx, cy, scale)
    } else {
        let bounds = |f: fn(&Vec3) -> f64| {
            let lo = points.iter().map(f).fold(f64::INFINITY, f64::min);
            let hi = points.iter().map(f).fold(f64::NEG_INFINITY, f64::max);
            ((lo + hi) * 0.5, hi - lo)
        };
        let (cx, w) = bounds(|p| p.x);
        let (cy, h) = bounds(|p| p.y);
        let scale = n as f64 * 0.88 / w.max(h);
        (cx, cy, scale)
    };
    let scale = if let Some(mpp) = mm_per_px {
        // 2x supersampling: 1 output pixel = 2 subpixels = `mpp` mm.
        2.0 / mpp
    } else {
        auto_scale
    };
    if !(cx.is_finite() && cy.is_finite() && scale.is_finite() && scale > 0.) {
        return Err(Error::render("empty preview"));
    }
    Ok((cx, cy, scale))
}

fn draw_orthographic_grid(
    colors: &mut [[u8; 3]],
    depth: &[f64],
    n: usize,
    cx: f64,
    cy: f64,
    scale: f64,
) {
    let half = (n / 2) as f64;
    let mm_per_px = 2.0 / scale;
    let target = mm_per_px * 44.0;
    if !(target.is_finite() && target > 0.0) {
        return;
    }
    let step_mm = nice_step_mm(target);
    if !(step_mm.is_finite() && step_mm > 0.0) {
        return;
    }
    let sx_min = cx - half / scale;
    let sx_max = cx + half / scale;
    let sy_min = cy - half / scale;
    let sy_max = cy + half / scale;
    if !(sx_min.is_finite() && sx_max.is_finite() && sy_min.is_finite() && sy_max.is_finite()) {
        return;
    }

    const MAX_EXACT_INT: f64 = (1i64 << 52) as f64;
    let n_lim = n as f64 + 2.0;

    let kx0_f = (sx_min / step_mm).floor();
    let kx1_f = (sx_max / step_mm).ceil();
    if kx0_f.is_finite()
        && kx1_f.is_finite()
        && kx1_f >= kx0_f
        && (kx1_f - kx0_f) <= 256.0
        && kx0_f.abs() <= MAX_EXACT_INT
        && kx1_f.abs() <= MAX_EXACT_INT
    {
        for k in (kx0_f as i64)..=(kx1_f as i64) {
            let gx = k as f64 * step_mm;
            let px_f = ((gx - cx) * scale + half).round();
            if !px_f.is_finite() || px_f < -2.0 || px_f > n_lim {
                continue;
            }
            let px = px_f as isize;
            let color = if k == 0 {
                GRID_AXIS_RGB
            } else {
                GRID_MINOR_RGB
            };
            for dx in 0..=1isize {
                let xx = px + dx;
                if xx < 0 || xx >= n as isize {
                    continue;
                }
                let x = xx as usize;
                for y in 0..n {
                    let idx = y * n + x;
                    if !depth[idx].is_finite() {
                        colors[idx] = color;
                    }
                }
            }
        }
    }

    let ky0_f = (sy_min / step_mm).floor();
    let ky1_f = (sy_max / step_mm).ceil();
    if ky0_f.is_finite()
        && ky1_f.is_finite()
        && ky1_f >= ky0_f
        && (ky1_f - ky0_f) <= 256.0
        && ky0_f.abs() <= MAX_EXACT_INT
        && ky1_f.abs() <= MAX_EXACT_INT
    {
        for k in (ky0_f as i64)..=(ky1_f as i64) {
            let gy = k as f64 * step_mm;
            let py_f = ((gy - cy) * scale + half).round();
            if !py_f.is_finite() || py_f < -2.0 || py_f > n_lim {
                continue;
            }
            let py = py_f as isize;
            let color = if k == 0 {
                GRID_AXIS_RGB
            } else {
                GRID_MINOR_RGB
            };
            for dy in 0..=1isize {
                let yy = py + dy;
                if yy < 0 || yy >= n as isize {
                    continue;
                }
                let row = yy as usize * n;
                for x in 0..n {
                    let idx = row + x;
                    if !depth[idx].is_finite() {
                        colors[idx] = color;
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_edge_overlay(
    colors: &mut [[u8; 3]],
    depth: &[f64],
    edge_segments: &[[Vec3; 2]],
    project: &impl Fn(Vec3) -> Vec3,
    cx: f64,
    cy: f64,
    scale: f64,
    n: usize,
    panel_size: usize,
    outline_gap: f64,
    visible_ink: [u8; 3],
    hidden_rgb: [u8; 3],
    hidden_alpha: f64,
    draw_visible: bool,
    draw_hidden: bool,
    visible_mask: Option<&[bool]>,
) {
    if edge_segments.is_empty() || !(draw_visible || draw_hidden) {
        return;
    }
    let half = panel_size as f64;
    let lim = (n - 1) as f64;
    let depth_bias = 1.0 * (panel_size as f64 / SIZE as f64).max(0.5);

    // Draw hidden dashes into a coverage mask first so overlapping 2x2 brushes blend once
    // at exact `hidden_alpha`, and visible edges always paint cleanly on top.
    if draw_hidden {
        let mut hidden_mask = vec![false; n * n];
        let mut running_px = 0.0_f64;
        let mut prev_end: Option<Vec3> = None;
        for &[p0, p1] in edge_segments {
            let a = (project(p0) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            let b = (project(p1) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            if !(a.z.is_finite() && b.z.is_finite()) {
                prev_end = None;
                running_px = 0.0;
                continue;
            }
            if prev_end.is_none_or(|pe| pe.dist(p0) > 1e-9) {
                running_px = 0.0;
            }
            let full_len_px = (b.x - a.x).hypot(b.y - a.y) * 0.5;
            let seg_start_px = running_px;
            if full_len_px.is_finite() {
                running_px += full_len_px;
            }
            prev_end = Some(p1);

            let Some((t0, t1)) = clip_2d_viewport(a, b, lim) else {
                continue;
            };
            let s0 = a + (b - a) * t0;
            let s1 = a + (b - a) * t1;
            let steps = (s1.x - s0.x).abs().max((s1.y - s0.y).abs()).ceil().max(1.) as usize;
            let steps = steps.min(n * 2);
            for step in 0..=steps {
                let t = step as f64 / steps as f64;
                let dist_px = seg_start_px + (t0 + t * (t1 - t0)) * full_len_px;
                if !dist_px.is_finite() || (dist_px % 10.0) >= 5.0 {
                    continue;
                }
                let q = s0 + (s1 - s0) * t;
                let ix = (q.x - 0.5).floor() as isize;
                let iy = (q.y - 0.5).floor() as isize;
                let cx_i = q.x.floor() as isize;
                let cy_i = q.y.floor() as isize;
                if cx_i < 0 || cy_i < 0 || cx_i >= n as isize || cy_i >= n as isize {
                    continue;
                }
                let idx = cy_i as usize * n + cx_i as usize;
                let center_d = depth[idx];
                if !center_d.is_finite() {
                    continue;
                }
                let mut ref_depth = center_d;
                let x_lo = (cx_i - 1).max(0) as usize;
                let x_hi = (cx_i + 1).min(n as isize - 1) as usize;
                let y_lo = (cy_i - 1).max(0) as usize;
                let y_hi = (cy_i + 1).min(n as isize - 1) as usize;
                for yy in y_lo..=y_hi {
                    for xx in x_lo..=x_hi {
                        let d = depth[yy * n + xx];
                        if d.is_finite() && (center_d - d).abs() <= outline_gap {
                            ref_depth = ref_depth.min(d);
                        }
                    }
                }
                if q.z + depth_bias >= ref_depth {
                    continue;
                }
                for dy in 0..=1isize {
                    let yy = iy + dy;
                    if yy < 0 || yy >= n as isize {
                        continue;
                    }
                    for dx in 0..=1isize {
                        let xx = ix + dx;
                        if xx < 0 || xx >= n as isize {
                            continue;
                        }
                        hidden_mask[yy as usize * n + xx as usize] = true;
                    }
                }
            }
        }
        for (c, &covered) in colors.iter_mut().zip(&hidden_mask) {
            if covered {
                *c = blend_rgb(*c, hidden_rgb, hidden_alpha);
            }
        }
    }

    if draw_visible {
        for &[p0, p1] in edge_segments {
            let a = (project(p0) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            let b = (project(p1) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            if !(a.z.is_finite() && b.z.is_finite()) {
                continue;
            }
            let Some((t0, t1)) = clip_2d_viewport(a, b, lim) else {
                continue;
            };
            let s0 = a + (b - a) * t0;
            let s1 = a + (b - a) * t1;
            let steps = (s1.x - s0.x).abs().max((s1.y - s0.y).abs()).ceil().max(1.) as usize;
            let steps = steps.min(n * 2);
            for step in 0..=steps {
                let t = step as f64 / steps as f64;
                let q = s0 + (s1 - s0) * t;
                let ix = (q.x - 0.5).floor() as isize;
                let iy = (q.y - 0.5).floor() as isize;
                let cx_i = q.x.floor() as isize;
                let cy_i = q.y.floor() as isize;
                if cx_i < 0 || cy_i < 0 || cx_i >= n as isize || cy_i >= n as isize {
                    continue;
                }
                let idx = cy_i as usize * n + cx_i as usize;
                let center_d = depth[idx];
                if center_d.is_finite() {
                    let mut ref_depth = center_d;
                    let x_lo = (cx_i - 1).max(0) as usize;
                    let x_hi = (cx_i + 1).min(n as isize - 1) as usize;
                    let y_lo = (cy_i - 1).max(0) as usize;
                    let y_hi = (cy_i + 1).min(n as isize - 1) as usize;
                    for yy in y_lo..=y_hi {
                        for xx in x_lo..=x_hi {
                            let d = depth[yy * n + xx];
                            if d.is_finite() && (center_d - d).abs() <= outline_gap {
                                ref_depth = ref_depth.min(d);
                            }
                        }
                    }
                    if q.z + depth_bias < ref_depth {
                        continue;
                    }
                } else if visible_mask.is_some() {
                    continue;
                }
                for dy in 0..=1isize {
                    let yy = iy + dy;
                    if yy < 0 || yy >= n as isize {
                        continue;
                    }
                    for dx in 0..=1isize {
                        let xx = ix + dx;
                        if xx < 0 || xx >= n as isize {
                            continue;
                        }
                        let k = yy as usize * n + xx as usize;
                        if visible_mask.is_none_or(|m| m[k]) {
                            colors[k] = visible_ink;
                        }
                    }
                }
            }
        }
    }
}

fn draw_scale_bar(pixels: &mut [[u8; 3]], width: usize, height: usize, scale: f64) {
    let mm_per_px = 2.0 / scale;
    let max_bar_px = (width / 3).clamp(48, 160) as f64;
    let Some(bar_mm) = nice_step_floor_mm(mm_per_px * max_bar_px) else {
        return;
    };
    let bar_px = (bar_mm / mm_per_px).round();
    if !(bar_px.is_finite() && bar_px >= 8.0 && bar_px <= width.saturating_sub(28) as f64) {
        return;
    }
    let Some(label) = format_mm_label(bar_mm) else {
        return;
    };
    let bar_len = bar_px as usize;
    let margin = 12usize;
    if width < bar_len + margin * 2 || height < 30 {
        return;
    }
    let x1 = width - margin;
    let x0 = x1 - bar_len;
    let y_bar = height - margin;
    let label_w = label.len().saturating_mul(7).saturating_sub(2);
    let lx = x1
        .saturating_sub(label_w)
        .min(x0 + bar_len.saturating_sub(label_w) / 2);

    // Subtle translucent plate behind scale bar and label for readability over geometry.
    let bx0 = x0.min(lx).saturating_sub(5);
    let bx1 = (x1 + 4).min(width - 1);
    let by0 = y_bar.saturating_sub(15);
    let by1 = (y_bar + 4).min(height - 1);
    for y in by0..=by1 {
        for x in bx0..=bx1 {
            let idx = y * width + x;
            pixels[idx] = blend_rgb(pixels[idx], WHITE_BG, 0.78);
        }
    }
    for x in x0..=x1 {
        pixels[y_bar * width + x] = LABEL_RGB;
        if y_bar > 0 {
            pixels[(y_bar - 1) * width + x] = LABEL_RGB;
        }
    }
    for dy in 0..=4usize {
        if let Some(y) = y_bar.checked_sub(dy) {
            pixels[y * width + x0] = LABEL_RGB;
            pixels[y * width + x1] = LABEL_RGB;
        }
    }
    let ly = y_bar.saturating_sub(12);
    draw_label(pixels, width, lx, ly, &label);
}

fn draw_diff_legend(canvas: &mut [[u8; 3]], width: usize, height: usize) {
    let entries: [([u8; 3], &str); 3] = [
        (DIFF_ADDED_RGB.map(|v| (v * 0.85) as u8), "+ADD"),
        (DIFF_REMOVED_RGB.map(|v| (v * 0.85) as u8), "-REM"),
        (DIFF_UNCHANGED_RGB.map(|v| (v * 0.85) as u8), "SAME"),
    ];
    let box_w = 166usize;
    let box_h = 19usize;
    if width < box_w + 12 || height < box_h + 12 {
        return;
    }
    let x0 = width - box_w - 8;
    let y0 = 6usize;
    for y in y0..y0 + box_h {
        for x in x0..x0 + box_w {
            let idx = y * width + x;
            canvas[idx] = blend_rgb(canvas[idx], WHITE_BG, 0.86);
        }
    }
    for x in x0..x0 + box_w {
        canvas[y0 * width + x] = BORDER_RGB;
        canvas[(y0 + box_h - 1) * width + x] = BORDER_RGB;
    }
    for y in y0..y0 + box_h {
        canvas[y * width + x0] = BORDER_RGB;
        canvas[y * width + (x0 + box_w - 1)] = BORDER_RGB;
    }
    let mut cx = x0 + 6;
    let ty = y0 + 6;
    for (swatch, text) in entries {
        for dy in 0..7 {
            for dx in 0..7 {
                canvas[(ty + dy) * width + (cx + dx)] = swatch;
            }
        }
        cx += 10;
        draw_label(canvas, width, cx, ty, text);
        cx += text.len() * 7 + 16;
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_panel(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    tri_colors: Option<&[Option<[f64; 3]>]>,
    edge_segments: &[[Vec3; 2]],
    cut_caps: &[CutCap],
    clips: &[ClipPlane],
    cutouts: &[Cutout],
    preset: RenderView,
    options: &RenderOptions,
    show_edges: bool,
    panel_size: usize,
) -> Result<Vec<[u8; 3]>> {
    let n = 2 * panel_size;
    let (view, right) = preset.camera();
    let up = view.cross(right);
    let right_norm = right.norm();
    let up_norm = up.norm();
    let view_norm = view.norm();

    // Preserve exact division order so default `iso` stays byte-identical to render_png.
    let project = |p: Vec3| {
        Vec3::new(
            p.dot(right) / right_norm,
            -p.dot(up) / up_norm,
            p.dot(view) / view_norm,
        )
    };
    let mut points: Vec<_> = vertices.iter().map(|&p| project(p)).collect();
    let (cx, cy, scale) = compute_camera_fit(
        &points,
        &project,
        options.focus,
        options.mm_per_px,
        panel_size,
    )?;
    let half = panel_size as f64;
    for p in &mut points {
        *p = (*p - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
    }

    let bg_color = if options.line_art { WHITE_BG } else { BG };
    let ink_color = if options.line_art {
        LINE_ART_INK
    } else {
        OUTLINE
    };
    let mut depth = vec![f64::NEG_INFINITY; n * n];
    let mut colors = vec![bg_color; n * n];
    let has_clips = !clips.is_empty() || !cutouts.is_empty();
    let light = Vec3::new(-0.42, -0.72, 0.55);

    for (tri_idx, &triangle) in triangles.iter().enumerate() {
        let [a, b, c] = triangle.map(|i| points[i as usize]);
        let u = b - a;
        let v = c - a;
        let normal = u.cross(v);
        let normal_norm = normal.norm();
        if !(normal.z.is_finite() && normal.z.abs() >= 1e-10 && normal_norm.is_finite()) {
            continue;
        }
        let color = if options.line_art {
            WHITE_BG
        } else {
            let n_screen = normal * (normal.z.signum() / normal_norm);
            let shade = 0.48 + 0.52 * n_screen.dot(light).max(0.);
            let custom = tri_colors.and_then(|tc| tc[tri_idx]);
            let base_rgb = match (custom, has_clips && normal.z > 0.) {
                (Some(rgb), true) => rgb.map(|c| c * 0.72),
                (Some(rgb), false) => rgb,
                (None, true) => BACKFACE_RGB,
                (None, false) => SURFACE_RGB,
            };
            base_rgb.map(|t| (t * shade) as u8)
        };
        let range = |x: f64, y: f64, z: f64| {
            let lo = x.min(y).min(z);
            let hi = x.max(y).max(z);
            if hi <= 0. || lo >= n as f64 {
                0..0
            } else {
                (lo.max(0.) as usize)..(hi.ceil() as usize).min(n)
            }
        };
        let columns = range(a.x, b.x, c.x);
        if columns.is_empty() {
            continue;
        }
        let rows = range(a.y, b.y, c.y);
        if rows.is_empty() {
            continue;
        }
        let sign = normal.z.signum();
        let edges = [(a, u * sign), (b, (c - b) * sign), (c, (a - c) * sign)];
        // Convert the barycentric slack to twice-area units, plus a
        // roundoff allowance for projected coordinates bounded by n.
        let margin = 1e-10 * normal.z.abs() + 64. * f64::EPSILON * (n * n) as f64;
        for j in rows {
            let mut span = columns.clone();
            if span.len() > 16 {
                span = row_span(span, &edges, j as f64 + 0.5, margin);
            }
            for i in span {
                let dx = i as f64 + 0.5 - a.x;
                let dy = j as f64 + 0.5 - a.y;
                let s = (dx * v.y - dy * v.x) / normal.z;
                let t = (dy * u.x - dx * u.y) / normal.z;
                if s.min(t) < -1e-10 || s + t > 1. + 1e-10 {
                    continue;
                }
                let k = j * n + i;
                let z = a.z + s * u.z + t * v.z;
                if z > depth[k] {
                    depth[k] = z;
                    colors[k] = color;
                }
            }
        }
    }

    // Rasterize solid section caps on clip planes facing the camera.
    let r_hat = right * (1. / right_norm);
    let u_hat = up * (1. / up_norm);
    let v_hat = view * (1. / view_norm);
    for cap in cut_caps {
        let n_world = cap.plane.normal();
        let n_dot_v = n_world.dot(v_hat);
        if n_dot_v <= 1e-10 {
            continue;
        }
        let n_dot_r = n_world.dot(r_hat);
        let n_dot_u = n_world.dot(u_hat);
        let d_plane = if cap.plane.keep_negative {
            cap.plane.offset
        } else {
            -cap.plane.offset
        };

        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &p in &cap.bounds_points_3d {
            let q = (project(p) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            min_x = min_x.min(q.x);
            max_x = max_x.max(q.x);
            min_y = min_y.min(q.y);
            max_y = max_y.max(q.y);
        }
        let x0 = (min_x.floor().max(0.) as usize).min(n);
        let x1 = (max_x.ceil().max(0.) as usize).min(n);
        let y0 = (min_y.floor().max(0.) as usize).min(n);
        let y1 = (max_y.ceil().max(0.) as usize).min(n);
        if x0 >= x1 || y0 >= y1 {
            continue;
        }

        let cap_color = if options.line_art {
            LINE_ART_CAP
        } else {
            let n_screen = Vec3::new(n_dot_r, -n_dot_u, n_dot_v);
            let shade = 0.48 + 0.52 * n_screen.dot(light).max(0.);
            let cap_base = match cap.color_rgb {
                Some(rgb) => section_cap_rgb(rgb),
                None => CUT_RGB,
            };
            cap_base.map(|t| (t * shade) as u8)
        };

        for j in y0..y1 {
            let sy = (j as f64 + 0.5 - half) / scale + cy;
            for i in x0..x1 {
                let sx = (i as f64 + 0.5 - half) / scale + cx;
                let sz = (d_plane - sx * n_dot_r + sy * n_dot_u) / n_dot_v;
                let z_buf = sz * scale;
                let k = j * n + i;
                if z_buf <= depth[k] + 1e-6 {
                    continue;
                }
                let p = r_hat * sx - u_hat * sy + v_hat * sz;
                if !cap_point_active(cap, p, clips, cutouts) {
                    continue;
                }
                let v = p.dot(cap.e2);
                let row = band(v, cap.uv_bounds, cap.bands.len());
                if winding_nonzero(&cap.bands[row], cap.uv_bounds, p.dot(cap.e1), v) {
                    depth[k] = z_buf;
                    colors[k] = cap_color;
                }
            }
        }
    }

    if !depth.iter().any(|d| d.is_finite()) {
        return Err(Error::render("no visible faces"));
    }

    if options.grid && preset.is_orthographic() {
        draw_orthographic_grid(&mut colors, &depth, n, cx, cy, scale);
    }

    let outline_gap = 6. * (panel_size as f64 / SIZE as f64);

    // Optional depth-tested B-rep feature-edge overlay (dashed hidden lines + crisp visible edges).
    let (hidden_rgb, hidden_alpha) = if options.line_art {
        (HIDDEN_LINE_ART_RGB, 0.72)
    } else {
        (HIDDEN_SHADED_RGB, 0.55)
    };
    draw_edge_overlay(
        &mut colors,
        &depth,
        edge_segments,
        &project,
        cx,
        cy,
        scale,
        n,
        panel_size,
        outline_gap,
        ink_color,
        hidden_rgb,
        hidden_alpha,
        show_edges,
        options.hidden_lines,
        None,
    );

    let mut pixels = Vec::with_capacity(panel_size * panel_size);
    for y in (0..n).step_by(2) {
        for x in (0..n).step_by(2) {
            let k = y * n + x;
            let mut rgb = [0u16; 3];
            for i in [k, k + 1, k + n, k + n + 1] {
                let outline = depth[i].is_finite()
                    && i > n
                    && i + n < n * n
                    && [i - 1, i + 1, i - n, i + n]
                        .iter()
                        .any(|&j| depth[i] - depth[j] > outline_gap);
                let c = if outline { ink_color } else { colors[i] };
                for ch in 0..3 {
                    rgb[ch] += u16::from(c[ch]);
                }
            }
            pixels.push(rgb.map(|v| (v / 4) as u8));
        }
    }
    if options.grid || options.mm_per_px.is_some() {
        draw_scale_bar(&mut pixels, panel_size, panel_size, scale);
    }
    Ok(pixels)
}

struct SurfaceBuffer {
    depth: Vec<f64>,
    shade: Vec<f64>,
    nz: Vec<f64>,
}

#[allow(clippy::too_many_arguments)]
fn rasterize_surface_buffer(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    cut_caps: &[CutCap],
    clips: &[ClipPlane],
    cutouts: &[Cutout],
    project: &impl Fn(Vec3) -> Vec3,
    r_hat: Vec3,
    u_hat: Vec3,
    v_hat: Vec3,
    cx: f64,
    cy: f64,
    scale: f64,
    panel_size: usize,
) -> SurfaceBuffer {
    let n = 2 * panel_size;
    let half = panel_size as f64;
    let light = Vec3::new(-0.42, -0.72, 0.55);
    let points: Vec<Vec3> = vertices
        .iter()
        .map(|&p| (project(p) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.))
        .collect();

    let mut depth = vec![f64::NEG_INFINITY; n * n];
    let mut shade = vec![0.75_f64; n * n];
    let mut nz = vec![1.0_f64; n * n];

    for &triangle in triangles {
        let [a, b, c] = triangle.map(|i| points[i as usize]);
        let u = b - a;
        let v = c - a;
        let normal = u.cross(v);
        let normal_norm = normal.norm();
        if !(normal.z.is_finite() && normal.z.abs() >= 1e-10 && normal_norm.is_finite()) {
            continue;
        }
        let n_screen = normal * (normal.z.signum() / normal_norm);
        let tri_shade = 0.48 + 0.52 * n_screen.dot(light).max(0.);
        let tri_nz = n_screen.z.abs();
        let range = |x: f64, y: f64, z: f64| {
            let lo = x.min(y).min(z);
            let hi = x.max(y).max(z);
            if hi <= 0. || lo >= n as f64 {
                0..0
            } else {
                (lo.max(0.) as usize)..(hi.ceil() as usize).min(n)
            }
        };
        let columns = range(a.x, b.x, c.x);
        if columns.is_empty() {
            continue;
        }
        let rows = range(a.y, b.y, c.y);
        if rows.is_empty() {
            continue;
        }
        let sign = normal.z.signum();
        let edges = [(a, u * sign), (b, (c - b) * sign), (c, (a - c) * sign)];
        let margin = 1e-10 * normal.z.abs() + 64. * f64::EPSILON * (n * n) as f64;
        for j in rows {
            let mut span = columns.clone();
            if span.len() > 16 {
                span = row_span(span, &edges, j as f64 + 0.5, margin);
            }
            for i in span {
                let dx = i as f64 + 0.5 - a.x;
                let dy = j as f64 + 0.5 - a.y;
                let s = (dx * v.y - dy * v.x) / normal.z;
                let t = (dy * u.x - dx * u.y) / normal.z;
                if s.min(t) < -1e-10 || s + t > 1. + 1e-10 {
                    continue;
                }
                let k = j * n + i;
                let z = a.z + s * u.z + t * v.z;
                if z > depth[k] {
                    depth[k] = z;
                    shade[k] = tri_shade;
                    nz[k] = tri_nz;
                }
            }
        }
    }

    for cap in cut_caps {
        let n_world = cap.plane.normal();
        let n_dot_v = n_world.dot(v_hat);
        if n_dot_v <= 1e-10 {
            continue;
        }
        let n_dot_r = n_world.dot(r_hat);
        let n_dot_u = n_world.dot(u_hat);
        let d_plane = if cap.plane.keep_negative {
            cap.plane.offset
        } else {
            -cap.plane.offset
        };
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &p in &cap.bounds_points_3d {
            let q = (project(p) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            min_x = min_x.min(q.x);
            max_x = max_x.max(q.x);
            min_y = min_y.min(q.y);
            max_y = max_y.max(q.y);
        }
        let x0 = (min_x.floor().max(0.) as usize).min(n);
        let x1 = (max_x.ceil().max(0.) as usize).min(n);
        let y0 = (min_y.floor().max(0.) as usize).min(n);
        let y1 = (max_y.ceil().max(0.) as usize).min(n);
        if x0 >= x1 || y0 >= y1 {
            continue;
        }
        let n_screen = Vec3::new(n_dot_r, -n_dot_u, n_dot_v);
        let cap_shade = 0.48 + 0.52 * n_screen.dot(light).max(0.);
        let cap_nz = n_dot_v.abs();
        for j in y0..y1 {
            let sy = (j as f64 + 0.5 - half) / scale + cy;
            for i in x0..x1 {
                let sx = (i as f64 + 0.5 - half) / scale + cx;
                let sz = (d_plane - sx * n_dot_r + sy * n_dot_u) / n_dot_v;
                let z_buf = sz * scale;
                let k = j * n + i;
                if z_buf <= depth[k] + 1e-6 {
                    continue;
                }
                let p = r_hat * sx - u_hat * sy + v_hat * sz;
                if !cap_point_active(cap, p, clips, cutouts) {
                    continue;
                }
                let v = p.dot(cap.e2);
                let row = band(v, cap.uv_bounds, cap.bands.len());
                if winding_nonzero(&cap.bands[row], cap.uv_bounds, p.dot(cap.e1), v) {
                    depth[k] = z_buf;
                    shade[k] = cap_shade;
                    nz[k] = cap_nz;
                }
            }
        }
    }

    SurfaceBuffer { depth, shade, nz }
}

struct DiffScene<'a> {
    verts_a: &'a [Vec3],
    tris_a: &'a [[u32; 3]],
    edges_a: &'a [[Vec3; 2]],
    caps_a: &'a [CutCap],
    verts_b: &'a [Vec3],
    tris_b: &'a [[u32; 3]],
    edges_b: &'a [[Vec3; 2]],
    caps_b: &'a [CutCap],
    clips: &'a [ClipPlane],
    cutouts: &'a [Cutout],
    world_span: f64,
}

fn rasterize_diff_panel(
    scene: &DiffScene<'_>,
    preset: RenderView,
    options: &RenderOptions,
    show_edges: bool,
    panel_size: usize,
) -> Result<Vec<[u8; 3]>> {
    let n = 2 * panel_size;
    let (view, right) = preset.camera();
    let up = view.cross(right);
    let right_norm = right.norm();
    let up_norm = up.norm();
    let view_norm = view.norm();
    let r_hat = right * (1. / right_norm);
    let u_hat = up * (1. / up_norm);
    let v_hat = view * (1. / view_norm);

    let project = |p: Vec3| {
        Vec3::new(
            p.dot(right) / right_norm,
            -p.dot(up) / up_norm,
            p.dot(view) / view_norm,
        )
    };
    let mut union_pts = Vec::with_capacity(scene.verts_a.len() + scene.verts_b.len());
    union_pts.extend(scene.verts_a.iter().map(|&p| project(p)));
    union_pts.extend(scene.verts_b.iter().map(|&p| project(p)));
    let (cx, cy, scale) = compute_camera_fit(
        &union_pts,
        &project,
        options.focus,
        options.mm_per_px,
        panel_size,
    )?;

    let buf_a = rasterize_surface_buffer(
        scene.verts_a,
        scene.tris_a,
        scene.caps_a,
        scene.clips,
        scene.cutouts,
        &project,
        r_hat,
        u_hat,
        v_hat,
        cx,
        cy,
        scale,
        panel_size,
    );
    let buf_b = rasterize_surface_buffer(
        scene.verts_b,
        scene.tris_b,
        scene.caps_b,
        scene.clips,
        scene.cutouts,
        &project,
        r_hat,
        u_hat,
        v_hat,
        cx,
        cy,
        scale,
        panel_size,
    );

    let z_tol_world = (scene.world_span / 1200.0).max(1e-3);
    let z_tol = (z_tol_world * scale).max(0.75);
    let mut depth = vec![f64::NEG_INFINITY; n * n];
    let mut colors = vec![BG; n * n];
    let mut removed_mask = vec![false; n * n];
    let mut any_visible = false;

    for k in 0..(n * n) {
        let da = buf_a.depth[k];
        let db = buf_b.depth[k];
        match (da.is_finite(), db.is_finite()) {
            (false, false) => {}
            (false, true) => {
                any_visible = true;
                depth[k] = db;
                colors[k] = DIFF_ADDED_RGB.map(|c| (c * buf_b.shade[k]) as u8);
            }
            (true, false) => {
                any_visible = true;
                depth[k] = da;
                removed_mask[k] = true;
                colors[k] = DIFF_REMOVED_GHOST_RGB.map(|c| (c * buf_a.shade[k]) as u8);
            }
            (true, true) => {
                any_visible = true;
                let nz_min = buf_a.nz[k].min(buf_b.nz[k]).max(0.15);
                let grazing = (1.0 / nz_min).min(4.0);
                let tol = z_tol * grazing;
                if (db - da).abs() <= tol {
                    depth[k] = db;
                    colors[k] = DIFF_UNCHANGED_RGB.map(|c| (c * buf_b.shade[k]) as u8);
                } else if db > da + tol {
                    depth[k] = db;
                    colors[k] = DIFF_ADDED_RGB.map(|c| (c * buf_b.shade[k]) as u8);
                } else {
                    depth[k] = db;
                    removed_mask[k] = true;
                    colors[k] = DIFF_REMOVED_RGB.map(|c| (c * buf_b.shade[k]) as u8);
                }
            }
        }
    }
    if !any_visible {
        return Err(Error::render("no visible faces"));
    }

    if options.grid && preset.is_orthographic() {
        draw_orthographic_grid(&mut colors, &depth, n, cx, cy, scale);
    }

    let outline_gap = 6. * (panel_size as f64 / SIZE as f64);
    if show_edges || options.hidden_lines {
        // Draw removed-region `A` edges strictly inside removed pixels (never bleeding onto
        // added green or unchanged gray surfaces, or empty clipped space), then draw `B` edges.
        if show_edges && (!scene.tris_a.is_empty() || !scene.caps_a.is_empty()) {
            draw_edge_overlay(
                &mut colors,
                &buf_a.depth,
                scene.edges_a,
                &project,
                cx,
                cy,
                scale,
                n,
                panel_size,
                outline_gap,
                [128, 34, 34],
                HIDDEN_SHADED_RGB,
                0.0,
                true,
                false,
                Some(&removed_mask),
            );
        }
        draw_edge_overlay(
            &mut colors,
            &buf_b.depth,
            scene.edges_b,
            &project,
            cx,
            cy,
            scale,
            n,
            panel_size,
            outline_gap,
            OUTLINE,
            HIDDEN_SHADED_RGB,
            0.55,
            show_edges,
            options.hidden_lines,
            None,
        );
    }

    let mut pixels = Vec::with_capacity(panel_size * panel_size);
    for y in (0..n).step_by(2) {
        for x in (0..n).step_by(2) {
            let k = y * n + x;
            let mut rgb = [0u16; 3];
            for i in [k, k + 1, k + n, k + n + 1] {
                let outline = depth[i].is_finite()
                    && i > n
                    && i + n < n * n
                    && [i - 1, i + 1, i - n, i + n]
                        .iter()
                        .any(|&j| depth[i] - depth[j] > outline_gap);
                let c = if outline { OUTLINE } else { colors[i] };
                for ch in 0..3 {
                    rgb[ch] += u16::from(c[ch]);
                }
            }
            pixels.push(rgb.map(|v| (v / 4) as u8));
        }
    }
    if options.grid || options.mm_per_px.is_some() {
        draw_scale_bar(&mut pixels, panel_size, panel_size, scale);
    }
    Ok(pixels)
}

fn render_diff_meshes(pa: &Preview, pb: &Preview, options: &RenderOptions) -> Result<Vec<u8>> {
    let clips = dedup_clips(&options.clips)?;
    let cutouts = dedup_cutouts(&options.cutouts)?;
    let clipped_a;
    let (verts_a, tris_a, caps_a): (&[Vec3], &[[u32; 3]], Vec<CutCap>) =
        if clips.is_empty() && cutouts.is_empty() {
            (&pa.positions, &pa.triangles, Vec::new())
        } else {
            clipped_a = clip_mesh(
                &pa.positions,
                &pa.triangles,
                None,
                &pa.groups,
                &[],
                &clips,
                &cutouts,
            );
            (&clipped_a.0, &clipped_a.1, clipped_a.3)
        };
    let clipped_b;
    let (verts_b, tris_b, caps_b): (&[Vec3], &[[u32; 3]], Vec<CutCap>) =
        if clips.is_empty() && cutouts.is_empty() {
            (&pb.positions, &pb.triangles, Vec::new())
        } else {
            clipped_b = clip_mesh(
                &pb.positions,
                &pb.triangles,
                None,
                &pb.groups,
                &[],
                &clips,
                &cutouts,
            );
            (&clipped_b.0, &clipped_b.1, clipped_b.3)
        };
    if tris_a.is_empty() && tris_b.is_empty() {
        return Err(Error::render("no visible faces"));
    }
    let edges_a_storage;
    let edges_a: &[[Vec3; 2]] = if clips.is_empty() && cutouts.is_empty() {
        &pa.edge_segments
    } else {
        edges_a_storage = clip_preview_edges(&pa.edge_segments, &caps_a, &clips, &cutouts);
        &edges_a_storage
    };
    let edges_b_storage;
    let edges_b: &[[Vec3; 2]] = if clips.is_empty() && cutouts.is_empty() {
        &pb.edge_segments
    } else {
        edges_b_storage = clip_preview_edges(&pb.edge_segments, &caps_b, &clips, &cutouts);
        &edges_b_storage
    };
    let mut bmin = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut bmax = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &p in verts_a.iter().chain(verts_b.iter()) {
        bmin = Vec3::new(bmin.x.min(p.x), bmin.y.min(p.y), bmin.z.min(p.z));
        bmax = Vec3::new(bmax.x.max(p.x), bmax.y.max(p.y), bmax.z.max(p.z));
    }
    let world_span = (bmax - bmin).norm().max(1e-3);
    let scene = DiffScene {
        verts_a,
        tris_a,
        edges_a,
        caps_a: &caps_a,
        verts_b,
        tris_b,
        edges_b,
        caps_b: &caps_b,
        clips: &clips,
        cutouts: &cutouts,
        world_span,
    };

    if options.view == RenderView::Sheet {
        let panels = [
            (RenderView::Iso, "ISO", 0, 0),
            (RenderView::Front, "FRONT", PANEL_SIZE, 0),
            (RenderView::Top, "TOP", 0, PANEL_SIZE),
            (RenderView::Right, "RIGHT", PANEL_SIZE, PANEL_SIZE),
        ];
        let mut canvas = vec![BG; SIZE * SIZE];
        let show_edges = options.edges.unwrap_or(true);
        for (view, label, ox, oy) in panels {
            let panel = rasterize_diff_panel(&scene, view, options, show_edges, PANEL_SIZE)?;
            for y in 0..PANEL_SIZE {
                let dst = (oy + y) * SIZE + ox;
                let src = y * PANEL_SIZE;
                canvas[dst..dst + PANEL_SIZE].copy_from_slice(&panel[src..src + PANEL_SIZE]);
            }
            draw_label(&mut canvas, SIZE, ox + 10, oy + 10, label);
        }
        for i in 0..SIZE {
            canvas[PANEL_SIZE * SIZE + i] = BORDER_RGB;
            canvas[i * SIZE + PANEL_SIZE] = BORDER_RGB;
        }
        draw_diff_legend(&mut canvas, SIZE, SIZE);
        encode_rgb(SIZE, SIZE, &canvas).map_err(|e| Error::render(e.to_string()))
    } else {
        let show_edges = options
            .edges
            .unwrap_or_else(|| options.view.is_orthographic() || options.hidden_lines);
        let mut pixels = rasterize_diff_panel(&scene, options.view, options, show_edges, SIZE)?;
        draw_diff_legend(&mut pixels, SIZE, SIZE);
        encode_rgb(SIZE, SIZE, &pixels).map_err(|e| Error::render(e.to_string()))
    }
}

#[allow(clippy::too_many_arguments)]
fn render_sheet(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    tri_colors: Option<&[Option<[f64; 3]>]>,
    edge_segments: &[[Vec3; 2]],
    cut_caps: &[CutCap],
    clips: &[ClipPlane],
    cutouts: &[Cutout],
    options: &RenderOptions,
) -> Result<Vec<u8>> {
    let panels = [
        (RenderView::Iso, "ISO", 0, 0),
        (RenderView::Front, "FRONT", PANEL_SIZE, 0),
        (RenderView::Top, "TOP", 0, PANEL_SIZE),
        (RenderView::Right, "RIGHT", PANEL_SIZE, PANEL_SIZE),
    ];
    let bg = if options.line_art { WHITE_BG } else { BG };
    let mut canvas = vec![bg; SIZE * SIZE];
    for (view, label, ox, oy) in panels {
        let show_edges = options.edges.unwrap_or(true);
        let panel = rasterize_panel(
            vertices,
            triangles,
            tri_colors,
            if show_edges || options.hidden_lines {
                edge_segments
            } else {
                &[]
            },
            cut_caps,
            clips,
            cutouts,
            view,
            options,
            show_edges,
            PANEL_SIZE,
        )?;
        for y in 0..PANEL_SIZE {
            let dst = (oy + y) * SIZE + ox;
            let src = y * PANEL_SIZE;
            canvas[dst..dst + PANEL_SIZE].copy_from_slice(&panel[src..src + PANEL_SIZE]);
        }
        draw_label(&mut canvas, SIZE, ox + 10, oy + 10, label);
    }
    // Crisp 1px crosshair separating the four panels.
    for i in 0..SIZE {
        canvas[PANEL_SIZE * SIZE + i] = BORDER_RGB;
        canvas[i * SIZE + PANEL_SIZE] = BORDER_RGB;
    }
    encode_rgb(SIZE, SIZE, &canvas).map_err(|e| Error::render(e.to_string()))
}

fn glyph(ch: char) -> [u8; 7] {
    match ch {
        'A' => [
            0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'B' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110,
        ],
        'C' => [
            0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110,
        ],
        'D' => [
            0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110,
        ],
        'E' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111,
        ],
        'F' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'G' => [
            0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110,
        ],
        'H' => [
            0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'I' => [
            0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        'L' => [
            0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111,
        ],
        'M' => [
            0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001,
        ],
        'N' => [
            0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001,
        ],
        'O' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'P' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'R' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
        ],
        'S' => [
            0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        'T' => [
            0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'U' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'V' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100,
        ],
        'X' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001,
        ],
        '0' => [
            0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111,
        ],
        '3' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b00001, 0b10001, 0b01110,
        ],
        '4' => [
            0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110,
        ],
        '6' => [
            0b01110, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001, 0b01110,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100,
        ],
        '+' => [
            0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000,
        ],
        '-' => [
            0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000,
        ],
        '/' => [
            0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000,
        ],
        _ => [0; 7],
    }
}

fn draw_label(canvas: &mut [[u8; 3]], width: usize, x0: usize, y0: usize, text: &str) {
    for (idx, ch) in text.chars().enumerate() {
        let bits = glyph(ch);
        let gx = x0 + idx * 7;
        for (row, &mask) in bits.iter().enumerate() {
            for col in 0..5 {
                if (mask & (1 << (4 - col))) != 0 {
                    let px = gx + col;
                    let py = y0 + row;
                    if px < width && py < canvas.len() / width {
                        canvas[py * width + px] = LABEL_RGB;
                    }
                }
            }
        }
    }
}

fn encode_rgb(width: usize, height: usize, pixels: &[[u8; 3]]) -> std::io::Result<Vec<u8>> {
    let mut raw = Vec::with_capacity(height * (3 * width + 1));
    for row in pixels.chunks_exact(width) {
        raw.push(0);
        for &rgb in row {
            raw.extend_from_slice(&rgb);
        }
    }
    let mut png = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8; 4], payload: &[u8]| {
        png.extend((payload.len() as u32).to_be_bytes());
        let start = png.len();
        png.extend(kind);
        png.extend(payload);
        png.extend(crc32fast::hash(&png[start..]).to_be_bytes());
    };
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend((width as u32).to_be_bytes());
    ihdr.extend((height as u32).to_be_bytes());
    ihdr.extend([8, 2, 0, 0, 0]);
    chunk(b"IHDR", &ihdr);
    let mut z = ZlibEncoder::new(Vec::new(), Compression::fast());
    z.write_all(&raw)?;
    chunk(b"IDAT", &z.finish()?);
    chunk(b"IEND", &[]);
    Ok(png)
}

#[cfg(test)]
mod tests {
    #[test]
    fn mirror_descendant_color_selects_only_reflected_source_sides() {
        for version in [2, 3] {
            let source = format!(
                r##"partdown {version} part "Distinct reflection colors" {{
                sketch s on yz {{ p=rect(4,2,center:[6,3]) }}
                primary=extrude(s, 3)
                sketch t on yz {{ p=rect(5,2,center:[15,3]) }}
                sibling=extrude(t, 2)
                other=mirror(primary + sibling,across:xz)
                color other.primary.sides "#ff0000"
            }}"##
            );
            let part =
                crate::compile(&crate::parse(&source).unwrap(), &Default::default()).unwrap();
            let colors = super::resolve_model_colors(part.model(), part.solid());
            assert_eq!(colors.face_colors.len(), 4);
            for (id, rgb) in colors.face_colors {
                assert_eq!(rgb, [1., 0., 0.]);
                let face = part.solid().face(id);
                assert!(
                    face.names.iter().any(|n| n.feature == "other.primary"
                        && !matches!(n.face.as_str(), "start" | "end"))
                );
                let bbox = springrep::measure::face_bbox(part.solid(), id);
                assert!(bbox.max.y < 0.);
                assert!(bbox.min.y >= -8. - 1e-8);
            }
            part.prepare_preview().unwrap();
        }
    }

    #[test]
    fn indexed_side_color_selects_only_original_right_face() {
        let source = r##"partdown 3 part "Side style" {
            sketch s on xy { p=polygon([[-2,-4],[5,-4],[5,2],[-2,2]]) }
            solid=extrude(s, 2)
            color solid.side(edge[1]) "#ff0000"
        }"##;
        let part = crate::compile(&crate::parse(source).unwrap(), &Default::default()).unwrap();
        let colors = super::resolve_model_colors(part.model(), part.solid());
        assert_eq!(colors.face_colors.len(), 1);
        let (face, rgb) = colors.face_colors[0];
        assert_eq!(rgb, [1., 0., 0.]);
        let labels = &part.model().metadata.color_side_labels[&(0, 0)];
        assert!(
            part.solid()
                .face(face)
                .names
                .iter()
                .any(|name| name.feature == "solid" && labels.contains(&name.face))
        );
        let plane = &part.model().topology.planes[&format!("solid.{}", labels[0])];
        assert_eq!(plane.z, [1., 0., 0.]);
        assert!((plane.origin[0] - 5.).abs() < 1e-8);
        part.prepare_preview().unwrap();
    }

    use super::{
        BORDER_RGB, ClipAxis, ClipPlane, LABEL_RGB, PANEL_SIZE, RenderOptions, RenderView, SIZE,
        render_png, render_png_with,
    };
    use crate::{evaluate, parse};
    use std::{collections::BTreeMap, io::Read};

    #[test]
    fn preview_reports_keep_fallback_warnings() {
        use super::{Preview, Vec3};
        let preview = Preview {
            positions: vec![
                Vec3::new(0., 0., 0.),
                Vec3::new(1., 0., 0.),
                Vec3::new(0., 1., 0.),
            ],
            triangles: vec![[0, 1, 2]],
            face_ranges: std::iter::once(0..1).collect(),
            face_colors: Vec::new(),
            edge_segments: Vec::new(),
            groups: Vec::new(),
            warnings: vec!["preview fallback: test".into()],
        };
        let mut first = preview
            .render_png_report(&RenderOptions::default())
            .unwrap();
        assert_eq!(first.warnings, preview.warnings);
        first.warnings.clear();
        let opts = RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        };
        assert_eq!(
            preview.render_png_report(&opts).unwrap().warnings,
            ["preview fallback: test"]
        );
    }

    #[test]
    fn station_ranges_match_hollow_box_and_full_scan() {
        use super::{ClipPlane, Vec3, mesh_sections, slice_plane_segments};
        // A 6 x 8 x 10 box with a concentric 2 x 4 x 6 sealed void.
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        for inset in [0., 2.] {
            let base = vertices.len() as u32;
            for i in 0..8 {
                let coord = |bit, len| if i & bit == 0 { inset } else { len - inset };
                vertices.push(Vec3::new(coord(1, 6.), coord(2, 8.), coord(4, 10.)));
            }
            for [a, b, c, d] in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ] {
                for mut tri in [[a, b, c], [a, c, d]] {
                    if base != 0 {
                        tri.reverse();
                    }
                    triangles.push(tri.map(|i| i + base));
                }
            }
        }
        for (axis, len, [w, h]) in [
            (ClipAxis::X, 6., [8., 10.]),
            (ClipAxis::Y, 8., [6., 10.]),
            (ClipAxis::Z, 10., [6., 8.]),
        ] {
            let many = [
                -1.,
                0.,
                1.,
                2.,
                2.,
                len / 2.,
                len - 2.,
                len - 1.,
                len,
                len + 1.,
            ];
            for stations in [&many[..], &[len / 2.][..]] {
                let sections = mesh_sections(&vertices, &triangles, axis, stations);
                assert_eq!(sections.len(), stations.len());
                for (section, &s) in sections.iter().zip(stations) {
                    let inside = s > 0. && s <= len;
                    let cavity = s > 2. && s <= len - 2.;
                    let area = if !inside {
                        0.
                    } else if cavity {
                        w * h - (w - 4.) * (h - 4.)
                    } else {
                        w * h
                    };
                    assert_eq!(section.station_mm, s);
                    assert!((section.area_mm2 - area).abs() < 1e-12);
                    assert_eq!(section.extents_mm, if inside { [w, h] } else { [0., 0.] });
                    let plane = ClipPlane {
                        axis,
                        offset: s,
                        keep_negative: true,
                    };
                    let (segments, _) = slice_plane_segments(&vertices, &triangles, plane);
                    let full = segments
                        .iter()
                        .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
                        .sum::<f64>()
                        * 0.5;
                    assert_eq!(section.area_mm2, full);
                }
            }
        }
    }

    #[test]
    fn indexed_winding_matches_full_scan() {
        use super::{band, segment_bands, winding_nonzero};
        // Outer square with a clockwise hole and horizontal boundaries.
        let bounds = [0., 0., 8., 8.];
        let mut segments = vec![];
        for corners in [
            [[0., 0.], [8., 0.], [8., 8.], [0., 8.]],
            [[2., 2.], [2., 6.], [6., 6.], [6., 2.]],
        ] {
            for i in 0..4 {
                segments.push((corners[i], corners[(i + 1) % 4]));
            }
        }
        let rows = segment_bands(segments.clone(), bounds);
        assert!(rows.len() > 1);
        assert!(rows.iter().map(Vec::len).sum::<usize>() <= 3 * segments.len());
        for i in -1..=65 {
            let v = f64::from(i) / 8.;
            let row = &rows[band(v, bounds, rows.len())];
            for u in [-1., 0., 1., 2., 4., 6., 7., 8., 9.] {
                assert_eq!(
                    winding_nonzero(row, bounds, u, v),
                    winding_nonzero(&segments, bounds, u, v)
                );
            }
        }
        let flat = [0., 1., 8., 1.];
        let rows = segment_bands(vec![([0., 1.], [8., 1.])], flat);
        assert!(!winding_nonzero(
            &rows[band(1., flat, rows.len())],
            flat,
            4.,
            1.
        ));
    }

    #[test]
    fn row_bounds_retain_all_covered_samples() {
        use super::{Vec3, row_span};
        let p = |x, y| Vec3::new(x, y, 0.);
        for [a, b, c] in [
            [p(1.5, 1.5), p(63.5, 1.5), p(1.5, 63.5)],
            [p(0., 0.), p(62., 62.), p(61., 61.0000001)],
            [p(58., 3.5), p(2., 3.50000001), p(36., 60.)],
            [p(31., 1.), p(31., 63.), p(62., 32.)],
        ] {
            for (b, c) in [(b, c), (c, b)] {
                let (u, v) = (b - a, c - a);
                let det = u.cross(v).z;
                let sign = det.signum();
                let edges = [(a, u * sign), (b, (c - b) * sign), (c, (a - c) * sign)];
                for j in 0..64 {
                    let y = f64::from(j) + 0.5;
                    let span = row_span(
                        0..64,
                        &edges,
                        y,
                        1e-10 * det.abs() + 64. * f64::EPSILON * 4096.,
                    );
                    for i in 0..64 {
                        let delta = p(i as f64 + 0.5, y) - a;
                        let s = delta.cross(v).z / det;
                        let t = u.cross(delta).z / det;
                        if s.min(t) >= -1e-10 && s + t <= 1. + 1e-10 {
                            assert!(span.contains(&i), "{i}, {j} missing from {span:?}");
                        }
                    }
                }
            }
        }
    }

    fn decode_rgb_png(png: &[u8]) -> (usize, usize, Vec<[u8; 3]>) {
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        let w = u32::from_be_bytes(png[16..20].try_into().unwrap()) as usize;
        let h = u32::from_be_bytes(png[20..24].try_into().unwrap()) as usize;
        assert_eq!(&png[37..41], b"IDAT");
        let idat_len = u32::from_be_bytes(png[33..37].try_into().unwrap()) as usize;
        let mut raw = Vec::new();
        flate2::read::ZlibDecoder::new(&png[41..41 + idat_len])
            .read_to_end(&mut raw)
            .unwrap();
        assert_eq!(raw.len(), h * (3 * w + 1));
        let mut pixels = Vec::with_capacity(w * h);
        for row in raw.chunks_exact(3 * w + 1) {
            assert_eq!(row[0], 0);
            for &rgb in row[1..].as_chunks::<3>().0 {
                pixels.push(rgb);
            }
        }
        (w, h, pixels)
    }

    fn count_warm_cut_pixels(pixels: &[[u8; 3]]) -> usize {
        pixels
            .iter()
            .filter(|&&[r, _, b]| r > b.saturating_add(40))
            .count()
    }

    #[test]
    fn parse_views_and_clips() {
        for name in [
            "iso",
            "iso-back",
            "iso-bottom",
            "front",
            "back",
            "right",
            "left",
            "top",
            "bottom",
            "sheet",
        ] {
            let v = RenderView::parse(name).unwrap();
            assert_eq!(v.as_str(), name);
            assert_eq!(RenderView::parse(&format!(" {name} ")).unwrap(), v);
        }
        assert!(RenderView::parse("persp").is_err());

        let px = ClipPlane::parse("x").unwrap();
        assert_eq!(
            px,
            ClipPlane {
                axis: ClipAxis::X,
                offset: 0.0,
                keep_negative: true
            }
        );
        assert_eq!(px.to_spec(), "x");
        assert_eq!(ClipPlane::parse("+x=0").unwrap().to_spec(), "x");
        assert_eq!(
            ClipPlane::parse("x=-0.0").unwrap().offset.to_bits(),
            0.0f64.to_bits()
        );
        assert_eq!(ClipPlane::parse("-x=0").unwrap().to_spec(), "-x");

        let py = ClipPlane::parse("+y=12.5").unwrap();
        assert_eq!(
            py,
            ClipPlane {
                axis: ClipAxis::Y,
                offset: 12.5,
                keep_negative: true
            }
        );
        assert_eq!(py.to_spec(), "y=12.5");

        let nz = ClipPlane::parse("-z=-3").unwrap();
        assert_eq!(
            nz,
            ClipPlane {
                axis: ClipAxis::Z,
                offset: -3.0,
                keep_negative: false
            }
        );
        assert_eq!(nz.to_spec(), "-z=-3");
        for bad in ["", "w", "x=", "x=abc", "x=nan", "x=inf", "xy=1"] {
            assert!(ClipPlane::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn all_presets_sheet_and_cut_caps() {
        let src = r#"partdown 2
part "Asymmetric" {
  sketch s0 on xy { r = rect(20, 12) }
  base = extrude(s0, 6)
  sketch s1 on base.top { b = circle(d: 5, center: [6, 3]) }
  boss = extrude(s1, 6)
}"#;
        let model = evaluate(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
        let default_png = render_png(&model).unwrap();
        let iso_png = render_png_with(&model, &RenderOptions::default()).unwrap();
        assert_eq!(default_png, iso_png);

        // Render every view preset and check distinctness across orthogonal/iso views.
        let mut rendered = Vec::new();
        for preset in [
            RenderView::Iso,
            RenderView::IsoBack,
            RenderView::IsoBottom,
            RenderView::Front,
            RenderView::Back,
            RenderView::Right,
            RenderView::Left,
            RenderView::Top,
            RenderView::Bottom,
            RenderView::Sheet,
        ] {
            let png = render_png_with(
                &model,
                &RenderOptions {
                    view: preset,
                    ..Default::default()
                },
            )
            .unwrap();
            let (w, h, pixels) = decode_rgb_png(&png);
            assert_eq!((w, h), (SIZE, SIZE));
            assert_eq!(count_warm_cut_pixels(&pixels), 0, "{preset:?}");
            rendered.push((preset, png, pixels));
        }
        for i in 0..rendered.len() {
            for j in (i + 1)..rendered.len() {
                assert_ne!(
                    rendered[i].1, rendered[j].1,
                    "{:?} == {:?}",
                    rendered[i].0, rendered[j].0
                );
            }
        }

        // Sheet view has 1px crosshair border and panel labels in all 4 quadrants.
        let sheet_pixels = &rendered.last().unwrap().2;
        assert_eq!(sheet_pixels[PANEL_SIZE * SIZE + 5], BORDER_RGB);
        assert_eq!(sheet_pixels[5 * SIZE + PANEL_SIZE], BORDER_RGB);
        for (ox, oy) in [
            (0, 0),
            (PANEL_SIZE, 0),
            (0, PANEL_SIZE),
            (PANEL_SIZE, PANEL_SIZE),
        ] {
            let mut label_hits = 0;
            for y in (oy + 10)..(oy + 17) {
                for x in (ox + 10)..(ox + 50) {
                    if sheet_pixels[y * SIZE + x] == LABEL_RGB {
                        label_hits += 1;
                    }
                }
            }
            assert!(label_hits > 10, "missing label at ({ox}, {oy})");
        }

        // keep_negative == true cut cap (faces +X, visible in Iso and Right).
        let pos_cut = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Iso,
                clips: vec![ClipPlane::parse("x=0").unwrap()],
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, pos_pixels) = decode_rgb_png(&pos_cut);
        assert!(count_warm_cut_pixels(&pos_pixels) > 2000);

        // keep_negative == false with non-zero offset (faces -X, visible in IsoBack and Left).
        let neg_cut = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::IsoBack,
                clips: vec![ClipPlane::parse("-x=2").unwrap()],
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, neg_pixels) = decode_rgb_png(&neg_cut);
        assert!(count_warm_cut_pixels(&neg_pixels) > 2000);

        // Two simultaneously visible intersecting caps (x=0 faces +X, -y=0 faces -Y; both face Iso).
        let quarter_cut = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Iso,
                clips: vec![
                    ClipPlane::parse("x=0").unwrap(),
                    ClipPlane::parse("-y=0").unwrap(),
                ],
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, quarter_pixels) = decode_rgb_png(&quarter_cut);
        assert!(count_warm_cut_pixels(&quarter_pixels) > 2000);
        assert_ne!(pos_cut, quarter_cut);
    }

    #[test]
    fn boundary_and_step_plane_clips_avoid_phantom_sheets() {
        // Stepped solid clipped at the step plane z=6 keeping z>=6 keeps only the 5 mm boss
        // (its projected area in Top view is a small circle, not the full 20x12 base).
        let stepped = evaluate(
            &parse(
                r#"partdown 2
part "Stepped" {
  sketch s0 on xy { r = rect(20, 12) }
  base = extrude(s0, 6)
  sketch s1 on base.top { b = circle(d: 5, center: [6, 3]) }
  boss = extrude(s1, 6)
}"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        let boss_only_bottom = render_png_with(
            &stepped,
            &RenderOptions {
                view: RenderView::Bottom,
                clips: vec![ClipPlane::parse("-z=6").unwrap()],
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, boss_pixels) = decode_rgb_png(&boss_only_bottom);
        let warm = count_warm_cut_pixels(&boss_pixels);
        assert!(warm > 2000, "boss underside should show warm cut cap");
        // In Bottom view looking at a circular boss fitted to the frame, the corners
        // of the 768x768 image must be background (a 20x12 rectangle would cover far more width/aspect).
        assert_eq!(boss_pixels[10 * SIZE + 10], super::BG);

        // Clipping at the outer boundary leaving zero volume must error cleanly.
        let box_part = evaluate(
            &parse(
                r#"partdown 2
part "Box" {
  sketch s on xy { r = rect(10, 10, center: [5, 5]) }
  b = extrude(s, 10)
}"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        assert!(
            render_png_with(
                &box_part,
                &RenderOptions {
                    view: RenderView::Iso,
                    clips: vec![ClipPlane::parse("x=0").unwrap()],
                    ..Default::default()
                },
            )
            .is_err()
        );
        assert!(
            render_png_with(
                &box_part,
                &RenderOptions {
                    view: RenderView::Iso,
                    clips: vec![
                        ClipPlane::parse("x=5").unwrap(),
                        ClipPlane::parse("-x=5").unwrap(),
                    ],
                    ..Default::default()
                },
            )
            .is_err()
        );
    }

    #[test]
    fn per_face_fallback_triangulates_holed_and_filleted_solid() {
        let src = r#"partdown 2
part "HoledFillet" {
  sketch s0 on xy { r = rect(20, 14) }
  base = extrude(s0, 8)
  sketch s1 on base.top { c = circle(d: 6) }
  bore = cut(s1)
  r1 = fillet(edges(base.top), 1)
}"#;
        let model = evaluate(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
        let brep = crate::step::build(&model).unwrap();
        let span = springrep::measure::bbox(&brep).diagonal();
        let (verts, tris, face_ranges, skipped, total) =
            super::fallback_tessellate_faces(&brep, span);
        assert!(!face_ranges.is_empty());
        assert!(total >= 10);
        assert!(skipped.is_empty(), "unexpected skipped faces: {skipped:?}");
        assert!(!tris.is_empty());
        let png = super::render_mesh(
            &verts,
            &tris,
            None,
            &[],
            &[],
            &[],
            &RenderOptions::default(),
        )
        .unwrap();
        let (w, h, pixels) = decode_rgb_png(&png);
        assert_eq!((w, h), (SIZE, SIZE));
        assert!(pixels.iter().any(|&p| p != super::BG));
    }

    #[test]
    fn periodic_ring_interpolation_aligns_phase_shifted_rings() {
        let period = std::f64::consts::TAU;
        let n = 64;
        let ring: Vec<[f64; 2]> = (0..n)
            .map(|i| {
                let u = std::f64::consts::PI + (i as f64 / n as f64) * period;
                [u, u.cos()]
            })
            .collect();
        for k in 0..8 {
            let u = k as f64 * period / 8.0;
            let v = super::interp_periodic_ring_v(&ring, u, period);
            assert!(
                (v - u.cos()).abs() < 1e-2,
                "u={u}, v={v}, expected={}",
                u.cos()
            );
        }
    }

    #[test]
    fn focus_closeup_and_edge_overlay_render_cleanly() {
        let model = evaluate(
            &parse(
                r#"partdown 2 part "SteppedFocus" {
                    sketch base on xy { o = rect(40, 24) }
                    plate = extrude(base, 6)
                    sketch lug on plate.top { p = rect(6, 6, center: [14, 7]) }
                    step = extrude(lug, 4)
                    b = chamfer(edges(step.top, step.sides), 0.8)
                }"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        let full_iso = render_png_with(&model, &RenderOptions::default()).unwrap();
        // Default Iso remains byte-identical to render_png.
        assert_eq!(full_iso, render_png(&model).unwrap());

        // Explicit --edges on Iso produces a distinct non-empty 768x768 PNG with darker edge pixels.
        let iso_edges = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Iso,
                edges: Some(true),
                ..Default::default()
            },
        )
        .unwrap();
        assert_ne!(full_iso, iso_edges);
        let (w, h, px_edges) = decode_rgb_png(&iso_edges);
        assert_eq!((w, h), (SIZE, SIZE));
        assert!(px_edges.contains(&super::OUTLINE));

        // --focus X,Y,Z --radius R zooms tightly onto the stepped lug at [14, 7, 8].
        let focus = super::RenderFocus::point_radius([14.0, 7.0, 8.0], 5.0).unwrap();
        let focused = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Top,
                focus: Some(focus),
                ..Default::default()
            },
        )
        .unwrap();
        let full_top = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Top,
                ..Default::default()
            },
        )
        .unwrap();
        assert_ne!(focused, full_top);
        let (fw, fh, fpx) = decode_rgb_png(&focused);
        assert_eq!((fw, fh), (SIZE, SIZE));
        assert!(fpx.iter().any(|&p| p != super::BG));

        // --box X0,Y0,Z0,X1,Y1,Z1 also renders a valid close-up PNG.
        let box_focus = super::RenderFocus::parse_box("10,3,5,18,11,11").unwrap();
        let boxed = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Front,
                focus: Some(box_focus),
                ..Default::default()
            },
        )
        .unwrap();
        let (bw, bh, bpx) = decode_rgb_png(&boxed);
        assert_eq!((bw, bh), (SIZE, SIZE));
        assert!(bpx.iter().any(|&p| p != super::BG));

        // Validation errors on bad focus specs.
        assert!(super::RenderFocus::point_radius([0.0, 0.0, 0.0], 0.0).is_err());
        assert!(super::RenderFocus::point_radius([0.0, 0.0, 0.0], -2.0).is_err());
        assert!(super::RenderFocus::parse_box("0,0,0,1,1").is_err());
        assert!(super::RenderFocus::parse_box("5,0,0,1,1,1").is_err());
        assert!(super::RenderFocus::parse_box("0,0,0,0,0,0").is_err());
    }

    #[test]
    fn line_art_hidden_lines_grid_and_exact_mm_per_px_scale() {
        // Plate with a blind underside pocket (invisible from +Z top except via hidden lines).
        let model = evaluate(
            &parse(
                r#"partdown 2 part "UndersidePocket" {
                    sketch base on xy { o = rect(40, 20) }
                    plate = extrude(base, 10)
                    sketch pk on plate.bottom { p = rect(16, 8) }
                    pocket = cut(pk, depth: 5)
                }"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        assert!((model.measurements().volume - (40. * 20. * 10. - 16. * 8. * 5.)).abs() < 1e-4);

        // 1. Line-art mode: pure white background, dark ink outlines, zero blue fill.
        let la = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Iso,
                line_art: true,
                ..Default::default()
            },
        )
        .unwrap();
        let (w, h, la_px) = decode_rgb_png(&la);
        assert_eq!((w, h), (SIZE, SIZE));
        assert_eq!(la_px[0], super::WHITE_BG);
        assert!(la_px.contains(&super::LINE_ART_INK));
        let blue_fill = la_px
            .iter()
            .filter(|&&[r, g, b]| b > r.saturating_add(40) && g > r.saturating_add(30))
            .count();
        assert_eq!(blue_fill, 0, "line-art must not draw shaded blue fill");

        // 2. Hidden lines from +Z top reveal the occluded underside pocket edges.
        let top_plain = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Top,
                line_art: true,
                hidden_lines: false,
                ..Default::default()
            },
        )
        .unwrap();
        let top_hidden = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Top,
                line_art: true,
                hidden_lines: true,
                ..Default::default()
            },
        )
        .unwrap();
        assert_ne!(top_plain, top_hidden);
        let (_, _, px_plain) = decode_rgb_png(&top_plain);
        let (_, _, px_hidden) = decode_rgb_png(&top_hidden);
        // Count non-white interior pixels inside the central pocket region (where top face is flat).
        let center_nonwhite = |px: &[[u8; 3]]| {
            let mut count = 0usize;
            for y in 260..508 {
                for x in 200..568 {
                    if px[y * SIZE + x] != super::WHITE_BG {
                        count += 1;
                    }
                }
            }
            count
        };
        assert_eq!(
            center_nonwhite(&px_plain),
            0,
            "flat top face without hidden lines should have blank interior"
        );
        assert!(
            center_nonwhite(&px_hidden) > 100,
            "hidden lines must draw dashed occluded underside pocket edges"
        );

        // 3. Exact `--mm-per-px` controls projected pixel width linearly (40 mm @ 0.25 -> 160 px,
        //    40 mm @ 0.5 -> 80 px).
        let measure_width_px = |mpp: f64| {
            let png = render_png_with(
                &model,
                &RenderOptions {
                    view: RenderView::Top,
                    line_art: true,
                    mm_per_px: Some(mpp),
                    ..Default::default()
                },
            )
            .unwrap();
            let (_, _, px) = decode_rgb_png(&png);
            let y = SIZE / 2;
            let first = (0..SIZE).find(|&x| px[y * SIZE + x] != super::WHITE_BG);
            let last = (0..SIZE)
                .rev()
                .find(|&x| px[y * SIZE + x] != super::WHITE_BG);
            (last.unwrap() - first.unwrap()) as f64
        };
        let w_fine = measure_width_px(0.25);
        let w_coarse = measure_width_px(0.5);
        assert!(
            (w_fine - 160.0).abs() <= 3.0,
            "expected ~160 px at 0.25 mm/px, got {w_fine}"
        );
        assert!(
            (w_coarse - 80.0).abs() <= 3.0,
            "expected ~80 px at 0.5 mm/px, got {w_coarse}"
        );

        // 4. Orthographic `--grid` draws background grid pixels + scale bar cleanly.
        let top_grid = render_png_with(
            &model,
            &RenderOptions {
                view: RenderView::Top,
                line_art: true,
                grid: true,
                ..Default::default()
            },
        )
        .unwrap();
        assert_ne!(top_plain, top_grid);
        let (_, _, grid_px) = decode_rgb_png(&top_grid);
        assert!(
            grid_px.contains(&super::GRID_MINOR_RGB) || grid_px.contains(&super::GRID_AXIS_RGB),
            "expected background grid lines on orthographic --grid render"
        );

        // 5. Invalid `mm_per_px` values fail with Usage error.
        for bad in [0.0, -0.5, f64::NAN, f64::INFINITY] {
            let err = render_png_with(
                &model,
                &RenderOptions {
                    mm_per_px: Some(bad),
                    ..Default::default()
                },
            )
            .unwrap_err();
            assert_eq!(err.kind(), crate::ErrorKind::Usage);
        }
    }

    #[test]
    fn visual_diff_highlights_added_removed_and_unchanged_geometry() {
        let build = |src: &str| {
            let parsed = parse(src).unwrap();
            crate::compile(&parsed, &BTreeMap::new()).unwrap()
        };
        let base = build(
            r#"partdown 2 part "Base" {
                sketch s on xy { r = rect(24, 16) }
                body = extrude(s, 8)
            }"#,
        );
        let with_boss = build(
            r#"partdown 2 part "WithBoss" {
                sketch s on xy { r = rect(24, 16) }
                body = extrude(s, 8)
                sketch b on body.top { c = circle(d: 8) }
                boss = extrude(b, 6)
            }"#,
        );
        let with_hole = build(
            r#"partdown 2 part "WithHole" {
                sketch s on xy { r = rect(24, 16) }
                body = extrude(s, 8)
                sketch h on body.top { c = circle(d: 8) }
                bore = cut(h)
            }"#,
        );

        // Count green (added) and red (removed) pixels excluding the top-right legend strip.
        let classify_pixels = |png: &[u8]| -> (usize, usize, usize) {
            let (w, h, px) = decode_rgb_png(png);
            assert_eq!((w, h), (SIZE, SIZE));
            let (mut green, mut red, mut gray) = (0, 0, 0);
            for y in 30..h {
                for x in 0..w {
                    let [r, g, b] = px[y * w + x];
                    if g > r.saturating_add(40) && g > b.saturating_add(20) {
                        green += 1;
                    } else if r > g.saturating_add(40) && r > b.saturating_add(40) {
                        red += 1;
                    } else if (r as i32 - g as i32).abs() <= 14
                        && (g as i32 - b as i32).abs() <= 18
                        && r < 220
                        && r > 70
                    {
                        gray += 1;
                    }
                }
            }
            (green, red, gray)
        };

        // Identical parts -> neutral gray only, zero added/removed highlights.
        let same_out = crate::render_diff_report(
            crate::SolidRef::Part(&base),
            crate::SolidRef::Part(&base),
            &RenderOptions {
                view: RenderView::Top,
                ..Default::default()
            },
        )
        .unwrap();
        let (sg, sr, sgray) = classify_pixels(&same_out.png);
        assert_eq!(sg, 0, "identical diff should have 0 added pixels");
        assert_eq!(sr, 0, "identical diff should have 0 removed pixels");
        assert!(
            sgray > 10_000,
            "identical diff should show neutral gray solid"
        );

        // Added boss -> strong green highlight, zero red.
        let add_out = crate::render_diff_report(
            crate::SolidRef::Part(&base),
            crate::SolidRef::Part(&with_boss),
            &RenderOptions {
                view: RenderView::Top,
                ..Default::default()
            },
        )
        .unwrap();
        let (ag, ar, agray) = classify_pixels(&add_out.png);
        assert!(
            ag > 10_000,
            "added boss should highlight in green, got {ag}"
        );
        assert_eq!(ar, 0, "added boss should have 0 removed pixels");
        assert!(agray > 10_000, "unchanged base should remain neutral gray");

        // Drilled through-hole -> strong coral-red highlight, zero green.
        let rem_out = crate::render_diff_report(
            crate::SolidRef::Part(&base),
            crate::SolidRef::Part(&with_hole),
            &RenderOptions {
                view: RenderView::Top,
                ..Default::default()
            },
        )
        .unwrap();
        let (rg, rr, rgray) = classify_pixels(&rem_out.png);
        assert_eq!(rg, 0, "drilled hole should have 0 added pixels");
        assert!(
            rr > 10_000,
            "drilled hole should highlight in red, got {rr}"
        );
        assert!(rgray > 10_000, "unchanged plate should remain neutral gray");

        // Sheet mode + grid + hidden lines with simultaneous addition & removal (shifted boss).
        let shifted_boss = build(
            r#"partdown 2 part "ShiftedBoss" {
                sketch s on xy { r = rect(24, 16) }
                body = extrude(s, 8)
                sketch b on body.top { c = circle(d: 8, center: [6, 0]) }
                boss = extrude(b, 6)
            }"#,
        );
        let sheet_out = crate::render_diff_report(
            crate::SolidRef::Part(&with_boss),
            crate::SolidRef::Part(&shifted_boss),
            &RenderOptions {
                view: RenderView::Sheet,
                grid: true,
                hidden_lines: true,
                ..Default::default()
            },
        )
        .unwrap();
        let (shg, shr, _) = classify_pixels(&sheet_out.png);
        assert!(
            shg > 5_000 && shr > 5_000,
            "expected both added ({shg}) and removed ({shr}) pixels in sheet diff"
        );

        // Addition-only vertical growth (`Front` view): `A`'s top edge at z=8 must NOT bleed
        // dark-red pixels onto `B`'s green added band.
        let taller = build(
            r#"partdown 2 part "Taller" {
                sketch s on xy { r = rect(24, 16) }
                body = extrude(s, 14)
            }"#,
        );
        let front_add = crate::render_diff_report(
            crate::SolidRef::Part(&base),
            crate::SolidRef::Part(&taller),
            &RenderOptions {
                view: RenderView::Front,
                ..Default::default()
            },
        )
        .unwrap();
        let (fg, fr, _) = classify_pixels(&front_add.png);
        assert!(
            fg > 5_000,
            "taller box should highlight added band in green"
        );
        assert_eq!(fr, 0, "addition-only diff must not bleed dark-red A edges");

        // Identical `.part` vs round-tripped `.step` -> zero red/green pixels.
        let base_step = base.export_step().unwrap();
        let loaded_base = crate::load_step(base_step.as_bytes(), "base").unwrap();
        let step_same = crate::render_diff_report(
            crate::SolidRef::Part(&base),
            crate::SolidRef::Step(&loaded_base),
            &RenderOptions {
                view: RenderView::Iso,
                edges: Some(true),
                ..Default::default()
            },
        )
        .unwrap();
        let (stg, str_, _) = classify_pixels(&step_same.png);
        assert_eq!(stg, 0, "identical part vs STEP should have 0 green pixels");
        assert_eq!(str_, 0, "identical part vs STEP should have 0 red pixels");

        // Clipping `A` completely away (`-z=8`) while `B` (`z=0..14`) remains visible:
        // must succeed with green added region and zero phantom red `A` edges.
        let clip_a_away = crate::render_diff_report(
            crate::SolidRef::Part(&base),
            crate::SolidRef::Part(&taller),
            &RenderOptions {
                view: RenderView::Front,
                clips: vec![ClipPlane::parse("-z=8").unwrap()],
                ..Default::default()
            },
        )
        .unwrap();
        let (cg, cr, _) = classify_pixels(&clip_a_away.png);
        assert!(cg > 5_000, "surviving B slice should render green");
        assert_eq!(cr, 0, "clipped-away A must not draw phantom red edges");
    }

    #[test]
    fn scale_bar_grid_bounds_and_curved_hidden_dashes_are_robust() {
        // 1. 12.5 mm part with `--view sheet --grid` and `--mm-per-px 0.036` (guards against
        //    5*0.45 rounding loop in scale bar sizing).
        let part_12_5 = evaluate(
            &parse(
                r#"partdown 2 part "Box125" {
                    sketch s on xy { r = rect(12.5, 12.5) }
                    b = extrude(s, 12.5)
                }"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        let sheet_grid = render_png_with(
            &part_12_5,
            &RenderOptions {
                view: RenderView::Sheet,
                grid: true,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(&sheet_grid[..8], b"\x89PNG\r\n\x1a\n");
        let sheet_fixed = render_png_with(
            &part_12_5,
            &RenderOptions {
                view: RenderView::Sheet,
                mm_per_px: Some(0.036),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(&sheet_fixed[..8], b"\x89PNG\r\n\x1a\n");

        // 2. Offset part with extreme valid/invalid `mm_per_px` never panics or overflows grid.
        let offset_box = evaluate(
            &parse(
                r#"partdown 2 part "OffsetBox" {
                    sketch s on xy { r = rect(20, 14, center: [-10, 0]) }
                    b = extrude(s, 8)
                }"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        for bad in [1e-20, 1e-300, 1e307] {
            let err = render_png_with(
                &offset_box,
                &RenderOptions {
                    view: RenderView::Top,
                    grid: true,
                    mm_per_px: Some(bad),
                    ..Default::default()
                },
            )
            .unwrap_err();
            assert_eq!(err.kind(), crate::ErrorKind::Usage);
        }
        // Extreme valid range ends (`1e-9` zoomed into center, `1e9` zoomed far out) don't panic.
        let _ = render_png_with(
            &offset_box,
            &RenderOptions {
                view: RenderView::Top,
                grid: true,
                mm_per_px: Some(1e-9),
                ..Default::default()
            },
        );

        // 3. Curved occluded edge (underside blind circular bore viewed from +Z) draws true
        //    dashed hidden lines (both non-white dash pixels and white gap pixels along circle),
        //    and `--no-edges --hidden-lines` still draws hidden dashes cleanly.
        let bored = evaluate(
            &parse(
                r#"partdown 2 part "BlindCircle" {
                    sketch s on xy { r = rect(40, 40) }
                    plate = extrude(s, 10)
                    sketch h on plate.bottom { c = circle(d: 20) }
                    bore = cut(h, depth: 5)
                }"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        let top_dashed = render_png_with(
            &bored,
            &RenderOptions {
                view: RenderView::Top,
                line_art: true,
                edges: Some(false),
                hidden_lines: true,
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, px) = decode_rgb_png(&top_dashed);
        // Sample along the projected circle of radius 10 mm centered at (SIZE/2, SIZE/2).
        // Auto-fit scale on 40 mm box in 768 px: 40 mm -> 0.88 * 768 = 675.84 px => r = 168.96 px.
        let r_px = 0.88 * SIZE as f64 * (10.0 / 40.0);
        let mut hit_dash = 0usize;
        let mut hit_gap = 0usize;
        for k in 0..360 {
            let ang = (k as f64).to_radians();
            let mut dark_near = false;
            for dr in [-1.0_f64, 0.0, 1.0] {
                let x = (SIZE as f64 * 0.5 + (r_px + dr) * ang.cos()).round() as usize;
                let y = (SIZE as f64 * 0.5 + (r_px + dr) * ang.sin()).round() as usize;
                if px[y * SIZE + x] != super::WHITE_BG {
                    dark_near = true;
                }
            }
            if dark_near {
                hit_dash += 1;
            } else {
                hit_gap += 1;
            }
        }
        assert!(
            hit_dash > 60 && hit_gap > 60,
            "curved hidden circle must be dashed (dash={hit_dash}, gap={hit_gap})"
        );
    }

    #[test]
    fn preview_mesh_emits_valid_unit_normals_and_edges() {
        let part = parse(
            r#"partdown 2
part "MeshTest" {
  sketch s on xy { r = rect(20, 10) - circle(d: 4) }
  body = extrude(s, 6)
}"#,
        )
        .unwrap();
        let compiled = crate::compile(&part, &BTreeMap::new()).unwrap();
        let preview = compiled.prepare_preview().unwrap();
        let mesh = preview.mesh();
        assert!(!mesh.positions.is_empty());
        assert_eq!(mesh.positions.len(), mesh.normals.len());
        assert_eq!(mesh.positions.len() % 3, 0);
        assert!(!mesh.indices.is_empty());
        assert_eq!(mesh.indices.len() % 3, 0);
        assert!(!mesh.edges.is_empty());
        assert_eq!(mesh.edges.len() % 6, 0);

        let vcount = (mesh.positions.len() / 3) as u32;
        assert!(mesh.indices.iter().all(|&i| i < vcount));
        for n in mesh.normals.as_chunks::<3>().0 {
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            assert!((len - 1.0).abs() < 1e-4, "expected unit normal, got {len}");
        }
        // Distinct B-rep faces split shared corner vertices so planar caps keep
        // exact +/-Z normals rather than averaging with vertical walls.
        let top_normals = mesh
            .positions
            .as_chunks::<3>()
            .0
            .iter()
            .zip(mesh.normals.as_chunks::<3>().0.iter())
            .filter(|(p, n)| (p[2] - 6.0).abs() < 1e-3 && n[2] > 0.99)
            .count();
        assert!(top_normals >= 4, "expected crisp +Z top-face vertices");
    }

    #[test]
    fn preview_mesh_welds_seam_across_cell_boundary_and_skips_nonfinite() {
        use super::{Preview, Vec3};
        // Two triangles in the same face meeting at x = 0.000009999 vs 0.000010001
        // (straddling WELD_CELL = 1e-5) plus a degenerate NaN triangle that must be skipped.
        let preview = Preview {
            positions: vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.000009999, 0.0, 0.0),
                Vec3::new(0.000009999, 0.0, 1.0),
                Vec3::new(0.000010001, 0.0, 0.0),
                Vec3::new(1.0, 0.5, 0.0),
                Vec3::new(0.000010001, 0.0, 1.0),
                Vec3::new(f64::NAN, 0.0, 0.0),
            ],
            triangles: vec![[0, 1, 2], [3, 4, 5], [0, 1, 6]],
            face_ranges: Vec::new(), // also exercises empty face_ranges fallback
            face_colors: Vec::new(),
            edge_segments: Vec::new(),
            groups: Vec::new(),
            warnings: Vec::new(),
        };
        let mesh = preview.mesh();
        assert_eq!(mesh.indices.len(), 6, "NaN triangle should be skipped");
        assert!(mesh.positions.iter().all(|v| v.is_finite()));
        assert!(mesh.normals.iter().all(|v| v.is_finite()));
        // Vertices 1 and 3 straddle the 1e-5 cell boundary and must share welded normals.
        let seam_norms: Vec<[f32; 3]> = mesh
            .positions
            .as_chunks::<3>()
            .0
            .iter()
            .zip(mesh.normals.as_chunks::<3>().0.iter())
            .filter(|(p, _)| (p[0] - 1e-5).abs() < 1e-6 && p[2].abs() < 1e-6)
            .map(|(_, &n)| n)
            .collect();
        assert_eq!(seam_norms.len(), 2);
        let dot = seam_norms[0][0] * seam_norms[1][0]
            + seam_norms[0][1] * seam_norms[1][1]
            + seam_norms[0][2] * seam_norms[1][2];
        assert!(
            dot > 0.9999,
            "seam normals should match across cell boundary, got dot={dot}"
        );
    }

    #[test]
    fn parse_color_rgb_handles_hex_short_hex_and_named_colors() {
        use super::parse_color_rgb;
        assert_eq!(parse_color_rgb("#ff0080"), Some([1.0, 0.0, 128.0 / 255.0]));
        assert_eq!(parse_color_rgb(" #0f8 "), Some([0.0, 1.0, 136.0 / 255.0]));
        assert!(parse_color_rgb("Steel").is_some());
        assert!(parse_color_rgb("brass").is_some());
        assert_eq!(parse_color_rgb("#12345"), None);
        assert_eq!(parse_color_rgb("#zzzzzz"), None);
        assert_eq!(parse_color_rgb("unknown_swatch"), None);
    }

    #[test]
    fn cutout_parse_validation_and_segment_clipping() {
        use super::{Cutout, Vec3, clip_segment_against_cutout};
        let q = Cutout::parse("+x,-y").unwrap();
        assert_eq!(q.planes.len(), 2);
        assert_eq!(q.to_spec(), "x,-y");
        assert_eq!(Cutout::parse(&q.to_spec()).unwrap(), q);

        let oct = Cutout::parse("+x=0,-y=0,+z=30").unwrap();
        assert_eq!(oct.planes.len(), 3);
        assert_eq!(oct.to_spec(), "x,-y,z=30");
        assert!(oct.removes(Vec3::new(1.0, -1.0, 31.0)));
        assert!(!oct.removes(Vec3::new(-1.0, -1.0, 31.0)));
        assert!(!oct.removes(Vec3::new(1.0, 1.0, 31.0)));
        assert!(!oct.removes(Vec3::new(1.0, -1.0, 29.0)));

        for bad in [
            "",
            "+x",
            "+x,-x",
            "x,x,y",
            "x,y,z,x",
            "+x,",
            "+x,-y=nan",
            "+x,-y=inf",
            "w,x",
        ] {
            assert!(Cutout::parse(bad).is_err(), "expected error for '{bad}'");
        }

        // Segment crossing into removed quadrant (+x, -y) clips cleanly at x=0.
        let mut out = Vec::new();
        clip_segment_against_cutout(
            Vec3::new(-10.0, -5.0, 5.0),
            Vec3::new(10.0, -5.0, 5.0),
            &q,
            &mut out,
        );
        assert_eq!(out.len(), 1);
        assert!((out[0][0] - Vec3::new(-10.0, -5.0, 5.0)).norm() < 1e-9);
        assert!((out[0][1] - Vec3::new(0.0, -5.0, 5.0)).norm() < 1e-9);

        // Segment completely inside removed quadrant vanishes.
        out.clear();
        clip_segment_against_cutout(
            Vec3::new(2.0, -8.0, 5.0),
            Vec3::new(8.0, -2.0, 5.0),
            &q,
            &mut out,
        );
        assert!(out.is_empty());

        // Segment in kept +y half survives unbroken.
        out.clear();
        clip_segment_against_cutout(
            Vec3::new(-10.0, 5.0, 5.0),
            Vec3::new(10.0, 5.0, 5.0),
            &q,
            &mut out,
        );
        assert_eq!(out.len(), 1);
        assert!((out[0][0] - Vec3::new(-10.0, 5.0, 5.0)).norm() < 1e-9);
        assert!((out[0][1] - Vec3::new(10.0, 5.0, 5.0)).norm() < 1e-9);
    }

    #[test]
    fn section_cap_rgb_contrasts_and_preserves_hue() {
        use super::{ASSEMBLY_PALETTE, section_cap_rgb};
        let blue = section_cap_rgb(ASSEMBLY_PALETTE[0]);
        let amber = section_cap_rgb(ASSEMBLY_PALETTE[1]);
        // Darkened vs base surface without washing out toward white.
        assert!(blue[0] + blue[1] + blue[2] < ASSEMBLY_PALETTE[0].iter().sum::<f64>());
        assert!(amber[0] + amber[1] + amber[2] < ASSEMBLY_PALETTE[1].iter().sum::<f64>());
        // Strong chromatic separation preserved.
        assert!(blue[2] > blue[0] + 100.0);
        assert!(amber[0] > amber[2] + 140.0);
        // Dark/black base lifts slightly so cut face stays readable.
        let black = [34.0, 38.0, 44.0];
        let black_cap = section_cap_rgb(black);
        assert!(black_cap.iter().sum::<f64>() > black.iter().sum::<f64>() + 60.0);
    }
}
