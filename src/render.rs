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
const OUTLINE: [u8; 3] = [26, 57, 82];
const SURFACE_RGB: [f64; 3] = [91., 171., 217.];
const CUT_RGB: [f64; 3] = [214., 128., 84.];
const BACKFACE_RGB: [f64; 3] = [68., 118., 150.];
const BORDER_RGB: [u8; 3] = [180, 190, 200];
const LABEL_RGB: [u8; 3] = [44, 62, 80];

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
    /// Optional close-up camera focus region (with ~15% framing padding).
    pub focus: Option<RenderFocus>,
    /// Optional B-rep feature-edge overlay override.
    /// When `None`, edges are drawn automatically on orthographic views (`front`, `back`,
    /// `right`, `left`, `top`, `bottom`, `sheet`) and omitted on isometric views for
    /// backward-compatible default output.
    pub edges: Option<bool>,
}

/// Result of rendering a preview image, including any non-fatal fallback warnings.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RenderOutput {
    pub png: Vec<u8>,
    pub warnings: Vec<String>,
}

pub fn render_png(model: &crate::Model) -> Result<Vec<u8>> {
    render(&crate::step::build(model)?)
}

pub fn render_png_with(model: &crate::Model, options: &RenderOptions) -> Result<Vec<u8>> {
    render_with(&crate::step::build(model)?, options)
}

pub(crate) fn render(body: &Brep) -> Result<Vec<u8>> {
    render_with(body, &RenderOptions::default())
}

/// An immutable preview of one solid at the current tessellation settings.
/// Reuse it across views and clips. Preparing a new solid requires a new
/// preview. Dropping the preview releases its mesh.
pub struct Preview {
    positions: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    edge_segments: Vec<[Vec3; 2]>,
    warnings: Vec<String>,
}

impl Preview {
    /// Render a view from this mesh. Clipping never changes later views.
    pub fn render_png_with(&self, options: &RenderOptions) -> Result<Vec<u8>> {
        render_mesh(
            &self.positions,
            &self.triangles,
            &self.edge_segments,
            options,
        )
    }

    /// Render a view and include the warnings from preparing this mesh.
    pub fn render_png_report(&self, options: &RenderOptions) -> Result<RenderOutput> {
        Ok(RenderOutput {
            png: self.render_png_with(options)?,
            warnings: self.warnings.clone(),
        })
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

pub(crate) fn tessellate_body_with_fallback(body: &Brep) -> Result<Preview> {
    let span = springrep::measure::bbox(body).diagonal();
    if !(span.is_finite() && span > 0.) {
        return Err(Error::render("empty solid"));
    }
    let edge_segments = extract_feature_edges(body, span);
    let fine_err = match mesh::tessellate(body, &mesh::MeshOptions::new(span / 3000., 0.12)) {
        Ok(m) => {
            return Ok(Preview {
                positions: m.positions,
                triangles: m.triangles,
                edge_segments,
                warnings: Vec::new(),
            });
        }
        Err(e) => e.to_string(),
    };
    for (div, ang) in [(800., 0.25), (200., 0.45)] {
        if let Ok(m) = mesh::tessellate(body, &mesh::MeshOptions::new(span / div, ang))
            && !m.triangles.is_empty()
        {
            return Ok(Preview {
                positions: m.positions,
                triangles: m.triangles,
                edge_segments,
                warnings: vec![format!(
                    "preview fallback: used coarser tessellation after fine tessellation failed ({fine_err})"
                )],
            });
        }
    }
    let (positions, triangles, skipped, total) = fallback_tessellate_faces(body, span);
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
    Ok(Preview {
        positions,
        triangles,
        edge_segments,
        warnings: vec![warning],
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

fn fallback_tessellate_faces(
    body: &Brep,
    span: f64,
) -> (Vec<Vec3>, Vec<[u32; 3]>, Vec<usize>, usize) {
    let opts = mesh::MeshOptions::new((span / 600.).max(1e-4), 0.25);
    let mut positions = Vec::new();
    let mut triangles = Vec::new();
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
        for [i, j, k] in local_tris {
            let tri = if face.reversed {
                [base + i as u32, base + k as u32, base + j as u32]
            } else {
                [base + i as u32, base + j as u32, base + k as u32]
            };
            triangles.push(tri);
        }
    }
    (positions, triangles, skipped, total)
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
    Some([a, b])
}

fn render_mesh(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    edge_segments: &[[Vec3; 2]],
    options: &RenderOptions,
) -> Result<Vec<u8>> {
    for &tri in triangles {
        if tri.iter().any(|&i| i as usize >= vertices.len()) {
            return Err(Error::render("invalid mesh index"));
        }
    }
    if let Some(focus) = options.focus {
        // Validate caller-constructed RenderFocus values cleanly.
        match focus {
            RenderFocus::PointRadius { center, radius } => {
                RenderFocus::point_radius(center, radius)?;
            }
            RenderFocus::Box { min, max } => {
                RenderFocus::from_box(min, max)?;
            }
        }
    }
    let clips = dedup_clips(&options.clips)?;
    let clipped_storage;
    let (verts, tris, cut_caps): (&[Vec3], &[[u32; 3]], Vec<CutCap>) = if clips.is_empty() {
        (vertices, triangles, Vec::new())
    } else {
        clipped_storage = clip_mesh(vertices, triangles, &clips);
        (&clipped_storage.0, &clipped_storage.1, clipped_storage.2)
    };
    if tris.is_empty() {
        return Err(Error::render("no visible faces"));
    }
    let clipped_edges_storage;
    let active_edges: &[[Vec3; 2]] = if clips.is_empty() {
        edge_segments
    } else {
        let mut out = Vec::with_capacity(edge_segments.len());
        for &[a, b] in edge_segments {
            if let Some(seg) = clip_segment_against_clips(a, b, &clips) {
                out.push(seg);
            }
        }
        for cap in &cut_caps {
            for &[a, b] in cap.points_3d.as_chunks::<2>().0 {
                if let Some(seg) = clip_segment_against_clips(a, b, &clips) {
                    out.push(seg);
                }
            }
        }
        clipped_edges_storage = out;
        &clipped_edges_storage
    };
    if options.view == RenderView::Sheet {
        render_sheet(verts, tris, active_edges, &cut_caps, &clips, options)
    } else {
        let show_edges = options
            .edges
            .unwrap_or_else(|| options.view.is_orthographic());
        let pixels = rasterize_panel(
            verts,
            tris,
            if show_edges { active_edges } else { &[] },
            &cut_caps,
            &clips,
            options.view,
            options.focus,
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
    /// Original 3D endpoints used to bound the screen scan.
    points_3d: Vec<Vec3>,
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

fn clip_mesh(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    clips: &[ClipPlane],
) -> (Vec<Vec3>, Vec<[u32; 3]>, Vec<CutCap>) {
    // Collect cut-cap loops from the original closed mesh so each plane's
    // cross-section consists of closed loops even when multiple planes intersect.
    let mut caps = Vec::with_capacity(clips.len());
    for &plane in clips {
        let (e1, e2) = plane.plane_basis();
        let (segments, points_3d) = slice_plane_segments(vertices, triangles, plane);
        if !segments.is_empty() {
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
            let bands = segment_bands(segments, uv_bounds);
            caps.push(CutCap {
                plane,
                e1,
                e2,
                bands,
                uv_bounds,
                points_3d,
            });
        }
    }

    // Sequentially clip exterior triangles against every half-space.
    let mut current: Vec<[Vec3; 3]> = triangles
        .iter()
        .map(|&[a, b, c]| {
            [
                vertices[a as usize],
                vertices[b as usize],
                vertices[c as usize],
            ]
        })
        .collect();
    let mut next = Vec::new();
    for &plane in clips {
        next.clear();
        for tri in &current {
            clip_triangle_against_plane(*tri, plane, &mut next);
        }
        std::mem::swap(&mut current, &mut next);
    }

    let mut out_verts = Vec::with_capacity(current.len() * 3);
    let mut out_tris = Vec::with_capacity(current.len());
    for [a, b, c] in current {
        let base = out_verts.len() as u32;
        out_verts.push(a);
        out_verts.push(b);
        out_verts.push(c);
        out_tris.push([base, base + 1, base + 2]);
    }
    (out_verts, out_tris, caps)
}

fn clip_triangle_against_plane(tri: [Vec3; 3], plane: ClipPlane, out: &mut Vec<[Vec3; 3]>) {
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
            out.push(tri);
        }
        return;
    }
    let inside = [d[0] < 0., d[1] < 0., d[2] < 0.];
    let count = inside.iter().filter(|&&b| b).count();
    if count == 0 {
        return;
    }
    if count == 3 {
        out.push(tri);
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
        out.push([a, p_ab, p_ca]);
    } else {
        let k = inside.iter().position(|&b| !b).unwrap();
        let (a, b, c) = (tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]);
        let (da, db, dc) = (d[k], d[(k + 1) % 3], d[(k + 2) % 3]);
        let p_ab = lerp(a, b, da, db);
        let p_ca = lerp(c, a, dc, da);
        out.push([b, c, p_ca]);
        out.push([b, p_ca, p_ab]);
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

#[allow(clippy::too_many_arguments)]
fn rasterize_panel(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    edge_segments: &[[Vec3; 2]],
    cut_caps: &[CutCap],
    clips: &[ClipPlane],
    preset: RenderView,
    focus: Option<RenderFocus>,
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
    let (cx, cy, scale) = if let Some(target) = focus {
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
        // ~15% padding around the requested focus region.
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
    if !(scale.is_finite() && scale > 0.) {
        return Err(Error::render("empty preview"));
    }
    let half = panel_size as f64;
    for p in &mut points {
        *p = (*p - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
    }

    let mut depth = vec![f64::NEG_INFINITY; n * n];
    let mut colors = vec![BG; n * n];
    let has_clips = !clips.is_empty();
    let light = Vec3::new(-0.42, -0.72, 0.55);

    for &triangle in triangles {
        let [a, b, c] = triangle.map(|i| points[i as usize]);
        let u = b - a;
        let v = c - a;
        let normal = u.cross(v);
        if normal.z.abs() < 1e-10 {
            continue;
        }
        let n_screen = normal * (normal.z.signum() / normal.norm());
        let shade = 0.48 + 0.52 * n_screen.dot(light).max(0.);
        let base_rgb = if has_clips && normal.z > 0. {
            BACKFACE_RGB
        } else {
            SURFACE_RGB
        };
        let color = base_rgb.map(|t| (t * shade) as u8);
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
        for &p in &cap.points_3d {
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
        let shade = 0.48 + 0.52 * n_screen.dot(light).max(0.);
        let cap_color = CUT_RGB.map(|t| (t * shade) as u8);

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
                if clips
                    .iter()
                    .any(|&other| other != cap.plane && other.signed_distance(p) > 1e-9)
                {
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

    let outline_gap = 6. * (panel_size as f64 / SIZE as f64);

    // Optional depth-tested B-rep feature-edge overlay onto the 2x supersampled color buffer.
    if !edge_segments.is_empty() {
        let lim = (n - 1) as f64;
        let depth_bias = 1.0 * (panel_size as f64 / SIZE as f64).max(0.5);
        for &[p0, p1] in edge_segments {
            let a = (project(p0) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
            let b = (project(p1) - Vec3::new(cx, cy, 0.)) * scale + Vec3::new(half, half, 0.);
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
                // Sample only continuous 3x3 neighbors within `outline_gap` of `depth[idx]`
                // so step drops / hole rims cannot expose hidden back-side edges.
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
                }
                // Stamp a centered 2x2 brush in the 2x supersampled buffer -> crisp 1px antialiased line.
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
                        colors[yy as usize * n + xx as usize] = OUTLINE;
                    }
                }
            }
        }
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
    Ok(pixels)
}

fn render_sheet(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    edge_segments: &[[Vec3; 2]],
    cut_caps: &[CutCap],
    clips: &[ClipPlane],
    options: &RenderOptions,
) -> Result<Vec<u8>> {
    let panels = [
        (RenderView::Iso, "ISO", 0, 0),
        (RenderView::Front, "FRONT", PANEL_SIZE, 0),
        (RenderView::Top, "TOP", 0, PANEL_SIZE),
        (RenderView::Right, "RIGHT", PANEL_SIZE, PANEL_SIZE),
    ];
    let mut canvas = vec![BG; SIZE * SIZE];
    for (view, label, ox, oy) in panels {
        let show_edges = options.edges.unwrap_or(true);
        let panel = rasterize_panel(
            vertices,
            triangles,
            if show_edges { edge_segments } else { &[] },
            cut_caps,
            clips,
            view,
            options.focus,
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
            edge_segments: Vec::new(),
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
        let (verts, tris, skipped, total) = super::fallback_tessellate_faces(&brep, span);
        assert!(total >= 10);
        assert!(skipped.is_empty(), "unexpected skipped faces: {skipped:?}");
        assert!(!tris.is_empty());
        let png = super::render_mesh(&verts, &tris, &[], &RenderOptions::default()).unwrap();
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
}
