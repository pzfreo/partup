//! Analytic B-rep inspection, direct STEP loading, and geometric diffing.
use crate::{ClipAxis, CrossSection, Error, Model, RenderOptions, RenderOutput, Result};
use springrep::{
    geom::Surface,
    math::{Aabb, Vec3},
    measure, step,
    topo::Brep,
};

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn vec3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn clean_zero(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v }
}

fn aabb_distance_to_point(bb: &Aabb, p: Vec3) -> f64 {
    let dx = if p.x < bb.min.x {
        bb.min.x - p.x
    } else if p.x > bb.max.x {
        p.x - bb.max.x
    } else {
        0.0
    };
    let dy = if p.y < bb.min.y {
        bb.min.y - p.y
    } else if p.y > bb.max.y {
        p.y - bb.max.y
    } else {
        0.0
    };
    let dz = if p.z < bb.min.z {
        bb.min.z - p.z
    } else if p.z > bb.max.z {
        p.z - bb.max.z
    } else {
        0.0
    };
    dx.hypot(dy).hypot(dz)
}

fn brep_measurements(solid: &Brep) -> Result<crate::ir::Measurements> {
    let bb = measure::bbox(solid);
    let bmin = arr(bb.min);
    let bmax = arr(bb.max);
    if !bmin.iter().all(|v| v.is_finite()) || !bmax.iter().all(|v| v.is_finite()) {
        return Err(Error::model("invalid or non-closed B-rep geometry"));
    }
    let solids = solid.solid_ids().count();
    let mass = measure::mass_properties(solid);
    let raw_centroid = arr(mass.centre);
    let (volume, centroid) =
        if mass.volume.is_finite() && raw_centroid.iter().all(|v| v.is_finite()) {
            (mass.volume, raw_centroid)
        } else if solids == 0 {
            (0.0, arr((bb.min + bb.max) * 0.5))
        } else {
            return Err(Error::model("invalid or non-closed B-rep geometry"));
        };
    Ok(crate::ir::Measurements {
        dimensions: arr(bb.max - bb.min),
        bbox_min: bmin,
        bbox_max: bmax,
        centroid,
        volume,
        diameters: Vec::new(),
        solids,
    })
}

/// A STEP file loaded directly into a `springrep` B-rep for inspection,
/// rendering, slicing, and diffing without writing a wrapper `.part` file.
pub struct LoadedStep {
    name: String,
    measurements: crate::ir::Measurements,
    faces: usize,
    warnings: Vec<String>,
    rejected: Vec<String>,
    solid: Brep,
    raw_step: Vec<u8>,
}

impl std::fmt::Debug for LoadedStep {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LoadedStep")
            .field("name", &self.name)
            .field("faces", &self.faces)
            .field("measurements", &self.measurements)
            .finish_non_exhaustive()
    }
}

fn format_rejected(rejected: &[String]) -> String {
    let preview: Vec<&str> = rejected.iter().take(4).map(String::as_str).collect();
    if rejected.len() > 4 {
        format!(
            "{} (+{} more)",
            preview.join("; "),
            rejected.len() - preview.len()
        )
    } else {
        preview.join("; ")
    }
}

/// Load a STEP file directly for `info`, `render`, `inspect`, `audit`, and `diff`.
pub fn load_step(bytes: &[u8], name: &str) -> Result<LoadedStep> {
    let import = step::read(bytes, name).map_err(|e| Error::io(e.to_string()))?;
    if import.brep.face_count() == 0 {
        if !import.rejected.is_empty() {
            return Err(Error::model(format!(
                "STEP import rejected {} entity/entities: {}",
                import.rejected.len(),
                format_rejected(&import.rejected)
            )));
        }
        return Err(Error::model("STEP file contains no readable faces"));
    }
    let measurements = brep_measurements(&import.brep)?;
    let faces = import.brep.face_count();
    let mut warnings = Vec::new();
    if !import.rejected.is_empty() {
        warnings.push(format!(
            "STEP import rejected {} entity/entities: {}",
            import.rejected.len(),
            format_rejected(&import.rejected)
        ));
    }
    if !import.healed.is_empty() {
        warnings.push(format!(
            "STEP import healed {} entity/entities",
            import.healed.len()
        ));
    }
    Ok(LoadedStep {
        name: name.to_owned(),
        measurements,
        faces,
        warnings,
        rejected: import.rejected,
        solid: import.brep,
        raw_step: bytes.to_vec(),
    })
}

impl LoadedStep {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn measurements(&self) -> &crate::ir::Measurements {
        &self.measurements
    }

    pub fn faces(&self) -> usize {
        self.faces
    }

    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }

    /// Tessellate once for repeated views of this solid. The returned
    /// preview owns its mesh and remains a snapshot if the design changes.
    pub fn prepare_preview(&self) -> Result<crate::Preview> {
        crate::render::tessellate_body_with_fallback(&self.solid)
    }

    /// Borrow the original STEP bytes (preserving AP242 semantic PMI and face numbering).
    pub fn raw_step(&self) -> &[u8] {
        &self.raw_step
    }

    /// Survey recognized manufacturing features, repeated patterns, and AP242 PMI
    /// from the original STEP bytes.
    #[cfg(feature = "survey")]
    pub fn survey(&self) -> Result<crate::SurveyReport> {
        crate::survey::survey_step_bytes(&self.raw_step, &self.name)
    }

    pub fn render_png_with(&self, options: &RenderOptions) -> Result<Vec<u8>> {
        crate::render::render_with(&self.solid, options)
    }

    pub fn render_png_report(&self, options: &RenderOptions) -> Result<RenderOutput> {
        crate::render::render_report(&self.solid, options)
    }

    pub fn slice_profile(&self, axis: ClipAxis, count: usize) -> Result<Vec<CrossSection>> {
        crate::render::slice_profile(&self.solid, axis, count)
    }

    pub fn slice_profile_report(
        &self,
        axis: ClipAxis,
        count: usize,
    ) -> Result<(Vec<CrossSection>, Vec<String>)> {
        crate::render::slice_profile_report(&self.solid, axis, count)
    }

    pub fn inspect(&self, options: &InspectOptions) -> InspectReport {
        inspect_brep(&self.solid, options)
    }

    /// Compute exact Euler-Poincaré topology (`genus`, `voids`, `shells`, `per_solid`).
    pub fn topology(&self) -> crate::TopologySummary {
        crate::audit::topology_of(&self.solid)
    }

    /// Audit the loaded STEP solid for validity, thin walls, suspect fillets,
    /// sliver faces, and mesh/edge gaps.
    pub fn audit(&self, options: &crate::AuditOptions) -> crate::AuditReport {
        let mut rep = crate::audit::audit_brep(&self.solid, None, Some(&self.raw_step), options);
        if !self.rejected.is_empty() {
            for msg in self.rejected.iter().take(8) {
                rep.warnings.push(crate::AuditWarning {
                    code: "step_rejected".into(),
                    severity: crate::AuditSeverity::Error,
                    message: format!("STEP entity rejected during import: {msg}"),
                    count: Some(1),
                    measured_mm: None,
                    threshold_mm: None,
                    location_mm: None,
                    bbox_mm: None,
                    faces: Vec::new(),
                    edges: Vec::new(),
                    feature: None,
                });
            }
            rep.passed = false;
            rep.solid_valid = false;
        }
        rep
    }

    pub(crate) fn solid(&self) -> &Brep {
        &self.solid
    }
}

/// Filters for `partup inspect`.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct InspectOptions {
    pub planes: bool,
    pub cylinders: bool,
    pub cones: bool,
    pub tori: bool,
    pub stacks: bool,
    pub blends: bool,
    pub cavities: bool,
    /// Optional spatial sphere filter `(center_mm, radius_mm)`.
    pub near: Option<([f64; 3], f64)>,
}

impl InspectOptions {
    fn include_all(&self) -> bool {
        !self.planes
            && !self.cylinders
            && !self.cones
            && !self.tori
            && !self.stacks
            && !self.blends
            && !self.cavities
    }

    pub fn wants_planes(&self) -> bool {
        self.include_all() || self.planes
    }

    pub fn wants_cylinders(&self) -> bool {
        self.include_all() || self.cylinders
    }

    pub fn wants_cones(&self) -> bool {
        self.include_all() || self.cones
    }

    pub fn wants_tori(&self) -> bool {
        self.include_all() || self.tori
    }

    pub fn wants_stacks(&self) -> bool {
        self.include_all() || self.stacks
    }

    pub fn wants_blends(&self) -> bool {
        self.include_all() || self.blends
    }

    pub fn wants_cavities(&self) -> bool {
        self.include_all() || self.cavities
    }
}

#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct SurfaceCounts {
    pub planes: usize,
    pub cylinders: usize,
    pub cones: usize,
    pub tori: usize,
    pub spheres: usize,
    pub other: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlaneGroup {
    pub normal: [f64; 3],
    pub offset_mm: f64,
    pub face_count: usize,
    pub face_ids: Vec<usize>,
    pub total_area_mm2: f64,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct CylinderInfo {
    pub face_id: usize,
    pub center_mm: [f64; 3],
    pub axis: [f64; 3],
    pub radius_mm: f64,
    pub axial_span_mm: [f64; 2],
    pub area_mm2: f64,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub sense: &'static str,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ConeInfo {
    pub face_id: usize,
    pub origin_mm: [f64; 3],
    pub axis: [f64; 3],
    pub radius_mm: f64,
    pub half_angle_deg: f64,
    pub axial_span_mm: [f64; 2],
    pub area_mm2: f64,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub sense: &'static str,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TorusInfo {
    pub face_id: usize,
    pub center_mm: [f64; 3],
    pub axis: [f64; 3],
    pub major_radius_mm: f64,
    pub minor_radius_mm: f64,
    pub axial_span_mm: [f64; 2],
    pub area_mm2: f64,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub sense: &'static str,
}

#[derive(Debug, Clone, PartialEq)]
pub struct InspectReport {
    pub total_faces: usize,
    pub matched_faces: usize,
    pub counts: SurfaceCounts,
    pub planes: Option<Vec<PlaneGroup>>,
    pub cylinders: Option<Vec<CylinderInfo>>,
    pub cones: Option<Vec<ConeInfo>>,
    pub tori: Option<Vec<TorusInfo>>,
    pub coaxial_stacks: Option<Vec<crate::CoaxialStack>>,
    pub blend_chains: Option<Vec<crate::BlendChain>>,
    pub cavity_pairings: Option<Vec<crate::CavityPairing>>,
}

fn canonical_axis(axis: Vec3) -> Vec3 {
    let u = axis.unit().unwrap_or(Vec3::new(0., 0., 1.));
    if u.x.abs() > 1e-9 {
        if u.x < 0. { -u } else { u }
    } else if u.y.abs() > 1e-9 {
        if u.y < 0. { -u } else { u }
    } else if u.z < 0. {
        -u
    } else {
        u
    }
}

fn union_bbox(a: ([f64; 3], [f64; 3]), b: ([f64; 3], [f64; 3])) -> ([f64; 3], [f64; 3]) {
    (
        std::array::from_fn(|k| a.0[k].min(b.0[k])),
        std::array::from_fn(|k| a.1[k].max(b.1[k])),
    )
}

fn face_sense(body: &Brep, face_id: springrep::topo::FaceId) -> &'static str {
    let face = body.face(face_id);
    if let Some(&(p, n_out)) = measure::face_samples(body, face_id, 1).first() {
        match &face.surface {
            Surface::Cylinder(c) => {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let q = p - c.frame.origin;
                let radial = q - axis * q.dot(axis);
                if radial.norm() > 1e-12 {
                    return if n_out.dot(radial) >= 0.0 {
                        "convex"
                    } else {
                        "concave"
                    };
                }
            }
            Surface::Cone(c) => {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let q = p - c.frame.origin;
                let radial = q - axis * q.dot(axis);
                if radial.norm() > 1e-12 {
                    return if n_out.dot(radial) >= 0.0 {
                        "convex"
                    } else {
                        "concave"
                    };
                }
            }
            Surface::Torus(t) => {
                let axis = t.frame.z.unit().unwrap_or(t.frame.z);
                let q = p - t.frame.origin;
                let radial_major = q - axis * q.dot(axis);
                if let Some(dir) = radial_major.unit() {
                    let tube_center = t.frame.origin + dir * t.major;
                    let radial_minor = p - tube_center;
                    if radial_minor.norm() > 1e-12 {
                        return if n_out.dot(radial_minor) >= 0.0 {
                            "convex"
                        } else {
                            "concave"
                        };
                    }
                }
            }
            Surface::Sphere(s) => {
                let radial = p - s.frame.origin;
                if radial.norm() > 1e-12 {
                    return if n_out.dot(radial) >= 0.0 {
                        "convex"
                    } else {
                        "concave"
                    };
                }
            }
            _ => {}
        }
    }
    if face.reversed { "concave" } else { "convex" }
}

pub(crate) fn inspect_brep(body: &Brep, options: &InspectOptions) -> InspectReport {
    let mut total_faces = 0usize;
    let mut matched_faces = 0usize;
    let mut counts = SurfaceCounts::default();
    let mut planes: Vec<PlaneGroup> = Vec::new();
    let mut cylinders: Vec<CylinderInfo> = Vec::new();
    let mut cones: Vec<ConeInfo> = Vec::new();
    let mut tori: Vec<TorusInfo> = Vec::new();

    for (face_idx, face_id) in body.face_ids().enumerate() {
        total_faces += 1;
        let bb = measure::face_bbox(body, face_id);
        if let Some((pt, radius)) = options.near
            && (!pt.iter().all(|v| v.is_finite())
                || !radius.is_finite()
                || radius < 0.0
                || aabb_distance_to_point(&bb, vec3(pt)) > radius + 1e-9)
        {
            continue;
        }
        matched_faces += 1;
        let face = body.face(face_id);
        let area_mm2 = measure::face_area(body, face_id).max(0.0);
        let bmin = arr(bb.min);
        let bmax = arr(bb.max);
        let sense = face_sense(body, face_id);

        match &face.surface {
            Surface::Plane(p) => {
                counts.planes += 1;
                if options.wants_planes() {
                    let n = if face.reversed { -p.frame.z } else { p.frame.z }
                        .unit()
                        .unwrap_or(p.frame.z);
                    let offset = clean_zero(p.frame.origin.dot(n));
                    let normal = arr(n).map(clean_zero);
                    if let Some(group) = planes.iter_mut().find(|g| {
                        (vec3(g.normal) - n).norm() <= 1e-4 && (g.offset_mm - offset).abs() <= 1e-3
                    }) {
                        group.face_count += 1;
                        group.face_ids.push(face_idx);
                        group.total_area_mm2 += area_mm2;
                        let (lo, hi) =
                            union_bbox((group.bbox_min_mm, group.bbox_max_mm), (bmin, bmax));
                        group.bbox_min_mm = lo;
                        group.bbox_max_mm = hi;
                    } else {
                        planes.push(PlaneGroup {
                            normal,
                            offset_mm: offset,
                            face_count: 1,
                            face_ids: vec![face_idx],
                            total_area_mm2: area_mm2,
                            bbox_min_mm: bmin,
                            bbox_max_mm: bmax,
                        });
                    }
                }
            }
            Surface::Cylinder(c) => {
                counts.cylinders += 1;
                if options.wants_cylinders() {
                    let axis_v = canonical_axis(c.frame.z);
                    let (t0, t1) = measure::face_extent(body, face_id, axis_v);
                    let base = c.frame.origin - axis_v * c.frame.origin.dot(axis_v);
                    let mid = base + axis_v * (0.5 * (t0 + t1));
                    cylinders.push(CylinderInfo {
                        face_id: face_idx,
                        center_mm: arr(mid).map(clean_zero),
                        axis: arr(axis_v).map(clean_zero),
                        radius_mm: c.radius,
                        axial_span_mm: [clean_zero(t0), clean_zero(t1)],
                        area_mm2,
                        bbox_min_mm: bmin,
                        bbox_max_mm: bmax,
                        sense,
                    });
                }
            }
            Surface::Cone(c) => {
                counts.cones += 1;
                if options.wants_cones() {
                    let axis_v = c.frame.z.unit().unwrap_or(c.frame.z);
                    let (t0, t1) = measure::face_extent(body, face_id, axis_v);
                    cones.push(ConeInfo {
                        face_id: face_idx,
                        origin_mm: arr(c.frame.origin).map(clean_zero),
                        axis: arr(axis_v).map(clean_zero),
                        radius_mm: c.radius,
                        half_angle_deg: c.half_angle.to_degrees(),
                        axial_span_mm: [clean_zero(t0), clean_zero(t1)],
                        area_mm2,
                        bbox_min_mm: bmin,
                        bbox_max_mm: bmax,
                        sense,
                    });
                }
            }
            Surface::Torus(t) => {
                counts.tori += 1;
                if options.wants_tori() {
                    let axis_v = canonical_axis(t.frame.z);
                    let (t0, t1) = measure::face_extent(body, face_id, axis_v);
                    tori.push(TorusInfo {
                        face_id: face_idx,
                        center_mm: arr(t.frame.origin).map(clean_zero),
                        axis: arr(axis_v).map(clean_zero),
                        major_radius_mm: t.major,
                        minor_radius_mm: t.minor,
                        axial_span_mm: [clean_zero(t0), clean_zero(t1)],
                        area_mm2,
                        bbox_min_mm: bmin,
                        bbox_max_mm: bmax,
                        sense,
                    });
                }
            }
            Surface::Sphere(_) => {
                counts.spheres += 1;
            }
            _ => {
                counts.other += 1;
            }
        }
    }

    planes.sort_by(|a, b| {
        a.normal[2]
            .total_cmp(&b.normal[2])
            .then_with(|| a.normal[1].total_cmp(&b.normal[1]))
            .then_with(|| a.normal[0].total_cmp(&b.normal[0]))
            .then_with(|| a.offset_mm.total_cmp(&b.offset_mm))
    });
    cylinders.sort_by(|a, b| {
        a.radius_mm
            .total_cmp(&b.radius_mm)
            .then_with(|| a.center_mm[0].total_cmp(&b.center_mm[0]))
            .then_with(|| a.center_mm[1].total_cmp(&b.center_mm[1]))
            .then_with(|| a.center_mm[2].total_cmp(&b.center_mm[2]))
    });
    cones.sort_by(|a, b| {
        a.radius_mm
            .total_cmp(&b.radius_mm)
            .then_with(|| a.face_id.cmp(&b.face_id))
    });
    tori.sort_by(|a, b| {
        a.minor_radius_mm
            .total_cmp(&b.minor_radius_mm)
            .then_with(|| a.major_radius_mm.total_cmp(&b.major_radius_mm))
            .then_with(|| a.face_id.cmp(&b.face_id))
    });

    let analysis = crate::brep_analysis::analyze_brep(
        body,
        options.wants_stacks(),
        options.wants_blends(),
        options.wants_cavities(),
        options.near,
    );

    InspectReport {
        total_faces,
        matched_faces,
        counts,
        planes: options.wants_planes().then_some(planes),
        cylinders: options.wants_cylinders().then_some(cylinders),
        cones: options.wants_cones().then_some(cones),
        tori: options.wants_tori().then_some(tori),
        coaxial_stacks: options.wants_stacks().then_some(analysis.coaxial_stacks),
        blend_chains: options.wants_blends().then_some(analysis.blend_chains),
        cavity_pairings: options.wants_cavities().then_some(analysis.cavity_pairings),
    }
}

/// Summary of one added or removed face in a geometric diff.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceChange {
    pub kind: &'static str,
    pub summary: String,
    pub area_mm2: f64,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub sense: Option<&'static str>,
}

/// Geometric difference between two solids.
#[derive(Debug, Clone, PartialEq)]
pub struct DiffReport {
    pub delta_volume_mm3: f64,
    pub delta_bbox_min_mm: [f64; 3],
    pub delta_bbox_max_mm: [f64; 3],
    pub delta_faces: isize,
    pub delta_solids: isize,
    pub unchanged: bool,
    pub changed_region_bbox_mm: Option<[[f64; 3]; 2]>,
    pub added_surfaces: Vec<SurfaceChange>,
    pub removed_surfaces: Vec<SurfaceChange>,
}

#[derive(Clone)]
struct FaceSig {
    kind: &'static str,
    normal_or_axis: [f64; 3],
    origin: [f64; 3],
    primary: f64,
    secondary: f64,
    sense: Option<&'static str>,
    area: f64,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    summary: String,
}

impl FaceSig {
    fn matches(&self, other: &Self) -> bool {
        const LIN: f64 = 1e-3;
        const ANG: f64 = 1e-4;
        if self.kind != other.kind || self.sense != other.sense {
            return false;
        }
        if (self.area - other.area).abs() > LIN.max(1e-4 * self.area.max(other.area)) {
            return false;
        }
        for k in 0..3 {
            if (self.bbox_min[k] - other.bbox_min[k]).abs() > LIN
                || (self.bbox_max[k] - other.bbox_max[k]).abs() > LIN
            {
                return false;
            }
        }
        match self.kind {
            "plane" => {
                (vec3(self.normal_or_axis) - vec3(other.normal_or_axis)).norm() <= ANG
                    && (self.primary - other.primary).abs() <= LIN
            }
            "cylinder" | "torus" => {
                vec3(self.normal_or_axis)
                    .cross(vec3(other.normal_or_axis))
                    .norm()
                    <= ANG
                    && (self.primary - other.primary).abs() <= LIN
                    && (self.secondary - other.secondary).abs() <= LIN
                    && (vec3(self.origin) - vec3(other.origin)).norm() <= LIN
            }
            "cone" => {
                (vec3(self.normal_or_axis) - vec3(other.normal_or_axis)).norm() <= ANG
                    && (self.primary - other.primary).abs() <= LIN
                    && (self.secondary - other.secondary).abs() <= LIN
                    && (vec3(self.origin) - vec3(other.origin)).norm() <= LIN
            }
            "sphere" => {
                (self.primary - other.primary).abs() <= LIN
                    && (vec3(self.origin) - vec3(other.origin)).norm() <= LIN
            }
            _ => (vec3(self.origin) - vec3(other.origin)).norm() <= LIN,
        }
    }

    fn into_change(self) -> SurfaceChange {
        SurfaceChange {
            kind: self.kind,
            summary: self.summary,
            area_mm2: self.area,
            bbox_min_mm: self.bbox_min,
            bbox_max_mm: self.bbox_max,
            sense: self.sense,
        }
    }
}

fn face_signatures(body: &Brep) -> Vec<FaceSig> {
    let mut out = Vec::with_capacity(body.face_count());
    for face_id in body.face_ids() {
        let face = body.face(face_id);
        let bb = measure::face_bbox(body, face_id);
        let area = measure::face_area(body, face_id).max(0.0);
        let bmin = arr(bb.min);
        let bmax = arr(bb.max);
        let sense = face_sense(body, face_id);
        let sig = match &face.surface {
            Surface::Plane(p) => {
                let n = if face.reversed { -p.frame.z } else { p.frame.z }
                    .unit()
                    .unwrap_or(p.frame.z);
                let offset = clean_zero(p.frame.origin.dot(n));
                let na = arr(n).map(clean_zero);
                FaceSig {
                    kind: "plane",
                    normal_or_axis: na,
                    origin: [0.; 3],
                    primary: offset,
                    secondary: 0.,
                    sense: None,
                    area,
                    bbox_min: bmin,
                    bbox_max: bmax,
                    summary: format!(
                        "plane n=[{:.3},{:.3},{:.3}] offset={offset:.3} area={area:.2}",
                        na[0], na[1], na[2]
                    ),
                }
            }
            Surface::Cylinder(c) => {
                let axis = canonical_axis(c.frame.z);
                let (t0, t1) = measure::face_extent(body, face_id, axis);
                let base = c.frame.origin - axis * c.frame.origin.dot(axis);
                let mid = base + axis * (0.5 * (t0 + t1));
                FaceSig {
                    kind: "cylinder",
                    normal_or_axis: arr(axis),
                    origin: arr(mid),
                    primary: c.radius,
                    secondary: t1 - t0,
                    sense: Some(sense),
                    area,
                    bbox_min: bmin,
                    bbox_max: bmax,
                    summary: format!(
                        "cylinder {sense} r={:.3} center=[{:.2},{:.2},{:.2}] span=[{:.2},{:.2}]",
                        c.radius, mid.x, mid.y, mid.z, t0, t1
                    ),
                }
            }
            Surface::Cone(c) => {
                let raw_z = c.frame.z.unit().unwrap_or(c.frame.z);
                // Direct the cone axis along the widening (flare) direction so oppositely
                // tapered frusta never match each other.
                let flare_axis = if c.half_angle < 0.0 { -raw_z } else { raw_z };
                let (t0, t1) = measure::face_extent(body, face_id, flare_axis);
                let mid_t = 0.5 * (t0 + t1);
                let base = c.frame.origin - flare_axis * c.frame.origin.dot(flare_axis);
                let mid = base + flare_axis * mid_t;
                let dz_along_raw = (mid - c.frame.origin).dot(raw_z);
                let mid_r = (c.radius + dz_along_raw * c.half_angle.tan()).abs();
                FaceSig {
                    kind: "cone",
                    normal_or_axis: arr(flare_axis),
                    origin: arr(mid),
                    primary: mid_r,
                    secondary: c.half_angle.abs(),
                    sense: Some(sense),
                    area,
                    bbox_min: bmin,
                    bbox_max: bmax,
                    summary: format!(
                        "cone {sense} r={mid_r:.3} half_angle={:.2}deg span=[{:.2},{:.2}]",
                        c.half_angle.abs().to_degrees(),
                        t0,
                        t1
                    ),
                }
            }
            Surface::Torus(t) => {
                let axis = canonical_axis(t.frame.z);
                FaceSig {
                    kind: "torus",
                    normal_or_axis: arr(axis),
                    origin: arr(t.frame.origin),
                    primary: t.major,
                    secondary: t.minor,
                    sense: Some(sense),
                    area,
                    bbox_min: bmin,
                    bbox_max: bmax,
                    summary: format!(
                        "torus {sense} R={:.3} r={:.3} center=[{:.2},{:.2},{:.2}]",
                        t.major, t.minor, t.frame.origin.x, t.frame.origin.y, t.frame.origin.z
                    ),
                }
            }
            Surface::Sphere(s) => FaceSig {
                kind: "sphere",
                normal_or_axis: [0.; 3],
                origin: arr(s.frame.origin),
                primary: s.radius,
                secondary: 0.,
                sense: Some(sense),
                area,
                bbox_min: bmin,
                bbox_max: bmax,
                summary: format!(
                    "sphere {sense} r={:.3} center=[{:.2},{:.2},{:.2}]",
                    s.radius, s.frame.origin.x, s.frame.origin.y, s.frame.origin.z
                ),
            },
            _ => {
                let c = measure::face_centroid(body, face_id);
                FaceSig {
                    kind: face.surface.kind(),
                    normal_or_axis: [0.; 3],
                    origin: arr(c),
                    primary: 0.,
                    secondary: 0.,
                    sense: Some(sense),
                    area,
                    bbox_min: bmin,
                    bbox_max: bmax,
                    summary: format!(
                        "{} {sense} area={area:.2} center=[{:.2},{:.2},{:.2}]",
                        face.surface.kind(),
                        c.x,
                        c.y,
                        c.z
                    ),
                }
            }
        };
        out.push(sig);
    }
    out
}

/// Borrowed reference to any loaded/compiled solid for geometric diffing.
pub enum SolidRef<'a> {
    Part(&'a crate::Compiled),
    Assembly(&'a crate::Assembly),
    Step(&'a LoadedStep),
}

impl<'a> SolidRef<'a> {
    pub(crate) fn brep(&self) -> &'a Brep {
        match self {
            Self::Part(c) => c.solid(),
            Self::Assembly(a) => a.solid(),
            Self::Step(s) => s.solid(),
        }
    }
}

/// Render a visual geometric diff PNG comparing baseline `a` against candidate `b`.
pub fn render_diff_report(
    a: SolidRef<'_>,
    b: SolidRef<'_>,
    options: &RenderOptions,
) -> Result<RenderOutput> {
    crate::render::render_diff_report(a.brep(), b.brep(), options)
}

/// Compute a geometric and analytic-surface diff between two solids.
pub fn diff_solids(a: SolidRef<'_>, b: SolidRef<'_>) -> Result<DiffReport> {
    diff_breps(a.brep(), b.brep())
}

pub(crate) fn diff_breps(a: &Brep, b: &Brep) -> Result<DiffReport> {
    let ma = brep_measurements(a)?;
    let mb = brep_measurements(b)?;
    let delta_volume_mm3 = clean_zero(mb.volume - ma.volume);
    let delta_bbox_min_mm = std::array::from_fn(|k| clean_zero(mb.bbox_min[k] - ma.bbox_min[k]));
    let delta_bbox_max_mm = std::array::from_fn(|k| clean_zero(mb.bbox_max[k] - ma.bbox_max[k]));
    let delta_faces = b.face_count() as isize - a.face_count() as isize;
    let delta_solids = mb.solids as isize - ma.solids as isize;

    let sigs_a = face_signatures(a);
    let sigs_b = face_signatures(b);
    let mut matched_b = vec![false; sigs_b.len()];
    let mut removed = Vec::new();
    for fa in sigs_a {
        if let Some(j) = sigs_b
            .iter()
            .enumerate()
            .position(|(j, fb)| !matched_b[j] && fa.matches(fb))
        {
            matched_b[j] = true;
        } else {
            removed.push(fa.into_change());
        }
    }
    let mut added = Vec::new();
    for (j, fb) in sigs_b.into_iter().enumerate() {
        if !matched_b[j] {
            added.push(fb.into_change());
        }
    }

    let mut region: Option<([f64; 3], [f64; 3])> = None;
    for ch in removed.iter().chain(added.iter()) {
        region = Some(match region {
            Some(r) => union_bbox(r, (ch.bbox_min_mm, ch.bbox_max_mm)),
            None => (ch.bbox_min_mm, ch.bbox_max_mm),
        });
    }
    let unchanged = delta_volume_mm3.abs() <= 1e-4
        && delta_faces == 0
        && delta_solids == 0
        && delta_bbox_min_mm.iter().all(|d| d.abs() <= 1e-4)
        && delta_bbox_max_mm.iter().all(|d| d.abs() <= 1e-4)
        && added.is_empty()
        && removed.is_empty();

    Ok(DiffReport {
        delta_volume_mm3,
        delta_bbox_min_mm,
        delta_bbox_max_mm,
        delta_faces,
        delta_solids,
        unchanged,
        changed_region_bbox_mm: region.map(|(lo, hi)| [lo, hi]),
        added_surfaces: added,
        removed_surfaces: removed,
    })
}

/// Helper to build a `Compiled` from a `Model` in tests or callers that only have `Model`.
#[allow(dead_code)]
pub(crate) fn inspect_model(model: &Model, options: &InspectOptions) -> Result<InspectReport> {
    let solid = crate::step::build(model)?;
    Ok(inspect_brep(&solid, options))
}

#[cfg(test)]
mod tests {
    use super::{InspectOptions, SolidRef, diff_solids, load_step};
    use crate::{compile, parse};
    use std::collections::BTreeMap;

    #[test]
    fn inspect_classifies_planes_cylinders_cones_tori_and_spatial_filter() {
        let src = r#"partdown 2
part "Fixture" {
  sketch s0 on xy { r = rect(30, 20) }
  base = extrude(s0, 10)
  sketch s1 on base.top { b = circle(d: 8, center: [8, 0]) }
  boss = extrude(s1, 6)
  bore = hole(base.top, at: [-8, 0], d: 6, countersink_d: 10)
  r1 = fillet(edges(boss.top), 1)
}"#;
        let compiled = compile(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
        let report = compiled.inspect(&InspectOptions::default());

        assert!(report.counts.planes >= 6);
        assert!(report.counts.cylinders >= 2);
        assert!(report.counts.cones >= 1);
        assert!(report.counts.tori >= 1);

        let cyls = report.cylinders.as_ref().unwrap();
        // Boss cylinder (r=4) is convex; hole cylinder (r=3) is concave.
        let boss_cyl = cyls
            .iter()
            .find(|c| (c.radius_mm - 4.0).abs() < 1e-4)
            .expect("boss cylinder");
        assert_eq!(boss_cyl.sense, "convex");
        assert!((boss_cyl.center_mm[0] - 8.0).abs() < 1e-4);

        let hole_cyl = cyls
            .iter()
            .find(|c| (c.radius_mm - 3.0).abs() < 1e-4)
            .expect("hole cylinder");
        assert_eq!(hole_cyl.sense, "concave");
        assert!((hole_cyl.center_mm[0] + 8.0).abs() < 1e-4);

        // Countersink cone is concave.
        let cones = report.cones.as_ref().unwrap();
        assert!(cones.iter().any(|c| c.sense == "concave"));

        // Top boss fillet torus has minor radius 1.0 and is convex.
        let tori = report.tori.as_ref().unwrap();
        assert!(
            tori.iter()
                .any(|t| (t.minor_radius_mm - 1.0).abs() < 1e-4 && t.sense == "convex")
        );

        // Spatial filter near the boss excludes the bore at x=-8.
        let near_boss = compiled.inspect(&InspectOptions {
            cylinders: true,
            near: Some(([8., 0., 13.], 5.)),
            ..Default::default()
        });
        assert!(near_boss.planes.is_none());
        let near_cyls = near_boss.cylinders.as_ref().unwrap();
        assert!(near_cyls.iter().any(|c| (c.radius_mm - 4.0).abs() < 1e-4));
        assert!(!near_cyls.iter().any(|c| (c.radius_mm - 3.0).abs() < 1e-4));
    }

    #[test]
    fn direct_step_load_and_diff_detect_noop_and_changes() {
        let base_src = r#"partdown 2
part "Base" {
  sketch s0 on xy { r = rect(20, 20) }
  block = extrude(s0, 10)
}"#;
        let drilled_src = r#"partdown 2
part "Drilled" {
  sketch s0 on xy { r = rect(20, 20) }
  block = extrude(s0, 10)
  sketch s1 on block.top { c = circle(d: 6) }
  bore = cut(s1)
}"#;
        let a = compile(&parse(base_src).unwrap(), &BTreeMap::new()).unwrap();
        let b = compile(&parse(drilled_src).unwrap(), &BTreeMap::new()).unwrap();

        let step_a = a.export_step().unwrap();
        let loaded_a = load_step(step_a.as_bytes(), "base.step").unwrap();
        assert_eq!(loaded_a.faces(), 6);
        assert!((loaded_a.measurements().volume - 4000.).abs() < 1e-5);

        // Diff against identical STEP is unchanged.
        let same = diff_solids(SolidRef::Part(&a), SolidRef::Step(&loaded_a)).unwrap();
        assert!(same.unchanged);
        assert!(same.changed_region_bbox_mm.is_none());
        assert!(same.added_surfaces.is_empty());
        assert!(same.removed_surfaces.is_empty());

        // Diff against drilled part detects removed volume and added concave cylinder.
        let changed = diff_solids(SolidRef::Step(&loaded_a), SolidRef::Part(&b)).unwrap();
        assert!(!changed.unchanged);
        let expected_dv = -std::f64::consts::PI * 9. * 10.;
        assert!((changed.delta_volume_mm3 - expected_dv).abs() < 1e-4);
        assert_eq!(changed.delta_faces, 1);
        assert!(changed.changed_region_bbox_mm.is_some());
        assert!(
            changed
                .added_surfaces
                .iter()
                .any(|s| s.kind == "cylinder" && s.sense == Some("concave"))
        );

        // Inverted analytic cones (oppositely tapered revolved frusta with same bbox/volume/area)
        // must NOT match as unchanged.
        let cone_up = compile(
            &parse(
                r#"partdown 2
part "ConeUp" {
  sketch s0 on xy { p = polygon([[0, 0], [5, 0], [10, 10], [0, 10]]) }
  body = revolve(s0, axis: y)
}"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        let cone_down = compile(
            &parse(
                r#"partdown 2
part "ConeDown" {
  sketch s0 on xy { p = polygon([[0, 0], [10, 0], [5, 10], [0, 10]]) }
  body = revolve(s0, axis: y)
}"#,
            )
            .unwrap(),
            &BTreeMap::new(),
        )
        .unwrap();
        let cone_diff = diff_solids(SolidRef::Part(&cone_up), SolidRef::Part(&cone_down)).unwrap();
        assert!(!cone_diff.unchanged);
        assert!(cone_diff.added_surfaces.iter().any(|s| s.kind == "cone"));

        // Non-finite near filter matches 0 faces cleanly rather than matching all faces.
        let nan_near = a.inspect(&InspectOptions {
            near: Some(([f64::NAN, 0., 0.], 10.)),
            ..Default::default()
        });
        assert_eq!(nan_near.matched_faces, 0);
    }
}
