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

pub(crate) fn brep_measurements(solid: &Brep) -> Result<crate::ir::Measurements> {
    let bb = measure::bbox(solid);
    let bmin = arr(bb.min);
    let bmax = arr(bb.max);
    if !bmin.iter().all(|v| v.is_finite()) || !bmax.iter().all(|v| v.is_finite()) {
        return Err(Error::model("invalid or non-closed B-rep geometry"));
    }
    let solids = crate::audit::outer_solid_count(solid);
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
    import_needs_gap_audit: bool,
    solid: Brep,
    bodies: Vec<step::Body>,
    face_colours: Vec<(springrep::topo::FaceId, [f64; 3])>,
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
    let import = step::read_with(bytes, name, &step::ReadOptions::default().preserve(true))
        .map_err(|e| Error::io(e.to_string()))?;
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
    warnings.extend(crate::step::format_refitted_edge_warnings(
        None,
        &import.refitted_edges,
    ));
    if import.refitted_edges.is_empty() && !import.healed.is_empty() {
        warnings.push(format!(
            "STEP import healed {} entity/entities",
            import.healed.len()
        ));
    }
    let import_needs_gap_audit = crate::heal::import_needs_gap_audit(&import);
    Ok(LoadedStep {
        name: name.to_owned(),
        measurements,
        faces,
        warnings,
        rejected: import.rejected,
        import_needs_gap_audit,
        solid: import.brep,
        bodies: import.bodies,
        face_colours: import.face_colours,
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
        crate::render::tessellate_step_with_fallback(&self.solid, &self.bodies, &self.face_colours)
    }

    /// Export binary STL at default watertight tessellation quality.
    pub fn export_stl(&self) -> Result<crate::StlExport> {
        crate::stl::export_brep_stl(&self.solid, &self.name, &crate::StlOptions::default())
    }

    /// Export binary or ASCII STL with custom tessellation options.
    pub fn export_stl_with(&self, options: &crate::StlOptions) -> Result<crate::StlExport> {
        crate::stl::export_brep_stl(&self.solid, &self.name, options)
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
        crate::render::render_step_with(&self.solid, &self.bodies, &self.face_colours, options)
    }

    pub fn render_png_report(&self, options: &RenderOptions) -> Result<RenderOutput> {
        crate::render::render_step_report(&self.solid, &self.bodies, &self.face_colours, options)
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

    /// Run an exact, read-only point-to-edge / point-to-face distance query
    /// over the loaded STEP solid without authoring snap or extension tolerances (#274).
    pub fn exact_distance(
        &self,
        point: [f64; 3],
        radius_mm: f64,
        kind: crate::DistanceKind,
    ) -> crate::DistanceQueryReport {
        crate::distance::query_exact_distance(&self.solid, point, radius_mm, kind)
    }

    /// Returns `true` when the loaded STEP file represents a multi-component / multi-product
    /// assembly (either carrying NAUO occurrence instance paths or multiple distinctly named products).
    pub fn is_assembly(&self) -> bool {
        if self.bodies.is_empty() {
            return false;
        }
        if self.bodies.iter().any(|b| !b.instance.is_empty()) {
            return true;
        }
        if self.bodies.len() > 1 {
            let distinct_names: std::collections::BTreeSet<&str> = self
                .bodies
                .iter()
                .filter_map(|b| b.name.as_deref().map(str::trim).filter(|s| !s.is_empty()))
                .collect();
            if distinct_names.len() > 1 {
                return true;
            }
        }
        false
    }

    fn solid_names(&self) -> Vec<Option<String>> {
        let mut by_solid: std::collections::BTreeMap<springrep::topo::SolidId, Option<String>> =
            std::collections::BTreeMap::new();
        for body in &self.bodies {
            let inst_parts: Vec<&str> = body
                .instance
                .iter()
                .map(|s| s.trim())
                .filter(|s| !s.is_empty())
                .collect();
            let formatted = if !inst_parts.is_empty() {
                Some(inst_parts.join("."))
            } else {
                body.name
                    .as_deref()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(str::to_owned)
            };
            by_solid.insert(body.solid, formatted);
        }
        let mut out = Vec::new();
        for sid in self.solid.solid_ids() {
            let base = by_solid.get(&sid).cloned().flatten();
            let solid = self.solid.solid(sid);
            let n_outer = solid.outer.min(solid.shells.len());
            if n_outer == 1 {
                out.push(base);
            } else if n_outer > 1 {
                for k in 0..n_outer {
                    out.push(base.as_ref().map(|n| format!("{n}[{k}]")));
                }
            }
        }
        out
    }

    /// Compute exact Euler-Poincaré topology (`genus`, `voids`, `shells`, `per_solid`).
    pub fn topology(&self) -> crate::TopologySummary {
        let names = self.solid_names();
        crate::audit::topology_of_named(&self.solid, Some(&names))
    }

    /// Audit the loaded STEP solid for validity, thin walls, suspect fillets,
    /// sliver faces, and mesh/edge gaps.
    pub fn audit(&self, options: &crate::AuditOptions) -> crate::AuditReport {
        let names = self.solid_names();
        let ctx = crate::audit::AuditContext {
            solid_names: Some(&names),
            fit_exempt_pairs: None,
        };
        let mut rep = crate::audit::audit_brep_with_context(
            &self.solid,
            None,
            Some(&self.raw_step),
            || None,
            self.import_needs_gap_audit,
            &ctx,
            options,
        );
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

/// Parse a surface curvature sense filter (`"concave"` or `"convex"`).
pub fn parse_surface_sense(raw: &str) -> std::result::Result<&'static str, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "concave" => Ok("concave"),
        "convex" => Ok("convex"),
        other => Err(format!(
            "expected 'concave' or 'convex' for sense filter (concave = internal bore/fillet, convex = external boss/round), got '{other}'"
        )),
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
    pub edges: bool,
    /// Optional spatial sphere filter `(center_mm, radius_mm)`.
    pub near: Option<([f64; 3], f64)>,
    /// Optional minimum radius filter in mm for cylinders, cones, and tori (minor radius).
    pub min_radius_mm: Option<f64>,
    /// Optional minimum surface area filter in mm^2 for grouped planes and analytic faces.
    pub min_area_mm2: Option<f64>,
    /// Optional curvature sense filter (`"concave"` or `"convex"`) for curved analytic faces.
    pub sense: Option<&'static str>,
}

impl InspectOptions {
    pub fn include_all(&self) -> bool {
        !self.planes
            && !self.cylinders
            && !self.cones
            && !self.tori
            && !self.stacks
            && !self.blends
            && !self.cavities
            && !self.edges
    }

    pub fn wants_planes(&self) -> bool {
        self.planes || (self.include_all() && self.min_radius_mm.is_none() && self.sense.is_none())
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
        self.stacks || (self.include_all() && self.min_area_mm2.is_none())
    }

    pub fn wants_blends(&self) -> bool {
        self.blends || (self.include_all() && self.min_area_mm2.is_none())
    }

    pub fn wants_cavities(&self) -> bool {
        self.cavities
            || (self.include_all()
                && self.min_radius_mm.is_none()
                && self.min_area_mm2.is_none()
                && self.sense.is_none())
    }

    pub fn wants_edges(&self) -> bool {
        self.edges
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
pub struct EdgeInfo {
    pub edge_id: usize,
    pub midpoint_mm: [f64; 3],
    pub start_mm: [f64; 3],
    pub end_mm: [f64; 3],
    pub length_mm: f64,
    pub curve_kind: &'static str,
    pub radius_mm: Option<f64>,
    pub dihedral_deg: Option<f64>,
    pub sharp: bool,
    pub adjacent_face_ids: Vec<usize>,
    pub adjacent_normals: Vec<[f64; 3]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct InspectReport {
    pub total_faces: usize,
    pub matched_faces: usize,
    pub total_edges: usize,
    pub counts: SurfaceCounts,
    pub planes: Option<Vec<PlaneGroup>>,
    pub cylinders: Option<Vec<CylinderInfo>>,
    pub cones: Option<Vec<ConeInfo>>,
    pub tori: Option<Vec<TorusInfo>>,
    pub edges: Option<Vec<EdgeInfo>>,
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
    let mut cones: Vec<(f64, ConeInfo)> = Vec::new();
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
                if options.wants_cylinders()
                    && options.min_radius_mm.is_none_or(|r| c.radius >= r - 1e-9)
                    && options.min_area_mm2.is_none_or(|a| area_mm2 >= a - 1e-9)
                    && options.sense.is_none_or(|s| sense == s)
                {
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
                    let t_orig = c.frame.origin.dot(axis_v);
                    let tan_a = c.half_angle.tan();
                    let max_r = if t0.is_finite()
                        && t1.is_finite()
                        && t_orig.is_finite()
                        && tan_a.is_finite()
                    {
                        let r0 = (c.radius + (t0 - t_orig) * tan_a).abs();
                        let r1 = (c.radius + (t1 - t_orig) * tan_a).abs();
                        r0.max(r1)
                    } else {
                        c.radius
                    };
                    if options.min_radius_mm.is_none_or(|r| max_r >= r - 1e-9)
                        && options.min_area_mm2.is_none_or(|a| area_mm2 >= a - 1e-9)
                        && options.sense.is_none_or(|s| sense == s)
                    {
                        cones.push((
                            max_r,
                            ConeInfo {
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
                            },
                        ));
                    }
                }
            }
            Surface::Torus(t) => {
                counts.tori += 1;
                if options.wants_tori()
                    && options.min_radius_mm.is_none_or(|r| t.minor >= r - 1e-9)
                    && options.min_area_mm2.is_none_or(|a| area_mm2 >= a - 1e-9)
                    && options.sense.is_none_or(|s| sense == s)
                {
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

    if let Some(min_area) = options.min_area_mm2 {
        planes.retain(|g| g.total_area_mm2 >= min_area - 1e-9);
    }
    planes.sort_by(|a, b| {
        a.normal[2]
            .total_cmp(&b.normal[2])
            .then_with(|| a.normal[1].total_cmp(&b.normal[1]))
            .then_with(|| a.normal[0].total_cmp(&b.normal[0]))
            .then_with(|| a.offset_mm.total_cmp(&b.offset_mm))
    });
    // Sort cylinders, cones, and tori largest-first so functional bores/bosses are
    // never pushed past `--compact` truncation caps by small cosmetic fillets.
    cylinders.sort_by(|a, b| {
        b.radius_mm
            .total_cmp(&a.radius_mm)
            .then_with(|| b.area_mm2.total_cmp(&a.area_mm2))
            .then_with(|| a.center_mm[0].total_cmp(&b.center_mm[0]))
            .then_with(|| a.center_mm[1].total_cmp(&b.center_mm[1]))
            .then_with(|| a.center_mm[2].total_cmp(&b.center_mm[2]))
            .then_with(|| a.face_id.cmp(&b.face_id))
    });
    cones.sort_by(|(ra, a), (rb, b)| {
        rb.total_cmp(ra)
            .then_with(|| b.area_mm2.total_cmp(&a.area_mm2))
            .then_with(|| a.face_id.cmp(&b.face_id))
    });
    let cones: Vec<ConeInfo> = cones.into_iter().map(|(_, info)| info).collect();
    tori.sort_by(|a, b| {
        b.minor_radius_mm
            .total_cmp(&a.minor_radius_mm)
            .then_with(|| b.major_radius_mm.total_cmp(&a.major_radius_mm))
            .then_with(|| b.area_mm2.total_cmp(&a.area_mm2))
            .then_with(|| a.face_id.cmp(&b.face_id))
    });

    let mut analysis = crate::brep_analysis::analyze_brep(
        body,
        options.wants_stacks(),
        options.wants_blends(),
        options.wants_cavities(),
        options.near,
    );
    if options.min_radius_mm.is_some() || options.sense.is_some() {
        analysis.coaxial_stacks.retain(|stack| {
            stack.segments.iter().any(|seg| {
                let seg_r = 0.5 * seg.diameter_mm[0].max(seg.diameter_mm[1]);
                options.min_radius_mm.is_none_or(|r| seg_r >= r - 1e-9)
                    && options.sense.is_none_or(|s| seg.sense == s)
            })
        });
        analysis.blend_chains.retain(|chain| {
            options
                .min_radius_mm
                .is_none_or(|r| chain.radius_mm >= r - 1e-9)
                && options.sense.is_none_or(|s| chain.sense == s)
        });
    }
    let (total_edges, edges) = inspect_edges(body, options.wants_edges(), options.near);

    InspectReport {
        total_faces,
        matched_faces,
        total_edges,
        counts,
        planes: options.wants_planes().then_some(planes),
        cylinders: options.wants_cylinders().then_some(cylinders),
        cones: options.wants_cones().then_some(cones),
        tori: options.wants_tori().then_some(tori),
        edges,
        coaxial_stacks: options.wants_stacks().then_some(analysis.coaxial_stacks),
        blend_chains: options.wants_blends().then_some(analysis.blend_chains),
        cavity_pairings: options.wants_cavities().then_some(analysis.cavity_pairings),
    }
}

fn is_valid_edge_range(range: (f64, f64)) -> bool {
    range.0.is_finite() && range.1.is_finite()
}

fn curve_kind_and_radius(curve: &springrep::geom::Curve) -> (&'static str, Option<f64>) {
    use springrep::geom::Curve;
    match curve {
        Curve::Line(_) => ("line", None),
        Curve::Circle(c) => ("circle", Some(c.radius)),
        Curve::Ellipse(_) => ("ellipse", None),
        Curve::BSpline(_) => ("bspline", None),
        Curve::Nurbs(_) => ("nurbs", None),
        Curve::Intersection(_) => ("intersection", None),
    }
}

fn edge_arc_length(curve: &springrep::geom::Curve, range: (f64, f64)) -> f64 {
    use springrep::geom::Curve;
    if !is_valid_edge_range(range) {
        return 0.0;
    }
    let (a, b) = range;
    let len = match curve {
        Curve::Line(_) => curve.eval(a).dist(curve.eval(b)),
        Curve::Circle(c) => c.radius * (b - a).abs(),
        _ => {
            let spans = match curve {
                Curve::BSpline(s) => s.knots().len().saturating_sub(1),
                Curve::Nurbs(n) => n.knots().len().saturating_sub(1),
                Curve::Intersection(c) => c.approx.knots().len().saturating_sub(1),
                _ => 4,
            };
            let steps = spans.saturating_mul(8).clamp(32, 1024);
            let mut prev = curve.eval(a);
            let mut sum = 0.0;
            for i in 1..=steps {
                let u = a + (b - a) * (i as f64 / steps as f64);
                let cur = curve.eval(u);
                let d = prev.dist(cur);
                if d.is_finite() {
                    sum += d;
                }
                prev = cur;
            }
            sum
        }
    };
    if len.is_finite() {
        clean_zero(len)
    } else {
        0.0
    }
}

fn outward_face_normal_at(body: &Brep, face_id: springrep::topo::FaceId, pt: Vec3) -> Option<Vec3> {
    let face = body.face(face_id);
    let n = match &face.surface {
        Surface::Plane(p) => {
            if face.reversed {
                -p.frame.z
            } else {
                p.frame.z
            }
        }
        Surface::Revolution(_) => {
            let (lo, hi) = measure::face_uv_bounds(body, face_id);
            let uv = if lo.x.is_finite() && hi.x.is_finite() && lo.y.is_finite() && hi.y.is_finite()
            {
                face.surface.project_near(
                    pt,
                    springrep::math::Vec2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y)),
                )
            } else {
                face.surface.project(pt)
            };
            let raw = face.surface.normal(uv.x, uv.y);
            if face.reversed { -raw } else { raw }
        }
        s => {
            let uv = s.project(pt);
            let raw = s.normal(uv.x, uv.y);
            if face.reversed { -raw } else { raw }
        }
    };
    let u = n.unit()?;
    if u.x.is_finite() && u.y.is_finite() && u.z.is_finite() {
        Some(u)
    } else {
        None
    }
}

fn vec3_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn describe_edge(
    body: &Brep,
    face_index: &std::collections::BTreeMap<springrep::topo::FaceId, usize>,
    edge_idx: usize,
    edge_id: springrep::topo::EdgeId,
) -> Option<EdgeInfo> {
    let edge = body.edge(edge_id);
    if edge.is_degenerate() || !is_valid_edge_range(edge.range) {
        return None;
    }
    let curve = edge.curve.as_ref()?;
    let uses = body.edge_uses(edge_id);
    let mut adj = std::collections::BTreeMap::new();
    for &co in uses {
        let fid = body.coedge_face(co);
        if let Some(&fidx) = face_index.get(&fid) {
            adj.insert(fidx, fid);
        }
    }
    // Skip internal UV seam edges where both coedges belong to the same face.
    if uses.len() >= 2 && adj.len() <= 1 {
        return None;
    }
    let (a, b_end) = edge.range;
    let start = curve.eval(a);
    let end = curve.eval(b_end);
    let mid = curve.eval(0.5 * (a + b_end));
    if !vec3_finite(start) || !vec3_finite(end) || !vec3_finite(mid) {
        return None;
    }
    let (curve_kind, radius_mm) = curve_kind_and_radius(curve);
    let length_mm = edge_arc_length(curve, edge.range);
    let mut adjacent_face_ids = Vec::with_capacity(adj.len());
    let mut adjacent_normals = Vec::with_capacity(adj.len());
    let mut unit_normals = Vec::with_capacity(adj.len());
    let mut all_normals_valid = true;
    for (fidx, fid) in adj {
        adjacent_face_ids.push(fidx);
        if let Some(n) = outward_face_normal_at(body, fid, mid) {
            unit_normals.push(n);
            adjacent_normals.push(arr(n).map(clean_zero));
        } else {
            all_normals_valid = false;
        }
    }
    if !all_normals_valid {
        adjacent_normals.clear();
    }
    let dihedral_deg = if unit_normals.len() >= 2 {
        let mut max_angle = 0.0_f64;
        for i in 0..unit_normals.len() {
            for j in (i + 1)..unit_normals.len() {
                let ang = unit_normals[i]
                    .dot(unit_normals[j])
                    .clamp(-1.0, 1.0)
                    .acos()
                    .to_degrees();
                if ang.is_finite() {
                    max_angle = max_angle.max(ang);
                }
            }
        }
        Some(clean_zero(max_angle))
    } else {
        None
    };
    let sharp = adjacent_face_ids.len() != 2 || dihedral_deg.is_none_or(|d| d > 1.0);
    Some(EdgeInfo {
        edge_id: edge_idx,
        midpoint_mm: arr(mid).map(clean_zero),
        start_mm: arr(start).map(clean_zero),
        end_mm: arr(end).map(clean_zero),
        length_mm,
        curve_kind,
        radius_mm,
        dihedral_deg,
        sharp,
        adjacent_face_ids,
        adjacent_normals,
    })
}

fn inspect_edges(
    body: &Brep,
    collect: bool,
    near: Option<([f64; 3], f64)>,
) -> (usize, Option<Vec<EdgeInfo>>) {
    let face_index: std::collections::BTreeMap<_, _> = body
        .face_ids()
        .enumerate()
        .map(|(i, fid)| (fid, i))
        .collect();
    let mut total_edges = 0usize;
    let mut entries: Vec<(f64, EdgeInfo)> = Vec::new();
    for (edge_idx, edge_id) in body.edge_ids().enumerate() {
        let edge = body.edge(edge_id);
        if edge.is_degenerate() || !is_valid_edge_range(edge.range) {
            continue;
        }
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        let uses = body.edge_uses(edge_id);
        let mut adj_count = 0usize;
        let mut first_face = None;
        for &co in uses {
            let fid = body.coedge_face(co);
            if face_index.contains_key(&fid) {
                match first_face {
                    None => {
                        first_face = Some(fid);
                        adj_count = 1;
                    }
                    Some(prev) if prev != fid => {
                        adj_count = 2;
                        break;
                    }
                    _ => {}
                }
            }
        }
        if uses.len() >= 2 && adj_count <= 1 {
            continue;
        }
        let (a, b_end) = edge.range;
        if !vec3_finite(curve.eval(a))
            || !vec3_finite(curve.eval(b_end))
            || !vec3_finite(curve.eval(0.5 * (a + b_end)))
        {
            continue;
        }
        total_edges += 1;
        if !collect {
            continue;
        }
        let dist = if let Some((pt, radius)) = near {
            if !pt.iter().all(|v| v.is_finite()) || !radius.is_finite() || radius < 0.0 {
                continue;
            }
            let p = vec3(pt);
            let t = curve.project(p, a.min(b_end), a.max(b_end));
            let d = curve.eval(t).dist(p);
            if !d.is_finite() || d > radius + 1e-9 {
                continue;
            }
            d
        } else {
            0.0
        };
        if let Some(info) = describe_edge(body, &face_index, edge_idx, edge_id) {
            entries.push((dist, info));
        }
    }
    if !collect {
        return (total_edges, None);
    }
    if near.is_some() {
        entries.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.edge_id.cmp(&b.1.edge_id))
        });
    } else {
        entries.sort_by_key(|(_, info)| info.edge_id);
    }
    (
        total_edges,
        Some(entries.into_iter().map(|(_, info)| info).collect()),
    )
}

pub(crate) fn nearest_edges(
    body: &Brep,
    point: [f64; 3],
    limit: usize,
) -> Vec<crate::SelectorCandidate> {
    if limit == 0 || !point.iter().all(|v| v.is_finite()) {
        return Vec::new();
    }
    let p = vec3(point);
    let face_index: std::collections::BTreeMap<_, _> = body
        .face_ids()
        .enumerate()
        .map(|(i, fid)| (fid, i))
        .collect();
    let mut manifold: Vec<(f64, crate::NearestEdge)> = Vec::new();
    let mut fallback: Vec<(f64, crate::NearestEdge)> = Vec::new();
    for (edge_idx, edge_id) in body.edge_ids().enumerate() {
        let Some(info) = describe_edge(body, &face_index, edge_idx, edge_id) else {
            continue;
        };
        let edge = body.edge(edge_id);
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        let (a, b_end) = edge.range;
        let t = curve.project(p, a.min(b_end), a.max(b_end));
        let d = curve.eval(t).dist(p);
        if !d.is_finite() {
            continue;
        }
        let is_selectable = body.edge_uses(edge_id).len() == 2 && info.adjacent_face_ids.len() == 2;
        let cand = crate::NearestEdge {
            edge_id: info.edge_id,
            distance_mm: clean_zero(d),
            midpoint_mm: info.midpoint_mm,
            start_mm: info.start_mm,
            end_mm: info.end_mm,
            length_mm: info.length_mm,
            curve_kind: info.curve_kind,
            radius_mm: info.radius_mm,
            dihedral_deg: info.dihedral_deg,
            sharp: info.sharp,
            adjacent_face_ids: info.adjacent_face_ids,
        };
        if is_selectable {
            manifold.push((d, cand));
        } else {
            fallback.push((d, cand));
        }
    }
    let mut ranked = if manifold.is_empty() {
        fallback
    } else {
        manifold
    };
    ranked.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.edge_id.cmp(&b.1.edge_id))
    });
    ranked
        .into_iter()
        .take(limit)
        .map(|(_, e)| crate::SelectorCandidate::Edge(e))
        .collect()
}

pub(crate) fn min_face_loop_edge_dist(
    body: &Brep,
    face_id: springrep::topo::FaceId,
    pt: Vec3,
) -> f64 {
    let mut best = f64::INFINITY;
    for &lp in &body.face(face_id).loops {
        for &co in &body.lp(lp).coedges {
            let eid = body.coedge(co).edge;
            let edge = body.edge(eid);
            if edge.is_degenerate() || !is_valid_edge_range(edge.range) {
                continue;
            }
            let Some(curve) = edge.curve.as_ref() else {
                continue;
            };
            let (a, b_end) = edge.range;
            let t = curve.project(pt, a.min(b_end), a.max(b_end));
            let ep = curve.eval(t);
            if vec3_finite(ep) {
                let d = ep.dist(pt);
                if d.is_finite() {
                    best = best.min(d);
                }
            }
        }
    }
    best
}

pub(crate) fn nearest_faces(
    body: &Brep,
    point: [f64; 3],
    feature_filter: Option<&str>,
    limit: usize,
) -> Vec<crate::SelectorCandidate> {
    if limit == 0 || !point.iter().all(|v| v.is_finite()) {
        return Vec::new();
    }
    let p = vec3(point);
    let all_faces: Vec<(usize, springrep::topo::FaceId)> = body.face_ids().enumerate().collect();
    let filtered: Vec<(usize, springrep::topo::FaceId)> = match feature_filter {
        Some(feat) => {
            let matching: Vec<_> = all_faces
                .iter()
                .copied()
                .filter(|&(_, fid)| body.face(fid).names.iter().any(|n| n.feature == feat))
                .collect();
            if matching.is_empty() {
                all_faces
            } else {
                matching
            }
        }
        None => all_faces,
    };

    // Rank by fast AABB lower bound first so large B-reps prune distant faces in O(F log F)
    // instead of running O(F^2) trimmed-face queries across the entire model.
    let mut candidates: Vec<(f64, usize, springrep::topo::FaceId)> = filtered
        .into_iter()
        .map(|(idx, fid)| {
            let bb = measure::face_bbox(body, fid);
            let lb = aabb_distance_to_point(&bb, p);
            (if lb.is_finite() { lb } else { f64::INFINITY }, idx, fid)
        })
        .collect();
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

    // (distance_mm, face_idx, face_id, sample_point)
    let mut ranked: Vec<(f64, usize, springrep::topo::FaceId, Vec3)> = Vec::new();
    for (aabb_lb, face_idx, face_id) in candidates {
        if ranked.len() >= limit && aabb_lb > ranked[limit - 1].0 + 1e-9 {
            break;
        }
        let face = body.face(face_id);
        let mut best_dist = f64::INFINITY;
        let mut interior_hit: Option<Vec3> = None;

        // 1. Exact orthogonal projection onto the face if it lands strictly inside the trimmed face.
        let uv = face.surface.project(p);
        let q = face.surface.eval(uv.x, uv.y);
        if vec3_finite(q)
            && matches!(
                measure::face_at(body, q),
                Some((hit, gap)) if hit == face_id && gap <= springrep::tol::LINEAR
            )
        {
            let d = q.dist(p);
            if d.is_finite() {
                best_dist = best_dist.min(d);
                if min_face_loop_edge_dist(body, face_id, q) > springrep::tol::LINEAR {
                    interior_hit = Some(q);
                }
            }
        }

        // 2. Closest point along the face's own boundary loops.
        let loop_dist = min_face_loop_edge_dist(body, face_id, p);
        if loop_dist.is_finite() {
            best_dist = best_dist.min(loop_dist);
        }

        // 3. Pick a verified strictly interior witness sample so callers can safely reuse it.
        let samples = measure::face_samples(body, face_id, 5);
        let mut best_verified_sample: Option<(f64, Vec3)> = None;
        let mut best_fallback_sample: Option<(f64, Vec3)> = None;
        for &(sp, _) in &samples {
            if !vec3_finite(sp) {
                continue;
            }
            let d = sp.dist(p);
            if !d.is_finite() {
                continue;
            }
            let on_face = matches!(
                measure::face_at(body, sp),
                Some((hit, gap)) if hit == face_id && gap <= springrep::tol::LINEAR
            );
            if on_face {
                best_dist = best_dist.min(d);
                if min_face_loop_edge_dist(body, face_id, sp) > springrep::tol::LINEAR {
                    if best_verified_sample.is_none_or(|(bd, _)| d < bd) {
                        best_verified_sample = Some((d, sp));
                    }
                    continue;
                }
            }
            if best_fallback_sample.is_none_or(|(bd, _)| d < bd) {
                best_fallback_sample = Some((d, sp));
            }
        }

        let sample_pt = if let Some(hit) = interior_hit {
            hit
        } else if let Some((_, sp)) = best_verified_sample {
            sp
        } else if let Some((_, sp)) = best_fallback_sample {
            sp
        } else {
            // Never update `best_dist` from an unverified centroid (which may lie in a hole).
            let c = measure::face_centroid(body, face_id);
            if vec3_finite(c) {
                c
            } else {
                continue;
            }
        };
        if !best_dist.is_finite() {
            continue;
        }
        ranked.push((best_dist, face_idx, face_id, sample_pt));
        ranked.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        if ranked.len() > limit {
            ranked.truncate(limit);
        }
    }

    // Compute normals, areas, and labels only for the final top-K winners.
    ranked
        .into_iter()
        .map(|(best_dist, face_idx, face_id, sample_pt)| {
            let face = body.face(face_id);
            let normal =
                outward_face_normal_at(body, face_id, sample_pt).map(|n| arr(n).map(clean_zero));
            let area_mm2 = measure::face_area(body, face_id).max(0.0);
            let mut labels: Vec<String> = face
                .names
                .iter()
                .map(|n| format!("{}.{}", n.feature, n.face))
                .collect();
            labels.sort();
            labels.dedup();
            crate::SelectorCandidate::Face(crate::NearestFace {
                face_id: face_idx,
                distance_mm: clean_zero(best_dist),
                sample_point_mm: arr(sample_pt).map(clean_zero),
                surface_kind: face.surface.kind(),
                normal,
                area_mm2: if area_mm2.is_finite() {
                    clean_zero(area_mm2)
                } else {
                    0.0
                },
                labels,
            })
        })
        .collect()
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
    Stl(&'a crate::LoadedStl),
}

impl<'a> SolidRef<'a> {
    pub(crate) fn brep(&self) -> &'a Brep {
        match self {
            Self::Part(c) => c.solid(),
            Self::Assembly(a) => a.solid(),
            Self::Step(s) => s.solid(),
            Self::Stl(s) => s.solid(),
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

        // Cylinders are sorted largest radius first (R4 boss ahead of R3 bore).
        let all_cyls = report.cylinders.as_ref().unwrap();
        assert!(
            all_cyls
                .windows(2)
                .all(|w| w[0].radius_mm >= w[1].radius_mm)
        );
        assert!((all_cyls[0].radius_mm - 4.0).abs() < 1e-4);

        // --min-radius / --sense / --min-area filters.
        let big_concave = compiled.inspect(&InspectOptions {
            cylinders: true,
            min_radius_mm: Some(2.5),
            sense: Some("concave"),
            ..Default::default()
        });
        let bc = big_concave.cylinders.as_ref().unwrap();
        assert_eq!(bc.len(), 1);
        assert!((bc[0].radius_mm - 3.0).abs() < 1e-4);
        assert_eq!(bc[0].sense, "concave");

        let large_planes = compiled.inspect(&InspectOptions {
            planes: true,
            min_area_mm2: Some(500.0),
            ..Default::default()
        });
        let lp = large_planes.planes.as_ref().unwrap();
        assert!(!lp.is_empty());
        assert!(lp.iter().all(|p| p.total_area_mm2 >= 500.0 - 1e-9));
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

    #[test]
    fn inspect_apex_origin_cone_frustum_and_default_section_filtering() {
        // Clean-room minimal AP214 STEP with two conical frustums:
        // - Solid 1: apex-origin CONICAL_SURFACE (radius = 0.0 at origin (0,0,0),
        //   semi_angle = atan(0.5) = 0.4636476090008061 rad), trimmed at z = 8 (r = 4) .. z = 16 (r = 8).
        // - Solid 2: smaller R1.5 chamfer cone at x = 30 (radius = 1.5 at z = 0,
        //   axis -Z, semi_angle = pi/4, trimmed at z = 0 (r = 1.5) .. z = 0.5 (r = 1.0)).
        let cones_step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('clean-room apex-origin cone frustum and R1.5 chamfer cone'),'2;1');
FILE_NAME('cones.step','2026-01-01T00:00:00',(''),(''),'','partup-test','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(0.,0.,8.));
#12=CARTESIAN_POINT('',(0.,0.,16.));
#13=DIRECTION('',(0.,0.,1.));
#14=DIRECTION('',(1.,0.,0.));
#15=DIRECTION('',(0.,0.,-1.));
#16=AXIS2_PLACEMENT_3D('',#10,#13,#14);
#17=AXIS2_PLACEMENT_3D('',#11,#13,#14);
#18=AXIS2_PLACEMENT_3D('',#12,#13,#14);
#19=AXIS2_PLACEMENT_3D('',#11,#15,#14);
#20=CARTESIAN_POINT('',(4.,0.,8.));
#21=CARTESIAN_POINT('',(8.,0.,16.));
#22=VERTEX_POINT('',#20);
#23=VERTEX_POINT('',#21);
#24=DIRECTION('',(0.4472135954999579,0.,0.8944271909999159));
#25=VECTOR('',#24,1.);
#26=LINE('',#20,#25);
#30=CONICAL_SURFACE('',#16,0.,0.4636476090008061);
#31=PLANE('',#19);
#32=PLANE('',#18);
#40=CIRCLE('',#17,4.);
#41=CIRCLE('',#18,8.);
#60=EDGE_CURVE('',#22,#22,#40,.T.);
#61=EDGE_CURVE('',#23,#23,#41,.T.);
#62=EDGE_CURVE('',#22,#23,#26,.T.);
#70=ORIENTED_EDGE('',*,*,#60,.T.);
#71=ORIENTED_EDGE('',*,*,#62,.T.);
#72=ORIENTED_EDGE('',*,*,#61,.F.);
#73=ORIENTED_EDGE('',*,*,#62,.F.);
#74=EDGE_LOOP('',(#70,#71,#72,#73));
#75=FACE_OUTER_BOUND('',#74,.T.);
#76=ADVANCED_FACE('apex_frustum',(#75),#30,.T.);
#80=ORIENTED_EDGE('',*,*,#60,.F.);
#81=EDGE_LOOP('',(#80));
#82=FACE_OUTER_BOUND('',#81,.T.);
#83=ADVANCED_FACE('apex_bot',(#82),#31,.T.);
#84=ORIENTED_EDGE('',*,*,#61,.T.);
#85=EDGE_LOOP('',(#84));
#86=FACE_OUTER_BOUND('',#85,.T.);
#87=ADVANCED_FACE('apex_top',(#86),#32,.T.);
#90=CLOSED_SHELL('',(#76,#83,#87));
#91=MANIFOLD_SOLID_BREP('apex_cone',#90);
#110=CARTESIAN_POINT('',(30.,0.,0.));
#111=CARTESIAN_POINT('',(30.,0.,0.5));
#116=AXIS2_PLACEMENT_3D('',#110,#15,#14);
#117=AXIS2_PLACEMENT_3D('',#110,#13,#14);
#118=AXIS2_PLACEMENT_3D('',#111,#13,#14);
#120=CARTESIAN_POINT('',(31.5,0.,0.));
#121=CARTESIAN_POINT('',(31.,0.,0.5));
#122=VERTEX_POINT('',#120);
#123=VERTEX_POINT('',#121);
#124=DIRECTION('',(-0.7071067811865475,0.,0.7071067811865475));
#125=VECTOR('',#124,1.);
#126=LINE('',#120,#125);
#130=CONICAL_SURFACE('',#116,1.5,0.7853981633974483);
#131=PLANE('',#116);
#132=PLANE('',#118);
#140=CIRCLE('',#117,1.5);
#141=CIRCLE('',#118,1.);
#160=EDGE_CURVE('',#122,#122,#140,.T.);
#161=EDGE_CURVE('',#123,#123,#141,.T.);
#162=EDGE_CURVE('',#122,#123,#126,.T.);
#170=ORIENTED_EDGE('',*,*,#160,.T.);
#171=ORIENTED_EDGE('',*,*,#162,.T.);
#172=ORIENTED_EDGE('',*,*,#161,.F.);
#173=ORIENTED_EDGE('',*,*,#162,.F.);
#174=EDGE_LOOP('',(#170,#171,#172,#173));
#175=FACE_OUTER_BOUND('',#174,.T.);
#176=ADVANCED_FACE('small_chamfer',(#175),#130,.T.);
#180=ORIENTED_EDGE('',*,*,#160,.F.);
#181=EDGE_LOOP('',(#180));
#182=FACE_OUTER_BOUND('',#181,.T.);
#183=ADVANCED_FACE('small_bot',(#182),#131,.T.);
#184=ORIENTED_EDGE('',*,*,#161,.T.);
#185=EDGE_LOOP('',(#184));
#186=FACE_OUTER_BOUND('',#185,.T.);
#187=ADVANCED_FACE('small_top',(#186),#132,.T.);
#190=CLOSED_SHELL('',(#176,#183,#187));
#191=MANIFOLD_SOLID_BREP('small_cone',#190);
#200=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#91,#191),#5);
ENDSEC;
END-ISO-10303-21;
"#;
        let loaded = load_step(cones_step.as_bytes(), "cones.step").unwrap();

        // Both cones appear; the apex-origin frustum (radius_mm = 0.0, trimmed max_r = 8.0)
        // must rank ahead of the R1.5 chamfer cone.
        let all = loaded.inspect(&InspectOptions {
            cones: true,
            ..Default::default()
        });
        let cone_list = all.cones.as_ref().unwrap();
        assert_eq!(cone_list.len(), 2);
        assert!(cone_list[0].radius_mm.abs() < 1e-6);
        assert!((cone_list[1].radius_mm - 1.5).abs() < 1e-4);

        // min_radius_mm = 3.0 keeps the apex-origin frustum (r = 4..8) and excludes R1.5.
        let filtered = loaded.inspect(&InspectOptions {
            cones: true,
            min_radius_mm: Some(3.0),
            ..Default::default()
        });
        let big_cones = filtered.cones.as_ref().unwrap();
        assert_eq!(big_cones.len(), 1);
        assert!(big_cones[0].radius_mm.abs() < 1e-6);

        // Default section selection omits planes & cavities when min_radius_mm/sense are active,
        // and omits stacks/blends/cavities when min_area_mm2 is active.
        let rad_opts = InspectOptions {
            min_radius_mm: Some(5.0),
            sense: Some("concave"),
            ..Default::default()
        };
        assert!(!rad_opts.wants_planes());
        assert!(!rad_opts.wants_cavities());
        assert!(rad_opts.wants_cylinders());
        assert!(rad_opts.wants_stacks());
        assert!(rad_opts.wants_blends());

        let area_opts = InspectOptions {
            min_area_mm2: Some(100.0),
            ..Default::default()
        };
        assert!(area_opts.wants_planes());
        assert!(area_opts.wants_cylinders());
        assert!(!area_opts.wants_stacks());
        assert!(!area_opts.wants_blends());
        assert!(!area_opts.wants_cavities());

        // Blend chains and coaxial stacks are filtered by min_radius_mm and sense.
        let part_src = r#"partdown 2
part "FilletedStep" {
  sketch s0 on xy { r = rect(40, 40) }
  body = extrude(s0, 14)
  f = fillet(edges(body.top), 1)
  step_small = hole(body.top, at: [-10, 0], d: 2, counterbore_d: 4, counterbore_depth: 2)
  step_big = hole(body.top, at: [8, 0], d: 10, counterbore_d: 14, counterbore_depth: 3)
}"#;
        let compiled = compile(&parse(part_src).unwrap(), &BTreeMap::new()).unwrap();
        let unfiltered = compiled.inspect(&InspectOptions::default());
        assert!(!unfiltered.blend_chains.as_ref().unwrap().is_empty());
        assert!(unfiltered.coaxial_stacks.as_ref().unwrap().len() >= 2);

        let filtered_default = compiled.inspect(&InspectOptions {
            min_radius_mm: Some(5.0),
            sense: Some("concave"),
            ..Default::default()
        });
        assert!(filtered_default.planes.is_none());
        assert!(filtered_default.cavity_pairings.is_none());
        assert!(
            filtered_default.blend_chains.as_ref().unwrap().is_empty(),
            "R1 convex fillet chains must be filtered out"
        );
        let stacks = filtered_default.coaxial_stacks.as_ref().unwrap();
        assert_eq!(
            stacks.len(),
            1,
            "only the large D10/D14 concave stepped bore should survive: {stacks:?}"
        );

        let err = super::parse_surface_sense("bogus").unwrap_err();
        assert!(err.contains("concave = internal bore/fillet, convex = external boss/round"));
    }
}
