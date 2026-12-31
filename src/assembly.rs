//! Static poses, multi-pose activation, and kinematic sweeps. A joint maps a child
//! attachment frame onto an already positioned parent frame. Solids are never fused
//! at a joint.
mod coordinate;
mod mech_audit;
mod pin_slot;
use crate::parser::{DocumentKind, Reader, binding, document, document_header};
use crate::{
    Error, ErrorKind, Result,
    eval::{
        Env, Overrides, compile_component, numeric_overrides, resolve_sibling_file,
        validate_sibling_name,
    },
    ir::{CheckResult, Frame, Measurements, Parameter, ParameterType, Plane},
};
pub use coordinate::{
    AssemblyBaseline, AssemblyContract, AssemblyIntegrationReport, CheckContract, CollisionPair,
    ComponentCache, ComponentContract, ComponentOverride, ContractParameter, FrameDrift,
    InterfaceChange, JointContract, PassedParameter, PlacedComponentInfo,
    inspect_assembly_contract, integrate_assembly, integrate_assembly_with_options,
    validate_override_key,
};
pub use mech_audit::{AssemblyMass, ComponentMass};
use springrep::{
    geom::Surface,
    math::{Aabb, Transform, Vec3},
    measure,
    overlap::{Meeting, between},
    topo::Brep,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write as _,
    fs,
    ops::RangeInclusive,
    path::{Path, PathBuf},
    sync::Arc,
};

/// Standard non-fatal warning emitted when exporting an assembly that includes
/// component-level semantic PMI.
pub const COMPONENT_PMI_EXPORT_WARNING: &str =
    "component-level PMI is retained in the IR only and omitted from assembly export";

const MAX_SWEEP_POSES: usize = 256;
const MAX_SWEEP_AXES: usize = 8;
const MAX_EXPLICIT_SWEEP_POSES: usize = 512;

type Frames = BTreeMap<String, Frame>;

/// Pose selection and kinematic verification options for assembly compilation.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct AssemblyOptions {
    /// Optional declared pose name to activate (`None` = default joint `at:`/`at_z:` pose).
    pub pose: Option<String>,
    /// Verify the default pose plus every declared `pose` (declared checks and `pin_slot` closures).
    pub check_all_poses: bool,
    /// Optional kinematic sweep sample count per bounded non-follower driver axis (`2..=128`).
    pub sweep_steps: Option<usize>,
    /// Optional maximum byte size for imported STEP, STL, and SVG files (`None` = unlimited).
    pub max_import_bytes: Option<u64>,
    /// Optional maximum triangle count for imported STL files (`None` = `PARTUP_MAX_STL_TRIANGLES`
    /// or [`crate::DEFAULT_MAX_STL_TRIANGLES`]).
    pub max_stl_triangles: Option<usize>,
}

/// Component relationships declared by the author, including nested instances.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Relationship {
    /// Indexed by the driven revolute joint's name.
    Motor {
        drive: String,
        driven: String,
    },
    Threaded {
        fastener: String,
        recipient: String,
    },
    PinSlot {
        slot: String,
        pin: String,
        same_way: bool,
    },
}
type Relationships = BTreeMap<String, Relationship>;
fn inherit(out: &mut Relationships, prefix: &str, child: Relationships) {
    for (name, mut rel) in child {
        let (a, b) = match &mut rel {
            Relationship::Threaded {
                fastener,
                recipient,
            } => (fastener, recipient),
            Relationship::PinSlot { slot, pin, .. } => (slot, pin),
            Relationship::Motor { drive, driven } => (drive, driven),
        };
        for endpoint in [a, b] {
            *endpoint = format!("{prefix}.{endpoint}");
        }
        out.insert(format!("{prefix}.{name}"), rel);
    }
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct PrototypeKey {
    source_key: String,
    params_key: String,
    mirrors: Vec<u8>,
}

#[derive(Clone)]
struct LeafPart {
    rel_id: String,
    proto_key: PrototypeKey,
    proto_name: String,
    proto_solid: Arc<Brep>,
    color: Option<[f64; 3]>,
    transform: Transform,
    placed_solid: Option<Brep>,
    joint_axis: Option<Vec3>,
}

#[derive(Clone)]
struct ComponentPrototype {
    name: String,
    solid: Arc<Brep>,
    color: Option<[f64; 3]>,
}

#[derive(Clone)]
struct PlacedPart {
    id: String,
    prototype: usize,
    transform: Transform,
    solid: Brep,
    centroid: Vec3,
    joint_axis: Option<Vec3>,
    color: Option<[f64; 3]>,
}

fn mirror_plane_tag(plane: Plane) -> u8 {
    match plane {
        Plane::Xy => 0,
        Plane::Xz => 1,
        Plane::Yz => 2,
    }
}

fn mirror_plane_name(plane: Plane) -> &'static str {
    match plane {
        Plane::Xy => "xy",
        Plane::Xz => "xz",
        Plane::Yz => "yz",
    }
}

fn canonical_overrides_key(params: &Overrides) -> String {
    let mut out = String::new();
    for (k, v) in params {
        let _ = write!(out, "{k}={};", v.canonical_key());
    }
    out
}

fn mirror_matrix(plane: Plane) -> [[f64; 3]; 3] {
    let n = v(plane.world([0., 0.], 1.));
    let reflect = |p: [f64; 3]| arr(v(p) - n * (2. * v(p).dot(n)));
    [
        reflect([1., 0., 0.]),
        reflect([0., 1., 0.]),
        reflect([0., 0., 1.]),
    ]
}

fn mul3(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

fn mul_mat_vec(m: [[f64; 3]; 3], p: Vec3) -> Vec3 {
    Vec3::new(
        m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z,
        m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z,
        m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z,
    )
}

fn compose_transform(parent: Transform, child: Transform) -> Result<Transform> {
    let r = mul3(parent.r, child.r);
    let t = parent.vector(child.t) + parent.t;
    Transform::rigid(r, t).map_err(|e| Error::kernel(e.to_string()))
}

fn conjugate_mirror_transform(plane: Plane, tr: Transform) -> Result<Transform> {
    let m = mirror_matrix(plane);
    let r = mul3(mul3(m, tr.r), m);
    let t = mul_mat_vec(m, tr.t);
    Transform::rigid(r, t).map_err(|e| Error::kernel(e.to_string()))
}

fn is_identity_transform(tr: &Transform) -> bool {
    tr.r == Transform::IDENTITY.r && tr.t == Vec3::ZERO
}

fn mirror_instance_leaves(result: &mut Instance, plane: Plane, file: &str) -> Result<()> {
    let m = mirror_matrix(plane);
    let tag = mirror_plane_tag(plane);
    let pname = mirror_plane_name(plane);
    let suffix = format!(" (mirrored {pname})");
    if result.placed_parts.len() == 1
        && result.placed_parts[0].placed_solid.is_none()
        && is_identity_transform(&result.placed_parts[0].transform)
    {
        let leaf = &mut result.placed_parts[0];
        leaf.proto_solid = Arc::new(result.solid.clone());
        if leaf.proto_key.mirrors.last() == Some(&tag) {
            leaf.proto_key.mirrors.pop();
            if let Some(stripped) = leaf.proto_name.strip_suffix(&suffix) {
                leaf.proto_name = stripped.to_owned();
            }
        } else {
            leaf.proto_key.mirrors.push(tag);
            leaf.proto_name.push_str(&suffix);
        }
        return Ok(());
    }
    for leaf in &mut result.placed_parts {
        let mut proto = (*leaf.proto_solid).clone();
        proto
            .transform_similar(m, Vec3::ZERO)
            .map_err(|e| Error::kernel(e.to_string()).with_file(file))?;
        leaf.proto_solid = Arc::new(proto);
        if leaf.proto_key.mirrors.last() == Some(&tag) {
            leaf.proto_key.mirrors.pop();
            if let Some(stripped) = leaf.proto_name.strip_suffix(&suffix) {
                leaf.proto_name = stripped.to_owned();
            }
        } else {
            leaf.proto_key.mirrors.push(tag);
            leaf.proto_name.push_str(&suffix);
        }
        leaf.transform =
            conjugate_mirror_transform(plane, leaf.transform).map_err(|e| e.with_file(file))?;
        if let Some(ref mut ps) = leaf.placed_solid {
            ps.transform_similar(m, Vec3::ZERO)
                .map_err(|e| Error::kernel(e.to_string()).with_file(file))?;
        }
        if let Some(ref mut ax) = leaf.joint_axis {
            *ax = mul_mat_vec(m, *ax);
        }
    }
    Ok(())
}

fn collect_placed_leaves(
    out: &mut Vec<LeafPart>,
    prefix: &str,
    leaves: Vec<LeafPart>,
    sole_solid: &Brep,
) {
    let single = leaves.len() == 1;
    for mut leaf in leaves {
        leaf.rel_id = if leaf.rel_id.is_empty() {
            prefix.to_owned()
        } else {
            format!("{prefix}.{}", leaf.rel_id)
        };
        if leaf.placed_solid.is_none() && single {
            leaf.placed_solid = Some(sole_solid.clone());
        }
        out.push(leaf);
    }
}

fn finalize_prototypes_and_instances(
    leaves: Vec<LeafPart>,
) -> (Vec<ComponentPrototype>, Vec<PlacedPart>) {
    let mut proto_map: BTreeMap<PrototypeKey, usize> = BTreeMap::new();
    let mut used_names: BTreeMap<String, usize> = BTreeMap::new();
    let mut prototypes: Vec<ComponentPrototype> = Vec::new();
    let mut instances: Vec<PlacedPart> = Vec::with_capacity(leaves.len());

    for leaf in leaves {
        let proto_idx = if let Some(&idx) = proto_map.get(&leaf.proto_key) {
            idx
        } else {
            let idx = prototypes.len();
            let count = used_names.entry(leaf.proto_name.clone()).or_insert(0);
            *count += 1;
            let unique_name = if *count == 1 {
                leaf.proto_name
            } else {
                format!("{}_{}", leaf.proto_name, *count)
            };
            prototypes.push(ComponentPrototype {
                name: unique_name,
                solid: leaf.proto_solid,
                color: leaf.color,
            });
            proto_map.insert(leaf.proto_key, idx);
            idx
        };
        let solid = leaf
            .placed_solid
            .unwrap_or_else(|| (*prototypes[proto_idx].solid).clone());
        let mp = measure::mass_properties(&solid);
        let centroid =
            if mp.centre.x.is_finite() && mp.centre.y.is_finite() && mp.centre.z.is_finite() {
                mp.centre
            } else {
                let bb = measure::bbox(&solid);
                (bb.min + bb.max) * 0.5
            };
        instances.push(PlacedPart {
            id: leaf.rel_id,
            prototype: proto_idx,
            transform: leaf.transform,
            solid,
            centroid,
            joint_axis: leaf.joint_axis,
            color: leaf.color,
        });
    }
    (prototypes, instances)
}

fn component_group_key(id: &str) -> String {
    let mut out = String::with_capacity(id.len());
    let mut in_bracket = false;
    for ch in id.chars() {
        if ch == '[' {
            in_bracket = true;
        } else if ch == ']' {
            in_bracket = false;
        } else if !in_bracket {
            out.push(ch);
        }
    }
    out
}

pub struct Assembly {
    pub relationships: Relationships,
    pub version: crate::LanguageVersion,
    pub name: String,
    pub parameters: Vec<Parameter>,
    pub frames: Frames,
    /// Declared named poses (`pose name = [axis: value, ...]`) with angles in degrees
    /// and linear travels in millimetres.
    pub poses: BTreeMap<String, BTreeMap<String, f64>>,
    /// Active pose name (`None` for the default pose declared on joints).
    pub active_pose: Option<String>,
    /// True when any imported `.part` (direct or nested) carries semantic PMI.
    pub has_component_pmi: bool,
    /// All colliding leaf component pairs detected during assembly verification.
    pub collisions: Vec<CollisionPair>,
    pub measurements: Measurements,
    pub uses_facets: bool,
    pub faces: usize,
    pub cylinders: Vec<[f64; 7]>,
    pub checks: Vec<CheckResult>,
    /// Total assembly mass in grams when every placed component declares a known mass/density.
    pub mass_g: Option<f64>,
    /// Density-weighted center of mass in mm when every placed component declares a known mass/density.
    pub center_of_mass_mm: Option<[f64; 3]>,
    /// Detailed density-weighted mass roll-up and material coverage summary.
    pub mass: AssemblyMass,
    solid: Brep,
    mech: mech_audit::MechAuditData,
    prototypes: Vec<ComponentPrototype>,
    instances: Vec<PlacedPart>,
}
impl Assembly {
    fn resolved_display_colors(&self) -> Vec<Option<[f64; 3]>> {
        let n = self.instances.len();
        if n == 0 {
            return Vec::new();
        }
        if n == 1 {
            return vec![
                self.instances[0]
                    .color
                    .map(|c| [c[0] * 255.0, c[1] * 255.0, c[2] * 255.0]),
            ];
        }
        let palette = crate::render::ASSEMBLY_PALETTE;
        let mut group_order: BTreeMap<String, usize> = BTreeMap::new();
        let mut group_keys = Vec::with_capacity(n);
        for inst in &self.instances {
            let gk = component_group_key(&inst.id);
            let next_idx = group_order.len();
            let g_idx = *group_order.entry(gk).or_insert(next_idx);
            group_keys.push(g_idx);
        }
        let by_group = group_order.len() >= 2;
        self.instances
            .iter()
            .enumerate()
            .map(|(i, inst)| {
                if let Some(c) = inst.color {
                    Some([c[0] * 255.0, c[1] * 255.0, c[2] * 255.0])
                } else {
                    let slot = if by_group { group_keys[i] } else { i };
                    Some(palette[slot % palette.len()])
                }
            })
            .collect()
    }

    fn compute_explode_vectors(&self) -> Vec<Vec3> {
        let n = self.instances.len();
        if n <= 1 {
            return vec![Vec3::ZERO; n];
        }
        let asm_center = v(self.measurements.centroid);
        let asm_diag = measure::bbox(&self.solid).diagonal().max(1.0);
        let eps = (asm_diag * 1e-3).max(1e-2);
        let mut vecs: Vec<Vec3> = self
            .instances
            .iter()
            .map(|inst| inst.centroid - asm_center)
            .collect();

        // Cluster concentric components (identical or near-identical centroids)
        // so e.g. a pin inside a bushing separates cleanly along the joint's Z axis.
        let mut visited = vec![false; n];
        for start in 0..n {
            if visited[start] {
                continue;
            }
            let mut cluster = vec![start];
            visited[start] = true;
            let mut head = 0;
            while head < cluster.len() {
                let u = cluster[head];
                head += 1;
                let cu = self.instances[u].centroid;
                for (v_idx, seen) in visited.iter_mut().enumerate() {
                    if !*seen && (self.instances[v_idx].centroid - cu).norm() <= eps {
                        *seen = true;
                        cluster.push(v_idx);
                    }
                }
            }
            if cluster.len() < 2 {
                continue;
            }
            cluster.sort_unstable();
            let axis = cluster
                .iter()
                .filter_map(|&idx| self.instances[idx].joint_axis)
                .find(|ax| {
                    let len = ax.norm();
                    len.is_finite() && len > 1e-9
                })
                .map(|ax| ax * (1.0 / ax.norm()))
                .unwrap_or_else(|| Vec3::new(0.0, 0.0, 1.0));

            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for &idx in &cluster {
                let bb = measure::bbox(&self.instances[idx].solid);
                for &x in &[bb.min.x, bb.max.x] {
                    for &y in &[bb.min.y, bb.max.y] {
                        for &z in &[bb.min.z, bb.max.z] {
                            let proj = Vec3::new(x, y, z).dot(axis);
                            if proj.is_finite() {
                                lo = lo.min(proj);
                                hi = hi.max(proj);
                            }
                        }
                    }
                }
            }
            let extent = if lo.is_finite() && hi.is_finite() && hi > lo {
                hi - lo
            } else {
                asm_diag * 0.5
            };
            let step = extent.max(asm_diag * 0.35);
            let k = cluster.len();
            for (rank, &idx) in cluster.iter().enumerate() {
                let offset = (rank as f64 - 0.5 * (k - 1) as f64) * step;
                vecs[idx] += axis * offset;
            }
        }
        vecs
    }

    fn preview_parts(&self) -> Vec<crate::render::AssemblyPreviewPart<'_>> {
        let colors = self.resolved_display_colors();
        let explode_vecs = self.compute_explode_vectors();
        self.instances
            .iter()
            .zip(colors)
            .zip(explode_vecs)
            .map(
                |((inst, color_rgb), explode_vec)| crate::render::AssemblyPreviewPart {
                    body: &inst.solid,
                    color_rgb,
                    explode_vec,
                },
            )
            .collect()
    }

    /// Tessellate once for repeated views of this assembly with per-component
    /// colour coding and exploded-view metadata. The returned preview owns its
    /// mesh at assembled coordinates and remains a snapshot if the design changes.
    pub fn prepare_preview(&self) -> Result<crate::Preview> {
        if self.instances.is_empty() {
            return crate::render::tessellate_body_with_fallback(&self.solid);
        }
        let parts = self.preview_parts();
        crate::render::tessellate_assembly_with_fallback(&parts)
    }

    /// Tessellate this assembly with components visually separated by `factor`
    /// (`0.0..=10.0`). Does not mutate the underlying assembled B-rep or exports.
    pub fn prepare_preview_exploded(&self, factor: f64) -> Result<crate::Preview> {
        self.prepare_preview()?.exploded(factor)
    }

    pub fn render_png(&self) -> Result<Vec<u8>> {
        self.render_png_with(&crate::RenderOptions::default())
    }
    pub fn render_png_with(&self, options: &crate::RenderOptions) -> Result<Vec<u8>> {
        Ok(self.render_png_report(options)?.png)
    }
    pub fn render_png_report(&self, options: &crate::RenderOptions) -> Result<crate::RenderOutput> {
        self.prepare_preview()?.render_png_report(options)
    }
    pub fn slice_profile(
        &self,
        axis: crate::ClipAxis,
        count: usize,
    ) -> Result<Vec<crate::CrossSection>> {
        crate::render::slice_profile(&self.solid, axis, count)
    }
    pub fn slice_profile_report(
        &self,
        axis: crate::ClipAxis,
        count: usize,
    ) -> Result<(Vec<crate::CrossSection>, Vec<String>)> {
        crate::render::slice_profile_report(&self.solid, axis, count)
    }
    pub fn inspect(&self, options: &crate::InspectOptions) -> crate::InspectReport {
        crate::inspect::inspect_brep(&self.solid, options)
    }
    pub fn exact_distance(
        &self,
        point: [f64; 3],
        radius_mm: f64,
        kind: crate::DistanceKind,
    ) -> crate::DistanceQueryReport {
        crate::distance::query_exact_distance(&self.solid, point, radius_mm, kind)
    }
    pub fn measure_min_wall(&self) -> Option<crate::WallMeasurement> {
        crate::audit::measure_min_wall(&self.solid)
    }
    pub fn topology(&self) -> crate::TopologySummary {
        crate::audit::topology_of(&self.solid)
    }
    pub fn audit(&self, options: &crate::AuditOptions) -> crate::AuditReport {
        let mut report = crate::audit::audit_brep_with_lazy_step(
            &self.solid,
            None,
            None,
            || self.export_step().ok().map(String::into_bytes),
            false,
            options,
        );
        let mech_warnings = mech_audit::audit_assembly_mechanics(&self.mech);
        if !mech_warnings.is_empty() {
            report.warnings.extend(mech_warnings);
            report.passed = false;
        }
        report
    }
    pub fn verify_step_roundtrip(
        &self,
        bytes: &[u8],
    ) -> Result<(bool, crate::AuditReport, Option<crate::HealMetrics>)> {
        crate::heal::verify_brep_step_roundtrip(&self.solid, bytes, &self.name)
    }
    pub(crate) fn solid(&self) -> &Brep {
        &self.solid
    }
    pub fn export_step(&self) -> Result<String> {
        crate::step::check_bounds(&self.solid)?;
        let opts = springrep::step::WriteOptions::default().pcurves(!self.uses_facets);
        if self.prototypes.is_empty() || self.instances.is_empty() {
            return springrep::step::write_with(&self.solid, &self.name, &opts)
                .map_err(|e| Error::export(e.to_string()));
        }
        for proto in &self.prototypes {
            crate::step::check_bounds(&proto.solid)?;
        }
        let parts: Vec<springrep::step::Part<'_>> = self
            .prototypes
            .iter()
            .map(|p| springrep::step::Part::new(&p.name, &p.solid, p.color))
            .collect();
        let instances: Vec<springrep::step::Instance<'_>> = self
            .instances
            .iter()
            .map(|inst| springrep::step::Instance::new(&inst.id, inst.prototype, inst.transform))
            .collect();
        springrep::step::write_assembly_with(&self.name, &parts, &instances, &opts)
            .map_err(|e| Error::export(e.to_string()))
    }
    pub fn export_stl(&self) -> Result<crate::StlExport> {
        crate::stl::export_brep_stl(&self.solid, &self.name, &crate::StlOptions::default())
    }
    pub fn export_stl_with(&self, options: &crate::StlOptions) -> Result<crate::StlExport> {
        crate::stl::export_brep_stl(&self.solid, &self.name, options)
    }
}
pub fn is_assembly(s: &str) -> bool {
    document_header(s).is_ok_and(|h| h.kind == DocumentKind::Assembly)
}

/// Extract declared named poses from a single assembly source without reading sibling files.
pub fn inspect_assembly_poses(source: &str) -> Result<BTreeMap<String, BTreeMap<String, f64>>> {
    parse(source, &BTreeMap::new())
        .map(|p| p.poses)
        .map_err(|e| e.resolve_byte(source))
}
#[derive(Clone)]
struct Use {
    id: String,
    file: String,
    nested: bool,
    copies: usize,
    params: Overrides,
    mirror: Option<Plane>,
    span: usize,
}
#[derive(Clone, Debug)]
enum FollowerConversion {
    Ratio(f64),
    /// Driver is linear (mm) -> follower is angular (deg): `value / p * 360.0`.
    LinearToTurn(f64),
    /// Driver is angular (deg) -> follower is linear (mm): `value / 360.0 * p`.
    TurnToLinear(f64),
}
#[derive(Clone, Debug)]
struct FollowerRule {
    driver: String,
    conversion: FollowerConversion,
}
#[derive(Clone)]
struct Joint {
    name: String,
    kind: &'static str,
    motor: Option<String>,
    offset_a: Option<Frame>,
    offset_b: Option<Frame>,
    parent: String,
    child: String,
    same: bool,
    angle: f64,
    travel: f64,
    limit: Option<RangeInclusive<f64>>,
    axial_limit: Option<RangeInclusive<f64>>,
    follower: Option<FollowerRule>,
    pitch: Option<f64>,
    span: usize,
}
#[derive(Clone, Debug)]
struct SweepAxis {
    axis: String,
    lo: f64,
    hi: f64,
    linear: bool,
    explicit_range: bool,
}
#[derive(Clone)]
enum Check {
    NoCollisions(usize),
    NoCollisionsSweep { axes: Vec<SweepAxis>, span: usize },
    Clearance(String, String, f64, usize),
}

fn overlap_box(a: &Aabb, b: &Aabb) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let lo = [
        a.min.x.max(b.min.x),
        a.min.y.max(b.min.y),
        a.min.z.max(b.min.z),
    ];
    let hi = [
        a.max.x.min(b.max.x).max(lo[0]),
        a.max.y.min(b.max.y).max(lo[1]),
        a.max.z.min(b.max.z).max(lo[2]),
    ];
    let mid = [
        0.5 * (lo[0] + hi[0]),
        0.5 * (lo[1] + hi[1]),
        0.5 * (lo[2] + hi[2]),
    ];
    (lo, hi, mid)
}

fn format_coord_value(v: f64) -> String {
    let v = if v.abs() < 1e-12 { 0.0 } else { v };
    if (v - v.round()).abs() < 1e-6 {
        format!("{}", v.round() as i64)
    } else {
        let s = format!("{v:.3}");
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    }
}

fn format_sweep_coords(axes: &[SweepAxis], sample: &BTreeMap<String, f64>) -> String {
    axes.iter()
        .filter_map(|ax| {
            let val = sample.get(&ax.axis)?;
            let unit = if ax.linear { "mm" } else { "deg" };
            Some(format!("{} = {} {unit}", ax.axis, format_coord_value(*val)))
        })
        .collect::<Vec<_>>()
        .join(", ")
}

fn format_sweep_spec(axes: &[SweepAxis]) -> String {
    axes.iter()
        .map(|ax| {
            if ax.explicit_range {
                let unit = if ax.linear { " mm" } else { " deg" };
                format!(
                    "{}: {}..{}{unit}",
                    ax.axis,
                    format_coord_value(ax.lo),
                    format_coord_value(ax.hi)
                )
            } else {
                ax.axis.clone()
            }
        })
        .collect::<Vec<_>>()
        .join(", ")
}

fn format_collisions_detail(prefix: &str, collisions: &[CollisionPair]) -> String {
    if collisions.len() == 1 {
        let c = &collisions[0];
        format!(
            "{prefix}: {} and {} share material near [{:.3}, {:.3}, {:.3}] mm",
            c.a, c.b, c.location_mm[0], c.location_mm[1], c.location_mm[2]
        )
    } else {
        let items: Vec<String> = collisions
            .iter()
            .map(|c| {
                format!(
                    "{} and {} share material near [{:.3}, {:.3}, {:.3}] mm",
                    c.a, c.b, c.location_mm[0], c.location_mm[1], c.location_mm[2]
                )
            })
            .collect();
        format!(
            "{prefix} ({} pairs): {}",
            collisions.len(),
            items.join("; ")
        )
    }
}

fn push_unique_collisions(target: &mut Vec<CollisionPair>, incoming: &[CollisionPair]) {
    for c in incoming {
        if !target.iter().any(|e| {
            e.a == c.a
                && e.b == c.b
                && (e.location_mm[0] - c.location_mm[0]).abs() < 1e-6
                && (e.location_mm[1] - c.location_mm[1]).abs() < 1e-6
                && (e.location_mm[2] - c.location_mm[2]).abs() < 1e-6
        }) {
            target.push(c.clone());
        }
    }
}

fn detect_leaf_collisions(
    leaves: &BTreeMap<String, Brep>,
    span: Option<usize>,
) -> Result<Vec<CollisionPair>> {
    let boxes: Vec<(&String, &Brep, Aabb)> = leaves
        .iter()
        .map(|(id, b)| (id, b, measure::bbox(b)))
        .collect();
    let mut collisions = Vec::new();
    for (i, (a, body_a, x)) in boxes.iter().enumerate() {
        for (b, body_b, y) in &boxes[i + 1..] {
            // Strict separation proves absence of shared material.
            if x.max.x < y.min.x
                || y.max.x < x.min.x
                || x.max.y < y.min.y
                || y.max.y < x.min.y
                || x.max.z < y.min.z
                || y.max.z < x.min.z
            {
                continue;
            }
            let meeting = between(body_a, body_b).map_err(|e| {
                Error::kernel(format!("cannot check {a} and {b}: {e}")).with_byte_opt(span)
            })?;
            if matches!(meeting, Meeting::Shared(_)) {
                let (lo, hi, mid) = overlap_box(x, y);
                collisions.push(CollisionPair {
                    a: (*a).clone(),
                    b: (*b).clone(),
                    overlap_bbox_min_mm: lo,
                    overlap_bbox_max_mm: hi,
                    location_mm: mid,
                });
            }
        }
    }
    Ok(collisions)
}

fn aabb_distance(a: &Aabb, b: &Aabb) -> f64 {
    let dx = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(0.0);
    let dy = (a.min.y - b.max.y).max(b.min.y - a.max.y).max(0.0);
    let dz = (a.min.z - b.max.z).max(b.min.z - a.max.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn resolve_clearance_leaves<'a>(
    id: &str,
    leaves: &'a BTreeMap<String, Brep>,
) -> Vec<(&'a String, &'a Brep)> {
    let dot_prefix = format!("{id}.");
    let bracket_prefix = format!("{id}[");
    leaves
        .iter()
        .filter(|(k, _)| {
            k.as_str() == id || k.starts_with(&dot_prefix) || k.starts_with(&bracket_prefix)
        })
        .collect()
}

fn check_clearance(
    a: &str,
    b: &str,
    min: f64,
    span: usize,
    leaves: &BTreeMap<String, Brep>,
    pose_label: Option<&str>,
) -> Result<CheckResult> {
    let leaves_a = resolve_clearance_leaves(a, leaves);
    if leaves_a.is_empty() {
        return Err(Error::model(format!("unknown placed component {a}")).with_byte(span));
    }
    let leaves_b = resolve_clearance_leaves(b, leaves);
    if leaves_b.is_empty() {
        return Err(Error::model(format!("unknown placed component {b}")).with_byte(span));
    }
    if leaves_a
        .iter()
        .any(|(ka, _)| leaves_b.iter().any(|(kb, _)| ka == kb))
    {
        return Err(Error::model(
            "clearance requires distinct components and a nonnegative length",
        )
        .with_byte(span));
    }

    let boxes_a: Vec<(&String, &Brep, Aabb)> = leaves_a
        .into_iter()
        .map(|(k, body)| (k, body, measure::bbox(body)))
        .collect();
    let boxes_b: Vec<(&String, &Brep, Aabb)> = leaves_b
        .into_iter()
        .map(|(k, body)| (k, body, measure::bbox(body)))
        .collect();

    let mut best_dist = f64::INFINITY;
    let mut any_touching = false;
    let mut shared_mid: Option<[f64; 3]> = None;

    'pairs: for (ka, ba, xa) in &boxes_a {
        for (kb, bb, xb) in &boxes_b {
            let prune_thresh = best_dist.max(springrep::tol::LINEAR);
            if aabb_distance(xa, xb) > prune_thresh {
                continue;
            }
            let res = between(ba, bb).map_err(|e| {
                Error::kernel(format!("cannot check {ka} and {kb}: {e}")).with_byte(span)
            })?;
            match res {
                Meeting::Shared(_) => {
                    shared_mid = Some(overlap_box(xa, xb).2);
                    break 'pairs;
                }
                Meeting::Touching => {
                    any_touching = true;
                    best_dist = 0.0;
                }
                Meeting::Apart(d) => {
                    if d < best_dist {
                        best_dist = d;
                    }
                }
            }
        }
    }

    let (passed, measured, base_detail, location_mm) = if let Some(mid) = shared_mid {
        (
            false,
            Some(0.0),
            format!(
                "clearance failed: {a} and {b} share material near [{:.3}, {:.3}, {:.3}] mm",
                mid[0], mid[1], mid[2]
            ),
            Some(mid),
        )
    } else if any_touching || best_dist <= springrep::tol::LINEAR {
        let ok = 0.0 >= min;
        let msg = if ok {
            format!("clearance({a}, {b}) is 0 mm (>= {min} mm)")
        } else {
            format!("clearance failed: {a} and {b} have 0 mm, need at least {min} mm")
        };
        (ok, Some(0.0), msg, None)
    } else {
        let ok = best_dist >= min;
        let msg = if ok {
            format!("clearance({a}, {b}) is {best_dist:.4} mm (>= {min} mm)")
        } else {
            format!("clearance failed: {a} and {b} have {best_dist} mm, need at least {min} mm")
        };
        (ok, Some(best_dist), msg, None)
    };
    let (name, detail) = match pose_label {
        Some(p) => (
            format!("[pose: {p}] clearance({a}, {b}) >= {min} mm"),
            format!("pose '{p}': {base_detail}"),
        ),
        None => (format!("clearance({a}, {b}) >= {min} mm"), base_detail),
    };
    Ok(CheckResult {
        name,
        kind: "clearance".into(),
        passed,
        measured,
        limit: Some(min),
        unit: Some("mm".into()),
        detail,
        location_mm,
        byte: Some(span),
    })
}

fn check_no_collisions_static(
    span: usize,
    leaves: &BTreeMap<String, Brep>,
    pose_label: Option<&str>,
) -> Result<(CheckResult, Vec<CollisionPair>)> {
    let found = detect_leaf_collisions(leaves, Some(span))?;
    let (passed, base_detail, location_mm) = if found.is_empty() {
        (true, "no component collisions detected".into(), None)
    } else {
        (
            false,
            format_collisions_detail("no_collisions failed", &found),
            Some(found[0].location_mm),
        )
    };
    let (name, detail) = match pose_label {
        Some(p) => (
            format!("[pose: {p}] no_collisions()"),
            format!("pose '{p}': {base_detail}"),
        ),
        None => ("no_collisions()".into(), base_detail),
    };
    Ok((
        CheckResult {
            name,
            kind: "no_collisions".into(),
            passed,
            measured: None,
            limit: None,
            unit: None,
            detail,
            location_mm,
            byte: Some(span),
        },
        found,
    ))
}

fn resolve_joint_coordinates(
    joints: &[Joint],
    explicit_overrides: &BTreeMap<String, f64>,
    pose_label: Option<&str>,
    span: Option<usize>,
) -> Result<BTreeMap<String, (f64, f64)>> {
    let mut coords: BTreeMap<String, f64> = BTreeMap::new();
    let mut resolved: BTreeMap<String, (f64, f64)> = BTreeMap::new();
    let pose_suffix = pose_label.map_or(String::new(), |p| format!(" in pose '{p}'"));

    for j in joints {
        let turn = matches!(j.kind, "revolute" | "cylindrical");
        let slide = j.kind == "prismatic";
        let axial = j.kind == "cylindrical";

        let mut angle = if turn {
            explicit_overrides.get(&j.name).copied().unwrap_or(j.angle)
        } else {
            j.angle
        };
        let mut travel = if slide {
            explicit_overrides.get(&j.name).copied().unwrap_or(j.travel)
        } else if axial && j.pitch.is_none() {
            let z_key = format!("{}.z", j.name);
            explicit_overrides.get(&z_key).copied().unwrap_or(j.travel)
        } else {
            j.travel
        };

        if let Some(ref f) = j.follower {
            let driver_val = *coords.get(&f.driver).ok_or_else(|| {
                Error::model(format!(
                    "missing driver joint '{}' for '{}'",
                    f.driver, j.name
                ))
                .with_byte_opt(span.or(Some(j.span)))
            })?;
            let driven = match f.conversion {
                FollowerConversion::Ratio(scale) => driver_val * scale,
                FollowerConversion::LinearToTurn(p) => driver_val / p * 360.0,
                FollowerConversion::TurnToLinear(p) => driver_val / 360.0 * p,
            };
            let (slot, tol) = if slide {
                (&mut travel, springrep::tol::LINEAR)
            } else {
                (&mut angle, springrep::tol::ANGULAR.to_degrees())
            };
            if !driven.is_finite()
                || (explicit_overrides.contains_key(&j.name) && (*slot - driven).abs() > tol)
            {
                return Err(
                    Error::model(format!("inconsistent follower position{pose_suffix}"))
                        .with_byte_opt(span.or(Some(j.span))),
                );
            }
            *slot = driven;
        }

        if let Some(p) = j.pitch {
            travel = angle * p / 360.0;
            if !travel.is_finite() {
                return Err(Error::model(format!("invalid screw travel{pose_suffix}"))
                    .with_byte_opt(span.or(Some(j.span))));
            }
        }

        if let Some(ref range) = j.limit
            && turn
            && !range.contains(&angle)
        {
            return Err(
                Error::model(format!("joint '{}' outside limits{pose_suffix}", j.name))
                    .with_byte_opt(span.or(Some(j.span))),
            );
        }
        if let Some(ref range) = j.axial_limit
            && (slide || axial)
            && !range.contains(&travel)
        {
            return Err(
                Error::model(format!("joint '{}' outside limits{pose_suffix}", j.name))
                    .with_byte_opt(span.or(Some(j.span))),
            );
        }

        if turn {
            coords.insert(j.name.clone(), angle);
        }
        if slide {
            coords.insert(j.name.clone(), travel);
        } else if axial && j.pitch.is_none() {
            coords.insert(format!("{}.z", j.name), travel);
        }
        resolved.insert(j.name.clone(), (angle, travel));
    }

    Ok(resolved)
}

fn bounded_driver_axes(joints: &[Joint]) -> Vec<SweepAxis> {
    let mut axes = Vec::new();
    for j in joints {
        let turn = matches!(j.kind, "revolute" | "cylindrical");
        let slide = j.kind == "prismatic";
        let axial = j.kind == "cylindrical";
        if turn
            && j.follower.is_none()
            && let Some(ref r) = j.limit
            && r.start().is_finite()
            && r.end().is_finite()
        {
            axes.push(SweepAxis {
                axis: j.name.clone(),
                lo: *r.start(),
                hi: *r.end(),
                linear: false,
                explicit_range: false,
            });
        }
        if slide
            && j.follower.is_none()
            && let Some(ref r) = j.axial_limit
            && r.start().is_finite()
            && r.end().is_finite()
        {
            axes.push(SweepAxis {
                axis: j.name.clone(),
                lo: *r.start(),
                hi: *r.end(),
                linear: true,
                explicit_range: false,
            });
        }
        if axial
            && j.pitch.is_none()
            && let Some(ref r) = j.axial_limit
            && r.start().is_finite()
            && r.end().is_finite()
        {
            axes.push(SweepAxis {
                axis: format!("{}.z", j.name),
                lo: *r.start(),
                hi: *r.end(),
                linear: true,
                explicit_range: false,
            });
        }
    }
    axes
}

fn axis_samples(lo: f64, hi: f64, count: usize) -> Vec<f64> {
    if (hi - lo).abs() <= 1e-12 || count <= 1 {
        return vec![lo];
    }
    (0..count)
        .map(|i| {
            if i == 0 {
                lo
            } else if i + 1 == count {
                hi
            } else {
                lo + (hi - lo) * (i as f64 / (count - 1) as f64)
            }
        })
        .collect()
}

fn build_sweep_samples(
    axes: &[SweepAxis],
    base_overrides: &BTreeMap<String, f64>,
    explicit_steps: Option<usize>,
    span: Option<usize>,
) -> Result<Vec<BTreeMap<String, f64>>> {
    if axes.is_empty() {
        return Ok(vec![base_overrides.clone()]);
    }
    let active_count = axes.iter().filter(|a| (a.hi - a.lo).abs() > 1e-12).count();
    if let Some(steps) = explicit_steps {
        if !(2..=128).contains(&steps) {
            return Err(Error::model("sweep_steps must be between 2 and 128").with_byte_opt(span));
        }
        let grid_total = (steps as u128).saturating_pow(active_count.min(31) as u32);
        if active_count <= 1
            || (active_count <= MAX_SWEEP_AXES && grid_total <= MAX_SWEEP_POSES as u128)
        {
            let mut grids: Vec<BTreeMap<String, f64>> = vec![base_overrides.clone()];
            for ax in axes {
                let vals = axis_samples(ax.lo, ax.hi, steps);
                let mut next = Vec::with_capacity(grids.len() * vals.len());
                for existing in &grids {
                    for &val in &vals {
                        let mut m = existing.clone();
                        m.insert(ax.axis.clone(), val);
                        next.push(m);
                    }
                }
                grids = next;
            }
            return Ok(grids);
        }
        // Independent per-axis sweep when full grid exceeds budget, giving even coverage to every axis.
        let per_axis = (MAX_EXPLICIT_SWEEP_POSES / axes.len().max(1)).clamp(2, steps);
        let mut samples = Vec::with_capacity(per_axis * axes.len());
        for ax in axes {
            for val in axis_samples(ax.lo, ax.hi, per_axis) {
                let mut m = base_overrides.clone();
                m.insert(ax.axis.clone(), val);
                samples.push(m);
            }
        }
        return Ok(samples);
    }

    // Partdown 3 `check no_collisions(sweep: [...])` bounded Cartesian grid.
    if active_count > MAX_SWEEP_AXES {
        return Err(Error::model(format!(
            "collision sweep exceeds maximum of {MAX_SWEEP_AXES} simultaneous axes ({MAX_SWEEP_POSES} poses)"
        ))
        .with_byte_opt(span));
    }
    let steps_per_axis = match active_count {
        0 => 1,
        1 => 17,
        2 => 9,
        3 => 5,
        k => (MAX_SWEEP_POSES as f64)
            .powf(1.0 / k as f64)
            .floor()
            .max(2.0) as usize,
    };
    let mut grids: Vec<BTreeMap<String, f64>> = vec![base_overrides.clone()];
    for ax in axes {
        let vals = axis_samples(ax.lo, ax.hi, steps_per_axis);
        let mut next = Vec::with_capacity(grids.len() * vals.len());
        for existing in &grids {
            for &val in &vals {
                let mut m = existing.clone();
                m.insert(ax.axis.clone(), val);
                next.push(m);
            }
        }
        grids = next;
    }
    Ok(grids)
}

fn lookup_pose_overrides(
    poses: &BTreeMap<String, BTreeMap<String, f64>>,
    pose_name: Option<&str>,
) -> Result<BTreeMap<String, f64>> {
    let Some(name) = pose_name else {
        return Ok(BTreeMap::new());
    };
    if let Some(coords) = poses.get(name) {
        return Ok(coords.clone());
    }
    if poses.is_empty() {
        Err(Error::model(format!(
            "unknown pose '{name}' (assembly declares no poses)"
        )))
    } else {
        let avail: Vec<&str> = poses.keys().map(String::as_str).collect();
        Err(Error::model(format!(
            "unknown pose '{name}' (declared poses: {})",
            avail.join(", ")
        )))
    }
}

struct Plan {
    relationships: Relationships,
    relationship_spans: BTreeMap<String, usize>,
    checks: Vec<Check>,
    version: crate::LanguageVersion,
    parameters: Vec<Parameter>,
    name: String,
    uses: Vec<Use>,
    frames: Frames,
    joints: Vec<Joint>,
    poses: BTreeMap<String, BTreeMap<String, f64>>,
}
fn endpoint(r: &mut Reader) -> Result<String> {
    let mut s = r.ident()?.to_owned();
    loop {
        if r.take("[") {
            let i = r.number()?;
            if i.fract() != 0. || i > 1023. {
                return Err(r.error("invalid frame index"));
            }
            r.expect("]")?;
            s.push_str(&format!("[{i}]"));
        }
        if !r.take(".") {
            break;
        }
        s.push('.');
        s.push_str(r.ident()?);
    }
    Ok(s)
}
fn joint(
    r: &mut Reader,
    id: &str,
    env: &Env,
    positions: &mut BTreeMap<String, f64>,
    linear: &mut BTreeSet<String>,
    ranges: &mut BTreeMap<String, RangeInclusive<f64>>,
    followers: &mut BTreeSet<String>,
) -> Result<Joint> {
    let axial = r.take("cylindrical");
    let slide = !axial && r.take("prismatic");
    let (mut offset_a, mut offset_b) = (None, None);
    let (mut follows, mut ratio, mut per_turn) = (None, None, None);
    let mut motor = None;
    let mut pitch = None;
    let mut travel = 0.;
    let mut axial_limit = None;
    let (turn, kind) = if axial {
        (true, "cylindrical")
    } else if slide {
        (false, "prismatic")
    } else if r.take("fixed") {
        (false, "fixed")
    } else {
        r.expect("revolute")?;
        (true, "revolute")
    };
    r.expect("(")?;
    let parent = endpoint(r)?;
    r.expect(",")?;
    let child = endpoint(r)?;
    let mut same = false;
    let mut angle = 0.;
    let mut limit = None;
    let mut fields = BTreeSet::new();
    while r.take(",") {
        let key = r.ident()?;
        if !fields.insert(key) {
            return Err(r.error("duplicate joint option"));
        }
        r.expect(":")?;
        match key {
            "offset_a" | "offset_b" => {
                let offset_start = r.byte_offset();
                for t in ["place", "(", "origin"] {
                    r.expect(t)?;
                }
                let f = crate::eval::assembly_frame(&r.explicit_place()?, env)
                    .map_err(|e| e.with_byte(offset_start))?;
                r.expect(")")?;
                if key == "offset_a" {
                    offset_a = Some(f);
                } else {
                    offset_b = Some(f);
                }
            }
            "motor" if turn && !axial => motor = Some(endpoint(r)?),
            "same_way" => {
                same = r.take("true");
                if !same {
                    r.expect("false")?;
                }
            }
            "free" if turn || slide => {
                if !r.take("true") {
                    r.expect("false")?;
                }
            }
            "follows" if slide || turn => follows = Some(endpoint(r)?),
            "ratio" if slide || turn => ratio = Some(env.typed(&r.expr()?, ParameterType::Ratio)?),
            "per_turn" if slide || turn => {
                per_turn = Some(env.typed(&r.expr()?, ParameterType::Length)?)
            }
            "pitch" if axial => {
                pitch = Some(env.typed(&r.expr()?, ParameterType::Length)?);
            }
            "limit_z" | "limit" if (axial && key == "limit_z") || (slide && key == "limit") => {
                let a = env.typed(&r.expr()?, ParameterType::Length)?;
                r.expect("..")?;
                axial_limit = Some(a..=env.typed(&r.expr()?, ParameterType::Length)?);
            }
            "at_z" | "at" if (axial && key == "at_z") || (slide && key == "at") => {
                travel = env.typed(&r.expr()?, ParameterType::Length)?
            }
            "limit" if turn => {
                let a = env.typed(&r.expr()?, ParameterType::Angle)?;
                r.expect("..")?;
                limit = Some(a..=env.typed(&r.expr()?, ParameterType::Angle)?);
            }
            "at" if turn => angle = env.typed(&r.expr()?, ParameterType::Angle)?,
            _ => return Err(r.error("unsupported joint option")),
        }
    }
    r.expect(")")?;
    let mut follower_rule = None;
    if let Some(driver) = follows {
        let value = positions.get(&driver).ok_or_else(|| {
            r.error("expected earlier driver joint")
                .with_kind(ErrorKind::Model)
        })?;
        let (conversion, driven) = match (ratio, per_turn, linear.contains(&driver)) {
            (Some(scale), None, is_slide) if slide == is_slide => {
                (FollowerConversion::Ratio(scale), value * scale)
            }
            (None, Some(p), true) if turn && p != 0. => {
                (FollowerConversion::LinearToTurn(p), value / p * 360.)
            }
            (None, Some(p), false) if slide && p != 0. => {
                (FollowerConversion::TurnToLinear(p), value / 360. * p)
            }
            _ => {
                return Err(r
                    .error("invalid follower conversion")
                    .with_kind(ErrorKind::Model));
            }
        };
        let at = if slide { &mut travel } else { &mut angle };
        let tol = if slide {
            springrep::tol::LINEAR
        } else {
            springrep::tol::ANGULAR.to_degrees()
        };
        if !driven.is_finite() || (fields.contains("at") && (*at - driven).abs() > tol) {
            return Err(r
                .error("inconsistent follower position")
                .with_kind(ErrorKind::Model));
        }
        *at = driven;
        followers.insert(id.to_owned());
        follower_rule = Some(FollowerRule { driver, conversion });
    } else if ratio.is_some() || per_turn.is_some() {
        return Err(r.error("missing driver joint").with_kind(ErrorKind::Model));
    }
    let free = || f64::NEG_INFINITY..=f64::INFINITY;
    if turn {
        positions.insert(id.into(), angle);
        ranges.insert(id.into(), limit.clone().unwrap_or_else(free));
    }
    if let Some(p) = pitch {
        if fields.contains("at_z") || p == 0. {
            return Err(r.error("invalid screw travel").with_kind(ErrorKind::Model));
        }
        travel = angle * p / 360.;
        if !travel.is_finite() {
            return Err(r.error("invalid screw travel").with_kind(ErrorKind::Model));
        }
    } else if axial || slide {
        let key = if axial { format!("{id}.z") } else { id.into() };
        positions.insert(key.clone(), travel);
        linear.insert(key.clone());
        ranges.insert(key, axial_limit.clone().unwrap_or_else(free));
    }
    if axial_limit
        .as_ref()
        .is_some_and(|range| !range.contains(&travel))
        || limit.as_ref().is_some_and(|range| !range.contains(&angle))
    {
        return Err(r.error("joint outside limits").with_kind(ErrorKind::Model));
    }
    if let Some(drive) = &motor
        && (parent.split_once('.').map(|e| e.0) != Some(drive.as_str())
            || fields.contains("follows"))
    {
        return Err(r
            .error("expected motor on the driving parent component without follows")
            .with_kind(ErrorKind::Model));
    }
    Ok(Joint {
        name: id.to_owned(),
        kind,
        motor,
        offset_a,
        offset_b,
        parent,
        child,
        same,
        angle,
        travel,
        limit,
        axial_limit,
        follower: follower_rule,
        pitch,
        span: 0,
    })
}
fn parse(s: &str, overrides: &Overrides) -> Result<Plan> {
    let (doc, mut r) = document(s)?;
    if doc.kind != DocumentKind::Assembly {
        return Err(r.error("expected assembly, found part"));
    }
    let name = r.string()?;
    r.expect("{")?;
    let mut frames = Frames::from([(
        "world".into(),
        Frame {
            origin: [0.; 3],
            x: [1., 0., 0.],
            z: [0., 0., 1.],
        },
    )]);
    let mut uses = vec![];
    let mut joints = vec![];
    let mut checks = vec![];
    let mut positions: BTreeMap<String, f64> = BTreeMap::new();
    let mut ranges: BTreeMap<String, RangeInclusive<f64>> = BTreeMap::new();
    let mut linear: BTreeSet<String> = BTreeSet::new();
    let mut followers: BTreeSet<String> = BTreeSet::new();
    let mut poses = BTreeMap::new();
    let mut pose_spans = BTreeMap::new();
    let mut env = Env::default();
    let mut parameters = vec![];
    let mut relationships = Relationships::new();
    let mut relationship_spans = BTreeMap::new();
    let mut names = BTreeSet::from(["world".to_owned()]);
    while !r.take("}") {
        r.skip();
        let stmt_start = r.byte_offset();
        let kind = r.ident()?;
        if kind == "check" {
            let operation = r.ident()?;
            r.expect("(")?;
            checks.push(match operation {
                "no_collisions" => {
                    let mut sweep_axes = Vec::new();
                    if doc.version == crate::LanguageVersion::V3 && r.take("sweep") {
                        r.expect(":")?;
                        r.expect("[")?;
                        if !r.take("]") {
                            let mut seen = BTreeSet::new();
                            loop {
                                let axis = endpoint(&mut r)?;
                                if !seen.insert(axis.clone()) {
                                    return Err(r
                                        .error(&format!("duplicate collision sweep axis '{axis}'"))
                                        .with_kind(ErrorKind::Model));
                                }
                                let Some(joint_range) = ranges.get(&axis) else {
                                    return Err(r
                                        .error(&format!(
                                            "collision sweep axis '{axis}' requires a declared movable joint"
                                        ))
                                        .with_kind(ErrorKind::Model));
                                };
                                if followers.contains(&axis) {
                                    return Err(r
                                        .error(&format!(
                                            "cannot sweep follower joint '{axis}'; sweep its driver joint instead"
                                        ))
                                        .with_kind(ErrorKind::Model));
                                }
                                let is_linear = linear.contains(&axis);
                                let (lo, hi, explicit_range) = if r.take(":") {
                                    let ptype = if is_linear {
                                        ParameterType::Length
                                    } else {
                                        ParameterType::Angle
                                    };
                                    let lo = env.typed(&r.expr()?, ptype)?;
                                    r.expect("..")?;
                                    let hi = env.typed(&r.expr()?, ptype)?;
                                    if !lo.is_finite()
                                        || !hi.is_finite()
                                        || lo > hi
                                        || !joint_range.contains(&lo)
                                        || !joint_range.contains(&hi)
                                    {
                                        return Err(r
                                            .error(&format!(
                                                "collision sweep range for '{axis}' is outside joint limits"
                                            ))
                                            .with_kind(ErrorKind::Model));
                                    }
                                    (lo, hi, true)
                                } else {
                                    let lo = *joint_range.start();
                                    let hi = *joint_range.end();
                                    if !lo.is_finite() || !hi.is_finite() || lo > hi {
                                        return Err(r
                                            .error(&format!(
                                                "collision sweep axis '{axis}' requires finite joint limits"
                                            ))
                                            .with_kind(ErrorKind::Model));
                                    }
                                    (lo, hi, false)
                                };
                                sweep_axes.push(SweepAxis {
                                    axis,
                                    lo,
                                    hi,
                                    linear: is_linear,
                                    explicit_range,
                                });
                                if !r.take(",") {
                                    break;
                                }
                            }
                            r.expect("]")?;
                        }
                    }
                    r.expect(")")?;
                    if sweep_axes.is_empty() {
                        Check::NoCollisions(stmt_start)
                    } else {
                        Check::NoCollisionsSweep {
                            axes: sweep_axes,
                            span: stmt_start,
                        }
                    }
                }
                "clearance" => {
                    let a = endpoint(&mut r)?;
                    r.expect(",")?;
                    let b = endpoint(&mut r)?;
                    r.expect(")")?;
                    r.expect(">=")?;
                    let min = env.typed(&r.expr()?, ParameterType::Length)?;
                    if a == b || min < 0. || !min.is_finite() {
                        return Err(r
                            .error(
                                "clearance requires distinct components and a nonnegative length",
                            )
                            .with_kind(ErrorKind::Model));
                    }
                    Check::Clearance(a, b, min, stmt_start)
                }
                _ => return Err(r.error("unknown assembly check")),
            });
            continue;
        }
        let id = if matches!(kind, "param" | "let") {
            let b = binding(&mut r, doc.version, kind == "param")?;
            if let Some(p) = crate::eval::assembly_binding(&mut env, &b, overrides)
                .map_err(|e| e.with_byte(stmt_start))?
            {
                parameters.push(p)
            }
            b.name
        } else if kind == "frame" {
            let f = r.frame()?;
            frames.insert(
                f.name.clone(),
                crate::eval::assembly_frame(&f.definition, &env)
                    .map_err(|e| e.with_byte(stmt_start))?,
            );
            f.name
        } else {
            let id = r.ident()?.to_owned();
            r.expect("=")?;
            match kind {
                "fit" | "close" => {
                    r.expect(if kind == "fit" {
                        "threaded"
                    } else {
                        "pin_slot"
                    })?;
                    r.expect("(")?;
                    let a = endpoint(&mut r)?;
                    r.expect(",")?;
                    let b = endpoint(&mut r)?;
                    let relation = if kind == "fit" {
                        Relationship::Threaded {
                            fastener: a,
                            recipient: b,
                        }
                    } else {
                        r.expect(",")?;
                        r.expect("same_way")?;
                        r.expect(":")?;
                        let same_way = match r.ident()? {
                            "true" => true,
                            "false" => false,
                            _ => return Err(r.error("expected boolean same_way")),
                        };
                        Relationship::PinSlot {
                            slot: a,
                            pin: b,
                            same_way,
                        }
                    };
                    r.expect(")")?;
                    relationships.insert(id.clone(), relation);
                    relationship_spans.insert(id.clone(), stmt_start);
                }
                "use" => {
                    let nested = r.take("assembly");
                    if !nested {
                        r.expect("part")?;
                    }
                    r.expect("(")?;
                    let file = r.string()?;
                    let mut params = BTreeMap::new();
                    let mut mirror = None;
                    let mut copies = None;
                    while r.take(",") {
                        let key = r.ident()?;
                        r.expect(":")?;
                        if key == "copies" && copies.is_none() {
                            let count = env.typed(&r.expr()?, ParameterType::Count)?;
                            if count.fract() != 0. || !(0. ..=128.).contains(&count) {
                                return Err(r.error("invalid copies").with_kind(ErrorKind::Model));
                            }
                            copies = Some(count as usize);
                        } else if key == "mirror" && mirror.is_none() {
                            mirror = Some(match r.ident()? {
                                "xy" => Plane::Xy,
                                "xz" => Plane::Xz,
                                "yz" => Plane::Yz,
                                _ => return Err(r.error("expected mirror plane")),
                            });
                        } else if key == "mirror"
                            || key == "copies"
                            || params
                                .insert(key.into(), env.argument(&r.expr()?)?)
                                .is_some()
                        {
                            return Err(r.error("unsupported or duplicate instance option"));
                        }
                    }
                    r.expect(")")?;
                    uses.push(Use {
                        id: id.clone(),
                        file,
                        nested,
                        copies: copies.unwrap_or(1),
                        params,
                        mirror,
                        span: stmt_start,
                    });
                }
                "joint" => {
                    let mut joint = joint(
                        &mut r,
                        &id,
                        &env,
                        &mut positions,
                        &mut linear,
                        &mut ranges,
                        &mut followers,
                    )?;
                    joint.span = stmt_start;
                    if let Some(drive) = &joint.motor {
                        let (child, _) = joint.child.split_once('.').ok_or_else(|| {
                            Error::model("expected component.frame").with_byte(stmt_start)
                        })?;
                        relationships.insert(
                            id.clone(),
                            Relationship::Motor {
                                drive: drive.clone(),
                                driven: child.into(),
                            },
                        );
                        relationship_spans.insert(id.clone(), stmt_start);
                    }
                    joints.push(joint)
                }
                "pose" => {
                    r.expect("[")?;
                    let mut coords = BTreeMap::new();
                    loop {
                        let axis = endpoint(&mut r)?;
                        r.expect(":")?;
                        let n = env.typed(
                            &r.expr()?,
                            if linear.contains(&axis) {
                                ParameterType::Length
                            } else {
                                ParameterType::Angle
                            },
                        )?;
                        if !ranges.get(&axis).is_some_and(|s| s.contains(&n))
                            || coords.insert(axis, n).is_some()
                        {
                            return Err(r
                                .error("invalid pose coordinate")
                                .with_kind(ErrorKind::Model));
                        }
                        if !r.take(",") {
                            break;
                        }
                    }
                    r.expect("]")?;
                    poses.insert(id.clone(), coords);
                    pose_spans.insert(id.clone(), stmt_start);
                }
                _ => return Err(r.error("unsupported assembly statement")),
            }
            id
        };
        if !names.insert(id) {
            return Err(r
                .error("duplicate assembly name")
                .with_kind(ErrorKind::Model));
        }
    }
    r.skip();
    if !r.is_empty() {
        return Err(r.error("expected nonempty complete assembly"));
    }
    if uses.iter().all(|u| u.copies == 0) {
        return Err(r
            .error("expected nonempty complete assembly")
            .with_kind(ErrorKind::Model));
    }
    if overrides
        .keys()
        .any(|key| !parameters.iter().any(|p| p.name == *key))
    {
        return Err(Error::model("unknown assembly parameter"));
    }
    // Validate follower coupling and derived limits for every declared pose.
    for (pose_name, coords) in &poses {
        let span = pose_spans.get(pose_name).copied();
        resolve_joint_coordinates(&joints, coords, Some(pose_name), span)?;
    }
    Ok(Plan {
        relationships,
        relationship_spans,
        checks,
        version: doc.version,
        parameters,
        name,
        uses,
        frames,
        joints,
        poses,
    })
}
fn v(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}
fn arr(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
#[derive(Clone)]
struct Instance {
    relationships: Relationships,
    uses_facets: bool,
    has_component_pmi: bool,
    sets: BTreeMap<String, Vec<Frame>>,
    solid: Brep,
    /// Leaf component solids for nested assemblies (empty for a direct `.part`).
    leaves: BTreeMap<String, Brep>,
    frames: Frames,
    checks: Vec<CheckResult>,
    /// Per-instance placement descriptors for hierarchical STEP export and colour/explode rendering.
    placed_parts: Vec<LeafPart>,
    mass_entries: Vec<ComponentMass>,
    mech: mech_audit::MechAuditData,
}
fn compose(base: &Frame, offset: Option<&Frame>) -> Frame {
    let Some(f) = offset else { return base.clone() };
    let x = v(base.x);
    let z = v(base.z);
    let y = z.cross(x);
    let rotate = |p: [f64; 3]| x * p[0] + y * p[1] + z * p[2];
    Frame {
        origin: arr(v(base.origin) + rotate(f.origin)),
        x: arr(rotate(f.x)),
        z: arr(rotate(f.z)),
    }
}
impl Instance {
    fn place_at(
        &mut self,
        source: &Frame,
        target: &Frame,
        j: &Joint,
        angle: f64,
        travel: f64,
    ) -> Result<()> {
        let source = compose(source, j.offset_b.as_ref());
        let target = compose(target, j.offset_a.as_ref());
        let x = v(source.x);
        let z = v(source.z);
        let y = z.cross(x);
        let tz = v(target.z);
        let tx = v(target.x);
        let (sin, cos) = angle.to_radians().sin_cos();
        let a = tx * cos + tz.cross(tx) * sin;
        let c = if j.same { tz } else { -tz };
        let b = c.cross(a);
        let rotate = |p: Vec3| a * p.dot(x) + b * p.dot(y) + c * p.dot(z);
        let delta = v(target.origin) + tz * travel - rotate(v(source.origin));
        let matrix = std::array::from_fn(|i| {
            std::array::from_fn(|k| {
                let mut axis = [0.; 3];
                axis[k] = 1.;
                arr(rotate(v(axis)))[i]
            })
        });
        let step = Transform::rigid(matrix, delta).map_err(|e| Error::kernel(e.to_string()))?;
        let joint_axis = {
            let len = tz.norm();
            (len.is_finite() && len > 1e-9).then_some(tz * (1.0 / len))
        };
        self.solid
            .transform_similar(matrix, delta)
            .map_err(|e| Error::kernel(e.to_string()))?;
        for leaf in self.leaves.values_mut() {
            leaf.transform_similar(matrix, delta)
                .map_err(|e| Error::kernel(e.to_string()))?;
        }
        for leaf in &mut self.placed_parts {
            leaf.transform = compose_transform(step, leaf.transform)?;
            if let Some(ref mut ps) = leaf.placed_solid {
                ps.transform_similar(matrix, delta)
                    .map_err(|e| Error::kernel(e.to_string()))?;
            }
            if let Some(ref mut ax) = leaf.joint_axis {
                *ax = step.vector(*ax);
            } else {
                leaf.joint_axis = joint_axis;
            }
        }
        for f in self
            .frames
            .values_mut()
            .chain(self.sets.values_mut().flatten())
        {
            f.origin = arr(rotate(v(f.origin)) + delta);
            f.x = arr(rotate(v(f.x)));
            f.z = arr(rotate(v(f.z)));
        }
        mech_audit::transform_mass_entries(&mut self.mass_entries, |p| arr(rotate(v(p)) + delta));
        self.mech.transform_rigid(matrix, delta, rotate)?;
        Ok(())
    }

    fn insert_leaves_into(&self, prefix: &str, out: &mut BTreeMap<String, Brep>) {
        if self.leaves.is_empty() {
            out.insert(prefix.to_owned(), self.solid.clone());
        } else {
            for (k, b) in &self.leaves {
                out.insert(format!("{prefix}.{k}"), b.clone());
            }
        }
    }
}

enum PlacementStep {
    Single {
        id: String,
        joint: Option<Joint>,
        source_key: Option<String>,
        proto: Instance,
    },
    FrameSetCopies {
        id: String,
        joint: Joint,
        source_key: String,
        proto: Instance,
    },
}

struct PlacedPose {
    relationships: Relationships,
    frames: Frames,
    sets: BTreeMap<String, Vec<Frame>>,
    components: BTreeSet<String>,
    placed: BTreeMap<String, Brep>,
    leaves: BTreeMap<String, Brep>,
    placed_parts: Vec<LeafPart>,
    mass_entries: Vec<ComponentMass>,
    mech: mech_audit::MechAuditData,
    solid: Option<Brep>,
}

struct PreparedAssembly {
    plan: Plan,
    steps: Vec<PlacementStep>,
    uses_facets: bool,
    has_component_pmi: bool,
}

impl PreparedAssembly {
    fn place_at(
        &self,
        resolved_joints: &BTreeMap<String, (f64, f64)>,
        build_combined: bool,
        need_placed_geometry: bool,
    ) -> Result<PlacedPose> {
        let mut relationships = Relationships::new();
        let mut frames = self.plan.frames.clone();
        let mut sets = BTreeMap::<String, Vec<Frame>>::new();
        let mut components = BTreeSet::new();
        let mut placed = BTreeMap::new();
        let mut leaves = BTreeMap::new();
        let mut placed_parts = Vec::new();
        let mut mass_entries = Vec::new();
        let mut mech = mech_audit::MechAuditData::default();
        let mut solid = build_combined.then(Brep::new);

        for step in &self.steps {
            match step {
                PlacementStep::FrameSetCopies {
                    id,
                    joint,
                    source_key,
                    proto,
                } => {
                    let (angle, travel) = resolved_joints
                        .get(&joint.name)
                        .copied()
                        .unwrap_or((joint.angle, joint.travel));
                    let source = proto.frames[source_key].clone();
                    let targets = sets[&joint.parent].clone();
                    for (idx, target) in targets.iter().enumerate() {
                        let mut copy = proto.clone();
                        copy.place_at(&source, target, joint, angle, travel)
                            .map_err(|e| e.with_byte(joint.span))?;
                        let copy_id = format!("{id}[{idx}]");
                        for (fk, f) in copy.frames.clone() {
                            frames.insert(format!("{copy_id}.{fk}"), f);
                        }
                        components.insert(copy_id.clone());
                        inherit(&mut relationships, &copy_id, copy.relationships.clone());
                        if need_placed_geometry {
                            copy.insert_leaves_into(&copy_id, &mut leaves);
                        }
                        if let Some(ref mut combined) = solid {
                            mass_entries.extend(mech_audit::prefix_mass_entries(
                                copy.mass_entries,
                                &copy_id,
                            ));
                            mech.record_joint(
                                joint,
                                target,
                                &copy_id,
                                format!("{}[{idx}]", joint.name),
                                travel,
                            );
                            mech.insert_component(&copy_id, &copy.solid, copy.mech);
                            combined.append(&copy.solid);
                            collect_placed_leaves(
                                &mut placed_parts,
                                &copy_id,
                                copy.placed_parts,
                                &copy.solid,
                            );
                        }
                        if need_placed_geometry {
                            placed.insert(copy_id, copy.solid);
                        }
                    }
                }
                PlacementStep::Single {
                    id,
                    joint,
                    source_key,
                    proto,
                } => {
                    let mut instance = proto.clone();
                    if let (Some(j), Some(skey)) = (joint, source_key) {
                        let (angle, travel) = resolved_joints
                            .get(&j.name)
                            .copied()
                            .unwrap_or((j.angle, j.travel));
                        let source = instance.frames[skey].clone();
                        let target = frames[&j.parent].clone();
                        instance
                            .place_at(&source, &target, j, angle, travel)
                            .map_err(|e| e.with_byte(j.span))?;
                        if solid.is_some() {
                            mech.record_joint(j, &target, id, j.name.clone(), travel);
                        }
                    }
                    for (k, f) in instance.frames.clone() {
                        frames.insert(format!("{id}.{k}"), f);
                    }
                    for (k, v) in instance.sets.clone() {
                        sets.insert(format!("{id}.{k}"), v);
                    }
                    components.insert(id.clone());
                    inherit(&mut relationships, id, instance.relationships.clone());
                    if need_placed_geometry {
                        instance.insert_leaves_into(id, &mut leaves);
                    }
                    if let Some(ref mut combined) = solid {
                        mass_entries
                            .extend(mech_audit::prefix_mass_entries(instance.mass_entries, id));
                        mech.insert_component(id, &instance.solid, instance.mech);
                        combined.append(&instance.solid);
                        collect_placed_leaves(
                            &mut placed_parts,
                            id,
                            instance.placed_parts,
                            &instance.solid,
                        );
                    }
                    if need_placed_geometry {
                        placed.insert(id.clone(), instance.solid);
                    }
                }
            }
        }

        for (name, rel) in &self.plan.relationships {
            relationships.insert(name.clone(), rel.clone());
        }

        Ok(PlacedPose {
            relationships,
            frames,
            sets,
            components,
            placed,
            leaves,
            placed_parts,
            mass_entries,
            mech,
            solid,
        })
    }

    fn verify_threaded(&self, pose: &PlacedPose) -> Result<()> {
        for (name, rel) in &self.plan.relationships {
            if let Relationship::Threaded {
                fastener,
                recipient,
            } = rel
            {
                let rel_span = self.plan.relationship_spans.get(name).copied();
                mech_audit::verify_threaded(
                    name,
                    fastener,
                    recipient,
                    &pose.components,
                    &pose.placed,
                )
                .map_err(|e| e.with_byte_opt(rel_span))?;
            }
        }
        Ok(())
    }

    fn verify_pin_slots(&self, pose: &PlacedPose) -> Result<()> {
        for (name, rel) in &self.plan.relationships {
            if let Relationship::PinSlot {
                slot,
                pin,
                same_way,
            } = rel
            {
                let rel_span = self.plan.relationship_spans.get(name).copied();
                pin_slot::verify(
                    &pose.frames,
                    &pose.placed,
                    &pose.leaves,
                    slot,
                    pin,
                    *same_way,
                )
                .map_err(|e| {
                    e.context(format!("pin_slot {name}"))
                        .with_byte_opt(rel_span)
                })?;
            }
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn run_sweep_check(
        &self,
        axes: &[SweepAxis],
        base_overrides: &BTreeMap<String, f64>,
        explicit_steps: Option<usize>,
        check_name: String,
        check_kind: &str,
        span: Option<usize>,
        also_check_clearances: bool,
    ) -> Result<(CheckResult, Vec<CollisionPair>)> {
        let fail_prefix = if check_kind == "kinematic_sweep" {
            "kinematic_sweep"
        } else {
            "no_collisions(sweep)"
        };
        // Strip explicit follower keys from the base pose so swept drivers recompute
        // dependent followers cleanly (unswept drivers stay intact and recompute identically).
        let mut clean_base = base_overrides.clone();
        for j in &self.plan.joints {
            if j.follower.is_some() {
                clean_base.remove(&j.name);
            }
        }
        let samples = build_sweep_samples(axes, &clean_base, explicit_steps, span)?;
        let total = samples.len();
        for sample in &samples {
            let coord_desc = format_sweep_coords(axes, sample);
            let resolved = match resolve_joint_coordinates(&self.plan.joints, sample, None, span) {
                Ok(r) => r,
                Err(e) => {
                    return Ok((
                        CheckResult {
                            name: check_name,
                            kind: check_kind.into(),
                            passed: false,
                            measured: None,
                            limit: None,
                            unit: None,
                            detail: format!(
                                "{fail_prefix} failed at {coord_desc}: {}",
                                e.message()
                            ),
                            location_mm: None,
                            byte: span,
                        },
                        Vec::new(),
                    ));
                }
            };
            let posed = self.place_at(&resolved, false, true)?;
            if let Err(e) = self.verify_pin_slots(&posed) {
                return Ok((
                    CheckResult {
                        name: check_name,
                        kind: check_kind.into(),
                        passed: false,
                        measured: None,
                        limit: None,
                        unit: None,
                        detail: format!("{fail_prefix} failed at {coord_desc}: {}", e.message()),
                        location_mm: None,
                        byte: span,
                    },
                    Vec::new(),
                ));
            }
            let found = detect_leaf_collisions(&posed.leaves, span)?;
            if !found.is_empty() {
                let prefix = format!("{fail_prefix} failed at {coord_desc}");
                let detail = format_collisions_detail(&prefix, &found);
                let loc = Some(found[0].location_mm);
                return Ok((
                    CheckResult {
                        name: check_name,
                        kind: check_kind.into(),
                        passed: false,
                        measured: None,
                        limit: None,
                        unit: None,
                        detail,
                        location_mm: loc,
                        byte: span,
                    },
                    found,
                ));
            }
            if also_check_clearances {
                for chk in &self.plan.checks {
                    if let Check::Clearance(a, b, min, cspan) = chk {
                        let c_res = check_clearance(a, b, *min, *cspan, &posed.leaves, None)?;
                        if !c_res.passed {
                            return Ok((
                                CheckResult {
                                    name: check_name,
                                    kind: check_kind.into(),
                                    passed: false,
                                    measured: c_res.measured,
                                    limit: c_res.limit,
                                    unit: c_res.unit,
                                    detail: format!(
                                        "{fail_prefix} failed at {coord_desc}: {}",
                                        c_res.detail
                                    ),
                                    location_mm: c_res.location_mm,
                                    byte: span.or(Some(*cspan)),
                                },
                                Vec::new(),
                            ));
                        }
                    }
                }
            }
        }
        Ok((
            CheckResult {
                name: check_name,
                kind: check_kind.into(),
                passed: true,
                measured: Some(total as f64),
                limit: None,
                unit: Some("poses".into()),
                detail: format!("no component collisions detected across {total} sweep poses"),
                location_mm: None,
                byte: span,
            },
            Vec::new(),
        ))
    }

    fn verify_extra_poses(
        &self,
        active_pose: Option<&str>,
        checks: &mut Vec<CheckResult>,
        collisions: &mut Vec<CollisionPair>,
    ) -> Result<()> {
        let mut extra_poses: Vec<(String, BTreeMap<String, f64>)> = Vec::new();
        if active_pose.is_some() {
            extra_poses.push(("default".to_owned(), BTreeMap::new()));
        }
        for (pose_name, coords) in &self.plan.poses {
            if active_pose != Some(pose_name.as_str()) {
                extra_poses.push((pose_name.clone(), coords.clone()));
            }
        }
        let follower_set: BTreeSet<&str> = self
            .plan
            .joints
            .iter()
            .filter(|j| j.follower.is_some())
            .map(|j| j.name.as_str())
            .collect();
        let has_checks = !self.plan.checks.is_empty();
        for (pose_name, coords) in extra_poses {
            let resolved =
                resolve_joint_coordinates(&self.plan.joints, &coords, Some(&pose_name), None)?;
            let posed = self.place_at(&resolved, false, true)?;
            if let Err(e) = self.verify_pin_slots(&posed) {
                checks.push(CheckResult {
                    name: format!("[pose: {pose_name}] pin_slot"),
                    kind: "pin_slot".into(),
                    passed: false,
                    measured: None,
                    limit: None,
                    unit: None,
                    detail: format!("pose '{pose_name}': {}", e.message()),
                    location_mm: None,
                    byte: e.location().byte,
                });
                continue;
            }
            if !has_checks {
                checks.push(CheckResult {
                    name: format!("[pose: {pose_name}] valid"),
                    kind: "pose".into(),
                    passed: true,
                    measured: None,
                    limit: None,
                    unit: None,
                    detail: format!("pose '{pose_name}' valid"),
                    location_mm: None,
                    byte: None,
                });
            } else {
                for check in &self.plan.checks {
                    match check {
                        Check::NoCollisions(span) => {
                            let (res, found) =
                                check_no_collisions_static(*span, &posed.leaves, Some(&pose_name))?;
                            push_unique_collisions(collisions, &found);
                            checks.push(res);
                        }
                        Check::Clearance(a, b, min, span) => {
                            let res = check_clearance(
                                a,
                                b,
                                *min,
                                *span,
                                &posed.leaves,
                                Some(&pose_name),
                            )?;
                            checks.push(res);
                        }
                        Check::NoCollisionsSweep { axes, span } => {
                            // Always verify exact static collisions at this pose's coordinates.
                            let (res, found) =
                                check_no_collisions_static(*span, &posed.leaves, Some(&pose_name))?;
                            push_unique_collisions(collisions, &found);
                            checks.push(res);
                            // If this pose differs from the active pose on any non-follower axis
                            // outside the sweep list, also re-sweep the declared sweep axes under
                            // this pose's base configuration.
                            let sweep_set: BTreeSet<&str> =
                                axes.iter().map(|a| a.axis.as_str()).collect();
                            let active_coords = active_pose.and_then(|n| self.plan.poses.get(n));
                            let overrides_outside_sweep = coords
                                .keys()
                                .chain(active_coords.into_iter().flat_map(|m| m.keys()))
                                .any(|k| {
                                    !sweep_set.contains(k.as_str())
                                        && !follower_set.contains(k.as_str())
                                        && coords.get(k) != active_coords.and_then(|m| m.get(k))
                                });
                            if overrides_outside_sweep {
                                let cname = format!(
                                    "[pose: {pose_name}] no_collisions(sweep: [{}])",
                                    format_sweep_spec(axes)
                                );
                                let (mut sres, sfound) = self.run_sweep_check(
                                    axes,
                                    &coords,
                                    None,
                                    cname,
                                    "no_collisions",
                                    Some(*span),
                                    false,
                                )?;
                                sres.detail = format!("pose '{pose_name}': {}", sres.detail);
                                push_unique_collisions(collisions, &sfound);
                                checks.push(sres);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    fn evaluate(
        &self,
        options: &AssemblyOptions,
        need_leaves_in_instance: bool,
    ) -> Result<(Instance, Vec<CollisionPair>)> {
        let active_overrides = lookup_pose_overrides(&self.plan.poses, options.pose.as_deref())?;
        let active_resolved = resolve_joint_coordinates(
            &self.plan.joints,
            &active_overrides,
            options.pose.as_deref(),
            None,
        )?;
        let need_placed_geometry = need_leaves_in_instance
            || !self.plan.checks.is_empty()
            || self.plan.relationships.values().any(|r| {
                matches!(
                    r,
                    Relationship::PinSlot { .. } | Relationship::Threaded { .. }
                )
            })
            || options.check_all_poses
            || options.sweep_steps.is_some();

        let active_pose = self.place_at(&active_resolved, true, need_placed_geometry)?;
        self.verify_pin_slots(&active_pose)?;
        self.verify_threaded(&active_pose)?;

        let mut checks = Vec::new();
        let mut collisions = Vec::new();

        for check in &self.plan.checks {
            match check {
                Check::NoCollisions(span) => {
                    let (res, found) =
                        check_no_collisions_static(*span, &active_pose.leaves, None)?;
                    push_unique_collisions(&mut collisions, &found);
                    checks.push(res);
                }
                Check::Clearance(a, b, min, span) => {
                    let res = check_clearance(a, b, *min, *span, &active_pose.leaves, None)?;
                    checks.push(res);
                }
                Check::NoCollisionsSweep { axes, span } => {
                    let name = format!("no_collisions(sweep: [{}])", format_sweep_spec(axes));
                    let (res, found) = self.run_sweep_check(
                        axes,
                        &active_overrides,
                        None,
                        name,
                        "no_collisions",
                        Some(*span),
                        false,
                    )?;
                    push_unique_collisions(&mut collisions, &found);
                    checks.push(res);
                }
            }
        }

        if options.check_all_poses {
            self.verify_extra_poses(options.pose.as_deref(), &mut checks, &mut collisions)?;
        }

        if let Some(steps) = options.sweep_steps {
            if !(2..=128).contains(&steps) {
                return Err(Error::model("sweep_steps must be between 2 and 128"));
            }
            let axes = bounded_driver_axes(&self.plan.joints);
            if axes.is_empty() {
                checks.push(CheckResult {
                    name: format!("kinematic_sweep(steps: {steps})"),
                    kind: "kinematic_sweep".into(),
                    passed: true,
                    measured: Some(0.0),
                    limit: None,
                    unit: Some("poses".into()),
                    detail: "no bounded non-follower joints to sweep".into(),
                    location_mm: None,
                    byte: None,
                });
            } else {
                let (res, found) = self.run_sweep_check(
                    &axes,
                    &active_overrides,
                    Some(steps),
                    format!("kinematic_sweep(steps: {steps})"),
                    "kinematic_sweep",
                    None,
                    true,
                )?;
                push_unique_collisions(&mut collisions, &found);
                checks.push(res);
            }
        }

        let inst = Instance {
            relationships: active_pose.relationships,
            uses_facets: self.uses_facets,
            has_component_pmi: self.has_component_pmi,
            solid: active_pose.solid.expect("combined solid requested"),
            leaves: if need_leaves_in_instance {
                active_pose.leaves
            } else {
                BTreeMap::new()
            },
            frames: active_pose.frames,
            sets: active_pose.sets,
            checks,
            placed_parts: active_pose.placed_parts,
            mass_entries: active_pose.mass_entries,
            mech: active_pose.mech,
        };
        Ok((inst, collisions))
    }
}

struct Loader<'a> {
    root: &'a Path,
    stack: BTreeSet<PathBuf>,
    remaining: usize,
    max_import_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
}
impl Loader<'_> {
    fn load(&mut self, u: &Use) -> Result<Instance> {
        if self.remaining == 0 || self.stack.len() > 12 {
            return Err(Error::model("assembly size limit").with_byte(u.span));
        }
        self.remaining = self
            .remaining
            .checked_sub(u.copies)
            .ok_or_else(|| Error::model("component count limit").with_byte(u.span))?;
        let ext = if u.nested { ".asm" } else { ".part" };
        if !validate_sibling_name(&u.file, &[ext]) {
            return Err(Error::io("expected sibling component").with_byte(u.span));
        }
        let (path, _) = resolve_sibling_file(
            self.root,
            &u.file,
            true,
            Some(1_048_576),
            "invalid component",
        )
        .map_err(|e| e.with_file(&u.file))?;
        if !self.stack.insert(path.clone()) {
            return Err(Error::model("cyclic component").with_file(&u.file));
        }
        let text = fs::read_to_string(&path).map_err(|e| Error::from(e).with_file(&u.file))?;
        let mut result = if u.nested {
            let sub = parse(&text, &u.params).map_err(|e| e.in_file(&u.file, &text))?;
            let inst = self.solve(sub).map_err(|e| e.in_file(&u.file, &text))?;
            if let Some(failed) = inst.checks.iter().find(|c| !c.passed) {
                return Err(Error::model(failed.detail.clone())
                    .with_byte_opt(failed.byte)
                    .in_file(&u.file, &text));
            }
            inst
        } else {
            let part = crate::parse(&text).map_err(|e| e.in_file(&u.file, &text))?;
            let compile_opts = crate::CompileOptions {
                max_import_bytes: self.max_import_bytes,
                max_stl_triangles: self.max_stl_triangles,
            };
            let compiled = compile_component(&part, &u.params, &path, compile_opts)
                .map_err(|e| e.in_file(&u.file, &text))?;
            let has_component_pmi = !compiled.model().pmi.is_empty();
            let (m, solid) = compiled.into_parts();
            let color = m
                .metadata
                .color
                .as_deref()
                .and_then(crate::render::parse_color_rgb);
            let source_hash = coordinate::fnv64_hex(text.as_bytes());
            let leaf = LeafPart {
                rel_id: String::new(),
                proto_key: PrototypeKey {
                    source_key: format!("{}:{source_hash}", path.to_string_lossy()),
                    params_key: canonical_overrides_key(&u.params),
                    mirrors: Vec::new(),
                },
                proto_name: m.name.clone(),
                proto_solid: Arc::new(solid.clone()),
                color,
                transform: Transform::IDENTITY,
                placed_solid: None,
                joint_axis: None,
            };
            let entry = mech_audit::component_mass_from_part(&m, &solid);
            Instance {
                relationships: Relationships::new(),
                uses_facets: m.uses_facets(),
                has_component_pmi,
                solid,
                leaves: BTreeMap::new(),
                frames: m.frames,
                sets: m.frame_sets,
                checks: Vec::new(),
                placed_parts: vec![leaf],
                mass_entries: vec![entry],
                mech: mech_audit::MechAuditData::default(),
            }
        };
        if let Some(plane) = u.mirror {
            let n = v(plane.world([0., 0.], 1.));
            let reflect = |p: [f64; 3]| arr(v(p) - n * (2. * v(p).dot(n)));
            let refl_matrix = [
                reflect([1., 0., 0.]),
                reflect([0., 1., 0.]),
                reflect([0., 0., 1.]),
            ];
            result
                .solid
                .transform_similar(refl_matrix, Vec3::ZERO)
                .map_err(|e| Error::kernel(e.to_string()).with_file(&u.file))?;
            for leaf in result.leaves.values_mut() {
                leaf.transform_similar(refl_matrix, Vec3::ZERO)
                    .map_err(|e| Error::kernel(e.to_string()).with_file(&u.file))?;
            }
            for f in result
                .frames
                .values_mut()
                .chain(result.sets.values_mut().flatten())
            {
                f.origin = reflect(f.origin);
                f.x = reflect(f.x);
                f.z = reflect(f.z);
            }
            mirror_instance_leaves(&mut result, plane, &u.file)?;
            mech_audit::transform_mass_entries(&mut result.mass_entries, reflect);
            result.mech.mirror(refl_matrix, reflect, &u.file)?;
        }
        for (key, group) in &result.sets {
            for (i, f) in group.iter().enumerate() {
                result.frames.insert(format!("{key}[{i}]"), f.clone());
            }
        }
        self.stack.remove(&path);
        Ok(result)
    }

    fn prepare(&mut self, plan: Plan) -> Result<PreparedAssembly> {
        let mut components = BTreeSet::new();
        let mut known_frames: BTreeSet<String> = plan.frames.keys().cloned().collect();
        let mut known_sets: BTreeMap<String, usize> = BTreeMap::new();
        let mut joints = BTreeMap::new();
        for j in &plan.joints {
            let j_span = j.span;
            let (id, _) = j
                .child
                .split_once('.')
                .ok_or_else(|| Error::model("expected child.frame").with_byte(j_span))?;
            if joints.insert(id.to_string(), j.clone()).is_some() {
                return Err(Error::model("multiple joints drive a component").with_byte(j_span));
            }
        }
        let mut pending = vec![];
        for u in &plan.uses {
            if u.copies == 0 {
                joints.remove(&u.id);
                continue;
            }
            if (0..u.copies).any(|i| joints.contains_key(&format!("{}[{i}]", u.id))) {
                for i in 0..u.copies {
                    let mut item = u.clone();
                    item.id = format!("{}[{i}]", u.id);
                    item.copies = 1;
                    if !joints.contains_key(&item.id) {
                        return Err(Error::model("missing indexed joint").with_byte(u.span));
                    }
                    pending.push(item);
                }
            } else {
                pending.push(u.clone());
            }
        }
        let mut grounded = false;
        let mut uses_facets = false;
        let mut has_component_pmi = false;
        let mut steps = Vec::with_capacity(pending.len());
        // A tree without a world joint is anchored at its first declared component.
        while !pending.is_empty() {
            let i = pending
                .iter()
                .position(|u| match joints.get(&u.id) {
                    Some(j) => {
                        known_frames.contains(&j.parent) || known_sets.contains_key(&j.parent)
                    }
                    None => !grounded && !joints.values().any(|j| !j.parent.contains('.')),
                })
                .ok_or_else(|| {
                    let span = pending
                        .first()
                        .and_then(|u| joints.get(&u.id).map(|j| j.span).or(Some(u.span)));
                    Error::model("unresolved frame, disconnected component or cyclic joint")
                        .with_byte_opt(span)
                })?;
            let u = pending.remove(i);
            let proto = self.load(&u)?;
            uses_facets |= proto.uses_facets;
            has_component_pmi |= proto.has_component_pmi;
            if let Some(j) = joints.remove(&u.id) {
                let key = j.child.split_once('.').unwrap().1.to_owned();
                if !proto.frames.contains_key(&key) {
                    return Err(
                        Error::model(format!("unknown frame {}", j.child)).with_byte(j.span)
                    );
                }
                if let Some(&target_len) = known_sets.get(&j.parent) {
                    if target_len != u.copies {
                        return Err(
                            Error::model("wrong number of copies for joint").with_byte(j.span)
                        );
                    }
                    for idx in 0..u.copies {
                        for fk in proto.frames.keys() {
                            known_frames.insert(format!("{}[{idx}].{fk}", u.id));
                        }
                        components.insert(format!("{}[{idx}]", u.id));
                    }
                    steps.push(PlacementStep::FrameSetCopies {
                        id: u.id,
                        joint: j,
                        source_key: key,
                        proto,
                    });
                    grounded = true;
                    continue;
                }
                if u.copies != 1 {
                    return Err(Error::model("copies require a frame set").with_byte(u.span));
                }
                grounded = true;
                for fk in proto.frames.keys() {
                    known_frames.insert(format!("{}.{fk}", u.id));
                }
                for (sk, sv) in &proto.sets {
                    known_sets.insert(format!("{}.{sk}", u.id), sv.len());
                }
                components.insert(u.id.clone());
                steps.push(PlacementStep::Single {
                    id: u.id,
                    joint: Some(j),
                    source_key: Some(key),
                    proto,
                });
            } else {
                if u.copies != 1 {
                    return Err(Error::model("copies require a parent joint").with_byte(u.span));
                }
                grounded = true;
                for fk in proto.frames.keys() {
                    known_frames.insert(format!("{}.{fk}", u.id));
                }
                for (sk, sv) in &proto.sets {
                    known_sets.insert(format!("{}.{sk}", u.id), sv.len());
                }
                components.insert(u.id.clone());
                steps.push(PlacementStep::Single {
                    id: u.id,
                    joint: None,
                    source_key: None,
                    proto,
                });
            }
        }
        if let Some((_, j)) = joints.into_iter().next() {
            return Err(Error::model("unknown joint component").with_byte(j.span));
        }
        for (name, rel) in &plan.relationships {
            let rel_span = plan.relationship_spans.get(name).copied();
            match rel {
                Relationship::Motor { drive, driven } => {
                    if !components.contains(drive) || !components.contains(driven) {
                        return Err(Error::model(format!(
                            "motor {name} requires two placed components"
                        ))
                        .with_byte_opt(rel_span));
                    }
                }
                Relationship::Threaded {
                    fastener,
                    recipient,
                } => {
                    let root = |id: &str| -> Result<String> {
                        let group = format!("{id}[");
                        if !components.contains(id)
                            && !components.iter().any(|k| k.starts_with(&group))
                        {
                            return Err(Error::model(format!("unknown fit component {id}"))
                                .with_byte_opt(rel_span));
                        }
                        Ok(id.split('[').next().unwrap().to_owned())
                    };
                    if root(fastener)? == root(recipient)? {
                        return Err(Error::model(format!(
                            "fit {name} requires distinct components"
                        ))
                        .with_byte_opt(rel_span));
                    }
                }
                Relationship::PinSlot { .. } => {}
            }
        }
        Ok(PreparedAssembly {
            plan,
            steps,
            uses_facets,
            has_component_pmi,
        })
    }

    fn solve(&mut self, plan: Plan) -> Result<Instance> {
        let prepared = self.prepare(plan)?;
        let (inst, _) = prepared.evaluate(&AssemblyOptions::default(), true)?;
        Ok(inst)
    }
}
pub fn compile_assembly(source: &str, path: &Path) -> Result<Assembly> {
    compile_assembly_with(source, path, &BTreeMap::new())
}
pub fn compile_assembly_with(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
) -> Result<Assembly> {
    compile_assembly_with_options(source, path, overrides, crate::CompileOptions::default())
}

pub fn compile_assembly_with_options(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    options: crate::CompileOptions,
) -> Result<Assembly> {
    let asm_opts = AssemblyOptions {
        max_import_bytes: options.max_import_bytes,
        max_stl_triangles: options.max_stl_triangles,
        ..Default::default()
    };
    compile_assembly_pose(source, path, overrides, &asm_opts)
}

/// Compile an assembly in a specific pose (with optional multi-pose and sweep
/// verification), returning an error if any declared check fails.
pub fn compile_assembly_pose(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    options: &AssemblyOptions,
) -> Result<Assembly> {
    compile_assembly_inner(source, path, overrides, true, options)
        .map_err(|e| e.resolve_byte(source))
}

/// Compile an assembly without short-circuiting on failing `check` statements
/// so callers can inspect all pass/fail results in `assembly.checks`.
pub fn compile_assembly_report(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
) -> Result<Assembly> {
    compile_assembly_report_with_options(source, path, overrides, crate::CompileOptions::default())
}

/// Compile an assembly with explicit [`crate::CompileOptions`] without
/// short-circuiting on failing `check` statements.
pub fn compile_assembly_report_with_options(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    options: crate::CompileOptions,
) -> Result<Assembly> {
    let asm_opts = AssemblyOptions {
        max_import_bytes: options.max_import_bytes,
        max_stl_triangles: options.max_stl_triangles,
        ..Default::default()
    };
    compile_assembly_pose_report(source, path, overrides, &asm_opts)
}

/// Compile an assembly with explicit [`AssemblyOptions`] (named pose activation,
/// `--pose all`, or kinematic sweeps) without short-circuiting on failing checks.
pub fn compile_assembly_pose_report(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    options: &AssemblyOptions,
) -> Result<Assembly> {
    compile_assembly_inner(source, path, overrides, false, options)
        .map_err(|e| e.resolve_byte(source))
}

fn compile_assembly_inner(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    enforce_checks: bool,
    options: &AssemblyOptions,
) -> Result<Assembly> {
    let plan = parse(source, &numeric_overrides(overrides))?;
    let version = plan.version;
    let parameters = plan.parameters.clone();
    let poses = plan.poses.clone();
    let (root, stack) = match path.canonicalize() {
        Ok(canon) if canon.is_dir() => (canon, BTreeSet::new()),
        Ok(canon) => {
            let root = canon
                .parent()
                .ok_or_else(|| Error::io("missing assembly directory"))?
                .to_path_buf();
            (root, BTreeSet::from([canon]))
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            let parent = match path.parent() {
                Some(p) if !p.as_os_str().is_empty() => p,
                _ => Path::new("."),
            };
            let root = parent.canonicalize()?;
            (root, BTreeSet::new())
        }
        Err(e) => return Err(e.into()),
    };
    let name = plan.name.clone();
    let mut loader = Loader {
        root: &root,
        stack,
        remaining: 128,
        max_import_bytes: options.max_import_bytes,
        max_stl_triangles: options.max_stl_triangles,
    };
    let prepared = loader.prepare(plan)?;
    let (
        Instance {
            relationships,
            solid,
            frames,
            uses_facets,
            has_component_pmi,
            checks,
            placed_parts,
            mass_entries,
            mech,
            ..
        },
        collisions,
    ) = prepared.evaluate(options, false)?;
    if enforce_checks && let Some(failed) = checks.iter().find(|c| !c.passed) {
        return Err(Error::model(failed.detail.clone()).with_byte_opt(failed.byte));
    }
    let (prototypes, instances) = finalize_prototypes_and_instances(placed_parts);
    let bb = measure::bbox(&solid);
    let mass = measure::mass_properties(&solid);
    let measurements = Measurements {
        dimensions: arr(bb.max - bb.min),
        bbox_min: arr(bb.min),
        bbox_max: arr(bb.max),
        volume: mass.volume,
        centroid: arr(mass.centre),
        solids: crate::audit::outer_solid_count(&solid),
        diameters: vec![],
    };
    if !mass.volume.is_finite() || mass.volume <= 0. {
        return Err(Error::model("invalid assembled volume"));
    }
    let mut cylinders = vec![];
    for i in solid.face_ids() {
        if let Surface::Cylinder(c) = &solid.face(i).surface {
            let z = c.frame.z;
            let p = c.frame.origin;
            let q = p - z * p.dot(z);
            cylinders.push([c.radius, z.x, z.y, z.z, q.x, q.y, q.z]);
        }
    }
    let faces = solid.face_ids().count();
    let mass_summary = mech_audit::compute_assembly_mass(mass_entries);
    Ok(Assembly {
        relationships,
        version,
        parameters,
        uses_facets,
        has_component_pmi,
        poses,
        active_pose: options.pose.clone(),
        collisions,
        name,
        frames,
        mass_g: mass_summary.mass_g,
        center_of_mass_mm: mass_summary.center_of_mass_mm,
        mass: mass_summary,
        solid,
        mech,
        faces,
        cylinders,
        measurements,
        checks,
        prototypes,
        instances,
    })
}
