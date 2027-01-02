//! Static poses, multi-pose activation, and kinematic sweeps. A joint maps a child
//! attachment frame onto an already positioned parent frame. Solids are never fused
//! at a joint.
mod closure;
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
use closure::{JointPose, StepLocalFrames, joint_rigid_transform, solve_loop_closures};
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
    Pressed {
        a: String,
        b: String,
    },
    PinSlot {
        slot: String,
        pin: String,
        same_way: bool,
    },
    Revolute {
        a: String,
        b: String,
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
            Relationship::Pressed { a, b } => (a, b),
            Relationship::PinSlot { slot, pin, .. } => (slot, pin),
            Relationship::Revolute { a, b, .. } => (a, b),
            Relationship::Motor { drive, driven } => (drive, driven),
        };
        for endpoint in [a, b] {
            *endpoint = format!("{prefix}.{endpoint}");
        }
        out.insert(format!("{prefix}.{name}"), rel);
    }
}

/// Declarative physical property attached to a movable assembly joint coordinate (#328).
#[derive(Clone, Debug, PartialEq)]
pub struct PhysicsDecl {
    pub name: String,
    pub target: String,
    pub kind: PhysicsKind,
}

/// Kind and canonical SI/mm-deg parameters of a [`PhysicsDecl`].
#[derive(Clone, Debug, PartialEq)]
pub enum PhysicsKind {
    /// Holding friction: `holds` in `N` (linear joint) or `Nm` (angular joint).
    Friction { holds: f64, unit: String },
    /// Linear or torsional spring: `rate` in `N/mm` (linear) or `Nm/deg` (angular),
    /// optional `rest` in `mm` or `deg`, optional `preload` in `N` or `Nm`.
    Spring {
        rate: f64,
        rate_unit: String,
        rest: Option<f64>,
        preload: Option<f64>,
        preload_unit: Option<String>,
    },
}
type PhysicsMap = BTreeMap<String, PhysicsDecl>;
fn inherit_physics(out: &mut PhysicsMap, prefix: &str, child: PhysicsMap) {
    for (name, mut decl) in child {
        decl.name = format!("{prefix}.{}", decl.name);
        decl.target = format!("{prefix}.{}", decl.target);
        out.insert(format!("{prefix}.{name}"), decl);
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
    solid_colors: Vec<Option<[f64; 3]>>,
    face_colors: Vec<(springrep::topo::FaceId, [f64; 3])>,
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
    solid_colors: Vec<Option<[f64; 3]>>,
    face_colors: Vec<(springrep::topo::FaceId, [f64; 3])>,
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
            solid_colors: leaf.solid_colors,
            face_colors: leaf.face_colors,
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
    /// Declarative physical properties (`physics <id> = friction(...) / spring(...)`),
    /// including inherited entries from nested sub-assemblies.
    pub physics: PhysicsMap,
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
    /// Non-fatal build warnings emitted while compiling component `.part`s (e.g. forced STEP edge refits).
    warnings: Vec<String>,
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
    /// Non-fatal build warnings collected from compiled component `.part`s (such as forced STEP
    /// import edge refits or air-cut notices), prefixed with each component's file location.
    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }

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
                    solid_colors: inst
                        .solid_colors
                        .iter()
                        .map(|c| c.map(crate::render::rgb01_to_255))
                        .collect(),
                    face_colors: inst
                        .face_colors
                        .iter()
                        .map(|&(fid, c)| (fid, crate::render::rgb01_to_255(c)))
                        .collect(),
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
    fn solid_names(&self) -> Vec<Option<String>> {
        let mut names = Vec::new();
        for inst in &self.instances {
            let count = crate::audit::outer_solid_count(&inst.solid);
            if count == 1 {
                names.push(Some(inst.id.clone()));
            } else if count > 1 {
                for k in 0..count {
                    names.push(Some(format!("{}[{k}]", inst.id)));
                }
            }
        }
        names
    }

    fn fit_exempt_solid_pairs(&self) -> BTreeSet<(usize, usize)> {
        let has_fit = self.relationships.values().any(|r| {
            matches!(
                r,
                Relationship::Threaded { .. } | Relationship::Pressed { .. }
            )
        });
        if !has_fit || self.instances.len() < 2 {
            return BTreeSet::new();
        }
        let mut solid_to_inst: Vec<usize> = Vec::new();
        for (inst_idx, inst) in self.instances.iter().enumerate() {
            let count = crate::audit::outer_solid_count(&inst.solid);
            for _ in 0..count {
                solid_to_inst.push(inst_idx);
            }
        }
        let mut inst_pair_exempt: BTreeMap<(usize, usize), bool> = BTreeMap::new();
        let mut exempt = BTreeSet::new();
        for i in 0..solid_to_inst.len() {
            for j in (i + 1)..solid_to_inst.len() {
                let ia = solid_to_inst[i];
                let ib = solid_to_inst[j];
                if ia == ib {
                    continue;
                }
                let key = if ia < ib { (ia, ib) } else { (ib, ia) };
                let is_ex = *inst_pair_exempt.entry(key).or_insert_with(|| {
                    let a = &self.instances[key.0];
                    let b = &self.instances[key.1];
                    mech_audit::is_fit_exempt_pair(
                        &a.id,
                        &a.solid,
                        &b.id,
                        &b.solid,
                        &self.relationships,
                    )
                });
                if is_ex {
                    exempt.insert((i, j));
                }
            }
        }
        exempt
    }

    pub fn measure_min_wall(&self) -> Option<crate::WallMeasurement> {
        let names = self.solid_names();
        crate::audit::measure_min_wall_named(&self.solid, Some(&names))
    }
    pub fn topology(&self) -> crate::TopologySummary {
        let names = self.solid_names();
        crate::audit::topology_of_named(&self.solid, Some(&names))
    }
    pub fn audit(&self, options: &crate::AuditOptions) -> crate::AuditReport {
        let names = self.solid_names();
        let exempt = self.fit_exempt_solid_pairs();
        let ctx = crate::audit::AuditContext {
            solid_names: Some(&names),
            fit_exempt_pairs: Some(&exempt),
        };
        let mut report = crate::audit::audit_brep_with_context(
            &self.solid,
            None,
            None,
            || self.export_step().ok().map(String::into_bytes),
            false,
            &ctx,
            options,
        );
        let mech_warnings = mech_audit::audit_assembly_mechanics(&self.mech, &self.relationships);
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
    free: bool,
    angle: f64,
    travel: f64,
    travel_x: f64,
    travel_y: f64,
    explicit_at_x: bool,
    limit: Option<RangeInclusive<f64>>,
    axial_limit: Option<RangeInclusive<f64>>,
    limit_x: Option<RangeInclusive<f64>>,
    limit_y: Option<RangeInclusive<f64>>,
    follower: Option<FollowerRule>,
    pitch: Option<f64>,
    span: usize,
}
impl Joint {
    pub(super) fn default_pose(&self) -> JointPose {
        JointPose {
            angle: self.angle,
            travel: self.travel,
            travel_x: self.travel_x,
            travel_y: self.travel_y,
        }
    }
}

#[derive(Clone)]
enum PendingPhysicsSpec {
    Friction {
        holds: crate::eval::Value,
    },
    Spring {
        rate: crate::eval::Value,
        rest: Option<crate::eval::Value>,
        preload: Option<crate::eval::Value>,
    },
}

#[derive(Clone)]
struct PendingPhysics {
    name: String,
    target: String,
    spec: PendingPhysicsSpec,
    span: usize,
}

fn finalize_physics_decl(
    name: String,
    target: String,
    is_linear: bool,
    spec: PendingPhysicsSpec,
    span: usize,
) -> Result<PhysicsDecl> {
    let kind = match spec {
        PendingPhysicsSpec::Friction { holds } => {
            if is_linear {
                let val = holds.for_force_n().map_err(|e| e.with_byte(span))?;
                PhysicsKind::Friction {
                    holds: val,
                    unit: "N".into(),
                }
            } else {
                let val = holds.for_torque_nm().map_err(|e| e.with_byte(span))?;
                PhysicsKind::Friction {
                    holds: val,
                    unit: "Nm".into(),
                }
            }
        }
        PendingPhysicsSpec::Spring {
            rate,
            rest,
            preload,
        } => {
            let (rate_val, rate_unit) = if is_linear {
                (
                    rate.for_linear_stiffness_n_per_mm()
                        .map_err(|e| e.with_byte(span))?,
                    "N/mm".into(),
                )
            } else {
                (
                    rate.for_angular_stiffness_nm_per_deg()
                        .map_err(|e| e.with_byte(span))?,
                    "Nm/deg".into(),
                )
            };
            let rest_val = match rest {
                Some(rv) => {
                    let ptype = if is_linear {
                        ParameterType::Length
                    } else {
                        ParameterType::Angle
                    };
                    Some(rv.for_kind(ptype).map_err(|e| e.with_byte(span))?)
                }
                None => None,
            };
            let (preload_val, preload_unit) = match preload {
                Some(pv) => {
                    if is_linear {
                        (
                            Some(pv.for_force_n().map_err(|e| e.with_byte(span))?),
                            Some("N".into()),
                        )
                    } else {
                        (
                            Some(pv.for_torque_nm().map_err(|e| e.with_byte(span))?),
                            Some("Nm".into()),
                        )
                    }
                }
                None => (None, None),
            };
            PhysicsKind::Spring {
                rate: rate_val,
                rate_unit,
                rest: rest_val,
                preload: preload_val,
                preload_unit,
            }
        }
    };
    Ok(PhysicsDecl { name, target, kind })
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
    NoCollisionsSweep {
        axes: Vec<SweepAxis>,
        span: usize,
        auto_all: bool,
    },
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
    relationships: &Relationships,
    span: Option<usize>,
) -> Result<Vec<CollisionPair>> {
    let boxes: Vec<(&String, &Brep, Aabb)> = leaves
        .iter()
        .map(|(id, b)| (id, b, measure::bbox(b)))
        .collect();
    let mut collisions = Vec::new();
    for (i, (a, body_a, x)) in boxes.iter().enumerate() {
        for (b, body_b, y) in &boxes[i + 1..] {
            if mech_audit::is_fit_exempt_pair(a, body_a, b, body_b, relationships) {
                continue;
            }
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
    relationships: &Relationships,
    pose_label: Option<&str>,
) -> Result<(CheckResult, Vec<CollisionPair>)> {
    let found = detect_leaf_collisions(leaves, relationships, Some(span))?;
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
) -> Result<BTreeMap<String, JointPose>> {
    let mut coords: BTreeMap<String, f64> = BTreeMap::new();
    let mut resolved: BTreeMap<String, JointPose> = BTreeMap::new();
    let pose_suffix = pose_label.map_or(String::new(), |p| format!(" in pose '{p}'"));

    for j in joints {
        let turn = matches!(j.kind, "revolute" | "cylindrical" | "planar" | "pin_slot");
        let slide = j.kind == "prismatic";
        let axial = j.kind == "cylindrical";
        let has_x = matches!(j.kind, "planar" | "pin_slot");
        let has_y = j.kind == "planar";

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
        let travel_x = if has_x {
            let x_key = format!("{}.x", j.name);
            explicit_overrides
                .get(&x_key)
                .copied()
                .unwrap_or(j.travel_x)
        } else {
            j.travel_x
        };
        let travel_y = if has_y {
            let y_key = format!("{}.y", j.name);
            explicit_overrides
                .get(&y_key)
                .copied()
                .unwrap_or(j.travel_y)
        } else {
            j.travel_y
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
        if let Some(ref range) = j.limit_x
            && has_x
            && !range.contains(&travel_x)
        {
            return Err(
                Error::model(format!("joint '{}' outside limits{pose_suffix}", j.name))
                    .with_byte_opt(span.or(Some(j.span))),
            );
        }
        if let Some(ref range) = j.limit_y
            && has_y
            && !range.contains(&travel_y)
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
        if has_x {
            coords.insert(format!("{}.x", j.name), travel_x);
        }
        if has_y {
            coords.insert(format!("{}.y", j.name), travel_y);
        }
        resolved.insert(
            j.name.clone(),
            JointPose {
                angle,
                travel,
                travel_x,
                travel_y,
            },
        );
    }

    Ok(resolved)
}

fn bounded_driver_axes(plan: &Plan, steps: &[PlacementStep]) -> Vec<SweepAxis> {
    let passive = closure::passive_loop_coordinates(plan, steps);
    collect_bounded_driver_axes(&plan.joints, &passive)
}

fn collect_bounded_driver_axes(joints: &[Joint], passive: &BTreeSet<String>) -> Vec<SweepAxis> {
    let mut axes = Vec::new();
    for j in joints {
        let turn = matches!(j.kind, "revolute" | "cylindrical" | "planar" | "pin_slot");
        let slide = j.kind == "prismatic";
        let axial = j.kind == "cylindrical";
        let has_x = matches!(j.kind, "planar" | "pin_slot");
        let has_y = j.kind == "planar";
        if turn
            && j.follower.is_none()
            && !passive.contains(&j.name)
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
            && !passive.contains(&j.name)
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
            let axis = format!("{}.z", j.name);
            if !passive.contains(&axis) {
                axes.push(SweepAxis {
                    axis,
                    lo: *r.start(),
                    hi: *r.end(),
                    linear: true,
                    explicit_range: false,
                });
            }
        }
        if has_x
            && let Some(ref r) = j.limit_x
            && r.start().is_finite()
            && r.end().is_finite()
        {
            let axis = format!("{}.x", j.name);
            if !passive.contains(&axis) {
                axes.push(SweepAxis {
                    axis,
                    lo: *r.start(),
                    hi: *r.end(),
                    linear: true,
                    explicit_range: false,
                });
            }
        }
        if has_y
            && let Some(ref r) = j.limit_y
            && r.start().is_finite()
            && r.end().is_finite()
        {
            let axis = format!("{}.y", j.name);
            if !passive.contains(&axis) {
                axes.push(SweepAxis {
                    axis,
                    lo: *r.start(),
                    hi: *r.end(),
                    linear: true,
                    explicit_range: false,
                });
            }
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
    auto_all: bool,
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
        if auto_all {
            let per_axis = (MAX_SWEEP_POSES / axes.len().max(1)).max(2);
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
    relationship_values: BTreeMap<String, f64>,
    physics: PhysicsMap,
    pending_physics: Vec<PendingPhysics>,
    checks: Vec<Check>,
    version: crate::LanguageVersion,
    parameters: Vec<Parameter>,
    name: String,
    uses: Vec<Use>,
    frames: Frames,
    joints: Vec<Joint>,
    poses: BTreeMap<String, BTreeMap<String, f64>>,
    pose_raw_coords: BTreeMap<String, BTreeMap<String, crate::eval::Value>>,
    pose_spans: BTreeMap<String, usize>,
    coord_ranges: BTreeMap<String, RangeInclusive<f64>>,
    coord_linear: BTreeSet<String>,
    coord_followers: BTreeSet<String>,
}
fn parse_range(r: &mut Reader, env: &Env, kind: ParameterType) -> Result<RangeInclusive<f64>> {
    let mut low = r.expr()?;
    r.expect("..")?;
    let high = r.expr()?;
    crate::parser::apply_range_unit(&mut low, &high);
    let a = env.typed(&low, kind)?;
    let b = env.typed(&high, kind)?;
    Ok(a..=b)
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
    let planar = !axial && !slide && r.take("planar");
    let pin_slot = !axial && !slide && !planar && r.take("pin_slot");
    let (mut offset_a, mut offset_b) = (None, None);
    let (mut follows, mut ratio, mut per_turn) = (None, None, None);
    let mut motor = None;
    let mut pitch = None;
    let mut travel = 0.;
    let mut travel_x = 0.;
    let mut travel_y = 0.;
    let mut explicit_at_x = false;
    let mut axial_limit = None;
    let mut limit_x = None;
    let mut limit_y = None;
    let (turn, kind) = if axial {
        (true, "cylindrical")
    } else if slide {
        (false, "prismatic")
    } else if planar {
        (true, "planar")
    } else if pin_slot {
        (true, "pin_slot")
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
    let mut is_free = false;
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
            "motor" if kind == "revolute" => motor = Some(endpoint(r)?),
            "same_way" => {
                same = r.take("true");
                if !same {
                    r.expect("false")?;
                }
            }
            "free" if turn || slide => {
                is_free = r.take("true");
                if !is_free {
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
                axial_limit = Some(parse_range(r, env, ParameterType::Length)?);
            }
            "at_z" | "at" if (axial && key == "at_z") || (slide && key == "at") => {
                travel = env.typed(&r.expr()?, ParameterType::Length)?
            }
            "limit_x" if planar || pin_slot => {
                limit_x = Some(parse_range(r, env, ParameterType::Length)?);
            }
            "at_x" if planar || pin_slot => {
                travel_x = env.typed(&r.expr()?, ParameterType::Length)?;
                explicit_at_x = true;
            }
            "limit_y" if planar => {
                limit_y = Some(parse_range(r, env, ParameterType::Length)?);
            }
            "at_y" if planar => {
                travel_y = env.typed(&r.expr()?, ParameterType::Length)?;
            }
            "limit" if turn => {
                limit = Some(parse_range(r, env, ParameterType::Angle)?);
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
    let unbounded = || f64::NEG_INFINITY..=f64::INFINITY;
    if turn {
        positions.insert(id.into(), angle);
        ranges.insert(id.into(), limit.clone().unwrap_or_else(unbounded));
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
        ranges.insert(key, axial_limit.clone().unwrap_or_else(unbounded));
    }
    if planar || pin_slot {
        let x_key = format!("{id}.x");
        positions.insert(x_key.clone(), travel_x);
        linear.insert(x_key.clone());
        ranges.insert(x_key, limit_x.clone().unwrap_or_else(unbounded));
    }
    if planar {
        let y_key = format!("{id}.y");
        positions.insert(y_key.clone(), travel_y);
        linear.insert(y_key.clone());
        ranges.insert(y_key, limit_y.clone().unwrap_or_else(unbounded));
    }
    if axial_limit
        .as_ref()
        .is_some_and(|range| !range.contains(&travel))
        || limit.as_ref().is_some_and(|range| !range.contains(&angle))
        || limit_x
            .as_ref()
            .is_some_and(|range| !range.contains(&travel_x))
        || limit_y
            .as_ref()
            .is_some_and(|range| !range.contains(&travel_y))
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
        free: is_free,
        angle,
        travel,
        travel_x,
        travel_y,
        explicit_at_x,
        limit,
        axial_limit,
        limit_x,
        limit_y,
        follower: follower_rule,
        pitch,
        span: 0,
    })
}
fn parse(s: &str, overrides: &Overrides) -> Result<Plan> {
    parse_with_components(s, overrides, None, &BTreeMap::new())
}

fn parse_with_components(
    s: &str,
    overrides: &Overrides,
    root: Option<&Path>,
    component_overrides: &BTreeMap<String, ComponentOverride>,
) -> Result<Plan> {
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
    let mut pose_raw_coords: BTreeMap<String, BTreeMap<String, crate::eval::Value>> =
        BTreeMap::new();
    let mut pose_spans = BTreeMap::new();
    let mut env = Env::default();
    let mut parameters = vec![];
    let mut relationships = Relationships::new();
    let mut relationship_spans = BTreeMap::new();
    let mut relationship_values = BTreeMap::new();
    let mut physics = PhysicsMap::new();
    let mut pending_physics = Vec::new();
    let mut nested_uses = BTreeSet::new();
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
                    let mut empty_sweep = false;
                    if r.take("sweep") {
                        r.expect(":")?;
                        r.expect("[")?;
                        if !r.take("]") {
                            if doc.version == crate::LanguageVersion::V2 {
                                return Err(r.error("Partdown 2 collision sweep requires an empty list"));
                            }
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
                                    let range = parse_range(&mut r, &env, ptype)?;
                                    let (lo, hi) = (*range.start(), *range.end());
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
                        } else {
                            // Deferred post-parse expansion via `bounded_driver_axes(&joints)`
                            // so movable joints declared after `check no_collisions(sweep: [])`
                            // are also included.
                            empty_sweep = true;
                        }
                    }
                    r.expect(")")?;
                    if empty_sweep {
                        Check::NoCollisionsSweep {
                            axes: Vec::new(),
                            span: stmt_start,
                            auto_all: true,
                        }
                    } else if sweep_axes.is_empty() {
                        Check::NoCollisions(stmt_start)
                    } else {
                        Check::NoCollisionsSweep {
                            axes: sweep_axes,
                            span: stmt_start,
                            auto_all: false,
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
                "fit" => {
                    let fit_kind = r.ident()?;
                    r.expect("(")?;
                    let a = endpoint(&mut r)?;
                    r.expect(",")?;
                    let b = endpoint(&mut r)?;
                    let relation = match fit_kind {
                        "threaded" => {
                            if r.take(",") {
                                r.expect("pitch")?;
                                r.expect(":")?;
                                let p = env.typed(&r.expr()?, ParameterType::Length)?;
                                if !p.is_finite() || p <= 0. {
                                    return Err(r
                                        .error(
                                            "threaded fit pitch must be a positive finite length",
                                        )
                                        .with_kind(ErrorKind::Model));
                                }
                                relationship_values.insert(id.clone(), p);
                            }
                            Relationship::Threaded {
                                fastener: a,
                                recipient: b,
                            }
                        }
                        "pressed" => {
                            if r.take(",") {
                                r.expect("by")?;
                                r.expect(":")?;
                                let delta = env.typed(&r.expr()?, ParameterType::Length)?;
                                if !delta.is_finite() || delta <= 0. {
                                    return Err(r
                                        .error("pressed fit interference 'by' must be a positive finite length")
                                        .with_kind(ErrorKind::Model));
                                }
                                relationship_values.insert(id.clone(), delta);
                            }
                            Relationship::Pressed { a, b }
                        }
                        _ => return Err(r.error("expected threaded or pressed fit")),
                    };
                    r.expect(")")?;
                    relationships.insert(id.clone(), relation);
                    relationship_spans.insert(id.clone(), stmt_start);
                }
                "close" => {
                    let close_kind = if r.take("revolute") {
                        "revolute"
                    } else if r.take("pin_slot") {
                        "pin_slot"
                    } else {
                        return Err(r.error("expected 'revolute' or 'pin_slot'"));
                    };
                    r.expect("(")?;
                    let a = endpoint(&mut r)?;
                    r.expect(",")?;
                    let b = endpoint(&mut r)?;
                    let mut same_way = false;
                    let mut seen_same_way = false;
                    while r.take(",") {
                        let key = r.ident()?;
                        r.expect(":")?;
                        match key {
                            "same_way" if !seen_same_way => {
                                seen_same_way = true;
                                same_way = match r.ident()? {
                                    "true" => true,
                                    "false" => false,
                                    _ => return Err(r.error("expected boolean same_way")),
                                };
                            }
                            _ => return Err(r.error("unsupported or duplicate closure option")),
                        }
                    }
                    r.expect(")")?;
                    let relation = if close_kind == "revolute" {
                        Relationship::Revolute { a, b, same_way }
                    } else {
                        Relationship::PinSlot {
                            slot: a,
                            pin: b,
                            same_way,
                        }
                    };
                    relationships.insert(id.clone(), relation);
                    relationship_spans.insert(id.clone(), stmt_start);
                }
                "physics" => {
                    let is_friction = r.take("friction");
                    let is_spring = !is_friction && r.take("spring");
                    if !is_friction && !is_spring {
                        return Err(r.error("expected 'friction' or 'spring'"));
                    }
                    r.expect("(")?;
                    let target = endpoint(&mut r)?;
                    let mut fields = BTreeSet::new();
                    let spec = if is_friction {
                        let mut holds = None;
                        while r.take(",") {
                            let key = r.ident()?;
                            if !fields.insert(key) {
                                return Err(r.error("duplicate physics option"));
                            }
                            r.expect(":")?;
                            match key {
                                "holds" => holds = Some(env.argument(&r.expr()?)?),
                                _ => return Err(r.error("unsupported friction option")),
                            }
                        }
                        r.expect(")")?;
                        let holds = holds.ok_or_else(|| {
                            r.error("friction requires 'holds'")
                                .with_kind(ErrorKind::Model)
                        })?;
                        PendingPhysicsSpec::Friction { holds }
                    } else {
                        let mut rate = None;
                        let mut rest = None;
                        let mut preload = None;
                        while r.take(",") {
                            let key = r.ident()?;
                            if !fields.insert(key) {
                                return Err(r.error("duplicate physics option"));
                            }
                            r.expect(":")?;
                            match key {
                                "rate" | "k" | "stiffness" => {
                                    if rate.is_some() {
                                        return Err(r.error("duplicate spring rate option"));
                                    }
                                    rate = Some(env.argument(&r.expr()?)?);
                                }
                                "rest" => rest = Some(env.argument(&r.expr()?)?),
                                "preload" => preload = Some(env.argument(&r.expr()?)?),
                                _ => return Err(r.error("unsupported spring option")),
                            }
                        }
                        r.expect(")")?;
                        let rate = rate.ok_or_else(|| {
                            r.error("spring requires 'rate'")
                                .with_kind(ErrorKind::Model)
                        })?;
                        PendingPhysicsSpec::Spring {
                            rate,
                            rest,
                            preload,
                        }
                    };
                    if ranges.contains_key(&target) {
                        if followers.contains(&target) {
                            return Err(Error::model(format!(
                                "physics '{id}' cannot target follower joint '{target}'; target its driver joint instead"
                            ))
                            .with_byte(stmt_start));
                        }
                        let decl = finalize_physics_decl(
                            id.clone(),
                            target.clone(),
                            linear.contains(&target),
                            spec,
                            stmt_start,
                        )?;
                        physics.insert(id.clone(), decl);
                    } else if let Some((prefix, _)) = target.split_once('.')
                        && nested_uses.contains(prefix.split('[').next().unwrap_or(prefix))
                    {
                        pending_physics.push(PendingPhysics {
                            name: id.clone(),
                            target,
                            spec,
                            span: stmt_start,
                        });
                    } else {
                        return Err(Error::model(format!(
                            "physics '{id}' target '{target}' requires a declared movable joint coordinate"
                        ))
                        .with_byte(stmt_start));
                    }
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
                    if nested {
                        nested_uses.insert(id.clone());
                    }
                    let usage = Use {
                        id: id.clone(),
                        file,
                        nested,
                        copies: copies.unwrap_or(1),
                        params,
                        mirror,
                        span: stmt_start,
                    };
                    if let Some(root) = root
                        && !nested
                    {
                        let root = root.to_path_buf();
                        let file = usage.file.clone();
                        let component = coordinate::match_override(
                            &usage,
                            component_overrides,
                            &mut BTreeSet::new(),
                        )
                        .cloned();
                        let indexed_override = (0..usage.copies).any(|index| {
                            component_overrides.contains_key(&format!("{id}[{index}]"))
                        });
                        let mut params = usage.params.clone();
                        if let Some(ov) = &component
                            && ov.compiled.is_some()
                            && params.is_empty()
                        {
                            params = numeric_overrides(&ov.compiled_overrides);
                        }
                        env.defer_component_scalars(id.clone(), move || {
                            if indexed_override {
                                return Err(Error::model("scalar reference to component with indexed overrides is ambiguous"));
                            }
                            if !validate_sibling_name(&file, &[".part"]) {
                                return Err(Error::io("expected sibling component"));
                            }
                            if component.as_ref().is_some_and(|ov| ov.is_assembly) {
                                return Err(Error::model(
                                    "component override has mismatched document kind",
                                ));
                            }
                            crate::eval::component_scalars(
                                &root,
                                &file,
                                component.as_ref().map(|ov| ov.source.as_str()),
                                &params,
                            )
                        });
                    }
                    uses.push(usage);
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
                    let mut raw_coords = BTreeMap::new();
                    loop {
                        let axis = endpoint(&mut r)?;
                        r.expect(":")?;
                        if let Some(range) = ranges.get(&axis) {
                            let val = env.argument(&r.expr()?)?;
                            let ptype = if linear.contains(&axis) {
                                ParameterType::Length
                            } else {
                                ParameterType::Angle
                            };
                            let n = val.for_kind(ptype).map_err(|e| e.with_byte(stmt_start))?;
                            if !range.contains(&n) || coords.insert(axis.clone(), n).is_some() {
                                return Err(r
                                    .error("invalid pose coordinate")
                                    .with_kind(ErrorKind::Model));
                            }
                            raw_coords.insert(axis, val);
                        } else if let Some((prefix, _)) = axis.split_once('.')
                            && nested_uses.contains(prefix.split('[').next().unwrap_or(prefix))
                        {
                            let val = env.argument(&r.expr()?)?;
                            let n = val.as_f64();
                            if !n.is_finite() || coords.insert(axis.clone(), n).is_some() {
                                return Err(r
                                    .error("invalid pose coordinate")
                                    .with_kind(ErrorKind::Model));
                            }
                            raw_coords.insert(axis, val);
                        } else {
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
                    pose_raw_coords.insert(id.clone(), raw_coords);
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
    // Expand deferred empty `check no_collisions(sweep: [])` against all declared
    // bounded movable driver joints (or static `no_collisions()` when zero exist).
    let auto_axes = collect_bounded_driver_axes(&joints, &BTreeSet::new());
    for chk in &mut checks {
        if let Check::NoCollisionsSweep {
            axes,
            span,
            auto_all: true,
        } = chk
        {
            if doc.version == crate::LanguageVersion::V2
                && (joints.iter().any(|joint| joint.kind != "fixed")
                    || uses.iter().any(|item| item.nested && item.copies != 0))
            {
                return Err(Error::model(
                    "Partdown 2 empty collision sweep requires fixed joints and direct parts",
                )
                .with_byte(*span));
            }
            if auto_axes.is_empty() {
                *chk = Check::NoCollisions(*span);
            } else {
                *axes = auto_axes.clone();
            }
        }
    }
    // Validate top-level follower coupling and derived limits for every declared pose.
    for (pose_name, coords) in &poses {
        let span = pose_spans.get(pose_name).copied();
        let top_only: BTreeMap<String, f64> = coords
            .iter()
            .filter(|(k, _)| ranges.contains_key(*k))
            .map(|(k, &v)| (k.clone(), v))
            .collect();
        resolve_joint_coordinates(&joints, &top_only, Some(pose_name), span)?;
    }
    Ok(Plan {
        relationships,
        relationship_spans,
        relationship_values,
        physics,
        pending_physics,
        checks,
        version: doc.version,
        parameters,
        name,
        uses,
        frames,
        joints,
        poses,
        pose_raw_coords,
        pose_spans,
        coord_ranges: ranges,
        coord_linear: linear,
        coord_followers: followers,
    })
}
fn v(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}
fn arr(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
pub(super) fn format_component_warnings(
    file: &str,
    source: &str,
    warnings: &[crate::BuildWarning],
) -> Vec<String> {
    warnings
        .iter()
        .map(|w| {
            let pos = w.byte.and_then(|b| {
                crate::Error::model("")
                    .with_byte(b)
                    .location()
                    .resolve_line_col(source)
            });
            if let Some((line, col)) = pos {
                format!("{file}:{line}:{col}: {}", w.message)
            } else {
                format!("{file}: {}", w.message)
            }
        })
        .collect()
}

pub(super) fn push_unique_strings(dst: &mut Vec<String>, items: &[String]) {
    for w in items {
        if !dst.contains(w) {
            dst.push(w.clone());
        }
    }
}

#[derive(Clone)]
struct Instance {
    relationships: Relationships,
    physics: PhysicsMap,
    uses_facets: bool,
    has_component_pmi: bool,
    warnings: Vec<String>,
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
fn apply_mirror_and_sets(
    mut result: Instance,
    mirror: Option<Plane>,
    file: &str,
) -> Result<Instance> {
    if let Some(plane) = mirror {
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
            .map_err(|e| Error::kernel(e.to_string()).with_file(file))?;
        for leaf in result.leaves.values_mut() {
            leaf.transform_similar(refl_matrix, Vec3::ZERO)
                .map_err(|e| Error::kernel(e.to_string()).with_file(file))?;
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
        mirror_instance_leaves(&mut result, plane, file)?;
        mech_audit::transform_mass_entries(&mut result.mass_entries, reflect);
        result.mech.mirror(refl_matrix, reflect, file)?;
    }
    for (key, group) in &result.sets {
        for (i, f) in group.iter().enumerate() {
            result.frames.insert(format!("{key}[{i}]"), f.clone());
        }
    }
    Ok(result)
}
impl Instance {
    fn place_at(
        &mut self,
        source: &Frame,
        target: &Frame,
        j: &Joint,
        jp: JointPose,
        reversed: bool,
    ) -> Result<()> {
        let (step, joint_axis) = joint_rigid_transform(source, target, j, jp, reversed)?;
        let matrix = step.r;
        let delta = step.t;
        let rotate = |p: Vec3| mul_mat_vec(matrix, p);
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

#[derive(Clone)]
struct NestedAssemblyProto {
    prepared: Arc<PreparedAssembly>,
    file: String,
    source: String,
    mirror: Option<Plane>,
}

enum PlacementStep {
    Single {
        id: String,
        joint: Option<Joint>,
        source_key: Option<String>,
        reversed: bool,
        parent_step: Option<usize>,
        proto: Instance,
        nested: Option<NestedAssemblyProto>,
    },
    FrameSetCopies {
        id: String,
        copies: usize,
        joint: Joint,
        source_key: String,
        parent_step: Option<usize>,
        proto: Instance,
        nested: Option<NestedAssemblyProto>,
    },
}

impl PlacementStep {
    fn id(&self) -> &str {
        match self {
            Self::Single { id, .. } | Self::FrameSetCopies { id, .. } => id,
        }
    }

    fn joint(&self) -> Option<&Joint> {
        match self {
            Self::Single { joint, .. } => joint.as_ref(),
            Self::FrameSetCopies { joint, .. } => Some(joint),
        }
    }

    fn parent_step(&self) -> Option<usize> {
        match self {
            Self::Single { parent_step, .. } | Self::FrameSetCopies { parent_step, .. } => {
                *parent_step
            }
        }
    }

    fn nested(&self) -> Option<&NestedAssemblyProto> {
        match self {
            Self::Single { nested, .. } | Self::FrameSetCopies { nested, .. } => nested.as_ref(),
        }
    }
}

fn split_overrides(
    plan: &Plan,
    overrides: &BTreeMap<String, f64>,
) -> (
    BTreeMap<String, f64>,
    BTreeMap<String, BTreeMap<String, f64>>,
) {
    let mut top = BTreeMap::new();
    let mut sub: BTreeMap<String, BTreeMap<String, f64>> = BTreeMap::new();
    for (k, &val) in overrides {
        if plan.coord_ranges.contains_key(k) {
            top.insert(k.clone(), val);
        } else if let Some((child, rest)) = k.split_once('.') {
            sub.entry(child.to_owned())
                .or_default()
                .insert(rest.to_owned(), val);
        } else {
            top.insert(k.clone(), val);
        }
    }
    (top, sub)
}

fn endpoint_component(ep: &str) -> Option<&str> {
    ep.split_once('.').map(|(c, _)| c)
}

/// Reserve at most one component for implicit identity placement. With no
/// explicit anchor, preserve the first undriven component convention. With
/// explicit assembly/world anchors, the first declared undriven single instance
/// may be a separate native root; do not ground later disconnected uses.
fn implicit_root_candidate(pending: &[Use], joints: &[Joint]) -> Option<String> {
    let undriven = |u: &&Use| {
        !joints
            .iter()
            .any(|j| endpoint_component(&j.child) == Some(u.id.as_str()))
    };
    let has_world_anchor = joints
        .iter()
        .any(|j| endpoint_component(&j.parent).is_none());
    let root = if has_world_anchor {
        pending
            .first()
            .filter(|u| u.copies == 1 && !u.id.contains('['))
            .filter(undriven)
    } else {
        pending.iter().find(undriven)
    };
    root.map(|u| u.id.clone())
}

/// Choose the next component and optional joint from the bidirectional placement tree:
/// 1. Forward joint from an already known frame or frame set to a pending child component.
/// 2. Reversed joint from an already known child frame to a pending single-copy parent component.
/// 3. Ground the reserved implicit root only if no explicit joint can place it first.
fn pick_next_placement(
    pending: &[Use],
    remaining_joints: &[Joint],
    known_frames: &BTreeSet<String>,
    known_sets: &BTreeMap<String, usize>,
    implicit_root: Option<&str>,
) -> Option<(usize, Option<(usize, bool)>)> {
    // Priority 1: forward joint (parent known -> child pending).
    for (ui, u) in pending.iter().enumerate() {
        if let Some(ji) = remaining_joints.iter().position(|j| {
            endpoint_component(&j.child) == Some(u.id.as_str())
                && (known_frames.contains(&j.parent) || known_sets.contains_key(&j.parent))
        }) {
            return Some((ui, Some((ji, false))));
        }
    }
    // Priority 2: reversed joint (child known -> single-copy parent pending).
    for (ui, u) in pending.iter().enumerate() {
        if u.copies != 1 {
            continue;
        }
        if let Some(ji) = remaining_joints.iter().position(|j| {
            endpoint_component(&j.parent) == Some(u.id.as_str()) && known_frames.contains(&j.child)
        }) {
            return Some((ui, Some((ji, true))));
        }
    }
    // Priority 3: native placement is a fallback only for the reserved root.
    implicit_root.and_then(|id| pending.iter().position(|u| u.id == id).map(|ui| (ui, None)))
}

struct PlacedPose {
    relationships: Relationships,
    physics: PhysicsMap,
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
    warnings: Vec<String>,
}

fn parse_indexed_component_id(comp_id: &str) -> (&str, Option<usize>) {
    if let Some(body) = comp_id.strip_suffix(']')
        && let Some((base, idx_str)) = body.rsplit_once('[')
        && let Ok(idx) = idx_str.parse::<usize>()
    {
        return (base, Some(idx));
    }
    (comp_id, None)
}

impl PreparedAssembly {
    fn find_nested_for(&self, comp_id: &str) -> Option<&NestedAssemblyProto> {
        // Exact match for `Single { id }` (covers both plain single components and
        // indexed-joint expanded components whose `id` is literally `"arms[0]"`).
        if let Some(step) = self
            .steps
            .iter()
            .find(|s| matches!(s, PlacementStep::Single { id, .. } if id == comp_id))
        {
            return step.nested();
        }
        // Strict match for `FrameSetCopies { id, copies, .. }`: allow either the group
        // name (`"arms"`) or an in-bounds index (`"arms[idx]"` with `idx < copies`).
        let (base, idx_opt) = parse_indexed_component_id(comp_id);
        for step in &self.steps {
            if let PlacementStep::FrameSetCopies {
                id, copies, nested, ..
            } = step
            {
                if comp_id == id {
                    return nested.as_ref();
                }
                if let Some(idx) = idx_opt
                    && base == id
                    && idx < *copies
                {
                    return nested.as_ref();
                }
            }
        }
        None
    }

    fn resolve_physics_target(&self, coord: &str, name: &str, span: usize) -> Result<bool> {
        if self.plan.coord_ranges.contains_key(coord) {
            if self.plan.coord_followers.contains(coord) {
                return Err(Error::model(format!(
                    "physics '{name}' cannot target follower joint '{coord}'; target its driver joint instead"
                ))
                .with_byte(span));
            }
            return Ok(self.plan.coord_linear.contains(coord));
        }
        if let Some((child, rest)) = coord.split_once('.')
            && let Some(nested) = self.find_nested_for(child)
        {
            return nested.prepared.resolve_physics_target(rest, name, span);
        }
        Err(Error::model(format!(
            "physics '{name}' target '{coord}' requires a declared movable joint coordinate"
        ))
        .with_byte(span))
    }

    fn validate_pose_override_raw(
        &self,
        raw_coords: &BTreeMap<String, crate::eval::Value>,
        pose_label: Option<&str>,
        span: Option<usize>,
    ) -> Result<()> {
        let mut top_numeric = BTreeMap::new();
        let mut sub_raw: BTreeMap<String, BTreeMap<String, crate::eval::Value>> = BTreeMap::new();
        for (coord, &val) in raw_coords {
            if let Some(range) = self.plan.coord_ranges.get(coord) {
                let ptype = if self.plan.coord_linear.contains(coord) {
                    ParameterType::Length
                } else {
                    ParameterType::Angle
                };
                let n = val.for_kind(ptype).map_err(|e| e.with_byte_opt(span))?;
                if !range.contains(&n) {
                    return Err(
                        Error::model(format!("pose coordinate '{coord}' outside limits"))
                            .with_byte_opt(span),
                    );
                }
                top_numeric.insert(coord.clone(), n);
            } else if let Some((child, rest)) = coord.split_once('.') {
                if self.find_nested_for(child).is_none() {
                    return Err(Error::model(format!("invalid pose coordinate '{coord}'"))
                        .with_byte_opt(span));
                }
                sub_raw
                    .entry(child.to_owned())
                    .or_default()
                    .insert(rest.to_owned(), val);
            } else {
                return Err(
                    Error::model(format!("invalid pose coordinate '{coord}'")).with_byte_opt(span)
                );
            }
        }
        resolve_joint_coordinates(&self.plan.joints, &top_numeric, pose_label, span)?;
        for (child, child_raw) in sub_raw {
            let nested = self.find_nested_for(&child).ok_or_else(|| {
                Error::model(format!("unknown sub-assembly '{child}'")).with_byte_opt(span)
            })?;
            nested
                .prepared
                .validate_pose_override_raw(&child_raw, pose_label, span)?;
        }
        Ok(())
    }

    fn validate_nested_poses_and_physics(&mut self) -> Result<()> {
        let pose_entries: Vec<(String, BTreeMap<String, crate::eval::Value>, Option<usize>)> = self
            .plan
            .pose_raw_coords
            .iter()
            .map(|(name, coords)| {
                (
                    name.clone(),
                    coords.clone(),
                    self.plan.pose_spans.get(name).copied(),
                )
            })
            .collect();
        for (pose_name, raw_coords, span) in pose_entries {
            self.validate_pose_override_raw(&raw_coords, Some(&pose_name), span)?;
        }
        let pending = std::mem::take(&mut self.plan.pending_physics);
        for item in pending {
            let is_linear = self.resolve_physics_target(&item.target, &item.name, item.span)?;
            let decl = finalize_physics_decl(
                item.name.clone(),
                item.target,
                is_linear,
                item.spec,
                item.span,
            )?;
            self.plan.physics.insert(item.name, decl);
        }
        // Refine auto-expanded `check no_collisions(sweep: [])` axes now that `self.steps`
        // are available so passive loop-solved coordinates are excluded from auto sweeps.
        let filtered_auto = bounded_driver_axes(&self.plan, &self.steps);
        for chk in &mut self.plan.checks {
            if let Check::NoCollisionsSweep {
                axes,
                span,
                auto_all: true,
            } = chk
            {
                if filtered_auto.is_empty() {
                    *chk = Check::NoCollisions(*span);
                } else {
                    *axes = filtered_auto.clone();
                }
            }
        }
        Ok(())
    }

    fn evaluate_nested_overrides(
        &self,
        sub_overrides: &BTreeMap<String, BTreeMap<String, f64>>,
        pose_label: Option<&str>,
        span: Option<usize>,
    ) -> Result<(BTreeMap<String, Instance>, StepLocalFrames)> {
        let mut reposed: BTreeMap<String, Instance> = BTreeMap::new();
        let mut step_local_frames: StepLocalFrames = BTreeMap::new();
        if sub_overrides.is_empty() {
            return Ok((reposed, step_local_frames));
        }
        for step in &self.steps {
            let Some(nested) = step.nested() else {
                continue;
            };
            match step {
                PlacementStep::Single { id, .. } => {
                    if let Some(child_ov) = sub_overrides.get(id) {
                        let (mut inst, _) = nested
                            .prepared
                            .evaluate_with_overrides(child_ov, true, pose_label, span)
                            .map_err(|e| e.in_file(&nested.file, &nested.source))?;
                        inst = apply_mirror_and_sets(inst, nested.mirror, &nested.file)?;
                        step_local_frames
                            .insert(id.clone(), (inst.frames.clone(), inst.sets.clone()));
                        reposed.insert(id.clone(), inst);
                    }
                }
                PlacementStep::FrameSetCopies { id, copies, .. } => {
                    // Support both group-level (`arms.elbow`) and per-copy (`arms[0].elbow`) overrides.
                    let base_ov = sub_overrides.get(id);
                    if let Some(ov) = base_ov {
                        let (mut inst, _) = nested
                            .prepared
                            .evaluate_with_overrides(ov, true, pose_label, span)
                            .map_err(|e| e.in_file(&nested.file, &nested.source))?;
                        inst = apply_mirror_and_sets(inst, nested.mirror, &nested.file)?;
                        step_local_frames
                            .insert(id.clone(), (inst.frames.clone(), inst.sets.clone()));
                        reposed.insert(id.clone(), inst);
                    }
                    for (k, ov) in sub_overrides {
                        let (base, idx_opt) = parse_indexed_component_id(k);
                        if let Some(idx) = idx_opt
                            && base == id
                            && idx < *copies
                        {
                            let mut merged = base_ov.cloned().unwrap_or_default();
                            merged.extend(ov.iter().map(|(ck, &cv)| (ck.clone(), cv)));
                            let (mut inst, _) = nested
                                .prepared
                                .evaluate_with_overrides(&merged, true, pose_label, span)
                                .map_err(|e| e.in_file(&nested.file, &nested.source))?;
                            inst = apply_mirror_and_sets(inst, nested.mirror, &nested.file)?;
                            step_local_frames
                                .insert(k.clone(), (inst.frames.clone(), inst.sets.clone()));
                            reposed.insert(k.clone(), inst);
                        }
                    }
                }
            }
        }
        Ok((reposed, step_local_frames))
    }

    fn evaluate_with_overrides(
        &self,
        overrides: &BTreeMap<String, f64>,
        need_leaves_in_instance: bool,
        pose_label: Option<&str>,
        span: Option<usize>,
    ) -> Result<(Instance, BTreeMap<String, f64>)> {
        let (top_ov, sub_ov) = split_overrides(&self.plan, overrides);
        let (reposed, step_local_frames) =
            self.evaluate_nested_overrides(&sub_ov, pose_label, span)?;
        let (resolved, passive_sol) = solve_loop_closures(
            &self.plan,
            &self.steps,
            &step_local_frames,
            &top_ov,
            None,
            pose_label,
            span,
        )?;
        let need_placed_geometry = need_leaves_in_instance
            || !self.plan.checks.is_empty()
            || self.plan.relationships.values().any(|r| {
                matches!(
                    r,
                    Relationship::PinSlot { .. }
                        | Relationship::Revolute { .. }
                        | Relationship::Threaded { .. }
                        | Relationship::Pressed { .. }
                )
            });
        let posed = self.place_at(&resolved, &reposed, true, need_placed_geometry)?;
        self.verify_closures(&posed)?;
        self.verify_fits(&posed)?;

        let mut checks = Vec::with_capacity(self.plan.checks.len());
        if !self.plan.checks.is_empty() {
            let follower_set: BTreeSet<&str> = self
                .plan
                .joints
                .iter()
                .filter(|j| j.follower.is_some())
                .map(|j| j.name.as_str())
                .collect();
            for check in &self.plan.checks {
                match check {
                    Check::NoCollisions(cspan) => {
                        let (res, _) = check_no_collisions_static(
                            *cspan,
                            &posed.leaves,
                            &posed.relationships,
                            pose_label,
                        )?;
                        checks.push(res);
                    }
                    Check::Clearance(a, b, min, cspan) => {
                        let res = check_clearance(a, b, *min, *cspan, &posed.leaves, pose_label)?;
                        checks.push(res);
                    }
                    Check::NoCollisionsSweep {
                        axes,
                        span: cspan,
                        auto_all,
                    } => {
                        let (res, _) = check_no_collisions_static(
                            *cspan,
                            &posed.leaves,
                            &posed.relationships,
                            pose_label,
                        )?;
                        checks.push(res);
                        let sweep_set: BTreeSet<&str> =
                            axes.iter().map(|a| a.axis.as_str()).collect();
                        let overrides_outside_sweep = overrides.keys().any(|k| {
                            !sweep_set.contains(k.as_str()) && !follower_set.contains(k.as_str())
                        });
                        if overrides_outside_sweep {
                            let cname =
                                format!("no_collisions(sweep: [{}])", format_sweep_spec(axes));
                            let (sres, _) = self.run_sweep_check(
                                axes,
                                overrides,
                                None,
                                *auto_all,
                                cname,
                                "no_collisions",
                                Some(*cspan),
                                false,
                            )?;
                            checks.push(sres);
                        }
                    }
                }
            }
            if let Some(failed) = checks.iter().find(|c| !c.passed) {
                return Err(Error::model(failed.detail.clone()).with_byte_opt(failed.byte));
            }
        }

        let inst = Instance {
            relationships: posed.relationships,
            physics: posed.physics,
            uses_facets: self.uses_facets,
            has_component_pmi: self.has_component_pmi,
            warnings: self.warnings.clone(),
            solid: posed.solid.expect("combined solid requested"),
            leaves: if need_leaves_in_instance {
                posed.leaves
            } else {
                BTreeMap::new()
            },
            frames: posed.frames,
            sets: posed.sets,
            checks,
            placed_parts: posed.placed_parts,
            mass_entries: posed.mass_entries,
            mech: posed.mech,
        };
        Ok((inst, passive_sol))
    }

    fn place_at(
        &self,
        resolved_joints: &BTreeMap<String, JointPose>,
        reposed_children: &BTreeMap<String, Instance>,
        build_combined: bool,
        need_placed_geometry: bool,
    ) -> Result<PlacedPose> {
        let mut relationships = Relationships::new();
        let mut physics = PhysicsMap::new();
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
                    ..
                } => {
                    let jp = resolved_joints
                        .get(&joint.name)
                        .copied()
                        .unwrap_or_else(|| joint.default_pose());
                    let targets = sets[&joint.parent].clone();
                    for (idx, target) in targets.iter().enumerate() {
                        let copy_id = format!("{id}[{idx}]");
                        let mut copy = reposed_children
                            .get(&copy_id)
                            .or_else(|| reposed_children.get(id))
                            .unwrap_or(proto)
                            .clone();
                        let source = copy.frames[source_key].clone();
                        copy.place_at(&source, target, joint, jp, false)
                            .map_err(|e| e.with_byte(joint.span))?;
                        for (fk, f) in copy.frames.clone() {
                            frames.insert(format!("{copy_id}.{fk}"), f);
                        }
                        components.insert(copy_id.clone());
                        inherit(&mut relationships, &copy_id, copy.relationships.clone());
                        inherit_physics(&mut physics, &copy_id, copy.physics.clone());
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
                                &joint.parent,
                                &copy_id,
                                format!("{}[{idx}]", joint.name),
                                jp.travel,
                                false,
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
                    reversed,
                    proto,
                    ..
                } => {
                    let mut instance = reposed_children.get(id).unwrap_or(proto).clone();
                    if let (Some(j), Some(skey)) = (joint, source_key) {
                        let jp = resolved_joints
                            .get(&j.name)
                            .copied()
                            .unwrap_or_else(|| j.default_pose());
                        let source = instance.frames[skey].clone();
                        let target_key = if *reversed { &j.child } else { &j.parent };
                        let target = frames[target_key].clone();
                        instance
                            .place_at(&source, &target, j, jp, *reversed)
                            .map_err(|e| e.with_byte(j.span))?;
                        if solid.is_some() {
                            let world_parent_frame = if *reversed {
                                &instance.frames[skey]
                            } else {
                                &target
                            };
                            mech.record_joint(
                                j,
                                world_parent_frame,
                                target_key,
                                id,
                                j.name.clone(),
                                jp.travel,
                                *reversed,
                            );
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
                    inherit_physics(&mut physics, id, instance.physics.clone());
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
        for (name, decl) in &self.plan.physics {
            physics.insert(name.clone(), decl.clone());
        }

        Ok(PlacedPose {
            relationships,
            physics,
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

    fn verify_fits(&self, pose: &PlacedPose) -> Result<()> {
        for (name, rel) in &self.plan.relationships {
            let rel_span = self.plan.relationship_spans.get(name).copied();
            let param = self.plan.relationship_values.get(name).copied();
            match rel {
                Relationship::Threaded {
                    fastener,
                    recipient,
                } => {
                    mech_audit::verify_threaded(
                        name,
                        fastener,
                        recipient,
                        param,
                        &pose.components,
                        &pose.placed,
                    )
                    .map_err(|e| e.with_byte_opt(rel_span))?;
                }
                Relationship::Pressed { a, b } => {
                    mech_audit::verify_pressed(name, a, b, param, &pose.components, &pose.placed)
                        .map_err(|e| e.with_byte_opt(rel_span))?;
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn verify_closures(&self, pose: &PlacedPose) -> Result<()> {
        closure::verify_revolute_closures(
            &self.plan.relationships,
            &self.plan.relationship_spans,
            &pose.frames,
        )?;
        self.verify_pin_slots(pose)?;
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
        auto_all: bool,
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
        // Evaluate invariant nested sub-assembly overrides once before the sweep loop.
        let (base_top_ov, base_sub_ov) = split_overrides(&self.plan, &clean_base);
        let (reposed, step_local_frames) =
            match self.evaluate_nested_overrides(&base_sub_ov, None, span) {
                Ok(v) => v,
                Err(e) => {
                    return Ok((
                        CheckResult {
                            name: check_name,
                            kind: check_kind.into(),
                            passed: false,
                            measured: None,
                            limit: None,
                            unit: None,
                            detail: format!("{fail_prefix} failed: {}", e.message()),
                            location_mm: None,
                            byte: span,
                        },
                        Vec::new(),
                    ));
                }
            };
        let samples = build_sweep_samples(axes, &base_top_ov, explicit_steps, auto_all, span)?;
        let total = samples.len();
        let mut last_passive: Option<BTreeMap<String, f64>> = None;
        for sample in &samples {
            let coord_desc = format_sweep_coords(axes, sample);
            let (resolved, passive_sol) = match solve_loop_closures(
                &self.plan,
                &self.steps,
                &step_local_frames,
                sample,
                last_passive.as_ref(),
                None,
                span,
            ) {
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
            if !passive_sol.is_empty() {
                last_passive = Some(passive_sol);
            }
            let posed = self.place_at(&resolved, &reposed, false, true)?;
            if let Err(e) = self.verify_closures(&posed) {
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
            if let Err(e) = self.verify_fits(&posed) {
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
            let found = detect_leaf_collisions(&posed.leaves, &posed.relationships, span)?;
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
            let (top_ov, sub_ov) = split_overrides(&self.plan, &coords);
            let (reposed, step_local_frames) =
                match self.evaluate_nested_overrides(&sub_ov, Some(&pose_name), None) {
                    Ok(v) => v,
                    Err(e) => {
                        checks.push(CheckResult {
                            name: format!("[pose: {pose_name}] sub_assembly"),
                            kind: "pose".into(),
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
                };
            let (resolved, _) = solve_loop_closures(
                &self.plan,
                &self.steps,
                &step_local_frames,
                &top_ov,
                None,
                Some(&pose_name),
                None,
            )?;
            let posed = self.place_at(&resolved, &reposed, false, true)?;
            if let Err(e) = self.verify_closures(&posed) {
                let kind = if e.message().contains("revolute closure") {
                    "revolute_closure"
                } else {
                    "pin_slot"
                };
                checks.push(CheckResult {
                    name: format!("[pose: {pose_name}] {kind}"),
                    kind: kind.into(),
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
            if let Err(e) = self.verify_fits(&posed) {
                checks.push(CheckResult {
                    name: format!("[pose: {pose_name}] fit"),
                    kind: "fit".into(),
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
                            let (res, found) = check_no_collisions_static(
                                *span,
                                &posed.leaves,
                                &posed.relationships,
                                Some(&pose_name),
                            )?;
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
                        Check::NoCollisionsSweep {
                            axes,
                            span,
                            auto_all,
                        } => {
                            // Always verify exact static collisions at this pose's coordinates.
                            let (res, found) = check_no_collisions_static(
                                *span,
                                &posed.leaves,
                                &posed.relationships,
                                Some(&pose_name),
                            )?;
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
                                    *auto_all,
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
        let (top_ov, sub_ov) = split_overrides(&self.plan, &active_overrides);
        let (reposed, step_local_frames) =
            self.evaluate_nested_overrides(&sub_ov, options.pose.as_deref(), None)?;
        let (active_resolved, _) = solve_loop_closures(
            &self.plan,
            &self.steps,
            &step_local_frames,
            &top_ov,
            None,
            options.pose.as_deref(),
            None,
        )?;
        let need_placed_geometry = need_leaves_in_instance
            || !self.plan.checks.is_empty()
            || self.plan.relationships.values().any(|r| {
                matches!(
                    r,
                    Relationship::PinSlot { .. }
                        | Relationship::Revolute { .. }
                        | Relationship::Threaded { .. }
                        | Relationship::Pressed { .. }
                )
            })
            || options.check_all_poses
            || options.sweep_steps.is_some();

        let active_pose = self.place_at(&active_resolved, &reposed, true, need_placed_geometry)?;
        self.verify_closures(&active_pose)?;
        self.verify_fits(&active_pose)?;

        let mut checks = Vec::new();
        let mut collisions = Vec::new();

        for check in &self.plan.checks {
            match check {
                Check::NoCollisions(span) => {
                    let (res, found) = check_no_collisions_static(
                        *span,
                        &active_pose.leaves,
                        &active_pose.relationships,
                        None,
                    )?;
                    push_unique_collisions(&mut collisions, &found);
                    checks.push(res);
                }
                Check::Clearance(a, b, min, span) => {
                    let res = check_clearance(a, b, *min, *span, &active_pose.leaves, None)?;
                    checks.push(res);
                }
                Check::NoCollisionsSweep {
                    axes,
                    span,
                    auto_all,
                } => {
                    let name = format!("no_collisions(sweep: [{}])", format_sweep_spec(axes));
                    let (res, found) = self.run_sweep_check(
                        axes,
                        &active_overrides,
                        None,
                        *auto_all,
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
            let axes = bounded_driver_axes(&self.plan, &self.steps);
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
                    false,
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
            physics: active_pose.physics,
            uses_facets: self.uses_facets,
            has_component_pmi: self.has_component_pmi,
            warnings: self.warnings.clone(),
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
    fn load(&mut self, u: &Use) -> Result<(Instance, Option<NestedAssemblyProto>)> {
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
        let (result, nested_proto) = if u.nested {
            let sub = parse_with_components(&text, &u.params, Some(self.root), &BTreeMap::new())
                .map_err(|e| e.in_file(&u.file, &text))?;
            let sub_prepared = Arc::new(self.prepare(sub).map_err(|e| e.in_file(&u.file, &text))?);
            let (inst, _) = sub_prepared
                .evaluate(&AssemblyOptions::default(), true)
                .map_err(|e| e.in_file(&u.file, &text))?;
            if let Some(failed) = inst.checks.iter().find(|c| !c.passed) {
                return Err(Error::model(failed.detail.clone())
                    .with_byte_opt(failed.byte)
                    .in_file(&u.file, &text));
            }
            (
                inst,
                Some(NestedAssemblyProto {
                    prepared: sub_prepared,
                    file: u.file.clone(),
                    source: text.clone(),
                    mirror: u.mirror,
                }),
            )
        } else {
            let part = crate::parse(&text).map_err(|e| e.in_file(&u.file, &text))?;
            let compile_opts = crate::CompileOptions {
                max_import_bytes: self.max_import_bytes,
                max_stl_triangles: self.max_stl_triangles,
            };
            let compiled = compile_component(&part, &u.params, &path, compile_opts)
                .map_err(|e| e.in_file(&u.file, &text))?;
            let has_component_pmi = !compiled.model().pmi.is_empty();
            let (m, solid, raw_warnings) = compiled.into_parts_and_warnings();
            let comp_warnings = format_component_warnings(&u.file, &text, &raw_warnings);
            let resolved_colors = crate::render::resolve_model_colors(&m, &solid);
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
                color: resolved_colors.base_color,
                solid_colors: resolved_colors.solid_colors,
                face_colors: resolved_colors.face_colors,
                transform: Transform::IDENTITY,
                placed_solid: None,
                joint_axis: None,
            };
            let entry = mech_audit::component_mass_from_part(&m, &solid);
            (
                Instance {
                    relationships: Relationships::new(),
                    physics: PhysicsMap::new(),
                    uses_facets: m.uses_facets(),
                    has_component_pmi,
                    warnings: comp_warnings,
                    solid,
                    leaves: BTreeMap::new(),
                    frames: m.frames,
                    sets: m.frame_sets,
                    checks: Vec::new(),
                    placed_parts: vec![leaf],
                    mass_entries: vec![entry],
                    mech: mech_audit::MechAuditData::default(),
                },
                None,
            )
        };
        let result = apply_mirror_and_sets(result, u.mirror, &u.file)?;
        self.stack.remove(&path);
        Ok((result, nested_proto))
    }

    fn prepare(&mut self, plan: Plan) -> Result<PreparedAssembly> {
        let mut components = BTreeSet::new();
        let mut comp_step_idx: BTreeMap<String, usize> = BTreeMap::new();
        let mut known_frames: BTreeSet<String> = plan.frames.keys().cloned().collect();
        let mut known_sets: BTreeMap<String, usize> = BTreeMap::new();
        let mut remaining_joints = Vec::with_capacity(plan.joints.len());
        for j in &plan.joints {
            let j_span = j.span;
            let (child_id, _) = j
                .child
                .split_once('.')
                .ok_or_else(|| Error::model("expected child.frame").with_byte(j_span))?;
            if endpoint_component(&j.parent) == Some(child_id) {
                return Err(Error::model(
                    "unresolved frame, disconnected component or cyclic joint",
                )
                .with_byte(j_span));
            }
            remaining_joints.push(j.clone());
        }
        let mut pending = vec![];
        for u in &plan.uses {
            if u.copies == 0 {
                remaining_joints.retain(|j| {
                    endpoint_component(&j.child) != Some(u.id.as_str())
                        && endpoint_component(&j.parent) != Some(u.id.as_str())
                });
                continue;
            }
            let touches = |cid: &str| {
                remaining_joints.iter().any(|j| {
                    endpoint_component(&j.child) == Some(cid)
                        || endpoint_component(&j.parent) == Some(cid)
                })
            };
            if (0..u.copies).any(|i| touches(&format!("{}[{i}]", u.id))) {
                for i in 0..u.copies {
                    let mut item = u.clone();
                    item.id = format!("{}[{i}]", u.id);
                    item.copies = 1;
                    if !touches(&item.id) {
                        return Err(Error::model("missing indexed joint").with_byte(u.span));
                    }
                    pending.push(item);
                }
            } else {
                pending.push(u.clone());
            }
        }
        let implicit_root = implicit_root_candidate(&pending, &remaining_joints);
        let mut uses_facets = false;
        let mut has_component_pmi = false;
        let mut warnings = Vec::new();
        let mut steps = Vec::with_capacity(pending.len());
        // A separate undriven first component retains its native placement.
        while !pending.is_empty() {
            let (ui, picked_joint) = pick_next_placement(
                &pending,
                &remaining_joints,
                &known_frames,
                &known_sets,
                implicit_root.as_deref(),
            )
            .ok_or_else(|| {
                let span = pending.first().and_then(|u| {
                    remaining_joints
                        .iter()
                        .find(|j| {
                            endpoint_component(&j.child) == Some(u.id.as_str())
                                || endpoint_component(&j.parent) == Some(u.id.as_str())
                        })
                        .map(|j| j.span)
                        .or(Some(u.span))
                });
                Error::model("unresolved frame, disconnected component or cyclic joint")
                    .with_byte_opt(span)
            })?;
            let u = pending.remove(ui);
            let picked = picked_joint.map(|(ji, rev)| (remaining_joints.remove(ji), rev));
            let (proto, nested) = self.load(&u)?;
            uses_facets |= proto.uses_facets;
            has_component_pmi |= proto.has_component_pmi;
            push_unique_strings(&mut warnings, &proto.warnings);
            let cur_step_idx = steps.len();
            if let Some((j, reversed)) = picked {
                let (source_ep, target_ep) = if reversed {
                    (&j.parent, &j.child)
                } else {
                    (&j.child, &j.parent)
                };
                let key = source_ep.split_once('.').unwrap().1.to_owned();
                if !proto.frames.contains_key(&key) {
                    return Err(
                        Error::model(format!("unknown frame {source_ep}")).with_byte(j.span)
                    );
                }
                let parent_step = endpoint_component(target_ep).and_then(|pc| {
                    comp_step_idx
                        .get(pc)
                        .or_else(|| comp_step_idx.get(pc.split('[').next().unwrap_or(pc)))
                        .copied()
                });
                if !reversed && let Some(&target_len) = known_sets.get(&j.parent) {
                    if target_len != u.copies {
                        return Err(
                            Error::model("wrong number of copies for joint").with_byte(j.span)
                        );
                    }
                    for idx in 0..u.copies {
                        for fk in proto.frames.keys() {
                            known_frames.insert(format!("{}[{idx}].{fk}", u.id));
                        }
                        let cid = format!("{}[{idx}]", u.id);
                        components.insert(cid.clone());
                        comp_step_idx.insert(cid, cur_step_idx);
                    }
                    comp_step_idx.insert(u.id.clone(), cur_step_idx);
                    steps.push(PlacementStep::FrameSetCopies {
                        id: u.id,
                        copies: u.copies,
                        joint: j,
                        source_key: key,
                        parent_step,
                        proto,
                        nested,
                    });
                    continue;
                }
                if u.copies != 1 {
                    return Err(Error::model("copies require a frame set").with_byte(u.span));
                }
                for fk in proto.frames.keys() {
                    known_frames.insert(format!("{}.{fk}", u.id));
                }
                for (sk, sv) in &proto.sets {
                    known_sets.insert(format!("{}.{sk}", u.id), sv.len());
                }
                components.insert(u.id.clone());
                comp_step_idx.insert(u.id.clone(), cur_step_idx);
                steps.push(PlacementStep::Single {
                    id: u.id,
                    joint: Some(j),
                    source_key: Some(key),
                    reversed,
                    parent_step,
                    proto,
                    nested,
                });
            } else {
                if u.copies != 1 {
                    return Err(Error::model("copies require a parent joint").with_byte(u.span));
                }
                for fk in proto.frames.keys() {
                    known_frames.insert(format!("{}.{fk}", u.id));
                }
                for (sk, sv) in &proto.sets {
                    known_sets.insert(format!("{}.{sk}", u.id), sv.len());
                }
                components.insert(u.id.clone());
                comp_step_idx.insert(u.id.clone(), cur_step_idx);
                steps.push(PlacementStep::Single {
                    id: u.id,
                    joint: None,
                    source_key: None,
                    reversed: false,
                    parent_step: None,
                    proto,
                    nested,
                });
            }
        }
        if let Some(j) = remaining_joints.into_iter().next() {
            let child_known = endpoint_component(&j.child).is_some_and(|c| components.contains(c));
            let parent_known = endpoint_component(&j.parent).is_none_or(|c| components.contains(c));
            if child_known && parent_known {
                return Err(Error::model("multiple joints drive a component").with_byte(j.span));
            }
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
                    fastener: a,
                    recipient: b,
                }
                | Relationship::Pressed { a, b } => {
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
                    if root(a)? == root(b)? {
                        return Err(Error::model(format!(
                            "fit {name} requires distinct components"
                        ))
                        .with_byte_opt(rel_span));
                    }
                }
                Relationship::PinSlot { .. } | Relationship::Revolute { .. } => {}
            }
        }
        let mut prepared = PreparedAssembly {
            plan,
            steps,
            uses_facets,
            has_component_pmi,
            warnings,
        };
        prepared.validate_nested_poses_and_physics()?;
        Ok(prepared)
    }

    fn prepare_nested(&mut self, plan: Plan) -> Result<(Arc<PreparedAssembly>, Instance)> {
        let prepared = Arc::new(self.prepare(plan)?);
        let (inst, _) = prepared.evaluate(&AssemblyOptions::default(), true)?;
        Ok((prepared, inst))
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
    let plan = parse_with_components(
        source,
        &numeric_overrides(overrides),
        Some(&root),
        &BTreeMap::new(),
    )?;
    let version = plan.version;
    let parameters = plan.parameters.clone();
    let poses = plan.poses.clone();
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
            physics,
            solid,
            frames,
            uses_facets,
            has_component_pmi,
            warnings,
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
        physics,
        version,
        parameters,
        uses_facets,
        has_component_pmi,
        warnings,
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
