//! Static poses. A joint maps a child attachment frame onto an already
//! positioned parent frame. Solids are never fused at a joint.
mod coordinate;
mod pin_slot;
use crate::parser::{DocumentKind, Reader, binding, document, document_header};
use crate::{
    Error, ErrorKind, Result,
    eval::{
        Env, Overrides, compile_component, numeric_overrides, resolve_sibling_file,
        validate_sibling_name,
    },
    ir::{Frame, Measurements, Parameter, ParameterType, Plane},
};
pub use coordinate::{
    AssemblyBaseline, AssemblyContract, AssemblyIntegrationReport, CheckContract, CollisionPair,
    ComponentCache, ComponentContract, ComponentOverride, ContractParameter, FrameDrift,
    InterfaceChange, JointContract, PlacedComponentInfo, inspect_assembly_contract,
    integrate_assembly, validate_override_key,
};
use springrep::{
    geom::Surface,
    math::{Transform, Vec3},
    measure,
    topo::Brep,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write as _,
    fs,
    path::{Path, PathBuf},
    sync::Arc,
};

type Frames = BTreeMap<String, Frame>;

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
    if result.leaves.len() == 1
        && result.leaves[0].placed_solid.is_none()
        && is_identity_transform(&result.leaves[0].transform)
    {
        let leaf = &mut result.leaves[0];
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
    for leaf in &mut result.leaves {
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
    pub measurements: Measurements,
    pub uses_facets: bool,
    pub faces: usize,
    pub cylinders: Vec<[f64; 7]>,
    pub checks: Vec<crate::ir::CheckResult>,
    solid: Brep,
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
        crate::audit::audit_brep_with_lazy_step(
            &self.solid,
            None,
            None,
            || self.export_step().ok().map(String::into_bytes),
            false,
            options,
        )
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
    span: usize,
}
enum Check {
    NoCollisions(usize),
    Clearance(String, String, f64, usize),
}

fn verify_pose(
    checks: &[Check],
    placed: &BTreeMap<String, Brep>,
) -> Result<Vec<crate::ir::CheckResult>> {
    use springrep::overlap::{Meeting, between};
    let meeting = |a: &str, b: &str| {
        let body = |id: &str| {
            placed
                .get(id)
                .ok_or_else(|| Error::model(format!("unknown placed component {id}")))
        };
        between(body(a)?, body(b)?)
            .map_err(|e| Error::kernel(format!("cannot check {a} and {b}: {e}")))
    };
    let mut results = Vec::with_capacity(checks.len());
    for check in checks {
        match check {
            Check::NoCollisions(span) => {
                let boxes: Vec<_> = placed
                    .iter()
                    .map(|(id, b)| (id, measure::bbox(b)))
                    .collect();
                let mut collision: Option<(String, String)> = None;
                'pairs: for (i, (a, x)) in boxes.iter().enumerate() {
                    for (b, y) in &boxes[i + 1..] {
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
                        if matches!(
                            meeting(a, b).map_err(|e| e.with_byte(*span))?,
                            Meeting::Shared(_)
                        ) {
                            collision = Some(((*a).clone(), (*b).clone()));
                            break 'pairs;
                        }
                    }
                }
                let (passed, detail) = match collision {
                    None => (true, "no component collisions detected".into()),
                    Some((a, b)) => (
                        false,
                        format!("no_collisions failed: {a} and {b} share material"),
                    ),
                };
                results.push(crate::ir::CheckResult {
                    name: "no_collisions()".into(),
                    kind: "no_collisions".into(),
                    passed,
                    measured: None,
                    limit: None,
                    unit: None,
                    detail,
                    location_mm: None,
                    byte: Some(*span),
                });
            }
            Check::Clearance(a, b, min, span) => {
                let (passed, measured, detail) = match meeting(a, b)
                    .map_err(|e| e.with_byte(*span))?
                {
                    Meeting::Shared(_) => (
                        false,
                        Some(0.0),
                        format!("clearance failed: {a} and {b} share material"),
                    ),
                    Meeting::Touching => {
                        let ok = 0.0 >= *min;
                        let msg = if ok {
                            format!("clearance({a}, {b}) is 0 mm (>= {min} mm)")
                        } else {
                            format!(
                                "clearance failed: {a} and {b} have 0 mm, need at least {min} mm"
                            )
                        };
                        (ok, Some(0.0), msg)
                    }
                    Meeting::Apart(d) => {
                        let ok = d >= *min;
                        let msg = if ok {
                            format!("clearance({a}, {b}) is {d:.4} mm (>= {min} mm)")
                        } else {
                            format!(
                                "clearance failed: {a} and {b} have {d} mm, need at least {min} mm"
                            )
                        };
                        (ok, Some(d), msg)
                    }
                };
                results.push(crate::ir::CheckResult {
                    name: format!("clearance({a}, {b}) >= {min} mm"),
                    kind: "clearance".into(),
                    passed,
                    measured,
                    limit: Some(*min),
                    unit: Some("mm".into()),
                    detail,
                    location_mm: None,
                    byte: Some(*span),
                });
            }
        }
    }
    Ok(results)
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
    ranges: &mut BTreeMap<String, std::ops::RangeInclusive<f64>>,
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
    if let Some(driver) = follows {
        let value = positions.get(&driver).ok_or_else(|| {
            r.error("expected earlier driver joint")
                .with_kind(ErrorKind::Model)
        })?;
        let driven = match (ratio, per_turn, linear.contains(&driver)) {
            (Some(scale), None, is_slide) if slide == is_slide => value * scale,
            (None, Some(p), true) if turn && p != 0. => value / p * 360.,
            (None, Some(p), false) if slide && p != 0. => value / 360. * p,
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
    if axial_limit.is_some_and(|range| !range.contains(&travel))
        || limit.is_some_and(|range| !range.contains(&angle))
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
    let mut positions = BTreeMap::new();
    let mut ranges = BTreeMap::new();
    let mut linear = BTreeSet::new();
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
                    if doc.version == crate::LanguageVersion::V3 && r.take("sweep") {
                        r.expect(":")?;
                        r.expect("[")?;
                        if !r.take("]") {
                            return Err(r.error("nonempty collision sweeps are unsupported"));
                        }
                    }
                    r.expect(")")?;
                    Check::NoCollisions(stmt_start)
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
                    let mut joint =
                        joint(&mut r, &id, &env, &mut positions, &mut linear, &mut ranges)?;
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
                    let mut axes = BTreeSet::new();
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
                        if !ranges.get(&axis).is_some_and(|s| s.contains(&n)) || !axes.insert(axis)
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
    sets: BTreeMap<String, Vec<Frame>>,
    solid: Brep,
    frames: Frames,
    checks: Vec<crate::ir::CheckResult>,
    leaves: Vec<LeafPart>,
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
    fn place(&mut self, source: &Frame, target: &Frame, j: &Joint) -> Result<()> {
        let source = compose(source, j.offset_b.as_ref());
        let target = compose(target, j.offset_a.as_ref());
        let x = v(source.x);
        let z = v(source.z);
        let y = z.cross(x);
        let tz = v(target.z);
        let tx = v(target.x);
        let (sin, cos) = j.angle.to_radians().sin_cos();
        let a = tx * cos + tz.cross(tx) * sin;
        let c = if j.same { tz } else { -tz };
        let b = c.cross(a);
        let rotate = |p: Vec3| a * p.dot(x) + b * p.dot(y) + c * p.dot(z);
        let delta = v(target.origin) + tz * j.travel - rotate(v(source.origin));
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
        for leaf in &mut self.leaves {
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
        Ok(())
    }
}
struct Loader<'a> {
    root: &'a Path,
    stack: BTreeSet<PathBuf>,
    remaining: usize,
    max_import_bytes: Option<u64>,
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
            let compiled = compile_component(&part, &u.params, &path, self.max_import_bytes)
                .map_err(|e| e.in_file(&u.file, &text))?;
            if !compiled.model().pmi.is_empty() {
                return Err(Error::model("cannot flatten component PMI").with_file(&u.file));
            }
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
            Instance {
                relationships: Relationships::new(),
                uses_facets: m.uses_facets(),
                solid,
                frames: m.frames,
                sets: m.frame_sets,
                checks: Vec::new(),
                leaves: vec![leaf],
            }
        };
        if let Some(plane) = u.mirror {
            let n = v(plane.world([0., 0.], 1.));
            let reflect = |p: [f64; 3]| arr(v(p) - n * (2. * v(p).dot(n)));
            result
                .solid
                .transform_similar(
                    [
                        reflect([1., 0., 0.]),
                        reflect([0., 1., 0.]),
                        reflect([0., 0., 1.]),
                    ],
                    Vec3::ZERO,
                )
                .map_err(|e| Error::kernel(e.to_string()).with_file(&u.file))?;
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
        }
        for (key, group) in &result.sets {
            for (i, f) in group.iter().enumerate() {
                result.frames.insert(format!("{key}[{i}]"), f.clone());
            }
        }
        self.stack.remove(&path);
        Ok(result)
    }
    fn solve(&mut self, plan: Plan) -> Result<Instance> {
        let mut components = BTreeSet::new();
        let mut relationships = Relationships::new();
        let need_geometry = !plan.checks.is_empty()
            || plan
                .relationships
                .values()
                .any(|r| matches!(r, Relationship::PinSlot { .. }));
        let mut placed = BTreeMap::new();
        let mut frames = plan.frames;
        let mut sets = BTreeMap::<String, Vec<Frame>>::new();
        let mut solid = Brep::new();
        let mut leaves = Vec::new();
        let mut joints = BTreeMap::new();
        for j in plan.joints {
            let j_span = j.span;
            let (id, _) = j
                .child
                .split_once('.')
                .ok_or_else(|| Error::model("expected child.frame").with_byte(j_span))?;
            if joints.insert(id.to_string(), j).is_some() {
                return Err(Error::model("multiple joints drive a component").with_byte(j_span));
            }
        }
        let mut pending = vec![];
        for u in plan.uses {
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
                pending.push(u)
            }
        }
        let mut grounded = false;
        let mut uses_facets = false;
        // A tree without a world joint is anchored at its first declared component.
        while !pending.is_empty() {
            let i = pending
                .iter()
                .position(|u| match joints.get(&u.id) {
                    Some(j) => frames.contains_key(&j.parent) || sets.contains_key(&j.parent),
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
            let mut instance = self.load(&u)?;
            uses_facets |= instance.uses_facets;
            if let Some(j) = joints.remove(&u.id) {
                let key = j.child.split_once('.').unwrap().1;
                let source = instance
                    .frames
                    .get(key)
                    .ok_or_else(|| {
                        Error::model(format!("unknown frame {}", j.child)).with_byte(j.span)
                    })?
                    .clone();
                if let Some(targets) = sets.get(&j.parent) {
                    if targets.len() != u.copies {
                        return Err(
                            Error::model("wrong number of copies for joint").with_byte(j.span)
                        );
                    }
                    for (i, target) in targets.iter().enumerate() {
                        let mut copy = instance.clone();
                        copy.place(&source, target, &j)
                            .map_err(|e| e.with_byte(j.span))?;
                        let copy_id = format!("{}[{i}]", u.id);
                        for (key, f) in copy.frames {
                            frames.insert(format!("{copy_id}.{key}"), f);
                        }
                        components.insert(copy_id.clone());
                        inherit(&mut relationships, &copy_id, copy.relationships);
                        solid.append(&copy.solid);
                        collect_placed_leaves(&mut leaves, &copy_id, copy.leaves, &copy.solid);
                        if need_geometry {
                            placed.insert(copy_id, copy.solid);
                        }
                    }
                    continue;
                }
                if u.copies != 1 {
                    return Err(Error::model("copies require a frame set").with_byte(u.span));
                }
                instance
                    .place(&source, &frames[&j.parent], &j)
                    .map_err(|e| e.with_byte(j.span))?;
            } else if u.copies != 1 {
                return Err(Error::model("copies require a parent joint").with_byte(u.span));
            }
            grounded = true;
            for (k, f) in instance.frames {
                frames.insert(format!("{}.{}", u.id, k), f);
            }
            for (k, v) in instance.sets {
                sets.insert(format!("{}.{}", u.id, k), v);
            }
            components.insert(u.id.clone());
            inherit(&mut relationships, &u.id, instance.relationships);
            solid.append(&instance.solid);
            collect_placed_leaves(&mut leaves, &u.id, instance.leaves, &instance.solid);
            if need_geometry {
                placed.insert(u.id, instance.solid);
            }
        }
        if let Some((_, j)) = joints.into_iter().next() {
            return Err(Error::model("unknown joint component").with_byte(j.span));
        }
        for (name, rel) in plan.relationships {
            let rel_span = plan.relationship_spans.get(&name).copied();
            match &rel {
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
                Relationship::PinSlot {
                    slot,
                    pin,
                    same_way,
                } => pin_slot::verify(&frames, &placed, slot, pin, *same_way).map_err(|e| {
                    e.context(format!("pin_slot {name}"))
                        .with_byte_opt(rel_span)
                })?,
            }
            relationships.insert(name, rel);
        }
        let checks = verify_pose(&plan.checks, &placed)?;
        Ok(Instance {
            relationships,
            uses_facets,
            solid,
            frames,
            sets,
            checks,
            leaves,
        })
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
    compile_assembly_inner(source, path, overrides, true, options.max_import_bytes)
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
    compile_assembly_inner(source, path, overrides, false, options.max_import_bytes)
        .map_err(|e| e.resolve_byte(source))
}

fn compile_assembly_inner(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    enforce_checks: bool,
    max_import_bytes: Option<u64>,
) -> Result<Assembly> {
    let plan = parse(source, &numeric_overrides(overrides))?;
    let version = plan.version;
    let parameters = plan.parameters.clone();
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
    let Instance {
        relationships,
        solid,
        frames,
        uses_facets,
        checks,
        leaves,
        ..
    } = Loader {
        root: &root,
        stack,
        remaining: 128,
        max_import_bytes,
    }
    .solve(plan)?;
    if enforce_checks && let Some(failed) = checks.iter().find(|c| !c.passed) {
        return Err(Error::model(failed.detail.clone()).with_byte_opt(failed.byte));
    }
    let (prototypes, instances) = finalize_prototypes_and_instances(leaves);
    let bb = measure::bbox(&solid);
    let mass = measure::mass_properties(&solid);
    let measurements = Measurements {
        dimensions: arr(bb.max - bb.min),
        bbox_min: arr(bb.min),
        bbox_max: arr(bb.max),
        volume: mass.volume,
        centroid: arr(mass.centre),
        solids: solid.solid_ids().count(),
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
    Ok(Assembly {
        relationships,
        version,
        parameters,
        uses_facets,
        name,
        frames,
        solid,
        faces,
        cylinders,
        measurements,
        checks,
        prototypes,
        instances,
    })
}
