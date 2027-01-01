//! Multi-agent assembly interface contracts, component-level B-rep caching,
//! in-memory revision overrides, and selective spatial/interface validation (#256).

use super::{
    Assembly, AssemblyOptions, Check, Frame, Frames, Instance, LeafPart, Loader,
    NestedAssemblyProto, PhysicsMap, PlacementStep, Plan, PreparedAssembly, PrototypeKey,
    Relationship, Relationships, Use, apply_mirror_and_sets, arr, bounded_driver_axes,
    canonical_overrides_key, check_clearance, closure, endpoint_component,
    finalize_prototypes_and_instances, format_collisions_detail, format_sweep_spec,
    implicit_root_candidate, lookup_pose_overrides, mech_audit, overlap_box, pick_next_placement,
    push_unique_collisions, resolve_clearance_leaves, split_overrides, v,
};
use crate::ast::{BindingKind, Part, PartRef, Profile, Statement};
use crate::eval::{
    Overrides, compile_component, numeric_overrides, resolve_sibling_file, validate_sibling_name,
};
use crate::ir::{CheckResult, Measurements, Parameter, ParameterType, Plane};
use crate::{CompileOptions, Compiled, Error, Result};
use springrep::{
    geom::Surface,
    math::{Aabb, Transform},
    measure,
    overlap::{Meeting, between},
    topo::Brep,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
    sync::Arc,
};

const DEFAULT_COMPONENT_CACHE_ENTRIES: usize = 64;
const DEFAULT_COMPONENT_CACHE_BYTES: usize = 128 * 1024 * 1024;
const FRAME_ORIGIN_EPS_MM: f64 = 1e-6;
const FRAME_ANGLE_EPS_DEG: f64 = 1e-4;

/// Deterministic 64-bit FNV-1a hash formatted as 16 lowercase hex chars.
pub(crate) fn fnv64_hex(bytes: &[u8]) -> String {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{hash:016x}")
}

fn hash_str(h: &mut u64, s: &str) {
    for &b in s.as_bytes() {
        *h ^= u64::from(b);
        *h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    *h ^= 0xff;
    *h = h.wrapping_mul(0x0000_0100_0000_01b3);
}

/// Validates a component override key (component id or sibling filename).
pub fn validate_override_key(key: &str) -> Result<()> {
    if key.is_empty()
        || key.contains('/')
        || key.contains('\\')
        || key.contains(':')
        || key.contains("..")
        || key.bytes().any(|b| b.is_ascii_control())
    {
        return Err(Error::model(format!(
            "invalid component override key '{key}'"
        )));
    }
    Ok(())
}

/// An in-memory component override supplied to [`integrate_assembly`] or
/// [`inspect_assembly_contract`] so agents can test candidate component revisions
/// without overwriting files on disk.
#[derive(Clone)]
pub struct ComponentOverride {
    /// Overridden Partdown source text.
    pub source: String,
    /// Optional pre-compiled part (e.g. from a session's `StoredRevision`) reused
    /// directly when the assembly passes no conflicting parameter overrides and the
    /// revision has no external sibling dependencies.
    pub compiled: Option<Arc<Compiled>>,
    /// Numeric parameter overrides that were used to build `compiled`.
    pub compiled_overrides: BTreeMap<String, f64>,
    /// True when the override came from a stored assembly revision.
    pub is_assembly: bool,
    /// Optional immutable revision identifier (e.g. `rev-3`) for traceability.
    pub result_id: Option<String>,
}

impl std::fmt::Debug for ComponentOverride {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ComponentOverride")
            .field("source_len", &self.source.len())
            .field("has_compiled", &self.compiled.is_some())
            .field("compiled_overrides", &self.compiled_overrides)
            .field("result_id", &self.result_id)
            .finish()
    }
}

/// Published parameter summary extracted from a component file.
#[derive(Debug, Clone, PartialEq)]
pub struct ContractParameter {
    pub name: String,
    pub kind: ParameterType,
    pub label: String,
}

/// Typed argument passed to a component `use` declaration in an assembly.
#[derive(Debug, Clone, PartialEq)]
pub struct PassedParameter {
    pub name: String,
    pub kind: ParameterType,
    pub value: f64,
    /// True when the assembly expression carried an explicit unit or typed parameter dimension.
    pub explicit_type: bool,
}

/// Joint connection summary in an [`AssemblyContract`].
#[derive(Debug, Clone, PartialEq)]
pub struct JointContract {
    pub name: String,
    pub kind: String,
    pub parent: String,
    pub child: String,
    pub parent_component: Option<String>,
    pub parent_frame: Option<String>,
    pub child_component: String,
    pub child_frame: String,
    pub same_way: bool,
    pub angle_deg: f64,
    pub travel_mm: f64,
}

/// Check requirement summary in an [`AssemblyContract`].
#[derive(Debug, Clone, PartialEq)]
pub struct CheckContract {
    pub kind: String,
    pub components: Vec<String>,
    pub min_mm: Option<f64>,
}

/// Interface contract for one component `use` declaration in an assembly.
#[derive(Debug, Clone, PartialEq)]
pub struct ComponentContract {
    pub id: String,
    pub file: String,
    pub nested: bool,
    pub copies: usize,
    pub mirror: Option<String>,
    pub source_hash: Option<String>,
    pub overridden: bool,
    pub passed_parameters: Vec<String>,
    /// Evaluated argument types and values passed to this `use` declaration.
    pub passed_parameter_values: Vec<PassedParameter>,
    pub published_parameters: Vec<ContractParameter>,
    /// Exact frame names required on this component by assembly joints and `pin_slot` relationships.
    pub required_frames: Vec<String>,
    /// Frame names declared in the component source.
    pub published_frames: Vec<String>,
    /// Required frames that are not declared in the component source.
    pub missing_required_frames: Vec<String>,
    /// Names of assembly joints connected to this component.
    pub connected_joints: Vec<String>,
    /// Assembly checks referencing this component (`no_collisions` or `clearance`).
    pub referenced_by_checks: Vec<String>,
    /// Non-fatal parse/read diagnostic if the component file is missing or currently invalid.
    pub error: Option<String>,
}

/// Machine-readable interface contract for a Partdown assembly (#256).
#[derive(Debug, Clone, PartialEq)]
pub struct AssemblyContract {
    pub name: String,
    pub version: crate::LanguageVersion,
    pub parameters: Vec<Parameter>,
    pub assembly_frames: Vec<String>,
    pub poses: BTreeMap<String, BTreeMap<String, f64>>,
    pub components: Vec<ComponentContract>,
    pub joints: Vec<JointContract>,
    pub checks: Vec<CheckContract>,
}

/// Placed component metadata recorded during assembly integration.
#[derive(Debug, Clone, PartialEq)]
pub struct PlacedComponentInfo {
    pub id: String,
    pub file: String,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub world_frames: BTreeMap<String, Frame>,
    pub local_frames: BTreeMap<String, Frame>,
    pub source_hash: String,
    pub params_key: String,
    pub mirror: Option<u8>,
    pub has_external_deps: bool,
    pub result_id: Option<String>,
    pub reused_from_cache: bool,
    pub overridden: bool,
}

/// One colliding component pair with the 3D overlap AABB and midpoint.
#[derive(Debug, Clone, PartialEq)]
pub struct CollisionPair {
    pub a: String,
    pub b: String,
    pub overlap_bbox_min_mm: [f64; 3],
    pub overlap_bbox_max_mm: [f64; 3],
    pub location_mm: [f64; 3],
}

/// Frame origin/axis movement measured between a baseline and new component revision.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameDrift {
    pub name: String,
    pub origin_delta_mm: f64,
    pub axis_angle_deg: f64,
    pub required: bool,
}

/// Interface drift for one changed component relative to an [`AssemblyBaseline`].
#[derive(Debug, Clone, PartialEq)]
pub struct InterfaceChange {
    pub component: String,
    pub added_frames: Vec<String>,
    pub removed_frames: Vec<String>,
    pub moved_frames: Vec<FrameDrift>,
    pub required_frames_unchanged: bool,
}

/// Immutable baseline snapshot captured from an assembly integration so subsequent
/// edits can selectively reuse clean pairwise checks and report exact interface/spatial diffs.
#[derive(Debug, Clone)]
pub struct AssemblyBaseline {
    pub snapshot_fingerprint: String,
    pub components: BTreeMap<String, PlacedComponentInfo>,
    pub clean_collision_pairs: BTreeSet<(String, String)>,
    pub clearance_results: BTreeMap<(String, String, u64), CheckResult>,
}

/// Full report returned by [`integrate_assembly`].
pub struct AssemblyIntegrationReport {
    pub assembly: Assembly,
    pub baseline: AssemblyBaseline,
    pub snapshot_fingerprint: String,
    pub passed: bool,
    pub components: Vec<PlacedComponentInfo>,
    pub changed_components: Vec<String>,
    pub moved_components: Vec<String>,
    pub reused_components: Vec<String>,
    pub interface_changes: Vec<InterfaceChange>,
    pub spatially_affected_pairs: Vec<[String; 2]>,
    pub collisions: Vec<CollisionPair>,
    pub rechecked_pairs: usize,
    pub reused_clean_pairs: usize,
    pub affected_components: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct ComponentCacheKey {
    scope: String,
    source_hash: String,
    params_key: String,
    mirror: Option<u8>,
}

struct CachedComponent {
    instance: Instance,
    approx_bytes: usize,
    last_used: u64,
}

/// Bounded LRU cache of compiled, self-contained assembly component B-reps (#256).
pub struct ComponentCache {
    entries: BTreeMap<ComponentCacheKey, CachedComponent>,
    max_entries: usize,
    max_bytes: usize,
    used_bytes: usize,
    tick: u64,
}

impl Default for ComponentCache {
    fn default() -> Self {
        Self::with_limits(
            DEFAULT_COMPONENT_CACHE_ENTRIES,
            DEFAULT_COMPONENT_CACHE_BYTES,
        )
    }
}

impl ComponentCache {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_limits(max_entries: usize, max_bytes: usize) -> Self {
        Self {
            entries: BTreeMap::new(),
            max_entries: max_entries.max(1),
            max_bytes,
            used_bytes: 0,
            tick: 0,
        }
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn approx_bytes(&self) -> usize {
        self.used_bytes
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.used_bytes = 0;
    }

    pub fn evict_to_budget(&mut self, max_bytes: usize) {
        self.max_bytes = max_bytes;
        self.evict_if_needed();
    }

    fn get(&mut self, key: &ComponentCacheKey) -> Option<Instance> {
        self.tick = self.tick.wrapping_add(1);
        let tick = self.tick;
        let entry = self.entries.get_mut(key)?;
        entry.last_used = tick;
        Some(entry.instance.clone())
    }

    fn insert(&mut self, key: ComponentCacheKey, instance: Instance) {
        let approx_bytes = estimate_instance_bytes(&instance);
        if approx_bytes > self.max_bytes {
            return;
        }
        if let Some(old) = self.entries.remove(&key) {
            self.used_bytes = self.used_bytes.saturating_sub(old.approx_bytes);
        }
        self.tick = self.tick.wrapping_add(1);
        self.entries.insert(
            key,
            CachedComponent {
                instance,
                approx_bytes,
                last_used: self.tick,
            },
        );
        self.used_bytes = self.used_bytes.saturating_add(approx_bytes);
        self.evict_if_needed();
    }

    fn evict_if_needed(&mut self) {
        while self.entries.len() > self.max_entries || self.used_bytes > self.max_bytes {
            let Some(oldest_key) = self
                .entries
                .iter()
                .min_by_key(|(_, v)| v.last_used)
                .map(|(k, _)| k.clone())
            else {
                break;
            };
            if let Some(removed) = self.entries.remove(&oldest_key) {
                self.used_bytes = self.used_bytes.saturating_sub(removed.approx_bytes);
            }
        }
    }
}

fn brep_approx_bytes(b: &Brep) -> usize {
    let faces = b.face_ids().count();
    let edges = b.edge_ids().count();
    let verts = b.vertex_ids().count();
    faces * 1024 + edges * 256 + verts * 128
}

fn estimate_instance_bytes(inst: &Instance) -> usize {
    let mut total = brep_approx_bytes(&inst.solid);
    let frames = inst.frames.len() + inst.sets.values().map(Vec::len).sum::<usize>();
    total += frames * 96;
    for leaf_body in inst.leaves.values() {
        total += brep_approx_bytes(leaf_body);
    }
    let mut seen_protos = BTreeSet::new();
    for leaf in &inst.placed_parts {
        let ptr = Arc::as_ptr(&leaf.proto_solid) as usize;
        if seen_protos.insert(ptr) {
            total += brep_approx_bytes(&leaf.proto_solid);
        }
        if let Some(ref ps) = leaf.placed_solid {
            total += brep_approx_bytes(ps);
        }
    }
    for mech_body in inst.mech.solids.values() {
        total += brep_approx_bytes(mech_body);
    }
    total += inst.mech.joints.len() * 128;
    total += inst.mass_entries.len() * 96;
    total += inst.warnings.iter().map(|w| w.len() + 24).sum::<usize>();
    total.max(4096)
}

fn mirror_tag(plane: Option<Plane>) -> Option<u8> {
    plane.map(|p| match p {
        Plane::Xy => 0,
        Plane::Xz => 1,
        Plane::Yz => 2,
    })
}

fn plane_name(plane: Plane) -> &'static str {
    match plane {
        Plane::Xy => "xy",
        Plane::Xz => "xz",
        Plane::Yz => "yz",
    }
}

fn norm_zero(x: f64) -> f64 {
    if x == 0.0 { 0.0 } else { x }
}

fn canonical_params_key(params: &Overrides) -> String {
    canonical_overrides_key(params)
}

fn canonical_numeric_params_key(overrides: &BTreeMap<String, f64>) -> String {
    canonical_overrides_key(&numeric_overrides(overrides))
}

fn transform_has_import(tr: &crate::ast::Transform) -> bool {
    use crate::ast::Transform;
    match tr {
        Transform::Spread { field, .. } => profile_has_import(field),
        Transform::Choice(list, _) | Transform::LiteralChoice(list, _) => {
            list.iter().any(transform_has_import)
        }
        Transform::Mirrored(inner, _) => transform_has_import(inner),
        _ => false,
    }
}

fn sculpt_item_has_import(item: &crate::ast::SculptItem) -> bool {
    use crate::ast::SculptItem;
    match item {
        SculptItem::Slab(slab) => slab
            .outline
            .profiles
            .iter()
            .any(|(_, p)| profile_has_import(p)),
        SculptItem::Group(items, _, _, _) => items.iter().any(sculpt_item_has_import),
        SculptItem::SharpCut(item, _) => sculpt_item_has_import(item),
        _ => false,
    }
}

fn expr_has_import(expr: &crate::ast::Expr) -> bool {
    use crate::ast::ExprKind;
    match &expr.kind {
        ExprKind::Formula(_, p) => profile_has_import(p),
        ExprKind::Pattern(tr) => transform_has_import(tr),
        ExprKind::Function(_, inner) => expr_has_import(inner),
        ExprKind::IndexComponent(_, index, axis) => expr_has_import(index) || expr_has_import(axis),
        ExprKind::Negate(inner) | ExprKind::Index(_, inner) => expr_has_import(inner),
        ExprKind::List(items) | ExprKind::Call(_, items) => items.iter().any(expr_has_import),
        ExprKind::Select(items, idx) => items.iter().any(expr_has_import) || expr_has_import(idx),
        ExprKind::Binary(a, _, b) => expr_has_import(a) || expr_has_import(b),
        ExprKind::Pair(p) => p.iter().any(expr_has_import),
        ExprKind::Triple(t) => t.iter().any(expr_has_import),
        _ => false,
    }
}

fn profile_has_import(p: &Profile) -> bool {
    match p {
        Profile::Import { .. } => true,
        Profile::SculptGroup(item) => sculpt_item_has_import(item),
        Profile::Offset(inner, _) | Profile::Round(inner, _) => profile_has_import(inner),
        Profile::Transform(inner, tr) => profile_has_import(inner) || transform_has_import(tr),
        Profile::Combine(a, _, b) => profile_has_import(a) || profile_has_import(b),
        _ => false,
    }
}

/// Returns true if a parsed `.part` references any external sibling file (`.part`, `.step`, `.stl`, `.svg`).
/// Self-contained parts can be safely cached in [`ComponentCache`] by source hash + parameter overrides alone.
fn part_has_sibling_deps(part: &Part) -> bool {
    if !part.imports.is_empty() {
        return true;
    }
    for b in &part.bindings {
        if expr_has_import(&b.value) {
            return true;
        }
    }
    for stmt in &part.history {
        match stmt {
            Statement::StepStock { .. }
            | Statement::Mesh { .. }
            | Statement::Tool(..)
            | Statement::Import {
                source: PartRef::File(_),
                ..
            }
            | Statement::CutTool {
                source: PartRef::File(_),
                ..
            } => return true,
            #[cfg(feature = "experimental")]
            Statement::StepFile(..) => return true,
            Statement::Let(_, expr) if expr_has_import(expr) => return true,
            Statement::Parameter(b) if expr_has_import(&b.value) => return true,
            Statement::Sketch(s) if s.profiles.iter().any(|(_, p)| profile_has_import(p)) => {
                return true;
            }
            Statement::Sculpt(_, sc)
                if sc
                    .outline
                    .profiles
                    .iter()
                    .any(|(_, p)| profile_has_import(p)) =>
            {
                return true;
            }
            Statement::Limbs(_, items, _, slab)
                if items.iter().any(sculpt_item_has_import)
                    || slab.as_ref().is_some_and(|sl| {
                        sl.outline
                            .profiles
                            .iter()
                            .any(|(_, p)| profile_has_import(p))
                    }) =>
            {
                return true;
            }
            Statement::Drill { at, .. } if transform_has_import(at) => return true,
            _ => {}
        }
    }
    false
}

fn resolve_root_and_stack(path: &Path) -> Result<(PathBuf, BTreeSet<PathBuf>)> {
    match path.canonicalize() {
        Ok(canon) if canon.is_dir() => Ok((canon, BTreeSet::new())),
        Ok(canon) => {
            let root = canon
                .parent()
                .ok_or_else(|| Error::io("missing assembly directory"))?
                .to_path_buf();
            Ok((root, BTreeSet::from([canon])))
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            let parent = match path.parent() {
                Some(p) if !p.as_os_str().is_empty() => p,
                _ => Path::new("."),
            };
            let root = parent.canonicalize()?;
            Ok((root, BTreeSet::new()))
        }
        Err(e) => Err(e.into()),
    }
}

fn split_component_frame(endpoint: &str) -> (Option<String>, Option<String>) {
    if let Some((comp, frame)) = endpoint.split_once('.') {
        (Some(comp.to_owned()), Some(frame.to_owned()))
    } else {
        (None, Some(endpoint.to_owned()))
    }
}

fn base_component_id(id: &str) -> &str {
    id.split('[').next().unwrap_or(id)
}

pub(super) fn match_override<'a>(
    u: &Use,
    overrides: &'a BTreeMap<String, ComponentOverride>,
    used: &mut BTreeSet<String>,
) -> Option<&'a ComponentOverride> {
    if let Some(ov) = overrides.get(&u.id) {
        used.insert(u.id.clone());
        return Some(ov);
    }
    let base = base_component_id(&u.id);
    if base != u.id
        && let Some(ov) = overrides.get(base)
    {
        used.insert(base.to_owned());
        return Some(ov);
    }
    if let Some(ov) = overrides.get(&u.file) {
        used.insert(u.file.clone());
        return Some(ov);
    }
    None
}

fn collect_required_frames_per_component(plan: &Plan) -> BTreeMap<String, BTreeSet<String>> {
    let mut req: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for j in &plan.joints {
        if let Some((comp, frame)) = j.parent.split_once('.') {
            req.entry(base_component_id(comp).to_owned())
                .or_default()
                .insert(frame.split('[').next().unwrap_or(frame).to_owned());
        }
        if let Some((comp, frame)) = j.child.split_once('.') {
            req.entry(base_component_id(comp).to_owned())
                .or_default()
                .insert(frame.split('[').next().unwrap_or(frame).to_owned());
        }
    }
    for rel in plan.relationships.values() {
        let eps = match rel {
            Relationship::PinSlot { slot, pin, .. } => Some([slot, pin]),
            Relationship::Revolute { a, b, .. } => Some([a, b]),
            _ => None,
        };
        if let Some(eps) = eps {
            for ep in eps {
                if let Some((comp, frame)) = ep.split_once('.') {
                    req.entry(base_component_id(comp).to_owned())
                        .or_default()
                        .insert(frame.split('[').next().unwrap_or(frame).to_owned());
                }
            }
        }
    }
    req
}

/// Extract the machine-readable interface contract for a Partdown assembly without
/// building 3D B-rep geometry (#256).
pub fn inspect_assembly_contract(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    component_overrides: &BTreeMap<String, ComponentOverride>,
    _options: CompileOptions,
) -> Result<AssemblyContract> {
    for key in component_overrides.keys() {
        validate_override_key(key)?;
    }
    let (root, _) = resolve_root_and_stack(path)?;
    let plan = super::parse_with_components(
        source,
        &numeric_overrides(overrides),
        Some(&root),
        component_overrides,
    )
    .map_err(|e| e.resolve_byte(source))?;
    let req_frames = collect_required_frames_per_component(&plan);

    let mut joints = Vec::with_capacity(plan.joints.len());
    let mut comp_joints: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for j in &plan.joints {
        let (parent_component, parent_frame) = split_component_frame(&j.parent);
        let (child_component, child_frame) = match j.child.split_once('.') {
            Some((c, f)) => (c.to_owned(), f.to_owned()),
            None => (j.child.clone(), String::new()),
        };
        if let Some(pc) = &parent_component {
            comp_joints
                .entry(base_component_id(pc).to_owned())
                .or_default()
                .insert(j.name.clone());
        }
        comp_joints
            .entry(base_component_id(&child_component).to_owned())
            .or_default()
            .insert(j.name.clone());
        joints.push(JointContract {
            name: j.name.clone(),
            kind: j.kind.to_owned(),
            parent: j.parent.clone(),
            child: j.child.clone(),
            parent_component,
            parent_frame,
            child_component,
            child_frame,
            same_way: j.same,
            angle_deg: j.angle,
            travel_mm: j.travel,
        });
    }

    let mut checks = Vec::with_capacity(plan.checks.len());
    let mut comp_checks: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let has_no_collisions = plan
        .checks
        .iter()
        .any(|c| matches!(c, Check::NoCollisions(_) | Check::NoCollisionsSweep { .. }));
    for c in &plan.checks {
        match c {
            Check::NoCollisions(_) => checks.push(CheckContract {
                kind: "no_collisions".into(),
                components: Vec::new(),
                min_mm: None,
            }),
            Check::NoCollisionsSweep { axes, .. } => checks.push(CheckContract {
                kind: "no_collisions_sweep".into(),
                components: axes.iter().map(|a| a.axis.clone()).collect(),
                min_mm: None,
            }),
            Check::Clearance(a, b, min, _) => {
                let label = format!("clearance({a}, {b}) >= {min} mm");
                comp_checks
                    .entry(base_component_id(a).to_owned())
                    .or_default()
                    .insert(label.clone());
                comp_checks
                    .entry(base_component_id(b).to_owned())
                    .or_default()
                    .insert(label);
                checks.push(CheckContract {
                    kind: "clearance".into(),
                    components: vec![a.clone(), b.clone()],
                    min_mm: Some(*min),
                });
            }
        }
    }

    let mut used_overrides = BTreeSet::new();
    let mut components = Vec::with_capacity(plan.uses.len());
    for u in &plan.uses {
        let ov = match_override(u, component_overrides, &mut used_overrides).or_else(|| {
            if u.copies > 1 {
                for i in 0..u.copies {
                    let idx_key = format!("{}[{i}]", u.id);
                    if let Some(found) = component_overrides.get(&idx_key) {
                        used_overrides.insert(idx_key);
                        return Some(found);
                    }
                }
            }
            None
        });
        // Mark any additional indexed override keys targeting copies of this component as used.
        if u.copies > 1 {
            for i in 0..u.copies {
                let idx_key = format!("{}[{i}]", u.id);
                if component_overrides.contains_key(&idx_key) {
                    used_overrides.insert(idx_key);
                }
            }
        }
        let text_res: Result<(String, bool)> = if let Some(ov) = ov {
            if ov.is_assembly != u.nested {
                Err(Error::model(format!(
                    "component override for '{}' has mismatched document kind (expected {})",
                    u.id,
                    if u.nested { "assembly" } else { "part" }
                )))
            } else {
                Ok((ov.source.clone(), true))
            }
        } else {
            let ext = if u.nested { ".asm" } else { ".part" };
            if !validate_sibling_name(&u.file, &[ext]) {
                Err(Error::io("expected sibling component").with_file(&u.file))
            } else {
                resolve_sibling_file(&root, &u.file, true, Some(1_048_576), "invalid component")
                    .map_err(|e| e.with_file(&u.file))
                    .and_then(|(p, _)| {
                        fs::read_to_string(&p)
                            .map(|t| (t, false))
                            .map_err(|e| Error::from(e).with_file(&u.file))
                    })
            }
        };

        let required: Vec<String> = req_frames
            .get(&u.id)
            .map(|s| s.iter().cloned().collect())
            .unwrap_or_default();
        let mut published_parameters = Vec::new();
        let mut published_frames = Vec::new();
        let mut source_hash = None;
        let mut overridden = false;
        let mut error = None;

        match text_res {
            Ok((text, is_ov)) => {
                overridden = is_ov;
                source_hash = Some(fnv64_hex(text.as_bytes()));
                if u.nested {
                    match super::parse_with_components(
                        &text,
                        &u.params,
                        Some(&root),
                        &BTreeMap::new(),
                    ) {
                        Ok(sub) => {
                            for p in sub.parameters {
                                published_parameters.push(ContractParameter {
                                    name: p.name,
                                    kind: p.kind,
                                    label: p.label,
                                });
                            }
                            for name in sub.frames.keys() {
                                if name != "world" {
                                    published_frames.push(name.clone());
                                }
                            }
                            // Nested subassemblies also expose child component frames under `<child>.<frame>`.
                            for cu in &sub.uses {
                                published_frames.push(format!("{}.*", cu.id));
                            }
                        }
                        Err(e) => error = Some(e.in_file(&u.file, &text).to_string()),
                    }
                } else {
                    match crate::parse(&text) {
                        Ok(part) => {
                            for b in &part.bindings {
                                if let BindingKind::Parameter { kind, label, .. } = &b.kind {
                                    published_parameters.push(ContractParameter {
                                        name: b.name.clone(),
                                        kind: *kind,
                                        label: label.clone(),
                                    });
                                }
                            }
                            for stmt in &part.history {
                                if let Statement::Parameter(b) = stmt
                                    && let BindingKind::Parameter { kind, label, .. } = &b.kind
                                {
                                    published_parameters.push(ContractParameter {
                                        name: b.name.clone(),
                                        kind: *kind,
                                        label: label.clone(),
                                    });
                                }
                            }
                            for f in &part.frames {
                                published_frames.push(f.name.clone());
                            }
                        }
                        Err(e) => error = Some(e.in_file(&u.file, &text).to_string()),
                    }
                }
            }
            Err(e) => error = Some(e.to_string()),
        }

        let missing_required_frames = if error.is_none() && !u.nested {
            required
                .iter()
                .filter(|r| !published_frames.iter().any(|p| p == *r))
                .cloned()
                .collect()
        } else {
            Vec::new()
        };

        let mut referenced_by_checks: Vec<String> = comp_checks
            .remove(&u.id)
            .map(|s| s.into_iter().collect())
            .unwrap_or_default();
        if has_no_collisions {
            referenced_by_checks.insert(0, "no_collisions()".into());
        }

        let passed_parameter_values: Vec<PassedParameter> = u
            .params
            .iter()
            .map(|(name, val)| {
                let (kind, value, explicit_type) = val.inferred_parameter();
                PassedParameter {
                    name: name.clone(),
                    kind,
                    value,
                    explicit_type,
                }
            })
            .collect();

        components.push(ComponentContract {
            id: u.id.clone(),
            file: u.file.clone(),
            nested: u.nested,
            copies: u.copies,
            mirror: u.mirror.map(|m| plane_name(m).to_owned()),
            source_hash,
            overridden,
            passed_parameters: u.params.keys().cloned().collect(),
            passed_parameter_values,
            published_parameters,
            required_frames: required,
            published_frames,
            missing_required_frames,
            connected_joints: comp_joints
                .remove(&u.id)
                .map(|s| s.into_iter().collect())
                .unwrap_or_default(),
            referenced_by_checks,
            error,
        });
    }

    for key in component_overrides.keys() {
        if !used_overrides.contains(key) {
            return Err(Error::model(format!("unknown component override '{key}'")));
        }
    }

    let assembly_frames = plan
        .frames
        .keys()
        .filter(|k| k.as_str() != "world")
        .cloned()
        .collect();

    Ok(AssemblyContract {
        name: plan.name,
        version: plan.version,
        parameters: plan.parameters,
        assembly_frames,
        poses: plan.poses,
        components,
        joints,
        checks,
    })
}

struct LoadedComponentMeta {
    instance: Instance,
    nested: Option<NestedAssemblyProto>,
    local_frames: Frames,
    file: String,
    source_hash: String,
    params_key: String,
    mirror: Option<u8>,
    has_external_deps: bool,
    result_id: Option<String>,
    reused_from_cache: bool,
    overridden: bool,
}

struct CachedLoader<'a> {
    root: &'a Path,
    stack: BTreeSet<PathBuf>,
    remaining: usize,
    max_import_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
    component_overrides: &'a BTreeMap<String, ComponentOverride>,
    used_overrides: BTreeSet<String>,
    cache: &'a mut ComponentCache,
    top_level: bool,
}

impl CachedLoader<'_> {
    fn load(&mut self, u: &Use) -> Result<LoadedComponentMeta> {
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

        let ov = if self.top_level {
            match_override(u, self.component_overrides, &mut self.used_overrides).cloned()
        } else {
            None
        };

        let (virtual_path, scope_key, text, overridden, precompiled) = if let Some(ov) = ov {
            if ov.is_assembly != u.nested {
                return Err(Error::model(format!(
                    "component override for '{}' has mismatched document kind (expected {})",
                    u.id,
                    if u.nested { "assembly" } else { "part" }
                ))
                .with_byte(u.span));
            }
            // Pin overridden component imports strictly to the canonical assembly root directory
            // (never `self.root.join(&u.file)`, which could follow an out-of-tree symlink).
            let anchor = self.root.to_path_buf();
            let scope = format!("override:{}", u.file);
            (anchor, scope, ov.source.clone(), true, Some(ov))
        } else {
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
            let scope = path.to_string_lossy().into_owned();
            (path, scope, text, false, None)
        };

        let source_hash = fnv64_hex(text.as_bytes());
        let mirror = mirror_tag(u.mirror);
        let mut effective_params_key = canonical_params_key(&u.params);
        let mut result_id = None;
        let cache_key = ComponentCacheKey {
            scope: scope_key.clone(),
            source_hash: source_hash.clone(),
            params_key: effective_params_key.clone(),
            mirror,
        };

        let (instance, nested_proto, reused_from_cache, has_external_deps) = if u.nested {
            let sub =
                super::parse_with_components(&text, &u.params, Some(self.root), &BTreeMap::new())
                    .map_err(|e| e.in_file(&u.file, &text))?;
            let prev_top = self.top_level;
            self.top_level = false;
            let solved = self
                .solve_nested(sub)
                .map_err(|e| e.in_file(&u.file, &text));
            self.top_level = prev_top;
            let (sub_prepared, inst) = solved?;
            if let Some(failed) = inst.checks.iter().find(|c| !c.passed) {
                if !overridden {
                    self.stack.remove(&virtual_path);
                }
                return Err(Error::model(failed.detail.clone())
                    .with_byte_opt(failed.byte)
                    .in_file(&u.file, &text));
            }
            (
                apply_mirror_and_sets(inst, u.mirror, &u.file)?,
                Some(NestedAssemblyProto {
                    prepared: sub_prepared,
                    file: u.file.clone(),
                    source: text.clone(),
                    mirror: u.mirror,
                }),
                false,
                true,
            )
        } else if let Some(ov) = &precompiled
            && let Some(compiled) = &ov.compiled
            && u.params.is_empty()
        {
            result_id = ov.result_id.clone();
            effective_params_key = canonical_numeric_params_key(&ov.compiled_overrides);
            let m = compiled.model();
            let solid = compiled.solid().clone();
            let resolved_colors = crate::render::resolve_model_colors(m, &solid);
            let leaf = LeafPart {
                rel_id: String::new(),
                proto_key: PrototypeKey {
                    source_key: format!("{scope_key}:{source_hash}"),
                    params_key: effective_params_key.clone(),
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
            let entry = mech_audit::component_mass_from_part(m, &solid);
            let comp_warnings =
                super::format_component_warnings(&u.file, &text, compiled.warnings());
            let inst = Instance {
                relationships: Relationships::new(),
                physics: PhysicsMap::new(),
                uses_facets: m.uses_facets(),
                has_component_pmi: !m.pmi.is_empty(),
                warnings: comp_warnings,
                solid,
                leaves: BTreeMap::new(),
                frames: m.frames.clone(),
                sets: m.frame_sets.clone(),
                checks: Vec::new(),
                placed_parts: vec![leaf],
                mass_entries: vec![entry],
                mech: mech_audit::MechAuditData::default(),
            };
            (
                apply_mirror_and_sets(inst, u.mirror, &u.file)?,
                None,
                true,
                false,
            )
        } else if let Some(cached) = self.cache.get(&cache_key) {
            (cached, None, true, false)
        } else {
            let part = crate::parse(&text).map_err(|e| {
                if !overridden {
                    self.stack.remove(&virtual_path);
                }
                e.in_file(&u.file, &text)
            })?;
            let has_deps = part_has_sibling_deps(&part);
            let compile_opts = CompileOptions {
                max_import_bytes: self.max_import_bytes,
                max_stl_triangles: self.max_stl_triangles,
            };
            let compiled = compile_component(&part, &u.params, &virtual_path, compile_opts)
                .map_err(|e| {
                    if !overridden {
                        self.stack.remove(&virtual_path);
                    }
                    e.in_file(&u.file, &text)
                })?;
            let has_component_pmi = !compiled.model().pmi.is_empty();
            let (m, solid, raw_warnings) = compiled.into_parts_and_warnings();
            let comp_warnings = super::format_component_warnings(&u.file, &text, &raw_warnings);
            let resolved_colors = crate::render::resolve_model_colors(&m, &solid);
            let leaf = LeafPart {
                rel_id: String::new(),
                proto_key: PrototypeKey {
                    source_key: format!("{scope_key}:{source_hash}"),
                    params_key: effective_params_key.clone(),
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
            let inst = Instance {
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
            };
            let inst = apply_mirror_and_sets(inst, u.mirror, &u.file)?;
            if !has_deps {
                self.cache.insert(cache_key, inst.clone());
            }
            (inst, None, false, has_deps)
        };

        if !overridden {
            self.stack.remove(&virtual_path);
        }

        let local_frames = instance.frames.clone();
        Ok(LoadedComponentMeta {
            instance,
            nested: nested_proto,
            local_frames,
            file: u.file.clone(),
            source_hash,
            params_key: effective_params_key,
            mirror,
            has_external_deps,
            result_id,
            reused_from_cache,
            overridden,
        })
    }

    fn solve_nested(&mut self, plan: Plan) -> Result<(Arc<PreparedAssembly>, Instance)> {
        let mut inner = Loader {
            root: self.root,
            stack: self.stack.clone(),
            remaining: self.remaining,
            max_import_bytes: self.max_import_bytes,
            max_stl_triangles: self.max_stl_triangles,
        };
        let res = inner.prepare_nested(plan)?;
        self.remaining = inner.remaining;
        Ok(res)
    }
}

fn boxes_overlap_with_margin(a: &Aabb, b: &Aabb, margin: f64) -> bool {
    a.max.x + margin >= b.min.x
        && b.max.x + margin >= a.min.x
        && a.max.y + margin >= b.min.y
        && b.max.y + margin >= a.min.y
        && a.max.z + margin >= b.min.z
        && b.max.z + margin >= a.min.z
}

fn root_of_leaf(id: &str) -> &str {
    id.split('.').next().unwrap_or(id)
}

fn ordered_pair(a: &str, b: &str) -> (String, String) {
    if a <= b {
        (a.to_owned(), b.to_owned())
    } else {
        (b.to_owned(), a.to_owned())
    }
}

fn frame_drift(old: &Frame, new: &Frame) -> (f64, f64) {
    let origin_delta = v(old.origin).dist(v(new.origin));
    let dot_z = v(old.z).dot(v(new.z)).clamp(-1.0, 1.0);
    let dot_x = v(old.x).dot(v(new.x)).clamp(-1.0, 1.0);
    let angle_deg = dot_z.acos().max(dot_x.acos()).to_degrees();
    (origin_delta, angle_deg)
}

fn world_pose_moved(old: &PlacedComponentInfo, new: &PlacedComponentInfo) -> bool {
    for i in 0..3 {
        if (old.bbox_min_mm[i] - new.bbox_min_mm[i]).abs() > FRAME_ORIGIN_EPS_MM
            || (old.bbox_max_mm[i] - new.bbox_max_mm[i]).abs() > FRAME_ORIGIN_EPS_MM
        {
            return true;
        }
    }
    if old.world_frames.len() != new.world_frames.len() {
        return true;
    }
    for (k, old_f) in &old.world_frames {
        let Some(new_f) = new.world_frames.get(k) else {
            return true;
        };
        let (od, ad) = frame_drift(old_f, new_f);
        if od > FRAME_ORIGIN_EPS_MM || ad > FRAME_ANGLE_EPS_DEG {
            return true;
        }
    }
    false
}

/// Integrate an assembly with optional virtual component overrides, shared [`ComponentCache`],
/// and optional [`AssemblyBaseline`] for selective pairwise validation and interface/spatial
/// impact reporting (#256).
pub fn integrate_assembly(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    component_overrides: &BTreeMap<String, ComponentOverride>,
    baseline: Option<&AssemblyBaseline>,
    cache: &mut ComponentCache,
    options: CompileOptions,
) -> Result<AssemblyIntegrationReport> {
    let asm_options = AssemblyOptions {
        max_import_bytes: options.max_import_bytes,
        max_stl_triangles: options.max_stl_triangles,
        ..Default::default()
    };
    integrate_assembly_with_options(
        source,
        path,
        overrides,
        component_overrides,
        baseline,
        cache,
        &asm_options,
    )
}

/// Integrate an assembly with explicit [`AssemblyOptions`] (named pose activation,
/// `check_all_poses`, or `sweep_steps`) in addition to component overrides, caching,
/// and selective baseline validation.
pub fn integrate_assembly_with_options(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    component_overrides: &BTreeMap<String, ComponentOverride>,
    baseline: Option<&AssemblyBaseline>,
    cache: &mut ComponentCache,
    asm_options: &AssemblyOptions,
) -> Result<AssemblyIntegrationReport> {
    for key in component_overrides.keys() {
        validate_override_key(key)?;
    }
    integrate_assembly_inner(
        source,
        path,
        overrides,
        component_overrides,
        baseline,
        cache,
        asm_options,
    )
    .map_err(|e| e.resolve_byte(source))
}

fn integrate_assembly_inner(
    source: &str,
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    component_overrides: &BTreeMap<String, ComponentOverride>,
    baseline: Option<&AssemblyBaseline>,
    cache: &mut ComponentCache,
    asm_options: &AssemblyOptions,
) -> Result<AssemblyIntegrationReport> {
    let (root, stack) = resolve_root_and_stack(path)?;
    let plan = super::parse_with_components(
        source,
        &numeric_overrides(overrides),
        Some(&root),
        component_overrides,
    )?;
    let active_overrides = lookup_pose_overrides(&plan.poses, asm_options.pose.as_deref())?;
    let version = plan.version;
    let parameters = plan.parameters.clone();
    let poses = plan.poses.clone();
    let name = plan.name.clone();
    let req_frames = collect_required_frames_per_component(&plan);
    let joint_links: Vec<(Option<String>, String)> = plan
        .joints
        .iter()
        .map(|j| {
            let parent = j
                .parent
                .split_once('.')
                .map(|(c, _)| base_component_id(c).to_owned());
            let child = j
                .child
                .split_once('.')
                .map(|(c, _)| base_component_id(c).to_owned())
                .unwrap_or_else(|| j.child.clone());
            (parent, child)
        })
        .collect();

    let mut loader = CachedLoader {
        root: &root,
        stack,
        remaining: 128,
        max_import_bytes: asm_options.max_import_bytes,
        max_stl_triangles: asm_options.max_stl_triangles,
        component_overrides,
        used_overrides: BTreeSet::new(),
        cache,
        top_level: true,
    };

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
            return Err(
                Error::model("unresolved frame, disconnected component or cyclic joint")
                    .with_byte(j_span),
            );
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
    let mut steps: Vec<PlacementStep> = Vec::with_capacity(pending.len());
    let mut step_meta: Vec<LoadedComponentMeta> = Vec::with_capacity(pending.len());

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
        let loaded = loader.load(&u)?;
        uses_facets |= loaded.instance.uses_facets;
        has_component_pmi |= loaded.instance.has_component_pmi;
        super::push_unique_strings(&mut warnings, &loaded.instance.warnings);
        let cur_step_idx = steps.len();
        if let Some((j, reversed)) = picked {
            let (source_ep, target_ep) = if reversed {
                (&j.parent, &j.child)
            } else {
                (&j.child, &j.parent)
            };
            let key = source_ep.split_once('.').unwrap().1.to_owned();
            if !loaded.instance.frames.contains_key(&key) {
                return Err(Error::model(format!("unknown frame {source_ep}")).with_byte(j.span));
            }
            let parent_step = endpoint_component(target_ep).and_then(|pc| {
                comp_step_idx
                    .get(pc)
                    .or_else(|| comp_step_idx.get(pc.split('[').next().unwrap_or(pc)))
                    .copied()
            });
            if !reversed && let Some(&target_len) = known_sets.get(&j.parent) {
                if target_len != u.copies {
                    return Err(Error::model("wrong number of copies for joint").with_byte(j.span));
                }
                for idx in 0..u.copies {
                    for fk in loaded.instance.frames.keys() {
                        known_frames.insert(format!("{}[{idx}].{fk}", u.id));
                    }
                    let cid = format!("{}[{idx}]", u.id);
                    components.insert(cid.clone());
                    comp_step_idx.insert(cid, cur_step_idx);
                }
                comp_step_idx.insert(u.id.clone(), cur_step_idx);
                let proto = loaded.instance.clone();
                let nested = loaded.nested.clone();
                steps.push(PlacementStep::FrameSetCopies {
                    id: u.id,
                    copies: u.copies,
                    joint: j,
                    source_key: key,
                    parent_step,
                    proto,
                    nested,
                });
                step_meta.push(loaded);
                continue;
            }
            if u.copies != 1 {
                return Err(Error::model("copies require a frame set").with_byte(u.span));
            }
            for fk in loaded.instance.frames.keys() {
                known_frames.insert(format!("{}.{fk}", u.id));
            }
            for (sk, sv) in &loaded.instance.sets {
                known_sets.insert(format!("{}.{sk}", u.id), sv.len());
            }
            components.insert(u.id.clone());
            comp_step_idx.insert(u.id.clone(), cur_step_idx);
            let proto = loaded.instance.clone();
            let nested = loaded.nested.clone();
            steps.push(PlacementStep::Single {
                id: u.id,
                joint: Some(j),
                source_key: Some(key),
                reversed,
                parent_step,
                proto,
                nested,
            });
            step_meta.push(loaded);
        } else {
            if u.copies != 1 {
                return Err(Error::model("copies require a parent joint").with_byte(u.span));
            }
            for fk in loaded.instance.frames.keys() {
                known_frames.insert(format!("{}.{fk}", u.id));
            }
            for (sk, sv) in &loaded.instance.sets {
                known_sets.insert(format!("{}.{sk}", u.id), sv.len());
            }
            components.insert(u.id.clone());
            comp_step_idx.insert(u.id.clone(), cur_step_idx);
            let proto = loaded.instance.clone();
            let nested = loaded.nested.clone();
            steps.push(PlacementStep::Single {
                id: u.id,
                joint: None,
                source_key: None,
                reversed: false,
                parent_step: None,
                proto,
                nested,
            });
            step_meta.push(loaded);
        }
    }

    for key in component_overrides.keys() {
        if !loader.used_overrides.contains(key) {
            return Err(Error::model(format!("unknown component override '{key}'")));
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

    for (rel_name, rel) in &plan.relationships {
        let rel_span = plan.relationship_spans.get(rel_name).copied();
        if let Relationship::Motor { drive, driven } = rel
            && (!components.contains(drive) || !components.contains(driven))
        {
            return Err(
                Error::model(format!("motor {rel_name} requires two placed components"))
                    .with_byte_opt(rel_span),
            );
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

    let (top_ov, sub_ov) = split_overrides(&prepared.plan, &active_overrides);
    let (reposed, step_local_frames) =
        prepared.evaluate_nested_overrides(&sub_ov, asm_options.pose.as_deref(), None)?;
    let (active_resolved, _) = closure::solve_loop_closures(
        &prepared.plan,
        &prepared.steps,
        &step_local_frames,
        &top_ov,
        None,
        asm_options.pose.as_deref(),
        None,
    )?;
    let active_pose = prepared.place_at(&active_resolved, &reposed, true, true)?;
    prepared.verify_closures(&active_pose)?;
    prepared.verify_fits(&active_pose)?;

    let relationships = active_pose.relationships;
    let physics = active_pose.physics;
    let frames = active_pose.frames;
    let placed = active_pose.placed;
    let leaves = active_pose.leaves;
    let placed_parts = active_pose.placed_parts;
    let mass_entries = active_pose.mass_entries;
    let mech = active_pose.mech;
    let solid = active_pose.solid.expect("combined solid requested");

    let mut placed_boxes: BTreeMap<String, Aabb> = BTreeMap::new();
    let mut leaf_boxes: BTreeMap<String, Aabb> = BTreeMap::new();
    let mut placed_info: BTreeMap<String, PlacedComponentInfo> = BTreeMap::new();

    for (id, body) in &placed {
        let bb = measure::bbox(body);
        placed_boxes.insert(id.clone(), bb);
        let meta_idx = comp_step_idx
            .get(id)
            .or_else(|| comp_step_idx.get(base_component_id(id)))
            .copied()
            .expect("placed component metadata");
        let meta = &step_meta[meta_idx];
        let prefix = format!("{id}.");
        let world_frames: BTreeMap<String, Frame> = frames
            .iter()
            .filter_map(|(k, f)| k.strip_prefix(&prefix).map(|fk| (fk.to_owned(), f.clone())))
            .collect();
        let local_frames = reposed
            .get(id)
            .or_else(|| reposed.get(base_component_id(id)))
            .map(|inst| inst.frames.clone())
            .unwrap_or_else(|| meta.local_frames.clone());
        placed_info.insert(
            id.clone(),
            PlacedComponentInfo {
                id: id.clone(),
                file: meta.file.clone(),
                bbox_min_mm: arr(bb.min),
                bbox_max_mm: arr(bb.max),
                world_frames,
                local_frames,
                source_hash: meta.source_hash.clone(),
                params_key: meta.params_key.clone(),
                mirror: meta.mirror,
                has_external_deps: meta.has_external_deps,
                result_id: meta.result_id.clone(),
                reused_from_cache: meta.reused_from_cache,
                overridden: meta.overridden,
            },
        );
    }

    for (lid, lbody) in &leaves {
        leaf_boxes.insert(lid.clone(), measure::bbox(lbody));
    }

    // Classify changed, moved, and reused components relative to baseline.
    let mut changed_set = BTreeSet::new();
    let mut moved_set = BTreeSet::new();
    let mut reused_components = Vec::new();
    let mut interface_changes = Vec::new();

    for (id, info) in &placed_info {
        if info.reused_from_cache {
            reused_components.push(id.clone());
        }
        if let Some(base) = baseline {
            match base.components.get(id) {
                None => {
                    changed_set.insert(id.clone());
                }
                Some(old) => {
                    let component_changed = old.source_hash != info.source_hash
                        || old.file != info.file
                        || old.params_key != info.params_key
                        || old.mirror != info.mirror
                        || info.has_external_deps
                        || old.has_external_deps;
                    if component_changed {
                        changed_set.insert(id.clone());
                        // Compare local frames for interface drift.
                        let req = req_frames.get(base_component_id(id));
                        let mut added_frames = Vec::new();
                        let mut removed_frames = Vec::new();
                        let mut moved_frames = Vec::new();
                        for fk in info.local_frames.keys() {
                            if !old.local_frames.contains_key(fk) {
                                added_frames.push(fk.clone());
                            }
                        }
                        for (fk, old_f) in &old.local_frames {
                            match info.local_frames.get(fk) {
                                None => removed_frames.push(fk.clone()),
                                Some(new_f) => {
                                    let (od, ad) = frame_drift(old_f, new_f);
                                    if od > FRAME_ORIGIN_EPS_MM || ad > FRAME_ANGLE_EPS_DEG {
                                        let required =
                                            req.is_some_and(|s| s.contains(base_component_id(fk)));
                                        moved_frames.push(FrameDrift {
                                            name: fk.clone(),
                                            origin_delta_mm: od,
                                            axis_angle_deg: ad,
                                            required,
                                        });
                                    }
                                }
                            }
                        }
                        let required_frames_unchanged = req.is_none_or(|s| {
                            !removed_frames
                                .iter()
                                .any(|f| s.contains(base_component_id(f)))
                                && !added_frames
                                    .iter()
                                    .any(|f| s.contains(base_component_id(f)))
                                && !moved_frames.iter().any(|d| d.required)
                        });
                        interface_changes.push(InterfaceChange {
                            component: id.clone(),
                            added_frames,
                            removed_frames,
                            moved_frames,
                            required_frames_unchanged,
                        });
                    } else if world_pose_moved(old, info) {
                        moved_set.insert(id.clone());
                    }
                }
            }
        } else {
            changed_set.insert(id.clone());
        }
    }

    let mut dirty_for_checks: BTreeSet<String> = changed_set.clone();
    dirty_for_checks.extend(moved_set.iter().cloned());

    // Compute spatially affected pairs (any pair where >= 1 component is dirty and AABBs overlap,
    // or sit within a declared clearance margin).
    let mut spatial_pairs_set: BTreeSet<(String, String)> = BTreeSet::new();
    let placed_ids: Vec<&String> = placed_boxes.keys().collect();
    for (i, a) in placed_ids.iter().enumerate() {
        let ba = &placed_boxes[*a];
        for b in &placed_ids[i + 1..] {
            if !dirty_for_checks.contains(*a) && !dirty_for_checks.contains(*b) {
                continue;
            }
            if boxes_overlap_with_margin(ba, &placed_boxes[*b], 0.0) {
                spatial_pairs_set.insert(ordered_pair(a, b));
            }
        }
    }
    for check in &prepared.plan.checks {
        if let Check::Clearance(a, b, min, _) = check {
            let la = resolve_clearance_leaves(a, &leaves);
            let lb = resolve_clearance_leaves(b, &leaves);
            let any_dirty = la
                .iter()
                .chain(lb.iter())
                .any(|(k, _)| dirty_for_checks.contains(root_of_leaf(k)));
            if any_dirty
                && la.iter().any(|(ka, _)| {
                    lb.iter().any(|(kb, _)| {
                        boxes_overlap_with_margin(&leaf_boxes[*ka], &leaf_boxes[*kb], *min)
                    })
                })
            {
                spatial_pairs_set.insert(ordered_pair(a, b));
            }
        }
    }

    // Selective pairwise check execution.
    let mut checks = Vec::with_capacity(prepared.plan.checks.len());
    let mut collisions: Vec<CollisionPair> = Vec::new();
    let mut clean_collision_pairs = BTreeSet::new();
    let mut clearance_results = BTreeMap::new();
    let mut rechecked_pairs = 0usize;
    let mut reused_clean_pairs = 0usize;

    let leaf_ids: Vec<&String> = leaf_boxes.keys().collect();

    for check in &prepared.plan.checks {
        match check {
            Check::NoCollisions(span) => {
                let mut check_collisions = Vec::new();
                for (i, a) in leaf_ids.iter().enumerate() {
                    let ba = &leaf_boxes[*a];
                    let root_a = root_of_leaf(a);
                    for b in &leaf_ids[i + 1..] {
                        if mech_audit::is_fit_exempt_pair(
                            a,
                            &leaves[*a],
                            b,
                            &leaves[*b],
                            &relationships,
                        ) {
                            continue;
                        }
                        let bb = &leaf_boxes[*b];
                        let root_b = root_of_leaf(b);
                        let pair = ordered_pair(a, b);
                        if !boxes_overlap_with_margin(ba, bb, 0.0) {
                            clean_collision_pairs.insert(pair);
                            continue;
                        }
                        if !dirty_for_checks.contains(root_a)
                            && !dirty_for_checks.contains(root_b)
                            && baseline
                                .is_some_and(|base| base.clean_collision_pairs.contains(&pair))
                        {
                            reused_clean_pairs += 1;
                            clean_collision_pairs.insert(pair);
                            continue;
                        }
                        rechecked_pairs += 1;
                        let meeting = between(&leaves[*a], &leaves[*b]).map_err(|e| {
                            Error::kernel(format!("cannot check {a} and {b}: {e}")).with_byte(*span)
                        })?;
                        if matches!(meeting, Meeting::Shared(_)) {
                            let (lo, hi, mid) = overlap_box(ba, bb);
                            check_collisions.push(CollisionPair {
                                a: (*a).clone(),
                                b: (*b).clone(),
                                overlap_bbox_min_mm: lo,
                                overlap_bbox_max_mm: hi,
                                location_mm: mid,
                            });
                        } else {
                            clean_collision_pairs.insert(pair);
                        }
                    }
                }
                let (passed, detail, location_mm) = if check_collisions.is_empty() {
                    (true, "no component collisions detected".into(), None)
                } else {
                    (
                        false,
                        format_collisions_detail("no_collisions failed", &check_collisions),
                        Some(check_collisions[0].location_mm),
                    )
                };
                push_unique_collisions(&mut collisions, &check_collisions);
                checks.push(CheckResult {
                    name: "no_collisions()".into(),
                    kind: "no_collisions".into(),
                    passed,
                    measured: None,
                    limit: None,
                    unit: None,
                    detail,
                    location_mm,
                    byte: Some(*span),
                });
            }
            Check::NoCollisionsSweep {
                axes,
                span,
                auto_all,
            } => {
                let cname = format!("no_collisions(sweep: [{}])", format_sweep_spec(axes));
                let (res, found) = prepared.run_sweep_check(
                    axes,
                    &active_overrides,
                    None,
                    *auto_all,
                    cname,
                    "no_collisions",
                    Some(*span),
                    false,
                )?;
                push_unique_collisions(&mut collisions, &found);
                checks.push(res);
            }
            Check::Clearance(a, b, min, span) => {
                let leaves_a = resolve_clearance_leaves(a, &leaves);
                let leaves_b = resolve_clearance_leaves(b, &leaves);
                let all_clean = !leaves_a.is_empty()
                    && !leaves_b.is_empty()
                    && leaves_a
                        .iter()
                        .chain(leaves_b.iter())
                        .all(|(k, _)| !dirty_for_checks.contains(root_of_leaf(k)));
                let key = (a.clone(), b.clone(), norm_zero(*min).to_bits());
                if all_clean
                    && let Some(prev) = baseline.and_then(|base| base.clearance_results.get(&key))
                    && prev.passed
                {
                    reused_clean_pairs += 1;
                    let mut reused = prev.clone();
                    reused.byte = Some(*span);
                    clearance_results.insert(key, reused.clone());
                    checks.push(reused);
                    continue;
                }
                rechecked_pairs += 1;
                let res = check_clearance(a, b, *min, *span, &leaves, None)?;
                clearance_results.insert(key, res.clone());
                checks.push(res);
            }
        }
    }

    if asm_options.check_all_poses {
        prepared.verify_extra_poses(asm_options.pose.as_deref(), &mut checks, &mut collisions)?;
    }
    if let Some(steps) = asm_options.sweep_steps {
        if !(2..=128).contains(&steps) {
            return Err(Error::model("sweep_steps must be between 2 and 128"));
        }
        let axes = bounded_driver_axes(&prepared.plan, &prepared.steps);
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
            let (res, found) = prepared.run_sweep_check(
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

    // Build affected_components: changed + moved + spatially overlapping + colliding + failing clearances
    // + children of components with interface drift on required frames.
    let mut affected = dirty_for_checks.clone();
    for (a, b) in &spatial_pairs_set {
        affected.insert(a.clone());
        affected.insert(b.clone());
    }
    for c in &collisions {
        affected.insert(c.a.clone());
        affected.insert(c.b.clone());
        affected.insert(root_of_leaf(&c.a).to_owned());
        affected.insert(root_of_leaf(&c.b).to_owned());
    }
    for (idx, chk) in prepared.plan.checks.iter().enumerate() {
        if let Check::Clearance(a, b, _, _) = chk
            && idx < checks.len()
            && !checks[idx].passed
        {
            affected.insert(a.clone());
            affected.insert(b.clone());
            affected.insert(root_of_leaf(a).to_owned());
            affected.insert(root_of_leaf(b).to_owned());
        }
    }
    // Transitively propagate downstream children of any component whose required interface
    // frames drifted, expanding to actual placed component IDs.
    let mut drifted_bases: BTreeSet<String> = interface_changes
        .iter()
        .filter(|ic| !ic.required_frames_unchanged)
        .map(|ic| base_component_id(&ic.component).to_owned())
        .collect();
    loop {
        let mut added_any = false;
        for (p, child) in &joint_links {
            if let Some(parent_base) = p
                && drifted_bases.contains(parent_base)
                && drifted_bases.insert(child.clone())
            {
                added_any = true;
            }
        }
        if !added_any {
            break;
        }
    }
    for placed_id in placed_info.keys() {
        if drifted_bases.contains(base_component_id(placed_id)) {
            affected.insert(placed_id.clone());
        }
    }

    // Compute reproducible snapshot fingerprint with explicit section tags and -0.0 normalization.
    let mut fp: u64 = 0xcbf2_9ce4_8422_2325;
    hash_str(&mut fp, "asm");
    hash_str(&mut fp, source);
    if let Some(ref pose_name) = asm_options.pose {
        hash_str(&mut fp, "pose");
        hash_str(&mut fp, pose_name);
    }
    hash_str(&mut fp, "ov");
    for (k, &val) in overrides {
        hash_str(&mut fp, &format!("{k}={:?}", norm_zero(val)));
    }
    hash_str(&mut fp, "comp");
    for (id, info) in &placed_info {
        hash_str(&mut fp, id);
        hash_str(&mut fp, &info.file);
        hash_str(&mut fp, &info.source_hash);
        hash_str(&mut fp, &info.params_key);
        hash_str(&mut fp, &format!("{:?}", info.mirror));
        hash_str(
            &mut fp,
            if info.has_external_deps {
                "ext"
            } else {
                "pure"
            },
        );
    }
    let snapshot_fingerprint = format!("{fp:016x}");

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
    for fid in solid.face_ids() {
        if let Surface::Cylinder(c) = &solid.face(fid).surface {
            let z = c.frame.z;
            let p = c.frame.origin;
            let q = p - z * p.dot(z);
            cylinders.push([c.radius, z.x, z.y, z.z, q.x, q.y, q.z]);
        }
    }
    let faces = solid.face_ids().count();
    let passed = checks.iter().all(|c| c.passed);

    let baseline_out = AssemblyBaseline {
        snapshot_fingerprint: snapshot_fingerprint.clone(),
        components: placed_info.clone(),
        clean_collision_pairs,
        clearance_results,
    };

    let (prototypes, instances) = finalize_prototypes_and_instances(placed_parts);
    let mass_summary = mech_audit::compute_assembly_mass(mass_entries);
    let assembly = Assembly {
        relationships,
        physics,
        version,
        parameters,
        uses_facets,
        has_component_pmi,
        warnings: prepared.warnings,
        poses,
        active_pose: asm_options.pose.clone(),
        collisions: collisions.clone(),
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
    };

    Ok(AssemblyIntegrationReport {
        assembly,
        baseline: baseline_out,
        snapshot_fingerprint,
        passed,
        components: placed_info.into_values().collect(),
        changed_components: changed_set.into_iter().collect(),
        moved_components: moved_set.into_iter().collect(),
        reused_components,
        interface_changes,
        spatially_affected_pairs: spatial_pairs_set.into_iter().map(|(a, b)| [a, b]).collect(),
        collisions,
        rechecked_pairs,
        reused_clean_pairs,
        affected_components: affected.into_iter().collect(),
    })
}
