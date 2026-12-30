//! Static poses. A joint maps a child attachment frame onto an already
//! positioned parent frame. Solids are never fused at a joint.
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
    ir::{Frame, Measurements, Parameter, ParameterType, Plane},
};
pub use coordinate::{
    AssemblyBaseline, AssemblyContract, AssemblyIntegrationReport, CheckContract, CollisionPair,
    ComponentCache, ComponentContract, ComponentOverride, ContractParameter, FrameDrift,
    InterfaceChange, JointContract, PlacedComponentInfo, inspect_assembly_contract,
    integrate_assembly, validate_override_key,
};
pub use mech_audit::{AssemblyMass, ComponentMass};
use springrep::{geom::Surface, math::Vec3, measure, topo::Brep};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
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
    /// Total assembly mass in grams when every placed component declares a known mass/density.
    pub mass_g: Option<f64>,
    /// Density-weighted center of mass in mm when every placed component declares a known mass/density.
    pub center_of_mass_mm: Option<[f64; 3]>,
    /// Detailed density-weighted mass roll-up and material coverage summary.
    pub mass: AssemblyMass,
    solid: Brep,
    mech: mech_audit::MechAuditData,
}
impl Assembly {
    /// Tessellate once for repeated views of this solid. The returned
    /// preview owns its mesh and remains a snapshot if the design changes.
    pub fn prepare_preview(&self) -> Result<crate::Preview> {
        crate::render::tessellate_body_with_fallback(&self.solid)
    }

    pub fn render_png(&self) -> Result<Vec<u8>> {
        crate::render::render(&self.solid)
    }
    pub fn render_png_with(&self, options: &crate::RenderOptions) -> Result<Vec<u8>> {
        crate::render::render_with(&self.solid, options)
    }
    pub fn render_png_report(&self, options: &crate::RenderOptions) -> Result<crate::RenderOutput> {
        crate::render::render_report(&self.solid, options)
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
    pub(crate) fn solid(&self) -> &Brep {
        &self.solid
    }
    pub fn export_step(&self) -> Result<String> {
        crate::step::check_bounds(&self.solid)?;
        springrep::step::write_with(
            &self.solid,
            &self.name,
            &springrep::step::WriteOptions::default().pcurves(!self.uses_facets),
        )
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
    follows: Option<String>,
    ratio: Option<f64>,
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
    if let Some(ref driver) = follows {
        let value = positions.get(driver).ok_or_else(|| {
            r.error("expected earlier driver joint")
                .with_kind(ErrorKind::Model)
        })?;
        let driven = match (ratio, per_turn, linear.contains(driver)) {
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
        follows,
        ratio,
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
        self.solid
            .transform_similar(matrix, delta)
            .map_err(|e| Error::kernel(e.to_string()))?;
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
            let entry = mech_audit::component_mass_from_part(&m, &solid);
            Instance {
                relationships: Relationships::new(),
                uses_facets: m.uses_facets(),
                solid,
                frames: m.frames,
                sets: m.frame_sets,
                checks: Vec::new(),
                mass_entries: vec![entry],
                mech: mech_audit::MechAuditData::default(),
            }
        };
        if let Some(plane) = u.mirror {
            let n = v(plane.world([0., 0.], 1.));
            let reflect = |p: [f64; 3]| arr(v(p) - n * (2. * v(p).dot(n)));
            let mirror_matrix = [
                reflect([1., 0., 0.]),
                reflect([0., 1., 0.]),
                reflect([0., 0., 1.]),
            ];
            result
                .solid
                .transform_similar(mirror_matrix, Vec3::ZERO)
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
            mech_audit::transform_mass_entries(&mut result.mass_entries, reflect);
            result.mech.mirror(mirror_matrix, reflect, &u.file)?;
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
        let mut placed = BTreeMap::new();
        let mut mass_entries = Vec::new();
        let mut mech = mech_audit::MechAuditData::default();
        let mut frames = plan.frames;
        let mut sets = BTreeMap::<String, Vec<Frame>>::new();
        let mut solid = Brep::new();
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
                        mass_entries
                            .extend(mech_audit::prefix_mass_entries(copy.mass_entries, &copy_id));
                        mech.record_joint(&j, target, &copy_id, format!("{}[{i}]", j.name));
                        mech.insert_component(&copy_id, &copy.solid, copy.mech);
                        solid.append(&copy.solid);
                        placed.insert(copy_id, copy.solid);
                    }
                    grounded = true;
                    continue;
                }
                if u.copies != 1 {
                    return Err(Error::model("copies require a frame set").with_byte(u.span));
                }
                let parent_frame = frames[&j.parent].clone();
                instance
                    .place(&source, &parent_frame, &j)
                    .map_err(|e| e.with_byte(j.span))?;
                mech.record_joint(&j, &parent_frame, &u.id, j.name.clone());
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
            mass_entries.extend(mech_audit::prefix_mass_entries(
                instance.mass_entries,
                &u.id,
            ));
            mech.insert_component(&u.id, &instance.solid, instance.mech);
            solid.append(&instance.solid);
            placed.insert(u.id, instance.solid);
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
                    mech_audit::verify_threaded(&name, fastener, recipient, &components, &placed)
                        .map_err(|e| e.with_byte_opt(rel_span))?;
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
            mass_entries,
            mech,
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
        mass_entries,
        mech,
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
    let mass_summary = mech_audit::compute_assembly_mass(mass_entries);
    Ok(Assembly {
        relationships,
        version,
        parameters,
        uses_facets,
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
    })
}
