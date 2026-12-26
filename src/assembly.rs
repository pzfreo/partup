//! Static poses. A joint maps a child attachment frame onto an already
//! positioned parent frame. Solids are never fused at a joint.
use super::Reader;
#[path = "pin_slot.rs"]
mod pin_slot;
use crate::ir::{Frame, Measurements};
use crate::{
    eval::{Env, Overrides, compile_component, numeric_overrides},
    ir::{Parameter, ParameterType, Plane},
};
use springrep::{geom::Surface, math::Vec3, measure, topo::Brep};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

type Result<T> = std::result::Result<T, String>;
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
    solid: Brep,
}
impl Assembly {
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
    pub(crate) fn solid(&self) -> &Brep {
        &self.solid
    }
    pub fn export_step(&self) -> Result<String> {
        crate::step::check_bounds(&self.solid).map_err(|e| e.to_string())?;
        springrep::step::write_with(
            &self.solid,
            &self.name,
            &springrep::step::WriteOptions::default().pcurves(!self.uses_facets),
        )
        .map_err(|e| e.to_string())
    }
}
pub fn is_assembly(s: &str) -> bool {
    super::document_header(s).is_ok_and(|h| h.kind == super::DocumentKind::Assembly)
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

fn verify_pose(checks: &[Check], placed: &BTreeMap<String, Brep>) -> Result<()> {
    use springrep::overlap::{Meeting, between};
    let meeting = |a: &str, b: &str| {
        let body = |id: &str| {
            placed
                .get(id)
                .ok_or_else(|| format!("unknown placed component {id}"))
        };
        between(body(a)?, body(b)?).map_err(|e| format!("cannot check {a} and {b}: {e}"))
    };
    for check in checks {
        match check {
            Check::NoCollisions(span) => {
                let boxes: Vec<_> = placed
                    .iter()
                    .map(|(id, b)| (id, measure::bbox(b)))
                    .collect();
                for (i, (a, x)) in boxes.iter().enumerate() {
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
                            meeting(a, b).map_err(|e| crate::eval::prefix_byte(e, Some(*span)))?,
                            Meeting::Shared(_)
                        ) {
                            return Err(crate::eval::prefix_byte(
                                format!("no_collisions failed: {a} and {b} share material"),
                                Some(*span),
                            ));
                        }
                    }
                }
            }
            Check::Clearance(a, b, min, span) => {
                let gap =
                    match meeting(a, b).map_err(|e| crate::eval::prefix_byte(e, Some(*span)))? {
                        Meeting::Shared(_) => {
                            return Err(crate::eval::prefix_byte(
                                format!("clearance failed: {a} and {b} share material"),
                                Some(*span),
                            ));
                        }
                        Meeting::Touching => 0.,
                        Meeting::Apart(d) => d,
                    };
                if gap < *min {
                    return Err(crate::eval::prefix_byte(
                        format!(
                            "clearance failed: {a} and {b} have {gap} mm, need at least {min} mm"
                        ),
                        Some(*span),
                    ));
                }
            }
        }
    }
    Ok(())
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
impl Reader<'_> {
    fn endpoint(&mut self) -> Result<String> {
        let mut s = self.ident()?.to_owned();
        loop {
            if self.take("[") {
                let i = self.number()?;
                if i.fract() != 0. || i > 1023. {
                    return Err(self.error("invalid frame index"));
                }
                self.expect("]")?;
                s.push_str(&format!("[{i}]"));
            }
            if !self.take(".") {
                break;
            }
            s.push('.');
            s.push_str(self.ident()?);
        }
        Ok(s)
    }
    fn joint(
        &mut self,
        id: &str,
        env: &Env,
        positions: &mut BTreeMap<String, f64>,
        linear: &mut BTreeSet<String>,
        ranges: &mut BTreeMap<String, std::ops::RangeInclusive<f64>>,
    ) -> Result<Joint> {
        let axial = self.take("cylindrical");
        let slide = !axial && self.take("prismatic");
        let (mut offset_a, mut offset_b) = (None, None);
        let (mut follows, mut ratio, mut per_turn) = (None, None, None);
        let mut motor = None;
        let mut pitch = None;
        let mut travel = 0.;
        let mut axial_limit = None;
        let turn = if axial {
            true
        } else if slide || self.take("fixed") {
            false
        } else {
            self.expect("revolute")?;
            true
        };
        self.expect("(")?;
        let parent = self.endpoint()?;
        self.expect(",")?;
        let child = self.endpoint()?;
        let mut same = false;
        let mut angle = 0.;
        let mut limit = None;
        let mut fields = BTreeSet::new();
        while self.take(",") {
            let key = self.ident()?;
            if !fields.insert(key) {
                return Err(self.error("duplicate joint option"));
            }
            self.expect(":")?;
            match key {
                "offset_a" | "offset_b" => {
                    for t in ["place", "(", "origin"] {
                        self.expect(t)?;
                    }
                    let f = crate::eval::assembly_frame(&self.explicit_place()?, env)?;
                    self.expect(")")?;
                    if key == "offset_a" {
                        offset_a = Some(f);
                    } else {
                        offset_b = Some(f);
                    }
                }
                "motor" if turn && !axial => motor = Some(self.endpoint()?),
                "same_way" => {
                    same = self.take("true");
                    if !same {
                        self.expect("false")?;
                    }
                }
                "free" if turn || slide => {
                    if !self.take("true") {
                        self.expect("false")?;
                    }
                }
                "follows" if slide || turn => follows = Some(self.endpoint()?),
                "ratio" if slide || turn => {
                    ratio = Some(env.typed(&self.expr()?, ParameterType::Ratio)?)
                }
                "per_turn" if slide || turn => {
                    per_turn = Some(env.typed(&self.expr()?, ParameterType::Length)?)
                }
                "pitch" if axial => {
                    pitch = Some(env.typed(&self.expr()?, ParameterType::Length)?);
                }
                "limit_z" | "limit" if (axial && key == "limit_z") || (slide && key == "limit") => {
                    let a = env.typed(&self.expr()?, ParameterType::Length)?;
                    self.expect("..")?;
                    axial_limit = Some(a..=env.typed(&self.expr()?, ParameterType::Length)?);
                }
                "at_z" | "at" if (axial && key == "at_z") || (slide && key == "at") => {
                    travel = env.typed(&self.expr()?, ParameterType::Length)?
                }
                "limit" if turn => {
                    let a = env.typed(&self.expr()?, ParameterType::Angle)?;
                    self.expect("..")?;
                    limit = Some(a..=env.typed(&self.expr()?, ParameterType::Angle)?);
                }
                "at" if turn => angle = env.typed(&self.expr()?, ParameterType::Angle)?,
                _ => return Err(self.error("unsupported joint option")),
            }
        }
        self.expect(")")?;
        if let Some(driver) = follows {
            let value = positions
                .get(&driver)
                .ok_or("expected earlier driver joint")?;
            let driven = match (ratio, per_turn, linear.contains(&driver)) {
                (Some(r), None, is_slide) if slide == is_slide => value * r,
                (None, Some(p), true) if turn && p != 0. => value / p * 360.,
                (None, Some(p), false) if slide && p != 0. => value / 360. * p,
                _ => return Err(self.error("invalid follower conversion")),
            };
            let at = if slide { &mut travel } else { &mut angle };
            let tol = if slide {
                springrep::tol::LINEAR
            } else {
                springrep::tol::ANGULAR.to_degrees()
            };
            if !driven.is_finite() || (fields.contains("at") && (*at - driven).abs() > tol) {
                return Err(self.error("inconsistent follower position"));
            }
            *at = driven;
        } else if ratio.is_some() || per_turn.is_some() {
            return Err(self.error("missing driver joint"));
        }
        let free = || f64::NEG_INFINITY..=f64::INFINITY;
        if turn {
            positions.insert(id.into(), angle);
            ranges.insert(id.into(), limit.clone().unwrap_or_else(free));
        }
        if let Some(p) = pitch {
            if fields.contains("at_z") || p == 0. {
                return Err(self.error("invalid screw travel"));
            }
            travel = angle * p / 360.;
            if !travel.is_finite() {
                return Err(self.error("invalid screw travel"));
            }
        } else if axial || slide {
            let key = if axial { format!("{id}.z") } else { id.into() };
            positions.insert(key.clone(), travel);
            linear.insert(key.clone());
            ranges.insert(key, axial_limit.clone().unwrap_or_else(free));
        }
        if axial_limit.is_some_and(|r| !r.contains(&travel))
            || limit.is_some_and(|range| !range.contains(&angle))
        {
            return Err(self.error("joint outside limits"));
        }
        if let Some(drive) = &motor
            && (parent.split_once('.').map(|e| e.0) != Some(drive.as_str())
                || fields.contains("follows"))
        {
            return Err(
                self.error("expected motor on the driving parent component without follows")
            );
        }
        Ok(Joint {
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
}
fn parse(s: &str, overrides: &Overrides) -> Result<Plan> {
    let (doc, mut r) = super::version::document(s)?;
    if doc.kind != super::DocumentKind::Assembly {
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
                    let a = r.endpoint()?;
                    r.expect(",")?;
                    let b = r.endpoint()?;
                    r.expect(")")?;
                    r.expect(">=")?;
                    let min = env.typed(&r.expr()?, ParameterType::Length)?;
                    if a == b || min < 0. || !min.is_finite() {
                        return Err(r.error(
                            "clearance requires distinct components and a nonnegative length",
                        ));
                    }
                    Check::Clearance(a, b, min, stmt_start)
                }
                _ => return Err(r.error("unknown assembly check")),
            });
            continue;
        }
        let id = if matches!(kind, "param" | "let") {
            let b = super::binding(&mut r, doc.version, kind == "param")?;
            if let Some(p) = crate::eval::assembly_binding(&mut env, &b, overrides)
                .map_err(|e| crate::eval::prefix_byte(e, Some(stmt_start)))?
            {
                parameters.push(p)
            }
            b.name
        } else if kind == "frame" {
            let f = r.frame()?;
            frames.insert(
                f.name.clone(),
                crate::eval::assembly_frame(&f.definition, &env)
                    .map_err(|e| crate::eval::prefix_byte(e, Some(stmt_start)))?,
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
                    let a = r.endpoint()?;
                    r.expect(",")?;
                    let b = r.endpoint()?;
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
                                return Err(r.error("invalid copies"));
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
                    let mut joint = r.joint(&id, &env, &mut positions, &mut linear, &mut ranges)?;
                    joint.span = stmt_start;
                    if let Some(drive) = &joint.motor {
                        let (child, _) = joint.child.split_once('.').ok_or_else(|| {
                            crate::eval::prefix_byte(
                                "expected component.frame".into(),
                                Some(stmt_start),
                            )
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
                        let axis = r.endpoint()?;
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
                            return Err(r.error("invalid pose coordinate"));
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
            return Err(r.error("duplicate assembly name"));
        }
    }
    r.skip();
    if !r.rest.is_empty() || uses.iter().all(|u| u.copies == 0) {
        return Err(r.error("expected nonempty complete assembly"));
    }
    if overrides
        .keys()
        .any(|key| !parameters.iter().any(|p| p.name == *key))
    {
        return Err("unknown assembly parameter".into());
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
            .map_err(|e| e.to_string())?;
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
}
impl Loader<'_> {
    fn load(&mut self, u: &Use) -> Result<Instance> {
        if self.remaining == 0 || self.stack.len() > 12 {
            return Err("assembly size limit".into());
        }
        self.remaining = self
            .remaining
            .checked_sub(u.copies)
            .ok_or("component count limit")?;
        if u.file.contains(['/', ':', '\\'])
            || !u.file.ends_with(if u.nested { ".asm" } else { ".part" })
        {
            return Err("expected sibling component".into());
        }
        let mut p = self.root.join(&u.file);
        if !p.exists() {
            p = self.root.join(format!("{}.txt", u.file));
        }
        let path = p.canonicalize().map_err(|e| e.to_string())?;
        if path.parent() != Some(self.root)
            || !path.is_file()
            || path.metadata().map_err(|e| e.to_string())?.len() > 1_048_576
            || !self.stack.insert(path.clone())
        {
            return Err("invalid or cyclic component".into());
        }
        let text = fs::read_to_string(&path).map_err(|e| e.to_string())?;
        let mut result = if u.nested {
            let sub = parse(&text, &u.params)
                .map_err(|e| crate::eval::resolve_byte_to_line_col(&text, e))?;
            self.solve(sub)
                .map_err(|e| crate::eval::resolve_byte_to_line_col(&text, e))?
        } else {
            let part = crate::parse(&text)?;
            let compiled = compile_component(&part, &u.params, &path)
                .map_err(|e| crate::eval::resolve_byte_to_line_col(&text, e))?;
            if !compiled.model().pmi.is_empty() {
                return Err("cannot flatten component PMI".into());
            }
            let (m, solid) = compiled.into_parts();
            Instance {
                relationships: Relationships::new(),
                uses_facets: m.uses_facets(),
                solid,
                frames: m.frames,
                sets: m.frame_sets,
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
                .map_err(|e| e.to_string())?;
            for f in result
                .frames
                .values_mut()
                .chain(result.sets.values_mut().flatten())
            {
                f.origin = reflect(f.origin);
                f.x = reflect(f.x);
                f.z = reflect(f.z);
            }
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
        let mut joints = BTreeMap::new();
        for j in plan.joints {
            let j_span = j.span;
            let (id, _) = j.child.split_once('.').ok_or_else(|| {
                crate::eval::prefix_byte("expected child.frame".into(), Some(j_span))
            })?;
            if joints.insert(id.to_string(), j).is_some() {
                return Err(crate::eval::prefix_byte(
                    "multiple joints drive a component".into(),
                    Some(j_span),
                ));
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
                        return Err(crate::eval::prefix_byte(
                            "missing indexed joint".into(),
                            Some(u.span),
                        ));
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
                    crate::eval::prefix_byte(
                        "unresolved frame, disconnected component or cyclic joint".into(),
                        span,
                    )
                })?;
            let u = pending.remove(i);
            let mut instance = self.load(&u).map_err(|e| format!("{}: {e}", u.file))?;
            uses_facets |= instance.uses_facets;
            if let Some(j) = joints.remove(&u.id) {
                let key = j.child.split_once('.').unwrap().1;
                let source = instance
                    .frames
                    .get(key)
                    .ok_or_else(|| {
                        crate::eval::prefix_byte(format!("unknown frame {}", j.child), Some(j.span))
                    })?
                    .clone();
                if let Some(targets) = sets.get(&j.parent) {
                    if targets.len() != u.copies {
                        return Err(crate::eval::prefix_byte(
                            "wrong number of copies for joint".into(),
                            Some(j.span),
                        ));
                    }
                    for (i, target) in targets.iter().enumerate() {
                        let mut copy = instance.clone();
                        copy.place(&source, target, &j)
                            .map_err(|e| crate::eval::prefix_byte(e, Some(j.span)))?;
                        for (key, f) in copy.frames {
                            frames.insert(format!("{}[{i}].{key}", u.id), f);
                        }
                        components.insert(format!("{}[{i}]", u.id));
                        inherit(
                            &mut relationships,
                            &format!("{}[{i}]", u.id),
                            copy.relationships,
                        );
                        solid.append(&copy.solid);
                        if need_geometry {
                            placed.insert(format!("{}[{i}]", u.id), copy.solid);
                        }
                    }
                    continue;
                }
                if u.copies != 1 {
                    return Err(crate::eval::prefix_byte(
                        "copies require a frame set".into(),
                        Some(u.span),
                    ));
                }
                instance
                    .place(&source, &frames[&j.parent], &j)
                    .map_err(|e| crate::eval::prefix_byte(e, Some(j.span)))?;
            } else if u.copies != 1 {
                return Err(crate::eval::prefix_byte(
                    "copies require a parent joint".into(),
                    Some(u.span),
                ));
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
            if need_geometry {
                placed.insert(u.id, instance.solid);
            }
        }
        if let Some((_, j)) = joints.into_iter().next() {
            return Err(crate::eval::prefix_byte(
                "unknown joint component".into(),
                Some(j.span),
            ));
        }
        for (name, rel) in plan.relationships {
            let rel_span = plan.relationship_spans.get(&name).copied();
            match &rel {
                Relationship::Motor { drive, driven } => {
                    if !components.contains(drive) || !components.contains(driven) {
                        return Err(crate::eval::prefix_byte(
                            format!("motor {name} requires two placed components"),
                            rel_span,
                        ));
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
                            return Err(crate::eval::prefix_byte(
                                format!("unknown fit component {id}"),
                                rel_span,
                            ));
                        }
                        Ok(id.split('[').next().unwrap().to_owned())
                    };
                    if root(fastener)? == root(recipient)? {
                        return Err(crate::eval::prefix_byte(
                            format!("fit {name} requires distinct components"),
                            rel_span,
                        ));
                    }
                }
                Relationship::PinSlot {
                    slot,
                    pin,
                    same_way,
                } => pin_slot::verify(&frames, &placed, slot, pin, *same_way).map_err(|e| {
                    crate::eval::prefix_byte(format!("pin_slot {name}: {e}"), rel_span)
                })?,
            }
            relationships.insert(name, rel);
        }
        verify_pose(&plan.checks, &placed)?;
        Ok(Instance {
            relationships,
            uses_facets,
            solid,
            frames,
            sets,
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
    let plan = parse(source, &numeric_overrides(overrides))?;
    let version = plan.version;
    let parameters = plan.parameters.clone();
    let path = path.canonicalize().map_err(|e| e.to_string())?;
    let root = path.parent().ok_or("missing assembly directory")?;
    let name = plan.name.clone();
    let Instance {
        relationships,
        solid,
        frames,
        uses_facets,
        ..
    } = Loader {
        root,
        stack: BTreeSet::from([path.clone()]),
        remaining: 128,
    }
    .solve(plan)?;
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
        return Err("invalid assembled volume".into());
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
    })
}
