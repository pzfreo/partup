//! Static poses. A joint maps a child attachment frame onto an already
//! positioned parent frame. Solids are never fused at a joint.
use super::Reader;
use crate::ir::{Frame, Measurements};
use springrep::{geom::Surface, math::Vec3, measure, topo::Brep};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

type Result<T> = std::result::Result<T, String>;
type Frames = BTreeMap<String, Frame>;
type Params = BTreeMap<String, f64>;
pub struct Assembly {
    pub name: String,
    pub frames: Frames,
    pub measurements: Measurements,
    pub uses_facets: bool,
    pub faces: usize,
    pub cylinders: Vec<[f64; 7]>,
    solid: Brep,
}
impl Assembly {
    pub fn export_step(&self) -> Result<String> {
        springrep::step::write_with(
            &self.solid,
            &self.name,
            &springrep::step::WriteOptions::default().pcurves(!self.uses_facets),
        )
        .map_err(|e| e.to_string())
    }
}
fn reader(s: &str) -> Reader<'_> {
    Reader {
        source: s,
        rest: s,
        nodes: 0,
        formulas: Default::default(),
    }
}
pub fn is_assembly(s: &str) -> bool {
    let mut r = reader(s);
    r.take("partdown") && r.take("2") && r.take("assembly")
}
struct Use {
    id: String,
    file: String,
    nested: bool,
    copies: usize,
    params: Params,
    mirror: bool,
}
struct Joint {
    parent: String,
    child: String,
    same: bool,
    angle: f64,
    travel: f64,
}
struct Plan {
    name: String,
    uses: Vec<Use>,
    frames: Frames,
    joints: Vec<Joint>,
}
impl Reader<'_> {
    fn endpoint(&mut self) -> Result<String> {
        let mut s = self.ident()?.to_owned();
        while self.take(".") {
            s.push('.');
            s.push_str(self.ident()?);
        }
        Ok(s)
    }
    fn signed(&mut self) -> Result<f64> {
        Ok(if self.take("-") {
            -self.number()?
        } else {
            self.number()?
        })
    }
    fn joint(
        &mut self,
        id: &str,
        ranges: &mut BTreeMap<String, std::ops::RangeInclusive<f64>>,
    ) -> Result<Joint> {
        let axial = self.take("cylindrical");
        let mut travel = 0.;
        let mut axial_limit = None;
        let turn = if axial {
            true
        } else if self.take("fixed") {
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
                "same_way" => {
                    same = self.take("true");
                    if !same {
                        self.expect("false")?;
                    }
                }
                "limit_z" if axial => {
                    let a = self.signed()?;
                    self.expect("..")?;
                    axial_limit = Some(a..=self.signed()?);
                }
                "at_z" if axial => travel = self.signed()?,
                "limit" if turn => {
                    let a = self.signed()?;
                    self.take("deg");
                    self.expect("..")?;
                    let b = self.signed()?;
                    self.expect("deg")?;
                    limit = Some(a..=b);
                }
                "at" if turn => {
                    angle = self.signed()?;
                    self.expect("deg")?;
                }
                _ => return Err(self.error("unsupported joint option")),
            }
        }
        self.expect(")")?;
        let free = || f64::NEG_INFINITY..=f64::INFINITY;
        if turn {
            ranges.insert(id.into(), limit.clone().unwrap_or_else(free));
        }
        if axial {
            ranges.insert(format!("{id}.z"), axial_limit.clone().unwrap_or_else(free));
        }
        if axial_limit.is_some_and(|r| !r.contains(&travel))
            || limit.is_some_and(|range| !range.contains(&angle))
        {
            return Err(self.error("joint outside limits"));
        }
        Ok(Joint {
            parent,
            child,
            same,
            angle,
            travel,
        })
    }
}
fn parse(s: &str) -> Result<Plan> {
    let mut r = reader(s);
    for k in ["partdown", "2", "assembly"] {
        r.expect(k)?;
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
    let mut ranges = BTreeMap::new();
    let mut names = BTreeSet::from(["world".to_owned()]);
    while !r.take("}") {
        let kind = r.ident()?;
        let id = if kind == "frame" {
            let f = r.frame()?;
            frames.insert(f.name.clone(), crate::eval::assembly_frame(&f.definition)?);
            f.name
        } else {
            let id = r.ident()?.to_owned();
            r.expect("=")?;
            match kind {
                "use" => {
                    let nested = r.take("assembly");
                    if !nested {
                        r.expect("part")?;
                    }
                    r.expect("(")?;
                    let file = r.string()?;
                    let mut params = Params::new();
                    let mut mirror = false;
                    let mut copies = None;
                    while !nested && r.take(",") {
                        let key = r.ident()?;
                        r.expect(":")?;
                        if key == "copies" && copies.is_none() {
                            let count = r.number()?;
                            if count.fract() != 0. || !(1. ..=128.).contains(&count) {
                                return Err(r.error("invalid copies"));
                            }
                            copies = Some(count as usize);
                        } else if key == "mirror" && !mirror {
                            r.expect("xy")?;
                            mirror = true;
                        } else if key == "mirror"
                            || key == "copies"
                            || params.insert(key.into(), r.signed()?).is_some()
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
                    });
                }
                "joint" => joints.push(r.joint(&id, &mut ranges)?),
                "pose" => {
                    r.expect("[")?;
                    let mut axes = BTreeSet::new();
                    loop {
                        let axis = r.endpoint()?;
                        r.expect(":")?;
                        let n = r.signed()?;
                        if !axis.ends_with(".z") {
                            r.expect("deg")?;
                        }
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
    if !r.rest.is_empty() || uses.is_empty() {
        return Err(r.error("expected nonempty complete assembly"));
    }
    Ok(Plan {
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
    uses_facets: bool,
    sets: BTreeMap<String, Vec<Frame>>,
    solid: Brep,
    frames: Frames,
}
impl Instance {
    fn place(&mut self, source: &Frame, target: &Frame, j: &Joint, mirror: bool) -> Result<()> {
        let x = v(source.x);
        let z = v(source.z);
        let y = z.cross(x);
        let tz = v(target.z);
        let tx = v(target.x);
        let (sin, cos) = j.angle.to_radians().sin_cos();
        let a = tx * cos + tz.cross(tx) * sin;
        let c = if j.same { tz } else { -tz };
        let b = c.cross(a) * if mirror { -1. } else { 1. };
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
        let result = if u.nested {
            self.solve(parse(&text)?)?
        } else {
            let m = crate::evaluate_at(&crate::parse(&text)?, &u.params, &path)?;
            if !m.pmi.is_empty() {
                return Err("cannot flatten component PMI".into());
            }
            Instance {
                uses_facets: m.uses_facets(),
                solid: crate::step::build(&m).map_err(|e| e.to_string())?,
                frames: m.frames,
                sets: m.frame_sets,
            }
        };
        self.stack.remove(&path);
        Ok(result)
    }
    fn solve(&mut self, plan: Plan) -> Result<Instance> {
        let mut frames = plan.frames;
        let mut sets = BTreeMap::<String, Vec<Frame>>::new();
        let mut solid = Brep::new();
        let mut joints = BTreeMap::new();
        for j in plan.joints {
            let (id, _) = j.child.split_once('.').ok_or("expected child.frame")?;
            if joints.insert(id.to_string(), j).is_some() {
                return Err("multiple joints drive a component".into());
            }
        }
        let mut pending = plan.uses;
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
                .ok_or("unresolved frame, disconnected component or cyclic joint")?;
            let u = pending.remove(i);
            let mut instance = self.load(&u).map_err(|e| format!("{}: {e}", u.file))?;
            uses_facets |= instance.uses_facets;
            if let Some(j) = joints.remove(&u.id) {
                let key = j.child.split_once('.').unwrap().1;
                let source = instance
                    .frames
                    .get(key)
                    .ok_or_else(|| format!("unknown frame {}", j.child))?
                    .clone();
                if let Some(targets) = sets.get(&j.parent) {
                    if targets.len() != u.copies {
                        return Err("wrong number of copies for joint".into());
                    }
                    for target in targets {
                        let mut copy = instance.clone();
                        copy.place(&source, target, &j, u.mirror)?;
                        solid.append(&copy.solid);
                    }
                    continue;
                }
                if u.copies != 1 {
                    return Err("copies require a frame set".into());
                }
                instance.place(&source, &frames[&j.parent], &j, u.mirror)?;
            } else if u.mirror || u.copies != 1 {
                return Err("mirror requires a parent joint".into());
            }
            grounded = true;
            for (k, f) in instance.frames {
                frames.insert(format!("{}.{}", u.id, k), f);
            }
            for (k, v) in instance.sets {
                sets.insert(format!("{}.{}", u.id, k), v);
            }
            solid.append(&instance.solid);
        }
        if !joints.is_empty() {
            return Err("unknown joint component".into());
        }
        Ok(Instance {
            uses_facets,
            solid,
            frames,
            sets,
        })
    }
}
pub fn compile_assembly(source: &str, path: &Path) -> Result<Assembly> {
    let plan = parse(source)?;
    let path = path.canonicalize().map_err(|e| e.to_string())?;
    let root = path.parent().ok_or("missing assembly directory")?;
    let name = plan.name.clone();
    let Instance {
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
        uses_facets,
        name,
        frames,
        solid,
        faces,
        cylinders,
        measurements,
    })
}
