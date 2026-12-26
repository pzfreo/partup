mod bevel;
mod cavity;
pub(crate) use cavity::check_bounds;
#[cfg(feature = "experimental")]
mod edit;
mod ellipse;
mod horn;
mod lens;
mod parabola;
mod partition;
#[cfg(feature = "experimental")]
mod precision;
mod prism;
pub(crate) mod rib;
mod ridge;
mod rolling;
mod scallop;
mod select;
mod smooth;
mod transition;
use crate::{Model, Section};
use springrep::{
    boolean::difference,
    math::{Frame, Vec2, Vec3},
    profile::{NamedSegment, Profile, ProfileLoop},
    step,
    sweep::extrude,
};

fn segment(edge: &crate::ir::Edge, name: &str) -> NamedSegment {
    use crate::ir::Edge;
    let uv = |[x, y]: [f64; 2]| Vec2::new(x, y);
    match *edge {
        Edge::Line(a, b) => NamedSegment::line(uv(a), uv(b), name),
        // The sweep kernel requires a closed segment for a one-edge loop.
        Edge::Arc {
            center,
            radius,
            sweep,
            ..
        } if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9 => NamedSegment::new(
            springrep::profile::Segment::Circle {
                center: uv(center),
                radius,
                ccw: sweep > 0.,
            },
            name,
        ),
        Edge::Arc {
            center,
            radius,
            start,
            sweep,
        } => NamedSegment::arc(uv(center), radius, start, sweep, name),
        _ => unreachable!("unsupported edge variant"),
    }
}
pub(crate) fn profile(island: &crate::ir::Island) -> Profile {
    let loops = island
        .iter()
        .enumerate()
        .map(|(i, boundary)| {
            let segments = boundary
                .iter()
                .enumerate()
                .map(|(j, e)| segment(e, &format!("edge_{i}_{j}")))
                .collect();
            ProfileLoop { segments }
        })
        .collect();
    Profile { loops }
}

use crate::ir::{Boolean, Measurements, Motion, Operation, SweepFeature, Topology};
use crate::{Error, ErrorKind};
use springrep::{boolean, geom::Surface, measure, topo::Brep};
use std::collections::{BTreeMap, BTreeSet};

/// Internal error wrapper inside `src/step/` so `?` converts `springrep` and
/// message diagnostics into `crate::Error` without leaking `springrep` into
/// the public `Error` trait surface.
#[derive(Debug)]
struct StepError(Error);

impl StepError {
    fn into_error(self) -> Error {
        self.0
    }

    fn context(self, prefix: impl std::fmt::Display) -> Self {
        Self(self.0.context(prefix))
    }
}

impl std::fmt::Display for StepError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.fmt(f)
    }
}

impl From<Error> for StepError {
    fn from(err: Error) -> Self {
        Self(err)
    }
}

impl From<&str> for StepError {
    fn from(msg: &str) -> Self {
        Self(Error::kernel(msg))
    }
}

impl From<String> for StepError {
    fn from(msg: String) -> Self {
        Self(Error::kernel(msg))
    }
}

impl From<springrep::Error> for StepError {
    fn from(err: springrep::Error) -> Self {
        Self(Error::kernel(err.to_string()))
    }
}

type StepResult<T> = std::result::Result<T, StepError>;

fn vector([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}
fn array(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
// On regular polygonal rails, a rounded station can tilt a whole miter
// plane. Recover the common tangents only if every station (including
// partial end legs) is within the kernel's linear tolerance.
fn regular_rail(points: &[[f64; 3]]) -> Option<Vec<[f64; 3]>> {
    use std::f64::consts::TAU;
    if points.len() < 4 || points.iter().any(|p| p[2] != points[0][2]) {
        return None;
    }
    let a = vector(points[1]) - vector(points[0]);
    let b = vector(points[2]) - vector(points[1]);
    let turn = a.cross(b).z.atan2(a.dot(b));
    let sides = (TAU / turn).round();
    if !(3.0..=4096.).contains(&sides.abs()) {
        return None;
    }
    let step = TAU / sides;
    let normal = (a.x.atan2(-a.y) + std::f64::consts::PI) / step;
    let start = normal.round() * step;
    let at = |t: f64| Vec3::new(t.cos(), t.sin(), 0.);
    let r = vector(points[0]).dot(at(start)).round();
    if r.abs() < 1. {
        return None;
    }
    let mut out = Vec::new();
    for (i, &p) in points.iter().enumerate() {
        let angle = start + i as f64 * step;
        let q = vector(p);
        let v = if i == 0 || i + 1 == points.len() {
            let n = at(if i == 0 { angle } else { angle - step });
            q + n * (r - q.dot(n))
        } else {
            at(angle - step / 2.) * (r / (step / 2.).cos()) + Vec3::new(0., 0., p[2])
        };
        if (v - q).norm() > springrep::tol::LINEAR {
            return None;
        }
        out.push(array(v))
    }
    Some(out)
}
fn along_path(
    points: &[[f64; 3]],
    bend: Option<f64>,
    profile: &Profile,
    name: &str,
    section: Option<&crate::ir::Frame>,
) -> StepResult<Brep> {
    use springrep::sweep::{Leg, along};
    let rail = if bend.is_none() && section.is_some() {
        regular_rail(points)
    } else {
        None
    };
    let points = rail.as_deref().unwrap_or(points);
    let segments: Vec<_> = points
        .windows(2)
        .map(|p| vector(p[1]) - vector(p[0]))
        .collect();
    let mut dir = segments[0].unit().ok_or("zero length tube segment")?;
    let mut profile = profile.clone();
    let first = vector(points[0]);
    let x = if let Some(s) = section {
        use springrep::profile::Segment;
        let (z, x) = (vector(s.z), vector(s.x));
        let delta = first - vector(s.origin);
        if delta.dot(z).abs() > 1e-5 || z.cross(dir).norm() > 1e-7 {
            return Err("path must start on and normal to its sketch plane".into());
        }
        // Express the sketch in the moving frame, including paths opposing the sketch normal.
        let sign = z.dot(dir).signum();
        let offset = Vec2::new(delta.dot(x), delta.dot(z.cross(x)));
        let map = |p: Vec2| Vec2::new(p.x - offset.x, sign * (p.y - offset.y));
        for edge in profile.loops.iter_mut().flat_map(|l| l.segments.iter_mut()) {
            match &mut edge.segment {
                Segment::Line { a, b } => {
                    *a = map(*a);
                    *b = map(*b);
                }
                Segment::Circle { center, ccw, .. } => {
                    *center = map(*center);
                    if sign < 0. {
                        *ccw = !*ccw;
                    }
                }
                Segment::Arc {
                    center,
                    start,
                    sweep,
                    ..
                } => {
                    *center = map(*center);
                    *start *= sign;
                    *sweep *= sign;
                }
                _ => return Err("path sweep needs lines and circular arcs".into()),
            }
        }
        profile = profile.normalized()?;
        x
    } else {
        dir.any_perpendicular()
    };
    let base = Frame::new(first, dir, x)?;
    let mut legs = vec![];
    let mut remaining = segments[0].norm();
    for (i, next) in segments[1..].iter().enumerate() {
        let heading = next.unit().ok_or("zero length tube segment")?;
        let cross = dir.cross(heading);
        let angle = cross.norm().atan2(dir.dot(heading));
        if angle < 1e-12 {
            remaining += next.norm();
            continue;
        }
        let axis = cross.unit().ok_or("tube reverses direction")?;
        // tan(theta/2) from the unnormalised outgoing vector. This keeps
        // exact tangent endpoints exact, including right angles and 3:4:5
        // runs. Use the reciprocal identity for obtuse turns.
        let trim = bend.map_or(0., |radius| {
            let cross = dir.cross(*next).norm();
            let dot = dir.dot(*next);
            if dot >= 0. {
                radius * cross / (next.norm() + dot)
            } else {
                radius * (next.norm() - dot) / cross
            }
        });
        // Subtracting decimal stations and computing a half-angle can
        // put exact tangency a few ulps on either side of zero. Bound
        // cancellation locally, never using a modelling tolerance as slack.
        let residual = |run: f64, station: usize| -> StepResult<f64> {
            let gap = run - trim;
            if trim > 0. {
                let scale = points[station]
                    .iter()
                    .zip(&points[station + 1])
                    .filter(|(a, b)| a != b)
                    .fold(0_f64, |s, (a, b)| s.max(a.abs()).max(b.abs()));
                let roundoff = f64::EPSILON * (scale + 4. * run.max(trim));
                if gap.abs() <= roundoff && gap.abs() < springrep::tol::LINEAR {
                    return Ok(0.);
                }
            }
            if gap < 0. {
                return Err("tube bend exceeds straight run".into());
            }
            Ok(gap)
        };
        let straight = residual(remaining, i)?;
        remaining = residual(next.norm(), i + 1)?;
        if straight > 0. {
            legs.push(Leg::Line { length: straight });
        }
        legs.push(if let Some(radius) = bend {
            Leg::Arc {
                radius,
                angle,
                axis,
            }
        } else {
            Leg::Miter { angle, axis }
        });
        dir = heading;
    }
    if remaining > 0. {
        legs.push(Leg::Line { length: remaining });
    }
    Ok(along(&profile, &base, &legs, name)?)
}
fn ellipse_profile([x, y]: [f64; 2], [a, b]: [f64; 2], angle: f64) -> StepResult<Profile> {
    let (sin, cos) = angle.sin_cos();
    let point = |u: f64, v: f64| Vec3::new(x + u * cos - v * sin, y + u * sin + v * cos, 0.);
    // Exact rational quadratic quarters. The middle pole is the
    // intersection of the two endpoint tangents.
    let mut edges = Vec::new();
    let offsets = [(a, 0.), (0., b), (-a, 0.), (0., -b), (a, 0.)];
    for (i, pair) in offsets.windows(2).enumerate() {
        let (u, v) = pair[0];
        let (s, t) = pair[1];
        let curve = springrep::geom::NurbsCurve::new(
            2,
            vec![0., 0., 0., 1., 1., 1.],
            vec![point(u, v), point(u + s, v + t), point(s, t)],
            Some(vec![1., std::f64::consts::FRAC_1_SQRT_2, 1.]),
        )?;
        edges.push(NamedSegment::new(
            springrep::profile::Segment::Nurbs {
                curve,
                reversed: false,
            },
            format!("quarter_{i}"),
        ));
    }
    Ok(Profile::outline(edges).normalized()?)
}
fn profiles_for(section: &Section) -> StepResult<Vec<Profile>> {
    let mut profiles = match section {
        Section::InsetEllipse(e, d) => vec![ellipse::parallel(e, *d)?],
        Section::Ellipse { center, radii } => vec![ellipse_profile(*center, *radii, 0.)?],
        Section::OrientedEllipses(items) => items
            .iter()
            .map(|(o, a)| ellipse_profile(o.center, o.radii, *a))
            .collect::<StepResult<Vec<_>>>()?,
        Section::RectUnion(r, e) => ellipse::union(e, *r)?,
        Section::NotchedRect(r, e) => ellipse::profiles(None, Some(e), Some(*r))?,
        Section::EllipticRegion { outer, inner, clip } => {
            ellipse::profiles(Some(outer), inner.as_ref(), *clip)?
        }
        Section::SplinePath(runs) => {
            let mut edges = vec![];
            for (i, run) in runs.iter().enumerate() {
                let label = format!("curve_{i}");
                if let [a, b] = run.points.as_slice() {
                    edges.push(NamedSegment::line(
                        Vec2::new(a[0], a[1]),
                        Vec2::new(b[0], b[1]),
                        &label,
                    ));
                } else {
                    let curve = smooth::interpolate(runs, i)?;
                    edges.push(NamedSegment::new(
                        springrep::profile::Segment::Spline {
                            curve,
                            reversed: false,
                        },
                        label,
                    ));
                }
            }
            vec![Profile::outline(edges).normalized()?]
        }
        Section::Rectangle { width, depth, bore } => {
            let mut p = Profile::rect(Vec2::ZERO, *width, *depth);
            if let Some(d) = bore {
                p = p.with_holes(Profile::named_circle(Vec2::ZERO, *d, "bore").loops);
            }
            vec![p]
        }
        Section::Circle { diameter } => vec![Profile::circle(Vec2::ZERO, *diameter)],
        Section::Contours(islands) => islands.iter().map(profile).collect(),
        _ => return Err("unsupported section variant".into()),
    };
    if let Section::Contours(islands) = section
        && let [island] = islands.as_slice()
        && let [boundary] = island.as_slice()
        && let [
            crate::ir::Edge::Arc {
                center,
                radius,
                sweep,
                ..
            },
        ] = boundary.as_slice()
        && (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9
    {
        profiles = vec![Profile::circle(
            Vec2::new(center[0], center[1]),
            2. * radius,
        )];
    }
    Ok(profiles)
}
// Keep the face roles, but scope them to the importing feature. Internal
// names of the sibling can collide with unrelated features in this part.
fn imported(model: &Model, feature: &str) -> StepResult<Brep> {
    let mut solid = build(model)?;
    solid.rename_faces(|n| {
        let mut face = n.clone();
        face.feature = feature.to_owned();
        [face]
    });
    Ok(solid)
}
fn attach(solid: &mut Brep, f: &crate::ir::Frame) -> StepResult<()> {
    // Express imported geometry relative to its source attachment frame.
    let x = vector(f.x);
    let z = vector(f.z);
    let y = z.cross(x);
    let p = vector(f.origin);
    solid.transform_similar(
        [f.x, array(y), f.z],
        -Vec3::new(p.dot(x), p.dot(y), p.dot(z)),
    )?;
    Ok(())
}
fn sweep(
    model: &SweepFeature,
    hole: Option<&crate::ir::ThroughHole>,
    target: Option<&Brep>,
) -> StepResult<Brep> {
    #[cfg(not(feature = "experimental"))]
    if matches!(model.motion, Motion::StepFile(..) | Motion::Precision(..)) {
        return Err(Error::feature_disabled(crate::EXPERIMENTAL_DISABLED).into());
    }
    #[cfg(feature = "experimental")]
    if let Motion::StepFile(data, sew) = &model.motion {
        return Ok(match sew {
            Some(d) => step::sew(data, *d)?,
            None => step::read_part(data, &model.feature)?,
        });
    }
    #[cfg(feature = "experimental")]
    if let Motion::Precision(data) = &model.motion {
        return precision::make(data, &model.feature);
    }
    if let Motion::StepStock(data, pose) = &model.motion {
        let mut stock = step::read_part(data, &model.feature)?;
        if let Some(f) = pose {
            attach(&mut stock, f)?;
        }
        return Ok(stock);
    }
    if let Motion::Wrap(key) = &model.motion {
        return wrapped(model, target.ok_or("missing spherical stock")?, key);
    }
    if let Motion::Mesh(facets) = &model.motion {
        let points = facets
            .iter()
            .flatten()
            .copied()
            .map(vector)
            .collect::<Vec<_>>();
        let triangles = (0..facets.len() as u32)
            .map(|i| [3 * i, 3 * i + 1, 3 * i + 2])
            .collect::<Vec<_>>();
        return Ok(springrep::mesh::solid(&points, &triangles)?);
    }
    if let Motion::Imported(m) = &model.motion {
        return imported(m, &model.feature);
    }
    let frame = |w: f64| {
        if let Some(f) = match &model.motion {
            Motion::Placed(f) | Motion::PlacedBore(f) | Motion::PlacedThrough(f) => Some(f),
            Motion::Revolve { placement, .. }
            | Motion::Draft { placement, .. }
            | Motion::Helix { placement, .. } => placement.as_deref(),
            _ => None,
        } {
            return Frame::new(vector(f.origin) + vector(f.z) * w, vector(f.z), vector(f.x));
        }
        Frame::new(
            vector(model.plane.world([0., 0.], w)),
            vector(model.plane.world([0., 0.], 1.)),
            vector(model.plane.world([1., 0.], 0.)),
        )
    };
    let (start, height) = if let Motion::PlacedBore(p) | Motion::PlacedThrough(p) = &model.motion {
        // Project the whole bounding box. Opposite min/max corners alone
        // fail for axes with mixed signs.
        let bb = measure::bbox(target.ok_or("placed cut requires a target")?);
        let z = vector(p.z);
        let mid = ((bb.min + bb.max) * 0.5 - vector(p.origin)).dot(z);
        let half = (bb.max - bb.min).dot(Vec3::new(z.x.abs(), z.y.abs(), z.z.abs())) * 0.5;
        if matches!(model.motion, Motion::PlacedBore(_)) {
            // Move only the entry past the stock. Depth fixes the blind floor relative to the datum.
            (model.base, model.height + (mid + half).max(0.) + 1.)
        } else {
            (mid - half - 1., 2. * half + 2.)
        }
    } else if model.motion == Motion::Through {
        let bb = measure::bbox(target.ok_or("through cut requires a target")?);
        let a = model.plane.local(array(bb.min))[2];
        let b = model.plane.local(array(bb.max))[2];
        (a.min(b) - 1., (a - b).abs() + 2.)
    } else {
        (model.base, model.height)
    };
    let base = frame(start)?;
    if let Motion::PlacedLoft { sections } = &model.motion {
        let mut levels = Vec::new();
        for (f, s) in sections {
            let mut shapes = profiles_for(s)?;
            if shapes.len() != 1 {
                return Err("loft requires one island per section".into());
            }
            let basis = Frame::new(vector(f.origin), vector(f.z), vector(f.x))?;
            levels.push(springrep::loft::Section::new(shapes.remove(0), basis));
        }
        return Ok(springrep::loft::loft(&levels, true, &model.feature)?);
    }
    if let Motion::Loft { sections } = &model.motion {
        let mut levels = vec![];
        for (w, s) in sections {
            let mut shapes = profiles_for(s)?;
            if shapes.len() != 1 {
                return Err("loft requires one island per section".into());
            }
            levels.push(springrep::loft::Section::new(shapes.remove(0), frame(*w)?));
        }
        return Ok(springrep::loft::loft(&levels, true, &model.feature)?);
    }
    if let Motion::Draft { angle, down, .. } = model.motion
        && let Section::Ellipse { center, radii } = model.section
    {
        if hole.is_some() {
            return Err("secondary bore on drafted ellipse".into());
        }
        let e = crate::ir::Oval { center, radii };
        let d = height * angle.tan();
        let (lo, hi) = if down { (d, 0.) } else { (0., d) };
        let sections = [
            springrep::loft::Section::new(ellipse::parallel(&e, lo)?, base),
            springrep::loft::Section::new(ellipse::parallel(&e, hi)?, frame(start + height)?),
        ];
        return Ok(springrep::loft::loft(&sections, true, &model.feature)?);
    }
    let profiles = profiles_for(&model.section)?;
    if let Motion::Helix { turns, pitch, .. } = model.motion {
        // Each boundary segment sweeps a surface whose control net grows
        // with angular travel. Keep all previously accepted short sweeps,
        // including complex sections, and budget longer ones by total work.
        let segments = profiles
            .iter()
            .flat_map(|p| &p.loops)
            .try_fold(0usize, |n, lp| n.checked_add(lp.segments.len()))
            .ok_or("helix section size overflow")?;
        if segments == 0 || (turns > 100. && turns > 1024. / segments as f64) {
            return Err(format!(
                "helix sweep exceeds resource budget ({turns} turns, {segments} boundary segments)"
            )
            .into());
        }
        if !(pitch * turns).is_finite() {
            return Err("helix travel overflow".into());
        }
    }
    if let Motion::Tube {
        points,
        bend,
        bore,
        spline,
    } = &model.motion
    {
        let mut profile = profiles.into_iter().next().ok_or("missing tube profile")?;
        if let Some(d) = bore {
            profile = profile.with_holes(Profile::named_circle(Vec2::ZERO, *d, "bore").loops);
        }
        if *spline {
            let pts = points.iter().copied().map(vector).collect::<Vec<_>>();
            let curve = springrep::geom::BSpline::interpolate_bessel(&pts)?;
            let range = curve.domain();
            let path = springrep::geom::Curve::BSpline(curve);
            let z = path
                .d1(range.0)
                .1
                .unit()
                .ok_or("degenerate spline tangent")?;
            let start = Frame::new(pts[0], z, z.any_perpendicular())?;
            return Ok(springrep::sweep::along_curve(
                &profile,
                &start,
                &path,
                range,
                0.,
                &model.feature,
            )?);
        }
        return along_path(points, *bend, &profile, &model.feature, None);
    }
    if let Motion::Path {
        frame,
        points,
        bend,
    } = &model.motion
    {
        let [profile] = profiles.as_slice() else {
            return Err("path sweep requires one region".into());
        };
        return along_path(points, *bend, profile, &model.feature, Some(frame));
    }
    // Classify meridian segments before placement. Subtracting world-space
    // endpoints of a short axial line can turn a cylinder into a shallow cone.
    let (base, placement) = if let Motion::Revolve {
        placement: Some(_), ..
    } = model.motion
    {
        let local = Frame::new(Vec3::ZERO, Vec3::new(0., 0., 1.), Vec3::new(1., 0., 0.))?;
        let (x, y, z) = (base.x, base.y, base.z);
        let placement = springrep::math::Transform::rigid(
            [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]],
            base.origin,
        )?;
        (local, Some(placement))
    } else {
        (base, None)
    };
    let mut solids = profiles.iter().map(|p| match model.motion {
        Motion::Helix {
            origin,
            axis,
            pitch,
            left,
            turns,
            ..
        } => springrep::sweep::helix(
            p,
            &base,
            &springrep::sweep::Helix {
                origin: vector(origin),
                axis: vector(axis),
                rise: pitch / std::f64::consts::TAU,
                sign: if left { -1. } else { 1. },
            },
            turns * std::f64::consts::TAU,
            &model.feature,
        ),
        Motion::Revolve {
            origin,
            direction,
            radians,
            ..
        } => springrep::sweep::revolve(
            p,
            &base,
            base.at(origin[0], origin[1]),
            base.dir_to_world(Vec3::new(direction[0], direction[1], 0.)),
            radians,
            &model.feature,
        ),
        Motion::Draft { angle, down, .. } => {
            let blank = extrude(p, &base, height, &model.feature)?;
            let walls = blank
                .face_ids()
                .filter(|&id| {
                    blank
                        .face(id)
                        .names
                        .iter()
                        .any(|n| !matches!(n.face.as_str(), "start" | "end"))
                })
                .collect::<Vec<_>>();
            let neutral = if down {
                Frame::new(base.origin + base.z * height, -base.z, base.x)?
            } else {
                base
            };
            springrep::edit::draft(&blank, &walls, &neutral, angle)
        }
        _ => extrude(p, &base, height, &model.feature),
    });
    let mut solid = solids.next().ok_or("empty profile")??;
    for s in solids {
        solid.append(&s?);
    }
    if let Some(placement) = placement {
        solid.transform(&placement);
    }
    if let Some(h) = hole {
        let tool = extrude(
            &Profile::circle(Vec2::new(h.center[0], h.center[1]), h.diameter),
            &frame(start - 1.)?,
            height + 2.,
            &h.name,
        )?;
        solid = difference(&solid, &tool)?;
    }
    Ok(solid)
}
// Before the first boolean, a complete turn without a secondary bore
// is invariant under rotation about its axis. Move its parametric seam
// away from a coincident cutting plane, leaving the tool in world space.
fn retry_revolution_cut(m: &Model, stock: &Brep, tool: &Brep, op: Boolean) -> Option<Brep> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    if op != Boolean::Cut
        || m.hole.is_some()
        || !matches!(m.first.motion, Motion::Revolve { radians, .. } if radians.abs() == TAU)
    {
        return None;
    }
    let (origin, axis) = stock
        .face_ids()
        .find_map(|id| match &stock.face(id).surface {
            Surface::Revolution(r) => Some((r.origin, r.axis)),
            _ => None,
        })?;
    let mut rotated = stock.clone();
    rotated.transform(&springrep::math::Transform::rotation(
        origin, axis, FRAC_PI_2,
    ));
    combine(&rotated, tool, op).ok()
}

fn combine(a: &Brep, b: &Brep, op: Boolean) -> StepResult<Brep> {
    let result = boolean_result(a, b, op)?;
    if result.solid_ids().next().is_none() {
        return Err("boolean removed all material".into());
    }
    Ok(result)
}

// Empty is a valid intermediate set for independent sweep operations.
fn boolean_result(a: &Brep, b: &Brep, op: Boolean) -> StepResult<Brep> {
    if a.solid_ids().next().is_none() {
        return Ok(match op {
            Boolean::Add => b.clone(),
            Boolean::Cut | Boolean::Intersect => a.clone(),
        });
    }
    if b.solid_ids().next().is_none() {
        return Ok(match op {
            Boolean::Add | Boolean::Cut => a.clone(),
            Boolean::Intersect => b.clone(),
        });
    }
    let result = match op {
        Boolean::Add => {
            return boolean::union(a, b)
                .or_else(|err| recover_touching_union(a, b).ok_or_else(|| err.into()));
        }
        Boolean::Cut => difference(a, b)?,
        Boolean::Intersect => boolean::intersection(a, b)?,
    };
    if result.solid_ids().next().is_none()
        && let Some(recovered) = scaled_boolean(a, b, op)
    {
        return Ok(recovered);
    }
    Ok(result)
}

// An enclosing cutter leaves no sliver to recover. Scaling a very large
// cutter can lose its containment relation and return the original stock.
// Prove containment for polyhedra only. Every stock vertex must be strictly
// behind every outward support plane, even allowing for arithmetic roundoff.
fn strictly_enclosed(stock: &Brep, tool: &Brep) -> bool {
    use springrep::geom::Curve;
    if tool.solid_ids().count() != 1
        || tool.face_ids().count() != 6
        || tool.vertex_ids().count() != 8
        || tool.edge_ids().count() != 12
        || stock.vertex_ids().next().is_none()
        || ![stock, tool].iter().all(|b| {
            b.edge_ids()
                .all(|i| matches!(b.edge(i).curve, Some(Curve::Line(_))))
                && b.face_ids()
                    .all(|i| matches!(b.face(i).surface, Surface::Plane(_)))
        })
    {
        return false;
    }
    tool.face_ids().all(|i| {
        let face = tool.face(i);
        let Surface::Plane(p) = &face.surface else {
            return false;
        };
        let [l] = face.loops.as_slice() else {
            return false;
        };
        let edges = &tool.lp(*l).coedges;
        if edges.len() != 4 {
            return false;
        }
        let n = if face.reversed { -p.frame.z } else { p.frame.z };
        let behind = |q: Vec3| {
            let margin = 64. * f64::EPSILON * (1. + q.norm() + p.frame.origin.norm());
            (q - p.frame.origin).dot(n) < -margin
        };
        tool.vertex_ids().all(|v| {
            edges.iter().any(|&e| tool.coedge_start(e) == v) || behind(tool.vertex(v).point)
        }) && stock.vertex_ids().all(|v| behind(stock.vertex(v).point))
    })
}

// A short edge at a shared interface can be lost to absolute coincidence
// tests. Only retry when the bounding boxes meet along a plane, so the
// interiors are disjoint and the union volume must be exactly additive.
fn recover_touching_union(a: &Brep, b: &Brep) -> Option<Brep> {
    if a.solid_ids().count() != 1 || b.solid_ids().count() != 1 {
        return None;
    }
    let (x, y) = (measure::bbox(a), measure::bbox(b));
    let overlap =
        |lo: f64, hi: f64, other_lo: f64, other_hi: f64| hi.min(other_hi) - lo.max(other_lo);
    let widths = [
        overlap(x.min.x, x.max.x, y.min.x, y.max.x),
        overlap(x.min.y, x.max.y, y.min.y, y.max.y),
        overlap(x.min.z, x.max.z, y.min.z, y.max.z),
    ];
    if !widths.contains(&0.) || widths.iter().filter(|&&w| w > 0.).count() != 2 {
        return None;
    }
    let out = scaled_boolean(a, b, Boolean::Add)?;
    if out.solid_ids().count() != 1 || !springrep::check::check(&out).is_empty() {
        return None;
    }
    let expected = measure::volume(a) + measure::volume(b);
    let (area, volume) = measure::area_and_volume(&out);
    (area.is_finite() && (volume - expected).abs() <= springrep::tol::LINEAR * area).then_some(out)
}

// SpringRep uses an absolute coincidence tolerance. An empty difference or
// intersection can hide a thin overlap. Only retry analytic primitives, with
// a smaller scale for curved faces to limit intersection conditioning errors.
// Powers of two keep the unit conversion exact in floating point.
fn scaled_boolean(a: &Brep, b: &Brep, op: Boolean) -> Option<Brep> {
    if op == Boolean::Cut && strictly_enclosed(a, b) {
        return None;
    }
    let mut scale = 131072.;
    for body in [a, b] {
        for id in body.face_ids() {
            match body.face(id).surface {
                Surface::Plane(_) => (),
                Surface::Cylinder(_) => scale = 32.,
                _ => return None,
            }
        }
    }
    let resize = |body: &mut Brep, s: f64| {
        body.transform_similar([[s, 0., 0.], [0., s, 0.], [0., 0., s]], Vec3::ZERO)
            .ok()
    };
    let (mut x, mut y) = (a.clone(), b.clone());
    resize(&mut x, scale)?;
    resize(&mut y, scale)?;
    let mut out = match op {
        Boolean::Cut => difference(&x, &y).ok()?,
        Boolean::Intersect => boolean::intersection(&x, &y).ok()?,
        Boolean::Add => boolean::union(&x, &y).ok()?,
    };
    out.solid_ids().next()?;
    if !springrep::check::check(&out).is_empty() {
        return None;
    }
    resize(&mut out, 1. / scale)?;
    let volume = measure::volume(&out);
    (volume.is_finite() && volume > 0.).then_some(out)
}
/// Outcome of an edge-finish fallback strategy.
///
/// Distinguishes a pattern that does not match the current solid (`NotApplicable`,
/// so the chain tries the next strategy) from a matched pattern rejected on
/// geometric domain grounds (`Rejected`, which stops the chain and surfaces the
/// specific diagnostic instead of discarding it).
enum Fallback {
    NotApplicable,
    Applied(Box<Brep>),
    Rejected(StepError),
}

impl Fallback {
    fn applied(body: Brep) -> Self {
        Self::Applied(Box::new(body))
    }

    fn from_result(result: StepResult<Brep>) -> Self {
        match result {
            Ok(body) => Self::applied(body),
            Err(err) => Self::Rejected(err),
        }
    }

    fn or_else(self, next: impl FnOnce() -> Self) -> Self {
        match self {
            Self::NotApplicable => next(),
            other => other,
        }
    }

    fn finish(self, primary: impl Into<StepError>) -> StepResult<Brep> {
        match self {
            Self::Applied(body) => Ok(*body),
            Self::Rejected(err) => Err(err),
            Self::NotApplicable => Err(primary.into()),
        }
    }
}

fn circle_section(s: &Section) -> Option<([f64; 2], f64)> {
    match s {
        Section::Circle { diameter } => Some(([0., 0.], diameter / 2.)),
        Section::Contours(islands) => {
            let [island] = islands.as_slice() else {
                return None;
            };
            let [ring] = island.as_slice() else {
                return None;
            };
            let [
                crate::ir::Edge::Arc {
                    center,
                    radius,
                    sweep,
                    ..
                },
            ] = ring.as_slice()
            else {
                return None;
            };
            ((sweep.abs() - std::f64::consts::TAU).abs() < 1e-9).then_some((*center, *radius))
        }
        _ => None,
    }
}
// A half turn around the revolution axis is a symmetry of a complete
// sweep. Rebuild the union and resolve the witnesses afresh so no edge ID
// from the failed trim or rolling construction crosses the seam change.
fn retry_meridians(m: &Model) -> Fallback {
    let [
        Operation::Sweep(second),
        Operation::EdgeFinish {
            along: None,
            edges,
            radius,
            fillet,
            name,
            stop_at_ends: false,
        },
    ] = m.following.as_slice()
    else {
        return Fallback::NotApplicable;
    };
    if second.op != Boolean::Add
        || m.hole.is_some()
        || !edges
            .iter()
            .all(|s| matches!(s, crate::ir::EdgeSet::Near(_)))
    {
        return Fallback::NotApplicable;
    }
    fn opposite(s: &SweepFeature) -> StepResult<SweepFeature> {
        let mut out = s.clone();
        let Motion::Revolve {
            origin,
            direction,
            radians,
            placement,
        } = &mut out.motion
        else {
            return Err("expected full revolution".into());
        };
        if radians.abs() != std::f64::consts::TAU {
            return Err("expected full revolution".into());
        }
        let f = placement.get_or_insert_with(|| {
            Box::new(crate::ir::Frame {
                origin: [0.; 3],
                x: s.plane.world([1., 0.], 0.),
                z: s.plane.world([0., 0.], 1.),
            })
        });
        let x = vector(f.x);
        let z = vector(f.z);
        let y = z.cross(x);
        let axis = (x * direction[0] + y * direction[1])
            .unit()
            .ok_or("invalid rotation axis")?;
        let half_turn = |v: Vec3| axis * (2. * v.dot(axis)) - v;
        let offset = x * origin[0] + y * origin[1] + z * s.base;
        f.origin = array(vector(f.origin) + offset - half_turn(offset));
        f.x = array(half_turn(x));
        f.z = array(-z);
        Ok(out)
    }
    let (Ok(a), Ok(b)) = (opposite(&m.first), opposite(second)) else {
        return Fallback::NotApplicable;
    };
    for (left, right) in [(&a, second.as_ref()), (&m.first, &b), (&a, &b)] {
        let attempt = || -> StepResult<Brep> {
            let stock = sweep(left, None, None)?;
            let tool = sweep(right, None, Some(&stock))?;
            let solid = combine(&stock, &tool, Boolean::Add)?;
            let mut selected = Vec::new();
            for set in edges {
                for id in select::resolve(&solid, name, set)? {
                    if !selected.contains(&id) {
                        selected.push(id);
                    }
                }
            }
            let out = if *fillet {
                springrep::blend::fillet_edges(&solid, &selected, *radius, name)?
            } else {
                springrep::blend::chamfer_edges(&solid, &selected, *radius, name)?
            };
            if !springrep::check::check(&out).is_empty() {
                return Err("invalid finished revolution".into());
            }
            Ok(out)
        };
        if let Ok(out) = attempt() {
            return Fallback::applied(out);
        }
    }
    Fallback::NotApplicable
}
// A transverse drill's cylinder seam can split the bore rim inside the
// rolling contact interval. Rotate only the parameter origin of a circular
// two-point tool. Re-cut the original named stock and resolve witnesses anew.
fn reseamed_drill(
    prior: &[Operation],
    named: &BTreeMap<&String, Brep>,
    edges: &[crate::ir::EdgeSet<[f64; 3]>],
    radius: f64,
    name: &str,
) -> Fallback {
    let [
        ..,
        Operation::Sweep(tool),
        Operation::Combine {
            op: Boolean::Cut,
            left,
            right,
            ..
        },
    ] = prior
    else {
        return Fallback::NotApplicable;
    };
    let (
        Motion::Tube {
            points,
            bore: None,
            spline: false,
            ..
        },
        Section::Circle { diameter },
    ) = (&tool.motion, &tool.section)
    else {
        return Fallback::NotApplicable;
    };
    let [a, b] = points.as_slice() else {
        return Fallback::NotApplicable;
    };
    if right != &tool.feature
        || left == right
        || !edges
            .iter()
            .all(|e| matches!(e, crate::ir::EdgeSet::Near(_)))
    {
        return Fallback::NotApplicable;
    }
    let attempt = || -> StepResult<Brep> {
        let delta = vector(*b) - vector(*a);
        let z = delta.unit().ok_or("short drill")?;
        let frame = Frame::new(vector(*a), z, z.any_perpendicular().cross(z))?;
        let cutter = extrude(
            &Profile::circle(Vec2::ZERO, *diameter),
            &frame,
            delta.norm(),
            right,
        )?;
        let stock = named.get(left).ok_or("missing drill stock")?;
        let body = combine(stock, &cutter, Boolean::Cut)?;
        witnessed_fillet(&body, edges, radius, name)
    };
    match attempt() {
        Ok(body) => Fallback::applied(body),
        Err(_) => Fallback::NotApplicable,
    }
}

struct CylinderSpec<'a> {
    origin: Vec3,
    axis: Vec3,
    default_x: Vec3,
    height: f64,
    diameter: f64,
    feature: &'a str,
}

fn cylinder_spec(s: &SweepFeature) -> Option<CylinderSpec<'_>> {
    let (center, radius) = circle_section(&s.section)?;
    if !radius.is_finite() || radius <= 0. {
        return None;
    }
    match &s.motion {
        Motion::Tube {
            points,
            bore: None,
            spline: false,
            ..
        } => {
            let [a, b] = points.as_slice() else {
                return None;
            };
            if center != [0., 0.] {
                return None;
            }
            let delta = vector(*b) - vector(*a);
            let axis = delta.unit()?;
            let height = delta.norm();
            if !height.is_finite() || height <= 0. {
                return None;
            }
            Some(CylinderSpec {
                origin: vector(*a),
                axis,
                default_x: axis.any_perpendicular(),
                height,
                diameter: 2. * radius,
                feature: &s.feature,
            })
        }
        Motion::Linear => {
            if !s.height.is_finite() || s.height == 0. {
                return None;
            }
            Some(CylinderSpec {
                origin: vector(s.plane.world(center, s.base)),
                axis: vector(s.plane.world([0., 0.], 1.)),
                default_x: vector(s.plane.world([1., 0.], 0.)),
                height: s.height,
                diameter: 2. * radius,
                feature: &s.feature,
            })
        }
        Motion::Placed(frame) => {
            if !s.height.is_finite() || s.height == 0. {
                return None;
            }
            let base = Frame::new(
                vector(frame.origin) + vector(frame.z) * s.base,
                vector(frame.z),
                vector(frame.x),
            )
            .ok()?;
            Some(CylinderSpec {
                origin: base.origin + base.x * center[0] + base.y * center[1],
                axis: base.z,
                default_x: base.x,
                height: s.height,
                diameter: 2. * radius,
                feature: &s.feature,
            })
        }
        _ => None,
    }
}

// Rotating the angular seam of a circular cylinder operand in an additive union
// is an exact geometric symmetry. When an exposed cylinder seam interferes with
// a subsequent rolling-ball fillet or rebuild, retry with the seam aimed into
// the mating solid (and orthogonal quadrants as backup) and replay the trailing
// edge finishes with freshly resolved edge IDs.
fn reseamed_cylinder_union(
    m: &Model,
    op_index: usize,
    named: &BTreeMap<&String, Brep>,
) -> Fallback {
    let mut union_idx = op_index;
    while union_idx > 0
        && matches!(
            m.following[union_idx - 1],
            Operation::EdgeFinish {
                along: None,
                stop_at_ends: false,
                ..
            }
        )
    {
        union_idx -= 1;
    }
    if union_idx == 0 {
        return Fallback::NotApplicable;
    }
    union_idx -= 1;
    if !matches!(
        m.following[op_index],
        Operation::EdgeFinish {
            along: None,
            stop_at_ends: false,
            ..
        }
    ) {
        return Fallback::NotApplicable;
    }

    let mut owned_others: Vec<Brep> = Vec::new();
    let mut attempts: Vec<(CylinderSpec<'_>, usize, bool)> = Vec::new();
    let mut borrowed_others: Vec<&Brep> = Vec::new();
    match &m.following[union_idx] {
        Operation::Combine {
            op: Boolean::Add,
            left,
            right,
            ..
        } if left != right => {
            let (Some(a), Some(b)) = (named.get(left), named.get(right)) else {
                return Fallback::NotApplicable;
            };
            let sweep_of = |id: &String| {
                std::iter::once(&m.first)
                    .chain(m.following[..union_idx].iter().filter_map(|op| match op {
                        Operation::Sweep(s) => Some(s.as_ref()),
                        _ => None,
                    }))
                    .find(|s| {
                        &s.feature == id
                            && s.support.is_none()
                            && (s.feature != m.first.feature || m.hole.is_none())
                    })
            };
            let is_plain_cyl = |body: &Brep| {
                if body.solid_ids().count() != 1 || body.face_ids().count() != 3 {
                    return false;
                }
                let mut cyls = 0;
                let mut planes = 0;
                for fid in body.face_ids() {
                    match &body.face(fid).surface {
                        Surface::Cylinder(_) => cyls += 1,
                        Surface::Plane(_) => planes += 1,
                        _ => return false,
                    }
                }
                cyls == 1 && planes == 2
            };
            if is_plain_cyl(b)
                && let Some(spec) = sweep_of(right).and_then(cylinder_spec)
            {
                let idx = borrowed_others.len();
                borrowed_others.push(a);
                attempts.push((spec, idx, false));
            }
            if is_plain_cyl(a)
                && let Some(spec) = sweep_of(left).and_then(cylinder_spec)
            {
                let idx = borrowed_others.len();
                borrowed_others.push(b);
                attempts.push((spec, idx, true));
            }
        }
        Operation::Sweep(f) if union_idx == 0 && f.op == Boolean::Add && f.support.is_none() => {
            if let Some(spec) = cylinder_spec(f) {
                if let Some(b) = named.get(&m.first.feature) {
                    let idx = borrowed_others.len();
                    borrowed_others.push(b);
                    attempts.push((spec, idx, false));
                } else if let Ok(b) = sweep(&m.first, m.hole.as_ref(), None) {
                    let idx = usize::MAX - owned_others.len();
                    owned_others.push(b);
                    attempts.push((spec, idx, false));
                }
            }
            if m.hole.is_none()
                && let Some(spec) = cylinder_spec(&m.first)
                && let Ok(b) = sweep(f, None, None)
            {
                let idx = usize::MAX - owned_others.len();
                owned_others.push(b);
                attempts.push((spec, idx, true));
            }
        }
        _ => return Fallback::NotApplicable,
    }
    if attempts.is_empty() {
        return Fallback::NotApplicable;
    }

    for (spec, other_idx, left_is_cyl) in attempts {
        let other = if other_idx < borrowed_others.len() {
            borrowed_others[other_idx]
        } else {
            &owned_others[usize::MAX - other_idx]
        };
        let bb = measure::bbox(other);
        let other_center = (bb.min + bb.max) * 0.5;
        let toward = other_center - spec.origin;
        let proj = toward - spec.axis * toward.dot(spec.axis);
        let def_x = (spec.default_x - spec.axis * spec.default_x.dot(spec.axis))
            .unit()
            .unwrap_or_else(|| spec.axis.any_perpendicular());
        let def_y = spec.axis.cross(def_x);

        let mut candidates = Vec::with_capacity(4);
        if let Some(u) = proj.unit() {
            candidates.push(u);
        }
        candidates.extend([def_y, -def_x, -def_y]);
        let mut unique: Vec<Vec3> = Vec::new();
        for x in candidates {
            if x.dot(def_x) > 1. - springrep::tol::ANGULAR
                || unique
                    .iter()
                    .any(|prev| prev.dot(x) > 1. - springrep::tol::ANGULAR)
            {
                continue;
            }
            unique.push(x);
        }

        for x in unique {
            let attempt = || -> StepResult<Brep> {
                let frame = Frame::new(spec.origin, spec.axis, x)?;
                let cyl = extrude(
                    &Profile::circle(Vec2::ZERO, spec.diameter),
                    &frame,
                    spec.height,
                    spec.feature,
                )?;
                let mut body = if left_is_cyl {
                    combine(&cyl, other, Boolean::Add)?
                } else {
                    combine(other, &cyl, Boolean::Add)?
                };
                for op in &m.following[union_idx + 1..=op_index] {
                    let Operation::EdgeFinish {
                        name,
                        edges,
                        radius,
                        fillet,
                        ..
                    } = op
                    else {
                        return Err("expected edge finish".into());
                    };
                    let mut selected = Vec::new();
                    for set in edges {
                        for id in select::resolve(&body, name, set)? {
                            if !selected.contains(&id) {
                                selected.push(id);
                            }
                        }
                    }
                    body = if *fillet {
                        springrep::blend::fillet_edges(&body, &selected, *radius, name)?
                    } else {
                        springrep::blend::chamfer_edges(&body, &selected, *radius, name)?
                    };
                }
                if body.solid_ids().next().is_none() || !springrep::check::check(&body).is_empty() {
                    return Err("invalid reseamed finish".into());
                }
                Ok(body)
            };
            if let Ok(body) = attempt() {
                return Fallback::applied(body);
            }
        }
    }
    Fallback::NotApplicable
}

// A loft through full circles admits a common change of angular origin.
// Rotate each section basis, counter-rotate its centre, and recompute the
// cut and edge witnesses. Do not reuse edge IDs from a different seam.
fn reseamed_fillet(
    m: &Model,
    edges: &[crate::ir::EdgeSet<[f64; 3]>],
    radius: f64,
    name: &str,
) -> Fallback {
    let [Operation::Sweep(cut), Operation::EdgeFinish { .. }] = m.following.as_slice() else {
        return Fallback::NotApplicable;
    };
    let Motion::Loft { sections } = &cut.motion else {
        return Fallback::NotApplicable;
    };
    if cut.op != Boolean::Cut
        || !edges
            .iter()
            .all(|e| matches!(e, crate::ir::EdgeSet::Near(_)))
    {
        return Fallback::NotApplicable;
    }
    let attempt = || -> StepResult<Brep> {
        let mut levels = vec![];
        for (h, s) in sections {
            let ([x, y], r) = circle_section(s).ok_or("expected full circles")?;
            let plane = Frame::new(
                vector(cut.plane.world([0., 0.], *h)),
                vector(cut.plane.world([0., 0.], 1.)),
                vector(cut.plane.world([0., 1.], 0.)),
            )?;
            levels.push(springrep::loft::Section::new(
                Profile::circle(Vec2::new(y, -x), 2. * r),
                plane,
            ));
        }
        let stock = sweep(&m.first, m.hole.as_ref(), None)?;
        let tool = springrep::loft::loft(&levels, true, &cut.feature)?;
        let body = combine(&stock, &tool, Boolean::Cut)?;
        witnessed_fillet(&body, edges, radius, name)
    };
    match attempt() {
        Ok(body) => Fallback::applied(body),
        Err(_) => Fallback::NotApplicable,
    }
}
fn witnessed_fillet(
    body: &Brep,
    edges: &[crate::ir::EdgeSet<[f64; 3]>],
    radius: f64,
    name: &str,
) -> StepResult<Brep> {
    let mut ids = vec![];
    for set in edges {
        for id in select::resolve(body, name, set)? {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
    }
    Ok(springrep::blend::fillet_edges(body, &ids, radius, name)?)
}

// Section-normal wall thickness for ruled lofts. Trim the inset loft
// axially to leave the closed end at the requested thickness.
fn loft_shell(
    stock: &Brep,
    f: &SweepFeature,
    cap: &str,
    wall: f64,
    name: &str,
) -> StepResult<Brep> {
    let Motion::Loft { sections } = &f.motion else {
        return Err("expected loft".into());
    };
    let (a, b) = (sections[0].0, sections.last().unwrap().0);
    let (open, end) = if cap == "start" { (a, b) } else { (b, a) };
    let depth = (open - end).abs();
    if wall >= depth {
        return Err("wall consumes loft".into());
    }
    let plane = |w| {
        Frame::new(
            vector(f.plane.world([0., 0.], w)),
            vector(f.plane.world([0., 0.], 1.)),
            vector(f.plane.world([1., 0.], 0.)),
        )
    };
    // In the meridian, r - slope*z is constant along a cone.
    // Offset the line along its unit normal before trimming the floor.
    let inset = if let [(_, first), (_, last)] = sections.as_slice()
        && let (Some((c, r)), Some((d, s))) = (circle_section(first), circle_section(last))
        && c == d
    {
        wall * depth.hypot(s - r) / depth
    } else {
        wall
    };
    let mut levels = vec![];
    for (w, s) in sections {
        let profiles = profiles_for(s)?;
        let [profile] = profiles.as_slice() else {
            return Err("expected one loft section".into());
        };
        if profile.loops.len() != 1 {
            return Err("expected a simple loft outline".into());
        }
        let mut inner = springrep::profile::region::Region::of(profile)?
            .offset(-inset)?
            .profiles()?;
        if inner.len() != 1 || inner[0].loops.len() != 1 {
            return Err("inset breaks loft".into());
        }
        levels.push(springrep::loft::Section::new(inner.remove(0), plane(*w)?));
    }
    let tool = springrep::loft::loft(&levels, true, name)?;
    let bb = measure::bbox(stock);
    let size = (bb.max - bb.min).norm() + 1.;
    let [x, y, _] = f.plane.local(array((bb.max + bb.min) * 0.5));
    let base = if end > open { end - wall } else { end - size };
    let trim = extrude(
        &Profile::rect(Vec2::new(x, y), size * 2., size * 2.),
        &plane(base)?,
        size + wall,
        "end_trim",
    )?;
    let cavity = difference(&tool, &trim)?;
    let out = difference(stock, &cavity)?;
    if out.solid_ids().count() != 1 || measure::volume(&out) >= measure::volume(stock) {
        return Err("invalid loft shell".into());
    }
    Ok(out)
}

// A bounded pad can fit even when moving the entire plane would collapse
// a distant corner. The slab starts on the selected plane. Adjacent stock
// may cover part of its footprint, but the union must bury the whole base.
fn bounded_pad(
    solid: &Brep,
    id: springrep::topo::FaceId,
    mask: &SweepFeature,
    down: bool,
    by: f64,
    feature: &str,
    side: &str,
) -> StepResult<Brep> {
    let face = solid.face(id);
    let Surface::Plane(p) = &face.surface else {
        return Err("expected a planar pad".into());
    };
    let normal = if face.reversed { -p.frame.z } else { p.frame.z };
    let axis = vector(mask.plane.world([0., 0.], 1.));
    let cosine = normal.dot(if down { -axis } else { axis });
    if cosine <= springrep::tol::ANGULAR {
        return Err("mask must project out through the selected side".into());
    }
    // A witness can disambiguate ordinary offsets. After clipping, only
    // the originating edge label survives, so it must be unique here.
    let selected = |b: &Brep| {
        b.face_ids()
            .filter(|&i| {
                b.face(i)
                    .names
                    .iter()
                    .any(|n| n.feature == feature && n.face == side)
            })
            .count()
    };
    if selected(solid) != 1 {
        return Err("ambiguous planar pad support".into());
    }
    let prism = offset_prism(solid, mask, down, by / cosine)?;
    let check = |tool: &Brep| -> StepResult<()> {
        let trimmed = combine(solid, tool, Boolean::Intersect)?;
        if selected(&trimmed) != 1 {
            return Err("expected one selected face per pad".into());
        }
        Ok(())
    };
    if prism.solid_ids().count() == 1 {
        check(&prism)?;
    } else if let Section::Contours(islands) = &mask.section {
        let mut tool = mask.clone();
        for island in islands {
            tool.section = Section::Contours(vec![island.clone()]);
            check(&offset_prism(solid, &tool, down, by / cosine)?)?;
        }
    } else {
        return Err("expected separate polygon pad masks".into());
    }
    let bb = measure::bbox(&prism);
    let center = (bb.min + bb.max) * 0.5;
    let origin = center + normal * (p.frame.origin - center).dot(normal);
    let frame = Frame::new(origin, normal, p.frame.x)?;
    let size = (bb.max - bb.min).norm() + 1.;
    let slab = extrude(
        &Profile::rect(Vec2::ZERO, size, size),
        &frame,
        by,
        &mask.feature,
    )?;
    let patch = combine(&slab, &prism, Boolean::Intersect)?;
    let result = combine(solid, &patch, Boolean::Add)?;
    if result.face_ids().any(|f| {
        result
            .face(f)
            .names
            .iter()
            .any(|n| n.feature == mask.feature && n.face == "start")
    }) {
        return Err("unsupported overhanging pad".into());
    }
    Ok(result)
}

fn offset_prism(body: &Brep, mask: &SweepFeature, down: bool, extra: f64) -> StepResult<Brep> {
    let bb = measure::bbox(body);
    let mut tool = mask.clone();
    let axis = vector(tool.plane.world([0., 0.], 1.));
    tool.height = (bb.min - tool.base * axis)
        .norm()
        .max((bb.max - tool.base * axis).norm())
        + 1.
        + extra;
    if down {
        tool.base -= tool.height
    }
    sweep(&tool, None, None)
}

#[derive(Debug)]
pub(crate) struct BuildError {
    pub(crate) op_index: Option<usize>,
    pub(crate) error: Error,
}

pub(crate) fn build(m: &Model) -> crate::Result<Brep> {
    build_located(m).map_err(|e| e.error)
}

pub(crate) fn build_located(m: &Model) -> Result<Brep, BuildError> {
    let first_err = |e: StepError| BuildError {
        op_index: None,
        error: e.into_error(),
    };
    if matches!(m.first.motion, Motion::Limbs(..))
        || (matches!(m.first.motion, Motion::Mesh(_)) && sweep(&m.first, None, None).is_err())
    {
        return sculpt::sample(m).map_err(first_err);
    }
    if matches!(m.first.motion, Motion::Sculpt { .. }) {
        return sculpt::build(m).map_err(first_err);
    }
    let mut solid = sweep(&m.first, m.hole.as_ref(), None).map_err(first_err)?;
    // Only retain operands explicitly referenced by subsequent solid expressions.
    let needed: BTreeSet<_> = m
        .following
        .iter()
        .flat_map(|op| match op {
            Operation::Pattern { inputs, .. } | Operation::Mirror { inputs, .. } => {
                inputs.iter().collect()
            }
            Operation::Combine { left, right, .. } => vec![left, right],
            _ => vec![],
        })
        .collect();
    let mut named = BTreeMap::new();
    let mut feature_kinds = BTreeMap::new();
    if needed.contains(&m.first.feature) {
        named.insert(&m.first.feature, solid.clone());
    }
    for (op_index, op) in m.following.iter().enumerate() {
        // A named expression supplies both operands. An independent sweep
        // can also follow an empty set. Never export it or use it as support.
        let can_continue_empty = match m.following.get(op_index + 1) {
            Some(Operation::Combine { .. }) => true,
            Some(Operation::Sweep(next)) => {
                next.support.is_none()
                    && !matches!(
                        next.motion,
                        Motion::Through
                            | Motion::PlacedThrough(_)
                            | Motion::PlacedBore(_)
                            | Motion::Wrap(_)
                    )
            }
            _ => false,
        };
        solid = (|| -> StepResult<Brep> {
            let next = match op {
            Operation::DraftCaps {
                name,
                caps,
                radians,
                neutral_z,
            } => {
                let mut selected = BTreeSet::new();
                for (feature, role) in caps {
                    let mut matching = solid.face_ids().filter(|&f| {
                        solid
                            .face(f)
                            .names
                            .iter()
                            .any(|n| n.feature == *feature && n.face == *role)
                    });
                    let id = matching
                        .next()
                        .ok_or_else(|| format!("missing draft cap {feature}.{role}"))?;
                    if matching.next().is_some() || !selected.insert(id) {
                        return Err(
                            format!("ambiguous or repeated draft cap {feature}.{role}").into()
                        );
                    }
                    if !matches!(&solid.face(id).surface,Surface::Plane(p) if p.frame.z.z.abs()<=springrep::tol::ANGULAR)
                    {
                        return Err("draft requires vertical planar caps".into());
                    }
                }
                let neutral = Frame::new(Vec3::Z * *neutral_z, Vec3::Z, Vec3::X)?;
                let out = springrep::edit::draft(
                    &solid,
                    &selected.into_iter().collect::<Vec<_>>(),
                    &neutral,
                    *radians,
                )?;
                if out.solid_ids().count() != solid.solid_ids().count()
                    || !springrep::check::check(&out).is_empty()
                {
                    return Err("invalid drafted solid".into());
                }
                if needed.contains(name) {
                    named.insert(name, out.clone());
                }
                out
            }
            Operation::SewCut { name, rails } => {
                let cutter = sewn_tool(rails, name)?;
                let out = combine(&solid, &cutter, Boolean::Cut)?;
                if needed.contains(name) {
                    named.insert(name, cutter);
                }
                out
            }
            Operation::Split {
                name,
                plane,
                at,
                positive,
            } => {
                let bb = measure::bbox(&solid);
                let size = (bb.max - bb.min).norm() + 1.;
                let [x, y, z] = plane.local(array((bb.min + bb.max) * 0.5));
                let h = size + (z - at).abs();
                let frame = Frame::new(
                    vector(plane.world([x, y], if *positive { *at } else { at - h })),
                    vector(plane.world([0., 0.], 1.)),
                    vector(plane.world([1., 0.], 0.)),
                )?;
                let tool = extrude(
                    &Profile::rect(Vec2::ZERO, size * 2., size * 2.),
                    &frame,
                    h,
                    name,
                )?;
                let result = combine(&solid, &tool, Boolean::Intersect)?;
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
            #[cfg(not(feature = "experimental"))]
            Operation::DirectEdit { .. } | Operation::PointFinish { .. } => {
                return Err(Error::feature_disabled(crate::EXPERIMENTAL_DISABLED).into());
            }
            #[cfg(feature = "experimental")]
            Operation::DirectEdit {
                name,
                action,
                points,
                values,
            } => {
                let out = edit::apply(&solid, name, action, points, values)?;
                if needed.contains(name) {
                    named.insert(name, out.clone());
                }
                out
            }
            #[cfg(feature = "experimental")]
            Operation::PointFinish {
                name,
                points,
                radius,
                fillet,
            } => {
                // Resolve against the current trimmed topology, before changing any edges.
                let mut selected = Vec::new();
                for point in points {
                    let id = select::edge(&solid, name, *point)?;
                    // An edge set may have several witnesses on the same curve.
                    // Resolve every point and preserve first occurrence order.
                    if !selected.contains(&id) {
                        selected.push(id);
                    }
                }
                let out = if *fillet {
                    springrep::blend::fillet_edges(&solid, &selected, *radius, name)
                } else {
                    springrep::blend::chamfer_edges(&solid, &selected, *radius, name)
                }?;
                if needed.contains(name) {
                    named.insert(name, out.clone());
                }
                out
            }
            Operation::EdgeFinish {
                along,
                stop_at_ends,
                name,
                edges,
                radius,
                fillet,
            } => {
                // Resolve every operand against the same pre-finish topology.
                let mut selected = vec![];
                let mut seen = BTreeSet::new();
                for set in edges {
                    selected.extend(
                        select::resolve(&solid, name, set)?
                            .into_iter()
                            .filter(|id| seen.insert(*id)),
                    );
                }
                if *stop_at_ends {
                    select::require_stops(&solid, &seen, *fillet)?;
                }
                // A planar cap can end on two trims of one ruled parabola.
                // Keep the original selection checks and reselect on the joined wall.
                let out = if let Some((other, owner, role)) = along {
                    use springrep::blend::{ChamferSize, Edges, chamfer_with};
                    let mut faces = solid.face_ids().filter(|&id| {
                        solid
                            .face(id)
                            .names
                            .iter()
                            .any(|n| n.feature == *owner && n.face == *role)
                    });
                    let face = faces.next().ok_or("missing chamfer reference face")?;
                    if faces.next().is_some()
                        || selected.iter().any(|&edge| {
                            !solid
                                .edge_uses(edge)
                                .iter()
                                .any(|&c| solid.coedge_face(c) == face)
                        })
                    {
                        return Err(
                            "along must identify one face incident to every selected edge".into(),
                        );
                    }
                    chamfer_with(
                        &solid,
                        Edges::OnFace(&selected, face),
                        ChamferSize::Two(*radius, *other),
                        &Default::default(),
                        name,
                    )?
                } else if !*stop_at_ends
                    && let [crate::ir::EdgeSet::Near(w)] = edges.as_slice()
                    && let Ok(rebuilt) = parabola::finish(&solid, *w, *radius, name, *fillet)
                {
                    rebuilt
                } else if *fillet {
                    springrep::blend::fillet_edges(&solid, &selected, *radius, name).or_else(
                        |err| {
                            rolling::finish(&solid, &selected, *radius, name)
                                .or_else(|| {
                                    bevel::finish(m, op_index, &solid, &selected, *radius, name)
                                })
                                .or_else(|| {
                                    ridge::finish(m, op_index, &solid, &selected, *radius, name)
                                })
                                .or_else(|| lens::finish(m, &solid, &selected, *radius, name))
                                .or_else(|| prism::finish(&solid, edges, *radius, name, true))
                                .or_else(|| reseamed_fillet(m, edges, *radius, name))
                                .or_else(|| {
                                    reseamed_drill(
                                        &m.following[..op_index],
                                        &named,
                                        edges,
                                        *radius,
                                        name,
                                    )
                                })
                                .or_else(|| reseamed_cylinder_union(m, op_index, &named))
                                .or_else(|| retry_meridians(m))
                                .finish(err)
                        },
                    )?
                } else {
                    springrep::blend::chamfer_edges(&solid, &selected, *radius, name).or_else(
                        |err| {
                            transition::chamfer(&solid, &selected, *radius, name)
                                .or_else(|| prism::finish(&solid, edges, *radius, name, false))
                                .or_else(|| match bevel_base(m, op_index, *radius) {
                                    Ok(body) => Fallback::applied(body),
                                    Err(_) => Fallback::NotApplicable,
                                })
                                .or_else(|| reseamed_cylinder_union(m, op_index, &named))
                                .or_else(|| retry_meridians(m))
                                .finish(err)
                        },
                    )?
                };
                if needed.contains(name) {
                    named.insert(name, out.clone());
                }
                out
            }
            Operation::WallFinish {
                name,
                base,
                cut,
                radius,
                fillet,
            } => {
                let mut edges = vec![];
                let floor = measure::bbox(&solid).min.z;
                for id in solid.edge_ids() {
                    let mut bottom = false;
                    let mut wall = false;
                    for u in solid.edge_uses(id) {
                        let face = solid.face(solid.coedge_face(*u));
                        bottom |= face.names.iter().any(|n| n.feature == *base)
                            && matches!(&face.surface,Surface::Plane(p) if p.frame.z.z.abs()>1.-1e-9&&(p.frame.origin.z-floor).abs()<1e-7);
                        wall |= face
                            .names
                            .iter()
                            .any(|n| n.feature == *cut && n.face != "start" && n.face != "end");
                    }
                    if bottom && wall {
                        edges.push(id);
                    }
                }
                if edges.is_empty() {
                    return Err("missing wall intersection".into());
                }
                let out = if *fillet {
                    springrep::blend::fillet_edges(&solid, &edges, *radius, name)
                } else {
                    springrep::blend::chamfer_edges(&solid, &edges, *radius, name)
                }?;
                if needed.contains(name) {
                    named.insert(name, out.clone());
                }
                out
            }
            Operation::CutTool { name, tool, pose } => {
                let mut tool = imported(tool, name)?;
                if let Some(f) = pose {
                    attach(&mut tool, f)?;
                }
                let out = combine(&solid, &tool, Boolean::Cut)?;
                if measure::volume(&out) >= measure::volume(&solid) {
                    return Err(format!("{name}: tool misses stock").into());
                }
                if needed.contains(name) {
                    feature_kinds.insert(name.clone(), Boolean::Cut);
                    named.insert(name, tool);
                }
                out
            }
            Operation::Pattern {
                name,
                inputs,
                count,
                increment,
            } => {
                let mut group = None;
                let mut kind = None;
                for input in inputs {
                    let action = m.sweeps().find(|s| s.feature == *input).map_or_else(
                        || feature_kinds.get(input).copied().unwrap_or(Boolean::Add),
                        |s| s.op,
                    );
                    if action == Boolean::Intersect
                        || kind.replace(action).is_some_and(|old| old != action)
                    {
                        return Err("pattern requires like additive or subtractive features".into());
                    }
                    let tool = named.get(input).ok_or("missing pattern input")?;
                    group = Some(if let Some(prev) = group {
                        combine(&prev, tool, Boolean::Add)?
                    } else {
                        tool.clone()
                    });
                }
                let seed = group.ok_or("empty pattern")?;
                let action = kind.ok_or("empty pattern")?;
                feature_kinds.insert(name.clone(), action);
                let mut result = solid;
                let mut pattern = seed.clone();
                for i in 1..*count {
                    use crate::ir::PatternStep;
                    use springrep::math::Transform;
                    let mut copy = seed.clone();
                    copy.transform(&match increment {
                        PatternStep::Rotate(axis, step) => {
                            let mut dir = [0.; 3];
                            dir[*axis] = 1.;
                            Transform::rotation(Vec3::ZERO, vector(dir), *step * i as f64)
                        }
                        PatternStep::Offsets(points) => Transform::translation(vector(
                            *points.get(i - 1).ok_or("missing solid offset")?,
                        )),
                        PatternStep::Translate(by) => {
                            Transform::translation(vector(*by) * i as f64)
                        }
                        _ => return Err("unsupported pattern step".into()),
                    });
                    copy.rename_faces(|n| {
                        let mut k = n.clone();
                        k.feature = name.clone();
                        [k]
                    });
                    result = combine(&result, &copy, action)?;
                    if needed.contains(name) {
                        pattern = combine(&pattern, &copy, Boolean::Add)?;
                    }
                }
                if needed.contains(name) {
                    named.insert(name, pattern);
                }
                result
            }
            Operation::Drill(p) => {
                if p.placement.is_none() && !topology(&solid, m).faces.contains_key(&p.support) {
                    return Err(format!("missing hole support {}", p.support).into());
                }
                if let Some(point) = p.witness {
                    verify_drill_cap(&solid, p, point)?;
                }
                feature_kinds.insert(p.name.clone(), Boolean::Cut);
                let mut result = solid;
                let mut tools = Brep::new();
                let sign = if p.top { -1. } else { 1. };
                let bb = measure::bbox(&result);
                let diagonal = (bb.max - bb.min).norm();
                for &center in &p.centers {
                    let (entry, through) = if let Some(f) = &p.placement {
                        let x = vector(f.x);
                        let z = vector(f.z);
                        let origin = vector(f.origin) + x * center[0] + z.cross(x) * center[1];
                        // A frame origin can be outside the stock.
                        let reach = (origin - bb.min).norm() + diagonal + 1.;
                        (Frame::new(origin, -z, x)?, reach)
                    } else {
                        (
                            Frame::new(
                                vector(p.plane.world(center, p.start)),
                                vector(p.plane.world([0., 0.], sign)),
                                vector(p.plane.world([1., 0.], 0.)),
                            )?,
                            diagonal + 1.,
                        )
                    };
                    let radius = p.diameter / 2.;
                    let mut tool = springrep::primitive::cylinder(
                        &entry,
                        radius,
                        p.depth.unwrap_or(through),
                        &p.name,
                    )?;
                    if let Some([d, h]) = p.counterbore {
                        let head = springrep::primitive::cylinder(&entry, d / 2., h, &p.name)?;
                        tool = combine(&tool, &head, Boolean::Add)?;
                    }
                    if let Some(d) = p.countersink {
                        let cone = springrep::primitive::cone(
                            &entry,
                            d / 2.,
                            radius,
                            d / 2. - radius,
                            &p.name,
                        )?;
                        tool = combine(&tool, &cone, Boolean::Add)?;
                    }
                    let next = combine(&result, &tool, Boolean::Cut)?;
                    if measure::volume(&next) >= measure::volume(&result) {
                        return Err(format!("{}: hole misses stock", p.name).into());
                    }
                    result = next;
                    if needed.contains(&p.name) {
                        tools.append(&tool);
                    }
                }
                if needed.contains(&p.name) {
                    named.insert(&p.name, tools);
                }
                result
            }
            Operation::FaceOffset {
                name,
                feature,
                index,
                near,
                by,
                mask,
                down,
            } => {
                let side = format!("edge_0_{index}");
                let witness = near
                    .map(|p| measure::face_at(&solid, vector(p)).ok_or("missing offset witness"))
                    .transpose()?;
                let mut ids = solid.face_ids().filter(|&id| {
                    witness.is_none_or(|(i, _)| i == id)
                        && solid
                            .face(id)
                            .names
                            .iter()
                            .any(|n| n.feature == *feature && n.face == side)
                });
                let id = ids.next().ok_or("missing offset side")?;
                if ids.next().is_some() {
                    return Err("ambiguous offset side".into());
                }
                let result = if *by == 0. {
                    solid.clone()
                } else {
                    match springrep::edit::thicken(&solid, &[id], *by) {
                        Ok(layer) => {
                            let prism = offset_prism(&layer, mask, *down, 0.)?;
                            let patch = combine(&layer, &prism, Boolean::Intersect)?;
                            combine(
                                &solid,
                                &patch,
                                if *by > 0. { Boolean::Add } else { Boolean::Cut },
                            )?
                        }
                        Err(
                            springrep::Error::Unsupported(_) | springrep::Error::InvalidInput(_),
                        ) if *by > 0. && matches!(solid.face(id).surface, Surface::Plane(_)) => {
                            bounded_pad(&solid, id, mask, *down, *by, feature, &side)?
                        }
                        Err(err) => return Err(err.into()),
                    }
                };
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
            Operation::Shell {
                except,
                name,
                feature,
                caps,
                witnesses,
                wall,
            } => {
                if except.is_empty()
                    && witnesses.is_empty()
                    && let [cap] = caps.as_slice()
                    && matches!(cap.as_str(), "start" | "end")
                    && op_index == 0
                    && m.first.feature == *feature
                    && matches!(m.first.motion, Motion::Loft { .. })
                {
                    let shelled = loft_shell(&solid, &m.first, cap, *wall, name)?;
                    if needed.contains(name) {
                        named.insert(name, shelled.clone());
                    }
                    return Ok(shelled);
                }
                let mut faces = vec![];
                for cap in caps.iter().chain(except.iter().map(|x| &x.0)) {
                    let mut matches = solid.face_ids().filter(|&id| {
                        let face = solid.face(id);
                        let role = if let Surface::Plane(p) = &face.surface {
                            direction(array(if face.reversed { -p.frame.z } else { p.frame.z }))
                        } else {
                            None
                        };
                        face.names.iter().any(|f| {
                            f.feature == *feature && (f.face == *cap || role == Some(cap.as_str()))
                        })
                    });
                    let id = matches.next().ok_or("missing shell opening")?;
                    if matches.next().is_some() || faces.contains(&id) {
                        return Err("ambiguous or duplicate shell opening".into());
                    }
                    faces.push(id);
                }
                let walls = faces.split_off(caps.len());
                // The immediately preceding finish names the current body.
                // Its surviving planar caps retain their original face names.
                let on_result = matches!(m.following[..op_index].last(),
                    Some(Operation::EdgeFinish {name,..} | Operation::Finish {name,..}
                        | Operation::WallFinish {name,..}) if name == feature);
                for point in witnesses {
                    let id = select::shell_face(
                        &solid,
                        (!on_result).then_some(feature.as_str()),
                        vector(*point),
                    )?;
                    if faces.contains(&id) {
                        return Err("duplicate shell opening".into());
                    }
                    faces.push(id);
                }
                let mut result = springrep::edit::shell(
                    &solid,
                    &faces,
                    *wall,
                    springrep::edit::Wall::Inward,
                    name,
                )?;
                if faces.is_empty() {
                    // The kernel can return unchanged stock if a thick wall
                    // consumes its cavity. Require a new closed inner boundary
                    // on every body, including when stock already has voids.
                    if result.solid_ids().count() != solid.solid_ids().count()
                        || result.solid_ids().next().is_none()
                        || result.solid_ids().any(|id| {
                            let body = result.solid(id);
                            // springrep stores the `body.outer` exterior shells first
                            // and any void/cavity shells after them.
                            !body.shells.iter().skip(body.outer).any(|&shell| {
                                let faces = &result.shell(shell).faces;
                                !faces.is_empty()
                                    && faces.iter().all(|&f| {
                                        result
                                            .face(f)
                                            .names
                                            .iter()
                                            .any(|n| n.feature == *name && n.face == "inner")
                                    })
                            })
                        })
                    {
                        return Err("closed shell requires a surviving cavity in each solid".into());
                    }
                }
                let mut changes = std::collections::HashMap::new();
                for (id, (_, target)) in walls.into_iter().zip(except) {
                    if faces.contains(&id) {
                        return Err("shell exception selects opening".into());
                    }
                    let outer = solid.face(id);
                    let Surface::Plane(p) = &outer.surface else {
                        return Err("shell exception requires planar wall".into());
                    };
                    let n = if outer.reversed {
                        -p.frame.z
                    } else {
                        p.frame.z
                    };
                    let mut ids = result.face_ids().filter(|&i| {
                        let inner = result.face(i);
                        let Surface::Plane(q) = &inner.surface else {
                            return false;
                        };
                        let normal = if inner.reversed {
                            -q.frame.z
                        } else {
                            q.frame.z
                        };
                        inner
                            .names
                            .iter()
                            .any(|f| f.feature == *name && f.face == "inner")
                            && normal.dot(n) < -1. + 1e-9
                            && ((q.frame.origin - p.frame.origin).dot(n) + wall).abs() < 1e-7
                    });
                    let i = ids.next().ok_or("missing shell inner wall")?;
                    if ids.next().is_some() {
                        return Err("ambiguous shell inner wall".into());
                    }
                    if target != wall {
                        changes.insert(i, target - wall);
                    }
                }
                if !changes.is_empty() {
                    result = springrep::edit::offset_faces(&result, &changes)?;
                }
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
            Operation::Mirror {
                name,
                inputs,
                plane,
            } => {
                let mut combined = None;
                let mut kind = None;
                for input in inputs {
                    let mut tool = named.get(input).ok_or("missing mirror operand")?.clone();
                    let op = m.sweeps().find(|s| s.feature == *input).map_or_else(
                        || feature_kinds.get(input).copied().unwrap_or(Boolean::Add),
                        |f| f.op,
                    );
                    if kind.replace(op).is_some_and(|k| k != op) || op == Boolean::Intersect {
                        return Err("mirror requires like additive or subtractive features".into());
                    }
                    let [x, y, z] = plane.world([0., 0.], 1.).map(|v| 1. - 2. * v.abs());
                    tool.transform_similar([[x, 0., 0.], [0., y, 0.], [0., 0., z]], Vec3::ZERO)?;
                    tool.rename_faces(|n| {
                        let mut label = n.clone();
                        label.feature = name.clone();
                        [label]
                    });
                    combined = Some(if let Some(prev) = combined {
                        combine(&prev, &tool, Boolean::Add)?
                    } else {
                        tool
                    });
                }
                let tool = combined.ok_or("empty mirror")?;
                let op = kind.ok_or("missing mirror kind")?;
                feature_kinds.insert(name.clone(), op);
                let result = combine(&solid, &tool, op)?;
                if needed.contains(name) {
                    named.insert(name, tool);
                }
                result
            }
            Operation::Finish {
                name,
                feature,
                caps,
                radius,
                fillet,
            } => {
                let mut seen = BTreeSet::new();
                let mut selected = Vec::new();
                for id in solid.edge_ids() {
                    let e = solid.edge(id);
                    if e.is_degenerate() {
                        continue;
                    }
                    let roles: Vec<_> = solid
                        .edge_uses(id)
                        .iter()
                        .flat_map(|u| &solid.face(solid.coedge_face(*u)).names)
                        .filter(|n| n.feature == *feature)
                        .map(|n| n.face.as_str())
                        .collect();
                    if caps.is_empty() {
                        if !roles.is_empty()
                            && matches!(e.curve, Some(springrep::geom::Curve::Circle(_)))
                        {
                            selected.push(id);
                        }
                    } else if roles.iter().any(|r| !matches!(*r, "start" | "end")) {
                        for cap in caps {
                            if roles.contains(&cap.as_str()) {
                                seen.insert(cap);
                                selected.push(id);
                                break;
                            }
                        }
                    }
                }
                if selected.is_empty() || seen.len() != caps.len() {
                    return Err(format!("missing or duplicate edge selection for {feature}").into());
                }
                let result = if *fillet {
                    springrep::blend::fillet_edges(&solid, &selected, *radius, name)?
                } else {
                    match springrep::blend::chamfer_edges(&solid, &selected, *radius, name) {
                        Ok(body) => body,
                        Err(e)
                            if op_index + 1 == m.following.len()
                                && feature == &m.first.feature
                                && caps == &["end"] =>
                        {
                            scallop::bevel(m, *radius, name).map_err(|_| e)?
                        }
                        Err(e)
                            if op_index + 1 == m.following.len()
                                && feature == &m.first.feature
                                && caps == &["start"] =>
                        {
                            bevel_base(m, op_index, *radius).map_err(|_| e)?
                        }
                        Err(e) => return Err(e.into()),
                    }
                };
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
            Operation::Sweep(f) => {
                let original_feature = &f.feature;
                let mut adjusted;
                let mut f = f.as_ref();
                if let Some(key) = &f.support {
                    let t = topology(&solid, m);
                    // A transverse extrusion clipped from both sides may have
                    // lost its end cap but retain its horizontal roof.
                    if !t.faces.contains_key(key)
                        && f.plane != crate::ir::Plane::Xy
                        && let Some(id) = key.strip_suffix(".top")
                        && f.motion == Motion::Linear
                        && let Some(stock) = m.sweeps().find(|s| s.feature == id)
                    {
                        let roof = measure::bbox(&solid).max.z;
                        let count = solid.face_ids().filter(|&i| {
                            let face = solid.face(i);
                            matches!(&face.surface, Surface::Plane(p) if (p.frame.origin.z-roof).abs()<1e-7 && (if face.reversed {-p.frame.z.z} else {p.frame.z.z})>1.-1e-9)
                            && face.names.iter().any(|n|n.feature==id)
                        }).count();
                        if count != 1 {
                            return Err(
                                format!("expected a unique horizontal roof for {key}").into()
                            );
                        }
                        adjusted = f.clone();
                        adjusted.plane = crate::ir::Plane::Xy;
                        adjusted.base += roof - (stock.base + stock.height);
                        f = &adjusted;
                    } else {
                        t.face(key)?;
                    }
                }
                let tool = sweep(f, None, Some(&solid)).map_err(|e| e.context(&f.feature))?;
                let result = boolean_result(&solid, &tool, f.op)
                    .or_else(|err| {
                        if op_index == 0 {
                            ellipse::recess(m, f)
                                .ok()
                                .or_else(|| horn::sector(m, &solid, &tool, f))
                                .or_else(|| retry_revolution_cut(m, &solid, &tool, f.op))
                                .ok_or(err)
                        } else {
                            Err(err)
                        }
                    })
                    .map_err(|e| e.context(&f.feature))?;
                if result.solid_ids().next().is_none()
                    && (!can_continue_empty || f.op == Boolean::Add)
                {
                    return Err(format!("{}: boolean removed all material", f.feature).into());
                }
                if needed.contains(&f.feature) {
                    named.insert(original_feature, tool);
                }
                result
            }
            Operation::Combine {
                name,
                op,
                left,
                right,
            } => {
                let a = named.get(left).ok_or("missing left operand")?;
                let b = named.get(right).ok_or("missing right operand")?;
                let result = boolean_result(a, b, *op).map_err(|e| e.context(name))?;
                if result.solid_ids().next().is_none() && !can_continue_empty {
                    return Err(format!("{name}: boolean removed all material").into());
                }
                if needed.contains(name) {
                    named.insert(name, result.clone());
                }
                result
            }
            _ => return Err("unsupported operation".into()),
        };
            Ok(next)
        })()
        .map_err(|e| BuildError {
            op_index: Some(op_index),
            error: e.into_error(),
        })?;
    }
    Ok(solid)
}
// A repeated cut can have several disjoint floors. Resolve each drill
// against one complete disk, never an arbitrary fragment of a split face.
fn circular_floors(
    b: &Brep,
    key: &str,
    count: usize,
    points: &[[f64; 2]],
) -> Option<crate::ir::Frame> {
    let (feature, role) = key.rsplit_once('.')?;
    let cap = if role == "bottom" { "start" } else { "end" };
    let mut disks = Vec::new();
    for id in b.face_ids() {
        let face = b.face(id);
        if !face
            .names
            .iter()
            .any(|n| n.feature == feature && n.face == cap)
        {
            continue;
        }
        let (Surface::Plane(p), [lp]) = (&face.surface, face.loops.as_slice()) else {
            return None;
        };
        let [co] = b.lp(*lp).coedges.as_slice() else {
            return None;
        };
        let Some(springrep::geom::Curve::Circle(c)) = &b.edge(b.coedge(*co).edge).curve else {
            return None;
        };
        disks.push((
            c.frame.origin,
            c.radius,
            if face.reversed { -p.frame.z } else { p.frame.z },
            p.frame.x,
        ));
    }
    let &(origin, _, z, x) = disks.first()?;
    if disks.len() != count
        || disks
            .iter()
            .any(|(o, _, n, _)| *n != z || (*o - origin).dot(z) != 0.)
    {
        return None;
    }
    use crate::ir::Plane;
    let plane = [Plane::Xy, Plane::Xz, Plane::Yz]
        .into_iter()
        .find(|p| p.local(array(z))[2].abs() == 1.)?;
    let w = plane.local(array(origin))[2];
    for &[mut u, v] in points {
        if plane.local(array(z))[2] < 0. {
            u = -u;
        }
        let pt = vector(plane.world([u, v], w));
        if disks
            .iter()
            .filter(|(o, r, _, _)| (pt - *o).norm() < *r)
            .count()
            != 1
        {
            return None;
        }
    }
    Some(crate::ir::Frame {
        origin: array(origin),
        z: array(z),
        x: array(x),
    })
}

fn support_model(first: &SweepFeature, following: &[Operation]) -> Model {
    Model {
        first: first.clone(),
        following: following.to_vec(),
        name: String::new(),
        metadata: Default::default(),
        hole: None,
        frames: Default::default(),
        frame_sets: Default::default(),
        parameters: vec![],
        topology: Default::default(),
        evaluated: None,
        pmi: Default::default(),
    }
}
/// Caches the intermediate B-rep (and lazily its topology) at a given
/// `following.len()` so consecutive support queries (transverse sketches,
/// drills, ribs) and the final inspection avoid rebuilding the same prefix
/// from scratch.
#[derive(Default)]
pub(crate) struct SupportCache {
    cached: Option<(usize, Brep, Option<Topology>)>,
    #[cfg(test)]
    builds: usize,
    #[cfg(test)]
    topo_builds: usize,
}

impl SupportCache {
    fn ensure_solid(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
    ) -> crate::Result<&Brep> {
        let len = following.len();
        if self.cached.as_ref().is_none_or(|(n, _, _)| *n != len) {
            let m = support_model(first, following);
            let solid = build(&m)?;
            self.cached = Some((len, solid, None));
            #[cfg(test)]
            {
                self.builds += 1;
            }
        }
        Ok(&self.cached.as_ref().unwrap().1)
    }

    fn ensure_with_topology(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
    ) -> crate::Result<(&Brep, &Topology)> {
        self.ensure_solid(first, following)?;
        let (_, solid, topo) = self.cached.as_mut().unwrap();
        if topo.is_none() {
            let m = support_model(first, following);
            *topo = Some(topology(solid, &m));
            #[cfg(test)]
            {
                self.topo_builds += 1;
            }
        }
        Ok((solid, topo.as_ref().unwrap()))
    }

    pub(crate) fn rib_section(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
        plane: crate::ir::Plane,
        mid: f64,
        width: f64,
        ends: [crate::ir::Point; 2],
    ) -> crate::Result<Section> {
        let solid = self.ensure_solid(first, following)?;
        rib::section(solid, plane, mid, width, ends)
    }

    pub(crate) fn plane(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
        key: &str,
        drills: Option<&[[f64; 2]]>,
    ) -> crate::Result<crate::ir::Frame> {
        let (solid, t) = self.ensure_with_topology(first, following)?;
        if let Some(points) = drills
            && let Some(&count) = t.faces.get(key)
            && count > 1
            && let Some(frame) = circular_floors(solid, key, count, points)
        {
            return Ok(frame);
        }
        t.face(key).map_err(Error::model)?;
        t.planes
            .get(key)
            .cloned()
            .ok_or_else(|| Error::model(format!("expected planar face {key}")))
    }
}

fn direction([x, y, _]: [f64; 3]) -> Option<&'static str> {
    let parallel = 1. - 1e-12;
    if x.abs() > parallel {
        Some(if x > 0. { "right" } else { "left" })
    } else if y.abs() > parallel {
        Some(if y > 0. { "back" } else { "front" })
    } else {
        None
    }
}
/// Resolve the whole pattern on the pre-drill solid. A preceding hole in
/// this same pattern must not change the face selected for later centres.
fn verify_drill_cap(b: &Brep, drill: &crate::ir::DrillPattern, point: [f64; 3]) -> StepResult<()> {
    use springrep::tol::LINEAR;
    let interior = |p: Vec3| {
        let (id, d) = measure::face_at(b, p)?;
        if d > LINEAR || measure::edge_at(b, p).is_some_and(|(_, gap)| gap <= LINEAR) {
            return None;
        }
        Some(id)
    };
    let selected = interior(vector(point)).ok_or("expected an interior cap witness")?;
    let (feature, role) = drill
        .support
        .rsplit_once('.')
        .ok_or("expected a cap support")?;
    let alias = if drill.top { "end" } else { "start" };
    let face = b.face(selected);
    if !matches!(face.surface, Surface::Plane(_))
        || !face
            .names
            .iter()
            .any(|n| n.feature == feature && (n.face == role || n.face == alias))
    {
        return Err("witness is outside the named cap".into());
    }
    for &center in &drill.centers {
        if interior(vector(drill.plane.world(center, drill.start))) != Some(selected) {
            return Err("drill centre is outside the selected cap fragment".into());
        }
    }
    Ok(())
}

fn topology(b: &Brep, m: &Model) -> Topology {
    let mut t = Topology::default();
    let mut labels = BTreeMap::new();
    for id in b.face_ids() {
        let f = b.face(id);
        t.face_count += 1;
        if let Surface::Cylinder(c) = &f.surface {
            let z = c.frame.z;
            let q = c.frame.origin - z * c.frame.origin.dot(z);
            t.cylinders.push([c.radius, z.x, z.y, z.z, q.x, q.y, q.z]);
        }
        let mut keys = BTreeSet::new();
        let plane = if let Surface::Plane(p) = &f.surface {
            Some(crate::ir::Frame {
                origin: array(p.frame.origin),
                x: array(p.frame.x),
                z: array(if f.reversed { -p.frame.z } else { p.frame.z }),
            })
        } else {
            None
        };
        for name in &f.names {
            keys.insert(name.to_string());
            if let Some(role) = plane.as_ref().and_then(|p| direction(p.z)) {
                keys.insert(format!("{}.{role}", name.feature));
            }
            let alias = match name.face.as_str() {
                "start" => Some("bottom"),
                "end" => Some("top"),
                "side" => Some("wall"),
                _ => None,
            };
            if let Some(role) = alias {
                keys.insert(format!("{}.{role}", name.feature));
            }
            if let Some(p) = &plane
                && let Some(feature) = m.sweeps().find(|s| s.feature == name.feature)
                && let Motion::Revolve {
                    direction,
                    ref placement,
                    ..
                } = feature.motion
            {
                let axis = if let Some(f) = placement {
                    let x = vector(f.x);
                    x * direction[0] + vector(f.z).cross(x) * direction[1]
                } else {
                    vector(feature.plane.world(direction, 0.))
                };
                let dot = axis.dot(vector(p.z));
                if dot.abs() > 1. - 1e-9 {
                    let key = format!(
                        "{}.{}",
                        name.feature,
                        if dot > 0. { "top" } else { "bottom" }
                    );
                    let entry = t
                        .extremities
                        .entry(key.clone())
                        .or_insert_with(|| p.clone());
                    if (vector(p.origin) - vector(entry.origin)).dot(vector(p.z)) > 0. {
                        *entry = p.clone();
                    }
                    keys.insert(key);
                }
            }
        }
        for key in &keys {
            let count = t.faces.entry(key.clone()).or_default();
            *count += 1;
            // Keep a candidate only as long as every fragment agrees. Once
            // lost, a later plane cannot restore an ambiguous support.
            if *count == 1 {
                if let Some(p) = &plane {
                    t.planes.insert(key.clone(), p.clone());
                }
            } else if let Some(first) = t.planes.get(key)
                && !plane.as_ref().is_some_and(|p| {
                    let z = vector(first.z);
                    (z - vector(p.z)).norm() <= 1e-12
                        && (vector(first.origin) - vector(p.origin)).dot(z).abs()
                            <= springrep::tol::LINEAR
                })
            {
                t.planes.remove(key);
            }
        }
        labels.insert(id, keys);
    }
    for (key, p) in &t.planes {
        if t.faces[key] > 1 && (key.ends_with(".top") || key.ends_with(".bottom")) {
            t.extremities
                .entry(key.clone())
                .or_insert_with(|| p.clone());
        }
    }
    t.planes.retain(|k, _| t.faces.get(k) == Some(&1));
    for edge in b.edge_ids() {
        let adjacent: BTreeSet<_> = b
            .edge_uses(edge)
            .iter()
            .map(|c| b.coedge_face(*c))
            .collect();
        let mut pairs = BTreeSet::new();
        for a in &adjacent {
            for z in adjacent.range((std::ops::Bound::Excluded(a), std::ops::Bound::Unbounded)) {
                for x in &labels[a] {
                    for y in &labels[z] {
                        if x != y {
                            pairs.insert((x.min(y).clone(), x.max(y).clone()));
                        }
                    }
                }
            }
        }
        let e = b.edge(edge);
        if e.is_degenerate() {
            continue;
        }
        for key in pairs {
            t.edges
                .entry(key)
                .or_default()
                .push(crate::ir::EdgeLocation {
                    start: array(b.vertex(e.start).point),
                    end: array(b.vertex(e.end).point),
                });
        }
    }
    t
}
pub(crate) fn inspect(m: &mut Model, cache: SupportCache) -> Result<Brep, BuildError> {
    let (b, topo) = match cache.cached {
        Some((len, solid, cached_topo)) if len == m.following.len() && m.hole.is_none() => {
            let topo = cached_topo.unwrap_or_else(|| topology(&solid, m));
            (solid, topo)
        }
        _ => {
            let b = build_located(m)?;
            let topo = topology(&b, m);
            (b, topo)
        }
    };
    m.topology = topo;
    if !m.following.is_empty()
        || m.first.motion != Motion::Linear
        || matches!(
            m.first.section,
            Section::InsetEllipse(..)
                | Section::OrientedEllipses(_)
                | Section::SplinePath(_)
                | Section::NotchedRect(..)
                | Section::RectUnion(..)
                | Section::EllipticRegion { .. }
        )
    {
        let bb = measure::bbox(&b);
        let mass = measure::mass_properties(&b);
        m.evaluated = Some(Measurements {
            dimensions: array(bb.max - bb.min),
            bbox_min: array(bb.min),
            bbox_max: array(bb.max),
            centroid: array(mass.centre),
            volume: mass.volume,
            solids: b.solid_ids().count(),
            diameters: Vec::new(),
        });
    }
    Ok(b)
}
fn spring_step_from(m: &Model, body: &Brep) -> crate::Result<String> {
    if let Some(text) =
        cavity::write(m, body).map_err(|e| e.into_error().with_kind(ErrorKind::Export))?
    {
        return Ok(text);
    }
    check_bounds(body)?;
    // PMI references unique source faces. Partition geometry-only exports.
    if m.pmi.is_empty()
        && let Some(divided) = partition::partition(body)
        && let Ok(text) = step::write(&divided, &m.name)
    {
        return Ok(text);
    }
    step::write(body, &m.name).map_err(|e| Error::export(e.to_string()))
}
pub(crate) fn export_step_from(model: &Model, body: &Brep) -> crate::Result<String> {
    if model.pmi.is_empty() {
        spring_step_from(model, body)
    } else {
        export_ap242_from(model, body, &UuidPolicy::default())
    }
}
pub fn export_step(model: &Model) -> crate::Result<String> {
    if model.pmi.is_empty() {
        let body = build(model)?;
        spring_step_from(model, &body)
    } else {
        export_ap242(model)
    }
}

/// Stable identifiers for AP242 exports.
#[derive(Default, Debug, Clone, PartialEq, Eq)]
pub enum UuidPolicy {
    /// Derive the part namespace from its name under PartUp's fixed UUID.
    #[default]
    PartName,
    /// Use this UUID directly as the part namespace.
    Namespace(String),
    Disabled,
}

pub(crate) fn export_ap242_from(
    model: &Model,
    body: &Brep,
    policy: &UuidPolicy,
) -> crate::Result<String> {
    #[cfg(feature = "ap242")]
    {
        crate::ap242::convert(model, spring_step_from(model, body)?, policy)
    }
    #[cfg(not(feature = "ap242"))]
    {
        let _ = (model, body, policy);
        Err(Error::feature_disabled(
            "rebuild with the ap242 feature to export semantic PMI",
        ))
    }
}

pub fn export_ap242(model: &Model) -> crate::Result<String> {
    export_ap242_with_uuids(model, &UuidPolicy::default())
}

pub fn export_ap242_with_uuids(model: &Model, policy: &UuidPolicy) -> crate::Result<String> {
    #[cfg(feature = "ap242")]
    {
        let body = build(model)?;
        export_ap242_from(model, &body, policy)
    }
    #[cfg(not(feature = "ap242"))]
    {
        let _ = (model, policy);
        Err(Error::feature_disabled(
            "rebuild with the ap242 feature to export semantic PMI",
        ))
    }
}

// The same uniform parameter grid on each interpolant makes adjacent
// ruled strips share the entire rail, including its knot vector.
fn sewn_tool(rails: &[Vec<[f64; 3]>], name: &str) -> StepResult<Brep> {
    use springrep::{
        geom::{BSpline, NurbsSurface},
        sew::{Piece, Span, sew},
    };
    let n = rails[0].len();
    let knots = (0..n)
        .map(|i| i as f64 / (n - 1) as f64)
        .collect::<Vec<_>>();
    let curves = rails
        .iter()
        .map(|r| {
            BSpline::interpolate_at(&r.iter().copied().map(vector).collect::<Vec<_>>(), &knots)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut pieces = vec![];
    let pairs = curves.iter().zip(curves.iter().cycle().skip(1));
    for (i, (a, b)) in pairs.enumerate() {
        let net = a
            .control_points()
            .iter()
            .zip(b.control_points())
            .flat_map(|(&x, &y)| [x, y])
            .collect();
        let surface = NurbsSurface::new(
            (a.degree(), 1),
            (a.knots().to_vec(), vec![0., 0., 1., 1.]),
            (a.control_points().len(), 2),
            net,
            None,
        )?;
        pieces.push(Piece::whole(surface, &format!("strip_{i}"))?);
    }
    for k in [0, n - 1] {
        let edges = rails
            .iter()
            .zip(rails.iter().cycle().skip(1))
            .map(|(a, b)| Span::line(vector(a[k]), vector(b[k])))
            .collect::<Result<Vec<_>, _>>()?;
        pieces.push(Piece::planar(
            vec![edges],
            if k == 0 { "start" } else { "end" },
        )?);
    }
    Ok(sew(&pieces, 1e-6, name)?)
}

// Exponential map from the planar sketch onto a spherical support.
// Radial planes join mapped vertices. Clip the resulting frusta at
// the outer radius so each raised polygon retains a spherical cap.
fn wrapped(f: &SweepFeature, stock: &Brep, key: &str) -> StepResult<Brep> {
    let sphere = stock
        .face_ids()
        .find_map(|i| {
            let face = stock.face(i);
            if let Surface::Sphere(s) = &face.surface
                && face.names.iter().any(|n| n.feature == key)
            {
                Some(s)
            } else {
                None
            }
        })
        .ok_or("wrap needs a named sphere")?;
    let r = sphere.radius;
    let center = sphere.frame.origin;
    let [cx, cy, w] = f.plane.local(array(center));
    if (f.base - w).abs() > 1e-6 {
        return Err("wrap sketch must pass through sphere centre".into());
    }
    let pole = vector(f.plane.world([0., 0.], 1.));
    let Section::Contours(islands) = &f.section else {
        return Err("wrap requires polygon outlines".into());
    };
    let mut tools = Brep::new();
    for island in islands {
        let [outline] = island.as_slice() else {
            return Err("unsupported wrap holes".into());
        };
        let mut rays = vec![];
        for edge in outline {
            let crate::ir::Edge::Line([u, v], _) = *edge else {
                return Err("wrap requires straight edges".into());
            };
            let tangent = vector(f.plane.world([u - cx, v - cy], 0.));
            let angle = tangent.norm() / r;
            if angle >= std::f64::consts::PI {
                return Err("wrap extends past antipode".into());
            }
            rays.push(pole * angle.cos() + tangent.unit_or_zero() * angle.sin());
        }
        let normal = rays
            .iter()
            .fold(Vec3::ZERO, |s, p| s + *p)
            .unit()
            .ok_or("invalid wrapped polygon")?;
        let x = normal
            .cross(rays[0])
            .unit()
            .ok_or("degenerate wrapped edge")?;
        let y = normal.cross(x);
        let mut levels = vec![];
        for distance in [r * 0.9, (r + f.height) * 1.05] {
            let mut points = vec![];
            for p in &rays {
                if p.dot(normal) < 0.92 {
                    return Err("wrap patch too broad".into());
                }
                points.push(Vec2::new(p.dot(x), p.dot(y)) * (distance / p.dot(normal)));
            }
            let profile = Profile::polygon(&points, &vec!["side"; points.len()]).normalized()?;
            levels.push(springrep::loft::Section::new(
                profile,
                Frame::new(center + normal * distance, normal, x)?,
            ));
        }
        tools.append(&springrep::loft::loft(&levels, true, &f.feature)?);
    }
    let outer = springrep::primitive::sphere(&sphere.frame, r + f.height, &f.feature)?;
    combine(&tools, &outer, Boolean::Intersect)
}

mod sculpt;

// A mitred start bevel on a prismatic base can be built before attaching
// later features, even if the final solid no longer has sewable corners.
fn bevel_base(m: &Model, index: usize, radius: f64) -> StepResult<Brep> {
    if m.first.motion != Motion::Linear
        || radius >= m.first.height
        || m.hole.is_some()
        || index + 1 != m.following.len()
    {
        return Err("unsupported base bevel".into());
    }
    for op in &m.following[..index] {
        match op {
            Operation::Sweep(f)
                if f.motion == Motion::Linear
                    && f.plane == m.first.plane
                    && f.base >= m.first.base + radius => {}
            Operation::Finish { feature, .. } if feature != &m.first.feature => {}
            _ => return Err("overlapping base bevel".into()),
        }
    }
    let mut rest = m.clone();
    rest.first.base += radius;
    rest.first.height -= radius;
    // For a union of cap selections, remove only the start rim replaced
    // by the loft. Keep the remote end rims together on the shortened stock.
    if let Some(Operation::EdgeFinish { edges, .. }) = rest.following.last_mut() {
        let count = edges.len();
        for set in edges.iter() {
            let crate::ir::EdgeSet::Faces {
                first,
                second,
                convex: None,
            } = set
            else {
                return Err("expected unfiltered caps".into());
            };
            let [(id, role)] = first.0.as_slice() else {
                return Err("expected one cap per selection".into());
            };
            let base = id == &m.first.feature && role == "start";
            let remote = role == "end"
                && m.sweeps()
                    .any(|s| &s.feature == id && s.base + s.height > m.first.base + 2. * radius);
            if !second.0.is_empty() || !(base || remote) {
                return Err("expected separated caps".into());
            }
        }
        edges.retain(
            |set| matches!(set, crate::ir::EdgeSet::Faces { first, .. } if first.0[0].1 == "end"),
        );
        if edges.len() == count {
            return Err("missing base start".into());
        }
        if edges.is_empty() {
            rest.following.pop();
        }
    } else {
        rest.following.pop();
    }
    let mut profiles = profiles_for(&m.first.section)?;
    if profiles.len() != 1 {
        return Err("bevel requires one island".into());
    }
    let outer = profiles.remove(0);
    let mut inner = springrep::profile::region::Region::of(&outer)?
        .offset(-radius)?
        .profiles()?;
    if inner.len() != 1 {
        return Err("bevel splits profile".into());
    }
    let frame = |w| {
        Frame::new(
            vector(m.first.plane.world([0., 0.], w)),
            vector(m.first.plane.world([0., 0.], 1.)),
            vector(m.first.plane.world([1., 0.], 0.)),
        )
    };
    let band = springrep::loft::loft(
        &[
            springrep::loft::Section::new(inner.remove(0), frame(m.first.base)?),
            springrep::loft::Section::new(outer, frame(m.first.base + radius)?),
        ],
        true,
        &m.first.feature,
    )?;
    combine(&build(&rest)?, &band, Boolean::Add)
}

#[cfg(test)]
mod rail_tests {
    use super::regular_rail;
    #[test]
    fn rounded_tangent_intersections() {
        // Three sides of an octagon of apothem 10, clipped at the ends.
        let mut p = [
            [10., 0., 0.],
            [10., 4.1421356, 0.],
            [4.1421356, 10., 0.],
            [0., 10., 0.],
        ];
        let v = regular_rail(&p).unwrap();
        assert!((v[1][1] - 10. * (2_f64.sqrt() - 1.)).abs() < 1e-12);
        assert_eq!(v[0], p[0]);
        p[2][0] += 0.000001;
        assert!(regular_rail(&p).is_none());
    }
}

#[test]
fn separated_cap_fallback_keeps_both_rims() {
    // Force the fallback even on simple square stock so both setbacks
    // can be measured independently of the general chamfer kernel.
    for selection in [
        "edges(foot.start)+edges(neck.end)",
        "edges(neck.end)+edges(foot.start)",
    ] {
        let source = format!(
            r#"partdown 2 part "Pedestal" {{
            sketch a on xy {{ p=rect(20,20) }}
            foot=extrude(a,5)
            sketch b on xy(5) {{ q=rect(8,8) }}
            neck=extrude(b,8)
            finish=chamfer({selection},1)
        }}"#
        );
        let m = crate::evaluate(&crate::parse(&source).unwrap(), &Default::default()).unwrap();
        let body = bevel_base(&m, m.following.len() - 1, 1.).unwrap();
        assert_eq!(body.solid_ids().count(), 1);
        assert!(springrep::check::check(&body).is_empty());
        // Four and seven straight millimetres plus two unit-height square frusta.
        let expected = 400. * 4. + 64. * 7. + (400. + 360. + 324. + 64. + 48. + 36.) / 3.;
        assert!((measure::volume(&body) - expected).abs() < 1e-6);
    }
}

#[test]
fn finish_start_chamfer_preserves_kernel_error_when_fallback_declines() {
    // A chamfer radius exceeding the half-width and height fails in chamfer_edges
    // and is also rejected by bevel_base; the kernel error must be preserved.
    let source = r#"partdown 2 part "TooDeep" {
        sketch a on xy { p = rect(10, 10) }
        foot = extrude(a, 2)
        finish = chamfer(edges(foot.start, foot.sides), 6)
    }"#;
    let parsed = crate::parse(source).unwrap();
    assert!(matches!(
        parsed.history.last(),
        Some(crate::ast::Statement::Finish { .. })
    ));
    let err = crate::evaluate(&parsed, &Default::default()).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Kernel);
    assert!(
        !err.message().contains("unsupported base bevel")
            && !err.message().contains("overlapping base bevel"),
        "expected original chamfer_edges error, got: {err}"
    );
}

#[cfg(test)]
mod support_cache_tests {
    use super::{SupportCache, inspect};
    use crate::ir::{Boolean, Motion, Operation, Plane, Section, SweepFeature, ThroughHole};
    use springrep::measure;

    fn box_stock() -> SweepFeature {
        SweepFeature {
            feature: "stock".into(),
            sketch: "base".into(),
            profile: "p".into(),
            section: Section::Rectangle {
                width: 20.,
                depth: 10.,
                bore: None,
            },
            plane: Plane::Xy,
            base: 0.,
            height: 6.,
            motion: Motion::Linear,
            op: Boolean::Add,
            support: None,
        }
    }

    fn boss_on_top() -> Operation {
        Operation::Sweep(Box::new(SweepFeature {
            feature: "boss".into(),
            sketch: "top_s".into(),
            profile: "q".into(),
            section: Section::Rectangle {
                width: 6.,
                depth: 6.,
                bore: None,
            },
            plane: Plane::Xy,
            base: 6.,
            height: 4.,
            motion: Motion::Linear,
            op: Boolean::Add,
            support: Some("stock.top".into()),
        }))
    }

    #[test]
    fn reuses_same_prefix_and_invalidates_on_growth() {
        let first = box_stock();
        let mut following = Vec::new();
        let mut cache = SupportCache::default();

        let right = cache
            .plane(&first, &following, "stock.right", None)
            .unwrap();
        let left = cache.plane(&first, &following, "stock.left", None).unwrap();
        let front = cache
            .plane(&first, &following, "stock.front", None)
            .unwrap();
        assert_eq!(cache.builds, 1);
        assert!((right.origin[0] - 10.).abs() < 1e-9);
        assert!((left.origin[0] + 10.).abs() < 1e-9);
        assert!((front.origin[1] + 5.).abs() < 1e-9);

        following.push(boss_on_top());
        let boss_right = cache.plane(&first, &following, "boss.right", None).unwrap();
        let boss_back = cache.plane(&first, &following, "boss.back", None).unwrap();
        assert_eq!(cache.builds, 2);
        assert!((boss_right.origin[0] - 3.).abs() < 1e-9);
        assert!((boss_back.origin[1] - 3.).abs() < 1e-9);

        // inspect() reuses the cached solid when following.len() matches and hole is None.
        let mut model = super::support_model(&first, &following);
        let solid = inspect(&mut model, cache).unwrap();
        assert!((measure::volume(&solid) - (20. * 10. * 6. + 6. * 6. * 4.)).abs() < 1e-6);
        assert!(model.topology.face("boss.top").is_ok());
    }

    #[test]
    fn inspect_bypasses_cache_when_hole_present() {
        let first = box_stock();
        let mut cache = SupportCache::default();
        cache.plane(&first, &[], "stock.right", None).unwrap();
        assert_eq!(cache.builds, 1);

        let mut model = super::support_model(&first, &[]);
        model.hole = Some(ThroughHole {
            name: "bore".into(),
            center: [0., 0.],
            diameter: 4.,
        });
        let solid = inspect(&mut model, cache).unwrap();
        let expected = 20. * 10. * 6. - std::f64::consts::PI * 4. * 6.;
        assert!((measure::volume(&solid) - expected).abs() < 1e-4);
        assert!(model.topology.face("bore.wall").is_ok());
    }

    #[test]
    fn rib_section_defers_topology_and_shares_brep_with_plane() {
        let first = box_stock();
        let mut cache = SupportCache::default();

        // A standalone rib query builds the B-rep without computing topology.
        let _ = cache.rib_section(&first, &[], Plane::Yz, 0., 2., [[0., 0.], [2., 2.]]);
        assert_eq!(cache.builds, 1);
        assert_eq!(cache.topo_builds, 0);

        // A subsequent plane query at the same prefix reuses the cached B-rep
        // and computes topology lazily once.
        let right = cache.plane(&first, &[], "stock.right", None).unwrap();
        assert_eq!(cache.builds, 1);
        assert_eq!(cache.topo_builds, 1);
        assert!((right.origin[0] - 10.).abs() < 1e-9);
    }

    #[test]
    fn inspect_bypasses_stale_cache_when_following_grows() {
        let first = box_stock();
        let mut cache = SupportCache::default();
        cache.plane(&first, &[], "stock.right", None).unwrap();
        assert_eq!(cache.builds, 1);

        let following = vec![boss_on_top()];
        let mut model = super::support_model(&first, &following);
        let solid = inspect(&mut model, cache).unwrap();
        assert!((measure::volume(&solid) - (20. * 10. * 6. + 6. * 6. * 4.)).abs() < 1e-6);
        assert!(model.topology.face("boss.top").is_ok());
    }
}
