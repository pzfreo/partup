//! Edge-finish fallback strategies (re-seaming, meridian retries, and base bevels).
use super::*;

/// Outcome of an edge-finish fallback strategy.
///
/// Distinguishes a pattern that does not match the current solid (`NotApplicable`,
/// so the chain tries the next strategy) from a matched pattern rejected on
/// geometric domain grounds (`Rejected`, which stops the chain and surfaces the
/// specific diagnostic instead of discarding it).
pub(super) enum Fallback {
    NotApplicable,
    Applied(Box<Brep>),
    Rejected(StepError),
}

impl Fallback {
    pub(super) fn applied(body: Brep) -> Self {
        Self::Applied(Box::new(body))
    }

    pub(super) fn from_result(result: StepResult<Brep>) -> Self {
        match result {
            Ok(body) => Self::applied(body),
            Err(err) => Self::Rejected(err),
        }
    }

    pub(super) fn or_else(self, next: impl FnOnce() -> Self) -> Self {
        match self {
            Self::NotApplicable => next(),
            other => other,
        }
    }

    pub(super) fn finish(self, primary: impl Into<StepError>) -> StepResult<Brep> {
        match self {
            Self::Applied(body) => Ok(*body),
            Self::Rejected(err) => Err(err),
            Self::NotApplicable => Err(primary.into()),
        }
    }
}

pub(super) fn circle_section(s: &Section) -> Option<([f64; 2], f64)> {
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
pub(super) fn retry_meridians(m: &Model) -> Fallback {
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
            let mut ignored_warnings = Vec::new();
            for set in edges {
                for id in select::resolve_with_warnings(&solid, name, set, &mut ignored_warnings)? {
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
pub(super) fn reseamed_drill(
    m: &Model,
    op_index: usize,
    named: &BTreeMap<String, Brep>,
    prev_solid: Option<&Brep>,
    edges: &[crate::ir::EdgeSet<[f64; 3]>],
    radius: f64,
    name: &str,
) -> Fallback {
    if !edges
        .iter()
        .all(|e| matches!(e, crate::ir::EdgeSet::Near(_)))
    {
        return Fallback::NotApplicable;
    }
    let tube_args = |tool: &SweepFeature| -> Option<([f64; 3], [f64; 3], f64)> {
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
            return None;
        };
        let [a, b] = points.as_slice() else {
            return None;
        };
        Some((*a, *b, *diameter))
    };
    let prior = &m.following[..op_index];
    enum DrillStock<'a> {
        Borrowed(&'a Brep),
        Prefix(usize),
    }
    let (a, b, diameter, drill_name, stock_src) = match prior {
        [
            ..,
            Operation::Sweep(tool),
            Operation::Combine {
                op: Boolean::Cut,
                left,
                right,
                ..
            },
        ] if right == &tool.feature && left != right => {
            let Some((a, b, diameter)) = tube_args(tool) else {
                return Fallback::NotApplicable;
            };
            let Some(stock) = named.get(left) else {
                return Fallback::NotApplicable;
            };
            (a, b, diameter, right.as_str(), DrillStock::Borrowed(stock))
        }
        [.., Operation::Sweep(tool)] if tool.op == Boolean::Cut => {
            let Some((a, b, diameter)) = tube_args(tool) else {
                return Fallback::NotApplicable;
            };
            let stock_src = match prev_solid {
                Some(s) => DrillStock::Borrowed(s),
                None => DrillStock::Prefix(op_index - 1),
            };
            (a, b, diameter, tool.feature.as_str(), stock_src)
        }
        [
            ..,
            Operation::CutTool {
                name: tool_name,
                tool: sub,
                pose: None,
                op: Boolean::Cut,
            },
        ] if sub.following.is_empty() && sub.hole.is_none() => {
            let Some((a, b, diameter)) = tube_args(&sub.first) else {
                return Fallback::NotApplicable;
            };
            let stock_src = match prev_solid {
                Some(s) => DrillStock::Borrowed(s),
                None => DrillStock::Prefix(op_index - 1),
            };
            (a, b, diameter, tool_name.as_str(), stock_src)
        }
        _ => return Fallback::NotApplicable,
    };
    let attempt = || -> StepResult<Brep> {
        let delta = vector(b) - vector(a);
        let z = delta.unit().ok_or("short drill")?;
        let frame = Frame::new(vector(a), z, z.any_perpendicular().cross(z))?;
        let cutter = extrude(
            &Profile::circle(Vec2::ZERO, diameter),
            &frame,
            delta.norm(),
            drill_name,
        )?;
        let rebuilt;
        let stock = match stock_src {
            DrillStock::Borrowed(s) => s,
            DrillStock::Prefix(len) => {
                let mut prefix = m.clone();
                prefix.following.truncate(len);
                rebuilt = build(&prefix)?;
                &rebuilt
            }
        };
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
    if let Motion::Imported(sub) = &s.motion
        && sub.following.is_empty()
        && sub.hole.is_none()
    {
        return cylinder_spec(&sub.first).map(|mut spec| {
            spec.feature = &s.feature;
            spec
        });
    }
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
pub(super) fn reseamed_cylinder_union(
    m: &Model,
    op_index: usize,
    named: &BTreeMap<String, Brep>,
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
                    let mut ignored_warnings = Vec::new();
                    for set in edges {
                        for id in
                            select::resolve_with_warnings(&body, name, set, &mut ignored_warnings)?
                        {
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
pub(super) fn reseamed_fillet(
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
    let mut ignored_warnings = Vec::new();
    for set in edges {
        for id in select::resolve_with_warnings(body, name, set, &mut ignored_warnings)? {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
    }
    Ok(springrep::blend::fillet_edges(body, &ids, radius, name)?)
}

// A mitred start bevel on a prismatic base can be built before attaching
// later features, even if the final solid no longer has sewable corners.
pub(super) fn bevel_base(m: &Model, index: usize, radius: f64) -> StepResult<Brep> {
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
    let finish_name = m.following[index].feature_name().to_owned();
    let mut band = springrep::loft::loft(
        &[
            springrep::loft::Section::new(inner.remove(0), frame(m.first.base)?),
            springrep::loft::Section::new(outer, frame(m.first.base + radius)?),
        ],
        true,
        &m.first.feature,
    )?;
    if !finish_name.is_empty() {
        band.rename_faces(|n| {
            if n.feature == m.first.feature && !matches!(n.face.as_str(), "start" | "end") {
                vec![
                    n.clone(),
                    springrep::topo::FaceName::new(&finish_name, "side"),
                ]
            } else {
                vec![n.clone()]
            }
        });
    }
    combine(&build(&rest)?, &band, Boolean::Add)
}

fn curve_kind_tag(c: &springrep::geom::Curve) -> u8 {
    use springrep::geom::Curve;
    match c {
        Curve::Line(_) => 0,
        Curve::Circle(_) => 1,
        Curve::Ellipse(_) => 2,
        Curve::BSpline(_) => 3,
        Curve::Nurbs(_) => 4,
        Curve::Intersection(_) => 5,
    }
}

fn valid_blend_result(before: &Brep, after: &Brep) -> bool {
    if after.solid_ids().count() != before.solid_ids().count() || !each_solid_valid(after) {
        return false;
    }
    let v_after = measure::volume(after);
    if !v_after.is_finite() || v_after <= 0.0 {
        return false;
    }
    after.face_count() != before.face_count() || (v_after - measure::volume(before)).abs() > 1e-9
}

fn is_interior_rolling_failure(err: &springrep::Error) -> bool {
    matches!(
        err,
        springrep::Error::Unsupported(msg)
            if msg.contains("sections do not fit within the tolerance")
                || msg.contains("ball's centre does not settle")
                || msg.contains("where a side changes face without an edge between them")
                || msg.contains("whose contact changes face inside a segment")
    )
}

fn is_result_check_failure(err: &springrep::Error) -> bool {
    matches!(
        err,
        springrep::Error::Unsupported(msg) if msg.contains("whose result does not check")
    )
}

/// Unit tangent vector(s) leaving `vid` along `eid`.
/// A self-loop (`start == end == vid`) returns both outgoing directions.
fn edge_leaving_tangents(
    solid: &Brep,
    eid: springrep::topo::EdgeId,
    vid: springrep::topo::VertexId,
) -> Option<Vec<Vec3>> {
    let e = solid.edge(eid);
    let curve = e.curve.as_ref()?;
    let (t0, t1) = e.range;
    let mut out = Vec::with_capacity(2);
    if e.start == vid {
        out.push(curve.d1(t0).1.unit()?);
    }
    if e.end == vid {
        out.push((-curve.d1(t1).1).unit()?);
    }
    (!out.is_empty()).then_some(out)
}

/// Inspect `selected` on `solid` returning `(is_closed_cycles, has_tangent_branch)`:
/// - `is_closed_cycles`: true iff every vertex incident to `selected` has degree 2
///   within `selected` (self-loops `start == end` contribute degree 2, so every
///   connected component is a closed 2-regular cycle with no open endpoints or
///   3+-way selected branch vertices).
/// - `has_tangent_branch`: true iff any vertex of `selected` (on closed or open
///   edge sets alike) touches an unselected non-degenerate, non-seam edge within
///   30° of tangent (or with an unevaluable tangent) — the cases where
///   `chain_angle(0.0)` can change the edge set relative to default chaining.
fn edge_set_closed_cycle_status(
    solid: &Brep,
    selected: &[springrep::topo::EdgeId],
) -> (bool, bool) {
    let mut deg: BTreeMap<springrep::topo::VertexId, usize> = BTreeMap::new();
    let unique: BTreeSet<springrep::topo::EdgeId> = selected.iter().copied().collect();
    for &eid in &unique {
        let e = solid.edge(eid);
        if e.start == e.end {
            *deg.entry(e.start).or_default() += 2;
        } else {
            *deg.entry(e.start).or_default() += 1;
            *deg.entry(e.end).or_default() += 1;
        }
    }
    let is_closed_cycles = !deg.is_empty() && deg.values().all(|&d| d == 2);
    if deg.is_empty() {
        return (false, false);
    }
    // Conservative 30° cutoff (much wider than springrep's default tangent chaining angle).
    let cos_cutoff = 30.0_f64.to_radians().cos();
    let mut sel_at_vertex: BTreeMap<springrep::topo::VertexId, Vec<springrep::topo::EdgeId>> =
        BTreeMap::new();
    for &eid in &unique {
        let e = solid.edge(eid);
        sel_at_vertex.entry(e.start).or_default().push(eid);
        if e.end != e.start {
            sel_at_vertex.entry(e.end).or_default().push(eid);
        }
    }
    let mut has_tangent_branch = false;
    'edges: for other_eid in solid.edge_ids() {
        if unique.contains(&other_eid) {
            continue;
        }
        let oe = solid.edge(other_eid);
        if oe.is_degenerate() {
            continue;
        }
        let touches_start = deg.contains_key(&oe.start);
        let touches_end = oe.end != oe.start && deg.contains_key(&oe.end);
        if !touches_start && !touches_end {
            continue;
        }
        // Internal periodic face seams (both uses on the same face) are never chained.
        let uses = solid.edge_uses(other_eid);
        if uses.len() == 2 && solid.coedge_face(uses[0]) == solid.coedge_face(uses[1]) {
            continue;
        }
        for (touched, vid) in [(touches_start, oe.start), (touches_end, oe.end)] {
            if !touched {
                continue;
            }
            let Some(other_tans) = edge_leaving_tangents(solid, other_eid, vid) else {
                has_tangent_branch = true;
                break 'edges;
            };
            for &sel_eid in &sel_at_vertex[&vid] {
                let Some(sel_tans) = edge_leaving_tangents(solid, sel_eid, vid) else {
                    has_tangent_branch = true;
                    break 'edges;
                };
                for &ts in &sel_tans {
                    for &to in &other_tans {
                        if ts.dot(to).abs() >= cos_cutoff {
                            has_tangent_branch = true;
                            break 'edges;
                        }
                    }
                }
            }
        }
    }
    (is_closed_cycles, has_tangent_branch)
}

/// Try alternative exact-geometry `springrep::blend` options when default
/// `fillet_edges` / `chamfer_edges` fails on complex pocket/bore rims or
/// tangent-terminating imported STEP edges (#208).
///
/// Never overrides `springrep::Error::InvalidInput` (domain-invalid radii or
/// overlapping simultaneous blends, #253), skips redundant end-termination /
/// chaining retries on isolated closed cycles or interior rolling-ball failures
/// (#268), and preserves `RimOther::Extend` on closed cycles when the failure
/// is not an interior rolling-ball or check failure.
pub(super) fn blend_options_fallback(
    solid: &Brep,
    selected: &[springrep::topo::EdgeId],
    radius: f64,
    name: &str,
    fillet: bool,
    stop_at_ends: bool,
    primary_err: &springrep::Error,
) -> Fallback {
    use springrep::blend::{
        ChamferOptions, ChamferSize, Corner, Edges, FilletEnd, FilletOptions, OntoSame, Radius,
        RimOther, chamfer_with, fillet_with,
    };
    if matches!(primary_err, springrep::Error::InvalidInput(_))
        || selected.is_empty()
        || solid.solid_ids().next().is_none()
    {
        return Fallback::NotApplicable;
    }
    let (is_closed_cycles, has_tangent_branch) = edge_set_closed_cycle_status(solid, selected);
    if fillet {
        if stop_at_ends {
            // Primary call already used `chain_angle(0.0)` and `stop_at_ends`
            // forbids end-termination / rim-extension options.
            return Fallback::NotApplicable;
        }
        if is_interior_rolling_failure(primary_err) {
            // End-termination and rim-extension options cannot fix interior
            // rolling-ball failures. Only `chain_angle(0.0)` can change the edge
            // set, and only if `selected` has an open endpoint or a near-tangent
            // unselected branch.
            if !has_tangent_branch && is_closed_cycles {
                return Fallback::NotApplicable;
            }
            if !has_tangent_branch {
                let mut deg: BTreeMap<springrep::topo::VertexId, usize> = BTreeMap::new();
                let unique: BTreeSet<springrep::topo::EdgeId> = selected.iter().copied().collect();
                for eid in unique {
                    let e = solid.edge(eid);
                    if e.start == e.end {
                        continue;
                    }
                    *deg.entry(e.start).or_default() += 1;
                    *deg.entry(e.end).or_default() += 1;
                }
                if !deg.values().any(|&d| d == 1) {
                    return Fallback::NotApplicable;
                }
            }
            let opts = FilletOptions::default().chain_angle(0.0);
            if let Ok(out) = fillet_with(
                solid,
                Edges::Ids(selected),
                Radius::Constant(radius),
                &opts,
                name,
            ) && valid_blend_result(solid, &out)
            {
                return Fallback::applied(out);
            }
            return Fallback::NotApplicable;
        }
        let mut candidates = Vec::new();
        if is_closed_cycles {
            // Closed 2-regular loops have no chain endpoints for `onto_same` or
            // `end`, but `RimOther::Extend` can still recover a closed rim whose
            // contact reaches an unnamed opposite-convexity rim (skipped on
            // result-check failures where `Extend` would repeat the same blend).
            if !is_result_check_failure(primary_err) {
                candidates.push(FilletOptions::default().rim_other(RimOther::Extend));
            }
            if has_tangent_branch {
                candidates.push(FilletOptions::default().chain_angle(0.0));
            }
        } else {
            candidates.push(FilletOptions::default().onto_same(OntoSame::Roll));
            candidates.push(FilletOptions::default().end(FilletEnd::Blend));
            candidates.push(
                FilletOptions::default()
                    .onto_same(OntoSame::Roll)
                    .end(FilletEnd::Blend),
            );
            candidates.push(FilletOptions::default().rim_other(RimOther::Extend));
            candidates.push(FilletOptions::default().chain_angle(0.0));
            candidates.push(
                FilletOptions::default()
                    .chain_angle(0.0)
                    .end(FilletEnd::Blend),
            );
            candidates.push(
                FilletOptions::default()
                    .chain_angle(0.0)
                    .onto_same(OntoSame::Roll),
            );
        }
        for opts in &candidates {
            if let Ok(out) = fillet_with(
                solid,
                Edges::Ids(selected),
                Radius::Constant(radius),
                opts,
                name,
            ) && valid_blend_result(solid, &out)
            {
                return Fallback::applied(out);
            }
        }
    } else {
        let candidates = if is_closed_cycles {
            if !stop_at_ends && has_tangent_branch {
                vec![ChamferOptions::default().chain_angle(0.0)]
            } else {
                Vec::new()
            }
        } else {
            let mut c = vec![
                ChamferOptions::default().chain_angle(0.0),
                ChamferOptions::default()
                    .chain_angle(0.0)
                    .corner(Corner::Flat),
                ChamferOptions::default()
                    .chain_angle(0.0)
                    .corner(Corner::Point),
            ];
            if !stop_at_ends {
                c.push(ChamferOptions::default().corner(Corner::Flat));
                c.push(ChamferOptions::default().corner(Corner::Point));
            }
            c
        };
        for opts in &candidates {
            if let Ok(out) = chamfer_with(
                solid,
                Edges::Ids(selected),
                ChamferSize::Distance(radius),
                opts,
                name,
            ) && valid_blend_result(solid, &out)
            {
                return Fallback::applied(out);
            }
        }
    }
    Fallback::NotApplicable
}

fn fresh_seq_prefix(solid: &Brep) -> String {
    let mut nonce = 0usize;
    loop {
        let prefix = if nonce == 0 {
            "__partup_seq_".to_string()
        } else {
            format!("__partup_seq_{nonce}_")
        };
        let collides = solid.face_ids().any(|f| {
            solid
                .face(f)
                .names
                .iter()
                .any(|n| n.feature.starts_with(&prefix))
        });
        if !collides {
            return prefix;
        }
        nonce += 1;
    }
}

fn face_boundary_entities(
    brep: &Brep,
    face_id: springrep::topo::FaceId,
    edges: &mut BTreeSet<springrep::topo::EdgeId>,
    verts: &mut BTreeSet<springrep::topo::VertexId>,
) {
    for &lp in &brep.face(face_id).loops {
        for &co in &brep.lp(lp).coedges {
            let eid = brep.coedge(co).edge;
            edges.insert(eid);
            let e = brep.edge(eid);
            verts.insert(e.start);
            verts.insert(e.end);
        }
    }
}

/// Partition `selected` into vertex-connected edge components and apply each
/// component sequentially when a combined multi-rim blend fails (#208).
///
/// Guarantees equivalence with a simultaneous blend (#253):
/// - Never overrides `springrep::Error::InvalidInput`.
/// - Every later component's edges must sit strictly between original (non-blend) faces.
/// - Every component's newly created blend faces must be topologically disjoint (zero
///   shared edges or vertices) from all earlier components' blend faces, and earlier
///   components' blend face count and total area must remain unchanged.
pub(super) fn sequential_component_finish(
    solid: &Brep,
    selected: &[springrep::topo::EdgeId],
    radius: f64,
    name: &str,
    fillet: bool,
    stop_at_ends: bool,
    primary_err: &springrep::Error,
) -> Fallback {
    if matches!(primary_err, springrep::Error::InvalidInput(_))
        || (fillet && is_interior_rolling_failure(primary_err))
        || selected.len() < 2
        || solid.solid_ids().next().is_none()
    {
        return Fallback::NotApplicable;
    }
    // Group selected edges into vertex-connected components.
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); selected.len()];
    let mut by_vertex: BTreeMap<springrep::topo::VertexId, Vec<usize>> = BTreeMap::new();
    for (i, &eid) in selected.iter().enumerate() {
        let e = solid.edge(eid);
        by_vertex.entry(e.start).or_default().push(i);
        if e.end != e.start {
            by_vertex.entry(e.end).or_default().push(i);
        }
    }
    for group in by_vertex.values() {
        for &a in group {
            for &b in group {
                if a != b {
                    adj[a].push(b);
                }
            }
        }
    }
    let mut visited = vec![false; selected.len()];
    let mut components: Vec<Vec<springrep::topo::EdgeId>> = Vec::new();
    for start in 0..selected.len() {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut stack = vec![start];
        let mut comp = Vec::new();
        while let Some(u) = stack.pop() {
            comp.push(selected[u]);
            for &v in &adj[u] {
                if !visited[v] {
                    visited[v] = true;
                    stack.push(v);
                }
            }
        }
        components.push(comp);
    }
    if components.len() < 2 {
        return Fallback::NotApplicable;
    }

    // Record two interior witness points (0.25 and 0.75 of parameter range) per edge
    // before modifying `solid` so split edges are detected and fail closed cleanly.
    let mut witnesses: Vec<Vec<(Vec3, Vec3, u8)>> = Vec::with_capacity(components.len());
    for comp in &components {
        let mut pts = Vec::with_capacity(comp.len());
        for &eid in comp {
            let e = solid.edge(eid);
            let Some(curve) = &e.curve else {
                return Fallback::NotApplicable;
            };
            let (t0, t1) = e.range;
            let p1 = curve.eval(t0 + (t1 - t0) * 0.25);
            let p2 = curve.eval(t0 + (t1 - t0) * 0.75);
            pts.push((p1, p2, curve_kind_tag(curve)));
        }
        witnesses.push(pts);
    }

    let prefix = fresh_seq_prefix(solid);

    let apply_one = |body: &Brep, edges: &[springrep::topo::EdgeId], tag: &str| -> Option<Brep> {
        use springrep::blend::{
            ChamferOptions, ChamferSize, Edges, FilletOptions, Radius, chamfer_with, fillet_with,
        };
        if stop_at_ends {
            let primary = if fillet {
                let opts = FilletOptions::default().chain_angle(0.0);
                fillet_with(
                    body,
                    Edges::Ids(edges),
                    Radius::Constant(radius),
                    &opts,
                    tag,
                )
            } else {
                let opts = ChamferOptions::default().chain_angle(0.0);
                chamfer_with(
                    body,
                    Edges::Ids(edges),
                    ChamferSize::Distance(radius),
                    &opts,
                    tag,
                )
            };
            return match primary {
                Ok(out) if valid_blend_result(body, &out) => Some(out),
                Ok(_) if fillet => None,
                Ok(_) => {
                    let err = springrep::Error::Unsupported("invalid blend result".into());
                    match blend_options_fallback(body, edges, radius, tag, false, true, &err) {
                        Fallback::Applied(out) => Some(*out),
                        _ => None,
                    }
                }
                Err(_) if fillet => None,
                Err(e) => match blend_options_fallback(body, edges, radius, tag, false, true, &e) {
                    Fallback::Applied(out) => Some(*out),
                    _ => None,
                },
            };
        }
        let primary = if fillet {
            springrep::blend::fillet_edges(body, edges, radius, tag)
        } else {
            springrep::blend::chamfer_edges(body, edges, radius, tag)
        };
        match primary {
            Ok(out) if valid_blend_result(body, &out) => Some(out),
            Ok(_) => {
                let err = springrep::Error::Unsupported("invalid blend result".into());
                match blend_options_fallback(body, edges, radius, tag, fillet, false, &err) {
                    Fallback::Applied(out) => Some(*out),
                    _ => None,
                }
            }
            Err(e) => match blend_options_fallback(body, edges, radius, tag, fillet, false, &e) {
                Fallback::Applied(out) => Some(*out),
                _ => None,
            },
        }
    };

    let relocate =
        |body: &Brep, pts: &[(Vec3, Vec3, u8)]| -> Option<Vec<springrep::topo::EdgeId>> {
            let mut out = Vec::with_capacity(pts.len());
            let mut seen = BTreeSet::new();
            let tol = springrep::tol::LINEAR * 10.0;
            for &(p1, p2, tag) in pts {
                let mut found = None;
                for eid in body.edge_ids() {
                    let e = body.edge(eid);
                    if e.is_degenerate() {
                        continue;
                    }
                    let uses = body.edge_uses(eid);
                    if uses.len() != 2 {
                        continue;
                    }
                    let f0 = body.coedge_face(uses[0]);
                    let f1 = body.coedge_face(uses[1]);
                    if f0 == f1 {
                        continue;
                    }
                    // Never roll a subsequent component onto a blend face from an earlier component.
                    if body
                        .face(f0)
                        .names
                        .iter()
                        .any(|n| n.feature.starts_with(&prefix))
                        || body
                            .face(f1)
                            .names
                            .iter()
                            .any(|n| n.feature.starts_with(&prefix))
                    {
                        continue;
                    }
                    let Some(curve) = &e.curve else {
                        continue;
                    };
                    if curve_kind_tag(curve) != tag {
                        continue;
                    }
                    let (t0, t1) = e.range;
                    let (lo, hi) = (t0.min(t1), t0.max(t1));
                    let u1 = curve.project(p1, lo, hi);
                    let u2 = curve.project(p2, lo, hi);
                    if curve.eval(u1).dist(p1) <= tol && curve.eval(u2).dist(p2) <= tol {
                        if found.is_some() {
                            return None;
                        }
                        found = Some(eid);
                    }
                }
                let eid = found?;
                if !seen.insert(eid) {
                    return None;
                }
                out.push(eid);
            }
            (!out.is_empty()).then_some(out)
        };

    let mut cur = solid.clone();
    for (ci, comp) in components.iter().enumerate() {
        let edges = if ci == 0 {
            comp.clone()
        } else {
            let Some(relocated) = relocate(&cur, &witnesses[ci]) else {
                return Fallback::NotApplicable;
            };
            relocated
        };
        let prev_blend_faces: Vec<springrep::topo::FaceId> = cur
            .face_ids()
            .filter(|&fid| {
                cur.face(fid)
                    .names
                    .iter()
                    .any(|n| n.feature.starts_with(&prefix))
            })
            .collect();
        let prev_blend_count = prev_blend_faces.len();
        let prev_blend_area: f64 = prev_blend_faces
            .iter()
            .map(|&fid| measure::face_area(&cur, fid))
            .sum();

        let tag = format!("{prefix}{ci}");
        let Some(next) = apply_one(&cur, &edges, &tag) else {
            return Fallback::NotApplicable;
        };

        let mut new_blend_faces = Vec::new();
        let mut kept_prev_blend_faces = Vec::new();
        for fid in next.face_ids() {
            let names = &next.face(fid).names;
            let is_new = names.iter().any(|n| n.feature == tag);
            let is_prev = names
                .iter()
                .any(|n| n.feature != tag && n.feature.starts_with(&prefix));
            if is_new && is_prev {
                return Fallback::NotApplicable;
            }
            if is_new {
                new_blend_faces.push(fid);
            } else if is_prev {
                kept_prev_blend_faces.push(fid);
            }
        }
        if new_blend_faces.is_empty() {
            return Fallback::NotApplicable;
        }
        if ci > 0 {
            // Earlier components' blend faces must survive with identical count and total area.
            if kept_prev_blend_faces.len() != prev_blend_count {
                return Fallback::NotApplicable;
            }
            let kept_area: f64 = kept_prev_blend_faces
                .iter()
                .map(|&fid| measure::face_area(&next, fid))
                .sum();
            if !prev_blend_area.is_finite()
                || !kept_area.is_finite()
                || (kept_area - prev_blend_area).abs() > 1e-5 * prev_blend_area.max(1.0)
            {
                return Fallback::NotApplicable;
            }
            // Newly added blend faces must be strictly disjoint (no shared edges or vertices)
            // from all earlier components' blend faces so sequential order equals simultaneous.
            let mut prev_edges = BTreeSet::new();
            let mut prev_verts = BTreeSet::new();
            for &fid in &kept_prev_blend_faces {
                face_boundary_entities(&next, fid, &mut prev_edges, &mut prev_verts);
            }
            let mut new_edges = BTreeSet::new();
            let mut new_verts = BTreeSet::new();
            for &fid in &new_blend_faces {
                face_boundary_entities(&next, fid, &mut new_edges, &mut new_verts);
            }
            if !prev_edges.is_disjoint(&new_edges) || !prev_verts.is_disjoint(&new_verts) {
                return Fallback::NotApplicable;
            }
        }
        cur = next;
    }

    cur.rename_faces(|n| {
        if n.feature.starts_with(&prefix) {
            vec![springrep::topo::FaceName::new(name, &n.face)]
        } else {
            vec![n.clone()]
        }
    });
    if cur.solid_ids().count() == solid.solid_ids().count() && each_solid_valid(&cur) {
        Fallback::applied(cur)
    } else {
        Fallback::NotApplicable
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn simultaneous_overlapping_fillet_and_chamfer_are_rejected() {
        // Issue #253: Two simultaneous right-angle fillets with radius > half the shared
        // width (2 * 2.1 = 4.2 > 4.0) cannot preserve tangency on the shared 4 mm side
        // and must be rejected rather than rolled sequentially over one another.
        let source = r#"partdown 2
part "Overlap" {
  sketch base on xy { outline = rect(4, 6) }
  body = extrude(base, 5)
  rounded = fillet(edges(near: [2, 3, 2]) + edges(near: [-2, 3, 2]), 2.1)
}"#;
        let parsed = crate::parse(source).unwrap();
        let err = crate::compile(&parsed, &Default::default()).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Kernel);

        // Even if an `Unsupported` error were passed directly to `sequential_component_finish`,
        // the topological non-interference check must reject overlapping blend components
        // (and even tangent-kissing r = 2.0 blends that consume the shared face / touch each other).
        let stock_src = r#"partdown 2
part "Stock4x6" {
  sketch base on xy { outline = rect(4, 6) }
  body = extrude(base, 5)
}"#;
        let stock_m =
            crate::evaluate(&crate::parse(stock_src).unwrap(), &Default::default()).unwrap();
        let stock = sweep(&stock_m.first, None, None).unwrap();
        let mut selected = Vec::new();
        for p in [[2., 3., 2.], [-2., 3., 2.]] {
            selected
                .extend(select::resolve(&stock, "rounded", &crate::ir::EdgeSet::Near(p)).unwrap());
        }
        assert_eq!(selected.len(), 2);
        let synthetic_unsupported = springrep::Error::Unsupported("synthetic".into());
        for bad_r in [2.0, 2.1] {
            assert!(
                matches!(
                    sequential_component_finish(
                        &stock,
                        &selected,
                        bad_r,
                        "rounded",
                        true,
                        false,
                        &synthetic_unsupported
                    ),
                    Fallback::NotApplicable
                ),
                "expected sequential_component_finish to refuse overlapping/touching r={bad_r}"
            );
        }
        // Truly disjoint components (r = 1.0 on 4 mm width, leaving a 2 mm strip between fillets)
        // pass the non-interference check cleanly and carry the requested feature name.
        let Fallback::Applied(disjoint) = sequential_component_finish(
            &stock,
            &selected,
            1.0,
            "rounded",
            true,
            false,
            &synthetic_unsupported,
        ) else {
            panic!("expected disjoint sequential components at r=1.0 to succeed");
        };
        let expected_r1 = (4.0 * 6.0 - 2.0 * (1.0 - std::f64::consts::FRAC_PI_4)) * 5.0;
        assert!((measure::volume(&disjoint) - expected_r1).abs() < 1e-4);
        assert!(disjoint.face_ids().all(|f| {
            !disjoint
                .face(f)
                .names
                .iter()
                .any(|n| n.feature.starts_with("__partup_seq_"))
        }));

        // Direct chamfer overlap at r = 2.0 / 2.1 under synthetic Unsupported is also rejected.
        for bad_r in [2.0, 2.1] {
            assert!(
                matches!(
                    sequential_component_finish(
                        &stock,
                        &selected,
                        bad_r,
                        "beveled",
                        false,
                        false,
                        &synthetic_unsupported
                    ),
                    Fallback::NotApplicable
                ),
                "expected sequential chamfer fallback to refuse overlapping r={bad_r}"
            );
        }

        // `stop_at_ends == true` succeeds for disjoint fillet & chamfer components.
        for is_fillet in [true, false] {
            assert!(matches!(
                sequential_component_finish(
                    &stock,
                    &selected,
                    1.0,
                    "stopped",
                    is_fillet,
                    true,
                    &synthetic_unsupported
                ),
                Fallback::Applied(_)
            ));
        }

        // `blend_options_fallback` never overrides `Error::InvalidInput` (fillet or chamfer).
        let invalid = springrep::Error::InvalidInput("ball does not fit".into());
        for is_fillet in [true, false] {
            assert!(matches!(
                blend_options_fallback(&stock, &selected, 1.0, "inv", is_fillet, false, &invalid),
                Fallback::NotApplicable
            ));
        }

        // Opposing-cap simultaneous overlap via `Operation::Finish` (2 * 2.6 = 5.2 > height 5.0).
        let opp_caps = r#"partdown 2
part "OpposingCaps" {
  sketch base on xy { outline = rect(20, 20) }
  body = extrude(base, 5)
  rounded = fillet(edges(body.top, body.sides) + edges(body.bottom, body.sides), 2.6)
}"#;
        assert!(crate::compile(&crate::parse(opp_caps).unwrap(), &Default::default()).is_err());

        // Section-fit fast bailout on closed loops (single-edge circle rim & multi-edge square rim).
        let cyl_src = r#"partdown 2
part "CylRim" {
  sketch base on xy { c = circle(d: 20) }
  body = extrude(base, 10)
}"#;
        let cyl_m = crate::evaluate(&crate::parse(cyl_src).unwrap(), &Default::default()).unwrap();
        let cyl = sweep(&cyl_m.first, None, None).unwrap();
        let rim = select::resolve(&cyl, "r", &crate::ir::EdgeSet::Near([10., 0., 10.])).unwrap();
        assert_eq!(rim.len(), 1);
        assert_eq!(cyl.edge(rim[0]).start, cyl.edge(rim[0]).end);
        let section_fit_err = springrep::Error::Unsupported(
            "a rolling-ball fillet whose sections do not fit within the tolerance".into(),
        );
        // Must bail out immediately without retrying `chain_angle(0.0)` on a valid closed rim.
        assert!(matches!(
            blend_options_fallback(&cyl, &rim, 1.0, "r", true, false, &section_fit_err),
            Fallback::NotApplicable
        ));
        // Multi-edge closed loop (all 4 top edges of box) also bails out immediately.
        let mut top_loop = Vec::new();
        for p in [[0., 3., 5.], [0., -3., 5.], [2., 0., 5.], [-2., 0., 5.]] {
            top_loop.extend(select::resolve(&stock, "r", &crate::ir::EdgeSet::Near(p)).unwrap());
        }
        assert_eq!(top_loop.len(), 4);
        assert!(matches!(
            blend_options_fallback(&stock, &top_loop, 1.0, "r", true, false, &section_fit_err),
            Fallback::NotApplicable
        ));
        // Single open edge still permits the single `chain_angle(0.0)` retry.
        let open_edge =
            select::resolve(&stock, "r", &crate::ir::EdgeSet::Near([2., 3., 2.])).unwrap();
        assert!(matches!(
            blend_options_fallback(&stock, &open_edge, 1.0, "r", true, false, &section_fit_err),
            Fallback::Applied(_)
        ));

        // Simultaneous overlapping chamfers exceeding half-width must also be rejected.
        let chamfer_over = r#"partdown 2
part "OverlapChamfer" {
  sketch base on xy { outline = rect(4, 6) }
  body = extrude(base, 5)
  beveled = chamfer(edges(near: [2, 3, 2]) + edges(near: [-2, 3, 2]), 2.1)
}"#;
        assert!(crate::compile(&crate::parse(chamfer_over).unwrap(), &Default::default()).is_err());

        // Strictly below half-width (2 * 1.9 = 3.8 < 4.0) succeeds with exact analytical volume.
        let valid = r#"partdown 2
part "ValidPair" {
  sketch base on xy { outline = rect(4, 6) }
  body = extrude(base, 5)
  rounded = fillet(edges(near: [2, 3, 2]) + edges(near: [-2, 3, 2]), 1.9)
}"#;
        let compiled = crate::compile(&crate::parse(valid).unwrap(), &Default::default()).unwrap();
        let r = 1.9_f64;
        let expected_vol = (4.0 * 6.0 - 2.0 * r * r * (1.0 - std::f64::consts::FRAC_PI_4)) * 5.0;
        assert!((compiled.model().measurements().volume - expected_vol).abs() < 1e-4);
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

    #[test]
    fn closed_cycle_fallback_skips_redundant_retries() {
        // Single-edge closed circular rim on a cylinder: 2-regular cycle with only
        // an internal cylinder seam at its vertex -> no open ends, no tangent branch.
        let cyl_src = r#"partdown 2
part "CylRim" {
  sketch base on xy { c = circle(d: 20) }
  body = extrude(base, 10)
}"#;
        let cyl_m = crate::evaluate(&crate::parse(cyl_src).unwrap(), &Default::default()).unwrap();
        let cyl = sweep(&cyl_m.first, None, None).unwrap();
        let rim = select::resolve(&cyl, "r", &crate::ir::EdgeSet::Near([10., 0., 10.])).unwrap();
        assert_eq!(edge_set_closed_cycle_status(&cyl, &rim), (true, false));

        // 4-edge closed top loop on a box: every corner touches a perpendicular
        // vertical edge at 90 deg -> still closed cycle with no tangent branch.
        let box_src = r#"partdown 2
part "BoxRim" {
  sketch base on xy { outline = rect(10, 8) }
  body = extrude(base, 6)
}"#;
        let box_m = crate::evaluate(&crate::parse(box_src).unwrap(), &Default::default()).unwrap();
        let box_solid = sweep(&box_m.first, None, None).unwrap();
        let mut top_loop = Vec::new();
        for p in [[0., 4., 6.], [0., -4., 6.], [5., 0., 6.], [-5., 0., 6.]] {
            top_loop
                .extend(select::resolve(&box_solid, "r", &crate::ir::EdgeSet::Near(p)).unwrap());
        }
        assert_eq!(top_loop.len(), 4);
        assert_eq!(
            edge_set_closed_cycle_status(&box_solid, &top_loop),
            (true, false)
        );

        // Open single edge is not a closed cycle.
        let open_edge =
            select::resolve(&box_solid, "r", &crate::ir::EdgeSet::Near([5., 4., 3.])).unwrap();
        assert_eq!(
            edge_set_closed_cycle_status(&box_solid, &open_edge),
            (false, false)
        );

        // Even for generic Unsupported errors (like `whose result does not check`
        // or `where a side changes face without an edge between them`), closed
        // isolated cycles skip all end-termination & chaining retries for both
        // fillets and chamfers.
        for msg in [
            "a rolling-ball fillet whose result does not check: face 3 loop 2 lies outside",
            "a rolling-ball fillet where a side changes face without an edge between them",
            "a rolling-ball fillet whose contact changes face inside a segment",
        ] {
            let err = springrep::Error::Unsupported(msg.into());
            for is_fillet in [true, false] {
                assert!(matches!(
                    blend_options_fallback(&cyl, &rim, 1.0, "r", is_fillet, false, &err),
                    Fallback::NotApplicable
                ));
                assert!(matches!(
                    blend_options_fallback(&box_solid, &top_loop, 1.0, "r", is_fillet, false, &err),
                    Fallback::NotApplicable
                ));
            }
        }

        // Generic non-check/non-interior rim errors on closed cycles still permit
        // `RimOther::Extend` recovery when `stop_at_ends == false`, while
        // `stop_at_ends == true` bails out immediately.
        let rim_err = springrep::Error::Unsupported("reaches an opposite rim".into());
        assert!(matches!(
            blend_options_fallback(&cyl, &rim, 1.0, "r", true, false, &rim_err),
            Fallback::Applied(_)
        ));
        assert!(matches!(
            blend_options_fallback(&cyl, &rim, 1.0, "r", true, true, &rim_err),
            Fallback::NotApplicable
        ));

        // Open edge with interior rolling-ball failure still permits the single
        // `chain_angle(0.0)` retry.
        let face_change = springrep::Error::Unsupported(
            "a rolling-ball fillet where a side changes face without an edge between them".into(),
        );
        assert!(matches!(
            blend_options_fallback(&box_solid, &open_edge, 1.0, "r", true, false, &face_change),
            Fallback::Applied(_)
        ));
    }
}
