//! Targeted cap-finish fallbacks for linear extrusions:
//! 1. Overlapping-circle union cap fillet/chamfer (union of individually blended cylinders).
//! 2. Pre-cut cap blend commutation when pure subtractions clip a linear extrusion's cap rim.
//! 3. Exact 45-degree planar/ruled chamfer on mixed line+spline vertical extrusions.

use super::{
    Fallback, StepResult, build_located_with_cache_opt, circular_loft, combine, direction, prisms,
    profile, smooth, sweep_with, util,
};
use crate::ir::{Boolean, Edge, Model, Motion, Operation, Section, SweepFeature};
use springrep::{
    geom::{BSpline, Curve, NurbsSurface, Surface},
    math::{Vec2, Vec3},
    measure,
    profile::region::Region,
    sew::{Piece, Span},
    tol::LINEAR,
    topo::{Brep, FaceName},
};
use std::collections::{BTreeMap, BTreeSet};

fn cap_matches_requested(face: &springrep::topo::Face, feature: &str, cap: &str) -> bool {
    if !face.names.iter().any(|n| n.feature == feature) {
        return false;
    }
    let dir = util::outward_plane_normal(face).and_then(|n| direction(super::array(n)));
    match cap {
        "start" | "end" => face
            .names
            .iter()
            .any(|n| n.feature == feature && n.face == cap),
        "top" => {
            dir == Some("top")
                || (dir.is_none()
                    && face
                        .names
                        .iter()
                        .any(|n| n.feature == feature && n.face == "end"))
        }
        "bottom" => {
            dir == Some("bottom")
                || (dir.is_none()
                    && face
                        .names
                        .iter()
                        .any(|n| n.feature == feature && n.face == "start"))
        }
        other => {
            dir == Some(other)
                || face
                    .names
                    .iter()
                    .any(|n| n.feature == feature && n.face == other)
        }
    }
}

fn requested_start_end(solid: &Brep, feature: &str, caps: &[String]) -> Option<(bool, bool)> {
    let mut do_start = false;
    let mut do_end = false;
    for cap in caps {
        let mut matched_start = false;
        let mut matched_end = false;
        for fid in solid.face_ids() {
            let f = solid.face(fid);
            if !cap_matches_requested(f, feature, cap) {
                continue;
            }
            if f.names
                .iter()
                .any(|n| n.feature == feature && n.face == "start")
            {
                matched_start = true;
            } else if f
                .names
                .iter()
                .any(|n| n.feature == feature && n.face == "end")
            {
                matched_end = true;
            } else {
                return None;
            }
        }
        if !matched_start && !matched_end {
            return None;
        }
        do_start |= matched_start;
        do_end |= matched_end;
    }
    (do_start || do_end).then_some((do_start, do_end))
}

pub(super) struct CapFinishCtx<'a> {
    pub(super) m: &'a Model,
    pub(super) op_index: usize,
    pub(super) solid: &'a Brep,
    pub(super) selected: &'a [springrep::topo::EdgeId],
    pub(super) feature: &'a str,
    pub(super) caps: &'a [String],
    pub(super) radius: f64,
    pub(super) fillet: bool,
    pub(super) name: &'a str,
    pub(super) version: crate::LanguageVersion,
    pub(super) siblings: Option<&'a super::support::SiblingSolids>,
}

/// When a linear extrusion's outer contour is an exact union of overlapping
/// circles (`R = U C_k`, verified strictly by concave arc-arc cusps and boundary
/// containment) and `fillet_edges`/`chamfer_edges` fails at a miter cusp,
/// blending each constituent cylinder individually and unioning them produces
/// the exact mitered cap blend.
pub(super) fn overlapping_circle_union_finish(ctx: &CapFinishCtx<'_>) -> Fallback {
    let CapFinishCtx {
        m,
        op_index,
        solid,
        feature,
        caps,
        radius,
        fillet,
        name,
        siblings,
        ..
    } = *ctx;
    if op_index != 0
        || feature != m.first.feature
        || m.first.motion != Motion::Linear
        || m.first.op != Boolean::Add
        || caps.is_empty()
        || radius <= LINEAR
    {
        return Fallback::NotApplicable;
    }
    let Section::Contours(islands) = &m.first.section else {
        return Fallback::NotApplicable;
    };
    let [island] = islands.as_slice() else {
        return Fallback::NotApplicable;
    };
    let [outer] = island.as_slice() else {
        return Fallback::NotApplicable;
    };
    if outer.len() < 2 {
        return Fallback::NotApplicable;
    }
    let Some((do_start, do_end)) = requested_start_end(solid, feature, caps) else {
        return Fallback::NotApplicable;
    };
    let needed_h = (if do_start { radius } else { 0.0 }) + (if do_end { radius } else { 0.0 });
    if needed_h >= m.first.height - LINEAR {
        return Fallback::NotApplicable;
    }

    // Collect circular arcs and verify every arc is convex (sweep > 0).
    let mut arcs: Vec<([f64; 2], f64, f64, f64)> = Vec::with_capacity(outer.len());
    let mut unique: Vec<([f64; 2], f64)> = Vec::new();
    for edge in outer {
        let Edge::Arc {
            center,
            radius: r,
            start,
            sweep,
        } = *edge
        else {
            return Fallback::NotApplicable;
        };
        if sweep <= LINEAR || r <= radius + LINEAR {
            return Fallback::NotApplicable;
        }
        arcs.push((center, r, start, sweep));
        if !unique.iter().any(|&(c, ur)| {
            (c[0] - center[0]).hypot(c[1] - center[1]) <= LINEAR && (ur - r).abs() <= LINEAR
        }) {
            unique.push((center, r));
        }
    }
    if unique.len() < 2 {
        return Fallback::NotApplicable;
    }

    // Verify every corner between distinct circles is concave (reflex cusp) and
    // every full circle is contained in the original 2D region (proving R == U C_k).
    let prof = profile(island);
    let Ok(region) = Region::of(&prof) else {
        return Fallback::NotApplicable;
    };
    for i in 0..arcs.len() {
        let (_, _, s0, sw0) = arcs[i];
        let (_, _, s1, _) = arcs[(i + 1) % arcs.len()];
        let a_end = s0 + sw0;
        let t_in = Vec2::new(-a_end.sin(), a_end.cos());
        let t_out = Vec2::new(-s1.sin(), s1.cos());
        if t_in.x * t_out.y - t_in.y * t_out.x > 1e-6 {
            return Fallback::NotApplicable;
        }
    }
    // Exact analytical containment proof for every circle C_k: because ∂R ⊆ ⋃ ∂C_j,
    // ∂C_k can only cross ∂R at intersections with other circles C_j. Checking the
    // center of C_k plus the midpoint of every sub-arc between consecutive C_k ∩ C_j
    // angles proves C_k ⊆ R with zero sampling blind spots.
    for (idx, &(c, r)) in unique.iter().enumerate() {
        let center = Vec2::new(c[0], c[1]);
        if !region.contains(center) {
            return Fallback::NotApplicable;
        }
        let mut angles: Vec<f64> = Vec::new();
        for (j, &(c2, r2)) in unique.iter().enumerate() {
            if j == idx {
                continue;
            }
            let dx = c2[0] - c[0];
            let dy = c2[1] - c[1];
            let dist = dx.hypot(dy);
            if dist <= LINEAR || dist >= r + r2 - LINEAR || dist <= (r - r2).abs() + LINEAR {
                continue;
            }
            let base = dy.atan2(dx);
            let cos_a = ((r * r + dist * dist - r2 * r2) / (2.0 * r * dist)).clamp(-1.0, 1.0);
            let delta = cos_a.acos();
            for raw in [base - delta, base + delta] {
                angles.push(raw.rem_euclid(std::f64::consts::TAU));
            }
        }
        angles.sort_by(f64::total_cmp);
        angles.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
        let test_angles: Vec<f64> = if angles.is_empty() {
            vec![0.0, std::f64::consts::PI]
        } else {
            (0..angles.len())
                .map(|k| {
                    let a0 = angles[k];
                    let a1 = if k + 1 < angles.len() {
                        angles[k + 1]
                    } else {
                        angles[0] + std::f64::consts::TAU
                    };
                    0.5 * (a0 + a1)
                })
                .collect()
        };
        for a in test_angles {
            let p = Vec2::new(c[0] + r * a.cos(), c[1] + r * a.sin());
            let on_bdry = region.segs().any(|s| s.geom.closest(p).0 <= 1e-5);
            if !on_bdry && !region.contains(p) {
                return Fallback::NotApplicable;
            }
        }
    }

    let build = || -> StepResult<Brep> {
        let mut acc: Option<Brep> = None;
        for &(center, r) in &unique {
            let cyl_feat = SweepFeature {
                feature: m.first.feature.clone(),
                sketch: m.first.sketch.clone(),
                profile: m.first.profile.clone(),
                section: Section::Contours(vec![vec![vec![Edge::Arc {
                    center,
                    radius: r,
                    start: 0.0,
                    sweep: std::f64::consts::TAU,
                }]]]),
                plane: m.first.plane,
                base: m.first.base,
                height: m.first.height,
                sweep_dir: m.first.sweep_dir,
                motion: Motion::Linear,
                op: Boolean::Add,
                support: None,
            };
            let cyl = sweep_with(&cyl_feat, None, None, siblings)?;
            let mut edges = Vec::new();
            for eid in cyl.edge_ids() {
                let &[u0, u1] = cyl.edge_uses(eid) else {
                    continue;
                };
                let f0 = cyl.face(cyl.coedge_face(u0));
                let f1 = cyl.face(cyl.coedge_face(u1));
                let cap_hit = |f: &springrep::topo::Face| {
                    (do_start && f.names.iter().any(|n| n.face == "start"))
                        || (do_end && f.names.iter().any(|n| n.face == "end"))
                };
                if cap_hit(f0) ^ cap_hit(f1) {
                    edges.push(eid);
                }
            }
            if edges.is_empty() {
                return Err("missing cylinder cap edge".into());
            }
            let blended = if fillet {
                springrep::blend::fillet_edges(&cyl, &edges, radius, name)?
            } else {
                springrep::blend::chamfer_edges(&cyl, &edges, radius, name)?
            };
            acc = Some(match acc {
                None => blended,
                Some(prev) => combine(&prev, &blended, Boolean::Add)?,
            });
        }
        let out = acc.ok_or("empty circle union")?;
        if !util::is_valid_single_solid(&out) {
            return Err("invalid circle-union cap finish".into());
        }
        if measure::volume(&out) >= measure::volume(solid) - 1e-9 {
            return Err("circle-union cap finish did not remove material".into());
        }
        Ok(out)
    };
    Fallback::from_result(build())
}

/// When a cap fillet or chamfer on `m.first` (a linear extrusion) fails
/// because intervening pure subtractions (`Sweep(Cut)` / `Drill`) clipped the
/// cap face near the rim, commute the convex cap finish ahead of those
/// subtractions: `(A \ C) \ (A \ blend(A)) == blend(A) \ C`.
pub(super) fn pre_cut_cap_finish(ctx: &CapFinishCtx<'_>, err: &springrep::Error) -> Fallback {
    let CapFinishCtx {
        m,
        op_index,
        solid,
        selected,
        feature,
        caps,
        name,
        version,
        siblings,
        ..
    } = *ctx;
    let fits_err = matches!(err, springrep::Error::InvalidInput(_))
        && err.to_string().contains("does not fit");
    if !(fits_err || matches!(err, springrep::Error::Unsupported(_))) {
        return Fallback::NotApplicable;
    }
    if op_index == 0
        || feature != m.first.feature
        || m.first.motion != Motion::Linear
        || m.first.op != Boolean::Add
        || caps.is_empty()
    {
        return Fallback::NotApplicable;
    }
    // Only allow planar start/end caps of `m.first` (strictly 90° convex rim
    // edges, never lateral faces that can carry concave interior corners).
    let Some((do_start, do_end)) = requested_start_end(solid, feature, caps) else {
        return Fallback::NotApplicable;
    };
    let all_pure_cuts = m.following[..op_index].iter().all(|op| match op {
        Operation::Sweep(s) => s.op == Boolean::Cut,
        Operation::Drill(_) => true,
        _ => false,
    });
    if !all_pure_cuts {
        return Fallback::NotApplicable;
    }

    // Verify every cap loop of the base extrusion `m.first` still has at least
    // one surviving edge in `selected` on `solid` (prevents phantom bevels on
    // inner loops that were enlarged/replaced by an intervening cut).
    let Ok(first_solid) = sweep_with(&m.first, None, None, siblings) else {
        return Fallback::NotApplicable;
    };
    let selected_midpoints: Vec<Vec3> = selected
        .iter()
        .filter_map(|&eid| {
            let e = solid.edge(eid);
            let c = e.curve.as_ref()?;
            Some(c.eval(0.5 * (e.range.0 + e.range.1)))
        })
        .collect();
    for fid in first_solid.face_ids() {
        let f = first_solid.face(fid);
        let is_req_cap = (do_start && f.names.iter().any(|n| n.face == "start"))
            || (do_end && f.names.iter().any(|n| n.face == "end"));
        if !is_req_cap {
            continue;
        }
        for &lp in &f.loops {
            let loop_survives = first_solid.lp(lp).coedges.iter().any(|&cid| {
                let e = first_solid.edge(first_solid.coedge(cid).edge);
                let Some(c) = e.curve.as_ref() else {
                    return false;
                };
                let (t0, t1) = e.range;
                selected_midpoints.iter().any(|&p| {
                    let t = c.project(p, t0.min(t1), t0.max(t1));
                    c.eval(t).dist(p) <= 1e-4
                })
            });
            if !loop_survives {
                return Fallback::NotApplicable;
            }
        }
    }

    let mut reordered = Vec::with_capacity(op_index + 1);
    reordered.push(m.following[op_index].clone());
    reordered.extend_from_slice(&m.following[..op_index]);
    let mut temp = m.clone();
    temp.following = reordered;
    temp.hole = None;

    let Ok((out, _, _, _, _)) = build_located_with_cache_opt(&temp, version, None, false, siblings)
    else {
        return Fallback::NotApplicable;
    };
    if !util::is_valid_single_solid(&out) || measure::volume(&out) >= measure::volume(solid) - 1e-9
    {
        return Fallback::NotApplicable;
    }

    // Collect surviving finish faces and surviving requested cap faces.
    let mut finish_faces = BTreeSet::new();
    let mut cap_faces = BTreeSet::new();
    let mut has_start_cap = false;
    let mut has_end_cap = false;
    for fid in out.face_ids() {
        let f = out.face(fid);
        if f.names.iter().any(|n| n.feature == name) {
            finish_faces.insert(fid);
        }
        if do_start
            && f.names
                .iter()
                .any(|n| n.feature == feature && n.face == "start")
        {
            cap_faces.insert(fid);
            has_start_cap = true;
        }
        if do_end
            && f.names
                .iter()
                .any(|n| n.feature == feature && n.face == "end")
        {
            cap_faces.insert(fid);
            has_end_cap = true;
        }
    }
    if finish_faces.is_empty() || (do_start && !has_start_cap) || (do_end && !has_end_cap) {
        return Fallback::NotApplicable;
    }

    // Guard against phantom bevel strips disconnected below a shallow cut that
    // removed the cap above them: every surviving finish face must share an
    // edge with a surviving requested cap face.
    let mut cap_adjacent = BTreeSet::new();
    for eid in out.edge_ids() {
        let &[u0, u1] = out.edge_uses(eid) else {
            continue;
        };
        let f0 = out.coedge_face(u0);
        let f1 = out.coedge_face(u1);
        if finish_faces.contains(&f0) && cap_faces.contains(&f1) {
            cap_adjacent.insert(f0);
        } else if finish_faces.contains(&f1) && cap_faces.contains(&f0) {
            cap_adjacent.insert(f1);
        }
    }
    if cap_adjacent.len() != finish_faces.len() {
        return Fallback::NotApplicable;
    }

    Fallback::Applied(Box::new(out))
}

// =========================================================================
// 3. Exact 45-degree chamfer on mixed line+spline vertical extrusions
// =========================================================================

fn reverse_bspline(bs: &BSpline) -> Option<BSpline> {
    let (d0, d1) = bs.domain();
    let knots: Vec<f64> = bs.knots().iter().rev().map(|&k| d0 + d1 - k).collect();
    let poles: Vec<Vec3> = bs.control_points().iter().rev().copied().collect();
    BSpline::new(bs.degree(), knots, poles).ok()
}

fn insert_cubic_knot(knots: &mut Vec<f64>, poles: &mut Vec<Vec3>, t: f64) -> Option<()> {
    const P: usize = 3;
    let n = poles.len();
    if knots.len() != n + P + 1 || n < 4 {
        return None;
    }
    let k = (P..n).rfind(|&i| knots[i] <= t)?;
    let mut next = Vec::with_capacity(n + 1);
    next.extend_from_slice(&poles[..=k - P]);
    for i in (k - P + 1)..=k {
        let denom = knots[i + P] - knots[i];
        if denom.abs() <= 1e-15 {
            return None;
        }
        let alpha = ((t - knots[i]) / denom).clamp(0.0, 1.0);
        next.push(poles[i - 1] * (1.0 - alpha) + poles[i] * alpha);
    }
    next.extend_from_slice(&poles[k..]);
    *poles = next;
    knots.insert(k + 1, t);
    Some(())
}

fn refine_cubic_spans(bs: &BSpline, subdivisions: usize) -> Option<BSpline> {
    if bs.degree() != 3 || subdivisions <= 1 {
        return Some(bs.clone());
    }
    let mut knots = bs.knots().to_vec();
    let mut poles = bs.control_points().to_vec();
    let (d0, d1) = bs.domain();
    let mut unique = Vec::new();
    for &k in &knots {
        if k >= d0 - 1e-12
            && k <= d1 + 1e-12
            && unique
                .last()
                .is_none_or(|&prev: &f64| (k - prev).abs() > 1e-12)
        {
            unique.push(k);
        }
    }
    for pair in unique.windows(2) {
        for s in 1..subdivisions {
            let t = pair[0] + (pair[1] - pair[0]) * (s as f64 / subdivisions as f64);
            insert_cubic_knot(&mut knots, &mut poles, t)?;
        }
    }
    BSpline::new(3, knots, poles).ok()
}

fn bspline_d1(bs: &BSpline, t: f64) -> (Vec3, Vec3) {
    let p = bs.eval(t);
    let deg = bs.degree();
    let knots = bs.knots();
    let poles = bs.control_points();
    if deg == 0 || poles.len() < 2 {
        return (p, Vec3::ZERO);
    }
    let mut dpoles = Vec::with_capacity(poles.len() - 1);
    for i in 0..poles.len() - 1 {
        let denom = knots[i + deg + 1] - knots[i + 1];
        let v = if denom.abs() > 1e-15 {
            (poles[i + 1] - poles[i]) * (deg as f64 / denom)
        } else {
            Vec3::ZERO
        };
        dpoles.push(v);
    }
    let basis = circular_loft::bspline_basis(deg - 1, &knots[1..knots.len() - 1], t);
    let mut deriv = Vec3::ZERO;
    for (w, q) in basis.into_iter().zip(dpoles) {
        deriv += q * w;
    }
    (p, deriv)
}

/// Fit an offset cubic BSpline on the exact same knot vector as `base` so
/// `(base, offset)` form an exact degree-(3, 1) ruled `NurbsSurface`.
fn build_spline_offset(
    base: &BSpline,
    z_axis: Vec3,
    d: f64,
    z_shift: Vec3,
) -> Option<(BSpline, BSpline)> {
    for subdiv in [4usize, 8, 16] {
        let refined = refine_cubic_spans(base, subdiv)?;
        let knots = refined.knots();
        let nu = refined.control_points().len();
        if nu > 128 {
            return None;
        }
        let mut greville = Vec::with_capacity(nu);
        let mut rhs = Vec::with_capacity(nu);
        for j in 0..nu {
            let g = (knots[j + 1] + knots[j + 2] + knots[j + 3]) / 3.0;
            greville.push(g);
            let (p, deriv) = bspline_d1(&refined, g);
            let tan = deriv.unit()?;
            let inward = z_axis.cross(tan).unit()?;
            rhs.push(p + inward * d + z_shift);
        }
        let mut mat = Vec::with_capacity(nu * nu);
        for &g in &greville {
            mat.extend(circular_loft::bspline_basis(3, knots, g));
        }
        let lu = circular_loft::DenseLu::factor(mat, nu)?;
        let q = lu.solve_vec3(&rhs);
        let offset = BSpline::new(3, knots.to_vec(), q).ok()?;
        let (t0, t1) = refined.domain();
        let mut max_err = 0.0_f64;
        for k in 0..=64 {
            let t = t0 + (t1 - t0) * (k as f64 / 64.0);
            let (p, deriv) = bspline_d1(&refined, t);
            let (op, oderiv) = bspline_d1(&offset, t);
            // Reject swallowtail/folded offsets when `d` exceeds concave curvature radius.
            if oderiv.dot(deriv) <= 0.0 {
                return None;
            }
            let tan = deriv.unit()?;
            let inward = z_axis.cross(tan).unit()?;
            let exact = p + inward * d + z_shift;
            max_err = max_err.max(op.dist(exact));
        }
        if max_err <= 1e-6 || subdiv == 16 {
            return (max_err <= 1e-5).then_some((refined, offset));
        }
    }
    None
}

enum RimSeg {
    Line {
        a: Vec3,
        b: Vec3,
        inward: Vec3,
        wall_names: BTreeSet<FaceName>,
    },
    Spline {
        bs: BSpline,
        wall_names: BTreeSet<FaceName>,
    },
}

impl RimSeg {
    fn start(&self) -> Vec3 {
        match self {
            Self::Line { a, .. } => *a,
            Self::Spline { bs, .. } => bs.eval(bs.domain().0),
        }
    }
    fn start_tangent(&self) -> Option<Vec3> {
        match self {
            Self::Line { a, b, .. } => (*b - *a).unit(),
            Self::Spline { bs, .. } => bspline_d1(bs, bs.domain().0).1.unit(),
        }
    }
    fn end_tangent(&self) -> Option<Vec3> {
        match self {
            Self::Line { a, b, .. } => (*b - *a).unit(),
            Self::Spline { bs, .. } => bspline_d1(bs, bs.domain().1).1.unit(),
        }
    }
    fn start_inward(&self, z_axis: Vec3) -> Option<Vec3> {
        match self {
            Self::Line { inward, .. } => Some(*inward),
            Self::Spline { .. } => z_axis.cross(self.start_tangent()?).unit(),
        }
    }
    fn end_inward(&self, z_axis: Vec3) -> Option<Vec3> {
        match self {
            Self::Line { inward, .. } => Some(*inward),
            Self::Spline { .. } => z_axis.cross(self.end_tangent()?).unit(),
        }
    }
}

fn translate_bspline(bs: &BSpline, shift: Vec3) -> Option<BSpline> {
    let poles = bs.control_points().iter().map(|&p| p + shift).collect();
    BSpline::new(bs.degree(), bs.knots().to_vec(), poles).ok()
}

fn ruled_nurbs_from_splines(lo: &BSpline, hi: &BSpline) -> Option<NurbsSurface> {
    let nu = lo.control_points().len();
    if hi.control_points().len() != nu || lo.knots() != hi.knots() {
        return None;
    }
    let mut net = Vec::with_capacity(2 * nu);
    for i in 0..nu {
        net.push(lo.control_points()[i]);
        net.push(hi.control_points()[i]);
    }
    NurbsSurface::new(
        (lo.degree(), 1),
        (lo.knots().to_vec(), vec![0.0, 0.0, 1.0, 1.0]),
        (nu, 2),
        net,
        None,
    )
    .ok()
}

struct MiterPlane {
    origin_wall: Vec3,
    inward: Vec3,
    z_axis: Vec3,
    sign: f64,
    d: f64,
}

fn solve_spline_plane_miter(
    wall_bs: &BSpline,
    off_bs: &BSpline,
    plane: &MiterPlane,
    at_start: bool,
) -> Option<(BSpline, f64, Vec3)> {
    // 45-degree chamfer plane of the adjacent line:
    // H(p) = (p - origin_wall).dot(inward) - sign * (p - origin_wall).dot(z_axis) = 0
    let h_val = |p: Vec3| {
        let dp = p - plane.origin_wall;
        dp.dot(plane.inward) - plane.sign * dp.dot(plane.z_axis)
    };
    let (t0, t1) = wall_bs.domain();
    let span = t1 - t0;
    let steps = 16usize;
    let mut pts = Vec::with_capacity(steps + 1);
    let mut t = if at_start { t0 } else { t1 };
    pts.push(wall_bs.eval(t));
    for k in 1..=steps {
        let v = k as f64 / steps as f64;
        for _ in 0..24 {
            let (pw, dpw) = bspline_d1(wall_bs, t);
            let (po, dpo) = bspline_d1(off_bs, t);
            let p = pw * (1.0 - v) + po * v;
            let dp_dt = dpw * (1.0 - v) + dpo * v;
            let f = h_val(p);
            if f.abs() <= 1e-13 {
                break;
            }
            let df_dt = dp_dt.dot(plane.inward) - plane.sign * dp_dt.dot(plane.z_axis);
            if df_dt.abs() <= 1e-14 {
                return None;
            }
            let next_t = (t - f / df_dt).clamp(t0, t1);
            if (next_t - t).abs() <= 1e-14 * span.max(1.0) {
                t = next_t;
                break;
            }
            t = next_t;
        }
        let p = wall_bs.eval(t) * (1.0 - v) + off_bs.eval(t) * v;
        if h_val(p).abs() > 1e-6 * plane.d.max(1.0) {
            return None;
        }
        pts.push(p);
    }
    if at_start && t <= t0 + 1e-9 * span {
        return None;
    }
    if !at_start && t >= t1 - 1e-9 * span {
        return None;
    }
    let curve = smooth::interpolate_natural_cubic(&pts).ok()?;
    let (cd0, cd1) = curve.domain();
    for k in 0..=32 {
        let u = cd0 + (cd1 - cd0) * (k as f64 / 32.0);
        if h_val(curve.eval(u)).abs() > 1e-5 {
            return None;
        }
    }
    let top_pt = *pts.last()?;
    Some((curve, t, top_pt))
}

/// Build an exact 45-degree chamfer on `start` and/or `end` of a vertical
/// linear extrusion whose single outer loop mixes straight lines and planar
/// cubic splines turning sharp corners.
pub(super) fn spline_cap_chamfer(ctx: &CapFinishCtx<'_>, err: &springrep::Error) -> Fallback {
    let CapFinishCtx {
        m,
        op_index,
        solid,
        feature,
        caps,
        radius: d,
        name,
        ..
    } = *ctx;
    if !matches!(err, springrep::Error::Unsupported(_))
        || op_index != 0
        || feature != m.first.feature
        || m.first.motion != Motion::Linear
        || m.first.op != Boolean::Add
        || caps.is_empty()
        || d <= LINEAR
        || solid.solid_ids().count() != 1
    {
        return Fallback::NotApplicable;
    }
    let Some((do_start, do_end)) = requested_start_end(solid, feature, caps) else {
        return Fallback::NotApplicable;
    };

    // Structural applicability checks run BEFORE `build()` so non-spline or
    // holed/multi-cap shapes return `Fallback::NotApplicable` instead of
    // short-circuiting downstream fallbacks with `Fallback::Rejected`.
    let mut start_fid = None;
    let mut end_fid = None;
    for fid in solid.face_ids() {
        let f = solid.face(fid);
        if f.names
            .iter()
            .any(|n| n.feature == feature && n.face == "start")
        {
            if start_fid.replace(fid).is_some() {
                return Fallback::NotApplicable;
            }
        } else if f
            .names
            .iter()
            .any(|n| n.feature == feature && n.face == "end")
            && end_fid.replace(fid).is_some()
        {
            return Fallback::NotApplicable;
        }
    }
    let (Some(start_fid), Some(end_fid)) = (start_fid, end_fid) else {
        return Fallback::NotApplicable;
    };
    let start_face = solid.face(start_fid);
    let end_face = solid.face(end_fid);
    if start_face.loops.len() != 1 || end_face.loops.len() != 1 {
        return Fallback::NotApplicable;
    }
    let (Surface::Plane(p_start), Surface::Plane(p_end)) = (&start_face.surface, &end_face.surface)
    else {
        return Fallback::NotApplicable;
    };
    let z_axis = util::plane_normal(end_face, p_end);
    let height = (p_end.frame.origin - p_start.frame.origin).dot(z_axis);
    let z_lo = if do_start { d } else { 0.0 };
    let z_hi = height - if do_end { d } else { 0.0 };
    if z_hi <= z_lo + LINEAR {
        return Fallback::NotApplicable;
    }

    // Extract CCW outer loop on the start plane (z = 0 relative to start cap).
    let base_shift = -z_axis * height;
    let mut segs: Vec<RimSeg> = Vec::new();
    let mut has_spline = false;
    let end_coedges = &solid.lp(end_face.loops[0]).coedges;
    for &cid in end_coedges {
        let co = solid.coedge(cid);
        let edge = solid.edge(co.edge);
        let &[u0, u1] = solid.edge_uses(co.edge) else {
            return Fallback::NotApplicable;
        };
        let other_fid = if solid.coedge_face(u0) == end_fid {
            solid.coedge_face(u1)
        } else {
            solid.coedge_face(u0)
        };
        let wall_names = solid.face(other_fid).names.clone();
        match &edge.curve {
            Some(Curve::Line(_)) => {
                let a = solid.vertex(solid.coedge_start(cid)).point + base_shift;
                let b = solid.vertex(solid.coedge_end(cid)).point + base_shift;
                let Some(tan) = (b - a).unit() else {
                    return Fallback::NotApplicable;
                };
                let Some(inward) = z_axis.cross(tan).unit() else {
                    return Fallback::NotApplicable;
                };
                segs.push(RimSeg::Line {
                    a,
                    b,
                    inward,
                    wall_names,
                });
            }
            Some(Curve::BSpline(bs)) if bs.degree() == 3 => {
                let (t0, t1) = edge.range;
                let Some(trimmed) = prisms::trim_cubic_bspline(bs, t0.min(t1), t0.max(t1)) else {
                    return Fallback::NotApplicable;
                };
                let oriented = if co.reversed ^ (t1 < t0) {
                    let Some(rev) = reverse_bspline(&trimmed) else {
                        return Fallback::NotApplicable;
                    };
                    rev
                } else {
                    trimmed
                };
                let Some(shifted) = translate_bspline(&oriented, base_shift) else {
                    return Fallback::NotApplicable;
                };
                has_spline = true;
                segs.push(RimSeg::Spline {
                    bs: shifted,
                    wall_names,
                });
            }
            _ => return Fallback::NotApplicable,
        }
    }
    if !has_spline || segs.len() < 2 {
        return Fallback::NotApplicable;
    }

    let build = || -> StepResult<Brep> {
        let n = segs.len();

        let mut pieces: Vec<Piece> = Vec::new();
        let mut labels: BTreeMap<String, BTreeSet<FaceName>> = BTreeMap::new();
        let mut seq = 0usize;
        let mut next_lbl = |prefix: &str| {
            let s = format!("{prefix}{seq}");
            seq += 1;
            s
        };

        // Build vertical walls over [z_lo, z_hi].
        for seg in &segs {
            let lbl = next_lbl("w");
            match seg {
                RimSeg::Line {
                    a, b, wall_names, ..
                } => {
                    let a0 = *a + z_axis * z_lo;
                    let b0 = *b + z_axis * z_lo;
                    let a1 = *a + z_axis * z_hi;
                    let b1 = *b + z_axis * z_hi;
                    let lp = vec![
                        Span::line(a0, b0)?,
                        Span::line(b0, b1)?,
                        Span::line(b1, a1)?,
                        Span::line(a1, a0)?,
                    ];
                    pieces.push(Piece::planar(vec![lp], &lbl)?);
                    labels.insert(lbl, wall_names.clone());
                }
                RimSeg::Spline { bs, wall_names } => {
                    let lo_bs = translate_bspline(bs, z_axis * z_lo)
                        .ok_or("failed to shift wall spline lo")?;
                    let hi_bs = translate_bspline(bs, z_axis * z_hi)
                        .ok_or("failed to shift wall spline hi")?;
                    let surf = ruled_nurbs_from_splines(&lo_bs, &hi_bs)
                        .ok_or("failed to build wall ruled surface")?;
                    let (d0, d1) = lo_bs.domain();
                    let a0 = lo_bs.eval(d0);
                    let b0 = lo_bs.eval(d1);
                    let a1 = hi_bs.eval(d0);
                    let b1 = hi_bs.eval(d1);
                    let lp = vec![
                        Span::new(Curve::BSpline(lo_bs), d0, d1),
                        Span::line(b0, b1)?,
                        Span::new(Curve::BSpline(hi_bs), d1, d0),
                        Span::line(a1, a0)?,
                    ];
                    pieces.push(Piece::bounded(
                        Surface::Nurbs(Box::new(surf)),
                        vec![lp],
                        &lbl,
                    ));
                    labels.insert(lbl, wall_names.clone());
                }
            }
        }

        // Unchamfered cap (if only one cap was chamfered).
        let cap_loop_at = |z_h: f64, reverse: bool| -> StepResult<Vec<Span>> {
            let mut spans = Vec::with_capacity(n);
            for seg in &segs {
                let s = match seg {
                    RimSeg::Line { a, b, .. } => Span::line(*a + z_axis * z_h, *b + z_axis * z_h)?,
                    RimSeg::Spline { bs, .. } => {
                        let shifted = translate_bspline(bs, z_axis * z_h)
                            .ok_or("failed to shift cap spline")?;
                        let (d0, d1) = shifted.domain();
                        Span::new(Curve::BSpline(shifted), d0, d1)
                    }
                };
                spans.push(s);
            }
            if reverse {
                spans.reverse();
                for s in &mut spans {
                    *s = util::reverse_span(s);
                }
            }
            Ok(spans)
        };
        if !do_start {
            let lbl = next_lbl("c");
            let lp = cap_loop_at(0.0, true)?;
            pieces.push(Piece::planar(vec![lp], &lbl)?);
            labels.insert(lbl, start_face.names.clone());
        }
        if !do_end {
            let lbl = next_lbl("c");
            let lp = cap_loop_at(height, false)?;
            pieces.push(Piece::planar(vec![lp], &lbl)?);
            labels.insert(lbl, end_face.names.clone());
        }

        let bevel_names = BTreeSet::from([FaceName::new(name, "bevel")]);

        // Build each chamfered cap (chamfer strips + reflex wedges + offset cap).
        for &(do_cap, z_wall, z_cap, sign, cap_names) in &[
            (do_end, height - d, height, 1.0_f64, &end_face.names),
            (do_start, d, 0.0, -1.0_f64, &start_face.names),
        ] {
            if !do_cap {
                continue;
            }
            let flip = sign < 0.0;
            let orient_loop = |mut lp: Vec<Span>| -> Vec<Span> {
                if flip {
                    lp.reverse();
                    for s in &mut lp {
                        *s = util::reverse_span(s);
                    }
                }
                lp
            };

            // Precompute spline offset pairs at (z_wall, z_cap).
            let mut spline_pairs: Vec<Option<(BSpline, BSpline)>> = Vec::with_capacity(n);
            for seg in &segs {
                if let RimSeg::Spline { bs, .. } = seg {
                    let wall_bs = translate_bspline(bs, z_axis * z_wall)
                        .ok_or("failed to shift spline wall")?;
                    let pair = build_spline_offset(&wall_bs, z_axis, d, z_axis * (z_cap - z_wall))
                        .ok_or("failed to build spline offset")?;
                    spline_pairs.push(Some(pair));
                } else {
                    spline_pairs.push(None);
                }
            }

            // Per-corner miter spans (oriented from wall vertex -> cap vertex)
            // and trim parameters on the two incident segments.
            #[derive(Clone)]
            struct Corner {
                // Span from (V_i, z_wall) to cap end of prev segment's chamfer
                prev_end_span: Span,
                // Span from (V_i, z_wall) to cap start of curr segment's chamfer
                curr_start_span: Span,
                // Optional reflex cap connector between prev_cap_end and curr_cap_start
                cap_bridge: Option<Span>,
                // Optional reflex wedge face
                wedge_loop: Option<Vec<Span>>,
                prev_trim: Option<f64>,
                curr_trim: Option<f64>,
                prev_cap_pt: Vec3,
                curr_cap_pt: Vec3,
            }

            let mut corners: Vec<Corner> = Vec::with_capacity(n);
            for i in 0..n {
                let prev_i = (i + n - 1) % n;
                let prev = &segs[prev_i];
                let curr = &segs[i];
                let v_wall = curr.start() + z_axis * z_wall;
                let t0 = prev.end_tangent().ok_or("degenerate tangent")?;
                let t1 = curr.start_tangent().ok_or("degenerate tangent")?;
                let n0 = prev.end_inward(z_axis).ok_or("degenerate normal")?;
                let n1 = curr.start_inward(z_axis).ok_or("degenerate normal")?;
                let cross = t0.cross(t1).dot(z_axis);
                let dot = t0.dot(t1);

                if cross.abs() * d <= LINEAR && cross.abs() <= 1e-7 && dot > 0.0 {
                    // Smooth G1 join
                    let cap_pt = curr.start() + n1 * d + z_axis * z_cap;
                    let ruling = Span::line(v_wall, cap_pt)?;
                    corners.push(Corner {
                        prev_end_span: ruling.clone(),
                        curr_start_span: ruling,
                        cap_bridge: None,
                        wedge_loop: None,
                        prev_trim: None,
                        curr_trim: None,
                        prev_cap_pt: cap_pt,
                        curr_cap_pt: cap_pt,
                    });
                    continue;
                }

                let denom = 1.0 + n0.dot(n1);
                if denom <= 1e-9 {
                    return Err("180-degree cusp in chamfer rim".into());
                }
                let miter_cap = curr.start() + (n0 + n1) * (d / denom) + z_axis * z_cap;

                match (prev, curr) {
                    (RimSeg::Line { .. }, RimSeg::Line { .. }) => {
                        let miter = Span::line(v_wall, miter_cap)?;
                        corners.push(Corner {
                            prev_end_span: miter.clone(),
                            curr_start_span: miter,
                            cap_bridge: None,
                            wedge_loop: None,
                            prev_trim: None,
                            curr_trim: None,
                            prev_cap_pt: miter_cap,
                            curr_cap_pt: miter_cap,
                        });
                    }
                    (RimSeg::Spline { .. }, RimSeg::Line { a, inward, .. }) => {
                        let (wall_bs, off_bs) = spline_pairs[prev_i].as_ref().unwrap();
                        if cross > 0.0 {
                            let plane = MiterPlane {
                                origin_wall: *a + z_axis * z_wall,
                                inward: *inward,
                                z_axis,
                                sign,
                                d,
                            };
                            let (miter_bs, t_trim, cap_pt) =
                                solve_spline_plane_miter(wall_bs, off_bs, &plane, false)
                                    .ok_or("failed to solve convex spline-line miter")?;
                            let (md0, md1) = miter_bs.domain();
                            let miter = Span::new(Curve::BSpline(miter_bs), md0, md1);
                            corners.push(Corner {
                                prev_end_span: miter.clone(),
                                curr_start_span: miter,
                                cap_bridge: None,
                                wedge_loop: None,
                                prev_trim: Some(t_trim),
                                curr_trim: None,
                                prev_cap_pt: cap_pt,
                                curr_cap_pt: cap_pt,
                            });
                        } else {
                            // Reflex corner: straight ruling on spline + tangent 45-deg wedge to miter
                            let sp_cap = off_bs.eval(off_bs.domain().1);
                            let ruling = Span::line(v_wall, sp_cap)?;
                            let miter = Span::line(v_wall, miter_cap)?;
                            let bridge = Span::line(sp_cap, miter_cap)?;
                            let wedge = orient_loop(vec![
                                util::reverse_span(&ruling),
                                miter.clone(),
                                util::reverse_span(&bridge),
                            ]);
                            corners.push(Corner {
                                prev_end_span: ruling,
                                curr_start_span: miter,
                                cap_bridge: Some(bridge),
                                wedge_loop: Some(wedge),
                                prev_trim: None,
                                curr_trim: None,
                                prev_cap_pt: sp_cap,
                                curr_cap_pt: miter_cap,
                            });
                        }
                    }
                    (RimSeg::Line { a, inward, .. }, RimSeg::Spline { .. }) => {
                        let (wall_bs, off_bs) = spline_pairs[i].as_ref().unwrap();
                        if cross > 0.0 {
                            let plane = MiterPlane {
                                origin_wall: *a + z_axis * z_wall,
                                inward: *inward,
                                z_axis,
                                sign,
                                d,
                            };
                            let (miter_bs, t_trim, cap_pt) =
                                solve_spline_plane_miter(wall_bs, off_bs, &plane, true)
                                    .ok_or("failed to solve convex line-spline miter")?;
                            let (md0, md1) = miter_bs.domain();
                            let miter = Span::new(Curve::BSpline(miter_bs), md0, md1);
                            corners.push(Corner {
                                prev_end_span: miter.clone(),
                                curr_start_span: miter,
                                cap_bridge: None,
                                wedge_loop: None,
                                prev_trim: None,
                                curr_trim: Some(t_trim),
                                prev_cap_pt: cap_pt,
                                curr_cap_pt: cap_pt,
                            });
                        } else {
                            let sp_cap = off_bs.eval(off_bs.domain().0);
                            let miter = Span::line(v_wall, miter_cap)?;
                            let ruling = Span::line(v_wall, sp_cap)?;
                            let bridge = Span::line(miter_cap, sp_cap)?;
                            let wedge = orient_loop(vec![
                                util::reverse_span(&miter),
                                ruling.clone(),
                                util::reverse_span(&bridge),
                            ]);
                            corners.push(Corner {
                                prev_end_span: miter,
                                curr_start_span: ruling,
                                cap_bridge: Some(bridge),
                                wedge_loop: Some(wedge),
                                prev_trim: None,
                                curr_trim: None,
                                prev_cap_pt: miter_cap,
                                curr_cap_pt: sp_cap,
                            });
                        }
                    }
                    (RimSeg::Spline { .. }, RimSeg::Spline { .. }) => {
                        return Err("sharp spline-spline corner not supported".into());
                    }
                }
            }

            // Emit bevel strips, reflex wedges, and collect closed cap loop.
            let mut cap_spans: Vec<Span> = Vec::new();
            for i in 0..n {
                let c_start = &corners[i];
                let c_end = &corners[(i + 1) % n];
                if let Some(bridge) = &c_start.cap_bridge {
                    cap_spans.push(bridge.clone());
                }
                if let Some(wedge) = &c_start.wedge_loop {
                    let lbl = next_lbl("b");
                    pieces.push(Piece::planar(vec![wedge.clone()], &lbl)?);
                    labels.insert(lbl, bevel_names.clone());
                }
                let lbl = next_lbl("b");
                match &segs[i] {
                    RimSeg::Line { a, b, .. } => {
                        let edge_dir = *b - *a;
                        let cap_dir = c_end.prev_cap_pt - c_start.curr_cap_pt;
                        if cap_dir.dot(edge_dir) <= LINEAR * edge_dir.norm() {
                            return Err("chamfer consumed straight rim segment".into());
                        }
                        let bot = Span::line(*a + z_axis * z_wall, *b + z_axis * z_wall)?;
                        let top = Span::line(c_start.curr_cap_pt, c_end.prev_cap_pt)?;
                        cap_spans.push(top.clone());
                        let lp = orient_loop(vec![
                            bot,
                            c_end.prev_end_span.clone(),
                            util::reverse_span(&top),
                            util::reverse_span(&c_start.curr_start_span),
                        ]);
                        pieces.push(Piece::planar(vec![lp], &lbl)?);
                        labels.insert(lbl, bevel_names.clone());
                    }
                    RimSeg::Spline { bs, .. } => {
                        let (wall_bs, off_bs) = spline_pairs[i].as_ref().unwrap();
                        let surf = ruled_nurbs_from_splines(wall_bs, off_bs)
                            .ok_or("failed to build spline chamfer surface")?;
                        let bot_bs = translate_bspline(bs, z_axis * z_wall)
                            .ok_or("failed to shift bot spline")?;
                        let (bd0, bd1) = bot_bs.domain();
                        let bot = Span::new(Curve::BSpline(bot_bs), bd0, bd1);
                        let (od0, od1) = off_bs.domain();
                        let ta = c_start.curr_trim.unwrap_or(od0);
                        let tb = c_end.prev_trim.unwrap_or(od1);
                        if tb <= ta + 1e-9 * (od1 - od0) {
                            return Err("chamfer consumed spline segment".into());
                        }
                        let trimmed_off =
                            if c_start.curr_trim.is_some() || c_end.prev_trim.is_some() {
                                prisms::trim_cubic_bspline(off_bs, ta, tb)
                                    .ok_or("failed to trim offset spline")?
                            } else {
                                off_bs.clone()
                            };
                        let (td0, td1) = trimmed_off.domain();
                        let top = Span::new(Curve::BSpline(trimmed_off), td0, td1);
                        cap_spans.push(top.clone());
                        let lp = orient_loop(vec![
                            bot,
                            c_end.prev_end_span.clone(),
                            util::reverse_span(&top),
                            util::reverse_span(&c_start.curr_start_span),
                        ]);
                        pieces.push(Piece::bounded(
                            Surface::Nurbs(Box::new(surf)),
                            vec![lp],
                            &lbl,
                        ));
                        labels.insert(lbl, bevel_names.clone());
                    }
                }
            }
            let lbl = next_lbl("c");
            pieces.push(Piece::planar(vec![orient_loop(cap_spans)], &lbl)?);
            labels.insert(lbl, cap_names.clone());
        }

        let mut out =
            util::sew_valid_solid(&pieces, name, "spline cap chamfer produced invalid solid")?;
        util::restore_face_names(&mut out, &labels);
        if measure::volume(&out) >= measure::volume(solid) - 1e-9 {
            return Err("spline cap chamfer did not remove material".into());
        }
        Ok(out)
    };
    Fallback::from_result(build())
}
