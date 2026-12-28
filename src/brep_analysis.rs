//! Kernel-level B-rep structural analysis for `partup inspect` and `partup survey`:
//! - Coaxial stepped-bore and shaft stacks (`CoaxialStack`)
//! - Connected tangent constant-radius fillet/round blend chains (`BlendChain`)
//! - Boss/exterior face over blind interior pocket/cavity pairings (`CavityPairing`)

use springrep::{
    geom::Surface,
    math::{Aabb, Point3, Vec3},
    measure,
    rays::Rays,
    topo::{Brep, FaceId},
};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// One cylindrical or conical segment inside a [`CoaxialStack`].
#[derive(Debug, Clone, PartialEq)]
pub struct CoaxialSegment {
    pub face_ids: Vec<usize>,
    pub surface_kind: &'static str,
    pub sense: &'static str,
    pub diameter_mm: [f64; 2],
    pub axial_span_mm: [f64; 2],
    pub role: &'static str,
    pub transition_to_next: Option<&'static str>,
}

/// Concentric cylindrical and conical faces sharing a common axis, ordered along it.
#[derive(Debug, Clone, PartialEq)]
pub struct CoaxialStack {
    pub axis_origin_mm: [f64; 3],
    pub axis: [f64; 3],
    pub kind: &'static str,
    pub through: Option<bool>,
    pub axial_span_mm: [f64; 2],
    pub segments: Vec<CoaxialSegment>,
}

/// Connected chain of tangent constant-radius cylindrical/toroidal blend faces.
#[derive(Debug, Clone, PartialEq)]
pub struct BlendChain {
    pub radius_mm: f64,
    pub sense: &'static str,
    pub face_ids: Vec<usize>,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub centroid_mm: [f64; 3],
    pub side_normal: Option<[f64; 3]>,
    pub adjacent_face_ids: Vec<usize>,
}

/// Opposing planar cap/wall directly over an interior pocket floor or cavity ceiling.
#[derive(Debug, Clone, PartialEq)]
pub struct CavityPairing {
    pub axis_normal: [f64; 3],
    pub outer_face_id: usize,
    pub inner_face_id: usize,
    pub outer_offset_mm: f64,
    pub inner_offset_mm: f64,
    pub cap_thickness_mm: f64,
    pub overlap_bbox_min_mm: [f64; 3],
    pub overlap_bbox_max_mm: [f64; 3],
    pub outer_kind: &'static str,
    pub inner_kind: &'static str,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct StructuralAnalysis {
    pub coaxial_stacks: Vec<CoaxialStack>,
    pub blend_chains: Vec<BlendChain>,
    pub cavity_pairings: Vec<CavityPairing>,
}

fn is_finite_vec(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn arr(v: Vec3) -> [f64; 3] {
    [clean_zero(v.x), clean_zero(v.y), clean_zero(v.z)]
}

fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-12 { 0.0 } else { v }
}

fn canonical_axis(axis: Vec3) -> Option<Vec3> {
    if !is_finite_vec(axis) {
        return None;
    }
    let u = axis.unit()?;
    Some(if u.x.abs() > 1e-9 {
        if u.x < 0. { -u } else { u }
    } else if u.y.abs() > 1e-9 {
        if u.y < 0. { -u } else { u }
    } else if u.z < 0. {
        -u
    } else {
        u
    })
}

fn bbox_dist_to_point(bmin: [f64; 3], bmax: [f64; 3], p: [f64; 3]) -> f64 {
    let mut d2 = 0.0;
    for k in 0..3 {
        let d = if p[k] < bmin[k] {
            bmin[k] - p[k]
        } else if p[k] > bmax[k] {
            p[k] - bmax[k]
        } else {
            0.0
        };
        d2 += d * d;
    }
    d2.sqrt()
}

fn union_bbox(a: ([f64; 3], [f64; 3]), b: ([f64; 3], [f64; 3])) -> ([f64; 3], [f64; 3]) {
    (
        std::array::from_fn(|k| a.0[k].min(b.0[k])),
        std::array::from_fn(|k| a.1[k].max(b.1[k])),
    )
}

fn face_outward_normal(body: &Brep, fid: FaceId, p: Point3) -> Option<Vec3> {
    let face = body.face(fid);
    let uv = face.surface.project(p);
    let n = face.surface.normal(uv.x, uv.y).unit()?;
    if !is_finite_vec(n) {
        return None;
    }
    Some(if face.reversed { -n } else { n })
}

fn plane_outward_normal(face: &springrep::topo::Face, p: &springrep::geom::Plane) -> Option<Vec3> {
    let z = p.frame.z.unit()?;
    if !is_finite_vec(z) {
        return None;
    }
    Some(if face.reversed { -z } else { z })
}

fn face_sense(body: &Brep, face_id: FaceId) -> &'static str {
    let face = body.face(face_id);
    if let Some(&(p, n_out)) = measure::face_samples(body, face_id, 1).first() {
        match &face.surface {
            Surface::Cylinder(c) => {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let q = p - c.frame.origin;
                let radial = q - axis * q.dot(axis);
                if radial.norm() > 1e-12 {
                    return if n_out.dot(radial) >= 0.0 {
                        "convex"
                    } else {
                        "concave"
                    };
                }
            }
            Surface::Cone(c) => {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let q = p - c.frame.origin;
                let radial = q - axis * q.dot(axis);
                if radial.norm() > 1e-12 {
                    return if n_out.dot(radial) >= 0.0 {
                        "convex"
                    } else {
                        "concave"
                    };
                }
            }
            Surface::Torus(t) => {
                let axis = t.frame.z.unit().unwrap_or(t.frame.z);
                let q = p - t.frame.origin;
                let radial_major = q - axis * q.dot(axis);
                if let Some(dir) = radial_major.unit() {
                    let tube_center = t.frame.origin + dir * t.major;
                    let radial_minor = p - tube_center;
                    if radial_minor.norm() > 1e-12 {
                        return if n_out.dot(radial_minor) >= 0.0 {
                            "convex"
                        } else {
                            "concave"
                        };
                    }
                }
            }
            _ => {}
        }
    }
    if face.reversed { "concave" } else { "convex" }
}

fn face_boundary_points(body: &Brep, fid: FaceId) -> Vec<Point3> {
    let mut pts = Vec::new();
    let face = body.face(fid);
    for &lp in &face.loops {
        for &co_id in &body.lp(lp).coedges {
            let co = body.coedge(co_id);
            let edge = body.edge(co.edge);
            if edge.is_degenerate() {
                continue;
            }
            if let Some(curve) = &edge.curve {
                let (t0, t1) = edge.range;
                for k in 0..=4 {
                    let t = t0 + (t1 - t0) * (k as f64 / 4.0);
                    let p = curve.eval(t);
                    if is_finite_vec(p) {
                        pts.push(p);
                    }
                }
            }
        }
    }
    pts
}

fn face_axial_span(body: &Brep, fid: FaceId, axis: Vec3) -> Option<[f64; 2]> {
    let (lo, hi) = measure::face_extent(body, fid, axis);
    if lo.is_finite() && hi.is_finite() && hi >= lo {
        return Some([clean_zero(lo), clean_zero(hi)]);
    }
    None
}

/// Measure combined angular span (radians) across a group of coaxial cylindrical faces
/// sharing `(origin, x, y, z)`.
fn coaxial_group_angular_span(body: &Brep, fids: &[FaceId], frame: &springrep::math::Frame) -> f64 {
    let mut angles = Vec::new();
    for &fid in fids {
        for p in face_boundary_points(body, fid).into_iter().chain(
            measure::face_samples(body, fid, 3)
                .into_iter()
                .map(|(p, _)| p),
        ) {
            if !is_finite_vec(p) {
                continue;
            }
            let d = p - frame.origin;
            let x = d.dot(frame.x);
            let y = d.dot(frame.y);
            if x.hypot(y) > 1e-9 {
                angles.push(y.atan2(x).rem_euclid(std::f64::consts::TAU));
            }
        }
    }
    if angles.len() < 2 {
        return std::f64::consts::TAU;
    }
    angles.sort_by(f64::total_cmp);
    let mut max_gap = 0.0_f64;
    for w in angles.windows(2) {
        max_gap = max_gap.max(w[1] - w[0]);
    }
    let wrap_gap = (angles[0] + std::f64::consts::TAU) - *angles.last().unwrap();
    max_gap = max_gap.max(wrap_gap);
    (std::f64::consts::TAU - max_gap).clamp(0.0, std::f64::consts::TAU)
}

/// Build per-face adjacency list with whether each shared edge is tangent-smooth.
fn build_face_adjacency(
    body: &Brep,
    face_index: &BTreeMap<FaceId, usize>,
) -> Vec<Vec<(usize, bool, Point3)>> {
    let n = face_index.len();
    let mut adj: Vec<Vec<(usize, bool, Point3)>> = vec![Vec::new(); n];
    for eid in body.edge_ids() {
        let edge = body.edge(eid);
        if edge.is_degenerate() {
            continue;
        }
        let Some(curve) = &edge.curve else {
            continue;
        };
        let uses = body.edge_uses(eid);
        if uses.len() != 2 {
            continue;
        }
        let fa = body.coedge_face(uses[0]);
        let fb = body.coedge_face(uses[1]);
        if fa == fb {
            continue;
        }
        let (Some(&ia), Some(&ib)) = (face_index.get(&fa), face_index.get(&fb)) else {
            continue;
        };
        let (t0, t1) = edge.range;
        let mid = curve.eval(0.5 * (t0 + t1));
        if !is_finite_vec(mid) {
            continue;
        }
        let smooth = match (
            face_outward_normal(body, fa, mid),
            face_outward_normal(body, fb, mid),
        ) {
            (Some(na), Some(nb)) => na.dot(nb) >= 0.9848, // cos(10 deg)
            _ => false,
        };
        adj[ia].push((ib, smooth, mid));
        adj[ib].push((ia, smooth, mid));
    }
    adj
}

struct CoaxFace {
    idx: usize,
    axis: Vec3,
    axis_origin: Vec3,
    surface_kind: &'static str,
    sense: &'static str,
    /// Radius at axial coordinate `s = 0` along `axis`: `r(s) = r_at_zero + s * slope`.
    r_at_zero: f64,
    /// Signed radial slope `dr / ds` along canonical `axis` (`0.0` for cylinders).
    slope: f64,
    span: [f64; 2],
    bb: ([f64; 3], [f64; 3]),
}

fn analyze_coaxial_stacks(
    body: &Brep,
    face_ids: &[FaceId],
    face_bbs: &[Aabb],
    adj: &[Vec<(usize, bool, Point3)>],
    rays: Option<&Rays<'_>>,
    near: Option<([f64; 3], f64)>,
) -> Vec<CoaxialStack> {
    let solid_bb = measure::bbox(body);
    let solid_diag = (solid_bb.max - solid_bb.min).norm();

    let mut items: Vec<CoaxFace> = Vec::new();
    for (idx, &fid) in face_ids.iter().enumerate() {
        let face = body.face(fid);
        let bb = &face_bbs[idx];
        match &face.surface {
            Surface::Cylinder(c) => {
                if !c.radius.is_finite() || c.radius <= 1e-6 || !is_finite_vec(c.frame.origin) {
                    continue;
                }
                let Some(u) = canonical_axis(c.frame.z) else {
                    continue;
                };
                let p0 = c.frame.origin - u * c.frame.origin.dot(u);
                let Some(span) = face_axial_span(body, fid, u) else {
                    continue;
                };
                items.push(CoaxFace {
                    idx,
                    axis: u,
                    axis_origin: p0,
                    surface_kind: "cylinder",
                    sense: face_sense(body, fid),
                    r_at_zero: c.radius,
                    slope: 0.0,
                    span,
                    bb: (arr(bb.min), arr(bb.max)),
                });
            }
            Surface::Cone(c) => {
                if !c.radius.is_finite()
                    || c.radius < 0.0
                    || !c.half_angle.is_finite()
                    || !is_finite_vec(c.frame.origin)
                {
                    continue;
                }
                let Some(z) = c.frame.z.unit() else {
                    continue;
                };
                let Some(u) = canonical_axis(z) else {
                    continue;
                };
                let dot = z.dot(u);
                let tan_a = c.half_angle.tan();
                if !tan_a.is_finite() {
                    continue;
                }
                let slope = dot * tan_a;
                let s_orig = c.frame.origin.dot(u);
                let r_at_zero = c.radius - s_orig * slope;
                let p0 = c.frame.origin - u * s_orig;
                let Some(span) = face_axial_span(body, fid, u) else {
                    continue;
                };
                items.push(CoaxFace {
                    idx,
                    axis: u,
                    axis_origin: p0,
                    surface_kind: "cone",
                    sense: face_sense(body, fid),
                    r_at_zero,
                    slope,
                    span,
                    bb: (arr(bb.min), arr(bb.max)),
                });
            }
            _ => {}
        }
    }

    // Group coaxial items sharing axis direction and axis line.
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for (i, it) in items.iter().enumerate() {
        let found = groups.iter().position(|g| {
            let rep = &items[g[0]];
            rep.axis.dot(it.axis).abs() >= 1.0 - 1e-5
                && (rep.axis_origin - it.axis_origin).norm() <= 1e-3
        });
        if let Some(gi) = found {
            groups[gi].push(i);
        } else {
            groups.push(vec![i]);
        }
    }

    let mut stacks = Vec::new();
    for mut g in groups {
        // Sort by axial span before merging so axially split segments merge deterministically.
        g.sort_by(|&a, &b| {
            items[a].span[0]
                .total_cmp(&items[b].span[0])
                .then_with(|| items[a].span[1].total_cmp(&items[b].span[1]))
        });
        let rep = &items[g[0]];
        let u = rep.axis;
        let p0 = rep.axis_origin;

        struct RawSeg {
            face_ids: Vec<usize>,
            surface_kind: &'static str,
            sense: &'static str,
            r_at_zero: f64,
            slope: f64,
            d0: f64,
            d1: f64,
            span: [f64; 2],
            bb: ([f64; 3], [f64; 3]),
        }
        let mut raw_segs: Vec<RawSeg> = Vec::new();
        for &ii in &g {
            let it = &items[ii];
            let s_mid = 0.5 * (it.span[0] + it.span[1]);
            let r_it_mid = (it.r_at_zero + s_mid * it.slope).max(0.0);
            let tol_r = 1e-3 * r_it_mid.max(1.0);
            let merged = raw_segs.iter_mut().find(|seg| {
                if seg.surface_kind != it.surface_kind
                    || seg.sense != it.sense
                    || (seg.slope - it.slope).abs() > 1e-3 * (1.0 + seg.slope.abs())
                    || seg.span[1] < it.span[0] - 1e-3
                    || it.span[1] < seg.span[0] - 1e-3
                {
                    return false;
                }
                let r_seg_mid = (seg.r_at_zero + s_mid * seg.slope).max(0.0);
                (r_seg_mid - r_it_mid).abs() <= tol_r
            });
            if let Some(seg) = merged {
                seg.face_ids.push(it.idx);
                seg.span[0] = seg.span[0].min(it.span[0]);
                seg.span[1] = seg.span[1].max(it.span[1]);
                seg.d0 = 2.0 * (seg.r_at_zero + seg.span[0] * seg.slope).max(0.0);
                seg.d1 = 2.0 * (seg.r_at_zero + seg.span[1] * seg.slope).max(0.0);
                seg.bb = union_bbox(seg.bb, it.bb);
            } else {
                let d0 = 2.0 * (it.r_at_zero + it.span[0] * it.slope).max(0.0);
                let d1 = 2.0 * (it.r_at_zero + it.span[1] * it.slope).max(0.0);
                raw_segs.push(RawSeg {
                    face_ids: vec![it.idx],
                    surface_kind: it.surface_kind,
                    sense: it.sense,
                    r_at_zero: it.r_at_zero,
                    slope: it.slope,
                    d0,
                    d1,
                    span: it.span,
                    bb: it.bb,
                });
            }
        }
        if raw_segs.len() < 2 {
            continue;
        }
        raw_segs.sort_by(|a, b| {
            a.span[0]
                .total_cmp(&b.span[0])
                .then_with(|| a.span[1].total_cmp(&b.span[1]))
        });
        for seg in &mut raw_segs {
            seg.face_ids.sort_unstable();
        }

        let mut stack_bb = raw_segs[0].bb;
        for seg in &raw_segs[1..] {
            stack_bb = union_bbox(stack_bb, seg.bb);
        }
        if let Some((pt, r)) = near
            && bbox_dist_to_point(stack_bb.0, stack_bb.1, pt) > r + 1e-9
        {
            continue;
        }

        let all_concave = raw_segs.iter().all(|s| s.sense == "concave");
        let all_convex = raw_segs.iter().all(|s| s.sense == "convex");
        let kind = if all_concave {
            "bore"
        } else if all_convex {
            "shaft"
        } else {
            "mixed"
        };

        let seg_role = |seg: &RawSeg| -> &'static str {
            if seg.surface_kind == "cylinder" {
                if seg.sense == "concave" {
                    "bore"
                } else {
                    "shaft"
                }
            } else {
                let d_min = seg.d0.min(seg.d1);
                let d_max = seg.d0.max(seg.d1);
                let len = (seg.span[1] - seg.span[0]).abs();
                let deg = ((seg.d1 - seg.d0).abs() * 0.5).atan2(len).to_degrees();
                if d_min < 1e-3 && seg.sense == "concave" {
                    "drill_tip"
                } else if (15.0..=75.0).contains(&deg) && len <= d_max * 0.6 {
                    "chamfer"
                } else {
                    "taper"
                }
            }
        };

        let roles: Vec<&'static str> = raw_segs.iter().map(seg_role).collect();

        // Classify transition between segment k and k+1 (including 2-hop torus+plane shoulders).
        let mut segments = Vec::with_capacity(raw_segs.len());
        for k in 0..raw_segs.len() {
            let transition_to_next = if k + 1 < raw_segs.len() {
                let cur = &raw_segs[k];
                let nxt = &raw_segs[k + 1];
                let cur_set: BTreeSet<usize> = cur.face_ids.iter().copied().collect();
                let nxt_set: BTreeSet<usize> = nxt.face_ids.iter().copied().collect();
                let cur_nbs: BTreeSet<usize> = cur
                    .face_ids
                    .iter()
                    .flat_map(|&fi| adj[fi].iter().map(|&(nb, _, _)| nb))
                    .collect();
                let nxt_nbs: BTreeSet<usize> = nxt
                    .face_ids
                    .iter()
                    .flat_map(|&fi| adj[fi].iter().map(|&(nb, _, _)| nb))
                    .collect();
                let directly_touch = cur_nbs.iter().any(|nb| nxt_set.contains(nb));
                let bridge: Vec<usize> = cur_nbs
                    .intersection(&nxt_nbs)
                    .copied()
                    .filter(|nb| !cur_set.contains(nb) && !nxt_set.contains(nb))
                    .collect();
                let is_perp_plane = |bi: usize| {
                    matches!(&body.face(face_ids[bi]).surface, Surface::Plane(p)
                        if plane_outward_normal(body.face(face_ids[bi]), p)
                            .is_some_and(|n| n.dot(u).abs() >= 1.0 - 1e-3))
                };
                let has_two_hop_fillet = || {
                    cur_nbs.iter().any(|&a| {
                        let a_torus = matches!(body.face(face_ids[a]).surface, Surface::Torus(_));
                        let a_plane = is_perp_plane(a);
                        (a_torus || a_plane)
                            && adj[a].iter().any(|&(b, _, _)| {
                                nxt_nbs.contains(&b)
                                    && ((a_torus && is_perp_plane(b))
                                        || (a_plane
                                            && matches!(
                                                body.face(face_ids[b]).surface,
                                                Surface::Torus(_)
                                            )))
                            })
                    })
                };
                if bridge
                    .iter()
                    .any(|&bi| matches!(body.face(face_ids[bi]).surface, Surface::Torus(_)))
                    || has_two_hop_fillet()
                {
                    Some("fillet")
                } else if bridge.iter().any(|&bi| is_perp_plane(bi)) {
                    Some("step_shoulder")
                } else if directly_touch {
                    if roles[k] == "chamfer" || roles[k + 1] == "chamfer" {
                        Some("chamfer")
                    } else if roles[k] == "taper"
                        || roles[k + 1] == "taper"
                        || roles[k] == "drill_tip"
                        || roles[k + 1] == "drill_tip"
                    {
                        Some("taper")
                    } else {
                        Some("continuous")
                    }
                } else if (nxt.span[0] - cur.span[1]).abs() <= 1e-2 {
                    Some("step_shoulder")
                } else {
                    Some("gap")
                }
            } else {
                None
            };

            let seg = &raw_segs[k];
            segments.push(CoaxialSegment {
                face_ids: seg.face_ids.clone(),
                surface_kind: seg.surface_kind,
                sense: seg.sense,
                diameter_mm: [clean_zero(seg.d0), clean_zero(seg.d1)],
                axial_span_mm: seg.span,
                role: roles[k],
                transition_to_next,
            });
        }

        // Determine whether a bore stack runs through or terminates blind.
        let s_min = raw_segs[0].span[0];
        let (max_seg_idx, s_max) = raw_segs
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.span[1].total_cmp(&b.span[1]))
            .map(|(i, s)| (i, s.span[1]))
            .unwrap();

        let through = if kind == "bore" {
            let end_is_open = |seg: &RawSeg, at_max: bool| -> bool {
                let s_end = if at_max { seg.span[1] } else { seg.span[0] };
                let d_end = if at_max { seg.d1 } else { seg.d0 };
                if seg.surface_kind == "cone" && d_end < 1e-3 {
                    return false;
                }
                let outward_dir = if at_max { u } else { -u };
                let axis_pt = p0 + u * s_end;
                let mut end_nbs: BTreeSet<usize> = BTreeSet::new();
                for &fi in &seg.face_ids {
                    for &(nb, _, _) in &adj[fi] {
                        end_nbs.insert(nb);
                        let nf = body.face(face_ids[nb]);
                        if let Surface::Plane(p) = &nf.surface
                            && let Some(n_out) = plane_outward_normal(nf, p)
                            && n_out.dot(outward_dir) <= -0.99
                            && (p.frame.origin.dot(u) - s_end).abs() <= 1e-2
                            && bbox_dist_to_point(
                                arr(face_bbs[nb].min),
                                arr(face_bbs[nb].max),
                                arr(axis_pt),
                            ) <= 1e-2
                        {
                            return false;
                        }
                    }
                }
                if let Some(r) = rays {
                    let probe = axis_pt + outward_dir * 1e-2;
                    if r.holds(probe) == Some(true) {
                        return false;
                    }
                    // Also detect filleted or spherical blind bottoms: if the end segment
                    // borders a torus/sphere extending into `outward_dir`, cast along the axis
                    // to see if a floor/cap closes the bore within the blend/sphere depth.
                    let has_blend_cap_nb = end_nbs.iter().any(|&nb| {
                        matches!(
                            body.face(face_ids[nb]).surface,
                            Surface::Torus(_) | Surface::Sphere(_)
                        )
                    });
                    if has_blend_cap_nb
                        && let Ok(hits) = r.cast(axis_pt, outward_dir, (1e-4, solid_diag + 1.0))
                        && let Some(first) = hits.into_iter().min_by(|a, b| a.t.total_cmp(&b.t))
                    {
                        let cap_reach = d_end.max(1.0);
                        let is_cap_neighbour = end_nbs.iter().any(|&nb| {
                            face_ids[nb] == first.face
                                || adj[nb]
                                    .iter()
                                    .any(|&(nb2, _, _)| face_ids[nb2] == first.face)
                        });
                        if first.t <= cap_reach && is_cap_neighbour {
                            return false;
                        }
                    }
                }
                true
            };
            Some(end_is_open(&raw_segs[0], false) && end_is_open(&raw_segs[max_seg_idx], true))
        } else {
            None
        };

        stacks.push(CoaxialStack {
            axis_origin_mm: arr(p0 + u * s_min),
            axis: arr(u),
            kind,
            through,
            axial_span_mm: [clean_zero(s_min), clean_zero(s_max)],
            segments,
        });
    }

    stacks.sort_by(|a, b| {
        a.kind
            .cmp(b.kind)
            .then_with(|| a.segments[0].face_ids[0].cmp(&b.segments[0].face_ids[0]))
    });
    stacks
}

fn is_coaxial_cylinder_twin(body: &Brep, fa: FaceId, fb: FaceId) -> bool {
    let (Surface::Cylinder(ca), Surface::Cylinder(cb)) =
        (&body.face(fa).surface, &body.face(fb).surface)
    else {
        return false;
    };
    let (Some(ua), Some(ub)) = (canonical_axis(ca.frame.z), canonical_axis(cb.frame.z)) else {
        return false;
    };
    if ua.dot(ub).abs() < 1.0 - 1e-5 {
        return false;
    }
    let pa = ca.frame.origin - ua * ca.frame.origin.dot(ua);
    let pb = cb.frame.origin - ub * cb.frame.origin.dot(ub);
    (pa - pb).norm() <= 1e-3 && (ca.radius - cb.radius).abs() <= 1e-3 * ca.radius.max(1.0)
}

fn is_coaxial_torus_twin(body: &Brep, fa: FaceId, fb: FaceId) -> bool {
    let (Surface::Torus(ta), Surface::Torus(tb)) = (&body.face(fa).surface, &body.face(fb).surface)
    else {
        return false;
    };
    let (Some(ua), Some(ub)) = (canonical_axis(ta.frame.z), canonical_axis(tb.frame.z)) else {
        return false;
    };
    ua.dot(ub).abs() >= 1.0 - 1e-5
        && (ta.frame.origin - tb.frame.origin).norm() <= 1e-3
        && (ta.major - tb.major).abs() <= 1e-3 * ta.major.max(1.0)
        && (ta.minor - tb.minor).abs() <= 1e-3 * ta.minor.max(1.0)
}

fn analyze_blend_chains(
    body: &Brep,
    face_ids: &[FaceId],
    face_bbs: &[Aabb],
    adj: &[Vec<(usize, bool, Point3)>],
    near: Option<([f64; 3], f64)>,
) -> Vec<BlendChain> {
    // Pre-compute combined angular span for every connected coaxial cylinder group so
    // 180-deg split full bores/bosses carrying a foot/rim fillet are excluded cleanly.
    let mut cyl_group_span: BTreeMap<usize, f64> = BTreeMap::new();
    let mut seen_cyl = BTreeSet::new();
    for (idx, &fid) in face_ids.iter().enumerate() {
        let Surface::Cylinder(c) = &body.face(fid).surface else {
            continue;
        };
        if !c.radius.is_finite() || c.radius <= 1e-6 || !seen_cyl.insert(idx) {
            continue;
        }
        let mut group = vec![idx];
        let mut q = VecDeque::from([idx]);
        while let Some(cur) = q.pop_front() {
            for &(nb, _, _) in &adj[cur] {
                if !seen_cyl.contains(&nb) && is_coaxial_cylinder_twin(body, fid, face_ids[nb]) {
                    seen_cyl.insert(nb);
                    group.push(nb);
                    q.push_back(nb);
                }
            }
        }
        let group_fids: Vec<FaceId> = group.iter().map(|&i| face_ids[i]).collect();
        let span = coaxial_group_angular_span(body, &group_fids, &c.frame);
        for i in group {
            cyl_group_span.insert(i, span);
        }
    }

    struct BlendCand {
        radius: f64,
        sense: &'static str,
    }
    let mut cands: BTreeMap<usize, BlendCand> = BTreeMap::new();
    for (idx, &fid) in face_ids.iter().enumerate() {
        let face = body.face(fid);
        match &face.surface {
            Surface::Torus(t) if t.minor.is_finite() && t.minor > 1e-6 => {
                // Exclude standalone split torus solids whose only smooth neighbour is their twin.
                let has_primary_smooth = adj[idx].iter().any(|&(nb, smooth, _)| {
                    smooth && !is_coaxial_torus_twin(body, fid, face_ids[nb])
                });
                if has_primary_smooth {
                    cands.insert(
                        idx,
                        BlendCand {
                            radius: t.minor,
                            sense: face_sense(body, fid),
                        },
                    );
                }
            }
            Surface::Cylinder(c) if c.radius.is_finite() && c.radius > 1e-6 => {
                let span = cyl_group_span
                    .get(&idx)
                    .copied()
                    .unwrap_or(std::f64::consts::TAU);
                let has_primary_tangent = adj[idx].iter().any(|&(nb, smooth, _)| {
                    smooth && !is_coaxial_cylinder_twin(body, fid, face_ids[nb])
                });
                if span <= 195.0_f64.to_radians() && has_primary_tangent {
                    cands.insert(
                        idx,
                        BlendCand {
                            radius: c.radius,
                            sense: face_sense(body, fid),
                        },
                    );
                }
            }
            _ => {}
        }
    }

    let mut visited = BTreeSet::new();
    let mut chains = Vec::new();
    for (&start, cand) in &cands {
        if !visited.insert(start) {
            continue;
        }
        let seed_r = cand.radius;
        let mut comp = Vec::new();
        let mut queue = VecDeque::new();
        queue.push_back(start);
        while let Some(cur) = queue.pop_front() {
            comp.push(cur);
            for &(nb, smooth, _) in &adj[cur] {
                if !smooth || visited.contains(&nb) {
                    continue;
                }
                if let Some(nc) = cands.get(&nb)
                    && nc.sense == cand.sense
                    && (nc.radius - seed_r).abs() <= 1e-3 * seed_r.max(nc.radius).max(1.0)
                {
                    visited.insert(nb);
                    queue.push_back(nb);
                }
            }
        }
        comp.sort_unstable();
        let comp_set: BTreeSet<usize> = comp.iter().copied().collect();

        let mut radius_sum = 0.0;
        let mut bb = (arr(face_bbs[comp[0]].min), arr(face_bbs[comp[0]].max));
        let mut total_area = 0.0;
        let mut centroid_acc = Vec3::ZERO;
        let mut normal_acc = Vec3::ZERO;
        let mut adjacent = BTreeSet::new();

        for &fi in &comp {
            radius_sum += cands[&fi].radius;
            bb = union_bbox(bb, (arr(face_bbs[fi].min), arr(face_bbs[fi].max)));
            let area = measure::face_area(body, face_ids[fi]).max(1e-9);
            let samples: Vec<_> = measure::face_samples(body, face_ids[fi], 4)
                .into_iter()
                .filter(|&(pt, n_out)| is_finite_vec(pt) && is_finite_vec(n_out))
                .collect();
            if !samples.is_empty() {
                let w = area / samples.len() as f64;
                for (pt, n_out) in samples {
                    centroid_acc += pt * w;
                    normal_acc += n_out * w;
                }
                total_area += area;
            } else {
                let c_pt = measure::face_centroid(body, face_ids[fi]);
                if is_finite_vec(c_pt) {
                    centroid_acc += c_pt * area;
                    total_area += area;
                }
            }
            for &(nb, _, _) in &adj[fi] {
                if !comp_set.contains(&nb) {
                    adjacent.insert(nb);
                }
            }
        }

        if let Some((pt, r)) = near
            && bbox_dist_to_point(bb.0, bb.1, pt) > r + 1e-9
        {
            continue;
        }

        let centroid = if total_area > 0.0 {
            arr(centroid_acc * (1.0 / total_area))
        } else {
            std::array::from_fn(|k| clean_zero(0.5 * (bb.0[k] + bb.1[k])))
        };
        let side_normal = if total_area > 0.0 {
            let mean_n = normal_acc * (1.0 / total_area);
            (mean_n.norm() >= 0.05).then(|| arr(mean_n.unit().unwrap_or(mean_n)))
        } else {
            None
        };

        chains.push(BlendChain {
            radius_mm: clean_zero(radius_sum / comp.len() as f64),
            sense: cand.sense,
            face_ids: comp,
            bbox_min_mm: bb.0,
            bbox_max_mm: bb.1,
            centroid_mm: centroid,
            side_normal,
            adjacent_face_ids: adjacent.into_iter().collect(),
        });
    }

    chains.sort_by(|a, b| {
        a.sense
            .cmp(b.sense)
            .then_with(|| a.radius_mm.total_cmp(&b.radius_mm))
            .then_with(|| a.face_ids[0].cmp(&b.face_ids[0]))
    });
    chains
}

/// Find neighbours bordering only the **outer** loop of planar face `fid` (the loop with
/// largest bounding-box diagonal), excluding inner boss/hole loops so a raised boss on an
/// exterior face is never mistaken for a concave pocket wall.
fn outer_loop_neighbours(
    body: &Brep,
    fid: FaceId,
    face_index: &BTreeMap<FaceId, usize>,
) -> Vec<(usize, Point3)> {
    let face = body.face(fid);
    if face.loops.is_empty() {
        return Vec::new();
    }
    let outer_lp = if face.loops.len() == 1 {
        face.loops[0]
    } else {
        *face
            .loops
            .iter()
            .max_by(|&&la, &&lb| {
                let diag = |lp| {
                    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
                    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                    for &co in &body.lp(lp).coedges {
                        let e = body.edge(body.coedge(co).edge);
                        if let Some(c) = &e.curve {
                            let (t0, t1) = e.range;
                            for k in 0..=4 {
                                let p = c.eval(t0 + (t1 - t0) * (k as f64 / 4.0));
                                if is_finite_vec(p) {
                                    lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                                    hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
                                }
                            }
                        }
                    }
                    let d = (hi - lo).norm();
                    if d.is_finite() { d } else { -1.0 }
                };
                diag(la).total_cmp(&diag(lb))
            })
            .unwrap()
    };

    let mut out = Vec::new();
    for &co_id in &body.lp(outer_lp).coedges {
        let eid = body.coedge(co_id).edge;
        let edge = body.edge(eid);
        if edge.is_degenerate() {
            continue;
        }
        let Some(curve) = &edge.curve else {
            continue;
        };
        let uses = body.edge_uses(eid);
        if uses.len() != 2 {
            continue;
        }
        let other_f = if body.coedge_face(uses[0]) == fid {
            body.coedge_face(uses[1])
        } else {
            body.coedge_face(uses[0])
        };
        if other_f == fid {
            continue;
        }
        let Some(&nb_idx) = face_index.get(&other_f) else {
            continue;
        };
        let (t0, t1) = edge.range;
        let mid = curve.eval(0.5 * (t0 + t1));
        if is_finite_vec(mid) {
            out.push((nb_idx, mid));
        }
    }
    out
}

struct PlaneInfo {
    idx: usize,
    fid: FaceId,
    origin: Point3,
    normal: Vec3,
    offset: f64,
    bb: Aabb,
    has_concave_wall: bool,
    has_convex_wall: bool,
}

fn analyze_cavity_pairings(
    body: &Brep,
    face_ids: &[FaceId],
    face_bbs: &[Aabb],
    face_index: &BTreeMap<FaceId, usize>,
    rays: Option<&Rays<'_>>,
    near: Option<([f64; 3], f64)>,
) -> Vec<CavityPairing> {
    let Some(rays) = rays else {
        return Vec::new();
    };
    let solid_bb = measure::bbox(body);
    let diag = (solid_bb.max - solid_bb.min).norm();
    if !diag.is_finite() || diag <= 1e-6 {
        return Vec::new();
    }

    let mut planes: BTreeMap<usize, PlaneInfo> = BTreeMap::new();
    for (idx, &fid) in face_ids.iter().enumerate() {
        let face = body.face(fid);
        let Surface::Plane(p) = &face.surface else {
            continue;
        };
        let Some(n) = plane_outward_normal(face, p) else {
            continue;
        };
        if !is_finite_vec(p.frame.origin) {
            continue;
        }
        let offset = p.frame.origin.dot(n);
        let mut has_concave_wall = false;
        let mut has_convex_wall = false;
        // Inspect every outer-loop neighbour including smooth fillets: coplanar splits have
        // zero height relative to `n`, concave floor fillets extend into `+n`, and convex
        // rim rounds extend into `-n`.
        for (nb, mid) in outer_loop_neighbours(body, fid, face_index) {
            let nb_fid = face_ids[nb];
            let mut max_above = 0.0_f64;
            let mut max_below = 0.0_f64;
            let samples = measure::face_samples(body, nb_fid, 2);
            for (pt, _) in samples {
                if !is_finite_vec(pt) {
                    continue;
                }
                let h = (pt - mid).dot(n);
                max_above = max_above.max(h);
                max_below = max_below.min(h);
            }
            if max_above == 0.0 && max_below == 0.0 {
                let c = measure::face_centroid(body, nb_fid);
                if is_finite_vec(c) {
                    let h = (c - mid).dot(n);
                    max_above = max_above.max(h);
                    max_below = max_below.min(h);
                }
            }
            if max_above > 1e-4 {
                has_concave_wall = true;
            }
            if max_below < -1e-4 {
                has_convex_wall = true;
            }
        }
        planes.insert(
            idx,
            PlaneInfo {
                idx,
                fid,
                origin: p.frame.origin,
                normal: n,
                offset,
                bb: face_bbs[idx],
                has_concave_wall,
                has_convex_wall,
            },
        );
    }

    let mut pairings: Vec<CavityPairing> = Vec::new();
    let mut seen_pairs: BTreeSet<(usize, usize)> = BTreeSet::new();

    for inner in planes.values() {
        if !inner.has_concave_wall {
            continue;
        }
        let mut probes: Vec<Point3> = measure::face_samples(body, inner.fid, 4)
            .into_iter()
            .map(|(p, _)| p)
            .filter(|&p| is_finite_vec(p))
            .collect();
        let c = measure::face_centroid(body, inner.fid);
        if is_finite_vec(c) {
            probes.push(c);
        }
        let dir = -inner.normal;
        let mut hits_for_inner: BTreeMap<usize, Vec<Point3>> = BTreeMap::new();
        for pt in probes {
            let Ok(hits) = rays.cast(pt, dir, (1e-4, diag + 1.0)) else {
                continue;
            };
            let Some(first) = hits.into_iter().min_by(|a, b| a.t.total_cmp(&b.t)) else {
                continue;
            };
            let Some(&outer_idx) = face_index.get(&first.face) else {
                continue;
            };
            let Some(outer) = planes.get(&outer_idx) else {
                continue;
            };
            if outer.normal.dot(inner.normal) <= -1.0 + 1e-4 {
                hits_for_inner.entry(outer_idx).or_default().push(pt);
            }
        }

        for (outer_idx, hit_pts) in hits_for_inner {
            let mut outer = &planes[&outer_idx];
            let mut inner_ref = inner;
            let both_interior = outer.has_concave_wall && inner_ref.has_concave_wall;
            let pair_key = if both_interior {
                let lo = outer.idx.min(inner_ref.idx);
                let hi = outer.idx.max(inner_ref.idx);
                if outer.idx > inner_ref.idx {
                    std::mem::swap(&mut outer, &mut inner_ref);
                }
                (lo, hi)
            } else {
                (outer.idx, inner_ref.idx)
            };
            if !seen_pairs.insert(pair_key) {
                continue;
            }
            let n = outer.normal;
            let outer_off = outer.offset;
            let inner_off = inner_ref.origin.dot(n);
            let thickness = outer_off - inner_off;
            if thickness <= 1e-3 || !thickness.is_finite() {
                continue;
            }

            // For axis-aligned normals intersect the two face bboxes on the transverse axes
            // and span `[inner, outer]` along the normal axis; for tilted/oblique normals take
            // the full 3D hull of `(p, p + n * thickness)` across all verified ray hits so no
            // axis is ever clipped inconsistently.
            let axis_aligned = n.x.abs().max(n.y.abs()).max(n.z.abs()) > 0.99;
            let (ov_min, ov_max) = if axis_aligned {
                let mut lo = [
                    outer.bb.min.x.max(inner_ref.bb.min.x),
                    outer.bb.min.y.max(inner_ref.bb.min.y),
                    outer.bb.min.z.max(inner_ref.bb.min.z),
                ];
                let mut hi = [
                    outer.bb.max.x.min(inner_ref.bb.max.x),
                    outer.bb.max.y.min(inner_ref.bb.max.y),
                    outer.bb.max.z.min(inner_ref.bb.max.z),
                ];
                let normal_axis = if n.x.abs() > 0.99 {
                    0
                } else if n.y.abs() > 0.99 {
                    1
                } else {
                    2
                };
                let o_min = [outer.bb.min.x, outer.bb.min.y, outer.bb.min.z][normal_axis];
                let o_max = [outer.bb.max.x, outer.bb.max.y, outer.bb.max.z][normal_axis];
                let i_min =
                    [inner_ref.bb.min.x, inner_ref.bb.min.y, inner_ref.bb.min.z][normal_axis];
                let i_max =
                    [inner_ref.bb.max.x, inner_ref.bb.max.y, inner_ref.bb.max.z][normal_axis];
                lo[normal_axis] = o_min.min(o_max).min(i_min).min(i_max);
                hi[normal_axis] = o_min.max(o_max).max(i_min).max(i_max);
                for k in 0..3 {
                    if lo[k] > hi[k] {
                        lo[k] = hi[k];
                    }
                }
                (lo, hi)
            } else {
                let mut lo = [f64::INFINITY; 3];
                let mut hi = [f64::NEG_INFINITY; 3];
                let ray_dir = if both_interior && inner.idx != inner_ref.idx {
                    -n
                } else {
                    n
                };
                for p in &hit_pts {
                    let q = *p + ray_dir * thickness;
                    for pt in [*p, q] {
                        let a = [pt.x, pt.y, pt.z];
                        for k in 0..3 {
                            lo[k] = lo[k].min(a[k]);
                            hi[k] = hi[k].max(a[k]);
                        }
                    }
                }
                (lo, hi)
            };

            if let Some((pt, r)) = near
                && bbox_dist_to_point(ov_min, ov_max, pt) > r + 1e-9
            {
                continue;
            }

            let outer_kind = if outer.has_concave_wall {
                "interior_face"
            } else {
                let sits_proud = outer.has_convex_wall
                    && planes.values().any(|other| {
                        other.idx != outer.idx
                            && !other.has_concave_wall
                            && other.has_convex_wall
                            && other.normal.dot(outer.normal) >= 1.0 - 1e-4
                            && other.offset < outer.offset - 1e-3
                    });
                if sits_proud {
                    "boss_cap"
                } else {
                    "exterior_face"
                }
            };
            let inner_kind = if inner_ref.normal.z < -0.5 {
                "cavity_ceiling"
            } else if inner_ref.normal.z > 0.5 {
                "pocket_floor"
            } else {
                "cavity_wall"
            };

            pairings.push(CavityPairing {
                axis_normal: arr(n),
                outer_face_id: outer.idx,
                inner_face_id: inner_ref.idx,
                outer_offset_mm: clean_zero(outer_off),
                inner_offset_mm: clean_zero(inner_off),
                cap_thickness_mm: clean_zero(thickness),
                overlap_bbox_min_mm: ov_min.map(clean_zero),
                overlap_bbox_max_mm: ov_max.map(clean_zero),
                outer_kind,
                inner_kind,
            });
        }
    }

    pairings.sort_by(|a, b| {
        a.cap_thickness_mm
            .total_cmp(&b.cap_thickness_mm)
            .then_with(|| a.outer_face_id.cmp(&b.outer_face_id))
            .then_with(|| a.inner_face_id.cmp(&b.inner_face_id))
    });
    pairings
}

/// Analyze coaxial stacks, tangent blend chains, and boss/cavity wall pairings on `body`.
pub(crate) fn analyze_brep(
    body: &Brep,
    want_stacks: bool,
    want_blends: bool,
    want_cavities: bool,
    near: Option<([f64; 3], f64)>,
) -> StructuralAnalysis {
    if (!want_stacks && !want_blends && !want_cavities) || body.face_count() == 0 {
        return StructuralAnalysis::default();
    }
    if let Some((pt, r)) = near
        && (!pt.iter().all(|v| v.is_finite()) || !r.is_finite() || r < 0.0)
    {
        return StructuralAnalysis::default();
    }
    let face_ids: Vec<FaceId> = body.face_ids().collect();
    let face_index: BTreeMap<FaceId, usize> = face_ids
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();
    let face_bbs: Vec<Aabb> = face_ids
        .iter()
        .map(|&fid| measure::face_bbox(body, fid))
        .collect();
    let adj = build_face_adjacency(body, &face_index);
    let rays = (want_stacks || want_cavities)
        .then(|| Rays::new(body).ok())
        .flatten();

    let coaxial_stacks = if want_stacks {
        analyze_coaxial_stacks(body, &face_ids, &face_bbs, &adj, rays.as_ref(), near)
    } else {
        Vec::new()
    };
    let blend_chains = if want_blends {
        analyze_blend_chains(body, &face_ids, &face_bbs, &adj, near)
    } else {
        Vec::new()
    };
    let cavity_pairings = if want_cavities {
        analyze_cavity_pairings(body, &face_ids, &face_bbs, &face_index, rays.as_ref(), near)
    } else {
        Vec::new()
    };

    StructuralAnalysis {
        coaxial_stacks,
        blend_chains,
        cavity_pairings,
    }
}
