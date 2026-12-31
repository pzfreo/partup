//! Enclosed liquid capacity measurement for `check capacity(<face>) >= <volume>`.
//!
//! Given a closed B-rep solid and a planar rim face (origin and outward rim normal),
//! computes the enclosed fluid volume (in mm³) that can be held below the rim plane:
//! - Integrates exact cross-sectional cavity areas via Gauss-Legendre quadrature across
//!   horizontal-face slabs so prismatic/conical vessels are exact and curved/filleted
//!   vessels stay well within 0.1%.
//! - Tracks 3D vertical connectivity of 2D cavity components so internal fins/bosses
//!   reduce capacity, pour-spout notches naturally cap the fill line, bottom drain holes
//!   and open through-tubes drain to 0, and sealed internal bubbles are excluded.

use crate::ir::{FaceTarget, Model, Motion, Operation};
use crate::{Error, Result};
use springrep::geom::Surface;
use springrep::math::Vec3;
use springrep::mesh;
use springrep::topo::Brep;
use std::collections::{BTreeMap, HashMap};

/// Measured enclosed liquid capacity below a planar rim face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct CapacityMeasurement {
    pub(crate) volume_mm3: f64,
}

fn plane_outward_normal(face: &springrep::topo::Face) -> Option<(Vec3, Vec3)> {
    let Surface::Plane(p) = &face.surface else {
        return None;
    };
    let n = if face.reversed { -p.frame.z } else { p.frame.z };
    Some((p.frame.origin, n.unit()?))
}

fn cardinal_dir(n: Vec3) -> Option<&'static str> {
    let parallel = 1. - 1e-12;
    if n.x.abs() > parallel {
        Some(if n.x > 0. { "right" } else { "left" })
    } else if n.y.abs() > parallel {
        Some(if n.y > 0. { "back" } else { "front" })
    } else if n.z.abs() > parallel {
        Some(if n.z > 0. { "top" } else { "bottom" })
    } else {
        None
    }
}

fn resolve_rim_plane(
    brep: &Brep,
    model: &Model,
    target: &FaceTarget,
    current_body: &str,
) -> Result<(Vec3, Vec3)> {
    match target {
        FaceTarget::Near { .. } => {
            let id = crate::step::select::resolve_face_id(brep, "capacity", target, current_body)?;
            plane_outward_normal(brep.face(id))
                .ok_or_else(|| Error::model("capacity target face must be planar"))
        }
        FaceTarget::Named { feature, role } => {
            let mut matched = Vec::new();
            for id in brep.face_ids() {
                let face = brep.face(id);
                let plane_info = plane_outward_normal(face);
                let orientation = plane_info.and_then(|(_, n)| cardinal_dir(n));
                let hit = face.names.iter().any(|n| {
                    if n.feature != *feature {
                        return false;
                    }
                    match role.as_str() {
                        "start" | "end" => n.face == *role,
                        "top" => {
                            orientation == Some("top") || (orientation.is_none() && n.face == "end")
                        }
                        "bottom" => {
                            orientation == Some("bottom")
                                || (orientation.is_none() && n.face == "start")
                        }
                        r => orientation == Some(r) || n.face == r,
                    }
                });
                if hit {
                    let Some(info) = plane_info else {
                        return Err(Error::model(format!(
                            "capacity target {feature}.{role} must be planar"
                        )));
                    };
                    matched.push(info);
                }
            }
            if !matched.is_empty() {
                let is_cardinal = matches!(
                    role.as_str(),
                    "top" | "bottom" | "left" | "right" | "front" | "back"
                );
                if is_cardinal {
                    // For a cardinal role (e.g. `cup.top` on a revolved vessel that also has
                    // an upward-facing inner floor), select the extreme rim plane along `n`.
                    let n0 = matched[0].1;
                    if matched.iter().all(|&(_, ni)| ni.dot(n0) > 1. - 1e-6) {
                        let best = matched
                            .iter()
                            .copied()
                            .max_by(|a, b| a.0.dot(n0).total_cmp(&b.0.dot(n0)))
                            .unwrap();
                        return Ok(best);
                    }
                }
                let (o0, n0) = matched[0];
                for &(oi, ni) in &matched[1..] {
                    if ni.dot(n0) < 1. - 1e-6 || (oi - o0).dot(n0).abs() > 1e-4 {
                        return Err(Error::model(format!(
                            "ambiguous non-coplanar capacity target {feature}.{role}"
                        )));
                    }
                }
                return Ok((o0, n0));
            }

            // If a `shell(open: feature.role, ...)` consumed the original cap face and
            // replaced it with a shell-owned rim face, recover the cap plane from the
            // originating sweep/loft and verify a coplanar rim face survives on the solid.
            if let Some(plane) = recover_shell_opened_cap_plane(brep, model, feature, role) {
                return Ok(plane);
            }

            Err(Error::model(format!(
                "capacity: missing planar face {feature}.{role}"
            )))
        }
        _ => Err(Error::model("unsupported capacity face target")),
    }
}

fn sweep_cap_normals(sweep: &crate::ir::SweepFeature) -> Option<(Vec3, Vec3)> {
    let from_arr = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    match &sweep.motion {
        Motion::Linear
        | Motion::Draft {
            placement: None, ..
        } => {
            let end_n = from_arr(sweep.plane.world([0., 0.], 1.)).unit()?;
            Some((-end_n, end_n))
        }
        Motion::Placed(f) => {
            let end_n = from_arr(f.z).unit()?;
            Some((-end_n, end_n))
        }
        Motion::Draft {
            placement: Some(f), ..
        } => {
            let end_n = from_arr(f.z).unit()?;
            Some((-end_n, end_n))
        }
        Motion::Loft { sections } if sections.len() >= 2 => {
            let delta = sections.last().unwrap().0 - sections.first().unwrap().0;
            let sign = if delta < 0. { -1. } else { 1. };
            let end_n = from_arr(sweep.plane.world([0., 0.], sign)).unit()?;
            Some((-end_n, end_n))
        }
        Motion::PlacedLoft { sections } if sections.len() >= 2 => {
            let f0 = &sections.first().unwrap().0;
            let f1 = &sections.last().unwrap().0;
            let z0 = from_arr(f0.z).unit()?;
            let z1 = from_arr(f1.z).unit()?;
            let delta = from_arr(f1.origin) - from_arr(f0.origin);
            let sign = if delta.dot(z1) < 0. { -1. } else { 1. };
            Some((-z0 * sign, z1 * sign))
        }
        _ => None,
    }
}

fn cap_role_matches(cap: &str, role: &str, cap_normals: Option<(Vec3, Vec3)>) -> bool {
    if cap == role {
        return true;
    }
    if let Some((start_n, end_n)) = cap_normals {
        let start_card = cardinal_dir(start_n);
        let end_card = cardinal_dir(end_n);
        let same_end =
            (cap == "end" && end_card == Some(role)) || (role == "end" && end_card == Some(cap));
        let same_start = (cap == "start" && start_card == Some(role))
            || (role == "start" && start_card == Some(cap));
        if same_end || same_start {
            return true;
        }
    }
    false
}

fn recover_shell_opened_cap_plane(
    brep: &Brep,
    model: &Model,
    feature: &str,
    role: &str,
) -> Option<(Vec3, Vec3)> {
    let sweep = model.sweeps().find(|s| s.feature == feature);
    let cap_normals = sweep.and_then(sweep_cap_normals);

    let shell_name = model.following.iter().rev().find_map(|op| match op {
        Operation::Shell { name, caps, .. }
            if caps
                .iter()
                .any(|(f, c)| f == feature && cap_role_matches(c, role, cap_normals)) =>
        {
            Some(name.as_str())
        }
        _ => None,
    })?;

    // 1. Check analytical cap plane for linear, placed, drafted, and lofted sweeps.
    if let (Some(sweep), Some((start_n, end_n))) = (sweep, cap_normals) {
        let end_card = cardinal_dir(end_n);
        let start_card = cardinal_dir(start_n);
        let high = if role == "end" || end_card == Some(role) {
            Some(true)
        } else if role == "start" || start_card == Some(role) {
            Some(false)
        } else {
            None
        };
        let cap_plane = high.and_then(|is_end| {
            let n = if is_end { end_n } else { start_n };
            let from_arr = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
            match &sweep.motion {
                Motion::Linear
                | Motion::Draft {
                    placement: None, ..
                } => {
                    let w = sweep.base + if is_end { sweep.height } else { 0. };
                    let o = from_arr(sweep.plane.world([0., 0.], w));
                    Some((o, n))
                }
                Motion::Placed(f) => {
                    let w = sweep.base + if is_end { sweep.height } else { 0. };
                    let z = from_arr(f.z).unit()?;
                    let o = from_arr(f.origin) + z * w;
                    Some((o, n))
                }
                Motion::Draft {
                    placement: Some(f), ..
                } => {
                    let w = sweep.base + if is_end { sweep.height } else { 0. };
                    let z = from_arr(f.z).unit()?;
                    let o = from_arr(f.origin) + z * w;
                    Some((o, n))
                }
                Motion::Loft { sections } if sections.len() >= 2 => {
                    let w = if is_end {
                        sections.last().unwrap().0
                    } else {
                        sections.first().unwrap().0
                    };
                    let o = from_arr(sweep.plane.world([0., 0.], w));
                    Some((o, n))
                }
                Motion::PlacedLoft { sections } if sections.len() >= 2 => {
                    let f = if is_end {
                        &sections.last().unwrap().0
                    } else {
                        &sections.first().unwrap().0
                    };
                    Some((from_arr(f.origin), n))
                }
                _ => None,
            }
        });
        if let Some((o, n)) = cap_plane {
            // Confirm a planar rim face lies on this plane with matching outward normal.
            let has_rim = brep.face_ids().any(|id| {
                plane_outward_normal(brep.face(id)).is_some_and(|(fo, fn_)| {
                    fn_.dot(n) > 1. - 1e-6 && (fo - o).dot(n).abs() <= 1e-4
                })
            });
            if has_rim {
                return Some((o, n));
            }
        }
    }

    // 2. B-rep rim-face fallback for any cardinal opening (`top`, `bottom`, `left`, `right`,
    //    `front`, `back`) — handles `Motion::Revolve + shell`, lateral wall openings, etc.
    if matches!(role, "top" | "bottom" | "left" | "right" | "front" | "back") {
        let best_rim = brep
            .face_ids()
            .filter_map(|id| {
                let face = brep.face(id);
                if !face.names.iter().any(|n| n.feature == shell_name) {
                    return None;
                }
                let (fo, fn_) = plane_outward_normal(face)?;
                (cardinal_dir(fn_) == Some(role)).then_some((fo, fn_))
            })
            .max_by(|a, b| a.0.dot(a.1).total_cmp(&b.0.dot(b.1)));
        if let Some(rim) = best_rim {
            return Some(rim);
        }
    }

    // 3. Fall back to recorded topology plane if present.
    let key = format!("{feature}.{role}");
    if let Some(f) = model.topology.planes.get(&key) {
        let o = Vec3::new(f.origin[0], f.origin[1], f.origin[2]);
        let n = Vec3::new(f.z[0], f.z[1], f.z[2]).unit()?;
        return Some((o, n));
    }

    None
}

fn orthonormal_basis(n: Vec3) -> (Vec3, Vec3) {
    let helper = if n.x.abs() < 0.9 {
        Vec3::new(1., 0., 0.)
    } else {
        Vec3::new(0., 1., 0.)
    };
    let e1 = n.cross(helper).unit().expect("non-parallel helper");
    let e2 = n.cross(e1).unit().expect("orthonormal e2");
    // Ensure e1 × e2 = +n.
    if e1.cross(e2).dot(n) >= 0. {
        (e1, e2)
    } else {
        (e2, e1)
    }
}

fn tessellate_for_capacity(brep: &Brep) -> Result<(Vec<Vec3>, Vec<[u32; 3]>)> {
    let bb = springrep::measure::bbox(brep);
    let span = (bb.max - bb.min).norm().max(1.0);
    // Fine angular tolerance (~3.4 deg) keeps circular cross-sections within < 0.06% of exact area.
    if let Ok(m) = mesh::tessellate(brep, &mesh::MeshOptions::new(span / 6000., 0.06))
        && !m.triangles.is_empty()
    {
        return Ok((m.positions, m.triangles));
    }
    let preview = crate::render::tessellate_body_with_fallback(brep)?;
    Ok(preview.into_raw_mesh())
}

#[derive(Clone)]
struct LocalTri {
    verts: [[f64; 3]; 3],
    vids: [u32; 3],
    w_min: f64,
    w_max: f64,
    horizontal_w: Option<f64>,
}

fn weld_and_transform(
    positions: &[Vec3],
    triangles: &[[u32; 3]],
    origin: Vec3,
    e1: Vec3,
    e2: Vec3,
    n: Vec3,
) -> (Vec<LocalTri>, f64, f64) {
    let mut grid = HashMap::<(i64, i64, i64), u32>::with_capacity(positions.len());
    let mut canonical = Vec::with_capacity(positions.len());
    let mut local_pos = Vec::with_capacity(positions.len());
    let scale = 1e6;

    for &p in positions {
        let d = p - origin;
        let lp = [d.dot(e1), d.dot(e2), d.dot(n)];
        let key = (
            (lp[0] * scale).round() as i64,
            (lp[1] * scale).round() as i64,
            (lp[2] * scale).round() as i64,
        );
        let vid = *grid.entry(key).or_insert_with(|| {
            let id = local_pos.len() as u32;
            local_pos.push(lp);
            id
        });
        canonical.push(vid);
    }

    let mut w_min = f64::INFINITY;
    let mut w_max = f64::NEG_INFINITY;
    let mut tris = Vec::with_capacity(triangles.len());
    for &[i0, i1, i2] in triangles {
        let vids = [
            canonical[i0 as usize],
            canonical[i1 as usize],
            canonical[i2 as usize],
        ];
        if vids[0] == vids[1] || vids[1] == vids[2] || vids[2] == vids[0] {
            continue;
        }
        let v0 = local_pos[vids[0] as usize];
        let v1 = local_pos[vids[1] as usize];
        let v2 = local_pos[vids[2] as usize];
        let lo = v0[2].min(v1[2]).min(v2[2]);
        let hi = v0[2].max(v1[2]).max(v2[2]);
        w_min = w_min.min(lo);
        w_max = w_max.max(hi);

        let a = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
        let b = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
        let cx = a[1] * b[2] - a[2] * b[1];
        let cy = a[2] * b[0] - a[0] * b[2];
        let cz = a[0] * b[1] - a[1] * b[0];
        let norm = (cx * cx + cy * cy + cz * cz).sqrt();
        let horizontal_w = if norm > 1e-12 && (cz.abs() / norm) > 0.999 {
            Some((v0[2] + v1[2] + v2[2]) / 3.0)
        } else {
            None
        };
        tris.push(LocalTri {
            verts: [v0, v1, v2],
            vids,
            w_min: lo,
            w_max: hi,
            horizontal_w,
        });
    }
    (tris, w_min, w_max)
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct EdgeKey(u32, u32);

impl EdgeKey {
    fn new(a: u32, b: u32) -> Self {
        if a < b { Self(a, b) } else { Self(b, a) }
    }
}

struct Loop2D {
    pts: Vec<[f64; 2]>,
    signed_area: f64,
    bbox: [f64; 4], // [min_x, min_y, max_x, max_y]
    depth: usize,
    parent: Option<usize>,
}

struct VoidRegion {
    outer: usize,
    islands: Vec<usize>,
    net_area: f64,
    bbox: [f64; 4],
    samples: Vec<[f64; 2]>,
}

struct Slice2D {
    loops: Vec<Loop2D>,
    voids: Vec<VoidRegion>,
}

fn loop_signed_area(pts: &[[f64; 2]]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += a[0] * b[1] - a[1] * b[0];
    }
    0.5 * sum
}

fn loop_bbox(pts: &[[f64; 2]]) -> [f64; 4] {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &[x, y] in pts {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    }
    [min_x, min_y, max_x, max_y]
}

fn bbox_contains(bb: [f64; 4], p: [f64; 2]) -> bool {
    p[0] >= bb[0] - 1e-9 && p[0] <= bb[2] + 1e-9 && p[1] >= bb[1] - 1e-9 && p[1] <= bb[3] + 1e-9
}

fn bbox_overlaps(a: [f64; 4], b: [f64; 4]) -> bool {
    a[0] <= b[2] + 1e-7 && a[2] >= b[0] - 1e-7 && a[1] <= b[3] + 1e-7 && a[3] >= b[1] - 1e-7
}

fn point_in_poly(p: [f64; 2], pts: &[[f64; 2]]) -> bool {
    let n = pts.len();
    let mut inside = false;
    let [px, py] = p;
    let mut j = n - 1;
    for i in 0..n {
        let [xi, yi] = pts[i];
        let [xj, yj] = pts[j];
        if (yi > py) != (yj > py) {
            let x_int = xi + (py - yi) * (xj - xi) / (yj - yi);
            if px < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

impl Slice2D {
    fn point_in_solid(&self, p: [f64; 2]) -> bool {
        let mut count = 0usize;
        for lp in &self.loops {
            if bbox_contains(lp.bbox, p) && point_in_poly(p, &lp.pts) {
                count += 1;
            }
        }
        count % 2 == 1
    }

    fn point_in_void(&self, void_idx: usize, p: [f64; 2]) -> bool {
        let v = &self.voids[void_idx];
        if !bbox_contains(v.bbox, p) || !point_in_poly(p, &self.loops[v.outer].pts) {
            return false;
        }
        for &isl in &v.islands {
            let il = &self.loops[isl];
            if bbox_contains(il.bbox, p) && point_in_poly(p, &il.pts) {
                return false;
            }
        }
        true
    }
}

fn find_void_samples(outer: &Loop2D, islands: &[usize], loops: &[Loop2D]) -> Vec<[f64; 2]> {
    let inside_void = |p: [f64; 2]| -> bool {
        if !point_in_poly(p, &outer.pts) {
            return false;
        }
        for &isl in islands {
            if bbox_contains(loops[isl].bbox, p) && point_in_poly(p, &loops[isl].pts) {
                return false;
            }
        }
        true
    };

    let mut samples = Vec::new();
    // Try centroid of outer loop first.
    let n = outer.pts.len() as f64;
    if n > 0.0 {
        let cx = outer.pts.iter().map(|p| p[0]).sum::<f64>() / n;
        let cy = outer.pts.iter().map(|p| p[1]).sum::<f64>() / n;
        if inside_void([cx, cy]) {
            samples.push([cx, cy]);
        }
    }

    // Horizontal scanlines at several y fractions find guaranteed interior points even for
    // annular, C-shaped, or multi-island cavities.
    let [_, y_min, _, y_max] = outer.bbox;
    let h = y_max - y_min;
    if h > 1e-9 {
        let fracs = [0.5, 0.25, 0.75, 0.15, 0.85, 0.37, 0.63];
        let mut xs = Vec::new();
        for frac in fracs {
            let y = y_min + h * frac;
            xs.clear();
            let collect_crossings = |pts: &[[f64; 2]], out: &mut Vec<f64>| {
                let m = pts.len();
                for i in 0..m {
                    let a = pts[i];
                    let b = pts[(i + 1) % m];
                    if (a[1] > y) != (b[1] > y) {
                        let t = (y - a[1]) / (b[1] - a[1]);
                        out.push(a[0] + t * (b[0] - a[0]));
                    }
                }
            };
            collect_crossings(&outer.pts, &mut xs);
            for &isl in islands {
                collect_crossings(&loops[isl].pts, &mut xs);
            }
            xs.sort_by(f64::total_cmp);
            let mut best_span = 0.0;
            let mut best_pt = None;
            for &[x0, x1] in xs.as_chunks::<2>().0 {
                let mid = [0.5 * (x0 + x1), y];
                let span = x1 - x0;
                if span > best_span && inside_void(mid) {
                    best_span = span;
                    best_pt = Some(mid);
                }
            }
            if let Some(pt) = best_pt
                && !samples
                    .iter()
                    .any(|s| (s[0] - pt[0]).hypot(s[1] - pt[1]) < 1e-4)
            {
                samples.push(pt);
                if samples.len() >= 3 {
                    break;
                }
            }
        }
    }
    samples
}

fn slice_mesh_at(tris: &[LocalTri], w: f64) -> Slice2D {
    // Directed segments keyed by mesh edge for topological chaining.
    let mut next_edge = HashMap::<EdgeKey, (EdgeKey, [f64; 2], [f64; 2])>::new();
    let mut fallback_segs = Vec::<([f64; 2], [f64; 2])>::new();

    for tri in tris {
        if w <= tri.w_min || w > tri.w_max {
            continue;
        }
        let mut start: Option<(EdgeKey, [f64; 2])> = None;
        let mut end: Option<(EdgeKey, [f64; 2])> = None;
        for i in 0..3 {
            let j = (i + 1) % 3;
            let a = tri.verts[i];
            let b = tri.verts[j];
            let a_below = a[2] < w;
            let b_below = b[2] < w;
            if a_below == b_below {
                continue;
            }
            let t = (w - a[2]) / (b[2] - a[2]);
            let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
            let key = EdgeKey::new(tri.vids[i], tri.vids[j]);
            // Above -> below is start; below -> above is end (CCW outer solid boundary).
            if !a_below && b_below {
                start = Some((key, p));
            } else {
                end = Some((key, p));
            }
        }
        if let (Some((sk, sp)), Some((ek, ep))) = (start, end) {
            if sk == ek {
                continue;
            }
            if let std::collections::hash_map::Entry::Vacant(e) = next_edge.entry(sk) {
                e.insert((ek, sp, ep));
            } else {
                fallback_segs.push((sp, ep));
            }
        }
    }

    let mut raw_loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut open_chains: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut visited = std::collections::HashSet::<EdgeKey>::with_capacity(next_edge.len());

    let keys: Vec<EdgeKey> = next_edge.keys().copied().collect();
    for start_key in keys {
        if !visited.insert(start_key) {
            continue;
        }
        let mut pts = Vec::new();
        let mut cur = start_key;
        let mut closed = false;
        while let Some(&(nxt, sp, ep)) = next_edge.get(&cur) {
            if pts.is_empty() {
                pts.push(sp);
            }
            if nxt == start_key {
                closed = true;
                break;
            }
            pts.push(ep);
            if !visited.insert(nxt) {
                break;
            }
            cur = nxt;
        }
        if closed && pts.len() >= 3 {
            raw_loops.push(pts);
        } else if pts.len() >= 2 {
            open_chains.push(pts);
        }
    }

    for (a, b) in fallback_segs {
        open_chains.push(vec![a, b]);
    }

    // Stitch any open chains (e.g., from non-welded fallback tessellation) by endpoint proximity.
    while let Some(mut chain) = open_chains.pop() {
        let mut progress = true;
        while progress {
            progress = false;
            if let (Some(&first), Some(&last)) = (chain.first(), chain.last())
                && chain.len() >= 3
                && (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-4
            {
                chain.pop();
                raw_loops.push(chain);
                chain = Vec::new();
                break;
            }
            let Some(&tail) = chain.last() else {
                break;
            };
            if let Some(idx) = open_chains.iter().position(|c| {
                c.first()
                    .is_some_and(|&p| (p[0] - tail[0]).hypot(p[1] - tail[1]) <= 1e-4)
            }) {
                let mut next = open_chains.swap_remove(idx);
                chain.extend(next.drain(1..));
                progress = true;
            }
        }
        if chain.len() >= 3
            && (chain[0][0] - chain.last().unwrap()[0])
                .hypot(chain[0][1] - chain.last().unwrap()[1])
                <= 1e-3
        {
            chain.pop();
            raw_loops.push(chain);
        }
    }

    // Build oriented Loop2D list sorted by |area| descending.
    let mut loops: Vec<Loop2D> = raw_loops
        .into_iter()
        .filter_map(|pts| {
            let area = loop_signed_area(&pts);
            if area.abs() <= 1e-8 {
                return None;
            }
            let bbox = loop_bbox(&pts);
            Some(Loop2D {
                pts,
                signed_area: area,
                bbox,
                depth: 0,
                parent: None,
            })
        })
        .collect();

    loops.sort_by(|a, b| b.signed_area.abs().total_cmp(&a.signed_area.abs()));

    for i in 0..loops.len() {
        let probe = loops[i].pts[0];
        // Largest-to-smallest order: the LAST containing ancestor j < i is the smallest parent.
        let mut parent = None;
        for j in (0..i).rev() {
            if bbox_contains(loops[j].bbox, probe) && point_in_poly(probe, &loops[j].pts) {
                parent = Some(j);
                break;
            }
        }
        loops[i].parent = parent;
        loops[i].depth = parent.map_or(0, |p| loops[p].depth + 1);
    }

    let mut voids = Vec::new();
    for i in 0..loops.len() {
        if loops[i].depth % 2 == 1 && loops[i].signed_area < 0.0 {
            let islands: Vec<usize> = (i + 1..loops.len())
                .filter(|&k| loops[k].parent == Some(i))
                .collect();
            let island_area: f64 = islands.iter().map(|&k| loops[k].signed_area.max(0.0)).sum();
            let net_area = (-loops[i].signed_area - island_area).max(0.0);
            if net_area <= 1e-8 {
                continue;
            }
            let samples = find_void_samples(&loops[i], &islands, &loops);
            voids.push(VoidRegion {
                outer: i,
                islands,
                net_area,
                bbox: loops[i].bbox,
                samples,
            });
        }
    }

    Slice2D { loops, voids }
}

fn voids_overlap(s_a: &Slice2D, i: usize, s_b: &Slice2D, j: usize) -> bool {
    let va = &s_a.voids[i];
    let vb = &s_b.voids[j];
    if !bbox_overlaps(va.bbox, vb.bbox) {
        return false;
    }
    if va.samples.iter().any(|&p| s_b.point_in_void(j, p))
        || vb.samples.iter().any(|&p| s_a.point_in_void(i, p))
    {
        return true;
    }
    // Check overlap bounding box center and a 3x3 interior probe grid as fallback for
    // strongly offset cavities whose centroids miss the overlap region.
    let x0 = va.bbox[0].max(vb.bbox[0]);
    let x1 = va.bbox[2].min(vb.bbox[2]);
    let y0 = va.bbox[1].max(vb.bbox[1]);
    let y1 = va.bbox[3].min(vb.bbox[3]);
    if x1 <= x0 || y1 <= y0 {
        return false;
    }
    for ix in 1..=3 {
        let x = x0 + (x1 - x0) * (ix as f64 / 4.0);
        for iy in 1..=3 {
            let y = y0 + (y1 - y0) * (iy as f64 / 4.0);
            let p = [x, y];
            if s_a.point_in_void(i, p) && s_b.point_in_void(j, p) {
                return true;
            }
        }
    }
    false
}

struct Dsu {
    parent: Vec<usize>,
}
impl Dsu {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }
    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[ra] = rb;
        }
    }
}

/// 3-point Gauss-Legendre nodes & weights on `[0, 1]`.
const GL3: [(f64, f64); 3] = [
    (0.112_701_665_379_258_31, 5.0 / 18.0),
    (0.5, 8.0 / 18.0),
    (0.887_298_334_620_741_7, 5.0 / 18.0),
];

/// 5-point Gauss-Legendre nodes & weights on `[0, 1]`.
const GL5: [(f64, f64); 5] = [
    (0.046_910_077_030_668_004, 0.118_463_442_528_094_54),
    (0.230_765_344_947_158_45, 0.239_314_335_249_683_24),
    (0.5, 0.284_444_444_444_444_44),
    (0.769_234_655_052_841_5, 0.239_314_335_249_683_24),
    (0.953_089_922_969_332, 0.118_463_442_528_094_54),
];

fn build_quadrature_stations(w_min: f64, tris: &[LocalTri]) -> Vec<(f64, f64)> {
    let total_h = -w_min;
    if total_h <= 1e-6 {
        return Vec::new();
    }
    let mut breaks = vec![w_min, 0.0];
    for t in tris {
        if let Some(hw) = t.horizontal_w
            && hw > w_min + 1e-5
            && hw < -1e-5
        {
            breaks.push(hw);
        }
    }
    breaks.sort_by(f64::total_cmp);
    let mut unique = Vec::with_capacity(breaks.len());
    for z in breaks {
        if unique.last().is_none_or(|&prev| z - prev > 1e-4) {
            unique.push(z);
        } else {
            // Keep exact upper boundary 0.0.
            if z == 0.0 {
                *unique.last_mut().unwrap() = 0.0;
            }
        }
    }
    if unique.len() < 2 {
        return Vec::new();
    }

    // Subdivide large slabs so vertical connectivity resolution stays fine everywhere
    // while capping total slices at ~240.
    let target_step = (total_h / 32.0).max(1e-3);
    let mut sub_slabs: Vec<(f64, f64)> = Vec::new();
    for pair in unique.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let h = b - a;
        if h <= 1e-6 {
            continue;
        }
        let n_sub = ((h / target_step).ceil() as usize).clamp(1, 32);
        for s in 0..n_sub {
            let s0 = a + h * (s as f64 / n_sub as f64);
            let s1 = a + h * ((s + 1) as f64 / n_sub as f64);
            sub_slabs.push((s0, s1));
        }
    }
    // Keep total slices bounded for very complex stepped parts.
    let use_gl5 = sub_slabs.len() <= 48;
    let mut stations = Vec::with_capacity(sub_slabs.len() * if use_gl5 { 5 } else { 3 });
    for (a, b) in sub_slabs {
        let h = b - a;
        if use_gl5 {
            for &(u, wt) in &GL5 {
                stations.push((a + u * h, wt * h));
            }
        } else {
            for &(u, wt) in &GL3 {
                stations.push((a + u * h, wt * h));
            }
        }
    }
    stations
}

/// Measure the enclosed liquid capacity (in mm³) held inside `brep` up to the
/// planar rim face selected by `target`.
pub(crate) fn measure_capacity(
    brep: &Brep,
    model: &Model,
    target: &FaceTarget,
    current_body: &str,
) -> Result<CapacityMeasurement> {
    let (origin, normal) = resolve_rim_plane(brep, model, target, current_body)?;
    let (e1, e2) = orthonormal_basis(normal);
    let (positions, triangles) = tessellate_for_capacity(brep)?;
    if triangles.is_empty() {
        return Ok(CapacityMeasurement { volume_mm3: 0.0 });
    }
    let (tris, w_min, w_max) = weld_and_transform(&positions, &triangles, origin, e1, e2, normal);
    if !w_min.is_finite() || w_min >= -1e-6 {
        return Ok(CapacityMeasurement { volume_mm3: 0.0 });
    }

    let stations = build_quadrature_stations(w_min, &tris);
    if stations.is_empty() {
        return Ok(CapacityMeasurement { volume_mm3: 0.0 });
    }

    let slices: Vec<Slice2D> = stations
        .iter()
        .map(|&(w, _)| slice_mesh_at(&tris, w))
        .collect();
    let above_slice = if w_max > 1e-4 {
        Some(slice_mesh_at(&tris, (1e-4_f64).min(w_max * 0.5)))
    } else {
        None
    };

    // Assign a global node ID to every VoidRegion across all slices.
    let mut offsets = Vec::with_capacity(slices.len() + 1);
    let mut total_nodes = 0usize;
    for s in &slices {
        offsets.push(total_nodes);
        total_nodes += s.voids.len();
    }
    offsets.push(total_nodes);
    if total_nodes == 0 {
        return Ok(CapacityMeasurement { volume_mm3: 0.0 });
    }

    let mut dsu = Dsu::new(total_nodes);
    let mut has_below = vec![false; total_nodes];
    let mut has_above = vec![false; total_nodes];

    for k in 0..slices.len().saturating_sub(1) {
        for i in 0..slices[k].voids.len() {
            let id_a = offsets[k] + i;
            for j in 0..slices[k + 1].voids.len() {
                if voids_overlap(&slices[k], i, &slices[k + 1], j) {
                    let id_b = offsets[k + 1] + j;
                    dsu.union(id_a, id_b);
                    has_above[id_a] = true;
                    has_below[id_b] = true;
                }
            }
        }
    }

    let mut leaks_down = BTreeMap::<usize, bool>::new();
    let mut open_up = BTreeMap::<usize, bool>::new();

    for k in 0..slices.len() {
        for i in 0..slices[k].voids.len() {
            let id = offsets[k] + i;
            let root = dsu.find(id);
            let region = &slices[k].voids[i];

            if k == 0 {
                // Any void reaching the lowest slab drains out the bottom.
                leaks_down.insert(root, true);
            } else if !has_below[id] {
                let prev = &slices[k - 1];
                if region.samples.iter().any(|&p| !prev.point_in_solid(p)) {
                    leaks_down.insert(root, true);
                }
            }

            if k + 1 == slices.len() {
                let open_at_rim = match &above_slice {
                    None => true,
                    Some(above) => region.samples.iter().any(|&p| !above.point_in_solid(p)),
                };
                if open_at_rim {
                    open_up.insert(root, true);
                }
            } else if !has_above[id] {
                let next = &slices[k + 1];
                if region.samples.iter().any(|&p| !next.point_in_solid(p)) {
                    open_up.insert(root, true);
                }
            }
        }
    }

    let mut volume_mm3 = 0.0;
    for k in 0..slices.len() {
        let weight = stations[k].1;
        for (i, void) in slices[k].voids.iter().enumerate() {
            let id = offsets[k] + i;
            let root = dsu.find(id);
            let is_open = open_up.get(&root).copied().unwrap_or(false);
            let is_leaking = leaks_down.get(&root).copied().unwrap_or(false);
            if is_open && !is_leaking {
                volume_mm3 += weight * void.net_area;
            }
        }
    }

    Ok(CapacityMeasurement { volume_mm3 })
}
