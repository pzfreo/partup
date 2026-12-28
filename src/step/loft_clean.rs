//! Post-processing and connection-aligned loft construction to eliminate
//! near-degenerate micro-sliver side faces on multi-section lofts (#246).

use super::{StepResult, each_solid_valid};
use springrep::loft::{LoftOptions, Section as LoftSection, loft, loft_with};
use springrep::math::{Frame, Vec2, Vec3};
use springrep::measure;
use springrep::profile::Segment;
use springrep::topo::{Brep, FaceId};
use std::f64::consts::PI;

/// Matches `src/audit.rs` sliver thresholds on non-cap side faces.
fn is_sliver_side_face(brep: &Brep, fid: FaceId) -> bool {
    let face = brep.face(fid);
    if face
        .names
        .iter()
        .any(|n| n.face == "start" || n.face == "end")
    {
        return false;
    }
    let area = measure::face_area(brep, fid).max(0.0);
    let bb = measure::face_bbox(brep, fid);
    let diag = bb.diagonal();
    area < 1e-4 || (area < 1.0 && diag > 1e-3 && (diag * diag) / area > 250.0)
}

fn sliver_side_faces(brep: &Brep) -> Vec<FaceId> {
    brep.face_ids()
        .filter(|&fid| is_sliver_side_face(brep, fid))
        .collect()
}

fn loop_centroid(segs: &[springrep::profile::NamedSegment]) -> Option<Vec2> {
    let mut sum = Vec2::ZERO;
    let mut weight = 0.0;
    for ns in segs {
        // Sample 8 interior points along each segment for a robust centroid even on curved loops.
        for k in 0..8 {
            let t0 = k as f64 / 8.0;
            let t1 = (k + 1) as f64 / 8.0;
            let p0 = ns.segment.at(t0);
            let p1 = ns.segment.at(t1);
            let len = (p1 - p0).norm();
            if len > 0.0 {
                sum = sum + (p0 + p1) * (0.5 * len);
                weight += len;
            }
        }
    }
    (weight > springrep::tol::LINEAR).then_some(sum * (1.0 / weight))
}

fn wrap_angle(mut a: f64) -> f64 {
    while a <= -PI {
        a += 2.0 * PI;
    }
    while a > PI {
        a -= 2.0 * PI;
    }
    a
}

fn angle_diff(a: f64, b: f64) -> f64 {
    wrap_angle(a - b).abs()
}

/// Ray from `origin` in unit direction `dir` intersected with a single profile segment.
/// Returns the closest positive hit `(distance, point_2d)`.
fn ray_hit_segment(origin: Vec2, dir: Vec2, seg: &Segment) -> Option<(f64, Vec2)> {
    const EPS: f64 = 1e-9;
    match *seg {
        Segment::Line { a, b } => {
            let ab = b - a;
            let denom = dir.x * ab.y - dir.y * ab.x;
            if denom.abs() <= 1e-12 {
                return None;
            }
            let oa = a - origin;
            let t = (oa.x * ab.y - oa.y * ab.x) / denom;
            let u = (oa.x * dir.y - oa.y * dir.x) / denom;
            if t > EPS && (-1e-7..=1.0 + 1e-7).contains(&u) {
                let u_clamped = u.clamp(0.0, 1.0);
                let pt = a + ab * u_clamped;
                Some((t, pt))
            } else {
                None
            }
        }
        Segment::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            let oc = origin - center;
            let b = 2.0 * oc.dot(dir);
            let c = oc.dot(oc) - radius * radius;
            let disc = b * b - 4.0 * c;
            if disc < -1e-9 {
                return None;
            }
            let sd = disc.max(0.0).sqrt();
            let mut best: Option<(f64, Vec2)> = None;
            for t in [0.5 * (-b - sd), 0.5 * (-b + sd)] {
                if t <= EPS {
                    continue;
                }
                let pt = origin + dir * t;
                let ang = (pt.y - center.y).atan2(pt.x - center.x);
                let rel = if sweep >= 0.0 {
                    let mut d = ang - start;
                    while d < -1e-7 {
                        d += 2.0 * PI;
                    }
                    while d >= 2.0 * PI + 1e-7 {
                        d -= 2.0 * PI;
                    }
                    d
                } else {
                    let mut d = start - ang;
                    while d < -1e-7 {
                        d += 2.0 * PI;
                    }
                    while d >= 2.0 * PI + 1e-7 {
                        d -= 2.0 * PI;
                    }
                    d
                };
                if rel <= sweep.abs() + 1e-6 && best.is_none_or(|(bt, _)| t < bt) {
                    best = Some((t, pt));
                }
            }
            best
        }
        Segment::Circle { center, radius, .. } => {
            let oc = origin - center;
            let b = 2.0 * oc.dot(dir);
            let c = oc.dot(oc) - radius * radius;
            let disc = b * b - 4.0 * c;
            if disc < -1e-9 {
                return None;
            }
            let sd = disc.max(0.0).sqrt();
            let mut best: Option<(f64, Vec2)> = None;
            for t in [0.5 * (-b - sd), 0.5 * (-b + sd)] {
                if t > EPS && best.is_none_or(|(bt, _)| t < bt) {
                    best = Some((t, origin + dir * t));
                }
            }
            best
        }
        _ => {
            // Fallback for Ellipse/Spline/Nurbs/Bezier: sample 32 chords and refine.
            let mut best: Option<(f64, Vec2)> = None;
            for k in 0..32 {
                let p0 = seg.at(k as f64 / 32.0);
                let p1 = seg.at((k + 1) as f64 / 32.0);
                if let Some((t, pt)) = ray_hit_segment(origin, dir, &Segment::Line { a: p0, b: p1 })
                    && best.is_none_or(|(bt, _)| t < bt)
                {
                    best = Some((t, pt));
                }
            }
            best
        }
    }
}

fn ray_hit_loop(
    origin: Vec2,
    dir: Vec2,
    segs: &[springrep::profile::NamedSegment],
) -> Option<Vec2> {
    let mut best: Option<(f64, Vec2)> = None;
    for ns in segs {
        if let Some((t, pt)) = ray_hit_segment(origin, dir, &ns.segment)
            && best.is_none_or(|(bt, _)| t < bt)
        {
            best = Some((t, pt));
        }
    }
    best.map(|(_, pt)| pt)
}

fn local_to_world(frame: &Frame, p: Vec2) -> Vec3 {
    frame.origin + frame.x * p.x + frame.y * p.y
}

/// Verify that a closed loop is strictly star-shaped about `center`: every sampled point
/// lies strictly away from `center`, polar angles advance strictly monotonically around the
/// loop (no folding back on non-convex notches/L-shapes), and total winding equals ±2π.
fn is_strictly_star_shaped(segs: &[springrep::profile::NamedSegment], center: Vec2) -> bool {
    let mut angles = Vec::with_capacity(segs.len() * 8);
    for ns in segs {
        for k in 0..8 {
            let p = ns.segment.at(k as f64 / 8.0);
            let d = p - center;
            if d.norm() <= springrep::tol::LINEAR * 10.0 {
                return false;
            }
            angles.push(d.y.atan2(d.x));
        }
    }
    if angles.len() < 8 {
        return false;
    }
    let mut total = 0.0_f64;
    let mut sign = 0.0_f64;
    for i in 0..angles.len() {
        let next = (i + 1) % angles.len();
        let da = wrap_angle(angles[next] - angles[i]);
        if da.abs() <= 1e-12 {
            continue;
        }
        if sign == 0.0 {
            sign = da.signum();
        } else if da.signum() != sign {
            return false;
        }
        total += da;
    }
    (total.abs() - 2.0 * PI).abs() <= 1e-3
}

/// Build explicit `LoftOptions::connections` by clustering near-coincident polar angles
/// across sections so `springrep::loft` connects nearby vertices directly instead of
/// double-splitting both sections into micro-sliver faces.
fn try_clustered_connections_loft(
    levels: &[LoftSection],
    feature: &str,
    cluster_tol_rad: f64,
) -> Option<Brep> {
    if levels.len() < 2
        || levels
            .iter()
            .any(|s| s.profile.loops.len() != 1 || s.profile.loops[0].segments.is_empty())
    {
        return None;
    }

    // Require consistently oriented near-parallel section frames so angular correspondence
    // cannot twist or mirror across flipped/orthogonal `PlacedLoft` frames.
    let ref_z0 = levels[0].frame.z;
    let ref_x0 = levels[0].frame.x;
    if levels
        .iter()
        .skip(1)
        .any(|s| s.frame.z.dot(ref_z0) <= 1.0 - 1e-3)
    {
        return None;
    }

    let mut centers = Vec::with_capacity(levels.len());
    let mut basis_angles = Vec::with_capacity(levels.len());
    let mut section_verts: Vec<Vec<(f64, Vec2)>> = Vec::with_capacity(levels.len());
    let mut all_angles: Vec<(f64, usize)> = Vec::new();

    for (si, sec) in levels.iter().enumerate() {
        let segs = &sec.profile.loops[0].segments;
        let c = loop_centroid(segs)?;
        if !is_strictly_star_shaped(segs, c) {
            return None;
        }
        centers.push(c);

        // Compute section frame's local angle offset relative to projected ref_x0.
        let proj = ref_x0 - sec.frame.z * ref_x0.dot(sec.frame.z);
        let u = proj.unit()?;
        let a0 = u.dot(sec.frame.y).atan2(u.dot(sec.frame.x));
        basis_angles.push(a0);

        let mut verts = Vec::new();
        for ns in segs {
            if matches!(ns.segment, Segment::Circle { .. }) {
                continue;
            }
            let p = ns.segment.start();
            let d = p - c;
            if d.norm() <= springrep::tol::LINEAR {
                continue;
            }
            let ang = wrap_angle(d.y.atan2(d.x) - a0);
            verts.push((ang, p));
            all_angles.push((ang, si));
        }
        section_verts.push(verts);
    }

    if all_angles.len() < 3 {
        return None;
    }
    all_angles.sort_by(|a, b| a.0.total_cmp(&b.0));

    // Cluster circularly adjacent angles within `cluster_tol_rad`.
    let mut clusters: Vec<Vec<(f64, usize)>> = Vec::new();
    for item in all_angles {
        if let Some(last) = clusters.last_mut()
            && angle_diff(item.0, last.last().unwrap().0) <= cluster_tol_rad
        {
            last.push(item);
        } else {
            clusters.push(vec![item]);
        }
    }
    if clusters.len() >= 2 {
        let first_a = clusters[0][0].0;
        let last_a = clusters.last().unwrap().last().unwrap().0;
        if angle_diff(first_a, last_a) <= cluster_tol_rad {
            let tail = clusters.pop().unwrap();
            clusters[0].extend(tail);
        }
    }
    if clusters.len() < 3 {
        return None;
    }
    // Never merge two distinct vertices from the same section into one cluster (protects
    // intentional narrow chamfers/flats within a single section).
    for cl in &clusters {
        for i in 0..cl.len() {
            for j in (i + 1)..cl.len() {
                if cl[i].1 == cl[j].1 {
                    return None;
                }
            }
        }
    }

    // Representative angle per cluster (circular mean).
    let mut rep_angles: Vec<f64> = clusters
        .iter()
        .map(|cl| {
            let sx: f64 = cl.iter().map(|(a, _)| a.cos()).sum();
            let sy: f64 = cl.iter().map(|(a, _)| a.sin()).sum();
            sy.atan2(sx)
        })
        .collect();
    rep_angles.sort_by(f64::total_cmp);

    let mut connections: Vec<Vec<Vec3>> = Vec::with_capacity(rep_angles.len());
    for &theta in &rep_angles {
        let mut chain = Vec::with_capacity(levels.len());
        for (si, sec) in levels.iter().enumerate() {
            // Prefer an exact existing vertex inside this cluster (closest to theta).
            let best_vert = section_verts[si]
                .iter()
                .filter(|(a, _)| angle_diff(*a, theta) <= cluster_tol_rad * 1.25)
                .min_by(|(a, _), (b, _)| angle_diff(*a, theta).total_cmp(&angle_diff(*b, theta)))
                .map(|(_, p)| *p);
            let pt2 = if let Some(v) = best_vert {
                v
            } else {
                let local_ang = theta + basis_angles[si];
                let dir = Vec2::new(local_ang.cos(), local_ang.sin());
                ray_hit_loop(centers[si], dir, &sec.profile.loops[0].segments)?
            };
            chain.push(local_to_world(&sec.frame, pt2));
        }
        connections.push(chain);
    }

    // Ensure every connection point on each section is distinct from its neighbors.
    for si in 0..levels.len() {
        for ci in 0..connections.len() {
            let next = (ci + 1) % connections.len();
            if connections[ci][si].dist(connections[next][si]) <= 1e-4 {
                return None;
            }
        }
    }

    let mut opts = LoftOptions::default();
    for chain in connections {
        opts = opts.connect(chain);
    }
    loft_with(levels, None, true, &opts, feature).ok()
}

/// Collapse tiny micro-lines (`len <= 5e-4 mm`) in a simple closed profile loop when default
/// lofting emitted micro-sliver faces. Handles:
/// 1. Two nearly concentric same-sense arcs separated by a micro-line (e.g. near-full corner
///    rounding `round(rect(W, H), H/2 - 1e-4)`) merged into one exact semicircle/arc.
/// 2. Two lines separated by a `<= 1e-4 mm` micro-line snapped to their midpoint.
fn simplify_micro_segments(
    profile: &springrep::profile::Profile,
) -> Option<springrep::profile::Profile> {
    if profile.loops.len() != 1 || profile.loops[0].segments.len() < 4 {
        return None;
    }
    let mut segs = profile.loops[0].segments.clone();
    let mut changed = false;

    let mut pass = 0;
    while pass < 8 && segs.len() >= 4 {
        pass += 1;
        let n = segs.len();
        let mut merged_idx = None;
        let mut pass_changed = false;
        for i in 0..n {
            let Segment::Line { a, b } = segs[i].segment else {
                continue;
            };
            let len = (b - a).norm();
            if len > 5e-4 {
                continue;
            }
            let prev_i = (i + n - 1) % n;
            let next_i = (i + 1) % n;
            match (&segs[prev_i].segment, &segs[next_i].segment) {
                (
                    &Segment::Arc {
                        center: c1,
                        radius: r1,
                        sweep: sw1,
                        ..
                    },
                    &Segment::Arc {
                        center: c2,
                        radius: r2,
                        sweep: sw2,
                        ..
                    },
                ) if sw1.signum() == sw2.signum()
                    && (sw1 + sw2).abs() < 2.0 * PI - 1e-3
                    && (c2 - c1).norm() <= 1e-3
                    && (r2 - r1).abs() <= 1e-3 =>
                {
                    // Replace [arc_prev, micro_line, arc_next] with one exact circular arc
                    // spanning p_start -> p_end with midpoint passing near (a + b) / 2.
                    let p_start = segs[prev_i].segment.start();
                    let p_end = segs[next_i].segment.end();
                    let p_mid = (a + b) * 0.5;
                    // Exact circle through (p_start, p_mid, p_end):
                    let d = 2.0
                        * (p_start.x * (p_mid.y - p_end.y)
                            + p_mid.x * (p_end.y - p_start.y)
                            + p_end.x * (p_start.y - p_mid.y));
                    if d.abs() <= 1e-12 {
                        continue;
                    }
                    let s2 = p_start.dot(p_start);
                    let m2 = p_mid.dot(p_mid);
                    let e2 = p_end.dot(p_end);
                    let cx = (s2 * (p_mid.y - p_end.y)
                        + m2 * (p_end.y - p_start.y)
                        + e2 * (p_start.y - p_mid.y))
                        / d;
                    let cy = (s2 * (p_end.x - p_mid.x)
                        + m2 * (p_start.x - p_end.x)
                        + e2 * (p_mid.x - p_start.x))
                        / d;
                    let center = Vec2::new(cx, cy);
                    let radius = (p_start - center).norm();
                    if !radius.is_finite()
                        || (radius - r1).abs() > 1e-3
                        || ((p_end - center).norm() - radius).abs() > 1e-7
                    {
                        continue;
                    }
                    let a_start = (p_start.y - cy).atan2(p_start.x - cx);
                    let a_end = (p_end.y - cy).atan2(p_end.x - cx);
                    let mut sweep = a_end - a_start;
                    if sw1 > 0.0 {
                        while sweep <= 0.0 {
                            sweep += 2.0 * PI;
                        }
                    } else {
                        while sweep >= 0.0 {
                            sweep -= 2.0 * PI;
                        }
                    }
                    if (sweep - (sw1 + sw2)).abs() > 0.05 {
                        continue;
                    }
                    let mut new_seg = segs[prev_i].clone();
                    new_seg.segment = Segment::Arc {
                        center,
                        radius,
                        start: a_start,
                        sweep,
                    };
                    merged_idx = Some((prev_i, i, next_i, new_seg));
                    break;
                }
                (&Segment::Line { a: pa, .. }, &Segment::Line { b: nb, .. }) if len <= 1e-4 => {
                    let mid = (a + b) * 0.5;
                    if (mid - pa).norm() <= springrep::tol::LINEAR
                        || (nb - mid).norm() <= springrep::tol::LINEAR
                    {
                        continue;
                    }
                    segs[prev_i].segment = Segment::Line { a: pa, b: mid };
                    segs[next_i].segment = Segment::Line { a: mid, b: nb };
                    segs.remove(i);
                    changed = true;
                    pass_changed = true;
                    break;
                }
                _ => {}
            }
        }
        if let Some((prev_i, mid_i, next_i, new_seg)) = merged_idx {
            let mut next_segs = Vec::with_capacity(n - 2);
            for (idx, seg) in segs.into_iter().enumerate() {
                if idx == prev_i {
                    next_segs.push(new_seg.clone());
                } else if idx != mid_i && idx != next_i {
                    next_segs.push(seg);
                }
            }
            segs = next_segs;
            changed = true;
            pass_changed = true;
        }
        if !pass_changed {
            break;
        }
    }

    if !changed {
        return None;
    }
    Some(springrep::profile::Profile::outline(segs))
}

/// Build a ruled multi-section loft, keeping the fast default path whenever no
/// sliver side faces are produced and eliminating cross-section polar-angle
/// micro-slivers via clustered connections, micro-segment collapse, or planar
/// sliver face deletion (#246).
pub(super) fn build_ruled_loft(levels: &[LoftSection], feature: &str) -> StepResult<Brep> {
    let mut best = loft(levels, true, feature)?;
    let mut best_slivers = sliver_side_faces(&best);
    if best_slivers.is_empty() {
        return Ok(best);
    }

    let ref_vol = measure::volume(&best);
    let ref_solids = best.solid_ids().count();

    let try_adopt = |cand: Brep, best: &mut Brep, best_slivers: &mut Vec<FaceId>, tol_vol: f64| {
        if cand.solid_ids().count() != ref_solids || !each_solid_valid(&cand) {
            return false;
        }
        let vol = measure::volume(&cand);
        if !vol.is_finite() || vol <= 0.0 || (vol - ref_vol).abs() > tol_vol * ref_vol + 1e-6 {
            return false;
        }
        let slivers = sliver_side_faces(&cand);
        if slivers.len() < best_slivers.len() {
            *best = cand;
            *best_slivers = slivers;
            return true;
        }
        false
    };

    // Stage 1: Try clustered polar-angle connections at tight then moderate angular tolerance.
    for tol_rad in [1e-3, 5e-3] {
        if let Some(cand) = try_clustered_connections_loft(levels, feature, tol_rad) {
            try_adopt(cand, &mut best, &mut best_slivers, 1e-3);
            if best_slivers.is_empty() {
                return Ok(best);
            }
        }
    }

    // Stage 2: Collapse tiny micro-lines (`<= 5e-4 mm`) inside individual section profiles
    // (such as near-full corner rounding or tiny offset artifacts) and re-loft.
    let mut any_simplified = false;
    let simplified_levels: Vec<LoftSection> = levels
        .iter()
        .map(|sec| {
            if let Some(simp) = simplify_micro_segments(&sec.profile) {
                any_simplified = true;
                LoftSection::new(simp, sec.frame)
            } else {
                sec.clone()
            }
        })
        .collect();
    if any_simplified {
        if let Ok(cand) = loft(&simplified_levels, true, feature) {
            try_adopt(cand, &mut best, &mut best_slivers, 1e-3);
            if best_slivers.is_empty() {
                return Ok(best);
            }
        }
        for tol_rad in [1e-3, 5e-3] {
            if let Some(cand) = try_clustered_connections_loft(&simplified_levels, feature, tol_rad)
            {
                try_adopt(cand, &mut best, &mut best_slivers, 1e-3);
                if best_slivers.is_empty() {
                    return Ok(best);
                }
            }
        }
    }

    // Stage 3: Collapse any remaining tiny (< 1e-4 mm²) planar side sliver faces via
    // exact neighbor-surface extension (`delete_faces`).
    let tiny_planar: Vec<FaceId> = best_slivers
        .iter()
        .copied()
        .filter(|&fid| {
            matches!(best.face(fid).surface, springrep::geom::Surface::Plane(_))
                && measure::face_area(&best, fid) < 1e-4
        })
        .collect();
    if !tiny_planar.is_empty()
        && let Ok(cleaned) = springrep::edit::delete_faces(&best, &tiny_planar)
    {
        try_adopt(cleaned, &mut best, &mut best_slivers, 1e-3);
    }

    Ok(best)
}
