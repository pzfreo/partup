//! Post-processing and connection-aligned loft construction to eliminate
//! near-degenerate micro-sliver side faces on multi-section lofts (#246).

use super::circular_loft::{DenseLu, bspline_basis, not_a_knot_vector, reverse_span};
use super::{StepResult, each_solid_valid};
use springrep::geom::NurbsSurface;
use springrep::loft::{LoftOptions, Section as LoftSection, loft, loft_with};
use springrep::math::{Frame, Vec2, Vec3};
use springrep::measure;
use springrep::profile::Segment;
use springrep::sew::{Piece, Span};
use springrep::topo::{Brep, FaceId, FaceName};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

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
fn try_clustered_connections_loft_mode(
    levels: &[LoftSection],
    feature: &str,
    cluster_tol_rad: f64,
    ruled: bool,
    params: Option<&[f64]>,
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
    if !ruled && let Some(ts) = params {
        opts = opts.parameters(ts.to_vec());
    }
    for chain in connections {
        opts = opts.connect(chain);
    }
    loft_with(levels, None, ruled, &opts, feature).ok()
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

/// Compute normalized spanwise parameters in `[0, 1]` for a multi-section loft.
///
/// Parallel section planes use exact normalized axial plane-offset spacing so every
/// constant-`v` isoparametric curve lies on a parallel section plane. Non-parallel
/// section frames fall back to normalized cumulative 3D centroid chord length.
fn compute_loft_params(levels: &[LoftSection]) -> Option<Vec<f64>> {
    let n = levels.len();
    if n < 2 {
        return None;
    }
    let z0 = levels[0].frame.z;
    let o0 = levels[0].frame.origin;
    let parallel = levels
        .iter()
        .skip(1)
        .all(|s| s.frame.z.dot(z0).abs() > 1.0 - 1e-6);
    if parallel {
        let hs: Vec<f64> = levels
            .iter()
            .map(|s| (s.frame.origin - o0).dot(z0))
            .collect();
        let inc = hs.windows(2).all(|w| w[1] > w[0] + springrep::tol::LINEAR);
        let dec = hs.windows(2).all(|w| w[1] < w[0] - springrep::tol::LINEAR);
        if inc || dec {
            let total = hs[n - 1] - hs[0];
            let mut ts: Vec<f64> = hs
                .iter()
                .map(|&h| ((h - hs[0]) / total).clamp(0.0, 1.0))
                .collect();
            ts[0] = 0.0;
            ts[n - 1] = 1.0;
            if ts.windows(2).all(|w| w[1] > w[0] + 1e-12) {
                return Some(ts);
            }
        }
        // Non-monotone parallel planes fold back on themselves; do not invent chord parameters.
        return None;
    }
    // Fallback for tilted / non-parallel sections: cumulative 3D centroid chord length.
    let mut centers = Vec::with_capacity(n);
    for sec in levels {
        let segs = sec.profile.loops.first().map(|l| l.segments.as_slice())?;
        let c2 = loop_centroid(segs).unwrap_or(Vec2::ZERO);
        centers.push(local_to_world(&sec.frame, c2));
    }
    let mut acc = vec![0.0; n];
    for i in 1..n {
        acc[i] = acc[i - 1] + centers[i].dist(centers[i - 1]);
    }
    let total = acc[n - 1];
    if total > springrep::tol::LINEAR {
        let mut ts: Vec<f64> = acc.iter().map(|&d| (d / total).clamp(0.0, 1.0)).collect();
        ts[0] = 0.0;
        ts[n - 1] = 1.0;
        if ts.windows(2).all(|w| w[1] > w[0] + 1e-12) {
            return Some(ts);
        }
    }
    None
}

type Hom = [f64; 4];

fn hom(p: Vec3, w: f64) -> Hom {
    [p.x * w, p.y * w, p.z * w, w]
}

fn hom_point(h: Hom) -> Vec3 {
    Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
}

fn hom_mix(a: Hom, b: Hom, t: f64) -> Hom {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
        a[3] + (b[3] - a[3]) * t,
    ]
}

#[derive(Clone)]
struct LoftRail {
    degree: usize,
    knots: Vec<f64>,
    pw: Vec<Hom>,
}

const RAIL_KNOT_TOL: f64 = 1e-12;

impl LoftRail {
    fn start(&self) -> Vec3 {
        hom_point(self.pw[0])
    }

    fn end(&self) -> Vec3 {
        hom_point(*self.pw.last().unwrap())
    }

    fn reversed(&self) -> Self {
        let a = self.knots[0];
        let b = *self.knots.last().unwrap();
        Self {
            degree: self.degree,
            knots: self.knots.iter().rev().map(|&k| a + b - k).collect(),
            pw: self.pw.iter().rev().copied().collect(),
        }
    }

    fn normalized(&self) -> Self {
        let a = self.knots[self.degree];
        let b = self.knots[self.pw.len()];
        let span = b - a;
        let knots = if span > 0.0 {
            self.knots
                .iter()
                .map(|&k| ((k - a) / span).clamp(0.0, 1.0))
                .collect()
        } else {
            self.knots.clone()
        };
        Self {
            degree: self.degree,
            knots,
            pw: self.pw.clone(),
        }
    }

    fn multiplicity(&self, t: f64) -> usize {
        self.knots
            .iter()
            .filter(|&&k| (k - t).abs() <= RAIL_KNOT_TOL)
            .count()
    }

    fn breaks(&self) -> Vec<f64> {
        let a = self.knots[self.degree];
        let b = self.knots[self.pw.len()];
        let mut out = Vec::new();
        for &k in &self.knots {
            if k > a + RAIL_KNOT_TOL
                && k < b - RAIL_KNOT_TOL
                && out.last().is_none_or(|&l| k - l > RAIL_KNOT_TOL)
            {
                out.push(k);
            }
        }
        out
    }

    fn insert(&mut self, t: f64) {
        let (p, n) = (self.degree, self.pw.len());
        let u = &self.knots;
        let mut k = p;
        while k + 1 < n && u[k + 1] <= t {
            k += 1;
        }
        let mut q = Vec::with_capacity(n + 1);
        for i in 0..=n {
            if i + p <= k {
                q.push(self.pw[i]);
            } else if i > k {
                q.push(self.pw[i - 1]);
            } else {
                let den = u[i + p] - u[i];
                let a = if den > 0.0 { (t - u[i]) / den } else { 0.0 };
                q.push(hom_mix(self.pw[i - 1], self.pw[i], a));
            }
        }
        self.pw = q;
        self.knots.insert(k + 1, t);
    }

    fn insert_to(&mut self, t: f64, mult: usize) {
        while self.multiplicity(t) < mult {
            self.insert(t);
        }
    }

    fn elevated(&self, q: usize) -> Self {
        let p = self.degree;
        if q <= p {
            return self.clone();
        }
        let mut r = self.clone();
        let breaks = r.breaks();
        for &b in &breaks {
            r.insert_to(b, p);
        }
        let segs = (r.pw.len() - 1) / p;
        let mut pw = Vec::new();
        for s in 0..segs {
            let mut bez = r.pw[s * p..=s * p + p].to_vec();
            for d in p..q {
                let mut up = Vec::with_capacity(d + 2);
                up.push(bez[0]);
                for i in 1..=d {
                    let a = i as f64 / (d + 1) as f64;
                    up.push(hom_mix(bez[i], bez[i - 1], a));
                }
                up.push(bez[d]);
                bez = up;
            }
            if s > 0 {
                bez.remove(0);
            }
            pw.extend(bez);
        }
        let a = r.knots[p];
        let b = r.knots[r.pw.len()];
        let mut knots = vec![a; q + 1];
        for &k in &breaks {
            knots.extend(std::iter::repeat_n(k, q));
        }
        knots.extend(std::iter::repeat_n(b, q + 1));
        Self {
            degree: q,
            knots,
            pw,
        }
    }
}

fn conic_rail(
    frame: &Frame,
    center: Vec2,
    rx: f64,
    ry: f64,
    rotation: f64,
    start: f64,
    sweep: f64,
) -> LoftRail {
    let n = ((sweep.abs() / FRAC_PI_2) - 1e-9).ceil().max(1.0) as usize;
    let step = sweep / n as f64;
    let (cr, sr) = (rotation.cos(), rotation.sin());
    let at = |t: f64, scale: f64| {
        let lx = rx * t.cos() * scale;
        let ly = ry * t.sin() * scale;
        let p2 = Vec2::new(center.x + cr * lx - sr * ly, center.y + sr * lx + cr * ly);
        local_to_world(frame, p2)
    };
    let w = (step / 2.0).cos();
    let mut pw = vec![hom(at(start, 1.0), 1.0)];
    let mut knots = vec![0.0; 3];
    for k in 0..n {
        let ta = start + step * k as f64;
        pw.push(hom(at(ta + step / 2.0, 1.0 / w), w));
        pw.push(hom(at(ta + step, 1.0), 1.0));
        let e = (k + 1) as f64;
        knots.extend(if k + 1 == n { vec![e; 3] } else { vec![e; 2] });
    }
    LoftRail {
        degree: 2,
        knots,
        pw,
    }
    .normalized()
}

fn segment_to_rail(frame: &Frame, seg: &Segment) -> Option<LoftRail> {
    match seg {
        Segment::Line { a, b } => Some(LoftRail {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 1.0],
            pw: vec![
                hom(local_to_world(frame, *a), 1.0),
                hom(local_to_world(frame, *b), 1.0),
            ],
        }),
        Segment::Arc {
            center,
            radius,
            start,
            sweep,
        } => Some(conic_rail(
            frame, *center, *radius, *radius, 0.0, *start, *sweep,
        )),
        Segment::Circle {
            center,
            radius,
            ccw,
        } => {
            let sweep = if *ccw { TAU } else { -TAU };
            Some(conic_rail(
                frame, *center, *radius, *radius, 0.0, 0.0, sweep,
            ))
        }
        Segment::Ellipse {
            center,
            major,
            minor,
            rotation,
            start,
            sweep,
        } => Some(conic_rail(
            frame, *center, *major, *minor, *rotation, *start, *sweep,
        )),
        Segment::Spline { curve, reversed } => {
            let p = curve.degree();
            let knots = curve.knots().to_vec();
            let pw: Vec<Hom> = curve
                .control_points()
                .iter()
                .map(|c| hom(local_to_world(frame, Vec2::new(c.x, c.y)), 1.0))
                .collect();
            if knots.len() != pw.len() + p + 1 {
                return None;
            }
            let r = LoftRail {
                degree: p,
                knots,
                pw,
            }
            .normalized();
            Some(if *reversed { r.reversed() } else { r })
        }
        Segment::Nurbs { curve, reversed } => {
            let p = curve.degree();
            let knots = curve.knots().to_vec();
            let ws = curve.weights();
            let pw: Vec<Hom> = curve
                .control_points()
                .iter()
                .enumerate()
                .map(|(i, c)| {
                    let w = ws.map_or(1.0, |w| w[i]);
                    hom(local_to_world(frame, Vec2::new(c.x, c.y)), w)
                })
                .collect();
            if knots.len() != pw.len() + p + 1 {
                return None;
            }
            let r = LoftRail {
                degree: p,
                knots,
                pw,
            }
            .normalized();
            Some(if *reversed { r.reversed() } else { r })
        }
        _ => None,
    }
}

fn make_rails_compatible(rails: &mut [LoftRail]) {
    let same = rails.windows(2).all(|w| {
        w[0].degree == w[1].degree
            && w[0].knots.len() == w[1].knots.len()
            && w[0]
                .knots
                .iter()
                .zip(&w[1].knots)
                .all(|(a, b)| (a - b).abs() <= RAIL_KNOT_TOL)
    });
    if same {
        let knots = rails[0].knots.clone();
        for r in rails.iter_mut() {
            r.knots = knots.clone();
        }
        return;
    }
    let q = rails.iter().map(|r| r.degree).max().unwrap_or(1);
    for r in rails.iter_mut() {
        *r = r.elevated(q);
    }
    // Collect distinct interior knots and maximum multiplicity at each knot across the column.
    let mut all_breaks: Vec<f64> = rails.iter().flat_map(|r| r.breaks()).collect();
    all_breaks.sort_by(f64::total_cmp);
    let mut unique_breaks: Vec<f64> = Vec::new();
    for k in all_breaks {
        if unique_breaks.last().is_none_or(|&l| k - l > RAIL_KNOT_TOL) {
            unique_breaks.push(k);
        }
    }
    for &b in &unique_breaks {
        let max_mult = rails.iter().map(|r| r.multiplicity(b)).max().unwrap_or(1);
        for r in rails.iter_mut() {
            for k in &mut r.knots {
                if (*k - b).abs() <= RAIL_KNOT_TOL {
                    *k = b;
                }
            }
            r.insert_to(b, max_mult);
        }
    }
}

fn signed_loop_area_2d(segs: &[springrep::profile::NamedSegment]) -> f64 {
    let mut pts = Vec::with_capacity(segs.len() * 8);
    for ns in segs {
        for k in 0..8 {
            pts.push(ns.segment.at(k as f64 / 8.0));
        }
    }
    if pts.len() < 3 {
        return 0.0;
    }
    let mut area2 = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    0.5 * area2
}

/// Build an exact clamped not-a-knot cubic (`p_v = min(n-1, 3)`) multi-section NURBS loft
/// across `n >= 5` matched single-loop sections using `springrep::sew::sew`.
///
/// Unlike `springrep::loft::loft_with` (which fits a single degree `n-1` Bézier up to degree 8),
/// this preserves exact cubic B-spline interpolation with simple interior knots `params[2..n-2]`
/// matching published Partdown multi-section lofts.
fn try_build_not_a_knot_loft(
    levels: &[LoftSection],
    params: &[f64],
    feature: &str,
    validate_polygon: bool,
) -> Option<StepResult<Brep>> {
    let n = levels.len();
    if n < 4 || params.len() != n {
        return None;
    }
    if levels.iter().any(|s| s.profile.loops.len() != 1) {
        return None;
    }
    let m = levels[0].profile.loops[0].segments.len();
    if m == 0
        || levels
            .iter()
            .any(|s| s.profile.loops[0].segments.len() != m)
    {
        return None;
    }

    // Establish loft direction from first section centroid to last section centroid.
    let c0 = local_to_world(
        &levels[0].frame,
        loop_centroid(&levels[0].profile.loops[0].segments)?,
    );
    let c_last = local_to_world(
        &levels[n - 1].frame,
        loop_centroid(&levels[n - 1].profile.loops[0].segments)?,
    );
    let loft_dir = (c_last - c0).unit()?;

    // Convert each section into CCW-oriented rails around `+loft_dir` and collect section-0 edge names.
    let mut section_rails: Vec<Vec<LoftRail>> = Vec::with_capacity(n);
    let mut edge_names: Vec<Vec<String>> = Vec::with_capacity(m);
    let mut expected_flip: Option<bool> = None;

    for (si, sec) in levels.iter().enumerate() {
        let segs = &sec.profile.loops[0].segments;
        let area = signed_loop_area_2d(segs);
        let z_dot = sec.frame.z.dot(loft_dir);
        if area.abs() <= 1e-12 || z_dot.abs() <= 1e-6 {
            return None;
        }
        let flip = area * z_dot < 0.0;
        // Mixed orientation flips across sections would reverse only some sections' index order
        // and twist `j -> j` correspondence; delegate mixed-orientation frames to `loft_with`.
        if let Some(prev_flip) = expected_flip
            && prev_flip != flip
        {
            return None;
        }
        expected_flip = Some(flip);
        let mut rails = Vec::with_capacity(m);
        let mut names_this = Vec::with_capacity(m);
        for ns in segs {
            rails.push(segment_to_rail(&sec.frame, &ns.segment)?);
            if si == 0 {
                names_this.push(
                    ns.names
                        .iter()
                        .filter(|nm| !nm.is_empty())
                        .cloned()
                        .collect::<Vec<_>>(),
                );
            }
        }
        if flip {
            rails.reverse();
            for r in &mut rails {
                *r = r.reversed();
            }
            if si == 0 {
                names_this.reverse();
            }
        }
        // Verify contiguous closed loop.
        for j in 0..m {
            if rails[j].end().dist(rails[(j + 1) % m].start()) > 1e-4 {
                return None;
            }
        }
        if si == 0 {
            edge_names = names_this;
        }
        section_rails.push(rails);
    }

    // Factor the n × n not-a-knot collocation matrix along v.
    let (deg_v, v_knots) = not_a_knot_vector(params);
    let mut mat = vec![0.0; n * n];
    for (row, &t) in params.iter().enumerate() {
        let basis = bspline_basis(deg_v, &v_knots, t);
        for (col, &val) in basis.iter().enumerate() {
            mat[row * n + col] = val;
        }
    }
    let lu = DenseLu::factor(mat, n)?;

    let mut pieces: Vec<Piece> = Vec::with_capacity(m + 2);
    let mut bottom_spans: Vec<Span> = Vec::with_capacity(m);
    let mut top_spans: Vec<Span> = Vec::with_capacity(m);

    let mut columns: Vec<Vec<LoftRail>> = (0..m).map(|_| Vec::with_capacity(n)).collect();
    for sec in &section_rails {
        for (col, rail) in columns.iter_mut().zip(sec) {
            col.push(rail.clone());
        }
    }

    let mut vertex_rails = Vec::new();
    for (j, mut col) in columns.into_iter().enumerate() {
        make_rails_compatible(&mut col);
        let deg_u = col[0].degree;
        let u_knots = col[0].knots.clone();
        let nu = col[0].pw.len();
        if col.iter().any(|r| r.pw.len() != nu || r.degree != deg_u) {
            return None;
        }

        let mut net = Vec::with_capacity(nu * n);
        let mut weights = Vec::with_capacity(nu * n);
        let mut rational = false;

        for iu in 0..nu {
            let wx_rhs: Vec<f64> = (0..n).map(|s| col[s].pw[iu][0]).collect();
            let wy_rhs: Vec<f64> = (0..n).map(|s| col[s].pw[iu][1]).collect();
            let wz_rhs: Vec<f64> = (0..n).map(|s| col[s].pw[iu][2]).collect();
            let w_rhs: Vec<f64> = (0..n).map(|s| col[s].pw[iu][3]).collect();

            let qx = lu.solve_scalar(&wx_rhs);
            let qy = lu.solve_scalar(&wy_rhs);
            let qz = lu.solve_scalar(&wz_rhs);
            let qw = lu.solve_scalar(&w_rhs);

            for iv in 0..n {
                let w = qw[iv];
                if !w.is_finite() || w <= 1e-9 {
                    return None;
                }
                if (w - 1.0).abs() > 1e-12 {
                    rational = true;
                }
                let p = Vec3::new(qx[iv] / w, qy[iv] / w, qz[iv] / w);
                if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                    return None;
                }
                net.push(p);
                weights.push(w);
            }
        }

        if validate_polygon {
            if deg_u != 1 || nu != 2 || rational {
                return Some(Err(
                    "nonparallel polygon loft requires linear transverse rails".into(),
                ));
            }
            let rail =
                match springrep::geom::BSpline::new(deg_v, v_knots.clone(), net[..n].to_vec()) {
                    Ok(rail) => rail,
                    Err(err) => return Some(Err(err.into())),
                };
            vertex_rails.push(rail);
        }

        let surf = match NurbsSurface::new(
            (deg_u, deg_v),
            (u_knots, v_knots.clone()),
            (nu, n),
            net,
            rational.then_some(weights),
        ) {
            Ok(s) => s,
            Err(_) => return None,
        };
        let tag = format!("__loft_col_{j}");
        let piece = match Piece::whole(surf, &tag) {
            Ok(p) => p,
            Err(_) => return None,
        };
        let [bot, _, top, _] = piece.loops()[0].as_slice() else {
            return None;
        };
        bottom_spans.push(bot.clone());
        top_spans.push(top.clone());
        pieces.push(piece);
    }

    if validate_polygon {
        let frames: Vec<_> = levels.iter().map(|s| s.frame).collect();
        if let Err(err) = super::nonparallel_loft::validate(&vertex_rails, params, &frames) {
            return Some(Err(err));
        }
    }
    let start_loop: Vec<Span> = bottom_spans.iter().rev().map(reverse_span).collect();
    let end_loop: Vec<Span> = top_spans.iter().map(reverse_span).collect();

    let start_cap = match Piece::planar(vec![start_loop], FaceName::START) {
        Ok(p) => p,
        Err(_) => return None,
    };
    let end_cap = match Piece::planar(vec![end_loop], FaceName::END) {
        Ok(p) => p,
        Err(_) => return None,
    };
    pieces.push(start_cap);
    pieces.push(end_cap);

    let mut solid = match springrep::sew::sew(&pieces, springrep::tol::LINEAR, feature) {
        Ok(b) => b,
        Err(_) => return None,
    };
    if solid.solid_ids().count() != 1 || !each_solid_valid(&solid) {
        return None;
    }

    // Replace internal column tags with `side` plus any section-0 segment names.
    solid.rename_faces(|nm| {
        if nm.feature == feature
            && let Some(rest) = nm.face.strip_prefix("__loft_col_")
            && let Ok(col_idx) = rest.parse::<usize>()
        {
            let mut out = vec![FaceName::new(feature, FaceName::SIDE)];
            if let Some(extras) = edge_names.get(col_idx) {
                for extra in extras {
                    if extra != FaceName::SIDE {
                        out.push(FaceName::new(feature, extra));
                    }
                }
            }
            return out;
        }
        vec![nm.clone()]
    });

    Some(Ok(solid))
}

/// Fit a clamped not-a-knot tensor-product B-spline surface through a `nu × nv` grid
/// `grid[iu][iv]` over uniform `[0, 1] × [0, 1]` parameters.
fn fit_tensor_bspline(grid: &[Vec<Vec3>]) -> Option<NurbsSurface> {
    let nu = grid.len();
    let nv = grid.first()?.len();
    if nu < 2 || nv < 2 || grid.iter().any(|col| col.len() != nv) {
        return None;
    }
    let u_params: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let v_params: Vec<f64> = (0..nv).map(|j| j as f64 / (nv - 1) as f64).collect();
    let (deg_u, u_knots) = not_a_knot_vector(&u_params);
    let (deg_v, v_knots) = not_a_knot_vector(&v_params);

    let mut mat_u = vec![0.0; nu * nu];
    for (r, &t) in u_params.iter().enumerate() {
        for (c, &b) in bspline_basis(deg_u, &u_knots, t).iter().enumerate() {
            mat_u[r * nu + c] = b;
        }
    }
    let lu_u = DenseLu::factor(mat_u, nu)?;

    let mut mat_v = vec![0.0; nv * nv];
    for (r, &t) in v_params.iter().enumerate() {
        for (c, &b) in bspline_basis(deg_v, &v_knots, t).iter().enumerate() {
            mat_v[r * nv + c] = b;
        }
    }
    let lu_v = DenseLu::factor(mat_v, nv)?;

    // Solve along v for each u-sample, then along u for each v-pole.
    let mut mid: Vec<Vec<Vec3>> = Vec::with_capacity(nu);
    for col in grid {
        mid.push(lu_v.solve_vec3(col));
    }
    let mut net = vec![Vec3::ZERO; nu * nv];
    for iv in 0..nv {
        let row: Vec<Vec3> = (0..nu).map(|iu| mid[iu][iv]).collect();
        let solved = lu_u.solve_vec3(&row);
        for iu in 0..nu {
            net[iu * nv + iv] = solved[iu];
        }
    }
    NurbsSurface::new((deg_u, deg_v), (u_knots, v_knots), (nu, nv), net, None).ok()
}

/// Chain a set of boundary spans into one closed ordered loop (reversing individual spans
/// if needed so each span's end meets the next span's start).
fn chain_closed_spans(mut spans: Vec<Span>, tol: f64) -> Option<Vec<Span>> {
    if spans.is_empty() {
        return None;
    }
    let span_start = |s: &Span| s.curve.eval(s.t0);
    let span_end = |s: &Span| s.curve.eval(s.t1);
    let mut ordered = vec![spans.swap_remove(0)];
    while !spans.is_empty() {
        let cur_end = span_end(ordered.last().unwrap());
        let mut best: Option<(usize, bool, f64)> = None;
        for (idx, s) in spans.iter().enumerate() {
            let d_fwd = cur_end.dist(span_start(s));
            if best.is_none_or(|(_, _, bd)| d_fwd < bd) {
                best = Some((idx, false, d_fwd));
            }
            let d_rev = cur_end.dist(span_end(s));
            if best.is_none_or(|(_, _, bd)| d_rev < bd) {
                best = Some((idx, true, d_rev));
            }
        }
        let (idx, rev, dist) = best?;
        if dist > tol {
            return None;
        }
        let s = spans.swap_remove(idx);
        ordered.push(if rev { reverse_span(&s) } else { s });
    }
    if span_end(ordered.last().unwrap()).dist(span_start(&ordered[0])) > tol {
        return None;
    }
    Some(ordered)
}

/// Orient a closed planar span loop so its winding matches `desired_normal`.
fn orient_planar_loop(mut loop_spans: Vec<Span>, desired_normal: Vec3) -> Vec<Span> {
    let mut pts = Vec::with_capacity(loop_spans.len() * 4);
    for s in &loop_spans {
        let (t0, t1) = (s.t0, s.t1);
        for k in 0..4 {
            let t = t0 + (t1 - t0) * (k as f64 / 4.0);
            pts.push(s.curve.eval(t));
        }
    }
    if pts.len() >= 3 {
        let p0 = pts[0];
        let mut area_vec = Vec3::ZERO;
        for i in 1..pts.len() - 1 {
            area_vec += (pts[i] - p0).cross(pts[i + 1] - p0);
        }
        if area_vec.dot(desired_normal) < 0.0 {
            loop_spans.reverse();
            for s in &mut loop_spans {
                *s = reverse_span(s);
            }
        }
    }
    loop_spans
}

/// Geometric parameters for building a 3D surface-normal inner cavity for a shelled
/// multi-section smooth loft.
pub(super) struct LoftCavitySpec {
    pub axis: Vec3,
    pub start_w: f64,
    pub end_w: f64,
    pub wall: f64,
    pub open_start: bool,
    pub open_end: bool,
}

/// Build an exact 3D-normal-offset inner cavity tool directly from a smooth multi-section
/// loft's `G¹`-continuous NURBS side faces (`S(u, v) - wall * N_out(u, v)`), extending ends
/// strictly outward along their end tangents to planar caps so `difference(stock, cavity)`
/// produces exact constant normal wall thickness even when `springrep::edit::shell` cannot
/// offset the smooth loft directly.
pub(super) fn try_build_normal_offset_loft_cavity(
    stock: &Brep,
    spec: &LoftCavitySpec,
    feature: &str,
) -> Option<StepResult<Brep>> {
    use springrep::geom::Surface;

    let LoftCavitySpec {
        axis,
        start_w,
        end_w,
        wall,
        open_start,
        open_end,
    } = *spec;

    let side_faces: Vec<FaceId> = stock
        .face_ids()
        .filter(|&fid| {
            let f = stock.face(fid);
            !f.names
                .iter()
                .any(|n| n.face == FaceName::START || n.face == FaceName::END)
        })
        .collect();
    if side_faces.is_empty() {
        return None;
    }

    let dir = (end_w - start_w).signum();
    let loft_axis = axis * dir;
    let ext = (wall * 0.5).clamp(0.5, 2.0);

    // Verify all side faces are NURBS and map each side-to-side longitudinal seam edge
    // topologically via shared edges (recording the shared edge's endpoint coordinates).
    let mut face_set = std::collections::BTreeSet::new();
    for &fid in &side_faces {
        face_set.insert(fid);
        if !matches!(stock.face(fid).surface, Surface::Nurbs(_)) {
            return None;
        }
    }
    let mut face_neighbors: std::collections::BTreeMap<FaceId, Vec<(FaceId, [Vec3; 2])>> =
        std::collections::BTreeMap::new();
    for eid in stock.edge_ids() {
        let uses = stock.edge_uses(eid);
        if uses.len() != 2 {
            continue;
        }
        let f0 = stock.coedge_face(uses[0]);
        let f1 = stock.coedge_face(uses[1]);
        if !face_set.contains(&f0) || !face_set.contains(&f1) || f0 == f1 {
            continue;
        }
        let e = stock.edge(eid);
        let ends = [stock.vertex(e.start).point, stock.vertex(e.end).point];
        face_neighbors.entry(f0).or_default().push((f1, ends));
        face_neighbors.entry(f1).or_default().push((f0, ends));
    }

    let project_to_plane = |p: Vec3, tang: Vec3, target_w: f64| -> Option<Vec3> {
        let cur_w = p.dot(axis);
        let denom = tang.dot(axis);
        if denom.abs() <= 1e-6 {
            return Some(p + axis * (target_w - cur_w));
        }
        let s = (target_w - cur_w) / denom;
        let q = p + tang * s;
        if q.x.is_finite() && q.y.is_finite() && q.z.is_finite() {
            Some(q)
        } else {
            None
        }
    };

    let face_normal_at = |fid: FaceId, p: Vec3| -> Option<Vec3> {
        let face = stock.face(fid);
        let uv = face.surface.project(p);
        let raw = face.surface.normal(uv.x, uv.y);
        let n = if face.reversed { -raw } else { raw };
        n.unit()
    };

    struct SideOffset {
        nu_s: usize,
        main_piece: Piece,
        start_pts: Vec<Vec3>,
        start_tangs: Vec<Vec3>,
        end_pts: Vec<Vec3>,
        end_tangs: Vec<Vec3>,
    }

    // Pass 1: build every side face's offset surface, validating normals across the full grid
    // and collecting global axial extents of all offset start/end rims.
    let mut side_offsets: Vec<SideOffset> = Vec::with_capacity(side_faces.len());
    let mut min_start_along = if open_start {
        start_w * dir
    } else {
        start_w * dir + wall
    };
    let mut max_end_along = if open_end {
        end_w * dir
    } else {
        end_w * dir - wall
    };

    for &fid in &side_faces {
        let face = stock.face(fid);
        let Surface::Nurbs(ns) = &face.surface else {
            return None;
        };
        let (uv_lo, uv_hi) = measure::face_uv_bounds(stock, fid);
        let (u0, u1, v0, v1) = (uv_lo.x, uv_hi.x, uv_lo.y, uv_hi.y);
        if !u0.is_finite()
            || !u1.is_finite()
            || !v0.is_finite()
            || !v1.is_finite()
            || (u1 - u0).abs() <= 1e-9
            || (v1 - v0).abs() <= 1e-9
        {
            return None;
        }
        let (deg_u_in, deg_v_in) = ns.degrees();

        // Check which v-end corresponds to start_w vs end_w.
        let w_v0 = ns.eval(0.5 * (u0 + u1), v0).dot(axis);
        let w_v1 = ns.eval(0.5 * (u0 + u1), v1).dot(axis);
        let v_flip = (w_v0 - end_w).abs() < (w_v0 - start_w).abs()
            && (w_v1 - start_w).abs() < (w_v1 - end_w).abs();

        let nu_s = if deg_u_in <= 1 { 4 } else { 7 };
        let nv_s = if deg_v_in <= 2 { 7 } else { 9 };
        let u_flip = face.reversed ^ v_flip;

        // Match longitudinal seam neighbors topologically using the shared edge's endpoint pair
        // against this face's corner points at u_start and u_end.
        let u_start_val = if u_flip { u1 } else { u0 };
        let u_end_val = if u_flip { u0 } else { u1 };
        let corner_pair_dist = |u_val: f64, ends: [Vec3; 2]| -> f64 {
            let c0 = ns.eval(u_val, v0);
            let c1 = ns.eval(u_val, v1);
            (c0.dist(ends[0]) + c1.dist(ends[1])).min(c0.dist(ends[1]) + c1.dist(ends[0]))
        };
        let nbrs = face_neighbors.get(&fid)?;
        let seam_tol = 1e-3 * (end_w - start_w).abs().max(1.0);
        let nbr_start = nbrs
            .iter()
            .min_by(|a, b| {
                corner_pair_dist(u_start_val, a.1).total_cmp(&corner_pair_dist(u_start_val, b.1))
            })
            .filter(|(_, ends)| corner_pair_dist(u_start_val, *ends) <= seam_tol)
            .map(|(f, _)| *f);
        let nbr_end = nbrs
            .iter()
            .min_by(|a, b| {
                corner_pair_dist(u_end_val, a.1).total_cmp(&corner_pair_dist(u_end_val, b.1))
            })
            .filter(|(_, ends)| corner_pair_dist(u_end_val, *ends) <= seam_tol)
            .map(|(f, _)| *f);

        let mut grid: Vec<Vec<Vec3>> = Vec::with_capacity(nu_s);
        let mut expected_normals: Vec<Vec<Vec3>> = Vec::with_capacity(nu_s);
        let mut start_pts = Vec::with_capacity(nu_s);
        let mut start_tangs = Vec::with_capacity(nu_s);
        let mut end_pts = Vec::with_capacity(nu_s);
        let mut end_tangs = Vec::with_capacity(nu_s);

        for iu in 0..nu_s {
            let fu = iu as f64 / (nu_s - 1) as f64;
            let u = if u_flip {
                u1 + (u0 - u1) * fu
            } else {
                u0 + (u1 - u0) * fu
            };
            let seam_nbr = if iu == 0 {
                nbr_start
            } else if iu + 1 == nu_s {
                nbr_end
            } else {
                None
            };
            let mut col = Vec::with_capacity(nv_s);
            let mut n_col = Vec::with_capacity(nv_s);
            for iv in 0..nv_s {
                let fv = iv as f64 / (nv_s - 1) as f64;
                let v = if v_flip {
                    v1 + (v0 - v1) * fv
                } else {
                    v0 + (v1 - v0) * fv
                };
                let p = ns.eval(u, v);
                let rn = face.surface.normal(u, v);
                let n = (if face.reversed { -rn } else { rn }).unit()?;
                let offset = if let Some(other_fid) = seam_nbr
                    && let Some(n_other) = face_normal_at(other_fid, p)
                {
                    let avg = (n + n_other).unit()?;
                    let cos_half = avg.dot(n);
                    if cos_half <= 0.25 {
                        return None;
                    }
                    avg * (wall / cos_half)
                } else {
                    n * wall
                };
                let q = p - offset;
                if !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() {
                    return None;
                }
                col.push(q);
                n_col.push(n);
            }
            let t0 = (col[1] - col[0]).unit().unwrap_or(loft_axis);
            let t1 = (col[nv_s - 1] - col[nv_s - 2]).unit().unwrap_or(loft_axis);
            let s_along = col[0].dot(loft_axis);
            let e_along = col[nv_s - 1].dot(loft_axis);
            min_start_along = min_start_along.min(s_along);
            max_end_along = max_end_along.max(e_along);
            start_pts.push(col[0]);
            start_tangs.push(t0);
            end_pts.push(col[nv_s - 1]);
            end_tangs.push(t1);
            grid.push(col);
            expected_normals.push(n_col);
        }

        let off_surf = fit_tensor_bspline(&grid)?;
        if off_surf
            .control_points()
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite())
        {
            return None;
        }
        // Verify outward normal orientation across the full grid (catching local end inversions).
        let off_surface = Surface::Nurbs(Box::new(off_surf.clone()));
        for (iu, n_col) in expected_normals.iter().enumerate() {
            let u_s = iu as f64 / (nu_s - 1) as f64;
            for (iv, &exp_n) in n_col.iter().enumerate() {
                let v_s = iv as f64 / (nv_s - 1) as f64;
                if off_surface.normal(u_s, v_s).dot(exp_n) <= 0.0 {
                    return None;
                }
            }
        }
        let main_piece = Piece::whole(off_surf, FaceName::SIDE).ok()?;
        side_offsets.push(SideOffset {
            nu_s,
            main_piece,
            start_pts,
            start_tangs,
            end_pts,
            end_tangs,
        });
    }

    // Pass 2: always extend both ends outward along `±loft_axis` to planar caps strictly
    // past every offset rim point (and past any closed-end trim plane) so end caps are always
    // strictly planar even when varying surface normal slopes make the offset rim non-planar.
    let ext_closed = (wall * 0.25).clamp(0.1, 0.5);
    let target_start_w = dir * (min_start_along - if open_start { ext } else { ext_closed });
    let target_end_w = dir * (max_end_along + if open_end { ext } else { ext_closed });

    let mut pieces: Vec<Piece> = Vec::with_capacity(side_offsets.len() * 3 + 2);
    let mut start_spans: Vec<Span> = Vec::with_capacity(side_offsets.len());
    let mut end_spans: Vec<Span> = Vec::with_capacity(side_offsets.len());

    for so in side_offsets {
        let start_ext_grid: Vec<Vec<Vec3>> = (0..so.nu_s)
            .map(|iu| {
                let p_cap = project_to_plane(so.start_pts[iu], so.start_tangs[iu], target_start_w)?;
                if (so.start_pts[iu] - p_cap).dot(loft_axis) <= springrep::tol::LINEAR {
                    return None;
                }
                Some(vec![p_cap, so.start_pts[iu]])
            })
            .collect::<Option<Vec<_>>>()?;
        let start_ext_surf = fit_tensor_bspline(&start_ext_grid)?;
        let start_ext_piece = Piece::whole(start_ext_surf, FaceName::SIDE).ok()?;
        let [ext_bot, _, _, _] = start_ext_piece.loops()[0].as_slice() else {
            return None;
        };
        start_spans.push(ext_bot.clone());
        pieces.push(start_ext_piece);

        pieces.push(so.main_piece);

        let end_ext_grid: Vec<Vec<Vec3>> = (0..so.nu_s)
            .map(|iu| {
                let p_cap = project_to_plane(so.end_pts[iu], so.end_tangs[iu], target_end_w)?;
                if (p_cap - so.end_pts[iu]).dot(loft_axis) <= springrep::tol::LINEAR {
                    return None;
                }
                Some(vec![so.end_pts[iu], p_cap])
            })
            .collect::<Option<Vec<_>>>()?;
        let end_ext_surf = fit_tensor_bspline(&end_ext_grid)?;
        let end_ext_piece = Piece::whole(end_ext_surf, FaceName::SIDE).ok()?;
        let [_, _, ext_top, _] = end_ext_piece.loops()[0].as_slice() else {
            return None;
        };
        end_spans.push(ext_top.clone());
        pieces.push(end_ext_piece);
    }

    let chained_start = chain_closed_spans(start_spans, 1e-4)?;
    let chained_end = chain_closed_spans(end_spans, 1e-4)?;
    let start_loop = orient_planar_loop(chained_start, -loft_axis);
    let end_loop = orient_planar_loop(chained_end, loft_axis);
    pieces.push(Piece::planar(vec![start_loop], FaceName::START).ok()?);
    pieces.push(Piece::planar(vec![end_loop], FaceName::END).ok()?);

    let solid = springrep::sew::sew(&pieces, springrep::tol::LINEAR, feature)
        .or_else(|_| springrep::sew::sew(&pieces, 1e-5, feature))
        .ok()?;
    if solid.solid_ids().count() != 1 || !each_solid_valid(&solid) {
        return None;
    }
    Some(Ok(solid))
}

/// Build a smooth multi-section loft (`n >= 3`) using exact normalized axial plane-offset
/// parameterization (or centroid chord length for tilted frames) and not-a-knot B-spline
/// interpolation (`p_v = min(n-1, 3)`): quadratic Bézier for `n = 3`, cubic Bézier for `n = 4`,
/// and `C²` cubic B-spline with simple interior knots `params[2..n-2]` for `n >= 5`.
/// Polygon sections rotating about a common principal in-plane Y axis.
/// The common cubic parameter follows world AABB-midpoint chord length;
/// require the mapped local bounding midpoint to agree as well.
pub(super) fn build_nonparallel_polygon_loft(
    levels: &[LoftSection],
    feature: &str,
) -> StepResult<Brep> {
    let axis = levels[0].frame.y;
    if ![Vec3::X, Vec3::Y, Vec3::Z]
        .iter()
        .any(|a| (axis.dot(*a).abs() - 1.).abs() <= 1e-12)
    {
        return Err("nonparallel polygon loft requires a common principal section axis".into());
    }
    let count = levels[0].profile.loops[0].segments.len();
    let mut centers = Vec::with_capacity(levels.len());
    for sec in levels {
        let [lp] = sec.profile.loops.as_slice() else {
            return Err("nonparallel polygon loft requires one loop per section".into());
        };
        if lp.segments.len() != count || count < 3 || (sec.frame.y - axis).norm() > 1e-12 {
            return Err("nonparallel polygon loft has incompatible section correspondence".into());
        }
        let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut world_lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut world_hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for ns in &lp.segments {
            let Segment::Line { a, b } = ns.segment else {
                return Err("nonparallel polygon loft requires straight edges".into());
            };
            for p in [a, b] {
                lo.x = lo.x.min(p.x);
                lo.y = lo.y.min(p.y);
                hi.x = hi.x.max(p.x);
                hi.y = hi.y.max(p.y);
                let w = local_to_world(&sec.frame, p);
                world_lo.x = world_lo.x.min(w.x);
                world_lo.y = world_lo.y.min(w.y);
                world_lo.z = world_lo.z.min(w.z);
                world_hi.x = world_hi.x.max(w.x);
                world_hi.y = world_hi.y.max(w.y);
                world_hi.z = world_hi.z.max(w.z);
            }
        }
        let center = local_to_world(&sec.frame, (lo + hi) * 0.5);
        let disagreement = center.dist((world_lo + world_hi) * 0.5);
        if !disagreement.is_finite() || disagreement > springrep::tol::LINEAR {
            return Err("nonparallel polygon loft has ambiguous section bounds".into());
        }
        centers.push(center);
    }
    let mut params = vec![0.];
    let mut direction = None;
    for (pair, frames) in centers.windows(2).zip(levels.windows(2)) {
        let step = pair[1] - pair[0];
        let za = frames[0].frame.z;
        let zb = frames[1].frame.z;
        let sign = *direction.get_or_insert(step.dot(za).signum());
        if za.dot(zb) <= 1e-9
            || step.dot(za) * sign <= springrep::tol::LINEAR
            || step.dot(zb) * sign <= springrep::tol::LINEAR
        {
            return Err(
                "nonparallel polygon loft sections must advance along consistent normals".into(),
            );
        }
        params.push(params.last().unwrap() + step.norm());
    }
    let total = *params.last().unwrap();
    if !total.is_finite() || total <= springrep::tol::LINEAR {
        return Err("nonparallel polygon loft requires distinct section centers".into());
    }
    for t in &mut params {
        *t /= total;
    }
    if !params.windows(2).all(|w| w[1] > w[0]) {
        return Err("nonparallel polygon loft requires distinct section parameters".into());
    }
    try_build_not_a_knot_loft(levels, &params, feature, true)
        .unwrap_or_else(|| Err("invalid nonparallel polygon loft correspondence or solid".into()))
}

pub(super) fn build_smooth_loft(levels: &[LoftSection], feature: &str) -> StepResult<Brep> {
    if levels.len() <= 2 {
        return build_ruled_loft(levels, feature);
    }
    let params = compute_loft_params(levels);
    if levels.len() >= 5
        && let Some(ts) = params.as_deref()
        && let Some(res) = try_build_not_a_knot_loft(levels, ts, feature, false)
    {
        return res;
    }
    let mut opts = LoftOptions::default();
    if let Some(ts) = params.as_ref() {
        opts = opts.parameters(ts.clone());
    }
    let mut best = loft_with(levels, None, false, &opts, feature)?;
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
    let matched_single_loop = levels.iter().all(|s| s.profile.loops.len() == 1)
        && levels.first().is_some_and(|s0| {
            let m = s0.profile.loops[0].segments.len();
            m > 0
                && levels
                    .iter()
                    .all(|s| s.profile.loops[0].segments.len() == m)
        });
    if !matched_single_loop {
        for tol_rad in [1e-3, 5e-3] {
            if let Some(cand) = try_clustered_connections_loft_mode(
                levels,
                feature,
                tol_rad,
                false,
                params.as_deref(),
            ) {
                try_adopt(cand, &mut best, &mut best_slivers, 1e-3);
                if best_slivers.is_empty() {
                    return Ok(best);
                }
            }
        }
    }
    Ok(best)
}

/// Build a ruled two-section (or fallback) loft, keeping the fast default path whenever no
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
        if let Some(cand) =
            try_clustered_connections_loft_mode(levels, feature, tol_rad, true, None)
        {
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
            if let Some(cand) = try_clustered_connections_loft_mode(
                &simplified_levels,
                feature,
                tol_rad,
                true,
                None,
            ) {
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
