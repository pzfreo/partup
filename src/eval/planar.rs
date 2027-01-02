//! SpringRep planar adapter. Resolve in sketch coordinates, retaining lines,
//! circular arcs and analytic ellipse parameters in the kernel-independent model.
mod ellipse;
mod gear;
mod lettering;
mod local_round;
mod svg;
use super::math::*;
use crate::{
    Error, Result as R,
    ast::*,
    ir::{Edge, ParameterType, Section},
};
use ellipse::{
    AnalyticEllipse, ellipse_biarc_region, ellipse_instances, has_ellipse, try_elliptic_section,
};
use gear::gear;
use springrep::{
    math::Vec2 as V,
    profile::{
        Profile as Native,
        region::{Geom, Loop, Op as Bool, Region, Seg},
    },
};
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::{PI, TAU},
};
fn error(e: impl std::fmt::Display) -> Error {
    Error::model(e.to_string())
}
fn angle(v: V) -> f64 {
    v.y.atan2(v.x)
}
fn polar(a: f64) -> V {
    V::new(a.cos(), a.sin())
}
fn array(v: V) -> [f64; 2] {
    [v.x, v.y]
}
// Refine a failed simplicity check only with a witness in both interiors.
fn crossing(first: &Geom, second: &Geom) -> Option<V> {
    use Geom::{Arc, Line};
    use springrep::tol::{LINEAR, TANGENT};
    match (first, second) {
        (&Line { a, b }, &Line { a: c, b: d }) => {
            let opposite =
                |a: f64, b: f64| (a > LINEAR && b < -LINEAR) || (b > LINEAR && a < -LINEAR);
            let u = (b - a) * a.dist(b).recip();
            let v = (d - c) * c.dist(d).recip();
            let det = u.cross(v);
            (det.abs() > TANGENT
                && opposite(u.cross(c - a), u.cross(d - a))
                && opposite(v.cross(a - c), v.cross(b - c)))
            .then(|| a + u * ((c - a).cross(v) / det))
        }
        (&Line { a, b }, arc @ &Arc { c, r, .. }) | (arc @ &Arc { c, r, .. }, &Line { a, b }) => {
            // The foot of the centre on the line bisects the chord.
            let len = a.dist(b);
            let u = (b - a) / len;
            let dist = u.cross(c - a).abs();
            if r - dist <= LINEAR {
                return None;
            }
            let half = ((r - dist) * (r + dist)).sqrt();
            let sine = half / r;
            if sine <= TANGENT {
                return None;
            }
            let foot = u.dot(c - a);
            [foot - half, foot + half].into_iter().find_map(|s| {
                let p = a + u * s;
                let t = arc.param(p);
                let margin = s.min(len - s).min(t.min(1. - t) * arc.len());
                (margin * sine > LINEAR && arc.at(t).dist(p) <= LINEAR).then_some(p)
            })
        }
        (
            &Arc { c, r, a0, sweep },
            &Arc {
                c: d,
                r: q,
                a0: b,
                sweep: w,
            },
        ) => {
            if c != d || r != q {
                // The radical axis is perpendicular to the line of centres.
                // Exclude both kinds of tangency before finding its chord.
                let distance = c.dist(d);
                let sum = r + q;
                let diff = (r - q).abs();
                if sum - distance <= LINEAR || distance - diff <= LINEAR {
                    return None;
                }
                let u = (d - c) / distance;
                let foot = c + u * (0.5 * (distance + (r - q) * sum / distance));
                let half =
                    ((sum - distance) * (sum + distance) * (distance - diff) * (distance + diff))
                        .sqrt()
                        / (2. * distance);
                let sine = distance * half / (r * q);
                let offset = V::new(-u.y, u.x) * half;
                return [foot + offset, foot - offset].into_iter().find(|&p| {
                    [(first, d, q), (second, c, r)]
                        .into_iter()
                        .all(|(arc, centre, radius)| {
                            let t = arc.param(p);
                            let span = t.min(1. - t);
                            if span * arc.len() * sine <= LINEAR || arc.at(t).dist(p) > LINEAR {
                                return false;
                            }
                            if sine > TANGENT {
                                return true;
                            }
                            // At shallow angles require an independent side change.
                            // Probe within each trimmed arc. The probes travel at
                            // most half the chord length, so the other intersection
                            // cannot be responsible for a sign change.
                            let step = (span * 0.5).min(half / arc.len());
                            let gap = |s| arc.at(s).dist(centre) - radius;
                            let (a, b) = (gap(t - step), gap(t + step));
                            a.min(b) < -LINEAR && a.max(b) > LINEAR
                        })
                });
            }
            // Identical carriers: lift the second interval across the seam.
            let lo = a0.min(a0 + sweep);
            let hi = lo + sweep.abs();
            let start = lo + (b.min(b + w) - lo).rem_euclid(TAU);
            [start - TAU, start].into_iter().find_map(|s| {
                let left = lo.max(s);
                let right = hi.min(s + w.abs());
                ((right - left) * r > 2. * LINEAR).then(|| c + polar((left + right) / 2.) * r)
            })
        }
    }
}
fn invalid_overlap(segs: &[Seg]) -> Option<V> {
    segs.iter().enumerate().find_map(|(i, first)| {
        segs[i + 1..]
            .iter()
            .find_map(|second| crossing(&first.geom, &second.geom))
    })
}
fn outline(edges: Vec<Geom>) -> R<Region> {
    checked_outline(edges, || None)
}
fn checked_outline(edges: Vec<Geom>, retrace: impl FnOnce() -> Option<V>) -> R<Region> {
    let tagged = edges
        .into_iter()
        .enumerate()
        .map(|(i, g)| (g, Some(i.to_string())))
        .collect();
    checked_outline_tagged(tagged, retrace)
}

fn checked_outline_tagged(
    edges: Vec<(Geom, Option<String>)>,
    retrace: impl FnOnce() -> Option<V>,
) -> R<Region> {
    if edges
        .iter()
        .any(|(g, _)| !g.len().is_finite() || g.len() < 1e-9)
    {
        return Err(Error::model("invalid or zero-length sketch edge"));
    }
    let segs = edges
        .into_iter()
        .map(|(geom, tag)| Seg {
            geom,
            names: tag.into_iter().collect(),
        })
        .collect();
    let r = Region {
        loops: vec![Loop { segs }],
    }
    .outline_ccw();
    if let Err(e) = r.check_simple() {
        if matches!(e, springrep::Error::Unsupported(_))
            && let Some(p) = invalid_overlap(&r.loops[0].segs).or_else(retrace)
        {
            return Err(error(springrep::Error::InvalidInput(format!(
                "the region crosses itself near ({:.6}, {:.6})",
                p.x, p.y
            ))));
        }
        return Err(error(e));
    }
    Ok(r)
}
// Two equal rounds can consume their shared edge. Intersect the outer
// supporting lines and round that corner only if the full tangent disk
// stays inside the original convex polygon, including the short edge.
fn merged_round(pts: &[V], corners: &[f64]) -> Option<(Vec<V>, Vec<f64>)> {
    let n = pts.len();
    if n < 4 || corners.len() != n || corners.iter().filter(|&&r| r != 0.).count() != 2 {
        return None;
    }
    let i = (0..n).find(|&i| corners[i] > 0. && corners[i] == corners[(i + 1) % n])?;
    let r = corners[i];
    let at = |k: usize| pts[k % n];
    let dir = |k: usize| {
        let d = at(k + 1) - at(k);
        d * (1. / d.norm())
    };
    let u = dir(i + n - 1);
    let v = dir(i + 1);
    let det = u.cross(v);
    if det.abs() < 1e-10 {
        return None;
    }
    let sign = det.signum();
    let delta = at(i + 1) - at(i);
    let corner = at(i) + u * (delta.cross(v) / det);
    let center = corner + (v - u) * (r / det.abs());
    for k in 0..n {
        let edge = dir(k);
        if sign * edge.cross(dir(k + 1)) <= 0. || sign * edge.cross(center - at(k)) < r - 1e-10 * r
        {
            return None;
        }
    }
    let mut points = pts.to_vec();
    let mut radii = corners.to_vec();
    points[i] = corner;
    points.remove((i + 1) % n);
    radii.remove((i + 1) % n);
    Some((points, radii))
}

// When an inset loses a support, intersect the translated half-planes.
// This is exact for convex polygons. Never convexify a concave input.
fn convex_inset(lp: &Loop, distance: f64) -> Option<Region> {
    let mut points = vec![];
    for s in &lp.segs {
        let Geom::Line { a, .. } = s.geom else {
            return None;
        };
        points.push(a);
    }
    let n = points.len();
    if !(3..=8192).contains(&n)
        || (0..n).any(|i| {
            let a = points[i];
            let b = points[(i + 1) % n];
            (b - a).cross(points[(i + 2) % n] - b) < 0.
        })
    {
        return None;
    }
    for seg in &lp.segs {
        let t = seg.geom.tangent(0.);
        let side = |p| t.cross(p - seg.geom.start()) - distance;
        let mut prev = *points.last()?;
        let mut clipped = vec![];
        for p in points {
            let (u, v) = (side(prev), side(p));
            if (u < 0. && v > 0.) || (u > 0. && v < 0.) {
                clipped.push(prev + (p - prev) * (u / (u - v)));
            }
            if v >= 0. {
                clipped.push(p);
            }
            prev = p;
        }
        points = clipped;
    }
    plain_loop(&points).ok()
}

// For a convex tangent arc of radius r<=distance, its inward-shifted
// supporting inequalities are redundant given the two adjacent shifted
// line supports. Replace only this arc by the original tangent
// intersection before applying the existing exact offset construction.
fn convex_round_inset(lp: &Loop, distance: f64) -> Option<Region> {
    use springrep::tol::{ANGULAR, LINEAR};
    let n = lp.segs.len();
    if !(3..=8192).contains(&n) || !distance.is_finite() || distance <= 0. {
        return None;
    }
    let mut corners = Vec::new();
    for (i, seg) in lp.segs.iter().enumerate() {
        let g = &seg.geom;
        let prev = &lp.segs[(i + n - 1) % n].geom;
        let next = &lp.segs[(i + 1) % n].geom;
        match *g {
            Geom::Line { .. } => {
                if matches!(next, Geom::Line { .. }) && g.tangent(1.).cross(next.tangent(0.)) < 0. {
                    return None;
                }
            }
            Geom::Arc { r, sweep, .. } => {
                if !(0. < sweep && sweep < PI)
                    || !matches!((prev, next), (Geom::Line { .. }, Geom::Line { .. }))
                {
                    return None;
                }
                let u = prev.tangent(1.);
                let v = next.tangent(0.);
                if u.dist(g.tangent(0.)) > ANGULAR || v.dist(g.tangent(1.)) > ANGULAR {
                    return None;
                }
                if r <= distance {
                    let det = u.cross(v);
                    if det <= ANGULAR {
                        return None;
                    }
                    let corner = g.start() + u * ((g.end() - g.start()).cross(v) / det);
                    if (corner - prev.start()).dot(u) <= LINEAR
                        || (next.end() - corner).dot(v) <= LINEAR
                    {
                        return None;
                    }
                    corners.push((i, corner));
                }
            }
        }
    }
    if corners.is_empty() {
        return None;
    }
    let mut segs: Vec<_> = lp.segs.iter().cloned().map(Some).collect();
    for (i, corner) in corners {
        let before = segs[(i + n - 1) % n].as_mut()?;
        let Geom::Line { b, .. } = &mut before.geom else {
            return None;
        };
        *b = corner;
        let after = segs[(i + 1) % n].as_mut()?;
        let Geom::Line { a, .. } = &mut after.geom else {
            return None;
        };
        *a = corner;
        segs[i] = None;
    }
    let sharp = Region {
        loops: vec![Loop {
            segs: segs.into_iter().flatten().collect(),
        }],
    };
    let boundary = &sharp.loops[0].segs;
    if boundary
        .iter()
        .any(|s| !s.geom.len().is_finite() || s.geom.len() <= LINEAR)
    {
        return None;
    }
    sharp.check_simple().ok()?;
    let inset = sharp.offset(-distance).ok()?;
    let result = &inset.loops[0].segs;
    // Keep the established local adjacency, with no novel support
    // changes. The underlying offset checks orientation and simplicity.
    if result.len() != boundary.len() {
        return None;
    }
    for (source, target) in boundary.iter().zip(result) {
        match (&source.geom, &target.geom) {
            (Geom::Line { a, .. }, Geom::Line { a: b, .. }) => {
                let tangent = source.geom.tangent(0.);
                if tangent.dist(target.geom.tangent(0.)) > ANGULAR
                    || (tangent.cross(*b - *a) - distance).abs() > LINEAR
                {
                    return None;
                }
            }
            (Geom::Arc { c, r, a0, sweep }, Geom::Arc { c: d, r: q, .. }) => {
                if c.dist(*d) > LINEAR || (r - distance - q).abs() > LINEAR {
                    return None;
                }
                let expected = Geom::Arc {
                    c: *c,
                    r: r - distance,
                    a0: *a0,
                    sweep: *sweep,
                };
                if target.geom.start().dist(expected.start()) > LINEAR
                    || target.geom.end().dist(expected.end()) > LINEAR
                {
                    return None;
                }
            }
            _ => return None,
        }
    }
    // All final geometry must satisfy every shifted straight support.
    // For circular segments the maximum signed projection can occur
    // inside the arc, not only at its vertices.
    for line in boundary {
        if let Geom::Line { a, .. } = line.geom {
            let tangent = line.geom.tangent(0.);
            let side = |p: V| tangent.cross(p - a) - distance;
            for edge in result {
                let g = &edge.geom;
                if side(g.start()) < -LINEAR || side(g.end()) < -LINEAR {
                    return None;
                }
                if let Geom::Arc { c, r, .. } = *g {
                    let p = c - tangent.perp() * r;
                    let t = g.param(p);
                    if (0.0..=1.0).contains(&t) && side(p) < -LINEAR {
                        return None;
                    }
                }
            }
        }
    }
    Some(inset)
}

// A concave tangent fillet vanishes once its parallel reaches the
// centre. Extend its two straight tangents to the original sharp corner,
// then offset the equivalent sharp profile by the full distance.
fn unround(lp: &Loop, distance: f64) -> Option<Region> {
    let n = lp.segs.len();
    let mut edges = vec![];
    for i in 0..n {
        let g = &lp.segs[i].geom;
        if let Geom::Arc { r, sweep, .. } = *g
            && sweep < 0.
            && sweep > -PI
            && r <= distance
        {
            let before = &lp.segs[(i + n - 1) % n].geom;
            let after = &lp.segs[(i + 1) % n].geom;
            if !matches!((before, after), (Geom::Line { .. }, Geom::Line { .. })) {
                return None;
            }
            let u = before.tangent(1.);
            let v = after.tangent(0.);
            if u.dist(g.tangent(0.)) > springrep::tol::ANGULAR
                || v.dist(g.tangent(1.)) > springrep::tol::ANGULAR
            {
                return None;
            }
            if u.cross(v) >= -springrep::tol::ANGULAR {
                return None;
            }
            let corner = g.start() + u * ((g.end() - g.start()).cross(v) / u.cross(v));
            if (corner - before.start()).dot(u) <= 0. || (after.end() - corner).dot(v) <= 0. {
                return None;
            }
            edges.push((i, corner));
        }
    }
    if edges.is_empty() {
        return None;
    }
    let mut result: Vec<_> = lp.segs.iter().map(|s| Some(s.geom.clone())).collect();
    for (i, corner) in edges {
        if let Some(Geom::Line { b, .. }) = &mut result[(i + n - 1) % n] {
            *b = corner;
        }
        if let Some(Geom::Line { a, .. }) = &mut result[(i + 1) % n] {
            *a = corner;
        }
        result[i] = None;
    }
    outline(result.into_iter().flatten().collect())
        .ok()?
        .offset(distance)
        .ok()
}

// A short radial step between concentric arcs can consume both corners.
// Fit two opposed tangent arcs at half the step height. Their centres lie
// on the mean circle, one radius to either side of the radial line.
fn round_radial_steps(lp: &mut Loop, requested: f64) -> R<()> {
    let n = lp.segs.len();
    if n < 3 {
        return Ok(());
    }
    for i in (0..n).rev() {
        let len = lp.segs.len();
        let (a, b) = ((i + len - 1) % len, (i + 1) % len);
        let (
            Geom::Arc {
                c,
                r: r1,
                a0: start,
                sweep: s1,
            },
            Geom::Line { a: p, b: q },
            Geom::Arc {
                c: d,
                r: r2,
                a0: end,
                sweep: s2,
            },
        ) = (
            lp.segs[a].geom.clone(),
            lp.segs[i].geom.clone(),
            lp.segs[b].geom.clone(),
        )
        else {
            continue;
        };
        let r = (r1 - r2).abs() / 2.;
        if r <= 0.
            || r > requested
            || c.dist(d) > 1e-10
            || s1 * s2 <= 0.
            || ((p - c) / r1 - (q - d) / r2).norm() > 1e-10
        {
            continue;
        }
        let mean = (r1 + r2) / 2.;
        let delta = (r / mean).asin().copysign(s1);
        if s1.abs() <= delta.abs() || s2.abs() <= delta.abs() {
            return Err(Error::model("round consumes adjacent arc"));
        }
        lp.segs[a].geom = Geom::Arc {
            c,
            r: r1,
            a0: start,
            sweep: s1 - delta,
        };
        lp.segs[b].geom = Geom::Arc {
            c: d,
            r: r2,
            a0: end + delta,
            sweep: s2 - delta,
        };
        let theta = angle(p - c);
        let u = polar(theta - delta);
        let v = polar(theta + delta);
        let (first, last) = (c + u * mean, c + v * mean);
        let middle = (first + last) * 0.5;
        let arc = |center: V, from: V, to: V| {
            let (x, y) = (from - center, to - center);
            Seg {
                geom: Geom::Arc {
                    c: center,
                    r,
                    a0: angle(x),
                    sweep: x.cross(y).atan2(x.dot(y)),
                },
                names: Default::default(),
            }
        };
        lp.segs.splice(
            i..=i,
            [
                arc(first, c + u * r1, middle),
                arc(last, middle, c + v * r2),
            ],
        );
    }
    Ok(())
}
fn offset(region: Region, d: f64) -> R<Region> {
    region.offset(d).map_err(error).or_else(|err| {
        let [lp] = region.loops.as_slice() else {
            return Err(err);
        };
        if d < 0. {
            convex_inset(lp, -d).or_else(|| convex_round_inset(lp, -d))
        } else {
            unround(lp, d)
        }
        .ok_or(err)
    })
}

fn polygon(pts: &[V], corners: &[f64]) -> R<Region> {
    let n = pts.len();
    if !(3..=1024).contains(&n) || !(corners.len() <= 1 || corners.len() == n) {
        return Err(Error::model("invalid number of vertices or corner radii"));
    }
    let mut r = outline(
        (0..n)
            .map(|i| Geom::Line {
                a: pts[i],
                b: pts[(i + 1) % n],
            })
            .collect(),
    )?;
    if let Some((points, radii)) = merged_round(pts, corners) {
        return polygon(&points, &radii);
    }
    for i in 0..n {
        let radius = corners.get(i).or(corners.first()).copied().unwrap_or(0.);
        if radius < 0. {
            return Err(Error::model("negative corner radius"));
        }
        if radius > 0.
            && r.fillet(&((i + n - 1) % n).to_string(), &i.to_string(), radius)
                .map_err(error)?
                != 1
        {
            return Err(Error::model("could not round sketch corner"));
        }
    }
    r.check_simple().map_err(error)?;
    Ok(r)
}
// Linear isometry followed by a translation. Reflection also reverses winding.
fn transform(mut region: Region, delta: V, a: f64, mirror: bool) -> Region {
    let x = polar(a);
    let sign = if mirror { -1. } else { 1. };
    let apply = |p: V| delta + x * p.x + x.perp() * (sign * p.y);
    for lp in &mut region.loops {
        for s in &mut lp.segs {
            s.geom = match s.geom {
                Geom::Line { a, b } => Geom::Line {
                    a: apply(a),
                    b: apply(b),
                },
                Geom::Arc { c, r, a0, sweep } => Geom::Arc {
                    c: apply(c),
                    r,
                    a0: a + sign * a0,
                    sweep: sign * sweep,
                },
            };
            if mirror {
                s.geom = s.geom.reversed();
            }
        }
        if mirror {
            lp.segs.reverse();
        }
    }
    region
}
fn capsule(a: V, b: V, r: f64, s: f64) -> R<Region> {
    let d = b - a;
    if d.norm() <= (r - s).abs() {
        return Err(Error::model("slot endpoints overlap or coincide"));
    }
    let t = angle(d);
    let u = ((r - s) / d.norm()).acos();
    let lo = polar(t - u);
    let hi = polar(t + u);
    outline(vec![
        Geom::Line {
            a: a + lo * r,
            b: b + lo * s,
        },
        Geom::Arc {
            c: b,
            r: s,
            a0: t - u,
            sweep: 2. * u,
        },
        Geom::Line {
            a: b + hi * s,
            b: a + hi * r,
        },
        Geom::Arc {
            c: a,
            r,
            a0: t + u,
            sweep: TAU - 2. * u,
        },
    ])
}
fn region_bbox(field: &Region) -> Option<(V, V)> {
    let mut lo = V::new(f64::INFINITY, f64::INFINITY);
    let mut hi = V::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |p: V| {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
    };
    for s in field.segs() {
        match s.geom {
            Geom::Line { a, b } => {
                add(a);
                add(b);
            }
            Geom::Arc { c, r, a0, sweep } => {
                add(s.geom.start());
                add(s.geom.end());
                let lo_a = a0.min(a0 + sweep);
                let hi_a = a0.max(a0 + sweep);
                for k in 0..4 {
                    let base = k as f64 * std::f64::consts::FRAC_PI_2;
                    let t = lo_a + (base - lo_a).rem_euclid(TAU);
                    if t <= hi_a + 1e-12 {
                        add(c + polar(base) * r);
                    }
                }
            }
        }
    }
    (lo.x <= hi.x && lo.y <= hi.y).then_some((lo, hi))
}

// Generate lattice centres clipped to any closed planar region by boundary clearance.
// When `anchor` is given, the lattice phase is locked to `anchor`; otherwise the
// lattice is centred inside the region's bounding box.
fn spread_region(
    field: &Region,
    step: f64,
    margin: f64,
    stagger: bool,
    anchor: Option<V>,
    mut add: impl FnMut(V) -> R<()>,
) -> R<()> {
    if margin < 0. {
        return Err(Error::model("invalid spread margin"));
    }
    let (lo, hi) = region_bbox(field).ok_or_else(|| Error::model("empty spread"))?;
    let seg_count = field.segs().count();
    let accept = |p: V| {
        let distance = field
            .segs()
            .map(|s| s.geom.closest(p).0)
            .fold(f64::INFINITY, f64::min);
        if margin == 0. {
            distance <= 1e-9 || field.contains(p)
        } else {
            distance + 1e-9 >= margin && field.contains(p)
        }
    };
    let pitch = if stagger {
        step * 3_f64.sqrt() / 2.
    } else {
        step
    };
    if let Some(anchor) = anchor {
        let range = |min: f64,
                     max: f64,
                     origin: f64,
                     spacing: f64|
         -> R<Option<std::ops::RangeInclusive<i64>>> {
            let start = ((min + margin - origin) / spacing).ceil();
            let end = ((max - margin - origin) / spacing).floor();
            if !start.is_finite() || !end.is_finite() {
                return Err(Error::model("pattern expansion limit"));
            }
            if start > end {
                return Ok(None);
            }
            if start.abs().max(end.abs()) >= (1u64 << 52) as f64 || end - start >= 1024. {
                return Err(Error::model("pattern expansion limit"));
            }
            Ok(Some(start as i64..=end as i64))
        };
        let ys = range(lo.y, hi.y, anchor.y, pitch)?.ok_or_else(|| Error::model("empty spread"))?;
        let x_span = (hi.x - lo.x - 2. * margin) / step;
        if !x_span.is_finite() || x_span >= 1024. {
            return Err(Error::model("pattern expansion limit"));
        }
        let xs_est = x_span.floor().max(0.) as usize + 2;
        if ys
            .clone()
            .count()
            .saturating_mul(xs_est)
            .saturating_mul(seg_count)
            > 1024 * 1024
        {
            return Err(Error::model("pattern expansion limit"));
        }
        for y in ys {
            let x_origin = anchor.x
                + if stagger && y.rem_euclid(2) != 0 {
                    0.5 * step
                } else {
                    0.
                };
            let Some(xs) = range(lo.x, hi.x, x_origin, step)? else {
                continue;
            };
            for x in xs {
                let p = V::new(x_origin + x as f64 * step, anchor.y + y as f64 * pitch);
                if accept(p) {
                    add(p)?;
                }
            }
        }
        return Ok(());
    }
    let center = (lo + hi) * 0.5;
    let half = (hi - lo) * 0.5;
    if margin > half.x.min(half.y) {
        return Err(Error::model("invalid spread margin"));
    }
    let columns = (2. * (half.x - margin) / step).floor() + 1.;
    // Staggered rows grow in pairs about a row at the field centre.
    let rows = if stagger {
        2. * ((half.y - margin) / pitch).floor() + 1.
    } else {
        (2. * (half.y - margin) / pitch).floor() + 1.
    };
    // With a single column every second staggered row is empty.
    let max_rows = if stagger && columns == 1. {
        2. * 1024. - 1.
    } else {
        1024.
    };
    if !(1. ..=1024.).contains(&columns) || !(1. ..=max_rows).contains(&rows) {
        return Err(Error::model("pattern expansion limit"));
    }
    let (nx, ny) = (columns as usize, rows as usize);
    if nx.saturating_mul(ny).saturating_mul(seg_count) > 1024 * 1024 {
        return Err(Error::model("pattern expansion limit"));
    }
    for j in 0..ny {
        let n = nx - usize::from(stagger && j % 2 == 1);
        let y = (j as f64 - (rows - 1.) / 2.) * pitch;
        for i in 0..n {
            let x = (i as f64 - (n as f64 - 1.) / 2.) * step;
            let p = center + V::new(x, y);
            if accept(p) {
                add(p)?;
            }
        }
    }
    Ok(())
}

fn plain_loop(pts: &[V]) -> R<Region> {
    let n = pts.len();
    if !(3..=8192).contains(&n) {
        return Err(Error::model("invalid number of vertices"));
    }
    outline(
        (0..n)
            .map(|i| Geom::Line {
                a: pts[i],
                b: pts[(i + 1) % n],
            })
            .collect(),
    )
}

fn stroke_polyline(pts: &[V], w: f64) -> R<Region> {
    if pts.len() < 2 {
        return Err(Error::model("empty stroke"));
    }
    let h = w / 2.;
    // Collapse repeated consecutive vertices within linear tolerance first.
    let mut clean: Vec<V> = Vec::with_capacity(pts.len());
    for &p in pts {
        if clean
            .last()
            .is_none_or(|&prev| prev.dist(p) > springrep::tol::LINEAR)
        {
            clean.push(p);
        }
    }
    if clean.len() < 2 {
        return Err(Error::model("degenerate stroke"));
    }
    // Collapse forward-collinear interior vertices.
    let mut reduced: Vec<V> = Vec::with_capacity(clean.len());
    reduced.push(clean[0]);
    for i in 1..clean.len() - 1 {
        let a = *reduced.last().unwrap();
        let b = clean[i];
        let c = clean[i + 1];
        let u = (b - a) / a.dist(b);
        let v = (c - b) / b.dist(c);
        if u.cross(v).abs() <= springrep::tol::ANGULAR && u.dot(v) > 0. {
            continue;
        }
        reduced.push(b);
    }
    reduced.push(*clean.last().unwrap());

    let closed = reduced.len() >= 4
        && reduced.first().unwrap().dist(*reduced.last().unwrap()) <= springrep::tol::LINEAR;
    let fallback = || {
        let mut pieces: Vec<Region> = Vec::with_capacity(reduced.len() * 2);
        for p in reduced.windows(2) {
            if p[0].dist(p[1]) > springrep::tol::LINEAR {
                pieces.push(stroke(Geom::Line { a: p[0], b: p[1] }, w)?);
            }
        }
        if pieces.is_empty() {
            return Err(Error::model("degenerate stroke"));
        }
        // Fill non-tangent interior joints (and the closing joint for closed polylines)
        // so acute/miter-exceeding bends do not leave V-shaped outer notches.
        let joints: Vec<V> = if closed {
            reduced[..reduced.len() - 1].to_vec()
        } else {
            reduced[1..reduced.len() - 1].to_vec()
        };
        for pt in joints {
            pieces.push(Region::of(&Native::circle(pt, w)).map_err(error)?);
        }
        union(pieces)
    };

    // Closed polyline (first == last, at least 3 distinct vertices): build mitered ring.
    if closed {
        let verts = &reduced[..reduced.len() - 1];
        let m = verts.len();
        let mut normals = Vec::with_capacity(m);
        for i in 0..m {
            let d = verts[(i + 1) % m] - verts[i];
            let len = d.norm();
            if len <= springrep::tol::LINEAR {
                return fallback();
            }
            let u = d / len;
            normals.push(V::new(-u.y, u.x));
        }
        let mut left = Vec::with_capacity(m);
        let mut right = Vec::with_capacity(m);
        for i in 0..m {
            let prev = (i + m - 1) % m;
            let b = normals[prev] + normals[i];
            let denom = b.dot(normals[prev]);
            if denom < 0.125 {
                return fallback();
            }
            let off = b * (h / denom);
            left.push(verts[i] + off);
            right.push(verts[i] - off);
        }
        let signed_area = |ring: &[V]| -> f64 {
            ring.iter()
                .enumerate()
                .map(|(i, &p)| {
                    let q = ring[(i + 1) % ring.len()];
                    p.x * q.y - q.x * p.y
                })
                .sum::<f64>()
                * 0.5
        };
        let preserves_edges = |ring: &[V]| -> bool {
            (0..m).all(|i| {
                let orig = verts[(i + 1) % m] - verts[i];
                let off_e = ring[(i + 1) % m] - ring[i];
                off_e.dot(orig) > springrep::tol::LINEAR * orig.norm()
            })
        };
        let orig_area = signed_area(verts);
        let (outer, inner) = if signed_area(&left).abs() >= signed_area(&right).abs() {
            (left, right)
        } else {
            (right, left)
        };
        let outer_ok = preserves_edges(&outer) && signed_area(&outer) * orig_area > 0.0;
        let inner_ok = preserves_edges(&inner) && signed_area(&inner) * orig_area > 0.0;
        if outer_ok {
            if inner_ok
                && let (Ok(out_r), Ok(in_r)) = (plain_loop(&outer), plain_loop(&inner))
                && let Ok(ring) = combine(out_r, in_r, Bool::Cut)
                && !ring.loops.is_empty()
            {
                return Ok(ring);
            } else if !inner_ok && let Ok(solid_out) = plain_loop(&outer) {
                // Inward offset collapsed/inverted (stroke width >= interior clearance):
                // the stroke fills the entire interior without carving a phantom hole.
                return Ok(solid_out);
            }
        }
        return fallback();
    }

    let segs = reduced.len() - 1;
    let mut normals = Vec::with_capacity(segs);
    for i in 0..segs {
        let d = reduced[i + 1] - reduced[i];
        let len = d.norm();
        if len <= springrep::tol::LINEAR {
            return fallback();
        }
        let u = d / len;
        normals.push(V::new(-u.y, u.x));
    }

    let mut left = Vec::with_capacity(reduced.len());
    let mut right = Vec::with_capacity(reduced.len());
    left.push(reduced[0] + normals[0] * h);
    right.push(reduced[0] - normals[0] * h);
    for i in 1..segs {
        let b = normals[i - 1] + normals[i];
        let denom = b.dot(normals[i - 1]);
        // Miter limit 4*h (denom = 2*cos^2(theta/2) >= 0.125 -> ||off|| <= 4*h).
        if denom < 0.125 {
            return fallback();
        }
        let off = b * (h / denom);
        left.push(reduced[i] + off);
        right.push(reduced[i] - off);
    }
    left.push(reduced[segs] + normals[segs - 1] * h);
    right.push(reduced[segs] - normals[segs - 1] * h);

    // CCW contour: right edge forward, end butt cap, left edge backward, start butt cap.
    let mut poly = Vec::with_capacity(2 * reduced.len());
    poly.extend_from_slice(&right);
    poly.extend(left.into_iter().rev());
    match plain_loop(&poly) {
        Ok(region) => Ok(region),
        Err(_) => {
            // Self-crossing open polyline (e.g. a figure-4): union each mitered segment quad
            // directly so interior corners retain exact mitered geometry.
            let mut quads = Vec::with_capacity(segs);
            for i in 0..segs {
                let l0 = poly[2 * reduced.len() - 1 - i];
                let l1 = poly[2 * reduced.len() - 2 - i];
                let r0 = poly[i];
                let r1 = poly[i + 1];
                if let Ok(q) = polygon(&[r0, r1, l1, l0], &[]) {
                    quads.push(q);
                } else {
                    return fallback();
                }
            }
            union(quads).or_else(|_| fallback())
        }
    }
}

/// Offset a single primitive by `signed_h` along its left-hand normal (`+h` = left, `-h` = right).
fn offset_geom(edge: &Geom, signed_h: f64) -> R<Geom> {
    match *edge {
        Geom::Line { a, b } => {
            let d = b - a;
            let len = d.norm();
            if len <= springrep::tol::LINEAR {
                return Err(Error::model("degenerate stroke"));
            }
            let n = V::new(-d.y / len, d.x / len) * signed_h;
            Ok(Geom::Line { a: a + n, b: b + n })
        }
        Geom::Arc { c, r, a0, sweep } => {
            // Left normal points inward for CCW (`sweep > 0`) and outward for CW (`sweep < 0`).
            let nr = r - sweep.signum() * signed_h;
            if nr <= springrep::tol::LINEAR {
                return Err(Error::model("stroke width exceeds bend diameter"));
            }
            Ok(Geom::Arc {
                c,
                r: nr,
                a0,
                sweep,
            })
        }
    }
}

/// Exact signed area of a closed loop of line and circular-arc primitives via Green's theorem.
fn geom_loop_signed_area(segs: &[Geom]) -> f64 {
    let mut area = 0.0;
    for g in segs {
        let a = g.start();
        let b = g.end();
        area += 0.5 * (a.x * b.y - b.x * a.y);
        if let Geom::Arc { r, sweep, .. } = *g {
            area += 0.5 * r * r * (sweep - sweep.sin());
        }
    }
    area
}

/// Join a sequence of tagged offset primitives on one side of a stroke, mitering consecutive lines
/// (within miter limit 4*h) and connecting line/arc or arc/arc gaps with short bevel chords.
/// When `closed` is true, joins cyclically including the `n - 1 -> 0` closing joint.
fn join_offset_side_tagged(
    mut segs: Vec<(Geom, Option<String>)>,
    h: f64,
    closed: bool,
) -> Option<Vec<(Geom, Option<String>)>> {
    let n = segs.len();
    if n == 0 {
        return None;
    }
    let joint_count = if closed { n } else { n.saturating_sub(1) };
    let mut bridges: Vec<Option<Geom>> = vec![None; n];
    for i in 0..joint_count {
        let next = (i + 1) % n;
        let end = segs[i].0.end();
        let start = segs[next].0.start();
        let gap = end.dist(start);
        if gap <= 1e-6 {
            if let Geom::Line { b, .. } = &mut segs[i].0 {
                *b = start;
            } else if let Geom::Line { a, .. } = &mut segs[next].0 {
                *a = end;
            }
            continue;
        }
        if let (Geom::Line { a: a0, b: b0 }, Geom::Line { a: a1, b: b1 }) =
            (segs[i].0.clone(), segs[next].0.clone())
        {
            let d0 = b0 - a0;
            let d1 = b1 - a1;
            let denom = d0.cross(d1);
            if denom.abs() > 1e-12 * d0.norm() * d1.norm() {
                let t = (a1 - a0).cross(d1) / denom;
                let meet = a0 + d0 * t;
                if meet.dist(b0) <= 4.0 * h + 1e-6
                    && (meet - a0).dot(d0) > springrep::tol::LINEAR * d0.norm()
                    && (b1 - meet).dot(d1) > springrep::tol::LINEAR * d1.norm()
                {
                    segs[i].0 = Geom::Line { a: a0, b: meet };
                    segs[next].0 = Geom::Line { a: meet, b: b1 };
                    continue;
                }
            }
            return None;
        }
        if gap <= 2.0 * h + 1e-6 {
            bridges[i] = Some(Geom::Line { a: end, b: start });
            continue;
        }
        return None;
    }
    let mut out = Vec::with_capacity(n * 2);
    for (seg, bridge) in segs.into_iter().zip(bridges) {
        out.push(seg);
        if let Some(b) = bridge {
            out.push((b, None));
        }
    }
    Some(out)
}

fn stroke_chain_tagged(raw_tagged: &[(Geom, Option<String>)], w: f64) -> R<Region> {
    if raw_tagged.is_empty() {
        return Err(Error::model("empty stroke"));
    }
    if raw_tagged.iter().all(|(_, t)| t.is_none()) {
        let edges: Vec<Geom> = raw_tagged.iter().map(|(g, _)| g.clone()).collect();
        return stroke_chain(&edges, w);
    }
    // Coalesce sub-`tol::LINEAR` line micro-chords (which `flatten_bspline_to_lines` can emit
    // down to `1e-9 mm`) so `offset_geom` never aborts with `"degenerate stroke"`.
    let mut cleaned: Vec<(Geom, Option<String>)> = Vec::with_capacity(raw_tagged.len());
    for (g, t) in raw_tagged {
        if let Geom::Line { a, b } = *g
            && a.dist(b) <= springrep::tol::LINEAR
        {
            if let Some((Geom::Line { b: prev_b, .. }, _)) = cleaned.last_mut()
                && prev_b.dist(a) <= springrep::tol::LINEAR
            {
                *prev_b = b;
            }
            continue;
        }
        if let Geom::Line { a, b } = *g
            && let Some(prev_end) = cleaned.last().map(|(pg, _)| pg.end())
            && prev_end.dist(a) <= springrep::tol::LINEAR
            && prev_end.dist(b) > springrep::tol::LINEAR
        {
            cleaned.push((Geom::Line { a: prev_end, b }, t.clone()));
            continue;
        }
        cleaned.push((g.clone(), t.clone()));
    }
    if cleaned.is_empty() {
        let edges: Vec<Geom> = raw_tagged.iter().map(|(g, _)| g.clone()).collect();
        return stroke_chain(&edges, w);
    }
    let tagged = cleaned.as_slice();
    let h = w / 2.;
    let n = tagged.len();
    let closed = tagged[0].0.start().dist(tagged[n - 1].0.end()) <= springrep::tol::LINEAR;
    let right_raw: Vec<(Geom, Option<String>)> = tagged
        .iter()
        .map(|(g, t)| Ok((offset_geom(g, -h)?, t.as_ref().map(|s| format!("{s}r__")))))
        .collect::<R<_>>()?;
    let left_raw: Vec<(Geom, Option<String>)> = tagged
        .iter()
        .map(|(g, t)| Ok((offset_geom(g, h)?, t.as_ref().map(|s| format!("{s}l__")))))
        .collect::<R<_>>()?;
    let plain_edges: Vec<Geom> = tagged.iter().map(|(g, _)| g.clone()).collect();
    if closed {
        if let (Some(right), Some(left)) = (
            join_offset_side_tagged(right_raw, h, true),
            join_offset_side_tagged(left_raw, h, true),
        ) {
            let orig_area = geom_loop_signed_area(&plain_edges);
            let r_geoms: Vec<Geom> = right.iter().map(|(g, _)| g.clone()).collect();
            let l_geoms: Vec<Geom> = left.iter().map(|(g, _)| g.clone()).collect();
            let r_area = geom_loop_signed_area(&r_geoms);
            let l_area = geom_loop_signed_area(&l_geoms);
            let (outer_segs, inner_segs, outer_area, inner_area) = if r_area.abs() >= l_area.abs() {
                (right, left, r_area, l_area)
            } else {
                (left, right, l_area, r_area)
            };
            if outer_area * orig_area > 0.0
                && let Ok(out_r) = checked_outline_tagged(outer_segs, || None)
            {
                if inner_area * orig_area > 0.0
                    && let Ok(in_r) = checked_outline_tagged(inner_segs, || None)
                    && let Ok(ring) = combine(out_r.clone(), in_r, Bool::Cut)
                    && !ring.loops.is_empty()
                {
                    return Ok(ring);
                }
                if inner_area * orig_area <= 0.0 {
                    return Ok(out_r);
                }
            }
        }
    } else if let (Some(right), Some(left)) = (
        join_offset_side_tagged(right_raw.clone(), h, false),
        join_offset_side_tagged(left_raw.clone(), h, false),
    ) {
        let mut contour = Vec::with_capacity(right.len() + left.len() + 2);
        contour.extend_from_slice(&right);
        let r_end = right[right.len() - 1].0.end();
        let l_end = left[left.len() - 1].0.end();
        if r_end.dist(l_end) > springrep::tol::LINEAR {
            contour.push((Geom::Line { a: r_end, b: l_end }, None));
        }
        for (g, t) in left.into_iter().rev() {
            contour.push((g.reversed(), t));
        }
        let l_start = contour[contour.len() - 1].0.end();
        let r_start = contour[0].0.start();
        if l_start.dist(r_start) > springrep::tol::LINEAR {
            contour.push((
                Geom::Line {
                    a: l_start,
                    b: r_start,
                },
                None,
            ));
        }
        if let Ok(region) = checked_outline_tagged(contour, || None) {
            return Ok(region);
        }
    }
    stroke_chain(&plain_edges, w)
}

/// Join a sequence of offset primitives on one side of a stroke, mitering consecutive lines
/// (within miter limit 4*h) and connecting line/arc or arc/arc gaps with short bevel chords.
/// When `closed` is true, joins cyclically including the `n - 1 -> 0` closing joint.
fn join_offset_side(mut segs: Vec<Geom>, h: f64, closed: bool) -> Option<Vec<Geom>> {
    let n = segs.len();
    if n == 0 {
        return None;
    }
    let joint_count = if closed { n } else { n.saturating_sub(1) };
    let mut bridges: Vec<Option<Geom>> = vec![None; n];
    for i in 0..joint_count {
        let next = (i + 1) % n;
        let end = segs[i].end();
        let start = segs[next].start();
        let gap = end.dist(start);
        if gap <= 1e-6 {
            if let Geom::Line { b, .. } = &mut segs[i] {
                *b = start;
            } else if let Geom::Line { a, .. } = &mut segs[next] {
                *a = end;
            }
            continue;
        }
        if let (Geom::Line { a: a0, b: b0 }, Geom::Line { a: a1, b: b1 }) =
            (segs[i].clone(), segs[next].clone())
        {
            let d0 = b0 - a0;
            let d1 = b1 - a1;
            let denom = d0.cross(d1);
            if denom.abs() > 1e-12 * d0.norm() * d1.norm() {
                let t = (a1 - a0).cross(d1) / denom;
                let meet = a0 + d0 * t;
                if meet.dist(b0) <= 4.0 * h + 1e-6
                    && (meet - a0).dot(d0) > springrep::tol::LINEAR * d0.norm()
                    && (b1 - meet).dot(d1) > springrep::tol::LINEAR * d1.norm()
                {
                    segs[i] = Geom::Line { a: a0, b: meet };
                    segs[next] = Geom::Line { a: meet, b: b1 };
                    continue;
                }
            }
            return None;
        }
        // Line/arc or arc/arc offset transition: connect the offset endpoints directly when
        // they are reasonably close (avoiding wild jumps on sharp reversals).
        if gap <= 2.0 * h + 1e-6 {
            bridges[i] = Some(Geom::Line { a: end, b: start });
            continue;
        }
        return None;
    }
    let mut out = Vec::with_capacity(n * 2);
    for (seg, bridge) in segs.into_iter().zip(bridges) {
        out.push(seg);
        if let Some(b) = bridge {
            out.push(b);
        }
    }
    Some(out)
}

/// Build a flat butt-capped, miter-joined constant-width strip along an open or closed chain of
/// line/arc edges, falling back to unioning per-segment mitered strips when the chain self-crosses
/// (e.g. letterforms like `R` or `6`).
fn stroke_chain(edges: &[Geom], w: f64) -> R<Region> {
    if edges.is_empty() {
        return Err(Error::model("empty stroke"));
    }
    if edges.iter().all(|g| matches!(g, Geom::Line { .. })) {
        let mut pts = Vec::with_capacity(edges.len() + 1);
        pts.push(edges[0].start());
        for g in edges {
            pts.push(g.end());
        }
        return stroke_polyline(&pts, w);
    }
    let h = w / 2.;
    let closed = edges[0].start().dist(edges[edges.len() - 1].end()) <= springrep::tol::LINEAR;
    if closed {
        let right_raw: Vec<Geom> = edges.iter().map(|g| offset_geom(g, -h)).collect::<R<_>>()?;
        let left_raw: Vec<Geom> = edges.iter().map(|g| offset_geom(g, h)).collect::<R<_>>()?;
        if let (Some(right), Some(left)) = (
            join_offset_side(right_raw, h, true),
            join_offset_side(left_raw, h, true),
        ) {
            let orig_area = geom_loop_signed_area(edges);
            let r_area = geom_loop_signed_area(&right);
            let l_area = geom_loop_signed_area(&left);
            let (outer_segs, inner_segs, outer_area, inner_area) = if r_area.abs() >= l_area.abs() {
                (right, left, r_area, l_area)
            } else {
                (left, right, l_area, r_area)
            };
            if outer_area * orig_area > 0.0
                && let Ok(out_r) = outline(outer_segs)
            {
                if inner_area * orig_area > 0.0
                    && let Ok(in_r) = outline(inner_segs)
                    && let Ok(ring) = combine(out_r.clone(), in_r, Bool::Cut)
                    && !ring.loops.is_empty()
                {
                    return Ok(ring);
                }
                if inner_area * orig_area <= 0.0 {
                    // Inward offset collapsed/inverted (stroke width >= interior clearance):
                    // the stroke fills the entire interior without carving a phantom hole.
                    return Ok(out_r);
                }
            }
        }
    } else {
        let right_raw: Vec<Geom> = edges.iter().map(|g| offset_geom(g, -h)).collect::<R<_>>()?;
        let left_raw: Vec<Geom> = edges.iter().map(|g| offset_geom(g, h)).collect::<R<_>>()?;
        if let (Some(right), Some(left)) = (
            join_offset_side(right_raw.clone(), h, false),
            join_offset_side(left_raw.clone(), h, false),
        ) {
            let mut contour = Vec::with_capacity(right.len() + left.len() + 2);
            contour.extend_from_slice(&right);
            let r_end = right[right.len() - 1].end();
            let l_end = left[left.len() - 1].end();
            if r_end.dist(l_end) > springrep::tol::LINEAR {
                contour.push(Geom::Line { a: r_end, b: l_end });
            }
            for g in left.into_iter().rev() {
                contour.push(g.reversed());
            }
            let l_start = contour[contour.len() - 1].end();
            let r_start = contour[0].start();
            if l_start.dist(r_start) > springrep::tol::LINEAR {
                contour.push(Geom::Line {
                    a: l_start,
                    b: r_start,
                });
            }
            if let Ok(region) = outline(contour) {
                return Ok(region);
            }
            // Self-crossing open chain (e.g. `R` or `6`): union mitered per-segment strips
            // plus bevel wedges across any tiny non-tangent offset gap so corners keep their
            // mitered/beveled profile without adding extraneous round disks.
            let mut r_seg = right_raw;
            let mut l_seg = left_raw;
            for i in 0..edges.len().saturating_sub(1) {
                for side in [&mut r_seg, &mut l_seg] {
                    let end = side[i].end();
                    let start = side[i + 1].start();
                    if end.dist(start) <= 1e-6 {
                        if let Geom::Line { b, .. } = &mut side[i] {
                            *b = start;
                        } else if let Geom::Line { a, .. } = &mut side[i + 1] {
                            *a = end;
                        }
                    } else if let (Geom::Line { a: a0, b: b0 }, Geom::Line { a: a1, b: b1 }) =
                        (side[i].clone(), side[i + 1].clone())
                    {
                        let (d0, d1) = (b0 - a0, b1 - a1);
                        let denom = d0.cross(d1);
                        if denom.abs() > 1e-12 * d0.norm() * d1.norm() {
                            let t = (a1 - a0).cross(d1) / denom;
                            let meet = a0 + d0 * t;
                            if meet.dist(b0) <= 4.0 * h + 1e-6
                                && (meet - a0).dot(d0) > springrep::tol::LINEAR * d0.norm()
                                && (b1 - meet).dot(d1) > springrep::tol::LINEAR * d1.norm()
                            {
                                side[i] = Geom::Line { a: a0, b: meet };
                                side[i + 1] = Geom::Line { a: meet, b: b1 };
                            }
                        }
                    }
                }
            }
            let mut pieces = Vec::with_capacity(edges.len() * 2);
            let mut ok = true;
            for i in 0..edges.len() {
                let (rs, re) = (r_seg[i].start(), r_seg[i].end());
                let (ls, le) = (l_seg[i].start(), l_seg[i].end());
                let mut loop_segs = vec![r_seg[i].clone()];
                if re.dist(le) > springrep::tol::LINEAR {
                    loop_segs.push(Geom::Line { a: re, b: le });
                }
                loop_segs.push(l_seg[i].reversed());
                if ls.dist(rs) > springrep::tol::LINEAR {
                    loop_segs.push(Geom::Line { a: ls, b: rs });
                }
                if let Ok(piece) = outline(loop_segs) {
                    pieces.push(piece);
                } else {
                    ok = false;
                    break;
                }
                if i + 1 < edges.len() {
                    let pivot = edges[i].end();
                    for (a, b) in [
                        (r_seg[i].end(), r_seg[i + 1].start()),
                        (l_seg[i + 1].start(), l_seg[i].end()),
                    ] {
                        if a.dist(b) > springrep::tol::LINEAR
                            && (a - pivot).cross(b - pivot).abs() > 1e-10
                            && let Ok(tri) = polygon(&[pivot, a, b], &[])
                        {
                            pieces.push(tri);
                        }
                    }
                }
            }
            if ok
                && !pieces.is_empty()
                && let Ok(merged) = union(pieces)
            {
                return Ok(merged);
            }
        }
    }
    // Fallback for closed mixed paths or extreme miter breaks: union flat-capped segments
    // with corner fill disks at non-tangent interior joints.
    let mut pieces = Vec::with_capacity(edges.len() * 2);
    for g in edges {
        pieces.push(stroke(g.clone(), w)?);
    }
    let joint_count = if closed {
        edges.len()
    } else {
        edges.len().saturating_sub(1)
    };
    for i in 0..joint_count {
        let next = (i + 1) % edges.len();
        let u = edges[i].tangent(1.);
        let v = edges[next].tangent(0.);
        if u.cross(v).abs() > springrep::tol::TANGENT || u.dot(v) <= 0. {
            pieces.push(Region::of(&Native::circle(edges[i].end(), w)).map_err(error)?);
        }
    }
    union(pieces)
}

fn stroke(edge: Geom, w: f64) -> R<Region> {
    let h = w / 2.;
    let right = offset_geom(&edge, -h)?;
    let left = offset_geom(&edge, h)?;
    let (r_start, r_end) = (right.start(), right.end());
    let (l_start, l_end) = (left.start(), left.end());
    outline(vec![
        right,
        Geom::Line { a: r_end, b: l_end },
        left.reversed(),
        Geom::Line {
            a: l_start,
            b: r_start,
        },
    ])
}
fn scale_region(mut region: Region, factor: f64) -> Option<Region> {
    for lp in &mut region.loops {
        for s in &mut lp.segs {
            s.geom = match s.geom {
                Geom::Line { a, b } => {
                    let na = a * factor;
                    let nb = b * factor;
                    if !na.x.is_finite()
                        || !na.y.is_finite()
                        || !nb.x.is_finite()
                        || !nb.y.is_finite()
                    {
                        return None;
                    }
                    Geom::Line { a: na, b: nb }
                }
                Geom::Arc { c, r, a0, sweep } => {
                    let nc = c * factor;
                    let nr = r * factor;
                    if !nc.x.is_finite() || !nc.y.is_finite() || !nr.is_finite() {
                        return None;
                    }
                    Geom::Arc {
                        c: nc,
                        r: nr,
                        a0,
                        sweep,
                    }
                }
            };
        }
    }
    Some(region)
}

fn combine(a: Region, b: Region, op: Bool) -> R<Region> {
    if a.segs().count() + b.segs().count() > 8192 {
        return Err(Error::model("profile edge limit"));
    }
    match a.combine(&b, op) {
        Ok(r) => Ok(r),
        Err(err) => {
            // Exact powers of two scale IEEE 754 coordinates with zero mantissa rounding,
            // moving sub-micron near-tangent arc/line intersections clear of `tol::LINEAR`.
            for factor in [16., 64., 256., 1024.] {
                let (Some(sa), Some(sb)) = (
                    scale_region(a.clone(), factor),
                    scale_region(b.clone(), factor),
                ) else {
                    break;
                };
                if let Ok(scaled) = sa.combine(&sb, op)
                    && let Some(unscaled) = scale_region(scaled, 1. / factor)
                    && (op != Bool::Add || !unscaled.loops.is_empty())
                    && unscaled.check_simple().is_ok()
                {
                    return Ok(unscaled);
                }
            }
            Err(error(err))
        }
    }
}
fn union_plain(mut regions: Vec<Region>) -> R<Region> {
    if regions.is_empty() {
        return Err(Error::model("empty pattern or stroke"));
    }
    while regions.len() > 1 {
        let mut next = vec![];
        let mut iter = regions.into_iter();
        while let Some(a) = iter.next() {
            next.push(if let Some(b) = iter.next() {
                if a.segs().count() + b.segs().count() > 8192 {
                    return Err(Error::model("profile edge limit"));
                }
                a.combine(&b, Bool::Add).map_err(error)?
            } else {
                a
            });
        }
        regions = next;
    }
    Ok(regions.pop().unwrap())
}
fn union(regions: Vec<Region>) -> R<Region> {
    if regions.is_empty() {
        return Err(Error::model("empty pattern or stroke"));
    }
    if regions.len() == 1 {
        return Ok(regions.into_iter().next().unwrap());
    }
    match union_plain(regions.clone()) {
        Ok(r) => Ok(r),
        Err(err) => {
            if err.message().contains("profile edge limit") {
                return Err(err);
            }
            // Re-run the full multi-region union at exact power-of-two scale so
            // earlier pairwise steps cannot bake sub-micron endpoint gaps into
            // intermediate loops before a later grazing intersection.
            for factor in [16., 64., 256., 1024.] {
                let Some(scaled_in) = regions
                    .iter()
                    .cloned()
                    .map(|r| scale_region(r, factor))
                    .collect::<Option<Vec<_>>>()
                else {
                    break;
                };
                if let Ok(scaled) = union_plain(scaled_in)
                    && let Some(unscaled) = scale_region(scaled, 1. / factor)
                    && !unscaled.loops.is_empty()
                    && unscaled.check_simple().is_ok()
                {
                    return Ok(unscaled);
                }
            }
            Err(err)
        }
    }
}
const SIDE_TAG_PREFIX: &str = "__partup_side_";
const SPLINE_RUN_TAG_PREFIX: &str = "__partup_spline_run_";

struct SideTrack {
    next_id: std::cell::Cell<usize>,
    ref_counts: std::cell::RefCell<BTreeMap<String, usize>>,
}

impl SideTrack {
    fn new() -> Self {
        Self {
            next_id: std::cell::Cell::new(1),
            ref_counts: std::cell::RefCell::new(BTreeMap::new()),
        }
    }

    fn fresh_tag(&self) -> String {
        let id = self.next_id.get();
        self.next_id.set(id + 1);
        format!("{SIDE_TAG_PREFIX}{id}__")
    }
}

fn collect_side_tags(region: &Region) -> BTreeSet<String> {
    let mut tags = BTreeSet::new();
    for s in region.segs() {
        for n in &s.names {
            if n.starts_with(SIDE_TAG_PREFIX) {
                tags.insert(n.clone());
            }
        }
    }
    tags
}

fn has_side_tag(region: &Region) -> bool {
    region
        .segs()
        .any(|s| s.names.iter().any(|n| n.starts_with(SIDE_TAG_PREFIX)))
}

fn retag_side(region: &mut Region, track: &SideTrack) {
    let mut map = BTreeMap::<String, String>::new();
    for lp in &mut region.loops {
        for s in &mut lp.segs {
            let old: Vec<String> = s
                .names
                .iter()
                .filter(|n| n.starts_with(SIDE_TAG_PREFIX))
                .cloned()
                .collect();
            if !old.is_empty() {
                s.names.retain(|n| !n.starts_with(SIDE_TAG_PREFIX));
                for k in old {
                    let fresh = map.entry(k).or_insert_with(|| track.fresh_tag());
                    s.names.insert(fresh.clone());
                }
            }
        }
    }
}

fn has_spline_tag(region: &Region) -> bool {
    region
        .segs()
        .any(|s| s.names.iter().any(|n| n.starts_with(SPLINE_RUN_TAG_PREFIX)))
}

fn geom_closest_point(g: &Geom, p: V) -> (f64, V, f64) {
    match g {
        &Geom::Line { a, b } => {
            let ab = b - a;
            let len2 = ab.dot(ab);
            if len2 <= 1e-24 {
                return (p.dist(a), a, 0.0);
            }
            let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
            let foot = a + ab * t;
            (p.dist(foot), foot, t)
        }
        arc @ Geom::Arc { .. } => {
            let t = arc.param(p).clamp(0.0, 1.0);
            let foot = arc.at(t);
            (p.dist(foot), foot, t)
        }
    }
}

fn trim_geom_end(g: &Geom, t: f64, p: V) -> Option<Geom> {
    match *g {
        Geom::Line { a, .. } => {
            (a.dist(p) > springrep::tol::LINEAR).then_some(Geom::Line { a, b: p })
        }
        Geom::Arc { c, r, a0, sweep } => {
            let ns = sweep * t;
            (r * ns.abs() > springrep::tol::LINEAR).then_some(Geom::Arc {
                c,
                r,
                a0,
                sweep: ns,
            })
        }
    }
}

fn trim_geom_start(g: &Geom, t: f64, p: V) -> Option<Geom> {
    match *g {
        Geom::Line { b, .. } => {
            (p.dist(b) > springrep::tol::LINEAR).then_some(Geom::Line { a: p, b })
        }
        Geom::Arc { c, r, a0, sweep } => {
            let rem = sweep * (1.0 - t);
            (r * rem.abs() > springrep::tol::LINEAR).then_some(Geom::Arc {
                c,
                r,
                a0: a0 + sweep * t,
                sweep: rem,
            })
        }
    }
}

/// Rolling-ball corner fillet fallback when at least one side of a sharp 2D corner belongs to a
/// chord-flattened `SPLINE_RUN_TAG_PREFIX` spline run whose individual end chord is shorter than
/// the fillet tangent setback.
fn fillet_across_spline_run(shape: &mut Region, id_a: &str, id_b: &str, radius: f64) -> bool {
    let mut found = None;
    for (li, lp) in shape.loops.iter().enumerate() {
        let n = lp.segs.len();
        if n < 3 {
            continue;
        }
        if let Some(ia) = (0..n)
            .find(|&k| lp.segs[k].names.contains(id_a) && lp.segs[(k + 1) % n].names.contains(id_b))
        {
            found = Some((li, ia, (ia + 1) % n));
            break;
        }
    }
    let Some((li, idx_a, idx_b)) = found else {
        return false;
    };
    let lp = &shape.loops[li];
    let n = lp.segs.len();
    let tag_a = lp.segs[idx_a]
        .names
        .iter()
        .find(|s| s.starts_with(SPLINE_RUN_TAG_PREFIX))
        .cloned();
    let tag_b = lp.segs[idx_b]
        .names
        .iter()
        .find(|s| s.starts_with(SPLINE_RUN_TAG_PREFIX))
        .cloned();
    if tag_a.is_none() && tag_b.is_none() {
        return false;
    }

    let u = lp.segs[idx_a].geom.tangent(1.0);
    let v = lp.segs[idx_b].geom.tangent(0.0);
    let cross = u.cross(v);
    if cross.abs() <= springrep::tol::TANGENT {
        return false;
    }
    let side = cross.signum();

    let mut chain_a = vec![idx_a];
    if let Some(ref ta) = tag_a {
        let mut cur = idx_a;
        while chain_a.len() + 1 < n {
            let prev = (cur + n - 1) % n;
            if prev == idx_b || !lp.segs[prev].names.contains(ta) {
                break;
            }
            chain_a.push(prev);
            cur = prev;
        }
    }
    let mut chain_b = vec![idx_b];
    if let Some(ref tb) = tag_b {
        let mut cur = idx_b;
        while chain_a.len() + chain_b.len() < n {
            let next = (cur + 1) % n;
            if chain_a.contains(&next) || !lp.segs[next].names.contains(tb) {
                break;
            }
            chain_b.push(next);
            cur = next;
        }
    }

    enum OffsetPiece {
        Seg {
            seg_idx: usize,
            orig: Geom,
            off: Geom,
            t0: f64,
            t1: f64,
        },
        Pivot {
            seg_idx: usize,
            pivot: V,
            r: f64,
            a0: f64,
            sweep: f64,
        },
    }
    impl OffsetPiece {
        fn eval(&self, s: f64) -> (V, usize, V, f64) {
            match *self {
                Self::Seg {
                    seg_idx,
                    ref orig,
                    ref off,
                    t0,
                    t1,
                } => {
                    let t = t0 + (t1 - t0) * s;
                    (off.at(t), seg_idx, orig.at(t), t)
                }
                Self::Pivot {
                    seg_idx,
                    pivot,
                    r,
                    a0,
                    sweep,
                } => (pivot + polar(a0 + sweep * s) * r, seg_idx, pivot, 1.0),
            }
        }
    }

    let mut raw_b = Vec::with_capacity(chain_b.len());
    for &ib in &chain_b {
        let orig = lp.segs[ib].geom.clone();
        let Ok(off) = offset_geom(&orig, side * radius) else {
            return false;
        };
        raw_b.push((ib, orig, off, 0.0_f64, 1.0_f64));
    }
    let mut pivots: Vec<Option<(V, f64, f64)>> = vec![None; raw_b.len()];
    for k in 0..raw_b.len().saturating_sub(1) {
        if let (Geom::Line { a: a0, b: b0 }, Geom::Line { a: a1, b: b1 }) =
            (raw_b[k].2.clone(), raw_b[k + 1].2.clone())
        {
            let d0 = b0 - a0;
            let d1 = b1 - a1;
            let denom = d0.cross(d1);
            let scale = d0.norm() * d1.norm();
            if denom * side > 1e-12 * scale {
                let s0 = (a1 - a0).cross(d1) / denom;
                let s1 = (a1 - a0).cross(d0) / denom;
                if (-0.25..=1.25).contains(&s0) && (-0.25..=1.25).contains(&s1) {
                    raw_b[k].4 = raw_b[k].4.min(s0.clamp(0.0, 1.0));
                    raw_b[k + 1].3 = raw_b[k + 1].3.max(s1.clamp(0.0, 1.0));
                }
            } else if denom * side < -1e-12 * scale {
                let pivot = raw_b[k].1.end();
                let ang0 = angle(b0 - pivot);
                let ang1 = angle(a1 - pivot);
                let mut sw = (ang1 - ang0).rem_euclid(TAU);
                if sw > PI {
                    sw -= TAU;
                }
                if sw.abs() > 1e-9 && sw.abs() < PI * 0.5 {
                    pivots[k] = Some((pivot, ang0, sw));
                }
            }
        }
    }
    let mut pieces = Vec::with_capacity(raw_b.len() * 2);
    for ((ib, orig, off, t0, t1), piv) in raw_b.into_iter().zip(pivots) {
        if t1 > t0 + 1e-9 {
            pieces.push(OffsetPiece::Seg {
                seg_idx: ib,
                orig,
                off,
                t0,
                t1,
            });
        }
        if let Some((pivot, a0, sweep)) = piv {
            pieces.push(OffsetPiece::Pivot {
                seg_idx: ib,
                pivot,
                r: radius,
                a0,
                sweep,
            });
        }
    }
    if pieces.is_empty() {
        return false;
    }

    let signed_dist_a = |c: V| -> (f64, usize, V, f64) {
        let mut best_u = f64::INFINITY;
        let mut best = (
            f64::NEG_INFINITY,
            chain_a[0],
            lp.segs[chain_a[0]].geom.end(),
            1.0,
        );
        for &ia in &chain_a {
            let (d, foot, t) = geom_closest_point(&lp.segs[ia].geom, c);
            if d < best_u {
                best_u = d;
                let tan = lp.segs[ia].geom.tangent(t);
                let lnorm = V::new(-tan.y, tan.x);
                let sd = if (c - foot).dot(lnorm) * side >= 0.0 {
                    d
                } else {
                    -d
                };
                best = (sd, ia, foot, t);
            }
        }
        best
    };

    let mut bracket = None;
    const STEPS: usize = 16;
    for (pi, piece) in pieces.iter().enumerate() {
        let (c0, _, _, _) = piece.eval(0.0);
        let mut prev_s = 0.0;
        let mut prev_f = signed_dist_a(c0).0 - radius;
        for step in 1..=STEPS {
            let s = step as f64 / STEPS as f64;
            let (c, _, _, _) = piece.eval(s);
            let f = signed_dist_a(c).0 - radius;
            if prev_f <= 0.0 && f >= 0.0 {
                bracket = Some((pi, prev_s, s));
                break;
            }
            prev_s = s;
            prev_f = f;
        }
        if bracket.is_some() {
            break;
        }
    }
    let Some((pi, mut lo, mut hi)) = bracket else {
        return false;
    };
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        let (c, _, _, _) = pieces[pi].eval(mid);
        if signed_dist_a(c).0 - radius <= 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let s_star = 0.5 * (lo + hi);
    let (c, idx_b_hit, p_b, t_b) = pieces[pi].eval(s_star);
    let (sd_a, idx_a_hit, p_a, t_a) = signed_dist_a(c);
    if (sd_a - radius).abs() > 1e-5 * radius.max(1.0) {
        return false;
    }

    let last_a = *chain_a.last().unwrap();
    let last_b = *chain_b.last().unwrap();
    if idx_a_hit == last_a && p_a.dist(lp.segs[idx_a_hit].geom.start()) <= springrep::tol::LINEAR {
        return false;
    }
    if idx_b_hit == last_b && p_b.dist(lp.segs[idx_b_hit].geom.end()) <= springrep::tol::LINEAR {
        return false;
    }

    let a0 = angle(p_a - c);
    let a1 = angle(p_b - c);
    let sweep = if side > 0.0 {
        (a1 - a0).rem_euclid(TAU)
    } else {
        -((a0 - a1).rem_euclid(TAU))
    };
    if !(1e-7..(PI - 1e-7)).contains(&sweep.abs()) {
        return false;
    }

    let trimmed_a = trim_geom_end(&lp.segs[idx_a_hit].geom, t_a, p_a).map(|geom| Seg {
        geom,
        names: lp.segs[idx_a_hit].names.clone(),
    });
    let trimmed_b = trim_geom_start(&lp.segs[idx_b_hit].geom, t_b, p_b).map(|geom| Seg {
        geom,
        names: lp.segs[idx_b_hit].names.clone(),
    });
    let fillet_seg = Seg {
        geom: Geom::Arc {
            c,
            r: radius,
            a0,
            sweep,
        },
        names: BTreeSet::new(),
    };

    let mut replaced = vec![false; n];
    let mut cur = idx_a_hit;
    loop {
        replaced[cur] = true;
        if cur == idx_b_hit {
            break;
        }
        cur = (cur + 1) % n;
    }

    let mut new_segs = Vec::with_capacity(n + 3);
    let mut inserted = false;
    for (k, &is_replaced) in replaced.iter().enumerate() {
        if is_replaced {
            if k == idx_a_hit {
                if let Some(sa) = trimmed_a.clone() {
                    new_segs.push(sa);
                }
                new_segs.push(fillet_seg.clone());
                if let Some(sb) = trimmed_b.clone() {
                    new_segs.push(sb);
                }
                inserted = true;
            }
        } else {
            new_segs.push(lp.segs[k].clone());
        }
    }
    if !inserted || new_segs.len() < 3 {
        return false;
    }

    let mut candidate = shape.clone();
    candidate.loops[li].segs = new_segs;
    if candidate.check_simple().is_err() {
        return false;
    }
    *shape = candidate;
    true
}

fn retag_spline(region: &mut Region, seq: &std::cell::Cell<usize>) {
    let mut map = BTreeMap::<String, String>::new();
    for lp in &mut region.loops {
        for s in &mut lp.segs {
            let old: Vec<String> = s
                .names
                .iter()
                .filter(|n| n.starts_with(SPLINE_RUN_TAG_PREFIX))
                .cloned()
                .collect();
            if !old.is_empty() {
                s.names.retain(|n| !n.starts_with(SPLINE_RUN_TAG_PREFIX));
                for k in old {
                    let fresh = map.entry(k).or_insert_with(|| {
                        let id = seq.get();
                        seq.set(id + 1);
                        format!("{SPLINE_RUN_TAG_PREFIX}{id}__")
                    });
                    s.names.insert(fresh.clone());
                }
            }
        }
    }
}

fn profile_inputs<'a>(p: &'a Profile, used: &mut BTreeSet<&'a str>) {
    match p {
        Profile::Reference(name) => {
            used.insert(name);
        }
        Profile::Combine(a, _, b) => {
            profile_inputs(a, used);
            profile_inputs(b, used);
        }
        Profile::Transform(p, t) => {
            if let Transform::Spread { field, .. } = t.as_ref() {
                profile_inputs(field, used);
            }
            profile_inputs(p, used);
        }
        Profile::Offset(p, _) | Profile::Round(p, _) => profile_inputs(p, used),
        _ => {}
    }
}

struct SketchEval<'a> {
    support: Option<&'a Section>,
    profiles: &'a [(String, Profile)],
    env: &'a Env,
    formulas: &'a super::Formulas<'a>,
    budget: &'a std::cell::Cell<usize>,
    spline_seq: &'a std::cell::Cell<usize>,
    names: BTreeMap<String, Region>,
    side_track: Option<&'a SideTrack>,
    svg_files: &'a BTreeMap<String, String>,
}
impl SketchEval<'_> {
    fn fresh_spline_tag(&self) -> String {
        let id = self.spline_seq.get();
        self.spline_seq.set(id + 1);
        format!("{SPLINE_RUN_TAG_PREFIX}{id}__")
    }
    fn p(&self, c: &[Expr; 2]) -> R<V> {
        Ok(V::new(length(&c[0], self.env)?, length(&c[1], self.env)?))
    }
    fn positive(&self, e: &Expr) -> R<f64> {
        let n = length(e, self.env)?;
        if n <= 0. {
            return Err(Error::model("expected positive length"));
        }
        Ok(n)
    }
    fn count(&self, e: &Expr) -> R<usize> {
        let n = typed(e, self.env, ParameterType::Count)?;
        if !(1. ..=1024.).contains(&n) {
            return Err(Error::model("count outside 1..1024"));
        }
        Ok(n as usize)
    }
    fn radians(&self, e: &Expr) -> R<f64> {
        Ok(typed(e, self.env, ParameterType::Angle)?.to_radians())
    }
    fn poly(&self, v: &[V], o: &Options) -> R<Region> {
        let corners = o
            .corners
            .iter()
            .map(|e| length(e, self.env))
            .collect::<R<Vec<_>>>()?;
        let center = o
            .center
            .as_ref()
            .map(|c| self.p(c))
            .transpose()?
            .unwrap_or(V::ZERO);
        let turn = o
            .turn
            .as_ref()
            .map(|e| self.radians(e))
            .transpose()?
            .unwrap_or(0.);
        let region = if corners.is_empty()
            && (3..=1024).contains(&v.len())
            && (v.windows(2).any(|pair| pair[0] == pair[1]) || v.first() == v.last())
        {
            // Repeated stations have exactly zero edge length. Retain the
            // original source indices of every surviving boundary edge.
            let edges: Vec<_> = v
                .iter()
                .zip(v.iter().cycle().skip(1))
                .enumerate()
                .filter(|(_, (a, b))| a != b)
                .map(|(i, (&a, &b))| (Geom::Line { a, b }, Some(i.to_string())))
                .collect();
            if edges.len() < 3 {
                return Err(Error::model("invalid number of nonzero polygon edges"));
            }
            checked_outline_tagged(edges, || None)?
        } else {
            polygon(v, &corners)?
        };
        Ok(transform(region, center, turn, false))
    }
    fn arc(&self, a: V, b: V, spec: &ArcSpec) -> R<Geom> {
        let d = b - a;
        if d.norm() < 1e-9 {
            return Err(Error::model("coincident arc endpoints"));
        }
        let (c, cw) = match spec {
            ArcSpec::Through(p) => {
                let v = self.p(p)? - a;
                let cross = d.cross(v);
                if cross.abs() < 1e-12 {
                    return Err(Error::model("collinear arc points"));
                }
                (
                    a + (d.perp() * v.dot(v) - v.perp() * d.dot(d)) / (2. * cross),
                    cross > 0.,
                )
            }
            ArcSpec::Center(c, cw) => (self.p(c)?, *cw),
            ArcSpec::Radius(r, cw) => {
                let r = self.positive(r)?;
                let h2 = r * r - d.dot(d) / 4.;
                if h2 < -1e-10 {
                    return Err(Error::model("arc radius too small"));
                }
                (
                    (a + b) / 2.
                        + d.perp() * (h2.max(0.).sqrt() / d.norm() * if *cw { -1. } else { 1. }),
                    *cw,
                )
            }
        };
        let r = a.dist(c);
        let r_end = b.dist(c);
        let delta = (r_end - r).abs();
        if delta > 1e-7 {
            let msg = if delta < 1e-4 {
                format!(
                    "unequal arc radii: start radius {r:.7} mm vs end radius {r_end:.7} mm (delta {delta:.7} mm); use higher-precision center coordinates, or arc(end, radius: R) / arc(end, through: pt)"
                )
            } else {
                format!(
                    "unequal arc radii: start radius {r:.4} mm vs end radius {r_end:.4} mm (delta {delta:.4} mm); use higher-precision center coordinates, or arc(end, radius: R) / arc(end, through: pt)"
                )
            };
            return Err(Error::model(msg));
        }
        let (c, r) = if delta > 0. {
            let chord = b - a;
            let chord_len = chord.norm();
            if chord_len > 1e-7 {
                let mid = (a + b) * 0.5;
                let dir = chord * (1. / chord_len);
                let proj = (c - mid).dot(dir);
                if proj.abs() <= 1e-6 {
                    let c_adj = c - dir * proj;
                    (c_adj, a.dist(c_adj))
                } else {
                    (c, r)
                }
            } else {
                (c, r)
            }
        } else {
            (c, r)
        };
        let a0 = angle(a - c);
        let delta = angle(b - c) - a0;
        let sweep = if cw {
            -(-delta).rem_euclid(TAU)
        } else {
            delta.rem_euclid(TAU)
        };
        Ok(Geom::Arc { c, r, a0, sweep })
    }
    fn flatten_bspline_to_lines(
        curve: &springrep::geom::BSpline,
        start_pt: V,
        end_pt: V,
        tag: Option<&str>,
        out: &mut Vec<(Geom, Option<String>)>,
    ) {
        let (u0, u1) = curve.domain();
        // Collect unique interior knots inside (u0, u1) so multi-span splines split cleanly at knots.
        let mut breaks = vec![u0];
        for &k in curve.knots() {
            if k > *breaks.last().unwrap() + 1e-12 && k < u1 - 1e-12 {
                breaks.push(k);
            }
        }
        breaks.push(u1);

        let eval2 = |u: f64| {
            let p = curve.eval(u);
            V::new(p.x, p.y)
        };
        let tan2 = |u: f64| {
            let d = curve.eval_ders(u, 1)[1];
            let n = d.x.hypot(d.y);
            if n > 1e-12 && n.is_finite() {
                Some(V::new(d.x / n, d.y / n))
            } else {
                None
            }
        };

        let spans = breaks.len().saturating_sub(1).max(1);
        let max_depth = if spans <= 8 {
            7
        } else {
            (1024 / spans).max(4).ilog2().min(7) as usize
        };
        const CHORD_TOL: f64 = 5e-4;
        const MAX_TURN_COS: f64 = 0.9945; // ~6 degrees

        fn seg_dist(p: V, a: V, b: V) -> f64 {
            let ab = b - a;
            let len2 = ab.dot(ab);
            if len2 <= 1e-24 {
                return p.dist(a);
            }
            let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
            p.dist(a + ab * t)
        }

        fn subdivide(
            eval2: &impl Fn(f64) -> V,
            tan2: &impl Fn(f64) -> Option<V>,
            (a, pa): (f64, V),
            (b, pb): (f64, V),
            depth: usize,
            max_depth: usize,
            pts: &mut Vec<V>,
        ) {
            let chord = pb - pa;
            let len = chord.norm();
            let mid_u = 0.5 * (a + b);
            let q1_u = 0.75 * a + 0.25 * b;
            let q3_u = 0.25 * a + 0.75 * b;
            let pm = eval2(mid_u);
            let pq1 = eval2(q1_u);
            let pq3 = eval2(q3_u);
            let dist = seg_dist(pm, pa, pb)
                .max(seg_dist(pq1, pa, pb))
                .max(seg_dist(pq3, pa, pb));
            // Check endpoint-to-midpoint tangents AND chord alignment so symmetric S-curves
            // with an inflection at mid_u (where ta == tb and pm lies on the chord) still subdivide.
            let chord_dir = (len > 1e-12).then(|| chord * (1.0 / len));
            let turn_ok = match (tan2(a), tan2(mid_u), tan2(b)) {
                (Some(ta), Some(tm), Some(tb)) => {
                    ta.dot(tm) >= MAX_TURN_COS
                        && tm.dot(tb) >= MAX_TURN_COS
                        && ta.dot(tb) >= MAX_TURN_COS
                        && chord_dir.is_none_or(|cd| {
                            ta.dot(cd) >= MAX_TURN_COS && tb.dot(cd) >= MAX_TURN_COS
                        })
                }
                _ => true,
            };
            if depth < max_depth && (dist > CHORD_TOL || !turn_ok) {
                subdivide(eval2, tan2, (a, pa), (mid_u, pm), depth + 1, max_depth, pts);
                subdivide(eval2, tan2, (mid_u, pm), (b, pb), depth + 1, max_depth, pts);
            } else {
                pts.push(pb);
            }
        }

        let start_len = out.len();
        let mut pts = vec![start_pt];
        for win in breaks.windows(2) {
            let (a, b) = (win[0], win[1]);
            let pa = *pts.last().unwrap();
            let pb = if (b - u1).abs() <= 1e-12 {
                end_pt
            } else {
                eval2(b)
            };
            subdivide(&eval2, &tan2, (a, pa), (b, pb), 0, max_depth, &mut pts);
        }
        if let Some(last) = pts.last_mut() {
            *last = end_pt;
        }
        let mut cursor = start_pt;
        for q in pts.into_iter().skip(1) {
            if cursor.dist(q) > 1e-9 {
                out.push((Geom::Line { a: cursor, b: q }, tag.map(str::to_owned)));
                cursor = q;
            }
        }
        if cursor.dist(end_pt) > 1e-12 {
            if out.len() > start_len
                && let Some((Geom::Line { b, .. }, _)) = out.last_mut()
            {
                *b = end_pt;
            } else if start_pt.dist(end_pt) > 1e-9 {
                out.push((
                    Geom::Line {
                        a: start_pt,
                        b: end_pt,
                    },
                    tag.map(str::to_owned),
                ));
            }
        }
    }

    fn path_with_curved_splines(
        &self,
        start: &[Expr; 2],
        steps: &[Step],
        width: Option<&Expr>,
        depth: usize,
    ) -> R<Region> {
        let centripetal = true;
        let first = self.p(start)?;
        let mut p = first;
        let mut runs = Vec::with_capacity(steps.len() + 1);
        let mut last_target = None;
        for step in steps {
            let mut pts = vec![p];
            let mut arc_run = None;
            match step {
                Step::Line(end) => {
                    let q = self.p(end)?;
                    last_target = Some(q);
                    pts.push(q);
                }
                Step::Spline(list, ..) => {
                    let points = self.positions_at(list, depth + 1)?;
                    if points.len() < 2 {
                        return Err(Error::model("spline requires two further points"));
                    }
                    last_target = points.last().copied();
                    pts.extend(points);
                }
                Step::Arc(to, spec) => {
                    let target = self.p(to)?;
                    let edge = self.arc(p, target, spec)?;
                    let Geom::Arc { c, r, a0, sweep } = edge else {
                        unreachable!()
                    };
                    let end = edge.end();
                    last_target = Some(target);
                    pts.push(end);
                    arc_run = Some(crate::ir::ArcRun {
                        center: array(c),
                        radius: r,
                        start: a0,
                        sweep,
                    });
                }
            }
            if arc_run.is_none() && pts.windows(2).any(|q| q[0].dist(q[1]) < 1e-9) {
                return Err(Error::model("repeated spline point"));
            }
            p = *pts.last().unwrap();
            runs.push(crate::ir::PathRun {
                points: pts.into_iter().map(array).collect(),
                smooth_start: matches!(step, Step::Spline(_, true, _)),
                smooth_end: matches!(step, Step::Spline(_, _, true)),
                centripetal,
                arc: arc_run,
            });
        }
        let explicitly_closed = last_target.is_some_and(|t| t.dist(first) <= 1e-8);
        if let Some(w_expr) = width {
            let w = self.positive(w_expr)?;
            let is_closed = explicitly_closed || p.dist(first) <= 1e-9;
            if !is_closed
                && (runs.first().is_some_and(|r| r.smooth_start)
                    || runs.last().is_some_and(|r| r.smooth_end))
            {
                return Err(Error::model(
                    "smooth endpoint needs a line or arc neighbour",
                ));
            }
            let mut tagged = Vec::new();
            for (i, run) in runs.iter().enumerate() {
                if let Some(a) = &run.arc {
                    tagged.push((
                        Geom::Arc {
                            c: V::new(a.center[0], a.center[1]),
                            r: a.radius,
                            a0: a.start,
                            sweep: a.sweep,
                        },
                        None,
                    ));
                } else if let [a, b] = run.points.as_slice() {
                    tagged.push((
                        Geom::Line {
                            a: V::new(a[0], a[1]),
                            b: V::new(b[0], b[1]),
                        },
                        None,
                    ));
                } else {
                    let curve = crate::step::smooth::interpolate_runs(&runs, i)?;
                    let p0 = run.points[0];
                    let p1 = *run.points.last().unwrap();
                    let spline_tag = self.fresh_spline_tag();
                    Self::flatten_bspline_to_lines(
                        &curve,
                        V::new(p0[0], p0[1]),
                        V::new(p1[0], p1[1]),
                        Some(&spline_tag),
                        &mut tagged,
                    );
                }
            }
            return stroke_chain_tagged(&tagged, w);
        }
        if p.dist(first) > if explicitly_closed { 1e-7 } else { 1e-9 } {
            runs.push(crate::ir::PathRun {
                points: vec![array(p), array(first)],
                smooth_start: false,
                smooth_end: false,
                centripetal,
                arc: None,
            });
        } else if runs.len() == 1 {
            return Err(Error::model(
                "single-spline loop requires a periodic curve, but spline(samples) uses open interpolation even when its endpoints coincide. Use separate segments to specify the intended outline",
            ));
        }
        // Preserve original source step indices on exact line/arc steps while tagging
        // multi-chord spline approximations with an internal non-numeric prefix so
        // `seg[k]` never shifts onto a spline chord and `round(...)` skips smooth interior chords.
        let mut edges: Vec<(Geom, Option<String>)> = Vec::new();
        for (i, run) in runs.iter().enumerate() {
            if let Some(a) = &run.arc {
                edges.push((
                    Geom::Arc {
                        c: V::new(a.center[0], a.center[1]),
                        r: a.radius,
                        a0: a.start,
                        sweep: a.sweep,
                    },
                    Some(i.to_string()),
                ));
            } else if let [a, b] = run.points.as_slice() {
                edges.push((
                    Geom::Line {
                        a: V::new(a[0], a[1]),
                        b: V::new(b[0], b[1]),
                    },
                    Some(i.to_string()),
                ));
            } else {
                let curve = crate::step::smooth::interpolate_runs(&runs, i)?;
                let p0 = run.points[0];
                let p1 = *run.points.last().unwrap();
                let spline_tag = self.fresh_spline_tag();
                Self::flatten_bspline_to_lines(
                    &curve,
                    V::new(p0[0], p0[1]),
                    V::new(p1[0], p1[1]),
                    Some(&spline_tag),
                    &mut edges,
                );
            }
        }
        checked_outline_tagged(edges, || None)
    }

    fn path(
        &self,
        start: &[Expr; 2],
        steps: &[Step],
        width: Option<&Expr>,
        depth: usize,
        allow_curved_splines: bool,
    ) -> R<Region> {
        let first = self.p(start)?;
        let mut p = first;
        let mut edges = vec![];
        if steps.is_empty() || steps.len() > 1024 {
            return Err(Error::model("invalid path length"));
        }
        let mut last_target = None;
        for step in steps {
            let (edge, target) = match step {
                Step::Spline(list, false, false) => {
                    // With chord parametrization, collinear samples advancing
                    // strictly along the chord interpolate the exact line.
                    let pts = self.positions_at(list, depth + 1)?;
                    let end = *pts.last().ok_or_else(|| Error::model("empty spline"))?;
                    let chord = end - p;
                    let mut last = p;
                    if pts.len() < 2 {
                        return Err(Error::model("spline requires two further points"));
                    }
                    let mut collinear = true;
                    for q in pts {
                        if (q - p).cross(chord) != 0.
                            || (q - last).dot(chord) <= 0.
                            || q.dist(last) < 1e-9
                        {
                            collinear = false;
                            break;
                        }
                        last = q;
                    }
                    if !collinear {
                        if allow_curved_splines {
                            return self.path_with_curved_splines(start, steps, width, depth);
                        }
                        return Err(Error::model(
                            "nonlinear spline paths need a standalone outline",
                        ));
                    }
                    (Geom::Line { a: p, b: end }, Some(end))
                }
                Step::Spline(..) => {
                    if allow_curved_splines {
                        return self.path_with_curved_splines(start, steps, width, depth);
                    }
                    return Err(Error::model("smooth splines need a standalone outline"));
                }
                Step::Line(to) => {
                    let end = self.p(to)?;
                    (Geom::Line { a: p, b: end }, Some(end))
                }
                Step::Arc(to, spec) => {
                    let end = self.p(to)?;
                    (self.arc(p, end, spec)?, Some(end))
                }
            };
            p = edge.end();
            last_target = target;
            edges.push(edge);
        }
        if let Some(w) = width {
            let w = self.positive(w)?;
            return stroke_chain(&edges, w);
        }
        let explicitly_closed = last_target.is_some_and(|t| t.dist(first) <= 1e-8);
        if p.dist(first) > if explicitly_closed { 1e-7 } else { 1e-8 } {
            edges.push(Geom::Line { a: p, b: first });
        }
        checked_outline(edges, || {
            // Trig evaluation of the previous arc's end may perturb the next
            // centre. Test exact carrier equality again with the declared
            // endpoints, without changing geometry used for construction.
            let mut arcs = vec![];
            let mut from = first;
            for step in steps {
                match step {
                    Step::Line(to) => from = self.p(to).ok()?,
                    Step::Spline(..) => return None,
                    Step::Arc(to, spec) => {
                        let end = self.p(to).ok()?;
                        let arc = self.arc(from, end, spec).ok()?;
                        if let Some(p) = arcs.iter().find_map(|other| crossing(other, &arc)) {
                            return Some(p);
                        }
                        arcs.push(arc);
                        from = end;
                    }
                }
            }
            None
        })
    }
    fn pattern(&self, r: Region, t: &Transform, depth: usize) -> R<Region> {
        use Transform::*;
        let mut copies = vec![];
        let mut add = |p: V, a: f64| -> R<()> {
            if copies.len() >= 1024 || (copies.len() + 1) * r.segs().count() > 8192 {
                return Err(Error::model("pattern expansion limit"));
            }
            copies.push(transform(r.clone(), p, a, false));
            Ok(())
        };
        match t {
            Move(c) => return Ok(transform(r, self.p(c)?, 0., false)),
            Turn(e) => return Ok(transform(r, V::ZERO, self.radians(e)?, false)),
            Mirror(x) => return Ok(transform(r, V::ZERO, if *x { 0. } else { PI }, true)),
            Spin(n, step) => {
                let n = self.count(n)?;
                let step = step
                    .as_ref()
                    .map(|e| self.radians(e))
                    .transpose()?
                    .unwrap_or(TAU / n as f64);
                for i in 0..n {
                    add(V::ZERO, step * i as f64)?;
                }
            }
            _ => {
                for p in self.positions_at(t, depth + 1)? {
                    add(p, 0.)?;
                }
            }
        }
        if copies.len() > 1 {
            if let Some(track) = self.side_track
                && has_side_tag(&r)
            {
                for copy in copies.iter_mut().skip(1) {
                    retag_side(copy, track);
                }
            }
            if has_spline_tag(&r) {
                for copy in copies.iter_mut().skip(1) {
                    retag_spline(copy, self.spline_seq);
                }
            }
        }
        union(copies)
    }
    fn positions(&self, t: &Transform) -> R<Vec<V>> {
        self.positions_at(t, 0)
    }
    fn positions_at(&self, t: &Transform, depth: usize) -> R<Vec<V>> {
        if depth > 64 {
            return Err(Error::model("sketch nesting limit"));
        }
        use Transform::*;
        let mut points = vec![];
        let mut add = |p| -> R<()> {
            if points.len() >= 1024 {
                return Err(Error::model("pattern expansion limit"));
            }
            points.push(p);
            Ok(())
        };
        match t {
            LiteralChoice(items, i) => {
                let index = typed(i, self.env, ParameterType::Count)?;
                if index < 0. || index >= items.len() as f64 {
                    return Err(Error::model("invalid pattern index").with_byte(i.span.start));
                }
                let mut selected = Vec::new();
                for (j, item) in items.iter().enumerate() {
                    let points = self.positions_at(item, depth + 1)?;
                    if j == index as usize {
                        selected = points;
                    }
                }
                return Ok(selected);
            }
            Choice(items, i) => {
                let index = typed(i, self.env, ParameterType::Count)?;
                if index < 0. {
                    return Err(Error::model("invalid pattern index"));
                }
                return self.positions_at(
                    items
                        .get(index as usize)
                        .ok_or_else(|| Error::model("invalid pattern index"))?,
                    depth + 1,
                );
            }
            Mirrored(list, axis) => {
                for p in self.positions_at(list, depth + 1)? {
                    add(p)?;
                    if axis != "x" && p.x != 0. {
                        add(V::new(-p.x, p.y))?;
                    }
                    if axis != "y" && p.y != 0. {
                        add(V::new(p.x, -p.y))?;
                    }
                    if axis == "both" && p.x != 0. && p.y != 0. {
                        add(-p)?;
                    }
                }
            }
            Plot(var, range, point) => {
                let [a, b, n] = range.as_ref();
                let (a, b, kind) = plot_bounds(a, b, self.env)?;
                let n = self.count(n)?;
                let mut local = self.env.clone();
                for i in 0..n {
                    local.insert(
                        var.clone(),
                        parameter(a + (b - a) * i as f64 / (n - 1).max(1) as f64, kind)?,
                    );
                    add(V::new(
                        length(&point[0], &local)?,
                        length(&point[1], &local)?,
                    ))?;
                }
            }
            Named(key) | QualifiedPoints(key, _) => {
                let byte = match t {
                    QualifiedPoints(_, byte) => *byte,
                    _ => 0,
                };
                if matches!(t, QualifiedPoints(..)) && !self.env.contains_key(&format!("{key}.0.x"))
                {
                    return Err(
                        Error::model(format!("unknown placement pattern {key}")).with_byte(byte)
                    );
                }
                for i in 0..=1024 {
                    if !self.env.contains_key(&format!("{key}.{i}.x")) {
                        break;
                    }
                    let coord = ["x", "y"].map(|axis| Expr {
                        span: byte..byte,
                        kind: ExprKind::Reference(format!("{key}.{i}.{axis}")),
                    });
                    add(self.p(&coord)?)?;
                }
            }
            Repeat(pts) => {
                for pt in pts {
                    add(self.p(pt)?)?;
                }
            }
            NamedPairs(pairs) => {
                for pair in pairs {
                    let point = match pair {
                        PlacementPair::Literal(coord) => self.p(coord)?,
                        PlacementPair::Named(name, byte) => {
                            if !self.env.contains_key(&format!("{name}.$0"))
                                || !self.env.contains_key(&format!("{name}.$1"))
                                || self.env.contains_key(&format!("{name}.$2"))
                            {
                                return Err(Error::model(format!(
                                    "expected bound coordinate pair {name}"
                                ))
                                .with_byte(*byte));
                            }
                            let coord = ["x", "y"].map(|axis| Expr {
                                span: *byte..*byte + name.len(),
                                kind: ExprKind::Reference(format!("{name}.{axis}")),
                            });
                            self.p(&coord)?
                        }
                    };
                    add(point)?;
                }
            }
            Spread {
                field,
                step,
                margin,
                stagger,
                center,
            } => {
                // Evaluate the field without side-provenance counting so a named construction
                // region used as both a spread field and an outer outline keeps single-copy identity.
                let field_ctx = SketchEval {
                    support: self.support,
                    profiles: self.profiles,
                    env: self.env,
                    formulas: self.formulas,
                    budget: self.budget,
                    spline_seq: self.spline_seq,
                    names: self.names.clone(),
                    side_track: None,
                    svg_files: self.svg_files,
                };
                let region = field_ctx.region(field, depth + 1)?;
                let step = self.positive(step)?;
                let margin = margin
                    .as_ref()
                    .map(|e| length(e, self.env))
                    .transpose()?
                    .unwrap_or(0.);
                let anchor = center.as_ref().map(|c| self.p(c)).transpose()?;
                spread_region(&region, step, margin, *stagger, anchor, add)?;
            }
            Row(a, b, n) => {
                let (a, b, n) = (self.p(a)?, self.p(b)?, self.count(n)?);
                for i in 0..n {
                    add(a.lerp(b, i as f64 / (n - 1).max(1) as f64))?;
                }
            }
            Grid(c, n, s) => {
                let (c, s) = (self.p(c)?, self.p(s)?);
                let (nx, ny) = (self.count(&n[0])?, self.count(&n[1])?);
                for i in 0..nx {
                    for j in 0..ny {
                        let f = |i: usize, n: usize| i as f64 - (n - 1) as f64 / 2.;
                        add(c + V::new(f(i, nx) * s.x, f(j, ny) * s.y))?;
                    }
                }
            }
            Ring(c, d, n, start, step) => {
                let (c, r, n) = (self.p(c)?, self.positive(d)? / 2., self.count(n)?);
                let start = start
                    .as_ref()
                    .map(|e| self.radians(e))
                    .transpose()?
                    .unwrap_or(0.);
                let step = step
                    .as_ref()
                    .map(|e| self.radians(e))
                    .transpose()?
                    .unwrap_or(TAU / n as f64);
                for i in 0..n {
                    add(c + polar(start + step * i as f64) * r)?;
                }
            }
            _ => return Err(Error::model("expected placement pattern")),
        }
        if points.is_empty() {
            return Err(Error::model("empty or unknown pattern"));
        }
        Ok(points)
    }
    fn region(&self, profile: &Profile, depth: usize) -> R<Region> {
        if depth > 64 {
            return Err(Error::model("sketch nesting limit"));
        }
        let child = |p| self.region(p, depth + 1);
        match profile {
            Profile::SplineRegion(samples) => {
                let points = self.positions_at(samples, depth + 1)?;
                if points.len() < 3 || points.windows(2).any(|w| w[0].dist(w[1]) < 1e-9) {
                    return Err(Error::model(
                        "spline region requires at least three samples without repeated neighbours",
                    ));
                }
                let first = points[0];
                let last = points[points.len() - 1];
                if first.dist(last) <= 1e-9 {
                    return Err(Error::model(
                        "periodic spline region must not repeat its first point",
                    ));
                }
                let raw: Vec<[f64; 2]> = points.iter().copied().map(array).collect();
                let [a, b] = crate::step::smooth::periodic_centripetal(&raw)?;
                let mid = points[points.len() / 2];
                let spline_tag = self.fresh_spline_tag();
                let mut edges = Vec::new();
                Self::flatten_bspline_to_lines(&a, first, mid, Some(&spline_tag), &mut edges);
                Self::flatten_bspline_to_lines(&b, mid, first, Some(&spline_tag), &mut edges);
                checked_outline_tagged(edges, || None)
            }
            Profile::SculptGroup(_) => Err(Error::model(
                "sculpt group cannot be used as a planar region",
            )),
            Profile::Text {
                value,
                height,
                font,
                at,
                align,
            } => lettering::region(value, font, self.positive(height)?, self.p(at)?, *align),
            Profile::Import {
                file,
                width,
                height,
                at,
                turn,
            } => {
                let xml = self
                    .svg_files
                    .get(file)
                    .ok_or_else(|| Error::model(format!("missing SVG import {file}")))?;
                let w = width.as_ref().map(|e| self.positive(e)).transpose()?;
                let h = height.as_ref().map(|e| self.positive(e)).transpose()?;
                let pos = at
                    .as_ref()
                    .map(|c| self.p(c))
                    .transpose()?
                    .unwrap_or(V::ZERO);
                let ang = turn
                    .as_ref()
                    .map(|e| self.radians(e))
                    .transpose()?
                    .unwrap_or(0.);
                svg::import_svg(xml, w, h, pos, ang)
            }
            Profile::Formula(id, args) => {
                let (params, body, captured) = self
                    .formulas
                    .get(id)
                    .ok_or_else(|| Error::model("unknown formula"))?;
                if args.len() != params.len() || self.budget.get() == 0 {
                    return Err(Error::model("invalid formula arity or expansion limit"));
                }
                self.budget.set(self.budget.get() - 1);
                let mut local = captured.clone();
                for (name, e) in params.iter().zip(args) {
                    local.insert(name.clone(), eval(e, self.env)?);
                }
                SketchEval {
                    support: self.support,
                    profiles: &[],
                    env: &local,
                    names: Default::default(),
                    formulas: self.formulas,
                    budget: self.budget,
                    spline_seq: self.spline_seq,
                    side_track: None,
                    svg_files: self.svg_files,
                }
                .region(body, depth + 1)
            }
            Profile::Gear(spec) => {
                let m = self.positive(&spec.module)?;
                gear(
                    self.env.version,
                    self.count(&spec.teeth)?,
                    m,
                    spec.backlash
                        .as_ref()
                        .map(|e| length(e, self.env))
                        .transpose()?
                        .unwrap_or(0.01 * m),
                    spec.pressure
                        .as_ref()
                        .map(|e| self.radians(e))
                        .transpose()?
                        .unwrap_or(20_f64.to_radians()),
                    spec.turn
                        .as_ref()
                        .map(|e| self.radians(e))
                        .transpose()?
                        .unwrap_or(0.),
                    spec.shift
                        .as_ref()
                        .map(|e| scalar(e, self.env))
                        .transpose()?
                        .unwrap_or(0.),
                    spec.cone
                        .as_ref()
                        .map(|e| self.radians(e))
                        .transpose()?
                        .unwrap_or(0.),
                    spec.arcs,
                )
            }
            Profile::Outline => {
                let boundary = match self.support {
                    Some(Section::Rectangle {
                        width,
                        depth,
                        bore: None,
                    }) => Native::rect(V::ZERO, *width, *depth),
                    Some(Section::Circle { diameter }) => Native::circle(V::ZERO, *diameter),
                    Some(Section::Contours(islands))
                        if islands.len() == 1 && islands[0].len() == 1 =>
                    {
                        crate::step::profile(&islands[0])
                    }
                    _ => {
                        return Err(Error::model(
                            "outline() requires one unmodified linear cap without holes",
                        ));
                    }
                };
                Region::of(&boundary).map_err(error)
            }
            Profile::Reference(name) => {
                let mut r = self
                    .names
                    .get(name)
                    .cloned()
                    .ok_or_else(|| Error::model(format!("unknown sketch region {name}")))?;
                if has_spline_tag(&r) {
                    retag_spline(&mut r, self.spline_seq);
                }
                if let Some(track) = self.side_track
                    && has_side_tag(&r)
                {
                    let mut counts = track.ref_counts.borrow_mut();
                    let count = counts.entry(name.clone()).or_insert(0);
                    *count += 1;
                    if *count > 1 {
                        retag_side(&mut r, track);
                    }
                }
                Ok(r)
            }
            Profile::Rect(w, d, o) => {
                let (x, y) = (self.positive(w)? / 2., self.positive(d)? / 2.);
                self.poly(
                    &[V::new(-x, -y), V::new(x, -y), V::new(x, y), V::new(-x, y)],
                    o,
                )
            }
            Profile::Circle(d, r, o) => {
                let c = o
                    .center
                    .as_ref()
                    .map(|c| self.p(c))
                    .transpose()?
                    .unwrap_or(V::ZERO);
                Region::of(&Native::circle(
                    c,
                    self.positive(d)? * if *r { 2. } else { 1. },
                ))
                .map_err(error)
            }
            Profile::BoundPolygon(key, o) => self.poly(&self.positions_at(key, depth + 1)?, o),
            Profile::BoundStroke(path, width) => {
                let w = self.positive(width)?;
                let pts = self.positions_at(path, depth + 1)?;
                stroke_polyline(&pts, w)
            }
            Profile::Ellipse(w, h, c) => {
                let center = c
                    .as_ref()
                    .map(|p| self.p(p))
                    .transpose()?
                    .unwrap_or(V::ZERO);
                ellipse_biarc_region(center, [self.positive(w)? / 2., self.positive(h)? / 2.])
            }
            Profile::Plot { .. } => Err(Error::model("plot requires sew")),
            Profile::Point(_) | Profile::WorldPoint(_) | Profile::WorldPointList(_) => {
                Err(Error::model("point formula needs a vertex context"))
            }
            Profile::Offset(p, d) => offset(child(p)?, length(d, self.env)?),
            Profile::Round(p, r) => {
                let radius = self.positive(r)?;
                let mut shape = child(p)?;
                let mut pairs = vec![];
                for (i, lp) in shape.loops.iter_mut().enumerate() {
                    round_radial_steps(lp, radius)?;
                    let n = lp.segs.len();
                    for (k, s) in lp.segs.iter_mut().enumerate() {
                        let id = format!("edge{i}_{k}");
                        s.names.retain(|n| {
                            n.starts_with(SIDE_TAG_PREFIX) || n.starts_with(SPLINE_RUN_TAG_PREFIX)
                        });
                        s.names.insert(id);
                    }
                    if n > 1 {
                        for k in 0..n {
                            let next = (k + 1) % n;
                            let u = lp.segs[k].geom.tangent(1.);
                            let v = lp.segs[next].geom.tangent(0.);
                            if u.cross(v).abs() <= springrep::tol::TANGENT && u.dot(v) > 0. {
                                continue;
                            }
                            let same_spline_run = lp.segs[k].names.iter().any(|tag| {
                                tag.starts_with(SPLINE_RUN_TAG_PREFIX)
                                    && lp.segs[next].names.contains(tag)
                            });
                            if same_spline_run && u.dot(v) > 0.9 {
                                continue;
                            }
                            pairs.push((format!("edge{i}_{k}"), format!("edge{i}_{next}")));
                        }
                    }
                }
                let original = shape.clone();
                for (a, b) in &pairs {
                    if let Err(err) = shape.fillet(a, b, radius)
                        && !fillet_across_spline_run(&mut shape, a, b, radius)
                    {
                        return local_round::retry(&original, &pairs, radius)
                            .ok_or_else(|| error(err));
                    }
                }
                Ok(shape)
            }
            Profile::Polygon(pts, o) => {
                let mut points = vec![];
                for pt in pts {
                    points.push(match pt {
                        Vertex::Direct(c) => self.p(c)?,
                        Vertex::Call(id, args) => {
                            let (params, body, captured) = self
                                .formulas
                                .get(id)
                                .ok_or_else(|| Error::model("unknown point formula"))?;
                            let Profile::Point(pair) = body else {
                                return Err(Error::model("expected point formula"));
                            };
                            if args.len() != params.len() || self.budget.get() == 0 {
                                return Err(Error::model("invalid point formula call"));
                            }
                            self.budget.set(self.budget.get() - 1);
                            let mut env = captured.clone();
                            for (k, v) in params.iter().zip(args) {
                                env.insert(k.clone(), eval(v, self.env)?);
                            }
                            V::new(length(&pair[0], &env)?, length(&pair[1], &env)?)
                        }
                    });
                }
                self.poly(&points, o)
            }
            Profile::Ngon(n, d, o) => {
                let n = self.count(n)?;
                if n < 3 {
                    return Err(Error::model("ngon needs at least 3 sides"));
                }
                let half = PI / n as f64;
                let r = self.positive(d)? / 2. / half.cos();
                // Published hex sockets have a vertex on +u. Other polygon
                // phases remain inferred (R040).
                let phase = usize::from(n != 6);
                self.poly(
                    &(0..n)
                        .map(|i| polar((2 * i + phase) as f64 * half) * r)
                        .collect::<Vec<_>>(),
                    o,
                )
            }
            Profile::Slot(a, b, w, s) => {
                let r = self.positive(w)? / 2.;
                capsule(
                    self.p(a)?,
                    self.p(b)?,
                    r,
                    if let Some(e) = s {
                        self.positive(e)? / 2.
                    } else {
                        r
                    },
                )
            }
            Profile::Path(a, steps, w) => self.path(a, steps, w.as_ref(), depth, true),
            Profile::Combine(a, op, b) => {
                let ra = child(a)?;
                let rb = child(b)?;
                let bool_op = match op {
                    Op::Add => Bool::Add,
                    Op::Subtract => Bool::Cut,
                    Op::Multiply => Bool::Intersect,
                    _ => return Err(Error::model("invalid profile operator")),
                };
                if bool_op == Bool::Cut && self.side_track.is_some() {
                    let rb_only: BTreeSet<String> = collect_side_tags(&rb)
                        .difference(&collect_side_tags(&ra))
                        .cloned()
                        .collect();
                    if !rb_only.is_empty() {
                        let mut out = combine(ra.clone(), rb, bool_op)?;
                        // External-kissing `a - b` can attach `b`'s names to `a`'s untouched
                        // boundary (`Class::On { same: false }`). Strip tags originating solely
                        // from `b` on any output segment whose midpoint already lies on `a`'s
                        // pre-existing boundary, keeping tags only on walls genuinely carved by `b`.
                        for lp in &mut out.loops {
                            for s in &mut lp.segs {
                                if s.names.iter().any(|n| rb_only.contains(n)) {
                                    let mid = s.geom.at(0.5);
                                    if ra
                                        .segs()
                                        .any(|sa| sa.geom.closest(mid).0 <= springrep::tol::LINEAR)
                                    {
                                        s.names.retain(|n| !rb_only.contains(n));
                                    }
                                }
                            }
                        }
                        return Ok(out);
                    }
                }
                combine(ra, rb, bool_op)
            }
            Profile::Transform(a, t) => self.pattern(child(a)?, t, depth),
        }
    }
}
// A repeated vertex can describe two disjoint interiors sharing a single
// boundary point. Require strict separation and convexity so rounding an
// outer corner cannot introduce a crossing or change the contact.
fn touching_islands(points: &[V], radii: &[f64]) -> R<Option<Section>> {
    let n = points.len();
    if !(6..=1024).contains(&n) || !(radii.is_empty() || radii.len() == n) {
        return Ok(None);
    }
    let Some((i, j)) = (0..n).find_map(|i| {
        (i + 3..n)
            .find(|&j| n - j + i >= 3 && points[i] == points[j])
            .map(|j| (i, j))
    }) else {
        return Ok(None);
    };
    let radius = |k: usize| radii.get(k).copied().unwrap_or(0.);
    if radius(i) != 0. || radius(j) != 0. {
        return Ok(None);
    }
    let pivot = points[i];
    let bisector = (points[i + 1] - pivot) + (points[j - 1] - pivot);
    let side = |p: V| (p - pivot).dot(bisector);
    if !points[i + 1..j].iter().all(|&p| side(p) > 0.)
        || !points[j + 1..]
            .iter()
            .chain(&points[..i])
            .all(|&p| side(p) < 0.)
    {
        return Ok(None);
    }
    let mut loops = vec![];
    let mut winding = 0.;
    for (start, end) in [(i, j), (j, n + i)] {
        let pts: Vec<_> = (start..end).map(|k| points[k % n]).collect();
        let rs: Vec<_> = (start..end).map(|k| radius(k % n)).collect();
        let len = pts.len();
        for k in 0..len {
            let u = pts[(k + 1) % len] - pts[k];
            let v = pts[(k + 2) % len] - pts[(k + 1) % len];
            let turn = u.cross(v);
            if winding == 0. {
                winding = turn.signum();
            }
            if turn * winding <= 0. {
                return Ok(None);
            }
        }
        loops.extend(polygon(&pts, &rs)?.merged().loops);
    }
    contours(Region { loops }).map(Some)
}

pub(super) fn section(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    svg_files: &BTreeMap<String, String>,
) -> R<Section> {
    supported_section(sketch, env, formulas, None, svg_files)
}

pub(super) fn supported_section(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    support: Option<&Section>,
    svg_files: &BTreeMap<String, String>,
) -> R<Section> {
    let budget = std::cell::Cell::new(1024);
    let spline_seq = std::cell::Cell::new(0);
    let mut ctx = SketchEval {
        support,
        profiles: &sketch.profiles,
        formulas,
        budget: &budget,
        spline_seq: &spline_seq,
        env,
        names: BTreeMap::new(),
        side_track: None,
        svg_files,
    };
    let plain = |o: &Options| o == &Options::default();
    if let [(_, p)] = sketch.profiles.as_slice() {
        if matches!(p, Profile::Transform(..))
            && let Some(items) = ellipse_instances(&ctx, p)?
        {
            return Ok(Section::OrientedEllipses(items));
        }
        match p {
            Profile::Polygon(pts, opts)
                if opts.turn.is_none()
                    && opts.center.is_none()
                    && pts.iter().all(|v| matches!(v, Vertex::Direct(_))) =>
            {
                let points = pts
                    .iter()
                    .map(|v| match v {
                        Vertex::Direct(c) => ctx.p(c),
                        Vertex::Call(..) => unreachable!(),
                    })
                    .collect::<R<Vec<_>>>()?;
                let radii = opts
                    .corners
                    .iter()
                    .map(|e| length(e, env))
                    .collect::<R<Vec<_>>>()?;
                if let Some(section) = touching_islands(&points, &radii)? {
                    return Ok(section);
                }
            }
            Profile::SplineRegion(samples) => {
                let points = ctx.positions(samples)?;
                if points.len() < 3 || points.windows(2).any(|w| w[0].dist(w[1]) < 1e-9) {
                    return Err(Error::model(
                        "spline region requires at least three samples without repeated neighbours",
                    ));
                }
                let first = points[0];
                let last = points[points.len() - 1];
                if first.dist(last) <= 1e-9 {
                    return Err(Error::model(
                        "periodic spline region must not repeat its first point",
                    ));
                }
                return Ok(Section::PeriodicSpline(
                    points.into_iter().map(array).collect(),
                ));
            }
            Profile::Path(start, steps, None)
                if steps.iter().any(|s| matches!(s, Step::Spline(..))) =>
            {
                let centripetal = true;
                let first = ctx.p(start)?;
                let mut p = first;
                let mut runs = vec![];
                let mut last_target = None;
                for step in steps {
                    let mut pts = vec![p];
                    let mut arc_run = None;
                    match step {
                        Step::Line(end) => {
                            let q = ctx.p(end)?;
                            last_target = Some(q);
                            pts.push(q);
                        }
                        Step::Spline(list, ..) => {
                            let points = ctx.positions(list)?;
                            if points.len() < 2 {
                                return Err(Error::model("spline requires two further points"));
                            }
                            last_target = points.last().copied();
                            pts.extend(points);
                        }
                        Step::Arc(to, spec) => {
                            let target = ctx.p(to)?;
                            let edge = ctx.arc(p, target, spec)?;
                            let Geom::Arc { c, r, a0, sweep } = edge else {
                                unreachable!()
                            };
                            let end = edge.end();
                            last_target = Some(target);
                            pts.push(end);
                            arc_run = Some(crate::ir::ArcRun {
                                center: array(c),
                                radius: r,
                                start: a0,
                                sweep,
                            });
                        }
                    }
                    if arc_run.is_none() && pts.windows(2).any(|q| q[0].dist(q[1]) < 1e-9) {
                        return Err(Error::model("repeated spline point"));
                    }
                    p = *pts.last().unwrap();
                    runs.push(crate::ir::PathRun {
                        points: pts.into_iter().map(array).collect(),
                        smooth_start: matches!(step, Step::Spline(_, true, _)),
                        smooth_end: matches!(step, Step::Spline(_, _, true)),
                        centripetal,
                        arc: arc_run,
                    });
                }
                let explicitly_closed = last_target.is_some_and(|t| t.dist(first) <= 1e-8);
                if p.dist(first) > if explicitly_closed { 1e-7 } else { 1e-9 } {
                    runs.push(crate::ir::PathRun {
                        points: vec![array(p), array(first)],
                        smooth_start: false,
                        smooth_end: false,
                        centripetal,
                        arc: None,
                    });
                } else if runs.len() == 1 {
                    return Err(Error::model(
                        "single-spline loop requires a periodic curve, but spline(samples) uses open interpolation even when its endpoints coincide. Use separate segments to specify the intended outline",
                    ));
                }
                // Reuse the planar path check for wholly linear outlines.
                // A strictly advancing unconstrained spline on a line has
                // affine chord-length interpolation. Merge adjacent spans
                // before drafting or revolving, just as for literal lines.
                if let Ok(region) = ctx.path(start, steps, None, 0, false) {
                    return contours(region.merged());
                }
                return Ok(Section::SplinePath(runs));
            }
            Profile::Ellipse(w, h, c) => {
                return Ok(Section::Ellipse {
                    center: array(c.as_ref().map(|p| ctx.p(p)).transpose()?.unwrap_or(V::ZERO)),
                    radii: [ctx.positive(w)? / 2., ctx.positive(h)? / 2.],
                });
            }
            Profile::Rect(w, d, o) if plain(o) => {
                return Ok(Section::Rectangle {
                    width: ctx.positive(w)?,
                    depth: ctx.positive(d)?,
                    bore: None,
                });
            }
            Profile::Circle(d, r, o) if plain(o) => {
                return Ok(Section::Circle {
                    diameter: ctx.positive(d)? * if *r { 2. } else { 1. },
                });
            }
            Profile::Combine(a, Op::Subtract, b) => {
                if let (Profile::Rect(w, d, o), Profile::Circle(dia, r, k)) = (&**a, &**b)
                    && plain(o)
                    && plain(k)
                {
                    let (width, depth) = (ctx.positive(w)?, ctx.positive(d)?);
                    let diameter = ctx.positive(dia)? * if *r { 2. } else { 1. };
                    if diameter >= width.min(depth) {
                        return Err(Error::model("bore must lie strictly inside rectangle"));
                    }
                    return Ok(Section::Rectangle {
                        width,
                        depth,
                        bore: Some(diameter),
                    });
                }
            }
            _ => {}
        }
    }
    if sketch.profiles.iter().any(|(_, p)| has_ellipse(p))
        && let AnalyticEllipse::Exact(section) = try_elliptic_section(sketch, &ctx)?
    {
        return Ok(section);
    }
    // References are construction inputs. Keep them available to later
    // expressions, but only union the independent results (audit #58).
    let mut used = BTreeSet::new();
    for (name, p) in &sketch.profiles {
        let r = ctx.region(p, 0)?;
        if ctx.names.insert(name.clone(), r).is_some() {
            return Err(Error::model(format!("duplicate region {name}")));
        }
        profile_inputs(p, &mut used);
    }
    ctx.names.retain(|name, _| !used.contains(name.as_str()));
    let region = union(ctx.names.into_values().collect())?.merged();
    if let Err(err) = region.check_simple() {
        return tangent_bore(&region).ok_or_else(|| error(err));
    }
    contours(region)
}

// At one isolated tangency the planar Boolean can splice a clockwise
// full circle into the perimeter. A circle has no distinguished start
// vertex in a sweep. Restore the inner loop so the sweep kernel can
// validate the contact and split the curves at their common point.
fn tangent_bore(region: &Region) -> Option<Section> {
    let [lp] = region.loops.as_slice() else {
        return None;
    };
    let mut outer = lp.clone();
    let i = outer
        .segs
        .iter()
        .position(|s| matches!(s.geom, Geom::Arc{sweep,..} if (sweep+TAU).abs()<1e-12))?;
    let Geom::Arc { c, r, a0, sweep } = outer.segs.remove(i).geom else {
        return None;
    };
    let outside = Region { loops: vec![outer] };
    outside.check_simple().ok()?;
    let Section::Contours(mut islands) = contours(outside).ok()? else {
        return None;
    };
    islands.first_mut()?.push(vec![Edge::Arc {
        center: array(c),
        radius: r,
        start: a0,
        sweep,
    }]);
    Some(Section::Contours(islands))
}

fn contours(region: Region) -> R<Section> {
    let mut islands = vec![];
    for (outer, holes) in region.faces() {
        let mut contours = vec![];
        for lp in std::iter::once(outer).chain(holes) {
            contours.push(
                lp.segs
                    .into_iter()
                    .map(|s| match s.geom {
                        Geom::Line { a, b } => Edge::Line(array(a), array(b)),
                        Geom::Arc { c, r, a0, sweep } => Edge::Arc {
                            center: array(c),
                            radius: r,
                            start: a0,
                            sweep,
                        },
                    })
                    .collect(),
            );
        }
        islands.push(contours);
    }
    if islands.is_empty() {
        return Err(Error::model("empty sketch result"));
    }
    Ok(Section::Contours(islands))
}

pub(super) fn centers(t: &Transform, env: &Env) -> R<Vec<[f64; 2]>> {
    let empty_svgs = BTreeMap::new();
    let ctx = SketchEval {
        support: None,
        profiles: &[],
        env,
        names: Default::default(),
        formulas: &Default::default(),
        budget: &std::cell::Cell::new(0),
        spline_seq: &std::cell::Cell::new(0),
        side_track: None,
        svg_files: &empty_svgs,
    };
    Ok(ctx.positions(t)?.into_iter().map(array).collect())
}

// outline_ccw can reverse an entire path. Resolve the original segment label
// before converting the region to the normalized, positional IR.
pub(super) fn side_index(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    section: &Section,
    polygon: bool,
    index: usize,
    mirror: Option<bool>,
) -> R<usize> {
    let profile = &sketch
        .profiles
        .iter()
        .find(|(n, _)| n == &sketch.profile_name)
        .ok_or_else(|| Error::model("unknown offset profile"))?
        .1;
    match (polygon, profile) {
        (true, Profile::Polygon(..) | Profile::BoundPolygon(..))
        | (false, Profile::Path(_, _, None)) => (),
        _ => {
            return Err(Error::model(
                "offset needs edge on a polygon or seg on a path",
            ));
        }
    }
    boundary_index(sketch, env, formulas, section, profile, index, mirror)
}

// Translate a source edge label on an original or contributing sketch profile
// to the normalized sweep boundary face label(s). Preserves segment provenance
// through sketch combinations (`+`, `-`, `&`, `round`) while rejecting fully
// consumed sides or profiles duplicated across multiple surviving instances.
#[allow(clippy::too_many_arguments)]
pub(super) fn named_sides(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    support: Option<&Section>,
    svg_files: &BTreeMap<String, String>,
    section: &Section,
    target_profile: &str,
    member: &str,
    mirror: Option<bool>,
) -> R<Vec<String>> {
    let (_, profile) = sketch
        .profiles
        .iter()
        .find(|(name, _)| name == target_profile)
        .ok_or_else(|| Error::model("expected original extruded profile"))?;
    let index = |s: &str| {
        s.parse::<usize>()
            .map_err(|_| Error::model("invalid side index"))
    };
    let label = match profile {
        Profile::Rect(..) => {
            let (i, face) = match member {
                "left" => (3, "u_min"),
                "right" => (1, "u_max"),
                "top" => (2, "v_max"),
                "bottom" => (0, "v_min"),
                _ => return Err(Error::model("unknown rectangle side")),
            };
            if sketch.profiles.len() == 1 && matches!(section, Section::Rectangle { .. }) {
                let mapped = match (member, mirror) {
                    ("left", Some(true)) => "u_max",
                    ("right", Some(true)) => "u_min",
                    ("top", Some(false)) => "v_min",
                    ("bottom", Some(false)) => "v_max",
                    _ => face,
                };
                return Ok(vec![mapped.into()]);
            }
            i
        }
        Profile::Polygon(..) | Profile::BoundPolygon(..) => index(
            member
                .strip_prefix("edge.")
                .ok_or_else(|| Error::model("expected polygon edge"))?,
        )?,
        Profile::Path(_, _, None) => index(
            member
                .strip_prefix("seg.")
                .ok_or_else(|| Error::model("expected path segment"))?,
        )?,
        Profile::Slot(..) => match member {
            "start" => 3,
            "end" => 1,
            _ => return Err(Error::model("expected slot end")),
        },
        _ => return Err(Error::model("unsupported side identity")),
    };
    if !matches!(section, Section::Contours(_)) {
        return Err(Error::model("lost profile identity"));
    }
    let budget = std::cell::Cell::new(1024);
    let spline_seq = std::cell::Cell::new(0);
    let track = SideTrack::new();
    let mut ctx = SketchEval {
        support,
        profiles: &sketch.profiles,
        formulas,
        budget: &budget,
        spline_seq: &spline_seq,
        env,
        names: BTreeMap::new(),
        side_track: Some(&track),
        svg_files,
    };
    let mut used = BTreeSet::new();
    let key = label.to_string();
    let initial_tag = format!("{SIDE_TAG_PREFIX}0__");
    for (name, p) in &sketch.profiles {
        let mut r = ctx.region(p, 0)?;
        if name == target_profile {
            let mut tagged = false;
            for lp in &mut r.loops {
                for s in &mut lp.segs {
                    if s.names.contains(&key) {
                        s.names.insert(initial_tag.clone());
                        tagged = true;
                    }
                }
            }
            if !tagged {
                return Err(Error::model("missing profile side"));
            }
        }
        if ctx.names.insert(name.clone(), r).is_some() {
            return Err(Error::model(format!("duplicate region {name}")));
        }
        profile_inputs(p, &mut used);
    }
    ctx.names.retain(|name, _| !used.contains(name.as_str()));
    let region = union(ctx.names.into_values().collect())?.merged();
    if region.check_simple().is_err() {
        return Err(Error::model("lost profile identity"));
    }
    let expected = match mirror {
        Some(flip_x) => super::mirror_section(contours(region.clone())?, flip_x),
        None => contours(region.clone())?,
    };
    if expected != *section {
        return Err(Error::model("lost profile identity"));
    }
    if !has_side_tag(&region) {
        return Err(Error::model("missing profile side"));
    }
    let faces = region.faces();
    let [(outer, holes)] = faces.as_slice() else {
        return Err(Error::model("ambiguous profile side"));
    };
    let mut surviving_tags = BTreeSet::new();
    let mut keys = Vec::new();
    for (loop_idx, lp) in std::iter::once(outer).chain(holes.iter()).enumerate() {
        for (seg_idx, s) in lp.segs.iter().enumerate() {
            let mut matched = false;
            for tag in s.names.iter().filter(|n| n.starts_with(SIDE_TAG_PREFIX)) {
                surviving_tags.insert(tag.clone());
                matched = true;
            }
            if matched {
                let mapped_j = if mirror.is_some() {
                    lp.segs.len() - 1 - seg_idx
                } else {
                    seg_idx
                };
                keys.push(format!("edge_{loop_idx}_{mapped_j}"));
            }
        }
    }
    if keys.is_empty() {
        return Err(Error::model("missing profile side"));
    }
    if surviving_tags.len() > 1 {
        return Err(Error::model("ambiguous profile side"));
    }
    Ok(keys)
}

fn boundary_index(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    section: &Section,
    profile: &Profile,
    label: usize,
    mirror: Option<bool>,
) -> R<usize> {
    let empty_svgs = BTreeMap::new();
    let ctx = SketchEval {
        support: None,
        profiles: &sketch.profiles,
        formulas,
        budget: &std::cell::Cell::new(1024),
        spline_seq: &std::cell::Cell::new(0),
        env,
        names: BTreeMap::new(),
        side_track: None,
        svg_files: &empty_svgs,
    };
    let region = ctx.region(profile, 0)?;
    let expected = match mirror {
        Some(flip_x) => super::mirror_section(contours(region.clone())?, flip_x),
        None => contours(region.clone())?,
    };
    if expected != *section {
        return Err(Error::model("lost profile identity"));
    }
    let key = label.to_string();
    let mut hits = region.loops[0]
        .segs
        .iter()
        .enumerate()
        .filter(|(_, s)| s.names.contains(&key));
    let (j, _) = hits
        .next()
        .ok_or_else(|| Error::model("missing profile side"))?;
    if hits.next().is_some() {
        return Err(Error::model("ambiguous profile side"));
    }
    Ok(if mirror.is_some() {
        region.loops[0].segs.len() - 1 - j
    } else {
        j
    })
}

#[cfg(test)]
mod crossing_tests {
    use super::*;

    #[test]
    fn circle_contacts_need_two_interior_arcs() {
        let half = |x, r, a0| Geom::Arc {
            c: V::new(x, 0.),
            r,
            a0,
            sweep: PI,
        };
        let right = half(0., 5., -PI / 2.);
        // External and internal tangencies and sub-resolution perturbations.
        for delta in [0., springrep::tol::LINEAR / 2.] {
            assert!(crossing(&right, &half(8. - delta, 3., PI / 2.)).is_none());
            assert!(crossing(&right, &half(2. + delta, 3., -PI / 2.)).is_none());
        }
        // Two real intersections on the carriers, but neither on the
        // outward-facing half of the second circle.
        assert!(crossing(&right, &half(6., 5., -PI / 2.)).is_none());
    }
}
