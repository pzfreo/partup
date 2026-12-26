//! SpringRep planar adapter. Resolve in sketch coordinates, retaining lines,
//! circular arcs and analytic ellipse parameters in the kernel-independent model.
mod lettering;
use super::math::*;
use crate::{
    Error, Result as R,
    ast::*,
    ir::{Edge, ParameterType, Section},
};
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
    if edges.iter().any(|g| !g.len().is_finite() || g.len() < 1e-9) {
        return Err(Error::model("invalid or zero-length sketch edge"));
    }
    let segs = edges
        .into_iter()
        .enumerate()
        .map(|(i, geom)| Seg {
            geom,
            names: [i.to_string()].into_iter().collect(),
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
// Conceptual full-depth external spur gear. Circular lands and roots,
// chordal involute flanks and radial relief below the base circle.
fn gear(n: usize, m: f64, backlash: f64, pressure: f64, phase: f64) -> R<Region> {
    // Full-depth rack undercut limit. At 20 degrees the minimum remains 18.
    if !(3..=128).contains(&n) || n as f64 * pressure.sin().powi(2) < 2. || backlash < 0. {
        return Err(Error::model(
            "expected teeth above the rack undercut limit, at most 128, and nonnegative backlash",
        ));
    }
    if !(0. ..PI / 2.).contains(&pressure) || pressure == 0. {
        return Err(Error::model("invalid pressure angle"));
    }
    let pitch = m * n as f64 / 2.;
    let base = pitch * pressure.cos();
    let tip = pitch + m;
    let root = pitch - 1.25 * m;
    let step = TAU / n as f64;
    let half = step / 4. - backlash / (2. * pitch) + pressure.tan() - pressure;
    let param = |r: f64| ((r / base).powi(2) - 1.).max(0.).sqrt();
    let lo = param(root);
    let hi = param(tip);
    let angle = |t: f64| half - (t - t.atan());
    if angle(hi) <= 0. || angle(lo) >= step / 2. {
        return Err(Error::model("gear backlash leaves invalid teeth"));
    }
    let mut edges = vec![];
    for i in 0..n {
        let a = phase + i as f64 * step;
        let flank = |sign: f64, t: f64| polar(a + sign * angle(t)) * (base * t.hypot(1.));
        if root < base {
            edges.push(Geom::Line {
                a: polar(a - half) * root,
                b: flank(-1., lo),
            });
        }
        for j in 0..12 {
            let t = |k: usize| lo + (hi - lo) * k as f64 / 12.;
            edges.push(Geom::Line {
                a: flank(-1., t(j)),
                b: flank(-1., t(j + 1)),
            });
        }
        edges.push(Geom::Arc {
            c: V::ZERO,
            r: tip,
            a0: a - angle(hi),
            sweep: 2. * angle(hi),
        });
        for j in (0..12).rev() {
            let t = |k: usize| lo + (hi - lo) * k as f64 / 12.;
            edges.push(Geom::Line {
                a: flank(1., t(j + 1)),
                b: flank(1., t(j)),
            });
        }
        if root < base {
            edges.push(Geom::Line {
                a: flank(1., lo),
                b: polar(a + half) * root,
            });
        }
        edges.push(Geom::Arc {
            c: V::ZERO,
            r: root,
            a0: a + angle(lo),
            sweep: step - 2. * angle(lo),
        });
    }
    outline(edges)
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
    if !(3..=1024).contains(&n)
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
    polygon(&points, &[]).ok()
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
            convex_inset(lp, -d)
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
// The anchor fixes the phase of a square lattice, even outside the field.
// Clip by distance to finite segments so concave vertices work too.
fn anchored_spread(
    field: &Region,
    anchor: V,
    step: f64,
    margin: f64,
    mut add: impl FnMut(V) -> R<()>,
) -> R<()> {
    let [boundary] = field.loops.as_slice() else {
        return Err(Error::model("center spread requires one polygon"));
    };
    if margin < 0. {
        return Err(Error::model("invalid spread margin"));
    }
    let mut lo = V::new(f64::INFINITY, f64::INFINITY);
    let mut hi = -lo;
    for seg in &boundary.segs {
        let Geom::Line { a, .. } = seg.geom else {
            return Err(Error::model("center spread requires straight edges"));
        };
        lo.x = lo.x.min(a.x);
        lo.y = lo.y.min(a.y);
        hi.x = hi.x.max(a.x);
        hi.y = hi.y.max(a.y);
    }
    let range = |min: f64, max: f64, origin: f64| -> R<_> {
        let start = ((min + margin - origin) / step).ceil();
        let end = ((max - margin - origin) / step).floor();
        if start > end {
            return Err(Error::model("empty spread"));
        }
        if start.abs().max(end.abs()) >= (1u64 << 52) as f64 || end - start >= 1024. {
            return Err(Error::model("pattern expansion limit"));
        }
        Ok(start as i64..=end as i64)
    };
    let xs = range(lo.x, hi.x, anchor.x)?;
    let ys = range(lo.y, hi.y, anchor.y)?;
    if xs.clone().count() * ys.clone().count() * boundary.segs.len() > 1024 * 1024 {
        return Err(Error::model("pattern expansion limit"));
    }
    for y in ys {
        for x in xs.clone() {
            let p = anchor + V::new(x as f64, y as f64) * step;
            let distance = field
                .segs()
                .map(|s| s.geom.closest(p).0)
                .fold(f64::INFINITY, f64::min);
            if distance >= margin && (distance == 0. || field.contains(p)) {
                add(p)?;
            }
        }
    }
    Ok(())
}

fn stroke(edge: Geom, w: f64) -> R<Region> {
    let h = w / 2.;
    match edge {
        Geom::Line { a, b } => capsule(a, b, h, h),
        Geom::Arc { c, r, a0, sweep } => {
            if r <= h {
                return Err(Error::model("stroke width exceeds bend diameter"));
            }
            let t = if sweep < 0. { a0 + sweep } else { a0 };
            let u = t + sweep.abs();
            outline(vec![
                Geom::Arc {
                    c,
                    r: r + h,
                    a0: t,
                    sweep: u - t,
                },
                Geom::Arc {
                    c: c + polar(u) * r,
                    r: h,
                    a0: u,
                    sweep: PI,
                },
                Geom::Arc {
                    c,
                    r: r - h,
                    a0: u,
                    sweep: t - u,
                },
                Geom::Arc {
                    c: c + polar(t) * r,
                    r: h,
                    a0: t + PI,
                    sweep: PI,
                },
            ])
        }
    }
}
fn combine(a: Region, b: Region, op: Bool) -> R<Region> {
    if a.segs().count() + b.segs().count() > 8192 {
        return Err(Error::model("profile edge limit"));
    }
    a.combine(&b, op).map_err(error)
}
fn union(mut regions: Vec<Region>) -> R<Region> {
    if regions.is_empty() {
        return Err(Error::model("empty pattern or stroke"));
    }
    while regions.len() > 1 {
        let mut next = vec![];
        let mut iter = regions.into_iter();
        while let Some(a) = iter.next() {
            next.push(if let Some(b) = iter.next() {
                combine(a, b, Bool::Add)?
            } else {
                a
            });
        }
        regions = next;
    }
    Ok(regions.pop().unwrap())
}
struct SketchEval<'a> {
    support: Option<&'a Section>,
    profiles: &'a [(String, Profile)],
    env: &'a Env,
    formulas: &'a super::Formulas<'a>,
    budget: &'a std::cell::Cell<usize>,
    names: BTreeMap<String, Region>,
}
impl SketchEval<'_> {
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
        Ok(transform(polygon(v, &corners)?, center, turn, false))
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
        if (b.dist(c) - r).abs() > 1e-7 {
            return Err(Error::model("unequal arc radii"));
        }
        let a0 = angle(a - c);
        let delta = angle(b - c) - a0;
        let sweep = if cw {
            -(-delta).rem_euclid(TAU)
        } else {
            delta.rem_euclid(TAU)
        };
        Ok(Geom::Arc { c, r, a0, sweep })
    }
    fn path(&self, start: &[Expr; 2], steps: &[Step], width: Option<&Expr>) -> R<Region> {
        let first = self.p(start)?;
        let mut p = first;
        let mut edges = vec![];
        if steps.is_empty() || steps.len() > 1024 {
            return Err(Error::model("invalid path length"));
        }
        for step in steps {
            let edge = match step {
                Step::Spline(list, false, false) => {
                    // With chord parametrization, collinear samples advancing
                    // strictly along the chord interpolate the exact line.
                    let pts = self.positions(list)?;
                    let end = *pts.last().ok_or_else(|| Error::model("empty spline"))?;
                    let chord = end - p;
                    let mut last = p;
                    if pts.len() < 2 {
                        return Err(Error::model("spline requires two further points"));
                    }
                    for q in pts {
                        if (q - p).cross(chord) != 0.
                            || (q - last).dot(chord) <= 0.
                            || q.dist(last) < 1e-9
                        {
                            return Err(Error::model(
                                "nonlinear spline paths need a standalone outline",
                            ));
                        }
                        last = q;
                    }
                    Geom::Line { a: p, b: end }
                }
                Step::Spline(..) => {
                    return Err(Error::model("smooth splines need a standalone outline"));
                }
                Step::Line(to) => Geom::Line {
                    a: p,
                    b: self.p(to)?,
                },
                Step::Arc(to, spec) => self.arc(p, self.p(to)?, spec)?,
            };
            p = edge.end();
            edges.push(edge);
        }
        if let Some(w) = width {
            let w = self.positive(w)?;
            return union(edges.into_iter().map(|g| stroke(g, w)).collect::<R<_>>()?);
        }
        if p.dist(first) > 1e-8 {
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
    fn pattern(&self, r: Region, t: &Transform) -> R<Region> {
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
                for p in self.positions(t)? {
                    add(p, 0.)?;
                }
            }
        }
        union(copies)
    }
    fn positions(&self, t: &Transform) -> R<Vec<V>> {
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
            Choice(items, i) => {
                let index = typed(i, self.env, ParameterType::Count)?;
                if index < 0. {
                    return Err(Error::model("invalid pattern index"));
                }
                return self.positions(
                    items
                        .get(index as usize)
                        .ok_or_else(|| Error::model("invalid pattern index"))?,
                );
            }
            Mirrored(list, axis) => {
                for p in self.positions(list)? {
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
                let (a, b, n) = (scalar(a, self.env)?, scalar(b, self.env)?, self.count(n)?);
                let mut local = self.env.clone();
                for i in 0..n {
                    local.insert(
                        var.clone(),
                        parameter(
                            a + (b - a) * i as f64 / (n - 1).max(1) as f64,
                            ParameterType::Ratio,
                        )?,
                    );
                    add(V::new(
                        length(&point[0], &local)?,
                        length(&point[1], &local)?,
                    ))?;
                }
            }
            Named(key) => {
                for i in 0..=1024 {
                    if !self.env.contains_key(&format!("{key}.{i}.x")) {
                        break;
                    }
                    let coord = ["x", "y"].map(|axis| Expr {
                        span: 0..0,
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
            AnchoredSpread {
                field,
                step,
                margin,
                center,
            } => {
                let region = self
                    .names
                    .get(field)
                    .ok_or_else(|| Error::model(format!("unknown spread field {field}")))?;
                anchored_spread(
                    region,
                    self.p(center)?,
                    self.positive(step)?,
                    length(margin, self.env)?,
                    add,
                )?;
            }
            Spread {
                field,
                step,
                margin,
                stagger,
            } => {
                // Require an earlier construction region, even when a later
                // declaration has a matching name.
                if !self.names.contains_key(field) {
                    return Err(Error::model(format!("unknown spread field {field}")));
                }
                let Some((_, Profile::Rect(w, h, options))) =
                    self.profiles.iter().find(|(name, _)| name == field)
                else {
                    return Err(Error::model("spread requires a rectangular field"));
                };
                if options.turn.is_some() || options.corners.len() > 1 {
                    return Err(Error::model(
                        "spread requires an axis-aligned field with uniform corners",
                    ));
                }
                let center = options
                    .center
                    .as_ref()
                    .map(|p| self.p(p))
                    .transpose()?
                    .unwrap_or(V::ZERO);
                let radius = options
                    .corners
                    .first()
                    .map(|e| length(e, self.env))
                    .transpose()?
                    .unwrap_or(0.);
                let half = V::new(self.positive(w)? / 2., self.positive(h)? / 2.);
                let step = self.positive(step)?;
                let margin = length(margin, self.env)?;
                if margin < 0. || margin > half.x.min(half.y) {
                    return Err(Error::model("invalid spread margin"));
                }
                let pitch = if *stagger {
                    step * 3_f64.sqrt() / 2.
                } else {
                    step
                };
                let columns = (2. * (half.x - margin) / step).floor() + 1.;
                // Staggered rows grow in pairs about a row at the field centre.
                let rows = if *stagger {
                    2. * ((half.y - margin) / pitch).floor() + 1.
                } else {
                    (2. * (half.y - margin) / pitch).floor() + 1.
                };
                // With a single column every second staggered row is empty.
                let max_rows = if *stagger && columns == 1. {
                    2. * 1024. - 1.
                } else {
                    1024.
                };
                if !(1. ..=1024.).contains(&columns) || !(1. ..=max_rows).contains(&rows) {
                    return Err(Error::model("pattern expansion limit"));
                }
                let (nx, ny) = (columns as usize, rows as usize);
                let inset_radius = (radius - margin).max(0.);
                let inner = half - V::new(margin + inset_radius, margin + inset_radius);
                for j in 0..ny {
                    let n = nx - usize::from(*stagger && j % 2 == 1);
                    let y = (j as f64 - (rows - 1.) / 2.) * pitch;
                    for i in 0..n {
                        let x = (i as f64 - (n as f64 - 1.) / 2.) * step;
                        // The count already clips straight edges. Test only the rounded corners.
                        if inset_radius > 0.
                            && (x.abs() - inner.x)
                                .max(0.)
                                .hypot((y.abs() - inner.y).max(0.))
                                > inset_radius
                        {
                            continue;
                        }
                        add(center + V::new(x, y))?;
                    }
                }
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
            Profile::SplineRegion(_) => {
                Err(Error::model("spline region requires a standalone outline"))
            }
            Profile::SculptGroup(_) => Err(Error::model(
                "sculpt group cannot be used as a planar region",
            )),
            Profile::Text {
                value,
                height,
                font,
                at,
            } => lettering::region(value, font, self.positive(height)?, self.p(at)?),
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
                }
                .region(body, depth + 1)
            }
            Profile::Gear {
                teeth,
                module,
                backlash,
                pressure,
                turn,
            } => gear(
                self.count(teeth)?,
                self.positive(module)?,
                backlash
                    .as_ref()
                    .map(|e| length(e, self.env))
                    .transpose()?
                    .unwrap_or(0.),
                pressure
                    .as_ref()
                    .map(|e| self.radians(e))
                    .transpose()?
                    .unwrap_or(20_f64.to_radians()),
                turn.as_ref()
                    .map(|e| self.radians(e))
                    .transpose()?
                    .unwrap_or(0.),
            ),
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
            Profile::Reference(name) => self
                .names
                .get(name)
                .cloned()
                .ok_or_else(|| Error::model(format!("unknown sketch region {name}"))),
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
            Profile::BoundPolygon(key, o) => self.poly(&self.positions(key)?, o),
            Profile::BoundStroke(path, width) => {
                let w = self.positive(width)?;
                let pts = self.positions(path)?;
                union(
                    pts.windows(2)
                        .map(|p| stroke(Geom::Line { a: p[0], b: p[1] }, w))
                        .collect::<R<_>>()?,
                )
            }
            Profile::Ellipse(..) => Err(Error::model("ellipse requires a standalone outline")),
            Profile::Plot { .. } => Err(Error::model("plot requires sew")),
            Profile::Point(_) => Err(Error::model("point formula needs a vertex context")),
            Profile::Offset(p, d) => offset(child(p)?, length(d, self.env)?),
            Profile::Round(p, r) => {
                let radius = self.positive(r)?;
                let mut shape = child(p)?;
                let mut pairs = vec![];
                for (i, lp) in shape.loops.iter_mut().enumerate() {
                    let n = lp.segs.len();
                    for (k, s) in lp.segs.iter_mut().enumerate() {
                        let id = format!("edge{i}_{k}");
                        s.names.clear();
                        s.names.insert(id.clone());
                        if n > 1 {
                            pairs.push((id, format!("edge{i}_{}", (k + 1) % n)));
                        }
                    }
                    round_radial_steps(lp, radius)?;
                }
                for (a, b) in pairs {
                    shape.fillet(&a, &b, radius).map_err(error)?;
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
            Profile::Path(a, steps, w) => self.path(a, steps, w.as_ref()),
            Profile::Combine(a, op, b) => combine(
                child(a)?,
                child(b)?,
                match op {
                    Op::Add => Bool::Add,
                    Op::Subtract => Bool::Cut,
                    Op::Multiply => Bool::Intersect,
                    _ => return Err(Error::model("invalid profile operator")),
                },
            ),
            Profile::Transform(a, t) => self.pattern(child(a)?, t),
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

// Preserve exact conics through rigid transformations. Separate profiles
// must be disjoint, so use a conservative bounding circle test.
fn ellipse_instances(ctx: &SketchEval, p: &Profile) -> R<Option<Vec<(crate::ir::Oval, f64)>>> {
    let Profile::Transform(child, t) = p else {
        if let Profile::Ellipse(w, h, c) = p {
            let center = array(c.as_ref().map(|p| ctx.p(p)).transpose()?.unwrap_or(V::ZERO));
            return Ok(Some(vec![(
                crate::ir::Oval {
                    center,
                    radii: [ctx.positive(w)? / 2., ctx.positive(h)? / 2.],
                },
                0.,
            )]));
        }
        return Ok(None);
    };
    let Some(items) = ellipse_instances(ctx, child)? else {
        return Ok(None);
    };
    let mut result = vec![];
    let mut copy = |delta: V, a: f64| -> R<()> {
        let x = polar(a);
        for (oval, angle) in &items {
            if result.len() >= 1024 {
                return Err(Error::model("ellipse pattern limit"));
            }
            let mut o = oval.clone();
            o.center = array(delta + x * oval.center[0] + x.perp() * oval.center[1]);
            result.push((o, angle + a));
        }
        Ok(())
    };
    match t.as_ref() {
        Transform::Move(p) => copy(ctx.p(p)?, 0.)?,
        Transform::Turn(e) => copy(V::ZERO, ctx.radians(e)?)?,
        Transform::Spin(n, step) => {
            let n = ctx.count(n)?;
            let step = step
                .as_ref()
                .map(|e| ctx.radians(e))
                .transpose()?
                .unwrap_or(TAU / n as f64);
            for i in 0..n {
                copy(V::ZERO, step * i as f64)?;
            }
        }
        Transform::Mirror(_) => return Err(Error::model("unsupported ellipse reflection")),
        other => {
            for delta in ctx.positions(other)? {
                copy(delta, 0.)?;
            }
        }
    }
    for (i, (o, _)) in result.iter().enumerate() {
        for (other, _) in &result[..i] {
            let d = (o.center[0] - other.center[0]).hypot(o.center[1] - other.center[1]);
            if d <= o.radii[0].max(o.radii[1]) + other.radii[0].max(other.radii[1]) {
                return Err(Error::model(
                    "ellipse copies need separated bounding circles",
                ));
            }
        }
    }
    Ok(Some(result))
}

pub(super) fn section(sketch: &Sketch, env: &Env, formulas: &super::Formulas) -> R<Section> {
    supported_section(sketch, env, formulas, None)
}

pub(super) fn supported_section(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    support: Option<&Section>,
) -> R<Section> {
    let budget = std::cell::Cell::new(1024);
    let mut ctx = SketchEval {
        support,
        profiles: &sketch.profiles,
        formulas,
        budget: &budget,
        env,
        names: BTreeMap::new(),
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
                    return Err(Error::model("single-spline loop requires a periodic curve"));
                }
                let run = |points| crate::ir::PathRun {
                    points,
                    smooth_start: false,
                    smooth_end: false,
                };
                return Ok(Section::SplinePath(vec![
                    run(points.into_iter().map(array).collect()),
                    run(vec![array(last), array(first)]),
                ]));
            }
            Profile::Path(start, steps, None)
                if steps.iter().any(|s| matches!(s, Step::Spline(..))) =>
            {
                let first = ctx.p(start)?;
                let mut p = first;
                let mut runs = vec![];
                for step in steps {
                    let mut pts = vec![p];
                    match step {
                        Step::Line(end) => pts.push(ctx.p(end)?),
                        Step::Spline(list, ..) => {
                            let points = ctx.positions(list)?;
                            if points.len() < 2 {
                                return Err(Error::model("spline requires two further points"));
                            }
                            pts.extend(points);
                        }
                        Step::Arc(..) => return Err(Error::model("mixed arc and spline outline")),
                    }
                    if pts.windows(2).any(|q| q[0].dist(q[1]) < 1e-9) {
                        return Err(Error::model("repeated spline point"));
                    }
                    p = *pts.last().unwrap();
                    runs.push(crate::ir::PathRun {
                        points: pts.into_iter().map(array).collect(),
                        smooth_start: matches!(step, Step::Spline(_, true, _)),
                        smooth_end: matches!(step, Step::Spline(_, _, true)),
                    });
                }
                if p.dist(first) > 1e-9 {
                    runs.push(crate::ir::PathRun {
                        points: vec![array(p), array(first)],
                        smooth_start: false,
                        smooth_end: false,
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
                if let Ok(region) = ctx.path(start, steps, None) {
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
    if sketch.profiles.iter().any(|(_, p)| has_ellipse(p)) {
        return elliptic_section(sketch, &ctx);
    }
    // References are construction inputs. Keep them available to later
    // expressions, but only union the independent results (audit #58).
    fn inputs<'a>(p: &'a Profile, used: &mut BTreeSet<&'a str>) {
        match p {
            Profile::Reference(name) => {
                used.insert(name);
            }
            Profile::Combine(a, _, b) => {
                inputs(a, used);
                inputs(b, used);
            }
            Profile::Transform(p, t) => {
                if let Transform::Spread { field, .. } | Transform::AnchoredSpread { field, .. } =
                    t.as_ref()
                {
                    used.insert(field);
                }
                inputs(p, used);
            }
            Profile::Offset(p, _) | Profile::Round(p, _) => inputs(p, used),
            _ => {}
        }
    }
    let mut used = BTreeSet::new();
    for (name, p) in &sketch.profiles {
        let r = ctx.region(p, 0)?;
        if ctx.names.insert(name.clone(), r).is_some() {
            return Err(Error::model(format!("duplicate region {name}")));
        }
        inputs(p, &mut used);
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
    let ctx = SketchEval {
        support: None,
        profiles: &[],
        env,
        names: Default::default(),
        formulas: &Default::default(),
        budget: &std::cell::Cell::new(0),
    };
    Ok(ctx.positions(t)?.into_iter().map(array).collect())
}

fn has_ellipse(p: &Profile) -> bool {
    match p {
        Profile::Ellipse(..) => true,
        Profile::Combine(a, _, b) => has_ellipse(a) || has_ellipse(b),
        _ => false,
    }
}

// Keep conics out of the circular-arc region engine. Resolve aliases in
// declaration order, with the same precedence as other profile expressions.
fn elliptic_section(sketch: &Sketch, ctx: &SketchEval) -> R<Section> {
    use crate::ir::{Oval, Point};
    #[derive(Clone)]
    enum Shape {
        Inset(Oval, f64),
        Band(Oval, Option<Oval>, Option<[Point; 2]>),
        Rect([Point; 2]),
        Notch([Point; 2], Oval),
        Joined([Point; 2], Oval),
    }
    use Shape::*;
    fn resolve(p: &Profile, ctx: &SketchEval, names: &BTreeMap<String, Shape>) -> R<Shape> {
        let center = |c: &Option<Coord>| {
            c.as_ref()
                .map(|p| ctx.p(p))
                .transpose()
                .map(|v| v.unwrap_or(V::ZERO))
        };
        match p {
            Profile::Reference(k) => names
                .get(k)
                .cloned()
                .ok_or_else(|| Error::model(format!("unknown profile {k}"))),
            Profile::Offset(p, d) => {
                let Band(e, None, None) = resolve(p, ctx, names)? else {
                    return Err(Error::model("expected single ellipse"));
                };
                Ok(Inset(e, -length(d, ctx.env)?))
            }
            Profile::Ellipse(w, h, c) => Ok(Band(
                Oval {
                    center: array(center(c)?),
                    radii: [ctx.positive(w)? / 2., ctx.positive(h)? / 2.],
                },
                None,
                None,
            )),
            Profile::Rect(w, h, o) if o.corners.is_empty() && o.turn.is_none() => {
                let c = center(&o.center)?;
                let half = V::new(ctx.positive(w)? / 2., ctx.positive(h)? / 2.);
                Ok(Rect([array(c - half), array(c + half)]))
            }
            Profile::Polygon(pts, o)
                if pts.len() == 4
                    && o.corners.is_empty()
                    && o.center.is_none()
                    && o.turn.is_none() =>
            {
                let vertices = pts
                    .iter()
                    .map(|v| match v {
                        Vertex::Direct(c) => ctx.p(c),
                        _ => Err(Error::model("expected explicit rectangle corners")),
                    })
                    .collect::<R<Vec<_>>>()?;
                let [a, b, c, d] = vertices[..] else {
                    unreachable!()
                };
                // Require exact alternating horizontal/vertical edges and a
                // nonzero diagonal. Never substitute a polygon's bounding box.
                if a.x == c.x
                    || a.y == c.y
                    || !((a.x == b.x && b.y == c.y && c.x == d.x && d.y == a.y)
                        || (a.y == b.y && b.x == c.x && c.y == d.y && d.x == a.x))
                {
                    return Err(Error::model("expected axis-aligned rectangle"));
                }
                Ok(Rect([
                    [a.x.min(c.x), a.y.min(c.y)],
                    [a.x.max(c.x), a.y.max(c.y)],
                ]))
            }
            Profile::Combine(a, op, b) => {
                match (resolve(a, ctx, names)?, op, resolve(b, ctx, names)?) {
                    (Rect(r), Op::Add, Band(e, None, None))
                    | (Band(e, None, None), Op::Add, Rect(r)) => Ok(Joined(r, e)),
                    (Rect(r), Op::Subtract, Band(e, None, None)) => Ok(Notch(r, e)),
                    (Band(a, None, None), Op::Subtract, Band(b, None, None)) => {
                        // Bound the inner disk in outer unit-circle coordinates
                        // by its centre displacement plus its largest semiaxis.
                        let [x, y] = a.center;
                        let [u, v] = a.radii;
                        if ((b.center[0] - x) / u).hypot((b.center[1] - y) / v)
                            + (b.radii[0] / u).max(b.radii[1] / v)
                            >= 1.
                        {
                            return Err(Error::model(
                                "ellipse subtraction requires a strictly nested opening",
                            ));
                        }
                        Ok(Band(a, Some(b), None))
                    }
                    (Band(a, b, None), Op::Multiply, Rect(r))
                    | (Rect(r), Op::Multiply, Band(a, b, None)) => Ok(Band(a, b, Some(r))),
                    _ => Err(Error::model("unsupported ellipse combination")),
                }
            }
            _ => Err(Error::model("expected ellipse or axis-aligned rectangle")),
        }
    }
    let mut names = BTreeMap::new();
    for (name, p) in &sketch.profiles {
        let shape = resolve(p, ctx, &names)?;
        if names.insert(name.clone(), shape).is_some() {
            return Err(Error::model(format!("duplicate region {name}")));
        }
    }
    let shape = names.remove(&sketch.profile_name);
    if let Some(Joined(r, e)) = shape {
        return Ok(Section::RectUnion(r, e));
    }
    if let Some(Notch(r, e)) = shape {
        return Ok(Section::NotchedRect(r, e));
    }
    if let Some(Inset(e, d)) = shape {
        return Ok(Section::InsetEllipse(e, d));
    }
    let Some(Band(outer, inner, clip)) = shape else {
        return Err(Error::model("expected an elliptical result"));
    };
    Ok(Section::EllipticRegion { outer, inner, clip })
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
    boundary_index(sketch, env, formulas, section, profile, index)
}

// Translate a source edge label to the normalized sweep boundary. In
// particular a clockwise polygon need not retain its input edge order.
pub(super) fn named_side(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    section: &Section,
    member: &str,
) -> R<String> {
    let [(_, profile)] = sketch.profiles.as_slice() else {
        return Err(Error::model("side needs an unambiguous original profile"));
    };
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
            if matches!(section, Section::Rectangle { .. }) {
                return Ok(face.into());
            }
            i
        }
        Profile::Polygon(..) => index(
            member
                .strip_prefix("edge.")
                .ok_or_else(|| Error::model("expected polygon edge"))?,
        )?,
        Profile::Path(..) => index(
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
    let j = boundary_index(sketch, env, formulas, section, profile, label)?;
    Ok(format!("edge_0_{j}"))
}

fn boundary_index(
    sketch: &Sketch,
    env: &Env,
    formulas: &super::Formulas,
    section: &Section,
    profile: &Profile,
    label: usize,
) -> R<usize> {
    let ctx = SketchEval {
        support: None,
        profiles: &sketch.profiles,
        formulas,
        budget: &std::cell::Cell::new(1024),
        env,
        names: BTreeMap::new(),
    };
    let region = ctx.region(profile, 0)?;
    if contours(region.clone())? != *section {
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
    Ok(j)
}

#[cfg(test)]
mod gear_tests {
    use super::*;

    #[test]
    fn backlash_narrows_the_tip_without_changing_phase() {
        // A tooth loses the backlash distance at the pitch circle.
        // The same angular reduction applies at the outside circle.
        let tips = |gap| {
            let shape = gear(24, 1.5, gap, 20_f64.to_radians(), 0.1).unwrap();
            shape.loops[0]
                .segs
                .iter()
                .filter_map(|edge| match edge.geom {
                    Geom::Arc { r, a0, sweep, .. } if r > 18. => Some((a0 + sweep / 2., sweep)),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        let (full, narrow) = (tips(0.), tips(0.06));
        assert_eq!((full.len(), narrow.len()), (24, 24));
        for ((a, w), (b, t)) in full.into_iter().zip(narrow) {
            assert!((a - b).abs() < 1e-12);
            assert!(((w - t) * 18. - 0.06).abs() < 1e-12);
        }
    }

    #[test]
    fn pitch_phase_and_undercut_boundary() {
        let angle = 20_f64.to_radians();
        let phase = 7_f64.to_radians();
        for n in [12, 17] {
            assert!(
                gear(n, 2., 0., angle, phase)
                    .unwrap_err()
                    .message()
                    .contains("undercut")
            );
        }
        for n in [18, 32] {
            let shape = gear(n, 2., 0., angle, phase).unwrap();
            // With module 2 the pitch radius equals the tooth count.
            // Each tip land is one module outside this circle.
            let mut tips = vec![];
            for edge in &shape.loops[0].segs {
                if let Geom::Arc { r, a0, sweep, .. } = edge.geom
                    && r > n as f64
                {
                    assert_eq!(r - 2., n as f64);
                    tips.push(polar(a0 + sweep / 2.));
                }
            }
            assert_eq!(tips.len(), n);
            for i in 0..n {
                let expected = polar(phase + TAU * i as f64 / n as f64);
                assert!(tips.iter().any(|v| v.dist(expected) < 1e-12));
            }
        }
    }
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
