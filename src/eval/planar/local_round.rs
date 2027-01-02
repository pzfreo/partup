//! Local radius reductions on shared straight sketch edges.
use super::{Geom, Loop, Region, SPLINE_RUN_TAG_PREFIX, V, fillet_across_spline_run};
use springrep::tol::LINEAR;
use std::collections::HashSet;

// Tangent setback away from one end of a shared straight line. The
// line/line expression is independent of the incident edge lengths.
// For a concave external line/circle join, offsetting the line and
// expanding the circle by r gives a radicand linear in r. Following
// the root from the original corner yields a monotone setback.
fn setback(shared: &Geom, other: &Geom, at_start: bool, radius: f64) -> Option<f64> {
    let Geom::Line { a, b } = *shared else {
        return None;
    };
    let length = a.dist(b);
    if !length.is_finite() || length <= LINEAR {
        return None;
    }
    let direction = (b - a) / length;
    let (incoming, outgoing, corner, endpoint) = if at_start {
        (other.tangent(1.), direction, a, other.end())
    } else {
        (direction, other.tangent(0.), b, other.start())
    };
    if corner.dist(endpoint) > LINEAR {
        return None;
    }
    let turn = incoming.cross(outgoing).atan2(incoming.dot(outgoing));
    let setback = match *other {
        Geom::Line { .. } => radius * (turn.abs() / 2.).tan(),
        Geom::Arc { c, r, sweep, .. } => {
            let sign = turn.signum();
            // Only the evidenced external circle-offset branch is used
            // for the shared-edge conflict. Other local cases keep the
            // existing exact-round path and its diagnostics.
            if sign * sweep.signum() >= 0. || (corner.dist(c) - r).abs() > LINEAR {
                return None;
            }
            let along = (corner - c).dot(direction);
            if (at_start && along <= LINEAR) || (!at_start && along >= -LINEAR) {
                return None;
            }
            let h = (c - corner).dot(direction.perp());
            let base = (r - h) * (r + h);
            let growth = 2. * (r + sign * h);
            if base <= 0. || growth <= 0. {
                return None;
            }
            // Rationalize sqrt(base+growth*r)-sqrt(base) to preserve
            // small positive changes for large circle carriers.
            let change = growth * radius;
            change / ((base + change).sqrt() + base.sqrt())
        }
    };
    (setback.is_finite() && setback > 0.).then_some(setback)
}

struct Reduction {
    first: (String, String),
    second: (String, String),
    shared_name: String,
    loop_index: usize,
    segment_index: usize,
    radii: [f64; 2],
    start: V,
    end: V,
    requested_centres: [V; 2],
}

fn reduced_pairs(
    shape: &Region,
    corners: &[(String, String)],
    requested: f64,
) -> Option<Vec<Reduction>> {
    let corners: HashSet<_> = corners.iter().collect();
    let mut reductions: Vec<Reduction> = Vec::new();
    for (loop_index, lp) in shape.loops.iter().enumerate() {
        let n = lp.segs.len();
        if n < 3 {
            continue;
        }
        for (i, shared) in lp.segs.iter().enumerate() {
            let Geom::Line { a, b } = shared.geom else {
                continue;
            };
            let prev = (i + n - 1) % n;
            let next = (i + 1) % n;
            let p = &lp.segs[prev];
            let q = &lp.segs[next];
            // A polygonal chord introduced by spline flattening is not
            // evidence of an original straight shared carrier.
            if [p, shared, q].iter().any(|s| {
                s.names
                    .iter()
                    .any(|name| name.starts_with(SPLINE_RUN_TAG_PREFIX))
            }) {
                continue;
            }
            let shared_name = format!("edge{loop_index}_{i}");
            let first = (format!("edge{loop_index}_{prev}"), shared_name.clone());
            let second = (shared_name.clone(), format!("edge{loop_index}_{next}"));
            if !corners.contains(&first) || !corners.contains(&second) {
                continue;
            }
            let length = a.dist(b);
            let setbacks = |r| {
                Some((
                    setback(&shared.geom, &p.geom, true, r)?,
                    setback(&shared.geom, &q.geom, false, r)?,
                ))
            };
            let gap = |r| {
                let (x, y) = setbacks(r)?;
                Some(length - x - y)
            };
            let Some(requested_gap) = gap(requested) else {
                continue;
            };
            if requested_gap > LINEAR {
                continue;
            }
            // Exact-touch policy remains unresolved. Record each
            // independent equal-radius constraint before resolving the
            // supported connected components below.
            if requested_gap >= -LINEAR {
                return None;
            }
            // Only equal-radius pairs establish the coarser lattice in
            // the demonstrated decade. Its selection follows the bound
            // on the monotone gap, independently of the requested radius.
            let divisions =
                if requested >= 1. && gap(1.)? > LINEAR && (requested < 10. || gap(10.)? < -LINEAR)
                {
                    10.
                } else {
                    100.
                };
            let radius = largest_radius(requested, divisions, gap)?;
            let (x, y) = setbacks(radius)?;
            let direction = (b - a) / length;
            let (rx, ry) = setbacks(requested)?;
            // At the requested radius, the two independently predicted
            // feet may extend past the short shared segment. Their
            // tangent centres still determine the contact on each
            // neighbouring carrier. Checking only the reduced result
            // could hide a second conflict on a neighbouring arc.
            let first_sign = p.geom.tangent(1.).cross(direction).signum();
            let second_sign = direction.cross(q.geom.tangent(0.)).signum();
            let requested_centres = [
                a + direction * rx + direction.perp() * (first_sign * requested),
                b - direction * ry + direction.perp() * (second_sign * requested),
            ];
            reductions.push(Reduction {
                first,
                second,
                shared_name,
                loop_index,
                segment_index: i,
                radii: [radius; 2],
                start: a + direction * x,
                end: b - direction * y,
                requested_centres,
            });
        }
    }
    if reductions.is_empty() || !isolated(shape, &corners, requested, &reductions) {
        return None;
    }
    resolve_links(shape, requested, &mut reductions)?;
    Some(reductions)
}

// The established setbacks are monotone. Search the discrete radius
// lattice for the greatest strictly positive remnant, including a
// possible unreduced request (needed for the asymmetric neighbor).
fn largest_radius(requested: f64, divisions: f64, gap: impl Fn(f64) -> Option<f64>) -> Option<f64> {
    let requested_gap = gap(requested)?;
    if requested_gap > LINEAR {
        return Some(requested);
    }
    if requested_gap >= -LINEAR {
        return None;
    }
    let steps = requested * divisions;
    if !steps.is_finite() || !(1. ..9_007_199_254_740_991.).contains(&steps) {
        return None;
    }
    let mut upper = steps.floor() as u64;
    if (upper + 1) as f64 / divisions <= requested {
        upper += 1;
    } else if upper as f64 / divisions > requested {
        upper -= 1;
    }
    if upper == 0 || gap(1. / divisions)? <= LINEAR {
        return None;
    }
    let mut lo = 1;
    let mut hi = upper + 1;
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        if gap(mid as f64 / divisions)? > LINEAR {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    if hi <= upper && gap(hi as f64 / divisions)?.abs() <= LINEAR {
        return None;
    }
    Some(lo as f64 / divisions)
}

// Resolve a two-edge path only: the central convex line/line corner
// is shared, and both outer concave joins follow the same circle.
// The unique tighter equal-radius pair fixes the shared corner before
// solving the one remaining radius. Other graphs have no established
// order; retain the ordinary located round failure for them.
fn resolve_links(shape: &Region, requested: f64, reductions: &mut [Reduction]) -> Option<()> {
    let overlaps = |a: &Reduction, b: &Reduction| {
        a.first == b.first || a.first == b.second || a.second == b.first || a.second == b.second
    };
    let mut neighbors = vec![None; reductions.len()];
    for (i, a) in reductions.iter().enumerate() {
        for (j, b) in reductions.iter().enumerate().skip(i + 1) {
            if overlaps(a, b) {
                if neighbors[i].is_some() || neighbors[j].is_some() {
                    return None;
                }
                neighbors[i] = Some(j);
                neighbors[j] = Some(i);
            }
        }
    }
    for (i, neighbor) in neighbors.into_iter().enumerate() {
        let Some(j) = neighbor.filter(|&j| i < j) else {
            continue;
        };
        let (before, after) = reductions.split_at_mut(j);
        let (a, b) = (&mut before[i], &mut after[0]);
        let (a, b) = if a.second == b.first {
            (a, b)
        } else if b.second == a.first {
            (b, a)
        } else {
            return None;
        };
        if a.loop_index != b.loop_index {
            return None;
        }
        let lp = &shape.loops[a.loop_index];
        let n = lp.segs.len();
        let ia = a.segment_index;
        let ib = b.segment_index;
        if ib != (ia + 1) % n || n < 4 {
            return None;
        }
        let p = &lp.segs[(ia + n - 1) % n].geom;
        let q = &lp.segs[(ib + 1) % n].geom;
        let (
            &Geom::Arc {
                c: ca,
                r: ra,
                sweep: sa,
                ..
            },
            &Geom::Arc {
                c: cb,
                r: rb,
                sweep: sb,
                ..
            },
        ) = (p, q)
        else {
            return None;
        };
        let ga = &lp.segs[ia].geom;
        let gb = &lp.segs[ib].geom;
        let turn = ga.tangent(1.).cross(gb.tangent(0.));
        if ca.dist(cb) != 0. || ra != rb || sa.signum() != sb.signum() || turn * sa.signum() <= 0. {
            return None;
        }
        // Both outer setbacks have already been established on the
        // external concave branch by reduced_pairs. Equal discrete
        // limits give no independently evidenced priority.
        let (fixed, free, shared_end) = if a.radii[0] < b.radii[0] {
            (a.radii[0], b, 0)
        } else if b.radii[0] < a.radii[0] {
            (b.radii[0], a, 1)
        } else {
            return None;
        };
        let k = free.segment_index;
        let carrier = &lp.segs[k].geom;
        let prev = &lp.segs[(k + n - 1) % n].geom;
        let next = &lp.segs[(k + 1) % n].geom;
        let length = carrier.len();
        let pair = |r| {
            if shared_end == 0 {
                [fixed, r]
            } else {
                [r, fixed]
            }
        };
        let trims = |radii: [f64; 2]| {
            Some([
                setback(carrier, prev, true, radii[0])?,
                setback(carrier, next, false, radii[1])?,
            ])
        };
        // No above-one asymmetric successor lattice is independently
        // established. Retain the original centesimal search here.
        let radius = largest_radius(requested, 100., |r| {
            let [x, y] = trims(pair(r))?;
            Some(length - x - y)
        })?;
        free.radii = pair(radius);
        let [x, y] = trims(free.radii)?;
        let direction = carrier.tangent(0.);
        free.start = carrier.start() + direction * x;
        free.end = carrier.end() - direction * y;
    }
    Some(())
}

// Derive the contact parameter on a carrier from the already established
// tangent centre of a selected corner, without requiring its short shared
// line to accommodate the unreduced radius.
fn contact(carrier: &Geom, centre: V, radius: f64) -> Option<f64> {
    let foot = match *carrier {
        Geom::Line { a, b } => {
            let direction = (b - a) / a.dist(b);
            a + direction * (centre - a).dot(direction)
        }
        Geom::Arc { c, r, .. } => c + (centre - c) * (r / centre.dist(c)),
    };
    let t = carrier.param(foot);
    let epsilon = LINEAR / carrier.len();
    (t.is_finite()
        && t >= -epsilon
        && t <= 1. + epsilon
        && (centre.dist(foot) - radius).abs() <= LINEAR)
        .then_some(t.clamp(0., 1.))
}

// For a non-selected corner, ask the existing finite-geometry tangent
// operation about that corner in isolation. Only three adjacent segments
// are needed, avoiding a complete outline clone for each pair. They are
// not used as an independently closed region.
fn independent_trim(
    lp: &Loop,
    i: usize,
    pair: &(String, String),
    at_start: bool,
    radius: f64,
) -> Option<f64> {
    let n = lp.segs.len();
    let carrier = &lp.segs[i].geom;
    let name = if at_start { &pair.1 } else { &pair.0 };
    let mut local = Region {
        loops: vec![Loop {
            segs: vec![
                lp.segs[(i + n - 1) % n].clone(),
                lp.segs[i].clone(),
                lp.segs[(i + 1) % n].clone(),
            ],
        }],
    };
    if local.fillet(&pair.0, &pair.1, radius).ok()? != 1 {
        return None;
    }
    let mut segments = local.segs().filter(|s| s.names.contains(name));
    let geom = &segments.next()?.geom;
    if segments.next().is_some() {
        return None;
    }
    let foot = if at_start { geom.start() } else { geom.end() };
    Some(carrier.param(foot))
}

fn isolated(
    shape: &Region,
    corners: &HashSet<&(String, String)>,
    requested: f64,
    reductions: &[Reduction],
) -> bool {
    for (loop_index, lp) in shape.loops.iter().enumerate() {
        let n = lp.segs.len();
        if n < 3 {
            // A two-carrier loop can present the same named pair at
            // either endpoint. The one-corner finite trim is then not
            // independently determined by the names in this fallback.
            if n == 2
                && (corners
                    .contains(&(format!("edge{loop_index}_0"), format!("edge{loop_index}_1")))
                    || corners
                        .contains(&(format!("edge{loop_index}_1"), format!("edge{loop_index}_0"))))
            {
                return false;
            }
            continue;
        }
        for (i, shared) in lp.segs.iter().enumerate() {
            let name = format!("edge{loop_index}_{i}");
            if reductions.iter().any(|r| name == r.shared_name) {
                continue;
            }
            let first = (
                format!("edge{loop_index}_{}", (i + n - 1) % n),
                name.clone(),
            );
            let second = (name, format!("edge{loop_index}_{}", (i + 1) % n));
            let first_selected = corners.contains(&first);
            let second_selected = corners.contains(&second);
            if !(first_selected || second_selected)
                || reductions.len() == 1 && !(first_selected && second_selected)
            {
                continue;
            }
            let trim = |pair: &(String, String), at_start| {
                if let Some((reduction, end)) = reductions.iter().find_map(|r| {
                    if *pair == r.first {
                        Some((r, 0))
                    } else if *pair == r.second {
                        Some((r, 1))
                    } else {
                        None
                    }
                }) {
                    contact(&shared.geom, reduction.requested_centres[end], requested)
                } else {
                    independent_trim(lp, i, pair, at_start, requested)
                }
            };
            let start = if first_selected {
                trim(&first, true)
            } else {
                Some(0.)
            };
            let end = if second_selected {
                trim(&second, false)
            } else {
                Some(1.)
            };
            let (Some(start), Some(end)) = (start, end) else {
                return false;
            };
            // A second carrier that is swallowed, reversed, or within
            // the linear uncertainty is another constraint. No traversal
            // order has been independently established for such a graph.
            let length = shared.geom.len();
            let epsilon = LINEAR / length;
            let remaining = (end - start) * length;
            if !remaining.is_finite()
                || remaining <= LINEAR
                || start < -epsilon
                || end > 1. + epsilon
            {
                return false;
            }
        }
    }
    true
}

// Retry the existing finite-edge tangent construction with independent
// paired reductions. Verify each actual remaining tangent line, retain
// all other requested corner radii, and reject a new global crossing.
pub(super) fn retry(
    shape: &Region,
    corners: &[(String, String)],
    requested: f64,
) -> Option<Region> {
    let reductions = reduced_pairs(shape, corners, requested)?;
    let mut rounded = shape.clone();
    for pair in corners {
        let radius = reductions
            .iter()
            .find_map(|r| {
                if *pair == r.first {
                    Some(r.radii[0])
                } else if *pair == r.second {
                    Some(r.radii[1])
                } else {
                    None
                }
            })
            .unwrap_or(requested);
        match rounded.fillet(&pair.0, &pair.1, radius) {
            Ok(1) => {}
            Err(_) if fillet_across_spline_run(&mut rounded, &pair.0, &pair.1, radius) => {}
            _ => return None,
        }
    }
    for reduction in &reductions {
        let mut survivors = rounded
            .segs()
            .filter(|s| s.names.contains(&reduction.shared_name));
        let Geom::Line { a, b } = survivors.next()?.geom else {
            return None;
        };
        if survivors.next().is_some()
            || a.dist(reduction.start) > LINEAR
            || b.dist(reduction.end) > LINEAR
        {
            return None;
        }
    }
    rounded.check_simple().ok()?;
    Some(rounded)
}
