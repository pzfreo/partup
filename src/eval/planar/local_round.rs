//! Isolated simultaneous radius reduction on a shared straight sketch edge.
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
    radius: f64,
    start: V,
    end: V,
    requested_centres: [V; 2],
}

fn reduced_pair(shape: &Region, corners: &[(String, String)], requested: f64) -> Option<Reduction> {
    let corners: HashSet<_> = corners.iter().collect();
    let mut reduction = None;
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
            // Exact-touch policy and multiple linked/disconnected pair
            // conflicts are not established by the source evidence.
            if requested_gap >= -LINEAR || reduction.is_some() {
                return None;
            }
            let cents = requested * 100.;
            if !cents.is_finite() || !(1. ..9_007_199_254_740_991.).contains(&cents) {
                return None;
            }
            let mut upper = cents.floor() as u64;
            if (upper + 1) as f64 / 100. <= requested {
                upper += 1;
            } else if upper as f64 / 100. > requested {
                upper -= 1;
            }
            if upper == 0 || gap(0.01)? <= LINEAR {
                return None;
            }
            // Both established setback functions are monotone; search
            // the discrete centesimal radii for the greatest positive
            // remaining line. An exact-touch next cent is ambiguous.
            let mut lo = 1;
            let mut hi = upper + 1;
            while hi - lo > 1 {
                let mid = lo + (hi - lo) / 2;
                if gap(mid as f64 / 100.)? > LINEAR {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            if hi <= upper && gap(hi as f64 / 100.)?.abs() <= LINEAR {
                return None;
            }
            let radius = lo as f64 / 100.;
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
            reduction = Some(Reduction {
                first,
                second,
                shared_name,
                radius,
                start: a + direction * x,
                end: b - direction * y,
                requested_centres,
            });
        }
    }
    let reduction = reduction?;
    isolated(shape, &corners, requested, &reduction).then_some(reduction)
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
    reduction: &Reduction,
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
            if name == reduction.shared_name {
                continue;
            }
            let first = (
                format!("edge{loop_index}_{}", (i + n - 1) % n),
                name.clone(),
            );
            let second = (name, format!("edge{loop_index}_{}", (i + 1) % n));
            if !corners.contains(&first) || !corners.contains(&second) {
                continue;
            }
            let trim = |pair: &(String, String), at_start| {
                if *pair == reduction.first {
                    contact(&shared.geom, reduction.requested_centres[0], requested)
                } else if *pair == reduction.second {
                    contact(&shared.geom, reduction.requested_centres[1], requested)
                } else {
                    independent_trim(lp, i, pair, at_start, requested)
                }
            };
            let (Some(start), Some(end)) = (trim(&first, true), trim(&second, false)) else {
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

// Retry the existing finite-edge tangent construction with the single
// independently feasible paired reduction. Verify its actual remaining
// tangent line, retain every other requested corner, and reject a new
// global crossing instead of guessing a second reduction policy.
pub(super) fn retry(
    shape: &Region,
    corners: &[(String, String)],
    requested: f64,
) -> Option<Region> {
    let reduction = reduced_pair(shape, corners, requested)?;
    let mut rounded = shape.clone();
    for pair in corners {
        let radius = if *pair == reduction.first || *pair == reduction.second {
            reduction.radius
        } else {
            requested
        };
        match rounded.fillet(&pair.0, &pair.1, radius) {
            Ok(1) => {}
            Err(_) if fillet_across_spline_run(&mut rounded, &pair.0, &pair.1, radius) => {}
            _ => return None,
        }
    }
    {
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
