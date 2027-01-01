//! Bounded planar cubic approximation for sampled sculpt slab regions.
use super::*;
use springrep::profile::Segment;

const MAX_SEGMENTS: usize = 16_384;

fn chord_distance(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let delta = b - a;
    let squared = delta.dot(delta);
    if squared > 0. {
        p.dist(a + delta * ((p - a).dot(delta) / squared).clamp(0., 1.))
    } else {
        p.dist(a)
    }
}

pub(super) fn approximate(profile: Profile, detail: f64) -> StepResult<(Profile, f64)> {
    if !profile.loops.iter().any(|lp| {
        lp.segments
            .iter()
            .any(|s| matches!(s.segment, Segment::Spline { .. }))
    }) {
        return Ok((profile, 0.));
    }
    // Check the original curved outline before discretizing it, then use
    // the ordinary line/arc region topology checks on the approximation.
    let profile = profile.normalized()?;
    let mut loops = Vec::with_capacity(profile.loops.len());
    let mut padding = 0.0_f64;
    let mut count = 0;
    for lp in profile.loops {
        let mut segments = Vec::new();
        for named in lp.segments {
            let Segment::Spline { curve, reversed } = &named.segment else {
                segments.push(named);
                continue;
            };
            let (start, end) = curve.domain();
            let mut spans = Vec::new();
            for pair in curve.knots().windows(2) {
                let a = pair[0].max(start);
                let b = pair[1].min(end);
                if b <= a {
                    continue;
                }
                let span = super::super::prisms::trim_cubic_bspline(curve, a, b)
                    .ok_or("cannot resolve cubic spline span for sampled slab")?;
                let [a, b, c, d] = *span.control_points() else {
                    return Err("sampled slab requires cubic spline spans".into());
                };
                spans.push([a, b, c, d].map(|p| Vec2::new(p.x, p.y)));
            }
            if spans.is_empty() {
                return Err("empty spline span for sampled slab".into());
            }
            if *reversed {
                spans.reverse();
                for span in &mut spans {
                    span.reverse();
                }
            }
            for span in spans {
                // Both the local profile scale and the requested grid
                // spacing bound the curve approximation independently.
                let scale = span.iter().map(|p| p.dist(span[0])).fold(0., f64::max);
                let tolerance = (detail / 32.).min(scale * 0.001);
                if tolerance <= 0. || !tolerance.is_finite() {
                    return Err("degenerate cubic spline span for sampled slab".into());
                }
                padding = padding.max(tolerance);
                let mut stack = vec![(span, 0)];
                while let Some((p, depth)) = stack.pop() {
                    let chord = p[0].dist(p[3]);
                    // A Bezier span lies in its control hull. Distance to
                    // a finite chord is convex, so the two interior
                    // controls bound the maximum deviation of the curve.
                    let deviation =
                        chord_distance(p[1], p[0], p[3]).max(chord_distance(p[2], p[0], p[3]));
                    if deviation <= tolerance && chord > springrep::tol::LINEAR {
                        if count == MAX_SEGMENTS {
                            return Err("sampled slab spline exceeds segment limit".into());
                        }
                        segments.push(NamedSegment {
                            segment: Segment::Line { a: p[0], b: p[3] },
                            names: named.names.clone(),
                        });
                        count += 1;
                    } else {
                        if depth == 32 || !deviation.is_finite() || !chord.is_finite() {
                            return Err("cannot resolve sampled slab spline at this detail".into());
                        }
                        let (left, right) = super::super::prisms::bezier_split(&p);
                        stack.push((right, depth + 1));
                        stack.push((left, depth + 1));
                    }
                }
            }
        }
        loops.push(ProfileLoop { segments });
    }
    Ok((Profile { loops }, padding))
}
