//! Equal-setback chamfers on a circular plate with separate circular bites.
use super::*;
pub(super) fn bevel(m: &Model, d: f64, name: &str) -> StepResult<Brep> {
    if m.first.motion != Motion::Linear
        || m.first.height <= d
        || m.hole.is_some()
        || m.following.len() != 1
    {
        return Err("unsupported scalloped bevel".into());
    }
    let Section::Contours(islands) = &m.first.section else {
        return Err("expected circular contours".into());
    };
    let [island] = islands.as_slice() else {
        return Err("expected single island".into());
    };
    let [ring] = island.as_slice() else {
        return Err("expected one outline".into());
    };
    let mut stock = None;
    let mut cuts = Vec::new();
    for arc in ring {
        let crate::ir::Edge::Arc {
            center,
            radius,
            sweep,
            ..
        } = *arc
        else {
            return Err("expected circular arcs".into());
        };
        let disk = (Vec2::new(center[0], center[1]), radius);
        if sweep > 0. {
            if stock.replace(disk).is_some_and(|prev| prev != disk) {
                return Err("multiple outer circles".into());
            }
        } else if !cuts.contains(&disk) {
            cuts.push(disk);
        }
    }
    let (center, r) = stock.ok_or("missing plate")?;
    if cuts.is_empty() || cuts.len() > 128 || d >= r {
        return Err("invalid plate setback".into());
    }
    for (i, &(q, a)) in cuts.iter().enumerate() {
        let h = center.dist(q);
        if h >= r + a
            || h <= (r - a).abs()
            || h <= (r - a - 2. * d).abs()
            || cuts[..i].iter().any(|&(p, b)| p.dist(q) <= a + b + 2. * d)
        {
            return Err("overlapping groove setbacks".into());
        }
    }
    // At elevation t above the shoulder the outside shrinks by t and
    // each concave groove grows by t. Intersecting cones trim one another.
    let blank = |q: Vec2, a: f64, delta: f64, tag: &str| -> StepResult<Brep> {
        let frame = |z| {
            Frame::new(
                vector(m.first.plane.world([q.x, q.y], z)),
                vector(m.first.plane.world([0., 0.], 1.)),
                vector(m.first.plane.world([1., 0.], 0.)),
            )
        };
        let lower = springrep::primitive::cylinder(
            &frame(m.first.base)?,
            a,
            m.first.height - d,
            &m.first.feature,
        )?;
        let upper = springrep::primitive::cone(
            &frame(m.first.base + m.first.height - d)?,
            a,
            a + delta,
            d,
            tag,
        )?;
        combine(&lower, &upper, Boolean::Add)
    };
    let mut out = blank(center, r, -d, name)?;
    for (q, a) in cuts {
        let tool = blank(q, a, d, name)?;
        out = combine(&out, &tool, Boolean::Cut)?;
    }
    Ok(out)
}
