//! Exact conic/ellipse instance expansion and elliptic region evaluation.
use super::*;

// Preserve exact conics through rigid transformations. Separate profiles
// must be disjoint, so use a conservative bounding circle test.
pub(super) fn ellipse_instances(
    ctx: &SketchEval,
    p: &Profile,
) -> R<Option<Vec<(crate::ir::Oval, f64)>>> {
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

pub(super) fn has_ellipse(p: &Profile) -> bool {
    match p {
        Profile::Ellipse(..) => true,
        Profile::Combine(a, _, b) => has_ellipse(a) || has_ellipse(b),
        _ => false,
    }
}

// Keep conics out of the circular-arc region engine. Resolve aliases in
// declaration order, with the same precedence as other profile expressions.
pub(super) fn elliptic_section(sketch: &Sketch, ctx: &SketchEval) -> R<Section> {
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
