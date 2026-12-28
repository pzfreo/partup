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
        Transform::Mirror(_) => return Ok(None),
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
                return Ok(None);
            }
        }
    }
    Ok(Some(result))
}

pub(super) fn has_ellipse(p: &Profile) -> bool {
    match p {
        Profile::Ellipse(..) => true,
        Profile::Combine(a, _, b) => has_ellipse(a) || has_ellipse(b),
        Profile::Offset(inner, _) => has_ellipse(inner),
        _ => false,
    }
}

/// Lower an axis-aligned ellipse into an exact-tangent `G¹`-smooth circular biarc `Region`
/// for general 2D Booleans (`+`, `-`, `&`), transforms, and `formula(...)` profiles (#244).
///
/// Each quadrant `[k·π/2, (k+1)·π/2]` is subdivided symmetrically using exact incenter biarcs
/// whose endpoints and unit tangents match the ellipse to machine precision and whose radial
/// deviation stays within `tol = 5e-5 mm` (tightened for tiny ellipses). Circles (`a == b`)
/// return a single exact `Geom::Arc`.
pub(super) fn ellipse_biarc_region(center: V, radii: [f64; 2]) -> R<Region> {
    let [a, b] = radii;
    if !a.is_finite() || !b.is_finite() || a <= 0. || b <= 0. {
        return Err(Error::model("expected positive ellipse dimensions"));
    }
    if a.min(b) < 1e-6 {
        return Err(Error::model("degenerate ellipse"));
    }
    if (a - b).abs() <= 1e-12 * a.max(b) {
        return Ok(Region {
            loops: vec![Loop {
                segs: vec![Seg {
                    geom: Geom::Arc {
                        c: center,
                        r: 0.5 * (a + b),
                        a0: 0.,
                        sweep: TAU,
                    },
                    names: Default::default(),
                }],
            }],
        });
    }
    const MAX_DEPTH: usize = 10;
    let tol = (5e-5_f64).min(1e-4 * a.min(b)).max(1e-7);

    fn eval_pt(center: V, a: f64, b: f64, t: f64) -> V {
        // Snap exact cardinal quadrant angles to eliminate sin(2π) / cos(π/2) roundoff.
        let (ct, st) = if (t - 0.0).abs() <= 1e-15 || (t - TAU).abs() <= 1e-15 {
            (1.0, 0.0)
        } else if (t - std::f64::consts::FRAC_PI_2).abs() <= 1e-15 {
            (0.0, 1.0)
        } else if (t - PI).abs() <= 1e-15 {
            (-1.0, 0.0)
        } else if (t - 3.0 * std::f64::consts::FRAC_PI_2).abs() <= 1e-15 {
            (0.0, -1.0)
        } else {
            (t.cos(), t.sin())
        };
        V::new(center.x + a * ct, center.y + b * st)
    }
    fn eval_tan(a: f64, b: f64, t: f64) -> V {
        let (ct, st) = if (t - 0.0).abs() <= 1e-15 || (t - TAU).abs() <= 1e-15 {
            (1.0, 0.0)
        } else if (t - std::f64::consts::FRAC_PI_2).abs() <= 1e-15 {
            (0.0, 1.0)
        } else if (t - PI).abs() <= 1e-15 {
            (-1.0, 0.0)
        } else if (t - 3.0 * std::f64::consts::FRAC_PI_2).abs() <= 1e-15 {
            (0.0, -1.0)
        } else {
            (t.cos(), t.sin())
        };
        let dx = -a * st;
        let dy = b * ct;
        let n = dx.hypot(dy);
        V::new(dx / n, dy / n)
    }
    fn radial_err(center: V, a: f64, b: f64, q: V) -> f64 {
        let nx = (q.x - center.x) / a;
        let ny = (q.y - center.y) / b;
        let f = nx * nx + ny * ny - 1.0;
        let grad = 2.0 * (nx / a).hypot(ny / b);
        if grad > 0.0 && f.is_finite() && grad.is_finite() {
            f.abs() / grad
        } else {
            f64::INFINITY
        }
    }
    fn emit_half_arc(p0: V, p1: V, c: V, r: f64, a0: f64, sweep: f64, out: &mut Vec<Geom>) {
        let seg_chord = p0.dist(p1);
        if seg_chord <= 1e-12 {
            return;
        }
        let sagitta = r * (1.0 - (0.5 * sweep).cos());
        let arc_ok = r.is_finite()
            && r > 0.0
            && c.x.is_finite()
            && c.y.is_finite()
            && a0.is_finite()
            && sweep.is_finite()
            && sweep > 1e-9
            && sagitta >= 1e-10
            && r <= 1e5 * seg_chord;
        if arc_ok {
            out.push(Geom::Arc { c, r, a0, sweep });
        } else {
            out.push(Geom::Line { a: p0, b: p1 });
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn emit_biarc(
        center: V,
        a: f64,
        b: f64,
        t0: f64,
        t1: f64,
        depth: usize,
        tol: f64,
        out: &mut Vec<Geom>,
    ) {
        let p0 = eval_pt(center, a, b, t0);
        let p1 = eval_pt(center, a, b, t1);
        let tan0 = eval_tan(a, b, t0);
        let tan1 = eval_tan(a, b, t1);
        let chord = p1 - p0;
        let c = chord.norm();
        if c <= 1e-12 {
            return;
        }
        let u = chord * (1.0 / c);
        let alpha = tan0.cross(u).atan2(tan0.dot(u));
        let beta = u.cross(tan1).atan2(u.dot(tan1));
        let d_cross = tan0.cross(tan1);
        let valid_geometry = alpha > 1e-9 && beta > 1e-9 && d_cross > 1e-12;
        if !valid_geometry {
            if depth < MAX_DEPTH && c > 1e-7 {
                let tm = 0.5 * (t0 + t1);
                emit_biarc(center, a, b, t0, tm, depth + 1, tol, out);
                emit_biarc(center, a, b, tm, t1, depth + 1, tol, out);
            } else {
                out.push(Geom::Line { a: p0, b: p1 });
            }
            return;
        }
        let s0 = chord.cross(tan1) / d_cross;
        let s1 = tan0.cross(chord) / d_cross;
        let v_pt = p0 + tan0 * s0;
        let perim = s0 + s1 + c;
        let join = (p0 * s1 + v_pt * c + p1 * s0) * (1.0 / perim);

        let r0 = (join - p0).norm() / (2.0 * (0.5 * alpha).sin());
        let r1 = (p1 - join).norm() / (2.0 * (0.5 * beta).sin());
        let c0 = p0 + tan0.perp() * r0;
        let c1 = p1 + tan1.perp() * r1;
        let a0_0 = (p0.y - c0.y).atan2(p0.x - c0.x);
        let a0_1 = (join.y - c1.y).atan2(join.x - c1.x);

        let m0 = c0 + polar(a0_0 + 0.5 * alpha) * r0;
        let m1 = c1 + polar(a0_1 + 0.5 * beta) * r1;
        let err = radial_err(center, a, b, m0).max(radial_err(center, a, b, m1));
        let needs_split = depth < MAX_DEPTH
            && (alpha + beta > std::f64::consts::FRAC_PI_6
                || err > tol
                || !r0.is_finite()
                || !r1.is_finite()
                || r0 <= 0.0
                || r1 <= 0.0);
        if needs_split {
            let tm = 0.5 * (t0 + t1);
            emit_biarc(center, a, b, t0, tm, depth + 1, tol, out);
            emit_biarc(center, a, b, tm, t1, depth + 1, tol, out);
            return;
        }
        emit_half_arc(p0, join, c0, r0, a0_0, alpha, out);
        emit_half_arc(join, p1, c1, r1, a0_1, beta, out);
    }

    let mut edges = Vec::with_capacity(64);
    for q in 0..4 {
        let t0 = q as f64 * std::f64::consts::FRAC_PI_2;
        let t1 = (q + 1) as f64 * std::f64::consts::FRAC_PI_2;
        emit_biarc(center, a, b, t0, t1, 0, tol, &mut edges);
    }
    if edges.is_empty() {
        return Err(Error::model("degenerate ellipse"));
    }
    let r = Region {
        loops: vec![Loop {
            segs: edges
                .into_iter()
                .map(|geom| Seg {
                    geom,
                    names: Default::default(),
                })
                .collect(),
        }],
    };
    r.check_simple().map_err(error)?;
    Ok(r)
}

pub(super) enum AnalyticEllipse {
    Exact(Section),
    Fallback,
}

// Keep exact analytic conics when the sketch matches an analytic form
// (`EllipticRegion`, `RectUnion`, `NotchedRect`, `InsetEllipse`); return
// `AnalyticEllipse::Fallback` so general 2D ellipse Booleans drop cleanly into
// the circular-biarc region engine (#244).
pub(super) fn try_elliptic_section(sketch: &Sketch, ctx: &SketchEval) -> R<AnalyticEllipse> {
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
    enum Resolve {
        Ok(Shape),
        Fallback,
    }
    fn resolve(p: &Profile, ctx: &SketchEval, names: &BTreeMap<String, Shape>) -> R<Resolve> {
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
                .map(Resolve::Ok)
                .ok_or_else(|| Error::model(format!("unknown profile {k}"))),
            Profile::Offset(p, d) => match resolve(p, ctx, names)? {
                Resolve::Ok(Band(e, None, None)) => Ok(Resolve::Ok(Inset(e, -length(d, ctx.env)?))),
                _ => Ok(Resolve::Fallback),
            },
            Profile::Ellipse(w, h, c) => Ok(Resolve::Ok(Band(
                Oval {
                    center: array(center(c)?),
                    radii: [ctx.positive(w)? / 2., ctx.positive(h)? / 2.],
                },
                None,
                None,
            ))),
            Profile::Rect(w, h, o) if o.corners.is_empty() && o.turn.is_none() => {
                let c = center(&o.center)?;
                let half = V::new(ctx.positive(w)? / 2., ctx.positive(h)? / 2.);
                Ok(Resolve::Ok(Rect([array(c - half), array(c + half)])))
            }
            Profile::Polygon(pts, o)
                if pts.len() == 4
                    && o.corners.is_empty()
                    && o.center.is_none()
                    && o.turn.is_none() =>
            {
                let mut vertices = Vec::with_capacity(4);
                for v in pts {
                    match v {
                        Vertex::Direct(c) => vertices.push(ctx.p(c)?),
                        _ => return Ok(Resolve::Fallback),
                    }
                }
                let [a, b, c, d] = vertices[..] else {
                    unreachable!()
                };
                if a.x == c.x
                    || a.y == c.y
                    || !((a.x == b.x && b.y == c.y && c.x == d.x && d.y == a.y)
                        || (a.y == b.y && b.x == c.x && c.y == d.y && d.x == a.x))
                {
                    return Ok(Resolve::Fallback);
                }
                Ok(Resolve::Ok(Rect([
                    [a.x.min(c.x), a.y.min(c.y)],
                    [a.x.max(c.x), a.y.max(c.y)],
                ])))
            }
            Profile::Combine(a, op, b) => {
                let Resolve::Ok(lhs) = resolve(a, ctx, names)? else {
                    return Ok(Resolve::Fallback);
                };
                let Resolve::Ok(rhs) = resolve(b, ctx, names)? else {
                    return Ok(Resolve::Fallback);
                };
                match (lhs, op, rhs) {
                    (Rect(r), Op::Add, Band(e, None, None))
                    | (Band(e, None, None), Op::Add, Rect(r)) => Ok(Resolve::Ok(Joined(r, e))),
                    (Rect(r), Op::Subtract, Band(e, None, None)) => Ok(Resolve::Ok(Notch(r, e))),
                    (Band(a, None, None), Op::Subtract, Band(b, None, None)) => {
                        let [x, y] = a.center;
                        let [u, v] = a.radii;
                        if ((b.center[0] - x) / u).hypot((b.center[1] - y) / v)
                            + (b.radii[0] / u).max(b.radii[1] / v)
                            >= 1.
                        {
                            return Ok(Resolve::Fallback);
                        }
                        Ok(Resolve::Ok(Band(a, Some(b), None)))
                    }
                    (Band(a, b, None), Op::Multiply, Rect(r))
                    | (Rect(r), Op::Multiply, Band(a, b, None)) => {
                        Ok(Resolve::Ok(Band(a, b, Some(r))))
                    }
                    _ => Ok(Resolve::Fallback),
                }
            }
            _ => Ok(Resolve::Fallback),
        }
    }
    let mut names = BTreeMap::new();
    let mut used = BTreeSet::new();
    for (name, p) in &sketch.profiles {
        let Resolve::Ok(shape) = resolve(p, ctx, &names)? else {
            return Ok(AnalyticEllipse::Fallback);
        };
        if names.insert(name.clone(), shape).is_some() {
            return Err(Error::model(format!("duplicate region {name}")));
        }
        profile_inputs(p, &mut used);
    }
    names.retain(|name, _| !used.contains(name.as_str()));
    if names.len() != 1 {
        return Ok(AnalyticEllipse::Fallback);
    }
    let shape = names.remove(&sketch.profile_name);
    if let Some(Joined(r, e)) = shape {
        return Ok(AnalyticEllipse::Exact(Section::RectUnion(r, e)));
    }
    if let Some(Notch(r, e)) = shape {
        return Ok(AnalyticEllipse::Exact(Section::NotchedRect(r, e)));
    }
    if let Some(Inset(e, d)) = shape {
        return Ok(AnalyticEllipse::Exact(Section::InsetEllipse(e, d)));
    }
    let Some(Band(outer, inner, clip)) = shape else {
        return Ok(AnalyticEllipse::Fallback);
    };
    Ok(AnalyticEllipse::Exact(Section::EllipticRegion {
        outer,
        inner,
        clip,
    }))
}
