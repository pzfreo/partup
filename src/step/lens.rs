//! Convex spline pocket. Parallel contours expand the opening and circular
//! arcs sweep the exterior normal cone at each sharp vertex.
use super::*;
use springrep::{
    geom::{Curve, NurbsCurve, NurbsSurface},
    sew::{Piece, Span, sew},
    tol::LINEAR,
    topo::EdgeId,
};
use std::f64::consts::FRAC_1_SQRT_2;

struct Rail {
    knots: Vec<f64>,
    foot: Vec<Vec3>,
    lip: Vec<Vec3>,
    normals: [Vec3; 2],
}
struct ConvexCubic {
    h: f64,
    p: Vec3,
    v: Vec3,
    e: Vec3,
    jerk: Vec3,
    end: Vec3,
    normals: [Vec3; 2],
}

fn convex_cubic(c: &Curve) -> Option<ConvexCubic> {
    let (a, b) = c.domain();
    let h = b - a;
    if !h.is_finite() || h <= 0. {
        return None;
    }
    let (p, v, e) = c.d2(a);
    let (end, w, d) = c.d2(b);
    let jerk = (d - e) / h;
    let position = |t: f64| p + v * t + e * (t * t / 2.) + jerk * (t * t * t / 6.);
    let mut cuts = vec![a];
    cuts.extend(c.breakpoints(a, b));
    cuts.push(b);
    for pair in cuts.windows(2) {
        for k in 0..=4 {
            let t = pair[0] + (pair[1] - pair[0]) * k as f64 / 4.;
            if position(t - a).dist(c.eval(t)) > LINEAR {
                return None;
            }
        }
    }
    // The three Bernstein coefficients of cross(C',C'') certify convexity.
    if [
        v.cross(e),
        v.cross(e) + v.cross(jerk) * (h / 2.),
        w.cross(d),
    ]
    .iter()
    .any(|n| n.z <= 0.)
    {
        return None;
    }
    Some(ConvexCubic {
        h,
        p,
        v,
        e,
        jerk,
        end,
        normals: [
            v.cross(Vec3::Z).unit_or_zero(),
            w.cross(Vec3::Z).unit_or_zero(),
        ],
    })
}

fn rail(c: &ConvexCubic, r: f64) -> StepResult<Rail> {
    let ConvexCubic {
        h,
        p,
        v,
        e,
        jerk,
        normals,
        ..
    } = *c;
    let position = |t: f64| p + v * t + e * (t * t / 2.) + jerk * (t * t * t / 6.);
    let jet = |t: f64, offset: f64| {
        let u = v + e * t + jerk * (t * t / 2.);
        let acc = e + jerk * t;
        let speed = u.norm();
        let k = u.dot(acc) / speed.powi(2);
        let n = u.cross(Vec3::Z) / speed;
        let dn = acc.cross(Vec3::Z) / speed - n * k;
        let ddn = jerk.cross(Vec3::Z) / speed
            - dn * (2. * k)
            - n * ((acc.dot(acc) + u.dot(jerk)) / speed.powi(2) - k * k);
        (
            position(t) + n * offset,
            u + dn * offset,
            acc + ddn * offset,
        )
    };
    // Quintic Hermite parallels preserve the endpoint positions and tangents.
    for count in [8, 16, 32, 64] {
        let dt = h / count as f64;
        let mut knots = vec![0.; 6];
        for i in 1..count {
            knots.extend([i as f64 * dt; 5])
        }
        knots.extend([h; 6]);
        let poles = |off| {
            let mut pts = vec![jet(0., off).0];
            for i in 0..count {
                let (x, u, e) = jet(i as f64 * dt, off);
                let (y, v, d) = jet((i + 1) as f64 * dt, off);
                pts.extend([
                    x + u * (dt / 5.),
                    x + u * (0.4 * dt) + e * (dt * dt / 20.),
                    y - v * (0.4 * dt) + d * (dt * dt / 20.),
                    y - v * (dt / 5.),
                    y,
                ]);
            }
            pts
        };
        let lip = poles(r);
        let curve = NurbsCurve::new(5, knots.clone(), lip.clone(), None)?;
        if (0..count * 8).all(|i| {
            let t = i as f64 * dt / 8.;
            curve.eval(t).dist(jet(t, r).0) < LINEAR / 10.
        }) {
            return Ok(Rail {
                knots,
                foot: poles(0.),
                lip,
                normals,
            });
        }
    }
    Err("offset error".into())
}
fn patch(
    degree: usize,
    knots: Vec<f64>,
    rows: impl Iterator<Item = (Vec3, Vec3, f64)>,
    r: f64,
    name: &str,
) -> StepResult<Piece> {
    let mut net = vec![];
    let mut weights = vec![];
    for (p, q, w) in rows {
        net.extend([p - Vec3::Z * r, p, q]);
        weights.extend([w, w * FRAC_1_SQRT_2, w]);
    }
    Ok(Piece::whole(
        NurbsSurface::new(
            (degree, 2),
            (knots, vec![0., 0., 0., 1., 1., 1.]),
            (net.len() / 3, 3),
            net,
            Some(weights),
        )?,
        name,
    )?)
}
fn reverse(s: &Span) -> Span {
    Span::new(s.curve.clone(), s.t1, s.t0)
}
pub(super) fn finish(m: &Model, b: &Brep, ids: &[EdgeId], r: f64, name: &str) -> Fallback {
    let [Operation::Sweep(f), Operation::EdgeFinish { .. }] = m.following.as_slice() else {
        return Fallback::NotApplicable;
    };
    let top = m.first.base + m.first.height;
    let [left, right] = ids else {
        return Fallback::NotApplicable;
    };
    if m.first.plane != crate::ir::Plane::Xy
        || f.plane != m.first.plane
        || m.first.motion != Motion::Linear
        || f.motion != Motion::Linear
        || m.hole.is_some()
        || !(matches!(m.first.section, Section::Rectangle { bore: None, .. })
            || matches!(&m.first.section,Section::Contours(i) if i.len()==1 && i[0].len()==1 && i[0][0].len()==4 && i[0][0].iter().all(|e|matches!(e,crate::ir::Edge::Line(a,b) if a[0]==b[0]||a[1]==b[1]))))
        || !matches!(&f.section,Section::SplinePath(x) if x.len()==2)
        || f.op != Boolean::Cut
        || f.base <= m.first.base
        || f.base + f.height < top
        || b.face_ids().count() != 9
    {
        return Fallback::NotApplicable;
    }
    let extract_cubic = |id| -> Option<ConvexCubic> {
        let Some(c @ Curve::BSpline(s)) = &b.edge(id).curve else {
            return None;
        };
        if s.degree() != 3
            || s.control_points()
                .iter()
                .any(|p| (p.z - top).abs() > LINEAR)
        {
            return None;
        }
        convex_cubic(c)
    };
    let (Some(c0), Some(c1)) = (extract_cubic(*left), extract_cubic(*right)) else {
        return Fallback::NotApplicable;
    };
    let cubics = [c0, c1];
    for i in 0..2 {
        let other = &cubics[1 - i];
        if other.p.dist(cubics[i].end) > LINEAR
            || cubics[i].normals[1].cross(other.normals[0]).z <= 0.
        {
            return Fallback::NotApplicable;
        }
    }

    let build = || -> StepResult<Brep> {
        if f.base + r >= top {
            return Err("fillet radius exceeds blind pocket depth".into());
        }
        let rails = [rail(&cubics[0], r)?, rail(&cubics[1], r)?];
        let mut pieces = vec![];
        let mut floor = vec![];
        let mut opening = vec![];
        let bb = measure::bbox(b);
        for (i, s) in rails.iter().enumerate() {
            let other = &rails[1 - i];
            let p = other.foot[0];
            let (u, v) = (s.normals[1], other.normals[0]);
            if s.foot.iter().any(|p| {
                p.x - r <= bb.min.x
                    || p.y - r <= bb.min.y
                    || p.x + r >= bb.max.x
                    || p.y + r >= bb.max.y
            }) {
                return Err("fillet exceeds pocket clearance".into());
            }
            let net = s
                .foot
                .iter()
                .flat_map(|&p| [Vec3::new(p.x, p.y, f.base), p - Vec3::Z * r])
                .collect();
            let wall = Piece::whole(
                NurbsSurface::new(
                    (5, 1),
                    (s.knots.clone(), vec![0., 0., 1., 1.]),
                    (s.foot.len(), 2),
                    net,
                    None,
                )?,
                "wall",
            )?;
            floor.push(wall.loops()[0][0].clone());
            pieces.push(wall);
            let round = patch(
                5,
                s.knots.clone(),
                s.foot.iter().zip(&s.lip).map(|(&p, &q)| (p, q, 1.)),
                r,
                "round",
            )?;
            opening.push(reverse(&round.loops()[0][2]));
            pieces.push(round);
            let weight = ((1. + u.dot(v)) * 0.5).sqrt();
            let arc = [
                (p, p + u * r, 1.),
                (p, p + (u + v) * (r / (2. * weight * weight)), weight),
                (p, p + v * r, 1.),
            ];
            let corner = patch(2, vec![0., 0., 0., 1., 1., 1.], arc.into_iter(), r, "round")?;
            opening.push(reverse(&corner.loops()[0][1]));
            pieces.push(Piece::bounded(
                Surface::Torus(springrep::geom::Torus {
                    frame: Frame::new(p - Vec3::Z * r, Vec3::Z, u)?,
                    major: r,
                    minor: r,
                }),
                corner.loops().to_vec(),
                "round",
            ));
        }
        pieces.push(Piece::planar(vec![floor], "floor")?);
        let mut labels = BTreeMap::new();
        for id in b.face_ids() {
            let face = b.face(id);
            if !face.names.iter().any(|n| n.feature == m.first.feature) {
                continue;
            }
            let key = format!("{id:?}");
            labels.insert(key.clone(), face.names.clone());
            let mut loops = vec![];
            for &lp in &face.loops {
                let cs = &b.lp(lp).coedges;
                if cs.iter().all(|&c| ids.contains(&b.coedge(c).edge)) {
                    loops.push(opening.iter().rev().map(reverse).collect());
                } else {
                    loops.push(
                        cs.iter()
                            .map(|&c| {
                                Span::line(
                                    b.vertex(b.coedge_start(c)).point,
                                    b.vertex(b.coedge_end(c)).point,
                                )
                            })
                            .collect::<Result<_, _>>()?,
                    )
                }
            }
            pieces.push(Piece::planar(loops, &key)?);
        }
        let mut out = sew(&pieces, LINEAR, name)?;
        out.rename_faces(|n| {
            labels.get(&n.face).cloned().unwrap_or_else(|| {
                let mut k = n.clone();
                if k.face != "round" {
                    k.feature = f.feature.clone();
                    k.face = if k.face == "floor" {
                        "start".into()
                    } else {
                        "side".into()
                    }
                }
                BTreeSet::from([k])
            })
        });
        if out.solid_ids().count() != 1 || !springrep::check::check(&out).is_empty() {
            return Err("invalid pocket".into());
        }
        Ok(out)
    };
    Fallback::from_result(build())
}
