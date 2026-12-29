//! Remove an artificial seam between two C2 cubic trims of a vertical prism.
use super::*;
use springrep::{
    geom::{Curve, NurbsCurve},
    profile::Segment,
    tol::LINEAR,
    topo::CoedgeId,
};
fn flat(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, 0.)
}
fn uv(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.y)
}
type Cubic = [Vec3; 4];
fn wall(b: &Brep, c: CoedgeId) -> StepResult<springrep::topo::FaceId> {
    Ok(b.coedge_face(b.partner(c).ok_or("unpaired edge")?))
}
fn cubic(b: &Brep, c: CoedgeId) -> StepResult<Cubic> {
    let Surface::Nurbs(s) = &b.face(wall(b, c)?).surface else {
        return Err("not ruled".into());
    };
    if s.degrees() != (3, 1) || s.weights().is_some() {
        return Err("not cubic".into());
    }
    let mut poles = vec![];
    for pair in s.control_points().as_chunks::<2>().0 {
        if flat(pair[0]).dist(flat(pair[1])) > LINEAR {
            return Err("not vertical".into());
        }
        poles.push(flat(pair[0]));
    }
    let curve = Curve::Nurbs(Box::new(NurbsCurve::new(
        3,
        s.knots().0.to_vec(),
        poles,
        None,
    )?));
    let (l, h) = curve.domain();
    let project = |v| curve.project(flat(b.vertex(v).point), l, h);
    let a = project(b.coedge_start(c));
    let z = project(b.coedge_end(c));
    let (p, u) = curve.d1(a);
    let (q, v) = curve.d1(z);
    if a == z
        || p.dist(flat(b.vertex(b.coedge_start(c)).point)) > LINEAR
        || q.dist(flat(b.vertex(b.coedge_end(c)).point)) > LINEAR
    {
        return Err("invalid projected interval".into());
    }
    let dt = (z - a) / 3.;
    let controls = [p, p + u * dt, q - v * dt, q];
    // On each polynomial interval equality at four stations determines the cubic.
    let mut cuts = vec![a.min(z)];
    cuts.extend(curve.breakpoints(a.min(z), a.max(z)));
    cuts.push(a.max(z));
    for pair in cuts.windows(2) {
        for i in 0..=4 {
            let t = pair[0] + (pair[1] - pair[0]) * i as f64 / 4.;
            if bezier(controls, (t - a) / (z - a)).dist(curve.eval(t)) > LINEAR {
                return Err("multiple cubic spans".into());
            }
        }
    }
    Ok(controls)
}
fn bezier([a, b, c, d]: Cubic, t: f64) -> Vec3 {
    let s = 1. - t;
    a * s.powi(3) + b * (3. * s * s * t) + c * (3. * s * t * t) + d * t.powi(3)
}
fn merge(a: Cubic, b: Cubic) -> StepResult<NurbsCurve> {
    let u = (a[3] - a[2]).norm();
    let v = (b[1] - b[0]).norm();
    if u <= LINEAR || v <= LINEAR {
        return Err("singular join".into());
    }
    let t = u / (u + v);
    // Invert knot insertion at the join, retaining just one simple knot.
    let mid = if t > 0.5 {
        (a[2] - a[1] * (1. - t)) / t
    } else {
        (b[1] - b[2] * t) / (1. - t)
    };
    let curve = NurbsCurve::new(
        3,
        vec![0., 0., 0., 0., t, 1., 1., 1., 1.],
        vec![a[0], a[1], mid, b[2], b[3]],
        None,
    )?;
    // Reinsert the knot twice. Compare all changed Bezier poles, bounding
    // the error over both entire spans by the convex hull property.
    let mix = |l: Vec3, h: Vec3| l * (1. - t) + h * t;
    let left = mix(a[1], mid);
    let right = mix(mid, b[2]);
    let join = mix(left, right);
    if left.dist(a[2]) > LINEAR
        || right.dist(b[1]) > LINEAR
        || join.dist(a[3]) > LINEAR
        || join.dist(b[0]) > LINEAR
    {
        return Err("not a C2 join".into());
    }
    Ok(curve)
}
pub(super) fn finish(
    b: &Brep,
    edges: &[crate::ir::EdgeSet<[f64; 3]>],
    r: f64,
    name: &str,
    fillet: bool,
) -> Fallback {
    let [crate::ir::EdgeSet::Near(w)] = edges else {
        return Fallback::NotApplicable;
    };
    let bb = measure::bbox(b);
    let mut caps = vec![];
    for id in b.face_ids() {
        let f = b.face(id);
        if f.loops.len() != 1 {
            return Fallback::NotApplicable;
        }
        match &f.surface {
            Surface::Plane(p) if flat(p.frame.z).norm() <= springrep::tol::ANGULAR => {
                caps.push((p.frame.origin.z, id))
            }
            Surface::Plane(p) if p.frame.z.z.abs() < 1e-12 => (),
            Surface::Nurbs(_) => (),
            _ => return Fallback::NotApplicable,
        }
    }
    caps.sort_by(|a, b| a.0.total_cmp(&b.0));
    let &[(lo, bottom), (hi, top)] = caps.as_slice() else {
        return Fallback::NotApplicable;
    };
    let mut cs = b.lp(b.face(top).loops[0]).coedges.clone();
    if b.solid_ids().count() != 1
        || b.lp(b.face(bottom).loops[0]).coedges.len() != cs.len()
        || b.face_ids().count() != cs.len() + 2
        || (bb.max.z - hi).abs() > LINEAR
        || (bb.min.z - lo).abs() > LINEAR
    {
        return Fallback::NotApplicable;
    }
    let line = |c| matches!(b.edge(b.coedge(c).edge).curve, Some(Curve::Line(_)));
    let Some(i) = cs.iter().position(|&c| line(c)) else {
        return Fallback::NotApplicable;
    };
    cs.rotate_left(i);
    let mut segments = vec![];
    let mut labels = BTreeMap::new();
    let mut i = 0;
    let mut merged = false;
    while i < cs.len() {
        let c = cs[i];
        let key = format!("wall{i}");
        let Ok(wall_id) = wall(b, c) else {
            return Fallback::NotApplicable;
        };
        let mut roles = b.face(wall_id).names.clone();
        if line(c) {
            if !matches!(b.face(wall_id).surface, Surface::Plane(_)) {
                return Fallback::NotApplicable;
            }
            let a = b.vertex(b.coedge_start(c)).point;
            let d = b.vertex(b.coedge_end(c)).point;
            segments.push(NamedSegment::line(uv(a), uv(d), &key));
        } else {
            if merged || i + 1 == cs.len() {
                return Fallback::NotApplicable;
            }
            let next = cs[i + 1];
            let (Ok(ca), Ok(cb), Ok(next_wall)) = (cubic(b, c), cubic(b, next), wall(b, next))
            else {
                return Fallback::NotApplicable;
            };
            let Ok(curve) = merge(ca, cb) else {
                return Fallback::NotApplicable;
            };
            roles.extend(b.face(next_wall).names.clone());
            segments.push(NamedSegment::new(
                Segment::Nurbs {
                    curve,
                    reversed: false,
                },
                &key,
            ));
            merged = true;
            i += 1;
        }
        labels.insert(key, roles);
        i += 1;
    }
    if !merged {
        return Fallback::NotApplicable;
    }
    let build = || -> StepResult<Brep> {
        let frame = Frame::new(Vec3::Z * lo, Vec3::Z, Vec3::X)?;
        let mut stock = extrude(
            &Profile::outline(segments).normalized()?,
            &frame,
            hi - lo,
            "prism",
        )?;
        labels.insert("start".into(), b.face(bottom).names.clone());
        labels.insert("end".into(), b.face(top).names.clone());
        stock.rename_faces(|f| labels.get(&f.face).cloned().unwrap_or_default());
        let (id, _) = select::edge_with_continuation(
            &stock,
            name,
            *w,
            Some(select::NEAR_EDGE_CONTINUATION_MAX_OVERRUN_MM),
        )?;
        Ok(if fillet {
            springrep::blend::fillet_edges(&stock, &[id], r, name)?
        } else {
            springrep::blend::chamfer_edges(&stock, &[id], r, name)?
        })
    };
    match build() {
        Ok(out) => Fallback::applied(out),
        Err(_) => Fallback::NotApplicable,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    // Two exact cubic Beziers representing y=5-x²/10. Split the wall
    // at x=0 and place the left plane arbitrarily close to the split.
    fn split(left: f64) -> Brep {
        let p = |x: f64| Vec3::new(x, 5. - x * x / 10., 0.);
        let v = |x: f64| Vec3::new(1., -x / 5., 0.);
        let arc = |a: f64, b: f64, key: &str| {
            let h = (b - a) / 3.;
            let curve = NurbsCurve::new(
                3,
                vec![0., 0., 0., 0., 1., 1., 1., 1.],
                vec![p(a), p(a) + v(a) * h, p(b) - v(b) * h, p(b)],
                None,
            )
            .unwrap();
            NamedSegment::new(
                Segment::Nurbs {
                    curve,
                    reversed: false,
                },
                key,
            )
        };
        let low = Vec2::new(left, 0.);
        let right = Vec2::new(3., 0.);
        let outline = Profile::outline(vec![
            NamedSegment::line(low, right, "bottom"),
            NamedSegment::line(right, uv(p(3.)), "right"),
            arc(3., 0., "east"),
            arc(0., left, "west"),
            NamedSegment::line(uv(p(left)), low, "left"),
        ]);
        let sections = [0., 2.].map(|z| {
            springrep::loft::Section::new(
                outline.clone(),
                Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).unwrap(),
            )
        });
        springrep::loft::loft(&sections, true, "blank").unwrap()
    }
    fn finished(left: f64, w: [f64; 3], fillet: bool) -> Brep {
        let b = split(left);
        let Fallback::Applied(out) = finish(&b, &[crate::ir::EdgeSet::Near(w)], 0.2, "rim", fillet)
        else {
            panic!("expected prism::finish to apply");
        };
        let data = step::write(&out, "curve").unwrap();
        let read = step::read_part(data.as_bytes(), "verify").unwrap();
        assert_eq!(read.solid_ids().count(), 1);
        assert!(springrep::check::check(&read).is_empty());
        read
    }
    fn edge(b: &Brep, p: Vec3) {
        assert!(
            b.edge_ids().any(|id| {
                let e = b.edge(id);
                e.curve
                    .as_ref()
                    .is_some_and(|c| c.eval(c.project(p, e.range.0, e.range.1)).dist(p) < LINEAR)
            }),
            "missing contact {p:?}"
        );
    }
    #[test]
    fn chamfer_continues_through_join() {
        let b = finished(-2., [1., 4.9, 2.], false);
        for x in [-1., 0., 1.] {
            let p = Vec3::new(x, 5. - x * x / 10., 2.);
            edge(&b, p - Vec3::Z * 0.2);
            edge(&b, p - Vec3::new(x / 5., 1., 0.).unit().unwrap() * 0.2);
        }
    }
    #[test]
    fn upright_chamfer_crosses_smooth_join() {
        let x = -0.02;
        let y = 5. - x * x / 10.;
        let b = finished(x, [x, y, 1.], false);
        // Solve the chord setback on y = 5 - u²/10. The contact lies
        // beyond the split at u=0 even though the selected corner does not.
        let (mut lo, mut hi) = (0., 0.2);
        for _ in 0..60 {
            let u = (lo + hi) / 2.;
            if (u - x).hypot(5. - u * u / 10. - y) > 0.2 {
                hi = u;
            } else {
                lo = u;
            }
        }
        for z in [0., 0.5, 1., 1.5, 2.] {
            edge(&b, Vec3::new(x, y - 0.2, z));
            edge(&b, Vec3::new(lo, 5. - lo * lo / 10., z));
        }
    }
    #[test]
    fn fillet_contact_beyond_join() {
        let b = finished(-0.02, [-0.02, 4.99996, 1.], true);
        // The centre is 0.2 from x=-0.02, and the normal at t is (t/5,1).
        let mut t = 0.18;
        for _ in 0..12 {
            t = 0.18 + 0.2 * t / 5f64.hypot(t)
        }
        for z in [0.1, 1., 1.9] {
            let p = Vec3::new(t, 5. - t * t / 10., z);
            let centre = p - Vec3::new(t / 5., 1., 0.).unit().unwrap() * 0.2;
            edge(&b, p);
            edge(&b, centre - Vec3::X * 0.2);
            let mid = centre + Vec3::new(-1., 1., 0.).unit().unwrap() * 0.2;
            assert!(measure::face_at(&b, mid).unwrap().1 < LINEAR);
        }
    }
}
