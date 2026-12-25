//! Remove a ruling between two halves of the same parabolic loft.
//! The planar sides clip the loft at constant widths. Rebuild the cut
//! only when the control nets prove the same polynomial on both sides.
use super::*;
use springrep::{
    geom::{BSpline, NurbsSurface},
    profile::Segment,
    tol::{ANGULAR, LINEAR},
};

fn span(s: &NurbsSurface, ends: [Vec3; 2], axis: Vec3, width: f64) -> Result6<[Vec3; 2]> {
    if s.degrees() != (3, 1) || s.weights().is_some() || s.knots().1.len() != 4 {
        return Err("not a ruled cubic".into());
    }
    let ((u0, _), (v0, v1)) = s.domain();
    let z0 = s.eval(u0, v0).z;
    let z1 = s.eval(u0, v1).z;
    if (z1 - z0).abs() <= LINEAR
        || s.control_points()
            .as_chunks::<2>()
            .0
            .iter()
            .any(|c| (c[0].z - z0).abs() > LINEAR || (c[1].z - z1).abs() > LINEAR)
    {
        return Err("inclined section".into());
    }
    for knots in s.knots().0.windows(2) {
        if knots[0] >= knots[1] {
            continue;
        }
        for (a, b) in [(knots[0], knots[1]), (knots[1], knots[0])] {
            // The surface can be extended beyond the trim. For an affine
            // horizontal coordinate the ruling through the join is obtained
            // by linear interpolation. Verify it at both caps below.
            let v = v0 + (v1 - v0) * (ends[0].z - z0) / (z1 - z0);
            let start = s.eval(a, v);
            let dx = (s.eval(b, v) - start).dot(axis);
            if dx <= LINEAR {
                continue;
            }
            let fraction = (ends[0] - start).dot(axis) / dx;
            let a = a + (b - a) * fraction.clamp(0., 1.);
            let mut out = [Vec3::ZERO; 2];
            let mut valid = true;
            for (j, p) in ends.into_iter().enumerate() {
                let v = v0 + (v1 - v0) * (p.z - z0) / (z1 - z0);
                let (q, d, _) = s.d1(a, v);
                let (e, f, _) = s.d1(b, v);
                let delta = e - p;
                let x = axis * axis.dot(delta);
                let y = delta - x;
                // Bernstein poles for p + x*t + y*t², elevated to degree three.
                // Since v is linear the two end checks bound the complete patch.
                let h = (b - a) / 3.;
                valid &= q.dist(p) <= LINEAR
                    && axis.dot(delta) >= width - LINEAR
                    && (q + d * h).dist(p + x / 3.) <= LINEAR
                    && (e - f * h).dist(p + (x * 2. + y) / 3.) <= LINEAR;
                out[j] = delta;
            }
            if valid {
                return Ok(out);
            }
        }
    }
    Err("no single parabolic span covering the trim".into())
}

fn stock(b: &Brep) -> Result6<Brep> {
    if b.face_ids().count() != 7 || b.solid_ids().count() != 1 {
        return Err("expected one split wall".into());
    }
    let mut caps = vec![];
    let mut planes = vec![];
    let mut walls = vec![];
    for id in b.face_ids() {
        let face = b.face(id);
        if face.loops.len() != 1 {
            return Err("perforated".into());
        }
        let cs = &b.lp(face.loops[0]).coedges;
        match &face.surface {
            Surface::Plane(p) if flat_normal(p.frame.z) && cs.len() == 5 => {
                caps.push((p.frame.origin.z, id))
            }
            Surface::Plane(p) if p.frame.z.z.abs() <= ANGULAR && cs.len() == 4 => planes.push((
                if face.reversed { -p.frame.z } else { p.frame.z },
                p.frame.origin,
                id,
            )),
            Surface::Nurbs(s) if cs.len() == 4 => walls.push((s, id)),
            _ => return Err("not a trimmed channel".into()),
        }
    }
    caps.sort_by(|a, b| a.0.total_cmp(&b.0));
    let &[(lo, bottom), (hi, top)] = caps.as_slice() else {
        return Err("expected two caps".into());
    };
    let &[(a, ia), (d, id)] = walls.as_slice() else {
        return Err("expected two ruled walls".into());
    };
    let &[(u, pu, _), (v, pv, _), (n, pn, _)] = planes.as_slice() else {
        return Err("expected three planes".into());
    };
    let (back, base) = if (u + v).norm() <= ANGULAR {
        (n, pn)
    } else if (v + n).norm() <= ANGULAR {
        (u, pu)
    } else if (n + u).norm() <= ANGULAR {
        (v, pv)
    } else {
        return Err("no parallel sides".into());
    };
    let y = -back;
    let x = y.cross(Vec3::Z);
    let mut ends = [Vec3::ZERO; 2];
    for (j, cap) in [bottom, top].into_iter().enumerate() {
        let cs = &b.lp(b.face(cap).loops[0]).coedges;
        let mut joins = vec![];
        for i in 0..cs.len() {
            let pair = [cs[i], cs[(i + 1) % cs.len()]];
            let mut sides = vec![];
            for c in pair {
                sides.push(b.coedge_face(b.partner(c).ok_or("open edge")?));
            }
            if sides.contains(&ia) && sides.contains(&id) {
                joins.push(b.vertex(b.coedge_end(cs[i])).point);
            }
        }
        let [p] = joins.as_slice() else {
            return Err("missing join".into());
        };
        ends[j] = *p;
    }
    let height = hi - lo;
    let depth = (ends[0] - base).dot(y);
    let w = planes
        .iter()
        .filter(|(normal, _, _)| normal.dot(x).abs() > 0.5)
        .map(|(_, origin, _)| (*origin - ends[0]).dot(x).abs())
        .fold(0., f64::max);
    if height <= LINEAR
        || depth <= LINEAR
        || w <= LINEAR
        || (ends[1] - ends[0]).dot(x).abs() > LINEAR
        || ![x, -x].iter().all(|dir| {
            planes.iter().any(|(normal, p, _)| {
                (*normal - *dir).norm() <= ANGULAR && ((*p - ends[0]).dot(*dir) - w).abs() <= LINEAR
            })
        })
    {
        return Err("not a centred cut".into());
    }
    let (right, left) = span(a, ends, x, w)
        .and_then(|r| Ok((r, span(d, ends, -x, w)?)))
        .or_else(|_: Box<dyn std::error::Error>| -> Result6<_> {
            Ok((span(d, ends, x, w)?, span(a, ends, -x, w)?))
        })?;
    let k = left[0].dot(-x) / right[0].dot(x);
    for j in 0..2 {
        let r = right[j];
        if left[j].dist(-x * (r.dot(x) * k) + y * (r.dot(y) * k * k)) > LINEAR {
            return Err("different parabolas".into());
        }
    }
    let origin = ends[0] - y * depth;
    let frame = |z| Frame::new(origin + Vec3::Z * z, Vec3::Z, x);
    let mut levels = vec![];
    let mut far = depth;
    for t in [-0.05, 1.05] {
        let p = ends[0] + (ends[1] - ends[0]) * t;
        let e = right[0] + (right[1] - right[0]) * t;
        let h = (p - base).dot(y);
        let width = 1.25 * w * e.dot(x) / right[0].dot(x).min(right[1].dot(x));
        let rise = e.dot(y) * (width / e.dot(x)).powi(2);
        if width <= w || h.min(h + rise) <= LINEAR {
            return Err("invalid tool extent".into());
        }
        far = far.max(h.max(h + rise) + height);
        let points = [
            Vec3::new(-width, h + rise, 0.),
            Vec3::new(0., h, 0.),
            Vec3::new(width, h + rise, 0.),
        ];
        let mut segments = vec![NamedSegment::new(
            Segment::Spline {
                curve: BSpline::interpolate_bessel(&points)?,
                reversed: false,
            },
            "wall",
        )];
        let corners = [
            Vec2::new(width, h + rise),
            Vec2::new(width, far + height),
            Vec2::new(-width, far + height),
            Vec2::new(-width, h + rise),
        ];
        for pair in corners.windows(2) {
            segments.push(NamedSegment::line(pair[0], pair[1], "outside"));
        }
        levels.push(springrep::loft::Section::new(
            Profile::outline(segments).normalized()?,
            frame(height * t)?,
        ));
    }
    let block = extrude(
        &Profile::rect(Vec2::new(0., far / 2.), 2. * w, far),
        &frame(0.)?,
        height,
        "stock",
    )?;
    let tool = springrep::loft::loft(&levels, true, "trim")?;
    let mut out = difference(&block, &tool)?;
    if (measure::volume(b) - measure::volume(&out)).abs() > LINEAR
        || out.face_ids().count() != 6
        || out.solid_ids().count() != 1
        || !springrep::check::check(&out).is_empty()
    {
        return Err("invalid recovered loft".into());
    }
    for face in out.face_ids().collect::<Vec<_>>() {
        let labels = match &out.face(face).surface {
            Surface::Plane(p) if flat_normal(p.frame.z) => b
                .face(if (p.frame.origin.z - lo).abs() < LINEAR {
                    bottom
                } else {
                    top
                })
                .names
                .clone(),
            Surface::Plane(p) => b
                .face(
                    planes
                        .iter()
                        .find(|(normal, q, _)| {
                            normal.cross(p.frame.z).norm() <= ANGULAR
                                && (*q - p.frame.origin).dot(*normal).abs() <= LINEAR
                        })
                        .ok_or("unmatched plane")?
                        .2,
                )
                .names
                .clone(),
            Surface::Nurbs(_) => b.face(ia).names.union(&b.face(id).names).cloned().collect(),
            _ => return Err("unexpected face".into()),
        };
        out.set_face_names(face, labels);
    }
    Ok(out)
}
fn flat_normal(n: Vec3) -> bool {
    n.x.hypot(n.y) <= ANGULAR
}

pub(super) fn finish(b: &Brep, w: [f64; 3], r: f64, name: &str, fillet: bool) -> Result6<Brep> {
    let merged = stock(b)?;
    let id = select::edge(&merged, name, w)?;
    let uses = merged.edge_uses(id);
    let surface = |c| &merged.face(merged.coedge_face(c)).surface;
    if !uses
        .iter()
        .any(|&c| matches!(surface(c), Surface::Nurbs(_)))
        || !uses
            .iter()
            .any(|&c| matches!(surface(c), Surface::Plane(p) if flat_normal(p.frame.z)))
    {
        return Err("expected a cap rim".into());
    }
    Ok(if fillet {
        springrep::blend::fillet_edges(&merged, &[id], r, name)?
    } else {
        springrep::blend::chamfer_edges(&merged, &[id], r, name)?
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use springrep::geom::NurbsCurve;
    // y=8k+cx²/k, k=1-z/20. Cut the blank with two independent
    // cubic Bezier lofts. Each half ends at the common ruling.
    fn split(c: f64) -> Brep {
        let frame = |z| Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).unwrap();
        let mut body = extrude(
            &Profile::rect(Vec2::new(0., 6.), 6., 12.),
            &frame(0.),
            6.,
            "stock",
        )
        .unwrap();
        for (left, right, curvature) in [(-6., 0., 0.015), (0., 6., c)] {
            let levels = [-1., 7.].map(|z| {
                let k = 1. - z / 20.;
                let p = |x: f64| Vec3::new(x, 8. + curvature * x * x, 0.) * k;
                let t = |x: f64| Vec3::new(1., 2. * curvature * x, 0.) * (k * (right - left) / 3.);
                let poles = vec![p(left), p(left) + t(left), p(right) - t(right), p(right)];
                let curve =
                    NurbsCurve::new(3, vec![0., 0., 0., 0., 1., 1., 1., 1.], poles, None).unwrap();
                let mut segments = vec![NamedSegment::new(
                    Segment::Nurbs {
                        curve,
                        reversed: false,
                    },
                    "half",
                )];
                let points = [
                    p(right),
                    Vec3::new(right * k, 16., 0.),
                    Vec3::new(left * k, 16., 0.),
                    p(left),
                ];
                for ab in points.windows(2) {
                    segments.push(NamedSegment::line(
                        Vec2::new(ab[0].x, ab[0].y),
                        Vec2::new(ab[1].x, ab[1].y),
                        "side",
                    ));
                }
                springrep::loft::Section::new(
                    Profile::outline(segments).normalized().unwrap(),
                    frame(z),
                )
            });
            body =
                difference(&body, &springrep::loft::loft(&levels, true, "cut").unwrap()).unwrap();
        }
        body
    }
    #[test]
    fn paired_halves() {
        let body = split(0.015);
        let merged = stock(&body).unwrap();
        // Integrate 48 k + 18c/k over the six-mm height.
        let v = 48. * 0.85 * 6. - 18. * 0.015 * 20. * 0.7_f64.ln();
        for b in [&body, &merged] {
            assert!(
                (measure::volume(b) - v).abs() < 1e-7,
                "{}",
                measure::volume(b)
            );
        }
        for fillet in [false, true] {
            let b = finish(&body, [1.4, 5.642, 6.], 0.3, "rim", fillet).unwrap();
            assert_eq!(b.solid_ids().count(), 1);
            assert!(springrep::check::check(&b).is_empty());
            assert!(measure::volume(&b) < v);
        }
        // A common tangent alone is insufficient.
        assert!(stock(&split(0.016)).is_err());
    }
}
