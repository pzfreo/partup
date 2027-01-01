//! Open STEP surface-sheet import (`OPEN_SHELL` / `SHELL_BASED_SURFACE_MODEL`)
//! converted into a `springrep` sheet `Brep` for thickening (`import(..., thick: ...)`).

use super::StepResult;
use springrep::topo::Brep;

#[cfg(any(feature = "ap242", feature = "survey"))]
mod imp {
    use super::StepResult;
    use haecceity::geom::{Curve as HCurve, Frame as HFrame, Surface as HSurface};
    use springrep::{
        geom::{
            Circle, Cone, Curve, Cylinder, Ellipse, Line, NurbsCurve, NurbsSurface, Plane, Sphere,
            Surface, Torus,
        },
        math::{Frame, Point3, Vec3},
        sew::{Piece, Span},
        sheet::{flipped, from_faces_of, from_piece},
        tol,
        topo::Brep,
    };
    use std::f64::consts::TAU;

    fn pt(p: [f64; 3]) -> Point3 {
        Point3::new(p[0], p[1], p[2])
    }

    fn frame(hf: &HFrame) -> StepResult<Frame> {
        if !hf.direct() {
            return Err("left-handed frame in imported STEP surface is unsupported".into());
        }
        Ok(Frame::new(pt(hf.origin), pt(hf.z), pt(hf.x))?)
    }

    fn convert_surface(hs: &HSurface) -> StepResult<Surface> {
        match hs {
            HSurface::Plane { frame: hf } => Ok(Surface::Plane(Plane { frame: frame(hf)? })),
            HSurface::Cylinder { frame: hf, radius } => Ok(Surface::Cylinder(Cylinder {
                frame: frame(hf)?,
                radius: *radius,
            })),
            HSurface::Cone {
                frame: hf,
                radius,
                semi_angle,
            } => Ok(Surface::Cone(Cone {
                frame: frame(hf)?,
                radius: *radius,
                half_angle: *semi_angle,
            })),
            HSurface::Sphere { frame: hf, radius } => Ok(Surface::Sphere(Sphere {
                frame: frame(hf)?,
                radius: *radius,
            })),
            HSurface::Torus {
                frame: hf,
                major,
                minor,
            } => Ok(Surface::Torus(Torus {
                frame: frame(hf)?,
                major: *major,
                minor: *minor,
            })),
            HSurface::Freeform { surface: ns, .. } => {
                let nu = ns.control_points.len();
                let nv = ns.control_points.first().map_or(0, Vec::len);
                if nu == 0
                    || nv == 0
                    || ns.weights.len() != nu
                    || ns.control_points.iter().any(|row| row.len() != nv)
                {
                    return Err("malformed B-spline surface control net in imported STEP".into());
                }
                let mut ctrl = Vec::with_capacity(nu * nv);
                let mut weights = Vec::with_capacity(nu * nv);
                for (row, wrow) in ns.control_points.iter().zip(&ns.weights) {
                    if wrow.len() != nv {
                        return Err("malformed B-spline surface weights in imported STEP".into());
                    }
                    for (&p, &w) in row.iter().zip(wrow) {
                        ctrl.push(pt(p));
                        weights.push(w);
                    }
                }
                let s = NurbsSurface::new(
                    (ns.degree_u, ns.degree_v),
                    (ns.knots_u.clone(), ns.knots_v.clone()),
                    (nu, nv),
                    ctrl,
                    Some(weights),
                )?;
                Ok(Surface::Nurbs(Box::new(s)))
            }
            HSurface::Offset(_) => {
                Err("offset surface in imported STEP sheet is unsupported".into())
            }
            HSurface::Other { kind } => {
                Err(format!("unsupported surface {kind} in imported STEP sheet").into())
            }
            _ => Err("unsupported surface type in imported STEP sheet".into()),
        }
    }

    fn convert_span(edge: &haecceity::brep::Edge, forward: bool) -> StepResult<Option<Span>> {
        let p0 = pt(if forward { edge.start } else { edge.end });
        let p1 = pt(if forward { edge.end } else { edge.start });
        let along = forward == edge.same_sense;
        let closed = edge.is_closed();

        match &edge.curve {
            HCurve::Line { origin, dir } => {
                if p0.dist(p1) <= tol::LINEAR {
                    return Ok(None);
                }
                let orig = pt(*origin);
                let Some(d) = Vec3::new(dir[0], dir[1], dir[2]).unit() else {
                    return Err("degenerate line direction in imported STEP sheet".into());
                };
                let t0 = (p0 - orig).dot(d);
                let t1 = (p1 - orig).dot(d);
                if (t1 - t0).abs() <= tol::LINEAR {
                    return Ok(None);
                }
                Ok(Some(Span::new(
                    Curve::Line(Line {
                        origin: orig,
                        dir: d,
                    }),
                    t0,
                    t1,
                )))
            }
            HCurve::Circle { frame: hf, radius } => {
                let f = frame(hf)?;
                let ang = |p: Point3| {
                    let d = p - f.origin;
                    d.dot(f.y).atan2(d.dot(f.x))
                };
                let (t0, t1) = if closed {
                    let a0 = ang(p0);
                    if along {
                        (a0, a0 + TAU)
                    } else {
                        (a0, a0 - TAU)
                    }
                } else {
                    let a0 = ang(p0);
                    let a1 = ang(p1);
                    if along {
                        let mut dt = (a1 - a0).rem_euclid(TAU);
                        if dt <= 1e-12 {
                            dt = TAU;
                        }
                        (a0, a0 + dt)
                    } else {
                        let mut dt = (a0 - a1).rem_euclid(TAU);
                        if dt <= 1e-12 {
                            dt = TAU;
                        }
                        (a0, a0 - dt)
                    }
                };
                Ok(Some(Span::new(
                    Curve::Circle(Circle {
                        frame: f,
                        radius: *radius,
                    }),
                    t0,
                    t1,
                )))
            }
            HCurve::Ellipse {
                frame: hf,
                major,
                minor,
            } => {
                if *major <= 0.0 || *minor <= 0.0 {
                    return Err("degenerate ellipse in imported STEP sheet".into());
                }
                let f = frame(hf)?;
                let ang = |p: Point3| {
                    let d = p - f.origin;
                    (d.dot(f.y) / *minor).atan2(d.dot(f.x) / *major)
                };
                let (t0, t1) = if closed {
                    let a0 = ang(p0);
                    if along {
                        (a0, a0 + TAU)
                    } else {
                        (a0, a0 - TAU)
                    }
                } else {
                    let a0 = ang(p0);
                    let a1 = ang(p1);
                    if along {
                        let mut dt = (a1 - a0).rem_euclid(TAU);
                        if dt <= 1e-12 {
                            dt = TAU;
                        }
                        (a0, a0 + dt)
                    } else {
                        let mut dt = (a0 - a1).rem_euclid(TAU);
                        if dt <= 1e-12 {
                            dt = TAU;
                        }
                        (a0, a0 - dt)
                    }
                };
                Ok(Some(Span::new(
                    Curve::Ellipse(Ellipse {
                        frame: f,
                        major: *major,
                        minor: *minor,
                    }),
                    t0,
                    t1,
                )))
            }
            HCurve::Nurbs(nc) => {
                let ctrl: Vec<Point3> = nc.control_points().iter().copied().map(pt).collect();
                let sc = NurbsCurve::new(
                    nc.degree(),
                    nc.knots().to_vec(),
                    ctrl,
                    Some(nc.weights().to_vec()),
                )?;
                let (lo, hi) = sc.domain();
                let curve = Curve::Nurbs(Box::new(sc));
                let (t0, t1) = if closed {
                    if along { (lo, hi) } else { (hi, lo) }
                } else {
                    let snap = |p: Point3, prefer_hi: bool| {
                        let d_lo = curve.eval(lo).dist(p);
                        let d_hi = curve.eval(hi).dist(p);
                        if prefer_hi && d_hi <= tol::LINEAR {
                            hi
                        } else if d_lo <= tol::LINEAR {
                            lo
                        } else if d_hi <= tol::LINEAR {
                            hi
                        } else {
                            curve.project(p, lo, hi)
                        }
                    };
                    let a0 = snap(p0, !along);
                    let a1 = snap(p1, along);
                    if (a1 - a0).abs() <= 1e-12 {
                        return Ok(None);
                    }
                    if (a1 > a0) != along {
                        return Err(
                            "seam-crossing open NURBS edge in imported STEP sheet is unsupported"
                                .into(),
                        );
                    }
                    (a0, a1)
                };
                Ok(Some(Span::new(curve, t0, t1)))
            }
            _ => Err("unsupported edge curve type in imported STEP sheet".into()),
        }
    }

    pub(super) fn read_step_sheet(data: &[u8], feature: &str) -> StepResult<Brep> {
        let part = haecceity::step::read_step(data)
            .map_err(|e| format!("STEP surface import failed: {e}"))?;
        if !part.solids.is_empty() {
            return Err(
                "thickened STEP import requires an open surface sheet, not a closed solid".into(),
            );
        }
        if part.faces.is_empty() {
            return Err("STEP surface import contains no faces".into());
        }
        if !part.unresolved_faces().is_empty() || !part.unresolved_edges().is_empty() {
            return Err("STEP surface import contains unresolved faces or edges".into());
        }

        let mut singles: Vec<Brep> = Vec::with_capacity(part.faces.len());
        for (fi, face) in part.faces.iter().enumerate() {
            let surface = convert_surface(&face.surface)?;
            let outer_idx = part.outer_loop(fi);
            let mut order: Vec<usize> = Vec::with_capacity(face.loops.len());
            if let Some(oi) = outer_idx
                && oi < face.loops.len()
            {
                order.push(oi);
            }
            for li in 0..face.loops.len() {
                if Some(li) != outer_idx {
                    order.push(li);
                }
            }
            let mut loops = Vec::with_capacity(face.loops.len());
            for li in order {
                let lp = &face.loops[li];
                if lp.edges.is_empty() && lp.vertex.is_some() {
                    continue;
                }
                let mut spans = Vec::with_capacity(lp.edges.len());
                for &(ei, fwd) in &lp.edges {
                    let edge = part
                        .edges
                        .get(ei)
                        .ok_or("invalid edge index in imported STEP surface")?;
                    if let Some(span) = convert_span(edge, fwd)? {
                        spans.push(span);
                    }
                }
                if !spans.is_empty() {
                    loops.push(spans);
                }
            }
            if loops.is_empty() {
                return Err(format!("face {fi} of imported STEP surface has no trim loops").into());
            }
            let piece = Piece::bounded(surface, loops, &format!("{feature}_f{fi}"));
            let mut sheet = from_piece(&piece, feature)?;
            let Some(fid) = sheet.face_ids().next() else {
                return Err(format!("face {fi} of imported STEP surface produced no face").into());
            };
            if sheet.face(fid).reversed != face.reversed {
                sheet = flipped(&sheet)?;
            }
            singles.push(sheet);
        }

        if singles.len() == 1 {
            return Ok(singles.pop().unwrap());
        }
        let face_refs: Vec<(&Brep, springrep::topo::FaceId)> = singles
            .iter()
            .map(|b| (b, b.face_ids().next().unwrap()))
            .collect();
        let tol = part
            .file_uncertainty()
            .filter(|t| t.is_finite() && *t > tol::LINEAR && *t <= 1e-2);
        Ok(from_faces_of(&face_refs, tol)?)
    }
}

pub(super) fn read_step_sheet(data: &[u8], feature: &str) -> StepResult<Brep> {
    #[cfg(any(feature = "ap242", feature = "survey"))]
    {
        imp::read_step_sheet(data, feature)
    }
    #[cfg(not(any(feature = "ap242", feature = "survey")))]
    {
        if let Ok(raw) = springrep::step::read_with(
            data,
            feature,
            &springrep::step::ReadOptions::default().preserve(true),
        ) && raw.brep.solid_ids().next().is_some()
        {
            return Err(
                "thickened STEP import requires an open surface sheet, not a closed solid".into(),
            );
        }
        Err("thickened STEP surface import requires the ap242 or survey feature".into())
    }
}
