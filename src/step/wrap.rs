//! Cylindrical (and legacy spherical) sketch wrapping onto existing B-rep faces (#327).
//!
//! For cylindrical targets, maps planar sketch loops `(u, v)` isometrically onto the
//! target cylinder `(theta = s / R, z)` and constructs exact watertight B-rep solids:
//! - Analytic `Surface::Cylinder` inner and outer caps at radii `rho_base` and `rho_top`,
//! - Exact analytic `Surface::Plane` walls for vertical meridian edges and horizontal
//!   circular-arc edges,
//! - Exact radial ruled `Surface::Nurbs` (degree `(3, 1)`) walls with clamped cubic
//!   `Curve::BSpline` cylindrical boundary curves for oblique lines and curved 2D edges.

use super::*;
use crate::ir::{FaceTarget, WrapTarget};
use springrep::{
    geom::{BSpline, Circle, Curve, Cylinder, NurbsSurface, Sphere, Surface},
    math::{Frame, Vec2, Vec3},
    profile::{Profile, Segment},
    sew::{Piece, Span},
    tol::{ANGULAR, LINEAR},
    topo::{Brep, FaceId, FaceName},
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Resolved single geometric cylinder backing one or more selected B-rep faces.
#[derive(Clone, Copy, Debug)]
struct TargetCylinder {
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    /// `true` for external shafts (outward solid normal `+r`), `false` for internal bores (`-r`).
    outward: bool,
}

/// Orthonormal coordinate mapping from sketch `(u, v)` to cylinder `(s, z, rho)`.
#[derive(Clone, Copy, Debug)]
struct CylinderMap {
    /// Point on the target cylinder axis.
    c0: Vec3,
    /// Unit cylinder axis vector.
    a_hat: Vec3,
    /// Cylinder radius `R > 0`.
    r_cyl: f64,
    /// Unit radial vector at `s = 0` (`+n_s` external, `-n_s` internal).
    r0: Vec3,
    /// Unit tangential vector at `s = 0` (`a_hat × n_s`), increasing with `s`.
    t0: Vec3,
    /// Cylinder right-handed rotation axis `r0 × t0` (`+a_hat` external, `-a_hat` internal).
    z_cyl: Vec3,
    /// Sketch plane origin `o_s` in world coordinates.
    o_s: Vec3,
    /// Sketch `+u` unit vector in world coordinates.
    e_u: Vec3,
    /// Sketch `+v` unit vector in world coordinates.
    e_v: Vec3,
}

impl CylinderMap {
    /// Map a 2D sketch point `(u, v)` to `(s, z)` on the unwrapped cylinder.
    ///
    /// Because `(t0, a_hat, n_s)` and `(e_u, e_v, n_s)` share the same normal `n_s`,
    /// this map is a right-handed 2D rigid isometry (`det = +1`) preserving areas and winding.
    fn uv_to_sz(&self, uv: Vec2) -> [f64; 2] {
        let p3 = self.o_s + self.e_u * uv.x + self.e_v * uv.y;
        let d = p3 - self.c0;
        [d.dot(self.t0), d.dot(self.a_hat)]
    }

    /// Radial unit vector at circumferential angle `theta = s / R`.
    fn r_hat(&self, theta: f64) -> Vec3 {
        let (st, ct) = theta.sin_cos();
        self.r0 * ct + self.t0 * st
    }

    /// 3D point on the cylinder of radius `rho` at `(s, z)`.
    fn point(&self, s: f64, z: f64, rho: f64) -> Vec3 {
        self.c0 + self.a_hat * z + self.r_hat(s / self.r_cyl) * rho
    }
}

/// A subdivided 2D segment in unwrapped `(s, z)` coordinates whose angular span
/// does not exceed `FRAC_PI_2`.
enum SzEdge {
    Line {
        a: [f64; 2],
        b: [f64; 2],
    },
    Curve {
        a: [f64; 2],
        b: [f64; 2],
        /// Sampled evaluator mapping `tau ∈ [0, 1]` to `(s, z)`.
        eval: Box<dyn Fn(f64) -> [f64; 2]>,
        /// Approximate angular span in radians for initial sample count selection.
        theta_span_est: f64,
    },
}

impl SzEdge {
    fn start(&self) -> [f64; 2] {
        match self {
            Self::Line { a, .. } | Self::Curve { a, .. } => *a,
        }
    }

    fn end(&self) -> [f64; 2] {
        match self {
            Self::Line { b, .. } | Self::Curve { b, .. } => *b,
        }
    }

    fn set_start(&mut self, p: [f64; 2]) {
        match self {
            Self::Line { a, .. } | Self::Curve { a, .. } => *a = p,
        }
    }

    fn set_end(&mut self, p: [f64; 2]) {
        match self {
            Self::Line { b, .. } | Self::Curve { b, .. } => *b = p,
        }
    }

    fn update_bounds(&self, s_min: &mut f64, s_max: &mut f64, z_min: &mut f64, z_max: &mut f64) {
        let mut include = |[s, z]: [f64; 2]| {
            *s_min = s_min.min(s);
            *s_max = s_max.max(s);
            *z_min = z_min.min(z);
            *z_max = z_max.max(z);
        };
        match self {
            Self::Line { a, b } => {
                include(*a);
                include(*b);
            }
            Self::Curve { a, b, eval, .. } => {
                include(*a);
                include(*b);
                for k in 1..16 {
                    include(eval(k as f64 / 16.0));
                }
            }
        }
    }
}

/// Entry point for `Motion::Wrap`. Dispatches to cylindrical or legacy spherical wrapping.
pub(super) fn build_wrapped(
    f: &SweepFeature,
    stock: &Brep,
    target: &WrapTarget,
    placement: Option<&crate::ir::Frame>,
    current_body: &str,
) -> StepResult<Brep> {
    let face_ids = resolve_wrap_faces(stock, &f.feature, target, current_body)?;

    // Check if the resolved face(s) are spherical (preserve legacy spherical wrap).
    let any_sphere = face_ids
        .iter()
        .any(|&fid| matches!(stock.face(fid).surface, Surface::Sphere(_)));
    let all_cylinders = face_ids
        .iter()
        .all(|&fid| matches!(stock.face(fid).surface, Surface::Cylinder(_)));

    if any_sphere && !all_cylinders {
        let is_legacy_sphere_call = f.op == Boolean::Add
            && placement.is_none()
            && matches!(
                target,
                WrapTarget::Named { role, .. } if matches!(role.as_str(), "sides" | "walls" | "wall")
            );
        if is_legacy_sphere_call {
            return wrapped_sphere(f, stock, &face_ids);
        }
        return Err(Error::model("spherical wrap only supports extrude on plane sketches").into());
    }

    let cyl = extract_target_cylinder(stock, &face_ids)?;
    build_cylindrical_wrap(f, cyl, placement)
}

fn resolve_wrap_faces(
    stock: &Brep,
    name: &str,
    target: &WrapTarget,
    current_body: &str,
) -> StepResult<Vec<FaceId>> {
    match target {
        WrapTarget::Near { feature, point } => select::resolve_face_set(
            stock,
            name,
            &FaceTarget::Near {
                feature: feature.clone(),
                point: *point,
            },
            current_body,
        ),
        WrapTarget::Labels { feature, labels } => {
            let ids: Vec<FaceId> =
                stock
                    .face_ids()
                    .filter(|&fid| {
                        stock.face(fid).names.iter().any(|n| {
                            n.feature == *feature && labels.iter().any(|lbl| lbl == &n.face)
                        })
                    })
                    .collect();
            if ids.is_empty() {
                return Err(format!("{name}: missing wrapped face on {feature}").into());
            }
            Ok(ids)
        }
        WrapTarget::Named { feature, role } => {
            let ids: Vec<FaceId> = stock
                .face_ids()
                .filter(|&fid| {
                    let face = stock.face(fid);
                    let orientation =
                        util::outward_plane_normal(face).and_then(|n| direction(array(n)));
                    face.names.iter().any(|n| {
                        if n.feature != *feature {
                            return false;
                        }
                        match role.as_str() {
                            "start" | "end" => n.face == *role,
                            "sides" | "walls" => !matches!(n.face.as_str(), "start" | "end"),
                            "wall" => {
                                !matches!(n.face.as_str(), "start" | "end")
                                    && matches!(
                                        face.surface,
                                        Surface::Cylinder(_) | Surface::Sphere(_)
                                    )
                            }
                            "top" => {
                                orientation == Some("top")
                                    || (orientation.is_none() && n.face == "end")
                            }
                            "bottom" => {
                                orientation == Some("bottom")
                                    || (orientation.is_none() && n.face == "start")
                            }
                            r => orientation == Some(r) || n.face == r,
                        }
                    })
                })
                .collect();
            if ids.is_empty() {
                return Err(format!("{name}: missing face {feature}.{role}").into());
            }
            Ok(ids)
        }
        _ => Err(format!("{name}: unsupported wrap target").into()),
    }
}

fn extract_target_cylinder(stock: &Brep, face_ids: &[FaceId]) -> StepResult<TargetCylinder> {
    let mut resolved: Option<TargetCylinder> = None;
    for &fid in face_ids {
        let face = stock.face(fid);
        let Surface::Cylinder(cyl) = &face.surface else {
            return Err(Error::model("wrap target must be a cylindrical face").into());
        };
        let axis = cyl
            .frame
            .z
            .unit()
            .ok_or_else(|| Error::model("degenerate target cylinder axis"))?;
        if !cyl.radius.is_finite() || cyl.radius <= 2.0 * LINEAR {
            return Err(Error::model("degenerate target cylinder radius").into());
        }
        let p0 = face.surface.eval(0.0, 0.0);
        let n0 = face.surface.normal(0.0, 0.0);
        let n_out = if face.reversed { -n0 } else { n0 };
        let radial = p0 - cyl.frame.origin;
        let radial = radial - axis * radial.dot(axis);
        let outward = n_out.dot(radial) > 0.0;
        let candidate = TargetCylinder {
            origin: cyl.frame.origin,
            axis,
            radius: cyl.radius,
            outward,
        };
        if let Some(prev) = resolved {
            let parallel = prev.axis.cross(candidate.axis).norm() <= ANGULAR;
            let delta = candidate.origin - prev.origin;
            let perp = delta - prev.axis * delta.dot(prev.axis);
            let collinear = perp.norm() <= 10.0 * LINEAR;
            let same_radius = (prev.radius - candidate.radius).abs() <= 10.0 * LINEAR;
            if !parallel || !collinear || !same_radius || prev.outward != candidate.outward {
                return Err(Error::model(
                    "wrap target matches multiple distinct cylindrical faces; select one with .near(...) or .wall(...)",
                )
                .into());
            }
        } else {
            resolved = Some(candidate);
        }
    }
    resolved.ok_or_else(|| Error::model("wrap target must be a cylindrical face").into())
}

fn build_cylindrical_wrap(
    f: &SweepFeature,
    cyl: TargetCylinder,
    placement: Option<&crate::ir::Frame>,
) -> StepResult<Brep> {
    let (o_s, e_u, e_v, raw_n_s) = if let Some(frame) = placement {
        let x = vector(frame.x)
            .unit()
            .ok_or("degenerate wrap frame x axis")?;
        let z = vector(frame.z)
            .unit()
            .ok_or("degenerate wrap frame z axis")?;
        let y = z
            .cross(x)
            .unit()
            .ok_or("degenerate wrap frame orientation")?;
        let o = vector(frame.origin) + z * f.base;
        (o, x, y, z)
    } else {
        (
            vector(f.plane.world([0.0, 0.0], f.base)),
            vector(f.plane.world([1.0, 0.0], 0.0)),
            vector(f.plane.world([0.0, 1.0], 0.0)),
            vector(f.plane.world([0.0, 0.0], 1.0)),
        )
    };

    if raw_n_s.dot(cyl.axis).abs() > 1e-6 {
        return Err(
            Error::model("wrap sketch plane must be parallel to the target cylinder axis").into(),
        );
    }
    let n_s = (raw_n_s - cyl.axis * raw_n_s.dot(cyl.axis))
        .unit()
        .ok_or_else(|| {
            Error::model("wrap sketch plane must be parallel to the target cylinder axis")
        })?;

    let s_out = if cyl.outward { 1.0 } else { -1.0 };
    let r0 = n_s * s_out;
    let t0 = cyl
        .axis
        .cross(n_s)
        .unit()
        .ok_or("degenerate wrap tangent direction")?;
    let z_cyl = r0
        .cross(t0)
        .unit()
        .ok_or("degenerate wrap cylinder frame")?;

    let map = CylinderMap {
        c0: cyl.origin,
        a_hat: cyl.axis,
        r_cyl: cyl.radius,
        r0,
        t0,
        z_cyl,
        o_s,
        e_u,
        e_v,
    };

    let h = f.height;
    let c_air = (h * 0.1).clamp(0.02, 0.2);
    let (rho_base, rho_top) = match (cyl.outward, f.op) {
        (true, Boolean::Add) => (cyl.radius, cyl.radius + h),
        (true, Boolean::Cut) => {
            if h >= cyl.radius - LINEAR {
                return Err(Error::model(
                    "wrap cut depth must be less than target cylinder radius",
                )
                .into());
            }
            (cyl.radius - h, cyl.radius + c_air)
        }
        (false, Boolean::Add) => {
            if h >= cyl.radius - LINEAR {
                return Err(Error::model(
                    "internal wrap extrude height must be less than target bore radius",
                )
                .into());
            }
            (cyl.radius, cyl.radius - h)
        }
        (false, Boolean::Cut) => {
            let air = c_air.min(cyl.radius * 0.5);
            (cyl.radius + h, cyl.radius - air)
        }
        _ => return Err("unsupported wrap operation".into()),
    };

    let profiles = profiles_for(&f.section)?;
    if profiles.is_empty() {
        return Err("empty wrap sketch".into());
    }

    // Convert each island to subdivided `(s, z)` loops and guard angular spans & overlap.
    let mut islands_sz = Vec::with_capacity(profiles.len());
    let mut island_boxes = Vec::with_capacity(profiles.len());
    for prof in &profiles {
        let mut loops_sz = Vec::with_capacity(prof.loops.len());
        let mut s_min = f64::INFINITY;
        let mut s_max = f64::NEG_INFINITY;
        let mut z_min = f64::INFINITY;
        let mut z_max = f64::NEG_INFINITY;
        for lp in &prof.loops {
            let edges = convert_loop_to_sz(&lp.segments, &map)?;
            for edge in &edges {
                edge.update_bounds(&mut s_min, &mut s_max, &mut z_min, &mut z_max);
            }
            loops_sz.push(edges);
        }
        let theta_span = (s_max - s_min) / cyl.radius;
        if !theta_span.is_finite() || theta_span >= TAU - 1e-4 {
            return Err(Error::model(
                "wrapped island circumferential span meets or exceeds full cylinder circumference",
            )
            .into());
        }
        island_boxes.push((s_min, s_max, z_min, z_max));
        islands_sz.push(loops_sz);
    }

    // Guard against distinct islands wrapping around modulo 2πR onto each other.
    check_cross_island_wrap_overlap(&island_boxes, cyl.radius)?;

    let seam_is_pi = cylinder_project_seam_is_pi()?;
    let mut combined = Brep::new();
    for (loops_sz, (s_min, s_max, _, _)) in islands_sz.into_iter().zip(island_boxes) {
        let theta_mid = 0.5 * (s_min + s_max) / cyl.radius;
        let solid = build_wrapped_island(
            &loops_sz, &map, rho_base, rho_top, theta_mid, seam_is_pi, &f.feature,
        )?;
        combined.append(&solid);
    }
    Ok(combined)
}

/// Check if `springrep::geom::Cylinder::project` returns `u ∈ [-π, π]` (seam at `-frame.x`)
/// vs `u ∈ [0, 2π)` (seam at `+frame.x`).
fn cylinder_project_seam_is_pi() -> StepResult<bool> {
    let probe = Surface::Cylinder(Cylinder {
        frame: Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X)?,
        radius: 1.0,
    });
    let u = probe
        .project(Vec3::new(0.99, -0.141_067_359_796_658_85, 0.0))
        .x;
    Ok(u < 0.0)
}

/// Reject distinct islands whose wrapped angular intervals modulo `2π` overlap with
/// overlapping axial ranges (only possible when their unwrapped `s` separation is >= `2πR`).
fn check_cross_island_wrap_overlap(boxes: &[(f64, f64, f64, f64)], r_cyl: f64) -> StepResult<()> {
    let circ = TAU * r_cyl;
    for i in 0..boxes.len() {
        let (sa0, sa1, za0, za1) = boxes[i];
        for &(sb0, sb1, zb0, zb1) in boxes.iter().skip(i + 1) {
            if za1 <= zb0 - LINEAR || zb1 <= za0 - LINEAR {
                continue;
            }
            // Check integer multiples k != 0 of `2πR` that could bring island `b` onto `a`.
            let k_lo = ((sa0 - sb1 - LINEAR) / circ).floor() as i64;
            let k_hi = ((sa1 - sb0 + LINEAR) / circ).ceil() as i64;
            for k in k_lo..=k_hi {
                if k == 0 {
                    continue;
                }
                let shift = k as f64 * circ;
                let ov = sa1.min(sb1 + shift) - sa0.max(sb0 + shift);
                if ov >= -LINEAR {
                    return Err(Error::model(
                        "wrapped sketch islands overlap around cylinder circumference",
                    )
                    .into());
                }
            }
        }
    }
    Ok(())
}

fn convert_loop_to_sz(segments: &[NamedSegment], map: &CylinderMap) -> StepResult<Vec<SzEdge>> {
    let mut out = Vec::new();
    for ns in segments {
        match &ns.segment {
            Segment::Line { a, b } => {
                let p0 = map.uv_to_sz(*a);
                let p1 = map.uv_to_sz(*b);
                let ds = p1[0] - p0[0];
                let dz = p1[1] - p0[1];
                if ds.hypot(dz) <= LINEAR * 1e-2 {
                    continue;
                }
                let n = ((ds.abs() / map.r_cyl) / FRAC_PI_2).ceil().max(1.0) as usize;
                for k in 0..n {
                    let t0 = k as f64 / n as f64;
                    let t1 = (k + 1) as f64 / n as f64;
                    out.push(SzEdge::Line {
                        a: [p0[0] + ds * t0, p0[1] + dz * t0],
                        b: [p0[0] + ds * t1, p0[1] + dz * t1],
                    });
                }
            }
            Segment::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                push_arc_sz(map, *center, *radius, *start, *sweep, &mut out);
            }
            Segment::Circle {
                center,
                radius,
                ccw,
            } => {
                let sweep = if *ccw { TAU } else { -TAU };
                push_arc_sz(map, *center, *radius, 0.0, sweep, &mut out);
            }
            Segment::Ellipse {
                center,
                major,
                minor,
                rotation,
                start,
                sweep,
            } => {
                let max_r = major.max(*minor);
                let arc_est = sweep.abs() * max_r;
                let n_ang = (sweep.abs() / FRAC_PI_2).ceil().max(1.0);
                let n_cyl = ((arc_est / map.r_cyl) / FRAC_PI_2).ceil().max(1.0);
                let n = n_ang.max(n_cyl) as usize;
                let (sr, cr) = rotation.sin_cos();
                let center = *center;
                let major = *major;
                let minor = *minor;
                let map_copy = *map;
                for k in 0..n {
                    let ang0 = start + sweep * (k as f64 / n as f64);
                    let ang1 = start + sweep * ((k + 1) as f64 / n as f64);
                    let eval_ang = move |ang: f64| -> [f64; 2] {
                        let lx = major * ang.cos();
                        let ly = minor * ang.sin();
                        let uv = center + Vec2::new(cr * lx - sr * ly, sr * lx + cr * ly);
                        map_copy.uv_to_sz(uv)
                    };
                    let a = eval_ang(ang0);
                    let b = eval_ang(ang1);
                    let theta_span_est = ((ang1 - ang0).abs() * max_r / map.r_cyl).max(0.05);
                    out.push(SzEdge::Curve {
                        a,
                        b,
                        eval: Box::new(move |tau| eval_ang(ang0 + (ang1 - ang0) * tau)),
                        theta_span_est,
                    });
                }
            }
            Segment::Spline { curve, reversed } => {
                let (d0, d1) = curve.domain();
                let (t_start, t_end) = if *reversed { (d1, d0) } else { (d0, d1) };
                let mut s_lo = f64::INFINITY;
                let mut s_hi = f64::NEG_INFINITY;
                for k in 0..=16 {
                    let t = t_start + (t_end - t_start) * (k as f64 / 16.0);
                    let p = curve.eval(t);
                    let s = map.uv_to_sz(Vec2::new(p.x, p.y))[0];
                    s_lo = s_lo.min(s);
                    s_hi = s_hi.max(s);
                }
                let n = (((s_hi - s_lo) / map.r_cyl) / FRAC_PI_2).ceil().max(1.0) as usize;
                for k in 0..n {
                    let ta = t_start + (t_end - t_start) * (k as f64 / n as f64);
                    let tb = t_start + (t_end - t_start) * ((k + 1) as f64 / n as f64);
                    let curve_cl = curve.clone();
                    let map_copy = *map;
                    let eval_t = move |t: f64| -> [f64; 2] {
                        let p = curve_cl.eval(t);
                        map_copy.uv_to_sz(Vec2::new(p.x, p.y))
                    };
                    let a = eval_t(ta);
                    let b = eval_t(tb);
                    let theta_span_est = ((s_hi - s_lo) / (n as f64 * map.r_cyl)).max(0.05);
                    out.push(SzEdge::Curve {
                        a,
                        b,
                        eval: Box::new(move |tau| eval_t(ta + (tb - ta) * tau)),
                        theta_span_est,
                    });
                }
            }
            Segment::Nurbs { curve, reversed } => {
                let (d0, d1) = curve.domain();
                let (t_start, t_end) = if *reversed { (d1, d0) } else { (d0, d1) };
                let mut s_lo = f64::INFINITY;
                let mut s_hi = f64::NEG_INFINITY;
                for k in 0..=16 {
                    let t = t_start + (t_end - t_start) * (k as f64 / 16.0);
                    let p = curve.eval(t);
                    let s = map.uv_to_sz(Vec2::new(p.x, p.y))[0];
                    s_lo = s_lo.min(s);
                    s_hi = s_hi.max(s);
                }
                let n = (((s_hi - s_lo) / map.r_cyl) / FRAC_PI_2).ceil().max(1.0) as usize;
                for k in 0..n {
                    let ta = t_start + (t_end - t_start) * (k as f64 / n as f64);
                    let tb = t_start + (t_end - t_start) * ((k + 1) as f64 / n as f64);
                    let curve_cl = curve.clone();
                    let map_copy = *map;
                    let eval_t = move |t: f64| -> [f64; 2] {
                        let p = curve_cl.eval(t);
                        map_copy.uv_to_sz(Vec2::new(p.x, p.y))
                    };
                    let a = eval_t(ta);
                    let b = eval_t(tb);
                    let theta_span_est = ((s_hi - s_lo) / (n as f64 * map.r_cyl)).max(0.05);
                    out.push(SzEdge::Curve {
                        a,
                        b,
                        eval: Box::new(move |tau| eval_t(ta + (tb - ta) * tau)),
                        theta_span_est,
                    });
                }
            }
            _ => return Err("unsupported wrap profile segment".into()),
        }
    }
    if out.len() < 2 {
        return Err("degenerate wrap profile loop".into());
    }
    // Snap consecutive loop endpoints to exact shared `(s, z)` coordinates so adjacent
    // walls and caps meet at identical 3D vertices to machine precision.
    let m = out.len();
    for i in 0..m {
        let next = (i + 1) % m;
        let shared = out[i].end();
        out[next].set_start(shared);
    }
    let last_end = out[m - 1].end();
    let first_start = out[0].start();
    if (last_end[0] - first_start[0]).hypot(last_end[1] - first_start[1]) <= LINEAR {
        out[m - 1].set_end(first_start);
    }
    Ok(out)
}

fn push_arc_sz(
    map: &CylinderMap,
    center: Vec2,
    radius: f64,
    start: f64,
    sweep: f64,
    out: &mut Vec<SzEdge>,
) {
    let n_ang = (sweep.abs() / FRAC_PI_2).ceil().max(1.0);
    let n_cyl = ((sweep.abs() * radius / map.r_cyl) / FRAC_PI_2)
        .ceil()
        .max(1.0);
    let n = n_ang.max(n_cyl) as usize;
    let map_copy = *map;
    for k in 0..n {
        let ang0 = start + sweep * (k as f64 / n as f64);
        let ang1 = start + sweep * ((k + 1) as f64 / n as f64);
        let eval_ang = move |ang: f64| -> [f64; 2] {
            let uv = center + Vec2::new(radius * ang.cos(), radius * ang.sin());
            map_copy.uv_to_sz(uv)
        };
        let a = eval_ang(ang0);
        let b = eval_ang(ang1);
        let theta_span_est = ((ang1 - ang0).abs() * radius / map.r_cyl).max(0.05);
        out.push(SzEdge::Curve {
            a,
            b,
            eval: Box::new(move |tau| eval_ang(ang0 + (ang1 - ang0) * tau)),
            theta_span_est,
        });
    }
}

/// Build a single closed, watertight wrapped solid for one 2D island (outer CCW + CW holes).
fn build_wrapped_island(
    loops_sz: &[Vec<SzEdge>],
    map: &CylinderMap,
    rho_base: f64,
    rho_top: f64,
    theta_mid: f64,
    seam_is_pi: bool,
    feature: &str,
) -> StepResult<Brep> {
    let mut pieces = Vec::new();
    let mut base_loops: Vec<Vec<Span>> = Vec::with_capacity(loops_sz.len());
    let mut top_loops: Vec<Vec<Span>> = Vec::with_capacity(loops_sz.len());

    for (loop_idx, edges) in loops_sz.iter().enumerate() {
        let mut base_spans = Vec::with_capacity(edges.len());
        let mut top_spans = Vec::with_capacity(edges.len());
        for (edge_idx, edge) in edges.iter().enumerate() {
            let label = format!("edge_{loop_idx}_{edge_idx}");
            let (s_base, s_top, wall) = build_edge_and_wall(edge, map, rho_base, rho_top, &label)?;
            base_spans.push(s_base);
            top_spans.push(s_top);
            pieces.push(wall);
        }
        // Top cap (`rho_top`) faces along `+n_face`, matching the CCW loop orientation.
        top_loops.push(top_spans);
        // Base cap (`rho_base`) faces along `-n_face`, so traverse each loop in reverse.
        let rev_base: Vec<Span> = base_spans.iter().rev().map(util::reverse_span).collect();
        base_loops.push(rev_base);
    }

    // Place the cylinder seam strictly opposite `theta_mid` so no loop edge crosses it.
    let theta_x = if seam_is_pi {
        theta_mid
    } else {
        theta_mid + PI
    };
    let cyl_frame = Frame::new(map.c0, map.z_cyl, map.r_hat(theta_x))?;

    pieces.push(Piece::bounded(
        Surface::Cylinder(Cylinder {
            frame: cyl_frame,
            radius: rho_base,
        }),
        base_loops,
        FaceName::START,
    ));
    pieces.push(Piece::bounded(
        Surface::Cylinder(Cylinder {
            frame: cyl_frame,
            radius: rho_top,
        }),
        top_loops,
        FaceName::END,
    ));

    let solid = util::sew_valid_solid(
        &pieces,
        feature,
        "cylindrical wrap produced an invalid solid",
    )?;
    let vol = measure::volume(&solid);
    if !vol.is_finite() || vol <= 0.0 {
        return Err("cylindrical wrap produced a degenerate or inverted solid".into());
    }
    Ok(solid)
}

/// Build `(span_base, span_top, wall_piece)` for one subdivided `(s, z)` edge.
fn build_edge_and_wall(
    edge: &SzEdge,
    map: &CylinderMap,
    rho_base: f64,
    rho_top: f64,
    label: &str,
) -> StepResult<(Span, Span, Piece)> {
    match edge {
        SzEdge::Line { a, b } => {
            let [s0, z0] = *a;
            let [s1, z1] = *b;
            let ds = s1 - s0;
            let dz = z1 - z0;
            let p0_base = map.point(s0, z0, rho_base);
            let p1_base = map.point(s1, z1, rho_base);
            let p0_top = map.point(s0, z0, rho_top);
            let p1_top = map.point(s1, z1, rho_top);

            if ds.abs() <= 1e-11 {
                // Case 1: Vertical meridian edge -> exact planar meridian rectangle.
                let span_base = Span::line(p0_base, p1_base)?;
                let span_top = Span::line(p0_top, p1_top)?;
                let wall_loop = vec![
                    span_base.clone(),
                    Span::line(p1_base, p1_top)?,
                    util::reverse_span(&span_top),
                    Span::line(p0_top, p0_base)?,
                ];
                let wall = Piece::planar(vec![wall_loop], label)?;
                return Ok((span_base, span_top, wall));
            }

            if dz.abs() <= 1e-11 {
                // Case 2: Horizontal edge -> exact planar annular sector with circular arcs.
                let z = 0.5 * (z0 + z1);
                let theta0 = s0 / map.r_cyl;
                let dtheta = ds / map.r_cyl;
                let center = map.c0 + map.a_hat * z;
                let arc_axis = if dtheta >= 0.0 { map.z_cyl } else { -map.z_cyl };
                let arc_frame = Frame::new(center, arc_axis, map.r_hat(theta0))?;
                let sweep = dtheta.abs();
                let span_base = Span::new(
                    Curve::Circle(Circle {
                        frame: arc_frame,
                        radius: rho_base,
                    }),
                    0.0,
                    sweep,
                );
                let span_top = Span::new(
                    Curve::Circle(Circle {
                        frame: arc_frame,
                        radius: rho_top,
                    }),
                    0.0,
                    sweep,
                );
                let wall_loop = vec![
                    span_base.clone(),
                    Span::line(p1_base, p1_top)?,
                    util::reverse_span(&span_top),
                    Span::line(p0_top, p0_base)?,
                ];
                let wall = Piece::planar(vec![wall_loop], label)?;
                return Ok((span_base, span_top, wall));
            }

            // Case 3a: Oblique line -> exact helical ruled NURBS wall + cubic B-spline rims.
            let theta_est = (ds.abs() / map.r_cyl).max(0.05);
            build_ruled_curve_wall(
                [s0, z0],
                [s1, z1],
                |tau| [s0 + ds * tau, z0 + dz * tau],
                theta_est,
                map,
                rho_base,
                rho_top,
                label,
            )
        }
        SzEdge::Curve {
            a,
            b,
            eval,
            theta_span_est,
        } => {
            // Case 3b: Curved 2D edge -> radial ruled NURBS wall + cubic B-spline rims.
            build_ruled_curve_wall(*a, *b, eval, *theta_span_est, map, rho_base, rho_top, label)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_ruled_curve_wall(
    start_sz: [f64; 2],
    end_sz: [f64; 2],
    eval_sz: impl Fn(f64) -> [f64; 2],
    theta_span_est: f64,
    map: &CylinderMap,
    rho_base: f64,
    rho_top: f64,
    label: &str,
) -> StepResult<(Span, Span, Piece)> {
    let r_max = rho_base.max(rho_top);
    let pos_tol = LINEAR * 0.05;
    let rad_tol = LINEAR * 0.02;

    let mut n_spans = 3usize.max((theta_span_est / 0.15).ceil() as usize);
    let mut best_unit: Option<BSpline> = None;

    for _ in 0..7 {
        let mut params = Vec::with_capacity(n_spans + 1);
        let mut unit_pts = Vec::with_capacity(n_spans + 1);
        for k in 0..=n_spans {
            let tau = k as f64 / n_spans as f64;
            let [s, z] = if k == 0 {
                start_sz
            } else if k == n_spans {
                end_sz
            } else {
                eval_sz(tau)
            };
            let th = s / map.r_cyl;
            params.push(tau);
            unit_pts.push(Vec3::new(th.cos(), th.sin(), z));
        }
        let bs = BSpline::interpolate_at(&unit_pts, &params)?;

        let mut max_pos = 0.0_f64;
        let mut max_rad = 0.0_f64;
        for k in 0..n_spans {
            for &frac in &[0.25, 0.5, 0.75] {
                let tau = (k as f64 + frac) / n_spans as f64;
                let q = bs.eval(tau);
                let [s_ex, z_ex] = eval_sz(tau);
                let th_ex = s_ex / map.r_cyl;
                let pos_err = ((q.x - th_ex.cos()) * r_max)
                    .hypot((q.y - th_ex.sin()) * r_max)
                    .hypot(q.z - z_ex);
                let rad_err = ((q.x.hypot(q.y) - 1.0) * r_max).abs();
                max_pos = max_pos.max(pos_err);
                max_rad = max_rad.max(rad_err);
            }
        }
        best_unit = Some(bs);
        if max_pos <= pos_tol && max_rad <= rad_tol {
            break;
        }
        if n_spans >= 128 {
            break;
        }
        n_spans = (n_spans * 2).min(128);
    }

    let bs_unit = best_unit.ok_or("failed to fit wrapped edge curve")?;
    let deg = bs_unit.degree();
    let knots = bs_unit.knots().to_vec();
    let unit_poles = bs_unit.control_points();
    let n = unit_poles.len();

    let mut p_base = Vec::with_capacity(n);
    let mut p_top = Vec::with_capacity(n);
    for &p in unit_poles {
        let radial = map.r0 * p.x + map.t0 * p.y;
        let axial = map.c0 + map.a_hat * p.z;
        p_base.push(axial + radial * rho_base);
        p_top.push(axial + radial * rho_top);
    }

    // Pin endpoints to exact analytic `(start_sz, end_sz)` cylinder coordinates so
    // adjacent edges and radial seams meet with zero floating-point drift.
    p_base[0] = map.point(start_sz[0], start_sz[1], rho_base);
    p_base[n - 1] = map.point(end_sz[0], end_sz[1], rho_base);
    p_top[0] = map.point(start_sz[0], start_sz[1], rho_top);
    p_top[n - 1] = map.point(end_sz[0], end_sz[1], rho_top);

    let bs_base = BSpline::new(deg, knots.clone(), p_base.clone())?;
    let bs_top = BSpline::new(deg, knots.clone(), p_top.clone())?;
    let (u0, u1) = bs_base.domain();

    let mut net = Vec::with_capacity(n * 2);
    for i in 0..n {
        net.push(p_base[i]);
        net.push(p_top[i]);
    }
    let surf = NurbsSurface::new(
        (deg, 1),
        (knots, vec![0.0, 0.0, 1.0, 1.0]),
        (n, 2),
        net,
        None,
    )?;
    let wall = Piece::whole(surf, label)?;
    let span_base = Span::new(Curve::BSpline(bs_base), u0, u1);
    let span_top = Span::new(Curve::BSpline(bs_top), u0, u1);
    Ok((span_base, span_top, wall))
}

/// Legacy spherical wrap: exponential map from planar sketch onto a spherical support.
fn wrapped_sphere(f: &SweepFeature, stock: &Brep, face_ids: &[FaceId]) -> StepResult<Brep> {
    let sphere: &Sphere = face_ids
        .iter()
        .find_map(|&fid| match &stock.face(fid).surface {
            Surface::Sphere(s) => Some(s),
            _ => None,
        })
        .ok_or("wrap needs a named sphere")?;
    let r = sphere.radius;
    let center = sphere.frame.origin;
    let [cx, cy, w] = f.plane.local(array(center));
    if (f.base - w).abs() > 1e-6 {
        return Err("wrap sketch must pass through sphere centre".into());
    }
    let pole = vector(f.plane.world([0., 0.], 1.));
    let Section::Contours(islands) = &f.section else {
        return Err("wrap requires polygon outlines".into());
    };
    let mut tools = Brep::new();
    for island in islands {
        let [outline] = island.as_slice() else {
            return Err("unsupported wrap holes".into());
        };
        let mut rays = vec![];
        for edge in outline {
            let crate::ir::Edge::Line([u, v], _) = *edge else {
                return Err("wrap requires straight edges".into());
            };
            let tangent = vector(f.plane.world([u - cx, v - cy], 0.));
            let angle = tangent.norm() / r;
            if angle >= PI {
                return Err("wrap extends past antipode".into());
            }
            rays.push(pole * angle.cos() + tangent.unit_or_zero() * angle.sin());
        }
        let normal = rays
            .iter()
            .fold(Vec3::ZERO, |s, p| s + *p)
            .unit()
            .ok_or("invalid wrapped polygon")?;
        let x = normal
            .cross(rays[0])
            .unit()
            .ok_or("degenerate wrapped edge")?;
        let y = normal.cross(x);
        let mut levels = vec![];
        for distance in [r * 0.9, (r + f.height) * 1.05] {
            let mut points = vec![];
            for p in &rays {
                if p.dot(normal) < 0.92 {
                    return Err("wrap patch too broad".into());
                }
                points.push(Vec2::new(p.dot(x), p.dot(y)) * (distance / p.dot(normal)));
            }
            let profile = Profile::polygon(&points, &vec!["side"; points.len()]).normalized()?;
            levels.push(springrep::loft::Section::new(
                profile,
                Frame::new(center + normal * distance, normal, x)?,
            ));
        }
        tools.append(&springrep::loft::loft(&levels, true, &f.feature)?);
    }
    let outer = springrep::primitive::sphere(&sphere.frame, r + f.height, &f.feature)?;
    combine(&tools, &outer, Boolean::Intersect)
}
