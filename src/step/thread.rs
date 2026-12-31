//! Helical `thread(...)` groove cutting on external cylindrical shafts and internal
//! cylindrical bores (#329).
//!
//! Both external shafts (major radius `R`) and internal bores (minor radius `R`) follow
//! one unified subtractive rule relative to the target face's outward solid normal:
//! the helical groove cuts into the solid to radial depth `depth` while clearing into
//! open air past `R` with transverse flanks so the helical cutter cleanly shears the
//! cylindrical surface without coplanar/grazing edges or adjacent-turn self-intersection.

use super::{StepResult, combine, helix, select};
use crate::Error;
use crate::ir::{Boolean, FaceTarget};
use springrep::{
    geom::Surface,
    math::Vec3,
    measure,
    tol::LINEAR,
    topo::{Brep, FaceId},
};
use std::{collections::BTreeSet, f64::consts::TAU};

const MAX_THREAD_TURNS_WORK: f64 = 128.0;

#[allow(clippy::too_many_arguments)]
pub(super) fn apply_thread(
    solid: &Brep,
    name: &str,
    target: &FaceTarget,
    from: Option<&FaceTarget>,
    pitch: f64,
    left: bool,
    depth_opt: Option<f64>,
    angle_rad_opt: Option<f64>,
    root_opt: Option<f64>,
    turns_opt: Option<f64>,
    starts: usize,
    current_body: &str,
) -> StepResult<Brep> {
    let target_ids = select::resolve_face_set(solid, name, target, current_body)?;
    let target_set: BTreeSet<FaceId> = target_ids.iter().copied().collect();

    // Validate all resolved faces are coaxial cylindrical faces with matching radius & sense.
    let mut ref_axis: Option<Vec3> = None;
    let mut ref_origin: Option<Vec3> = None;
    let mut ref_radius = 0.0;
    let mut ref_external = true;

    for &fid in &target_ids {
        let face = solid.face(fid);
        let Surface::Cylinder(cyl) = &face.surface else {
            return Err(Error::model(format!(
                "{name}: thread target must resolve to a cylindrical face"
            ))
            .into());
        };
        let Some(axis) = cyl.frame.z.unit() else {
            return Err(Error::model(format!("{name}: degenerate cylinder axis")).into());
        };
        let origin = cyl.frame.origin - axis * cyl.frame.origin.dot(axis);
        let is_ext = select::cylinder_outward_sense(solid, fid, cyl.frame.origin, axis);
        match (ref_axis, ref_origin) {
            (None, None) => {
                ref_axis = Some(axis);
                ref_origin = Some(origin);
                ref_radius = cyl.radius;
                ref_external = is_ext;
            }
            (Some(a0), Some(o0)) => {
                let perp = (origin - o0) - a0 * (origin - o0).dot(a0);
                if a0.cross(axis).norm() > 1e-4
                    || perp.norm() > 1e-3
                    || (cyl.radius - ref_radius).abs() > 1e-3
                    || is_ext != ref_external
                {
                    return Err(Error::model(format!(
                        "{name}: thread target matched multiple distinct cylinders"
                    ))
                    .into());
                }
            }
            _ => unreachable!(),
        }
    }

    let mut axis =
        ref_axis.ok_or_else(|| Error::model(format!("{name}: missing target cylinder")))?;
    let axis_origin = ref_origin.unwrap();
    let radius = ref_radius;
    let is_external = ref_external;

    let (mut t_min, mut t_max) = faces_axial_extent(solid, &target_ids, axis, true)?;

    // If `from:` is supplied, orient `axis` so the thread starts at the end closer to `from:`.
    if let Some(from_target) = from {
        let from_ids = select::resolve_face_set(solid, name, from_target, current_body)?;
        let (f_lo, f_hi) = faces_axial_extent(solid, &from_ids, axis, false)?;
        let f_mid = 0.5 * (f_lo + f_hi);
        if (f_mid - t_max).abs() < (f_mid - t_min).abs() {
            axis = -axis;
            let (new_min, new_max) = (-t_max, -t_min);
            t_min = new_min;
            t_max = new_max;
        }
    }

    let alpha = angle_rad_opt.unwrap_or(std::f64::consts::FRAC_PI_3);
    let tan_half = (alpha * 0.5).tan();
    let depth = depth_opt.unwrap_or_else(|| 5.0 * pitch / (16.0 * tan_half));
    let w_root = root_opt
        .unwrap_or_else(|| (0.94 * pitch - 2.0 * depth * tan_half).clamp(0.0, 0.125 * pitch));
    let w_open = w_root + 2.0 * depth * tan_half;
    let gap = pitch - w_open;

    if !w_open.is_finite() || w_open <= LINEAR || gap <= 1e-4 {
        return Err(Error::model(format!(
            "{name}: thread groove width ({w_open:.3} mm) must be strictly less than pitch ({pitch:.3} mm)"
        ))
        .into());
    }
    if is_external && radius - depth <= 10.0 * LINEAR {
        return Err(Error::model(format!(
            "{name}: external thread depth ({depth:.3} mm) exceeds shaft radius ({radius:.3} mm)"
        ))
        .into());
    }
    if !is_external && radius <= 20.0 * LINEAR {
        return Err(Error::model(format!(
            "{name}: internal bore radius ({radius:.3} mm) is too small to thread"
        ))
        .into());
    }

    // Build groove cross-section in meridian coordinates `(r, z)` centered at `z = 0`.
    // Extending the angled flanks slightly past `r = R` into open air by `dr_trans`
    // avoids grazing edges on `r = R` while keeping adjacent turns strictly separated.
    let c_out_max = (0.15 * depth).min(0.25 * radius);
    let dr_trans = c_out_max.min(0.35 * gap / (2.0 * tan_half));
    let h_root = 0.5 * w_root;
    let h_open = 0.5 * w_open;
    let (poly_rz, h_air) = if dr_trans >= 10.0 * LINEAR {
        let h_ext = h_open + dr_trans * tan_half;
        let (r_root, r_air) = if is_external {
            (radius - depth, radius + dr_trans)
        } else {
            (radius + depth, radius - dr_trans)
        };
        let pts = if w_root > 1e-4 {
            vec![
                (r_root, -h_root),
                (r_air, -h_ext),
                (r_air, h_ext),
                (r_root, h_root),
            ]
        } else {
            vec![(r_root, 0.0), (r_air, -h_ext), (r_air, h_ext)]
        };
        (pts, h_ext)
    } else {
        // Ultra-tight crest gap: flare transversely by a tiny epsilon past `R`, then step
        // radially with parallel side walls so adjacent turns never touch in open air.
        let dr_tiny = (0.25 * gap / (2.0 * tan_half)).max(2.0 * LINEAR);
        let h_ext = (h_open + dr_tiny * tan_half).min(0.49 * pitch);
        let (r_root, r_collar, r_air) = if is_external {
            (
                radius - depth,
                radius + dr_tiny,
                radius + c_out_max.max(dr_tiny + 1e-3),
            )
        } else {
            (
                radius + depth,
                radius - dr_tiny,
                (radius - c_out_max.max(dr_tiny + 1e-3)).max(10.0 * LINEAR),
            )
        };
        let pts = if w_root > 1e-4 {
            vec![
                (r_root, -h_root),
                (r_collar, -h_ext),
                (r_air, -h_ext),
                (r_air, h_ext),
                (r_collar, h_ext),
                (r_root, h_root),
            ]
        } else {
            vec![
                (r_root, 0.0),
                (r_collar, -h_ext),
                (r_air, -h_ext),
                (r_air, h_ext),
                (r_collar, h_ext),
            ]
        };
        (pts, h_ext)
    };

    let lead = pitch * starts as f64;
    let r_air_max = poly_rz.iter().map(|&(r, _)| r).fold(0.0_f64, f64::max);
    let start_open = end_is_open(
        solid,
        &target_set,
        axis_origin,
        axis,
        t_min,
        -axis,
        radius,
        depth,
        r_air_max,
        lead,
        is_external,
    );
    let stop_open = end_is_open(
        solid,
        &target_set,
        axis_origin,
        axis,
        t_max,
        axis,
        radius,
        depth,
        r_air_max,
        lead,
        is_external,
    );

    let lead_ext = (0.5 * lead).max(h_air + 0.05);
    let block_inset = h_air + 0.02;

    let (t_start, turns_total) = if let Some(req_turns) = turns_opt {
        let (t_s, total_t) = if start_open {
            let lead_in = h_air + 0.05;
            (t_min - lead_in, req_turns + lead_in / lead)
        } else {
            (t_min + block_inset, req_turns)
        };
        if !stop_open && t_s + total_t * lead > t_max - block_inset + 1e-6 {
            let max_turns = if start_open {
                ((t_max - block_inset) - t_min).max(0.0) / lead
            } else {
                ((t_max - block_inset) - t_s).max(0.0) / lead
            };
            return Err(Error::model(format!(
                "{name}: requested {req_turns:.2} turns exceeds available unblocked span (max {max_turns:.2} turns before blind floor or shoulder)"
            ))
            .into());
        }
        (t_s, total_t)
    } else {
        let t_s = if start_open {
            t_min - lead_ext
        } else {
            t_min + block_inset
        };
        let t_e = if stop_open {
            t_max + lead_ext
        } else {
            t_max - block_inset
        };
        if t_e <= t_s + 1e-3 {
            return Err(Error::model(format!(
                "{name}: cylindrical face span ({:.3} mm) is too short for thread pitch {pitch:.3} mm",
                t_max - t_min
            ))
            .into());
        }
        (t_s, (t_e - t_s) / lead)
    };

    let total_work = turns_total * starts as f64;
    if !total_work.is_finite() || total_work <= 0.0 || total_work > MAX_THREAD_TURNS_WORK {
        return Err(Error::model(format!(
            "{name}: thread requires {total_work:.1} total turn-starts, exceeding limit {MAX_THREAD_TURNS_WORK:.0}"
        ))
        .into());
    }

    let u0 = axis.any_perpendicular();
    let v0 = axis.cross(u0);
    let sign = if left { -1.0 } else { 1.0 };
    let rise = lead / TAU;

    let mut current = solid.clone();
    let vol_initial = measure::volume(&current);
    let origin_at_start = axis_origin + axis * t_start;

    for s in 0..starts {
        let phase = (s as f64) * TAU / (starts as f64);
        let (sp, cp) = phase.sin_cos();
        let u_dir = u0 * cp + v0 * sp;

        let cutter = helix::build_polygon_helix(
            origin_at_start,
            axis,
            u_dir,
            &poly_rz,
            rise,
            sign,
            turns_total,
            name,
        )?;
        let next = combine(&current, &cutter, Boolean::Cut)?;
        if !springrep::check::check(&next).is_empty() || next.solid_ids().next().is_none() {
            return Err(format!("{name}: invalid solid after cutting helical thread").into());
        }
        current = next;
    }

    let vol_after = measure::volume(&current);
    if !vol_after.is_finite() || vol_after >= vol_initial - LINEAR {
        return Err(Error::model(format!(
            "{name}: thread cut removed no material from target cylinder"
        ))
        .into());
    }

    Ok(current)
}

fn faces_axial_extent(
    solid: &Brep,
    faces: &[FaceId],
    axis: Vec3,
    require_span: bool,
) -> StepResult<(f64, f64)> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &fid in faces {
        let (a, b) = measure::face_extent(solid, fid, axis);
        if a.is_finite() && b.is_finite() {
            lo = lo.min(a);
            hi = hi.max(b);
        }
    }
    if !lo.is_finite() || !hi.is_finite() || (require_span && hi <= lo + LINEAR) {
        return Err("degenerate face axial extent".into());
    }
    Ok((lo, hi))
}

/// Classify whether one end of the target cylinder opens freely into air/chamfer
/// (`true`) or terminates against a shoulder, blind floor, or step wall (`false`).
#[allow(clippy::too_many_arguments)]
fn end_is_open(
    solid: &Brep,
    target_set: &BTreeSet<FaceId>,
    axis_origin: Vec3,
    axis: Vec3,
    t_end: f64,
    out_dir: Vec3,
    radius: f64,
    depth: f64,
    r_air_max: f64,
    lead: f64,
    is_external: bool,
) -> bool {
    let sign_out = out_dir.dot(axis);
    let t_end_out = t_end * sign_out;

    // Collect faces sharing a boundary edge with the target cylinder near `t_end`.
    let mut adj_at_end = BTreeSet::new();
    for &tfid in target_set {
        for &lp in &solid.face(tfid).loops {
            for &co in &solid.lp(lp).coedges {
                let eid = solid.coedge(co).edge;
                let edge = solid.edge(eid);
                let p0 = solid.vertex(edge.start).point;
                let p1 = solid.vertex(edge.end).point;
                let t0 = (p0 - axis_origin).dot(axis);
                let t1 = (p1 - axis_origin).dot(axis);
                if (t0 - t_end).abs() > 1e-2 && (t1 - t_end).abs() > 1e-2 {
                    continue;
                }
                for &u in solid.edge_uses(eid) {
                    let other = solid.coedge_face(u);
                    if !target_set.contains(&other) {
                        adj_at_end.insert(other);
                    }
                }
            }
        }
    }

    let radial_dist = |p: Vec3| -> f64 {
        let q = p - axis_origin;
        (q - axis * q.dot(axis)).norm()
    };

    let face_radial_range = |fid: FaceId| -> (f64, f64) {
        let mut r_lo = f64::INFINITY;
        let mut r_hi = 0.0_f64;
        for &(p, _) in &measure::face_samples(solid, fid, 4) {
            let r = radial_dist(p);
            r_lo = r_lo.min(r);
            r_hi = r_hi.max(r);
        }
        for &lp in &solid.face(fid).loops {
            for &co in &solid.lp(lp).coedges {
                let p = solid.vertex(solid.coedge_start(co)).point;
                let r = radial_dist(p);
                r_lo = r_lo.min(r);
                r_hi = r_hi.max(r);
            }
        }
        (r_lo, r_hi)
    };

    if is_external {
        // Check adjacent faces right at `t_end` for an outward shoulder (`r > R`).
        for &fid in &adj_at_end {
            let (_, r_hi) = face_radial_range(fid);
            if r_hi > radius + 1e-2 {
                return false;
            }
        }
        // Check all non-target faces extending past `t_end` along `out_dir`.
        for fid in solid.face_ids() {
            if target_set.contains(&fid) {
                continue;
            }
            let (flo, fhi) = measure::face_extent(solid, fid, out_dir);
            if fhi <= t_end_out + 1e-3 {
                continue;
            }
            if flo > t_end_out + lead + 0.5 {
                continue;
            }
            let (r_lo, r_hi) = face_radial_range(fid);
            // Ignore distant housing walls / parallel bosses strictly outside the
            // cutter's outer radial envelope.
            if r_lo > r_air_max + 0.05 {
                continue;
            }
            if r_hi > radius + 1e-2 {
                return false;
            }
            // A step down to a continuing neck/cup wall at `r >= R - depth - 0.1`
            // extending beyond a normal tip bevel blocks extension so we never graze it.
            let is_bevel = matches!(solid.face(fid).surface, Surface::Cone(_))
                && (fhi - t_end_out) <= (2.5 * depth).max(0.5);
            if !is_bevel && r_hi >= radius - depth - 0.1 && (fhi - t_end_out) > 1e-2 {
                return false;
            }
        }
        true
    } else {
        // Internal bore: any adjacent face at `t_end` reaching inward (`r < R - 1e-2`)
        // indicates a blind floor, drill tip, or step to a smaller bore.
        for &fid in &adj_at_end {
            let (r_lo, _) = face_radial_range(fid);
            if r_lo < radius - 1e-2 {
                return false;
            }
        }
        // Also check non-target faces extending just past `t_end` for a narrow coaxial
        // counterbore wall (`R < r_cb < R + depth + 0.05`) or enclosed material inside `r < R`.
        for fid in solid.face_ids() {
            if target_set.contains(&fid) {
                continue;
            }
            let (flo, fhi) = measure::face_extent(solid, fid, out_dir);
            if fhi <= t_end_out + 1e-3 || flo > t_end_out + lead + 0.5 {
                continue;
            }
            if let Surface::Cylinder(c) = &solid.face(fid).surface
                && let Some(ca) = c.frame.z.unit()
                && axis.cross(ca).norm() <= 1e-4
                && radial_dist(c.frame.origin) <= 1e-2
                && c.radius > radius + 1e-3
                && c.radius < radius + depth + 0.05
            {
                return false;
            }
            let (r_lo, _) = face_radial_range(fid);
            if r_lo < radius - 1e-2 && flo <= t_end_out + 0.5 * lead {
                return false;
            }
        }
        true
    }
}
