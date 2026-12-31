//! Kinematic rigid-joint transforms, passive loop-closure solver (`close = revolute`
//! and `close = pin_slot`), and closure verification (#328).

use super::{
    Frame, Frames, Joint, PlacementStep, Plan, Relationship, arr, compose, mul_mat_vec, mul3,
    resolve_joint_coordinates, v,
};
use crate::{Error, Result};
use springrep::math::{Transform, Vec3};
use std::collections::{BTreeMap, BTreeSet};

/// Resolved coordinates of a single assembly joint in a given pose.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct JointPose {
    /// Rotation angle about the joint Z axis, in degrees.
    pub(super) angle: f64,
    /// Axial translation along the joint Z axis (`prismatic` / `cylindrical`), in mm.
    pub(super) travel: f64,
    /// In-plane X translation along the parent/slot X axis (`planar` / `pin_slot`), in mm.
    pub(super) travel_x: f64,
    /// In-plane Y translation along the parent Y axis (`planar`), in mm.
    pub(super) travel_y: f64,
}

/// Origin coincidence tolerance (mm) for `close = revolute`.
pub(super) const REVOLUTE_ORIGIN_TOL_MM: f64 = 1e-4;
/// Z-axis dot-product tolerance (`|z_a · z_b - (±1)| <= tol`) for `close = revolute`.
pub(super) const REVOLUTE_AXIS_DOT_TOL: f64 = 1e-7;
/// Target Euclidean residual norm for the LM loop-closure solver (`>= 1000x` tighter
/// than `springrep::tol::LINEAR` = `1e-7` and `springrep::tol::ANGULAR` = `1e-10`).
const SOLVER_RESIDUAL_TOL: f64 = 1e-11;
/// Maximum damped Levenberg-Marquardt iterations per closure solve.
const MAX_LM_ITERS: usize = 64;
/// Characteristic length (mm) weighting unit Z-axis alignment error against mm origin error.
const ROT_WEIGHT_MM: f64 = 100.0;
/// Maximum single-iteration coordinate jump (deg or mm) to preserve the seeded assembly branch.
const MAX_STEP_PER_ITER: f64 = 25.0;

fn transpose3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

fn frame_basis_matrix(f: &Frame) -> ([[f64; 3]; 3], Vec3) {
    let x = v(f.x);
    let z = v(f.z);
    let y = z.cross(x);
    let m = [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]];
    (m, v(f.origin))
}

/// Compute the rigid world transform that places `source` (on the moving component)
/// relative to `target` (already placed in world coordinates) across `j`.
///
/// For `reversed == false`: `target` is the parent frame (`offset_a`), `source` is the child
/// frame (`offset_b`), satisfying `M_child = M_parent * M_joint`.
/// For `reversed == true`: `target` is the child frame (`offset_b`), `source` is the parent
/// frame (`offset_a`), satisfying `M_parent = M_child * M_joint^{-1}`.
pub(super) fn joint_rigid_transform(
    source: &Frame,
    target: &Frame,
    j: &Joint,
    jp: JointPose,
    reversed: bool,
) -> Result<(Transform, Option<Vec3>)> {
    let (source_eff, target_eff) = if reversed {
        (
            compose(source, j.offset_a.as_ref()),
            compose(target, j.offset_b.as_ref()),
        )
    } else {
        (
            compose(source, j.offset_b.as_ref()),
            compose(target, j.offset_a.as_ref()),
        )
    };
    let (r_t, t_t) = frame_basis_matrix(&target_eff);
    let (r_s, t_s) = frame_basis_matrix(&source_eff);

    let (sin, cos) = jp.angle.to_radians().sin_cos();
    let s = if j.same { 1.0 } else { -1.0 };
    let r_j = [[cos, -s * sin, 0.0], [sin, s * cos, 0.0], [0.0, 0.0, s]];
    let t_j = Vec3::new(jp.travel_x, jp.travel_y, jp.travel);

    let (r_mid, t_mid) = if reversed {
        let r_j_inv = transpose3(r_j);
        let t_j_inv = -mul_mat_vec(r_j_inv, t_j);
        (mul3(r_t, r_j_inv), mul_mat_vec(r_t, t_j_inv) + t_t)
    } else {
        (mul3(r_t, r_j), mul_mat_vec(r_t, t_j) + t_t)
    };

    let r = mul3(r_mid, transpose3(r_s));
    let delta = t_mid - mul_mat_vec(r, t_s);
    let tr = Transform::rigid(r, delta).map_err(|e| Error::kernel(e.to_string()))?;
    let tz = v(target_eff.z);
    let joint_axis = {
        let len = tz.norm();
        (len.is_finite() && len > 1e-9).then_some(tz * (1.0 / len))
    };
    Ok((tr, joint_axis))
}

pub(super) fn transform_frame(tr: &Transform, f: &Frame) -> Frame {
    Frame {
        origin: arr(mul_mat_vec(tr.r, v(f.origin)) + tr.t),
        x: arr(mul_mat_vec(tr.r, v(f.x))),
        z: arr(mul_mat_vec(tr.r, v(f.z))),
    }
}

/// Pre-evaluated frames/sets keyed by component or indexed copy ID (`"arm_r"`, `"arms"`,
/// `"arms[0]"`) for any nested sub-assembly re-posed by parent pose overrides.
pub(super) type StepLocalFrames = BTreeMap<String, (Frames, BTreeMap<String, Vec<Frame>>)>;

/// Fast frame-only forward kinematics (zero B-rep cloning/transforms) for loop-closure solving.
fn compute_frames_only(
    plan: &Plan,
    steps: &[PlacementStep],
    step_local_frames: &StepLocalFrames,
    resolved_joints: &BTreeMap<String, JointPose>,
) -> Result<Frames> {
    let mut frames = plan.frames.clone();
    let mut sets = BTreeMap::<String, Vec<Frame>>::new();

    for step in steps {
        match step {
            PlacementStep::FrameSetCopies {
                id,
                joint,
                source_key,
                proto,
                ..
            } => {
                let jp = resolved_joints
                    .get(&joint.name)
                    .copied()
                    .unwrap_or_else(|| joint.default_pose());
                let targets = sets[&joint.parent].clone();
                for (cidx, target) in targets.iter().enumerate() {
                    let copy_id = format!("{id}[{cidx}]");
                    let (local_frames, _) = step_local_frames
                        .get(&copy_id)
                        .or_else(|| step_local_frames.get(id))
                        .map(|(f, s)| (f, s))
                        .unwrap_or((&proto.frames, &proto.sets));
                    let source = &local_frames[source_key];
                    let (tr, _) = joint_rigid_transform(source, target, joint, jp, false)?;
                    for (fk, f) in local_frames {
                        frames.insert(format!("{copy_id}.{fk}"), transform_frame(&tr, f));
                    }
                }
            }
            PlacementStep::Single {
                id,
                joint,
                source_key,
                reversed,
                proto,
                ..
            } => {
                let (local_frames, local_sets) = step_local_frames
                    .get(id)
                    .map(|(f, s)| (f, s))
                    .unwrap_or((&proto.frames, &proto.sets));
                if let (Some(j), Some(skey)) = (joint, source_key) {
                    let jp = resolved_joints
                        .get(&j.name)
                        .copied()
                        .unwrap_or_else(|| j.default_pose());
                    let source = &local_frames[skey];
                    let target_key = if *reversed { &j.child } else { &j.parent };
                    let target = &frames[target_key];
                    let (tr, _) = joint_rigid_transform(source, target, j, jp, *reversed)?;
                    for (fk, f) in local_frames {
                        frames.insert(format!("{id}.{fk}"), transform_frame(&tr, f));
                    }
                    for (sk, sv) in local_sets {
                        let transformed: Vec<Frame> =
                            sv.iter().map(|f| transform_frame(&tr, f)).collect();
                        sets.insert(format!("{id}.{sk}"), transformed);
                    }
                } else {
                    for (fk, f) in local_frames {
                        frames.insert(format!("{id}.{fk}"), f.clone());
                    }
                    for (sk, sv) in local_sets {
                        sets.insert(format!("{id}.{sk}"), sv.clone());
                    }
                }
            }
        }
    }

    Ok(frames)
}

#[derive(Clone, Debug)]
struct PassiveVar {
    coord: String,
    joint_order: usize,
    is_free_joint: bool,
    lo: f64,
    hi: f64,
    default_val: f64,
}

fn endpoint_step_index(ep: &str, steps: &[PlacementStep]) -> Option<usize> {
    let (comp, _) = ep.split_once('.')?;
    let base = comp.split('[').next().unwrap_or(comp);
    steps
        .iter()
        .position(|s| s.id() == comp)
        .or_else(|| steps.iter().position(|s| s.id() == base))
}

/// Collect joint names on the undirected tree path between `ep_a` and `ep_b`
/// (symmetric difference of root-to-endpoint joint edge sets).
fn loop_joint_names(ep_a: &str, ep_b: &str, steps: &[PlacementStep]) -> BTreeSet<String> {
    let path_edges = |ep: &str| -> BTreeSet<String> {
        let mut edges = BTreeSet::new();
        let mut cur = endpoint_step_index(ep, steps);
        while let Some(idx) = cur {
            if let Some(j) = steps[idx].joint() {
                edges.insert(j.name.clone());
            }
            cur = steps[idx].parent_step();
        }
        edges
    };
    let ea = path_edges(ep_a);
    let eb = path_edges(ep_b);
    ea.symmetric_difference(&eb).cloned().collect()
}

/// Expand a set of loop joint names with all transitive `follows:` driver joint names so
/// two closures coupled through a shared follower driver are grouped together.
fn expand_with_drivers(joints: &[Joint], base: &BTreeSet<String>) -> BTreeSet<String> {
    let mut out = base.clone();
    loop {
        let mut added = false;
        for j in joints {
            if out.contains(&j.name)
                && let Some(ref f) = j.follower
            {
                let drv = f.driver.split('.').next().unwrap_or(&f.driver);
                if out.insert(drv.to_owned()) {
                    added = true;
                }
            }
        }
        if !added {
            break;
        }
    }
    out
}

struct ClosureComponent<'a> {
    rels: Vec<&'a Relationship>,
    joints: BTreeSet<String>,
}

/// Partition all `close = revolute` and `close = pin_slot` relationships into connected
/// components where two closures are connected iff their loop/driver joint sets intersect.
fn closure_components<'a>(plan: &'a Plan, steps: &[PlacementStep]) -> Vec<ClosureComponent<'a>> {
    let mut items: Vec<(&'a Relationship, BTreeSet<String>)> = Vec::new();
    for rel in plan.relationships.values() {
        let lj = match rel {
            Relationship::Revolute { a, b, .. } => loop_joint_names(a, b, steps),
            Relationship::PinSlot { slot, pin, .. } => loop_joint_names(slot, pin, steps),
            _ => continue,
        };
        let dep = expand_with_drivers(&plan.joints, &lj);
        items.push((rel, dep));
    }
    let n = items.len();
    let mut visited = vec![false; n];
    let mut comps = Vec::new();

    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut queue = vec![start];
        let mut head = 0;
        let mut rels = Vec::new();
        let mut joints = BTreeSet::new();
        while head < queue.len() {
            let cur = queue[head];
            head += 1;
            rels.push(items[cur].0);
            joints.extend(items[cur].1.iter().cloned());
            for next in 0..n {
                if !visited[next] && !items[cur].1.is_disjoint(&items[next].1) {
                    visited[next] = true;
                    queue.push(next);
                }
            }
        }
        comps.push(ClosureComponent { rels, joints });
    }
    comps
}

fn collect_passive_vars_for_joints(
    plan: &Plan,
    comp_joints: &BTreeSet<String>,
    explicit_overrides: &BTreeMap<String, f64>,
) -> Vec<PassiveVar> {
    if comp_joints.is_empty() {
        return Vec::new();
    }

    let mut vars = Vec::new();
    for (order, j) in plan.joints.iter().enumerate() {
        if !comp_joints.contains(&j.name) || j.follower.is_some() {
            continue;
        }
        let push_var = |vars: &mut Vec<PassiveVar>,
                        coord: String,
                        is_free_joint: bool,
                        lim: &Option<std::ops::RangeInclusive<f64>>,
                        default_val: f64| {
            if explicit_overrides.contains_key(&coord) {
                return;
            }
            let (lo, hi) = lim
                .as_ref()
                .map(|r| (*r.start(), *r.end()))
                .unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
            if (hi - lo).abs() <= 1e-12 {
                return;
            }
            vars.push(PassiveVar {
                coord,
                joint_order: order,
                is_free_joint,
                lo,
                hi,
                default_val,
            });
        };

        if j.free {
            match j.kind {
                "revolute" => push_var(&mut vars, j.name.clone(), true, &j.limit, j.angle),
                "prismatic" => push_var(&mut vars, j.name.clone(), true, &j.axial_limit, j.travel),
                "cylindrical" => {
                    push_var(&mut vars, j.name.clone(), true, &j.limit, j.angle);
                    if j.pitch.is_none() {
                        push_var(
                            &mut vars,
                            format!("{}.z", j.name),
                            true,
                            &j.axial_limit,
                            j.travel,
                        );
                    }
                }
                "planar" => {
                    push_var(&mut vars, j.name.clone(), true, &j.limit, j.angle);
                    push_var(
                        &mut vars,
                        format!("{}.x", j.name),
                        true,
                        &j.limit_x,
                        j.travel_x,
                    );
                    push_var(
                        &mut vars,
                        format!("{}.y", j.name),
                        true,
                        &j.limit_y,
                        j.travel_y,
                    );
                }
                "pin_slot" => {
                    push_var(&mut vars, j.name.clone(), true, &j.limit, j.angle);
                    push_var(
                        &mut vars,
                        format!("{}.x", j.name),
                        false,
                        &j.limit_x,
                        j.travel_x,
                    );
                }
                _ => {}
            }
        } else if j.kind == "pin_slot" && !j.explicit_at_x {
            // Unpinned pin_slot slide DOF solves automatically under a loop closure.
            push_var(
                &mut vars,
                format!("{}.x", j.name),
                false,
                &j.limit_x,
                j.travel_x,
            );
        }
    }

    vars
}

/// Choose at most one earliest-declared `free: true` driver coordinate to hold at its `at:`
/// seed for an unpinned connected component of closures.
fn held_driver_for_component(
    plan: &Plan,
    comp_joints: &BTreeSet<String>,
    vars: &[PassiveVar],
    explicit_overrides: &BTreeMap<String, f64>,
) -> Option<String> {
    let any_pinned = comp_joints.iter().any(|jname| {
        explicit_overrides.contains_key(jname)
            || explicit_overrides.contains_key(&format!("{jname}.x"))
            || explicit_overrides.contains_key(&format!("{jname}.y"))
            || explicit_overrides.contains_key(&format!("{jname}.z"))
            || plan.joints.iter().any(|j| {
                &j.name == jname
                    && (!j.free || j.follower.is_some())
                    && matches!(
                        j.kind,
                        "revolute" | "prismatic" | "cylindrical" | "planar" | "pin_slot"
                    )
            })
    });
    if any_pinned {
        return None;
    }
    let free_vars: Vec<&PassiveVar> = vars.iter().filter(|v| v.is_free_joint).collect();
    if free_vars.len() >= 2 {
        free_vars
            .iter()
            .min_by_key(|v| v.joint_order)
            .map(|v| v.coord.clone())
    } else {
        None
    }
}

/// Return joint coordinates that are passively solved by loop closures (excluding any
/// single earliest-declared free driver held per unpinned connected component), so
/// automatic `sweep_steps` sweeps drivers instead of overriding passive coordinates.
pub(super) fn passive_loop_coordinates(plan: &Plan, steps: &[PlacementStep]) -> BTreeSet<String> {
    let mut passive = BTreeSet::new();
    let empty = BTreeMap::new();
    for comp in closure_components(plan, steps) {
        let vars = collect_passive_vars_for_joints(plan, &comp.joints, &empty);
        let held = held_driver_for_component(plan, &comp.joints, &vars, &empty);
        for var in vars {
            if held.as_deref() != Some(var.coord.as_str()) {
                passive.insert(var.coord);
            }
        }
    }
    passive
}

fn closure_residuals_for(rels: &[&Relationship], frames: &Frames) -> Result<Vec<f64>> {
    let mut r = Vec::new();
    for rel in rels {
        match rel {
            Relationship::Revolute { a, b, same_way } => {
                let Some(fa) = frames.get(a) else {
                    return Err(Error::model(format!("missing frame {a}")));
                };
                let Some(fb) = frames.get(b) else {
                    return Err(Error::model(format!("missing frame {b}")));
                };
                let d = v(fa.origin) - v(fb.origin);
                r.push(d.x);
                r.push(d.y);
                r.push(d.z);
                let za = v(fa.z).unit().unwrap_or(v(fa.z));
                let zb = v(fb.z).unit().unwrap_or(v(fb.z));
                let sign = if *same_way { 1.0 } else { -1.0 };
                let dz = (za - zb * sign) * ROT_WEIGHT_MM;
                r.push(dz.x);
                r.push(dz.y);
                r.push(dz.z);
            }
            Relationship::PinSlot {
                slot,
                pin,
                same_way,
            } => {
                let Some(fa) = frames.get(slot) else {
                    return Err(Error::model(format!("missing frame {slot}")));
                };
                let Some(fb) = frames.get(pin) else {
                    return Err(Error::model(format!("missing frame {pin}")));
                };
                let xa = v(fa.x).unit().unwrap_or(v(fa.x));
                let za = v(fa.z).unit().unwrap_or(v(fa.z));
                let ya = za.cross(xa);
                let delta = v(fb.origin) - v(fa.origin);
                r.push(delta.dot(ya));
                let zb = v(fb.z).unit().unwrap_or(v(fb.z));
                let sign = if *same_way { 1.0 } else { -1.0 };
                let dz = (zb - za * sign) * ROT_WEIGHT_MM;
                r.push(dz.x);
                r.push(dz.y);
                r.push(dz.z);
            }
            _ => {}
        }
    }
    Ok(r)
}

fn norm2(r: &[f64]) -> f64 {
    r.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// Small dense linear solver `A * x = b` via Gaussian elimination with partial pivoting.
fn solve_linear(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let mut pivot_row = col;
        let mut pivot_abs = a[col][col].abs();
        for (row, a_row) in a.iter().enumerate().skip(col + 1) {
            let v = a_row[col].abs();
            if v > pivot_abs {
                pivot_abs = v;
                pivot_row = row;
            }
        }
        if !pivot_abs.is_finite() || pivot_abs < 1e-15 {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let diag = a[col][col];
        let (top, bot) = a.split_at_mut(col + 1);
        let pivot_row_vals = &top[col];
        for (row_idx, row_vals) in bot.iter_mut().enumerate() {
            let row = col + 1 + row_idx;
            let factor = row_vals[col] / diag;
            row_vals[col] = 0.0;
            for (dst, &src) in row_vals[col + 1..]
                .iter_mut()
                .zip(&pivot_row_vals[col + 1..])
            {
                *dst -= factor * src;
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let mut sum = b[row];
        for k in (row + 1)..n {
            sum -= a[row][k] * x[k];
        }
        let val = sum / a[row][row];
        if !val.is_finite() {
            return None;
        }
        x[row] = val;
    }
    Some(x)
}

#[allow(clippy::too_many_arguments)]
fn run_lm(
    plan: &Plan,
    steps: &[PlacementStep],
    step_local_frames: &StepLocalFrames,
    comp_rels: &[&Relationship],
    base_overrides: &BTreeMap<String, f64>,
    active_vars: &[&PassiveVar],
    seed: &[f64],
    pose_label: Option<&str>,
    span: Option<usize>,
) -> Result<(Vec<f64>, f64)> {
    let n = active_vars.len();
    let mut x: Vec<f64> = seed
        .iter()
        .zip(active_vars)
        .map(|(&s, var)| s.clamp(var.lo, var.hi))
        .collect();

    let eval_r = |xv: &[f64]| -> Result<Vec<f64>> {
        let mut ov = base_overrides.clone();
        for (var, &val) in active_vars.iter().zip(xv) {
            ov.insert(var.coord.clone(), val);
        }
        let resolved = resolve_joint_coordinates(&plan.joints, &ov, pose_label, span)?;
        let frames = compute_frames_only(plan, steps, step_local_frames, &resolved)?;
        closure_residuals_for(comp_rels, &frames)
    };

    let mut r = eval_r(&x)?;
    let mut err = norm2(&r);
    if !err.is_finite() || err <= SOLVER_RESIDUAL_TOL {
        return Ok((x, err));
    }

    let m = r.len();
    let mut lambda = 1e-4_f64;

    for _iter in 0..MAX_LM_ITERS {
        if err <= SOLVER_RESIDUAL_TOL {
            break;
        }
        // Build m × n Jacobian via central (or bounded one-sided) finite differences.
        // Fall back gracefully if one side violates a follower/screw limit.
        let mut jac = vec![vec![0.0_f64; n]; m];
        for j in 0..n {
            let var = active_vars[j];
            let h = 1e-6_f64.min(0.25 * (var.hi - var.lo));
            if h <= 1e-12 {
                continue;
            }
            let can_plus = x[j] + h <= var.hi;
            let can_minus = x[j] - h >= var.lo;
            let rp_opt = if can_plus {
                let mut xp = x.clone();
                xp[j] += h;
                eval_r(&xp).ok()
            } else {
                None
            };
            let rm_opt = if can_minus {
                let mut xm = x.clone();
                xm[j] -= h;
                eval_r(&xm).ok()
            } else {
                None
            };
            match (rp_opt, rm_opt) {
                (Some(rp), Some(rm)) => {
                    let inv = 0.5 / h;
                    for i in 0..m {
                        jac[i][j] = (rp[i] - rm[i]) * inv;
                    }
                }
                (Some(rp), None) => {
                    let inv = 1.0 / h;
                    for i in 0..m {
                        jac[i][j] = (rp[i] - r[i]) * inv;
                    }
                }
                (None, Some(rm)) => {
                    let inv = 1.0 / h;
                    for i in 0..m {
                        jac[i][j] = (r[i] - rm[i]) * inv;
                    }
                }
                (None, None) => {}
            }
        }

        // Normal equations: H = J^T J, g = -J^T r
        let mut jtj = vec![vec![0.0_f64; n]; n];
        let mut rhs = vec![0.0_f64; n];
        for a in 0..n {
            let mut g = 0.0;
            for i in 0..m {
                g -= jac[i][a] * r[i];
            }
            rhs[a] = g;
            for b in a..n {
                let s: f64 = jac.iter().map(|row| row[a] * row[b]).sum();
                jtj[a][b] = s;
                jtj[b][a] = s;
            }
        }

        let mut accepted = false;
        for _damp_try in 0..10 {
            let mut h_mat = jtj.clone();
            for (k, row) in h_mat.iter_mut().enumerate() {
                let scale = row[k].max(1e-6);
                row[k] += lambda * scale;
            }
            if let Some(mut dx) = solve_linear(h_mat, rhs.clone()) {
                let max_dx = dx.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                if max_dx > MAX_STEP_PER_ITER {
                    let s = MAX_STEP_PER_ITER / max_dx;
                    for v in &mut dx {
                        *v *= s;
                    }
                }
                let x_trial: Vec<f64> = x
                    .iter()
                    .zip(&dx)
                    .zip(active_vars)
                    .map(|((&xi, &dxi), var)| (xi + dxi).clamp(var.lo, var.hi))
                    .collect();
                if let Ok(r_trial) = eval_r(&x_trial) {
                    let err_trial = norm2(&r_trial);
                    if err_trial.is_finite() && err_trial < err {
                        let step_norm = x_trial
                            .iter()
                            .zip(&x)
                            .map(|(a, b)| (a - b) * (a - b))
                            .sum::<f64>()
                            .sqrt();
                        x = x_trial;
                        r = r_trial;
                        err = err_trial;
                        lambda = (lambda * 0.3).max(1e-12);
                        accepted = true;
                        if step_norm < 1e-14 && err <= 1e-10 {
                            return Ok((x, err));
                        }
                        break;
                    }
                }
            }
            lambda *= 5.0;
            if lambda > 1e12 {
                break;
            }
        }
        if !accepted {
            break;
        }
    }

    Ok((x, err))
}

/// Solve passive joint coordinates for all `close = revolute` and `close = pin_slot`
/// constraints in `plan` (partitioned into independent connected components), returning
/// the converged `JointPose` map and passive coordinate values for sweep warm-starting.
#[allow(clippy::too_many_arguments)]
pub(super) fn solve_loop_closures(
    plan: &Plan,
    steps: &[PlacementStep],
    step_local_frames: &StepLocalFrames,
    explicit_overrides: &BTreeMap<String, f64>,
    passive_warm_seed: Option<&BTreeMap<String, f64>>,
    pose_label: Option<&str>,
    span: Option<usize>,
) -> Result<(BTreeMap<String, JointPose>, BTreeMap<String, f64>)> {
    let base_resolved =
        resolve_joint_coordinates(&plan.joints, explicit_overrides, pose_label, span)?;
    let components = closure_components(plan, steps);
    if components.is_empty() {
        return Ok((base_resolved, BTreeMap::new()));
    }

    let mut accumulated_ov = explicit_overrides.clone();
    let mut accumulated_passive = BTreeMap::new();

    for comp in components {
        let cur_resolved =
            resolve_joint_coordinates(&plan.joints, &accumulated_ov, pose_label, span)?;
        let init_frames = compute_frames_only(plan, steps, step_local_frames, &cur_resolved)?;
        let Ok(init_res) = closure_residuals_for(&comp.rels, &init_frames) else {
            // Missing frame: skip this component so `verify_*` emits the canonical located error.
            continue;
        };
        let init_err = norm2(&init_res);
        if init_err <= SOLVER_RESIDUAL_TOL {
            continue;
        }

        let vars = collect_passive_vars_for_joints(plan, &comp.joints, explicit_overrides);
        if vars.is_empty() {
            continue;
        }

        let held_driver = held_driver_for_component(plan, &comp.joints, &vars, explicit_overrides);

        let try_subset = |active: &[&PassiveVar], use_warm: bool| -> Result<(Vec<f64>, f64)> {
            let seed: Vec<f64> = active
                .iter()
                .map(|var| {
                    if use_warm {
                        passive_warm_seed
                            .and_then(|m| m.get(&var.coord).copied())
                            .unwrap_or(var.default_val)
                    } else {
                        var.default_val
                    }
                })
                .collect();
            run_lm(
                plan,
                steps,
                step_local_frames,
                &comp.rels,
                &accumulated_ov,
                active,
                &seed,
                pose_label,
                span,
            )
        };

        let all_refs: Vec<&PassiveVar> = vars.iter().collect();
        let reduced_refs: Vec<&PassiveVar> = vars
            .iter()
            .filter(|var| held_driver.as_deref() != Some(var.coord.as_str()))
            .collect();

        let mut comp_best_err = init_err;
        let mut comp_best_passive: BTreeMap<String, f64> = BTreeMap::new();

        let update_best = |active: &[&PassiveVar],
                           sol: Vec<f64>,
                           err: f64,
                           best_err: &mut f64,
                           best_passive: &mut BTreeMap<String, f64>| {
            if err < *best_err {
                *best_err = err;
                best_passive.clear();
                for (var, val) in active.iter().zip(sol) {
                    best_passive.insert(var.coord.clone(), val);
                }
            }
        };

        // Attempt 1: reduced set (holding at most one root-most free driver for this connected
        // component), warm-started if available.
        if !reduced_refs.is_empty() && reduced_refs.len() < all_refs.len() {
            if passive_warm_seed.is_some() {
                let (sol, err) = try_subset(&reduced_refs, true)?;
                update_best(
                    &reduced_refs,
                    sol,
                    err,
                    &mut comp_best_err,
                    &mut comp_best_passive,
                );
            }
            if comp_best_err > SOLVER_RESIDUAL_TOL {
                let (sol, err) = try_subset(&reduced_refs, false)?;
                update_best(
                    &reduced_refs,
                    sol,
                    err,
                    &mut comp_best_err,
                    &mut comp_best_passive,
                );
            }
        }

        // Attempt 2: full passive variable set for this connected component.
        if comp_best_err > SOLVER_RESIDUAL_TOL {
            if passive_warm_seed.is_some() {
                let (sol, err) = try_subset(&all_refs, true)?;
                update_best(
                    &all_refs,
                    sol,
                    err,
                    &mut comp_best_err,
                    &mut comp_best_passive,
                );
            }
            if comp_best_err > SOLVER_RESIDUAL_TOL {
                let (sol, err) = try_subset(&all_refs, false)?;
                update_best(
                    &all_refs,
                    sol,
                    err,
                    &mut comp_best_err,
                    &mut comp_best_passive,
                );
            }
        }

        for (k, v) in comp_best_passive {
            accumulated_ov.insert(k.clone(), v);
            accumulated_passive.insert(k, v);
        }
    }

    let final_resolved =
        resolve_joint_coordinates(&plan.joints, &accumulated_ov, pose_label, span)?;
    Ok((final_resolved, accumulated_passive))
}

/// Verify all `close = revolute(...)` constraints on the placed frames.
pub(super) fn verify_revolute_closures(
    relationships: &BTreeMap<String, Relationship>,
    relationship_spans: &BTreeMap<String, usize>,
    frames: &Frames,
) -> Result<()> {
    for (name, rel) in relationships {
        let Relationship::Revolute { a, b, same_way } = rel else {
            continue;
        };
        let rel_span = relationship_spans.get(name).copied();
        let fa = frames.get(a).ok_or_else(|| {
            Error::model(format!("revolute closure '{name}': missing frame {a}"))
                .with_byte_opt(rel_span)
        })?;
        let fb = frames.get(b).ok_or_else(|| {
            Error::model(format!("revolute closure '{name}': missing frame {b}"))
                .with_byte_opt(rel_span)
        })?;
        if let (Some((ca, _)), Some((cb, _))) = (a.rsplit_once('.'), b.rsplit_once('.'))
            && ca == cb
        {
            return Err(Error::model(format!(
                "revolute closure '{name}' requires separate components"
            ))
            .with_byte_opt(rel_span));
        }
        let gap = (v(fa.origin) - v(fb.origin)).norm();
        let za = v(fa.z).unit().unwrap_or(v(fa.z));
        let zb = v(fb.z).unit().unwrap_or(v(fb.z));
        let dot = za.dot(zb);
        let target_dot = if *same_way { 1.0 } else { -1.0 };
        let axis_ok = if *same_way {
            dot >= 1.0 - REVOLUTE_AXIS_DOT_TOL
        } else {
            dot <= -1.0 + REVOLUTE_AXIS_DOT_TOL
        };
        if !gap.is_finite() || gap > REVOLUTE_ORIGIN_TOL_MM || !dot.is_finite() || !axis_ok {
            return Err(Error::model(format!(
                "revolute closure '{name}' did not close: origin gap {gap:.6} mm (tolerance {REVOLUTE_ORIGIN_TOL_MM} mm), z-axis dot {dot:.6} (expected {target_dot:.0})"
            ))
            .with_byte_opt(rel_span));
        }
    }
    Ok(())
}
