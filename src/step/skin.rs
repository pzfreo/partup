//! Smooth clamped not-a-knot B-spline surface interpolation for non-planar
//! `skin(...)` sheets and `cut(surface: ..., toward: ...)` cutters (#53).

use springrep::geom::NurbsSurface;
use springrep::math::Vec3;
use springrep::sew::Piece;
use springrep::topo::{Brep, FaceName};
use springrep::{check, measure, sheet, tol};

use super::StepResult;
use super::circular_loft::{DenseLu, bspline_basis, not_a_knot_vector};

const MAX_GRID_AXIS: usize = 256;
const MAX_GRID_POINTS: usize = 16_384;

struct FittedGrid {
    deg_u: usize,
    deg_v: usize,
    u_knots: Vec<f64>,
    v_knots: Vec<f64>,
    nu: usize,
    nv: usize,
    net: Vec<Vec3>,
    surface: NurbsSurface,
}

fn mirror_knots(knots: &[f64]) -> Vec<f64> {
    let lo = knots[0];
    let hi = knots[knots.len() - 1];
    knots.iter().rev().map(|&k| lo + hi - k).collect()
}

fn collocation_lu(degree: usize, knots: &[f64], params: &[f64]) -> StepResult<DenseLu> {
    let n = params.len();
    let mut mat = vec![0.0; n * n];
    for (row, &t) in params.iter().enumerate() {
        let basis = bspline_basis(degree, knots, t);
        for (col, &val) in basis.iter().enumerate() {
            mat[row * n + col] = val;
        }
    }
    DenseLu::factor(mat, n).ok_or_else(|| "singular surface interpolation grid".into())
}

fn vec3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn averaged_chord_params(rows: &[Vec<[f64; 3]>]) -> (Vec<f64>, Vec<f64>) {
    let nv = rows.len();
    let nu = rows[0].len();
    let mut u_params = vec![0.0; nu];
    for row in rows {
        let mut acc = vec![0.0; nu];
        for j in 1..nu {
            acc[j] = acc[j - 1] + (vec3(row[j]) - vec3(row[j - 1])).norm();
        }
        let total = acc[nu - 1];
        if total > tol::LINEAR {
            for j in 1..nu {
                u_params[j] += acc[j] / total;
            }
        }
    }
    for v in &mut u_params {
        *v /= nv as f64;
    }
    u_params[0] = 0.0;
    u_params[nu - 1] = 1.0;

    let mut v_params = vec![0.0; nv];
    let mut acc = vec![0.0; nv];
    for j in 0..nu {
        acc[0] = 0.0;
        for (i, pair) in rows.windows(2).enumerate() {
            acc[i + 1] = acc[i] + (vec3(pair[1][j]) - vec3(pair[0][j])).norm();
        }
        let total = acc[nv - 1];
        if total > tol::LINEAR {
            for (vp, &a) in v_params.iter_mut().zip(&acc).skip(1) {
                *vp += a / total;
            }
        }
    }
    for v in &mut v_params {
        *v /= nu as f64;
    }
    v_params[0] = 0.0;
    v_params[nv - 1] = 1.0;

    (u_params, v_params)
}

fn fit_grid_with_params(
    rows: &[Vec<[f64; 3]>],
    u_params: &[f64],
    v_params: &[f64],
) -> StepResult<FittedGrid> {
    let nv = rows.len();
    let nu = rows[0].len();
    if u_params.windows(2).any(|w| w[1] - w[0] <= 1e-12)
        || v_params.windows(2).any(|w| w[1] - w[0] <= 1e-12)
    {
        return Err("surface grid stations must advance".into());
    }
    let (deg_u, u_knots) = not_a_knot_vector(u_params);
    let (deg_v, v_knots) = not_a_knot_vector(v_params);
    let lu_u = collocation_lu(deg_u, &u_knots, u_params)?;
    let lu_v = collocation_lu(deg_v, &v_knots, v_params)?;

    let mut row_ctrl = Vec::with_capacity(nv);
    for row in rows {
        let pts: Vec<Vec3> = row.iter().copied().map(vec3).collect();
        row_ctrl.push(lu_u.solve_vec3(&pts));
    }
    let mut net = vec![Vec3::ZERO; nu * nv];
    let mut col_buf = vec![Vec3::ZERO; nv];
    for iu in 0..nu {
        for iv in 0..nv {
            col_buf[iv] = row_ctrl[iv][iu];
        }
        let solved = lu_v.solve_vec3(&col_buf);
        for iv in 0..nv {
            net[iu * nv + iv] = solved[iv];
        }
    }

    let surface = NurbsSurface::new(
        (deg_u, deg_v),
        (u_knots.clone(), v_knots.clone()),
        (nu, nv),
        net.clone(),
        None,
    )?;

    // Verify exact interpolation at every supplied sample point.
    for (iv, &v) in v_params.iter().enumerate() {
        for (iu, &u) in u_params.iter().enumerate() {
            let eval = surface.eval(u, v);
            let target = vec3(rows[iv][iu]);
            if eval.dist(target) > 1e-8 {
                return Err("surface grid interpolation residual exceeded tolerance".into());
            }
        }
    }

    // Verify non-degenerate normals without local folding across every cell.
    let su_steps = ((nu - 1) * 3).min(64).max(nu - 1);
    let sv_steps = ((nv - 1) * 3).min(64).max(nv - 1);
    let mut normals = Vec::with_capacity((su_steps + 1) * (sv_steps + 1));
    let mut max_norm = 0.0_f64;
    let mut raw_norms = Vec::with_capacity((su_steps + 1) * (sv_steps + 1));
    for iv in 0..=sv_steps {
        let v = iv as f64 / sv_steps as f64;
        for iu in 0..=su_steps {
            let u = iu as f64 / su_steps as f64;
            let (_, du, dv) = surface.d1(u, v);
            let cross = du.cross(dv);
            let nlen = cross.norm();
            if !nlen.is_finite() || nlen <= tol::LINEAR * tol::LINEAR {
                return Err("degenerate surface grid normal".into());
            }
            max_norm = max_norm.max(nlen);
            raw_norms.push(nlen);
            normals.push(cross * (1.0 / nlen));
        }
    }
    if raw_norms.iter().any(|&n| n < max_norm * 1e-6) {
        return Err("degenerate surface grid normal".into());
    }
    let stride = su_steps + 1;
    for iv in 0..=sv_steps {
        for iu in 0..=su_steps {
            let n = normals[iv * stride + iu];
            if iu < su_steps && n.dot(normals[iv * stride + iu + 1]) <= 0.0 {
                return Err("surface grid folds over itself".into());
            }
            if iv < sv_steps && n.dot(normals[(iv + 1) * stride + iu]) <= 0.0 {
                return Err("surface grid folds over itself".into());
            }
        }
    }

    Ok(FittedGrid {
        deg_u,
        deg_v,
        u_knots,
        v_knots,
        nu,
        nv,
        net,
        surface,
    })
}

/// Fit a clamped not-a-knot tensor-product B-spline surface through a rectangular
/// `m × n` point grid (`rows[iv][iu]`). `u` follows the inner index (`iu`) and `v`
/// follows the outer index (`iv`), so `∂S/∂u × ∂S/∂v` matches `inner × outer`.
fn fit_grid(rows: &[Vec<[f64; 3]>]) -> StepResult<FittedGrid> {
    let nv = rows.len();
    let nu = rows.first().map_or(0, Vec::len);
    if nv < 2 || nu < 2 || rows.iter().any(|r| r.len() != nu) {
        return Err("invalid surface grid".into());
    }
    if nv > MAX_GRID_AXIS || nu > MAX_GRID_AXIS || nv * nu > MAX_GRID_POINTS {
        return Err("surface grid exceeds size limit".into());
    }
    for row in rows {
        for p in row {
            if !p.iter().all(|c| c.is_finite()) {
                return Err("non-finite surface grid point".into());
            }
        }
    }
    // Reject duplicate adjacent stations and sharp 180-degree fold-backs along rows or columns.
    for row in rows {
        let mut prev_dir: Option<Vec3> = None;
        for w in row.windows(2) {
            let d = vec3(w[1]) - vec3(w[0]);
            let len = d.norm();
            if len <= tol::LINEAR {
                return Err("surface grid stations must advance".into());
            }
            let dir = d * (1.0 / len);
            if let Some(prev) = prev_dir
                && prev.dot(dir) <= -0.95
            {
                return Err("surface grid folds back along row".into());
            }
            prev_dir = Some(dir);
        }
    }
    for iu in 0..nu {
        let mut prev_dir: Option<Vec3> = None;
        for pair in rows.windows(2) {
            let d = vec3(pair[1][iu]) - vec3(pair[0][iu]);
            let len = d.norm();
            if len <= tol::LINEAR {
                return Err("surface grid stations must advance".into());
            }
            let dir = d * (1.0 / len);
            if let Some(prev) = prev_dir
                && prev.dot(dir) <= -0.95
            {
                return Err("surface grid folds back along column".into());
            }
            prev_dir = Some(dir);
        }
    }

    // Prefer uniform parameterization first so uniform `plot` polynomial graphs up to
    // degree 3 are reproduced identically; fall back to averaged chord-length parameters
    // when strongly unequal sample spacing creates a vanishing end derivative.
    let u_uniform: Vec<f64> = (0..nu).map(|j| j as f64 / (nu - 1) as f64).collect();
    let v_uniform: Vec<f64> = (0..nv).map(|i| i as f64 / (nv - 1) as f64).collect();
    fit_grid_with_params(rows, &u_uniform, &v_uniform).or_else(|_| {
        let (u_chord, v_chord) = averaged_chord_params(rows);
        fit_grid_with_params(rows, &u_chord, &v_chord)
    })
}

/// Build a thickened solid from a curved rectangular point grid.
pub(super) fn build_skin(
    rows: &[Vec<[f64; 3]>],
    thick_front: f64,
    thick_back: f64,
    feature: &str,
) -> StepResult<Brep> {
    let fitted = fit_grid(rows)?;
    let piece = Piece::whole(fitted.surface, FaceName::SIDE)?;
    let sheet_body = sheet::from_piece(&piece, feature)?;
    let solid = if thick_front > tol::LINEAR && thick_back > tol::LINEAR {
        // Offset to `-back` and thicken in one pass by `front + back` to avoid a
        // mid-surface Boolean seam on curved NURBS sheets.
        sheet::offset(&sheet_body, -thick_back, feature)
            .and_then(|shifted| {
                sheet::thicken(
                    &shifted,
                    thick_front + thick_back,
                    0.0,
                    sheet::Corners::Sharp,
                    feature,
                )
            })
            .or_else(|_| {
                sheet::thicken(
                    &sheet_body,
                    thick_front,
                    thick_back,
                    sheet::Corners::Sharp,
                    feature,
                )
            })?
    } else {
        sheet::thicken(
            &sheet_body,
            thick_front,
            thick_back,
            sheet::Corners::Sharp,
            feature,
        )?
    };
    let vol = measure::volume(&solid);
    if solid.solid_ids().count() != 1
        || !check::check(&solid).is_empty()
        || !vol.is_finite()
        || vol <= 0.0
    {
        return Err("curved skin thickening produced invalid solid".into());
    }
    Ok(solid)
}

fn ruled_side(deg: usize, knots: Vec<f64>, rail: &[Vec3], shift: Vec3) -> StepResult<Piece> {
    let ns = rail.len();
    let mut net = Vec::with_capacity(ns * 2);
    for &p in rail {
        net.push(p);
        net.push(p + shift);
    }
    let surf = NurbsSurface::new(
        (deg, 1),
        (knots, vec![0.0, 0.0, 1.0, 1.0]),
        (ns, 2),
        net,
        None,
    )?;
    Ok(Piece::whole(surf, FaceName::SIDE)?)
}

/// Build a closed watertight cutter solid extending from the interpolated curved
/// surface strictly along `toward` past the target stock's bounding box.
pub(super) fn build_surface_cut(
    rows: &[Vec<[f64; 3]>],
    toward: [f64; 3],
    target: &Brep,
    feature: &str,
) -> StepResult<Brep> {
    let dir = vec3(toward).unit().ok_or("invalid surface cut direction")?;
    let initial = fit_grid(rows)?;

    // Check consistent normal orientation against `toward` across the full surface.
    let su_steps = ((initial.nu - 1) * 4).min(64).max(initial.nu - 1);
    let sv_steps = ((initial.nv - 1) * 4).min(64).max(initial.nv - 1);
    let mut sign: Option<bool> = None;
    for iv in 0..=sv_steps {
        let v = iv as f64 / sv_steps as f64;
        for iu in 0..=su_steps {
            let u = iu as f64 / su_steps as f64;
            let (_, du, dv) = initial.surface.d1(u, v);
            let n = du.cross(dv).unit().ok_or("degenerate surface cut normal")?;
            let dot = n.dot(dir);
            if dot.abs() <= tol::ANGULAR {
                return Err("surface cut direction is tangent to the surface".into());
            }
            let pos = dot > 0.0;
            if let Some(prev) = sign
                && prev != pos
            {
                return Err("surface cut turns back against cut direction".into());
            }
            sign = Some(pos);
        }
    }

    // Orient the fitted control net so `S_u × S_v` points strictly along `+dir`,
    // reusing `initial` directly without a redundant LU solve when flipped.
    let nu = initial.nu;
    let nv = initial.nv;
    let (deg_u, deg_v, u_knots, v_knots, net) = if sign == Some(false) {
        let mut flipped_net = vec![Vec3::ZERO; nu * nv];
        for iu in 0..nu {
            for iv in 0..nv {
                flipped_net[iu * nv + iv] = initial.net[(nu - 1 - iu) * nv + iv];
            }
        }
        (
            initial.deg_u,
            initial.deg_v,
            mirror_knots(&initial.u_knots),
            initial.v_knots,
            flipped_net,
        )
    } else {
        (
            initial.deg_u,
            initial.deg_v,
            initial.u_knots,
            initial.v_knots,
            initial.net,
        )
    };

    // Determine extrusion height extending cleanly past the entire stock along `+dir`.
    let bb = super::hull_bbox(target);
    let mut max_stock_proj = f64::NEG_INFINITY;
    for &x in &[bb.min.x, bb.max.x] {
        for &y in &[bb.min.y, bb.max.y] {
            for &z in &[bb.min.z, bb.max.z] {
                max_stock_proj = max_stock_proj.max(Vec3::new(x, y, z).dot(dir));
            }
        }
    }
    let min_surf_proj = net.iter().map(|p| p.dot(dir)).fold(f64::INFINITY, f64::min);
    let diag = (bb.max - bb.min).norm().max(1.0);
    let height = (max_stock_proj - min_surf_proj).max(0.0) + diag + 2.0;
    let shift = dir * height;

    // Bottom cutting face: flip `u` so outward normal points along `-dir`.
    let mut bot_net = vec![Vec3::ZERO; nu * nv];
    for iu in 0..nu {
        for iv in 0..nv {
            bot_net[iu * nv + iv] = net[(nu - 1 - iu) * nv + iv];
        }
    }
    let bot_surf = NurbsSurface::new(
        (deg_u, deg_v),
        (mirror_knots(&u_knots), v_knots.clone()),
        (nu, nv),
        bot_net,
        None,
    )?;
    let bot_piece = Piece::whole(bot_surf, FaceName::START)?;

    // Top face: `S(u, v) + shift`, outward normal along `+dir`.
    let top_net: Vec<Vec3> = net.iter().map(|&p| p + shift).collect();
    let top_surf = NurbsSurface::new(
        (deg_u, deg_v),
        (u_knots.clone(), v_knots.clone()),
        (nu, nv),
        top_net,
        None,
    )?;
    let top_piece = Piece::whole(top_surf, FaceName::END)?;

    // Four ruled side faces oriented outward around the right-handed `(S_u, S_v, shift)` prism.
    let rail_v0: Vec<Vec3> = (0..nu).map(|iu| net[iu * nv]).collect();
    let rail_u1: Vec<Vec3> = (0..nv).map(|iv| net[(nu - 1) * nv + iv]).collect();
    let rail_v1: Vec<Vec3> = (0..nu).rev().map(|iu| net[iu * nv + (nv - 1)]).collect();
    let rail_u0: Vec<Vec3> = (0..nv).rev().map(|iv| net[iv]).collect();

    let pieces = vec![
        bot_piece,
        top_piece,
        ruled_side(deg_u, u_knots.clone(), &rail_v0, shift)?,
        ruled_side(deg_v, v_knots.clone(), &rail_u1, shift)?,
        ruled_side(deg_u, mirror_knots(&u_knots), &rail_v1, shift)?,
        ruled_side(deg_v, mirror_knots(&v_knots), &rail_u0, shift)?,
    ];

    let cutter = springrep::sew::sew(&pieces, tol::LINEAR, feature)?;
    let vol = measure::volume(&cutter);
    if cutter.solid_ids().count() != 1
        || !check::check(&cutter).is_empty()
        || !vol.is_finite()
        || vol <= 0.0
    {
        return Err("curved surface cut produced invalid tool solid".into());
    }
    Ok(cutter)
}
