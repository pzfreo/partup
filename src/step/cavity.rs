//! Keep a cylindrical cavity and its tangent wall on separate closed shells.
use super::*;
use springrep::geom::Curve;

fn same_inward_cylinder(a: &springrep::topo::Face, c: &springrep::topo::Face) -> bool {
    if !a.reversed || !c.reversed {
        return false;
    }
    let (Surface::Cylinder(ca), Surface::Cylinder(cc)) = (&a.surface, &c.surface) else {
        return false;
    };
    let (Some(za), Some(zc)) = (ca.frame.z.unit(), cc.frame.z.unit()) else {
        return false;
    };
    let delta = cc.frame.origin - ca.frame.origin;
    (ca.radius - cc.radius).abs() <= springrep::tol::LINEAR
        && za.cross(zc).norm() <= springrep::tol::ANGULAR
        && delta.cross(za).norm() <= springrep::tol::LINEAR
        && delta.cross(zc).norm() <= springrep::tol::LINEAR
}

// A planar inner bound with two straight edges backtracking between
// the same vertices has no interior. To reconstruct it, every such slit must meet
// the same inward cylinder (possibly split across multiple face IDs when tangent
// to several planar walls). A cut opening through the wall has a real boundary.
fn slit(b: &Brep, require_cylinder: bool) -> bool {
    let mut found = false;
    let mut first_cyl: Option<springrep::topo::FaceId> = None;
    for id in b.face_ids() {
        let wall = b.face(id);
        if !matches!(wall.surface, Surface::Plane(_)) {
            continue;
        }
        for &l in wall.loops.iter().skip(1) {
            let &[a, c] = b.lp(l).coedges.as_slice() else {
                continue;
            };
            if b.coedge_start(a) != b.coedge_end(c)
                || b.coedge_end(a) != b.coedge_start(c)
                || ![a, c]
                    .iter()
                    .all(|&e| matches!(b.edge(b.coedge(e).edge).curve, Some(Curve::Line(_))))
            {
                continue;
            }
            if !require_cylinder {
                return true;
            }
            let (Some(x), Some(y)) = (b.partner(a), b.partner(c)) else {
                return false;
            };
            let fx_id = b.coedge_face(x);
            let fy_id = b.coedge_face(y);
            if fx_id == fy_id {
                let fx = b.face(fx_id);
                if !(fx.reversed && matches!(fx.surface, Surface::Cylinder(_))) {
                    return false;
                }
            } else if !same_inward_cylinder(b.face(fx_id), b.face(fy_id)) {
                return false;
            }
            if let Some(prev) = first_cyl {
                if prev != fx_id && !same_inward_cylinder(b.face(prev), b.face(fx_id)) {
                    return false;
                }
            } else {
                first_cyl = Some(fx_id);
            }
            found = true;
        }
    }
    found
}

pub(super) fn write(m: &Model, result: &Brep) -> StepResult<Option<String>> {
    if !slit(result, true) {
        return Ok(None);
    }
    let (mut stock, tool) = match m.following.as_slice() {
        [Operation::Sweep(cut)] if cut.op == Boolean::Cut => {
            let stock = sweep(&m.first, m.hole.as_ref(), None)?;
            let tool = sweep(cut, None, Some(&stock))?;
            (stock, tool)
        }
        [
            Operation::CutTool {
                name,
                tool,
                pose,
                op: Boolean::Cut,
            },
        ] => {
            let stock = sweep(&m.first, m.hole.as_ref(), None)?;
            let mut cutter = imported(tool, name)?;
            if let Some(f) = pose {
                attach(&mut cutter, f)?;
            }
            (stock, cutter)
        }
        [
            Operation::Sweep(tool),
            Operation::Combine {
                left,
                right,
                op: Boolean::Cut,
                ..
            },
        ] if left == &m.first.feature
            && right == &tool.feature
            && tool.op == Boolean::Add
            && tool.support.is_none() =>
        {
            let stock = sweep(&m.first, m.hole.as_ref(), None)?;
            let cutter = sweep(tool, None, Some(&stock))?;
            (stock, cutter)
        }
        _ => return Ok(None),
    };
    // Require a convex polyhedron and one complete capped cylinder. Check
    // the support of both end disks against every outward half-space.
    let mut disks = Vec::new();
    for id in tool.face_ids() {
        match &tool.face(id).surface {
            Surface::Plane(_) => {
                let [l] = tool.face(id).loops.as_slice() else {
                    return Ok(None);
                };
                let [edge] = tool.lp(*l).coedges.as_slice() else {
                    return Ok(None);
                };
                let Some(Curve::Circle(circle)) = &tool.edge(tool.coedge(*edge).edge).curve else {
                    return Ok(None);
                };
                disks.push(circle.frame.origin);
            }
            Surface::Cylinder(_) => (),
            _ => return Ok(None),
        }
    }
    let Some(cylinder) = tool.face_ids().find_map(|i| match &tool.face(i).surface {
        Surface::Cylinder(c) => Some(c),
        _ => None,
    }) else {
        return Ok(None);
    };
    if disks.len() != 2 || tool.face_ids().count() != 3 || stock.solid_ids().count() != 1 {
        return Ok(None);
    }
    let Some(cyl_z) = cylinder.frame.z.unit() else {
        return Ok(None);
    };
    for id in stock.face_ids() {
        let face = stock.face(id);
        let Surface::Plane(p) = &face.surface else {
            return Ok(None);
        };
        let n = util::plane_normal(face, p);
        let distance = |q: Vec3| (q - p.frame.origin).dot(n);
        let cross_norm = n.cross(cyl_z).norm();
        let extent = cylinder.radius * cross_norm;
        // End-cap planes (parallel to cylinder caps) must strictly enclose both end disks;
        // lateral walls may meet the cylinder tangentially along a zero-area generator.
        let cap_parallel =
            cross_norm <= springrep::tol::ANGULAR || extent <= springrep::tol::LINEAR;
        let vertices_enclosed = stock
            .vertex_ids()
            .all(|v| distance(stock.vertex(v).point) <= springrep::tol::LINEAR);
        let disks_enclosed = disks.iter().all(|&q| {
            if cap_parallel {
                distance(q) < -springrep::tol::LINEAR
            } else {
                distance(q) + extent <= springrep::tol::LINEAR
            }
        });
        if !(vertices_enclosed && disks_enclosed) {
            return Ok(None);
        }
    }
    if !springrep::check::check(&stock).is_empty() || !springrep::check::check(&tool).is_empty() {
        return Ok(None);
    }
    // Verify pure zero-area tangent enclosure via fail-closed volume and surface-area conservation.
    let (a_res, v_res) = measure::area_and_volume(result);
    let (a_stock, v_stock) = measure::area_and_volume(&stock);
    let (a_tool, v_tool) = measure::area_and_volume(&tool);
    let diag = measure::bbox(&stock).diagonal() + measure::bbox(&tool).diagonal();
    let vol_ok =
        (v_res - (v_stock - v_tool)).abs() <= springrep::tol::LINEAR * (a_stock + a_tool).max(1.);
    let area_ok = (a_res - (a_stock + a_tool)).abs() <= springrep::tol::LINEAR * diag.max(1.);
    if !(vol_ok && area_ok) {
        return Ok(None);
    }
    stock.append(&tool);
    let text = step::write(&stock, &m.name)?;
    Ok(Some(
        as_void(&text).ok_or("unexpected STEP layout for tangent cavity")?,
    ))
}

// SpringRep exposes append but no public shell constructor. Reuse its
// complete positive shells, changing only the three owning records.
fn as_void(text: &str) -> Option<String> {
    let solids: Vec<_> = text
        .lines()
        .filter_map(|line| {
            let (id, sh) = line.split_once("=MANIFOLD_SOLID_BREP('',")?;
            Some((id, sh.strip_suffix(");")?))
        })
        .collect();
    let &[(a, outer), (b, inner)] = solids.as_slice() else {
        return None;
    };
    let mut out = String::new();
    let mut found = false;
    for line in text.lines() {
        let id = line.split_once('=').map(|v| v.0);
        if id == Some(a) {
            out.push_str(&format!("{a}=BREP_WITH_VOIDS('',{outer},({b}));"));
        } else if id == Some(b) {
            out.push_str(&format!("{b}=ORIENTED_CLOSED_SHELL('',*,{inner},.F.);"));
        } else if line.contains("=ADVANCED_BREP_SHAPE_REPRESENTATION(") {
            let (prefix, suffix) = line.rsplit_once(&format!(",{a},{b}),"))?;
            out.push_str(&format!("{prefix},{a}),{suffix}"));
            found = true;
        } else {
            out.push_str(line)
        }
        out.push('\n');
    }
    found.then_some(out)
}

pub(super) fn has_slit(body: &Brep) -> bool {
    slit(body, false)
}

pub(crate) fn check_bounds(body: &Brep) -> crate::Result<()> {
    if slit(body, false) {
        return Err(crate::Error::export(
            "cannot export a retraced planar inner wire at a non-manifold contact",
        ));
    }
    Ok(())
}
