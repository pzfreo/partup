//! Keep a cylindrical cavity and its tangent wall on separate closed shells.
use super::*;
use springrep::geom::Curve;

// A planar inner bound with two straight edges backtracking between
// the same vertices has no interior. To reconstruct it, both sides must meet the same
// inward cylinder. A cut opening through the wall has a real boundary.
fn slit(b: &Brep, require_cylinder: bool) -> bool {
    b.face_ids().any(|id| {
        let wall = b.face(id);
        matches!(wall.surface, Surface::Plane(_))
            && wall.loops.iter().skip(1).any(|&l| {
                let &[a, c] = b.lp(l).coedges.as_slice() else {
                    return false;
                };
                if b.coedge_start(a) != b.coedge_end(c)
                    || b.coedge_end(a) != b.coedge_start(c)
                    || ![a, c]
                        .iter()
                        .all(|&e| matches!(b.edge(b.coedge(e).edge).curve, Some(Curve::Line(_))))
                {
                    return false;
                }
                if !require_cylinder {
                    return true;
                }
                let (Some(x), Some(y)) = (b.partner(a), b.partner(c)) else {
                    return false;
                };
                let side = b.face(b.coedge_face(x));
                b.coedge_face(x) == b.coedge_face(y)
                    && side.reversed
                    && matches!(side.surface, Surface::Cylinder(_))
            })
    })
}

pub(super) fn write(m: &Model, result: &Brep) -> StepResult<Option<String>> {
    if !slit(result, true) {
        return Ok(None);
    }
    // A named difference refers to the original two tools, not the
    // intermediate additive result of evaluating the second sweep.
    let cut = match m.following.as_slice() {
        [Operation::Sweep(cut)] if cut.op == Boolean::Cut => cut,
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
            tool
        }
        _ => return Ok(None),
    };
    let mut stock = sweep(&m.first, m.hole.as_ref(), None)?;
    let tool = sweep(cut, None, Some(&stock))?;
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
    for id in stock.face_ids() {
        let face = stock.face(id);
        let Surface::Plane(p) = &face.surface else {
            return Ok(None);
        };
        let n = util::plane_normal(face, p);
        let distance = |q: Vec3| (q - p.frame.origin).dot(n);
        let extent = cylinder.radius * n.cross(cylinder.frame.z).norm();
        if stock
            .vertex_ids()
            .any(|v| distance(stock.vertex(v).point) > springrep::tol::LINEAR)
            || disks
                .iter()
                .any(|&q| distance(q) + extent > springrep::tol::LINEAR)
        {
            return Ok(None);
        }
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
