//! Experimental direct modelling. Coordinates are world-space millimetres.
use super::select::edge;
use super::*;
use springrep::{blend, edit, math::Transform, tol, topo::FaceId};

fn face(b: &Brep, p: [f64; 3]) -> StepResult<FaceId> {
    measure::face_at(b, vector(p))
        .filter(|(_, distance)| *distance <= tol::LINEAR)
        .map(|(i, _)| i)
        .ok_or_else(|| {
            Error::kernel(format!("no trimmed face at {p:?}"))
                .with_nearest(crate::inspect::nearest_faces(b, p, None, 5))
                .into()
        })
}

fn affine(values: &[f64]) -> StepResult<edit::Affine> {
    let &[a, b, c, x, d, e, f, y, g, h, i, z] = values else {
        return Err("expected three rows of four numbers".into());
    };
    Ok(edit::Affine {
        m: [[a, b, c], [d, e, f], [g, h, i]],
        t: Vec3::new(x, y, z),
    })
}

pub(super) fn apply(
    b: &Brep,
    name: &str,
    action: &str,
    points: &[[f64; 3]],
    values: &[f64],
) -> StepResult<Brep> {
    let edges = || {
        points
            .iter()
            .map(|&p| edge(b, name, p))
            .collect::<StepResult<Vec<_>>>()
    };
    let faces = || {
        points
            .iter()
            .map(|&p| face(b, p))
            .collect::<StepResult<Vec<_>>>()
    };
    let out = match (action, points, values) {
        ("split_positive" | "split_negative", [], &[x, y, z, u, v, w]) => {
            let (above, below) = boolean::split(b, Vec3::new(x, y, z), Vec3::new(u, v, w))?;
            if action == "split_positive" {
                above
            } else {
                below
            }
        }
        ("exchange", [], []) => {
            super::read_step_part_with_warnings(step::write(b, name)?.as_bytes(), name, None, None)?
                .0
        }
        ("offset", [], &[d]) => edit::offset(b, d, name)?,
        ("shell", _, &[d]) => edit::shell(b, &faces()?, d, edit::Wall::Inward, name)?,
        ("thicken", [_, ..], &[d]) => edit::thicken(b, &faces()?, d)?,
        ("offset_faces", [_, ..], &[d]) => {
            super::offset_faces_bounded(b, &faces()?.into_iter().map(|i| (i, d)).collect(), name)?
        }
        ("delete_faces", [_, ..], []) => edit::delete_faces(b, &faces()?)?,
        ("draft", [_, ..], &[x, y, z, u, v, w, angle]) => edit::draft(
            b,
            &faces()?,
            &Frame::from_axis(Vec3::new(x, y, z), Vec3::new(u, v, w))?,
            angle,
        )?,
        ("move_faces", [_, ..], _) => {
            let a = affine(values)?;
            edit::move_faces_by(b, &faces()?, &Transform::rigid(a.m, a.t)?)?
        }
        ("affine", [], _) => edit::affine(b, &affine(values)?)?,
        ("affine_join", [], _) => boolean::union(b, &edit::affine(b, &affine(values)?)?)?,
        ("move", [], _) => {
            let a = affine(values)?;
            let mut copy = b.clone();
            copy.transform(&Transform::rigid(a.m, a.t)?);
            copy
        }
        ("fillet_radii" | "chamfer_distances", [_, ..], _) if points.len() == values.len() => {
            let pairs = edges()?
                .into_iter()
                .zip(values.iter().copied())
                .collect::<Vec<_>>();
            if action == "fillet_radii" {
                blend::fillet_radii(b, &pairs, name)?
            } else {
                blend::chamfer_distances(b, &pairs, name)?
            }
        }
        ("fillet_faces", &[a, c], &[d]) => {
            blend::fillet_faces(b, face(b, a)?, face(b, c)?, d, name)?
        }
        ("full_round", &[a, m, c], []) => {
            blend::full_round(b, face(b, a)?, face(b, m)?, face(b, c)?, name)?
        }
        ("chamfer_two", &[a, c], &[d, e]) => {
            blend::chamfer_two_edges(b, edge(b, name, a)?, face(b, c)?, d, e, name)?
        }
        ("fillet_variable", &[a, start], &[d, e]) => {
            blend::fillet_variable(b, edge(b, name, a)?, vector(start), d, e, name)?
        }
        ("fillet_conic", [_, ..], &[d, rho]) => blend::fillet_conic(b, &edges()?, d, rho, name)?,
        ("fillet_g2", [_, ..], &[d, r]) => blend::fillet_g2(b, &edges()?, d, r, name)?,
        ("fillet_setback", [_, ..], &[d, r]) => blend::fillet_setback(b, &edges()?, d, r, name)?,
        ("fillet_setback_g2", [_, ..], &[d, r]) => {
            blend::fillet_setback_g2(b, &edges()?, d, r, name)?
        }
        _ => {
            return Err(
                format!("{name}: unknown direct edit or invalid arguments for {action}").into(),
            );
        }
    };
    if out.solid_ids().next().is_none() {
        return Err(format!("{name}: edit removed all material").into());
    }
    Ok(out)
}
