//! Grid surface section projection and sculpt/slab brush expansion.
use super::*;

// An affine rectangular net defines the same planar patch under uniform
// interpolation and Bernstein evaluation. Check every sample before reducing.
pub(super) fn grid_section(
    rows: &[Vec<[f64; 3]>],
    toward: Option<[f64; 3]>,
) -> Result<(Frame, Section)> {
    use springrep::math::Vec3;
    let point = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let array = |v: Vec3| [v.x, v.y, v.z];
    let n = rows.first().map_or(0, Vec::len);
    if rows.len() < 2 || n < 2 || rows.iter().any(|r| r.len() != n) {
        return Err(Error::model("invalid skin grid"));
    }
    let o = point(rows[0][0]);
    let u = point(rows[0][n - 1]) - o;
    let v = point(rows[rows.len() - 1][0]) - o;
    use springrep::tol::{ANGULAR, LINEAR};
    let x = point(unit(array(u))?);
    let along_v = point(unit(array(v))?);
    let cross = x.cross(along_v);
    if cross.norm() <= ANGULAR {
        return Err(Error::model("skin requires independent axes"));
    }
    let mut z = point(unit(array(cross))?);
    // A single increasing parameter sequence for each axis must explain
    // every point. Unequal spacing cannot hide a folded or warped cell.
    let stations = |samples: Vec<f64>| -> Result<Vec<f64>> {
        if samples.windows(2).any(|w| w[1] - w[0] <= LINEAR) {
            return Err(Error::model("skin grid stations must advance"));
        }
        Ok(samples)
    };
    let us = stations(rows[0].iter().map(|p| (point(*p) - o).dot(x)).collect())?;
    let vs = stations(
        rows.iter()
            .map(|row| (point(row[0]) - o).dot(along_v))
            .collect(),
    )?;
    for (row, t) in rows.iter().zip(vs) {
        for (p, s) in row.iter().zip(&us) {
            let expected = o + x * *s + along_v * t;
            if point(*p).dist(expected) > LINEAR {
                return Err(Error::model("skin requires a planar parallelogram grid"));
            }
        }
    }
    if let Some(dir) = toward {
        let dot = z.dot(point(dir));
        if dot.abs() <= ANGULAR {
            return Err(Error::model("surface cut direction lies in the plane"));
        }
        if dot < 0. {
            z = -z;
        }
    }
    let frame = Frame {
        origin: array(o + (u + v) * 0.5),
        x: array(x),
        z: array(z),
    };
    let width = u.norm();
    let rise = v.dot(z.cross(x));
    let depth = rise.abs();
    if depth <= LINEAR {
        return Err(Error::model("skin grid is too narrow"));
    }
    // Orient the section counterclockwise even when the cut normal flips.
    let shear = v.dot(x) * rise.signum();
    let section = if shear.abs() <= LINEAR && x.dot(along_v).abs() <= ANGULAR {
        Section::Rectangle {
            width,
            depth,
            bore: None,
        }
    } else {
        let a = [(-width - shear) / 2., -depth / 2.];
        let b = [(width - shear) / 2., -depth / 2.];
        let c = [-a[0], -a[1]];
        let d = [-b[0], -b[1]];
        Section::Contours(vec![vec![vec![
            Edge::Line(a, b),
            Edge::Line(b, c),
            Edge::Line(c, d),
            Edge::Line(d, a),
        ]]])
    };
    Ok((frame, section))
}

pub(super) struct SlabGeom {
    pub section: Section,
    pub height: f64,
    pub radius: f64,
    pub plane: Plane,
    pub turn: [f64; 3],
    pub at: [f64; 3],
    pub pair: bool,
    pub blend: Option<f64>,
}

pub(super) fn slab_geometry(
    slab: &Slab,
    env: &Env,
    formulas: &Formulas,
    svg_files: &BTreeMap<String, String>,
) -> Result<SlabGeom> {
    let h = length(&slab.thickness, env)?;
    let r = length(&slab.radius, env)?;
    if h <= 0. || r < 0. {
        return Err(Error::model("invalid slab dimensions"));
    }
    if r > h / 2. {
        return Err(Error::model(format!(
            "slab round {r} mm exceeds half the {h} mm thickness (maximum {} mm)",
            h / 2.
        )));
    }
    let Support::Plane(plane) = slab.outline.support else {
        return Err(Error::model("invalid slab support"));
    };
    let mut turn = [0.; 3];
    if let Some(t) = &slab.turn {
        for (a, e) in turn.iter_mut().zip(t.iter()) {
            *a = typed(e, env, ParameterType::Angle)?.to_radians();
        }
    }
    let at = slab
        .at
        .as_ref()
        .map(|p| xyz(p, env))
        .transpose()?
        .unwrap_or_default();
    let blend = slab.blend.as_ref().map(|e| length(e, env)).transpose()?;
    if blend.is_some_and(|b| b < 0.) {
        return Err(Error::model("invalid slab blend"));
    }
    Ok(SlabGeom {
        section: planar::section(&slab.outline, env, formulas, svg_files)?,
        height: h,
        radius: r,
        plane,
        turn,
        at,
        pair: slab.pair,
        blend,
    })
}
pub(super) fn resolve_brush(
    item: &SculptItem,
    env: &Env,
    formulas: &Formulas,
    svg_files: &BTreeMap<String, String>,
    default: f64,
    depth: usize,
    budget: &mut usize,
) -> Result<crate::ir::Brush> {
    if depth > 24 || *budget == 0 {
        return Err(Error::model("sculpt expansion limit"));
    }
    *budget -= 1;
    let b = match item {
        SculptItem::Cut(..) | SculptItem::SharpCut(..) => {
            return Err(Error::model("cuts require the outer sculpt list"));
        }
        SculptItem::Slab(slab) => {
            let g = slab_geometry(slab, env, formulas, svg_files)?;
            return Ok(crate::ir::Brush {
                slab: Some(Box::new(BrushSlab {
                    section: g.section,
                    height: g.height,
                    radius: g.radius,
                    plane: g.plane,
                })),
                origin: g.at,
                stations: vec![],
                children: vec![],
                turn: g.turn,
                by: None,
                pair: g.pair,
                blend: g.blend.unwrap_or(default),
            });
        }
        SculptItem::Call(id, args) => {
            let Some((params, Profile::SculptGroup(group), captured)) = formulas.get(id) else {
                return Err(Error::model(format!("expected sculpt group formula {id}")));
            };
            if params.len() != args.len() {
                return Err(Error::model("invalid sculpt formula arity"));
            }
            let mut local = captured.clone();
            for (param, arg) in params.iter().zip(args) {
                local.insert(param.clone(), eval(arg, env)?);
            }
            return resolve_brush(
                group,
                &local,
                formulas,
                svg_files,
                default,
                depth + 1,
                budget,
            );
        }
        SculptItem::Group(items, pair, value, at, rotation) => {
            let blend = value
                .as_ref()
                .map(|e| length(e, env))
                .transpose()?
                .unwrap_or(default);
            if blend < 0. {
                return Err(Error::model("invalid group blend"));
            }
            let children = items
                .iter()
                .map(|child| {
                    resolve_brush(child, env, formulas, svg_files, blend, depth + 1, budget)
                })
                .collect::<Result<Vec<_>>>()?;
            if *pair && children.iter().any(has_pair) {
                return Err(Error::model("nested sculpt pairs unsupported"));
            }
            let mut turn = [0.; 3];
            if let Some(rotation) = rotation {
                for (angle, expression) in turn.iter_mut().zip(rotation.iter()) {
                    *angle = typed(expression, env, ParameterType::Angle)?.to_radians();
                }
                if turn.iter().any(|a| !a.is_finite())
                    || turn.iter().filter(|&&a| a != 0.).count() > 1
                {
                    return Err(Error::model(
                        "sculpt group turn requires one finite rotation axis",
                    ));
                }
                if turn != [0.; 3] && (*pair || children.iter().any(has_pair)) {
                    return Err(Error::model("rotated sculpt group pairs are unsupported"));
                }
            }
            return Ok(crate::ir::Brush {
                origin: at
                    .as_ref()
                    .map(|p| xyz(p, env))
                    .transpose()?
                    .unwrap_or_default(),
                slab: None,
                children,
                pair: *pair,
                blend,
                by: None,
                turn,
                stations: vec![],
            });
        }
        SculptItem::Shape(b) => b,
    };
    let blend = b
        .blend
        .as_ref()
        .map(|e| length(e, env))
        .transpose()?
        .unwrap_or(default);
    let by = b.by.as_ref().map(|e| length(e, env)).transpose()?;
    let expected_sizes = if b.uniform_size { 1 } else { b.centers.len() };
    if expected_sizes != b.sizes.len() || blend < 0. {
        return Err(Error::model("invalid limb dimensions"));
    }
    let mut turn = [0.; 3];
    if let Some(t) = &b.turn {
        for (a, e) in turn.iter_mut().zip(t.iter()) {
            *a = typed(e, env, ParameterType::Angle)?.to_radians();
        }
    }
    let mut stations = vec![];
    for (i, c) in b.centers.iter().enumerate() {
        let d = &b.sizes[if b.uniform_size { 0 } else { i }];
        let mut radii = [0.; 3];
        for (k, r) in radii.iter_mut().enumerate() {
            let diameter = match d.as_slice() {
                [
                    Expr {
                        kind: ExprKind::Reference(id),
                        ..
                    },
                ] if b.centers.len() == 1 && !env.contains_key(id) => {
                    let key = format!("{id}.{}", ["x", "y", "z"][k]);
                    env.get(&key)
                        .ok_or_else(|| Error::model(format!("unknown brush diameter {id}")))?
                        .for_kind(ParameterType::Length)?
                }
                _ => length(&d[k % d.len()], env)?,
            };
            *r = diameter / 2.;
            if *r <= 0. {
                return Err(Error::model("invalid brush diameter"));
            }
        }
        stations.push((xyz(c, env)?, radii));
    }
    Ok(crate::ir::Brush {
        origin: [0.; 3],
        slab: None,
        stations,
        turn,
        by,
        blend,
        pair: b.pair,
        children: vec![],
    })
}
fn has_pair(b: &crate::ir::Brush) -> bool {
    b.pair || b.children.iter().any(has_pair)
}
