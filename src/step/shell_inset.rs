//! Exact convex planar extrusion cavity when an inward parallel loses supports.
use super::{StepResult, sweep, util};
use crate::ir::{Edge, EdgeSet, Model, Motion, Operation, Section};
use springrep::{
    boolean,
    geom::Surface,
    math::Vec2,
    measure,
    tol::LINEAR,
    topo::{Brep, FaceId},
};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy)]
struct Support {
    normal: Vec2,
    bound: f64,
}

impl Support {
    fn at(self, p: Vec2) -> f64 {
        self.bound - self.normal.dot(p)
    }
}

#[derive(Clone, Copy)]
struct Round {
    center: Vec2,
    radius: f64,
    start: f64,
    sweep: f64,
}

fn direction(angle: f64) -> Vec2 {
    Vec2::new(angle.cos(), angle.sin())
}

fn point(p: Vec2) -> [f64; 2] {
    [p.x, p.y]
}

fn vector(p: [f64; 2]) -> Vec2 {
    Vec2::new(p[0], p[1])
}

fn clipped(vertices: Vec<Vec2>, support: Support) -> Vec<Vec2> {
    let Some(&last) = vertices.last() else {
        return vertices;
    };
    let mut previous = last;
    let mut out = Vec::new();
    for p in vertices {
        let a = support.at(previous);
        let b = support.at(p);
        if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
            out.push(previous + (p - previous) * (a / (a - b)));
        }
        if b >= 0. {
            out.push(p);
        }
        previous = p;
    }
    out
}

fn max_arc_dot(v: Vec2, start: f64, sweep: f64) -> f64 {
    if (v.y.atan2(v.x) - start).rem_euclid(TAU) <= sweep {
        v.norm()
    } else {
        v.dot(direction(start)).max(v.dot(direction(start + sweep)))
    }
}

fn corner_rounds(vertices: &[Vec2], rounds: &[Round], wall: f64) -> Option<Vec<Option<Round>>> {
    let mut result = vec![None; vertices.len()];
    for r in rounds {
        let radius = r.radius - wall;
        if radius <= 0. {
            // Translated tangent half-planes imply all intermediate normal
            // inequalities when the arc's signed support radius is <= 0.
            continue;
        }
        if radius <= LINEAR {
            return None;
        }
        if vertices
            .iter()
            .all(|p| max_arc_dot(*p - r.center, r.start, r.sweep) <= radius + LINEAR)
        {
            continue;
        }
        let a = direction(r.start);
        let b = direction(r.start + r.sweep);
        let det = a.cross(b);
        if det.abs() < 1e-10 {
            return None;
        }
        let corner = r.center + (b - a).perp() * (-radius / det);
        let i = vertices.iter().position(|v| v.dist(corner) <= LINEAR)?;
        let prev = vertices[(i + vertices.len() - 1) % vertices.len()];
        let next = vertices[(i + 1) % vertices.len()];
        let p = r.center + a * radius;
        let q = r.center + b * radius;
        let on_segment = |x: Vec2, y: Vec2, z: Vec2| {
            let d = y - x;
            d.cross(z - x).abs() <= LINEAR * d.norm()
                && d.dot(z - x) >= -LINEAR * d.norm()
                && d.dot(z - y) <= LINEAR * d.norm()
        };
        if result[i].is_some() || !on_segment(prev, corner, p) || !on_segment(corner, next, q) {
            return None;
        }
        result[i] = Some(Round { radius, ..*r });
    }
    Some(result)
}

fn inset(
    boundary: &[Edge],
    open_normal: Vec2,
    open_bound: f64,
    wall: f64,
    extension: f64,
) -> Option<Vec<Edge>> {
    let n = boundary.len();
    if !(3..=1024).contains(&n) {
        return None;
    }
    let mut supports = vec![None; n];
    let mut rounds = Vec::new();
    let mut extent: f64 = 0.;
    let mut opening = None;
    for (i, edge) in boundary.iter().enumerate() {
        match *edge {
            Edge::Line(a, b) => {
                let (a, b) = (vector(a), vector(b));
                let delta = b - a;
                if delta.norm() <= LINEAR {
                    return None;
                }
                let normal = -delta.perp() / delta.norm();
                let bound = normal.dot(a);
                extent = extent.max(a.norm()).max(b.norm());
                let is_open =
                    normal.dist(open_normal) < 1e-9 && (bound - open_bound).abs() < LINEAR;
                if is_open && opening.replace(i).is_some() {
                    return None;
                }
                supports[i] = Some(Support { normal, bound });
            }
            Edge::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                if !(0. < sweep && sweep < PI) || radius <= LINEAR {
                    return None;
                }
                let center = vector(center);
                extent = extent.max(center.norm() + radius);
                rounds.push((
                    i,
                    Round {
                        center,
                        radius,
                        start,
                        sweep,
                    },
                ));
            }
            _ => return None,
        }
    }
    let opening = opening?;
    let lines: Vec<_> = supports.iter().flatten().copied().collect();
    if lines.len() < 3 {
        return None;
    }
    // Simple positively oriented convex chain; every arc is tangent to both
    // neighboring lines and every directed support turns by less than pi.
    let mut total = 0.;
    for i in 0..lines.len() {
        let a = lines[i].normal;
        let b = lines[(i + 1) % lines.len()].normal;
        let turn = a.cross(b).atan2(a.dot(b));
        if !(0. < turn && turn < PI) {
            return None;
        }
        total += turn;
    }
    if (total - TAU).abs() > 1e-8 {
        return None;
    }
    for (i, r) in &rounds {
        let before = (i + n - 1) % n;
        let after = (i + 1) % n;
        let a = supports[before]?;
        let b = supports[after]?;
        if opening == before
            || opening == after
            || a.normal.dist(direction(r.start)) > 1e-8
            || b.normal.dist(direction(r.start + r.sweep)) > 1e-8
            || (a.at(r.center) - r.radius).abs() > LINEAR
            || (b.at(r.center) - r.radius).abs() > LINEAR
        {
            return None;
        }
    }

    let extent = 4. * (extent + wall + extension + 1.);
    let mut vertices = vec![
        Vec2::new(-extent, -extent),
        Vec2::new(extent, -extent),
        Vec2::new(extent, extent),
        Vec2::new(-extent, extent),
    ];
    for (i, support) in supports.iter().enumerate() {
        if let Some(mut support) = *support {
            support.bound += if i == opening { extension } else { -wall };
            vertices = clipped(vertices, support);
            if vertices.len() < 3 {
                return None;
            }
        }
    }
    if vertices
        .iter()
        .any(|p| p.x.abs().max(p.y.abs()) >= extent - LINEAR)
    {
        return None;
    }
    // For the unextended physical cavity, a line or point where the
    // offset polygon touches the opening is not a positive aperture.
    if extension == 0.
        && !vertices.iter().enumerate().any(|(i, a)| {
            let b = vertices[(i + 1) % vertices.len()];
            (open_normal.dot(*a) - open_bound).abs() < LINEAR
                && (open_normal.dot(b) - open_bound).abs() < LINEAR
                && a.dist(b) > LINEAR
        })
    {
        return None;
    }
    let rounds = rounds.into_iter().map(|(_, r)| r).collect::<Vec<_>>();
    let fillets = corner_rounds(&vertices, &rounds, wall)?;
    let mut edges = Vec::new();
    for i in 0..vertices.len() {
        let j = (i + 1) % vertices.len();
        let a = fillets[i].map_or(vertices[i], |r| {
            r.center + direction(r.start + r.sweep) * r.radius
        });
        let b = fillets[j].map_or(vertices[j], |r| r.center + direction(r.start) * r.radius);
        if (b - a).dot(vertices[j] - vertices[i]) <= LINEAR * vertices[j].dist(vertices[i]) {
            return None;
        }
        edges.push(Edge::Line(point(a), point(b)));
        if let Some(r) = fillets[j] {
            edges.push(Edge::Arc {
                center: point(r.center),
                radius: r.radius,
                start: r.start,
                sweep: r.sweep,
            });
        }
    }
    Some(edges)
}

/// Admit a uniform orthogonal cap-to-side chamfer on retained supports only.
/// The inward shifted bevel is redundant if width + sqrt(2)*wall <= 2*wall.
fn redundant_finishes(
    model: &Model,
    index: usize,
    solid: &Brep,
    opening: FaceId,
    wall: f64,
) -> bool {
    let feature = &model.first.feature;
    let names = &solid.face(opening).names;
    let cap = |group: &crate::ir::FaceGroup| {
        !group.0.is_empty()
            && group
                .0
                .iter()
                .all(|(f, r)| f == feature && matches!(r.as_str(), "start" | "end"))
    };
    let side = |group: &crate::ir::FaceGroup| {
        !group.0.is_empty()
            && group.0.iter().all(|(f, r)| {
                f == feature
                    && r.strip_prefix("label.").is_some_and(|label| {
                        label.starts_with("edge_")
                            && !names
                                .iter()
                                .any(|name| name.feature == *f && name.face == label)
                    })
            })
    };
    index <= 1
        && model.following[..index].iter().all(|op| {
            let Operation::EdgeFinish {
                along: None,
                edges,
                radius,
                fillet: false,
                ..
            } = op
            else {
                return false;
            };
            *radius + std::f64::consts::SQRT_2 * wall < 2. * wall - LINEAR
                && edges.iter().all(|e| match e {
                    EdgeSet::Faces {
                        first,
                        second,
                        convex,
                    } if *convex != Some(false) => {
                        (cap(first) && side(second)) || (cap(second) && side(first))
                    }
                    _ => false,
                })
        })
}

pub(super) fn cavity(
    solid: &Brep,
    model: &Model,
    index: usize,
    faces: &[FaceId],
    wall: f64,
    name: &str,
) -> Option<StepResult<Brep>> {
    let [opening] = faces else { return None };
    let first = &model.first;
    if !matches!(first.motion, Motion::Linear)
        || model.hole.is_some()
        || first.height <= 2. * wall + LINEAR
        || solid.solid_ids().count() != 1
        || !redundant_finishes(model, index, solid, *opening, wall)
    {
        return None;
    }
    let Section::Contours(islands) = &first.section else {
        return None;
    };
    let [island] = islands.as_slice() else {
        return None;
    };
    let [boundary] = island.as_slice() else {
        return None;
    };
    let face = solid.face(*opening);
    let Surface::Plane(plane) = &face.surface else {
        return None;
    };
    let n = first
        .plane
        .local(super::array(util::plane_normal(face, plane)));
    let origin = first.plane.local(super::array(plane.frame.origin));
    if n[2].abs() > 1e-9 {
        return None;
    }
    let normal = Vec2::new(n[0], n[1]);
    let bound = normal.dot(Vec2::new(origin[0], origin[1]));
    let inner = inset(boundary, normal, bound, wall, 0.)?;
    let extended = inset(boundary, normal, bound, wall, wall.max(1.))?;
    Some((|| {
        let mut tool = first.clone();
        tool.feature = name.into();
        tool.base += wall;
        tool.height -= 2. * wall;
        tool.sweep_dir = 1;
        tool.section = Section::Contours(vec![vec![inner]]);
        let expected_cavity = measure::volume(&sweep(&tool, None, None)?);
        tool.section = Section::Contours(vec![vec![extended]]);
        let mut cavity = sweep(&tool, None, None)?;
        cavity.rename_faces(|f| {
            let mut label = f.clone();
            label.face = "inner".into();
            std::iter::once(label)
        });
        let result = boolean::difference(solid, &cavity)?;
        if result.solid_ids().count() != 1
            || !springrep::check::check(&result).is_empty()
            || (measure::volume(solid) - measure::volume(&result) - expected_cavity).abs()
                > LINEAR * measure::area(solid).max(1.) * 10.
        {
            return Err("unresolved convex shell cavity".into());
        }
        Ok(result)
    })())
}

/// A named opening must reach the exterior through a positive-area aperture.
/// Both ordinary shelling and the convex fallback can otherwise produce a
/// closed void when the retained inward supports consume the opening.
pub(super) fn validate_opening(
    before: &Brep,
    after: &Brep,
    openings: &[FaceId],
    selected: FaceId,
) -> StepResult<()> {
    let face = before.face(selected);
    let Surface::Plane(plane) = &face.surface else {
        return Err("named shell opening must be planar".into());
    };
    let normal = util::plane_normal(face, plane);
    let origin = plane.frame.origin;
    let on_plane = |solid: &Brep, id: FaceId| {
        let face = solid.face(id);
        let Surface::Plane(plane) = &face.surface else {
            return false;
        };
        util::plane_normal(face, plane).dist(normal) < 1e-9
            && normal.dot(plane.frame.origin - origin).abs() < LINEAR
    };
    if openings.iter().filter(|&&id| on_plane(before, id)).count() != 1 {
        return Err("ambiguous coplanar named shell openings".into());
    }
    let area = |solid: &Brep| {
        solid
            .face_ids()
            .filter(|&id| on_plane(solid, id))
            .map(|id| measure::face_area(solid, id))
            .sum::<f64>()
    };
    let old_area = area(before);
    let new_area = area(after);
    let old_volume = measure::volume(before);
    let new_volume = measure::volume(after);
    let void_count = |solid: &Brep| {
        solid
            .solid_ids()
            .map(|id| {
                let body = solid.solid(id);
                body.shells.len().saturating_sub(body.outer)
            })
            .sum::<usize>()
    };
    let area_tolerance = (LINEAR * LINEAR).max(64. * f64::EPSILON * old_area.max(new_area));
    let volume_tolerance = LINEAR
        .powi(3)
        .max(64. * f64::EPSILON * old_volume.max(new_volume));
    if !old_area.is_finite()
        || !new_area.is_finite()
        || !old_volume.is_finite()
        || !new_volume.is_finite()
        || old_area - new_area <= area_tolerance
        || old_volume - new_volume <= volume_tolerance
        || before.solid_ids().count() != after.solid_ids().count()
        || void_count(after) > void_count(before)
    {
        return Err("named shell opening has no surviving positive aperture and cavity".into());
    }
    Ok(())
}
