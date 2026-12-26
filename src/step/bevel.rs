//! Sweep one normal section around a C1 convex prism. At a straight/arc
//! join both supporting patches have the very same meridian. This avoids
//! terminating a rolling ball separately on each patch boundary.
use super::*;
use crate::ir::Edge;
use springrep::{
    geom::{Circle, Cone, Curve, Cylinder, Torus},
    sew::{Piece, Span, sew},
    tol::{ANGULAR, LINEAR},
    topo::{EdgeId, FaceName},
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, SQRT_2, TAU};

#[derive(Clone, Copy)]
struct Level {
    inset: f64,
    z: f64,
}
#[derive(Clone, Copy)]
struct Round {
    center: Level,
    radius: f64,
    angle: f64,
}
impl Round {
    fn at(self, t: f64) -> Level {
        Level {
            inset: self.center.inset - self.radius * t.cos(),
            z: self.center.z + self.radius * t.sin(),
        }
    }
}
struct Side {
    base: [Vec3; 2],
    normal: [Vec3; 2],
    axis: Vec3,
    bend: Option<(Vec3, f64, f64)>,
}
impl Side {
    fn point(&self, i: usize, l: Level) -> Vec3 {
        self.base[i] - self.normal[i] * l.inset + self.axis * l.z
    }
    fn rim(&self, l: Level) -> StepResult<Span> {
        if let Some((center, r, sweep)) = self.bend {
            let n = self.normal[0];
            let frame = Frame::new(center + self.axis * l.z, n.cross(self.normal[1]), n)?;
            Ok(Span::new(
                Curve::Circle(Circle {
                    frame,
                    radius: r - l.inset,
                }),
                0.,
                sweep,
            ))
        } else {
            Ok(Span::line(self.point(0, l), self.point(1, l))?)
        }
    }
    fn patch(&self, a: Level, b: Level, round: Option<Round>, label: &str) -> StepResult<Piece> {
        let meridian = |i: usize| -> StepResult<Span> {
            if let Some(r) = round {
                let n = self.normal[i];
                let frame = Frame::new(self.point(i, r.center), n.cross(self.axis), n)?;
                Ok(Span::new(
                    Curve::Circle(Circle {
                        frame,
                        radius: r.radius,
                    }),
                    r.angle,
                    r.angle + FRAC_PI_4,
                ))
            } else {
                Ok(Span::line(self.point(i, a), self.point(i, b))?)
            }
        };
        let rev = |s: Span| Span::new(s.curve, s.t1, s.t0);
        let loops = vec![vec![
            self.rim(a)?,
            meridian(1)?,
            rev(self.rim(b)?),
            rev(meridian(0)?),
        ]];
        let n = self.normal[0];
        let surface = if let Some((center, radius, _)) = self.bend {
            let frame = |z| Frame::new(center + self.axis * z, self.axis, n);
            if let Some(r) = round {
                Surface::Torus(Torus {
                    frame: frame(r.center.z)?,
                    major: radius - r.center.inset,
                    minor: r.radius,
                })
            } else if a.inset == b.inset {
                Surface::Cylinder(Cylinder {
                    frame: frame(a.z)?,
                    radius: radius - a.inset,
                })
            } else {
                Surface::Cone(Cone {
                    frame: frame(a.z)?,
                    radius: radius - a.inset,
                    half_angle: -FRAC_PI_4,
                })
            }
        } else if let Some(r) = round {
            Surface::Cylinder(Cylinder {
                frame: Frame::new(self.point(0, r.center), n.cross(self.axis), n)?,
                radius: r.radius,
            })
        } else {
            return Ok(Piece::planar(loops, label)?);
        };
        Ok(Piece::bounded(surface, loops, label))
    }
}

pub(super) fn finish(
    m: &Model,
    index: usize,
    body: &Brep,
    selected: &[EdgeId],
    r: f64,
    name: &str,
) -> Fallback {
    let [
        Operation::Finish {
            name: bevel,
            feature,
            caps,
            radius: d,
            fillet: false,
        },
    ] = &m.following[..index]
    else {
        return Fallback::NotApplicable;
    };
    let [cap] = caps.as_slice() else {
        return Fallback::NotApplicable;
    };
    if feature != &m.first.feature || m.first.motion != Motion::Linear || m.hole.is_some() {
        return Fallback::NotApplicable;
    }
    let Section::Contours(islands) = &m.first.section else {
        return Fallback::NotApplicable;
    };
    let [island] = islands.as_slice() else {
        return Fallback::NotApplicable;
    };
    let [boundary] = island.as_slice() else {
        return Fallback::NotApplicable;
    };
    let h = m.first.height;
    let (base, sign, other) = match cap.as_str() {
        "start" => (m.first.base + h, -1., "end"),
        "end" => (m.first.base, 1., "start"),
        _ => return Fallback::NotApplicable,
    };
    let world = |p| vector(m.first.plane.world(p, base));
    let z = vector(m.first.plane.world([0., 0.], 1.));
    let axis = z * sign;
    // Each 45-degree change of normal consumes r*tan(pi/8) on both supports.
    let t = r * (SQRT_2 - 1.);
    let mut sides = vec![];
    let mut turn = 0.;
    for e in boundary {
        let side = match *e {
            Edge::Line(a, b) => {
                let Some(n) = (world(b) - world(a)).cross(z).unit() else {
                    return Fallback::NotApplicable;
                };
                Side {
                    base: [world(a), world(b)],
                    normal: [n, n],
                    axis,
                    bend: None,
                }
            }
            Edge::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                if sweep <= ANGULAR || sweep >= std::f64::consts::PI - ANGULAR {
                    return Fallback::NotApplicable;
                }
                turn += sweep;
                let center = world(center);
                let normal = [start, start + sweep]
                    .map(|a| vector(m.first.plane.world([a.cos(), a.sin()], 0.)));
                Side {
                    base: normal.map(|n| center + n * radius),
                    normal,
                    axis,
                    bend: Some((center, radius, sweep)),
                }
            }
            _ => return Fallback::NotApplicable,
        };
        sides.push(side);
    }
    if (turn - TAU).abs() > ANGULAR {
        return Fallback::NotApplicable;
    }
    let bottom = Level { inset: 0., z: 0. };
    let shoulder = Level {
        inset: 0.,
        z: h - d,
    };
    let lip = Level { inset: *d, z: h };
    let mut walls = BTreeSet::new();
    let mut caps = BTreeSet::new();
    for (i, s) in sides.iter().enumerate() {
        let next = &sides[(i + 1) % sides.len()];
        if s.normal[1].dist(next.normal[0]) > ANGULAR {
            return Fallback::NotApplicable;
        }
        let edge = |level| -> StepResult<EdgeId> {
            let span = s.rim(level)?;
            select::edge(
                body,
                name,
                array(span.curve.eval((span.t0 + span.t1) * 0.5)),
            )
        };
        let (Ok(w), Ok(c)) = (edge(shoulder), edge(lip)) else {
            return Fallback::NotApplicable;
        };
        walls.insert(w);
        caps.insert(c);
    }
    let chosen = selected.iter().copied().collect::<BTreeSet<_>>();
    let top = chosen == walls.union(&caps).copied().collect();
    if walls.len() != sides.len() || caps.len() != sides.len() || !(top || chosen == walls) {
        return Fallback::NotApplicable;
    }

    let build = || -> StepResult<Brep> {
        if h - d - t <= LINEAR || d * SQRT_2 - t * (if top { 2. } else { 1. }) <= LINEAR {
            return Err("overlapping tangencies".into());
        }
        // Keep all toroidal patches on ring tori with positive inner clearance.
        let deepest_center = if top { r.max(d + t) } else { r };
        if sides.iter().any(|s| {
            s.bend
                .is_some_and(|(_, radius, _)| radius - deepest_center <= r + LINEAR)
        }) {
            return Err("round requires a horn or spindle torus".into());
        }
        let lower = Round {
            center: Level {
                inset: r,
                z: h - d - t,
            },
            radius: r,
            angle: 0.,
        };
        let upper = Round {
            center: Level {
                inset: d + t,
                z: h - r,
            },
            radius: r,
            angle: FRAC_PI_4,
        };
        let end = if top { upper.at(FRAC_PI_2) } else { lip };
        let mut pieces = vec![];
        for (i, s) in sides.iter().enumerate() {
            pieces.push(s.patch(bottom, lower.at(0.), None, &format!("edge_0_{i}"))?);
            pieces.push(s.patch(lower.at(0.), lower.at(FRAC_PI_4), Some(lower), "round")?);
            pieces.push(s.patch(
                lower.at(FRAC_PI_4),
                if top { upper.at(FRAC_PI_4) } else { lip },
                None,
                &format!("bevel_{i}"),
            )?);
            if top {
                pieces.push(s.patch(upper.at(FRAC_PI_4), end, Some(upper), "round")?);
            }
        }
        for (level, label) in [(bottom, other), (end, cap.as_str())] {
            pieces.push(Piece::planar(
                vec![
                    sides
                        .iter()
                        .map(|s| s.rim(level))
                        .collect::<StepResult<_>>()?,
                ],
                label,
            )?);
        }
        let mut out = sew(&pieces, LINEAR, name)?;
        if out.solid_ids().count() != 1
            || !springrep::check::check(&out).is_empty()
            || measure::volume(&out) >= measure::volume(body)
        {
            return Err("invalid bevel round".into());
        }
        out.rename_faces(|f| {
            [FaceName {
                feature: if f.face == "round" {
                    name
                } else if f.face.starts_with("bevel_") {
                    bevel
                } else {
                    feature
                }
                .into(),
                face: f.face.clone(),
            }]
        });
        Ok(out)
    };
    Fallback::from_result(build())
}
