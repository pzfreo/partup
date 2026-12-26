use super::*;
use crate::ir::precise::*;
use springrep::{
    geom::{BSpline, Curve},
    loft,
    profile::Segment,
    sweep,
};
fn outline(p: &Outline) -> StepResult<Profile> {
    let uv = |[x, y]: [f64; 2]| Vec2::new(x, y);
    let mut loops = vec![];
    for (i, row) in p.iter().enumerate() {
        let mut segments = vec![];
        for (j, c) in row.iter().enumerate() {
            let name = format!("curve_{i}_{j}");
            let seg = match c {
                Curve2::Line(a, b) => Segment::Line {
                    a: uv(*a),
                    b: uv(*b),
                },
                Curve2::Arc(center, radius, start, angle) => {
                    if row.len() == 1 && angle.abs() == std::f64::consts::TAU {
                        Segment::Circle {
                            center: uv(*center),
                            radius: *radius,
                            ccw: *angle > 0.,
                        }
                    } else {
                        Segment::Arc {
                            center: uv(*center),
                            radius: *radius,
                            start: *start,
                            sweep: *angle,
                        }
                    }
                }
                Curve2::Conic(a, m, b, w) => Segment::conic(uv(*a), uv(*m), uv(*b), *w)?,
                Curve2::Smooth(a, m, b, n, w) => Segment::gn(uv(*a), uv(*m), uv(*b), *n, *w)?,
                Curve2::Spline(s) if s.degree > 3 => Segment::Nurbs {
                    curve: springrep::geom::NurbsCurve::new(
                        s.degree,
                        s.knots.clone(),
                        s.controls
                            .iter()
                            .map(|&[x, y]| Vec3::new(x, y, 0.))
                            .collect(),
                        None,
                    )?,
                    reversed: false,
                },
                Curve2::Spline(s) => Segment::Spline {
                    curve: (if row.len() == 1 {
                        BSpline::periodic
                    } else {
                        BSpline::new
                    })(
                        s.degree,
                        s.knots.clone(),
                        s.controls
                            .iter()
                            .map(|&[x, y]| Vec3::new(x, y, 0.))
                            .collect(),
                    )?,
                    reversed: false,
                },
                _ => return Err("unsupported precision curve".into()),
            };
            segments.push(NamedSegment::new(seg, name));
        }
        loops.push(ProfileLoop { segments });
    }
    Ok(Profile { loops })
}
pub(super) fn make(data: &Precision, name: &str) -> StepResult<Brep> {
    let f = Frame::new(vector(data.origin), vector(data.z), vector(data.x))?;
    let meridian = Frame::new(f.origin, -f.y, f.x)?;
    Ok(match &data.form {
        Form::Sphere(r) => springrep::primitive::sphere(&f, *r, name)?,
        Form::Extrude(p, h) => sweep::extrude(&outline(p)?, &f, *h, name)?,
        Form::Turn(p, a) => sweep::revolve(&outline(p)?, &meridian, f.origin, f.z, *a, name)?,
        Form::Screw(p, rise, a) => sweep::helix(
            &outline(p)?,
            &meridian,
            &sweep::Helix {
                origin: f.origin,
                axis: f.z,
                rise: *rise,
                sign: 1.,
            },
            *a,
            name,
        )?,
        Form::Slab(size, u, v, h) => springrep::primitive::slab(&f, *size, (u, v), h, name)?,
        Form::Loft(profiles, ruled) => {
            let mut sections = vec![];
            for (z, p) in profiles {
                sections.push(loft::Section::new(
                    outline(p)?,
                    Frame {
                        origin: f.origin + f.z * *z,
                        ..f
                    },
                ));
            }
            loft::loft(&sections, *ruled, name)?
        }
        Form::Rail(p, s, twist) => {
            let rail = BSpline::new(
                s.degree,
                s.knots.clone(),
                s.controls.iter().map(|&p| f.to_world(vector(p))).collect(),
            )?;
            let range = rail.domain();
            sweep::along_curve(&outline(p)?, &f, &Curve::BSpline(rail), range, *twist, name)?
        }
        Form::Path(p, path) => {
            let legs = path
                .iter()
                .map(|l| {
                    Ok(match *l {
                        Leg::Straight(length) => sweep::Leg::Line { length },
                        Leg::Bend(radius, angle) => sweep::Leg::Arc {
                            radius,
                            angle,
                            axis: f.y,
                        },
                        _ => return Err("unsupported precision leg".into()),
                    })
                })
                .collect::<StepResult<Vec<_>>>()?;
            sweep::along(&outline(p)?, &f, &legs, name)?
        }
        _ => return Err("unsupported precision form".into()),
    })
}
