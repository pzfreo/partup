use crate::{Model, Section};
use springrep::{
    boolean::difference,
    math::{Frame, Vec2, Vec3},
    profile::{NamedSegment, Profile, ProfileLoop},
    step,
    sweep::extrude,
};

fn segment(edge: &crate::ir::Edge, name: &str) -> NamedSegment {
    use crate::ir::Edge;
    let uv = |[x, y]: [f64; 2]| Vec2::new(x, y);
    match *edge {
        Edge::Line(a, b) => NamedSegment::line(uv(a), uv(b), name),
        // The sweep kernel requires a closed segment for a one-edge loop.
        Edge::Arc {
            center,
            radius,
            sweep,
            ..
        } if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-9 => NamedSegment::new(
            springrep::profile::Segment::Circle {
                center: uv(center),
                radius,
                ccw: sweep > 0.,
            },
            name,
        ),
        Edge::Arc {
            center,
            radius,
            start,
            sweep,
        } => NamedSegment::arc(uv(center), radius, start, sweep, name),
    }
}
fn profile(island: &crate::ir::Island) -> Profile {
    let loops = island
        .iter()
        .enumerate()
        .map(|(i, boundary)| {
            let segments = boundary
                .iter()
                .enumerate()
                .map(|(j, e)| segment(e, &format!("edge_{i}_{j}")))
                .collect();
            ProfileLoop { segments }
        })
        .collect();
    Profile { loops }
}

fn spring_step(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
    let vec = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let frame = |w| {
        Frame::new(
            vec(model.plane.world([0., 0.], w)),
            vec(model.plane.world([0., 0.], 1.)),
            vec(model.plane.world([1., 0.], 0.)),
        )
    };
    let base = frame(model.base)?;
    let (profiles, bore) = match &model.section {
        Section::Rectangle { width, depth, bore } => {
            (vec![Profile::rect(Vec2::ZERO, *width, *depth)], *bore)
        }
        Section::Circle { diameter } => (vec![Profile::circle(Vec2::ZERO, *diameter)], None),
        Section::Contours(islands) => (islands.iter().map(profile).collect(), None),
    };
    let mut solids = profiles.iter().enumerate().map(|(i, p)| {
        let id = if i == 0 {
            model.feature.clone()
        } else {
            format!("{}_{}", model.feature, i)
        };
        extrude(p, &base, model.height, &id)
    });
    let mut solid = solids.next().ok_or("empty section")??;
    for piece in solids {
        solid.append(&piece?);
    }
    let cutter = model
        .hole
        .as_ref()
        .map(|h| (h.diameter, h.center, h.name.as_str()))
        .or_else(|| bore.map(|d| (d, [0., 0.], "_through")));
    if let Some((d, center, name)) = cutter {
        let below = frame(model.base - 1.)?;
        let tool = extrude(
            &Profile::circle(Vec2::new(center[0], center[1]), d),
            &below,
            model.height + 2.,
            name,
        )?;
        solid = difference(&solid, &tool)?;
    }
    Ok(step::write(&solid, &model.name)?)
}

pub fn export_step(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
    if model.pmi.is_empty() {
        spring_step(model)
    } else {
        export_ap242(model)
    }
}

pub fn export_ap242(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
    #[cfg(feature = "ap242")]
    {
        crate::ap242::convert(model, spring_step(model)?)
    }
    #[cfg(not(feature = "ap242"))]
    {
        let _ = model;
        Err("rebuild with the ap242 feature to export semantic PMI".into())
    }
}
