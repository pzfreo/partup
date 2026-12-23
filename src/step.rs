use crate::{Model, Section};
use springrep::{
    boolean::difference,
    math::{Frame, Vec2, Vec3},
    profile::Profile,
    step,
    sweep::extrude,
};

fn spring_step(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
    let base = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X)?;
    let (profile, bore) = match model.section {
        Section::Rectangle { width, depth, bore } => {
            (Profile::rect(Vec2::ZERO, width, depth), bore)
        }
        Section::Circle { diameter } => (Profile::circle(Vec2::ZERO, diameter), None),
    };
    let mut solid = extrude(&profile, &base, model.height, &model.feature)?;
    if let Some(d) = bore {
        let below = Frame::new(Vec3::new(0., 0., -1.), Vec3::Z, Vec3::X)?;
        let tool = extrude(
            &Profile::circle(Vec2::new(model.center[0], model.center[1]), d),
            &below,
            model.height + 2.,
            model.hole_name.as_deref().unwrap_or("_through"),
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
