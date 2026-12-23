use crate::{Model, Section};
use springrep::{
    boolean::difference,
    math::{Frame, Vec2, Vec3},
    profile::Profile,
    step,
    sweep::extrude,
};

pub fn export_step(model: &Model) -> Result<String, Box<dyn std::error::Error>> {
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
            &Profile::circle(Vec2::ZERO, d),
            &below,
            model.height + 2.,
            "_through",
        )?;
        solid = difference(&solid, &tool)?;
    }
    Ok(step::write(&solid, &model.name)?)
}
