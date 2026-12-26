mod common;
use common::{assert_close, verify_step_volume};
use partup::{evaluate, parse};
use springrep::{math::Vec3, measure};
use std::f64::consts::PI;

fn model(s: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(s)?, &Default::default())
}

#[test]
fn partdown_three_blind_entry_and_local_axes() {
    let bottom = include_str!("../docs/guide/partdown-3/index.md")
        .split_once("## Select the entry side of a hole")
        .unwrap()
        .1
        .split_once("```text")
        .unwrap()
        .1
        .split_once("```")
        .unwrap()
        .0;
    let top = bottom.replace(
        "pad.bottom.near([0 mm,0 mm,0 mm])",
        "pad.top.near([0 mm,0 mm,8 mm])",
    );
    for (s, z, sign) in [(bottom, 0., -1.), (top.as_str(), 8., 1.)] {
        let volume = 26. * 18. * 8. - 6. * PI;
        let b = verify_step_volume(&model(s).unwrap(), volume, 1e-7);
        assert_eq!(b.solid_ids().count(), 1);
        let c = measure::mass_properties(&b).centre;
        assert_close(c.x, 9. * PI / volume, 1e-7);
        assert_close(c.y, sign * 6. * PI / volume, 1e-7);
        assert_close(c.z, 4. - sign * 15. * PI / volume, 1e-7);
        for (x, y) in [(-7., 3.), (4., -5.)] {
            let floor = Vec3::new(x, sign * y, z - 3. * sign);
            assert_close(measure::face_at(&b, floor).unwrap().1, 0., 1e-7);
        }
    }
}
