mod common;
use common::{assert_close, verify_step_volume};
use springrep::{measure, topo::Brep};
use std::f64::consts::PI;

const FEATURES: &str = include_str!("../docs/guide/partdown-2/reference/features.md");
const SWEEPS: &str = include_str!("../docs/guide/partdown-2/reference/sweeps.md");

fn example(page: &'static str, name: &str) -> &'static str {
    page.split_once(&format!("**`{name}.part`**"))
        .unwrap()
        .1
        .split_once("```text")
        .unwrap()
        .1
        .split_once("```")
        .unwrap()
        .0
}
fn solid(text: &str, volume: f64, count: usize) -> Brep {
    let model = partup::evaluate(&partup::parse(text).unwrap(), &Default::default()).unwrap();
    let b = verify_step_volume(&model, volume, 1e-7);
    assert_eq!(b.solid_ids().count(), count);
    b
}

#[test]
fn major_sector_and_complement_have_opposite_first_moments() {
    let src = example(FEATURES, "sector_mask");
    // For a quarter annulus, integrate r cos(theta) against r dr dtheta.
    let q = 4. * (8_f64.powi(3) - 5_f64.powi(3)) / (3. * PI * (64. - 25.));
    for (text, quarters, centre) in [
        (src.to_owned(), 3., -q / 3.),
        (src.replace(",outside:true", ""), 1., q),
    ] {
        let b = solid(&text, quarters * 39. * PI, 1);
        let c = measure::mass_properties(&b).centre;
        assert_close(c.x, 0., 1e-7);
        assert_close(c.y, centre, 1e-7);
        assert_close(c.z, centre, 1e-7);
    }
}

#[test]
fn tilted_base_uses_world_apex_in_both_modes() {
    let src = example(SWEEPS, "point_mask");
    // A pyramid's centroid lies a quarter of the way from base centre to apex.
    let v = 6. * 4. * (6. * 0.8 + 2. * 0.6) / 3.;
    for (text, volume, weight) in [
        (src.to_owned(), v, 1.),
        (
            src.replace(",outside:true", ""),
            8000. - v,
            -v / (8000. - v),
        ),
    ] {
        let b = solid(&text, volume, 1);
        let c = measure::mass_properties(&b).centre;
        assert_close(c.x, 1.5 * weight, 1e-7);
        assert_close(c.y, 1.5 * weight, 1e-7);
        assert_close(c.z, -1.5 * weight, 1e-7);
    }
}

#[test]
fn spun_cut_crosses_two_walls_per_station() {
    let text = example(FEATURES, "radial_ports");
    let stock = (32. * 32. - 26. * 26. + 20. * 20. - 14. * 14.) * 8.;
    // Four positions each remove two radius-one cylinders of length three.
    let b = solid(text, stock - 4. * 2. * 3. * PI, 2);
    let c = measure::mass_properties(&b).centre;
    assert_close(c.x, 0., 1e-7);
    assert_close(c.y, 0., 1e-7);
    assert_close(c.z, 4., 1e-7);
}
