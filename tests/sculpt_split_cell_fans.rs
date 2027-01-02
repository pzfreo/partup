mod common;
use partup::{compile, parse};

fn bore(version: u8, detail: f64, x: f64) -> String {
    format!(
        "partdown {version} part \"Original ellipsoid bore\" {{ body=sculpt([ball([0,0,0],d:[4.6,5.8,4.2]),cut(ball([{x},-0.8,0.4],d:[1.6,12,1.8]))],blend:0,detail:{detail}) }}"
    )
}

#[test]
fn transverse_sharp_bore_has_one_connected_tunnel() {
    // Normalize the stock to a unit ball. Cutter projected radius
    // and center have total rho=.78761011504<1. Its transverse
    // gradient bound Q=6.16280035417 exceeds stock ratio1.27822694571.
    // Lengthening the cutter preserves transversality and deforms it
    // to a cylinder through the strictly interior projected ellipse:
    // one connected annular material body, genus one.
    // Independent projected-ellipse volume integration converges
    // to approximately47.883 mm³ (midpoint grid 640:47.882575894).
    for version in [2, 3] {
        for (detail, tol) in [(0.27, 4.8), (0.135, 2.4)] {
            let c = compile(
                &parse(&bore(version, detail, 0.7)).unwrap(),
                &Default::default(),
            )
            .unwrap();
            assert_eq!(c.topology().solids, 1);
            assert_eq!(c.topology().genus, 1);
            assert_eq!(c.topology().shells, 1);
            assert_eq!(c.topology().voids, 0);
            let m = c.model().measurements();
            for (got, expected) in m.dimensions.into_iter().zip([4.6, 5.8, 4.2]) {
                common::assert_close(got, expected, detail);
            }
            let volume = m.volume;
            common::assert_close(volume, 47.883, tol);
            common::verify_step_text_volume(&c.export_step().unwrap(), volume, 1e-4);
        }
    }
}

#[test]
fn reflected_transverse_bore_retains_the_same_analytic_topology() {
    let c = compile(&parse(&bore(3, 0.27, -0.7)).unwrap(), &Default::default()).unwrap();
    assert_eq!(c.topology().solids, 1);
    assert_eq!(c.topology().genus, 1);
    assert_eq!(c.topology().shells, 1);
    assert_eq!(c.topology().voids, 0);
    let volume = c.model().measurements().volume;
    common::assert_close(volume, 47.883, 4.8);
    common::verify_step_text_volume(&c.export_step().unwrap(), volume, 1e-4);
}

#[test]
fn permuted_tunnel_axis_preserves_certified_topology() {
    // Cyclic coordinate permutation of the analytic original transfers the
    // integral and transversality bounds unchanged to the X longitudinal axis.
    let src = "partdown 3 part \"Original permuted bore\" { body=sculpt([ball([0,0,0],d:[5.8,4.2,4.6]),cut(ball([-0.8,0.4,0.7],d:[12,1.8,1.6]))],blend:0,detail:0.27) }";
    let c = compile(&parse(src).unwrap(), &Default::default()).unwrap();
    let t = c.topology();
    assert_eq!((t.solids, t.shells, t.genus, t.voids), (1, 1, 1, 0));
    let m = c.model().measurements();
    common::assert_close(m.volume, 47.883, 4.8);
    for (got, expected) in m.dimensions.into_iter().zip([5.8, 4.2, 4.6]) {
        common::assert_close(got, expected, 0.27);
    }
    common::verify_step_text_volume(&c.export_step().unwrap(), m.volume, 1e-4);
}
