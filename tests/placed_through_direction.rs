mod common;
use partup::{evaluate, parse};
use std::f64::consts::PI;

fn model(version: u8, body: &str) -> partup::Result<partup::Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Through drill direction\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

// Three disjoint ribs, volume (2+3+4)*10*8. A fourth
// off-axis block has volume 2*4*3 and extends into the negative
// half-space, but cannot intersect the centered diameter-1.5 bore.
const RIBS: &str = "
    sketch a on yz(1) { p=rect(10,8) } first=extrude(a,2)
    sketch b on yz(7) { p=rect(10,8) } second=extrude(b,3)
    sketch c on yz(13) { p=rect(10,8) } third=extrude(c,4)
    sketch d on yz(-6) { p=rect(4,3,center:[20,0]) } off=extrude(d,2)
";

#[test]
fn one_sided_depthless_drill_visits_every_occupied_rib() {
    let expected = 744. - 9. * PI * 0.75_f64.powi(2);
    for version in [2, 3] {
        for sign in [1, -1] {
            let body = format!(
                "{RIBS} frame seat=place(origin:[0,0,0],z:[{sign},0,0],x:[0,1,0]) bore=hole(seat,at:[0,0],d:1.5)"
            );
            let m = model(version, &body).unwrap();
            let brep = common::verify_step_volume(&m, expected, 1e-6);
            assert_eq!(brep.solid_ids().count(), 4);
            let cylinders: Vec<_> = brep
                .face_ids()
                .filter_map(|id| match &brep.face(id).surface {
                    springrep::geom::Surface::Cylinder(c) => Some(c),
                    _ => None,
                })
                .collect();
            assert_eq!(cylinders.len(), 3);
            for c in cylinders {
                assert!((c.radius - 0.75).abs() < 1e-9);
                assert!(c.frame.origin.y.abs() < 1e-9 && c.frame.origin.z.abs() < 1e-9);
                assert!((c.frame.z.x.abs() - 1.).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn boundary_and_two_sided_oriented_legacy_cases() {
    // At the boundary of a 5x6x3 block, a positive-normal only hole
    // removes 3*pi*0.5^2. Flipping the normal gives the same through hole.
    for sign in [1, -1] {
        let m = model(3,&format!("sketch a on xy {{ p=rect(5,6) }} stock=extrude(a,3) bore=hole(place(origin:[0,0,0],z:[0,0,{sign}],x:[1,0,0]),at:[0,0],d:1)")).unwrap();
        let brep = common::verify_step_volume(&m, 90. - 0.75 * PI, 1e-7);
        assert_eq!(brep.solid_ids().count(), 1);
    }
    // Two-sided material remains the historical directed negative
    // hole rather than automatically drilling both directions.
    let m=model(3,"sketch a on xy(-4) { p=rect(5,6) } lower=extrude(a,2) sketch b on xy(2) { p=rect(5,6) } upper=extrude(b,2) bore=hole(place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]),at:[0,0],d:1)").unwrap();
    let b = common::verify_step_volume(&m, 120. - 0.5 * PI, 1e-7);
    assert_eq!(b.solid_ids().count(), 2);
}

#[test]
fn explicit_depth_and_missed_stock_stay_diagnostic() {
    let stock = "sketch a on xy { p=rect(5,6) } stock=extrude(a,3)";
    for hole in [
        "bore=hole(place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]),at:[0,0],d:1,depth:1,counterbore_d:1.4,counterbore_depth:0.4)",
        "bore=hole(place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]),at:[20,0],d:1)",
    ] {
        let error = model(3, &format!("{stock} {hole}")).unwrap_err();
        assert!(error.location().byte.is_some());
    }
    let m = model(
        3,
        &format!(
            "{stock} bore=hole(place(origin:[0,0,3],z:[0,0,1],x:[1,0,0]),at:[0,0],d:1,depth:1,counterbore_d:1.4,counterbore_depth:0.4)"
        ),
    )
    .unwrap();
    common::verify_step_volume(&m, 90. - PI * (0.25 + (0.49 - 0.25) * 0.4), 1e-7);
}

#[test]
fn each_station_uses_its_own_occupied_half_ray() {
    // Two 4x4x2 blocks on opposite sides of the frame, with
    // distinct transverse stations. Each bore removes 2*pi*(.6)^2.
    let src = "sketch a on xy(2) { p=rect(4,4,center:[-6,0]) } upper=extrude(a,2) sketch b on xy(-4) { p=rect(4,4,center:[6,0]) } lower=extrude(b,2) bore=hole(place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]),at:[[-6,0],[6,0]],d:1.2)";
    let m = model(3, src).unwrap();
    let b = common::verify_step_volume(&m, 64. - 4. * PI * 0.6_f64.powi(2), 1e-7);
    assert_eq!(b.solid_ids().count(), 2);
}
