mod common;
use partup::{evaluate, parse};
use std::f64::consts::PI;
fn model(version: u8, body: &str) -> partup::Result<partup::Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Diameter revolution\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}
#[test]
fn full_diameter_revolution_is_the_exact_sphere() {
    let radius = 3.4_f64;
    let expected = 4. * PI * radius.powi(3) / 3.;
    for version in [2, 3] {
        for (plane, center) in [
            ("xy(4)", [2.2, -5.1, 4.]),
            ("xz(4)", [2.2, -4., -5.1]),
            ("yz(4)", [4., 2.2, -5.1]),
        ] {
            for angle in ["", ",angle:360 deg", ",angle:-360 deg"] {
                let src = format!(
                    "sketch s on {plane} {{ p=circle(r:3.4,center:[2.2,-5.1]) }} body=revolve(s,axis:y,at:2.2{angle})"
                );
                let m = model(version, &src).unwrap();
                let x = m.measurements();
                assert!((x.volume - expected).abs() < 1e-7);
                for (i, c) in center.iter().enumerate() {
                    assert!((x.bbox_min[i] - (c - radius)).abs() < 1e-8);
                    assert!((x.bbox_max[i] - (c + radius)).abs() < 1e-8);
                }
                let brep = common::verify_step_volume(&m, expected, 1e-6);
                assert_eq!(brep.solid_ids().count(), 1);
                let spheres: Vec<_> = brep
                    .face_ids()
                    .filter_map(|id| match &brep.face(id).surface {
                        springrep::geom::Surface::Sphere(s) => Some(s),
                        _ => None,
                    })
                    .collect();
                assert!(!spheres.is_empty());
                for s in spheres {
                    assert!((s.radius - radius).abs() < 1e-9);
                    assert!(
                        s.frame
                            .origin
                            .dist(springrep::math::Vec3::new(center[0], center[1], center[2]))
                            < 1e-8
                    );
                }
            }
        }
    }
}
#[test]
fn full_diameter_cut_creates_an_enclosed_sphere() {
    let m=model(3,"sketch stock on xy { p=rect(20,20) } body=extrude(stock,20) sketch s on xz { p=circle(r:2,center:[1,10]) } hollow=cut(s,axis:y,at:1)").unwrap();
    let expected = 8000. - 32. * PI / 3.;
    let brep = common::verify_step_volume(&m, expected, 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
    assert!(
        brep.face_ids()
            .any(|id| matches!(brep.face(id).surface, springrep::geom::Surface::Sphere(_)))
    );
}
#[test]
fn partial_and_off_diameter_intersections_still_diagnose() {
    for args in ["axis:y,at:2.2,angle:90 deg", "axis:y,at:2.201"] {
        let src = format!(
            "sketch s on xy {{ p=circle(r:3.4,center:[2.2,-5.1]) }} body=revolve(s,{args})"
        );
        assert!(model(3, &src).is_err(), "{args}");
    }
    let outside = model(
        3,
        "sketch s on xy { p=circle(r:2,center:[7,0]) } body=revolve(s,axis:y)",
    )
    .unwrap();
    assert!((outside.measurements().volume - 56. * PI * PI).abs() < 1e-6);
}

#[test]
fn centered_vector_axis_and_separated_sphere_orbit_keep_exact_volume() {
    // A disk radius 1.25 centered on a diagonal axis through the
    // origin yields a sphere volume 4*pi*1.25^3/3.
    let v = 4. * PI * 1.25_f64.powi(3) / 3.;
    for version in [2, 3] {
        let ball = model(
            version,
            "sketch s on xy { p=circle(r:1.25) } body=revolve(s,axis:[1,1])",
        )
        .unwrap();
        assert_eq!(
            common::verify_step_volume(&ball, v, 1e-7)
                .solid_ids()
                .count(),
            1
        );
        // Four radius-1.25 spheres centered at (+/-8,0,0) and
        // (0,+/-8,0) are disjoint; a quarter-turn orbit is exact.
        let array = model(version, "sketch s on xy { p=circle(r:1.25,center:[8,0]) } body=revolve(s,axis:y,at:8) balls=spin(body,count:4,about:z)").unwrap();
        let m = array.measurements();
        assert!((m.volume - v * 4.).abs() < 1e-6);
        assert_eq!(m.solids, 4);
        for i in 0..3 {
            let r = if i == 2 { 1.25 } else { 9.25 };
            assert!((m.bbox_min[i] + r).abs() < 1e-8);
            assert!((m.bbox_max[i] - r).abs() < 1e-8);
        }
        assert_eq!(
            common::verify_step_volume(&array, v * 4., 1e-6)
                .solid_ids()
                .count(),
            4
        );
    }
}
