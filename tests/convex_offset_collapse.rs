mod common;
use partup::{compile, parse};
use springrep::geom::Surface;
use std::f64::consts::PI;

fn check(source: &str, area: f64, radii: &[f64]) {
    let model = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    let volume = area * 3.;
    assert_eq!(model.topology().solids, 1);
    common::assert_close(model.model().measurements().volume, volume, 1e-7);
    let brep = common::verify_step_text_volume(&model.export_step().unwrap(), volume, 1e-7);
    let mut cylinders: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Cylinder(c) => Some(c.radius),
            _ => None,
        })
        .collect();
    cylinders.sort_by(f64::total_cmp);
    assert_eq!(cylinders.len(), radii.len());
    for (&a, &b) in cylinders.iter().zip(radii) {
        common::assert_close(a, b, 1e-8);
    }
}

#[test]
fn convex_uniform_rounds_collapse_to_exact_shifted_lines() {
    for version in [2, 3] {
        for (inset, area, radii) in [
            (1., 180. - 4. * (1. - PI / 4.), vec![1.; 4]),
            (2., 128., vec![]),
            (3., 84., vec![]),
        ] {
            let source = format!(
                "partdown {version} part \"Convex inset\" {{ sketch s on xy {{ p=offset(polygon([[-10,-6],[10,-6],[10,6],[-10,6]],corner:2),-{inset}) }} body=extrude(s,3) }}"
            );
            check(&source, area, &radii);
        }
    }
}

#[test]
fn unequal_corner_radii_preserve_surviving_circular_support() {
    // Each surviving right-angle radius removes (1−π/4)r².
    // At inward 2, radii 3 and 4 retain concentric 1 and 2.
    for (inset, area, radii) in [
        (2., 155. + 5. * PI / 4., vec![1., 2.]),
        (3., 111. + PI / 4., vec![1.]),
        (4., 72., vec![]),
    ] {
        for points in [
            "[[-10,-7],[10,-7],[10,7],[-10,7]],corner:[1,3,4,0.5]",
            "[[-10,7],[10,7],[10,-7],[-10,-7]],corner:[0.5,4,3,1]",
        ] {
            let source = format!(
                "partdown 3 part \"Unequal inset\" {{ sketch s on yz {{ p=offset(polygon({points}),-{inset}) }} body=extrude(s,3) }}"
            );
            check(&source, area, &radii);
        }
    }
}

#[test]
fn inset_consuming_entire_region_remains_a_diagnostic() {
    let source = "partdown 3 part \"Consumed inset\" { sketch s on xy { p=offset(polygon([[-10,-7],[10,-7],[10,7],[-10,7]],corner:[1,3,4,0.5]),-7) } body=extrude(s,3) }";
    assert!(
        compile(&parse(source).unwrap(), &Default::default())
            .unwrap_err()
            .byte_offset()
            .is_some()
    );
}
