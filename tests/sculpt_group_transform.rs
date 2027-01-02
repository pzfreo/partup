mod common;
use partup::{evaluate, parse};

fn model(version: u8, expression: &str) -> partup::Model {
    let source = format!(
        "partdown {version} part \"Rotated group\" {{ body=sculpt({expression},blend:0,detail:0.04) }}"
    );
    evaluate(&parse(&source).unwrap(), &Default::default()).unwrap()
}

#[test]
fn single_axis_group_turn_transforms_relative_origins_before_translation() {
    for version in [2, 3] {
        let grouped = model(
            version,
            "[group([ball([-3,1,0],d:1.3),ball([2,-1,1],d:1.8)],blend:0,turn:[0,0,90 deg],at:[6,5,3])]",
        );
        let expanded = model(version, "[ball([5,2,3],d:1.3),ball([7,7,4],d:1.8)]");
        let volume = (4. / 3.) * std::f64::consts::PI * (0.65_f64.powi(3) + 0.9_f64.powi(3));
        let m = grouped.measurements();
        assert!(
            (m.volume - volume).abs() < volume * 0.015,
            "sampled {} vs analytic {volume}",
            m.volume
        );
        assert!(
            (m.volume - expanded.measurements().volume).abs() < 1e-5 * volume,
            "group {:?} direct {:?}",
            m,
            expanded.measurements()
        );
        for i in 0..3 {
            assert!((m.bbox_min[i] - expanded.measurements().bbox_min[i]).abs() < 1e-7);
            assert!((m.bbox_max[i] - expanded.measurements().bbox_max[i]).abs() < 1e-7);
        }
        let brep = common::verify_step_volume(&grouped, volume, volume * 0.015);
        assert_eq!(brep.solid_ids().count(), 2);
    }
}

#[test]
fn group_turn_rotates_slab_profile_and_nested_child_center() {
    let grouped = model(
        3,
        "[group([slab(rect(2,3),1,on:xy,at:[1,0,0]),group([ball([-3,0,0],d:2)],blend:0)],blend:0,turn:[0,0,90 deg],at:[4,5,2])]",
    );
    let expanded = model(3, "[slab(rect(3,2),1,on:xy,at:[4,6,2]),ball([4,2,2],d:2)]");
    assert!(
        (grouped.measurements().volume - expanded.measurements().volume).abs() < 1e-4,
        "group {:?} direct {:?}",
        grouped.measurements(),
        expanded.measurements()
    );
    let brep = common::verify_step_volume(&grouped, 6. + 4. * std::f64::consts::PI / 3., 0.2);
    assert_eq!(brep.solid_ids().count(), 2);
}

#[test]
fn unsupported_group_rotation_combinations_are_diagnosed() {
    for expression in [
        "[group([ball([1,2,3],d:2)],turn:[20 deg,30 deg,0])]",
        "[group([ball([1,2,3],d:2)],turn:[0,0,90 deg],turn:[0,0,45 deg])]",
        "[group([ball([1,2,3],d:2,pair:true)],turn:[0,0,90 deg])]",
        "[group([ball([1,2,3],d:2)],pair:true,turn:[0,0,90 deg])]",
    ] {
        let source = format!(
            "partdown 3 part \"Unsupported rotation\" {{ body=sculpt({expression},blend:0,detail:0.1) }}"
        );
        let result = parse(&source).and_then(|ast| evaluate(&ast, &Default::default()));
        assert!(result.is_err(), "{expression}");
    }
}

#[test]
fn duplicate_option_keywords_cannot_consume_a_later_option() {
    for version in [2, 3] {
        for options in [
            "pair:false,pair turn:[0,0,-90 deg]",
            "blend:0,blend turn:[0,0,-90 deg]",
            "pair:false,pair blend:0",
            "blend:0,blend at:[1,2,3]",
        ] {
            let source = format!(
                "partdown {version} part \"Duplicate sculpt options\" {{ body=sculpt([group([ball([2,0,0],d:2)],{options})],blend:0,detail:0.1) }}"
            );
            let error = parse(&source).expect_err("duplicate option must fail");
            assert!(error.location().byte.is_some());
        }
    }
}

#[test]
fn negative_axis_turn_has_the_expected_signed_displacement() {
    // Rotate local (2,1,0) clockwise a quarter turn to (1,-2,0),
    // then translate to (5,4,3). Radius one gives volume 4π/3.
    let grouped = model(
        3,
        "[group([ball([2,1,0],d:2)],turn:[0,0,-90 deg],at:[4,6,3])]",
    );
    let expected = model(3, "[ball([5,4,3],d:2)]");
    assert_eq!(grouped.measurements(), expected.measurements());
    let brep = common::verify_step_volume(&grouped, 4. * std::f64::consts::PI / 3., 0.063);
    assert_eq!(brep.solid_ids().count(), 1);
}
