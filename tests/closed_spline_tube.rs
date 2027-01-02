mod common;

use partup::{evaluate, parse};

#[test]
fn closed_periodic_circular_tubes_have_no_end_caps() {
    // Equal chord: the quarter-span Hermite coordinates for R=8 are
    // x=R*(1-1.5t²+0.5t³), y=R*(1.5t-0.5t³).
    // The unequal spatial case uses the independently solved cyclic
    // derivative system and Simpson integration (10000 panels per span).
    // A circular normal section has volume pi*r² times total rail length.
    for version in [2, 3] {
        for (path, expected_volume) in [
            (
                "[[8,0,0],[0,8,0],[-8,0,0],[0,-8,0],[8,0,0]]",
                38.92729834065049,
            ),
            (
                "[[8,0,1],[0,10,0],[-9,0,-2],[0,-7,0],[8,0,1]]",
                41.89093856869309,
            ),
        ] {
            let source = format!(
                "partdown {version} part \"Closed rail\" {{ wire=tube(along:spline({path}),d:1) }}"
            );
            let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
            let brep = common::verify_step_volume(&model, expected_volume, 0.05);
            assert_eq!(brep.solid_ids().count(), 1);
            assert!(
                brep.face_ids()
                    .all(|f| !matches!(brep.face(f).surface, springrep::geom::Surface::Plane(_)))
            );
        }
    }
}

#[test]
fn repeated_station_is_only_allowed_for_actual_loop_closure() {
    for path in [
        "[[0,0,0],[4,0,0],[0,0,0]]",
        "[[0,0,0],[4,0,0],[4,0,0],[0,4,0],[0,0,0]]",
        "[[0,0,0],[4,0,0],[0,4,0],[4,0,0],[0,0,0]]",
        "[[-6,-6,0],[6,6,0],[-6,6,0],[6,-6,0],[-6,-6,0]]",
    ] {
        let source =
            format!("partdown 2 part \"Invalid rail\" {{ wire=tube(along:spline({path}),d:1) }}");
        assert!(
            evaluate(&parse(&source).unwrap(), &Default::default()).is_err(),
            "{path}"
        );
    }
}

#[test]
fn off_grid_transverse_centerline_crossing_is_rejected() {
    let source = "partdown 2 part \"Crossing rail\" { wire=tube(along:spline([[-9,-7,0],[7,5,0],[-5,9,0],[9,-4,0],[-9,-7,0]]),d:0.15) }";
    assert!(evaluate(&parse(source).unwrap(), &Default::default()).is_err());
}

#[test]
fn periodic_diamond_clearance_is_scale_and_pose_invariant() {
    for (radius, diameter, center) in [(0.6_f64, 0.062_f64, [4., -3., 2.]), (90., 4., [0., 0., 0.])]
    {
        let [x, y, z] = center;
        let source = format!(
            "partdown 3 part \"Pose rail\" {{ wire=tube(along:spline([[{x},{}, {z}],[{x},{y},{}],[{x},{},{z}],[{x},{y},{}],[{x},{},{z}]]),d:{diameter}) }}",
            y + radius,
            z + radius,
            y - radius,
            z - radius,
            y + radius
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let length = 49.56377561701968 * radius / 8.;
        let volume = std::f64::consts::PI * (diameter * 0.5).powi(2) * length;
        common::verify_step_volume(&model, volume, (volume * 1e-4).max(1e-7));
    }
}

#[test]
fn a_thin_periodic_tube_retains_genus_and_strict_audit() {
    // R5 planar diamond, section radius .009. Independent exact arc
    // length scales from the analytic quarter-cubic volume control.
    let source = "partdown 3 part \"Thin diamond\" { wire=tube(along:spline([[5,0,0],[0,5,0],[-5,0,0],[0,-5,0],[5,0,0]]),d:0.018) }";
    let compiled = partup::compile(&parse(source).unwrap(), &Default::default()).unwrap();
    assert_eq!(compiled.topology().genus, 1);
    let report = compiled.audit(&partup::AuditOptions::default());
    assert!(
        report.solid_valid && !report.has_errors(),
        "{:?}",
        report.warnings
    );
    assert!(report.warnings.iter().any(|w| w.code == "thin_wall"));
    let expected = 49.56377561701968 * (5. / 8.) * std::f64::consts::PI * 0.009_f64.powi(2);
    let brep = common::verify_step_text_volume(&compiled.export_step().unwrap(), expected, 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
}
