mod common;

use partup::{compile_assembly, evaluate, parse};

const SPUR: &str = r#"partdown 3
part "Wide miniature pinion" {
  sketch profile on xy { g=gear(10,module:1.4,pressure_angle:22 deg,backlash:0.08,turn:7 deg) }
  body=extrude(profile,3.2)
}"#;

#[test]
fn conceptual_spur_below_rack_limit_keeps_its_exact_polygon() {
    // pitch r=7, root=5.25, tip=8.4, base=7*cos(22 deg). For each tooth,
    // t_j=j/4*sqrt((tip/base)^2-1), R_j=base*sqrt(1+t_j^2), I_j=t_j-atan(t_j).
    // Half-angle H=(pi*1.4/2-0.08)/(2*7)+tan(22 deg)-22 deg (in radians).
    // The two flanks contribute sum R_j R_{j+1} sin(I_{j+1}-I_j) to the area.
    // The tip and root chord contributions are tip^2 sin(2(H-I_4))/2 and
    // root^2 sin(2*pi/10-2H)/2. Multiply their sum by 10 and height 3.2.
    // Rack undercut test: 10 sin^2(22 deg)<2, yet all polygon angles are valid.
    let part = parse(SPUR).unwrap();
    let model = evaluate(&part, &Default::default()).unwrap();
    let m = model.measurements();
    assert_eq!(m.solids, 1);
    let brep = common::verify_step_volume(&model, 456.4842554274326, 1e-7);
    assert_eq!(brep.face_ids().count(), 122); // 12 straight edges per tooth, 2 caps.
    for (actual, expected) in m
        .bbox_min
        .into_iter()
        .zip([-8.36996574167203, -8.30007078620154, 0.])
    {
        common::assert_close(actual, expected, 1e-8);
    }
    for (actual, expected) in m
        .bbox_max
        .into_iter()
        .zip([8.36996574167203, 8.30007078620154, 3.2])
    {
        common::assert_close(actual, expected, 1e-8);
    }
}

#[test]
fn shifted_odd_tooth_gear_can_be_used_by_a_v2_assembly() {
    let dir = common::TempDir::new("low_tooth_gear");
    let part = r#"partdown 3 part "Shifted miniature" {
      sketch profile on xy { g=gear(9,module:1.1,shift:0.3,backlash:0.11,turn:-11 deg) }
      body=extrude(profile,2.7)
    }"#;
    dir.write("pinion.part", part);
    // pitch=4.95, root=3.905, tip=6.38, pressure=20 degrees. Same exact
    // chord area as above with 2*m*x*tan(20 deg) in pitch tooth thickness.
    // Rack threshold 9 sin^2(20 deg)<2(1-.3). The polygon's tip half angle
    // remains positive at .01764356794 rad, so the flank does not cross.
    let volume = 214.65337001938258;
    let model = evaluate(&parse(part).unwrap(), &Default::default()).unwrap();
    let b = common::verify_step_volume(&model, volume, 1e-7);
    assert_eq!(b.face_ids().count(), 110);
    let assembly = compile_assembly(
        r#"partdown 2 assembly "Module" {use pinion=part("pinion.part")}"#,
        &dir.join("module.asm"),
    )
    .unwrap();
    assert_eq!(assembly.measurements.solids, 1);
    common::assert_close(assembly.measurements.volume, volume, 1e-7);
}

#[test]
fn low_count_has_geometric_limits_and_legacy_diagnostics() {
    let tiny = r#"partdown 3 part "Three lobe" {
      sketch s on xy { g=gear(3,module:1,backlash:0.01) }
      body=extrude(s,1)
    }"#;
    // Root=.25, pitch=1.5, tip=2.5, and positive root gap and tip width.
    // The chord area formula above with n=3 gives 6.97872595034331 mm^2.
    let model = evaluate(&parse(tiny).unwrap(), &Default::default()).unwrap();
    let b = common::verify_step_volume(&model, 6.97872595034331, 1e-8);
    assert_eq!(b.face_ids().count(), 38);
    for (input, diagnostic) in [
        (tiny.replace("gear(3,", "gear(2,"), "3 to 128 teeth"),
        (SPUR.replace("partdown 3", "partdown 2"), "undercut"),
        (
            SPUR.replace("turn:7 deg", "turn:7 deg,cone:1 deg,arcs:false"),
            "undercut",
        ),
        (
            SPUR.replace("backlash:0.08", "backlash:10"),
            "invalid teeth",
        ),
        (
            SPUR.replace("backlash:0.08", "backlash:-0.08"),
            "nonnegative backlash",
        ),
    ] {
        let error = evaluate(&parse(&input).unwrap(), &Default::default()).unwrap_err();
        assert!(error.message().contains(diagnostic), "{error}");
        let sketch_line = input
            .lines()
            .position(|line| line.contains("sketch"))
            .unwrap()
            + 1;
        assert_eq!(
            error.location().resolve_line_col(&input).map(|p| p.0),
            Some(sketch_line)
        );
    }
}
