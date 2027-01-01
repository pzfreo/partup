use partup::{evaluate, parse};

#[test]
fn angular_rate_is_a_distinct_dimension_and_divides_to_a_scalar() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version}
part "Rate probe" {{
    let turn_rate = 180 deg/s
    let slower = turn_rate / 3
    let proportion = slower / (20 deg/s)
    sketch p on xy {{ a = rect(2mm * proportion, 7mm) }}
    block = extrude(p, 5mm)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        // 180/3/20 = 3; 6 × 7 × 5 = 210 mm³.
        let m = model.measurements();
        assert_eq!(m.solids, 1);
        assert!((m.volume - 210.).abs() < 1e-7);
        assert_eq!(m.bbox_min, [-3., -3.5, 0.]);
        assert_eq!(m.bbox_max, [3., 3.5, 5.]);
    }
}

#[test]
fn angular_rate_rejects_incompatible_and_malformed_quantities() {
    for version in [2, 3] {
        for expression in [
            "180 deg/s + 4deg",
            "180 deg/s + 2mm",
            "180 deg/s + 2g",
            "180 deg/sx",
            "180 deg/s/",
            "180 deg/s^2",
        ] {
            let source = format!(
                "partdown {version}\npart \"Invalid\" {{\n let rate = {expression}\n sketch p on xy {{ a = rect(4,5) }}\n block = extrude(p,2)\n}}"
            );
            let error = parse(&source)
                .and_then(|part| evaluate(&part, &Default::default()))
                .unwrap_err();
            assert!(error.byte_offset().is_some(), "{expression}: {error}");
        }
    }
}

mod common;

#[test]
fn angular_rate_metadata_and_parameter_reports_preserve_units() {
    for version in [2, 3] {
        let declaration = if version == 2 {
            "param pace: angular_speed = 45 deg/s in 15..90 deg/s"
        } else {
            "param pace = 45 deg/s in 15..90 deg/s"
        };
        let source = format!(
            r#"partdown {version}
part "Rate metadata" {{
    {declaration}
    let fast = pace * 2
    let opposite = -fast
    let s = 2
    let angle = 90deg / s
    sketch p on xy {{ a = rect(2mm*(angle/45deg), 7mm) }}
    block = extrude(p, 5mm)
    let after = opposite / 3
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &[("pace".into(), 60.)].into()).unwrap();
        assert_eq!(
            model.parameters[0].kind,
            partup::ir::ParameterType::AngularSpeed
        );
        assert_eq!(model.parameters[0].value, 60.);
        assert_eq!(
            model.metadata.angular_speeds_deg_per_s,
            [
                ("fast".into(), 120.),
                ("opposite".into(), -120.),
                ("after".into(), -40.)
            ]
            .into()
        );
        assert!((model.measurements().volume - 70.).abs() < 1e-7);
        let dir = common::TempDir::new("angular_rate");
        dir.write("rate.part", source);
        let run = |args: &[&str]| {
            let out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
                .current_dir(dir.path())
                .args(args)
                .arg("--json")
                .output()
                .unwrap();
            assert!(out.status.success(), "{out:?}");
            serde_json::from_slice::<serde_json::Value>(&out.stdout).unwrap()
        };
        for args in [
            &["info", "rate.part", "--set", "pace=60"][..],
            &["check", "rate.part", "--set", "pace=60"],
            &[
                "build",
                "rate.part",
                "-o",
                "rate.step",
                "--verify",
                "--set",
                "pace=60",
            ],
        ] {
            let report = run(args);
            assert_eq!(report["angular_speeds_deg_per_s"]["after"], -40.);
            if args[0] == "info" {
                assert_eq!(report["parameters"][0]["kind"], "AngularSpeed");
                assert_eq!(report["parameters"][0]["value"], 60.);
            }
        }
    }
}

#[test]
fn angular_rate_cannot_be_used_as_length_or_angle() {
    for declaration in [
        "param value: length = 14 deg/s",
        "param value: angle = 14 deg/s",
        "param value: ratio = 14 deg/s",
        "param value: mass = 14 deg/s",
    ] {
        let source = format!(
            "partdown 3 part \"Invalid\" {{ {declaration} sketch p on xy {{ a = rect(4,5) }} block = extrude(p,2) }}"
        );
        let error = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap_err();
        assert!(error.message().contains("expected"), "{error}");
        assert!(error.byte_offset().is_some(), "{error}");
    }
}

#[test]
fn compact_degree_division_keeps_the_bound_divisor_and_precedence() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version}
part "Compact division" {{
    let s = 2
    let a = (120deg/s + 30deg) / (30deg/s)
    let b = (240deg / 60deg/s)
    let f = formula(s, is: 80deg/s)
    let c = f(4) / 20deg
    sketch p on xy {{ a = rect(1mm * (a + b + c), 3mm) }}
    block = extrude(p, 4mm)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        // (60+30)/15=6; 240/60/2=2; 80/4/20=1. Volume 9*3*4.
        assert!((model.measurements().volume - 108.).abs() < 1e-7);
        assert!(model.metadata.angular_speeds_deg_per_s.is_empty());
        let zero = source.replace("let s = 2", "let s = 0");
        let error = evaluate(&parse(&zero).unwrap(), &Default::default()).unwrap_err();
        assert!(error.message().contains("division by zero"), "{error}");
        assert!(error.byte_offset().is_some());
    }
}

#[test]
fn formula_rate_resolution_uses_its_lexical_scope() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version}
part "Rate scope" {{
    let f = formula(n, is: n * 25deg/s)
    let s = 2
    let captured = f(4)
    sketch p on xy {{ a = rect(4mm, 3mm) }}
    block = extrude(p, 2mm)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert_eq!(model.metadata.angular_speeds_deg_per_s["captured"], 100.);
        assert!((model.measurements().volume - 24.).abs() < 1e-7);
    }
}

#[test]
fn compact_division_preserves_indexed_reference_calls_and_angle_ranges() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version}
part "Rate grammar" {{
    let s = [2, 4]
    let a = 80deg/s[1]
    let b = 80deg/s.x
    let divisor = formula(s, is: (240deg/60deg/s))
    let factor = (a+b)/30deg + divisor(2)
    sketch p on xy {{ a = rect(1mm*factor, 3mm) }}
    block = extrude(p, 2mm)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        // (20+40)/30 + (240/60)/2 = 4, yielding 4*3*2 = 24.
        assert!((model.measurements().volume - 24.).abs() < 1e-7);
        let source = format!(
            r#"partdown {version}
part "Rate range" {{
    let s = 2
    param turn: angle = 80deg/s in 20..120deg/s
    sketch p on xy {{ a = rect(1mm*(turn/20deg), 3mm) }}
    block = extrude(p, 2mm)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert_eq!(model.parameters[0].range, [20., 60.]);
        assert!((model.measurements().volume - 12.).abs() < 1e-7);
    }
}

#[test]
fn scaffold_rate_parameters_remain_typed_when_a_divisor_name_is_present() {
    for version in [2, 3] {
        let dir = common::TempDir::new("rate_stub");
        dir.write(
            "rig.asm",
            format!(
                r#"partdown {version}
assembly "Rate scaffold" {{
    use component = part("component.part", s: 3mm, rate: 37deg/s, slow: 0.000000000125deg/s)
}}"#
            ),
        );
        let run = |args: &[&str]| {
            let out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
                .current_dir(dir.path())
                .args(args)
                .arg("--json")
                .output()
                .unwrap();
            assert!(out.status.success(), "{out:?}");
            serde_json::from_slice::<serde_json::Value>(&out.stdout).unwrap()
        };
        run(&["new", "--stubs", "rig.asm"]);
        run(&["check", "component.part"]);
        let report = run(&["info", "component.part"]);
        for (name, value) in [("rate", 37.), ("slow", 0.000000000125)] {
            let p = report["parameters"]
                .as_array()
                .unwrap()
                .iter()
                .find(|p| p["name"] == name)
                .unwrap();
            assert_eq!(p["kind"], "AngularSpeed");
            assert_eq!(p["value"], value);
        }
        run(&["check", "rig.asm"]);
    }
}

#[test]
fn completion_does_not_guess_the_value_of_a_scope_dependent_expression() {
    for version in [2, 3] {
        let dir = common::TempDir::new("rate_completion");
        dir.write(
            "angle.part",
            format!(
                r#"partdown {version}
part "Completion scope" {{
    let s = 4
    param angle_value: angle = 120deg/s in 10..160deg/s "Angle label"
    param length_value: length = 3mm
    sketch p on xy {{ a = rect(length_value, 5mm) }}
    block = extrude(p, 2mm)
}}"#
            ),
        );
        let out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
            .current_dir(dir.path())
            .args(["__complete-params", "angle.part"])
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        let text = String::from_utf8(out.stdout).unwrap();
        let angle = text
            .lines()
            .find(|line| line.starts_with("angle_value=\t"))
            .unwrap();
        assert_eq!(angle, "angle_value=\tAngle Angle label");
        assert!(text.contains("length_value=\tLength = 3 mm"), "{text}");
    }
}

#[test]
fn inch_lookahead_preserves_declared_range_bound_with_compact_rates() {
    for (bindings, bound) in [
        ("let s = 3\n let in = 14mm", "in - 18deg/s / 3deg * 2mm"),
        (
            "let s = 3\n let in = formula(x, is: x + 8mm)",
            "in (4mm) - 18deg/s / 3deg * 1mm",
        ),
        ("let in = 14mm", "in - 24deg/s / 12deg/s * 2mm"),
    ] {
        let source = format!(
            r#"partdown 3
part "Mixed range" {{
    {bindings}
    param height: length = 11 in {bound}..400mm
    sketch p on xy {{ a = rect(4,5) }}
    block = extrude(p, height)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        // In every form the earlier binding supplies 14 or 12 mm and
        // subtraction gives a 10 mm lower bound. The default is 11 mm.
        assert_eq!(model.parameters[0].range, [10., 400.], "{source}");
        assert_eq!(model.parameters[0].value, 11., "{source}");
        assert!((model.measurements().volume - 220.).abs() < 1e-7);
    }
}

#[test]
fn inch_lookahead_keeps_repeated_keyword_when_no_legacy_bound_is_viable() {
    for (binding, declaration) in [
        (
            "let in = 14mm",
            "param height = 0.5 in in - 24deg/s / 12deg/s * 1mm..400mm",
        ),
        (
            "let in = formula(a,b,is:a+b)",
            "param height: length = 0.5 in in (0mm) - 24deg/s / 12deg/s * 1mm..400mm",
        ),
    ] {
        let source = format!(
            r#"partdown 3
part "Inch repeated separator" {{
    {binding}
    {declaration}
    sketch p on xy {{ a = rect(4,5) }}
    block = extrude(p, height)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert_eq!(model.parameters[0].range, [-2., 400.]);
        assert_eq!(model.parameters[0].value, 12.7);
        assert!((model.measurements().volume - 254.).abs() < 1e-7);
    }
}
