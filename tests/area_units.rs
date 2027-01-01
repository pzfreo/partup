use partup::{evaluate, parse};

#[test]
fn explicit_area_quantities_in_dimensional_arithmetic() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version}
part "Area probe" {{
    let surface = 12mm2
    let depth = (90 mm3 - 18 mm3) / surface
    let width = sqrt(7mm * 7mm - 24 mm2)
    sketch p on xy {{ a = rect(width, 3mm) }}
    block = extrude(p, depth)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        // sqrt(49-24)=5 mm and (90-18)/12=6 mm. Volume 5*3*6=90 mm³.
        let m = model.measurements();
        assert_eq!(m.solids, 1);
        assert!((m.volume - 90.).abs() < 1e-7);
        assert_eq!(m.bbox_min, [-2.5, -1.5, 0.]);
        assert_eq!(m.bbox_max, [2.5, 1.5, 6.]);
    }
}

#[test]
fn area_parameters_keep_their_dimension_and_canonical_value() {
    for (version, declaration) in [
        (2, "param footprint: area = 9 mm2 in 4..25 mm2"),
        (3, "param footprint = 9 mm2 in 4..25 mm2"),
    ] {
        let source = format!(
            r#"partdown {version}
part "Area parameter" {{
    {declaration}
    sketch p on xy {{ a = rect(sqrt(footprint), 2mm) }}
    block = extrude(p, 3mm)
}}"#
        );
        let model = evaluate(
            &parse(&source).unwrap(),
            &[("footprint".into(), 16.)].into(),
        )
        .unwrap();
        assert_eq!(model.parameters[0].kind.as_str(), "Area");
        assert_eq!(model.parameters[0].value, 16.);
        // sqrt(16)*2*3=24 mm³.
        assert!((model.measurements().volume - 24.).abs() < 1e-7);
    }
}

#[test]
fn invalid_area_expressions_have_located_errors() {
    for version in [2, 3] {
        for expression in [
            "3mm2 + 2mm",
            "sqrt(-4 mm2)",
            "3mm2x",
            "3mm4",
            "4 mm2 / 0",
            "sqrt(3mm3)",
        ] {
            let source = format!(
                "partdown {version}\npart \"Invalid\" {{\n let measure = {expression}\n sketch p on xy {{ a = rect(4,5) }}\n block = extrude(p,2)\n}}"
            );
            let error = parse(&source)
                .and_then(|part| evaluate(&part, &Default::default()))
                .unwrap_err();
            assert!(error.byte_offset().is_some(), "{expression}: {error}");
        }
    }
}

#[test]
fn area_suffix_preserves_existing_feature_names_across_trivia() {
    for version in [2, 3] {
        for trivia in [" ", "\n", " // feature assignment\n", "\t\n"] {
            let source = format!(
                "partdown {version}\npart \"Named feature\" {{\n sketch p on xy {{ a = rect(3,7) }}\n let depth = 4 mm2{trivia}= extrude(p,depth)\n}}"
            );
            let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
            // 3*7*4 = 84 mm³.
            assert!((model.measurements().volume - 84.).abs() < 1e-7);
        }
    }
}

mod common;

#[test]
fn scaffold_preserves_small_area_defaults() {
    for version in [2, 3] {
        let dir = common::TempDir::new("area_stub");
        dir.write("rig.asm", format!("partdown {version}\nassembly \"Area scaffold\" {{\n use component = part(\"component.part\", footprint: 0.00000000037mm2)\n}}"));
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
        let report = run(&["info", "component.part"]);
        let parameter = &report["parameters"][0];
        assert_eq!(parameter["kind"], "Area");
        assert_eq!(parameter["default"], 0.00000000037);
        assert_eq!(parameter["value"], 0.00000000037);
        run(&["check", "rig.asm"]);
    }
}

#[test]
fn attached_area_suffix_cannot_become_a_feature_name() {
    for version in [2, 3] {
        for trivia in [" ", "\n", " // assignment\n"] {
            let source = format!(
                "partdown {version}\npart \"Attached area\" {{\n sketch p on xy {{ a = rect(2,9) }}\n let depth = 3mm2{trivia}= extrude(p,depth)\n}}"
            );
            let error = parse(&source)
                .and_then(|part| evaluate(&part, &Default::default()))
                .unwrap_err();
            assert!(error.byte_offset().is_some(), "{error}");
        }
    }
}
