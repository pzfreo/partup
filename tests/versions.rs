mod common;
use partup::{
    DocumentKind, LanguageVersion, check_preamble, compile_assembly, document_header, evaluate,
    evaluate_at, is_assembly, parse,
};
use std::{collections::BTreeMap, fs, process::Command};

// Exercise the exact mixed-version files from the preview guide.
fn designs() -> (&'static str, &'static str) {
    let mut files = include_str!("../docs/guide/partdown-3/index.md")
        .split("```text")
        .skip(1)
        .map(|block| block.split_once("```").unwrap().0);
    (files.next().unwrap(), files.next().unwrap())
}

#[test]
fn version_tokens_and_body_kind_are_independent() {
    let (block, _) = designs();
    for (tag, version) in [("2", LanguageVersion::V2), ("3", LanguageVersion::V3)] {
        let s = format!("// partdown 9\npartdown // version\n{tag} assembly \"Links\" {{}}");
        let h = document_header(&s).unwrap();
        assert_eq!(h.kind, DocumentKind::Assembly);
        assert_eq!(h.version, version);
        assert!(is_assembly(&s));
        assert!(parse(&s).is_err());
    }
    for invalid in ["1", "4", "20", "30", "03", "3.1", "3beta", ""] {
        let s = block.replace("partdown 3", &format!("partdown {invalid}"));
        assert!(document_header(&s).is_err(), "{invalid}");
        assert!(parse(&s).is_err());
    }
    assert!(
        document_header("// title\npartdown 42 part")
            .unwrap_err()
            .to_string()
            .contains("2:10: unsupported Partdown version")
    );
}

#[test]
fn explicit_and_inferred_lengths_share_geometry_and_range_checks() {
    let (block, _) = designs();
    let old = block.replace("partdown 3", "partdown 2");
    assert!(parse(&old).is_err());
    assert!(check_preamble(&old).is_err());
    check_preamble(block).unwrap();
    let v2 = parse(&old.replace("width =", "width: length =")).unwrap();
    let v3 = parse(block).unwrap();
    for part in [v2, v3] {
        let m = evaluate(&part, &BTreeMap::from([("width".into(), 9.)])).unwrap();
        assert_eq!(m.dimensions(), [9., 5., 2.]);
        assert!((m.measurements().volume - 90.).abs() < 1e-9);
        assert!(evaluate(&part, &BTreeMap::from([("width".into(), 13.)])).is_err());
    }
    for value in ["8", "4 + 4", "8 inches", "8 ins"] {
        assert!(parse(&block.replace("8 mm", value)).is_err());
    }
    // 8 inches is legal syntax but outside the 4..12 mm range.
    for suffix in ["inch", "in"] {
        let large = parse(&block.replace("8 mm", &format!("8 {suffix}"))).unwrap();
        assert!(evaluate(&large, &Default::default()).is_err());
    }
    let imperial = block
        .replace("8 mm", "0.25 inch")
        .replace("in 4..", "in 0.125inch..")
        .replace("12 mm", "0.5 inch");
    let panel = evaluate(&parse(&imperial).unwrap(), &Default::default()).unwrap();
    assert!((panel.measurements().volume - 63.5).abs() < 1e-9);
    assert!(
        parse(
            &old.replace("width =", "width: length =")
                .replace("8 mm", "0.25 inch")
        )
        .is_err()
    );
    assert!(check_preamble(&block.replace("12 mm", "12 deg")).is_err());
}

#[test]
fn siblings_choose_their_own_versions() {
    let dir = common::TempDir::new("versions");
    let path = dir.join("holder.part");
    let child = dir.join("pad.part");
    let (block, root) = designs();
    fs::write(&path, root).unwrap();
    fs::write(&child, block).unwrap();
    let part = parse(root).unwrap();
    let load = || evaluate_at(&part, &Default::default(), &path);
    assert_eq!(load().unwrap().dimensions(), [10., 5., 2.]);
    let info = Command::new(env!("CARGO_BIN_EXE_partup"))
        .arg("info")
        .arg(&child)
        .arg("--json")
        .output()
        .unwrap();
    assert!(info.status.success());
    let data: serde_json::Value = serde_json::from_slice(&info.stdout).unwrap();
    assert_eq!(data["partdown_version"], 3);
    fs::write(&child, block.replace("partdown 3", "partdown 9")).unwrap();
    let error = load().unwrap_err();
    assert!(
        error.to_string().contains("pad.part")
            && error.to_string().contains("unsupported Partdown version"),
        "{error}"
    );
    fs::write(&child, block.replace("partdown 3", "partdown 2")).unwrap();
    assert!(load().is_err());
}

#[test]
fn v3_assembly_can_use_v2_parts() {
    let source = include_str!("../examples/pair.asm")
        .replace("partdown 2", "partdown 3")
        .replace(
            "use base = part(\"link.part\")",
            "param size = 6 mm use base = part(\"link.part\",span:size)",
        );
    let a = compile_assembly(&source, std::path::Path::new("examples/pair.asm")).unwrap();
    assert_eq!(a.measurements.solids, 2);
    assert!((a.measurements.volume - 20.).abs() < 1e-9);
}

#[test]
fn inference_errors_point_at_the_default() {
    let text = "partdown 3 part \"Pad\" {\n  param width = 8 // mm missing\n  sketch s on xy { p=rect(width,2) } a=extrude(s,1) }";
    for error in [parse(text).unwrap_err(), check_preamble(text).unwrap_err()] {
        assert!(
            error
                .to_string()
                .starts_with("2:17: cannot infer parameter type"),
            "{error}"
        );
    }
}

#[test]
fn mixed_version_overrides_preserve_dimensions_and_late_parameters() {
    let dir = common::TempDir::new("typed");
    let path = dir.join("parent.part");
    let asm = dir.join("root.asm");
    let child = dir.join("pad.part");
    let late = r#"partdown 3 part "Pad" {
        sketch s on xy { face=rect(4 mm,5 mm) }
        let lower=2 mm
        param depth = 8 mm in lower..60 mm
        body=extrude(s,depth)
    }"#;
    fs::write(&child, late).unwrap();
    let pad = parse(late).unwrap();
    assert_eq!(pad.version, LanguageVersion::V3);
    let direct = evaluate_at(&pad, &BTreeMap::from([("depth".into(), 10.)]), &child).unwrap();
    assert_eq!(direct.dimensions(), [4., 5., 10.]);
    let load = |arg: &str| {
        let source = format!(
            r#"partdown 2 part "Parent" {{
            use pad=part("pad.part",depth:{arg})
            stock=import(pad)
            check size.z <= pad.depth
        }}"#
        );
        fs::write(&path, &source).unwrap();
        let part = parse(&source).unwrap();
        assert_eq!(part.version, LanguageVersion::V2);
        evaluate_at(&part, &Default::default(), &path)
    };
    let assembly = |arg: &str| {
        let source =
            format!(r#"partdown 2 assembly "Root" {{ use p=part("pad.part",depth:{arg}) }}"#);
        fs::write(&asm, &source).unwrap();
        compile_assembly(&source, &asm)
    };
    for value in ["10", "10 mm", "1 cm", "2 * 5 mm"] {
        let single = load(value).unwrap();
        let group = assembly(value).unwrap();
        assert_eq!(group.version, LanguageVersion::V2);
        for volume in [single.measurements().volume, group.measurements.volume] {
            assert!((volume - 200.).abs() < 1e-8);
        }
    }
    for value in ["10 deg", "1 rad", "5 deg + 5 deg", "10 mm / 1 mm"] {
        for error in [load(value).unwrap_err(), assembly(value).err().unwrap()] {
            assert!(
                error.to_string().matches("pad.part").count() == 1
                    && error
                        .to_string()
                        .contains("override depth: expected Length"),
                "{error}"
            );
        }
    }
    assert!(
        load("1 mm")
            .unwrap_err()
            .to_string()
            .contains("outside range")
    );
    assert!(
        load("61 mm")
            .unwrap_err()
            .to_string()
            .contains("outside range")
    );
    fs::write(
        dir.join("module.asm"),
        r#"partdown 3 assembly "Module" {
        param size = 8 mm
        use p=part("pad.part",depth:size)
    }"#,
    )
    .unwrap();
    let nested = r#"partdown 2 assembly "Root" { use m=assembly("module.asm",size:1 cm) }"#;
    let a = compile_assembly(nested, &asm).unwrap();
    assert!((a.measurements.volume - 200.).abs() < 1e-8);
    assert!(
        compile_assembly(&nested.replace("1 cm", "1 rad"), &asm)
            .err()
            .unwrap()
            .to_string()
            .contains("override size: expected Length")
    );
    // The same check applies to the older explicit syntax and to parameters
    // declared before the first sketch.
    let early = designs()
        .0
        .replace("partdown 3", "partdown 2")
        .replace("width =", "depth: length =")
        .replace("rect(width,", "rect(depth,");
    fs::write(&child, early).unwrap();
    assert_eq!(load("1 cm").unwrap().dimensions(), [10., 5., 2.]);
    assert!(
        load("10 deg")
            .unwrap_err()
            .to_string()
            .contains("expected Length")
    );
    assert!(
        assembly("10 deg")
            .err()
            .unwrap()
            .to_string()
            .contains("expected Length")
    );
}

#[test]
fn two_distance_bevel_uses_the_reference_cap() {
    use springrep::{check, math::Vec3, measure, step, tol::LINEAR};
    let guide = include_str!("../docs/guide/partdown-3/index.md");
    let src = guide
        .split("## Two-distance chamfers")
        .nth(1)
        .unwrap()
        .split("```text")
        .nth(1)
        .unwrap()
        .split("```")
        .next()
        .unwrap();
    let run = |s: &str| evaluate(&parse(s)?, &Default::default());
    for (a, b) in [(1., 4.), (4., 1.)] {
        let input = src.replace("[1 mm,4 mm]", &format!("[{a} mm,{b} mm]"));
        for (single, selector) in [(false, "block.sides,block.top"), (true, "near:[10,0,9]")] {
            let m = run(&input.replace("block.top,block.sides", selector)).unwrap();
            let body =
                step::read_part(partup::export_step(&m).unwrap().as_bytes(), "cover").unwrap();
            assert!(check::check(&body).is_empty());
            assert_eq!(body.solid_ids().count(), 1);
            // Integrate (20-2at)(14-2at) over the last b mm, or remove
            // one triangular prism for the point-selected edge.
            let removed = if single {
                14. * a * b / 2.
            } else {
                b * (34. * a - 4. * a * a / 3.)
            };
            assert!((measure::volume(&body) - (20. * 14. * 9. - removed)).abs() < 1e-7);
            for p in [Vec3::new(10. - a, 0., 9.), Vec3::new(10., 0., 9. - b)] {
                assert!(measure::edge_at(&body, p).unwrap().1 < LINEAR);
            }
        }
    }
    // Also supported in Partdown 2 per approved threedbuilds.py syntax evidence.
    let v2_m = run(&src.replace("partdown 3", "partdown 2")).unwrap();
    let v2_body = step::read_part(partup::export_step(&v2_m).unwrap().as_bytes(), "cover").unwrap();
    assert!(check::check(&v2_body).is_empty());
    assert!((measure::volume(&v2_body) - (20. * 14. * 9. - 4. * (34. - 4. / 3.))).abs() < 1e-7);
    for bad in [
        src.replace("block.top)", "block.bottom)"),
        src.replace("4 mm]", "0 mm]"),
        src.replace("4 mm]", "4 deg]"),
        src.replace("along:block.top", "along:block.sides"),
        src.replace("chamfer", "fillet"),
    ] {
        assert!(run(&bad).is_err(), "{bad}");
    }
}

#[test]
fn wall_only_shell_keeps_both_closed_boundaries() {
    use springrep::{check, measure, step};
    use std::f64::consts::PI;
    let guide = include_str!("../docs/guide/partdown-3/index.md");
    let case = guide
        .split("## Closed shells")
        .nth(1)
        .unwrap()
        .split("```text")
        .nth(1)
        .unwrap()
        .split("```")
        .next()
        .unwrap();
    let sphere = r#"partdown 3 part "Float" {
        sketch s on xy { half=path([0,-6],arc([0,6],through:[6,0])) }
        ball=revolve(s,axis:y)
        skin=shell(wall:2 mm)
    }"#;
    let run = |s: &str| evaluate(&parse(s)?, &Default::default());
    for (src, volume, area) in [
        (case, 960. - 480., 2. * (120. + 96. + 80. + 80. + 60. + 48.)),
        (sphere, 4. * PI * (216. - 64.) / 3., 4. * PI * (36. + 16.)),
    ] {
        let m = run(src).unwrap();
        let b = step::read_part(partup::export_step(&m).unwrap().as_bytes(), "closed").unwrap();
        assert!(check::check(&b).is_empty());
        assert_eq!(b.solid_ids().count(), 1);
        assert_eq!(b.solid(b.solid_ids().next().unwrap()).shells.len(), 2);
        assert!((measure::volume(&b) - volume).abs() < 1e-7);
        assert!((measure::area(&b) - area).abs() < 1e-7);
        // Also supported in Partdown 2 per approved threedbuilds.py syntax evidence.
        let m2 = run(&src.replace("partdown 3", "partdown 2")).unwrap();
        let b2 = step::read_part(partup::export_step(&m2).unwrap().as_bytes(), "closed").unwrap();
        assert!(check::check(&b2).is_empty());
        assert_eq!(b2.solid(b2.solid_ids().next().unwrap()).shells.len(), 2);
        assert!((measure::volume(&b2) - volume).abs() < 1e-7);
        assert!((measure::area(&b2) - area).abs() < 1e-7);
    }
    let vented = case.replace(
        "case = shell(wall:1 mm)",
        "case = shell(wall:1 mm)
        sketch vent on xy { disk=circle(r:1 mm) }
        bore=cut(vent)",
    );
    let vent = run(&vented).unwrap();
    let b = step::read_part(partup::export_step(&vent).unwrap().as_bytes(), "vent").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    assert_eq!(b.solid(b.solid_ids().next().unwrap()).shells.len(), 1);
    assert!((measure::volume(&b) - (480. - 2. * PI)).abs() < 1e-7);
    for bad in ["0 mm", "-1 mm", "6 mm", "7 mm", "1 deg"] {
        assert!(
            run(&sphere.replace("wall:2 mm", &format!("wall:{bad}"))).is_err(),
            "{bad}"
        );
    }
}

#[test]
fn partdown_3_outer_rim_chamfers_after_downward_xz_pocket() {
    use springrep::{check, math::Vec3, measure, step, tol::LINEAR};
    use std::f64::consts::PI;

    let guide = include_str!("../docs/guide/partdown-3/index.md");
    let src = guide
        .split("## Named outer rims after a pocket cut")
        .nth(1)
        .unwrap()
        .split("```text")
        .nth(1)
        .unwrap()
        .split("```")
        .next()
        .unwrap();

    let part = parse(src).unwrap();
    assert_eq!(part.version, LanguageVersion::V3);
    let m = evaluate(&part, &Default::default()).unwrap();
    let step_data = partup::export_step(&m).unwrap();
    let body = step::read_part(step_data.as_bytes(), "pocketed_frame").unwrap();
    assert!(check::check(&body).is_empty());
    assert_eq!(body.solid_ids().count(), 1);

    // Analytic volume:
    //   outer rounded rect (40 x 24, r = 4): area = 896 + 16*pi, extruded 6 along +Y
    //   pocket rounded rect (32 x 16, r = 2): area = 496 + 4*pi, depth 0.8 from y = 0
    //   straight perimeter = 2 * ((40 - 8) + (24 - 8)) = 96 mm
    //   outer-rim equal chamfer of setback c removes 0.5 * L_s * c^2 + pi * c^2 * (R - c / 3).
    let chamfer_vol = |c: f64| 0.5 * 96.0 * c * c + PI * c * c * (4.0 - c / 3.0);
    let expected =
        6.0 * (896.0 + 16.0 * PI) - 0.8 * (496.0 + 4.0 * PI) - chamfer_vol(0.4) - chamfer_vol(0.3);
    assert!(
        (measure::volume(&body) - expected).abs() < 1e-6,
        "volume {} vs expected {expected}",
        measure::volume(&body)
    );

    let bb = measure::bbox(&body);
    assert!((bb.min.x - (-20.0)).abs() < LINEAR);
    assert!((bb.max.x - 20.0).abs() < LINEAR);
    assert!((bb.min.y - 0.0).abs() < LINEAR);
    assert!((bb.max.y - 6.0).abs() < LINEAR);
    assert!((bb.min.z - (-12.0)).abs() < LINEAR);
    assert!((bb.max.z - 12.0).abs() < LINEAR);

    // Independent boundary checks:
    // - start outer rim (y = 0) takes 0.4 mm setback,
    // - end outer rim (y = 6) takes 0.3 mm setback,
    // - pocket opening (x = ±16, z = ±8, y = 0..0.8) retains sharp unchamfered edges.
    for p in [
        Vec3::new(-20.0, 0.4, 0.0),
        Vec3::new(-19.6, 0.0, 0.0),
        Vec3::new(0.0, 0.4, 12.0),
        Vec3::new(0.0, 0.0, 11.6),
        Vec3::new(-20.0, 5.7, 0.0),
        Vec3::new(-19.7, 6.0, 0.0),
        Vec3::new(0.0, 5.7, 12.0),
        Vec3::new(0.0, 6.0, 11.7),
        Vec3::new(-16.0, 0.0, 0.0),
        Vec3::new(-16.0, 0.8, 0.0),
        Vec3::new(0.0, 0.0, 8.0),
        Vec3::new(0.0, 0.8, 8.0),
    ] {
        let (_, dist) = measure::edge_at(&body, p).unwrap();
        assert!(dist < LINEAR, "expected edge at {p:?}, gap {dist}");
    }

    #[cfg(feature = "ap242")]
    {
        let hpart = haecceity::step::read_step(step_data.as_bytes()).unwrap();
        assert_eq!(hpart.solids.len(), 1);
        let hv = hpart.solid_inertia(0).unwrap().volume;
        assert!((hv - expected).abs() < 1e-5, "haecceity {hv} vs {expected}");
    }
}

#[test]
fn v3_metadata_units_piece_label_and_angle_mass_param_inference() {
    use partup::ir::ParameterType;

    // #212 (GPa modulus), #213 (explicit mm/inch layer height), #214 (piece label in print note),
    // and #215 (v3 angle/mass literal parameter inference with range validation).
    let src = r#"partdown 3
part "MetaUnits" {
  material "Polymer" (density: 1100 kg/m3, modulus: 2.5 GPa, yield: 45 MPa)
  made by print(walls: 3, infill: 40, layer: 0.2 mm, multicolor: true, piece: "cap")
  param tilt = 30 deg in 0..45 deg "Tilt"
  param weight = 2 kg in 0.5 kg..5 kg "Weight"
  param mass_g = 250 g "Small"
  param turn = 0.5 rad "Rad"
  sketch plan on xy { outline = rect(20, 20) }
  base = extrude(plan, 5)
}"#;
    let parsed = parse(src).unwrap();
    let m = evaluate(&parsed, &Default::default()).unwrap();
    assert!((m.measurements().volume - 2000.).abs() < 1e-6);

    // Material modulus converted from GPa -> MPa (2.5 GPa == 2500 MPa).
    let mat = m.metadata.material.as_ref().unwrap();
    assert!((mat.modulus_mpa.unwrap() - 2500.).abs() < 1e-9);
    assert!((mat.yield_mpa.unwrap() - 45.).abs() < 1e-9);

    // Print step retains layer_mm, multicolor, and piece label.
    let step_meta = &m.metadata.routes[0].steps[0];
    assert!((step_meta.layer_mm.unwrap() - 0.2).abs() < 1e-9);
    assert_eq!(step_meta.multicolor, Some(true));
    assert_eq!(step_meta.piece.as_deref(), Some("cap"));

    // Inferred parameter types and canonical values (deg and g).
    let find_param = |name: &str| m.parameters.iter().find(|p| p.name == name).unwrap();
    let tilt = find_param("tilt");
    assert_eq!(tilt.kind, ParameterType::Angle);
    assert!((tilt.value - 30.).abs() < 1e-9);
    assert_eq!(tilt.range, [0., 45.]);
    let weight = find_param("weight");
    assert_eq!(weight.kind, ParameterType::Mass);
    assert!((weight.value - 2000.).abs() < 1e-9);
    assert_eq!(weight.range, [500., 5000.]);
    let small = find_param("mass_g");
    assert_eq!(small.kind, ParameterType::Mass);
    assert!((small.value - 250.).abs() < 1e-9);
    let turn = find_param("turn");
    assert_eq!(turn.kind, ParameterType::Angle);
    assert!((turn.value - 0.5_f64.to_degrees()).abs() < 1e-9);

    // V3 inch layer height converts cleanly to mm.
    let inch_layer = r#"partdown 3 part "InchLayer" {
      made by print(walls: 2, infill: 20, layer: 0.01 inch)
      sketch s on xy { o = rect(10, 10) }
      b = extrude(s, 2)
    }"#;
    let mi = evaluate(&parse(inch_layer).unwrap(), &Default::default()).unwrap();
    assert!((mi.metadata.routes[0].steps[0].layer_mm.unwrap() - 0.254).abs() < 1e-9);

    // Negative controls: incompatible layer unit, out-of-range angle/mass, mismatched range unit.
    let bad_layer = parse(
        r#"partdown 3 part "Bad" {
          made by print(layer: 0.2 deg)
          sketch s on xy { o = rect(10, 10) }
          b = extrude(s, 2)
        }"#,
    )
    .unwrap_err();
    assert!(
        bad_layer
            .to_string()
            .contains("unsupported layer height unit"),
        "{bad_layer}"
    );

    let bad_range = evaluate(
        &parse(
            r#"partdown 3 part "BadRange" {
              param tilt = 60 deg in 0..45 deg
              sketch s on xy { o = rect(10, 10) }
              b = extrude(s, 2)
            }"#,
        )
        .unwrap(),
        &Default::default(),
    );
    assert!(bad_range.is_err());

    let bad_mass_range = evaluate(
        &parse(
            r#"partdown 3 part "BadMass" {
              param w = 6 kg in 0.5 kg..5 kg
              sketch s on xy { o = rect(10, 10) }
              b = extrude(s, 2)
            }"#,
        )
        .unwrap(),
        &Default::default(),
    );
    assert!(bad_mass_range.is_err());

    let bad_unit_mix = evaluate(
        &parse(
            r#"partdown 3 part "BadMix" {
              param w = 2 kg in 0..5 mm
              sketch s on xy { o = rect(10, 10) }
              b = extrude(s, 2)
            }"#,
        )
        .unwrap(),
        &Default::default(),
    );
    assert!(bad_unit_mix.is_err());

    // #212 extra checks: duplicate modulus, overflow, and GPa rejected on yield/ultimate.
    for bad in [
        r#"material "A" (modulus: 2 GPa, modulus: 3 GPa)"#,
        r#"material "A" (modulus: 1e308 GPa)"#,
        r#"material "A" (yield: 1 GPa)"#,
        r#"material "A" (ultimate: 1 GPa)"#,
    ] {
        assert!(
            parse(&format!(
                "partdown 3 part \"M\" {{ {bad} sketch s on xy {{ o = rect(4,4) }} b = extrude(s,2) }}"
            ))
            .is_err(),
            "{bad}"
        );
    }

    // #213 extra checks: v2 allows mm, rejects inch; comment before comma works; unsupported
    // units fail; missing comma reports syntax error rather than unsupported unit.
    let v2_layer = evaluate(
        &parse(
            r#"partdown 2 part "V2Layer" {
              made by print(layer: 0.15 mm // comment
              , walls: 2)
              sketch s on xy { o = rect(10, 10) }
              b = extrude(s, 2)
            }"#,
        )
        .unwrap(),
        &Default::default(),
    )
    .unwrap();
    assert!((v2_layer.metadata.routes[0].steps[0].layer_mm.unwrap() - 0.15).abs() < 1e-9);
    assert_eq!(v2_layer.metadata.routes[0].steps[0].walls, Some(2));
    for bad in [
        r#"partdown 2 part "B" { made by print(layer: 0.01 inch) sketch s on xy { o = rect(4,4) } b = extrude(s,2) }"#,
        r#"partdown 3 part "B" { made by print(layer: 0.2 cm) sketch s on xy { o = rect(4,4) } b = extrude(s,2) }"#,
        r#"partdown 3 part "B" { made by print(layer: 0.2 m) sketch s on xy { o = rect(4,4) } b = extrude(s,2) }"#,
        r#"partdown 3 part "B" { made by print(layer: 0.2 kg) sketch s on xy { o = rect(4,4) } b = extrude(s,2) }"#,
        r#"partdown 3 part "B" { made by print(piece: "a", piece: "b") sketch s on xy { o = rect(4,4) } b = extrude(s,2) }"#,
    ] {
        assert!(parse(bad).is_err(), "{bad}");
    }
    let missing_comma = parse(
        r#"partdown 3 part "B" { made by print(layer: 0.2 walls: 3) sketch s on xy { o = rect(4,4) } b = extrude(s,2) }"#,
    )
    .unwrap_err();
    assert!(
        !missing_comma
            .to_string()
            .contains("unsupported layer height unit"),
        "{missing_comma}"
    );

    // #215 extra checks: preamble check, attached suffixes (`250g`, `2kg`), explicit `: mass`
    // in v2/v3, bare lower bound inheriting upper bound unit (`0.5..5 kg`, `0.5..2 rad`, `0.25..1 inch`),
    // override in grams, and single-letter `g` feature name after numeric binding.
    partup::check_preamble(src).unwrap();
    let attached_and_ranges = r#"partdown 3 part "Ranges" {
      param mass_a = 250g in 100..500g
      param mass_b: mass = 2kg in 0.5..5 kg
      param ang = 1 rad in 0.5..2 rad
      param len = 0.5 inch in 0.25..1 inch
      sketch s on xy { o = rect(10, 10) }
      b = extrude(s, 2)
    }"#;
    let mr = evaluate(&parse(attached_and_ranges).unwrap(), &Default::default()).unwrap();
    let by_name = |k: &str| mr.parameters.iter().find(|p| p.name == k).unwrap();
    assert_eq!(by_name("mass_a").range, [100., 500.]);
    assert_eq!(by_name("mass_b").range, [500., 5000.]);
    assert!((by_name("ang").range[0] - 0.5_f64.to_degrees()).abs() < 1e-9);
    assert!((by_name("ang").range[1] - 2.0_f64.to_degrees()).abs() < 1e-9);
    assert!((by_name("len").range[0] - 6.35).abs() < 1e-9);
    assert!((by_name("len").range[1] - 25.4).abs() < 1e-9);

    // Bare lower bound inheritance must reject 0.1 kg (< 0.5 kg == 500 g).
    let mut ov = std::collections::BTreeMap::new();
    ov.insert("mass_b".into(), 100.); // 100 g < 500 g
    assert!(evaluate(&parse(attached_and_ranges).unwrap(), &ov).is_err());
    ov.insert("mass_b".into(), 1500.); // 1500 g in [500, 5000]
    let mr_ov = evaluate(&parse(attached_and_ranges).unwrap(), &ov).unwrap();
    assert!(
        (mr_ov
            .parameters
            .iter()
            .find(|p| p.name == "mass_b")
            .unwrap()
            .value
            - 1500.)
            .abs()
            < 1e-9
    );

    // Explicit `: mass` works in Partdown 2 too.
    let v2_mass = evaluate(
        &parse(
            r#"partdown 2 part "V2Mass" {
              param payload: mass = 1.5 kg in 0.5..3 kg
              sketch s on xy { o = rect(10, 10) }
              b = extrude(s, 2)
            }"#,
        )
        .unwrap(),
        &Default::default(),
    )
    .unwrap();
    assert_eq!(v2_mass.parameters[0].kind, ParameterType::Mass);
    assert!((v2_mass.parameters[0].value - 1500.).abs() < 1e-9);
    assert_eq!(v2_mass.parameters[0].range, [500., 3000.]);

    // A feature named `g` (or `kg` / `m`) after a bare numeric binding must not be consumed as a unit.
    for feature in ["g", "kg", "m"] {
        let on_newline = format!(
            "partdown 2 part \"Ident\" {{\n  param d: length = 4\n  {feature} = tube(along: [[0,0,0],[10,0,0]], d: d)\n}}"
        );
        let on_same_line = format!(
            "partdown 2 part \"Ident\" {{ let d = 4 {feature} = tube(along: [[0,0,0],[10,0,0]], d: d) }}"
        );
        for s in [on_newline, on_same_line] {
            let mm = evaluate(&parse(&s).unwrap(), &Default::default()).unwrap();
            assert!((mm.measurements().volume - 40. * std::f64::consts::PI).abs() < 1e-6);
        }
    }
}

#[test]
fn v3_inch_abbreviation_and_range_keyword() {
    let source = r#"partdown 3 part "Block" {
      let min_width = 2 mm
      param width = 0.4in in 0.2..0.6 in
      param signed: length = 1 in -2..3
      param legacy: length = 4 in min_width..8 mm
      param offset = -0.5 in in -1..0 in
      param computed: length = 1 in - 15.4 mm in 5..20 mm
      sketch s on xy { p=rect(width, 0.2 in) }
      body=extrude(s, 1 in - 15.4 mm)
    }"#;
    let m = evaluate(&parse(source).unwrap(), &Default::default()).unwrap();
    // 0.4 * 25.4 by 0.2 * 25.4 by (25.4 - 15.4) mm.
    for (actual, expected) in m.dimensions().into_iter().zip([10.16, 5.08, 10.]) {
        assert!((actual - expected).abs() < 1e-9);
    }
    assert!((m.measurements().volume - 516.128).abs() < 1e-8);
    let width = &m.parameters[0];
    assert_eq!(width.range, [0.2 * 25.4, 0.6 * 25.4]);
    assert_eq!(m.parameters[1].range, [-2., 3.]);
    assert_eq!(m.parameters[2].range, [2., 8.]);
    assert_eq!(m.parameters[3].range, [-25.4, 0.]);
    assert_eq!(m.parameters[3].value, -12.7);
    assert!((m.parameters[4].value - 10.).abs() < 1e-9);
    assert!(
        evaluate(
            &parse(source).unwrap(),
            &BTreeMap::from([("width".into(), 16.)])
        )
        .is_err()
    );
    for value in ["0.4ins", "0.4 inches", "0.4 in in", "1e308 in"] {
        let invalid = source.replace("0.4in", value);
        assert!(
            parse(&invalid).unwrap_err().to_string().starts_with("3:"),
            "{value}"
        );
    }
    let missing_keyword = source.replace("param width = 0.4in in", "param width: length = 0.4in");
    assert!(
        parse(&missing_keyword)
            .unwrap_err()
            .to_string()
            .starts_with("3:")
    );
    let v2 = source
        .replace("partdown 3", "partdown 2")
        .replace("param width =", "param width: length =");
    assert!(parse(&v2).is_err());
}

#[test]
fn v3_inch_assembly_override_and_print_layer() {
    let dir = common::TempDir::new("inch_alias");
    let pad = r#"partdown 2 part "Pad" {
      param depth: length = 3 in 1..20
      sketch s on xy { p=rect(3, 4) }
      body=extrude(s, depth)
    }"#;
    fs::write(dir.join("pad.part"), pad).unwrap();
    let source = r#"partdown 3 assembly "Root" {
      param depth = 0.25 in in 0.2 in..0.5 in
      use pad=part("pad.part",depth:depth)
    }"#;
    let assembly = compile_assembly(source, &dir.join("root.asm")).unwrap();
    // 3 * 4 * (0.25 * 25.4) mm³.
    assert!((assembly.measurements.volume - 76.2).abs() < 1e-8);
    let print = pad.replace("partdown 2", "partdown 3").replace(
        "param depth:",
        "made by print(layer: 0.008 in) param depth:",
    );
    let m = evaluate(&parse(&print).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.metadata.routes[0].steps[0].layer_mm, Some(0.008 * 25.4));
}

#[test]
fn inch_alias_preserves_range_bound_named_in_and_requires_separator() {
    let input = r#"partdown 3 part "Control" {
      let in = 5 mm
      param depth: length = 6 in in - 2 mm..200 mm
      sketch s on xy { p=rect(3,4) }
      body=extrude(s,depth)
    }"#;
    let m = evaluate(&parse(input).unwrap(), &Default::default()).unwrap();
    // 6 mm default, lower bound 5 - 2 = 3 mm.
    assert_eq!(m.parameters[0].range, [3., 200.]);
    assert!((m.measurements().volume - 72.).abs() < 1e-9);
    let invalid = input.replace("6 in in - 2 mm", "3in (0)");
    assert!(parse(&invalid).unwrap_err().to_string().starts_with("3:"));
    let valid = invalid.replace("3in (0)", "3in in (0)");
    let m = evaluate(&parse(&valid).unwrap(), &Default::default()).unwrap();
    assert!((m.measurements().volume - 914.4).abs() < 1e-8);
}

#[test]
fn inch_alias_disambiguates_inferred_and_callable_range_bounds() {
    let input = r#"partdown 3 part "Control" {
      let in = 9 mm
      param height = 0.5 in in -1..2 in
      sketch s on xy { p=rect(4,3) }
      body=extrude(s,height)
    }"#;
    let m = evaluate(&parse(input).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.parameters[0].range, [-25.4, 50.8]);
    assert!((m.measurements().volume - 152.4).abs() < 1e-8);
    let typed = input.replace("height = 0.5 in in -1", "height: length = 0.5 in in (0)");
    let m = evaluate(&parse(&typed).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.parameters[0].range, [0., 50.8]);
    assert!((m.measurements().volume - 152.4).abs() < 1e-8);
    let callable = typed
        .replace("let in = 9 mm", "let in = formula(x, is: x + 2 mm)")
        .replace("0.5 in in (0)..2 in", "6 in in (1 mm)..8 mm");
    let m = evaluate(&parse(&callable).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.parameters[0].range, [3., 8.]);
    assert!((m.measurements().volume - 72.).abs() < 1e-8);
    let wrong_arity = typed.replace("let in = 9 mm", "let in = formula(x, y, is: x+y)");
    let m = evaluate(&parse(&wrong_arity).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.parameters[0].range, [0., 50.8]);
    assert!((m.measurements().volume - 152.4).abs() < 1e-8);
}

#[test]
fn inch_alias_preserves_assignment_identifier_across_trivia() {
    let source = r#"partdown 3 part "Control" {
      let diameter = 6 in // feature identifier
      = tube(along:[[0,0,0],[0,0,5]], d:diameter, bend:0)
    }"#;
    let m = evaluate(&parse(source).unwrap(), &Default::default()).unwrap();
    assert!((m.measurements().volume - 45. * std::f64::consts::PI).abs() < 1e-8);
}
