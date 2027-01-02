//! Clean-room integration tests for Issue #351:
//! - AP242 semantic thread export for tapped holes (`hole(..., thread: ...)`)
//! - Expanded ISO metric coarse (M1–M64), metric fine (`M<D>x<P>`), and Unified fractional threads
//! - AP242 export of `designation`, `material` (+ density), and declared `mass`
//! - Signed `plus:` / `minus:` bands below/above nominal
//! - `.near(...)` / `.sides.near(...)` / `.walls.near(...)` / `.wall.near(...)` and inferred `.end` thickness in `size(...)`
//! - `--features experimental` gating & AP242 export for `tolerance <id> = thread(...)`

use partup::{ErrorKind, compile, parse};
use std::collections::BTreeMap;

fn compile_ok(src: &str) -> partup::Compiled {
    let part = parse(src).unwrap_or_else(|e| panic!("parse failed: {e}\nsource:\n{src}"));
    compile(&part, &BTreeMap::new())
        .unwrap_or_else(|e| panic!("compile failed: {e}\nsource:\n{src}"))
}

#[test]
fn expanded_thread_designations_and_rejections() {
    let cases = [
        ("M1.6", 1.25_f64),
        ("M3.5", 2.9),
        ("M14", 12.0),
        ("M16", 14.0),
        ("M20", 17.5),
        ("M10x1", 9.0),
        ("M12x1.5", 10.5),
        ("1/4-20", 5.08),
        ("3/4-16", 17.4625),
        ("M4-7H LH", 3.3),
    ];
    for (spec, expected_pilot) in cases {
        let src = format!(
            r#"partdown 2
part "TapBlock" {{
    sketch s on xy {{ p = rect(60, 60) }}
    stock = extrude(s, 10)
    tap = hole(stock.top, at: [0, 0], thread: "{spec}")
}}"#
        );
        let c = compile_ok(&src);
        assert_eq!(
            c.model().metadata.threads.get("tap").map(String::as_str),
            Some(spec)
        );
        let expected_vol =
            60.0 * 60.0 * 10.0 - std::f64::consts::PI * (expected_pilot / 2.0).powi(2) * 10.0;
        let actual_vol = c.model().measurements().volume;
        assert!(
            (actual_vol - expected_vol).abs() < 1e-3,
            "{spec}: expected volume {expected_vol}, got {actual_vol}"
        );
    }

    for bad in [
        "M7",
        "M99",
        "UNC",
        "M4x3",
        "1/3-20",
        "2/8-20",
        "M+4x0.7",
        "M4x+0.7",
        "M1e1x1",
        "1/4-2e1",
        "M0.1x0.01",
        "M2000x2",
        "1/4-1000",
    ] {
        let src = format!(
            r#"partdown 2
part "BadTap" {{
    sketch s on xy {{ p = rect(30, 30) }}
    stock = extrude(s, 10)
    tap = hole(stock.top, at: [0, 0], thread: "{bad}")
}}"#
        );
        assert!(parse(&src).is_err(), "expected parse rejection for {bad:?}");
    }
}

#[test]
fn signed_plus_minus_limits_below_and_above_nominal() {
    let below = r#"partdown 2
part "MajorLimit" {
    sketch s on xy { c = circle(d: 4) }
    body = extrude(s, 12)
    tolerance major = size(body.sides, plus: -0.022 mm, minus: 0.162 mm)
}"#;
    let c = compile_ok(below);
    let dev = &c.model().pmi.size_deviations[0];
    assert!((dev.plus - (-0.022)).abs() < 1e-12);
    assert!((dev.minus - 0.162).abs() < 1e-12);

    let above = r#"partdown 2
part "AboveNominal" {
    sketch s on xy { r = rect(30, 30) }
    plate = extrude(s, 10)
    bore = hole(plate.top, at: [0, 0], d: 10)
    tolerance tight = size(bore.wall, plus: 0.05 mm, minus: -0.01 mm)
}"#;
    let c2 = compile_ok(above);
    let dev2 = &c2.model().pmi.size_deviations[0];
    assert!((dev2.plus - 0.05).abs() < 1e-12);
    assert!((dev2.minus - (-0.01)).abs() < 1e-12);

    // `-0.0` is normalized to `+0.0` in stored IR deviations.
    let neg_zero = r#"partdown 2
part "NegZeroLimit" {
    sketch s on xy { c = circle(d: 10) }
    body = extrude(s, 12)
    tolerance z = size(body.sides, plus: -0.0 mm, minus: 0.05 mm)
}"#;
    let cz = compile_ok(neg_zero);
    assert!(!cz.model().pmi.size_deviations[0].plus.is_sign_negative());
    assert_eq!(cz.model().pmi.size_deviations[0].plus, 0.0);

    // Inverted band (upper <= lower) and non-positive physical lower limit must fail.
    for bad_tol in [
        "tolerance bad = size(body.sides, plus: -0.05 mm, minus: 0.05 mm)",
        "tolerance bad = size(body.sides, plus: -0.10 mm, minus: 0.05 mm)",
        "tolerance bad = size(body.sides, plus: 0.0 mm, minus: 4.0 mm)",
    ] {
        let src = format!(
            r#"partdown 2
part "BadLimit" {{
    sketch s on xy {{ c = circle(d: 4) }}
    body = extrude(s, 12)
    {bad_tol}
}}"#
        );
        let ast = parse(&src).unwrap();
        assert!(
            compile(&ast, &BTreeMap::new()).is_err(),
            "expected failure for {bad_tol}"
        );
    }
}

#[test]
fn size_accepts_near_and_sides_near_and_end_thickness() {
    // `.sides.near(...)` on a shaft + stepped shaft disambiguation.
    let src = r#"partdown 2
part "SteppedPin" {
    let length = 20 mm
    let pt = formula(x, y, z, is: [x, y, z])
    sketch s on xy { c = circle(d: 6) }
    body = extrude(s, length)
    sketch s2 on body.top { c2 = circle(d: 10) }
    collar = extrude(s2, 8)
    tolerance fit_a = size(body.sides.near([3 mm, 0, length / 2]), fit: "m6")
    tolerance fit_b = size(collar.near(pt(5 mm, 0, 24 mm)), plus: -0.01 mm, minus: 0.04 mm)
    tolerance thick_t = size(collar.end, plus: 0, minus: 0.02 mm)
}"#;
    let c = compile_ok(src);
    assert_eq!(c.model().pmi.fits.len(), 1);
    assert_eq!(c.model().pmi.fits[0].class, "m6");
    assert!((c.model().pmi.fits[0].diameter - 6.0).abs() < 1e-6);
    assert!(!c.model().pmi.fits[0].internal);
    assert_eq!(c.model().pmi.size_deviations.len(), 2);
    assert!((c.model().pmi.size_deviations[0].diameter - 10.0).abs() < 1e-6);
    assert!(c.model().pmi.size_deviations[1].thickness);
    assert!((c.model().pmi.size_deviations[1].diameter - 8.0).abs() < 1e-6);

    // `.walls.near(...)` on a bore.
    let bore_src = r#"partdown 2
part "BoredBlock" {
    sketch s on xy { r = rect(30, 30) }
    plate = extrude(s, 10)
    sketch b on plate.top { c = circle(d: 12) }
    bore = cut(b)
    tolerance bf = size(bore.walls.near([6 mm, 0, 5 mm]), fit: "H7")
}"#;
    let cb = compile_ok(bore_src);
    assert_eq!(cb.model().pmi.fits.len(), 1);
    assert!(cb.model().pmi.fits[0].internal);
    assert_eq!(cb.model().pmi.fits[0].class, "H7");
    assert!((cb.model().pmi.fits[0].diameter - 12.0).abs() < 1e-6);

    // Role sense filtering with `.near(...)`: `.walls.near` must never pick an external wall,
    // and `.sides.near` must never pick an internal bore.
    let wrong_sense_walls = r#"partdown 2
part "WrongWallsSense" {
    sketch s on xy {
        o = circle(d: 20)
        i = circle(d: 10)
        ring = o - i
    }
    tube = extrude(s, 10)
    tolerance bad = size(tube.walls.near([10 mm, 0, 5 mm]), fit: "H7")
}"#;
    assert!(compile(&parse(wrong_sense_walls).unwrap(), &BTreeMap::new()).is_err());

    let wrong_sense_sides = r#"partdown 2
part "WrongSidesSense" {
    sketch s on xy {
        o = circle(d: 20)
        i = circle(d: 10)
        ring = o - i
    }
    tube = extrude(s, 10)
    tolerance bad = size(tube.sides.near([5 mm, 0, 5 mm]), fit: "g6")
}"#;
    assert!(compile(&parse(wrong_sense_sides).unwrap(), &BTreeMap::new()).is_err());

    // Coaxial equal-diameter stepped journals: ambiguous without `.near(...)`,
    // distinct with `.near(...)` on each journal.
    let stepped_ambig = r#"partdown 2
part "SteppedShaftAmbig" {
    sketch prof on xz {
        p = polygon([[0, 0], [5, 0], [5, 20], [8, 20], [8, 40], [5, 40], [5, 60], [0, 60]])
    }
    shaft = revolve(prof, axis: y)
    tolerance bad = size(shaft.sides, fit: "g6")
}"#;
    let ambig_err = compile(&parse(stepped_ambig).unwrap(), &BTreeMap::new()).unwrap_err();
    assert!(
        ambig_err.to_string().contains("ambiguous"),
        "expected ambiguity error, got: {ambig_err}"
    );
}

#[test]
fn external_thread_pmi_requires_experimental_feature() {
    let src = r#"partdown 2
part "Bolt" {
    sketch s on xy { c = circle(d: 4) }
    shank = extrude(s, 16)
    tolerance ext = thread(shank.sides, "M4", length: 12 mm)
}"#;
    if cfg!(feature = "experimental") {
        let c = compile_ok(src);
        assert_eq!(c.model().pmi.threads.len(), 1);
        assert_eq!(c.model().pmi.threads[0].spec, "M4");
        assert!(!c.model().pmi.threads[0].internal);
        assert_eq!(c.model().pmi.threads[0].length, Some(12.0));
    } else {
        let err = parse(src).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::FeatureDisabled);
        assert!(
            err.to_string().contains("feature `experimental`"),
            "unexpected error: {err}"
        );
    }
}

#[cfg(feature = "ap242")]
mod ap242_roundtrip {
    use super::*;
    use haecceity::{
        express,
        p21::{Attribute, Document, RawEntity},
        pmi::{self, *},
        step,
    };
    use partup::{evaluate, export_ap242, export_step};

    fn read_verified_ap242(text: &str) -> (Document, PartPmi) {
        let defs = step::read_part_definitions(text.as_bytes()).unwrap();
        let doc = Document::parse(text.as_bytes().to_vec()).unwrap();
        assert!(
            doc.file_schema().unwrap()[0].starts_with("AP242_"),
            "expected AP242 schema"
        );
        let violations = express::validate_document(&doc);
        assert!(violations.is_empty(), "EXPRESS violations: {violations:?}");
        let read = pmi::read(&doc, &defs).unwrap();
        assert!(
            read.findings.is_empty(),
            "pmi::read findings: {:?}",
            read.findings
        );
        assert_eq!(read.parts.len(), 1);
        (doc, read.parts.into_iter().next().unwrap())
    }

    #[test]
    fn tapped_holes_round_trip_through_ap242_with_pitch_class_and_depth() {
        // 1. Single through M4 tapped hole
        let thru_src = r#"partdown 2
part "NutM4" {
    sketch s on xy { h = ngon(6, across: 7) }
    body = extrude(s, 3.2)
    tap = hole(body.top, at: [0, 0], thread: "M4")
}"#;
        let c = compile_ok(thru_src);
        let text = c.export_step().unwrap();
        let (_doc, p) = read_verified_ap242(&text);
        assert_eq!(p.threads.len(), 1);
        let thr = &p.threads[0];
        assert_eq!(thr.side, ThreadSide::Internal);
        assert_eq!(thr.form, "M");
        assert_eq!(thr.fit_class, "6H");
        assert_eq!(thr.hand, Hand::Right);
        assert_eq!(thr.qualifier.as_deref(), Some("M4x0.7"));
        assert!((thr.major_diameter.mm() - 4.0).abs() < 1e-6);
        assert!((thr.pitch_diameter.as_ref().unwrap().mm() - 3.5453).abs() < 1e-4);
        assert!((thr.minor_diameter.as_ref().unwrap().mm() - 3.2422).abs() < 1e-4);
        assert!(thr.partial_area.is_some());
        assert_eq!(
            p.features[thr.partial_area.unwrap().0],
            p.features[thr.feature.0]
        );

        let mfg = p
            .attributes
            .iter()
            .find(|a| a.name == "thread manufacturing")
            .expect("missing thread manufacturing attribute set");
        assert!(mfg.items.iter().any(|(k, v)| {
            k == "pitch"
                && matches!(v, AttributeValue::Measure(val) if (val.si() - 0.7).abs() < 1e-6)
        }));
        assert!(mfg.items.iter().any(|(k, v)| {
            k == "through" && matches!(v, AttributeValue::Text(s) if s == "true")
        }));
        assert!(text.contains("THREAD("));
        assert!(text.contains("'M4x0.7'"));
        assert!(text.contains("'6H'"));
        assert!(text.contains("'thread manufacturing'"));

        // 2. Blind counterbored M4 tapped hole (pilot only, excludes counterbore wall!)
        let blind_src = r#"partdown 2
part "BlindCbTap" {
    sketch s on xy { r = rect(24, 24) }
    block = extrude(s, 18)
    tap = hole(block.top, at: [0, 0], thread: "M4", depth: 12, counterbore_d: 8, counterbore_depth: 4)
}"#;
        let cb = compile_ok(blind_src);
        let text_b = cb.export_step().unwrap();
        let (_doc_b, pb) = read_verified_ap242(&text_b);
        assert_eq!(pb.threads.len(), 1);
        let tb = &pb.threads[0];
        let Feature::Items(anchors) = &pb.features[tb.feature.0] else {
            panic!("expected Feature::Items");
        };
        // Only the pilot cylindrical wall face (1 face), NOT the counterbore cylinder or bottom cap.
        assert_eq!(anchors.len(), 1);
        let mfg_b = pb
            .attributes
            .iter()
            .find(|a| a.name == "thread manufacturing")
            .expect("missing thread manufacturing on blind counterbored hole");
        assert!(mfg_b.items.iter().any(|(k, v)| {
            k == "thread length"
                && matches!(v, AttributeValue::Measure(val) if (val.si() - 8.0).abs() < 1e-6)
        }));
        assert!(!mfg_b.items.iter().any(|(k, _)| k == "through"));

        // 3. Patterned 4x M5 tapped holes + left-hand fine metric M10x1-7H LH
        let pat_src = r#"partdown 2
part "PatternTap" {
    sketch s on xy { r = rect(50, 50) }
    plate = extrude(s, 10)
    mounts = hole(plate.top, at: ring(center: [0, 0], d: 34, count: 4), thread: "M5")
    center_tap = hole(plate.top, at: [0, 0], thread: "M10x1-7H LH")
}"#;
        let cp = compile_ok(pat_src);
        let text_p = cp.export_step().unwrap();
        let (_doc_p, pp) = read_verified_ap242(&text_p);
        assert_eq!(pp.threads.len(), 2);
        let m5 = pp
            .threads
            .iter()
            .find(|t| t.qualifier.as_deref() == Some("M5x0.8"))
            .unwrap();
        let Feature::Items(m5_anchors) = &pp.features[m5.feature.0] else {
            panic!();
        };
        assert_eq!(m5_anchors.len(), 4);
        let m10 = pp
            .threads
            .iter()
            .find(|t| t.qualifier.as_deref() == Some("M10x1"))
            .unwrap();
        assert_eq!(m10.fit_class, "7H");
        assert_eq!(m10.hand, Hand::Left);
        assert!(pp.attributes.iter().any(|a| {
            a.name == "thread manufacturing"
                && a.on == Some(NoteOwner::Feature(m10.feature))
                && a.items.iter().any(|(k, v)| {
                    k == "pitch"
                        && matches!(v, AttributeValue::Measure(val) if (val.si() - 1.0).abs() < 1e-6)
                })
                && a.items
                    .iter()
                    .any(|(k, v)| k == "through" && matches!(v, AttributeValue::Text(s) if s == "true"))
        }));
    }

    #[test]
    fn designation_material_density_and_mass_round_trip_and_suppress_omission_warning() {
        let src = r#"partdown 2
part "ISO_Nut" {
    designation "ISO 4032 - M4 - 8"
    material "Grade 8 Steel" (density: 7.85 g/cm3)
    mass 1.25 g
    sketch s on xy { h = ngon(6, across: 7) }
    body = extrude(s, 3.2)
    tap = hole(body.top, at: [0, 0], thread: "M4")
}"#;
        let c = compile_ok(src);
        let text = c.export_step().unwrap();
        let (doc, p) = read_verified_ap242(&text);

        // Material + density
        let mat = p.material.as_ref().expect("missing AP242 material");
        assert_eq!(mat.id, "Grade 8 Steel");
        let density = mat.density.as_ref().expect("missing AP242 density");
        assert!((density.value.to_f64() - 7.85).abs() < 1e-6);

        // Designation in UDA AttributeSet AND in PRODUCT.description
        let desig_attr = p
            .attributes
            .iter()
            .find(|a| a.name == "designation" && a.on.is_none())
            .expect("missing designation attribute");
        assert_eq!(
            desig_attr.items,
            vec![(
                "designation".to_owned(),
                AttributeValue::Text("ISO 4032 - M4 - 8".to_owned())
            )]
        );
        let product_desc = doc.iter().find_map(|(_, record)| match record {
            RawEntity::Simple {
                name, attributes, ..
            } if name == "PRODUCT" => match attributes.get(2) {
                Some(Attribute::String(s)) => Some(s.clone()),
                _ => None,
            },
            _ => None,
        });
        assert_eq!(product_desc.as_deref(), Some("ISO 4032 - M4 - 8"));

        // Mass in UDA AttributeSet in grams
        let mass_attr = p
            .attributes
            .iter()
            .find(|a| a.name == "mass" && a.on.is_none())
            .expect("missing mass attribute");
        assert!(mass_attr.items.iter().any(|(k, v)| {
            k == "mass"
                && matches!(
                    v,
                    AttributeValue::OtherMeasure { measure, value, unit }
                    if measure == "mass_measure"
                        && unit == "gram"
                        && (value.to_f64() - 1.25).abs() < 1e-6
                )
        }));

        // CLI build emits ZERO "omitted from STEP" warning when all declared metadata is in STEP.
        let dir = std::env::temp_dir().join(format!("partup_351_meta_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let part_path = dir.join("nut.part");
        let step_path = dir.join("nut.step");
        std::fs::write(&part_path, src).unwrap();
        let out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
            .args([
                "build",
                part_path.to_str().unwrap(),
                "-o",
                step_path.to_str().unwrap(),
                "--json",
            ])
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "build failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let json: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
        let warnings = json["warnings"].as_array().unwrap();
        assert!(
            !warnings
                .iter()
                .any(|w| w.as_str().unwrap_or("").contains("omitted from STEP")),
            "unexpected STEP omission warning: {warnings:?}"
        );

        // Adding a colour DOES warn specifically about colour being omitted from STEP.
        let colored_path = dir.join("nut_color.part");
        let colored_step = dir.join("nut_color.step");
        std::fs::write(
            &colored_path,
            src.replace("mass 1.25 g", "mass 1.25 g\n    color \"#808080\""),
        )
        .unwrap();
        let out2 = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
            .args([
                "build",
                colored_path.to_str().unwrap(),
                "-o",
                colored_step.to_str().unwrap(),
                "--json",
            ])
            .output()
            .unwrap();
        assert!(out2.status.success());
        let json2: serde_json::Value = serde_json::from_slice(&out2.stdout).unwrap();
        let warnings2 = json2["warnings"].as_array().unwrap();
        assert!(
            warnings2
                .iter()
                .any(|w| w.as_str().unwrap_or("").contains("colour")),
            "expected colour omission warning, got {warnings2:?}"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn signed_deviations_near_fits_and_end_thickness_round_trip_in_ap242() {
        let src = r#"partdown 2
part "LimitsAndNear" {
    let length = 20 mm
    sketch s on xy(-10.4 mm) { r = circle(d: 6) }
    body = extrude(s, 10 mm)
    tolerance major = size(body.sides.near([3 mm, 0, -5 mm]), plus: -0.022 mm, minus: 0.162 mm)
    tolerance thick = size(body.end, plus: 0, minus: 0.02 mm)
}"#;
        let c = compile_ok(src);
        let text = c.export_step().unwrap();
        let (_doc, p) = read_verified_ap242(&text);
        assert_eq!(p.dimensions.len(), 2);

        let diam_dim = p
            .dimensions
            .iter()
            .find(|d| {
                matches!(
                    d.kind,
                    DimensionKind::Size {
                        kind: SizeKind::Diameter,
                        ..
                    }
                )
            })
            .unwrap();
        assert!((diam_dim.nominal.as_ref().unwrap().si() - 6.0).abs() < 1e-6);
        let DimTolerance::Deviations(bounds) = &diam_dim.tolerance else {
            panic!();
        };
        assert!((bounds.upper().si() - (-0.022)).abs() < 1e-6);
        assert!((bounds.lower().si() - (-0.162)).abs() < 1e-6);

        let thick_dim = p
            .dimensions
            .iter()
            .find(|d| {
                matches!(
                    d.kind,
                    DimensionKind::Size {
                        kind: SizeKind::Thickness,
                        ..
                    }
                )
            })
            .unwrap();
        assert!((thick_dim.nominal.as_ref().unwrap().si() - 10.0).abs() < 1e-6);
        let DimensionKind::Size { feature, .. } = thick_dim.kind else {
            panic!();
        };
        let Feature::Items(cap_faces) = &p.features[feature.0] else {
            panic!();
        };
        assert_eq!(
            cap_faces.len(),
            2,
            "thickness must attach both opposing caps"
        );
    }

    #[test]
    fn plain_parts_without_threads_designation_material_mass_or_pmi_stay_ap214() {
        for src in [
            include_str!("../examples/blank.part"),
            include_str!("../examples/pin.part"),
            r#"partdown 2
part "PlainHole" {
    sketch s on xy { r = rect(20, 20) }
    b = extrude(s, 8)
    h = hole(b.top, at: [0, 0], d: 4)
}"#,
        ] {
            let m = evaluate(&parse(src).unwrap(), &Default::default()).unwrap();
            let plain_step = export_step(&m).unwrap();
            assert!(plain_step.contains("AUTOMOTIVE_DESIGN"));
            assert!(!plain_step.contains("AP242_MANAGED"));
            assert!(!plain_step.contains("THREAD"));

            let explicit_ap242 = export_ap242(&m).unwrap();
            let (_doc, p) = read_verified_ap242(&explicit_ap242);
            assert!(p.threads.is_empty());
            assert!(p.material.is_none());
            assert!(p.attributes.is_empty());
        }

        // Whitespace-only material or designation stays on plain AP214.
        let blank_meta = r#"partdown 2
part "BlankMeta" {
    designation "   "
    material "   "
    sketch s on xy { r = rect(20, 20) }
    b = extrude(s, 8)
}"#;
        let cm = compile_ok(blank_meta);
        assert!(!cm.uses_ap242_for_step());
        let step_blank = cm.export_step().unwrap();
        assert!(step_blank.contains("AUTOMOTIVE_DESIGN"));
        assert!(!step_blank.contains("AP242_MANAGED"));
    }

    #[test]
    fn offset_caps_and_clipped_torus_export_cleanly_in_auto_ap242() {
        // 1a: Unreferenced linear cap moved by `offset(...)` must not fail auto-AP242 export.
        let offset_src = r#"partdown 2
part "OffsetCapMaterial" {
    material "PLA" (density: 1.24 g/cm3)
    sketch s on xy { r = rect(20, 20) }
    stock = extrude(s, 10)
    tall = offset(stock.top, by: 5 mm)
}"#;
        let c = compile_ok(offset_src);
        let text = c.export_step().unwrap();
        let (_doc, p) = read_verified_ap242(&text);
        assert_eq!(p.material.as_ref().unwrap().id, "PLA");

        // 1b: Clipped torus with `material` still receives periodic-trim partitioning and passes round-trip.
        let torus_src = r#"partdown 2
part "ClippedSeal" {
    material "NBR" (density: 1.15 g/cm3)
    sketch ring_s on xz { c = circle(d: 6, center: [12, 0]) }
    ring = revolve(ring_s, axis: y)
    sketch clip_s on xy(-10) { b = move(rect(10, 8), by: [12, 0]) }
    clipped = cut(clip_s)
}"#;
        let ct = compile_ok(torus_src);
        let text_t = ct.export_step().unwrap();
        let (_doc_t, pt) = read_verified_ap242(&text_t);
        assert_eq!(pt.material.as_ref().unwrap().id, "NBR");
        let (ok, report, _) = ct.verify_step_roundtrip(text_t.as_bytes()).unwrap();
        assert!(ok, "clipped torus AP242 roundtrip failed: {report:?}");
    }

    #[test]
    fn coaxial_journals_and_post_finish_current_body_near_attach_distinct_canonical_faces() {
        // 2a: Two coaxial equal-diameter journals separated by a middle collar get distinct fits and face anchors.
        let stepped_src = r#"partdown 2
part "SteppedShaft" {
    sketch prof on xz {
        p = polygon([[0, 0], [5, 0], [5, 20], [8, 20], [8, 40], [5, 40], [5, 60], [0, 60]])
    }
    shaft = revolve(prof, axis: y)
    tolerance front = size(shaft.sides.near([5 mm, 0, 10 mm]), fit: "g6")
    tolerance rear = size(shaft.sides.near([5 mm, 0, 50 mm]), fit: "k6")
}"#;
        let cs = compile_ok(stepped_src);
        let text_s = cs.export_step().unwrap();
        let (_doc_s, ps) = read_verified_ap242(&text_s);
        assert_eq!(ps.dimensions.len(), 2);
        let feats: Vec<_> = ps
            .dimensions
            .iter()
            .map(|d| match d.kind {
                DimensionKind::Size { feature, .. } => ps.features[feature.0].clone(),
                _ => panic!("expected Size"),
            })
            .collect();
        assert_ne!(
            feats[0], feats[1],
            "front and rear journals must attach to distinct face sets"
        );

        // 2c + 6b: Targeting `<current_body>.sides.near(...)` after `chamfer(...)` resolves to the
        // true owning cylinder feature and emits canonical `.sides` / `.wall` face labels.
        let post_chamfer = r#"partdown 2
part "ChamferedShaft" {
    sketch s on xy { c = circle(d: 10) }
    shaft = extrude(s, 30)
    finished = chamfer(edges(shaft.top, shaft.sides), 1 mm)
    tolerance f = size(finished.sides.near([5 mm, 0, 15 mm]), fit: "g6")
}"#;
        let cf = compile_ok(post_chamfer);
        assert_eq!(cf.model().pmi.fits[0].feature, "shaft");
        let text_f = cf.export_step().unwrap();
        let (_doc_f, pf) = read_verified_ap242(&text_f);
        assert_eq!(pf.dimensions.len(), 1);
        assert!(text_f.contains("'shaft.sides'"));
        assert!(!text_f.contains("finished.near"));
        assert!(!text_f.contains("shaft.near"));

        // Verify canonical `.wall` label on `.walls.near(...)` bore fit.
        let bore_near = r#"partdown 2
part "CanonicalWall" {
    sketch s on xy { r = rect(30, 30) }
    plate = extrude(s, 10)
    sketch b on plate.top { c = circle(d: 12) }
    bore = cut(b)
    tolerance bf = size(bore.walls.near([6 mm, 0, 5 mm]), fit: "H7")
}"#;
        let cb = compile_ok(bore_near);
        let text_b = cb.export_step().unwrap();
        let (_doc_b, _pb) = read_verified_ap242(&text_b);
        assert!(text_b.contains("'bore.wall'"));
        assert!(!text_b.contains("'bore.walls'"));
    }

    #[test]
    fn countersunk_blind_and_through_punched_tapped_holes_report_accurate_depth() {
        // 3a: Countersunk blind M4 tapped hole subtracts countersink cone depth:
        // pilot_d = 3.3 -> r = 1.65; cs_d = 8.0 -> R = 4.0; 90 deg -> sink_depth = 2.35; 12 - 2.35 = 9.65 mm.
        let cs_src = r#"partdown 2
part "CsBlindTap" {
    sketch s on xy { r = rect(24, 24) }
    block = extrude(s, 18)
    tap = hole(block.top, at: [0, 0], thread: "M4", depth: 12, countersink_d: 8)
}"#;
        let c = compile_ok(cs_src);
        let text = c.export_step().unwrap();
        let (_doc, p) = read_verified_ap242(&text);
        let mfg = p
            .attributes
            .iter()
            .find(|a| a.name == "thread manufacturing")
            .unwrap();
        assert!(
            mfg.items.iter().any(|(k, v)| {
                k == "thread length"
                    && matches!(v, AttributeValue::Measure(val) if (val.si() - 9.65).abs() < 1e-4)
            }),
            "expected thread length 9.65 mm, got: {:?}",
            mfg.items
        );

        // 3b: Finite depth punching completely through thin stock (including counterbored) becomes `"through": "true"`.
        for punch_src in [
            r#"partdown 2
part "PunchThroughPlain" {
    sketch s on xy { r = rect(24, 24) }
    plate = extrude(s, 8)
    tap = hole(plate.top, at: [0, 0], thread: "M4", depth: 20)
}"#,
            r#"partdown 2
part "PunchThroughCb" {
    sketch s on xy { r = rect(24, 24) }
    plate = extrude(s, 8)
    tap = hole(plate.top, at: [0, 0], thread: "M4", depth: 20, counterbore_d: 8, counterbore_depth: 3)
}"#,
        ] {
            let cp = compile_ok(punch_src);
            let text_p = cp.export_step().unwrap();
            let (_doc_p, pp) = read_verified_ap242(&text_p);
            let mfg_p = pp
                .attributes
                .iter()
                .find(|a| a.name == "thread manufacturing")
                .unwrap();
            assert!(
                mfg_p.items.iter().any(|(k, v)| {
                    k == "through" && matches!(v, AttributeValue::Text(s) if s == "true")
                }),
                "expected through=true for punch-through hole, got: {:?}",
                mfg_p.items
            );
            assert!(!mfg_p.items.iter().any(|(k, _)| k == "thread length"));
        }
    }

    #[test]
    fn small_and_high_precision_material_density_round_trips() {
        for (name, density) in [("Aerogel", 0.0001_f64), ("Alloy", 7.85123456_f64)] {
            let src = format!(
                r#"partdown 2
part "DensityPart" {{
    material "{name}" (density: {density} g/cm3)
    sketch s on xy {{ r = rect(10, 10) }}
    b = extrude(s, 5)
}}"#
            );
            let c = compile_ok(&src);
            let text = c.export_step().unwrap();
            let (_doc, p) = read_verified_ap242(&text);
            let mat = p.material.as_ref().unwrap();
            assert_eq!(mat.id, name);
            let got = mat.density.as_ref().unwrap().value.to_f64();
            assert!(
                (got - density).abs() <= density * 1e-9 + 1e-12,
                "{name}: expected density {density}, got {got}"
            );
        }
    }

    #[cfg(feature = "experimental")]
    #[test]
    fn experimental_per_bore_override_on_patterned_tapped_holes() {
        let src = r#"partdown 2
part "PatternOverride" {
    sketch s on xy { r = rect(50, 50) }
    plate = extrude(s, 10)
    mounts = hole(plate.top, at: ring(center: [0, 0], d: 34, count: 4), thread: "M5")
    tolerance special = thread(mounts.walls.near([19.1 mm, 0, 5 mm]), "M5", class: "7H")
}"#;
        let c = compile_ok(src);
        let text = c.export_step().unwrap();
        let (_doc, p) = read_verified_ap242(&text);
        assert_eq!(p.threads.len(), 2);
        let special = p.threads.iter().find(|t| t.fit_class == "7H").unwrap();
        let default = p.threads.iter().find(|t| t.fit_class == "6H").unwrap();
        let Feature::Items(spec_faces) = &p.features[special.feature.0] else {
            panic!();
        };
        let Feature::Items(def_faces) = &p.features[default.feature.0] else {
            panic!();
        };
        assert_eq!(spec_faces.len(), 1);
        assert_eq!(def_faces.len(), 3);
        for f in spec_faces {
            assert!(
                !def_faces.contains(f),
                "overridden bore face must not also carry default 6H thread"
            );
        }
    }

    #[cfg(feature = "experimental")]
    #[test]
    fn experimental_external_shaft_thread_round_trips_through_ap242() {
        let src = r#"partdown 2
part "BoltM4" {
    designation "ISO 4017 - M4x16 - 8.8"
    material "Grade 8.8 Steel" (density: 7.85 g/cm3)
    sketch head_s on xy { h = ngon(6, across: 7) }
    head = extrude(head_s, 2.8)
    sketch shank_s on head.top { c = circle(d: 4) }
    shank = extrude(shank_s, 16)
    tolerance ext = thread(shank.sides.near([2 mm, 0, 10 mm]), "M4", length: 12 mm)
}"#;
        let c = compile_ok(src);
        let text = c.export_step().unwrap();
        let (_doc, p) = read_verified_ap242(&text);
        assert_eq!(p.threads.len(), 1);
        let thr = &p.threads[0];
        assert_eq!(thr.side, ThreadSide::External);
        assert_eq!(thr.form, "M");
        assert_eq!(thr.fit_class, "6g");
        assert_eq!(thr.hand, Hand::Right);
        assert_eq!(thr.qualifier.as_deref(), Some("M4x0.7"));
        assert!((thr.major_diameter.mm() - 4.0).abs() < 1e-6);
        let mfg_ext = p
            .attributes
            .iter()
            .find(|a| {
                a.name == "thread manufacturing" && a.on == Some(NoteOwner::Feature(thr.feature))
            })
            .expect("missing external thread manufacturing attributes");
        assert!(mfg_ext.items.iter().any(|(k, v)| {
            k == "pitch"
                && matches!(v, AttributeValue::Measure(val) if (val.si() - 0.7).abs() < 1e-6)
        }));
        assert!(mfg_ext.items.iter().any(|(k, v)| {
            k == "thread length"
                && matches!(v, AttributeValue::Measure(val) if (val.si() - 12.0).abs() < 1e-6)
        }));
    }

    #[cfg(feature = "survey")]
    #[test]
    fn survey_reports_exported_threads_material_designation_and_mass() {
        let src = r#"partdown 2
part "SurveyNut" {
    designation "ISO 4032 - M4 - 8"
    material "A2-70 Stainless" (density: 7.9 g/cm3)
    mass 0.9 g
    sketch s on xy { h = ngon(6, across: 7) }
    body = extrude(s, 3.2)
    tap = hole(body.top, at: [0, 0], thread: "M4")
}"#;
        let c = compile_ok(src);
        let report = c.survey().unwrap();
        assert!(report.pmi.has_pmi);
        assert!(
            report
                .pmi
                .material
                .as_deref()
                .is_some_and(|m| m.contains("A2-70 Stainless") && m.contains("7.9")),
            "unexpected material: {:?}",
            report.pmi.material
        );
        assert_eq!(report.pmi.threads.len(), 1);
        assert!(
            report.pmi.threads[0].summary.contains("M4x0.7-6H"),
            "unexpected thread summary: {}",
            report.pmi.threads[0].summary
        );
        assert!(
            report
                .pmi
                .notes
                .iter()
                .any(|n| n.summary.contains("ISO 4032 - M4 - 8")),
            "missing designation in survey notes: {:?}",
            report.pmi.notes
        );
        assert!(
            report
                .pmi
                .notes
                .iter()
                .any(|n| n.summary.contains("0.9 gram")),
            "missing mass in survey notes: {:?}",
            report.pmi.notes
        );
    }
}
