mod common;
use common::{TempDir, assert_close};
use partup::{compile, compile_at, parse};
use std::collections::BTreeMap;

fn source(version: u8, declarations: &str) -> String {
    format!(
        "partdown {version} part \"Independent block\" {{ {declarations} sketch p on xy {{ box = rect(3 mm, 4 mm) }} stock = extrude(p, 5 mm) }}"
    )
}

#[test]
fn dimensional_mass_and_overrides() {
    for (version, header, key, override_value, expected, changed) in [
        (
            2,
            "param payload: mass = 37 in 1..100 mass payload",
            "payload",
            51.,
            37.,
            51.,
        ),
        (
            2,
            "param reach: length = 8 mass reach / 2 mm * 11 g",
            "reach",
            6.,
            44.,
            33.,
        ),
        (
            3,
            "param pieces: count = 4 mass pieces * 0.023 kg",
            "pieces",
            3.,
            92.,
            69.,
        ),
        (
            3,
            "param reach = 12 mm mass 5 g + reach / 3 mm * 7 g",
            "reach",
            6.,
            33.,
            19.,
        ),
        (
            3,
            "param option: count = 0 in 0..1 mass [18 g, 0.031 kg][option]",
            "option",
            1.,
            18.,
            31.,
        ),
    ] {
        let part = parse(&source(version, header)).unwrap();
        for (overrides, mass) in [
            (BTreeMap::new(), expected),
            (BTreeMap::from([(key.into(), override_value)]), changed),
        ] {
            let result = compile(&part, &overrides).unwrap();
            let model = result.model();
            assert_close(model.metadata.mass_g.unwrap(), mass, 1e-9);
            // 3 × 4 × 5 mm solid, independent of mass.
            assert_close(model.measurements().volume, 60., 1e-8);
            assert_eq!(model.measurements().dimensions, [3., 4., 5.]);
            assert_eq!(model.measurements().solids, 1);
        }
    }
}

#[test]
fn imported_mass_and_list_selection() {
    let d = TempDir::new("mass_import");
    d.write(
        "constants.part",
        "partdown 3 part \"Constants\" { let loads = [9 g, 21 g, 0.04 kg] }",
    );
    d.write("derived.part", "partdown 3 part \"Derived\" { param option: count = 1 use k = part(\"constants.part\") let total = k.loads[option] * 2 }");
    let source = source(
        3,
        "param option: count = 1 use derived = part(\"derived.part\", option: option) mass derived.total",
    );
    let path = d.write("block.part", &source);
    let part = parse(&source).unwrap();
    for (i, mass) in [(0, 18.), (1, 42.), (2, 80.)] {
        let result =
            compile_at(&part, &BTreeMap::from([("option".into(), i as f64)]), &path).unwrap();
        assert_close(result.model().metadata.mass_g.unwrap(), mass, 1e-9);
    }
}

#[test]
fn invalid_and_forward_mass_are_located() {
    for header in [
        "mass 0 g",
        "mass -7 g",
        "mass 4",
        "mass 4 mm",
        "mass missing",
        "mass 2 g / 0",
        "mass 1 g +",
        "mass [3 g, 4 g][2]",
        "mass 2 g mass 3 g",
        "mass payload let payload = 9 g",
        "mass [2 g, 3 mm][0]",
    ] {
        let source = source(3, header);
        let error = match parse(&source) {
            Err(e) => e,
            Ok(part) => compile(&part, &Default::default()).expect_err(header),
        };
        assert!(error.byte_offset().is_some(), "{header}: {error:?}");
    }
}

#[test]
fn legacy_literal_mass() {
    let part = parse(&source(2, "mass 0.017 kg")).unwrap();
    let result = compile(&part, &Default::default()).unwrap();
    assert_eq!(result.model().metadata.mass_g, Some(17.));
}

#[test]
fn calculated_mass_observes_import_order_and_index_diagnostics() {
    let d = TempDir::new("mass_scope");
    d.write(
        "source.part",
        "partdown 3 part \"Table\" { let weights = [2 g, 3 g, 5 g, 7 g] }",
    );
    for (header, expected) in [
        (
            "use t = part(\"source.part\") let i = 2 mass t.weights[i]",
            Some(5.),
        ),
        ("use t = part(\"source.part\") mass t.weights[3]", Some(7.)),
        (
            "use t = part(\"source.part\") let i = -1 mass t.weights[i]",
            None,
        ),
        (
            "use t = part(\"source.part\") let i = 1.5 mass t.weights[i]",
            None,
        ),
        (
            "use t = part(\"source.part\") let i = 1 mm mass t.weights[i]",
            None,
        ),
        (
            "let i = 4 mass t.weights[i] use t = part(\"source.part\")",
            None,
        ),
        (
            "let value = t.weights[1] use t = part(\"source.part\") mass value",
            None,
        ),
    ] {
        let text = source(3, header);
        let path = d.write("block.part", &text);
        let result = compile_at(&parse(&text).unwrap(), &Default::default(), &path);
        if let Some(mass) = expected {
            assert_eq!(result.unwrap().model().metadata.mass_g, Some(mass));
        } else {
            assert!(result.err().unwrap().byte_offset().is_some(), "{header}");
        }
    }
}

#[test]
fn late_mass_and_preamble_validation() {
    let header = "let payload = 5 g mass payload * 3";
    assert!(partup::check_preamble(&source(3, header)).is_ok());
    assert!(partup::check_preamble(&source(3, "mass missing")).is_err());
    let text = source(3, "").replace("5 mm) }", "5 mm) let payload = 6 g mass payload * 2 }");
    let result = compile(&parse(&text).unwrap(), &Default::default()).unwrap();
    assert_eq!(result.model().metadata.mass_g, Some(12.));
    common::verify_step_volume(result.model(), 60., 1e-8);
}

#[test]
fn calculated_mass_rolls_up_and_preserves_export_policy() {
    let d = TempDir::new("mass_assembly");
    d.write(
        "weight.part",
        source(3, "param pieces: count = 2 mass pieces * 7 g").replace(
            "5 mm) }",
            "5 mm) frame base = place(origin: [0 mm, 0 mm, 0 mm], z: [0, 0, 1]) }",
        ),
    );
    let text = r#"partdown 3 assembly "Weight test" {
      use first = part("weight.part", pieces: 1)
      use second = part("weight.part", pieces: 3)
      joint j = fixed(first.base, second.base, same_way: true, offset_a: place(origin: [8 mm, 0 mm, 0 mm], z: [0, 0, 1]))
    }"#;
    let path = d.write("weight.asm", text);
    let assembly = partup::compile_assembly(text, &path).unwrap();
    assert_close(assembly.mass_g.unwrap(), 28., 1e-9);
    common::verify_step_text_volume(&assembly.export_step().unwrap(), 120., 1e-7);
    // Existing JSON/assembly density precedence applies even with calculated mass.
    d.write(
        "density.part",
        source(3, "material \"Dense\" (density: 2 g/cm3) mass 3 * 7 g"),
    );
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(d.path())
        .args(["info", "density.part", "--json"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let body: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_close(body["mass_g"].as_f64().unwrap(), 0.12, 1e-9);
}

#[test]
fn late_mass_cannot_capture_a_forward_import() {
    let d = TempDir::new("late_mass_scope");
    d.write(
        "table.part",
        "partdown 3 part \"Values\" { let loads = [13 g, 17 g, 23 g] }",
    );
    for version in [2, 3] {
        let text = source(
            version,
            "let payload = t.loads[1] use t = part(\"table.part\")",
        )
        .replace("5 mm) }", "5 mm) mass payload }");
        let path = d.write("block.part", &text);
        assert!(compile_at(&parse(&text).unwrap(), &Default::default(), &path).is_err());
    }
}

#[test]
fn literal_mass_units_across_trivia() {
    for version in [2, 3] {
        for literal in ["mass 17\n g", "mass 17 // grams\n g"] {
            let part = parse(&source(version, literal)).unwrap();
            assert_eq!(part.metadata.mass_g, Some(17.));
        }
    }
}

#[test]
fn scalar_list_initializer_cannot_read_partially_bound_self() {
    let text = source(
        3,
        "let i = 0 let loads = [7 g, loads[i], 9 g] mass loads[1]",
    );
    assert!(compile(&parse(&text).unwrap(), &Default::default()).is_err());
}

#[test]
fn late_mass_scope_applies_to_declaration_only_sibling() {
    let d = TempDir::new("late_mass_sibling");
    d.write(
        "table.part",
        "partdown 3 part \"Table\" { let payload = 13 g }",
    );
    for (header, valid) in [
        ("use t = part(\"table.part\") let m = t.payload", true),
        ("let m = t.payload use t = part(\"table.part\")", false),
    ] {
        let child = source(3, header).replace("5 mm) }", "5 mm) mass m }");
        d.write("child.part", child);
        let text = source(3, "use c = part(\"child.part\") mass c.m");
        let path = d.write("parent.part", &text);
        let result = compile_at(&parse(&text).unwrap(), &Default::default(), &path);
        assert_eq!(result.is_ok(), valid);
    }
}

#[test]
fn mass_trivia_does_not_consume_following_assignment() {
    let text =
        "partdown 3 part \"Block\" { mass 11\n g // feature name\n = tube(d: 6 mm, length: 4 mm) }";
    let err = parse(text).unwrap_err();
    assert!(err.message().contains("expected mass in g or kg"));
}

#[test]
fn late_mass_alias_namespace_cannot_be_shadowed() {
    let d = TempDir::new("late_mass_alias");
    for version in [2, 3] {
        d.write(
            "table.part",
            format!("partdown {version} part \"Table\" {{ let y = 53 g }}"),
        );
        for late in [
            "let t = [7 g, 11 g] mass t.y",
            "param t: mass = 23 g mass t",
        ] {
            let text = source(version, "use t = part(\"table.part\")")
                .replace("5 mm) }", &format!("5 mm) {late} }}"));
            let path = d.write("child.part", &text);
            let error = compile_at(&parse(&text).unwrap(), &Default::default(), &path)
                .expect_err("late alias collision");
            assert!(error.byte_offset().is_some());
            let parent = source(version, "use c = part(\"child.part\") mass 3 * 7 g");
            let path = d.write("parent.part", &parent);
            let error = compile_at(&parse(&parent).unwrap(), &Default::default(), &path)
                .expect_err("imported late alias collision");
            assert!(error.byte_offset().is_some());
        }
    }
}

#[test]
fn malformed_late_mass_in_sibling_keeps_its_error() {
    let d = TempDir::new("malformed_late_mass");
    for version in [2, 3] {
        for late in [
            "mass charge +",
            "mass 4 mm",
            "mass 0 g",
            "mass 2 g mass charge",
        ] {
            let child = source(version, "let charge = 10 g")
                .replace("5 mm) }", &format!("5 mm) {late} }}"));
            d.write("child.part", &child);
            assert!(parse(&child).is_err());
            let text = source(
                version,
                "use sibling = part(\"child.part\") mass sibling.charge",
            );
            let path = d.write("parent.part", &text);
            let error =
                compile_at(&parse(&text).unwrap(), &Default::default(), &path).expect_err(late);
            assert!(error.byte_offset().is_some());
        }
    }
}

#[test]
fn declaration_only_import_still_allows_unsupported_geometry() {
    let d = TempDir::new("mass_sibling_unsupported_geometry");
    for version in [2, 3] {
        let child = source(version, "let charge = 19 g")
            .replace("on xy", "on unsupported_plane")
            .replace("stock =", "// mass remains in the preamble data\n stock =");
        assert!(parse(&child).is_err());
        d.write("child.part", child);
        let parent = source(version, "use c = part(\"child.part\") mass c.charge");
        let path = d.write("parent.part", &parent);
        let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path).unwrap();
        assert_eq!(result.model().metadata.mass_g, Some(19.));
    }
}

#[test]
fn reached_late_mass_survives_later_unsupported_geometry() {
    let d = TempDir::new("reached_mass_prefix");
    for version in [2, 3] {
        for (late, valid) in [
            (
                "mass seed / 0 sketch later on unsupported_plane { p=rect(2 mm, 2 mm) }",
                false,
            ),
            (
                "mass seed * 4 mm sketch later on unsupported_plane { p=rect(2 mm, 2 mm) }",
                false,
            ),
            ("mass seed * 2 )", false),
            (
                "mass seed * 2 sketch later on unsupported_plane { p=rect(2 mm, 2 mm) }",
                true,
            ),
            (
                "sketch later on unsupported_plane { p=rect(2 mm, 2 mm) } mass seed / 0",
                true,
            ),
        ] {
            let text =
                source(version, "let seed = 13 g").replace("5 mm) }", &format!("5 mm) {late} }}"));
            d.write("child.part", text);
            let parent = source(version, "use c = part(\"child.part\") mass c.seed");
            let path = d.write("parent.part", &parent);
            let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path);
            assert_eq!(result.is_ok(), valid, "{version}: {late}");
            if let Ok(result) = result {
                assert_eq!(result.model().metadata.mass_g, Some(13.));
            }
        }
    }
}

#[test]
fn unsupported_mass_suffix_cannot_be_an_unparsed_feature() {
    let d = TempDir::new("mass_suffix_boundary");
    for version in [2, 3] {
        for declaration in [
            "param load: mass = 9 mg",
            "param load: mass = 20 g mm",
            "param load: mass = 20 milligrams",
            "mass 7 g + 9 mg",
            "param load: mass = seed mass load mm",
        ] {
            for later in [
                "",
                " sketch later on unsupported_plane { p=rect(2 mm, 2 mm) }",
            ] {
                let child = source(version, "let seed = 13 g")
                    .replace("5 mm) }", &format!("5 mm) {declaration}{later} }}"));
                assert!(parse(&child).is_err());
                d.write("child.part", child);
                let text = source(version, "use c = part(\"child.part\") mass c.seed");
                let path = d.write("parent.part", &text);
                let error = compile_at(&parse(&text).unwrap(), &Default::default(), &path)
                    .expect_err(declaration);
                assert!(error.byte_offset().is_some());
            }
        }
    }
}

#[test]
fn declaration_only_closed_header_must_reach_eof() {
    let d = TempDir::new("mass_header_eof");
    for version in [2, 3] {
        let child = format!(
            "partdown {version} part \"Child\" {{ param payload: mass = 9 g mass payload * 2 }} }}"
        );
        d.write("child.part", child);
        let text = source(version, "use c = part(\"child.part\") mass c.payload");
        let path = d.write("parent.part", &text);
        let error = compile_at(&parse(&text).unwrap(), &Default::default(), &path)
            .expect_err("trailing input");
        assert!(error.byte_offset().is_some());
    }
}

#[test]
fn valid_header_only_and_named_unsupported_operation_remain_importable() {
    let d = TempDir::new("mass_statement_boundary_valid");
    for version in [2, 3] {
        let header = format!(
            "partdown {version} part \"Child\" {{ param payload: mass = 9 g mass payload * 2 }} // trailing comment\n"
        );
        let late = source(version, "let seed = 13 g").replace("5 mm) }", "5 mm) param payload: mass = 9 g mass payload * 2 mg // genuine feature name\n = unknownOperation(2 mm) }");
        for child in [header, late] {
            d.write("child.part", child);
            let text = source(version, "use c = part(\"child.part\") mass c.payload");
            let path = d.write("parent.part", &text);
            let result = compile_at(&parse(&text).unwrap(), &Default::default(), &path).unwrap();
            assert_eq!(result.model().metadata.mass_g, Some(9.));
        }
    }
}

#[test]
fn complete_sibling_body_requires_eof_independent_of_comments() {
    let d = TempDir::new("mass_complete_sibling_eof");
    for version in [2, 3] {
        for comment in ["", " // mass\n"] {
            for extra in ["}", "garbage"] {
                let text = format!(
                    "{} {comment} {extra}",
                    source(version, "let seed = 5 g mass seed * 2")
                );
                d.write("child.part", text);
                let parent = source(version, "use c = part(\"child.part\") mass c.seed");
                let path = d.write("parent.part", &parent);
                let error = compile_at(&parse(&parent).unwrap(), &Default::default(), &path)
                    .expect_err(extra);
                assert!(error.byte_offset().is_some());
            }
        }
    }
}

#[test]
fn malformed_body_statement_does_not_replace_reached_mass_with_prefix() {
    let d = TempDir::new("mass_malformed_statement");
    for version in [2, 3] {
        for tail in [
            "mg =",
            "let broken =",
            "use broken = part(",
            "broken = extrude(s,)",
        ] {
            let text = source(version, "let seed = 5 g")
                .replace("5 mm) }", &format!("5 mm) mass seed * 2 {tail} }}"));
            assert!(parse(&text).is_err());
            d.write("child.part", text);
            let parent = source(version, "use c = part(\"child.part\") mass c.seed");
            let path = d.write("parent.part", &parent);
            let error =
                compile_at(&parse(&parent).unwrap(), &Default::default(), &path).expect_err(tail);
            assert!(error.byte_offset().is_some());
        }
    }
}

#[test]
fn unsupported_geometry_marker_preserves_only_genuine_body_fallback() {
    let d = TempDir::new("mass_geometry_failure_kind");
    for version in [2, 3] {
        for (body, valid) in [
            (
                "sketch s on unsupported_plane { p=rect(3 mm,4 mm) } stock=extrude(s,5 mm)",
                true,
            ),
            (
                "sketch s on xy { p=unknownProfile(2 mm) } stock=extrude(s,5 mm)",
                true,
            ),
            (
                "sketch s on xy { p=rect(3 mm,4 mm) } stock=unknownOperation(5 mm)",
                true,
            ),
            (
                "sketch s on xy { p=rect(3 mm,) } stock=extrude(s,5 mm)",
                false,
            ),
            (
                "sketch s on xy { p=rect(3 mm,4 mm) } stock=extrude(s,)",
                false,
            ),
            ("sketch s on xy { p=rect(3 mm,4 mm) } stock=", false),
        ] {
            let child =
                format!("partdown {version} part \"Child\" {{ let seed=5 g mass seed*2 {body} }}");
            d.write("child.part", child);
            let parent = source(version, "use c = part(\"child.part\") mass c.seed");
            let path = d.write("parent.part", &parent);
            let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path);
            assert_eq!(result.is_ok(), valid, "{version}: {body}");
        }
    }
}

#[test]
fn qualified_placement_pattern_remains_an_unsupported_geometry_fallback() {
    let d = TempDir::new("mass_qualified_pattern_fallback");
    for version in [2, 3] {
        d.write(
            "pattern.part",
            source(
                version,
                "let positions = row(from: [0 mm, 0 mm], to: [0 mm, 6 mm], count: 3)",
            ),
        );
        let text = source(version, "use cfg = part(\"pattern.part\") let seed = 5 g").replace("5 mm) }", "5 mm) mass seed * 2 sketch cuts on xy { holes = repeat(circle(d: 1 mm), at: cfg.positions) } cut1 = cut(cuts) }");
        assert!(parse(&text).is_err());
        d.write("child.part", text);
        let parent = source(version, "use c = part(\"child.part\") mass c.seed");
        let path = d.write("parent.part", &parent);
        let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path).unwrap();
        assert_eq!(result.model().metadata.mass_g, Some(5.));
        let malformed = source(version, "use cfg = part(\"pattern.part\") let seed = 5 g").replace("5 mm) }", "5 mm) mass seed * 2 sketch cuts on xy { holes = repeat(circle(d: 1 mm), at: cfg.) } cut1 = cut(cuts) }");
        d.write("child.part", malformed);
        assert!(compile_at(&parse(&parent).unwrap(), &Default::default(), &path).is_err());
    }
}

#[test]
fn malformed_first_operation_after_header_mass_cannot_fallback() {
    let d = TempDir::new("mass_first_operation_boundary");
    for version in [2, 3] {
        for body in [
            "broken = extrude(s,)",
            "broken = extrude()",
            "broken = cut(,)",
            "broken = extrude(s,5 mm)",
            "broken = unknownOperation",
            "broken = tube(d: 5 mm, length:)",
        ] {
            let text =
                format!("partdown {version} part \"Child\" {{ let seed=11 g mass seed*2 {body} }}");
            assert!(parse(&text).is_err());
            d.write("child.part", text);
            let parent = source(version, "use c = part(\"child.part\") mass c.seed");
            let path = d.write("parent.part", &parent);
            let error =
                compile_at(&parse(&parent).unwrap(), &Default::default(), &path).expect_err(body);
            assert!(error.byte_offset().is_some());
        }
    }
}

#[test]
fn genuine_unknown_first_operation_still_allows_header_values() {
    let d = TempDir::new("mass_first_unknown_operation");
    for version in [2, 3] {
        for body in [
            "shape = unknownOperation(2 mm)",
            "shape = tube(along: [[-2 mm, 0 mm, 0 mm], [-2 mm, 0 mm, 5 mm]], d: 2 mm)",
            "sketch s on xy { p=rect(3 mm,4 mm) } stock=extrude(s,5 mm)",
        ] {
            let text =
                format!("partdown {version} part \"Child\" {{ let seed=11 g mass seed*2 {body} }}");
            d.write("child.part", text);
            let parent = source(version, "use c = part(\"child.part\") mass c.seed");
            let path = d.write("parent.part", &parent);
            let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path).unwrap();
            assert_eq!(result.model().metadata.mass_g, Some(11.));
        }
    }
}

#[test]
fn header_mass_retains_reached_late_scalar_declarations_in_sibling() {
    let d = TempDir::new("mass_header_late_binding");
    for version in [2, 3] {
        d.write(
            "table.part",
            format!("partdown {version} part \"Table\" {{ let dose = 6 g }}"),
        );
        for tail in ["let t = 44 g", "let broken = 4 g / 0", "let seed = 8 g"] {
            for suffix in [
                "",
                " sketch later on unsupported_plane { p=rect(2 mm,2 mm) }",
            ] {
                let child = source(
                    version,
                    "use t = part(\"table.part\") let seed = t.dose mass seed * 3",
                )
                .replace("5 mm) }", &format!("5 mm) {tail}{suffix} }}"));
                let path = d.write("child.part", &child);
                if suffix.is_empty() {
                    assert!(
                        compile_at(&parse(&child).unwrap(), &Default::default(), &path).is_err()
                    );
                }
                let parent = source(version, "use c = part(\"child.part\") mass c.seed * 2");
                let path = d.write("parent.part", &parent);
                let error = compile_at(&parse(&parent).unwrap(), &Default::default(), &path)
                    .expect_err(tail);
                assert!(error.byte_offset().is_some(), "{version}: {tail}");
            }
        }
        for suffix in [
            "",
            " sketch later on unsupported_plane { p=rect(2 mm,2 mm) }",
        ] {
            let child = source(
                version,
                "use t = part(\"table.part\") let seed = t.dose mass seed * 3",
            )
            .replace(
                "5 mm) }",
                &format!("5 mm) let adjusted = seed + 4 g{suffix} }}"),
            );
            d.write("child.part", child);
            let parent = source(version, "use c = part(\"child.part\") mass c.adjusted * 2");
            let path = d.write("parent.part", &parent);
            let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path).unwrap();
            assert_eq!(result.model().metadata.mass_g, Some(20.));
        }
    }
}

#[test]
fn guard_only_and_ordinary_sibling_declaration_scopes() {
    let d = TempDir::new("mass_guard_or_ordinary");
    for version in [2, 3] {
        for (guard, valid) in [("check width <= 5 mm", false), ("", true)] {
            d.write(
                "table.part",
                format!("partdown {version} part \"Table\" {{ let dose = 8 g }}"),
            );
            let child = source(
                version,
                &format!("use t=part(\"table.part\") let seed=t.dose let width=3 mm {guard}"),
            )
            .replace("5 mm) }", "5 mm) let t=17 g }");
            d.write("child.part", child);
            let parent = source(version, "use c=part(\"child.part\") mass c.seed");
            let path = d.write("parent.part", &parent);
            let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path);
            assert_eq!(result.is_ok(), valid, "{version}: {guard}");
        }
    }
}

#[test]
fn required_sweep_height_is_registered_before_optional_arguments() {
    let d = TempDir::new("duplicate_sweep_height");
    for version in [2, 3] {
        for operation in [
            "extrude(s,height:4 mm,height:5 mm)",
            "extrude(s,4 mm,height:5 mm)",
            "extrude(s,height:4 mm,height:)",
            "extrude(s,4 mm,height:)",
            "extrude(s,4 mm,down:true,down:false)",
        ] {
            let child = source(version, "let dose = 11 g mass dose * 2")
                .replace("extrude(p, 5 mm)", &operation.replace("s,", "p,"));
            assert!(parse(&child).is_err());
            d.write("child.part", child);
            let parent = source(version, "use c = part(\"child.part\") mass c.dose");
            let path = d.write("parent.part", &parent);
            let error = compile_at(&parse(&parent).unwrap(), &Default::default(), &path)
                .expect_err(operation);
            assert!(error.byte_offset().is_some());
        }
        for operation in [
            "extrude(p,height:4 mm)",
            "extrude(p,4 mm)",
            "extrude(p,4 mm,unrecognized_option:2 mm)",
        ] {
            let child = source(version, "let dose = 11 g mass dose * 2")
                .replace("extrude(p, 5 mm)", operation);
            d.write("child.part", child);
            let parent = source(version, "use c = part(\"child.part\") mass c.dose");
            let path = d.write("parent.part", &parent);
            let result = compile_at(&parse(&parent).unwrap(), &Default::default(), &path).unwrap();
            assert_eq!(result.model().metadata.mass_g, Some(11.));
        }
    }
}
