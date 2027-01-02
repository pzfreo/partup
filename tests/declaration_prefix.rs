mod common;
use common::{TempDir, assert_close};
use partup::{compile_at, parse};

fn child(version: u8, tail: &str) -> String {
    format!(
        "partdown {version} part \"Child\" {{ let width = 3 mm let seed = 13 g sketch s on xy {{ p = rect(3 mm,4 mm) }} stock = extrude(s,5 mm) {tail} }}"
    )
}

fn parent(d: &TempDir, version: u8, use_value: &str) -> String {
    let text = format!(
        "partdown {version} part \"Parent\" {{ use c = part(\"child.part\") sketch s on xy {{ p = rect({use_value}, 2 mm) }} stock = extrude(s, 4 mm) }}"
    );
    d.write("parent.part", &text);
    text
}

#[test]
fn reached_late_parameter_validates_before_unsupported_geometry() {
    let d = TempDir::new("declaration_prefix");
    for version in [2, 3] {
        for declaration in [
            "param payload: mass = seed / 0",
            "param payload: mass = 13 mm",
            "param payload: mass = 13 g in 20 g..40 g",
            "param payload: mass = seed +",
            "mass 0 g",
            "mass 3 mm",
            "mass 7 g mass 8 g",
            "mass 7 g )",
            "param payload: mass = 7 g )",
        ] {
            let text = child(
                version,
                &format!("{declaration} sketch later on unsupported_plane {{ p=rect(2 mm,2 mm) }}"),
            );
            d.write("child.part", text);
            let text = parent(&d, version, "c.width");
            let err = compile_at(
                &parse(&text).unwrap(),
                &Default::default(),
                &d.join("parent.part"),
            )
            .expect_err(declaration);
            assert!(err.byte_offset().is_some());
        }
    }
}

#[test]
fn reached_valid_parameter_remains_available_before_unsupported_geometry() {
    let d = TempDir::new("declaration_prefix_valid");
    for version in [2, 3] {
        let text = child(
            version,
            "let added = 2 mm param span: length = width + added sketch later on unsupported_plane { p=rect(2 mm, 2 mm) }",
        );
        d.write("child.part", text);
        let text = parent(&d, version, "c.span");
        let result = compile_at(
            &parse(&text).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 40., 1e-8);
        let overridden = text.replace("part(\"child.part\")", "part(\"child.part\", span: 7 mm)");
        let path = d.write("parent.part", &overridden);
        let result = compile_at(&parse(&overridden).unwrap(), &Default::default(), &path).unwrap();
        assert_close(result.model().measurements().volume, 56., 1e-8);
    }
}

#[test]
fn unreachable_declaration_retains_header_fallback() {
    let d = TempDir::new("declaration_prefix_unreachable");
    for version in [2, 3] {
        let text = child(
            version,
            "sketch later on unsupported_plane { p=rect(2 mm, 2 mm) } param payload: mass = seed / 0",
        );
        d.write("child.part", text);
        let text = parent(&d, version, "c.width");
        let result = compile_at(
            &parse(&text).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 24., 1e-8);
    }
}

#[test]
fn malformed_declaration_tails_are_not_geometry_fallback() {
    let d = TempDir::new("declaration_tail");
    for version in [2, 3] {
        for tail in [
            "param span: length = 4 mm,",
            "mass 7 g,",
            "mass 7 g +",
            "param span: length = 5 mm \"first\" \"second\"",
            "param span: length = 4 mm }",
        ] {
            let source = child(version, tail);
            assert!(parse(&source).is_err());
            d.write("child.part", source);
            let text = parent(&d, version, "c.width");
            let err = compile_at(
                &parse(&text).unwrap(),
                &Default::default(),
                &d.join("parent.part"),
            )
            .expect_err(tail);
            assert!(err.byte_offset().is_some());
        }
    }
}

#[test]
fn scalar_parameter_cannot_bind_a_pair_in_a_sibling() {
    let d = TempDir::new("declaration_pair_parameter");
    for version in [2, 3] {
        let source = child(
            version,
            "param span: length = [2 mm, 3 mm] sketch later on unsupported_plane { p=rect(2 mm,2 mm) }",
        );
        d.write("child.part", source);
        let text = parent(&d, version, "c.width");
        assert!(
            compile_at(
                &parse(&text).unwrap(),
                &Default::default(),
                &d.join("parent.part")
            )
            .is_err()
        );
    }
}

#[test]
fn legacy_pair_remains_visible_after_unparsed_geometry() {
    let d = TempDir::new("declaration_legacy_pair");
    for version in [2, 3] {
        let source = child(
            version,
            "param span: length = 5 mm sketch later on unsupported_plane { p=rect(2 mm,2 mm) }\n let point = [6, 8]\n",
        );
        d.write("child.part", source);
        let text = parent(&d, version, "c.point[0]");
        let result = compile_at(
            &parse(&text).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 48., 1e-8);
    }
}

#[test]
fn scalar_parameter_default_requires_scalar_in_normal_compilation() {
    use partup::compile;
    for version in [2, 3] {
        for default in [
            "[2 mm, 3 mm]",
            "[2 mm, 3 mm, 4 mm]",
            "[2 mm, 3 mm, 4 mm, 5 mm]",
        ] {
            let text = child(version, &format!("param payload: length = {default}"));
            let result = compile(&parse(&text).unwrap(), &Default::default());
            let error = result.expect_err(default);
            assert!(error.byte_offset().is_some());
            let text = child(version, "").replace(
                "let width",
                &format!("param payload: length = {default} let width"),
            );
            let error = compile(&parse(&text).unwrap(), &Default::default()).expect_err(default);
            assert!(error.byte_offset().is_some());
        }
    }
}

#[test]
fn qualified_late_scalar_preserves_source_order_and_overrides() {
    let d = TempDir::new("qualified_late_scalar");
    for version in [2, 3] {
        let provider = format!(
            r#"partdown {version} part "Provider" {{
            param width: length = 10 mm in 8 mm..20 mm
            sketch s on xy {{ p=rect(width,3 mm) }}
            stock=extrude(s,2 mm)
            let middle = width / 2 + 1 mm
            let datum = middle + 2 mm
        }}"#
        );
        d.write("child.part", provider);
        let src = format!(
            r#"partdown {version} part "Consumer" {{
            use c=part("child.part",width:14 mm)
            sketch s on xy {{ p=rect(2 mm,4 mm,center:[c.datum,-3 mm]) }}
            stock=extrude(s,3 mm)
            frame seat=place(stock.top,at:[c.datum,-3 mm])
        }}"#
        );
        let path = d.write("parent.part", &src);
        let model = compile_at(&parse(&src).unwrap(), &Default::default(), &path).unwrap();
        assert_eq!(model.model().measurements().bbox_min, [9., -5., 0.]);
        assert_eq!(model.model().measurements().bbox_max, [11., -1., 3.]);
        assert_eq!(model.model().frames["seat"].origin, [10., -3., 3.]);
        common::verify_step_volume(model.model(), 24., 1e-8);
    }
}

#[test]
fn late_scalar_unknown_forward_and_header_controls() {
    let d = TempDir::new("qualified_late_scalar_bad");
    for version in [2, 3] {
        for tail in [
            "let datum=missing+1 mm",
            "let datum=next+1 mm let next=4 mm",
            "let datum=3 g",
        ] {
            d.write("child.part", child(version, tail));
            let src = parent(&d, version, "c.datum");
            let e = compile_at(
                &parse(&src).unwrap(),
                &Default::default(),
                &d.join("parent.part"),
            )
            .unwrap_err();
            assert!(e.byte_offset().is_some(), "{tail}: {e}");
            let src = parent(&d, version, "c.width");
            let model = compile_at(
                &parse(&src).unwrap(),
                &Default::default(),
                &d.join("parent.part"),
            )
            .unwrap();
            assert_close(model.model().measurements().volume, 24., 1e-8);
        }
        d.write("child.part", child(version, "let datum=5 mm"));
        let src = parent(&d, version, "c.stock");
        assert!(
            compile_at(
                &parse(&src).unwrap(),
                &Default::default(),
                &d.join("parent.part")
            )
            .is_err()
        );
    }
}

#[test]
fn requested_late_scalar_stops_before_unrelated_tail_and_captures_earlier_values() {
    let d = TempDir::new("late_scalar_capture");
    for version in [2, 3] {
        d.write("child.part", child(version, "let bias=2 mm let captured=formula(x,is: x+bias) let datum=captured(width) let unrelated=undefined"));
        let src = parent(&d, version, "c.datum");
        let result = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 40., 1e-8);
        d.write(
            "child.part",
            child(
                version,
                "let datum=width+2 mm sketch later on xy { p=rect(2,2) } later=extrude(later,1/0)",
            ),
        );
        let result = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 40., 1e-8);
        d.write(
            "child.part",
            child(
                version,
                "let datum=width+2 mm sketch unsupported on unsupported_plane { p=rect(2,2) }",
            ),
        );
        let error = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap_err();
        assert_eq!(error.location().file.as_deref(), Some("child.part"));
        // Header-only declaration fallback still accepts this provider.
        let header = parent(&d, version, "c.width");
        let result = compile_at(
            &parse(&header).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 24., 1e-8);
    }
}

#[test]
fn transitive_late_scalar_declarations_and_cycle_diagnostic() {
    let d = TempDir::new("late_scalar_transitive");
    for version in [2, 3] {
        d.write("grand.part", child(version, "let datum=width+2 mm"));
        d.write(
            "child.part",
            format!(
                r#"partdown {version} part "Intermediate" {{
            use g=part("grand.part")
            sketch s on xy {{ p=rect(2,3) }}
            b=extrude(s,1)
            let datum=g.datum+1 mm
        }}"#
            ),
        );
        let src = parent(&d, version, "c.datum");
        let result = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        assert_close(result.model().measurements().volume, 48., 1e-8);
        d.write("grand.part",format!(r#"partdown {version} part "Cyclic" {{ use c=part("child.part") sketch s on xy {{ p=rect(2,3) }} b=extrude(s,1) let datum=c.datum }}"#));
        let error = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap_err();
        assert!(error.message().contains("cyclic dependency"), "{error}");
    }
}

#[test]
fn malformed_requested_late_scalar_and_duplicate_declarations_are_rejected() {
    let d = TempDir::new("late_scalar_complete_source");
    for version in [2, 3] {
        for tail in [
            "let datum=4 mm )",
            "let datum=4 mm ]",
            "let datum=4 mm ^ 2",
            "let datum=4 mm, 3 mm",
            "let datum=4 mm sketch broken on xy { p=rect(2,) }",
            "let datum=4 mm let datum=[7 mm,8 mm]",
            "let datum=4 mm let datum=6 mm",
            "let datum=4 mm param datum: length = 7 mm",
        ] {
            d.write("child.part", child(version, tail));
            let source = parent(&d, version, "c.datum");
            let e = compile_at(
                &parse(&source).unwrap(),
                &Default::default(),
                &d.join("parent.part"),
            )
            .expect_err(tail);
            assert!(e.byte_offset().is_some(), "{tail}: {e}");
            assert_eq!(
                e.location().file.as_deref(),
                Some("child.part"),
                "{tail}: {e}"
            );
        }
    }
}

#[test]
fn mixed_late_scalar_and_literal_pair_exports_preserve_geometry() {
    let d = TempDir::new("mixed_late_scalar_pair");
    for version in [2, 3] {
        for tail in [
            "let datum=6 mm\nlet marker=[-8,11]",
            "let marker=[-8,11]\nlet datum=6 mm",
            "let datum=6 mm\nlet unrelated=undefined\nlet marker=[-8,11]",
        ] {
            d.write("child.part", child(version, &format!("\n{tail}\n")));
            let src = format!(
                r#"partdown {version} part "Mixed receiver" {{
                use c=part("child.part")
                sketch s on xy {{ p=rect(c.datum,4 mm,center:c.marker) }}
                stock=extrude(s,2 mm)
                frame seat=place(stock.top,at:[c.marker[0],c.marker[1]])
            }}"#
            );
            let path = d.write("parent.part", &src);
            let result = compile_at(&parse(&src).unwrap(), &Default::default(), &path).unwrap();
            assert_eq!(result.model().measurements().bbox_min, [-11., 9., 0.]);
            assert_eq!(result.model().measurements().bbox_max, [-5., 13., 2.]);
            assert_eq!(result.model().frames["seat"].origin, [-8., 11., 2.]);
            common::verify_step_volume(result.model(), 48., 1e-8);
        }
    }
}

#[test]
fn scalar_alias_of_legacy_literal_pair_keeps_unsupported_body_fallback() {
    let d = TempDir::new("late_pair_alias_fallback");
    for version in [2, 3] {
        d.write(
            "child.part",
            child(
                version,
                "\nlet mark=[-9,13]\nunsupported=unknown_operation(1 mm)",
            ),
        );
        let src = format!(
            r#"partdown {version} part "Receiver" {{
            use c=part("child.part")
            let position=c.mark
            sketch s on xy {{ p=rect(c.width,2 mm,center:position) }}
            stock=extrude(s,4 mm)
        }}"#
        );
        let path = d.write("parent.part", &src);
        let result = compile_at(&parse(&src).unwrap(), &Default::default(), &path).unwrap();
        assert_eq!(result.model().measurements().bbox_min, [-10.5, 12., 0.]);
        assert_eq!(result.model().measurements().bbox_max, [-7.5, 14., 4.]);
        common::verify_step_volume(result.model(), 24., 1e-8);
    }
}

#[test]
fn late_scalar_selection_exports_when_only_it_is_requested() {
    let d = TempDir::new("late_scalar_selection");
    for version in [2, 3] {
        d.write(
            "child.part",
            child(
                version,
                "let choice=[width+2 mm,8 mm][1] let later=undefined",
            ),
        );
        let src = parent(&d, version, "c.choice");
        let result = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap();
        common::verify_step_volume(result.model(), 64., 1e-8);
        d.write(
            "child.part",
            child(version, "let choice=[width+2 mm,8 mm][1] )"),
        );
        let e = compile_at(
            &parse(&src).unwrap(),
            &Default::default(),
            &d.join("parent.part"),
        )
        .unwrap_err();
        assert_eq!(e.location().file.as_deref(), Some("child.part"));
    }
}
