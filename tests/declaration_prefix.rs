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
