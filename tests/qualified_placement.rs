mod common;
use common::{TempDir, assert_close, verify_step_volume};
use partup::{compile_at, parse};
use std::f64::consts::PI;

fn consumer(version: u8, decl: &str, placement: &str) -> String {
    format!(
        "partdown {version} part \"Repeat\" {{ {decl} sketch s on xy {{ r = repeat(circle(d: 2 mm), at: {placement}) }} stock = extrude(s, 3 mm) }}"
    )
}

#[test]
fn pair_lists_and_overrides() {
    let d = TempDir::new("qualified_pairs");
    for version in [2, 3] {
        d.write("source.part", format!("partdown {version} part \"Provider\" {{ param p: length = 4 mm let points = [[-p, 0 mm], [p, 0 mm]] }}"));
        let src = consumer(
            version,
            "use a = part(\"source.part\", p: 6 mm)",
            "a.points",
        );
        let file = d.write("main.part", &src);
        let result = compile_at(&parse(&src).unwrap(), &Default::default(), &file).unwrap();
        let m = result.model().measurements();
        // Two separated cylinders, radius 1 and height 3.
        assert_eq!(m.solids, 2);
        assert_eq!(m.bbox_min, [-7., -1., 0.]);
        assert_eq!(m.bbox_max, [7., 1., 3.]);
        verify_step_volume(result.model(), 6. * PI, 1e-6);
    }
}

#[test]
fn row_pattern_and_receiver_plane() {
    let d = TempDir::new("qualified_row");
    d.write("source.part", "partdown 3 part \"Provider\" { let points = row(from: [-6 mm, 2 mm], to: [6 mm, 2 mm], count: 3) }");
    let src = consumer(3, "use a = part(\"source.part\")", "a.points").replace("on xy", "on xz");
    let file = d.write("main.part", &src);
    let result = compile_at(&parse(&src).unwrap(), &Default::default(), &file).unwrap();
    // Local u = x, v = z, three cylinders each radius 1 and height 3.
    verify_step_volume(result.model(), 9. * PI, 1e-6);
    let m = result.model().measurements();
    assert_eq!(m.solids, 3);
    assert_close(m.bbox_min[0], -7., 1e-8);
    assert_close(m.bbox_max[0], 7., 1e-8);
    assert_close(m.bbox_min[2], 1., 1e-8);
    assert_close(m.bbox_max[2], 3., 1e-8);
}

#[test]
fn hole_and_separate_overrides() {
    let d = TempDir::new("qualified_holes");
    d.write("source.part", "partdown 3 part \"Provider\" { param p: length = 4 mm let points = [[-p, 0 mm], [p, 0 mm]] }");
    let src = "partdown 3 part \"Holes\" { use a = part(\"source.part\", p: 6 mm) use b = part(\"source.part\", p: 2 mm) sketch s on xy { r = rect(20 mm, 8 mm) } stock = extrude(s, 3 mm) h1 = hole(stock.top, at: a.points, d: 2 mm) h2 = hole(stock.top, at: b.points, d: 2 mm) }";
    let file = d.write("main.part", src);
    let result = compile_at(&parse(src).unwrap(), &Default::default(), &file).unwrap();
    // Four disjoint through holes of radius 1, height 3.
    assert_eq!(result.model().measurements().solids, 1);
    verify_step_volume(result.model(), 480. - 12. * PI, 1e-6);
}

#[test]
fn invalid_qualified_placements_are_located() {
    let d = TempDir::new("qualified_invalid");
    d.write("source.part", "partdown 3 part \"Provider\" { let scalar = 2 mm let pair = [1 mm, 2 mm] let values = [1 mm, 2 mm, 3 mm] let invalid = [[1 deg, 2 mm]] }");
    for name in [
        "missing.points",
        "a.absent",
        "a.scalar",
        "a.pair",
        "a.values",
        "a.invalid",
        "a.scalar.x",
    ] {
        let src = consumer(3, "use a = part(\"source.part\")", name);
        let file = d.write("main.part", &src);
        let error = match parse(&src) {
            Err(e) => e,
            Ok(p) => compile_at(&p, &Default::default(), &file).expect_err(name),
        };
        assert!(error.byte_offset().is_some(), "{name}: {error}");
    }
}

#[test]
fn reached_late_points_before_unsupported_geometry() {
    let d = TempDir::new("qualified_late");
    let child = "partdown 3 part \"Provider\" { param p: length = 4 mm sketch s on xy { r = rect(2 mm, 2 mm) } stock = extrude(s, 1 mm) let q = p + 1 mm let points = [[-q, 0 mm], [q, 0 mm]] other = unsupported_operation(2 mm) }";
    assert!(parse(child).is_err());
    d.write("source.part", child);
    let src = consumer(3, "use a = part(\"source.part\", p: 6 mm)", "a.points");
    let file = d.write("main.part", &src);
    let result = compile_at(&parse(&src).unwrap(), &Default::default(), &file).unwrap();
    let m = result.model().measurements();
    assert_eq!(m.solids, 2);
    assert_eq!(m.bbox_min, [-8., -1., 0.]);
    assert_eq!(m.bbox_max, [8., 1., 3.]);
    verify_step_volume(result.model(), 6. * PI, 1e-6);
}

#[test]
fn cycles_and_duplicate_aliases_fail() {
    let d = TempDir::new("qualified_cycles");
    d.write(
        "source.part",
        "partdown 3 part \"Provider\" { use b = part(\"cycle.part\") let points = [[0 mm, 0 mm]] }",
    );
    d.write(
        "cycle.part",
        "partdown 3 part \"Cycle\" { use a = part(\"source.part\") }",
    );
    let src = consumer(3, "use a = part(\"source.part\")", "a.points");
    let file = d.write("main.part", &src);
    assert!(compile_at(&parse(&src).unwrap(), &Default::default(), &file).is_err());
    let src = consumer(
        3,
        "use a = part(\"source.part\") use a = part(\"source.part\")",
        "a.points",
    );
    assert!(parse(&src).unwrap_err().byte_offset().is_some());
}

#[test]
fn late_import_reuses_declarations_at_the_use_point() {
    let d = TempDir::new("qualified_late_use");
    d.write("source.part", "partdown 3 part \"Provider\" { param p: length = 4 mm let points = [[-p, 0 mm], [p, 0 mm]] }");
    let src = "partdown 3 part \"Holes\" { sketch s on xy { r = rect(20 mm, 8 mm) } stock = extrude(s, 3 mm) let q = 6 mm use a = part(\"source.part\", p: q) h = hole(stock.top, at: a.points, d: 2 mm) }";
    let file = d.write("main.part", src);
    let result = compile_at(&parse(src).unwrap(), &Default::default(), &file).unwrap();
    assert_eq!(result.model().measurements().solids, 1);
    verify_step_volume(result.model(), 480. - 6. * PI, 1e-6);

    let early = src.replace("let q = 6 mm use a = part(\"source.part\", p: q) h = hole(stock.top, at: a.points, d: 2 mm)", "h = hole(stock.top, at: a.points, d: 2 mm) let q = 6 mm use a = part(\"source.part\", p: q)");
    let file = d.write("main.part", &early);
    let err = compile_at(&parse(&early).unwrap(), &Default::default(), &file).unwrap_err();
    assert!(err.byte_offset().is_some());
}

#[test]
fn declaration_import_preserves_valid_prefix_before_named_side_hole() {
    let d = TempDir::new("qualified_unsupported_side");
    d.write(
        "source.part",
        "partdown 3 part \"Provider\" { let points = [[-3 mm, 0 mm], [3 mm, 0 mm]] }",
    );
    let prefix = "partdown 3 part \"Child\" { use a = part(\"source.part\") param width: length = 12 mm sketch s on xy { profile = rect(width,8 mm) } stock = extrude(s,4 mm) param other: length = 5 mm sketch h on xy { p = repeat(circle(d: 1 mm), at: a.points) } cut1 = cut(h)";
    let child = format!(
        "{prefix} bore = hole(stock.side(profile.bottom), at: [[-2 mm,-4 mm,2 mm],[2 mm,-4 mm,2 mm]], d: 1 mm, depth: 2 mm) }}"
    );
    d.write("child.part", &child);
    let error = parse(&child).unwrap_err();
    assert!(
        error.message().contains("unsupported named profile side"),
        "{error}"
    );

    let src = "partdown 3 part \"Parent\" { use c = part(\"child.part\") sketch s on xy { r = rect(c.width, c.other) } stock = extrude(s, 1 mm) }";
    let file = d.write("main.part", src);
    let result = compile_at(&parse(src).unwrap(), &Default::default(), &file).unwrap();
    // Provider declarations remain available without constructing its body.
    verify_step_volume(result.model(), 12. * 5., 1e-6);

    for malformed in [
        "bore = hole(stock.side(profile.), at: [0 mm,0 mm], d: 1 mm)",
        "bore = hole(stock.side(profile.bottom), at: [0 mm,0 mm], d: )",
        "bore = hole(stock.side(profile.bottom), at: [0 mm,0 mm], d: 1 mm, depth: 1 mm, depth: 2 mm)",
        "bore = hole(stock.side(edge[1), at: [0 mm,0 mm], d: 1 mm)",
    ] {
        d.write("child.part", format!("{prefix} {malformed} }}"));
        let error = compile_at(&parse(src).unwrap(), &Default::default(), &file).unwrap_err();
        assert!(
            !error.message().contains("unsupported named profile side"),
            "{error}"
        );
    }
}

#[test]
fn reached_point_list_does_not_hide_later_invalid_declarations() {
    let d = TempDir::new("qualified_reached_invalid");
    let prefix = "partdown 3 part \"Provider\" { sketch s on xy { r = rect(4 mm, 6 mm) } stock = extrude(s, 2 mm) let points = [[-2 mm,0 mm],[2 mm,0 mm]]";
    let src = consumer(3, "use a = part(\"source.part\")", "a.points");
    let file = d.write("main.part", &src);
    for tail in [
        "let points = 9 mm",
        "let points = [[0 mm,0 mm,0 mm]]",
        "bore = hole(stock.top, at: [0 mm,0 mm], d: )",
        "let later = [[3 mm,]]",
        "let points = 9 mm next = unsupported_operation(1 mm)",
    ] {
        let child = format!("{prefix} {tail} }}");
        d.write("source.part", &child);
        let err = compile_at(&parse(&src).unwrap(), &Default::default(), &file).expect_err(tail);
        assert!(err.byte_offset().is_some(), "{err}");
    }
}

#[test]
fn complete_frame_array_is_unsupported_but_preserves_reached_list() {
    let d = TempDir::new("qualified_frame_array");
    let prefix = "partdown 3 part \"Provider\" { sketch s on xy { r = rect(12 mm, 8 mm) } stock = extrude(s, 2 mm) let points = [[-2 mm,0 mm],[2 mm,0 mm]]";
    let src = consumer(3, "use a = part(\"source.part\")", "a.points");
    let file = d.write("main.part", &src);
    let child = format!(
        "{prefix} frame stations = place(stock.top, at: [[-2 mm,0 mm,2 mm],[2 mm,0 mm,2 mm]]) }}"
    );
    d.write("source.part", &child);
    assert!(
        parse(&child)
            .unwrap_err()
            .message()
            .contains("unsupported face frame array")
    );
    let result = compile_at(&parse(&src).unwrap(), &Default::default(), &file).unwrap();
    verify_step_volume(result.model(), 6. * PI, 1e-6);
    for tail in [
        "frame stations = place(stock.top, at: [[-2 mm,0 mm,2 mm],[2 mm,0 mm,]])",
        "frame stations = place(stock.top, at: [[-2 mm,0 mm,2 mm],[2 mm,0 mm,2 mm]], x: )",
    ] {
        d.write("source.part", format!("{prefix} {tail} }}"));
        assert!(compile_at(&parse(&src).unwrap(), &Default::default(), &file).is_err());
    }
}

#[test]
fn witnessed_sketch_support_is_unsupported_with_valid_prefix() {
    let d = TempDir::new("qualified_witnessed_sketch");
    let prefix = "partdown 3 part \"Provider\" { sketch s on xy { r = rect(12 mm,8 mm) } stock = extrude(s,2 mm) let points = [[-2 mm,0 mm],[2 mm,0 mm]]";
    let src = consumer(3, "use a = part(\"source.part\")", "a.points");
    let file = d.write("main.part", &src);
    let child = format!(
        "{prefix} sketch slots on stock.sides.near([6 mm,0 mm,1 mm]) {{ p = circle(d: 1 mm) }} }}"
    );
    d.write("source.part", &child);
    assert!(
        parse(&child)
            .unwrap_err()
            .message()
            .contains("unsupported witnessed sketch support")
    );
    let result = compile_at(&parse(&src).unwrap(), &Default::default(), &file).unwrap();
    verify_step_volume(result.model(), 6. * PI, 1e-6);
    for tail in [
        "sketch slots on stock.sides.near([6 mm,0 mm,]) { p = circle(d: 1 mm) }",
        "sketch slots on stock.sides.near([6 mm,0 mm,1 mm]) { p = circle(d: ) }",
    ] {
        d.write("source.part", format!("{prefix} {tail} }}"));
        assert!(compile_at(&parse(&src).unwrap(), &Default::default(), &file).is_err());
    }
}

#[test]
fn qualified_header_list_does_not_hide_invalid_reached_body() {
    let d = TempDir::new("qualified_header_invalid");
    for version in [2, 3] {
        let prefix = format!(
            "partdown {version} part \"Provider\" {{ let points = [[-2 mm,0 mm],[2 mm,0 mm]] let width = 5 mm sketch s on xy {{ r = rect(8 mm,6 mm) }} stock = extrude(s,2 mm)"
        );
        let src = consumer(version, "use a = part(\"source.part\")", "a.points");
        let file = d.write("main.part", &src);
        for tail in [
            "let points = 9 mm",
            "let points = [[3 mm,]]",
            "let points = [[0 mm,0 mm,0 mm]]",
            "broken = hole(stock.top, at: [0 mm,0 mm], d: )",
            "let points = 9 mm next = unsupported_operation(1 mm)",
        ] {
            d.write("source.part", format!("{prefix} {tail} }}"));
            let err =
                compile_at(&parse(&src).unwrap(), &Default::default(), &file).expect_err(tail);
            assert!(err.byte_offset().is_some());
        }
        d.write(
            "source.part",
            format!("{prefix} next = unsupported_operation(1 mm) }}"),
        );
        let result = compile_at(&parse(&src).unwrap(), &Default::default(), &file).unwrap();
        verify_step_volume(result.model(), 6. * PI, 1e-6);
        // An ordinary scalar-only declaration read keeps the legacy scope.
        d.write(
            "source.part",
            format!("{prefix} broken = hole(stock.top, at: [0 mm,0 mm], d: ) }}"),
        );
        let scalar = format!(
            "partdown {version} part \"Scalar\" {{ use a = part(\"source.part\") sketch s on xy {{ r = rect(a.width, 2 mm) }} stock = extrude(s, 1 mm) }}"
        );
        let file = d.write("scalar.part", &scalar);
        let result = compile_at(&parse(&scalar).unwrap(), &Default::default(), &file).unwrap();
        verify_step_volume(result.model(), 10., 1e-6);
    }
}

#[test]
fn unused_late_point_list_does_not_change_scalar_declaration_reads() {
    let d = TempDir::new("qualified_unused_late");
    for version in [2, 3] {
        let prefix = format!(
            "partdown {version} part \"Provider\" {{ let width = 5 mm sketch s on xy {{ r = rect(8 mm,6 mm) }} stock = extrude(s,2 mm)"
        );
        let scalar = format!(
            "partdown {version} part \"Scalar\" {{ use a = part(\"source.part\") sketch s on xy {{ r = rect(a.width, 2 mm) }} stock = extrude(s, 1 mm) }}"
        );
        let file = d.write("scalar.part", &scalar);
        let qualified = consumer(version, "use a = part(\"source.part\")", "a.points");
        let qualified_file = d.write("qualified.part", &qualified);
        for tail in [
            "let points = 9 mm",
            "let unrelated = [[3 mm,]]",
            "broken = hole(stock.top, at: [0 mm,0 mm], d: )",
        ] {
            let child = format!("{prefix} let points = [[-2 mm,0 mm],[2 mm,0 mm]] {tail} }}");
            d.write("source.part", &child);
            let result = compile_at(&parse(&scalar).unwrap(), &Default::default(), &file).unwrap();
            verify_step_volume(result.model(), 10., 1e-6);
            assert!(
                compile_at(
                    &parse(&qualified).unwrap(),
                    &Default::default(),
                    &qualified_file
                )
                .is_err()
            );
        }
        d.write(
            "source.part",
            format!("{prefix} let unrelated = 7 mm let points = [[-2 mm,0 mm],[2 mm,0 mm]] }}"),
        );
        let requested = scalar.replace("a.width", "a.unrelated");
        let file = d.write("scalar.part", &requested);
        let result = compile_at(&parse(&requested).unwrap(), &Default::default(), &file).unwrap();
        // Explicitly requesting the late scalar is supported; the subsequent
        // unused point list still does not participate in declaration loading.
        verify_step_volume(result.model(), 14., 1e-6);
    }
}
