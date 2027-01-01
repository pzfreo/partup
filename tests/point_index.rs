mod common;
use common::{TempDir, assert_close, verify_step_volume};
use partup::{compile, compile_at, parse};
use std::collections::BTreeMap;

fn part(version: u8, declarations: &str, center: &str) -> String {
    format!(
        "partdown {version} part \"Indexed block\" {{ {declarations} sketch p on xy {{ r = rect(2 mm, 4 mm, center: {center}) }} stock = extrude(p, 3 mm) }}"
    )
}

#[test]
fn count_selects_scalar_inside_coordinates_in_both_versions() {
    for version in [2, 3] {
        let src = part(
            version,
            "param i: count = 1 let xs = [-6 mm, 9 mm]",
            "[xs[i], [-2 mm, 7 mm][i]]",
        );
        let p = parse(&src).unwrap();
        for (i, x, y) in [(0., -6., -2.), (1., 9., 7.)] {
            let result = compile(&p, &BTreeMap::from([("i".into(), i)])).unwrap();
            let m = result.model().measurements();
            assert_eq!(m.bbox_min, [x - 1., y - 2., 0.]);
            assert_eq!(m.bbox_max, [x + 1., y + 2., 3.]);
            verify_step_volume(result.model(), 24., 1e-8);
        }
    }
}

#[test]
fn selected_point_binding_and_nested_component() {
    let src = part(
        3,
        "param i: count = 1 let places = [[-4 mm, 2 mm], [5 mm, -3 mm]] let chosen = places[i]",
        "[chosen[0], places[i][1]]",
    );
    let p = parse(&src).unwrap();
    for (i, x, y) in [(0., -4., 2.), (1., 5., -3.)] {
        let result = compile(&p, &BTreeMap::from([("i".into(), i)])).unwrap();
        let m = result.model().measurements();
        assert_eq!(m.bbox_min, [x - 1., y - 2., 0.]);
        assert_eq!(m.bbox_max, [x + 1., y + 2., 3.]);
    }
}

#[test]
fn qualified_coordinate_alias_keeps_override() {
    let d = TempDir::new("point_index_alias");
    d.write(
        "source.part",
        "partdown 3 part \"Coordinates\" { param pitch = 3 mm let center = [pitch, pitch * -2] }",
    );
    let src = part(
        3,
        "use c = part(\"source.part\", pitch: 5 mm) let local = c.center",
        "local",
    );
    let p = parse(&src).unwrap();
    let path = d.write("block.part", &src);
    let result = compile_at(&p, &Default::default(), &path).unwrap();
    let m = result.model().measurements();
    assert_eq!(m.bbox_min, [4., -12., 0.]);
    assert_eq!(m.bbox_max, [6., -8., 3.]);
    assert_close(m.volume, 24., 1e-8);
}

#[test]
fn invalid_indexes_are_located() {
    for index in ["-1", "2", "0.5", "1 mm"] {
        let src = part(
            3,
            "let values = [2 mm, 7 mm]",
            &format!("[values[{index}], 0 mm]"),
        );
        let error = match parse(&src) {
            Err(e) => e,
            Ok(p) => compile(&p, &Default::default()).expect_err(index),
        };
        assert!(error.byte_offset().is_some(), "{index}: {error:?}");
    }
}

#[test]
fn literal_nested_row_selection() {
    for i in [0., 1.] {
        let src = part(
            3,
            "param i: count = 0 let chosen = [[3 mm, -6 mm], [9 mm, 4 mm]][i]",
            "chosen",
        );
        let result = compile(&parse(&src).unwrap(), &BTreeMap::from([("i".into(), i)])).unwrap();
        let min = if i == 0. { [2., -8., 0.] } else { [8., 2., 0.] };
        assert_eq!(result.model().measurements().bbox_min, min);
    }
}

#[test]
fn named_point_selection_in_coordinate_position() {
    let src = part(
        3,
        "param i: count = 1 let places = [[-4 mm, 2 mm], [5 mm, -3 mm]]",
        "places[i]",
    );
    let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
    assert_eq!(result.model().measurements().bbox_min, [4., -5., 0.]);
}

#[test]
fn variable_length_placement_alternatives() {
    let source = "partdown 3 part \"Perforated block\" { param i: count = 0 sketch p on xy { r = rect(12 mm, 8 mm) } stock = extrude(p, 2 mm) bore = hole(stock.top, at: [[[-3 mm, 0 mm]], [[-3 mm, 0 mm], [3 mm, 0 mm]]][i], d: 2 mm) }";
    let p = parse(source).unwrap();
    for i in [0., 1.] {
        let result = compile(&p, &BTreeMap::from([("i".into(), i)])).unwrap();
        verify_step_volume(
            result.model(),
            192. - (i + 1.) * 2. * std::f64::consts::PI,
            1e-6,
        );
    }
}

#[test]
fn assembly_component_override_selects_original_point() {
    let d = TempDir::new("point_index_assembly");
    d.write(
        "block.part",
        part(
            3,
            "param i: count = 0 let p = [[-9 mm, 3 mm], [7 mm, -2 mm]][i]",
            "p",
        ),
    );
    let src = "partdown 3 assembly \"Index placement\" { use item = part(\"block.part\", i: 1) }";
    let path = d.write("main.asm", src);
    let assembly = partup::compile_assembly(src, &path).unwrap();
    assert_close(assembly.measurements.volume, 24., 1e-8);
    assert_eq!(assembly.measurements.bbox_min, [6., -4., 0.]);
    common::verify_step_text_volume(&assembly.export_step().unwrap(), 24., 1e-8);
}

#[test]
fn inline_indexed_point_preserves_existing_geometry() {
    let src = part(3, "param k: count = 1", "[[3 mm, 5 mm], [-7 mm, 2 mm]][k]");
    let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
    assert_eq!(result.model().measurements().bbox_min, [-8., 0., 0.]);
}

#[test]
fn trivia_before_inline_point_index() {
    let src = part(
        3,
        "param k: count = 1",
        "[[1 mm, 4 mm], [8 mm, 5 mm]] // choice\n[k]",
    );
    let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
    assert_eq!(result.model().measurements().bbox_min, [7., 3., 0.]);
}

#[test]
fn literal_and_signed_zero_point_selection() {
    for index in ["0", "-k", "-(k-k)"] {
        let src = part(
            3,
            &format!(
                "param k: count = 0 let pts = [[-4 mm, 2 mm], [5 mm, -3 mm]] let chosen = pts[{index}]"
            ),
            "chosen",
        );
        let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
        assert_eq!(result.model().measurements().bbox_min, [-5., 0., 0.]);
    }
}

#[test]
fn invalid_selected_alternatives_and_duplicate_alias_are_located() {
    for declarations in [
        "param k: count = 1 let chosen = [[20 mm, missing], [30 mm, 50 mm]][k]",
        "param k: count = 1 let chosen = [[20 deg, 10 mm], [30 mm, 50 mm]][k]",
        "let pts = [[1 mm, 2 mm], [3 mm, 4 mm]] let chosen = pts[0+0] let chosen = pts[0+0]",
    ] {
        let src = part(3, declarations, "chosen");
        let result = compile(&parse(&src).unwrap(), &Default::default()).expect_err(declarations);
        assert!(result.byte_offset().is_some(), "{result:?}");
    }
}

#[test]
fn sibling_namespace_cannot_be_replaced_by_alias() {
    let dir = TempDir::new("alias_namespace");
    dir.write(
        "fields.part",
        "partdown 3 part \"Fields\" { param y = 67 mm let pos = [20 mm,42 mm] }",
    );
    let src = part(
        3,
        "use lib = part(\"fields.part\") let lib = lib.pos",
        "[10 mm, lib.y]",
    );
    let path = dir.write("block.part", &src);
    let err = compile_at(&parse(&src).unwrap(), &Default::default(), &path)
        .expect_err("duplicate namespace");
    assert!(err.byte_offset().is_some(), "{err:?}");
}

#[test]
fn signed_zero_in_direct_coordinate_and_chained_component() {
    let decl = "param k: count = 0 let pts = [[-4 mm, 2 mm], [5 mm, -3 mm]]";
    for center in ["pts[-k]", "[pts[-k][-(k-k)], pts[-k][1]]"] {
        let result = compile(&parse(&part(3, decl, center)).unwrap(), &Default::default()).unwrap();
        assert_eq!(result.model().measurements().bbox_min, [-5., 0., 0.]);
    }
}

#[test]
fn row_length_variation_preserves_selected_length_and_dimensions() {
    let src = part(
        3,
        "param k: count = 1 let chosen = [[1 mm, 2 mm], [3 mm, 4 mm, 5 mm, 6 mm]][k]",
        "[chosen[3], chosen[2]]",
    );
    let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
    assert_eq!(result.model().measurements().bbox_min, [5., 3., 0.]);
    let invalid = part(
        3,
        "param k: count = 0 let chosen = [[1 mm, 2 mm], [3 mm, 4 mm, 5 mm], [6 mm, 7 mm, 8 deg]][k]",
        "chosen",
    );
    let err = compile(&parse(&invalid).unwrap(), &Default::default()).unwrap_err();
    assert!(err.byte_offset().is_some());
}

#[test]
fn indexed_bound_named_in_preserves_length_range() {
    let src = "partdown 3 part \"Range\" { let in = [[1 mm,2 mm],[3 mm,4 mm]] param h: length = 6 in in[0][0]..200 mm sketch p on xy { r = rect(3 mm,4 mm) } stock = extrude(p,h) }";
    let result = compile(&parse(src).unwrap(), &Default::default()).unwrap();
    assert_close(result.model().measurements().volume, 72., 1e-8);
}

#[test]
fn selected_row_after_leading_comment() {
    for version in [2, 3] {
        let src = part(
            version,
            "param k: count = 1 let chosen = // comment\n [[-9 mm,3 mm],[4 mm,5 mm]][k]",
            "chosen",
        );
        let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
        assert_eq!(result.model().measurements().bbox_min, [3., 3., 0.]);
    }
}

#[test]
fn literal_placement_alternatives_validate_all_rows() {
    for invalid in ["missing", "1 deg", "1 mm / 0"] {
        let src = format!(
            "partdown 3 part \"Holes\" {{ param k: count = 0 sketch p on xy {{ r = rect(10 mm,10 mm) }} stock = extrude(p,2 mm) bore = hole(stock.top, at: [[[0 mm,0 mm]],[[1 mm,0 mm],[{invalid},1 mm]]][k], d: 1 mm) }}"
        );
        let error = compile(&parse(&src).unwrap(), &Default::default()).unwrap_err();
        assert!(error.byte_offset().is_some());
    }
}

#[test]
fn named_point_dynamic_access_checks_corresponding_dimensions() {
    for center in ["pts[k]", "[pts[k][0],pts[k][1]]", "chosen"] {
        let declarations = if center == "chosen" {
            "param k: count = 0 let pts = [[0 mm,0 mm],[1 deg,0 mm]] let chosen = pts[k]"
        } else {
            "param k: count = 0 let pts = [[0 mm,0 mm],[1 deg,0 mm]]"
        };
        let error = compile(
            &parse(&part(3, declarations, center)).unwrap(),
            &Default::default(),
        )
        .unwrap_err();
        assert!(error.byte_offset().is_some());
    }
    let src = part(3, "let pts = [[0 mm,0 mm],[1 deg,0 mm]]", "pts[0]");
    assert!(compile(&parse(&src).unwrap(), &Default::default()).is_ok());
}

#[test]
fn existing_named_pattern_choice_remains_lazy() {
    let src = "partdown 3 part \"Named holes\" { param k: count = 0 let safe = [[-2 mm,0 mm]] sketch p on xy { r = repeat(circle(d: 1 mm), at: [safe,unknown][k]) } stock = extrude(p,2 mm) }";
    let result = compile(&parse(src).unwrap(), &Default::default()).unwrap();
    verify_step_volume(result.model(), 0.5 * std::f64::consts::PI, 1e-6);
}

#[test]
fn chained_selection_validates_both_stages() {
    for (points, axis) in [
        ("[[7 mm,3 mm],[8 mm,4 deg]]", "0"),
        ("[[7 mm,3 deg],[8 mm,4 deg]]", "k"),
    ] {
        let decl = format!("param k: count = 0 let pts = {points}");
        let src = part(3, &decl, &format!("[pts[k][{axis}], 2 mm]"));
        let err = compile(&parse(&src).unwrap(), &Default::default()).unwrap_err();
        assert!(err.byte_offset().is_some());
        let literal = part(3, &decl, "[pts[0][0], 2 mm]");
        assert!(compile(&parse(&literal).unwrap(), &Default::default()).is_ok());
    }
}

#[test]
fn named_point_list_with_inline_scalar_selection() {
    for version in [2, 3] {
        let src = part(
            version,
            "param n: count = 1 let points = [[[9 mm,-4 mm][n],6 mm],[8 mm,10 mm]]",
            "points[1-n]",
        );
        let result = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
        let m = result.model().measurements();
        assert_eq!(m.bbox_min, [-5., 4., 0.]);
        assert_eq!(m.bbox_max, [-3., 8., 3.]);
        verify_step_volume(result.model(), 24., 1e-8);
    }
}

#[test]
fn triple_scalar_selection_is_not_a_world_point_or_skin_grid() {
    for version in [2, 3] {
        for (binding, center) in [
            ("let point = [[2 mm,-8 mm,11 mm][k],5 mm]", "point"),
            (
                "let points = [[[2 mm,-8 mm,11 mm][k],5 mm],[7 mm,9 mm]]",
                "points[k-1]",
            ),
        ] {
            let source = part(version, &format!("param k: count = 1 {binding}"), center);
            let result = compile(&parse(&source).unwrap(), &Default::default()).unwrap();
            let m = result.model().measurements();
            assert_eq!(m.bbox_min, [-9., 3., 0.]);
            assert_eq!(m.bbox_max, [-7., 7., 3.]);
            verify_step_volume(result.model(), 24., 1e-8);
        }
    }
}
