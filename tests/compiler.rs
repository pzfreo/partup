mod common;
use partup::{
    UuidPolicy, compile, compile_assembly, compile_at, evaluate, evaluate_at, export_ap242,
    export_ap242_with_uuids, export_step, parse, render_png,
};
use std::collections::BTreeMap;
const SOURCE: &str = include_str!("../examples/coupon.part");

#[test]
fn names_spans_and_overrides() {
    let p = parse(SOURCE).unwrap();
    let [
        partup::ast::Statement::Sketch(sketch),
        partup::ast::Statement::Sweep(solid),
    ] = p.history.as_slice()
    else {
        panic!("expected sketch and sweep")
    };
    assert_eq!(sketch.profile_name, "region");
    assert_eq!(
        &SOURCE[solid.height.as_ref().unwrap().span.clone()],
        "(depth + 5) / 5"
    );
    let m = evaluate(&p, &BTreeMap::from([("span".into(), 50.)])).unwrap();
    assert_eq!(m.dimensions(), [50., 25., 6.]);
    for (id, v) in [("span", 51.), ("depth", 20.), ("bore", f64::NAN)] {
        assert!(evaluate(&p, &BTreeMap::from([(id.into(), v)])).is_err());
    }
}
#[test]
fn arithmetic() {
    for (expr, expected) in [
        ("2+3*4", 14.),
        ("20/2/5", 2.),
        ("10-4-1", 5.),
        ("-(-depth)+1", 21.),
        ("span*depth/span", 20.),
    ] {
        let p = parse(&SOURCE.replace("(depth + 5) / 5", expr)).unwrap();
        assert_eq!(
            evaluate(&p, &BTreeMap::new()).unwrap().first.height,
            expected
        );
    }
}
#[test]
fn semantic_errors() {
    for expr in [
        "span*depth",
        "span/span",
        "span/0",
        "missing",
        "-1",
        "span+span*depth",
    ] {
        let p = parse(&SOURCE.replace("(depth + 5) / 5", expr)).unwrap();
        assert!(evaluate(&p, &BTreeMap::new()).is_err(), "{expr}");
    }
    let p = parse(&SOURCE.replace("d: bore", "d: depth")).unwrap();
    assert!(evaluate(&p, &BTreeMap::new()).is_err());
    assert!(parse(&SOURCE.replace("span / 2", &"-".repeat(1000))).is_err());
}
#[test]
fn step_roundtrip() {
    for (s, v) in [
        (SOURCE, 4000. - 80. * std::f64::consts::PI),
        (include_str!("../examples/blank.part"), 2368.),
        (
            include_str!("../examples/pin.part"),
            135. * std::f64::consts::PI,
        ),
    ] {
        let model = evaluate(&parse(s).unwrap(), &BTreeMap::new()).unwrap();
        let brep = common::verify_step_volume(&model, v, 1e-6);
        assert_eq!(brep.solid_ids().count(), 1);
    }
}

#[test]
fn compiled_matches_evaluate_for_step_ap242_and_render() {
    let transverse_source = r#"partdown 2
part "Transverse" {
  sketch s0 on xy { p = rect(20, 12) }
  stock = extrude(s0, 10)
  sketch s_right on stock.right { r = rect(4, 4) }
  sketch s_front on stock.front { f = rect(4, 4) }
  lug = extrude(s_right, 3)
  front_lug = extrude(s_front, 2)
  sketch s_lug on lug.right { c = circle(d: 2) }
  pin = extrude(s_lug, 2)
}"#;
    let rib_source = r#"partdown 2
part "Ribbed" {
  sketch s on yz(-5) { p = polygon([[-2, -2], [14, -2], [14, 0], [0, 0], [0, 14], [-2, 14]]) }
  angle = extrude(s, 10)
  gusset = rib([[1, 6], [7, -2]], on: yz(2), thickness: 2)
  extra = rib([[0, 6], [8, 0]], on: yz(-2), thickness: 2)
}"#;
    for source in [
        SOURCE,
        include_str!("../examples/bearing.part"),
        transverse_source,
        rib_source,
    ] {
        let ast = parse(source).unwrap();
        let compiled = compile(&ast, &BTreeMap::new()).unwrap();
        let evaluated = evaluate(&ast, &BTreeMap::new()).unwrap();
        assert_eq!(compiled.model(), &evaluated);

        #[cfg(feature = "ap242")]
        {
            assert_eq!(
                compiled.export_step().unwrap(),
                export_step(&evaluated).unwrap()
            );
            assert_eq!(
                compiled.export_ap242().unwrap(),
                export_ap242(&evaluated).unwrap()
            );
            let policy = UuidPolicy::Disabled;
            assert_eq!(
                compiled.export_ap242_with_uuids(&policy).unwrap(),
                export_ap242_with_uuids(&evaluated, &policy).unwrap()
            );
        }
        #[cfg(not(feature = "ap242"))]
        {
            if evaluated.pmi.is_empty() {
                assert_eq!(
                    compiled.export_step().unwrap(),
                    export_step(&evaluated).unwrap()
                );
            } else {
                assert!(compiled.export_step().is_err());
                assert!(export_step(&evaluated).is_err());
            }
            assert!(compiled.export_ap242().is_err());
            assert!(export_ap242(&evaluated).is_err());
            assert!(
                compiled
                    .export_ap242_with_uuids(&UuidPolicy::Disabled)
                    .is_err()
            );
            assert!(export_ap242_with_uuids(&evaluated, &UuidPolicy::Disabled).is_err());
        }

        assert_eq!(
            compiled.render_png().unwrap(),
            render_png(&evaluated).unwrap()
        );
    }
}

#[test]
fn compile_at_matches_evaluate_at_for_imports() {
    let dir = common::TempDir::new("compile_at");
    dir.write(
        "plug.part",
        r#"partdown 2
part "Plug" {
  sketch s on xy { c = circle(d: 6) }
  body = extrude(s, 10)
}"#,
    );
    let main_src = r#"partdown 2
part "Body" {
  use plug = part("plug.part")
  sketch s on xy { r = rect(20, 20) }
  block = extrude(s, 10)
  bore = cut(import: plug)
}"#;
    let main = dir.write("body.part", main_src);

    let ast = parse(main_src).unwrap();
    assert!(
        compile(&ast, &BTreeMap::new())
            .unwrap_err()
            .to_string()
            .contains("compile_at")
    );
    assert!(
        evaluate(&ast, &BTreeMap::new())
            .unwrap_err()
            .to_string()
            .contains("evaluate_at")
    );
    let compiled = compile_at(&ast, &BTreeMap::new(), &main).unwrap();
    let evaluated = evaluate_at(&ast, &BTreeMap::new(), &main).unwrap();
    assert_eq!(compiled.model(), &evaluated);
    assert_eq!(
        compiled.export_step().unwrap(),
        export_step(&evaluated).unwrap()
    );
}

#[test]
fn assembly_compile_uses_cached_solid() {
    let path = std::path::Path::new("examples/pair.asm");
    let src = std::fs::read_to_string(path).unwrap();
    let asm = compile_assembly(&src, path).unwrap();
    let step = asm.export_step().unwrap();
    let read = springrep::step::read(step.as_bytes(), "pair").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 2);
}

#[test]
fn structured_errors_report_kind_and_location_across_stages() {
    use partup::{ClipPlane, ErrorKind, RenderOptions, RenderView, load_step};

    // 1. Syntax error carries ErrorKind::Syntax + 1-based line/col + byte offset.
    let syntax_src = "partdown 2\npart \"Bad\" {\n  bad = wobble(1)\n}";
    let err = parse(syntax_src).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Syntax);
    assert_eq!(err.line(), Some(3));
    assert!(err.column().is_some());
    assert!(err.byte_offset().is_some());

    // 2. Evaluation error carries ErrorKind::Model + byte offset resolving to line/col.
    let model_src =
        "partdown 2\npart \"M\" {\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, -2)\n}";
    let ast = parse(model_src).unwrap();
    let err = evaluate(&ast, &BTreeMap::new()).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert_eq!(err.location().resolve_line_col(model_src), Some((4, 18)));

    // 3. Kernel error carries ErrorKind::Kernel + byte offset without fake "kernel:" message prefix.
    let kernel_src = "partdown 2\npart \"K\" {\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, 5)\n  f = fillet(edges(b.top, b.bottom), 1)\n}";
    let ast = parse(kernel_src).unwrap();
    let err = evaluate(&ast, &BTreeMap::new()).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Kernel);
    assert_eq!(err.location().resolve_line_col(kernel_src), Some((5, 3)));
    assert!(!err.message().starts_with("kernel:"));
    assert!(err.message().contains("no matching edges"));

    // 4. Sibling import failure carries sibling filename + resolved child line/col.
    let dir = common::TempDir::new("structured_sibling_err");
    dir.write(
        "bad_child.part",
        "partdown 2\npart \"Child\" {\n  param w: length = 10 deg\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, 5)\n}",
    );
    let root_src = "partdown 2\npart \"Root\" {\n  use c = part(\"bad_child.part\")\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, 5)\n}";
    let root = dir.write("root.part", root_src);
    let ast = parse(root_src).unwrap();
    let err = compile_at(&ast, &BTreeMap::new(), &root).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert_eq!(err.file(), Some("bad_child.part"));
    assert_eq!(err.line(), Some(3));

    // 5. Usage, Render, and Io error kinds.
    assert_eq!(
        RenderView::parse("bogus").unwrap_err().kind(),
        ErrorKind::Usage
    );
    assert_eq!(
        ClipPlane::parse("q=1").unwrap_err().kind(),
        ErrorKind::Usage
    );
    assert_eq!(
        load_step(b"not a step file", "bad").unwrap_err().kind(),
        ErrorKind::Io
    );

    let ok_src =
        "partdown 2\npart \"Box\" {\n  sketch s on xy { r = rect(10, 10) }\n  b = extrude(s, 5)\n}";
    let compiled = compile(&parse(ok_src).unwrap(), &BTreeMap::new()).unwrap();
    let clipped_away = RenderOptions {
        view: RenderView::Iso,
        clips: vec![ClipPlane::parse("z=-100").unwrap()],
        ..Default::default()
    };
    assert_eq!(
        compiled.render_png_with(&clipped_away).unwrap_err().kind(),
        ErrorKind::Render
    );
}
