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
            .contains("compile_at")
    );
    assert!(
        evaluate(&ast, &BTreeMap::new())
            .unwrap_err()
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
