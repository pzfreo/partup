use partwright::{evaluate, export_step, parse};
use std::collections::BTreeMap;
const SOURCE: &str = include_str!("../examples/coupon.part");

#[test]
fn names_spans_and_overrides() {
    let p = parse(SOURCE).unwrap();
    let [
        partwright::ast::Statement::Sketch(sketch),
        partwright::ast::Statement::Sweep(solid),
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
        assert_eq!(evaluate(&p, &BTreeMap::new()).unwrap().height, expected);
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
        let text = export_step(&model).unwrap();
        let read = springrep::step::read(text.as_bytes(), "test").unwrap();
        assert!(read.rejected.is_empty());
        assert!((springrep::measure::volume(&read.brep) - v).abs() < 1e-6);
    }
}
