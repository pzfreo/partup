use partup::{
    check_preamble, evaluate,
    ir::{Model, ParameterType},
    parse,
};
use std::collections::BTreeMap;
const BLOCK: &str = include_str!("../examples/mount.part");
fn model(s: &str) -> Result<Model, String> {
    evaluate(&parse(s)?, &Default::default())
}

#[test]
fn ir_preserves_design_intent() {
    let m = model(BLOCK).unwrap();
    assert_eq!(m.first.sketch, "plan");
    assert_eq!(m.first.profile, "stock");
    assert_eq!(m.first.feature, "body");
    assert_eq!(m.hole.as_ref().unwrap().name, "pilot");
    assert_eq!(m.pmi.h7.as_deref(), Some("fit"));
    let zone = m.pmi.position.as_ref().unwrap();
    assert_eq!(
        (zone.name.as_str(), zone.diameter, zone.datum),
        ("location", 0.1, 0)
    );
    let mat = m.metadata.material.as_ref().unwrap();
    assert_eq!(mat.density_g_mm3, Some(0.0078));
    assert_eq!(mat.modulus_mpa, Some(210000.));
    assert_eq!(mat.ultimate_mpa, Some(900.));
    assert_eq!(m.metadata.color.as_deref(), Some("#416276"));
    let routes = &m.metadata.routes;
    assert_eq!(routes[0].steps[1].name, "machine");
    assert_eq!(routes[1].steps[0].process.as_deref(), Some("SLM"));
    assert_eq!(routes[1].material.as_ref().unwrap().name, "Stainless");
    assert_eq!(routes[1].label.as_deref(), Some("Prototype"));
    assert_eq!(m.frames["bed"].z, [0., 0., -1.]);
    assert_eq!(m.frames["reference"].x, [1., 0., 0.]);
    assert_eq!(m.frames["reference"].z, [0., 0., 1.]);
    assert_eq!(m.frames["mount"].origin, [10., 0., m.first.height]);
    assert!((m.first.height - 10.).abs() < 1e-10);
}
#[test]
fn typed_overrides() {
    let ast = parse(BLOCK).unwrap();
    let overrides = BTreeMap::from([
        ("angle".into(), 90.),
        ("pitch".into(), 22.),
        ("rows".into(), 3.),
    ]);
    let m = evaluate(&ast, &overrides).unwrap();
    assert_eq!(m.dimensions(), [66., 22., 22.]);
    assert_eq!(m.parameters[0].default, 20.);
    assert_eq!(m.parameters[0].value, 22.);
    assert_eq!(m.parameters[2].kind, ParameterType::Angle);
    assert!(!m.parameters[2].bounded);
    assert_eq!(m.frames["mount"].origin, [11., 0., 22.]);
    for (name, value) in [
        ("angle", f64::INFINITY),
        ("factor", f64::NAN),
        ("rows", 1.2),
        ("pitch", 26.),
    ] {
        assert!(evaluate(&ast, &BTreeMap::from([(name.into(), value)])).is_err());
    }
}
#[test]
fn procurement_and_process_options() {
    let s = include_str!("../examples/blank.part");
    let insert = |text: &str| {
        model(&s.replace("param width", &format!("{text} param width")))
            .unwrap()
            .metadata
    };
    let m = insert(r#"bought designation "Spacer" mass 0.025 kg"#);
    assert!(m.bought);
    assert_eq!(m.mass_g, Some(25.));
    assert_eq!(m.designation.as_deref(), Some("Spacer"));
    let m = insert(r#"made by print(walls: 3, infill: 35), warning "test" "#);
    let route = &m.routes[0];
    assert_eq!(route.steps[0].walls, Some(3));
    assert_eq!(route.steps[0].infill_percent, Some(35.));
    assert_eq!(route.warning.as_deref(), Some("test"));
}
#[test]
fn dimensions_and_functions() {
    for (expr, expected) in [
        ("sqrt(pitch * pitch)", 20.),
        ("0.003 m", 3.),
        ("[4 mm, 5 mm, 6 mm][rows]", 6.),
        ("max(1 mm,min(abs(-5 mm),8 mm))", 5.),
        ("pitch * cos(0 rad)", 20.),
        ("pitch * tan(45 deg)", 20.),
        ("pitch * sin(asin(0.5))", 10.),
        ("pitch * cos(acos(0.5))", 10.),
        ("pitch * tan(atan(0.5))", 10.),
    ] {
        let m = model(&BLOCK.replace("pitch * sin(angle)", expr)).unwrap();
        assert!((m.first.height - expected).abs() < 1e-9, "{expr}");
    }
    for expr in [
        "pitch+angle",
        "sin(pitch)",
        "sqrt(pitch)",
        "angle",
        "sqrt(-1)",
        "tan(90 deg)",
        "acos(2)",
        "unknown(1)",
        "min(1)",
        "1 furlong",
        "[1,2][-1]",
        "[1,2][2]",
        "[1 mm,2 deg][0]",
    ] {
        assert!(
            model(&BLOCK.replace("pitch * sin(angle)", expr)).is_err(),
            "{expr}"
        );
    }
}
#[test]
fn reject_invalid_declarations() {
    for (from, to) in [
        ("count = 2", "count = 2.5"),
        ("1..4", "1..4.1"),
        ("2 cm", "30 deg"),
        ("30 deg", "2 mm"),
        ("made by saw", "bought made by saw"),
        ("made by saw", "or made by saw"),
        ("0.0078", "0"),
        ("MPa", "Pa"),
        ("#416276", "#bogus"),
        ("color", "mass 3 g mass 2 g color"),
        ("process:", "walls: 0, process:"),
        ("process:", "infill: 101, process:"),
        ("frame bed", "frame mount"),
        ("axis(pilot", "axis(missing"),
        ("place(body.bottom", "place(other.bottom"),
        ("0, 0, 2", "0, 0, 0"),
        ("2, 0, 0", "0, 0, 3"),
        ("0, 0, 2", "0, 0, pitch"),
    ] {
        assert!(model(&BLOCK.replace(from, to)).is_err(), "{to}");
    }
    let unsupported = BLOCK.replace("on xy", "on unsupported_plane");
    assert!(check_preamble(&unsupported).is_ok());
    assert!(parse(&unsupported).is_err());
    assert!(check_preamble(&BLOCK.replace("sin(angle)", "sin(pitch)")).is_err());
}

#[test]
fn planned_material_and_route_colour_are_independent() {
    let src = r##"partdown 2 part "Pad" {
        material "Oak" (density:750 kg/m3)
        planned material "Cork"
        mass 4 g
        color "#bb8844"
        made by saw
        or made by print, material "Resin", planned material "Nylon", color "#7766ff"
        sketch s on xy { p=rect(12,10) }
        plate=extrude(s,5)
    }"##;
    let m = model(src).unwrap();
    assert!((m.measurements().volume - 600.).abs() < 1e-7);
    let md = m.metadata;
    assert_eq!(md.mass_g, Some(4.));
    assert_eq!(md.material.unwrap().density_g_mm3, Some(0.00075));
    assert_eq!(md.planned_material.unwrap().name, "Cork");
    assert_eq!(md.color.as_deref(), Some("#bb8844"));
    assert!(md.routes[0].planned_material.is_none());
    let alt = &md.routes[1];
    assert_eq!(alt.material.as_ref().unwrap().name, "Resin");
    assert_eq!(alt.planned_material.as_ref().unwrap().name, "Nylon");
    assert_eq!(alt.color.as_deref(), Some("#7766ff"));
    for (key, value) in [
        ("mass", "planned material \"Foam\" mass"),
        (", color", ", planned material \"Other\", color"),
        ("#7766ff", "#zzffff"),
        (", color", ", color \"#112233\", color"),
    ] {
        assert!(parse(&src.replace(key, value)).is_err());
    }
}
