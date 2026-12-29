mod common;
use partup::{Model, evaluate, evaluate_at, export_step, parse};
use std::{f64::consts::PI, fs, process::Command};
fn model(s: &str) -> partup::Result<Model> {
    evaluate(&parse(s)?, &Default::default())
}
fn check(m: &Model, v: f64) {
    common::verify_step_volume(m, v, 1e-6);
}
#[test]
fn path_sweeps() {
    let rail = model(include_str!("../examples/rail.part")).unwrap();
    check(&rail, 18. * (30. + 24. - 16. + 4. * PI));
    let s = r#"partdown 2 part "Anti" {sketch p on xz {s=rect(2,4,center:[2,3])} a=sweep(p,along:[[2,0,3],[2,8,3],[7,8,3]],bend:0)}"#;
    check(&model(s).unwrap(), 104.);
    assert!(model(&s.replace("[2,0,3]", "[2,1,3]")).is_err());
    assert!(model(&s.replace("[2,8,3]", "[5,8,3]")).is_err());
}
#[test]
fn spline_edges_survive() {
    let m = model(include_str!("../examples/fin.part")).unwrap();
    let step = export_step(&m).unwrap();
    assert!(step.contains("B_SPLINE_CURVE"));
    let brep = common::verify_step_text_volume(&step, m.measurements().volume, 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
    // Inscribed polygon [0,0],[3,1],[6,4],[7,8],[6,10],[0,10] has area 54;
    // convex bounding box [0,7]x[0,10] has area 70, extruded by 1 mm.
    assert!(m.measurements().volume > 54. && m.measurements().volume < 70.);
    let s = r#"partdown 2 part "Strip" {let e=[[2,0],[4,0],[6,0]] sketch p on xy {s=path([0,0],spline(e),line([6,2]),line([0,2]))} a=extrude(p,2)}"#;
    check(&model(s).unwrap(), 24.);
    assert!(model(&s.replace("[4,0]", "[2,0]")).is_err());
}
#[test]
fn gear_envelope() {
    let s = r#"partdown 2 part "Gear" {sketch p on xy {s=gear(20,module:1,backlash:0.1)} a=extrude(p,2)}"#;
    let m = model(s).unwrap();
    // Polygonal tooth tips sit on radius 11 with a straight chord across ±angle(hi) around 0°/90°.
    let pitch = 10.0_f64;
    let pa = 20.0_f64.to_radians();
    let base = pitch * pa.cos();
    let tip = pitch + 1.0;
    let hi = ((tip / base).powi(2) - 1.0).sqrt();
    let half = std::f64::consts::TAU / 80.0 - 0.1 / (2.0 * pitch) + pa.tan() - pa;
    let tip_half_angle = half - (hi - hi.atan());
    let expected_span = 2.0 * tip * tip_half_angle.cos();
    for d in &m.dimensions()[..2] {
        assert!(
            (*d - expected_span).abs() < 1e-6,
            "got {d} vs expected {expected_span}"
        );
    }
    let v = m.measurements().volume;
    assert!(v > 2. * PI * 8.75_f64.powi(2) && v < 2. * PI * 121.);
    assert!(model(&s.replace("0.1", "4")).is_err());
}
#[test]
fn imports_are_local_and_scoped() {
    let dir = common::TempDir::new("import");
    let a = r#"partdown 2 part "A" { use b=part("b.part") sketch p on xy {s=rect(b.size,3)} a=extrude(p,2)}"#;
    let src = dir.write("root.part", a);
    let load = |s: &str| evaluate_at(&parse(s).unwrap(), &Default::default(), &src);
    assert!(load(a).is_err());
    let b = dir.write("b.part.txt", r#"partdown 2 part "B" {param span:length=4 let size=span*2 sketch p on xy {s=circle(d:size)} b=extrude(p,1)}"#);
    check(&load(a).unwrap(), 48.);
    assert!(load(&a.replace("b.part", "../b.part")).is_err());
    assert!(model(a).is_err());
    fs::write(&b, a.replace("b.part", "root.part")).unwrap();
    assert!(load(a).unwrap_err().to_string().contains("cyclic"));
}
#[test]
fn world_drilling_and_bound_grid() {
    let m=model(r#"partdown 2 part "Plate" {sketch p on xz(2){a=rect(20,20)} plate=extrude(p,2) let locations=grid(center:[0,0],count:[2,1],step:[6,1]) sketch q on xy {x=repeat(circle(d:1),at:locations)} b=hole(plate.end,at:[[2,0,3],[5,0,-2]],d:2) frame screws=axis(b,at:plate.end)}"#).unwrap();
    assert_eq!(m.frame_sets["screws"][0].origin, [2., -4., 3.]);
    check(&m, 800. - 4. * PI);
}
#[test]
fn cli_info_and_help() {
    let run = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_partup"))
            .args(args)
            .output()
            .unwrap()
    };
    for cmd in ["info", "check", "build", "example"] {
        assert!(run(&[cmd, "--help"]).status.success());
    }
    let info = run(&["info", "--json", "examples/jig.part", "--set", "pitch=26"]);
    let data: serde_json::Value = serde_json::from_slice(&info.stdout).unwrap();
    assert_eq!(data["dimensions_mm"][0], 40.);
    assert_eq!(data["parameters"][0]["value"], 26.);
    assert_eq!(
        run(&["example", "jig"]).stdout,
        include_bytes!("../examples/jig.part")
    );
    assert_eq!(
        run(&["build", "--set", "pitch=NaN", "x"]).status.code(),
        Some(2)
    );
}
