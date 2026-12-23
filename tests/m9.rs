use partwright::{Model, evaluate, evaluate_at, export_step, parse};
use std::{f64::consts::PI, fs, process::Command};
fn model(s: &str) -> Result<Model, String> {
    evaluate(&parse(s)?, &Default::default())
}
fn check(m: &Model, v: f64) {
    assert!((m.measurements().volume - v).abs() < 1e-6);
    let step = export_step(m).unwrap();
    assert!(step.contains("MANIFOLD_SOLID_BREP"));
    #[cfg(feature = "ap242")]
    {
        let p = haecceity::step::read_step(step.as_bytes()).unwrap();
        assert!((p.solid_inertia(0).unwrap().volume - v).abs() < 1e-6);
    }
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
    assert!(export_step(&m).unwrap().contains("B_SPLINE_CURVE"));
    check(&m, m.measurements().volume);
    let s = r#"partdown 2 part "Strip" {let e=[[2,0],[4,0],[6,0]] sketch p on xy {s=path([0,0],spline(e),line([6,2]),line([0,2]))} a=extrude(p,2)}"#;
    check(&model(s).unwrap(), 24.);
    assert!(model(&s.replace("[4,0]", "[2,0]")).is_err());
}
#[test]
fn gear_envelope() {
    let s = r#"partdown 2 part "Gear" {sketch p on xy {s=gear(20,module:1,backlash:0.1)} a=extrude(p,2)}"#;
    let m = model(s).unwrap();
    for d in &m.dimensions()[..2] {
        assert!((*d - 22.).abs() < 1e-6);
    }
    let v = m.measurements().volume;
    assert!(v > 2. * PI * 8.75_f64.powi(2) && v < 2. * PI * 121.);
    assert!(model(&s.replace("0.1", "4")).is_err());
}
#[test]
fn imports_are_local_and_scoped() {
    let dir = std::env::temp_dir().join(format!("partwright-import-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let src = dir.join("root.part");
    let a = r#"partdown 2 part "A" { use b=part("b.part") sketch p on xy {s=rect(b.size,3)} a=extrude(p,2)}"#;
    fs::write(&src, a).unwrap();
    let load = |s: &str| evaluate_at(&parse(s).unwrap(), &Default::default(), &src);
    assert!(load(a).is_err());
    let b = dir.join("b.part.txt");
    fs::write(&b,r#"partdown 2 part "B" {param span:length=4 let size=span*2 sketch p on xy {s=circle(d:size)} b=extrude(p,1)}"#).unwrap();
    check(&load(a).unwrap(), 48.);
    assert!(load(&a.replace("b.part", "../b.part")).is_err());
    assert!(model(a).is_err());
    fs::write(&b, a.replace("b.part", "root.part")).unwrap();
    assert!(load(a).unwrap_err().contains("cyclic"));
    fs::remove_dir_all(dir).unwrap();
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
        Command::new(env!("CARGO_BIN_EXE_partwright"))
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
