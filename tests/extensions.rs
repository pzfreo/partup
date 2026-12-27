#![cfg(feature = "experimental")]

//! PartUp-specific controls. These are not language evidence.
mod common;
use partup::{evaluate, evaluate_at, export_step, parse};
fn source(body: &str) -> String {
    format!(r#"partdown 2 part "Control" {{ {body} }}"#)
}
fn build(body: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(&source(body))?, &Default::default())
}
const BASE: &str = "sketch s on xy { p = rect(6,4) } stock = extrude(s,5)";
fn volume(body: &str, v: f64) {
    let model = build(body).unwrap();
    common::verify_step_volume(&model, v, 1e-6);
}
#[test]
fn edit_and_exchange() {
    volume(
        &format!(
            "{BASE} copy = directEdit(affine_join,at:[],values:[-1,0,0,6,0,1,0,0,0,0,1,0]) result = directEdit(exchange,at:[],values:[])"
        ),
        240.,
    );
    volume(
        &format!("{BASE} left = directEdit(split_positive,at:[],values:[1,0,0,1,0,0])"),
        40.,
    );
    volume(
        &format!("{BASE} top = directEdit(offset_faces,at:[[0,0,5]],values:[1])"),
        144.,
    );
    for call in [
        "fillet_radii,at:[[3,2,5]],values:[1]",
        "offset_faces,at:[[8,2,5]],values:[1]",
        "offset,at:[],values:[1,2]",
        "unknown,at:[],values:[]",
    ] {
        assert!(
            build(&format!("{BASE} changed = directEdit({call})")).is_err(),
            "{call}"
        );
    }
}
const FRAME: &str = "origin:[1,2,3],z:[0,1,0],x:[1,0,0]";
#[test]
fn curves_and_slab() {
    let circle = "[[arc([0,0],2,0,6.283185307179586)]]";
    volume(
        &format!("part1 = precisionSweep(extrude,{FRAME},{circle},7)"),
        28. * std::f64::consts::PI,
    );
    volume(
        &format!("part1 = precisionSweep(ruled,{FRAME},[section(0,{circle}),section(2,{circle})])"),
        8. * std::f64::consts::PI,
    );
    let knots = "[0,0,0,0,1,1,1,1]";
    let h = "[3,3,3,3]";
    volume(
        &format!("part1 = precisionSweep(slab,{FRAME},[5,4],{knots},{knots},[{h},{h},{h},{h}])"),
        60.,
    );
    let spline = "bspline(2,[0,1,2,3,4,5,6,7,8],[[0,0],[2,0],[2,2],[0,2],[0,0],[2,0]])";
    let model = build(&format!(
        "part1 = precisionSweep(extrude,{FRAME},[[{spline}]],5)"
    ))
    .unwrap();
    assert!(model.measurements().volume > 10.);
    let brep = common::read_valid_step(&export_step(&model).unwrap());
    assert_eq!(brep.solid_ids().count(), 1);
    common::assert_close(
        springrep::measure::volume(&brep),
        model.measurements().volume,
        1e-6,
    );
    assert!(
        build(&format!(
            "part1 = precisionSweep(extrude,{FRAME},[[line([0,0],[2,0])]],5)"
        ))
        .is_err()
    );
}
#[test]
fn step_dependency() {
    let dir = common::TempDir::new("exchange");
    let design = dir.write("drawing.part", source("stock = readStep(\"block.step\")"));
    dir.write("block.step", export_step(&build(BASE).unwrap()).unwrap());
    let load = |path: &str| {
        evaluate_at(
            &parse(&source(&format!("stock = readStep(\"{path}\")"))).unwrap(),
            &Default::default(),
            &design,
        )
    };
    assert!((load("block.step").unwrap().measurements().volume - 120.).abs() < 1e-6);
    for path in ["../block.step", "drawing.part", "absent.step"] {
        assert!(load(path).is_err());
    }
}
#[test]
fn signed_radius_and_loops_are_preserved() {
    volume(
        &format!("tool = precisionSweep(sphere,{FRAME},3)"),
        36. * std::f64::consts::PI,
    );
    assert!(build(&format!("tool = precisionSweep(sphere,{FRAME},-3)")).is_err());
    assert!(build(&format!("tool = precisionSweep(extrude,{FRAME},[[arc([0,0],2,0,6.283185307179586)],[arc([5,0],1,0,-6.283185307179586)]],2)")).is_err());
}

#[test]
fn explicit_binary_booleans_work_under_experimental() {
    let pair = "sketch a on xy { r = rect(6,4) } left = extrude(a,2) \
                sketch b on xy { r = rect(6,4,center:[4,0]) } right = extrude(b,2)";
    volume(&format!("{pair} result = union(left,right)"), 80.);
    volume(&format!("{pair} result = difference(left,right)"), 32.);
    volume(&format!("{pair} result = intersection(left,right)"), 16.);
    volume(
        "sketch s on xy { p = rect(6,4) * rect(4,6) } stock = extrude(s,2)",
        32.,
    );
}
