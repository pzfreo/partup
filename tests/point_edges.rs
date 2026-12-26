#![cfg(feature = "experimental")]

mod common;
use partup::{Model, evaluate, parse};

fn make(action: &str) -> partup::Result<Model> {
    let source = format!(
        r#"partdown 2 part "Edge picks" {{
   let half = 5 mm
   sketch stock on xy {{ outline = rect(10,12) }}
   block = extrude(stock,8)
   {action}
 }}"#
    );
    evaluate(&parse(&source)?, &Default::default())
}

#[test]
fn select_separate_edges_with_expressions() {
    let m = make("round = fillet(edges(at:[[half,6,1],[-5,-6,4]]),1)").unwrap();
    let v = 960. - 16. * (1. - std::f64::consts::PI / 4.);
    let brep = common::verify_step_volume(&m, v, 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn select_after_a_cut() {
    let m=make("sketch hole on block.top { c = circle(r:2) } bore = cut(hole) rim = chamfer(edges(at:[[0,2,8]]),1)").unwrap();
    let removed = std::f64::consts::PI * (4. * 7. + (4. + 6. + 9.) / 3.);
    let brep = common::verify_step_volume(&m, 960. - removed, 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn two_points_on_one_edge_select_it_once() {
    let m = make("round = fillet(edges(at:[[5,6,1],[5,6,4]]),1)").unwrap();
    let brep = common::verify_step_volume(&m, 960. - 8. * (1. - std::f64::consts::PI / 4.), 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn reject_missing_or_ambiguous_edges() {
    for (points, msg) in [
        ("[0,0,0]", "no edge"),
        ("[5,6,9]", "no edge"),
        ("[5,6,8]", "ambiguous edge"),
        ("[5,6,1],[5,6.01,1]", "no edge"),
    ] {
        let err = make(&format!("round = fillet(edges(at:[{points}]),1)")).unwrap_err();
        assert!(err.to_string().contains(msg), "{err}");
    }
    for invalid in ["[]", "[[1,2]]", "[[1,2,3,4]]", "[[5,6,45 deg]]"] {
        assert!(make(&format!("edge = chamfer(edges(at:{invalid}),1)")).is_err());
    }
    assert!(make("edge = chamfer(edges(at:[[5,6,4]]),0)").is_err());
}
