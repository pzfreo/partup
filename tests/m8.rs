mod common;
use partup::{Model, evaluate, parse};
use std::f64::consts::PI;
fn model(body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "M8" {{ {body} }}"#))?,
        &Default::default(),
    )
}
fn verify(m: &Model, volume: f64) {
    common::verify_step_volume(m, volume, 1e-6);
}
const BASE: &str = "sketch s on xy(2){p=rect(20,10)} plate=extrude(s,6)";
#[test]
fn reusable_profiles() {
    let m=model("let dims=[8,4] let size=3 let base=formula(w,is:rect(w,dims[1])) let bar=formula(size,is:base(size)) sketch s on xy{p=bar(dims[0]) + move(base(size),by:[10,0])} a=extrude(s,2)").unwrap();
    verify(&m, 88.);
}
#[test]
fn blind_pattern_from_bottom() {
    let m=model(&format!("{BASE} let pts=[[-4,-2],[4,-2]] holes=hole(plate.bottom,at:pts,d:2,depth:3) frame seats=axis(holes,at:holes.floor) frame bed=place(plate.bottom,at:[1,-2])")).unwrap();
    assert_eq!(m.frames["bed"].origin, [1., 2., 2.]);
    let group = &m.frame_sets["seats"];
    assert_eq!(group.len(), 2);
    assert_eq!(group[0].origin, [-4., 2., 5.]);
    assert_eq!(group[1].origin, [4., 2., 5.]);
    assert_eq!(group[0].z, [0., 0., -1.]);
    verify(&m, 1200. - 6. * PI);
}
#[test]
fn countersink_and_override() {
    let f = parse(include_str!("../examples/jig.part")).unwrap();
    let m = evaluate(&f, &[("pitch".into(), 24.)].into()).unwrap();
    assert_eq!(m.frame_sets["axes"][0].origin, [-12., 0., 6.]);
    let stock = (38. * 18. - 16. + 4. * PI) * 6.;
    let removed = PI * (4. * 4. + 2. * (16. + 8. + 4.) / 3.);
    verify(&m, stock - 2. * removed);
}
#[test]
fn grid_then_another_operation() {
    let m=model(&format!("{BASE} holes=hole(plate.top,at:grid(center:[0,0],count:[2,2],step:[8,5]),d:2) pocket=hole(plate.top,at:[0,0],d:3,depth:2)")).unwrap();
    verify(&m, 1200. - 28.5 * PI);
}
#[test]
fn world_anchor_projects_onto_cap() {
    let m = model(
        "sketch s on yz(-6){p=circle(d:4)} pin=extrude(s,10) frame bed=place(pin.start,at:[0,2,3])",
    )
    .unwrap();
    assert_eq!(m.frames["bed"].origin, [-6., 2., 3.]);
}
#[test]
fn tilted_plane_and_rotated_solids() {
    let m=model("sketch s on place(origin:[10,0,1],z:[1,0,1],x:[0,1,0]){p=rect(2,3)} boss=extrude(s,2,both:true) bosses=spin(boss,count:4,about:z)").unwrap();
    assert_eq!(m.measurements().solids, 4);
    assert!((m.measurements().centroid[2] - 1.).abs() < 1e-7);
    verify(&m, 48.);
}
#[test]
fn invalid_patterns_and_formulas() {
    for suffix in [
        "holes=hole(plate.top,at:[[0,0],[1,0]],d:2)",
        "holes=hole(plate.top,at:[[18,0]],d:2)",
        "holes=hole(plate.top,at:[[0,0]],d:2,countersink_d:1)",
        "holes=hole(plate.top,at:[[0,0]],d:2) frame seats=axis(holes,at:holes.floor)",
        "let foo=formula(a,a,is:rect(a,1))",
        "let foo=formula(a,is:rect(a,1)) sketch t on xy{p=foo()}",
        "let foo=formula(is:rect(x,1)) let x=2 sketch t on xy{p=foo()}",
        "let p=[1,2] let x=p[2]",
        "a=spin(plate,count:1,about:z)",
    ] {
        assert!(model(&format!("{BASE} {suffix}")).is_err(), "{suffix}");
    }
}

#[test]
fn single_top_holes_can_precede_more_machining() {
    let m = model(&format!(
        "{BASE}
         inlet=hole(plate.top,at:[-5,0],d:2)
         outlet=hole(plate.top,at:[5,0],d:3)
         pins=hole(plate.top,at:[[0,-3],[0,3]],d:1,depth:2)
         sketch recess on plate.top {{p=rect(2,2)}}
         seat=cut(recess,depth:1)"
    ))
    .unwrap();
    // Two full bores, two shallow pin seats and one square recess.
    verify(&m, 1200. - 6. * PI * (1. + 2.25) - PI - 4.);
}

#[test]
fn a_later_feature_cannot_hide_an_invalid_single_hole() {
    assert!(
        model(&format!(
            "{BASE} miss=hole(plate.top,at:[30,0],d:2)
         next=hole(plate.top,at:[0,0],d:2)"
        ))
        .is_err()
    );
    assert!(
        model(&format!(
            "{BASE} datum A=face(plate.bottom)
         late=hole(plate.top,at:[0,0],d:2)"
        ))
        .is_err()
    );
}

#[test]
fn reversed_sweep_keeps_source_and_destination_distinct_from_high_and_low() {
    let m = model(
        "sketch bar on xz(-7) { p=rect(16,10) }
         blank=extrude(bar,4,down:true)
         spot=hole(blank.end,at:[[3,0,2]],d:2,depth:1)
         frame entry=axis(spot,at:blank.end)
         frame support=place(blank.start,at:[0,0,0])
         frame high=place(blank.top,at:[0,0,0])
         frame low=place(blank.bottom,at:[0,0,0])",
    )
    .unwrap();
    assert_eq!(m.frames["support"].origin, [0., 7., 0.]);
    // World-directional top/bottom select ±Z independently of extrusion axis (#217).
    assert_eq!(m.frames["high"].origin, [0., 0., 5.]);
    assert_eq!(m.frames["low"].origin, [0., 0., -5.]);
    let entry = &m.frame_sets["entry"][0];
    assert_eq!(entry.origin, [3., 11., 2.]);
    assert_eq!(entry.z, [0., 1., 0.]);
    verify(&m, 640. - PI);

    // On a downward XY extrusion, start/end swap relative to top/bottom (+Z/-Z).
    let xy_down = model(
        "sketch bar on xy(7) { p=rect(16,10) }
         blank=extrude(bar,4,down:true)
         frame support=place(blank.start,at:[0,0,0])
         frame dest=place(blank.end,at:[0,0,0])
         frame high=place(blank.top,at:[0,0,0])
         frame low=place(blank.bottom,at:[0,0,0])",
    )
    .unwrap();
    assert_eq!(xy_down.frames["support"].origin, [0., 0., 7.]);
    assert_eq!(xy_down.frames["high"].origin, [0., 0., 7.]);
    assert_eq!(xy_down.frames["dest"].origin, [0., 0., 3.]);
    assert_eq!(xy_down.frames["low"].origin, [0., 0., 3.]);
}

#[test]
fn explicit_frame_without_depth_drills_through_from_the_entry_plane() {
    let m = model(&format!(
        "{BASE} frame inlet=place(origin:[10,0,5],z:[1,0,0],x:[0,1,0])
         vents=hole(inlet,at:[[-2,0],[2,0]],d:2)"
    ))
    .unwrap();
    verify(&m, 1200. - 40. * PI);
}

#[test]
fn opposite_frame_counterbores_start_at_their_respective_faces() {
    let m = model(&format!(
        "{BASE}
         frame left=place(origin:[-10,0,5],z:[-1,0,0],x:[0,1,0])
         frame right=place(origin:[10,0,5],z:[1,0,0],x:[0,1,0])
         a=hole(left,at:[0,0],d:2,depth:5,counterbore_d:4,counterbore_depth:1)
         b=hole(right,at:[0,0],d:2,depth:5,counterbore_depth:1,counterbore_d:4)"
    ))
    .unwrap();
    verify(&m, 1200. - 2. * (4. + 4.) * PI);
    for extra in [
        "counterbore_d:1,counterbore_depth:1",
        "counterbore_d:4,counterbore_depth:6",
        "counterbore_d:4",
    ] {
        assert!(
            model(&format!(
                "{BASE} frame f=place(origin:[0,0,8],z:[0,0,1])
             bad=hole(f,at:[0,0],d:2,depth:4,{extra})"
            ))
            .is_err()
        );
    }
}
