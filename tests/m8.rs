use partwright::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;
fn model(body: &str) -> Result<Model, String> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "M8" {{ {body} }}"#))?,
        &Default::default(),
    )
}
fn verify(m: &Model, volume: f64) {
    let near = |v: f64| assert!((v - volume).abs() < 1e-6, "{v} vs {volume}");
    near(m.measurements().volume);
    let data = export_step(m).unwrap();
    assert!(data.contains("MANIFOLD_SOLID_BREP"));
    #[cfg(feature = "ap242")]
    {
        let p = haecceity::step::read_step(data.as_bytes()).unwrap();
        near(
            (0..p.solids.len())
                .map(|i| p.solid_inertia(i).unwrap().volume)
                .sum(),
        );
    }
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
