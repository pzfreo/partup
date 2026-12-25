use partup::{compile_assembly, evaluate, parse};
const PAIR: &str = include_str!("../examples/pair.asm");
fn assembly(s: &str) -> Result<partup::Assembly, String> {
    compile_assembly(s, std::path::Path::new("examples/pair.asm"))
}
fn model(src: &str) -> Result<partup::Model, String> {
    evaluate(&parse(src)?, &Default::default())
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} vs {b}")
}
#[test]
fn placed_pair() {
    let pair = assembly(PAIR).unwrap();
    let m = &pair.measurements;
    assert_eq!(m.solids, 2);
    close(m.volume, 16.);
    for (a, b) in m.centroid.into_iter().zip([3., 1., 1.]) {
        close(a, b)
    }
    for (a, b) in m.dimensions.into_iter().zip([5., 5., 2.]) {
        close(a, b)
    }
    assert_eq!(
        pair.export_step()
            .unwrap()
            .matches("MANIFOLD_SOLID_BREP(")
            .count(),
        2
    );
    let longer = assembly(&PAIR.replace(
        "arm = part(\"link.part\")",
        "arm = part(\"link.part\", span: 6)",
    ))
    .unwrap();
    close(longer.measurements.volume, 20.);
}
#[test]
fn bad_assemblies() {
    for (a, b) in [
        ("at_z: 1", "at_z: 8"),
        ("hinge.z: 3", "hinge.z: 9"),
        ("hinge: 0", "other: 0"),
        ("link.part", "../link.part"),
        ("base.tip", "arm.tip"),
        ("arm.pivot", "arm.missing"),
        ("at: 90", "at: 100"),
    ] {
        assert!(assembly(&PAIR.replace(a, b)).is_err(), "{b}");
    }
}
#[test]
fn loft_shell() {
    let src = r#"partdown 2 part "Open box" {
sketch a on xy {p=rect(10,10)}
sketch b on xy(10) {p=rect(10,10)}
stock=loft([a,b])
open_box=shell(open:stock.start,wall:1)
}"#;
    close(model(src).unwrap().measurements().volume, 424.);
    assert!(model(&src.replace("wall:1", "wall:10")).is_err());
}
#[test]
fn rectangular_islands() {
    let src = r#"partdown 2 part "Tabs" {
sketch s on xy {a=rect(2,3) b=rect(2,3,center:[5,0])}
t=extrude(s,2)
}"#;
    let m = model(src).unwrap().measurements();
    close(m.volume, 24.);
    assert_eq!(m.solids, 2);
}
#[test]
fn sampled_capsule() {
    let s = r#"partdown 2 part "Capsule" {
body=sculpt([limb([[0,0,0],[0,0,4]],d:[4,4])],blend:0,detail:0.25)
seam=cut(below:xy(0))
frame seat=place(seam.floor,at:[0,0])
}"#;
    let m = model(s).unwrap();
    let expected = std::f64::consts::PI * (16. + 16. / 3.);
    assert!((m.measurements().volume / expected - 1.).abs() < 0.03);
    assert_eq!(m.frames["seat"].z, [0., 0., -1.]);
    assert!(model(&s.replace("d:[4,4]", "d:[4]")).is_err());
    assert!(model(&s.replace("detail:0.25", "detail:0.00001")).is_err());
}
