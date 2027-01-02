mod common;
use partup::{Model, evaluate, parse};
fn build(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Oblique split\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}
#[test]
fn exact_oblique_halfspace_and_reversed_normal() {
    let stock = "sketch p on xy { outline=rect(12,8,center:[6,4]) } stock=extrude(p,6)";
    for version in [2, 3] {
        for (z, volume, max_z) in [("[-1,0,4]", 336., 5.), ("[1,0,-4]", 240., 6.)] {
            let m=build(version,&format!("{stock} frame slope=place(origin:[0,0,2],z:{z},x:[0,1,0]) trimmed=cut(above:slope)")).unwrap();
            assert!((m.measurements().bbox_max[2] - max_z).abs() < 1e-7);
            common::verify_step_volume(&m, volume, 1e-6);
        }
    }
}
#[test]
fn translated_plane_keeps_negative_halfspace() {
    let body = "sketch p on xy(-10) { outline=rect(12,8,center:[-6,4]) } stock=extrude(p,6)
        frame slope=place(origin:[-12,0,-8],z:[-1,0,4],x:[0,1,0])
        trimmed=cut(above:slope)";
    let m = build(3, body).unwrap();
    assert!((m.measurements().bbox_min[2] + 10.).abs() < 1e-7);
    assert!((m.measurements().bbox_max[2] + 5.).abs() < 1e-7);
    common::verify_step_volume(&m, 336., 1e-6);
}
#[test]
fn malformed_or_unavailable_frame_is_diagnosed() {
    let stock = "sketch p on xy { outline=rect(12,8,center:[6,4]) } stock=extrude(p,6)";
    for tail in [
        "trim=cut(above:missing)",
        "frame slope=place(origin:[0,0,2],z:[0,0,0],x:[0,1,0]) trim=cut(above:slope)",
        "frame slope=place(origin:[0,0,2],z:[0,0,1],x:[0,0,1]) trim=cut(above:slope)",
    ] {
        assert!(build(2, &format!("{stock} {tail}")).is_err());
    }
}
