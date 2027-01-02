mod common;
use partup::{Model, evaluate, parse};
fn build(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Helical sector\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}
#[test]
fn inline_axis_preserves_signed_screw_motion() {
    // The translated axis is y=1. The profile spans radii 4..6,
    // area 2 and mean radius 5. Quarter turn sweeps volume 5*pi.
    // Positive pitch gives +1 axial advance for either angular sign.
    let sketch = "sketch q on yz { outline=rect(2,1,center:[6,0.5]) }";
    let axis = "place(origin:[0,1,0],z:[0,0,1],x:[1,0,0])";
    for version in [2, 3] {
        for hand in ["left", "right"] {
            let direct=build(version,&format!("{sketch} body=sweep(q,along:helix(pitch:4,turns:0.25,about:{axis},hand:{hand}))")).unwrap();
            let named=build(version,&format!("frame spindle={axis} {sketch} body=sweep(q,along:helix(pitch:4,turns:0.25,about:spindle,hand:{hand}))")).unwrap();
            let m = direct.measurements();
            let n = named.measurements();
            assert_eq!(m, n);
            assert!((m.volume - 5. * std::f64::consts::PI).abs() < 0.01);
            assert!((m.bbox_max[2] - 2.).abs() < 1e-5);
            if hand == "left" {
                assert!(m.bbox_max[0] > 5.99 && m.bbox_min[0] > -1e-5)
            } else {
                assert!(m.bbox_min[0] < -5.99 && m.bbox_max[0] < 1e-5)
            }
            let b =
                springrep::step::read(partup::export_step(&direct).unwrap().as_bytes(), "helix")
                    .unwrap();
            assert!(b.rejected.is_empty());
            assert!(springrep::check::check(&b.brep).is_empty());
        }
    }
}

#[test]
fn inline_cut_and_legacy_named_place() {
    // A quarter-turn of the same radial profile removes 5π from a
    // 20×20×5 stock containing the complete screw path.
    let sketch = "sketch pad on xy { p=rect(20,20) } stock=extrude(pad,5) sketch q on yz { outline=rect(2,1,center:[6,1.5]) }";
    let axis = "place(origin:[0,1,0],z:[0,0,2])";
    for version in [2, 3] {
        let inline = build(
            version,
            &format!(
                "{sketch} groove=cut(q,along:helix(pitch:4,turns:0.25,about:{axis},hand:left))"
            ),
        )
        .unwrap();
        let named = build(version, &format!("frame place={axis} {sketch} groove=cut(q,along:helix(pitch:4,turns:0.25,about:place,hand:left))")).unwrap();
        assert_eq!(inline.measurements(), named.measurements());
        assert!((inline.measurements().volume - (2000. - 5. * std::f64::consts::PI)).abs() < 0.01);
        let read = springrep::step::read(
            partup::export_step(&inline).unwrap().as_bytes(),
            "helix cut",
        )
        .unwrap();
        assert!(read.rejected.is_empty());
        assert!(springrep::check::check(&read.brep).is_empty());
    }
}

#[test]
fn invalid_inline_axis_options_are_located() {
    let sketch = "sketch q on yz { outline=rect(2,1,center:[6,0.5]) }";
    for axis in [
        "place(origin:[0,1,0],z:[0,0,0])",
        "place(origin:[0,1,0],z:[0,0,1],x:[0,0,1])",
        "place(origin:[0,1,0],z:[0,0,1],z:[0,1,0])",
        "place(origin:[0,1],z:[0,0,1])",
    ] {
        for version in [2, 3] {
            let error = build(
                version,
                &format!("{sketch} body=sweep(q,along:helix(pitch:4,turns:0.25,about:{axis}))"),
            )
            .expect_err("invalid axis must fail");
            assert!(error.location().byte.is_some(), "{error}");
        }
    }
}
