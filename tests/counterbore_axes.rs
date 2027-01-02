mod common;
use partup::{Model, evaluate, parse};

fn build(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Seat axes\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

const HOLES: &str =
    "holes=hole(stock.end,at:[[-9,0],[0,0],[9,0]],d:2,counterbore_d:5,counterbore_depth:2)";

#[test]
fn indexed_common_floor_selects_every_center() {
    for version in [2, 3] {
        let stock = "sketch p on xy { a=rect(32,24) } stock=extrude(p,8)";
        for selection in [
            "holes[0].counterbore_floor",
            "holes[2].counterbore_floor",
            "holes.counterbore_floor",
        ] {
            let body = format!("{stock} {HOLES} frame seats=axis(holes,at:{selection})");
            let model = build(version, &body).unwrap();
            let frames = &model.frame_sets["seats"];
            assert_eq!(frames.len(), 3);
            for (frame, center) in frames.iter().zip([-9., 0., 9.]) {
                assert_eq!(frame.origin, [center, 0., 6.]);
                assert_eq!(frame.z, [0., 0., 1.]);
                assert_eq!(frame.x, [1., 0., 0.]);
            }
            common::verify_step_volume(&model, 6144. - 55.5 * std::f64::consts::PI, 1e-6);
        }
    }
}

#[test]
fn reversed_and_side_entry_plane() {
    for (stock, coord, z) in [
        (
            "sketch p on xy { a=rect(32,24) } stock=extrude(p,8,down:true)",
            [0., 0., -6.],
            [0., 0., -1.],
        ),
        (
            "sketch p on yz(-4) { a=rect(32,24) } stock=extrude(p,8)",
            [2., 0., 0.],
            [1., 0., 0.],
        ),
    ] {
        let body = format!("{stock} {HOLES} frame seats=axis(holes,at:holes[1].counterbore_floor)");
        let model = build(2, &body).unwrap();
        let frames = &model.frame_sets["seats"];
        assert_eq!(frames.len(), 3);
        assert_eq!(frames[1].origin, coord);
        assert_eq!(frames[1].z, z);
        common::verify_step_volume(&model, 6144. - 55.5 * std::f64::consts::PI, 1e-6);
    }
}

#[test]
fn invalid_or_consumed_floor() {
    let stock = "sketch p on xy { a=rect(32,24) } stock=extrude(p,8)";
    for selection in [
        "holes[3].counterbore_floor",
        "holes[-1].counterbore_floor",
        "holes[1.5].counterbore_floor",
        "holes[1.00000000000000001].counterbore_floor",
        "other[0].counterbore_floor",
        "holes[0].floor",
        "holes[0].counterbore_floor.near([0,0,6])",
    ] {
        assert!(
            build(
                2,
                &format!("{stock} {HOLES} frame seats=axis(holes,at:{selection})")
            )
            .is_err(),
            "{selection}"
        );
    }
    let plain = "holes=hole(stock.end,at:[[-9,0],[0,0],[9,0]],d:2)";
    assert!(
        build(
            2,
            &format!("{stock} {plain} frame seats=axis(holes,at:holes[0].counterbore_floor)")
        )
        .is_err()
    );
    let larger = "removed=hole(stock.end,at:[-9,0],d:5,depth:3)";
    assert!(
        build(
            2,
            &format!(
                "{stock} {HOLES} {larger} frame seats=axis(holes,at:holes[0].counterbore_floor)"
            )
        )
        .is_err()
    );
}

#[test]
fn explicit_support_and_asymmetric_copy_frames() {
    let body = "sketch p on xy { a=rect(32,24) } stock=extrude(p,8)
        holes=hole(place(origin:[0,0,8],z:[0,0,1],x:[0,1,0]),at:[[-9,0],[0,0],[9,0]],d:2,counterbore_d:5,counterbore_depth:2)
        frame seats=axis(holes,at:holes[2].counterbore_floor)
        frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])";
    let model = build(3, body).unwrap();
    for (frame, center) in model.frame_sets["seats"].iter().zip([-9., 0., 9.]) {
        assert_eq!(frame.origin, [0., center, 6.]);
        assert_eq!(frame.x, [0., 1., 0.]);
        assert_eq!(frame.z, [0., 0., 1.]);
    }
    common::verify_step_volume(&model, 6144. - 55.5 * std::f64::consts::PI, 1e-6);

    let dir = common::TempDir::new("counterbore-axes");
    dir.write(
        "plate.part",
        format!("partdown 3 part \"Plate\" {{ {body} }}"),
    );
    // A tiny off-center rectangular marker lies wholly in the pilot bore.
    // Each placement must retain the explicit frame's +Y direction.
    dir.write("marker.part","partdown 3 part \"Marker\" { sketch a on xy { p=rect(0.2,0.4,center:[0.5,0]) } body=extrude(a,1) frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]) }");
    let source = "partdown 3 assembly \"Seat copies\" {
        use plate=part(\"plate.part\")
        use markers=part(\"marker.part\",copies:3)
        joint fixed_base=fixed(world,plate.base,same_way:true)
        joint place_markers=fixed(plate.seats,markers.base,same_way:true)
    }";
    let path = dir.write("seats.asm", source);
    let asm = partup::compile_assembly(source, &path).unwrap();
    assert_eq!(asm.measurements.solids, 4);
    let read = springrep::step::read(asm.export_step().unwrap().as_bytes(), "seat copies").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 4);
    assert!(springrep::check::check(&read.brep).is_empty());
    assert!(
        (springrep::measure::volume(&read.brep) - (6144. - 55.5 * std::f64::consts::PI + 0.24))
            .abs()
            < 1e-6
    );
}

#[test]
fn lower_non_xy_support_preserves_face_local_basis() {
    // On an XZ stock swept down, the entry face points +Y. The lower
    // face's local U is -X, so the first local U=-9 center is X=+9.
    let stock = "sketch p on xz { a=rect(32,24) } stock=extrude(p,8,down:true)";
    let model = build(
        3,
        &format!("{stock} {HOLES} frame seats=axis(holes,at:holes.counterbore_floor)"),
    )
    .unwrap();
    for (frame, x) in model.frame_sets["seats"].iter().zip([9., 0., -9.]) {
        assert_eq!(frame.origin, [x, 6., 0.]);
        assert_eq!(frame.x, [-1., 0., 0.]);
        assert_eq!(frame.z, [0., 1., 0.]);
    }
    common::verify_step_volume(&model, 6144. - 55.5 * std::f64::consts::PI, 1e-6);
}
