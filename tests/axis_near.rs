mod common;
use partup::{Model, evaluate, parse};
fn model(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Near axes\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn repeated_witness_preserves_full_coplanar_pattern() {
    let stock = "sketch profile on xy { left=rect(12,10,center:[-12,0]) right=rect(12,10,center:[12,0]) } stock=extrude(profile,5)";
    let drill = "bores=hole(stock.near([-12,0,5]),at:[[-12,0],[12,0]],d:2)";
    for version in [2, 3] {
        let m = model(
            version,
            &format!("{stock} {drill} frame axes=axis(bores,at:stock.near([-12,0,5]))"),
        )
        .unwrap();
        assert_eq!(m.frame_sets["axes"].len(), 2);
        for (frame, x) in m.frame_sets["axes"].iter().zip([-12., 12.]) {
            assert_eq!(frame.origin, [x, 0., 5.]);
            assert_eq!(frame.z, [0., 0., 1.]);
            assert_eq!(frame.x, [1., 0., 0.]);
        }
        assert_eq!(m.measurements().solids, 2);
        assert!((m.measurements().volume - (1200. - 10. * std::f64::consts::PI)).abs() < 1e-6);
        let b =
            springrep::step::read(partup::export_step(&m).unwrap().as_bytes(), "coplanar").unwrap();
        assert!(b.rejected.is_empty());
        assert_eq!(b.brep.solid_ids().count(), 2);
        assert!(springrep::check::check(&b.brep).is_empty());
    }
}

#[test]
fn entrance_and_counterbore_are_distinct() {
    let stock = "sketch profile on xy { outline=rect(32,24) } stock=extrude(profile,8)";
    let drill = "bores=hole(stock.near([-9,0,8]),at:[[-9,0],[0,0],[9,0]],d:2,counterbore_d:5,counterbore_depth:2)";
    let m=model(3,&format!("{stock} {drill} frame entry=axis(bores,at:stock.near([-9,0,8])) frame floor=axis(bores,at:bores[0].counterbore_floor)")).unwrap();
    for (i, x) in [-9., 0., 9.].into_iter().enumerate() {
        assert_eq!(m.frame_sets["entry"][i].origin, [x, 0., 8.]);
        assert_eq!(m.frame_sets["floor"][i].origin, [x, 0., 6.]);
    }
    common::verify_step_volume(&m, 6144. - 55.5 * std::f64::consts::PI, 1e-6);
}

#[test]
fn historical_witness_and_surviving_support_are_required() {
    let stock = "sketch profile on xy { outline=rect(32,24) } stock=extrude(profile,8)";
    let drill = "bores=hole(stock.near([-9,0,8]),at:[[-9,0],[9,0]],d:2)";
    for support in [
        "stock.near([0,0,8])",
        "stock.near([-9,0,0])",
        "missing.near([-9,0,8])",
        "stock.near([-9,0])",
    ] {
        assert!(
            model(
                3,
                &format!("{stock} {drill} frame entry=axis(bores,at:{support})")
            )
            .is_err(),
            "{support}"
        );
    }
    let later = "cut_top=cut(above:xy(7))";
    assert!(
        model(
            3,
            &format!("{stock} {drill} {later} frame entry=axis(bores,at:stock.near([-9,0,8]))")
        )
        .is_err()
    );
}

#[test]
fn lower_xz_witness_keeps_face_basis() {
    let stock = "sketch profile on xz { outline=rect(30,18) } stock=extrude(profile,7,down:true)";
    let drill = "bores=hole(stock.near([8,7,0]),at:[[-8,0],[8,0]],d:2)";
    let m = model(
        2,
        &format!("{stock} {drill} frame entry=axis(bores,at:stock.near([8,7,0]))"),
    )
    .unwrap();
    for (frame, x) in m.frame_sets["entry"].iter().zip([8., -8.]) {
        assert_eq!(frame.origin, [x, 7., 0.]);
        assert_eq!(frame.x, [-1., 0., 0.]);
        assert_eq!(frame.z, [0., 1., 0.]);
    }
    common::verify_step_volume(&m, 3780. - 14. * std::f64::consts::PI, 1e-6);
}

#[test]
fn historical_entry_axes_place_asymmetric_copies() {
    let dir = common::TempDir::new("historical-axes");
    dir.write("plate.part","partdown 3 part \"Plate\" {
        sketch p on xz { left=rect(12,10,center:[-12,0]) right=rect(12,10,center:[12,0]) } stock=extrude(p,5,down:true)
        bores=hole(stock.near([12,5,0]),at:[[-12,0],[12,0]],d:2)
        frame seats=axis(bores,at:stock.near([12,5,0]))
        frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
    }");
    dir.write("marker.part","partdown 3 part \"Marker\" { sketch a on xy { p=rect(0.2,0.4,center:[0.5,0]) } body=extrude(a,1) frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]) }");
    let source = "partdown 3 assembly \"Historical copies\" {
        use plate=part(\"plate.part\")
        use markers=part(\"marker.part\",copies:2)
        joint fixed_base=fixed(world,plate.base,same_way:true)
        joint markers_seated=fixed(plate.seats,markers.base,same_way:true)
    }";
    let path = dir.write("axes.asm", source);
    let assembly = partup::compile_assembly(source, &path).unwrap();
    assert_eq!(assembly.measurements.solids, 4);
    let b = springrep::step::read(
        assembly.export_step().unwrap().as_bytes(),
        "historical axes",
    )
    .unwrap();
    assert!(b.rejected.is_empty());
    assert_eq!(b.brep.solid_ids().count(), 4);
    assert!(springrep::check::check(&b.brep).is_empty());
    assert!(
        (springrep::measure::volume(&b.brep) - (1200. - 10. * std::f64::consts::PI + 0.16)).abs()
            < 1e-6
    );
}

#[test]
fn repeat_qualified_historical_witness() {
    let stock = "sketch p on xy { outline=rect(30,20) } stock=extrude(p,7)";
    let drill = "bores=hole(stock.top.near([-8,0,7]),at:[[-8,0],[8,0]],d:2)";
    let m = model(
        3,
        &format!("{stock} {drill} frame entry=axis(bores,at:stock.top.near([-8,0,7]))"),
    )
    .unwrap();
    for (frame, x) in m.frame_sets["entry"].iter().zip([-8., 8.]) {
        assert_eq!(frame.origin, [x, 0., 7.]);
        assert_eq!(frame.z, [0., 0., 1.]);
    }
    common::verify_step_volume(&m, 4200. - 14. * std::f64::consts::PI, 1e-6);
    assert!(
        model(
            3,
            &format!("{stock} {drill} frame entry=axis(bores,at:stock.bottom.near([-8,0,7]))")
        )
        .is_err()
    );
}

#[test]
fn optimized_plain_single_hole_does_not_ignore_witness() {
    let stock = "sketch p on xy { outline=rect(26,18) } stock=extrude(p,4)";
    let drill = "bore=hole(stock.top,at:[3,-2],d:2)";
    for version in [2, 3] {
        let valid = model(
            version,
            &format!("{stock} {drill} frame entry=axis(bore,at:stock.top)"),
        )
        .unwrap();
        assert_eq!(valid.frames["entry"].origin, [3., -2., 4.]);
        common::verify_step_volume(&valid, 1872. - 4. * std::f64::consts::PI, 1e-6);
        for witness in ["[3,-2,4]", "[29,17,13]", "[unknown,0,0]"] {
            let invalid =
                format!("{stock} {drill} frame entry=axis(bore,at:stock.top.near({witness}))");
            assert!(model(version, &invalid).is_err(), "{invalid}");
        }
    }
}

#[test]
fn cap_role_identity_is_historical_not_the_normalized_role() {
    let stock = "sketch p on xy { outline=rect(28,16) } stock=extrude(p,6,down:true)";
    for (role, opposite, z, normal) in [
        ("end", "start", -6., [0., 0., -1.]),
        ("start", "end", 0., [0., 0., 1.]),
    ] {
        let drill = format!("bores=hole(stock.{role}.near([0,0,{z}]),at:[[4,2],[-7,-1]],d:2)");
        let valid = model(
            2,
            &format!("{stock} {drill} frame entry=axis(bores,at:stock.{role}.near([0,0,{z}]))"),
        )
        .unwrap();
        for frame in &valid.frame_sets["entry"] {
            assert_eq!(frame.origin[2], z);
            assert_eq!(frame.z, normal);
        }
        common::verify_step_volume(&valid, 2688. - 12. * std::f64::consts::PI, 1e-6);
        assert!(
            model(
                2,
                &format!(
                    "{stock} {drill} frame entry=axis(bores,at:stock.{opposite}.near([0,0,{z}]))"
                )
            )
            .is_err()
        );
    }
}

#[test]
fn original_blind_floor_role_remains_distinct() {
    let stock = "sketch p on xy { outline=rect(30,22) } stock=extrude(p,9) sketch q on stock.top { recess=rect(12,10) } pocket=cut(q,depth:2)";
    let drill = "bores=hole(pocket.floor.near([0,0,7]),at:[[-3,0],[3,0]],d:2)";
    let valid = model(
        3,
        &format!("{stock} {drill} frame entry=axis(bores,at:pocket.floor.near([0,0,7]))"),
    )
    .unwrap();
    for (frame, x) in valid.frame_sets["entry"].iter().zip([-3., 3.]) {
        assert_eq!(frame.origin, [x, 0., 7.]);
        assert_eq!(frame.z, [0., 0., 1.]);
    }
    common::verify_step_volume(&valid, 5940. - 240. - 14. * std::f64::consts::PI, 1e-6);
    for role in ["start", "end"] {
        assert!(
            model(
                3,
                &format!("{stock} {drill} frame entry=axis(bores,at:pocket.{role}.near([0,0,7]))")
            )
            .is_err()
        );
    }
}
