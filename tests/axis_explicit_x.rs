mod common;
use partup::{Model, evaluate, parse};

const STOCK: &str = "sketch p on xy { r=rect(30,24) } stock=extrude(p,7)";
const HOLES: &str = "upper=hole(stock.top,at:[[6,2],[-8,-3]],d:2,depth:2) lower=hole(stock.bottom,at:[[-5,3],[8,-4]],d:2,depth:2)";
fn model(version: u8, extra: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Axis basis\" {{ {STOCK} {HOLES} {extra} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn orthogonal_x_overrides_keep_origins_normals_and_order() {
    for version in [2, 3] {
        let m=model(version,"frame top_default=axis(upper,at:stock.top) frame bottom_default=axis(lower,at:stock.bottom) frame top_seats=axis(upper,at:stock.top,x:[0,2,0]) frame bottom_seats=axis(lower,at:stock.bottom,x:[0,2,0]) frame reversed=axis(upper,at:stock.top,x:[0,-3,0])").unwrap();
        for (name, base, expected, z) in [
            (
                "top_seats",
                "top_default",
                [[6., 2., 7.], [-8., -3., 7.]],
                [0., 0., 1.],
            ),
            (
                "bottom_seats",
                "bottom_default",
                [[-5., -3., 0.], [8., 4., 0.]],
                [0., 0., -1.],
            ),
        ] {
            let frames = &m.frame_sets[name];
            let old = &m.frame_sets[base];
            assert_eq!(frames.len(), 2);
            for (i, f) in frames.iter().enumerate() {
                assert_eq!(f.origin, expected[i]);
                assert_eq!(f.origin, old[i].origin);
                assert_eq!(f.z, z);
                assert_eq!(f.z, old[i].z);
                assert_eq!(f.x, [0., 1., 0.]);
                assert_eq!(old[i].x, [1., 0., 0.]);
            }
        }
        assert!(
            m.frame_sets["reversed"]
                .iter()
                .all(|f| f.x == [0., -1., 0.])
        );
        // 30×24×7 stock less four radius-one blind holes, each depth two.
        common::verify_step_volume(&m, 5040. - 8. * std::f64::consts::PI, 1e-7);
        assert_eq!(m.measurements().bbox_min, [-15., -12., 0.]);
        assert_eq!(m.measurements().bbox_max, [15., 12., 7.]);
    }
}

#[test]
fn malformed_and_nonorthogonal_directions_are_located() {
    for version in [2, 3] {
        for option in [
            "x:[0,0,0]",
            "x:[0,0,1]",
            "x:[0,0,-1]",
            "x:[1,0,0.1]",
            "x:[1 mm,0,0]",
            "x:[1,0]",
            "x:[1,0,0,0]",
            "x:[1,0,missing]",
            "x:[1,0,0],x:[0,1,0]",
            "y:[0,1,0]",
        ] {
            let extra = format!("frame seats=axis(upper,at:stock.top,{option})");
            let e = model(version, &extra).unwrap_err();
            assert!(e.byte_offset().is_some(), "{option}: {e}");
        }
    }
}

#[test]
fn explicit_x_preserves_asymmetric_child_axes_on_opposite_caps() {
    let dir = common::TempDir::new("axis-explicit-x-markers");
    dir.write("stock.part",format!("partdown 3 part \"Stock\" {{ {STOCK} {HOLES} frame upper_seats=axis(upper,at:stock.top,x:[0,2,0]) frame lower_seats=axis(lower,at:stock.bottom,x:[0,2,0]) }}"));
    dir.write("marker.part", r#"partdown 3 part "Marker" { sketch p on xy(1) { r=rect(0.2,0.4,center:[0.3,0.5]) } stock=extrude(p,1) frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]) }"#);
    let src = r#"partdown 3 assembly "Mounts" { use stock=part("stock.part") use high=part("marker.part",copies:2) use low=part("marker.part",copies:2) joint upper_mount=fixed(stock.upper_seats,high.base,same_way:true) joint lower_mount=fixed(stock.lower_seats,low.base,same_way:true) }"#;
    let path = dir.write("markers.asm", src);
    let assembly = partup::compile_assembly(src, &path).unwrap();
    assert_eq!(assembly.measurements.solids, 5);
    for (name, expected, z) in [
        ("high", [[6., 2., 7.], [-8., -3., 7.]], [0., 0., 1.]),
        ("low", [[-5., -3., 0.], [8., 4., 0.]], [0., 0., -1.]),
    ] {
        for (i, origin) in expected.into_iter().enumerate() {
            let f = &assembly.frames[&format!("{name}[{i}].base")];
            assert_eq!(f.origin, origin);
            assert_eq!(f.x, [0., 1., 0.]);
            assert_eq!(f.z, z);
        }
    }
    // Four separate markers each 0.2×0.4×1 outside the stock.
    common::verify_step_text_volume(
        &assembly.export_step().unwrap(),
        5040. - 8. * std::f64::consts::PI + 0.32,
        1e-7,
    );
    assert_eq!(assembly.measurements.bbox_min, [-15., -12., -2.]);
    assert_eq!(assembly.measurements.bbox_max, [15., 12., 9.]);
}

#[test]
fn explicit_axis_basis_keeps_existing_counterbore_witness_and_placed_supports() {
    for version in [2, 3] {
        for (drill, support) in [
            (
                "bores=hole(stock.near([-9,0,8]),at:[[-9,0],[9,0]],d:2,counterbore_d:5,counterbore_depth:2)",
                "stock.near([-9,0,8])",
            ),
            (
                "bores=hole(stock.top,at:[[-9,0],[9,0]],d:2,counterbore_d:5,counterbore_depth:2)",
                "bores[0].counterbore_floor",
            ),
            (
                "bores=hole(place(origin:[0,0,8],z:[0,0,1],x:[0,1,0]),at:[[-9,0],[9,0]],d:2)",
                "stock.top",
            ),
            (
                "bores=hole(stock.top,at:[[-9,0],[9,0]],d:2,countersink_d:5)",
                "stock.top",
            ),
        ] {
            let source = format!(
                "partdown {version} part \"Alternative supports\" {{ sketch p on xy {{ r=rect(32,24) }} stock=extrude(p,8) {drill} frame old=axis(bores,at:{support}) frame new=axis(bores,at:{support},x:[0,-2,0]) }}"
            );
            let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
            assert_eq!(model.frame_sets["new"].len(), 2);
            for (new, old) in model.frame_sets["new"].iter().zip(&model.frame_sets["old"]) {
                assert_eq!(new.origin, old.origin);
                assert_eq!(new.z, old.z);
                assert_eq!(new.x, [0., -1., 0.]);
            }
        }
        let source = format!(
            "partdown {version} part \"Side entry\" {{ sketch p on yz(-3) {{ r=rect(24,14) }} stock=extrude(p,7) bores=hole(stock.end,at:[[-5,2],[6,-2]],d:2,depth:2) frame seats=axis(bores,at:stock.end,x:[0,0,3]) }}"
        );
        let m = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        for (f, origin) in m.frame_sets["seats"]
            .iter()
            .zip([[4., -5., 2.], [4., 6., -2.]])
        {
            assert_eq!(f.origin, origin);
            assert_eq!(f.x, [0., 0., 1.]);
            assert_eq!(f.z, [1., 0., 0.]);
        }
        common::verify_step_volume(&m, 2352. - 4. * std::f64::consts::PI, 1e-7);
        // The selector option remains restricted to individual axis declarations.
        assert!(
            model(
                version,
                "frame seats=axis(upper+lower,at:stock.top,x:[0,1,0])"
            )
            .is_err()
        );
    }
}
