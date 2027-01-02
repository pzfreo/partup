mod common;
use partup::{Model, evaluate, parse};
const STOCK: &str = "sketch p on xy { r=rect(28,18) } stock=extrude(p,6)";
const DRILLS: &str = "inner=hole(stock.bottom,at:grid(center:[0,0],count:[2,2],step:[10,6]),d:2,depth:3) outer=hole(stock.bottom,at:[[-10,0],[10,0]],d:2,depth:3)";
fn build(version: u8, extra: &str) -> partup::Result<Model> {
    let source =
        format!("partdown {version} part \"Combined seats\" {{ {STOCK} {DRILLS} {extra} }}");
    evaluate(&parse(&source)?, &Default::default())
}
#[test]
fn ordered_combined_patterns_match_individual_arrays() {
    for version in [2, 3] {
        let m=build(version,"frame inner_set=axis(inner,at:stock.bottom) frame outer_set=axis(outer,at:stock.bottom) frame seats=axis(inner+outer,at:stock.bottom) frame reversed=axis(outer+inner,at:stock.bottom)").unwrap();
        let inner = &m.frame_sets["inner_set"];
        let outer = &m.frame_sets["outer_set"];
        let combined = &m.frame_sets["seats"];
        assert_eq!(
            combined,
            &inner.iter().chain(outer).cloned().collect::<Vec<_>>()
        );
        assert_eq!(
            m.frame_sets["reversed"],
            outer.iter().chain(inner).cloned().collect::<Vec<_>>()
        );
        // Grid is X-major in the local bottom frame, whose local Y reverses.
        for (frame, xy) in combined.iter().zip([
            [-5., 3.],
            [-5., -3.],
            [5., 3.],
            [5., -3.],
            [-10., 0.],
            [10., 0.],
        ]) {
            assert_eq!(frame.origin, [xy[0], xy[1], 0.]);
            assert_eq!(frame.z, [0., 0., -1.]);
            assert_eq!(frame.x, [1., 0., 0.]);
        }
        let metrics = m.measurements();
        assert_eq!(metrics.solids, 1);
        assert_eq!(metrics.bbox_min, [-14., -9., 0.]);
        assert_eq!(metrics.bbox_max, [14., 9., 6.]);
        // Stock 28 × 18 × 6 minus six radius-one, depth-three blind holes.
        common::verify_step_volume(&m, 3024. - 18. * std::f64::consts::PI, 1e-7);
    }
}
#[test]
fn rejects_missing_duplicate_and_mismatched_patterns() {
    for version in [2, 3] {
        for extra in [
            "frame seats=axis(inner+missing,at:stock.bottom)",
            "frame seats=axis(inner+inner,at:stock.bottom)",
            "frame seats=axis(inner+stock,at:stock.bottom)",
            "frame seats=axis(inner+outer,at:stock.top)",
            "frame seats=axis(inner+outer,at:inner.floor)",
            "frame seats=axis(inner+outer,at:stock.bottom.near([0,0,0]))",
            "frame seats=axis(inner+,at:stock.bottom)",
            "other=hole(stock.top,at:[0,0],d:2,depth:2) frame seats=axis(inner+other,at:stock.bottom)",
        ] {
            let e = build(version, extra).unwrap_err();
            assert!(e.byte_offset().is_some(), "{extra}: {e}");
        }
    }
}
#[test]
fn assembly_copies_use_all_combined_frames() {
    let dir = common::TempDir::new("combined-axis-copies");
    dir.write("stock.part",format!("partdown 3 part \"Stock\" {{ {STOCK} {DRILLS} frame seats=axis(inner+outer,at:stock.bottom) }}"));
    dir.write("marker.part",r#"partdown 3 part "Marker" { sketch p on xy { r=rect(0.2,0.4,center:[0.4,0]) } stock=extrude(p,1) frame base=place(origin:[0,0,0],z:[0,0,-1],x:[1,0,0]) }"#);
    let source = r#"partdown 3 assembly "Seat copies" { use stock=part("stock.part") use marker=part("marker.part",copies:6) joint mount=fixed(stock.seats,marker.base,same_way:true) }"#;
    let path = dir.write("markers.asm", source);
    let asm = partup::compile_assembly(source, &path).unwrap();
    assert_eq!(asm.measurements.solids, 7);
    for (i, [x, y]) in [
        [-5., 3.],
        [-5., -3.],
        [5., 3.],
        [5., -3.],
        [-10., 0.],
        [10., 0.],
    ]
    .into_iter()
    .enumerate()
    {
        let f = &asm.frames[&format!("marker[{i}].base")];
        assert_eq!(f.origin, [x, y, 0.]);
        assert_eq!(f.z, [0., 0., -1.]);
    }
    common::verify_step_text_volume(
        &asm.export_step().unwrap(),
        3024. - 18. * std::f64::consts::PI + 0.48,
        1e-7,
    );
}

#[test]
fn three_patterns_on_shifted_non_xy_end_cap() {
    for version in [2, 3] {
        let source=format!("partdown {version} part \"Side seats\" {{
            sketch p on yz(-3) {{ r=rect(24,14) }} stock=extrude(p,7)
            a=hole(stock.end,at:[[-8,-3],[-8,3]],d:2,depth:2)
            b=hole(stock.end,at:[[0,-3],[0,3]],d:2,depth:2)
            c=hole(stock.end,at:[[8,-3],[8,3]],d:2,depth:2)
            frame a_set=axis(a,at:stock.end) frame b_set=axis(b,at:stock.end) frame c_set=axis(c,at:stock.end)
            frame seats=axis(c+a+b,at:stock.end)
        }}");
        let m = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let combined = &m.frame_sets["seats"];
        assert_eq!(
            combined,
            &["c_set", "a_set", "b_set"]
                .iter()
                .flat_map(|k| m.frame_sets[*k].iter().cloned())
                .collect::<Vec<_>>()
        );
        for (frame, [y, z]) in combined.iter().zip([
            [8., -3.],
            [8., 3.],
            [-8., -3.],
            [-8., 3.],
            [0., -3.],
            [0., 3.],
        ]) {
            assert_eq!(frame.origin, [4., y, z]);
            assert_eq!(frame.z, [1., 0., 0.]);
            assert_eq!(frame.x, [0., 1., 0.]);
        }
        // 24×14×7 less six radius-one, depth-two bores.
        common::verify_step_volume(&m, 2352. - 12. * std::f64::consts::PI, 1e-7);
    }
}
