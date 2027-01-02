mod common;
use partup::{Model, evaluate, parse};

const STOCK: &str = "sketch s on xy { a=rect(2,3) } stock=extrude(s,2)";
const SEED: &str = "place(origin:[6,-3,4],z:[0,1,0],x:[1,0,0])";
fn model(version: u8, options: &str) -> partup::Result<Model> {
    let source = format!(
        "partdown {version} part \"Frame array\" {{ {STOCK} frame stations=spin({SEED},{options}) }}"
    );
    evaluate(&parse(&source)?, &Default::default())
}
fn vec_close(actual: [f64; 3], expected: [f64; 3]) {
    for (a, b) in actual.into_iter().zip(expected) {
        common::assert_close(a, b, 1e-9);
    }
}
#[test]
fn explicit_steps_preserve_seed_and_order() {
    for version in [2, 3] {
        for options in ["count:3,step:90 deg,about:z", "count:3,about:z,step:90 deg"] {
            let m = model(version, options).unwrap();
            let frames = &m.frame_sets["stations"];
            assert_eq!(frames.len(), 3);
            for (frame, (origin, x, z)) in frames.iter().zip([
                ([6., -3., 4.], [1., 0., 0.], [0., 1., 0.]),
                ([3., 6., 4.], [0., 1., 0.], [-1., 0., 0.]),
                ([-6., 3., 4.], [-1., 0., 0.], [0., -1., 0.]),
            ]) {
                vec_close(frame.origin, origin);
                vec_close(frame.x, x);
                vec_close(frame.z, z);
            }
            // 2 × 3 × 2 stock, frames have no material.
            common::verify_step_volume(&m, 12., 1e-8);
        }
        let m = model(version, "count:2,about:x,step:-90 deg").unwrap();
        let f = &m.frame_sets["stations"][1];
        vec_close(f.origin, [6., 4., 3.]);
        vec_close(f.x, [1., 0., 0.]);
        vec_close(f.z, [0., 0., -1.]);
        let default = model(version, "count:3,about:z").unwrap();
        let f = &default.frame_sets["stations"][1];
        let (s, c) = (std::f64::consts::TAU / 3.).sin_cos();
        vec_close(f.origin, [6. * c + 3. * s, 6. * s - 3. * c, 4.]);
        let fractional = model(version, "count:3,step:35 deg,about:z").unwrap();
        let f = &fractional.frame_sets["stations"][2];
        let (s, c) = 70_f64.to_radians().sin_cos();
        vec_close(f.origin, [6. * c + 3. * s, 6. * s - 3. * c, 4.]);
    }
}
#[test]
fn invalid_options_are_located() {
    for version in [2, 3] {
        for options in [
            "count:2,step:4 mm,about:z",
            "count:2,step:20 deg,step:30 deg,about:z",
            "count:2,about:z,about:x",
            "count:2,step:90 deg",
            "count:2,about:q,step:20 deg",
            "count:0,step:90 deg,about:z",
            "count:1.5,step:90 deg,about:z",
        ] {
            let e = model(version, options).unwrap_err();
            assert!(e.byte_offset().is_some(), "{options}: {e}");
        }
    }
}
#[test]
fn asymmetric_marker_copies_follow_ordered_frames() {
    let dir = common::TempDir::new("frame-spin-step");
    dir.write("stock.part",format!("partdown 3 part \"Stock\" {{ {STOCK} frame stations=spin({SEED},count:3,step:90 deg,about:z) }}"));
    dir.write("marker.part",r#"partdown 3 part "Marker" { sketch s on xy { p=rect(0.5,1,center:[1,0]) } stock=extrude(s,0.5) frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]) }"#);
    let source = r#"partdown 3 assembly "Markers" { use stock=part("stock.part") use marker=part("marker.part",copies:3) joint mount=fixed(stock.stations,marker.base,same_way:true) }"#;
    let path = dir.write("markers.asm", source);
    let asm = partup::compile_assembly(source, &path).unwrap();
    assert_eq!(asm.measurements.solids, 4);
    // Three 0.5 × 1 × 0.5 markers are disjoint from stock and each other.
    common::verify_step_text_volume(&asm.export_step().unwrap(), 12.75, 1e-8);
    for (i, origin) in [[6., -3., 4.], [3., 6., 4.], [-6., 3., 4.]]
        .into_iter()
        .enumerate()
    {
        vec_close(asm.frames[&format!("marker[{i}].base")].origin, origin);
    }
}
