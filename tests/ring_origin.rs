mod common;

use partup::{Model, evaluate, parse};
use std::f64::consts::PI;

fn model(version: usize, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Origin ring\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn omitted_ring_origin_in_repeat_and_drill() {
    for version in [2, 3] {
        for center in ["", "center:[0,0],"] {
            let pattern = format!("ring({center}d:8,count:4,start:90 deg,step:90 deg)");
            let repeated = model(
                version,
                &format!("sketch s on yz(-3) {{ p=repeat(circle(r:0.5),at:{pattern}) }} body=extrude(s,2)"),
            )
            .unwrap();
            // Four independent radius-0.5 cylinders, length 2; Y and Z extent ±4.5.
            common::verify_step_volume(&repeated, 2. * PI, 1e-7);
            assert_eq!(repeated.measurements().solids, 4);
            for (actual, expected) in repeated.dimensions().into_iter().zip([2., 9., 9.]) {
                common::assert_close(actual, expected, 1e-7);
            }

            let drilled = model(
                version,
                &format!("sketch s on xy {{ p=rect(14,12) }} plate=extrude(s,3) holes=hole(plate.end,at:{pattern},d:1) frame axes=axis(holes,at:plate.end)"),
            )
            .unwrap();
            // A 14×12×3 cuboid minus four radius-0.5 through bores.
            common::verify_step_volume(&drilled, 504. - 3. * PI, 1e-7);
            assert_eq!(drilled.measurements().solids, 1);
            for [x, y] in [[0., 4.], [-4., 0.], [0., -4.], [4., 0.]] {
                assert!(
                    drilled.frame_sets["axes"]
                        .iter()
                        .any(|f| { (f.origin[0] - x).hypot(f.origin[1] - y) < 1e-9 })
                );
            }
        }
    }
}

#[test]
fn omitted_ring_center_retains_required_arguments_and_option_validation() {
    for version in [2, 3] {
        for pattern in [
            "ring(d:8)",
            "ring(d:8,count:0)",
            "ring(d:8,count:3,start:30,start:60)",
            "ring(d:8,count:3,extra:2)",
            "ring(center:[0,0],d:8,count:3,center:[1,1])",
        ] {
            assert!(
                model(version, &format!("sketch s on xy {{ p=repeat(circle(r:0.5),at:{pattern}) }} body=extrude(s,2)")).is_err(),
                "{pattern}"
            );
        }
    }
}
