mod common;
use partup::{Model, evaluate, parse};

fn model(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Moved profile\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn positional_vector_matches_named_translation() {
    for version in [2, 3] {
        for plane in ["xy(3)", "yz(-3)"] {
            let input = format!(
                "sketch p on {plane} {{ r=move(rect(6 mm,4 mm), [-9 mm, 5 mm]) }} stock=extrude(p,2 mm)"
            );
            let translated = model(version, &input).unwrap();
            let named = model(version, &input.replace(", [-9 mm", ", by: [-9 mm")).unwrap();
            assert_eq!(
                partup::export_step(&translated).unwrap(),
                partup::export_step(&named).unwrap()
            );
            let bounds = translated.measurements();
            let (min, max) = if plane.starts_with("xy") {
                ([-12., 3., 3.], [-6., 7., 5.])
            } else {
                ([-3., -12., 3.], [-1., -6., 7.])
            };
            assert_eq!(bounds.bbox_min, min);
            assert_eq!(bounds.bbox_max, max);
            assert_eq!(bounds.solids, 1);
            // 6 × 4 rectangle extruded two units.
            common::verify_step_volume(&translated, 48., 1e-7);
        }
    }
}
#[test]
fn positional_move_of_asymmetric_cut_tools_preserves_order_and_geometry() {
    for version in [2, 3] {
        let input = "param dx:length=6 mm sketch s on xy { r=rect(30,20) } stock=extrude(s,5) sketch t on stock.top { a=move(rect(4,2),[-dx,3]) + move(circle(r:2),[dx,-4]) } pocket=cut(t,depth:2)";
        let m = model(version, input).unwrap();
        let named = model(
            version,
            &input
                .replace(",[-dx", ",by:[-dx")
                .replace(",[dx", ",by:[dx"),
        )
        .unwrap();
        assert_eq!(
            partup::export_step(&m).unwrap(),
            partup::export_step(&named).unwrap()
        );
        assert_eq!(m.measurements().bbox_min, [-15., -10., 0.]);
        assert_eq!(m.measurements().bbox_max, [15., 10., 5.]);
        // Stock 3000, minus rectangular 16 and circular 8π blind-pocket volumes.
        common::verify_step_volume(&m, 2984. - 8. * std::f64::consts::PI, 1e-7);
    }
}
#[test]
fn malformed_positional_vectors_are_located() {
    for version in [2, 3] {
        for arg in [
            "[]",
            "[1]",
            "[1,2,3]",
            "[1 mm,2 deg]",
            "[1,2],by:[3,4]",
            "[1,2],extra:3",
            "[1,missing]",
            "unknown:[1,2]",
            "[1,2,]",
            "by:[1,2,3]",
        ] {
            let input = format!("sketch p on xy {{ r=move(rect(6,4),{arg}) }} stock=extrude(p,2)");
            let err = model(version, &input).unwrap_err();
            assert!(err.byte_offset().is_some(), "{arg}: {err}");
        }
    }
}
