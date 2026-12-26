use partup::{Model, evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR};
fn label(value: &str, face: &str, action: &str) -> partup::Result<Model> {
    let src = format!(
        r#"partdown 2 part "Mark" {{
 param cap:length = 7.465
 sketch plan on xy {{p=rect(36,20)}}
 slab=extrude(plan,4)
 sketch ink on xy(4) {{letter=text("{value}",height:cap,font:{face},at:[1,-3],align:center)}}
 mark={action}
 }}"#
    );
    evaluate(&parse(&src)?, &Default::default())
}
#[test]
fn triangular_counter() {
    // Bold A. Subtract the open trapezoid under the bar and the
    // triangular counter from the outer trapezoid in design units.
    let area =
        ((1565. + 459.) * 1493. - (791. + 602.) * 272. - 409. * 594.) / 2. * 0.005_f64.powi(2);
    for (edit, dz) in [("extrude(ink,1.5)", 1.5), ("cut(ink,depth:1)", -1.)] {
        let m = label("A", "bold", edit).unwrap();
        assert_eq!(
            m.metadata.lettering["ink.letter"],
            ("bold".into(), "A".into())
        );
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "mark").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(check::check(&b).is_empty());
        assert!((measure::volume(&b) - (36. * 20. * 4. + area * dz)).abs() < 1e-7);
        for (y, z) in [(0.6, 4.), (-1., 4. + dz)] {
            assert!(measure::face_at(&b, Vec3::new(1., y, z)).unwrap().1 < LINEAR);
        }
    }
}
#[test]
fn distinct_faces_and_spacing() {
    let raised = |s, f| label(s, f, "extrude(ink,1)").map(|m| m.measurements().volume - 2880.);
    let single = raised("I", "serif").unwrap();
    assert!((raised("I I", "serif").unwrap() - 2. * single).abs() < 1e-7);
    assert!((raised("I", "bold").unwrap() - single).abs() > 1e-3);
    assert!(
        raised("I", "missing")
            .unwrap_err()
            .to_string()
            .contains("unavailable text font")
    );
    for s in [" ", "é"] {
        assert!(raised(s, "bold").is_err());
    }
}
