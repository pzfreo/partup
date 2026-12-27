use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

const BAND: &str = "ellipse(14,10) - ellipse(10,6)";

fn model(expr: &str) -> partup::Result<Model> {
    let program = parse(&format!(
        r#"partdown 2 part "Band" {{
        sketch s on xy {{ region = {expr} }}
        plate = extrude(s,2)
    }}"#
    ))?;
    evaluate(&program, &Default::default())
}

fn verify(expr: &str, volume: f64, solids: usize) -> Model {
    let m = model(expr).unwrap();
    assert_eq!(m.measurements().solids, solids);
    assert!((m.measurements().volume - volume).abs() < 1e-7);
    let data = export_step(&m).unwrap();
    assert!(data.contains("ELLIPSE("));
    assert!(data.contains("SURFACE_OF_LINEAR_EXTRUSION("));
    let read = springrep::step::read(data.as_bytes(), "band").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), solids);
    assert!(springrep::check::check(&read.brep).is_empty());
    assert!((springrep::measure::volume(&read.brep) - volume).abs() < 1e-7);
    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(data.as_bytes()).unwrap();
        assert_eq!(part.solids.len(), solids);
        let v: f64 = (0..solids)
            .map(|i| part.solid_inertia(i).unwrap().volume)
            .sum();
        assert!((v - volume).abs() < 1e-6, "{v} vs {volume}");
    }
    m
}

#[test]
fn exact_through_opening() {
    let m = verify(BAND, 40. * PI, 1);
    for (a, b) in m.measurements().centroid.into_iter().zip([0., 0., 1.]) {
        assert!((a - b).abs() < 1e-8);
    }
    let m = verify("ellipse(14,10) - ellipse(10,6,center:[1,0])", 40. * PI, 1);
    assert!((m.measurements().centroid[0] + 15. / 20.).abs() < 1e-8);
}

#[test]
fn half_band_and_reversed_operands() {
    // First moment of a right half ellipse about y is 2 a² b / 3.
    let x = 2. * (49. * 5. - 25. * 3.) / 3. / (10. * PI);
    for expr in [
        format!("({BAND}) & rect(10,12,center:[5,0])"),
        format!("{BAND} result = rect(10,12,center:[5,0]) & region"),
    ] {
        let m = verify(&expr, 20. * PI, 1);
        assert!((m.measurements().centroid[0] - x).abs() < 1e-8);
    }
}

#[test]
fn strip_with_two_islands_or_a_hole() {
    // Integrate 2a sqrt(1-(y/b)²) from -h to h.
    let strip = |a: f64, b: f64, h: f64| {
        let t = (h / b).min(1.);
        2. * a * b * (t.asin() + t * (1. - t * t).sqrt())
    };
    for (h, count) in [(1., 2), (4., 1)] {
        let v = 2. * (strip(7., 5., h) - strip(5., 3., h));
        verify(&format!("({BAND}) & rect(16,{})", 2. * h), v, count);
    }
}

#[test]
fn reject_crossing_ellipses_and_empty_clip() {
    assert!(model("ellipse(14,10) - ellipse(8,12)").is_err());
    assert!(model(&format!("({BAND}) & rect(1,1)")).is_err());
}

#[test]
fn transverse_notches_and_holes() {
    for x in [-9, 9] {
        verify(
            &format!("rect(18,12)-ellipse(10,4,center:[{x},1])"),
            432. - 10. * PI,
            1,
        );
    }
    verify("rect(18,12)-ellipse(10,4)", 432. - 20. * PI, 1);
}

#[test]
fn rectangular_polygons() {
    for poly in ["[[0,-6],[9,-6],[9,6],[0,6]]", "[[9,6],[9,-6],[0,-6],[0,6]]"] {
        verify(&format!("polygon({poly}) & ellipse(12,8)"), 24. * PI, 1);
    }
    assert!(model("ellipse(12,8) & polygon([[0,-6],[9,-6],[9,6],[1,6]])").is_err());
}

#[test]
fn half_oval_union() {
    // Left half adds area πab/2 and first moment -2a²b/3.
    for (a, b) in [(3., 3.), (3., 4.), (2., 3.5)] {
        let rect = "rect(7,8,center:[3.5,0])";
        let oval = format!("ellipse({},{})", 2. * a, 2. * b);
        let area = 56. + PI * a * b / 2.;
        let moment = 196. - 2. * a * a * b / 3.;
        for expr in [format!("{rect}+{oval}"), format!("{oval}+{rect}")] {
            let m = verify(&expr, 2. * area, 1);
            assert!((m.measurements().centroid[0] - moment / area).abs() < 1e-8);
        }
    }
}
#[test]
fn union_boundaries() {
    verify("rect(4,2)+ellipse(12,10)", 60. * PI, 1);
    // A fully enclosed ellipse contributes no edges to the rectangle.
    let rectangle = model("ellipse(4,2)+rect(8,6)").unwrap();
    let data = export_step(&rectangle).unwrap();
    assert!(!data.contains("ELLIPSE("));
    assert!(!data.contains("RATIONAL_B_SPLINE_CURVE"));
    let b = springrep::step::read_part(data.as_bytes(), "rectangle").unwrap();
    assert!(springrep::check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    assert_eq!(b.face_ids().count(), 6);
    assert!((springrep::measure::volume(&b) - 96.).abs() < 1e-7);
    verify("ellipse(4,2)+rect(8,6,center:[10,0])", 96. + 4. * PI, 2);
    // Rectangular strip spans the ellipse and leaves both caps exposed.
    let h = 1.;
    let band = 2. * 5. * 3. * ((h / 3f64).asin() + h / 3. * (1. - h * h / 9.).sqrt());
    verify("rect(14,2)+ellipse(10,6)", 2. * (28. + 15. * PI - band), 1);
    // Vertical major axis (b > a) with nested elliptical hole (CW -TAU).
    verify("ellipse(6,10) - ellipse(3,5)", 2. * (15. - 3.75) * PI, 1);
    // Corner strictly inside ellipse by 0.5e-7 mm must not create a sub-LINEAR micro-segment.
    let u = 1.8 - 0.5e-7;
    verify(
        &format!("ellipse(10,6) + rect(4,{u},center:[2,{}])", u / 2.),
        2. * 15. * PI,
        1,
    );
    // Cardinal-tangent holes and exterior cardinal tangency must fail rather than invert or pinch.
    for bad in [
        "rect(11,8,center:[0.5,0]) - ellipse(10,6)",
        "(ellipse(14,10) - ellipse(10,6)) & rect(16,6)",
        "ellipse(10,6) + rect(4,4,center:[-7,0])",
    ] {
        assert!(model(bad).is_err(), "expected tangent rejection for {bad}");
    }
}
