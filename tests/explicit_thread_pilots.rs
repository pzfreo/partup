mod common;
use partup::{compile, parse};
use std::f64::consts::PI;

fn model(
    version: u8,
    plane: &str,
    option: &str,
    depth: Option<f64>,
) -> partup::Result<partup::Compiled> {
    let depth = depth.map(|d| format!(",depth:{d}")).unwrap_or_default();
    let text = format!(
        "partdown {version} part \"Thread pilots\" {{ sketch s on {plane} {{ p=rect(26,24) }} stock=extrude(s,9) tapped=hole(stock.end,at:[0,0],{option}{depth}) }}"
    );
    compile(&parse(&text)?, &Default::default())
}

#[test]
fn explicit_metric_and_fractional_imperial_pilots_have_exact_diameter() {
    for version in [2, 3] {
        for (designation, d) in [
            ("M14x1.5", 12.5),
            ("M11x1.25", 9.75),
            ("3/4-16", 17.4625),
            ("1/4-20", 5.08),
            ("M8", 6.8),
            ("M1.6", 1.25),
            ("3/4-16 UNC", 17.4625),
            ("5/16-18", (5.0 / 16.0 - 1.0 / 18.0) * 25.4),
        ] {
            let threaded =
                model(version, "xy", &format!("thread:\"{designation}\""), None).unwrap();
            let direct = model(version, "xy", &format!("d:{d}"), None).unwrap();
            let expected = 26. * 24. * 9. - 9. * PI * (d / 2_f64).powi(2);
            assert!((threaded.model().measurements().volume - expected).abs() < 1e-7);
            assert!(
                (threaded.model().measurements().volume - direct.model().measurements().volume)
                    .abs()
                    < 1e-7
            );
            assert_eq!(threaded.model().measurements().dimensions, [26., 24., 9.]);
            assert_eq!(
                threaded
                    .model()
                    .metadata
                    .threads
                    .get("tapped")
                    .map(String::as_str),
                Some(designation)
            );
            let brep = common::verify_step_volume(threaded.model(), expected, 1e-6);
            assert_eq!(brep.solid_ids().count(), 1);
        }
    }
}

#[test]
fn blind_non_xy_pilot_preserves_depth_and_metadata() {
    let tapped = model(3, "yz", "thread:\"M12x1.5\"", Some(4.)).unwrap();
    let expected = 26. * 24. * 9. - 4. * PI * 5.25_f64.powi(2);
    let brep = common::verify_step_volume(tapped.model(), expected, 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
    assert_eq!(
        tapped
            .model()
            .metadata
            .threads
            .get("tapped")
            .map(String::as_str),
        Some("M12x1.5")
    );
}

#[test]
fn malformed_and_nonpositive_designations_are_diagnosed() {
    for d in [
        "M10x0",
        "M10x10",
        "M10x11",
        "M10x",
        "M10x-1",
        "M10x1x2",
        "M10x1e0",
        "M10X1",
        "3/0-16",
        "0/4-20",
        "3/4-0",
        "3/4--16",
        "3/4-16-2",
        "NaN",
    ] {
        let error = model(3, "xy", &format!("thread:\"{d}\""), None).expect_err(d);
        assert!(error.location().byte.is_some(), "{d}: {error}");
    }
}

#[test]
fn equal_nominal_and_pitch_is_rejected_even_with_fraction_roundoff() {
    // 1/93 inch nominal and 93 TPI have exactly equal nominal diameter
    // and pitch. Floating division with different operation order must
    // not turn the zero pilot into a positive sub-ULP diameter.
    let source = "partdown 3 part \"Zero pilot\" { sketch s on xy { p=rect(12,12) } stock=extrude(s,3) tapped=hole(stock.top,at:[0,0],thread:\"1/93-93\") }";
    let err = parse(source).unwrap_err();
    assert!(err.message().contains("unknown thread designation"));
}
