use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};

fn build(text: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(text)?, &Default::default())
}

const SOURCE: &str = r#"partdown 2 part "Gauge" {
    sketch s on xz { p=polygon([[0,0],[12,0],[0,12]]) }
    base=extrude(s,2)
    sketch marks on base.front {
        mask=rect(2,14,center:[4,6])
        tick=mask & outline()
    }
    ink=extrude(marks,0.5)
}"#;

#[test]
fn clip_to_support() {
    let input = "polygon([[0,0],[12,0],[0,12]])";
    let pi = std::f64::consts::PI;
    // Integrate 12-x from x=3 to x=5. Rounding the corners
    // by 0.5 leaves that band clear of all three tangency points.
    let area = 72.;
    let rounded = area - 0.25 * (1. + 2. * (1. + 2f64.sqrt()) - pi);
    for (src, expected) in [
        (SOURCE.to_owned(), area * 2. + 16. * 0.5),
        (
            SOURCE.replace(input, "polygon([[0,0],[12,0],[0,12]],corner:0.5)"),
            rounded * 2. + 16. * 0.5,
        ),
        (
            SOURCE
                .replace(input, "rect(8,10)")
                .replace("xz", "xy")
                .replace("base.front", "base.top"),
            80. * 2. + 6. * 0.5,
        ),
        (
            SOURCE
                .replace(input, "circle(r:4)")
                .replace("rect(2,14,center:[4,6])", "rect(6,12,center:[3,0])"),
            16. * pi * 2. + 8. * pi * 0.5,
        ),
    ] {
        let m = build(&src).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "mark").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(check::check(&b).is_empty());
        assert!(
            (measure::volume(&b) - expected).abs() < 1e-7,
            "{} vs {expected}",
            measure::volume(&b)
        );
    }
}
#[test]
fn ambiguous_outline_is_not_guessed() {
    for src in [
        SOURCE.replace("base.front", "xz"),
        SOURCE.replace("polygon([[0,0],[12,0],[0,12]])", "rect(20,20)-circle(r:1)"),
        SOURCE
            .replace(
                "polygon([[0,0],[12,0],[0,12]])",
                "rect(2,2) q=rect(3,3,center:[5,0])",
            )
            .replace("base.front", "base.top"),
    ] {
        assert!(build(&src).err().unwrap().to_string().contains("outline()"));
    }
}

#[test]
fn named_cap_fragment_before_drilling() {
    let text = r#"partdown 2 part "Split deck" {
        sketch s on xy { stock=rect(24,16) }
        base=extrude(s,5)
        sketch t on base.top { groove=rect(4,20) }
        channel=cut(t,depth:2)
        holes=hole(base.top.near([-8,0,2+3]),at:[[-6,3],[-6,-3]],d:2)
    }"#;
    let m = build(text).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "slot").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(check::check(&b).is_empty());
    let expected = 24. * 16. * 5. - 4. * 16. * 2. - 10. * std::f64::consts::PI;
    assert!((measure::volume(&b) - expected).abs() < 1e-7);
    for point in ["8,0,5", "-2,0,5", "0,0,3", "-8,0,0", "-8,0,5.001"] {
        assert!(build(&text.replace("-8,0,2+3", point)).is_err(), "{point}");
    }
    assert!(build(&text.replace("[-6,-3]", "[6,-3]")).is_err());
    assert!(build(&text.replace("[[-6,3],[-6,-3]]", "[6,0]")).is_err());
}
