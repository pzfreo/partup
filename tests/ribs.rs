use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};
const BRACKET: &str = r#"partdown 2 part "Bracket" {
    sketch s on yz(-5) { p=polygon([[-2,-2],[14,-2],[14,0],[0,0],[0,14],[-2,14]]) }
    angle=extrude(s,10)
    gusset=rib([[1,6],[7,-2]],on:yz(2),thickness:2)
}"#;
fn build(src: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(src)?, &Default::default())
}
#[test]
fn clipped_segment_and_normal_ends() {
    let stock = (16. * 2. + 14. * 2.) * 10.;
    // Slope -4/3. The segment crosses the floor at 5.5. Its left
    // perpendicular hits the wall at 5.25. Sum two triangles.
    let area = (5.5 * 6. + 5.25) / 2.;
    for (s, extra) in [
        (BRACKET.to_owned(), area * 2.),
        (BRACKET.replace("[1,6],[7,-2]", "[7,-2],[1,6]"), area * 2.),
        (BRACKET.replace("[1,6],[7,-2]", "[0,6],[8,0]"), 48.),
        (BRACKET.replace("yz", "xz"), area * 2.),
        (
            BRACKET.replacen(
                "thickness:2)",
                "thickness:2) extra=rib([[0,6],[8,0]],on:yz(-2),thickness:2)",
                1,
            ),
            area * 2. + 48.,
        ),
    ] {
        let m = build(&s).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "brace").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(check::check(&b).is_empty());
        assert!((measure::volume(&b) - stock - extra).abs() < 1e-7);
        let centre = measure::mass_properties(&b).centre;
        let coordinate = if s.contains("xz") {
            -centre.y
        } else {
            centre.x
        };
        let moment = if s.contains("extra=") {
            2. * (area * 2. - 48.)
        } else {
            2. * extra
        };
        assert!((coordinate - moment / (stock + extra)).abs() < 1e-7);
    }
}
#[test]
fn missing_or_incomplete_contacts() {
    for (key, value) in [
        ("yz(2)", "yz(5)"),
        ("thickness:2", "thickness:0"),
        ("[7,-2]", "[1,6]"),
        ("[1,6]", "[0,17]"),
        ("[7,-2]", "[7,6]"),
    ] {
        assert!(build(&BRACKET.replace(key, value)).is_err(), "{value}");
    }
}
