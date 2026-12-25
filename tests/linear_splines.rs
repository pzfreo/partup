use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step, topo::Brep};
use std::f64::consts::PI;
fn solid(body: &str) -> Result<Brep, String> {
    let p = parse(&format!("partdown 2 part \"Station\" {{ {body} }}"))?;
    let m = evaluate(&p, &Default::default())?;
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "trial").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(check::check(&b).is_empty());
    Ok(b)
}
#[test]
fn split_round() {
    for side in [
        "line([7,5.8]),spline([[7,5.83],[7,6]])",
        "spline([[7,1],[7,5.8]]),line([7,6])",
        "line([7,6])",
    ] {
        for r in [0.1, 0.8] {
            let b=solid(&format!("sketch s on xz {{p=path([2,0],line([7,0]),{side},line([2,6]))}} ring=revolve(s,axis:y) lip=fillet(edges(near:[7,0,6]),{r})")).unwrap();
            // Rotate the radial moment of the square outside the quarter circle.
            let removed = 2. * PI * ((7. - r) * r * r * (1. - PI / 4.) + r * r * r / 6.);
            assert!((measure::volume(&b) - (270. * PI - removed)).abs() < 1e-7);
        }
    }
}
#[test]
fn draft_stations() {
    for angle in [15f64, 35.] {
        let t = angle.to_radians().tan();
        let src = format!(
            "sketch a on xy {{p=path([0,0],line([12,0]),line([12,6]),spline([[10,6],[4,6],[0,6]]))}} stock=extrude(a,2,draft:{angle} deg)"
        );
        let b = solid(&src).unwrap();
        // Integrate (12-2tz)(6-2tz) over 0..2.
        assert!((measure::volume(&b) - (144. - 72. * t + 32. * t * t / 3.)).abs() < 1e-7);
        for other in ["[4,6.1]", "[11,6]", "[10,6]"] {
            assert!(solid(&src.replace("[4,6]", other)).is_err());
        }
    }
}
