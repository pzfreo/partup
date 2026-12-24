use springrep::{geom::Curve, math::Vec3};
use std::f64::consts::PI;

fn cap(e: f64, reverse: bool) -> String {
    let section = |name: &str, frame: &str, left: i32| {
        format!(
            "sketch {name} on place({frame}) {{
                outline = path([{left},0],line([{right},0]),line([{right},5]),
                    arc([{e},9],through:[{mid},{high}]),line([{left},9]))
             }}
             {name}_body = extrude({name},6)",
            right = 4. + e,
            high = 5. + 2. * std::f64::consts::SQRT_2,
            mid = 2. * std::f64::consts::SQRT_2 + e,
        )
    };
    let mut parts = [
        section("front", "origin:[0,0,0],z:[0,-1,0],x:[1,0,0]", -6),
        section("side", "origin:[-6,0,0],z:[1,0,0],x:[0,1,0]", 0),
    ];
    if reverse {
        parts.reverse();
    }
    format!("partdown 2 part \"Cap\" {{ {} }}", parts.join("\n"))
}

fn verify(e: f64, reverse: bool) {
    let program = uppart::parse(&cap(e, reverse)).unwrap();
    let model = uppart::evaluate(&program, &Default::default()).unwrap();
    // Two disjoint interiors. The shared 6 x 9 rectangle disappears twice.
    let section = 20. + 9. * e + 4. * PI;
    let perimeter = 18. + 2. * e + 2. * PI;
    let volume = 6. * (54. + 2. * section);
    let area = 2. * (54. + 2. * section) + 6. * (12. + 2. * perimeter) - 108.;
    assert_eq!(model.measurements().solids, 1);
    assert!((model.measurements().volume - volume).abs() < 1e-8);
    let step = uppart::export_step(&model).unwrap();
    assert_eq!(step.matches("CLOSED_SHELL(").count(), 1);
    let read = springrep::step::read(step.as_bytes(), "cap").unwrap();
    assert!(read.rejected.is_empty());
    let b = &read.brep;
    assert_eq!(b.solid_ids().count(), 1);
    assert!(springrep::check::check(b).is_empty());
    let (a, v) = springrep::measure::area_and_volume(b);
    assert!((v - volume).abs() < 1e-8, "{v} vs {volume}");
    assert!((a - area).abs() < 1e-8, "{a} vs {area}");

    let corner = Vec3::new(0., 0., 9.);
    let ends = [Vec3::new(e, 0., 9.), Vec3::new(0., e, 9.)];
    let mut flats = [0, 0];
    for id in b.edge_ids() {
        let edge = b.edge(id);
        assert_eq!(b.edge_uses(id).len(), 2);
        if matches!(edge.curve, Some(Curve::Line(_))) {
            let p = b.vertex(edge.start).point;
            let q = b.vertex(edge.end).point;
            for (i, end) in ends.iter().enumerate() {
                if (p.dist(corner) < 1e-10 && q.dist(*end) < 1e-10)
                    || (q.dist(corner) < 1e-10 && p.dist(*end) < 1e-10)
                {
                    flats[i] += 1;
                }
            }
        }
    }
    assert_eq!(flats, [1, 1]);
}

#[test]
fn narrow_flats_in_both_orders() {
    verify(0.000004, false);
    verify(0.000004, true);
}

#[test]
fn wider_flats_in_both_orders() {
    verify(0.004, false);
    verify(0.004, true);
}
