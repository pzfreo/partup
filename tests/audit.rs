use std::f64::consts::PI;
use uppart::{Model, evaluate, parse};

fn build(body: &str) -> Result<Model, String> {
    let source = format!("partdown 2 part \"Audit\" {{ {body} }}");
    evaluate(&parse(&source)?, &Default::default())
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}
fn verify(m: &Model, solids: usize, volume: f64) {
    let file = uppart::export_step(m).unwrap();
    let step = springrep::step::read(file.as_bytes(), "audit").unwrap();
    assert!(step.rejected.is_empty());
    assert_eq!(step.brep.solid_ids().count(), solids);
    assert!(springrep::check::check(&step.brep).is_empty());
    close(springrep::measure::volume(&step.brep), volume);
}

#[test]
fn hexagon_phase_and_turn() {
    let span = 8. * 3f64.sqrt();
    for (turn, y, z) in [(0, span, 12.), (30, 12., span)] {
        let m = build(&format!(
            "sketch s on yz {{ p=ngon(6,across:12,center:[3,-4],turn:{turn} deg) }}
             body=extrude(s,5)"
        ))
        .unwrap();
        let stats = m.measurements();
        close(stats.dimensions[1], y);
        close(stats.dimensions[2], z);
        close(stats.centroid[1], 3.);
        close(stats.centroid[2], -4.);
        verify(&m, 1, 360. * 3f64.sqrt());
    }
    // A shallow pocket intersects a small pilot along +u only when a vertex faces it.
    let m = build(
        "sketch s on yz { p=rect(24,24) } body=extrude(s,8)
         sketch nut on yz(8) { h=ngon(6,across:12) } pocket=cut(nut,depth:3)
         sketch pilot on yz(8) { p=circle(r:0.1,center:[6.4,0]) } bore=cut(pilot,depth:5)",
    )
    .unwrap();
    verify(&m, 1, 24. * 24. * 8. - 216. * 3f64.sqrt() - 0.02 * PI);
}

#[test]
fn quarter_turn_occupies_the_correct_quadrant() {
    for plane in ["xz", "place(origin:[0,0,0],z:[0,-1,0],x:[1,0,0])"] {
        for (angle, sign) in [(90, -1.), (-90, 1.)] {
            let m = build(&format!(
                "sketch s on {plane} {{ p=rect(10,4,center:[5,2]) }}
             body=revolve(s,axis:y,angle:{angle} deg)"
            ))
            .unwrap();
            let c = m.measurements().centroid;
            close(c[0], 40. / (3. * PI));
            close(c[1], sign * 40. / (3. * PI));
            close(c[2], 2.);
            verify(&m, 1, 100. * PI);
        }
    }
    let m = build(
        "sketch s on xz { p=rect(10,4,center:[5,2]) } body=revolve(s,axis:y)
         sketch q on xz { p=rect(10,4,center:[5,2]) } removed=cut(q,axis:y,angle:90 deg)",
    )
    .unwrap();
    close(m.measurements().centroid[1], 40. / (9. * PI));
    verify(&m, 1, 300. * PI);
}

#[test]
fn scientific_coordinates_and_ranges() {
    let m = build(
        "param r:length=2e0mm in 1e-1..3E+0
         sketch s on xy {p=repeat(circle(r:r),at:[[0,0],[1e-3,8]])}
         body=extrude(s,4)",
    )
    .unwrap();
    close(m.measurements().centroid[0], 0.0005);
    verify(&m, 2, 32. * PI);
    for value in ["1e", "1e-", "1E+", "1e999", "2e3bad"] {
        assert!(
            build(&format!(
                "sketch s on xy {{p=circle(d:{value})}} body=extrude(s,4)"
            ))
            .is_err()
        );
    }
}

#[test]
fn floor_in_grid_and_negative_inputs() {
    let m = build(
        "sketch s on xy { p=repeat(circle(r:1),at:plot(t,from:0,to:3,count:4,
             at:[5*floor(t/2),5*(t-2*floor(t/2))])) }
         body=extrude(s,0-floor(-1.2))",
    )
    .unwrap();
    verify(&m, 4, 8. * PI);
    close(m.measurements().centroid[0], 2.5);
    close(m.measurements().centroid[1], 2.5);
    for value in ["floor(1,2)", "floor(30 deg)", "floor(3mm)"] {
        assert!(
            build(&format!(
                "sketch s on xy {{p=circle(d:{value})}} body=extrude(s,4)"
            ))
            .is_err()
        );
    }
}

#[test]
fn escaped_inches_in_labels() {
    let m = build(
        r#"param w:length=20 "Width in 1\" steps"
         sketch s on xy { p=rect(w,10) } body=extrude(s,3)"#,
    )
    .unwrap();
    assert_eq!(m.parameters[0].label, "Width in 1\" steps");
    close(m.measurements().volume, 600.);
    for label in ["bad\\q", "bad\nline", "end\\"] {
        assert!(
            build(&format!(
                "param w:length=20 \"{label}\" sketch s on xy {{ p=rect(w,10) }}
             body=extrude(s,3)"
            ))
            .is_err()
        );
    }
}

#[test]
fn rounded_stock_drill_checks_the_actual_boundary() {
    let plate = |x: f64, y: f64| {
        build(&format!(
            "sketch plan on xy {{ outline=rect(32,20,center:[4,0],corner:5) }}
         body=extrude(plan,6)
         bore=hole(body.top,at:[{x},{y}],d:4)
         frame seat=axis(bore,at:body.top)
         frame foot=axis(bore,at:body.bottom)"
        ))
    };
    let m = plate(-2., 1.).unwrap();
    assert_eq!(m.frames["seat"].origin, [-2., 1., 6.]);
    assert_eq!(m.frames["foot"].origin, [-2., 1., 0.]);
    verify(&m, 1, 6. * (640. - 25. * (4. - PI) - 4. * PI));
    // Top right arc has centre (15,5). A radius-two drill must
    // stay strictly within radius three there.
    assert!(plate(17., 7.).is_ok());
    for (x, y) in [(18., 5.), (17.5, 7.5), (4., 8.), (30., 0.)] {
        assert!(plate(x, y).is_err());
    }
}
