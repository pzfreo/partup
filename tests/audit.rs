use partup::{Model, evaluate, parse};
use std::f64::consts::PI;

fn build(body: &str) -> partup::Result<Model> {
    let source = format!("partdown 2 part \"Audit\" {{ {body} }}");
    evaluate(&parse(&source)?, &Default::default())
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}
fn verify(m: &Model, solids: usize, volume: f64) {
    let file = partup::export_step(m).unwrap();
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

#[test]
fn independent_patterns_are_unioned_without_their_inputs() {
    let ends = "ends=repeat(rect(4,4),at:[[-15,0],[15,0]])";
    let front = "front=move(rect(6,4),by:[0,-10])";
    for (first, second) in [(ends, front), (front, ends)] {
        let m = build(&format!(
            "sketch plan on xy {{ outline=rect(30,20) }}
             base=extrude(plan,4)
             sketch tabs on xy {{ {first} {second} }}
             add_tabs=extrude(tabs,4)"
        ))
        .unwrap();
        assert_eq!(m.measurements().dimensions, [34., 22., 4.]);
        verify(&m, 1, 2512.);
    }
    // The two copies cut annuli. Neither the source ring nor its tools
    // belong in the result, even when the ring is referenced twice.
    let m = build(
        "sketch plan on xy { a=rect(40,20) } stock=extrude(plan,6)
         sketch tools on stock.top {
            outer=circle(r:4) inner=circle(r:2) ring=outer-inner
            left=move(ring,by:[-10,0]) right=move(ring,by:[10,0])
         }
         recess=cut(tools,depth:2)",
    )
    .unwrap();
    verify(&m, 1, 4800. - 48. * PI);
}

#[test]
fn signed_sector_follows_its_meridian() {
    // Local coordinates of the quarter-cylinder centroid are
    // (4R/(3pi), H/2, +/-4R/(3pi)). Transform that point independently.
    let k = 4. / PI;
    for (plane, x, y, z) in [
        (Some("xz"), [1., 0., 0.], [0., 0., 1.], [0., -1., 0.]),
        (Some("yz"), [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
        (Some("xy"), [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
        (
            None,
            [0.6, 0.8, 0.],
            [-0.64, 0.48, -0.6],
            [-0.48, 0.36, 0.8],
        ),
    ] {
        let origin = [7., -3., 5.];
        let placed = format!("place(origin:{origin:?},z:{z:?},x:{x:?})");
        let principal = plane.map(|basis| (basis, [0.; 3]));
        for (basis, shift) in principal.into_iter().chain([(placed.as_str(), origin)]) {
            for sign in [-1., 1.] {
                let angle = 90. * sign;
                let m = build(&format!(
                    "sketch s on {basis} {{ p=rect(3,2,center:[1.5,1]) }}
                     b=revolve(s,axis:y,angle:{angle} deg)"
                ))
                .unwrap();
                let file = partup::export_step(&m).unwrap();
                let step = springrep::step::read(file.as_bytes(), "sector").unwrap();
                assert!(step.rejected.is_empty());
                assert!(springrep::check::check(&step.brep).is_empty());
                assert_eq!(step.brep.solid_ids().count(), 1);
                let mass = springrep::measure::mass_properties(&step.brep);
                close(mass.volume, 4.5 * PI);
                let c = mass.centre;
                for (i, value) in [c.x, c.y, c.z].into_iter().enumerate() {
                    close(value, shift[i] + k * x[i] + y[i] + sign * k * z[i]);
                }
            }
        }
    }
}

#[test]
fn offset_sector_cut_uses_the_local_axis() {
    // Remove one quarter of a cylinder. The remaining centroid moves
    // one third of the removed sector's centroid distance the other way.
    for (axis, at, sign) in [("y", 2, 1.), ("[0,2]", -2, 1.), ("[0,-2]", 2, -1.)] {
        let m = build(&format!(
            "sketch s on yz {{ p=rect(3,2,center:[3.5,1]) }}
            b=revolve(s,axis:y,at:2)
            sketch q on yz {{ p=rect(3,2,center:[3.5,1]) }}
            c=cut(q,axis:{axis},at:{at},angle:90 deg)"
        ))
        .unwrap();
        let [x, y, z] = m.measurements().centroid;
        close(x, -sign * 4. / (3. * PI));
        close(y, 2. - 4. / (3. * PI));
        close(z, 1.);
        verify(&m, 1, 13.5 * PI);
    }
}
