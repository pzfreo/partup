use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn model(body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "Panel" {{ {body} }}"#))?,
        &Default::default(),
    )
}

fn verify(m: &Model, volume: f64) {
    let data = export_step(m).unwrap();
    let step = springrep::step::read(data.as_bytes(), "panel").unwrap();
    assert!(step.rejected.is_empty());
    assert_eq!(step.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&step.brep).is_empty());
    for v in [
        m.measurements().volume,
        springrep::measure::volume(&step.brep),
    ] {
        assert!((v - volume).abs() < 1e-7, "{v} vs {volume}");
    }
}

const PANEL: &str = "sketch stock on xy { outline=rect(40,30) } plate=extrude(stock,6)";
const GRID: &str = "sketch mesh on xy(6) {
  field=rect(16,12,center:[2,1],corner:2)
  vents=repeat(ngon(6,across:2),at:spread(field,step:4,margin:1,stagger:true))
} open=cut(mesh,depth:6)";

#[test]
fn staggered_hexagons_remove_only_the_copies() {
    // Four, three, four. Each regular hexagon has unit apothem.
    let m = model(&format!("{PANEL} {GRID}")).unwrap();
    let removed = 11. * 2. * 3f64.sqrt() * 6.;
    verify(&m, 7200. - removed);
    let data = export_step(&m).unwrap();
    let b = springrep::step::read(data.as_bytes(), "vents")
        .unwrap()
        .brep;
    let dy = 2. * 3f64.sqrt();
    for (y, xs) in [
        (1. - dy, &[-4., 0., 4., 8.][..]),
        (1., &[-2., 2., 6.][..]),
        (1. + dy, &[-4., 0., 4., 8.][..]),
    ] {
        for &x in xs {
            let vertices = b
                .vertex_ids()
                .filter(|&id| {
                    let p = b.vertex(id).point;
                    (p.z - 6.).abs() < 1e-8
                        && ((p.x - x).hypot(p.y - y) - 2. / 3f64.sqrt()).abs() < 1e-8
                })
                .count();
            assert_eq!(vertices, 6);
        }
    }
    let c = m.measurements().centroid;
    assert!((c[0] + 2. * removed / (7200. - removed)).abs() < 1e-8);
    assert!((c[1] + removed / (7200. - removed)).abs() < 1e-8);
}

#[test]
fn rounded_field_clips_the_four_corner_centres() {
    let grid = GRID.replace("16,12", "14,14").replace("true", "false");
    verify(
        &model(&format!("{PANEL} {grid}")).unwrap(),
        7200. - 12. * 2. * 3f64.sqrt() * 6.,
    );
}

#[test]
fn spread_rejects_bad_fields_and_excessive_counts() {
    for grid in [
        GRID.replace("spread(field", "spread(missing"),
        GRID.replace("step:4", "step:0"),
        GRID.replace("step:4", "step:0.001"),
        GRID.replace("margin:1", "margin:-1"),
        GRID.replace("margin:1", "margin:7"),
        GRID.replace("true", "1"),
        GRID.replace("rect(16,12,center:[2,1],corner:2)", "circle(d:12)"),
    ] {
        assert!(model(&format!("{PANEL} {grid}")).is_err(), "{grid}");
    }
}

#[test]
fn disjoint_drill_seats_require_a_disk_at_each_position() {
    let wells = format!(
        "{PANEL} let pts=[[-7,2],[5,2]]
    sketch seats on xy(6) {{ pads=repeat(circle(r:3),at:pts) }}
    pockets=cut(seats,depth:2)"
    );
    let drill = "holes=hole(pockets.floor,at:pts,d:2)";
    let m = model(&format!(
        "{wells} {drill} frame axes=axis(holes,at:pockets.floor)"
    ))
    .unwrap();
    verify(&m, 7200. - 2. * PI * (9. * 2. + 4.));
    assert_eq!(m.frame_sets["axes"][1].origin, [5., 2., 4.]);
    for invalid in [
        "holes=hole(pockets.floor,at:[[0,0]],d:2)",
        "sketch s on pockets.floor { a=circle(r:1) } boss=extrude(s,1)",
    ] {
        assert!(
            model(&format!("{wells} {invalid}"))
                .unwrap_err()
                .to_string()
                .contains("ambiguous")
        );
    }
}

#[test]
fn row_endpoints_ring_phase_and_start_face_sink() {
    let m = model(&format!(
        "{PANEL}
    holes=hole(plate.start,at:row(from:[-8,9],to:[8,9],count:3),d:2,countersink_d:4)
    bolts=hole(plate.end,at:ring(center:[0,0],d:10,count:3,start:30 deg),d:2)
    frame row_axes=axis(holes,at:plate.start)
    frame ring_axes=axis(bolts,at:plate.end)"
    ))
    .unwrap();
    // One millimetre frustum from radius two to one, five millimetres of pilot.
    verify(&m, 7200. - 3. * PI * (7. / 3. + 5. + 6.));
    for x in [-8., 0., 8.] {
        assert!(
            m.frame_sets["row_axes"]
                .iter()
                .any(|f| f.origin == [x, -9., 0.])
        );
    }
    let x = 2.5 * 3f64.sqrt();
    for [u, v] in [[x, 2.5], [-x, 2.5], [0., -5.]] {
        assert!(
            m.frame_sets["ring_axes"]
                .iter()
                .any(|f| (f.origin[0] - u).hypot(f.origin[1] - v) < 1e-10)
        );
    }
}

#[test]
fn anchored_spread_clips_by_perpendicular_distance() {
    // Centres -7,-3,1,5 on each axis. Against x+y=0 the row at
    // x+y=-2 has clearance sqrt(2), leaving rows of 3, 2 and 1.
    let body = format!(
        "{PANEL}
        let triangle=formula(is:polygon([[-9,-9],[9,-9],[-9,9]]))
        sketch grid on xy(6) {{
            field=triangle()
            holes=repeat(circle(r:1),at:spread(field,step:4,margin:1.5,center:[1,1]))
        }}
        wells=cut(grid,depth:2)"
    );
    let removed = 6. * 2. * PI;
    for anchor in ["[1,1]", "[13,-11]"] {
        let m = model(&body.replace("[1,1]", anchor)).unwrap();
        verify(&m, 7200. - removed);
        for c in &m.measurements().centroid[..2] {
            assert!((*c - (13. / 3.) * removed / (7200. - removed)).abs() < 1e-8);
        }
    }
    for bad in [
        body.replace("step:4", "step:0.0001"),
        body.replace("margin:1.5", "margin:-1"),
        body.replace("margin:1.5", "margin:20"),
        body.replace("field=triangle()", "field=circle(r:8)"),
    ] {
        assert!(model(&bad).is_err());
    }
}

#[test]
fn countersink_angle_supports_custom_angles_and_rejects_invalid_specs() {
    // Issue #203: optional `countersink_angle: <angle>` strictly in (0, 180) deg,
    // defaulting to 90 deg, with cone depth (countersink_d - d) / (2 * tan(angle / 2)).
    let plate_h = 8.0_f64;
    let plate_vol = 20. * 20. * plate_h;
    let d_pilot = 4.0_f64;
    let d_sink = 8.0_f64;
    let r = d_pilot / 2.;
    let big_r = d_sink / 2.;

    let removed_through = |angle_deg: f64| {
        let half = (angle_deg * 0.5).to_radians();
        let h_cone = (big_r - r) / half.tan();
        let frustum = PI * h_cone / 3. * (big_r * big_r + big_r * r + r * r);
        frustum + PI * r * r * (plate_h - h_cone)
    };

    for (opt, angle_deg) in [
        ("", 90.0_f64),
        (", countersink_angle: 90 deg", 90.0),
        (", countersink_angle: 114 deg", 114.0),
        (", countersink_angle: 60 deg", 60.0),
        (", countersink_angle: 1.5707963267948966 rad", 90.0),
    ] {
        let src = format!(
            "sketch plan on xy {{ outline = rect(20, 20) }}
            body = extrude(plan, {plate_h})
            bore = hole(body.top, at: [0, 0], d: {d_pilot}, countersink_d: {d_sink}{opt})"
        );
        let m = model(&src).unwrap();
        let expected = plate_vol - removed_through(angle_deg);
        verify(&m, expected);

        let step = export_step(&m).unwrap();
        let brep = springrep::step::read_part(step.as_bytes(), "csink").unwrap();
        let cones: Vec<_> = brep
            .face_ids()
            .filter_map(|id| match &brep.face(id).surface {
                springrep::geom::Surface::Cone(c) => Some(c.half_angle.abs()),
                _ => None,
            })
            .collect();
        assert_eq!(cones.len(), 1, "expected 1 cone face for {angle_deg} deg");
        assert!(
            (cones[0] - (angle_deg * 0.5).to_radians()).abs() < 1e-6,
            "expected half-angle {} rad, got {} rad",
            (angle_deg * 0.5).to_radians(),
            cones[0]
        );
    }

    // Parameterized angle + blind depth exceeding steep 60-deg cone depth (2 * sqrt(3) ≈ 3.464).
    let blind_src = r#"param cs_ang: angle = 60 deg
        sketch plan on xy { outline = rect(20, 20) }
        body = extrude(plan, 8)
        bore = hole(body.top, at: [0, 0], d: 4, depth: 5, countersink_d: 8, countersink_angle: cs_ang)"#;
    let h_cone_60 = (big_r - r) / (30.0_f64).to_radians().tan();
    let blind_removed =
        PI * h_cone_60 / 3. * (big_r * big_r + big_r * r + r * r) + PI * r * r * (5. - h_cone_60);
    verify(&model(blind_src).unwrap(), plate_vol - blind_removed);

    // Exact cone-only blind depth (`depth == h_sink`) avoids coplanar-cap cylinder union.
    let exact_cone_src = "sketch plan on xy { outline = rect(20, 20) }
        body = extrude(plan, 8)
        bore = hole(body.top, at: [0, 0], d: 4, depth: 2, countersink_d: 8, countersink_angle: 90 deg)";
    let exact_cone_removed = PI * 2. / 3. * (big_r * big_r + big_r * r + r * r);
    verify(
        &model(exact_cone_src).unwrap(),
        plate_vol - exact_cone_removed,
    );

    // Option order (`countersink_angle` before `countersink_d`), angle expression, patterned
    // multi-hole batching, and explicit frame drilling.
    let reordered_src = "sketch plan on xy { outline = rect(30, 20) }
        body = extrude(plan, 8)
        frame f = place(origin: [0, 0, 8], z: [0, 0, 1])
        bores = hole(f, at: [[-6, 0], [6, 0]], d: 4, countersink_angle: 90 deg + 24 deg, countersink_d: 8)";
    verify(
        &model(reordered_src).unwrap(),
        30. * 20. * 8. - 2. * removed_through(114.0),
    );

    // Steep through-hole countersink where `h_sink > through` uses the cone directly without
    // degenerate coplanar-subset Boolean union.
    let steep_src = "sketch plan on xy { outline = rect(20, 20) }
        body = extrude(plan, 4)
        bore = hole(body.top, at: [0, 0], d: 4, countersink_d: 8, countersink_angle: 2 deg)";
    let steep_m = model(steep_src).unwrap();
    let r_bottom = big_r - 4. * (1.0_f64).to_radians().tan();
    let expected_steep =
        20. * 20. * 4. - PI * 4. / 3. * (big_r * big_r + big_r * r_bottom + r_bottom * r_bottom);
    verify(&steep_m, expected_steep);

    // Partdown 3 also accepts `countersink_angle:`.
    let v3_src = r#"partdown 3 part "V3Csink" {
        sketch plan on xy { outline = rect(20, 20) }
        body = extrude(plan, 8)
        bore = hole(body.top, at: [0, 0], d: 4, countersink_d: 8, countersink_angle: 114 deg)
    }"#;
    let v3_m = evaluate(&parse(v3_src).unwrap(), &Default::default()).unwrap();
    verify(&v3_m, plate_vol - removed_through(114.0));

    // Blind depth shallower than steep 60-deg cone depth (3 < 3.464) must fail.
    let shallow_err = model(
        "sketch plan on xy { outline = rect(20, 20) }
        body = extrude(plan, 8)
        bore = hole(body.top, at: [0, 0], d: 4, depth: 3, countersink_d: 8, countersink_angle: 60 deg)",
    );
    assert!(shallow_err.is_err());

    // Invalid countersink_angle specifications must fail explicitly.
    for (bad_opts, expected_substr) in [
        (
            "countersink_angle: 90 deg",
            "countersink_angle requires countersink_d",
        ),
        (
            "countersink_d: 8, countersink_angle: 0 deg",
            "invalid countersink angle",
        ),
        (
            "countersink_d: 8, countersink_angle: -30 deg",
            "invalid countersink angle",
        ),
        (
            "countersink_d: 8, countersink_angle: 180 deg",
            "invalid countersink angle",
        ),
        (
            "countersink_d: 8, countersink_angle: 210 deg",
            "invalid countersink angle",
        ),
        (
            "countersink_d: 8, countersink_angle: 90 deg, countersink_angle: 100 deg",
            "invalid hole option",
        ),
        (
            "countersink_d: 8, countersink_angle: 90 deg, counterbore_d: 10, counterbore_depth: 2",
            "counterbore",
        ),
        (
            "countersink_d: 8, countersink_angle: 90 mm",
            "expected Angle",
        ),
    ] {
        let src = format!(
            "sketch plan on xy {{ outline = rect(20, 20) }}
            body = extrude(plan, 8)
            bore = hole(body.top, at: [0, 0], d: 4, {bad_opts})"
        );
        let err = model(&src).unwrap_err().to_string();
        assert!(
            err.contains(expected_substr),
            "for `{bad_opts}`, expected `{expected_substr}`, got: `{err}`"
        );
    }
}
