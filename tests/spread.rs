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
        GRID.replace("stagger:true", "jitter:2"),
        GRID.replace("step:4,", ""),
    ] {
        assert!(model(&format!("{PANEL} {grid}")).is_err(), "{grid}");
    }

    // Recursive spread formula must terminate cleanly with an expansion/nesting error, never overflow stack.
    let recursive = r#"
        let f = formula(x, is: repeat(circle(d: 2), at: spread(f(x), step: 4)))
        sketch s on xy { p = f(1) }
        b = extrude(s, 2)
    "#;
    assert!(model(recursive).is_err());

    // Anchored spread must not overflow on tiny step or silently drop rows at the 1024-column limit.
    let tiny_step = r#"
        sketch s on xy {
            outline = rect(30, 30) - repeat(circle(d: 1), at: spread(rect(10, 1), step: 1e-20, margin: 0, center: [0, 0]))
        }
        b = extrude(s, 2)
    "#;
    assert!(
        model(tiny_step)
            .unwrap_err()
            .to_string()
            .contains("pattern expansion limit")
    );
    let over_col_limit = r#"
        sketch s on xy {
            outline = rect(2000, 20) - repeat(circle(d: 0.4), at: spread(rect(1024, 10), step: 1, margin: 0, stagger: true, center: [0, 0]))
        }
        b = extrude(s, 2)
    "#;
    assert!(
        model(over_col_limit)
            .unwrap_err()
            .to_string()
            .contains("pattern expansion limit")
    );
}

#[test]
fn inline_and_curved_spread_fields_match_analytic_geometry() {
    // Issue #53 control: inline rect field with omitted `stagger:` defaults to unstaggered
    // 3 x 3 centred lattice at {-6, 0, 6} x {-6, 0, 6}, removing 9 * 3*pi mm^3.
    let inline_rect = r#"
        sketch plan on xy {
            outline = rect(30, 30) - repeat(circle(d: 2), at: spread(rect(20, 20), step: 6, margin: 2))
        }
        base = extrude(plan, 3)
    "#;
    verify(&model(inline_rect).unwrap(), 30. * 30. * 3. - 9. * 3. * PI);

    // Inline circular field with staggered hex lattice (step 14, margin 6 on d=100 -> r_eff=44).
    // Lattice rows at dy = k * 7*sqrt(3) for k in -3..=3:
    //   k = ±3 (|dy|=36.373): n=7 -> x in {-42,-28,-14,0,14,28,42} -> |x| <= sqrt(44^2-36.373^2)=24.76 -> 3 pts
    //   k = ±2 (|dy|=24.249): n=6 -> x in {-35,-21,-7,7,21,35} -> |x| <= 36.72 -> 6 pts
    //   k = ±1 (|dy|=12.124): n=7 -> x in {-42,-28,-14,0,14,28,42} -> |x| <= 42.30 -> 7 pts
    //   k =  0 (dy=0):        n=6 -> x in {-35,-21,-7,7,21,35} -> |x| <= 44 -> 6 pts
    // Total = 2*(3 + 6 + 7) + 6 = 38 circles of radius 4.5 mm.
    let circle_grate = r#"
        sketch plan on xy {
            disc = circle(d: 110)
            holes = repeat(circle(d: 9), at: spread(circle(d: 100), step: 14, margin: 6, stagger: true))
            outline = disc - holes
        }
        plate = extrude(plan, 4)
    "#;
    let m_grate = model(circle_grate).unwrap();
    let expected_grate = PI * (55. * 55. - 38. * 4.5 * 4.5) * 4.;
    verify(&m_grate, expected_grate);

    // Omitted `margin:` defaults to 0 on an inline circular field with arbitrary option order.
    let no_margin = r#"
        sketch plan on xy {
            outline = rect(30, 30) - repeat(circle(d: 2), at: spread(circle(d: 12), stagger: false, step: 6))
        }
        base = extrude(plan, 2)
    "#;
    // half = 6, columns = 3 (x in {-6, 0, 6}), rows = 3 (y in {-6, 0, 6}):
    // Corners (±6, ±6) are outside r=6; 5 points (0,0), (±6,0), (0,±6) are inside/on boundary.
    verify(&model(no_margin).unwrap(), 30. * 30. * 2. - 5. * 2. * PI);

    // Boolean holed field `rect(24, 24) - circle(d: 10)`: half = 12, margin = 1, step = 6 gives a
    // 4 x 4 lattice at {-9, -3, 3, 9}; the 4 inner points (±3, ±3) lie inside the r = 5 hole
    // (hypot = 3*sqrt(2) < 5), leaving the 12 outer points (distance >= 3 to outer, >= 4.49 to hole).
    let holed_field = r#"
        sketch plan on xy {
            outline = rect(30, 30) - repeat(circle(d: 2), at: spread(rect(24, 24) - circle(d: 10), step: 6, margin: 1))
        }
        base = extrude(plan, 2)
    "#;
    verify(&model(holed_field).unwrap(), 30. * 30. * 2. - 12. * 2. * PI);

    // `outline()` inside a sketch intersection (`&`) on a rounded polygon face (#53).
    let warning_bands = r#"
        sketch plan on xz { outline = polygon([[0, 0], [30, 0], [0, 30]], corner: 2) }
        plate = extrude(plan, 3)
        sketch stripes_s on plate.front {
            band = rect(40, 6, center: [15, 10])
            stripes = band & outline()
        }
        stripes = extrude(stripes_s, 1)
    "#;
    let m_warn = model(warning_bands).unwrap();
    assert!(m_warn.measurements().volume > 0.);
    let step = export_step(&m_warn).unwrap();
    let brep = springrep::step::read_part(step.as_bytes(), "warn").unwrap();
    assert!(springrep::check::check(&brep).is_empty());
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
    // Anchored spread also supports circular fields: lattice (1+4i, 1+4j) within r <= 8 - 1.5 = 6.5.
    // Valid points: (-3,-3), (1,-3), (5,-3), (-3,1), (1,1), (5,1), (-3,5), (1,5) -> 8 points.
    let circle_anchored = body.replace("field=triangle()", "field=circle(r:8)");
    verify(&model(&circle_anchored).unwrap(), 7200. - 8. * 2. * PI);

    for bad in [
        body.replace("step:4", "step:0.0001"),
        body.replace("margin:1.5", "margin:-1"),
        body.replace("margin:1.5", "margin:20"),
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
