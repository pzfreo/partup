use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn model(body: &str) -> partup::Result<Model> {
    let p = parse(&format!("partdown 2 part \"Profile\" {{ {body} }}"))?;
    evaluate(&p, &Default::default())
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} vs {b}");
}

fn check(m: &Model, volume: f64, center: [f64; 3]) -> String {
    let mass = m.measurements();
    assert_eq!(mass.solids, 1);
    near(mass.volume, volume);
    for (a, b) in mass.centroid.into_iter().zip(center) {
        near(a, b);
    }
    let step = export_step(m).unwrap();
    assert_eq!(step.matches("CLOSED_SHELL(").count(), 1);
    #[cfg(feature = "ap242")]
    {
        let read = haecceity::step::read_step(step.as_bytes()).unwrap();
        assert_eq!(read.solids.len(), 1);
        near(read.solid_inertia(0).unwrap().volume, volume);
    }
    step
}

#[test]
fn screw_motion_about_x() {
    let coil = "sketch disk on xz { p=circle(d:1,center:[0,4]) }
        wire=sweep(disk,along:helix(pitch:3,turns:2,about:x))";
    // Rotation and axial translation have Jacobian r in the radial plane.
    check(&model(coil).unwrap(), 4. * PI * PI, [3., 0., 0.]);
    // The disk's second radial moment divided by the first is R + a²/(4R).
    let c = (4. + 0.25 / 16.) * 2. / PI;
    check(
        &model(&coil.replace("turns:2", "turns:0.25")).unwrap(),
        PI * PI / 2.,
        [0.375, -c, c],
    );
    for bad in [
        "pitch:0,turns:2,about:x",
        "pitch:3,turns:0,about:x",
        "pitch:3,turns:2,about:missing",
    ] {
        assert!(model(&coil.replace("pitch:3,turns:2,about:x", bad)).is_err());
    }
}

#[test]
fn exact_elliptical_extrusion() {
    let oval = "sketch s on xy(0) {p=ellipse(12,8,center:[2,1])} body=extrude(s,3)";
    let m = model(oval).unwrap();
    let step = check(&m, 72. * PI, [2., 1., 1.5]);
    assert!(step.contains("RATIONAL_B_SPLINE_CURVE"));
    let read = springrep::step::read(step.as_bytes(), "oval").unwrap();
    assert!(read.rejected.is_empty());
    let bounds = springrep::measure::bbox(&read.brep);
    for (a, b) in [
        bounds.min.x,
        bounds.max.x,
        bounds.min.y,
        bounds.max.y,
        bounds.min.z,
        bounds.max.z,
    ]
    .into_iter()
    .zip([-4., 8., -3., 5., 0., 3.])
    {
        near(a, b);
    }
    check(
        &model(&oval.replace("12,8,center:[2,1]", "8,12")).unwrap(),
        72. * PI,
        [0., 0., 1.5],
    );
    assert!(model(&oval.replace("12,8", "0,8")).is_err());
}

#[test]
fn inline_spline_interpolates_like_a_named_list() {
    let outline = "sketch p on xy { edge=path([0,0],line([8,0]),spline([[8,2],[8,4],[8,6]]),line([0,6])) } block=extrude(p,5)";
    check(&model(outline).unwrap(), 240., [4., 3., 2.5]);
    let curved = outline.replace("[8,2]", "[9,2]");
    let list = "[[9,2],[8,4],[8,6]]";
    let named = format!("let pts={list} {}", curved.replace(list, "pts"));
    let m = model(&curved).unwrap();
    assert_eq!(m.first.section, model(&named).unwrap().first.section);
    assert!(export_step(&m).unwrap().contains("B_SPLINE_CURVE"));
    for bad in ["[[8,2]]", "[[8,2],[8,2]]", "[]"] {
        assert!(model(&curved.replace(list, bad)).is_err());
    }
}

#[test]
fn rectangular_skin() {
    let grid = "let h=3 let net=[[[1,2,4],[4,2,4],[7,2,4]],[[1,2,9],[4,2,9],[7,2,9]]] panel=skin(net,thick:h)";
    check(&model(grid).unwrap(), 6. * 5. * 3., [4., 2., 6.5]);
    for change in ["[4,3,9]", "[5,2,9]", "[4,2]"] {
        assert!(model(&grid.replace("[4,2,9]", change)).is_err());
    }
    assert!(model(&grid.replace("thick:h", "thick:0")).is_err());
    assert!(model(&grid.replace("[4,2,9],", "")).is_err());
}

#[test]
fn rigid_helical_cut() {
    // One complete turn, radius 3, cutter radius 1/2. The cavity's
    // centroid lies halfway up the stock by integration over the turn.
    let v = 7. * 7. * 8. * PI - 2. * PI * 3. * PI * 0.25;
    for (x, z) in [("[1,0,0]", [0., 0., 1.]), ("[0.8,0,-0.6]", [0.6, 0., 0.8])] {
        let axis = format!("place(origin:[1,2,3],z:{z:?},x:{x})");
        let body = format!(
            "frame axle={axis}
        sketch base on {axis} {{r=circle(r:7)}} rod=extrude(base,8)
        sketch section on place(origin:[1,2,3],z:[0,-1,0],x:{x}) {{d=circle(r:0.5,center:[3,2])}}
        channel=cut(section,along:helix(pitch:4,turns:1,about:axle))"
        );
        let m = model(&body).unwrap();
        near(m.measurements().volume, v);
        for (actual, expected) in
            m.measurements()
                .centroid
                .into_iter()
                .zip([1. + 4. * z[0], 2., 3. + 4. * z[2]])
        {
            near(actual, expected)
        }
        let step = export_step(&m).unwrap();
        let read = springrep::step::read(step.as_bytes(), "channel").unwrap();
        assert!(read.rejected.is_empty());
        assert_eq!(read.brep.solid_ids().count(), 1);
        assert!(springrep::check::check(&read.brep).is_empty());
        near(springrep::measure::volume(&read.brep), v);
    }
}

#[test]
fn long_helix_section_conserves_volume() {
    // Translation in Z is monotone. Every horizontal slice has radius 0.2,
    // and the transverse first moments cancel over each complete turn.
    let m = model(
        "frame axis=place(origin:[0,0,0],z:[0,0,1])
        sketch disk on xy(3) { p=circle(d:0.4,center:[2,0]) }
        wire=sweep(disk,along:helix(pitch:2,turns:101,about:axis))",
    )
    .unwrap();
    let mass = m.measurements();
    assert_eq!(mass.solids, 1);
    near(mass.volume, 202. * PI * 0.2_f64.powi(2));
    near(mass.dimensions[2], 202.);
    for (a, b) in mass.centroid.into_iter().zip([0., 0., 104.]) {
        near(a, b);
    }
    let step = export_step(&m).unwrap();
    assert_eq!(step.matches("CLOSED_SHELL(").count(), 1);
}

#[test]
fn helix_input_and_work_limits() {
    let coil = "frame axis=place(origin:[0,0,0],z:[0,0,1])
        sketch disk on xy { p=circle(d:1,center:[2,0]) }
        wire=sweep(disk,along:helix(pitch:2,turns:101,about:axis))";
    for bad in ["0", "-1"] {
        assert!(
            model(&coil.replace("turns:101", &format!("turns:{bad}")))
                .unwrap_err()
                .to_string()
                .contains("finite and positive")
        );
    }
    assert!(
        model(&coil.replace("pitch:2", "pitch:0"))
            .unwrap_err()
            .to_string()
            .contains("pitch must be positive")
    );
    for over in [
        coil.replace("turns:101", "turns:1e100"),
        coil.replace("circle(d:1", "rect(1,1")
            .replace("turns:101", "turns:257"),
    ] {
        assert!(
            model(&over)
                .unwrap_err()
                .to_string()
                .contains("resource budget")
        );
    }
    assert!(
        model(&coil.replace("pitch:2", "pitch:1e307"))
            .unwrap_err()
            .to_string()
            .contains("travel overflow")
    );
}

#[test]
fn coincident_spline_endpoints_do_not_request_periodic_interpolation() {
    let panel = |steps: &str| {
        model(&format!(
            "sketch s on xy {{ panel=path([3,0],{steps}) }} plate=extrude(s,3)"
        ))
    };
    let err = panel("spline([[0,2],[-3,0],[0,-2],[3,0]])").unwrap_err();
    assert!(
        err.to_string().contains("periodic curve")
            && err.to_string().contains("open interpolation"),
        "{err}"
    );
    // Equal chords give y = ±2(1 - x²/9) over [-3,3], enclosing area 16.
    let m = panel("spline([[0,2],[-3,0]]),spline([[0,-2],[3,0]])").unwrap();
    check(&m, 48., [0., 0., 1.5]);
}

#[test]
fn standalone_spline_region() {
    // Equal chords interpolate y=3(1-x²/4), area 8, centroid y=6/5.
    let samples = "[[-2,0],[0,3],[2,0]]";
    for profile in [
        "spline(stations)",
        "spline([[2,0],[0,3],[-2,0]])",
        "path([-2,0],spline([[0,3],[2,0]]))",
    ] {
        let m = model(&format!(
            "let stations={samples} sketch s on xy {{a={profile}}} plate=extrude(s,4)"
        ))
        .unwrap();
        check(&m, 32., [0., 1.2, 2.]);
    }
    for points in [
        "[[0,0],[1,1]]",
        "[[0,0],[1,1],[0,0]]",
        "[[0,0],[2,1],[2,1],[3,0]]",
    ] {
        assert!(
            model(&format!(
                "sketch s on xy {{a=spline({points})}} plate=extrude(s,4)"
            ))
            .is_err()
        );
    }
}

#[test]
fn periodic_plot_spline_loft_sections() {
    // 36-point polar frustum (bottom R=10, top R=6, height=15): periodic centripetal
    // cubic matches the exact frustum volume 980*pi tightly, with both inline
    // spline(plot(...)) and let-bound plot(...) sections.
    let src = r#"
        let top_pts = plot(a, from: 0, to: 350, count: 36, at: [6 * cos(a * 1 deg), 6 * sin(a * 1 deg)])
        sketch bot on xy {
            p = spline(plot(a, from: 0, to: 350, count: 36, at: [10 * cos(a * 1 deg), 10 * sin(a * 1 deg)]))
        }
        sketch top on xy(15) {
            p = spline(top_pts)
        }
        cone = loft([bot, top])
    "#;
    let m = model(src).unwrap();
    let expected_vol = std::f64::consts::PI * 15. * (100. + 60. + 36.) / 3.;
    let vol = m.measurements().volume;
    assert!(
        (vol - expected_vol).abs() / expected_vol < 1e-4,
        "expected frustum volume ~{expected_vol}, got {vol}"
    );
    let step_data = export_step(&m).unwrap();
    let read = springrep::step::read(step_data.as_bytes(), "periodic_loft").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&read.brep).is_empty());
    assert!((springrep::measure::volume(&read.brep) - vol).abs() < 1e-4);

    // Non-circular lobed loft passes STEP roundtrip with two B-spline edges per cap.
    let lobed = r#"
        sketch bot on xy {
            p = spline(plot(a, from: 0, to: 345, count: 24, at: [(10 + 1.5 * cos(3 * a * 1 deg)) * cos(a * 1 deg), (10 + 1.5 * cos(3 * a * 1 deg)) * sin(a * 1 deg)]))
        }
        sketch top on xy(12) {
            p = spline(plot(a, from: 0, to: 345, count: 24, at: [(8 + 1.0 * cos(3 * a * 1 deg)) * cos(a * 1 deg), (8 + 1.0 * cos(3 * a * 1 deg)) * sin(a * 1 deg)]))
        }
        shade = loft([bot, top])
    "#;
    let shade = model(lobed).unwrap();
    let shade_step = export_step(&shade).unwrap();
    let read_shade = springrep::step::read(shade_step.as_bytes(), "lobed").unwrap();
    assert!(read_shade.rejected.is_empty());
    assert_eq!(read_shade.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&read_shade.brep).is_empty());

    // Repeated first point (0..360 inclusive) remains an explicit error.
    let repeated = r#"
        sketch bot on xy {
            p = spline(plot(a, from: 0, to: 360, count: 13, at: [10 * cos(a * 1 deg), 10 * sin(a * 1 deg)]))
        }
        body = extrude(bot, 5)
    "#;
    assert!(
        model(repeated)
            .unwrap_err()
            .to_string()
            .contains("must not repeat its first point")
    );

    // Planar boolean on a periodic spline outline remains an explicit error.
    let bool_err = r#"
        sketch bot on xy {
            p = spline(plot(a, from: 0, to: 330, count: 12, at: [10 * cos(a * 1 deg), 10 * sin(a * 1 deg)])) - circle(r: 3)
        }
        body = extrude(bot, 5)
    "#;
    assert!(
        model(bool_err)
            .unwrap_err()
            .to_string()
            .contains("spline region requires a standalone outline")
    );

    // A variable literally named `plot` still resolves as a named point list.
    let named_plot = r#"
        let plot = [[0, 0], [8, 2], [12, 0]]
        sketch s on xy {
            p = spline(plot)
        }
        body = extrude(s, 4)
    "#;
    let m_named = model(named_plot).unwrap();
    assert!(m_named.measurements().volume > 0.);
}

#[test]
fn four_point_open_path_spline_uses_centripetal_cubic() {
    // 1. Asymmetric parabolic section Q(t) = (8t, 8t²) at centripetal-spaced parameters
    //    t = 0, 0.2475105807249709, 0.5556726269088509, 1 (#160, #157).
    //    Exact area = ∫₀⁸ (8 - x²/8) dx = 128/3 mm²; extruded by 3 => exact volume 128 mm³
    //    and horizontal tangent (dy/dx = 0) at (0, 0).
    let planar = r#"
        sketch plan on xy {
            outline = path(
                [0, 0],
                spline([[1.9800846457997672, 0.49009190056649865], [4.445381015270807, 2.470176546366264], [8, 8]]),
                line([0, 8])
            )
        }
        stock = extrude(plan, 3)
    "#;
    let m = model(planar).unwrap();
    let vol = m.measurements().volume;
    assert!(
        (vol - 128.).abs() < 1e-6,
        "expected exact parabolic volume 128.0 mm³, got {vol}"
    );
    let step_data = export_step(&m).unwrap();
    let read = springrep::step::read(step_data.as_bytes(), "parabola").unwrap();
    assert!(read.rejected.is_empty());
    assert!(springrep::check::check(&read.brep).is_empty());
    assert!((springrep::measure::volume(&read.brep) - 128.).abs() < 1e-6);
    // Confirm the spline edge starting at (0, 0, 0) has horizontal tangent (dy/dx = 0).
    let mut checked_tangent = false;
    for eid in read.brep.edge_ids() {
        let e = read.brep.edge(eid);
        let Some(c @ (springrep::geom::Curve::BSpline(_) | springrep::geom::Curve::Nurbs(_))) =
            &e.curve
        else {
            continue;
        };
        let (p0, d0) = c.d1(e.range.0);
        let (p1, d1) = c.d1(e.range.1);
        for (p, d) in [(p0, d0), (p1, d1)] {
            if p.dist(springrep::math::Vec3::ZERO) < 1e-6 {
                assert!(
                    d.y.abs() < 1e-6 * d.x.abs(),
                    "expected horizontal start tangent at origin, got {d:?}"
                );
                checked_tangent = true;
            }
        }
    }
    assert!(checked_tangent, "missing spline edge at origin");

    // 2. Full revolution of the same parabolic meridian around Y gives exact paraboloid
    //    volume ∫₀⁸ π r² dy = ∫₀⁸ 8π y dy = 256π mm³.
    let revolved = r#"
        sketch plan on xy {
            outline = path(
                [0, 0],
                spline([[1.9800846457997672, 0.49009190056649865], [4.445381015270807, 2.470176546366264], [8, 8]]),
                line([0, 8])
            )
        }
        tip = revolve(plan, axis: y)
    "#;
    let tip = model(revolved).unwrap();
    let expected_rev = 256. * PI;
    let got_rev = tip.measurements().volume;
    assert!(
        (got_rev - expected_rev).abs() < 1e-4,
        "expected paraboloid volume {expected_rev}, got {got_rev}"
    );
}

#[test]
fn equal_section_loft_union_preserves_exact_area_across_step_roundtrip() {
    // 3-section equal rounded-rectangle loft (w=20, d=14, r=3, h=8) unioned with a crossing
    // box that hides the lower half (z in [0, 4]) of the +X rounded corners (#149).
    let src = r#"
        sketch s0 on xy { p = rect(20, 14, corner: 3) }
        sketch s1 on xy(4) { p = rect(20, 14, corner: 3) }
        sketch s2 on xy(8) { p = rect(20, 14, corner: 3) }
        prism = loft([s0, s1, s2])
        sketch b on xy { q = rect(10, 20, center: [10, 0]) }
        wing = extrude(b, 4)
        joined = union(prism, wing)
    "#;
    let m = model(src).unwrap();
    let step_data = export_step(&m).unwrap();
    let read = springrep::step::read(step_data.as_bytes(), "loft_union").unwrap();
    assert!(read.rejected.is_empty());
    assert!(springrep::check::check(&read.brep).is_empty());
    let area_before = springrep::measure::area(&read.brep);
    let vol_before = springrep::measure::volume(&read.brep);

    // Re-importing the exported STEP must preserve surface area and volume identically.
    let re_step = springrep::step::write(&read.brep, "reexport").unwrap();
    let reread = springrep::step::read(re_step.as_bytes(), "reread").unwrap();
    assert!(reread.rejected.is_empty());
    assert!(springrep::check::check(&reread.brep).is_empty());
    let area_after = springrep::measure::area(&reread.brep);
    let vol_after = springrep::measure::volume(&reread.brep);
    assert!(
        (area_after - area_before).abs() < 1e-6,
        "STEP roundtrip area drift: {area_before} -> {area_after}"
    );
    assert!(
        (vol_after - vol_before).abs() < 1e-6,
        "STEP roundtrip volume drift: {vol_before} -> {vol_after}"
    );
    #[cfg(feature = "ap242")]
    {
        let h_before = haecceity::step::read_step(step_data.as_bytes()).unwrap();
        let h_after = haecceity::step::read_step(re_step.as_bytes()).unwrap();
        let hb_area = h_before.solid_mass(0).unwrap().1;
        let ha_area = h_after.solid_mass(0).unwrap().1;
        assert!(
            (hb_area - area_before).abs() < 1e-5,
            "haecceity vs springrep area mismatch: {hb_area} vs {area_before}"
        );
        assert!(
            (ha_area - hb_area).abs() < 1e-6,
            "haecceity STEP roundtrip area drift: {hb_area} -> {ha_area}"
        );
    }

    // Descending 3-section equal loft also builds exact geometry with preserved cap & wall names.
    let desc = r#"
        sketch s0 on xy(8) { p = rect(20, 14, corner: 3) }
        sketch s1 on xy(4) { p = rect(20, 14, corner: 3) }
        sketch s2 on xy(0) { p = rect(20, 14, corner: 3) }
        prism = loft([s0, s1, s2])
        sketch b on xy { q = rect(10, 20, center: [10, 0]) }
        wing = extrude(b, 4)
        joined = union(prism, wing)
    "#;
    let m_desc = model(desc).unwrap();
    assert!((m_desc.measurements().volume - vol_before).abs() < 1e-5);

    // Ascending and descending equal-section lofts preserve `top`/`bottom`/`sides` face names.
    let named_wall = r#"
        sketch s0 on xy { p = rect(20, 14, corner: 3) }
        sketch s1 on xy(4) { p = rect(20, 14, corner: 3) }
        sketch s2 on xy(8) { p = rect(20, 14, corner: 3) }
        prism = loft([s0, s1, s2])
        rim = fillet(edges(prism.top, prism.sides), 0.5)
    "#;
    let m_wall = model(named_wall).unwrap();
    assert!(m_wall.measurements().volume < 8. * (20. * 14. - 36. + 9. * PI));

    let named_wall_desc = r#"
        sketch s0 on xy(8) { p = rect(20, 14, corner: 3) }
        sketch s1 on xy(4) { p = rect(20, 14, corner: 3) }
        sketch s2 on xy(0) { p = rect(20, 14, corner: 3) }
        prism = loft([s0, s1, s2])
        rim = fillet(edges(prism.bottom, prism.sides), 0.5)
    "#;
    let m_wall_desc = model(named_wall_desc).unwrap();
    assert!((m_wall_desc.measurements().volume - m_wall.measurements().volume).abs() < 1e-5);

    // Oblique 3-section equal loft (via placed frames) collapses collinear interior sections
    // and roundtrips cleanly without area drift.
    let oblique = r#"
        frame f0 = place(origin: [0, 0, 0], z: [0, 0, 1])
        frame f1 = place(origin: [2, 0, 4], z: [0, 0, 1])
        frame f2 = place(origin: [4, 0, 8], z: [0, 0, 1])
        sketch s0 on f0 { p = rect(20, 14, corner: 3) }
        sketch s1 on f1 { p = rect(20, 14, corner: 3) }
        sketch s2 on f2 { p = rect(20, 14, corner: 3) }
        prism = loft([s0, s1, s2])
        sketch b on xy { q = rect(10, 20, center: [10, 0]) }
        wing = extrude(b, 4)
        joined = union(prism, wing)
    "#;
    let m_obl = model(oblique).unwrap();
    let obl_step = export_step(&m_obl).unwrap();
    let obl_read = springrep::step::read(obl_step.as_bytes(), "obl").unwrap();
    assert!(obl_read.rejected.is_empty());
    assert!(springrep::check::check(&obl_read.brep).is_empty());
    let obl_re = springrep::step::write(&obl_read.brep, "obl_re").unwrap();
    let obl_reread = springrep::step::read(obl_re.as_bytes(), "obl_reread").unwrap();
    assert!(
        (springrep::measure::area(&obl_reread.brep) - springrep::measure::area(&obl_read.brep))
            .abs()
            < 1e-5
    );
    #[cfg(feature = "ap242")]
    {
        let h_obl_a = haecceity::step::read_step(obl_step.as_bytes()).unwrap();
        let h_obl_b = haecceity::step::read_step(obl_re.as_bytes()).unwrap();
        assert!((h_obl_a.solid_mass(0).unwrap().1 - h_obl_b.solid_mass(0).unwrap().1).abs() < 1e-5);
    }

    // Near-coincident interior sections (axial gap <= LINEAR) must still fail explicitly
    // rather than being silently dropped by the collinear collapse pass.
    let degenerate_loft = r#"
        sketch s0 on xy { p = rect(20, 14, corner: 3) }
        sketch s1 on xy(0.00000002) { p = rect(20, 14, corner: 3) }
        sketch s2 on xy(10) { p = rect(20, 14, corner: 3) }
        prism = loft([s0, s1, s2])
    "#;
    assert!(
        model(degenerate_loft).is_err(),
        "near-coincident equal loft section must remain rejected"
    );
}
