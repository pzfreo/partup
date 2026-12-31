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
    assert!(step.contains("ELLIPSE("));
    assert!(step.contains("SURFACE_OF_LINEAR_EXTRUSION("));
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
    // Lifting a middle station builds a valid curved B-spline skin with larger surface area.
    let arched = model(&grid.replace("[4,2,9]", "[4,3,9]")).unwrap();
    assert!(arched.measurements().volume > 90.0);
    for change in ["[1,2,9]", "[9,2,9]", "[4,2]"] {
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
    // Open `path(..., spline(...))` closes with a straight chord: y=3(1-x²/4), area 8, centroid y=6/5.
    let samples = "[[-2,0],[0,3],[2,0]]";
    let open =
        model("sketch s on xy {a=path([-2,0],spline([[0,3],[2,0]]))} plate=extrude(s,4)").unwrap();
    check(&open, 32., [0., 1.2, 2.]);

    // Standalone `spline([...])` produces a closed periodic centripetal cubic loop, invariant
    // under reversal and strictly smooth (larger area than the straight-chord closure).
    let fwd = model(&format!(
        "let stations={samples} sketch s on xy {{a=spline(stations)}} plate=extrude(s,4)"
    ))
    .unwrap();
    let rev = model("sketch s on xy {a=spline([[2,0],[0,3],[-2,0]])} plate=extrude(s,4)").unwrap();
    assert!(fwd.measurements().volume > 32.);
    near(fwd.measurements().volume, rev.measurements().volume);
    near(fwd.measurements().centroid[0], 0.);
    near(fwd.measurements().centroid[2], 2.);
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

    // Planar boolean on a periodic spline outline lowers cleanly into the 2D region engine (#330).
    let bool_ring = r#"
        sketch bot on xy {
            p = spline(plot(a, from: 0, to: 330, count: 12, at: [10 * cos(a * 1 deg), 10 * sin(a * 1 deg)])) - circle(r: 3)
        }
        body = extrude(bot, 5)
    "#;
    let m_ring = model(bool_ring).unwrap();
    let expected_ring_vol = 5.0 * std::f64::consts::PI * (100.0 - 9.0);
    assert!(
        (m_ring.measurements().volume - expected_ring_vol).abs() / expected_ring_vol < 1e-3,
        "vol={} expected={expected_ring_vol}",
        m_ring.measurements().volume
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

#[test]
fn split_parabolic_walls_merge_c3_for_fillet_chamfer_and_union() {
    // Two exact four-station spans on r(z) = 10 - z²/8 split at z = 0 (#170):
    // revolve fillet (1134.586879741 mm³), revolve chamfer (1130.526362498 mm³),
    // and extrude fillet (231.130770554 mm³).
    let sketch = r#"
        outline = path([8, -4],
            spline([[9.228106398664199, -2.484984670110946], [9.82303185230509, -1.1898509072817811], [10, 0]]),
            spline([[9.999783048874406, 0.04166064095462843], [9.999132101359491, 0.08332580107073087], [9.998046875, 0.125]]),
            line([0, 0.125]), line([0, -4]))
    "#;
    let rev_fillet = format!(
        r#"
        sketch plan on place(origin: [0,0,0], z: [0,-1,0], x: [1,0,0]) {{ {sketch} }}
        stock = revolve(plan, axis: y, at: 0)
        finish = fillet(edges(near: [9.998046875, 0, 0.125]), 0.5)
    "#
    );
    let rev_chamfer = rev_fillet.replace("fillet(", "chamfer(");
    let ext_fillet = format!(
        r#"
        sketch plan on xy {{ {sketch} }}
        stock = extrude(plan, 6)
        finish = fillet(edges(near: [9.998046875, 0.125, 3]), 0.5)
    "#
    );
    for (src, expected, tol) in [
        (&rev_fillet, 1134.586879741, 1e-5),
        (&rev_chamfer, 1130.526362498, 1e-5),
        (&ext_fillet, 231.130770554, 1e-5),
    ] {
        let m = model(src).unwrap();
        let vol = m.measurements().volume;
        assert!(
            (vol - expected).abs() < tol,
            "got {vol}, expected {expected}"
        );
        let step_data = export_step(&m).unwrap();
        let read = springrep::step::read(step_data.as_bytes(), "split_parabola").unwrap();
        assert!(read.rejected.is_empty());
        assert!(springrep::check::check(&read.brep).is_empty());
        assert!((springrep::measure::volume(&read.brep) - expected).abs() < tol);
    }

    // Union of a block and a split-parabola boss keeps every B-spline trim strictly
    // inside its knot domain and exports exact volume 20*16*8 + 4*(50/3) = 2626.666666667 mm³ (#172).
    let union_src = r#"
        sketch plate on xy(-8) { border = rect(20, 16) }
        block = extrude(plate, 8)
        sketch plan on xy(-1) {
            outline = path([5, 0],
                spline([[4.289068727800332, 0.6603889448205238], [3.624811567321541, 1.1860741101411953], [3, 1.6]]),
                spline([[0.43103051622107147, 2.4814212694086195], [-2.0297496812726243, 2.088011623137368], [-5, 0]]))
        }
        lens = extrude(plan, 5)
    "#;
    let m_union = model(union_src).unwrap();
    let expected_union = 20. * 16. * 8. + 4. * (50. / 3.);
    assert!((m_union.measurements().volume - expected_union).abs() < 1e-5);
    let step_union = export_step(&m_union).unwrap();
    let read_union = springrep::step::read(step_union.as_bytes(), "union_parabola").unwrap();
    assert!(read_union.rejected.is_empty());
    assert!(springrep::check::check(&read_union.brep).is_empty());
    assert!((springrep::measure::volume(&read_union.brep) - expected_union).abs() < 1e-5);
    // Every exported B-spline curve edge must stay strictly within its curve knot domain.
    for eid in read_union.brep.edge_ids() {
        let e = read_union.brep.edge(eid);
        if let Some(c @ springrep::geom::Curve::BSpline(_)) = &e.curve {
            let (d0, d1) = c.domain();
            assert!(
                e.range.0 >= d0 - 1e-7 && e.range.1 <= d1 + 1e-7,
                "edge range {:?} exceeds spline domain {:?}",
                e.range,
                (d0, d1)
            );
        }
    }
    #[cfg(feature = "ap242")]
    {
        let h = haecceity::step::read_step(step_union.as_bytes()).unwrap();
        let (hv, _) = h.solid_mass(0).unwrap();
        assert!(
            (hv - expected_union).abs() < 1e-5,
            "haecceity volume {hv} != {expected_union}"
        );
    }
}

#[test]
fn c2_multi_span_boss_chamfer_traverses_short_tip_spans() {
    // Upper/lower walls are f(t) = 2.5015625 - t²/10 - 0.1 max(0, |t|-4.75)³ on [-5, 5],
    // split into 3 C²-continuous four-station spans per wall with third-derivative jumps at ±4.75 (#173).
    let src = r#"
        sketch plate on xy(-8) { border = rect(20, 16) }
        block = extrude(plate, 8)
        sketch plan on xy(-1) {
            outline = path([5, 0],
                spline([[4.915680113519749, 0.0847166118995726], [4.832412027526501, 0.16628592749653956], [4.75, 0.2453124999999999]]),
                spline([[1.4179772956124528, 2.300496538912759], [-1.4179772956124528, 2.300496538912759], [-4.75, 0.2453124999999999]]),
                spline([[-4.832412027526501, 0.16628592749653956], [-4.915680113519749, 0.0847166118995726], [-5, 0]]),
                spline([[-4.915680113519749, -0.0847166118995726], [-4.832412027526501, -0.16628592749653956], [-4.75, -0.2453124999999999]]),
                spline([[-1.4179772956124528, -2.300496538912759], [1.4179772956124528, -2.300496538912759], [4.75, -0.2453124999999999]]),
                spline([[4.832412027526501, -0.16628592749653956], [4.915680113519749, -0.0847166118995726], [5, 0]]))
        }
        lens = extrude(plan, 5)
        finish = chamfer(edges(near: [0, 2.5015625, 4]) + edges(near: [0, -2.5015625, 4]), 1)
    "#;
    let m = model(src).unwrap();
    let expected = 2683.178765592;
    let vol = m.measurements().volume;
    assert!(
        (vol - expected).abs() < 1e-5,
        "got {vol}, expected {expected}"
    );
    let step_data = export_step(&m).unwrap();
    let read = springrep::step::read(step_data.as_bytes(), "c2_chamfer").unwrap();
    assert!(read.rejected.is_empty());
    assert!(springrep::check::check(&read.brep).is_empty());
    assert!((springrep::measure::volume(&read.brep) - expected).abs() < 1e-5);
    // Cyclic wrap-around: starting the same C² path mid-wall at [4.75, 0.2453125]
    // merges the last span back into the first and gives identical chamfer volume.
    let rotated = r#"
        sketch plate on xy(-8) { border = rect(20, 16) }
        block = extrude(plate, 8)
        sketch plan on xy(-1) {
            outline = path([4.75, 0.2453124999999999],
                spline([[1.4179772956124528, 2.300496538912759], [-1.4179772956124528, 2.300496538912759], [-4.75, 0.2453124999999999]]),
                spline([[-4.832412027526501, 0.16628592749653956], [-4.915680113519749, 0.0847166118995726], [-5, 0]]),
                spline([[-4.915680113519749, -0.0847166118995726], [-4.832412027526501, -0.16628592749653956], [-4.75, -0.2453124999999999]]),
                spline([[-1.4179772956124528, -2.300496538912759], [1.4179772956124528, -2.300496538912759], [4.75, -0.2453124999999999]]),
                spline([[4.832412027526501, -0.16628592749653956], [4.915680113519749, -0.0847166118995726], [5, 0]]),
                spline([[4.915680113519749, 0.0847166118995726], [4.832412027526501, 0.16628592749653956], [4.75, 0.2453124999999999]]))
        }
        lens = extrude(plan, 5)
        finish = chamfer(edges(near: [0, 2.5015625, 4]) + edges(near: [0, -2.5015625, 4]), 1)
    "#;
    let m_rot = model(rotated).unwrap();
    assert!(
        (m_rot.measurements().volume - expected).abs() < 1e-5,
        "wrap-around C² chamfer got {}, expected {expected}",
        m_rot.measurements().volume
    );
    // All three merged upper-wall curve aliases survive on the extruded lens prior to chamfering.
    let lens_only = r#"
        sketch plan on xy(-1) {
            outline = path([5, 0],
                spline([[4.915680113519749, 0.0847166118995726], [4.832412027526501, 0.16628592749653956], [4.75, 0.2453124999999999]]),
                spline([[1.4179772956124528, 2.300496538912759], [-1.4179772956124528, 2.300496538912759], [-4.75, 0.2453124999999999]]),
                spline([[-4.832412027526501, 0.16628592749653956], [-4.915680113519749, 0.0847166118995726], [-5, 0]]),
                spline([[-4.915680113519749, -0.0847166118995726], [-4.832412027526501, -0.16628592749653956], [-4.75, -0.2453124999999999]]),
                spline([[-1.4179772956124528, -2.300496538912759], [1.4179772956124528, -2.300496538912759], [4.75, -0.2453124999999999]]),
                spline([[4.832412027526501, -0.16628592749653956], [4.915680113519749, -0.0847166118995726], [5, 0]]))
        }
        lens = extrude(plan, 5)
    "#;
    let lens_step = export_step(&model(lens_only).unwrap()).unwrap();
    assert!(lens_step.contains("lens.curve_0;lens.curve_1;lens.curve_2"));
    assert!(lens_step.contains("lens.curve_3;lens.curve_4;lens.curve_5"));
}

#[test]
fn partdown_3_multi_station_open_spline_uses_centripetal_not_a_knot() {
    // 9-station uneven arch (#175): both Partdown 2 and Partdown 3 use centripetal
    // not-a-knot cubic interpolation (355.246710825 mm³).
    let body = r#"
part "Uneven arch" {
  sketch panel on xy {
    outline = path([0, 0], line([24 mm, 0]), line([24 mm, 3 mm]),
      spline([[22 mm, 6 mm], [17 mm, 7 mm], [14 mm, 9 mm], [11 mm, 10 mm],
              [8 mm, 8 mm], [5 mm, 7 mm], [1 mm, 6 mm], [0, 4 mm]]))
  }
  rib = extrude(panel, 2 mm)
}
"#;
    let v3_part = parse(&format!("partdown 3\n{body}")).unwrap();
    let v3 = evaluate(&v3_part, &Default::default()).unwrap();
    let expected_v3 = 355.246710825;
    assert!(
        (v3.measurements().volume - expected_v3).abs() < 1e-5,
        "V3 arch volume {} != {}",
        v3.measurements().volume,
        expected_v3
    );
    let step_v3 = export_step(&v3).unwrap();
    let read_v3 = springrep::step::read(step_v3.as_bytes(), "v3_arch").unwrap();
    assert!(read_v3.rejected.is_empty());
    assert!(springrep::check::check(&read_v3.brep).is_empty());
    assert!((springrep::measure::volume(&read_v3.brep) - expected_v3).abs() < 1e-5);

    let v2_part = parse(&format!("partdown 2\n{body}")).unwrap();
    let v2 = evaluate(&v2_part, &Default::default()).unwrap();
    assert!(
        (v2.measurements().volume - expected_v3).abs() < 1e-5,
        "V2 arch should match centripetal not-a-knot volume ~{expected_v3}, got {}",
        v2.measurements().volume
    );

    // Mixed-version import: a Partdown 2 parent importing a Partdown 3 sibling must preserve
    // the sibling's centripetal not-a-knot interpolation.
    let dir = std::env::temp_dir().join(format!("partup_v3_spline_import_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let child_path = dir.join("arch.part");
    let parent_path = dir.join("holder.part");
    std::fs::write(&child_path, format!("partdown 3\n{body}")).unwrap();
    std::fs::write(
        &parent_path,
        r#"partdown 2
part "Holder" {
  use a = part("arch.part")
  stock = import(a)
}
"#,
    )
    .unwrap();
    let parent = parse(&std::fs::read_to_string(&parent_path).unwrap()).unwrap();
    let compiled = partup::compile_at(&parent, &Default::default(), &parent_path).unwrap();
    assert!(
        (compiled.model().measurements().volume - expected_v3).abs() < 1e-5,
        "imported V3 sibling lost centripetal interpolation: {}",
        compiled.model().measurements().volume
    );

    // Reverse mixed-version import: a Partdown 3 parent importing a Partdown 2 sibling
    // produces the same centripetal not-a-knot volume.
    let v2_child = dir.join("arch_v2.part");
    let v3_parent = dir.join("holder_v3.part");
    std::fs::write(&v2_child, format!("partdown 2\n{body}")).unwrap();
    std::fs::write(
        &v3_parent,
        r#"partdown 3
part "HolderV3" {
  use a = part("arch_v2.part")
  stock = import(a)
}
"#,
    )
    .unwrap();
    let v3_p = parse(&std::fs::read_to_string(&v3_parent).unwrap()).unwrap();
    let v3_c = partup::compile_at(&v3_p, &Default::default(), &v3_parent).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        (v3_c.model().measurements().volume - expected_v3).abs() < 1e-5,
        "imported V2 sibling in V3 parent should match centripetal not-a-knot volume, got {}",
        v3_c.model().measurements().volume
    );

    // Standalone `spline([[...]])` (>= 3 stations) produces the same closed periodic
    // centripetal cubic region in both Partdown 2 and Partdown 3.
    let standalone_body = r#"
part "Periodic arch" {
  sketch panel on xy {
    outline = spline([[24 mm, 3 mm], [22 mm, 6 mm], [17 mm, 7 mm], [14 mm, 9 mm],
                      [11 mm, 10 mm], [8 mm, 8 mm], [5 mm, 7 mm], [1 mm, 6 mm], [0, 4 mm]])
  }
  rib = extrude(panel, 2 mm)
}
"#;
    let sv3 = evaluate(
        &parse(&format!("partdown 3\n{standalone_body}")).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let sv2 = evaluate(
        &parse(&format!("partdown 2\n{standalone_body}")).unwrap(),
        &Default::default(),
    )
    .unwrap();
    assert!(
        (sv3.measurements().volume - sv2.measurements().volume).abs() < 1e-9,
        "expected V3 and V2 standalone periodic splines to agree ({} vs {})",
        sv3.measurements().volume,
        sv2.measurements().volume
    );

    // Partdown 3 `smooth:start` keeps tangent-constrained alignment with its adjoining line,
    // and 3-station open splines remain supported cleanly.
    let v3_smooth = r#"partdown 3
part "Smooth V3" {
  sketch s on xy {
    p = path([0, 0], line([0, 2 mm]),
      spline([[2 mm, 3 mm], [4 mm, 4 mm], [7 mm, 4 mm]], smooth: start),
      line([7 mm, 0]))
  }
  stock = extrude(s, 3 mm)
}
"#;
    let m_smooth = evaluate(&parse(v3_smooth).unwrap(), &Default::default()).unwrap();
    assert!(m_smooth.measurements().volume > 0.);
    let v3_three = r#"partdown 3
part "Three V3" {
  sketch s on xy {
    p = path([0, 0], spline([[4 mm, 3 mm], [8 mm, 0]]))
  }
  stock = extrude(s, 2 mm)
}
"#;
    let m_three = evaluate(&parse(v3_three).unwrap(), &Default::default()).unwrap();
    assert!(m_three.measurements().volume > 0.);
}

#[test]
fn closed_path_ending_with_arc_tolerates_sub_linear_radius_delta() {
    // Issue #205: closing a path with `arc(first, center: ...)` when `1e-8 < |r_start - r_end| <= 1e-7`
    // must match rotating the loop so it closes on a line, without inserting a sliver closing edge.
    let expected = 5. * (PI * 10.00000002_f64.powi(2) / 4.);

    let arc_end = model(
        "sketch s on xy(0) {
          outline = path(
            [10.00000004, 0],
            line([0, 0]),
            line([0, 10]),
            arc([10.00000004, 0], center: [0, 0], way: cw)
          )
        }
        body = extrude(s, 5)",
    )
    .unwrap();
    let line_end = model(
        "sketch s on xy(0) {
          outline = path(
            [0, 0],
            line([0, 10]),
            arc([10.00000004, 0], center: [0, 0], way: cw),
            line([0, 0])
          )
        }
        body = extrude(s, 5)",
    )
    .unwrap();
    near(arc_end.measurements().volume, expected);
    near(line_end.measurements().volume, expected);
    assert!((arc_end.measurements().volume - line_end.measurements().volume).abs() < 1e-6);

    // CCW closing arc with `delta = 6e-8` also closes cleanly.
    let expected_ccw = 5. * (PI * 10.00000003_f64.powi(2) / 4.);
    let ccw_end = model(
        "sketch s on xy(0) {
          outline = path(
            [0, 10.00000006],
            line([0, 0]),
            line([10, 0]),
            arc([0, 10.00000006], center: [0, 0], way: ccw)
          )
        }
        body = extrude(s, 5)",
    )
    .unwrap();
    near(ccw_end.measurements().volume, expected_ccw);

    // Nearly-360° closing arc where `proj.abs() > 1e-6` skips bisector projection in `arc()`,
    // exercising `path()`'s `explicitly_closed` guard against a 5e-8 mm closing sliver.
    let almost_full = model(
        "sketch s on xy(0) {
          outline = path(
            [10, 0],
            line([10, 0.001]),
            arc([10, 0], center: [0, 0], way: ccw)
          )
        }
        body = extrude(s, 5)",
    )
    .unwrap();
    let r_sq = 10.0_f64.powi(2) + 0.001_f64.powi(2);
    near(almost_full.measurements().volume, 5. * PI * r_sq);

    // Radius discrepancy strictly above 1e-7 mm still fails with `unequal arc radii`.
    let err = model(
        "sketch s on xy(0) {
          outline = path(
            [10.0000002, 0],
            line([0, 0]),
            line([0, 10]),
            arc([10.0000002, 0], center: [0, 0], way: cw)
          )
        }
        body = extrude(s, 5)",
    )
    .unwrap_err()
    .to_string();
    assert!(
        err.contains("unequal arc radii"),
        "expected unequal arc radii error, got: {err}"
    );
}

#[test]
fn compact_multiturn_helical_sibling_cut_is_exact_and_compact() {
    use std::collections::BTreeMap;
    // Issue #206: a 128-turn helical cavity imported via sibling cut must produce exact
    // Cavalieri volume, valid closed topology with 1 void, and a compact STEP export (< 3 MiB).
    let dir = std::env::temp_dir().join(format!("partup_issue_206_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    let tool_src = r#"partdown 2
part "HelixTool" {
  frame spindle = place(origin: [4, 4, 2], z: [0, 0, 1], x: [1, 0, 0])
  sketch s on place(origin: [4, 4, 2], z: [0, 0, 1], x: [1, 0, 0]) {
    c = circle(r: 0.5, center: [1.5, 0])
  }
  h = sweep(s, along: helix(pitch: 0.078125, turns: 128, about: spindle))
}
"#;
    let main_src = r#"partdown 2
part "HelixCut" {
  sketch s on xy { r = rect(8, 8, center: [4, 4]) }
  block = extrude(s, 14)
  cavity = cut(import: "b.part")
}
"#;
    std::fs::write(dir.join("b.part"), tool_src).unwrap();
    let main_path = dir.join("input.part");
    std::fs::write(&main_path, main_src).unwrap();

    let compiled =
        partup::compile_at(&parse(main_src).unwrap(), &BTreeMap::new(), &main_path).unwrap();
    let expected = 8. * 8. * 14. - PI * 0.5 * 0.5 * (128. * 0.078125);
    let m = compiled.model().measurements();
    assert_eq!(m.solids, 1);
    assert!(
        (m.volume - expected).abs() < 1e-4,
        "expected {expected:.6}, got {:.6}",
        m.volume
    );
    let step = compiled.export_step().unwrap();
    assert!(
        step.len() < 3_000_000,
        "expected compact STEP < 3 MB, got {} bytes",
        step.len()
    );
    let reread = springrep::step::read_part(step.as_bytes(), "helix_cut").unwrap();
    assert_eq!(reread.solid_ids().count(), 1);
    assert!((springrep::measure::volume(&reread) - expected).abs() < 1e-4);

    // Oblique / tilted frame multi-turn helix also conserves Cavalieri volume cleanly.
    let oblique_src = r#"partdown 2
part "ObliqueHelix" {
  frame ax = place(origin: [1, -2, 3], z: [0, 0.6, 0.8], x: [1, 0, 0])
  sketch s on place(origin: [1, -2, 3], z: [0, 0.6, 0.8], x: [1, 0, 0]) {
    c = circle(r: 0.4, center: [1.2, 0])
  }
  h = sweep(s, along: helix(pitch: 0.5, turns: 16, about: ax))
}
"#;
    let obl = partup::compile(&parse(oblique_src).unwrap(), &BTreeMap::new()).unwrap();
    let expected_obl = PI * 0.4 * 0.4 * (16. * 0.5);
    assert!((obl.model().measurements().volume - expected_obl).abs() < 1e-4);
    let obl_step = obl.export_step().unwrap();
    let obl_read = springrep::step::read_part(obl_step.as_bytes(), "oblique_helix").unwrap();
    assert!(springrep::check::check(&obl_read).is_empty());

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn compact_helix_coil_spring_rejection_cap_frames_and_sibling_cache() {
    use std::collections::BTreeMap;

    // 1. Self-intersecting multi-turn coil spring (`pitch < 2 * r` on meridian plane) must fail.
    let self_hit = r#"partdown 2
part "BadCoil" {
  frame ax = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  sketch s on xz { c = circle(r: 1, center: [4, 0]) }
  h = sweep(s, along: helix(pitch: 1, turns: 3, about: ax))
}
"#;
    assert!(
        partup::compile(&parse(self_hit).unwrap(), &BTreeMap::new()).is_err(),
        "self-intersecting coil spring must be rejected"
    );

    // 2. Valid meridian-plane coil spring (right-handed and left-handed, fractional turns):
    //    exact Pappus volume `2 * pi^2 * R * r^2 * turns`, valid B-rep, compact STEP.
    for hand in ["", ", hand: left"] {
        let coil_src = format!(
            r#"partdown 2
part "Coil" {{
  frame ax = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  sketch s on xz {{ c = circle(r: 0.5, center: [4, 0]) }}
  h = sweep(s, along: helix(pitch: 2, turns: 5.25, about: ax{hand}))
}}
"#
        );
        let compiled = partup::compile(&parse(&coil_src).unwrap(), &BTreeMap::new()).unwrap();
        let expected = 2. * PI * PI * 4. * 0.25 * 5.25;
        let vol = compiled.model().measurements().volume;
        assert!(
            (vol - expected).abs() < 1e-3,
            "coil ({hand}) volume {vol} != {expected}"
        );
        let step = compiled.export_step().unwrap();
        assert!(
            step.len() < 200_000,
            "expected compact coil STEP, got {} bytes",
            step.len()
        );
        let read = springrep::step::read_part(step.as_bytes(), "coil").unwrap();
        assert!(springrep::check::check(&read).is_empty());
    }

    // 3. Cap frame `x`-axis parity on compact helices: integer turns keep `[1, 0, 0]`,
    //    quarter turns rotate `end.x` by ±90° according to handedness.
    for (turns, hand, exp_x) in [
        ("3", "", [1., 0., 0.]),
        ("2.25", "", [0., 1., 0.]),
        ("2.25", ", hand: left", [0., -1., 0.]),
    ] {
        let src = format!(
            r#"partdown 2
part "CapParity" {{
  frame ax = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  sketch s on xy {{ c = circle(r: 0.5, center: [1.5, 0]) }}
  h = sweep(s, along: helix(pitch: 1, turns: {turns}, about: ax{hand}))
  frame fs = place(h.start, at: [0, 0])
  frame fe = place(h.end, at: [0, 0])
}}
"#
        );
        let compiled = partup::compile(&parse(&src).unwrap(), &BTreeMap::new()).unwrap();
        let fs = &compiled.model().frames["fs"];
        let fe = &compiled.model().frames["fe"];
        for i in 0..3 {
            assert!(
                (fs.x[i] - [1., 0., 0.][i]).abs() < 1e-9,
                "start.x mismatch: {:?}",
                fs.x
            );
            assert!(
                (fe.x[i] - exp_x[i]).abs() < 1e-9,
                "end.x mismatch for turns={turns}{hand}: {:?} vs {exp_x:?}",
                fe.x
            );
        }
    }

    // 4. SiblingSolids cache: same `.part` imported twice with different parameter overrides
    //    plus a 3-level nested import chain must never alias distinct parameterisations.
    let dir = std::env::temp_dir().join(format!("partup_sibling_cache_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    std::fs::write(
        dir.join("leaf.part"),
        r#"partdown 2
part "Leaf" {
  param r: length = 1 mm
  param dx: length = 0 mm
  sketch s on xy { c = circle(r: r, center: [dx, 0]) }
  pin = extrude(s, 10)
}
"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("mid.part"),
        r#"partdown 2
part "Mid" {
  param r: length = 1 mm
  param dx: length = 0 mm
  use leaf = part("leaf.part", r: r, dx: dx)
  body = import(leaf)
}
"#,
    )
    .unwrap();
    let root_src = r#"partdown 2
part "Root" {
  sketch s on xy { b = rect(10, 10) }
  plate = extrude(s, 10)
  use small = part("mid.part", r: 1 mm, dx: -2.5 mm)
  use large = part("mid.part", r: 2 mm, dx: 2.5 mm)
  c1 = cut(import: small)
  c2 = cut(import: large)
}
"#;
    let root_path = dir.join("root.part");
    std::fs::write(&root_path, root_src).unwrap();
    let compiled =
        partup::compile_at(&parse(root_src).unwrap(), &BTreeMap::new(), &root_path).unwrap();
    let expected_root = 10. * 10. * 10. - PI * (1. + 4.) * 10.;
    let vol = compiled.model().measurements().volume;
    assert!(
        (vol - expected_root).abs() < 1e-4,
        "sibling cache multi-override/3-level volume {vol} != {expected_root}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
