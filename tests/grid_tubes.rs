use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
use std::collections::BTreeMap;
use std::f64::consts::PI;
fn read(v: u8, body: &str) -> partup::Result<Brep> {
    let p = parse(&format!("partdown {v} part \"Projection\" {{ {body} }}"))?;
    let m = evaluate(&p, &Default::default())?;
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    Ok(b)
}
fn surface(b: &Brep, p: [f64; 3]) {
    let d = measure::face_at(b, Vec3::new(p[0], p[1], p[2])).unwrap().1;
    assert!(d < LINEAR, "{p:?} {d}");
}
#[test]
fn cut_direction() {
    let src = "sketch s on xy {a=rect(8,6)} stock=extrude(s,10)
 let net=plot(v,from:-1,to:1,count:3,at:plot(u,from:-1,to:1,count:4,at:[9*u,6*v,4+3*u]))
 slope=cut(surface:net,toward:[0,0,1])";
    // Height 4+x/3 averages to 4. First x moment is
    // 6 * integral(x²/3,-4,4) = 256/3.
    for (dir, h, sign) in [("1", 4., 1.), ("-1", 6., -1.)] {
        for reverse in [false, true] {
            let mut part = src.replace("0,0,1", &format!("0,0,{dir}"));
            if reverse {
                part = part.replacen("from:-1,to:1", "from:1,to:-1", 1);
            }
            let b = read(2, &part).unwrap();
            assert!((measure::volume(&b) - 48. * h).abs() < 1e-7);
            for p in [[-3., 0., 3.], [0., 0., 4.], [3., 0., 5.]] {
                surface(&b, p);
            }
            for x in [-4., 4.] {
                for y in [-3., 3.] {
                    let corner = Vec3::new(x, y, 4. + x / 3.);
                    assert!(
                        b.vertex_ids()
                            .any(|id| b.vertex(id).point.dist(corner) < LINEAR)
                    );
                }
            }
            let m = evaluate(
                &parse(&format!("partdown 2 part \"Moment\" {{ {part} }}")).unwrap(),
                &Default::default(),
            )
            .unwrap()
            .measurements();
            assert!((m.centroid[0] * m.volume - sign * 256. / 3.).abs() < 1e-7);
        }
    }
    for bad in ["0,0,0", "3,0,1", "0,1,0"] {
        assert!(read(2, &src.replace("0,0,1", bad)).is_err());
    }
    for (a, b) in [("count:4", "count:4+v"), ("9*u,6*v,4", "9*u,0,4")] {
        assert!(read(2, &src.replace(a, b)).is_err());
    }
}
#[test]
fn spatial_tube() {
    let body = "hose=tube(spline([[0,0,0],[0,0,3],[0,0,9],[0,0,12]]),d:4,wall:0.5)";
    assert!(read(2, body).is_err());
    for src in [body.to_string(), body.replace("tube(", "tube(along:")] {
        let b = read(3, &src).unwrap();
        assert!((measure::volume(&b) - 12. * PI * (4. - 2.25)).abs() < 1e-7);
        for z in [3., 9.] {
            for x in [1.5, 2.] {
                surface(&b, [x, 0., z]);
            }
        }
    }
    let b = read(
        3,
        "hose=tube(spline([[0,0,0],[1,0,5],[3,0,10],[6,0,15]]),d:2)",
    )
    .unwrap();
    // The Y vector is perpendicular to every tangent of this XZ path.
    for [x, z] in [[1., 5.], [3., 10.]] {
        for y in [-1., 1.] {
            surface(&b, [x, y, z]);
        }
    }
}
#[test]
fn fractional_coil() {
    let b=read(3,"wire=tube(along:helix(d:8,pitch:4,turns:1.25,about:place(origin:[1,2,3],z:[0,0,1],x:[1,0,0])),d:1)").unwrap();
    // One turn plus a quarter ends at +Y, five units higher.
    surface(&b, [5., 2., 3.]);
    surface(&b, [1., 6., 8.]);
    let length = 1.25 * (8. * PI).hypot(4.);
    assert!((measure::volume(&b) - length * PI / 4.).abs() < 1e-6);
}

#[test]
fn nonuniform_panel_preserves_skew_and_normal_thickness() {
    // Span vectors (12,0,16) and (3,6,4) have cross product
    // (-96,0,72). The latter has 5 mm of shear along the first.
    let grid = "let net=[[[0,0,0],[3,0,4],[12,0,16]],
        [[0.75,1.5,1],[3.75,1.5,5],[12.75,1.5,17]],
        [[3,6,4],[6,6,8],[15,6,20]]] sheet=skin(net,thick:2)";
    let b = read(2, grid).unwrap();
    assert!((measure::volume(&b) - 240.).abs() < 1e-7);
    for corner in [
        Vec3::ZERO,
        Vec3::new(12., 0., 16.),
        Vec3::new(3., 6., 4.),
        Vec3::new(15., 6., 20.),
    ] {
        for sign in [-1., 1.] {
            let vertex = corner + Vec3::new(-0.8, 0., 0.6) * sign;
            assert!(
                b.vertex_ids()
                    .any(|id| b.vertex(id).point.dist(vertex) < LINEAR)
            );
        }
    }
    for bad in [
        grid.replace("[3,0,4]", "[0,0,0]"),
        grid.replace("[3,0,4]", "[15,0,20]"),
    ] {
        assert!(read(2, &bad).is_err());
    }
}

#[test]
fn reversing_a_surface_cut_does_not_mirror_its_footprint() {
    for (direction, depth, z) in [(1, 6., 9.), (-1, 4., 1.)] {
        let b = read(
            2,
            &format!(
                "sketch s on xy {{ outline=rect(20,12) }} stock=extrude(s,10)
            let net=[[[-5,-2,4],[3,-2,4]],[[-3,2,4],[5,2,4]]]
            pocket=cut(surface:net,toward:[0,0,{direction}])"
            ),
        )
        .unwrap();
        assert!((measure::volume(&b) - (2400. - 32. * depth)).abs() < 1e-7);
        surface(&b, [4.5, 1., z]);
        surface(&b, [-4.5, -1., z]);
        assert!(measure::face_at(&b, Vec3::new(4.5, -1., z)).unwrap().1 > 0.5);
    }
}

#[test]
fn v3_skin_keeps_samples_on_one_face_and_offsets_along_the_normal() {
    // First parameter (3,0,4), second (0,1,0). The supplied surface's
    // unit normal is (-4,0,3)/5. Reversing either index changes its sign.
    for reverse in [false, true] {
        let mut rows = vec![];
        let mut samples = vec![];
        for u in [0, 1, 3, 4, 7, 8, 10] {
            let mut row = vec![];
            for v in [0, 2, 6] {
                let p = [3 * u, v, 4 * u];
                row.push(format!("{p:?}"));
                samples.push(p.map(f64::from));
            }
            rows.push(format!("[{}]", row.join(",")));
        }
        if reverse {
            rows.reverse();
        }
        let src = format!(
            "let stations=[{}] panel=skin(stations,thick:5 mm)",
            rows.join(",")
        );
        let b = read(3, &src).unwrap();
        let delta = Vec3::new(4., 0., -3.) * if reverse { -1. } else { 1. };
        for p in samples {
            surface(&b, p);
        }
        for x in [0., 30.] {
            for y in [0., 6.] {
                let corner = Vec3::new(x, y, 4. * x / 3.);
                for point in [corner, corner + delta] {
                    assert!(
                        b.vertex_ids()
                            .any(|id| b.vertex(id).point.dist(point) < LINEAR)
                    );
                }
            }
        }
        let mass = measure::mass_properties(&b);
        let centre = Vec3::new(15., 3., 20.);
        assert!(mass.centre.dist(centre + delta * 0.5) < LINEAR);
        assert!((mass.volume - 50. * 6. * 5.).abs() < LINEAR);
        let inline = format!("panel=skin([{}],thick:5 mm)", rows.join(","));
        let direct = read(3, &inline).unwrap();
        assert!(measure::mass_properties(&direct).centre.dist(mass.centre) < LINEAR);
        assert!(read(2, &inline).is_err());
        let old = read(2, &src).unwrap();
        assert!(measure::mass_properties(&old).centre.dist(centre) < LINEAR);
        assert!(read(3, &src.replace("[12, 2, 16]", "[12, 0, 16]")).is_err());
    }
}

#[test]
fn v3_open_tapers_keep_normal_thickness() {
    // The straight spans between corner centres stay 16 and 8. At height
    // z the section is a 16 by 8 core dilated by r = 4+z. Integrate
    // 128 + 48r + πr². The inner section loses sqrt(2) horizontally.
    let tray = read(
        3,
        "sketch s on xy(4) { a=rect(32,24,corner:8) }
        box=extrude(s,4,down:true,draft:45 deg)
        inset=shell(open:box.top,wall:1)",
    )
    .unwrap();
    let f = |r: f64| 128. * r + 24. * r * r + PI * r.powi(3) / 3.;
    let d = 2_f64.sqrt();
    let volume = f(8.) - f(4.) - f(8. - d) + f(5. - d);
    assert!((measure::volume(&tray) - volume).abs() < LINEAR);
    for r in [6., 6. - d] {
        surface(&tray, [8. + r, 0., 2.]);
        surface(&tray, [8. + r / d, 4. + r / d, 2.]);
    }
    surface(&tray, [0., 0., 1.]);
    // A 3:4 slope gives radial setback 5/4 of the wall length.
    // Integrate the two frusta in inches, converting only at the end.
    let pot = read(
        3,
        "sketch a on xy { disk=circle(d:1 inch) }
        sketch b on xy(1 inch) { rim=circle(d:2.5 inch) }
        pot=loft([a,b]) cup=shell(open:pot.top,wall:0.1 inch)",
    )
    .unwrap();
    let frustum = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
    let volume = (frustum(0.5, 1.25, 1.) - frustum(0.45, 1.125, 0.9)) * 25.4_f64.powi(3);
    assert!((measure::volume(&pot) - volume).abs() < LINEAR);
    for r in [0.875, 0.75] {
        surface(&pot, [0., 25.4 * r, 12.7]);
    }
    surface(&pot, [0., 0., 2.54]);
}

#[test]
fn v3_named_caps_rotate_about_the_neutral_plane() {
    let base = "sketch s on yz { p=rect(12,10,center:[0,5]) } block=extrude(s,18,both:true)";
    let design = |faces: &str| format!("{base} taper=draft({faces},angle:12 deg,from:xy(3 mm))");
    let slope = 12_f64.to_radians().tan();
    for (faces, both) in [
        ("block.start+block.end", true),
        ("block.end+block.start", true),
        ("block.end", false),
        ("block.near([9,0,3])", false),
    ] {
        let src = design(faces);
        let width = 18. - if both { 4. } else { 2. } * slope;
        for ver in [2, 3] {
            let b = read(ver, &src).unwrap();
            // Integrate the linear width over z in [0,10]. Its mean is
            // the value at z=5. Only the selected caps contribute to taper.
            assert!((measure::volume(&b) - 120. * width).abs() < LINEAR);
            for z in [0., 3., 7., 10.] {
                let half = 9. - (z - 3.) * slope;
                surface(&b, [half, 0., z]);
                surface(&b, [if both { -half } else { -9. }, 0., z]);
            }
        }
    }
    for faces in ["missing.end", "block.end+block.end", "block.sides"] {
        assert!(read(3, &design(faces)).is_err(), "{faces}");
    }
    let good = design("block.end");
    for bad in [
        good.replace("xy(3", "xz(3"),
        good.replace("yz {", "xy {"),
        good.replace("12 deg", "90 deg"),
        good.replace("12 deg", "12 mm"),
        good.replace("3 mm", "3 deg"),
    ] {
        assert!(read(3, &bad).is_err(), "{bad}");
    }
}

#[test]
fn reordered_grid_zero_bend_straight_tube_and_flexible_helix_tubes() {
    // #230: `grid(...)` accepts `center`, `count`, `step` in any order.
    for args in [
        "count: [2, 2], step: [6, 6], center: [0, 0]",
        "step: [6, 6], center: [0, 0], count: [2, 2]",
        "center: [0, 0], count: [2, 2], step: [6, 6]",
    ] {
        let p = parse(&format!(
            "partdown 2 part \"GridOrder\" {{
                sketch plan on xy {{ discs = repeat(circle(d: 2), at: grid({args})) }}
                body = extrude(plan, 2)
            }}"
        ))
        .unwrap();
        let m = evaluate(&p, &Default::default()).unwrap();
        let g = m.measurements();
        assert_eq!(g.solids, 4);
        assert!((g.volume - 8. * PI).abs() < 1e-6);
        assert!((g.bbox_min[0] - (-4.)).abs() < 1e-6 && (g.bbox_max[0] - 4.).abs() < 1e-6);
        assert!((g.bbox_min[1] - (-4.)).abs() < 1e-6 && (g.bbox_max[1] - 4.).abs() < 1e-6);
    }
    assert!(
        read(
            2,
            "sketch p on xy { d = repeat(circle(d: 2), at: grid(count: [2,2], count: [2,2], step: [6,6])) } b = extrude(p, 2)"
        )
        .is_err()
    );
    assert!(
        read(
            2,
            "sketch p on xy { d = repeat(circle(d: 2), at: grid(count: [2,2], step: [6,6])) } b = extrude(p, 2)"
        )
        .is_err()
    );
    for bad_grid in [
        "grid(center: [0,0], step: [6,6])",
        "grid(center: [0,0], count: [2,2])",
        "grid(center: [0,0], count: [2,2], step: [6,6], extra: [1,1])",
    ] {
        assert!(
            read(
                2,
                &format!("sketch p on xy {{ d = repeat(circle(d: 2), at: {bad_grid}) }} b = extrude(p, 2)")
            )
            .is_err(),
            "{bad_grid}"
        );
    }
    // Reordered `grid(...)` works inside `hole(..., at: grid(...))` too.
    let drilled = read(
        2,
        "sketch s on xy { o = rect(30, 30) }
         plate = extrude(s, 4)
         bores = hole(plate.top, at: grid(step: [10, 10], count: [2, 2], center: [0, 0]), d: 2)",
    )
    .unwrap();
    assert!((measure::volume(&drilled) - (3600. - 16. * PI)).abs() < 1e-5);

    // #221: two-point straight tube accepts `bend: 0` (and `bend: 0 mm`), matching omitted `bend`,
    // while three-point paths with `bend: 0`, negative bends, and spline tubes with `bend: 0` fail.
    let straight = read(2, "pipe = tube(along: [[0,0,0],[20,0,0]], d: 4, bend: 0)").unwrap();
    assert!((measure::volume(&straight) - 80. * PI).abs() < 1e-6);
    let straight_mm = read(
        2,
        "pipe = tube(along: [[0,0,0],[20,0,0]], d: 4, bend: 0 mm)",
    )
    .unwrap();
    assert!((measure::volume(&straight_mm) - 80. * PI).abs() < 1e-6);
    assert!(read(2, "pipe = tube(along: [[0,0,0],[20,0,0]], d: 4, bend: -1)").is_err());
    assert!(
        read(
            2,
            "pipe = tube(along: [[0,0,0],[10,0,0],[10,10,0]], d: 4, bend: 0)"
        )
        .is_err()
    );
    assert!(
        read(
            2,
            "pipe = tube(along: spline([[0,0,0],[20,0,0]]), d: 4, bend: 0)"
        )
        .is_err()
    );

    // #222: named axis (`about: x|y|z`, declared frame), `hand: left|right`, and reordered `pitch`/`turns`.
    let expected_coil_len = 2. * (12. * PI).hypot(4.);
    let expected_coil_vol = expected_coil_len * PI * 0.25;
    for (ver, body, axis_idx) in [
        (
            2,
            "coil = tube(along: helix(d: 12, pitch: 4, turns: 2, about: x), d: 1)",
            0usize,
        ),
        (
            2,
            "coil = tube(along: helix(d: 12, pitch: 4, turns: 2, about: y), d: 1)",
            1,
        ),
        (
            2,
            "coil = tube(along: helix(d: 12, pitch: 4, turns: 2, about: z), d: 1)",
            2,
        ),
        (
            2,
            "coil = tube(along: helix(d: 12, turns: 2, pitch: 4, about: place(origin: [0,0,0], z: [0,1,0], x: [1,0,0])), d: 1)",
            1,
        ),
        (
            2,
            "frame ax = place(origin: [0,0,0], z: [0,1,0], x: [1,0,0])
             coil = tube(along: helix(turns: 2, d: 12, about: ax, pitch: 4), d: 1)",
            1,
        ),
        // #223: piecewise constant pitch & turn lists (1-span, 2-span, scalar+list, list+scalar).
        (
            3,
            "coil = tube(along: helix(d: 12, pitch: [4,4], turns: [2], about: y), d: 1)",
            1,
        ),
        (
            3,
            "coil = tube(along: helix(d: 12, pitch: [4], turns: [2], about: y), d: 1)",
            1,
        ),
        (
            3,
            "coil = tube(along: helix(d: 12, pitch: 4, turns: [1,1], about: y), d: 1)",
            1,
        ),
        (
            3,
            "coil = tube(along: helix(d: 12, pitch: [4,4], turns: 2, about: y), d: 1)",
            1,
        ),
        (
            3,
            "coil = tube(along: helix(d: 12, pitch: [4,4,4], turns: [1,1], about: place(origin: [0,0,0], z: [0,1,0], x: [1,0,0])), d: 1)",
            1,
        ),
        (
            2,
            "coil = tube(along: helix(d: 12, pitch: [4,4,4], turns: [1,1], about: y), d: 1)",
            1,
        ),
    ] {
        let b = read(ver, body).unwrap();
        assert!(
            (measure::volume(&b) - expected_coil_vol).abs() < 1e-4,
            "{body}: got {}, expected {expected_coil_vol}",
            measure::volume(&b)
        );
        let bb = measure::bbox(&b);
        let (lo, hi) = match axis_idx {
            0 => (bb.min.x, bb.max.x),
            1 => (bb.min.y, bb.max.y),
            _ => (bb.min.z, bb.max.z),
        };
        assert!(
            (hi - lo - 8.).abs() < 1.2,
            "{body}: axial extent {:?}",
            (lo, hi)
        );
    }

    // Verify `hand: left` vs `hand: right` wind in opposite directions around +Z.
    // For 0.25 turns starting at (+6, 0, 0): right-handed ends at (0, +6, 1), left-handed at (0, -6, 1).
    let rh = read(
        2,
        "coil = tube(along: helix(d: 12, pitch: 4, turns: 0.25, about: z, hand: right), d: 1)",
    )
    .unwrap();
    let lh = read(
        2,
        "coil = tube(along: helix(d: 12, pitch: 4, turns: 0.25, about: z, hand: left), d: 1)",
    )
    .unwrap();
    let bb_rh = measure::bbox(&rh);
    let bb_lh = measure::bbox(&lh);
    assert!(bb_rh.max.y > 5.5 && bb_rh.min.y > -1.0, "{bb_rh:?}");
    assert!(bb_lh.min.y < -5.5 && bb_lh.max.y < 1.0, "{bb_lh:?}");

    // Helical `cut(along: helix(...))` works with named axis too.
    let grooved = read(
        2,
        "sketch s on xy { o = circle(d: 14) }
         rod = extrude(s, 10)
         groove = cut(along: helix(d: 14, pitch: 4, turns: 1.5, about: z), d: 1.5)",
    )
    .unwrap();
    assert!(measure::volume(&grooved) < 490. * PI - 5.0);

    // #222/#223 negative controls: non-explicit frame, missing/duplicate keys, empty/zero/excessive
    // turn lists, varying piecewise pitch, and mismatched list lengths.
    for bad in [
        "sketch s on xy { o = rect(10,10) } b = extrude(s, 4) frame f = place(b.top, at: [0,0]) c = tube(along: helix(d: 12, pitch: 4, turns: 1, about: f), d: 1)",
        "c = tube(along: helix(d: 12, pitch: 4, turns: 1, about: unknown), d: 1)",
        "c = tube(along: helix(pitch: 4, turns: 1), d: 1)",
        "c = tube(along: helix(d: 12, turns: 1), d: 1)",
        "c = tube(along: helix(d: 12, pitch: 4), d: 1)",
        "c = tube(along: helix(d: 12, d: 12, pitch: 4, turns: 1), d: 1)",
        "c = tube(along: helix(d: 12, pitch: [], turns: [1]), d: 1)",
        "c = tube(along: helix(d: 12, pitch: [4, 4], turns: [0, 1]), d: 1)",
        "c = tube(along: helix(d: 12, pitch: [4, 4], turns: [60, 60]), d: 1)",
    ] {
        assert!(read(3, bad).is_err(), "{bad}");
    }
    let varying = read(
        3,
        "coil = tube(along: helix(d: 12, pitch: [2, 4, 2], turns: [1, 1], about: y), d: 1)",
    )
    .unwrap_err();
    assert!(
        varying
            .to_string()
            .contains("varying piecewise helix pitch"),
        "{varying}"
    );
    let mismatched = read(
        3,
        "coil = tube(along: helix(d: 12, pitch: [4, 4, 4, 4], turns: [1, 1], about: y), d: 1)",
    )
    .unwrap_err();
    assert!(
        mismatched
            .to_string()
            .contains("incompatible piecewise helix"),
        "{mismatched}"
    );
}

#[test]
fn curved_skin_and_surface_cut_match_analytic_quadratic_graph() {
    // Analytic quadratic graph z(x, y) = 3 - (x/15)^2 sampled on a 5x5 uniform plot grid.
    // Over the 20x20 square [-10, 10]^2, integral of (3 - (x/15)^2) dx dy = 400 * (3 - 100/675).
    let expected_below = 400.0 * (3.0 - 100.0 / 675.0);
    let cut_pos = r#"
let grid1 = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [15 mm * u, 15 mm * v, 3 mm - u * u * 1 mm]))
sketch plan on xy { outline = rect(20, 20) }
base = extrude(plan, 5)
trim = cut(surface: grid1, toward: [0, 0, 1])
"#;
    let b_pos = read(3, cut_pos).unwrap();
    assert!(
        (measure::volume(&b_pos) - expected_below).abs() < 1e-5,
        "got {} vs expected {expected_below}",
        measure::volume(&b_pos)
    );
    for x in [-9.0_f64, -4.5, 0.0, 4.5, 9.0] {
        let z = 3.0 - (x / 15.0).powi(2);
        surface(&b_pos, [x, 0.0, z]);
        surface(&b_pos, [x, 6.0, z]);
    }

    // Cutting toward -Z leaves the exact complementary top volume 20*20*5 - expected_below.
    let b_neg = read(3, &cut_pos.replace("[0, 0, 1]", "[0, 0, -1]")).unwrap();
    let expected_above = 2000.0 - expected_below;
    assert!(
        (measure::volume(&b_neg) - expected_above).abs() < 1e-5,
        "got {} vs expected {expected_above}",
        measure::volume(&b_neg)
    );

    // Curved `skin(grid1, thick: 0.5 mm)` in Partdown 3 offsets strictly along +normal (inner x outer = +Z here).
    let skin_v3 = r#"
let grid1 = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [15 mm * u, 15 mm * v, 3 mm - u * u * 1 mm]))
sheet = skin(grid1, thick: 0.5 mm)
"#;
    let bs_v3 = read(3, skin_v3).unwrap();
    // Exact Steiner volume for parabolic cylinder z = 3 - (x/15)^2 (K = 0, integral kappa ds = 2 atan(2/15)
    // curving away from +Z so offsetting along +Z expands arc length by +t * kappa):
    //   V_v3 = area * t + width_y * (t^2 / 2) * (2 * atan(2/15)) = area * 0.5 + 30 * 0.25 * atan(2/15)
    //   V_v2 = symmetric [-0.25, +0.25] cancels the t^2 curvature term -> exact area * 0.5.
    let f = |x: f64| (1.0 + (2.0 * x / 225.0).powi(2)).sqrt();
    let area: f64 = (0..100)
        .map(|i| {
            let a = -15.0 + 0.3 * i as f64;
            let b = a + 0.3;
            30.0 * (b - a) / 6.0 * (f(a) + 4.0 * f(0.5 * (a + b)) + f(b))
        })
        .sum();
    let expected_v3_vol = area * 0.5 + 30.0 * 0.25 * (2.0_f64 / 15.0).atan();
    let expected_v2_vol = area * 0.5;
    assert!(
        (measure::volume(&bs_v3) - expected_v3_vol).abs() < 1e-2,
        "v3 curved skin vol {} vs exact Steiner {expected_v3_vol}",
        measure::volume(&bs_v3)
    );
    // At the apex (0, 0), normal is exact +Z so the original face lies at z = 3.0 and offset face at z = 3.5.
    surface(&bs_v3, [0.0, 0.0, 3.0]);
    surface(&bs_v3, [0.0, 0.0, 3.5]);

    // Partdown 2 centers thickness [-0.25, +0.25] across the curved surface.
    let skin_v2 = r#"
let grid1 = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [15 * u, 15 * v, 3 mm - u * u * 1 mm]))
sheet = skin(grid1, thick: 0.5)
"#;
    let bs_v2 = read(2, skin_v2).unwrap();
    surface(&bs_v2, [0.0, 0.0, 2.75]);
    surface(&bs_v2, [0.0, 0.0, 3.25]);
    assert!(
        (measure::volume(&bs_v2) - expected_v2_vol).abs() < 1e-2,
        "v2 curved skin vol {} vs exact Steiner {expected_v2_vol}",
        measure::volume(&bs_v2)
    );

    // Reversed grid orientation (`from: 1, to: -1`) on curved `cut(surface: ...)` produces identical volume.
    let rev_cut = cut_pos.replacen("from: -1, to: 1", "from: 1, to: -1", 1);
    let b_rev = read(3, &rev_cut).unwrap();
    assert!((measure::volume(&b_rev) - expected_below).abs() < 1e-5);

    // Non-Z oblique `toward: [0, 1, 2]` on a curved surface cut over the 20x20x5 block.
    let oblique = read(3, &cut_pos.replace("[0, 0, 1]", "[0, 1, 2]")).unwrap();
    assert!(measure::volume(&oblique) > 800.0 && measure::volume(&oblique) < 1500.0);

    // Partial curved pocket (surface narrower than stock: [-6, 6]^2 inside 20x20x5 block).
    // Integral of (5 - (3 - (x/6)^2)) over [-6, 6]^2 = 12 * integral_{-6}^6 (2 + (x/6)^2) dx = 12 * (24 + 4) = 336.
    let partial_pocket = r#"
let grid1 = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [6 mm * u, 6 mm * v, 3 mm - u * u * 1 mm]))
sketch plan on xy { outline = rect(20, 20) }
base = extrude(plan, 5)
pocket = cut(surface: grid1, toward: [0, 0, 1])
"#;
    let b_partial = read(3, partial_pocket).unwrap();
    assert!(
        (measure::volume(&b_partial) - (2000.0 - 336.0)).abs() < 1e-4,
        "partial curved pocket {} vs 1664.0",
        measure::volume(&b_partial)
    );

    // Subtractive curved `cut(skin: grid1, thick: 0.5 mm)` through a 10x10x5 block.
    let skin_cut = r#"
let grid1 = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [15 mm * u, 15 mm * v, 3 mm - u * u * 1 mm]))
sketch plan on xy { outline = rect(10, 10) }
base = extrude(plan, 5)
slot = cut(skin: grid1, thick: 0.5 mm)
"#;
    let slot_model = evaluate(
        &parse(&format!("partdown 3 part \"Slot\" {{ {skin_cut} }}")).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let slot_brep = step::read_part(export_step(&slot_model).unwrap().as_bytes(), "slot").unwrap();
    assert!(check::check(&slot_brep).is_empty());
    assert_eq!(slot_brep.solid_ids().count(), 2);
    assert!(measure::volume(&slot_brep) < 500.0 - 45.0 && measure::volume(&slot_brep) > 440.0);

    // Strongly non-uniform spacing (1:3 ratio with out-of-plane bump) exercises averaged_chord_params fallback.
    let nonuniform_curved = r#"
let net = [
  [[0 mm, 0 mm, 0 mm], [3 mm, 0 mm, 4 mm], [12 mm, 0 mm, 16 mm]],
  [[0.75 mm, 1.5 mm, 1 mm], [3.75 mm, 1.5 mm, 5 mm], [12.75 mm, 1.5 mm, 17 mm]],
  [[3 mm, 6 mm, 4 mm], [6 mm, 6 mm, 8.2 mm], [15 mm, 6 mm, 20 mm]]
]
sheet = skin(net, thick: 1 mm)
"#;
    let b_nonu = read(3, nonuniform_curved).unwrap();
    assert!((measure::volume(&b_nonu) - 120.0).abs() < 2.0);

    // IncrementalCache reuse & invalidation on CurvedSurfaceCut.
    let mut cache = partup::IncrementalCache::default();
    let ast1 = parse(&format!("partdown 3 part \"Cache\" {{ {cut_pos} }}")).unwrap();
    let ast2 = parse(&format!(
        "partdown 3 part \"Cache\" {{ {} }}",
        cut_pos.replace("3 mm - u * u * 1 mm", "3.5 mm - u * u * 1 mm")
    ))
    .unwrap();
    let c1 = cache.compile(&ast1, &Default::default()).unwrap();
    let c1_again = cache.compile(&ast1, &Default::default()).unwrap();
    let c2 = cache.compile(&ast2, &Default::default()).unwrap();
    assert!(
        (c1.model().measurements().volume - c1_again.model().measurements().volume).abs() < 1e-9
    );
    assert!(
        (c2.model().measurements().volume - c1.model().measurements().volume - 200.0).abs() < 1e-4
    );

    // Negative controls: curved surface cut turning vertical/overhanging against `toward` must fail.
    let tangent_cut = r#"
let grid1 = plot(v, from: -1, to: 1, count: 5, at: plot(u, from: -1, to: 1, count: 5, at: [15 mm * u, 15 mm * v, 3 mm - u * u * 1 mm]))
sketch plan on xy { outline = rect(20, 20) }
base = extrude(plan, 5)
trim = cut(surface: grid1, toward: [1, 0, 0])
"#;
    assert!(read(3, tangent_cut).is_err());
}

#[test]
fn partdown2_spline_tube_uses_natural_cubic_end_caps() {
    // Independent 5-station control from #261.
    let src = r#"partdown 2
part "Wire" {
  wire = tube(along: spline([[0,0,0],[8,0,0],[18,2,0],[24,2,0],[30,1,0]]), d: 1)
}
"#;
    let model = evaluate(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
    let step_text = export_step(&model).unwrap();
    let solid = step::read_part(step_text.as_bytes(), "check").unwrap();
    assert!(check::check(&solid).is_empty());

    let mut start_axis: Option<Vec3> = None;
    let mut end_axis: Option<Vec3> = None;
    for fid in solid.face_ids() {
        if let springrep::geom::Surface::Plane(p) = &solid.face(fid).surface {
            let n = if p.frame.z.x < 0.0 {
                -p.frame.z
            } else {
                p.frame.z
            };
            if p.frame.origin.dist(Vec3::new(0., 0., 0.)) < 1e-4 {
                start_axis = Some(n);
            } else if p.frame.origin.dist(Vec3::new(30., 1., 0.)) < 1e-4 {
                end_axis = Some(n);
            }
        }
    }
    let start_n = start_axis.expect("missing start planar cap");
    let end_n = end_axis.expect("missing end planar cap");
    assert!(
        start_n.dist(Vec3::new(0.99823332, -0.05941590, 0.)) < 1e-6,
        "unexpected start cap axis: {start_n:?}"
    );
    assert!(
        end_n.dist(Vec3::new(0.98093087, -0.19435696, 0.)) < 1e-6,
        "unexpected end cap axis: {end_n:?}"
    );

    // 2-station spatial spline sweeps cleanly as an exact straight cylinder.
    let straight_src = r#"partdown 2
part "StraightWire" {
  wire = tube(along: spline([[0,0,0],[0,0,10]]), d: 2)
}
"#;
    let m_straight = evaluate(&parse(straight_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_straight =
        step::read_part(export_step(&m_straight).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_straight).is_empty());
    assert!((measure::volume(&b_straight) - 10.0 * PI).abs() < 1e-5);
}

#[test]
fn inline_indexed_scalar_sizes_in_fillet_and_chamfer() {
    // #260: inline `[a, b][style]` (and 3+ elements, let-bound edge aliases, angle chamfers,
    // and run_on: false) must match literal scalar controls while preserving two-distance
    // chamfer and variable-radius fillet grammars.
    for op in ["fillet", "chamfer"] {
        for (style, expected_r) in [(0.0, 1.0), (1.0, 2.0)] {
            let inline_src = format!(
                r#"partdown 2
part "Size selector" {{
  param style: count = 0 in 0..1 "Style"
  sketch plan on xy {{ outline = rect(10, 20) }}
  block = extrude(plan, 30)
  finish = {op}(edges(block.top, block.sides), [1, 2][style])
}}
"#
            );
            let literal_src = format!(
                r#"partdown 2
part "Size selector" {{
  param style: count = 0 in 0..1 "Style"
  sketch plan on xy {{ outline = rect(10, 20) }}
  block = extrude(plan, 30)
  finish = {op}(edges(block.top, block.sides), {expected_r})
}}
"#
            );
            let mut ov = BTreeMap::new();
            ov.insert("style".into(), style);
            let m_inline = evaluate(&parse(&inline_src).unwrap(), &ov).unwrap();
            let m_lit = evaluate(&parse(&literal_src).unwrap(), &ov).unwrap();
            assert_eq!(
                export_step(&m_inline).unwrap(),
                export_step(&m_lit).unwrap(),
                "{op} style={style} inline indexed size must match literal STEP"
            );
        }
    }

    // 3-element indexed list + angle chamfer + let-bound edge alias + run_on: false + arithmetic.
    let multi_src = r#"partdown 2
part "Extended indexed" {
  param style: count = 2 in 0..2
  sketch plan on xy { outline = rect(20, 20) }
  block = extrude(plan, 20)
  let top_e = edges(block.top)
  c = chamfer(top_e, [0.5, 1, 2][style], angle: 30 deg, along: block.top)
  f = fillet(edges(near: [10, 10, 10]), [0.5, 1, 1.5][style], run_on: false)
  g = fillet(edges(block.bottom), [0.25, 0.5, 0.75][style] + 0.25)
}
"#;
    let model = evaluate(&parse(multi_src).unwrap(), &BTreeMap::new()).unwrap();
    let step_text = export_step(&model).unwrap();
    let solid = step::read_part(step_text.as_bytes(), "check").unwrap();
    assert!(check::check(&solid).is_empty());

    // Two-distance chamfer and variable-radius fillet remain unaffected.
    let pair_src = r#"partdown 2
part "TwoDist" {
  sketch plan on xy { outline = rect(20, 20) }
  block = extrude(plan, 20)
  c = chamfer(edges(block.top), [1, 3], along: block.top)
}
"#;
    let m_pair = evaluate(&parse(pair_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_pair = step::read_part(export_step(&m_pair).unwrap().as_bytes(), "check").unwrap();
    assert!(measure::volume(&b_pair) < 8000.0);

    // 1-element indexed list, nested indexed list, 65-element indexed list (>64 variable fillet
    // limit), and Partdown 3 unit-bearing indexed size.
    let sixty_five = vec!["2"; 65].join(", ");
    let edge_cases_src = format!(
        r#"partdown 2
part "IndexedEdgeCases" {{
  param s: count = 0 in 0..1
  param t: count = 1 in 0..1
  sketch plan on xy {{ outline = rect(20, 20) }}
  block = extrude(plan, 20)
  f2 = fillet(edges(near: [10, 10, 10]), [{sixty_five}][64], run_on: false)
  f1 = fillet(edges(block.top), [0.5][0])
  c1 = chamfer(edges(block.bottom), [[0.25, 0.5][s], 0.75][t])
}}
"#
    );
    let m_edge = evaluate(&parse(&edge_cases_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_edge = step::read_part(export_step(&m_edge).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_edge).is_empty());

    let v3_src = r#"partdown 3
part "IndexedV3" {
  param idx: count = 1 in 0..1
  sketch plan on xy { outline = rect(2 inch, 2 inch) }
  block = extrude(plan, 1 inch)
  f = fillet(edges(block.top), [0.1 inch, 0.2 inch][idx])
}
"#;
    let m_v3 = evaluate(&parse(v3_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_v3 = step::read_part(export_step(&m_v3).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_v3).is_empty());

    // Malformed non-indexed lists continue to fail cleanly at parse time.
    for bad in [
        r#"partdown 2 part "Bad1" { sketch s on xy { r = rect(10,10) } b = extrude(s,10) f = fillet(edges(b.top), [1, 2]) }"#,
        r#"partdown 2 part "Bad2" { sketch s on xy { r = rect(10,10) } b = extrude(s,10) f = fillet(edges(b.top), [1]) }"#,
        r#"partdown 2 part "Bad3" { sketch s on xy { r = rect(10,10) } b = extrude(s,10) c = chamfer(edges(b.top), [1, 2, 3], along: b.top) }"#,
    ] {
        assert!(parse(bad).is_err(), "expected syntax error for {bad}");
    }
}

#[test]
fn closed_circular_rim_variable_fillet_boundary() {
    // #259: Closed circular rim with equal radii succeeds as a constant-radius torus,
    // while unequal radii report unsupported piecewise arc blend.
    let rim_equal = r#"partdown 2
part "Rim" {
  stock = tube(along: [[0,0,0],[0,0,10]], d: 12)
  finish = fillet(edges(near: [6,0,10]), [1,1], at: [[0,6,10],[-6,0,10]])
}
"#;
    let m_rim = evaluate(&parse(rim_equal).unwrap(), &BTreeMap::new()).unwrap();
    let rim_step = export_step(&m_rim).unwrap();
    assert!(rim_step.contains("TOROIDAL_SURFACE"));

    let rim_unequal = r#"partdown 2
part "Rim" {
  stock = tube(along: [[0,0,0],[0,0,10]], d: 12)
  finish = fillet(edges(near: [6,0,10]), [1,2], at: [[0,6,10],[-6,0,10]])
}
"#;
    let err = evaluate(&parse(rim_unequal).unwrap(), &BTreeMap::new()).unwrap_err();
    assert!(
        err.to_string().contains("piecewise fillet"),
        "unexpected error: {err}"
    );
}

#[test]
fn section_sweep_along_spatial_spline() {
    // #264 straight 4-station control: 2 x 1 section along +Z from z=0 to z=12 -> exact 24 mm^3
    // analytic prism (all 6 faces are analytic planes).
    let straight_rect = r#"partdown 2
part "Rail" {
  sketch profile on xy { outline = rect(2, 1) }
  track = sweep(profile, along: spline([[0,0,0],[0,0,3],[0,0,7],[0,0,12]]))
}
"#;
    let m = evaluate(&parse(straight_rect).unwrap(), &BTreeMap::new()).unwrap();
    let step_text = export_step(&m).unwrap();
    let solid = step::read_part(step_text.as_bytes(), "check").unwrap();
    assert!(check::check(&solid).is_empty());
    assert!((measure::volume(&solid) - 24.0).abs() < 1e-6);
    assert_eq!(solid.face_ids().count(), 6);
    assert!(
        solid
            .face_ids()
            .all(|fid| matches!(solid.face(fid).surface, springrep::geom::Surface::Plane(_)))
    );
    let bb = measure::bbox(&solid);
    assert!(
        bb.min.dist(Vec3::new(-1.0, -0.5, 0.0)) < 1e-6,
        "lo={:?}",
        bb.min
    );
    assert!(
        bb.max.dist(Vec3::new(1.0, 0.5, 12.0)) < 1e-6,
        "hi={:?}",
        bb.max
    );

    // Straight reversed spline (-Z) also lowers to an exact analytic prism, keeping analytic
    // planar walls and working cardinal side/cap selectors.
    let rev_src = r#"partdown 2
part "RevRail" {
  sketch profile on xy { outline = rect(2, 1) }
  track = sweep(profile, along: spline([[0,0,0],[0,0,-4],[0,0,-12]]))
}
"#;
    let m_rev = evaluate(&parse(rev_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_rev = step::read_part(export_step(&m_rev).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_rev).is_empty());
    assert!((measure::volume(&b_rev) - 24.0).abs() < 1e-6);
    assert_eq!(b_rev.face_ids().count(), 6);
    assert!(
        b_rev
            .face_ids()
            .all(|fid| matches!(b_rev.face(fid).surface, springrep::geom::Surface::Plane(_)))
    );
    let rbb = measure::bbox(&b_rev);
    assert!(
        rbb.min.dist(Vec3::new(-1.0, -0.5, -12.0)) < 1e-6,
        "rlo={:?}",
        rbb.min
    );
    assert!(
        rbb.max.dist(Vec3::new(1.0, 0.5, 0.0)) < 1e-6,
        "rhi={:?}",
        rbb.max
    );

    // Downstream cap and cardinal side selectors work on -Z straight normal spline prisms.
    let rev_finish = r#"partdown 2
part "RevRailFinished" {
  sketch profile on xy { outline = rect(4, 4) }
  track = sweep(profile, along: spline([[0,0,0],[0,0,-4],[0,0,-12]]))
  f1 = fillet(edges(track.start), 0.3)
  f2 = fillet(edges(track.left, track.end), 0.2)
}
"#;
    let m_rf = evaluate(&parse(rev_finish).unwrap(), &BTreeMap::new()).unwrap();
    let b_rf = step::read_part(export_step(&m_rf).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_rf).is_empty());

    // Offset principal sketch (`on xy(5)`) with in-plane offset spline start.
    let offset_xy = r#"partdown 2
part "OffsetXY" {
  sketch profile on xy(5) { outline = rect(2, 1, center: [4, 0]) }
  track = sweep(profile, along: spline([[4, 0, 5], [4, 0, 15]]))
}
"#;
    let m_oxy = evaluate(&parse(offset_xy).unwrap(), &BTreeMap::new()).unwrap();
    let b_oxy = step::read_part(export_step(&m_oxy).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_oxy).is_empty());
    assert!((measure::volume(&b_oxy) - 20.0).abs() < 1e-6);
    let obb = measure::bbox(&b_oxy);
    assert!(
        obb.min.dist(Vec3::new(3.0, -0.5, 5.0)) < 1e-6,
        "olo={:?}",
        obb.min
    );
    assert!(
        obb.max.dist(Vec3::new(5.0, 0.5, 15.0)) < 1e-6,
        "ohi={:?}",
        obb.max
    );

    // 2-station spline with polygon outline on placed frame preserves exact prism volume.
    let poly_src = r#"partdown 2
part "PolyRail" {
  sketch profile on place(origin: [10, 0, 5], z: [1, 0, 0], x: [0, 1, 0]) {
    s = polygon([[2, 0], [5, 0], [5, 2], [2, 2]])
  }
  track = sweep(profile, along: spline([[10, 0, 5], [20, 0, 5]]))
}
"#;
    let m_poly = evaluate(&parse(poly_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_poly = step::read_part(export_step(&m_poly).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_poly).is_empty());
    assert!((measure::volume(&b_poly) - 60.0).abs() < 1e-5);
    let pbb = measure::bbox(&b_poly);
    assert!(
        pbb.min.dist(Vec3::new(10.0, 2.0, 5.0)) < 1e-5,
        "plo={:?}",
        pbb.min
    );
    assert!(
        pbb.max.dist(Vec3::new(20.0, 5.0, 7.0)) < 1e-5,
        "phi={:?}",
        pbb.max
    );

    // Curved spatial spline with an offset rounded polygon on a placed frame (~150.6 mm^3).
    let curved_src = r#"partdown 2
part "CurvedTrack" {
  sketch rail on place(origin: [0, 0, 20], z: [1, 0, 0], x: [0, 1, 0]) {
    s = polygon([[4, 0], [6, 0], [6, 2], [4, 2]], corner: 0.3)
  }
  beam = sweep(rail, along: spline([[0, 0, 20], [10, 0, 20], [20, 0, 18], [28, 0, 12], [32, 0, 4]]))
}
"#;
    let m_curv = evaluate(&parse(curved_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_curv = step::read_part(export_step(&m_curv).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_curv).is_empty());
    let v_curv = measure::volume(&b_curv);
    assert!(v_curv > 140.0 && v_curv < 165.0, "v_curv={v_curv}");

    // Curved hollow section (exercises multi-loop profile through `along_curve_with` fitted path)
    // plus curved ellipse and spline-edged profiles.
    let hollow_curved = r#"partdown 3
part "HollowCurved" {
  sketch sec on xy { p = rect(6, 4) - rect(2, 2) }
  beam = sweep(sec, along: spline([[0, 0, 0], [0, 0, 8], [3, 0, 16], [8, 0, 24]]))
}
"#;
    let m_hc = evaluate(&parse(hollow_curved).unwrap(), &BTreeMap::new()).unwrap();
    let b_hc = step::read_part(export_step(&m_hc).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_hc).is_empty());
    assert!(measure::volume(&b_hc) > 450.0 && measure::volume(&b_hc) < 600.0);

    let ellipse_curved = r#"partdown 2
part "EllipseCurved" {
  sketch sec on xy { e = ellipse(4, 2) }
  beam = sweep(sec, along: spline([[0, 0, 0], [0, 0, 6], [2, 0, 12]]))
}
"#;
    let m_ec = evaluate(&parse(ellipse_curved).unwrap(), &BTreeMap::new()).unwrap();
    let b_ec = step::read_part(export_step(&m_ec).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_ec).is_empty());

    // Twin offset curved spline rails bridged by a cross-rung union into one manifold solid.
    let twin_src = r#"partdown 2
part "TwinRails" {
  sketch left_sec on place(origin: [0, 0, 20], z: [1, 0, 0], x: [0, 1, 0]) {
    s = polygon([[4, 0], [6, 0], [6, 2], [4, 2]])
  }
  left_rail = sweep(left_sec, along: spline([[0, 0, 20], [10, 0, 20], [20, 0, 18], [28, 0, 12]]))
  sketch right_sec on place(origin: [0, 0, 20], z: [1, 0, 0], x: [0, 1, 0]) {
    s = polygon([[-6, 0], [-4, 0], [-4, 2], [-6, 2]])
  }
  right_rail = sweep(right_sec, along: spline([[0, 0, 20], [10, 0, 20], [20, 0, 18], [28, 0, 12]]))
  sketch rung_sec on place(origin: [4, 0, 20], z: [1, 0, 0], x: [0, 1, 0]) {
    r = rect(11, 1.5, center: [0, 1])
  }
  rung = extrude(rung_sec, 2)
}
"#;
    let m_twin = evaluate(&parse(twin_src).unwrap(), &BTreeMap::new()).unwrap();
    let b_twin = step::read_part(export_step(&m_twin).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b_twin).is_empty());
    assert_eq!(b_twin.solid_ids().count(), 1);

    // IncrementalCache distinguishes polyline `Motion::Path { spline: false }` from `spline: true`.
    let mut cache = partup::IncrementalCache::default();
    let poly_path = r#"partdown 2
part "CacheKey" {
  sketch p on xy { r = rect(2, 1) }
  track = sweep(p, along: [[0,0,0],[0,0,6],[4,0,12]], bend: 0)
}
"#;
    let spline_path = r#"partdown 2
part "CacheKey" {
  sketch p on xy { r = rect(2, 1) }
  track = sweep(p, along: spline([[0,0,0],[0,0,6],[4,0,12]]))
}
"#;
    let c1 = cache
        .compile(&parse(poly_path).unwrap(), &BTreeMap::new())
        .unwrap();
    assert_eq!(cache.last_stats().reused_steps, 0);
    let c2 = cache
        .compile(&parse(spline_path).unwrap(), &BTreeMap::new())
        .unwrap();
    assert_eq!(cache.last_stats().reused_steps, 0);
    assert_ne!(
        export_step(c1.model()).unwrap(),
        export_step(c2.model()).unwrap(),
        "polyline and spline path sweeps must not collide in IncrementalCache"
    );

    // Parse-time negative controls: wall disallowed on sweep, empty spline, >256 stations,
    // and Partdown 3 positional sweep without `along:`.
    let too_many = (0..257)
        .map(|i| format!("[0,0,{i}]"))
        .collect::<Vec<_>>()
        .join(",");
    for bad_syntax in [
        r#"partdown 2 part "Wall" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[0,0,10]]), wall: 1) }"#.to_string(),
        r#"partdown 2 part "Empty" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([])) }"#.to_string(),
        format!(r#"partdown 2 part "Many" {{ sketch p on xy {{ r = rect(2,1) }} t = sweep(p, along: spline([{too_many}])) }}"#),
        r#"partdown 3 part "Pos" { sketch p on xy { r = rect(2,1) } t = sweep(p, spline([[0,0,0],[0,0,10]])) }"#.to_string(),
    ] {
        assert!(parse(&bad_syntax).is_err(), "expected parse error for {bad_syntax}");
    }

    // Eval/kernel negative controls: bend: 0 or bend: 1 disallowed, single station, path starting
    // off sketch plane, path tangent inside sketch plane, duplicate stations, collinear
    // self-reversals (both sweep and tube), multi-island sketch, and `track.side(...)`.
    for bad in [
        r#"partdown 2 part "BadBend0" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[0,0,10]]), bend: 0) }"#,
        r#"partdown 2 part "BadBend1" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[0,0,10]]), bend: 1) }"#,
        r#"partdown 2 part "OnePt" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0]])) }"#,
        r#"partdown 2 part "OffPlane" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,1],[0,0,10]])) }"#,
        r#"partdown 2 part "InPlane" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[5,0,0],[10,0,0]])) }"#,
        r#"partdown 2 part "DupPt" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[0,0,0],[0,0,10]])) }"#,
        r#"partdown 2 part "RevSweep" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[0,0,10],[0,0,5]])) }"#,
        r#"partdown 2 part "RevTube" { t = tube(along: spline([[0,0,0],[0,0,10],[0,0,5]]), d: 2) }"#,
        r#"partdown 2 part "TwoIslands" { sketch p on xy { a = rect(2,1) b = rect(2,1,center:[5,0]) } t = sweep(p, along: spline([[0,0,0],[0,0,10]])) }"#,
        r#"partdown 2 part "SideSel" { sketch p on xy { r = rect(2,1) } t = sweep(p, along: spline([[0,0,0],[0,0,10]])) f = fillet(edges(t.side(r.top)), 0.1) }"#,
    ] {
        let parsed = parse(bad).unwrap();
        assert!(
            evaluate(&parsed, &BTreeMap::new()).is_err(),
            "expected error for {bad}"
        );
    }
}
