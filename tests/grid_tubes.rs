use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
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
    for (a, b) in [
        ("4+3*u", "4+3*u*u"),
        ("count:4", "count:4+v"),
        ("9*u,6*v,4", "9*u,0,4"),
    ] {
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
        grid.replace("[6,6,8]", "[9,6,12]"),
        grid.replace("[6,6,8]", "[6,6,8.01]"),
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
        assert!(read(3, &src.replace("[12, 2, 16]", "[12, 2, 17]")).is_err());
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
