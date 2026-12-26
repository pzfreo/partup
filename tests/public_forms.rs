mod common;
use partup::{Model, evaluate, parse};
use std::{collections::BTreeMap, f64::consts::PI, path::Path};

fn model(body: &str) -> Model {
    let part = parse(&format!("partdown 2 part \"Probe\" {{ {body} }}")).unwrap();
    evaluate(&part, &Default::default()).unwrap()
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn verify_step(model: &Model, solids: usize, volume: f64) {
    let step = partup::export_step(model).unwrap();
    let read = springrep::step::read(step.as_bytes(), "probe").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), solids);
    assert!(springrep::check::check(&read.brep).is_empty());
    close(springrep::measure::volume(&read.brep), volume);
}
#[test]
fn late_parameter_and_scalar_formula() {
    let part = parse(
        r#"partdown 2 part "Spindle" {
        let extra = 1mm
        let grow = formula(n, is: n + extra)
        sketch p on xy { disk = offset(circle(r: 4), -1) }
        param h: length = 3 in 2..6
        rod = extrude(p, height: grow(h))
    }"#,
    )
    .unwrap();
    let run = |h| evaluate(&part, &BTreeMap::from([("h".into(), h)]));
    close(run(4.).unwrap().measurements().volume, 45. * PI);
    assert!(run(7.).is_err());
}
#[test]
fn blind_cut_and_boss_on_back_floor() {
    let m = model(
        "sketch p on xy { a = rect(20,16) } stock = extrude(p,10)
        sketch q on stock.back { b = rect(4,4,center:[0,5]) }
        pocket = cut(q,depth:3)
        sketch s on pocket.floor { c = circle(r:1,center:[0,5]) }
        boss = extrude(s,2)",
    );
    let v = 3200. - 48. + 2. * PI;
    close(m.measurements().volume, v);
    verify_step(&m, 1, v);
    close(
        m.measurements().centroid[1],
        (-48. * 6.5 + 2. * PI * 6.) / v,
    );
    assert_eq!(m.measurements().solids, 1);
}
#[test]
fn oblique_through_cut_spans_mixed_sign_extrema() {
    let m = model(
        "sketch p on xy { a = rect(20,20) } stock = extrude(p,4)
        sketch q on place(origin:[0,0,2],z:[-0.6,0,0.8],x:[0,1,0]) { b = circle(r:1) }
        bore = cut(q)",
    );
    close(m.measurements().volume, 1600. - PI * 4. / 0.8);
    verify_step(&m, 1, 1600. - PI * 4. / 0.8);
}
#[test]
fn patterns_repeat_the_tool_and_preserve_cut_polarity() {
    let m = model(
        "sketch p on xy { a = rect(24,24) } stock = extrude(p,5)
        sketch q on stock.top { b = circle(r:1,center:[6,0]) }
        hole1 = cut(q,depth:2)
        row = repeat(hole1,count:3,by:[0,3,0])
        other = mirror(hole1 + row,across:yz)",
    );
    close(m.measurements().volume, 2880. - 12. * PI);
    close(m.measurements().centroid[0], 0.);
    let m = model(
        "sketch p on xy { a = circle(r:1,center:[5,0]) }
        rod = extrude(p,3) more = spin(rod,count:3,step:90 deg,about:z)",
    );
    close(m.measurements().centroid[1], 5. / 3.);
    close(m.measurements().volume, 9. * PI);
}
#[test]
fn tube_volume_and_wire_length() {
    let m = model("pipe = tube(along:[[1,2,0],[1,2,7]],d:6,wall:1)");
    close(m.measurements().volume, 7. * PI * (9. - 4.));
    let m = model(
        "wire = tube(along:helix(d:10,pitch:4,turns:2,about:place(origin:[1,2,3],z:[1,0,0],x:[0,1,0])),d:1)",
    );
    let length = 2. * (10. * PI).hypot(4.);
    close(m.measurements().volume, PI * length / 4.);
}
#[test]
fn directed_side_chamfer() {
    let m = model(
        "sketch p on xy { a = rect(12,8) } stock = extrude(p,6)
        bevel = chamfer(edges(stock.right,stock.sides),1)",
    );
    close(m.measurements().volume, 576. - 2. * 6. / 2.);
}
#[test]
fn assembly_parameters_propagate() {
    let a = partup::compile_assembly_with(
        r#"partdown 2 assembly "Pair" {
        param width: length = 4 in 3..10
        let half = width/2
        use base = part("link.part",span:width)
        use arm = part("link.part",span:half,mirror:yz)
        joint hinge = revolute(base.tip,arm.pivot,same_way:true,at:90 deg)
    }"#,
        Path::new("examples/pair.asm"),
        &BTreeMap::from([("width".into(), 8.)]),
    )
    .unwrap();
    close(a.measurements.volume, 24.);
    assert_eq!(a.parameters[0].value, 8.);
}
#[test]
fn tapered_pull_starts_at_sketch_in_either_direction() {
    for down in [false, true] {
        let m = model(&format!(
            "sketch p on xy {{ a = circle(r:6) }} cone = extrude(p,3,down:{down},draft:45 deg)"
        ));
        close(m.measurements().volume, PI * (36. + 18. + 9.));
        verify_step(&m, 1, PI * (36. + 18. + 9.));
        close(
            m.measurements().centroid[2],
            if down {
                -1.1785714285714286
            } else {
                1.1785714285714286
            },
        );
    }
}
#[test]
fn spun_frames_and_local_joint_offset() {
    let m = model(
        "sketch p on xy { a = circle(r:6) } disk = extrude(p,1)
        frame seats = spin(place(origin:[2,0,1],z:[0,0,1],x:[1,0,0]),count:4,about:z)",
    );
    let s = &m.frame_sets["seats"];
    assert_eq!(s.len(), 4);
    close(s[1].origin[1], 2.);
    close(s[1].x[1], 1.);
    let a = partup::compile_assembly(
        r#"partdown 2 assembly "Offset" {
        use arm = part("link.part")
        frame mount = place(origin:[5,6,7],z:[0,0,1],x:[0,1,0])
        joint seat = fixed(mount,arm.pivot,same_way:true,offset_a:place(origin:[3,0,1],z:[0,0,1]))
    }"#,
        Path::new("examples/pair.asm"),
    )
    .unwrap();
    assert_eq!(a.frames["arm.pivot"].origin, [5., 9., 8.]);
}
#[test]
fn plotted_stroke_and_metadata() {
    let m = model(
        r#"mass 2 kg com [0,1,2]
        made by print(supports:true) as "Mock", material "Resin" (density: 1.2 g/cm3)
        let pts=plot(i,from:0,to:1,count:2,at:[i*8,0])
        sketch p on xy { a=stroke(pts,width:2) }
        bar=extrude(p,3)"#,
    );
    close(m.measurements().volume, (16. + PI) * 3.);
    assert_eq!(m.metadata.center_of_mass_mm, Some([0., 1., 2.]));
    let route = &m.metadata.routes[0];
    assert_eq!(route.steps[0].supports, Some(true));
    close(
        route.material.as_ref().unwrap().density_g_mm3.unwrap(),
        0.0012,
    );
}
#[test]
fn center_of_mass_defers_evaluation_to_eval_layer() {
    let src = r#"partdown 2 part "Balanced" {
        param cx: length = 5 mm
        com [cx, 1 mm, 2 mm]
        sketch p on xy { a = rect(10, 10) }
        body = extrude(p, 4)
    }"#;
    partup::check_preamble(src).unwrap();
    let parsed = partup::parse(src).unwrap();
    assert!(parsed.center_of_mass.is_some());
    assert_eq!(parsed.metadata.center_of_mass_mm, None);
    let evaluated = partup::evaluate(&parsed, &Default::default()).unwrap();
    assert_eq!(evaluated.metadata.center_of_mass_mm, Some([5., 1., 2.]));

    let overridden = partup::evaluate(&parsed, &BTreeMap::from([("cx".into(), 9.)])).unwrap();
    assert_eq!(overridden.metadata.center_of_mass_mm, Some([9., 1., 2.]));

    let bad_unit = src.replace("1 mm", "1 deg");
    let bad_parsed = partup::parse(&bad_unit).unwrap();
    assert!(partup::check_preamble(&bad_unit).is_err());
    assert!(partup::evaluate(&bad_parsed, &Default::default()).is_err());

    let late_com = r#"partdown 2 part "LateCom" {
        sketch p on xy { a = rect(10, 10) }
        body = extrude(p, 4)
        let cz = 3 mm
        com [1 mm, 2 mm, cz]
    }"#;
    let late_eval =
        partup::evaluate(&partup::parse(late_com).unwrap(), &Default::default()).unwrap();
    assert_eq!(late_eval.metadata.center_of_mass_mm, Some([1., 2., 3.]));

    let duplicate = src.replace(
        "com [cx, 1 mm, 2 mm]",
        "com [cx, 1 mm, 2 mm]\n        com [0, 0, 0]",
    );
    assert!(partup::parse(&duplicate).is_err());

    let split_duplicate = src.replace(
        "body = extrude(p, 4)",
        "body = extrude(p, 4)\n        com [0, 0, 0]",
    );
    assert!(partup::parse(&split_duplicate).is_err());
}
#[test]
fn paired_coordinates_and_size_constraints() {
    let text = r#"partdown 2 part "Board" {
        let end = formula(n, is: [n*2,0])
        let pts = [[-4,0],end(2)]
        let anchor = [1,2,3]
        sketch p on xy { a=rect(14,8) }
        slab=extrude(p,3)
        holes=hole(slab.top,at:pts,d:2)
        frame exits=axis(holes,at:slab.bottom)
        frame origin=place(origin:anchor,z:[0,0,1])
        check size.x <= 14
    }"#;
    let run = |s| evaluate(&parse(s).unwrap(), &Default::default());
    let m = run(text).unwrap();
    close(m.measurements().volume, (112. - 2. * PI) * 3.);
    assert_eq!(m.frame_sets["exits"][1].origin, [4., 0., 0.]);
    assert_eq!(m.frame_sets["exits"][1].z, [0., 0., -1.]);
    assert!(run(&text.replace("<= 14", "<= 13")).is_err());
}
#[test]
fn follower_and_disabled_component() {
    let a = partup::compile_assembly(
        r#"partdown 2 assembly "Slider" {
        use a = part("link.part")
        use b = part("link.part")
        use c = part("link.part",copies:0)
        joint turn = revolute(world,a.pivot,same_way:true,at:90 deg)
        joint slide = prismatic(a.tip,b.pivot,same_way:true,follows:turn,per_turn:12)
        joint parked = fixed(world,c.pivot)
    }"#,
        Path::new("examples/pair.asm"),
    )
    .unwrap();
    close(a.frames["b.pivot"].origin[2], 3.);
    close(a.frames["b.pivot"].origin[1], 4.);
    close(a.measurements.volume, 16.);
}
#[test]
fn frame_counterbore_annulus() {
    let m = model(
        "frame upper=place(origin:[0,0,6],z:[0,0,1])
        sketch p on xy { a=rect(12,12) } block=extrude(p,6)
        bore=hole(upper,at:[0,0],d:2,counterbore_d:4,counterbore_depth:2)",
    );
    close(m.measurements().volume, 864. - PI * (6. + 2. * 3.));
}
#[test]
fn rotated_ellipses_and_separated_copies() {
    let m = model(
        "sketch p on xy { a=repeat(turn(ellipse(6,2),30 deg),at:[[-6,0],[6,0]]) }
        pair=extrude(p,4)",
    );
    close(m.measurements().volume, 24. * PI);
    verify_step(&m, 2, 24. * PI);
    close(m.measurements().centroid[0], 0.);
    assert_eq!(m.measurements().solids, 2);
}
#[test]
fn vertical_edges_and_multiple_shell_openings() {
    let m = model(
        "sketch p on xy { a=rect(12,8) } stock=extrude(p,6)
        trim=chamfer(edges(stock,vertical),1)",
    );
    close(m.measurements().volume, 576. - 4. * 3.);
    let m = model(
        "sketch p on xy { a=rect(12,8) } stock=extrude(p,6)
        skin=shell(open:stock.top+stock.left,wall:1)",
    );
    close(m.measurements().volume, 576. - 11. * 6. * 5.);
}
#[test]
fn overridden_import_matches_its_declarations() {
    let p = parse(
        r#"partdown 2 part "Test" {
        param n: length = 4 in 2..8
        use sample = part("link.part",span:n)
        let lengths = [1,2,3,sample.span]
        body = import(sample)
        check size.x <= lengths[3]
    }"#,
    )
    .unwrap();
    let m = partup::evaluate_at(
        &p,
        &BTreeMap::from([("n".into(), 6.)]),
        Path::new("examples/blank.part"),
    )
    .unwrap();
    close(m.measurements().volume, 12.);
}

#[test]
fn invalid_extensions_still_fail_closed() {
    let box_stock = "sketch p on xy { a=rect(12,8) } stock=extrude(p,6)";
    let reject = |body: &str, reason: &str| {
        let part = parse(&format!("partdown 2 part \"Invalid\" {{ {body} }}")).unwrap();
        let error = evaluate(&part, &Default::default()).unwrap_err();
        assert!(error.to_string().contains(reason), "{error}");
    };
    reject(
        "pipe=tube(along:[[0,0,0],[0,0,5]],d:4,wall:2)",
        "invalid tube wall",
    );
    reject(
        &format!("{box_stock} a=shell(open:stock.top+stock.top,wall:1)"),
        "duplicate shell",
    );
    reject(
        "sketch p on xy { a=gear(17,module:1) } stock=extrude(p,2)",
        "undercut",
    );
    reject(
        "sketch p on xy { a=repeat(circle(d:1),at:[row(from:[0,0],to:[5,0],count:2),row(from:[0,0],to:[4,0],count:2)][2]) } stock=extrude(p,2)",
        "invalid pattern index",
    );
}

#[test]
fn nested_sibling_geometry() {
    let dir = common::TempDir::new("nested");
    let write = |file: &str, body: &str| {
        let text = format!(r#"partdown 2 part "Sample" {{ {body} }}"#);
        dir.write(file, &text);
        text
    };
    let load = |file: &str, body: &str| {
        let part = parse(&write(file, body)).unwrap();
        partup::evaluate_at(&part, &BTreeMap::new(), &dir.join(file))
    };
    write(
        "size.part.txt",
        "param h:length=2 sketch p on xy { r=rect(1,1) } a=extrude(p,h)",
    );
    write(
        "pad.part",
        r#"use dim=part("size.part") param width:length=4
        sketch p on xy { r=rect(width,6) } pad=extrude(p,dim.h)"#,
    );
    let pad = load(
        "unit.part",
        r#"use item=part("pad.part",width:7) stock=import(item)"#,
    )
    .unwrap();
    verify_step(&pad, 1, 7. * 6. * 2.);

    // A literal uses the file defaults even when an alias overrides them.
    let direct = load(
        "unit.part",
        r#"use other=part("pad.part",width:7)
        stock=import("pad.part") opening=cut(import: "size.part")"#,
    )
    .unwrap();
    verify_step(&direct, 1, (4. * 6. - 1.) * 2.);
    let shifted = load(
        "unit.part",
        r#"stock=import("pad.part")
        opening=cut(import:"size.part",origin:place(origin:[2,0,0],z:[0,0,1],x:[1,0,0]))"#,
    )
    .unwrap();
    // The tool centre lies on the right edge, so only half intersects.
    verify_step(&shifted, 1, (4. * 6. - 0.5) * 2.);
    for (body, diagnostic) in [
        (r#"stock=import("../pad.part")"#, "expected sibling"),
        (r#"stock=import("unit.part")"#, "cyclic dependency"),
        (
            r#"stock=import("pad.part") opening=cut(import:"../size.part")"#,
            "expected sibling",
        ),
        (
            r#"stock=import("pad.part") opening=cut(import:"unit.part")"#,
            "cyclic dependency",
        ),
        (r#"stock=import("../scan.stl")"#, "expected sibling STL"),
    ] {
        assert!(
            load("unit.part", body)
                .unwrap_err()
                .to_string()
                .contains(diagnostic)
        );
    }

    let plate = |side: u32, tool: &str| {
        format!(
            r#"sketch p on xy {{ r=rect({side},{side}) }} stock=extrude(p,2)
        use tool=part("{tool}") opening=cut(import:tool,origin:place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]))"#
        )
    };
    write(
        "bite.part",
        "sketch p on xy { r=rect(4,2,center:[4,0]) } pad=extrude(p,2)",
    );
    write("mask.part", &plate(8, "bite.part"));
    let frame = load("rim.part", &plate(12, "mask.part")).unwrap();
    // Only the inner two millimetres of the bite meet the mask.
    verify_step(&frame, 1, (144. - 64. + 2. * 2.) * 2.);
    write("mask.part", &plate(8, "rim.part"));
    assert!(
        load("rim.part", &plate(12, "mask.part"))
            .unwrap_err()
            .to_string()
            .contains("cyclic dependency")
    );
    write("mask.part", &plate(8, "../bite.part"));
    assert!(
        load("rim.part", &plate(12, "mask.part"))
            .unwrap_err()
            .to_string()
            .contains("expected sibling")
    );
}

#[test]
fn spin_named_loft_cut() {
    let plate = model(
        "sketch p on xy { r=rect(14,14) } base=extrude(p,2)
        sketch a on xy(-1) { c=circle(d:1,center:[3,0]) }
        sketch b on xy(3) { c=circle(d:1,center:[3,0]) }
        bore=cut(loft:[a,b]) bolts=spin(bore,count:3,about:z)",
    );
    verify_step(&plate, 1, 392. - 3. * PI * 0.25 * 2.);
    close(plate.measurements().centroid[0], 0.);
    close(plate.measurements().centroid[1], 0.);
}

#[test]
fn diametral_cut_of_quadratic_revolution() {
    // For -3 <= z <= 3 the radii are 4(z/3)^2 and 4.
    // Integrate half-annulus area and its first moment 2(R^3-r^3)/3.
    let half = 4. * PI * 16. * 3. / 5.;
    let center = 40. / (7. * PI);
    for (mask, axis) in [
        ("rect(12,6,center:[0,-3])", 1),
        ("rect(6,12,center:[-3,0])", 0),
    ] {
        let m = model(&format!(
            "sketch p on xz {{ r=path([4,3],spline([[0,0],[4,-3]])) }}
            bowl=revolve(p,axis:y,at:0)
            sketch q on xy {{ r={mask} }} trim=cut(q,from:-5,depth:10)"
        ));
        verify_step(&m, 1, half);
        close(m.measurements().centroid[axis], center);
        close(m.measurements().centroid[1 - axis], 0.);
    }
}

#[test]
fn imported_cut_pattern_preserves_subtraction() {
    let dir = common::TempDir::new("spin-tool");
    let plate = r#"partdown 2 part "Rotor" {
        sketch p on xy { r=rect(10,10) } stock=extrude(p,2)
        use die=part("die.part")
        port=cut(import:die,origin:place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]))
        ports=spin(port,count:4,about:z)
    }"#;
    let path = dir.write("rotor.part", plate);
    let part = parse(plate).unwrap();
    // Both punches remove 2 x 1 x 2 per copy. An internal port adds
    // 12 of wall area, an open notch adds 8 net. Both lose 4 on the caps.
    for (width, offset, wall) in [(2, 3., 12.), (3, 4.5, 8.)] {
        dir.write(
            "die.part",
            format!(
                r#"partdown 2 part "Die" {{
            sketch s on xy {{ p=rect({width},1,center:[{offset},0]) }}
            tool=extrude(s,2)
        }}"#
            ),
        );
        let m = partup::evaluate_at(&part, &BTreeMap::new(), &path).unwrap();
        let step = partup::export_step(&m).unwrap();
        let read = springrep::step::read(step.as_bytes(), "rotor").unwrap();
        assert!(read.rejected.is_empty());
        assert_eq!(read.brep.solid_ids().count(), 1);
        assert!(springrep::check::check(&read.brep).is_empty());
        let (area, volume) = springrep::measure::area_and_volume(&read.brep);
        close(volume, 200. - 4. * 4.);
        close(area, 280. + 4. * (wall - 4.));
        close(m.measurements().centroid[0], 0.);
        close(m.measurements().centroid[1], 0.);
    }
}

#[test]
fn placed_draft_follows_sketch_normal() {
    // Integrate A(t)=(10-2t)(8-2t) and t A(t) from 0 to 2.
    let volume = 296. / 3.;
    for (frame, origin, axis) in [
        ("origin:[0,0,0],z:[0,0,1],x:[1,0,0]", [0., 0., 0.], 2),
        ("origin:[7,-3,5],z:[1,0,0],x:[0,0,1]", [7., -3., 5.], 0),
    ] {
        for down in [false, true] {
            let m = model(&format!(
                "sketch p on place({frame}) {{ r=rect(10,8) }}
                block=extrude(p,2,down:{down},draft:45 deg)"
            ));
            verify_step(&m, 1, volume);
            let mut center = origin;
            center[axis] += if down { -80. } else { 80. } / volume;
            for (actual, expected) in m.measurements().centroid.into_iter().zip(center) {
                close(actual, expected);
            }
        }
    }
}

#[test]
fn blind_cut_draft_uses_the_entry_plane_and_pull_direction() {
    for (angle, tip) in [(45, 3.), (-45, 7.)] {
        let expected = 24. * 20. * 8. - 2. * PI * (25. + 5. * tip + tip * tip) / 3.;
        let mut heights = vec![];
        for (plane, options) in [(6, "from:-2"), (0, "down:true")] {
            let m = model(&format!(
                "sketch s on xy {{ blank=rect(24,20) }} stock=extrude(s,8)
                 sketch p on xy({plane}) {{ region=circle(r:5) }}
                 dish=cut(p,depth:2,{options},draft:{angle}deg)"
            ));
            verify_step(&m, 1, expected);
            heights.push(m.measurements().centroid[2]);
        }
        close(heights[0] + heights[1], 8.);
        assert!(heights[0] < 4.);
    }
}

#[test]
fn blind_cut_floor_meets_stock_sides_at_both_open_ends() {
    for (plane, options, pair) in [
        (8, "", "groove.floor,stock.sides"),
        (0, ",down:true", "stock.sides,groove.floor"),
    ] {
        let m = model(&format!(
            "sketch s on xy {{ blank=rect(20,14) }} stock=extrude(s,8)
             sketch p on xy({plane}) {{ region=rect(8,18) }}
             groove=cut(p,depth:3{options})
             finish=chamfer(edges({pair}),1)"
        ));
        // Each chamfer removes an 8 mm triangular prism.
        verify_step(&m, 1, 20. * 14. * 8. - 8. * 14. * 3. - 2. * 8. * 0.5);
    }
}

#[test]
fn blind_cut_options_require_a_finite_linear_tool() {
    for args in [
        "draft:5deg",
        "depth:2,both:true,draft:5deg",
        "depth:2,outside:true,draft:5deg",
        "axis:y,draft:5deg",
    ] {
        assert!(
            parse(&format!(
                "partdown 2 part \"Probe\" {{ tool=cut(p,{args}) }}"
            ))
            .is_err(),
            "{args}"
        );
    }
    for owner in ["stock", "slot"] {
        let part = parse(&format!(
            "partdown 2 part \"Probe\" {{
            sketch s on xy {{ blank=rect(20,14) }} stock=extrude(s,8)
            sketch p on xy {{ region=rect(8,18) }} slot=cut(p)
            finish=chamfer(edges({owner}.floor,stock.sides),1)
        }}"
        ))
        .unwrap();
        assert!(
            evaluate(&part, &Default::default())
                .unwrap_err()
                .to_string()
                .contains("finite cut")
        );
    }
}

#[test]
fn principal_clips_keep_the_signed_normal_half() {
    // Bisect a 12 x 10 x 8 block. Volume alone cannot detect reversed normals.
    for (plane, axis, delta) in [("xy(4)", 2, 2.), ("yz", 0, 3.), ("xz(0)", 1, -2.5)] {
        for (op, sign) in [
            (format!("split(by:{plane},half:1)"), 1.),
            (format!("split(by:{plane},half:0)"), -1.),
            (format!("cut(below:{plane})"), 1.),
            (format!("cut(above:{plane})"), -1.),
        ] {
            let m = model(&format!(
                "sketch s on xy {{ blank=rect(12,10) }} block=extrude(s,8) piece={op}"
            ));
            verify_step(&m, 1, 480.);
            let mut expected = [0., 0., 4.];
            expected[axis] += sign * delta;
            for (a, b) in m.measurements().centroid.into_iter().zip(expected) {
                close(a, b);
            }
        }
    }
}

#[test]
fn track_preserves_the_sketch_circle_without_inventing_a_pose() {
    let src = r#"partdown 2 part "Race" {
        param size: length = 4 mm
        sketch race on xz(2) { rim=circle(r:size,center:[3,-1]) }
        disk=extrude(race,6,both:true)
        frame rail=track(race)
    }"#;
    let part = parse(src).unwrap();
    for size in [4., 5.] {
        let m = evaluate(&part, &BTreeMap::from([("size".into(), size)])).unwrap();
        let t = &m.metadata.tracks["rail"];
        assert_eq!(t.sketch, "race");
        assert_eq!(t.center_mm, [3., -2., -1.]);
        assert_eq!(t.normal, [0., -1., 0.]);
        close(t.radius_mm, size);
        assert!(!m.frames.contains_key("rail"));
        assert!(!m.frame_sets.contains_key("rail"));
        verify_step(&m, 1, 6. * PI * size * size);
    }
    for bad in [
        src.replace("track(race)", "track(absent)"),
        src.replace("circle(r:size,center:[3,-1])", "rect(6,4)"),
        src.replace("track(race)", "track(race) frame rail=track(race)"),
        src.replace(
            "track(race)",
            "track(race) sketch plane on rail { hole=circle(r:1) }",
        ),
    ] {
        assert!(
            evaluate(&parse(&bad).unwrap(), &Default::default()).is_err(),
            "{bad}"
        );
    }
}

#[test]
fn symmetric_through_cut_spans_both_sides_of_the_plane() {
    let plate = "sketch s on xy { a=rect(30,20) } stock=extrude(s,10)";
    for (plane, cosine) in [
        ("xy(3)", 1.),
        ("place(origin:[0,0,3],z:[-0.6,0,0.8],x:[0,1,0])", 0.8),
    ] {
        let profile = format!("{plate} sketch p on {plane} {{disk=circle(r:2)}}");
        // The complete oblique cylinder fits within the side walls. Every
        // horizontal slice has area 4π/cosine, even far from the sketch.
        let through = 6000. - 40. * PI / cosine;
        for options in ["", ",both:true"] {
            let m = model(&format!("{profile} port=cut(p{options})"));
            verify_step(&m, 1, through);
            close(m.measurements().centroid[2], 5.);
        }
        // A four millimetre cut centred on the same plane stays inside.
        let m = model(&format!("{profile} port=cut(p,depth:4,both:true)"));
        verify_step(&m, 1, 6000. - 16. * PI);
        close(
            m.measurements().centroid[2],
            (30000. - 48. * PI) / (6000. - 16. * PI),
        );
    }
    for options in [
        "from:1",
        "both:false",
        "down:true",
        "both:true,from:1",
        "both:true,down:true",
        "both:true,axis:y",
        "both:true,draft:5deg",
    ] {
        let src = format!(
            "partdown 2 part \"Guard\" {{ {plate} sketch p on xy {{ disk=circle(r:2) }} port=cut(p,{options}) }}"
        );
        assert!(parse(&src).is_err(), "{options}");
    }
}
