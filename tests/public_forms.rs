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
    close(m.measurements().volume, 16. * 3.);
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

#[test]
fn imported_cut_outside_retains_overlap_and_rejects_disjoint() {
    // Issue #141: `cut(import: tool, outside: true)` retains the solid intersection.
    let dir = common::TempDir::new("import_outside");
    dir.write(
        "clip.part",
        r#"partdown 2 part "Clip" {
            sketch s on xy { p = rect(12, 12, center: [6, 0]) }
            body = extrude(s, 12)
        }"#,
    );
    dir.write(
        "miss.part",
        r#"partdown 2 part "Miss" {
            sketch s on xy { p = rect(4, 4, center: [40, 0]) }
            body = extrude(s, 4)
        }"#,
    );

    // Quoted sibling filename with `outside: true`.
    let src_file = r#"partdown 2 part "Trimmed" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        kept = cut(import: "clip.part", outside: true)
    }"#;
    let main_file = dir.write("main.part", src_file);
    let m_file =
        partup::evaluate_at(&parse(src_file).unwrap(), &Default::default(), &main_file).unwrap();
    verify_step(&m_file, 1, 1000.);
    close(m_file.measurements().centroid[0], 5.);
    close(m_file.measurements().centroid[1], 0.);
    close(m_file.measurements().centroid[2], 5.);

    // Aliased `use` tool with `outside: true` and with `outside: false` (subtraction).
    let src_alias = r#"partdown 2 part "Trimmed alias" {
        use clip = part("clip.part")
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        kept = cut(import: clip, outside: true)
    }"#;
    let m_alias =
        partup::evaluate_at(&parse(src_alias).unwrap(), &Default::default(), &main_file).unwrap();
    verify_step(&m_alias, 1, 1000.);

    // Combined `origin: place(...)` and `outside: true` (both option orders).
    let src_placed = r#"partdown 2 part "Placed trim" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        kept = cut(import: "clip.part", origin: place(origin: [4, 0, 0], z: [0, 0, 1]), outside: true)
    }"#;
    let m_placed =
        partup::evaluate_at(&parse(src_placed).unwrap(), &Default::default(), &main_file).unwrap();
    // Moving tool source origin to [4, 0, 0] shifts clip x in [0, 12] to [-4, 8] -> overlap with [-10, 10] is [-4, 8], width 12 -> volume 1200.
    verify_step(&m_placed, 1, 1200.);
    close(m_placed.measurements().centroid[0], 2.);

    let src_placed_rev = r#"partdown 2 part "Placed trim rev" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        kept = cut(import: "clip.part", outside: true, origin: place(origin: [4, 0, 0], z: [0, 0, 1]))
    }"#;
    let m_placed_rev = partup::evaluate_at(
        &parse(src_placed_rev).unwrap(),
        &Default::default(),
        &main_file,
    )
    .unwrap();
    verify_step(&m_placed_rev, 1, 1200.);

    // Duplicate `outside` option is rejected by parser.
    assert!(parse(&src_file.replace("outside: true", "outside: true, outside: false")).is_err());

    let src_sub = src_alias.replace("outside: true", "outside: false");
    let m_sub =
        partup::evaluate_at(&parse(&src_sub).unwrap(), &Default::default(), &main_file).unwrap();
    verify_step(&m_sub, 1, 1000.);
    close(m_sub.measurements().centroid[0], -5.);

    // Disjoint tool with `outside: true` reports an explicit empty-result diagnostic (#194).
    let src_miss = src_file.replace("clip.part", "miss.part");
    let miss_err = partup::evaluate_at(&parse(&src_miss).unwrap(), &Default::default(), &main_file)
        .unwrap_err()
        .to_string();
    assert!(
        miss_err.contains("boolean removed all material"),
        "expected empty-result diagnostic, got: {miss_err}"
    );

    // Subtracting a disjoint or face-touching imported tool leaves stock unchanged under
    // regularized Boolean semantics, while `outside: true` on face contact reports empty (#194).
    let sub_miss_src = r#"partdown 2 part "SubMiss" {
        sketch s on xy { p = rect(4, 2) }
        stock = extrude(s, 2)
        joined = cut(import: "miss.part")
    }"#;
    let sub_miss_file = dir.join("sub_miss.part");
    std::fs::write(&sub_miss_file, sub_miss_src).unwrap();
    let m_sub_miss = partup::evaluate_at(
        &parse(sub_miss_src).unwrap(),
        &Default::default(),
        &sub_miss_file,
    )
    .unwrap();
    verify_step(&m_sub_miss, 1, 16.);

    let touch_file = dir.join("touch.part");
    std::fs::write(
        &touch_file,
        r#"partdown 2 part "Touch" {
            sketch q on xy { face = rect(4, 2, center: [4, 0]) }
            stock = extrude(q, 2)
        }"#,
    )
    .unwrap();
    let sub_touch_src = sub_miss_src.replace("miss.part", "touch.part");
    let sub_touch_file = dir.join("sub_touch.part");
    std::fs::write(&sub_touch_file, &sub_touch_src).unwrap();
    let m_sub_touch = partup::evaluate_at(
        &parse(&sub_touch_src).unwrap(),
        &Default::default(),
        &sub_touch_file,
    )
    .unwrap();
    verify_step(&m_sub_touch, 1, 16.);

    let inter_touch_src = r#"partdown 2 part "InterTouch" {
        sketch s on xy { p = rect(4, 2) }
        stock = extrude(s, 2)
        joined = cut(import: "touch.part", outside: true)
    }"#;
    let inter_touch_file = dir.join("inter_touch.part");
    std::fs::write(&inter_touch_file, inter_touch_src).unwrap();
    let inter_touch_err = partup::evaluate_at(
        &parse(inter_touch_src).unwrap(),
        &Default::default(),
        &inter_touch_file,
    )
    .unwrap_err()
    .to_string();
    assert!(
        inter_touch_err.contains("boolean removed all material"),
        "expected empty-result diagnostic on face contact, got: {inter_touch_err}"
    );

    // Enclosing tool retains the full stock unchanged.
    dir.write(
        "huge.part",
        r#"partdown 2 part "Huge" {
            sketch s on xy(-2) { p = rect(40, 40) }
            body = extrude(s, 20)
        }"#,
    );
    let m_huge = partup::evaluate_at(
        &parse(&src_file.replace("clip.part", "huge.part")).unwrap(),
        &Default::default(),
        &main_file,
    )
    .unwrap();
    verify_step(&m_huge, 1, 2000.);

    // Downstream additive extrusion after `cut(import: ..., outside: true)` adds onto the clipped result.
    let src_union = r#"partdown 2 part "Add after outside import" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        kept = cut(import: "clip.part", outside: true)
        sketch s2 on xy { q = rect(4, 10, center: [-2, 0]) }
        lug = extrude(s2, 10)
    }"#;
    let m_union =
        partup::evaluate_at(&parse(src_union).unwrap(), &Default::default(), &main_file).unwrap();
    // kept is x in [0, 10] (vol 1000), lug is x in [-4, 0] (vol 400) -> joined vol 1400 (raw clip would be 12*12*12=1728!).
    verify_step(&m_union, 1, 1400.);

    // Additive sibling `import("b.part")` on non-empty stock combines two parts without experimental `union()`,
    // and saving the combined solid as its own part allows `.near(...)` face edits on the imported solid.
    let right_file = dir.join("right.part");
    std::fs::write(
        &right_file,
        r#"partdown 2 part "Right" {
            sketch s on xy { p = rect(4, 10, center: [12, 0]) }
            b = extrude(s, 10)
        }"#,
    )
    .unwrap();
    let combined_file = dir.join("combined.part");
    let combined_src = r#"partdown 2 part "Combined" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        extra = import("right.part")
    }"#;
    std::fs::write(&combined_file, combined_src).unwrap();
    let m_combined = partup::evaluate_at(
        &parse(combined_src).unwrap(),
        &Default::default(),
        &combined_file,
    )
    .unwrap();
    // x in [-10, 10] + x in [10, 14] = 24 x 10 x 10 = 2400 mm³.
    verify_step(&m_combined, 1, 2400.);

    // Alias form `use rhs = part("right.part"); extra = import(rhs)` on existing stock (#193).
    let alias_add_file = dir.join("alias_add.part");
    let alias_add_src = r#"partdown 2 part "AliasAdd" {
        use rhs = part("right.part")
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        extra = import(rhs)
    }"#;
    std::fs::write(&alias_add_file, alias_add_src).unwrap();
    let m_alias_add = partup::evaluate_at(
        &parse(alias_add_src).unwrap(),
        &Default::default(),
        &alias_add_file,
    )
    .unwrap();
    verify_step(&m_alias_add, 1, 2400.);

    let edited_src = r#"partdown 2 part "EditedCombined" {
        ab = import("combined.part")
        pushed = offset(ab.near([14, 0, 5]), by: 2)
    }"#;
    let edited_file = dir.join("edited.part");
    std::fs::write(&edited_file, edited_src).unwrap();
    let m_edited = partup::evaluate_at(
        &parse(edited_src).unwrap(),
        &Default::default(),
        &edited_file,
    )
    .unwrap();
    // Extending the +X face at x=14 by 2 mm gives 26 x 10 x 10 = 2600 mm³.
    verify_step(&m_edited, 1, 2600.);

    // Second additive `.step` import on non-empty stock also unions into the running body.
    let right_m = partup::evaluate_at(
        &parse(&std::fs::read_to_string(&right_file).unwrap()).unwrap(),
        &Default::default(),
        &right_file,
    )
    .unwrap();
    std::fs::write(
        dir.join("right.step"),
        partup::export_step(&right_m).unwrap(),
    )
    .unwrap();
    let step_add_src = r#"partdown 2 part "StepAdd" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        extra = import("right.step")
    }"#;
    let step_add_file = dir.join("step_add.part");
    std::fs::write(&step_add_file, step_add_src).unwrap();
    let m_step_add = partup::evaluate_at(
        &parse(step_add_src).unwrap(),
        &Default::default(),
        &step_add_file,
    )
    .unwrap();
    verify_step(&m_step_add, 1, 2400.);

    // Additive `import(..., origin:, scale:)` + `repeat` on an additive import + duplicate name rejection.
    let scaled_add_src = r#"partdown 2 part "ScaledAdd" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        extra = import("right.part", origin: [10, 0, 0], scale: [2, 1, 1])
    }"#;
    let scaled_add_file = dir.join("scaled_add.part");
    std::fs::write(&scaled_add_file, scaled_add_src).unwrap();
    let m_scaled_add = partup::evaluate_at(
        &parse(scaled_add_src).unwrap(),
        &Default::default(),
        &scaled_add_file,
    )
    .unwrap();
    // right.part spans x in [10, 14]; shifting by origin [10, 0, 0] gives [0, 4], scaling x by 2 gives [0, 8],
    // which lies inside stock [-10, 10] -> volume remains 2000 mm³.
    verify_step(&m_scaled_add, 1, 2000.);

    let repeat_imp_src = r#"partdown 2 part "RepeatImp" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        extra = import("right.part")
        row = repeat(extra, count: 2, by: [4, 0, 0])
    }"#;
    let repeat_imp_file = dir.join("repeat_imp.part");
    std::fs::write(&repeat_imp_file, repeat_imp_src).unwrap();
    let m_repeat_imp = partup::evaluate_at(
        &parse(repeat_imp_src).unwrap(),
        &Default::default(),
        &repeat_imp_file,
    )
    .unwrap();
    // stock [-10,10] + extra [10,14] + copy [14,18] = 28 x 10 x 10 = 2800 mm³.
    verify_step(&m_repeat_imp, 1, 2800.);

    let dup_imp_src = r#"partdown 2 part "DupImp" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        stock = import("right.part")
    }"#;
    let dup_imp_file = dir.join("dup_imp.part");
    std::fs::write(&dup_imp_file, dup_imp_src).unwrap();
    assert!(
        partup::evaluate_at(
            &parse(dup_imp_src).unwrap(),
            &Default::default(),
            &dup_imp_file,
        )
        .unwrap_err()
        .to_string()
        .contains("duplicate feature")
    );

    // Intermediate empty `cut(import: ..., outside: true)` recovers when followed by an additive import.
    let recover_empty_src = r#"partdown 2 part "RecoverEmpty" {
        sketch s on xy { p = rect(4, 2) }
        stock = extrude(s, 2)
        gone = cut(import: "miss.part", outside: true)
        back = import("right.part")
    }"#;
    let recover_empty_file = dir.join("recover_empty.part");
    std::fs::write(&recover_empty_file, recover_empty_src).unwrap();
    let m_recover = partup::evaluate_at(
        &parse(recover_empty_src).unwrap(),
        &Default::default(),
        &recover_empty_file,
    )
    .unwrap();
    // Only `right.part` (4 x 10 x 10 = 400 mm³) remains.
    verify_step(&m_recover, 1, 400.);

    // Under `--features experimental`, explicit `union(kept, lug)` still uses the clipped result `kept`.
    #[cfg(feature = "experimental")]
    {
        let src_exp_union = r#"partdown 2 part "ExpUnion" {
            sketch s on xy { p = rect(20, 10) }
            stock = extrude(s, 10)
            kept = cut(import: "clip.part", outside: true)
            sketch s2 on xy { q = rect(4, 10, center: [-2, 0]) }
            lug = extrude(s2, 10)
            joined = union(kept, lug)
        }"#;
        let m_exp = partup::evaluate_at(
            &parse(src_exp_union).unwrap(),
            &Default::default(),
            &main_file,
        )
        .unwrap();
        verify_step(&m_exp, 1, 1400.);
    }

    // Patterning (`spin`) an `outside: true` imported cut is rejected explicitly.
    let src_spin = r#"partdown 2 part "Bad spin" {
        sketch s on xy { p = rect(20, 10) }
        stock = extrude(s, 10)
        kept = cut(import: "clip.part", outside: true)
        bad = spin(kept, count: 4, about: z)
    }"#;
    assert!(
        partup::evaluate_at(&parse(src_spin).unwrap(), &Default::default(), &main_file).is_err()
    );
}

#[test]
fn flat_sibling_imported_cuts_exceed_64_and_enforce_depth_limit() {
    // Issue #195: 65 independent disjoint sibling cuts in a flat sequence build cleanly
    // with exact volume (260 - 65 * pi / 4 mm³), while nesting > 16 levels fails explicitly.
    let tmp = common::TempDir::new("many-sibling-cuts");
    let dir = tmp.path();
    let mut src = String::from(
        "partdown 2\npart \"PerforatedStrip\" {\n  sketch p on xy {\n    l = path([0, 0], line([130, 0]), line([130, 2]), line([0, 2]))\n  }\n  a = extrude(p, 1)\n",
    );
    for i in 0..65 {
        let x = 2 * i + 1;
        std::fs::write(
            dir.join(format!("b{i}.part")),
            format!(
                "partdown 2\npart \"Tool{i}\" {{\n  b = tube(along: [[{x}, 1, -1], [{x}, 1, 2]], d: 1)\n}}\n"
            ),
        )
        .unwrap();
        src.push_str(&format!("  c{i} = cut(import: \"b{i}.part\")\n"));
    }
    src.push_str("}\n");
    let root = dir.join("strip.part");
    std::fs::write(&root, &src).unwrap();
    let m = partup::evaluate_at(&parse(&src).unwrap(), &Default::default(), &root).unwrap();
    let expected = 260. - 65. * std::f64::consts::FRAC_PI_4;
    verify_step(&m, 1, expected);

    // Placed (`origin: place(...)`) + overlapping imported cuts and trailing fillet after batched cuts.
    std::fs::write(
        dir.join("unit_cyl.part"),
        "partdown 2\npart \"UnitCyl\" {\n  b = tube(along: [[0, 0, -1], [0, 0, 2]], d: 1)\n}\n",
    )
    .unwrap();
    let placed_src = r#"partdown 2
part "PlacedAndFillet" {
  sketch p on xy { r = rect(20, 10) }
  base = extrude(p, 4)
  c0 = cut(import: "unit_cyl.part", origin: place(origin: [4, 0, 0], z: [0, 0, 1]))
  c1 = cut(import: "unit_cyl.part", origin: place(origin: [-4, 0, 0], z: [0, 0, 1]))
  c2 = cut(import: "unit_cyl.part", origin: place(origin: [-4, 0, 0], z: [0, 0, 1]))
  rim = fillet(edges(base.top, base.sides), 0.5)
}
"#;
    let placed_path = dir.join("placed.part");
    std::fs::write(&placed_path, placed_src).unwrap();
    let m_placed = partup::evaluate_at(
        &parse(placed_src).unwrap(),
        &Default::default(),
        &placed_path,
    )
    .unwrap();
    assert_eq!(m_placed.measurements().solids, 1);
    assert!(m_placed.measurements().volume < 800. - 2. * std::f64::consts::PI);

    // 17-level deep chain exceeds MAX_DEPENDENCY_DEPTH (16) and reports an explicit depth error.
    let deep_tmp = common::TempDir::new("deep-sibling-chain");
    let deep_dir = deep_tmp.path();
    std::fs::write(
        deep_dir.join("d17.part"),
        "partdown 2\npart \"Leaf\" {\n  let v = 1\n  sketch s on xy { p = rect(2, 2) }\n  a = extrude(s, 2)\n}\n",
    )
    .unwrap();
    for level in (0..=16).rev() {
        std::fs::write(
            deep_dir.join(format!("d{level}.part")),
            format!(
                "partdown 2\npart \"L{level}\" {{\n  use child = part(\"d{}.part\")\n  sketch s on xy {{ p = rect(2, 2) }}\n  a = extrude(s, 2)\n}}\n",
                level + 1
            ),
        )
        .unwrap();
    }
    let d0_path = deep_dir.join("d0.part");
    let d0_src = std::fs::read_to_string(&d0_path).unwrap();
    let depth_err = partup::evaluate_at(&parse(&d0_src).unwrap(), &Default::default(), &d0_path)
        .unwrap_err()
        .to_string();
    assert!(
        depth_err.contains("depth limit") && depth_err.contains("16"),
        "expected depth limit diagnostic, got: {depth_err}"
    );

    // 1,025 sibling reads exceed MAX_SIBLING_READS (1,024) and report the explicit read budget.
    let mut wide_src = String::from("partdown 2\npart \"TooManyImports\" {\n");
    for i in 0..1025 {
        wide_src.push_str(&format!("  use u{i} = part(\"d17.part\")\n"));
    }
    wide_src.push_str("  sketch s on xy { p = rect(2, 2) }\n  a = extrude(s, 2)\n}\n");
    let wide_path = deep_dir.join("wide.part");
    std::fs::write(&wide_path, &wide_src).unwrap();
    let read_err = partup::evaluate_at(&parse(&wide_src).unwrap(), &Default::default(), &wide_path)
        .unwrap_err()
        .to_string();
    assert!(
        read_err.contains("sibling reads") && read_err.contains("1024"),
        "expected sibling read limit diagnostic, got: {read_err}"
    );
}

#[test]
fn single_section_loft_cut_to_point_both_modes_and_inclined_frame() {
    // Issue #142: `cut(loft: [s], to: [x, y, z])` and `cut(loft: [s], to: [x, y, z], outside: true)`.
    let stock = "sketch s on xy { p = rect(12, 12) } body = extrude(s, 10)";
    let base = "sketch base on xy { q = rect(6, 6) }";

    // Ordinary subtraction removes pyramid volume 1/3 * 36 * 9 = 108 mm³ from 1440 mm³.
    let m_sub = model(&format!(
        "{stock} {base} bed = cut(loft: [base], to: [0, 0, 9])"
    ));
    verify_step(&m_sub, 1, 1332.);

    // `outside: true` retains the pyramid itself: volume 108 mm³, centroid (0, 0, 2.25).
    let m_keep = model(&format!(
        "{stock} {base} keep = cut(loft: [base], to: [0, 0, 9], outside: true)"
    ));
    verify_step(&m_keep, 1, 108.);
    close(m_keep.measurements().centroid[0], 0.);
    close(m_keep.measurements().centroid[1], 0.);
    close(m_keep.measurements().centroid[2], 2.25);

    // Every non-base face plane contains the world apex (0, 0, 9).
    let step = partup::export_step(&m_keep).unwrap();
    let read = springrep::step::read(step.as_bytes(), "pyramid").unwrap();
    let apex = springrep::math::Vec3::new(0., 0., 9.);
    let apex_planes = read
        .brep
        .face_ids()
        .filter(|&id| match &read.brep.face(id).surface {
            springrep::geom::Surface::Plane(p) => {
                (apex - p.frame.origin).dot(p.frame.z).abs() < 1e-6
            }
            _ => false,
        })
        .count();
    assert_eq!(apex_planes, 4);

    // Inclined placed frame (3-4-5 normal [0.6, 0, 0.8]) with off-axis world-space apex [6.4, 1, 7.2].
    // Perpendicular height h = 0.6 * 6.4 + 0.8 * 7.2 = 9.6 -> volume = 1/3 * 36 * 9.6 = 115.2 mm³.
    let inclined = r#"
        sketch box_s on xy(-20) { b = rect(40, 40) }
        env = extrude(box_s, 40)
        sketch tilted on place(origin: [0, 0, 0], z: [0.6, 0, 0.8], x: [0.8, 0, -0.6]) {
            q = rect(6, 6)
        }
        keep = cut(loft: [tilted], to: [6.4, 1, 7.2], outside: true)
    "#;
    let m_inc = model(inclined);
    verify_step(&m_inc, 1, 115.2);

    // Negative-side apex (apex below section plane) and multi-section `cut(loft: ..., outside: true)`.
    let m_neg = model(
        "sketch s on xy { p = rect(12, 12) } body = extrude(s, 10) sketch top on xy(10) { q = rect(6, 6) } keep = cut(loft: [top], to: [0, 0, 1], outside: true)",
    );
    verify_step(&m_neg, 1, 108.);
    close(m_neg.measurements().centroid[2], 7.75);

    let m_multi_out = model(
        "sketch s on xy { p = rect(12, 12) } body = extrude(s, 10) sketch a on xy { q = rect(8, 8) } sketch b on xy(10) { q = rect(4, 4) } keep = cut(loft: [a, b], outside: true)",
    );
    // Frustum volume = h/3 * (64 + 16 + sqrt(64*16)) = 10/3 * 112.
    verify_step(&m_multi_out, 1, 1120. / 3.);

    // Reversed option order (`outside: true, to: [...]`) followed by an additive extrusion
    // on the intersected pyramid rather than the untrimmed stock.
    let m_rev_union = model(&format!(
        "{stock} {base} keep = cut(loft: [base], outside: true, to: [0, 0, 9]) \
         sketch s2 on xy(-2) {{ r = rect(6, 6) }} lug = extrude(s2, 2)"
    ));
    // Pyramid (108) + 6x6x2 base lug (72) = 180 mm³.
    verify_step(&m_rev_union, 1, 180.);

    // Curved (circular) section on offset `xz(4)` plane lofted to a point: cone volume 1/3 * pi * 3² * 6 = 18 pi.
    let m_cone = model(
        "sketch blk on xy(-10) { b = rect(20, 20) } env = extrude(blk, 20) \
         sketch disk on xz(4) { c = circle(r: 3) } \
         cone = cut(loft: [disk], to: [0, 2, 0], outside: true)",
    );
    // Plane::Xz at offset 4 has y = -4; apex y = 2 gives axial height 6 -> V = 1/3 * pi * 9 * 6 = 18 pi.
    verify_step(&m_cone, 1, 18. * PI);

    // Negative controls: apex on section plane, multi-section with `to:`, single section without `to:`,
    // disjoint `outside: true` point loft, and holed section.
    for bad in [
        format!("{stock} {base} bad = cut(loft: [base], to: [1, 2, 0])"),
        format!(
            "{stock} {base} sketch b2 on xy(4) {{ r = rect(4, 4) }} bad = cut(loft: [base, b2], to: [0, 0, 9])"
        ),
        format!("{stock} {base} bad = cut(loft: [base])"),
        format!(
            "{stock} sketch far on xy(20) {{ q = rect(4, 4) }} bad = cut(loft: [far], to: [0, 0, 25], outside: true)"
        ),
        format!(
            "{stock} sketch ring on xy {{ q = rect(6, 6) - circle(r: 1) }} bad = cut(loft: [ring], to: [0, 0, 9], outside: true)"
        ),
    ] {
        let parsed = parse(&format!("partdown 2 part \"Bad\" {{ {bad} }}")).unwrap();
        assert!(evaluate(&parsed, &Default::default()).is_err(), "{bad}");
    }
}

#[test]
fn partial_revolved_cuts_with_outside_true_and_major_sweeps() {
    // Issue #143: partial revolved cuts (> 180 deg) on a placed sketch with `outside: true`
    // and ordinary subtraction.
    // Full annulus around X: x in [-3, 3], r in [6, 10] -> V = 6 * pi * (100 - 36) = 384 pi.
    let base = r#"
        sketch ring_s on xy { p = rect(6, 4, center: [0, 8]) }
        ring = revolve(ring_s, axis: x)
        sketch sector on place(origin: [0, 0, 0], z: [0, -0.6, 0.8], x: [1, 0, 0]) {
            p = rect(10, 8, center: [0, 8])
        }
    "#;
    // Major sweep 210 deg (> 180 deg): retains 210/360 * 384 pi = 224 pi.
    let m_keep = model(&format!(
        "{base} lip = cut(sector, axis: x, angle: 210 deg, outside: true)"
    ));
    verify_step(&m_keep, 1, 224. * PI);

    // Ordinary subtraction of the same 210 deg sector leaves 150/360 * 384 pi = 160 pi.
    let m_sub = model(&format!(
        "{base} mouth = cut(sector, axis: x, angle: 210 deg)"
    ));
    verify_step(&m_sub, 1, 160. * PI);
}

#[test]
fn spin_on_named_depth_cut_across_separated_walls() {
    // Issue #150: `spin(bore, count: 8, about: z)` where `bore` cuts across two separated
    // radial cylindrical walls, yielding 16 inward cylindrical faces of radius 1.
    let src = r#"
        sketch walls on xy {
            outer = circle(r: 19) - circle(r: 16)
            inner = circle(r: 13) - circle(r: 10)
            both_rings = outer + inner
        }
        body = extrude(walls, 10)
        sketch port on yz(20) { d = circle(r: 1, center: [0, 5]) }
        bore = cut(port, depth: 12)
        all_ports = spin(bore, count: 8, about: z)
    "#;
    let m = model(src);
    let step = partup::export_step(&m).unwrap();
    let read = springrep::step::read(step.as_bytes(), "spun_ports").unwrap();
    assert!(read.rejected.is_empty());
    assert!(springrep::check::check(&read.brep).is_empty());
    let bore_faces = read
        .brep
        .face_ids()
        .filter(|&id| {
            matches!(
                &read.brep.face(id).surface,
                springrep::geom::Surface::Cylinder(c) if (c.radius - 1.).abs() < 1e-6
            )
        })
        .count();
    assert_eq!(
        bore_faces, 16,
        "expected 8 radial stations x 2 walls = 16 bore faces"
    );
}

#[test]
fn signed_sketch_offsets_preserve_concentric_arcs_and_round_reentrant_corners() {
    // Issue #158: outward offset of a rounded rectangle keeps concentric corner arcs with r -> r + d;
    // inward offset of a notched rectangle rounds the sharp reentrant corner to a cylinder of radius |d|.
    let outward = r#"
        sketch s on xy {
            inner = rect(20, 14, corner: 4)
            band = offset(inner, 3) - inner
        }
        rim = extrude(s, 5)
    "#;
    let m_out = model(outward);
    let area_in = 20. * 14. - (4. - PI) * 16.;
    let area_out = 26. * 20. - (4. - PI) * 49.;
    verify_step(&m_out, 1, 5. * (area_out - area_in));

    let inward = r#"
        sketch s on xy {
            notched = rect(40, 30) - rect(10, 10, center: [20, 15])
            inset = offset(notched, -2)
        }
        panel = extrude(s, 4)
    "#;
    let m_in = model(inward);
    // Inward offset by 2 mm shifts outer walls to [-18, 18] x [-13, 13] (area 936) and shifts the
    // top-right notch [15, 20] x [10, 15] to x = 13 (y >= 10) and y = 8 (x >= 15), joined by a
    // quarter-circle of radius 2 centered at (15, 10). Removed from 936:
    // [13, 18] x [10, 13] (15), [15, 18] x [8, 10] (6), and quarter-disk of radius 2 (pi) -> 915 - pi.
    verify_step(&m_in, 1, 4. * (915. - PI));
    let step = partup::export_step(&m_in).unwrap();
    let read = springrep::step::read(step.as_bytes(), "inset_reentrant").unwrap();
    let reentrant_cyls: Vec<_> = read
        .brep
        .face_ids()
        .filter_map(|id| match &read.brep.face(id).surface {
            springrep::geom::Surface::Cylinder(c) => Some((c.frame.origin, c.radius)),
            _ => None,
        })
        .collect();
    assert_eq!(reentrant_cyls.len(), 1);
    close(reentrant_cyls[0].1, 2.);
    close(reentrant_cyls[0].0.x, 15.);
    close(reentrant_cyls[0].0.y, 10.);
}

#[test]
fn gear_arcs_and_inside_options_report_explicit_diagnostics() {
    // Issue #51 / #353: external `arcs: true|false` is supported, while `inside`
    // remains unsupported with distinct diagnostics pointing at `inside:`, and
    // duplicate or malformed values fail explicitly.
    let check_parse_err = |gear_call: &str, expected: &str, token: Option<&str>| {
        let src = format!(
            r#"partdown 2 part "GearCheck" {{ sketch p on xy {{ g = {gear_call} }} body = extrude(p, 2) }}"#
        );
        let err = parse(&src).unwrap_err();
        let text = err.to_string();
        assert!(
            text.contains(expected),
            "for `{gear_call}`, expected `{expected}`, got `{text}`"
        );
        if let Some(tok) = token {
            let expected_col = src.find(tok).unwrap() + 1;
            assert!(
                text.contains(&format!("1:{expected_col}:")),
                "for `{gear_call}`, expected span at 1:{expected_col}, got `{text}`"
            );
        }
    };
    // External `arcs: true` and `arcs: false` parse and evaluate cleanly.
    for valid in [
        "gear(28, module: 1.2, arcs: true)",
        "gear(28, module: 1.2, arcs: false)",
    ] {
        let m = model(&format!(
            "sketch p on xy {{ g = {valid} }} body = extrude(p, 2)"
        ));
        assert_eq!(m.measurements().solids, 1);
    }
    check_parse_err(
        "gear(28, module: 1.2, pressure_angle: 20 deg, backlash: 0.08, turn: 3 deg, arcs: true, inside: true)",
        "unsupported internal gear arcs convention",
        Some("inside:"),
    );
    check_parse_err(
        "gear(28, module: 1.2, inside: true, arcs: true)",
        "unsupported internal gear arcs convention",
        Some("inside:"),
    );
    check_parse_err(
        "gear(28, module: 1.2, inside: true)",
        "unsupported internal gear option",
        Some("inside:"),
    );
    check_parse_err(
        "gear(28, module: 1.2, inside: false)",
        "unsupported internal gear option",
        Some("inside:"),
    );
    check_parse_err(
        "gear(28, module: 1.2, arcs: true, inside: false)",
        "unsupported internal gear option",
        Some("inside:"),
    );
    check_parse_err(
        "gear(28, module: 1.2, arcs: false, inside: true)",
        "unsupported internal gear option",
        Some("inside:"),
    );
    check_parse_err(
        "gear(28, module: 1.2, inside: true, inside: false)",
        "invalid gear option",
        None,
    );
    check_parse_err(
        "gear(28, module: 1.2, arcs: true, arcs: false)",
        "invalid gear option",
        None,
    );
    check_parse_err("gear(28, module: 1.2, arcs: 4)", "expected \"false\"", None);
}

#[test]
fn empty_sibling_preserves_parent_stock_and_attributes_errors() {
    // Issue #199: a sibling whose final intersection is empty must not abort a parent
    // operation that retains its own stock, while standalone builds and empty parent
    // results still fail with errors attributed to the failing file.
    let dir = std::env::temp_dir().join(format!("partup_issue_199_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    let remote_src = r#"partdown 2 part "remote" {
  sketch s on xy { r = rect(4, 2, center: [6, 1]) }
  a = extrude(s, 2)
}
"#;
    let common_src = r#"partdown 2 part "common" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  joined = cut(import: "remote.part", outside: true)
}
"#;
    std::fs::write(dir.join("remote.part"), remote_src).unwrap();
    let common_path = dir.join("common.part");
    std::fs::write(&common_path, common_src).unwrap();

    // Standalone build of `common.part` still fails explicitly.
    let standalone_err =
        partup::compile_at(&parse(common_src).unwrap(), &BTreeMap::new(), &common_path)
            .unwrap_err();
    assert!(
        standalone_err
            .to_string()
            .contains("boolean removed all material"),
        "expected empty boolean error, got: {standalone_err}"
    );

    // 1. Additive import of empty sibling keeps parent stock (16 mm^3).
    let add_src = r#"partdown 2 part "main_add" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  joined = import("common.part")
}
"#;
    let add_path = dir.join("main_add.part");
    std::fs::write(&add_path, add_src).unwrap();
    let added = partup::compile_at(&parse(add_src).unwrap(), &BTreeMap::new(), &add_path).unwrap();
    close(added.model().measurements().volume, 16.);
    assert_eq!(added.model().measurements().solids, 1);

    // 2. Subtractive cut with empty sibling keeps parent stock (16 mm^3).
    let cut_src = r#"partdown 2 part "main_cut" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  joined = cut(import: "common.part")
}
"#;
    let cut_path = dir.join("main_cut.part");
    std::fs::write(&cut_path, cut_src).unwrap();
    let cut = partup::compile_at(&parse(cut_src).unwrap(), &BTreeMap::new(), &cut_path).unwrap();
    close(cut.model().measurements().volume, 16.);
    assert_eq!(cut.model().measurements().solids, 1);

    // 3. Intersecting with empty sibling fails in `main_outside.part`, not `common.part`.
    let out_src = r#"partdown 2 part "main_outside" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  joined = cut(import: "common.part", outside: true)
}
"#;
    let out_path = dir.join("main_outside.part");
    std::fs::write(&out_path, out_src).unwrap();
    let out_err =
        partup::compile_at(&parse(out_src).unwrap(), &BTreeMap::new(), &out_path).unwrap_err();
    let out_msg = out_err.to_string();
    assert!(
        out_msg.contains("joined: boolean removed all material"),
        "unexpected error: {out_msg}"
    );
    assert!(
        !out_msg.starts_with("common.part:"),
        "error should be attributed to parent, not common.part: {out_msg}"
    );
    assert_eq!(out_err.location().file, None);
    let loc = out_err.location().resolve_line_col(out_src);
    assert_eq!(
        loc.map(|(l, _)| l),
        Some(4),
        "expected error on line 4 of main_outside: {loc:?}"
    );
    assert!(
        partup::compile_at_report(&parse(out_src).unwrap(), &BTreeMap::new(), &out_path).is_err()
    );

    // 4. Scaled / origin-shifted empty sibling keeps parent stock.
    let scaled_src = r#"partdown 2 part "main_scaled" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  joined = import("common.part", origin: [1, 0, 0], scale: [2, 2, 2])
}
"#;
    let scaled_path = dir.join("main_scaled.part");
    std::fs::write(&scaled_path, scaled_src).unwrap();
    let scaled =
        partup::compile_at(&parse(scaled_src).unwrap(), &BTreeMap::new(), &scaled_path).unwrap();
    close(scaled.model().measurements().volume, 16.);

    // 4b. Multi-input repeat (pattern) and mirror of empty siblings keep parent stock.
    let pat_src = r#"partdown 2 part "main_pat" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  e1 = import("common.part")
  e2 = import("common.part")
  rep = repeat(e1 + e2, count: 3, by: [5, 0, 0])
  mir = mirror(e1 + e2, across: yz)
}
"#;
    let pat_path = dir.join("main_pat.part");
    std::fs::write(&pat_path, pat_src).unwrap();
    let pat = partup::compile_at(&parse(pat_src).unwrap(), &BTreeMap::new(), &pat_path).unwrap();
    close(pat.model().measurements().volume, 16.);

    // 4c. Posed empty cutter keeps parent stock.
    let posed_cut_src = r#"partdown 2 part "main_posed_cut" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  c = cut(import: "common.part", origin: place(origin: [1, 0, 0], z: [0, 0, 1], x: [1, 0, 0]))
}
"#;
    let posed_cut_path = dir.join("main_posed_cut.part");
    std::fs::write(&posed_cut_path, posed_cut_src).unwrap();
    let posed_cut = partup::compile_at(
        &parse(posed_cut_src).unwrap(),
        &BTreeMap::new(),
        &posed_cut_path,
    )
    .unwrap();
    close(posed_cut.model().measurements().volume, 16.);

    // 5. Three-level nested empty sibling (`grand.part` -> `mid.part` -> `common.part`).
    let mid_src = r#"partdown 2 part "mid" {
  stock = import("common.part")
}
"#;
    std::fs::write(dir.join("mid.part"), mid_src).unwrap();
    let grand_src = r#"partdown 2 part "grand" {
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
  joined = import("mid.part")
}
"#;
    let grand_path = dir.join("grand.part");
    std::fs::write(&grand_path, grand_src).unwrap();
    let grand =
        partup::compile_at(&parse(grand_src).unwrap(), &BTreeMap::new(), &grand_path).unwrap();
    close(grand.model().measurements().volume, 16.);

    // 6. Empty sibling as first feature fails if terminal, recovers if followed by additive extrude.
    let first_only_src = r#"partdown 2 part "first_only" {
  stock = import("common.part")
}
"#;
    let first_only_path = dir.join("first_only.part");
    std::fs::write(&first_only_path, first_only_src).unwrap();
    assert!(
        partup::compile_at(
            &parse(first_only_src).unwrap(),
            &BTreeMap::new(),
            &first_only_path
        )
        .is_err()
    );

    let first_then_add_src = r#"partdown 2 part "first_then_add" {
  stock = import("common.part")
  sketch s on xy { r = rect(4, 2, center: [0, 1]) }
  a = extrude(s, 2)
}
"#;
    let first_then_add_path = dir.join("first_then_add.part");
    std::fs::write(&first_then_add_path, first_then_add_src).unwrap();
    let recovered = partup::compile_at(
        &parse(first_then_add_src).unwrap(),
        &BTreeMap::new(),
        &first_then_add_path,
    )
    .unwrap();
    close(recovered.model().measurements().volume, 16.);

    // 7. Empty assembly component still fails explicitly.
    let asm_src = r#"partdown 2 assembly "empty_asm" {
  c = component("common.part")
}
"#;
    let asm_path = dir.join("empty_asm.part");
    std::fs::write(&asm_path, asm_src).unwrap();
    assert!(partup::compile_assembly(asm_src, &asm_path).is_err());

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn coincident_and_coaxial_spheroid_booleans_preserve_valid_brep() {
    // Issue #200: two coincident oblate spheroids sharing the exact same origin and
    // revolution axis but built from rotated starting meridian frames must yield valid
    // 144*pi mm^3 solids for union and intersection in either operand order (and empty
    // for difference), while non-identical coaxial spheroids keep exact intersection volume.
    let dir = std::env::temp_dir().join(format!("partup_issue_200_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // Build two orthonormal right-handed frames at the same oblique origin sharing the
    // exact same local Y axis (`z x x`), rotated by ~62 deg around Y.
    let y_axis = {
        let v = [-0.2_f64, 0.9, 0.35];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        [v[0] / n, v[1] / n, v[2] / n]
    };
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let norm = |a: [f64; 3]| dot(a, a).sqrt();
    let unit = |a: [f64; 3]| {
        let n = norm(a);
        [a[0] / n, a[1] / n, a[2] / n]
    };
    let seed = [1.0, 0.0, 0.0];
    let u0 = unit([
        seed[0] - y_axis[0] * dot(seed, y_axis),
        seed[1] - y_axis[1] * dot(seed, y_axis),
        seed[2] - y_axis[2] * dot(seed, y_axis),
    ]);
    let w0 = unit(cross(u0, y_axis));
    let frame_at = |theta: f64| -> ([f64; 3], [f64; 3]) {
        let (s, c) = theta.sin_cos();
        let x = [
            u0[0] * c + w0[0] * s,
            u0[1] * c + w0[1] * s,
            u0[2] * c + w0[2] * s,
        ];
        // Choose z so that `z x x == +y_axis` (i.e. `z = x x y_axis`).
        let z = unit(cross(x, y_axis));
        (x, z)
    };

    let (xa, za) = frame_at(0.35);
    let (xb, zb) = frame_at(1.42);
    let origin = "[2.75, -1.625, -3.125]";
    let part_text = |name: &str, x: [f64; 3], z: [f64; 3], a_diam: f64, b_diam: f64, tail: &str| {
        let half_a = a_diam / 2.;
        format!(
            r#"partdown 2 part "{name}" {{
  sketch s on place(origin: {origin}, z: [{:.16}, {:.16}, {:.16}], x: [{:.16}, {:.16}, {:.16}]) {{
    p = ellipse({a_diam}, {b_diam}) & rect({half_a}, {b_diam}, center: [{}, 0])
  }}
  solid0 = revolve(s, axis: y, at: 0)
  {tail}
}}
"#,
            z[0],
            z[1],
            z[2],
            x[0],
            x[1],
            x[2],
            half_a / 2.
        )
    };

    let expected_vol = 4. * std::f64::consts::PI * 6. * 6. * 3. / 3.; // 144*pi
    std::fs::write(dir.join("a.part"), part_text("a", xa, za, 12., 6., "")).unwrap();
    std::fs::write(dir.join("b.part"), part_text("b", xb, zb, 12., 6., "")).unwrap();

    // Test both operand orders for intersection and union, verifying exact volume and strict STEP round-trip.
    let cases = [
        (
            "ab_inter",
            xa,
            za,
            r#"solid1 = cut(import: "b.part", outside: true)"#,
        ),
        (
            "ba_inter",
            xb,
            zb,
            r#"solid1 = cut(import: "a.part", outside: true)"#,
        ),
        ("ab_union", xa, za, r#"solid1 = import("b.part")"#),
        ("ba_union", xb, zb, r#"solid1 = import("a.part")"#),
    ];
    for (name, x, z, tail) in cases {
        let src = part_text(name, x, z, 12., 6., tail);
        let path = dir.join(format!("{name}.part"));
        std::fs::write(&path, &src).unwrap();
        let compiled = partup::compile_at(&parse(&src).unwrap(), &BTreeMap::new(), &path)
            .unwrap_or_else(|e| panic!("{name} failed: {e}"));
        assert!(
            (compiled.model().measurements().volume - expected_vol).abs() < 1e-4,
            "{name}: expected {expected_vol:.6}, got {:.6}",
            compiled.model().measurements().volume
        );
        let step = compiled.export_step().unwrap();
        let (clean, report, _) = partup::verify_step_roundtrip(step.as_bytes(), name).unwrap();
        assert!(
            clean && report.passed,
            "{name}: strict round-trip failed: {:?}",
            report.warnings
        );
        #[cfg(feature = "ap242")]
        {
            let h = haecceity::step::read_step(step.as_bytes())
                .unwrap_or_else(|e| panic!("{name}: haecceity read_step failed: {e:?}"));
            let (hv, _) = h
                .solid_mass(0)
                .unwrap_or_else(|| panic!("{name}: haecceity solid_mass returned None"));
            assert!(
                (hv - expected_vol).abs() < 1e-3,
                "{name}: haecceity volume {hv:.6} != {expected_vol:.6}"
            );
        }
    }

    // Opposite axis sign (-y_axis) produces the same congruent spheroid.
    let z_neg = [-zb[0], -zb[1], -zb[2]];
    std::fs::write(
        dir.join("b_flip.part"),
        part_text("b_flip", xb, z_neg, 12., 6., ""),
    )
    .unwrap();
    let flip_src = part_text(
        "ab_flip",
        xa,
        za,
        12.,
        6.,
        r#"solid1 = cut(import: "b_flip.part", outside: true)"#,
    );
    let flip_path = dir.join("ab_flip.part");
    std::fs::write(&flip_path, &flip_src).unwrap();
    let flipped =
        partup::compile_at(&parse(&flip_src).unwrap(), &BTreeMap::new(), &flip_path).unwrap();
    assert!((flipped.model().measurements().volume - expected_vol).abs() < 1e-4);
    #[cfg(feature = "ap242")]
    {
        let flip_step = flipped.export_step().unwrap();
        let h = haecceity::step::read_step(flip_step.as_bytes()).unwrap();
        let (hv, _) = h.solid_mass(0).unwrap();
        assert!((hv - expected_vol).abs() < 1e-3);
    }

    // Difference of coincident spheroids removes all material.
    let diff_src = part_text(
        "ab_diff",
        xa,
        za,
        12.,
        6.,
        r#"solid1 = cut(import: "b.part")"#,
    );
    let diff_path = dir.join("ab_diff.part");
    std::fs::write(&diff_path, &diff_src).unwrap();
    let diff_err =
        partup::compile_at(&parse(&diff_src).unwrap(), &BTreeMap::new(), &diff_path).unwrap_err();
    assert!(
        diff_err
            .to_string()
            .contains("boolean removed all material"),
        "expected empty difference error, got: {diff_err}"
    );

    // Non-identical coaxial spheroid (smaller polar diameter) is NOT falsely treated as congruent.
    std::fs::write(
        dir.join("c_small.part"),
        part_text("c_small", xb, zb, 8., 6., ""),
    )
    .unwrap();
    let small_inter_src = part_text(
        "ac_inter",
        xa,
        za,
        12.,
        6.,
        r#"solid1 = cut(import: "c_small.part", outside: true)"#,
    );
    let small_path = dir.join("ac_inter.part");
    std::fs::write(&small_path, &small_inter_src).unwrap();
    let small_inter = partup::compile_at(
        &parse(&small_inter_src).unwrap(),
        &BTreeMap::new(),
        &small_path,
    )
    .unwrap();
    let expected_small = 4. * std::f64::consts::PI * 4. * 4. * 3. / 3.;
    assert!(
        (small_inter.model().measurements().volume - expected_small).abs() < 1e-3,
        "non-identical coaxial intersection: expected {expected_small:.6}, got {:.6}",
        small_inter.model().measurements().volume
    );

    let _ = std::fs::remove_dir_all(&dir);
}
