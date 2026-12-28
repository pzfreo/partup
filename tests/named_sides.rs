use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
fn build(shape: &str, edges: &str) -> partup::Result<Brep> {
    let p = parse(&format!(
        "partdown 2 part \"Stop\" {{sketch plan on xy {{ outline={shape} }} body=extrude(plan,5) bevel=chamfer({edges},1)}}"
    ))?;
    let m = evaluate(&p, &Default::default())?;
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "test").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    Ok(b)
}
#[test]
fn local_sides() {
    let left = "body.side(outline.left)";
    let right = "body.side(outline.right)";
    for (shape, side) in [
        ("rect(20,14)", left),
        (
            "polygon([[-10,-7],[-10,7],[10,7],[10,-7]])",
            "body.side(outline.edge[0])",
        ),
        (
            "polygon([[-10,-7],[10,-7],[10,7],[-10,7]])",
            "body.side(outline.edge[3])",
        ),
    ] {
        for pair in [format!("body.end,{side}"), format!("{side},body.end")] {
            let b = build(shape, &format!("edges({pair})")).unwrap();
            assert!((measure::volume(&b) - 1393.).abs() < 1e-7);
            for (x, y) in [(10., 0.), (0., -7.), (0., 7.), (-9., 0.)] {
                assert!(measure::face_at(&b, Vec3::new(x, y, 5.)).unwrap().1 < LINEAR);
            }
        }
    }
    let b = build("rect(20,14)", &format!("edges(body.top,{left}+{right})")).unwrap();
    assert!((measure::volume(&b) - 1386.).abs() < 1e-7);
    for bad in ["body.side(other.left)", "body.side(outline.edge[9])"] {
        assert!(build("rect(20,14)", &format!("edges(body.top,{bad})")).is_err());
    }
}

#[test]
fn indexed_drilling_needs_a_frame() {
    let src = "partdown 2 part \"Flank\" { sketch s on xy { p=polygon([[0,0],[10,0],[10,8],[0,8]]) } plate=extrude(s,6) port=hole(plate.side(edge[1]),at:[0,0],d:2) }";
    let p = parse(src).unwrap();
    assert!(
        evaluate(&p, &Default::default())
            .unwrap_err()
            .to_string()
            .contains("drilling frame")
    );
}
#[test]
fn scalloped_chamfer() {
    let src = "partdown 2 part \"Wheel\" { sketch s on xy { p=circle(r:16)-spin(circle(r:0.7,center:[16.3,0]),count:16) } wheel=extrude(s,6) trim=chamfer(edges(wheel.top,wheel.sides),0.8) }";
    let p = parse(src).unwrap();
    let m = evaluate(&p, &Default::default()).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "wheel").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    let pitch = std::f64::consts::TAU / 16.;
    for i in 0..16 {
        for (phase, r) in [(0., 15.6), (0.5, 16.)] {
            let a = (i as f64 + phase) * pitch;
            for (z, d) in [(0., 0.), (5.2, 0.), (5.6, 0.4), (6., 0.8)] {
                let p = Vec3::new((r - d) * a.cos(), (r - d) * a.sin(), z);
                assert!(measure::face_at(&b, p).unwrap().1 < LINEAR, "{p:?}");
            }
        }
    }
    assert!(
        evaluate(
            &parse(&src.replace(",0.8)", ",7)")).unwrap(),
            &Default::default()
        )
        .is_err()
    );
}

#[test]
fn masked_polygon_offset_follows_first_loft_section() {
    let src = r#"partdown 2 part "Sloping wall" {
        let base = [[-10,-6],[10,-6],[10,6],[-10,6]]
        sketch start on xy { outline=polygon(base) }
        sketch stop on xy(8) { outline=polygon([[-10,-6],[4,-6],[4,6],[-10,6]]) }
        wedge=loft([start,stop])
        sketch window on yz { patch=rect(4,2,center:[0,4]) }
        pad=offset(wedge.side(outline.edge[1]),by:1,within:window)
    }"#;
    // x = 10 - 3z/4. A unit normal offset changes x at fixed z by 5/4.
    let run = |s: &str| evaluate(&parse(s)?, &Default::default());
    for by in [1., -1.] {
        let m = run(&src.replace("by:1", &format!("by:{by}"))).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "wedge").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(check::check(&b).is_empty());
        let v = 12. * 8. * (20. + 14.) / 2. + by * 4. * 2. * 1.25;
        assert!((measure::volume(&b) - v).abs() < 1e-7);
        assert!(
            measure::face_at(&b, Vec3::new(7. + by * 1.25, 0., 4.))
                .unwrap()
                .1
                < LINEAR
        );
    }
    for bad in ["seg[1]", "edge[4]"] {
        assert!(run(&src.replace("edge[1]", bad)).is_err());
    }
}

#[test]
fn planar_pad_clears_or_meets_an_existing_foot() {
    // Moving the whole +X wall by 2 would pass the 1 mm step.
    let src = r#"partdown 2 part "Tab" {
        sketch s on xy { outline=polygon([[-6,-5],[6,-5],[6,5],[-6,5]]) }
        block=extrude(s,8)
        sketch lower on xy { foot=rect(2,10,center:[6,0]) }
        base=extrude(lower,2)
        sketch window on yz { patch=rect(4,2,center:[0,5]) }
        pad=offset(block.side(outline.edge[1]),by:2,within:window)
    }"#;
    let run = |center: &str| {
        let p = parse(&src.replace("[0,5]", center))?;
        evaluate(&p, &Default::default())
    };
    for (center, overlap) in [("[0,5]", 0.), ("[0,2]", 4.)] {
        let m = run(center).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "tab").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(check::check(&b).is_empty());
        let v = 12. * 10. * 8. + 1. * 10. * 2. + 4. * 2. * 2. - overlap;
        assert!((measure::volume(&b) - v).abs() < 1e-7);
    }
    let two = src.replace(
        "rect(4,2,center:[0,5])",
        "rect(2,2,center:[-3,5])+rect(2,2,center:[3,5])",
    );
    let paired = evaluate(&parse(&two).unwrap(), &Default::default()).unwrap();
    assert!((paired.measurements().volume - 996.).abs() < 1e-7);
    let missed = two.replace("center:[3,5]", "center:[8,5]");
    let missed_err = evaluate(&parse(&missed).unwrap(), &Default::default())
        .unwrap_err()
        .to_string();
    assert!(
        missed_err.contains("pad") && missed_err.contains("misses the added layer"),
        "expected named bounded_pad mask-miss diagnostic, got: {missed_err}"
    );
    assert!(
        run("[4,5]")
            .unwrap_err()
            .to_string()
            .contains("overhanging")
    );
}

#[test]
fn side_offset_mask_miss_reports_offset_name_and_layer_direction() {
    // Positive side offset whose mask ends on the face (x = 10) touches the added layer
    // (10 <= x <= 13) with zero shared volume (#176). Must identify the offset and report
    // that the mask misses the added layer rather than claiming all material was removed.
    let miss_add = r#"partdown 2
part "wall stock" {
  sketch plan on xy {
    border = path([0,0], line([10,0]), line([10,6]), line([0,6]))
  }
  body = extrude(plan, 4)
  edit = offset(body.side(border.seg[1]).near([10,3,2]), by: 3, within: plan)
}
"#;
    let err_add = evaluate(&parse(miss_add).unwrap(), &Default::default())
        .unwrap_err()
        .to_string();
    assert!(
        err_add.contains("edit") && err_add.contains("misses the added layer"),
        "expected named added-layer mask diagnostic, got: {err_add}"
    );
    assert!(
        !err_add.contains("removed all material"),
        "must not report removed all material for positive offset: {err_add}"
    );

    // Negative side offset whose mask lies wholly outside the removed layer (7 <= x <= 10).
    let miss_cut = r#"partdown 2
part "wall recess" {
  sketch plan on xy {
    border = path([0,0], line([10,0]), line([10,6]), line([0,6]))
  }
  body = extrude(plan, 4)
  sketch outside on xy { patch = rect(4, 6, center: [14, 3]) }
  recess = offset(body.side(border.seg[1]).near([10,3,2]), by: -3, within: outside)
}
"#;
    let err_cut = evaluate(&parse(miss_cut).unwrap(), &Default::default())
        .unwrap_err()
        .to_string();
    assert!(
        err_cut.contains("recess") && err_cut.contains("misses the removed layer"),
        "expected named removed-layer mask diagnostic, got: {err_cut}"
    );

    // Positive control: mask covering the added layer builds 13 * 6 * 4 = 312 mm³.
    let cover = r#"partdown 2
part "wall full" {
  sketch plan on xy {
    border = path([0,0], line([10,0]), line([10,6]), line([0,6]))
  }
  body = extrude(plan, 4)
  sketch zone on xy { patch = rect(30, 20, center: [5, 3]) }
  edit = offset(body.side(border.seg[1]).near([10,3,2]), by: 3, within: zone)
}
"#;
    let ok = evaluate(&parse(cover).unwrap(), &Default::default()).unwrap();
    assert!((ok.measurements().volume - 312.).abs() < 1e-6);

    // Negative offset whose mask covers the entire stock (by: -10 on a 10 mm block)
    // genuinely removes all material and must keep the "boolean removed all material" diagnostic.
    let remove_all = r#"partdown 2
part "wall gone" {
  sketch plan on xy {
    border = path([0,0], line([10,0]), line([10,6]), line([0,6]))
  }
  body = extrude(plan, 4)
  sketch zone on xy { patch = rect(30, 20, center: [5, 3]) }
  gone = offset(body.side(border.seg[1]).near([10,3,2]), by: -10, within: zone)
}
"#;
    let err_gone = evaluate(&parse(remove_all).unwrap(), &Default::default())
        .unwrap_err()
        .to_string();
    assert!(
        err_gone.contains("gone") && err_gone.contains("boolean removed all material"),
        "expected full-removal diagnostic when negative offset removes entire stock, got: {err_gone}"
    );
}

#[test]
fn joined_sketch_named_sides_fillet_and_chamfer() {
    let run = |src: &str| -> partup::Result<Brep> {
        let p = parse(src)?;
        let m = evaluate(&p, &Default::default())?;
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "join").unwrap();
        assert!(check::check(&b).is_empty(), "invalid brep for:\n{src}");
        assert_eq!(b.solid_ids().count(), 1);
        Ok(b)
    };

    let base_v = (20. * 8. + 6. * 8.) * 5.; // 1040 mm³
    let fillet_v = base_v + 5. * (1. - std::f64::consts::FRAC_PI_4);
    let chamfer_v = base_v + 5. * 0.5;

    // Issue #32 reproduction: union of rect + polygon, both operand orders, both union orders,
    // both Partdown 2 and Partdown 3, and let-bound edge alias.
    let v2_fillet = r#"partdown 2
part "Join" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  body = extrude(plan, 5)
  blend = fillet(edges(body.side(rest.edge[1]), body.side(foot.top)), 1)
}"#;
    let b = run(v2_fillet).unwrap();
    assert!((measure::volume(&b) - fillet_v).abs() < 1e-6);
    // Concave fillet arc midpoint at center (4, 5), radius 1 toward (-1, -1).
    let d = std::f64::consts::FRAC_1_SQRT_2;
    assert!(
        measure::face_at(&b, Vec3::new(4. - d, 5. - d, 2.5))
            .unwrap()
            .1
            < LINEAR
    );
    // Opposite re-entrant corner (-3, 4) stays sharp.
    assert!(measure::face_at(&b, Vec3::new(-3., 4., 2.5)).unwrap().1 < LINEAR);

    // Reversed edge-selector operands.
    let rev_sel = v2_fillet.replace(
        "edges(body.side(rest.edge[1]), body.side(foot.top))",
        "edges(body.side(foot.top), body.side(rest.edge[1]))",
    );
    assert!((measure::volume(&run(&rev_sel).unwrap()) - fillet_v).abs() < 1e-6);

    // Reversed union operands.
    let rev_union = v2_fillet.replace("outline = foot + rest", "outline = rest + foot");
    assert!((measure::volume(&run(&rev_union).unwrap()) - fillet_v).abs() < 1e-6);

    // Implicit multi-profile union without explicit `outline = foot + rest`.
    let implicit_union = v2_fillet.replace("outline = foot + rest", "");
    assert!((measure::volume(&run(&implicit_union).unwrap()) - fillet_v).abs() < 1e-6);

    // Chamfer instead of fillet.
    let v2_chamfer = v2_fillet.replace("fillet(", "chamfer(");
    let bc = run(&v2_chamfer).unwrap();
    assert!((measure::volume(&bc) - chamfer_v).abs() < 1e-6);
    assert!(measure::face_at(&bc, Vec3::new(3.5, 4.5, 2.5)).unwrap().1 < LINEAR);
    assert!(measure::face_at(&bc, Vec3::new(-3., 4., 2.5)).unwrap().1 < LINEAR);

    // Partdown 3 header + units + let-bound edge group.
    let v3_fillet = r#"partdown 3
part "Join3" {
  sketch plan on xy {
    foot = rect(20 mm, 8 mm)
    rest = polygon([[-3 mm, 0 mm], [3 mm, 0 mm], [3 mm, 12 mm], [-3 mm, 12 mm]])
    outline = foot + rest
  }
  body = extrude(plan, 5 mm)
  let corner = edges(body.side(rest.edge[1]), body.side(foot.top))
  blend = fillet(corner, 1 mm)
}"#;
    assert!((measure::volume(&run(v3_fillet).unwrap()) - fillet_v).abs() < 1e-6);

    // Sequential fillets on both corners using surviving named sides.
    let both_corners = r#"partdown 2
part "JoinBoth" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  body = extrude(plan, 5)
  right_blend = fillet(edges(body.side(rest.edge[1]), body.side(foot.top)), 1)
  left_blend = fillet(edges(body.side(rest.edge[3]), body.side(foot.top)), 1)
}"#;
    let both_v = base_v + 2. * 5. * (1. - std::f64::consts::FRAC_PI_4);
    assert!((measure::volume(&run(both_corners).unwrap()) - both_v).abs() < 1e-6);

    // Combined face group: fillet both corners in a single operation.
    let combined_group = r#"partdown 2
part "JoinCombined" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  body = extrude(plan, 5)
  blends = fillet(edges(body.side(foot.top), body.side(rest.edge[1]) + body.side(rest.edge[3])), 1)
}"#;
    assert!((measure::volume(&run(combined_group).unwrap()) - both_v).abs() < 1e-6);

    // Split side paired with end cap bevels both surviving collinear fragments of foot.top.
    let top_wings = r#"partdown 2
part "JoinCap" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(foot.top)), 1)
}"#;
    // Two 7 mm top-edge fragments each lose a 0.5 mm² triangular cross-section.
    assert!((measure::volume(&run(top_wings).unwrap()) - (base_v - 7.)).abs() < 1e-6);
}

#[test]
fn joined_sketch_collinear_merge_holes_and_mirrored_faces() {
    let run = |src: &str| -> partup::Result<Brep> {
        let p = parse(src)?;
        let m = evaluate(&p, &Default::default())?;
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "side").unwrap();
        assert!(check::check(&b).is_empty(), "invalid brep for:\n{src}");
        assert_eq!(b.solid_ids().count(), 1);
        Ok(b)
    };

    // Collinear wall merged across two profiles whose raw edge indices differ ("1" vs "0").
    let collinear = r#"partdown 2
part "Collinear" {
  sketch plan on xy {
    foot = rect(20, 8)
    tab = polygon([[10,0],[10,8],[6,8],[6,0]])
    outline = foot + tab
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(foot.right)), 1)
}"#;
    // Area = 20*8 + 4*4 = 176, volume = 880; right wall spans y=-4..8 (length 12), chamfer removes 6.
    assert!((measure::volume(&run(collinear).unwrap()) - 874.).abs() < 1e-6);
    let collinear_tab = collinear.replace("body.side(foot.right)", "body.side(tab.edge[0])");
    assert!((measure::volume(&run(&collinear_tab).unwrap()) - 874.).abs() < 1e-6);

    // Subtracted interior hole (loop index 1) preserves named sides on the hole walls.
    let hole_loop = r#"partdown 2
part "HoleLoop" {
  sketch plan on xy {
    outer = rect(20, 20)
    hole = rect(8, 8)
    outline = outer - hole
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(hole.left)), 1)
}"#;
    // (400 - 64) * 5 = 1680; single 8 mm top edge of hole loses 4 mm³.
    assert!((measure::volume(&run(hole_loop).unwrap()) - 1676.).abs() < 1e-6);

    // Mirrored face-supported composite sketch on base.bottom (`flip_x = false`) and base.back (`flip_x = true`).
    let on_bottom = r#"partdown 2
part "BottomJoin" {
  sketch base_s on xy { p = rect(30, 30) }
  base = extrude(base_s, 4)
  sketch boss_s on base.bottom {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  boss = extrude(boss_s, 5)
  blend = fillet(edges(boss.side(rest.edge[1]), boss.side(foot.top)), 1)
}"#;
    let b_bot = run(on_bottom).unwrap();
    let expected_bot =
        30. * 30. * 4. + (20. * 8. + 6. * 8.) * 5. + 5. * (1. - std::f64::consts::FRAC_PI_4);
    assert!((measure::volume(&b_bot) - expected_bot).abs() < 1e-5);

    let on_back = r#"partdown 2
part "BackJoin" {
  sketch base_s on xy { p = rect(30, 30) }
  base = extrude(base_s, 30)
  sketch boss_s on base.back {
    foot = rect(20, 8, center: [0, 10])
    rest = polygon([[-3,10],[3,10],[3,22],[-3,22]])
    outline = foot + rest
  }
  boss = extrude(boss_s, 5)
  blend = fillet(edges(boss.side(rest.edge[1]), boss.side(foot.top)), 1)
}"#;
    let b_back = run(on_back).unwrap();
    let expected_back =
        30. * 30. * 30. + (20. * 8. + 6. * 8.) * 5. + 5. * (1. - std::f64::consts::FRAC_PI_4);
    assert!((measure::volume(&b_back) - expected_back).abs() < 1e-5);

    // Hollow frame `a - offset(a, -3)`: `offset` creates a new inner loop, so `a.top`
    // unambiguously resolves to the original outer top wall at y = 10 (removing 20 * 0.5 = 10 mm³).
    let frame = r#"partdown 2
part "Frame" {
  sketch plan on xy {
    a = rect(20, 20)
    outline = a - offset(a, -3)
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(a.top)), 1)
}"#;
    assert!((measure::volume(&run(frame).unwrap()) - 1010.).abs() < 1e-6);

    // Rounded composite (`round(foot + rest, 2)`) retains straight wall identities without
    // tagging newly inserted corner arcs: a 0.5 mm bevel removes only the straight segment
    // plus whatever tangent continuation occurs, or with sharp corners only the straight wall.
    let rounded_join = r#"partdown 2
part "RoundedJoin" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    joined = foot + rest
    outline = round(joined, 2)
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(foot.bottom)), 0.5)
}"#;
    let b_rj_model = evaluate(&parse(rounded_join).unwrap(), &Default::default()).unwrap();
    // Verify `body.side(foot.bottom)` resolved to a single straight label, not the corner arcs.
    if let partup::ir::Operation::EdgeFinish { edges, .. } = &b_rj_model.following[0]
        && let partup::ir::EdgeSet::Faces { second, .. } = &edges[0]
    {
        assert_eq!(
            second.0.len(),
            1,
            "expected 1 straight bottom label, got {second:?}"
        );
    } else {
        panic!("expected EdgeFinish with EdgeSet::Faces");
    }
    let b_rj = run(rounded_join).unwrap();
    // Bottom straight edge (`y = -4`) chamfered by 0.5 at `z = 5` places bevel midpoint at (0, -3.75, 4.75).
    assert!(
        measure::face_at(&b_rj, Vec3::new(0., -3.75, 4.75))
            .unwrap()
            .1
            < LINEAR
    );

    // Identical overlapping rectangles: both contributing names survive on the shared wall.
    let identical = r#"partdown 2
part "Identical" {
  sketch plan on xy {
    a = rect(20, 10)
    b = rect(20, 10)
    outline = a + b
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(a.top)), 1)
}"#;
    assert!((measure::volume(&run(identical).unwrap()) - 990.).abs() < 1e-6);
    assert!(
        (measure::volume(&run(&identical.replace("a.top", "b.top")).unwrap()) - 990.).abs() < 1e-6
    );

    // Joined path (`seg[i]`) + slot (`end`) and subtractive cut pocket with named sides.
    let path_and_slot = r#"partdown 2
part "PathSlot" {
  sketch plan on xy {
    stem = path([0, -4], line([12, -4]), line([12, 4]), line([0, 4]))
    ear = slot(from: [0, 0], to: [-8, 0], width: 8)
    outline = stem + ear
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(stem.seg[1]) + body.side(ear.end)), 1)
}"#;
    let b_ps = run(path_and_slot).unwrap();
    // Stem right wall (x=12) + slot end arc (r=4 centered at x=-8, apex at x=-12) both chamfered along body.end.
    assert!(measure::face_at(&b_ps, Vec3::new(11.5, 0., 4.5)).unwrap().1 < LINEAR);
    assert!(
        measure::face_at(&b_ps, Vec3::new(-11.5, 0., 4.5))
            .unwrap()
            .1
            < LINEAR
    );

    let joined_cut = r#"partdown 2
part "JoinedCut" {
  sketch stock_s on xy { p = rect(40, 40) }
  stock = extrude(stock_s, 10)
  sketch pocket_s on stock.top {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  pocket = cut(pocket_s, depth: 5)
  blend = fillet(edges(pocket.side(rest.edge[1]), pocket.side(foot.top)), 1)
}"#;
    let b_cut = run(joined_cut).unwrap();
    let expected_cut =
        40. * 40. * 10. - (20. * 8. + 6. * 8.) * 5. - 5. * (1. - std::f64::consts::FRAC_PI_4);
    assert!((measure::volume(&b_cut) - expected_cut).abs() < 1e-5);

    // Through-cut (`Motion::Through`) with joined sketch named sides.
    let joined_through = joined_cut.replace(", depth: 5", "");
    let b_thru = run(&joined_through).unwrap();
    let expected_thru =
        40. * 40. * 10. - (20. * 8. + 6. * 8.) * 10. - 10. * (1. - std::f64::consts::FRAC_PI_4);
    assert!((measure::volume(&b_thru) - expected_thru).abs() < 1e-5);

    // Sketch intersection (`&`).
    let intersect_src = r#"partdown 2
part "IntersectSides" {
  sketch plan on xy {
    a = rect(16, 10)
    b = rect(10, 16, center: [4, 2])
    outline = a & b
  }
  body = extrude(plan, 5)
  blend = fillet(edges(body.side(a.top), body.side(b.left)), 1)
}"#;
    // Overlap is x in [-1, 8] (width 9), y in [-5, 5] (height 10) -> base vol 450; convex fillet removes 5*(1-pi/4).
    let expected_int = 9. * 10. * 5. - 5. * (1. - std::f64::consts::FRAC_PI_4);
    assert!((measure::volume(&run(intersect_src).unwrap()) - expected_int).abs() < 1e-5);

    // CW-wound polygon & BoundPolygon with rounded rect inside union keep input edge indices.
    let cw_and_bound = r#"partdown 2
part "CwBound" {
  let pts = [[-3,0],[-3,12],[3,12],[3,0]]
  sketch plan on xy {
    foot = rect(20, 8, corner: 0.5)
    rest = polygon(pts)
    outline = foot + rest
  }
  body = extrude(plan, 5)
  blend = fillet(edges(body.side(rest.edge[2]), body.side(foot.top)), 1)
}"#;
    let b_cw = run(cw_and_bound).unwrap();
    let d = std::f64::consts::FRAC_1_SQRT_2;
    assert!(
        measure::face_at(&b_cw, Vec3::new(4. - d, 5. - d, 2.5))
            .unwrap()
            .1
            < LINEAR
    );
    assert!(measure::face_at(&b_cw, Vec3::new(-3., 4., 2.5)).unwrap().1 < LINEAR);

    // Face-supported sketch using `outline() + tab` on mirrored `base.bottom` exercises `sketch_supports`.
    let outline_plus_tab = r#"partdown 2
part "OutlineTab" {
  sketch base_s on xy { p = rect(20, 8) }
  base = extrude(base_s, 4)
  sketch boss_s on base.bottom {
    tab = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = outline() + tab
  }
  boss = extrude(boss_s, 5)
  rim = chamfer(edges(boss.end, boss.side(tab.edge[2])), 1)
}"#;
    // tab.edge[2] is 6 mm wide -> chamfer removes 3 mm³ from 20*8*4 + (20*8 + 6*8)*5 = 1680.
    assert!((measure::volume(&run(outline_plus_tab).unwrap()) - 1677.).abs() < 1e-5);

    // Mirrored face-supported sketch with an interior hole (`loop_idx == 1` reversal).
    let mirrored_hole = r#"partdown 2
part "MirroredHole" {
  sketch base_s on xy { p = rect(30, 30) }
  base = extrude(base_s, 4)
  sketch boss_s on base.bottom {
    outer = rect(20, 20)
    hole = rect(8, 8)
    outline = outer - hole
  }
  boss = extrude(boss_s, 5)
  rim = chamfer(edges(boss.end, boss.side(hole.left)), 1)
}"#;
    // 30*30*4 + (400 - 64)*5 - 8*0.5 = 3600 + 1680 - 4 = 5276.
    assert!((measure::volume(&run(mirrored_hole).unwrap()) - 5276.).abs() < 1e-5);

    // Single-profile polygon with consecutive collinear edges uses unified `.merged()` path.
    let single_collinear = r#"partdown 2
part "SingleCollinear" {
  sketch plan on xy {
    p = polygon([[0,0],[5,0],[10,0],[10,10],[0,10]])
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(p.edge[2])), 1)
}"#;
    // 10*10*5 - 10*0.5 = 495.
    assert!((measure::volume(&run(single_collinear).unwrap()) - 495.).abs() < 1e-6);

    // Spread field used both as field and outer boundary (`field.top` resolves unambiguously).
    let spread_field_ok = r#"partdown 2
part "SpreadField" {
  sketch plan on xy {
    field = rect(20, 20)
    peg = rect(2, 2)
    pegs = repeat(peg, at: spread(field, step: 8, margin: 4, stagger: false))
    outline = field - pegs
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(field.top)), 1)
}"#;
    let b_sf = run(spread_field_ok).unwrap();
    assert!(measure::face_at(&b_sf, Vec3::new(0., 9.5, 4.5)).unwrap().1 < LINEAR);
}

#[test]
fn joined_sketch_rejects_consumed_and_ambiguous_sides() {
    let run = |src: &str| evaluate(&parse(src).unwrap(), &Default::default());

    // 1. Fully consumed side (`rest.edge[0]` lies strictly inside `foot`).
    let consumed = r#"partdown 2
part "Consumed" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  body = extrude(plan, 5)
  blend = fillet(edges(body.side(rest.edge[0]), body.side(foot.top)), 1)
}"#;
    let err = run(consumed).unwrap_err().to_string();
    assert!(err.contains("missing profile side"), "unexpected: {err}");

    // 2. Pattern-duplicated profile (`repeat` / `spin`) -> genuinely ambiguous side.
    let patterned = r#"partdown 2
part "Patterned" {
  sketch plan on xy {
    base = rect(24, 8)
    lug = rect(4, 6)
    outline = base + repeat(lug, at: row(from: [-6, 4], to: [6, 4], count: 2))
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(lug.top)), 1)
}"#;
    let err = run(patterned).unwrap_err().to_string();
    assert!(err.contains("ambiguous profile side"), "unexpected: {err}");

    let spun = r#"partdown 2
part "Spun" {
  sketch plan on xy {
    base = rect(8, 8)
    lug = rect(4, 6, center: [0, 5])
    outline = base + spin(lug, count: 2)
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(lug.top)), 1)
}"#;
    let err = run(spun).unwrap_err().to_string();
    assert!(err.contains("ambiguous profile side"), "unexpected: {err}");

    // 3. Same profile referenced twice via `move(...) + move(...)` -> genuinely ambiguous side.
    let reused = r#"partdown 2
part "Reused" {
  sketch plan on xy {
    base = rect(24, 8)
    lug = rect(4, 6)
    outline = base + move(lug, by: [-6, 4]) + move(lug, by: [6, 4])
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(lug.top)), 1)
}"#;
    let err = run(reused).unwrap_err().to_string();
    assert!(err.contains("ambiguous profile side"), "unexpected: {err}");

    // Doubly-nested reuse where an earlier multi-tag group is moved again: distinct
    // instances inside the moved group must remain distinct rather than collapsing.
    let nested_reused = r#"partdown 2
part "NestedReused" {
  sketch plan on xy {
    base = rect(30, 8)
    lug = rect(4, 6)
    pair = move(lug, by: [-6, 4]) + move(lug, by: [6, 4])
    outline = base + move(pair, by: [0, 1]) + move(pair, by: [0, 0])
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(lug.top)), 1)
}"#;
    let err = run(nested_reused).unwrap_err().to_string();
    assert!(err.contains("ambiguous profile side"), "unexpected: {err}");

    // 4. Multiple disjoint contour islands -> ambiguous edge labels across islands.
    let islands = r#"partdown 2
part "Islands" {
  sketch plan on xy {
    a = rect(10, 10)
    b = rect(10, 10, center: [30, 0])
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(a.top)), 1)
}"#;
    let err = run(islands).unwrap_err().to_string();
    assert!(err.contains("ambiguous profile side"), "unexpected: {err}");

    // 5. Composite profile name itself has no primitive side names.
    let composite_name = r#"partdown 2
part "CompositeName" {
  sketch plan on xy {
    foot = rect(20, 8)
    rest = polygon([[-3,0],[3,0],[3,12],[-3,12]])
    outline = foot + rest
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(outline.top)), 1)
}"#;
    assert!(run(composite_name).is_err());

    // 6. Unknown profile name in a composite sketch.
    let unknown_name = composite_name.replace("outline.top", "missing.top");
    assert!(run(&unknown_name).is_err());

    // 7. Post-extrusion cut splitting an extruded side into two B-rep faces.
    let split_by_cut = r#"partdown 2
part "SplitByCut" {
  sketch plan on xy { outline = rect(20, 10) }
  body = extrude(plan, 6)
  sketch notch on xy(6) { p = rect(4, 4, center: [0, 5]) }
  slot = cut(notch, depth: 6)
  rim = chamfer(edges(body.end, body.side(outline.top)), 1)
}"#;
    let err = run(split_by_cut).unwrap_err().to_string();
    assert!(
        err.contains("missing or ambiguous side"),
        "unexpected: {err}"
    );

    // 8. External-kissing subtraction `a - b` removes zero material and must not leak `b.bottom`
    // provenance onto `a`'s untouched boundary.
    let kissing_sub = r#"partdown 2
part "KissingSub" {
  sketch plan on xy {
    a = rect(20, 10)
    b = rect(6, 10, center: [0, 10])
    outline = a - b
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(b.bottom)), 1)
}"#;
    let err = run(kissing_sub).unwrap_err().to_string();
    assert!(err.contains("missing profile side"), "unexpected: {err}");

    // 9. Ellipse-notched composite sketch (`Section::NotchedRect`) reports `lost profile identity`
    // rather than `"ellipse requires a standalone outline"`.
    let ellipse_composite = r#"partdown 2
part "EllipseComposite" {
  sketch plan on xy {
    foot = rect(20, 10)
    notch = ellipse(4, 2, center: [0, 5])
    outline = foot - notch
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(foot.bottom)), 1)
}"#;
    let err = run(ellipse_composite).unwrap_err().to_string();
    assert!(err.contains("lost profile identity"), "unexpected: {err}");

    // 10. Spread field not unioned into output -> `missing profile side`; spread peg -> `ambiguous`.
    let spread_field_only = r#"partdown 2
part "SpreadFieldOnly" {
  sketch plan on xy {
    field = rect(20, 20)
    peg = rect(2, 2)
    outline = repeat(peg, at: spread(field, step: 8, margin: 4, stagger: false))
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(field.top)), 1)
}"#;
    let err = run(spread_field_only).unwrap_err().to_string();
    assert!(err.contains("missing profile side"), "unexpected: {err}");
    let spread_peg_ambig = r#"partdown 2
part "SpreadPegAmbig" {
  sketch plan on xy {
    field = rect(20, 20)
    peg = rect(2, 2)
    pegs = repeat(peg, at: spread(field, step: 8, margin: 4, stagger: false))
    outline = field - pegs
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(peg.top)), 1)
}"#;
    let err = run(spread_peg_ambig).unwrap_err().to_string();
    assert!(err.contains("ambiguous profile side"), "unexpected: {err}");

    // 11. Split named side rejected as `along:` target, while valid `along: body.end` works.
    let along_split = r#"partdown 3
part "AlongSplit" {
  sketch plan on xy {
    foot = rect(20 mm, 8 mm)
    rest = polygon([[-3 mm, 0 mm], [3 mm, 0 mm], [3 mm, 12 mm], [-3 mm, 12 mm]])
    outline = foot + rest
  }
  body = extrude(plan, 5 mm)
  rim = chamfer(edges(body.end, body.side(foot.top)), [1 mm, 2 mm], along: body.side(foot.top))
}"#;
    assert!(
        parse(along_split)
            .and_then(|p| evaluate(&p, &Default::default()))
            .is_err()
    );
    let along_end = along_split.replace("along: body.side(foot.top)", "along: body.end");
    let m_along = evaluate(&parse(&along_end).unwrap(), &Default::default()).unwrap();
    // Two 7 mm top-edge fragments each lose a 1 × 2 / 2 = 1 mm² triangle -> 1040 - 14 = 1026 mm³.
    assert!((m_along.measurements().volume - 1026.).abs() < 1e-5);

    // 12. Out-of-range side index on multi-island sketch reports `missing profile side`, not `ambiguous`.
    let out_of_range_islands = r#"partdown 2
part "BadIdxIslands" {
  sketch plan on xy {
    a = polygon([[0,0],[10,0],[10,10],[0,10]])
    b = rect(10, 10, center: [30, 0])
  }
  body = extrude(plan, 5)
  rim = chamfer(edges(body.end, body.side(a.edge[9])), 1)
}"#;
    let err = run(out_of_range_islands).unwrap_err().to_string();
    assert!(err.contains("missing profile side"), "unexpected: {err}");
}
