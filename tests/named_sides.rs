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
