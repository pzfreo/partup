mod common;
use partup::{evaluate, parse};

fn original_fixture(blend: &str) -> String {
    // The two circles have radii 10 and 3, with centres 13 apart.
    // Small circle top touches the stock's Z=10 plane tangentially.
    let a = 160_f64.sqrt();
    let y = 10. * a / 13.;
    let z = 10. - 30. / 13.;
    format!("partdown 3 part \"Tangent blend control\" {{
      sketch plan on xz(-25) {{ stock=rect(5,15,center:[0,2.5]) }}
      block=extrude(plan,25)
      sketch notch on yz {{ opening=path([-1,11],line([{a},11]),line([{a},10]),arc([{y},{z}],center:[{a},7],way:ccw),arc([0,0],center:[0,10],way:cw),line([-1,0])) }}
      grips=cut(notch)
      {blend}
    }}")
}

fn model(blend: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(&original_fixture(blend))?, &Default::default())
}

#[test]
fn implicit_cross_feature_rim_selects_sharp_arcs_not_tangent_generator() {
    // Stock volume 1875 - integral of the two circular notch branches
    // over y in [0,sqrt(160)] times the thickness of five.
    let unrounded = model("").unwrap();
    assert!((unrounded.measurements().volume - 1475.7530164028233).abs() < 1e-7);
    let explicit = model("rim=fillet(edges(grips.walls,block.sides,convex),0.8)").unwrap();
    let implicit = model("rim=fillet(edges(grips.walls,block.sides),0.8)").unwrap();
    assert_eq!(implicit.measurements(), explicit.measurements());
    let brep = common::verify_step_volume(&implicit, explicit.measurements().volume, 1e-5);
    assert_eq!(brep.solid_ids().count(), 1);
    let mut major = vec![];
    for face in brep.face_ids() {
        if let springrep::geom::Surface::Torus(t) = &brep.face(face).surface {
            assert!((t.minor - 0.8).abs() < 1e-9);
            major.push(t.major);
        }
    }
    major.sort_by(f64::total_cmp);
    // On each cap the rolling offset increases the cut rim's centre
    // radius 10 to 10.8 and reduces the other 3 to 2.2.
    assert_eq!(major.len(), 4);
    for (actual, expected) in major.into_iter().zip([2.2, 2.2, 10.8, 10.8]) {
        assert!((actual - expected).abs() < 1e-9);
    }
}

#[test]
fn explicit_tangent_edge_is_still_diagnosed() {
    let a = 160_f64.sqrt();
    let blend = format!("rim=fillet(edges(near:[0,{a},10]),0.8)");
    let error = model(&blend).expect_err("explicit tangent edge is invalid");
    assert!(error.location().byte.is_some());
}

#[test]
fn implicit_lateral_pair_is_independent_of_operand_order() {
    for version in [2, 3] {
        let build = |blend: &str| {
            let src =
                original_fixture(blend).replacen("partdown 3", &format!("partdown {version}"), 1);
            evaluate(&parse(&src).unwrap(), &Default::default()).unwrap()
        };
        let forward = build("rim=fillet(edges(grips.walls,block.sides),0.8)");
        let reverse = build("rim=fillet(edges(block.sides,grips.walls),0.8)");
        let explicit = build("rim=fillet(edges(block.sides,grips.walls,convex),0.8)");
        // All three select the same physical circular rim arcs; the
        // coincident tangent generator is not an intended sharp edge.
        assert_eq!(forward.measurements(), reverse.measurements());
        assert_eq!(explicit.measurements(), reverse.measurements());
        let brep = common::verify_step_volume(&reverse, forward.measurements().volume, 1e-5);
        assert_eq!(brep.solid_ids().count(), 1);
    }
}
