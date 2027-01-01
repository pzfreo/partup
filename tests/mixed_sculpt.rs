mod common;
use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;
fn mixed(a: &str, b: &str, round: f64, detail: f64) -> partup::Result<Model> {
    let src = format!(
        "partdown 2 part \"Twin posts\" {{body=sculpt([slab(rect(10,6),2,on:xy,round:{round}),{a},{b}],blend:0,detail:{detail})}}"
    );
    evaluate(&parse(&src)?, &Default::default())
}
#[test]
fn twin_posts() {
    let a = "limb([[-2,0,-2],[-2,0,2]],d:[2,2])";
    let b = "limb([[2,0,2],[2,0,-2]],d:[2,2])";
    // Each capsule exposes two unit cylinders and two hemispheres.
    // In each rounded end the area is (10-2t)(6-2t), where
    // t = r - sqrt(r²-z²). Integrate both ends including the corners.
    for r in [0., 0.5] {
        let expected = 120. - (4. - PI) * 16. * r * r
            + 8. * (5. / 3. - PI / 2.) * r * r * r
            + 2. * PI * (2. + 4. / 3.);
        let m = mixed(a, b, r, 0.15).unwrap().measurements();
        assert_eq!(m.solids, 1);
        assert!(
            (m.volume / expected - 1.).abs() < 0.01,
            "{} vs {expected}",
            m.volume
        );
        assert!(
            m.centroid.into_iter().all(|v| v.abs() < 0.01),
            "{:?}",
            m.centroid
        );
        let swapped = mixed(b, a, r, 0.15).unwrap().measurements();
        assert_eq!(m.volume, swapped.volume);
    }
    assert!(mixed(a, b, 1.1, 0.2).is_err());
    assert!(mixed(a, b, -0.5, 0.2).is_err());
    assert!(mixed(a, b, 0., 0.0001).is_err());
}

fn spheres(bindings: &str, items: &str) -> partup::Result<Model> {
    sculpt(bindings, items, 0.16)
}

fn sculpt(bindings: &str, items: &str, detail: f64) -> partup::Result<Model> {
    let src = format!(
        "partdown 2 part \"Mirror\" {{ param diameter:length=4 {bindings} body=sculpt([{items}],blend:0,detail:{detail}) }}"
    );
    evaluate(&parse(&src)?, &Default::default())
}

#[test]
fn symmetric_groups() {
    // Two radius-2 spheres separated by 2 overlap in two height-1 caps.
    let expected = 2. * (32. * PI / 3. - PI * (2. - 1. / 3.));
    let model = spheres("", "ball([-1,0,0],d:4),ball([1,0,0],d:4)").unwrap();
    let explicit = model.measurements();
    assert!((explicit.volume / expected - 1.).abs() < 0.01);
    let brep = common::read_valid_step(&export_step(&model).unwrap());
    assert_eq!(brep.solid_ids().count(), 1);
    common::assert_close(springrep::measure::volume(&brep), explicit.volume, 1e-6);
    for (defs, items) in [
        ("", "ball([1,0,0],d:diameter,pair:true)"),
        ("", "group([ball([1,0,0],d:4),ball([-1,0,0],d:4)],blend:0)"),
        (
            "let halves=formula(is:group([group([ball([1,0,0],d:diameter)],blend:0)],pair:true))",
            "halves()",
        ),
    ] {
        let actual = spheres(defs, items).unwrap().measurements();
        assert_eq!(actual.solids, 1);
        assert!((actual.volume - explicit.volume).abs() < 1e-7);
        assert!(actual.centroid.iter().all(|x| x.abs() < 0.01));
        for (v, e) in actual.dimensions.iter().zip([6., 4., 4.]) {
            assert!((v - e).abs() < 0.02);
        }
    }
    for item in [
        "group([])",
        "group([ball([0,0,0],d:1)],blend:-1)",
        "ball([0,0,0],d:1,pair:true,pair:false)",
        "group([ball([1,0,0],d:1,pair:true)],pair:true)",
    ] {
        assert!(spheres("", item).is_err());
    }
}

#[test]
fn standing_slabs() {
    for (plane, item, dimensions) in [
        (
            "xz",
            "limb([[2,-2,0],[2,2,0]],d:[2,2],pair:true)",
            [10., 6., 6.],
        ),
        (
            "yz",
            "limb([[-2,2,0],[2,2,0]],d:[2,2]),limb([[-2,-2,0],[2,-2,0]],d:[2,2])",
            [6., 10., 6.],
        ),
    ] {
        let model = sculpt(
            "",
            &format!("slab(rect(10,6),2,on:{plane},round:0),{item}"),
            0.12,
        )
        .unwrap();
        let actual = model.measurements();
        let expected = 120. + 2. * PI * (2. + 4. / 3.);
        assert_eq!(actual.solids, 1);
        assert!((actual.volume / expected - 1.).abs() < 0.01);
        for (d, e) in actual.dimensions.iter().zip(dimensions) {
            assert!((d - e).abs() < 0.03, "{plane}: {d} vs {e}");
        }
        assert!(actual.centroid.iter().all(|x| x.abs() < 0.01));
    }
}

#[test]
fn crossed_slabs_and_limb() {
    // Orthogonal 8 by 4 by 2 slabs share a 2 by 4 by 2 box. A radius
    // 0.5 capsule centred on y contributes two 1 mm ends and a sphere.
    let a = "slab(rect(8,4),2,on:xy,round:0)";
    let b = "slab(rect(4,8),2,on:yz,round:0)";
    let c = "limb([[0,-3,0],[0,3,0]],d:[1,1])";
    let expected = 112. + PI * (0.5 + 1. / 6.);
    for items in [format!("{a},{c},{b}"), format!("{c},{b},{a}")] {
        let m = sculpt("", &items, 0.11).unwrap().measurements();
        assert_eq!(m.solids, 1);
        assert!((m.volume / expected - 1.).abs() < 0.01, "{}", m.volume);
        assert!(m.centroid.iter().all(|x| x.abs() < 0.01));
        for (actual, expected) in m.dimensions.into_iter().zip([8., 7., 8.]) {
            assert!((actual - expected).abs() < 0.05, "{actual} vs {expected}");
        }
    }
    assert!(sculpt("", &format!("{c},slab(rect(8,4),2,on:xy,round:1.1)"), 0.2).is_err());
}

#[test]
fn turned_slab_tools() {
    // Turn the long side of a 4 by 2 tool into the vertical direction,
    // then cut a 1 by 2 through slot at each of x = +/- 2.
    let stock = "slab(rect(8,6),2,on:xy,round:0)";
    let tool = "slab(rect(4,2),1,on:xy,turn:[0,90 deg,0],at:[2,0,0],pair:true)";
    let src = format!("{stock},cut([{tool}],blend:0)");
    for s in [src.clone(),src.replace(tool,"slab(rect(1,2),4,on:xy,turn:[0,0,0],at:[2,0,0]),slab(rect(1,2),4,on:xy,turn:[0,0,0],at:[-2,0,0])")]{
        let m=sculpt("",&s,0.125).unwrap().measurements();
        assert_eq!(m.solids,1);
        assert!((m.volume/88.-1.).abs()<0.01,"{}",m.volume);
        assert!(m.centroid.iter().all(|x|x.abs()<0.01));
    }
    for bad in [
        format!("cut([{tool}],blend:0)"),
        src.replace("blend:0", "blend:-1"),
        src.replace("90 deg", "90 mm"),
        src.replace("rect(4,2)", "rect(0,2)"),
    ] {
        assert!(spheres("", &bad).is_err());
    }
}

#[test]
fn added_extrusion_expands_the_sculpt_grid() {
    // The XZ slab covers the negative-Y hemisphere. Its exposed complement
    // is a hemisphere centred 3R/8 above the equatorial plane.
    let src = r#"partdown 2 part "Mount" {
        dome=sculpt([ball([0,0,0],d:4)],blend:0,detail:0.15)
        sketch foot on xz {plate=rect(6,6)}
        base=extrude(foot,4)
    }"#;
    let m = evaluate(&parse(src).unwrap(), &Default::default())
        .unwrap()
        .measurements();
    let cap = 16. * PI / 3.;
    let expected = 144. + cap;
    assert_eq!(m.solids, 1);
    assert!((m.volume / expected - 1.).abs() < 0.01, "{}", m.volume);
    assert!((m.centroid[1] - (-288. + cap * 0.75) / expected).abs() < 0.02);
    assert!((m.dimensions[1] - 6.).abs() < 0.03);
    let error = sculpt(
        "",
        "slab(rect(12,12),5,on:yz,round:3),ball([0,0,0],d:4)",
        0.25,
    )
    .unwrap_err();
    assert!(error.to_string().contains("maximum 2.5 mm"));
}

#[test]
fn translated_group_formula() {
    // A 10 x 6 x 2 plate with a through bore of radius 1 and a
    // radius-1 post. The post protrudes two units, plus two hemispheres.
    let plate = "slab(rect(10,6)-circle(r:1,center:[-2,0]),2,on:xy,round:0)";
    let post = "limb([[2,0,-2],[2,0,2]],d:[2,2])";
    let expected = 120. + 4. * PI / 3.;
    let defs = format!("let fixture=formula(dx,is:group([{plate},{post}],at:[dx,-2,1]))");
    let mut volumes = vec![];
    for (bindings, items) in [
        (defs.clone(), "fixture(diameter)".to_string()),
        (
            String::new(),
            format!("group([{post},{plate}],at:[4,-2,1])"),
        ),
        (
            String::new(),
            format!("group([group([{plate},{post}],at:[1,0,0])],at:[3,-2,1])"),
        ),
    ] {
        let m = sculpt(&bindings, &items, 0.16).unwrap();
        let q = m.measurements();
        assert_eq!(q.solids, 1);
        assert!((q.volume / expected - 1.).abs() < 0.01, "{}", q.volume);
        let moment = 2. * (2. * PI + 2. * PI + 4. * PI / 3.);
        for (a, b) in q
            .centroid
            .into_iter()
            .zip([4. + moment / expected, -2., 1.])
        {
            assert!((a - b).abs() < 0.02, "{a} vs {b}");
        }
        volumes.push(q.volume);
    }
    assert!(volumes.iter().all(|v| (v - volumes[0]).abs() < 1e-7));
    for bad in ["fixture()", "fixture(1,2)", "fixture(10 deg)"] {
        assert!(sculpt(&defs, bad, 0.2).is_err());
    }
}

#[test]
fn paired_placed_slabs() {
    let slab = "slab(rect(4,6),2,on:yz,round:0)";
    let pair = format!("group([{slab}],at:[0.5,1,2],pair:true)");
    let m = sculpt("", &pair, 0.15).unwrap().measurements();
    assert!((m.volume / 72. - 1.).abs() < 0.01);
    for (a, b) in m.centroid.into_iter().zip([0., 1., 2.]) {
        assert!((a - b).abs() < 0.01);
    }
    assert!(sculpt("", &pair.replace("round:0", "round:1.1"), 0.2).is_err());
    assert!(sculpt("", &pair.replace("pair:true", "at:[0,0,0]"), 0.2).is_err());
    let tiny = "group([slab(rect(1,1),0.000001,on:xy,round:0),ball([0,0,0],d:2)])";
    assert!(
        sculpt("", tiny, 0.2)
            .err()
            .unwrap()
            .to_string()
            .contains("no slab interior")
    );
}

#[test]
fn grouped_slab_blend_stays_local() {
    // Two identical slabs at blend 0.8 give d - 0.8/4 everywhere.
    // The result is a box dilated by a ball of radius 0.2.
    let s = "slab(rect(4,4),4,on:xy,round:0)";
    let shape = format!("group([{s},{s}],blend:0.8,at:[-3,4,2])");
    let q = sculpt("", &shape, 0.12).unwrap().measurements();
    let r = 0.2;
    let expected = 64. + 96. * r + 12. * PI * r * r + 4. * PI * r * r * r / 3.;
    assert!((q.volume / expected - 1.).abs() < 0.01, "{}", q.volume);
    for (actual, want) in q.centroid.into_iter().zip([-3., 4., 2.]) {
        assert!((actual - want).abs() < 0.01);
    }
}

#[test]
fn omitted_blend_and_turned_placed_slabs() {
    // Partdown 3: sculpt with omitted `blend:` defaults to sharp union (blend = 0),
    // preserving exact nominal radius-2 paired balls at x = +-5 mm.
    let balls_src = r#"
partdown 3
part "OmittedBlendBalls" {
  lumps = sculpt([ball([5 mm, 0, 0], d: 4 mm, pair: true)], detail: 0.16 mm)
}
"#;
    let balls = evaluate(&parse(balls_src).unwrap(), &Default::default()).unwrap();
    let bm = balls.measurements();
    let expected_balls_vol = 2. * (4. / 3.) * PI * 8.;
    // Centre spacing 10 mm minus the two radius-2 spheres leaves a 6 mm gap.
    assert_eq!(bm.solids, 2);
    assert!(
        (bm.volume / expected_balls_vol - 1.).abs() < 0.015,
        "{} vs {expected_balls_vol}",
        bm.volume
    );
    for (got, want) in bm.dimensions.into_iter().zip([14., 4., 4.]) {
        assert!((got - want).abs() < 0.15, "{got} vs {want}");
    }
    let brep = common::read_valid_step(&export_step(&balls).unwrap());
    assert_eq!(brep.solid_ids().count(), 2);
    // Origin lies in the 6 mm air gap midway between the two radius-2 balls at x = +-5 mm.
    let gap = springrep::measure::face_at(&brep, springrep::math::Vec3::ZERO)
        .unwrap()
        .1;
    assert!((gap - 3.0).abs() < 0.15, "center gap {gap} vs 3.0");

    // Partdown 2: single slab with omitted `blend:`, `turn: [0, 0, 90 deg]`, and `at: [0, 0, 0]`
    // swaps the 10 mm and 8 mm in-plane extents of the elliptical slab while preserving volume.
    let base_src = r#"
partdown 2
part "UnturnedSlab" {
  body = sculpt([slab(ellipse(10, 8), 4, on: xy, round: 0.5)], detail: 0.25)
}
"#;
    let turned_src = r#"
partdown 2
part "TurnedSlab" {
  body = sculpt([slab(ellipse(10, 8), 4, on: xy, round: 0.5, turn: [0, 0, 90 deg], at: [0, 0, 0])], detail: 0.25)
}
"#;
    let base_m = evaluate(&parse(base_src).unwrap(), &Default::default())
        .unwrap()
        .measurements();
    let turned_m = evaluate(&parse(turned_src).unwrap(), &Default::default())
        .unwrap()
        .measurements();
    assert_eq!(turned_m.solids, 1);
    assert!(
        (turned_m.volume / base_m.volume - 1.).abs() < 0.005,
        "turned {} vs base {}",
        turned_m.volume,
        base_m.volume
    );
    assert!(
        (base_m.dimensions[0] - 10.).abs() < 0.15 && (base_m.dimensions[1] - 8.).abs() < 0.15,
        "base dims {:?}",
        base_m.dimensions
    );
    assert!(
        (turned_m.dimensions[0] - 8.).abs() < 0.15
            && (turned_m.dimensions[1] - 10.).abs() < 0.15
            && (turned_m.dimensions[2] - 4.).abs() < 0.15,
        "turned dims {:?}",
        turned_m.dimensions
    );

    // Translated + rotated slab with omitted `round:` and `detail:` before `blend:`.
    let shifted_src = r#"
partdown 2
part "ShiftedTurnedSlab" {
  body = sculpt([slab(rect(6, 4), 2, on: xy, turn: [90 deg, 0, 0], at: [3, -2, 5])], detail: 0.2, blend: 0)
}
"#;
    let shifted = evaluate(&parse(shifted_src).unwrap(), &Default::default())
        .unwrap()
        .measurements();
    assert_eq!(shifted.solids, 1);
    assert!(
        (shifted.volume / 48. - 1.).abs() < 0.02,
        "{}",
        shifted.volume
    );
    // Rotating 6(X) x 4(Y) x 2(Z) by +90 deg about X gives 6(X) x 2(Y) x 4(Z) centered at [3, -2, 5].
    for (got, want) in shifted.dimensions.into_iter().zip([6., 2., 4.]) {
        assert!((got - want).abs() < 0.15, "{got} vs {want}");
    }
    for (got, want) in shifted.centroid.into_iter().zip([3., -2., 5.]) {
        assert!((got - want).abs() < 0.05, "{got} vs {want}");
    }

    // Trailing comma on a single unturned slab, paired slab, rotated ellipse, compound ellipse-minus-rect,
    // and turned blend:0 slab blended into a larger-blend ball (verifying halo expansion).
    let trailing = evaluate(
        &parse(
            "partdown 2 part \"Trail\" { b = sculpt([slab(rect(4,4), 2, on: xy),], detail: 0.15) }",
        )
        .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    let untrailing = evaluate(
        &parse(
            "partdown 2 part \"NoTrail\" { b = sculpt([slab(rect(4,4), 2, on: xy)], detail: 0.15) }",
        )
        .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    assert!((trailing.volume - untrailing.volume).abs() < 1e-9);
    assert!(
        (trailing.volume / 32. - 1.).abs() < 0.02,
        "{}",
        trailing.volume
    );

    let paired_slab = evaluate(
        &parse("partdown 2 part \"PairSlab\" { b = sculpt([slab(rect(2, 4), 2, on: xy, at: [4, 0, 0], pair: true)], detail: 0.12) }")
            .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    assert!(
        (paired_slab.volume / 32. - 1.).abs() < 0.03,
        "paired_slab vol {}",
        paired_slab.volume
    );
    assert!(paired_slab.centroid.iter().all(|c| c.abs() < 0.02));

    // Rotated ellipse (`Section::OrientedEllipses` exact SDF) and `ellipse + rect` (`Section::RectUnion`
    // exercising `approximate_ellipses`).
    let rot_ellipse = evaluate(
        &parse("partdown 2 part \"RotEll\" { b = sculpt([slab(turn(ellipse(10, 6), 90 deg), 2, on: xy, round: 0)], detail: 0.2) }")
            .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    assert!(
        (rot_ellipse.dimensions[0] - 6.).abs() < 0.2
            && (rot_ellipse.dimensions[1] - 10.).abs() < 0.2
    );
    assert!((rot_ellipse.volume / (PI * 5. * 3. * 2.) - 1.).abs() < 0.02);

    let compound_ellipse = evaluate(
        &parse("partdown 2 part \"CompEll\" { b = sculpt([slab(ellipse(10, 6) + rect(4, 10), 2, on: xy, round: 0)], detail: 0.2) }")
            .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    assert!(
        compound_ellipse.volume > PI * 5. * 3. * 2. + 10.0,
        "compound ellipse+rect vol {}",
        compound_ellipse.volume
    );

    // Turned slab with blend:0 followed by a ball with blend:2 must smoothly fillet across the slab AABB.
    let blended_turned = evaluate(
        &parse("partdown 2 part \"Halo\" { b = sculpt([slab(rect(6, 4), 2, on: xy, turn: [0, 0, 90 deg], blend: 0), ball([2.5, 0, 0], d: 3, blend: 2)], detail: 0.2) }")
            .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    let sharp_turned = evaluate(
        &parse("partdown 2 part \"Sharp\" { b = sculpt([slab(rect(6, 4), 2, on: xy, turn: [0, 0, 90 deg], blend: 0), ball([2.5, 0, 0], d: 3, blend: 0)], detail: 0.2) }")
            .unwrap(),
        &Default::default(),
    )
    .unwrap()
    .measurements();
    assert!(
        blended_turned.volume > sharp_turned.volume + 1.0,
        "expected smooth fillet halo volume {} > sharp {}",
        blended_turned.volume,
        sharp_turned.volume
    );

    // Negative controls: missing detail, duplicate option, negative blend on slab.
    for bad in [
        "partdown 3 part \"Bad\" { b = sculpt([ball([0,0,0], d: 4)], blend: 0) }",
        "partdown 2 part \"Bad\" { b = sculpt([ball([0,0,0], d: 4)], detail: 0.5, detail: 0.5) }",
        "partdown 2 part \"Bad\" { b = sculpt([slab(rect(4,4), 2, on: xy, turn: [0,0,0], turn: [0,0,0])], detail: 0.5) }",
        "partdown 2 part \"Bad\" { b = sculpt([slab(rect(4,4), 2, on: xy, blend: -1)], detail: 0.5) }",
    ] {
        assert!(
            parse(bad)
                .and_then(|p| evaluate(&p, &Default::default()))
                .is_err(),
            "{bad}"
        );
    }
}

#[test]
fn uniform_limb_scalar_diameter() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Diagonal capsule" {{
                param radius:length = 1.5 mm
                body = sculpt([limb([[-4,2,-1],[-1,6,-1],[2,10,-1]], d:2*radius)], blend:0, detail:0.12)
            }}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let m = model.measurements();
        // Length = sqrt(6² + 8²) = 10. The three collinear centres
        // give one cylinder and two hemispheres of radius 1.5.
        let expected = PI * (2.25 * 10. + 4. / 3. * 1.5_f64.powi(3));
        assert_eq!(m.solids, 1);
        assert!((m.volume / expected - 1.).abs() < 0.015);
        for (actual, expected) in m.bbox_min.into_iter().zip([-5.5, 0.5, -2.5]) {
            common::assert_close(actual, expected, 0.04);
        }
        for (actual, expected) in m.bbox_max.into_iter().zip([3.5, 11.5, 0.5]) {
            common::assert_close(actual, expected, 0.04);
        }
        let explicit = source.replace("d:2*radius", "d:[2*radius,2*radius,2*radius]");
        let other = evaluate(&parse(&explicit).unwrap(), &Default::default()).unwrap();
        assert_eq!(model.first, other.first);
        assert_eq!(m, other.measurements());
        let readback = common::read_valid_step(&export_step(&model).unwrap());
        assert_eq!(readback.solid_ids().count(), 1);
    }
}

#[test]
fn uniform_limb_single_ellipsoid_station() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Elliptical capsule" {{
                body = sculpt([limb([[8,-8,-4],[8,-3,-4]], d:[[4,3,2]])], blend:0, detail:0.1)
            }}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let m = model.measurements();
        // The limb sweeps an ellipse of radii 2 and 1 along Y for
        // 5 mm, capped by two half ellipsoids of radii 2, 1.5, 1.
        let expected = PI * (2. * 1. * 5. + 4. / 3. * 2. * 1.5 * 1.);
        assert_eq!(m.solids, 1);
        assert!((m.volume / expected - 1.).abs() < 0.015);
        for (actual, expected) in m.bbox_min.into_iter().zip([6., -9.5, -5.]) {
            common::assert_close(actual, expected, 0.04);
        }
        for (actual, expected) in m.bbox_max.into_iter().zip([10., -1.5, -3.]) {
            common::assert_close(actual, expected, 0.04);
        }
        let explicit = source.replace("d:[[4,3,2]]", "d:[[4,3,2],[4,3,2]]");
        let other = evaluate(&parse(&explicit).unwrap(), &Default::default()).unwrap();
        assert_eq!(model.first, other.first);
        assert_eq!(m, other.measurements());
    }
}

#[test]
fn uniform_limb_with_overlapping_pair() {
    // Reflection through YZ joins the overlapping centre segments into
    // one length-6 segment. Radius 1 gives a cylinder and two hemispheres.
    let m = sculpt("", "limb([[-0.5,2,3],[3,2,3]],d:2,pair:true)", 0.1)
        .unwrap()
        .measurements();
    assert_eq!(m.solids, 1);
    assert!((m.volume / (PI * (6. + 4. / 3.)) - 1.).abs() < 0.015);
    for (actual, expected) in m.bbox_min.into_iter().zip([-4., 1., 2.]) {
        common::assert_close(actual, expected, 0.04);
    }
    for (actual, expected) in m.bbox_max.into_iter().zip([4., 3., 4.]) {
        common::assert_close(actual, expected, 0.04);
    }
}

#[test]
fn uniform_limb_with_disjoint_pair() {
    let model = sculpt("", "limb([[8,-8,-4],[8,-3,-4]],d:[[4,3,2]],pair:true)", 0.1).unwrap();
    // Each capsule has an elliptical cylindrical portion of area 2π
    // and length 5, and a complete ellipsoid of volume 4π. The centres
    // lie at x = ±8, radii are 2 in X, so the solids have a 12 mm gap.
    let m = model.measurements();
    assert_eq!(m.solids, 2);
    assert!((m.volume / (28. * PI) - 1.).abs() < 0.015);
    for (actual, expected) in m.bbox_min.into_iter().zip([-10., -9.5, -5.]) {
        common::assert_close(actual, expected, 0.04);
    }
    for (actual, expected) in m.bbox_max.into_iter().zip([10., -1.5, -3.]) {
        common::assert_close(actual, expected, 0.04);
    }
    let readback = common::read_valid_step(&export_step(&model).unwrap());
    assert_eq!(readback.solid_ids().count(), 2);
}

#[test]
fn uniform_limb_invalid_diameters_retain_diagnostics() {
    for version in [2, 3] {
        for diameter in [
            "[3]",
            "[1,2,3]",
            "0",
            "-2",
            "90 deg",
            "[[4,0,2]]",
            "[[4,3,2],[4,3,2],[4,3,2]]",
        ] {
            let source = format!(
                "partdown {version} part \"Invalid\" {{\n body=sculpt([limb([[0,0,0],[0,2,0]],d:{diameter})],detail:0.2)\n}}"
            );
            let error = parse(&source)
                .and_then(|part| evaluate(&part, &Default::default()))
                .unwrap_err();
            assert!(error.byte_offset().is_some(), "{diameter}: {error}");
        }
        let malformed = format!(
            "partdown {version} part \"Invalid\" {{\n body=sculpt([limb([[0,0,0],[0,2,0]],d:[[4,3]])],detail:0.2)\n}}"
        );
        let error = parse(&malformed).unwrap_err();
        assert_eq!(error.line(), Some(2));
        assert!(error.column().is_some());
    }
}
