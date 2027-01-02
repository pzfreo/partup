use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, topo::Brep};

fn build(version: u8, body: &str) -> partup::Result<Brep> {
    let src = format!("partdown {version} part \"Open rim\" {{ {body} }}");
    let model = evaluate(&parse(&src)?, &Default::default())?;
    let exported = export_step(&model)?;
    let read = step::read(exported.as_bytes(), "roundtrip").unwrap();
    assert!(read.rejected.is_empty());
    assert!(check::check(&read.brep).is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    Ok(read.brep)
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} vs {expected}");
}

#[test]
fn named_plane_opening() {
    for version in [2, 3] {
        for selector in ["stock.side(edge[1])", "stock.side(outline.edge[1])"] {
            let stock = "sketch p on xy { outline=polygon([[-7,-4.5],[7,-4.5],[7,4.5],[-7,4.5]]) } stock=extrude(p,7)";
            let body = format!("{stock} cup=shell(open:{selector},wall:1.2)");
            let b = build(version, &body).unwrap();
            close(measure::volume(&b), 14. * 9. * 7. - 12.8 * 6.6 * 4.6);
            // The selected +X aperture is empty at its center, but the rim
            // and three perpendicular offset inner walls remain material faces.
            assert!(measure::face_at(&b, Vec3::new(7., 0., 3.5)).unwrap().1 > 2.);
            for point in [
                Vec3::new(7., 4., 3.5),
                Vec3::new(-5.8, 0., 3.5),
                Vec3::new(0., 3.3, 3.5),
                Vec3::new(0., 0., 1.2),
            ] {
                assert!(measure::face_at(&b, point).unwrap().1 < 1e-7);
            }
        }
    }
}

#[test]
fn sloped_side_and_prior_finish() {
    let stock =
        "sketch p on xy { outline=polygon([[0,0],[10,0],[10,8],[0,3]]) } stock=extrude(p,6)";
    let b = build(
        2,
        &format!("{stock} cup=shell(open:stock.side(outline.edge[2]),wall:1)"),
    )
    .unwrap();
    // Top sloped opening contributes no inward plane. The inward footprint
    // spans x=1..9 above y=1, below y=3+x/2: area=36, inner height=4.
    close(measure::volume(&b), 55. * 6. - 36. * 4.);
    let beveled = format!(
        "{stock} bevel=chamfer(edges(stock.side(outline.edge[0]),stock.side(outline.edge[1])),0.4)"
    );
    let named = build(
        2,
        &format!("{beveled} cup=shell(open:stock.side(outline.edge[2]),wall:1)"),
    )
    .unwrap();
    let witness = build(
        2,
        &format!("{beveled} cup=shell(open:stock.near([5,5.5,3]),wall:1)"),
    )
    .unwrap();
    close(measure::volume(&named), measure::volume(&witness));
}

#[test]
fn non_xy_and_reversed_stock() {
    for version in [2, 3] {
        let stock = "sketch p on yz { outline=polygon([[-7,-4.5],[7,-4.5],[7,4.5],[-7,4.5]]) } stock=extrude(p,7,down:true)";
        let b = build(
            version,
            &format!("{stock} cup=shell(open:stock.side(outline.edge[1]),wall:1.2)"),
        )
        .unwrap();
        close(measure::volume(&b), 14. * 9. * 7. - 12.8 * 6.6 * 4.6);
    }
}

#[test]
fn invalid_openings() {
    let stock = "sketch p on xy { outline=polygon([[0,0],[8,0],[8,6],[0,6]]) } stock=extrude(p,5)";
    for selector in [
        "stock.side(outline.edge[8])",
        "stock.side(other.edge[1])",
        "missing.side(outline.edge[1])",
        "stock.side(outline.edge[1])+stock.right",
        "stock.side(outline.edge[1.5])",
        "stock.side(outline.edge[1.00000000000000001])",
        "stock.side(edge[1e-1000])",
    ] {
        assert!(
            build(2, &format!("{stock} cup=shell(open:{selector},wall:1)")).is_err(),
            "{selector}"
        );
    }
}

#[test]
fn vanishing_convex_corner_offsets() {
    // The two left corners round a 12 by 8 outline. The right
    // opening retains its sharp corners. Wall 2.5 removes the
    // radius-2 inner round entirely and leaves radius 0.5 for r=3.
    for radius in [2., 3.] {
        let stock = format!(
            "sketch p on xy {{ outline=polygon([[-6,-4],[6,-4],[6,4],[-6,4]],corner:[{radius},0,0,{radius}]) }} stock=extrude(p,10)"
        );
        let opening = "cup=shell(open:stock.side(outline.edge[1]),wall:2.5)";
        let corner_factor = 1. - std::f64::consts::PI / 4.;
        let remaining_radius = (radius - 2.5_f64).max(0.);
        let cavity = (9.5 * 3. - 2. * remaining_radius.powi(2) * corner_factor) * 5.;
        let outer = (12. * 8. - 2. * radius * radius * corner_factor) * 10.;
        let result = build(3, &format!("{stock} {opening}")).unwrap();
        close(measure::volume(&result), outer - cavity);

        let beveled = format!(
            "{stock} bevel=chamfer(edges(stock.start+stock.end,stock.side(outline.edge[0])+stock.side(outline.edge[2])+stock.side(outline.edge[3])),0.5)"
        );
        let outer_beveled = build(3, &beveled).unwrap();
        let result = build(3, &format!("{beveled} {opening}")).unwrap();
        // A 0.5 mm orthogonal bevel's inward plane is redundant after
        // a 2.5 mm inset on both adjoining retained supports.
        close(
            measure::volume(&result),
            measure::volume(&outer_beveled) - cavity,
        );
    }
}

#[test]
fn redundant_short_support_inset() {
    // At the clipped top-left corner, x >= -3.5 and y <= 1.5
    // imply -x+y <= 5, stricter than the inset diagonal
    // -x+y <= 9 - 2.5*sqrt(2). Both radius-.5 rounds disappear.
    let stock = "sketch p on xy { outline=polygon([[-6,-4],[6,-4],[6,4],[-5,4],[-6,3]],corner:[0,0,0,0.5,0.5]) } stock=extrude(p,10)";
    let opening = "cup=shell(open:stock.side(outline.edge[1]),wall:2.5)";
    let theta = std::f64::consts::PI / 4.;
    let outer = (96. - 0.5 - 0.5 * ((theta / 2.).tan() - theta / 2.)) * 10.;
    let cavity = 9.5 * 3. * 5.;
    let result = build(3, &format!("{stock} {opening}")).unwrap();
    close(measure::volume(&result), outer - cavity);

    let beveled = format!(
        "{stock} bevel=chamfer(edges(stock.start+stock.end,stock.side(outline.edge[0])+stock.side(outline.edge[2])+stock.side(outline.edge[3])+stock.side(outline.edge[4])),0.25)"
    );
    let outer_beveled = build(3, &beveled).unwrap();
    let result = build(3, &format!("{beveled} {opening}")).unwrap();
    close(
        measure::volume(&result),
        measure::volume(&outer_beveled) - cavity,
    );
}

#[test]
fn surviving_round_beside_collapsed_supports() {
    // Independent mixed convex outline: the unit corner clip is redundant
    // after the 2.5 inset, but the opposite radius-3 round becomes radius .5.
    let stock = "sketch p on yz { outline=polygon([[-8,-6],[8,-6],[8,6],[-7,6],[-8,5]],corner:[3,0,0,0.5,0.5]) } stock=extrude(p,12,both:true)";
    let bevel = format!(
        "{stock} bevel=chamfer(edges(stock.start+stock.end,stock.side(outline.edge[0])+stock.side(outline.edge[2])+stock.side(outline.edge[3])+stock.side(outline.edge[4])),0.25)"
    );
    let result = build(
        3,
        &format!("{bevel} cup=shell(open:stock.side(outline.edge[1]),wall:2.5)"),
    )
    .unwrap();
    let before = build(3, &bevel).unwrap();
    let area = 13.5 * 7. - 0.25 * (1. - std::f64::consts::PI / 4.);
    close(
        measure::volume(&result),
        measure::volume(&before) - 7. * area,
    );
}

#[test]
fn a_consumed_opening_is_not_an_enclosed_void() {
    // The diagonal opening is x+y=30.5. At wall 2.2 the retained
    // planes x<=15.8 and y<=11.8 imply a maximum sum of 27.6.
    // With a clip of 4.4 the diagonal is exactly tangent instead.
    for version in [2, 3] {
        for clip in [1.5, 4.4] {
            for corner in ["", ",corner:[0.5,0,0,0,0]"] {
                let stock = format!(
                    "sketch p on xy {{ outline=polygon([[0,0],[18,0],[18,{}],[{},14],[0,14]]{corner}) }} stock=extrude(p,9)",
                    14. - clip,
                    18. - clip
                );
                let opening = "cup=shell(open:stock.side(outline.edge[2]),wall:2.2)";
                assert!(build(version, &format!("{stock} {opening}")).is_err());
                let bevel = "bevel=chamfer(edges(stock.start+stock.end,stock.side(outline.edge[0])+stock.side(outline.edge[4])),0.2)";
                assert!(build(version, &format!("{stock} {bevel} {opening}")).is_err());
            }
        }
        let stock =
            "sketch p on xy {outline=polygon([[0,0],[18,0],[18,14],[0,14]])} stock=extrude(p,8)";
        assert!(
            build(
                version,
                &format!("{stock} cup=shell(open:stock.side(edge[1]),wall:4)")
            )
            .is_err()
        );
    }
}

#[test]
fn a_small_positive_opening_and_multiple_openings_survive() {
    // The 4.5 mm clip leaves a .1 x sqrt(2) aperture along the
    // diagonal after the 2.2 inset of its adjoining supports.
    let stock = "sketch p on xy { outline=polygon([[0,0],[18,0],[18,9.5],[13.5,14],[0,14]]) } stock=extrude(p,9)";
    let result = build(
        3,
        &format!("{stock} cup=shell(open:stock.side(edge[2]),wall:2.2)"),
    )
    .unwrap();
    let cavity = (13.6 * 9.6 - 0.5 * 0.1 * 0.1) * 4.6;
    close(
        measure::volume(&result),
        (252. - 0.5 * 4.5 * 4.5) * 9. - cavity,
    );

    let box_stock =
        "sketch p on xy { outline=polygon([[0,0],[14,0],[14,9],[0,9]]) } stock=extrude(p,7)";
    let result = build(
        2,
        &format!("{box_stock} cup=shell(open:stock.side(edge[1])+stock.side(edge[2]),wall:1.2)"),
    )
    .unwrap();
    close(measure::volume(&result), 14. * 9. * 7. - 12.8 * 7.8 * 4.6);
}
