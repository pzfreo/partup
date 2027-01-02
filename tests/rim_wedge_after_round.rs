mod common;
use partup::{compile, parse};
use springrep::geom::Curve;
use std::f64::consts::PI;

fn prior() -> String {
    "sketch s on xz { p=rect(20,12,center:[0,6]) } body=extrude(s,18,both:true) soft=fillet(edges(body.front+body.back,body.sides),2)".into()
}

fn expected() -> (f64, f64) {
    // In central y ∈ [-7,7] the cross section is 20×12.
    // Outside the center, each half of the mitered perpendicular
    // cylinders clips all four rectangle supports by d(u)=2−√(4−u²).
    let prior = 14. * 240. + 2. * (480. - 64. * (4. - PI) + 32. * (5. / 3. - PI / 2.));
    // At any y, each of the two equal corner wedges cuts a triangle
    // with legs 1−2d, provided this is positive. Integrate the two
    // triangles over y, with U=√(4−1.5²), and retain the stock.
    let u = 1.75_f64.sqrt();
    let removed = 14.
        + 2. * (25. * u
            - 4. / 3. * u.powi(3)
            - 12. * (0.5 * u * (4. - u * u).sqrt() + 2. * (u / 2.).asin()));
    (prior, prior - removed)
}

#[test]
fn rounded_mitered_stock_is_independently_verified() {
    let src = format!(
        "partdown 3 part \"Original prior rounds\" {{ {} }}",
        prior()
    );
    let model = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
    common::assert_close(model.model().measurements().volume, expected().0, 1e-6);
    common::verify_step_text_volume(&model.export_step().unwrap(), expected().0, 1e-6);
}

#[test]
fn straight_bottom_bevel_terminates_on_prior_perpendicular_cylinders() {
    for version in [2, 3] {
        let src = format!(
            "partdown {version} part \"Original rounded rim\" {{ {} bed=chamfer(edges(body.bottom),1) }}",
            prior()
        );
        let model = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
        assert_eq!(model.topology().solids, 1);
        common::assert_close(model.model().measurements().volume, expected().1, 1e-6);
        let brep =
            common::verify_step_text_volume(&model.export_step().unwrap(), expected().1, 1e-6);
        let ellipses: Vec<_> = brep
            .edge_ids()
            .filter_map(|id| match &brep.edge(id).curve {
                Some(Curve::Ellipse(e)) => Some(e),
                _ => None,
            })
            .collect();
        let bevel_ellipses: Vec<_> = ellipses
            .iter()
            .filter(|e| (e.frame.origin.x.abs() - e.frame.origin.z - 9.).abs() < 1e-7)
            .collect();
        assert_eq!(bevel_ellipses.len(), 8);
        for e in bevel_ellipses {
            common::assert_close(e.major, 2. * 2_f64.sqrt(), 1e-7);
            common::assert_close(e.minor, 2., 1e-7);
        }
        for x in [-9.5, 9.5] {
            for y in [-1., 1.] {
                let p = springrep::math::Vec3::new(x, y * (7. + 1.75_f64.sqrt()), 0.5);
                assert!(
                    brep.vertex_ids()
                        .any(|id| brep.vertex(id).point.dist(p) < 1e-7)
                );
            }
        }
    }
}

#[test]
fn one_selected_edge_only_removes_its_own_bounded_wedge() {
    let source = format!(
        "partdown 3 part \"One wedge\" {{ {} bed=chamfer(edges(near:[-10,0,0]),1) }}",
        prior()
    );
    let model = compile(&parse(&source).unwrap(), &Default::default()).unwrap();
    let (before, both) = expected();
    let volume = (before + both) / 2.;
    common::assert_close(model.model().measurements().volume, volume, 1e-6);
    common::verify_step_text_volume(&model.export_step().unwrap(), volume, 1e-6);
}

#[test]
fn unrelated_material_is_not_clipped_by_an_unbounded_bevel_plane() {
    let source = format!(
        "partdown 3 part \"Independent remote stock\" {{ {} sketch remote on xz(25) {{ p=rect(2,2,center:[-9.5,1]) }} remote_body=extrude(remote,2) bed=chamfer(edges(body.bottom),1) }}",
        prior()
    );
    assert!(
        compile(&parse(&source).unwrap(), &Default::default())
            .unwrap_err()
            .byte_offset()
            .is_some()
    );
}
