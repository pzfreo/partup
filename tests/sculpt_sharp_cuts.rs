mod common;

use partup::{Compiled, compile, parse};
use std::f64::consts::PI;

fn sampled(source: &str) -> Compiled {
    compile(&parse(source).unwrap(), &Default::default()).unwrap()
}

fn solid(source: &str) -> String {
    format!(
        "partdown 3 part \"Independent sharp cut\" {{ body=sculpt([{source}],blend:0,detail:0.2) }}"
    )
}

fn sphere(r: f64) -> f64 {
    4. * PI * r.powi(3) / 3.
}

fn check_removed(stock: &str, cut: &str, removed: f64, voids: usize, genus: usize) -> Compiled {
    let base = sampled(&solid(stock));
    let current = sampled(&solid(&format!("{stock},{cut}")));
    let a = base.model().measurements();
    let b = current.model().measurements();
    common::assert_close(a.volume - b.volume, removed, removed * 0.08);
    let top = current.topology();
    assert_eq!((top.solids, top.shells, top.voids), (1, 1 + voids, voids));
    assert_eq!(top.genus, genus);
    for (x, y) in a.dimensions.into_iter().zip(b.dimensions) {
        common::assert_close(x, y, 0.21);
    }
    current
}

#[test]
fn omitted_zero_ball_is_an_enclosed_cavity_and_matches_explicit_zero() {
    let stock = "slab(rect(12,10),8,on:xy)";
    let current = check_removed(stock, "cut(ball([0,0,0],d:4))", sphere(2.), 1, 0);
    let explicit = sampled(&solid(&format!("{stock},cut(ball([0,0,0],d:4),blend:0)")));
    assert_eq!(
        current.export_step().unwrap(),
        explicit.export_step().unwrap()
    );
    let m = current.model().measurements();
    let brep = common::verify_step_text_volume(&current.export_step().unwrap(), m.volume, 1e-5);
    let id = brep.solid_ids().next().unwrap();
    assert_eq!(brep.solid(id).shells.len() - brep.solid(id).outer, 1);
    let v2 = solid(&format!("{stock},cut(ball([0,0,0],d:4))")).replace("partdown 3", "partdown 2");
    let model = sampled(&v2);
    assert_eq!(model.topology().voids, 1);
    common::assert_close(model.model().measurements().volume, m.volume, 1e-6);
}

#[test]
fn sharp_limb_removes_capsule_and_through_bore() {
    let stock = "slab(rect(12,10),8,on:xy)";
    check_removed(
        stock,
        "cut(limb([[-2,0,0],[2,0,0]],d:[2,2]),blend:0)",
        4. * PI + sphere(1.),
        1,
        0,
    );
    check_removed(
        stock,
        "cut(limb([[0,0,-7],[0,0,7]],d:4))",
        8. * 4. * PI,
        0,
        1,
    );
}

#[test]
fn rotated_non_xy_slab_and_separate_spheres_have_expected_void_ownership() {
    let stock = "slab(rect(12,10),8,on:xy)";
    check_removed(
        stock,
        "cut(slab(rect(3,2),4,on:yz,turn:[15 deg,30 deg,17 deg],at:[0,0,0]))",
        24.,
        1,
        0,
    );
    check_removed(
        stock,
        "cut(ball([-2,0,0],d:3)),cut(ball([2,0,0],d:3))",
        2. * sphere(1.5),
        2,
        0,
    );
}

#[test]
fn unresolved_cut_never_silently_disappears() {
    // The tiny sphere is wholly enclosed and has positive volume. The
    // requested spacing is too coarse for a direct interior sample.
    let source = "partdown 3 part \"Tiny cavity\" { body=sculpt([slab(rect(8,9),6,on:xy),cut(ball([0.13,0.17,0.19],d:0.08))],blend:0,detail:0.5) }";
    match compile(&parse(source).unwrap(), &Default::default()) {
        Ok(model) => assert_eq!(model.topology().voids, 1),
        Err(error) => assert!(error.byte_offset().is_some()),
    }
}

#[test]
fn unresolved_nonzero_default_is_diagnosed() {
    for cut in [
        "cut(ball([0,0,0],d:2))",
        "cut(ball([0,0,0],d:2),blend:0.2)",
        "cut(ball([0,0,0],d:2,blend:0.2),blend:0)",
    ] {
        let source = format!(
            "partdown 3 part \"Unknown cut blend\" {{body=sculpt([ball([0,0,0],d:10),{cut}],blend:0.6,detail:0.2)}}"
        );
        let result = parse(&source).and_then(|part| compile(&part, &Default::default()));
        assert!(result.unwrap_err().byte_offset().is_some());
    }
}

#[test]
fn shallow_surface_cut_has_a_material_witness_without_interior_lattice_overlap() {
    // The top is at z=3.2, a radius-2.4 capsule is centred at z=4.2.
    // Its circular cap removes 10*(r² acos(1/r)-sqrt(r²-1)) mm³.
    // The requested grid has no material node inside the shallow groove:
    // the last interior z plane is about 0.8392. The boundary itself
    // crosses the cutter and the signed field still moves its zero set.
    let stock = "slab(rect(16,10),6.4,on:xy)";
    let cut = "cut(limb([[0,-8,4.2],[0,8,4.2]],d:4.8))";
    let expected = 10. * (2.4_f64.powi(2) * (1. / 2.4_f64).acos() - (2.4_f64.powi(2) - 1.).sqrt());
    let source = |detail: f64, body: &str| {
        format!(
            "partdown 3 part \"Shallow groove\" {{body=sculpt([{body}],blend:0,detail:{detail})}}"
        )
    };
    let original = sampled(&source(2.4, stock));
    let cut_coarse = sampled(&source(2.4, &format!("{stock},{cut}")));
    let measured =
        original.model().measurements().volume - cut_coarse.model().measurements().volume;
    assert!(
        measured > expected * 0.25 && measured < expected * 2.0,
        "removed {measured}, analytic {expected}"
    );
    assert_eq!(cut_coarse.topology().solids, 1);
    let fine = sampled(&source(0.25, stock));
    let cut_fine = sampled(&source(0.25, &format!("{stock},{cut}")));
    common::assert_close(
        fine.model().measurements().volume - cut_fine.model().measurements().volume,
        expected,
        expected * 0.1,
    );
}

#[test]
fn provably_remote_tiny_cut_does_not_refine_unaffected_material() {
    let a = sampled(
        "partdown 3 part \"Remote cut\" {body=sculpt([ball([0,0,0],d:6)],blend:0,detail:0.3)}",
    );
    let b = sampled(
        "partdown 3 part \"Remote cut\" {body=sculpt([ball([0,0,0],d:6),cut(ball([100,0,0],d:0.0001))],blend:0,detail:0.3)}",
    );
    assert_eq!(a.export_step().unwrap(), b.export_step().unwrap());
    // The boxes overlap, but the centre distance exceeds the sum of radii.
    let diagonal = sampled(
        r#"partdown 3 part "Remote cut" {body=sculpt([ball([0,0,0],d:6),cut(ball([2.9,2.9,0],d:0.0001))],blend:0,detail:0.3)}"#,
    );
    assert_eq!(a.export_step().unwrap(), diagonal.export_step().unwrap());
}

#[test]
fn offset_ellipsoidal_through_bore_refines_unresolved_sampled_fans() {
    // The cutter's entire XZ projection is inside the stock projection:
    // (1.48/2.2)^2+(1.73/2.4)^2 < 1. Its y-axis spans both exterior
    // crossings of the stock; the interior bore must form one handle.
    // The coarse and first finer grids can produce pinched vertex fans.
    let source = "partdown 3 part \"Offset ellipsoidal bore\" { body=sculpt([ball([0,0,0],d:[4.4,3.8,4.8]),cut(ball([0.78,-1.3,0.93],d:[1.4,10,1.6]))],blend:0,detail:0.42) }";
    let current = sampled(source);
    let topology = current.topology();
    assert_eq!(
        (
            topology.solids,
            topology.shells,
            topology.voids,
            topology.genus
        ),
        (1, 1, 0, 1)
    );
    let volume = current.model().measurements().volume;
    assert!(volume < 4. * PI * 2.2 * 1.9 * 2.4 / 3.);
    let brep = common::verify_step_text_volume(&current.export_step().unwrap(), volume, 1e-5);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn contained_second_sharp_cutter_is_field_redundant() {
    // Smaller centre distance plus radius <2. Its signed sphere field
    // is everywhere greater than the first cutter's, hence redundant.
    let a = sampled(
        "partdown 3 part \"Contained cut\" { body=sculpt([slab(rect(8,8),8,on:xy),cut(ball([0,0,0],d:4))],blend:0,detail:0.3) }",
    );
    let b = sampled(
        "partdown 3 part \"Contained cut\" { body=sculpt([slab(rect(8,8),8,on:xy),cut(ball([0,0,0],d:4)),cut(ball([1,0,0],d:0.0001))],blend:0,detail:0.3) }",
    );
    assert_eq!(a.export_step().unwrap(), b.export_step().unwrap());
}

#[test]
fn positive_spherical_stock_wall_must_not_become_an_open_cut() {
    for x in [1.99, 2.0] {
        let source = format!(
            "partdown 3 part \"Spherical stock clearance\" {{body=sculpt([ball([0,0,0],d:6),cut(ball([{x},0,0],d:2))],blend:0,detail:0.3)}}"
        );
        match compile(&parse(&source).unwrap(), &Default::default()) {
            Ok(model) => {
                assert!(
                    x < 2.,
                    "a point-contact cavity has unresolved manifold topology"
                );
                assert_eq!(model.topology().voids, 1, "strictly positive wall was lost");
            }
            Err(err) => assert!(err.byte_offset().is_some()),
        }
    }
}
