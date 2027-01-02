mod common;
use partup::{evaluate, parse};
use springrep::{geom::Surface, math::Vec3, measure};

fn model(version: u8, body: &str) -> partup::Result<partup::Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Projected support\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn principal_world_anchor_projects_only_along_normal() {
    for version in [2, 3] {
        for z in [100, -100] {
            let m = model(version,&format!("sketch stock on xy(5) {{ p=rect(20,20) }} base=extrude(stock,4) sketch tool on base.top at [2,-3,{z}] {{ q=rect(4,2) }} recess=cut(tool,depth:2)")).unwrap();
            // 20*20*4 - 4*2*2; floor Z7 and unchanged tangential
            // coordinates (2,-3), even for distant anchor Z.
            let b = common::verify_step_volume(&m, 1584., 1e-7);
            assert_eq!(b.solid_ids().count(), 1);
            assert!(b.face_ids().any(|f| {
                let Surface::Plane(p) = &b.face(f).surface else {
                    return false;
                };
                let a = measure::face_bbox(&b, f);
                (p.frame.origin.z - 7.).abs() < 1e-8
                    && a.min.x.abs() < 1e-8
                    && (a.max.x - 4.).abs() < 1e-8
                    && (a.min.y + 4.).abs() < 1e-8
                    && (a.max.y + 2.).abs() < 1e-8
            }));
        }
    }
}

const OBLIQUE_STOCK: &str = "frame seed=place(origin:[3,7,5],z:[0,-0.6,0.8],x:[1,0,0]) sketch s on seed { p=rect(20,16,center:[0,8]) } base=extrude(s,4)";

#[test]
fn oblique_physical_support_has_world_origin_projection_and_nested_floor() {
    // n=(0,-.6,.8), v=(0,.8,.6), original placed frame Q=(3,7,5)
    // has Q·n=-.2, Q·v=8.6. Base end h=3.8. On a physical
    // support (4,15) is world tangential, not relative to Q.
    let src = format!(
        "{OBLIQUE_STOCK} sketch first on base.end {{ p=rect(5,4,center:[4,15]) }} pocket=cut(first,depth:1)"
    );
    let m = model(3, &src).unwrap();
    let b = common::verify_step_volume(&m, 1260., 1e-6);
    let n = Vec3::new(0., -0.6, 0.8);
    let v = Vec3::new(0., 0.8, 0.6);
    assert_eq!(b.solid_ids().count(), 1);
    assert!(b.face_ids().any(|id| {
        let Surface::Plane(p) = &b.face(id).surface else {
            return false;
        };
        let a = measure::face_bbox(&b, id);
        let c = (a.min + a.max) * 0.5;
        (p.frame.z.dot(n).abs() - 1.).abs() < 1e-8
            && (c.dot(n) - 2.8).abs() < 1e-8
            && (c.dot(v) - 15.).abs() < 1e-8
            && (c.x - 4.).abs() < 1e-8
            && (a.max.x - a.min.x - 5.).abs() < 1e-8
    }));
    // Explicit P=(5,12,9) projects onto first floor h=2.8.
    // P·v=15, so its tangential coordinates are (5,15), not
    // the previous placed-frame origin. Removing 2*1*.5 yields1259.
    let nested = format!(
        "{src} sketch second on pocket.floor at [5,12,9] {{ q=rect(2,1) }} pocket2=cut(second,depth:0.5)"
    );
    let m = model(3, &nested).unwrap();
    let b = common::verify_step_volume(&m, 1259., 1e-6);
    assert_eq!(b.solid_ids().count(), 1);
    assert!(b.face_ids().any(|id| {
        let Surface::Plane(p) = &b.face(id).surface else {
            return false;
        };
        let a = measure::face_bbox(&b, id);
        let c = (a.min + a.max) * 0.5;
        (p.frame.z.dot(n).abs() - 1.).abs() < 1e-8
            && (c.dot(n) - 2.3).abs() < 1e-8
            && (c.dot(v) - 15.).abs() < 1e-8
            && (c.x - 5.).abs() < 1e-8
            && (a.max.x - a.min.x - 2.).abs() < 1e-8
    }));
}

#[test]
fn near_witness_selects_support_independently_of_anchor() {
    // Stock end h=3.8; Q+4n+6v is [3,9.4,11.8],
    // strictly inside its planar end. Anchor [4,12,9] has
    // tangential coordinates(4,15) and normal coordinate zero.
    let src = format!(
        "{OBLIQUE_STOCK} sketch p on base.near([3,9.4,11.8]) at [4,12,9] {{ q=circle(r:1) }} hole=cut(p,depth:1)"
    );
    let m = model(3, &src).unwrap();
    let b = common::verify_step_volume(&m, 1280. - std::f64::consts::PI, 1e-6);
    assert_eq!(b.solid_ids().count(), 1);
}

#[test]
fn zero_pair_and_invalid_anchor_controls() {
    let src = "sketch s on xy { p=rect(10,10) } base=extrude(s,4)";
    let m = model(
        2,
        &format!("{src} sketch p on base.top at [0,0] {{ q=rect(2,3) }} pocket=cut(p,depth:1)"),
    )
    .unwrap();
    common::verify_step_volume(&m, 394., 1e-7);
    for anchor in ["[1,2]", "[1]", "[1,2,3,4]"] {
        assert!(
            model(
                3,
                &format!(
                    "{src} sketch p on base.top at {anchor} {{ q=rect(2,3) }} pocket=cut(p,depth:1)"
                )
            )
            .is_err()
        );
    }
}

#[test]
fn negative_cap_and_named_planar_side_preserve_their_geometry() {
    let m=model(3,"sketch stock on xy(5) { p=rect(20,20) } base=extrude(stock,4) sketch tool on base.bottom at [4,-3,100] { q=rect(2,1,center:[1,2]) } pocket=cut(tool,depth:1)").unwrap();
    let b = common::verify_step_volume(&m, 1598., 1e-7);
    // Existing bottom basis: +X,-Y, outward -Z. Center offset
    // (1,2) makes the floor center (5,-5,6).
    assert!(b.face_ids().any(|id| {
        let Surface::Plane(_) = &b.face(id).surface else {
            return false;
        };
        let a = measure::face_bbox(&b, id);
        let c = (a.min + a.max) * 0.5;
        (c - Vec3::new(5., -5., 6.)).norm() < 1e-8
            && (a.max.x - a.min.x - 2.).abs() < 1e-8
            && (a.max.y - a.min.y - 1.).abs() < 1e-8
    }));
    let m=model(3,"sketch s on xy { outline=polygon([[-5,-5],[5,-5],[5,5],[-5,5]]) } base=extrude(s,4) sketch p on base.side(outline.edge[1]) at [20,1,2] { q=circle(r:0.5) } pocket=cut(p,depth:1)").unwrap();
    let b = common::verify_step_volume(&m, 400. - std::f64::consts::PI * 0.25, 1e-7);
    // Right-side physical x=5, inward cutter reaches x=4. Its
    // circular axis retains the projected y=1,z=2 coordinates.
    assert!(b.face_ids().any(|id| {
        let Surface::Cylinder(c) = &b.face(id).surface else {
            return false;
        };
        (c.radius - 0.5).abs() < 1e-9
            && (c.frame.z.x.abs() - 1.).abs() < 1e-9
            && (c.frame.origin.y - 1.).abs() < 1e-8
            && (c.frame.origin.z - 2.).abs() < 1e-8
    }));
}

#[test]
fn oblique_named_side_uses_extrusion_axis_as_horizontal_tangent() {
    // A 10 by 6 rectangle in YZ, first side direction (0,.6,.8),
    // outward n=(0,-.8,.6), extruded 8 along X. The projected
    // anchor P=(4,-5,10) reaches (4,3,4) on the named side.
    // Local offset (1,.5) retains horizontal +X and upward v.
    let m=model(3,"sketch s on yz { outline=polygon([[0,0],[6,8],[10.8,4.4],[4.8,-3.6]]) } base=extrude(s,8) sketch p on base.side(outline.edge[0]) at [4,-5,10] { q=rect(4,2,center:[1,0.5]) } pocket=cut(p,depth:1)").unwrap();
    let b = common::verify_step_volume(&m, 472., 1e-6);
    let n = Vec3::new(0., -0.8, 0.6);
    assert!(b.face_ids().any(|id| {
        let Surface::Plane(p) = &b.face(id).surface else {
            return false;
        };
        let a = measure::face_bbox(&b, id);
        let c = (a.min + a.max) * 0.5;
        (p.frame.z.dot(n).abs() - 1.).abs() < 1e-8
            && (c - Vec3::new(5., 4.1, 3.8)).norm() < 1e-8
            && (a.max.x - a.min.x - 4.).abs() < 1e-8
    }));
}

#[test]
fn reversed_chronological_caps_keep_physical_support_with_anchors() {
    // Downward stock runs from Z8 to Z5. Its chronological end
    // is the lower cap and the start is the upper cap, regardless
    // of a new anchor (including the centered zero pair).
    for version in [2, 3] {
        for (role, expected_min, expected_max) in [("end", 3., 8.), ("start", 5., 10.)] {
            for at in ["", " at [0,0]", " at [0,0,23]"] {
                let src = format!(
                    "sketch stock on xy(8) {{ p=rect(10,10) }} base=extrude(stock,3,down:true) sketch q on base.{role}{at} {{ p=rect(2,3) }} boss=extrude(q,2)"
                );
                let m = model(version, &src).unwrap();
                let b = common::verify_step_volume(&m, 312., 1e-7);
                assert_eq!(b.solid_ids().count(), 1);
                common::assert_close(m.measurements().bbox_min[2], expected_min, 1e-8);
                common::assert_close(m.measurements().bbox_max[2], expected_max, 1e-8);
            }
        }
    }
}

#[test]
fn cardinal_anchor_projection_preserves_small_normal_coordinate() {
    // A cardinal projection replaces the normal coordinate exactly;
    // subtracting and readding a huge normal coordinate loses Z11.
    for version in [2, 3] {
        for z in [1e18, -1e18] {
            let src = format!(
                "sketch s on xy(7) {{ p=rect(10,10) }} base=extrude(s,4) sketch q on base.top at [1,-2,{z}] {{ p=rect(2,3) }} boss=extrude(q,1)"
            );
            let m = model(version, &src).unwrap();
            let b = common::verify_step_volume(&m, 406., 1e-7);
            assert_eq!(b.solid_ids().count(), 1);
            common::assert_close(m.measurements().bbox_min[2], 7., 1e-8);
            common::assert_close(m.measurements().bbox_max[2], 12., 1e-8);
        }
    }
}

#[test]
fn oblique_projection_rejects_unresolved_normal_cancellation() {
    let body = format!(
        "{OBLIQUE_STOCK} sketch q on base.end at [3,-600000000000000000,800000000000000000] {{ p=rect(1,1) }} boss=extrude(q,1)"
    );
    let err = model(3, &body).unwrap_err();
    assert!(err.message().contains("cannot resolve the support plane"));
    assert!(err.location().byte.is_some());
}
