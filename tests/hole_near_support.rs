use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};
use std::f64::consts::PI;

fn build(text: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(text)?, &Default::default())
}

fn assert_geometry(text: &str, volume: f64, min: [f64; 3], max: [f64; 3]) {
    let model = build(text).unwrap();
    let result = model.measurements();
    assert_eq!(result.solids, 1);
    for i in 0..3 {
        assert!((result.bbox_min[i] - min[i]).abs() < 1e-7);
        assert!((result.bbox_max[i] - max[i]).abs() < 1e-7);
    }
    assert!((result.volume - volume).abs() < 1e-6, "{result:?}");
    let exported = step::read_part(export_step(&model).unwrap().as_bytes(), "drill").unwrap();
    assert_eq!(exported.solid_ids().count(), 1);
    assert!(check::check(&exported).is_empty());
    assert!((measure::volume(&exported) - volume).abs() < 1e-6);
}

const PADS: &str = r#"partdown 2
part "Coplanar pads" {
  sketch deck on xy { s = rect(40,20) }
  base = extrude(deck,3)
  sketch stock on xy(3) { p = rect(6,8,center:[-12,2]) + rect(6,8,center:[8,2]) }
  pads = extrude(stock,4)
  bores = hole(pads.near([-12,2,7]), at:[[-12,2],[8,2]], d:2, depth:3)
}"#;

#[test]
fn feature_near_selects_coplanar_pads_and_all_pattern_centres() {
    // Common base 40×20×3, two 6×8×4 pads, two cylindrical blind holes of radius 1 and depth 3.
    let volume = 40. * 20. * 3. + 2. * 6. * 8. * 4. - 6. * PI;
    for version in ["partdown 2", "partdown 3"] {
        let text = PADS.replace("partdown 2", version);
        assert_geometry(&text, volume, [-20., -10., 0.], [20., 10., 7.]);
    }
}

#[test]
fn floor_near_selects_coplanar_blind_cut_floors() {
    let text = r#"partdown 3 part "Pocket floors" {
  sketch plate on xy { s = rect(36,18) }
  base = extrude(plate,8)
  sketch recesses on base.top { s = rect(8,10,center:[-10,0]) + rect(8,10,center:[9,0]) }
  pockets = cut(recesses,depth:2)
  bores = hole(pockets.floor.near([-10,0,6]), at:[[-11,1],[10,-1]], d:2, depth:4)
}"#;
    // Stock 36×18×8 less two 8×10×2 pockets and two radius-1, depth-4 bores.
    assert_geometry(
        text,
        36. * 18. * 8. - 2. * 8. * 10. * 2. - 8. * PI,
        [-18., -9., 0.],
        [18., 9., 8.],
    );
}

#[test]
fn near_uses_existing_principal_face_coordinates_and_world_projection() {
    let text = r#"partdown 2 part "Offset bore" {
  sketch stock on xy { s = rect(18,14,center:[-2,1]) }
  body = extrude(stock,9)
  bore = hole(body.near([7,0,4]), at:[3,5], d:2, depth:4)
}"#;
    // Right face X=7; local [u,v]=[Y,Z]. Cut x=3..7, y=3, z=5.
    let stock = 18. * 14. * 9.;
    let removed = 4. * PI;
    let model = build(text).unwrap();
    assert_geometry(text, stock - removed, [-11., -6., 0.], [7., 8., 9.]);
    let expected_centroid = [
        (-2. * stock - 5. * removed) / (stock - removed),
        (stock - 3. * removed) / (stock - removed),
        (4.5 * stock - 5. * removed) / (stock - removed),
    ];
    for (got, expected) in model
        .measurements()
        .centroid
        .into_iter()
        .zip(expected_centroid)
    {
        assert!((got - expected).abs() < 1e-7);
    }
    // A world point outside the entry plane is projected along the hole axis.
    let world = text.replace("at:[3,5]", "at:[-30,3,5]");
    let other = build(&world).unwrap().measurements();
    for (a, b) in other.centroid.into_iter().zip(expected_centroid) {
        assert!((a - b).abs() < 1e-7);
    }
    // Opposite left face keeps its established local sign reversal.
    let left = text.replace("[7,0,4]", "[-11,0,4]");
    let established = left.replace("body.near", "body.left.near");
    assert_eq!(
        build(&left).unwrap().measurements(),
        build(&established).unwrap().measurements()
    );
}

#[test]
fn feature_near_preserves_countersink_entry_and_bottom_local_coordinates() {
    let text = r#"partdown 3 part "Recessed underside" {
  sketch stock on xy { s = rect(20,16,center:[-2,1]) }
  body = extrude(stock,6)
  bore = hole(body.near([-2,1,0]), at:[-3,2], d:2, countersink_d:4)
}"#;
    // Bottom reverses local V, so the inward pilot is at X=-3,Y=-2.
    // Radius-1 full pilot, plus a 90-degree frustum (r=1,R=2,h=1)
    // minus its radius-1 portion already counted: 6π + (7π/3 - π).
    assert_geometry(
        text,
        20. * 16. * 6. - (6. + 4. / 3.) * PI,
        [-12., -7., 0.],
        [8., 9., 6.],
    );
    let model = build(text).unwrap();
    assert_eq!(
        model.measurements(),
        build(&text.replace("body.near", "body.bottom.near"))
            .unwrap()
            .measurements()
    );
}

#[test]
fn witness_and_every_centre_must_be_on_the_selected_feature_plane() {
    for source in [
        PADS.replace("[-12,2,7]", "[-15,2,7]"),    // edge witness
        PADS.replace("[-12,2,7]", "[-12,2,7.01]"), // off-plane witness
        PADS.replace("pads.near", "base.near"),    // incorrect owner
        PADS.replace("[8,2]], d:", "[0,2]], d:"),  // pattern centre in air
        PADS.replace("[8,2]], d:", "[8,6]], d:"),  // centre on an edge
        PADS.replace("d:2", "d:0"),
        PADS.replace("[-12,2,7]", "[-12,2]"),
    ] {
        let error = build(&source).expect_err(&source);
        assert_eq!(
            error.location().resolve_line_col(&source).map(|p| p.0),
            Some(7)
        );
    }
    // The independently evidenced named-cap extension now accepts the
    // same two physical fragments as the existing unqualified witness.
    // Keep the exact original volume, solid and bounding-box checks.
    assert_geometry(
        &PADS.replace("pads.near(", "pads.top.near("),
        40. * 20. * 3. + 2. * 6. * 8. * 4. - 6. * PI,
        [-20., -10., 0.],
        [20., 10., 7.],
    );
    // Same plane, but a separately constructed feature owns the second pad.
    let other_owner = PADS.replace(" + rect(6,8,center:[8,2])", "")
        .replace("  bores =", "  sketch extra on xy(3) { p = rect(6,8,center:[8,2]) }\n  other = extrude(extra,4)\n  bores =");
    assert!(build(&other_owner).is_err());
    // Lower the other pad's top by a millimetre: it no longer intersects the selected entry plane.
    let lower_pad = other_owner.replace("other = extrude(extra,4)", "other = extrude(extra,3)");
    assert!(build(&lower_pad).is_err());
    let curved = r#"partdown 3 part "Round stock" {
      sketch s on xy { p = circle(r:5) }
      body = extrude(s,8)
      bore = hole(body.near([5,0,4]),at:[0,4],d:2)
    }"#;
    assert!(build(curved).is_err());
}
