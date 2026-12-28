mod common;

use partup::{InspectOptions, compile, compile_at, parse};
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::fs;
use std::process::Command;

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
}

#[test]
fn coaxial_stacks_group_stepped_through_and_blind_bores_and_stepped_shafts() {
    let dir = common::TempDir::new("coaxial_stacks");
    let src = r#"partdown 2
part "SteppedPart" {
  sketch base on xy { r = rect(80, 40) }
  body = extrude(base, 20)
  // Counterbored through-bore at (-20, 0): Ø12 counterbore (depth 6) + Ø6 through bore.
  cb_through = hole(body.top, at: [-20, 0], d: 6, counterbore_d: 12, counterbore_depth: 6)
  // Countersunk blind bore at (0, 0): Ø10 countersink + Ø5 blind depth 12.
  cs_blind = hole(body.top, at: [0, 0], d: 5, depth: 12, countersink_d: 10)
  // Stepped boss shaft at (+22, 0): Ø16 x 8 topped by Ø10 x 6.
  sketch s1 on body.top { c = circle(d: 16, center: [22, 0]) }
  b1 = extrude(s1, 8)
  sketch s2 on b1.top { c = circle(d: 10, center: [22, 0]) }
  b2 = extrude(s2, 6)
}"#;
    let compiled = compile(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
    let rep = compiled.inspect(&InspectOptions {
        stacks: true,
        ..Default::default()
    });
    let stacks = rep.coaxial_stacks.as_ref().unwrap();
    assert!(
        stacks.len() >= 3,
        "expected >=3 coaxial stacks, got {stacks:#?}"
    );

    // 1. Through counterbored bore at x = -20.
    let through_bore = stacks
        .iter()
        .find(|s| s.kind == "bore" && (s.axis_origin_mm[0] - (-20.0)).abs() < 1e-2)
        .expect("missing counterbored through-bore stack");
    assert_eq!(through_bore.through, Some(true), "{through_bore:#?}");
    assert_eq!(through_bore.segments.len(), 2);
    assert!((through_bore.segments[0].diameter_mm[0] - 6.0).abs() < 1e-3);
    assert!((through_bore.segments[1].diameter_mm[0] - 12.0).abs() < 1e-3);
    assert_eq!(
        through_bore.segments[0].transition_to_next,
        Some("step_shoulder")
    );

    // 2. Blind countersunk bore at x = 0.
    let blind_bore = stacks
        .iter()
        .find(|s| s.kind == "bore" && s.axis_origin_mm[0].abs() < 1e-2)
        .expect("missing countersunk blind-bore stack");
    assert_eq!(blind_bore.through, Some(false), "{blind_bore:#?}");
    assert!(
        blind_bore
            .segments
            .iter()
            .any(|seg| seg.surface_kind == "cone" && seg.role == "chamfer"),
        "{blind_bore:#?}"
    );

    // 3. Stepped shaft at x = +22.
    let shaft = stacks
        .iter()
        .find(|s| s.kind == "shaft" && (s.axis_origin_mm[0] - 22.0).abs() < 1e-2)
        .expect("missing stepped shaft stack");
    assert_eq!(shaft.through, None);
    assert_eq!(shaft.segments.len(), 2);
    assert!((shaft.segments[0].diameter_mm[0] - 16.0).abs() < 1e-3);
    assert!((shaft.segments[1].diameter_mm[0] - 10.0).abs() < 1e-3);
    assert_eq!(shaft.segments[0].transition_to_next, Some("step_shoulder"));

    // Spatial `--near` filtering isolates only the stepped shaft.
    let near_rep = compiled.inspect(&InspectOptions {
        stacks: true,
        near: Some(([22.0, 0.0, 26.0], 10.0)),
        ..Default::default()
    });
    assert_eq!(near_rep.coaxial_stacks.as_ref().unwrap().len(), 1);
    assert_eq!(near_rep.coaxial_stacks.as_ref().unwrap()[0].kind, "shaft");

    // Verify CLI `inspect --stacks --json` and `survey --json` on exported STEP.
    let step_path = dir.join("stepped.step");
    fs::write(&step_path, compiled.export_step().unwrap()).unwrap();

    let inspect_out = Command::new(partup_bin())
        .args(["inspect", step_path.to_str().unwrap(), "--stacks", "--json"])
        .output()
        .unwrap();
    assert!(inspect_out.status.success());
    let iv: serde_json::Value = serde_json::from_slice(&inspect_out.stdout).unwrap();
    assert!(iv["coaxial_stacks"].as_array().unwrap().len() >= 3);
    assert!(iv.get("planes").is_none());

    #[cfg(feature = "survey")]
    {
        let survey_out = Command::new(partup_bin())
            .args(["survey", step_path.to_str().unwrap(), "--json"])
            .output()
            .unwrap();
        assert!(survey_out.status.success());
        let sv: serde_json::Value = serde_json::from_slice(&survey_out.stdout).unwrap();
        assert!(sv["coaxial_stacks"].as_array().unwrap().len() >= 3);
    }
}

#[test]
fn blend_chains_separate_convex_rounds_concave_fillets_and_ignore_plain_bores() {
    let src = r#"partdown 2
part "BlendChains" {
  sketch base on xy { r = rect(50, 40, corner: 4) }
  plate = extrude(base, 12)
  sketch boss_sk on plate.top { c = circle(d: 14, center: [0, 0]) }
  boss = extrude(boss_sk, 10)
  top_round = fillet(edges(plate.top, plate.sides), 2)
  foot_fillet = fillet(edges(plate.top, boss.sides), 1.5)
  bore = hole(plate.top, at: [16, 0], d: 6)
}"#;
    let compiled = compile(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
    let rep = compiled.inspect(&InspectOptions {
        blends: true,
        ..Default::default()
    });
    let chains = rep.blend_chains.as_ref().unwrap();

    // Expect a convex R=2.0 chain on the +Z plate perimeter and a concave R=1.5 chain at the boss foot.
    let convex_r2 = chains
        .iter()
        .find(|c| c.sense == "convex" && (c.radius_mm - 2.0).abs() < 1e-2)
        .expect("missing convex R=2.0 top round chain");
    assert!(convex_r2.face_ids.len() >= 4, "{convex_r2:#?}");
    assert!(
        convex_r2.side_normal.is_some_and(|n| n[2] > 0.4),
        "top round should indicate +Z side normal: {convex_r2:#?}"
    );
    assert!(!convex_r2.adjacent_face_ids.is_empty());

    let concave_r15 = chains
        .iter()
        .find(|c| c.sense == "concave" && (c.radius_mm - 1.5).abs() < 1e-2)
        .expect("missing concave R=1.5 boss foot fillet chain");
    assert!(
        concave_r15.side_normal.is_some_and(|n| n[2] > 0.4),
        "boss foot fillet should indicate +Z side normal: {concave_r15:#?}"
    );
    assert!(!concave_r15.adjacent_face_ids.is_empty());

    // The plain Ø6 (R=3.0) through-bore must NOT be misclassified as a blend chain.
    assert!(
        !chains
            .iter()
            .any(|c| c.sense == "concave" && (c.radius_mm - 3.0).abs() < 1e-2),
        "plain Ø6 bore falsely classified as blend chain: {chains:#?}"
    );
}

#[test]
fn cavity_pairings_report_boss_over_cavity_and_pocket_floor_thickness() {
    // Plain solid cube must report zero cavity pairings.
    let cube = compile(
        &parse(
            r#"partdown 2 part "Cube" { sketch s on xy { r = rect(20, 20) } b = extrude(s, 20) }"#,
        )
        .unwrap(),
        &BTreeMap::new(),
    )
    .unwrap();
    let cube_rep = cube.inspect(&InspectOptions {
        cavities: true,
        ..Default::default()
    });
    assert!(cube_rep.cavity_pairings.as_ref().unwrap().is_empty());

    // Plate (z in [0, 14]) with:
    // - Raised boss on top at x = -15 (z in [14, 24]) sitting directly over a blind underside
    //   cavity cut from bottom (depth 8 -> ceiling at z = 8) => boss_cap thickness = 24 - 8 = 16 mm.
    // - Blind top pocket at x = +15 (depth 10 -> floor at z = 4) over bottom face at z = 0
    //   => floor thickness = 4.0 mm.
    let src = r#"partdown 2
part "BossOverCavity" {
  sketch base on xy { r = rect(60, 30) }
  plate = extrude(base, 14)
  sketch boss_sk on plate.top { c = circle(d: 16, center: [-15, 0]) }
  boss = extrude(boss_sk, 10)
  sketch under_sk on plate.bottom { r = rect(14, 14, center: [-15, 0]) }
  under = cut(under_sk, depth: 8)
  sketch pocket_sk on plate.top { r = rect(14, 14, center: [15, 0]) }
  pocket = cut(pocket_sk, depth: 10)
}"#;
    let compiled = compile(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
    let rep = compiled.inspect(&InspectOptions {
        cavities: true,
        ..Default::default()
    });
    let pairings = rep.cavity_pairings.as_ref().unwrap();
    let z_pairings: Vec<_> = pairings
        .iter()
        .filter(|p| p.axis_normal[2].abs() > 0.99)
        .collect();
    assert_eq!(
        z_pairings.len(),
        2,
        "expected exactly 2 Z-axis cavity pairings (boss cap + pocket floor, no false plate.top pairing), got {z_pairings:#?}"
    );

    // Thinnest pairing first: pocket floor (z = 4) over exterior bottom (z = 0) => 4.0 mm.
    let floor_pair = pairings
        .iter()
        .find(|p| (p.cap_thickness_mm - 4.0).abs() < 1e-3 && p.inner_kind == "pocket_floor")
        .expect("missing 4 mm pocket floor pairing");
    assert_eq!(floor_pair.outer_kind, "exterior_face");

    // Boss cap (z = 24) over underside cavity ceiling (z = 8) => 16.0 mm.
    let boss_pair = pairings
        .iter()
        .find(|p| (p.cap_thickness_mm - 16.0).abs() < 1e-3 && p.outer_kind == "boss_cap")
        .expect("missing 16 mm boss-over-cavity pairing");
    assert_eq!(boss_pair.inner_kind, "cavity_ceiling");
    assert!(boss_pair.axis_normal[2] > 0.99);
}

#[test]
fn imported_step_multi_rim_fillet_and_chamfer_keep_valid_geometry_and_reject_impossible_radii() {
    // #208 Section 3: Export a stepped-bore / multi-pocket solid to STEP, re-import it,
    // and apply native `fillet` and `chamfer` across multiple disconnected rims in one call.
    let dir = common::TempDir::new("imported_edge_finish");
    let stock_src = r#"partdown 2
part "Stock" {
  sketch base on xy { r = rect(60, 40) }
  body = extrude(base, 16)
  sketch p1 on body.top { r = rect(14, 14, center: [-14, 0]) }
  pocket1 = cut(p1, depth: 6)
  sketch p2 on body.top { c = circle(d: 12, center: [14, 0]) }
  pocket2 = cut(p2, depth: 8)
}"#;
    let stock = compile(&parse(stock_src).unwrap(), &BTreeMap::new()).unwrap();
    let stock_step = dir.join("stock.step");
    fs::write(&stock_step, stock.export_step().unwrap()).unwrap();

    // Chamfer both the rectangular pocket edge and circular bore rim on the imported STEP in one op.
    let chamfer_part = dir.join("chamfer_imported.part");
    fs::write(
        &chamfer_part,
        r#"partdown 2
part "ChamferImported" {
  s = import("stock.step")
  bevel = chamfer(edges(near: [-14, 7, 16]) + edges(near: [20, 0, 16]), 1.0)
}"#,
    )
    .unwrap();
    let m_ch = compile_at(
        &parse(&fs::read_to_string(&chamfer_part).unwrap()).unwrap(),
        &BTreeMap::new(),
        &chamfer_part,
    )
    .unwrap();
    let b_ch = step::read_part(m_ch.export_step().unwrap().as_bytes(), "chamfer_imp").unwrap();
    assert!(check::check(&b_ch).is_empty());
    assert!(measure::volume(&b_ch) < stock.model().measurements().volume - 5.0);

    // Fillet both disconnected rims on the imported STEP in one op.
    let fillet_part = dir.join("fillet_imported.part");
    fs::write(
        &fillet_part,
        r#"partdown 2
part "FilletImported" {
  s = import("stock.step")
  round = fillet(edges(near: [-14, 7, 16]) + edges(near: [20, 0, 16]), 1.0)
}"#,
    )
    .unwrap();
    let m_fil = compile_at(
        &parse(&fs::read_to_string(&fillet_part).unwrap()).unwrap(),
        &BTreeMap::new(),
        &fillet_part,
    )
    .unwrap();
    let b_fil = step::read_part(m_fil.export_step().unwrap().as_bytes(), "fillet_imp").unwrap();
    assert!(check::check(&b_fil).is_empty());
    assert!(measure::volume(&b_fil) < stock.model().measurements().volume - 2.0);

    // Impossible radius on imported STEP still fails explicitly with E_MODEL/Kernel error.
    let bad_part = dir.join("bad_fillet.part");
    fs::write(
        &bad_part,
        r#"partdown 2
part "BadFillet" {
  s = import("stock.step")
  round = fillet(edges(near: [20, 0, 16]), 50.0)
}"#,
    )
    .unwrap();
    assert!(
        compile_at(
            &parse(&fs::read_to_string(&bad_part).unwrap()).unwrap(),
            &BTreeMap::new(),
            &bad_part,
        )
        .is_err()
    );
}

#[test]
fn review_regressions_filleted_cavities_boss_only_plate_invalid_near_and_internal_web() {
    // 1. Solid plate with raised boss and NO pockets must report ZERO cavity pairings (Blocking #4).
    let boss_only = compile(
        &parse(
            r#"partdown 2 part "BossOnly" {
              sketch s on xy { r = rect(40, 40) }
              plate = extrude(s, 10)
              sketch b on plate.top { c = circle(d: 14) }
              boss = extrude(b, 8)
            }"#,
        )
        .unwrap(),
        &BTreeMap::new(),
    )
    .unwrap();
    assert!(
        boss_only
            .inspect(&InspectOptions {
                cavities: true,
                ..Default::default()
            })
            .cavity_pairings
            .unwrap()
            .is_empty(),
        "boss-only plate with no pockets must not emit false cavity pairings"
    );

    // 2. Filleted blind pocket floor + filleted boss cap must still pair accurately (Blocking #1).
    let filleted_cav = compile(
        &parse(
            r#"partdown 2 part "FilletedCavity" {
              sketch base on xy { r = rect(50, 40) }
              plate = extrude(base, 14)
              sketch boss_sk on plate.top { c = circle(d: 18, center: [0, 0]) }
              boss = extrude(boss_sk, 10)
              boss_top_rnd = fillet(edges(boss.top, boss.sides), 1.5)
              sketch under_sk on plate.bottom { c = circle(d: 14, center: [0, 0]) }
              under = cut(under_sk, depth: 8)
              under_fillet = fillet(edges(under.floor, under.sides), 1.5)
            }"#,
        )
        .unwrap(),
        &BTreeMap::new(),
    )
    .unwrap();
    let fc_rep = filleted_cav.inspect(&InspectOptions {
        cavities: true,
        blends: true,
        ..Default::default()
    });
    let fc_pairings = fc_rep.cavity_pairings.as_ref().unwrap();
    assert_eq!(fc_pairings.len(), 1, "{fc_pairings:#?}");
    assert_eq!(fc_pairings[0].outer_kind, "boss_cap");
    assert_eq!(fc_pairings[0].inner_kind, "cavity_ceiling");
    assert!((fc_pairings[0].cap_thickness_mm - 16.0).abs() < 1e-3);

    // 3. Invalid `near` (NaN / negative radius) must return empty for all 3 structures (Blocking #3).
    for bad_near in [
        ([f64::NAN, 0.0, 0.0], 10.0),
        ([0.0, 0.0, 0.0], f64::NAN),
        ([0.0, 0.0, 0.0], -1e-10),
    ] {
        let bad_rep = filleted_cav.inspect(&InspectOptions {
            stacks: true,
            blends: true,
            cavities: true,
            near: Some(bad_near),
            ..Default::default()
        });
        assert!(bad_rep.coaxial_stacks.unwrap().is_empty());
        assert!(bad_rep.blend_chains.unwrap().is_empty());
        assert!(bad_rep.cavity_pairings.unwrap().is_empty());
    }

    // 4. Opposing top & bottom blind pockets create a single deduplicated internal web pairing.
    let web = compile(
        &parse(
            r#"partdown 2 part "InternalWeb" {
              sketch base on xy { r = rect(40, 40) }
              body = extrude(base, 20)
              sketch top_p on body.top { r = rect(16, 16) }
              p_top = cut(top_p, depth: 8)
              sketch bot_p on body.bottom { r = rect(16, 16) }
              p_bot = cut(bot_p, depth: 7)
            }"#,
        )
        .unwrap(),
        &BTreeMap::new(),
    )
    .unwrap();
    let web_pairings = web
        .inspect(&InspectOptions {
            cavities: true,
            ..Default::default()
        })
        .cavity_pairings
        .unwrap();
    let web_z: Vec<_> = web_pairings
        .iter()
        .filter(|p| p.axis_normal[2].abs() > 0.99)
        .collect();
    assert_eq!(web_z.len(), 1, "{web_z:#?}");
    assert_eq!(web_z[0].outer_kind, "interior_face");
    assert!((web_z[0].cap_thickness_mm - 5.0).abs() < 1e-3);
    // Side walls of both 16x16 pockets sit 12 mm inside the 40x40 exterior side walls.
    assert!(
        web_pairings
            .iter()
            .filter(|p| p.inner_kind == "cavity_wall")
            .all(|p| (p.cap_thickness_mm - 12.0).abs() < 1e-3)
    );

    // 5. Blind stepped bore with filleted bottom floor must report `through == Some(false)` (Medium #7),
    //    and non-Z (X-axis) stepped bore must group cleanly along X.
    let blind_fillet_bore = compile(
        &parse(
            r#"partdown 2 part "BlindFilletBore" {
              sketch base on xy { r = rect(50, 30) }
              body = extrude(base, 20)
              cb = hole(body.top, at: [-10, 0], d: 8, depth: 14, counterbore_d: 14, counterbore_depth: 5)
              f = fillet(edges(near: [-6, 0, 6]), 1.5)
              x_bore = hole(body.right, at: [0, 10], d: 6, counterbore_d: 10, counterbore_depth: 5)
            }"#,
        )
        .unwrap(),
        &BTreeMap::new(),
    )
    .unwrap();
    let bf_stacks = blind_fillet_bore
        .inspect(&InspectOptions {
            stacks: true,
            ..Default::default()
        })
        .coaxial_stacks
        .unwrap();
    let z_blind = bf_stacks
        .iter()
        .find(|s| s.axis[2].abs() > 0.99)
        .expect("missing Z filleted blind bore stack");
    assert_eq!(z_blind.through, Some(false), "{z_blind:#?}");
    let x_through = bf_stacks
        .iter()
        .find(|s| s.axis[0].abs() > 0.99)
        .expect("missing X stepped through-bore stack");
    assert_eq!(x_through.through, Some(true), "{x_through:#?}");

    // 6. CLI `inspect --blends --cavities --json` and human output work end-to-end.
    let dir = common::TempDir::new("inspect_cli_flags");
    let step_path = dir.join("filleted_cav.step");
    fs::write(&step_path, filleted_cav.export_step().unwrap()).unwrap();
    let out = Command::new(partup_bin())
        .args([
            "inspect",
            step_path.to_str().unwrap(),
            "--blends",
            "--cavities",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out.status.success());
    let j: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert!(j["blend_chains"].as_array().unwrap().len() >= 2);
    assert_eq!(j["cavity_pairings"].as_array().unwrap().len(), 1);
    assert!(j.get("coaxial_stacks").is_none());

    let human = Command::new(partup_bin())
        .args(["inspect", step_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(human.status.success());
    let stdout = String::from_utf8_lossy(&human.stdout);
    assert!(stdout.contains("Blend chains") && stdout.contains("Cavity pairings"));
}
