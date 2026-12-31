//! Clean-room cross-track integration test for Epic #331 (#326, #327, #328, #329, #330).
//!
//! Combines all five December 31, 2026 public-syntax tracks into one original multi-part
//! dosing-actuator assembly:
//! - Track A (#326): Partdown 3 `mL` volume parameter & `Volume / Area -> Length` math,
//!   `check capacity(cup.top) >= dose`, `made by print(..., infill: 25%, in_place: true)`,
//!   part-level `warning "..."`, `font: sans`, `hole(place(...), thread: "M2.5")`,
//!   `edges(socket.wall, block.top)`, and AP242 `flatness` + asymmetric `size(..., plus:, minus:)`.
//! - Track B (#329): External & internal helical `thread(...)`, `fit = threaded(..., pitch:)`,
//!   `fit = pressed(..., by:)`, fit-pair collision/audit exemptions, and deferred Partdown 3
//!   `check no_collisions(sweep: [])`.
//! - Track C (#327): Cylindrical `extrude(label, ..., wrap: cup.sides)` with `font: sans` text.
//! - Track D (#328): `close = revolute(...)` passive 4-bar linkage solver (`free: true`),
//!   `joint = planar(...)` with `m` / `cm` trailing range units, qualified sub-assembly
//!   `pose` coordinates (`sub.stage.x`, `sub.stage`), and `physics = friction(...) / spring(...)`.
//! - Track E (#330): Shifted pinion (`gear(12, module: 1.5 mm, shift: 0.5)`), lofted bevel
//!   mitre gear (`gear(..., cone: 45 deg)` + `loft([big, small])`), and rounded stroked
//!   nonlinear spline path (`round(stroke(..., spline(...), width: ...), ...)`).

mod common;

use common::TempDir;
use partup::{
    AssemblyOptions, AuditOptions, AuditSeverity, PhysicsKind, compile_assembly,
    compile_assembly_pose, compile_report, parse,
};
use std::collections::BTreeMap;

const VESSEL_PART: &str = r#"partdown 3
part "DosingVessel" {
  param dose = 10 mL in 5..30 mL
  warning "Rinse food-contact cavity before first use"
  made by print(walls: 3, infill: 25%, in_place: true)

  let inner_r = 12 mm
  let cav_h = dose / (3.141592653589793 * inner_r * inner_r) + 4 mm
  let cup_h = cav_h + 4 mm

  sketch neck_sk on xy { c = circle(d: 20 mm) }
  neck = extrude(neck_sk, 6 mm)
  neck_threads = thread(neck.sides, pitch: 2 mm)

  sketch cup_sk on xy(6 mm) { c = circle(d: 32 mm) }
  cup = extrude(cup_sk, cup_h)

  sketch cav_sk on cup.top { c = circle(d: 24 mm) }
  cav = cut(cav_sk, depth: cav_h)

  sketch label on xz {
    mark = text("10", height: 5 mm, font: sans, at: [0, 14 mm], align: center)
  }
  emboss = extrude(label, 0.6 mm, wrap: cup.sides)

  lug_pilot = hole(
    place(origin: [13 mm, 0, 6 mm], z: [0, 0, -1], x: [1, 0, 0]),
    at: [[0, 0]],
    thread: "M2.5",
    depth: 2 mm
  )

  frame mate = place(origin: [0, 0, 6 mm], z: [0, 0, -1], x: [1, 0, 0])
  check capacity(cup.top) >= dose
}
"#;

const BASE_PART: &str = r#"partdown 3
part "ActuatorBase" {
  // Minor diameter for M20x2 internal thread: 20 - 2 * 0.541266 * 2 ≈ 17.835 mm
  sketch body_sk on xy {
    plate = rect(90 mm, 50 mm, corner: 4 mm)
    badge = move(
      round(stroke([0, 0], spline([[6 mm, 2 mm], [12 mm, 0]]), width: 2 mm), 0.3 mm),
      by: [22 mm, 16 mm]
    )
    outline = plate + badge
  }
  block = extrude(body_sk, 16 mm)

  sketch sock_sk on block.top {
    c = circle(d: 17.835 mm, center: [-24 mm, 0])
  }
  socket = cut(sock_sk, depth: 8 mm)
  mouth = chamfer(edges(socket.wall, block.top), 0.5 mm)
  sock_threads = thread(socket.wall, pitch: 2 mm, from: block.top)

  pin_bore = hole(block.top, at: [[0 mm, -18 mm]], d: 6 mm, depth: 10 mm)

  sketch pinion_sk on block.top {
    g = move(gear(12, module: 1.5 mm, shift: 0.5), by: [30 mm, -14 mm])
  }
  pinion_boss = extrude(pinion_sk, 3 mm)

  datum A = face(block.bottom)
  tolerance base_flat = flatness(block.bottom, within: 0.05 mm)
  tolerance bore_tol = size(pin_bore.walls, plus: 0.02 mm, minus: 0.005 mm)

  frame vessel_seat = place(origin: [-24 mm, 0, 16 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame dowel_seat = place(origin: [0 mm, -18 mm, 16 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame link_a = place(origin: [0, 0, 16 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame link_d = place(origin: [40 mm, 0, 16 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame stage_mount = place(origin: [0, -45 mm, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const PIN_PART: &str = r#"partdown 3
part "PressDowel" {
  sketch s on xy { c = circle(d: 6.04 mm) }
  rod = extrude(s, 10 mm)
  frame seat = place(origin: [0, 0, 8 mm], z: [0, 0, -1], x: [1, 0, 0])
}
"#;

const LINK_BAR_PART: &str = r#"partdown 3
part "LinkBar" {
  param len = 20 mm in 5..100 mm
  sketch s on xy {
    outline = slot(from: [0, 0], to: [len, 0], width: 4 mm)
  }
  body = extrude(s, 2 mm)
  frame near = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame far = place(origin: [len, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame far_top = place(origin: [len, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const BEVEL_CARRIER_PART: &str = r#"partdown 3
part "BevelMitre" {
  sketch big on xy { g = gear(16, module: 1.5 mm, cone: 45 deg) }
  sketch small on xy(4 mm) { g = gear(16, module: 1.0 mm, cone: 45 deg) }
  crown = loft([big, small])
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const RAIL_PLATE_PART: &str = r#"partdown 3
part "StagePlate" {
  sketch s on xy { outline = rect(24 mm, 16 mm, corner: 2 mm) }
  plate = extrude(s, 3 mm)
  frame root = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame deck = place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const SUB_STAGE_ASM: &str = r#"partdown 3
assembly "BevelStage" {
  use rail = part("rail.part")
  use mitre = part("bevel.part")

  joint stage = planar(
    rail.deck,
    mitre.base,
    same_way: true,
    limit_x: -0.02..0.02 m,
    limit_y: -1..1 cm,
    limit: -30..30 deg,
    at_x: 0 mm,
    at_y: 0 mm,
    at: 0 deg
  )
  physics drag = friction(stage, holds: 0.25 Nm)
}
"#;

const MAIN_ASM: &str = r#"partdown 3
assembly "DosingSystem" {
  use base = part("base.part")
  use vessel = part("vessel.part")
  use pin = part("pin.part")
  use crank = part("bar.part", len: 15 mm)
  use rod = part("bar.part", len: 35 mm)
  use rocker = part("bar.part", len: 30 mm)
  use sub = assembly("sub_stage.asm")

  joint screw = fixed(base.vessel_seat, vessel.mate)
  fit neck_fit = threaded(vessel, base, pitch: 2 mm)

  joint dowel = fixed(base.dowel_seat, pin.seat)
  fit dowel_fit = pressed(pin, base, by: 0.05 mm)

  joint sub_mount = fixed(base.stage_mount, sub.rail.root, same_way: true)

  joint drive = revolute(
    base.link_a,
    crank.near,
    same_way: true,
    offset_a: place(origin: [0, 0, 4 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: 0..20 deg,
    at: 0 deg,
    free: true
  )
  joint crank_pin = revolute(
    crank.far,
    rod.near,
    same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    at: 57.1 deg,
    free: true
  )
  joint rocker_pivot = revolute(
    base.link_d,
    rocker.near,
    same_way: true,
    offset_a: place(origin: [0, 0, 10 mm], z: [0, 0, 1], x: [1, 0, 0]),
    at: 101.5 deg,
    free: true
  )
  close rocker_pin = revolute(rod.far_top, rocker.far, same_way: true)

  physics return_spring = spring(drive, rate: 0.05 Nm/deg, rest: 0 deg)

  pose shifted = [
    drive: 15 deg,
    sub.stage.x: 8 mm,
    sub.stage: 12 deg
  ]

  check no_collisions(sweep: [])
}
"#;

#[test]
fn epic_331_cross_track_dosing_actuator_end_to_end() {
    let dir = TempDir::new("epic_331_cross_track");
    dir.write("vessel.part", VESSEL_PART);
    dir.write("base.part", BASE_PART);
    dir.write("pin.part", PIN_PART);
    dir.write("bar.part", LINK_BAR_PART);
    dir.write("bevel.part", BEVEL_CARRIER_PART);
    dir.write("rail.part", RAIL_PLATE_PART);
    dir.write("sub_stage.asm", SUB_STAGE_ASM);
    let main_path = dir.write("main.asm", MAIN_ASM);

    // 1. Standalone vessel checks: warnings, in_place/infill%, capacity, wrap, thread, STEP roundtrip.
    let vessel_ast = parse(VESSEL_PART).expect("parse vessel");
    let vessel = compile_report(&vessel_ast, &BTreeMap::new()).expect("compile vessel");
    assert_eq!(
        vessel.model().metadata.warnings,
        vec!["Rinse food-contact cavity before first use"]
    );
    assert!(
        vessel
            .warnings()
            .iter()
            .any(|w| w.message.contains("Rinse food-contact cavity")),
        "expected part warning in Compiled::warnings(), got {:?}",
        vessel.warnings()
    );
    let step_meta = &vessel.model().metadata.routes[0].steps[0];
    assert_eq!(step_meta.in_place, Some(true));
    assert_eq!(step_meta.infill_percent, Some(25.0));
    let vessel_step = vessel.export_step().expect("export vessel STEP");
    let (vessel_ok, vessel_rt, _) = vessel
        .verify_step_roundtrip(vessel_step.as_bytes())
        .expect("verify vessel STEP");
    assert!(
        vessel_ok && vessel_rt.passed,
        "vessel roundtrip: {:?}",
        vessel_rt.warnings
    );

    // 2. Standalone base checks: AP242 flatness + asymmetric size deviation + .walls + internal thread + shifted gear + spline stroke.
    let base_ast = parse(BASE_PART).expect("parse base");
    let base = compile_report(&base_ast, &BTreeMap::new()).expect("compile base");
    let base_ap214 = base.export_ap214().expect("export base AP214 geometry");
    assert!(base_ap214.contains("ISO-10303-21;"));
    #[cfg(feature = "ap242")]
    {
        let base_step = base.export_step().expect("export base AP242 STEP");
        assert!(
            base_step.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"),
            "expected automatic AP242 upgrade on base.part"
        );
        #[cfg(feature = "survey")]
        {
            let survey =
                partup::survey_step_bytes(base_step.as_bytes(), "base.step").expect("survey base");
            assert!(
                survey
                    .pmi
                    .tolerances
                    .iter()
                    .any(|t| t.kind == "tolerance:flatness"),
                "expected flatness PMI in survey readback: {:?}",
                survey.pmi.tolerances
            );
        }
    }

    // 3. Full assembly default pose + automatic `sweep: []` over `drive` (17 steps solving 4-bar closure while exempting threaded & pressed fits).
    let asm_default =
        compile_assembly(MAIN_ASM, &main_path).expect("compile_assembly default + sweep: []");
    assert!(asm_default.collisions.is_empty());
    assert!(asm_default.checks.iter().all(|c| c.passed));

    // Inherited child friction (`sub.drag`) + top-level spring (`return_spring`).
    assert_eq!(asm_default.physics.len(), 2, "{:?}", asm_default.physics);
    assert!(
        asm_default
            .physics
            .values()
            .any(|p| matches!(p.kind, PhysicsKind::Friction { .. }))
    );
    assert!(
        asm_default
            .physics
            .values()
            .any(|p| matches!(p.kind, PhysicsKind::Spring { .. }))
    );

    let audit = asm_default.audit(&AuditOptions {
        min_wall_mm: 0.0,
        min_fillet_mm: 0.0,
        ..AuditOptions::default()
    });
    let errors: Vec<_> = audit
        .warnings
        .iter()
        .filter(|w| w.severity == AuditSeverity::Error)
        .collect();
    assert!(
        audit.solid_valid && errors.is_empty(),
        "assembly audit errors: {errors:?}, warnings: {:?}",
        audit.warnings
    );

    // 4. Activate qualified sub-assembly + 4-bar pose `shifted` and verify hierarchical AP214 STEP export.
    let opts_shifted = AssemblyOptions {
        pose: Some("shifted".into()),
        check_all_poses: true,
        ..Default::default()
    };
    let asm_shifted = compile_assembly_pose(MAIN_ASM, &main_path, &BTreeMap::new(), &opts_shifted)
        .expect("compile_assembly_pose shifted");
    assert!(asm_shifted.collisions.is_empty());
    assert!(asm_shifted.checks.iter().all(|c| c.passed));
    let com_default = asm_default
        .mass
        .center_of_mass_mm
        .unwrap_or(asm_default.measurements.centroid);
    let com_shifted = asm_shifted
        .mass
        .center_of_mass_mm
        .unwrap_or(asm_shifted.measurements.centroid);
    let shift_dist = ((com_shifted[0] - com_default[0]).powi(2)
        + (com_shifted[1] - com_default[1]).powi(2)
        + (com_shifted[2] - com_default[2]).powi(2))
    .sqrt();
    assert!(
        shift_dist > 0.1,
        "expected pose `shifted` to move assembly centroid/CoM (dist = {shift_dist})"
    );

    let asm_step = asm_shifted.export_step().expect("export assembly STEP");
    assert!(asm_step.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"));
}
