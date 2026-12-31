//! Clean-room integration tests for Track D (#328):
//! - `close = revolute(...)` + passive loop-closure solver (`free: true`)
//! - `joint = planar(...)` + `m` / `cm` length units and trailing-unit ranges
//! - `joint = pin_slot(...)` + bidirectional tree placement + coupled `close = pin_slot(...)`
//! - Qualified sub-assembly `pose` coordinates (`sub.joint`, `sub.joint.x`, nested `a.b.joint`)
//! - Declarative `physics <id> = friction(...) / spring(...)` with `N`, `Nm`, `N/mm`, `N/m`, `Nm/deg`, `Nm/rad`

mod common;

use partup::{
    AssemblyOptions, ComponentCache, PhysicsKind, Relationship, compile_assembly,
    compile_assembly_pose, compile_assembly_pose_report, integrate_assembly_with_options,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn close(a: f64, b: f64, eps: f64) {
    assert!(
        (a - b).abs() <= eps,
        "expected {a} ~= {b} within {eps} (diff = {})",
        (a - b).abs()
    );
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

const BAR_PART: &str = r#"partdown 3
part "LinkBar" {
  param len = 20 mm in 5..100 mm
  sketch s on xy {
    outline = slot(from: [0, 0], to: [len, 0], width: 4 mm)
  }
  body = extrude(s, 2 mm)
  frame near = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame far = place(origin: [len, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame far_top = place(origin: [len, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const GROUND_FRAME_PART: &str = r#"partdown 3
part "GroundFrame" {
  param span = 40 mm in 10..120 mm
  sketch s on xy {
    outline = slot(from: [0, 0], to: [span, 0], width: 6 mm)
  }
  body = extrude(s, 2 mm)
  frame a = place(origin: [0, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame d = place(origin: [span, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

#[test]
fn close_revolute_four_bar_linkage_default_pose_and_sweep() {
    let dir = common::TempDir::new("fourbar");
    dir.write("ground.part", GROUND_FRAME_PART);
    dir.write("bar.part", BAR_PART);

    // Analytic 4-bar: ground=40, crank=15, rod=35, rocker=30 (Grashof crank-rocker).
    // At crank=0 deg: rod_rel=57.12165 deg, rocker=101.53696 deg, meeting at (34, sqrt(864)).
    // Seed with rounded 0.1 deg initial estimates like public linkages.
    let asm_src = r#"partdown 3
assembly "FourBar" {
  use ground = part("ground.part", span: 40 mm)
  use crank = part("bar.part", len: 15 mm)
  use rod = part("bar.part", len: 35 mm)
  use rocker = part("bar.part", len: 30 mm)

  joint drive = revolute(ground.a, crank.near, same_way: true,
    offset_a: place(origin: [0, 0, 1 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: 0..360 deg, at: 0 deg, free: true)
  joint crank_pin = revolute(crank.far, rod.near, same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    at: 57.1 deg, free: true)
  joint rocker_pivot = revolute(ground.d, rocker.near, same_way: true,
    offset_a: place(origin: [0, 0, 6 mm], z: [0, 0, 1], x: [1, 0, 0]),
    at: 101.5 deg, free: true)
  close rocker_pin = revolute(rod.far_top, rocker.far, same_way: true)

  pose quarter = [drive: 90 deg]
  pose half = [drive: 180 deg]

  check no_collisions(sweep: [drive: 0..360 deg])
}
"#;
    let asm_path = dir.write("fourbar.asm", asm_src);

    // 1. Default pose solves rounded 0.1 deg seeds to exact closure while keeping drive=0 deg.
    let asm = compile_assembly(asm_src, &asm_path).expect("fourbar default pose");
    assert_eq!(
        asm.relationships["rocker_pin"],
        Relationship::Revolute {
            a: "rod.far_top".into(),
            b: "rocker.far".into(),
            same_way: true,
        }
    );
    let rod_far = asm.frames["rod.far_top"].origin;
    let rocker_far = asm.frames["rocker.far"].origin;
    assert!(
        dist3(rod_far, rocker_far) < 1e-6,
        "closure gap too large: {rod_far:?} vs {rocker_far:?}"
    );
    close(rod_far[0], 34.0, 1e-5);
    close(rod_far[1], 864.0_f64.sqrt(), 1e-5);
    close(rod_far[2], 8.0, 1e-6);
    assert!(
        asm.checks.iter().all(|c| c.passed),
        "sweep checks should pass: {:?}",
        asm.checks
    );

    // 2. Named pose `quarter` (drive = 90 deg) re-solves passive joints and stays closed.
    let opts_q = AssemblyOptions {
        pose: Some("quarter".into()),
        check_all_poses: true,
        ..Default::default()
    };
    let asm_q = compile_assembly_pose(asm_src, &asm_path, &BTreeMap::new(), &opts_q)
        .expect("fourbar quarter pose");
    let crank_far_q = asm_q.frames["crank.far"].origin;
    close(crank_far_q[0], 0.0, 1e-6);
    close(crank_far_q[1], 15.0, 1e-6);
    let rod_far_q = asm_q.frames["rod.far_top"].origin;
    let rocker_far_q = asm_q.frames["rocker.far"].origin;
    assert!(dist3(rod_far_q, rocker_far_q) < 1e-6);
    // Verify link lengths in world XY.
    close(
        ((rod_far_q[0] - crank_far_q[0]).powi(2) + (rod_far_q[1] - crank_far_q[1]).powi(2)).sqrt(),
        35.0,
        1e-5,
    );
    close(
        ((rocker_far_q[0] - 40.0).powi(2) + rocker_far_q[1].powi(2)).sqrt(),
        30.0,
        1e-5,
    );

    // 3. Omitting `same_way` on `close = revolute` defaults to `same_way: false`.
    let opposed_src = r#"partdown 3
assembly "OpposedClose" {
  use a = part("bar.part", len: 20 mm)
  use b = part("bar.part", len: 20 mm)
  joint j = fixed(a.far, b.near, same_way: false)
  close c = revolute(a.far, b.near)
}
"#;
    let opposed_path = dir.write("opposed.asm", opposed_src);
    let opposed = compile_assembly(opposed_src, &opposed_path).expect("default same_way: false");
    assert_eq!(
        opposed.relationships["c"],
        Relationship::Revolute {
            a: "a.far".into(),
            b: "b.near".into(),
            same_way: false,
        }
    );

    // 4. Negative controls: non-free misaligned closure, unreachable free closure, wrong same_way.
    let misaligned = r#"partdown 3
assembly "Broken" {
  use a = part("bar.part", len: 20 mm)
  use b = part("bar.part", len: 20 mm)
  joint j = fixed(a.far, b.near, same_way: true)
  close bad_pin = revolute(a.near, b.far, same_way: true)
}
"#;
    let err = compile_assembly(misaligned, &dir.write("broken.asm", misaligned))
        .err()
        .expect("misaligned closure must fail");
    assert!(
        err.message().contains("bad_pin") && err.message().contains("mm"),
        "expected closure name and mm gap, got: {}",
        err.message()
    );

    let unreachable = asm_src
        .replace("len: 35 mm", "len: 5 mm")
        .replace("len: 30 mm", "len: 5 mm");
    let err_u = compile_assembly(&unreachable, &dir.write("unreachable.asm", &unreachable))
        .err()
        .expect("unreachable closure must fail");
    assert!(
        err_u.message().contains("rocker_pin"),
        "expected unreachable closure diagnostic, got: {}",
        err_u.message()
    );

    let wrong_dir = opposed_src.replace(
        "close c = revolute(a.far, b.near)",
        "close c = revolute(a.far, b.near, same_way: true)",
    );
    let err_dir = compile_assembly(&wrong_dir, &dir.write("wrong_dir.asm", &wrong_dir))
        .err()
        .expect("wrong same_way closure must fail");
    assert!(err_dir.message().contains("z-axis dot"));
}

#[test]
fn planar_joint_coordinates_poses_sweeps_and_m_cm_units() {
    let dir = common::TempDir::new("planar");
    dir.write(
        "deck.part",
        r#"partdown 3
part "Deck" {
  sketch s on xy { outline = rect(12 cm, 10 cm) }
  body = extrude(s, 0.5 cm)
  frame top_deck = place(origin: [0, 0, 0.5 cm], z: [0, 0, 1], x: [1, 0, 0])
  frame post_seat = place(origin: [3 cm, 0, 0.5 cm], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "puck.part",
        r#"partdown 3
part "Puck" {
  sketch s on xy { outline = rect(2 cm, 1 cm) }
  body = extrude(s, 1 cm)
  frame under = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame ref_tip = place(origin: [1 cm, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "bumper.part",
        r#"partdown 3
part "Bumper" {
  sketch s on xy { outline = circle(d: 1 cm) }
  body = extrude(s, 1 cm)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    let asm_src = r#"partdown 3
assembly "PlanarStage" {
  use deck = part("deck.part")
  use puck = part("puck.part")
  use post = part("bumper.part")

  joint fix_post = fixed(deck.post_seat, post.base, same_way: true)
  joint carry = planar(deck.top_deck, puck.under,
    same_way: true,
    limit_x: -4.5..4.5 cm,
    limit_y: -3..3 cm,
    at_x: -1.5 cm,
    at_y: 2 cm,
    limit: -90..90 deg,
    at: 30 deg)

  pose parked = [carry.x: -2 cm, carry.y: -15 mm, carry: 0 deg]
  pose sweep_clear = [carry.x: -1 cm, carry.y: 2 cm]

  check no_collisions(sweep: [carry.x: -4..4 cm])
}
"#;
    let asm_path = dir.write("stage.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).expect("planar stage default pose");

    // Default pose: (-15 mm, 20 mm, 5 mm), rotated 30 deg around Z.
    let under = asm.frames["puck.under"].origin;
    close(under[0], -15.0, 1e-6);
    close(under[1], 20.0, 1e-6);
    close(under[2], 5.0, 1e-6);
    let tip = asm.frames["puck.ref_tip"].origin;
    close(tip[0], -15.0 + 10.0 * 30.0_f64.to_radians().cos(), 1e-6);
    close(tip[1], 20.0 + 10.0 * 30.0_f64.to_radians().sin(), 1e-6);
    assert!(asm.checks.iter().all(|c| c.passed));

    // Pose `parked`: (-20 mm, -15 mm, 5 mm), angle 0 deg.
    let parked = compile_assembly_pose(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("parked".into()),
            ..Default::default()
        },
    )
    .expect("planar parked pose");
    close(parked.frames["puck.under"].origin[0], -20.0, 1e-6);
    close(parked.frames["puck.under"].origin[1], -15.0, 1e-6);
    close(parked.frames["puck.ref_tip"].origin[0], -10.0, 1e-6);
    close(parked.frames["puck.ref_tip"].origin[1], -15.0, 1e-6);

    // Sweeping along Y = 0 collides with the bumper at (30, 0).
    let collide_src = asm_src.replace("at_y: 2 cm,", "at_y: 0 cm,");
    let collide_rep = compile_assembly_pose_report(
        &collide_src,
        &dir.write("stage_collide.asm", &collide_src),
        &BTreeMap::new(),
        &AssemblyOptions::default(),
    )
    .expect("report compiles");
    assert!(
        !collide_rep.checks[0].passed,
        "planar sweep across bumper must fail collision check"
    );

    // Metre units on planar limits and assembly frames (trailing range unit `-1..2 m`).
    let metre_src = r#"partdown 3
assembly "MetreStage" {
  use deck = part("deck.part")
  use puck = part("puck.part")
  frame home = place(origin: [1.5 m, -0.5 m, 0.02 m], z: [0, 0, 1], x: [1, 0, 0])
  joint base = fixed(world, deck.top_deck, same_way: true)
  joint move_xy = planar(home, puck.under, same_way: true, limit: 0..0 deg, limit_x: -2..3 m, limit_y: -1..2 m, at_x: -0.5 m, at_y: 0.25 m)
}
"#;
    let metre_asm = compile_assembly(metre_src, &dir.write("metre.asm", metre_src))
        .expect("metre planar assembly");
    close(metre_asm.frames["puck.under"].origin[0], 1000.0, 1e-5);
    close(metre_asm.frames["puck.under"].origin[1], -250.0, 1e-5);
    close(metre_asm.frames["puck.under"].origin[2], 20.0, 1e-5);

    // Negative: out-of-range pose coordinate (trailing range unit `-4.5..4.5 cm` = `-45..45 mm`).
    let bad_pose = asm_src.replace("carry.x: -2 cm", "carry.x: -5 cm");
    assert!(compile_assembly(&bad_pose, &dir.write("bad_planar.asm", &bad_pose)).is_err());
}

#[test]
fn joint_pin_slot_bidirectional_and_coupled_close_pin_slot() {
    let dir = common::TempDir::new("pinslot");
    dir.write(
        "post.part",
        r#"partdown 3
part "Post" {
  sketch s on xy { outline = circle(r: 2 mm) }
  body = extrude(s, 10 mm)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame pin = place(origin: [0, 0, 5 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "arm.part",
        r#"partdown 3
part "SlottedArm" {
  sketch s on xy {
    blank = rect(64 mm, 14 mm)
    cutout = slot(from: [-22 mm, 0], to: [22 mm, 0], width: 5 mm)
    outline = blank - cutout
  }
  body = extrude(s, 4 mm)
  frame root = place(origin: [-32 mm, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame track = place(origin: [0, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "hub.part",
        r#"partdown 3
part "CornerHub" {
  sketch s on xy { outline = rect(14 mm, 14 mm) }
  body = extrude(s, 4 mm)
  frame mount_a = place(origin: [7 mm, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame mount_b = place(origin: [0, 7 mm, 2 mm], z: [0, 0, 1], x: [0, 1, 0])
}
"#,
    );

    // Ground post_a at (39, 0) and post_b at (0, 39).
    // Rigid floating cluster {hub, arm_a, arm_b} rides post_a via `joint = pin_slot(arm_a.track, post_a.pin)`
    // (reversed tree edge: post_a is grounded, cluster is unplaced!) and closes on post_b via `close = pin_slot`.
    // Note: arm_a.track is at hub + (39, 0); arm_b.track is at hub + (0, 39).
    // At theta = 0 deg: hub sits at (0, 0) -> slide s_a = 0 mm!
    // At theta = 15 deg: hub slides along arm_a's rotated slot so arm_b's perpendicular slot still passes through post_b!
    let asm_src = r#"partdown 3
assembly "SlidingPair" {
  frame pa = place(origin: [39 mm, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame pb = place(origin: [0, 39 mm, 0], z: [0, 0, 1], x: [1, 0, 0])

  use post_a = part("post.part")
  use post_b = part("post.part")
  use hub = part("hub.part")
  use arm_a = part("arm.part")
  use arm_b = part("arm.part")

  joint ground_a = fixed(pa, post_a.base, same_way: true)
  joint ground_b = fixed(pb, post_b.base, same_way: true)
  joint j_a = fixed(hub.mount_a, arm_a.root, same_way: true)
  joint j_b = fixed(hub.mount_b, arm_b.root, same_way: true)

  joint ride_a = pin_slot(arm_a.track, post_a.pin, same_way: true, limit: -20..20 deg, at: 0 deg)
  close ride_b = pin_slot(arm_b.track, post_b.pin, same_way: true)

  pose tilted = [ride_a: 15 deg]
  pose tilted_neg = [ride_a: -15 deg]
}
"#;
    let asm_path = dir.write("sliding_pair.asm", asm_src);

    let asm = compile_assembly_pose(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            check_all_poses: true,
            ..Default::default()
        },
    )
    .expect("bidirectional pin_slot + close pin_slot");
    // At theta = 0 deg, arm_a.track sits at (39, 0, 5) and arm_b.track sits at (0, 39, 5).
    close(asm.frames["arm_a.track"].origin[0], 39.0, 1e-5);
    close(asm.frames["arm_a.track"].origin[1], 0.0, 1e-5);
    close(asm.frames["arm_b.track"].origin[0], 0.0, 1e-5);
    close(asm.frames["arm_b.track"].origin[1], 39.0, 1e-5);
    assert!(asm.checks.iter().all(|c| c.passed));

    // Activate `tilted` (15 deg): verify post_b lies on arm_b.track's X line and post_a on arm_a.track's X line.
    let tilted = compile_assembly_pose(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("tilted".into()),
            ..Default::default()
        },
    )
    .expect("tilted pose");
    // Check orthogonality of pin offset from both slot centrelines.
    for (slot_key, pin_key) in [("arm_a.track", "post_a.pin"), ("arm_b.track", "post_b.pin")] {
        let sf = &tilted.frames[slot_key];
        let pf = &tilted.frames[pin_key];
        let y_slot = [
            sf.z[1] * sf.x[2] - sf.z[2] * sf.x[1],
            sf.z[2] * sf.x[0] - sf.z[0] * sf.x[2],
            sf.z[0] * sf.x[1] - sf.z[1] * sf.x[0],
        ];
        let dx = [
            pf.origin[0] - sf.origin[0],
            pf.origin[1] - sf.origin[1],
            pf.origin[2] - sf.origin[2],
        ];
        let off = dx[0] * y_slot[0] + dx[1] * y_slot[1] + dx[2] * y_slot[2];
        close(off, 0.0, 1e-5);
    }

    // Forward `joint = pin_slot` with explicit `at_x` and pose override on `j.x`.
    let fwd_src = r#"partdown 3
assembly "ForwardPinSlot" {
  use arm = part("arm.part")
  use post = part("post.part")
  joint guide = pin_slot(arm.track, post.pin, same_way: true, limit: -90..90 deg, at: 30 deg, limit_x: -15..15 mm, at_x: 6 mm)
  pose slid = [guide: 90 deg, guide.x: -8 mm]
}
"#;
    let fwd_path = dir.write("fwd_ps.asm", fwd_src);
    let fwd = compile_assembly(fwd_src, &fwd_path).expect("forward pin_slot");
    close(fwd.frames["post.pin"].origin[0], 6.0, 1e-6);
    let fwd_slid = compile_assembly_pose(
        fwd_src,
        &fwd_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("slid".into()),
            ..Default::default()
        },
    )
    .expect("forward pin_slot pose");
    close(fwd_slid.frames["post.pin"].origin[0], -8.0, 1e-6);
    close(fwd_slid.frames["post.pin"].x[0], 0.0, 1e-6);
    // Mirroring arm_b across XZ in `joint = pin_slot` + `close = pin_slot` preserves slot geometry and closure.
    let mirrored_ps_src = asm_src.replace(
        "use arm_b = part(\"arm.part\")",
        "use arm_b = part(\"arm.part\", mirror: xz)",
    );
    let mirrored_ps = compile_assembly_pose(
        &mirrored_ps_src,
        &dir.write("sliding_pair_mirrored.asm", &mirrored_ps_src),
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("tilted".into()),
            check_all_poses: true,
            ..Default::default()
        },
    )
    .expect("mirrored arm_b pin_slot + close pin_slot");
    assert!(mirrored_ps.checks.iter().all(|c| c.passed));

    // Omitted `same_way` on `close = pin_slot(slot, pin)` defaults to `false`.
    let default_ps_src = r#"partdown 3
assembly "DefaultPinSlotSameWay" {
  use arm = part("arm.part")
  use post = part("post.part")
  joint fix = fixed(arm.track, post.pin, same_way: false)
  close check_ps = pin_slot(arm.track, post.pin)
}
"#;
    let default_ps = compile_assembly(default_ps_src, &dir.write("default_ps.asm", default_ps_src))
        .expect("close = pin_slot without same_way defaults to false");
    assert_eq!(
        default_ps.relationships["check_ps"],
        Relationship::PinSlot {
            slot: "arm.track".into(),
            pin: "post.pin".into(),
            same_way: false,
        }
    );
}

#[test]
fn qualified_sub_assembly_pose_coordinates_and_nested_repose() {
    let dir = common::TempDir::new("subpose");
    dir.write("bar.part", BAR_PART);
    dir.write(
        "block.part",
        r#"partdown 3
part "Block" {
  sketch s on xy { outline = rect(10 mm, 10 mm) }
  body = extrude(s, 4 mm)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame left = place(origin: [-5 mm, 0, 4 mm], z: [0, 0, 1], x: [-1, 0, 0])
  frame right = place(origin: [5 mm, 0, 4 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "wrist.asm",
        r#"partdown 3
assembly "Wrist" {
  use palm = part("bar.part", len: 10 mm)
  use finger = part("bar.part", len: 10 mm)
  joint curl = revolute(palm.far, finger.near, same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -90..90 deg, at: 0 deg)
}
"#,
    );
    dir.write(
        "arm.asm",
        r#"partdown 3
assembly "Arm" {
  use upper = part("bar.part", len: 20 mm)
  use wrist = assembly("wrist.asm")
  joint elbow = revolute(upper.far, wrist.palm.near, same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -90..90 deg, at: 0 deg)
}
"#,
    );

    let top_src = r#"partdown 3
assembly "TwinArm" {
  use body = part("block.part")
  use arm_r = assembly("arm.asm")
  use arm_l = assembly("arm.asm", mirror: yz)

  joint mount_r = planar(body.right, arm_r.upper.near, same_way: true,
    limit: 0..0 deg, limit_x: -5..5 mm, limit_y: -5..5 mm, at_x: 0 mm, at_y: 0 mm)
  joint mount_l = fixed(body.left, arm_l.upper.near, same_way: true)

  pose reach = [mount_r.x: 4 mm, arm_r.elbow: 90 deg, arm_r.wrist.curl: -90 deg, arm_l.elbow: 45 deg]
  check no_collisions()
}
"#;
    let top_path = dir.write("twin.asm", top_src);

    let def_asm = compile_assembly(top_src, &top_path).expect("default twin arm");
    // In default pose: arm_r extends straight along +X: body.right(5) + upper(20) + palm(10) + finger(10) = 45 mm.
    close(
        def_asm.frames["arm_r.wrist.finger.far"].origin[0],
        45.0,
        1e-5,
    );
    close(
        def_asm.frames["arm_r.wrist.finger.far"].origin[1],
        0.0,
        1e-5,
    );

    // Activate `reach`:
    // mount_r.x = +4 -> arm_r.upper.near = (9, 0)
    // upper(20 along +X) -> (29, 0)
    // elbow = +90 deg -> palm(10 along +Y) -> (29, 10)
    // curl = -90 deg -> finger(10 along +X) -> (39, 10)!
    let reach_opts = AssemblyOptions {
        pose: Some("reach".into()),
        check_all_poses: true,
        ..Default::default()
    };
    let reach_asm = compile_assembly_pose(top_src, &top_path, &BTreeMap::new(), &reach_opts)
        .expect("reach pose");
    close(
        reach_asm.frames["arm_r.wrist.finger.far"].origin[0],
        39.0,
        1e-5,
    );
    close(
        reach_asm.frames["arm_r.wrist.finger.far"].origin[1],
        10.0,
        1e-5,
    );
    // arm_l is mirrored across YZ, then mounted on body.left (x=[-1,0,0]) with elbow=45 deg:
    // Its tip must have moved away from Y=0.
    assert!(
        reach_asm.frames["arm_l.wrist.finger.far"].origin[1].abs() > 5.0,
        "mirrored sub-assembly arm_l must re-pose cleanly: {:?}",
        reach_asm.frames["arm_l.wrist.finger.far"].origin
    );

    // Also verify `integrate_assembly_with_options` activates sub-assembly poses identically.
    let mut cache = ComponentCache::default();
    let rep = integrate_assembly_with_options(
        top_src,
        &top_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        &reach_opts,
    )
    .expect("integrate with sub-assembly pose");
    assert!(rep.passed);
    close(
        rep.assembly.frames["arm_r.wrist.finger.far"].origin[0],
        39.0,
        1e-5,
    );
    close(
        rep.assembly.frames["arm_r.wrist.finger.far"].origin[1],
        10.0,
        1e-5,
    );

    // Verify `check_all_poses: true` detects a collision caused solely by a sub-assembly pose coordinate.
    let clash_src = top_src.replace(
        "pose reach = [mount_r.x: 4 mm, arm_r.elbow: 90 deg, arm_r.wrist.curl: -90 deg, arm_l.elbow: 45 deg]",
        "pose reach = [mount_r.x: 4 mm, arm_r.elbow: 90 deg, arm_r.wrist.curl: -90 deg, arm_l.elbow: 45 deg]\n  use peg = part(\"bar.part\", len: 6 mm)\n  joint fix_peg = fixed(body.right, peg.near, same_way: true, offset_a: place(origin: [24 mm, 8 mm, 3 mm], z: [0, 0, 1], x: [1, 0, 0]))",
    );
    let clash_path = dir.write("twin_clash.asm", &clash_src);
    // Default pose is collision-free because arm_r lies along Y=0, away from peg at (29, 8).
    let clash_def = compile_assembly(&clash_src, &clash_path).expect("default pose clear");
    assert!(clash_def.checks.iter().all(|c| c.passed));
    // `check_all_poses: true` catches arm_r.wrist.palm colliding with peg in pose `reach`!
    let clash_rep = compile_assembly_pose_report(
        &clash_src,
        &clash_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            check_all_poses: true,
            ..Default::default()
        },
    )
    .expect("clash report builds");
    assert!(
        clash_rep
            .checks
            .iter()
            .any(|c| !c.passed && c.name.contains("[pose: reach]")),
        "expected pose `reach` collision failure, got: {:?}",
        clash_rep.checks
    );

    // Verify AP214 STEP export & round-trip on TwinArm with two shared `arm.asm` instances at different elbow angles.
    let reach_step = reach_asm.export_step().expect("export TwinArm reach STEP");
    let (rt_ok, rt_audit, _) = reach_asm
        .verify_step_roundtrip(reach_step.as_bytes())
        .expect("TwinArm reach STEP round-trip");
    assert!(
        rt_ok && rt_audit.passed,
        "TwinArm reach STEP round-trip failed: {:?}",
        rt_audit.warnings
    );

    // Negative validations on qualified sub-assembly pose coordinates:
    for (label, bad_pose) in [
        ("unknown child joint", "arm_r.missing: 10 deg"),
        ("wrong unit", "arm_r.elbow: 10 mm"),
        ("outside child limit", "arm_r.elbow: 120 deg"),
        ("non-assembly part prefix", "body.elbow: 10 deg"),
        (
            "spurious index on single sub-assembly",
            "arm_r[0].elbow: 10 deg",
        ),
    ] {
        let bad = top_src.replace("arm_r.elbow: 90 deg", bad_pose);
        let p = dir.write(format!("bad_{}.asm", label.replace(' ', "_")), &bad);
        assert!(
            compile_assembly(&bad, &p).is_err(),
            "expected error for {label}"
        );
    }

    // Strict out-of-bounds `[idx]` rejection on FrameSetCopies sub-assemblies.
    dir.write(
        "rail_mount.part",
        r#"partdown 3
part "RailMount" {
  sketch s on xy { outline = rect(40 mm, 10 mm) }
  body = extrude(s, 4 mm)
  frame mounts = spin(place(origin: [15 mm, 0, 4 mm], z: [0, 0, 1], x: [1, 0, 0]), count: 2, about: z)
}
"#,
    );
    let copies_src = r#"partdown 3
assembly "PairedArms" {
  use rail = part("rail_mount.part")
  use arms = assembly("arm.asm", copies: 2)
  joint mount = fixed(rail.mounts, arms.upper.near, same_way: true)
  pose valid_copy = [arms[0].elbow: 30 deg, arms[1].elbow: 60 deg]
}
"#;
    let copies_path = dir.write("paired_arms.asm", copies_src);
    let valid_copies = compile_assembly_pose(
        copies_src,
        &copies_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("valid_copy".into()),
            ..Default::default()
        },
    )
    .expect("in-bounds FrameSetCopies sub-assembly pose");
    // arms[0] points +X so +30 deg bends to +Y (+20*sin(30) = +10 mm);
    // arms[1] is spun 180 deg (-X) so +60 deg bends to -Y (-20*sin(60) = -17.3205 mm).
    close(
        valid_copies.frames["arms[0].wrist.finger.far"].origin[1],
        10.0,
        1e-5,
    );
    close(
        valid_copies.frames["arms[1].wrist.finger.far"].origin[1],
        -20.0 * 60.0_f64.to_radians().sin(),
        1e-5,
    );
    let oob_src = copies_src.replace("arms[1].elbow: 60 deg", "arms[99].elbow: 60 deg");
    assert!(
        compile_assembly(&oob_src, &dir.write("paired_arms_oob.asm", &oob_src)).is_err(),
        "out-of-bounds arms[99].elbow must fail"
    );
}

#[test]
fn declarative_physics_friction_and_spring() {
    let dir = common::TempDir::new("physics");
    dir.write("bar.part", BAR_PART);

    let sub_src = r#"partdown 3
assembly "SubActuator" {
  use rail = part("bar.part", len: 20 mm)
  use carriage = part("bar.part", len: 10 mm)
  use follower_bar = part("bar.part", len: 10 mm)
  joint travel = prismatic(rail.near, carriage.near, same_way: true, limit: 0..20 mm, at: 5 mm)
  joint coupled = prismatic(carriage.far, follower_bar.near, same_way: true, follows: travel, ratio: 0.5)
  physics drag = friction(travel, holds: 4.5 N)
}
"#;
    dir.write("sub.asm", sub_src);

    let asm_src = r#"partdown 3
assembly "Mechanism" {
  use base = part("bar.part", len: 20 mm)
  use lever = part("bar.part", len: 20 mm)
  use lever_follow = part("bar.part", len: 15 mm)
  use slider = part("bar.part", len: 10 mm)
  use sub = assembly("sub.asm")

  joint tilt = revolute(base.far, lever.near, same_way: true, limit: -45..45 deg, at: 0 deg)
  joint tilt_follow = revolute(lever.far, lever_follow.near, same_way: true, follows: tilt, ratio: 0.5)
  joint bolt_travel = prismatic(base.near, slider.near, same_way: true, limit: 0..15 mm, at: 2 mm)
  joint sub_fix = fixed(base.near, sub.rail.near, same_way: true,
    offset_a: place(origin: [0, 10 mm, 0], z: [0, 0, 1], x: [1, 0, 0]))

  physics tilt_grip = friction(tilt, holds: 0.15 Nm)
  physics bolt_hold = friction(bolt_travel, holds: 5 N)
  physics bolt_spring = spring(bolt_travel, rate: 2.5 N/mm, rest: 3 mm, preload: 1.2 N)
  physics bolt_spring_m = spring(bolt_travel, k: 500 N/m)
  physics tilt_spring = spring(tilt, rate: 0.02 Nm/deg, rest: 5 deg, preload: 0.04 Nm)
  physics tilt_spring_rad = spring(tilt, stiffness: 1.8 Nm/rad)
  physics sub_spring = spring(sub.travel, rate: 1 N/mm)
}
"#;
    let asm_path = dir.write("mech.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).expect("physics assembly");

    assert_eq!(
        asm.physics["tilt_grip"].kind,
        PhysicsKind::Friction {
            holds: 0.15,
            unit: "Nm".into(),
        }
    );
    assert_eq!(asm.physics["tilt_grip"].target, "tilt");

    assert_eq!(
        asm.physics["bolt_hold"].kind,
        PhysicsKind::Friction {
            holds: 5.0,
            unit: "N".into(),
        }
    );

    assert_eq!(
        asm.physics["bolt_spring"].kind,
        PhysicsKind::Spring {
            rate: 2.5,
            rate_unit: "N/mm".into(),
            rest: Some(3.0),
            preload: Some(1.2),
            preload_unit: Some("N".into()),
        }
    );

    match &asm.physics["bolt_spring_m"].kind {
        PhysicsKind::Spring {
            rate, rate_unit, ..
        } => {
            close(*rate, 0.5, 1e-12);
            assert_eq!(rate_unit, "N/mm");
        }
        other => panic!("expected spring, got {other:?}"),
    }

    match &asm.physics["tilt_spring"].kind {
        PhysicsKind::Spring {
            rate,
            rate_unit,
            rest,
            preload,
            preload_unit,
        } => {
            close(*rate, 0.02, 1e-12);
            assert_eq!(rate_unit, "Nm/deg");
            assert_eq!(*rest, Some(5.0));
            close(preload.unwrap(), 0.04, 1e-12);
            assert_eq!(preload_unit.as_deref(), Some("Nm"));
        }
        other => panic!("expected spring, got {other:?}"),
    }

    match &asm.physics["tilt_spring_rad"].kind {
        PhysicsKind::Spring {
            rate, rate_unit, ..
        } => {
            close(*rate, 1.8 * PI / 180.0, 1e-12);
            assert_eq!(rate_unit, "Nm/deg");
        }
        other => panic!("expected spring, got {other:?}"),
    }

    // Inherited physics from nested sub-assembly `sub`.
    assert_eq!(asm.physics["sub.drag"].target, "sub.travel");
    assert_eq!(
        asm.physics["sub.drag"].kind,
        PhysicsKind::Friction {
            holds: 4.5,
            unit: "N".into(),
        }
    );
    // Parent physics referencing a nested sub-assembly joint.
    assert_eq!(asm.physics["sub_spring"].target, "sub.travel");

    // Strict validation failures.
    for (label, line) in [
        (
            "force on angular joint",
            "physics bad = friction(tilt, holds: 5 N)",
        ),
        (
            "torque on linear joint",
            "physics bad = friction(bolt_travel, holds: 0.2 Nm)",
        ),
        (
            "bare number without unit",
            "physics bad = friction(tilt, holds: 0.2)",
        ),
        (
            "negative friction",
            "physics bad = friction(bolt_travel, holds: -1 N)",
        ),
        (
            "fixed joint target",
            "physics bad = friction(sub_fix, holds: 1 N)",
        ),
        (
            "unknown joint target",
            "physics bad = friction(missing, holds: 1 N)",
        ),
        (
            "angular rate on linear joint",
            "physics bad = spring(bolt_travel, rate: 0.1 Nm/deg)",
        ),
        (
            "linear rate on angular joint",
            "physics bad = spring(tilt, rate: 1 N/mm)",
        ),
        (
            "negative spring rate",
            "physics bad = spring(bolt_travel, rate: -1 N/mm)",
        ),
        (
            "wrong preload unit",
            "physics bad = spring(bolt_travel, rate: 1 N/mm, preload: 0.2 Nm)",
        ),
        (
            "wrong rest unit",
            "physics bad = spring(bolt_travel, rate: 1 N/mm, rest: 10 deg)",
        ),
        (
            "top-level follower joint",
            "physics bad = friction(tilt_follow, holds: 0.1 Nm)",
        ),
        (
            "nested follower joint",
            "physics bad = friction(sub.coupled, holds: 2 N)",
        ),
        (
            "duplicate physics id",
            "physics bolt_hold = friction(tilt, holds: 0.15 Nm)",
        ),
    ] {
        let bad = asm_src.replace("physics tilt_grip = friction(tilt, holds: 0.15 Nm)", line);
        let p = dir.write(format!("bad_phys_{}.asm", label.replace(' ', "_")), &bad);
        assert!(
            compile_assembly(&bad, &p).is_err(),
            "expected error for {label}"
        );
    }
}

#[test]
fn multi_loop_chained_six_bar_and_disconnected_legs_solve_independently() {
    let dir = common::TempDir::new("multiloop");
    dir.write("bar.part", BAR_PART);
    dir.write(
        "chassis.part",
        r#"partdown 3
part "Chassis" {
  sketch s on xy { outline = rect(100 mm, 80 mm, center: [40 mm, 30 mm]) }
  body = extrude(s, 2 mm)
  frame g0 = place(origin: [0, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame g1 = place(origin: [40 mm, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame g2 = place(origin: [80 mm, 0, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame b0 = place(origin: [0, 60 mm, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame b1 = place(origin: [40 mm, 60 mm, 2 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    // Component 1: chained 6-bar leg (loop1 shares rocker1 with loop2; all 5 joints are free: true).
    // Component 2: disconnected 4-bar leg on b0..b1 (all 3 joints are free: true, crank_b at 45 deg).
    let asm_src = r#"partdown 3
assembly "MultiLoopWalker" {
  use chassis = part("chassis.part")

  // Chained 6-bar leg (2 coupled loops sharing rocker1)
  use crank1 = part("bar.part", len: 15 mm)
  use rod1 = part("bar.part", len: 35 mm)
  use rocker1 = part("bar.part", len: 30 mm)
  use rod2 = part("bar.part", len: 40 mm)
  use rocker2 = part("bar.part", len: 35 mm)

  joint drive1 = revolute(chassis.g0, crank1.near, same_way: true,
    offset_a: place(origin: [0, 0, 1 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: 0..90 deg, at: 0 deg, free: true)
  joint cpin1 = revolute(crank1.far, rod1.near, same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -180..180 deg, at: 57.1 deg, free: true)
  joint rpivot1 = revolute(chassis.g1, rocker1.near, same_way: true,
    offset_a: place(origin: [0, 0, 6 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -180..180 deg, at: 101.5 deg, free: true)
  close loop1 = revolute(rod1.far_top, rocker1.far, same_way: true)

  joint r2_pin = revolute(rocker1.far, rod2.near, same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -180..180 deg, at: -94.3 deg, free: true)
  joint rpivot2 = revolute(chassis.g2, rocker2.near, same_way: true,
    offset_a: place(origin: [0, 0, 11 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -180..180 deg, at: 100.4 deg, free: true)
  close loop2 = revolute(rod2.far_top, rocker2.far, same_way: true)

  // Disconnected second 4-bar leg on b0..b1
  use crank_b = part("bar.part", len: 15 mm)
  use rod_b = part("bar.part", len: 35 mm)
  use rocker_b = part("bar.part", len: 30 mm)

  joint drive_b = revolute(chassis.b0, crank_b.near, same_way: true,
    offset_a: place(origin: [0, 0, 1 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: 0..90 deg, at: 45 deg, free: true)
  joint cpin_b = revolute(crank_b.far, rod_b.near, same_way: true,
    offset_a: place(origin: [0, 0, 3 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -180..180 deg, at: 10 deg, free: true)
  joint rpivot_b = revolute(chassis.b1, rocker_b.near, same_way: true,
    offset_a: place(origin: [0, 0, 6 mm], z: [0, 0, 1], x: [1, 0, 0]),
    limit: -180..180 deg, at: 95 deg, free: true)
  close loop_b = revolute(rod_b.far_top, rocker_b.far, same_way: true)

  pose stride = [drive1: 60 deg, drive_b: 15 deg]
}
"#;
    let asm_path = dir.write("walker.asm", asm_src);

    // 1. Default pose: Component 1 holds only drive1 (0 deg) while solving 4 passive joints across loop1+loop2;
    //    Component 2 independently holds drive_b (45 deg) while solving cpin_b+rpivot_b.
    let asm = compile_assembly(asm_src, &asm_path).expect("multi-loop default pose");
    close(asm.frames["crank1.far"].origin[0], 15.0, 1e-6);
    close(asm.frames["crank1.far"].origin[1], 0.0, 1e-6);
    close(
        asm.frames["crank_b.far"].origin[0],
        15.0 * 45.0_f64.to_radians().cos(),
        1e-6,
    );
    close(
        asm.frames["crank_b.far"].origin[1],
        60.0 + 15.0 * 45.0_f64.to_radians().sin(),
        1e-6,
    );
    assert!(
        dist3(
            asm.frames["rod1.far_top"].origin,
            asm.frames["rocker1.far"].origin
        ) < 1e-8
    );
    assert!(
        dist3(
            asm.frames["rod2.far_top"].origin,
            asm.frames["rocker2.far"].origin
        ) < 1e-8
    );
    assert!(
        dist3(
            asm.frames["rod_b.far_top"].origin,
            asm.frames["rocker_b.far"].origin
        ) < 1e-8
    );

    // 2. `sweep_steps: Some(5)` must sweep ONLY the 2 driver axes (5x5 = 25 poses) rather than
    //    overriding passive loop joints, and `check_all_poses: true` must verify pose `stride`.
    let swept = compile_assembly_pose(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            check_all_poses: true,
            sweep_steps: Some(5),
            ..Default::default()
        },
    )
    .expect("multi-loop sweep_steps and check_all_poses");
    assert!(
        swept.checks.iter().all(|c| c.passed),
        "all multi-loop checks must pass: {:?}",
        swept.checks
    );
    let sweep_chk = swept
        .checks
        .iter()
        .find(|c| c.kind == "kinematic_sweep")
        .expect("kinematic_sweep check");
    assert_eq!(
        sweep_chk.measured,
        Some(25.0),
        "expected 5x5=25 poses over the 2 driver axes (excluding 6 passive loop joints), got {:?}",
        sweep_chk.measured
    );
}

#[test]
fn sub_assembly_pose_override_enforces_child_declared_checks() {
    let dir = common::TempDir::new("subpose_child_checks");
    dir.write(
        "pad.part",
        r#"partdown 3
part "Pad" {
  sketch s on xy { outline = rect(10 mm, 10 mm) }
  body = extrude(s, 4 mm)
  frame root = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame side_x = place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame track = place(origin: [15 mm, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
}
"#,
    );
    // At slide = 0 mm: `a` spans x in [-5, 5], `b` spans x in [10, 20] -> clearance = 5 mm >= 3 mm.
    // At slide = -4 mm: `b` shifts to x in [6, 16] -> clearance = 1 mm < 3 mm!
    dir.write(
        "sub.asm",
        r#"partdown 3
assembly "SubClearance" {
  use a = part("pad.part")
  use b = part("pad.part")
  joint slide = prismatic(a.track, b.side_x, same_way: true, limit: -5..5 mm, at: 0 mm)
  check clearance(a, b) >= 3 mm
}
"#,
    );
    let main_src = r#"partdown 3
assembly "ParentOverridesSubCheck" {
  use base = part("pad.part")
  use sub = assembly("sub.asm")
  joint mount = fixed(base.root, sub.a.root, same_way: true,
    offset_a: place(origin: [0, 30 mm, 0], z: [0, 0, 1], x: [1, 0, 0]))
  pose safe = [sub.slide: -1 mm]
  pose tight = [sub.slide: -4 mm]
}
"#;
    let main_path = dir.write("main.asm", main_src);

    // Default pose (clearance 5 mm) and `safe` pose (clearance 4 mm) pass.
    compile_assembly(main_src, &main_path).expect("default pose passes child clearance");
    compile_assembly_pose(
        main_src,
        &main_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("safe".into()),
            ..Default::default()
        },
    )
    .expect("safe pose passes child clearance");

    // Activating `tight` directly must fail with E_MODEL from `sub.asm`'s `check clearance`.
    let err = compile_assembly_pose(
        main_src,
        &main_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("tight".into()),
            ..Default::default()
        },
    )
    .err()
    .expect("tight pose must fail child clearance check");
    assert_eq!(err.kind(), partup::ErrorKind::Model);
    assert!(
        err.to_string().contains("clearance"),
        "expected child clearance failure message, got: {err}"
    );
    assert_eq!(err.location().file.as_deref(), Some("sub.asm"));

    // `compile_assembly_pose_report` with `check_all_poses: true` must record a failed CheckResult for `tight`.
    let all_rep = compile_assembly_pose_report(
        main_src,
        &main_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            check_all_poses: true,
            ..Default::default()
        },
    )
    .expect("pose report collects failed extra pose check");
    assert!(
        all_rep
            .checks
            .iter()
            .any(|c| !c.passed && c.detail.contains("tight") && c.detail.contains("clearance")),
        "expected failed check entry for pose `tight`, got: {:?}",
        all_rep.checks
    );
}
