//! Clean-room end-to-end tests for Track B (#329):
//! - Helical `thread(...)` on external cylindrical shafts and internal cylindrical bores
//! - `.side(edge[k])`, `.side(<profile>.edge[k])`, `.wall(...)`, `.wall`, `.near([...])`
//! - `from:`, `hand: left|right`, `depth:`, `angle:`, `root:`, `turns:`, `starts:`
//! - Assembly `fit = threaded(..., pitch:)` & `fit = pressed(..., by:)`, empty
//!   `check no_collisions(sweep: [])`, and fit-pair exemptions in `no_collisions()`.

mod common;

use common::TempDir;
use partup::{
    AuditOptions, CompileOptions, ComponentCache, ErrorKind, Relationship, compile,
    compile_assembly, integrate_assembly, parse,
};
use std::collections::BTreeMap;

fn compile_src(src: &str) -> partup::Result<partup::Compiled> {
    let ast = parse(src)?;
    compile(&ast, &BTreeMap::new())
}

fn compile_and_verify_roundtrip(src: &str) -> partup::Compiled {
    let compiled =
        compile_src(src).unwrap_or_else(|e| panic!("compile failed: {e}\nsource:\n{src}"));
    let step = compiled
        .export_step()
        .unwrap_or_else(|e| panic!("export_step failed: {e}"));
    let (ok, report, _metrics) = compiled
        .verify_step_roundtrip(step.as_bytes())
        .unwrap_or_else(|e| panic!("verify_step_roundtrip error: {e}"));
    assert!(
        ok && report.passed && report.solid_valid,
        "STEP round-trip failed: ok={ok}, passed={}, solid_valid={}, warnings={:?}",
        report.passed,
        report.solid_valid,
        report.warnings
    );
    compiled
}

#[test]
fn external_thread_revolved_shaft_near_and_step_roundtrip() {
    // Original stepped shaft revolved around X: collar Ø16 mm (x in 0..6),
    // threaded shank Ø10 mm (x in 6..20).
    let base_src = r#"partdown 2
part "LeadShaft" {
  sketch prof on xy {
    outline = polygon([[0, 0], [20, 0], [20, 5], [6, 5], [6, 8], [0, 8]])
  }
  shank = revolve(prof, axis: x)
}
"#;
    let threaded_src = r#"partdown 2
part "LeadShaft" {
  sketch prof on xy {
    outline = polygon([[0, 0], [20, 0], [20, 5], [6, 5], [6, 8], [0, 8]])
  }
  shank = revolve(prof, axis: x)
  turns = thread(shank.near([13, 5, 0]), pitch: 2 mm)
}
"#;

    let base = compile_src(base_src).unwrap();
    let threaded = compile_and_verify_roundtrip(threaded_src);

    let v_base = base.model().measurements().volume;
    let v_thr = threaded.model().measurements().volume;
    let v_removed = v_base - v_thr;

    // Independent analytical estimate for ISO 60° external groove:
    // d = 5*sqrt(3)/16 * P ≈ 1.0825 mm, w_root = 0.25 mm, w_open = 1.5 mm,
    // groove area ≈ 0.5*(0.25 + 1.5)*1.0825 ≈ 0.947 mm²,
    // mean radius ≈ 5 - 0.54 = 4.46 mm, circumference ≈ 28.0 mm, ~6.2 turns
    // -> removed volume ~ 150..210 mm³.
    assert!(
        v_removed > 80.0 && v_removed < 280.0,
        "unexpected removed volume {v_removed:.2} mm³ (base={v_base:.2}, threaded={v_thr:.2})"
    );
    // Bounding box should remain within the original collar & shaft envelope.
    let m_base = base.model().measurements();
    let m_thr = threaded.model().measurements();
    for i in 0..3 {
        common::assert_close(m_thr.bbox_min[i], m_base.bbox_min[i], 1e-3);
        common::assert_close(m_thr.bbox_max[i], m_base.bbox_max[i], 1e-3);
    }
}

#[test]
fn internal_thread_chamfered_bore_wall_from_top_and_step_roundtrip() {
    // Original collar with through bore and top/bottom chamfers, threaded via `bore.wall`
    // starting `from: ring.top`.
    let base_src = r#"partdown 2
part "ThreadedCollar" {
  sketch s on xy { c = circle(d: 36) }
  ring = extrude(s, 12)
  bore = hole(ring.top, at: [0, 0], d: 22)
  bevel_top = chamfer(edges(ring.top, bore.walls), 0.8)
  bevel_bot = chamfer(edges(ring.bottom, bore.walls), 0.8)
}
"#;
    let threaded_src = format!(
        "{}\n  screw_thread = thread(bore.wall, pitch: 2.5 mm, from: ring.top)\n}}\n",
        base_src.trim_end().trim_end_matches('}')
    );

    let base = compile_src(base_src).unwrap();
    let threaded = compile_and_verify_roundtrip(&threaded_src);

    let v_base = base.model().measurements().volume;
    let v_thr = threaded.model().measurements().volume;
    let v_removed = v_base - v_thr;
    // Internal groove cuts outward from minor radius 11 mm into wall (depth ~1.35 mm,
    // ~4.5 turns around ~73 mm circumference -> ~400..650 mm³ removed).
    assert!(
        v_removed > 250.0 && v_removed < 800.0,
        "unexpected internal thread removed volume {v_removed:.2} mm³"
    );
    // Outer diameter remains untouched at 36 mm.
    let dims = threaded.model().measurements().dimensions;
    common::assert_close(dims[0], 36.0, 1e-3);
    common::assert_close(dims[2], 12.0, 1e-3);
}

#[test]
fn left_hand_revolved_external_and_internal_side_edge_selectors_and_from() {
    // Original revolved external stem using unqualified `body.side(edge[3])` and `from: body.side(edge[2])`
    // with `hand: left`.
    // Polygon edges:
    //   edge[0]: [0,0]->[8,0] (base)
    //   edge[1]: [8,0]->[8,4] (flange outer)
    //   edge[2]: [8,4]->[4.5,4] (shoulder step)
    //   edge[3]: [4.5,4]->[4.5,14] (shaft cylinder wall, r=4.5, y in 4..14)
    //   edge[4]: [4.5,14]->[0,14] (tip cap)
    //   edge[5]: [0,14]->[0,0] (axis)
    let stem_src = r#"partdown 2
part "LeftHandStem" {
  sketch s on xz {
    p = polygon([[0, 0], [8, 0], [8, 4], [4.5, 4], [4.5, 14], [0, 14]])
  }
  body = revolve(s, axis: y)
  turns = thread(body.side(edge[3]), pitch: 1.5 mm, from: body.side(edge[2]), hand: left)
}
"#;
    let stem = compile_and_verify_roundtrip(stem_src);
    assert!(stem.model().measurements().volume > 0.0);

    // Original revolved blind socket using unqualified `cap.side(edge[3])` and `from: cap.side(edge[2])`
    // with `hand: left`.
    // Polygon edges:
    //   edge[0]: [0,0]->[9,0] (outer closed back)
    //   edge[1]: [9,0]->[9,12] (outer cylinder)
    //   edge[2]: [9,12]->[3.7,12] (open mouth rim)
    //   edge[3]: [3.7,12]->[3.7,3] (internal bore wall, minor r=3.7, y in 3..12)
    //   edge[4]: [3.7,3]->[0,3] (blind floor)
    //   edge[5]: [0,3]->[0,0] (axis)
    let socket_src = r#"partdown 2
part "LeftHandSocket" {
  sketch s on xz {
    p = polygon([[0, 0], [9, 0], [9, 12], [3.7, 12], [3.7, 3], [0, 3]])
  }
  cap = revolve(s, axis: y)
  turns = thread(cap.side(edge[3]), pitch: 1.5 mm, from: cap.side(edge[2]), hand: left)
}
"#;
    let socket = compile_and_verify_roundtrip(socket_src);
    assert!(socket.model().measurements().volume > 0.0);

    // Verify `from:` selects which end partial `turns: 2` threads (centroid shifts away from the cut half).
    let partial_top_src = r#"partdown 2
part "PartialTop" {
  sketch s on xy { c = circle(d: 12) }
  rod = extrude(s, 20)
  t = thread(rod.sides, pitch: 2 mm, from: rod.top, turns: 2)
}
"#;
    let partial_bot_src = partial_top_src.replace("from: rod.top", "from: rod.bottom");
    let top_cut = compile_and_verify_roundtrip(partial_top_src);
    let bot_cut = compile_and_verify_roundtrip(&partial_bot_src);
    // Cutting the top half lowers Z centroid below 10 mm; cutting the bottom half raises it above 10 mm.
    assert!(
        top_cut.model().measurements().centroid[2] < 9.9,
        "top-cut centroid z={}",
        top_cut.model().measurements().centroid[2]
    );
    assert!(
        bot_cut.model().measurements().centroid[2] > 10.1,
        "bot-cut centroid z={}",
        bot_cut.model().measurements().centroid[2]
    );
}

#[test]
fn custom_90deg_profile_qualified_side_selector_wall_synonym_and_multistart() {
    // Revolved cup wall with raised neck band (inner r=10, wall outer r=12, raised band r=13.2).
    // half.edge[3]: [13.2, 8] -> [13.2, 18] (raised band outer cylinder)
    // half.edge[4]: [13.2, 18] -> [10, 18] (top rim)
    let vessel_src = r#"partdown 2
part "MeasuringVessel" {
  sketch prof on xz {
    half = polygon([
      [0, 0], [12, 0], [12, 8], [13.2, 8], [13.2, 18], [10, 18], [10, 2], [0, 2]
    ])
  }
  cup = revolve(prof, axis: y)
  cap_thread = thread(
    cup.side(half.edge[3]),
    pitch: 4 mm,
    from: cup.side(half.edge[4]),
    depth: 1.2 mm,
    angle: 90 deg,
    root: 0.6 mm
  )
}
"#;
    let vessel = compile_and_verify_roundtrip(vessel_src);
    let vessel_wall_syn =
        compile_src(&vessel_src.replace("cup.side(half.edge[3])", "cup.wall(half.edge[3])"))
            .unwrap();
    common::assert_close(
        vessel.model().measurements().volume,
        vessel_wall_syn.model().measurements().volume,
        1e-5,
    );

    // Multi-start (`starts: 2`) thread on an extruded cylinder shaft.
    let multistart_src = r#"partdown 2
part "TwoStartShaft" {
  sketch s on xy { c = circle(d: 16) }
  rod = extrude(s, 14)
  t = thread(rod.sides, pitch: 2 mm, starts: 2, turns: 1.5, from: rod.top)
}
"#;
    let multi = compile_and_verify_roundtrip(multistart_src);
    let single = compile_src(&multistart_src.replace("starts: 2", "starts: 1")).unwrap();
    assert!(
        multi.model().measurements().volume < single.model().measurements().volume - 50.0,
        "2-start thread should remove more material than 1-start"
    );
}

#[test]
fn thread_diagnostics_reject_non_cylindrical_and_invalid_params() {
    // 1. Planar target face -> E_MODEL.
    let planar = r#"partdown 2
part "Flat" {
  sketch s on xy { r = rect(10, 10) }
  box = extrude(s, 10)
  t = thread(box.top, pitch: 1.5)
}
"#;
    let err = compile_src(planar).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("cylindrical"), "err={err}");

    // 2. External depth >= shaft radius -> E_MODEL.
    let too_deep = r#"partdown 2
part "ThinPin" {
  sketch s on xy { c = circle(d: 6) }
  pin = extrude(s, 10)
  t = thread(pin.sides, pitch: 2, depth: 3.1, angle: 30 deg)
}
"#;
    let err = compile_src(too_deep).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(
        err.to_string().contains("exceeds shaft radius"),
        "err={err}"
    );

    // 3. Groove opening width >= pitch -> E_MODEL.
    let too_wide = r#"partdown 2
part "OverlapGroove" {
  sketch s on xy { c = circle(d: 12) }
  rod = extrude(s, 12)
  t = thread(rod.sides, pitch: 2, depth: 1.5, angle: 90 deg)
}
"#;
    let err = compile_src(too_wide).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(
        err.to_string().contains("strictly less than pitch"),
        "err={err}"
    );

    // 4. Excessive turn budget -> E_MODEL.
    let too_many_turns = r#"partdown 2
part "EndlessScrew" {
  sketch s on xy { c = circle(d: 12) }
  rod = extrude(s, 10)
  t = thread(rod.sides, pitch: 1, turns: 200)
}
"#;
    let err = compile_src(too_many_turns).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("exceeding limit"), "err={err}");

    // 5. Parse-time rejections: missing pitch, invalid hand, unknown option.
    for bad in [
        r#"partdown 2 part "A" { sketch s on xy { c = circle(d: 10) } r = extrude(s, 10) t = thread(r.sides) }"#,
        r#"partdown 2 part "A" { sketch s on xy { c = circle(d: 10) } r = extrude(s, 10) t = thread(r.sides, pitch: 1, hand: up) }"#,
        r#"partdown 2 part "A" { sketch s on xy { c = circle(d: 10) } r = extrude(s, 10) t = thread(r.sides, pitch: 1, bogus: 2) }"#,
    ] {
        assert!(compile_src(bad).is_err(), "expected parse error for {bad}");
    }
}

#[test]
fn assembly_threaded_with_pitch_real_threads_and_no_collisions() {
    let dir = TempDir::new("asm-real-threads");

    // External threaded stud (major Ø10 mm, pitch 2 mm).
    dir.write(
        "stud.part",
        r#"partdown 2
part "Stud" {
  sketch head_s on xy { c = circle(d: 16) }
  head = extrude(head_s, 4)
  sketch shank_s on xy(4) { c = circle(d: 10) }
  shank = extrude(shank_s, 8)
  thr = thread(shank.sides, pitch: 2 mm, from: shank.top)
  frame mate = place(origin: [0, 0, 4], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    // Internal threaded nut (OD 18 mm, minor bore Ø7.84 mm, pitch 2 mm).
    dir.write(
        "nut.part",
        r#"partdown 2
part "Nut" {
  sketch s on xy { c = circle(d: 18) }
  body = extrude(s, 6)
  bore = hole(body.top, at: [0, 0], d: 7.84)
  thr = thread(bore.wall, pitch: 2 mm, from: body.top)
  frame mate = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    // Third-party colliding block to prove `no_collisions()` still checks non-fit pairs.
    dir.write(
        "blocker.part",
        r#"partdown 2
part "Blocker" {
  sketch s on xy { r = rect(6, 6) }
  body = extrude(s, 6)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    let asm_src = r#"partdown 2
assembly "ThreadedPair" {
  use stud = part("stud.part")
  use nut = part("nut.part")
  joint seat = fixed(stud.mate, nut.mate, same_way: true)
  fit threads = threaded(stud, nut, pitch: 2 mm)
  check no_collisions()
}
"#;
    let asm_path = dir.write("pair.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).unwrap();
    assert_eq!(
        asm.relationships["threads"],
        Relationship::Threaded {
            fastener: "stud".into(),
            recipient: "nut".into(),
        }
    );
    assert!(
        asm.checks.iter().all(|c| c.passed),
        "checks={:?}",
        asm.checks
    );

    // Also verify cached `integrate_assembly` passes with the exact same fit exemption.
    let mut cache = ComponentCache::new();
    let rep = integrate_assembly(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        CompileOptions::default(),
    )
    .unwrap();
    assert!(rep.assembly.checks.iter().all(|c| c.passed));

    // Removing the `fit = threaded(...)` declaration causes `no_collisions()` to fail
    // because the real mating threads radially overlap!
    let no_fit_src = asm_src.replace("fit threads = threaded(stud, nut, pitch: 2 mm)", "");
    let no_fit_path = dir.write("no_fit.asm", &no_fit_src);
    let no_fit_err = compile_assembly(&no_fit_src, &no_fit_path).err().unwrap();
    assert!(
        no_fit_err.to_string().contains("no_collisions"),
        "expected no_collisions failure without fit, got: {no_fit_err}"
    );

    // Adding an unrelated colliding third-party block MUST still fail `no_collisions()`!
    let clash_src = r#"partdown 2
assembly "ThreadedWithClash" {
  use stud = part("stud.part")
  use nut = part("nut.part")
  use blocker = part("blocker.part")
  joint seat = fixed(stud.mate, nut.mate, same_way: true)
  joint hit = fixed(stud.mate, blocker.base, same_way: true,
    offset_a: place(origin: [7, 0, 2], z: [0, 0, 1], x: [1, 0, 0]))
  fit threads = threaded(stud, nut, pitch: 2 mm)
  check no_collisions()
}
"#;
    let clash_path = dir.write("clash.asm", clash_src);
    let clash_err = compile_assembly(clash_src, &clash_path).err().unwrap();
    assert!(
        clash_err.to_string().contains("blocker"),
        "expected third-party collision with blocker, got: {clash_err}"
    );

    // Absurd pitch exceeding mating diameter -> E_MODEL.
    let bad_pitch = asm_src.replace("pitch: 2 mm", "pitch: 40 mm");
    let err = compile_assembly(&bad_pitch, &dir.write("bad_pitch.asm", &bad_pitch))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("pitch"), "err={err}");

    // Non-positive pitch -> E_MODEL.
    let zero_pitch = asm_src.replace("pitch: 2 mm", "pitch: 0 mm");
    let err = compile_assembly(&zero_pitch, &dir.write("zero_pitch.asm", &zero_pitch))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
}

#[test]
fn assembly_pressed_fit_with_by_copies_empty_sweep_and_no_collisions() {
    let dir = TempDir::new("asm-pressed-fit");

    dir.write(
        "base.part",
        r#"partdown 2
part "Base" {
  param bore_d: length = 6 in 2..20 "Bore diameter"
  sketch s on xy { r = rect(36, 20) }
  body = extrude(s, 8)
  holes = hole(body.top, at: [[-8, 0], [8, 0]], d: bore_d)
  frame pin_axes = axis(holes, at: body.top)
  frame h0 = place(origin: [-8, 0, 8], z: [0, 0, 1], x: [1, 0, 0])
  frame hinge_axis = place(origin: [18, 0, 8], z: [0, 1, 0], x: [1, 0, 0])
}
"#,
    );

    dir.write(
        "pin.part",
        r#"partdown 2
part "Pin" {
  param pin_d: length = 6 in 2..20 "Pin diameter"
  sketch s on xy(-6) { c = circle(d: pin_d) }
  body = extrude(s, 10)
  frame shoulder = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    dir.write(
        "flap.part",
        r#"partdown 2
part "Flap" {
  sketch s on xy { r = rect(14, 10, center: [7, 0]) }
  body = extrude(s, 2)
  frame pivot = place(origin: [0, 0, 0], z: [0, 1, 0], x: [1, 0, 0])
}
"#,
    );

    // 1. Nominal line-to-line `pressed(pin, base)` + Partdown 3 empty `check no_collisions(sweep: [])`
    //    (zero movable joints -> falls back to static collision check).
    let nominal_src = r#"partdown 3
assembly "NominalPress" {
  use base = part("base.part", bore_d: 6)
  use pin = part("pin.part", pin_d: 6)
  joint seat = fixed(base.h0, pin.shoulder, same_way: true)
  fit pin_fit = pressed(pin, base)
  check no_collisions(sweep: [])
}
"#;
    let nominal_path = dir.write("nominal.asm", nominal_src);
    let asm = compile_assembly(nominal_src, &nominal_path).unwrap();
    assert_eq!(
        asm.relationships["pin_fit"],
        Relationship::Pressed {
            a: "pin".into(),
            b: "base".into(),
        }
    );
    assert!(asm.checks.iter().all(|c| c.passed));

    // 2. Real interference press fit (`pin_d = 6.16` in `bore_d = 6.0`, radial interference 0.08 mm)
    //    with `by: 0.1 mm` and `check no_collisions()` (exempts verified press-fit pair!).
    let interference_src = r#"partdown 2
assembly "InterferencePress" {
  use base = part("base.part", bore_d: 6)
  use pin = part("pin.part", pin_d: 6.16)
  joint seat = fixed(base.h0, pin.shoulder, same_way: true)
  fit pin_fit = pressed(pin, base, by: 0.1 mm)
  check no_collisions()
}
"#;
    let int_path = dir.write("interference.asm", interference_src);
    let int_asm = compile_assembly(interference_src, &int_path).unwrap();
    assert!(int_asm.checks.iter().all(|c| c.passed));

    // Verify cached `integrate_assembly` passes with `fit = pressed` and catches collision if removed!
    let mut cache = ComponentCache::new();
    let rep1 = integrate_assembly(
        interference_src,
        &int_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        CompileOptions::default(),
    )
    .unwrap();
    assert!(rep1.assembly.checks.iter().all(|c| c.passed));

    let removed_fit = interference_src.replace("fit pin_fit = pressed(pin, base, by: 0.1 mm)", "");
    let rep2 = integrate_assembly(
        &removed_fit,
        &int_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        Some(&rep1.baseline),
        &mut cache,
        CompileOptions::default(),
    )
    .unwrap();
    assert!(
        rep2.assembly.checks.iter().any(|c| !c.passed),
        "removing pressed fit should re-detect radial overlap collision"
    );

    // 3. `copies: 2` pressed pins on 2-hole frame set.
    let copies_src = r#"partdown 2
assembly "TwoPins" {
  use base = part("base.part", bore_d: 6)
  use pins = part("pin.part", copies: 2, pin_d: 6.1)
  joint seat = fixed(base.pin_axes, pins.shoulder, same_way: true)
  fit pin_fits = pressed(pins, base, by: 0.05 mm)
  check no_collisions()
}
"#;
    compile_assembly(copies_src, &dir.write("copies.asm", copies_src)).unwrap();

    // 4. Rejections: loose clearance gap, excessive interference, axial gap, non-coaxial, bad `by:`.
    let loose_src = interference_src.replace("pin_d: 6.16", "pin_d: 5.2");
    let err = compile_assembly(&loose_src, &dir.write("loose.asm", &loose_src))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("clearance gap"), "err={err}");

    let huge_src = interference_src.replace("pin_d: 6.16", "pin_d: 8.5");
    let err = compile_assembly(&huge_src, &dir.write("huge.asm", &huge_src))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("excessive"), "err={err}");

    let bad_by = interference_src.replace("by: 0.1 mm", "by: 0 mm");
    let err = compile_assembly(&bad_by, &dir.write("bad_by.asm", &bad_by))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);

    // 5. Partdown 3 `check no_collisions(sweep: [])` WITH a bounded movable revolute joint
    //    sweeps all bounded driver joints and catches a mid-swing collision!
    let sweep_clash_src = r#"partdown 3
assembly "SweepEmptyCatchesClash" {
  use base = part("base.part", bore_d: 6)
  use flap = part("flap.part")
  joint hinge = revolute(base.hinge_axis, flap.pivot, same_way: true, limit: 0..180 deg, at: 0 deg)
  check no_collisions(sweep: [])
}
"#;
    let sweep_path = dir.write("sweep_clash.asm", sweep_clash_src);
    let sweep_err = compile_assembly(sweep_clash_src, &sweep_path)
        .err()
        .unwrap();
    assert!(
        sweep_err.to_string().contains("no_collisions(sweep)"),
        "expected empty sweep:[] to sweep bounded hinge and catch clash, got: {sweep_err}"
    );

    // 6. Nested sub-assembly `fit = pressed(...)` exemption survives into a parent assembly's
    //    `check no_collisions()`.
    let parent_src = r#"partdown 2
assembly "ParentWithPressedSub" {
  use sub = assembly("interference.asm")
  check no_collisions()
}
"#;
    let parent_path = dir.write("parent_pressed.asm", parent_src);
    let parent_asm = compile_assembly(parent_src, &parent_path).unwrap();
    assert!(parent_asm.checks.iter().all(|c| c.passed));
    assert_eq!(
        parent_asm.relationships["sub.pin_fit"],
        Relationship::Pressed {
            a: "sub.pin".into(),
            b: "sub.base".into(),
        }
    );
}

#[test]
fn long_lead_screw_and_mid_band_thread_step_roundtrip() {
    // 14-turn Ø10 mm lead screw (pitch 1.5 mm over 22 mm shank) — verifies compact
    // degree-(7, 1) NURBS performance and STEP round-trip at realistic screw length.
    let screw_src = r#"partdown 2
part "LongLeadScrew" {
  sketch prof on xy {
    p = polygon([[0, 0], [28, 0], [28, 5], [6, 5], [6, 8], [0, 8]])
  }
  shank = revolve(prof, axis: x)
  turns = thread(shank.near([18, 5, 0]), pitch: 1.5 mm)
}
"#;
    let screw = compile_and_verify_roundtrip(screw_src);
    assert!(screw.model().measurements().volume > 0.0);

    // Raised thread band in the middle of a shaft (both ends step down to a smaller neck).
    let mid_band_src = r#"partdown 2
part "MidBandShaft" {
  sketch prof on xz {
    p = polygon([
      [0, 0], [8, 0], [8, 5], [10, 5], [10, 15], [8, 15], [8, 20], [0, 20]
    ])
  }
  body = revolve(prof, axis: y)
  band_thread = thread(body.side(edge[3]), pitch: 2.5 mm)
}
"#;
    let band = compile_and_verify_roundtrip(mid_band_src);
    assert!(band.model().measurements().volume > 0.0);
}

fn measure_helical_chirality_sign(step_text: &str) -> f64 {
    let brep = springrep::step::read_part(step_text.as_bytes(), "chirality").unwrap();
    let mut sum_dtheta_dz = 0.0;
    let mut count = 0usize;
    for eid in brep.edge_ids() {
        let edge = brep.edge(eid);
        let Some(curve) = &edge.curve else { continue };
        if edge.is_degenerate() {
            continue;
        }
        // Only examine non-linear, non-circular helical intersection/flank curves.
        if matches!(
            curve,
            springrep::geom::Curve::Line(_) | springrep::geom::Curve::Circle(_)
        ) {
            continue;
        }
        let (t0, t1) = edge.range;
        let span = t1 - t0;
        if span.abs() <= 1e-9 {
            continue;
        }
        let dt = span * 0.002;
        for k in 1..=16 {
            let ta = t0 + span * (k as f64 / 18.0);
            let tb = ta + dt;
            let pa = curve.eval(ta);
            let pb = curve.eval(tb);
            let dz = pb.z - pa.z;
            if dz.abs() < 1e-3 {
                continue;
            }
            let ra = pa.x.hypot(pa.y);
            let rb = pb.x.hypot(pb.y);
            if ra < 1.0 || rb < 1.0 {
                continue;
            }
            let cross_z = pa.x * pb.y - pa.y * pb.x;
            let dot_xy = pa.x * pb.x + pa.y * pb.y;
            let dtheta = cross_z.atan2(dot_xy);
            if dtheta.abs() > 1e-4 && dtheta.abs() < 1.0 {
                sum_dtheta_dz += dtheta / dz;
                count += 1;
            }
        }
    }
    assert!(
        count > 0,
        "expected helical flank curves in threaded STEP export"
    );
    sum_dtheta_dz / count as f64
}

#[test]
fn carbon_review_thread_chirality_distant_wall_turns_guard_and_selectors() {
    // 1. 3D chirality invariance: `from: rod.top` and `from: rod.bottom` produce the exact
    //    same positive right-hand 3D helix chirality, opposite to `hand: left`.
    let rh_top = compile_and_verify_roundtrip(
        r#"partdown 2
part "RhTop" {
  sketch s on xy { c = circle(d: 12) }
  rod = extrude(s, 12)
  t = thread(rod.sides, pitch: 2 mm, from: rod.top)
}
"#,
    );
    let rh_bot = compile_and_verify_roundtrip(
        r#"partdown 2
part "RhBot" {
  sketch s on xy { c = circle(d: 12) }
  rod = extrude(s, 12)
  t = thread(rod.sides, pitch: 2 mm, from: rod.bottom)
}
"#,
    );
    let lh_top = compile_and_verify_roundtrip(
        r#"partdown 2
part "LhTop" {
  sketch s on xy { c = circle(d: 12) }
  rod = extrude(s, 12)
  t = thread(rod.sides, pitch: 2 mm, from: rod.top, hand: left)
}
"#,
    );
    let rate_rh_top = measure_helical_chirality_sign(&rh_top.export_step().unwrap());
    let rate_rh_bot = measure_helical_chirality_sign(&rh_bot.export_step().unwrap());
    let rate_lh_top = measure_helical_chirality_sign(&lh_top.export_step().unwrap());
    assert!(
        rate_rh_top > 2.5 && rate_rh_bot > 2.5,
        "right-hand from top ({rate_rh_top}) and bottom ({rate_rh_bot}) must both be positive ~+pi"
    );
    assert!(
        rate_lh_top < -2.5,
        "left-hand thread ({rate_lh_top}) must be negative ~-pi"
    );

    // 2. Distant parallel housing wall must NOT falsely classify an external stud's open tip as blocked.
    let solo_stud_base = compile_src(
        r#"partdown 2
part "SoloStud" {
  sketch b on xy { r = rect(40, 20) }
  plate = extrude(b, 4)
  sketch s on xy(4) { c = circle(d: 10) }
  stud = extrude(s, 10)
}
"#,
    )
    .unwrap();
    let solo_stud_thr = compile_src(
        r#"partdown 2
part "SoloStud" {
  sketch b on xy { r = rect(40, 20) }
  plate = extrude(b, 4)
  sketch s on xy(4) { c = circle(d: 10) }
  stud = extrude(s, 10)
  thr = thread(stud.sides, pitch: 2 mm, from: stud.top)
}
"#,
    )
    .unwrap();
    let walled_base = compile_src(
        r#"partdown 2
part "WalledStud" {
  sketch b on xy { r = rect(40, 20) }
  plate = extrude(b, 4)
  sketch w on xy(4) { r = rect(4, 20, center: [16, 0]) }
  wall = extrude(w, 18)
  sketch s on xy(4) { c = circle(d: 10) }
  stud = extrude(s, 10)
}
"#,
    )
    .unwrap();
    let walled_thr = compile_and_verify_roundtrip(
        r#"partdown 2
part "WalledStud" {
  sketch b on xy { r = rect(40, 20) }
  plate = extrude(b, 4)
  sketch w on xy(4) { r = rect(4, 20, center: [16, 0]) }
  wall = extrude(w, 18)
  sketch s on xy(4) { c = circle(d: 10) }
  stud = extrude(s, 10)
  thr = thread(stud.sides, pitch: 2 mm, from: stud.top)
}
"#,
    );
    let dv_solo =
        solo_stud_base.model().measurements().volume - solo_stud_thr.model().measurements().volume;
    let dv_walled =
        walled_base.model().measurements().volume - walled_thr.model().measurements().volume;
    common::assert_close(dv_solo, dv_walled, 1e-3);

    // 3. Explicit `turns:` exceeding available unblocked span before a blind floor fails cleanly.
    let blind_overshoot = r#"partdown 2
part "BlindOvershoot" {
  sketch s on xy { c = circle(d: 20) }
  body = extrude(s, 14)
  bore = hole(body.top, at: [0, 0], d: 10, depth: 8)
  t = thread(bore.wall, pitch: 2 mm, from: body.top, turns: 6)
}
"#;
    let err = compile_src(blind_overshoot).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(
        err.to_string().contains("blind floor or shoulder"),
        "unexpected err: {err}"
    );

    // 4. Shared-edge BFS on `Near`: picking one coaxial band separated by a relief groove
    //    threads ONLY that band, not the disconnected coaxial band across the groove.
    let two_band_base = r#"partdown 2
part "TwoBands" {
  sketch p on xy {
    o = polygon([
      [0, 0], [10, 0], [10, 5], [12, 5], [12, 3], [14, 3], [14, 5], [24, 5], [24, 0]
    ])
  }
  shaft = revolve(p, axis: x)
}
"#;
    // Actually keep polygon strictly above/on x-axis with distinct coaxial r=5 bands on [0..10] and [14..24]
    // separated by an r=3 relief groove on [10..14]:
    let two_band_clean = r#"partdown 2
part "TwoBands" {
  sketch p on xy {
    o = polygon([
      [0, 0], [24, 0], [24, 5], [14, 5], [14, 3], [10, 3], [10, 5], [0, 5]
    ])
  }
  shaft = revolve(p, axis: x)
  t = thread(shaft.near([5, 5, 0]), pitch: 2 mm)
}
"#;
    let _ = two_band_base;
    let two_band = compile_and_verify_roundtrip(two_band_clean);
    // Threading only the left band ([0..10]) shifts X centroid to the right (> 12 mm).
    assert!(
        two_band.model().measurements().centroid[0] > 12.2,
        "centroid x={} should shift right when only left band is threaded",
        two_band.model().measurements().centroid[0]
    );

    // 5. FaceGroup parity: `.wall` and unqualified `.side(edge[k])` work in `edges(...)` finishes.
    let fg_bore = compile_and_verify_roundtrip(
        r#"partdown 2
part "WallEdgeGroup" {
  sketch s on xy { c = circle(d: 24) }
  ring = extrude(s, 10)
  bore = hole(ring.top, at: [0, 0], d: 12)
  bev = chamfer(edges(ring.top, bore.wall), 0.6)
}
"#,
    );
    assert!(fg_bore.model().measurements().volume > 0.0);

    let fg_revolve = compile_and_verify_roundtrip(
        r#"partdown 2
part "RevolveSideEdgeGroup" {
  sketch s on xz {
    p = polygon([[0, 0], [8, 0], [8, 10], [0, 10]])
  }
  body = revolve(s, axis: y)
  bev = chamfer(edges(body.side(edge[1]), body.side(edge[2])), 0.8)
}
"#,
    );
    assert!(fg_revolve.model().measurements().volume > 0.0);
}

#[test]
fn carbon_review_assembly_deferred_sweep_9_axes_pressed_by_and_audit() {
    let dir = TempDir::new("asm-carbon-fixes");

    dir.write(
        "base.part",
        r#"partdown 2
part "Base" {
  param bore_d: length = 6 in 2..20 "Bore diameter"
  sketch s on xy { r = rect(36, 20) }
  body = extrude(s, 8)
  holes = hole(body.top, at: [[-8, 0], [8, 0]], d: bore_d)
  frame h0 = place(origin: [-8, 0, 8], z: [0, 0, 1], x: [1, 0, 0])
  frame h1 = place(origin: [8, 0, 8], z: [0, 0, 1], x: [1, 0, 0])
  frame hinge_axis = place(origin: [18, 0, 8], z: [0, 1, 0], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "pin.part",
        r#"partdown 2
part "Pin" {
  param pin_d: length = 6 in 2..20 "Pin diameter"
  sketch s on xy(-6) { c = circle(d: pin_d) }
  body = extrude(s, 10)
  frame shoulder = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "sleeve.part",
        r#"partdown 2
part "Sleeve" {
  sketch s on xy(-6) { o = circle(d: 10) i = circle(d: 6) r = o - i }
  body = extrude(s, 6)
  frame top_ref = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "flap.part",
        r#"partdown 2
part "Flap" {
  sketch s on xy { r = rect(14, 10, center: [7, 0]) }
  body = extrude(s, 2)
  frame pivot = place(origin: [0, 0, 0], z: [0, 1, 0], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "arm.part",
        r#"partdown 2
part "Arm" {
  sketch s on xy { r = rect(8, 2, center: [4, 0]) }
  body = extrude(s, 2)
  frame pivot = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );

    // 1. Deferred post-parse `sweep: []` declared BEFORE `joint hinge` still expands and catches clash.
    let deferred_src = r#"partdown 3
assembly "DeferredEmptySweep" {
  check no_collisions(sweep: [])
  use base = part("base.part")
  use flap = part("flap.part")
  joint hinge = revolute(base.hinge_axis, flap.pivot, same_way: true, limit: 0..180 deg, at: 0 deg)
}
"#;
    let err = compile_assembly(deferred_src, &dir.write("deferred.asm", deferred_src))
        .err()
        .unwrap();
    assert!(
        err.to_string().contains("no_collisions(sweep)"),
        "expected deferred sweep:[] to catch mid-swing clash, got: {err}"
    );

    // 2. 9 bounded movable driver joints (> MAX_SWEEP_AXES=8):
    //    - `sweep: []` runs 1D per-axis fallback and catches clash on the 9th joint `j8`.
    //    - explicit 9-axis `sweep: [j0, ..., j8]` still returns E_MODEL max-axes error.
    let mut nine_body = String::from("partdown 3\nassembly \"NineAxes\" {\n");
    for i in 0..9 {
        let x = i as f64 * 25.0;
        nine_body.push_str(&format!(
            "  frame f{i} = place(origin: [{x}, 0, 0], z: [0, 0, 1], x: [1, 0, 0])\n"
        ));
        nine_body.push_str(&format!("  use a{i} = part(\"arm.part\")\n"));
        nine_body.push_str(&format!(
            "  joint j{i} = revolute(f{i}, a{i}.pivot, same_way: true, limit: 0..180 deg, at: 0 deg)\n"
        ));
    }
    // Place a static post at x = 200 - 5 = 195 so arm a8 (at x = 200, length 8) is clear at 0 deg
    // (x in 200..208) and hits the post when j8 swings to 180 deg (x in 192..200)!
    nine_body.push_str("  frame post_f = place(origin: [195, 0, 0], z: [0, 0, 1], x: [1, 0, 0])\n");
    nine_body.push_str("  use post = part(\"pin.part\", pin_d: 3)\n");
    nine_body.push_str("  joint jp = fixed(post_f, post.shoulder, same_way: true)\n");

    let nine_auto = format!("{nine_body}  check no_collisions(sweep: [])\n}}\n");
    let err_auto = compile_assembly(&nine_auto, &dir.write("nine_auto.asm", &nine_auto))
        .err()
        .unwrap();
    assert!(
        err_auto
            .to_string()
            .contains("no_collisions(sweep) failed at"),
        "expected 9-axis auto sweep:[] 1D fallback to catch clash on j8, got: {err_auto}"
    );

    let nine_explicit = format!(
        "{nine_body}  check no_collisions(sweep: [j0, j1, j2, j3, j4, j5, j6, j7, j8])\n}}\n"
    );
    let err_exp = compile_assembly(&nine_explicit, &dir.write("nine_exp.asm", &nine_explicit))
        .err()
        .unwrap();
    assert_eq!(err_exp.kind(), ErrorKind::Model);
    assert!(
        err_exp.to_string().contains("exceeds maximum of 8"),
        "expected explicit 9-axis sweep rejection, got: {err_exp}"
    );

    // 3. Explicit `pressed(..., by: 0.05 mm)` upper bound is enforced (not masked by 0.15 * r_bore).
    let masked_by = r#"partdown 2
assembly "StrictPressedBy" {
  use base = part("base.part", bore_d: 6)
  use pin = part("pin.part", pin_d: 6.3)
  joint seat = fixed(base.h0, pin.shoulder, same_way: true)
  fit p = pressed(pin, base, by: 0.05 mm)
}
"#;
    let err = compile_assembly(masked_by, &dir.write("strict_by.asm", masked_by))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("excessive"), "err={err}");

    // 4. Multi-copy 1-to-N verification: 1 pin + 2 sleeves where sleeves[1] is unengaged MUST fail!
    let one_to_many_bad = r#"partdown 2
assembly "UnengagedSecondSleeve" {
  use pin = part("pin.part", pin_d: 6.08)
  use sleeves = part("sleeve.part", copies: 2)
  frame f0 = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame f1 = place(origin: [25, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  joint jp = fixed(f0, pin.shoulder, same_way: true)
  joint js0 = fixed(f0, sleeves[0].top_ref, same_way: true)
  joint js1 = fixed(f1, sleeves[1].top_ref, same_way: true)
  fit p = pressed(pin, sleeves, by: 0.05 mm)
}
"#;
    let err = compile_assembly(
        one_to_many_bad,
        &dir.write("one_to_many_bad.asm", one_to_many_bad),
    )
    .err()
    .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("sleeves[1]"), "err={err}");

    // 5. Per-instance coaxial exemption: pins[0..2] pressed into sleeves[0..2] where pins[0]
    //    and pins[1] are spaced only 6 mm apart so pins[0] engages sleeves[0] AND collides
    //    non-coaxially with sleeves[1] -> MUST FAIL `no_collisions()`!
    let cross_copy_clash = r#"partdown 2
assembly "CrossCopyClash" {
  use pins = part("pin.part", copies: 2, pin_d: 6.06)
  use sleeves = part("sleeve.part", copies: 2)
  frame f0 = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame f1 = place(origin: [7, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  joint jp0 = fixed(f0, pins[0].shoulder, same_way: true)
  joint jp1 = fixed(f1, pins[1].shoulder, same_way: true)
  joint js0 = fixed(f0, sleeves[0].top_ref, same_way: true)
  joint js1 = fixed(f1, sleeves[1].top_ref, same_way: true)
  fit p = pressed(pins, sleeves, by: 0.05 mm)
  check no_collisions()
}
"#;
    let err = compile_assembly(
        cross_copy_clash,
        &dir.write("cross_copy.asm", cross_copy_clash),
    )
    .err()
    .unwrap();
    assert!(
        err.to_string().contains("no_collisions"),
        "expected cross-copy pins[0]/sleeves[1] clash to fail no_collisions, got: {err}"
    );

    // 6. `Assembly::audit` does not emit false `zero_clearance_fit` or `moving_joint_interference`
    //    warnings on a cylindrical joint declared as `fit = threaded(...)`.
    let threaded_cyl_joint = r#"partdown 2
assembly "ThreadedCylAudit" {
  use base = part("base.part", bore_d: 6)
  use pin = part("pin.part", pin_d: 6.2)
  joint screw = cylindrical(base.h0, pin.shoulder, same_way: true, limit: 0..360 deg, at: 0 deg, pitch: 1 mm)
  fit f = threaded(pin, base, pitch: 1 mm)
}
"#;
    let asm = compile_assembly(
        threaded_cyl_joint,
        &dir.write("threaded_audit.asm", threaded_cyl_joint),
    )
    .unwrap();
    let audit = asm.audit(&AuditOptions::default());
    assert!(
        !audit.warnings.iter().any(|w| matches!(
            w.code.as_str(),
            "zero_clearance_fit" | "moving_joint_interference"
        )),
        "unexpected moving-joint fit warning on threaded pair: {:?}",
        audit.warnings
    );
}
