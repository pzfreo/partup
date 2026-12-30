mod common;

use common::TempDir;
use partup::{
    AuditOptions, CompileOptions, ComponentCache, ErrorKind, compile_assembly, integrate_assembly,
};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    io::Write,
    process::{Command, Stdio},
};

fn run_cli(dir: &TempDir, args: &[&str]) -> (i32, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(dir.path())
        .args(args)
        .output()
        .unwrap();
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

fn run_json(dir: &TempDir, args: &[&str], expected_code: i32) -> Value {
    let mut full = args.to_vec();
    full.push("--json");
    let (code, stdout, stderr) = run_cli(dir, &full);
    assert_eq!(
        code, expected_code,
        "args={full:?}\nstdout={stdout}\nstderr={stderr}"
    );
    assert!(stderr.is_empty(), "unexpected stderr: {stderr}");
    serde_json::from_str(&stdout).unwrap_or_else(|e| panic!("invalid json: {e}\n{stdout}"))
}

fn run_session(dir: &TempDir, requests: &[Value]) -> Vec<Value> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(dir.path())
        .args(["session"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let stdin = child.stdin.as_mut().unwrap();
        for req in requests {
            writeln!(stdin, "{req}").unwrap();
        }
    }
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "session exited with {:?}\nstderr={}",
        out.status,
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("bad json line {l}: {e}")))
        .collect()
}

#[test]
fn assembly_density_weighted_mass_com_copies_nested_and_partial_coverage() {
    let dir = TempDir::new("asm-mass-rollup");

    // 10 x 10 x 10 mm aluminium cube (V = 1000 mm^3, rho = 2.7 g/cm^3 -> m = 2.7 g),
    // geometric centroid at [0, 0, 5], with two mount frames at x = 20 and x = 40.
    dir.write(
        "alum.part",
        r#"partdown 2
part "AlumBlock" {
  material "6061-T6" (density: 2.7 g/cm3)
  sketch s on xy { r = rect(10, 10) }
  body = extrude(s, 10)
  frame mount0 = place(origin: [20, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame mount1 = place(origin: [40, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame origin_ref = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    // 10 x 10 x 10 mm steel cube (V = 1000 mm^3, rho = 7.85 g/cm^3 -> m = 7.85 g).
    dir.write(
        "steel.part",
        r#"partdown 2
part "SteelBlock" {
  material "1018" (density: 7.85 g/cm3)
  sketch s on xy { r = rect(10, 10) }
  body = extrude(s, 10)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    // Plain block without material density.
    dir.write(
        "plain.part",
        r#"partdown 2
part "PlainBlock" {
  sketch s on xy { r = rect(10, 10) }
  body = extrude(s, 10)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    let full_asm = r#"partdown 2
assembly "TwoMaterial" {
  use base = part("alum.part")
  use weights = part("steel.part", copies: 2)
  joint j0 = fixed(base.mount0, weights[0].base, same_way: true)
  joint j1 = fixed(base.mount1, weights[1].base, same_way: true)
}"#;
    let full_path = dir.write("full.asm", full_asm);

    let expected_mass = 2.7 + 7.85 * 2.0; // 18.4 g
    let expected_com_x = (2.7 * 0.0 + 7.85 * 20.0 + 7.85 * 40.0) / expected_mass; // 471 / 18.4 = 25.597826...

    // 1. Library API (`compile_assembly`)
    let asm = compile_assembly(full_asm, &full_path).unwrap();
    let mass_g = asm.mass_g.expect("full coverage should produce mass_g");
    let com = asm
        .center_of_mass_mm
        .expect("full coverage should produce center_of_mass_mm");
    common::assert_close(mass_g, expected_mass, 1e-6);
    common::assert_close(com[0], expected_com_x, 1e-6);
    common::assert_close(com[1], 0.0, 1e-6);
    common::assert_close(com[2], 5.0, 1e-6);
    // Geometric centroid sits at x = 20.0; steel shifts CoM noticeably to +X.
    common::assert_close(asm.measurements.centroid[0], 20.0, 1e-6);
    assert!(com[0] > asm.measurements.centroid[0] + 5.0);
    assert!(!asm.mass.partial_coverage);
    assert_eq!(asm.mass.known_components, 3);
    assert_eq!(asm.mass.total_components, 3);
    assert_eq!(asm.mass.components.len(), 3);

    // 2. Cached integration API (`integrate_assembly`)
    let mut cache = ComponentCache::new();
    let integrated = integrate_assembly(
        full_asm,
        &full_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        CompileOptions::default(),
    )
    .unwrap();
    common::assert_close(integrated.assembly.mass_g.unwrap(), expected_mass, 1e-6);
    common::assert_close(
        integrated.assembly.center_of_mass_mm.unwrap()[0],
        expected_com_x,
        1e-6,
    );

    // 3. Nested subassembly propagation (shifted +10 mm in Y via parent joint).
    let parent_asm = r#"partdown 2
assembly "ParentMass" {
  frame mount = place(origin: [0, 10, 0], z: [0, 0, 1], x: [1, 0, 0])
  use sub = assembly("full.asm")
  joint j = fixed(mount, sub.base.origin_ref, same_way: true)
}"#;
    let parent_path = dir.write("parent.asm", parent_asm);
    let nested = compile_assembly(parent_asm, &parent_path).unwrap();
    common::assert_close(nested.mass_g.unwrap(), expected_mass, 1e-6);
    let ncom = nested.center_of_mass_mm.unwrap();
    common::assert_close(ncom[0], expected_com_x, 1e-6);
    common::assert_close(ncom[1], 10.0, 1e-6);
    common::assert_close(ncom[2], 5.0, 1e-6);

    // 4. CLI `partup info` human text, `--json`, and `--json --compact`.
    let (code, stdout, stderr) = run_cli(&dir, &["info", "full.asm"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("18.400 g"), "stdout={stdout}");
    assert!(stdout.contains("CoM"), "stdout={stdout}");
    assert!(stdout.contains("25.598"), "stdout={stdout}");

    for extra in [
        &["info", "full.asm"][..],
        &["info", "full.asm", "--compact"][..],
    ] {
        let info_j = run_json(&dir, extra, 0);
        common::assert_close(info_j["mass_g"].as_f64().unwrap(), expected_mass, 1e-6);
        let c_arr = info_j["center_of_mass_mm"].as_array().unwrap();
        common::assert_close(c_arr[0].as_f64().unwrap(), expected_com_x, 1e-6);
        common::assert_close(c_arr[1].as_f64().unwrap(), 0.0, 1e-6);
        common::assert_close(c_arr[2].as_f64().unwrap(), 5.0, 1e-6);
        assert!(info_j.get("mass_coverage").is_none());
    }

    // 5. Session `build_verify_render` summary includes `mass_g` and `center_of_mass_mm`.
    let replies = run_session(
        &dir,
        &[json!({
            "id": 1,
            "op": "build_verify_render",
            "params": { "path": "full.asm", "audit": false }
        })],
    );
    assert_eq!(replies.len(), 1);
    assert_eq!(replies[0]["ok"], true, "reply={}", replies[0]);
    let res = &replies[0]["result"];
    common::assert_close(res["mass_g"].as_f64().unwrap(), expected_mass, 1e-6);
    common::assert_close(
        res["center_of_mass_mm"][0].as_f64().unwrap(),
        expected_com_x,
        1e-6,
    );

    // 6. Partial material coverage: one part omits density -> `mass_g` & `center_of_mass_mm` are None,
    //    `mass_coverage` reports known subset without misrepresenting whole-assembly mass.
    let partial_asm = r#"partdown 2
assembly "PartialMaterial" {
  use base = part("alum.part")
  use unknown = part("plain.part")
  joint j = fixed(base.mount0, unknown.base, same_way: true)
}"#;
    let partial_path = dir.write("partial.asm", partial_asm);
    let partial = compile_assembly(partial_asm, &partial_path).unwrap();
    assert!(partial.mass_g.is_none());
    assert!(partial.center_of_mass_mm.is_none());
    assert!(partial.mass.partial_coverage);
    assert_eq!(partial.mass.known_components, 1);
    assert_eq!(partial.mass.total_components, 2);
    common::assert_close(partial.mass.known_mass_g, 2.7, 1e-6);
    assert_eq!(partial.mass.missing_material_components, vec!["unknown"]);

    let partial_j = run_json(&dir, &["info", "partial.asm"], 0);
    assert!(partial_j.get("mass_g").is_none());
    assert!(partial_j.get("center_of_mass_mm").is_none());
    assert_eq!(partial_j["mass_coverage"]["complete"], false);
    assert_eq!(partial_j["mass_coverage"]["known_components"], 1);
    assert_eq!(partial_j["mass_coverage"]["total_components"], 2);
    common::assert_close(
        partial_j["mass_coverage"]["known_mass_g"].as_f64().unwrap(),
        2.7,
        1e-6,
    );
}

#[test]
fn threaded_fit_verifies_coaxial_engagement_and_rejects_defects() {
    let dir = TempDir::new("asm-threaded-fit");

    dir.write(
        "plate.part",
        r#"partdown 2
part "Plate" {
  param hole_d: length = 4.2 in 1..20 "Hole diameter"
  sketch s on xy { r = rect(40, 20) }
  body = extrude(s, 6)
  h = hole(body.top, at: [[-10, 0], [10, 0]], d: hole_d)
  frame holes = axis(h, at: body.top)
  frame h_left = place(origin: [-10, 0, 6], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    dir.write(
        "plate_one_hole.part",
        r#"partdown 2
part "OneHolePlate" {
  sketch s on xy { r = rect(40, 20) }
  body = extrude(s, 6)
  h1 = hole(body.top, at: [[-10, 0]], d: 4.2)
  frame h0 = place(origin: [-10, 0, 6], z: [0, 0, 1], x: [1, 0, 0])
  frame h1_missing = place(origin: [10, 0, 6], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    dir.write(
        "plate_solid.part",
        r#"partdown 2
part "SolidPlate" {
  sketch s on xy { r = rect(40, 20) }
  body = extrude(s, 6)
  frame h_left = place(origin: [-10, 0, 6], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    dir.write(
        "bolt.part",
        r#"partdown 2
part "Bolt" {
  param shank_d: length = 5 in 1..20 "Shank diameter"
  sketch head_s on xy { c = circle(d: shank_d * 1.6) }
  head = extrude(head_s, 3)
  sketch shank_s on xy(-10) { c = circle(d: shank_d) }
  shank = extrude(shank_s, 10)
  frame under_head = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    // 1. Valid fits: ISO 2306 M5 pilot (4.2 mm), clearance hole (5.5 mm), flush nominal (5.0 mm).
    for hole_d in [4.2, 5.0, 5.5] {
        let src = format!(
            r#"partdown 2
assembly "ValidBolt" {{
  use plate = part("plate.part", hole_d: {hole_d})
  use bolt = part("bolt.part", shank_d: 5)
  joint j = fixed(plate.h_left, bolt.under_head, same_way: true)
  fit fast = threaded(bolt, plate)
}}"#
        );
        let p = dir.write("ok.asm", &src);
        compile_assembly(&src, &p).unwrap_or_else(|e| panic!("hole_d={hole_d} failed: {e}"));
    }

    // 2. Valid `copies: 2` bolts on a 2-hole frame set.
    let copies_ok = r#"partdown 2
assembly "TwoBoltsOk" {
  use plate = part("plate.part", hole_d: 4.2)
  use bolts = part("bolt.part", copies: 2, shank_d: 5)
  joint j = fixed(plate.holes, bolts.under_head, same_way: true)
  fit fast = threaded(bolts, plate)
}"#;
    let copies_ok_path = dir.write("copies_ok.asm", copies_ok);
    compile_assembly(copies_ok, &copies_ok_path).unwrap();

    // 3. Failing `copies: 2` where 2nd bolt has no hole in the plate.
    let copies_bad = r#"partdown 2
assembly "TwoBoltsMissingHole" {
  use plate = part("plate_one_hole.part")
  use bolts = part("bolt.part", copies: 2, shank_d: 5)
  joint j0 = fixed(plate.h0, bolts[0].under_head, same_way: true)
  joint j1 = fixed(plate.h1_missing, bolts[1].under_head, same_way: true)
  fit fast = threaded(bolts, plate)
}"#;
    let copies_bad_path = dir.write("copies_bad.asm", copies_bad);
    let err = compile_assembly(copies_bad, &copies_bad_path)
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(
        err.to_string().contains("bolts[1]"),
        "expected bolts[1] diagnostic, got: {err}"
    );
    assert_eq!(err.location().line, Some(7));

    // 4. Non-coaxial bolt (offset by 0.5 mm in X).
    let non_coaxial = r#"partdown 2
assembly "NonCoaxial" {
  use plate = part("plate.part", hole_d: 4.2)
  use bolt = part("bolt.part", shank_d: 5)
  joint j = fixed(plate.h_left, bolt.under_head, same_way: true,
    offset_a: place(origin: [0.5, 0, 0], z: [0, 0, 1], x: [1, 0, 0]))
  fit fast = threaded(bolt, plate)
}"#;
    let err = compile_assembly(non_coaxial, &dir.write("non_coax.asm", non_coaxial))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.location().line.is_some());
    assert!(err.to_string().contains("coaxial"), "err={err}");

    // 5. Axially disjoint bolt (floating 12 mm above plate top so shank z in [8, 18], plate in [0, 6]).
    let disjoint = r#"partdown 2
assembly "DisjointAxial" {
  use plate = part("plate.part", hole_d: 4.2)
  use bolt = part("bolt.part", shank_d: 5)
  joint j = fixed(plate.h_left, bolt.under_head, same_way: true,
    offset_a: place(origin: [0, 0, 12], z: [0, 0, 1], x: [1, 0, 0]))
  fit fast = threaded(bolt, plate)
}"#;
    let err = compile_assembly(disjoint, &dir.write("disjoint.asm", disjoint))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("axial overlap"), "err={err}");

    // 6. Incompatible diameter: M8 bolt (d=8) in M3 hole (d=3).
    let bad_dia = r#"partdown 2
assembly "BadDia" {
  use plate = part("plate.part", hole_d: 3)
  use bolt = part("bolt.part", shank_d: 8)
  joint j = fixed(plate.h_left, bolt.under_head, same_way: true)
  fit fast = threaded(bolt, plate)
}"#;
    let bad_dia_path = dir.write("bad_dia.asm", bad_dia);
    let err = compile_assembly(bad_dia, &bad_dia_path).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(
        err.to_string().contains("incompatible diameters"),
        "err={err}"
    );

    // Also verify CLI emits located E_MODEL diagnostic for bad threaded fit.
    let cli_err = run_json(&dir, &["check", "bad_dia.asm"], 1);
    assert_eq!(cli_err["ok"], false);
    assert_eq!(cli_err["errors"][0]["code"], "E_MODEL");
    assert_eq!(cli_err["errors"][0]["line"], 6);

    // 7. Solid plate with no hole at all -> fails with E_MODEL.
    let no_hole = r#"partdown 2
assembly "NoHole" {
  use plate = part("plate_solid.part")
  use bolt = part("bolt.part", shank_d: 5)
  joint j = fixed(plate.h_left, bolt.under_head, same_way: true)
  fit fast = threaded(bolt, plate)
}"#;
    let err = compile_assembly(no_hole, &dir.write("no_hole.asm", no_hole))
        .err()
        .unwrap();
    assert_eq!(err.kind(), ErrorKind::Model);
    assert!(err.to_string().contains("no cylindrical bore"), "err={err}");
}

#[test]
fn moving_joint_audit_flags_zero_clearance_and_interference_only_on_moving_joints() {
    let dir = TempDir::new("asm-joint-clearance");

    dir.write(
        "block.part",
        r#"partdown 2
part "Block" {
  param bore_d: length = 8 in 2..20 "Bore diameter"
  sketch s on xy { r = rect(24, 24) }
  body = extrude(s, 10)
  h = hole(body.top, at: [0, 0], d: bore_d)
  frame bore = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    dir.write(
        "pin.part",
        r#"partdown 2
part "Pin" {
  param pin_d: length = 8 in 2..20 "Pin diameter"
  sketch s on xy { c = circle(d: pin_d) }
  body = extrude(s, 16)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    // Hollow shaft in bossed plate: ensure unrelated outer boss vs inner hollow hole
    // does NOT produce a false interference warning when mating clearance is positive.
    dir.write(
        "hollow_pin.part",
        r#"partdown 2
part "HollowPin" {
  sketch s on xy { outer = circle(d: 8) inner = circle(d: 4) ring = outer - inner }
  body = extrude(s, 16)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );
    dir.write(
        "boss_housing.part",
        r#"partdown 2
part "BossHousing" {
  sketch s on xy { outer = circle(d: 16) bore = circle(d: 8.2) ring = outer - bore }
  body = extrude(s, 10)
  frame bore = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    // 1. Revolute joint with exact d: 8 pin in d: 8 bore -> zero_clearance_fit warning.
    dir.write(
        "rev_zero.asm",
        r#"partdown 2
assembly "RevZero" {
  use housing = part("block.part", bore_d: 8)
  use shaft = part("pin.part", pin_d: 8)
  joint hinge = revolute(housing.bore, shaft.axis, same_way: true)
}"#,
    );
    let rev_zero = run_json(&dir, &["audit", "rev_zero.asm"], 0);
    assert_eq!(rev_zero["passed"], false);
    let warns = rev_zero["warnings"].as_array().unwrap();
    let zc = warns
        .iter()
        .find(|w| w["code"] == "zero_clearance_fit")
        .unwrap_or_else(|| panic!("expected zero_clearance_fit warning, got: {warns:?}"));
    assert_eq!(zc["severity"], "warning");
    assert_eq!(zc["feature"], "hinge");
    assert!(zc["location_mm"].is_array());
    common::assert_close(zc["location_mm"][0].as_f64().unwrap(), 0.0, 1e-4);
    common::assert_close(zc["location_mm"][1].as_f64().unwrap(), 0.0, 1e-4);
    common::assert_close(zc["location_mm"][2].as_f64().unwrap(), 5.0, 1e-4);
    assert!(
        zc["message"].as_str().unwrap().contains("0.02..0.05 mm"),
        "expected actionable clearance hint, got: {}",
        zc["message"]
    );
    // `--strict` exits non-zero.
    let rev_zero_strict = run_json(&dir, &["audit", "rev_zero.asm", "--strict"], 1);
    assert_eq!(rev_zero_strict["ok"], false);

    // 2. Revolute joint with d: 8.2 bore (0.1 mm radial clearance) -> clean pass!
    dir.write(
        "rev_ok.asm",
        r#"partdown 2
assembly "RevOk" {
  use housing = part("block.part", bore_d: 8.2)
  use shaft = part("pin.part", pin_d: 8)
  joint hinge = revolute(housing.bore, shaft.axis, same_way: true)
}"#,
    );
    let rev_ok = run_json(&dir, &["audit", "rev_ok.asm", "--strict"], 0);
    assert_eq!(rev_ok["ok"], true);
    assert_eq!(rev_ok["passed"], true);
    assert!(rev_ok["warnings"].as_array().unwrap().is_empty());

    // 3. Fixed joint with exact d: 8 pin in d: 8 bore -> NOT flagged as moving-joint seizure!
    dir.write(
        "fixed_zero.asm",
        r#"partdown 2
assembly "FixedZero" {
  use housing = part("block.part", bore_d: 8)
  use shaft = part("pin.part", pin_d: 8)
  joint press = fixed(housing.bore, shaft.axis, same_way: true)
}"#,
    );
    let fixed_aud = run_json(&dir, &["audit", "fixed_zero.asm"], 0);
    let fixed_warns = fixed_aud["warnings"].as_array().unwrap();
    assert!(
        !fixed_warns
            .iter()
            .any(|w| w["code"] == "zero_clearance_fit" || w["code"] == "moving_joint_interference"),
        "fixed joint must not be flagged as moving-joint seizure, got: {fixed_warns:?}"
    );
    let fixed_strict = run_json(
        &dir,
        &["audit", "fixed_zero.asm", "--min-wall", "0", "--strict"],
        0,
    );
    assert_eq!(fixed_strict["ok"], true);
    assert_eq!(fixed_strict["passed"], true);
    assert!(fixed_strict["warnings"].as_array().unwrap().is_empty());

    // 4. Revolute joint with radial interference (d: 8.2 shaft in d: 8.0 bore).
    dir.write(
        "rev_interfere.asm",
        r#"partdown 2
assembly "RevInterfere" {
  use housing = part("block.part", bore_d: 8)
  use shaft = part("pin.part", pin_d: 8.2)
  joint hinge = revolute(housing.bore, shaft.axis, same_way: true)
}"#,
    );
    let rev_int = run_json(&dir, &["audit", "rev_interfere.asm"], 0);
    let warns = rev_int["warnings"].as_array().unwrap();
    assert!(
        warns
            .iter()
            .any(|w| w["code"] == "moving_joint_interference"),
        "expected moving_joint_interference, got: {warns:?}"
    );

    // 5. Prismatic joint with exact d: 8 rod in d: 8 sleeve -> zero_clearance_fit.
    dir.write(
        "pris_zero.asm",
        r#"partdown 2
assembly "PrisZero" {
  use sleeve = part("block.part", bore_d: 8)
  use rod = part("pin.part", pin_d: 8)
  joint slide = prismatic(sleeve.bore, rod.axis, same_way: true, limit: 0..5, at: 1)
}"#,
    );
    let pris = run_json(&dir, &["audit", "pris_zero.asm"], 0);
    assert!(
        pris["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "zero_clearance_fit"),
        "warnings={}",
        pris["warnings"]
    );

    // 6. Hollow shaft (d_in=4, d_out=8) in boss (d_bore=8.2, d_outer=16) -> clean!
    dir.write(
        "hollow_ok.asm",
        r#"partdown 2
assembly "HollowOk" {
  use housing = part("boss_housing.part")
  use shaft = part("hollow_pin.part")
  joint hinge = revolute(housing.bore, shaft.axis, same_way: true)
}"#,
    );
    let hollow = run_json(&dir, &["audit", "hollow_ok.asm", "--strict"], 0);
    assert_eq!(hollow["ok"], true);
    assert_eq!(hollow["passed"], true);
}

#[test]
fn coupled_gear_mesh_audit_verifies_spacing_and_phase() {
    let dir = TempDir::new("asm-gear-mesh");

    // External spur gear z = 20, module = 2 -> r_pitch = 20, r_tip = 22, r_root = 17.5.
    // Nominal center distance for two identical z = 20 gears is cd = 40 mm.
    // Half-tooth phase alignment for even z2 = 20 is 180 deg / 20 = 9 deg.
    dir.write(
        "spur.part",
        r#"partdown 2
part "SpurGear" {
  param phase: angle = 0 deg in -180..180 deg "Tooth phase"
  sketch s on xy {
    outer = gear(20, module: 2, turn: phase)
    bore = circle(d: 8)
    profile = outer - bore
  }
  body = extrude(s, 6)
  frame hub = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    let make_asm = |cd: f64, phase2_deg: f64, ratio: f64| {
        format!(
            r#"partdown 2
assembly "GearPair" {{
  frame ax1 = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame ax2 = place(origin: [{cd}, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  use g1 = part("spur.part", phase: 0 deg)
  use g2 = part("spur.part", phase: {phase2_deg} deg)
  joint j1 = revolute(ax1, g1.hub, same_way: true, at: 0 deg)
  joint j2 = revolute(ax2, g2.hub, same_way: true, follows: j1, ratio: {ratio})
}}"#
        )
    };

    // 1. Properly spaced (cd = 40) & phase-aligned (phase2 = 9 deg = 180/20 deg), ratio = -1 -> PASS!
    let ok_src = make_asm(40.0, 9.0, -1.0);
    let ok_path = dir.write("gear_ok.asm", &ok_src);
    let asm_ok = compile_assembly(&ok_src, &ok_path).unwrap();
    let rep_ok = asm_ok.audit(&AuditOptions::for_assembly());
    assert!(
        rep_ok.passed,
        "expected clean gear mesh audit, got warnings: {:?}",
        rep_ok.warnings
    );
    let cli_ok = run_json(&dir, &["audit", "gear_ok.asm", "--strict"], 0);
    assert_eq!(cli_ok["ok"], true);
    assert_eq!(cli_ok["passed"], true);

    // 2. Spaced too far apart (cd = 46 > r_tip_1 + r_tip_2 = 44) -> gear_disengaged!
    let far_src = make_asm(46.0, 9.0, -1.0);
    dir.write("gear_far.asm", &far_src);
    let cli_far = run_json(&dir, &["audit", "gear_far.asm"], 0);
    assert_eq!(cli_far["passed"], false);
    assert!(
        cli_far["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "gear_disengaged"),
        "warnings={}",
        cli_far["warnings"]
    );

    // 3. Spaced too close (cd = 34 < r_root_1 + r_root_2 = 35) -> gear_bottomed_out!
    let close_src = make_asm(34.0, 9.0, -1.0);
    dir.write("gear_close.asm", &close_src);
    let cli_close = run_json(&dir, &["audit", "gear_close.asm"], 0);
    assert_eq!(cli_close["passed"], false);
    assert!(
        cli_close["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "gear_bottomed_out"),
        "warnings={}",
        cli_close["warnings"]
    );

    // 4. Phase-misaligned tip-to-tip (cd = 40, phase2 = 0 deg on even z=20 gears) -> gear_tooth_clash!
    let clash_src = make_asm(40.0, 0.0, -1.0);
    dir.write("gear_clash.asm", &clash_src);
    let cli_clash = run_json(&dir, &["audit", "gear_clash.asm"], 0);
    assert_eq!(cli_clash["passed"], false);
    assert!(
        cli_clash["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "gear_tooth_clash"),
        "warnings={}",
        cli_clash["warnings"]
    );
    let cli_clash_strict = run_json(&dir, &["audit", "gear_clash.asm", "--strict"], 1);
    assert_eq!(cli_clash_strict["ok"], false);

    // 5. Phase-aligned at t = 0 (phase2 = 9 deg) but wrong ratio sign (+1 instead of -1)
    //    -> sub-pitch rotation check catches tooth clash!
    let wrong_sign_src = make_asm(40.0, 9.0, 1.0);
    dir.write("gear_wrong_ratio.asm", &wrong_sign_src);
    let cli_ws = run_json(&dir, &["audit", "gear_wrong_ratio.asm"], 0);
    assert_eq!(cli_ws["passed"], false);
    assert!(
        cli_ws["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "gear_tooth_clash"),
        "warnings={}",
        cli_ws["warnings"]
    );
}
