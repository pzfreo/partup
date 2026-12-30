//! End-to-end cross-feature integration tests for Epic #318:
//! - Multi-pose activation & kinematic sweeps (#311)
//! - Component PMI & nested leaf collision diagnostics (#312)
//! - Per-component colour renders, `--explode`, and hierarchical AP214 STEP (#313)
//! - Assembly `--stubs`, COTS STEP `--wrap`, `docs mechanisms`, & bundled mechanisms (#314, #316)
//! - Mechanical fit & coupled gear-mesh audit, geometric `threaded` fit, and density-weighted mass/CoM (#315)

use partup::{AssemblyOptions, AuditOptions, compile_assembly, compile_assembly_pose};
use serde_json::Value;
use std::collections::BTreeMap;
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};

static NEXT_TMP: AtomicU64 = AtomicU64::new(0);

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let id = NEXT_TMP.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("partup-epic318-{tag}-{}-{id}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }

    fn join(&self, name: impl AsRef<Path>) -> PathBuf {
        self.0.join(name)
    }

    fn write(&self, name: &str, text: &str) -> PathBuf {
        let p = self.0.join(name);
        fs::write(&p, text).expect("write fixture");
        p
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn partup_bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_partup"))
}

fn run_json(cwd: &Path, args: &[&str], expected_code: i32) -> Value {
    let out = partup_bin()
        .current_dir(cwd)
        .args(args)
        .output()
        .expect("run partup");
    assert_eq!(
        out.status.code(),
        Some(expected_code),
        "args={args:?}\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    serde_json::from_slice(&out.stdout).unwrap_or_else(|e| {
        panic!(
            "invalid json for {args:?}: {e}\nstdout:\n{}",
            String::from_utf8_lossy(&out.stdout)
        )
    })
}

fn count_substr(haystack: &str, needle: &str) -> usize {
    haystack.matches(needle).count()
}

#[test]
fn bundled_mechanisms_cross_feature_poses_audit_hierarchical_step_and_explode() {
    let d = TempDir::new("bundled-cross");
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"));

    for (asm_rel, expected_instances, alt_pose) in [
        ("examples/gear_stage.asm", 3usize, "quarter"),
        ("examples/actuator.asm", 4usize, "extended"),
    ] {
        let asm_path = repo_root.join(asm_rel);
        let asm_str = asm_path.to_str().unwrap();
        let stem = asm_path.file_stem().unwrap().to_str().unwrap();

        // 1. `check --pose all` passes default and every declared pose.
        let chk_all = run_json(d.path(), &["check", asm_str, "--pose", "all", "--json"], 0);
        assert_eq!(chk_all["ok"], true, "{asm_rel}: {chk_all}");
        let checks = chk_all["checks"].as_array().unwrap();
        assert!(
            checks.iter().all(|c| c["passed"] == true),
            "{asm_rel} failing check in --pose all: {chk_all}"
        );

        // 2. `audit --strict` passes with zero mechanical/geometric warnings in both default and alt pose.
        for pose_args in [vec![], vec!["--pose", alt_pose]] {
            let mut args = vec!["audit", asm_str];
            args.extend(pose_args.iter().copied());
            args.extend(["--strict", "--json"]);
            let aud = run_json(d.path(), &args, 0);
            assert_eq!(aud["ok"], true, "{asm_rel} {pose_args:?}: {aud}");
            assert_eq!(aud["passed"], true, "{asm_rel} {pose_args:?}: {aud}");
            assert_eq!(
                aud["warnings"].as_array().unwrap().len(),
                0,
                "{asm_rel} {pose_args:?} expected 0 audit warnings: {aud}"
            );
        }

        // 3. `build --verify` exports hierarchical AP214 STEP with NEXT_ASSEMBLY_USAGE_OCCURRENCE.
        let step_out = d.join(format!("{stem}.step"));
        let built = run_json(
            d.path(),
            &[
                "build",
                asm_str,
                "-o",
                step_out.to_str().unwrap(),
                "--verify",
                "--json",
            ],
            0,
        );
        assert_eq!(built["ok"], true, "{asm_rel}: {built}");
        let step_text = fs::read_to_string(&step_out).expect("read step");
        assert_eq!(
            count_substr(&step_text, "NEXT_ASSEMBLY_USAGE_OCCURRENCE("),
            expected_instances,
            "{asm_rel} should emit {expected_instances} hierarchical STEP occurrences"
        );

        // 4. `render --explode 1.5` produces a distinct PNG from `--explode 0`.
        let png_asm = d.join(format!("{stem}_assembled.png"));
        let png_exp = d.join(format!("{stem}_exploded.png"));
        let r0 = run_json(
            d.path(),
            &["render", asm_str, "-o", png_asm.to_str().unwrap(), "--json"],
            0,
        );
        let r1 = run_json(
            d.path(),
            &[
                "render",
                asm_str,
                "--explode",
                "1.5",
                "-o",
                png_exp.to_str().unwrap(),
                "--json",
            ],
            0,
        );
        assert_eq!(r0["ok"], true);
        assert_eq!(r1["ok"], true);
        let b0 = fs::read(&png_asm).unwrap();
        let b1 = fs::read(&png_exp).unwrap();
        assert!(b0.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert!(b1.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert_ne!(
            b0, b1,
            "{asm_rel}: exploded render should differ visually from assembled render"
        );
    }
}

#[test]
fn pose_shifts_hierarchical_step_transforms_com_and_exploded_render() {
    let d = TempDir::new("pose-com-step");
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let actuator = repo_root.join("examples/actuator.asm");
    let actuator_str = actuator.to_str().unwrap();

    // 1. `info --pose retracted --json` vs `--pose extended --json` conserves total mass
    //    and shifts `center_of_mass_mm[0]` strictly along +X as the carriage travels +16 mm.
    let info_ret = run_json(
        d.path(),
        &["info", actuator_str, "--pose", "retracted", "--json"],
        0,
    );
    let info_ext = run_json(
        d.path(),
        &["info", actuator_str, "--pose", "extended", "--json"],
        0,
    );
    assert_eq!(info_ret["pose"], "retracted");
    assert_eq!(info_ext["pose"], "extended");
    let mass_ret = info_ret["mass_g"].as_f64().expect("retracted mass_g");
    let mass_ext = info_ext["mass_g"].as_f64().expect("extended mass_g");
    assert!(
        (mass_ret - mass_ext).abs() < 1e-6 && mass_ret > 0.0,
        "rigid motion must conserve total mass: ret={mass_ret}, ext={mass_ext}"
    );
    let com_ret_x = info_ret["center_of_mass_mm"][0]
        .as_f64()
        .expect("retracted CoM X");
    let com_ext_x = info_ext["center_of_mass_mm"][0]
        .as_f64()
        .expect("extended CoM X");
    assert!(
        com_ext_x - com_ret_x > 0.5,
        "extended pose must shift CoM +X: ret_x={com_ret_x}, ext_x={com_ext_x}"
    );

    // 2. Hierarchical STEP export in retracted vs extended poses shifts PlacedPart placements.
    let step_ret = d.join("actuator_retracted.step");
    let step_ext = d.join("actuator_extended.step");
    let b_ret = run_json(
        d.path(),
        &[
            "build",
            actuator_str,
            "--pose",
            "retracted",
            "-o",
            step_ret.to_str().unwrap(),
            "--verify",
            "--json",
        ],
        0,
    );
    let b_ext = run_json(
        d.path(),
        &[
            "build",
            actuator_str,
            "--pose",
            "extended",
            "-o",
            step_ext.to_str().unwrap(),
            "--verify",
            "--json",
        ],
        0,
    );
    assert_eq!(b_ret["ok"], true);
    assert_eq!(b_ext["ok"], true);
    let txt_ret = fs::read_to_string(&step_ret).unwrap();
    let txt_ext = fs::read_to_string(&step_ext).unwrap();
    assert_eq!(count_substr(&txt_ret, "NEXT_ASSEMBLY_USAGE_OCCURRENCE("), 4);
    assert_eq!(count_substr(&txt_ext, "NEXT_ASSEMBLY_USAGE_OCCURRENCE("), 4);
    assert_ne!(
        txt_ret, txt_ext,
        "hierarchical STEP placements must differ between retracted and extended poses"
    );
    // Readback info on both exported STEPs confirms conserved volume and shifted X centroid.
    let step_info_ret = run_json(d.path(), &["info", step_ret.to_str().unwrap(), "--json"], 0);
    let step_info_ext = run_json(d.path(), &["info", step_ext.to_str().unwrap(), "--json"], 0);
    let v_ret = step_info_ret["volume_mm3"].as_f64().unwrap();
    let v_ext = step_info_ext["volume_mm3"].as_f64().unwrap();
    assert!(
        (v_ret - v_ext).abs() < 1e-2,
        "volume should match across poses: ret={v_ret}, ext={v_ext}"
    );
    let cx_ret = step_info_ret["centroid_mm"][0].as_f64().unwrap();
    let cx_ext = step_info_ext["centroid_mm"][0].as_f64().unwrap();
    assert!(
        cx_ext - cx_ret > 0.5,
        "exported hierarchical STEP centroid X must shift +X: ret={cx_ret}, ext={cx_ext}"
    );

    // 3. Exploded render in retracted vs extended pose produces distinct valid PNGs.
    let png_ret = d.join("ret_exp.png");
    let png_ext = d.join("ext_exp.png");
    run_json(
        d.path(),
        &[
            "render",
            actuator_str,
            "--pose",
            "retracted",
            "--explode",
            "1.2",
            "-o",
            png_ret.to_str().unwrap(),
            "--json",
        ],
        0,
    );
    run_json(
        d.path(),
        &[
            "render",
            actuator_str,
            "--pose",
            "extended",
            "--explode",
            "1.2",
            "-o",
            png_ext.to_str().unwrap(),
            "--json",
        ],
        0,
    );
    assert_ne!(fs::read(&png_ret).unwrap(), fs::read(&png_ext).unwrap());

    // 4. Coloured assembly exported in an explicit `--pose` emits both COLOUR_RGB
    //    and NEXT_ASSEMBLY_USAGE_OCCURRENCE at the active pose.
    d.write(
        "base_c.part",
        r##"partdown 2
part "Base C" {
  color "#336699"
  material "Al" (density: 2.7 g/cm3)
  sketch s on xy { p = rect(20, 20) }
  body = extrude(s, 5)
  frame mount = place(body.top, at: [0, 0])
}
"##,
    );
    d.write(
        "slider_c.part",
        r##"partdown 2
part "Slider C" {
  color "#cc4422"
  material "Steel" (density: 7.85 g/cm3)
  sketch s on xy { p = rect(6, 6) }
  body = extrude(s, 6)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"##,
    );
    let color_asm = d.write(
        "color_slide.asm",
        r#"partdown 2
assembly "Color Slide" {
  use b = part("base_c.part")
  use s = part("slider_c.part")
  joint slide = prismatic(b.mount, s.base, same_way: true, limit: 0..20 mm, at: 2 mm)
  pose lifted = [slide: 15 mm]
  check no_collisions()
}
"#,
    );
    let c_step = d.join("color_lifted.step");
    let c_built = run_json(
        d.path(),
        &[
            "build",
            color_asm.to_str().unwrap(),
            "--pose",
            "lifted",
            "-o",
            c_step.to_str().unwrap(),
            "--verify",
            "--json",
        ],
        0,
    );
    assert_eq!(c_built["ok"], true);
    let c_txt = fs::read_to_string(&c_step).unwrap();
    assert_eq!(count_substr(&c_txt, "NEXT_ASSEMBLY_USAGE_OCCURRENCE("), 2);
    assert!(
        count_substr(&c_txt, "COLOUR_RGB(") >= 2,
        "expected per-component COLOUR_RGB styling in hierarchical STEP"
    );
    let c_info = run_json(d.path(), &["info", c_step.to_str().unwrap(), "--json"], 0);
    // Base Z=[0,5], Slider at lifted slide=15 => Z=[20, 26] => total Z height = 26 mm.
    let z_max = c_info["bbox_max_mm"][2].as_f64().unwrap();
    assert!(
        (z_max - 26.0).abs() < 1e-3,
        "expected lifted hierarchical STEP z_max=26 mm, got {z_max}"
    );
}

#[test]
fn carbon_polish_com_density_watch_revolute_axis_mirror_and_mcp_composition() {
    let d = TempDir::new("polish-verify");

    // Polish #1: Part declaring BOTH `material (density: ...)` AND explicit `com [...]`
    // honours the explicit CoM while computing density-based mass.
    d.write(
        "weighted.part",
        r#"partdown 2
part "Weighted Block" {
  material "Al" (density: 2.7 g/cm3)
  com [12, -3, 7]
  sketch s on xy { p = rect(10, 10) }
  body = extrude(s, 10)
}
"#,
    );
    let w_asm = d.write(
        "weighted.asm",
        r#"partdown 2
assembly "Weighted Asm" {
  use w = part("weighted.part")
}
"#,
    );
    let asm = compile_assembly(&fs::read_to_string(&w_asm).unwrap(), &w_asm).expect("compile");
    assert!(
        (asm.mass_g.unwrap() - 2.7).abs() < 1e-6,
        "expected 1000 mm^3 * 2.7 g/cm^3 = 2.7 g, got {:?}",
        asm.mass_g
    );
    let com = asm.center_of_mass_mm.expect("explicit CoM");
    assert!(
        (com[0] - 12.0).abs() < 1e-6 && (com[1] + 3.0).abs() < 1e-6 && (com[2] - 7.0).abs() < 1e-6,
        "expected explicit com [12, -3, 7], got {com:?}"
    );

    // Polish #2: Watch mode includes assembly mass in its cycle summary.
    {
        let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let actuator = repo_root.join("examples/actuator.asm");
        let mut child = partup_bin()
            .args(["check", actuator.to_str().unwrap(), "--watch", "--json"])
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn watch");
        let stdout = child.stdout.take().expect("stdout");
        let mut reader = BufReader::new(stdout);
        let mut line = String::new();
        reader.read_line(&mut line).expect("read watch line");
        let _ = child.kill();
        let _ = child.wait();
        let v: Value = serde_json::from_str(line.trim()).expect("watch json");
        assert_eq!(v["ok"], true, "{v}");
        let summary = v["summary"].as_str().unwrap_or("");
        assert!(
            summary.contains(" g)"),
            "expected watch assembly summary to include mass in grams, got: {summary:?}"
        );
    }

    // Polish #3: Off-axis coaxial exact-fit dowel on a revolute joint does NOT false-trigger
    // `zero_clearance_fit` (only features on the revolute axis are checked for running fit).
    d.write(
        "rev_base.part",
        r#"partdown 2
part "Rev Base" {
  sketch s on xy { p = rect(40, 20) }
  base = extrude(s, 6)
  // Main revolute shaft at X=0 (d=6 mm)
  sketch main_s on base.top { c = circle(d: 6) }
  main_pin = extrude(main_s, 8)
  // Unrelated off-axis locating bore at X=14 (d=4 mm, exact 0.00 mm match to child boss)
  sketch off_s on base.top { h = move(circle(d: 4), by: [14, 0]) }
  off_hole = cut(off_s)
  frame hub = place(base.top, at: [0, 0])
}
"#,
    );
    d.write(
        "rev_arm.part",
        r#"partdown 2
part "Rev Arm" {
  sketch s on xy { p = move(rect(36, 12), by: [8, 0]) - circle(d: 6.4) }
  arm = extrude(s, 6)
  // Exact 4 mm downward boss at X=14 matching off_hole when angle=0
  sketch peg_s on arm.bottom { c = move(circle(d: 4), by: [14, 0]) }
  peg = extrude(peg_s, 3)
  frame hub = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    let rev_asm = d.write(
        "rev_off_axis.asm",
        r#"partdown 2
assembly "Rev Off Axis" {
  use b = part("rev_base.part")
  use a = part("rev_arm.part")
  joint pivot = revolute(b.hub, a.hub, same_way: true,
    offset_a: place(origin: [0, 0, 0.5], z: [0, 0, 1], x: [1, 0, 0]),
    at: 0 deg)
}
"#,
    );
    let rev_built =
        compile_assembly(&fs::read_to_string(&rev_asm).unwrap(), &rev_asm).expect("rev compile");
    let rev_audit = rev_built.audit(&AuditOptions::default());
    assert!(
        !rev_audit
            .warnings
            .iter()
            .any(|w| w.code == "zero_clearance_fit"),
        "off-axis coaxial feature on revolute joint should not trigger zero_clearance_fit: {:?}",
        rev_audit.warnings
    );

    // Polish #4: Mirrored nested gear stage preserves right-handed pseudovector axis reflection
    // and passes coupled gear-mesh audit with zero `gear_tooth_clash` warnings.
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"));
    fs::copy(
        repo_root.join("examples/gear_carrier.part"),
        d.join("gear_carrier.part"),
    )
    .unwrap();
    fs::copy(
        repo_root.join("examples/spur_gear.part"),
        d.join("spur_gear.part"),
    )
    .unwrap();
    fs::copy(
        repo_root.join("examples/gear_stage.asm"),
        d.join("gear_stage.asm"),
    )
    .unwrap();
    let mirror_asm = d.write(
        "mirrored_gears.asm",
        r#"partdown 2
assembly "Mirrored Gears" {
  use stage = assembly("gear_stage.asm", mirror: yz)
}
"#,
    );
    let m_built = compile_assembly_pose(
        &fs::read_to_string(&mirror_asm).unwrap(),
        &mirror_asm,
        &BTreeMap::new(),
        &AssemblyOptions::default(),
    )
    .expect("mirrored gear stage");
    let m_audit = m_built.audit(&AuditOptions {
        max_solids: None,
        ..AuditOptions::default()
    });
    assert!(
        m_audit.warnings.is_empty(),
        "mirrored nested gear stage should pass mechanical audit cleanly, got: {:?}",
        m_audit.warnings
    );

    // MCP end-to-end: verify all 8 tools + build_verify_render combining pose, check_poses,
    // explode, and density-weighted assembly mass/CoM.
    let actuator = repo_root.join("examples/actuator.asm");
    let mut mcp = partup_bin()
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn mcp");
    let mut stdin = mcp.stdin.take().unwrap();
    let mut stdout = BufReader::new(mcp.stdout.take().unwrap());

    let mut rpc = |req: Value| -> Value {
        let line = serde_json::to_string(&req).unwrap();
        writeln!(stdin, "{line}").unwrap();
        stdin.flush().unwrap();
        let mut resp = String::new();
        stdout.read_line(&mut resp).unwrap();
        serde_json::from_str(resp.trim()).expect("mcp json")
    };

    let init = rpc(serde_json::json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": {
            "protocolVersion": "2024-11-05",
            "capabilities": {},
            "clientInfo": { "name": "epic318-test", "version": "1.0" }
        }
    }));
    assert!(
        init["result"]["instructions"]
            .as_str()
            .unwrap()
            .contains("scaffold_stubs")
    );

    let list = rpc(serde_json::json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/list",
        "params": {}
    }));
    let tool_names: Vec<&str> = list["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .map(|t| t["name"].as_str().unwrap())
        .collect();
    assert_eq!(tool_names.len(), 8, "expected 8 MCP tools: {tool_names:?}");
    for expected in [
        "build_verify_render",
        "inspect",
        "diff",
        "docs",
        "crop_image",
        "assembly_contract",
        "assembly_integrate",
        "scaffold_stubs",
    ] {
        assert!(
            tool_names.contains(&expected),
            "missing MCP tool {expected}"
        );
    }

    let bvr = rpc(serde_json::json!({
        "jsonrpc": "2.0",
        "id": 3,
        "method": "tools/call",
        "params": {
            "name": "build_verify_render",
            "arguments": {
                "path": actuator.to_str().unwrap(),
                "pose": "extended",
                "check_poses": true,
                "audit": true,
                "explode": 1.2,
                "renders": [{ "view": "iso", "inline_base64": true }]
            }
        }
    }));
    let content = bvr["result"]["content"].as_array().unwrap();
    let payload: Value =
        serde_json::from_str(content[0]["text"].as_str().unwrap()).expect("bvr json");
    assert_eq!(payload["ok"], true, "{payload}");
    assert_eq!(payload["pose"], "extended");
    assert!(payload["mass_g"].as_f64().unwrap_or(0.0) > 0.0, "{payload}");
    assert!(
        payload["center_of_mass_mm"].as_array().is_some(),
        "{payload}"
    );
    assert_eq!(payload["audit"]["passed"], true, "{payload}");
    assert!(
        content.iter().any(|c| c["type"] == "image"),
        "expected inline base64 PNG image content block"
    );

    drop(stdin);
    let _ = mcp.wait();
}
