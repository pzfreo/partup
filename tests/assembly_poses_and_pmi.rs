mod common;

use partup::{
    AssemblyOptions, COMPONENT_PMI_EXPORT_WARNING, compile_assembly, compile_assembly_pose,
    compile_assembly_pose_report, compile_assembly_report, inspect_assembly_contract,
};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};

static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
}

fn temp_dir(tag: &str) -> PathBuf {
    let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "partup_poses_pmi_{tag}_{}_{}",
        std::process::id(),
        seq
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn close(a: f64, b: f64, eps: f64) {
    assert!((a - b).abs() <= eps, "expected {a} ~= {b} (eps {eps})");
}

fn run_partup(args: &[&str]) -> std::process::Output {
    Command::new(partup_bin())
        .args(args)
        .output()
        .expect("run partup")
}

fn run_mcp_jsonl(requests: &[Value]) -> Vec<Value> {
    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");
    {
        let stdin = child.stdin.as_mut().expect("stdin");
        for req in requests {
            writeln!(stdin, "{req}").expect("write mcp request");
        }
    }
    let out = child.wait_with_output().expect("wait partup mcp");
    assert!(
        out.status.success(),
        "partup mcp failed: stderr={}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).expect("valid mcp json"))
        .collect()
}

fn run_session_jsonl(requests: &[Value]) -> Vec<Value> {
    let mut child = Command::new(partup_bin())
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup session");
    {
        let stdin = child.stdin.as_mut().expect("stdin");
        for req in requests {
            let mut map = req.as_object().expect("req object").clone();
            let op = map.remove("op").expect("op");
            let wrapped = json!({ "op": op, "params": Value::Object(map) });
            writeln!(stdin, "{wrapped}").expect("write session request");
        }
    }
    let out = child.wait_with_output().expect("wait partup session");
    assert!(
        out.status.success(),
        "partup session failed: stderr={}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let env: Value = serde_json::from_str(l).expect("valid session json");
            env.get("result").cloned().unwrap_or(env)
        })
        .collect()
}

#[test]
fn named_pose_activation_across_cli_commands_and_info() {
    let pair_path = Path::new("examples/pair.asm");
    let dir = temp_dir("pair_cli");

    // 1. `partup info --json` and `--compact` expose declared poses.
    for compact in [false, true] {
        let mut args = vec!["info", "examples/pair.asm", "--json"];
        if compact {
            args.push("--compact");
        }
        let out = run_partup(&args);
        assert!(out.status.success(), "info failed: {:?}", out.stderr);
        let v: Value = serde_json::from_slice(&out.stdout).expect("info json");
        assert_eq!(v["poses"]["folded"]["hinge"].as_f64(), Some(0.0));
        assert_eq!(v["poses"]["folded"]["hinge.z"].as_f64(), Some(3.0));
    }

    // 2. `partup inspect --contract --json` exposes declared poses.
    let contract_out = run_partup(&["inspect", "examples/pair.asm", "--contract", "--json"]);
    assert!(contract_out.status.success());
    let contract_json: Value = serde_json::from_slice(&contract_out.stdout).unwrap();
    assert_eq!(
        contract_json["poses"]["folded"]["hinge"].as_f64(),
        Some(0.0)
    );
    assert_eq!(
        contract_json["poses"]["folded"]["hinge.z"].as_f64(),
        Some(3.0)
    );

    // 3. `partup check --pose folded` (and `--pose=folded`) activates the folded pose [8, 2, 4] mm.
    for flag in ["--pose", "--pose=folded"] {
        let out = if flag == "--pose" {
            run_partup(&["check", "examples/pair.asm", "--pose", "folded", "--json"])
        } else {
            run_partup(&["check", "examples/pair.asm", flag, "--json"])
        };
        assert!(
            out.status.success(),
            "check {flag} failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let v: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(v["ok"], true);
        assert_eq!(v["pose"], "folded");
        let dims = v["dimensions_mm"].as_array().unwrap();
        close(dims[0].as_f64().unwrap(), 8.0, 1e-6);
        close(dims[1].as_f64().unwrap(), 2.0, 1e-6);
        close(dims[2].as_f64().unwrap(), 4.0, 1e-6);
    }

    // 4. `partup build --pose folded` exports STEP and STL in the folded pose.
    let step_path = dir.join("folded.step");
    let stl_path = dir.join("folded.stl");
    let build_out = run_partup(&[
        "build",
        "examples/pair.asm",
        "--pose",
        "folded",
        "-o",
        step_path.to_str().unwrap(),
        "--stl",
        stl_path.to_str().unwrap(),
        "--json",
    ]);
    assert!(
        build_out.status.success(),
        "build --pose folded failed: {}",
        String::from_utf8_lossy(&build_out.stdout)
    );
    let build_json: Value = serde_json::from_slice(&build_out.stdout).unwrap();
    assert_eq!(build_json["ok"], true);
    assert_eq!(build_json["pose"], "folded");
    assert_eq!(build_json["watertight"], true);
    let step_bytes = fs::read(&step_path).unwrap();
    let loaded = partup::load_step(&step_bytes, "folded").unwrap();
    let m = loaded.measurements();
    close(m.dimensions[0], 8.0, 1e-5);
    close(m.dimensions[1], 2.0, 1e-5);
    close(m.dimensions[2], 4.0, 1e-5);
    close(m.volume, 16.0, 1e-5);
    assert!(fs::metadata(&stl_path).unwrap().len() > 84);

    // 5. `partup render --pose folded` produces a different PNG from the default pose.
    let png_default = dir.join("default.png");
    let png_folded = dir.join("folded.png");
    assert!(
        run_partup(&[
            "render",
            "examples/pair.asm",
            "-o",
            png_default.to_str().unwrap()
        ])
        .status
        .success()
    );
    assert!(
        run_partup(&[
            "render",
            "examples/pair.asm",
            "--pose",
            "folded",
            "-o",
            png_folded.to_str().unwrap()
        ])
        .status
        .success()
    );
    let b_def = fs::read(&png_default).unwrap();
    let b_fold = fs::read(&png_folded).unwrap();
    assert!(b_def.starts_with(b"\x89PNG"));
    assert!(b_fold.starts_with(b"\x89PNG"));
    assert_ne!(
        b_def, b_fold,
        "folded render must differ from default render"
    );

    // 6. `partup inspect --pose folded --planes --json` sees Z=4 top face.
    let insp_out = run_partup(&[
        "inspect",
        "examples/pair.asm",
        "--pose",
        "folded",
        "--planes",
        "--json",
    ]);
    assert!(insp_out.status.success());
    let insp_json: Value = serde_json::from_slice(&insp_out.stdout).unwrap();
    assert_eq!(insp_json["pose"], "folded");
    assert!(
        insp_json["planes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|p| (p["offset_mm"].as_f64().unwrap() - 4.0).abs() < 1e-5)
    );

    // 7. `partup check --pose all` succeeds on valid pair.asm.
    let all_out = run_partup(&["check", "examples/pair.asm", "--pose", "all", "--json"]);
    assert!(all_out.status.success());
    let all_json: Value = serde_json::from_slice(&all_out.stdout).unwrap();
    assert_eq!(all_json["ok"], true);
    assert_eq!(all_json["pose"], "all");

    // 8. Error handling: `--pose` rejected on `.part`, `.step`, unknown pose, and `--pose all` on build.
    let bad_part = run_partup(&["check", "examples/link.part", "--pose", "folded", "--json"]);
    assert!(!bad_part.status.success());
    let bad_part_json: Value = serde_json::from_slice(&bad_part.stdout).unwrap();
    assert_eq!(bad_part_json["errors"][0]["code"], "E_USAGE");

    let bad_step = run_partup(&[
        "inspect",
        step_path.to_str().unwrap(),
        "--pose",
        "folded",
        "--json",
    ]);
    assert!(!bad_step.status.success());
    let bad_step_json: Value = serde_json::from_slice(&bad_step.stdout).unwrap();
    assert_eq!(bad_step_json["errors"][0]["code"], "E_USAGE");

    let bad_all_build = run_partup(&["build", "examples/pair.asm", "--pose", "all", "--json"]);
    assert!(!bad_all_build.status.success());
    let bad_all_json: Value = serde_json::from_slice(&bad_all_build.stdout).unwrap();
    assert_eq!(bad_all_json["errors"][0]["code"], "E_USAGE");

    let bad_name = run_partup(&["check", "examples/pair.asm", "--pose", "missing", "--json"]);
    assert!(!bad_name.status.success());
    let bad_name_json: Value = serde_json::from_slice(&bad_name.stdout).unwrap();
    let msg = bad_name_json["errors"][0]["message"].as_str().unwrap();
    assert!(msg.contains("unknown pose 'missing'"), "{msg}");
    assert!(msg.contains("folded"), "{msg}");

    // 9. Dynamic completion helper & shell completion scripts expose `--pose`.
    let comp_poses = run_partup(&[
        "__complete-poses",
        pair_path.to_str().unwrap(),
        "--include-all",
    ]);
    assert!(comp_poses.status.success());
    let comp_text = String::from_utf8_lossy(&comp_poses.stdout);
    assert!(comp_text.contains("all\t"));
    assert!(comp_text.contains("folded\t"));
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let out = run_partup(&["completions", shell]);
        assert!(out.status.success());
        let script = String::from_utf8_lossy(&out.stdout);
        let expected_flag = if shell == "fish" { "-l pose" } else { "--pose" };
        assert!(
            script.contains(expected_flag),
            "{shell} missing {expected_flag}"
        );
        assert!(
            script.contains("__complete-poses"),
            "{shell} missing __complete-poses"
        );
    }

    // 10. `--watch` supports `--pose` (verify first NDJSON cycle reports folded dimensions).
    {
        use std::io::{BufRead, BufReader};
        let mut child = Command::new(partup_bin())
            .args([
                "check",
                "examples/pair.asm",
                "--pose",
                "folded",
                "--watch",
                "--json",
            ])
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
        assert_eq!(v["ok"], true);
        assert_eq!(v["pose"], "folded");
        assert_eq!(v["event"], "rebuild");
    }

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn follower_and_pitch_recomputation_and_inconsistency_rejection() {
    let dir = temp_dir("followers");
    fs::write(dir.join("link.part"), include_str!("../examples/link.part")).unwrap();

    let asm_src = r#"partdown 2
assembly "Coupled Chain" {
  use base = part("link.part")
  use mid = part("link.part")
  use tip = part("link.part")
  use nut = part("link.part")

  joint driver = revolute(world, base.pivot, same_way: true, limit: 0..180 deg, at: 0 deg)
  joint geared = revolute(base.tip, mid.pivot, same_way: true, follows: driver, ratio: 0.5, limit: 0..90 deg)
  joint slider = prismatic(mid.tip, tip.pivot, same_way: true, follows: geared, per_turn: 36, limit: 0..10)
  joint screw = cylindrical(world, nut.pivot, same_way: true, pitch: 4, limit: 0..360 deg, limit_z: 0..5, at: 0 deg)

  pose half = [driver: 120 deg, screw: 180 deg]
  pose explicit_ok = [driver: 120 deg, geared: 60 deg, slider: 6]
}
"#;
    let asm_path = dir.join("coupled.asm");
    fs::write(&asm_path, asm_src).unwrap();

    // Default pose: driver = 0, geared = 0, slider = 0, screw = 0 (z = 0).
    let def = compile_assembly(asm_src, &asm_path).unwrap();
    close(def.frames["tip.pivot"].origin[2], 0.0, 1e-6);
    close(def.frames["nut.pivot"].origin[2], 0.0, 1e-6);

    // Activate `pose half`:
    // driver = 120 deg -> geared = 60 deg -> slider = 60/360 * 36 = 6.0 mm along Z!
    // screw = 180 deg -> pitch 4 mm -> travel = 180 * 4 / 360 = 2.0 mm along Z!
    let half = compile_assembly_pose(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("half".into()),
            ..Default::default()
        },
    )
    .unwrap();
    close(half.frames["tip.pivot"].origin[2], 6.0, 1e-6);
    close(half.frames["nut.pivot"].origin[2], 2.0, 1e-6);
    // base.tip is at 4*(cos 120, sin 120, 0) = (-2, 2*sqrt(3), 0);
    // mid turns another +60 deg -> total 180 deg -> mid.tip is at (-2 - 4, 2*sqrt(3), 0) = (-6, 2*sqrt(3), 0).
    close(half.frames["tip.pivot"].origin[0], -6.0, 1e-6);
    close(
        half.frames["tip.pivot"].origin[1],
        2.0 * 3.0_f64.sqrt(),
        1e-6,
    );

    // Explicit consistent follower pose matches `half` for `tip.pivot`.
    let exp_ok = compile_assembly_pose(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("explicit_ok".into()),
            ..Default::default()
        },
    )
    .unwrap();
    close(exp_ok.frames["tip.pivot"].origin[2], 6.0, 1e-6);

    // Explicit INCONSISTENT follower coordinate in a pose is rejected.
    let bad_follower = asm_src.replace(
        "pose explicit_ok = [driver: 120 deg, geared: 60 deg, slider: 6]",
        "pose bad_follow = [driver: 120 deg, geared: 75 deg]",
    );
    let err = compile_assembly(&bad_follower, &asm_path).err().unwrap();
    assert!(
        err.to_string()
            .contains("inconsistent follower position in pose 'bad_follow'"),
        "unexpected error: {err}"
    );

    // Driven follower exceeding its declared limit under a pose is rejected.
    let over_follower = asm_src
        .replace(
            "pose explicit_ok = [driver: 120 deg, geared: 60 deg, slider: 6]",
            "",
        )
        .replace("limit: 0..90 deg", "limit: 0..45 deg");
    let err = compile_assembly(&over_follower, &asm_path).err().unwrap();
    assert!(
        err.to_string().contains("outside limits in pose 'half'"),
        "unexpected error: {err}"
    );

    // Driven helical pitch exceeding `limit_z` under a pose is rejected.
    let over_pitch = asm_src.replace("limit_z: 0..5", "limit_z: 0..1.5");
    let err = compile_assembly(&over_pitch, &asm_path).err().unwrap();
    assert!(
        err.to_string().contains("outside limits in pose 'half'"),
        "unexpected error: {err}"
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn mid_stroke_collision_caught_by_pose_all_p3_sweep_and_mcp() {
    let dir = temp_dir("mid_stroke");

    // Base frame with pivot at origin and an obstacle post at [3..5, 3..5, 0..2].
    let base_part = r#"partdown 3
part "Base" {
  sketch s on xy { r = rect(2 mm, 2 mm, center: [0 mm, -3 mm]) }
  foot = extrude(s, 2 mm)
  frame pivot = place(origin: [0 mm, 0 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame post_mount = place(origin: [4 mm, 4 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let post_part = r#"partdown 3
part "Post" {
  sketch s on xy { r = rect(2 mm, 2 mm) }
  body = extrude(s, 2 mm)
  frame mount = place(origin: [0 mm, 0 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let arm_part = r#"partdown 3
part "Arm" {
  sketch s on xy { r = rect(8 mm, 1.5 mm, center: [4 mm, 0 mm]) }
  body = extrude(s, 2 mm)
  frame pivot = place(origin: [0 mm, 0 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    fs::write(dir.join("base.part"), base_part).unwrap();
    fs::write(dir.join("post.part"), post_part).unwrap();
    fs::write(dir.join("arm.part"), arm_part).unwrap();

    // At 0 deg and 90 deg the arm clears the post at (4,4). At 45 deg it hits (4,4)!
    let asm_with_poses = r#"partdown 3
assembly "Swinging Arm" {
  use base = part("base.part")
  use post = part("post.part")
  use arm = part("arm.part")

  joint mount_post = fixed(base.post_mount, post.mount, same_way: true)
  joint hinge = revolute(base.pivot, arm.pivot, same_way: true, limit: 0..90 deg, at: 0 deg)

  pose open = [hinge: 90 deg]
  pose mid = [hinge: 45 deg]

  check no_collisions()
}
"#;
    let asm_poses_path = dir.join("swing_poses.asm");
    fs::write(&asm_poses_path, asm_with_poses).unwrap();

    // Default pose (0 deg) and `open` pose (90 deg) pass!
    let def_out = run_partup(&["check", asm_poses_path.to_str().unwrap(), "--json"]);
    assert!(def_out.status.success());
    let open_out = run_partup(&[
        "check",
        asm_poses_path.to_str().unwrap(),
        "--pose",
        "open",
        "--json",
    ]);
    assert!(open_out.status.success());

    // `--pose all` catches the collision in `pose mid`!
    let all_out = run_partup(&[
        "check",
        asm_poses_path.to_str().unwrap(),
        "--pose",
        "all",
        "--json",
    ]);
    assert!(!all_out.status.success(), "--pose all must fail on mid");
    let all_json: Value = serde_json::from_slice(&all_out.stdout).unwrap();
    assert_eq!(all_json["ok"], false);
    let checks = all_json["checks"].as_array().unwrap();
    let mid_fail = checks
        .iter()
        .find(|c| !c["passed"].as_bool().unwrap_or(true))
        .expect("failing check");
    assert!(
        mid_fail["detail"].as_str().unwrap().contains("pose 'mid'"),
        "expected pose 'mid' in detail: {}",
        mid_fail["detail"]
    );
    assert!(
        mid_fail["detail"]
            .as_str()
            .unwrap()
            .contains("arm and post share material"),
        "{}",
        mid_fail["detail"]
    );
    let loc = mid_fail["location_mm"].as_array().expect("location_mm");
    close(loc[0].as_f64().unwrap(), 4.0, 1.0);
    close(loc[1].as_f64().unwrap(), 4.0, 1.0);

    // Partdown 3 `check no_collisions(sweep: [hinge])` catches the collision WITHOUT declaring `pose mid`!
    let asm_sweep = r#"partdown 3
assembly "Swept Arm" {
  use base = part("base.part")
  use post = part("post.part")
  use arm = part("arm.part")

  joint mount_post = fixed(base.post_mount, post.mount, same_way: true)
  joint hinge = revolute(base.pivot, arm.pivot, same_way: true, limit: 0..90 deg, at: 0 deg)

  check no_collisions(sweep: [hinge])
}
"#;
    let asm_sweep_path = dir.join("swing_sweep.asm");
    fs::write(&asm_sweep_path, asm_sweep).unwrap();
    let sweep_err = compile_assembly(asm_sweep, &asm_sweep_path).err().unwrap();
    let msg = sweep_err.to_string();
    assert!(
        msg.contains("no_collisions(sweep) failed at hinge =")
            && msg.contains("arm and post share material"),
        "unexpected sweep failure: {msg}"
    );

    // Explicit safe subrange `sweep: [hinge: 0..20 deg]` passes!
    let asm_safe_subrange = asm_sweep.replace(
        "check no_collisions(sweep: [hinge])",
        "check no_collisions(sweep: [hinge: 0..20 deg])",
    );
    let safe_asm = compile_assembly(&asm_safe_subrange, &asm_sweep_path).unwrap();
    assert!(safe_asm.checks.iter().all(|c| c.passed));

    // Explicit out-of-limit range `sweep: [hinge: 0..120 deg]` is rejected!
    let asm_oob = asm_sweep.replace(
        "check no_collisions(sweep: [hinge])",
        "check no_collisions(sweep: [hinge: 0..120 deg])",
    );
    let oob_err = compile_assembly(&asm_oob, &asm_sweep_path).err().unwrap();
    assert!(
        oob_err.to_string().contains("outside joint limits"),
        "unexpected error: {oob_err}"
    );

    // MCP `tools/list` exposes `pose`, `check_poses`, and `sweep_steps`, and both
    // `build_verify_render` and `assembly_integrate` catch the mid-stroke collision!
    let asm_no_mid = r#"partdown 3
assembly "Swinging Arm" {
  use base = part("base.part")
  use post = part("post.part")
  use arm = part("arm.part")

  joint mount_post = fixed(base.post_mount, post.mount, same_way: true)
  joint hinge = revolute(base.pivot, arm.pivot, same_way: true, limit: 0..90 deg, at: 0 deg)

  pose open = [hinge: 90 deg]

  check no_collisions()
}
"#;
    let asm_no_mid_path = dir.join("swing_no_mid.asm");
    fs::write(&asm_no_mid_path, asm_no_mid).unwrap();

    let mcp_replies = run_mcp_jsonl(&[
        json!({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05"}}),
        json!({"jsonrpc":"2.0","id":2,"method":"tools/list","params":{}}),
        // build_verify_render with check_poses: true on swing_poses.asm -> fails on mid
        json!({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"build_verify_render","arguments":{
            "path": asm_poses_path.to_str().unwrap(),
            "check_poses": true,
            "audit": false,
            "compact": false
        }}}),
        // build_verify_render with sweep_steps: 9 on swing_no_mid.asm -> catches collision at mid-stroke
        json!({"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"build_verify_render","arguments":{
            "path": asm_no_mid_path.to_str().unwrap(),
            "sweep_steps": 9,
            "audit": false,
            "compact": false
        }}}),
        // assembly_integrate with pose: "open" -> passes!
        json!({"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"assembly_integrate","arguments":{
            "path": asm_no_mid_path.to_str().unwrap(),
            "pose": "open",
            "compact": false
        }}}),
        // assembly_integrate with sweep_steps: 9 -> fails (passed: false) and reports collision!
        json!({"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"assembly_integrate","arguments":{
            "path": asm_no_mid_path.to_str().unwrap(),
            "sweep_steps": 9,
            "compact": false
        }}}),
        // Out-of-bounds sweep_steps -> E_USAGE
        json!({"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"build_verify_render","arguments":{
            "path": asm_no_mid_path.to_str().unwrap(),
            "sweep_steps": 200
        }}}),
    ]);

    // Check tools/list schemas
    let tools = mcp_replies[1]["result"]["tools"].as_array().unwrap();
    for tool_name in ["build_verify_render", "assembly_integrate"] {
        let t = tools.iter().find(|t| t["name"] == tool_name).unwrap();
        let props = t["inputSchema"]["properties"].as_object().unwrap();
        assert!(props.contains_key("pose"), "{tool_name} missing pose");
        assert!(
            props.contains_key("check_poses"),
            "{tool_name} missing check_poses"
        );
        assert!(
            props.contains_key("sweep_steps"),
            "{tool_name} missing sweep_steps"
        );
    }

    // id 3: build_verify_render check_poses fails on `mid`
    let bvr_poses: Value = serde_json::from_str(
        mcp_replies[2]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(bvr_poses["ok"], false);
    assert!(!bvr_poses["collisions"].as_array().unwrap().is_empty());

    // id 4: build_verify_render sweep_steps catches mid-stroke collision
    let bvr_sweep: Value = serde_json::from_str(
        mcp_replies[3]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(bvr_sweep["ok"], false);
    assert!(
        bvr_sweep["checks"]
            .as_array()
            .unwrap()
            .iter()
            .any(|c| c["kind"] == "kinematic_sweep" && c["passed"] == false)
    );
    assert!(!bvr_sweep["collisions"].as_array().unwrap().is_empty());

    // id 5: assembly_integrate pose: "open" passes
    let int_open: Value = serde_json::from_str(
        mcp_replies[4]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(int_open["ok"], true);
    assert_eq!(int_open["passed"], true);
    assert_eq!(int_open["pose"], "open");
    let good_id = int_open["last_good_id"].as_str().unwrap().to_owned();

    // id 6: assembly_integrate sweep_steps: 9 fails, does not advance last_good_id
    let int_sweep: Value = serde_json::from_str(
        mcp_replies[5]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(int_sweep["ok"], true);
    assert_eq!(int_sweep["passed"], false);
    assert_eq!(int_sweep["last_good_id"], good_id);
    assert!(!int_sweep["collisions"].as_array().unwrap().is_empty());

    // id 7: sweep_steps = 200 rejected with E_USAGE
    let bad_steps: Value = serde_json::from_str(
        mcp_replies[6]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(bad_steps["ok"], false);
    assert_eq!(bad_steps["errors"][0]["code"], "E_USAGE");

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn component_pmi_allowed_in_assembly_with_nonfatal_export_warning() {
    let dir = temp_dir("component_pmi");

    // Bearing plate with datum + ISO H7 fit + position tolerance, plus a mounting frame.
    let bearing_src = r#"partdown 2
part "Bearing plate" {
  param dia: length = 12 in 8..20 "Bore"
  sketch plan on xy { outline = rect(60, 40) }
  plate = extrude(plan, 10)
  bearing = hole(plate.top, at: [5, -3], d: dia)
  datum A = face(plate.bottom)
  tolerance seat = size(bearing.wall, fit: "H7")
  tolerance location = position(bearing.wall, within: 0.05, from: [A])
  frame bore_top = axis(bearing, at: plate.top)
}
"#;
    let spacer_src = r#"partdown 2
part "Spacer" {
  sketch s on xy { c = circle(d: 20) }
  body = extrude(s, 4)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let sub_asm = r#"partdown 2
assembly "Bearing Sub" {
  use housing = part("bearing.part")
  use spacer = part("spacer.part")
  joint stack = fixed(housing.bore_top, spacer.base, same_way: true)
  check no_collisions()
}
"#;
    let top_asm = r#"partdown 2
assembly "Top With PMI" {
  use sub = assembly("sub.asm")
}
"#;
    fs::write(dir.join("bearing.part"), bearing_src).unwrap();
    fs::write(dir.join("spacer.part"), spacer_src).unwrap();
    let sub_path = dir.join("sub.asm");
    let top_path = dir.join("top.asm");
    fs::write(&sub_path, sub_asm).unwrap();
    fs::write(&top_path, top_asm).unwrap();

    // Direct and nested assemblies both compile cleanly and retain `has_component_pmi == true`.
    let sub = compile_assembly(sub_asm, &sub_path).unwrap();
    assert!(sub.has_component_pmi);
    assert_eq!(sub.measurements.solids, 2);

    let top = compile_assembly(top_asm, &top_path).unwrap();
    assert!(top.has_component_pmi);

    // `partup info --json` reports `has_pmi: true`.
    let info_out = run_partup(&["info", sub_path.to_str().unwrap(), "--json"]);
    assert!(info_out.status.success());
    let info_json: Value = serde_json::from_slice(&info_out.stdout).unwrap();
    assert_eq!(info_json["has_pmi"], true);

    // `partup build` exports valid STEP + watertight STL and emits non-fatal component PMI warning.
    let out_step = dir.join("sub.step");
    let out_stl = dir.join("sub.stl");
    let build_out = run_partup(&[
        "build",
        sub_path.to_str().unwrap(),
        "-o",
        out_step.to_str().unwrap(),
        "--stl",
        out_stl.to_str().unwrap(),
        "--json",
    ]);
    assert!(
        build_out.status.success(),
        "build failed: {}",
        String::from_utf8_lossy(&build_out.stdout)
    );
    let build_json: Value = serde_json::from_slice(&build_out.stdout).unwrap();
    assert_eq!(build_json["ok"], true);
    assert_eq!(build_json["watertight"], true);
    let warns = build_json["warnings"].as_array().unwrap();
    assert!(
        warns
            .iter()
            .any(|w| w.as_str() == Some(COMPONENT_PMI_EXPORT_WARNING)),
        "expected component PMI warning, got: {warns:?}"
    );
    assert!(out_step.exists() && out_stl.exists());

    // Session `build_verify_render` and `assembly_integrate` also allow component PMI and emit warning on export.
    let sess_step_1 = dir.join("sess1.step");
    let sess_step_2 = dir.join("sess2.step");
    let replies = run_session_jsonl(&[
        json!({
            "op": "build_verify_render",
            "path": sub_path.to_str().unwrap(),
            "output_step": sess_step_1.to_str().unwrap(),
            "audit": false,
            "compact": false
        }),
        json!({
            "op": "assembly_integrate",
            "path": sub_path.to_str().unwrap(),
            "output_step": sess_step_2.to_str().unwrap(),
            "compact": false
        }),
    ]);
    for (idx, rep) in replies.iter().enumerate() {
        assert_eq!(rep["ok"], true, "session reply {idx} failed: {rep}");
        let ws = rep["warnings"].as_array().unwrap();
        assert!(
            ws.iter()
                .any(|w| w.as_str() == Some(COMPONENT_PMI_EXPORT_WARNING)),
            "session reply {idx} missing PMI warning: {ws:?}"
        );
    }

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn multi_pair_3d_collision_and_nested_leaf_diagnostics() {
    let dir = temp_dir("collisions_nested");

    // 4×4×2 mm block centered in X,Y on [0..4] × [-2..2] × [0..2].
    let block_src = r#"partdown 2
part "Block" {
  sketch s on xy { r = rect(4, 4, center: [2, 0]) }
  body = extrude(s, 2)
  frame anchor = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    fs::write(dir.join("block.part"), block_src).unwrap();

    // 1. Multi-pair collision:
    //    - (a, b): a=[0..4, -2..2, 0..2], b=[2..6, -2..2, 0..2] -> overlap [2..4, -2..2, 0..2], mid=[3, 0, 1]
    //    - (c, d): c=[0..4, 18..22, 0..2], d=[2..6, 18..22, 0..2] -> overlap [2..4, 18..22, 0..2], mid=[3, 20, 1]
    let multi_asm = r#"partdown 2
assembly "Two Colliding Pairs" {
  use a = part("block.part")
  use b = part("block.part")
  use c = part("block.part")
  use d = part("block.part")

  frame fa = place(origin: [0, 0, 0], z: [0, 0, 1])
  frame fb = place(origin: [2, 0, 0], z: [0, 0, 1])
  frame fc = place(origin: [0, 20, 0], z: [0, 0, 1])
  frame fd = place(origin: [2, 20, 0], z: [0, 0, 1])

  joint ja = fixed(fa, a.anchor, same_way: true)
  joint jb = fixed(fb, b.anchor, same_way: true)
  joint jc = fixed(fc, c.anchor, same_way: true)
  joint jd = fixed(fd, d.anchor, same_way: true)

  check no_collisions()
}
"#;
    let multi_path = dir.join("multi.asm");
    fs::write(&multi_path, multi_asm).unwrap();

    let report = compile_assembly_report(multi_asm, &multi_path, &BTreeMap::new()).unwrap();
    assert_eq!(
        report.collisions.len(),
        2,
        "must collect ALL colliding pairs: {:?}",
        report.collisions
    );
    assert_eq!(report.collisions[0].a, "a");
    assert_eq!(report.collisions[0].b, "b");
    close(report.collisions[0].location_mm[0], 3.0, 1e-6);
    close(report.collisions[0].location_mm[1], 0.0, 1e-6);
    close(report.collisions[0].location_mm[2], 1.0, 1e-6);
    assert_eq!(report.collisions[1].a, "c");
    assert_eq!(report.collisions[1].b, "d");
    close(report.collisions[1].location_mm[0], 3.0, 1e-6);
    close(report.collisions[1].location_mm[1], 20.0, 1e-6);
    close(report.collisions[1].location_mm[2], 1.0, 1e-6);

    let chk = &report.checks[0];
    assert!(!chk.passed);
    assert!(chk.detail.contains("(2 pairs)"), "{}", chk.detail);
    assert!(
        chk.detail.contains("a and b share material"),
        "{}",
        chk.detail
    );
    assert!(
        chk.detail.contains("c and d share material"),
        "{}",
        chk.detail
    );
    assert_eq!(chk.location_mm, Some(report.collisions[0].location_mm));

    // CLI `partup check --json` also emits structured `collisions` array.
    let cli_out = run_partup(&["check", multi_path.to_str().unwrap(), "--json"]);
    assert!(!cli_out.status.success());
    let cli_json: Value = serde_json::from_slice(&cli_out.stdout).unwrap();
    assert_eq!(cli_json["collisions"].as_array().unwrap().len(), 2);

    // 2. Nested `.asm` leaf-path collision & clearance on both `sub` and `sub.base`.
    let sub_asm = r#"partdown 2
assembly "Sub" {
  use base = part("block.part")
  use arm = part("block.part")

  frame f_base = place(origin: [0, 0, 0], z: [0, 0, 1])
  frame f_arm = place(origin: [0, 10, 0], z: [0, 0, 1])

  joint j1 = fixed(f_base, base.anchor, same_way: true)
  joint j2 = fixed(f_arm, arm.anchor, same_way: true)
  check no_collisions()
}
"#;
    fs::write(dir.join("sub.asm"), sub_asm).unwrap();

    // `frame` at [2, 10, 0] overlaps ONLY `sub.arm` (at [0..4, 8..12, 0..2]) with overlap [2..4, 8..12, 0..2],
    // midpoint [3, 10, 1], and stays 6 mm clear of `sub.base` (at [0..4, -2..2, 0..2]).
    let nested_collide = r#"partdown 2
assembly "Top Nested Collision" {
  use sub = assembly("sub.asm")
  use frame = part("block.part")

  frame f_frame = place(origin: [2, 10, 0], z: [0, 0, 1])
  joint j_sub = fixed(world, sub.base.anchor, same_way: true)
  joint j_frame = fixed(f_frame, frame.anchor, same_way: true)

  check no_collisions()
  check clearance(sub.base, frame) >= 5
}
"#;
    let nested_path = dir.join("nested_collide.asm");
    fs::write(&nested_path, nested_collide).unwrap();

    let nrep = compile_assembly_report(nested_collide, &nested_path, &BTreeMap::new()).unwrap();
    assert_eq!(nrep.collisions.len(), 1);
    let pair = &nrep.collisions[0];
    assert_eq!(pair.a, "frame");
    assert_eq!(pair.b, "sub.arm");
    close(pair.location_mm[0], 3.0, 1e-6);
    close(pair.location_mm[1], 10.0, 1e-6);
    close(pair.location_mm[2], 1.0, 1e-6);
    assert!(
        nrep.checks[0]
            .detail
            .contains("frame and sub.arm share material near [3.000, 10.000, 1.000] mm"),
        "{}",
        nrep.checks[0].detail
    );
    // Qualified leaf clearance(sub.base, frame) >= 5 passes!
    assert!(nrep.checks[1].passed, "{}", nrep.checks[1].detail);

    // Non-colliding placement: `clearance(sub, frame) >= 3` works naming `sub` directly too!
    let nested_clear = r#"partdown 2
assembly "Top Nested Clear" {
  use sub = assembly("sub.asm")
  use frame = part("block.part")

  frame f_frame = place(origin: [10, 10, 0], z: [0, 0, 1])
  joint j_sub = fixed(world, sub.base.anchor, same_way: true)
  joint j_frame = fixed(f_frame, frame.anchor, same_way: true)

  check no_collisions()
  check clearance(sub, frame) >= 5
  check clearance(sub.arm, frame) >= 5
}
"#;
    let clear_path = dir.join("nested_clear.asm");
    fs::write(&clear_path, nested_clear).unwrap();
    let clear_asm = compile_assembly(nested_clear, &clear_path).unwrap();
    assert!(clear_asm.checks.iter().all(|c| c.passed));

    // Also verify `inspect_assembly_contract` populates poses cleanly.
    let contract = inspect_assembly_contract(
        include_str!("../examples/pair.asm"),
        Path::new("examples/pair.asm"),
        &BTreeMap::new(),
        &BTreeMap::new(),
        Default::default(),
    )
    .unwrap();
    assert!(contract.poses.contains_key("folded"));

    // Verify `assembly_integrate` also reports nested leaf collision (`frame` vs `sub.arm`) with 3D location.
    let mut cache = partup::ComponentCache::new();
    let irep = partup::integrate_assembly(
        nested_collide,
        &nested_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        Default::default(),
    )
    .unwrap();
    assert!(!irep.passed);
    assert_eq!(irep.collisions.len(), 1);
    assert_eq!(irep.collisions[0].a, "frame");
    assert_eq!(irep.collisions[0].b, "sub.arm");
    close(irep.collisions[0].location_mm[0], 3.0, 1e-6);
    close(irep.collisions[0].location_mm[1], 10.0, 1e-6);
    close(irep.collisions[0].location_mm[2], 1.0, 1e-6);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn multi_axis_partdown3_sweep_and_follower_sweep_rejection() {
    let dir = temp_dir("multi_axis_sweep");
    fs::write(dir.join("link.part"), include_str!("../examples/link.part")).unwrap();

    // Two links on a cylindrical joint: at hinge = 180 deg AND hinge.z = 0 mm, arm folds right back onto base!
    // At hinge.z = 2..4 mm it stays above base for all angles.
    let asm_2d = r#"partdown 3
assembly "Cylindrical Sweep" {
  use base = part("link.part")
  use arm = part("link.part")

  joint hinge = cylindrical(base.tip, arm.pivot, same_way: true,
    limit: 0..180 deg, at: 0 deg, limit_z: 0..4 mm, at_z: 2 mm)

  check no_collisions(sweep: [hinge, hinge.z])
}
"#;
    let path = dir.join("cyl_sweep.asm");
    fs::write(&path, asm_2d).unwrap();

    // Full 2D sweep [hinge, hinge.z] catches the fold-back collision when hinge.z = 0 mm and hinge = 180 deg!
    let err = compile_assembly(asm_2d, &path).err().unwrap();
    let msg = err.to_string();
    assert!(
        msg.contains("no_collisions(sweep) failed at")
            && msg.contains("arm and base share material"),
        "expected 2D sweep collision: {msg}"
    );

    // Safe Z subrange [hinge: 0..180 deg, hinge.z: 2..4 mm] passes cleanly!
    let asm_safe = asm_2d.replace(
        "check no_collisions(sweep: [hinge, hinge.z])",
        "check no_collisions(sweep: [hinge: 0..180 deg, hinge.z: 2..4 mm])",
    );
    let ok = compile_assembly(&asm_safe, &path).unwrap();
    assert!(ok.checks.iter().all(|c| c.passed));

    // Sweeping a follower joint directly is rejected cleanly.
    let asm_follow_sweep = r#"partdown 3
assembly "Follower Sweep Reject" {
  use a = part("link.part")
  use b = part("link.part")
  use c = part("link.part")
  joint d = revolute(world, a.pivot, same_way: true, limit: 0..90 deg, at: 0 deg)
  joint f = revolute(a.tip, b.pivot, same_way: true, follows: d, ratio: 0.5, limit: 0..90 deg)
  joint g = fixed(b.tip, c.pivot, same_way: true)
  check no_collisions(sweep: [f])
}
"#;
    let ferr = compile_assembly(asm_follow_sweep, &path).err().unwrap();
    assert!(
        ferr.to_string().contains("cannot sweep follower joint"),
        "unexpected error: {ferr}"
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn clearance_nested_buried_leaf_and_ancestor_descendant_rejection() {
    let dir = temp_dir("clearance_buried_leaf");

    // 2x2x2 cube on [-1..1] x [-1..1] x [0..2].
    let small_src = r#"partdown 2
part "Small Cube" {
  sketch s on xy { r = rect(2, 2, center: [0, 0]) }
  body = extrude(s, 2)
  frame anchor = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    // 10x10x10 cube on [-5..5] x [-5..5] x [0..10].
    let big_src = r#"partdown 2
part "Host Block" {
  sketch s on xy { r = rect(10, 10, center: [0, 0]) }
  body = extrude(s, 10)
  frame anchor = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    // Subassembly with two disjoint leaves:
    // - c1 at [0, 0, 0] (completely outside host)
    // - c2 at [20, 0, 0] (completely buried inside host with zero face-face intersection)
    let sub_src = r#"partdown 2
assembly "Two Leaf Sub" {
  use c1 = part("small.part")
  use c2 = part("small.part")

  frame f1 = place(origin: [0, 0, 0], z: [0, 0, 1])
  frame f2 = place(origin: [20, 0, 0], z: [0, 0, 1])

  joint j1 = fixed(f1, c1.anchor, same_way: true)
  joint j2 = fixed(f2, c2.anchor, same_way: true)
  check no_collisions()
}
"#;
    // Host placed at [20, 0, -4] covers [15..25] x [-5..5] x [-4..6], strictly enclosing
    // sub.c2 ([19..21] x [-1..1] x [0..2]) while staying 14 mm away from sub.c1.
    let top_buried = r#"partdown 2
assembly "Buried Leaf Clearance" {
  use sub = assembly("sub.asm")
  use host = part("big.part")

  frame f_host = place(origin: [20, 0, -4], z: [0, 0, 1])
  joint j_sub = fixed(world, sub.c1.anchor, same_way: true)
  joint j_host = fixed(f_host, host.anchor, same_way: true)

  check clearance(sub, host) >= 0
}
"#;
    fs::write(dir.join("small.part"), small_src).unwrap();
    fs::write(dir.join("big.part"), big_src).unwrap();
    fs::write(dir.join("sub.asm"), sub_src).unwrap();
    let buried_path = dir.join("top_buried.asm");
    fs::write(&buried_path, top_buried).unwrap();

    // compile_assembly_report must catch the buried leaf as shared material (NOT Touching 0 >= 0!),
    // with tight leaf-level location_mm centered on sub.c2 at [20, 0, 1].
    let rep = compile_assembly_report(top_buried, &buried_path, &BTreeMap::new()).unwrap();
    assert_eq!(rep.checks.len(), 1);
    let chk = &rep.checks[0];
    assert!(
        !chk.passed,
        "buried leaf inside host must fail clearance >= 0: {}",
        chk.detail
    );
    assert!(
        chk.detail.contains("share material"),
        "expected share material detail, got: {}",
        chk.detail
    );
    let loc = chk
        .location_mm
        .expect("expected 3D overlap location for buried leaf");
    close(loc[0], 20.0, 1e-6);
    close(loc[1], 0.0, 1e-6);
    close(loc[2], 1.0, 1e-6);

    // integrate_assembly must match identically (reusing check_clearance pairwise over leaves).
    let mut cache = partup::ComponentCache::new();
    let irep = partup::integrate_assembly(
        top_buried,
        &buried_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        Default::default(),
    )
    .unwrap();
    assert!(!irep.passed);
    assert!(!irep.assembly.checks[0].passed);
    assert!(irep.assembly.checks[0].detail.contains("share material"));
    let iloc = irep.assembly.checks[0].location_mm.unwrap();
    close(iloc[0], 20.0, 1e-6);
    close(iloc[1], 0.0, 1e-6);
    close(iloc[2], 1.0, 1e-6);

    // Ancestor-descendant overlap `clearance(sub, sub.c1) >= 0` must be rejected cleanly.
    let ancestor_asm = r#"partdown 2
assembly "Ancestor Descendant Clearance" {
  use sub = assembly("sub.asm")
  use host = part("big.part")

  frame f_host = place(origin: [40, 0, 0], z: [0, 0, 1])
  joint j_sub = fixed(world, sub.c1.anchor, same_way: true)
  joint j_host = fixed(f_host, host.anchor, same_way: true)

  check clearance(sub, sub.c1) >= 0
}
"#;
    let anc_path = dir.join("ancestor.asm");
    fs::write(&anc_path, ancestor_asm).unwrap();
    let err = compile_assembly_report(ancestor_asm, &anc_path, &BTreeMap::new())
        .err()
        .expect("ancestor-descendant clearance must fail");
    assert!(
        err.to_string()
            .contains("clearance requires distinct components"),
        "unexpected error: {err}"
    );
    let ierr = partup::integrate_assembly(
        ancestor_asm,
        &anc_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        Default::default(),
    )
    .err()
    .expect("integrate_assembly ancestor-descendant clearance must fail");
    assert!(
        ierr.to_string()
            .contains("clearance requires distinct components"),
        "unexpected integrate error: {ierr}"
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn explicit_consistent_follower_in_pose_does_not_break_sweeps() {
    let dir = temp_dir("explicit_follower_sweep");
    fs::write(dir.join("link.part"), include_str!("../examples/link.part")).unwrap();

    // Stacked links separated along Z so 0..120 deg driver + 0.5x geared follower stay collision-free,
    // while `pose explicit_ok` explicitly lists the consistent follower coordinate `geared: 60 deg`.
    let asm_src = r#"partdown 3
assembly "Explicit Follower Sweep" {
  use base = part("link.part", span: 8)
  use arm = part("link.part", span: 8)
  use tip = part("link.part", span: 8)

  frame base_hub = place(origin: [8, 0, 2], z: [0, 0, 1])
  frame tip_hub = place(origin: [28, 0, 2], z: [0, 0, 1])
  joint base_fix = fixed(world, base.pivot, same_way: true)
  joint driver = revolute(base_hub, arm.pivot, same_way: true, limit: 0..120 deg, at: 0 deg)
  joint geared = revolute(tip_hub, tip.pivot, same_way: true, follows: driver, ratio: 0.5, limit: 0..60 deg)

  pose explicit_ok = [driver: 120 deg, geared: 60 deg]
  check no_collisions(sweep: [driver])
}
"#;
    let asm_path = dir.join("explicit_follower.asm");
    fs::write(&asm_path, asm_src).unwrap();

    // 1. Partdown 3 `check no_collisions(sweep: [driver])` with active pose `explicit_ok` must pass.
    let rep = compile_assembly_pose_report(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("explicit_ok".into()),
            check_all_poses: false,
            sweep_steps: Some(5),
            ..Default::default()
        },
    )
    .expect("sweep under pose with explicit consistent follower must not error");
    assert!(
        rep.checks.iter().all(|c| c.passed),
        "expected all checks to pass: {:?}",
        rep.checks
    );

    // 2. `integrate_assembly_with_options` with active pose `explicit_ok` + `sweep_steps: 5` must also pass.
    let mut cache = partup::ComponentCache::new();
    let irep = partup::integrate_assembly_with_options(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        &AssemblyOptions {
            pose: Some("explicit_ok".into()),
            check_all_poses: true,
            sweep_steps: Some(5),
            ..Default::default()
        },
    )
    .expect("integrate_assembly sweep under pose with explicit follower must not error");
    assert!(
        irep.passed,
        "expected integrate_assembly to pass: {:?}",
        irep.assembly.checks
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn pose_all_verifies_partdown3_no_collisions_sweep_on_extra_poses() {
    let dir = temp_dir("pose_all_p3_sweep");

    // Slim 30 mm arm (0.5 mm wide, Z=0..1) and tiny 0.4x0.4x1 obstacle pin.
    let slim_arm = r#"partdown 2
part "Slim Arm" {
  sketch s on xy { r = rect(30, 0.5, center: [15, 0]) }
  body = extrude(s, 1)
  frame pivot = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let tiny_pin = r#"partdown 2
part "Tiny Pin" {
  sketch s on xy { r = rect(0.4, 0.4, center: [0, 0]) }
  body = extrude(s, 1)
  frame anchor = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let latch_block = r#"partdown 2
part "Latch Block" {
  sketch s on xy { r = rect(4, 4, center: [0, 0]) }
  body = extrude(s, 2)
  frame anchor = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    fs::write(dir.join("slim_arm.part"), slim_arm).unwrap();
    fs::write(dir.join("tiny_pin.part"), tiny_pin).unwrap();
    fs::write(dir.join("latch_block.part"), latch_block).unwrap();

    // Case A: ONLY `check no_collisions(sweep: [hinge])` (no separate `check no_collisions()`).
    // 17-step grid on 0..90 deg samples 39.375 deg and 45.0 deg, missing the tiny pin at 42.1875 deg
    // (25 * cos(42.1875°) = 18.5238, 25 * sin(42.1875°) = 16.7886).
    let asm_narrow = r#"partdown 3
assembly "Narrow Pose Hit" {
  use arm = part("slim_arm.part")
  use pin = part("tiny_pin.part")

  frame pin_pos = place(origin: [18.5238, 16.7886, 0], z: [0, 0, 1])
  joint hinge = revolute(world, arm.pivot, same_way: true, limit: 0..90 deg, at: 0 deg)
  joint pin_fix = fixed(pin_pos, pin.anchor, same_way: true)

  pose narrow_hit = [hinge: 42.1875 deg]
  check no_collisions(sweep: [hinge])
}
"#;
    let narrow_path = dir.join("narrow_hit.asm");
    fs::write(&narrow_path, asm_narrow).unwrap();

    // Default compile passes (17-step coarse sweep misses 42.1875 deg).
    let default_ok = compile_assembly(asm_narrow, &narrow_path).unwrap();
    assert!(default_ok.checks.iter().all(|c| c.passed));

    // `--pose all` (`check_all_poses: true`) MUST statically check `narrow_hit` and catch the collision!
    let rep_a = compile_assembly_pose_report(
        asm_narrow,
        &narrow_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: None,
            check_all_poses: true,
            sweep_steps: None,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        rep_a
            .checks
            .iter()
            .any(|c| !c.passed && c.detail.contains("pose 'narrow_hit'")),
        "expected pose 'narrow_hit' static collision failure: {:?}",
        rep_a.checks
    );
    assert!(!rep_a.collisions.is_empty());

    // Case B: ONLY `check no_collisions(sweep: [hinge])`, plus a secondary `latch` joint
    // outside the sweep list. At default `latch = 10 mm`, latch is high above arm for all hinge angles.
    // Under `pose locked = [latch: 0 mm]`, `hinge = 0 deg` is still clear, but `hinge = 45 deg` collides!
    let asm_latch = r#"partdown 3
assembly "Latch Secondary Axis Sweep" {
  use arm = part("slim_arm.part")
  use latch = part("latch_block.part")

  frame latch_mount = place(origin: [14, 14, 0], z: [0, 0, 1])
  joint hinge = revolute(world, arm.pivot, same_way: true, limit: 0..90 deg, at: 0 deg)
  joint latch_slide = prismatic(latch_mount, latch.anchor, same_way: true, limit: 0..10 mm, at: 10 mm)

  pose locked = [latch_slide: 0 mm]
  check no_collisions(sweep: [hinge])
}
"#;
    let latch_path = dir.join("latch_sweep.asm");
    fs::write(&latch_path, asm_latch).unwrap();

    // Default pose passes full sweep over `hinge`.
    let latch_ok = compile_assembly(asm_latch, &latch_path).unwrap();
    assert!(latch_ok.checks.iter().all(|c| c.passed));

    // `--pose all` via CLI catches the mid-stroke collision under `pose locked`!
    let cli_all = run_partup(&[
        "check",
        latch_path.to_str().unwrap(),
        "--pose",
        "all",
        "--json",
    ]);
    assert!(!cli_all.status.success());
    let cli_json: Value = serde_json::from_slice(&cli_all.stdout).unwrap();
    assert!(
        cli_json["checks"].as_array().unwrap().iter().any(|c| {
            c["passed"] == false
                && c["detail"]
                    .as_str()
                    .is_some_and(|d| d.contains("pose 'locked'") && d.contains("share material"))
        }),
        "expected pose 'locked' sweep failure in --pose all JSON: {cli_json}"
    );

    // `integrate_assembly_with_options` with `check_all_poses: true` also catches `pose locked`.
    let mut cache = partup::ComponentCache::new();
    let irep = partup::integrate_assembly_with_options(
        asm_latch,
        &latch_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut cache,
        &AssemblyOptions {
            pose: None,
            check_all_poses: true,
            sweep_steps: None,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(!irep.passed);
    assert!(
        irep.assembly
            .checks
            .iter()
            .any(|c| !c.passed && c.detail.contains("pose 'locked'")),
        "expected pose 'locked' sweep failure in integrate_assembly: {:?}",
        irep.assembly.checks
    );

    // Reverse direction: active `pose: Some("locked")` + `check_all_poses: true` evaluates
    // both `locked` sweep (fails) and `default` sweep (passes).
    let rev_rep = compile_assembly_pose_report(
        asm_latch,
        &latch_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: Some("locked".into()),
            check_all_poses: true,
            sweep_steps: None,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        rev_rep
            .checks
            .iter()
            .any(|c| c.name.starts_with("[pose: default] no_collisions(sweep:") && c.passed),
        "expected default sweep re-evaluated when active pose is 'locked': {:?}",
        rev_rep.checks
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn polish_completions_exact_inspect_and_sweep_prefix() {
    let dir = temp_dir("polish_checks");

    // 1. `__complete-poses` on a `.part` file with `--include-all` must emit NOTHING (no bogus `all`).
    let part_comp = run_partup(&["__complete-poses", "examples/link.part", "--include-all"]);
    assert!(part_comp.status.success());
    assert!(
        String::from_utf8_lossy(&part_comp.stdout).trim().is_empty(),
        "non-assembly must not emit pose completions: {}",
        String::from_utf8_lossy(&part_comp.stdout)
    );

    // 2. `__complete-poses` on a standalone `.asm` WITHOUT sibling `.part` files still extracts poses!
    let standalone_asm = dir.join("standalone.asm");
    fs::write(&standalone_asm, include_str!("../examples/pair.asm")).unwrap();
    let asm_comp = run_partup(&[
        "__complete-poses",
        standalone_asm.to_str().unwrap(),
        "--include-all",
    ]);
    assert!(asm_comp.status.success());
    let asm_comp_text = String::from_utf8_lossy(&asm_comp.stdout);
    assert!(asm_comp_text.contains("all\t"), "{asm_comp_text}");
    assert!(asm_comp_text.contains("folded\t"), "{asm_comp_text}");

    // 3. `inspect --pose folded --exact --json` and session `inspect(..., pose: "folded", exact: true)`
    //    both include `"pose": "folded"`.
    let exact_cli = run_partup(&[
        "inspect",
        "examples/pair.asm",
        "--pose",
        "folded",
        "--exact",
        "--near",
        "0,0,0",
        "--radius",
        "100",
        "--json",
    ]);
    assert!(
        exact_cli.status.success(),
        "inspect --exact failed: {}",
        String::from_utf8_lossy(&exact_cli.stderr)
    );
    let exact_json: Value = serde_json::from_slice(&exact_cli.stdout).unwrap();
    assert_eq!(exact_json["pose"], "folded");

    let sess_replies = run_session_jsonl(&[json!({
        "op": "inspect",
        "path": "examples/pair.asm",
        "pose": "folded",
        "exact": true,
        "near": [0.0, 0.0, 0.0],
        "radius": 100.0,
        "compact": false
    })]);
    assert_eq!(sess_replies[0]["ok"], true);
    assert_eq!(sess_replies[0]["pose"], "folded");

    // 4. `sweep_steps` failure detail uses `"kinematic_sweep failed at"` prefix.
    fs::write(dir.join("link.part"), include_str!("../examples/link.part")).unwrap();
    let collide_asm = r#"partdown 2
assembly "Collide Sweep Prefix" {
  use a = part("link.part", span: 8)
  use b = part("link.part", span: 8)
  joint hinge = revolute(a.tip, b.pivot, same_way: true, limit: 0..180 deg, at: 0 deg)
  check no_collisions()
}
"#;
    let collide_path = dir.join("collide_prefix.asm");
    fs::write(&collide_path, collide_asm).unwrap();
    let sweep_rep = compile_assembly_pose_report(
        collide_asm,
        &collide_path,
        &BTreeMap::new(),
        &AssemblyOptions {
            pose: None,
            check_all_poses: false,
            sweep_steps: Some(5),
            ..Default::default()
        },
    )
    .unwrap();
    let sweep_chk = sweep_rep
        .checks
        .iter()
        .find(|c| c.kind == "kinematic_sweep")
        .expect("missing kinematic_sweep check");
    assert!(!sweep_chk.passed);
    assert!(
        sweep_chk.detail.starts_with("kinematic_sweep failed at"),
        "expected kinematic_sweep prefix, got: {}",
        sweep_chk.detail
    );

    let _ = fs::remove_dir_all(&dir);
}
