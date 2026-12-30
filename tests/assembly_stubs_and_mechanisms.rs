//! End-to-end clean-room tests for:
//! - #314: `partup new --stubs`, session/MCP `scaffold_stubs`, and `partup new --wrap`
//! - #316: `partup docs mechanisms` and bundled multi-part mechanism examples.

mod common;
use common::TempDir;
use serde_json::{Value, json};
use std::{
    fs,
    io::{BufRead, BufReader, Write},
    path::Path,
    process::{Command, Stdio},
};

fn partup_bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_partup"))
}

fn run_json(dir: &Path, args: &[&str], expected_code: i32) -> Value {
    let out = partup_bin()
        .current_dir(dir)
        .args(args)
        .output()
        .expect("spawn partup");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(
        out.status.code(),
        Some(expected_code),
        "args={args:?}\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    serde_json::from_str(stdout.trim())
        .unwrap_or_else(|e| panic!("invalid JSON for {args:?}: {e}\nstdout:\n{stdout}"))
}

#[test]
fn new_stubs_cli_scaffolds_compilable_stubs_and_respects_existing_and_force() {
    let d = TempDir::new("stubs-cli-v2");
    d.write(
        "sys.asm",
        r#"partdown 2
assembly "DriveUnit" {
  param m: length = 2 mm in 1..4 mm
  param z1: count = 18 in 18..40
  param z2: count = 24 in 18..60
  param tilt: angle = 15 deg in 0..45 deg
  param scale_k: ratio = 0.75 in 0.5..2
  param wt: mass = 120 g in 10..500 g

  use base = part("base_frame.part", span: 40 mm, tilt: tilt, wt: wt)
  use g1 = part("gear_wheel.part", teeth: z1, m: m, k: scale_k)
  use g2 = part("gear_wheel.part", teeth: z2, m: m, k: scale_k)
  use cap = part("existing_cap.part")

  joint j1 = revolute(base.shaft_a, g1.hub, same_way: true, at: 0 deg)
  joint j2 = revolute(base.shaft_b, g2.hub, same_way: true, follows: j1, ratio: -z1 / z2)
  joint j3 = fixed(base.top_mount, cap.seat, same_way: false)
}
"#,
    );
    // Pre-existing valid component must not be overwritten without --force.
    let original_cap = r#"partdown 2
// custom user cap
part "Existing Cap" {
  sketch s on xy { a = rect(12, 12) }
  body = extrude(s, 3)
  frame seat = place(body.bottom, at: [0, 0])
}
"#;
    d.write("existing_cap.part", original_cap);

    // 1. Scaffold missing stubs without --force.
    let res = run_json(
        d.path(),
        &["new", "--stubs", "sys.asm", "--json", "--compact"],
        0,
    );
    assert_eq!(res["ok"], true);
    assert_eq!(res["mode"], "stubs");
    assert_eq!(res["version"], 2);
    assert_eq!(
        res["created"],
        json!(["base_frame.part", "gear_wheel.part"])
    );
    assert_eq!(res["overwritten"], json!([]));
    assert_eq!(res["skipped"], json!(["existing_cap.part"]));
    assert_eq!(
        fs::read_to_string(d.join("existing_cap.part")).unwrap(),
        original_cap,
        "existing file must stay untouched without --force"
    );

    // Verify inferred parameter types in generated stubs.
    let base_src = fs::read_to_string(d.join("base_frame.part")).unwrap();
    assert!(base_src.contains("partdown 2"), "{base_src}");
    assert!(
        base_src.contains("param span: length = 40 mm"),
        "{base_src}"
    );
    assert!(
        base_src.contains("param tilt: angle = 15 deg"),
        "{base_src}"
    );
    assert!(base_src.contains("param wt: mass = 120 g"), "{base_src}");
    assert!(base_src.contains("frame shaft_a ="), "{base_src}");
    assert!(base_src.contains("frame shaft_b ="), "{base_src}");
    assert!(base_src.contains("frame top_mount ="), "{base_src}");

    let gear_src = fs::read_to_string(d.join("gear_wheel.part")).unwrap();
    assert!(gear_src.contains("param teeth: count = 18"), "{gear_src}");
    assert!(gear_src.contains("param m: length = 2 mm"), "{gear_src}");
    assert!(gear_src.contains("param k: ratio = 0.75"), "{gear_src}");
    assert!(gear_src.contains("frame hub ="), "{gear_src}");

    // 2. Contract inspection immediately reports zero missing frames and null errors on every component!
    let contract = run_json(d.path(), &["inspect", "sys.asm", "--contract", "--json"], 0);
    assert_eq!(contract["ok"], true);
    for comp in contract["components"].as_array().unwrap() {
        assert_eq!(
            comp["missing_required_frames"],
            json!([]),
            "component still missing frames: {comp}"
        );
        assert!(comp["error"].is_null(), "component error: {comp}");
    }

    // 3. Every generated stub compiles cleanly with `partup info`, and the whole assembly checks cleanly!
    for stub in ["base_frame.part", "gear_wheel.part"] {
        let info = run_json(d.path(), &["info", stub, "--json"], 0);
        assert!(info["dimensions_mm"][0].as_f64().unwrap() > 0.0, "{info}");
    }
    let chk = run_json(d.path(), &["check", "sys.asm", "--json"], 0);
    assert_eq!(chk["ok"], true, "{chk}");

    // 4. Re-running with --force regenerates all stubs including existing_cap.part.
    let forced = run_json(
        d.path(),
        &["new", "--stubs", "sys.asm", "--force", "--json"],
        0,
    );
    assert_eq!(forced["ok"], true);
    assert_eq!(forced["created"], json!([]));
    assert_eq!(
        forced["overwritten"],
        json!(["base_frame.part", "gear_wheel.part", "existing_cap.part"])
    );
    assert_eq!(forced["skipped"], json!([]));
    let new_cap = fs::read_to_string(d.join("existing_cap.part")).unwrap();
    assert!(new_cap.contains("frame seat ="), "{new_cap}");
    assert!(!new_cap.contains("custom user cap"));
}

#[test]
fn new_stubs_v3_and_security_guards() {
    let d = TempDir::new("stubs-v3-guards");

    // 1. Partdown 3 assembly emits Partdown 3 unit-inferred stubs.
    d.write(
        "sys_v3.asm",
        r#"partdown 3
assembly "UnitV3" {
  param w = 30 mm in 10..100 mm
  use a = part("body_v3.part", w: w)
  use b = part("lid_v3.part")
  joint j = fixed(a.top_f, b.bot_f, same_way: false)
}
"#,
    );
    let res = run_json(d.path(), &["new", "--stubs", "sys_v3.asm", "--json"], 0);
    assert_eq!(res["ok"], true);
    assert_eq!(res["version"], 3);
    let body_src = fs::read_to_string(d.join("body_v3.part")).unwrap();
    assert!(body_src.starts_with("partdown 3\n"), "{body_src}");
    assert!(body_src.contains("param w = 30 mm"), "{body_src}");
    let chk = run_json(d.path(), &["check", "sys_v3.asm", "--json"], 0);
    assert_eq!(chk["ok"], true, "{chk}");

    // 2. Rejects path traversal in `use part(...)`.
    d.write(
        "evil.asm",
        r#"partdown 2
assembly "Evil" {
  use a = part("../escape.part")
  use b = part("ok.part")
  joint j = fixed(a.f, b.f)
}
"#,
    );
    let err = run_json(d.path(), &["new", "--stubs", "evil.asm", "--json"], 1);
    assert_eq!(err["ok"], false);
    assert_eq!(err["errors"][0]["code"], "E_INPUT");
    assert!(
        !d.join("ok.part").exists(),
        "fail-fast validation must not write partial files on traversal error"
    );

    // 3. Rejects symlinks even with --force.
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        d.write(
            "sym.asm",
            r#"partdown 2
assembly "Sym" {
  use a = part("real.part")
  use b = part("linked.part")
  joint j = fixed(a.f, b.f)
}
"#,
        );
        d.write("outside_target.txt", "do not touch");
        symlink(d.join("outside_target.txt"), d.join("linked.part")).unwrap();
        let sym_err = run_json(
            d.path(),
            &["new", "--stubs", "sym.asm", "--force", "--json"],
            1,
        );
        assert_eq!(sym_err["ok"], false);
        assert_eq!(sym_err["errors"][0]["code"], "E_OUTPUT");
        assert_eq!(
            fs::read_to_string(d.join("outside_target.txt")).unwrap(),
            "do not touch"
        );
    }

    // 4. Rejects conflicting CLI flags (`--stubs` with `--v3` or `--wrap`,
    //    and `--max-import-bytes` without `--wrap`).
    let bad = partup_bin()
        .current_dir(d.path())
        .args(["new", "--stubs", "sys_v3.asm", "--v3"])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
    let bad_mib = partup_bin()
        .current_dir(d.path())
        .args(["new", "plain.part", "--max-import-bytes", "1024"])
        .output()
        .unwrap();
    assert_eq!(bad_mib.status.code(), Some(2));

    // 5. Shared `use` mixing Count + fractional bare literal promotes to Ratio in both orders,
    //    and indexed child frames (including world-parented) emit `spin(...)` frame sets.
    d.write(
        "mixed.asm",
        r#"partdown 2
assembly "Mixed	Params" {
  param n: count = 4
  use a = part("shared.part", k: n, m: 1.5)
  use b = part("shared.part", k: 1.5, m: n)
  joint j1 = fixed(world, a.slots[1])
  joint j2 = fixed(a.mount, b.holes[0])
}
"#,
    );
    let mixed_res = run_json(d.path(), &["new", "--stubs", "mixed.asm", "--json"], 0);
    assert_eq!(mixed_res["ok"], true, "{mixed_res}");
    let shared_src = fs::read_to_string(d.join("shared.part")).unwrap();
    assert!(shared_src.contains("param k: ratio ="), "{shared_src}");
    assert!(shared_src.contains("param m: ratio ="), "{shared_src}");
    assert!(
        shared_src.contains("frame slots = spin(") && shared_src.contains("count: 2"),
        "{shared_src}"
    );
    assert!(
        shared_src.contains("frame holes = spin(") && shared_src.contains("count: 1"),
        "{shared_src}"
    );
    assert!(
        !shared_src.lines().nth(1).unwrap().contains('\t'),
        "control chars in assembly name must be sanitized: {shared_src}"
    );
    let mixed_chk = run_json(d.path(), &["check", "mixed.asm", "--json"], 0);
    assert_eq!(mixed_chk["ok"], true, "{mixed_chk}");
}

#[test]
fn scaffold_stubs_session_and_mcp_dry_run_and_write() {
    let d = TempDir::new("stubs-session-mcp");
    let asm_src = r#"partdown 2
assembly "InlineRig" {
  param span: length = 50 mm
  use frame_p = part("rig_frame.part", span: span)
  use slider = part("rig_slider.part")
  joint rail = prismatic(frame_p.rail_f, slider.seat_f, same_way: true, limit: 0..20 mm, at: 5 mm)
}
"#;

    // 1. Session JSONL: dry_run then write.
    let mut sess = partup_bin()
        .args(["session"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut s_in = sess.stdin.take().unwrap();
    let mut s_out = BufReader::new(sess.stdout.take().unwrap());
    let mut send_sess = |req: Value| -> Value {
        writeln!(s_in, "{req}").unwrap();
        s_in.flush().unwrap();
        let mut line = String::new();
        s_out.read_line(&mut line).unwrap();
        serde_json::from_str(line.trim()).unwrap()
    };

    let dry_env = send_sess(json!({
        "op": "scaffold_stubs",
        "params": {
            "source": asm_src,
            "dry_run": true,
            "request_id": "req-dry"
        }
    }));
    let dry = &dry_env["result"];
    assert_eq!(dry["ok"], true, "{dry_env}");
    assert_eq!(dry["dry_run"], true);
    assert_eq!(dry["request_id"], "req-dry");
    assert_eq!(dry["stubs"].as_array().unwrap().len(), 2);
    assert!(
        dry["stubs"][0]["source"]
            .as_str()
            .unwrap()
            .contains("frame rail_f")
    );
    assert!(!d.join("rig_frame.part").exists());

    let written_env = send_sess(json!({
        "op": "scaffold_stubs",
        "params": {
            "source": asm_src,
            "directory": d.path().to_str().unwrap(),
            "write": true,
            "request_id": "req-write"
        }
    }));
    let written = &written_env["result"];
    assert_eq!(written["ok"], true, "{written_env}");
    assert_eq!(written["dry_run"], false);
    assert_eq!(
        written["created"],
        json!(["rig_frame.part", "rig_slider.part"])
    );
    assert!(d.join("rig_frame.part").is_file());
    assert!(d.join("rig_slider.part").is_file());

    let _ = send_sess(json!({ "op": "shutdown" }));
    let _ = sess.wait();

    // 2. Native stdio MCP server: initialize, tools/list, tools/call scaffold_stubs + docs mechanisms.
    let mut mcp = partup_bin()
        .args(["mcp"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut m_in = mcp.stdin.take().unwrap();
    let mut m_out = BufReader::new(mcp.stdout.take().unwrap());
    let mut send_mcp = |req: Value| -> Value {
        writeln!(m_in, "{req}").unwrap();
        m_in.flush().unwrap();
        let mut line = String::new();
        m_out.read_line(&mut line).unwrap();
        serde_json::from_str(line.trim()).unwrap()
    };

    let init = send_mcp(json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": { "protocolVersion": "2024-11-05" }
    }));
    let instructions = init["result"]["instructions"].as_str().unwrap();
    assert!(instructions.contains("scaffold_stubs"), "{instructions}");
    assert!(instructions.contains("mechanisms"), "{instructions}");

    let tools = send_mcp(json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/list"
    }));
    let tool_names: Vec<&str> = tools["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .map(|t| t["name"].as_str().unwrap())
        .collect();
    assert!(tool_names.contains(&"scaffold_stubs"), "{tool_names:?}");

    let call = send_mcp(json!({
        "jsonrpc": "2.0",
        "id": 3,
        "method": "tools/call",
        "params": {
            "name": "scaffold_stubs",
            "arguments": {
                "source": asm_src,
                "dry_run": true
            }
        }
    }));
    assert_eq!(call["result"]["isError"], false, "{call}");
    let payload: Value =
        serde_json::from_str(call["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(payload["ok"], true);
    assert_eq!(payload["stubs"].as_array().unwrap().len(), 2);

    let mech_doc = send_mcp(json!({
        "jsonrpc": "2.0",
        "id": 4,
        "method": "tools/call",
        "params": {
            "name": "docs",
            "arguments": { "topic": "gears" }
        }
    }));
    assert_eq!(mech_doc["result"]["isError"], false, "{mech_doc}");
    let mech_payload: Value =
        serde_json::from_str(mech_doc["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(mech_payload["topic"], "mechanisms");

    drop(m_in);
    let _ = mcp.wait();
}

#[test]
fn new_wrap_generates_compilable_cots_step_wrapper() {
    let d = TempDir::new("wrap-cots-step");

    // Build an original synthetic COTS motor-flange STEP with mounting planes,
    // a central convex shaft, and 2 concave mounting bores.
    d.write(
        "synthetic_motor.part",
        r#"partdown 2
part "Synthetic Motor" {
  sketch base_s on xy {
    flange = rect(42, 42, corner: 4)
  }
  body = extrude(base_s, 10)
  sketch shaft_s on body.top {
    s = circle(d: 8)
  }
  shaft = extrude(shaft_s, 16)
  bores = hole(body.top, at: [[-15, -15], [15, 15]], d: 4)
}
"#,
    );
    let built = run_json(
        d.path(),
        &[
            "build",
            "synthetic_motor.part",
            "-o",
            "cots_motor.step",
            "--json",
        ],
        0,
    );
    assert_eq!(built["ok"], true, "{built}");

    // Wrap cots_motor.step -> motor_wrap.part (Partdown 2).
    let wrapped = run_json(
        d.path(),
        &[
            "new",
            "motor_wrap.part",
            "--wrap",
            "cots_motor.step",
            "--json",
        ],
        0,
    );
    assert_eq!(wrapped["ok"], true, "{wrapped}");
    assert_eq!(wrapped["mode"], "wrap");
    assert_eq!(wrapped["version"], 2);
    assert_eq!(wrapped["step_file"], "cots_motor.step");

    let frames = wrapped["frames"].as_array().unwrap();
    assert!(frames.iter().any(|f| f["name"] == "origin_frame"));
    assert!(
        frames
            .iter()
            .any(|f| f["kind"] == "plane" && f["name"] == "mount_bottom")
    );
    assert!(
        frames
            .iter()
            .any(|f| f["kind"] == "shaft" && f["name"] == "shaft_1")
    );
    assert!(
        frames
            .iter()
            .any(|f| f["kind"] == "bore" && f["name"] == "bore_1")
    );

    let wrap_src = fs::read_to_string(d.join("motor_wrap.part")).unwrap();
    assert!(wrap_src.contains("partdown 2"), "{wrap_src}");
    assert!(
        wrap_src.contains("stock = import(\"cots_motor.step\")"),
        "{wrap_src}"
    );
    assert!(wrap_src.contains("frame origin_frame ="), "{wrap_src}");
    assert!(wrap_src.contains("frame mount_bottom ="), "{wrap_src}");
    assert!(wrap_src.contains("Convex shaft: Ø8 mm"), "{wrap_src}");
    assert!(wrap_src.contains("Concave bore: Ø4 mm"), "{wrap_src}");

    // Generated wrapper must compile cleanly!
    let info = run_json(d.path(), &["info", "motor_wrap.part", "--json"], 0);
    assert!((info["dimensions_mm"][0].as_f64().unwrap() - 42.0).abs() < 0.05);
    assert!((info["dimensions_mm"][2].as_f64().unwrap() - 26.0).abs() < 0.05);
    let chk = run_json(d.path(), &["check", "motor_wrap.part", "--json"], 0);
    assert_eq!(chk["ok"], true, "{chk}");

    // Refuses overwrite without --force.
    let exists_err = run_json(
        d.path(),
        &[
            "new",
            "motor_wrap.part",
            "--wrap",
            "cots_motor.step",
            "--json",
        ],
        1,
    );
    assert_eq!(exists_err["ok"], false);
    assert_eq!(exists_err["errors"][0]["code"], "E_EXISTS");

    // Overwrites cleanly with --v3 --force and still compiles!
    let wrap_v3 = run_json(
        d.path(),
        &[
            "new",
            "motor_wrap.part",
            "--wrap",
            "cots_motor.step",
            "--v3",
            "--force",
            "--json",
        ],
        0,
    );
    assert_eq!(wrap_v3["ok"], true);
    assert_eq!(wrap_v3["version"], 3);
    assert!(
        fs::read_to_string(d.join("motor_wrap.part"))
            .unwrap()
            .starts_with("partdown 3\n")
    );
    let chk_v3 = run_json(d.path(), &["check", "motor_wrap.part", "--json"], 0);
    assert_eq!(chk_v3["ok"], true, "{chk_v3}");

    // Rejects STEP file in a different directory with an actionable hint.
    let sub = d.join("subdir");
    fs::create_dir_all(&sub).unwrap();
    let cross_dir = run_json(
        d.path(),
        &[
            "new",
            "subdir/wrong_dir.part",
            "--wrap",
            "cots_motor.step",
            "--json",
        ],
        1,
    );
    assert_eq!(cross_dir["ok"], false);
    assert_eq!(cross_dir["errors"][0]["code"], "E_INPUT");
    assert!(
        cross_dir["errors"][0]["message"]
            .as_str()
            .unwrap()
            .contains("same directory")
    );

    // Rejects cross-directory symlink pointing into out_dir (prevents non-existent sibling import).
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        let other = d.join("other");
        fs::create_dir_all(&other).unwrap();
        symlink(d.join("cots_motor.step"), other.join("alias_motor.step")).unwrap();
        let sym_wrap = run_json(
            d.path(),
            &[
                "new",
                "alias_wrap.part",
                "--wrap",
                "other/alias_motor.step",
                "--json",
            ],
            1,
        );
        assert_eq!(sym_wrap["ok"], false, "{sym_wrap}");
        assert_eq!(sym_wrap["errors"][0]["code"], "E_INPUT");
    }

    // Refuses non-.part output paths in `--wrap` even with `--force`.
    for bad_out in ["overwrite.step", "overwrite.asm"] {
        d.write(bad_out, "keep-asset");
        let err = run_json(
            d.path(),
            &[
                "new",
                bad_out,
                "--wrap",
                "cots_motor.step",
                "--force",
                "--json",
            ],
            1,
        );
        assert_eq!(err["ok"], false, "{bad_out}: {err}");
        assert_eq!(
            fs::read_to_string(d.join(bad_out)).unwrap(),
            "keep-asset",
            "{bad_out} must not be overwritten"
        );
    }
}

#[test]
fn docs_mechanisms_and_aliases_and_completions() {
    let d = TempDir::new("docs-mech");

    for alias in [
        "mechanisms",
        "mechanism",
        "gears",
        "gearbox",
        "linkages",
        "linkage",
        "actuators",
    ] {
        let payload = run_json(d.path(), &["docs", alias, "--json", "--compact"], 0);
        assert_eq!(payload["ok"], true);
        assert_eq!(payload["topic"], "mechanisms", "alias={alias}");
        let syntax = payload["syntax"].as_str().unwrap();
        for needle in [
            "same_way",
            "180 deg + 180 deg / z2",
            "z >= 12 at 25 deg",
            "per_turn",
            "pin_slot",
            "new --stubs",
            "--wrap",
        ] {
            assert!(
                syntax.contains(needle),
                "mechanisms doc missing '{needle}' for alias '{alias}'"
            );
        }
    }

    // Completions include mechanisms topic and new --stubs/--wrap flags.
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let out = partup_bin().args(["completions", shell]).output().unwrap();
        assert!(out.status.success(), "{shell}");
        let text = String::from_utf8(out.stdout).unwrap();
        assert!(text.contains("mechanisms"), "{shell}");
        assert!(text.contains("--stubs"), "{shell}");
        assert!(text.contains("--wrap"), "{shell}");
        assert!(text.contains("gear_stage"), "{shell}");
        assert!(text.contains("actuator"), "{shell}");
        if shell == "bash" {
            assert!(
                text.contains("--wrap)\n            _partup_complete_files step")
                    || text.contains("--wrap)\n                     _partup_complete_files step")
                    || text.contains("--wrap)\n                _partup_complete_files step")
                    || text.contains("_partup_complete_files step"),
                "bash completion should complete STEP files after --wrap"
            );
        }
    }
}

#[test]
fn bundled_mechanism_examples_compile_check_audit_and_export() {
    let d = TempDir::new("bundled-mechanisms");
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"));

    for (asm_rel, min_checks) in [
        ("examples/gear_stage.asm", 4usize),
        ("examples/actuator.asm", 5usize),
    ] {
        let asm_path = repo_root.join(asm_rel);
        let asm_str = asm_path.to_str().unwrap();

        // 1. `partup check` passes all declared checks (no_collisions, clearances, pin_slot).
        let chk = run_json(d.path(), &["check", asm_str, "--json"], 0);
        assert_eq!(chk["ok"], true, "{asm_rel}: {chk}");
        let checks = chk["checks"].as_array().unwrap();
        assert!(
            checks.len() >= min_checks,
            "{asm_rel}: expected >= {min_checks} checks, got {}",
            checks.len()
        );
        for c in checks {
            assert_eq!(c["passed"], true, "{asm_rel}: failing check {c}");
        }

        // 2. `partup audit --strict` passes with zero warnings/errors.
        let aud = run_json(d.path(), &["audit", asm_str, "--strict", "--json"], 0);
        assert_eq!(aud["ok"], true, "{asm_rel}: {aud}");
        assert_eq!(aud["passed"], true, "{asm_rel}: {aud}");

        // 3. `partup build --verify --stl` exports valid verified STEP and watertight binary STL.
        let stem = asm_path.file_stem().unwrap().to_str().unwrap();
        let step_out = d.join(format!("{stem}.step"));
        let stl_out = d.join(format!("{stem}.stl"));
        let built = run_json(
            d.path(),
            &[
                "build",
                asm_str,
                "-o",
                step_out.to_str().unwrap(),
                "--verify",
                "--stl",
                stl_out.to_str().unwrap(),
                "--json",
            ],
            0,
        );
        assert_eq!(built["ok"], true, "{asm_rel}: {built}");
        assert_eq!(built["watertight"], true, "{asm_rel}: {built}");
        assert!(
            built["triangles"].as_u64().unwrap_or(0) > 0,
            "{asm_rel}: {built}"
        );
        assert!(
            fs::read_to_string(&step_out)
                .unwrap()
                .starts_with("ISO-10303-21")
        );
        assert!(fs::metadata(&stl_out).unwrap().len() > 84);
    }

    // Also verify gear_stage.asm with BOTH even (`z2=30`) and odd (`z2=25`) driven tooth counts!
    let gear_asm = repo_root.join("examples/gear_stage.asm");
    for (z1, z2) in [("20", "30"), ("18", "25")] {
        let chk_override = run_json(
            d.path(),
            &[
                "check",
                gear_asm.to_str().unwrap(),
                "--set",
                &format!("z1={z1}"),
                "--set",
                &format!("z2={z2}"),
                "--json",
            ],
            0,
        );
        assert_eq!(chk_override["ok"], true, "z1={z1}, z2={z2}: {chk_override}");
    }

    // Verify actuator leadscrew passes completely through both bearing posts (x_max > 36 mm).
    let act_info = run_json(
        d.path(),
        &[
            "info",
            repo_root.join("examples/actuator.asm").to_str().unwrap(),
            "--json",
        ],
        0,
    );
    assert!(
        act_info["bbox_max_mm"][0].as_f64().unwrap() > 36.0,
        "leadscrew should protrude past right bearing post: {act_info}"
    );
}

#[test]
fn example_list_and_new_from_assembly_scaffolds_siblings_and_guards_extensions() {
    let d = TempDir::new("new-from-asm");

    // 1. `partup example` exposes the bundled mechanism assemblies and components.
    let list = partup_bin().arg("example").output().unwrap();
    assert!(list.status.success());
    let names: Vec<&str> = std::str::from_utf8(&list.stdout).unwrap().lines().collect();
    for expected in [
        "pair",
        "link",
        "gear_stage",
        "gear_carrier",
        "spur_gear",
        "actuator",
        "actuator_base",
        "leadscrew",
        "leadscrew_carriage",
        "slotted_lever",
    ] {
        assert!(
            names.contains(&expected),
            "missing example '{expected}' in {names:?}"
        );
    }

    // 2. `partup new my_gears.asm --from gear_stage` scaffolds sibling `.part`s so `check` works out of the box.
    let g_dir = d.join("gears_project");
    fs::create_dir_all(&g_dir).unwrap();
    let created_gears = run_json(
        &g_dir,
        &["new", "my_gears.asm", "--from", "gear_stage", "--json"],
        0,
    );
    assert_eq!(created_gears["ok"], true, "{created_gears}");
    assert!(g_dir.join("my_gears.asm").is_file());
    assert!(g_dir.join("gear_carrier.part").is_file());
    assert!(g_dir.join("spur_gear.part").is_file());
    let chk_gears = run_json(&g_dir, &["check", "my_gears.asm", "--json"], 0);
    assert_eq!(chk_gears["ok"], true, "{chk_gears}");

    // 3. `partup new my_actuator.asm --from actuator` scaffolds all 4 sibling `.part`s.
    let a_dir = d.join("actuator_project");
    fs::create_dir_all(&a_dir).unwrap();
    let created_act = run_json(
        &a_dir,
        &["new", "my_actuator.asm", "--from", "actuator", "--json"],
        0,
    );
    assert_eq!(created_act["ok"], true, "{created_act}");
    let chk_act = run_json(&a_dir, &["check", "my_actuator.asm", "--json"], 0);
    assert_eq!(chk_act["ok"], true, "{chk_act}");

    // 4. Guards against .part/.asm mismatches.
    let bad_part = run_json(
        d.path(),
        &["new", "wrong.part", "--from", "gear_stage", "--json"],
        1,
    );
    assert_eq!(bad_part["ok"], false);
    assert_eq!(bad_part["errors"][0]["code"], "E_INPUT");

    let bad_asm = run_json(
        d.path(),
        &["new", "wrong.asm", "--from", "jig", "--json"],
        1,
    );
    assert_eq!(bad_asm["ok"], false);
    assert_eq!(bad_asm["errors"][0]["code"], "E_INPUT");

    let bad_starter = run_json(d.path(), &["new", "starter.asm", "--json"], 1);
    assert_eq!(bad_starter["ok"], false);
    assert_eq!(bad_starter["errors"][0]["code"], "E_INPUT");
}
