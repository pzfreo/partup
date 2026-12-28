mod common;

use serde_json::{Value, json};
use std::io::Write;
use std::process::{Command, Stdio};

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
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
            let mut map = req.as_object().expect("request object").clone();
            let op = map.remove("op").expect("op");
            let wrapped = json!({ "op": op, "params": Value::Object(map) });
            writeln!(stdin, "{wrapped}").expect("write request");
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
            let env: Value = serde_json::from_str(l).expect("valid json line");
            env.get("result").cloned().unwrap_or(env)
        })
        .collect()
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
            writeln!(stdin, "{req}").expect("write request");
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
        .map(|l| serde_json::from_str(l).expect("valid json-rpc line"))
        .collect()
}

const ASSEMBLY_DEMO: &str = r#"partdown 2
assembly "Motor Mount" {
  use housing = part("housing.part")
  use bracket = part("bracket.part")
  joint mount = fixed(housing.mount, bracket.mount)
  check no_collisions()
  check clearance(housing, bracket) >= 0.5
}
"#;

const PLACEHOLDER_HOUSING: &str = r#"partdown 2
part "Housing Placeholder" {
  sketch s on xy { r = rect(20, 20) }
  body = extrude(s, 10)
  frame mount = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const PLACEHOLDER_BRACKET: &str = r#"partdown 2
part "Bracket Placeholder" {
  sketch s on xy { r = rect(24, 24) }
  plate = extrude(s, 4)
  frame mount = place(origin: [0, 0, -1], z: [0, 0, -1], x: [1, 0, 0])
}
"#;

const DETAILED_HOUSING_CLEAN: &str = r#"partdown 2
part "Motor Housing" {
  param body_d: length = 22
  sketch base on xy { c = circle(d: body_d) }
  body = extrude(base, 14)
  bore = hole(body.top, at: [0, 0], d: 10, depth: 10)
  frame mount = place(origin: [0, 0, 14], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const DETAILED_BRACKET: &str = r#"partdown 2
part "Mounting Bracket" {
  sketch s on xy { p = rect(30, 30) - circle(d: 8) }
  plate = extrude(s, 5)
  frame mount = place(origin: [0, 0, -1], z: [0, 0, -1], x: [1, 0, 0])
}
"#;

// Cooling fin added to housing.part: `mount` frame stays at exact [0, 0, 14], z=[0,0,1],
// yet the fin rises to z = 17.5, fouling the bracket (which sits at z = 15..20).
const DETAILED_HOUSING_FOULING_FIN: &str = r#"partdown 2
part "Motor Housing With Fin" {
  param body_d: length = 22
  sketch base on xy { c = circle(d: body_d) }
  body = extrude(base, 14)
  bore = hole(body.top, at: [0, 0], d: 10, depth: 10)
  sketch fin_plan on xy(12) { f = rect(4, 16, center: [8, 0]) }
  fin = extrude(fin_plan, 5.5)
  frame mount = place(origin: [0, 0, 14], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

const DETAILED_HOUSING_TRIMMED_FIN: &str = r#"partdown 2
part "Motor Housing With Clear Fin" {
  param body_d: length = 22
  sketch base on xy { c = circle(d: body_d) }
  body = extrude(base, 14)
  bore = hole(body.top, at: [0, 0], d: 10, depth: 10)
  sketch fin_plan on xy(10) { f = rect(4, 16, center: [8, 0]) }
  fin = extrude(fin_plan, 4.0)
  frame mount = place(origin: [0, 0, 14], z: [0, 0, 1], x: [1, 0, 0])
}
"#;

#[test]
fn motor_housing_and_bracket_multi_agent_coordination_demo() {
    let dir = common::TempDir::new("asm_coord_demo");
    let asm_path = dir.write("assembly.part", ASSEMBLY_DEMO);
    dir.write("housing.part", PLACEHOLDER_HOUSING);
    dir.write("bracket.part", PLACEHOLDER_BRACKET);

    let replies = run_session_jsonl(&[
        // 1. Inspect assembly contract before detailed parts exist.
        json!({
            "op": "assembly_contract",
            "path": asm_path.to_str().unwrap(),
            "compact": false,
        }),
        // 2. Agent A compiles detailed motor housing in its private session.
        json!({
            "op": "build_verify_render",
            "session_id": "agent-housing",
            "input_revision": 1,
            "source": DETAILED_HOUSING_CLEAN,
        }),
        // 3. Agent B compiles detailed mounting bracket in its private session.
        json!({
            "op": "build_verify_render",
            "session_id": "agent-bracket",
            "input_revision": 1,
            "source": DETAILED_BRACKET,
        }),
        // 4. Coordinator integrates both pinned component revisions without modifying disk.
        json!({
            "op": "assembly_integrate",
            "session_id": "coordinator",
            "input_revision": 1,
            "request_id": "int-1",
            "path": asm_path.to_str().unwrap(),
            "component_results": {
                "housing": "rev-1",
                "bracket": "rev-2",
            },
        }),
        // 5. Agent A adds a cooling fin that preserves `mount` frame identically yet fouls bracket.
        json!({
            "op": "build_verify_render",
            "session_id": "agent-housing",
            "input_revision": 2,
            "source": DETAILED_HOUSING_FOULING_FIN,
        }),
        // 6. Coordinator integrates housing rev-4 against bracket rev-2, diffing against baseline rev-3.
        json!({
            "op": "assembly_integrate",
            "session_id": "coordinator",
            "input_revision": 2,
            "request_id": "int-2",
            "path": asm_path.to_str().unwrap(),
            "baseline_result_id": "rev-3",
            "component_results": {
                "housing": "rev-4",
                "bracket": "rev-2",
            },
        }),
        // 7. Coordinator inspects the stored failing assembly revision (rev-5) directly in memory.
        json!({
            "op": "inspect",
            "session_id": "coordinator",
            "result_id": "rev-5",
            "planes": true,
        }),
        // 8. Agent A trims the cooling fin and Coordinator re-integrates.
        json!({
            "op": "build_verify_render",
            "session_id": "agent-housing",
            "input_revision": 3,
            "source": DETAILED_HOUSING_TRIMMED_FIN,
        }),
        json!({
            "op": "assembly_integrate",
            "session_id": "coordinator",
            "input_revision": 3,
            "request_id": "int-3",
            "path": asm_path.to_str().unwrap(),
            "component_results": {
                "housing": "rev-6",
                "bracket": "rev-2",
            },
        }),
        json!({ "op": "shutdown" }),
    ]);

    assert_eq!(replies.len(), 10);

    // Check 1: assembly_contract
    let contract = &replies[0];
    assert_eq!(contract["ok"], true, "contract={contract}");
    assert_eq!(contract["missing_required_frames_total"], 0);
    let comps = contract["components"].as_array().unwrap();
    assert_eq!(comps.len(), 2);
    assert_eq!(comps[0]["id"], "housing");
    assert_eq!(comps[0]["required_frames"], json!(["mount"]));
    assert_eq!(comps[0]["published_frames"], json!(["mount"]));
    assert_eq!(comps[1]["id"], "bracket");
    assert_eq!(comps[1]["required_frames"], json!(["mount"]));
    assert_eq!(contract["joints"][0]["name"], "mount");
    assert_eq!(contract["joints"][0]["kind"], "fixed");

    // Check 2 & 3: private agent revisions
    assert_eq!(replies[1]["result_id"], "rev-1");
    assert_eq!(replies[2]["result_id"], "rev-2");

    // Check 4: first clean integration
    let int1 = &replies[3];
    assert_eq!(int1["ok"], true, "int1={int1}");
    assert_eq!(int1["passed"], true, "int1={int1}");
    assert_eq!(int1["result_id"], "rev-3");
    assert_eq!(int1["last_good_id"], "rev-3");
    assert_eq!(int1["request_id"], "int-1");
    assert_eq!(int1["collisions"], json!([]));
    assert!(int1["snapshot_fingerprint"].as_str().unwrap().len() == 16);
    let reused1: Vec<&str> = int1["reused_components"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert!(reused1.contains(&"housing"));
    assert!(reused1.contains(&"bracket"));
    let checks1 = int1["checks"].as_array().unwrap();
    assert_eq!(checks1.len(), 2);
    assert!(checks1.iter().all(|c| c["passed"] == true));
    let clr_mm = checks1[1]["measured"].as_f64().unwrap();
    assert!(
        (clr_mm - 1.0).abs() < 1e-4,
        "expected ~1.0 mm clearance, got {clr_mm}"
    );

    // Check 6: cooling fin fouls bracket even though `mount` frame is 100% unchanged!
    let int2 = &replies[5];
    assert_eq!(int2["ok"], true, "int2={int2}");
    assert_eq!(int2["passed"], false, "expected collision failure: {int2}");
    assert_eq!(int2["result_id"], "rev-5");
    // Failing integration keeps `last_good_id` pinned to last passing snapshot (`rev-3`).
    assert_eq!(int2["last_good_id"], "rev-3");
    assert_eq!(int2["changed_components"], json!(["housing"]));
    let reused2: Vec<&str> = int2["reused_components"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert!(reused2.contains(&"bracket"));
    // Mounting frame stayed completely unchanged!
    let ic = int2["interface_changes"].as_array().unwrap();
    assert_eq!(ic.len(), 1);
    assert_eq!(ic[0]["component"], "housing");
    assert_eq!(ic[0]["required_frames_unchanged"], true);
    assert_eq!(ic[0]["moved_frames"], json!([]));
    // Spatial AABB overlap still caught the fin-bracket foul and notified both agents.
    assert_eq!(
        int2["spatially_affected_pairs"],
        json!([["bracket", "housing"]])
    );
    let cols = int2["collisions"].as_array().unwrap();
    assert_eq!(cols.len(), 1);
    assert_eq!(cols[0]["a"], "bracket");
    assert_eq!(cols[0]["b"], "housing");
    let loc = cols[0]["location_mm"].as_array().unwrap();
    assert!(
        loc[2].as_f64().unwrap() >= 15.0 && loc[2].as_f64().unwrap() <= 18.0,
        "collision z should lie in fin-bracket overlap [15..17.5], got {loc:?}"
    );
    assert_eq!(int2["affected_components"], json!(["bracket", "housing"]));

    // Check 7: failing revision `rev-5` is inspectable in memory!
    assert_eq!(replies[6]["ok"], true, "inspect rev-5={}", replies[6]);

    // Check 9: trimmed fin restores clean pass and advances `last_good_id`.
    let int3 = &replies[8];
    assert_eq!(int3["ok"], true, "int3={int3}");
    assert_eq!(int3["passed"], true, "int3={int3}");
    assert_eq!(int3["collisions"], json!([]));
    assert_eq!(int3["last_good_id"], int3["result_id"]);
}

#[test]
fn three_component_selective_validation_and_interface_drift() {
    let dir = common::TempDir::new("asm_coord_selective");
    let asm_src = r#"partdown 2
assembly "ThreePart" {
  use housing = part("housing.part")
  use bracket = part("bracket.part")
  use sensor = part("sensor.part")
  joint j_hb = fixed(housing.mount, bracket.mount)
  joint j_bs = fixed(bracket.pad, sensor.base)
  check no_collisions()
  check clearance(bracket, sensor) >= 2.0
}
"#;
    let housing_v1 = r#"partdown 2
part "Housing" {
  sketch s on xy { r = rect(16, 16) }
  b = extrude(s, 10)
  frame mount = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    // Housing v2 edits body width without moving `mount`.
    let housing_v2 = r#"partdown 2
part "Housing" {
  sketch s on xy { r = rect(18, 16) }
  b = extrude(s, 10)
  frame mount = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    // Housing v3 shifts `mount` by +5 mm in Z (drifts required interface frame).
    let housing_v3_moved = r#"partdown 2
part "Housing" {
  sketch s on xy { r = rect(18, 16) }
  b = extrude(s, 15)
  frame mount = place(origin: [0, 0, 15], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    // Housing v4 deletes required `mount` frame.
    let housing_v4_broken = r#"partdown 2
part "Housing" {
  sketch s on xy { r = rect(18, 16) }
  b = extrude(s, 10)
}
"#;
    let bracket_src = r#"partdown 2
part "Bracket" {
  sketch s on xy { r = rect(16, 16) }
  b = extrude(s, 6)
  frame mount = place(origin: [0, 0, -2], z: [0, 0, -1], x: [1, 0, 0])
  frame pad = place(origin: [0, 0, 6], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let sensor_src = r#"partdown 2
part "Sensor" {
  sketch s on xy { r = rect(10, 10) }
  b = extrude(s, 4)
  frame base = place(origin: [0, 0, -3], z: [0, 0, -1], x: [1, 0, 0])
}
"#;
    let asm_path = dir.write("assembly.part", asm_src);
    dir.write("housing.part", housing_v1);
    dir.write("bracket.part", bracket_src);
    dir.write("sensor.part", sensor_src);

    let replies = run_session_jsonl(&[
        // 1. Initial integration from disk (populates ComponentCache and baseline rev-1).
        json!({
            "op": "assembly_integrate",
            "session_id": "coord",
            "input_revision": 1,
            "path": asm_path.to_str().unwrap(),
        }),
        // 2. Edit only housing (mount frame fixed): bracket & sensor come from ComponentCache,
        //    and clearance(bracket, sensor) is reused without narrowphase recomputation!
        json!({
            "op": "assembly_integrate",
            "session_id": "coord",
            "input_revision": 2,
            "path": asm_path.to_str().unwrap(),
            "component_sources": { "housing": housing_v2 },
        }),
        // 3. Edit housing so `mount` shifts +5 mm: bracket & sensor local B-reps are still reused,
        //    interface drift reports `origin_delta_mm == 5.0` and `required_frames_unchanged == false`,
        //    and bracket & sensor are marked moved_components so clearance is rechecked!
        json!({
            "op": "assembly_integrate",
            "session_id": "coord",
            "input_revision": 3,
            "path": asm_path.to_str().unwrap(),
            "component_sources": { "housing": housing_v3_moved },
        }),
        // 4. Contract check with broken housing (missing `mount` frame).
        json!({
            "op": "assembly_contract",
            "path": asm_path.to_str().unwrap(),
            "component_sources": { "housing": housing_v4_broken },
        }),
        // 5. Integration with broken housing fails with E_MODEL while preserving last_good_id.
        json!({
            "op": "assembly_integrate",
            "session_id": "coord",
            "input_revision": 4,
            "path": asm_path.to_str().unwrap(),
            "component_sources": { "housing": housing_v4_broken },
        }),
        // 6. Stale input_revision (2 < 4) is rejected with E_STALE.
        json!({
            "op": "assembly_integrate",
            "session_id": "coord",
            "input_revision": 2,
            "path": asm_path.to_str().unwrap(),
        }),
        // 7. Path traversal & unknown override keys rejected cleanly.
        json!({
            "op": "assembly_integrate",
            "path": asm_path.to_str().unwrap(),
            "component_sources": { "../escape.part": housing_v1 },
        }),
        json!({
            "op": "assembly_integrate",
            "path": asm_path.to_str().unwrap(),
            "component_sources": { "nonexistent": housing_v1 },
        }),
        json!({ "op": "shutdown" }),
    ]);

    // 1. Initial
    assert_eq!(replies[0]["ok"], true, "r0={}", replies[0]);
    assert_eq!(replies[0]["passed"], true);
    assert_eq!(replies[0]["reused_clean_pairs"], 0);

    // 2. Housing-only edit (mount fixed): bracket + sensor reused AND clearance(bracket, sensor) reused!
    let r1 = &replies[1];
    assert_eq!(r1["ok"], true, "r1={r1}");
    assert_eq!(r1["passed"], true);
    assert_eq!(r1["changed_components"], json!(["housing"]));
    assert_eq!(r1["moved_components"], json!([]));
    let reused: Vec<&str> = r1["reused_components"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert!(reused.contains(&"bracket"));
    assert!(reused.contains(&"sensor"));
    assert!(
        r1["reused_clean_pairs"].as_u64().unwrap() >= 1,
        "expected unchanged clearance(bracket, sensor) to be reused: {r1}"
    );

    // 3. Parent frame moved +5 mm -> interface drift + downstream moved_components!
    let r2 = &replies[2];
    assert_eq!(r2["ok"], true, "r2={r2}");
    assert_eq!(r2["passed"], true);
    let ic = r2["interface_changes"].as_array().unwrap();
    assert_eq!(ic[0]["component"], "housing");
    assert_eq!(ic[0]["required_frames_unchanged"], false);
    let moved_f = ic[0]["moved_frames"].as_array().unwrap();
    assert_eq!(moved_f[0]["name"], "mount");
    assert_eq!(moved_f[0]["required"], true);
    assert!((moved_f[0]["origin_delta_mm"].as_f64().unwrap() - 5.0).abs() < 1e-4);
    assert_eq!(r2["moved_components"], json!(["bracket", "sensor"]));
    assert_eq!(r2["reused_clean_pairs"], 0);

    // 4. Contract catches missing required frame without needing 3D compilation.
    let r3 = &replies[3];
    assert_eq!(r3["ok"], true, "r3={r3}");
    assert_eq!(r3["missing_required_frames_total"], 1);
    assert_eq!(
        r3["components"][0]["missing_required_frames"],
        json!(["mount"])
    );

    // 5. Broken integration fails cleanly with E_MODEL and keeps last_good_id intact.
    let r4 = &replies[4];
    assert_eq!(r4["ok"], false);
    assert_eq!(r4["last_good_id"], r2["result_id"]);
    assert_eq!(r4["errors"][0]["code"], "E_MODEL");

    // 6. Stale edit guard.
    assert_eq!(replies[5]["ok"], false);
    assert_eq!(replies[5]["stale"], true);
    assert_eq!(replies[5]["errors"][0]["code"], "E_STALE");

    // 7. Invalid override keys rejected.
    assert_eq!(replies[6]["ok"], false);
    assert_eq!(replies[6]["errors"][0]["code"], "E_USAGE");
    assert_eq!(replies[7]["ok"], false);
    assert_eq!(replies[7]["errors"][0]["code"], "E_MODEL");
}

#[test]
fn mcp_exposes_assembly_tools_and_cli_inspect_contract_works() {
    let dir = common::TempDir::new("asm_coord_mcp_cli");
    let asm_path = dir.write("assembly.part", ASSEMBLY_DEMO);
    dir.write("housing.part", DETAILED_HOUSING_CLEAN);
    dir.write("bracket.part", DETAILED_BRACKET);

    // 1. CLI `partup inspect assembly.part --contract --json` + human mode.
    let out_json = Command::new(partup_bin())
        .args([
            "inspect",
            asm_path.to_str().unwrap(),
            "--contract",
            "--json",
        ])
        .output()
        .expect("run inspect --contract --json");
    assert!(
        out_json.status.success(),
        "stderr={}",
        String::from_utf8_lossy(&out_json.stderr)
    );
    let parsed: Value = serde_json::from_slice(&out_json.stdout).expect("valid json");
    assert_eq!(parsed["ok"], true);
    assert_eq!(parsed["command"], "inspect");
    assert_eq!(parsed["name"], "Motor Mount");
    assert_eq!(parsed["missing_required_frames_total"], 0);

    let out_human = Command::new(partup_bin())
        .args(["inspect", asm_path.to_str().unwrap(), "--contract"])
        .output()
        .expect("run inspect --contract");
    assert!(out_human.status.success());
    let human_txt = String::from_utf8_lossy(&out_human.stdout);
    assert!(human_txt.contains("Assembly contract: Motor Mount"));
    assert!(human_txt.contains("required=[mount]"));

    // 2. Native stdio MCP server exposes and executes `assembly_contract` & `assembly_integrate`.
    let replies = run_mcp_jsonl(&[
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": { "protocolVersion": "2024-11-05" },
        }),
        json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/list" }),
        json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "assembly_contract",
                "arguments": { "path": asm_path.to_str().unwrap() },
            },
        }),
        json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "assembly_integrate",
                "arguments": { "path": asm_path.to_str().unwrap() },
            },
        }),
    ]);

    assert_eq!(replies.len(), 4);
    let tools = replies[1]["result"]["tools"].as_array().unwrap();
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert!(names.contains(&"assembly_contract"));
    assert!(names.contains(&"assembly_integrate"));

    assert_eq!(replies[2]["result"]["isError"], false);
    let c_payload: Value =
        serde_json::from_str(replies[2]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(c_payload["ok"], true);
    assert_eq!(c_payload["name"], "Motor Mount");

    assert_eq!(replies[3]["result"]["isError"], false);
    let i_payload: Value =
        serde_json::from_str(replies[3]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(i_payload["ok"], true);
    assert_eq!(i_payload["passed"], true);

    // 3. CLI rejects combining --contract with B-rep geometry filters.
    let bad_cli = Command::new(partup_bin())
        .args([
            "inspect",
            asm_path.to_str().unwrap(),
            "--contract",
            "--planes",
        ])
        .output()
        .expect("run invalid inspect --contract --planes");
    assert!(!bad_cli.status.success());
}

#[test]
fn assembly_coordination_security_and_selective_edge_cases() {
    let dir = common::TempDir::new("asm_coord_edge_cases");
    let asm_param_src = r#"partdown 2
assembly "ParamMount" {
  param fin_h: length = 1.0
  use housing = part("housing.part", fin_h: fin_h)
  use bracket = part("bracket.part")
  joint mount = fixed(housing.mount, bracket.mount)
  check no_collisions()
}
"#;
    let housing_param = r#"partdown 2
part "ParamHousing" {
  param fin_h: length = 1.0
  sketch base on xy { r = rect(20, 20) }
  body = extrude(base, 10)
  sketch fin_plan on xy(9) { f = rect(4, 4) }
  fin = extrude(fin_plan, fin_h)
  frame mount = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let bracket_src = r#"partdown 2
part "Bracket" {
  sketch s on xy { r = rect(24, 24) }
  plate = extrude(s, 4)
  frame mount = place(origin: [0, 0, -1], z: [0, 0, -1], x: [1, 0, 0])
}
"#;
    let asm_path = dir.write("assembly.part", asm_param_src);
    let housing_path = dir.write("housing.part", housing_param);
    dir.write("bracket.part", bracket_src);
    let blocked_out = dir.path().join("blocked_failing.step");

    let replies = run_session_jsonl(&[
        // 1. Clean integration at fin_h = 1.0 (fin reaches z=10, bracket starts at z=11).
        json!({
            "op": "assembly_integrate",
            "session_id": "edge",
            "input_revision": 1,
            "path": asm_path.to_str().unwrap(),
            "overrides": { "fin_h": 1.0 },
        }),
        // 2. Malformed request with high input_revision (99) + nonexistent base_dir must NOT
        //    advance latest_input_revision and lock out revision 2!
        json!({
            "op": "assembly_integrate",
            "session_id": "edge",
            "input_revision": 99,
            "source": asm_param_src,
            "base_dir": dir.path().join("does_not_exist").to_str().unwrap(),
        }),
        // 3. Attempting to overwrite sibling `housing.part` via output_step with force: true is blocked.
        json!({
            "op": "assembly_integrate",
            "session_id": "edge",
            "input_revision": 2,
            "path": asm_path.to_str().unwrap(),
            "output_step": housing_path.to_str().unwrap(),
            "force": true,
        }),
        // 4. Same component source_hash, changed `fin_h = 4.0` (fin reaches z=13, colliding with
        //    bracket z=11..15): must detect changed params, recheck collision, fail passed, and
        //    refuse to commit blocked_failing.step!
        json!({
            "op": "assembly_integrate",
            "session_id": "edge",
            "input_revision": 2,
            "path": asm_path.to_str().unwrap(),
            "overrides": { "fin_h": 4.0 },
            "output_step": blocked_out.to_str().unwrap(),
            "force": true,
        }),
        // 5. Pre-compiled revision with non-default overrides preserves its overridden volume when
        //    pinned via component_results into an assembly without explicit u.params.
        json!({
            "op": "build_verify_render",
            "session_id": "agent-h",
            "source": DETAILED_HOUSING_CLEAN,
            "overrides": { "body_d": 30.0 },
        }),
        json!({
            "op": "assembly_integrate",
            "session_id": "coord-ov",
            "source": ASSEMBLY_DEMO,
            "base_dir": dir.path().to_str().unwrap(),
            "component_results": { "housing": "rev-3" },
        }),
        json!({ "op": "shutdown" }),
    ]);

    assert_eq!(replies[0]["ok"], true, "r0={}", replies[0]);
    assert_eq!(replies[0]["passed"], true);

    // Nonexistent base_dir rejected as E_USAGE and did NOT advance latest_input_revision to 99.
    assert_eq!(replies[1]["ok"], false);
    assert_eq!(replies[1]["errors"][0]["code"], "E_USAGE");

    // Sibling component overwrite rejected as E_USAGE.
    assert_eq!(replies[2]["ok"], false, "r2={}", replies[2]);
    assert_eq!(replies[2]["errors"][0]["code"], "E_USAGE");

    // Param change with unchanged source_hash was detected and caught the collision!
    let r3 = &replies[3];
    assert_eq!(r3["ok"], true, "r3={r3}");
    assert_eq!(r3["passed"], false, "expected collision at fin_h=4.0: {r3}");
    assert_eq!(r3["changed_components"], json!(["housing"]));
    assert_eq!(r3["collisions"].as_array().unwrap().len(), 1);
    assert!(
        !blocked_out.exists(),
        "failing integration must not commit output_step to disk"
    );
    assert!(r3.get("output_step").is_none());

    // Pre-compiled revision with `body_d = 30.0` preserved its geometry (outer diameter 30 mm)
    // and reported result_id = "rev-3".
    assert_eq!(replies[4]["ok"], true);
    assert_eq!(replies[4]["result_id"], "rev-3");
    let r5 = &replies[5];
    assert_eq!(r5["ok"], true, "r5={r5}");
    assert_eq!(r5["passed"], true);
    let h_comp = r5["components"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["id"] == "housing")
        .unwrap();
    assert_eq!(h_comp["result_id"], "rev-3");
    assert_eq!(h_comp["reused_from_cache"], true);
    let width_x =
        h_comp["bbox_max_mm"][0].as_f64().unwrap() - h_comp["bbox_min_mm"][0].as_f64().unwrap();
    assert!(
        (width_x - 30.0).abs() < 1e-3,
        "expected preserved body_d=30.0 mm, got {width_x}"
    );
}
