use base64::Engine as _;
use serde_json::{Value, json};
use std::{
    fs,
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    process::{Command, Stdio},
    sync::atomic::{AtomicU64, Ordering},
};

static COUNTER: AtomicU64 = AtomicU64::new(0);

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
}

fn temp_dir(tag: &str) -> PathBuf {
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let base = if cfg!(unix) {
        PathBuf::from("/tmp")
    } else {
        std::env::temp_dir()
    };
    let dir = base.join(format!("partup-sm-{tag}-{}-{n}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn read_lsp_frame<R: BufRead>(reader: &mut R) -> Value {
    let mut content_len: Option<usize> = None;
    loop {
        let mut line = String::new();
        let n = reader.read_line(&mut line).expect("read header line");
        assert!(n > 0, "unexpected EOF while reading Content-Length headers");
        let trimmed = line.trim();
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':')
            && k.trim().eq_ignore_ascii_case("content-length")
        {
            content_len = Some(v.trim().parse::<usize>().expect("parse Content-Length"));
        }
    }
    let len = content_len.expect("missing Content-Length header");
    let mut body = vec![0u8; len];
    reader.read_exact(&mut body).expect("read framed body");
    serde_json::from_slice(&body).expect("parse JSON-RPC body")
}

#[test]
fn mcp_handshake_tools_build_verify_render_and_inline_png() {
    let dir = temp_dir("mcp-basic");
    let step_out = dir.join("bracket.step");

    let part_src = r#"partdown 2
part "Bracket" {
  material "6061-T6" (density: 2.70 g/cm3)
  sketch base on xy { a = rect(40, 20) }
  body = extrude(base, 10)
  bore = hole(body.top, at: [0, 0], d: 8)
  r1 = fillet(edges(body.top), 1)
}
"#;

    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");

    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    let send = |stdin: &mut std::process::ChildStdin, msg: &Value| {
        writeln!(stdin, "{msg}").unwrap();
        stdin.flush().unwrap();
    };
    let recv = |reader: &mut BufReader<std::process::ChildStdout>| -> Value {
        let mut line = String::new();
        let n = reader.read_line(&mut line).unwrap();
        assert!(n > 0, "unexpected EOF from partup mcp");
        serde_json::from_str(&line).expect("valid JSON-RPC line")
    };

    // 1. initialize
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": { "name": "test-client", "version": "1.0" }
            }
        }),
    );
    let init = recv(&mut reader);
    assert_eq!(init["id"], 1);
    assert_eq!(init["result"]["serverInfo"]["name"], "partup");
    assert_eq!(init["result"]["protocolVersion"], "2024-11-05");
    let instructions = init["result"]["instructions"]
        .as_str()
        .expect("initialize.result.instructions string");
    assert!(
        instructions.len() >= 1000 && instructions.len() < 2500,
        "expected compact quick-ref (< 2500 bytes), got {}",
        instructions.len()
    );
    assert!(instructions.contains("cheatsheet"));
    assert!(instructions.contains("crop_image"));
    assert!(instructions.contains("through:"));

    // 2. notifications/initialized (no reply)
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "method": "notifications/initialized"
        }),
    );

    // 3. ping
    send(
        &mut stdin,
        &json!({ "jsonrpc": "2.0", "id": 2, "method": "ping" }),
    );
    let ping = recv(&mut reader);
    assert_eq!(ping["id"], 2);
    assert!(ping["result"].is_object());

    // 4. tools/list
    send(
        &mut stdin,
        &json!({ "jsonrpc": "2.0", "id": 3, "method": "tools/list" }),
    );
    let tools_resp = recv(&mut reader);
    let names: Vec<&str> = tools_resp["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .map(|t| t["name"].as_str().unwrap())
        .collect();
    assert_eq!(
        names,
        vec![
            "build_verify_render",
            "inspect",
            "diff",
            "docs",
            "crop_image",
            "assembly_contract",
            "assembly_integrate",
            "scaffold_stubs",
        ]
    );

    // 5a. docs tool (single topic, cheatsheet, and multi-topic batch)
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": { "name": "docs", "arguments": { "topic": "fillet" } }
        }),
    );
    let docs_resp = recv(&mut reader);
    assert_eq!(docs_resp["result"]["isError"], false);
    let docs_payload: Value =
        serde_json::from_str(docs_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(docs_payload["topic"], "fillet");

    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 41,
            "method": "tools/call",
            "params": { "name": "docs", "arguments": { "topic": "cheatsheet" } }
        }),
    );
    let sheet_resp = recv(&mut reader);
    assert_eq!(sheet_resp["result"]["isError"], false);
    let sheet_payload: Value =
        serde_json::from_str(sheet_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(sheet_payload["topic"], "cheatsheet");
    assert!(
        sheet_payload["syntax"]
            .as_str()
            .unwrap()
            .contains("through:")
    );

    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 42,
            "method": "tools/call",
            "params": { "name": "docs", "arguments": { "topics": ["fillet", "edges", "shell"] } }
        }),
    );
    let batch_resp = recv(&mut reader);
    assert_eq!(batch_resp["result"]["isError"], false);
    let batch_payload: Value =
        serde_json::from_str(batch_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let batch_topics = batch_payload["topics"].as_array().unwrap();
    assert_eq!(batch_topics.len(), 3);
    assert_eq!(batch_topics[0]["topic"], "fillet");
    assert_eq!(batch_topics[1]["topic"], "edges");
    assert_eq!(batch_topics[2]["topic"], "shell");

    // 6. build_verify_render with STEP export, round-trip verification, material mass, and inline PNG
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "build_verify_render",
                "arguments": {
                    "source": part_src,
                    "audit": true,
                    "output_step": step_out.to_string_lossy(),
                    "verify_step": true,
                    "renders": [
                        { "view": "sheet", "inline_base64": true }
                    ]
                }
            }
        }),
    );
    let bvr = recv(&mut reader);
    assert_eq!(bvr["id"], 5);
    assert_eq!(bvr["result"]["isError"], false, "response: {bvr}");
    let content = bvr["result"]["content"].as_array().unwrap();
    assert_eq!(content.len(), 2, "expected text + image content blocks");
    assert_eq!(content[0]["type"], "text");
    assert_eq!(content[1]["type"], "image");
    assert_eq!(content[1]["mimeType"], "image/png");
    let png = base64::engine::general_purpose::STANDARD
        .decode(content[1]["data"].as_str().unwrap())
        .expect("valid base64 png");
    assert!(png.starts_with(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]));

    let payload: Value = serde_json::from_str(content[0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(payload["ok"], true);
    assert_eq!(payload["valid_step"], true);
    assert_eq!(payload["topology"]["genus"], 1);
    assert!((payload["density_kg_m3"].as_f64().unwrap() - 2700.0).abs() < 1e-6);
    assert!(payload["mass_g"].as_f64().unwrap() > 10.0);
    assert!(payload["mass_lb"].as_f64().unwrap() > 0.02);
    assert!(step_out.exists(), "exported STEP should exist");

    // 7. Unknown method returns JSON-RPC -32601
    send(
        &mut stdin,
        &json!({ "jsonrpc": "2.0", "id": 6, "method": "no/such/method" }),
    );
    let err_resp = recv(&mut reader);
    assert_eq!(err_resp["error"]["code"], -32601);

    drop(stdin);
    let status = child.wait().unwrap();
    assert!(status.success());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn mcp_incremental_cache_reuse_on_trailing_edit() {
    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");

    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    let make_src = |r: f64| {
        format!(
            r#"partdown 2
part "MultiStep" {{
  sketch s0 on xy {{ a = rect(40, 30) }}
  base = extrude(s0, 12)
  sketch s1 on xy(12) {{ a = circle(d: 16) }}
  sketch s2 on xy(24) {{ a = circle(d: 10) }}
  neck = loft([s1, s2])
  bore = hole(neck.top, at: [0, 0], d: 6)
  edge_round = fillet(edges(base.bottom), {r})
}}
"#
        )
    };

    let call = |stdin: &mut std::process::ChildStdin,
                reader: &mut BufReader<std::process::ChildStdout>,
                id: u64,
                src: String|
     -> Value {
        let req = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": {
                "name": "build_verify_render",
                "arguments": { "source": src, "audit": false }
            }
        });
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        let resp: Value = serde_json::from_str(&line).unwrap();
        assert_eq!(resp["result"]["isError"], false, "resp: {resp}");
        serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()
    };

    let first = call(&mut stdin, &mut reader, 1, make_src(1.0));
    assert_eq!(first["cache"]["reused_steps"], 0);
    assert!(first["cache"]["executed_steps"].as_u64().unwrap() >= 4);

    // Edit only the trailing fillet radius: upstream extrude + loft + hole must be reused!
    let second = call(&mut stdin, &mut reader, 2, make_src(2.0));
    assert!(
        second["cache"]["reused_steps"].as_u64().unwrap() >= 3,
        "expected >= 3 reused upstream steps, got {:?}",
        second["cache"]
    );
    assert_eq!(second["cache"]["executed_steps"], 1);
    assert!(
        second["volume_mm3"].as_f64().unwrap() < first["volume_mm3"].as_f64().unwrap(),
        "larger fillet should remove more volume"
    );

    drop(stdin);
    assert!(child.wait().unwrap().success());
}

#[test]
fn mcp_content_length_framing_inspect_diff_and_error_hints() {
    let dir = temp_dir("mcp-framed");
    let step_a = dir.join("a.step");
    let step_b = dir.join("b.step");

    // Generate two distinct STEP files using partup library directly.
    let src_a = "partdown 2\npart \"A\" {\n  sketch s on xy { a = rect(20, 20) }\n  b = extrude(s, 10)\n}\n";
    let src_b = "partdown 2\npart \"B\" {\n  sketch s on xy { a = rect(20, 20) }\n  b = extrude(s, 14)\n}\n";
    let comp_a = partup::compile(&partup::parse(src_a).unwrap(), &Default::default()).unwrap();
    let comp_b = partup::compile(&partup::parse(src_b).unwrap(), &Default::default()).unwrap();
    fs::write(&step_a, comp_a.export_step().unwrap()).unwrap();
    fs::write(&step_b, comp_b.export_step().unwrap()).unwrap();

    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");

    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    let send_framed = |stdin: &mut std::process::ChildStdin, msg: &Value| {
        let body = serde_json::to_string(msg).unwrap();
        write!(stdin, "Content-Length: {}\r\n\r\n{}", body.len(), body).unwrap();
        stdin.flush().unwrap();
    };

    // 1. inspect cached STEP with edges + near + slices
    send_framed(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {
                "name": "inspect",
                "arguments": {
                    "path": step_a.to_string_lossy(),
                    "edges": true,
                    "near": [10.0, 0.0, 10.0],
                    "radius": 2.0,
                    "slices": "z:5",
                    "compact": false
                }
            }
        }),
    );
    let insp_resp = read_lsp_frame(&mut reader);
    assert_eq!(insp_resp["result"]["isError"], false, "resp: {insp_resp}");
    let insp: Value =
        serde_json::from_str(insp_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(insp["ok"], true);
    assert!(!insp["edges"].as_array().unwrap().is_empty());
    assert_eq!(insp["slices"]["stations"].as_array().unwrap().len(), 5);

    // 2. diff two STEP files with inline visual diff PNG
    send_framed(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": {
                "name": "diff",
                "arguments": {
                    "a": step_a.to_string_lossy(),
                    "b": step_b.to_string_lossy(),
                    "render": { "view": "iso", "inline_base64": true }
                }
            }
        }),
    );
    let diff_resp = read_lsp_frame(&mut reader);
    assert_eq!(diff_resp["result"]["isError"], false, "resp: {diff_resp}");
    let diff_content = diff_resp["result"]["content"].as_array().unwrap();
    assert_eq!(diff_content.len(), 2);
    assert_eq!(diff_content[1]["type"], "image");
    let diff_payload: Value =
        serde_json::from_str(diff_content[0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(diff_payload["unchanged"], false);
    assert!((diff_payload["delta_volume_mm3"].as_f64().unwrap() - 1600.0).abs() < 1.0);

    // 3. Failing selector returns isError: true with nearest candidates & hint
    let bad_src = r#"partdown 2
part "BadSel" {
  sketch s on xy { a = rect(20, 20) }
  b = extrude(s, 10)
  f = fillet(edges(near: [50, 50, 50]), 1)
}
"#;
    send_framed(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "build_verify_render",
                "arguments": { "source": bad_src }
            }
        }),
    );
    let bad_resp = read_lsp_frame(&mut reader);
    assert_eq!(bad_resp["result"]["isError"], true);
    let bad_payload: Value =
        serde_json::from_str(bad_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(bad_payload["ok"], false);
    let err0 = &bad_payload["errors"][0];
    assert!(
        err0["nearest"].is_array() && !err0["nearest"].as_array().unwrap().is_empty(),
        "expected nearest edge candidates in MCP error: {err0}"
    );
    assert!(err0["hint"].as_str().is_some(), "expected hint: {err0}");

    drop(stdin);
    assert!(child.wait().unwrap().success());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn session_stdio_jsonl_lifecycle_and_cache() {
    let mut child = Command::new(partup_bin())
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup session");

    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    let rpc = |stdin: &mut std::process::ChildStdin,
               reader: &mut BufReader<std::process::ChildStdout>,
               req: Value|
     -> Value {
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        serde_json::from_str(&line).expect("valid session JSONL response")
    };

    let s1 = "partdown 2\npart \"Box\" {\n  sketch s on xy { a = rect(30, 20) }\n  b = extrude(s, 10)\n  f = fillet(edges(b.top), 1)\n}\n";
    let s2 = "partdown 2\npart \"Box\" {\n  sketch s on xy { a = rect(30, 20) }\n  b = extrude(s, 10)\n  f = fillet(edges(b.top), 2)\n}\n";

    let r1 = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 1, "op": "build_verify_render", "params": { "source": s1, "audit": false } }),
    );
    assert_eq!(r1["ok"], true);
    assert_eq!(r1["result"]["cache"]["reused_steps"], 0);

    let r2 = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 2, "op": "build_verify_render", "params": { "source": s2, "audit": false } }),
    );
    assert_eq!(r2["ok"], true);
    assert_eq!(r2["result"]["cache"]["reused_steps"], 1);
    assert_eq!(r2["result"]["cache"]["executed_steps"], 1);

    let st = rpc(&mut stdin, &mut reader, json!({ "id": 3, "op": "status" }));
    assert_eq!(st["ok"], true);
    assert!(st["result"]["cache_entries"].as_u64().unwrap() >= 2);

    let clr = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 4, "op": "clear_cache" }),
    );
    assert_eq!(clr["ok"], true);
    assert_eq!(clr["result"]["cache_entries"], 0);

    let bye = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 5, "op": "shutdown" }),
    );
    assert_eq!(bye["ok"], true);
    assert_eq!(bye["result"]["op"], "shutdown");

    drop(stdin);
    assert!(child.wait().unwrap().success());
}

#[cfg(unix)]
#[test]
fn unix_daemon_shares_incremental_cache_across_cli_clients() {
    use std::os::unix::fs::PermissionsExt;
    use std::os::unix::net::{UnixListener, UnixStream};
    use std::time::{Duration, Instant};

    let dir = temp_dir("daemon");

    // In restricted OS sandboxes (e.g. macOS Seatbelt), AF_UNIX connect() may be blocked with EPERM.
    let probe = dir.join("probe.sock");
    if let Ok(listener) = UnixListener::bind(&probe) {
        let blocked = matches!(
            UnixStream::connect(&probe),
            Err(ref e) if e.kind() == std::io::ErrorKind::PermissionDenied
        );
        drop(listener);
        let _ = fs::remove_file(&probe);
        if blocked {
            let _ = fs::remove_dir_all(&dir);
            eprintln!("skipping unix daemon test: AF_UNIX connect blocked by sandbox");
            return;
        }
    }

    let sock = dir.join("partup.sock");
    let regular_file = dir.join("not-a-socket.txt");
    fs::write(&regular_file, b"keep me").unwrap();

    // Refuse to replace a non-socket regular file.
    let bad = Command::new(partup_bin())
        .args(["daemon", "--socket"])
        .arg(&regular_file)
        .output()
        .unwrap();
    assert!(!bad.status.success());
    assert_eq!(fs::read(&regular_file).unwrap(), b"keep me");

    // Start daemon in background.
    let mut daemon = Command::new(partup_bin())
        .args(["daemon", "--socket"])
        .arg(&sock)
        .args(["--idle-secs", "30"])
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup daemon");

    let deadline = Instant::now() + Duration::from_secs(5);
    while !sock.exists() {
        assert!(
            Instant::now() < deadline,
            "daemon did not create socket in time"
        );
        std::thread::sleep(Duration::from_millis(20));
    }

    // Verify 0600 permissions on socket.
    let mode = fs::symlink_metadata(&sock).unwrap().permissions().mode() & 0o777;
    assert_eq!(mode, 0o600, "socket should have 0600 permissions");

    let call_client = |req: Value| -> Value {
        let mut client = Command::new(partup_bin())
            .args(["session", "--socket"])
            .arg(&sock)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn partup session --socket");
        {
            let stdin = client.stdin.as_mut().unwrap();
            writeln!(stdin, "{req}").unwrap();
        }
        let out = client.wait_with_output().unwrap();
        assert!(
            out.status.success(),
            "client failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        serde_json::from_slice(&out.stdout).expect("valid JSON response from daemon")
    };

    let s1 = "partdown 2\npart \"Pin\" {\n  sketch s on xy { a = rect(24, 24) }\n  b = extrude(s, 10)\n  h = hole(b.top, at: [0, 0], d: 6)\n  f = fillet(edges(b.bottom), 1)\n}\n";
    let s2 = "partdown 2\npart \"Pin\" {\n  sketch s on xy { a = rect(24, 24) }\n  b = extrude(s, 10)\n  h = hole(b.top, at: [0, 0], d: 6)\n  f = fillet(edges(b.bottom), 2)\n}\n";

    // Separate CLI process 1 builds initial solid.
    let r1 = call_client(json!({
        "id": 1,
        "op": "build_verify_render",
        "params": { "source": s1, "audit": false }
    }));
    assert_eq!(r1["ok"], true, "r1: {r1}");
    assert_eq!(r1["result"]["cache"]["reused_steps"], 0);

    // Separate CLI process 2 edits trailing fillet and reuses upstream B-rep steps from daemon!
    let r2 = call_client(json!({
        "id": 2,
        "op": "build_verify_render",
        "params": { "source": s2, "audit": false }
    }));
    assert_eq!(r2["ok"], true, "r2: {r2}");
    assert!(
        r2["result"]["cache"]["reused_steps"].as_u64().unwrap() >= 2,
        "expected cross-process cache reuse, got {:?}",
        r2["result"]["cache"]
    );
    assert_eq!(r2["result"]["cache"]["executed_steps"], 1);

    // Separate CLI process 3 shuts daemon down cleanly.
    let r3 = call_client(json!({ "id": 3, "op": "shutdown" }));
    assert_eq!(r3["ok"], true);

    let status = daemon.wait().unwrap();
    assert!(status.success(), "daemon should exit cleanly on shutdown");
    assert!(!sock.exists(), "daemon should remove socket file on exit");
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn mcp_unicode_headers_protocol_validation_and_verify_without_output() {
    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");

    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    // 1. Multi-byte UTF-8 char straddling byte 15 must NOT panic (B1 regression).
    writeln!(stdin, "{{\"id\":1,\"x\":\"😀\",\"method\":\"ping\"}}").unwrap();
    stdin.flush().unwrap();
    let mut line = String::new();
    reader.read_line(&mut line).unwrap();
    let v: Value = serde_json::from_str(&line).unwrap();
    assert_eq!(v["id"], 1);
    assert!(v["result"].is_object());

    // 2. Invalid id: null and empty {} both return -32600 (M4).
    writeln!(
        stdin,
        "{{\"jsonrpc\":\"2.0\",\"id\":null,\"method\":\"ping\"}}"
    )
    .unwrap();
    writeln!(stdin, "{{}}").unwrap();
    stdin.flush().unwrap();
    line.clear();
    reader.read_line(&mut line).unwrap();
    let e1: Value = serde_json::from_str(&line).unwrap();
    assert_eq!(e1["error"]["code"], -32600);
    line.clear();
    reader.read_line(&mut line).unwrap();
    let e2: Value = serde_json::from_str(&line).unwrap();
    assert_eq!(e2["error"]["code"], -32600);

    // 3. Unknown protocolVersion falls back to default supported version (M4).
    let init_req = json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "initialize",
        "params": { "protocolVersion": "9999-99-99" }
    });
    let body = serde_json::to_string(&init_req).unwrap();
    // Put Content-Type BEFORE Content-Length (M3 regression).
    write!(
        stdin,
        "Content-Type: application/vscode-jsonrpc; charset=utf-8\r\nContent-Length: {}\r\n\r\n{}",
        body.len(),
        body
    )
    .unwrap();
    stdin.flush().unwrap();
    let init_resp = read_lsp_frame(&mut reader);
    assert_eq!(init_resp["result"]["protocolVersion"], "2024-11-05");

    // 4. tools/call with arguments: null succeeds for `docs` (M4).
    let null_args = json!({
        "jsonrpc": "2.0",
        "id": 3,
        "method": "tools/call",
        "params": { "name": "docs", "arguments": null }
    });
    let body = serde_json::to_string(&null_args).unwrap();
    write!(stdin, "Content-Length: {}\r\n\r\n{}", body.len(), body).unwrap();
    stdin.flush().unwrap();
    let docs_resp = read_lsp_frame(&mut reader);
    assert_eq!(docs_resp["result"]["isError"], false);

    // 5. verify_step: true WITHOUT output_step performs in-memory STEP round-trip verification (B6).
    let verify_only = json!({
        "jsonrpc": "2.0",
        "id": 4,
        "method": "tools/call",
        "params": {
            "name": "build_verify_render",
            "arguments": {
                "source": "partdown 2\npart \"Check\" {\n  sketch s on xy { a = rect(20, 20) }\n  b = extrude(s, 10)\n}\n",
                "verify_step": true
            }
        }
    });
    let body = serde_json::to_string(&verify_only).unwrap();
    write!(stdin, "Content-Length: {}\r\n\r\n{}", body.len(), body).unwrap();
    stdin.flush().unwrap();
    let v_resp = read_lsp_frame(&mut reader);
    assert_eq!(v_resp["result"]["isError"], false, "resp: {v_resp}");
    let v_payload: Value =
        serde_json::from_str(v_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(v_payload["ok"], true);
    assert_eq!(v_payload["valid_step"], true);
    assert!(v_payload.get("output_step").is_none());

    drop(stdin);
    assert!(child.wait().unwrap().success());
}

#[test]
fn session_immutable_revisions_stale_guard_atomic_outputs_and_sibling_invalidation() {
    let dir = temp_dir("rev-sibling");
    let blank_path = dir.join("blank.part");
    let step_out = dir.join("out.step");
    let png_out = dir.join("out.png");

    fs::write(
        &blank_path,
        "partdown 2\npart \"Blank\" {\n  sketch s on xy { a = rect(20, 20) }\n  b = extrude(s, 10)\n}\n",
    )
    .unwrap();

    let mut child = Command::new(partup_bin())
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup session");

    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    let rpc = |stdin: &mut std::process::ChildStdin,
               reader: &mut BufReader<std::process::ChildStdout>,
               req: Value|
     -> Value {
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        serde_json::from_str(&line).expect("valid session JSONL response")
    };

    // 1. Inline source with base_dir importing sibling blank.part + named frame + param + check (B2 + #243/#256).
    let src_v1 = r#"partdown 2
part "Mount" {
  param w: length = 20 in 10..60
  stock = import("blank.part")
  sketch tab on xy { a = move(rect(w, 10), by: [15, 0]) }
  lug = extrude(tab, 5)
  frame seat = place(lug.top, at: [15, 0])
  check size.x <= 40 mm
}
"#;
    let r1 = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 1,
            "op": "build_verify_render",
            "params": {
                "session_id": "agent-1",
                "input_revision": 1,
                "request_id": "req-1",
                "source": src_v1,
                "base_dir": dir.to_string_lossy(),
                "audit": false
            }
        }),
    );
    assert_eq!(r1["ok"], true, "r1: {r1}");
    assert_eq!(r1["result"]["result_id"], "rev-1");
    assert_eq!(r1["result"]["last_good_id"], "rev-1");
    assert_eq!(r1["result"]["request_id"], "req-1");
    // Dependencies capture param, frame, and sibling import hash.
    let deps1 = &r1["result"]["dependencies"];
    assert_eq!(deps1["parameters"][0]["name"], "w");
    assert_eq!(deps1["frames"][0]["name"], "seat");
    assert_eq!(deps1["imports"][0]["file"], "blank.part");
    let hash1 = deps1["imports"][0]["content_hash"]
        .as_str()
        .unwrap()
        .to_owned();
    let vol1 = r1["result"]["volume_mm3"].as_f64().unwrap();

    // 2. Failing check edit (w=50 violates size.x <= 40 mm) must NOT write partial STEP/PNG (B4)
    //    and must keep last_good_id == "rev-1".
    let r2 = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 2,
            "op": "build_verify_render",
            "params": {
                "session_id": "agent-1",
                "input_revision": 2,
                "source": src_v1,
                "base_dir": dir.to_string_lossy(),
                "overrides": { "w": 50.0 },
                "output_step": step_out.to_string_lossy(),
                "renders": [{ "view": "iso", "output": png_out.to_string_lossy() }],
                "audit": false
            }
        }),
    );
    assert_eq!(r2["ok"], false, "check should fail: {r2}");
    assert_eq!(r2["result"]["last_good_id"], "rev-1");
    assert!(
        !step_out.exists(),
        "STEP must not be written on failed check"
    );
    assert!(!png_out.exists(), "PNG must not be written on failed check");

    // 3. Stale input_revision (1 < 2) is rejected without mutating session state (#243/#256).
    let stale = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 3,
            "op": "build_verify_render",
            "params": {
                "session_id": "agent-1",
                "input_revision": 1,
                "source": src_v1,
                "base_dir": dir.to_string_lossy()
            }
        }),
    );
    assert_eq!(stale["ok"], false);
    assert_eq!(stale["result"]["stale"], true);
    assert_eq!(stale["result"]["superseded_by_revision"], 2);
    assert_eq!(stale["result"]["errors"][0]["code"], "E_STALE");

    // 4. Modify sibling blank.part on disk -> incremental build must invalidate and match clean build!
    fs::write(
        &blank_path,
        "partdown 2\npart \"Blank\" {\n  sketch s on xy { a = rect(20, 20) }\n  b = extrude(s, 20)\n}\n",
    )
    .unwrap();
    let r3 = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 4,
            "op": "build_verify_render",
            "params": {
                "session_id": "agent-1",
                "input_revision": 3,
                "from_result_id": "last_good",
                "diff_against_result": "rev-1",
                "audit": false
            }
        }),
    );
    assert_eq!(r3["ok"], true, "r3: {r3}");
    assert_eq!(r3["result"]["result_id"], "rev-2");
    let hash2 = r3["result"]["dependencies"]["imports"][0]["content_hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_ne!(hash1, hash2, "sibling import content hash should update");
    let vol2 = r3["result"]["volume_mm3"].as_f64().unwrap();
    // Blank grew from 10 mm to 20 mm height (+20*20*10 = +4000 mm³).
    assert!(
        ((vol2 - vol1) - 4000.0).abs() < 1.0,
        "expected +4000 mm³ after sibling edit, got {} -> {}",
        vol1,
        vol2
    );
    assert_eq!(r3["result"]["diff"]["unchanged"], false);
    assert!(
        (r3["result"]["delta_from_last_good"]["delta_volume_mm3"]
            .as_f64()
            .unwrap()
            - 4000.0)
            .abs()
            < 1.0
    );

    // 5. Inspect immutable revision `rev-1` directly in memory + retrieve source.
    let insp = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 5,
            "op": "inspect",
            "params": {
                "session_id": "agent-1",
                "result_id": "rev-1",
                "include_source": true,
                "planes": true
            }
        }),
    );
    assert_eq!(insp["ok"], true, "insp: {insp}");
    assert_eq!(insp["result"]["result_id"], "rev-1");
    assert!(
        insp["result"]["source"]
            .as_str()
            .unwrap()
            .contains("frame seat")
    );

    // 6. Diff two immutable revisions directly in memory (`rev-1` vs `rev-2`).
    let diff_rev = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 6,
            "op": "diff",
            "params": {
                "session_id": "agent-1",
                "a_result_id": "rev-1",
                "b_result_id": "rev-2"
            }
        }),
    );
    assert_eq!(diff_rev["ok"], true, "diff_rev: {diff_rev}");
    assert_eq!(diff_rev["result"]["unchanged"], false);
    assert!((diff_rev["result"]["delta_volume_mm3"].as_f64().unwrap() - 4000.0).abs() < 1.0);

    // 7. Output collision guard: diff refuses to overwrite input `b` (B3).
    let step_a = dir.join("a.step");
    let step_b = dir.join("b.step");
    let comp = partup::compile(
        &partup::parse("partdown 2\npart \"S\" {\n  sketch s on xy { a = rect(10, 10) }\n  b = extrude(s, 5)\n}\n").unwrap(),
        &Default::default(),
    )
    .unwrap();
    let step_bytes = comp.export_step().unwrap();
    fs::write(&step_a, &step_bytes).unwrap();
    fs::write(&step_b, &step_bytes).unwrap();
    let bad_diff = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 7,
            "op": "diff",
            "params": {
                "a": step_a.to_string_lossy(),
                "b": step_b.to_string_lossy(),
                "render": { "output": step_b.to_string_lossy(), "force": true }
            }
        }),
    );
    assert_eq!(bad_diff["ok"], false);
    assert_eq!(bad_diff["result"]["errors"][0]["code"], "E_USAGE");
    assert_eq!(fs::read_to_string(&step_b).unwrap(), step_bytes);

    // 8. List revisions via `revisions` op.
    let revs = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 8, "op": "revisions", "params": { "session_id": "agent-1" } }),
    );
    assert_eq!(revs["ok"], true);
    assert_eq!(revs["result"]["revisions"].as_array().unwrap().len(), 2);

    let _ = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 9, "op": "shutdown" }),
    );
    drop(stdin);
    assert!(child.wait().unwrap().success());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_docs_cheatsheet_and_multi_topic_batch() {
    // Cheatsheet text output
    let out = Command::new(partup_bin())
        .args(["docs", "cheatsheet"])
        .output()
        .expect("run partup docs cheatsheet");
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(stdout.contains("cheatsheet"));
    assert!(stdout.contains("DOCUMENT HEADER"));

    // Multi-topic JSON output
    let out_batch = Command::new(partup_bin())
        .args(["docs", "fillet", "edges", "shell", "--json"])
        .output()
        .expect("run partup docs batch");
    assert!(out_batch.status.success());
    let payload: Value = serde_json::from_slice(&out_batch.stdout).expect("valid JSON");
    assert_eq!(payload["ok"], true);
    let topics = payload["topics"].as_array().unwrap();
    assert_eq!(topics.len(), 3);
    assert_eq!(topics[0]["topic"], "fillet");
    assert_eq!(topics[1]["topic"], "edges");
    assert_eq!(topics[2]["topic"], "shell");

    // Single-topic JSON output stays backward compatible
    let out_single = Command::new(partup_bin())
        .args(["docs", "fillet", "--json"])
        .output()
        .expect("run partup docs single");
    assert!(out_single.status.success());
    let single: Value = serde_json::from_slice(&out_single.stdout).expect("valid JSON");
    assert_eq!(single["ok"], true);
    assert_eq!(single["topic"], "fillet");
    assert!(single["syntax"].is_string());

    // Unknown topic in batch fails with exit 2 / E_USAGE
    let out_bad = Command::new(partup_bin())
        .args(["docs", "fillet", "not_a_topic", "--json"])
        .output()
        .expect("run partup docs bad");
    assert!(!out_bad.status.success());
    let bad: Value = serde_json::from_slice(&out_bad.stdout).expect("valid JSON");
    assert_eq!(bad["ok"], false);
    assert_eq!(bad["errors"][0]["code"], "E_USAGE");

    // Duplicate & case-insensitive topics collapse in order
    let out_dup = Command::new(partup_bin())
        .args(["docs", "fillet", "FILLET", "edges", "--json"])
        .output()
        .expect("run partup docs dedup");
    assert!(out_dup.status.success());
    let dup: Value = serde_json::from_slice(&out_dup.stdout).expect("valid JSON");
    let dup_topics = dup["topics"].as_array().unwrap();
    assert_eq!(dup_topics.len(), 2);
    assert_eq!(dup_topics[0]["topic"], "fillet");
    assert_eq!(dup_topics[1]["topic"], "edges");

    // Over-limit batch (> 32 topics) fails cleanly with E_USAGE
    let mut too_many: Vec<&str> = vec!["docs"];
    too_many.extend(std::iter::repeat_n("fillet", 33));
    too_many.push("--json");
    let out_many = Command::new(partup_bin())
        .args(&too_many)
        .output()
        .expect("run partup docs >32");
    assert!(!out_many.status.success());
    let many_json: Value = serde_json::from_slice(&out_many.stdout).expect("valid JSON");
    assert_eq!(many_json["ok"], false);
    assert_eq!(many_json["errors"][0]["code"], "E_USAGE");
}

#[test]
fn mcp_crop_image_end_to_end_with_render_and_guards() {
    let dir = temp_dir("mcp-crop");
    let sheet_png = dir.join("sheet.png");
    let crop_out = dir.join("crop.png");

    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");
    let mut stdin = child.stdin.take().unwrap();
    let stdout = child.stdout.take().unwrap();
    let mut reader = BufReader::new(stdout);

    let send = |stdin: &mut std::process::ChildStdin, msg: &Value| {
        writeln!(stdin, "{msg}").unwrap();
        stdin.flush().unwrap();
    };
    let recv = |reader: &mut BufReader<std::process::ChildStdout>| -> Value {
        let mut line = String::new();
        let n = reader.read_line(&mut line).unwrap();
        assert!(n > 0, "unexpected EOF from partup mcp");
        serde_json::from_str(&line).expect("valid JSON-RPC line")
    };

    // 1. Render a real 2x2 sheet PNG via build_verify_render
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {
                "name": "build_verify_render",
                "arguments": {
                    "source": "partdown 2\npart \"Box\" {\n  sketch s on xy { a = rect(30, 20) }\n  b = extrude(s, 10)\n}\n",
                    "audit": false,
                    "renders": [{ "view": "sheet", "output": sheet_png.to_string_lossy(), "inline_base64": false }]
                }
            }
        }),
    );
    let r1 = recv(&mut reader);
    assert_eq!(r1["result"]["isError"], false, "r1: {r1}");
    assert!(sheet_png.exists());

    // 2. Crop top_right quadrant with grid_overlay + scale 2.0 -> inline PNG + metadata
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": {
                "name": "crop_image",
                "arguments": {
                    "path": sheet_png.to_string_lossy(),
                    "quadrant": "top_right",
                    "grid_overlay": true,
                    "scale": 2.0
                }
            }
        }),
    );
    let r2 = recv(&mut reader);
    assert_eq!(r2["result"]["isError"], false, "r2: {r2}");
    let content = r2["result"]["content"].as_array().unwrap();
    assert_eq!(content.len(), 2);
    assert_eq!(content[1]["type"], "image");
    assert_eq!(content[1]["mimeType"], "image/png");
    let png = base64::engine::general_purpose::STANDARD
        .decode(content[1]["data"].as_str().unwrap())
        .expect("valid base64 png");
    assert!(png.starts_with(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]));
    let meta: Value = serde_json::from_str(content[0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(meta["ok"], true);
    assert_eq!(meta["src_width"], 768);
    assert_eq!(meta["src_height"], 768);
    assert_eq!(meta["crop_px"], json!([384, 0, 768, 384]));
    assert_eq!(meta["out_width"], 768);
    assert_eq!(meta["out_height"], 768);
    assert_eq!(meta["grid_overlay"], true);

    // 3. Crop with box_norm + output file (and collision guard against overwriting source)
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "crop_image",
                "arguments": {
                    "path": sheet_png.to_string_lossy(),
                    "box_norm": [0.1, 0.2, 0.6, 0.7],
                    "output": crop_out.to_string_lossy()
                }
            }
        }),
    );
    let r3 = recv(&mut reader);
    assert_eq!(r3["result"]["isError"], false, "r3: {r3}");
    assert!(crop_out.exists());
    // inline_base64 defaults to false when output is set
    assert_eq!(r3["result"]["content"].as_array().unwrap().len(), 1);

    // 4. Reject conflicting selectors (box_norm + quadrant) and source collision
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "crop_image",
                "arguments": {
                    "path": sheet_png.to_string_lossy(),
                    "box_norm": [0.0, 0.0, 0.5, 0.5],
                    "quadrant": "center"
                }
            }
        }),
    );
    let r4 = recv(&mut reader);
    assert_eq!(r4["result"]["isError"], true);

    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "crop_image",
                "arguments": {
                    "path": sheet_png.to_string_lossy(),
                    "output": sheet_png.to_string_lossy(),
                    "force": true
                }
            }
        }),
    );
    let r5 = recv(&mut reader);
    assert_eq!(r5["result"]["isError"], true);

    // 5. Reject mutually exclusive docs topic + topics, empty topics, non-string topics, and >32 topics
    for (id, args) in [
        (6, json!({ "topic": "fillet", "topics": ["edges"] })),
        (7, json!({ "topics": [] })),
        (8, json!({ "topics": [123] })),
        (9, json!({ "topics": vec!["fillet"; 33] })),
    ] {
        send(
            &mut stdin,
            &json!({
                "jsonrpc": "2.0",
                "id": id,
                "method": "tools/call",
                "params": { "name": "docs", "arguments": args }
            }),
        );
        let resp = recv(&mut reader);
        assert_eq!(resp["result"]["isError"], true, "case {id}: {resp}");
    }

    // 6. Duplicate/case-insensitive MCP docs batch collapses cleanly
    send(
        &mut stdin,
        &json!({
            "jsonrpc": "2.0",
            "id": 10,
            "method": "tools/call",
            "params": { "name": "docs", "arguments": { "topics": ["fillet", "FILLET", "edges"] } }
        }),
    );
    let r10 = recv(&mut reader);
    assert_eq!(r10["result"]["isError"], false);
    let r10_payload: Value =
        serde_json::from_str(r10["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(r10_payload["topics"].as_array().unwrap().len(), 2);

    drop(stdin);
    assert!(child.wait().unwrap().success());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn session_crop_image_jsonl_inline_and_output() {
    let dir = temp_dir("session-crop");
    let src_png = dir.join("render.png");
    let out_png = dir.join("zoom.png");

    let mut child = Command::new(partup_bin())
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup session");
    let mut stdin = child.stdin.take().unwrap();
    let mut reader = BufReader::new(child.stdout.take().unwrap());

    let rpc = |stdin: &mut std::process::ChildStdin,
               reader: &mut BufReader<std::process::ChildStdout>,
               req: Value|
     -> Value {
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        let n = reader.read_line(&mut line).unwrap();
        assert!(n > 0, "unexpected EOF from partup session");
        serde_json::from_str(&line).expect("valid JSONL response")
    };

    // Render a source PNG via session
    let r1 = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 1,
            "op": "build_verify_render",
            "params": {
                "source": "partdown 2\npart \"Pin\" {\n  sketch s on xy { c = circle(d: 20) }\n  b = extrude(s, 10)\n}\n",
                "audit": false,
                "renders": [{ "view": "iso", "output": src_png.to_string_lossy(), "inline_base64": false }]
            }
        }),
    );
    assert_eq!(r1["ok"], true, "r1: {r1}");

    // Crop via session JSONL with inline base64
    let r2 = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 2,
            "op": "crop_image",
            "params": {
                "path": src_png.to_string_lossy(),
                "box_norm": [0.25, 0.25, 0.75, 0.75],
                "grid_overlay": true,
                "scale": 1.5
            }
        }),
    );
    assert_eq!(r2["ok"], true, "r2: {r2}");
    assert_eq!(r2["result"]["out_width"], 576);
    assert_eq!(r2["result"]["out_height"], 576);
    let inline = r2["result"]["inline_images"].as_array().unwrap();
    assert_eq!(inline.len(), 1);
    assert_eq!(inline[0]["label"], "crop_image");
    assert_eq!(inline[0]["mime_type"], "image/png");
    let decoded = base64::engine::general_purpose::STANDARD
        .decode(inline[0]["base64"].as_str().unwrap())
        .expect("valid base64 png");
    assert!(decoded.starts_with(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]));

    // Crop via session JSONL writing to disk
    let r3 = rpc(
        &mut stdin,
        &mut reader,
        json!({
            "id": 3,
            "op": "crop_image",
            "params": {
                "path": src_png.to_string_lossy(),
                "quadrant": "center",
                "output": out_png.to_string_lossy()
            }
        }),
    );
    assert_eq!(r3["ok"], true, "r3: {r3}");
    assert!(out_png.exists());
    assert!(r3["result"].get("inline_images").is_none());

    let _ = rpc(
        &mut stdin,
        &mut reader,
        json!({ "id": 4, "op": "shutdown" }),
    );
    drop(stdin);
    assert!(child.wait().unwrap().success());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn mcp_and_session_inspect_radius_area_sense_filters_and_validation() {
    let mut holes = String::new();
    for i in 0..10 {
        let x = -45 + i * 10;
        holes.push_str(&format!(
            "  h_{i} = hole(plate.top, at: [{x}, -20], d: 2)\n"
        ));
    }
    let src = format!(
        r#"partdown 2
part "FilterBlock" {{
  sketch s on xy {{ r = rect(120, 80) }}
  plate = extrude(s, 10)
{holes}  bore = hole(plate.top, at: [0, 20], d: 20)
  sketch boss_sk on plate.top {{ c = circle(d: 14, center: [35, 20]) }}
  boss = extrude(boss_sk, 6)
}}"#
    );

    // 1. Verify MCP tools/list exposes min_radius_mm, min_area_mm2, and sense on `inspect`,
    //    and exercise MCP inspect calls + E_USAGE rejections.
    let mut child = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup mcp");
    let mut stdin = child.stdin.take().unwrap();
    let mut reader = BufReader::new(child.stdout.take().unwrap());

    let mcp_rpc = |stdin: &mut std::process::ChildStdin,
                   reader: &mut BufReader<std::process::ChildStdout>,
                   req: Value|
     -> Value {
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        let n = reader.read_line(&mut line).unwrap();
        assert!(n > 0, "unexpected EOF from partup mcp");
        serde_json::from_str(&line).expect("valid MCP JSON line")
    };

    let list_resp = mcp_rpc(
        &mut stdin,
        &mut reader,
        json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/list", "params": {} }),
    );
    let tools = list_resp["result"]["tools"].as_array().unwrap();
    let inspect_tool = tools.iter().find(|t| t["name"] == "inspect").unwrap();
    let props = &inspect_tool["inputSchema"]["properties"];
    assert_eq!(props["min_radius_mm"]["type"], "number");
    assert_eq!(props["min_radius_mm"]["minimum"], 0);
    assert_eq!(props["min_area_mm2"]["type"], "number");
    assert_eq!(props["min_area_mm2"]["minimum"], 0);
    assert_eq!(props["sense"]["type"], "string");
    assert_eq!(props["sense"]["enum"], json!(["concave", "convex"]));

    // Default (omitting section flags) with min_radius_mm + sense omits planes/cavities and
    // returns only the R10 concave bore without truncation.
    let ok_bores = mcp_rpc(
        &mut stdin,
        &mut reader,
        json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": {
                "name": "inspect",
                "arguments": {
                    "source": src,
                    "min_radius_mm": 5.0,
                    "sense": "concave",
                    "compact": true
                }
            }
        }),
    );
    assert_eq!(ok_bores["result"]["isError"], false, "{ok_bores}");
    let bore_payload: Value =
        serde_json::from_str(ok_bores["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(bore_payload["ok"], true);
    assert_eq!(bore_payload["truncated"], false);
    assert!(bore_payload.get("planes").is_none());
    assert!(bore_payload.get("cavity_pairings").is_none());
    let cyls = bore_payload["cylinders"].as_array().unwrap();
    assert_eq!(cyls.len(), 1);
    assert!((cyls[0]["radius_mm"].as_f64().unwrap() - 10.0).abs() < 1e-4);
    assert_eq!(cyls[0]["sense"], "concave");

    // min_area_mm2 with explicit planes: true filters to top & bottom large faces.
    let ok_planes = mcp_rpc(
        &mut stdin,
        &mut reader,
        json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "inspect",
                "arguments": {
                    "source": src,
                    "planes": true,
                    "min_area_mm2": 5000.0,
                    "compact": true
                }
            }
        }),
    );
    assert_eq!(ok_planes["result"]["isError"], false, "{ok_planes}");
    let plane_payload: Value =
        serde_json::from_str(ok_planes["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(plane_payload["planes"].as_array().unwrap().len(), 2);

    // -0.0 normalization succeeds cleanly.
    let ok_neg_zero = mcp_rpc(
        &mut stdin,
        &mut reader,
        json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "inspect",
                "arguments": {
                    "source": src,
                    "cylinders": true,
                    "min_radius_mm": -0.0,
                    "min_area_mm2": -0.0,
                    "compact": true
                }
            }
        }),
    );
    assert_eq!(ok_neg_zero["result"]["isError"], false, "{ok_neg_zero}");
    let nz_payload: Value = serde_json::from_str(
        ok_neg_zero["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(nz_payload["cylinders_total"], 12);

    // Error cases all return E_USAGE.
    let bad_cases = [
        json!({ "source": src, "min_radius_mm": -1.0 }),
        json!({ "source": src, "min_area_mm2": -0.5 }),
        json!({ "source": src, "sense": "inward" }),
        json!({
            "source": src,
            "exact": true,
            "near": [0.0, 0.0, 0.0],
            "radius": 5.0,
            "min_radius_mm": 2.0
        }),
        json!({ "source": src, "planes": true, "sense": "concave" }),
        json!({ "source": src, "edges": true, "min_radius_mm": 5.0 }),
        json!({ "source": src, "edges": true, "min_area_mm2": 10.0 }),
    ];
    for (idx, args) in bad_cases.into_iter().enumerate() {
        let resp = mcp_rpc(
            &mut stdin,
            &mut reader,
            json!({
                "jsonrpc": "2.0",
                "id": 10 + idx,
                "method": "tools/call",
                "params": { "name": "inspect", "arguments": args }
            }),
        );
        assert_eq!(resp["result"]["isError"], true, "case {idx}: {resp}");
        let body: Value =
            serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        assert_eq!(body["errors"][0]["code"], "E_USAGE", "case {idx}: {body}");
    }

    drop(stdin);
    assert!(child.wait().unwrap().success());
}

#[test]
fn cli_inspect_filters_near_precedence_pose_and_shell_completions() {
    let dir = temp_dir("cli-inspect-309");

    let run_json = |args: &[&str], expected_code: i32| -> Value {
        let mut full: Vec<&str> = args.to_vec();
        full.push("--json");
        let out = Command::new(partup_bin())
            .current_dir(&dir)
            .args(&full)
            .output()
            .expect("run partup");
        assert_eq!(
            out.status.code(),
            Some(expected_code),
            "args={full:?}\nstdout={}\nstderr={}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        serde_json::from_slice(&out.stdout).expect("valid JSON")
    };

    // 1. 55 small R1 holes + 2 major bores (R12, R8) + R6 boss.
    let mut holes = String::new();
    for row in 0..5 {
        for col in 0..11 {
            let x = -50 + col * 10;
            let y = -40 + row * 10;
            holes.push_str(&format!(
                "  h_{row}_{col} = hole(plate.top, at: [{x}, {y}], d: 2)\n"
            ));
        }
    }
    let many_src = format!(
        r#"partdown 2
part "ManyHolesCli" {{
  sketch base on xy {{ r = rect(140, 120) }}
  plate = extrude(base, 12)
{holes}  bore_big = hole(plate.top, at: [-30, 35], d: 24)
  bore_med = hole(plate.top, at: [10, 35], d: 16)
  sketch boss_sk on plate.top {{ c = circle(d: 12, center: [45, 35]) }}
  boss = extrude(boss_sk, 8)
}}"#
    );
    fs::write(dir.join("many.part"), &many_src).unwrap();

    // Default (no --cylinders) with --min-radius 5 --sense concave omits planes/cavities
    // and never triggers false truncation.
    let def_filtered = run_json(
        &[
            "inspect",
            "many.part",
            "--min-radius",
            "5",
            "--sense",
            "concave",
            "--compact",
        ],
        0,
    );
    assert_eq!(def_filtered["truncated"], false);
    assert!(def_filtered.get("planes").is_none());
    assert!(def_filtered.get("cavity_pairings").is_none());
    let def_cyls = def_filtered["cylinders"].as_array().unwrap();
    assert_eq!(def_cyls.len(), 2);
    assert!((def_cyls[0]["radius_mm"].as_f64().unwrap() - 12.0).abs() < 1e-4);
    assert!((def_cyls[1]["radius_mm"].as_f64().unwrap() - 8.0).abs() < 1e-4);

    // --near ranks nearby R1 hole ahead of distant R12 bore; omitting --near ranks R12 first.
    let near_small = run_json(
        &[
            "inspect",
            "many.part",
            "--cylinders",
            "--near",
            "-50,-40,6",
            "--radius",
            "100",
            "--limit",
            "3",
            "--compact",
        ],
        0,
    );
    assert!(
        (near_small["cylinders"][0]["radius_mm"].as_f64().unwrap() - 1.0).abs() < 1e-4,
        "expected nearby R1 hole first when --near is set: {near_small}"
    );
    let no_near = run_json(
        &[
            "inspect",
            "many.part",
            "--cylinders",
            "--limit",
            "3",
            "--compact",
        ],
        0,
    );
    assert!((no_near["cylinders"][0]["radius_mm"].as_f64().unwrap() - 12.0).abs() < 1e-4);

    // -0.0 normalization succeeds cleanly.
    let nz = run_json(
        &[
            "inspect",
            "many.part",
            "--cylinders",
            "--min-radius",
            "-0.0",
            "--min-area",
            "-0.0",
            "--compact",
        ],
        0,
    );
    assert_eq!(nz["cylinders_total"], 58);

    // Incompatible explicit sections return exit 2 (E_USAGE).
    for args in [
        vec!["inspect", "many.part", "--planes", "--sense", "concave"],
        vec!["inspect", "many.part", "--edges", "--min-radius", "5"],
        vec!["inspect", "many.part", "--edges", "--min-area", "10"],
        vec!["inspect", "many.part", "--stacks", "--min-area", "10"],
        vec!["inspect", "many.part", "--cavities", "--min-radius", "5"],
    ] {
        let err = run_json(&args, 2);
        assert_eq!(err["errors"][0]["code"], "E_USAGE", "{args:?}: {err}");
    }

    // 2. Assembly (.asm) with --pose + --cylinders --min-radius --sense.
    fs::write(
        dir.join("block.part"),
        r#"partdown 2
part "SlideBlock" {
  sketch s on xy { r = rect(40, 30) }
  body = extrude(s, 10)
  main_bore = hole(body.top, at: [0, 0], d: 16)
  pin_a = hole(body.top, at: [-14, 0], d: 2)
  pin_b = hole(body.top, at: [14, 0], d: 2)
  frame mount = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    )
    .unwrap();
    fs::write(
        dir.join("slide.asm"),
        r#"partdown 2
assembly "Slide" {
  use lower = part("block.part")
  use upper = part("block.part")
  joint lift = prismatic(lower.mount, upper.base, limit: 0..30, at: 0)
  pose raised = [lift: 20]
}
"#,
    )
    .unwrap();
    let default_pose = run_json(
        &[
            "inspect",
            "slide.asm",
            "--cylinders",
            "--min-radius",
            "5",
            "--sense",
            "concave",
            "--compact",
        ],
        0,
    );
    let raised_pose = run_json(
        &[
            "inspect",
            "slide.asm",
            "--pose",
            "raised",
            "--cylinders",
            "--min-radius",
            "5",
            "--sense",
            "concave",
            "--compact",
        ],
        0,
    );
    let def_bores = default_pose["cylinders"].as_array().unwrap();
    let raised_bores = raised_pose["cylinders"].as_array().unwrap();
    assert_eq!(def_bores.len(), 2);
    assert_eq!(raised_bores.len(), 2);
    let max_z = |list: &[Value]| -> f64 {
        list.iter()
            .map(|c| c["center_mm"][2].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max)
    };
    assert!(
        (max_z(raised_bores) - max_z(def_bores) - 20.0).abs() < 1e-4,
        "expected +20 mm shift in --pose raised"
    );

    // 3. Shell completions for --sense across Bash/Zsh/Fish/PowerShell and Bash non-file guards.
    let bash = String::from_utf8(
        Command::new(partup_bin())
            .args(["completions", "bash"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(bash.contains("--limit|--out|"));
    assert!(bash.contains("--min-radius|--min-area|"));
    assert!(bash.contains("--explode|"));
    assert!(bash.contains("--sense)"));
    assert!(bash.contains("concave convex"));

    let zsh = String::from_utf8(
        Command::new(partup_bin())
            .args(["completions", "zsh"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(zsh.contains(":sense:(concave convex)"));

    let fish = String::from_utf8(
        Command::new(partup_bin())
            .args(["completions", "fish"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(fish.contains("-l sense -x -a 'concave convex'"));

    let ps = String::from_utf8(
        Command::new(partup_bin())
            .args(["completions", "powershell"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(ps.contains("$prev -eq '--sense'"));
    assert!(ps.contains("'concave', 'convex'"));

    if let Ok(bash_out) = Command::new("bash")
        .current_dir(&dir)
        .args([
            "-c",
            &format!(
                "shopt -u extglob\n{bash}\n\
                 COMP_WORDS=(partup inspect many.part --sense '')\nCOMP_CWORD=4\n_partup_completions\n\
                 printf 'SENSE:%s\\n' \"${{COMPREPLY[*]}}\"\n\
                 COMP_WORDS=(partup inspect many.part --min-radius '')\nCOMP_CWORD=4\n_partup_completions\n\
                 printf 'MINR:%s\\n' \"${{COMPREPLY[*]}}\"\n\
                 COMP_WORDS=(partup inspect many.part --min-area '')\nCOMP_CWORD=4\n_partup_completions\n\
                 printf 'MINA:%s\\n' \"${{COMPREPLY[*]}}\"\n\
                 COMP_WORDS=(partup render many.part --explode '')\nCOMP_CWORD=4\n_partup_completions\n\
                 printf 'EXPLODE:%s\\n' \"${{COMPREPLY[*]}}\""
            ),
        ])
        .output()
    {
        assert!(bash_out.status.success(), "{bash_out:?}");
        let out = String::from_utf8(bash_out.stdout).unwrap();
        assert!(out.contains("SENSE:concave convex"), "{out}");
        assert!(out.contains("MINR:\n"), "{out}");
        assert!(out.contains("MINA:\n"), "{out}");
        assert!(out.contains("EXPLODE:\n"), "{out}");
    }

    let _ = fs::remove_dir_all(&dir);
}
