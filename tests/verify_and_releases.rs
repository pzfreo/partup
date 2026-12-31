//! Clean-room regression tests for:
//! - #307: `build --verify` built-solid manifoldness + topology parity and outer-shell vs void counting.
//! - #308: `tools/extract_changelog.py` and `.github/workflows/wheels.yml` GitHub Release automation.

use partup::{AuditOptions, AuditSeverity, compile, load_step, parse};
use serde_json::{Value, json};
use std::{
    fs,
    io::{BufRead, BufReader, ErrorKind, Write},
    path::{Path, PathBuf},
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
    let dir = base.join(format!("partup-307-308-{tag}-{}-{n}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

const EDGE_TOUCH_PART: &str = r#"partdown 2
part "EdgeTouch" {
  sketch a on xy { r = rect(10, 10) }
  one = extrude(a, 10)
  sketch b on xy { r = move(rect(10, 10), by: [10, 10]) }
  two = extrude(b, 10)
}
"#;

const VERTEX_TOUCH_PART: &str = r#"partdown 2
part "VertexTouch" {
  sketch a on xy { r = rect(10, 10) }
  one = extrude(a, 10)
  sketch b on one.top { r = move(rect(10, 10), by: [10, 10]) }
  two = extrude(b, 10)
}
"#;

const DISJOINT_PART: &str = r#"partdown 2
part "Disjoint" {
  sketch a on xy { r = rect(10, 10) }
  one = extrude(a, 10)
  sketch b on xy { r = move(rect(10, 10), by: [25, 0]) }
  two = extrude(b, 10)
}
"#;

const HOLLOW_PART: &str = r#"partdown 2
part "Hollow" {
  sketch s on xy { r = rect(14, 12) }
  stock = extrude(s, 10)
  c = shell(wall: 2)
}
"#;

#[test]
fn issue307_edge_touch_topology_audit_build_verify_and_session() {
    // 1. Library level: exterior touching boxes report 2 solids, 0 voids, and fail audit + verify.
    let compiled = compile(&parse(EDGE_TOUCH_PART).unwrap(), &Default::default()).unwrap();
    assert_eq!(compiled.model().measurements().solids, 2);
    let topo = compiled.topology();
    assert_eq!(topo.solids, 2);
    assert_eq!(topo.voids, 0);
    assert_eq!(topo.shells, 2);
    assert_eq!(topo.per_solid.len(), 2);
    assert!(topo.per_solid.iter().all(|s| s.voids == 0 && s.faces == 6));

    let audit = compiled.audit(&AuditOptions::default());
    assert!(!audit.passed);
    assert!(!audit.solid_valid);
    assert_eq!(audit.solids, 2);
    assert_eq!(audit.topology.solids, 2);
    assert_eq!(audit.topology.voids, 0);
    assert!(
        audit
            .warnings
            .iter()
            .any(|w| w.code == "non_manifold_mesh_edges" && w.severity == AuditSeverity::Error),
        "expected non_manifold_mesh_edges error, got: {:?}",
        audit.warnings
    );
    assert!(
        audit
            .warnings
            .iter()
            .any(|w| w.code == "non_manifold_mesh_vertices" && w.severity == AuditSeverity::Error),
        "expected non_manifold_mesh_vertices error, got: {:?}",
        audit.warnings
    );

    let step = compiled.export_step().unwrap();
    let (clean, rt_rep, _) = compiled.verify_step_roundtrip(step.as_bytes()).unwrap();
    assert!(
        !clean,
        "non-manifold EdgeTouch must fail verify_step_roundtrip"
    );
    assert!(!rt_rep.solid_valid);
    assert!(!rt_rep.passed);
    assert!(
        rt_rep
            .warnings
            .iter()
            .any(|w| w.code == "non_manifold_mesh_edges" && w.severity == AuditSeverity::Error),
        "expected non_manifold_mesh_edges in verify_step_roundtrip report: {:?}",
        rt_rep.warnings
    );

    // 2. CLI: info, audit, and build --verify with atomic rollback.
    let dir = temp_dir("edge-touch");
    let part_path = dir.join("touch.part");
    let step_path = dir.join("touch.step");
    fs::write(&part_path, EDGE_TOUCH_PART).unwrap();

    let info_out = Command::new(partup_bin())
        .args(["info", part_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(info_out.status.success(), "info failed: {:?}", info_out);
    let info_json: Value = serde_json::from_slice(&info_out.stdout).unwrap();
    assert_eq!(info_json["solids"], 2);
    assert_eq!(info_json["topology"]["solids"], 2);
    assert_eq!(info_json["topology"]["voids"], 0);

    let audit_out = Command::new(partup_bin())
        .args(["audit", part_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    let audit_json: Value = serde_json::from_slice(&audit_out.stdout).unwrap();
    assert_eq!(audit_json["passed"], false);
    assert_eq!(audit_json["solid_valid"], false);
    assert_eq!(audit_json["solids"], 2);
    assert_eq!(audit_json["topology"]["solids"], 2);
    assert_eq!(audit_json["topology"]["voids"], 0);

    let build_out = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            step_path.to_str().unwrap(),
            "--verify",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        !build_out.status.success(),
        "build --verify must exit non-zero on non-manifold EdgeTouch: {}",
        String::from_utf8_lossy(&build_out.stdout)
    );
    assert!(
        !step_path.exists(),
        "build --verify must roll back output file on failure"
    );
    let build_json: Value = serde_json::from_slice(&build_out.stdout).unwrap();
    assert_eq!(build_json["ok"], false);
    assert_eq!(build_json["valid_step"], false);
    assert_eq!(build_json["solids"], 2);
    assert_eq!(build_json["topology"]["solids"], 2);
    assert_eq!(build_json["topology"]["voids"], 0);
    assert_eq!(build_json["audit"]["passed"], false);
    assert_eq!(build_json["audit"]["solid_valid"], false);
    let errs = build_json["errors"].as_array().unwrap();
    assert!(
        errs.iter().any(|e| {
            e["code"] == "E_VERIFY"
                && e["message"]
                    .as_str()
                    .is_some_and(|m| m.contains("non_manifold_mesh_edges"))
        }),
        "expected E_VERIFY non_manifold_mesh_edges error: {errs:?}"
    );

    // 3. Session `build_verify_render` with `verify_step: true` also fails and rolls back output.
    let session_step = dir.join("session_touch.step");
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
    let req = json!({
        "id": 1,
        "op": "build_verify_render",
        "params": {
            "source": EDGE_TOUCH_PART,
            "output_step": session_step.to_str().unwrap(),
            "verify_step": true,
            "audit": false
        }
    });
    writeln!(stdin, "{req}").unwrap();
    stdin.flush().unwrap();
    let mut line = String::new();
    reader.read_line(&mut line).unwrap();
    drop(stdin);
    assert!(child.wait().unwrap().success());
    let resp: Value = serde_json::from_str(&line).expect("valid session JSONL response");
    assert_eq!(resp["ok"], false, "session reply: {resp}");
    assert_eq!(resp["result"]["valid_step"], false);
    assert_eq!(resp["result"]["solids"], 2);
    assert_eq!(resp["result"]["topology"]["solids"], 2);
    assert_eq!(resp["result"]["topology"]["voids"], 0);
    assert!(
        !session_step.exists(),
        "session build_verify_render must roll back output_step when verify_step fails"
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn issue307_vertex_touch_topology_and_build_verify() {
    let compiled = compile(&parse(VERTEX_TOUCH_PART).unwrap(), &Default::default()).unwrap();
    assert_eq!(compiled.model().measurements().solids, 2);
    let topo = compiled.topology();
    assert_eq!(topo.solids, 2);
    assert_eq!(topo.voids, 0);
    assert_eq!(topo.shells, 2);

    let audit = compiled.audit(&AuditOptions::default());
    assert!(!audit.passed);
    assert!(!audit.solid_valid);
    assert!(
        audit
            .warnings
            .iter()
            .any(|w| w.code == "non_manifold_mesh_vertices" && w.severity == AuditSeverity::Error),
        "expected non_manifold_mesh_vertices error, got: {:?}",
        audit.warnings
    );

    let step = compiled.export_step().unwrap();
    let (clean, rt_rep, _) = compiled.verify_step_roundtrip(step.as_bytes()).unwrap();
    assert!(
        !clean,
        "vertex-touching boxes must fail verify_step_roundtrip"
    );
    assert!(!rt_rep.solid_valid);
    assert!(
        rt_rep
            .warnings
            .iter()
            .any(|w| w.code == "non_manifold_mesh_vertices" && w.severity == AuditSeverity::Error),
        "expected non_manifold_mesh_vertices in verify report: {:?}",
        rt_rep.warnings
    );

    let dir = temp_dir("vertex-touch");
    let part_path = dir.join("vertex.part");
    let step_path = dir.join("vertex.step");
    fs::write(&part_path, VERTEX_TOUCH_PART).unwrap();
    let out = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            step_path.to_str().unwrap(),
            "--verify",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(!step_path.exists());
    let j: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(j["ok"], false);
    assert_eq!(j["valid_step"], false);
    assert_eq!(j["solids"], 2);
    assert_eq!(j["topology"]["voids"], 0);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn issue307_disjoint_boxes_count_two_solids_zero_voids() {
    let compiled = compile(&parse(DISJOINT_PART).unwrap(), &Default::default()).unwrap();
    assert_eq!(compiled.model().measurements().solids, 2);
    let topo = compiled.topology();
    assert_eq!(topo.solids, 2);
    assert_eq!(topo.voids, 0);
    assert_eq!(topo.shells, 2);
    assert_eq!(topo.per_solid.len(), 2);

    let default_audit = compiled.audit(&AuditOptions::default());
    assert!(default_audit.solid_valid);
    assert_eq!(default_audit.solids, 2);
    assert_eq!(default_audit.topology.voids, 0);
    assert!(
        default_audit
            .warnings
            .iter()
            .any(|w| w.code == "disconnected_solids")
    );

    let multi_audit = compiled.audit(&AuditOptions {
        max_solids: Some(2),
        ..AuditOptions::default()
    });
    assert!(multi_audit.passed, "warnings: {:?}", multi_audit.warnings);

    let step = compiled.export_step().unwrap();
    let (clean, rt_rep, _) = compiled.verify_step_roundtrip(step.as_bytes()).unwrap();
    assert!(
        clean,
        "disjoint valid solids must pass verify_step_roundtrip: {:?}",
        rt_rep.warnings
    );
    assert!(rt_rep.solid_valid);
    assert_eq!(rt_rep.topology.solids, 2);
    assert_eq!(rt_rep.topology.voids, 0);
}

#[test]
fn issue307_true_enclosed_void_brep_with_voids_and_topology_drift() {
    let hollow = compile(&parse(HOLLOW_PART).unwrap(), &Default::default()).unwrap();
    assert_eq!(hollow.model().measurements().solids, 1);
    let topo = hollow.topology();
    assert_eq!(topo.solids, 1);
    assert_eq!(topo.voids, 1);
    assert_eq!(topo.shells, 2);

    // Exported AP214 STEP encodes the enclosed cavity as BREP_WITH_VOIDS.
    let hollow_step = hollow.export_step().unwrap();
    assert!(
        hollow_step.contains("BREP_WITH_VOIDS"),
        "expected AP214 BREP_WITH_VOIDS entity in hollow STEP"
    );
    assert!(
        hollow_step.contains("ORIENTED_CLOSED_SHELL"),
        "expected ORIENTED_CLOSED_SHELL void entity in hollow STEP"
    );

    // Loading the AP214 BREP_WITH_VOIDS STEP fixture preserves 1 solid, 1 void.
    let loaded = load_step(hollow_step.as_bytes(), "HollowFixture").unwrap();
    assert_eq!(loaded.measurements().solids, 1);
    let loaded_topo = loaded.topology();
    assert_eq!(loaded_topo.solids, 1);
    assert_eq!(loaded_topo.voids, 1);
    assert_eq!(loaded_topo.shells, 2);

    // Round-trip verification preserves (solids: 1, voids: 1).
    let (clean, rt_rep, _) = hollow
        .verify_step_roundtrip(hollow_step.as_bytes())
        .unwrap();
    assert!(
        clean,
        "hollow BREP_WITH_VOIDS must pass verify_step_roundtrip: {:?}",
        rt_rep.warnings
    );
    assert!(rt_rep.solid_valid);
    assert_eq!(rt_rep.topology.solids, 1);
    assert_eq!(rt_rep.topology.voids, 1);

    // Topology drift guard: if STEP read-back loses the void (1 solid, 0 voids vs built 1 solid, 1 void),
    // verify_step_roundtrip must fail with `step_topology_drift`.
    let plain_box = compile(
        &parse(
            r#"partdown 2 part "PlainBox" {
                sketch s on xy { r = rect(14, 12) }
                stock = extrude(s, 10)
            }"#,
        )
        .unwrap(),
        &Default::default(),
    )
    .unwrap();
    let plain_step = plain_box.export_step().unwrap();
    let (drift_clean, drift_rep, _) = hollow.verify_step_roundtrip(plain_step.as_bytes()).unwrap();
    assert!(
        !drift_clean,
        "topology drift must fail verify_step_roundtrip"
    );
    assert!(!drift_rep.solid_valid);
    assert!(!drift_rep.passed);
    assert!(
        drift_rep
            .warnings
            .iter()
            .any(|w| w.code == "step_topology_drift" && w.severity == AuditSeverity::Error),
        "expected step_topology_drift error, got: {:?}",
        drift_rep.warnings
    );
}

#[test]
fn issue308_extract_changelog_script_and_workflow() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let script = manifest_dir.join("tools/extract_changelog.py");
    let changelog = manifest_dir.join("CHANGELOG.md");
    assert!(script.is_file(), "missing {}", script.display());
    assert!(changelog.is_file(), "missing {}", changelog.display());

    // Verify workflow structure for #308.
    let workflow = fs::read_to_string(manifest_dir.join(".github/workflows/wheels.yml")).unwrap();
    assert!(
        !workflow.contains("\n  release:\n"),
        "wheels.yml must not trigger on published releases (prevents duplicate run)"
    );
    assert!(workflow.contains("github-release:"));
    assert!(workflow.contains("contents: write"));
    assert!(workflow.contains("tools/extract_changelog.py"));
    assert!(workflow.contains("gh release create"));
    assert!(workflow.contains("--draft=false"));
    // Fail-fast CHANGELOG.md check must run in build jobs before `publish-pypi` can upload.
    let publish_idx = workflow
        .find("\n  publish-pypi:\n")
        .expect("publish-pypi job in wheels.yml");
    let before_publish = &workflow[..publish_idx];
    assert!(
        before_publish.matches("tools/extract_changelog.py").count() >= 2,
        "wheel and sdist must both validate CHANGELOG.md before publish-pypi"
    );
    assert!(
        !before_publish.contains("> /dev/null"),
        "cross-platform wheel/sdist changelog check must not rely on POSIX /dev/null redirection"
    );

    // Run python3 extractor tests; skip gracefully only if python3 is not installed.
    let run_py = |args: &[&str]| -> Option<std::process::Output> {
        match Command::new("python3")
            .arg(&script)
            .args(args)
            .current_dir(manifest_dir)
            .output()
        {
            Ok(out) => Some(out),
            Err(e) if e.kind() == ErrorKind::NotFound => None,
            Err(e) => panic!("failed to spawn python3: {e}"),
        }
    };

    let Some(out_v) = run_py(&["v0.2.30"]) else {
        eprintln!("skipping python3 extract_changelog.py test (python3 not on PATH)");
        return;
    };
    assert!(
        out_v.status.success(),
        "extract_changelog.py v0.2.30 failed: {}",
        String::from_utf8_lossy(&out_v.stderr)
    );
    let notes_v = String::from_utf8(out_v.stdout).unwrap();
    assert!(notes_v.contains("multi-pose activation"));
    assert!(notes_v.contains("#309"));
    assert!(notes_v.contains("#320"));
    assert!(
        !notes_v.contains("## 0.2.29"),
        "notes must stop before the next version heading"
    );
    assert!(
        !notes_v.contains("direct binary and ASCII STL mesh export"),
        "notes must not include 0.2.29 content"
    );

    // Without leading 'v' produces identical output.
    let out_plain = run_py(&["0.2.30", changelog.to_str().unwrap()]).unwrap();
    assert!(out_plain.status.success());
    assert_eq!(String::from_utf8(out_plain.stdout).unwrap(), notes_v);

    // Prefix disambiguation: v0.2.3 must match 0.2.3, not 0.2.30.
    let out_023 = run_py(&["v0.2.3"]).unwrap();
    assert!(out_023.status.success());
    let notes_023 = String::from_utf8(out_023.stdout).unwrap();
    assert!(!notes_023.contains("#320"));

    // Missing version fails with non-zero exit and diagnostic stderr.
    let out_missing = run_py(&["v99.99.99"]).unwrap();
    assert!(!out_missing.status.success());
    let stderr_missing = String::from_utf8_lossy(&out_missing.stderr);
    assert!(
        stderr_missing.contains("99.99.99"),
        "expected missing version in stderr, got: {stderr_missing}"
    );

    // Empty section fails with non-zero exit.
    let dir = temp_dir("changelog-empty");
    let empty_cl = dir.join("CHANGELOG.md");
    fs::write(
        &empty_cl,
        "# Releases\n\n## 1.0.0\n\n## 0.9.0\n\n- Something\n",
    )
    .unwrap();
    let out_empty = run_py(&["v1.0.0", empty_cl.to_str().unwrap()]).unwrap();
    assert!(!out_empty.status.success());
    assert!(
        String::from_utf8_lossy(&out_empty.stderr).contains("empty"),
        "expected empty section error"
    );
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn issue307_assembly_verify_passes_flush_prototypes_and_rejects_non_manifold_component() {
    let dir = temp_dir("asm-verify");

    // 1. Hierarchical AP214 assembly with flush-mated deduplicated prototype (`copies: 2`)
    //    must pass `build --verify` cleanly with matching solid/void counts (3 solids, 0 voids).
    fs::write(
        dir.join("base.part"),
        r#"partdown 2
part "Base" {
  sketch s on xy { r = rect(40, 20) }
  body = extrude(s, 6)
  bores = hole(body.top, at: [[-10, 0], [10, 0]], d: 4)
  frame mounts = axis(bores, at: body.top)
  frame anchor = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    )
    .unwrap();
    fs::write(
        dir.join("peg.part"),
        r#"partdown 2
part "Peg" {
  sketch s on xy { r = rect(8, 8) }
  body = extrude(s, 10)
  frame bottom = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    )
    .unwrap();
    let good_asm = dir.join("flush_mate.asm");
    let good_step = dir.join("flush_mate.step");
    fs::write(
        &good_asm,
        r#"partdown 2
assembly "FlushMate" {
  use base = part("base.part")
  use pegs = part("peg.part", copies: 2)

  joint g0 = fixed(world, base.anchor, same_way: true)
  joint j_pegs = fixed(base.mounts, pegs.bottom, same_way: true)
}
"#,
    )
    .unwrap();

    let good_out = Command::new(partup_bin())
        .args([
            "build",
            good_asm.to_str().unwrap(),
            "-o",
            good_step.to_str().unwrap(),
            "--verify",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        good_out.status.success(),
        "flush-mated hierarchical .asm must pass build --verify: {}",
        String::from_utf8_lossy(&good_out.stdout)
    );
    assert!(
        good_step.is_file(),
        "verified assembly STEP must be written"
    );
    let good_step_text = fs::read_to_string(&good_step).unwrap();
    assert!(
        good_step_text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE("),
        "expected hierarchical AP214 STEP assembly output"
    );
    let good_json: Value = serde_json::from_slice(&good_out.stdout).unwrap();
    assert_eq!(good_json["ok"], true);
    assert_eq!(good_json["valid_step"], true);
    assert_eq!(good_json["solids"], 3);
    assert_eq!(good_json["topology"]["solids"], 3);
    assert_eq!(good_json["topology"]["voids"], 0);

    // 2. An assembly containing a non-manifold EdgeTouch component must fail `build --verify`
    //    and roll back its output file.
    fs::write(dir.join("touch.part"), EDGE_TOUCH_PART).unwrap();
    let bad_asm = dir.join("bad_mate.asm");
    let bad_step = dir.join("bad_mate.step");
    fs::write(
        &bad_asm,
        r#"partdown 2
assembly "BadMate" {
  use bad = part("touch.part")
}
"#,
    )
    .unwrap();
    let bad_out = Command::new(partup_bin())
        .args([
            "build",
            bad_asm.to_str().unwrap(),
            "-o",
            bad_step.to_str().unwrap(),
            "--verify",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        !bad_out.status.success(),
        "assembly containing non-manifold EdgeTouch must fail build --verify: {}",
        String::from_utf8_lossy(&bad_out.stdout)
    );
    assert!(
        !bad_step.exists(),
        "failed assembly build --verify must roll back output file"
    );
    let bad_json: Value = serde_json::from_slice(&bad_out.stdout).unwrap();
    assert_eq!(bad_json["ok"], false);
    assert_eq!(bad_json["valid_step"], false);
    assert_eq!(bad_json["solids"], 2);
    assert_eq!(bad_json["topology"]["voids"], 0);
    let errs = bad_json["errors"].as_array().unwrap();
    assert!(
        errs.iter().any(|e| {
            e["code"] == "E_VERIFY"
                && e["message"]
                    .as_str()
                    .is_some_and(|m| m.contains("non_manifold_mesh_edges"))
        }),
        "expected E_VERIFY non_manifold_mesh_edges error in assembly verify: {errs:?}"
    );

    let _ = fs::remove_dir_all(&dir);
}
