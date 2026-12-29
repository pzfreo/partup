mod common;
use common::TempDir;
use serde_json::Value;
use std::{
    fs,
    io::{BufRead, BufReader},
    process::{Command, Stdio},
    sync::mpsc,
    thread,
    time::Duration,
};

fn partup_bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_partup"))
}

#[test]
fn grouped_help_and_no_color_piped() {
    let out = partup_bin().arg("--help").output().unwrap();
    assert!(out.status.success());
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(stdout.contains("Author & Build"));
    assert!(stdout.contains("Inspect & Verify"));
    assert!(stdout.contains("Agents & Automation"));
    assert!(stdout.contains("Reference & Shell"));
    assert!(stdout.contains("completions"));
    assert!(stdout.contains("new"));
    assert!(stdout.contains("--watch"));
    assert!(
        !stdout.contains("\x1b["),
        "piped --help must not contain ANSI escapes"
    );
}

#[test]
fn shell_completions_all_shells_and_typo_hint() {
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let out = partup_bin().args(["completions", shell]).output().unwrap();
        assert!(out.status.success(), "{shell} failed: {out:?}");
        let script = String::from_utf8(out.stdout).unwrap();
        assert!(script.contains("__complete-params"), "{shell}");
        assert!(script.contains("build"), "{shell}");
        assert!(script.contains("new"), "{shell}");
        assert!(script.contains("jig"), "{shell}");
        assert!(script.contains("cheatsheet"), "{shell}");
        assert!(script.contains("iso-bottom"), "{shell}");
    }

    let bad = partup_bin().args(["completions", "fsh"]).output().unwrap();
    assert_eq!(bad.status.code(), Some(2));
    let stderr = String::from_utf8(bad.stderr).unwrap();
    assert!(
        stderr.contains("did you mean 'fish'?"),
        "expected typo hint in stderr: {stderr}"
    );
}

#[test]
fn dynamic_param_completion_part_asm_and_broken_inputs() {
    let d = TempDir::new("cli-ux-params");
    d.write(
        "jig.part",
        r#"partdown 2
part "Drilling jig" {
    param pitch: length = 20 in 16..30 "Hole pitch"
    param depth: length = 6 in 5..40 "Depth"
    sketch s on xy { a = rect(pitch + 14, 18) }
    plate = extrude(s, depth)
}
"#,
    );

    let full = partup_bin()
        .current_dir(d.path())
        .args(["__complete-params", "jig.part"])
        .output()
        .unwrap();
    assert!(full.status.success());
    assert!(full.stderr.is_empty());
    let stdout = String::from_utf8(full.stdout).unwrap();
    assert!(stdout.contains("pitch=\t"), "stdout: {stdout}");
    assert!(stdout.contains("16..30"), "stdout: {stdout}");
    assert!(stdout.contains("Hole pitch"), "stdout: {stdout}");
    assert!(stdout.contains("depth=\t"), "stdout: {stdout}");

    let names_only = partup_bin()
        .current_dir(d.path())
        .args(["__complete-params", "jig.part", "--names-only"])
        .output()
        .unwrap();
    assert!(names_only.status.success());
    let names: Vec<&str> = std::str::from_utf8(&names_only.stdout)
        .unwrap()
        .lines()
        .collect();
    assert_eq!(names, vec!["pitch=", "depth="]);

    // Missing or syntax-broken files must exit 0 silently so shell completion never breaks.
    d.write("broken.part", "partdown 2\npart \"Half\" {\n  param x =");
    for file in ["broken.part", "does_not_exist.part"] {
        let out = partup_bin()
            .current_dir(d.path())
            .args(["__complete-params", file])
            .output()
            .unwrap();
        assert!(out.status.success(), "{file} should exit 0");
        assert!(out.stdout.is_empty());
        assert!(out.stderr.is_empty());
    }
}

#[test]
fn did_you_mean_typo_suggestions_across_cli() {
    let d = TempDir::new("cli-ux-typos");
    d.write(
        "jig.part",
        r#"partdown 2
part "Jig" {
    param pitch: length = 20 in 16..30
    sketch s on xy { a = rect(pitch, 12) }
    b = extrude(s, 6)
}
"#,
    );

    // Unknown subcommand.
    let out = partup_bin().arg("biuld").output().unwrap();
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8(out.stderr).unwrap();
    assert!(stderr.contains("did you mean 'build'?"), "{stderr}");

    // Unknown flag on subcommand.
    let out = partup_bin()
        .current_dir(d.path())
        .args(["render", "jig.part", "--vew", "iso"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8(out.stderr).unwrap();
    assert!(stderr.contains("did you mean '--view'?"), "{stderr}");

    // Unknown example name.
    let out = partup_bin().args(["example", "jgi"]).output().unwrap();
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8(out.stderr).unwrap();
    assert!(stderr.contains("did you mean 'jig'?"), "{stderr}");

    // Unknown docs topic.
    let out = partup_bin().args(["docs", "fillt"]).output().unwrap();
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8(out.stderr).unwrap();
    assert!(stderr.contains("did you mean 'fillet'?"), "{stderr}");

    // Unknown --set parameter name.
    let out = partup_bin()
        .current_dir(d.path())
        .args(["check", "jig.part", "--set", "pich=24"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(1));
    let stderr = String::from_utf8(out.stderr).unwrap();
    assert!(stderr.contains("unknown parameter pich"), "{stderr}");
    assert!(stderr.contains("did you mean 'pitch'?"), "{stderr}");
}

#[test]
fn source_snippet_caret_and_color_env_controls() {
    let d = TempDir::new("cli-ux-snippet");
    d.write(
        "bad.part",
        "partdown 2\npart \"Broken\" {\n  first = wobble(1)\n}\n",
    );

    let plain = partup_bin()
        .current_dir(d.path())
        .args(["check", "bad.part"])
        .env("NO_COLOR", "1")
        .env("CLICOLOR_FORCE", "1")
        .output()
        .unwrap();
    assert_eq!(plain.status.code(), Some(1));
    let stderr = String::from_utf8(plain.stderr).unwrap();
    assert!(stderr.contains("error: bad.part:3:11:"), "{stderr}");
    assert!(stderr.contains("  3 |   first = wobble(1)"), "{stderr}");
    assert!(stderr.contains("    |           ^"), "{stderr}");
    assert!(stderr.contains("hint:"), "{stderr}");
    assert!(
        !stderr.contains("\x1b["),
        "NO_COLOR=1 must override CLICOLOR_FORCE: {stderr}"
    );

    let colored = partup_bin()
        .current_dir(d.path())
        .args(["check", "bad.part"])
        .env_remove("NO_COLOR")
        .env("CLICOLOR_FORCE", "1")
        .output()
        .unwrap();
    assert_eq!(colored.status.code(), Some(1));
    let cstderr = String::from_utf8(colored.stderr).unwrap();
    assert!(
        cstderr.contains("\x1b["),
        "CLICOLOR_FORCE=1 should emit ANSI styling: {cstderr}"
    );
}

#[test]
fn new_scaffolds_v2_v3_and_examples_safely() {
    let d = TempDir::new("cli-ux-new");

    // Default Partdown 2 starter.
    let out = partup_bin()
        .current_dir(d.path())
        .args(["new", "my_bracket.part"])
        .output()
        .unwrap();
    assert!(out.status.success(), "{out:?}");
    let src = fs::read_to_string(d.join("my_bracket.part")).unwrap();
    assert!(src.contains("partdown 2"));
    assert!(src.contains("part \"My bracket\""));

    let check = partup_bin()
        .current_dir(d.path())
        .args(["check", "my_bracket.part"])
        .output()
        .unwrap();
    assert!(check.status.success(), "{check:?}");

    // Refuses overwrite without --force.
    fs::write(d.join("my_bracket.part"), "keep").unwrap();
    let refuse = partup_bin()
        .current_dir(d.path())
        .args(["new", "my_bracket.part"])
        .output()
        .unwrap();
    assert_eq!(refuse.status.code(), Some(1));
    assert_eq!(
        fs::read_to_string(d.join("my_bracket.part")).unwrap(),
        "keep"
    );

    // Overwrites with --force and --v3.
    let v3 = partup_bin()
        .current_dir(d.path())
        .args(["new", "my_bracket.part", "--v3", "--force"])
        .output()
        .unwrap();
    assert!(v3.status.success(), "{v3:?}");
    let v3_src = fs::read_to_string(d.join("my_bracket.part")).unwrap();
    assert!(v3_src.contains("partdown 3"));
    let check_v3 = partup_bin()
        .current_dir(d.path())
        .args(["check", "my_bracket.part"])
        .output()
        .unwrap();
    assert!(check_v3.status.success(), "{check_v3:?}");

    // --from example.
    let from_ex = partup_bin()
        .current_dir(d.path())
        .args(["new", "copied.part", "--from", "jig"])
        .output()
        .unwrap();
    assert!(from_ex.status.success(), "{from_ex:?}");
    let copied = fs::read_to_string(d.join("copied.part")).unwrap();
    assert!(copied.contains("param pitch"));

    // Rejects --v3 combined with --from.
    let conflict = partup_bin()
        .current_dir(d.path())
        .args(["new", "bad.part", "--v3", "--from", "jig"])
        .output()
        .unwrap();
    assert_eq!(conflict.status.code(), Some(2));
}

#[test]
fn watch_mode_rebuilds_incrementally_and_recovers_from_errors() {
    let d = TempDir::new("cli-ux-watch");
    d.write(
        "live.part",
        r#"partdown 2
part "Live" {
    sketch s on xy { a = rect(20, 12) }
    body = extrude(s, 6)
    f = fillet(edges(body.top), 1)
}
"#,
    );

    let mut child = partup_bin()
        .current_dir(d.path())
        .args(["build", "live.part", "--watch", "--json"])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();

    let stdout = child.stdout.take().unwrap();
    let (tx, rx) = mpsc::channel::<String>();
    thread::spawn(move || {
        let reader = BufReader::new(stdout);
        for line in reader.lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });

    let next_json = |label: &str| -> Value {
        let line = rx
            .recv_timeout(Duration::from_secs(15))
            .unwrap_or_else(|e| panic!("timed out waiting for watch event ({label}): {e}"));
        serde_json::from_str(&line)
            .unwrap_or_else(|e| panic!("invalid JSON watch line ({label}): {e}\n{line}"))
    };

    // Cycle 1: initial build writes live.step.
    let ev1 = next_json("initial");
    assert_eq!(ev1["event"], "rebuild");
    assert_eq!(ev1["cycle"], 1);
    assert_eq!(ev1["ok"], true);
    let step1 = fs::read_to_string(d.join("live.step")).unwrap();
    assert!(step1.starts_with("ISO-10303-21"));

    // Cycle 2: edit trailing fillet radius -> incremental cache should reuse prefix step(s)!
    d.write(
        "live.part",
        r#"partdown 2
part "Live" {
    sketch s on xy { a = rect(20, 12) }
    body = extrude(s, 6)
    f = fillet(edges(body.top), 1.5)
}
"#,
    );
    let ev2 = next_json("incremental edit");
    assert_eq!(ev2["cycle"], 2);
    assert_eq!(ev2["ok"], true);
    assert!(
        ev2["reused_steps"].as_u64().unwrap_or(0) >= 1,
        "expected incremental cache reuse on trailing fillet edit: {ev2}"
    );
    let step2 = fs::read_to_string(d.join("live.step")).unwrap();
    assert_ne!(step1, step2, "expected updated STEP output on rebuild");

    // Cycle 3: syntax error emits ok=false and keeps watching.
    d.write(
        "live.part",
        "partdown 2\npart \"Live\" {\n  bad = oops(1)\n}\n",
    );
    let ev3 = next_json("broken edit");
    assert_eq!(ev3["cycle"], 3);
    assert_eq!(ev3["ok"], false);
    assert!(!ev3["errors"].as_array().unwrap().is_empty());

    // Cycle 4: recover cleanly.
    d.write(
        "live.part",
        r#"partdown 2
part "Live" {
    sketch s on xy { a = rect(24, 12) }
    body = extrude(s, 6)
}
"#,
    );
    let ev4 = next_json("recovery edit");
    assert_eq!(ev4["cycle"], 4);
    assert_eq!(ev4["ok"], true);

    let _ = child.kill();
    let _ = child.wait();
}

#[test]
fn watch_mode_rebuilds_when_imported_sibling_changes() {
    let d = TempDir::new("cli-ux-watch-import");
    d.write(
        "base.part",
        "partdown 2\npart \"Base\" {\n  sketch s on xy { a = rect(10, 8) }\n  b = extrude(s, 4)\n}\n",
    );
    d.write(
        "parent.part",
        "partdown 2\npart \"Parent\" {\n  stock = import(\"base.part\")\n}\n",
    );

    let mut child = partup_bin()
        .current_dir(d.path())
        .args(["check", "parent.part", "--watch", "--json"])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();

    let stdout = child.stdout.take().unwrap();
    let (tx, rx) = mpsc::channel::<String>();
    thread::spawn(move || {
        let reader = BufReader::new(stdout);
        for line in reader.lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });

    let ev1: Value =
        serde_json::from_str(&rx.recv_timeout(Duration::from_secs(15)).unwrap()).unwrap();
    assert_eq!(ev1["cycle"], 1);
    assert_eq!(ev1["ok"], true);
    assert!(
        ev1["summary"].as_str().unwrap().contains("10 x 8 x 4"),
        "{ev1}"
    );

    // Edit the imported sibling file — watcher should automatically trigger cycle 2!
    d.write(
        "base.part",
        "partdown 2\npart \"Base\" {\n  sketch s on xy { a = rect(14, 8) }\n  b = extrude(s, 6)\n}\n",
    );
    let ev2: Value =
        serde_json::from_str(&rx.recv_timeout(Duration::from_secs(15)).unwrap()).unwrap();
    assert_eq!(ev2["cycle"], 2);
    assert_eq!(ev2["ok"], true);
    assert!(
        ev2["summary"].as_str().unwrap().contains("14 x 8 x 6"),
        "{ev2}"
    );

    let _ = child.kill();
    let _ = child.wait();
}
