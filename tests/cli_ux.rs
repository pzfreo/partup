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
fn watch_mode_enforces_checks_and_refuses_overwrite_without_force() {
    let d = TempDir::new("cli-ux-watch-guards");
    d.write(
        "guarded.part",
        r#"partdown 2
part "Guarded" {
    sketch s on xy { a = rect(40, 20) }
    body = extrude(s, 6)
    check size.x <= 10 mm
}
"#,
    );

    // 1. Pre-existing output without --force must exit immediately with E_EXISTS and preserve file.
    d.write("existing.step", "keep");
    let refuse = partup_bin()
        .current_dir(d.path())
        .args([
            "build",
            "guarded.part",
            "--watch",
            "-o",
            "existing.step",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(refuse.status.code(), Some(1), "{refuse:?}");
    let refuse_json: Value = serde_json::from_slice(&refuse.stdout).unwrap();
    assert_eq!(refuse_json["errors"][0]["code"], "E_EXISTS");
    assert_eq!(fs::read_to_string(d.join("existing.step")).unwrap(), "keep");

    // 2. Direct STEP input on non-render --watch exits immediately instead of hanging.
    let bad_step = partup_bin()
        .current_dir(d.path())
        .args(["build", "existing.step", "--watch", "--json"])
        .output()
        .unwrap();
    assert_eq!(bad_step.status.code(), Some(1), "{bad_step:?}");
    let bad_step_json: Value = serde_json::from_slice(&bad_step.stdout).unwrap();
    assert_eq!(bad_step_json["errors"][0]["code"], "E_INPUT");

    // 3. Failing `check` in `build --watch` must report ok=false and NOT write STEP output,
    //    then write STEP once the check passes on the next save.
    let mut child = partup_bin()
        .current_dir(d.path())
        .args(["build", "guarded.part", "--watch", "--json"])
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
    assert_eq!(
        ev1["ok"], false,
        "failing check must fail build --watch: {ev1}"
    );
    assert!(
        !d.join("guarded.step").exists(),
        "build --watch must not write STEP when declared checks fail"
    );

    d.write(
        "guarded.part",
        r#"partdown 2
part "Guarded" {
    sketch s on xy { a = rect(40, 20) }
    body = extrude(s, 6)
    check size.x <= 50 mm
}
"#,
    );
    let ev2: Value =
        serde_json::from_str(&rx.recv_timeout(Duration::from_secs(15)).unwrap()).unwrap();
    assert_eq!(ev2["cycle"], 2);
    assert_eq!(ev2["ok"], true, "{ev2}");
    assert!(d.join("guarded.step").exists());

    let _ = child.kill();
    let _ = child.wait();
}

#[test]
fn review_regressions_typos_new_and_completions_behavior() {
    let d = TempDir::new("cli-ux-review");
    d.write(
        "my jig.part",
        "partdown 2\npart \"Jig\" {\n  param pitch: length = 20 in 16..30 \"Hole pitch\"\n  sketch s on xy { a = rect(pitch, 12) }\n  b = extrude(s, 4)\n}\n",
    );
    d.write("ignore.txt", "not a part");
    fs::create_dir(d.join("subdir")).unwrap();

    // Repeated flag & unknown short flag must NOT emit bogus did-you-mean hints.
    let rep = partup_bin()
        .current_dir(d.path())
        .args(["build", "my jig.part", "--force", "--force"])
        .output()
        .unwrap();
    assert_eq!(rep.status.code(), Some(2));
    let rep_err = String::from_utf8(rep.stderr).unwrap();
    assert!(!rep_err.contains("did you mean"), "{rep_err}");

    let short = partup_bin()
        .current_dir(d.path())
        .args(["check", "my jig.part", "-x"])
        .output()
        .unwrap();
    assert_eq!(short.status.code(), Some(2));
    let short_err = String::from_utf8(short.stderr).unwrap();
    assert!(!short_err.contains("did you mean"), "{short_err}");

    // `partup help help` succeeds cleanly.
    let hh = partup_bin().args(["help", "help"]).output().unwrap();
    assert!(hh.status.success(), "{hh:?}");

    // `partup new` on a directory reports non-regular file (NOT --force hint).
    let new_dir = partup_bin()
        .current_dir(d.path())
        .args(["new", "subdir"])
        .output()
        .unwrap();
    assert_eq!(new_dir.status.code(), Some(1));
    let new_dir_err = String::from_utf8(new_dir.stderr).unwrap();
    assert!(new_dir_err.contains("non-regular file"), "{new_dir_err}");
    assert!(!new_dir_err.contains("--force"), "{new_dir_err}");

    // `partup new --from jgi` returns exit 2 with typo suggestion (matching `partup example`).
    let bad_from = partup_bin()
        .current_dir(d.path())
        .args(["new", "out.part", "--from", "jgi"])
        .output()
        .unwrap();
    assert_eq!(bad_from.status.code(), Some(2));
    let bad_from_err = String::from_utf8(bad_from.stderr).unwrap();
    assert!(
        bad_from_err.contains("did you mean 'jig'?"),
        "{bad_from_err}"
    );

    // Verify generated Zsh, Fish, and PowerShell structural fixes.
    let zsh_script = String::from_utf8(
        partup_bin()
            .args(["completions", "zsh"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(zsh_script.contains("${words[@]:1}"), "zsh off-by-one slice");
    assert!(
        zsh_script.contains("'(-o --output)'{-o,--output}'["),
        "zsh brace expansion for -o/--output"
    );
    assert!(
        zsh_script.contains("'(-w --watch)'{-w,--watch}'["),
        "zsh brace expansion for -w/--watch"
    );
    assert!(zsh_script.contains("(( $+functions[compdef] ))"));

    let fish_script = String::from_utf8(
        partup_bin()
            .args(["completions", "fish"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(fish_script.contains("test (count $tokens) -ge 3"));
    assert!(fish_script.contains("-l view -x -a"));
    assert!(fish_script.contains("-l set -x -a '(__partup_complete_params)'"));

    let ps_script = String::from_utf8(
        partup_bin()
            .args(["completions", "powershell"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(ps_script.contains("$tokens.Count -ge 3"));
    assert!(ps_script.contains("Test-Path -LiteralPath"));
    assert!(ps_script.contains("$cmd -eq 'help'"));

    // Empirically verify Bash completion with extglob OFF, spaces in filename, and dynamic --set.
    let bash_script = String::from_utf8(
        partup_bin()
            .args(["completions", "bash"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(!bash_script.contains("@("), "bash must not rely on extglob");
    let bin_dir = std::path::Path::new(env!("CARGO_BIN_EXE_partup"))
        .parent()
        .unwrap();
    let path_env = format!(
        "{}:{}",
        bin_dir.display(),
        std::env::var("PATH").unwrap_or_default()
    );
    if let Ok(bash_out) = Command::new("bash")
        .current_dir(d.path())
        .env("PATH", &path_env)
        .args([
            "-c",
            &format!(
                "shopt -u extglob\n{bash_script}\n\
                 COMP_WORDS=(partup build '')\nCOMP_CWORD=2\n_partup_completions\n\
                 printf 'FILES:%s\\n' \"${{COMPREPLY[*]}}\"\n\
                 COMP_WORDS=(partup build 'my jig.part' --set '')\nCOMP_CWORD=4\n_partup_completions\n\
                 printf 'PARAMS:%s\\n' \"${{COMPREPLY[*]}}\""
            ),
        ])
        .output()
    {
        assert!(bash_out.status.success(), "{bash_out:?}");
        let out = String::from_utf8(bash_out.stdout).unwrap();
        assert!(out.contains("my jig.part"), "bash file completion failed: {out}");
        assert!(!out.contains("ignore.txt"), "bash leaked non-.part file: {out}");
        assert!(out.contains("PARAMS:pitch="), "bash dynamic --set failed: {out}");
    }

    // Empirically verify Zsh completion loads without compinit and finds `my jig.part` in _partup_params.
    if let Ok(zsh_out) = Command::new("zsh")
        .current_dir(d.path())
        .env("PATH", &path_env)
        .args([
            "-fc",
            &format!(
                "{zsh_script}\n\
                 _describe() {{ print -l -- \"${{(@P)4}}\"; }}\n\
                 _message() {{ print -r -- \"MSG:$1\"; }}\n\
                 words=(build 'my jig.part' --set '')\n\
                 _partup_params"
            ),
        ])
        .output()
    {
        assert!(zsh_out.status.success(), "{zsh_out:?}");
        let out = String::from_utf8(zsh_out.stdout).unwrap();
        assert!(
            out.contains("pitch=:"),
            "zsh dynamic --set failed to find params: {out}"
        );
    }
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

#[test]
fn cli_297_compact_everywhere_flag_equals_syntax_and_docs_aliases() {
    let d = TempDir::new("cli297");
    let part = d.write(
        "box.part",
        "partdown 2\npart \"Box\" {\n  param w: length = 30\n  sketch s on xy { a = rect(w, 20) }\n  b = extrude(s, 10)\n}\n",
    );
    let step_path = d.path().join("box.step");
    let build = partup_bin()
        .args([
            "build",
            part.to_str().unwrap(),
            &format!("-o={}", step_path.display()),
            "--set=w=40",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        build.status.success(),
        "{}",
        String::from_utf8_lossy(&build.stderr)
    );
    let build_stdout = String::from_utf8_lossy(&build.stdout);
    assert_eq!(
        build_stdout.trim().lines().count(),
        1,
        "compact JSON must be single-line minified"
    );
    let bj: Value = serde_json::from_str(build_stdout.trim()).unwrap();
    assert_eq!(bj["dimensions_mm"][0], 40.0);

    // 1. --compact accepted on render, docs, and heal (and rejected without --json).
    let png_path = d.path().join("box.png");
    let render = partup_bin()
        .args([
            "render",
            step_path.to_str().unwrap(),
            &format!("--output={}", png_path.display()),
            "--view=iso",
            "--clip=-y=0",
            "--focus=0,0,5",
            "--radius=25",
            "--json",
            "--compact",
            "--force",
        ])
        .output()
        .unwrap();
    assert!(
        render.status.success(),
        "{}",
        String::from_utf8_lossy(&render.stderr)
    );
    let render_stdout = String::from_utf8_lossy(&render.stdout);
    assert_eq!(render_stdout.trim().lines().count(), 1);
    let rj: Value = serde_json::from_str(render_stdout.trim()).unwrap();
    assert_eq!(rj["ok"], true);
    assert_eq!(rj["command"], "render");
    assert_eq!(rj["clips"][0], "-y");
    assert!(png_path.exists());

    let healed_path = d.path().join("healed.step");
    let heal = partup_bin()
        .args([
            "heal",
            step_path.to_str().unwrap(),
            &format!("--output={}", healed_path.display()),
            "--json",
            "--compact",
            "--force",
        ])
        .output()
        .unwrap();
    assert!(
        heal.status.success(),
        "{}",
        String::from_utf8_lossy(&heal.stderr)
    );
    let heal_stdout = String::from_utf8_lossy(&heal.stdout);
    assert_eq!(heal_stdout.trim().lines().count(), 1);
    let hj: Value = serde_json::from_str(heal_stdout.trim()).unwrap();
    assert_eq!(hj["ok"], true);
    assert_eq!(hj["command"], "heal");

    // --compact without --json is still rejected cleanly even on docs.
    let bad_compact = partup_bin()
        .args(["docs", "fillet", "--compact"])
        .output()
        .unwrap();
    assert!(!bad_compact.status.success());
    assert!(String::from_utf8_lossy(&bad_compact.stderr).contains("--compact requires --json"));

    // Boolean flag with =value is rejected cleanly (with --json, E_USAGE is emitted as JSON on stdout).
    let bad_bool = partup_bin()
        .args(["docs", "fillet", "--json", "--compact=true"])
        .output()
        .unwrap();
    assert!(!bad_bool.status.success());
    let combined = format!(
        "{}\n{}",
        String::from_utf8_lossy(&bad_bool.stdout),
        String::from_utf8_lossy(&bad_bool.stderr)
    );
    assert!(
        combined.contains("option '--compact' does not take a value"),
        "expected boolean =value error, got:\n{combined}"
    );

    // 2. docs topic aliases (delete, move, offset -> edit; mirror -> patterns; sweeps -> sweep)
    //    and --compact accepted on docs --json.
    for (alias, expected) in [
        ("delete", "edit"),
        ("move", "edit"),
        ("offset", "edit"),
        ("mirror", "patterns"),
        ("sweeps", "sweep"),
    ] {
        let out = partup_bin()
            .args(["docs", alias, "--json", "--compact"])
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "docs alias '{alias}' failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let dj: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(dj["topic"], expected, "alias '{alias}' -> '{expected}'");
    }

    // 3. --near=X,Y,Z and --radius=R syntax on inspect.
    let insp = partup_bin()
        .args([
            "inspect",
            step_path.to_str().unwrap(),
            "--edges",
            "--near=0,0,5",
            "--radius=30",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        insp.status.success(),
        "{}",
        String::from_utf8_lossy(&insp.stderr)
    );
    let ij: Value = serde_json::from_slice(&insp.stdout).unwrap();
    assert_eq!(ij["ok"], true);
}

#[test]
fn cli_295_bounded_compact_json_and_limit_on_inspect_survey_diff() {
    let d = TempDir::new("cli295");
    // Perforated plate with a 5x5 grid of holes (62 B-rep edges > 50) so default --compact cap
    // (50) actually triggers truncation.
    let plate_a = d.write(
        "plate_a.part",
        r#"partdown 2
part "PlateA" {
  sketch s on xy { a = rect(100, 100) }
  body = extrude(s, 8)
  holes = hole(body.top, at: grid(center: [0, 0], count: [5, 5], step: [16, 16]), d: 6)
}
"#,
    );
    let plate_b = d.write(
        "plate_b.part",
        r#"partdown 2
part "PlateB" {
  sketch s on xy { a = rect(100, 100) }
  body = extrude(s, 10)
  holes = hole(body.top, at: grid(center: [0, 0], count: [5, 5], step: [16, 16]), d: 8)
}
"#,
    );

    // 1. Default --compact on inspect --edges without --near caps at 50 and reports total/hint.
    let insp_default = partup_bin()
        .args([
            "inspect",
            plate_a.to_str().unwrap(),
            "--edges",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        insp_default.status.success(),
        "{}",
        String::from_utf8_lossy(&insp_default.stderr)
    );
    let stdout = String::from_utf8_lossy(&insp_default.stdout);
    assert_eq!(stdout.trim().lines().count(), 1);
    let ij: Value = serde_json::from_str(stdout.trim()).unwrap();
    let total = ij["edges_total"].as_u64().unwrap();
    assert!(
        total > 50,
        "expected > 50 edges on 4x4 hole plate, got {total}"
    );
    assert_eq!(ij["edges_returned"], 50);
    assert_eq!(ij["edges"].as_array().unwrap().len(), 50);
    assert_eq!(ij["truncated"], true);
    assert!(ij["hint"].as_str().unwrap().contains("--limit 0"));

    // 2. --limit 0 disables truncation completely.
    let insp_all = partup_bin()
        .args([
            "inspect",
            plate_a.to_str().unwrap(),
            "--edges",
            "--json",
            "--compact",
            "--limit=0",
        ])
        .output()
        .unwrap();
    assert!(insp_all.status.success());
    let ij_all: Value = serde_json::from_slice(&insp_all.stdout).unwrap();
    assert_eq!(ij_all["edges_returned"], total);
    assert_eq!(ij_all["edges"].as_array().unwrap().len() as u64, total);
    assert_eq!(ij_all["truncated"], false);

    // 3. --near sorts returned edges by distance before applying --limit.
    let insp_near = partup_bin()
        .args([
            "inspect",
            plate_a.to_str().unwrap(),
            "--edges",
            "--near=0,0,8",
            "--radius=80",
            "--limit=5",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(insp_near.status.success());
    let ij_near: Value = serde_json::from_slice(&insp_near.stdout).unwrap();
    let edges = ij_near["edges"].as_array().unwrap();
    assert_eq!(edges.len(), 5);
    assert_eq!(ij_near["truncated"], true);
    let dists: Vec<f64> = edges
        .iter()
        .map(|e| {
            let m = e["midpoint_mm"].as_array().unwrap();
            let dx = m[0].as_f64().unwrap();
            let dy = m[1].as_f64().unwrap();
            let dz = m[2].as_f64().unwrap() - 8.0;
            (dx * dx + dy * dy + dz * dz).sqrt()
        })
        .collect();
    for pair in dists.windows(2) {
        assert!(
            pair[0] <= pair[1] + 1e-9,
            "expected edges sorted by distance to --near: {dists:?}"
        );
    }

    // 4. survey --json --compact --limit=2 bounds features and reports totals.
    #[cfg(feature = "survey")]
    {
        let surv = partup_bin()
            .args([
                "survey",
                plate_a.to_str().unwrap(),
                "--json",
                "--compact",
                "--limit=2",
            ])
            .output()
            .unwrap();
        assert!(
            surv.status.success(),
            "{}",
            String::from_utf8_lossy(&surv.stderr)
        );
        let sj: Value = serde_json::from_slice(&surv.stdout).unwrap();
        assert!(sj["features_total"].as_u64().unwrap() > 2);
        assert_eq!(sj["features_returned"], 2);
        assert_eq!(sj["features"].as_array().unwrap().len(), 2);
        assert_eq!(sj["truncated"], true);
        assert!(sj["hint"].as_str().unwrap().contains("--limit 0"));
    }

    // 4b. Human-mode --limit on inspect caps output and prints truncation hint.
    let human_insp = partup_bin()
        .args(["inspect", plate_a.to_str().unwrap(), "--edges", "--limit=3"])
        .output()
        .unwrap();
    assert!(human_insp.status.success());
    let human_out = String::from_utf8_lossy(&human_insp.stdout);
    assert!(
        human_out.contains("showing 3 of"),
        "expected human-mode --limit truncation line:\n{human_out}"
    );

    // 5. diff --json --compact --limit=1 bounds arrays while keeping summary metrics.
    let diff = partup_bin()
        .args([
            "diff",
            plate_a.to_str().unwrap(),
            plate_b.to_str().unwrap(),
            "--json",
            "--compact",
            "--limit=1",
        ])
        .output()
        .unwrap();
    assert!(
        diff.status.success(),
        "{}",
        String::from_utf8_lossy(&diff.stderr)
    );
    let dj: Value = serde_json::from_slice(&diff.stdout).unwrap();
    assert_eq!(dj["unchanged"], false);
    assert!(dj["delta_volume_mm3"].is_number());
    assert!(dj["added_surfaces"].as_array().unwrap().len() <= 1);
    assert!(dj["removed_surfaces"].as_array().unwrap().len() <= 1);
    assert_eq!(dj["truncated"], true);
    assert!(dj["hint"].as_str().unwrap().contains("--limit 0"));
}

#[test]
fn cli_293_multiview_render_and_combined_info_audit_single_pass() {
    let d = TempDir::new("cli293");
    let part = d.write(
        "block.part",
        "partdown 2\npart \"Block\" {\n  sketch s on xy { a = rect(30, 20) }\n  b = extrude(s, 10)\n}\n",
    );
    let step_path = d.path().join("block.step");
    let build_sheet = d.path().join("build_sheet.png");
    let build_lineart = d.path().join("build_lineart.png");

    // 1. build with repeatable --out VIEW:PATH + --verify + --info + --json --compact.
    let build = partup_bin()
        .args([
            "build",
            part.to_str().unwrap(),
            "-o",
            step_path.to_str().unwrap(),
            "--verify",
            "--info",
            "--force",
            &format!("--out=sheet:{}", build_sheet.display()),
            &format!("--out=lineart:{}", build_lineart.display()),
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        build.status.success(),
        "{}",
        String::from_utf8_lossy(&build.stderr)
    );
    let bj: Value = serde_json::from_slice(&build.stdout).unwrap();
    assert_eq!(bj["ok"], true);
    assert_eq!(bj["valid_step"], true);
    assert_eq!(bj["audit"]["solid_valid"], true);
    assert_eq!(
        bj["info"]["dimensions_mm"],
        serde_json::json!([30.0, 20.0, 10.0])
    );
    let b_outs = bj["render_outputs"].as_array().unwrap();
    assert_eq!(b_outs.len(), 2);
    assert_eq!(b_outs[0]["view"], "sheet");
    assert_eq!(b_outs[1]["view"], "lineart");
    assert!(step_path.exists());
    assert!(
        fs::read(&build_sheet)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );
    assert!(
        fs::read(&build_lineart)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );

    // 2. render on STEP with 3 --out views + --info + --audit + --json --compact (no unwanted default .png).
    let s_sheet = d.path().join("cand_sheet.png");
    let s_bottom = d.path().join("cand_bottom.png");
    let s_lineart = d.path().join("cand_lineart.png");
    let default_png = step_path.with_extension("png");
    let render = partup_bin()
        .args([
            "render",
            step_path.to_str().unwrap(),
            "--force",
            &format!("--out=sheet:{}", s_sheet.display()),
            &format!("--out=bottom:{}", s_bottom.display()),
            &format!("--out=lineart:{}", s_lineart.display()),
            "--info",
            "--audit",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        render.status.success(),
        "{}",
        String::from_utf8_lossy(&render.stderr)
    );
    let rj: Value = serde_json::from_slice(&render.stdout).unwrap();
    assert_eq!(rj["ok"], true);
    assert_eq!(rj["outputs"].as_array().unwrap().len(), 3);
    assert_eq!(rj["info"]["volume_mm3"], 6000.0);
    assert_eq!(rj["audit"]["passed"], true);
    assert!(
        fs::read(&s_sheet)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );
    assert!(
        fs::read(&s_bottom)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );
    assert!(
        fs::read(&s_lineart)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );
    assert!(
        !default_png.exists(),
        "render with --out must not create an unwanted default .png"
    );

    // 3. inspect on STEP with --info and --audit in a single pass.
    let insp = partup_bin()
        .args([
            "inspect",
            step_path.to_str().unwrap(),
            "--planes",
            "--info",
            "--audit",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        insp.status.success(),
        "{}",
        String::from_utf8_lossy(&insp.stderr)
    );
    let ij: Value = serde_json::from_slice(&insp.stdout).unwrap();
    assert_eq!(ij["info"]["volume_mm3"], 6000.0);
    assert_eq!(ij["audit"]["passed"], true);

    // 4. Duplicate --out paths and --out with --watch are rejected cleanly.
    let dup = partup_bin()
        .args([
            "render",
            step_path.to_str().unwrap(),
            &format!("--out=sheet:{}", s_sheet.display()),
            &format!("--out=bottom:{}", s_sheet.display()),
            "--force",
        ])
        .output()
        .unwrap();
    assert!(!dup.status.success());
    assert!(String::from_utf8_lossy(&dup.stderr).contains("duplicate output path"));

    // 5. build --verify --audit --min-wall runs BOTH round-trip verification AND quality audit.
    let thin = d.write(
        "thin.part",
        "partdown 2\npart \"Thin\" {\n  material \"6061-T6\" (density: 2.7 g/cm3)\n  sketch s on xy { a = rect(20, 20) }\n  b = extrude(s, 1)\n}\n",
    );
    let thin_step = d.path().join("thin.step");
    let build_va = partup_bin()
        .args([
            "build",
            thin.to_str().unwrap(),
            "-o",
            thin_step.to_str().unwrap(),
            "--verify",
            "--audit",
            "--min-wall=5",
            "--force",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        build_va.status.success(),
        "{}",
        String::from_utf8_lossy(&build_va.stderr)
    );
    let bvj: Value = serde_json::from_slice(&build_va.stdout).unwrap();
    assert_eq!(bvj["valid_step"], true);
    assert_eq!(
        bvj["audit"]["passed"], false,
        "build --verify --audit --min-wall 5 must run quality audit and flag thin wall: {bvj}"
    );
    assert!(
        bvj["audit"]["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "thin_wall"),
        "expected thin_wall warning in merged verify+audit report: {bvj}"
    );

    // 6. inspect --info on .part with material density includes mass_g.
    let insp_mass = partup_bin()
        .args([
            "inspect",
            thin.to_str().unwrap(),
            "--info",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(insp_mass.status.success());
    let imj: Value = serde_json::from_slice(&insp_mass.stdout).unwrap();
    assert!(
        imj["info"]["mass_g"].as_f64().is_some_and(|m| m > 0.0),
        "expected mass_g in inspect --info: {imj}"
    );

    // 7. Edge-case flag validation: empty -o=, --=foo, --help=foo, --watch --info, --exact --limit.
    for args in [
        vec!["build", part.to_str().unwrap(), "-o="],
        vec!["build", part.to_str().unwrap(), "--=foo"],
        vec!["build", "--help=foo"],
        vec!["build", part.to_str().unwrap(), "--watch", "--info"],
        vec![
            "inspect",
            step_path.to_str().unwrap(),
            "--exact",
            "--near=0,0,0",
            "--radius=5",
            "--limit=2",
        ],
    ] {
        let out = partup_bin().args(&args).output().unwrap();
        assert!(
            !out.status.success(),
            "expected usage error for {args:?}, got success"
        );
    }

    // 8. Shell completions include --limit, repeatable --out, and docs --compact.
    let bash = String::from_utf8(
        partup_bin()
            .args(["completions", "bash"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(bash.contains("--limit|--out|"));
    assert!(bash.contains("--json --compact --help -h"));
    let zsh = String::from_utf8(
        partup_bin()
            .args(["completions", "zsh"])
            .output()
            .unwrap()
            .stdout,
    )
    .unwrap();
    assert!(zsh.contains("'--compact[With --json, emit token-lean output]'"));
    assert!(zsh.contains("'*--out["));
}
