use partup::{ClipPlane, RenderOptions, RenderView, compile, compile_assembly, load_step, parse};
use std::path::Path;

#[test]
fn preview_is_a_snapshot_across_clips_views_and_edits() {
    let part = parse(
        r#"partdown 2 part "Ticket" {
        param width: length = 18 in 12..36
        sketch face on xy { p = rect(width,10) - circle(r:2) }
        stock = extrude(face,6)
    }"#,
    )
    .unwrap();
    let body = compile(&part, &Default::default()).unwrap();
    let preview = body.prepare_preview().unwrap();
    let iso = body.render_png().unwrap();
    for (view, clips) in [
        (RenderView::Front, vec![]),
        (RenderView::Top, vec![ClipPlane::parse("z=3").unwrap()]),
        (RenderView::Sheet, vec![]),
    ] {
        let opts = RenderOptions {
            view,
            clips,
            ..Default::default()
        };
        assert_eq!(
            preview.render_png_report(&opts).unwrap(),
            body.render_png_report(&opts).unwrap()
        );
    }
    drop(body);
    let edited = compile(&part, &[("width".to_string(), 30.)].into()).unwrap();
    let opts = RenderOptions::default();
    let updated = edited
        .prepare_preview()
        .unwrap()
        .render_png_with(&opts)
        .unwrap();
    assert!(iso != updated);
    assert!(updated == edited.render_png().unwrap());
    assert!(iso == preview.render_png_with(&opts).unwrap());
}

#[test]
fn native_step_and_assembly_previews_match_single_views() {
    let part = parse(
        r#"partdown 2 part "Block" {
        sketch face on xy { p=rect(8,7) }
        stock=extrude(face,5)
    }"#,
    )
    .unwrap();
    let step = compile(&part, &Default::default())
        .unwrap()
        .export_step()
        .unwrap();
    let loaded = load_step(step.as_bytes(), "block").unwrap();
    let opts = RenderOptions::default();
    assert_eq!(
        loaded
            .prepare_preview()
            .unwrap()
            .render_png_report(&opts)
            .unwrap(),
        loaded.render_png_report(&opts).unwrap()
    );
    let assembly = compile_assembly(
        include_str!("../examples/pair.asm"),
        Path::new("examples/pair.asm"),
    )
    .unwrap();
    assert_eq!(
        assembly
            .prepare_preview()
            .unwrap()
            .render_png_report(&opts)
            .unwrap(),
        assembly.render_png_report(&opts).unwrap()
    );
}

#[test]
fn cli_render_line_art_and_diff_render_work_end_to_end() {
    use std::process::Command;

    let bin = env!("CARGO_BIN_EXE_partup");
    let dir = std::env::temp_dir().join(format!("partup_render_diff_cli_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    let a_path = dir.join("base.part");
    let b_path = dir.join("edited.part");
    let la_png = dir.join("top_lineart.png");
    let diff_png = dir.join("diff_sheet.png");

    std::fs::write(
        &a_path,
        r#"partdown 2 part "Base" {
  sketch s on xy { r = rect(20, 14) }
  body = extrude(s, 8)
  sketch pk on body.bottom { p = rect(8, 6) }
  pocket = cut(pk, depth: 3)
}"#,
    )
    .unwrap();
    std::fs::write(
        &b_path,
        r#"partdown 2 part "Edited" {
  sketch s on xy { r = rect(20, 14) }
  body = extrude(s, 8)
  sketch b on body.top { c = circle(d: 6) }
  boss = extrude(b, 5)
}"#,
    )
    .unwrap();

    // 1. `partup render` with `--line-art --hidden-lines --grid --mm-per-px 0.1 --view top --json`.
    let render_out = Command::new(bin)
        .args([
            "render",
            a_path.to_str().unwrap(),
            "-o",
            la_png.to_str().unwrap(),
            "--view",
            "top",
            "--line-art",
            "--hidden-lines",
            "--grid",
            "--mm-per-px",
            "0.1",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        render_out.status.success(),
        "render failed: {}",
        String::from_utf8_lossy(&render_out.stderr)
    );
    let rjson: serde_json::Value = serde_json::from_slice(&render_out.stdout).unwrap();
    assert_eq!(rjson["ok"], true);
    assert_eq!(rjson["view"], "top");
    assert_eq!(rjson["mm_per_px"], 0.1);
    let la_bytes = std::fs::read(&la_png).unwrap();
    assert_eq!(&la_bytes[..8], b"\x89PNG\r\n\x1a\n");

    // 2. `partup diff A B --render diff_sheet.png --view sheet --json`.
    let diff_out = Command::new(bin)
        .args([
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            diff_png.to_str().unwrap(),
            "--view",
            "sheet",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        diff_out.status.success(),
        "diff --render failed: {}",
        String::from_utf8_lossy(&diff_out.stderr)
    );
    let djson: serde_json::Value = serde_json::from_slice(&diff_out.stdout).unwrap();
    assert_eq!(djson["ok"], true);
    assert_eq!(djson["view"], "sheet");
    assert_eq!(djson["render_output"], diff_png.to_str().unwrap());
    let diff_bytes = std::fs::read(&diff_png).unwrap();
    assert_eq!(&diff_bytes[..8], b"\x89PNG\r\n\x1a\n");

    // 3. Overwriting existing diff PNG without `--force` fails cleanly, succeeds with `--force`.
    let no_force = Command::new(bin)
        .args([
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            diff_png.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(!no_force.status.success());

    let with_force = Command::new(bin)
        .args([
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            diff_png.to_str().unwrap(),
            "--force",
        ])
        .output()
        .unwrap();
    assert!(with_force.status.success());

    // 4. Render flags on `diff` without `--render` fail with E_USAGE, as do overwriting
    //    either input file, `--force` without `--render`, `--box` + `--focus`, and invalid `--mm-per-px`.
    for bad_args in [
        vec![
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--view",
            "sheet",
            "--json",
        ],
        vec![
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--force",
            "--json",
        ],
        vec![
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            a_path.to_str().unwrap(),
            "--json",
        ],
        vec![
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            b_path.to_str().unwrap(),
            "--json",
        ],
        vec![
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            diff_png.to_str().unwrap(),
            "--focus",
            "0,0,0",
            "--radius",
            "5",
            "--box",
            "0,0,0,5,5,5",
            "--json",
        ],
        vec![
            "diff",
            a_path.to_str().unwrap(),
            b_path.to_str().unwrap(),
            "--render",
            diff_png.to_str().unwrap(),
            "--mm-per-px",
            "0",
            "--json",
        ],
    ] {
        let out = Command::new(bin).args(&bad_args).output().unwrap();
        assert!(!out.status.success(), "expected failure for {bad_args:?}");
        let j: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(
            j["errors"][0]["code"], "E_USAGE",
            "bad code for {bad_args:?}: {j}"
        );
    }

    // 5. `partup build --render --line-art --mm-per-px 0.1 --json` emits step + PNG + `mm_per_px`.
    let step_out = dir.join("base.step");
    let build_png = dir.join("build_lineart.png");
    let build_out = Command::new(bin)
        .args([
            "build",
            a_path.to_str().unwrap(),
            "-o",
            step_out.to_str().unwrap(),
            "--render",
            build_png.to_str().unwrap(),
            "--view",
            "top",
            "--line-art",
            "--mm-per-px",
            "0.1",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        build_out.status.success(),
        "build --render failed: {}",
        String::from_utf8_lossy(&build_out.stderr)
    );
    let bjson: serde_json::Value = serde_json::from_slice(&build_out.stdout).unwrap();
    assert_eq!(bjson["ok"], true);
    assert_eq!(bjson["mm_per_px"], 0.1);
    assert_eq!(bjson["render_output"], build_png.to_str().unwrap());
    assert_eq!(
        &std::fs::read(&build_png).unwrap()[..8],
        b"\x89PNG\r\n\x1a\n"
    );

    let _ = std::fs::remove_dir_all(&dir);
}
