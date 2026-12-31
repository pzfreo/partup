mod common;
use common::TempDir;
use serde_json::Value;
use std::{
    fs,
    io::Write as _,
    process::{Command, Stdio},
};

fn partup_bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_partup"))
}

fn assert_vec3_close(a: &[Value], b: &[Value], tol: f64, label: &str) {
    assert_eq!(a.len(), 3, "{label}: expected 3 elements in a");
    assert_eq!(b.len(), 3, "{label}: expected 3 elements in b");
    for i in 0..3 {
        let va = a[i].as_f64().unwrap();
        let vb = b[i].as_f64().unwrap();
        assert!(
            (va - vb).abs() <= tol,
            "{label}[{i}] mismatch: direct={va} wrapper={vb} (tol={tol})"
        );
    }
}

/// Build a watertight binary STL for an axis-aligned `[0..w] x [0..d] x [0..h]` box
/// with each of its 6 faces subdivided into an `n x n` grid (`12 * n * n` triangles).
fn make_subdivided_box_binary_stl(w: f32, d: f32, h: f32, n: usize, header: &[u8]) -> Vec<u8> {
    let tri_count = 12 * n * n;
    let mut bytes = Vec::with_capacity(84 + 50 * tri_count);
    let mut hdr = [0u8; 80];
    let take = header.len().min(80);
    hdr[..take].copy_from_slice(&header[..take]);
    bytes.extend_from_slice(&hdr);
    bytes.extend_from_slice(&(tri_count as u32).to_le_bytes());

    let mut push_tri = |normal: [f32; 3], a: [f32; 3], b: [f32; 3], c: [f32; 3]| {
        for v in [normal, a, b, c] {
            for coord in v {
                bytes.extend_from_slice(&coord.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&0u16.to_le_bytes());
    };

    let inv = 1.0 / n as f32;
    for iy in 0..n {
        let v0 = iy as f32 * inv;
        let v1 = (iy + 1) as f32 * inv;
        for ix in 0..n {
            let u0 = ix as f32 * inv;
            let u1 = (ix + 1) as f32 * inv;

            // +Z face (z = h)
            let p00 = [u0 * w, v0 * d, h];
            let p10 = [u1 * w, v0 * d, h];
            let p11 = [u1 * w, v1 * d, h];
            let p01 = [u0 * w, v1 * d, h];
            push_tri([0.0, 0.0, 1.0], p00, p10, p11);
            push_tri([0.0, 0.0, 1.0], p00, p11, p01);

            // -Z face (z = 0)
            let q00 = [u0 * w, v0 * d, 0.0];
            let q10 = [u1 * w, v0 * d, 0.0];
            let q11 = [u1 * w, v1 * d, 0.0];
            let q01 = [u0 * w, v1 * d, 0.0];
            push_tri([0.0, 0.0, -1.0], q00, q11, q10);
            push_tri([0.0, 0.0, -1.0], q00, q01, q11);

            // +Y face (y = d)
            let r00 = [u0 * w, d, v0 * h];
            let r10 = [u1 * w, d, v0 * h];
            let r11 = [u1 * w, d, v1 * h];
            let r01 = [u0 * w, d, v1 * h];
            push_tri([0.0, 1.0, 0.0], r00, r11, r10);
            push_tri([0.0, 1.0, 0.0], r00, r01, r11);

            // -Y face (y = 0)
            let s00 = [u0 * w, 0.0, v0 * h];
            let s10 = [u1 * w, 0.0, v0 * h];
            let s11 = [u1 * w, 0.0, v1 * h];
            let s01 = [u0 * w, 0.0, v1 * h];
            push_tri([0.0, -1.0, 0.0], s00, s10, s11);
            push_tri([0.0, -1.0, 0.0], s00, s11, s01);

            // +X face (x = w)
            let t00 = [w, u0 * d, v0 * h];
            let t10 = [w, u1 * d, v0 * h];
            let t11 = [w, u1 * d, v1 * h];
            let t01 = [w, u0 * d, v1 * h];
            push_tri([1.0, 0.0, 0.0], t00, t10, t11);
            push_tri([1.0, 0.0, 0.0], t00, t11, t01);

            // -X face (x = 0)
            let k00 = [0.0, u0 * d, v0 * h];
            let k10 = [0.0, u1 * d, v0 * h];
            let k11 = [0.0, u1 * d, v1 * h];
            let k01 = [0.0, u0 * d, v1 * h];
            push_tri([-1.0, 0.0, 0.0], k00, k11, k10);
            push_tri([-1.0, 0.0, 0.0], k00, k01, k11);
        }
    }
    bytes
}

#[test]
fn info_direct_stl_matches_wrapper_part_for_binary_and_ascii_with_slices() {
    let dir = TempDir::new("stl_info_parity");
    // L-bracket with a through-hole (genus 1, non-uniform Z slices).
    let src = r#"partdown 2
part "Bracket" {
    sketch base on xy {
        a = rect(40, 24)
    }
    foot = extrude(base, 6)
    sketch wall on foot.top {
        b = rect(10, 24, center: [-15, 0])
    }
    upright = extrude(wall, 18)
    bore = hole(foot.top, at: [8, 0], d: 8)
}
"#;
    let part = partup::parse(src).unwrap();
    let compiled = partup::compile(&part, &Default::default()).unwrap();
    let bin_exp = compiled.export_stl().unwrap();
    let asc_exp = compiled
        .export_stl_with(&partup::StlOptions {
            mesh_tol_mm: None,
            ascii: true,
        })
        .unwrap();
    assert!(bin_exp.watertight);
    assert!(asc_exp.watertight);

    let bin_stl = dir.path().join("bracket_bin.stl");
    let asc_stl = dir.path().join("bracket_ascii.stl");
    let upper_stl = dir.path().join("BRACKET_UPPER.STL");
    fs::write(&bin_stl, &bin_exp.bytes).unwrap();
    fs::write(&asc_stl, &asc_exp.bytes).unwrap();
    fs::write(&upper_stl, &bin_exp.bytes).unwrap();

    let wrap_bin = dir.write(
        "wrap_bin.part",
        "partdown 2\npart \"WrapBin\" {\n  s = import(\"bracket_bin.stl\")\n}\n",
    );
    let wrap_asc = dir.write(
        "wrap_asc.part",
        "partdown 2\npart \"WrapAsc\" {\n  s = import(\"bracket_ascii.stl\")\n}\n",
    );

    for (label, stl_path, wrap_path) in [
        ("binary", &bin_stl, &wrap_bin),
        ("ascii", &asc_stl, &wrap_asc),
    ] {
        let direct_out = partup_bin()
            .args([
                "info",
                stl_path.to_str().unwrap(),
                "--json",
                "--slices",
                "z:5",
            ])
            .output()
            .unwrap();
        assert!(
            direct_out.status.success(),
            "{label} direct info failed: {}",
            String::from_utf8_lossy(&direct_out.stderr)
        );
        let wrap_out = partup_bin()
            .args([
                "info",
                wrap_path.to_str().unwrap(),
                "--json",
                "--slices",
                "z:5",
            ])
            .output()
            .unwrap();
        assert!(
            wrap_out.status.success(),
            "{label} wrapper info failed: {}",
            String::from_utf8_lossy(&wrap_out.stderr)
        );

        let dj: Value = serde_json::from_slice(&direct_out.stdout).unwrap();
        let wj: Value = serde_json::from_slice(&wrap_out.stdout).unwrap();

        assert_vec3_close(
            dj["dimensions_mm"].as_array().unwrap(),
            wj["dimensions_mm"].as_array().unwrap(),
            1e-6,
            &format!("{label}.dimensions_mm"),
        );
        assert_vec3_close(
            dj["bbox_min_mm"].as_array().unwrap(),
            wj["bbox_min_mm"].as_array().unwrap(),
            1e-6,
            &format!("{label}.bbox_min_mm"),
        );
        assert_vec3_close(
            dj["bbox_max_mm"].as_array().unwrap(),
            wj["bbox_max_mm"].as_array().unwrap(),
            1e-6,
            &format!("{label}.bbox_max_mm"),
        );
        assert_vec3_close(
            dj["centroid_mm"].as_array().unwrap(),
            wj["centroid_mm"].as_array().unwrap(),
            1e-6,
            &format!("{label}.centroid_mm"),
        );
        assert!(
            (dj["volume_mm3"].as_f64().unwrap() - wj["volume_mm3"].as_f64().unwrap()).abs() <= 1e-6,
            "{label} volume mismatch: direct={} wrapper={}",
            dj["volume_mm3"],
            wj["volume_mm3"]
        );
        assert_eq!(dj["solids"], wj["solids"], "{label} solids");
        assert_eq!(dj["faces"], wj["faces"], "{label} faces");
        assert_eq!(dj["topology"], wj["topology"], "{label} topology");
        assert_eq!(dj["topology"]["genus"], 1, "{label} expected genus 1");
        assert_eq!(dj["topology"]["voids"], 0, "{label} expected voids 0");
        assert_eq!(dj["topology"]["shells"], 1, "{label} expected shells 1");

        let ds = dj["slices"].as_array().unwrap();
        let ws = wj["slices"].as_array().unwrap();
        assert_eq!(ds.len(), 5);
        assert_eq!(ds.len(), ws.len());
        for (i, (a, b)) in ds.iter().zip(ws.iter()).enumerate() {
            assert!(
                (a["station_mm"].as_f64().unwrap() - b["station_mm"].as_f64().unwrap()).abs()
                    <= 1e-6,
                "{label} slice {i} station"
            );
            assert!(
                (a["area_mm2"].as_f64().unwrap() - b["area_mm2"].as_f64().unwrap()).abs() <= 1e-4,
                "{label} slice {i} area: direct={} wrapper={}",
                a["area_mm2"],
                b["area_mm2"]
            );
            let ea = a["extents_mm"].as_array().unwrap();
            let eb = b["extents_mm"].as_array().unwrap();
            for k in 0..2 {
                assert!(
                    (ea[k].as_f64().unwrap() - eb[k].as_f64().unwrap()).abs() <= 1e-4,
                    "{label} slice {i} extents[{k}]"
                );
            }
        }
    }

    // Uppercase .STL extension + --compact + human output all work.
    let upper_out = partup_bin()
        .args(["info", upper_stl.to_str().unwrap(), "--json", "--compact"])
        .output()
        .unwrap();
    assert!(upper_out.status.success());
    let uj: Value = serde_json::from_slice(&upper_out.stdout).unwrap();
    assert_eq!(uj["solids"], 1);

    let human_out = partup_bin()
        .args(["info", bin_stl.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(human_out.status.success());
    let htxt = String::from_utf8(human_out.stdout).unwrap();
    assert!(htxt.contains("40.000 × 24.000 × 24.000 mm"), "{htxt}");
}

#[test]
fn stl_over_200k_triangles_and_limit_overrides() {
    let dir = TempDir::new("stl_200k");
    // 130x130 grid per face on 6 faces = 12 * 130 * 130 = 202,800 triangles (> 200,000!).
    let big_bytes = make_subdivided_box_binary_stl(20.0, 10.0, 6.0, 130, b"solid misleading_hdr");
    assert_eq!(big_bytes.len(), 84 + 50 * 202_800);
    let big_path = dir.path().join("big_202800.stl");
    fs::write(&big_path, &big_bytes).unwrap();

    // 1. Default limit (5,000,000) loads >200k triangles without "invalid binary STL length"
    //    AND disambiguates the "solid " binary header cleanly.
    let loaded = partup::load_stl(&big_bytes, "big_202800").unwrap();
    assert_eq!(loaded.triangles(), 202_800);
    assert_eq!(loaded.measurements().solids, 1);
    assert!((loaded.measurements().volume - 1200.0).abs() < 1e-2);

    // 2. StlLoadOptions cap below actual count reports both 202800 and 100.
    let lib_err = partup::load_stl_with_options(
        &big_bytes,
        "big_202800",
        &partup::StlLoadOptions { max_triangles: 100 },
    )
    .unwrap_err()
    .to_string();
    assert!(
        lib_err.contains("202800") && lib_err.contains("100"),
        "expected actual count & limit in error: {lib_err}"
    );
    assert!(
        !lib_err.contains("invalid binary STL length"),
        "must not emit old misleading error: {lib_err}"
    );

    // 3. CompileOptions.max_stl_triangles enforces limit on `.part` `import("big_202800.stl")`.
    let wrap = dir.write(
        "wrap_big.part",
        "partdown 2\npart \"WrapBig\" {\n  s = import(\"big_202800.stl\")\n}\n",
    );
    let parsed = partup::parse(&fs::read_to_string(&wrap).unwrap()).unwrap();
    let comp_err = partup::compile_at_with_options(
        &parsed,
        &Default::default(),
        &wrap,
        partup::CompileOptions {
            max_import_bytes: None,
            max_stl_triangles: Some(100),
        },
    )
    .unwrap_err()
    .to_string();
    assert!(
        comp_err.contains("202800") && comp_err.contains("100"),
        "expected actual count & limit in compile error: {comp_err}"
    );

    // 4. CLI `partup info` succeeds on >200k triangles and respects both
    //    `PARTUP_MAX_STL_TRIANGLES=100` and `--max-triangles 100`.
    let ok_cli = partup_bin()
        .args(["info", big_path.to_str().unwrap(), "--json"])
        .env_remove("PARTUP_MAX_STL_TRIANGLES")
        .output()
        .unwrap();
    assert!(
        ok_cli.status.success(),
        "big STL CLI info failed: {}",
        String::from_utf8_lossy(&ok_cli.stderr)
    );
    let bj: Value = serde_json::from_slice(&ok_cli.stdout).unwrap();
    assert!((bj["volume_mm3"].as_f64().unwrap() - 1200.0).abs() < 1e-2);

    let env_cap = partup_bin()
        .args(["info", big_path.to_str().unwrap()])
        .env("PARTUP_MAX_STL_TRIANGLES", "100")
        .output()
        .unwrap();
    assert_eq!(env_cap.status.code(), Some(1));
    let env_err = String::from_utf8_lossy(&env_cap.stderr);
    assert!(
        env_err.contains("202800") && env_err.contains("100"),
        "expected count & limit via env var: {env_err}"
    );

    let flag_cap = partup_bin()
        .args(["info", big_path.to_str().unwrap(), "--max-triangles", "100"])
        .env_remove("PARTUP_MAX_STL_TRIANGLES")
        .output()
        .unwrap();
    assert_eq!(flag_cap.status.code(), Some(1));
    let flag_err = String::from_utf8_lossy(&flag_cap.stderr);
    assert!(
        flag_err.contains("202800") && flag_err.contains("100"),
        "expected count & limit via --max-triangles: {flag_err}"
    );

    // Invalid PARTUP_MAX_STL_TRIANGLES value fails cleanly and preserves E_USAGE on JSON commands.
    let bad_env = partup_bin()
        .args(["info", big_path.to_str().unwrap()])
        .env("PARTUP_MAX_STL_TRIANGLES", "0")
        .output()
        .unwrap();
    assert_eq!(bad_env.status.code(), Some(1));
    assert!(
        String::from_utf8_lossy(&bad_env.stderr).contains("PARTUP_MAX_STL_TRIANGLES"),
        "expected clear env var error"
    );

    let bad_env_json = partup_bin()
        .args(["audit", big_path.to_str().unwrap(), "--json"])
        .env("PARTUP_MAX_STL_TRIANGLES", "0")
        .output()
        .unwrap();
    assert_eq!(bad_env_json.status.code(), Some(1));
    let bej: Value = serde_json::from_slice(&bad_env_json.stdout).unwrap();
    assert_eq!(bej["ok"], false);
    assert_eq!(bej["errors"][0]["code"], "E_USAGE");

    // Simultaneous --max-triangles beats PARTUP_MAX_STL_TRIANGLES in both directions.
    let flag_beats_low_env = partup_bin()
        .args([
            "info",
            big_path.to_str().unwrap(),
            "--max-triangles",
            "300000",
            "--json",
        ])
        .env("PARTUP_MAX_STL_TRIANGLES", "10")
        .output()
        .unwrap();
    assert!(
        flag_beats_low_env.status.success(),
        "--max-triangles 300000 should override PARTUP_MAX_STL_TRIANGLES=10: {}",
        String::from_utf8_lossy(&flag_beats_low_env.stderr)
    );

    let flag_beats_high_env = partup_bin()
        .args(["info", big_path.to_str().unwrap(), "--max-triangles", "10"])
        .env("PARTUP_MAX_STL_TRIANGLES", "300000")
        .output()
        .unwrap();
    assert_eq!(flag_beats_high_env.status.code(), Some(1));
    let fbhe = String::from_utf8_lossy(&flag_beats_high_env.stderr);
    assert!(
        fbhe.contains("202800") && fbhe.contains("limit of 10"),
        "--max-triangles 10 should override PARTUP_MAX_STL_TRIANGLES=300000: {fbhe}"
    );

    // 5. Truncated binary STL and <4 triangles STL report explicit errors via CLI.
    let trunc_path = dir.path().join("truncated.stl");
    fs::write(&trunc_path, &big_bytes[..300]).unwrap();
    let trunc_out = partup_bin()
        .args(["info", trunc_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(trunc_out.status.code(), Some(1));
    let trunc_err = String::from_utf8_lossy(&trunc_out.stderr);
    assert!(
        trunc_err.contains("202800") && trunc_err.contains("300 bytes"),
        "expected declared & actual byte lengths: {trunc_err}"
    );

    let small_path = dir.path().join("two_tris.stl");
    let mut small = vec![0u8; 84 + 2 * 50];
    small[80..84].copy_from_slice(&2u32.to_le_bytes());
    fs::write(&small_path, &small).unwrap();
    let small_out = partup_bin()
        .args(["info", small_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(small_out.status.code(), Some(1));
    let small_err = String::from_utf8_lossy(&small_out.stderr);
    assert!(
        small_err.contains("2 triangle(s)") && small_err.contains("at least 4"),
        "expected <4 triangle diagnostic: {small_err}"
    );
}

#[test]
fn survey_stl_reports_unsupported_cleanly() {
    let dir = TempDir::new("stl_survey");
    let box_bytes = make_subdivided_box_binary_stl(20.0, 10.0, 6.0, 1, b"test box");
    let stl_path = dir.path().join("box.stl");
    fs::write(&stl_path, &box_bytes).unwrap();

    // Human mode
    let human = partup_bin()
        .args(["survey", stl_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(human.status.code(), Some(1));
    let herr = String::from_utf8_lossy(&human.stderr);
    assert!(
        herr.contains("not yet supported") && herr.contains("STL"),
        "expected clear unsupported message, got: {herr}"
    );
    assert!(
        !herr.contains("UTF-8"),
        "must not emit UTF-8 error on binary STL: {herr}"
    );

    // JSON mode and --compact JSON mode
    for extra in [&[][..], &["--compact"][..]] {
        let mut args = vec!["survey", stl_path.to_str().unwrap(), "--json"];
        args.extend_from_slice(extra);
        let out = partup_bin().args(&args).output().unwrap();
        assert_eq!(out.status.code(), Some(1));
        let j: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(j["ok"], false);
        assert_eq!(j["command"], "survey");
        let errs = j["errors"].as_array().unwrap();
        assert_eq!(errs.len(), 1);
        assert_eq!(errs[0]["code"], "E_UNSUPPORTED");
        let msg = errs[0]["message"].as_str().unwrap();
        assert!(msg.contains("not yet supported") && msg.contains("info"));
    }
}

#[test]
fn direct_stl_across_render_audit_inspect_diff_and_incompatible_flags() {
    let dir = TempDir::new("stl_cli_cmds");
    let part_a = dir.write(
        "box_a.part",
        "partdown 2\npart \"BoxA\" {\n  sketch s on xy { r = rect(20, 10) }\n  b = extrude(s, 6)\n}\n",
    );
    let step_a = dir.path().join("box_a.step");
    let stl_a = dir.path().join("box_a.stl");
    let stl_b = dir.path().join("box_b.stl");

    let build_a = partup_bin()
        .args([
            "build",
            part_a.to_str().unwrap(),
            "-o",
            step_a.to_str().unwrap(),
            "--stl",
            stl_a.to_str().unwrap(),
            "--force",
        ])
        .output()
        .unwrap();
    assert!(build_a.status.success());

    // Slightly taller box B as binary STL.
    let bytes_b = make_subdivided_box_binary_stl(20.0, 10.0, 10.0, 1, b"box_b");
    fs::write(&stl_b, &bytes_b).unwrap();

    // 1. render on .stl with --info and --audit
    let png_out = dir.path().join("box_a.png");
    let rend = partup_bin()
        .args([
            "render",
            stl_a.to_str().unwrap(),
            "-o",
            png_out.to_str().unwrap(),
            "--view",
            "sheet",
            "--info",
            "--audit",
            "--json",
            "--compact",
            "--force",
        ])
        .output()
        .unwrap();
    assert!(
        rend.status.success(),
        "render .stl failed: {}",
        String::from_utf8_lossy(&rend.stderr)
    );
    let rj: Value = serde_json::from_slice(&rend.stdout).unwrap();
    assert_eq!(rj["ok"], true);
    assert_eq!(rj["info"]["volume_mm3"], 1200.0);
    assert_eq!(rj["audit"]["solid_valid"], true);
    assert!(
        fs::read(&png_out)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );

    // 2. audit on .stl
    let aud = partup_bin()
        .args(["audit", stl_a.to_str().unwrap(), "--json", "--strict"])
        .output()
        .unwrap();
    assert!(
        aud.status.success(),
        "audit .stl failed: {}",
        String::from_utf8_lossy(&aud.stderr)
    );
    let aj: Value = serde_json::from_slice(&aud.stdout).unwrap();
    assert_eq!(aj["ok"], true);
    assert_eq!(aj["solid_valid"], true);
    assert_eq!(aj["solids"], 1);

    // 3. inspect on .stl (summary + --exact)
    let insp = partup_bin()
        .args([
            "inspect",
            stl_a.to_str().unwrap(),
            "--planes",
            "--info",
            "--audit",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(insp.status.success());
    let ij: Value = serde_json::from_slice(&insp.stdout).unwrap();
    assert_eq!(ij["ok"], true);
    assert_eq!(ij["counts"]["planes"], 12);
    assert_eq!(ij["planes"].as_array().unwrap().len(), 6);
    assert_eq!(ij["info"]["volume_mm3"], 1200.0);
    assert_eq!(ij["audit"]["solid_valid"], true);

    let exact = partup_bin()
        .args([
            "inspect",
            stl_a.to_str().unwrap(),
            "--exact",
            "--near",
            "0,0,6",
            "--radius",
            "2",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(exact.status.success());
    let ej: Value = serde_json::from_slice(&exact.stdout).unwrap();
    assert_eq!(ej["ok"], true);
    assert_eq!(ej["status"], "complete");
    assert!(ej["face_count"].as_u64().unwrap() >= 1);

    // 4. diff: .stl vs .stl (with --render) and .step vs .stl (unchanged)
    let diff_png = dir.path().join("diff.png");
    let diff_stls = partup_bin()
        .args([
            "diff",
            stl_a.to_str().unwrap(),
            stl_b.to_str().unwrap(),
            "--render",
            diff_png.to_str().unwrap(),
            "--json",
            "--force",
        ])
        .output()
        .unwrap();
    assert!(
        diff_stls.status.success(),
        "diff stl vs stl failed: {}",
        String::from_utf8_lossy(&diff_stls.stderr)
    );
    let dj: Value = serde_json::from_slice(&diff_stls.stdout).unwrap();
    assert_eq!(dj["ok"], true);
    assert_eq!(dj["unchanged"], false);
    assert!((dj["delta_volume_mm3"].as_f64().unwrap() - 800.0).abs() < 1e-3);
    assert!(dj.get("analysis").is_none());
    assert!(dj["warnings"].as_array().unwrap().is_empty());
    assert!(
        fs::read(&diff_png)
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );

    let diff_step_stl = partup_bin()
        .args([
            "diff",
            step_a.to_str().unwrap(),
            stl_a.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(diff_step_stl.status.success());
    let dsj: Value = serde_json::from_slice(&diff_step_stl.stdout).unwrap();
    assert_eq!(dsj["ok"], true);
    assert!(dsj["delta_volume_mm3"].as_f64().unwrap().abs() < 1e-3);
    assert_eq!(dsj["delta_solids"], 0);
    assert!(dsj.get("analysis").is_none());
    assert!(dsj["warnings"].as_array().unwrap().is_empty());

    // Self-diff of identical STL is unchanged: true.
    let diff_self_stl = partup_bin()
        .args([
            "diff",
            stl_a.to_str().unwrap(),
            stl_a.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(diff_self_stl.status.success());
    let dself: Value = serde_json::from_slice(&diff_self_stl.stdout).unwrap();
    assert_eq!(dself["ok"], true);
    assert_eq!(dself["unchanged"], true);

    // 5. Incompatible commands & flags on .stl produce clean diagnostics (never UTF-8 error).
    for (args, expected_code, must_contain) in [
        (vec!["check", stl_a.to_str().unwrap()], 1, "direct STL"),
        (vec!["build", stl_a.to_str().unwrap()], 1, "direct STL"),
        (
            vec!["heal", stl_a.to_str().unwrap(), "-o", "h.step"],
            2,
            ".step or .stp",
        ),
        (
            vec!["info", stl_a.to_str().unwrap(), "--set", "w=10"],
            2,
            ".part or .asm",
        ),
        (
            vec!["info", stl_a.to_str().unwrap(), "--pose", "open"],
            2,
            "assembly (.asm)",
        ),
        (
            vec!["inspect", stl_a.to_str().unwrap(), "--contract"],
            1,
            "assembly file",
        ),
        (
            vec![
                "diff",
                stl_a.to_str().unwrap(),
                stl_b.to_str().unwrap(),
                "--set",
                "w=10",
            ],
            2,
            ".part or .asm",
        ),
    ] {
        let out = partup_bin().args(&args).output().unwrap();
        assert_eq!(
            out.status.code(),
            Some(expected_code),
            "unexpected exit code for {args:?}: stderr={}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.contains(must_contain),
            "expected '{must_contain}' for {args:?}, got: {stderr}"
        );
        assert!(!stderr.contains("UTF-8"), "UTF-8 error leaked for {args:?}");
    }
}

#[test]
fn session_mcp_and_completions_support_stl() {
    let dir = TempDir::new("stl_session_mcp");
    let part_a = dir.write(
        "box_a.part",
        "partdown 2\npart \"BoxA\" {\n  sketch s on xy { r = rect(20, 10) }\n  b = extrude(s, 6)\n}\n",
    );
    let stl_a = dir.path().join("box_a.stl");
    let stl_b = dir.path().join("box_b.stl");
    fs::write(
        &stl_a,
        make_subdivided_box_binary_stl(20.0, 10.0, 6.0, 1, b"box_a"),
    )
    .unwrap();
    fs::write(
        &stl_b,
        make_subdivided_box_binary_stl(20.0, 10.0, 10.0, 1, b"box_b"),
    )
    .unwrap();

    // 1. Session JSONL: inspect (twice for cache), exact, survey->E_UNSUPPORTED,
    //    diff stl vs stl, build_verify_render rejects .stl path, build_verify_render diff_against .stl.
    let mut child = partup_bin()
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let mut stdin = child.stdin.take().unwrap();
        let reqs = [
            serde_json::json!({
                "id": 1,
                "op": "inspect",
                "params": {
                    "path": stl_a.to_str().unwrap(),
                    "planes": true,
                    "slices": "z:3",
                    "compact": false,
                }
            }),
            serde_json::json!({
                "id": 2,
                "op": "inspect",
                "params": {
                    "path": stl_a.to_str().unwrap(),
                    "exact": true,
                    "near": [0.0, 0.0, 6.0],
                    "radius": 2.0,
                }
            }),
            serde_json::json!({
                "id": 3,
                "op": "inspect",
                "params": {
                    "path": stl_a.to_str().unwrap(),
                    "survey": true,
                }
            }),
            serde_json::json!({
                "id": 4,
                "op": "diff",
                "params": {
                    "a": stl_a.to_str().unwrap(),
                    "b": stl_b.to_str().unwrap(),
                    "compact": false,
                }
            }),
            serde_json::json!({
                "id": 5,
                "op": "build_verify_render",
                "params": {
                    "path": stl_a.to_str().unwrap(),
                }
            }),
            serde_json::json!({
                "id": 6,
                "op": "build_verify_render",
                "params": {
                    "path": part_a.to_str().unwrap(),
                    "diff_against": stl_b.to_str().unwrap(),
                    "audit": false,
                }
            }),
            serde_json::json!({ "id": 7, "op": "shutdown" }),
        ];
        for r in reqs {
            writeln!(stdin, "{r}").unwrap();
        }
    }
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "session failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let replies: Vec<Value> = String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(replies.len(), 7);

    // inspect .stl
    assert_eq!(replies[0]["ok"], true, "reply[0]: {}", replies[0]);
    let r0 = &replies[0]["result"];
    assert!((r0["volume_mm3"].as_f64().unwrap() - 1200.0).abs() < 1e-3);
    assert_eq!(r0["slices"]["stations"].as_array().unwrap().len(), 3);
    // inspect --exact .stl (cache hit)
    assert_eq!(replies[1]["ok"], true, "reply[1]: {}", replies[1]);
    assert_eq!(replies[1]["result"]["status"], "complete");
    // inspect survey: true on .stl -> E_UNSUPPORTED
    assert_eq!(replies[2]["ok"], false);
    assert_eq!(replies[2]["result"]["errors"][0]["code"], "E_UNSUPPORTED");
    // diff a.stl vs b.stl
    assert_eq!(replies[3]["ok"], true, "reply[3]: {}", replies[3]);
    let r3 = &replies[3]["result"];
    assert_eq!(r3["unchanged"], false);
    assert!((r3["delta_volume_mm3"].as_f64().unwrap() - 800.0).abs() < 1e-3);
    assert!(r3.get("analysis").is_none());
    assert!(r3["warnings"].as_array().unwrap().is_empty());
    // build_verify_render rejects .stl primary path
    assert_eq!(replies[4]["ok"], false);
    assert_eq!(replies[4]["result"]["errors"][0]["code"], "E_USAGE");
    // build_verify_render with diff_against .stl
    assert_eq!(replies[5]["ok"], true, "reply[5]: {}", replies[5]);
    assert_eq!(replies[5]["result"]["diff"]["unchanged"], false);

    // 2. MCP tools/list mentions .stl on inspect & diff.
    let mut mcp = partup_bin()
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let mut stdin = mcp.stdin.take().unwrap();
        writeln!(
            stdin,
            "{}",
            serde_json::json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/list",
                "params": {}
            })
        )
        .unwrap();
    }
    let mcp_out = mcp.wait_with_output().unwrap();
    assert!(mcp_out.status.success());
    let mcp_resp: Value = serde_json::from_slice(&mcp_out.stdout).unwrap();
    let tools = mcp_resp["result"]["tools"].as_array().unwrap();
    let inspect_tool = tools.iter().find(|t| t["name"] == "inspect").unwrap();
    assert!(
        inspect_tool["inputSchema"]["properties"]["path"]["description"]
            .as_str()
            .unwrap()
            .contains(".stl")
    );
    let diff_tool = tools.iter().find(|t| t["name"] == "diff").unwrap();
    assert!(
        diff_tool["inputSchema"]["properties"]["a"]["description"]
            .as_str()
            .unwrap()
            .contains(".stl")
    );

    // 3. Shell completions include .stl for info/render/audit/inspect/diff (not survey/heal)
    //    and include --max-triangles across all 4 shells.
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let comp = partup_bin().args(["completions", shell]).output().unwrap();
        assert!(comp.status.success(), "completions {shell} failed");
        let script = String::from_utf8(comp.stdout).unwrap();
        let expected_flag = if shell == "fish" {
            "-l max-triangles"
        } else {
            "--max-triangles"
        };
        assert!(
            script.contains(expected_flag),
            "{shell} completion missing {expected_flag}"
        );
        if shell == "bash" {
            assert!(script.contains("model_stl)"));
            assert!(script.contains("*.step|*.stp|*.stl)"));
            assert!(script.contains("--max-import-bytes|--max-triangles|"));
        }
        if shell == "zsh" {
            assert!(script.contains("*.(part|asm|part.txt|asm.txt|step|stp|stl)"));
            // survey still excludes .stl
            assert!(script.contains("*.(part|asm|part.txt|asm.txt|step|stp)\""));
        }
    }
}

/// Encode raw triangle facets `[[[f32; 3]; 3]]` as a binary STL payload.
fn encode_raw_binary_stl(tris: &[[[f32; 3]; 3]]) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(84 + 50 * tris.len());
    let mut hdr = [0u8; 80];
    hdr[..16].copy_from_slice(b"test binary mesh");
    bytes.extend_from_slice(&hdr);
    bytes.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for &[a, b, c] in tris {
        bytes.extend_from_slice(&[0u8; 12]);
        for v in [a, b, c] {
            for coord in v {
                bytes.extend_from_slice(&coord.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&0u16.to_le_bytes());
    }
    bytes
}

/// Outward-oriented 12-triangle box `[x0..x1] x [y0..y1] x [z0..z1]`.
fn box_tris(lo: [f32; 3], hi: [f32; 3]) -> Vec<[[f32; 3]; 3]> {
    let [x0, y0, z0] = lo;
    let [x1, y1, z1] = hi;
    vec![
        // +Z (indices 0, 1)
        [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1]],
        [[x0, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        // -Z (indices 2, 3)
        [[x0, y0, z0], [x1, y1, z0], [x1, y0, z0]],
        [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0]],
        // +Y (indices 4, 5)
        [[x0, y1, z0], [x1, y1, z1], [x1, y1, z0]],
        [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
        // -Y (indices 6, 7)
        [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1]],
        [[x0, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        // +X (indices 8, 9)
        [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1]],
        [[x1, y0, z0], [x1, y1, z1], [x1, y0, z1]],
        // -X (indices 10, 11)
        [[x0, y0, z0], [x0, y1, z1], [x0, y1, z0]],
        [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
    ]
}

fn invert_tris(tris: &[[[f32; 3]; 3]]) -> Vec<[[f32; 3]; 3]> {
    tris.iter().map(|&[a, b, c]| [a, c, b]).collect()
}

#[test]
fn multi_component_hollow_void_inside_out_and_mixed_case_stl() {
    let dir = TempDir::new("stl_multi_void");

    // (a) Two disjoint bodies: a solid box + a drilled block (genus 0 + genus 1 = 1, 2 solids, 0 voids).
    let two_body_src = r#"partdown 2
part "TwoBodies" {
    sketch s1 on xy { a = rect(10, 10, center: [-15, 0]) }
    b1 = extrude(s1, 10)
    sketch s2 on xy { b = rect(14, 14, center: [15, 0]) }
    b2 = extrude(s2, 10)
    h = hole(b2.top, at: [15, 0], d: 6)
}
"#;
    let two_compiled =
        partup::compile(&partup::parse(two_body_src).unwrap(), &Default::default()).unwrap();
    let two_stl_exp = two_compiled.export_stl().unwrap();
    assert!(two_stl_exp.watertight);
    let two_stl = dir.path().join("TwoBodies.Stl");
    fs::write(&two_stl, &two_stl_exp.bytes).unwrap();
    // Mixed-case `.Stl` in `.part` import also exercises Fix 5.
    let wrap_two = dir.write(
        "wrap_two.part",
        "partdown 2\npart \"WrapTwo\" {\n  s = import(\"TwoBodies.Stl\")\n}\n",
    );

    let direct_two = partup_bin()
        .args(["info", two_stl.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        direct_two.status.success(),
        "direct two-body info failed: {}",
        String::from_utf8_lossy(&direct_two.stderr)
    );
    let wrap_two_out = partup_bin()
        .args(["info", wrap_two.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        wrap_two_out.status.success(),
        "wrapper two-body info failed: {}",
        String::from_utf8_lossy(&wrap_two_out.stderr)
    );
    let dtj: Value = serde_json::from_slice(&direct_two.stdout).unwrap();
    let wtj: Value = serde_json::from_slice(&wrap_two_out.stdout).unwrap();
    assert_eq!(dtj["solids"], 2);
    assert_eq!(dtj["topology"]["solids"], 2);
    assert_eq!(dtj["topology"]["shells"], 2);
    assert_eq!(dtj["topology"]["voids"], 0);
    assert_eq!(dtj["topology"]["genus"], 1);
    assert_eq!(dtj["topology"], wtj["topology"]);
    assert!(
        (dtj["volume_mm3"].as_f64().unwrap() - wtj["volume_mm3"].as_f64().unwrap()).abs() < 1e-4
    );

    // (b) Hollow shelled box (enclosed void cavity): solids == 1, voids == 1, shells == 2.
    let mut hollow_tris = box_tris([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
    hollow_tris.extend(invert_tris(&box_tris([2.0, 2.0, 2.0], [18.0, 18.0, 18.0])));
    let hollow_bytes = encode_raw_binary_stl(&hollow_tris);
    let hollow_stl = dir.path().join("hollow.stl");
    fs::write(&hollow_stl, &hollow_bytes).unwrap();
    let wrap_hollow = dir.write(
        "wrap_hollow.part",
        "partdown 2\npart \"WrapHollow\" {\n  s = import(\"hollow.stl\")\n}\n",
    );

    let dh = partup_bin()
        .args(["info", hollow_stl.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        dh.status.success(),
        "direct hollow info failed: {}",
        String::from_utf8_lossy(&dh.stderr)
    );
    let wh = partup_bin()
        .args(["info", wrap_hollow.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        wh.status.success(),
        "wrapper hollow info failed: {}",
        String::from_utf8_lossy(&wh.stderr)
    );
    let dhj: Value = serde_json::from_slice(&dh.stdout).unwrap();
    let whj: Value = serde_json::from_slice(&wh.stdout).unwrap();
    assert_eq!(dhj["solids"], 1);
    assert_eq!(dhj["topology"]["solids"], 1);
    assert_eq!(dhj["topology"]["voids"], 1);
    assert_eq!(dhj["topology"]["shells"], 2);
    assert_eq!(dhj["topology"], whj["topology"]);
    let expected_hollow_vol = 20.0_f64.powi(3) - 16.0_f64.powi(3);
    assert!((dhj["volume_mm3"].as_f64().unwrap() - expected_hollow_vol).abs() < 1e-3);
    assert!((whj["volume_mm3"].as_f64().unwrap() - expected_hollow_vol).abs() < 1e-3);

    // (c) Unenclosed inside-out box (single AND paired with a larger positive box) is rejected.
    let inv_single =
        encode_raw_binary_stl(&invert_tris(&box_tris([0.0, 0.0, 0.0], [10.0, 10.0, 10.0])));
    let inv_err = partup::load_stl(&inv_single, "inv_single")
        .unwrap_err()
        .to_string();
    assert!(
        inv_err.contains("inside out"),
        "expected inside-out rejection for single box: {inv_err}"
    );

    let mut mixed_inv = box_tris([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
    mixed_inv.extend(invert_tris(&box_tris([40.0, 0.0, 0.0], [45.0, 5.0, 5.0])));
    let mixed_inv_bytes = encode_raw_binary_stl(&mixed_inv);
    let mixed_err = partup::load_stl(&mixed_inv_bytes, "mixed_inv")
        .unwrap_err()
        .to_string();
    assert!(
        mixed_err.contains("inside out"),
        "expected inside-out rejection for unenclosed disjoint inverted box: {mixed_err}"
    );
}

#[test]
fn open_stl_axis_symmetric_rejection_and_truthful_audit() {
    let dir = TempDir::new("stl_open_audit");
    let full = box_tris([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);

    // Missing one triangle on +Z (idx 0), +Y (idx 4), and +X (idx 8) must ALL be rejected
    // symmetrically by load_stl (no silent voxel fabrication on missing ±X or ±Z walls!),
    // AND `partup audit` must return a structured AuditReport with `open_mesh_edges`.
    for (axis_label, drop_idx) in [("plus_z", 0usize), ("plus_y", 4usize), ("plus_x", 8usize)] {
        let open_tris: Vec<_> = full
            .iter()
            .enumerate()
            .filter(|&(i, _)| i != drop_idx)
            .map(|(_, &t)| t)
            .collect();
        let bytes = encode_raw_binary_stl(&open_tris);

        // load_stl must fail on every axis!
        assert!(
            partup::load_stl(&bytes, axis_label).is_err(),
            "open STL missing {axis_label} triangle must fail load_stl"
        );

        let path = dir.path().join(format!("open_{axis_label}.stl"));
        fs::write(&path, &bytes).unwrap();

        // `partup audit` without --strict exits 0 with passed: false, solid_valid: false, open_mesh_edges.
        let aud = partup_bin()
            .args(["audit", path.to_str().unwrap(), "--json"])
            .output()
            .unwrap();
        assert!(
            aud.status.success(),
            "audit {axis_label} without --strict should exit 0: {}",
            String::from_utf8_lossy(&aud.stderr)
        );
        let aj: Value = serde_json::from_slice(&aud.stdout).unwrap();
        assert_eq!(aj["ok"], true);
        assert_eq!(aj["passed"], false, "{axis_label}: {aj}");
        assert_eq!(aj["solid_valid"], false, "{axis_label}: {aj}");
        assert!(
            aj["warnings"]
                .as_array()
                .unwrap()
                .iter()
                .any(|w| w["code"] == "open_mesh_edges"),
            "expected open_mesh_edges warning for {axis_label}: {aj}"
        );

        // `partup audit --strict` exits 1 with E_AUDIT.
        let strict = partup_bin()
            .args(["audit", path.to_str().unwrap(), "--strict", "--json"])
            .output()
            .unwrap();
        assert_eq!(strict.status.code(), Some(1), "{axis_label} --strict");
        let sj: Value = serde_json::from_slice(&strict.stdout).unwrap();
        assert_eq!(sj["ok"], false);
        assert_eq!(sj["errors"][0]["code"], "E_AUDIT");
    }

    // Closed non-manifold pinch edge (two cubes sharing edge x=10,y=10,z=0..10):
    // even if voxel reconstruction succeeds, `partup audit --strict` MUST NOT falsely pass.
    let mut pinch_tris = box_tris([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    pinch_tris.extend(box_tris([10.0, 10.0, 0.0], [20.0, 20.0, 10.0]));
    let pinch_bytes = encode_raw_binary_stl(&pinch_tris);
    let pinch_path = dir.path().join("pinch.stl");
    fs::write(&pinch_path, &pinch_bytes).unwrap();

    let pinch_audit = partup_bin()
        .args(["audit", pinch_path.to_str().unwrap(), "--strict", "--json"])
        .output()
        .unwrap();
    assert_eq!(
        pinch_audit.status.code(),
        Some(1),
        "non-manifold pinch STL must fail audit --strict: {}",
        String::from_utf8_lossy(&pinch_audit.stdout)
    );
    let pj: Value = serde_json::from_slice(&pinch_audit.stdout).unwrap();
    assert_eq!(pj["solid_valid"], false);
    assert_eq!(pj["passed"], false);
    assert!(
        pj["warnings"].as_array().unwrap().iter().any(|w| {
            matches!(
                w["code"].as_str(),
                Some("non_manifold_mesh_edges" | "non_manifold_mesh_vertices" | "solid_invalid")
            )
        }),
        "expected non-manifold or solid_invalid warning: {pj}"
    );

    // Overlapping two-box STL ([0..10]^3 + [5..15]^3): must fail `audit --max-solids 2 --strict`
    // (not false-pass as 2 disjoint solids) and reconstruct true union volume (< 1950 mm³, not
    // double-counted 2000 mm³) on `load_stl`.
    let mut overlap_tris = box_tris([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    overlap_tris.extend(box_tris([5.0, 5.0, 5.0], [15.0, 15.0, 15.0]));
    let overlap_bytes = encode_raw_binary_stl(&overlap_tris);
    let overlap_path = dir.path().join("overlap.stl");
    fs::write(&overlap_path, &overlap_bytes).unwrap();

    let overlap_audit = partup_bin()
        .args([
            "audit",
            overlap_path.to_str().unwrap(),
            "--max-solids",
            "2",
            "--strict",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(
        overlap_audit.status.code(),
        Some(1),
        "overlapping two-box STL must fail audit --max-solids 2 --strict: {}",
        String::from_utf8_lossy(&overlap_audit.stdout)
    );
    let oj: Value = serde_json::from_slice(&overlap_audit.stdout).unwrap();
    assert_eq!(oj["solid_valid"], false);
    assert_eq!(oj["passed"], false);

    let overlap_loaded = partup::load_stl(&overlap_bytes, "overlap").unwrap();
    // True union volume = 1000 + 1000 - 125 = 1875 mm³ (never double-counted 2000 mm³).
    assert!(
        overlap_loaded.measurements().volume < 1950.0
            && overlap_loaded.measurements().volume > 1750.0,
        "expected reconstructed union volume ~1875 mm³, got {}",
        overlap_loaded.measurements().volume
    );
    let overlap_loaded_audit = overlap_loaded.audit(&partup::AuditOptions {
        max_solids: Some(2),
        ..Default::default()
    });
    assert!(!overlap_loaded_audit.solid_valid);
    assert!(!overlap_loaded_audit.passed);

    // Vertex-pinched two-box STL ([0..10]^3 + [10..20]^3 sharing only vertex (10,10,10)):
    // must fail `audit --max-solids 2 --strict` with `non_manifold_mesh_vertices`.
    let mut vpinch_tris = box_tris([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    vpinch_tris.extend(box_tris([10.0, 10.0, 10.0], [20.0, 20.0, 20.0]));
    let vpinch_bytes = encode_raw_binary_stl(&vpinch_tris);
    let vpinch_path = dir.path().join("vpinch.stl");
    fs::write(&vpinch_path, &vpinch_bytes).unwrap();

    let vpinch_audit = partup_bin()
        .args([
            "audit",
            vpinch_path.to_str().unwrap(),
            "--max-solids",
            "2",
            "--strict",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(
        vpinch_audit.status.code(),
        Some(1),
        "vertex-pinched two-box STL must fail audit --max-solids 2 --strict: {}",
        String::from_utf8_lossy(&vpinch_audit.stdout)
    );
    let vj: Value = serde_json::from_slice(&vpinch_audit.stdout).unwrap();
    assert_eq!(vj["solid_valid"], false);
    assert_eq!(vj["passed"], false);
    assert!(
        vj["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "non_manifold_mesh_vertices"),
        "expected non_manifold_mesh_vertices warning: {vj}"
    );
}
