use serde_json::{Value, json};
use std::{
    collections::HashMap,
    fs,
    io::{BufRead, BufReader, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::atomic::{AtomicU64, Ordering},
};

static SEQ: AtomicU64 = AtomicU64::new(0);

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        for _ in 0..1024 {
            let id = SEQ.fetch_add(1, Ordering::Relaxed);
            let dir = base.join(format!("partup-stl-{tag}-{pid}-{id}"));
            if fs::create_dir(&dir).is_ok() {
                return Self(dir);
            }
        }
        panic!("could not allocate temp dir");
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[derive(Debug)]
struct ParsedFacet {
    normal: [f32; 3],
    verts: [[f32; 3]; 3],
}

fn parse_binary_stl(bytes: &[u8]) -> (Vec<u8>, Vec<ParsedFacet>) {
    assert!(bytes.len() >= 84, "binary STL too short: {}", bytes.len());
    let header = bytes[..80].to_vec();
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(
        bytes.len(),
        84 + count * 50,
        "binary STL byte length must equal 84 + 50 * triangles"
    );
    let mut facets = Vec::with_capacity(count);
    let mut off = 84;
    for _ in 0..count {
        let read_f32 = |o: usize| f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let normal = [read_f32(off), read_f32(off + 4), read_f32(off + 8)];
        let v0 = [read_f32(off + 12), read_f32(off + 16), read_f32(off + 20)];
        let v1 = [read_f32(off + 24), read_f32(off + 28), read_f32(off + 32)];
        let v2 = [read_f32(off + 36), read_f32(off + 40), read_f32(off + 44)];
        let attr = u16::from_le_bytes(bytes[off + 48..off + 50].try_into().unwrap());
        assert_eq!(attr, 0, "attribute byte count should be 0");
        facets.push(ParsedFacet {
            normal,
            verts: [v0, v1, v2],
        });
        off += 50;
    }
    (header, facets)
}

fn parse_ascii_stl(bytes: &[u8]) -> Vec<ParsedFacet> {
    let text = std::str::from_utf8(bytes).expect("ASCII STL must be valid UTF-8");
    let lines: Vec<&str> = text
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .collect();
    assert!(lines.first().is_some_and(|l| l.starts_with("solid ")));
    assert!(lines.last().is_some_and(|l| l.starts_with("endsolid ")));
    let mut facets = Vec::new();
    let mut i = 1;
    while i < lines.len() - 1 {
        let fparts: Vec<&str> = lines[i].split_whitespace().collect();
        assert_eq!(fparts.len(), 5, "facet normal line: {}", lines[i]);
        assert_eq!(fparts[0], "facet");
        assert_eq!(fparts[1], "normal");
        let normal = [
            fparts[2].parse::<f32>().unwrap(),
            fparts[3].parse::<f32>().unwrap(),
            fparts[4].parse::<f32>().unwrap(),
        ];
        assert_eq!(lines[i + 1], "outer loop");
        let mut verts = [[0.0f32; 3]; 3];
        for k in 0..3 {
            let vparts: Vec<&str> = lines[i + 2 + k].split_whitespace().collect();
            assert_eq!(vparts.len(), 4, "vertex line: {}", lines[i + 2 + k]);
            assert_eq!(vparts[0], "vertex");
            verts[k] = [
                vparts[1].parse::<f32>().unwrap(),
                vparts[2].parse::<f32>().unwrap(),
                vparts[3].parse::<f32>().unwrap(),
            ];
        }
        assert_eq!(lines[i + 5], "endloop");
        assert_eq!(lines[i + 6], "endfacet");
        facets.push(ParsedFacet { normal, verts });
        i += 7;
    }
    facets
}

fn check_stl_invariants(facets: &[ParsedFacet]) -> (f64, [[f64; 3]; 2], bool) {
    assert!(!facets.is_empty(), "STL must have at least one triangle");
    let mut half_edges: HashMap<([u32; 3], [u32; 3]), usize> = HashMap::new();
    let mut signed_vol6 = 0.0_f64;
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];

    let key = |v: [f32; 3]| -> [u32; 3] {
        let norm0 = |x: f32| if x == 0.0 { 0.0_f32 } else { x };
        [
            norm0(v[0]).to_bits(),
            norm0(v[1]).to_bits(),
            norm0(v[2]).to_bits(),
        ]
    };

    for f in facets {
        for v in f.verts {
            for axis in 0..3 {
                let x = f64::from(v[axis]);
                assert!(x.is_finite());
                bmin[axis] = bmin[axis].min(x);
                bmax[axis] = bmax[axis].max(x);
            }
        }
        let v0 = f.verts[0].map(f64::from);
        let v1 = f.verts[1].map(f64::from);
        let v2 = f.verts[2].map(f64::from);
        let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
        let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
        let cross = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let clen = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        let n = f.normal.map(f64::from);
        let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if clen > 1e-10 {
            assert!(
                (nlen - 1.0).abs() < 1e-4,
                "facet normal must be unit length, got {nlen}"
            );
            let dot = (n[0] * cross[0] + n[1] * cross[1] + n[2] * cross[2]) / clen;
            assert!(
                dot > 0.999,
                "facet normal must align with outward CCW cross product, dot={dot}"
            );
        }
        // Signed tetrahedron volume * 6 = v0 · (v1 × v2)
        let v1xv2 = [
            v1[1] * v2[2] - v1[2] * v2[1],
            v1[2] * v2[0] - v1[0] * v2[2],
            v1[0] * v2[1] - v1[1] * v2[0],
        ];
        signed_vol6 += v0[0] * v1xv2[0] + v0[1] * v1xv2[1] + v0[2] * v1xv2[2];

        let k0 = key(f.verts[0]);
        let k1 = key(f.verts[1]);
        let k2 = key(f.verts[2]);
        assert!(k0 != k1 && k1 != k2 && k2 != k0, "no collapsed STL facets");
        for edge in [(k0, k1), (k1, k2), (k2, k0)] {
            *half_edges.entry(edge).or_insert(0) += 1;
        }
    }

    let watertight = half_edges
        .iter()
        .all(|(&(u, v), &c)| c == 1 && half_edges.get(&(v, u)) == Some(&1));
    (signed_vol6 / 6.0, [bmin, bmax], watertight)
}

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
}

#[test]
fn library_binary_and_ascii_stl_geometry_watertight_and_preview_parity() {
    let box_src = r#"
partdown 2
part "TestBox" {
    sketch base on xy {
        outline = rect(20, 10)
    }
    body = extrude(base, 6)
}
"#;
    let part = partup::parse(box_src).unwrap();
    let compiled = partup::compile(&part, &Default::default()).unwrap();

    let bin = compiled.export_stl().unwrap();
    assert!(bin.watertight, "box STL must be watertight");
    assert!(bin.warnings.is_empty());

    let (header, facets) = parse_binary_stl(&bin.bytes);
    assert!(
        !header.starts_with(b"solid "),
        "binary STL header must not start with 'solid '"
    );
    assert!(
        header.starts_with(b"PartUp binary STL (mm)"),
        "unexpected binary STL header"
    );
    assert_eq!(facets.len(), bin.triangles);

    let (vol, [bmin, bmax], wt) = check_stl_invariants(&facets);
    assert!(wt);
    assert!(
        (vol - 1200.0).abs() < 1e-2,
        "signed volume {vol} should match 20*10*6 = 1200 mm^3"
    );
    for (got, exp) in [
        (bmin[0], -10.0),
        (bmin[1], -5.0),
        (bmin[2], 0.0),
        (bmax[0], 10.0),
        (bmax[1], 5.0),
        (bmax[2], 6.0),
    ] {
        assert!((got - exp).abs() < 1e-4, "bbox got {got}, expected {exp}");
    }

    // Preview::export_stl produces bit-identical output without re-tessellating.
    let preview = compiled.prepare_preview().unwrap();
    let from_preview = preview.export_stl(&compiled.model().name, false).unwrap();
    assert_eq!(from_preview.bytes, bin.bytes);
    assert_eq!(from_preview.triangles, bin.triangles);
    assert!(from_preview.watertight);

    // ASCII STL matches triangle count, signed volume, and watertightness.
    let ascii = compiled
        .export_stl_with(&partup::StlOptions {
            mesh_tol_mm: None,
            ascii: true,
        })
        .unwrap();
    assert!(ascii.watertight);
    assert_eq!(ascii.triangles, bin.triangles);
    let ascii_facets = parse_ascii_stl(&ascii.bytes);
    assert_eq!(ascii_facets.len(), bin.triangles);
    let (avol, _, awt) = check_stl_invariants(&ascii_facets);
    assert!(awt);
    assert!((avol - 1200.0).abs() < 1e-2);

    // Invalid mesh_tol_mm is rejected cleanly.
    for bad in [0.0, -0.5, f64::NAN, f64::INFINITY] {
        assert!(
            compiled
                .export_stl_with(&partup::StlOptions {
                    mesh_tol_mm: Some(bad),
                    ascii: false,
                })
                .is_err(),
            "expected error for mesh_tol_mm={bad}"
        );
    }
}

#[test]
fn library_curved_filleted_part_and_mesh_tol_refinement() {
    let src = r#"
partdown 2
part "CurvedBracket" {
    sketch base on xy {
        outline = rect(36, 22, corner: 4)
    }
    body = extrude(base, 8)
    bores = hole(body.top, at: [[-10, 0], [10, 0]], d: 6)
    edge_break = fillet(edges(body.top), 1.2)
}
"#;
    let part = partup::parse(src).unwrap();
    let compiled = partup::compile(&part, &Default::default()).unwrap();
    let ref_vol = compiled.model().measurements().volume;

    let default_stl = compiled.export_stl().unwrap();
    assert!(default_stl.watertight);
    let (_, default_facets) = parse_binary_stl(&default_stl.bytes);
    let (vol, _, wt) = check_stl_invariants(&default_facets);
    assert!(wt);
    assert!(
        ((vol - ref_vol) / ref_vol).abs() < 0.01,
        "STL volume {vol} vs B-rep volume {ref_vol}"
    );

    let coarse = compiled
        .export_stl_with(&partup::StlOptions {
            mesh_tol_mm: Some(0.25),
            ascii: false,
        })
        .unwrap();
    let fine = compiled
        .export_stl_with(&partup::StlOptions {
            mesh_tol_mm: Some(0.005),
            ascii: false,
        })
        .unwrap();
    assert!(coarse.watertight);
    assert!(fine.watertight);
    assert!(
        fine.triangles > coarse.triangles,
        "finer mesh_tol ({} tris) should exceed coarser ({} tris)",
        fine.triangles,
        coarse.triangles
    );
}

#[test]
fn cli_build_stl_auto_format_dual_export_and_validation() {
    let dir = TempDir::new("cli");
    let part_path = dir.path().join("plate.part");
    fs::write(
        &part_path,
        r#"partdown 2
part "Plate" {
    sketch s on xy { outline = rect(30, 20, corner: 2) }
    body = extrude(s, 5)
    bores = hole(body.top, at: [0, 0], d: 6)
}
"#,
    )
    .unwrap();

    // 1. Auto-select binary STL from -o *.stl
    let stl_out = dir.path().join("plate.stl");
    let out = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            stl_out.to_str().unwrap(),
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let j: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(j["ok"], true);
    assert_eq!(j["output"], stl_out.to_string_lossy().as_ref());
    assert_eq!(j["stl_output"], stl_out.to_string_lossy().as_ref());
    assert_eq!(j["watertight"], true);
    let tris = j["triangles"].as_u64().unwrap() as usize;
    let stl_bytes = j["stl_bytes"].as_u64().unwrap() as usize;
    assert_eq!(stl_bytes, 84 + 50 * tris);
    let raw = fs::read(&stl_out).unwrap();
    assert_eq!(raw.len(), stl_bytes);
    let (_, facets) = parse_binary_stl(&raw);
    let (_, _, wt) = check_stl_invariants(&facets);
    assert!(wt);

    // 2. Existing STL file refused without --force, replaced with --force
    let refuse = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            stl_out.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(!refuse.status.success());
    let rj: Value = serde_json::from_slice(&refuse.stdout).unwrap();
    assert_eq!(rj["errors"][0]["code"], "E_EXISTS");

    let forced = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            stl_out.to_str().unwrap(),
            "--force",
            "--ascii",
            "--mesh-tol",
            "0.05",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(forced.status.success());
    let fj: Value = serde_json::from_slice(&forced.stdout).unwrap();
    assert_eq!(fj["watertight"], true);
    let ascii_raw = fs::read(&stl_out).unwrap();
    let ascii_facets = parse_ascii_stl(&ascii_raw);
    assert_eq!(
        ascii_facets.len(),
        fj["triangles"].as_u64().unwrap() as usize
    );

    // 3. --format stl without -o writes <input>.stl by default
    let fmt_only_part = dir.path().join("default_fmt.part");
    fs::copy(&part_path, &fmt_only_part).unwrap();
    let fmt_out = Command::new(partup_bin())
        .args([
            "build",
            fmt_only_part.to_str().unwrap(),
            "--format",
            "stl",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(fmt_out.status.success());
    let expected_default = dir.path().join("default_fmt.stl");
    assert!(expected_default.is_file());
    let dfj: Value = serde_json::from_slice(&fmt_out.stdout).unwrap();
    assert_eq!(
        dfj["stl_output"],
        expected_default.to_string_lossy().as_ref()
    );

    // 4. Dual single-pass STEP + STL + PNG + --verify
    let step_out = dir.path().join("dual.step");
    let dual_stl = dir.path().join("dual.stl");
    let png_out = dir.path().join("dual.png");
    let dual = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            step_out.to_str().unwrap(),
            "--stl",
            dual_stl.to_str().unwrap(),
            "--render",
            png_out.to_str().unwrap(),
            "--verify",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        dual.status.success(),
        "dual stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&dual.stdout),
        String::from_utf8_lossy(&dual.stderr)
    );
    let dj: Value = serde_json::from_slice(&dual.stdout).unwrap();
    assert_eq!(dj["ok"], true);
    assert_eq!(dj["valid_step"], true);
    assert_eq!(dj["output"], step_out.to_string_lossy().as_ref());
    assert_eq!(dj["stl_output"], dual_stl.to_string_lossy().as_ref());
    assert_eq!(dj["render_output"], png_out.to_string_lossy().as_ref());
    assert_eq!(dj["watertight"], true);
    assert!(step_out.is_file());
    assert!(dual_stl.is_file());
    assert!(png_out.is_file());
    assert!(
        fs::read_to_string(&step_out)
            .unwrap()
            .contains("ISO-10303-21")
    );
    assert_eq!(&fs::read(&png_out).unwrap()[..8], b"\x89PNG\r\n\x1a\n");

    // 5. Default STEP build remains unchanged (no stl_output key)
    let plain_step = dir.path().join("plain.step");
    let plain = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            plain_step.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(plain.status.success());
    let pj: Value = serde_json::from_slice(&plain.stdout).unwrap();
    assert!(pj.get("stl_output").is_none());

    // 5b. Compose STL with --flag=value, repeatable --out VIEW:PATH, --info, and --audit
    let multi_stl = dir.path().join("multi.stl");
    let multi_iso = dir.path().join("multi_iso.png");
    let multi_la = dir.path().join("multi_la.png");
    let multi = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            &format!("-o={}", multi_stl.to_str().unwrap()),
            "--format=stl",
            &format!("--out=iso:{}", multi_iso.to_str().unwrap()),
            &format!("--out=lineart:{}", multi_la.to_str().unwrap()),
            "--info",
            "--audit",
            "--json",
            "--compact",
        ])
        .output()
        .unwrap();
    assert!(
        multi.status.success(),
        "multi stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&multi.stdout),
        String::from_utf8_lossy(&multi.stderr)
    );
    let mj: Value = serde_json::from_slice(&multi.stdout).unwrap();
    assert_eq!(mj["ok"], true);
    assert_eq!(mj["stl_output"], multi_stl.to_string_lossy().as_ref());
    assert_eq!(mj["watertight"], true);
    assert!(mj.get("info").is_some());
    assert!(mj.get("audit").is_some());
    assert_eq!(mj["render_outputs"].as_array().unwrap().len(), 2);
    assert!(multi_stl.is_file());
    assert!(multi_iso.is_file());
    assert!(multi_la.is_file());

    // 5c. STL-only build on a part declaring semantic PMI (with no metadata/frames) warns about omitted PMI
    let pmi_part = dir.path().join("pmi_only.part");
    fs::write(
        &pmi_part,
        r#"partdown 2
part "PmiOnly" {
    sketch s on xy { outline = rect(20, 12) }
    body = extrude(s, 8)
    datum A = face(body.bottom)
}
"#,
    )
    .unwrap();
    let pmi_stl = dir.path().join("pmi_only.stl");
    let pmi_out = Command::new(partup_bin())
        .args([
            "build",
            pmi_part.to_str().unwrap(),
            "-o",
            pmi_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(pmi_out.status.success());
    let pmij: Value = serde_json::from_slice(&pmi_out.stdout).unwrap();
    let pmi_warns = pmij["warnings"].as_array().unwrap();
    assert!(
        pmi_warns
            .iter()
            .any(|w| w.as_str().unwrap_or("").contains("omitted from STL")),
        "expected STL PMI omission warning, got {pmi_warns:?}"
    );

    // --stl=PATH and --mesh-tol=VALUE inline syntax
    let eq_step = dir.path().join("eq.step");
    let eq_stl = dir.path().join("eq.stl");
    let eq_out = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            &format!("-o={}", eq_step.to_str().unwrap()),
            &format!("--stl={}", eq_stl.to_str().unwrap()),
            "--mesh-tol=0.05",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(eq_out.status.success());
    assert!(eq_step.is_file());
    assert!(eq_stl.is_file());

    // 6. Strict usage validation (no silent drops)
    let bad_cases: &[(&[&str], &str)] = &[
        (&["-o", "a.step", "--ascii"], "--ascii requires STL"),
        (&["-o", "a.stl", "--mesh-tol", "1e-9"], "1e-5..=1e6"),
        (&["-o", "a.stl", "--mesh-tol", "1e9"], "1e-5..=1e6"),
        (&["-o", "a.stl", "--ascii=true"], "does not take a value"),
        (
            &["-o", "a.step", "--mesh-tol", "0.1"],
            "--mesh-tol requires STL",
        ),
        (&["-o", "a.stl", "--mesh-tol", "0"], "positive finite"),
        (&["-o", "a.stl", "--verify"], "--verify"),
        (&["-o", "a.stl", "--ap242"], "--ap242"),
        (&["-o", "a.stl", "--format", "step"], "conflicts"),
        (&["-o", "a.step", "--format", "stl"], "conflicts"),
        (
            &["-o", "a.stl", "--stl", "b.stl"],
            "--stl cannot be combined",
        ),
        (&["-o", "same.step", "--stl", "same.step"], "must differ"),
        (
            &["-o", "a.step", "--stl", "same.stl", "--render", "same.stl"],
            "must differ",
        ),
        (
            &["-o", "a.step", "--stl", "same.stl", "--out", "iso:same.stl"],
            "duplicate output path",
        ),
    ];
    for (extra, needle) in bad_cases {
        let mut args = vec!["build", part_path.to_str().unwrap()];
        args.extend_from_slice(extra);
        let res = Command::new(partup_bin()).args(&args).output().unwrap();
        assert_eq!(
            res.status.code(),
            Some(2),
            "expected exit 2 for {args:?}, got {:?}",
            res.status.code()
        );
        let err = String::from_utf8_lossy(&res.stderr);
        assert!(
            err.contains(needle),
            "expected stderr containing '{needle}' for {args:?}, got: {err}"
        );
    }

    // 7. Completions expose all new build STL flags across all shells
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let comp = Command::new(partup_bin())
            .args(["completions", shell])
            .output()
            .unwrap();
        assert!(comp.status.success());
        let text = String::from_utf8_lossy(&comp.stdout);
        for flag in ["format", "stl", "mesh-tol", "ascii"] {
            let needle = if shell == "fish" {
                format!("-l {flag}")
            } else {
                format!("--{flag}")
            };
            assert!(
                text.contains(&needle),
                "{shell} completion missing {needle}"
            );
        }
    }
}

#[test]
fn session_and_mcp_build_verify_render_output_stl_and_atomic_rollback() {
    let dir = TempDir::new("session");
    let stl_path = dir.path().join("jig.stl");
    let ascii_stl_path = dir.path().join("jig_ascii.stl");
    let rollback_stl = dir.path().join("never_written.stl");
    let jig_src = include_str!("../examples/jig.part");

    let mut child = Command::new(partup_bin())
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    let mut reader = BufReader::new(child.stdout.take().unwrap());

    let mut stderr = child.stderr.take().unwrap();
    let mut send = |op: &str, params: Value| -> Value {
        let req = json!({ "op": op, "params": params });
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        let n = reader.read_line(&mut line).unwrap();
        if n == 0 {
            let mut err_s = String::new();
            let _ = std::io::Read::read_to_string(&mut stderr, &mut err_s);
            panic!("unexpected EOF on op={op}; stderr={err_s}");
        }
        let envelope: Value = serde_json::from_str(&line).expect("valid JSON reply");
        envelope["result"].clone()
    };

    // 1. Shared tessellation: renders + output_stl + audit on multi-feature jig.part
    let r1 = send(
        "build_verify_render",
        json!({
            "source": jig_src,
            "audit": true,
            "output_stl": stl_path.to_str().unwrap(),
            "renders": [{ "view": "iso", "inline_base64": true }],
            "compact": true,
        }),
    );
    assert_eq!(r1["ok"], true, "reply: {r1}");
    assert_eq!(r1["stl_output"], stl_path.to_string_lossy().as_ref());
    assert_eq!(r1["watertight"], true);
    let tris = r1["triangles"].as_u64().unwrap() as usize;
    assert_eq!(r1["stl_bytes"].as_u64().unwrap() as usize, 84 + 50 * tris);
    assert_eq!(r1["renders"].as_array().unwrap().len(), 1);
    let raw = fs::read(&stl_path).unwrap();
    let (_, facets) = parse_binary_stl(&raw);
    let (_, _, wt) = check_stl_invariants(&facets);
    assert!(wt);

    // 2. Explicit mesh_tol_mm + stl_ascii on warm session
    let r2 = send(
        "build_verify_render",
        json!({
            "source": jig_src,
            "audit": false,
            "output_stl": ascii_stl_path.to_str().unwrap(),
            "mesh_tol_mm": 0.05,
            "stl_ascii": true,
        }),
    );
    assert_eq!(r2["ok"], true, "reply: {r2}");
    assert_eq!(r2["watertight"], true);
    let ascii_facets = parse_ascii_stl(&fs::read(&ascii_stl_path).unwrap());
    assert_eq!(
        ascii_facets.len(),
        r2["triangles"].as_u64().unwrap() as usize
    );

    // 3. Atomic rollback when a design check fails: STL must NOT be written
    let failing_src = r#"partdown 2
part "TooWide" {
    sketch s on xy { outline = rect(40, 20) }
    body = extrude(s, 5)
    check size.x <= 10
}
"#;
    let r3 = send(
        "build_verify_render",
        json!({
            "source": failing_src,
            "output_stl": rollback_stl.to_str().unwrap(),
        }),
    );
    assert_eq!(r3["ok"], false);
    assert!(
        !rollback_stl.exists(),
        "STL must not be written when checks fail"
    );
    assert!(r3.get("stl_output").is_none());

    // 4. Validation errors in session
    let bad_tol = send(
        "build_verify_render",
        json!({
            "source": jig_src,
            "mesh_tol_mm": 0.1,
        }),
    );
    assert_eq!(bad_tol["ok"], false);
    assert_eq!(bad_tol["errors"][0]["code"], "E_USAGE");

    let bad_ascii = send(
        "build_verify_render",
        json!({
            "source": jig_src,
            "stl_ascii": true,
        }),
    );
    assert_eq!(bad_ascii["ok"], false);
    assert_eq!(bad_ascii["errors"][0]["code"], "E_USAGE");

    let existing_no_force = send(
        "build_verify_render",
        json!({
            "source": jig_src,
            "output_stl": stl_path.to_str().unwrap(),
        }),
    );
    assert_eq!(existing_no_force["ok"], false);
    assert_eq!(existing_no_force["errors"][0]["code"], "E_EXISTS");

    let _ = send("shutdown", json!({}));
    let status = child.wait().unwrap();
    assert!(status.success());

    // 5. MCP tools/list exposes output_stl, mesh_tol_mm, stl_ascii
    let mut mcp = Command::new(partup_bin())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let mut min = mcp.stdin.take().unwrap();
        writeln!(
            min,
            "{}",
            json!({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"test","version":"1"}}})
        )
        .unwrap();
        writeln!(
            min,
            "{}",
            json!({"jsonrpc":"2.0","id":2,"method":"tools/list","params":{}})
        )
        .unwrap();
    }
    let mcp_out = mcp.wait_with_output().unwrap();
    assert!(mcp_out.status.success());
    let stdout = String::from_utf8(mcp_out.stdout).unwrap();
    let list_line = stdout.lines().nth(1).expect("tools/list response");
    let list_json: Value = serde_json::from_str(list_line).unwrap();
    let bvr = list_json["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "build_verify_render")
        .expect("build_verify_render tool");
    let props = &bvr["inputSchema"]["properties"];
    assert!(props.get("output_stl").is_some());
    assert!(props.get("mesh_tol_mm").is_some());
    assert!(props.get("stl_ascii").is_some());
}

#[test]
fn assembly_and_loaded_step_stl_export_and_cli_watch_build_stl() {
    let dir = TempDir::new("asm");
    let base_path = dir.path().join("base.part");
    let cap_path = dir.path().join("cap.part");
    let asm_path = dir.path().join("pair.asm");
    fs::write(
        &base_path,
        r#"partdown 2
part "Base" {
    sketch s on xy { outline = rect(10, 10) }
    body = extrude(s, 10)
    frame top = place(body.top, at: [0, 0])
}
"#,
    )
    .unwrap();
    fs::write(
        &cap_path,
        r#"partdown 2
part "Cap" {
    sketch s on xy { outline = rect(6, 6) }
    body = extrude(s, 10)
    frame bot = place(body.bottom, at: [0, 0])
}
"#,
    )
    .unwrap();
    fs::write(
        &asm_path,
        r#"partdown 2
assembly "Pair" {
    use a = part("base.part")
    use b = part("cap.part")
    joint stack = fixed(a.top, b.bot, same_way: true)
}
"#,
    )
    .unwrap();

    // Assembly CLI STL export (-o *.stl)
    let asm_stl = dir.path().join("pair.stl");
    let out = Command::new(partup_bin())
        .args([
            "build",
            asm_path.to_str().unwrap(),
            "-o",
            asm_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "asm stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let aj: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(aj["ok"], true);
    assert_eq!(aj["watertight"], true);
    let (_, facets) = parse_binary_stl(&fs::read(&asm_stl).unwrap());
    let (vol, _, wt) = check_stl_invariants(&facets);
    assert!(wt);
    assert!(
        (vol - 1360.0).abs() < 1.0,
        "10x10x10 + 6x6x10 blocks should have volume 1360 mm^3, got {vol}"
    );

    // LoadedStep::export_stl round-trip
    let part = partup::parse(&fs::read_to_string(&base_path).unwrap()).unwrap();
    let compiled = partup::compile(&part, &Default::default()).unwrap();
    let step_text = compiled.export_step().unwrap();
    let loaded = partup::load_step(step_text.as_bytes(), "Base").unwrap();
    let step_stl = loaded.export_stl().unwrap();
    assert!(step_stl.watertight);
    let (_, sfacets) = parse_binary_stl(&step_stl.bytes);
    let (svol, _, swt) = check_stl_invariants(&sfacets);
    assert!(swt);
    assert!((svol - 1000.0).abs() < 0.5);

    // Watch-mode STL build (--watch --json -o *.stl)
    let watch_stl = dir.path().join("watch_base.stl");
    let mut watcher = Command::new(partup_bin())
        .args([
            "build",
            base_path.to_str().unwrap(),
            "-o",
            watch_stl.to_str().unwrap(),
            "--watch",
            "--json",
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let w_stdout = watcher.stdout.take().unwrap();
    let (tx, rx) = std::sync::mpsc::channel::<String>();
    std::thread::spawn(move || {
        let reader = BufReader::new(w_stdout);
        for line in reader.lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    let first_line = rx
        .recv_timeout(std::time::Duration::from_secs(15))
        .expect("timed out waiting for --watch STL build event");
    let _ = watcher.kill();
    let _ = watcher.wait();
    let wj: Value = serde_json::from_str(&first_line)
        .unwrap_or_else(|e| panic!("invalid watch JSON: {e}\n{first_line}"));
    assert_eq!(wj["event"], "rebuild");
    assert_eq!(wj["ok"], true);
    assert_eq!(wj["watertight"], true);
    assert_eq!(wj["stl_output"], watch_stl.to_string_lossy().as_ref());
    let (_, wfacets) = parse_binary_stl(&fs::read(&watch_stl).unwrap());
    let (wvol, _, wwt) = check_stl_invariants(&wfacets);
    assert!(wwt);
    assert!((wvol - 1000.0).abs() < 0.5);
}
