//! Clean-room integration tests for:
//! - #335: Per-solid `volume_mm3`, `bbox_min_mm`, `bbox_max_mm`, and `name` in `topology.per_solid`
//!   across `.asm`, hierarchical `.step`, multi-solid `.part`, and multi-component `.stl`,
//!   plus the opposite-normal air-cut warning hint.
//! - #336: Strictly intra-solid `min_wall`, separate inter-solid proximity summary
//!   (`inter_solid_min_clearance_mm`, `touching_pairs`, `interfering_pairs`),
//!   and assembly-aware `partup audit` defaults + `--assembly` flag.

use partup::{AuditOptions, compile, parse};
use serde_json::Value;
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
    sync::atomic::{AtomicU64, Ordering},
};

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let base = if cfg!(unix) {
            PathBuf::from("/tmp")
        } else {
            std::env::temp_dir()
        };
        let dir = base.join(format!("partup-335-336-{tag}-{}-{n}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn write(&self, rel: &str, contents: &str) -> PathBuf {
        let p = self.0.join(rel);
        fs::write(&p, contents).unwrap();
        p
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

fn run_cli(dir: &Path, args: &[&str]) -> (i32, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(dir)
        .args(args)
        .output()
        .expect("run partup binary");
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

fn run_cli_json(dir: &Path, args: &[&str]) -> (i32, Value, String) {
    let (code, stdout, stderr) = run_cli(dir, args);
    let parsed: Value = serde_json::from_str(&stdout).unwrap_or_else(|e| {
        panic!(
            "invalid JSON from {args:?} (exit {code}): {e}\nstdout:\n{stdout}\nstderr:\n{stderr}"
        )
    });
    (code, parsed, stderr)
}

fn box_tris(lo: [f32; 3], hi: [f32; 3], inward: bool) -> Vec<[[f32; 3]; 3]> {
    let v = [
        [lo[0], lo[1], lo[2]], // 0
        [hi[0], lo[1], lo[2]], // 1
        [hi[0], hi[1], lo[2]], // 2
        [lo[0], hi[1], lo[2]], // 3
        [lo[0], lo[1], hi[2]], // 4
        [hi[0], lo[1], hi[2]], // 5
        [hi[0], hi[1], hi[2]], // 6
        [lo[0], hi[1], hi[2]], // 7
    ];
    let quads: [[usize; 4]; 6] = [
        [0, 3, 2, 1], // -Z
        [4, 5, 6, 7], // +Z
        [0, 1, 5, 4], // -Y
        [2, 3, 7, 6], // +Y
        [0, 4, 7, 3], // -X
        [1, 2, 6, 5], // +X
    ];
    let mut tris = Vec::with_capacity(12);
    for [a, b, c, d] in quads {
        if inward {
            tris.push([v[a], v[c], v[b]]);
            tris.push([v[a], v[d], v[c]]);
        } else {
            tris.push([v[a], v[b], v[c]]);
            tris.push([v[a], v[c], v[d]]);
        }
    }
    tris
}

fn encode_binary_stl(tris: &[[[f32; 3]; 3]]) -> Vec<u8> {
    let mut out = Vec::with_capacity(84 + tris.len() * 50);
    out.extend_from_slice(&[0u8; 80]);
    out.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for &[a, b, c] in tris {
        out.extend_from_slice(&[0u8; 12]); // normal
        for pt in [a, b, c] {
            for coord in pt {
                out.extend_from_slice(&coord.to_le_bytes());
            }
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}

#[test]
fn issue335_per_solid_telemetry_across_asm_step_part_and_stl() {
    let dir = TempDir::new("per-solid");

    // 1. Multi-component `.asm` with `copies: 2`: base plate, spacer, and 2 pins.
    dir.write(
        "base.part",
        r#"partdown 2
part "BasePlate" {
  sketch s on xy { r = rect(40, 40) }
  body = extrude(s, 10)
  frame top_mid = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
  frame pin0 = place(origin: [-14, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
  frame pin1 = place(origin: [14, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "spacer.part",
        r#"partdown 2
part "Spacer" {
  sketch s on xy { r = rect(20, 20) }
  body = extrude(s, 15)
  frame bottom = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "pin.part",
        r#"partdown 2
part "Pin" {
  sketch s on xy { c = circle(d: 6) }
  body = extrude(s, 12)
  frame bottom = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "stack.asm",
        r#"partdown 2
assembly "StackAssy" {
  use base = part("base.part")
  use spacer = part("spacer.part")
  use pins = part("pin.part", copies: 2)
  joint j_spacer = fixed(base.top_mid, spacer.bottom, same_way: true)
  joint j_pin0 = fixed(base.pin0, pins[0].bottom, same_way: true)
  joint j_pin1 = fixed(base.pin1, pins[1].bottom, same_way: true)
}
"#,
    );

    let pin_vol = std::f64::consts::PI * 9.0 * 12.0;
    let expected_total = 16_000.0 + 6_000.0 + 2.0 * pin_vol;

    for args in [
        &["check", "stack.asm", "--json"][..],
        &["info", "stack.asm", "--json"][..],
    ] {
        let (code, payload, stderr) = run_cli_json(dir.path(), args);
        assert_eq!(code, 0, "failed {args:?}: {stderr}");
        let total_vol = payload["volume_mm3"].as_f64().unwrap();
        assert!((total_vol - expected_total).abs() < 1e-2);
        let per = payload["topology"]["per_solid"].as_array().unwrap();
        assert_eq!(per.len(), 4, "expected 4 solids in {args:?}: {per:?}");
        let sum_vol: f64 = per.iter().map(|s| s["volume_mm3"].as_f64().unwrap()).sum();
        assert!(
            (sum_vol - total_vol).abs() < 1e-2,
            "sum(per_solid.volume_mm3)={sum_vol} != total={total_vol}"
        );

        let names: Vec<&str> = per
            .iter()
            .map(|s| s["name"].as_str().expect("named solid in .asm"))
            .collect();
        assert_eq!(names, vec!["base", "spacer", "pins[0]", "pins[1]"]);

        // Check exact Z-spans & volumes for each component.
        assert!((per[0]["volume_mm3"].as_f64().unwrap() - 16_000.0).abs() < 1e-3);
        assert!((per[0]["bbox_min_mm"][2].as_f64().unwrap() - 0.0).abs() < 1e-6);
        assert!((per[0]["bbox_max_mm"][2].as_f64().unwrap() - 10.0).abs() < 1e-6);

        assert!((per[1]["volume_mm3"].as_f64().unwrap() - 6_000.0).abs() < 1e-3);
        assert!((per[1]["bbox_min_mm"][2].as_f64().unwrap() - 10.0).abs() < 1e-6);
        assert!((per[1]["bbox_max_mm"][2].as_f64().unwrap() - 25.0).abs() < 1e-6);

        for pin_idx in [2, 3] {
            assert!((per[pin_idx]["volume_mm3"].as_f64().unwrap() - pin_vol).abs() < 1e-2);
            assert!((per[pin_idx]["bbox_min_mm"][2].as_f64().unwrap() - 10.0).abs() < 1e-6);
            assert!((per[pin_idx]["bbox_max_mm"][2].as_f64().unwrap() - 22.0).abs() < 1e-6);
        }
    }

    // Compact JSON keeps `topology` compact (omits `per_solid`).
    let (code_c, compact, stderr_c) =
        run_cli_json(dir.path(), &["check", "stack.asm", "--json", "--compact"]);
    assert_eq!(code_c, 0, "{stderr_c}");
    assert!(compact["topology"].get("per_solid").is_none());

    // 2. Hierarchical AP214 STEP export from `.asm` preserves per-solid names, volumes, and bboxes.
    let (bcode, _, berr) = run_cli(
        dir.path(),
        &["build", "stack.asm", "-o", "stack.step", "--force"],
    );
    assert_eq!(bcode, 0, "build stack.step failed: {berr}");
    let (scode, step_info, serr) = run_cli_json(dir.path(), &["info", "stack.step", "--json"]);
    assert_eq!(scode, 0, "info stack.step failed: {serr}");
    let step_per = step_info["topology"]["per_solid"].as_array().unwrap();
    assert_eq!(step_per.len(), 4, "step per_solid: {step_per:?}");
    let step_names: Vec<&str> = step_per
        .iter()
        .map(|s| {
            s["name"]
                .as_str()
                .expect("named solid in hierarchical STEP")
        })
        .collect();
    assert_eq!(step_names, vec!["base", "spacer", "pins[0]", "pins[1]"]);
    let step_sum: f64 = step_per
        .iter()
        .map(|s| s["volume_mm3"].as_f64().unwrap())
        .sum();
    assert!((step_sum - expected_total).abs() < 1e-2);
    assert!((step_per[1]["bbox_min_mm"][2].as_f64().unwrap() - 10.0).abs() < 1e-5);
    assert!((step_per[1]["bbox_max_mm"][2].as_f64().unwrap() - 25.0).abs() < 1e-5);

    // 3. Multi-solid `.part`: unnamed solids with exact per-solid volume & bbox.
    dir.write(
        "two_blocks.part",
        r#"partdown 2
part "TwoBlocks" {
  sketch a on xy { r = rect(10, 10) }
  one = extrude(a, 10)
  sketch b on xy(30) { r = rect(20, 10) }
  two = extrude(b, 5)
}
"#,
    );
    let (pcode, pinfo, perr) = run_cli_json(dir.path(), &["info", "two_blocks.part", "--json"]);
    assert_eq!(pcode, 0, "{perr}");
    let p_per = pinfo["topology"]["per_solid"].as_array().unwrap();
    assert_eq!(p_per.len(), 2);
    assert!(p_per[0].get("name").is_none());
    assert!(p_per[1].get("name").is_none());
    let mut vols: Vec<f64> = p_per
        .iter()
        .map(|s| s["volume_mm3"].as_f64().unwrap())
        .collect();
    vols.sort_by(|a, b| a.total_cmp(b));
    assert!((vols[0] - 1000.0).abs() < 1e-4);
    assert!((vols[1] - 1000.0).abs() < 1e-4);
    let z_spans: Vec<(f64, f64)> = p_per
        .iter()
        .map(|s| {
            (
                s["bbox_min_mm"][2].as_f64().unwrap(),
                s["bbox_max_mm"][2].as_f64().unwrap(),
            )
        })
        .collect();
    assert!(
        z_spans
            .iter()
            .any(|&(z0, z1)| (z0 - 0.0).abs() < 1e-5 && (z1 - 10.0).abs() < 1e-5)
    );
    assert!(
        z_spans
            .iter()
            .any(|&(z0, z1)| (z0 - 30.0).abs() < 1e-5 && (z1 - 35.0).abs() < 1e-5)
    );

    // 4. Multi-component `.stl` (one hollow box with internal void + one solid box).
    let mut stl_tris = box_tris([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], false); // 1000 mm³
    stl_tris.extend(box_tris([2.0, 2.0, 2.0], [8.0, 8.0, 8.0], true)); // -216 mm³ void => 784 mm³
    stl_tris.extend(box_tris([30.0, 0.0, 0.0], [36.0, 6.0, 6.0], false)); // 216 mm³
    fs::write(dir.path().join("multi.stl"), encode_binary_stl(&stl_tris)).unwrap();
    let (mcode, minfo, merr) = run_cli_json(dir.path(), &["info", "multi.stl", "--json"]);
    assert_eq!(mcode, 0, "{merr}");
    let m_per = minfo["topology"]["per_solid"].as_array().unwrap();
    assert_eq!(m_per.len(), 2, "stl per_solid: {m_per:?}");
    let stl_sum: f64 = m_per
        .iter()
        .map(|s| s["volume_mm3"].as_f64().unwrap())
        .sum();
    assert!(
        (stl_sum - 1000.0).abs() < 1e-2,
        "expected hollow(784) + solid(216) = 1000, got {stl_sum}"
    );
    let hollow = m_per
        .iter()
        .find(|s| s["voids"].as_u64() == Some(1))
        .expect("hollow STL component");
    assert!((hollow["volume_mm3"].as_f64().unwrap() - 784.0).abs() < 1e-2);
    assert!((hollow["bbox_min_mm"][0].as_f64().unwrap() - 0.0).abs() < 1e-5);
    assert!((hollow["bbox_max_mm"][0].as_f64().unwrap() - 10.0).abs() < 1e-5);
    let small = m_per
        .iter()
        .find(|s| s["voids"].as_u64() == Some(0))
        .expect("solid STL component");
    assert!((small["volume_mm3"].as_f64().unwrap() - 216.0).abs() < 1e-2);
    assert!((small["bbox_min_mm"][0].as_f64().unwrap() - 30.0).abs() < 1e-5);
    assert!((small["bbox_max_mm"][0].as_f64().unwrap() - 36.0).abs() < 1e-5);
}

#[test]
fn issue335_opposite_normal_air_cut_hint_and_true_miss_specificity() {
    // 1. `xy(7)` cut depth 20 advances along `-Z` (`7 -> -13`), missing stock `z=[10, 60]`,
    //    while `+Z` (`7 -> 27`) hits stock.
    let xy_src = r#"partdown 2
part "XyMiss" {
  sketch base on xy(10) { r = rect(20, 20) }
  stock = extrude(base, 50)
  sketch sk on xy(7) { c = circle(d: 8) }
  pocket = cut(sk, depth: 20)
}
"#;
    let c_xy = compile(&parse(xy_src).unwrap(), &Default::default()).unwrap();
    let w_xy = c_xy
        .warnings()
        .iter()
        .find(|w| {
            w.message
                .contains("cut 'pocket' missed stock and removed no material")
        })
        .expect("expected missed-stock warning on xy");
    assert!(
        w_xy.message.contains("-normal (-Z)") && w_xy.message.contains("+normal (+Z)"),
        "expected opposite-normal (+Z) hint, got: {}",
        w_xy.message
    );

    // 2. `xz(0)`: plane normal is `-Y`, so `cut(sk, depth: 20)` advances along `-normal (+Y)`,
    //    missing stock at `y in [-30, -5]`, while `+normal (-Y)` hits stock.
    let xz_src = r#"partdown 2
part "XzMiss" {
  sketch base on xz(5) { r = rect(20, 20) }
  stock = extrude(base, 25)
  sketch sk on xz(0) { c = circle(d: 8) }
  slot = cut(sk, depth: 20)
}
"#;
    let c_xz = compile(&parse(xz_src).unwrap(), &Default::default()).unwrap();
    let w_xz = c_xz
        .warnings()
        .iter()
        .find(|w| {
            w.message
                .contains("cut 'slot' missed stock and removed no material")
        })
        .expect("expected missed-stock warning on xz");
    assert!(
        w_xz.message.contains("-normal (+Y)") && w_xz.message.contains("+normal (-Y)"),
        "expected opposite-normal (-Y) hint on xz, got: {}",
        w_xz.message
    );

    // 3. Oblique `place(...)` frame with flipped normal.
    let placed_src = r#"partdown 2
part "PlacedMiss" {
  sketch base on xy(10) { r = rect(30, 30) }
  stock = extrude(base, 30)
  frame f = place(origin: [0, -10, 5], z: [0, 1, 1], x: [1, 0, 0])
  sketch sk on f { c = circle(d: 8) }
  oblique = cut(sk, depth: 30)
}
"#;
    let c_pl = compile(&parse(placed_src).unwrap(), &Default::default()).unwrap();
    let w_pl = c_pl
        .warnings()
        .iter()
        .find(|w| {
            w.message
                .contains("cut 'oblique' missed stock and removed no material")
        })
        .expect("expected missed-stock warning on oblique frame");
    assert!(
        w_pl.message.contains("hint:")
            && w_pl.message.contains("-normal (")
            && w_pl.message.contains("+normal ("),
        "expected opposite-normal hint on oblique placed frame, got: {}",
        w_pl.message
    );

    // 4. True lateral miss (`x = 500` away from stock): must NOT falsely emit the opposite-normal hint.
    let lateral_src = r#"partdown 2
part "LateralMiss" {
  sketch base on xy(10) { r = rect(20, 20) }
  stock = extrude(base, 50)
  sketch sk on xy(7) { c = move(circle(d: 8), by: [500, 0]) }
  far = cut(sk, depth: 20)
}
"#;
    let c_lat = compile(&parse(lateral_src).unwrap(), &Default::default()).unwrap();
    let w_lat = c_lat
        .warnings()
        .iter()
        .find(|w| {
            w.message
                .contains("cut 'far' missed stock and removed no material")
        })
        .expect("expected missed-stock warning on lateral miss");
    assert!(
        !w_lat.message.contains("hint:"),
        "lateral miss must not emit opposite-normal hint, got: {}",
        w_lat.message
    );

    // 5. `both: true` symmetric miss must NOT emit an opposite-normal hint.
    let both_src = r#"partdown 2
part "BothMiss" {
  sketch base on xy(20) { r = rect(20, 20) }
  stock = extrude(base, 30)
  sketch sk on xy(0) { c = circle(d: 8) }
  sym = cut(sk, depth: 10, both: true)
}
"#;
    let c_both = compile(&parse(both_src).unwrap(), &Default::default()).unwrap();
    let w_both = c_both
        .warnings()
        .iter()
        .find(|w| {
            w.message
                .contains("cut 'sym' missed stock and removed no material")
        })
        .expect("expected missed-stock warning on both: true miss");
    assert!(
        !w_both.message.contains("hint:"),
        "symmetric both: true cut must not emit opposite-normal hint, got: {}",
        w_both.message
    );
}

#[test]
fn issue336_intra_solid_min_wall_proximity_and_assembly_audit_cli() {
    let dir = TempDir::new("audit-336");

    // Stepped housing (>= 4.98 mm walls) + coaxial flanged bushing (>= 4.00 mm walls)
    // separated by a 0.02 mm radial slip-fit clearance gap and 0.00 mm axial shoulder contact.
    dir.write(
        "housing.part",
        r#"partdown 2
part "Housing" {
  sketch s on xy { r = circle(r: 15) - circle(r: 10.02) }
  body = extrude(s, 20)
  frame shoulder = place(origin: [0, 0, 20], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "bushing.part",
        r#"partdown 2
part "FlangedBushing" {
  sketch s_barrel on xy { r = circle(r: 10.0) - circle(r: 6.0) }
  barrel = extrude(s_barrel, 16)
  sketch s_flange on xy(16) { r = circle(r: 14.0) - circle(r: 6.0) }
  flange = extrude(s_flange, 4)
  frame shoulder = place(origin: [0, 0, 16], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "slip_assy.asm",
        r#"partdown 2
assembly "SlipFitAssy" {
  use housing = part("housing.part")
  use bush = part("bushing.part")
  joint j = fixed(housing.shoulder, bush.shoulder, same_way: true)
}
"#,
    );

    // 1a. `partup audit slip_assy.asm --strict --json` passes with 0 warnings,
    //     min_wall >= 3.0 mm (never 0.02 mm!), touching_pairs == 1, interfering_pairs == 0,
    //     inter_solid_min_clearance_mm == 0.0.
    let (code_asm, rep_asm, err_asm) = run_cli_json(
        dir.path(),
        &["audit", "slip_assy.asm", "--strict", "--json"],
    );
    assert_eq!(
        code_asm, 0,
        "slip_assy.asm audit failed: {rep_asm}\n{err_asm}"
    );
    assert_eq!(rep_asm["ok"], true);
    assert_eq!(rep_asm["passed"], true);
    assert!(rep_asm["warnings"].as_array().unwrap().is_empty());
    let wall_asm = rep_asm["min_wall"]["min_thickness_mm"].as_f64().unwrap();
    assert!(
        wall_asm >= 3.0,
        "expected intra-solid min_wall >= 3.0 mm (not 0.02 mm gap), got {wall_asm}"
    );
    assert_eq!(rep_asm["touching_pairs"], 1);
    assert_eq!(rep_asm["interfering_pairs"], 0);
    assert!(
        rep_asm["inter_solid_min_clearance_mm"]
            .as_f64()
            .unwrap()
            .abs()
            < 1e-6,
        "expected 0.0 clearance with axial shoulder contact, got {}",
        rep_asm["inter_solid_min_clearance_mm"]
    );

    // 1b. Hierarchical STEP export also auto-detects as assembly and passes `--strict` identically!
    let (bcode, _, berr) = run_cli(
        dir.path(),
        &["build", "slip_assy.asm", "-o", "slip_assy.step", "--force"],
    );
    assert_eq!(bcode, 0, "{berr}");
    let (code_step, rep_step, err_step) = run_cli_json(
        dir.path(),
        &["audit", "slip_assy.step", "--strict", "--json"],
    );
    assert_eq!(
        code_step, 0,
        "slip_assy.step audit failed: {rep_step}\n{err_step}"
    );
    assert_eq!(rep_step["passed"], true);
    assert!(rep_step["warnings"].as_array().unwrap().is_empty());
    let wall_step = rep_step["min_wall"]["min_thickness_mm"].as_f64().unwrap();
    assert!(
        wall_step >= 3.0,
        "expected STEP min_wall >= 3.0, got {wall_step}"
    );
    assert_eq!(rep_step["touching_pairs"], 1);
    assert_eq!(rep_step["interfering_pairs"], 0);
    assert!(
        rep_step["inter_solid_min_clearance_mm"]
            .as_f64()
            .unwrap()
            .abs()
            < 1e-6
    );

    // 2. Purely non-touching 0.02 mm radial clearance (plain sleeve suspended inside housing bore):
    //    `touching_pairs == 0`, `interfering_pairs == 0`, `inter_solid_min_clearance_mm ≈ 0.02`.
    dir.write(
        "sleeve.part",
        r#"partdown 2
part "Sleeve" {
  sketch s on xy { r = circle(r: 10.0) - circle(r: 6.0) }
  body = extrude(s, 14)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "floating_clearance.asm",
        r#"partdown 2
assembly "FloatingClearance" {
  use housing = part("housing.part")
  use sleeve = part("sleeve.part")
  joint j = fixed(
    housing.shoulder,
    sleeve.base,
    same_way: true,
    offset_a: place(origin: [0, 0, -17], z: [0, 0, 1], x: [1, 0, 0])
  )
}
"#,
    );
    let (code_clr, rep_clr, err_clr) = run_cli_json(
        dir.path(),
        &["audit", "floating_clearance.asm", "--strict", "--json"],
    );
    assert_eq!(code_clr, 0, "{rep_clr}\n{err_clr}");
    assert_eq!(rep_clr["touching_pairs"], 0);
    assert_eq!(rep_clr["interfering_pairs"], 0);
    let clr_mm = rep_clr["inter_solid_min_clearance_mm"].as_f64().unwrap();
    assert!(
        (clr_mm - 0.02).abs() < 1e-3,
        "expected ~0.02 mm inter-solid clearance, got {clr_mm}"
    );
    assert!(rep_clr["min_wall"]["min_thickness_mm"].as_f64().unwrap() >= 3.0);

    // 3. Genuine 0.4 mm thin wall on `thin_bush` IS caught and names the owning solid.
    dir.write(
        "thin_bush.part",
        r#"partdown 2
part "ThinBush" {
  sketch s on xy { r = circle(r: 10.0) - circle(r: 9.6) }
  body = extrude(s, 14)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "thin_assy.asm",
        r#"partdown 2
assembly "ThinAssy" {
  use housing = part("housing.part")
  use thin_bush = part("thin_bush.part")
  joint j = fixed(
    housing.shoulder,
    thin_bush.base,
    same_way: true,
    offset_a: place(origin: [0, 0, -17], z: [0, 0, 1], x: [1, 0, 0])
  )
}
"#,
    );
    let (code_thin, rep_thin, err_thin) = run_cli_json(
        dir.path(),
        &["audit", "thin_assy.asm", "--strict", "--json"],
    );
    assert_ne!(
        code_thin, 0,
        "expected strict audit failure on 0.4 mm thin_bush: {err_thin}"
    );
    assert_eq!(rep_thin["min_wall"]["solid_name"], "thin_bush");
    assert!((rep_thin["min_wall"]["min_thickness_mm"].as_f64().unwrap() - 0.4).abs() < 1e-3);
    let thin_warn = rep_thin["warnings"]
        .as_array()
        .unwrap()
        .iter()
        .find(|w| w["code"] == "thin_wall")
        .expect("expected thin_wall warning");
    assert!(
        thin_warn["message"].as_str().unwrap().contains("thin_bush"),
        "expected thin_wall warning to name 'thin_bush', got: {}",
        thin_warn["message"]
    );

    // 4. Interpenetrating solids WITHOUT fit declaration fail `audit --strict` on `.asm` and `.step`.
    dir.write(
        "oversize_pin.part",
        r#"partdown 2
part "OversizePin" {
  sketch s on xy { c = circle(r: 10.2) }
  body = extrude(s, 16)
  frame top = place(origin: [0, 0, 16], z: [0, 0, 1], x: [1, 0, 0])
}
"#,
    );
    dir.write(
        "clash.asm",
        r#"partdown 2
assembly "ClashAssy" {
  use housing = part("housing.part")
  use pin = part("oversize_pin.part")
  joint j = fixed(housing.shoulder, pin.top, same_way: true)
}
"#,
    );
    let (code_clash, rep_clash, _) =
        run_cli_json(dir.path(), &["audit", "clash.asm", "--strict", "--json"]);
    assert_ne!(code_clash, 0, "clashing assembly must fail --strict");
    assert_eq!(rep_clash["interfering_pairs"], 1);
    assert!(
        rep_clash["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "solid_interpenetration"),
        "expected solid_interpenetration warning: {rep_clash}"
    );

    let (cbcode, _, cberr) = run_cli(
        dir.path(),
        &["build", "clash.asm", "-o", "clash.step", "--force"],
    );
    assert_eq!(cbcode, 0, "{cberr}");
    let (code_clash_step, rep_clash_step, _) = run_cli_json(
        dir.path(),
        &["audit", "clash.step", "--assembly", "--strict", "--json"],
    );
    assert_ne!(
        code_clash_step, 0,
        "clashing STEP must fail --assembly --strict"
    );
    assert_eq!(rep_clash_step["interfering_pairs"], 1);
    assert!(
        rep_clash_step["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "solid_interpenetration")
    );

    // 5. Declared `fit = pressed(...)` and `fit = threaded(...)` pairs in `.asm` are exempted!
    dir.write(
        "pressed.asm",
        r#"partdown 2
assembly "PressedAssy" {
  use housing = part("housing.part")
  use pin = part("oversize_pin.part")
  joint j = fixed(housing.shoulder, pin.top, same_way: true)
  fit p = pressed(pin, housing, by: 0.2 mm)
}
"#,
    );
    let (code_press, rep_press, err_press) =
        run_cli_json(dir.path(), &["audit", "pressed.asm", "--strict", "--json"]);
    assert_eq!(
        code_press, 0,
        "declared pressed fit should pass --strict: {rep_press}\n{err_press}"
    );
    assert_eq!(rep_press["passed"], true);
    assert!(rep_press["warnings"].as_array().unwrap().is_empty());

    dir.write(
        "threaded.asm",
        r#"partdown 2
assembly "ThreadedAssy" {
  use housing = part("housing.part")
  use pin = part("oversize_pin.part")
  joint j = fixed(housing.shoulder, pin.top, same_way: true)
  fit t = threaded(pin, housing, pitch: 1.5 mm)
}
"#,
    );
    let (code_thr, rep_thr, err_thr) =
        run_cli_json(dir.path(), &["audit", "threaded.asm", "--strict", "--json"]);
    assert_eq!(
        code_thr, 0,
        "declared threaded fit should pass --strict: {rep_thr}\n{err_thr}"
    );
    assert_eq!(rep_thr["passed"], true);
    assert!(rep_thr["warnings"].as_array().unwrap().is_empty());

    // 6. Disconnected 2-solid `.part`: fails without `--assembly`, passes with `--assembly`.
    dir.write(
        "two_solids.part",
        r#"partdown 2
part "TwoSolids" {
  sketch a on xy { r = rect(10, 10) }
  one = extrude(a, 10)
  sketch b on xy(20) { r = rect(10, 10) }
  two = extrude(b, 10)
}
"#,
    );
    let (code_disc, rep_disc, _) = run_cli_json(
        dir.path(),
        &["audit", "two_solids.part", "--strict", "--json"],
    );
    assert_ne!(code_disc, 0);
    assert!(
        rep_disc["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["code"] == "disconnected_solids"),
        "expected disconnected_solids on single-part audit: {rep_disc}"
    );

    let (code_asmpart, rep_asmpart, err_asmpart) = run_cli_json(
        dir.path(),
        &[
            "audit",
            "two_solids.part",
            "--assembly",
            "--strict",
            "--json",
        ],
    );
    assert_eq!(code_asmpart, 0, "{rep_asmpart}\n{err_asmpart}");
    assert_eq!(rep_asmpart["passed"], true);
    assert_eq!(rep_asmpart["interfering_pairs"], 0);
    assert!(
        (rep_asmpart["inter_solid_min_clearance_mm"]
            .as_f64()
            .unwrap()
            - 10.0)
            .abs()
            < 1e-4
    );

    // 7. Rust API sanity: `AuditOptions::default()` vs `AuditOptions::for_assembly()`.
    let two_compiled = compile(
        &parse(&fs::read_to_string(dir.path().join("two_solids.part")).unwrap()).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let r_def = two_compiled.audit(&AuditOptions::default());
    assert!(
        r_def
            .warnings
            .iter()
            .any(|w| w.code == "disconnected_solids")
    );
    let r_asm = two_compiled.audit(&AuditOptions::for_assembly());
    assert!(r_asm.passed);
    assert!((r_asm.inter_solid_min_clearance_mm.unwrap() - 10.0).abs() < 1e-4);
}

#[test]
fn carbon_tight_nurbs_per_solid_bbox_and_negative_face_support_cut_hint() {
    let dir = TempDir::new("carbon_nurbs_bbox_and_support");

    // 1. Multi-solid assembly with a curved NURBS spline tube whose B-spline control points
    //    overshoot the true surface bbox: `topology.per_solid` must match standalone tight `bbox`!
    let arch_src = r#"partdown 2
part "SplineArch" {
  tube_body = tube(along: spline([[0, 0, 0], [15, 0, 10], [30, 0, 0]]), d: 3)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let pad_src = r#"partdown 2
part "Pad" {
  sketch s on xy { r = rect(10, 10) }
  body = extrude(s, 4)
  frame top = place(origin: [45, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}
"#;
    let asm_src = r#"partdown 2
assembly "ArchAssy" {
  use pad = part("pad.part")
  use arch = part("arch.part")
  joint j = fixed(pad.top, arch.base, same_way: true)
}
"#;
    dir.write("arch.part", arch_src);
    dir.write("pad.part", pad_src);
    dir.write("arch_assy.asm", asm_src);

    let (ac, arch_info, aerr) = run_cli_json(dir.path(), &["info", "arch.part", "--json"]);
    assert_eq!(ac, 0, "{aerr}");
    let (mc, asm_info, merr) = run_cli_json(dir.path(), &["info", "arch_assy.asm", "--json"]);
    assert_eq!(mc, 0, "{merr}");

    let arch_entry = asm_info["topology"]["per_solid"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["name"] == "arch")
        .expect("expected 'arch' entry in per_solid");
    for ax in 0..3 {
        let shift = if ax == 0 { 45.0 } else { 0.0 };
        let standalone_min = arch_info["bbox_min_mm"][ax].as_f64().unwrap() + shift;
        let standalone_max = arch_info["bbox_max_mm"][ax].as_f64().unwrap() + shift;
        let per_min = arch_entry["bbox_min_mm"][ax].as_f64().unwrap();
        let per_max = arch_entry["bbox_max_mm"][ax].as_f64().unwrap();
        assert!(
            (per_min - standalone_min).abs() < 1e-4 && (per_max - standalone_max).abs() < 1e-4,
            "axis {ax}: per_solid bbox [{per_min}, {per_max}] drifted from tight standalone [{standalone_min}, {standalone_max}]"
        );
    }

    // 2. Reversed cut on negative-normal named face support `stock.bottom`: emits clear `-Z`/`+Z`
    //    axes without contradictory `-normal (-Z)` label.
    let bottom_miss_src = r#"partdown 2
part "BottomSupportMiss" {
  sketch b on xy { r = rect(20, 20) }
  stock = extrude(b, 10)
  sketch rec on stock.bottom { c = circle(r: 5) }
  recess = cut(rec, depth: 3)
  sketch sk on stock.bottom { c = circle(r: 2) }
  miss = cut(sk, depth: 5, down: true)
}
"#;
    let compiled = compile(&parse(bottom_miss_src).unwrap(), &Default::default()).unwrap();
    assert_eq!(compiled.warnings().len(), 1);
    let msg = &compiled.warnings()[0].message;
    assert!(
        msg.starts_with("cut 'miss' missed stock and removed no material"),
        "unexpected prefix: {msg}"
    );
    assert!(
        msg.contains("along -Z")
            && msg.contains("along +Z")
            && !msg.contains("+normal")
            && !msg.contains("-normal"),
        "expected unambiguous world-axis directions on named face support, got: {msg}"
    );
}
