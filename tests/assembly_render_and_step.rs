//! Clean-room integration tests for Issue #313:
//! - Hierarchical STEP assembly export (`NEXT_ASSEMBLY_USAGE_OCCURRENCE`, prototype
//!   deduplication for `copies: N`, `mirror: yz`, nested subassemblies, declared part colours,
//!   and `verify_step_roundtrip` / `load_step` round-trip accuracy)
//! - Per-component colour-coded assembly renders and `--clip` section caps (while keeping
//!   `--line-art` monochrome and single-part renders unchanged)
//! - `--explode <FACTOR>` visual exploded views for stacked and concentric assemblies across
//!   library API, CLI (`render` and `build`), and `session`/`mcp` `build_verify_render`,
//!   without mutating exported STEP or STL geometry.

use partup::{
    ClipPlane, RenderOptions, RenderView, compile_assembly, load_step, verify_step_roundtrip,
};
use std::{
    fs,
    io::{Read, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::atomic::{AtomicU64, Ordering},
};

static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("partup_asm_313_{tag}_{}_{seq}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }

    fn write(&self, name: &str, contents: &str) -> PathBuf {
        let p = self.0.join(name);
        fs::write(&p, contents).unwrap();
        p
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn decode_rgb_png(png: &[u8]) -> (usize, usize, Vec<[u8; 3]>) {
    assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
    let w = u32::from_be_bytes(png[16..20].try_into().unwrap()) as usize;
    let h = u32::from_be_bytes(png[20..24].try_into().unwrap()) as usize;
    assert_eq!(&png[37..41], b"IDAT");
    let idat_len = u32::from_be_bytes(png[33..37].try_into().unwrap()) as usize;
    let mut raw = Vec::new();
    flate2::read::ZlibDecoder::new(&png[41..41 + idat_len])
        .read_to_end(&mut raw)
        .unwrap();
    assert_eq!(raw.len(), h * (3 * w + 1));
    let mut pixels = Vec::with_capacity(w * h);
    for row in raw.chunks_exact(3 * w + 1) {
        assert_eq!(row[0], 0);
        for &rgb in row[1..].as_chunks::<3>().0 {
            pixels.push(rgb);
        }
    }
    (w, h, pixels)
}

fn binary_stl_bbox(bytes: &[u8]) -> ([f32; 3], [f32; 3], u32) {
    assert!(bytes.len() >= 84);
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap());
    assert_eq!(bytes.len(), 84 + count as usize * 50);
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for i in 0..count as usize {
        let base = 84 + i * 50;
        for v in 0..3 {
            let vbase = base + 12 + v * 12;
            for c in 0..3 {
                let val = f32::from_le_bytes(
                    bytes[vbase + c * 4..vbase + (c + 1) * 4]
                        .try_into()
                        .unwrap(),
                );
                lo[c] = lo[c].min(val);
                hi[c] = hi[c].max(val);
            }
        }
    }
    (lo, hi, count)
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "expected {a} ≈ {b} (tol={tol})");
}

#[test]
fn hierarchical_step_dedup_copies_mirror_nested_and_roundtrip() {
    let dir = TempDir::new("step_hier");

    // Base plate with 4 mounting frames (`pins[0..4]`) and 2 side bracket frames (`left_mt`, `right_mt`).
    dir.write(
        "plate.part",
        r##"partdown 2
part "Plate" {
  color "#3a6ea5"
  sketch s on xy { r = rect(40, 24) }
  body = extrude(s, 4)
  bores = hole(body.top, at: [[-14, -6], [14, -6], [14, 6], [-14, 6]], d: 4)
  frame pins = axis(bores, at: body.top)
  frame left_mt  = place(origin: [-20, 0, 4], z: [0, 0, 1], x: [1, 0, 0])
  frame right_mt = place(origin: [ 20, 0, 4], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );

    // Cylindrical dowel pin (copied 4 times).
    dir.write(
        "pin.part",
        r##"partdown 2
part "DowelPin" {
  color "#d9822b"
  sketch s on xy { c = circle(d: 4) }
  body = extrude(s, 10)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );

    // Asymmetric L-bracket to prove `mirror: yz` preserves handed geometry and volume accurately.
    dir.write(
        "lug.part",
        r#"partdown 2
part "SideLug" {
  sketch s on xy { a = rect(4, 6, center: [2, 0]) + rect(2, 10, center: [3, 2]) }
  body = extrude(s, 6)
  frame mount = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );

    let asm_src = r#"partdown 2
assembly "Fixture" {
  use plate = part("plate.part")
  use pins = part("pin.part", copies: 4)
  use lug_l = part("lug.part")
  use lug_r = part("lug.part", mirror: yz)

  joint g0 = fixed(world, plate.left_mt, same_way: true)
  joint j_pins = fixed(plate.pins, pins.base, same_way: true)
  joint j_l = fixed(plate.left_mt, lug_l.mount, same_way: true)
  joint j_r = fixed(plate.right_mt, lug_r.mount, same_way: true)
}"#;
    let asm_path = dir.write("fixture.asm", asm_src);

    let asm = compile_assembly(asm_src, &asm_path).unwrap();
    // 1 plate + 4 pins + 2 lugs = 7 solids.
    assert_eq!(asm.measurements.solids, 7);

    let step = asm.export_step().unwrap();
    assert!(step.contains("ISO-10303-21;"));
    assert!(step.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE("));
    assert!(step.contains("COLOUR_RGB("));

    // Exact hierarchy counts:
    // - 7 NEXT_ASSEMBLY_USAGE_OCCURRENCE (plate, pins[0..4], lug_l, lug_r)
    // - 4 unique part prototypes (Plate, DowelPin, SideLug, SideLug mirrored yz) + 1 root assembly
    //   = 5 PRODUCT_DEFINITION entities and 4 ADVANCED_BREP_SHAPE_REPRESENTATION entities!
    assert_eq!(
        step.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(),
        7,
        "expected 7 placed occurrences"
    );
    assert_eq!(
        step.matches("PRODUCT_DEFINITION(").count(),
        5,
        "expected 1 root assembly + 4 deduplicated part definitions (4 pin copies share 1 prototype)"
    );
    assert_eq!(
        step.matches("ADVANCED_BREP_SHAPE_REPRESENTATION(").count(),
        4,
        "expected 4 unique part B-reps (copies: 4 deduplicated to 1)"
    );
    assert!(step.contains("'pins[0]'"));
    assert!(step.contains("'pins[3]'"));
    assert!(step.contains("'lug_r'"));

    // Round-trip through `verify_step_roundtrip` AND `load_step`.
    let (clean, report, metrics) = verify_step_roundtrip(step.as_bytes(), "Fixture").unwrap();
    assert!(clean, "verify_step_roundtrip failed: {:?}", report.warnings);
    assert!(report.solid_valid);
    let m = metrics.expect("round-trip metrics");
    assert_eq!(m.solids, 7);
    close(m.volume_mm3, asm.measurements.volume, 1e-4);
    for i in 0..3 {
        close(m.bbox_min_mm[i], asm.measurements.bbox_min[i], 1e-4);
        close(m.bbox_max_mm[i], asm.measurements.bbox_max[i], 1e-4);
    }

    let loaded = load_step(step.as_bytes(), "Fixture").unwrap();
    assert_eq!(loaded.measurements().solids, 7);
    close(loaded.measurements().volume, asm.measurements.volume, 1e-4);
    for i in 0..3 {
        close(
            loaded.measurements().bbox_min[i],
            asm.measurements.bbox_min[i],
            1e-4,
        );
        close(
            loaded.measurements().bbox_max[i],
            asm.measurements.bbox_max[i],
            1e-4,
        );
    }

    // Verify `springrep::step::read` preserves part colours on the read-back bodies.
    let raw_read = springrep::step::read(step.as_bytes(), "Fixture").unwrap();
    assert!(raw_read.rejected.is_empty());
    let colored_bodies = raw_read
        .bodies
        .iter()
        .filter(|b| b.colour.is_some())
        .count();
    assert_eq!(
        colored_bodies, 5,
        "plate (1) + 4 pins should preserve declared COLOUR_RGB in STEP"
    );

    // Also test a mirrored nested subassembly!
    let sub_src = r#"partdown 2
assembly "SubUnit" {
  use p = part("lug.part")
  use q = part("pin.part")
  joint j = fixed(p.mount, q.base, same_way: true,
    offset_a: place(origin: [2, 0, 6], z: [0, 0, 1], x: [1, 0, 0]))
}"#;
    dir.write("sub.asm", sub_src);
    let top_src = r#"partdown 2
assembly "MirroredNested" {
  use left = assembly("sub.asm")
  use right = assembly("sub.asm", mirror: yz)
  frame f_r = place(origin: [20, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  joint j_l = fixed(world, left.p.mount, same_way: true)
  joint j_r = fixed(f_r, right.p.mount, same_way: true)
}"#;
    let top_path = dir.write("top.asm", top_src);
    let top_asm = compile_assembly(top_src, &top_path).unwrap();
    assert_eq!(top_asm.measurements.solids, 4);
    let top_step = top_asm.export_step().unwrap();
    assert_eq!(
        top_step.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(),
        4
    );
    let (top_clean, top_rep, top_m) =
        verify_step_roundtrip(top_step.as_bytes(), "MirroredNested").unwrap();
    assert!(
        top_clean,
        "mirrored nested assembly roundtrip failed: {:?}",
        top_rep.warnings
    );
    let tm = top_m.unwrap();
    assert_eq!(tm.solids, 4);
    close(tm.volume_mm3, top_asm.measurements.volume, 1e-4);
    for i in 0..3 {
        close(tm.bbox_min_mm[i], top_asm.measurements.bbox_min[i], 1e-4);
        close(tm.bbox_max_mm[i], top_asm.measurements.bbox_max[i], 1e-4);
    }

    // Also verify `integrate_assembly` deduplicates an identical part shared across
    // top-level and a nested `.asm` into a single STEP `PRODUCT_DEFINITION`!
    let shared_src = r#"partdown 2
assembly "SharedAcrossNested" {
  use sub = assembly("sub.asm")
  use extra_pin = part("pin.part")
  frame f_pin = place(origin: [15, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  joint j_sub = fixed(world, sub.p.mount, same_way: true)
  joint j_pin = fixed(f_pin, extra_pin.base, same_way: true)
}"#;
    let shared_path = dir.write("shared.asm", shared_src);
    let mut cache = partup::ComponentCache::new();
    let integrated = partup::integrate_assembly(
        shared_src,
        &shared_path,
        &std::collections::BTreeMap::new(),
        &std::collections::BTreeMap::new(),
        None,
        &mut cache,
        partup::CompileOptions::default(),
    )
    .unwrap();
    let shared_step = integrated.assembly.export_step().unwrap();
    // 3 occurrences (`sub.p`, `sub.q`, `extra_pin`), only 2 unique prototypes (`SideLug`, `DowelPin`)
    // + 1 root assembly = 3 PRODUCT_DEFINITION entities!
    assert_eq!(
        shared_step
            .matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(")
            .count(),
        3
    );
    assert_eq!(
        shared_step.matches("PRODUCT_DEFINITION(").count(),
        3,
        "pin.part shared across top-level and nested sub.asm must deduplicate to 1 prototype"
    );
    assert_eq!(
        shared_step
            .matches("ADVANCED_BREP_SHAPE_REPRESENTATION(")
            .count(),
        2
    );
}

#[test]
fn assembly_renders_distinct_component_colors_section_caps_and_monochrome_line_art() {
    let dir = TempDir::new("colors");

    // Two side-by-side blocks without explicit colours -> deterministic CAD palette (slate blue + warm amber).
    dir.write(
        "block_a.part",
        r#"partdown 2
part "BlockA" {
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 12)
  frame mate = place(origin: [8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );
    dir.write(
        "block_b.part",
        r#"partdown 2
part "BlockB" {
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 12)
  frame mate = place(origin: [-8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );
    let asm_src = r#"partdown 2
assembly "TwoBlocks" {
  use left = part("block_a.part")
  use right = part("block_b.part")
  joint j = fixed(left.mate, right.mate, same_way: true)
}"#;
    let asm_path = dir.write("two.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).unwrap();

    // 1. Shaded Front view: left half should be blue-ish (B > R + 35), right half amber-ish (R > B + 35).
    let front_png = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            ..Default::default()
        })
        .unwrap();
    let (w, h, front_px) = decode_rgb_png(&front_png);
    assert_eq!((w, h), (768, 768));
    let mut blue_left = 0usize;
    let mut amber_right = 0usize;
    for y in 0..h {
        for x in 0..w {
            let [r, _, b] = front_px[y * w + x];
            if x < w / 2 && b > r.saturating_add(35) {
                blue_left += 1;
            }
            if x >= w / 2 && r > b.saturating_add(35) {
                amber_right += 1;
            }
        }
    }
    assert!(
        blue_left > 5_000,
        "expected slate-blue pixels on left component, got {blue_left}"
    );
    assert!(
        amber_right > 5_000,
        "expected warm-amber pixels on right component, got {amber_right}"
    );

    // 2. Section cut (`--clip z=6` viewed from Top): cut cap spans both blocks and
    //    must show distinct RGB hues on left (blue-tinted cap) and right (amber-tinted cap).
    let clip_png = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            clips: vec![ClipPlane::parse("z=6").unwrap()],
            ..Default::default()
        })
        .unwrap();
    let (_, _, clip_px) = decode_rgb_png(&clip_png);
    let mut cap_blue_left = 0usize;
    let mut cap_amber_right = 0usize;
    for y in 0..h {
        for x in 0..w {
            let [r, _, b] = clip_px[y * w + x];
            if x < w / 2 && b > r.saturating_add(30) {
                cap_blue_left += 1;
            }
            if x >= w / 2 && r > b.saturating_add(30) {
                cap_amber_right += 1;
            }
        }
    }
    assert!(
        cap_blue_left > 10_000,
        "expected blue-tinted section cap on left component, got {cap_blue_left}"
    );
    assert!(
        cap_amber_right > 10_000,
        "expected amber-tinted section cap on right component, got {cap_amber_right}"
    );

    // 3. `--line-art` mode stays crisp monochrome (white bg + dark ink, zero saturated colour pixels).
    let la_png = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Iso,
            clips: vec![ClipPlane::parse("z=6").unwrap()],
            line_art: true,
            ..Default::default()
        })
        .unwrap();
    let (_, _, la_px) = decode_rgb_png(&la_png);
    assert_eq!(la_px[0], [255, 255, 255]);
    let saturated = la_px
        .iter()
        .filter(|&&[r, g, b]| {
            let hi = r.max(g).max(b);
            let lo = r.min(g).min(b);
            hi.saturating_sub(lo) > 35
        })
        .count();
    assert_eq!(
        saturated, 0,
        "line-art assembly render must remain monochrome without chromatic fill"
    );

    // 4. Declared part colours (`color "#cc3333"` and `color "#2e9955"`) are honoured in renders.
    dir.write(
        "red_part.part",
        r##"partdown 2
part "RedPart" {
  color "#cc3333"
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 12)
  frame mate = place(origin: [8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    dir.write(
        "green_part.part",
        r##"partdown 2
part "GreenPart" {
  color "#2e9955"
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 12)
  frame mate = place(origin: [-8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    let declared_src = r#"partdown 2
assembly "RedGreen" {
  use a = part("red_part.part")
  use b = part("green_part.part")
  joint j = fixed(a.mate, b.mate, same_way: true)
}"#;
    let declared_path = dir.write("rg.asm", declared_src);
    let declared_asm = compile_assembly(declared_src, &declared_path).unwrap();
    let rg_png = declared_asm
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            ..Default::default()
        })
        .unwrap();
    let (_, _, rg_px) = decode_rgb_png(&rg_png);
    let red_hits = rg_px
        .iter()
        .filter(|&&[r, g, b]| r > g.saturating_add(45) && r > b.saturating_add(45))
        .count();
    let green_hits = rg_px
        .iter()
        .filter(|&&[r, g, b]| g > r.saturating_add(40) && g > b.saturating_add(15))
        .count();
    assert!(
        red_hits > 5_000,
        "expected declared red pixels, got {red_hits}"
    );
    assert!(
        green_hits > 5_000,
        "expected declared green pixels, got {green_hits}"
    );
}

#[test]
fn explode_separates_stacked_and_concentric_parts_without_mutating_exports() {
    let dir = TempDir::new("explode");

    // 1. Concentric bushing (OD 20, ID 10, height 10) + pin (OD 8, height 10) sharing
    //    the exact same centroid [0, 0, 5] along Z!
    dir.write(
        "bushing.part",
        r##"partdown 2
part "Bushing" {
  color "#3a6ea5"
  sketch s on xy { ring = circle(d: 20) - circle(d: 10) }
  body = extrude(s, 10)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    dir.write(
        "pin.part",
        r##"partdown 2
part "CenterPin" {
  color "#d9534f"
  sketch s on xy { c = circle(d: 8) }
  body = extrude(s, 10)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    let concentric_src = r#"partdown 2
assembly "Concentric" {
  use bush = part("bushing.part")
  use pin = part("pin.part")
  joint j = cylindrical(bush.axis, pin.axis, same_way: true, limit: 0..360 deg, at: 0 deg, limit_z: 0..20, at_z: 0)
}"#;
    let concentric_path = dir.write("concentric.asm", concentric_src);
    let concentric = compile_assembly(concentric_src, &concentric_path).unwrap();

    // Assembled Front view: red pin is hidden inside the blue bushing -> ~0 red pixels.
    let asm_front = concentric
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            explode: 0.0,
            ..Default::default()
        })
        .unwrap();
    let (_, _, asm_px) = decode_rgb_png(&asm_front);
    let red_assembled = asm_px
        .iter()
        .filter(|&&[r, g, b]| r > g.saturating_add(40) && r > b.saturating_add(40))
        .count();
    assert_eq!(
        red_assembled, 0,
        "concentric pin should be occluded inside bushing at explode=0"
    );

    // Exploded Front view (`explode = 1.0`): pin slides clear along joint Z axis -> red pixels appear!
    let exp_front = concentric
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            explode: 1.0,
            ..Default::default()
        })
        .unwrap();
    assert_ne!(asm_front, exp_front);
    let (_, _, exp_px) = decode_rgb_png(&exp_front);
    let red_exploded = exp_px
        .iter()
        .filter(|&&[r, g, b]| r > g.saturating_add(40) && r > b.saturating_add(40))
        .count();
    assert!(
        red_exploded > 2_000,
        "concentric pin must separate along joint Z axis at explode=1.0, got {red_exploded} red px"
    );
    // `prepare_preview_exploded(1.0)` must match `render_png_with(explode: 1.0)` byte-for-byte.
    let exp_preview = concentric
        .prepare_preview_exploded(1.0)
        .unwrap()
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            ..Default::default()
        })
        .unwrap();
    assert_eq!(exp_preview, exp_front);

    // 2. Stacked assembly tested end-to-end via CLI `render` and `build --render --stl --explode 1.0 --verify`!
    dir.write(
        "base.part",
        r#"partdown 2
part "Base" {
  sketch s on xy { r = rect(20, 20) }
  body = extrude(s, 6)
  frame top = place(origin: [0, 0, 6], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );
    dir.write(
        "cap.part",
        r#"partdown 2
part "Cap" {
  sketch s on xy { r = rect(14, 14) }
  body = extrude(s, 6)
  frame bottom = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );
    let stack_src = r#"partdown 2
assembly "Stack" {
  use base = part("base.part")
  use cap = part("cap.part")
  joint j = fixed(base.top, cap.bottom, same_way: true)
}"#;
    let stack_path = dir.write("stack.asm", stack_src);
    let bin = env!("CARGO_BIN_EXE_partup");

    let png_0 = dir.path().join("stack_0.png");
    let png_exp = dir.path().join("stack_exp.png");
    let step_out = dir.path().join("stack.step");
    let stl_out = dir.path().join("stack.stl");

    // `partup render` at explode=0 vs explode=1.0
    let r0 = Command::new(bin)
        .args([
            "render",
            stack_path.to_str().unwrap(),
            "-o",
            png_0.to_str().unwrap(),
            "--view",
            "front",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        r0.status.success(),
        "render 0 failed: {}",
        String::from_utf8_lossy(&r0.stderr)
    );

    // `partup build` with `--verify --stl --render --explode 1.0 --view front --json`
    let b_out = Command::new(bin)
        .args([
            "build",
            stack_path.to_str().unwrap(),
            "-o",
            step_out.to_str().unwrap(),
            "--stl",
            stl_out.to_str().unwrap(),
            "--render",
            png_exp.to_str().unwrap(),
            "--view",
            "front",
            "--explode",
            "1.0",
            "--verify",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        b_out.status.success(),
        "build --explode --verify failed: {}\nstdout: {}",
        String::from_utf8_lossy(&b_out.stderr),
        String::from_utf8_lossy(&b_out.stdout)
    );
    let bjson: serde_json::Value = serde_json::from_slice(&b_out.stdout).unwrap();
    assert_eq!(bjson["ok"], true);
    assert_eq!(bjson["valid_step"], true);
    assert_eq!(bjson["watertight"], true);
    assert_eq!(bjson["explode"], 1.0);

    // Rendered PNG is visibly exploded (different from assembled PNG, and has a blank background gap
    // between base and cap in Front view!).
    let bytes_0 = fs::read(&png_0).unwrap();
    let bytes_exp = fs::read(&png_exp).unwrap();
    assert_ne!(bytes_0, bytes_exp);
    let (w, h, px_exp) = decode_rgb_png(&bytes_exp);
    // The middle horizontal row should be pure background [246, 248, 250] across the gap between base and cap!
    let mid_row_bg = (0..w).all(|x| px_exp[(h / 2) * w + x] == [246, 248, 250]);
    assert!(
        mid_row_bg,
        "expected visible background air gap between exploded stacked parts at mid-height"
    );

    // Exported STEP MUST be un-exploded at true assembled coordinates (Z in [0, 12], NOT [-3, 15]).
    let step_bytes = fs::read(&step_out).unwrap();
    let loaded_step = load_step(&step_bytes, "Stack").unwrap();
    close(loaded_step.measurements().bbox_min[2], 0.0, 1e-4);
    close(loaded_step.measurements().bbox_max[2], 12.0, 1e-4);
    close(
        loaded_step.measurements().volume,
        20.0 * 20.0 * 6.0 + 14.0 * 14.0 * 6.0,
        1e-3,
    );

    // Exported STL MUST ALSO be un-exploded at true assembled coordinates (Z in [0, 12]).
    let stl_bytes = fs::read(&stl_out).unwrap();
    let (stl_lo, stl_hi, tri_count) = binary_stl_bbox(&stl_bytes);
    assert!(tri_count >= 24);
    close(f64::from(stl_lo[2]), 0.0, 1e-3);
    close(f64::from(stl_hi[2]), 12.0, 1e-3);

    // Validation errors: `--explode` without `--render`/`--out` on `build`, and out-of-range values.
    for bad in [
        vec![
            "build",
            stack_path.to_str().unwrap(),
            "-o",
            dir.path().join("bad.step").to_str().unwrap(),
            "--explode",
            "1.0",
            "--json",
        ],
        vec![
            "render",
            stack_path.to_str().unwrap(),
            "-o",
            dir.path().join("bad.png").to_str().unwrap(),
            "--explode",
            "-0.5",
            "--json",
        ],
        vec![
            "render",
            stack_path.to_str().unwrap(),
            "-o",
            dir.path().join("bad.png").to_str().unwrap(),
            "--explode",
            "12",
            "--json",
        ],
    ] {
        let out = Command::new(bin).args(&bad).output().unwrap();
        assert!(!out.status.success(), "expected error for {bad:?}");
        let j: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(j["errors"][0]["code"], "E_USAGE", "{j}");
    }

    // 3. Session `build_verify_render` with `explode: 1.0`, `output_step`, `output_stl`, and `renders`.
    let sess_step = dir.path().join("sess.step");
    let sess_stl = dir.path().join("sess.stl");
    let mut child = Command::new(bin)
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let stdin = child.stdin.as_mut().unwrap();
        let req1 = serde_json::json!({
            "id": 1,
            "op": "build_verify_render",
            "params": {
                "path": stack_path.to_str().unwrap(),
                "output_step": sess_step.to_str().unwrap(),
                "output_stl": sess_stl.to_str().unwrap(),
                "verify_step": true,
                "explode": 1.0,
                "renders": [
                    { "view": "front", "explode": 0.0, "inline_base64": true },
                    { "view": "front", "inline_base64": true }
                ]
            }
        });
        writeln!(stdin, "{req1}").unwrap();
        writeln!(stdin, "{{\"id\":2,\"op\":\"shutdown\"}}").unwrap();
    }
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "session failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout_str = String::from_utf8(out.stdout).unwrap();
    let first_line = stdout_str.lines().next().unwrap();
    let resp: serde_json::Value = serde_json::from_str(first_line).unwrap();
    assert_eq!(resp["ok"], true, "session reply: {resp}");
    let res = &resp["result"];
    assert_eq!(res["valid_step"], true);
    assert_eq!(res["watertight"], true);
    assert_eq!(res["renders"][1]["explode"], 1.0);
    let imgs = res["inline_images"].as_array().unwrap();
    assert_eq!(imgs.len(), 2);
    assert_ne!(
        imgs[0]["base64"], imgs[1]["base64"],
        "explode=0.0 and inherited explode=1.0 renders must differ"
    );
    // Session-exported STEP & STL remain un-exploded (Z in [0, 12]).
    let s_loaded = load_step(&fs::read(&sess_step).unwrap(), "Stack").unwrap();
    close(s_loaded.measurements().bbox_min[2], 0.0, 1e-4);
    close(s_loaded.measurements().bbox_max[2], 12.0, 1e-4);
    let (s_lo, s_hi, _) = binary_stl_bbox(&fs::read(&sess_stl).unwrap());
    close(f64::from(s_lo[2]), 0.0, 1e-3);
    close(f64::from(s_hi[2]), 12.0, 1e-3);

    // 4. MCP `tools/list` exposes `explode`, and `assembly_integrate` exports hierarchical STEP
    //    at assembled coordinates alongside exploded inline PNG renders.
    let mcp_step = dir.path().join("mcp_integrated.step");
    let mut mcp = Command::new(bin)
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let stdin = mcp.stdin.as_mut().unwrap();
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
        writeln!(
            stdin,
            "{}",
            serde_json::json!({
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": {
                    "name": "assembly_integrate",
                    "arguments": {
                        "path": stack_path.to_str().unwrap(),
                        "output_step": mcp_step.to_str().unwrap(),
                        "explode": 1.0,
                        "renders": [
                            { "view": "front", "explode": 0.0, "inline_base64": true },
                            { "view": "front", "inline_base64": true }
                        ]
                    }
                }
            })
        )
        .unwrap();
    }
    let mcp_out = mcp.wait_with_output().unwrap();
    assert!(
        mcp_out.status.success(),
        "mcp failed: {}",
        String::from_utf8_lossy(&mcp_out.stderr)
    );
    let mcp_lines: Vec<serde_json::Value> = String::from_utf8(mcp_out.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(mcp_lines.len(), 2);
    let tools = mcp_lines[0]["result"]["tools"].as_array().unwrap();
    let bvr = tools
        .iter()
        .find(|t| t["name"] == "build_verify_render")
        .unwrap();
    assert!(bvr["inputSchema"]["properties"]["explode"].is_object());
    assert!(
        bvr["inputSchema"]["properties"]["renders"]["items"]["properties"]["explode"].is_object()
    );
    let content = mcp_lines[1]["result"]["content"].as_array().unwrap();
    assert_eq!(mcp_lines[1]["result"]["isError"], false);
    assert_eq!(content.len(), 3, "text + 2 inline PNG blocks");
    assert_ne!(content[1]["data"], content[2]["data"]);
    let mcp_step_text = fs::read_to_string(&mcp_step).unwrap();
    assert_eq!(
        mcp_step_text
            .matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(")
            .count(),
        2
    );
    let mcp_loaded = load_step(mcp_step_text.as_bytes(), "Stack").unwrap();
    close(mcp_loaded.measurements().bbox_min[2], 0.0, 1e-4);
    close(mcp_loaded.measurements().bbox_max[2], 12.0, 1e-4);
}
