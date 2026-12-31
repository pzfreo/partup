use partup::{
    ClipPlane, Cutout, RenderOptions, RenderView, compile, compile_assembly, load_step, load_stl,
    parse, render_png, render_png_with,
};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    fs,
    io::{Read, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::atomic::{AtomicUsize, Ordering},
};

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(tag: &str) -> Self {
        static SEQ: AtomicUsize = AtomicUsize::new(0);
        let id = SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "partup_render_colors_cutout_{tag}_{}_{}",
            std::process::id(),
            id
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).unwrap();
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn write(&self, rel: &str, contents: &str) -> PathBuf {
        let p = self.path.join(rel);
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent).unwrap();
        }
        fs::write(&p, contents).unwrap();
        p
    }

    fn write_bytes(&self, rel: &str, contents: &[u8]) -> PathBuf {
        let p = self.path.join(rel);
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent).unwrap();
        }
        fs::write(&p, contents).unwrap();
        p
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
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

fn compile_str(src: &str) -> partup::Compiled {
    let parsed = parse(src).unwrap();
    compile(&parsed, &BTreeMap::new()).unwrap()
}

fn is_warm_brown([r, g, b]: [u8; 3]) -> bool {
    r > g.saturating_add(30) && g > b.saturating_add(15)
}
fn is_green([r, g, b]: [u8; 3]) -> bool {
    g > r.saturating_add(30) && g > b.saturating_add(15)
}
fn is_red([r, g, b]: [u8; 3]) -> bool {
    r > g.saturating_add(45) && r > b.saturating_add(45)
}
fn is_blue([r, _, b]: [u8; 3]) -> bool {
    b > r.saturating_add(35)
}
fn is_amber([r, g, b]: [u8; 3]) -> bool {
    r > g.saturating_add(20) && g > b.saturating_add(30)
}
fn is_purple([r, g, b]: [u8; 3]) -> bool {
    r > g.saturating_add(35) && b > g.saturating_add(55)
}

fn count_matching(pixels: &[[u8; 3]], pred: impl Fn([u8; 3]) -> bool) -> usize {
    pixels.iter().copied().filter(|&p| pred(p)).count()
}

fn mean_rgb(pixels: &[[u8; 3]], pred: impl Fn([u8; 3]) -> bool) -> Option<[f64; 3]> {
    let mut sum = [0.0; 3];
    let mut n = 0usize;
    for &p in pixels {
        if pred(p) {
            sum[0] += p[0] as f64;
            sum[1] += p[1] as f64;
            sum[2] += p[2] as f64;
            n += 1;
        }
    }
    (n > 0).then(|| [sum[0] / n as f64, sum[1] / n as f64, sum[2] / n as f64])
}

/// Inject ISO 10303-46 `STYLED_ITEM` (solid-level) and `OVERRIDING_STYLED_ITEM`
/// (face-level on the first `ADVANCED_FACE` whose plane lies at the target Z)
/// into a STEP string emitted by `export_step`.
fn inject_step_solid_and_top_face_colors(
    step_text: &str,
    solid_rgb: [f64; 3],
    top_face_rgb: [f64; 3],
) -> String {
    let mut max_id = 0usize;
    let mut brep_id = None;
    let mut geom_ctx_id = None;
    let mut face_ids: Vec<(usize, usize)> = Vec::new();
    let mut plane_axis_ids: BTreeMap<usize, usize> = BTreeMap::new();
    let mut axis_pt_ids: BTreeMap<usize, usize> = BTreeMap::new();
    let mut pt_z: BTreeMap<usize, f64> = BTreeMap::new();

    for line in step_text.lines() {
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix('#') else {
            continue;
        };
        let Some((id_s, rhs)) = rest.split_once('=') else {
            continue;
        };
        let Ok(id) = id_s.trim().parse::<usize>() else {
            continue;
        };
        max_id = max_id.max(id);
        let rhs = rhs.trim();
        if rhs.starts_with("MANIFOLD_SOLID_BREP(") && brep_id.is_none() {
            brep_id = Some(id);
        } else if (rhs.starts_with("GEOMETRIC_REPRESENTATION_CONTEXT(")
            || rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT("))
            && geom_ctx_id.is_none()
        {
            geom_ctx_id = Some(id);
        } else if let Some(inner) = rhs.strip_prefix("ADVANCED_FACE(") {
            // ADVANCED_FACE('', (#loop), #surface, .T.);
            let refs: Vec<usize> = inner
                .split('#')
                .skip(1)
                .filter_map(|part| {
                    let digits: String = part.chars().take_while(|c| c.is_ascii_digit()).collect();
                    digits.parse().ok()
                })
                .collect();
            if let Some(&surf_id) = refs.last() {
                face_ids.push((id, surf_id));
            }
        } else if let Some(inner) = rhs.strip_prefix("PLANE(") {
            if let Some(after_hash) = inner.split('#').nth(1) {
                let digits: String = after_hash
                    .chars()
                    .take_while(|c| c.is_ascii_digit())
                    .collect();
                if let Ok(ax) = digits.parse::<usize>() {
                    plane_axis_ids.insert(id, ax);
                }
            }
        } else if let Some(inner) = rhs.strip_prefix("AXIS2_PLACEMENT_3D(") {
            if let Some(after_hash) = inner.split('#').nth(1) {
                let digits: String = after_hash
                    .chars()
                    .take_while(|c| c.is_ascii_digit())
                    .collect();
                if let Ok(pt) = digits.parse::<usize>() {
                    axis_pt_ids.insert(id, pt);
                }
            }
        } else if let Some(inner) = rhs.strip_prefix("CARTESIAN_POINT(")
            && let Some(l) = inner.rfind('(')
            && let Some(r) = inner[l + 1..].find(')')
        {
            let coords: Vec<f64> = inner[l + 1..l + 1 + r]
                .split(',')
                .filter_map(|s| s.trim().parse::<f64>().ok())
                .collect();
            if coords.len() == 3 {
                pt_z.insert(id, coords[2]);
            }
        }
    }

    let brep_id = brep_id.expect("MANIFOLD_SOLID_BREP not found");
    let geom_ctx_id = geom_ctx_id.expect("GEOMETRIC_REPRESENTATION_CONTEXT not found");
    let top_face_id = face_ids
        .iter()
        .filter_map(|&(fid, surf_id)| {
            let ax = plane_axis_ids.get(&surf_id)?;
            let pt = axis_pt_ids.get(ax)?;
            let z = pt_z.get(pt)?;
            Some((fid, *z))
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(fid, _)| fid)
        .expect("planar top ADVANCED_FACE not found");

    let mut next_id = max_id + 1;
    let mut alloc = || {
        let id = next_id;
        next_id += 1;
        id
    };

    let c_solid = alloc();
    let fsc_solid = alloc();
    let fs_solid = alloc();
    let ssfa_solid = alloc();
    let sss_solid = alloc();
    let ssu_solid = alloc();
    let psa_solid = alloc();
    let si_solid = alloc();

    let c_face = alloc();
    let fsc_face = alloc();
    let fs_face = alloc();
    let ssfa_face = alloc();
    let sss_face = alloc();
    let ssu_face = alloc();
    let psa_face = alloc();
    let osi_face = alloc();
    let mdgpr = alloc();

    let extra = format!(
        "#{c_solid} = COLOUR_RGB('', {:.6}, {:.6}, {:.6});\n\
         #{fsc_solid} = FILL_AREA_STYLE_COLOUR('', #{c_solid});\n\
         #{fs_solid} = FILL_AREA_STYLE('', (#{fsc_solid}));\n\
         #{ssfa_solid} = SURFACE_STYLE_FILL_AREA(#{fs_solid});\n\
         #{sss_solid} = SURFACE_SIDE_STYLE('', (#{ssfa_solid}));\n\
         #{ssu_solid} = SURFACE_STYLE_USAGE(.BOTH., #{sss_solid});\n\
         #{psa_solid} = PRESENTATION_STYLE_ASSIGNMENT((#{ssu_solid}));\n\
         #{si_solid} = STYLED_ITEM('', (#{psa_solid}), #{brep_id});\n\
         #{c_face} = COLOUR_RGB('', {:.6}, {:.6}, {:.6});\n\
         #{fsc_face} = FILL_AREA_STYLE_COLOUR('', #{c_face});\n\
         #{fs_face} = FILL_AREA_STYLE('', (#{fsc_face}));\n\
         #{ssfa_face} = SURFACE_STYLE_FILL_AREA(#{fs_face});\n\
         #{sss_face} = SURFACE_SIDE_STYLE('', (#{ssfa_face}));\n\
         #{ssu_face} = SURFACE_STYLE_USAGE(.BOTH., #{sss_face});\n\
         #{psa_face} = PRESENTATION_STYLE_ASSIGNMENT((#{ssu_face}));\n\
         #{osi_face} = OVER_RIDING_STYLED_ITEM('', (#{psa_face}), #{top_face_id}, #{si_solid});\n\
         #{mdgpr} = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('', (#{si_solid}, #{osi_face}), #{geom_ctx_id});\n",
        solid_rgb[0], solid_rgb[1], solid_rgb[2], top_face_rgb[0], top_face_rgb[1], top_face_rgb[2],
    );

    let marker = "ENDSEC;\nEND-ISO-10303-21;";
    assert!(
        step_text.contains(marker),
        "expected standard STEP DATA terminator"
    );
    step_text.replacen(marker, &format!("{extra}{marker}"), 1)
}

#[test]
fn part_declared_solid_and_face_colors_with_tinted_section_caps() {
    let dir = TempDir::new("part_colors");

    // 1. Uncolored single-solid part: steel-blue exterior + classic warm-brown clip cap,
    //    unchanged even when `color_by_solid: true`.
    let plain = compile_str(
        r#"partdown 2
part "PlainBox" {
  sketch s on xy { r = rect(20, 20) }
  body = extrude(s, 12)
}"#,
    );
    let plain_clip = plain
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            clips: vec![ClipPlane::parse("z=6").unwrap()],
            ..Default::default()
        })
        .unwrap();
    let plain_clip_cbs = plain
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            clips: vec![ClipPlane::parse("z=6").unwrap()],
            color_by_solid: true,
            ..Default::default()
        })
        .unwrap();
    assert_eq!(
        plain_clip, plain_clip_cbs,
        "single-solid uncolored part must stay identical under --color-by-solid"
    );
    let (_, _, plain_cap_px) = decode_rgb_png(&plain_clip);
    let warm_brown = count_matching(&plain_cap_px, is_warm_brown);
    assert!(
        warm_brown > 100_000,
        "uncolored single-solid part must keep classic warm-brown section cap, got {warm_brown}"
    );

    // 2. Declared part-level hex color `#2e9955` (green) renders green in render_png,
    //    Compiled::render_png_with, and CLI `partup render`, and its --clip cap is a
    //    darkened green (clearly darker than its lit top exterior, NOT warm-brown or pale white).
    let green_src = r##"partdown 2
part "GreenPart" {
  color "#2e9955"
  sketch s on xy { r = rect(20, 20) }
  body = extrude(s, 12)
}"##;
    let green = compile_str(green_src);
    let green_iso = green.render_png().unwrap();
    assert_eq!(green_iso, render_png(green.model()).unwrap());
    let (_, _, g_iso_px) = decode_rgb_png(&green_iso);
    let green_ext = count_matching(&g_iso_px, is_green);
    assert!(
        green_ext > 40_000,
        "declared green part must render green exterior, got {green_ext}"
    );

    let green_top_ext = green
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap();
    let green_top_cap = green
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            clips: vec![ClipPlane::parse("z=6").unwrap()],
            ..Default::default()
        })
        .unwrap();
    let (_, _, ext_px) = decode_rgb_png(&green_top_ext);
    let (_, _, cap_px) = decode_rgb_png(&green_top_cap);
    let ext_mean = mean_rgb(&ext_px, is_green).unwrap();
    let cap_mean = mean_rgb(&cap_px, is_green).unwrap();
    let ext_lum = ext_mean[0] + ext_mean[1] + ext_mean[2];
    let cap_lum = cap_mean[0] + cap_mean[1] + cap_mean[2];
    assert!(
        cap_lum + 20.0 < ext_lum,
        "green section cap ({cap_mean:?}) must be noticeably darker than lit exterior ({ext_mean:?})"
    );
    assert_eq!(
        count_matching(&cap_px, |[r, _, b]| r > b.saturating_add(40)),
        0,
        "colored part section cap must not fall back to warm brown"
    );

    // 3. Face-level `targeted_colors`: `body.top`, `body.near([...])`, bare feature `boss`,
    //    blind `pocket.floor`, and later override winning on overlap.
    let face_src = r##"partdown 2
part "MultiFaceColor" {
  color "#3366cc"
  color body.top "#22aa44"
  color body.near([0, -10, 5]) "#dd3333"
  color boss "#ee9922"
  color pocket.floor "#9933cc"
  sketch s on xy { r = rect(24, 20) }
  body = extrude(s, 10)
  sketch b on body.top { c = circle(d: 8, center: [6, 0]) }
  boss = extrude(b, 5)
  sketch p on body.top { h = rect(8, 8, center: [-6, 0]) }
  pocket = cut(p, depth: 4)
}"##;
    let face_part = compile_str(face_src);
    // Top view: green body.top + amber boss + purple pocket.floor.
    let top_png = face_part
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap();
    let (_, _, top_px) = decode_rgb_png(&top_png);
    let top_green = count_matching(&top_px, is_green);
    let top_amber = count_matching(&top_px, is_amber);
    let top_purple = count_matching(&top_px, is_purple);
    assert!(
        top_green > 20_000,
        "expected green body.top, got {top_green}"
    );
    assert!(top_amber > 5_000, "expected amber boss, got {top_amber}");
    assert!(
        top_purple > 5_000,
        "expected purple pocket.floor, got {top_purple}"
    );

    // Front view (-Y facing): red `body.near([0, -10, 5])` front face + amber boss above.
    let front_png = render_png_with(
        face_part.model(),
        &RenderOptions {
            view: RenderView::Front,
            ..Default::default()
        },
    )
    .unwrap();
    let (_, _, front_px) = decode_rgb_png(&front_png);
    let front_red = count_matching(&front_px, is_red);
    assert!(
        front_red > 20_000,
        "expected red body.near([0,-10,5]) front face, got {front_red}"
    );

    // Back view (+Y facing): un-overridden blue base color.
    let back_png = face_part
        .render_png_with(&RenderOptions {
            view: RenderView::Back,
            ..Default::default()
        })
        .unwrap();
    let (_, _, back_px) = decode_rgb_png(&back_png);
    let back_blue = count_matching(&back_px, is_blue);
    assert!(
        back_blue > 20_000,
        "expected blue base color on un-overridden back face, got {back_blue}"
    );

    // Route-color fallback (`made cnc ...` without top-level `color`) via CLI `partup render`.
    let route_path = dir.write(
        "route_colored.part",
        r##"partdown 2
part "RouteRed" {
  made by cnc, color "#cc3333"
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 10)
}"##,
    );
    let out_png = dir.path().join("route_red.png");
    let status = Command::new(partup_bin())
        .args([
            "render",
            route_path.to_str().unwrap(),
            "-o",
            out_png.to_str().unwrap(),
        ])
        .status()
        .unwrap();
    assert!(status.success());
    let (_, _, route_px) = decode_rgb_png(&fs::read(&out_png).unwrap());
    let route_red = count_matching(&route_px, is_red);
    assert!(
        route_red > 30_000,
        "expected red shading from route color fallback, got {route_red}"
    );
}

#[test]
fn step_direct_render_solid_and_face_override_colors_and_fallback() {
    let dir = TempDir::new("step_colors");

    // 1. Uncolored STEP falls back to default steel-blue exterior + warm-brown section cap.
    let plain_box = compile_str(
        r#"partdown 2
part "PlainBox" {
  sketch s on xy { r = rect(20, 20) }
  body = extrude(s, 10)
}"#,
    );
    let plain_step = plain_box.export_step().unwrap();
    let loaded_plain = load_step(plain_step.as_bytes(), "plain").unwrap();
    let plain_png = loaded_plain
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap();
    let (_, _, plain_px) = decode_rgb_png(&plain_png);
    let steel_blue = count_matching(&plain_px, |[r, g, b]| {
        b > r.saturating_add(40) && g > r.saturating_add(20)
    });
    assert!(
        steel_blue > 100_000,
        "uncolored STEP must fall back to steel-blue, got {steel_blue}"
    );

    // 2. AP214/AP242 STEP with solid-level STYLED_ITEM (blue) + face-level
    //    OVERRIDING_STYLED_ITEM (bright red on top face).
    let styled_step =
        inject_step_solid_and_top_face_colors(&plain_step, [0.18, 0.42, 0.85], [0.88, 0.14, 0.14]);
    let styled_path = dir.write("styled_box.step", &styled_step);
    let loaded_styled = load_step(styled_step.as_bytes(), "styled_box").unwrap();

    // Top view: overriding red face color.
    let styled_top = loaded_styled
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap();
    let (_, _, top_px) = decode_rgb_png(&styled_top);
    let top_red = count_matching(&top_px, is_red);
    assert!(
        top_red > 100_000,
        "STEP OVERRIDING_STYLED_ITEM must shade top face red, got {top_red}"
    );

    // Front view: solid-level blue STYLED_ITEM color.
    let styled_front = loaded_styled
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            ..Default::default()
        })
        .unwrap();
    let (_, _, front_px) = decode_rgb_png(&styled_front);
    let front_blue = count_matching(&front_px, is_blue);
    assert!(
        front_blue > 50_000,
        "STEP STYLED_ITEM must shade side faces blue, got {front_blue}"
    );

    // Direct CLI `partup render` on the styled STEP file produces identical red top pixels.
    let cli_png = dir.path().join("styled_cli.png");
    let out = Command::new(partup_bin())
        .args([
            "render",
            styled_path.to_str().unwrap(),
            "--view",
            "top",
            "-o",
            cli_png.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "CLI step render failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert_eq!(fs::read(&cli_png).unwrap(), styled_top);

    // 3. Round-tripped multi-component `.asm` hierarchical STEP preserves per-body STEP colors
    //    and distinct darkened tinted section caps when rendered directly as a `.step`!
    dir.write(
        "red_block.part",
        r##"partdown 2
part "RedBlock" {
  color "#d63838"
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 12)
  frame mate = place(origin: [8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    dir.write(
        "green_block.part",
        r##"partdown 2
part "GreenBlock" {
  color "#28a052"
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 12)
  frame mate = place(origin: [-8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    let asm_src = r#"partdown 2
assembly "TwoColored" {
  use left = part("red_block.part")
  use right = part("green_block.part")
  joint j = fixed(left.mate, right.mate, same_way: true)
}"#;
    let asm_path = dir.write("two_colored.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).unwrap();
    let asm_step = asm.export_step().unwrap();
    let loaded_asm_step = load_step(asm_step.as_bytes(), "two_colored").unwrap();
    let asm_step_clip = loaded_asm_step
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            clips: vec![ClipPlane::parse("z=6").unwrap()],
            ..Default::default()
        })
        .unwrap();
    let (w, h, px) = decode_rgb_png(&asm_step_clip);
    let mut left_red = 0usize;
    let mut right_green = 0usize;
    for y in 0..h {
        for x in 0..w {
            let p = px[y * w + x];
            if x < w / 2 && is_red(p) {
                left_red += 1;
            }
            if x >= w / 2 && is_green(p) {
                right_green += 1;
            }
        }
    }
    assert!(
        left_red > 10_000 && right_green > 10_000,
        "round-tripped assembly STEP must render distinct red ({left_red}) and green ({right_green}) section caps"
    );
}

#[test]
fn assembly_preserves_colors_and_honors_part_face_colors_and_step_wrapper_colors() {
    let dir = TempDir::new("asm_face_and_step_colors");

    // Create a COTS colored STEP file with blue solid + red top face.
    let cots_box = compile_str(
        r#"partdown 2
part "CotsRaw" {
  sketch s on xy { r = rect(14, 14) }
  body = extrude(s, 10)
}"#,
    );
    let cots_step = inject_step_solid_and_top_face_colors(
        &cots_box.export_step().unwrap(),
        [0.16, 0.40, 0.85],
        [0.90, 0.16, 0.16],
    );
    dir.write("cots.step", &cots_step);

    // Component A: `.part` with base color + face-level top color `#22aa44`.
    dir.write(
        "base_plate.part",
        r##"partdown 2
part "BasePlate" {
  color "#d69238"
  color body.top "#22aa44"
  sketch s on xy { r = rect(16, 16) }
  body = extrude(s, 10)
  frame mate = place(origin: [8, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    // Component B: `.part` wrapping `cots.step` with no overriding `color` declaration.
    dir.write(
        "cots_wrap.part",
        r#"partdown 2
part "CotsWrap" {
  stock = import("cots.step")
  frame mate = place(origin: [-7, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"#,
    );
    let asm_src = r#"partdown 2
assembly "FaceAndStepColors" {
  use plate = part("base_plate.part")
  use cots = part("cots_wrap.part")
  joint j = fixed(plate.mate, cots.mate, same_way: true)
}"#;
    let asm_path = dir.write("mix.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).unwrap();

    // Top view: left half shows plate's green `body.top` override; right half shows COTS red top face override!
    let top_png = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap();
    let (w, h, top_px) = decode_rgb_png(&top_png);
    let mut left_green = 0usize;
    let mut right_red = 0usize;
    for y in 0..h {
        for x in 0..w {
            let p = top_px[y * w + x];
            if x < w / 2 && is_green(p) {
                left_green += 1;
            }
            if x >= w / 2 && is_red(p) {
                right_red += 1;
            }
        }
    }
    assert!(
        left_green > 15_000,
        "assembly must preserve .part face-level color override, got {left_green}"
    );
    assert!(
        right_red > 15_000,
        "assembly must preserve imported STEP face-level color override, got {right_red}"
    );

    // Front view: left half shows plate's amber base color; right half shows COTS blue solid color!
    let front_png = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Front,
            ..Default::default()
        })
        .unwrap();
    let (_, _, front_px) = decode_rgb_png(&front_png);
    let mut left_amber = 0usize;
    let mut right_blue = 0usize;
    for y in 0..h {
        for x in 0..w {
            let p = front_px[y * w + x];
            if x < w / 2 && is_amber(p) {
                left_amber += 1;
            }
            if x >= w / 2 && is_blue(p) {
                right_blue += 1;
            }
        }
    }
    assert!(
        left_amber > 10_000 && right_blue > 10_000,
        "expected amber plate ({left_amber}) and blue STEP COTS ({right_blue}) in Front view"
    );
}

#[test]
fn color_by_solid_across_multi_solid_part_step_and_stl() {
    let dir = TempDir::new("color_by_solid");
    let two_solids_src = r#"partdown 2
part "TwoSolids" {
  sketch s on xy {
    a = rect(14, 14, center: [-11, 0])
    b = rect(14, 14, center: [11, 0])
  }
  bodies = extrude(s, 10)
}"#;
    let part_path = dir.write("two_solids.part", two_solids_src);
    let compiled = compile_str(two_solids_src);
    assert_eq!(compiled.model().measurements().solids, 2);

    // Helper verifying distinct blue vs amber halves (in either order) on Top view & Top clip cap.
    let assert_two_distinct_halves = |png: &[u8], label: &str| {
        let (w, h, px) = decode_rgb_png(png);
        let mut left_blue = 0usize;
        let mut left_amber = 0usize;
        let mut right_blue = 0usize;
        let mut right_amber = 0usize;
        for y in 0..h {
            for x in 0..w {
                let [r, _, b] = px[y * w + x];
                if x < w / 2 {
                    if b > r.saturating_add(30) {
                        left_blue += 1;
                    }
                    if r > b.saturating_add(30) {
                        left_amber += 1;
                    }
                } else {
                    if b > r.saturating_add(30) {
                        right_blue += 1;
                    }
                    if r > b.saturating_add(30) {
                        right_amber += 1;
                    }
                }
            }
        }
        let ok = (left_blue > 8_000 && right_amber > 8_000)
            || (left_amber > 8_000 && right_blue > 8_000);
        assert!(
            ok,
            "{label}: expected distinct blue/amber solids across halves, got L(b={left_blue},a={left_amber}) R(b={right_blue},a={right_amber})"
        );
    };

    // 1. Multi-solid `.part`: default is uniform steel-blue; `--color-by-solid` separates solids & caps.
    let default_top = compiled
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap();
    let (_, _, def_px) = decode_rgb_png(&default_top);
    assert_eq!(
        count_matching(&def_px, |[r, _, b]| r > b.saturating_add(30)),
        0,
        "without --color-by-solid, uncolored multi-solid .part stays steel-blue"
    );

    let cbs_opts = RenderOptions {
        view: RenderView::Top,
        color_by_solid: true,
        ..Default::default()
    };
    let cbs_clip_opts = RenderOptions {
        view: RenderView::Top,
        clips: vec![ClipPlane::parse("z=5").unwrap()],
        color_by_solid: true,
        ..Default::default()
    };
    assert_two_distinct_halves(
        &compiled.render_png_with(&cbs_opts).unwrap(),
        "part surface",
    );
    assert_two_distinct_halves(
        &compiled.render_png_with(&cbs_clip_opts).unwrap(),
        "part clip cap",
    );

    // 2. Multi-solid `.step`: `--color-by-solid` works identically on uncolored multi-solid STEP.
    let step_str = compiled.export_step().unwrap();
    let step_path = dir.write("two_solids.step", &step_str);
    let loaded_step = load_step(step_str.as_bytes(), "two_solids").unwrap();
    assert_eq!(loaded_step.measurements().solids, 2);
    assert_two_distinct_halves(
        &loaded_step.render_png_with(&cbs_opts).unwrap(),
        "step surface",
    );
    assert_two_distinct_halves(
        &loaded_step.render_png_with(&cbs_clip_opts).unwrap(),
        "step clip cap",
    );

    // 3. Multi-solid `.stl` (binary & ASCII): `--color-by-solid` works identically via API & CLI!
    let stl_exp = compiled.export_stl().unwrap();
    let stl_path = dir.write_bytes("two_solids.stl", &stl_exp.bytes);
    let loaded_stl = load_stl(&stl_exp.bytes, "two_solids").unwrap();
    assert_eq!(loaded_stl.measurements().solids, 2);
    assert_two_distinct_halves(
        &loaded_stl.render_png_with(&cbs_opts).unwrap(),
        "stl surface",
    );
    assert_two_distinct_halves(
        &loaded_stl.render_png_with(&cbs_clip_opts).unwrap(),
        "stl clip cap",
    );

    // Verify CLI `partup render --color-by-solid` works on `.part`, `.step`, and `.stl`.
    for (label, input_path) in [
        ("cli-part", &part_path),
        ("cli-step", &step_path),
        ("cli-stl", &stl_path),
    ] {
        let out_png = dir.path().join(format!("{label}.png"));
        let out = Command::new(partup_bin())
            .args([
                "render",
                input_path.to_str().unwrap(),
                "--view",
                "top",
                "--clip",
                "z=5",
                "--color-by-solid",
                "-o",
                out_png.to_str().unwrap(),
                "--json",
            ])
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "{label} failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let meta: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(meta["color_by_solid"], json!(true));
        assert_two_distinct_halves(&fs::read(&out_png).unwrap(), label);
    }
}

#[test]
fn cutout_quadrant_and_octant_on_concentric_assembly_and_parts() {
    let dir = TempDir::new("cutout_concentric");

    // Concentric 3-part assembly centered at (0, 0), Z = 0..24:
    //   outer housing (blue, OD 40, ID 26)
    //   middle bushing (amber, OD 25.6, ID 16)
    //   inner solid shaft (green, OD 15.6)
    dir.write(
        "housing.part",
        r##"partdown 2
part "Housing" {
  color "#3b82c4"
  sketch s on xy { r = circle(d: 40) - circle(d: 26) }
  body = extrude(s, 24)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    dir.write(
        "bushing.part",
        r##"partdown 2
part "Bushing" {
  color "#e69f48"
  sketch s on xy { r = circle(d: 25.6) - circle(d: 16) }
  body = extrude(s, 24)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    dir.write(
        "shaft.part",
        r##"partdown 2
part "Shaft" {
  color "#2e9955"
  sketch s on xy { r = circle(d: 15.6) }
  body = extrude(s, 24)
  frame axis = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}"##,
    );
    let asm_src = r#"partdown 2
assembly "ConcentricBearing" {
  use housing = part("housing.part")
  use bushing = part("bushing.part")
  use shaft = part("shaft.part")
  joint j1 = fixed(housing.axis, bushing.axis, same_way: true)
  joint j2 = fixed(bushing.axis, shaft.axis, same_way: true)
}"#;
    let asm_path = dir.write("concentric.asm", asm_src);
    let asm = compile_assembly(asm_src, &asm_path).unwrap();

    // 1. 2-plane 3/4 quadrant cutaway `--cutout +x,-y`:
    //    In Top view (+X right, +Y up, so screen +Y down => bottom-right is (+X, -Y)),
    //    3 quadrants remain filled and bottom-right (+X, -Y) quadrant is empty background!
    let q_cut = Cutout::parse("+x,-y").unwrap();
    let top_q = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            cutouts: vec![q_cut.clone()],
            ..Default::default()
        })
        .unwrap();
    let (w, h, top_q_px) = decode_rgb_png(&top_q);
    let bg = top_q_px[0];
    let quad_non_bg = |x0: usize, x1: usize, y0: usize, y1: usize| {
        let mut count = 0usize;
        for y in y0..y1 {
            for x in x0..x1 {
                if top_q_px[y * w + x] != bg {
                    count += 1;
                }
            }
        }
        count
    };
    let tl = quad_non_bg(80, w / 2 - 20, 80, h / 2 - 20); // (-x, +y) kept
    let tr = quad_non_bg(w / 2 + 20, w - 80, 80, h / 2 - 20); // (+x, +y) kept
    let bl = quad_non_bg(80, w / 2 - 20, h / 2 + 20, h - 80); // (-x, -y) kept
    let br = quad_non_bg(w / 2 + 20, w - 80, h / 2 + 20, h - 80); // (+x, -y) REMOVED
    assert!(
        tl > 30_000 && tr > 30_000 && bl > 30_000,
        "all 3 kept quadrants must remain solid: tl={tl}, tr={tr}, bl={bl}"
    );
    assert_eq!(
        br, 0,
        "removed (+x, -y) quadrant must be completely empty background (zero ghost edges/caps), got {br}"
    );

    // 2. Iso view with `--cutout +x,-y`: exposes all three concentric solids' colors
    //    (blue housing, amber bushing, green inner shaft) on BOTH perpendicular cut planes!
    let iso_q = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Iso,
            cutouts: vec![q_cut.clone()],
            edges: Some(true),
            ..Default::default()
        })
        .unwrap();
    let (_, _, iso_q_px) = decode_rgb_png(&iso_q);
    let iso_blue = count_matching(&iso_q_px, is_blue);
    let iso_amber = count_matching(&iso_q_px, is_amber);
    let iso_green = count_matching(&iso_q_px, is_green);
    assert!(
        iso_blue > 20_000 && iso_amber > 10_000 && iso_green > 8_000,
        "3/4 cutaway Iso must expose all 3 concentric solids: blue={iso_blue}, amber={iso_amber}, green={iso_green}"
    );
    // Verify BOTH cut planes (x=0 visible from Right view, y=0 visible from Front view)
    // expose all 3 concentric solids' tinted section caps!
    for (view, label) in [
        (RenderView::Right, "x=0 cap"),
        (RenderView::Front, "y=0 cap"),
    ] {
        let side_png = asm
            .render_png_with(&RenderOptions {
                view,
                cutouts: vec![q_cut.clone()],
                ..Default::default()
            })
            .unwrap();
        let (_, _, side_px) = decode_rgb_png(&side_png);
        let sb = count_matching(&side_px, is_blue);
        let sa = count_matching(&side_px, is_amber);
        let sg = count_matching(&side_px, is_green);
        assert!(
            sb > 5_000 && sa > 5_000 && sg > 5_000,
            "{label} ({view:?}) must show all 3 concentric tinted caps: blue={sb}, amber={sa}, green={sg}"
        );
    }

    // 3. Monochrome `--line-art` with `--cutout +x,-y` on a single solid cylinder:
    //    pure white bg + dark ink, zero chromatic fill, and draws the internal vertical
    //    re-entrant corner crease along the center axis (0, 0, z)!
    let solid_cyl = compile_str(
        r#"partdown 2
part "SolidCyl" {
  sketch s on xy { c = circle(d: 30) }
  body = extrude(s, 20)
}"#,
    );
    let la_cut = solid_cyl
        .render_png_with(&RenderOptions {
            view: RenderView::Iso,
            cutouts: vec![q_cut.clone()],
            line_art: true,
            ..Default::default()
        })
        .unwrap();
    let (lw, lh, la_px) = decode_rgb_png(&la_cut);
    assert_eq!(la_px[0], [255, 255, 255]);
    let saturated = count_matching(&la_px, |[r, g, b]| {
        r.max(g).max(b).saturating_sub(r.min(g).min(b)) > 35
    });
    assert_eq!(saturated, 0, "line-art cutout must remain monochrome");
    // In Iso view of centered cylinder `[-15..15]x[-15..15]x[0..20]`, the center axis
    // `(0, 0, z)` projects onto a vertical line near x = lw/2 through the middle of the image.
    // Because of 2x2 supersampling on a 2-subpixel line straddling a pixel boundary, ink pixels
    // over LINE_ART_CAP ([234, 238, 242]) average to [127, 135, 144] (or [20, 32, 46] centered).
    let mut center_ink = 0usize;
    for y in (lh / 3)..(2 * lh / 3) {
        let row_has_ink = ((lw / 2 - 20)..(lw / 2 + 20)).any(|x| {
            let [r, g, b] = la_px[y * lw + x];
            r < 160 && g < 160 && b < 160
        });
        if row_has_ink {
            center_ink += 1;
        }
    }
    assert!(
        center_ink > 100,
        "line-art 3/4 cutaway must draw the vertical internal corner crease along (0,0,z), got {center_ink} rows"
    );

    // Conversely, a hollow tube with an open central bore along (0,0,z) must NOT draw a
    // phantom vertical crease down the empty bore axis in `--cutout +x,-y --line-art`.
    let hollow_tube = compile_str(
        r#"partdown 2
part "HollowTube" {
  sketch s on xy { c = circle(d: 30) - circle(d: 14) }
  body = extrude(s, 20)
}"#,
    );
    let tube_la = hollow_tube
        .render_png_with(&RenderOptions {
            view: RenderView::Iso,
            cutouts: vec![q_cut.clone()],
            line_art: true,
            ..Default::default()
        })
        .unwrap();
    let (tw, th, tube_px) = decode_rgb_png(&tube_la);
    // Right along the empty center axis x = tw/2 ± 2 in the vertical middle band of the bore:
    // no continuous vertical crease exists.
    let mut tube_axis_ink = 0usize;
    for y in (th * 45 / 100)..(th * 60 / 100) {
        let axis_hit = ((tw / 2 - 2)..=(tw / 2 + 2)).any(|x| {
            let [r, g, b] = tube_px[y * tw + x];
            r < 160 && g < 160 && b < 160
        });
        if axis_hit {
            tube_axis_ink += 1;
        }
    }
    assert!(
        tube_axis_ink < 15,
        "hollow bore must not draw a phantom vertical crease down empty air at (0,0,z), got {tube_axis_ink} rows"
    );

    // 4. 3-plane 7/8 octant cutaway `--cutout +x,-y,+z=12`:
    //    In Top view, the (+x,-y) quadrant is NOW filled by the z=12 horizontal section cap
    //    showing all 3 concentric solids' tinted horizontal caps!
    let oct_cut = Cutout::parse("+x,-y,+z=12").unwrap();
    let top_oct = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            cutouts: vec![oct_cut.clone()],
            ..Default::default()
        })
        .unwrap();
    let (_, _, oct_px) = decode_rgb_png(&top_oct);
    let mut oct_br_blue = 0usize;
    let mut oct_br_amber = 0usize;
    let mut oct_br_green = 0usize;
    for y in (h / 2 + 10)..(h - 40) {
        for x in (w / 2 + 10)..(w - 40) {
            let p = oct_px[y * w + x];
            if is_blue(p) {
                oct_br_blue += 1;
            }
            if is_amber(p) {
                oct_br_amber += 1;
            }
            if is_green(p) {
                oct_br_green += 1;
            }
        }
    }
    assert!(
        oct_br_blue > 8_000 && oct_br_amber > 3_000 && oct_br_green > 3_000,
        "7/8 octant Top view must show all 3 concentric tinted caps on z=12 in (+x,-y): blue={oct_br_blue}, amber={oct_br_amber}, green={oct_br_green}"
    );
    let iso_oct = asm
        .render_png_with(&RenderOptions {
            view: RenderView::Iso,
            cutouts: vec![oct_cut],
            edges: Some(true),
            ..Default::default()
        })
        .unwrap();
    assert_ne!(iso_q, iso_oct);
}

#[test]
fn cli_build_session_mcp_completions_and_validation_for_colors_and_cutout() {
    let dir = TempDir::new("cli_session_mcp");
    let part_path = dir.write(
        "two_blocks.part",
        r#"partdown 2
part "TwoBlocks" {
  sketch s on xy {
    a = rect(14, 14, center: [-10, 0])
    b = rect(14, 14, center: [10, 0])
  }
  bodies = extrude(s, 12)
}"#,
    );

    // 1. Invalid `--cutout` specs fail with usage error.
    for bad in ["+x", "+x,-x", "x,y,z,x", "+x,-y=nan"] {
        let out = Command::new(partup_bin())
            .args([
                "render",
                part_path.to_str().unwrap(),
                "--cutout",
                bad,
                "-o",
                dir.path().join("bad.png").to_str().unwrap(),
            ])
            .output()
            .unwrap();
        assert!(
            !out.status.success(),
            "expected invalid --cutout '{bad}' to fail"
        );
    }

    // 2. `partup build` rejects `--cutout` and `--color-by-solid` without `--render` or `--out`.
    for extra in [vec!["--cutout", "+x,-y"], vec!["--color-by-solid"]] {
        let step_out = dir.path().join("rejected.step");
        let mut args = vec![
            "build",
            part_path.to_str().unwrap(),
            "-o",
            step_out.to_str().unwrap(),
        ];
        args.extend(extra);
        let out = Command::new(partup_bin()).args(&args).output().unwrap();
        assert!(
            !out.status.success(),
            "build without --render/--out must reject render-only flags"
        );
    }

    // 3. `partup build --render ... --cutout=+x,-y --color-by-solid --json` succeeds and reports metadata.
    let step_out = dir.path().join("built.step");
    let png_out = dir.path().join("built.png");
    let build_out = Command::new(partup_bin())
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            step_out.to_str().unwrap(),
            "--render",
            png_out.to_str().unwrap(),
            "--cutout=+x,-y",
            "--color-by-solid",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        build_out.status.success(),
        "build failed: {}",
        String::from_utf8_lossy(&build_out.stderr)
    );
    let build_meta: Value = serde_json::from_slice(&build_out.stdout).unwrap();
    assert_eq!(build_meta["ok"], json!(true));
    assert_eq!(build_meta["cutouts"], json!(["x,-y"]));
    assert_eq!(build_meta["color_by_solid"], json!(true));
    assert!(png_out.exists());

    // 4. `partup session`: top-level + per-render overrides + validation.
    let sess_png_1 = dir.path().join("sess1.png");
    let sess_png_2 = dir.path().join("sess2.png");
    let reqs = [
        // Top-level cutouts without renders -> E_USAGE
        json!({
            "id": 1,
            "op": "build_verify_render",
            "params": {
                "path": part_path,
                "cutouts": ["+x,-y"],
            }
        }),
        // Top-level color_by_solid without renders -> E_USAGE
        json!({
            "id": 2,
            "op": "build_verify_render",
            "params": {
                "path": part_path,
                "color_by_solid": true,
            }
        }),
        // Top-level defaults inherited by renders[0] and overridden by renders[1]
        json!({
            "id": 3,
            "op": "build_verify_render",
            "params": {
                "path": part_path,
                "cutouts": ["+x,-y"],
                "color_by_solid": true,
                "renders": [
                    { "view": "iso", "output": sess_png_1, "inline_base64": false },
                    { "view": "top", "cutouts": ["+x,-y,+z=6"], "color_by_solid": false, "output": sess_png_2, "inline_base64": false }
                ]
            }
        }),
        json!({ "id": 4, "op": "shutdown" }),
    ];
    let mut child = Command::new(partup_bin())
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let stdin = child.stdin.as_mut().unwrap();
        for req in &reqs {
            writeln!(stdin, "{req}").unwrap();
        }
    }
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    let lines: Vec<Value> = String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(lines[0]["ok"], json!(false));
    assert_eq!(lines[0]["result"]["errors"][0]["code"], json!("E_USAGE"));
    assert_eq!(lines[1]["ok"], json!(false));
    assert_eq!(lines[1]["result"]["errors"][0]["code"], json!("E_USAGE"));
    assert_eq!(lines[2]["ok"], json!(true), "session reply: {}", lines[2]);
    assert_eq!(lines[2]["result"]["renders"][0]["cutouts"], json!(["x,-y"]));
    assert_eq!(
        lines[2]["result"]["renders"][0]["color_by_solid"],
        json!(true)
    );
    assert_eq!(
        lines[2]["result"]["renders"][1]["cutouts"],
        json!(["x,-y,z=6"])
    );
    assert!(
        lines[2]["result"]["renders"][1]
            .get("color_by_solid")
            .is_none()
    );
    assert!(sess_png_1.exists() && sess_png_2.exists());

    // 5. `partup mcp` `tools/list` exposes `cutouts` and `color_by_solid` schemas.
    let mut mcp = Command::new(partup_bin())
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
            json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "test", "version": "1"}}})
        )
        .unwrap();
        writeln!(
            stdin,
            "{}",
            json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}})
        )
        .unwrap();
    }
    let mcp_out = mcp.wait_with_output().unwrap();
    assert!(mcp_out.status.success());
    let mcp_lines: Vec<Value> = String::from_utf8(mcp_out.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let tools = mcp_lines[1]["result"]["tools"].as_array().unwrap();
    for tool_name in ["build_verify_render", "assembly_integrate"] {
        let tool = tools.iter().find(|t| t["name"] == tool_name).unwrap();
        let props = &tool["inputSchema"]["properties"];
        assert!(
            props.get("cutouts").is_some(),
            "{tool_name} schema missing top-level cutouts"
        );
        assert!(
            props.get("color_by_solid").is_some(),
            "{tool_name} schema missing top-level color_by_solid"
        );
        let item_props = &props["renders"]["items"]["properties"];
        assert!(
            item_props.get("cutouts").is_some(),
            "{tool_name} renders item schema missing cutouts"
        );
        assert!(
            item_props.get("color_by_solid").is_some(),
            "{tool_name} renders item schema missing color_by_solid"
        );
    }

    // 6. Shell completions for Bash, Zsh, Fish, and PowerShell include `--cutout` and `--color-by-solid`.
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let comp = Command::new(partup_bin())
            .args(["completions", shell])
            .output()
            .unwrap();
        assert!(comp.status.success(), "completions {shell} failed");
        let text = String::from_utf8(comp.stdout).unwrap();
        let (cutout_pat, cbs_pat) = if shell == "fish" {
            ("-l cutout", "-l color-by-solid")
        } else {
            ("--cutout", "--color-by-solid")
        };
        assert!(
            text.contains(cutout_pat),
            "{shell} completions missing {cutout_pat}"
        );
        assert!(
            text.contains(cbs_pat),
            "{shell} completions missing {cbs_pat}"
        );
    }
}

#[test]
fn floor_and_reversed_start_end_color_targets_respect_sweep_sense() {
    // 1. Overhanging C-channel pocket where BOTH `pocket.end` (ceiling z=8) and `pocket.start`
    //    (floor z=2) survive: `color pocket.floor "#dd2222"` must color ONLY z=2 (visible from Top
    //    when clipped at z=5), NOT the ceiling z=8 (visible from Bottom when clipped at z=5).
    let channel_src = r##"partdown 2
part "OverhangPocket" {
  color "#5ba2d6"
  sketch base on xy { r = rect(24, 24) }
  body = extrude(base, 12)
  sketch slot_sk on xz { r = rect(14, 4, center: [0, 6]) }
  slot = cut(slot_sk)
  sketch p on xy(8) { c = circle(r: 5) }
  pocket = cut(p, depth: 6)
  color pocket.floor "#dd2222"
}"##;
    let channel = compile_str(channel_src);
    let top_floor = channel
        .render_png_with(&RenderOptions {
            view: RenderView::Top,
            clips: vec![ClipPlane::parse("z=5").unwrap()],
            ..Default::default()
        })
        .unwrap();
    let (_, _, tf_px) = decode_rgb_png(&top_floor);
    let red_floor = count_matching(&tf_px, is_red);
    assert!(
        red_floor > 2_000,
        "pocket.floor at z=2 must render red from Top (clipped z<=5), got {red_floor}"
    );

    let bottom_ceiling = channel
        .render_png_with(&RenderOptions {
            view: RenderView::Bottom,
            clips: vec![ClipPlane::parse("-z=5").unwrap()],
            ..Default::default()
        })
        .unwrap();
    let (_, _, bc_px) = decode_rgb_png(&bottom_ceiling);
    let red_ceiling = count_matching(&bc_px, is_red);
    assert_eq!(
        red_ceiling, 0,
        "pocket.floor must NOT color surviving pocket.end ceiling at z=8, got {red_ceiling} red px"
    );

    // 2. Reversed extrude (`down: true`, `sweep_dir < 0`): `boss.start` is the sketch plane z=0
    //    (visible in Top view), while `boss.end` is z=-10 (visible in Bottom view).
    let rev_src = r##"partdown 2
part "ReversedExtrude" {
  color "#5ba2d6"
  sketch s on xy { r = rect(20, 20) }
  boss = extrude(s, 10, down: true)
  color boss.start "#22aa44"
}"##;
    let rev = compile_str(rev_src);
    let (_, _, rev_top) = decode_rgb_png(
        &rev.render_png_with(&RenderOptions {
            view: RenderView::Top,
            ..Default::default()
        })
        .unwrap(),
    );
    let (_, _, rev_bot) = decode_rgb_png(
        &rev.render_png_with(&RenderOptions {
            view: RenderView::Bottom,
            ..Default::default()
        })
        .unwrap(),
    );
    assert!(
        count_matching(&rev_top, is_green) > 20_000,
        "boss.start on down:true extrude must color sketch plane z=0 (Top view)"
    );
    assert_eq!(
        count_matching(&rev_bot, is_green),
        0,
        "boss.start on down:true extrude must NOT color far plane z=-10 (Bottom view)"
    );
}
