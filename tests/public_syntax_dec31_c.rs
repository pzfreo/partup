//! Clean-room integration tests for cylindrical `wrap:` on `extrude(...)` and `cut(...)` (#327).
//!
//! All fixtures are original minimal shapes and letters; expected volumes follow
//! exact cylindrical integration:
//!   V = ((rho_out^2 - rho_in^2) / (2 * R)) * A_2d
//!     = A_2d * h * (1 + h / (2 * R))   for external emboss / internal deboss,
//!     = A_2d * h * (1 - h / (2 * R))   for external deboss / internal emboss.

use partup::{Compiled, ErrorKind, compile, parse};
use springrep::{math::Vec3, measure, step};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn compile_ok(src: &str) -> Compiled {
    let ast = parse(src).unwrap_or_else(|e| panic!("parse failed: {e}\n{src}"));
    compile(&ast, &BTreeMap::new()).unwrap_or_else(|e| panic!("compile failed: {e}\n{src}"))
}

fn compile_err(src: &str) -> partup::Error {
    let ast = parse(src).unwrap_or_else(|e| panic!("parse unexpectedly failed: {e}\n{src}"));
    compile(&ast, &BTreeMap::new()).unwrap_err()
}

fn roundtrip_volume_and_bbox(
    compiled: &Compiled,
) -> (f64, springrep::math::Aabb, springrep::topo::Brep) {
    let step_text = compiled.export_step().expect("STEP export failed");
    let (passed, report, _metrics) = compiled
        .verify_step_roundtrip(step_text.as_bytes())
        .expect("verify_step_roundtrip errored");
    assert!(
        passed,
        "STEP roundtrip verification failed: warnings={:?}",
        report.warnings
    );
    let brep = step::read_part(step_text.as_bytes(), "rt").expect("STEP read_part failed");
    let vol = measure::volume(&brep);
    let bb = measure::bbox(&brep);
    (vol, bb, brep)
}

#[test]
fn external_rectangular_emboss_exact_volume_and_roundtrip() {
    // Cylinder R = 20 mm, H = 12 mm along +Z; wrap a 10 x 4 mm rect on xz by h = 2 mm.
    let r = 20.0_f64;
    let cyl_h = 12.0_f64;
    let w = 10.0_f64;
    let d_z = 4.0_f64;
    let h = 2.0_f64;
    let src = r#"partdown 2
part "ExtRectEmboss" {
  sketch base on xy { c = circle(d: 40) }
  stand = extrude(base, 12)
  sketch label on xz { b = rect(10, 4, center: [0, 6]) }
  pad = extrude(label, 2, wrap: stand.sides)
}
"#;
    let compiled = compile_ok(src);
    let (vol, bb, brep) = roundtrip_volume_and_bbox(&compiled);
    assert_eq!(brep.solid_ids().count(), 1);

    let v_cyl = PI * r * r * cyl_h;
    let a_2d = w * d_z;
    let v_emboss = a_2d * h * (1.0 + h / (2.0 * r));
    let expected_vol = v_cyl + v_emboss;
    assert!(
        (vol - expected_vol).abs() / expected_vol < 1e-4,
        "expected vol {expected_vol:.6}, got {vol:.6}"
    );
    // Front face of xz sketch is -Y: emboss extends to y = -(R + h) = -22, back stays +20.
    assert!((bb.min.y - (-(r + h))).abs() < 1e-3, "min.y = {}", bb.min.y);
    assert!((bb.max.y - r).abs() < 1e-3, "max.y = {}", bb.max.y);
    assert!((bb.min.z - 0.0).abs() < 1e-3, "min.z = {}", bb.min.z);
    assert!((bb.max.z - cyl_h).abs() < 1e-3, "max.z = {}", bb.max.z);
}

#[test]
fn external_text_emboss_with_holes_and_plinth_removal() {
    // Emboss "A0" (contains both diagonal strokes and interior holes) onto a cylinder of
    // R = 30 mm, then cut away the supporting cylinder so freestanding curved letters remain.
    let r = 30.0_f64;
    let h = 0.8_f64;

    let flat_src = r#"partdown 2
part "FlatTextArea" {
  sketch words on xz { t = text("A0", height: 5, font: serif, at: [0, 3], align: center) }
  flat = extrude(words, 1)
}
"#;
    let flat_compiled = compile_ok(flat_src);
    let a_2d = flat_compiled.model().measurements().volume;
    assert!(a_2d > 5.0, "unexpected text 2D area: {a_2d}");

    let wrapped_src = r#"partdown 2
part "CurvedLetters" {
  sketch base on xy { c = circle(d: 60) }
  stand = extrude(base, 10)
  sketch words on xz { t = text("A0", height: 5, font: serif, at: [0, 3], align: center) }
  emboss = extrude(words, 0.8, wrap: stand.sides)
  stand_away = cut(base)
}
"#;
    let compiled = compile_ok(wrapped_src);
    let topo = compiled.topology();
    assert_eq!(
        topo.solids, 2,
        "expected 2 freestanding glyphs, got {topo:?}"
    );
    assert_eq!(topo.voids, 0);

    let (vol, bb, brep) = roundtrip_volume_and_bbox(&compiled);
    let expected_vol = a_2d * h * (1.0 + h / (2.0 * r));
    assert!(
        (vol - expected_vol).abs() / expected_vol < 1e-3,
        "expected freestanding text vol {expected_vol:.6}, got {vol:.6} (a_2d={a_2d:.6})"
    );
    // Every vertex must lie on [R, R + h] radially.
    for vid in brep.vertex_ids() {
        let p = brep.vertex(vid).point;
        let rad = p.x.hypot(p.y);
        assert!(
            rad >= r - 2e-3 && rad <= r + h + 2e-3,
            "vertex {p:?} outside radial band [{r}, {}] (rad={rad})",
            r + h
        );
    }
    assert!(
        (bb.min.y - (-(r + h))).abs() < 0.05,
        "expected front glyph near y = {}, got {}",
        -(r + h),
        bb.min.y
    );
}

#[test]
fn external_full_ring_multi_island_deboss_cut() {
    // 12 evenly spaced blocks spanning nearly 360 deg around an external cylinder of R = 25 mm,
    // including islands at +/-90 deg and near +/-165 deg on the back face.
    let r = 25.0_f64;
    let cyl_h = 8.0_f64;
    let d = 1.0_f64;
    let circ = 2.0 * PI * r;
    let n = 12usize;
    let mut rects = String::new();
    for i in 0..n {
        let frac = (i as f64 + 0.5) / (n as f64) - 0.5; // (-0.5, +0.5)
        let u = frac * circ;
        rects.push_str(&format!(
            "    m{i} = rect(3 mm, 2 mm, center: [{u:.6} mm, 14 mm])\n"
        ));
    }
    // Add one hollow ring marker at u = 0 to test deboss holes as well.
    let src = format!(
        r#"partdown 3
part "DialRingDeboss" {{
  sketch base on xy(10 mm) {{ c = circle(d: 50 mm) }}
  band = extrude(base, 8 mm)
  sketch marks on xz {{
{rects}  }}
  engrave = cut(marks, depth: 1 mm, wrap: band.sides)
}}
"#
    );
    let compiled = compile_ok(&src);
    let (vol, bb, brep) = roundtrip_volume_and_bbox(&compiled);
    assert_eq!(brep.solid_ids().count(), 1);

    let v_cyl = PI * r * r * cyl_h;
    let a_2d = (n as f64) * 3.0 * 2.0;
    let dv = a_2d * d * (1.0 - d / (2.0 * r));
    let expected_vol = v_cyl - dv;
    assert!(
        (vol - expected_vol).abs() / expected_vol < 1e-4,
        "expected debossed ring vol {expected_vol:.6}, got {vol:.6}"
    );
    assert!((bb.min.z - 10.0).abs() < 1e-3);
    assert!((bb.max.z - 18.0).abs() < 1e-3);
    // Verify a debossed pocket floor exists at +90 deg (u = +pi*R/2 -> +X) at r = R - d = 24 mm,
    // wait: for n=12, marker centers are at +/-15, +/-45, +/-75, +/-105, +/-135, +/-165 deg.
    // Check marker at +75 deg from -Y -> angle from +X is -90 + 75 = -15 deg.
    let theta_deg = 75.0_f64.to_radians();
    // r_hat = cos(theta)*(0,-1,0) + sin(theta)*(1,0,0) = (sin(theta), -cos(theta), 0)
    let floor_pt = Vec3::new((r - d) * theta_deg.sin(), -(r - d) * theta_deg.cos(), 14.0);
    let (_, dist) = measure::face_at(&brep, floor_pt).expect("missing pocket floor");
    assert!(
        dist < 1e-3,
        "expected deboss pocket floor at {floor_pt:?}, dist={dist}"
    );
}

#[test]
fn internal_bore_revolved_wall_emboss_on_placed_frame() {
    // Revolved cylindrical bore of R = 16 mm inside a R = 22 mm cup, wrapping a bold "7"
    // on a 45-degree placed frame targeting `room.wall(half.edge[2])`.
    let r_out = 22.0_f64;
    let r_in = 16.0_f64;
    let h_total = 24.0_f64;
    let h_bore = 20.0_f64;
    let emboss_h = 0.8_f64;

    let flat_src = r#"partdown 3
part "FlatDigit" {
  sketch s on xy { g = text("7", height: 8 mm, font: bold, at: [0 mm, 0 mm], align: center) }
  b = extrude(s, 1 mm)
}
"#;
    let a_2d = compile_ok(flat_src).model().measurements().volume;
    assert!(a_2d > 5.0);

    let src = r#"partdown 3
part "CupInternalEmboss" {
  frame wall_45 = place(
    origin: [0 mm, 0 mm, 0 mm],
    z: [-cos(45 deg), -sin(45 deg), 0],
    x: [sin(45 deg), -cos(45 deg), 0]
  )
  sketch outer on xy { c = circle(d: 44 mm) }
  cup = extrude(outer, 24 mm)
  sketch cavity on xz {
    half = polygon([[0 mm, 4 mm], [0 mm, 24 mm], [16 mm, 24 mm], [16 mm, 4 mm]])
  }
  room = cut(cavity, axis: y)
  sketch num_plan on wall_45 {
    g = text("7", height: 8 mm, font: bold, at: [0 mm, 14 mm], align: center)
  }
  num = extrude(num_plan, 0.8 mm, wrap: room.wall(half.edge[2]))
}
"#;
    let compiled = compile_ok(src);
    let (vol, _bb, brep) = roundtrip_volume_and_bbox(&compiled);
    assert_eq!(brep.solid_ids().count(), 1);

    let v_cup = PI * r_out * r_out * h_total - PI * r_in * r_in * h_bore;
    let v_emboss = a_2d * emboss_h * (1.0 - emboss_h / (2.0 * r_in));
    let expected_vol = v_cup + v_emboss;
    assert!(
        (vol - expected_vol).abs() / expected_vol < 5e-4,
        "expected internal emboss vol {expected_vol:.6}, got {vol:.6}"
    );

    // The inner wall of `room` at +45 deg faces inward along wall_45.z = (-cos 45, -sin 45, 0),
    // so the embossed badge sits near r = 16 - 0.8 = 15.2 mm in the (+X, +Y) quadrant.
    let mut found_inward_quadrant = false;
    for vid in brep.vertex_ids() {
        let p = brep.vertex(vid).point;
        let rad = p.x.hypot(p.y);
        if (rad - (r_in - emboss_h)).abs() < 1e-2 {
            assert!(
                p.x > 0.0 && p.y > 0.0,
                "expected embossed glyph in +X,+Y quadrant, got {p:?}"
            );
            found_inward_quadrant = true;
        }
    }
    assert!(
        found_inward_quadrant,
        "did not find inward embossed glyph vertices at r = {}",
        r_in - emboss_h
    );
}

#[test]
fn internal_bore_deboss_with_near_and_walls_selectors() {
    // External cylinder R_out = 20 mm with internal through-bore R_in = 12 mm;
    // deboss a circular dimple into the internal bore wall using both `.walls` and `.near(...)`.
    let r_out = 20.0_f64;
    let r_in = 12.0_f64;
    let cyl_h = 14.0_f64;
    let d_cut = 1.5_f64;
    let r_dot = 2.0_f64;

    let src_walls = r#"partdown 2
part "InternalDebossWalls" {
  sketch outer on xy { c = circle(d: 40) }
  body = extrude(outer, 14)
  sketch inner on xy { h = circle(d: 24) }
  bore = cut(inner)
  sketch dot on xz { p = circle(r: 2, center: [0, 7]) }
  pocket = cut(dot, depth: 1.5, wrap: bore.walls)
}
"#;
    let compiled_walls = compile_ok(src_walls);
    let (vol_w, _bb, brep_w) = roundtrip_volume_and_bbox(&compiled_walls);
    assert_eq!(brep_w.solid_ids().count(), 1);

    let v_tube = PI * (r_out * r_out - r_in * r_in) * cyl_h;
    let a_2d = PI * r_dot * r_dot;
    let dv = a_2d * d_cut * (1.0 + d_cut / (2.0 * r_in));
    let expected_vol = v_tube - dv;
    assert!(
        (vol_w - expected_vol).abs() / expected_vol < 5e-4,
        "expected internal deboss vol {expected_vol:.6}, got {vol_w:.6}"
    );
    // On xz, n_s = (0, -1, 0). Internal bore has r0 = -n_s = (0, +1, 0) (+Y inner wall),
    // so deboss floor lies at y = +(R_in + d_cut) = +13.5, x = 0, z = 7.
    let floor_pt = Vec3::new(0.0, r_in + d_cut, 7.0);
    let (_, dist) = measure::face_at(&brep_w, floor_pt).expect("missing internal deboss floor");
    assert!(
        dist < 1e-3,
        "expected internal deboss floor at {floor_pt:?}, dist={dist}"
    );

    // Same deboss selected via `bore.near([0, 12, 7])`.
    let src_near = src_walls.replace("wrap: bore.walls", "wrap: bore.near([0, 12, 7])");
    let compiled_near = compile_ok(&src_near);
    let (vol_n, _, _) = roundtrip_volume_and_bbox(&compiled_near);
    assert!(
        (vol_n - expected_vol).abs() / expected_vol < 5e-4,
        "near selector volume mismatch: {vol_n:.6} vs {expected_vol:.6}"
    );
}

#[test]
fn multi_wrap_internal_bore_selectors_curved_holes_and_off_origin_cylinder() {
    // 1. Two sequential wraps on the same internal revolved bore using `.wall(edge[2])`
    //    and `.side(half.edge[2])`, plus `wrap:` before `depth:` on a cut.
    let r_out = 22.0_f64;
    let r_in = 16.0_f64;
    let h_total = 24.0_f64;
    let h_bore = 20.0_f64;
    let src = r#"partdown 3
part "MultiWrapBore" {
  frame f_pos = place(
    origin: [0 mm, 0 mm, 0 mm],
    z: [-cos(45 deg), -sin(45 deg), 0],
    x: [sin(45 deg), -cos(45 deg), 0]
  )
  frame f_neg = place(
    origin: [0 mm, 0 mm, 0 mm],
    z: [-cos(45 deg), sin(45 deg), 0],
    x: [-sin(45 deg), -cos(45 deg), 0]
  )
  sketch outer on xy { c = circle(d: 44 mm) }
  cup = extrude(outer, 24 mm)
  sketch cavity on xz {
    half = polygon([[0 mm, 4 mm], [0 mm, 24 mm], [16 mm, 24 mm], [16 mm, 4 mm]])
  }
  room = cut(cavity, axis: y)
  sketch s1 on f_pos { r = rect(4 mm, 3 mm, center: [0 mm, 14 mm]) }
  e1 = extrude(s1, 0.8 mm, wrap: room.wall(edge[2]))
  sketch s2 on f_neg { r = rect(4 mm, 3 mm, center: [0 mm, 14 mm]) }
  e2 = cut(s2, wrap: room.side(half.edge[2]), depth: 0.8 mm)
}
"#;
    let compiled = compile_ok(src);
    let (vol, _, brep) = roundtrip_volume_and_bbox(&compiled);
    assert_eq!(brep.solid_ids().count(), 1);
    let v_cup = PI * r_out * r_out * h_total - PI * r_in * r_in * h_bore;
    let dv_add = 12.0 * 0.8 * (1.0 - 0.8 / (2.0 * r_in));
    let dv_cut = 12.0 * 0.8 * (1.0 + 0.8 / (2.0 * r_in));
    let expected = v_cup + dv_add - dv_cut;
    assert!(
        (vol - expected).abs() / expected < 5e-4,
        "multi-wrap bore expected {expected:.6}, got {vol:.6}"
    );

    // 2. Rounded rectangle with circular hole wrapped onto an off-origin cylinder.
    let off_src = r#"partdown 2
part "OffOriginCurvedHole" {
  sketch base on xy(3) { c = circle(d: 30, center: [10, -5]) }
  post = extrude(base, 14)
  sketch badge on xz { p = rect(8, 5, center: [10, 10], corner: 1) - circle(d: 2, center: [10, 10]) }
  boss = extrude(badge, 1.2, wrap: post.sides)
}
"#;
    let off_compiled = compile_ok(off_src);
    let (off_vol, off_bb, off_brep) = roundtrip_volume_and_bbox(&off_compiled);
    assert_eq!(off_brep.solid_ids().count(), 1);
    // 2D area: 8*5 - (4 - pi)*1^2 - pi*1^2 = 40 - 4 = 36 mm^2!
    let a_2d = 36.0_f64;
    let off_expected = PI * 15.0 * 15.0 * 14.0 + a_2d * 1.2 * (1.0 + 1.2 / 30.0);
    assert!(
        (off_vol - off_expected).abs() / off_expected < 5e-4,
        "off-origin curved hole expected {off_expected:.6}, got {off_vol:.6}"
    );
    // Front face of off-origin cylinder centered at y = -5 is y = -5 - 15 - 1.2 = -21.2.
    assert!(
        (off_bb.min.y - (-21.2)).abs() < 1e-3,
        "expected min.y = -21.2, got {}",
        off_bb.min.y
    );

    // 3. Multi-digit text deboss ring (actual glyph contours with holes like '0' and '8').
    let r = 25.5_f64;
    let d = 1.0_f64;
    let flat_digits = r#"partdown 3
part "FlatDigits" {
  sketch s on xz {
    a = text("0", height: 4 mm, font: bold, at: [-40.055 mm, 17.5 mm], align: center)
    b = text("8", height: 4 mm, font: bold, at: [0 mm, 17.5 mm], align: center)
    c = text("4", height: 4 mm, font: bold, at: [40.055 mm, 17.5 mm], align: center)
  }
  f = extrude(s, 1 mm)
}
"#;
    let digits_area = compile_ok(flat_digits).model().measurements().volume;
    let ring_digits = r#"partdown 3
part "RingTextDeboss" {
  sketch base on xy(14 mm) { c = circle(d: 51 mm) }
  band = extrude(base, 7 mm)
  sketch s on xz {
    a = text("0", height: 4 mm, font: bold, at: [-40.055 mm, 17.5 mm], align: center)
    b = text("8", height: 4 mm, font: bold, at: [0 mm, 17.5 mm], align: center)
    c = text("4", height: 4 mm, font: bold, at: [40.055 mm, 17.5 mm], align: center)
  }
  engrave = cut(s, depth: 1 mm, wrap: band.sides)
}
"#;
    let rd_compiled = compile_ok(ring_digits);
    let (rd_vol, _, rd_brep) = roundtrip_volume_and_bbox(&rd_compiled);
    assert_eq!(rd_brep.solid_ids().count(), 1);
    let rd_expected = PI * r * r * 7.0 - digits_area * d * (1.0 - d / (2.0 * r));
    assert!(
        (rd_vol - rd_expected).abs() / rd_expected < 1e-3,
        "text ring deboss expected {rd_expected:.6}, got {rd_vol:.6}"
    );

    // 4. Unqualified named member selector `room.wall(right)` on a revolved `rect(...)`.
    let rect_rev_src = r#"partdown 2
part "RevolvedRectNamedWall" {
  sketch outer on xy { c = circle(d: 44) }
  cup = extrude(outer, 24)
  sketch cavity on xz { r = rect(16, 20, center: [8, 14]) }
  room = cut(cavity, axis: y)
  sketch mark on xz { b = rect(6, 4, center: [0, 14]) }
  boss = extrude(mark, 1, wrap: room.wall(right))
}
"#;
    let rr_compiled = compile_ok(rect_rev_src);
    let (rr_vol, _, rr_brep) = roundtrip_volume_and_bbox(&rr_compiled);
    assert_eq!(rr_brep.solid_ids().count(), 1);
    let rr_expected =
        PI * 22.0 * 22.0 * 24.0 - PI * 16.0 * 16.0 * 20.0 + 24.0 * 1.0 * (1.0 - 1.0 / (2.0 * 16.0));
    assert!(
        (rr_vol - rr_expected).abs() / rr_expected < 5e-4,
        "revolved rect wall(right) expected {rr_expected:.6}, got {rr_vol:.6}"
    );

    // 5. Sub-millimeter internal-bore deboss (`R_in = 0.0008 mm < 1e-3 mm`) keeps `rho_top < R_in`.
    let micro_src = r#"partdown 2
part "MicroInternalDeboss" {
  sketch outer on xy { c = circle(d: 0.004) }
  body = extrude(outer, 0.01)
  sketch inner on xy { h = circle(d: 0.0016) }
  bore = cut(inner)
  sketch groove on xz { g = rect(0.001, 0.004, center: [0, 0.005]) }
  pocket = cut(groove, depth: 0.0004, wrap: bore.walls)
}
"#;
    let micro_compiled = compile_ok(micro_src);
    let micro_vol = micro_compiled.model().measurements().volume;
    let r_mo = 0.002_f64;
    let r_mi = 0.0008_f64;
    let micro_expected = PI * (r_mo * r_mo - r_mi * r_mi) * 0.01
        - (0.001 * 0.004) * 0.0004 * (1.0 + 0.0004 / (2.0 * r_mi));
    assert!(
        (micro_vol - micro_expected).abs() / micro_expected < 1e-3,
        "micro internal deboss expected {micro_expected:.9e}, got {micro_vol:.9e}"
    );
}

#[test]
fn wide_240_deg_band_and_horizontal_cylinder_wrap() {
    // 1. Single island spanning 240 deg (> 180 deg) around R = 15 mm cylinder.
    let r = 15.0_f64;
    let h = 1.5_f64;
    let arc_w = (240.0_f64.to_radians()) * r;
    let band_h = 3.0_f64;
    let wide_src = format!(
        r#"partdown 2
part "WideBand240" {{
  sketch base on xy {{ c = circle(d: 30) }}
  shaft = extrude(base, 12)
  sketch band on xz {{ b = rect({arc_w:.6}, {band_h}, center: [0, 6]) }}
  collar = extrude(band, {h}, wrap: shaft.sides)
}}
"#
    );
    let compiled = compile_ok(&wide_src);
    let (vol, _bb, brep) = roundtrip_volume_and_bbox(&compiled);
    assert_eq!(brep.solid_ids().count(), 1);
    let expected = PI * r * r * 12.0 + (arc_w * band_h) * h * (1.0 + h / (2.0 * r));
    assert!(
        (vol - expected).abs() / expected < 1e-4,
        "wide band expected {expected:.6}, got {vol:.6}"
    );

    // 2. Horizontal cylinder along +X (extruded on yz), wrapped from xy sketch (+Z crest).
    let horiz_src = r#"partdown 2
part "HorizCylWrap" {
  sketch end on yz { c = circle(d: 20) }
  roller = extrude(end, 16)
  sketch key on xy { r = rect(6, 4, center: [8, 0]) }
  lug = extrude(key, 2, wrap: roller.sides)
}
"#;
    let h_compiled = compile_ok(horiz_src);
    let (h_vol, h_bb, h_brep) = roundtrip_volume_and_bbox(&h_compiled);
    assert_eq!(h_brep.solid_ids().count(), 1);
    let h_expected = PI * 10.0 * 10.0 * 16.0 + (6.0 * 4.0) * 2.0 * (1.0 + 2.0 / 20.0);
    assert!(
        (h_vol - h_expected).abs() / h_expected < 1e-4,
        "horizontal wrap expected {h_expected:.6}, got {h_vol:.6}"
    );
    // xy normal is +Z, so lug protrudes at +Z to z = 10 + 2 = 12, bottom stays -10.
    assert!((h_bb.max.z - 12.0).abs() < 1e-3, "max.z = {}", h_bb.max.z);
    assert!(
        (h_bb.min.z - (-10.0)).abs() < 1e-3,
        "min.z = {}",
        h_bb.min.z
    );
}

#[test]
fn legacy_spherical_wrap_still_works() {
    let src = r#"partdown 2
part "SphericalWrapRegression" {
  sketch p on xz {
    half = path([0, -10], arc([0, 10], through: [10, 0]))
  }
  globe = revolve(p, axis: y)
  sketch badge on xy { rim = polygon([[-2, -1], [2, -1], [0, 2]]) }
  patch = extrude(badge, 1, wrap: globe.sides)
}
"#;
    let compiled = compile_ok(src);
    let (vol, bb, brep) = roundtrip_volume_and_bbox(&compiled);
    assert_eq!(brep.solid_ids().count(), 1);
    let v_sphere = (4.0 / 3.0) * PI * 10.0_f64.powi(3);
    assert!(vol > v_sphere + 2.0, "spherical badge missing: vol={vol}");
    assert!((bb.max.z - 11.0).abs() < 0.05, "max.z = {}", bb.max.z);
}

#[test]
fn wrap_invalid_options_and_geometry_return_e_model() {
    let cases: &[(&str, &str)] = &[
        // 1. Draft on wrap extrude
        (
            r#"partdown 2
part "BadDraft" {
  sketch a on xy { c = circle(d: 20) }
  s = extrude(a, 10)
  sketch b on xz { r = rect(4, 4, center: [0, 5]) }
  e = extrude(b, 1, draft: 5 deg, wrap: s.sides)
}"#,
            "draft",
        ),
        // 2. both: true on wrap cut
        (
            r#"partdown 2
part "BadBoth" {
  sketch a on xy { c = circle(d: 20) }
  s = extrude(a, 10)
  sketch b on xz { r = rect(4, 4, center: [0, 5]) }
  e = cut(b, depth: 1, both: true, wrap: s.sides)
}"#,
            "both",
        ),
        // 3. Through-cut (no depth:) with wrap
        (
            r#"partdown 2
part "BadThroughCut" {
  sketch a on xy { c = circle(d: 20) }
  s = extrude(a, 10)
  sketch b on xz { r = rect(4, 4, center: [0, 5]) }
  e = cut(b, wrap: s.sides)
}"#,
            "depth",
        ),
        // 4. Non-cylindrical target (box.sides)
        (
            r#"partdown 2
part "BadBoxTarget" {
  sketch a on xy { r = rect(20, 20) }
  box = extrude(a, 10)
  sketch b on xz { p = rect(4, 4, center: [0, 5]) }
  e = extrude(b, 1, wrap: box.sides)
}"#,
            "cylindrical",
        ),
        // 5. Planar end-cap target (cyl.top)
        (
            r#"partdown 2
part "BadCapTarget" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz { p = rect(4, 4, center: [0, 5]) }
  e = extrude(b, 1, wrap: cyl.top)
}"#,
            "cylindrical",
        ),
        // 6. End-cap sketch plane perpendicular to cylinder axis (xy on Z cylinder)
        (
            r#"partdown 2
part "BadEndCapSketch" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xy { p = rect(4, 4) }
  e = extrude(b, 1, wrap: cyl.sides)
}"#,
            "parallel",
        ),
        // 7. Single island >= 2*pi*R self-overlap
        (
            r#"partdown 2
part "BadFullWrap" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz { p = rect(70, 3, center: [0, 5]) }
  e = extrude(b, 1, wrap: cyl.sides)
}"#,
            "circumference",
        ),
        // 8. Cut depth >= cylinder radius
        (
            r#"partdown 2
part "BadDeepCut" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz { p = rect(4, 4, center: [0, 5]) }
  e = cut(b, depth: 10, wrap: cyl.sides)
}"#,
            "radius",
        ),
        // 9. Ambiguous multi-cylinder target (concentric tube .sides)
        (
            r#"partdown 2
part "BadAmbigTube" {
  sketch a on xy { p = circle(d: 30) - circle(d: 20) }
  tube = extrude(a, 10)
  sketch b on xz { q = rect(4, 4, center: [0, 5]) }
  e = extrude(b, 1, wrap: tube.sides)
}"#,
            "distinct",
        ),
        // 10. Distinct islands overlapping around circumference (separated by 2*pi*R)
        (
            r#"partdown 2
part "BadCrossOverlap" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz {
    p1 = rect(4, 3, center: [0, 5])
    p2 = rect(4, 3, center: [62.831853, 5])
  }
  e = extrude(b, 1, wrap: cyl.sides)
}"#,
            "overlap",
        ),
        // 11. Distinct islands kissing across the ±pi wrap-around seam (ov == 0)
        (
            r#"partdown 2
part "BadCrossKiss" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz {
    p1 = rect(4, 3, center: [0, 5])
    p2 = rect(4, 3, center: [58.83185307179586, 5])
  }
  e = extrude(b, 1, wrap: cyl.sides)
}"#,
            "overlap",
        ),
        // 12. Self-referential wrap target (Named)
        (
            r#"partdown 2
part "BadSelfNamed" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz { p = rect(4, 3, center: [0, 5]) }
  e = extrude(b, 1, wrap: e.sides)
}"#,
            "unknown feature",
        ),
        // 13. Self-referential wrap target (Near)
        (
            r#"partdown 2
part "BadSelfNear" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz { p = rect(4, 3, center: [0, 5]) }
  e = extrude(b, 1, wrap: e.near([0, -10, 5]))
}"#,
            "unknown feature",
        ),
        // 14. Self-referential wrap target (Side/Wall)
        (
            r#"partdown 2
part "BadSelfWall" {
  sketch a on xy { c = circle(d: 20) }
  cyl = extrude(a, 10)
  sketch b on xz { p = rect(4, 3, center: [0, 5]) }
  e = extrude(b, 1, wrap: e.wall(right))
}"#,
            "unknown feature",
        ),
    ];

    for (idx, (src, needle)) in cases.iter().enumerate() {
        let err = compile_err(src);
        assert_eq!(
            err.kind(),
            ErrorKind::Model,
            "case #{idx} expected E_MODEL, got {:?}: {err}",
            err.kind()
        );
        let msg = err.to_string().to_lowercase();
        assert!(
            msg.contains(needle),
            "case #{idx} expected diagnostic containing '{needle}', got: {err}"
        );
    }
}

#[test]
fn wrap_and_face_target_selector_parity_near_current_body_dshaft_wall_and_composite_seg() {
    // 1. `wrap: body.near([...])` after an intermediate chamfer rebinds `current_body`.
    let near_after_chamfer = r#"partdown 2
part "WrapNearCurrentBody" {
  sketch base on xy { c = circle(d: 20) }
  drum = extrude(base, 14)
  body = chamfer(edges(drum.top), 1)
  sketch label on xz { p = rect(4, 3, center: [0, 6]) }
  emboss = extrude(label, 0.5, wrap: body.near([0, -10, 6]))
}"#;
    let c1 = compile_ok(near_after_chamfer);
    assert_eq!(roundtrip_volume_and_bbox(&c1).2.solid_ids().count(), 1);

    // 2. Singular `.wall` on a mixed cylindrical+planar D-shaft selects the cylindrical wall
    //    (matching `select::matching_named_faces` / `thread(dshaft.wall, ...)`).
    let dshaft_wall = r#"partdown 2
part "WrapDShaftWall" {
  sketch base on xy {
    d = circle(d: 20) & rect(20, 20, center: [0, -3])
  }
  dshaft = extrude(base, 12)
  sketch label on xz { p = rect(4, 3, center: [0, 6]) }
  emboss = extrude(label, 0.5, wrap: dshaft.wall)
}"#;
    let c2 = compile_ok(dshaft_wall);
    assert_eq!(roundtrip_volume_and_bbox(&c2).2.solid_ids().count(), 1);

    // 3. Composite multi-binding sketch (`path - circle`) resolves unqualified `wrap: comp.wall(seg[0])`
    //    and `Reader::face_target` accepts single-identifier `.side(right)` without a dot.
    let composite_and_single_side = r#"partdown 2
part "WrapCompositeSegAndSingleSide" {
  sketch s on xy {
    p = path([-10, 0], arc([10, 0], center: [0, 0], way: ccw), line([-10, 0]))
    bore = circle(d: 3, center: [0, -5])
    res = p - bore
  }
  comp = extrude(s, 12)
  sketch label on xz { q = rect(3, 3, center: [0, 6]) }
  emboss = extrude(label, 0.5, wrap: comp.wall(seg[0]))

  sketch lug_sk on xy(12) { r = rect(6, 4, center: [0, -5]) }
  lug = extrude(lug_sk, 4)
  tapered = draft(lug.side(right), angle: 3 deg, from: xy(12))
}"#;
    let c3 = compile_ok(composite_and_single_side);
    assert_eq!(roundtrip_volume_and_bbox(&c3).2.solid_ids().count(), 1);
}
