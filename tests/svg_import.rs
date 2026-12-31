use partup::{CompileOptions, compile_at, compile_at_with_options, evaluate, export_step, parse};
use springrep::{check, geom::Surface, math::Vec3, measure, step, tol::LINEAR};
use std::f64::consts::PI;

fn temp_dir(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "partup_svg_test_{tag}_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn compile_with_svg(
    tag: &str,
    svg_name: &str,
    svg: &str,
    part_src: &str,
) -> partup::Result<partup::Compiled> {
    let dir = temp_dir(tag);
    std::fs::write(dir.join(svg_name), svg).unwrap();
    let part_path = dir.join("main.part");
    std::fs::write(&part_path, part_src).unwrap();
    let ast = parse(part_src)?;
    let res = compile_at(&ast, &Default::default(), &part_path);
    let _ = std::fs::remove_dir_all(&dir);
    res
}

fn verify_step(
    compiled: &partup::Compiled,
    expected_volume: f64,
    tol: f64,
) -> springrep::topo::Brep {
    let m = compiled.model();
    let data = export_step(m).unwrap();
    let brep = step::read_part(data.as_bytes(), "svg").unwrap();
    assert!(check::check(&brep).is_empty(), "invalid brep");
    assert_eq!(brep.solid_ids().count(), 1);
    for v in [m.measurements().volume, measure::volume(&brep)] {
        assert!(
            (v - expected_volume).abs() <= tol,
            "volume {v} vs expected {expected_volume} (tol {tol})"
        );
    }
    brep
}

#[test]
fn svg_square_control_matches_exact_volume_and_centering() {
    // Issue #53 control: 10x10 SVG square scaled to width 10 at [0, 0], extruded 2 mm -> 200 mm³.
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><rect width="10" height="10"/></svg>"#;
    let part = r#"partdown 2
part "Test" {
  sketch plan on xy { shape = import("test.svg", width: 10, at: [0, 0]) }
  body = extrude(plan, 2)
}"#;
    let compiled = compile_with_svg("square", "test.svg", svg, part).unwrap();
    let brep = verify_step(&compiled, 200.0, 1e-6);
    let bb = measure::bbox(&brep);
    assert!((bb.min.x - (-5.0)).abs() < 1e-6 && (bb.max.x - 5.0).abs() < 1e-6);
    assert!((bb.min.y - (-5.0)).abs() < 1e-6 && (bb.max.y - 5.0).abs() < 1e-6);
    assert!((bb.min.z - 0.0).abs() < 1e-6 && (bb.max.z - 2.0).abs() < 1e-6);

    // Partdown 3 units, `height:` scaling, `at:` placement, and `turn: 90 deg`.
    let svg_rect = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 20 10"><rect x="0" y="0" width="20" height="10"/></svg>"#;
    let part_v3 = r#"partdown 3
part "TurnedRect" {
  sketch plan on xy { shape = import("r.svg", height: 10 mm, at: [3 mm, -4 mm], turn: 90 deg) }
  body = extrude(plan, 2 mm)
}"#;
    let compiled_v3 = compile_with_svg("v3_rect", "r.svg", svg_rect, part_v3).unwrap();
    let brep_v3 = verify_step(&compiled_v3, 400.0, 1e-6);
    let bb3 = measure::bbox(&brep_v3);
    // 20x10 rotated 90 deg -> 10 wide in X, 20 tall in Y, centred at (3, -4).
    assert!((bb3.min.x - (-2.0)).abs() < 1e-6 && (bb3.max.x - 8.0).abs() < 1e-6);
    assert!((bb3.min.y - (-14.0)).abs() < 1e-6 && (bb3.max.y - 6.0).abs() < 1e-6);
}

#[test]
fn svg_y_flip_circle_rounded_rect_and_transforms() {
    // Asymmetric L-shape in SVG (top bar at y=0..2 in SVG Y-down -> top +Y in sketch Y-up).
    let svg_l = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">
      <defs><rect width="100" height="100"/></defs>
      <rect width="10" height="10" fill="none"/>
      <g transform="translate(0, 0)">
        <polygon points="0,0 10,0 10,2 2,2 2,10 0,10"/>
      </g>
    </svg>"#;
    let part_l = r#"partdown 2
part "FlipL" {
  sketch plan on xy { shape = import("l.svg", width: 10, at: [0, 0]) }
  body = extrude(plan, 2)
}"#;
    let compiled_l = compile_with_svg("flip_l", "l.svg", svg_l, part_l).unwrap();
    // Area = 10*2 + 2*8 = 36 -> volume = 72 mm³. Top bar at sketch y in [3, 5] -> centroid y > 0, x < 0.
    let brep_l = verify_step(&compiled_l, 72.0, 1e-5);
    let c = compiled_l.model().measurements().centroid;
    assert!(
        c[0] < 0. && c[1] > 0.,
        "unexpected L centroid (Y-flip check): {c:?}"
    );
    assert!(measure::face_at(&brep_l, Vec3::new(3., 4., 2.)).unwrap().1 < LINEAR);

    // Exact analytic circle preserved as cylindrical surface in STEP.
    let svg_circle = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 20 20">
      <circle cx="10" cy="10" r="5"/>
    </svg>"#;
    let part_c = r#"partdown 2
part "CircleSvg" {
  sketch plan on xy { shape = import("c.svg", width: 20) }
  body = extrude(plan, 3)
}"#;
    let compiled_c = compile_with_svg("circle", "c.svg", svg_circle, part_c).unwrap();
    let brep_c = verify_step(&compiled_c, PI * 25.0 * 3.0, 1e-6);
    assert!(
        brep_c
            .face_ids()
            .any(|id| matches!(brep_c.face(id).surface, Surface::Cylinder(ref c) if (c.radius - 5.0).abs() < 1e-6))
    );

    // Rounded rect with rx=2 -> area = 10*10 - (4 - pi)*4.
    let svg_rr = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">
      <rect x="0" y="0" width="10" height="10" rx="2"/>
    </svg>"#;
    let part_rr = r#"partdown 2
part "RoundedRect" {
  sketch plan on xy { shape = import("rr.svg", width: 10) }
  body = extrude(plan, 2)
}"#;
    let compiled_rr = compile_with_svg("rr", "rr.svg", svg_rr, part_rr).unwrap();
    let expected_rr = (100.0 - (4.0 - PI) * 4.0) * 2.0;
    verify_step(&compiled_rr, expected_rr, 1e-5);
}

#[test]
fn svg_compound_path_holes_arcs_beziers_and_face_engrave() {
    // Compound path with `evenodd` hole: outer 10x10 minus inner 6x6 -> area 64, vol 128.
    let svg_hole = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">
      <path fill-rule="evenodd" d="M0 0H10V10H0Z M2 2H8V8H2Z"/>
    </svg>"#;
    let part_hole = r#"partdown 2
part "FrameSvg" {
  sketch plan on xy { shape = import("frame.svg", width: 10, at: [0, 0]) }
  body = extrude(plan, 2)
}"#;
    let compiled_hole = compile_with_svg("hole", "frame.svg", svg_hole, part_hole).unwrap();
    verify_step(&compiled_hole, 128.0, 1e-5);

    // `nonzero` winding rule with opposite inner loop orientation -> same 64 mm² area.
    let svg_nz = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">
      <path d="M0 0 L10 0 L10 10 L0 10 Z M2 2 L2 8 L8 8 L8 2 Z"/>
    </svg>"#;
    let compiled_nz = compile_with_svg("nz", "frame.svg", svg_nz, part_hole).unwrap();
    verify_step(&compiled_nz, 128.0, 1e-5);

    // Compact SVG arc flags (`01` with no whitespace) + quadratic & cubic Beziers + engraving on base.top.
    let svg_curves = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 20 20">
      <path d="M5,2 L15,2 A3,3 0 0118,5 L18,15 C18,17 17,18 15,18 Q10,19 5,18 C3,18 2,17 2,15 L2,5 A3,3 0 015,2 Z"/>
    </svg>"#;
    let part_engrave = r#"partdown 2
part "EngraveSvg" {
  sketch base_s on xy { p = rect(30, 30) }
  base = extrude(base_s, 4)
  sketch art on base.top { mark = import("curves.svg", width: 16, at: [1, -2]) }
  engrave = cut(art, depth: 0.5)
}"#;
    let compiled_e = compile_with_svg("curves", "curves.svg", svg_curves, part_engrave).unwrap();
    let v = compiled_e.model().measurements().volume;
    assert!(v < 3600.0 && v > 3450.0, "unexpected engraved volume: {v}");
    let data = export_step(compiled_e.model()).unwrap();
    let brep = step::read_part(data.as_bytes(), "engrave").unwrap();
    assert!(check::check(&brep).is_empty());

    // SVG ellipse + nested group transform (translate + rotate) inside a formula.
    let svg_ellipse = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 20 20">
      <g transform="translate(10 10) rotate(30)">
        <ellipse cx="0" cy="0" rx="8" ry="4"/>
      </g>
    </svg>"#;
    let part_formula = r#"partdown 2
part "FormulaSvg" {
  let badge = formula(w, is: import("ell.svg", width: w, at: [0, 0]))
  sketch plan on xy { p = badge(20) }
  body = extrude(plan, 2)
}"#;
    let compiled_f = compile_with_svg("ellipse", "ell.svg", svg_ellipse, part_formula).unwrap();
    verify_step(&compiled_f, PI * 8.0 * 4.0 * 2.0, 0.25);
}

#[test]
fn svg_import_enforces_security_limits_and_diagnostics() {
    // 1. In-memory evaluation without a source path must fail clearly.
    let part_mem = r#"partdown 2 part "Mem" { sketch s on xy { p = import("a.svg", width: 10) } b = extrude(s, 2) }"#;
    let err = evaluate(&parse(part_mem).unwrap(), &Default::default())
        .unwrap_err()
        .to_string();
    assert!(err.contains("source file path"), "unexpected: {err}");

    // 2. Path traversal and non-svg extensions rejected.
    for bad_path in ["../escape.svg", "/etc/passwd.svg", "sub/a.svg", "notes.txt"] {
        let src = format!(
            r#"partdown 2 part "Bad" {{ sketch s on xy {{ p = import("{bad_path}", width: 10) }} b = extrude(s, 2) }}"#
        );
        let err = compile_with_svg("bad_path", "a.svg", "<svg/>", &src)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("expected sibling .svg file"),
            "unexpected: {err}"
        );
    }

    // 3. Honors `--max-import-bytes`.
    let dir = temp_dir("limit");
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><rect width="10" height="10"/></svg>"#;
    std::fs::write(dir.join("big.svg"), svg).unwrap();
    let part_src = r#"partdown 2 part "Lim" { sketch s on xy { p = import("big.svg", width: 10) } b = extrude(s, 2) }"#;
    let part_path = dir.join("main.part");
    std::fs::write(&part_path, part_src).unwrap();
    let err = compile_at_with_options(
        &parse(part_src).unwrap(),
        &Default::default(),
        &part_path,
        CompileOptions {
            max_import_bytes: Some(16),
            ..Default::default()
        },
    )
    .unwrap_err()
    .to_string();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        err.contains("exceeds limit of 16 bytes"),
        "unexpected: {err}"
    );

    // 4. XXE entity declarations rejected.
    let xxe = r#"<!DOCTYPE svg [<!ENTITY x "boom">]><svg viewBox="0 0 10 10"><rect width="10" height="10"/></svg>"#;
    let err = compile_with_svg("xxe", "a.svg", xxe, part_mem)
        .unwrap_err()
        .to_string();
    assert!(err.contains("entity"), "unexpected: {err}");

    // 5. Unsupported drawable elements (`<text>`, `<use>`, `<image>`) rejected explicitly.
    for (tag, body) in [
        ("text", r#"<text x="1" y="5">Hi</text>"#),
        ("use", r##"<use href="#x"/>"##),
        ("image", r#"<image width="5" height="5"/>"#),
    ] {
        let xml =
            format!(r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">{body}</svg>"#);
        let err = compile_with_svg(tag, "a.svg", &xml, part_mem)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains(&format!("unsupported SVG element <{tag}>")),
            "unexpected for {tag}: {err}"
        );
    }

    // 6. Empty SVG or open polyline rejected explicitly.
    let empty_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><rect width="10" height="10" fill="none"/></svg>"#;
    assert!(
        compile_with_svg("empty", "a.svg", empty_svg, part_mem)
            .unwrap_err()
            .to_string()
            .contains("no closed profiles")
    );
    let open_poly = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><polyline points="0,0 5,0 5,5"/></svg>"#;
    assert!(
        compile_with_svg("open", "a.svg", open_poly, part_mem)
            .unwrap_err()
            .to_string()
            .contains("not closed")
    );
    let open_two_pt = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><polyline points="0,0 10,0"/></svg>"#;
    assert!(
        compile_with_svg("open2", "a.svg", open_two_pt, part_mem)
            .unwrap_err()
            .to_string()
            .contains("not closed")
    );

    // 7. Mixed-case XXE, unclosed tags, stray closing tag, nested <svg>, trailing transform junk.
    let mixed_xxe = r#"<!DOCTYPE svg [<!Entity x "boom">]><svg viewBox="0 0 10 10"><rect width="10" height="10"/></svg>"#;
    assert!(compile_with_svg("mxxe", "a.svg", mixed_xxe, part_mem).is_err());
    let unclosed = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><g><rect width="10" height="10"/></svg>"#;
    assert!(compile_with_svg("unclosed", "a.svg", unclosed, part_mem).is_err());
    let stray_close = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><rect width="10" height="10"/></svg></bogus>"#;
    assert!(compile_with_svg("stray", "a.svg", stray_close, part_mem).is_err());
    let nested_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><svg x="2" y="2" width="6" height="6"><rect width="6" height="6"/></svg></svg>"#;
    assert!(
        compile_with_svg("nested", "a.svg", nested_svg, part_mem)
            .unwrap_err()
            .to_string()
            .contains("nested <svg>")
    );
    let bad_xf = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><g transform="translate(10px, 20px)"><rect width="10" height="10"/></g></svg>"#;
    assert!(compile_with_svg("bad_xf", "a.svg", bad_xf, part_mem).is_err());
}

#[test]
fn svg_review_regressions_bezier_hairpin_xor_cascade_units_and_sculpt_group() {
    // B5: Hairpin/overshoot quadratic Bezier must NOT be lopped off by infinite-line flatness test.
    // Control point (100, 0.004) pulls the midpoint to x = 50.25, far beyond x = 1.
    let hairpin_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 20">
      <path d="M 0,10 Q 100,10.004 1,10 L 1,0 L 0,0 Z"/>
    </svg>"#;
    let hairpin_part = r#"partdown 2
part "Hairpin" {
  sketch s on xy { p = import("h.svg", width: 100, at: [0, 0]) }
  b = extrude(s, 2)
}"#;
    let c_hp = compile_with_svg("hairpin", "h.svg", hairpin_svg, hairpin_part).unwrap();
    let bb_max_x = c_hp.model().measurements().bbox_max[0];
    // Must reach near x = 0 (svg x=50 -> sketch x=0), NOT stop at svg x=1 (sketch x=-49).
    assert!(
        bb_max_x > -5.0,
        "hairpin Bezier was lopped off: bbox_max_x={bb_max_x}"
    );

    // M4: Partially overlapping evenodd subpaths produce exact XOR (two 5x10 squares = 100 mm² -> 200 mm³).
    let xor_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 15 10">
      <path style="FILL-RULE: EVENODD; fill: none; fill: #000" fill="none" d="M0 0 H10 V10 H0 Z M5 0 H15 V10 H5 Z"/>
    </svg>"#;
    let xor_part = r#"partdown 2
part "Xor" {
  sketch s on xy { p = import("x.svg", width: 15, at: [0, 0]) }
  b = extrude(s, 2)
}"#;
    let c_xor = compile_with_svg("xor", "x.svg", xor_svg, xor_part).unwrap();
    assert!((c_xor.model().measurements().volume - 200.0).abs() < 1e-4);

    // M1 + M2: inline style overrides presentation attr; foreign `inkscape:width` does not shadow `width`.
    let cascade_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" viewBox="0 0 10 10">
      <rect width="10" height="10" fill="black" style="fill: none"/>
      <rect inkscape:width="999" width="6" height="6" fill="none" style="fill: black"/>
    </svg>"#;
    let cascade_part = r#"partdown 2
part "Cascade" {
  sketch s on xy { p = import("cas.svg", width: 10, at: [0, 0]) }
  b = extrude(s, 2)
}"#;
    let c_cas = compile_with_svg("cascade", "cas.svg", cascade_svg, cascade_part).unwrap();
    verify_step(&c_cas, 72.0, 1e-5);

    // L1 + L2: Exact bbox for circle without viewBox + physical mm dimensions when Partdown width omitted.
    let no_vb_circle =
        r#"<svg xmlns="http://www.w3.org/2000/svg"><circle cx="5" cy="5" r="10"/></svg>"#;
    let no_vb_part = r#"partdown 2
part "NoVb" {
  sketch s on xy { p = import("c.svg", width: 20, at: [0, 0]) }
  b = extrude(s, 2)
}"#;
    let c_novb = compile_with_svg("novb", "c.svg", no_vb_circle, no_vb_part).unwrap();
    verify_step(&c_novb, PI * 100.0 * 2.0, 1e-5);

    let phys_mm = r#"<svg xmlns="http://www.w3.org/2000/svg" width="20mm" height="10mm" viewBox="0 0 200 100"><rect width="200" height="100"/></svg>"#;
    let phys_part = r#"partdown 2
part "PhysMm" {
  sketch s on xy { p = import("p.svg") }
  b = extrude(s, 2)
}"#;
    let c_phys = compile_with_svg("phys", "p.svg", phys_mm, phys_part).unwrap();
    verify_step(&c_phys, 400.0, 1e-5);

    // B4: Micro-segments and arc-ending loop stitch cleanly into a valid solid.
    let arc_end_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">
      <path d="M0,5 L0,5.00000001 L0,5.00000002 L10,5 A5,5 0 0 1 0,5 Z"/>
    </svg>"#;
    let arc_end_part = r#"partdown 2
part "ArcEnd" {
  sketch s on xy { p = import("ae.svg", width: 10, at: [0, 0]) }
  b = extrude(s, 2)
}"#;
    let c_ae = compile_with_svg("arcend", "ae.svg", arc_end_svg, arc_end_part).unwrap();
    verify_step(&c_ae, 0.5 * PI * 25.0 * 2.0, 1e-4);

    // B3: SVG import inside a `SculptGroup` formula triggers `Loader` in `compile_component_inner`.
    let sq_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><rect width="10" height="10"/></svg>"#;
    let sculpt_grp_part = r#"partdown 2
part "SculptSvg" {
  let emblem = formula(h, is: group([slab(import("sq.svg", width: 10), h, on: xy, round: 0)]))
  body = sculpt([emblem(4)], detail: 0.4)
}"#;
    let c_sg = compile_with_svg("sculpt_svg", "sq.svg", sq_svg, sculpt_grp_part).unwrap();
    assert!((c_sg.model().measurements().volume - 400.0).abs() < 20.0);
}
