mod common;

use partup::{AuditOptions, AuditSeverity, Compiled, compile, compile_at, parse};
use springrep::geom::Surface;
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn build_v3(body: &str) -> partup::Result<Compiled> {
    let src = format!("partdown 3\npart \"SheetAndShellTest\" {{\n{body}\n}}\n");
    let ast = parse(&src)?;
    compile(&ast, &BTreeMap::new())
}

fn verify_roundtrip(compiled: &Compiled, expected_vol: f64, tol: f64) -> springrep::topo::Brep {
    let m = compiled.model().measurements();
    assert!(
        (m.volume - expected_vol).abs() <= tol,
        "volume {} vs expected {expected_vol} (diff {})",
        m.volume,
        (m.volume - expected_vol).abs()
    );
    let audit = compiled.audit(&AuditOptions::default());
    assert!(
        audit.passed && audit.solid_valid,
        "audit failed: {:?}",
        audit.warnings
    );
    assert!(
        !audit
            .warnings
            .iter()
            .any(|w| w.severity == AuditSeverity::Error),
        "audit emitted errors: {:?}",
        audit.warnings
    );
    let step_text = compiled.export_step().unwrap();
    let read = step::read(step_text.as_bytes(), "roundtrip").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(check::check(&read.brep).is_empty());
    let sv = measure::volume(&read.brep);
    assert!(
        (sv - expected_vol).abs() <= tol,
        "STEP volume {sv} vs expected {expected_vol}"
    );
    read.brep
}

#[test]
fn v3_rounded_stroked_sheet_bracket_preserves_routes_and_analytic_cylinders() {
    let compiled = build_v3(
        r##"
  material "5052 aluminum"
  color "#9aa0a6"
  made by stamp then coat
  or made by laser then bend then weld, material "1018 steel"
  param sheet = 4 mm in 2..6 mm "Sheet thickness"
  param width = 30 mm in 20..50 mm "Bracket width"
  sketch profile_s on yz(10 mm) {
    o = round(stroke([[0 mm, 0 mm], [20 mm, 0 mm], [20 mm, 18 mm], [45 mm, 18 mm]], width: sheet), 1.8 mm)
  }
  profile = extrude(profile_s, width)
  sketch seat_s on xy(25 mm) { o = circle(d: 14 mm, center: [25 mm, 33 mm]) }
  seat = cut(seat_s, depth: 12 mm)
  sketch bolt_s on xy(6 mm) { o = circle(d: 6 mm, center: [25 mm, 10 mm]) }
  bolt = cut(bolt_s, depth: 12 mm)
"##,
    )
    .unwrap();

    // Check manufacturing metadata and alternative routes are retained through compilation.
    let meta = &compiled.model().metadata;
    assert_eq!(
        meta.material.as_ref().map(|m| m.name.as_str()),
        Some("5052 aluminum")
    );
    assert_eq!(meta.routes.len(), 2);
    let r0: Vec<&str> = meta.routes[0]
        .steps
        .iter()
        .map(|s| s.name.as_str())
        .collect();
    let r1: Vec<&str> = meta.routes[1]
        .steps
        .iter()
        .map(|s| s.name.as_str())
        .collect();
    assert_eq!(r0, vec!["stamp", "coat"]);
    assert_eq!(r1, vec!["laser", "bend", "weld"]);
    assert_eq!(
        meta.routes[1].material.as_ref().map(|m| m.name.as_str()),
        Some("1018 steel")
    );

    // Analytic volume:
    // Centerline lengths = 20 + 18 + 25 = 63 mm, width = 4 mm -> sharp miter strip area = 63 * 4 = 252 mm^2.
    // Rounding 6 convex 90-deg corners removes 6*(1 - pi/4)*r^2; 2 concave 90-deg corners add 2*(1 - pi/4)*r^2.
    let r = 1.8_f64;
    let strip_area = 63.0 * 4.0 - 4.0 * (1.0 - PI / 4.0) * r * r;
    let hole1_vol = PI * 7.0_f64.powi(2) * 4.0;
    let hole2_vol = PI * 3.0_f64.powi(2) * 4.0;
    let expected_vol = strip_area * 30.0 - hole1_vol - hole2_vol;

    let brep = verify_roundtrip(&compiled, expected_vol, 1e-4);

    // Exact bounding box proves flat butt end caps at y = 0 and y = 45, extruded x in [10, 40].
    let bb = measure::bbox(&brep);
    assert!((bb.min.x - 10.0).abs() < 1e-6);
    assert!((bb.max.x - 40.0).abs() < 1e-6);
    assert!((bb.min.y - 0.0).abs() < 1e-6);
    assert!((bb.max.y - 45.0).abs() < 1e-6);
    assert!((bb.min.z - (-2.0)).abs() < 1e-6);
    assert!((bb.max.z - 20.0).abs() < 1e-6);

    // Exact analytic surface inventory: 10 planes + 8 r=1.8 mm cylinders + r=3 mm & r=7 mm hole cylinders.
    let mut cyl_radii: Vec<f64> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Cylinder(c) => Some(c.radius),
            _ => None,
        })
        .collect();
    cyl_radii.sort_by(f64::total_cmp);
    assert_eq!(cyl_radii.len(), 10);
    for &cr in &cyl_radii[..8] {
        assert!((cr - 1.8).abs() < 1e-9, "expected 1.8 mm fillet, got {cr}");
    }
    assert!((cyl_radii[8] - 3.0).abs() < 1e-9);
    assert!((cyl_radii[9] - 7.0).abs() < 1e-9);
}

#[test]
fn v3_round_skips_tangent_joins_on_circle_plus_stroke_arm() {
    let compiled = build_v3(
        r#"
  param arm_len = 8 mm in 6..12 mm "Arm length"
  param flange_len = 24 mm in 18..32 mm "Flange length"
  sketch arm_s on yz(0 mm) {
    o = round(circle(d: 20 mm, center: [0 mm, 0 mm]) + stroke([[0 mm, 0 mm], [24 mm, 6 mm], [46 mm, 20 mm]], width: 10 mm), 3 mm)
  }
  arm = extrude(arm_s, arm_len)
  sketch flange_s on xy(20 mm) { o = rect(16 mm, 20 mm, center: [4 mm, 42 mm], corner: 3 mm) }
  flange = extrude(flange_s, flange_len)
"#,
    )
    .unwrap();
    let vol = compiled.model().measurements().volume;
    assert!(vol > 1000.0);
    verify_roundtrip(&compiled, vol, 1e-3);
}

#[test]
fn v3_drafted_rounded_shell_with_inches_and_rim_matches_analytic_geometry() {
    // Original inch-unit drafted tray: 10 x 14 in, corner r = 1 in, height = 1.5 in, draft = 10 deg,
    // wall = 0.1 in, top rim 10.6 x 14.6 in (outer r = 1.3 in) - 9.9 x 13.9 in (inner r = 0.95 in), height = 0.15 in.
    let compiled = build_v3(
        r#"
  sketch mouth on xy(1.5 inch) { o = rect(10 inch, 14 inch, corner: 1 inch) }
  tub = extrude(mouth, 1.5 inch, down: true, draft: 10 deg)
  hollow = shell(open: tub.top, wall: 0.1 inch)
  sketch rim_sk on xy(1.5 inch) {
    o = rect(10.6 inch, 14.6 inch, corner: 1.3 inch) - rect(9.9 inch, 13.9 inch, corner: 0.95 inch)
  }
  rim = extrude(rim_sk, 0.15 inch, down: true)
"#,
    )
    .unwrap();
    let vol = compiled.model().measurements().volume;
    let brep = verify_roundtrip(&compiled, vol, 1e-3);

    // Check exact inch-to-mm bounding box.
    let bb = measure::bbox(&brep);
    let inch = 25.4_f64;
    assert!((bb.max.x - bb.min.x - 10.6 * inch).abs() < 1e-5);
    assert!((bb.max.y - bb.min.y - 14.6 * inch).abs() < 1e-5);
    assert!((bb.max.z - bb.min.z - 1.5 * inch).abs() < 1e-5);

    // Check 8 analytic conical corner surfaces (4 outer + 4 inner) with 10-degree semi-angle
    // and exact normal wall thickness 0.1 inch = 2.54 mm -> radial separation 2.54 / cos(10 deg).
    let cones: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Cone(c) => Some(c.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(cones.len(), 8, "expected 4 outer + 4 inner conical corners");
    let expected_angle = 10.0_f64.to_radians();
    let mut r_at_top: Vec<f64> = cones
        .iter()
        .map(|c| {
            assert!((c.half_angle - expected_angle).abs() < 1e-10);
            let dz = (1.5 * inch - c.frame.origin.z) * c.frame.z.z.signum();
            c.radius + dz * c.half_angle.tan()
        })
        .collect();
    r_at_top.sort_by(f64::total_cmp);
    let inner_r = r_at_top[0];
    let outer_r = r_at_top[7];
    let expected_sep = (0.1 * inch) / expected_angle.cos();
    assert!(
        ((outer_r - inner_r) - expected_sep).abs() < 1e-6,
        "drafted conical wall radial separation {} vs {expected_sep}",
        outer_r - inner_r
    );
}

#[test]
fn v3_skin_side_inside_skin_cut_shared_param_and_explicit_diagnostics() {
    let dir = common::TempDir::new("v3_sheet_shared_param");
    dir.write(
        "shared_sheet.part",
        r#"partdown 3
part "SharedSheet" {
  param sheet_thickness = 2 mm in 1..4 mm "Sheet thickness"
  sketch s on xy { p = rect(10 mm, 10 mm) }
  body = extrude(s, sheet_thickness)
}
"#,
    );
    let main_path = dir.write(
        "panel.part",
        r#"partdown 3
part "PanelWithSkinAndFlange" {
  use base_sheet = part("shared_sheet.part")
  let t = base_sheet.sheet_thickness
  param flange_len = 12 mm in 8..20 mm "Side flange length"
  // Planar grid on z = 0 with x advancing along inner axis and y advancing along outer axis:
  // outer x inner = -Z, so inner x outer = +Z -> Wait: inner = +X, outer = +Y -> inner x outer = +Z.
  // Reversing outer to -Y makes inner x outer = -Z (inward thickness into z in [-t, 0]).
  panel = skin([
    [[0 mm, 40 mm, 0 mm], [60 mm, 40 mm, 0 mm]],
    [[0 mm, 0 mm, 0 mm], [60 mm, 0 mm, 0 mm]]
  ], thick: t, side: inside)
  // Cut a 20 x 16 mm rectangular opening using cut(skin: ..., thick: ..., side: inside).
  window = cut(skin: [
    [[20 mm, 28 mm, 0 mm], [40 mm, 28 mm, 0 mm]],
    [[20 mm, 12 mm, 0 mm], [40 mm, 12 mm, 0 mm]]
  ], thick: t, side: inside)
  // Add parameterized side flanges along x = 0..2 and x = 58..60 extending flange_len along -Z.
  sketch fl_s on xy(0 mm) {
    o = rect(t, 40 mm, center: [1 mm, 20 mm]) + rect(t, 40 mm, center: [59 mm, 20 mm])
  }
  flanges = extrude(fl_s, flange_len, down: true)
}
"#,
    );
    let src = std::fs::read_to_string(&main_path).unwrap();
    let ast = parse(&src).unwrap();
    let compiled = compile_at(&ast, &BTreeMap::new(), &main_path).unwrap();

    // Panel: 60*40*2 - 20*16*2 = 4160 mm^3; flanges extend an extra 10 mm below z = -2 on 2 strips of 2*40 mm -> +1600 mm^3.
    let expected_vol = (60.0 * 40.0 - 20.0 * 16.0) * 2.0 + 2.0 * (2.0 * 40.0 * 10.0);
    let brep = verify_roundtrip(&compiled, expected_vol, 1e-4);
    let bb = measure::bbox(&brep);
    assert!((bb.min.z - (-12.0)).abs() < 1e-6);
    assert!((bb.max.z - 0.0).abs() < 1e-6);

    // Unsupported skin side value is explicitly diagnosed.
    let bad_side = r#"partdown 3
part "BadSide" {
  p = skin([[[0 mm, 0 mm, 0 mm], [10 mm, 0 mm, 0 mm]], [[0 mm, 10 mm, 0 mm], [10 mm, 10 mm, 0 mm]]], thick: 2 mm, side: outside)
}
"#;
    assert!(
        parse(bad_side)
            .unwrap_err()
            .to_string()
            .contains("unsupported skin side outside")
    );

    // Warped 2x2 bilinear hyperbolic paraboloid z(x, y) = 0.02 * x * y over [0, 10]^2,
    // thickened by t = 2 mm along +normal (side: inside -> inner x outer = +Z at (0,0)).
    // Independent analytic volume via exact 3D Steiner formula:
    //   V(t) = integral_{[0,10]^2} (t - H t^2 + K t^3 / 3) dA
    // where r_x = (1, 0, c y), r_y = (0, 1, c x), c = 0.02, ||r_x x r_y|| = sqrt(1 + c^2 (x^2 + y^2)),
    // mean curvature H = -c^3 x y / (1 + c^2 (x^2 + y^2))^(3/2),
    // Gaussian curvature K = -c^2 / (1 + c^2 (x^2 + y^2))^2.
    let warped = r#"
  p = skin([
    [[0 mm, 0 mm, 0 mm], [10 mm, 0 mm, 0 mm]],
    [[0 mm, 10 mm, 0 mm], [10 mm, 10 mm, 2 mm]]
  ], thick: 2 mm, side: inside)
"#;
    let warped_compiled = build_v3(warped).unwrap();
    let c = 0.02_f64;
    let t = 2.0_f64;
    let n_quad = 64usize;
    let step = 10.0 / n_quad as f64;
    let mut steiner_vol = 0.0;
    for ix in 0..n_quad {
        let x = (ix as f64 + 0.5) * step;
        for iy in 0..n_quad {
            let y = (iy as f64 + 0.5) * step;
            let q = 1.0 + c * c * (x * x + y * y);
            let da = q.sqrt() * step * step;
            let h_curv = -c * c * c * x * y / (q * q.sqrt());
            let k_curv = -c * c / (q * q);
            steiner_vol += (t - h_curv * t * t + k_curv * t * t * t / 3.0) * da;
        }
    }
    let warped_brep = verify_roundtrip(&warped_compiled, steiner_vol, 1e-2);
    // At (0, 0), r_x x r_y = +Z so original face passes through (0, 0, 0) and offset face through (0, 0, 2).
    assert!(
        measure::face_at(&warped_brep, springrep::math::Vec3::new(0.0, 0.0, 0.0))
            .unwrap()
            .1
            < 1e-6
    );
    assert!(
        measure::face_at(&warped_brep, springrep::math::Vec3::new(0.0, 0.0, 2.0))
            .unwrap()
            .1
            < 1e-6
    );

    let degenerate = r#"
  p = skin([
    [[0 mm, 0 mm, 0 mm], [10 mm, 0 mm, 0 mm]],
    [[0 mm, 0 mm, 0 mm], [10 mm, 0 mm, 0 mm]]
  ], thick: 2 mm, side: inside)
"#;
    assert!(build_v3(degenerate).is_err());

    // Plus/minus size tolerance compiles in either argument order (#326) and rejects zero-width bands.
    for (order, exp_plus, exp_minus) in [
        ("plus: 0.02 mm, minus: 0", 0.02, 0.0),
        ("minus: 0.01 mm, plus: 0.02 mm", 0.02, 0.01),
    ] {
        let plus_minus = format!(
            r#"
  sketch s on xy {{ p = rect(20 mm, 20 mm) }}
  b = extrude(s, 10 mm)
  h = hole(b.top, at: [0 mm, 0 mm], d: 6 mm)
  tolerance bore = size(h.wall, {order})
"#
        );
        let c = build_v3(&plus_minus).unwrap();
        assert_eq!(c.model().pmi.size_deviations.len(), 1);
        let dev = &c.model().pmi.size_deviations[0];
        assert!((dev.plus - exp_plus).abs() < 1e-9);
        assert!((dev.minus - exp_minus).abs() < 1e-9);
    }
    let zero_band = r#"
  sketch s on xy { p = rect(20 mm, 20 mm) }
  b = extrude(s, 10 mm)
  h = hole(b.top, at: [0 mm, 0 mm], d: 6 mm)
  tolerance bore = size(h.wall, plus: 0, minus: 0)
"#;
    let err = build_v3(zero_band).unwrap_err();
    assert_eq!(err.kind(), partup::ErrorKind::Model);
    assert!(err.to_string().contains("plus/minus size tolerance"));

    // Cutting a sketch literally named `skin` must still work (no lookahead conflict with `cut(skin: ...)`).
    let cut_named_skin = build_v3(
        r#"
  sketch base on xy { p = rect(20 mm, 20 mm) }
  b = extrude(base, 10 mm)
  sketch skin on b.top { p = rect(6 mm, 6 mm) }
  pocket = cut(skin, depth: 4 mm)
"#,
    )
    .unwrap();
    verify_roundtrip(&cut_named_skin, 20.0 * 20.0 * 10.0 - 6.0 * 6.0 * 4.0, 1e-4);

    // Grazing tangency in round(circle + stroke) where stroke width equals circle diameter.
    let grazing = build_v3(
        r#"
  sketch arm_s on xy {
    o = round(circle(d: 20 mm, center: [0 mm, 0 mm]) + stroke([[0 mm, 0 mm], [24 mm, 6 mm], [46 mm, 20 mm]], width: 20 mm), 3 mm)
  }
  arm = extrude(arm_s, 6 mm)
"#,
    )
    .unwrap();
    verify_roundtrip(&grazing, grazing.model().measurements().volume, 1e-3);

    // Closed polyline stroke builds a clean mitered ring (24^2 - 16^2 = 320 mm^2 * 5 mm = 1600 mm^3).
    let closed_ring = build_v3(
        r#"
  sketch s on xy {
    o = stroke([[0 mm, 0 mm], [20 mm, 0 mm], [20 mm, 20 mm], [0 mm, 20 mm], [0 mm, 0 mm]], width: 4 mm)
  }
  ring_body = extrude(s, 5 mm)
"#,
    )
    .unwrap();
    verify_roundtrip(&closed_ring, (24.0 * 24.0 - 16.0 * 16.0) * 5.0, 1e-4);
}
