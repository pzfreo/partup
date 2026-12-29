mod common;

use partup::{evaluate, export_step, parse};
use springrep::geom::Surface;
use springrep::math::Vec3;
use springrep::{check, measure, step};
use std::f64::consts::PI;

fn build_brep(src: &str, name: &str) -> springrep::topo::Brep {
    let ast = parse(src).unwrap_or_else(|e| panic!("{name}: parse failed: {e}"));
    let model = evaluate(&ast, &Default::default())
        .unwrap_or_else(|e| panic!("{name}: evaluate failed: {e}"));
    let step_txt = export_step(&model).unwrap_or_else(|e| panic!("{name}: export failed: {e}"));
    let brep = step::read_part(step_txt.as_bytes(), name)
        .unwrap_or_else(|e| panic!("{name}: STEP readback failed: {e}"));
    assert!(
        check::check(&brep).is_empty(),
        "{name}: check failed: {:?}",
        check::check(&brep)
    );
    brep
}

#[test]
fn multi_section_cornered_loft_interpolates_smoothly_with_axial_not_a_knot_cubics() {
    // 5-section tapered rounded square on uneven parallel Z planes:
    // z = [0, 3, 7, 10, 15] -> normalized axial params [0, 0.2, 7/15, 2/3, 1].
    // Degree-3 clamped not-a-knot interior v-knot must be params[2] = 7/15.
    let src = r#"partdown 3
part "SmoothCornerLoft" {
  sketch s0 on xy(0 mm)  { o = rect(20 mm, 20 mm, corner: 3 mm) }
  sketch s1 on xy(3 mm)  { o = rect(18 mm, 18 mm, corner: 3 mm) }
  sketch s2 on xy(7 mm)  { o = rect(12 mm, 12 mm, corner: 2.5 mm) }
  sketch s3 on xy(10 mm) { o = rect(15 mm, 15 mm, corner: 3 mm) }
  sketch s4 on xy(15 mm) { o = rect(22 mm, 22 mm, corner: 3 mm) }
  body = loft([s0, s1, s2, s3, s4])
}
"#;
    let brep = build_brep(src, "smooth_corner_loft");
    assert_eq!(brep.solid_ids().count(), 1);
    let mut nurbs_sides = 0usize;
    let mut saw_cubic_not_a_knot = false;
    for fid in brep.face_ids() {
        if let Surface::Nurbs(ns) = &brep.face(fid).surface {
            nurbs_sides += 1;
            let (du, dv) = ns.degrees();
            let (ku, kv) = ns.knots();
            let (deg_span, knots_span) = if dv == 3 { (dv, kv) } else { (du, ku) };
            assert_eq!(
                deg_span, 3,
                "5-section smooth loft must be cubic along span"
            );
            // Clamped degree-3 not-a-knot with 5 stations has 1 interior knot at 7/15.
            let interior: Vec<f64> = knots_span
                .iter()
                .copied()
                .filter(|&k| k > 1e-9 && k < 1.0 - 1e-9)
                .collect();
            assert_eq!(
                interior.len(),
                1,
                "expected 1 interior knot, got {interior:?}"
            );
            assert!(
                (interior[0] - 7.0 / 15.0).abs() < 1e-9 || (interior[0] - 8.0 / 15.0).abs() < 1e-9,
                "unexpected interior span knot {}",
                interior[0]
            );
            saw_cubic_not_a_knot = true;
        }
    }
    assert_eq!(
        nurbs_sides, 8,
        "rounded square loft should have 8 smooth side faces"
    );
    assert!(saw_cubic_not_a_knot);

    // Every section corner/wall is interpolated smoothly (no crease at z = 7 mm).
    let (area, vol) = measure::area_and_volume(&brep);
    assert!(vol > 3000.0 && vol < 5000.0);
    assert!(area > 1200.0);
}

#[test]
fn twisted_multi_section_polygon_loft_preserves_direct_segment_correspondence() {
    // 3 sections of a square rotated by 30° per step (total 60° twist): direct index
    // correspondence keeps 4 smooth twisted side faces without jumping to a nearest vertex.
    let src = r#"partdown 3
part "TwistedLoft" {
  sketch s0 on xy(0 mm)  { o = rect(16 mm, 16 mm) }
  sketch s1 on xy(10 mm) { o = turn(rect(16 mm, 16 mm), 30 deg) }
  sketch s2 on xy(20 mm) { o = turn(rect(16 mm, 16 mm), 60 deg) }
  body = loft([s0, s1, s2])
}
"#;
    let brep = build_brep(src, "twisted_loft");
    assert_eq!(brep.solid_ids().count(), 1);
    assert_eq!(brep.face_ids().count(), 6);
    // Exact volume of a twisted square prism rotating linearly by theta over height H:
    // cross-section area A = 256 is constant at every horizontal slice -> V = 256 * 20 = 5120,
    // minus small quadratic chord-sag from degree-2 interpolation of rotating corners.
    let vol = measure::volume(&brep);
    assert!(
        (vol - 5120.0).abs() < 60.0,
        "unexpected twisted loft volume {vol}"
    );
}

#[test]
fn shelled_smooth_multi_section_polygon_loft_uses_normal_wall_offset() {
    // 3-section tapered hexagonal funnel opened at the start face via shell.
    let src = r#"partdown 2
part "ShelledFunnel" {
  sketch s0 on xy(0)  { o = ngon(6, across: 20) }
  sketch s1 on xy(10) { o = ngon(6, across: 14) }
  sketch s2 on xy(20) { o = ngon(6, across: 10) }
  body = loft([s0, s1, s2])
  hollow = shell(open: body.start, wall: 1.5)
}
"#;
    let solid_only = build_brep(
        &src.replace("hollow = shell(open: body.start, wall: 1.5)", ""),
        "funnel_solid",
    );
    let hollow = build_brep(src, "funnel_hollow");
    assert_eq!(hollow.solid_ids().count(), 1);
    let v_solid = measure::volume(&solid_only);
    let v_hollow = measure::volume(&hollow);
    assert!(
        v_hollow > 0.25 * v_solid && v_hollow < 0.75 * v_solid,
        "hollow volume {v_hollow} out of expected range vs solid {v_solid}"
    );
    // Verify exact 3D normal wall thickness on the sloping hexagonal wall at z = 10:
    // Across-flats half-width h(z) interpolates [10, 7, 5] at z = [0, 10, 20]:
    //   h(z) = 10 - 0.35*z + 0.005*z^2 -> h'(10) = -0.25 -> normal wall 1.5 mm has radial
    //   horizontal thickness 1.5 * sqrt(1 + 0.25^2) ≈ 1.54616 mm (vs 1.500 mm for planar 2D inset).
    let expected_inner_y = 7.0 - 1.5 * (1.0_f64 + 0.25_f64.powi(2)).sqrt();
    let probe = Vec3::new(0.0, expected_inner_y, 10.0);
    let min_dist = hollow
        .face_ids()
        .map(|fid| {
            let s = &hollow.face(fid).surface;
            let uv = s.project(probe);
            s.eval(uv.x, uv.y).dist(probe)
        })
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_dist < 0.02,
        "expected inner sloping wall at normal offset y={expected_inner_y:.4}, min_dist={min_dist:.4}"
    );
    let bb = measure::bbox(&hollow);
    assert!((bb.min.z - 0.0).abs() < 1e-5);
    assert!((bb.max.z - 20.0).abs() < 1e-5);
}

#[test]
fn stroke_edge_cases_cover_acute_bends_closed_mixed_chains_and_thick_closed_rings() {
    // 1. Acute polyline bend (< 29° interior angle -> miter limit fallback): fills interior joint cleanly.
    let acute = build_brep(
        r#"partdown 2 part "AcuteStroke" {
          sketch s on xy { o = stroke([[0, 0], [10, 0], [0, 3]], width: 2) }
          b = extrude(s, 1)
        }"#,
        "stroke_acute",
    );
    assert_eq!(acute.solid_ids().count(), 1);
    assert!(measure::volume(&acute) > 30.0);

    // 2. Closed mixed line+arc D-shape: fills the closing 90° corner at [0, 0] just like [0, 10].
    let dshape = build_brep(
        r#"partdown 2 part "ClosedMixedStroke" {
          sketch s on xy {
            o = stroke([0, 0], line([10, 0]), arc([10, 10], radius: 5, way: ccw), line([0, 10]), line([0, 0]), width: 2)
          }
          b = extrude(s, 1)
        }"#,
        "stroke_closed_mixed",
    );
    assert_eq!(dshape.solid_ids().count(), 1);
    let d_bb = measure::bbox(&dshape);
    assert!((d_bb.min.x - (-1.0)).abs() < 1e-4);
    assert!((d_bb.min.y - (-1.0)).abs() < 1e-4);
    assert!((d_bb.max.y - 11.0).abs() < 1e-4);

    // 3. Thick closed rectangular stroke whose width exceeds interior clearance: fills solid
    // without carving a phantom inverted inner hole (outer box is 14 x 7 = 98 mm²).
    let thick_closed = build_brep(
        r#"partdown 2 part "ThickClosedStroke" {
          sketch s on xy { o = stroke([[0, 0], [10, 0], [10, 3], [0, 3], [0, 0]], width: 4) }
          b = extrude(s, 1)
        }"#,
        "stroke_thick_closed",
    );
    assert_eq!(thick_closed.solid_ids().count(), 1);
    assert!(
        (measure::volume(&thick_closed) - 98.0).abs() < 1e-4,
        "thick closed stroke should be solid 98.0 mm³, got {}",
        measure::volume(&thick_closed)
    );

    // 4. Gear with pressure angle placing root right at base circle (`base ≈ root`) must not
    // emit a sub-tolerance radial relief segment.
    let pa_deg = (0.875_f64).acos().to_degrees();
    let g_boundary = build_brep(
        &format!(
            r#"partdown 2 part "GearBaseEqRoot" {{
              sketch s on xy {{ o = gear(20, module: 1, pressure_angle: {pa_deg:.15} deg) }}
              b = extrude(s, 2)
            }}"#
        ),
        "gear_base_eq_root",
    );
    assert_eq!(g_boundary.solid_ids().count(), 1);
    assert_eq!(g_boundary.face_ids().count(), 20 * 10 + 2);
}

#[test]
fn partdown_2_multi_station_path_spline_uses_centripetal_not_a_knot() {
    // 6-station uneven Partdown 2 path spline: must match Partdown 3 centripetal not-a-knot
    // identically and interpolate every station.
    let body = r#"part "SplineV2" {
  sketch s on xy {
    o = path([0, 0], line([20, 0]), spline([[24, 5], [18, 12], [11, 14], [4, 11], [0, 6]]), line([0, 0]))
  }
  fin = extrude(s, 2)
}"#;
    let b2 = build_brep(&format!("partdown 2\n{body}"), "spline_v2");
    let b3 = build_brep(&format!("partdown 3\n{body}"), "spline_v3");
    let (a2, v2) = measure::area_and_volume(&b2);
    let (a3, v3) = measure::area_and_volume(&b3);
    assert!((v2 - v3).abs() < 1e-9, "V2 vol {v2} != V3 vol {v3}");
    assert!((a2 - a3).abs() < 1e-9, "V2 area {a2} != V3 area {a3}");
}

#[test]
fn stroke_uses_flat_butt_caps_and_mitered_joins_for_lines_and_mixed_chains() {
    // 1. Two-point straight stroke: exact rectangle (length 10, width 2, height 3 -> vol 60).
    let s2 = build_brep(
        r#"partdown 2 part "S2" { sketch s on xy { o = stroke([[0, 0], [10, 0]], width: 2) } b = extrude(s, 3) }"#,
        "stroke_2pt",
    );
    assert!((measure::volume(&s2) - 60.0).abs() < 1e-6);
    assert_eq!(s2.face_ids().count(), 6);

    // 2. Self-crossing open polyline (figure-4): retains sharp mitered corners.
    let s4 = build_brep(
        r#"partdown 2 part "S4" {
          sketch s on xy { o = stroke([5, 0], line([5, 8]), line([0, 3]), line([7, 3]), width: 1) }
          b = extrude(s, 1)
        }"#,
        "stroke_fig4",
    );
    assert_eq!(s4.solid_ids().count(), 1);
    let bb = measure::bbox(&s4);
    // Miter apex at [5, 8] extends above y = 8.5 (exact miter y = 8 + 0.5*(1 + sqrt(2)) ≈ 9.207).
    assert!(
        bb.max.y > 9.1 && bb.max.y < 9.3,
        "expected miter peak > 9.1, got {}",
        bb.max.y
    );

    // 3. Mixed line+arc letterform touching its own stem (letter R): keeps sharp 90° miter at top-left.
    let sr = build_brep(
        r#"partdown 2 part "SR" {
          sketch s on xy {
            o = stroke([0, 0], line([0, 6]), line([2, 6]), arc([2, 3], through: [3.5, 4.5]), line([0, 3]), width: 1)
          }
          b = extrude(s, 1)
        }"#,
        "stroke_r",
    );
    assert_eq!(sr.solid_ids().count(), 1);
    // Top-left corner at [0, 6] miters to [-0.5, 6.5], so no r=0.5 corner cylinder is created.
    let cyls = sr
        .face_ids()
        .filter(|&fid| matches!(sr.face(fid).surface, Surface::Cylinder(ref c) if (c.radius - 0.5).abs() < 1e-4))
        .count();
    assert_eq!(
        cyls, 0,
        "expected mitered 90° corner with zero r=0.5 round-corner cylinders"
    );

    // 4. Single arc stroke: exact flat radial end caps (annular sector area = r * w * sweep).
    let sa = build_brep(
        r#"partdown 2 part "SA" { sketch s on xy { o = stroke([5, 0], arc([0, 5], radius: 5, way: ccw), width: 2) } b = extrude(s, 1) }"#,
        "stroke_arc",
    );
    assert!((measure::volume(&sa) - 5.0 * 2.0 * (PI / 2.0)).abs() < 1e-6);
}

#[test]
fn polygonal_gear_profile_and_default_backlash_match_exact_tooth_geometry() {
    // Default backlash is 0.01 * module: verify gear(20, module: 2) == gear(20, module: 2, backlash: 0.02).
    let g_def = build_brep(
        r#"partdown 2 part "GDef" { sketch s on xy { o = gear(20, module: 2) } b = extrude(s, 5) }"#,
        "gear_default_backlash",
    );
    let g_exp = build_brep(
        r#"partdown 2 part "GExp" { sketch s on xy { o = gear(20, module: 2, backlash: 0.02) } b = extrude(s, 5) }"#,
        "gear_explicit_backlash",
    );
    let g_zero = build_brep(
        r#"partdown 2 part "GZero" { sketch s on xy { o = gear(20, module: 2, backlash: 0) } b = extrude(s, 5) }"#,
        "gear_zero_backlash",
    );

    assert!((measure::volume(&g_def) - measure::volume(&g_exp)).abs() < 1e-9);
    assert!(measure::volume(&g_def) < measure::volume(&g_zero) - 1.0);
    // 20 teeth at 20° has root < base -> 12 planar side faces/tooth + 2 caps = 242 faces, 0 cylinders.
    assert_eq!(g_def.face_ids().count(), 20 * 12 + 2);
    assert!(
        g_def
            .face_ids()
            .all(|fid| matches!(g_def.face(fid).surface, Surface::Plane(_)))
    );

    // 60 teeth at 20° has root > base -> 10 planar side faces/tooth + 2 caps = 602 faces.
    let g_high = build_brep(
        r#"partdown 2 part "GHigh" { sketch s on xy { o = gear(60, module: 1) } b = extrude(s, 4) }"#,
        "gear_high_teeth",
    );
    assert_eq!(g_high.face_ids().count(), 60 * 10 + 2);
    assert!(
        g_high
            .face_ids()
            .all(|fid| matches!(g_high.face(fid).surface, Surface::Plane(_)))
    );

    // Verify exact tooth flank radius at the 4 uniform involute parameter steps on g_def.
    let m = 2.0_f64;
    let pitch = 20.0;
    let pa = 20.0_f64.to_radians();
    let base = pitch * pa.cos();
    let tip = pitch + m;
    let hi = ((tip / base).powi(2) - 1.0).sqrt();
    let expected_radii: Vec<f64> = (0..=4)
        .map(|k| {
            let t = hi * k as f64 / 4.0;
            base * t.hypot(1.0)
        })
        .collect();
    let mut radii: Vec<f64> = g_def
        .vertex_ids()
        .map(|vid| {
            let p: Vec3 = g_def.vertex(vid).point;
            p.x.hypot(p.y)
        })
        .collect();
    radii.sort_by(|a, b| a.total_cmp(b));
    for r in expected_radii {
        assert!(
            radii.iter().any(|&obs| (obs - r).abs() < 1e-6),
            "missing involute flank radius {r}"
        );
    }
}
