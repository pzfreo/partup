//! Clean-room integration tests for G1 arc-fitted gears (`gear(..., arcs: true)` and
//! Partdown 3 inferred default curved teeth, Issue #353 / #51).
//! All dimensions and parameters are original clean-room selections derived independently.

use partup::{AuditOptions, AuditSeverity, Compiled, InspectOptions, compile, parse};
use springrep::geom::Surface;
use springrep::{check, measure, step};

fn compile_and_verify(src: &str, name: &str) -> (Compiled, springrep::topo::Brep) {
    let part = parse(src).unwrap_or_else(|e| panic!("{name}: parse failed: {e}\n{src}"));
    let compiled = compile(&part, &Default::default())
        .unwrap_or_else(|e| panic!("{name}: compile failed: {e}\n{src}"));
    let audit = compiled.audit(&AuditOptions {
        min_wall_mm: 0.0,
        min_fillet_mm: 0.0,
        ..AuditOptions::default()
    });
    let errors: Vec<_> = audit
        .warnings
        .iter()
        .filter(|w| w.severity == AuditSeverity::Error)
        .collect();
    assert!(
        audit.solid_valid && errors.is_empty(),
        "{name}: audit failed: solid_valid={} errors={errors:?}",
        audit.solid_valid
    );
    let step_text = compiled
        .export_step()
        .unwrap_or_else(|e| panic!("{name}: export_step failed: {e}\n{src}"));
    let (ok, rt_audit, _) = compiled
        .verify_step_roundtrip(step_text.as_bytes())
        .unwrap_or_else(|e| panic!("{name}: verify_step_roundtrip failed: {e}"));
    assert!(
        ok,
        "{name}: STEP roundtrip failed: warnings={:?}",
        rt_audit.warnings
    );
    let read = step::read(step_text.as_bytes(), name).unwrap();
    assert!(read.rejected.is_empty(), "{name}: STEP had rejected faces");
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(
        check::check(&read.brep).is_empty(),
        "{name}: springrep::check failed"
    );
    (compiled, read.brep)
}

#[test]
fn arc_gear_eliminates_chordal_flat_tip_error_and_sets_v3_default() {
    // 20-tooth module 1 mm gear (tip radius = 11 mm, root radius = 8.75 mm).
    let (v2_poly, b_v2_poly) = compile_and_verify(
        r#"partdown 2
part "V2Poly" {
  sketch s on xy { g = gear(20, module: 1 mm) }
  body = extrude(s, 4 mm)
}"#,
        "V2Poly",
    );
    let (v2_false, _) = compile_and_verify(
        r#"partdown 2
part "V2False" {
  sketch s on xy { g = gear(20, module: 1 mm, arcs: false) }
  body = extrude(s, 4 mm)
}"#,
        "V2False",
    );
    let (v3_false, _) = compile_and_verify(
        r#"partdown 3
part "V3False" {
  sketch s on xy { g = gear(20, module: 1 mm, arcs: false) }
  body = extrude(s, 4 mm)
}"#,
        "V3False",
    );
    let (v2_arcs, b_v2_arcs) = compile_and_verify(
        r#"partdown 2
part "V2Arcs" {
  sketch s on xy { g = gear(20, module: 1 mm, arcs: true) }
  body = extrude(s, 4 mm)
}"#,
        "V2Arcs",
    );
    let (v3_default, b_v3_default) = compile_and_verify(
        r#"partdown 3
part "V3Default" {
  sketch s on xy { g = gear(20, module: 1 mm) }
  body = extrude(s, 4 mm)
}"#,
        "V3Default",
    );

    // Exact IR section equality across V2 default, V2 arcs:false, and V3 arcs:false,
    // and across V2 arcs:true and V3 default.
    assert_eq!(
        v2_poly.model().first.section,
        v2_false.model().first.section
    );
    assert_eq!(
        v2_poly.model().first.section,
        v3_false.model().first.section
    );
    assert_eq!(
        v2_arcs.model().first.section,
        v3_default.model().first.section
    );
    assert_ne!(v2_poly.model().first.section, v2_arcs.model().first.section);

    // Polygonal gear has a flat chordal tip at x = 11 * cos(tip_angle) (~10.99463 mm -> ~0.00537 mm error).
    let bb_poly = measure::bbox(&b_v2_poly);
    let chord_tip_err = 11.0 - bb_poly.max.x;
    assert!(
        (0.004..=0.007).contains(&chord_tip_err),
        "expected ~0.005 mm chordal tip error on polygonal gear, got {chord_tip_err}"
    );
    assert!(
        b_v2_poly
            .face_ids()
            .all(|fid| matches!(b_v2_poly.face(fid).surface, Surface::Plane(_)))
    );

    // Arc-fitted gear (both V2 arcs:true and V3 default) reaches exact R_tip = 11.000000 mm
    // with 200 cylindrical lateral faces (20 tip @ R=11, 20 root @ R=8.75, 160 flank) + 40 relief planes + 2 caps.
    for (label, brep) in [("v2_arcs", &b_v2_arcs), ("v3_default", &b_v3_default)] {
        let bb = measure::bbox(brep);
        assert!(
            (bb.max.x - 11.0).abs() < 1e-9,
            "{label}: expected exact tip radius 11.0, got {}",
            bb.max.x
        );
        let mut tip_cyls = 0usize;
        let mut root_cyls = 0usize;
        let mut flank_cyls = 0usize;
        let mut planes = 0usize;
        for fid in brep.face_ids() {
            match &brep.face(fid).surface {
                Surface::Cylinder(c) => {
                    let axis_offset = c.frame.origin.x.hypot(c.frame.origin.y);
                    if axis_offset < 1e-9 && (c.radius - 11.0).abs() < 1e-9 {
                        tip_cyls += 1;
                    } else if axis_offset < 1e-9 && (c.radius - 8.75).abs() < 1e-9 {
                        root_cyls += 1;
                    } else {
                        flank_cyls += 1;
                    }
                }
                Surface::Plane(_) => planes += 1,
                other => panic!("{label}: unexpected surface {other:?}"),
            }
        }
        assert_eq!(tip_cyls, 20, "{label}");
        assert_eq!(root_cyls, 20, "{label}");
        assert_eq!(flank_cyls, 160, "{label}");
        assert_eq!(planes, 42, "{label}: 40 radial relief planes + 2 caps");
    }

    // `Compiled::inspect` surfaces the 200 cylindrical faces (largest-first at exact R = 11.0 mm)
    // and 42 planar faces on the default Partdown 3 gear.
    let report = v3_default.inspect(&InspectOptions {
        planes: true,
        cylinders: true,
        ..InspectOptions::default()
    });
    assert_eq!(report.counts.cylinders, 200);
    assert_eq!(report.counts.planes, 42);
    let cyls = report.cylinders.as_ref().unwrap();
    assert_eq!(cyls.len(), 200);
    assert!(
        (cyls[0].radius_mm - 11.0).abs() < 1e-9,
        "largest cylinder should be exact tip radius 11.0 mm, got {}",
        cyls[0].radius_mm
    );

    // High-tooth arc gear (z = 60, root > base -> no relief): 600 cylindrical lateral faces, 0 planar lateral faces.
    let (_, b_high) = compile_and_verify(
        r#"partdown 2
part "HighToothArcs" {
  sketch s on xy { g = gear(60, module: 1 mm, arcs: true) }
  body = extrude(s, 3 mm)
}"#,
        "HighToothArcs",
    );
    let high_cyls = b_high
        .face_ids()
        .filter(|&fid| matches!(b_high.face(fid).surface, Surface::Cylinder(_)))
        .count();
    let high_planes = b_high
        .face_ids()
        .filter(|&fid| matches!(b_high.face(fid).surface, Surface::Plane(_)))
        .count();
    assert_eq!(high_cyls, 60 * 10);
    assert_eq!(high_planes, 2);
}

#[test]
fn arc_gear_shifted_low_tooth_pinion_and_undercut_regimes() {
    // Original 7-tooth shifted pinion with central bore: m = 0.8 mm, pa = 20 deg, shift = 0.22,
    // backlash = 0.03 mm -> pitch = 2.8, tip = 3.776, root = 1.976, bore r = 1.0 mm.
    // Exact cylindrical face inventory: 1 bore + 7 * 10 (tip + root + 8 flank arcs) = 71 cylinders,
    // plus 7 * 2 radial relief planes + 2 planar caps = 16 planes.
    let (_, brep) = compile_and_verify(
        r#"partdown 2
part "Pinion7" {
  sketch s on xy {
    g = gear(7, module: 0.8 mm, pressure_angle: 20 deg, shift: 0.22, backlash: 0.03 mm, arcs: true) - circle(d: 2.0 mm)
  }
  body = extrude(s, 3 mm)
}"#,
        "Pinion7",
    );
    let mut bore_cyls = 0usize;
    let mut tip_cyls = 0usize;
    let mut root_cyls = 0usize;
    let mut flank_radii = Vec::new();
    let mut planes = 0usize;
    for fid in brep.face_ids() {
        match &brep.face(fid).surface {
            Surface::Cylinder(c) => {
                let axis_offset = c.frame.origin.x.hypot(c.frame.origin.y);
                if axis_offset < 1e-9 && (c.radius - 1.0).abs() < 1e-9 {
                    bore_cyls += 1;
                } else if axis_offset < 1e-9 && (c.radius - 3.776).abs() < 1e-9 {
                    tip_cyls += 1;
                } else if axis_offset < 1e-9 && (c.radius - 1.976).abs() < 1e-9 {
                    root_cyls += 1;
                } else {
                    flank_radii.push(c.radius);
                }
            }
            Surface::Plane(_) => planes += 1,
            other => panic!("unexpected surface {other:?}"),
        }
    }
    assert_eq!(bore_cyls, 1);
    assert_eq!(tip_cyls, 7);
    assert_eq!(root_cyls, 7);
    assert_eq!(flank_radii.len(), 7 * 8);
    assert_eq!(planes, 7 * 2 + 2);
    // All 7 teeth share the same 4 monotonically increasing flank arc radii (14 symmetric copies each).
    flank_radii.sort_by(f64::total_cmp);
    let mut group_means = [0.0_f64; 4];
    for (g, mean) in group_means.iter_mut().enumerate() {
        let slice = &flank_radii[g * 14..(g + 1) * 14];
        *mean = slice[0];
        for &r in slice {
            assert!((r - *mean).abs() < 1e-9, "group {g} radius spread");
        }
    }
    assert!(group_means.windows(2).all(|w| w[0] < w[1]));

    // Low-tooth unshifted pinions (5, 7, 11, 13 teeth) succeed with `arcs: true` in V2 and by default in V3.
    for n in [5, 7, 11, 13] {
        compile_and_verify(
            &format!(
                r#"partdown 2
part "LowV2_{n}" {{
  sketch s on xy {{ g = gear({n}, module: 0.75 mm, backlash: 0.03 mm, arcs: true) }}
  body = extrude(s, 3 mm)
}}"#
            ),
            &format!("LowV2_{n}"),
        );
        compile_and_verify(
            &format!(
                r#"partdown 3
part "LowV3_{n}" {{
  sketch s on xy {{ g = turn(gear({n}, module: 0.75 mm, backlash: 0.03 mm), 15 deg) }}
  body = extrude(s, 3 mm)
}}"#
            ),
            &format!("LowV3_{n}"),
        );
    }

    // Polygonal mode still enforces the standard rack undercut limit in both V2 (default) and V3 (`arcs: false`).
    for src in [
        r#"partdown 2 part "UC2" { sketch s on xy { g = gear(11, module: 0.75 mm) } b = extrude(s, 2 mm) }"#,
        r#"partdown 3 part "UC3" { sketch s on xy { g = gear(11, module: 0.75 mm, arcs: false) } b = extrude(s, 2 mm) }"#,
    ] {
        let err = compile(&parse(src).unwrap(), &Default::default())
            .unwrap_err()
            .to_string();
        assert!(err.contains("undercut"), "got: {err}");
    }
}

#[test]
fn arc_gear_2d_booleans_cut_offset_and_round() {
    // 1. V3 gear minus square hub bore (`gear - rect`).
    compile_and_verify(
        r#"partdown 3
part "GearMinusRect" {
  sketch s on xy {
    g = gear(19, module: 0.8 mm) - rect(5 mm, 5 mm)
  }
  body = extrude(s, 4 mm)
}"#,
        "GearMinusRect",
    );

    // 2. V3 gear sector boolean (`(gear & rect) + rect`).
    compile_and_verify(
        r#"partdown 3
part "GearSector" {
  sketch s on xy {
    sector = (gear(30, module: 1.2 mm, backlash: 0.05 mm) & rect(20 mm, 18 mm, center: [14 mm, 0])) + rect(10 mm, 10 mm, center: [4 mm, 0])
  }
  body = extrude(s, 5 mm)
}"#,
        "GearSector",
    );

    // 3. Subtractive gear pocket cut into a rectangular plate.
    let (cut_part, _) = compile_and_verify(
        r#"partdown 3
part "GearPocket" {
  sketch base on xy { p = rect(30 mm, 30 mm) }
  block = extrude(base, 10 mm)
  sketch gsk on block.top { g = gear(16, module: 1 mm) }
  pocket = cut(gsk, depth: 4 mm)
}"#,
        "GearPocket",
    );
    assert!(cut_part.model().measurements().volume < 30.0 * 30.0 * 10.0 - 500.0);

    // 4. Small outward `offset(...)` and `round(...)` on arc-fitted gears work cleanly without panics.
    compile_and_verify(
        r#"partdown 2
part "GearOffset" {
  sketch s on xy { g = offset(gear(20, module: 1 mm, arcs: true), 0.05 mm) }
  body = extrude(s, 3 mm)
}"#,
        "GearOffset",
    );
    compile_and_verify(
        r#"partdown 2
part "GearRound" {
  sketch s on xy { g = round(gear(20, module: 1 mm, arcs: true), 0.02 mm) }
  body = extrude(s, 3 mm)
}"#,
        "GearRound",
    );
}

#[test]
fn arc_gear_helical_twist_and_bevel_cone_lofts() {
    // 1. 3-section twisted helical gear loft in Partdown 3 (arc-fitted sections).
    let (helical3, _) = compile_and_verify(
        r#"partdown 3
part "HelicalGearLoft3" {
  sketch g0 on xy(0 mm) { g = gear(16, module: 1.5 mm, turn: 8 deg) }
  sketch g1 on xy(5 mm) { g = gear(16, module: 1.5 mm, turn: 0 deg) }
  sketch g2 on xy(10 mm) { g = gear(16, module: 1.5 mm, turn: -8 deg) }
  body = loft([g0, g1, g2])
  bore = hole(body.top, at: [0, 0], d: 8 mm)
}"#,
        "HelicalGearLoft3",
    );
    assert_eq!(helical3.model().measurements().solids, 1);

    // 2. 5-section (n >= 5) twisted helical gear loft exercising `try_build_not_a_knot_loft`.
    let (helical5, _) = compile_and_verify(
        r#"partdown 3
part "HelicalGearLoft5" {
  sketch s0 on xy(0 mm)  { g = gear(14, module: 1.5 mm, turn: -12 deg) }
  sketch s1 on xy(3 mm)  { g = gear(14, module: 1.5 mm, turn: -6 deg) }
  sketch s2 on xy(6 mm)  { g = gear(14, module: 1.5 mm, turn: 0 deg) }
  sketch s3 on xy(9 mm)  { g = gear(14, module: 1.5 mm, turn: 6 deg) }
  sketch s4 on xy(12 mm) { g = gear(14, module: 1.5 mm, turn: 12 deg) }
  body = loft([s0, s1, s2, s3, s4])
}"#,
        "HelicalGearLoft5",
    );
    assert_eq!(helical5.model().measurements().solids, 1);

    // 3. 2-section bevel mitre gear loft with `arcs: true` (exact frustum volume scaling).
    let (base_slab, _) = compile_and_verify(
        r#"partdown 3
part "BevelArcBase" {
  sketch big on xy { g = gear(18, module: 2.0 mm, cone: 45 deg, backlash: 0.10 mm) }
  body = extrude(big, 1 mm)
}"#,
        "BevelArcBase",
    );
    let (bevel, _) = compile_and_verify(
        r#"partdown 3
part "BevelArcLoft" {
  sketch big on xy { g = gear(18, module: 2.0 mm, cone: 45 deg, backlash: 0.10 mm) }
  sketch small on xy(7.2 mm) { g = gear(18, module: 1.2 mm, cone: 45 deg, backlash: 0.06 mm) }
  body = loft([big, small])
}"#,
        "BevelArcLoft",
    );
    let expected_vol = (7.2 / 3.0) * base_slab.model().measurements().volume * (1.0 + 0.6 + 0.36);
    let actual_vol = bevel.model().measurements().volume;
    assert!(
        (actual_vol - expected_vol).abs() / expected_vol < 1e-4,
        "bevel arc loft vol={actual_vol} expected={expected_vol}"
    );

    // 4. Low-tooth 11-tooth bevel pinion loft in Partdown 3 (original 25 deg cone).
    compile_and_verify(
        r#"partdown 3
part "BevelPinion11" {
  sketch outer_a on xy(0 mm) { g = gear(11, module: 1.8 mm, cone: 25 deg, backlash: 0.05 mm) }
  sketch outer_b on xy(6 mm) { g = gear(11, module: 1.08 mm, cone: 25 deg, backlash: 0.03 mm) }
  body = loft([outer_a, outer_b])
}"#,
        "BevelPinion11",
    );
}

#[test]
fn arc_gear_invalid_and_degenerate_inputs_return_explicit_errors() {
    for (bad, needle) in [
        ("gear(2, module: 1 mm, arcs: true)", "3..=128"),
        ("gear(129, module: 1 mm, arcs: true)", "3..=128"),
        (
            "gear(20, module: 1 mm, backlash: -0.1 mm, arcs: true)",
            "backlash",
        ),
        (
            "gear(18, module: 1 mm, shift: 3.0, arcs: true)",
            "invalid teeth",
        ),
        (
            "gear(10, module: 1 mm, shift: -5.0, arcs: true)",
            "invalid tooth radii",
        ),
        // Sub-tolerance inner flank chord must report degenerate flanks (never a bogus self-crossing).
        (
            "gear(20, module: 1 mm, shift: -1.603073, arcs: true)",
            "degenerate flank",
        ),
        // Ultra-flat cone near 90 deg must report degenerate flanks rather than collapsing carriers.
        (
            "gear(20, module: 1 mm, cone: 89.99999 deg, arcs: true)",
            "degenerate flank",
        ),
    ] {
        let src = format!(
            r#"partdown 2 part "BadArcGear" {{ sketch s on xy {{ g = {bad} }} b = extrude(s, 2 mm) }}"#
        );
        let parsed = parse(&src).unwrap();
        let err = compile(&parsed, &Default::default())
            .unwrap_err()
            .to_string();
        assert!(
            err.contains(needle),
            "for `{bad}`, expected `{needle}`, got `{err}`"
        );
    }
}
