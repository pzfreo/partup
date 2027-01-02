use partup::{AuditOptions, AuditSeverity, compile, parse};
use std::f64::consts::PI;

fn compile_and_verify(src: &str, name: &str) -> partup::Compiled {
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
    let step = compiled
        .export_step()
        .unwrap_or_else(|e| panic!("{name}: export_step failed: {e}\n{src}"));
    let (ok, rt_audit, _) = compiled
        .verify_step_roundtrip(step.as_bytes())
        .unwrap_or_else(|e| panic!("{name}: verify_step_roundtrip failed: {e}"));
    assert!(
        ok,
        "{name}: STEP roundtrip failed: warnings={:?}",
        rt_audit.warnings
    );
    compiled
}

fn compile_err(src: &str) -> String {
    match parse(src) {
        Err(e) => e.to_string(),
        Ok(part) => compile(&part, &Default::default())
            .expect_err("expected compile error")
            .to_string(),
    }
}

#[test]
fn gear_shift_iso53_positive_negative_zero_parity_and_diagnostics() {
    // 1. Explicit `shift: 0` matches omitted `shift:` bit-for-bit.
    let base = compile_and_verify(
        r#"partdown 2
part "GearZeroOmit" {
  sketch s on xy { g = gear(24, module: 2, backlash: 0.1) }
  body = extrude(s, 5)
}"#,
        "GearZeroOmit",
    );
    let explicit_zero = compile_and_verify(
        r#"partdown 2
part "GearZeroExplicit" {
  sketch s on xy { g = gear(24, module: 2, shift: 0, backlash: 0.1) }
  body = extrude(s, 5)
}"#,
        "GearZeroExplicit",
    );
    let mb = base.model().measurements();
    let mz = explicit_zero.model().measurements();
    assert_eq!(mb.volume, mz.volume);
    assert_eq!(mb.dimensions, mz.dimensions);
    assert_eq!(mb.centroid, mz.centroid);
    assert_eq!(mb.bbox_min, mz.bbox_min);
    assert_eq!(mb.bbox_max, mz.bbox_max);

    // 2. Positive ISO 53 shift (`shift: 0.5`) enables an undercut-free 12-tooth pinion.
    assert!(
        compile_err(
            r#"partdown 2
part "UndercutPinion" {
  sketch s on xy { g = gear(12, module: 2) }
  body = extrude(s, 4)
}"#,
        )
        .contains("undercut")
    );
    let pinion = compile_and_verify(
        r#"partdown 2
part "ShiftedPinion12" {
  sketch s on xy { g = gear(12, module: 2, shift: 0.5, backlash: 0) }
  body = extrude(s, 4)
}"#,
        "ShiftedPinion12",
    );
    let mp = pinion.model().measurements();
    assert_eq!(mp.solids, 1);
    // Tooth 0 is centered on +X; tip radius = r_p + (1 + x) * m = 12 + 3 = 15 mm,
    // and tip chord projection onto +X is r_a * cos(tip_angle) slightly below 15 mm.
    assert!(
        mp.bbox_max[0] > 14.9 && mp.bbox_max[0] <= 15.0 + 1e-6,
        "unexpected pinion tip bbox_max={:?}",
        mp.bbox_max
    );

    // 3. Negative ISO 53 shift (`shift: -0.5`) shifts tip/root inward and reduces volume vs unshifted.
    let unshifted_32 = compile_and_verify(
        r#"partdown 2
part "Unshifted32" {
  sketch s on xy { g = gear(32, module: 2, backlash: 0.1) }
  body = extrude(s, 5)
}"#,
        "Unshifted32",
    );
    let shifted_neg_32 = compile_and_verify(
        r#"partdown 2
part "ShiftedNeg32" {
  sketch s on xy { g = gear(32, module: 2, shift: -0.5, backlash: 0.1) }
  body = extrude(s, 5)
}"#,
        "ShiftedNeg32",
    );
    let shifted_pos_32 = compile_and_verify(
        r#"partdown 2
part "ShiftedPos32" {
  sketch s on xy { g = gear(32, module: 2, backlash: 0.1, shift: 0.4, pressure_angle: 20 deg, turn: 3 deg) }
  body = extrude(s, 5)
}"#,
        "ShiftedPos32",
    );
    assert!(
        shifted_neg_32.model().measurements().volume < unshifted_32.model().measurements().volume
    );
    assert!(
        shifted_pos_32.model().measurements().volume > unshifted_32.model().measurements().volume
    );
    // For z = 32, m = 2: unshifted r_a = 34, shift -0.5 => r_a = 33.
    let neg_x = shifted_neg_32.model().measurements().bbox_max[0];
    assert!(
        (32.9..=33.0 + 1e-6).contains(&neg_x),
        "expected negative-shift tip near 33 mm, got {neg_x}"
    );

    // 4. `inside:` diagnostics remain intact alongside `shift:` and `cone:`, while `arcs: true`
    //    with `shift:` compiles and verifies cleanly (#353).
    let inside_with_shift = parse(
        r#"partdown 2
part "InternalShift" {
  sketch s on xy { g = gear(60, module: 1.5 mm, inside: true, shift: 0.4, backlash: 0.15 mm) }
  body = extrude(s, 4)
}"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        inside_with_shift.contains("unsupported internal gear option"),
        "got: {inside_with_shift}"
    );

    let arcs_with_shift = compile_and_verify(
        r#"partdown 2
part "ArcsShift" {
  sketch s on xy { g = gear(24, module: 1.5, shift: 0.2, arcs: true) }
  body = extrude(s, 4)
}"#,
        "ArcsShift",
    );
    assert_eq!(arcs_with_shift.model().measurements().solids, 1);

    let both_with_cone = parse(
        r#"partdown 2
part "BothCone" {
  sketch s on xy { g = gear(24, module: 1.5, cone: 30 deg, inside: true, arcs: true) }
  body = extrude(s, 4)
}"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        both_with_cone.contains("unsupported internal gear arcs convention"),
        "got: {both_with_cone}"
    );

    // 5. Invalid extreme shifts and wrong units return explicit diagnostics.
    for bad in [
        "gear(18, module: 1, shift: 3.0)",
        "gear(18, module: 1, shift: -10.0)",
        "gear(20, module: 2, shift: -2.0)",
        "gear(20, module: 2, shift: 1 mm)",
    ] {
        let src = format!(
            r#"partdown 2 part "BadShift" {{ sketch s on xy {{ g = {bad} }} body = extrude(s, 3) }}"#
        );
        let msg = compile_err(&src);
        assert!(!msg.is_empty(), "expected error for `{bad}`");
    }
}

#[test]
fn gear_cone_bevel_loft_end_to_end_and_diagnostics() {
    // 1. Explicit `cone: 0 deg` matches ordinary spur gear bit-for-bit.
    let spur = compile_and_verify(
        r#"partdown 2
part "SpurRef" {
  sketch s on xy { g = gear(24, module: 2, backlash: 0.1) }
  body = extrude(s, 4)
}"#,
        "SpurRef",
    );
    let cone_zero = compile_and_verify(
        r#"partdown 2
part "ConeZero" {
  sketch s on xy { g = gear(24, module: 2, cone: 0 deg, backlash: 0.1) }
  body = extrude(s, 4)
}"#,
        "ConeZero",
    );
    assert_eq!(
        spur.model().measurements().volume,
        cone_zero.model().measurements().volume
    );

    // 2. 45-degree mitre bevel gear loft between two planar sections with exact 0.6x scaling.
    //    z = 20, m_big = 2.0 (r_p = 20), m_small = 1.2 (r_p = 12), h = 8 => (20 - 12) / 8 = tan(45 deg).
    let base_slab = compile_and_verify(
        r#"partdown 2
part "BevelBaseSlab" {
  sketch base on xy { g = gear(20, module: 2.0, cone: 45 deg, backlash: 0.10) }
  body = extrude(base, 1)
}"#,
        "BevelBaseSlab",
    );
    let mitre = compile_and_verify(
        r#"partdown 2
part "MitreBevel" {
  sketch big on xy { g = gear(20, module: 2.0, cone: 45 deg, backlash: 0.10) }
  sketch small on xy(8) { g = gear(20, module: 1.2, cone: 45 deg, backlash: 0.06) }
  body = loft([big, small])
}"#,
        "MitreBevel",
    );
    let mm = mitre.model().measurements();
    assert_eq!(mm.solids, 1);
    assert_eq!(mitre.topology().voids, 0);
    // Exact frustum volume for uniform linear scaling s = 0.6 over h = 8:
    // V = (h / 3) * A_base * (1 + s + s^2).
    let base_area = base_slab.model().measurements().volume;
    let expected_vol = (8.0 / 3.0) * base_area * (1.0 + 0.6 + 0.36);
    assert!(
        (mm.volume - expected_vol).abs() / expected_vol < 1e-6,
        "mitre vol={} expected={expected_vol}",
        mm.volume
    );
    // Transverse tip radius at big end = r_p + m * cos(45 deg) = 20 + sqrt(2) ~= 21.4142 mm.
    let expected_tip = 20.0 + 2.0 * (PI / 4.0).cos();
    assert!(
        (expected_tip - 0.1..=expected_tip + 1e-6).contains(&mm.bbox_max[0]),
        "mitre bbox_max={:?} expected_tip={expected_tip}",
        mm.bbox_max
    );

    // 3. Combined `cone: 30 deg` + `shift: 0.25` bevel gear loft.
    let shifted_bevel = compile_and_verify(
        r#"partdown 2
part "ShiftedBevel30" {
  sketch big on xy { g = gear(16, module: 2.0, cone: 30 deg, shift: 0.25, backlash: 0.08) }
  sketch small on xy(10) { g = gear(16, module: 1.2, cone: 30 deg, shift: 0.25, backlash: 0.048) }
  body = loft([big, small])
}"#,
        "ShiftedBevel30",
    );
    assert_eq!(shifted_bevel.model().measurements().solids, 1);

    // 4. Invalid cone angles rejected cleanly.
    for bad in [
        "gear(24, module: 2, cone: -5 deg)",
        "gear(24, module: 2, cone: 90 deg)",
        "gear(24, module: 2, cone: 120 deg)",
    ] {
        let src = format!(
            r#"partdown 2 part "BadCone" {{ sketch s on xy {{ g = {bad} }} body = extrude(s, 3) }}"#
        );
        let msg = compile_err(&src);
        assert!(
            msg.contains("invalid gear cone angle"),
            "for `{bad}`, got `{msg}`"
        );
    }
}

#[test]
fn nonlinear_spline_path_booleans_transforms_offsets_rounds_and_strokes() {
    // 1. Standalone nonlinear spline path keeps exact B_SPLINE_CURVE_WITH_KNOTS STEP fast path.
    let standalone = compile_and_verify(
        r#"partdown 2
part "StandaloneSpline" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
  }
  body = extrude(s, 5)
}"#,
        "StandaloneSpline",
    );
    let standalone_step = standalone.export_step().unwrap();
    assert!(
        standalone_step.contains("B_SPLINE_CURVE_WITH_KNOTS"),
        "standalone nonlinear spline outline must retain exact B-spline STEP curve"
    );
    let base_vol = standalone.model().measurements().volume;

    // 2. 2D Booleans (`-`, `+`, `&`) on nonlinear spline path match analytic volume closely.
    let sub_hole = compile_and_verify(
        r#"partdown 2
part "SplineMinusCircle" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = p - circle(d: 4, center: [7, 5])
  }
  body = extrude(s, 5)
}"#,
        "SplineMinusCircle",
    );
    let expected_sub = base_vol - 5.0 * PI * 4.0;
    assert!(
        (sub_hole.model().measurements().volume - expected_sub).abs() / expected_sub < 5e-4,
        "vol={} expected={expected_sub}",
        sub_hole.model().measurements().volume
    );
    assert_eq!(sub_hole.topology().genus, 1);

    let union_rect = compile_and_verify(
        r#"partdown 2
part "SplinePlusRect" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = p + rect(6, 4, center: [7, -2])
  }
  body = extrude(s, 5)
}"#,
        "SplinePlusRect",
    );
    let expected_add = base_vol + 5.0 * 24.0;
    assert!(
        (union_rect.model().measurements().volume - expected_add).abs() / expected_add < 5e-4,
        "vol={} expected={expected_add}",
        union_rect.model().measurements().volume
    );

    let intersect_half = compile_and_verify(
        r#"partdown 2
part "SplineAndRect" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = p & rect(7, 20, center: [3.5, 6])
  }
  body = extrude(s, 5)
}"#,
        "SplineAndRect",
    );
    assert!(
        (intersect_half.model().measurements().volume - base_vol * 0.5).abs() / (base_vol * 0.5)
            < 5e-4
    );

    // 3. Transforms (`move`, `turn`, `mirror`, `spin`, `repeat`).
    let moved = compile_and_verify(
        r#"partdown 2
part "SplineMoved" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = move(p, by: [5, -3])
  }
  body = extrude(s, 5)
}"#,
        "SplineMoved",
    );
    let c0 = standalone.model().measurements().centroid;
    let c1 = moved.model().measurements().centroid;
    assert!((c1[0] - (c0[0] + 5.0)).abs() < 1e-2);
    assert!((c1[1] - (c0[1] - 3.0)).abs() < 1e-2);

    let turned = compile_and_verify(
        r#"partdown 2
part "SplineTurned" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = turn(p, 45 deg)
  }
  body = extrude(s, 5)
}"#,
        "SplineTurned",
    );
    assert!((turned.model().measurements().volume - base_vol).abs() / base_vol < 5e-4);

    let mirrored = compile_and_verify(
        r#"partdown 2
part "SplineMirrored" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = mirror(p, across: y)
  }
  body = extrude(s, 5)
}"#,
        "SplineMirrored",
    );
    assert!((mirrored.model().measurements().centroid[0] + c0[0]).abs() < 1e-2);

    let spun = compile_and_verify(
        r#"partdown 2
part "SplineSpun" {
  sketch s on xy {
    lobe = path(
      [4, -2],
      line([12, -2]),
      spline([[15, 0], [12, 2]]),
      line([4, 2]),
      line([4, -2])
    )
    out = spin(lobe, count: 3) + circle(d: 10)
  }
  body = extrude(s, 4)
}"#,
        "SplineSpun",
    );
    assert_eq!(spun.model().measurements().solids, 1);

    let repeated = compile_and_verify(
        r#"partdown 2
part "SplineRepeated" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = repeat(p, at: grid(center: [0, 0], count: [2, 1], step: [30, 10]))
  }
  body = extrude(s, 5)
}"#,
        "SplineRepeated",
    );
    assert_eq!(repeated.model().measurements().solids, 2);
    assert!(
        (repeated.model().measurements().volume - 2.0 * base_vol).abs() / (2.0 * base_vol) < 5e-4
    );

    // 4. Positive/negative `offset(...)` and `round(...)` on nonlinear spline path.
    let expanded = compile_and_verify(
        r#"partdown 2
part "SplineOffsetPos" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = offset(p, 1.5)
  }
  body = extrude(s, 5)
}"#,
        "SplineOffsetPos",
    );
    assert!(expanded.model().measurements().volume > base_vol * 1.2);

    let inset = compile_and_verify(
        r#"partdown 2
part "SplineOffsetNeg" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]]),
      line([0, 0])
    )
    out = offset(p, -1.0)
  }
  body = extrude(s, 5)
}"#,
        "SplineOffsetNeg",
    );
    assert!(inset.model().measurements().volume < base_vol * 0.85);

    // `round(...)` skips smooth interior spline chords and fillets the sharp corners cleanly.
    let smooth_unrounded = compile_and_verify(
        r#"partdown 2
part "SplineSmoothUnrounded" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]], smooth: both),
      line([0, 0])
    )
  }
  body = extrude(s, 5)
}"#,
        "SplineSmoothUnrounded",
    );
    let rounded = compile_and_verify(
        r#"partdown 2
part "SplineRounded" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([14, 0]),
      line([14, 8]),
      spline([[10, 12], [4, 12], [0, 8]], smooth: both),
      line([0, 0])
    )
    out = round(p, 1.5)
  }
  body = extrude(s, 5)
}"#,
        "SplineRounded",
    );
    assert_eq!(rounded.model().measurements().solids, 1);
    let smooth_vol = smooth_unrounded.model().measurements().volume;
    let rounded_vol = rounded.model().measurements().volume;
    // Two 90-degree bottom corners rounded at r = 1.5 remove 5 * 2 * (1 - pi/4) * 1.5^2 mm^3.
    let expected_removed = 5.0 * 2.0 * (1.0 - PI / 4.0) * 1.5 * 1.5;
    let actual_removed = smooth_vol - rounded_vol;
    assert!(
        (actual_removed - expected_removed).abs() < 0.25,
        "expected ~{expected_removed} mm^3 removed by two R1.5 corners, got {actual_removed}"
    );

    // 5. Stroked nonlinear spline paths (open, mixed with smooth: start + arc, closed, and combined).
    let open_stroke = compile_and_verify(
        r#"partdown 2
part "SplineOpenStroke" {
  sketch s on xy {
    rib = stroke([0, 0], spline([[6, 5], [12, 0], [18, -4]]), width: 2)
  }
  body = extrude(s, 4)
}"#,
        "SplineOpenStroke",
    );
    assert_eq!(open_stroke.model().measurements().solids, 1);
    // Curve length is > straight chord (sqrt(18^2 + 4^2) ~= 18.44), width 2, depth 4 => vol > 147.
    assert!(open_stroke.model().measurements().volume > 150.0);

    let mixed_stroke = compile_and_verify(
        r#"partdown 2
part "SplineMixedStroke" {
  sketch s on xy {
    rib = stroke(
      [0, 0],
      line([6, 0]),
      spline([[12, 4], [18, 0]], smooth: start),
      arc([22, 4], radius: 4, way: ccw),
      width: 2
    )
  }
  body = extrude(s, 3)
}"#,
        "SplineMixedStroke",
    );
    assert_eq!(mixed_stroke.model().measurements().solids, 1);

    let closed_stroke = compile_and_verify(
        r#"partdown 2
part "SplineClosedStroke" {
  sketch s on xy {
    ring = stroke([0, 0], spline([[10, 0], [10, 10], [0, 10], [0, 0]]), width: 2)
  }
  body = extrude(s, 3)
}"#,
        "SplineClosedStroke",
    );
    assert_eq!(closed_stroke.model().measurements().solids, 1);
    assert_eq!(closed_stroke.topology().genus, 1);

    let combined_stroke = compile_and_verify(
        r#"partdown 2
part "SplineStrokePlusPad" {
  sketch s on xy {
    out = stroke([0, 0], spline([[6, 5], [12, 0]]), width: 2) + rect(4, 4, center: [0, 0])
  }
  body = extrude(s, 4)
}"#,
        "SplineStrokePlusPad",
    );
    assert_eq!(combined_stroke.model().measurements().solids, 1);

    // Closed mixed `line + arc + spline` stroke uses cyclic offset-loop subtraction (genus 1 ring).
    let closed_mixed_stroke = compile_and_verify(
        r#"partdown 2
part "ClosedMixedSplineStroke" {
  sketch s on xy {
    ring = stroke(
      [0, 0],
      line([14, 0]),
      arc([18, 4], radius: 4, way: ccw),
      spline([[16, 10], [8, 12], [0, 8]]),
      line([0, 0]),
      width: 2
    )
  }
  body = extrude(s, 4)
}"#,
        "ClosedMixedSplineStroke",
    );
    assert_eq!(closed_mixed_stroke.model().measurements().solids, 1);
    assert_eq!(closed_mixed_stroke.topology().genus, 1);

    // 6. Periodic `spline([[...]])` / `spline(plot(...))` in non-standalone 2D Booleans,
    //    transforms, positive/negative `offset(...)`, and `round(...)`, while standalone retains B-splines.
    let standalone_periodic = compile_and_verify(
        r#"partdown 2
part "StandalonePeriodicSpline" {
  sketch s on xy {
    p = spline([[10, 0], [0, 10], [-10, 0], [0, -10]])
  }
  body = extrude(s, 5)
}"#,
        "StandalonePeriodicSpline",
    );
    assert!(
        standalone_periodic
            .export_step()
            .unwrap()
            .contains("B_SPLINE_CURVE_WITH_KNOTS"),
        "standalone periodic spline must retain exact B-spline STEP curves"
    );
    let periodic_vol = standalone_periodic.model().measurements().volume;

    let periodic_bool = compile_and_verify(
        r#"partdown 2
part "PeriodicSplineMinusBore" {
  sketch s on xy {
    outer = spline(plot(a, from: 0, to: 330, count: 12, at: [10 * cos(a * 1 deg), 10 * sin(a * 1 deg)]))
    out = outer - circle(r: 3)
  }
  body = extrude(s, 5)
}"#,
        "PeriodicSplineMinusBore",
    );
    let expected_annulus = 5.0 * PI * (100.0 - 9.0);
    assert!(
        (periodic_bool.model().measurements().volume - expected_annulus).abs() / expected_annulus
            < 1e-3,
        "vol={} expected={expected_annulus}",
        periodic_bool.model().measurements().volume
    );
    assert_eq!(periodic_bool.topology().genus, 1);

    let periodic_xform = compile_and_verify(
        r#"partdown 2
part "PeriodicSplineMovedTurned" {
  sketch s on xy {
    raw = spline([[10, 0], [0, 10], [-10, 0], [0, -10]])
    out = move(turn(raw, 25 deg), by: [6, -4])
  }
  body = extrude(s, 5)
}"#,
        "PeriodicSplineMovedTurned",
    );
    assert!(
        (periodic_xform.model().measurements().volume - periodic_vol).abs() / periodic_vol < 1e-3
    );
    let pc = periodic_xform.model().measurements().centroid;
    assert!((pc[0] - 6.0).abs() < 1e-2);
    assert!((pc[1] + 4.0).abs() < 1e-2);

    let periodic_offset_pos = compile_and_verify(
        r#"partdown 2
part "PeriodicSplineOffsetPos" {
  sketch s on xy {
    raw = spline([[10, 0], [0, 10], [-10, 0], [0, -10]])
    out = offset(raw, 2)
  }
  body = extrude(s, 5)
}"#,
        "PeriodicSplineOffsetPos",
    );
    assert!(periodic_offset_pos.model().measurements().volume > periodic_vol * 1.35);

    let periodic_offset_neg = compile_and_verify(
        r#"partdown 2
part "PeriodicSplineOffsetNeg" {
  sketch s on xy {
    raw = spline([[10, 0], [0, 10], [-10, 0], [0, -10]])
    out = offset(raw, -2)
  }
  body = extrude(s, 5)
}"#,
        "PeriodicSplineOffsetNeg",
    );
    assert!(periodic_offset_neg.model().measurements().volume < periodic_vol * 0.7);

    // `round(...)` on a smooth periodic spline skips both C^2 seams without failing.
    let periodic_rounded = compile_and_verify(
        r#"partdown 2
part "PeriodicSplineRounded" {
  sketch s on xy {
    raw = spline([[10, 0], [0, 10], [-10, 0], [0, -10]])
    out = round(raw, 1.5)
  }
  body = extrude(s, 5)
}"#,
        "PeriodicSplineRounded",
    );
    assert!(
        (periodic_rounded.model().measurements().volume - periodic_vol).abs() / periodic_vol < 1e-3
    );

    // 7. Invalid spline paths and invalid periodic splines still return clear diagnostics.
    let bad_periodic_repeat = compile_err(
        r#"partdown 2
part "BadPeriodicRepeat" {
  sketch s on xy {
    out = spline([[10, 0], [0, 10], [-10, 0], [10, 0]]) - circle(r: 2)
  }
  body = extrude(s, 3)
}"#,
    );
    assert!(
        bad_periodic_repeat.contains("must not repeat its first point"),
        "got: {bad_periodic_repeat}"
    );
    let bad_open_smooth = compile_err(
        r#"partdown 2
part "BadOpenSmoothStroke" {
  sketch s on xy {
    rib = stroke([0, 0], spline([[6, 5], [12, 0]], smooth: start), width: 2)
  }
  body = extrude(s, 3)
}"#,
    );
    assert!(
        bad_open_smooth.contains("smooth endpoint needs a line or arc neighbour"),
        "got: {bad_open_smooth}"
    );

    let self_intersecting = compile_err(
        r#"partdown 2
part "SelfIntersectingSpline" {
  sketch s on xy {
    p = path([0, 0], spline([[10, 10], [10, 0], [0, 10]]), line([0, 0]))
    out = p - circle(d: 1, center: [5, 2])
  }
  body = extrude(s, 3)
}"#,
    );
    assert!(!self_intersecting.is_empty());

    let single_loop = compile_err(
        r#"partdown 2
part "SingleSplineLoopCombined" {
  sketch s on xy {
    p = path([0, 0], spline([[6, 6], [12, 0], [0, 0]]))
    out = p - circle(d: 2, center: [6, 2])
  }
  body = extrude(s, 3)
}"#,
    );
    assert!(
        single_loop.contains("single-spline loop"),
        "got: {single_loop}"
    );
}

#[test]
fn rounded_spline_stroke_skips_interior_chords_and_rolls_butt_caps() {
    let unrounded = compile_and_verify(
        r#"partdown 2
part "SplineStrokePlain" {
  sketch s on xy {
    rib = stroke([0, 0], spline([[6, 2], [12, 0]]), width: 2)
  }
  body = extrude(s, 3)
}"#,
        "SplineStrokePlain",
    );
    let rounded = compile_and_verify(
        r#"partdown 2
part "SplineStrokeRounded" {
  sketch s on xy {
    rib = round(stroke([0, 0], spline([[6, 2], [12, 0]]), width: 2), 0.5)
  }
  body = extrude(s, 3)
}"#,
        "SplineStrokeRounded",
    );
    // Four 90-degree butt-cap corners rounded by R0.5 remove ~4 * (1 - pi/4) * 0.5^2 * 3 ≈ 0.644 mm^3.
    let dv = unrounded.model().measurements().volume - rounded.model().measurements().volume;
    let expected = 3.0 * 4.0 * (1.0 - PI / 4.0) * 0.5 * 0.5;
    assert!(
        (dv - expected).abs() < 0.08,
        "expected ~{expected} mm^3 removed by four R0.5 butt-cap rounds, got {dv}"
    );

    // Radius exceeding half the stroke width (`2 * 1.2 > 2.0`) must still fail with E_MODEL.
    let too_wide = compile_err(
        r#"partdown 2
part "SplineStrokeOverRounded" {
  sketch s on xy {
    rib = round(stroke([0, 0], spline([[6, 2], [12, 0]]), width: 2), 1.2)
  }
  body = extrude(s, 3)
}"#,
    );
    assert!(
        too_wide.contains("does not fit"),
        "expected `does not fit` error, got: {too_wide}"
    );
}
