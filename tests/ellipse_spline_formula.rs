use partup::{AuditOptions, AuditSeverity, compile, parse};
use std::f64::consts::PI;

fn compile_and_audit(src: &str) -> partup::Compiled {
    let part = parse(src).unwrap_or_else(|e| panic!("parse failed: {e}\n{src}"));
    let compiled = compile(&part, &Default::default())
        .unwrap_or_else(|e| panic!("compile failed: {e}\n{src}"));
    let step = compiled
        .export_step()
        .unwrap_or_else(|e| panic!("export failed: {e}\n{src}"));
    let read = springrep::step::read(step.as_bytes(), "test")
        .unwrap_or_else(|e| panic!("STEP readback failed: {e}"));
    assert!(
        read.rejected.is_empty(),
        "STEP readback rejected entities: {:?}",
        read.rejected
    );
    assert!(
        springrep::check::check(&read.brep).is_empty(),
        "B-rep check failed after STEP roundtrip"
    );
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
        "audit failed: solid_valid={} errors={errors:?}",
        audit.solid_valid
    );
    compiled
}

#[test]
fn ellipse_2d_booleans_extruded_and_revolved_pass_strict_audit() {
    // 1. Exact elliptical dome quadrant revolved around its center axis x = 4.5.
    //    Half-ellipsoid volume = (2/3) * pi * a^2 * b = (2/3) * pi * 20^2 * 8.
    let dome_rev = compile_and_audit(
        r#"partdown 2
part "EllipticalDome" {
  sketch prof on xz {
    dome = ellipse(40, 16, center: [4.5, 40]) & rect(20, 8, center: [14.5, 44])
  }
  body = revolve(prof, axis: y, at: 4.5)
}"#,
    );
    let expected_dome = (2.0 / 3.0) * PI * 20.0 * 20.0 * 8.0;
    let m = dome_rev.model().measurements();
    assert_eq!(m.solids, 1);
    assert!(
        (m.volume - expected_dome).abs() / expected_dome < 1e-6,
        "vol={} expected={expected_dome}",
        m.volume
    );

    // 2. Chained `(ellipse & rect) + rect` revolved into a domed cylinder.
    let domed_cyl = compile_and_audit(
        r#"partdown 2
part "DomedCylinder" {
  sketch prof on xz {
    dome = ellipse(40, 16, center: [0, 40]) & rect(20, 8, center: [10, 44])
    skirt = rect(20, 40, center: [10, 20])
    out = dome + skirt
  }
  body = revolve(prof, axis: y)
}"#,
    );
    let expected_dc = PI * 20.0 * 20.0 * 40.0 + expected_dome;
    let m = domed_cyl.model().measurements();
    assert_eq!(m.solids, 1);
    assert!(
        (m.volume - expected_dc).abs() / expected_dc < 1e-4,
        "vol={} expected={expected_dc}",
        m.volume
    );

    // 3. Subtracting a rectangle from an ellipse (`ellipse - rect`) extruded -> half-ellipse.
    let half_ell = compile_and_audit(
        r#"partdown 2
part "HalfEllipse" {
  sketch s on xy {
    out = ellipse(30, 16) - rect(30, 8, center: [0, -4])
  }
  body = extrude(s, 5)
}"#,
    );
    let expected_half = 5.0 * 0.5 * PI * 15.0 * 8.0;
    let m = half_ell.model().measurements();
    assert_eq!(m.solids, 1);
    assert!(
        (m.volume - expected_half).abs() / expected_half < 1e-4,
        "vol={} expected={expected_half}",
        m.volume
    );

    // 4. Ellipse combined with circle (`ellipse - circle`), and transformed ellipse (`turn(ellipse) + rect`).
    let ell_bore = compile_and_audit(
        r#"partdown 2
part "EllipseWithBore" {
  sketch s on xy {
    out = ellipse(24, 14) - circle(d: 8)
  }
  body = extrude(s, 4)
}"#,
    );
    let expected_bore = 4.0 * (PI * 12.0 * 7.0 - PI * 4.0 * 4.0);
    assert!((ell_bore.model().measurements().volume - expected_bore).abs() / expected_bore < 1e-4);

    let rot_union = compile_and_audit(
        r#"partdown 2
part "RotatedEllipseUnion" {
  sketch s on xy {
    out = turn(ellipse(20, 10), 30 deg) + rect(10, 10)
  }
  body = extrude(s, 3)
}"#,
    );
    assert_eq!(rot_union.model().measurements().solids, 1);
    assert!(rot_union.model().measurements().volume > 3.0 * PI * 10.0 * 5.0);

    // 5. Hollow elliptical dome shell via `(ellipse & rect) - (ellipse & rect)` revolved.
    let hollow_dome = compile_and_audit(
        r#"partdown 2
part "HollowEllipticalDome" {
  sketch prof on xz {
    outer = ellipse(40, 16) & rect(20, 8, center: [10, 4])
    inner = ellipse(34, 10) & rect(17, 5, center: [8.5, 2.5])
    wall = outer - inner
  }
  body = revolve(prof, axis: y)
}"#,
    );
    let expected_hollow = (2.0 / 3.0) * PI * (20.0 * 20.0 * 8.0 - 17.0 * 17.0 * 5.0);
    let m = hollow_dome.model().measurements();
    assert_eq!(m.solids, 1);
    assert!(
        (m.volume - expected_hollow).abs() / expected_hollow < 1e-4,
        "vol={} expected={expected_hollow}",
        m.volume
    );
}

#[test]
fn mixed_arc_and_spline_path_revolved_and_boolean_combined() {
    // 1. Standalone closed path mixing line, arc, and spline revolved off-axis (annular body).
    let rev_ring = compile_and_audit(
        r#"partdown 2
part "RevolvedMixedPath" {
  sketch prof on xz {
    p = path(
      [5, 0],
      line([12, 0]),
      arc([14, 2], radius: 2, way: ccw),
      spline([[14, 5], [11, 8], [5, 10]]),
      line([5, 0])
    )
  }
  body = revolve(prof, axis: y)
}"#,
    );
    assert_eq!(rev_ring.model().measurements().solids, 1);
    let step = rev_ring.export_step().unwrap();
    assert!(step.contains("TOROIDAL_SURFACE(") || step.contains("SURFACE_OF_REVOLUTION("));

    // 2. Standalone closed path mixing line, arc, and spline touching revolution axis x = 0.
    let rev_solid = compile_and_audit(
        r#"partdown 2
part "RevolvedAxisMixedPath" {
  sketch prof on xz {
    p = path(
      [0, 0],
      line([10, 0]),
      arc([12, 2], center: [10, 2], way: ccw),
      spline([[12, 6], [8, 10], [0, 12]]),
      line([0, 0])
    )
  }
  body = revolve(prof, axis: y)
}"#,
    );
    assert_eq!(rev_solid.model().measurements().solids, 1);
    assert!(rev_solid.model().measurements().volume > 1000.0);

    // 3. Mixed line + arc + spline path combined in a 2D Boolean (`path - circle`) and extruded.
    let bool_ext = compile_and_audit(
        r#"partdown 2
part "BooleanMixedPath" {
  sketch s on xy {
    outer = path(
      [0, 0],
      line([14, 0]),
      arc([16, 2], radius: 2, way: ccw),
      spline([[16, 6], [12, 10], [0, 10]]),
      line([0, 0])
    )
    out = outer - circle(d: 4, center: [7, 5])
  }
  body = extrude(s, 6)
}"#,
    );
    assert_eq!(bool_ext.model().measurements().solids, 1);
    assert_eq!(bool_ext.topology().genus, 1);

    // 4. Transformed (`move`) mixed line + arc + spline path revolved about y.
    let moved_rev = compile_and_audit(
        r#"partdown 2
part "MovedMixedPathRevolve" {
  sketch prof on xz {
    raw = path(
      [0, 0],
      line([8, 0]),
      arc([10, 2], radius: 2, way: ccw),
      spline([[10, 5], [7, 8], [0, 8]]),
      line([0, 0])
    )
    shifted = move(raw, by: [4, 0])
  }
  body = revolve(prof, axis: y)
}"#,
    );
    assert_eq!(moved_rev.model().measurements().solids, 1);
    assert_eq!(moved_rev.topology().genus, 1);
}

#[test]
fn standard_math_functions_in_scalar_and_profile_formulas() {
    // Scalar formulas with sqrt, sin, cos, tan, abs, min, max (variadic), pi, round, floor,
    // composed inside profile formulas (including ellipse Booleans).
    let compiled = compile_and_audit(
        r#"partdown 2
part "FormulaMath" {
  let hyp = formula(a, b, is: sqrt(a * a + b * b))
  let rounded = formula(x, is: round(x) + 1)
  let trig_w = formula(ang, is: abs(cos(ang)) * 10 + sin(ang) * 10 + tan(45 deg) * 2)
  let clamped = formula(a, b, c, is: max(min(a, b, c), floor(pi)))
  let pad = formula(w, h, ang, is: rect(hyp(w, h), trig_w(ang)) - circle(r: clamped(w, h, 4)))
  sketch s on xy {
    out = pad(6, 8, 60 deg)
  }
  body = extrude(s, rounded(4.2))
}"#,
    );
    // hyp(6, 8) = 10; trig_w(60 deg) = 5 + 5*sqrt(3) + 2 = 7 + 5*sqrt(3);
    // clamped(6, 8, 4) = max(4, 3) = 4; rounded(4.2) = 5.
    let w = 10.0;
    let h = 7.0 + 5.0 * 3.0_f64.sqrt();
    let expected_vol = 5.0 * (w * h - PI * 4.0 * 4.0);
    let m = compiled.model().measurements();
    assert_eq!(m.solids, 1);
    assert!(
        (m.volume - expected_vol).abs() < 1e-6,
        "vol={} expected={expected_vol}",
        m.volume
    );

    // Profile formula returning an ellipse Boolean works cleanly.
    let formula_ell = compile_and_audit(
        r#"partdown 2
part "FormulaEllipse" {
  let dome_sec = formula(a, b, is: ellipse(2 * a, 2 * b) & rect(a, b, center: [a / 2, b / 2]))
  sketch s on xy {
    out = dome_sec(12, 8) + rect(12, 6, center: [6, -3])
  }
  body = extrude(s, 4)
}"#,
    );
    let expected_fe = 4.0 * (0.25 * PI * 12.0 * 8.0 + 12.0 * 6.0);
    assert!((formula_ell.model().measurements().volume - expected_fe).abs() / expected_fe < 1e-4);

    // Profile `round(shape, r)` inside `formula(...)` still parses as profile rounding (not scalar round).
    let round_prof = compile_and_audit(
        r#"partdown 2
part "FormulaRoundProfile" {
  let pill = formula(w, h, r, is: round(rect(w, h), r))
  sketch s on xy { out = pill(20, 10, 2) }
  body = extrude(s, 4)
}"#,
    );
    let expected_pill = 4.0 * (200.0 - (4.0 - PI) * 4.0);
    assert!((round_prof.model().measurements().volume - expected_pill).abs() < 1e-6);

    // Syntax error inside `formula(x, is: sqrt(...` reports a syntax error, not `unsupported profile sqrt`.
    let bad = parse(
        r#"partdown 2
part "BadSqrt" {
  let f = formula(x, is: sqrt(x + ))
  sketch s on xy { a = rect(10, 10) }
  b = extrude(s, 2)
}"#,
    )
    .unwrap_err();
    assert!(
        !bad.message().contains("unsupported profile sqrt"),
        "unexpected misleading error: {bad}"
    );
}

#[test]
fn review_regressions_scurve_multi_profile_named_sides_and_formula_edge_cases() {
    // B1: Symmetric S-curve inflection spline inside a Boolean must NOT collapse to a chord.
    // Top boundary runs along y = 10; bottom S-curve runs (0,0) -> (10,5) -> (20,-5) -> (30,0).
    // Its bounding box min y must dip well below -2 mm (exact chord would stop at y = 0).
    let scurve = compile_and_audit(
        r#"partdown 2
part "SCurveBool" {
  sketch s on xy {
    wave = path([0, 0], spline([[10, 5], [20, -5], [30, 0]]), line([30, 10]), line([0, 10]))
    out = wave - circle(d: 3, center: [15, 5])
  }
  body = extrude(s, 4)
}"#,
    );
    let m = scurve.model().measurements();
    assert!(
        m.bbox_min[1] < -4.0,
        "S-curve collapsed toward straight chord! bbox_min={:?}",
        m.bbox_min
    );

    // B2: Unreferenced sibling profiles alongside an ellipse must NOT be silently dropped.
    let two_disjoint = compile_and_audit(
        r#"partdown 2
part "TwoIndependent" {
  sketch s on xy {
    a = rect(10, 10, center: [-15, 0])
    b = ellipse(20, 10, center: [15, 0])
  }
  body = extrude(s, 4)
}"#,
    );
    let m = two_disjoint.model().measurements();
    assert_eq!(m.solids, 2);
    let expected = 4.0 * (100.0 + PI * 10.0 * 5.0);
    assert!(
        (m.volume - expected).abs() / expected < 1e-4,
        "vol={} expected={expected}",
        m.volume
    );

    // B3: `named_sides` on a Boolean-combined mixed arc+spline path preserves step indices AFTER
    // the spline step (`seg[3]` is the closing line from [0, 10] to [0, 0], NOT a spline chord).
    let named_after_spline = compile_and_audit(
        r#"partdown 2
part "NamedAfterSpline" {
  sketch s on xy {
    outer = path(
      [0, 0],
      line([14, 0]),
      arc([16, 2], radius: 2, way: ccw),
      spline([[16, 6], [12, 10], [0, 10]]),
      line([0, 0])
    )
    out = outer - circle(d: 4, center: [7, 5])
  }
  body = extrude(s, 6)
  ch = chamfer(edges(body.end, body.side(outer.seg[3])), 1)
}"#,
    );
    // Chamfering the 10 mm straight closing edge along x = 0 removes 0.5 * 1 * 1 * 10 = 5 mm^3.
    let unchamfered = compile_and_audit(
        r#"partdown 2
part "Unchamfered" {
  sketch s on xy {
    outer = path(
      [0, 0],
      line([14, 0]),
      arc([16, 2], radius: 2, way: ccw),
      spline([[16, 6], [12, 10], [0, 10]]),
      line([0, 0])
    )
    out = outer - circle(d: 4, center: [7, 5])
  }
  body = extrude(s, 6)
}"#,
    );
    let removed = unchamfered.model().measurements().volume
        - named_after_spline.model().measurements().volume;
    // Chamfering the 10 mm straight closing edge along x = 0 removes ~5.0 mm^3 (plus a tiny
    // corner wedge where the arriving spline meets x = 0 at an obtuse angle), never a tiny spline chord.
    assert!(
        (4.8..5.3).contains(&removed),
        "expected chamfer on 10 mm step-3 straight wall (~5 mm^3), got {removed}"
    );

    // B4: User profile formula named `floor` must NOT be shadowed by scalar math `floor(...)`.
    let floor_formula = compile_and_audit(
        r#"partdown 2
part "FloorFormula" {
  let floor = formula(w, is: rect(w, 10))
  let base = formula(w, is: floor(w) + circle(d: 4, center: [w / 2, 0]))
  sketch s on xy { out = base(20) }
  body = extrude(s, 3)
}"#,
    );
    let expected_fl = 3.0 * (200.0 + 0.5 * PI * 4.0);
    assert!((floor_formula.model().measurements().volume - expected_fl).abs() < 1e-5);

    // M1 & L1: Extreme aspect ratio (100:1), vertical major axis, circle-degenerate ellipse,
    // mirrored ellipse, and overlapping spun ellipses.
    let extreme = compile_and_audit(
        r#"partdown 2
part "ExtremeAspect" {
  sketch s on xy {
    out = ellipse(200, 2) - rect(10, 4, center: [0, 0])
  }
  body = extrude(s, 2)
}"#,
    );
    assert_eq!(extreme.model().measurements().solids, 2);

    let vertical_and_circle = compile_and_audit(
        r#"partdown 2
part "VerticalAndCircle" {
  sketch s on xy {
    out = (ellipse(10, 24) + ellipse(10, 10, center: [6, 0])) - rect(4, 4)
  }
  body = extrude(s, 3)
}"#,
    );
    assert_eq!(vertical_and_circle.model().measurements().solids, 1);

    let mirrored = compile_and_audit(
        r#"partdown 2
part "MirroredEllipse" {
  sketch s on xy {
    out = mirror(ellipse(20, 10, center: [6, 0]), across: y)
  }
  body = extrude(s, 2)
}"#,
    );
    assert!((mirrored.model().measurements().centroid[0] + 6.0).abs() < 1e-4);

    let spun_overlap = compile_and_audit(
        r#"partdown 2
part "SpunOverlap" {
  sketch s on xy {
    out = spin(ellipse(20, 8), count: 3)
  }
  body = extrude(s, 2)
}"#,
    );
    assert_eq!(spun_overlap.model().measurements().solids, 1);

    // M2: Parameter named `round`, compound profile `round(rect(...), 2) + rect(...)`,
    // `round(x) + round(y)`, `(round(x) + 1)`, `pi * x`, and `atan2`/`asin`/`acos`/`atan`.
    let round_edges = compile_and_audit(
        r#"partdown 2
part "RoundAndTrigFormulas" {
  let inc = formula(round, is: round + 1)
  let sum_r = formula(x, y, is: round(x) + round(y))
  let parens = formula(x, is: (round(x) + 1))
  let scale_pi = formula(x, is: pi * x)
  let trig_inv = formula(x, is: atan2(1, 1) + asin(0.5) + acos(0.5) + atan(1))
  let combo = formula(w, is: round(rect(w, 10), 2) + rect(4, 14))
  sketch s on xy {
    out = combo(inc(19))
  }
  body = extrude(s, (sum_r(1.2, 1.8) + parens(0.8) + scale_pi(0) + trig_inv(0) / 180 deg) * 1 mm)
}"#,
    );
    // inc(19)=20; sum_r(1.2,1.8)=3; parens(0.8)=2; trig_inv=(45+30+60+45)deg/180deg=1 -> h=6.
    assert!((round_edges.model().measurements().dimensions[2] - 6.0).abs() < 1e-6);

    // M3: Inline `offset(ellipse(10, 6), -2)` routes through exact `InsetEllipse` and rejects `-2`
    // exceeding curvature radius b^2/a = 1.8, while `-0.5` succeeds with exact analytic volume.
    let bad_inline_offset = parse(
        r#"partdown 2
part "BadInlineOffset" {
  sketch s on xy { rim = offset(ellipse(10, 6), -2) }
  body = extrude(s, 2)
}"#,
    )
    .unwrap();
    assert!(compile(&bad_inline_offset, &Default::default()).is_err());

    let ok_inline_offset = compile_and_audit(
        r#"partdown 2
part "OkInlineOffset" {
  sketch s on xy { rim = offset(ellipse(10, 6), -0.5) }
  body = extrude(s, 2)
}"#,
    );
    assert_eq!(ok_inline_offset.model().measurements().solids, 1);

    // Standalone mixed arc+spline extrusion preserves exact B_SPLINE_CURVE (not flattened).
    let standalone_mixed = compile_and_audit(
        r#"partdown 3
part "V3MultiSpanMixed" {
  sketch s on xy {
    p = path(
      [0, 0],
      line([10, 0]),
      arc([12, 2], center: [10, 2], way: ccw),
      spline([[12, 5], [10, 8], [6, 10], [0, 10]], smooth: start),
      line([0, 0])
    )
  }
  body = extrude(s, 4)
}"#,
    );
    let step = standalone_mixed.export_step().unwrap();
    assert!(
        step.contains("B_SPLINE_CURVE"),
        "standalone mixed arc+spline path must preserve B_SPLINE_CURVE"
    );

    // 3-arg `min` rejects incompatible dimensions and 1-arg `min` is rejected.
    for bad_src in [
        r#"partdown 2
part "BadMinDim" {
  let f = formula(a, b, c, is: min(a, b, c))
  sketch s on xy { a = rect(f(10 mm, 5 deg, 2 mm), 10) }
  b = extrude(s, 2)
}"#,
        r#"partdown 2
part "BadMinArity" {
  let f = formula(a, is: min(a))
  sketch s on xy { a = rect(f(10), 10) }
  b = extrude(s, 2)
}"#,
    ] {
        let p = parse(bad_src).unwrap();
        assert!(
            compile(&p, &Default::default()).is_err(),
            "expected err for {bad_src}"
        );
    }
}
