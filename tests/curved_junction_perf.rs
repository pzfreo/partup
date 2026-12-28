use partup::{
    AuditOptions, CompileOptions, IncrementalCache, RenderOptions, RenderView, compile, parse,
    verify_step_roundtrip,
};
use std::path::Path;

#[test]
fn revolved_cap_swept_elliptical_handle_and_junction_fillets_roundtrip() {
    let mut pts = Vec::new();
    for i in 0..9 {
        let ang = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (i as f64) / 8.0;
        let y = 22.0 + 17.0 * ang.cos();
        let z = 20.5 + 17.0 * ang.sin();
        pts.push(format!("[0, {y:.4}, {z:.4}]"));
    }
    let build_src = |junc_r: f64| {
        format!(
            r#"partdown 2
part "CurvedCap" {{
  sketch cap_prof on xz {{
    p = path(
      [21, 0],
      line([24.5, 0]),
      line([24.5, 41]),
      spline([[21.2, 45], [12.25, 47.5], [0, 48]]),
      line([0, 37]),
      line([18.413, 37]),
      line([21, 0])
    )
  }}
  cap = revolve(cap_prof, axis: y)
  inner_r = fillet(edges(near: [18.413, 0, 37]), 3)
  sketch hsec on place(origin: [0, 22, 3.5], z: [0, 1, 0], x: [0, 0, 1]) {{
    sec = ellipse(4, 10)
  }}
  handle = sweep(hsec, along: spline([{}]))
  junc = fillet(edges(cap, handle), {junc_r})
}}
"#,
            pts.join(", ")
        )
    };

    let mut cache = IncrementalCache::new();
    let ast1 = parse(&build_src(1.0)).unwrap();
    let compiled1 = cache
        .compile_at_report_with_options(
            &ast1,
            &Default::default(),
            Path::new("curved_cap.part"),
            CompileOptions::default(),
        )
        .unwrap();
    assert_eq!(cache.last_stats().total_steps, 4);
    assert_eq!(cache.last_stats().executed_steps, 4);

    let audit = compiled1.audit(&AuditOptions::default());
    assert!(
        audit.passed && audit.solid_valid,
        "audit failed: {:?}",
        audit.warnings
    );
    assert_eq!(audit.solids, 1);
    assert_eq!(audit.topology.genus, 1);

    let step = compiled1.export_step().unwrap();
    let (clean, rt_rep, _) = verify_step_roundtrip(step.as_bytes(), "CurvedCap").unwrap();
    assert!(
        clean && rt_rep.solid_valid,
        "roundtrip verify failed: {:?}",
        rt_rep.warnings
    );

    let png = compiled1
        .render_png_with(&RenderOptions {
            view: RenderView::Sheet,
            ..Default::default()
        })
        .unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
    assert!(png.len() > 2_000);

    // Downstream fillet radius edit must reuse cap + inner_r + handle (3 of 4 steps).
    let ast2 = parse(&build_src(0.8)).unwrap();
    let compiled2 = cache
        .compile_at_report_with_options(
            &ast2,
            &Default::default(),
            Path::new("curved_cap.part"),
            CompileOptions::default(),
        )
        .unwrap();
    let stats2 = cache.last_stats();
    assert_eq!(
        stats2.reused_steps, 3,
        "expected cap+inner_r+handle reuse: {stats2:?}"
    );
    assert_eq!(stats2.executed_steps, 1);
    let audit2 = compiled2.audit(&AuditOptions::default());
    assert!(
        audit2.passed && audit2.solid_valid,
        "edited fillet audit failed: {:?}",
        audit2.warnings
    );
    assert!(
        compiled2.model().measurements().volume < compiled1.model().measurements().volume,
        "smaller concave fillet radius should yield smaller added fillet volume"
    );
}

#[test]
fn along_path_elliptical_section_both_orientations() {
    // Exercise both +normal (`sign > 0`) and -normal (`sign < 0`) frame mappings
    // on an angled elliptical section swept along a polyline with circular bend.
    // Subtract an asymmetric quadrant probe box `(x in [0, 10], y in [0, 5], z in [0, 10])`
    // so flipping the rotation sign changes volume measurably (catching any missing
    // `*rotation = -*rotation` negation on `sign < 0`).
    let make_bar = |z_dir: &str, angle_deg: i32| {
        format!(
            r#"partdown 2
part "EllPath" {{
  sketch sec on place(origin: [0, 0, 0], z: {z_dir}, x: [0, 0, 1]) {{
    e = turn(ellipse(4, 10), {angle_deg} deg)
  }}
  bar = sweep(sec, along: [[0, 0, 0], [0, 22, 0], [0, 22, 34], [0, 0, 34]], bend: 17)
}}
"#
        )
    };
    let make_probed = |z_dir: &str, angle_deg: i32| {
        format!(
            r#"partdown 2
part "EllPathProbe" {{
  sketch sec on place(origin: [0, 0, 0], z: {z_dir}, x: [0, 0, 1]) {{
    e = turn(ellipse(4, 10), {angle_deg} deg)
  }}
  bar = sweep(sec, along: [[0, 0, 0], [0, 22, 0], [0, 22, 34], [0, 0, 34]], bend: 17)
  sketch probe on xy {{
    q = rect(10, 5, center: [5, 2.5])
  }}
  trimmed = cut(probe, depth: 10)
}}
"#
        )
    };

    let c_pos = compile(
        &parse(&make_bar("[0, 1, 0]", 25)).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let c_neg = compile(
        &parse(&make_bar("[0, -1, 0]", -25)).unwrap(),
        &Default::default(),
    )
    .unwrap();

    for (label, c) in [("pos", &c_pos), ("neg", &c_neg)] {
        let rep = c.audit(&AuditOptions::default());
        assert!(
            rep.passed && rep.solid_valid,
            "{label} audit failed: {:?}",
            rep.warnings
        );
        let step = c.export_step().unwrap();
        let (clean, rt_rep, _) = verify_step_roundtrip(step.as_bytes(), label).unwrap();
        assert!(
            clean && rt_rep.solid_valid,
            "{label} roundtrip failed: {:?}",
            rt_rep.warnings
        );
    }

    // By Pappus's theorem, exact volume = area(ellipse(4, 10)) * centerline_length
    // = (pi * 2 * 5) * (5 + pi * 17 + 5) = 10*pi * (10 + 17*pi).
    let expected_vol = std::f64::consts::PI * 2.0 * 5.0 * (10.0 + std::f64::consts::PI * 17.0);
    for (label, c) in [("pos", &c_pos), ("neg", &c_neg)] {
        let v = c.model().measurements().volume;
        assert!(
            (v - expected_vol).abs() < 1e-2,
            "{label} volume mismatch: got {v}, expected {expected_vol}"
        );
    }

    // Asymmetric quadrant-probe cut verifies exact 3D tilt parity between `+normal`
    // at `+25°` and `-normal` at `-25°`, and distinguishes them from `-normal` at `+25°`.
    let p_pos = compile(
        &parse(&make_probed("[0, 1, 0]", 25)).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let p_neg_same = compile(
        &parse(&make_probed("[0, -1, 0]", -25)).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let p_neg_flipped = compile(
        &parse(&make_probed("[0, -1, 0]", 25)).unwrap(),
        &Default::default(),
    )
    .unwrap();
    let v_pos = p_pos.model().measurements().volume;
    let v_same = p_neg_same.model().measurements().volume;
    let v_flip = p_neg_flipped.model().measurements().volume;
    assert!(
        (v_pos - v_same).abs() < 1e-3,
        "matching reflected tilt must yield identical probed volume: {v_pos} vs {v_same}"
    );
    assert!(
        (v_pos - v_flip).abs() > 1.0,
        "opposite tilt must differ measurably in asymmetric quadrant probe: {v_pos} vs {v_flip}"
    );

    // Partial elliptic arc (`ellipse & rect`) swept on `-normal` (`sign < 0`) verifies
    // `center`, `start`, and `sweep` negation on clipped `Segment::Ellipse` profiles.
    let partial_pos = r#"partdown 2
part "PartialEllPos" {
  sketch sec on place(origin: [0, 0, 0], z: [0, 1, 0], x: [0, 0, 1]) {
    e = ellipse(6, 10) & rect(6, 8, center: [1, 2])
  }
  bar = sweep(sec, along: [[0, 0, 0], [0, 22, 0], [0, 22, 34], [0, 0, 34]], bend: 17)
}
"#;
    let partial_neg = r#"partdown 2
part "PartialEllNeg" {
  sketch sec on place(origin: [0, 0, 0], z: [0, -1, 0], x: [0, 0, 1]) {
    e = ellipse(6, 10) & rect(6, 8, center: [1, -2])
  }
  bar = sweep(sec, along: [[0, 0, 0], [0, 22, 0], [0, 22, 34], [0, 0, 34]], bend: 17)
}
"#;
    let cp_pos = compile(&parse(partial_pos).unwrap(), &Default::default()).unwrap();
    let cp_neg = compile(&parse(partial_neg).unwrap(), &Default::default()).unwrap();
    assert!(
        (cp_pos.model().measurements().volume - cp_neg.model().measurements().volume).abs() < 1e-2,
        "partial clipped ellipse sweep volume mismatch across +normal/-normal"
    );
    for (label, c) in [("partial_pos", &cp_pos), ("partial_neg", &cp_neg)] {
        let rep = c.audit(&AuditOptions::default());
        assert!(
            rep.passed && rep.solid_valid,
            "{label} audit failed: {:?}",
            rep.warnings
        );
        let bb_min = c.model().measurements().bbox_min;
        let bb_max = c.model().measurements().bbox_max;
        let ref_min = cp_pos.model().measurements().bbox_min;
        let ref_max = cp_pos.model().measurements().bbox_max;
        for i in 0..3 {
            assert!(
                (bb_min[i] - ref_min[i]).abs() < 1e-2 && (bb_max[i] - ref_max[i]).abs() < 1e-2,
                "{label} bbox mismatch at axis {i}: {bb_min:?}..{bb_max:?} vs {ref_min:?}..{ref_max:?}"
            );
        }
    }
}

#[test]
fn multi_section_loft_shell_cutouts_incremental_prefix_reuse() {
    let src = r#"partdown 2
part "LoftedHousing" {
  sketch s0 on xy(0) { p = round(rect(60, 40), 8) }
  sketch s1 on xy(15) { p = round(rect(64, 44), 9) }
  sketch s2 on xy(35) { p = round(rect(62, 42), 8) }
  sketch s3 on xy(55) { p = round(rect(54, 36), 7) }
  sketch s4 on xy(75) { p = round(rect(44, 30), 6) }
  sketch s5 on xy(90) { p = round(rect(36, 24), 5) }
  body = loft([s0, s1, s2, s3, s4, s5])
  shelled = shell(open: body.start, wall: 2.5)
  sketch top_c on xy(90) { c = circle(d: 10) }
  hole1 = cut(top_c)
  sketch side_c on xz(35) { r = round(rect(16, 10, center: [0, 45]), 2) }
  cut1 = cut(side_c)
  sketch side_c2 on yz(40) { r = circle(d: 12, center: [0, 30]) }
  cut2 = cut(side_c2)
}
"#;
    let edited = src.replace(
        "circle(d: 12, center: [0, 30])",
        "circle(d: 14, center: [0, 32])",
    );

    let mut cache = IncrementalCache::new();
    let ast1 = parse(src).unwrap();
    let c1 = cache
        .compile_at_report_with_options(
            &ast1,
            &Default::default(),
            Path::new("housing.part"),
            CompileOptions::default(),
        )
        .unwrap();
    assert_eq!(cache.last_stats().total_steps, 5);
    assert_eq!(cache.last_stats().executed_steps, 5);
    let rep1 = c1.audit(&AuditOptions::default());
    assert!(
        rep1.passed && rep1.solid_valid,
        "cold loft+shell audit failed: {:?}",
        rep1.warnings
    );

    let ast2 = parse(&edited).unwrap();
    let c2 = cache
        .compile_at_report_with_options(
            &ast2,
            &Default::default(),
            Path::new("housing.part"),
            CompileOptions::default(),
        )
        .unwrap();
    let stats2 = cache.last_stats();
    assert_eq!(
        stats2.reused_steps, 4,
        "expected loft+shell+hole1+cut1 reuse: {stats2:?}"
    );
    assert_eq!(stats2.executed_steps, 1);

    let rep2 = c2.audit(&AuditOptions::default());
    assert!(
        rep2.passed && rep2.solid_valid,
        "edited loft+shell audit failed: {:?}",
        rep2.warnings
    );
    let step2 = c2.export_step().unwrap();
    let (clean, rt_rep, _) = verify_step_roundtrip(step2.as_bytes(), "LoftedHousing").unwrap();
    assert!(
        clean && rt_rep.solid_valid,
        "edited loft+shell STEP roundtrip failed: {:?}",
        rt_rep.warnings
    );
}
