use partup::{AuditOptions, AuditSeverity, Compiled, compile, parse};
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn build_part(body: &str) -> partup::Result<Compiled> {
    let src = format!("partdown 2\npart \"LocalizedTest\" {{\n{body}\n}}\n");
    let ast = parse(&src)?;
    compile(&ast, &BTreeMap::new())
}

fn verify_compiled(compiled: &Compiled, expected_solids: usize, expected_vol: f64, tol: f64) {
    let m = compiled.model().measurements();
    assert_eq!(m.solids, expected_solids, "unexpected solid count");
    assert!(
        (m.volume - expected_vol).abs() <= tol,
        "volume mismatch: got {} expected {expected_vol} (diff {})",
        m.volume,
        (m.volume - expected_vol).abs()
    );

    let audit = compiled.audit(&AuditOptions::default());
    assert!(
        audit.solid_valid,
        "audit solid_valid false unexpectedly: {:?}",
        audit.warnings
    );
    if expected_solids == 1 {
        assert!(
            audit.passed,
            "audit failed unexpectedly: {:?}",
            audit.warnings
        );
    }
    assert!(
        !audit
            .warnings
            .iter()
            .any(|w| w.severity == AuditSeverity::Error),
        "unexpected audit errors: {:?}",
        audit.warnings
    );

    let step_text = compiled.export_step().unwrap();
    let read = step::read(step_text.as_bytes(), "roundtrip").unwrap();
    assert!(read.rejected.is_empty(), "STEP round-trip had rejections");
    assert_eq!(read.brep.solid_ids().count(), expected_solids);
    assert!(
        check::check_each(&read.brep).is_empty(),
        "STEP round-trip check_each failed"
    );
    let step_vol = measure::volume(&read.brep);
    assert!(
        (step_vol - expected_vol).abs() <= tol,
        "STEP volume mismatch: got {step_vol} expected {expected_vol}"
    );
}

#[test]
fn batched_drill_grid_matches_exact_volume_catches_miss_and_avoids_probe_collision() {
    // 6x6 = 36 counterbored holes on a 100x100x6 plate.
    let mut centers = Vec::new();
    for ix in 0..6 {
        for iy in 0..6 {
            let x = -37.5 + 15.0 * ix as f64;
            let y = -37.5 + 15.0 * iy as f64;
            centers.push(format!("[{x}, {y}]"));
        }
    }
    let pts = centers.join(", ");
    let body = format!(
        r#"
  sketch base on xy {{ p = rect(100, 100) }}
  __partup_drill_ = extrude(base, 6)
  bores = hole(__partup_drill_.top, at: [{pts}], d: 4, counterbore_d: 8, counterbore_depth: 2)
"#
    );
    let compiled = build_part(&body).unwrap();
    let per_hole = PI * 2.0_f64.powi(2) * 6.0 + PI * (4.0_f64.powi(2) - 2.0_f64.powi(2)) * 2.0;
    let expected = 100.0 * 100.0 * 6.0 - 36.0 * per_hole;
    verify_compiled(&compiled, 1, expected, 1e-5);
    assert!(
        compiled
            .model()
            .topology
            .faces
            .contains_key("__partup_drill_.top"),
        "stock feature named __partup_drill_ must remain untouched"
    );

    // Move one hole off the stock -> must still report "hole misses stock".
    let miss_body = format!(
        r#"
  sketch base on xy {{ p = rect(100, 100) }}
  stock = extrude(base, 6)
  bores = hole(stock.top, at: [{pts}, [80, 80]], d: 4)
"#
    );
    let err = build_part(&miss_body).unwrap_err().to_string();
    assert!(
        err.contains("hole misses stock"),
        "expected hole misses stock, got: {err}"
    );
}

#[test]
fn batched_drill_handles_diagonal_box_overlap_island_obliteration_and_tangent_miss() {
    // Two non-overlapping holes whose AABBs overlap diagonally (center dist sqrt(50) > 6,
    // boxes [-3,3]^2 and [2,8]^2 overlap -> apart_groups.len() == 2 -> sequential fallback).
    let overlap_box_body = r#"
  sketch base on xy { p = rect(40, 40) }
  stock = extrude(base, 5)
  diag_holes = hole(stock.top, at: [[0, 0], [5, 5]], d: 6)
"#;
    let compiled = build_part(overlap_box_body).unwrap();
    let expected = 40.0 * 40.0 * 5.0 - 2.0 * PI * 3.0_f64.powi(2) * 5.0;
    verify_compiled(&compiled, 1, expected, 1e-5);

    // Multi-solid stock where hole 2 completely obliterates a tiny detached island (no probe
    // face survives for hole 2, yet overlap::between proves Shared material was removed).
    let island_body = r#"
  sketch s1 on xy { p = rect(40, 20) }
  a = extrude(s1, 6)
  sketch s2 on xy { p = rect(2, 2, center: [35, 0]) }
  b = extrude(s2, 6)
  bores = hole(a.top, at: [[0, 0], [35, 0]], d: 6)
"#;
    let compiled = build_part(island_body).unwrap();
    let expected = 40.0 * 20.0 * 6.0 - PI * 3.0_f64.powi(2) * 6.0;
    verify_compiled(&compiled, 1, expected, 1e-5);

    // Hole externally tangent to stock edge removes zero volume -> must fail with "hole misses stock".
    let tangent_miss = r#"
  sketch s1 on xy { p = rect(20, 20) }
  stock = extrude(s1, 6)
  bores = hole(stock.top, at: [[0, 0], [13, 0]], d: 6)
"#;
    let err = build_part(tangent_miss).unwrap_err().to_string();
    assert!(
        err.contains("hole misses stock"),
        "externally tangent hole must fail as miss, got: {err}"
    );
}

#[test]
fn batched_pattern_additive_subtractive_and_multi_input_mirror() {
    // Additive boss pattern + subtractive pocket pattern reused by a multi-input mirror.
    let body = r#"
  sketch base on xy { p = rect(140, 60) }
  plate = extrude(base, 8)
  sketch boss_sk on plate.top { c = circle(d: 6, center: [-55, 16]) }
  boss = extrude(boss_sk, 4)
  bosses = repeat(boss, count: 10, by: [12, 0, 0])
  sketch cut_sk on plate.top { r = rect(5, 5, center: [-55, 6]) }
  slot = cut(cut_sk, depth: 3)
  slots = repeat(slot, count: 10, by: [12, 0, 0])
  mirrored_bosses = mirror(boss + bosses, across: xz)
  mirrored_slots = mirror(slot + slots, across: xz)
"#;
    let compiled = build_part(body).unwrap();
    let plate_vol = 140.0 * 60.0 * 8.0;
    let bosses_vol = 20.0 * PI * 3.0_f64.powi(2) * 4.0;
    let slots_vol = 20.0 * 5.0 * 5.0 * 3.0;
    verify_compiled(&compiled, 1, plate_vol + bosses_vol - slots_vol, 1e-5);
}

#[test]
fn batched_consecutive_sweeps_cuts_adds_overlaps_and_exact_error_line() {
    // 16 consecutive independent cuts + 8 consecutive independent bosses, plus an overlapping cut pair.
    let mut ops =
        String::from("  sketch base on xy { p = rect(120, 80) }\n  plate = extrude(base, 10)\n");
    // 16 disjoint cuts (4x4 grid, each 6x6x4 mm)
    let mut idx = 0;
    for ix in 0..4 {
        for iy in 0..4 {
            let x = -45.0 + 30.0 * ix as f64;
            let y = -24.0 + 16.0 * iy as f64;
            ops.push_str(&format!(
                "  sketch csk_{idx} on xy(10) {{ p = rect(6, 6, center: [{x}, {y}]) }}\n"
            ));
            ops.push_str(&format!("  cut_{idx} = cut(csk_{idx}, depth: 4)\n"));
            idx += 1;
        }
    }
    // 8 disjoint additive bosses on the underside/sides (each 4x4x3 mm on z=10..13)
    for ix in 0..8 {
        let x = -49.0 + 14.0 * ix as f64;
        ops.push_str(&format!(
            "  sketch bsk_{ix} on xy(10) {{ p = rect(4, 4, center: [{x}, 33]) }}\n"
        ));
        ops.push_str(&format!("  boss_{ix} = extrude(bsk_{ix}, 3)\n"));
    }
    // Two consecutive overlapping cuts right after an unrelated cut to exercise greedy prefix splitting.
    ops.push_str(
        "  sketch ov_a on xy(10) { p = rect(8, 6, center: [-4, -33]) }\n\
         \x20 ov1 = cut(ov_a, depth: 5)\n\
         \x20 sketch ov_b on xy(10) { p = rect(8, 6, center: [0, -33]) }\n\
         \x20 ov2 = cut(ov_b, depth: 5)\n",
    );
    let compiled = build_part(&ops).unwrap();
    let plate_vol = 120.0 * 80.0 * 10.0;
    let cuts_vol = 16.0 * 6.0 * 6.0 * 4.0;
    let bosses_vol = 8.0 * 4.0 * 4.0 * 3.0;
    let overlap_vol = 12.0 * 6.0 * 5.0;
    verify_compiled(
        &compiled,
        1,
        plate_vol - cuts_vol + bosses_vol - overlap_vol,
        1e-5,
    );

    // Negative test: cut #3 in a 4-cut consecutive run removes all material before a
    // through cut (`can_continue_empty == false`) -> must report exact line 10 for c3!
    let src = "\
partdown 2
part \"FailLine\" {
  sketch base on xy { p = rect(20, 20) }
  plate = extrude(base, 5)
  sketch s1 on xy(5) { p = rect(2, 2, center: [-6, 0]) }
  c1 = cut(s1, depth: 2)
  sketch s2 on xy(5) { p = rect(2, 2, center: [6, 0]) }
  c2 = cut(s2, depth: 2)
  sketch s3 on xy(5) { p = rect(30, 30) }
  c3 = cut(s3, depth: 10)
  sketch s4 on xy(5) { p = rect(2, 2, center: [0, 6]) }
  c4 = cut(s4)
}
";
    let ast = parse(src).unwrap();
    let err = compile(&ast, &BTreeMap::new())
        .unwrap_err()
        .in_file("fail.part", src);
    assert!(
        err.to_string().contains("boolean removed all material"),
        "unexpected error: {err}"
    );
    assert_eq!(
        err.line(),
        Some(10),
        "must report exact line 10 for c3, got {err:?}"
    );
}

#[test]
fn localized_multi_solid_boolean_and_clean_multi_solid_audit() {
    // 8 disjoint 10x10x10 blocks at x = 0, 20, ..., 140.
    let body = r#"
  sketch s0 on xy { p = rect(10, 10) }
  b0 = extrude(s0, 10)
  row = repeat(b0, count: 8, by: [20, 0, 0])
  // Cut touching ONLY block 0: blocks 1..7 bypass the boolean kernel untouched.
  sketch k0 on xy(10) { p = rect(4, 4) }
  notch = cut(k0, depth: 5)
  // Cut touching ZERO blocks (strictly disjoint): O(1) pass-through.
  sketch k_miss on xy(10) { p = rect(4, 4, center: [-50, 0]) }
  miss_cut = cut(k_miss, depth: 5)
  // Add strictly disjoint 9th block at x = 160: O(1) append.
  sketch s8 on xy { p = rect(10, 10, center: [160, 0]) }
  b8 = extrude(s8, 10)
"#;
    let compiled = build_part(body).unwrap();
    let expected = 9.0 * 1000.0 - 4.0 * 4.0 * 5.0;
    verify_compiled(&compiled, 9, expected, 1e-5);

    // Intersection touching only 1 of 8 disjoint solids returns just that piece.
    let inter_body = r#"
  sketch s0 on xy { p = rect(10, 10) }
  b0 = extrude(s0, 10)
  row = repeat(b0, count: 8, by: [20, 0, 0])
  sketch keep_sk on xy { p = rect(6, 6) }
  keep = extrude(keep_sk, 6)
  clipped = intersection(row, keep)
"#;
    let compiled_inter = build_part(inter_body).unwrap();
    verify_compiled(&compiled_inter, 1, 6.0 * 6.0 * 6.0, 1e-5);
}

#[test]
fn audit_fast_path_preserves_multi_shell_void_checks() {
    // Closed hollow shell produces 1 solid with 2 shells (outer + inner void).
    let src = r#"partdown 3
part "HollowVoid" {
  sketch s on xy { p = rect(30 mm, 30 mm) }
  box = extrude(s, 20 mm)
  hollow = shell(wall: 3 mm)
}
"#;
    let ast = parse(src).unwrap();
    let compiled = compile(&ast, &BTreeMap::new()).unwrap();
    let expected = 30.0 * 30.0 * 20.0 - 24.0 * 24.0 * 14.0;
    verify_compiled(&compiled, 1, expected, 1e-5);
}

#[test]
fn batched_union_preserves_submicron_snap_to_stock() {
    // Boss 1 sits 5e-7 mm above z=10 (beyond tol::LINEAR=1e-7, within springrep SNAP=1e-6);
    // Boss 2 sits flush at z=10. Both must snap/merge into 1 single solid, never 2 disconnected solids.
    let body = r#"
  sketch base on xy { p = rect(60, 40) }
  plate = extrude(base, 10)
  sketch b1_sk on xy(10.0000005) { p = rect(8, 8, center: [-15, 0]) }
  b1 = extrude(b1_sk, 5)
  sketch b2_sk on xy(10) { p = rect(8, 8, center: [15, 0]) }
  b2 = extrude(b2_sk, 5)
"#;
    let compiled = build_part(body).unwrap();
    let expected = 60.0 * 40.0 * 10.0 + 2.0 * 8.0 * 8.0 * 5.0;
    verify_compiled(&compiled, 1, expected, 1e-3);
}

#[test]
fn batched_drill_with_placement_countersink_and_needed_mirror() {
    let body = r#"
  sketch base on xy { p = rect(80, 40) }
  plate = extrude(base, 8)
  frame f = place(origin: [0, 10, 8], z: [0, 0, 1], x: [1, 0, 0])
  bores = hole(f, at: [[-20, 0], [0, 0], [20, 0]], d: 4, countersink_d: 8)
  mirrored = mirror(bores, across: xz)
"#;
    let compiled = build_part(body).unwrap();
    // 6 countersunk through holes: cylinder r=2 h=8 + 90-deg frustum top r=4 to r=2 over h=2.
    let cyl = PI * 4.0 * 8.0;
    let frustum_extra = PI * 2.0 / 3.0 * (16.0 + 8.0 + 4.0) - PI * 4.0 * 2.0;
    let expected = 80.0 * 40.0 * 8.0 - 6.0 * (cyl + frustum_extra);
    verify_compiled(&compiled, 1, expected, 1e-4);
}

#[test]
fn incremental_cache_preserves_checkpoints_across_consecutive_sweeps() {
    let mut cache = partup::IncrementalCache::new();
    let v1 = r#"partdown 2
part "IncSweeps" {
  sketch base on xy { p = rect(60, 40) }
  plate = extrude(base, 8)
  sketch s1 on xy(8) { p = rect(6, 6, center: [-15, 0]) }
  c1 = cut(s1, depth: 3)
  sketch s2 on xy(8) { p = rect(6, 6, center: [0, 0]) }
  c2 = cut(s2, depth: 3)
  sketch s3 on xy(8) { p = rect(6, 6, center: [15, 0]) }
  c3 = cut(s3, depth: 3)
}
"#;
    let v2 = v1.replace("c3 = cut(s3, depth: 3)", "c3 = cut(s3, depth: 5)");
    let p1 = parse(v1).unwrap();
    let p2 = parse(&v2).unwrap();
    let _c1 = cache.compile(&p1, &BTreeMap::new()).unwrap();
    let c2 = cache.compile(&p2, &BTreeMap::new()).unwrap();
    let stats = cache.last_stats();
    assert_eq!(
        stats.reused_steps, 3,
        "must reuse plate, c1, c2 checkpoints"
    );
    assert_eq!(stats.executed_steps, 1, "must execute only edited c3");
    let expected = 60.0 * 40.0 * 8.0 - (2.0 * 36.0 * 3.0 + 36.0 * 5.0);
    verify_compiled(&c2, 1, expected, 1e-5);
}
