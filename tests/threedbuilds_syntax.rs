mod common;

use partup::{AuditOptions, AuditSeverity, Compiled, compile, compile_at, parse};
use springrep::math::Vec3;
use springrep::tol::LINEAR;
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_1_SQRT_2, PI};

fn build_v2(body: &str) -> partup::Result<Compiled> {
    let src = format!("partdown 2\npart \"DirectSyntaxTest\" {{\n{body}\n}}\n");
    let ast = parse(&src)?;
    compile(&ast, &BTreeMap::new())
}

fn verify_roundtrip(compiled: &Compiled, expected_vol: f64, tol: f64) -> springrep::topo::Brep {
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
        "audit errors: {:?}",
        audit.warnings
    );
    let step_text = compiled.export_step().unwrap();
    let read = step::read(step_text.as_bytes(), "roundtrip").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(check::check(&read.brep).is_empty());
    let vol = measure::volume(&read.brep);
    assert!(
        (vol - expected_vol).abs() <= tol,
        "volume {vol} vs expected {expected_vol} (diff {})",
        (vol - expected_vol).abs()
    );
    read.brep
}

fn assert_on_boundary(brep: &springrep::topo::Brep, p: [f64; 3]) {
    let (_, dist) = measure::face_at(brep, Vec3::new(p[0], p[1], p[2])).unwrap();
    assert!(
        dist <= 1e-6,
        "expected boundary at {p:?}, closest face distance was {dist}"
    );
}

#[test]
fn face_offset_move_and_delete_follow_independent_geometry() {
    // Base 10 x 8 x 6 block centered in XY (x in [-5,5], y in [-4,4], z in [0,6]), vol = 480.
    let base = "  sketch s on xy { o = rect(10, 8) }\n  stock = extrude(s, 6)\n";

    // Outward +2 mm offset of +X face -> 12 x 8 x 6 = 576 mm^3.
    let off_pos = build_v2(&format!("{base}  r = offset(stock.near([5, 0, 3]), by: 2)")).unwrap();
    let b_pos = verify_roundtrip(&off_pos, 576.0, 1e-6);
    assert_on_boundary(&b_pos, [7.0, 0.0, 3.0]);

    // Simultaneous multi-face inward offset by -0.5 on both X faces and +Z face -> 9 x 8 x 5.5 = 396 mm^3.
    let off_multi = build_v2(&format!(
        "{base}  r = offset(stock.near([5, 0, 3]) + stock.near([-5, 0, 3]) + stock.near([0, 0, 6]), by: -0.5)"
    ))
    .unwrap();
    let b_multi = verify_roundtrip(&off_multi, 9.0 * 8.0 * 5.5, 1e-6);
    assert_on_boundary(&b_multi, [4.5, 0.0, 2.0]);
    assert_on_boundary(&b_multi, [-4.5, 0.0, 2.0]);
    assert_on_boundary(&b_multi, [0.0, 0.0, 5.5]);

    // Outward +0.5 mm offset on an internal cylindrical bore of r = 2 shrinks bore to r = 1.5 (adds material).
    let bore_off = build_v2(
        r#"
  sketch s on xy { o = rect(10, 8) - circle(r: 2) }
  stock = extrude(s, 6)
  r = offset(stock.near([2, 0, 3]), by: 0.5)
"#,
    )
    .unwrap();
    let b_bore = verify_roundtrip(&bore_off, 480.0 - PI * 1.5 * 1.5 * 6.0, 1e-5);
    assert_on_boundary(&b_bore, [1.5, 0.0, 3.0]);

    // Rigid face translation of +X face by [+3, 0, 0] -> 13 x 8 x 6 = 624 mm^3.
    let moved = build_v2(&format!(
        "{base}  r = move(stock.near([5, 0, 3]), by: [3, 0, 0])"
    ))
    .unwrap();
    let b_moved = verify_roundtrip(&moved, 624.0, 1e-6);
    assert_on_boundary(&b_moved, [8.0, 0.0, 3.0]);

    // Multi-face boss translation preserves total volume while shifting boss centroid.
    let boss_moved = build_v2(
        r#"
  sketch p on xy { o = rect(20, 16) }
  plate = extrude(p, 4)
  sketch b on plate.top { o = circle(r: 2) }
  boss = extrude(b, 5)
  shifted = move(boss.near([2, 0, 6]) + boss.near([0, 0, 9]), by: [4, -2, 0])
"#,
    )
    .unwrap();
    let b_boss = verify_roundtrip(&boss_moved, 20.0 * 16.0 * 4.0 + PI * 4.0 * 5.0, 1e-5);
    assert_on_boundary(&b_boss, [6.0, -2.0, 6.0]);
    assert_on_boundary(&b_boss, [4.0, -2.0, 9.0]);

    // Delete cylindrical through-bore wall -> heals planar caps and restores 480 mm^3 (6 faces).
    let del_bore = build_v2(
        r#"
  sketch s on xy { o = rect(10, 8) - circle(r: 1.5) }
  stock = extrude(s, 6)
  healed = delete(stock.near([1.5, 0, 3]))
"#,
    )
    .unwrap();
    let b_healed = verify_roundtrip(&del_bore, 480.0, 1e-6);
    assert_eq!(b_healed.face_ids().count(), 6);
    assert_on_boundary(&b_healed, [0.0, 0.0, 6.0]);

    // Delete a fillet face -> restores sharp edge and full 480 mm^3 volume.
    let del_fillet = build_v2(&format!(
        "{base}  f = fillet(edges(near: [0, 4, 6]), 1.5)\n  d = delete(f.near([0, {}, {}]))",
        4.0 - 1.5 * (1.0 - FRAC_1_SQRT_2),
        6.0 - 1.5 * (1.0 - FRAC_1_SQRT_2),
    ))
    .unwrap();
    let b_del_f = verify_roundtrip(&del_fillet, 480.0, 1e-5);
    assert_eq!(b_del_f.face_ids().count(), 6);
    assert_on_boundary(&b_del_f, [0.0, 4.0, 6.0]);

    // Negative controls: off-body point, boundary/edge point, self-reference, deleted-feature reference,
    // duplicate face, unknown feature, excessive inward offset.
    assert!(build_v2(&format!("{base}  r = offset(stock.near([5, 0, 9]), by: 1)")).is_err());
    assert!(build_v2(&format!("{base}  r = offset(stock.near([5, 0, 6]), by: 1)")).is_err());
    assert!(build_v2(&format!("{base}  r = offset(r.near([5, 0, 3]), by: 1)")).is_err());
    assert!(build_v2(&format!(
        "{base}  f = fillet(edges(near: [0, 4, 6]), 1.5)\n  d = delete(f.near([0, {}, {}]))\n  x = offset(f.near([5, 0, 3]), by: 1)",
        4.0 - 1.5 * (1.0 - FRAC_1_SQRT_2),
        6.0 - 1.5 * (1.0 - FRAC_1_SQRT_2),
    )).is_err());
    assert!(
        build_v2(&format!(
            "{base}  r = offset(stock.near([5, 0, 2]) + stock.near([5, 0, 4]), by: 1)"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = move(missing.near([5, 0, 3]), by: [1, 0, 0])"
        ))
        .is_err()
    );
    assert!(build_v2(&format!("{base}  r = delete(stock.near([5, 0, 9]))")).is_err());
    assert!(
        build_v2(&format!(
            "{base}  r = offset(stock.near([5, 0, 3]), by: -12)"
        ))
        .is_err()
    );

    // Zero-displacement offset and move preserve exact geometry cleanly.
    let zero_off = build_v2(&format!("{base}  r = offset(stock.near([5, 0, 3]), by: 0)")).unwrap();
    verify_roundtrip(&zero_off, 480.0, 1e-6);
    let zero_mov = build_v2(&format!(
        "{base}  r = move(stock.near([5, 0, 3]), by: [0, 0, 0])"
    ))
    .unwrap();
    verify_roundtrip(&zero_mov, 480.0, 1e-6);
}

#[test]
fn let_edge_groups_variable_fillet_full_round_and_chamfers_match_analytic_geometry() {
    let base = "  sketch s on xy { o = rect(12, 8) }\n  stock = extrude(s, 6)\n";

    // `let` edge-set grouping + sum in fillet: two opposite top 12 mm edges rounded by r = 1.5.
    let grouped = build_v2(&format!(
        "{base}  let g1 = edges(near: [0, 4, 6])\n  let g2 = edges(near: [0, -4, 6])\n  r = fillet(g1 + g2, 1.5)"
    ))
    .unwrap();
    let expected_grouped = 576.0 - 2.0 * 12.0 * (1.0 - PI / 4.0) * 1.5 * 1.5;
    verify_roundtrip(&grouped, expected_grouped, 1e-5);

    // Variable-radius fillet from r0 = 1 at x = -6 to r1 = 2 at x = +6 along 12 mm top edge (off-center pick).
    let var_f = build_v2(&format!(
        "{base}  r = fillet(edges(near: [2, 4, 6]), [1, 2], at: [[-6, 4, 6], [6, 4, 6]])"
    ))
    .unwrap();
    // Exact linear circular cross-section integral: (1 - pi/4) * L * (r0^2 + r0*r1 + r1^2) / 3.
    let expected_var = 576.0 - (1.0 - PI / 4.0) * 12.0 * (1.0 + 2.0 + 4.0) / 3.0;
    let b_var = verify_roundtrip(&var_f, expected_var, 1e-4);
    for (x, rad) in [(-3.0, 1.25), (3.0, 1.75)] {
        let inset = rad * (1.0 - FRAC_1_SQRT_2);
        assert_on_boundary(&b_var, [x, 4.0 - inset, 6.0 - inset]);
    }

    // Full-round fillet replacing the top face (width 8 -> semicircle r = 4, axis y=0, z=2).
    let full = build_v2(&format!(
        "{base}  r = fillet(between: [stock.near([0, -4, 3]), stock.near([0, 4, 3])], full: stock.near([0, 0, 6]))"
    ))
    .unwrap();
    let expected_full = 12.0 * (8.0 * 2.0 + 0.5 * PI * 16.0);
    let b_full = verify_roundtrip(&full, expected_full, 1e-5);
    assert_on_boundary(&b_full, [0.0, 0.0, 6.0]);
    assert_on_boundary(&b_full, [0.0, 4.0, 2.0]);
    assert_on_boundary(&b_full, [0.0, 2.4, 5.2]);

    // Two-distance chamfer [3, 2] along top face and equivalent distance-angle chamfer (3, atan(2/3)).
    for call in [
        "chamfer(edges(near: [0, 4, 6]), [3, 2], along: stock.near([0, 0, 6]))",
        "chamfer(edges(near: [0, 4, 6]), 3, angle: atan(2 / 3), along: stock.near([0, 0, 6]))",
    ] {
        let ch = build_v2(&format!("{base}  r = {call}")).unwrap();
        let b_ch = verify_roundtrip(&ch, 576.0 - 12.0 * 3.0 * 2.0 / 2.0, 1e-6);
        assert_on_boundary(&b_ch, [0.0, 1.0, 6.0]);
        assert_on_boundary(&b_ch, [0.0, 4.0, 4.0]);
        assert_on_boundary(&b_ch, [0.0, 2.5, 5.0]);
    }

    // Swapped [2, 3] along top face has same volume but swapped intercepts (y = 2 on top, z = 3 on wall).
    let ch_swap = build_v2(&format!(
        "{base}  r = chamfer(edges(near: [0, 4, 6]), [2, 3], along: stock.near([0, 0, 6]))"
    ))
    .unwrap();
    let b_swap = verify_roundtrip(&ch_swap, 540.0, 1e-6);
    assert_on_boundary(&b_swap, [0.0, 2.0, 6.0]);
    assert_on_boundary(&b_swap, [0.0, 4.0, 3.0]);

    // `let between = edges(...)` does not collide with `fillet(between: ..., full: ...)`.
    let alias_between = build_v2(&format!(
        "{base}  let between = edges(near: [0, 4, 6])\n  r = fillet(between, 1.5)"
    ))
    .unwrap();
    verify_roundtrip(
        &alias_between,
        576.0 - 12.0 * (1.0 - PI / 4.0) * 1.5 * 1.5,
        1e-5,
    );

    // Negative controls: mismatched/off-edge/interior/reversed variable fillet stations,
    // duplicate full-round faces, invalid chamfer angle/along, exponential let-edge expansion.
    assert!(
        build_v2(&format!(
            "{base}  r = fillet(edges(near: [0, 4, 6]), [1, 2], at: [[-6, 4, 6]])"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = fillet(edges(near: [0, 4, 6]), [1, 2], at: [[0, 4, 6], [0, 4, 6]])"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = fillet(edges(near: [0, 4, 6]), [1, 2], at: [[-100, 999, -50], [100, -999, 50]])"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = fillet(edges(near: [0, 4, 6]), [1, 2], at: [[-3, 4, 6], [3, 4, 6]])"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = fillet(between: [stock.near([0, 4, 3]), stock.near([0, 4, 3])], full: stock.near([0, 0, 6]))"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = chamfer(edges(near: [0, 4, 6]), 3, angle: 90 deg, along: stock.near([0, 0, 6]))"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = chamfer(edges(near: [0, 4, 6]), [3, 2], along: stock.near([0, 0, 0]))"
        ))
        .is_err()
    );
    let mut bomb = String::from(base);
    bomb.push_str("  let g0 = edges(near: [0, 4, 6])\n");
    for i in 1..=12 {
        bomb.push_str(&format!("  let g{i} = g{} + g{}\n", i - 1, i - 1));
    }
    bomb.push_str("  r = fillet(g12, 1)\n");
    assert!(build_v2(&bomb).is_err());
}

#[test]
fn frame_draft_and_closed_shell_work_in_partdown_2() {
    let base = "  sketch s on xy { o = rect(12, 8) }\n  stock = extrude(s, 6)\n";

    // Positive draft angle atan(0.25) about z=0 neutral frame tilts +X face inward by 6*0.25 = 1.5 mm at top.
    let drafted = build_v2(&format!(
        "{base}  frame datum = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])\n  \
         r = draft(stock.near([6, 0, 3]), angle: atan(0.25), from: datum)"
    ))
    .unwrap();
    let b_d = verify_roundtrip(&drafted, 576.0 - 8.0 * 6.0 * 1.5 / 2.0, 1e-6);
    assert_on_boundary(&b_d, [6.0, 0.0, 0.0]);
    assert_on_boundary(&b_d, [4.5, 0.0, 6.0]);

    // Multi-face draft about a non-XY neutral frame (neutral plane x = 0, pull +X).
    let drafted_x = build_v2(&format!(
        "{base}  frame fx = place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0])\n  \
         r = draft(stock.near([0, 4, 3]) + stock.near([0, -4, 3]), angle: atan(0.2), from: fx)"
    ))
    .unwrap();
    // Neutral plane x = 0 bisects [-6, 6] symmetrically -> volume unchanged (576 mm^3), y narrows to 4 - 6*0.2 = 2.8 at x = 6.
    let b_dx = verify_roundtrip(&drafted_x, 576.0, 1e-5);
    assert_on_boundary(&b_dx, [6.0, 2.8, 3.0]);
    assert_on_boundary(&b_dx, [-6.0, 5.2, 3.0]);

    // Closed shell in Partdown 2.
    let shelled = build_v2(&format!("{base}  r = shell(wall: 1)")).unwrap();
    let b_sh = verify_roundtrip(&shelled, 576.0 - 10.0 * 6.0 * 4.0, 1e-6);
    assert_eq!(b_sh.solid(b_sh.solid_ids().next().unwrap()).shells.len(), 2);

    // Negative controls: >= 90 deg, unknown frame, off-body face.
    assert!(
        build_v2(&format!(
            "{base}  frame datum = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])\n  \
             r = draft(stock.near([6, 0, 3]), angle: 90.1 deg, from: datum)"
        ))
        .is_err()
    );
    assert!(
        build_v2(&format!(
            "{base}  r = draft(stock.near([6, 0, 3]), angle: 10 deg, from: missing_frame)"
        ))
        .is_err()
    );
}

#[test]
fn scaled_imports_preserve_exact_affine_pivot_and_step_placement() {
    let dir = common::TempDir::new("threedbuilds_scale");
    // Base block: x in [0, 4], y in [0, 6], z in [0, 5] -> volume 120 mm^3.
    let base_path = dir.write(
        "block.part",
        r#"partdown 2
part "Block" {
  sketch s on xy { o = rect(4, 6, center: [2, 3]) }
  stock = extrude(s, 5)
}
"#,
    );

    // Stage 1: origin: [1, 2, 3], scale: [2, 3, 0.5] -> X1 = S * (X - P).
    let stage1_path = dir.write(
        "stage1.part",
        r#"partdown 2
part "Stage1" {
  s1 = import("block.part", origin: [1, 2, 3], scale: [2, 3, 0.5])
}
"#,
    );
    // Stage 2: origin: [-1, -2, -3] -> X2 = X1 - (-P) = P + S * (X - P).
    // Corner [0,0,0] -> [-1, -4, 1.5]; corner [4,6,5] -> [7, 14, 4.0]; pivot [1,2,3] stays fixed!
    let stage2_path = dir.write(
        "stage2.part",
        r#"partdown 2
part "Stage2" {
  s2 = import("stage1.part", origin: [-1, -2, -3])
}
"#,
    );
    let src2 = std::fs::read_to_string(&stage2_path).unwrap();
    let ast2 = parse(&src2).unwrap();
    let compiled2 = compile_at(&ast2, &BTreeMap::new(), &stage2_path).unwrap();
    let b2 = verify_roundtrip(&compiled2, 120.0 * 2.0 * 3.0 * 0.5, 1e-5);
    let bb = measure::bbox(&b2);
    assert!((bb.min.x - (-1.0)).abs() < LINEAR);
    assert!((bb.min.y - (-4.0)).abs() < LINEAR);
    assert!((bb.min.z - 1.5).abs() < LINEAR);
    assert!((bb.max.x - 7.0).abs() < LINEAR);
    assert!((bb.max.y - 14.0).abs() < LINEAR);
    assert!((bb.max.z - 4.0).abs() < LINEAR);

    // Export block.part to STEP, then re-import with `origin: place(...)` + uniform `scale: [1.5, 1.5, 1.5]`.
    let base_src = std::fs::read_to_string(&base_path).unwrap();
    let base_compiled =
        compile_at(&parse(&base_src).unwrap(), &BTreeMap::new(), &base_path).unwrap();
    dir.write("input.step", base_compiled.export_step().unwrap());
    let moved_path = dir.write(
        "moved.part",
        r#"partdown 2
part "MovedStep" {
  s = import("input.step", origin: place(origin: [1, 0, 0], z: [0, 0, 1], x: [0, 1, 0]), scale: [1.5, 1.5, 1.5])
}
"#,
    );
    let moved_src = std::fs::read_to_string(&moved_path).unwrap();
    let moved_compiled =
        compile_at(&parse(&moved_src).unwrap(), &BTreeMap::new(), &moved_path).unwrap();
    verify_roundtrip(&moved_compiled, 120.0 * 1.5_f64.powi(3), 1e-5);

    // Negative controls: non-positive scale, dimensioned scale, duplicate scale.
    let _ = stage1_path;
    for bad in [
        r#"s = import("block.part", scale: [0, 1, 1])"#,
        r#"s = import("block.part", scale: [-1, 1, 1])"#,
        r#"s = import("block.part", scale: [2 mm, 1, 1])"#,
        r#"s = import("block.part", scale: [1, 1, 1], scale: [2, 2, 2])"#,
    ] {
        let p = dir.write(
            "bad.part",
            format!("partdown 2\npart \"Bad\" {{\n  {bad}\n}}\n"),
        );
        let res = parse(&std::fs::read_to_string(&p).unwrap())
            .and_then(|a| compile_at(&a, &BTreeMap::new(), &p));
        assert!(res.is_err(), "expected error for {bad}");
    }
}

#[test]
fn delete_face_restores_planar_trimmed_elliptic_cylinder() {
    let expected = 90.0 * PI;

    // 1. Axis-aligned planar trim via sketch clip (issue #190).
    let axis = build_v2(
        r#"
  sketch p on xy { boundary = ellipse(10, 6) * rect(10, 8, center: [-1, 0]) }
  stock = extrude(p, 6)
  healed = delete(stock.near([4, 0.5, 3]))
"#,
    )
    .unwrap();
    let b_axis = verify_roundtrip(&axis, expected, 1e-6);
    assert_eq!(b_axis.face_ids().count(), 3);
    let bb = measure::bbox(&b_axis);
    assert!((bb.min.x - (-5.0)).abs() < LINEAR);
    assert!((bb.max.x - 5.0).abs() < LINEAR);
    assert!((bb.min.y - (-3.0)).abs() < LINEAR);
    assert!((bb.max.y - 3.0).abs() < LINEAR);
    assert!((bb.min.z - 0.0).abs() < LINEAR);
    assert!((bb.max.z - 6.0).abs() < LINEAR);
    let step_axis = axis.export_step().unwrap();
    assert!(step_axis.contains("ELLIPSE("));
    assert!(step_axis.contains("SURFACE_OF_LINEAR_EXTRUSION("));

    // 2. Vertical major axis (b > a): axis swap normalization preserves exact ellipse.
    let tall = build_v2(
        r#"
  sketch p on xy { boundary = ellipse(6, 10) * rect(8, 10, center: [0, -1]) }
  stock = extrude(p, 6)
  healed = delete(stock.near([0.5, 4, 3]))
"#,
    )
    .unwrap();
    let b_tall = verify_roundtrip(&tall, expected, 1e-6);
    assert_eq!(b_tall.face_ids().count(), 3);
    let bb_tall = measure::bbox(&b_tall);
    assert!((bb_tall.min.x - (-3.0)).abs() < LINEAR);
    assert!((bb_tall.max.x - 3.0).abs() < LINEAR);
    assert!((bb_tall.min.y - (-5.0)).abs() < LINEAR);
    assert!((bb_tall.max.y - 5.0).abs() < LINEAR);
    let step_tall = tall.export_step().unwrap();
    assert!(step_tall.contains("ELLIPSE("));
    assert!(step_tall.contains("SURFACE_OF_LINEAR_EXTRUSION("));

    // 2b. Circular ellipse (a == b) clipped and healed.
    let eq = build_v2(
        r#"
  sketch p on xy { boundary = ellipse(10, 10) * rect(10, 12, center: [-1, 0]) }
  stock = extrude(p, 6)
  healed = delete(stock.near([4, 0.5, 3]))
"#,
    )
    .unwrap();
    let b_eq = verify_roundtrip(&eq, 150.0 * PI, 1e-6);
    assert_eq!(b_eq.face_ids().count(), 3);

    // 3. Rotated sketch frame (3-4-5 right triangle rotation in XY, shifted origin).
    // Local point (4, 0.5, 3) -> world (1 + 4*0.6 - 0.5*0.8, 2 + 4*0.8 + 0.5*0.6, 3 + 3) = (3.0, 5.5, 6.0).
    let rotated = build_v2(
        r#"
  frame f = place(origin: [1, 2, 3], z: [0, 0, 1], x: [0.6, 0.8, 0])
  sketch p on f { boundary = ellipse(10, 6) * rect(10, 8, center: [-1, 0]) }
  stock = extrude(p, 6)
  healed = delete(stock.near([3, 5.5, 6]))
"#,
    )
    .unwrap();
    let b_rot = verify_roundtrip(&rotated, expected, 1e-6);
    assert_eq!(b_rot.face_ids().count(), 3);
    // Restored +major apex local (5, 0, 3) -> world (4.0, 6.0, 6.0).
    assert_on_boundary(&b_rot, [4.0, 6.0, 6.0]);

    // 4. 3D planar trim on a standalone extruded ellipse, then delete the cut wall.
    let cut3d = build_v2(
        r#"
  sketch p on xy { boundary = ellipse(10, 6) }
  stock = extrude(p, 6)
  sketch c on xy { trim = rect(4, 10, center: [6, 0]) }
  trimmed = cut(c)
  healed = delete(trimmed.near([4, 0.5, 3]))
"#,
    )
    .unwrap();
    let b_cut3d = verify_roundtrip(&cut3d, expected, 1e-6);
    assert_eq!(b_cut3d.face_ids().count(), 3);

    // 5. Double-sided planar clip with both flat walls deleted simultaneously.
    let double = build_v2(
        r#"
  sketch p on xy { boundary = ellipse(10, 6) * rect(8, 8) }
  stock = extrude(p, 6)
  healed = delete(stock.near([4, 0.5, 3]) + stock.near([-4, -0.5, 3]))
"#,
    )
    .unwrap();
    let b_double = verify_roundtrip(&double, expected, 1e-6);
    assert_eq!(b_double.face_ids().count(), 3);
    assert_on_boundary(&b_double, [5.0, 0.0, 3.0]);
    assert_on_boundary(&b_double, [-5.0, 0.0, 3.0]);
}
