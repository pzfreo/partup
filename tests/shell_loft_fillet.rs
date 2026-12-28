use partup::{AuditOptions, compile, parse};
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::time::Instant;

fn assert_step_roundtrip_valid(compiled: &partup::Compiled, name: &str) -> springrep::topo::Brep {
    let text = compiled.export_step().expect("STEP export");
    let brep = step::read_part(text.as_bytes(), name).expect("STEP readback");
    assert_eq!(brep.solid_ids().count(), 1, "{name}: expected 1 solid");
    assert!(
        check::check(&brep).is_empty(),
        "{name}: STEP readback check errors: {:?}",
        check::check(&brep)
    );
    brep
}

#[test]
fn multi_feature_shell_openings_and_stacked_loft_shells() {
    // 1. Stepped stacked extrusions with multi-feature opening `base.bottom + top.top`
    //    (native `springrep::edit::shell` with exact 2 mm horizontal step ceiling).
    let stepped = r#"partdown 2
part "SteppedShell" {
  sketch s0 on xy(0) { p = rect(40, 30) }
  base = extrude(s0, 10)
  sketch s1 on xy(10) { p = rect(24, 18) }
  top = extrude(s1, 10)
  hollow = shell(open: base.bottom + top.top, wall: 2)
}"#;
    let c_step = compile(&parse(stepped).unwrap(), &BTreeMap::new()).unwrap();
    let expected_step =
        (40.0 * 30.0 * 10.0 + 24.0 * 18.0 * 10.0) - (36.0 * 26.0 * 8.0 + 20.0 * 14.0 * 12.0);
    assert!(
        (c_step.model().measurements().volume - expected_step).abs() < 1e-3,
        "expected {expected_step}, got {}",
        c_step.model().measurements().volume
    );
    let a_step = c_step.audit(&AuditOptions::default());
    assert!(a_step.passed, "audit warnings: {:?}", a_step.warnings);
    assert_eq!(a_step.topology.genus, 1);
    assert_eq!(a_step.topology.voids, 0);
    assert_step_roundtrip_valid(&c_step, "SteppedShell");

    // 2. Multi-feature shell with per-face thickness exception on a different feature.
    let stepped_except = r#"partdown 2
part "SteppedExcept" {
  sketch s0 on xy(0) { p = rect(40, 30) }
  base = extrude(s0, 10)
  sketch s1 on xy(10) { p = rect(24, 18) }
  top = extrude(s1, 10)
  hollow = shell(open: base.bottom + top.top, wall: 2, except: [[top.right, 4]])
}"#;
    let c_exc = compile(&parse(stepped_except).unwrap(), &BTreeMap::new()).unwrap();
    // Increasing `top.right` wall from 2 to 4 mm adds 2 * 14 * 12 = 336 mm³ of solid wall.
    assert!(
        (c_exc.model().measurements().volume - (expected_step + 336.0)).abs() < 1e-3,
        "expected {}, got {}",
        expected_step + 336.0,
        c_exc.model().measurements().volume
    );
    assert_step_roundtrip_valid(&c_exc, "SteppedExcept");

    // 3. Continuous stacked `extrude + tapered loft + extrude` with two-end opening.
    let stacked_open = r#"partdown 2
part "StackedShellOpen" {
  sketch s0 on xy(0) { p = rect(40, 30) }
  base = extrude(s0, 10)
  sketch s1 on xy(10) { p = rect(40, 30) }
  sketch s2 on xy(30) { p = rect(28, 20) }
  mid = loft([s1, s2])
  sketch s3 on xy(30) { p = rect(28, 20) }
  top = extrude(s3, 10)
  hollow = shell(open: base.bottom + top.top, wall: 2)
}"#;
    let c_stack = compile(&parse(stacked_open).unwrap(), &BTreeMap::new()).unwrap();
    // Exact analytical volume: 2640 (base) + 4400 (mid frustum) + 1760 (top) = 8800 mm³.
    assert!(
        (c_stack.model().measurements().volume - 8800.0).abs() < 1e-2,
        "expected 8800.0, got {}",
        c_stack.model().measurements().volume
    );
    let a_stack = c_stack.audit(&AuditOptions::default());
    assert!(a_stack.passed, "audit warnings: {:?}", a_stack.warnings);
    assert_eq!(a_stack.topology.genus, 1);
    assert_eq!(a_stack.topology.voids, 0);
    assert!(a_stack.warnings.iter().all(|w| w.code != "sliver_face"));
    assert_step_roundtrip_valid(&c_stack, "StackedShellOpen");

    // 4. Same stacked body with only `top.top` open (bottom stays closed with 2 mm floor).
    let stacked_cup = r#"partdown 2
part "StackedShellCup" {
  sketch s0 on xy(0) { p = rect(40, 30) }
  base = extrude(s0, 10)
  sketch s1 on xy(10) { p = rect(40, 30) }
  sketch s2 on xy(30) { p = rect(28, 20) }
  mid = loft([s1, s2])
  sketch s3 on xy(30) { p = rect(28, 20) }
  top = extrude(s3, 10)
  hollow = shell(open: top.top, wall: 2)
}"#;
    let c_cup = compile(&parse(stacked_cup).unwrap(), &BTreeMap::new()).unwrap();
    let expected_cup = 8800.0 + 36.0 * 26.0 * 2.0;
    assert!(
        (c_cup.model().measurements().volume - expected_cup).abs() < 1e-2,
        "expected {expected_cup}, got {}",
        c_cup.model().measurements().volume
    );
    let a_cup = c_cup.audit(&AuditOptions::default());
    assert!(a_cup.passed, "audit warnings: {:?}", a_cup.warnings);
    assert_eq!(a_cup.topology.genus, 0);
    assert_step_roundtrip_valid(&c_cup, "StackedShellCup");
}

#[test]
fn two_end_open_lofted_and_smooth_circular_shells() {
    // 1. Multi-section tapered rounded-rect loft opened at both ends.
    let loft_two_open = r#"partdown 2
part "LoftTwoOpen" {
  sketch s0 on xy(0) { p = round(rect(40, 30), 6) }
  sketch s1 on xy(20) { p = round(rect(34, 24), 5) }
  sketch s2 on xy(40) { p = round(rect(28, 20), 4) }
  body = loft([s0, s1, s2])
  sleeve = shell(open: body.bottom + body.top, wall: 2)
}"#;
    let c_loft = compile(&parse(loft_two_open).unwrap(), &BTreeMap::new()).unwrap();
    let a_loft = c_loft.audit(&AuditOptions::default());
    assert!(a_loft.passed, "audit warnings: {:?}", a_loft.warnings);
    assert_eq!(a_loft.topology.genus, 1);
    assert_eq!(a_loft.topology.voids, 0);
    assert!(
        a_loft.warnings.iter().all(|w| w.code != "sliver_face"),
        "unexpected sliver warnings: {:?}",
        a_loft.warnings
    );
    let brep_loft = assert_step_roundtrip_valid(&c_loft, "LoftTwoOpen");
    assert!((measure::volume(&brep_loft) - c_loft.model().measurements().volume).abs() < 1e-2);

    // 2. Three-section smooth circular loft opened at both ends (exact 8 faces: 3 outer +
    //    3 inner NURBS + 2 annular end caps).
    let circ_loft_two_open = r#"partdown 2
part "CircLoftTwoOpen" {
  sketch s0 on xy(0) { c = circle(d: 40) }
  sketch s1 on xy(20) { c = circle(d: 32) }
  sketch s2 on xy(40) { c = circle(d: 36) }
  body = loft([s0, s1, s2])
  sleeve = shell(open: body.bottom + body.top, wall: 2)
}"#;
    let c_circ = compile(&parse(circ_loft_two_open).unwrap(), &BTreeMap::new()).unwrap();
    let a_circ = c_circ.audit(&AuditOptions::default());
    assert!(a_circ.passed, "audit warnings: {:?}", a_circ.warnings);
    assert_eq!(a_circ.topology.genus, 1);
    assert_eq!(a_circ.topology.voids, 0);
    assert_eq!(a_circ.topology.per_solid[0].faces, 8);
    assert!(a_circ.warnings.iter().all(|w| w.code != "sliver_face"));
    assert_step_roundtrip_valid(&c_circ, "CircLoftTwoOpen");

    // 3. Impossible wall thickness consuming the loft is explicitly rejected.
    let too_thick = r#"partdown 2
part "TooThickLoft" {
  sketch s0 on xy(0) { p = round(rect(40, 30), 6) }
  sketch s1 on xy(40) { p = round(rect(28, 20), 4) }
  body = loft([s0, s1])
  sleeve = shell(open: body.bottom + body.top, wall: 12)
}"#;
    assert!(compile(&parse(too_thick).unwrap(), &BTreeMap::new()).is_err());
}

#[test]
fn shell_witness_selects_planar_caps_with_ellipse_and_spline_boundaries() {
    // 1. Elliptic extrusion opened at both caps via `.near(...)` witnesses.
    let witness_ellipse = r#"partdown 2
part "WitnessEllipse" {
  sketch s0 on xy(0) { e = ellipse(40, 24) }
  body = extrude(s0, 30)
  hollow = shell(open: body.near([0, 0, 0]) + body.near([0, 0, 30]), wall: 2)
}"#;
    let c_ell = compile(&parse(witness_ellipse).unwrap(), &BTreeMap::new()).unwrap();
    let a_ell = c_ell.audit(&AuditOptions::default());
    assert!(a_ell.passed, "audit warnings: {:?}", a_ell.warnings);
    assert_eq!(a_ell.topology.genus, 1);
    assert_eq!(a_ell.topology.voids, 0);
    assert_step_roundtrip_valid(&c_ell, "WitnessEllipse");

    // 2. Smooth spline extrusion opened via `.near(...)` witness on its top planar cap.
    let witness_spline = r#"partdown 2
part "WitnessSpline" {
  sketch s0 on xy(0) {
    p = path([20, 0], spline([[10, 14], [0, 16], [-10, 14], [-20, 0]]), line([20, 0]))
  }
  body = extrude(s0, 18)
  hollow = shell(open: body.near([0, 8, 18]), wall: 2)
}"#;
    let c_sp = compile(&parse(witness_spline).unwrap(), &BTreeMap::new()).unwrap();
    let a_sp = c_sp.audit(&AuditOptions::default());
    assert!(a_sp.passed, "audit warnings: {:?}", a_sp.warnings);
    assert_eq!(a_sp.topology.genus, 0);
    assert_step_roundtrip_valid(&c_sp, "WitnessSpline");

    // 3. Witness directly on the ellipse boundary must be rejected cleanly.
    let on_boundary = r#"partdown 2
part "BoundaryEllipse" {
  sketch s0 on xy(0) { e = ellipse(40, 24) }
  body = extrude(s0, 30)
  hollow = shell(open: body.near([20, 0, 0]), wall: 2)
}"#;
    let err = compile(&parse(on_boundary).unwrap(), &BTreeMap::new()).unwrap_err();
    assert!(
        err.message().contains("boundary"),
        "expected boundary witness error, got: {err}"
    );
}

#[test]
fn loft_micro_sliver_cleanup_eliminates_slivers_and_preserves_geometry() {
    // 1. Cross-section near-coincident polar angles (45° vs 45.001°) across differing edge counts.
    let near_aligned = r#"partdown 2
part "NearAlignedLoft" {
  sketch s0 on xy(0) { p = rect(40, 40) }
  sketch s1 on xy(30) { p = turn(ngon(8, across: 36), 22.501 deg) }
  body = loft([s0, s1])
}"#;
    let c1 = compile(&parse(near_aligned).unwrap(), &BTreeMap::new()).unwrap();
    let a1 = c1.audit(&AuditOptions::default());
    assert!(a1.passed, "audit warnings: {:?}", a1.warnings);
    assert!(
        a1.warnings.iter().all(|w| w.code != "sliver_face"),
        "expected zero sliver_face warnings, got: {:?}",
        a1.warnings
    );
    assert_step_roundtrip_valid(&c1, "NearAlignedLoft");

    // 2. Near-full corner rounding leaving a 2e-4 mm straight segment lofted to a circle.
    let near_full = r#"partdown 2
part "NearFullRoundLoft" {
  sketch s0 on xy(0) { p = round(rect(40, 20), 9.9999) }
  sketch s1 on xy(30) { p = circle(d: 20) }
  body = loft([s0, s1])
}"#;
    let c2 = compile(&parse(near_full).unwrap(), &BTreeMap::new()).unwrap();
    let a2 = c2.audit(&AuditOptions::default());
    assert!(a2.passed, "audit warnings: {:?}", a2.warnings);
    assert!(
        a2.warnings.iter().all(|w| w.code != "sliver_face"),
        "expected zero sliver_face warnings, got: {:?}",
        a2.warnings
    );
    assert_step_roundtrip_valid(&c2, "NearFullRoundLoft");
}

#[test]
fn curved_junction_elliptic_handle_fillet_completes_cleanly() {
    let union_only = r#"partdown 2
part "MugUnion" {
  sketch cup_s on xy(0) { c = circle(d: 60) }
  cup = extrude(cup_s, 70)
  sketch h_s on yz(26) { e = move(ellipse(8, 12), by: [0, 55]) }
  handle = revolve(h_s, axis: x, at: 35, angle: 180 deg)
}"#;
    let base = compile(&parse(union_only).unwrap(), &BTreeMap::new()).unwrap();

    let filleted = r#"partdown 2
part "MugFillet" {
  sketch cup_s on xy(0) { c = circle(d: 60) }
  cup = extrude(cup_s, 70)
  sketch h_s on yz(26) { e = move(ellipse(8, 12), by: [0, 55]) }
  handle = revolve(h_s, axis: x, at: 35, angle: 180 deg)
  j = fillet(edges(cup, handle), 2)
}"#;
    let t0 = Instant::now();
    let compiled = compile(&parse(filleted).unwrap(), &BTreeMap::new()).unwrap();
    let elapsed = t0.elapsed().as_secs_f64();
    assert!(
        elapsed < 30.0,
        "curved-junction fillet should complete promptly (not stall >100s), took {elapsed:.2}s"
    );
    assert!(
        compiled.model().measurements().volume > base.model().measurements().volume + 20.0,
        "concave junction fillet must add material"
    );
    let audit = compiled.audit(&AuditOptions::default());
    assert!(audit.passed, "audit warnings: {:?}", audit.warnings);
    assert!(audit.warnings.is_empty(), "warnings: {:?}", audit.warnings);
    assert_step_roundtrip_valid(&compiled, "MugFillet");
}

#[test]
fn review_regressions_shallow_collar_descending_xz_nonconvex_holed_witness_and_circular_stack() {
    // 1. Wide, shallow two-end open tapered collar where `wall >= depth` (no floor/roof!).
    let shallow_collar = r#"partdown 2
part "ShallowCollar" {
  sketch s0 on xy(0) { p = round(rect(100, 100), 10) }
  sketch s1 on xy(5) { p = round(rect(96, 96), 10) }
  body = loft([s0, s1])
  collar = shell(open: body.bottom + body.top, wall: 6)
}"#;
    let c_col = compile(&parse(shallow_collar).unwrap(), &BTreeMap::new()).unwrap();
    let a_col = c_col.audit(&AuditOptions::default());
    assert!(a_col.passed, "audit warnings: {:?}", a_col.warnings);
    assert_eq!(a_col.topology.genus, 1);
    assert_step_roundtrip_valid(&c_col, "ShallowCollar");

    // 2. Descending-station (`z = 40 -> 0`) and `xz`-plane loft shells (one-end and two-end).
    let desc_two_open = r#"partdown 2
part "DescLoftShell" {
  sketch s0 on xy(40) { p = round(rect(28, 20), 4) }
  sketch s1 on xy(20) { p = round(rect(34, 24), 5) }
  sketch s2 on xy(0) { p = round(rect(40, 30), 6) }
  body = loft([s0, s1, s2])
  sleeve = shell(open: body.bottom + body.top, wall: 2)
}"#;
    let c_desc = compile(&parse(desc_two_open).unwrap(), &BTreeMap::new()).unwrap();
    let a_desc = c_desc.audit(&AuditOptions::default());
    assert!(a_desc.passed, "audit warnings: {:?}", a_desc.warnings);
    assert_eq!(a_desc.topology.genus, 1);
    assert_step_roundtrip_valid(&c_desc, "DescLoftShell");

    let xz_one_open = r#"partdown 2
part "XzLoftShell" {
  sketch s0 on xz(0) { p = rect(30, 24) }
  sketch s1 on xz(20) { p = rect(22, 18) }
  body = loft([s0, s1])
  cup = shell(open: body.end, wall: 2)
}"#;
    let c_xz = compile(&parse(xz_one_open).unwrap(), &BTreeMap::new()).unwrap();
    let a_xz = c_xz.audit(&AuditOptions::default());
    assert!(a_xz.passed, "audit warnings: {:?}", a_xz.warnings);
    assert_eq!(a_xz.topology.genus, 0);
    assert_step_roundtrip_valid(&c_xz, "XzLoftShell");

    // 3. Stacked circular `extrude + conical loft + extrude` uses native `springrep::edit::shell`
    //    (never fits a global overshooting cubic spline across cylinder-cone kinks).
    let circ_stack = r#"partdown 2
part "CircStack" {
  sketch s0 on xy(0) { c = circle(d: 40) }
  base = extrude(s0, 10)
  sketch s1 on xy(10) { c = circle(d: 40) }
  sketch s2 on xy(20) { c = circle(d: 20) }
  mid = loft([s1, s2])
  sketch s3 on xy(20) { c = circle(d: 20) }
  top = extrude(s3, 10)
  hollow = shell(open: base.bottom + top.top, wall: 2)
}"#;
    let c_cs = compile(&parse(circ_stack).unwrap(), &BTreeMap::new()).unwrap();
    let a_cs = c_cs.audit(&AuditOptions::default());
    assert!(a_cs.passed, "audit warnings: {:?}", a_cs.warnings);
    assert_eq!(a_cs.topology.genus, 1);
    assert_step_roundtrip_valid(&c_cs, "CircStack");

    // 4. Closed `shell(wall: 2)` on a simple loft falls through cleanly (no panic/misrouting).
    let closed_loft = r#"partdown 2
part "ClosedLoftShell" {
  sketch s0 on xy(0) { p = rect(30, 30) }
  sketch s1 on xy(20) { p = rect(20, 20) }
  body = loft([s0, s1])
  hollow = shell(wall: 2)
}"#;
    let c_cl = compile(&parse(closed_loft).unwrap(), &BTreeMap::new()).unwrap();
    let a_cl = c_cl.audit(&AuditOptions::default());
    assert!(a_cl.passed, "audit warnings: {:?}", a_cl.warnings);
    assert_eq!(a_cl.topology.voids, 1);

    // 5. Non-convex (notched rectangle) loft never twists via star-shaped connection clustering.
    let non_convex = r#"partdown 2
part "NonConvexLoft" {
  sketch s0 on xy(0) { p = rect(40, 40) - move(rect(16, 16), by: [12, 12]) }
  sketch s1 on xy(25) { p = rect(32, 32) - move(rect(12, 12), by: [10, 10]) }
  body = loft([s0, s1])
}"#;
    let c_nc = compile(&parse(non_convex).unwrap(), &BTreeMap::new()).unwrap();
    assert_step_roundtrip_valid(&c_nc, "NonConvexLoft");

    // 6. Holed planar cap with ellipse outer loop + circular inner hole: interior witness
    //    succeeds, hole-interior witness fails, and sub-10-micron interior witness succeeds.
    let holed_ellipse_ok = r#"partdown 2
part "HoledEllipseOk" {
  sketch s0 on xy(0) { e = ellipse(40, 24) - circle(d: 10) }
  body = extrude(s0, 20)
  hollow = shell(open: body.near([19.999995, 0, 20]), wall: 2)
}"#;
    let c_he = compile(&parse(holed_ellipse_ok).unwrap(), &BTreeMap::new()).unwrap();
    assert_step_roundtrip_valid(&c_he, "HoledEllipseOk");

    let holed_ellipse_in_hole = r#"partdown 2
part "HoledEllipseHole" {
  sketch s0 on xy(0) { e = ellipse(40, 24) - circle(d: 10) }
  body = extrude(s0, 20)
  hollow = shell(open: body.near([0, 0, 20]), wall: 2)
}"#;
    assert!(compile(&parse(holed_ellipse_in_hole).unwrap(), &BTreeMap::new()).is_err());

    let holed_ellipse_outside = r#"partdown 2
part "HoledEllipseOut" {
  sketch s0 on xy(0) { e = ellipse(40, 24) - circle(d: 10) }
  body = extrude(s0, 20)
  hollow = shell(open: body.near([20.000005, 0, 20]), wall: 2)
}"#;
    assert!(compile(&parse(holed_ellipse_outside).unwrap(), &BTreeMap::new()).is_err());
}
