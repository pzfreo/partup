//! Clean-room integration tests for December 31, 2026 Track A syntax coverage (#326).
//! All fixtures are original minimal reductions with independently derived geometry.

use partup::{CompileOptions, compile, compile_report, evaluate, parse};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn compile_ok(src: &str) -> partup::Compiled {
    let part = parse(src).unwrap_or_else(|e| panic!("parse failed: {e}\nsource:\n{src}"));
    compile(&part, &BTreeMap::new())
        .unwrap_or_else(|e| panic!("compile failed: {e}\nsource:\n{src}"))
}

fn compile_with_checks(src: &str) -> partup::Result<partup::Compiled> {
    let part = parse(src)?;
    compile_report(&part, &BTreeMap::new())
}

#[test]
fn thread_pilots_m2_and_m2_5_and_error_message() {
    let src = r#"partdown 2
part "MicroTaps" {
    sketch s on xy { p = rect(30, 12) }
    plate = extrude(s, 5)
    t2 = hole(plate.top, at: [-6, 0], thread: "M2")
    t25 = hole(plate.top, at: [6, 0], thread: "M2.5")
}"#;
    let compiled = compile_ok(src);
    let m = compiled.model();
    assert_eq!(m.metadata.threads.get("t2").map(String::as_str), Some("M2"));
    assert_eq!(
        m.metadata.threads.get("t25").map(String::as_str),
        Some("M2.5")
    );
    // ISO 2306 coarse tapping-drill diameters: M2 -> 1.6 mm (r=0.8), M2.5 -> 2.05 mm (r=1.025).
    let expected_vol = 30.0 * 12.0 * 5.0 - PI * 5.0 * (0.8_f64.powi(2) + 1.025_f64.powi(2));
    let actual_vol = m.measurements().volume;
    assert!(
        (actual_vol - expected_vol).abs() < 1e-4,
        "volume mismatch: got {actual_vol}, expected {expected_vol}"
    );

    let bad = r#"partdown 2
part "BadTap" {
    sketch s on xy { p = rect(20, 20) }
    plate = extrude(s, 5)
    t = hole(plate.top, at: [0, 0], thread: "M1.6")
}"#;
    let err = parse(bad).unwrap_err();
    assert!(
        err.message()
            .contains("supported M2, M2.5, M3, M4, M5, M6, M8, M10, M12"),
        "unexpected error: {err}"
    );
}

#[test]
fn metadata_in_place_infill_percent_and_part_warnings() {
    let src = r#"partdown 3
part "PrintInPlaceFrame" {
    material "PETG" (density: 1.27 g/cm3)
    made by print(walls: 4, infill: 25%, in_place: true, piece: "frame")
    warning "Keep hinge clearance at least 0.3 mm"
    sketch s on xy { p = rect(20, 10) }
    body = extrude(s, 4)
    warning "Print flat without brim"
}"#;
    let compiled = compile_ok(src);
    let m = compiled.model();
    let step = &m.metadata.routes[0].steps[0];
    assert_eq!(step.walls, Some(4));
    assert_eq!(step.infill_percent, Some(25.0));
    assert_eq!(step.in_place, Some(true));
    assert_eq!(step.piece.as_deref(), Some("frame"));
    assert_eq!(
        m.metadata.warnings,
        vec![
            "Keep hinge clearance at least 0.3 mm",
            "Print flat without brim",
        ]
    );
    let warnings = compiled.warnings();
    assert_eq!(warnings.len(), 2);
    assert_eq!(warnings[0].message, "Keep hinge clearance at least 0.3 mm");
    assert!(warnings[0].byte.is_some());
    assert_eq!(warnings[1].message, "Print flat without brim");
    assert!(warnings[1].byte.is_some());

    // Boundary percentages 0% and 100% succeed; 101% and duplicate in_place fail.
    for pct in ["0%", "100%", "40"] {
        let ok_src = format!(
            r#"partdown 2 part "P" {{
                made by print(walls: 2, infill: {pct}, in_place: false)
                sketch s on xy {{ p = rect(10, 10) }}
                b = extrude(s, 2)
            }}"#
        );
        let c = compile_ok(&ok_src);
        assert_eq!(c.model().metadata.routes[0].steps[0].in_place, Some(false));
    }
    let bad_pct = r#"partdown 2 part "P" {
        made by print(walls: 2, infill: 101%)
        sketch s on xy { p = rect(10, 10) }
        b = extrude(s, 2)
    }"#;
    assert!(parse(bad_pct).is_err());

    let dup_in_place = r#"partdown 2 part "P" {
        made by print(in_place: true, in_place: false)
        sketch s on xy { p = rect(10, 10) }
        b = extrude(s, 2)
    }"#;
    assert!(parse(dup_in_place).is_err());
}

#[test]
fn text_font_sans_builds_and_is_distinct_from_bold_and_serif() {
    let build_font = |font: &str| {
        let src = format!(
            r#"partdown 2
part "Badge" {{
    sketch base on xy {{ p = rect(40, 20) }}
    plate = extrude(base, 4)
    sketch label on plate.top {{
        txt = text("H2", height: 8, font: {font}, at: [0, 0], align: center)
    }}
    raised = extrude(label, 1)
}}"#
        );
        compile_ok(&src)
    };
    let sans = build_font("sans");
    let bold = build_font("bold");
    let serif = build_font("serif");

    assert_eq!(
        sans.model().metadata.lettering.get("label.txt"),
        Some(&("sans".to_string(), "H2".to_string()))
    );
    let base_vol = 40.0 * 20.0 * 4.0;
    let v_sans = sans.model().measurements().volume - base_vol;
    let v_bold = bold.model().measurements().volume - base_vol;
    let v_serif = serif.model().measurements().volume - base_vol;
    assert!(v_sans > 5.0, "expected visible sans glyphs, got {v_sans}");
    assert!(
        v_sans < v_bold - 1.0,
        "sans ({v_sans}) should have lighter strokes than bold ({v_bold})"
    );
    assert!(
        (v_sans - v_serif).abs() > 0.1,
        "sans ({v_sans}) should differ from serif ({v_serif})"
    );
    assert!(sans.export_step().unwrap().contains("ISO-10303-21"));

    let bad_src = r#"partdown 2
part "BadFont" {
    sketch base on xy { p = rect(30, 15) }
    plate = extrude(base, 4)
    sketch label on plate.top {
        txt = text("A", height: 6, font: mono, at: [0, 0], align: center)
    }
    raised = extrude(label, 1)
}"#;
    let err = evaluate(&parse(bad_src).unwrap(), &BTreeMap::new()).unwrap_err();
    assert!(
        err.message().contains("bold, sans, or serif"),
        "unexpected font error: {err}"
    );
}

#[test]
fn hole_inline_place_through_blind_countersink_and_v3_inches() {
    // 1. Through hole drilled along -Y from an explicit place(...) outside the block.
    let through_src = r#"partdown 2
part "PlacedThrough" {
    sketch s on xy { p = rect(40, 30) }
    block = extrude(s, 20)
    cross = hole(place(origin: [0, 25, 10], z: [0, 1, 0], x: [1, 0, 0]), at: [0, 0], d: 6)
}"#;
    let through_vol = compile_ok(through_src).model().measurements().volume;
    let expected_through = 40.0 * 30.0 * 20.0 - PI * 3.0_f64.powi(2) * 30.0;
    assert!(
        (through_vol - expected_through).abs() < 1e-3,
        "through placed hole volume {through_vol} vs {expected_through}"
    );

    // 2. Blind hole drilled into the -X face along +X (z = [-1, 0, 0] -> drills along -z = [+1, 0, 0]).
    let blind_src = r#"partdown 2
part "PlacedBlind" {
    sketch s on xy { p = rect(40, 30) }
    block = extrude(s, 20)
    mouth = hole(place(origin: [-20, 0, 10], z: [-1, 0, 0], x: [0, 1, 0]), at: [0, 0], d: 6, depth: 8)
}"#;
    let blind_vol = compile_ok(blind_src).model().measurements().volume;
    let expected_blind = 40.0 * 30.0 * 20.0 - PI * 3.0_f64.powi(2) * 8.0;
    assert!(
        (blind_vol - expected_blind).abs() < 1e-3,
        "blind placed hole volume {blind_vol} vs {expected_blind}"
    );

    // 3. Multi-center countersunk blind hole with omitted x: axis on place(...).
    let csink_src = r#"partdown 2
part "PlacedCountersink" {
    sketch s on xy { p = rect(40, 20) }
    block = extrude(s, 15)
    bores = hole(place(origin: [0, 0, 15], z: [0, 0, 1]), at: [[-8, 0], [8, 0]], d: 4, depth: 10, countersink_d: 8)
}"#;
    let csink_vol = compile_ok(csink_src).model().measurements().volume;
    // 90 deg countersink from r=4 down to r=2 has height h_cone = 2, plus cylinder r=2 for remaining 8 mm.
    let frustum = (PI * 2.0 / 3.0) * (16.0 + 8.0 + 4.0);
    let shank = PI * 4.0 * 8.0;
    let expected_csink = 40.0 * 20.0 * 15.0 - 2.0 * (frustum + shank);
    assert!(
        (csink_vol - expected_csink).abs() < 1e-3,
        "countersink placed hole volume {csink_vol} vs {expected_csink}"
    );

    // 4. Partdown 3 inches inside hole(place(...)).
    let inch_src = r#"partdown 3
part "InchPlaced" {
    sketch s on xy { p = rect(2 inch, 1 inch) }
    block = extrude(s, 1 inch)
    pivot = hole(place(origin: [0, 2 inch, 0.5 inch], z: [0, 1, 0], x: [1, 0, 0]), at: [0, 0], d: 0.5 inch)
}"#;
    let inch_vol = compile_ok(inch_src).model().measurements().volume;
    let inch = 25.4_f64;
    let expected_inch = (2.0 * inch) * inch * inch - PI * (0.25 * inch).powi(2) * inch;
    assert!(
        (inch_vol - expected_inch).abs() < 1e-2,
        "inch placed hole volume {inch_vol} vs {expected_inch}"
    );
}

#[test]
fn cap_wall_edge_selection_both_orders_and_summed_caps() {
    // 1. Chamfer edges(bore.wall, ring.bottom) and edges(bore.wall, ring.top).
    let src = r#"partdown 2
part "LockCollar" {
    sketch s on xy { p = circle(d: 28 mm) }
    ring = extrude(s, 10 mm)
    bore = hole(ring.top, at: [0, 0], d: 12 mm)
    lead_in = chamfer(edges(bore.wall, ring.bottom), 1 mm)
    top_relief = chamfer(edges(bore.wall, ring.top), 1.5 mm)
}"#;
    let vol = compile_ok(src).model().measurements().volume;
    let r_out = 14.0_f64;
    let r_in = 6.0_f64;
    let base = PI * (r_out * r_out - r_in * r_in) * 10.0;
    // Chamfer of size c on an internal circular rim of radius r removes a triangular annulus:
    // integral_{0}^{c} pi * ((r + c - z)^2 - r^2) dz = pi * c^2 * (r + c / 3).
    let bevel = |c: f64| PI * c * c * (r_in + c / 3.0);
    let expected = base - bevel(1.0) - bevel(1.5);
    assert!(
        (vol - expected).abs() < 1e-3,
        "chamfer volume mismatch: got {vol}, expected {expected}"
    );

    // 2. Reversed order: fillet(edges(ring.top, bore.wall), 1 mm) + edges(ring.bottom, bore.wall).
    let rev_src = r#"partdown 2
part "FilletCollar" {
    sketch s on xy { p = circle(d: 28 mm) }
    ring = extrude(s, 10 mm)
    bore = hole(ring.top, at: [0, 0], d: 12 mm)
    f_top = fillet(edges(ring.top, bore.wall), 1 mm)
    f_bot = fillet(edges(ring.bottom, bore.wall), 1 mm)
}"#;
    let rev_vol = compile_ok(rev_src).model().measurements().volume;
    // Quarter-circle fillet of radius f on internal radius r removes:
    // 2*pi * integral_{0}^{f} ... = (1 - pi/4)*f^2 * 2*pi*(r + f) - ... exact Pappus centroid!
    // Area of concave spandrel = (1 - pi/4) * f^2, centroid distance from corner = f * (1/2 - (1 - 4/(3*pi))*pi/4 / (1 - pi/4))
    // Equivalently: V_spandrel = pi * f * ( (r+f)^2 - r^2 ) - volume of quarter-torus?
    // Direct integral: int_{0}^{f} pi * ((r + f - sqrt(f^2 - y^2))^2 - r^2) dy
    // = 2*pi * ((1 - pi/4)*r*f^2 + (5/6 - pi/4)*f^3) ... let's verify:
    // expand (r+f - s)^2 - r^2 = 2*r*(f - s) + (f - s)^2 where s = sqrt(f^2 - y^2)
    // int_0^f (f - s) dy = f^2 - pi*f^2/4 = (1 - pi/4)*f^2
    // int_0^f (f - s)^2 dy = int_0^f (f^2 - 2*f*s + f^2 - y^2) dy = (5/3 - pi/2)*f^3
    // So V_removed = pi * (2*r*(1 - pi/4)*f^2 + (5/3 - pi/2)*f^3).
    let f = 1.0_f64;
    let fillet_removed =
        PI * (2.0 * r_in * (1.0 - PI / 4.0) * f * f + (5.0 / 3.0 - PI / 2.0) * f.powi(3));
    let expected_rev = base - 2.0 * fillet_removed;
    assert!(
        (rev_vol - expected_rev).abs() < 1e-2,
        "reversed fillet volume mismatch: got {rev_vol}, expected {expected_rev}"
    );

    // 3. Summed caps: edges(bore.wall, ring.top + ring.bottom).
    let sum_src = r#"partdown 2
part "SummedCollar" {
    sketch s on xy { p = circle(d: 28 mm) }
    ring = extrude(s, 10 mm)
    bore = hole(ring.top, at: [0, 0], d: 12 mm)
    both = chamfer(edges(bore.wall, ring.top + ring.bottom), 1 mm)
}"#;
    let sum_vol = compile_ok(sum_src).model().measurements().volume;
    let expected_sum = base - 2.0 * bevel(1.0);
    assert!(
        (sum_vol - expected_sum).abs() < 1e-3,
        "summed caps volume mismatch: got {sum_vol}, expected {expected_sum}"
    );
}

#[test]
fn volume_units_and_dimensional_arithmetic() {
    let src = r#"partdown 3
part "VolumeMath" {
    param measured = 20 mL in 15..25 mL "Measured 20 mL reference"
    param tank: volume = 0.5 L in 0.2..1 L
    let dose = 5 mL * (20 mL / measured)
    let block_vol = 10 mm * 10 mm * 10 mm
    let total_vol = dose + block_vol + 500 mm3 + 0.5 cm3
    let cross_area = 20 mm * 20 mm
    let height = total_vol / cross_area
    let unused_ratio = tank / measured
    sketch s on xy { p = rect(20 mm, 20 mm) }
    body = extrude(s, height)
}"#;
    let compiled = compile_ok(src);
    let m = compiled.model();
    assert_eq!(m.parameters[0].kind, partup::ir::ParameterType::Volume);
    assert!((m.parameters[0].value - 20_000.0).abs() < 1e-9);
    assert_eq!(m.parameters[1].kind, partup::ir::ParameterType::Volume);
    assert!((m.parameters[1].value - 500_000.0).abs() < 1e-9);
    // total_vol = 5000 + 1000 + 500 + 500 = 7000 mm3; cross_area = 400 mm2; height = 17.5 mm.
    assert!(
        (m.first.height - 17.5).abs() < 1e-9,
        "expected height 17.5 mm, got {}",
        m.first.height
    );

    // Override volume parameter in canonical mm3 (25_000 mm3 = 25 mL -> dose = 4000 -> total = 6000 -> h = 15 mm).
    let part = parse(src).unwrap();
    let mut ov = BTreeMap::new();
    ov.insert("measured".to_string(), 25_000.0);
    let over = evaluate(&part, &ov).unwrap();
    assert!((over.first.height - 15.0).abs() < 1e-9);

    // Incompatible dimensions fail.
    let bad = r#"partdown 3
part "BadDim" {
    let x = 5 mL + 10 mm
    sketch s on xy { p = rect(10, 10) }
    b = extrude(s, 5)
}"#;
    assert!(evaluate(&parse(bad).unwrap(), &BTreeMap::new()).is_err());
}

#[test]
fn capacity_check_shelled_bin_revolved_cup_fins_and_leak_cases() {
    // 1. Shelled rectangular bin: outer 64x54x52, wall 2 -> inner 60x50x50 = 150,000 mm3 = 150 mL.
    let bin_src = r#"partdown 3
part "DeskBin" {
    sketch s on xy { p = rect(64 mm, 54 mm) }
    rim = extrude(s, 52 mm)
    hollow = shell(open: rim.end, wall: 2 mm)
    check capacity(rim.end) >= 149 mL
    check capacity(rim.end) >= 151 mL
}"#;
    let bin_rep = compile_with_checks(bin_src).unwrap();
    let checks = &bin_rep.model().checks;
    assert_eq!(checks.len(), 2);
    assert_eq!(checks[0].kind, "capacity");
    assert!(
        checks[0].passed,
        "expected 150 mL >= 149 mL to pass: {:?}",
        checks[0]
    );
    assert!(
        !checks[1].passed,
        "expected 150 mL >= 151 mL to fail: {:?}",
        checks[1]
    );
    let measured = checks[0].measured.unwrap();
    assert!(
        (measured - 150_000.0).abs() < 50.0,
        "shelled bin capacity {measured} mm3 vs exact 150000 mm3"
    );

    // Enforcing checks fails when >= 151 mL is not satisfied.
    assert!(compile(&parse(bin_src).unwrap(), &BTreeMap::new()).is_err());

    // 2. Revolved cylindrical cup on xz about axis: y: inner R = 20 mm, inner H = 40 mm.
    //    Exact capacity = pi * 20^2 * 40 = 50,265.482 mm3 = 50.265 mL.
    let cup_src = r#"partdown 3
part "MeasureCup" {
    sketch prof on xz {
        p = polygon([
            [0, 0], [22, 0], [22, 42], [20, 42], [20, 2], [0, 2]
        ])
    }
    cup = revolve(prof, axis: y)
    check capacity(cup.top) >= 50 mL
}"#;
    let cup_compiled = compile_ok(cup_src);
    let exact_cup = PI * 20.0_f64.powi(2) * 40.0;
    let cup_measured = cup_compiled.model().checks[0].measured.unwrap();
    assert!(cup_compiled.model().checks[0].passed);
    assert!(
        (cup_measured - exact_cup).abs() / exact_cup < 0.002,
        "revolved cup capacity {cup_measured} vs exact {exact_cup}"
    );

    // 3. Revolved cup with internal central boss (r = 5 mm, h = 20 mm -> displaces 1570.796 mm3).
    let fin_cup_src = r#"partdown 3
part "BossCup" {
    sketch prof on xz {
        p = polygon([
            [0, 0], [22, 0], [22, 42], [20, 42], [20, 2], [0, 2]
        ])
    }
    cup = revolve(prof, axis: y)
    sketch post_sk on xy(2) { c = circle(r: 5 mm) }
    boss = extrude(post_sk, 20 mm)
    check capacity(cup.top) >= 48 mL
}"#;
    let fin_compiled = compile_ok(fin_cup_src);
    let exact_fin_cup = exact_cup - PI * 5.0_f64.powi(2) * 20.0;
    let fin_measured = fin_compiled.model().checks[0].measured.unwrap();
    assert!(
        (fin_measured - exact_fin_cup).abs() / exact_fin_cup < 0.002,
        "cup with internal boss capacity {fin_measured} vs exact {exact_fin_cup}"
    );

    // 4. Open-ended through-tube (open at BOTH top and bottom) holds 0 mL.
    let tube_src = r#"partdown 3
part "OpenTube" {
    sketch s on xy { p = circle(r: 22 mm) - circle(r: 20 mm) }
    pipe = extrude(s, 40 mm)
    check capacity(pipe.top) >= 1 mL
}"#;
    let tube_rep = compile_with_checks(tube_src).unwrap();
    assert!(!tube_rep.model().checks[0].passed);
    assert!(
        tube_rep.model().checks[0].measured.unwrap() < 1e-3,
        "open through-tube should hold 0 mm3, got {:?}",
        tube_rep.model().checks[0]
    );

    // 5. Cup with a bottom drain hole holds 0 mL.
    let drain_src = r#"partdown 3
part "DrainCup" {
    sketch s on xy { p = rect(50 mm, 50 mm) }
    body = extrude(s, 40 mm)
    hollow = shell(open: body.top, wall: 3 mm)
    drain = hole(body.bottom, at: [0, 0], d: 6 mm)
    check capacity(body.top) >= 1 mL
}"#;
    let drain_rep = compile_with_checks(drain_src).unwrap();
    assert!(!drain_rep.model().checks[0].passed);
    assert!(
        drain_rep.model().checks[0].measured.unwrap() < 1e-3,
        "cup with bottom drain hole should hold 0 mm3, got {:?}",
        drain_rep.model().checks[0]
    );

    // 6. Solid block with no cavity holds 0 mL.
    let solid_src = r#"partdown 3
part "SolidBlock" {
    sketch s on xy { p = rect(30 mm, 30 mm) }
    block = extrude(s, 30 mm)
    check capacity(block.top) >= 1 mL
}"#;
    let solid_rep = compile_with_checks(solid_src).unwrap();
    assert!(!solid_rep.model().checks[0].passed);
    assert_eq!(solid_rep.model().checks[0].measured, Some(0.0));

    // 7. Closed sealed shell (no opening at rim) holds 0 mL.
    let sealed_src = r#"partdown 3
part "SealedBox" {
    sketch s on xy { p = rect(40 mm, 40 mm) }
    block = extrude(s, 40 mm)
    cavity = shell(wall: 3 mm)
    check capacity(block.top) >= 1 mL
}"#;
    let sealed_rep = compile_with_checks(sealed_src).unwrap();
    assert!(!sealed_rep.model().checks[0].passed);
    assert!(
        sealed_rep.model().checks[0].measured.unwrap() < 1e-3,
        "sealed box should hold 0 mm3, got {:?}",
        sealed_rep.model().checks[0]
    );

    // 8. Non-volume unit on capacity check is rejected.
    let bad_unit = r#"partdown 3
part "BadCapUnit" {
    sketch s on xy { p = rect(40 mm, 40 mm) }
    block = extrude(s, 40 mm)
    check capacity(block.top) >= 10 mm
}"#;
    assert!(compile_with_checks(bad_unit).is_err());
}

#[test]
fn ap242_pmi_flatness_plus_minus_and_plural_walls() {
    let src = r#"partdown 2
part "PmiHousing" {
    sketch s on xy { p = rect(60, 40) }
    base = extrude(s, 12)
    sketch pin_sk on base.top { c = circle(d: 10) }
    pin = extrude(pin_sk, 14)
    sketch seat_sk on base.top { c = move(circle(d: 14), by: [16, 0]) }
    seat = cut(seat_sk, depth: 6)
    datum A = face(base.bottom)
    tolerance base_flat = flatness(base.start, within: 0.1 mm)
    tolerance pin_fit = size(pin.sides, plus: 0, minus: 0.03 mm)
    tolerance seat_size = size(seat.walls, plus: 0.02 mm, minus: 0.01 mm)
    tolerance seat_axis = position(seat.walls, within: 0.03 mm, from: [A])
}"#;
    let compiled = compile_ok(src);
    let m = compiled.model();
    assert_eq!(m.pmi.datums.len(), 1);
    assert_eq!(m.pmi.flatness.len(), 1);
    assert!((m.pmi.flatness[0].within - 0.1).abs() < 1e-9);
    assert_eq!(m.pmi.size_deviations.len(), 2);
    assert!(!m.pmi.size_deviations[0].internal);
    assert_eq!(m.pmi.size_deviations[0].plus, 0.0);
    assert!((m.pmi.size_deviations[0].minus - 0.03).abs() < 1e-9);
    assert!(m.pmi.size_deviations[1].internal);
    assert_eq!(m.pmi.position.as_ref().unwrap().feature, "seat");

    // Auto-selects AP242 and passes haecceity readback verification inside export_step().
    #[cfg(feature = "ap242")]
    {
        let step_text = compiled.export_step().unwrap();
        assert!(step_text.contains("AP242") || step_text.contains("FLATNESS_TOLERANCE"));

        #[cfg(feature = "survey")]
        {
            let report = partup::survey_step_bytes(step_text.as_bytes(), "PmiHousing").unwrap();
            let pmi = &report.pmi;
            assert!(pmi.has_pmi);
            assert!(
                pmi.findings.is_empty(),
                "unexpected PMI findings: {:?}",
                pmi.findings
            );
            assert_eq!(pmi.datums.len(), 1);
            assert_eq!(pmi.datums[0].label, "A");
            assert_eq!(pmi.dimensions.len(), 2, "dimensions: {:?}", pmi.dimensions);
            assert!(
                pmi.dimensions
                    .iter()
                    .any(|d| d.summary.contains("Ø10.") && d.summary.contains("-0.03 mm")),
                "missing asymmetric pin deviation in {:?}",
                pmi.dimensions
            );
            assert!(
                pmi.dimensions.iter().any(|d| d.summary.contains("Ø14.")
                    && d.summary.contains("+0.02 mm")
                    && d.summary.contains("-0.01 mm")),
                "missing bilateral seat deviation in {:?}",
                pmi.dimensions
            );
            assert!(
                pmi.tolerances
                    .iter()
                    .any(|t| t.kind == "tolerance:flatness" && t.summary.contains("0.1 mm")),
                "missing flatness tolerance in {:?}",
                pmi.tolerances
            );
            assert!(
                pmi.tolerances
                    .iter()
                    .any(|t| t.kind == "tolerance:position" && t.summary.contains("0.03 mm")),
                "missing position tolerance in {:?}",
                pmi.tolerances
            );
        }
    }

    // Invalid plus/minus combinations are rejected cleanly.
    for bad_tol in [
        "tolerance b = size(pin.sides, plus: 0, minus: 0)",
        "tolerance b = size(pin.sides, plus: -0.01 mm, minus: 0.02 mm)",
        "tolerance b = flatness(pin.sides, within: 0.1 mm)",
    ] {
        let bad = format!(
            r#"partdown 2
part "BadPmi" {{
    sketch s on xy {{ p = rect(30, 30) }}
    base = extrude(s, 10)
    sketch ps on base.top {{ c = circle(d: 8) }}
    pin = extrude(ps, 10)
    {bad_tol}
}}"#
        );
        let part = parse(&bad).unwrap();
        assert!(
            compile_at_opt(&part).is_err(),
            "expected rejection for: {bad_tol}"
        );
    }
}

fn compile_at_opt(part: &partup::ast::Part) -> partup::Result<partup::Compiled> {
    partup::compile_at_with_options(
        part,
        &BTreeMap::new(),
        std::path::Path::new("inline.part"),
        CompileOptions::default(),
    )
}

#[test]
fn cli_check_and_info_surface_part_warnings_and_capacity_checks() {
    let dir = std::env::temp_dir().join(format!("partup_dec31_a_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let part_path = dir.join("vessel.part");
    std::fs::write(
        &part_path,
        r#"partdown 3
part "CliVessel" {
    made by print(walls: 4, infill: 20%, in_place: true)
    warning "Check seam watertightness"
    sketch s on xy { p = rect(54 mm, 54 mm) }
    rim = extrude(s, 42 mm)
    hollow = shell(open: rim.end, wall: 2 mm)
    check capacity(rim.end) >= 95 mL
}"#,
    )
    .unwrap();

    let bin = env!("CARGO_BIN_EXE_partup");
    let check_out = std::process::Command::new(bin)
        .args(["check", part_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        check_out.status.success(),
        "partup check failed: stderr={}\nstdout={}",
        String::from_utf8_lossy(&check_out.stderr),
        String::from_utf8_lossy(&check_out.stdout)
    );
    let check_json: serde_json::Value = serde_json::from_slice(&check_out.stdout).unwrap();
    assert_eq!(check_json["ok"], true);
    let checks = check_json["checks"].as_array().unwrap();
    assert!(
        checks
            .iter()
            .any(|c| c["kind"] == "capacity" && c["passed"] == true),
        "expected passing capacity check in CLI JSON: {check_json}"
    );
    let warnings = check_json["warnings"].as_array().unwrap();
    assert!(
        warnings.iter().any(|w| w
            .as_str()
            .unwrap_or("")
            .contains("Check seam watertightness")),
        "expected part warning in CLI check JSON: {check_json}"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn capacity_oblique_placed_draft_revolve_shell_and_lateral_openings() {
    // 1. Oblique 45-deg Motion::Placed shelled box: 34x24x32, wall 2 -> inner 30x20x30 = 18,000 mm3.
    let oblique_src = r#"partdown 3
part "ObliqueBin" {
    sketch s on place(origin: [0, 0, 0], z: [1, 0, 1], x: [0, 1, 0]) {
        p = rect(24 mm, 34 mm)
    }
    bin = extrude(s, 32 mm)
    hollow = shell(open: bin.end, wall: 2 mm)
    check capacity(bin.end) >= 17.5 mL
}"#;
    let ob = compile_ok(oblique_src);
    let ob_meas = ob.model().checks[0].measured.unwrap();
    assert!(
        (ob_meas - 18_000.0).abs() / 18_000.0 < 0.005,
        "oblique placed shelled box capacity {ob_meas} vs 18000"
    );

    // 2. Motion::Draft shelled cup: 44x44 base, height 32, draft 5 deg inward, wall 2 mm.
    let draft_src = r#"partdown 3
part "DraftedCup" {
    sketch s on xy { p = rect(44 mm, 44 mm) }
    cup = extrude(s, 32 mm, draft: 5 deg)
    hollow = shell(open: cup.end, wall: 2 mm)
    check capacity(cup.end) >= 30 mL
}"#;
    let dr = compile_ok(draft_src);
    let dr_meas = dr.model().checks[0].measured.unwrap();
    let theta = 5.0_f64.to_radians();
    // Outer square side at height z is 44 - 2*z*tan(theta); normal wall 2 mm offsets each
    // side horizontally by 2/cos(theta); inner floor is at z = 2, rim at z = 32 (H = 30).
    let s0 = 44.0 - 2.0 * 2.0 * theta.tan() - 4.0 / theta.cos();
    let s1 = 44.0 - 2.0 * 32.0 * theta.tan() - 4.0 / theta.cos();
    let expected_draft = (30.0 / 3.0) * (s0 * s0 + s0 * s1 + s1 * s1);
    assert!(
        (dr_meas - expected_draft).abs() / expected_draft < 0.01,
        "drafted shelled cup capacity {dr_meas} vs {expected_draft}"
    );

    // 3. Motion::Revolve solid cylinder + shell(open: cup.top, wall: 2 mm):
    //    outer R = 22, H = 42 -> inner R = 20, H = 40 -> pi * 400 * 40 = 50,265.48 mm3.
    let rev_shell_src = r#"partdown 3
part "ShelledRevolveCup" {
    sketch prof on xz { p = polygon([[0, 0], [22, 0], [22, 42], [0, 42]]) }
    cup = revolve(prof, axis: y)
    hollow = shell(open: cup.top, wall: 2 mm)
    check capacity(cup.top) >= 50 mL
}"#;
    let rs = compile_ok(rev_shell_src);
    let exact_rs = PI * 20.0_f64.powi(2) * 40.0;
    let rs_meas = rs.model().checks[0].measured.unwrap();
    assert!(
        (rs_meas - exact_rs).abs() / exact_rs < 0.003,
        "shelled revolve cup capacity {rs_meas} vs {exact_rs}"
    );

    // 4. Non-XY Plane::Yz shelled box + lateral Plane::Xy `shell(open: tray.right, wall: 2 mm)`.
    let yz_src = r#"partdown 3
part "YzTray" {
    sketch s on yz { p = rect(34 mm, 34 mm) }
    tray = extrude(s, 44 mm)
    hollow = shell(open: tray.end, wall: 2 mm)
    check capacity(tray.right) >= 37 mL
}"#;
    let yz = compile_ok(yz_src);
    let yz_meas = yz.model().checks[0].measured.unwrap();
    assert!(
        (yz_meas - 37_800.0).abs() < 50.0,
        "Yz shelled tray capacity {yz_meas} vs 37800"
    );

    let lateral_src = r#"partdown 3
part "LateralTray" {
    sketch s on xy { p = rect(44 mm, 34 mm) }
    tray = extrude(s, 34 mm)
    hollow = shell(open: tray.right, wall: 2 mm)
    check capacity(tray.right) >= 37 mL
}"#;
    let lat = compile_ok(lateral_src);
    let lat_meas = lat.model().checks[0].measured.unwrap();
    assert!(
        (lat_meas - 37_800.0).abs() < 50.0,
        "lateral shelled tray capacity {lat_meas} vs 37800"
    );
}

#[test]
fn capacity_side_drain_hole_and_two_compartment_tray() {
    // 1. Side drain hole midway up the wall: inner 40x40x40 (z in [2, 42]),
    //    6 mm hole centered at z = 23 -> spills down to z = 20 -> sealed height = 18 mm -> 28,800 mm3.
    let side_drain_src = r#"partdown 3
part "SideDrainCup" {
    sketch s on xy { p = rect(44 mm, 44 mm) }
    body = extrude(s, 42 mm)
    hollow = shell(open: body.top, wall: 2 mm)
    overflow = hole(place(origin: [30, 0, 23], z: [1, 0, 0], x: [0, 1, 0]), at: [0, 0], d: 6 mm, depth: 15 mm)
    check capacity(body.top) >= 28 mL
}"#;
    let sd = compile_ok(side_drain_src);
    let sd_meas = sd.model().checks[0].measured.unwrap();
    assert!(
        (sd_meas - 28_800.0).abs() / 28_800.0 < 0.03,
        "side-drain cup capacity {sd_meas} vs expected ~28800"
    );

    // 2. Two-compartment tray: left compartment bottom-drained (0 mL), right intact (36x26x20 = 18,720 mm3).
    let tray_src = r#"partdown 3
part "TwoCellTray" {
    sketch base on xy { p = rect(86 mm, 34 mm) }
    block = extrude(base, 24 mm)
    sketch left_sk on block.top { p = move(rect(36 mm, 26 mm), by: [-21 mm, 0]) }
    left_cell = cut(left_sk, depth: 20 mm)
    sketch right_sk on block.top { p = move(rect(36 mm, 26 mm), by: [21 mm, 0]) }
    right_cell = cut(right_sk, depth: 20 mm)
    drain = hole(block.bottom, at: [-21 mm, 0], d: 6 mm)
    check capacity(block.top) >= 18 mL
}"#;
    let tr = compile_ok(tray_src);
    let tr_meas = tr.model().checks[0].measured.unwrap();
    assert!(
        (tr_meas - 18_720.0).abs() < 50.0,
        "two-compartment tray capacity {tr_meas} vs expected 18720"
    );
}

#[test]
fn hole_inline_place_ring_thread_m2_and_counterbore() {
    let src = r#"partdown 2
part "PlacedRingAndCbore" {
    sketch s on xy { p = rect(40, 40) }
    block = extrude(s, 12)
    taps = hole(
        place(origin: [0, 0, 12], z: [0, 0, 1], x: [1, 0, 0]),
        at: ring(center: [0, 0], d: 24, count: 4),
        thread: "M2"
    )
    center_cb = hole(
        place(origin: [0, 0, 12], z: [0, 0, 1]),
        at: [0, 0],
        d: 4,
        depth: 10,
        counterbore_d: 8,
        counterbore_depth: 3
    )
}"#;
    let c = compile_ok(src);
    assert_eq!(
        c.model().metadata.threads.get("taps").map(String::as_str),
        Some("M2")
    );
    let taps_vol = 4.0 * PI * 0.8_f64.powi(2) * 12.0;
    let cb_vol = PI * 4.0_f64.powi(2) * 3.0 + PI * 2.0_f64.powi(2) * 7.0;
    let expected = 40.0 * 40.0 * 12.0 - taps_vol - cb_vol;
    let actual = c.model().measurements().volume;
    assert!(
        (actual - expected).abs() < 1e-3,
        "placed ring+M2+counterbore volume {actual} vs {expected}"
    );
}

#[test]
fn pmi_rejects_subtractive_cap_flatness_and_exports_through_hole_plural_walls_fit() {
    // Negative: flatness and datum on a subtractive linear cut cap must fail at compile() with E_MODEL.
    for decl in [
        "tolerance bad_flat = flatness(pocket.top, within: 0.1 mm)",
        "datum A = face(pocket.top)",
    ] {
        let bad = format!(
            r#"partdown 2
part "CutCapPmi" {{
    sketch s on xy {{ p = rect(40, 40) }}
    base = extrude(s, 12)
    sketch psk on base.top {{ p = rect(14, 14) }}
    pocket = cut(psk, depth: 5)
    {decl}
}}"#
        );
        let err = compile(&parse(&bad).unwrap(), &BTreeMap::new()).unwrap_err();
        assert_eq!(
            err.kind(),
            partup::ErrorKind::Model,
            "expected E_MODEL for `{decl}`, got {err:?}"
        );
    }

    // Positive: plural `.walls` ISO 286 H7 fit on a direct ThroughHole exports cleanly with no duplicate labels.
    let good = r#"partdown 2
part "DirectHoleWallsFit" {
    sketch s on xy { p = rect(30, 30) }
    plate = extrude(s, 10)
    bore = hole(plate.top, at: [0, 0], d: 10)
    tolerance bore_fit = size(bore.walls, fit: "H7")
}"#;
    let c = compile_ok(good);
    assert!(c.model().hole.is_some());
    assert_eq!(c.model().pmi.fits.len(), 1);
    #[cfg(feature = "ap242")]
    {
        let step_text = c.export_step().unwrap();
        assert!(step_text.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"));
        #[cfg(feature = "survey")]
        {
            let rep =
                partup::survey_step_bytes(step_text.as_bytes(), "DirectHoleWallsFit").unwrap();
            assert!(rep.pmi.has_pmi);
            assert!(rep.pmi.findings.is_empty(), "{:?}", rep.pmi.findings);
            assert!(
                rep.pmi
                    .dimensions
                    .iter()
                    .any(|d| d.summary.contains("Ø10.") && d.summary.contains("H7")),
                "expected H7 fit dimension in {:?}",
                rep.pmi.dimensions
            );
        }
    }
}
