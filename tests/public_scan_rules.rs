use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};

fn build_and_roundtrip(src: &str) -> (partup::Model, springrep::topo::Brep) {
    let part = parse(src).unwrap_or_else(|e| panic!("parse failed: {e}\n{src}"));
    let model = evaluate(&part, &Default::default())
        .unwrap_or_else(|e| panic!("evaluate failed: {e}\n{src}"));
    let step_text = export_step(&model).unwrap_or_else(|e| panic!("export failed: {e}"));
    let brep = step::read_part(step_text.as_bytes(), "rt")
        .unwrap_or_else(|e| panic!("STEP round-trip read failed: {e}"));
    assert_eq!(brep.solid_ids().count(), 1, "expected single solid");
    assert!(
        check::check(&brep).is_empty(),
        "STEP round-trip check failed: {:?}",
        check::check(&brep)
    );
    (model, brep)
}

#[test]
fn chunked_long_helical_spline_tube_and_path_sweep() {
    // 80-station multi-turn helical spatial spline that exceeds single-patch
    // sweep fit limit on a C2 natural cubic spline and must chunk cleanly.
    let mut pts = Vec::new();
    for i in 0..80 {
        let t = i as f64 * 0.45;
        let x = 25.0 * t.cos() + 2.0 * (0.25 * t).sin();
        let y = 25.0 * t.sin();
        let z = 3.2 * t;
        pts.push(format!("[{x:.4}, {y:.4}, {z:.4}]"));
    }
    let src = format!(
        "partdown 2\npart \"Coil\" {{\n  wire = tube(along: spline([{}]), d: 2.0)\n}}\n",
        pts.join(", ")
    );
    let (_, brep) = build_and_roundtrip(&src);
    assert!(measure::volume(&brep) > 2500.0);

    // Non-circular path sweep along a shorter curved spatial spline (verifies
    // general path sweep stays intact and valid).
    let path_src = r#"partdown 3
part "RibSweep" {
  sketch s on xy { p = rect(3 mm, 2 mm) }
  rib = sweep(s, along: spline([[0, 0, 0], [0, 0, 10], [4, 2, 20], [10, 0, 30], [14, -4, 40]]))
}"#;
    let (_, brep_path) = build_and_roundtrip(path_src);
    assert!(measure::volume(&brep_path) > 220.0);
}

#[test]
fn coplanar_split_faces_on_single_solid_support_sketches() {
    // 1. Annular rings on a side face split it into 4 coplanar fragments;
    //    subsequent sketch on that same side face resolves uniquely.
    let pad_board = r#"partdown 2
part "PadBoard" {
  sketch base_s on yz(0) { p = rect(20, 30) }
  board = extrude(base_s, 2)
  sketch rings_s on board.left {
    rings = repeat(circle(d: 4) - circle(d: 2), at: row(from: [0, -8], to: [0, 8], count: 3))
  }
  rings = extrude(rings_s, 0.2)
  sketch chip_s on board.left { c = rect(4, 4, center: [6, 0]) }
  chip = extrude(chip_s, 1.5)
}"#;
    let (_, b1) = build_and_roundtrip(pad_board);
    assert!(measure::volume(&b1) > 20.0 * 30.0 * 2.0 + 4.0 * 4.0 * 1.5);

    // 2. Two disjoint circular bosses bridged by a bar share a single coplanar
    //    `ends.end` support plane on one solid.
    let link = r#"partdown 3
part "Link" {
  bar = tube(along: [[0 mm, 0 mm, 2 mm], [30 mm, 0 mm, 2 mm]], d: 3 mm)
  sketch ends_s on xy(0 mm) {
    e = circle(d: 8 mm, center: [0 mm, 0 mm]) + circle(d: 8 mm, center: [30 mm, 0 mm])
  }
  ends = extrude(ends_s, 4 mm)
  sketch bores_s on ends.end {
    b = circle(d: 4 mm, center: [0 mm, 0 mm]) + circle(d: 4 mm, center: [30 mm, 0 mm])
  }
  bores = cut(bores_s)
}"#;
    let (_, b2) = build_and_roundtrip(link);
    assert_eq!(measure::betti(&b2), [1, 2, 0]);
}

#[test]
fn split_face_drills_and_extremity_frames() {
    // 1. Grooved rail: `rail.top` has 3 faces at two Z levels (z = 10 and z = 5).
    //    Holes centered at y = 0 lie strictly inside z = 10 and drill from z = 10.
    let rail = r#"partdown 2
part "GroovedRail" {
  sketch s on yz {
    p = rect(14, 10, center: [0, 5]) - rect(2, 3, center: [-7, 6.5]) - rect(2, 3, center: [7, 6.5])
  }
  rail = extrude(s, 40)
  bores = hole(rail.top, at: row(from: [10, 0], to: [30, 0], count: 3), d: 3, depth: 4)
}"#;
    let (_, b_rail) = build_and_roundtrip(rail);
    let expected_rail =
        (14.0 * 10.0 - 2.0 * 1.0 * 3.0) * 40.0 - 3.0 * std::f64::consts::PI * 1.5 * 1.5 * 4.0;
    assert!((measure::volume(&b_rail) - expected_rail).abs() < 1e-4);

    // 2. Stepped revolution: `hub.top` has outer annulus at z = 20 and inner floor at z = 8.
    //    Ring of holes at r = 16 lies strictly inside the outer annulus.
    let hub = r#"partdown 3
part "SteppedHub" {
  sketch half on xz {
    p = polygon([[0, 0], [22 mm, 0], [22 mm, 20 mm], [10 mm, 20 mm], [10 mm, 8 mm], [0, 8 mm]])
  }
  hub = revolve(half, axis: y)
  bolts = hole(hub.top, at: ring(center: [0, 0], d: 32 mm, count: 4), d: 4 mm, depth: 6 mm)
}"#;
    let (_, b_hub) = build_and_roundtrip(hub);
    let expected_hub = std::f64::consts::PI * (22.0 * 22.0 * 20.0 - 10.0 * 10.0 * 12.0)
        - 4.0 * std::f64::consts::PI * 2.0 * 2.0 * 6.0;
    assert!((measure::volume(&b_hub) - expected_hub).abs() < 1e-3);

    // 3. Hollow rectangular tube: `body.back` (+Y) has outer wall y = +10 and inner cavity
    //    wall y = -7. Holes drill the outer wall (y = +10 -> y = +7); `place(body.right)`
    //    resolves to the outermost +X wall (x = +8).
    let tube = r#"partdown 2
part "HollowPost" {
  sketch s on xy { p = rect(16, 20, corner: 2) - rect(10, 14, corner: 1) }
  body = extrude(s, 50)
  taps = hole(body.back, at: [[0, 15], [0, 35]], d: 3, depth: 3)
  frame bed = place(body.right, at: [0, 0])
}"#;
    let (m_tube, b_tube) = build_and_roundtrip(tube);
    assert_eq!(measure::betti(&b_tube), [1, 3, 0]); // 1 axial core + 2 side holes into core
    let bed = m_tube.frames.get("bed").expect("bed frame");
    assert!((bed.origin[0] - 8.0).abs() < 1e-9);
    assert!((bed.z[0] - 1.0).abs() < 1e-9);

    // 4. Genuine ambiguity is still refused:
    //    (a) drill stations spanning two different Z levels
    let bad_span = r#"partdown 2
part "SpanDrill" {
  sketch s on yz { p = rect(14, 10, center: [0, 5]) - rect(4, 5, center: [5, 7.5]) }
  rail = extrude(s, 30)
  bores = hole(rail.top, at: [[15, -3], [15, 5]], d: 2, depth: 2)
}"#;
    assert!(evaluate(&parse(bad_span).unwrap(), &Default::default()).is_err());

    //    (b) sketch on a non-coplanar stepped face
    let bad_sketch = r#"partdown 2
part "StepSketch" {
  sketch s on yz { p = rect(14, 10, center: [0, 5]) - rect(4, 5, center: [5, 7.5]) }
  rail = extrude(s, 30)
  sketch top_s on rail.top { q = rect(4, 4) }
  boss = extrude(top_s, 2)
}"#;
    assert!(evaluate(&parse(bad_sketch).unwrap(), &Default::default()).is_err());
}

#[test]
fn horizontal_edges_selector_fillets_both_caps() {
    let src = r#"partdown 3
part "RoundedCell" {
  sketch s on xy { p = rect(20 mm, 30 mm, corner: 2 mm) }
  body = extrude(s, 8 mm)
  soft = fillet(edges(body, horizontal), 1 mm)
}"#;
    let (_, brep) = build_and_roundtrip(src);
    // 6 planes + 4 vertical corner cylinders + 8 horizontal fillet cylinders + 8 corner blends.
    assert_eq!(brep.face_ids().count(), 26);
    let bb = measure::bbox(&brep);
    assert!((bb.max.x - bb.min.x - 20.0).abs() < 1e-6);
    assert!((bb.max.y - bb.min.y - 30.0).abs() < 1e-6);
    assert!((bb.max.z - bb.min.z - 8.0).abs() < 1e-6);

    // Horizontal extrusion of a rounded profile has smooth horizontal generator
    // seams that `edges(body, horizontal)` must skip rather than failing on them.
    let horiz_rounded = r#"partdown 3
part "HorizRounded" {
  sketch s on yz { p = rect(20 mm, 12 mm, corner: 2 mm) }
  body = extrude(s, 30 mm)
  soft = fillet(edges(body, horizontal), 0.8 mm)
}"#;
    let (_, b_hr) = build_and_roundtrip(horiz_rounded);
    assert!(measure::volume(&b_hr) < (20.0 * 12.0 - 4.0 * (4.0 - std::f64::consts::PI)) * 30.0);
}

#[test]
fn overlapping_circle_union_cap_fillet_and_chamfer() {
    let src_fillet = r#"partdown 3
part "CloverFillet" {
  sketch s on xy {
    p = spin(circle(d: 6 mm, center: [5.5 mm, 0]), count: 4) + circle(d: 8 mm)
  }
  body = extrude(s, 6 mm)
  soft = fillet(edges(body.top, body.sides), 1.2 mm)
}"#;
    let (_, b_f) = build_and_roundtrip(src_fillet);
    // 1 bottom + 5 separated top disks + 8 cylinder walls + 5 torus fillets = 19 faces.
    assert_eq!(b_f.face_ids().count(), 19);

    let src_chamfer = r#"partdown 3
part "CloverChamfer" {
  sketch s on xy {
    p = spin(circle(d: 6 mm, center: [5.5 mm, 0]), count: 4) + circle(d: 8 mm)
  }
  body = extrude(s, 6 mm)
  bev = chamfer(edges(body.top, body.sides), 1.0 mm)
}"#;
    let (_, b_c) = build_and_roundtrip(src_chamfer);
    assert!(measure::volume(&b_c) < measure::volume(&b_f) + 50.0);
}

#[test]
fn pre_cut_cap_finish_commutes_cleanly_and_still_rejects_oversized_radii() {
    // 1. Keyway slot clipped slightly by a 1.5 mm end chamfer on an r=8 cylinder.
    let slotted = r#"partdown 3
part "SlottedPlug" {
  sketch c on yz(0 mm) { p = circle(d: 16 mm) }
  plug = extrude(c, 20 mm)
  sketch slit_s on yz(22 mm) { p = rect(14 mm, 2 mm) }
  slit = cut(slit_s, depth: 8 mm)
  bev = chamfer(edges(plug.end, plug.sides), 1.5 mm)
}"#;
    let commuted = r#"partdown 3
part "SlottedPlugRef" {
  sketch c on yz(0 mm) { p = circle(d: 16 mm) }
  plug = extrude(c, 20 mm)
  bev = chamfer(edges(plug.end, plug.sides), 1.5 mm)
  sketch slit_s on yz(22 mm) { p = rect(14 mm, 2 mm) }
  slit = cut(slit_s, depth: 8 mm)
}"#;
    let (_, b_slot) = build_and_roundtrip(slotted);
    let (_, b_ref) = build_and_roundtrip(commuted);
    assert!((measure::volume(&b_slot) - measure::volume(&b_ref)).abs() < 1e-6);

    // 2. Oversized chamfer on the base cylinder itself (r = 9 > radius 8) still fails.
    let oversized = slotted.replace("1.5 mm)", "9 mm)");
    assert!(evaluate(&parse(&oversized).unwrap(), &Default::default()).is_err());

    // 3. Enlarged inner bore on a hollow cylinder with a rim-clipping slit:
    //    `chamfer_edges` fails on the outer rim, and commuting ahead of the bore
    //    enlargement would leave an unrequested phantom chamfer on the enlarged bore,
    //    so `pre_cut_cap_finish` must decline and the build must fail.
    let enlarged_bore = r#"partdown 3
part "EnlargedBore" {
  sketch c on yz(0 mm) { p = circle(d: 16 mm) - circle(d: 6 mm) }
  plug = extrude(c, 20 mm)
  sketch bore_s on yz(0 mm) { p = circle(d: 8 mm) }
  enlarge = cut(bore_s)
  sketch slit_s on yz(22 mm) { p = rect(14 mm, 2 mm) }
  slit = cut(slit_s, depth: 8 mm)
  bev = chamfer(edges(plug.end, plug.sides), 1.5 mm)
}"#;
    assert!(evaluate(&parse(enlarged_bore).unwrap(), &Default::default()).is_err());
}

#[test]
fn mixed_line_and_spline_cap_chamfer_with_convex_and_reflex_corners() {
    let src = r#"partdown 2
part "SplineTang" {
  sketch s on xy(-6) {
    p = path(
      [0, 10],
      line([20, 10]),
      spline([[34, 12], [50, 13]]),
      line([50, -24]),
      spline([[36, -18], [22, -12]]),
      line([0, -12]),
      line([0, 10])
    )
  }
  tang = extrude(s, 12)
  rim = chamfer(edges(tang.end + tang.start, tang.sides), 1.0)
  bore = hole(tang.end, at: [10, 0], d: 6)
}"#;
    let (_, brep) = build_and_roundtrip(src);
    assert_eq!(measure::betti(&brep), [1, 1, 0]);
    let bb = measure::bbox(&brep);
    assert!((bb.min.z + 6.0).abs() < 1e-6);
    assert!((bb.max.z - 6.0).abs() < 1e-6);
    let mass = measure::mass_properties(&brep);
    assert!(
        mass.centre.z.abs() < 1e-6,
        "expected Z symmetry, got {}",
        mass.centre.z
    );
}
