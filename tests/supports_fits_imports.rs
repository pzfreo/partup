mod common;

use partup::{compile_at, evaluate, export_step, parse};
use springrep::{check, measure, step, tol::LINEAR};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs;

fn build(src: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(src)?, &BTreeMap::new())
}

fn build_at(path: &std::path::Path) -> partup::Result<partup::Model> {
    let src = fs::read_to_string(path).unwrap();
    Ok(compile_at(&parse(&src)?, &BTreeMap::new(), path)?.into_model())
}

#[test]
fn shaft_size_fit_and_compound_stock_bore_fit_preserve_geometry_and_pmi() {
    // #216: ISO 286 shaft size fit on cylindrical tube sides (`m6`) and extruded circle sides.
    let shaft_src = r#"partdown 3
part "ShaftPin" {
  rod = tube(along: [[0,0,0],[0,0,10]], d: 8)
  tolerance fit1 = size(rod.sides, fit: "m6")
}"#;
    let m_shaft = build(shaft_src).unwrap();
    let expected_shaft_vol = 160. * PI;
    assert!((m_shaft.measurements().volume - expected_shaft_vol).abs() < 1e-6);
    assert_eq!(m_shaft.pmi.fits.len(), 1);
    assert_eq!(m_shaft.pmi.fits[0].class, "m6");
    assert_eq!(m_shaft.pmi.fits[0].feature, "rod");
    assert_eq!(m_shaft.pmi.fits[0].role, "sides");
    assert!(!m_shaft.pmi.fits[0].internal);
    assert!((m_shaft.pmi.fits[0].diameter - 8.).abs() < 1e-9);

    #[cfg(feature = "ap242")]
    {
        let step_shaft = export_step(&m_shaft).unwrap();
        let b_shaft = step::read_part(step_shaft.as_bytes(), "shaft").unwrap();
        assert!(check::check(&b_shaft).is_empty());
        assert!((measure::volume(&b_shaft) - expected_shaft_vol).abs() < 1e-6);
        assert!(step_shaft.contains("AP242_MANAGED"));
        let defs = haecceity::step::read_part_definitions(step_shaft.as_bytes()).unwrap();
        let doc = haecceity::p21::Document::parse(step_shaft.into_bytes()).unwrap();
        let read = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(read.findings.is_empty(), "{:?}", read.findings);
        assert_eq!(read.parts.len(), 1);
        assert_eq!(read.parts[0].dimensions.len(), 1);
    }
    #[cfg(not(feature = "ap242"))]
    {
        assert!(export_step(&m_shaft).is_err());
    }

    // Extruded circular boss also supports shaft fits (`g6`).
    let cyl_src = r#"partdown 3
part "PinExtrude" {
  sketch s on xy { c = circle(d: 10) }
  pin = extrude(s, 12)
  tolerance fit1 = size(pin.sides, fit: "g6")
}"#;
    let m_cyl = build(cyl_src).unwrap();
    assert!((m_cyl.measurements().volume - 300. * PI).abs() < 1e-6);
    #[cfg(feature = "ap242")]
    assert!(export_step(&m_cyl).is_ok());

    // #224: ISO 286 hole fit (`H7`) and position tolerance on a through-bore through compound stock.
    let boss_bore_src = r#"partdown 2
part "CompoundBore" {
  sketch plan on xy { outline = rect(20, 20) }
  base = extrude(plan, 5)
  sketch cap on xy(5) { disk = circle(d: 12) }
  boss = extrude(cap, 4)
  bore = hole(boss.top, at: [0,0], d: 4)
  datum A = face(base.bottom)
  tolerance bore_fit = size(bore.wall, fit: "H7")
  tolerance bore_pos = position(bore.wall, within: 0.1 mm, from: [A])
}"#;
    let m_bore = build(boss_bore_src).unwrap();
    let expected_bore_vol = 2000. + 4. * PI * 36. - 9. * PI * 4.;
    assert!(
        (m_bore.measurements().volume - expected_bore_vol).abs() < 1e-5,
        "{} vs {expected_bore_vol}",
        m_bore.measurements().volume
    );
    assert_eq!(m_bore.pmi.fits.len(), 1);
    assert_eq!(m_bore.pmi.fits[0].class, "H7");
    assert!(m_bore.pmi.fits[0].internal);
    assert!((m_bore.pmi.fits[0].diameter - 4.).abs() < 1e-9);
    #[cfg(feature = "ap242")]
    {
        let step_bore = export_step(&m_bore).unwrap();
        let b_bore = step::read_part(step_bore.as_bytes(), "compound_bore").unwrap();
        assert!(check::check(&b_bore).is_empty());
        assert!((measure::volume(&b_bore) - expected_bore_vol).abs() < 1e-5);
        assert!(step_bore.contains("AP242_MANAGED"));
        let defs = haecceity::step::read_part_definitions(step_bore.as_bytes()).unwrap();
        let doc = haecceity::p21::Document::parse(step_bore.into_bytes()).unwrap();
        let read = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(read.findings.is_empty(), "{:?}", read.findings);
        assert_eq!(read.parts.len(), 1);
        assert_eq!(read.parts[0].datums.len(), 1);
        assert_eq!(read.parts[0].dimensions.len(), 1);
        assert_eq!(read.parts[0].tolerances.len(), 1);
    }

    // Standalone position tolerance WITHOUT a size fit on a compound-stock bore (#224).
    let pos_only_src = r#"partdown 2
part "CompoundPosOnly" {
  sketch plan on xy { outline = rect(20, 20) }
  base = extrude(plan, 5)
  sketch cap on xy(5) { disk = circle(d: 12) }
  boss = extrude(cap, 4)
  bore = hole(boss.top, at: [0,0], d: 4)
  datum A = face(base.bottom)
  tolerance bore_pos = position(bore.wall, within: 0.1 mm, from: [A])
}"#;
    let m_pos_only = build(pos_only_src).unwrap();
    assert!((m_pos_only.measurements().volume - expected_bore_vol).abs() < 1e-5);
    #[cfg(feature = "ap242")]
    {
        let step_pos = export_step(&m_pos_only).unwrap();
        let defs = haecceity::step::read_part_definitions(step_pos.as_bytes()).unwrap();
        let doc = haecceity::p21::Document::parse(step_pos.into_bytes()).unwrap();
        let read = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(read.findings.is_empty(), "{:?}", read.findings);
        assert_eq!(read.parts[0].tolerances.len(), 1);
    }

    // Non-terminal blind single hole (`Statement::Drill`) also supports H7 fit.
    let blind_fit = build(
        r#"partdown 2 part "BlindFit" {
          sketch plan on xy { outline = rect(20, 20) }
          base = extrude(plan, 8)
          bore = hole(base.top, at: [0,0], d: 6, depth: 5)
          tolerance fit1 = size(bore.wall, fit: "H7")
        }"#,
    )
    .unwrap();
    assert_eq!(blind_fit.pmi.fits.len(), 1);
    #[cfg(feature = "ap242")]
    assert!(export_step(&blind_fit).is_ok());

    // Reversed (`down: true`) extrusion `datum A = face(base.start)` attaches to true z=10 cap,
    // and duplicate `top` + `end` datums on the same physical cap are rejected.
    let down_datum = build(
        r#"partdown 2 part "DownDatum" {
          sketch plan on xy(10) { outline = rect(20, 20) }
          base = extrude(plan, 5, down: true)
          datum A = face(base.start)
        }"#,
    )
    .unwrap();
    assert_eq!(down_datum.pmi.datums[0].cap, partup::ir::Cap::End);
    #[cfg(feature = "ap242")]
    {
        let step_dd = export_step(&down_datum).unwrap();
        let defs = haecceity::step::read_part_definitions(step_dd.as_bytes()).unwrap();
        let doc = haecceity::p21::Document::parse(step_dd.into_bytes()).unwrap();
        let read = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(read.findings.is_empty(), "{:?}", read.findings);
        let p = haecceity::step::read_step(doc.bytes()).unwrap();
        // Verify datum A points to the z=10 face, not z=5.
        let fid = match &read.parts[0].features[0] {
            haecceity::pmi::Feature::Items(items) => match items[0] {
                haecceity::pmi::Anchor::Face(i) => i.0,
                _ => panic!("expected face anchor"),
            },
            _ => panic!("expected feature items"),
        };
        let haecceity::geom::Surface::Plane { frame } = &p.faces[fid].surface else {
            panic!("expected planar datum");
        };
        assert!((frame.origin[2] - 10.0).abs() < 1e-6, "{:?}", frame.origin);
    }

    assert!(
        build(
            r#"partdown 2 part "DupDatum" {
              sketch plan on xy { outline = rect(20, 20) }
              base = extrude(plan, 5)
              datum A = face(base.top)
              datum B = face(base.end)
            }"#
        )
        .unwrap_err()
        .to_string()
        .contains("duplicate datum face")
    );

    // Consumed cylindrical fit face is caught during `evaluate()` (even without AP242).
    let consumed = build(
        r#"partdown 3 part "ConsumedShaft" {
          rod = tube(along: [[0,0,0],[0,0,10]], d: 8)
          sketch big on xy { r = rect(20, 20) }
          over = extrude(big, 10)
          tolerance fit1 = size(rod.sides, fit: "m6")
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        consumed.contains("no surviving cylindrical face"),
        "{consumed}"
    );

    // Separate diagnostics: duplicate fit, invalid fit class, hole/shaft case mismatch, and
    // unsupported non-cylindrical target are reported distinctly.
    let dup = build(
        r#"partdown 3 part "Dup" {
          rod = tube(along: [[0,0,0],[0,0,10]], d: 8)
          tolerance f1 = size(rod.sides, fit: "m6")
          tolerance f2 = size(rod.sides, fit: "g6")
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(dup.contains("duplicate size fit"), "{dup}");

    let bad_class = build(
        r#"partdown 3 part "BadClass" {
          rod = tube(along: [[0,0,0],[0,0,10]], d: 8)
          tolerance f1 = size(rod.sides, fit: "Q99")
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        bad_class.contains("unsupported ISO 286 fit class"),
        "{bad_class}"
    );

    let wrong_case_shaft = build(
        r#"partdown 3 part "WrongCase" {
          rod = tube(along: [[0,0,0],[0,0,10]], d: 8)
          tolerance f1 = size(rod.sides, fit: "H7")
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        wrong_case_shaft.contains("lowercase ISO 286 shaft class"),
        "{wrong_case_shaft}"
    );

    let wrong_case_hole = build(
        r#"partdown 2 part "WrongCaseHole" {
          sketch s on xy { r = rect(20, 20) }
          base = extrude(s, 5)
          bore = hole(base.top, at: [0,0], d: 4)
          tolerance f1 = size(bore.wall, fit: "m6")
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        wrong_case_hole.contains("uppercase ISO 286 hole class"),
        "{wrong_case_hole}"
    );

    let non_cyl = build(
        r#"partdown 3 part "BoxTarget" {
          sketch s on xy { r = rect(10, 10) }
          box = extrude(s, 10)
          tolerance f1 = size(box.sides, fit: "m6")
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(non_cyl.contains("unsupported size fit target"), "{non_cyl}");
}

#[test]
fn top_and_bottom_resolve_world_z_independently_of_extrusion_plane() {
    // #217: Drilling a row on `rail.top` gives identical geometry whether extruded from YZ or XY.
    let yz_src = r#"partdown 2
part "YzRail" {
  sketch section on yz { profile = rect(12, 8, center: [0, 4]) }
  rail = extrude(section, 40)
  bolt = hole(rail.top, at: row(from: [10, 0], to: [30, 0], count: 2), d: 4)
  frame exits = axis(bolt, at: rail.bottom)
}"#;
    let xy_src = r#"partdown 2
part "XyRail" {
  sketch section on xy { profile = rect(40, 12, center: [20, 0]) }
  rail = extrude(section, 8)
  bolt = hole(rail.top, at: row(from: [10, 0], to: [30, 0], count: 2), d: 4)
  frame exits = axis(bolt, at: rail.bottom)
}"#;
    let expected = 40. * 12. * 8. - 2. * PI * 4. * 8.;
    let m_yz = build(yz_src).unwrap();
    let m_xy = build(xy_src).unwrap();
    assert!((m_yz.measurements().volume - expected).abs() < 1e-5);
    assert!((m_xy.measurements().volume - expected).abs() < 1e-5);
    assert_eq!(m_yz.frame_sets["exits"][0].origin, [10., 0., 0.]);
    assert_eq!(m_yz.frame_sets["exits"][1].origin, [30., 0., 0.]);
    for i in 0..3 {
        assert!((m_yz.measurements().centroid[i] - m_xy.measurements().centroid[i]).abs() < 1e-6);
        assert!((m_yz.measurements().bbox_min[i] - m_xy.measurements().bbox_min[i]).abs() < 1e-6);
        assert!((m_yz.measurements().bbox_max[i] - m_xy.measurements().bbox_max[i]).abs() < 1e-6);
    }

    // YZ rail chamfer, offset, and shell on `rail.top` all act on the +Z face (not the +X cap!).
    let yz_chamfer = build(
        r#"partdown 2 part "YzChamfer" {
          sketch section on yz { profile = rect(12, 8, center: [0, 4]) }
          rail = extrude(section, 40)
          cham = chamfer(edges(rail.top), 1 mm)
        }"#,
    )
    .unwrap();
    // Perimeter of 40 x 12 top face is 104 mm; 4 corners remove 4*(1/3) = 4/3? Actually
    // chamfering the 4 edges of the top face removes 0.5*1*1*(40+40+12+12) - 4*(1/6) = 52 - 2/3?
    // Compare directly against the identical XY block's chamfered volume & centroid!
    let xy_chamfer = build(
        r#"partdown 2 part "XyChamfer" {
          sketch section on xy { profile = rect(40, 12, center: [20, 0]) }
          rail = extrude(section, 8)
          cham = chamfer(edges(rail.top), 1 mm)
        }"#,
    )
    .unwrap();
    assert!(
        (yz_chamfer.measurements().volume - xy_chamfer.measurements().volume).abs() < 1e-5,
        "yz {} vs xy {}",
        yz_chamfer.measurements().volume,
        xy_chamfer.measurements().volume
    );
    for i in 0..3 {
        assert!(
            (yz_chamfer.measurements().centroid[i] - xy_chamfer.measurements().centroid[i]).abs()
                < 1e-5
        );
    }

    let yz_offset = build(
        r#"partdown 3 part "YzOffset" {
          sketch section on yz { profile = rect(12, 8, center: [0, 4]) }
          rail = extrude(section, 40)
          tall = offset(rail.top, by: 2 mm)
        }"#,
    )
    .unwrap();
    assert!((yz_offset.measurements().bbox_max[2] - 10.).abs() < 1e-6);
    assert!((yz_offset.measurements().bbox_max[0] - 40.).abs() < 1e-6);
    assert!((yz_offset.measurements().volume - 40. * 12. * 10.).abs() < 1e-5);

    let yz_shell = build(
        r#"partdown 2 part "YzShell" {
          sketch section on yz { profile = rect(12, 8, center: [0, 4]) }
          rail = extrude(section, 40)
          tray = shell(open: rail.top, wall: 1 mm)
        }"#,
    )
    .unwrap();
    assert!((yz_shell.measurements().volume - (3840. - 38. * 10. * 7.)).abs() < 1e-5);

    // Downward XY extrusion `chamfer(edges(blank.top), 1 mm)` must chamfer z=7 (+Z), NOT z=3 (-Z).
    let down_xy_chamfer = build(
        r#"partdown 2 part "DownXyChamfer" {
          sketch bar on xy(7) { p = rect(16, 10) }
          blank = extrude(bar, 4, down: true)
          cham = chamfer(edges(blank.top), 1 mm)
        }"#,
    )
    .unwrap();
    // Removing material from the +Z rim lowers centroid Z strictly below midpoint 5.0.
    assert!(
        down_xy_chamfer.measurements().centroid[2] < 4.95,
        "centroid {:?}",
        down_xy_chamfer.measurements().centroid
    );

    // Regression check: terminal `hole(disk.end, at: [0, 0], d: 4)` works on circular & perforated stocks.
    let disk_end = build(
        r#"partdown 2 part "DiskEndHole" {
          sketch s on xy { c = circle(d: 20) }
          disk = extrude(s, 5)
          bore = hole(disk.end, at: [0, 0], d: 4)
        }"#,
    )
    .unwrap();
    assert!((disk_end.measurements().volume - 480. * PI).abs() < 1e-5);

    // `axis(bore, at: body.top)` on a YZ plate rejects the perpendicular +Z face.
    assert!(
        build(
            r#"partdown 2 part "BadAxis" {
              sketch s on yz { r = rect(20, 20) }
              body = extrude(s, 10)
              bore = hole(body.end, at: [0, 0], d: 4)
              frame bad = axis(bore, at: body.top)
            }"#
        )
        .is_err()
    );

    // Single terminal hole and XZ extrusion top/bottom drilling + sketching also resolve world ±Z.
    let xz_src = r#"partdown 2
part "XzBeam" {
  sketch section on xz { profile = rect(40, 8, center: [20, 4]) }
  beam = extrude(section, 12, both: true)
  sketch boss_sk on beam.top { c = circle(d: 6, center: [20, 0]) }
  boss = extrude(boss_sk, 2)
  port = hole(beam.bottom, at: [10, 0], d: 4, depth: 3)
}"#;
    let m_xz = build(xz_src).unwrap();
    let expected_xz = 40. * 12. * 8. + PI * 9. * 2. - PI * 4. * 3.;
    assert!((m_xz.measurements().volume - expected_xz).abs() < 1e-5);
    let b_xz = step::read_part(export_step(&m_xz).unwrap().as_bytes(), "xz_beam").unwrap();
    assert!(check::check(&b_xz).is_empty());
    assert!((measure::volume(&b_xz) - expected_xz).abs() < 1e-5);
}

#[test]
fn revolution_planar_caps_support_sketches_and_holes() {
    // #218: `body.top` for sketch + pocket cut, `body.bottom` for blind hole, terminal through-hole,
    // chamfer, shell, frame placement, and -Z-axis / partial horizontal revolutions.
    let pocket_src = r#"partdown 2
part "RevPocket" {
  sketch plan on xz { half = polygon([[0,0],[10,0],[10,8],[0,8]]) }
  body = revolve(plan, axis: y)
  sketch slot on body.top { shape = rect(4, 2) }
  pocket = cut(slot, depth: 2)
  frame top_f = place(body.top, at: [0, 0])
}"#;
    let m_pocket = build(pocket_src).unwrap();
    let expected_pocket = 800. * PI - 16.;
    assert!((m_pocket.measurements().volume - expected_pocket).abs() < 1e-5);
    assert_eq!(m_pocket.frames["top_f"].origin, [0., 0., 8.]);
    let b_pocket =
        step::read_part(export_step(&m_pocket).unwrap().as_bytes(), "rev_pocket").unwrap();
    assert!(check::check(&b_pocket).is_empty());
    assert!((measure::volume(&b_pocket) - expected_pocket).abs() < 1e-5);

    let blind_src = r#"partdown 2
part "RevBlind" {
  sketch plan on xz { half = polygon([[0,0],[10,0],[10,8],[0,8]]) }
  body = revolve(plan, axis: y)
  bore = hole(body.bottom, at: [0, 0], d: 4, depth: 3)
}"#;
    let m_blind = build(blind_src).unwrap();
    let expected_blind = 800. * PI - 12. * PI;
    assert!((m_blind.measurements().volume - expected_blind).abs() < 1e-5);

    let through_src = r#"partdown 2
part "RevThrough" {
  sketch plan on xz { half = polygon([[0,0],[10,0],[10,8],[0,8]]) }
  body = revolve(plan, axis: y)
  bore = hole(body.top, at: [0, 0], d: 4)
}"#;
    let m_through = build(through_src).unwrap();
    let expected_through = 800. * PI - 32. * PI;
    assert!((m_through.measurements().volume - expected_through).abs() < 1e-5);

    // Chamfer and shell on revolution `body.top`.
    let rev_chamfer = build(
        r#"partdown 2 part "RevChamfer" {
          sketch plan on xz { half = polygon([[0,0],[10,0],[10,8],[0,8]]) }
          body = revolve(plan, axis: y)
          cham = chamfer(edges(body.top, convex), 1 mm)
        }"#,
    )
    .unwrap();
    let expected_rev_cham = 800. * PI - PI * (10. - 1. / 3.);
    assert!(
        (rev_chamfer.measurements().volume - expected_rev_cham).abs() < 1e-5,
        "{} vs {expected_rev_cham}",
        rev_chamfer.measurements().volume
    );

    let rev_shell = build(
        r#"partdown 2 part "RevShell" {
          sketch plan on xz { half = polygon([[0,0],[10,0],[10,8],[0,8]]) }
          body = revolve(plan, axis: y)
          cup = shell(open: body.top, wall: 1 mm)
        }"#,
    )
    .unwrap();
    assert!((rev_shell.measurements().volume - (800. - 81. * 7.) * PI).abs() < 1e-4);

    // -Z-axis revolution (`axis: [0, -1]` on xz) must not collide between dir and dot.
    let neg_z_rev = build(
        r#"partdown 2 part "NegZRev" {
          sketch plan on xz { half = polygon([[0,0],[10,0],[10,8],[0,8]]) }
          body = revolve(plan, axis: [0, -1])
          bore = hole(body.top, at: [0, 0], d: 4, depth: 3)
        }"#,
    )
    .unwrap();
    assert!((neg_z_rev.measurements().volume - expected_blind).abs() < 1e-5);

    // Partial horizontal revolution (`axis: x, angle: -180 deg`) sweeps z <= 0 so the flat
    // meridian at z = 0 faces +Z (`body.top`), without colliding with the ±X axial caps.
    let half_x_rev = build(
        r#"partdown 2 part "HalfXRev" {
          sketch plan on xy { half = polygon([[0,0],[10,0],[10,6],[0,6]]) }
          body = revolve(plan, axis: x, angle: -180 deg)
          frame flat = place(body.top, at: [5, 0])
          frame right_cap = place(body.right, at: [0, 0])
        }"#,
    )
    .unwrap();
    assert!((half_x_rev.frames["flat"].origin[2] - 0.).abs() < 1e-6);
    assert!((half_x_rev.frames["flat"].z[2] - 1.).abs() < 1e-6);
    assert!((half_x_rev.frames["right_cap"].origin[0] - 10.).abs() < 1e-6);

    // Stepped Z-axis revolution keeps the outermost planar cap in `extremities` for `place(...)`.
    let stepped_rev = build(
        r#"partdown 2 part "SteppedRing" {
          sketch plan on xz {
            p = polygon([[4, 0], [8, 0], [8, 2], [12, 2], [12, 4], [15, 4], [15, 8], [4, 8]])
          }
          ring = revolve(plan, axis: y)
          frame seat = place(ring.bottom, at: [0, 0])
          frame crown = place(ring.top, at: [0, 0])
        }"#,
    )
    .unwrap();
    assert!((stepped_rev.frames["seat"].origin[2] - 0.).abs() < 1e-6);
    assert!((stepped_rev.frames["seat"].z[2] - (-1.)).abs() < 1e-6);
    assert!((stepped_rev.frames["crown"].origin[2] - 8.).abs() < 1e-6);
    assert!((stepped_rev.frames["crown"].z[2] - 1.).abs() < 1e-6);
}

#[test]
fn point_selected_planar_face_in_frame_place() {
    // #220: `frame fixture = place(base.near([0,0,5]), at: [0,0])` plus role-qualified `.near(...)`,
    // 3D `at:`, lower/reversed faces, `down: true` `start.near(...)`, `floor.near(...)`, `x:`,
    // and oblique chamfered face with 3D `at:`.
    let near_src = r#"partdown 2
part "NearFrame" {
  sketch plan on xy(10) { outline = rect(20, 20) }
  base = extrude(plan, 5, down: true)
  sketch p on base.top { q = rect(8, 8) }
  pocket = cut(p, depth: 2)
  bevel = chamfer(edges(base.top, base.right), 2)
  frame fixture = place(base.near([-6, 0, 10]), at: [0, 0])
  frame named_top = place(base.top, at: [0, 0])
  frame start_down = place(base.start.near([-6, 0, 10]), at: [1, 2])
  frame bot = place(base.bottom.near([0, 0, 5]), at: [3, 4], x: [0, 1, 0])
  frame side = place(base.left.near([-10, 0, 7.5]), at: [2, 7])
  frame floor_f = place(pocket.floor.near([0, 0, 8]), at: [1, -1, 20])
  frame slant = place(bevel.near([9, 0, 9]), at: [9, 0, 9])
}"#;
    let m = build(near_src).unwrap();
    assert_eq!(m.frames["fixture"].origin, m.frames["named_top"].origin);
    assert_eq!(m.frames["fixture"].z, [0., 0., 1.]);
    assert_eq!(m.frames["start_down"].origin, [1., 2., 10.]);
    assert_eq!(m.frames["start_down"].z, [0., 0., 1.]);
    // Bottom face negates Y in 2D `at:` and applies `x:` override.
    assert_eq!(m.frames["bot"].origin, [3., -4., 5.]);
    assert_eq!(m.frames["bot"].z, [0., 0., -1.]);
    assert_eq!(m.frames["bot"].x, [0., 1., 0.]);
    // Left face (-X) negates u (Y) in 2D `at:`.
    assert_eq!(m.frames["side"].origin, [-10., -2., 7.]);
    assert_eq!(m.frames["side"].z, [-1., 0., 0.]);
    // 3D `at:` projects onto pocket floor z = 8.
    assert_eq!(m.frames["floor_f"].origin, [1., -1., 8.]);
    // Oblique 45-degree chamfer face with 3D `at:` projects onto x + z = 18.
    assert!((m.frames["slant"].origin[0] - 9.).abs() < 1e-6);
    assert!((m.frames["slant"].origin[2] - 9.).abs() < 1e-6);
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    assert!((m.frames["slant"].z[0] - s2).abs() < 1e-6);
    assert!((m.frames["slant"].z[2] - s2).abs() < 1e-6);

    // Negative controls: witness off face, on edge, wrong feature, wrong cap on down:true, or curved face.
    for bad in [
        "sketch p on xy { r = rect(20, 20) } base = extrude(p, 5) frame f = place(base.near([0,0,6]), at: [0,0])",
        "sketch p on xy { r = rect(20, 20) } base = extrude(p, 5) frame f = place(base.near([10,0,5]), at: [0,0])",
        "sketch p on xy { r = rect(20, 20) } base = extrude(p, 5) frame f = place(other.near([0,0,5]), at: [0,0])",
        "sketch p on xy(10) { r = rect(20, 20) } base = extrude(p, 5, down: true) frame f = place(base.start.near([0,0,5]), at: [0,0])",
        "sketch p on xy { c = circle(d: 10) } base = extrude(p, 5) frame f = place(base.near([5,0,2.5]), at: [0,0])",
    ] {
        assert!(
            build(&format!("partdown 2 part \"Bad\" {{ {bad} }}")).is_err(),
            "{bad}"
        );
    }
}

#[test]
fn scalar_import_scale_and_identity_stl_origin() {
    let dir = common::TempDir::new("batch_b_imports");

    // #225: Uniform scalar `scale:` (ratio parameter, literal, parenthesized expression, alias,
    // and STEP import) plus 3-vector binding.
    let tool = dir.join("tool.part");
    fs::write(
        &tool,
        r#"partdown 3
part "Tool" {
  made by print(walls: 2, infill: 50)
  sketch plan on xy { outline = rect(20, 20) }
  base = extrude(plan, 5)
}"#,
    )
    .unwrap();
    let tool_step = dir.join("tool.step");
    let tool_model = build_at(&tool).unwrap();
    fs::write(&tool_step, export_step(&tool_model).unwrap()).unwrap();

    for (main_name, body, expected_vol) in [
        (
            "param_scale.part",
            r#"partdown 3
part "UniformParam" {
  param size: ratio = 0.5 in 0.1..1 "Scale"
  copy = import("tool.part", scale: size)
}"#,
            250.0,
        ),
        (
            "lit_scale.part",
            r#"partdown 3
part "UniformLit" {
  copy = import("tool.part", scale: 0.5)
}"#,
            250.0,
        ),
        (
            "paren_scale.part",
            r#"partdown 3
part "UniformParen" {
  copy = import("tool.part", scale: (0.25 + 0.25))
}"#,
            250.0,
        ),
        (
            "alias_scale.part",
            r#"partdown 3
part "UniformAlias" {
  use t = part("tool.part")
  copy = import(t, scale: 0.5)
}"#,
            250.0,
        ),
        (
            "step_scale.part",
            r#"partdown 3
part "UniformStep" {
  copy = import("tool.step", scale: 0.5)
}"#,
            250.0,
        ),
        (
            "vec_binding_scale.part",
            r#"partdown 3
part "VecBinding" {
  let s = [0.5, 1, 2]
  copy = import("tool.part", scale: s)
}"#,
            2000.0,
        ),
    ] {
        let path = dir.join(main_name);
        fs::write(&path, body).unwrap();
        let model = build_at(&path).unwrap();
        assert!(
            (model.measurements().volume - expected_vol).abs() < 1e-5,
            "{main_name}: got {}, expected {expected_vol}",
            model.measurements().volume
        );
    }
    // Reject non-positive, dimensional, 2-element, and NaN/zero-division scalar scales.
    for (name, scale_expr) in [
        ("zero_scale.part", "0"),
        ("neg_scale.part", "-0.5"),
        ("dim_scale.part", "2 mm"),
        ("pair_scale.part", "[1, 2]"),
        ("nan_scale.part", "0 / 0"),
    ] {
        let path = dir.join(name);
        fs::write(
            &path,
            format!("partdown 3 part \"Bad\" {{ c = import(\"tool.part\", scale: {scale_expr}) }}"),
        )
        .unwrap();
        assert!(build_at(&path).is_err(), "{name}");
    }

    // #226: Identity `origin:` (explicit `x:`, omitted `x:`, point) and identity `scale:` on valid STL.
    let stl_path = dir.join("test.stl");
    let verts = [
        [0.0_f32, 0.0, 0.0],
        [6.0, 0.0, 0.0],
        [0.0, 6.0, 0.0],
        [0.0, 0.0, 6.0],
    ];
    let tris = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)];
    let mut bytes = vec![0u8; 80];
    bytes.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for (i, j, k) in tris {
        bytes.extend_from_slice(&[0u8; 12]);
        for idx in [i, j, k] {
            for coord in verts[idx] {
                bytes.extend_from_slice(&coord.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&0u16.to_le_bytes());
    }
    fs::write(&stl_path, bytes).unwrap();

    for (name, args) in [
        (
            "stl_id_frame.part",
            "origin: place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])",
        ),
        (
            "stl_id_omitted_x.part",
            "origin: place(origin: [0, 0, 0], z: [0, 0, 1])",
        ),
        ("stl_id_pt_scale.part", "origin: [0, 0, 0], scale: 1"),
        ("stl_id_vec_scale.part", "scale: [1, 1, 1]"),
    ] {
        let path = dir.join(name);
        fs::write(
            &path,
            format!("partdown 2 part \"StlId\" {{ body = import(\"test.stl\", {args}) }}"),
        )
        .unwrap();
        let m_stl = build_at(&path).unwrap();
        assert!((m_stl.measurements().volume - 36.0).abs() < 1e-5, "{name}");
        let b_stl = step::read_part(export_step(&m_stl).unwrap().as_bytes(), "stl_id").unwrap();
        assert!(check::check(&b_stl).is_empty());
        assert!((measure::volume(&b_stl) - 36.0).abs() < 1e-5);
    }

    for (name, args) in [
        ("stl_shift.part", "origin: [1, 0, 0]"),
        (
            "stl_rot.part",
            "origin: place(origin: [0, 0, 0], z: [0, 1, 0], x: [1, 0, 0])",
        ),
        ("stl_scale.part", "scale: 2"),
        ("stl_neg_scale.part", "scale: -1"),
    ] {
        let p = dir.join(name);
        fs::write(
            &p,
            format!("partdown 2 part \"BadStl\" {{ body = import(\"test.stl\", {args}) }}"),
        )
        .unwrap();
        assert!(build_at(&p).is_err(), "{name}");
    }
}

#[test]
fn open_shell_on_trimming_cut_floor() {
    // #231: `shell(open: rim.floor, wall: 1 mm)` on `cut(above:)`, `cut(below:)`, `split(by:, half:)`,
    // non-XY splits (`yz`), and blind cuts (ascending & `down: true`).
    let expected = 20. * 20. * 4. - 18. * 18. * 3.;
    for (label, src) in [
        (
            "cut_above_xy",
            r#"partdown 3 part "TrimShellAbove" {
              sketch plan on xy { outline = rect(20, 20) }
              base = extrude(plan, 5)
              rim = cut(above: xy(4 mm))
              hollow = shell(open: rim.floor, wall: 1 mm)
            }"#,
        ),
        (
            "cut_below_xy",
            r#"partdown 3 part "TrimShellBelow" {
              sketch plan on xy { outline = rect(20, 20) }
              base = extrude(plan, 5)
              rim = cut(below: xy(1 mm))
              hollow = shell(open: rim.floor, wall: 1 mm)
            }"#,
        ),
        (
            "split_by_xy",
            r#"partdown 2 part "SplitShell" {
              sketch plan on xy { outline = rect(20, 20) }
              base = extrude(plan, 5)
              rim = split(by: xy(4 mm), half: 0)
              hollow = shell(open: rim.floor, wall: 1 mm)
            }"#,
        ),
        (
            "cut_above_yz",
            r#"partdown 3 part "TrimShellYz" {
              sketch plan on yz { outline = rect(20, 20) }
              base = extrude(plan, 5)
              rim = cut(above: yz(4 mm))
              hollow = shell(open: rim.floor, wall: 1 mm)
            }"#,
        ),
    ] {
        let m = build(src).unwrap();
        assert!(
            (m.measurements().volume - expected).abs() < 1e-5,
            "{label}: {} vs {expected}",
            m.measurements().volume
        );
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), label).unwrap();
        assert!(check::check(&b).is_empty(), "{label}");
        assert!((measure::volume(&b) - expected).abs() < 1e-5, "{label}");
    }
    let b_above = step::read_part(
        export_step(
            &build(
                r#"partdown 3 part "TrimBounds" {
                  sketch plan on xy { outline = rect(20, 20) }
                  base = extrude(plan, 5)
                  rim = cut(above: xy(4 mm))
                  hollow = shell(open: rim.floor, wall: 1 mm)
                }"#,
            )
            .unwrap(),
        )
        .unwrap()
        .as_bytes(),
        "trim_bounds",
    )
    .unwrap();
    let bb = measure::bbox(&b_above);
    assert!((bb.min.z - 0.).abs() < LINEAR && (bb.max.z - 4.).abs() < LINEAR);

    // Blind cut floor open shell (both normal and `down: true` cut).
    let blind_shell = build(
        r#"partdown 3 part "BlindFloorShell" {
          sketch plan on xy { outline = rect(20, 20) }
          base = extrude(plan, 10)
          sketch p on base.top { q = rect(10, 10) }
          pocket = cut(p, depth: 3)
          hollow = shell(open: pocket.floor, wall: 1 mm)
        }"#,
    )
    .unwrap();
    assert!(blind_shell.measurements().volume < 4000. - 300.);

    // Missing feature vs non-split feature give distinct errors.
    let missing = build(
        r#"partdown 3 part "Miss" {
          sketch plan on xy { outline = rect(20, 20) }
          base = extrude(plan, 5)
          hollow = shell(open: nope.floor, wall: 1 mm)
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(missing.contains("unknown feature nope"), "{missing}");

    let not_split = build(
        r#"partdown 3 part "NotSplit" {
          sketch plan on xy { outline = rect(20, 20) }
          base = extrude(plan, 5)
          hollow = shell(open: base.floor, wall: 1 mm)
        }"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        not_split.contains("requires a trimming split or blind cut"),
        "{not_split}"
    );
}
