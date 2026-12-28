mod common;

use partup::{compile_at, evaluate, export_step, parse};
#[cfg(any(feature = "ap242", feature = "survey"))]
use springrep::tol::LINEAR;
use springrep::{check, measure, step};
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

/// Minimal AP214 STEP file containing one open planar rectangular sheet on z = 0
/// (`x in [0, 10]`, `y in [0, 20]`) with outward face normal `+Z` when `same_sense` is true
/// (or `-Z` when false).
fn open_rect_sheet_step(same_sense: bool) -> String {
    let sense = if same_sense { ".T." } else { ".F." };
    format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Open planar sheet'),'2;1');
FILE_NAME('sheet.step','2026-12-28T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));
ENDSEC;
DATA;
#1=APPLICATION_CONTEXT('automotive design');
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);
#3=PRODUCT_CONTEXT('',#1,'mechanical');
#4=PRODUCT('Sheet','Sheet','',(#3));
#5=PRODUCT_DEFINITION_FORMATION('','',#4);
#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#7=PRODUCT_DEFINITION('design','',#5,#6);
#8=PRODUCT_DEFINITION_SHAPE('','',#7);
#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#11=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#12=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#9,'distance_accuracy_value','');
#13=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12))GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11))REPRESENTATION_CONTEXT('',''));
#14=CARTESIAN_POINT('',(0.,0.,0.));
#15=DIRECTION('',(0.,0.,1.));
#16=DIRECTION('',(1.,0.,0.));
#17=AXIS2_PLACEMENT_3D('',#14,#15,#16);
#18=PLANE('',#17);
#19=CARTESIAN_POINT('',(0.,0.,0.));
#20=CARTESIAN_POINT('',(10.,0.,0.));
#21=CARTESIAN_POINT('',(10.,20.,0.));
#22=CARTESIAN_POINT('',(0.,20.,0.));
#23=VERTEX_POINT('',#19);
#24=VERTEX_POINT('',#20);
#25=VERTEX_POINT('',#21);
#26=VERTEX_POINT('',#22);
#27=DIRECTION('',(1.,0.,0.));
#28=DIRECTION('',(0.,1.,0.));
#29=DIRECTION('',(-1.,0.,0.));
#30=DIRECTION('',(0.,-1.,0.));
#31=VECTOR('',#27,1.);
#32=VECTOR('',#28,1.);
#33=VECTOR('',#29,1.);
#34=VECTOR('',#30,1.);
#35=LINE('',#19,#31);
#36=LINE('',#20,#32);
#37=LINE('',#21,#33);
#38=LINE('',#22,#34);
#39=EDGE_CURVE('',#23,#24,#35,.T.);
#40=EDGE_CURVE('',#24,#25,#36,.T.);
#41=EDGE_CURVE('',#25,#26,#37,.T.);
#42=EDGE_CURVE('',#26,#23,#38,.T.);
#43=ORIENTED_EDGE('',*,*,#39,.T.);
#44=ORIENTED_EDGE('',*,*,#40,.T.);
#45=ORIENTED_EDGE('',*,*,#41,.T.);
#46=ORIENTED_EDGE('',*,*,#42,.T.);
#47=EDGE_LOOP('',(#43,#44,#45,#46));
#48=FACE_OUTER_BOUND('',#47,.T.);
#49=ADVANCED_FACE('',(#48),#18,{sense});
#50=OPEN_SHELL('',(#49));
#51=SHELL_BASED_SURFACE_MODEL('',(#50));
#52=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#51,#17),#13);
#53=SHAPE_DEFINITION_REPRESENTATION(#8,#52);
ENDSEC;
END-ISO-10303-21;
"#
    )
}

#[test]
fn mixed_arc_and_spline_closed_path_preserves_exact_geometry() {
    // #219: Closed path combining `line`, `arc`, and nonlinear `spline` preserves exact curves.
    let with_arc = r#"partdown 2
part "MixedArcSpline" {
  sketch plan on xy {
    profile = path([0,0], line([8,0]), arc([10,2], center: [8,2], way: ccw), spline([[10,4],[9,6],[8,8]]), line([0,8]))
  }
  block = extrude(plan, 2)
}"#;
    let with_chord = r#"partdown 2
part "ChordSpline" {
  sketch plan on xy {
    profile = path([0,0], line([8,0]), line([10,2]), spline([[10,4],[9,6],[8,8]]), line([0,8]))
  }
  block = extrude(plan, 2)
}"#;
    let m_arc = build(with_arc).unwrap();
    let m_chord = build(with_chord).unwrap();
    // Replacing the chord from (8,0) to (10,2) by the radius-2 quarter-circle adds 2 * (pi - 2) mm^3.
    let delta = m_arc.measurements().volume - m_chord.measurements().volume;
    let expected_delta = 2. * (PI - 2.);
    assert!(
        (delta - expected_delta).abs() < 1e-6,
        "delta {delta} vs expected {expected_delta}"
    );
    let b = step::read_part(export_step(&m_arc).unwrap().as_bytes(), "mixed_arc_spline").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    assert!(
        b.face_ids()
            .any(|id| matches!(b.face(id).surface, springrep::geom::Surface::Cylinder(ref c) if (c.radius - 2.).abs() < 1e-6)),
        "expected analytic radius-2 cylindrical wall for the circular arc"
    );
    assert!(
        b.face_ids()
            .any(|id| matches!(b.face(id).surface, springrep::geom::Surface::Extrusion(_))),
        "expected extruded spline wall"
    );

    // Smooth tangent continuation from an arc into a spline, and from a spline into an arc.
    let smooth_arc_spline = r#"partdown 2
part "SmoothArcSpline" {
  sketch plan on xy {
    profile = path([0,0], line([8,0]), arc([10,2], center: [8,2], way: ccw), spline([[10,5],[8,8]], smooth: start), line([0,8]))
  }
  block = extrude(plan, 3)
}"#;
    let m_smooth = build(smooth_arc_spline).unwrap();
    let b_smooth = step::read_part(
        export_step(&m_smooth).unwrap().as_bytes(),
        "smooth_arc_spline",
    )
    .unwrap();
    assert!(check::check(&b_smooth).is_empty());
    assert!((measure::volume(&b_smooth) - m_smooth.measurements().volume).abs() < 1e-6);

    let smooth_into_arc = r#"partdown 2
part "SmoothIntoArc" {
  sketch plan on xy {
    profile = path([0,0], spline([[4,-1],[8,0]], smooth: end), arc([10,2], center: [8,2], way: ccw), line([10,6]), line([0,6]))
  }
  block = extrude(plan, 2)
}"#;
    let m_into = build(smooth_into_arc).unwrap();
    let b_into =
        step::read_part(export_step(&m_into).unwrap().as_bytes(), "smooth_into_arc").unwrap();
    assert!(check::check(&b_into).is_empty());
    assert!((measure::volume(&b_into) - m_into.measurements().volume).abs() < 1e-6);
}

#[test]
fn near_semicircular_stroke_produces_closed_valid_solid() {
    // #228: Near-semicircular stroke whose arc midpoint shifts by 0.0005 mm (1.25e-7 mm
    // inner-offset grazing bulge) must produce a valid closed solid without open boundaries.
    let shifted = r#"partdown 2
part "ShiftedStroke" {
  sketch ink on xy {
    shape = stroke([0,0], line([0,4]), line([1.2,4]), arc([1.2,2], through: [2.1995,3]), line([0,2]), width: 1)
  }
  body = extrude(ink, 1)
}"#;
    let exact = shifted.replace("2.1995", "2.2");
    let m_shifted = build(shifted).unwrap();
    let m_exact = build(&exact).unwrap();
    // Shifting the semicircle midpoint inward by 0.0005 mm changes the 1 mm thick area only slightly.
    assert!(
        (m_shifted.measurements().volume - m_exact.measurements().volume).abs() < 0.01,
        "shifted {} vs exact {}",
        m_shifted.measurements().volume,
        m_exact.measurements().volume
    );
    let b = step::read_part(export_step(&m_shifted).unwrap().as_bytes(), "stroke").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    assert!((measure::volume(&b) - m_shifted.measurements().volume).abs() < 1e-6);
}

#[test]
fn closed_shell_on_tangent_two_arc_revolution_matches_exact_analytic_volume() {
    // #211: Closed `shell(wall: 1)` on tangent sphere + spindle-torus egg revolution.
    let egg_vol = |r1: f64, r2: f64, off: f64| -> f64 {
        // Bottom hemisphere of radius r1: 2/3 pi r1^3.
        let hemi = 2. * PI * r1.powi(3) / 3.;
        // Top ogive from y = 0 to y_top = sqrt(r2^2 - off^2):
        // integral_0^{y_top} pi * (sqrt(r2^2 - y^2) - off)^2 dy
        // = pi * [ (r2^2 + off^2)*y_top - y_top^3/3 - off*(y_top*off + r2^2 * asin(y_top/r2)) ]
        let y_top = (r2 * r2 - off * off).sqrt();
        let ogive = PI
            * ((r2 * r2 + off * off) * y_top
                - y_top.powi(3) / 3.
                - off * (y_top * off + r2 * r2 * (y_top / r2).asin()));
        hemi + ogive
    };
    for wall in [1.0, 0.5] {
        let src = format!(
            r#"partdown 3
part "EggShell" {{
  sketch plan on xy {{
    shape = path([0,-10], arc([10,0], center: [0,0], way: ccw), arc([0,20], center: [-15,0], way: ccw))
  }}
  body = revolve(plan, axis: y)
  hollow = shell(wall: {wall})
}}"#
        );
        let m = build(&src).unwrap();
        let expected = egg_vol(10., 25., 15.) - egg_vol(10. - wall, 25. - wall, 15.);
        assert!(
            (m.measurements().volume - expected).abs() < 1e-4,
            "wall {wall}: {} vs {expected}",
            m.measurements().volume
        );
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "egg").unwrap();
        assert!(check::check(&b).is_empty(), "wall {wall}");
        assert_eq!(b.solid_ids().count(), 1);
        let sid = b.solid_ids().next().unwrap();
        assert_eq!(
            b.solid(sid).shells.len(),
            2,
            "expected outer + cavity shell"
        );
        assert!((measure::volume(&b) - expected).abs() < 1e-4);
        // Check exact inner poles at (0, -(10-wall), 0) and (0, sqrt((25-wall)^2 - 15^2), 0).
        let y_inner_top = ((25. - wall).powi(2) - 225.).sqrt();
        assert!(
            b.vertex_ids()
                .any(|v| (b.vertex(v).point.y - (-(10. - wall))).abs() < 1e-5
                    && b.vertex(v).point.x.hypot(b.vertex(v).point.z) < 1e-5),
            "missing inner bottom pole for wall {wall}"
        );
        assert!(
            b.vertex_ids()
                .any(|v| (b.vertex(v).point.y - y_inner_top).abs() < 1e-5
                    && b.vertex(v).point.x.hypot(b.vertex(v).point.z) < 1e-5),
            "missing inner top pole for wall {wall}"
        );
    }

    // Excessive wall (>= inner radius 10) must fail cleanly.
    assert!(
        build(
            r#"partdown 3 part "TooThick" {
              sketch plan on xy {
                shape = path([0,-10], arc([10,0], center: [0,0], way: ccw), arc([0,20], center: [-15,0], way: ccw))
              }
              body = revolve(plan, axis: y)
              hollow = shell(wall: 10.5)
            }"#
        )
        .is_err()
    );
}

#[test]
fn thickened_step_surface_import_supports_side_and_rejects_solids() {
    // #227: `import("surface.step", thick: 1 mm, side: inside|outside|both)` on open STEP sheet.
    let dir = common::TempDir::new("batch_c_thicken");
    let sheet_pos = dir.join("sheet_pos.step");
    let sheet_neg = dir.join("sheet_neg.step");
    fs::write(&sheet_pos, open_rect_sheet_step(true)).unwrap();
    fs::write(&sheet_neg, open_rect_sheet_step(false)).unwrap();

    for (name, file, side_clause, expected_z) in [
        (
            "inside_pos.part",
            "sheet_pos.step",
            ", side: inside",
            (-1.0, 0.0),
        ),
        (
            "outside_pos.part",
            "sheet_pos.step",
            ", side: outside",
            (0.0, 1.0),
        ),
        (
            "both_pos.part",
            "sheet_pos.step",
            ", side: both",
            (-0.5, 0.5),
        ),
        ("default_pos.part", "sheet_pos.step", "", (-0.5, 0.5)),
        // Reversed sheet normal (-Z) flips `side: inside` to +Z (`z in [0, 1]`).
        (
            "inside_neg.part",
            "sheet_neg.step",
            ", side: inside",
            (0.0, 1.0),
        ),
    ] {
        let p = dir.join(name);
        fs::write(
            &p,
            format!(
                "partdown 3 part \"Sheet\" {{ s = import(\"{file}\", thick: 1 mm{side_clause}) }}"
            ),
        )
        .unwrap();
        #[cfg(any(feature = "ap242", feature = "survey"))]
        {
            let m = build_at(&p).unwrap();
            assert!(
                (m.measurements().volume - 200.0).abs() < 1e-5,
                "{name}: volume {}",
                m.measurements().volume
            );
            assert!(
                (m.measurements().bbox_min[2] - expected_z.0).abs() < LINEAR
                    && (m.measurements().bbox_max[2] - expected_z.1).abs() < LINEAR,
                "{name}: z {:?} vs {expected_z:?}",
                (m.measurements().bbox_min[2], m.measurements().bbox_max[2])
            );
            let b = step::read_part(export_step(&m).unwrap().as_bytes(), name).unwrap();
            assert!(check::check(&b).is_empty(), "{name}");
            assert!((measure::volume(&b) - 200.0).abs() < 1e-5);
        }
        #[cfg(not(any(feature = "ap242", feature = "survey")))]
        {
            let _ = expected_z;
            let err = build_at(&p).unwrap_err().to_string();
            assert!(err.contains("ap242 or survey"), "{err}");
        }
    }

    #[cfg(any(feature = "ap242", feature = "survey"))]
    {
        // Uniform `scale:` scales the sheet footprint while keeping the requested `thick:` exact.
        let scaled_part = dir.join("scaled_sheet.part");
        fs::write(
            &scaled_part,
            r#"partdown 3 part "ScaledSheet" { s = import("sheet_pos.step", scale: 2, thick: 1 mm, side: outside) }"#,
        )
        .unwrap();
        let m_scaled = build_at(&scaled_part).unwrap();
        // Footprint doubles to 20x40 = 800 mm^2; thickness stays 1 mm -> 800 mm^3, z in [0, 1].
        assert!((m_scaled.measurements().volume - 800.0).abs() < 1e-4);
        assert!(m_scaled.measurements().bbox_min[2].abs() < LINEAR);
        assert!((m_scaled.measurements().bbox_max[2] - 1.0).abs() < LINEAR);

        // Non-uniform `scale:` with `thick:` is rejected explicitly.
        let non_uniform = dir.join("non_uniform.part");
        fs::write(
            &non_uniform,
            r#"partdown 3 part "NonUniform" { s = import("sheet_pos.step", scale: [1, 2, 1], thick: 1 mm) }"#,
        )
        .unwrap();
        assert!(build_at(&non_uniform).is_err());

        // Curved cylindrical open STEP sheet (exported from a springrep cylinder face) thickens
        // accurately inward (`R_in = 8, R_out = 10, H = 12`).
        let cyl_solid =
            springrep::primitive::cylinder(&springrep::math::Frame::WORLD, 10.0, 12.0, "cyl")
                .unwrap();
        let side_face = cyl_solid
            .face_ids()
            .find(|&f| {
                matches!(
                    cyl_solid.face(f).surface,
                    springrep::geom::Surface::Cylinder(_)
                )
            })
            .unwrap();
        let cyl_sheet = springrep::sheet::from_faces(&cyl_solid, &[side_face]).unwrap();
        let cyl_step = dir.join("cyl_sheet.step");
        fs::write(&cyl_step, step::write(&cyl_sheet, "cyl_sheet").unwrap()).unwrap();
        let cyl_part = dir.join("cyl_thick.part");
        fs::write(
            &cyl_part,
            r#"partdown 3 part "CylThick" { s = import("cyl_sheet.step", thick: 2 mm, side: inside) }"#,
        )
        .unwrap();
        let m_cyl = build_at(&cyl_part).unwrap();
        let expected_cyl_vol = PI * (10.0_f64.powi(2) - 8.0_f64.powi(2)) * 12.0;
        assert!(
            (m_cyl.measurements().volume - expected_cyl_vol).abs() < 1e-3,
            "cyl vol {} vs {expected_cyl_vol}",
            m_cyl.measurements().volume
        );
        let b_cyl = step::read_part(export_step(&m_cyl).unwrap().as_bytes(), "cyl_thick").unwrap();
        assert!(check::check(&b_cyl).is_empty());
    }

    // Closed solid STEP must be explicitly rejected when `thick:` is requested.
    let solid_model =
        build(r#"partdown 3 part "Box" { sketch s on xy { r = rect(10, 10) } b = extrude(s, 5) }"#)
            .unwrap();
    let solid_step = dir.join("solid.step");
    fs::write(&solid_step, export_step(&solid_model).unwrap()).unwrap();
    let bad_solid = dir.join("bad_solid.part");
    fs::write(
        &bad_solid,
        r#"partdown 3 part "Bad" { s = import("solid.step", thick: 1 mm, side: inside) }"#,
    )
    .unwrap();
    let err = build_at(&bad_solid).unwrap_err().to_string();
    assert!(err.contains("open surface sheet"), "{err}");

    // Syntax/eval rejections: `side:` without `thick:`, invalid `side:`, non-positive `thick:`,
    // and `thick:` on `.part` or `.stl`.
    for bad in [
        r#"partdown 3 part "B" { s = import("sheet_pos.step", side: inside) }"#,
        r#"partdown 3 part "B" { s = import("sheet_pos.step", thick: 1 mm, side: sideways) }"#,
        r#"partdown 3 part "B" { s = import("other.part", thick: 1 mm) }"#,
        r#"partdown 3 part "B" { s = import("mesh.stl", thick: 1 mm) }"#,
    ] {
        assert!(parse(bad).is_err(), "{bad}");
    }
    let bad_zero = dir.join("bad_zero.part");
    fs::write(
        &bad_zero,
        r#"partdown 3 part "B" { s = import("sheet_pos.step", thick: 0 mm, side: inside) }"#,
    )
    .unwrap();
    assert!(build_at(&bad_zero).is_err());
}

#[test]
fn spline_tube_junction_bridging_disjoint_flange_and_header_stays_manifold() {
    // #229: Original minimal reproduction of a spline branch tube bridging a multi-solid
    // flange array and a separate curved spline header tube.
    let src = r#"partdown 2
part "ManifoldJunction" {
  sketch pad_plan on xy(-20) {
    pads = repeat(rect(36, 30, corner: 6), at: [[0, 40], [0, 0], [0, -40]])
  }
  pads = extrude(pad_plan, 6, down: true)
  header = tube(along: spline([[12, 46, -42], [16, 4, -46], [24, -42, -46], [40, -80, -42]]), d: 24)
  branch_0 = tube(along: spline([[0, 40, -22], [4, 38, -32], [12, 30, -43]]), d: 18)
  branch_1 = tube(along: spline([[0, 0, -22], [5, -2, -33], [16, -8, -45]]), d: 18)
}"#;
    let m = build(src).unwrap();
    assert!(m.measurements().volume > 0.);
    // `pads[0]`, `pads[1]`, `header`, `branch_0`, `branch_1` merge into 1 solid + untouched `pads[2]` = 2 solids.
    assert_eq!(m.measurements().solids, 2);
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "manifold_junction").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 2);
}

#[test]
fn closed_shell_on_revolved_variants_axis_x_placed_cw_and_negative_side() {
    // #211: Verify closed revolution shell across axis: x, CW meridian, negative-radius side,
    // and placed rotated frame.
    let egg_vol = |r1: f64, r2: f64, off: f64| -> f64 {
        let hemi = 2. * PI * r1.powi(3) / 3.;
        let y_top = (r2 * r2 - off * off).sqrt();
        let ogive = PI
            * ((r2 * r2 + off * off) * y_top
                - y_top.powi(3) / 3.
                - off * (y_top * off + r2 * r2 * (y_top / r2).asin()));
        hemi + ogive
    };
    let expected = egg_vol(10., 25., 15.) - egg_vol(9., 24., 15.);

    // CW-wound meridian on +X side about axis: y.
    let cw = r#"partdown 3
part "EggCW" {
  sketch plan on xy {
    shape = path([0,20], arc([10,0], center: [-15,0], way: cw), arc([0,-10], center: [0,0], way: cw))
  }
  body = revolve(plan, axis: y)
  hollow = shell(wall: 1)
}"#;
    // Negative-radius (-X) meridian about axis: y.
    let neg_r = r#"partdown 3
part "EggNegR" {
  sketch plan on xy {
    shape = path([0,-10], arc([-10,0], center: [0,0], way: cw), arc([0,20], center: [15,0], way: cw))
  }
  body = revolve(plan, axis: y)
  hollow = shell(wall: 1)
}"#;
    // Rotated to revolve about axis: x.
    let axis_x = r#"partdown 3
part "EggAxisX" {
  sketch plan on xy {
    shape = path([-10,0], arc([0,10], center: [0,0], way: cw), arc([20,0], center: [0,-15], way: cw))
  }
  body = revolve(plan, axis: x)
  hollow = shell(wall: 1)
}"#;
    // Placed tilted frame.
    let placed = r#"partdown 3
part "EggPlaced" {
  frame tilted = place(origin: [5, -3, 2], z: [0, 0.6, 0.8], x: [1, 0, 0])
  sketch plan on tilted {
    shape = path([0,-10], arc([10,0], center: [0,0], way: ccw), arc([0,20], center: [-15,0], way: ccw))
  }
  body = revolve(plan, axis: y)
  hollow = shell(wall: 1)
}"#;

    for (label, src) in [
        ("cw", cw),
        ("neg_r", neg_r),
        ("axis_x", axis_x),
        ("placed", placed),
    ] {
        let m = build(src).unwrap();
        assert!(
            (m.measurements().volume - expected).abs() < 1e-4,
            "{label}: vol {} vs {expected}",
            m.measurements().volume
        );
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), label).unwrap();
        assert!(check::check(&b).is_empty(), "{label}");
        assert_eq!(b.solid(b.solid_ids().next().unwrap()).shells.len(), 2);
    }
}

#[test]
fn mixed_arc_spline_cw_smooth_both_start_end_and_cache_invalidation() {
    // #219: Arc at start & end of closed loop, CW arc, smooth: both, and IncrementalCache invalidation.
    let start_arc = r#"partdown 2
part "StartArc" {
  sketch plan on xy {
    profile = path([0,2], arc([2,0], center: [2,2], way: ccw), spline([[5,0],[8,2],[10,5]], smooth: start), line([10,8]), line([0,8]))
  }
  body = extrude(plan, 2)
}"#;
    let both_smooth = r#"partdown 2
part "BothSmooth" {
  sketch plan on xy {
    profile = path([0,0], line([4,0]), arc([6,2], center: [4,2], way: ccw), spline([[6,5],[4,7],[0,8]], smooth: both), line([0,0]))
  }
  body = extrude(plan, 2)
}"#;
    for (label, src) in [("start_arc", start_arc), ("both_smooth", both_smooth)] {
        let m = build(src).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), label).unwrap();
        assert!(check::check(&b).is_empty(), "{label}");
        assert!((measure::volume(&b) - m.measurements().volume).abs() < 1e-6);
    }

    // Cache invalidation when only arc direction (`ccw` vs `cw`) changes on identical endpoints.
    let arc_ccw = r#"partdown 2
part "ArcCache" {
  sketch plan on xy {
    profile = path([0,0], line([8,0]), arc([10,2], radius: 2, way: ccw), spline([[10,5],[8,8]]), line([0,8]))
  }
  body = extrude(plan, 2)
}"#;
    let arc_cw = arc_ccw.replace("way: ccw", "way: cw");
    let mut cache = partup::IncrementalCache::new();
    let v1 = cache
        .compile(&parse(arc_ccw).unwrap(), &BTreeMap::new())
        .unwrap();
    let v2 = cache
        .compile(&parse(&arc_cw).unwrap(), &BTreeMap::new())
        .unwrap();
    assert!(
        (v1.model().measurements().volume - v2.model().measurements().volume).abs() > 2.0,
        "ccw {} vs cw {}",
        v1.model().measurements().volume,
        v2.model().measurements().volume
    );
}

#[cfg(any(feature = "ap242", feature = "survey"))]
#[test]
fn thickened_step_sheet_multi_face_hole_first_nurbs_additive_and_cache() {
    let dir = common::TempDir::new("batch_c_thicken_extra");

    // 1. Multi-face open STEP sheet (2 perpendicular faces of a 10x10x10 box -> L-bracket sheet).
    let bx_model = build(
        r#"partdown 2 part "B" { sketch s on xy { r = rect(10, 10, center: [5, 5]) } b = extrude(s, 10) }"#,
    )
    .unwrap();
    let bx = step::read_part(export_step(&bx_model).unwrap().as_bytes(), "box").unwrap();
    let top_f = bx
        .face_ids()
        .find(|&f| {
            matches!(bx.face(f).surface, springrep::geom::Surface::Plane(ref p)
                if p.frame.z.z.abs() > 0.9 && p.frame.origin.z > 9.0)
        })
        .unwrap();
    let front_f = bx
        .face_ids()
        .find(|&f| {
            matches!(bx.face(f).surface, springrep::geom::Surface::Plane(ref p)
                if p.frame.z.y.abs() > 0.9 && p.frame.origin.y < 1.0)
        })
        .unwrap();
    let l_sheet = springrep::sheet::from_faces(&bx, &[top_f, front_f]).unwrap();
    let l_step = dir.join("l_sheet.step");
    fs::write(&l_step, step::write(&l_sheet, "l_sheet").unwrap()).unwrap();
    let l_part = dir.join("l_thick.part");
    fs::write(
        &l_part,
        r#"partdown 3 part "L" { s = import("l_sheet.step", thick: 1 mm, side: inside) }"#,
    )
    .unwrap();
    let m_l = build_at(&l_part).unwrap();
    // Two 10x10 faces thickened 1 mm inward share a 1x1x10 corner -> 100 + 100 - 10 = 190 mm^3.
    assert!(
        (m_l.measurements().volume - 190.0).abs() < 1e-4,
        "L-sheet vol {}",
        m_l.measurements().volume
    );

    // 2. Open STEP sheet with an inner hole where FACE_BOUND appears BEFORE FACE_OUTER_BOUND.
    let plate_model = build(
        r#"partdown 2 part "P" {
          sketch s on xy { r = rect(20, 20) - circle(d: 6) }
          b = extrude(s, 4)
        }"#,
    )
    .unwrap();
    let plate_b = step::read_part(export_step(&plate_model).unwrap().as_bytes(), "plate").unwrap();
    let plate_top = plate_b
        .face_ids()
        .find(|&f| {
            matches!(plate_b.face(f).surface, springrep::geom::Surface::Plane(ref p)
                if p.frame.z.z.abs() > 0.9 && p.frame.origin.z > 3.5)
        })
        .unwrap();
    let hole_sheet = springrep::sheet::from_faces(&plate_b, &[plate_top]).unwrap();
    let mut hole_step_text = step::write(&hole_sheet, "hole_sheet").unwrap();
    // Swap the bound list order in ADVANCED_FACE so the inner FACE_BOUND precedes FACE_OUTER_BOUND.
    if let Some(pos) = hole_step_text.find("ADVANCED_FACE('',(#") {
        let rest = &hole_step_text[pos..];
        if let Some(end) = rest.find("),") {
            let list = &rest["ADVANCED_FACE('',(".len()..end];
            let items: Vec<&str> = list.split(',').collect();
            if items.len() == 2 {
                let swapped = format!("{},{}", items[1], items[0]);
                hole_step_text.replace_range(pos + "ADVANCED_FACE('',(".len()..pos + end, &swapped);
            }
        }
    }
    let hole_step = dir.join("hole_sheet.step");
    fs::write(&hole_step, &hole_step_text).unwrap();
    let hole_part = dir.join("hole_thick.part");
    fs::write(
        &hole_part,
        r#"partdown 3 part "HoleSheet" { s = import("hole_sheet.step", thick: 2 mm, side: outside) }"#,
    )
    .unwrap();
    let m_hole = build_at(&hole_part).unwrap();
    let expected_hole_vol = 2.0 * (400.0 - PI * 9.0);
    assert!(
        (m_hole.measurements().volume - expected_hole_vol).abs() < 1e-3,
        "hole sheet vol {} vs {expected_hole_vol}",
        m_hole.measurements().volume
    );

    // 3. Freeform NURBS open STEP surface thickened cleanly.
    let nurbs_surf = springrep::geom::NurbsSurface::new(
        (2, 1),
        (vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]),
        (3, 2),
        vec![
            springrep::math::Point3::new(0., 0., 0.),
            springrep::math::Point3::new(0., 10., 0.),
            springrep::math::Point3::new(5., 0., 2.),
            springrep::math::Point3::new(5., 10., 2.),
            springrep::math::Point3::new(10., 0., 0.),
            springrep::math::Point3::new(10., 10., 0.),
        ],
        None,
    )
    .unwrap();
    let piece = springrep::sew::Piece::whole(nurbs_surf, "arch").unwrap();
    let nurbs_sheet = springrep::sheet::from_piece(&piece, "arch").unwrap();
    let nurbs_step = dir.join("arch.step");
    fs::write(&nurbs_step, step::write(&nurbs_sheet, "arch").unwrap()).unwrap();
    let nurbs_part = dir.join("arch_thick.part");
    fs::write(
        &nurbs_part,
        r#"partdown 3 part "Arch" { s = import("arch.step", thick: 1 mm, side: both) }"#,
    )
    .unwrap();
    let m_arch = build_at(&nurbs_part).unwrap();
    assert!(m_arch.measurements().volume > 100.0);
    let b_arch = step::read_part(export_step(&m_arch).unwrap().as_bytes(), "arch").unwrap();
    assert!(check::check(&b_arch).is_empty());

    // 4. Thickened STEP sheet with `origin:` added onto existing stock + IncrementalCache invalidation.
    let sheet_pos = dir.join("sheet_pos.step");
    fs::write(&sheet_pos, open_rect_sheet_step(true)).unwrap();
    let combined_part = dir.join("combined.part");
    fs::write(
        &combined_part,
        r#"partdown 3 part "Combined" {
          sketch base_sk on xy { r = rect(10, 20, center: [5, 10]) }
          base = extrude(base_sk, 4)
          cap = import("sheet_pos.step", thick: 1 mm, side: outside, origin: [0, 0, -4])
        }"#,
    )
    .unwrap();
    let m_comb = build_at(&combined_part).unwrap();
    // base: z in [0, 4] (800 mm^3) + cap shifted +4 along Z (z in [4, 5], 200 mm^3) = 1000 mm^3.
    assert!((m_comb.measurements().volume - 1000.0).abs() < 1e-4);

    let p_a = dir.join("cache_a.part");
    let p_b = dir.join("cache_b.part");
    fs::write(
        &p_a,
        r#"partdown 3 part "C" { s = import("sheet_pos.step", thick: 1 mm, side: outside) }"#,
    )
    .unwrap();
    fs::write(
        &p_b,
        r#"partdown 3 part "C" { s = import("sheet_pos.step", thick: 2 mm, side: inside) }"#,
    )
    .unwrap();
    let mut cache = partup::IncrementalCache::new();
    let c1 = cache
        .compile_at(
            &parse(&fs::read_to_string(&p_a).unwrap()).unwrap(),
            &BTreeMap::new(),
            &p_a,
        )
        .unwrap();
    let c2 = cache
        .compile_at(
            &parse(&fs::read_to_string(&p_b).unwrap()).unwrap(),
            &BTreeMap::new(),
            &p_b,
        )
        .unwrap();
    assert!((c1.model().measurements().volume - 200.0).abs() < 1e-5);
    assert!((c2.model().measurements().volume - 400.0).abs() < 1e-5);
    assert!((c2.model().measurements().bbox_min[2] - (-2.0)).abs() < LINEAR);
}

#[test]
fn multi_solid_boolean_cut_and_two_by_two_add_stay_valid() {
    // #229: Multi-solid stock cut by multi-solid tool and multi-solid additive join.
    let src = r#"partdown 2
part "MultiSolidOps" {
  sketch pads_sk on xy {
    p = repeat(rect(16, 16), at: [[-20, 0], [20, 0]])
  }
  pads = extrude(pads_sk, 6)
  sketch bridge_sk on xy(4) {
    b = rect(48, 8)
  }
  bridge = extrude(bridge_sk, 4)
  sketch cuts_sk on xy(8) {
    c = repeat(circle(d: 6), at: [[-20, 0], [20, 0]])
  }
  holes = cut(cuts_sk, depth: 8)
}"#;
    let m = build(src).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "multi_solid").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
}
