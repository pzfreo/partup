//! Clean-room regression tests for:
//! - #282: STEP round-trip preservation of `RATIONAL_B_SPLINE_CURVE`, `PCURVE` / `SURFACE_CURVE`,
//!   and curved `B_SPLINE_SURFACE_WITH_KNOTS` shells (volume, surface deviation, watertightness).
//! - #283: Direct face `offset(...)` performance, tolerance preservation, and bounded fast-fail
//!   behavior on high-face-count imported STEP solids.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;
use std::time::Instant;

use springrep::{
    geom::Surface,
    math::{Frame, Point3, Vec3},
    measure, mesh,
    mesh::MeshOptions,
    step,
};

fn temp_dir(tag: &str) -> std::path::PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("partup_{tag}_{}_{}", std::process::id(), nanos));
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn compile_src(src: &str) -> partup::Result<partup::Compiled> {
    let part = partup::parse(src)?;
    partup::compile(&part, &BTreeMap::new())
}

fn compile_src_at(src: &str, dir: &Path) -> partup::Result<partup::Compiled> {
    let part = partup::parse(src)?;
    partup::compile_at(&part, &BTreeMap::new(), dir)
}

/// Measure max point-to-surface distance from sampled edge points on `candidate` faces to the
/// nearest face surface in `reference`.
fn max_edge_surface_deviation(
    reference: &springrep::topo::Brep,
    candidate: &springrep::topo::Brep,
) -> f64 {
    let ref_surfaces: Vec<&Surface> = reference
        .face_ids()
        .map(|f| &reference.face(f).surface)
        .collect();
    let mut worst = 0.0_f64;
    for f in candidate.face_ids() {
        for &lp in &candidate.face(f).loops {
            for &c in &candidate.lp(lp).coedges {
                let edge = candidate.edge(candidate.coedge(c).edge);
                let Some(curve) = &edge.curve else {
                    continue;
                };
                let (t0, t1) = edge.range;
                for k in 0..=8 {
                    let p = curve.eval(t0 + (t1 - t0) * k as f64 / 8.0);
                    let min_d = ref_surfaces
                        .iter()
                        .map(|rs| {
                            let uv = rs.project(p);
                            rs.eval(uv.x, uv.y).dist(p)
                        })
                        .fold(f64::INFINITY, f64::min);
                    worst = worst.max(min_d);
                }
            }
        }
    }
    worst
}

/// Build a curved multi-section lofted BSpline shell STEP file with rational curves, cylinders,
/// planes, and `B_SPLINE_SURFACE_WITH_KNOTS` faces, exported as an external AP214 file.
fn build_curved_bspline_loft_step() -> String {
    let loft_src = r#"partdown 2
part "CurvedBsplineLoft" {
  sketch s0 on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
    p = round(rect(60, 40), 6)
  }
  sketch s1 on place(origin: [0, 0, 25], z: [0, 0, 1], x: [1, 0, 0]) {
    p = round(rect(52, 34), 8)
  }
  sketch s2 on place(origin: [0, 0, 50], z: [0, 0, 1], x: [1, 0, 0]) {
    p = round(rect(58, 38), 6)
  }
  shell_body = loft([s0, s1, s2])

  sketch hole on place(origin: [0, 0, 50], z: [0, 0, 1], x: [1, 0, 0]) {
    h = circle(d: 16, center: [0, 0])
  }
  bore = cut(hole)
}
"#;
    let compiled = compile_src(loft_src).expect("compile curved BSpline loft");
    compiled
        .export_step()
        .expect("export loft STEP")
        .replace("'springrep'", "'external-cad'")
}

/// Build a curved bicubic `B_SPLINE_SURFACE_WITH_KNOTS` roof unioned with a cylindrical boss,
/// exported as an external AP214 file with realistic AP214 uncertainty (`1e-4 mm`).
fn build_curved_roof_step() -> String {
    let u = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let v = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let heights = [
        vec![20.0, 22.0, 20.0],
        vec![23.0, 26.0, 23.0],
        vec![20.0, 22.0, 20.0],
    ];
    let slab = springrep::primitive::slab(&Frame::WORLD, [40.0, 30.0], (&u, &v), &heights, "roof")
        .expect("curved BSpline slab");
    let boss_frame = Frame::new(Point3::new(20.0, 15.0, 0.0), Vec3::Z, Vec3::X).unwrap();
    let boss = springrep::primitive::cylinder(&boss_frame, 6.0, 32.0, "boss").unwrap();
    let combined = springrep::boolean::union(&slab, &boss).expect("union slab + boss");
    step::write(&combined, "curved_roof")
        .expect("write curved roof STEP")
        .replace("'springrep'", "'external-cad'")
        .replace("1.E-7,", "1.E-4,")
}

/// Minimal valid AP214 STEP box `[0,10]^3` whose top face is a bilinear
/// `B_SPLINE_SURFACE_WITH_KNOTS` (`u, v in [0, 1]`, `S(u,v) = (10u, 10v, 10)`) and whose front top
/// edge carries a genuine non-uniform-weight 3D `RATIONAL_B_SPLINE_CURVE` (weights `1, 2, 1`)
/// paired with a matching 2D `RATIONAL_B_SPLINE_CURVE` `PCURVE` (weights `1, 2, 1`) inside a
/// `SURFACE_CURVE`, plus a `2e-5 mm` tolerant offset on the opposite top edge within stated
/// `UNCERTAINTY_MEASURE_WITH_UNIT(1e-4)`.
fn build_rational_2d_pcurve_and_tolerant_edge_step() -> String {
    r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('rational 2d pcurve test'),'2;1');
FILE_NAME('rat2d.step','2026-12-29T00:00:00',(''),(''),'external-cad','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#1,'distance_accuracy_value','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('',''));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(10.,10.,0.));
#13=CARTESIAN_POINT('',(0.,10.,0.));
#14=CARTESIAN_POINT('',(0.,0.,10.));
#15=CARTESIAN_POINT('',(10.,0.,10.));
#16=CARTESIAN_POINT('',(10.,10.,10.));
#17=CARTESIAN_POINT('',(0.,10.,10.));
#18=CARTESIAN_POINT('',(5.,0.,10.));
#19=CARTESIAN_POINT('',(10.,10.,10.00002));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#24=VERTEX_POINT('',#14);
#25=VERTEX_POINT('',#15);
#26=VERTEX_POINT('',#16);
#27=VERTEX_POINT('',#17);
#30=DIRECTION('',(1.,0.,0.));
#31=DIRECTION('',(0.,1.,0.));
#32=DIRECTION('',(0.,0.,1.));
#33=DIRECTION('',(-1.,0.,0.));
#34=DIRECTION('',(0.,-1.,0.));
#35=DIRECTION('',(0.,0.,-1.));
#40=AXIS2_PLACEMENT_3D('',#10,#35,#30);
#41=PLANE('',#40);
#42=AXIS2_PLACEMENT_3D('',#10,#34,#30);
#43=PLANE('',#42);
#44=AXIS2_PLACEMENT_3D('',#11,#30,#31);
#45=PLANE('',#44);
#46=AXIS2_PLACEMENT_3D('',#13,#31,#33);
#47=PLANE('',#46);
#48=AXIS2_PLACEMENT_3D('',#10,#33,#34);
#49=PLANE('',#48);
#50=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#14,#17),(#15,#16)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
#60=VECTOR('',#30,1.);
#61=VECTOR('',#31,1.);
#62=VECTOR('',#32,1.);
#63=VECTOR('',#33,1.);
#64=VECTOR('',#34,1.);
#70=LINE('',#10,#60);
#71=LINE('',#11,#61);
#72=LINE('',#12,#63);
#73=LINE('',#13,#64);
#74=LINE('',#10,#62);
#75=LINE('',#11,#62);
#76=LINE('',#12,#62);
#77=LINE('',#13,#62);
#78=LINE('',#15,#61);
#79=LINE('',#19,#63);
#80=LINE('',#17,#64);
#81=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#14,#18,#15),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,2.,1.)) REPRESENTATION_ITEM(''));
#82=CARTESIAN_POINT('',(0.,0.));
#83=CARTESIAN_POINT('',(0.5,0.));
#84=CARTESIAN_POINT('',(1.,0.));
#85=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#82,#83,#84),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,2.,1.)) REPRESENTATION_ITEM(''));
#86=DEFINITIONAL_REPRESENTATION('',(#85),#6);
#87=PCURVE('',#50,#86);
#88=SURFACE_CURVE('',#81,(#87),.CURVE_3D.);
#90=EDGE_CURVE('',#20,#21,#70,.T.);
#91=EDGE_CURVE('',#21,#22,#71,.T.);
#92=EDGE_CURVE('',#22,#23,#72,.T.);
#93=EDGE_CURVE('',#23,#20,#73,.T.);
#94=EDGE_CURVE('',#20,#24,#74,.T.);
#95=EDGE_CURVE('',#21,#25,#75,.T.);
#96=EDGE_CURVE('',#22,#26,#76,.T.);
#97=EDGE_CURVE('',#23,#27,#77,.T.);
#98=EDGE_CURVE('',#24,#25,#88,.T.);
#99=EDGE_CURVE('',#25,#26,#78,.T.);
#100=EDGE_CURVE('',#26,#27,#79,.T.);
#101=EDGE_CURVE('',#27,#24,#80,.T.);
#110=ORIENTED_EDGE('',*,*,#93,.F.);
#111=ORIENTED_EDGE('',*,*,#92,.F.);
#112=ORIENTED_EDGE('',*,*,#91,.F.);
#113=ORIENTED_EDGE('',*,*,#90,.F.);
#114=EDGE_LOOP('',(#110,#111,#112,#113));
#115=FACE_OUTER_BOUND('',#114,.T.);
#116=ADVANCED_FACE('bot',(#115),#41,.T.);
#120=ORIENTED_EDGE('',*,*,#90,.T.);
#121=ORIENTED_EDGE('',*,*,#95,.T.);
#122=ORIENTED_EDGE('',*,*,#98,.F.);
#123=ORIENTED_EDGE('',*,*,#94,.F.);
#124=EDGE_LOOP('',(#120,#121,#122,#123));
#125=FACE_OUTER_BOUND('',#124,.T.);
#126=ADVANCED_FACE('front',(#125),#43,.T.);
#130=ORIENTED_EDGE('',*,*,#91,.T.);
#131=ORIENTED_EDGE('',*,*,#96,.T.);
#132=ORIENTED_EDGE('',*,*,#99,.F.);
#133=ORIENTED_EDGE('',*,*,#95,.F.);
#134=EDGE_LOOP('',(#130,#131,#132,#133));
#135=FACE_OUTER_BOUND('',#134,.T.);
#136=ADVANCED_FACE('right',(#135),#45,.T.);
#140=ORIENTED_EDGE('',*,*,#92,.T.);
#141=ORIENTED_EDGE('',*,*,#97,.T.);
#142=ORIENTED_EDGE('',*,*,#100,.F.);
#143=ORIENTED_EDGE('',*,*,#96,.F.);
#144=EDGE_LOOP('',(#140,#141,#142,#143));
#145=FACE_OUTER_BOUND('',#144,.T.);
#146=ADVANCED_FACE('back',(#145),#47,.T.);
#150=ORIENTED_EDGE('',*,*,#93,.T.);
#151=ORIENTED_EDGE('',*,*,#94,.T.);
#152=ORIENTED_EDGE('',*,*,#101,.F.);
#153=ORIENTED_EDGE('',*,*,#97,.F.);
#154=EDGE_LOOP('',(#150,#151,#152,#153));
#155=FACE_OUTER_BOUND('',#154,.T.);
#156=ADVANCED_FACE('left',(#155),#49,.T.);
#160=ORIENTED_EDGE('',*,*,#98,.T.);
#161=ORIENTED_EDGE('',*,*,#99,.T.);
#162=ORIENTED_EDGE('',*,*,#100,.T.);
#163=ORIENTED_EDGE('',*,*,#101,.T.);
#164=EDGE_LOOP('',(#160,#161,#162,#163));
#165=FACE_OUTER_BOUND('',#164,.T.);
#166=ADVANCED_FACE('top',(#165),#50,.T.);
#170=CLOSED_SHELL('',(#116,#126,#136,#146,#156,#166));
#171=MANIFOLD_SOLID_BREP('rat_box',#170);
#172=ADVANCED_BREP_SHAPE_REPRESENTATION('rat_box',(#171),#5);
ENDSEC;
END-ISO-10303-21;
"#
    .to_string()
}

#[test]
fn step_roundtrip_preserves_rational_curves_pcurves_and_bspline_shell_fidelity() {
    let dir = temp_dir("issue282_bspline");
    let step_path = dir.join("shell.step");
    let input_step = build_curved_bspline_loft_step();
    fs::write(&step_path, &input_step).unwrap();

    let in_pcurves = input_step.matches("=PCURVE(").count();
    let in_surface_curves =
        input_step.matches("=SURFACE_CURVE(").count() + input_step.matches("=SEAM_CURVE(").count();
    let in_rational_curves = input_step.matches("RATIONAL_B_SPLINE_CURVE(").count();
    let in_bspline_surfaces = input_step.matches("B_SPLINE_SURFACE").count();
    assert!(in_pcurves > 0, "fixture must contain PCURVE entities");
    assert!(
        in_bspline_surfaces > 0,
        "fixture must contain B_SPLINE_SURFACE entities"
    );

    let ref_brep = step::read_part(input_step.as_bytes(), "ref").expect("read reference STEP");
    let (ref_area, ref_vol) = measure::area_and_volume(&ref_brep);

    // Zero-edit passthrough through PartUp: `stock = import("shell.step")`
    let part_src = "partdown 2\npart \"Passthrough\" {\n  stock = import(\"shell.step\")\n}\n";
    let compiled = compile_src_at(part_src, &dir).expect("compile zero-edit passthrough");
    let out_step = compiled.export_step().expect("export passthrough STEP");

    let out_pcurves = out_step.matches("=PCURVE(").count();
    let out_surface_curves =
        out_step.matches("=SURFACE_CURVE(").count() + out_step.matches("=SEAM_CURVE(").count();
    let out_rational_curves = out_step.matches("RATIONAL_B_SPLINE_CURVE(").count();

    assert!(
        out_pcurves >= in_pcurves,
        "PCURVE count dropped on zero-edit passthrough: {in_pcurves} -> {out_pcurves}"
    );
    assert!(
        out_surface_curves >= in_surface_curves,
        "SURFACE_CURVE/SEAM_CURVE count dropped on zero-edit passthrough: {in_surface_curves} -> {out_surface_curves}"
    );
    assert!(
        out_rational_curves >= in_rational_curves,
        "RATIONAL_B_SPLINE_CURVE count dropped on zero-edit passthrough: {in_rational_curves} -> {out_rational_curves}"
    );

    let out_brep = step::read_part(out_step.as_bytes(), "out").expect("re-read exported STEP");
    assert!(
        springrep::check::check(&out_brep).is_empty(),
        "re-imported STEP failed check"
    );
    let (out_area, out_vol) = measure::area_and_volume(&out_brep);
    let vol_rel = ((out_vol - ref_vol) / ref_vol).abs();
    let area_rel = ((out_area - ref_area) / ref_area).abs();
    assert!(
        vol_rel < 1e-4,
        "volume drifted by {:.4}% ({ref_vol} -> {out_vol}), expected < 0.01%",
        vol_rel * 100.0
    );
    assert!(
        area_rel < 1e-4,
        "area drifted by {:.4}% ({ref_area} -> {out_area}), expected < 0.01%",
        area_rel * 100.0
    );
    let max_dev = max_edge_surface_deviation(&ref_brep, &out_brep);
    assert!(
        max_dev < 0.02,
        "max surface deviation {max_dev:.6} mm exceeded 0.02 mm"
    );

    let m = mesh::tessellate(&out_brep, &MeshOptions::new(0.5, 0.5)).expect("tessellate output");
    for s in out_brep.solid_ids() {
        assert!(
            mesh::report(&out_brep, &m, s).watertight(),
            "re-exported STEP mesh is not watertight"
        );
    }

    // Localized boolean edit on one end of the curved BSpline shell must keep untouched BSpline
    // faces valid and watertight after re-export.
    let edited_src = r#"partdown 2
part "EditedShell" {
  stock = import("shell.step")
  sketch notch on place(origin: [0, 0, 50], z: [0, 0, 1], x: [1, 0, 0]) {
    n = rect(10, 10, center: [22, 0])
  }
  c = cut(notch, depth: 8)
}
"#;
    let edited = compile_src_at(edited_src, &dir).expect("compile edited curved shell");
    let edited_step = edited.export_step().expect("export edited curved shell");
    let edited_brep = step::read_part(edited_step.as_bytes(), "edited").expect("re-read edited");
    assert!(springrep::check::check(&edited_brep).is_empty());
    let em =
        mesh::tessellate(&edited_brep, &MeshOptions::new(0.5, 0.5)).expect("tessellate edited");
    for s in edited_brep.solid_ids() {
        assert!(
            mesh::report(&edited_brep, &em, s).watertight(),
            "edited curved shell mesh is not watertight"
        );
    }

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn step_roundtrip_preserves_tolerant_pcurves_and_rational_2d_pcurves() {
    let dir = temp_dir("issue282_tolerant_pcurve");

    // Part A: curved BSpline roof + cylindrical boss round-trip keeps all PCURVEs.
    let roof_path = dir.join("roof.step");
    let roof_step = build_curved_roof_step();
    fs::write(&roof_path, &roof_step).unwrap();
    let ref_brep = step::read_part(roof_step.as_bytes(), "ref").expect("read curved roof STEP");
    let (ref_area, ref_vol) = measure::area_and_volume(&ref_brep);

    let compiled = compile_src_at(
        "partdown 2\npart \"RoofPass\" {\n  stock = import(\"roof.step\")\n}\n",
        &dir,
    )
    .expect("compile roof passthrough");
    let out_step = compiled.export_step().expect("export roof passthrough");
    let out_brep = step::read_part(out_step.as_bytes(), "out").expect("re-read roof STEP");
    assert!(springrep::check::check(&out_brep).is_empty());
    let (out_area, out_vol) = measure::area_and_volume(&out_brep);
    assert!(((out_vol - ref_vol) / ref_vol).abs() < 1e-4);
    assert!(((out_area - ref_area) / ref_area).abs() < 1e-4);
    let expected_coedges = out_brep
        .coedge_ids()
        .filter(|&c| !out_brep.edge(out_brep.coedge(c).edge).is_degenerate())
        .count();
    let got_pcurves = out_step.matches("=PCURVE(").count();
    assert_eq!(
        got_pcurves, expected_coedges,
        "dropped PCURVE entities on curved roof export: got {got_pcurves}, expected {expected_coedges}"
    );

    // Part B: STEP solid with both a genuine non-uniform-weight 3D + 2D RATIONAL_B_SPLINE_CURVE
    // PCURVE AND a 2e-5 mm tolerant edge (within stated 1e-4 mm uncertainty) preserves BOTH
    // `RATIONAL_B_SPLINE_CURVE` entities AND all 24 `PCURVE` entities across zero-edit PartUp
    // import -> export!
    let rat_path = dir.join("rat2d.step");
    let rat_step = build_rational_2d_pcurve_and_tolerant_edge_step();
    let in_rat = rat_step.matches("RATIONAL_B_SPLINE_CURVE(").count();
    assert_eq!(in_rat, 2, "fixture has 3D + 2D RATIONAL_B_SPLINE_CURVE");
    fs::write(&rat_path, &rat_step).unwrap();

    let rat_compiled = compile_src_at(
        "partdown 2\npart \"RatPass\" {\n  stock = import(\"rat2d.step\")\n}\n",
        &dir,
    )
    .expect("compile rational 2D pcurve passthrough");
    let rt_step = rat_compiled
        .export_step()
        .expect("export rational 2D pcurve STEP");
    let out_rat = rt_step.matches("RATIONAL_B_SPLINE_CURVE(").count();
    assert!(
        out_rat >= in_rat,
        "RATIONAL_B_SPLINE_CURVE dropped on STEP round-trip: {in_rat} -> {out_rat}"
    );
    let rt_pcurves = rt_step.matches("=PCURVE(").count();
    assert_eq!(
        rt_pcurves, 24,
        "tolerant-edge PCURVE dropped on STEP round-trip: got {rt_pcurves}, expected 24"
    );
    let rt_brep = step::read_part(rt_step.as_bytes(), "rt").expect("re-read rat2d STEP");
    assert!(springrep::check::check(&rt_brep).is_empty());
    assert!((measure::volume(&rt_brep) - 1000.0).abs() < 0.05);

    let _ = fs::remove_dir_all(&dir);
}

/// Build a clean-room high-face-count ribbed housing (~200+ faces, including an annular planar
/// boss surrounded by a fillet plus a dense array of ribs and holes) and export to STEP.
fn build_ribbed_housing_step() -> (String, usize, f64) {
    let mut src = String::from(
        r#"partdown 2
part "RibbedHousing" {
  sketch base_sk on xy {
    b = rect(200, 160, center: [0, 0])
  }
  base = extrude(base_sk, 12)

  sketch ribs_sk on place(origin: [0, 0, 12], z: [0, 0, 1], x: [1, 0, 0]) {
"#,
    );
    let mut rib_names = Vec::new();
    for i in 0..6 {
        let x = -75.0 + i as f64 * 30.0;
        let name = format!("rx{i}");
        src.push_str(&format!("    {name} = rect(4, 140, center: [{x}, 0])\n"));
        rib_names.push(name);
    }
    for j in 0..5 {
        let y = -60.0 + j as f64 * 30.0;
        if y.abs() < 1.0 {
            continue;
        }
        let name = format!("ry{j}");
        src.push_str(&format!("    {name} = rect(180, 4, center: [0, {y}])\n"));
        rib_names.push(name);
    }
    src.push_str(&format!("    ribs_all = {}\n", rib_names.join(" + ")));
    src.push_str(
        r#"  }
  ribs = extrude(ribs_sk, 16)

  sketch boss_sk on place(origin: [0, 0, 12], z: [0, 0, 1], x: [1, 0, 0]) {
    b = circle(d: 22, center: [0, 0])
  }
  boss = extrude(boss_sk, 12)

  sketch bore_sk on place(origin: [0, 0, 24], z: [0, 0, 1], x: [1, 0, 0]) {
    h = circle(d: 10, center: [0, 0])
  }
  bore = cut(bore_sk, depth: 24)

  sketch holes_sk on place(origin: [0, 0, 12], z: [0, 0, 1], x: [1, 0, 0]) {
"#,
    );
    for i in 0..5 {
        let x = -60.0 + i as f64 * 30.0;
        for j in 0..4 {
            let y = -45.0 + j as f64 * 30.0;
            if x.hypot(y) < 25.0 {
                continue;
            }
            src.push_str(&format!(
                "    h{i}_{j} = circle(d: 6, center: [{x}, {y}])\n"
            ));
        }
    }
    src.push_str(
        r#"  }
  holes = cut(holes_sk, depth: 12)
  boss_rnd = fillet(edges(boss.top, boss.sides), 2.0)
}
"#,
    );

    let compiled = compile_src(&src).expect("compile ribbed housing");
    let step_text = compiled
        .export_step()
        .expect("export ribbed housing STEP")
        .replace("'springrep'", "'external-cad'");
    let brep = step::read_part(step_text.as_bytes(), "housing").expect("re-read housing STEP");
    let faces = brep.face_count();
    let vol = measure::volume(&brep);
    assert!(
        faces >= 180,
        "expected high-face-count housing (>= 180 faces), got {faces}"
    );
    (step_text, faces, vol)
}

#[test]
fn direct_face_offset_on_high_face_count_imported_step_is_fast_and_never_hangs() {
    let dir = temp_dir("issue283_offset_perf");
    let step_path = dir.join("housing.step");
    let (housing_step, face_count, base_vol) = build_ribbed_housing_step();
    fs::write(&step_path, &housing_step).unwrap();

    // Case 1: Valid direct offset (+5 mm) on the bottom face of the high-face-count housing
    // must succeed cleanly well under 15s.
    let valid_src = r#"partdown 2
part "OffsetValid" {
  stock = import("housing.step")
  raised = offset(stock.near([95, 75, 0]), by: 5)
}
"#;
    let t0 = Instant::now();
    let valid = compile_src_at(valid_src, &dir).expect("offset bottom face of housing");
    let dt_valid = t0.elapsed();
    assert!(
        dt_valid.as_secs_f64() < 15.0,
        "valid direct face offset on {face_count}-face housing took {:.2}s (>= 15s)",
        dt_valid.as_secs_f64()
    );
    let out_step = valid.export_step().expect("export offset housing");
    let out_brep = step::read_part(out_step.as_bytes(), "out").expect("re-read offset housing");
    assert!(springrep::check::check(&out_brep).is_empty());
    let new_vol = measure::volume(&out_brep);
    assert!(
        new_vol > base_vol + 100_000.0,
        "expected volume gain from +5 mm bottom offset: {base_vol} -> {new_vol}"
    );

    // Case 2: Direct offset (+10 mm) on the annular planar boss top face surrounded by an R2
    // fillet (moving past the fillet) must either succeed cleanly OR fail fast (< 15s) with an
    // explicit error rather than hanging for minutes.
    let boss_src = r#"partdown 2
part "OffsetBossPastFillet" {
  stock = import("housing.step")
  raised = offset(stock.near([8, 0, 24]), by: 10)
}
"#;
    let t1 = Instant::now();
    let boss_res = compile_src_at(boss_src, &dir);
    let dt_boss = t1.elapsed();
    assert!(
        dt_boss.as_secs_f64() < 15.0,
        "boss offset past fillet on {face_count}-face housing took {:.2}s (>= 15s)",
        dt_boss.as_secs_f64()
    );
    if let Ok(c) = boss_res {
        let s = c.export_step().expect("export boss offset");
        let b = step::read_part(s.as_bytes(), "boss_out").expect("re-read boss offset");
        assert!(springrep::check::check(&b).is_empty());
    }

    // Case 3: Direct face offset on a tolerant imported STEP solid (carrying a 2e-5 mm tolerant
    // edge + rational 2D pcurve on the top face) offsets the bottom face cleanly while preserving
    // untouched edge tolerances and rational entities.
    let rat_path = dir.join("rat2d.step");
    fs::write(&rat_path, build_rational_2d_pcurve_and_tolerant_edge_step()).unwrap();
    let tol_offset_src = r#"partdown 2
part "OffsetTolerantSolid" {
  stock = import("rat2d.step")
  grown = offset(stock.near([5, 5, 0]), by: 3)
}
"#;
    let tol_out = compile_src_at(tol_offset_src, &dir).expect("offset bottom of tolerant solid");
    let tol_step = tol_out.export_step().expect("export offset tolerant solid");
    assert!(
        tol_step.matches("RATIONAL_B_SPLINE_CURVE(").count() >= 2,
        "offsetting an unrelated face dropped untouched RATIONAL_B_SPLINE_CURVE entities"
    );
    let tol_brep = step::read_part(tol_step.as_bytes(), "tol_out").expect("re-read tolerant solid");
    assert!(springrep::check::check(&tol_brep).is_empty());
    assert!(
        (measure::volume(&tol_brep) - 1300.0).abs() < 0.1,
        "expected volume ~1300 after +3 mm bottom offset, got {}",
        measure::volume(&tol_brep)
    );

    // Case 4: When direct face offset hits its wall-clock budget (`PARTUP_OFFSET_TIMEOUT_MS=0`),
    // the CLI reports an actionable `E_MODEL` diagnostic suggesting `extrude(...)` or `cut(...)`.
    let part_path = dir.join("timeout_case.part");
    fs::write(&part_path, valid_src).unwrap();
    let out_step_path = dir.join("timeout_out.step");
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .args([
            "build",
            part_path.to_str().unwrap(),
            "-o",
            out_step_path.to_str().unwrap(),
            "--json",
        ])
        .env("PARTUP_OFFSET_TIMEOUT_MS", "0")
        .output()
        .expect("run partup build with offset timeout");
    assert!(
        !output.status.success(),
        "expected non-zero exit when offset timeout is 0"
    );
    let combined = format!(
        "{}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        combined.contains("E_MODEL"),
        "expected E_MODEL diagnostic on timeout, got:\n{combined}"
    );
    assert!(
        combined.contains("extrude(...)") && combined.contains("cut(...)"),
        "expected extrude/cut suggestion on timeout, got:\n{combined}"
    );

    let _ = fs::remove_dir_all(&dir);
}
