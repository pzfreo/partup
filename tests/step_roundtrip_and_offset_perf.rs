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

/// Clean-room AP214 STEP solid with a curved, tilted degree-(2,2) `B_SPLINE_SURFACE_WITH_KNOTS`
/// whose knot domain `[0, 1] × [0, 1]` extends well past the trimmed face loop
/// `[0.25, 0.75] × [0.25, 0.75]` (`x, y ∈ [0, 10]` on `[-5, 15]²`).
///
/// The back curved `B_SPLINE_CURVE` edge (`#100`, `y = 10`, NO input `PCURVE` ->
/// `PCurve::Projected`) is shifted by `(+3e-5, 0, +2e-5)` mm (total 3D vertex gap `3.6e-5 mm <=
/// 1e-4 mm` stated uncertainty) while sharing unshifted vertices `#26`/`#27` with exact curved
/// neighbour edges `#99`/`#101`. This creates a genuine tangential UV gap `> 1e-6` on the tilted
/// NURBS surface and ensures `net_over_face` would clip the knot domain to zero margin without
/// the tolerant-face guard.
fn build_tilted_subdomain_tolerant_nurbs_step() -> String {
    // Surface: x(a) = -5 + 20a, y(b) = -5 + 20b,
    //          z(a, b) = 10 + (8a + 4a(1-a)) + (4b + 4b(1-b))
    // Bezier coeffs: g = [0, 6, 8], h = [0, 4, 4] -> z_ij = 10 + g_i + h_j.
    let xs = [-5.0, 5.0, 15.0];
    let ys = [-5.0, 5.0, 15.0];
    let gs = [0.0, 6.0, 8.0];
    let hs = [0.0, 4.0, 4.0];
    let mut pts = String::new();
    let mut rows = Vec::new();
    let mut id = 300;
    for i in 0..3 {
        let mut row = Vec::new();
        for j in 0..3 {
            let z = 10.0 + gs[i] + hs[j];
            pts.push_str(&format!(
                "#{id}=CARTESIAN_POINT('',({:.1},{:.1},{:.1}));\n",
                xs[i], ys[j], z
            ));
            row.push(format!("#{id}"));
            id += 1;
        }
        rows.push(format!("({})", row.join(",")));
    }
    let grid = rows.join(",");
    format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('tilted sub-domain tolerant NURBS solid'),'2;1');
FILE_NAME('tilted_nurbs_tol.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(10.,10.,0.));
#13=CARTESIAN_POINT('',(0.,10.,0.));
#14=CARTESIAN_POINT('',(0.,0.,14.5));
#15=CARTESIAN_POINT('',(10.,0.,18.5));
#16=CARTESIAN_POINT('',(10.,10.,20.5));
#17=CARTESIAN_POINT('',(0.,10.,16.5));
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
#46=AXIS2_PLACEMENT_3D('',#12,#31,#33);
#47=PLANE('',#46);
#48=AXIS2_PLACEMENT_3D('',#13,#33,#34);
#49=PLANE('',#48);
{pts}#50=B_SPLINE_SURFACE_WITH_KNOTS('',2,2,({grid}),.UNSPECIFIED.,.F.,.F.,.F.,(3,3),(3,3),(0.,1.),(0.,1.),.UNSPECIFIED.);
#60=VECTOR('',#30,1.);
#61=VECTOR('',#31,1.);
#62=VECTOR('',#33,1.);
#63=VECTOR('',#34,1.);
#64=VECTOR('',#32,1.);
#70=LINE('',#10,#60);
#71=LINE('',#11,#61);
#72=LINE('',#12,#62);
#73=LINE('',#13,#63);
#74=LINE('',#10,#64);
#75=LINE('',#11,#64);
#76=LINE('',#12,#64);
#77=LINE('',#13,#64);
#200=CARTESIAN_POINT('',(5.,0.,17.));
#201=B_SPLINE_CURVE_WITH_KNOTS('',2,(#14,#200,#15),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#202=CARTESIAN_POINT('',(10.,5.,20.));
#203=B_SPLINE_CURVE_WITH_KNOTS('',2,(#15,#202,#16),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#204=CARTESIAN_POINT('',(10.00003,10.,20.50002));
#205=CARTESIAN_POINT('',(5.00003,10.,19.00002));
#206=CARTESIAN_POINT('',(0.00003,10.,16.50002));
#207=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#204,#205,#206),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,1.000001,1.))REPRESENTATION_ITEM(''));
#208=CARTESIAN_POINT('',(0.,5.,16.));
#209=B_SPLINE_CURVE_WITH_KNOTS('',2,(#17,#208,#14),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#90=EDGE_CURVE('',#20,#21,#70,.T.);
#91=EDGE_CURVE('',#21,#22,#71,.T.);
#92=EDGE_CURVE('',#22,#23,#72,.T.);
#93=EDGE_CURVE('',#23,#20,#73,.T.);
#94=EDGE_CURVE('',#20,#24,#74,.T.);
#95=EDGE_CURVE('',#21,#25,#75,.T.);
#96=EDGE_CURVE('',#22,#26,#76,.T.);
#97=EDGE_CURVE('',#23,#27,#77,.T.);
#98=EDGE_CURVE('',#24,#25,#201,.T.);
#99=EDGE_CURVE('',#25,#26,#203,.T.);
#100=EDGE_CURVE('',#26,#27,#207,.T.);
#101=EDGE_CURVE('',#27,#24,#209,.T.);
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
#171=MANIFOLD_SOLID_BREP('tilted_nurbs_tol',#170);
#172=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#171),#5);
ENDSEC;
END-ISO-10303-21;
"#
    )
}

/// Regression for #290 (§2): zero-edit STEP passthrough preserves 2-D `RATIONAL_B_SPLINE_CURVE`
/// pcurves carried via `INTERSECTION_CURVE`, `TRIMMED_CURVE` wrappers, multi-item
/// `DEFINITIONAL_REPRESENTATION`, affinely reparameterized forward/reversed `[0, 1]` pcurve
/// domains, non-planar analytic (`CYLINDRICAL_SURFACE`) sub-uncertainty pcurves, and distinct
/// homogeneous weights on analytic `PLANE` surfaces.
#[test]
fn zero_edit_passthrough_preserves_analytic_intersection_and_reparam_rational_pcurves() {
    let dir = temp_dir("rational_290");

    // Case 1: Box with NURBS top + planar sides covering TRIMMED_CURVE(INTERSECTION_CURVE),
    // forward [0, 1] -> [0, 10] NURBS reparam, reversed [0, 1] -> [0, 10] Plane PCURVE with
    // distinct homogeneous weights (2, 4, 2) (cannot be masked by plane projection of 3D (1, 2, 1)),
    // and multi-item DEFINITIONAL_REPRESENTATION with weights (3, 6, 3).
    let step_path = dir.join("rat_analytic.step");
    let input = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('analytic intersection + trimmed + reparam rational 2D pcurves'),'2;1');
FILE_NAME('rat_analytic.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('2D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(10.,10.,0.));
#13=CARTESIAN_POINT('',(0.,10.,0.));
#14=CARTESIAN_POINT('',(0.,0.,10.));
#15=CARTESIAN_POINT('',(10.,0.,10.));
#16=CARTESIAN_POINT('',(10.,10.,10.));
#17=CARTESIAN_POINT('',(0.,10.,10.));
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
#46=AXIS2_PLACEMENT_3D('',#12,#31,#33);
#47=PLANE('',#46);
#48=AXIS2_PLACEMENT_3D('',#13,#33,#34);
#49=PLANE('',#48);
#50=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#14,#17),(#15,#16)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
#60=VECTOR('',#30,1.);
#61=VECTOR('',#31,1.);
#62=VECTOR('',#33,1.);
#63=VECTOR('',#34,1.);
#64=VECTOR('',#32,1.);
#70=LINE('',#10,#60);
#71=LINE('',#11,#61);
#72=LINE('',#12,#62);
#73=LINE('',#13,#63);
#74=LINE('',#10,#64);
#75=LINE('',#11,#64);
#76=LINE('',#12,#64);
#77=LINE('',#13,#64);
#780=CARTESIAN_POINT('',(5.,0.,10.));
#78=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#14,#780,#15),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,10.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,2.,1.))REPRESENTATION_ITEM(''));
#79=LINE('',#16,#62);
#80=LINE('',#17,#63);
#81=CARTESIAN_POINT('',(0.,0.));
#82=CARTESIAN_POINT('',(0.5,0.));
#83=CARTESIAN_POINT('',(1.,0.));
#84=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#81,#82,#83),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,2.,1.))REPRESENTATION_ITEM(''));
#840=TRIMMED_CURVE('',#84,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(1.)),.T.,.PARAMETER.);
#85=DEFINITIONAL_REPRESENTATION('',(#840),#6);
#86=PCURVE('',#50,#85);
#201=CARTESIAN_POINT('',(10.,10.));
#202=CARTESIAN_POINT('',(5.,10.));
#203=CARTESIAN_POINT('',(0.,10.));
#204=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#201,#202,#203),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((2.,4.,2.))REPRESENTATION_ITEM(''));
#205=DEFINITIONAL_REPRESENTATION('',(#204),#6);
#206=PCURVE('',#43,#205);
#880=INTERSECTION_CURVE('',#78,(#86,#206),.PCURVE_S1.);
#88=TRIMMED_CURVE('',#880,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(10.)),.T.,.PARAMETER.);
#218=CARTESIAN_POINT('',(10.,5.,10.));
#210=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#15,#218,#16),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,10.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,2.,1.))REPRESENTATION_ITEM(''));
#211=CARTESIAN_POINT('',(1.,0.));
#212=CARTESIAN_POINT('',(1.,0.5));
#213=CARTESIAN_POINT('',(1.,1.));
#214=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#211,#212,#213),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,10.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((3.,6.,3.))REPRESENTATION_ITEM(''));
#215=CARTESIAN_POINT('',(0.,0.));
#216=DEFINITIONAL_REPRESENTATION('',(#215,#214),#6);
#217=SURFACE_CURVE('',#210,(#219),.PCURVE_S1.);
#219=PCURVE('',#50,#216);
#90=EDGE_CURVE('',#20,#21,#70,.T.);
#91=EDGE_CURVE('',#21,#22,#71,.T.);
#92=EDGE_CURVE('',#22,#23,#72,.T.);
#93=EDGE_CURVE('',#23,#20,#73,.T.);
#94=EDGE_CURVE('',#20,#24,#74,.T.);
#95=EDGE_CURVE('',#21,#25,#75,.T.);
#96=EDGE_CURVE('',#22,#26,#76,.T.);
#97=EDGE_CURVE('',#23,#27,#77,.T.);
#98=EDGE_CURVE('',#24,#25,#88,.T.);
#99=EDGE_CURVE('',#25,#26,#217,.T.);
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
#171=MANIFOLD_SOLID_BREP('rat_analytic',#170);
#172=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#171),#5);
ENDSEC;
END-ISO-10303-21;
"#;
    fs::write(&step_path, input).unwrap();
    let pass_src = r#"partdown 2
part "RationalPassthrough290" {
  stock = import("rat_analytic.step")
}
"#;
    let compiled = compile_src_at(pass_src, &dir).expect("compile zero-edit passthrough");
    let out_step = compiled.export_step().expect("export passthrough STEP");
    let out_path = dir.join("pass.step");
    fs::write(&out_path, &out_step).unwrap();

    // Exact count: 2 3D rational edges (#78, #210) + 3 explicit 2D rational pcurves (#84 on NURBS,
    // #204 on PLANE with distinct weights (2,4,2), #214 from multi-item DEF_REP with weights
    // (3,6,3)) + 1 plane-projected 2D rational pcurve on right plane #45 = 6.
    assert_eq!(
        out_step.matches("RATIONAL_B_SPLINE_CURVE(").count(),
        6,
        "expected exactly 6 RATIONAL_B_SPLINE_CURVE entities in passthrough STEP:\n{out_step}"
    );
    assert_eq!(
        out_step
            .matches("RATIONAL_B_SPLINE_CURVE((2.0,4.0,2.0))")
            .count(),
        1,
        "expected analytic PLANE pcurve #206 to survive with its own (2,4,2) weights:\n{out_step}"
    );
    assert_eq!(
        out_step
            .matches("RATIONAL_B_SPLINE_CURVE((3.0,6.0,3.0))")
            .count(),
        1,
        "expected multi-item DEFINITIONAL_REPRESENTATION pcurve #214 with (3,6,3) weights:\n{out_step}"
    );

    let info_out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .args(["info", out_path.to_str().unwrap(), "--json"])
        .output()
        .expect("run partup info on pass.step");
    assert!(
        info_out.status.success(),
        "partup info failed on passthrough STEP:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&info_out.stdout),
        String::from_utf8_lossy(&info_out.stderr)
    );
    let info_json: serde_json::Value =
        serde_json::from_slice(&info_out.stdout).expect("parse partup info json");
    assert_eq!(
        info_json["warnings"].as_array().map(Vec::len).unwrap_or(0),
        0,
        "expected zero warnings from partup info on pass.step: {info_json}"
    );

    let rt = step::read_part(out_step.as_bytes(), "rt").expect("re-read passthrough STEP");
    assert!(springrep::check::check(&rt).is_empty());
    assert!((measure::volume(&rt) - 1000.0).abs() < 1e-6);

    // Case 2: Non-planar analytic CYLINDRICAL_SURFACE with exact 3D curves (0 mm error) and a
    // TRIMMED_CURVE-wrapped sub-uncertainty (2e-6 mm <= 1e-4 mm) [0, 1] 2D RATIONAL_B_SPLINE_CURVE
    // with weights (2, 4, 2). On a cylinder, PCurve::Projected would emit a non-rational curve, so
    // preserving (2, 4, 2) on both seam coedges proves built() + pcurve_gaps + file_track keep
    // analytic-surface rational pcurves without dropping them in exact().
    let cyl_path = dir.join("cyl_rat.step");
    let cyl_input = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('sub-uncertainty cylinder rational pcurve'),'2;1');
FILE_NAME('cyl_rat.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('2D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(0.,0.,10.));
#12=DIRECTION('',(0.,0.,1.));
#13=DIRECTION('',(1.,0.,0.));
#14=DIRECTION('',(0.,0.,-1.));
#15=AXIS2_PLACEMENT_3D('',#10,#12,#13);
#16=AXIS2_PLACEMENT_3D('',#11,#12,#13);
#17=AXIS2_PLACEMENT_3D('',#10,#14,#13);
#20=CARTESIAN_POINT('',(10.,0.,0.));
#21=CARTESIAN_POINT('',(10.,0.,10.));
#22=VERTEX_POINT('',#20);
#23=VERTEX_POINT('',#21);
#30=CYLINDRICAL_SURFACE('',#15,10.);
#31=PLANE('',#17);
#32=PLANE('',#16);
#40=CIRCLE('',#15,10.);
#41=CIRCLE('',#16,10.);
#42=CARTESIAN_POINT('',(10.,0.,5.));
#43=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#20,#42,#21),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,10.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,2.,1.))REPRESENTATION_ITEM(''));
#50=CARTESIAN_POINT('',(0.,0.));
#51=CARTESIAN_POINT('',(6.E-7,5.));
#52=CARTESIAN_POINT('',(0.,10.));
#53=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#50,#51,#52),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((2.,4.,2.))REPRESENTATION_ITEM(''));
#54=TRIMMED_CURVE('',#53,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(1.)),.T.,.PARAMETER.);
#55=DEFINITIONAL_REPRESENTATION('',(#54),#6);
#56=PCURVE('',#30,#55);
#57=SURFACE_CURVE('',#43,(#56),.PCURVE_S1.);
#58=TRIMMED_CURVE('',#57,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(10.)),.T.,.PARAMETER.);
#60=EDGE_CURVE('',#22,#22,#40,.T.);
#61=EDGE_CURVE('',#23,#23,#41,.T.);
#62=EDGE_CURVE('',#22,#23,#58,.T.);
#70=ORIENTED_EDGE('',*,*,#60,.T.);
#71=ORIENTED_EDGE('',*,*,#62,.T.);
#72=ORIENTED_EDGE('',*,*,#61,.F.);
#73=ORIENTED_EDGE('',*,*,#62,.F.);
#74=EDGE_LOOP('',(#70,#71,#72,#73));
#75=FACE_OUTER_BOUND('',#74,.T.);
#76=ADVANCED_FACE('cyl',(#75),#30,.T.);
#80=ORIENTED_EDGE('',*,*,#60,.F.);
#81=EDGE_LOOP('',(#80));
#82=FACE_OUTER_BOUND('',#81,.T.);
#83=ADVANCED_FACE('bot',(#82),#31,.T.);
#84=ORIENTED_EDGE('',*,*,#61,.T.);
#85=EDGE_LOOP('',(#84));
#86=FACE_OUTER_BOUND('',#85,.T.);
#87=ADVANCED_FACE('top',(#86),#32,.T.);
#90=CLOSED_SHELL('',(#76,#83,#87));
#91=MANIFOLD_SOLID_BREP('cyl_rat',#90);
#92=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#91),#5);
ENDSEC;
END-ISO-10303-21;
"#;
    fs::write(&cyl_path, cyl_input).unwrap();
    let cyl_src = r#"partdown 2
part "CylRationalPassthrough290" {
  stock = import("cyl_rat.step")
}
"#;
    let cyl_compiled = compile_src_at(cyl_src, &dir).expect("compile cylinder passthrough");
    let cyl_out = cyl_compiled.export_step().expect("export cylinder STEP");
    let cyl_out_path = dir.join("cyl_pass.step");
    fs::write(&cyl_out_path, &cyl_out).unwrap();
    assert_eq!(
        cyl_out
            .matches("RATIONAL_B_SPLINE_CURVE((2.0,4.0,2.0))")
            .count(),
        2,
        "expected both seam 2D rational pcurves on CYLINDRICAL_SURFACE to survive:\n{cyl_out}"
    );
    assert_eq!(
        cyl_out.matches("RATIONAL_B_SPLINE_CURVE(").count(),
        3,
        "expected 1 3D + 2 2D RATIONAL_B_SPLINE_CURVE entities on cylinder:\n{cyl_out}"
    );
    let cyl_info = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .args(["info", cyl_out_path.to_str().unwrap(), "--json"])
        .output()
        .expect("run partup info on cyl_pass.step");
    assert!(
        cyl_info.status.success(),
        "partup info failed on cyl_pass.step:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&cyl_info.stdout),
        String::from_utf8_lossy(&cyl_info.stderr)
    );
    let cyl_json: serde_json::Value =
        serde_json::from_slice(&cyl_info.stdout).expect("parse cyl partup info json");
    assert_eq!(
        cyl_json["warnings"].as_array().map(Vec::len).unwrap_or(0),
        0,
        "expected zero warnings from partup info on cyl_pass.step: {cyl_json}"
    );

    let _ = fs::remove_dir_all(&dir);
}

/// Regression for #290 (§1 & §3): zero-edit passthrough of a tolerant curved, tilted sub-domain
/// NURBS solid (where a shifted curved `B_SPLINE_CURVE` edge has `PCurve::Projected` and a genuine
/// tangential UV gap `> 1e-6`, and the NURBS knot domain extends past the trimmed face loop)
/// exports a watertight solid whose own STEP output re-imports cleanly via `partup info --json`
/// with zero warnings, zero open mesh edges, and no tolerance spread onto exact neighbours across
/// two consecutive round-trips.
#[test]
fn zero_edit_passthrough_and_self_reimport_of_tolerant_nurbs_solid_succeeds() {
    let dir = temp_dir("nurbs_reimport_290");
    let step_path = dir.join("tilted_nurbs_tol.step");
    let input = build_tilted_subdomain_tolerant_nurbs_step();
    fs::write(&step_path, &input).unwrap();

    // Non-vacuity precondition: verify the imported tilted NURBS solid actually carries a
    // `PCurve::Projected` tolerant curved edge with a tangential UV endpoint gap > 1e-6 on the
    // NURBS surface (exercising `tolerant_uv_anchors`, `net_over_face` tolerant guard, and
    // `eval_file_track`'s `tol_close` on self-re-import).
    let raw_in = step::read_part(input.as_bytes(), "raw_in").expect("read tilted NURBS fixture");
    assert!(springrep::check::check(&raw_in).is_empty());
    let (in_tol_verts, in_tol_edges) = raw_in.tolerant();
    assert!(
        !in_tol_edges.is_empty() && !in_tol_verts.is_empty(),
        "fixture must import with local edge/vertex tolerances"
    );
    let nurbs_face = raw_in
        .face_ids()
        .find(|&f| matches!(raw_in.face(f).surface, Surface::Nurbs(_)))
        .expect("tilted NURBS top face");
    let nurbs_surf = &raw_in.face(nurbs_face).surface;
    let mut max_uv_gap = 0.0_f64;
    let mut found_projected_tol = false;
    for &lp in &raw_in.face(nurbs_face).loops {
        for &c in &raw_in.lp(lp).coedges {
            let co = raw_in.coedge(c);
            let e = raw_in.edge(co.edge);
            if raw_in.edge_tolerance(co.edge) > springrep::tol::LINEAR {
                assert!(
                    matches!(co.pcurve, springrep::topo::PCurve::Projected { .. }),
                    "expected tolerant back edge to use PCurve::Projected"
                );
                found_projected_tol = true;
                let curve = e.curve.as_ref().unwrap();
                let (t0, t1) = e.range;
                for (t, v) in [(t0, e.start), (t1, e.end)] {
                    let raw_uv = nurbs_surf.project(curve.eval(t));
                    let vtx_uv = nurbs_surf.project(raw_in.vertex(v).point);
                    max_uv_gap = max_uv_gap.max(raw_uv.dist(vtx_uv));
                }
            }
        }
    }
    assert!(
        found_projected_tol,
        "expected tolerant PCurve::Projected edge on NURBS face"
    );
    assert!(
        max_uv_gap > 1e-6,
        "expected genuine tangential UV gap > 1e-6 on tilted NURBS face, got {max_uv_gap:.3e}"
    );

    let pass_src = r#"partdown 2
part "TiltedNurbsPassthrough290" {
  stock = import("tilted_nurbs_tol.step")
}
"#;
    let compiled = compile_src_at(pass_src, &dir).expect("compile tilted NURBS passthrough");
    let out_step = compiled.export_step().expect("export tilted NURBS STEP");
    let out_path = dir.join("pass.step");
    fs::write(&out_path, &out_step).unwrap();

    // 1. Self-re-import via `partup info pass.step --json` succeeds with zero warnings.
    let info_out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .args(["info", out_path.to_str().unwrap(), "--json"])
        .output()
        .expect("run partup info on pass.step");
    assert!(
        info_out.status.success(),
        "partup info rejected pass.step:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&info_out.stdout),
        String::from_utf8_lossy(&info_out.stderr)
    );
    let info_json: serde_json::Value =
        serde_json::from_slice(&info_out.stdout).expect("parse partup info json");
    assert_eq!(
        info_json["warnings"].as_array().map(Vec::len).unwrap_or(0),
        0,
        "expected zero warnings from partup info on pass.step: {info_json}"
    );

    // 2. Round-trip audit and mesh check report zero open mesh edges and valid solid.
    let (clean, rt_audit, _) = partup::verify_step_roundtrip(out_step.as_bytes(), "tilted_pass")
        .expect("verify_step_roundtrip");
    assert!(
        clean && rt_audit.solid_valid,
        "verify_step_roundtrip failed: clean={clean}, warnings={:?}",
        rt_audit.warnings
    );
    assert!(
        !rt_audit
            .warnings
            .iter()
            .any(|w| w.code == "open_mesh_edges"),
        "expected zero open_mesh_edges in verify_step_roundtrip: {:?}",
        rt_audit.warnings
    );
    let loaded = partup::load_step(out_step.as_bytes(), "tilted_pass").expect("load_step");
    let loaded_audit = loaded.audit(&partup::AuditOptions::default());
    assert!(
        loaded_audit.passed && loaded_audit.solid_valid,
        "loaded audit failed: {:?}",
        loaded_audit.warnings
    );

    // 3. Two consecutive round-trips stay watertight, preserve volume (~1783.333 mm^3), and do
    // not spread local tolerances onto exact neighbours.
    let rt1 = step::read_part(out_step.as_bytes(), "rt1").expect("read pass.step");
    assert!(springrep::check::check(&rt1).is_empty());
    let expected_vol = 100.0 * (17.0 + 5.0 / 6.0);
    assert!(
        (measure::volume(&rt1) - expected_vol).abs() < 1e-2,
        "expected volume ~{expected_vol:.4}, got {:.4}",
        measure::volume(&rt1)
    );
    let m1 = mesh::tessellate(&rt1, &MeshOptions::new(0.2, 0.2)).expect("mesh rt1");
    let s1 = rt1.solid_ids().next().unwrap();
    assert!(mesh::report(&rt1, &m1, s1).watertight());

    let out_step2 = step::write(&rt1, "rt2").expect("second export");
    let rt2 = step::read_part(out_step2.as_bytes(), "rt2").expect("second re-import");
    assert!(springrep::check::check(&rt2).is_empty());
    let m2 = mesh::tessellate(&rt2, &MeshOptions::new(0.2, 0.2)).expect("mesh rt2");
    let s2 = rt2.solid_ids().next().unwrap();
    assert!(mesh::report(&rt2, &m2, s2).watertight());
    assert_eq!(
        rt2.tolerant().1.len(),
        rt1.tolerant().1.len(),
        "local edge tolerance must not spread to exact neighbours across round-trips: rt1={:?} rt2={:?}",
        rt1.tolerant().1,
        rt2.tolerant().1
    );
    assert!(
        rt2.tolerant().1.len() < rt2.edge_ids().count(),
        "exact neighbour edges must remain at tol::LINEAR"
    );

    let _ = fs::remove_dir_all(&dir);
}

fn assert_partup_zero_edit_roundtrip(
    dir: &Path,
    stem: &str,
    step_text: &str,
    expected_faces: usize,
    expected_vol: f64,
    vol_tol_rel: f64,
) {
    let step_in = dir.join(format!("{stem}_in.step"));
    fs::write(&step_in, step_text).expect("write input STEP");

    let src = format!(
        "partdown 2\npart \"{stem}\" {{\n  base = import(\"{}\")\n}}\n",
        step_in.file_name().unwrap().to_str().unwrap()
    );
    let compiled = compile_src_at(&src, dir).expect("compile wrapper .part");
    let out_step = compiled.export_step().expect("export round-trip STEP");
    let step_out = dir.join(format!("{stem}_out.step"));
    fs::write(&step_out, &out_step).expect("write output STEP");

    // 1. CLI `partup info --json` succeeds on both input and round-tripped STEP.
    let info1 = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .args(["info", step_in.to_str().unwrap(), "--json"])
        .output()
        .expect("run partup info on input");
    assert!(
        info1.status.success(),
        "{stem}: input info failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&info1.stdout),
        String::from_utf8_lossy(&info1.stderr)
    );
    let info2 = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
        .args(["info", step_out.to_str().unwrap(), "--json"])
        .output()
        .expect("run partup info on output");
    assert!(
        info2.status.success(),
        "{stem}: round-trip info failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&info2.stdout),
        String::from_utf8_lossy(&info2.stderr)
    );
    let j2: serde_json::Value = serde_json::from_slice(&info2.stdout).expect("parse info2 JSON");
    assert_eq!(
        j2["warnings"].as_array().map(Vec::len).unwrap_or(0),
        0,
        "{stem}: expected zero warnings on round-trip STEP: {j2}"
    );
    assert_eq!(
        j2["faces"].as_u64(),
        Some(expected_faces as u64),
        "{stem}: expected {expected_faces} faces after round-trip: {j2}"
    );

    // 2. Kernel check, watertight mesh, volume preservation, and second self-round-trip.
    let rt1 = step::read_part(out_step.as_bytes(), "rt1").expect("read round-trip STEP");
    assert!(
        springrep::check::check(&rt1).is_empty(),
        "{stem}: check issues on rt1: {:?}",
        springrep::check::check(&rt1)
    );
    let v1 = measure::volume(&rt1);
    let rel_err = (v1 - expected_vol).abs() / expected_vol.max(1e-9);
    assert!(
        rel_err <= vol_tol_rel,
        "{stem}: expected volume ~{expected_vol:.4}, got {v1:.4} (rel err {rel_err:.6})"
    );
    let m1 = mesh::tessellate(&rt1, &MeshOptions::new(0.2, 0.2)).expect("mesh rt1");
    let s1 = rt1.solid_ids().next().unwrap();
    assert!(
        mesh::report(&rt1, &m1, s1).watertight(),
        "{stem}: rt1 mesh not watertight"
    );

    let out_step2 = step::write(&rt1, "rt2").expect("second export");
    let rt2 = step::read_part(out_step2.as_bytes(), "rt2").expect("second re-import");
    assert!(
        springrep::check::check(&rt2).is_empty(),
        "{stem}: check issues on rt2: {:?}",
        springrep::check::check(&rt2)
    );
    assert_eq!(
        rt2.face_ids().count(),
        expected_faces,
        "{stem}: face count drifted on second round-trip"
    );
    let m2 = mesh::tessellate(&rt2, &MeshOptions::new(0.2, 0.2)).expect("mesh rt2");
    let s2 = rt2.solid_ids().next().unwrap();
    assert!(
        mesh::report(&rt2, &m2, s2).watertight(),
        "{stem}: rt2 mesh not watertight"
    );
}

/// Clean-room regression for #302: a micro-edge (`1.5e-3 mm`) whose curve misses its faces by
/// `1e-3 mm` (exceeding `MAX_SHARE * length`) must collapse cleanly during tolerant import and
/// round-trip through PartUp with exact volume and watertight mesh.
#[test]
fn regression_302_micro_edge_collapse_roundtrips_cleanly() {
    let dir = temp_dir("reg302_micro_edge");
    // 10×10×10 box with a 1.5e-3 mm micro-edge #102 along (0, 0, 10) -> (0, 1.5e-3, 10) whose
    // underlying line is lifted by 1e-3 mm in +Z (gap 1e-3 > MAX_SHARE * 1.5e-3).
    let step_text = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('micro-edge collapse regression'),'2;1');
FILE_NAME('micro_edge.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-2),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(10.,10.,0.));
#13=CARTESIAN_POINT('',(0.,10.,0.));
#14=CARTESIAN_POINT('',(0.,0.,10.));
#15=CARTESIAN_POINT('',(10.,0.,10.));
#16=CARTESIAN_POINT('',(10.,10.,10.));
#17=CARTESIAN_POINT('',(0.,10.,10.));
#18=CARTESIAN_POINT('',(0.,0.0015,10.));
#19=CARTESIAN_POINT('',(0.,0.,10.001));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#24=VERTEX_POINT('',#14);
#25=VERTEX_POINT('',#15);
#26=VERTEX_POINT('',#16);
#27=VERTEX_POINT('',#17);
#28=VERTEX_POINT('',#18);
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
#46=AXIS2_PLACEMENT_3D('',#12,#31,#33);
#47=PLANE('',#46);
#48=AXIS2_PLACEMENT_3D('',#13,#33,#34);
#49=PLANE('',#48);
#50=AXIS2_PLACEMENT_3D('',#14,#32,#30);
#51=PLANE('',#50);
#60=VECTOR('',#30,1.);
#61=VECTOR('',#31,1.);
#62=VECTOR('',#33,1.);
#63=VECTOR('',#34,1.);
#64=VECTOR('',#32,1.);
#70=LINE('',#10,#60);
#71=LINE('',#11,#61);
#72=LINE('',#12,#62);
#73=LINE('',#13,#63);
#74=LINE('',#10,#64);
#75=LINE('',#11,#64);
#76=LINE('',#12,#64);
#77=LINE('',#13,#64);
#78=LINE('',#14,#60);
#79=LINE('',#15,#61);
#80=LINE('',#16,#62);
#81=LINE('',#17,#63);
#82=LINE('',#19,#63);
#90=EDGE_CURVE('',#20,#21,#70,.T.);
#91=EDGE_CURVE('',#21,#22,#71,.T.);
#92=EDGE_CURVE('',#22,#23,#72,.T.);
#93=EDGE_CURVE('',#23,#20,#73,.T.);
#94=EDGE_CURVE('',#20,#24,#74,.T.);
#95=EDGE_CURVE('',#21,#25,#75,.T.);
#96=EDGE_CURVE('',#22,#26,#76,.T.);
#97=EDGE_CURVE('',#23,#27,#77,.T.);
#98=EDGE_CURVE('',#24,#25,#78,.T.);
#99=EDGE_CURVE('',#25,#26,#79,.T.);
#100=EDGE_CURVE('',#26,#27,#80,.T.);
#101=EDGE_CURVE('',#27,#28,#81,.T.);
#102=EDGE_CURVE('',#28,#24,#82,.T.);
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
#152=ORIENTED_EDGE('',*,*,#102,.F.);
#153=ORIENTED_EDGE('',*,*,#101,.F.);
#154=ORIENTED_EDGE('',*,*,#97,.F.);
#155=EDGE_LOOP('',(#150,#151,#152,#153,#154));
#156=FACE_OUTER_BOUND('',#155,.T.);
#157=ADVANCED_FACE('left',(#156),#49,.T.);
#160=ORIENTED_EDGE('',*,*,#98,.T.);
#161=ORIENTED_EDGE('',*,*,#99,.T.);
#162=ORIENTED_EDGE('',*,*,#100,.T.);
#163=ORIENTED_EDGE('',*,*,#101,.T.);
#164=ORIENTED_EDGE('',*,*,#102,.T.);
#165=EDGE_LOOP('',(#160,#161,#162,#163,#164));
#166=FACE_OUTER_BOUND('',#165,.T.);
#167=ADVANCED_FACE('top',(#166),#51,.T.);
#170=CLOSED_SHELL('',(#116,#126,#136,#146,#157,#167));
#171=MANIFOLD_SOLID_BREP('micro_edge_box',#170);
#172=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#171),#5);
ENDSEC;
END-ISO-10303-21;
"#;
    assert_partup_zero_edit_roundtrip(&dir, "micro_edge", step_text, 6, 1000.0, 1e-4);
    let _ = fs::remove_dir_all(&dir);
}

/// Clean-room regression for #302: a tolerant closed `B_SPLINE_CURVE_WITH_KNOTS` ring
/// (`start == end` vertex with endpoint gap `2e-3 mm > tol::LINEAR`, `<< MAX_HEAL`) must be
/// recognized as closed by `topology::no_length` (never deleted as zero-length) and round-trip.
#[test]
fn regression_302_tolerant_closed_bspline_ring_roundtrips_cleanly() {
    let dir = temp_dir("reg302_closed_ring");
    // Periodic rational NURBS cylinder R = 5, H = 10 whose top rim is a single-vertex closed
    // (`start == end`) quadratic rational B-spline ring with end control point perturbed radially
    // by +2e-3 mm (`p0.dist(p1) = 2e-3 mm > tol::LINEAR`, `<< MAX_HEAL` and `<< 0.1 * full_len`).
    let r = 5.0_f64;
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let ring: [(f64, f64); 9] = [
        (r, 0.0),
        (r, r),
        (0.0, r),
        (-r, r),
        (-r, 0.0),
        (-r, -r),
        (0.0, -r),
        (r, -r),
        (r, 0.0),
    ];
    let mut pts = String::new();
    let mut rows = Vec::new();
    let mut id = 300;
    for &(x, y) in &ring {
        let mut row = Vec::new();
        for &z in &[0.0_f64, 10.0_f64] {
            pts.push_str(&format!(
                "#{id}=CARTESIAN_POINT('',({x:.6},{y:.6},{z:.6}));\n"
            ));
            row.push(format!("#{id}"));
            id += 1;
        }
        rows.push(format!("({})", row.join(",")));
    }
    let grid = rows.join(",");
    let w_row = [1.0, w, 1.0, w, 1.0, w, 1.0, w, 1.0]
        .iter()
        .map(|&wi| format!("({wi:.15},{wi:.15})"))
        .collect::<Vec<_>>()
        .join(",");
    let step_text = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('tolerant closed bspline ring regression'),'2;1');
FILE_NAME('closed_ring.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-2),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('2D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(0.,0.,10.));
#12=CARTESIAN_POINT('',(5.,0.,0.));
#13=CARTESIAN_POINT('',(5.,0.,10.));
#20=VERTEX_POINT('',#12);
#21=VERTEX_POINT('',#13);
#30=DIRECTION('',(1.,0.,0.));
#31=DIRECTION('',(0.,0.,1.));
#32=DIRECTION('',(0.,0.,-1.));
#40=AXIS2_PLACEMENT_3D('',#10,#31,#30);
#42=AXIS2_PLACEMENT_3D('',#10,#32,#30);
#43=PLANE('',#42);
#44=AXIS2_PLACEMENT_3D('',#11,#31,#30);
#45=PLANE('',#44);
{pts}#41=(BOUNDED_SURFACE()B_SPLINE_SURFACE(2,1,({grid}),.CYLINDRICAL_SURF.,.T.,.F.,.F.)B_SPLINE_SURFACE_WITH_KNOTS((3,2,2,2,3),(2,2),(0.,0.25,0.5,0.75,1.),(0.,10.),.UNSPECIFIED.)GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({w_row}))REPRESENTATION_ITEM('')SURFACE());
#50=CIRCLE('',#40,5.);
#60=CARTESIAN_POINT('',(5.,0.,10.));
#61=CARTESIAN_POINT('',(5.,5.,10.));
#62=CARTESIAN_POINT('',(0.,5.,10.));
#63=CARTESIAN_POINT('',(-5.,5.,10.));
#64=CARTESIAN_POINT('',(-5.,0.,10.));
#65=CARTESIAN_POINT('',(-5.,-5.,10.));
#66=CARTESIAN_POINT('',(0.,-5.,10.));
#67=CARTESIAN_POINT('',(5.,-5.,10.));
#68=CARTESIAN_POINT('',(5.002,0.,10.));
#69=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#60,#61,#62,#63,#64,#65,#66,#67,#68),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,2,2,2,3),(0.,0.25,0.5,0.75,1.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,{w:.15},1.,{w:.15},1.,{w:.15},1.,{w:.15},1.))REPRESENTATION_ITEM(''));
#70=CARTESIAN_POINT('',(0.,10.));
#71=DIRECTION('',(1.,0.));
#72=VECTOR('',#71,1.);
#73=LINE('',#70,#72);
#74=DEFINITIONAL_REPRESENTATION('',(#73),#6);
#75=PCURVE('',#41,#74);
#76=SURFACE_CURVE('',#69,(#75),.PCURVE_S1.);
#77=VECTOR('',#31,1.);
#78=LINE('',#12,#77);
#90=EDGE_CURVE('',#20,#20,#50,.T.);
#91=EDGE_CURVE('',#21,#21,#76,.T.);
#92=EDGE_CURVE('',#20,#21,#78,.T.);
#100=ORIENTED_EDGE('',*,*,#90,.F.);
#101=EDGE_LOOP('',(#100));
#102=FACE_OUTER_BOUND('',#101,.T.);
#103=ADVANCED_FACE('bot',(#102),#43,.T.);
#110=ORIENTED_EDGE('',*,*,#91,.T.);
#111=EDGE_LOOP('',(#110));
#112=FACE_OUTER_BOUND('',#111,.T.);
#113=ADVANCED_FACE('top',(#112),#45,.T.);
#120=ORIENTED_EDGE('',*,*,#90,.T.);
#121=ORIENTED_EDGE('',*,*,#92,.T.);
#122=ORIENTED_EDGE('',*,*,#91,.F.);
#123=ORIENTED_EDGE('',*,*,#92,.F.);
#124=EDGE_LOOP('',(#120,#121,#122,#123));
#125=FACE_OUTER_BOUND('',#124,.T.);
#126=ADVANCED_FACE('side',(#125),#41,.T.);
#130=CLOSED_SHELL('',(#103,#113,#126));
#131=MANIFOLD_SOLID_BREP('closed_ring_cyl',#130);
#132=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#131),#5);
ENDSEC;
END-ISO-10303-21;
"#
    );
    let expected_vol = std::f64::consts::PI * 25.0 * 10.0;
    assert_partup_zero_edit_roundtrip(&dir, "closed_ring", &step_text, 3, expected_vol, 2e-3);
    let _ = fs::remove_dir_all(&dir);
}

/// Clean-room regression for #302: a periodic rational NURBS lateral cylinder (`u_period = 1.0`)
/// with a tolerant top ring (`gap > stated` while `<= t`) must keep accurate surface-foot pcurves
/// on import, preserve midpoint-aligned pcurves through `face_form::kept` on write, and round-trip
/// cleanly twice with zero warnings and watertight meshes.
#[test]
fn regression_302_tolerant_periodic_nurbs_cylinder_roundtrips_cleanly() {
    let dir = temp_dir("reg302_periodic_nurbs");
    let r = 5.0_f64;
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let ring: [(f64, f64); 9] = [
        (r, 0.0),
        (r, r),
        (0.0, r),
        (-r, r),
        (-r, 0.0),
        (-r, -r),
        (0.0, -r),
        (r, -r),
        (r, 0.0),
    ];
    let mut pts = String::new();
    let mut rows = Vec::new();
    let mut id = 300;
    for &(x, y) in &ring {
        let mut row = Vec::new();
        for &z in &[0.0_f64, 10.0_f64] {
            pts.push_str(&format!(
                "#{id}=CARTESIAN_POINT('',({x:.6},{y:.6},{z:.6}));\n"
            ));
            row.push(format!("#{id}"));
            id += 1;
        }
        rows.push(format!("({})", row.join(",")));
    }
    let grid = rows.join(",");
    let w_row = [1.0, w, 1.0, w, 1.0, w, 1.0, w, 1.0]
        .iter()
        .map(|&wi| format!("({wi:.15},{wi:.15})"))
        .collect::<Vec<_>>()
        .join(",");
    // Top rim shifted slightly by +5e-4 mm in X so the periodic NURBS face is tolerant with
    // gap (~5e-4 mm) > stated (1e-5 mm) while staying well inside edge tolerance.
    let step_text = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('tolerant periodic NURBS cylinder regression'),'2;1');
FILE_NAME('periodic_nurbs.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-5),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('2D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(0.,0.,10.));
#12=CARTESIAN_POINT('',(5.,0.,0.));
#13=CARTESIAN_POINT('',(5.0005,0.,10.));
#14=CARTESIAN_POINT('',(0.0005,0.,10.));
#20=VERTEX_POINT('',#12);
#21=VERTEX_POINT('',#13);
#30=DIRECTION('',(1.,0.,0.));
#31=DIRECTION('',(0.,0.,1.));
#32=DIRECTION('',(0.,0.,-1.));
#40=AXIS2_PLACEMENT_3D('',#10,#31,#30);
#42=AXIS2_PLACEMENT_3D('',#10,#32,#30);
#43=PLANE('',#42);
#44=AXIS2_PLACEMENT_3D('',#11,#31,#30);
#45=PLANE('',#44);
#46=AXIS2_PLACEMENT_3D('',#14,#31,#30);
{pts}#41=(BOUNDED_SURFACE()B_SPLINE_SURFACE(2,1,({grid}),.CYLINDRICAL_SURF.,.T.,.F.,.F.)B_SPLINE_SURFACE_WITH_KNOTS((3,2,2,2,3),(2,2),(0.,0.25,0.5,0.75,1.),(0.,10.),.UNSPECIFIED.)GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({w_row}))REPRESENTATION_ITEM('')SURFACE());
#50=CIRCLE('',#40,5.);
#51=CIRCLE('',#46,5.);
#70=CARTESIAN_POINT('',(0.,10.));
#71=DIRECTION('',(1.,0.));
#72=VECTOR('',#71,0.15915494309189535);
#73=LINE('',#70,#72);
#74=DEFINITIONAL_REPRESENTATION('',(#73),#6);
#75=PCURVE('',#41,#74);
#76=SURFACE_CURVE('',#51,(#75),.PCURVE_S1.);
#90=EDGE_CURVE('',#20,#20,#50,.T.);
#91=EDGE_CURVE('',#21,#21,#76,.T.);
#100=ORIENTED_EDGE('',*,*,#90,.F.);
#101=EDGE_LOOP('',(#100));
#102=FACE_OUTER_BOUND('',#101,.T.);
#103=ADVANCED_FACE('bot',(#102),#43,.T.);
#110=ORIENTED_EDGE('',*,*,#91,.T.);
#111=EDGE_LOOP('',(#110));
#112=FACE_OUTER_BOUND('',#111,.T.);
#113=ADVANCED_FACE('top',(#112),#45,.T.);
#120=ORIENTED_EDGE('',*,*,#90,.T.);
#121=EDGE_LOOP('',(#120));
#122=FACE_BOUND('',#121,.T.);
#123=ORIENTED_EDGE('',*,*,#91,.F.);
#124=EDGE_LOOP('',(#123));
#125=FACE_OUTER_BOUND('',#124,.T.);
#126=ADVANCED_FACE('side',(#125,#122),#41,.T.);
#130=CLOSED_SHELL('',(#103,#113,#126));
#131=MANIFOLD_SOLID_BREP('periodic_nurbs_cyl',#130);
#132=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#131),#5);
ENDSEC;
END-ISO-10303-21;
"#
    );
    let expected_vol = std::f64::consts::PI * 25.0 * 10.0;
    assert_partup_zero_edit_roundtrip(&dir, "periodic_nurbs", &step_text, 3, expected_vol, 2e-3);
    let _ = fs::remove_dir_all(&dir);
}

/// Clean-room regression for #302: a tolerant solid whose single-loop face carries an inverted
/// `same_sense` flag repairs cleanly during tolerant import and round-trips with exact volume.
#[test]
fn regression_302_single_loop_inverted_same_sense_roundtrips_cleanly() {
    let dir = temp_dir("reg302_inv_sense");
    // 10×10×10 box where:
    // - top edge #98 is lifted by +2e-4 mm in Z (stated = 1e-4 mm -> enters tolerant path)
    // - top face #166 has same_sense = .F. (inverted relative to its single outward loop).
    let step_text = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('single-loop inverted same_sense regression'),'2;1');
FILE_NAME('inv_sense.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(10.,10.,0.));
#13=CARTESIAN_POINT('',(0.,10.,0.));
#14=CARTESIAN_POINT('',(0.,0.,10.));
#15=CARTESIAN_POINT('',(10.,0.,10.));
#16=CARTESIAN_POINT('',(10.,10.,10.));
#17=CARTESIAN_POINT('',(0.,10.,10.));
#18=CARTESIAN_POINT('',(0.,0.,10.0002));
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
#46=AXIS2_PLACEMENT_3D('',#12,#31,#33);
#47=PLANE('',#46);
#48=AXIS2_PLACEMENT_3D('',#13,#33,#34);
#49=PLANE('',#48);
#50=AXIS2_PLACEMENT_3D('',#14,#32,#30);
#51=PLANE('',#50);
#60=VECTOR('',#30,1.);
#61=VECTOR('',#31,1.);
#62=VECTOR('',#33,1.);
#63=VECTOR('',#34,1.);
#64=VECTOR('',#32,1.);
#70=LINE('',#10,#60);
#71=LINE('',#11,#61);
#72=LINE('',#12,#62);
#73=LINE('',#13,#63);
#74=LINE('',#10,#64);
#75=LINE('',#11,#64);
#76=LINE('',#12,#64);
#77=LINE('',#13,#64);
#78=LINE('',#18,#60);
#79=LINE('',#15,#61);
#80=LINE('',#16,#62);
#81=LINE('',#17,#63);
#90=EDGE_CURVE('',#20,#21,#70,.T.);
#91=EDGE_CURVE('',#21,#22,#71,.T.);
#92=EDGE_CURVE('',#22,#23,#72,.T.);
#93=EDGE_CURVE('',#23,#20,#73,.T.);
#94=EDGE_CURVE('',#20,#24,#74,.T.);
#95=EDGE_CURVE('',#21,#25,#75,.T.);
#96=EDGE_CURVE('',#22,#26,#76,.T.);
#97=EDGE_CURVE('',#23,#27,#77,.T.);
#98=EDGE_CURVE('',#24,#25,#78,.T.);
#99=EDGE_CURVE('',#25,#26,#79,.T.);
#100=EDGE_CURVE('',#26,#27,#80,.T.);
#101=EDGE_CURVE('',#27,#24,#81,.T.);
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
#166=ADVANCED_FACE('top',(#165),#51,.F.);
#170=CLOSED_SHELL('',(#116,#126,#136,#146,#156,#166));
#171=MANIFOLD_SOLID_BREP('inv_sense_box',#170);
#172=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#171),#5);
ENDSEC;
END-ISO-10303-21;
"#;
    assert_partup_zero_edit_roundtrip(&dir, "inv_sense", step_text, 6, 1000.0, 1e-4);
    let _ = fs::remove_dir_all(&dir);
}

/// Clean-room regression for #290 / springrep#1137: a stored 2-D `B_SPLINE_CURVE_WITH_KNOTS`
/// `PCURVE` whose knot domain `[a, b]` stops short of the 3-D edge's parameter range `[t0, t1]` by
/// more than `edge_tolerance` must NOT be emitted with an under-covering knot domain on STEP
/// export — instead it is refitted over the full edge range so every `B_SPLINE_SURFACE` edge keeps
/// a valid full-domain `PCURVE` while a sibling full-domain `PCurve::Spline` is preserved verbatim.
#[test]
fn regression_290_under_covering_pcurve_is_omitted_on_step_write() {
    let dir = temp_dir("reg290_under_pcurve");
    // 10×10×10 box with a NURBS top face ([0,1]×[0,1]):
    // - Bottom edge #90 bows by 0.006 mm in -Z (midpoint 0.003 mm > stated 2e-3 mm), forcing
    //   `topology::built` past `exact()` into `tolerant(&file)`.
    // - Top edge #98 spans t ∈ [0.0, 1.0] while its file 2-D PCURVE #84 covers only knot domain
    //   [0.0001, 1.0] with #82 = (0.00015, 0.) (extrapolated uv(0.0) ≈ (5e-5, 0) -> 5e-4 mm gap
    //   <= stated 2e-3 mm, so tolerant read stores it as PCurve::Spline).
    // - Sibling top edge #99 spans t ∈ [0.0, 1.0] with a full-domain 2-D PCURVE #89 carrying a
    //   distinctive interior knot (0., 0.37, 1.) as a positive control.
    let step_text = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('under-covering 2D pcurve domain regression'),'2;1');
FILE_NAME('under_pcurve.step','2026-01-01T00:00:00',(''),(''),'','external','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.E-3),#1,'tol','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('2D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(10.,10.,0.));
#13=CARTESIAN_POINT('',(0.,10.,0.));
#14=CARTESIAN_POINT('',(0.,0.,10.));
#15=CARTESIAN_POINT('',(10.,0.,10.));
#16=CARTESIAN_POINT('',(10.,10.,10.));
#17=CARTESIAN_POINT('',(0.,10.,10.));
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
#46=AXIS2_PLACEMENT_3D('',#12,#31,#33);
#47=PLANE('',#46);
#48=AXIS2_PLACEMENT_3D('',#13,#33,#34);
#49=PLANE('',#48);
#50=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#14,#17),(#15,#16)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
#60=VECTOR('',#30,1.);
#61=VECTOR('',#31,1.);
#62=VECTOR('',#33,1.);
#63=VECTOR('',#34,1.);
#64=VECTOR('',#32,1.);
#700=CARTESIAN_POINT('',(5.,0.,-0.006));
#70=B_SPLINE_CURVE_WITH_KNOTS('',2,(#10,#700,#11),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#71=LINE('',#11,#61);
#72=LINE('',#12,#62);
#73=LINE('',#13,#63);
#74=LINE('',#10,#64);
#75=LINE('',#11,#64);
#76=LINE('',#12,#64);
#77=LINE('',#13,#64);
#780=CARTESIAN_POINT('',(5.,0.,10.0005));
#78=B_SPLINE_CURVE_WITH_KNOTS('',2,(#14,#780,#15),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#79=B_SPLINE_CURVE_WITH_KNOTS('',1,(#15,#16),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#80=LINE('',#16,#62);
#81=LINE('',#17,#63);
#82=CARTESIAN_POINT('',(0.00015,0.));
#83=CARTESIAN_POINT('',(1.,0.));
#84=B_SPLINE_CURVE_WITH_KNOTS('',1,(#82,#83),.UNSPECIFIED.,.F.,.F.,(2,2),(0.0001,1.),.UNSPECIFIED.);
#85=DEFINITIONAL_REPRESENTATION('',(#84),#6);
#86=PCURVE('',#50,#85);
#87=SURFACE_CURVE('',#78,(#86),.PCURVE_S1.);
#880=CARTESIAN_POINT('',(1.,0.));
#881=CARTESIAN_POINT('',(1.,0.37));
#882=CARTESIAN_POINT('',(1.,1.));
#89=B_SPLINE_CURVE_WITH_KNOTS('',1,(#880,#881,#882),.UNSPECIFIED.,.F.,.F.,(2,1,2),(0.,0.37,1.),.UNSPECIFIED.);
#890=DEFINITIONAL_REPRESENTATION('',(#89),#6);
#891=PCURVE('',#50,#890);
#892=SURFACE_CURVE('',#79,(#891),.PCURVE_S1.);
#90=EDGE_CURVE('',#20,#21,#70,.T.);
#91=EDGE_CURVE('',#21,#22,#71,.T.);
#92=EDGE_CURVE('',#22,#23,#72,.T.);
#93=EDGE_CURVE('',#23,#20,#73,.T.);
#94=EDGE_CURVE('',#20,#24,#74,.T.);
#95=EDGE_CURVE('',#21,#25,#75,.T.);
#96=EDGE_CURVE('',#22,#26,#76,.T.);
#97=EDGE_CURVE('',#23,#27,#77,.T.);
#98=EDGE_CURVE('',#24,#25,#87,.T.);
#99=EDGE_CURVE('',#25,#26,#892,.T.);
#100=EDGE_CURVE('',#26,#27,#80,.T.);
#101=EDGE_CURVE('',#27,#24,#81,.T.);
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
#171=MANIFOLD_SOLID_BREP('under_pcurve_box',#170);
#172=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#171),#5);
ENDSEC;
END-ISO-10303-21;
"#;
    // Verify input actually takes the tolerant path and stores both the under-covering spline
    // pcurve ([0.0001, 1.0] on edge.range = [0.0, 1.0]) and the full-domain control spline pcurve.
    let imported = step::read_part(step_text.as_bytes(), "in").expect("read under_pcurve input");
    assert!(
        !imported.tolerant().1.is_empty(),
        "fixture must enter tolerant import path (got exact B-rep)"
    );
    let mut saw_under_covering = false;
    let mut saw_control_spline = false;
    for cid in imported.coedge_ids() {
        let co = imported.coedge(cid);
        if let springrep::topo::PCurve::Spline { uv } = &co.pcurve {
            let (a, b) = uv.domain();
            let (t0, t1) = imported.edge(co.edge).range;
            if t0 < a - 1e-6 && (a - 0.0001).abs() < 1e-9 && (b - 1.0).abs() < 1e-9 {
                saw_under_covering = true;
            }
            if (a - 0.0).abs() < 1e-9
                && (b - 1.0).abs() < 1e-9
                && (t0 - 0.0).abs() < 1e-9
                && (t1 - 1.0).abs() < 1e-9
                && uv.knots().iter().any(|&k| (k - 0.37).abs() < 1e-9)
            {
                saw_control_spline = true;
            }
        }
    }
    assert!(
        saw_under_covering,
        "fixture must store the under-covering [0.0001, 1.0] PCurve::Spline on read"
    );
    assert!(
        saw_control_spline,
        "fixture must store the sibling full-domain (0, 0.37, 1) PCurve::Spline on read"
    );

    assert_partup_zero_edit_roundtrip(&dir, "under_pcurve", step_text, 6, 1000.0, 1e-4);
    let out_step = fs::read_to_string(dir.join("under_pcurve_out.step")).expect("read out STEP");
    assert!(
        out_step.contains("0.37"),
        "positive control full-domain PCurve::Spline (knot 0.37) must be preserved on STEP export:\n{out_step}"
    );
    assert!(
        !out_step.contains("0.0001"),
        "under-covering 2D PCURVE knot domain (0.0001, 1.0) must not be emitted:\n{out_step}"
    );
    // With springrep#1137, the under-covering spline pcurve is refitted over the full edge range
    // rather than omitted, so every edge of the B_SPLINE_SURFACE top face carries a PCURVE.
    let bspline_faces = assert_all_bspline_faces_have_pcurves(&out_step);
    assert_eq!(bspline_faces, 1, "expected 1 B_SPLINE_SURFACE face");
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn issue309_merged_hemisphere_sphere_seam_loop_starts_at_pole() {
    let dir = temp_dir("issue309_sphere_seam");
    // Clean-room two-hemisphere sphere (R = 8) on one SPHERICAL_SURFACE whose meridian seams
    // are exact rational quadratic quarter-circles meeting at (8, 0, 0) on the equator.
    // Cutting a small bore on -X merges the two co-spherical hemispheres into one sphere face
    // with a two-segment pole-to-pole meridian seam and an inner hole bound.
    let step_text = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('two hemisphere sphere with split meridian seam'),'2;1');
FILE_NAME('hemi.step','2026-01-01T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#1,'','');
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4))GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('3D',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=DIRECTION('',(0.,0.,1.));
#12=DIRECTION('',(1.,0.,0.));
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);
#14=SPHERICAL_SURFACE('',#13,8.);
#15=CIRCLE('',#13,8.);
#20=CARTESIAN_POINT('',(8.,0.,0.));
#21=CARTESIAN_POINT('',(0.,0.,8.));
#22=CARTESIAN_POINT('',(0.,0.,-8.));
#23=CARTESIAN_POINT('',(8.,0.,8.));
#24=CARTESIAN_POINT('',(8.,0.,-8.));
#25=VERTEX_POINT('',#20);
#26=VERTEX_POINT('',#21);
#27=VERTEX_POINT('',#22);
#28=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#20,#23,#21),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.PIECEWISE_BEZIER_KNOTS.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.))REPRESENTATION_ITEM(''));
#29=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#22,#24,#20),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.PIECEWISE_BEZIER_KNOTS.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.))REPRESENTATION_ITEM(''));
#30=EDGE_CURVE('',#25,#25,#15,.T.);
#31=EDGE_CURVE('',#25,#26,#28,.T.);
#32=EDGE_CURVE('',#27,#25,#29,.T.);
#40=ORIENTED_EDGE('',*,*,#30,.T.);
#41=ORIENTED_EDGE('',*,*,#31,.T.);
#42=ORIENTED_EDGE('',*,*,#31,.F.);
#43=EDGE_LOOP('',(#40,#41,#42));
#44=FACE_OUTER_BOUND('',#43,.T.);
#45=ADVANCED_FACE('north',(#44),#14,.T.);
#50=ORIENTED_EDGE('',*,*,#30,.F.);
#51=ORIENTED_EDGE('',*,*,#32,.F.);
#52=ORIENTED_EDGE('',*,*,#32,.T.);
#53=EDGE_LOOP('',(#50,#51,#52));
#54=FACE_OUTER_BOUND('',#53,.T.);
#55=ADVANCED_FACE('south',(#54),#14,.T.);
#60=CLOSED_SHELL('',(#45,#55));
#61=MANIFOLD_SOLID_BREP('two_hemi_sphere',#60);
#62=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#61),#5);
ENDSEC;
END-ISO-10303-21;
"#;
    fs::write(dir.join("hemi.step"), step_text).unwrap();

    // Cut a small circular pocket on the -X equator (far from the +X seam at u = 0).
    let part_src = r#"partdown 2
part "EditedSphere" {
  stock = import("hemi.step")
  sketch bore on place(origin: [-10, 0, 0], z: [-1, 0, 0], x: [0, 1, 0]) {
    c = circle(r: 2)
  }
  p = cut(bore, depth: 5)
}
"#;
    let compiled = compile_src_at(part_src, &dir).expect("compile edited two-hemisphere sphere");
    let out_step = compiled.export_step().expect("export STEP");

    // Verify STEP re-imports cleanly and meshes watertight.
    let reimported = step::read_part(out_step.as_bytes(), "out").expect("re-import exported STEP");
    assert!(
        springrep::check::check(&reimported).is_empty(),
        "re-imported STEP failed check"
    );
    let m = mesh::tessellate(&reimported, &MeshOptions::new(0.2, 0.2)).expect("tessellate");
    for s in reimported.solid_ids() {
        assert!(mesh::report(&reimported, &m, s).watertight());
    }

    // Parse exported STEP entities to check that any spherical seam-only EDGE_LOOP with multiple
    // seam segments starts at a pole (never consecutive uses of the same EDGE_CURVE at index 0..1).
    let mut ents: BTreeMap<usize, String> = BTreeMap::new();
    for line in out_step.lines() {
        if let Some(rest) = line.strip_prefix('#')
            && let Some((id_s, body)) = rest.split_once('=')
            && let Ok(id) = id_s.parse::<usize>()
        {
            ents.insert(id, body.trim_end_matches(';').to_string());
        }
    }
    let parse_refs = |s: &str| -> Vec<usize> {
        let mut out = Vec::new();
        let bytes = s.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i] == b'#' {
                let start = i + 1;
                i = start;
                while i < bytes.len() && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                if i > start {
                    out.push(s[start..i].parse().unwrap());
                }
            } else {
                i += 1;
            }
        }
        out
    };

    let mut checked_sphere_seam_loop = false;
    for body in ents.values() {
        if !body.starts_with("ADVANCED_FACE(") {
            continue;
        }
        let refs = parse_refs(body);
        let Some(&surf_id) = refs.last() else {
            continue;
        };
        if !ents
            .get(&surf_id)
            .is_some_and(|s| s.starts_with("SPHERICAL_SURFACE("))
        {
            continue;
        }
        for &bound_id in &refs[..refs.len() - 1] {
            let bound = ents.get(&bound_id).unwrap();
            let loop_id = parse_refs(bound)[0];
            let el = ents.get(&loop_id).unwrap();
            let oes = parse_refs(el);
            let mut ecs = Vec::new();
            let mut all_seam = !oes.is_empty();
            for oe_id in oes {
                let oe = ents.get(&oe_id).unwrap();
                let ec_id = parse_refs(oe)[0];
                let ec = ents.get(&ec_id).unwrap();
                let geom_id = *parse_refs(ec).last().unwrap();
                if !ents
                    .get(&geom_id)
                    .is_some_and(|g| g.starts_with("SEAM_CURVE("))
                {
                    all_seam = false;
                }
                ecs.push(ec_id);
            }
            if all_seam && ecs.len() >= 4 {
                checked_sphere_seam_loop = true;
                assert_ne!(
                    ecs[0], ecs[1],
                    "sphere seam EDGE_LOOP wrapped mid-seam instead of starting at a pole: {ecs:?}"
                );
                assert_eq!(
                    ecs[0],
                    ecs[ecs.len() - 1],
                    "expected pole-to-pole then return seam sequence: {ecs:?}"
                );
            }
        }
    }
    assert!(
        checked_sphere_seam_loop,
        "expected merged two-hemisphere sphere to emit a multi-segment seam EDGE_LOOP:\n{}",
        out_step
            .lines()
            .filter(|l| l.contains("ADVANCED_FACE")
                || l.contains("EDGE_LOOP")
                || l.contains("SEAM_CURVE"))
            .collect::<Vec<_>>()
            .join("\n")
    );

    let _ = fs::remove_dir_all(&dir);
}

/// Parse ISO 10303-21 STEP entities and assert that every non-degenerate boundary edge on every
/// `B_SPLINE_SURFACE` face carries a `SURFACE_CURVE` or `SEAM_CURVE` with a `PCURVE` referencing
/// that face's exact surface entity ID. Returns the number of checked `B_SPLINE_SURFACE` faces.
fn assert_all_bspline_faces_have_pcurves(step_text: &str) -> usize {
    let mut ents: BTreeMap<usize, String> = BTreeMap::new();
    for stmt in step_text.split(';') {
        let s = stmt.trim();
        if let Some(rest) = s.strip_prefix('#')
            && let Some((id_s, body)) = rest.split_once('=')
            && let Ok(id) = id_s.trim().parse::<usize>()
        {
            ents.insert(id, body.trim().to_string());
        }
    }
    let parse_refs = |s: &str| -> Vec<usize> {
        let mut out = Vec::new();
        let bytes = s.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i] == b'#' {
                let start = i + 1;
                i = start;
                while i < bytes.len() && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                if i > start {
                    out.push(s[start..i].parse().unwrap());
                }
            } else {
                i += 1;
            }
        }
        out
    };

    let mut bspline_faces = 0usize;
    let mut missing: Vec<String> = Vec::new();
    for (&face_id, body) in &ents {
        if !body.starts_with("ADVANCED_FACE(") {
            continue;
        }
        let refs = parse_refs(body);
        let Some(&surf_id) = refs.last() else {
            continue;
        };
        let Some(surf_body) = ents.get(&surf_id) else {
            continue;
        };
        if !surf_body.contains("B_SPLINE_SURFACE") {
            continue;
        }
        bspline_faces += 1;
        for &bound_id in &refs[..refs.len() - 1] {
            let bound = ents.get(&bound_id).expect("bound entity");
            let loop_id = parse_refs(bound)[0];
            let loop_body = ents.get(&loop_id).expect("loop entity");
            if !loop_body.starts_with("EDGE_LOOP(") {
                continue;
            }
            for oe_id in parse_refs(loop_body) {
                let oe = ents.get(&oe_id).expect("ORIENTED_EDGE");
                let ec_id = parse_refs(oe)[0];
                let ec = ents.get(&ec_id).expect("EDGE_CURVE");
                let ec_refs = parse_refs(ec);
                let geom_id = *ec_refs.last().expect("EDGE_CURVE geometry");
                let geom = ents.get(&geom_id).expect("edge geometry entity");
                let has_face_pcurve = if geom.starts_with("SURFACE_CURVE(")
                    || geom.starts_with("SEAM_CURVE(")
                    || geom.starts_with("INTERSECTION_CURVE(")
                {
                    let grefs = parse_refs(geom);
                    grefs.iter().skip(1).any(|&pc_id| {
                        ents.get(&pc_id).is_some_and(|pc| {
                            pc.starts_with("PCURVE(") && parse_refs(pc).first() == Some(&surf_id)
                        })
                    })
                } else {
                    false
                };
                if !has_face_pcurve {
                    missing.push(format!(
                        "face #{face_id} (surf #{surf_id}) edge #{ec_id} geom #{geom_id}: {geom}"
                    ));
                }
            }
        }
    }
    assert!(
        missing.is_empty(),
        "found {} edge(s) on B_SPLINE_SURFACE face(s) without a matching PCURVE:\n{}",
        missing.len(),
        missing.join("\n")
    );
    bspline_faces
}

/// Clean-room regression for #310: importing a B-spline-surfaced boss with an internal bore and
/// floor fillet, plugging the bore, extruding a 1 deg drafted rounded-rectangle extension with an
/// R0.5 end fillet, re-cutting a d=5 depth=15 bore, and applying an R0.2 bore floor fillet must:
/// - emit a matching PCURVE for every edge on every B_SPLINE_SURFACE face,
/// - pass `verify_step_roundtrip`,
/// - re-import cleanly via both `partup::load_step` (springrep) and `haecceity::step::read_step`
///   with 0 open mesh edges, 0 skipped/empty-mesh faces, matching face count, and < 0.01% volume
///   difference vs `Compiled`.
#[test]
fn issue310_bspline_boss_plug_drafted_ext_and_bore_fillet_roundtrips_watertight() {
    let dir = temp_dir("issue310_bspline_boss");

    // 1. Build an original B-spline-surfaced tapered boss (3-section smooth loft -> all side walls
    //    are B_SPLINE_SURFACE_WITH_KNOTS) with an internal blind bore (d=5, depth=12) and R0.4
    //    internal floor fillet, exported as an external AP214 STEP file.
    let stock_src = r#"partdown 2
part "BsplineBossStock" {
  sketch s0 on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
    p = rect(18, 20, corner: 4)
  }
  sketch s1 on place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0]) {
    p = rect(14, 15.8, corner: 3.2)
  }
  sketch s2 on place(origin: [0, 0, 20], z: [0, 0, 1], x: [1, 0, 0]) {
    p = rect(10.5, 12.2, corner: 2.6)
  }
  body = loft([s0, s1, s2])

  sketch b0 on place(origin: [0, 0, 20], z: [0, 0, 1], x: [1, 0, 0]) {
    c = circle(d: 5)
  }
  old_bore = cut(b0, depth: 12)
  old_floor_r = fillet(edges(old_bore.floor), 0.4)
}
"#;
    let stock_compiled = compile_src(stock_src).expect("compile B-spline boss stock");
    let exact_stock_step = stock_compiled
        .export_step()
        .expect("export stock STEP")
        .replace("'springrep'", "'external-cad'");
    assert!(
        exact_stock_step.contains("B_SPLINE_SURFACE"),
        "stock fixture must contain B_SPLINE_SURFACE faces"
    );

    // Also test a tolerant imported variant (realistic external-CAD 1e-4 mm uncertainty + tiny
    // vertex perturbation on a bottom corner) so both exact and tolerant B-spline import paths are
    // verified end-to-end.
    let tolerant_stock_step = {
        let mut out = exact_stock_step.replace("1.E-7,", "1.E-4,");
        let mut perturbed = false;
        let lines: Vec<String> = out
            .lines()
            .map(|line| {
                if !perturbed && line.contains("CARTESIAN_POINT('',(") && line.ends_with(",0.0));")
                {
                    perturbed = true;
                    line.replacen(",0.0));", ",0.00003));", 1)
                } else {
                    line.to_string()
                }
            })
            .collect();
        assert!(perturbed, "expected a z=0 CARTESIAN_POINT to perturb");
        out = lines.join("\n") + "\n";
        out
    };

    // Also test a flush-profile B-spline boss whose top cross-section at z = 20 matches `ext_s`
    // (`rect(9.0, 10.54, corner: 2.0)`) so the 1 deg drafted extension joins tangentially/flush
    // onto the curved B_SPLINE_SURFACE loft walls (exercising grazing/thin-lens Boolean joins and
    // NURBS pcurve completeness on the edited walls).
    let flush_stock_src = r#"partdown 2
part "FlushBsplineBossStock" {
  sketch s0 on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
    p = rect(10.0, 11.54, corner: 2.5)
  }
  sketch s1 on place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0]) {
    p = rect(9.45, 10.99, corner: 2.22)
  }
  sketch s2 on place(origin: [0, 0, 20], z: [0, 0, 1], x: [1, 0, 0]) {
    p = rect(9.0, 10.54, corner: 2.0)
  }
  body = loft([s0, s1, s2])

  sketch b0 on place(origin: [0, 0, 20], z: [0, 0, 1], x: [1, 0, 0]) {
    c = circle(d: 5)
  }
  old_bore = cut(b0, depth: 12)
  old_floor_r = fillet(edges(old_bore.floor), 0.4)
}
"#;
    let flush_stock_compiled = compile_src(flush_stock_src).expect("compile flush B-spline stock");
    let flush_stock_step = flush_stock_compiled
        .export_step()
        .expect("export flush stock STEP")
        .replace("'springrep'", "'external-cad'");

    for (tag, stock_step) in [
        ("exact", exact_stock_step),
        ("tolerant", tolerant_stock_step),
        ("flush_grazing", flush_stock_step),
    ] {
        let stock_file = format!("boss_stock_{tag}.step");
        fs::write(dir.join(&stock_file), &stock_step).unwrap();

        let edit_src = format!(
            r#"partdown 2
part "EditedBsplineBoss_{tag}" {{
  stock = import("{stock_file}")

  // 1. Plug existing bore + internal floor fillet (d = bore_d + 1 = 6, height 16).
  sketch plug_s on place(origin: [0, 0, 4], z: [0, 0, 1], x: [1, 0, 0]) {{
    c = circle(d: 6)
  }}
  plug = extrude(plug_s, 16)

  // 2. 1 deg drafted rounded-rect boss extension (start_r = 2.0) + R0.5 end fillet.
  sketch ext_s on place(origin: [0, 0, 20], z: [0, 0, 1], x: [1, 0, 0]) {{
    p = rect(9.0, 10.54, corner: 2.0)
  }}
  ext = extrude(ext_s, 11, draft: 1 deg)
  top_fillet = fillet(edges(ext.end), 0.5)

  // 3. Re-cut coaxial bore (d = 5, depth = 15) + R0.2 bore floor fillet.
  sketch bore_s on ext.end {{
    c = circle(d: 5)
  }}
  bore = cut(bore_s, depth: 15)
  bore_fillet = fillet(edges(bore.floor), 0.2)
}}
"#
        );

        let compiled = compile_src_at(&edit_src, &dir)
            .unwrap_or_else(|e| panic!("[{tag}] compile edited B-spline boss failed: {e}"));
        let audit_compiled = compiled.audit(&partup::AuditOptions::default());
        assert!(
            audit_compiled.solid_valid && !audit_compiled.has_errors(),
            "[{tag}] compiled audit failed: {:?}",
            audit_compiled.warnings
        );
        let compiled_vol = compiled.model().measurements().volume;
        let compiled_faces = audit_compiled.faces;
        assert!(compiled_vol > 0.0, "[{tag}] expected positive volume");

        let out_step = compiled
            .export_step()
            .unwrap_or_else(|e| panic!("[{tag}] export STEP failed: {e}"));

        // 1. Every edge on every B_SPLINE_SURFACE face must carry a matching PCURVE.
        let bspline_faces = assert_all_bspline_faces_have_pcurves(&out_step);
        assert!(
            bspline_faces >= 4,
            "[{tag}] expected >= 4 B_SPLINE_SURFACE faces in exported STEP, got {bspline_faces}"
        );

        // 2. Both raw `verify_step_roundtrip` and built-solid `compiled.verify_step_roundtrip`
        //    must pass cleanly with zero errors, matching face count, and < 0.01% volume drift.
        let (clean_built, built_rt_report, _) = compiled
            .verify_step_roundtrip(out_step.as_bytes())
            .unwrap_or_else(|e| panic!("[{tag}] compiled.verify_step_roundtrip errored: {e}"));
        assert!(
            clean_built && !built_rt_report.has_errors(),
            "[{tag}] compiled.verify_step_roundtrip failed: {:?}",
            built_rt_report.warnings
        );
        let (clean, rt_report, rt_metrics) =
            partup::verify_step_roundtrip(out_step.as_bytes(), tag)
                .unwrap_or_else(|e| panic!("[{tag}] verify_step_roundtrip errored: {e}"));
        assert!(
            clean && !rt_report.has_errors(),
            "[{tag}] verify_step_roundtrip failed: {:?}",
            rt_report.warnings
        );
        let rt_metrics = rt_metrics.expect("round-trip metrics");
        assert_eq!(
            rt_metrics.faces, compiled_faces,
            "[{tag}] springrep round-trip face count mismatch"
        );
        let rel_vol_sr = (rt_metrics.volume_mm3 - compiled_vol).abs() / compiled_vol;
        assert!(
            rel_vol_sr < 1e-4,
            "[{tag}] springrep round-trip volume drift {:.6}% ({} vs {})",
            rel_vol_sr * 100.0,
            rt_metrics.volume_mm3,
            compiled_vol
        );

        // 3. Re-import via `partup::load_step` (springrep) and verify audit + volume + faces.
        let loaded = partup::load_step(out_step.as_bytes(), tag)
            .unwrap_or_else(|e| panic!("[{tag}] partup::load_step failed: {e}"));
        let loaded_audit = loaded.audit(&partup::AuditOptions::default());
        assert!(
            loaded_audit.solid_valid && !loaded_audit.has_errors(),
            "[{tag}] loaded_step audit failed: {:?}",
            loaded_audit.warnings
        );
        assert_eq!(loaded_audit.faces, compiled_faces);
        let open_sr = loaded_audit
            .warnings
            .iter()
            .filter(|w| w.code == "open_mesh_edges" || w.code == "untriangulated_faces")
            .count();
        assert_eq!(open_sr, 0, "[{tag}] springrep open/untriangulated faces");

        // 4. Re-import via independent STEP reader `haecceity::step::read_step` and verify
        //    0 open mesh edges, 0 skipped/empty face meshes, matching face count, and < 0.01%
        //    volume difference vs Compiled.
        #[cfg(feature = "ap242")]
        {
            let hpart = haecceity::step::read_step(out_step.as_bytes())
                .unwrap_or_else(|e| panic!("[{tag}] haecceity::step::read_step failed: {e:?}"));
            assert_eq!(
                hpart.faces.len(),
                compiled_faces,
                "[{tag}] haecceity face count mismatch ({} vs {compiled_faces})",
                hpart.faces.len()
            );
            let hmeshes = hpart.mesh(0.2, 0.35);
            assert_eq!(hmeshes.len(), compiled_faces);
            for (fi, fm) in hmeshes.iter().enumerate() {
                let fm = fm.as_ref().unwrap_or_else(|e| {
                    panic!("[{tag}] haecceity face #{fi} triangulation failed: {e:?}")
                });
                assert!(
                    !fm.triangles.is_empty(),
                    "[{tag}] haecceity face #{fi} produced 0 triangles"
                );
            }
            let hopen: usize = haecceity::mesh::open_edges(&hmeshes).into_iter().sum();
            assert_eq!(
                hopen, 0,
                "[{tag}] haecceity mesh has {hopen} open boundary edges"
            );
            let (hvol, _) = hpart.solid_mass(0).expect("haecceity solid_mass");
            let hvol = hvol.abs();
            let rel_vol_h = (hvol - compiled_vol).abs() / compiled_vol;
            assert!(
                rel_vol_h < 1e-4,
                "[{tag}] haecceity volume drift {:.6}% ({hvol} vs {compiled_vol})",
                rel_vol_h * 100.0
            );
        }
    }

    let _ = fs::remove_dir_all(&dir);
}
