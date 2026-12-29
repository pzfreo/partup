mod common;

use serde_json::Value;
use springrep::geom::Surface;
use springrep::math::Vec2;
use springrep::topo::Brep;
use springrep::{check, measure, step, tol};
use std::f64::consts::PI;
use std::path::Path;
use std::process::Command;

const LOFT_CUT_BORE_PART: &str = r#"partdown 2
part "LoftCutBore" {
  sketch s0 on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
    o0 = path([12, -12], line([12, 12]), line([-12, 12]), line([-12, -12]))
    b0 = circle(r: 3, center: [0, 0])
    r0 = o0 - b0
  }
  sketch s1 on place(origin: [0, 0, 4], z: [0, 0, 1], x: [1, 0, 0]) {
    o1 = path([12, 12], line([-12, 12]), line([-12, -12]), line([12, -12]))
    b1 = circle(r: 3, center: [0, 0])
    r1 = o1 - b1
  }
  sketch s2 on place(origin: [0, 0, 8], z: [0, 0, 1], x: [1, 0, 0]) {
    o2 = path([-12, 12], line([-12, -12]), line([12, -12]), line([12, 12]))
    b2 = circle(r: 3, center: [0, 0])
    r2 = o2 - b2
  }
  solid0 = loft([s0, s1, s2])
  solid1 = cut(import: "cutter.part")
}
"#;

fn cutter_below_z(z_top: f64) -> String {
    let height = z_top - (-1.0);
    format!(
        r#"partdown 2
part "Cutter" {{
  sketch base on place(origin: [-20, -20, -1], z: [0, 0, 1], x: [1, 0, 0]) {{
    rim = path([0, 0], line([40, 0]), line([40, 40]), line([0, 40]))
  }}
  solid0 = extrude(base, {height})
}}
"#
    )
}

fn bounded_extent(s: &Surface) -> Option<(Vec2, Vec2)> {
    match s {
        Surface::Nurbs(n) => {
            let ((u0, u1), (v0, v1)) = n.domain();
            let u = if s.u_period().is_some() {
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                (u0, u1)
            };
            let v = if s.v_period().is_some() {
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                (v0, v1)
            };
            Some((Vec2::new(u.0, v.0), Vec2::new(u.1, v.1)))
        }
        Surface::Ruled(_) => {
            let u = if s.u_period().is_some() {
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                (0.0, 1.0)
            };
            Some((Vec2::new(u.0, 0.0), Vec2::new(u.1, 1.0)))
        }
        Surface::Extrusion(e) if e.curve.period().is_none() => {
            let (lo, hi) = e.curve.domain();
            (lo.is_finite() && hi.is_finite()).then_some((
                Vec2::new(lo, f64::NEG_INFINITY),
                Vec2::new(hi, f64::INFINITY),
            ))
        }
        Surface::Revolution(r) if r.curve.period().is_none() => {
            let (lo, hi) = r.curve.domain();
            (lo.is_finite() && hi.is_finite()).then_some((
                Vec2::new(f64::NEG_INFINITY, lo),
                Vec2::new(f64::INFINITY, hi),
            ))
        }
        _ => None,
    }
}

/// Verify that every vertex and every sampled point of every edge of every face in `brep`
/// lies on that face's bounded surface domain within the edge/vertex tolerance, and that at
/// least one bounded NURBS/Ruled surface was actually exercised (preventing vacuous passes).
fn assert_all_edges_and_vertices_on_bounded_surfaces(brep: &Brep, label: &str) {
    let issues = check::check(brep);
    assert!(issues.is_empty(), "{label}: check issues: {issues:?}");
    const SAMPLES: usize = 16;
    let mut bounded_faces = 0usize;
    for fid in brep.face_ids() {
        let face = brep.face(fid);
        let ext = bounded_extent(&face.surface);
        if ext.is_some() {
            bounded_faces += 1;
        }
        let clamp_uv = |uv: Vec2| match ext {
            Some((lo, hi)) => Vec2::new(uv.x.clamp(lo.x, hi.x), uv.y.clamp(lo.y, hi.y)),
            None => uv,
        };
        for &lp in &face.loops {
            for &cid in &brep.lp(lp).coedges {
                let co = brep.coedge(cid);
                let edge = brep.edge(co.edge);
                let (t0, t1) = edge.range;
                let (from, to) = if co.reversed { (t1, t0) } else { (t0, t1) };
                let ts: Vec<f64> = (0..=SAMPLES)
                    .map(|i| from + (to - from) * i as f64 / SAMPLES as f64)
                    .collect();
                let uvs = brep.coedge_uvs(cid, &ts);
                let edge_tol = edge.curve.as_ref().map_or_else(
                    || brep.vertex_tolerance(edge.start),
                    |_| brep.edge_tolerance(co.edge),
                );
                for (t, uv) in ts.iter().zip(&uvs) {
                    let want = edge
                        .curve
                        .as_ref()
                        .map_or_else(|| brep.vertex(edge.start).point, |c| c.eval(*t));
                    let c_uv = clamp_uv(*uv);
                    let d = face.surface.eval(c_uv.x, c_uv.y).dist(want);
                    assert!(
                        tol::within(d, edge_tol, want),
                        "{label}: face {} coedge {} misses bounded surface by {d:e} mm (uv={uv:?}, ext={ext:?})",
                        fid.index(),
                        cid.index()
                    );
                }
                for (vid, uv) in [
                    (brep.coedge_start(cid), uvs[0]),
                    (brep.coedge_end(cid), uvs[uvs.len() - 1]),
                ] {
                    let vp = brep.vertex(vid).point;
                    let vtol = brep.vertex_tolerance(vid);
                    let c_uv = clamp_uv(uv);
                    let d = face.surface.eval(c_uv.x, c_uv.y).dist(vp);
                    assert!(
                        tol::within(d, vtol.max(edge_tol), vp),
                        "{label}: face {} vertex {} misses bounded surface by {d:e} mm (uv={uv:?}, ext={ext:?})",
                        fid.index(),
                        vid.index()
                    );
                }
            }
        }
    }
    assert!(
        bounded_faces > 0,
        "{label}: expected at least one bounded NURBS/Ruled face so domain check is non-vacuous"
    );
}

fn run_partup_json(dir: &Path, args: &[&str]) -> Value {
    let out = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(dir)
        .args(args)
        .arg("--json")
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "partup {args:?} failed (code {:?})\nstdout={}\nstderr={}",
        out.status.code(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    serde_json::from_slice(&out.stdout).unwrap()
}

fn build_and_verify_step(dir: &Path, part_file: &str, label: &str) -> Brep {
    let out_step = dir.join("out.step");
    let build = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(dir)
        .args([
            "build",
            part_file,
            "-o",
            out_step.to_str().unwrap(),
            "--force",
        ])
        .output()
        .unwrap();
    assert!(
        build.status.success(),
        "{label}: build failed: {}",
        String::from_utf8_lossy(&build.stderr)
    );

    let audit = run_partup_json(dir, &["audit", out_step.to_str().unwrap(), "--strict"]);
    assert_eq!(audit["ok"], Value::Bool(true), "{label}: audit={audit}");
    assert_eq!(audit["passed"], Value::Bool(true), "{label}: audit={audit}");
    assert_eq!(
        audit["solid_valid"],
        Value::Bool(true),
        "{label}: audit={audit}"
    );
    assert!(
        audit.get("load_warnings").is_none(),
        "{label}: unexpected load_warnings in audit={audit}"
    );
    assert!(
        audit["warnings"].as_array().is_some_and(|w| w.is_empty()),
        "{label}: unexpected audit warnings={audit}"
    );

    let bytes = std::fs::read(&out_step).unwrap();
    let brep = step::read_part(&bytes, label)
        .unwrap_or_else(|e| panic!("{label}: STEP read_part failed: {e}"));
    assert_all_edges_and_vertices_on_bounded_surfaces(&brep, label);
    brep
}

#[test]
fn loft_cut_bore_keeps_covering_surface_at_3_5_3_7_and_4_2() {
    let cross_area = 24.0 * 24.0 - 9.0 * PI;
    let perimeter = 96.0 + 6.0 * PI;

    for z_cut in [3.5_f64, 3.7, 4.2] {
        let label = format!("loft_cut_bore_z_{z_cut}");
        let dir = common::TempDir::new(&label);
        dir.write("loft_cut_bore.part", LOFT_CUT_BORE_PART);
        dir.write("cutter.part", cutter_below_z(z_cut));

        let brep = build_and_verify_step(dir.path(), "loft_cut_bore.part", &label);

        let h = 8.0 - z_cut;
        let expected_vol = cross_area * h;
        let expected_area = 2.0 * cross_area + perimeter * h;
        let (area, vol) = measure::area_and_volume(&brep);
        assert!(
            (vol - expected_vol).abs() <= 1e-4,
            "{label}: volume {vol} vs expected {expected_vol}"
        );
        assert!(
            (area - expected_area).abs() <= 1e-4,
            "{label}: area {area} vs expected {expected_area}"
        );
    }
}

#[test]
fn bounded_nurbs_merge_holds_for_outer_walls_top_cuts_and_unions() {
    let cross_area = 24.0 * 24.0 - 9.0 * PI;
    let perimeter = 96.0 + 6.0 * PI;

    // 1. Union of a short loft [3.7, 4.0] and a tall loft [4.0, 8.0] with circular bore.
    {
        let dir = common::TempDir::new("bore_union");
        dir.write(
            "bore_union.part",
            r#"partdown 2
part "BoreUnion" {
  sketch a0 on xy(3.7) {
    o = path([12, -12], line([12, 12]), line([-12, 12]), line([-12, -12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  sketch a1 on xy(4.0) {
    o = path([12, 12], line([-12, 12]), line([-12, -12]), line([12, -12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  s_short = loft([a0, a1])
  sketch b0 on xy(4.0) {
    o = path([12, 12], line([-12, 12]), line([-12, -12]), line([12, -12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  sketch b1 on xy(8.0) {
    o = path([-12, 12], line([-12, -12]), line([12, -12]), line([12, 12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  s_tall = loft([b0, b1])
}
"#,
        );
        let brep = build_and_verify_step(dir.path(), "bore_union.part", "bore_union");
        let (area, vol) = measure::area_and_volume(&brep);
        assert!((vol - cross_area * 4.3).abs() <= 1e-4);
        assert!((area - (2.0 * cross_area + perimeter * 4.3)).abs() <= 1e-4);
    }

    // 2. Reversed loft [8, 4, 0] cut from the top above z = 4.3.
    {
        let dir = common::TempDir::new("reversed_top_cut");
        dir.write(
            "cutter.part",
            r#"partdown 2
part "Cutter" {
  sketch base on place(origin: [-20, -20, 4.3], z: [0, 0, 1], x: [1, 0, 0]) {
    rim = path([0, 0], line([40, 0]), line([40, 40]), line([0, 40]))
  }
  solid0 = extrude(base, 5.0)
}
"#,
        );
        dir.write(
            "rev_top_cut.part",
            r#"partdown 2
part "RevTopCut" {
  sketch s0 on place(origin: [0, 0, 8], z: [0, 0, 1], x: [1, 0, 0]) {
    o0 = path([12, -12], line([12, 12]), line([-12, 12]), line([-12, -12]))
    b0 = circle(r: 3, center: [0, 0])
    r0 = o0 - b0
  }
  sketch s1 on place(origin: [0, 0, 4], z: [0, 0, 1], x: [1, 0, 0]) {
    o1 = path([12, 12], line([-12, 12]), line([-12, -12]), line([12, -12]))
    b1 = circle(r: 3, center: [0, 0])
    r1 = o1 - b1
  }
  sketch s2 on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
    o2 = path([-12, 12], line([-12, -12]), line([12, -12]), line([12, 12]))
    b2 = circle(r: 3, center: [0, 0])
    r2 = o2 - b2
  }
  solid0 = loft([s0, s1, s2])
  solid1 = cut(import: "cutter.part")
}
"#,
        );
        let brep = build_and_verify_step(dir.path(), "rev_top_cut.part", "reversed_top_cut");
        let (area, vol) = measure::area_and_volume(&brep);
        assert!((vol - cross_area * 4.3).abs() <= 1e-4);
        assert!((area - (2.0 * cross_area + perimeter * 4.3)).abs() <= 1e-4);
    }

    // 3. Outer curved (rounded-rectangle) walls under cut at z = 3.7.
    let rounded_area = 24.0 * 24.0 - (4.0 - PI) * 9.0;
    let rounded_perim = 4.0 * 18.0 + 6.0 * PI;
    {
        let dir = common::TempDir::new("outer_wall_cut");
        dir.write("cutter.part", cutter_below_z(3.7));
        dir.write(
            "outer_wall_cut.part",
            r#"partdown 2
part "OuterWallCut" {
  sketch s0 on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
    o0 = rect(24, 24, corner: 3)
  }
  sketch s1 on place(origin: [0, 0, 4], z: [0, 0, 1], x: [0, 1, 0]) {
    o1 = rect(24, 24, corner: 3)
  }
  sketch s2 on place(origin: [0, 0, 8], z: [0, 0, 1], x: [-1, 0, 0]) {
    o2 = rect(24, 24, corner: 3)
  }
  solid0 = loft([s0, s1, s2])
  solid1 = cut(import: "cutter.part")
}
"#,
        );
        let brep = build_and_verify_step(dir.path(), "outer_wall_cut.part", "outer_wall_cut");
        let (area, vol) = measure::area_and_volume(&brep);
        assert!((vol - rounded_area * 4.3).abs() <= 1e-4);
        assert!((area - (2.0 * rounded_area + rounded_perim * 4.3)).abs() <= 1e-4);
    }

    // 4. Outer curved (rounded-rectangle) walls under union [3.7, 4.0] + [4.0, 8.0].
    {
        let dir = common::TempDir::new("outer_wall_union");
        dir.write(
            "outer_wall_union.part",
            r#"partdown 2
part "OuterWallUnion" {
  sketch a0 on xy(3.7) { o = rect(24, 24, corner: 3) }
  sketch a1 on place(origin: [0, 0, 4.0], z: [0, 0, 1], x: [0, 1, 0]) { o = rect(24, 24, corner: 3) }
  s_short = loft([a0, a1])
  sketch b0 on xy(4.0) { o = rect(24, 24, corner: 3) }
  sketch b1 on place(origin: [0, 0, 8.0], z: [0, 0, 1], x: [0, 1, 0]) { o = rect(24, 24, corner: 3) }
  s_tall = loft([b0, b1])
}
"#,
        );
        let brep = build_and_verify_step(dir.path(), "outer_wall_union.part", "outer_wall_union");
        let (area, vol) = measure::area_and_volume(&brep);
        assert!((vol - rounded_area * 4.3).abs() <= 1e-4);
        assert!((area - (2.0 * rounded_area + rounded_perim * 4.3)).abs() <= 1e-4);
    }

    // 5. Outer spline wall under cut at z = 3.7.
    {
        let dir = common::TempDir::new("spline_outer_cut");
        dir.write("cutter.part", cutter_below_z(3.7));
        let spline_base = r#"partdown 2
part "SplineOuterCut" {
  sketch s0 on xy(0) {
    o0 = path([-10, -10], line([10, -10]), spline([[12, 0], [10, 10]]), line([-10, 10]), line([-10, -10]))
  }
  sketch s1 on xy(4) {
    o1 = path([10, -10], spline([[12, 0], [10, 10]]), line([-10, 10]), line([-10, -10]), line([10, -10]))
  }
  sketch s2 on xy(8) {
    o2 = path([-10, -10], line([10, -10]), spline([[12, 0], [10, 10]]), line([-10, 10]), line([-10, -10]))
  }
  solid0 = loft([s0, s1, s2])
"#;
        dir.write("spline_uncut.part", format!("{spline_base}}}\n"));
        dir.write(
            "spline_outer_cut.part",
            format!("{spline_base}  solid1 = cut(import: \"cutter.part\")\n}}\n"),
        );
        let uncut = build_and_verify_step(dir.path(), "spline_uncut.part", "spline_uncut");
        let (uncut_area, uncut_vol) = measure::area_and_volume(&uncut);
        let brep = build_and_verify_step(dir.path(), "spline_outer_cut.part", "spline_outer_cut");
        assert_eq!(brep.solid_ids().count(), 1);
        let bb = measure::bbox(&brep);
        assert!((bb.min.z - 3.7).abs() <= 1e-6, "spline_outer_cut bb={bb:?}");
        assert!((bb.max.z - 8.0).abs() <= 1e-6, "spline_outer_cut bb={bb:?}");
        let (area, vol) = measure::area_and_volume(&brep);
        let expected_vol = uncut_vol * (4.3 / 8.0);
        let cross_area = uncut_vol / 8.0;
        let expected_area = 2.0 * cross_area + (uncut_area - 2.0 * cross_area) * (4.3 / 8.0);
        assert!(
            (vol - expected_vol).abs() <= 1e-3,
            "spline_outer_cut vol {vol} vs expected {expected_vol}"
        );
        assert!(
            (area - expected_area).abs() <= 1e-3,
            "spline_outer_cut area {area} vs expected {expected_area}"
        );
    }

    // 6. Three-stack union ([0, 3.7] + [3.7, 4.0] + [4.0, 8.0]): no single bounded surface covers
    //    the entire [0, 8] bore, so faces must stay separate rather than merging onto an undersized
    //    surface patch.
    {
        let dir = common::TempDir::new("three_stack_bore_union");
        dir.write(
            "three_stack_bore_union.part",
            r#"partdown 2
part "ThreeStackBoreUnion" {
  sketch a0 on xy(0.0) {
    o = path([12, -12], line([12, 12]), line([-12, 12]), line([-12, -12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  sketch a1 on xy(3.7) {
    o = path([12, 12], line([-12, 12]), line([-12, -12]), line([12, -12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  s_low = loft([a0, a1])
  sketch b0 on xy(3.7) {
    o = path([12, 12], line([-12, 12]), line([-12, -12]), line([12, -12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  sketch b1 on xy(4.0) {
    o = path([-12, 12], line([-12, -12]), line([12, -12]), line([12, 12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  s_mid = loft([b0, b1])
  sketch c0 on xy(4.0) {
    o = path([-12, 12], line([-12, -12]), line([12, -12]), line([12, 12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  sketch c1 on xy(8.0) {
    o = path([-12, -12], line([12, -12]), line([12, 12]), line([-12, 12]))
    b = circle(r: 3, center: [0, 0])
    r = o - b
  }
  s_high = loft([c0, c1])
}
"#,
        );
        let brep = build_and_verify_step(
            dir.path(),
            "three_stack_bore_union.part",
            "three_stack_bore_union",
        );
        assert_eq!(brep.solid_ids().count(), 1);
        let bb = measure::bbox(&brep);
        assert!((bb.min.z - 0.0).abs() <= 1e-6);
        assert!((bb.max.z - 8.0).abs() <= 1e-6);
        let (area, vol) = measure::area_and_volume(&brep);
        assert!((vol - cross_area * 8.0).abs() <= 1e-4);
        assert!((area - (2.0 * cross_area + perimeter * 8.0)).abs() <= 1e-4);
    }
}
