use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

const BAND: &str = "ellipse(14,10) - ellipse(10,6)";

fn model(expr: &str) -> partup::Result<Model> {
    let program = parse(&format!(
        r#"partdown 2 part "Band" {{
        sketch s on xy {{ region = {expr} }}
        plate = extrude(s,2)
    }}"#
    ))?;
    evaluate(&program, &Default::default())
}

fn verify(expr: &str, volume: f64, solids: usize) -> Model {
    let m = model(expr).unwrap();
    assert_eq!(m.measurements().solids, solids);
    assert!((m.measurements().volume - volume).abs() < 1e-7);
    let data = export_step(&m).unwrap();
    assert!(data.contains("ELLIPSE("));
    assert!(data.contains("SURFACE_OF_LINEAR_EXTRUSION("));
    let read = springrep::step::read(data.as_bytes(), "band").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), solids);
    assert!(springrep::check::check(&read.brep).is_empty());
    assert!((springrep::measure::volume(&read.brep) - volume).abs() < 1e-7);
    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(data.as_bytes()).unwrap();
        assert_eq!(part.solids.len(), solids);
        let v: f64 = (0..solids)
            .map(|i| part.solid_inertia(i).unwrap().volume)
            .sum();
        assert!((v - volume).abs() < 1e-6, "{v} vs {volume}");
    }
    m
}

#[test]
fn exact_through_opening() {
    let m = verify(BAND, 40. * PI, 1);
    for (a, b) in m.measurements().centroid.into_iter().zip([0., 0., 1.]) {
        assert!((a - b).abs() < 1e-8);
    }
    let m = verify("ellipse(14,10) - ellipse(10,6,center:[1,0])", 40. * PI, 1);
    assert!((m.measurements().centroid[0] + 15. / 20.).abs() < 1e-8);
}

#[test]
fn half_band_and_reversed_operands() {
    // First moment of a right half ellipse about y is 2 a² b / 3.
    let x = 2. * (49. * 5. - 25. * 3.) / 3. / (10. * PI);
    for expr in [
        format!("({BAND}) & rect(10,12,center:[5,0])"),
        format!("{BAND} result = rect(10,12,center:[5,0]) & region"),
    ] {
        let m = verify(&expr, 20. * PI, 1);
        assert!((m.measurements().centroid[0] - x).abs() < 1e-8);
    }
}

#[test]
fn strip_with_two_islands_or_a_hole() {
    // Integrate 2a sqrt(1-(y/b)²) from -h to h.
    let strip = |a: f64, b: f64, h: f64| {
        let t = (h / b).min(1.);
        2. * a * b * (t.asin() + t * (1. - t * t).sqrt())
    };
    for (h, count) in [(1., 2), (4., 1)] {
        let v = 2. * (strip(7., 5., h) - strip(5., 3., h));
        verify(&format!("({BAND}) & rect(16,{})", 2. * h), v, count);
    }
}

#[test]
fn crossing_ellipses_succeed_and_empty_clip_rejects() {
    // Crossing ellipses (`a=7,b=5` minus `a=4,b=6`) produce 2 symmetric crescents (#244).
    // Intersection x0 satisfies (x0/7)^2 + (y0/5)^2 = 1 and (x0/4)^2 + (y0/6)^2 = 1:
    // x0^2 = 7^2*4^2*(6^2-5^2) / (7^2*6^2 - 4^2*5^2) = 8624 / 1364.
    let x0 = (8624.0_f64 / 1364.0).sqrt();
    let seg_area = |a: f64, b: f64, x: f64| {
        let u = x / a;
        0.5 * a * b * (u.asin() + u * (1.0 - u * u).sqrt())
    };
    let overlap = 4.0 * (seg_area(7.0, 5.0, x0) + (0.25 * PI * 4.0 * 6.0 - seg_area(4.0, 6.0, x0)));
    let expected_vol = 2.0 * (PI * 7.0 * 5.0 - overlap);
    let m = model("ellipse(14,10) - ellipse(8,12)").unwrap();
    assert_eq!(m.measurements().solids, 2);
    assert!(
        (m.measurements().volume - expected_vol).abs() < 1e-3,
        "vol={} expected={expected_vol}",
        m.measurements().volume
    );
    assert!(model(&format!("({BAND}) & rect(1,1)")).is_err());
}

#[test]
fn transverse_notches_and_holes() {
    for x in [-9, 9] {
        verify(
            &format!("rect(18,12)-ellipse(10,4,center:[{x},1])"),
            432. - 10. * PI,
            1,
        );
    }
    verify("rect(18,12)-ellipse(10,4)", 432. - 20. * PI, 1);
}

#[test]
fn rectangular_polygons() {
    for poly in ["[[0,-6],[9,-6],[9,6],[0,6]]", "[[9,6],[9,-6],[0,-6],[0,6]]"] {
        verify(&format!("polygon({poly}) & ellipse(12,8)"), 24. * PI, 1);
    }
    // Non-rectangular polygon clipped against ellipse succeeds via general 2D ellipse Booleans (#244).
    let trap = model("ellipse(12,8) & polygon([[0,-6],[9,-6],[9,6],[1,6]])").unwrap();
    assert_eq!(trap.measurements().solids, 1);
    // Slightly less than half-ellipse volume (24*pi) because the slanted edge x = (y+6)/12 shifts right for y > -6.
    assert!(trap.measurements().volume > 20. * PI && trap.measurements().volume < 24. * PI);
}

#[test]
fn half_oval_union() {
    // Left half adds area πab/2 and first moment -2a²b/3.
    for (a, b) in [(3., 3.), (3., 4.), (2., 3.5)] {
        let rect = "rect(7,8,center:[3.5,0])";
        let oval = format!("ellipse({},{})", 2. * a, 2. * b);
        let area = 56. + PI * a * b / 2.;
        let moment = 196. - 2. * a * a * b / 3.;
        for expr in [format!("{rect}+{oval}"), format!("{oval}+{rect}")] {
            let m = verify(&expr, 2. * area, 1);
            assert!((m.measurements().centroid[0] - moment / area).abs() < 1e-8);
        }
    }
}
#[test]
fn union_boundaries() {
    verify("rect(4,2)+ellipse(12,10)", 60. * PI, 1);
    // A fully enclosed ellipse contributes no edges to the rectangle.
    let rectangle = model("ellipse(4,2)+rect(8,6)").unwrap();
    let data = export_step(&rectangle).unwrap();
    assert!(!data.contains("ELLIPSE("));
    assert!(!data.contains("RATIONAL_B_SPLINE_CURVE"));
    let b = springrep::step::read_part(data.as_bytes(), "rectangle").unwrap();
    assert!(springrep::check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    assert_eq!(b.face_ids().count(), 6);
    assert!((springrep::measure::volume(&b) - 96.).abs() < 1e-7);
    verify("ellipse(4,2)+rect(8,6,center:[10,0])", 96. + 4. * PI, 2);
    // Rectangular strip spans the ellipse and leaves both caps exposed.
    let h = 1.;
    let band = 2. * 5. * 3. * ((h / 3f64).asin() + h / 3. * (1. - h * h / 9.).sqrt());
    verify("rect(14,2)+ellipse(10,6)", 2. * (28. + 15. * PI - band), 1);
    // Vertical major axis (b > a) with nested elliptical hole (CW -TAU).
    verify("ellipse(6,10) - ellipse(3,5)", 2. * (15. - 3.75) * PI, 1);
    // Corner strictly inside ellipse by 0.5e-7 mm must not create a sub-LINEAR micro-segment.
    let u = 1.8 - 0.5e-7;
    verify(
        &format!("ellipse(10,6) + rect(4,{u},center:[2,{}])", u / 2.),
        2. * 15. * PI,
        1,
    );
    // Cardinal-tangent holes and exterior cardinal tangency must fail rather than invert or pinch.
    for bad in [
        "rect(11,8,center:[0.5,0]) - ellipse(10,6)",
        "(ellipse(14,10) - ellipse(10,6)) & rect(16,6)",
        "ellipse(10,6) + rect(4,4,center:[-7,0])",
    ] {
        assert!(model(bad).is_err(), "expected tangent rejection for {bad}");
    }
}

fn ellipse_perimeter(a: f64, b: f64) -> f64 {
    const N: usize = 2048;
    let dt = std::f64::consts::TAU / N as f64;
    let mut sum = 0.;
    for i in 0..N {
        let t = i as f64 * dt;
        let (s, c) = t.sin_cos();
        sum += (a * s).hypot(b * c);
    }
    sum * dt
}

fn steiner_fillet_volume(a: f64, b: f64, r: f64, outward: bool) -> f64 {
    let l = ellipse_perimeter(a, b);
    let sign = if outward { 1. } else { -1. };
    l * r * r * (1. - std::f64::consts::FRAC_PI_4)
        + sign * PI * r * r * r * (5. / 3. - std::f64::consts::FRAC_PI_2)
}

#[test]
fn elliptic_boss_foot_fillet_analytic_and_step_roundtrip() {
    use partup::{compile_at, parse};
    use springrep::geom::Surface;
    use springrep::math::Vec3;
    use std::collections::BTreeMap;

    // Issue #198 exact geometry: 24 × 10 elliptical boss on a 40 × 40 × 4 base, 2 mm foot fillet.
    let dir = std::env::temp_dir().join(format!("partup_issue_198_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let boss_path = dir.join("b.part");
    let foot_path = dir.join("foot.part");
    std::fs::write(
        &boss_path,
        "partdown 2 part \"b\" {\n  sketch q on xy(0) { e = ellipse(24, 10) }\n  b = extrude(q, 6)\n}\n",
    )
    .unwrap();
    let foot_src = "partdown 2 part \"foot\" {\n  sketch p on xy(-4) { r = rect(40, 40) }\n  a = extrude(p, 4)\n  b = import(\"b.part\")\n  f = fillet(edges(near: [12, 0, 0]), 2)\n}\n";
    std::fs::write(&foot_path, foot_src).unwrap();

    let compiled = compile_at(&parse(foot_src).unwrap(), &BTreeMap::new(), &foot_path).unwrap();
    let (a, b, r) = (12., 5., 2.);
    let base_vol = 40. * 40. * 4. + 6. * PI * a * b;
    let expected_vol = base_vol + steiner_fillet_volume(a, b, r, true);
    let actual_vol = compiled.model().measurements().volume;
    assert!(
        (actual_vol - expected_vol).abs() < 1e-4,
        "expected volume {expected_vol:.6}, got {actual_vol:.6}"
    );
    assert_eq!(compiled.model().measurements().solids, 1);

    // STEP export + round-trip validity check (analytic extrusion wall preserved).
    let step_text = compiled.export_step().unwrap();
    assert!(step_text.contains("SURFACE_OF_LINEAR_EXTRUSION"));
    assert!(step_text.contains("ELLIPSE("));
    let reread = springrep::step::read_part(step_text.as_bytes(), "foot").unwrap();
    assert!(springrep::check::check(&reread).is_empty());
    assert_eq!(reread.solid_ids().count(), 1);
    assert!((springrep::measure::volume(&reread) - expected_vol).abs() < 1e-4);

    let bb = springrep::measure::bbox(&reread);
    assert!((bb.min.x - (-20.)).abs() < 1e-6);
    assert!((bb.max.x - 20.).abs() < 1e-6);
    assert!((bb.min.z - (-4.)).abs() < 1e-6);
    assert!((bb.max.z - 6.).abs() < 1e-6);

    // Check rolling-ball radius on every round NURBS patch after STEP round-trip.
    let nurbs_faces: Vec<_> = reread
        .face_ids()
        .filter(|&id| matches!(reread.face(id).surface, Surface::Nurbs(_)))
        .collect();
    assert_eq!(nurbs_faces.len(), 4);
    for fid in nurbs_faces {
        let Surface::Nurbs(ns) = &reread.face(fid).surface else {
            unreachable!();
        };
        for iu in 0..=8 {
            let u = iu as f64 / 8.;
            let p0 = ns.eval(u, 0.);
            let p1 = ns.eval(u, 1.);
            let p_mid = ns.eval(u, 0.5);
            let (p_plane, p_wall) = if p0.z.abs() < p1.z.abs() {
                (p0, p1)
            } else {
                (p1, p0)
            };
            // Contact heights: wall at z = 2, plane at z = 0.
            assert!((p_wall.z - 2.).abs() < 1e-6, "wall z={}", p_wall.z);
            assert!(p_plane.z.abs() < 1e-6, "plane z={}", p_plane.z);
            let ball_center = Vec3::new(p_plane.x, p_plane.y, r);
            assert!((p_wall.dist(ball_center) - r).abs() < 1e-6);
            assert!((p_plane.dist(ball_center) - r).abs() < 1e-6);
            assert!((p_mid.dist(ball_center) - r).abs() < 1e-6);
        }
    }

    // Inline extrude form produces identical volume and valid STEP.
    let inline_src = "partdown 2 part \"foot_inline\" {\n  sketch p on xy(-4) { r = rect(40, 40) }\n  a = extrude(p, 4)\n  sketch q on xy(0) { e = ellipse(24, 10) }\n  b = extrude(q, 6)\n  f = fillet(edges(near: [12, 0, 0]), 2)\n}\n";
    let inline = partup::compile(&parse(inline_src).unwrap(), &BTreeMap::new()).unwrap();
    let inline_read =
        springrep::step::read_part(inline.export_step().unwrap().as_bytes(), "inline").unwrap();
    assert!(springrep::check::check(&inline_read).is_empty());
    assert!((inline.model().measurements().volume - expected_vol).abs() < 1e-4);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn elliptic_hole_rim_top_rim_and_pocket_floor_fillets() {
    use partup::{compile, parse};
    use std::collections::BTreeMap;

    let (a, b, r) = (12., 5., 1.5);
    let ell_area = PI * a * b;
    let check_case = |label: &str, src: &str, expected_vol: f64| {
        let compiled = compile(&parse(src).unwrap(), &BTreeMap::new())
            .unwrap_or_else(|e| panic!("{label}: {e}"));
        let actual = compiled.model().measurements().volume;
        assert!(
            (actual - expected_vol).abs() < 1e-4,
            "{label}: expected {expected_vol:.6}, got {actual:.6}"
        );
        let step = compiled.export_step().unwrap();
        let reread = springrep::step::read_part(step.as_bytes(), label).unwrap();
        assert!(
            springrep::check::check(&reread).is_empty(),
            "{label}: STEP readback failed check"
        );
        assert_eq!(reread.solid_ids().count(), 1);
        assert!(
            (springrep::measure::volume(&reread) - expected_vol).abs() < 1e-4,
            "{label}: STEP readback volume mismatch"
        );
    };

    // 1. Convex outward: through-hole rim on top of 40×40×6 plate.
    check_case(
        "hole_rim",
        r#"partdown 2 part "hole_rim" {
  sketch p on xy(0) { r = rect(40, 40) }
  plate = extrude(p, 6)
  sketch h on xy(6) { e = ellipse(24, 10) }
  bore = cut(h)
  f = fillet(edges(near: [12, 0, 6]), 1.5)
}"#,
        40. * 40. * 6. - 6. * ell_area - steiner_fillet_volume(a, b, r, true),
    );

    // 2. Convex inward: boss top rim (via named cap `boss.end`) with r < b^2/a = 25/12.
    check_case(
        "boss_top",
        r#"partdown 2 part "boss_top" {
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(boss.top), 1.5)
}"#,
        6. * ell_area - steiner_fillet_volume(a, b, r, false),
    );

    // 3. Concave inward: blind pocket floor.
    check_case(
        "pocket_floor",
        r#"partdown 2 part "pocket_floor" {
  sketch p on xy(0) { r = rect(40, 40) }
  plate = extrude(p, 10)
  sketch h on xy(10) { e = ellipse(24, 10) }
  pocket = cut(h, depth: 6)
  f = fillet(edges(near: [12, 0, 4]), 1.5)
}"#,
        40. * 40. * 10. - 6. * ell_area + steiner_fillet_volume(a, b, r, false),
    );

    // 4. Simultaneous foot + top rim on the same boss in one fillet call.
    check_case(
        "boss_both",
        r#"partdown 2 part "boss_both" {
  sketch p on xy(-4) { r = rect(40, 40) }
  base = extrude(p, 4)
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [12, 0, 0]) + edges(near: [12, 0, 6]), 1.5)
}"#,
        40. * 40. * 4. + 6. * ell_area + steiner_fillet_volume(a, b, r, true)
            - steiner_fillet_volume(a, b, r, false),
    );

    // 5. Non-XY plane (`xz`): elliptic boss foot fillet.
    check_case(
        "xz_foot",
        r#"partdown 2 part "xz_foot" {
  sketch p on xz(-4) { r = rect(40, 40) }
  base = extrude(p, 4)
  sketch q on xz(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [12, 0, 0]), 2)
}"#,
        40. * 40. * 4. + 6. * ell_area + steiner_fillet_volume(a, b, 2., true),
    );

    // 6. Rotated/offset ellipse on a placed plane, plus strict audit verification.
    let rot_src = r#"partdown 2 part "rot_foot" {
  sketch p on xy(-4) { r = rect(50, 50) }
  base = extrude(p, 4)
  sketch q on place(origin: [3, -2, 0], z: [0, 0, 1], x: [0.8660254037844386, 0.5, 0]) {
    e = ellipse(24, 10)
  }
  boss = extrude(q, 6)
  f = fillet(edges(near: [13.392304845413264, 4, 0]), 2)
}"#;
    let rot = compile(&parse(rot_src).unwrap(), &BTreeMap::new()).unwrap();
    let expected_rot = 50. * 50. * 4. + 6. * ell_area + steiner_fillet_volume(a, b, 2., true);
    assert!((rot.model().measurements().volume - expected_rot).abs() < 1e-4);
    let rot_step = rot.export_step().unwrap();
    let (clean, report, _) =
        partup::verify_step_roundtrip(rot_step.as_bytes(), "rot_foot").unwrap();
    assert!(
        clean && report.passed,
        "strict audit failed: {:?}",
        report.warnings
    );
}

#[test]
fn elliptic_fillet_rejects_invalid_radii_and_clearances() {
    use partup::{compile, parse};
    use std::collections::BTreeMap;

    // Exceeds boss height (r = 6 on height 6).
    let too_tall = r#"partdown 2 part "too_tall" {
  sketch p on xy(-4) { r = rect(40, 40) }
  base = extrude(p, 4)
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [12, 0, 0]), 6)
}"#;
    assert!(compile(&parse(too_tall).unwrap(), &BTreeMap::new()).is_err());

    // Extends past plate edge (12 + 2 = 14 > 13).
    let past_plate = r#"partdown 2 part "past_plate" {
  sketch p on xy(-4) { r = rect(26, 26) }
  base = extrude(p, 4)
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [12, 0, 0]), 2)
}"#;
    assert!(compile(&parse(past_plate).unwrap(), &BTreeMap::new()).is_err());

    // Swallows / collides with an adjacent hole on the plate.
    let hits_hole = r#"partdown 2 part "hits_hole" {
  sketch p on xy(-4) { r = rect(40, 40) }
  base = extrude(p, 4)
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  sketch h on xy(0) { c = circle(d: 2, center: [13.5, 0]) }
  hole = cut(h)
  f = fillet(edges(near: [12, 0, 0]), 2)
}"#;
    assert!(compile(&parse(hits_hole).unwrap(), &BTreeMap::new()).is_err());

    // Inward fillet exceeding minimum ellipse curvature radius (b^2 / a = 25/12 ≈ 2.0833).
    let too_sharp = r#"partdown 2 part "too_sharp" {
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(boss.top), 2.2)
}"#;
    assert!(compile(&parse(too_sharp).unwrap(), &BTreeMap::new()).is_err());

    // Opposing fillets colliding on shared elliptic wall (`2r = 6 >= height = 6`).
    let collide_wall = r#"partdown 2 part "collide_wall" {
  sketch p on xy(-4) { r = rect(40, 40) }
  base = extrude(p, 4)
  sketch q on xy(0) { e = ellipse(24, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [12, 0, 0]) + edges(near: [12, 0, 6]), 3)
}"#;
    assert!(compile(&parse(collide_wall).unwrap(), &BTreeMap::new()).is_err());

    // Two elliptic bosses on the same plate whose foot fillets collide on the shared plane.
    let collide_plane = r#"partdown 2 part "collide_plane" {
  sketch p on xy(-4) { r = rect(60, 40) }
  base = extrude(p, 4)
  sketch q1 on xy(0) { e = ellipse(20, 10, center: [-11.5, 0]) }
  b1 = extrude(q1, 6)
  sketch q2 on xy(0) { e = ellipse(20, 10, center: [11.5, 0]) }
  b2 = extrude(q2, 6)
  f = fillet(edges(near: [-1.5, 0, 0]) + edges(near: [1.5, 0, 0]), 2)
}"#;
    assert!(compile(&parse(collide_plane).unwrap(), &BTreeMap::new()).is_err());
}

#[test]
fn elliptic_fillet_multi_boss_bottom_face_and_tight_circular_plate() {
    use partup::{compile, parse};
    use std::collections::BTreeMap;

    let (a, b, r) = (10., 5., 1.5);
    let ell_area = PI * a * b;

    // 1. Two disjoint elliptic bosses on the same plate filleted in one call.
    let two_bosses_src = r#"partdown 2 part "two_bosses" {
  sketch p on xy(-4) { r = rect(70, 40) }
  base = extrude(p, 4)
  sketch q1 on xy(0) { e = ellipse(20, 10, center: [-15, 0]) }
  b1 = extrude(q1, 6)
  sketch q2 on xy(0) { e = ellipse(20, 10, center: [15, 0]) }
  b2 = extrude(q2, 6)
  f = fillet(edges(near: [-5, 0, 0]) + edges(near: [5, 0, 0]), 1.5)
}"#;
    let two = compile(&parse(two_bosses_src).unwrap(), &BTreeMap::new()).unwrap();
    let expected_two = 70. * 40. * 4. + 2. * (6. * ell_area + steiner_fillet_volume(a, b, r, true));
    assert!(
        (two.model().measurements().volume - expected_two).abs() < 1e-4,
        "two bosses: expected {expected_two:.6}, got {:.6}",
        two.model().measurements().volume
    );
    let (clean, report, _) =
        partup::verify_step_roundtrip(two.export_step().unwrap().as_bytes(), "two_bosses").unwrap();
    assert!(
        clean && report.passed,
        "two bosses audit: {:?}",
        report.warnings
    );

    // 2. Boss hanging off bottom (-Z) face of a plate (reversed plane normal).
    let underside_src = r#"partdown 2 part "underside" {
  sketch p on xy(0) { r = rect(40, 40) }
  base = extrude(p, 4)
  sketch q on xy(-6) { e = ellipse(20, 10) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [10, 0, 0]), 1.5)
}"#;
    let under = compile(&parse(underside_src).unwrap(), &BTreeMap::new()).unwrap();
    let expected_under = 40. * 40. * 4. + 6. * ell_area + steiner_fillet_volume(a, b, r, true);
    assert!((under.model().measurements().volume - expected_under).abs() < 1e-4);
    let (clean, report, _) =
        partup::verify_step_roundtrip(under.export_step().unwrap().as_bytes(), "underside")
            .unwrap();
    assert!(
        clean && report.passed,
        "underside audit: {:?}",
        report.warnings
    );

    // 3. Large circular plate (R = 50 mm) where fillet clears outer rim by only 0.05 mm
    //    (smaller than a coarse 64-gon sagitta ~0.06 mm — verifies adaptive curve sampling).
    let tight_circ_src = r#"partdown 2 part "tight_circ" {
  sketch p on xy(-4) { c = circle(r: 50) }
  base = extrude(p, 4)
  sketch q on xy(0) { e = ellipse(95.9, 40) }
  boss = extrude(q, 6)
  f = fillet(edges(near: [47.95, 0, 0]), 2)
}"#;
    let tight = compile(&parse(tight_circ_src).unwrap(), &BTreeMap::new()).unwrap();
    let expected_tight =
        4. * PI * 50. * 50. + 6. * PI * 47.95 * 20. + steiner_fillet_volume(47.95, 20., 2., true);
    assert!(
        (tight.model().measurements().volume - expected_tight).abs() < 1e-3,
        "tight circular rim: expected {expected_tight:.6}, got {:.6}",
        tight.model().measurements().volume
    );
}
