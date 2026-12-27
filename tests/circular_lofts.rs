use partup::{AuditOptions, AuditSeverity, Compiled, compile, parse};
use springrep::geom::Surface;
use springrep::math::Vec3;
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn build_v2(body: &str) -> partup::Result<Compiled> {
    let src = format!("partdown 2\npart \"CircularLoftTest\" {{\n{body}\n}}\n");
    let ast = parse(&src)?;
    compile(&ast, &BTreeMap::new())
}

fn build_v3(body: &str) -> partup::Result<Compiled> {
    let src = format!("partdown 3\npart \"CircularLoftV3\" {{\n{body}\n}}\n");
    let ast = parse(&src)?;
    compile(&ast, &BTreeMap::new())
}

fn roundtrip_and_audit(compiled: &Compiled) -> springrep::topo::Brep {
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
        "audit emitted errors: {:?}",
        audit.warnings
    );
    let step_text = compiled.export_step().unwrap();
    let read = step::read(step_text.as_bytes(), "roundtrip").unwrap();
    assert!(read.rejected.is_empty(), "STEP readback rejected entities");
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(
        check::check(&read.brep).is_empty(),
        "STEP readback check failed"
    );
    let m = compiled.model().measurements();
    let step_vol = measure::volume(&read.brep);
    assert!(
        (step_vol - m.volume).abs() <= 1e-5 * m.volume.max(1.0),
        "STEP volume mismatch: {step_vol} vs {}",
        m.volume
    );
    read.brep
}

#[test]
fn two_equal_coaxial_circles_produce_analytic_cylinder() {
    let compiled = build_v2(
        r#"
  sketch s0 on xy { p = circle(r: 10) }
  sketch s1 on xy(25) { p = circle(r: 10) }
  rod = loft([s0, s1])
"#,
    )
    .unwrap();
    let brep = roundtrip_and_audit(&compiled);
    let expected_vol = PI * 100.0 * 25.0;
    let expected_area = 2.0 * PI * 100.0 + 2.0 * PI * 10.0 * 25.0;
    assert!((measure::volume(&brep) - expected_vol).abs() < 1e-5);
    assert!((measure::area(&brep) - expected_area).abs() < 1e-5);
    let cyls = brep
        .face_ids()
        .filter(|&id| matches!(brep.face(id).surface, Surface::Cylinder(_)))
        .count();
    let planes = brep
        .face_ids()
        .filter(|&id| matches!(brep.face(id).surface, Surface::Plane(_)))
        .count();
    assert_eq!(cyls, 1, "expected exact analytic cylinder");
    assert_eq!(planes, 2, "expected two planar end caps");
}

#[test]
fn two_unequal_coaxial_circles_produce_analytic_cone_and_normal_wall_shell() {
    // Frustum: r0 = 12 mm at z = 0, r1 = 18 mm at z = 24 mm -> slope s = 0.25.
    let solid_cone = build_v3(
        r#"
  sketch bot on xy { o = circle(d: 24 mm) }
  sketch top on xy(24 mm) { o = circle(d: 36 mm) }
  cone = loft([bot, top])
"#,
    )
    .unwrap();
    let brep = roundtrip_and_audit(&solid_cone);
    let h = 24.0_f64;
    let (r0, r1) = (12.0_f64, 18.0_f64);
    let expected_vol = PI * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
    let slant = h.hypot(r1 - r0);
    let expected_area = PI * (r0 * r0 + r1 * r1) + PI * (r0 + r1) * slant;
    assert!((measure::volume(&brep) - expected_vol).abs() < 1e-5);
    assert!((measure::area(&brep) - expected_area).abs() < 1e-5);
    let cones: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Cone(c) => Some(c.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(cones.len(), 1, "expected exact analytic conical surface");
    assert!((cones[0].half_angle - 0.25_f64.atan()).abs() < 1e-12);
    assert!(
        brep.face_ids()
            .all(|id| !matches!(brep.face(id).surface, Surface::Nurbs(_))),
        "two-section coaxial cone should not emit NURBS"
    );

    // Open top via shell (wall = 2 mm), add 4 bottom drainage holes and an extruded top rim.
    let cup = build_v3(
        r#"
  sketch bot on xy { o = circle(d: 24 mm) }
  sketch top on xy(24 mm) { o = circle(d: 36 mm) }
  cup = loft([bot, top])
  hollow = shell(open: cup.top, wall: 2 mm)
  drains = hole(cup.bottom, at: ring(center: [0 mm, 0 mm], d: 12 mm, count: 4), d: 3 mm)
  sketch rim_sk on xy(22 mm) { o = circle(d: 40 mm) - circle(d: 35.5 mm) }
  rim = extrude(rim_sk, 2 mm)
"#,
    )
    .unwrap();
    let cup_brep = roundtrip_and_audit(&cup);
    let cup_cones: Vec<_> = cup_brep
        .face_ids()
        .filter_map(|id| match &cup_brep.face(id).surface {
            Surface::Cone(c) => Some(c.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(
        cup_cones.len(),
        2,
        "shelled conical loft must preserve exact outer and inner analytic cones"
    );
    // Verify normal wall thickness = 2.0 mm -> radial separation = 2 * sqrt(1 + 0.25^2) at z = 12 mm.
    let r_at_mid: Vec<f64> = cup_cones
        .iter()
        .map(|c| {
            let dz = (12.0 - c.frame.origin.z) * c.frame.z.z.signum();
            c.radius + dz * c.half_angle.tan()
        })
        .collect();
    let radial_sep = (r_at_mid[0] - r_at_mid[1]).abs();
    let expected_radial_sep = 2.0 * (1.0_f64 + 0.25 * 0.25).sqrt();
    assert!(
        (radial_sep - expected_radial_sep).abs() < 1e-7,
        "radial sep {radial_sep} vs expected {expected_radial_sep}"
    );
}

#[test]
fn multi_section_coaxial_increasing_decreasing_and_narrow_waist() {
    // 5-station narrow waist: z = 0, 8, 16, 24, 32; r = 10, 6.5, 5, 6.5, 10.
    let waist = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 10) }
  sketch s1 on xy(8) { p = circle(r: 6.5) }
  sketch s2 on xy(16) { p = circle(r: 5) }
  sketch s3 on xy(24) { p = circle(r: 6.5) }
  sketch s4 on xy(32) { p = circle(r: 10) }
  spool = loft([s0, s1, s2, s3, s4])
"#,
    )
    .unwrap();
    let brep = roundtrip_and_audit(&waist);
    let nurbs: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Nurbs(s) => Some(s.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(nurbs.len(), 3, "expected 3 smooth 120-degree NURBS patches");

    let stations = [
        (0.0, 10.0),
        (8.0, 6.5),
        (16.0, 5.0),
        (24.0, 6.5),
        (32.0, 10.0),
    ];
    for surf in &nurbs {
        assert_eq!(surf.degrees(), (2, 3));
        // Check exact interpolation at every supplied station plane.
        for &(z, r) in &stations {
            let v = z / 32.0;
            for k in 0..=8 {
                let u = k as f64 / 8.0;
                let p = surf.eval(u, v);
                assert!((p.z - z).abs() < 1e-11, "z drift at station {z}: {}", p.z);
                let rad = p.x.hypot(p.y);
                assert!(
                    (rad - r).abs() < 1e-11,
                    "radius drift at station {z}: {rad} vs {r}"
                );
            }
        }
        let s = Surface::Nurbs(surf.clone());
        // Check normal continuity across every interior station plane (no creases).
        for &(z, _) in &stations[1..stations.len() - 1] {
            let v = z / 32.0;
            let eps = 1e-5;
            for k in 1..8 {
                let u = k as f64 / 8.0;
                let n_lo = s.normal(u, v - eps);
                let n_hi = s.normal(u, v + eps);
                assert!(
                    n_lo.dot(n_hi) > 1.0 - 1e-6,
                    "normal crease at z={z}, u={u}: dot={}",
                    n_lo.dot(n_hi)
                );
            }
        }
        // Check exact circularity at an intermediate non-station height (v = 0.375, z = 12).
        let radii: Vec<f64> = (0..=16)
            .map(|k| {
                let p = surf.eval(k as f64 / 16.0, 0.375);
                assert!((p.z - 12.0).abs() < 1e-11);
                p.x.hypot(p.y)
            })
            .collect();
        let r_ref = radii[0];
        assert!(
            radii.iter().all(|&r| (r - r_ref).abs() < 1e-11),
            "intermediate section not circular"
        );
    }

    // Increasing and decreasing multi-section coaxial lofts are exact reflections (same volume).
    let inc = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 5) }
  sketch s1 on xy(10) { p = circle(r: 7) }
  sketch s2 on xy(20) { p = circle(r: 11) }
  sketch s3 on xy(30) { p = circle(r: 14) }
  horn = loft([s0, s1, s2, s3])
"#,
    )
    .unwrap();
    let dec = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 14) }
  sketch s1 on xy(10) { p = circle(r: 11) }
  sketch s2 on xy(20) { p = circle(r: 7) }
  sketch s3 on xy(30) { p = circle(r: 5) }
  horn = loft([s0, s1, s2, s3])
"#,
    )
    .unwrap();
    let b_inc = roundtrip_and_audit(&inc);
    let b_dec = roundtrip_and_audit(&dec);
    assert!((measure::volume(&b_inc) - measure::volume(&b_dec)).abs() < 1e-5);

    // Extreme waist overshoot that collapses below zero radius must fail cleanly,
    // including inside tight end intervals that lie strictly between knot spans.
    let collapsed = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 20) }
  sketch s1 on xy(5) { p = circle(r: 1) }
  sketch s2 on xy(10) { p = circle(r: 0.2) }
  sketch s3 on xy(15) { p = circle(r: 1) }
  sketch s4 on xy(20) { p = circle(r: 20) }
  bad = loft([s0, s1, s2, s3, s4])
"#,
    );
    assert!(collapsed.is_err(), "collapsing waist must be rejected");

    let tight_end_collapse = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 50) }
  sketch s1 on xy(1) { p = circle(r: 0.1) }
  sketch s2 on xy(2) { p = circle(r: 0.1) }
  sketch s3 on xy(100) { p = circle(r: 50) }
  bad = loft([s0, s1, s2, s3])
"#,
    );
    assert!(
        tight_end_collapse.is_err(),
        "tight end-interval waist collapse must be rejected"
    );
}

#[test]
fn smooth_circular_loft_nonuniform_spacing_offset_nonlinear_path() {
    // 6 stations with non-uniform z spacing, varying radii, and non-linear 3D center curve.
    let zs = [0.0_f64, 3.0, 11.0, 17.0, 29.0, 40.0];
    let mut body = String::new();
    let mut names = Vec::new();
    let mut expected_stations = Vec::new();
    for (i, &z) in zs.iter().enumerate() {
        let s = z / 40.0;
        let cx = 4.0 * (PI * s).sin();
        let cy = 2.5 * s * s;
        let r = 3.0 - 1.2 * s + 0.5 * (PI * s).sin();
        body.push_str(&format!(
            "  sketch st_{i} on xy({z}) {{ p = circle(r: {r:.14}, center: [{cx:.14}, {cy:.14}]) }}\n"
        ));
        names.push(format!("st_{i}"));
        expected_stations.push((z, cx, cy, r));
    }
    body.push_str(&format!("  spar = loft([{}])\n", names.join(", ")));

    let compiled = build_v2(&body).unwrap();
    let brep = roundtrip_and_audit(&compiled);

    let nurbs: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Nurbs(s) => Some(s.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(nurbs.len(), 3);

    // Verify exact interpolation at all 6 stations, exact knot vector (not-a-knot axial params),
    // normal continuity across all interior stations, and non-linear midpoint departure.
    let expected_v_knots = [
        0.0,
        0.0,
        0.0,
        0.0,
        11.0 / 40.0,
        17.0 / 40.0,
        1.0,
        1.0,
        1.0,
        1.0,
    ];
    for surf in &nurbs {
        let (_, v_knots) = surf.knots();
        assert_eq!(v_knots.len(), expected_v_knots.len());
        for (&got, &want) in v_knots.iter().zip(&expected_v_knots) {
            assert!((got - want).abs() < 1e-12, "v knot {got} vs {want}");
        }
        for &(z, cx, cy, r) in &expected_stations {
            let v = z / 40.0;
            for k in 0..=8 {
                let p = surf.eval(k as f64 / 8.0, v);
                assert!((p.z - z).abs() < 1e-11);
                let d = (p.x - cx).hypot(p.y - cy);
                assert!((d - r).abs() < 1e-11, "station {z}: {d} vs {r}");
            }
        }
        let s = Surface::Nurbs(surf.clone());
        for &(z, _, _, _) in &expected_stations[1..expected_stations.len() - 1] {
            let v = z / 40.0;
            let n_lo = s.normal(0.5, v - 1e-5);
            let n_hi = s.normal(0.5, v + 1e-5);
            assert!(n_lo.dot(n_hi) > 1.0 - 1e-6);
        }
    }

    // Midpoint of final interval (z = 34.5) must depart smoothly from straight chord interpolation.
    let v_mid = 34.5 / 40.0;
    let p_mid = nurbs[0].eval(0.0, v_mid);
    let p_a = nurbs[0].eval(0.0, 29.0 / 40.0);
    let p_b = nurbs[0].eval(0.0, 1.0);
    let linear_mid = (p_a + p_b) * 0.5;
    assert!(
        p_mid.dist(linear_mid) > 0.05,
        "expected smooth non-linear departure from ruled chord, got {}",
        p_mid.dist(linear_mid)
    );
}

#[test]
fn smooth_circular_loft_reversed_order_and_rotated_frames_are_invariant() {
    let asc = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 6, center: [0, 0]) }
  sketch s1 on xy(10) { p = circle(r: 5, center: [2, 1]) }
  sketch s2 on xy(22) { p = circle(r: 4, center: [1, 3]) }
  sketch s3 on xy(30) { p = circle(r: 3, center: [0, 2]) }
  pipe = loft([s0, s1, s2, s3])
"#,
    )
    .unwrap();
    let rev = build_v2(
        r#"
  sketch s0 on xy(30) { p = circle(r: 3, center: [0, 2]) }
  sketch s1 on xy(22) { p = circle(r: 4, center: [1, 3]) }
  sketch s2 on xy(10) { p = circle(r: 5, center: [2, 1]) }
  sketch s3 on xy(0) { p = circle(r: 6, center: [0, 0]) }
  pipe = loft([s0, s1, s2, s3])
"#,
    )
    .unwrap();
    let b_asc = roundtrip_and_audit(&asc);
    let b_rev = roundtrip_and_audit(&rev);
    assert!((measure::volume(&b_asc) - measure::volume(&b_rev)).abs() < 1e-5);
    assert!((measure::area(&b_asc) - measure::area(&b_rev)).abs() < 1e-5);

    // Rotated parallel coordinate frames (0, 37, 125, 250 deg around Z) must produce zero twist
    // and match unrotated parallel frames identically.
    let mut rot_body = String::new();
    let specs = [
        (0.0_f64, 0.0, 0.0, 6.0, 0.0_f64),
        (10.0, 2.0, 1.0, 5.0, 37.0),
        (22.0, 1.0, 3.0, 4.0, 125.0),
        (30.0, 0.0, 2.0, 3.0, 250.0),
    ];
    for (i, &(z, cx, cy, r, deg)) in specs.iter().enumerate() {
        let th = deg.to_radians();
        let (ux, uy) = (th.cos(), th.sin());
        let (vx, vy) = (-uy, ux);
        // Express world center (cx, cy) in rotated local frame coordinates.
        let lx = cx * ux + cy * uy;
        let ly = cx * vx + cy * vy;
        rot_body.push_str(&format!(
            "  frame f{i} = place(origin: [0, 0, {z}], z: [0, 0, 1], x: [{ux:.12}, {uy:.12}, 0])\n\
             \x20 sketch s{i} on f{i} {{ p = circle(r: {r}, center: [{lx:.12}, {ly:.12}]) }}\n"
        ));
    }
    rot_body.push_str("  pipe = loft([s0, s1, s2, s3])\n");
    let rot = build_v2(&rot_body).unwrap();
    let b_rot = roundtrip_and_audit(&rot);
    assert!(
        (measure::volume(&b_rot) - measure::volume(&b_asc)).abs() < 1e-5,
        "rotated parallel frames introduced twist: {} vs {}",
        measure::volume(&b_rot),
        measure::volume(&b_asc)
    );
    assert!((measure::area(&b_rot) - measure::area(&b_asc)).abs() < 1e-5);
}

#[test]
fn smooth_circular_loft_shell_and_polygonal_loft_compatibility() {
    // Smooth 4-section barrel circular loft shelled open at top.
    let barrel = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 10) }
  sketch s1 on xy(10) { p = circle(r: 13) }
  sketch s2 on xy(20) { p = circle(r: 13) }
  sketch s3 on xy(30) { p = circle(r: 10) }
  vase = loft([s0, s1, s2, s3])
  hollow = shell(open: vase.end, wall: 2)
"#,
    )
    .unwrap();
    let b_vase = roundtrip_and_audit(&barrel);
    let solid_barrel = build_v2(
        r#"
  sketch s0 on xy(0) { p = circle(r: 10) }
  sketch s1 on xy(10) { p = circle(r: 13) }
  sketch s2 on xy(20) { p = circle(r: 13) }
  sketch s3 on xy(30) { p = circle(r: 10) }
  vase = loft([s0, s1, s2, s3])
"#,
    )
    .unwrap();
    assert!(measure::volume(&b_vase) < solid_barrel.model().measurements().volume * 0.5);
    // Floor at z = 2 mm must exist on inner cavity.
    let (_, floor_dist) = measure::face_at(&b_vase, Vec3::new(0.0, 0.0, 2.0)).unwrap();
    assert!(floor_dist < 1e-6);

    // Multi-section polygonal loft + start-opening shell + circular bore cut (polygonal compatibility).
    let duct = build_v2(
        r#"
  sketch a on yz(0) { p = polygon([[-8, 5], [8, 5], [8, -5], [5, -8], [-5, -8], [-8, -5]], corner: 1.6) }
  sketch b on yz(-10) { p = polygon([[-7, 4.5], [7, 4.5], [7, -4.5], [4.5, -7], [-4.5, -7], [-7, -4.5]], corner: 1.5) }
  sketch c on yz(-20) { p = polygon([[-6, 4], [6, 4], [6, -4], [4, -6], [-4, -6], [-6, -4]], corner: 1.4) }
  duct = loft([a, b, c])
  hollow = shell(open: duct.start, wall: 1.0)
  sketch bore_sk on yz(-20) { q = circle(d: 3, center: [0, -1]) }
  bore = cut(bore_sk, both: true, depth: 3)
"#,
    )
    .unwrap();
    let b_duct = roundtrip_and_audit(&duct);
    let bb = measure::bbox(&b_duct);
    assert!((bb.min.x - (-20.0)).abs() < 1e-6);
    assert!((bb.max.x - 0.0).abs() < 1e-6);
}

#[test]
fn tilted_circular_sections_interpolate_smoothly_without_twist() {
    // Engineering extension (unconfirmed by public evidence): 4 circular sections along a 30-degree
    // planar bend of radius R = 40 mm in the XZ plane, with radii smoothly tapering from 5 to 3.5 mm.
    let mut body = String::new();
    let bend_r = 40.0_f64;
    let angles_deg = [0.0_f64, 10.0, 20.0, 30.0];
    let radii = [5.0_f64, 4.6, 4.1, 3.5];
    let mut expected = Vec::new();
    for (i, (&deg, &r)) in angles_deg.iter().zip(&radii).enumerate() {
        let th = deg.to_radians();
        let ox = bend_r * (1.0 - th.cos());
        let oz = bend_r * th.sin();
        let (nx, nz) = (th.sin(), th.cos());
        let (xx, xz) = (th.cos(), -th.sin());
        body.push_str(&format!(
            "  frame f{i} = place(origin: [{ox:.12}, 0, {oz:.12}], z: [{nx:.12}, 0, {nz:.12}], x: [{xx:.12}, 0, {xz:.12}])\n\
             \x20 sketch s{i} on f{i} {{ p = circle(r: {r}) }}\n"
        ));
        expected.push((Vec3::new(ox, 0.0, oz), Vec3::new(nx, 0.0, nz), r));
    }
    body.push_str("  elbow = loft([s0, s1, s2, s3])\n");

    let compiled = build_v2(&body).unwrap();
    let brep = roundtrip_and_audit(&compiled);
    let nurbs: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Nurbs(s) => Some(s.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(nurbs.len(), 3);

    // Every supplied tilted circle lies on the NURBS surface at its chord parameter.
    let mut acc = vec![0.0_f64; expected.len()];
    for i in 1..expected.len() {
        acc[i] = acc[i - 1] + expected[i].0.dist(expected[i - 1].0);
    }
    let total = *acc.last().unwrap();
    for surf in &nurbs {
        for (i, &(center, normal, r)) in expected.iter().enumerate() {
            let v = acc[i] / total;
            for k in 0..=8 {
                let p = surf.eval(k as f64 / 8.0, v);
                let rel = p - center;
                assert!(rel.dot(normal).abs() < 1e-10, "off tilted plane at {i}");
                assert!(
                    (rel.norm() - r).abs() < 1e-10,
                    "radius error on tilted circle {i}: {} vs {r}",
                    rel.norm()
                );
            }
        }
    }
}
