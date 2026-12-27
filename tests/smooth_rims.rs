mod common;
use partup::{evaluate, evaluate_at, export_step, parse};
use springrep::{math::Vec3, measure, step, tol::LINEAR, topo::Brep};
fn read(body: &str) -> Brep {
    let part = parse(&format!("partdown 2 part \"Trial\" {{ {body} }}")).unwrap();
    let m = evaluate(&part, &Default::default()).unwrap();
    let data = export_step(&m).unwrap();
    let b = step::read_part(data.as_bytes(), "roundtrip").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(springrep::check::check(&b).is_empty());
    b
}
fn read_cut(stock_body: &str, tool_body: &str, tail_body: &str) -> Brep {
    let tmp = common::TempDir::new("smooth-rims");
    tmp.write(
        "lens.part",
        format!("partdown 2 part \"Lens\" {{ {tool_body} }}"),
    );
    let main_src = format!(
        "partdown 2 part \"Trial\" {{ {stock_body}\nstock = cut(import: \"lens.part\")\n{tail_body} }}"
    );
    let main_path = tmp.write("main.part", &main_src);
    let m = evaluate_at(&parse(&main_src).unwrap(), &Default::default(), &main_path).unwrap();
    let data = export_step(&m).unwrap();
    let b = step::read_part(data.as_bytes(), "roundtrip").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(springrep::check::check(&b).is_empty());
    b
}
fn build_err_cut(stock_body: &str, tool_body: &str, tail_body: &str) -> String {
    let tmp = common::TempDir::new("smooth-rims-err");
    tmp.write(
        "lens.part",
        format!("partdown 2 part \"Lens\" {{ {tool_body} }}"),
    );
    let main_src = format!(
        "partdown 2 part \"Trial\" {{ {stock_body}\nstock = cut(import: \"lens.part\")\n{tail_body} }}"
    );
    let main_path = tmp.write("main.part", &main_src);
    let part = parse(&main_src).unwrap();
    match evaluate_at(&part, &Default::default(), &main_path) {
        Err(e) => e.to_string(),
        Ok(m) => export_step(&m).unwrap_err().to_string(),
    }
}
#[test]
fn near_parallel_recess() {
    for theta in [1e-6_f64, -1e-5, 1e-4, 1e-3] {
        let b = read(&format!(
            "sketch a on xy {{ outer=ellipse(8,6) }}
    base=extrude(a,3)
    sketch b on place(origin:[0,0,4],z:[0,0,1],x:[{:.17},{:.17},0]) {{ cutter=ellipse(8,6) }}
    recess=cut(b,depth:3)",
            theta.cos(),
            theta.sin()
        ));
        // Scale the common axes to a unit disk. The relative map has singular
        // values s and 1/s with s - 1/s = |sin(theta)| (4/3 - 3/4).
        let expected = 12. * std::f64::consts::PI + 48. * (theta.sin().abs() * 7. / 24.).atan();
        assert!(
            (measure::volume(&b) - expected).abs() < 1e-7,
            "{theta} {}",
            measure::volume(&b)
        );
        assert!((measure::bbox(&b).max.z - 3.).abs() < LINEAR);
    }
    // Near-parallel recess followed by a disjoint bottom cut must not be bypassed by sweep batching.
    let theta = 1e-6_f64;
    let b_batched = read(&format!(
        "sketch a on xy {{ outer=ellipse(8,6) }}
    base=extrude(a,3)
    sketch b on place(origin:[0,0,4],z:[0,0,1],x:[{:.17},{:.17},0]) {{ cutter=ellipse(8,6) }}
    recess=cut(b,depth:3)
    sketch c on xy(0.5) {{ slot=rect(1,1) }}
    notch=cut(c,depth:0.5)",
        theta.cos(),
        theta.sin()
    ));
    let expected_batched =
        12. * std::f64::consts::PI + 48. * (theta.sin().abs() * 7. / 24.).atan() - 0.5;
    assert!(
        (measure::volume(&b_batched) - expected_batched).abs() < 1e-7,
        "{} vs {expected_batched}",
        measure::volume(&b_batched)
    );
    // Exact 180-degree rotated concentric cut stays on the analytic boolean path (no spurious recess).
    let b_180 = read(
        "sketch a on xy { outer=ellipse(8,6) }
    base=extrude(a,3)
    sketch b on place(origin:[0,0,4],z:[0,0,1],x:[-1,0,0]) { cutter=ellipse(8,6) }
    recess=cut(b,depth:3)",
    );
    assert!((measure::volume(&b_180) - 12. * std::f64::consts::PI).abs() < 1e-7);
}
#[test]
fn convex_pocket_normal_sections() {
    let b = read(
        "sketch plate on xy { outer=rect(22,18) }
 base=extrude(plate,7)
 sketch s on xy(7) {
    loop1=path([-5,0],spline([[-2,-2.5],[2,-2.5],[5,0]]),spline([[2,2.5],[-2,2.5],[-5,0]]))
 }
 well=cut(s,depth:3)
 soften=fillet(edges(near:[2,-2.5,7])+edges(near:[2,2.5,7]),0.6)",
    );
    for x in [-5_f64, 5.] {
        for dy in [0., 0.36, 0.6] {
            let expand = 0.6 - (0.36_f64 - dy * dy).sqrt();
            let p = Vec3::new(x + x.signum() * expand, 0., 6.4 + dy);
            assert!(measure::face_at(&b, p).unwrap().1 < LINEAR);
        }
    }
    // Normals agree on both sides of each shared curved patch boundary.
    let mut joins = 0;
    for id in b.edge_ids() {
        // A collapsed pole bounds a single toroidal patch.
        if b.edge(id).is_degenerate() {
            assert_eq!(b.edge_uses(id).len(), 1);
            continue;
        }
        let &[a, c] = b.edge_uses(id) else { panic!() };
        let f = &b.face(b.coedge_face(a)).surface;
        let g = &b.face(b.coedge_face(c)).surface;
        use springrep::geom::Surface::{Nurbs, Torus};
        if !matches!((f, g), (Nurbs(_), Torus(_)) | (Torus(_), Nurbs(_))) {
            continue;
        }
        joins += 1;
        let e = b.edge(id);
        for t in [0.25, 0.5, 0.75] {
            let p = e
                .curve
                .as_ref()
                .unwrap()
                .eval(e.range.0 * (1. - t) + e.range.1 * t);
            let normal = |s: &springrep::geom::Surface| {
                let uv = s.project(p);
                s.normal(uv.x, uv.y)
            };
            assert!(normal(f).cross(normal(g)).norm() < LINEAR);
        }
    }
    assert_eq!(joins, 4);
}

#[test]
fn parabolic_pocket_mitered_fillet() {
    let b = read_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-4) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)",
    );
    // Exact independent integral: 2560 - 3*A(0) - int_0^(pi/2) A(1-cos t) cos t dt = 2421.400284730 mm^3.
    let expected = 2421.400284730_f64;
    let vol = measure::volume(&b);
    assert!(
        (vol - expected).abs() < 1e-5,
        "got {vol:.9}, expected {expected:.9}"
    );
    assert_eq!(b.face_ids().count(), 11);
    // Confirm this is a sharp miter between two NURBS fillet faces, with no toroidal corner patches.
    assert!(
        b.face_ids()
            .all(|fid| !matches!(b.face(fid).surface, springrep::geom::Surface::Torus(_)))
    );
    let mut miter_creases = 0;
    for id in b.edge_ids() {
        let &[a, c] = b.edge_uses(id) else {
            panic!("non-manifold edge");
        };
        let fa = b.face(b.coedge_face(a));
        let fc = b.face(b.coedge_face(c));
        let is_round = |f: &springrep::topo::Face| {
            f.names
                .iter()
                .any(|n| n.feature == "finish" && n.face == "round")
        };
        if is_round(fa) && is_round(fc) {
            miter_creases += 1;
            let e = b.edge(id);
            let curve = e.curve.as_ref().unwrap();
            let mid = curve.eval(0.5 * (e.range.0 + e.range.1));
            assert!(mid.y.abs() < 1e-6, "miter crease off y=0: {mid:?}");
            assert!(
                mid.x.abs() > 5.0,
                "miter crease did not extend past tip: {mid:?}"
            );
            let uva = fa.surface.project(mid);
            let uvc = fc.surface.project(mid);
            let na = fa.surface.normal(uva.x, uva.y);
            let nc = fc.surface.normal(uvc.x, uvc.y);
            assert!(na.cross(nc).norm() > 0.5, "miter crease is not sharp");
        }
    }
    assert_eq!(miter_creases, 2);
}

#[test]
fn parabolic_pocket_mitered_fillet_from_intersection() {
    let b = read_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch s1 on xy(-4) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), line([-5, -4]), line([5, -4]))
         }
         sketch s2 on xy(1) {
           outline = path([-5, 0], spline([[0, -2.5], [5, 0]]), line([5, 4]), line([-5, 4]))
         }
         a = extrude(s1, 5)
         lens = cut(s2, depth: 5, outside: true)",
        "finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)",
    );
    let expected = 2421.400284730_f64;
    let vol = measure::volume(&b);
    assert!(
        (vol - expected).abs() < 1e-5,
        "got {vol:.9}, expected {expected:.9}"
    );
}

#[test]
fn mitered_pocket_fillet_through_hole() {
    let b_through = read_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-9) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 10)",
        "finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)",
    );
    // Through-pocket removes the extra 4 mm of lens (4 * 100/3 mm^3) vs blind depth 4.
    let expected_through = 2421.400284730 - 4. * (100. / 3.);
    assert!(
        (measure::volume(&b_through) - expected_through).abs() < 1e-5,
        "through volume = {}, expected = {expected_through}",
        measure::volume(&b_through)
    );
}

#[test]
fn mitered_pocket_fillet_xz_plane() {
    let b_xz = read_cut(
        "sketch plate on xz(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xz(-4) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [0, 0, 2.5]) + edges(near: [0, 0, -2.5]), 1)",
    );
    assert!(
        (measure::volume(&b_xz) - 2421.400284730).abs() < 1e-5,
        "xz volume = {}",
        measure::volume(&b_xz)
    );
}

#[test]
fn mitered_pocket_fillet_multi_span_spline() {
    let stock = "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)";
    let tool = "sketch plan on xy(-4) {
           outline = path(
             [5, 0],
             spline([[2.5, 1.875], [0, 2.5], [-2.5, 1.875], [-5, 0]]),
             spline([[-2.5, -1.875], [0, -2.5], [2.5, -1.875], [5, 0]])
           )
         }
         lens = extrude(plan, 5)";
    let v_stock = measure::volume(&read_cut(stock, tool, ""));
    let b_multi = read_cut(
        stock,
        tool,
        "finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)",
    );
    let removed = v_stock - measure::volume(&b_multi);
    assert!(
        removed > 4.5 && removed < 6.0,
        "unexpected removed fillet volume: {removed}"
    );
    assert!(b_multi.face_ids().all(|fid| !matches!(
        b_multi.face(fid).surface,
        springrep::geom::Surface::Torus(_)
    )));
}

#[test]
fn mitered_pocket_fillet_rejects_excessive_depth_or_clearance() {
    // Radius exceeds blind pocket depth (depth 1.0, r 1.2).
    let err = build_err_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-1) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 2)",
        "finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1.2)",
    );
    assert!(
        err.contains("exceeds") || err.contains("depth"),
        "unexpected error: {err}"
    );

    // Radius exceeds outer plate clearance (plate width 11, tips at ±5, miter extends past ±5.5).
    let err = build_err_cut(
        "sketch plate on xy(-8) { border = rect(11, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-4) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)",
    );
    assert!(
        err.contains("clearance") || err.contains("exceeds"),
        "unexpected error: {err}"
    );

    // Small sibling hole completely swallowed inside the expanded fillet lip must be rejected.
    let err = build_err_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-4) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "pin = hole(block.top, at: [0, 3.0], d: 0.4)
         finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)",
    );
    assert!(
        err.contains("clearance"),
        "expected clearance error for swallowed sibling hole, got: {err}"
    );
}

#[test]
fn mitered_pocket_fillet_underside_oblique_and_downstream_op() {
    // 1. Underside (-Z) pocket on xy(-8) face (reversed == true on planar face).
    let b_under = read_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-9) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [0, 2.5, -8]) + edges(near: [0, -2.5, -8]), 1)",
    );
    assert!(
        (measure::volume(&b_under) - 2421.400284730).abs() < 1e-5,
        "underside volume = {}",
        measure::volume(&b_under)
    );

    // 2. Oblique placed pocket (tilted frame).
    let b_oblique = read_cut(
        "sketch plate on place(origin: [0, 0, 0], z: [0, 3, 4], x: [1, 0, 0]) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on place(origin: [0, 2.4, 3.2], z: [0, 3, 4], x: [1, 0, 0]) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [0, 2.8, 7.9]) + edges(near: [0, 6.8, 4.9]), 1)",
    );
    assert!(
        (measure::volume(&b_oblique) - 2421.400284730).abs() < 1e-5,
        "oblique volume = {}",
        measure::volume(&b_oblique)
    );

    // 3. Non-terminal mitered fillet followed by a clear sibling hole + preserved hole on top face.
    let b_chain = read_cut(
        "sketch plate on xy(-8) { border = rect(20, 16) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-4) {
           outline = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
         }
         lens = extrude(plan, 5)",
        "existing = hole(block.top, at: [8, 6], d: 2)
         finish = fillet(edges(near: [0, 2.5, 0]) + edges(near: [0, -2.5, 0]), 1)
         after = hole(block.top, at: [-8, -6], d: 2)",
    );
    let expected_chain = 2421.400284730 - 2. * std::f64::consts::PI * 8.;
    assert!(
        (measure::volume(&b_chain) - expected_chain).abs() < 1e-4,
        "chained volume = {}, expected = {expected_chain}",
        measure::volume(&b_chain)
    );
}

#[test]
fn mitered_pocket_fillet_large_circular_plate_and_asymmetric_cubic() {
    // 1. Large R=100 circular outer plate with pocket rim only 0.2 mm inside the circle;
    //    adaptive curve sampling must not falsely reject due to chord sagitta.
    let b_circ = read_cut(
        "sketch plate on xy(-8) { border = circle(d: 200) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-4) {
           outline = path([5, 96.2], spline([[0, 98.7], [-5, 96.2]]), spline([[0, 93.7], [5, 96.2]]))
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [0, 98.7, 0]) + edges(near: [0, 93.7, 0]), 1)",
    );
    let expected_circ = std::f64::consts::PI * 100. * 100. * 8. - (2560. - 2421.400284730);
    assert!(
        (measure::volume(&b_circ) - expected_circ).abs() < 1e-4,
        "circular plate volume = {}, expected = {expected_circ}",
        measure::volume(&b_circ)
    );

    // 2. Asymmetric cubic walls (unequal heights/curvatures, non-zero jerk).
    let b_asym = read_cut(
        "sketch plate on xy(-8) { border = rect(24, 20) }
         block = extrude(plate, 8)",
        "sketch plan on xy(-4) {
           outline = path(
             [5, 0],
             spline([[1.5, 2.6], [-2, 2.4], [-5, 0]]),
             spline([[-1, -1.8], [5, 0]])
           )
         }
         lens = extrude(plan, 5)",
        "finish = fillet(edges(near: [1.5, 2.6, 0]) + edges(near: [-1, -1.8, 0]), 0.8)",
    );
    assert_eq!(b_asym.face_ids().count(), 11);
    assert!(
        b_asym
            .face_ids()
            .all(|fid| !matches!(b_asym.face(fid).surface, springrep::geom::Surface::Torus(_)))
    );
}

#[test]
fn incremental_cache_isolates_non_terminal_miter_from_terminal_lens() {
    let base = "partdown 2 part \"CacheScope\" {
      sketch plate on xy { outer = rect(22, 18) }
      base = extrude(plate, 7)
      sketch s on xy(7) {
        loop1 = path([-5, 0], spline([[-2, -2.5], [2, -2.5], [5, 0]]), spline([[2, 2.5], [-2, 2.5], [-5, 0]]))
      }
      well = cut(s, depth: 3)
      soften = fillet(edges(near: [2, -2.5, 7]) + edges(near: [2, 2.5, 7]), 0.6)";
    let with_trailing = format!("{base}\n  pin = hole(base.top, at: [8, 6], d: 2)\n}}");
    let terminal_only = format!("{base}\n}}");

    let mut cache = partup::IncrementalCache::new();
    let p1 = parse(&with_trailing).unwrap();
    let c1 = cache.compile(&p1, &Default::default()).unwrap();
    assert!(c1.model().try_measurements().unwrap().volume > 0.);

    // Removing the trailing bore must match a fresh terminal build (lens::finish toroidal patches),
    // not reuse the non-terminal miter::finish checkpoint.
    let p2 = parse(&terminal_only).unwrap();
    let c2_cached = cache.compile(&p2, &Default::default()).unwrap();
    let c2_fresh = partup::compile(&p2, &Default::default()).unwrap();
    let b_cached = step::read_part(c2_cached.export_step().unwrap().as_bytes(), "cached").unwrap();
    let b_fresh = step::read_part(c2_fresh.export_step().unwrap().as_bytes(), "fresh").unwrap();
    assert!(
        (measure::volume(&b_cached) - measure::volume(&b_fresh)).abs() < 1e-7,
        "cached {} != fresh {}",
        measure::volume(&b_cached),
        measure::volume(&b_fresh)
    );
    assert_eq!(b_cached.face_ids().count(), b_fresh.face_ids().count());
}
