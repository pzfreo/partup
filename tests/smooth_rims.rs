use partup::{evaluate, export_step, parse};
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
