use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
fn read(body: &str) -> partup::Result<Brep> {
    let p = parse(&format!("partdown 2 part \"Path\" {{ {body} }}"))?;
    let m = evaluate(&p, &Default::default())?;
    let out = export_step(&m).unwrap();
    let b = step::read_part(out.as_bytes(), "roundtrip").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    Ok(b)
}
#[test]
fn sharp_stops() {
    for (op, loss) in [("chamfer", 2.), ("fillet", 4. - std::f64::consts::PI)] {
        let src = format!(
            "sketch s on xy {{ p=rect(20,16) }} block=extrude(s,7)
 trim={op}(edges(near:[10,8,3]),2,run_on:false)"
        );
        let b = read(&src).unwrap();
        assert!((measure::volume(&b) - (320. - loss) * 7.).abs() < 1e-7);
        for (x, y) in [(-10., 8.), (-10., -8.), (10., -8.)] {
            assert!(measure::face_at(&b, Vec3::new(x, y, 3.)).unwrap().1 < LINEAR);
        }
        assert!(read(&src.replace("false", "true")).is_err());
    }
}
#[test]
fn straight_stations() {
    let src =
        "sketch s on xy { p=path([0,0],line([12,0]),spline([[12,1],[12,4],[12,7]]),line([0,7]))
 window=rect(10,12,center:[10,3]) region=p & window } block=extrude(s,2)";
    let b = read(src).unwrap();
    assert!((measure::volume(&b) - 98.).abs() < 1e-7);
    // Curved spline in a 2D Boolean now preserves the outward bulge instead of failing or flattening to a line (#244).
    let curved = read(&src.replace("[12,4]", "[13,4]")).unwrap();
    assert!(
        measure::volume(&curved) > 104.0,
        "expected curved spline bulge > 104 mm³, got {}",
        measure::volume(&curved)
    );
    // Collinear fold-back self-intersection must remain rejected.
    assert!(read(&src.replace("[12,4]", "[12,0.5]")).is_err());
}
#[test]
fn endpoint_directions() {
    let mut reference = None;
    for (path, flag) in [
        (
            "[0,0],line([0,2]),spline([[2,3],[4,4]],smooth:end),line([8,4]),line([8,0])",
            "end",
        ),
        (
            "[8,0],line([8,4]),line([4,4]),spline([[2,3],[0,2]],smooth:start),line([0,0])",
            "start",
        ),
        (
            "[0,0],line([0,2]),spline([[2,3],[4,4]],smooth:both),line([8,4]),line([8,0])",
            "both",
        ),
    ] {
        let src = format!("sketch s on xy {{p=path({path})}} block=extrude(s,2)");
        let b = read(&src).unwrap();
        let tangent = |p: Vec3, d: Vec3| {
            b.edge_ids().any(|id| {
                let e = b.edge(id);
                let Some(c) = &e.curve else { return false };
                let (p0, p1) = (c.eval(e.range.0), c.eval(e.range.1));
                if p0.dist(p1) < 4.4 || p0.dist(p1) > 4.5 {
                    return false;
                }
                [e.range.0, e.range.1].iter().any(|&t| {
                    c.eval(t).dist(p) < LINEAR && c.d1(t).1.unit().unwrap().cross(d).norm() < 1e-8
                })
            })
        };
        assert!(tangent(Vec3::new(4., 4., 0.), Vec3::new(1., 0., 0.)));
        if flag == "both" {
            assert!(tangent(Vec3::new(0., 2., 0.), Vec3::new(0., 1., 0.)));
        } else {
            let vol = measure::volume(&b);
            assert!((vol - *reference.get_or_insert(vol)).abs() < 1e-7);
            let default = read(&src.replace(&format!(",smooth:{flag}"), "")).unwrap();
            assert!((measure::volume(&default) - 56.).abs() < 1e-7);
        }
    }
}
