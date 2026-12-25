use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
fn build(shape: &str, edges: &str) -> Result<Brep, String> {
    let p = parse(&format!(
        "partdown 2 part \"Stop\" {{sketch plan on xy {{ outline={shape} }} body=extrude(plan,5) bevel=chamfer({edges},1)}}"
    ))?;
    let m = evaluate(&p, &Default::default())?;
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "test").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    Ok(b)
}
#[test]
fn local_sides() {
    let left = "body.side(outline.left)";
    let right = "body.side(outline.right)";
    for (shape, side) in [
        ("rect(20,14)", left),
        (
            "polygon([[-10,-7],[-10,7],[10,7],[10,-7]])",
            "body.side(outline.edge[0])",
        ),
        (
            "polygon([[-10,-7],[10,-7],[10,7],[-10,7]])",
            "body.side(outline.edge[3])",
        ),
    ] {
        for pair in [format!("body.end,{side}"), format!("{side},body.end")] {
            let b = build(shape, &format!("edges({pair})")).unwrap();
            assert!((measure::volume(&b) - 1393.).abs() < 1e-7);
            for (x, y) in [(10., 0.), (0., -7.), (0., 7.), (-9., 0.)] {
                assert!(measure::face_at(&b, Vec3::new(x, y, 5.)).unwrap().1 < LINEAR);
            }
        }
    }
    let b = build("rect(20,14)", &format!("edges(body.top,{left}+{right})")).unwrap();
    assert!((measure::volume(&b) - 1386.).abs() < 1e-7);
    for bad in ["body.side(other.left)", "body.side(outline.edge[9])"] {
        assert!(build("rect(20,14)", &format!("edges(body.top,{bad})")).is_err());
    }
}

#[test]
fn indexed_drilling_needs_a_frame() {
    let src = "partdown 2 part \"Flank\" { sketch s on xy { p=polygon([[0,0],[10,0],[10,8],[0,8]]) } plate=extrude(s,6) port=hole(plate.side(edge[1]),at:[0,0],d:2) }";
    let p = parse(src).unwrap();
    assert!(
        evaluate(&p, &Default::default())
            .unwrap_err()
            .contains("drilling frame")
    );
}
#[test]
fn scalloped_chamfer() {
    let src = "partdown 2 part \"Wheel\" { sketch s on xy { p=circle(r:16)-spin(circle(r:0.7,center:[16.3,0]),count:16) } wheel=extrude(s,6) trim=chamfer(edges(wheel.top,wheel.sides),0.8) }";
    let p = parse(src).unwrap();
    let m = evaluate(&p, &Default::default()).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "wheel").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    let pitch = std::f64::consts::TAU / 16.;
    for i in 0..16 {
        for (phase, r) in [(0., 15.6), (0.5, 16.)] {
            let a = (i as f64 + phase) * pitch;
            for (z, d) in [(0., 0.), (5.2, 0.), (5.6, 0.4), (6., 0.8)] {
                let p = Vec3::new((r - d) * a.cos(), (r - d) * a.sin(), z);
                assert!(measure::face_at(&b, p).unwrap().1 < LINEAR, "{p:?}");
            }
        }
    }
    assert!(
        evaluate(
            &parse(&src.replace(",0.8)", ",7)")).unwrap(),
            &Default::default()
        )
        .is_err()
    );
}
