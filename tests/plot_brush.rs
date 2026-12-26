mod common;
use partup::{Model, evaluate, parse};
fn compile(body: &str) -> partup::Result<Model> {
    let p = parse(&format!("partdown 2 part \"Grid\" {{ {body} }}"))?;
    evaluate(&p, &Default::default())
}
#[test]
fn row_scope() {
    let src = "let v=80 let u=20 let rows=plot(v,from:0,to:1,count:3,at:plot(u,from:0,to:1,count:4,at:[12*u,6*v,5*u])) sheet=skin(rows,thick:(v+u)/50)";
    let m = compile(src).unwrap();
    let props = m.measurements();
    // Length of the rising direction is 13, transverse width is 6.
    let brep = common::verify_step_volume(&m, 156., 1e-7);
    assert_eq!(brep.solid_ids().count(), 1);
    for (a, b) in props.centroid.into_iter().zip([6., 3., 2.5]) {
        assert!((a - b).abs() < 1e-7);
    }
    for bad in ["count:4+2*v", "count:1", "count:8192"] {
        assert!(compile(&src.replace("count:4", bad)).is_err());
    }
    assert!(compile(&src.replace("12*u,6*v,5*u", "12*u,0,5*u")).is_err());
}
#[test]
fn brush_size() {
    let src = "param dia:length=6 body=sculpt([ball([0,0,0],d:dia)],blend:0,detail:0.4)";
    let v = compile(src).unwrap().measurements().volume;
    for size in ["6", "[6,6,6]", "dia*1"] {
        let b = compile(&src.replace("d:dia", &format!("d:{size}"))).unwrap();
        assert_eq!(b.measurements().volume, v);
    }
    let vec = compile(&src.replace("param dia:length=6", "let dia=[6,6,6]")).unwrap();
    assert_eq!(vec.measurements().volume, v);
    assert!(compile(&src.replace("length", "angle")).is_err());
    assert!(compile(&src.replace("=6", "=0")).is_err());
}

#[test]
fn select_points_by_index() {
    let body = "let p=[[-6,0],[0,7],[4,2]] sketch s on xy { disks=repeat(circle(r:1),at:[p[2],p[0]]) } stock=extrude(s,2)";
    let model = compile(body).unwrap();
    let m = model.measurements();
    assert_eq!(m.solids, 2);
    let brep = common::verify_step_volume(&model, 4. * std::f64::consts::PI, 1e-7);
    assert_eq!(brep.solid_ids().count(), 2);
    for (a, b) in m.centroid.into_iter().zip([-1., 1., 1.]) {
        assert!((a - b).abs() < 1e-7);
    }
    assert!(compile(&body.replace("p[2]", "p[3]")).is_err());
}
