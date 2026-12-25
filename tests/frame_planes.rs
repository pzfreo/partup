use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;
fn model(src: &str) -> Result<Model, String> {
    let p = parse(&format!("partdown 2 part \"Trial\" {{ {src} }}"))?;
    evaluate(&p, &Default::default())
}
fn verify(m: &Model, vol: f64) {
    let data = export_step(m).unwrap();
    let b = springrep::step::read_part(data.as_bytes(), "verify").unwrap();
    assert!(springrep::check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    let actual = springrep::measure::volume(&b);
    assert!((actual - vol).abs() < 1e-7, "{actual} vs {vol}");
}
#[test]
fn parallel_loft() {
    for (normal, end) in [("[0,0,1]", "[2,3,14]"), ("[0,-0.6,0.8]", "[2,-3,12]")] {
        let src = format!(
            "sketch a on place(origin:[2,3,4],z:{normal},x:[1,0,0]) {{ p=circle(r:6) }}
 sketch b on place(origin:{end},z:{normal},x:[1,0,0]) {{ p=circle(r:3) }}
 stock=loft([a,b])"
        );
        verify(&model(&src).unwrap(), 10. * PI * (36. + 18. + 9.) / 3.);
        assert!(model(&src.replacen(normal, "[0,1,0]", 1)).is_err());
    }
}
#[test]
fn split_support() {
    for x in [0, 8] {
        let m = model(&format!(
            "sketch base on xy {{ p=rect(32,16) }} plate=extrude(base,5)
 sketch studs on plate.end {{ p=repeat(circle(r:2),at:[[-8,0],[8,0]]) }} pins=extrude(studs,4)
 frame ref1=place(pins.end,at:[{x},0])"
        ))
        .unwrap();
        assert_eq!(m.frames["ref1"].origin, [x as f64, 0., 9.]);
        assert_eq!(m.frames["ref1"].z, [0., 0., 1.]);
        assert!(m.topology.face("pins.top").is_err());
        verify(&m, 2560. + 32. * PI);
    }
}

#[test]
fn indexed_centres() {
    let src = "partdown 2 part \"Size\" {param n:count=0 sketch s on xy { p=circle(r:[2,3][n],center:[[2,3],[-4,6]][n]) } stock=extrude(s,5)}";
    let p = parse(src).unwrap();
    for (n, x, y, r) in [(0., 2., 3., 2.), (1., -4., 6., 3.)] {
        let m = evaluate(&p, &std::collections::BTreeMap::from([("n".into(), n)])).unwrap();
        verify(&m, 5. * PI * r * r);
        let b =
            springrep::step::read_part(export_step(&m).unwrap().as_bytes(), "position").unwrap();
        let bb = springrep::measure::bbox(&b);
        assert!((bb.min.x - x + r).abs() < 1e-7 && (bb.max.y - y - r).abs() < 1e-7);
    }
    for n in [-1., 0.5, 2.] {
        assert!(evaluate(&p, &std::collections::BTreeMap::from([("n".into(), n)])).is_err());
    }
}
#[test]
fn sibling_coordinate() {
    use std::fs;
    let root = std::env::temp_dir().join(format!("partup-axis-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let src = r#"partdown 2 part "Entry" {use guide=part("guide.part") let h=guide.high[0]+1.2 sketch s on xy { p=rect(2,4) } stock=extrude(s,-h)}"#;
    let path = root.join("entry.part");
    fs::write(&path, src).unwrap();
    let sibling = root.join("guide.part");
    fs::write(&sibling,r#"partdown 2 part "Guide" {let high=[-32,-13.5] sketch s on xy { p=rect(1,1) } b=extrude(s,1)}"#).unwrap();
    let load = |s: &str| partup::evaluate_at(&parse(s).unwrap(), &Default::default(), &path);
    verify(&load(src).unwrap(), 8. * 30.8);
    for field in ["high[2]", "absent[0]"] {
        assert!(load(&src.replace("high[0]", field)).is_err());
    }
    fs::write(&sibling, src.replace("guide.part", "entry.part")).unwrap();
    assert!(load(src).unwrap_err().contains("cyclic"));
    fs::remove_dir_all(root).unwrap();
}
