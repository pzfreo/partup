use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
use std::{collections::BTreeMap, f64::consts::PI};
fn solid(body: &str, overrides: BTreeMap<String, f64>, count: usize, volume: f64) -> Brep {
    let part = parse(&format!("partdown 2 part \"Probe\" {{ {body} }}")).unwrap();
    let m = evaluate(&part, &overrides).unwrap();
    let out = export_step(&m).unwrap();
    let b = step::read_part(out.as_bytes(), "probe").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), count);
    assert!(
        (measure::volume(&b) - volume).abs() < 1e-7,
        "{} vs {volume}",
        measure::volume(&b)
    );
    b
}
fn rejected(body: &str) {
    let part = parse(&format!("partdown 2 part \"Probe\" {{ {body} }}")).unwrap();
    assert!(evaluate(&part, &Default::default()).is_err(), "{body}");
}
#[test]
fn recessed_drilling() {
    for (outline, area, removed) in [
        ("rect(16,20)", 320., 13.),
        (
            "polygon([[-8,-10],[8,-10],[8,0],[-6,0],[-6,7],[8,7],[8,10],[-8,10]])",
            222.,
            6.,
        ),
    ] {
        let b = solid(
            &format!(
                "sketch plan on xy {{ p={outline} }} stock=extrude(plan,8)
 frame drill=place(origin:[0,0,4],z:[0,1,0],x:[1,0,0])
 bore=hole(drill,at:[0,0],d:2,depth:3)"
            ),
            Default::default(),
            1,
            area * 8. - PI * removed,
        );
        assert!(measure::face_at(&b, Vec3::new(0., -3., 4.)).unwrap().1 < LINEAR);
    }
}
#[test]
fn circular_caps() {
    // At each end the two triangular sections have opposite centroid offsets.
    solid(
        "sketch s on xy { ann=circle(r:9)-circle(r:4) } base=extrude(s,7)
 bevel=chamfer(edges(base.top+base.bottom,circular),0.5)",
        Default::default(),
        1,
        PI * (65. * 7. - 2. * 13. * 0.25),
    );
}
#[test]
fn nearest_integer() {
    let src = "let h=round(11/4)-round(-1.7) sketch s on xy { p=circle(r:1) } base=extrude(s,h)";
    solid(src, Default::default(), 1, 5. * PI);
    for v in ["1.5", "-2.5", "2mm", "3deg"] {
        rejected(&src.replace("11/4", v));
    }
}
#[test]
fn gradient() {
    let src = "param w:length=10 let rise=3 let m=rise/(w-1)
 sketch s on xy { p=polygon([[0,0],[w,0],[w,m*w+w]]) } stock=extrude(s,2)";
    for w in [10., 16.] {
        solid(
            src,
            BTreeMap::from([("w".into(), w)]),
            1,
            w * w * (1. + 3. / (w - 1.)),
        );
    }
    rejected(&src.replace("m*w+w", "w+1deg"));
}
#[test]
fn pitch() {
    let src = "param span:length=60 let n=span/20 sketch s on xy { p=repeat(circle(d:4),at:row(from:[0,0],to:[span,0],count:n)) } base=extrude(s,5)";
    let b = solid(src, Default::default(), 3, 60. * PI);
    for x in [0., 30., 60.] {
        assert!(measure::face_at(&b, Vec3::new(x, 2., 2.)).unwrap().1 < LINEAR);
    }
    for v in ["span/21", "span/(-20)", "span", "span/2deg", "span*2", "0"] {
        rejected(&src.replace("span/20", v));
    }
}
