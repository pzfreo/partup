use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
fn linked(a: &str, b: &str, op: &str) -> Brep {
    let src = format!(
        "partdown 2 part \"Crossing\" {{
 sketch x1 on {a} {{ p=circle(r:2.9,center:[9.5,0]) }}
 ring1=revolve(x1,axis:y)
 sketch x2 on place(origin:[14.4,0,0],{b}) {{ p=circle(r:2.9,center:[9.5,0]) }}
 ring2=revolve(x2,axis:y)
 trim={op}(edges(near:[7.2,2.1,2.1]),1)
 }}"
    );
    let p = parse(&src).unwrap();
    let m = evaluate(&p, &Default::default()).unwrap();
    let out = export_step(&m).unwrap();
    let b = step::read_part(out.as_bytes(), "link").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    b
}
fn compare(a: &Brep, b: &Brep) {
    assert!((measure::volume(a) - measure::volume(b)).abs() < 1e-7);
    for (s, t) in [(a, b), (b, a)] {
        for e in s.edge_ids() {
            let edge = s.edge(e);
            let Some(c) = &edge.curve else { continue };
            for u in [0., 0.25, 0.5, 0.75] {
                let p = c.eval(edge.range.0 * (1. - u) + edge.range.1 * u);
                if (p.x - 7.2).abs() < 2. && p.y > 0. && p.z > 0. {
                    let dist = measure::edge_at(t, p).unwrap().1;
                    assert!(dist < LINEAR, "{p:?} {dist}");
                }
            }
        }
    }
}
const FRONT: &str = "z:[0,0,1],x:[1,0,0]";
#[test]
fn chamfer() {
    let a = linked("xz(0)", FRONT, "chamfer");
    let b = linked("xz(0)", "z:[0,0,-1],x:[-1,0,0]", "chamfer");
    compare(&a, &b);
}
#[test]
fn fillet() {
    let a = linked("place(origin:[0,0,0],z:[1,0,0],x:[0,1,0])", FRONT, "fillet");
    let b = linked(
        "place(origin:[0,0,0],z:[-1,0,0],x:[0,-1,0])",
        FRONT,
        "fillet",
    );
    compare(&a, &b);
    // A unit ball touching both radius 2.9 tubes externally has
    // centre on both radius 3.9 offsets. Solve along the symmetry line.
    let (mut lo, mut hi) = (2.1_f64, 4.);
    for _ in 0..64 {
        let t = (lo + hi) / 2.;
        if (7.2_f64.hypot(t) - 9.5).hypot(t) < 3.9 {
            lo = t;
        } else {
            hi = t;
        }
    }
    let c = Vec3::new(7.2, lo, lo);
    let q = Vec3::new(7.2, lo, 0.).unit().unwrap() * 9.5;
    let contact = c - (c - q) / 3.9;
    for p in [contact, Vec3::new(14.4 - contact.x, contact.z, contact.y)] {
        let dist = measure::edge_at(&a, p).unwrap().1;
        assert!(dist < LINEAR, "{p:?} {dist}");
    }
}
