mod common;
use common::{assert_close, verify_step_volume};
use springrep::{
    geom::{Curve, Surface},
    measure,
    topo::Brep,
};
use std::f64::consts::PI;

fn example(guide: &str, name: &str, volume: f64) -> Brep {
    let source = guide
        .split_once(&format!("**`{name}.part`**"))
        .unwrap()
        .1
        .split_once("```text")
        .unwrap()
        .1
        .split_once("```")
        .unwrap()
        .0;
    let model = partup::evaluate(&partup::parse(source).unwrap(), &Default::default()).unwrap();
    let b = verify_step_volume(&model, volume, 1e-7);
    assert_eq!(b.solid_ids().count(), 1);
    b
}

#[test]
fn arch_between_lines() {
    // Centre the four parameters at zero. Symmetry gives an odd cubic
    // about x=9.625 and an even quadratic for y. Substitution at u=1.5
    // and 3.5 fixes both polynomials. Integrate (2+y) dx over the arch.
    let h = 3.5_f64;
    let area =
        2. * (5.675 * 3.975 * h - (5.675 + 3.975) * 0.3 * h.powi(3) / 3. + 0.09 * h.powi(5) / 5.);
    let b = example(
        include_str!("../docs/guide/partdown-2/reference/paths.md"),
        "arch",
        3. * area,
    );
    let mut caps = [false; 2];
    for id in b.edge_ids() {
        let e = b.edge(id);
        let Some(c @ (Curve::BSpline(_) | Curve::Nurbs(_))) = &e.curve else {
            continue;
        };
        let (mut a, mut z) = e.range;
        if c.d1(a).0.x > c.d1(z).0.x {
            std::mem::swap(&mut a, &mut z);
        }
        let start = c.d1(a).0;
        let cap = usize::from(start.z > 1.5);
        for t in [0., 1., 2., 3., 3.5, 4., 5., 6., 7.] {
            let u = t - h;
            let p = c.d1(a + (z - a) * t / 7.).0;
            assert_close(p.x, 9.625 + 3.975 * u - 0.1 * u.powi(3), 1e-7);
            assert_close(p.y, 3.675 - 0.3 * u * u, 1e-7);
            assert_close(p.z, 3. * cap as f64, 1e-7);
        }
        caps[cap] = true;
    }
    assert_eq!(caps, [true, true]);
}

#[test]
fn signed_offsets_preserve_centres_and_height() {
    // Stadium = 10 x 8 plus a disk. Inset L = two disjoint rectangles
    // plus the part of a unit square outside a quarter disk.
    for (name, area, radius, centres) in [
        ("round_ends", 80. + 16. * PI, 4., &[[0., 0.], [10., 0.]][..]),
        (
            "inside_elbow",
            12. * 4. + 4. * 6. + 1. - PI / 4.,
            1.,
            &[[6., 6.]][..],
        ),
    ] {
        let b = example(
            include_str!("../docs/guide/partdown-2/reference/profiles.md"),
            name,
            5. * area,
        );
        let bb = measure::bbox(&b);
        assert_close(bb.min.z, 2., 1e-7);
        assert_close(bb.max.z, 7., 1e-7);
        let mut seen = vec![false; centres.len()];
        for id in b.face_ids() {
            if let Surface::Cylinder(c) = &b.face(id).surface {
                assert_close(c.radius, radius, 1e-7);
                assert_close(c.frame.z.z.abs(), 1., 1e-7);
                let o = c.frame.origin;
                let i = centres
                    .iter()
                    .position(|[x, y]| (o.x - x).hypot(o.y - y) < 1e-7)
                    .unwrap();
                seen[i] = true;
            }
        }
        assert!(seen.iter().all(|&v| v));
    }
}
