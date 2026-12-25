use partup::{Model, evaluate, parse};
use std::f64::consts::PI;
fn mixed(a: &str, b: &str, round: f64, detail: f64) -> Result<Model, String> {
    let src = format!(
        "partdown 2 part \"Twin posts\" {{body=sculpt([slab(rect(10,6),2,on:xy,round:{round}),{a},{b}],blend:0,detail:{detail})}}"
    );
    evaluate(&parse(&src)?, &Default::default())
}
#[test]
fn twin_posts() {
    let a = "limb([[-2,0,-2],[-2,0,2]],d:[2,2])";
    let b = "limb([[2,0,2],[2,0,-2]],d:[2,2])";
    // Each capsule exposes two unit cylinders and two hemispheres.
    // In each rounded end the area is (10-2t)(6-2t), where
    // t = r - sqrt(r²-z²). Integrate both ends including the corners.
    for r in [0., 0.5] {
        let expected = 120. - (4. - PI) * 16. * r * r
            + 8. * (5. / 3. - PI / 2.) * r * r * r
            + 2. * PI * (2. + 4. / 3.);
        let m = mixed(a, b, r, 0.15).unwrap().measurements();
        assert_eq!(m.solids, 1);
        assert!(
            (m.volume / expected - 1.).abs() < 0.01,
            "{} vs {expected}",
            m.volume
        );
        assert!(
            m.centroid.into_iter().all(|v| v.abs() < 0.01),
            "{:?}",
            m.centroid
        );
        let swapped = mixed(b, a, r, 0.15).unwrap().measurements();
        assert_eq!(m.volume, swapped.volume);
    }
    assert!(mixed(a, b, 1.1, 0.2).is_err());
    assert!(mixed(a, b, -0.5, 0.2).is_err());
    assert!(mixed(a, b, 0., 0.0001).is_err());
}
