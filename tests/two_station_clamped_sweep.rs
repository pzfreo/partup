mod common;
use partup::{evaluate, parse};

fn model(version: u8, profile: &str, along: &str) -> partup::Result<partup::Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Short rail\" {{ sketch s on xy {{ p={profile} }} body=sweep(s,along:{along}) }}"
        ))?,
        &Default::default(),
    )
}

fn two_station_length() -> f64 {
    // P=(0,0,0), Q=(3,0,4), D=Q-P, N=(0,0,5).
    // C(t)=P+Nt+(D-N)(3t²/2-t³/2); C'(0)=N, C''(1)=0.
    // Composite Simpson integration of ||C'(t)|| with 10000
    // subintervals. Positive transverse scale and normal motion.
    let n = 10000;
    let speed = |t: f64| {
        let a = 3. * t - 1.5 * t * t;
        (3. * a).hypot(5. - a)
    };
    let sum = speed(0.)
        + speed(1.)
        + (1..n)
            .map(|i| (if i % 2 == 0 { 2. } else { 4. }) * speed(i as f64 / n as f64))
            .sum::<f64>();
    sum / (3. * n as f64)
}

#[test]
fn centered_rectangle_two_station_spline_has_clamped_normal_start() {
    let expected = 0.2 * two_station_length();
    for version in [2, 3] {
        for text in [
            "spline([[0,0,0],[3,0,4]])",
            "spline([[0,0,0],[-3,0,4]])",
            "spline([[0,0,0],[3,0,-4]])",
        ] {
            let m = model(version, "rect(0.5,0.4)", text).unwrap();
            let b = common::verify_step_volume(&m, expected, 0.002);
            assert_eq!(b.solid_ids().count(), 1);
        }
    }
}

#[test]
fn aligned_and_linear_paths_keep_their_existing_law() {
    for version in [2, 3] {
        let aligned = model(version, "rect(0.5,0.4)", "spline([[0,0,0],[0,0,5]])").unwrap();
        common::verify_step_volume(&aligned, 1., 1e-7);
        let straight = model(version, "rect(0.5,0.4)", "[[0,0,0],[0,0,5]]").unwrap();
        common::verify_step_volume(&straight, 1., 1e-7);
        assert!(model(version, "rect(0.5,0.4)", "[[0,0,0],[3,0,4]]").is_err());
        let circle = model(version, "circle(r:0.3)", "spline([[0,0,0],[3,0,4]])").unwrap();
        common::verify_step_volume(&circle, 4. * std::f64::consts::PI * 0.09, 1e-7);
        assert!(model(version, "rect(0.5,0.4)", "spline([[0,0,0],[0,0,0]])").is_err());
    }
}

#[test]
fn two_station_rmf_section_must_not_fold_between_samples() {
    // D=(9,0,2), L=sqrt(85), N=(0,0,L). For q=1-t, write
    // C'=K+Bq². Continuous curvature squared is proportional to
    // s/(a+b*s+c*s²)^3 (s=q²), with its interior maximum at
    // the positive root of a-2*b*s-5*c*s²=0, s=.7077272969.
    // The minimum radius is 1.8022111352 mm, below halfwidth
    // 1.802215 mm. The Y width is perpendicular to the entire
    // bend plane, and therefore contributes no inward support.
    for version in [2, 3] {
        let path = "spline([[0,0,0],[9,0,2]])";
        assert!(model(version, "rect(3.60443,0.3)", path).is_err());
        assert!(model(version, "rect(0.3,4.2)", path).is_ok());
        assert!(model(version, "rect(2.8,0.3)", path).is_ok());
    }
}
