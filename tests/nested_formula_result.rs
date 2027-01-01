mod common;
use partup::{compile, parse};
use std::f64::consts::PI;

fn source(version: u8, declaration: &str, stations: &str) -> String {
    format!(
        r#"partdown {version} part "Spatial station test" {{
        {declaration}
        wire=tube(along:spline({stations}),d:2 mm)
    }}"#
    )
}

#[test]
fn spatial_station_formula_straight_tube() {
    for version in [2, 3] {
        let s = source(
            version,
            "let shift=2 mm let stations=formula(t,is:[[-3 mm,4 mm,t+shift],[7 mm,4 mm,t+shift]])",
            "stations(-1 mm)",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        let m = p.model().measurements();
        assert_eq!(m.solids, 1);
        for (actual, expected) in m
            .bbox_min
            .into_iter()
            .chain(m.bbox_max)
            .zip([-3., 3., 0., 7., 5., 2.])
        {
            common::assert_close(actual, expected, 1e-7);
        }
        common::verify_step_volume(p.model(), 10. * PI, 1e-7);
    }
}
#[test]
fn spatial_station_formula_oblique_positional_tube() {
    let s = r#"partdown 3 part "Sloped tube" {
        let stations=formula(t,is:[[1 mm,-2 mm,t],[4 mm,2 mm,t+12 mm]])
        wire=tube(spline(stations(-3 mm)),d:2 mm)
    }"#;
    let p = compile(&parse(s).unwrap(), &Default::default()).unwrap();
    let b = common::verify_step_volume(p.model(), 13. * PI, 1e-7);
    let m = springrep::measure::bbox(&b);
    let [rx, ry, rz] = [160f64.sqrt() / 13., 153f64.sqrt() / 13., 5. / 13.];
    for (actual, expected) in [m.min.x, m.min.y, m.min.z, m.max.x, m.max.y, m.max.z]
        .into_iter()
        .zip([1. - rx, -2. - ry, -3. - rz, 4. + rx, 2. + ry, 9. + rz])
    {
        common::assert_close(actual, expected, 1e-7);
    }
}
#[test]
fn malformed_spatial_station_formula_reports_location() {
    for version in [2, 3] {
        for (decl, call) in [
            ("let f=formula(t,is:[[0,0,t],[4,0,t]])", "f()"),
            ("let f=formula(t,is:[[0,0,t],[4,0,t]])", "f(1 mm,2 mm)"),
            ("let f=formula(t,is:[[0,0,t],[4,0,t]])", "f(1 deg)"),
            ("let f=formula(t,is:[[0,0,t],[4,0,t]])", "f(missing)"),
            ("let f=formula(t,is:[[0,t],[4,0,t]])", "f(1 mm)"),
            ("let f=formula(t,is:[[0,0,t,1],[4,0,t]])", "f(1 mm)"),
            ("let f=formula(t,is:[[0,0,t]])", "f(1 mm)"),
            ("let f=formula(t,is:t+1 mm)", "f(1 mm)"),
        ] {
            let s = source(version, decl, call);
            let e = match parse(&s) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{decl}: {e}");
        }
    }
}

#[test]
fn ordered_noncollinear_stations_match_literal_and_reversal() {
    for version in [2, 3] {
        for (rows, literal) in [
            (
                "[[-9 mm,2 mm,t],[-3 mm,-1 mm,t+2 mm],[2 mm,4 mm,t+9 mm],[7 mm,1 mm,t+10 mm]]",
                "[[-9 mm,2 mm,-2 mm],[-3 mm,-1 mm,0 mm],[2 mm,4 mm,7 mm],[7 mm,1 mm,8 mm]]",
            ),
            (
                "[[7 mm,1 mm,t+10 mm],[2 mm,4 mm,t+9 mm],[-3 mm,-1 mm,t+2 mm],[-9 mm,2 mm,t]]",
                "[[7 mm,1 mm,8 mm],[2 mm,4 mm,7 mm],[-3 mm,-1 mm,0 mm],[-9 mm,2 mm,-2 mm]]",
            ),
        ] {
            let s = source(version, &format!("let f=formula(t,is:{rows})"), "f(-2 mm)");
            let l = source(version, "", literal);
            let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
            let q = compile(&parse(&l).unwrap(), &Default::default()).unwrap();
            assert_eq!(p.model().first.motion, q.model().first.motion);
            assert_eq!(
                p.model().measurements().volume,
                q.model().measurements().volume
            );
        }
    }
}

#[test]
fn repeated_calls_and_scalar_capture() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Two stations" {{
            let shift=2 mm
            let add=formula(v,is:v+shift)
            let t=[5 mm,6 mm]
            let f=formula(t,is:[[-4 mm,1 mm,add(t)],[6 mm,1 mm,add(t)]])
            first=tube(along:spline(f(0 mm)),d:2 mm)
            second=tube(along:spline(f(-7 mm)),d:2 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        let m = p.model().measurements();
        assert_eq!(m.solids, 2);
        for (actual, expected) in m
            .bbox_min
            .into_iter()
            .chain(m.bbox_max)
            .zip([-4., 0., -6., 6., 2., 3.])
        {
            common::assert_close(actual, expected, 1e-7);
        }
        common::verify_step_volume(p.model(), 20. * PI, 1e-7);
    }
}
