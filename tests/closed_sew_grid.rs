mod common;
use partup::{evaluate, parse};

fn grid() -> Vec<Vec<[f64; 3]>> {
    // Original independent asymmetric closed sections. Cross sections scale
    // and translate along X; the tensor interpolates the corresponding
    // samples with the global summed square-root-distance parameters.
    let ring = [
        [2., 0.],
        [1.3, 1.5],
        [-0.4, 2.],
        [-2., 0.],
        [-0.4, -1.6],
        [1.4, -1.2],
        [2., 0.],
    ];
    [0., 3., 7., 12., 18.]
        .into_iter()
        .zip([1., 1.1, 1.25, 1.4, 1.55])
        .map(|(x, scale)| {
            ring.iter()
                .map(|p| [x, p[0] * scale + 0.1 * x, p[1] * scale + 0.03 * x])
                .collect()
        })
        .collect()
}

fn source(version: u8, points: &[Vec<[f64; 3]>]) -> String {
    format!(
        "partdown {version} part \"Closed sections\" {{ let sections={points:?} body=sew([sections]) }}"
    )
}

#[test]
fn closed_sections_form_capped_periodic_cubic_tensor() {
    // Green's theorem on each cubic section followed by axial volume
    // integration, with 8-point quadrature exact for the polynomial
    // spans, gives 349.0862262652658 mm³. The end cap areas are
    // 11.353396385429392 and 27.27653481599411 mm².
    for version in [2, 3] {
        let model = evaluate(
            &parse(&source(version, &grid())).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let brep = common::verify_step_volume(&model, 349.0862262652658, 1e-5);
        assert_eq!(brep.solid_ids().count(), 1);
        let surface = brep
            .face_ids()
            .find_map(|id| match &brep.face(id).surface {
                springrep::geom::Surface::Nurbs(s) => Some(s),
                _ => None,
            })
            .unwrap();
        // Independent cumulative full-grid parameters. Every sample
        // is a knot; endpoint multiplicity is four. The net includes
        // the two additional endpoint-condition controls on each axis.
        let u = [
            0.,
            0.20580289999622553,
            0.4435359940375897,
            0.7091497412476663,
            1.,
        ];
        let v = [
            0.,
            0.15616558277790454,
            0.31774279008968054,
            0.5119984338699476,
            0.6945834674731992,
            0.8594063157302839,
            1.,
        ];
        assert_eq!(surface.degrees(), (3, 3));
        assert_eq!(surface.counts(), (7, 9));
        let (ku, kv) = surface.knots();
        for (expected, actual) in [(&u[..], ku), (&v[..], kv)] {
            assert_eq!(actual.len(), expected.len() + 6);
            for (&x, &y) in expected.iter().zip(&actual[3..]) {
                common::assert_close(x, y - actual[3], 1e-12);
            }
        }
        for (i, row) in grid().iter().enumerate() {
            for (j, &p) in row.iter().enumerate() {
                let q = surface.eval(u[i] + ku[3], v[j] + kv[3]);
                assert!((q - springrep::math::Vec3::from_array(p)).norm() < 1e-9);
            }
        }
    }
}

#[test]
fn invalid_closed_sections_are_diagnosed() {
    let mut open = grid();
    open[2].last_mut().unwrap()[1] += 0.1;
    let mut unequal = grid();
    unequal[1].remove(2);
    let mut nonplanar = grid();
    nonplanar[1][2][0] += 0.1;
    let mut repeated = grid();
    repeated[0][2] = repeated[0][1];
    let mut reverse = grid();
    for p in &mut reverse[3] {
        p[0] = 6.;
    }
    let mut collapsed = grid();
    for p in &mut collapsed[2] {
        p[1] = 0.;
        p[2] = 0.;
    }
    for points in [open, unequal, nonplanar, repeated, reverse, collapsed] {
        let input = source(3, &points);
        assert!(
            parse(&input)
                .and_then(|part| evaluate(&part, &Default::default()))
                .is_err(),
            "{input}"
        );
    }
}

#[test]
fn closed_sew_preserves_capped_solid_and_subtractive_cavity() {
    let mut points = grid();
    for row in &mut points {
        for p in row {
            p[0] += 2.;
        }
    }
    let src = format!(
        "partdown 3 part \"Cavity\" {{ let sections={points:?} sketch stock on yz {{ p=rect(20,20) }} block=extrude(stock,22) pocket=cut(sew:[sections]) }}"
    );
    let model = evaluate(&parse(&src).unwrap(), &Default::default()).unwrap();
    let brep = common::verify_step_volume(&model, 8800. - 349.0862262652658, 1e-5);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn reflected_and_reordered_station_axes_retain_continuous_volume() {
    let mut points = grid();
    for row in &mut points {
        for p in row.iter_mut() {
            *p = [p[2], -p[0], p[1]];
        }
        row.reverse();
    }
    let model = evaluate(&parse(&source(3, &points)).unwrap(), &Default::default()).unwrap();
    common::verify_step_volume(&model, 349.0862262652658, 1e-5);
}

#[test]
fn full_turn_dimensionless_plot_with_explicit_degree_conversion_closes() {
    for version in [2, 3] {
        let src = |from: &str, to: &str, angle: &str, offset: &str| {
            format!(
                "partdown {version} part \"Periodic rings\" {{ let sections=plot(x,from:0,to:3,count:5,at:plot(a,from:{from},to:{to},count:13,at:[x*2mm,2mm*cos({angle}),2mm*sin({angle}){offset}])) body=sew([sections]) }}"
            )
        };
        let conventional = evaluate(
            &parse(&src("0 deg", "360 deg", "a", "")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let evaluated = evaluate(
            &parse(&src("0", "360", "a*1 deg", "")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        common::verify_step_volume(&evaluated, conventional.measurements().volume, 1e-7);
        let formulas = format!(
            "partdown {version} part \"Periodic formula rings\" {{ let c=formula(t,is:2mm*cos(t)) let s=formula(t,is:2mm*sin(t)) let sections=plot(x,from:0,to:3,count:5,at:plot(a,from:0 deg,to:360 deg,count:13,at:[x*2mm,c(a),s(a)])) body=sew([sections]) }}"
        );
        let m = evaluate(&parse(&formulas).unwrap(), &Default::default()).unwrap();
        common::verify_step_volume(&m, conventional.measurements().volume, 1e-7);
        assert!(
            evaluate(
                &parse(&src("0", "360", "a*1 deg", "+a*0.00000000000000001 mm")).unwrap(),
                &Default::default()
            )
            .is_err()
        );
        assert!(
            evaluate(
                &parse(&src(
                    "0 deg",
                    "360 deg",
                    "a",
                    "+(a/1 deg)*0.00000000000000001 mm"
                ))
                .unwrap(),
                &Default::default()
            )
            .is_err()
        );
    }
}

#[test]
fn exact_literal_seam_is_checked_before_recentering() {
    // Move one entire section so its first tangential coordinate is
    // zero, then give only its close point a representable 1e-16 gap.
    // Subtracting the first station's origin Y2 loses that raw gap.
    let mut closed = grid();
    let y = closed[1][0][1];
    for p in &mut closed[1] {
        p[1] -= y;
    }
    let mut open = closed.clone();
    open[1].last_mut().unwrap()[1] = 1e-16;
    for version in [2, 3] {
        let valid = evaluate(
            &parse(&source(version, &closed)).unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert!(valid.measurements().volume > 0.);
        let err = evaluate(
            &parse(&source(version, &open)).unwrap(),
            &Default::default(),
        )
        .unwrap_err();
        assert!(err.message().contains("section does not close"));
        assert!(err.location().byte.is_some());
    }
}

#[test]
fn existing_dense_planar_plot_uses_original_formula_budget() {
    // 4096 rows each invoke nine scalar functions in the inner lower
    // bound. The ordinary plot evaluates this once (36864 calls),
    // well within its existing 65536-call budget.
    for version in [2, 3] {
        let mut body = String::from("let f0=formula(x,is:x) ");
        for i in 1..9 {
            body.push_str(&format!("let f{i}=formula(x,is:f{}(x)) ", i - 1));
        }
        body.push_str("let grid=plot(v,from:0,to:1,count:4096,at:plot(u,from:f8(0),to:1,count:2,at:[30mm*v,20mm*u,0])) body=skin(grid,thick:2mm)");
        let src = format!("partdown {version} part \"Dense planar plot\" {{ {body} }}");
        let m = evaluate(&parse(&src).unwrap(), &Default::default()).unwrap();
        common::verify_step_volume(&m, 1200., 1e-7);
    }
}

#[test]
fn scalar_formal_shadowing_cannot_prove_a_nonperiodic_seam() {
    // The formal cos shadows and removes the captured function cos.
    // Runtime falls back to builtin cos(t/4), so the added height
    // differs at t=0 and360 despite its tiny represented extent.
    for version in [2, 3] {
        let src = format!(
            "partdown {version} part \"Open via lexical shadow\" {{ let cos=formula(q,is:0) let wobble=formula(cos,t,is:cos(t/4)) let sections=plot(x,from:0,to:3,count:5,at:plot(a,from:0 deg,to:360 deg,count:13,at:[x*2mm,2mm*sin(90 deg-a),2mm*sin(a)+wobble(0,a)*0.00000000000002mm])) body=sew([sections]) }}"
        );
        let err = evaluate(&parse(&src).unwrap(), &Default::default()).unwrap_err();
        assert!(err.message().contains("section does not close"));
        assert!(err.location().byte.is_some());
    }
}

#[test]
fn partial_represented_plot_bounds_never_certify_a_full_turn() {
    // 360 - 1e-14 rounds to 360 as binary64, but the represented
    // source endpoints have a nonzero exact subtraction residual.
    // The resulting tiny seam is not a mathematically full turn.
    for version in [2, 3] {
        let make = |from: &str, to: &str, angle: &str| {
            format!(
                "partdown {version} part \"Full or partial ring\" {{ let rings=plot(x,from:0,to:3,count:5,at:plot(a,from:{from},to:{to},count:13,at:[2mm*x,2mm*cos({angle}),2mm*sin({angle})])) body=sew([rings]) }}"
            )
        };
        for partial in [
            make("0.00000000000001 deg", "360 deg", "a"),
            make("0.00000000000001", "360", "a*1 deg"),
        ] {
            let err = evaluate(&parse(&partial).unwrap(), &Default::default()).unwrap_err();
            assert!(err.message().contains("section does not close"));
            assert!(err.location().byte.is_some());
        }
        for full in [
            make("45 deg", "405 deg", "a"),
            make("360 deg", "0 deg", "a"),
        ] {
            let m = evaluate(&parse(&full).unwrap(), &Default::default()).unwrap();
            // Twelve regular circle samples of radius2. With θ=π/6,
            // periodic second derivatives satisfy M_i=kP_i, where
            // k=12(cosθ−1)/(4+2cosθ). Cubic segment Green integration
            // gives ∫(A B′−B A′)dt=1.0469642979273277, area
            // 12/2 × 4sinθ × integral = 12.56357157512793 mm².
            // Six mm axial length, independent of orientation.
            common::verify_step_volume(&m, 75.38142945076758, 1e-7);
        }
    }
}
