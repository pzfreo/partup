mod common;
use partup::{evaluate, export_step, parse};

#[test]
fn world_formula_holes() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Coordinate drilling" {{
            let shift = 1 mm
            let plus = formula(v, is: v + shift)
            let center = formula(a,b,is:[plus(a),b-2 mm,2 mm])
            sketch p on xy {{ r = rect(10 mm,10 mm) }}
            stock = extrude(p,2 mm)
            bores = hole(stock.top,at:[center(-4 mm,2 mm),center(2 mm,2 mm)],d:2 mm)
        }}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let step = export_step(&model).unwrap();
        let brep = springrep::step::read_part(step.as_bytes(), "coordinate drilling").unwrap();
        assert!(springrep::check::check(&brep).is_empty());
        assert_eq!(brep.solid_ids().count(), 1);
        // Through holes at (-3,0) and (3,0), radius 1, depth 2.
        common::assert_close(
            springrep::measure::volume(&brep),
            200. - 4. * std::f64::consts::PI,
            1e-6,
        );
    }
}

#[test]
fn world_formula_rotated_frame() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Placed prism" {{
            let origin = formula(a,b,is:[a,b,4 mm])
            sketch p on place(origin:origin(-3 mm,6 mm),z:[1,0,0],x:[0,1,0]) {{ r=rect(6 mm,2 mm) }}
            stock=extrude(p,5 mm)
        }}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let step = export_step(&model).unwrap();
        let brep = springrep::step::read_part(step.as_bytes(), "prism").unwrap();
        assert!(springrep::check::check(&brep).is_empty());
        assert_eq!(brep.solid_ids().count(), 1);
        // X normal, Y local X, Z local Y. volume 60.
        common::assert_close(springrep::measure::volume(&brep), 60., 1e-7);
        let b = springrep::measure::bbox(&brep);
        for (actual, expected) in [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
            .into_iter()
            .zip([-3., 3., 3., 2., 9., 5.])
        {
            common::assert_close(actual, expected, 1e-7);
        }
    }
}

#[test]
fn coordinate_formula_arity_and_kind_errors_are_located() {
    for version in [2, 3] {
        for (definition, point) in [
            ("formula(a,b,is:[a,b,0 mm])", "f(1 mm)"),
            ("formula(a,b,is:[a,b,0 mm])", "f(1 mm,2 mm,3 mm)"),
            ("formula(a,b,is:[a,b,0 mm])", "f(1 deg,2 mm)"),
            ("formula(a,b,is:[a,b,0 mm])", "f(1 mm,2 deg)"),
            ("formula(a,b,is:[a,b,0 mm])", "f(1 mm,missing)"),
            ("formula(a,b,is:[a,b])", "f(1 mm,2 mm)"),
            ("formula(a,b,is:a+b)", "f(1 mm,2 mm)"),
        ] {
            let source = format!(
                r#"partdown {version} part "Invalid coordinate" {{
                let f={definition}
                sketch p on place(origin:{point}) {{ r=rect(6 mm,2 mm) }}
                stock=extrude(p,5 mm)
            }}"#
            );
            let error = match parse(&source) {
                Err(error) => error,
                Ok(part) => evaluate(&part, &Default::default()).unwrap_err(),
            };
            assert!(error.location().byte.is_some(), "{error}");
        }
        let source = format!(
            r#"partdown {version} part "Wrong shape" {{
            let f=formula(a,b,is:[a,b,0 mm])
            sketch p on xy {{ r=rect(6 mm,2 mm,center:f(1 mm,2 mm)) }}
            stock=extrude(p,5 mm)
        }}"#
        );
        assert!(parse(&source).is_err());
    }
}

#[test]
fn tuple_sampling_matches_literal_grid() {
    for version in [2, 3] {
        let source = |point: &str| {
            format!(
                r#"partdown {version} part "Sampled sheet" {{
            let f=formula(a,b,is:[6 mm*a,4 mm*b,0 mm])
            let net=plot(v,from:-1,to:1,count:3,at:plot(u,from:-1,to:1,count:4,at:{point}))
            sheet=skin(net,thick:2 mm)
        }}"#
            )
        };
        let model = evaluate(&parse(&source("f(u,v)")).unwrap(), &Default::default()).unwrap();
        let literal = evaluate(
            &parse(&source("[6 mm*u,4 mm*v,0 mm]")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert_eq!(export_step(&model).unwrap(), export_step(&literal).unwrap());
    }
}
