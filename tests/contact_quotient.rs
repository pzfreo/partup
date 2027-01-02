mod common;
use partup::{compile, parse};

fn source(version: u8, declarations: &str, width: &str, depth: &str) -> String {
    format!(
        r#"partdown {version} part "Contact quotient" {{
        {declarations}
        sketch p on xy {{r=rect({width},{depth})}}
        stock=extrude(p,2 mm)
    }}"#
    )
}
#[test]
fn matching_radius_bindings_supply_contact_length_alternative() {
    for version in [2, 3] {
        for (declarations, formula, expected) in [
            ("let r=6 mm let s=3", "r*s/(r+s)", 2.),
            ("let r=6 mm let s=3", "s*r/(s+r)", 2.),
            ("let r=3 let s=6 mm", "r*s/(s+r)", 2.),
            ("let r=6 mm let s=3", "r*s/(r-s)", 6.),
            ("let r=6 mm let s=3", "s*r/(s-r)", -6.),
            ("let r=6 mm let s=3 mm", "r*s/(r+s)", 2.),
        ] {
            let s = source(
                version,
                &format!("{declarations} let q={formula}"),
                "10 mm+q",
                "3 mm",
            );
            let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
            // Contact offset adds to 10 mm, stock thickness 2 and depth 3.
            common::verify_step_volume(p.model(), 6. * (10. + expected), 1e-8);
        }
    }
}
#[test]
fn contextual_quotient_keeps_scalar_and_ordinary_scaling_interpretations() {
    for version in [2, 3] {
        let s = source(
            version,
            "let r=6 mm let s=3 let q=r*s/(r+s)",
            "q*2 mm",
            "r*s",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // q=2 scalar in multiplication by explicit length; ordinary scaling 6*3=18 mm.
        common::verify_step_volume(p.model(), 144., 1e-8);
        let s = source(
            version,
            "let r=6 mm let s=3 let t=3 let q=r*s/(r+t)",
            "q*2 mm",
            "3 mm",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        common::verify_step_volume(p.model(), 24., 1e-8);
    }
}
#[test]
fn unrelated_or_explicit_scalar_denominators_do_not_gain_length_alternative() {
    for version in [2, 3] {
        for (declarations, formula) in [
            ("let r=6 mm let s=3 let t=3", "r*s/(r+t)"),
            ("let r=6 mm let s=3 let t=6 mm", "r*s/(t+s)"),
            ("let r=6 mm let s=3", "r*s/(r+2)"),
            ("let r=6 mm param s:ratio=3", "r*s/(r+s)"),
            ("let r=6 mm let s=1 deg", "r*s/(r+s)"),
            ("let r=6 mm let s=6", "r*s/(r-s)"),
            ("let r=6 mm let s=3", "r*s/r"),
        ] {
            let s = source(
                version,
                &format!("{declarations} let q={formula}"),
                "10 mm+q",
                "3 mm",
            );
            let e = match parse(&s) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{formula}: {e}");
        }
    }
}

#[test]
fn matched_bindings_remain_contextual_through_scalar_formula_call() {
    for version in [2, 3] {
        let s = source(
            version,
            "let f=formula(a,b,is:a*b/(b+a)) let q=f(8 mm,2) param width:length=q param scale:ratio=q",
            "width",
            "scale*2 mm",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // The two parameter contexts consume the same quotient 16/10=1.6.
        common::verify_step_volume(p.model(), 10.24, 1e-8);
    }
}

#[test]
fn contact_length_context_does_not_erase_existing_scalar_alternative() {
    for version in [2, 3] {
        let s = source(
            version,
            "let a=8 mm let b=2 let q=a*b/(a+b) param scalar:ratio=q*(4/a)",
            "scalar*5 mm",
            "3 mm",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // q=1.6, contextual 4/a=0.5 ratio, width=4 mm and depth=3 mm.
        common::verify_step_volume(p.model(), 24., 1e-8);
    }
}

#[test]
fn existing_addition_alternative_has_priority_over_new_length_context() {
    for version in [2, 3] {
        let s = source(
            version,
            "let a=8 mm let b=2 let q=a*b/(a+b) let other=2/(4/a) param scalar:ratio=q+other",
            "scalar*1 mm",
            "3 mm",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // The pre-existing alternative on other is scalar, so q+other=5.6.
        common::verify_step_volume(p.model(), 33.6, 1e-8);
    }
}
