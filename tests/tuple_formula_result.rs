mod common;
use partup::{compile, parse};

fn source(version: u8, declarations: &str, origin: &str) -> String {
    format!(
        r#"partdown {version} part "Pair binding prism" {{
        {declarations}
        sketch p on place(origin:{origin},z:[1,0,0],x:[0,1,0]) {{ r=rect(2 mm,3 mm) }}
        stock=extrude(p,4 mm)
    }}"#
    )
}

#[test]
fn named_pair_formula_result() {
    for version in [2, 3] {
        let s = source(
            version,
            "let offset=2 mm let f=formula(a,b,is:[a+offset,b-1 mm]) let double=formula(v,is:v*2) let q=f(-5 mm,double(2 mm))",
            "[1 mm,q[0],q[1]]",
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        let m = p.model().measurements();
        // Origin (1,-3,3), local axes Y,Z and normal X.
        assert_eq!(m.bbox_min, [1., -4., 1.5]);
        assert_eq!(m.bbox_max, [5., -2., 4.5]);
        common::verify_step_volume(p.model(), 24., 1e-8);
    }
}

#[test]
fn invalid_pair_calls_and_bindings_are_located() {
    for version in [2, 3] {
        for (declarations, origin) in [
            (
                "let f=formula(a,b,is:[a,b]) let q=f(1 mm)",
                "[1 mm,q[0],q[1]]",
            ),
            (
                "let f=formula(a,b,is:[a,b]) let q=f(1 mm,2 mm,3 mm)",
                "[1 mm,q[0],q[1]]",
            ),
            (
                "let f=formula(a,b,is:[a,b]) let q=f(1 mm,2 deg)",
                "[1 mm,q[0],q[1]]",
            ),
            (
                "let f=formula(a,b,is:[a,b]) let q=f(1 mm,2 mm) let q=3 mm",
                "[1 mm,q[0],q[1]]",
            ),
            (
                "let f=formula(a,b,is:[a,b]) let q=f(1 mm,2 mm)",
                "[1 mm,q[2],q[1]]",
            ),
            (
                "let q=f(1 mm,2 mm) let f=formula(a,b,is:[a,b])",
                "[1 mm,q[0],q[1]]",
            ),
        ] {
            let s = source(version, declarations, origin);
            let e = match parse(&s) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{declarations}: {e}");
        }
    }
}

#[test]
fn late_pair_calls_use_local_formals_and_earlier_bindings() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Offset notch" {{
            let a = 10 mm
            let shift = 1 mm
            sketch p on xy {{ r=rect(10 mm,8 mm) }}
            stock=extrude(p,2 mm)
            let f=formula(a,b,is:[a+shift,b-a])
            let q=f(-2 mm,0 mm)
            let alias=q
            let g=formula(is:[alias[0],alias[1]])
            let point=g()
            sketch notch on xy(2 mm) {{ r=rect(2 mm,2 mm,center:[point[0],point[1]]) }}
            hole=cut(notch,depth:2 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // Center (-1,2), fully contained square through cut: 160-8=152 mm³.
        let b = common::verify_step_volume(p.model(), 152., 1e-8);
        assert_eq!(b.solid_ids().count(), 1);
        let m = p.model().measurements();
        assert_eq!(m.bbox_min, [-5., -4., 0.]);
        assert_eq!(m.bbox_max, [5., 4., 2.]);
    }
}

#[test]
fn scalar_formal_shadows_captured_pair_namespace() {
    for version in [2, 3] {
        let decl =
            "let saved=[8 mm,9 mm] let f=formula(saved,is:[saved+1 mm, saved-1 mm]) let q=f(3 mm)";
        let s = source(version, decl, "[1 mm,q[0],q[1]]");
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        assert_eq!(p.model().measurements().bbox_min, [1., 3., 0.5]);
        for body in ["saved[0]", "saved.x"] {
            let decl = format!(
                "let saved=[8 mm,9 mm] let f=formula(saved,is:[{body},saved]) let q=f(3 mm)"
            );
            let s = source(version, &decl, "[1 mm,q[0],q[1]]");
            let e = match parse(&s) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some());
        }
    }
}
