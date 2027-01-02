mod common;
use partup::{compile, parse};

#[test]
fn mass_feature_and_physical_mass_are_distinct() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Keyword feature" {{
            mass 19 g
            sketch p on xy {{ r=rect(3 mm,4 mm) }}
            mass = extrude(p,5 mm)
            sketch slot on mass.top {{ r=rect(1 mm,1 mm) }}
            hole=cut(slot,depth:5 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        assert_eq!(p.model().first.feature, "mass");
        assert_eq!(p.model().metadata.mass_g, Some(19.));
        common::verify_step_volume(p.model(), 55., 1e-8);
    }
}
#[test]
fn frame_feature_and_frame_declaration_are_distinct() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Keyword frame" {{
            frame origin=place(origin:[1 mm,2 mm,3 mm],z:[1,0,0],x:[0,1,0])
            sketch p on origin {{ r=rect(4 mm,6 mm) }}
            frame // comment between identifier and assignment
               =extrude(p,2 mm)
            frame seat=place(origin:[1 mm,2 mm,3 mm],z:[0,0,1],x:[1,0,0])
            hole=hole(frame.end,at:[[3 mm,2 mm,3 mm]],d:2 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        assert_eq!(p.model().first.feature, "frame");
        assert!(p.model().frames.contains_key("seat"));
        // The local axes are +Y and +Z, normal +X. The centered bore
        // lies on the end plane x=3 at y=2,z=3 and removes 2π mm³.
        let m = p.model().measurements();
        assert_eq!(m.bbox_min, [1., 0., 0.]);
        assert_eq!(m.bbox_max, [3., 4., 6.]);
        common::verify_step_volume(p.model(), 48. - 2. * std::f64::consts::PI, 1e-8);
    }
}
#[test]
fn keyword_assignment_in_first_operation_and_invalid_forms() {
    for version in [2, 3] {
        for keyword in ["mass", "frame"] {
            let s = format!(
                "partdown {version} part \"Tube\" {{ {keyword}=tube(along:[[0,0,0],[0,0,5]],d:2) }}"
            );
            let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
            common::verify_step_volume(p.model(), 5. * std::f64::consts::PI, 1e-8);
            for body in [
                format!("{keyword}=unknown()"),
                format!(
                    "sketch p on xy {{r=rect(2,3)}} {keyword}=extrude(p,4) {keyword}=extrude(p,4)"
                ),
            ] {
                let s = format!("partdown {version} part \"Invalid\" {{ {body} }}");
                let e = match parse(&s) {
                    Err(e) => e,
                    Ok(p) => compile(&p, &Default::default()).unwrap_err(),
                };
                assert!(e.byte_offset().is_some(), "{body}");
            }
        }
        for body in [
            "mass 4 deg",
            "mass 2 g mass 3 g",
            "frame broken=place(origin:[0,0])",
        ] {
            let s = format!(
                "partdown {version} part \"Invalid\" {{ {body} sketch p on xy {{r=rect(2,3)}} stock=extrude(p,4) }}"
            );
            assert!(parse(&s).unwrap_err().byte_offset().is_some(), "{body}");
        }
    }
}

#[test]
fn warning_feature_and_warning_declarations_are_distinct() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Keyword warning" {{
            warning "First inspection"
            sketch p on xy {{ r=rect(8,6) }}
            warning // identifier followed by a comment
                =extrude(p,3)
            sketch q on warning.top {{ r=rect(2,3) }}
            recess=cut(q,depth:2)
            warning "Second inspection"
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        let m = p.model();
        assert_eq!(m.first.feature, "warning");
        assert_eq!(
            m.metadata.warnings,
            ["First inspection", "Second inspection"]
        );
        assert_eq!(m.measurements().bbox_min, [-4., -3., 0.]);
        assert_eq!(m.measurements().bbox_max, [4., 3., 3.]);
        // 8*6*3 minus a 2*3*2 rectangular recess.
        common::verify_step_volume(m, 132., 1e-8);
        assert_eq!(p.warnings().len(), 2);
        for w in p.warnings() {
            assert_eq!(&s[w.byte.unwrap()..w.byte.unwrap() + 7], "warning");
        }
    }
}

#[test]
fn warning_later_feature_and_located_invalid_forms() {
    for version in [2, 3] {
        let src = format!(
            r#"partdown {version} part "Later feature" {{
            sketch p on yz {{ r=rect(4,6) }}
            base=extrude(p,2)
            sketch q on base.top {{ r=rect(2,3) }}
            warning=extrude(q,1)
            sketch r on warning.top {{ p=rect(1,1) }}
            cutout=cut(r,depth:1)
        }}"#
        );
        let p = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
        // 4*6*2 + 2*3*1 - 1*1*1.
        common::verify_step_volume(p.model(), 53., 1e-8);
        assert!(p.model().metadata.warnings.is_empty());
        for body in [
            "warning=unknown()",
            "warning 12",
            "warning =",
            "warning == 2",
        ] {
            let src = format!("partdown {version} part \"Invalid\" {{ {body} }}");
            let error = parse(&src).unwrap_err();
            assert!(error.byte_offset().is_some(), "{body}: {error}");
        }
    }
}
