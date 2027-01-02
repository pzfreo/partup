mod common;
use partup::{compile, parse};

#[test]
fn contextual_radius_product_in_squared_length_radicand() {
    for version in [2, 3] {
        for small in ["4", "4 mm"] {
            let s = format!(
                r#"partdown {version} part "Tangent distance" {{
                param radius:length=3 mm
                let smaller={small}
                let span=sqrt(radius*radius+2*radius*smaller)
                sketch p on xy {{r=rect(span,2 mm)}}
                stock=extrude(p,3 mm)
            }}"#
            );
            let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
            let x = 33f64.sqrt();
            common::verify_step_volume(p.model(), 6. * x, 1e-7);
            common::assert_close(p.model().measurements().dimensions[0], x, 1e-8);
        }
    }
}
#[test]
fn contextual_subtraction_and_ordinary_length_scaling() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Inner tangent" {{
            param r:length=5 mm
            let width=sqrt(r*r-r*2)
            let depth=r*2
            sketch p on xy {{r=rect(width,depth)}}
            stock=extrude(p,2 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // sqrt(25−10)=sqrt(15) mm, ordinary scale remains 10 mm.
        common::verify_step_volume(p.model(), 20. * 15f64.sqrt(), 1e-7);
    }
}
#[test]
fn invalid_dimensioned_roots_remain_located() {
    for version in [2, 3] {
        for (expression, expected) in [
            ("sqrt(r)", "invalid square root"),
            ("sqrt(r*r + r)", "incompatible dimensions"),
            ("sqrt(r*r + r*2 deg)", "incompatible dimensions"),
            ("sqrt(r*r + r*ratio)", "incompatible dimensions"),
            ("sqrt(r*r + (2*ratio)*r)", "incompatible dimensions"),
            ("sqrt(r*r - r*8)", "invalid square root"),
            ("sqrt(r*2)", "invalid square root"),
            ("r*r+r*2", "incompatible dimensions"),
        ] {
            let s = format!(
                r#"partdown {version} part "Invalid area" {{
                param r:length=3 mm
                param ratio:ratio=2
                let bad={expression}
                sketch p on xy {{r=rect(2 mm,3 mm)}}
                stock=extrude(p,4 mm)
            }}"#
            );
            let e = match parse(&s) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{expression}");
            assert!(e.message().contains(expected), "{expression}: {e}");
        }
    }
}

#[test]
fn squared_length_context_is_local_to_root_sum() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Area controls" {{
            param r:length=4 mm
            let bare=3
            let u=sqrt(bare*(2*r) + r*r)
            let v=sqrt(9 mm2+7 mm2)
            let factor=sqrt(9+7)
            sketch p on xy {{r=rect(u,v)}}
            stock=extrude(p,factor*1 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // sqrt(24+16) mm, sqrt(9+7)=4 mm, sqrt(9+7)=4 (ratio).
        common::verify_step_volume(p.model(), 16. * 40f64.sqrt(), 1e-7);
    }
}
