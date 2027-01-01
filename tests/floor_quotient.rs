mod common;
use partup::{compile, parse};

#[test]
fn floor_accepts_contextual_length_pitch() {
    for version in [2, 3] {
        for pitch in ["8", "8 mm"] {
            let s = format!(
                r#"partdown {version} part "Hole pitch" {{
                param length: length=37 mm
                let n=floor((length-3 mm)/{pitch})
                sketch p on xy {{ r=rect(length,6 mm) }}
                stock=extrude(p,2 mm)
                holes=hole(stock.top,at:row(from:[-12 mm,0],to:[12 mm,0],count:n),d:2 mm)
            }}"#
            );
            let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
            let m = p.model().measurements();
            assert_eq!(m.solids, 1);
            // 37×6×2 stock; four disjoint radius-1 through holes, depth 2.
            common::verify_step_volume(p.model(), 444. - 8. * std::f64::consts::PI, 1e-7);
        }
    }
}
#[test]
fn ordinary_scaling_and_floor_boundaries_remain_dimensionally_distinct() {
    for version in [2, 3] {
        let s = format!(
            r#"partdown {version} part "Floor bounds" {{
            let length=16 mm
            let width=length/2
            let depth=1 mm*(5+floor(-1 mm/8)+floor(length/8))
            sketch p on xy {{ r=rect(width,depth) }}
            stock=extrude(p,2 mm)
        }}"#
        );
        let p = compile(&parse(&s).unwrap(), &Default::default()).unwrap();
        // floor(-1/8)=-1, floor(16/8)=2, width scales to 8 mm, depth=6 mm.
        common::verify_step_volume(p.model(), 96., 1e-8);
    }
}
#[test]
fn floor_context_does_not_accept_incompatible_dimensions() {
    for version in [2, 3] {
        for expression in [
            "floor(8 mm)",
            "floor(8 deg/2)",
            "floor(8 mm/2 deg)",
            "floor(8 mm/0)",
            "ceil(8 mm/2)",
            "floor(8 mm/ratio)",
            "floor((8 mm/2)*2)",
        ] {
            let s = format!(
                r#"partdown {version} part "Invalid floor" {{
                param ratio: ratio=2
                let bad={expression}
                sketch p on xy {{ r=rect(2 mm,3 mm) }}
                stock=extrude(p,4 mm)
            }}"#
            );
            let e = match parse(&s) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{expression}");
        }
    }
}
