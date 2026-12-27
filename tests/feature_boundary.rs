//! Exercise the public parser in both feature configurations.
use partup::{check_preamble, parse};

const STOCK: &str = "sketch s on xy { p = rect(6,4) } stock = extrude(s,5)";

#[test]
fn extensions_require_opt_in() {
    for (first, command) in [
        (true, r#"readStep("block.step")"#),
        (
            true,
            "precisionSweep(sphere,origin:[0,0,0],z:[0,0,1],x:[1,0,0],3)",
        ),
        (false, "directEdit(offset,at:[],values:[1])"),
        (false, "fillet(edges(at:[[3,2,1]]),1)"),
        (false, "chamfer(edges(at:[[3,2,1]]),1)"),
        (false, "union(stock,stock)"),
        (false, "difference(stock,stock)"),
        (false, "intersection(stock,stock)"),
    ] {
        for base in if first {
            &["", STOCK][..]
        } else {
            &[STOCK][..]
        } {
            let src = format!(r#"partdown 2 part "Control" {{ {base} result = {command} }}"#);
            if cfg!(feature = "experimental") {
                parse(&src).unwrap();
            } else {
                let err = parse(&src).unwrap_err();
                assert_eq!(err.kind(), partup::ErrorKind::FeatureDisabled);
                assert!(
                    err.to_string().contains("feature `experimental`"),
                    "{command}: {err}"
                );
                if base.is_empty() {
                    assert_eq!(check_preamble(&src).unwrap_err(), err);
                }
            }
        }
    }
}

#[test]
fn named_edges_and_identifiers_are_unaffected() {
    parse(&format!(
        r#"partdown 2 part "readStep" {{ {STOCK}
        directEdit = fillet(edges(stock.top,stock.sides),1)
    }}"#
    ))
    .unwrap();
}

#[test]
fn sketch_star_intersection_requires_experimental() {
    let std_src = r#"partdown 2 part "Std" {
        sketch s on xy { p = rect(6, 4) & rect(4, 6) }
        stock = extrude(s, 5)
    }"#;
    parse(std_src).unwrap();

    let ext_src = r#"partdown 2 part "Ext" {
        sketch s on xy { p = rect(6, 4) * rect(4, 6) }
        stock = extrude(s, 5)
    }"#;
    if cfg!(feature = "experimental") {
        parse(ext_src).unwrap();
    } else {
        let err = parse(ext_src).unwrap_err();
        assert_eq!(err.kind(), partup::ErrorKind::FeatureDisabled);
        assert!(
            err.to_string().contains("feature `experimental`"),
            "unexpected error: {err}"
        );
    }
}
