mod common;
use partup::{compile, parse};
use std::collections::BTreeMap;

type Glyph = (f64, Vec<Vec<[f64; 2]>>);
fn metrics(text: &str, font: &str, height: f64) -> (f64, [f64; 2], [f64; 2], f64) {
    // Independent polygon area and advance-cell measurements from the
    // bundled open font outlines and cap heights, not compiler output.
    let data = match font {
        "sans" => include_str!("../fonts/sans.json"),
        "bold" => include_str!("../fonts/bold.json"),
        _ => unreachable!(),
    };
    let (cap, glyphs): (f64, BTreeMap<char, Glyph>) = serde_json::from_str(data).unwrap();
    let scale = height / cap;
    let mut pen = 0.;
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    let mut area = 0.;
    for ch in text.chars() {
        let (advance, paths) = &glyphs[&ch];
        for path in paths {
            for (a, b) in path.iter().zip(path.iter().cycle().skip(1)) {
                area += (a[0] * b[1] - a[1] * b[0]) * 0.5;
                let p = [(a[0] + pen) * scale, a[1] * scale];
                for i in 0..2 {
                    min[i] = min[i].min(p[i]);
                    max[i] = max[i].max(p[i]);
                }
            }
        }
        pen += advance;
    }
    (area.abs() * scale * scale, min, max, pen * scale)
}
fn model(
    version: u8,
    text: &str,
    font: &str,
    alignment: &str,
    named: bool,
) -> partup::Result<partup::Compiled> {
    let (decl, anchor) = if named {
        ("let loc=[7,2]", "loc")
    } else {
        ("", "[7,2]")
    };
    let align = if alignment.is_empty() {
        String::new()
    } else {
        format!(",align:{alignment}")
    };
    let src = format!(
        "partdown {version} part \"Alignment\" {{ {decl} sketch s on xy {{ p=text(\"{text}\",height:5,font:{font},at:{anchor}{align}) }} stock=extrude(s,1.7) }}"
    );
    compile(&parse(&src)?, &Default::default())
}

#[test]
fn explicit_alignment_uses_advance_not_ink_width() {
    for version in [2, 3] {
        for font in ["sans", "bold"] {
            for text in ["F", "FI"] {
                let (area, min, max, advance) = metrics(text, font, 5.);
                for (alignment, shift) in
                    [("left", 0.), ("center", -advance / 2.), ("right", -advance)]
                {
                    let c = model(version, text, font, alignment, false).unwrap();
                    let m = c.model().measurements();
                    assert!((m.volume - area * 1.7).abs() < 1e-6);
                    assert!((m.bbox_min[0] - (7. + shift + min[0])).abs() < 1e-8);
                    assert!((m.bbox_max[0] - (7. + shift + max[0])).abs() < 1e-8);
                    assert!((m.bbox_min[1] - (2. + min[1])).abs() < 1e-8);
                    assert!((m.bbox_max[1] - (2. + max[1])).abs() < 1e-8);
                    common::verify_step_volume(c.model(), area * 1.7, 1e-6);
                }
            }
        }
    }
}

#[test]
fn explicit_anchor_without_alignment_defaults_to_left() {
    for version in [2, 3] {
        for named in [false, true] {
            let omitted = model(version, "FI", "bold", "", named).unwrap();
            let explicit = model(version, "FI", "bold", "left", named).unwrap();
            assert_eq!(
                explicit.model().measurements(),
                omitted.model().measurements()
            );
            assert_eq!(
                explicit.export_step().unwrap(),
                omitted.export_step().unwrap()
            );
        }
    }
}

#[test]
fn unknown_alignment_and_unestablished_font_remain_diagnostic() {
    assert!(model(3, "F", "sans", "diagonal", false).is_err());
    assert!(model(3, "F", "mono", "left", false).is_err());
    let src = "partdown 3 part \"Missing font\" { sketch s on xy { p=text(\"F\",height:5,at:[0,0],align:left) } stock=extrude(s,1) }";
    assert!(parse(src).is_err());
}

#[test]
fn invalid_explicit_alignment_points_to_the_value() {
    for version in [2, 3] {
        for trivia in [" ", "\n // alignment choice\n "] {
            let src = format!(
                "partdown {version} part \"Bad alignment\" {{ sketch s on xy {{ p=text(\"Q\",height:3,font:bold,at:[-4,2],align:{trivia}slanted) }} stock=extrude(s,2) }}"
            );
            let error = parse(&src).expect_err("invalid alignment");
            assert!(error.message().contains("alignment"));
            assert_eq!(error.location().byte, src.find("slanted"));
        }
    }
}
