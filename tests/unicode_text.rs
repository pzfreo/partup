mod common;
use partup::{compile, parse};

fn model(version: u8, font: &str, text: &str) -> partup::Result<partup::Compiled> {
    let src = format!(
        "partdown {version} part \"Accent study\" {{ sketch s on xy {{ p=text(\"{text}\",height:14.93,font:{font},at:[-30,4],align:center) }} stock=extrude(s,2) }}"
    );
    compile(&parse(&src)?, &Default::default())
}

#[test]
fn acute_marks_are_distinct_solids_with_original_font_metrics() {
    // Areas, advances and extrema independently measured in DejaVu 2.37
    // units using the existing polygon accuracy; scale is exactly 0.01.
    let cases = [
        ("bold", 3679064.015625, -2199., 2158., -29., 1900.),
        ("sans", 2215738.578125, -1996., 1930., -29., 1900.),
        ("serif", 2125359.2734375, -2209., 2291., -29., 1900.),
    ];
    for version in [2, 3] {
        for (font, area, xmin, xmax, ymin, ymax) in cases {
            let c = model(version, font, "ŚĆŃ").unwrap();
            let m = c.model().measurements();
            assert_eq!(m.solids, 6);
            common::assert_close(m.volume, area * 0.0002, 1e-6);
            for (actual, expected) in
                m.bbox_min
                    .into_iter()
                    .zip([-30. + xmin * 0.01, 4. + ymin * 0.01, 0.])
            {
                common::assert_close(actual, expected, 1e-8);
            }
            for (actual, expected) in
                m.bbox_max
                    .into_iter()
                    .zip([-30. + xmax * 0.01, 4. + ymax * 0.01, 2.])
            {
                common::assert_close(actual, expected, 1e-8);
            }
            let b = common::verify_step_volume(c.model(), area * 0.0002, 1e-6);
            assert_eq!(b.solid_ids().count(), 6);
        }
    }
}

#[test]
fn unsupported_characters_are_diagnostic_without_normalization() {
    for version in [2, 3] {
        for font in ["bold", "sans", "serif"] {
            for (text, character) in [("Ω", 'Ω'), ("S\u{301}", '\u{301}'), ("Ż", 'Ż')] {
                let error = model(version, font, text).err().unwrap();
                assert!(
                    error
                        .message()
                        .contains(&format!("unsupported text character {character:?}")),
                    "{error}"
                );
            }
        }
    }
}

#[test]
fn utf8_strings_keep_byte_offsets_and_existing_escape_rules() {
    for version in [2, 3] {
        let src = format!(
            "partdown {version} part \"ŚĆŃ\" {{ sketch s on xy {{ p=text(\"ŚĆŃ\\\"\",height:2,font:bold,at:[0,0],align:invalid) }} stock=extrude(s,1) }}"
        );
        let error = parse(&src).expect_err("invalid alignment");
        assert_eq!(error.location().byte, src.find("invalid"));
        assert_eq!(error.message(), "invalid text alignment");
        let escaped = src.replace("ŚĆŃ\\\"", "ŚĆŃ\\u015a");
        assert!(parse(&escaped).unwrap_err().message().contains("escape"));
    }
}
