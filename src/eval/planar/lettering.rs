//! Polygonal ASCII subsets of DejaVu. See fonts/LICENSE.txt and tools/font_outlines.py.
use super::*;
use std::sync::OnceLock;

type Glyph = (f64, Vec<Vec<[f64; 2]>>);
type Face = (f64, BTreeMap<char, Glyph>);

fn face(font: &str) -> R<&'static Face> {
    static BOLD: OnceLock<Face> = OnceLock::new();
    static SANS: OnceLock<Face> = OnceLock::new();
    static SERIF: OnceLock<Face> = OnceLock::new();
    let (cell, data) = match font {
        "bold" => (&BOLD, include_str!("../../../fonts/bold.json")),
        "sans" => (&SANS, include_str!("../../../fonts/sans.json")),
        "serif" => (&SERIF, include_str!("../../../fonts/serif.json")),
        _ => {
            return Err(Error::model(format!(
                "unavailable text font {font} (use bold, sans, or serif)"
            )));
        }
    };
    Ok(cell.get_or_init(|| serde_json::from_str(data).expect("invalid embedded font")))
}

pub(super) fn region(text: &str, font: &str, height: f64, at: V, align: TextAlign) -> R<Region> {
    let (cap, glyphs) = face(font)?;
    if text.trim().is_empty() || text.chars().count() > 64 {
        return Err(Error::model(
            "text requires 1 to 64 characters and visible lettering",
        ));
    }
    let line = text
        .chars()
        .map(|ch| {
            glyphs
                .get(&ch)
                .ok_or_else(|| Error::model(format!("unsupported text character {ch:?}")))
        })
        .collect::<R<Vec<_>>>()?;
    let scale = height / cap;
    let advance = line.iter().map(|g| g.0).sum::<f64>();
    let mut pen = match align {
        TextAlign::Left => 0.,
        TextAlign::Center => -advance / 2.,
        TextAlign::Right => -advance,
    };
    let mut loops = vec![];
    let mut count = 0;
    for (advance, paths) in line {
        for path in paths {
            count += path.len();
            if count > 4096 {
                return Err(Error::model("text outline segment limit"));
            }
            let point = |[x, y]: [f64; 2]| at + V::new(x + pen, y) * scale;
            let segs = path
                .iter()
                .zip(path.iter().cycle().skip(1))
                .map(|(&a, &b)| Seg {
                    geom: Geom::Line {
                        a: point(a),
                        b: point(b),
                    },
                    names: Default::default(),
                })
                .collect();
            loops.push(Loop { segs });
        }
        pen += advance;
    }
    let region = Region { loops };
    region.check_simple().map_err(error)?;
    Ok(region)
}
