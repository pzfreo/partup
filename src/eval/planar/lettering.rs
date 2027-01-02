//! Polygonal lettering subsets of DejaVu. See fonts/LICENSE.txt and tools/font_outlines.py.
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
    let mut regions = vec![];
    let mut count = 0;
    for (advance, paths) in line {
        let mut loops = vec![];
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
        if !loops.is_empty() {
            regions.push(Region { loops });
        }
        pen += advance;
    }
    combine_glyphs(regions)
}

// Each glyph is an independently filled region. The union of their
// material, including correctly oriented holes, forms the silhouette.
fn combine_glyphs(glyphs: Vec<Region>) -> R<Region> {
    for glyph in &glyphs {
        if glyph
            .loops
            .iter()
            .any(|lp| lp.segs.len() < 3 || lp.segs.iter().any(|s| s.geom.at(0.) == s.geom.at(1.)))
        {
            return Err(Error::model("invalid text glyph outline"));
        }
        glyph.check_simple().map_err(error)?;
        glyph.profiles().map_err(error)?;
    }
    let region = Region {
        loops: glyphs
            .iter()
            .flat_map(|glyph| glyph.loops.iter().cloned())
            .collect(),
    };
    // Preserve the previous exact loop order and names whenever glyph
    // boundaries are disjoint and neither region contains a boundary
    // of the other. With disjoint boundaries, containment of a loop
    // witness distinguishes nested material from independent islands.
    let contains_boundary =
        |a: &Region, b: &Region| b.loops.iter().any(|lp| a.contains(lp.segs[0].geom.at(0.5)));
    if region.check_simple().is_ok()
        && !glyphs.iter().enumerate().any(|(i, a)| {
            glyphs[i + 1..]
                .iter()
                .any(|b| contains_boundary(a, b) || contains_boundary(b, a))
        })
    {
        Ok(region)
    } else {
        union(glyphs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn outline(points: &[[f64; 2]]) -> Loop {
        Loop {
            segs: points
                .iter()
                .zip(points.iter().cycle().skip(1))
                .map(|(&a, &b)| Seg {
                    geom: Geom::Line {
                        a: V::new(a[0], a[1]),
                        b: V::new(b[0], b[1]),
                    },
                    names: Default::default(),
                })
                .collect(),
        }
    }

    fn square(x: f64, y: f64, w: f64, h: f64) -> Region {
        Region {
            loops: vec![outline(&[[x, y], [x + w, y], [x + w, y + h], [x, y + h]])],
        }
    }

    fn area(r: &Region) -> f64 {
        r.segs()
            .map(|s| s.geom.at(0.).cross(s.geom.at(1.)) / 2.)
            .sum()
    }

    #[test]
    fn union_keeps_holes_and_material_and_refuses_malformed_glyphs() {
        let mut a = square(0., 0., 10., 10.);
        a.loops
            .push(outline(&[[3., 3.], [3., 7.], [7., 7.], [7., 3.]]));
        // Area A=84, B=36, shared filled area=20; the remaining
        // part of the hole is [3,6]x[3,7].
        let b = square(6., 2., 6., 6.);
        let combined = combine_glyphs(vec![a.clone(), b]).unwrap();
        assert!((area(&combined) - 100.).abs() < 1e-8);
        assert_eq!(combined.faces().len(), 1);
        assert_eq!(combined.faces()[0].1.len(), 1);
        let shared = combine_glyphs(vec![a.clone(), square(10., 0., 2., 10.)]).unwrap();
        assert!((area(&shared) - 104.).abs() < 1e-8);
        assert_eq!(shared.faces().len(), 1);
        // A contained second glyph is solid material, not a hole or
        // duplicate disconnected solid. A glyph inside the first
        // glyph's hole, however, is an independent island.
        let contained = combine_glyphs(vec![a.clone(), square(0.5, 0.5, 1., 1.)]).unwrap();
        assert!((area(&contained) - 84.).abs() < 1e-8);
        assert_eq!(contained.faces().len(), 1);
        let island = combine_glyphs(vec![a.clone(), square(4., 4., 1., 1.)]).unwrap();
        assert!((area(&island) - 85.).abs() < 1e-8);
        assert_eq!(island.faces().len(), 2);
        let separate = square(10.01, 0., 2., 2.);
        let exact = Region {
            loops: a.loops.iter().chain(&separate.loops).cloned().collect(),
        };
        assert_eq!(combine_glyphs(vec![a.clone(), separate]).unwrap(), exact);
        // A point-only contact must never create a connected slit or
        // bridge. Existing planar topology may preserve two separate
        // islands; verify their exact area and independently valid
        // extruded closed solids when it does.
        if let Ok(touching) = combine_glyphs(vec![a.clone(), square(10., 10., 2., 2.)]) {
            assert!((area(&touching) - 88.).abs() < 1e-8);
            let profiles = touching.profiles().unwrap();
            assert_eq!(profiles.len(), 2);
            let frame = springrep::math::Frame::new(
                springrep::math::Vec3::ZERO,
                springrep::math::Vec3::new(0., 0., 1.),
                springrep::math::Vec3::new(1., 0., 0.),
            )
            .unwrap();
            let mut body = springrep::topo::Brep::new();
            for p in profiles {
                body.append(&springrep::sweep::extrude(&p, &frame, 2., "synthetic").unwrap());
            }
            assert_eq!(body.solid_ids().count(), 2);
            assert!(springrep::check::check_each(&body).is_empty());
            assert!((springrep::measure::volume(&body) - 176.).abs() < 1e-8);
        }
        let invalid = Region {
            loops: vec![outline(&[[0., 0.], [2., 2.], [0., 2.], [2., 0.]])],
        };
        assert!(combine_glyphs(vec![invalid, a]).is_err());
    }
}
