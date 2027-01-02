mod common;
use partup::{Compiled, RenderOptions, RenderView, compile, parse};
use std::collections::BTreeMap;

fn part(version: u8, finish: f64, body: &str) -> partup::Result<Compiled> {
    let source = format!(
        r##"partdown {version} part "Painted fixture" {{
        param finish:count=0 in 0..3
        color "#806030"
        let underside=[0mm,0mm,0mm]
        let cap=[0,0,3mm]
        let wall=[7mm,0,1.5mm]
        sketch p on xy {{ r=rect(14,10) }} stock=extrude(p,3)
        {body}
    }}"##
    );
    compile(
        &parse(&source)?,
        &BTreeMap::from([("finish".into(), finish)]),
    )
}

#[test]
fn indexed_near_preserves_real_targets_order_and_rendering() {
    for version in [2, 3] {
        for (finish, top, side) in [
            (0, "underside", "underside"),
            (1, "cap", "underside"),
            (2, "underside", "wall"),
            (3, "cap", "wall"),
        ] {
            let candidate = part(
                version,
                finish as f64,
                r##"
              color stock.near([underside,cap,underside,cap][finish]) "#ed2010"
              color stock.near([underside,underside,wall,wall][finish]) "#1030ed"
              color stock.bottom "#208030"
            "##,
            )
            .unwrap();
            let literal = part(
                version,
                finish as f64,
                &format!(
                    r##"
              color stock.near({top}) "#ed2010"
              color stock.near({side}) "#1030ed"
              color stock.bottom "#208030"
            "##
                ),
            )
            .unwrap();
            let m = candidate.model();
            assert_eq!(
                m.metadata.color_points_mm,
                literal.model().metadata.color_points_mm
            );
            assert_eq!(
                m.metadata.color_points_mm[&(0, 0)],
                if finish == 1 || finish == 3 {
                    [0., 0., 3.]
                } else {
                    [0., 0., 0.]
                }
            );
            assert_eq!(
                m.metadata.color_points_mm[&(1, 0)],
                if finish >= 2 {
                    [7., 0., 1.5]
                } else {
                    [0., 0., 0.]
                }
            );
            assert_eq!(
                m.metadata.targeted_colors,
                literal.model().metadata.targeted_colors
            );
            assert_eq!(m.measurements().solids, 1);
            assert_eq!(m.measurements().bbox_min, [-7., -5., 0.]);
            assert_eq!(m.measurements().bbox_max, [7., 5., 3.]);
            // 14×10×3 geometry is independent of paint.
            common::verify_step_volume(m, 420., 1e-8);
            for view in [RenderView::Top, RenderView::Right, RenderView::Bottom] {
                let options = RenderOptions {
                    view,
                    ..Default::default()
                };
                let png = candidate.render_png_with(&options).unwrap();
                assert_eq!(png, literal.render_png_with(&options).unwrap());
                let pixels = image::load_from_memory(&png).unwrap().to_rgb8();
                let [r, g, b] = pixels
                    .get_pixel(pixels.width() / 2, pixels.height() / 2)
                    .0
                    .map(u16::from);
                match view {
                    RenderView::Top => assert_eq!(r > 2 * g, finish == 1 || finish == 3),
                    RenderView::Right => assert_eq!(b > 2 * r, finish >= 2),
                    RenderView::Bottom => assert!(g > 2 * r && g > 2 * b),
                    _ => unreachable!(),
                }
            }
        }
    }
}

#[test]
fn approximate_curved_witness_uses_existing_color_resolution() {
    for version in [2, 3] {
        let source = |point: &str| {
            format!(
                r##"partdown {version} part "Rounded paint" {{
            let round=[6.414,4.414,1.5] let hidden=[0,0,0]
            sketch p on xy {{ r=rect(14,10,corner:2) }} stock=extrude(p,3)
            color stock.near({point}) "#ea4020"
            color stock.bottom "#2050a0"
        }}"##
            )
        };
        let indexed = compile(
            &parse(&source("[hidden,round][1]")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let literal = compile(
            &parse(&source("[6.414,4.414,1.5]")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert_eq!(
            indexed.model().metadata.color_points_mm,
            literal.model().metadata.color_points_mm
        );
        assert_eq!(indexed.render_png().unwrap(), literal.render_png().unwrap());
        // Four square corner areas replaced by quarter circles.
        common::verify_step_volume(
            indexed.model(),
            3. * (140. - 4. * (4. - std::f64::consts::PI)),
            1e-7,
        );
    }
}

#[test]
fn invalid_indexed_points_are_located() {
    for version in [2, 3] {
        for point in [
            "[cap,wall][-1]",
            "[cap,wall][2]",
            "[cap,wall][0.5]",
            "[cap,wall][1mm]",
            "[cap,missing][0]",
            "[cap,[1,2]][0]",
            "[cap,[1,2,3,4]][0]",
            "[cap,[0,0,1deg]][0]",
        ] {
            let source = format!(r##"color stock.near({point}) "#ed2010""##);
            let err = part(version, 0., &source).unwrap_err();
            assert!(err.byte_offset().is_some(), "{point}: {err}");
        }
        for value in ["8", "[1,2]", "[1,2,3,4]", "[1,2,1deg]"] {
            let source =
                format!(r##"let wrong={value} color stock.near([cap,wrong][0]) "#ed2010""##);
            let err = part(version, 0., &source).unwrap_err();
            assert!(err.byte_offset().is_some(), "{value}: {err}");
        }
        let literal = part(version, 0., r##"color stock.near([0,0,3]) "#ed2010""##).unwrap();
        let mixed = part(
            version,
            0.,
            r##"color stock.near([wall,[0,0,3mm]][1]) "#ed2010""##,
        )
        .unwrap();
        assert_eq!(
            mixed.model().metadata.color_points_mm,
            literal.model().metadata.color_points_mm
        );
        assert_eq!(mixed.render_png().unwrap(), literal.render_png().unwrap());
        let err = part(
            version,
            0.,
            r##"color missing.near([cap,wall][0]) "#ed2010""##,
        )
        .unwrap_err();
        assert!(err.to_string().contains("unknown color target"));
    }
}
