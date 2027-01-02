mod common;
use partup::{Compiled, RenderOptions, RenderView, compile, parse};

const STOCK: &str = "sketch p on xy { r=rect(18,14) } stock=extrude(p,5)";
const POCKET: &str = "sketch q on xy(5) { inset=path([-5,-3],line([5,-3]),arc([5,3],through:[8,0]),line([-5,3])) } pocket=cut(q,depth:2)";
fn model(version: u8, target: &str) -> partup::Result<Compiled> {
    let source = format!(
        r##"partdown {version} part "Colored cut wall" {{ {STOCK} {POCKET} color "#526272" {target} }}"##
    );
    compile(&parse(&source)?, &Default::default())
}
#[test]
fn cut_wall_alias_retains_actual_profile_identity_and_appearance() {
    for version in [2, 3] {
        for selector in ["inset.seg[1]", "seg[1]", "inset.seg[01]", "seg[01]"] {
            let target = format!(r##"color pocket.wall({selector}) "#e02030""##);
            let wall = model(version, &target).unwrap();
            let side = model(version, &target.replace(".wall(", ".side(")).unwrap();
            let plain = model(version, "").unwrap();
            let m = wall.model();
            assert_eq!(
                m.metadata.targeted_colors[0].0,
                [format!("pocket.wall({selector})")]
            );
            let labels = &m.metadata.color_side_labels[&(0, 0)];
            assert_eq!(labels.len(), 1);
            assert_eq!(labels, &side.model().metadata.color_side_labels[&(0, 0)]);
            assert!(m.topology.face(&format!("pocket.{}", labels[0])).is_ok());
            assert_eq!(m.measurements().solids, 1);
            assert_eq!(m.measurements().bbox_min, [-9., -7., 0.]);
            assert_eq!(m.measurements().bbox_max, [9., 7., 5.]);
            // 18×14×5 minus a two-deep rectangle 10×6 and a semicircle radius 3.
            common::verify_step_volume(m, 1140. - 9. * std::f64::consts::PI, 1e-7);
            assert_eq!(wall.export_step().unwrap(), side.export_step().unwrap());
            assert!(
                wall.warnings()
                    .iter()
                    .any(|w| w.message.contains("STEP export omits face appearance"))
            );
            let options = RenderOptions {
                view: RenderView::IsoBack,
                ..Default::default()
            };
            let painted = wall.render_png_with(&options).unwrap();
            assert_eq!(painted, side.render_png_with(&options).unwrap());
            assert_ne!(painted, plain.render_png_with(&options).unwrap());
        }
    }
}
#[test]
fn wall_indices_and_missing_profiles_are_located() {
    for version in [2, 3] {
        for target in [
            "pocket.wall(inset.seg[-1])",
            "pocket.wall(inset.seg[1.5])",
            "pocket.wall(inset.seg[1.00000000000000001])",
            "pocket.wall(inset.seg[20])",
            "pocket.wall(inset.edge[1])",
            "pocket.wall(other.seg[1])",
            "missing.wall(seg[1])",
            "pocket.wall(inset.seg[1]+inset.seg[2])",
        ] {
            let err = model(version, &format!(r##"color {target} "#e02030""##)).unwrap_err();
            assert!(err.byte_offset().is_some(), "{target}: {err}");
        }
    }
}
#[test]
fn mixed_side_wall_paint_order() {
    let wall = model(
        3,
        r##"color pocket.side(inset.seg[1]) "#d03020" color pocket.wall(inset.seg[1]) "#2030d0""##,
    )
    .unwrap();
    let final_only = model(3, r##"color pocket.side(inset.seg[1]) "#2030d0""##).unwrap();
    let first_only = model(3, r##"color pocket.side(inset.seg[1]) "#d03020""##).unwrap();
    let options = RenderOptions {
        view: RenderView::IsoBack,
        ..Default::default()
    };
    let painted = wall.render_png_with(&options).unwrap();
    assert_eq!(painted, final_only.render_png_with(&options).unwrap());
    assert_ne!(painted, first_only.render_png_with(&options).unwrap());
    assert_eq!(wall.model().metadata.targeted_colors.len(), 2);
}

#[test]
fn consumed_wall_is_still_an_error() {
    let target = r##"sketch shave_plan on xy(5) { r=rect(20,16) } shave=cut(shave_plan,depth:3)
        color pocket.wall(inset.seg[1]) "#e02030""##;
    let err = model(3, target).unwrap_err();
    assert!(err.to_string().contains("missing face pocket."), "{err}");
    assert!(err.byte_offset().is_some());
}

#[test]
fn polygon_wall_index_digits_are_retained() {
    for version in [2, 3] {
        let fixture = |target: &str| {
            let source = format!(
                r##"partdown {version} part "Polygon pocket" {{ {STOCK}
                    sketch q on xy(5) {{ inset=polygon([[-4,-2],[5,-2],[5,3],[-4,3]]) }}
                    pocket=cut(q,depth:2) color "#526272" color {target} "#e02030" }}"##
            );
            compile(&parse(&source).unwrap(), &Default::default()).unwrap()
        };
        let padded = fixture("pocket.wall(inset.edge[01])");
        let canonical = fixture("pocket.wall(inset.edge[1])");
        let side = fixture("pocket.side(inset.edge[01])");
        assert_eq!(
            padded.model().metadata.targeted_colors[0].0,
            ["pocket.wall(inset.edge[01])"]
        );
        assert_eq!(
            side.model().metadata.targeted_colors[0].0,
            ["pocket.side(inset.edge[1])"]
        );
        assert_eq!(
            padded.model().metadata.color_side_labels,
            canonical.model().metadata.color_side_labels
        );
        // Stock 18×14×5 minus rectangular recess 9×5×2.
        common::verify_step_volume(padded.model(), 1170., 1e-7);
        assert_eq!(
            padded.export_step().unwrap(),
            canonical.export_step().unwrap()
        );
        let options = RenderOptions {
            view: RenderView::IsoBack,
            ..Default::default()
        };
        assert_eq!(
            padded.render_png_with(&options).unwrap(),
            canonical.render_png_with(&options).unwrap()
        );
    }
}
