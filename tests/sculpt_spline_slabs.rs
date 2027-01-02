mod common;

use partup::{compile, parse};

// Equal chord lengths sqrt(5) make the four not-a-knot stations have
// equal parameter intervals. Their cubic has linear x and
// y(x)=1/2−7x/12+x³/12. Closing it along y=−2 gives area 15 mm²,
// first moment in x −2.4 mm³ and first moment in y −10.742857 mm³.
const OUTLINE: &str = "path([-3,0],spline([[-1,1],[1,0],[3,1]]),line([3,-2]),line([-3,-2]))";
const REVERSED: &str = "path([3,1],spline([[1,0],[-1,1],[-3,0]]),line([-3,-2]),line([3,-2]))";

fn sampled(source: &str) -> partup::Compiled {
    compile(&parse(source).unwrap(), &Default::default()).unwrap()
}

#[test]
fn centered_cubic_slab_preserves_area_and_centroid_in_both_versions() {
    for version in [2, 3] {
        let source = format!(
            "partdown {version} part \"Cubic slab\" {{body=sculpt([slab({OUTLINE},2,on:xy)],blend:0,detail:0.12)}}"
        );
        let compiled = sampled(&source);
        let m = compiled.model().measurements();
        assert_eq!(compiled.topology().solids, 1);
        common::assert_close(m.volume, 30., 0.9);
        common::assert_close(m.centroid[0], -0.16, 0.06);
        common::assert_close(m.centroid[1], -0.7161904761904762, 0.06);
        common::assert_close(m.centroid[2], 0., 0.06);
        for (actual, expected) in m.bbox_min.into_iter().zip([-3., -2., -1.]) {
            common::assert_close(actual, expected, 0.15);
        }
        let ymax = 0.5 + (7_f64 / 3.).sqrt() * 7. / 18.;
        for (actual, expected) in m.bbox_max.into_iter().zip([3., ymax, 1.]) {
            common::assert_close(actual, expected, 0.15);
        }
    }
}

#[test]
fn reversed_cubic_boundary_has_same_filled_region() {
    let source = format!(
        "partdown 3 part \"Reverse cubic\" {{body=sculpt([slab({REVERSED},2,on:xy)],blend:0,detail:0.12)}}"
    );
    let compiled = sampled(&source);
    assert_eq!(compiled.topology().solids, 1);
    let m = compiled.model().measurements();
    common::assert_close(m.volume, 30., 0.9);
    common::assert_close(m.centroid[0], -0.16, 0.06);
    common::assert_close(m.centroid[1], -0.7161904761904762, 0.06);
}

#[test]
fn turned_mirrored_spline_slabs_keep_separate_material() {
    // Turn about Z by 90°, then translate X=10, Y=−1. The local
    // y range [−2,ymax] maps to x range [10−ymax,12]. Reflection
    // about X=0 gives a separate slab with the same volume.
    let source = format!(
        "partdown 3 part \"Pair cubic\" {{body=sculpt([slab({OUTLINE},2,on:xy,turn:[0 deg,0 deg,90 deg],at:[10,-1,0],pair:true)],blend:0,detail:0.16)}}"
    );
    let compiled = sampled(&source);
    let m = compiled.model().measurements();
    assert_eq!(compiled.topology().solids, 2);
    common::assert_close(m.volume, 60., 1.8);
    for (actual, expected) in m.bbox_min.into_iter().zip([-12., -4., -1.]) {
        common::assert_close(actual, expected, 0.2);
    }
    for (actual, expected) in m.bbox_max.into_iter().zip([12., 2., 1.]) {
        common::assert_close(actual, expected, 0.2);
    }
    let b = common::verify_step_text_volume(&compiled.export_step().unwrap(), m.volume, 1e-5);
    assert_eq!(b.solid_ids().count(), 2);
}

#[test]
fn crossed_spline_outline_is_diagnosed() {
    let source = r#"partdown 3 part "Crossed spline slab" {body=sculpt([slab(path([-3,0],spline([[-1,1],[1,0],[3,1]]),line([-3,1]),line([3,-2])),2,on:xy)],blend:0,detail:0.12)}"#;
    let error = compile(&parse(source).unwrap(), &Default::default()).unwrap_err();
    assert!(error.byte_offset().is_some());
}
