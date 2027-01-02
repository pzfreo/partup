mod common;
use partup::{evaluate, parse};

#[test]
fn skew_rail_preserves_its_normal_start_section_and_chord_spline_volume() {
    // Equal chord lengths of five. A +Z unit first derivative and natural
    // end condition solve the independent tridiagonal system:
    // M0=(108/175,0,-24/175), M1=(-18/35,0,6/175), M2=0.
    // Integrating the norm of the piecewise quadratic derivative with
    // composite Simpson integration (10000 steps per span) yields the
    // rail length 10.3764558421925. The centred 0.5 × 0.4 rectangle
    // transported normally along this embedded narrow planar rail has
    // volume area × length, 2.0752911684385.
    let expected = 2.0752911684385;
    for version in [2, 3] {
        for sign in [1, -1] {
            let text = format!(
                "partdown {version} part \"Skew rail\" {{ sketch cross on xy {{ outline=rect(0.5,0.4) }} rib=sweep(cross,along:spline([[0,0,0],[{},0,4],[0,0,8]])) }}",
                3 * sign
            );
            let model = evaluate(&parse(&text).unwrap(), &Default::default()).unwrap();
            assert!(
                (model.measurements().volume - expected).abs() < 0.01,
                "{}",
                model.measurements().volume
            );
            let brep = common::verify_step_volume(&model, expected, 0.01);
            assert_eq!(brep.solid_ids().count(), 1);
        }
    }
}

#[test]
fn translated_section_and_reverse_normal_preserve_the_same_volume() {
    // Rail and section are shifted in XY, and the directed normal
    // follows the negative initial Z advance. Same isometric rail.
    let text = "partdown 3 part \"Downward rail\" { sketch cross on xy(10) { outline=rect(0.5,0.4,center:[4,3]) } rib=sweep(cross,along:spline([[4,3,10],[7,3,6],[4,3,2]])) }";
    let model = evaluate(&parse(text).unwrap(), &Default::default()).unwrap();
    let brep = common::verify_step_volume(&model, 2.0752911684385, 0.01);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn in_plane_rigid_rotation_does_not_change_rectangular_sweep_law() {
    // Rotate the entire independent equal-chord rail and profile by
    // cos=3/5, sin=4/5 around Z. 0.5 × 0.4 remains a rectangle,
    // so the same centreline length and 2.0752911684385 volume apply.
    let src = "partdown 3 part \"Rigidly rotated skew rail\" { sketch cross on xy { p=polygon([[-0.01,0.32],[-0.31,-0.08],[0.01,-0.32],[0.31,0.08]]) } rib=sweep(cross,along:spline([[0,0,0],[1.8,2.4,4],[0,0,8]])) }";
    let model = evaluate(&parse(src).unwrap(), &Default::default()).unwrap();
    let brep = common::verify_step_volume(&model, 2.0752911684385, 0.01);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn tiny_translated_rectangle_keeps_its_rigid_rotation_invariant() {
    // 0.00068 × 0.00052 section translated by X=1234.5 and rotated
    // in the plane with cos=3/5, sin=4/5. Representing the translated
    // decimal vertices perturbs the normalized edge dot by only the
    // coordinate-scale arithmetic uncertainty. The section is retained
    // as written; its independent rail length remains 10.3764558422.
    let src = "partdown 3 part \"Small translated rotated rail\" { sketch cross on xy { p=polygon([[1234.499996,0.000428],[1234.499588,-0.000116],[1234.500004,-0.000428],[1234.500412,0.000116]]) } rib=sweep(cross,along:spline([[1234.5,0,0],[1236.3,2.4,4],[1234.5,0,8]])) }";
    let expected = 0.00068 * 0.00052 * 10.3764558421925;
    let model = evaluate(&parse(src).unwrap(), &Default::default()).unwrap();
    assert!(
        (model.measurements().volume - expected).abs() < expected * 0.01,
        "{} vs {expected}",
        model.measurements().volume
    );
    let brep = common::verify_step_volume(&model, expected, expected * 0.01);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn jointly_translated_rotated_rectangle_has_one_clamped_sweep_law() {
    // Exact decimal corners come from half-edges (0.126, 0.168) and
    // (-0.2896, 0.2172), so the dot product vanishes and the area is
    // 0.42*0.724. Both coordinates have large nonzero translations.
    // The independent equal-chord clamped rail length is 10.3764558421925.
    let src = "partdown 3 part \"Two-coordinate translation\" { sketch cross on xy { p=polygon([[12295.353349,9009.780893],[12295.605349,9010.116893],[12295.026149,9010.551293],[12294.774149,9010.215293]]) } rail=sweep(cross,along:spline([[12295.189749,9010.166093,0],[12298.189749,9010.166093,4],[12295.189749,9010.166093,8]])) }";
    let expected = 0.42 * 0.724 * 10.3764558421925;
    let model = evaluate(&parse(src).unwrap(), &Default::default()).unwrap();
    let brep = common::verify_step_volume(&model, expected, expected * 0.01);
    assert_eq!(brep.solid_ids().count(), 1);
}

#[test]
fn slender_translated_rectangle_uses_exact_joint_recognition() {
    // Half edges (0.408,0.544) and (-.0008,.0006) are exactly
    // orthogonal. The large independent translations make the
    // short edge's represented angular error nonconservative.
    // Section area 1.36*.002 times the independent equal-chord length.
    let src = "partdown 3 part \"Slender translated section\" { sketch p on xy { a=polygon([[2798308.0668,8484780.0524],[2798308.8828,8484781.1404],[2798308.8812,8484781.1416],[2798308.0652,8484780.0536]]) } body=sweep(p,along:spline([[2798308.474,8484780.597,0],[2798311.474,8484780.597,4],[2798308.474,8484780.597,8]])) }";
    let expected = 1.36 * 0.002 * 10.3764558421925;
    let m = evaluate(&parse(src).unwrap(), &Default::default()).unwrap();
    // This targeted high-aspect-ratio regression exercises the checked
    // model's analytic volume; ordinary translated controls above also
    // exercise full STEP readback.
    common::assert_close(m.measurements().volume, expected, expected * 0.01);
    assert_eq!(m.measurements().solids, 1);
}
