mod common;
use partup::{compile, parse};
use springrep::geom::Surface;
use std::f64::consts::PI;

fn checked(source: &str, volume: f64, radii: &[f64]) {
    let m = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.topology().solids, 1);
    common::assert_close(m.model().measurements().volume, volume, 1e-7);
    let brep = common::verify_step_text_volume(&m.export_step().unwrap(), volume, 1e-7);
    let mut actual: Vec<_> = brep
        .face_ids()
        .filter_map(|id| match &brep.face(id).surface {
            Surface::Cylinder(c) => Some(c.radius),
            _ => None,
        })
        .collect();
    actual.sort_by(f64::total_cmp);
    assert_eq!(actual.len(), radii.len());
    for (&a, &r) in actual.iter().zip(radii) {
        common::assert_close(a, r, 1e-8);
    }
}

#[test]
fn two_isolated_mixed_corner_pairs_retain_largest_feasible_cent() {
    // Rectangle x=-10..3, y=±4.5, circle center (5,0), R4.
    // At the upper and lower returns the convex setback is r and
    // the exterior-circle tangent centre has x=3+r and
    // |y|=sqrt(12+12r). D(r)=4.5-r-sqrt(12+12r).
    // D(.40)=.00121969 >0, D(.41)=-.02339276 <0. The four
    // affected corners retain .40, left convex corners retain 1.2.
    // Oriented line/arc Green integral from independent tangent
    // centers is 156.92691025255579 mm², times thickness3.
    for version in [2, 3] {
        for plane in ["xy", "yz"] {
            let src = format!(
                "partdown {version} part \"Independent circle returns\" {{ sketch s on {plane} {{ p=round(rect(13,9,center:[-3.5,0])+circle(r:4,center:[5,0]),1.2) }} body=extrude(s,3) }}"
            );
            checked(
                &src,
                470.78073075766736,
                &[0.4, 0.4, 0.4, 0.4, 1.2, 1.2, 4.],
            );
        }
    }
}

fn double_notch(width_a: f64, width_b: f64) -> String {
    let (a, b) = (-5., 5.);
    format!(
        "[[-15,-8],[15,-8],[15,8],[{},8],[{},3],[{},3],[{},8],[{},8],[{},3],[{},3],[{},8],[-15,8]]",
        b + width_b / 2.,
        b + width_b / 2.,
        b - width_b / 2.,
        b - width_b / 2.,
        a + width_a / 2.,
        a + width_a / 2.,
        a - width_a / 2.,
        a - width_a / 2.
    )
}

#[test]
fn independent_disconnected_conflicts_can_have_different_cent_limits() {
    // Two notches of widths .73 and .97 on a 30×16 stock; each
    // needs two equal setbacks at its bottom. The allowed radii
    // are .36 and .48, independently, and eight convex corners .8.
    // A right-angle fillet changes area by (1−π/4)r².
    let area = 480. - 5. * (0.73 + 0.97)
        + (1. - PI / 4.) * (2. * 0.36_f64.powi(2) + 2. * 0.48_f64.powi(2) - 8. * 0.8_f64.powi(2));
    let points = double_notch(0.73, 0.97);
    let src = format!(
        "partdown 3 part \"Two independent notches\" {{ sketch s on xy {{ p=round(polygon({points}),0.8) }} body=extrude(s,2) }}"
    );
    checked(
        &src,
        area * 2.,
        &[
            0.36, 0.36, 0.48, 0.48, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8,
        ],
    );
    // One constraint at exact cent equality remains unresolved.
    let points = double_notch(0.73, 0.8);
    let src = format!(
        "partdown 3 part \"Unresolved equality\" {{ sketch s on xy {{ p=round(polygon({points}),0.85) }} body=extrude(s,2) }}"
    );
    assert!(
        compile(&parse(&src).unwrap(), &Default::default())
            .unwrap_err()
            .byte_offset()
            .is_some()
    );
}
