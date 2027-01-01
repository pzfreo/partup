mod common;

use partup::{compile, parse};
use springrep::geom::Surface;
use std::f64::consts::PI;

fn rounded(source: &str, volume: f64, expected_radii: &[f64]) {
    let compiled = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    let measurements = compiled.model().measurements();
    assert_eq!(compiled.topology().solids, 1);
    common::assert_close(measurements.volume, volume, 1e-7);
    let brep = common::verify_step_text_volume(&compiled.export_step().unwrap(), volume, 1e-7);
    let mut radii: Vec<_> = brep
        .face_ids()
        .filter_map(|f| match &brep.face(f).surface {
            Surface::Cylinder(c) => Some(c.radius),
            _ => None,
        })
        .collect();
    radii.sort_by(f64::total_cmp);
    assert_eq!(radii.len(), expected_radii.len());
    for (&actual, &expected) in radii.iter().zip(expected_radii) {
        common::assert_close(actual, expected, 1e-8);
    }
}

#[test]
fn two_conflicting_concave_corners_share_largest_feasible_cent_radius() {
    // Straight notch width .73; opposing 90° setbacks sum to 2r.
    // .36 leaves .01 mm while .37 overlaps. Other six convex corners
    // retain .8. Area subtracts the notch and convex losses and adds
    // the two concave fillets, each (1−π/4)r².
    let volume =
        3. * (192. - 0.73 * 5. + (1. - PI / 4.) * (2. * 0.36_f64.powi(2) - 6. * 0.8_f64.powi(2)));
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Independent paired notch" {{
          sketch s on xy {{ p=polygon([[-8,-6],[8,-6],[8,6],[0.365,6],[0.365,1],[-0.365,1],[-0.365,6],[-8,6]]) q=round(p,0.8) }}
          body=extrude(s,3)
        }}"#
        );
        rounded(&source, volume, &[0.36, 0.36, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8]);
    }
}

#[test]
fn boolean_joined_notch_and_non_xy_plane_use_same_local_constraint() {
    // The three rectangles yield the exact same U boundary as the
    // polygon fixture. YZ placement changes orientation, not the area.
    let volume =
        3. * (192. - 0.73 * 5. + (1. - PI / 4.) * (2. * 0.36_f64.powi(2) - 6. * 0.8_f64.powi(2)));
    let source = r#"partdown 3 part "Independent joined notch" {
      sketch s on yz { base=rect(16,7,center:[0,-2.5]) left=rect(7.635,9,center:[-4.1825,1.5]) right=rect(7.635,9,center:[4.1825,1.5]) q=round(base+left+right,0.8) }
      body=extrude(s,3)
    }"#;
    rounded(source, volume, &[0.36, 0.36, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8]);
}

#[test]
fn different_corner_angles_use_tangent_setbacks_not_half_width() {
    // The .73 mm shared notch line has turns π/2 and atan2(4,3),
    // whose setbacks sum to 1.5r: .48 fits, .49 overlaps. The
    // trapezoidal notch area is 4*(.73+3.73)/2. Its surrounding
    // convex and concave turn contributions use r²(tan(|θ|/2)-|θ|/2).
    let theta = 4_f64.atan2(3.);
    let short = 0.5 - theta / 2.;
    let right = 1. - PI / 4.;
    let area = 192. - 4. * (0.73 + 3.73) / 2. + 0.48_f64.powi(2) * (right + short)
        - 0.8_f64.powi(2) * (5. * right + short);
    let source = r#"partdown 2 part "Independent unequal paired notch" {
      sketch s on xy { p=polygon([[-8,-6],[8,-6],[8,6],[3.365,6],[0.365,2],[-0.365,2],[-0.365,6],[-8,6]]) q=round(p,0.8) }
      body=extrude(s,3)
    }"#;
    rounded(
        source,
        area * 3.,
        &[0.48, 0.48, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8],
    );
}

#[test]
fn line_and_arc_corner_on_shared_line_reduces_only_local_pair() {
    // The top concave line/circle join lies .3 below the convex corner.
    // Equal-r tangent gap is 4.3-r-sqrt(16+16r): .10 fits, .11 overlaps.
    // The centers are (.1,6.895235392680606) and (-.1,6.9).
    // Oriented Green integral over original lines/R5 circle and both
    // fillet arcs yields the following volume at thickness 2.
    let source = r#"partdown 2 part "Independent mixed tangent pair" {
      sketch s on xy { a=rect(10,14,center:[-5,0]) b=circle(r:5,center:[3,2.7]) q=round(a+b,0.6) }
      body=extrude(s,2)
    }"#;
    rounded(
        source,
        414.73892678578363,
        &[0.1, 0.1, 0.6, 0.6, 0.6, 0.6, 5.],
    );
}

#[test]
fn exact_feasible_circle_pair_keeps_requested_radius() {
    // Radius 4 circles separated by 5; external offset centers are
    // ±sqrt(4.75²−2.5²). The original circular arcs have sweep
    // 2π−2acos(2.5/4.75), and the .75 inserted arcs the opposite turn.
    // The oriented circular Green integral times thickness 2 is exact.
    let source = r#"partdown 3 part "Feasible circle pair" {
      sketch s on xy { a=circle(r:4,center:[-2.5,0]) b=circle(r:4,center:[2.5,0]) q=round(a+b,0.75) }
      body=extrude(s,2)
    }"#;
    rounded(source, 175.1453692458134, &[0.75, 0.75, 4., 4.]);
}

#[test]
fn exact_cent_tangent_equality_remains_unestablished() {
    // The .8-wide notch has exact shared-edge threshold .4. The source
    // evidence distinguishes positive remnants between adjacent cents,
    // not policy at exact equality. Preserve a located failure.
    let source = r#"partdown 3 part "Unresolved touching fillets" {
      sketch s on xy { p=polygon([[-8,-6],[8,-6],[8,6],[0.4,6],[0.4,1],[-0.4,1],[-0.4,6],[-8,6]]) q=round(p,0.85) }
      body=extrude(s,3)
    }"#;
    assert!(
        compile(&parse(source).unwrap(), &Default::default())
            .unwrap_err()
            .byte_offset()
            .is_some()
    );
}

#[test]
fn linked_arc_and_line_constraints_remain_unresolved() {
    // The notch has half-width .62 and a circle radius 6.4. Its two
    // external concave fillet centres at requested radius .93 have
    // lateral coordinates .31 and -.31, reversing the contact order
    // along the upper circular carrier. Independently, the left
    // straight join lies only 6.62-sqrt(6.4²-.62²) above the circle.
    // Reducing the straight constraint can also change the arc conflict.
    // The source evidence gives no rule for that linked traversal.
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Coupled notch constraints" {{
             sketch s on yz {{ frame=polygon([[-12,-9],[11,-9],[11,10.8],[0.62,10.8],[0.62,-1],[-0.62,-1],[-0.62,6.62],[-12,6.62]]) insert=circle(r:6.4) body=round(frame+insert,0.93) }}
             prism=extrude(s,3)
            }}"#
        );
        assert!(
            compile(&parse(&source).unwrap(), &Default::default())
                .unwrap_err()
                .byte_offset()
                .is_some()
        );
    }
}
