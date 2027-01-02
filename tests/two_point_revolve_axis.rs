mod common;
use partup::{compile, parse};
use std::f64::consts::PI;

#[test]
fn translated_planar_axis_is_invariant_under_endpoint_reversal() {
    // In YZ, the line through u=-2..3 at v=7 is world
    // X=0,Z=7. The rectangle gives an annulus r=2..4,
    // axial length5 and volume60π, regardless of endpoint order.
    for version in [2, 3] {
        for axis in ["[[-2,7],[3,7]]", "[[3,7],[-2,7]]", "[[-8,7],[-7,7]]"] {
            let src = format!(
                "partdown {version} part \"Translated axis\" {{ sketch s on yz {{ p=rect(5,2,center:[-1.5,10]) }} body=revolve(s,axis:{axis}) }}"
            );
            let c = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
            assert_eq!(c.topology().solids, 1);
            let m = c.model().measurements();
            common::assert_close(m.volume, 60. * PI, 1e-7);
            for (a, b) in m.bbox_min.into_iter().zip([-4., -4., 3.]) {
                common::assert_close(a, b, 1e-8);
            }
            for (a, b) in m.bbox_max.into_iter().zip([4., 1., 11.]) {
                common::assert_close(a, b, 1e-8);
            }
            common::verify_step_text_volume(&c.export_step().unwrap(), 60. * PI, 1e-7);
        }
    }
}

#[test]
fn subtractive_revolution_uses_the_same_shifted_axis() {
    let src = "partdown 3 part \"Translated cavity\" {
       sketch s on yz { p=rect(7,6,center:[-1.5,10]) }
       stock=revolve(s,axis:x,at:7)
       sketch t on yz { p=rect(5,2,center:[-1.5,10]) }
       hollow=cut(t,axis:[[-2,7],[3,7]])
    }";
    let c = compile(&parse(src).unwrap(), &Default::default()).unwrap();
    assert_eq!(c.topology().solids, 1);
    common::assert_close(c.model().measurements().volume, 192. * PI, 1e-7);
    common::verify_step_text_volume(&c.export_step().unwrap(), 192. * PI, 1e-7);
}

#[test]
fn malformed_two_point_axis_is_located() {
    for options in [
        "axis:[[1,7],[1,7]]",
        "axis:[[1,7],[2,7],[3,7]]",
        "axis:[[1 sec,7],[2,7]]",
        "axis:[[1,7],[2,7]],at:1",
        "axis:[[1,7],[2,7]],angle:90 deg",
    ] {
        let src = format!(
            "partdown 3 part \"Invalid axis\" {{ sketch s on yz {{ p=rect(5,2,center:[-1.5,10]) }} body=revolve(s,{options}) }}"
        );
        let err = match parse(&src) {
            Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            Err(e) => e,
        };
        assert!(err.byte_offset().is_some());
    }
}

#[test]
fn existing_indexed_axis_vector_retains_its_scalar_selection() {
    let source = "partdown 3 part \"Existing selected vector\" { sketch s on xy { p=rect(4,1,center:[0,2]) } body=revolve(s,axis:[[1,0],[0,1]][0]) }";
    let c = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    common::assert_close(c.model().measurements().volume, 16. * PI, 1e-7);
    common::verify_step_text_volume(&c.export_step().unwrap(), 16. * PI, 1e-7);
}

#[test]
fn oblique_local_axis_reuses_existing_in_plane_revolution_basis() {
    // Axis (2,-1)+t*(3/5,4/5), radial direction (-4/5,3/5).
    // The independent polygon is t=-2..3, r=1..3. The resulting
    // complete annular cylinder has volume5π*(9−1)=40π.
    let source = "partdown 3 part \"Oblique local axis\" { sketch s on xy { p=polygon([[0,-2],[3,2],[1.4,3.2],[-1.6,-0.8]]) } body=revolve(s,axis:[[2,-1],[5,3]],angle:-360 deg) }";
    let c = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    common::assert_close(c.model().measurements().volume, 40. * PI, 1e-7);
    common::verify_step_text_volume(&c.export_step().unwrap(), 40. * PI, 1e-7);
}

#[test]
fn distant_axis_endpoints_preserve_local_geometry_in_either_order() {
    // Axial length .3, radial interval 3..9 about y=2.
    // The two-point axis is independent of its chosen endpoints.
    for version in [2, 3] {
        for axis in [
            "[[1,2],[10000000000000000,2]]",
            "[[10000000000000000,2],[1,2]]",
            "[[10000000000000000,2],[20000000000000000,2]]",
        ] {
            let src = format!(
                "partdown {version} part \"Distant axis\" {{ sketch s on xy {{ p=rect(0.3,6,center:[2.35,8]) }} body=revolve(s,axis:{axis}) }}"
            );
            let c = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
            common::assert_close(c.model().measurements().volume, 21.6 * PI, 1e-7);
            common::verify_step_text_volume(&c.export_step().unwrap(), 21.6 * PI, 1e-7);
        }
    }
}

#[test]
fn distant_oblique_axis_endpoints_preserve_local_geometry() {
    // P=(2,-1), e=(3/5,4/5), n=(-4/5,3/5).
    // The polygon has t=-2..3, radial interval 1..3.
    for axis in [
        "[[2,-1],[6000000002,7999999999]]",
        "[[6000000002,7999999999],[2,-1]]",
        "[[6000000002,7999999999],[12000000002,15999999999]]",
    ] {
        let src = format!(
            "partdown 3 part \"Distant oblique axis\" {{ sketch s on xz {{ p=polygon([[0, -2],[3,2],[1.4,3.2],[-1.6,-0.8]]) }} body=revolve(s,axis:{axis}) }}"
        );
        let c = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
        common::assert_close(c.model().measurements().volume, 40. * PI, 1e-7);
        common::verify_step_text_volume(&c.export_step().unwrap(), 40. * PI, 1e-7);
    }
}
