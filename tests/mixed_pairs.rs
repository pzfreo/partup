mod common;
use partup::{Model, evaluate, parse};

fn model(version: u8, points: &str) -> partup::Result<Model> {
    let source = format!(
        "partdown {version} part \"Ordered drilling\" {{
        let a=[-7mm,4mm] let b=[6,-4] let scalar=3 let angle_pair=[1deg,4] let triple=[1,2,3] let rows=[[1,2],[3,4]]
        sketch p on yz(-2) {{ r=rect(24,20) }} stock=extrude(p,5)
        holes=hole(stock.end,at:{points},d:2)
        frame axes=axis(holes,at:stock.end)
    }}"
    );
    evaluate(&parse(&source)?, &Default::default())
}

#[test]
fn mixed_order_on_side_plane() {
    for version in [2, 3] {
        for points in [
            "[a,[3,5],b,[-4,-5]]",
            "[[-7,4],[3,5],b,[-4,-5]]",
            "[[-7,4],[3,5],[6,-4],[-4,-5]]",
        ] {
            let m = model(version, points).unwrap();
            let measurements = m.measurements();
            assert_eq!(measurements.solids, 1);
            assert_eq!(measurements.bbox_min, [-2., -12., -10.]);
            assert_eq!(measurements.bbox_max, [3., 12., 10.]);
            let frames = &m.frame_sets["axes"];
            assert_eq!(frames.len(), 4);
            for (frame, [u, v]) in frames
                .iter()
                .zip([[-7., 4.], [3., 5.], [6., -4.], [-4., -5.]])
            {
                assert_eq!(frame.origin, [3., u, v]);
                assert_eq!(frame.z, [1., 0., 0.]);
            }
            // 24 × 20 × 5 stock less four π × 1² × 5 through bores.
            common::verify_step_volume(&m, 2400. - 20. * std::f64::consts::PI, 1e-6);
        }
    }
}

#[test]
fn reject_invalid_mixed_entries() {
    for version in [2, 3] {
        for points in [
            "[missing,[1,5]]",
            "[scalar,[1,5]]",
            "[triple,[1,5]]",
            "[[1,5],triple]",
            "[angle_pair,[1,5]]",
            "[missing]",
            "[scalar]",
            "[triple]",
            "[rows,[1,5]]",
            "[a,[1,2,3]]",
            "[a,[[1,2],[3,4]]]",
            "[a,[1deg,5]]",
        ] {
            let err = model(version, points).unwrap_err();
            assert!(err.byte_offset().is_some(), "{points}: {err}");
        }
    }
}

#[test]
fn singleton_named_pair() {
    for version in [2, 3] {
        let m = model(version, "[a]").unwrap();
        assert_eq!(m.frame_sets["axes"].len(), 1);
        assert_eq!(m.frame_sets["axes"][0].origin, [3., -7., 4.]);
        common::verify_step_volume(&m, 2400. - 5. * std::f64::consts::PI, 1e-6);
    }
}
