mod common;
use partup::{Model, evaluate, parse};

const STOCK: &str = "sketch p on yz(-11) { r=rect(28,24) } stock=extrude(p,7)";
fn model(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Mounts\" {{ {STOCK} {body} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn ordered_pairs_match_individual_frames() {
    for version in [2, 3] {
        let m=model(version, "let spots=[[2,-3],[-5,4],[0,0]] frame a=place(stock.end,at:[2,-3]) frame b=place(stock.end,at:[-5,4]) frame c=place(stock.end,at:[0,0]) frame literal=place(stock.end,at:[[2,-3],[-5,4],[0,0]]) frame named=place(stock.end,at:spots) frame reverse=place(stock.end,at:[[0,0],[-5,4],[2,-3]])").unwrap();
        let expected = ["a", "b", "c"].map(|k| m.frames[k].clone());
        assert_eq!(m.frame_sets["literal"], expected);
        assert_eq!(m.frame_sets["named"], expected);
        assert_eq!(
            m.frame_sets["reverse"],
            [
                expected[2].clone(),
                expected[1].clone(),
                expected[0].clone()
            ]
        );
        for (f, o) in expected
            .iter()
            .zip([[-4., 2., -3.], [-4., -5., 4.], [-4., 0., 0.]])
        {
            assert_eq!(f.origin, o);
            assert_eq!(f.z, [1., 0., 0.]);
            assert_eq!(f.x, [0., 1., 0.]);
        }
        // 28×24 stock, thickness 7.
        common::verify_step_volume(&m, 4704., 1e-7);
        assert_eq!(m.measurements().bbox_min, [-11., -14., -12.]);
        assert_eq!(m.measurements().bbox_max, [-4., 14., 12.]);
    }
}

#[test]
fn row_grid_and_named_single_pair() {
    for version in [2, 3] {
        let m=model(version, "let pair=[3,-2] let lattice=grid(center:[1,2],count:[2,2],step:[6,8]) frame singular=place(stock.start,at:pair) frame scalar=place(stock.start,at:[3,-2]) frame singleton=place(stock.end,at:[[3,-2]]) frame repeated=place(stock.end,at:[[3,-2],[3,-2]]) frame row_set=place(stock.end,at:row(from:[-4,3],to:[6,-1],count:3)) frame grid_set=place(stock.end,at:lattice)").unwrap();
        assert_eq!(m.frames["singular"], m.frames["scalar"]);
        assert!(!m.frame_sets.contains_key("singular"));
        assert_eq!(m.frame_sets["singleton"].len(), 1);
        assert_eq!(
            m.frame_sets["repeated"],
            vec![m.frame_sets["singleton"][0].clone(); 2]
        );
        assert_eq!(
            m.frame_sets["row_set"]
                .iter()
                .map(|f| f.origin)
                .collect::<Vec<_>>(),
            [[-4., -4., 3.], [-4., 1., 1.], [-4., 6., -1.]]
        );
        assert_eq!(
            m.frame_sets["grid_set"]
                .iter()
                .map(|f| f.origin)
                .collect::<Vec<_>>(),
            [
                [-4., -2., -2.],
                [-4., -2., 6.],
                [-4., 4., -2.],
                [-4., 4., 6.]
            ]
        );
    }
}
#[test]
fn malformed_collections_have_locations() {
    for version in [2, 3] {
        for at in [
            "[]",
            "[[1,2,3],[4,5,6]]",
            "[[1,2],[3,4,5]]",
            "[[1,2],3]",
            "missing",
            "row(from:[0,0],to:[2,2],count:0)",
            "grid(center:[0,0],count:[1,0],step:[2,2])",
            "[1 mm,2 deg]",
        ] {
            let err = model(version, &format!("frame seat=place(stock.end,at:{at})")).unwrap_err();
            assert!(err.byte_offset().is_some(), "{at}: {err}");
        }
    }
}

#[test]
fn near_and_counterbore_supports_keep_their_planes() {
    for version in [2, 3] {
        let m=model(version, "frame witness=place(stock.end.near([-4,9,6]),at:[[2,-3],[-5,4]]) bores=hole(stock.end,at:[[-7,0],[7,0]],d:2,counterbore_d:5,counterbore_depth:2) frame common_floor=place(bores.counterbore_floor,at:[[-7,0],[7,0]])").unwrap();
        assert_eq!(
            m.frame_sets["witness"]
                .iter()
                .map(|f| f.origin)
                .collect::<Vec<_>>(),
            [[-4., 2., -3.], [-4., -5., 4.]]
        );
        assert_eq!(
            m.frame_sets["common_floor"]
                .iter()
                .map(|f| f.origin)
                .collect::<Vec<_>>(),
            [[-6., -7., 0.], [-6., 7., 0.]]
        );
        assert_eq!(m.frame_sets["common_floor"][0].z, [1., 0., 0.]);
    }
}

#[test]
fn local_array_assembly_preserves_marker_order_and_axes() {
    let dir = common::TempDir::new("face-placement-array");
    dir.write("stock.part", format!("partdown 3 part \"Stock\" {{ {STOCK} frame seats=place(stock.end,at:[[2,-3],[-5,4],[0,0]],x:[0,0,1]) }}"));
    dir.write("marker.part", r#"partdown 3 part "Marker" { sketch p on xy(1) { r=rect(0.2,0.4,center:[0.3,0]) } stock=extrude(p,1) frame base=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0]) }"#);
    let source = r#"partdown 3 assembly "Mounts" { use stock=part("stock.part") use marker=part("marker.part",copies:3) joint seats=fixed(stock.seats,marker.base,same_way:true) }"#;
    let path = dir.write("mounts.asm", source);
    let assembly = partup::compile_assembly(source, &path).unwrap();
    assert_eq!(assembly.measurements.solids, 4);
    for (i, o) in [[-4., 2., -3.], [-4., -5., 4.], [-4., 0., 0.]]
        .into_iter()
        .enumerate()
    {
        let f = &assembly.frames[&format!("marker[{i}].base")];
        assert_eq!(f.origin, o);
        assert_eq!(f.z, [1., 0., 0.]);
        assert_eq!(f.x, [0., 0., 1.]);
    }
    common::verify_step_text_volume(&assembly.export_step().unwrap(), 4704.24, 1e-7);
}

#[test]
fn named_and_inline_invalid_collections_keep_diagnostics() {
    for version in [2, 3] {
        for (binding, at) in [
            ("let pts=[1,2,3]", "pts"),
            ("let pts=[[1,2,3],[4,5,6]]", "pts"),
            ("let pts=[[1 mm,2 deg],[3 mm,4 mm]]", "pts"),
            ("let pts=5", "pts"),
            ("let pts=[1,2,3,4]", "pts"),
            ("", "row(from:[0,0],to:[1,2],count:2.5)"),
            ("", "[[1,2],[3,4]],x:[1,0,0]"),
            ("", "[[1,2],[3,4]],unknown:1"),
        ] {
            let e = model(
                version,
                &format!("{binding} frame a=place(stock.end,at:{at})"),
            )
            .unwrap_err();
            assert!(e.byte_offset().is_some(), "{binding} {at}: {e}");
        }
        let m=model(version,"frame one=place(stock.end,at:row(from:[1,2],to:[7,9],count:1)) frame old=place(stock.end,at:[1,2,3])").unwrap();
        assert_eq!(m.frame_sets["one"].len(), 1);
        assert_eq!(m.frame_sets["one"][0].origin, [-4., 1., 2.]);
        assert_eq!(m.frames["old"].origin, [-4., 2., 3.]);
    }
}

#[test]
fn nearly_cardinal_counterbore_plane_is_still_oblique() {
    for version in [2, 3] {
        let stock = "sketch s on xy { p=rect(54,24) } plate=extrude(s,9)";
        // A tilt of 0.00008 radians makes floor heights differ by about
        // 24 × 0.00008 = 0.00192 mm, despite a normal Z close to one.
        let body = format!(
            "{stock} bores=hole(place(origin:[0,0,9],z:[0.00008,0,1],x:[1,0,0]),at:[[-12,0],[12,0]],d:2,counterbore_d:4,counterbore_depth:2)"
        );
        for at in [
            "[[-12,0],[12,0]]",
            "row(from:[-12,0],to:[12,0],count:2)",
            "pts",
        ] {
            let make = |normal_body: &str| {
                format!(
                    "partdown {version} part \"Sloping floor\" {{ let pts=[[-12,0],[12,0]] {normal_body} frame seats=place(bores.counterbore_floor,at:{at}) }}"
                )
            };
            let source = make(&body);
            let e = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap_err();
            assert!(
                e.to_string()
                    .contains("oblique frame needs explicit placement"),
                "{e}"
            );
            assert!(e.byte_offset().is_some());
            let cardinal = make(&body.replace("0.00008", "0"));
            let m = evaluate(&parse(&cardinal).unwrap(), &Default::default()).unwrap();
            assert_eq!(
                m.frame_sets["seats"]
                    .iter()
                    .map(|f| f.origin)
                    .collect::<Vec<_>>(),
                [[-12., 0., 7.], [12., 0., 7.]]
            );
        }
    }
}

#[test]
fn oblique_world_anchor_remains_projected() {
    for version in [2, 3] {
        let stock = "sketch p on place(origin:[0,0,0],z:[0,0.6,0.8],x:[1,0,0]) { r=rect(20,16) } stock=extrude(p,5)";
        let source =
            |extra: &str| format!("partdown {version} part \"Tilted plate\" {{ {stock} {extra} }}");
        let m = evaluate(
            &parse(&source("frame seat=place(stock.end,at:[2,1,7])")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        // Plane origin (0,3,4), normal (0,0.6,0.8); signed distance 1.2.
        for (actual, expected) in m.frames["seat"].origin.into_iter().zip([2., 0.28, 6.04]) {
            assert!((actual - expected).abs() < 1e-9);
        }
        for extra in [
            "frame seats=place(stock.end,at:[[2,1],[4,3]])",
            "let pt=[2,1] frame seat=place(stock.end,at:pt)",
        ] {
            let e = evaluate(&parse(&source(extra)).unwrap(), &Default::default()).unwrap_err();
            assert!(
                e.to_string()
                    .contains("oblique frame needs explicit placement"),
                "{e}"
            );
            assert!(e.byte_offset().is_some());
        }
    }
}

#[test]
fn tiny_tilt_cannot_displace_far_collection_origins_off_plane() {
    for version in [2, 3] {
        // Transverse normal 5e-11 falls below the direction tolerance, but
        // a 200000 mm span changes the actual plane height by 1e-5 mm.
        let source = |tilt: &str| {
            format!(
                "partdown {version} part \"Far anchors\" {{ sketch s on xy {{ p=rect(50,24) }} plate=extrude(s,9) bores=hole(place(origin:[0,0,9],z:[{tilt},0,1],x:[1,0,0]),at:[[-10,0],[10,0]],d:2,counterbore_d:4,counterbore_depth:2) frame seats=place(bores.counterbore_floor,at:[[-100000,0],[100000,0]]) }}"
            )
        };
        let result = evaluate(
            &parse(&source("0.00000000005")).unwrap(),
            &Default::default(),
        );
        assert!(
            result.is_err(),
            "tiny tilt must not displace distant anchors"
        );
        let err = result.unwrap_err();
        assert!(
            err.to_string()
                .contains("oblique frame needs explicit placement"),
            "{err}"
        );
        assert!(err.byte_offset().is_some());
        let m = evaluate(&parse(&source("0")).unwrap(), &Default::default()).unwrap();
        assert_eq!(
            m.frame_sets["seats"]
                .iter()
                .map(|f| f.origin)
                .collect::<Vec<_>>(),
            [[-100000., 0., 7.], [100000., 0., 7.]]
        );
    }
}
