mod common;
use partup::{compile, parse};

fn model(version: u8, points: &str, suffix: &str) -> partup::Result<partup::Compiled> {
    let src = format!(
        "partdown {version} part \"Duplicate stations\" {{ sketch s on xy {{ p=polygon({points}) }} stock=extrude(s,3) {suffix} }}"
    );
    compile(&parse(&src)?, &Default::default())
}

#[test]
fn exact_duplicate_vertices_have_no_area_or_edge_length() {
    for version in [2, 3] {
        for points in [
            "[[0,0],[6,0],[6,0],[6,4],[0,4]]",
            "[[0,0],[6,0],[6,0],[6,0],[6,4],[0,4],[0,4]]",
            "[[0,0],[0,4],[6,4],[6,4],[6,0]]",
            "[[0,0],[3,0],[3,0],[6,0],[6,4],[0,4]]",
            "[[0,0],[6,0],[6,4],[0,4],[0,0]]",
        ] {
            let compiled = model(version, points, "").unwrap();
            let m = compiled.model().measurements();
            // Removing a zero-length edge leaves area 6 × 4 and 3 mm height.
            assert!((m.volume - 72.).abs() < 1e-8);
            assert_eq!(m.dimensions, [6., 4., 3.]);
            let brep = common::verify_step_volume(compiled.model(), 72., 1e-7);
            assert_eq!(brep.solid_ids().count(), 1);
        }
    }
}

#[test]
fn surviving_source_edge_index_is_not_renumbered() {
    let polygon = "[[0,0],[6,0],[6,0],[6,4],[0,4]]";
    for version in [2, 3] {
        let selected = model(version, polygon, "color stock.side(p.edge[2]) \"#d04322\"").unwrap();
        let labels = &selected.model().metadata.color_side_labels[&(0, 0)];
        assert_eq!(labels.len(), 1);
        let face = &selected.model().topology.planes[&format!("stock.{}", labels[0])];
        assert!((face.origin[0] - 6.).abs() < 1e-8);
        assert_eq!(face.z, [1., 0., 0.]);
        let error = model(version, polygon, "color stock.side(p.edge[1]) \"#d04322\"")
            .expect_err("consumed edge must remain missing");
        assert!(error.location().byte.is_some());
    }
}

#[test]
fn near_distinct_retraced_or_degenerate_vertices_remain_invalid() {
    for points in [
        "[[0,0],[6,0],[6.000000000001,0],[6,4],[0,4]]",
        "[[0,0],[6,0],[6,4],[6,0],[0,4]]",
        "[[0,0],[6,0],[6,0],[0,0]]",
        "[[0,0],[6,0],[6,0],[6,4],[0,4]],corner:0.25",
    ] {
        assert!(model(3, points, "").is_err(), "{points}");
    }
}
