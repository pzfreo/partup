use partup::{compile, parse};

fn compile_source(version: u8, profile: &str, target: &str) -> partup::Result<partup::Compiled> {
    let source = format!(
        r##"partdown {version} part "Indexed color" {{
        sketch s on xy {{ {profile} }}
        stock = extrude(s, 3)
        color stock.{target} "#e12030"
    }}"##
    );
    compile(&parse(&source)?, &Default::default())
}

#[test]
fn indexed_side_colors_preserve_geometry_and_source_identity() {
    for version in [2, 3] {
        for (profile, target) in [
            ("p=polygon([[0,0],[9,0],[9,4],[0,4]])", "side(edge[1])"),
            ("p=polygon([[0,0],[9,0],[9,4],[0,4]])", "side(p.edge[1])"),
            (
                "p=path([0,0],line([9,0]),line([9,4]),line([0,4]))",
                "side(seg[1])",
            ),
        ] {
            let part = compile_source(version, profile, target).unwrap();
            // Rectangular section 9 x 4, height 3 = 108 mm³.
            assert!((part.model().measurements().volume - 108.).abs() < 1e-8);
            assert_eq!(part.model().measurements().solids, 1);
            assert_eq!(part.model().measurements().dimensions, [9., 4., 3.]);
            let labels = &part.model().metadata.color_side_labels[&(0, 0)];
            assert_eq!(labels.len(), 1);
            let face = &part.model().topology.planes[&format!("stock.{}", labels[0])];
            assert!((face.origin[0] - 9.).abs() < 1e-8);
            assert_eq!(face.z, [1., 0., 0.]);
            assert!(
                part.warnings()
                    .iter()
                    .any(|w| w.message.contains("STEP export omits face appearance"))
            );
            assert!(!part.export_step().unwrap().contains("COLOUR_RGB"));
            assert_eq!(
                part.model().metadata.targeted_colors[0].0,
                [format!("stock.{target}")]
            );
        }
    }
}

#[test]
fn invalid_or_ambiguous_indexed_colors_are_diagnostic() {
    for version in [2, 3] {
        let polygon = "p=polygon([[0,0],[9,0],[9,4],[0,4]])";
        for target in [
            "side(edge[-1])",
            "side(edge[1.2])",
            "side(edge[42])",
            "side(seg[1])",
            "side(q.edge[1])",
        ] {
            assert!(
                compile_source(version, polygon, target)
                    .err()
                    .unwrap()
                    .byte_offset()
                    .is_some(),
                "{target}"
            );
        }
        let joined = "p=polygon([[0,0],[9,0],[9,4],[0,4]]) q=polygon([[9,0],[12,0],[12,4],[9,4]]) result=p+q";
        assert!(compile_source(version, joined, "side(edge[1])").is_err());
    }
}

#[test]
fn bare_side_requires_unique_source_profile() {
    for version in [2, 3] {
        let profiles =
            "a=polygon([[0,0],[7,0],[7,5],[0,5]]) b=polygon([[3,1],[10,1],[10,6],[3,6]])";
        let err = compile_source(version, profiles, "side(edge[1])")
            .err()
            .unwrap();
        assert!(err.byte_offset().is_some());
        for (name, x) in [("a", 7.), ("b", 10.)] {
            let p = compile_source(version, profiles, &format!("side({name}.edge[1])")).unwrap();
            // Union of two 35 mm² rectangles with 4 x 4 overlap, extruded 3 mm.
            assert!((p.model().measurements().volume - 162.).abs() < 1e-8);
            let labels = &p.model().metadata.color_side_labels[&(0, 0)];
            assert_eq!(labels.len(), 1);
            let face = &p.model().topology.planes[&format!("stock.{}", labels[0])];
            assert!((face.origin[0] - x).abs() < 1e-8);
        }
    }
}

#[test]
fn indexed_color_profile_names_can_equal_member_kind() {
    for version in [2, 3] {
        for (profile, target) in [
            (
                "edge=polygon([[0,0],[7,0],[7,5],[0,5]])",
                "side(edge.edge[1])",
            ),
            (
                "seg=path([0,0],line([7,0]),line([7,5]),line([0,5]))",
                "side(seg.seg[1])",
            ),
        ] {
            let p = compile_source(version, profile, target).unwrap();
            assert!((p.model().measurements().volume - 105.).abs() < 1e-8);
            let labels = &p.model().metadata.color_side_labels[&(0, 0)];
            assert_eq!(labels.len(), 1);
            assert!(
                (p.model().topology.planes[&format!("stock.{}", labels[0])].origin[0] - 7.).abs()
                    < 1e-8
            );
        }
    }
}

#[test]
fn color_index_is_exact_lexical_integer() {
    for version in [2, 3] {
        for member in [
            "1.00000000000000000001",
            "1e0",
            "1e-999",
            "+1",
            "-0",
            "1.0",
            "999999999999999999999999999999",
        ] {
            let p = compile_source(
                version,
                "p=polygon([[0,0],[7,0],[7,5],[0,5]])",
                &format!("side(edge[{member}])"),
            );
            assert!(p.err().unwrap().byte_offset().is_some(), "{member}");
        }
    }
}
