use partup::{compile, parse};

fn source(version: u8, target: &str) -> String {
    format!(
        r##"partdown {version} part "Reflection colors" {{
        sketch a on xy {{ p=rect(4, 2, center:[7, -3]) }}
        first_block=extrude(a, 3)
        sketch b on xy {{ p=rect(2, 5, center:[13, 4]) }}
        second_block=extrude(b, 2)
        reflected=mirror(first_block + second_block, across:yz)
        color {target} "#ed2030"
    }}"##
    )
}

#[test]
fn direct_mirror_child_color() {
    for version in [2, 3] {
        let part = compile(
            &parse(&source(version, "reflected.first_block.sides")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        // Two original boxes and their disjoint reflections: 2*(4*2*3+2*5*2)=88.
        let measures = part.model().measurements();
        assert!((measures.volume - 88.).abs() < 1e-8);
        assert_eq!(measures.solids, 4);
        assert_eq!(measures.dimensions, [28., 10.5, 3.]);
        assert_eq!(
            part.model().metadata.targeted_colors[0].0,
            ["reflected.first_block.sides"]
        );
        assert!(
            part.warnings()
                .iter()
                .any(|w| w.message.contains("STEP export omits face appearance"))
        );
    }
}

#[test]
fn invalid_mirror_child_color_is_located() {
    for version in [2, 3] {
        for target in [
            "reflected.unknown.sides",
            "first_block.second_block.sides",
            "reflected.first_block.top",
            "reflected.first_block.second_block.sides",
        ] {
            let error = parse(&source(version, target))
                .and_then(|part| compile(&part, &Default::default()))
                .err()
                .unwrap();
            assert!(error.byte_offset().is_some(), "{target}");
        }
    }
}

#[test]
fn mirror_child_selector_survives_cache_and_export() {
    let mut cache = partup::IncrementalCache::default();
    let original = source(3, "first_block.sides");
    let descendant = source(3, "reflected.second_block.sides");
    let unreflected = cache
        .compile(&parse(&original).unwrap(), &Default::default())
        .unwrap();
    let reflected = cache
        .compile(&parse(&descendant).unwrap(), &Default::default())
        .unwrap();
    let expected_step = unreflected.export_step().unwrap();
    let actual_step = reflected.export_step().unwrap();
    assert_eq!(expected_step, actual_step);
    assert!(
        reflected
            .verify_step_roundtrip(actual_step.as_bytes())
            .unwrap()
            .0
    );
    assert_eq!(
        unreflected.model().measurements(),
        reflected.model().measurements()
    );
    assert_ne!(
        unreflected.render_png().unwrap(),
        reflected.render_png().unwrap()
    );
}

#[test]
fn fully_removed_reflected_side_group_is_diagnostic() {
    let src = source(2, "reflected.first_block.sides").replace(
        "color reflected",
        "sketch c on xy { p=rect(6, 4, center:[-7,-3]) } remove=cut(c) color reflected",
    );
    let err = compile(&parse(&src).unwrap(), &Default::default())
        .err()
        .unwrap();
    assert!(
        err.message()
            .contains("missing face reflected.first_block.sides"),
        "{err}"
    );
    assert!(err.byte_offset().is_some());
}
