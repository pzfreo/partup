mod common;

use partup::{compile_assembly, evaluate, export_step, parse};

#[test]
fn translated_placement_preserves_world_basis() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Translated prism" {{
                let offset = 3 mm
                sketch stock on place(origin:[-offset, 4 mm, 8 mm]) {{ body = rect(6,2,center:[1,-2]) }}
                solid = extrude(stock,5)
                frame marker = place(origin:[-offset,4 mm,8 mm])
                frame flipped = place(origin:[-offset,4 mm,8 mm],z:[0,0,-1],x:[-1,0,0])
                frame tilted = place(origin:[0,0,0],z:[1,0,0])
            }}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let marker = &model.frames["marker"];
        assert_eq!(marker.origin, [-3., 4., 8.]);
        assert_eq!(marker.x, [1., 0., 0.]);
        assert_eq!(marker.z, [0., 0., 1.]);
        assert_eq!(model.frames["flipped"].x, [-1., 0., 0.]);
        assert_eq!(model.frames["flipped"].z, [0., 0., -1.]);
        assert_eq!(model.frames["tilted"].x, [0., 1., 0.]);
        let step = export_step(&model).unwrap();
        let brep = springrep::step::read_part(step.as_bytes(), "translated").unwrap();
        assert!(springrep::check::check(&brep).is_empty());
        assert_eq!(brep.solid_ids().count(), 1);
        // Local rectangle spans x [-2,4], y [-3,-1], z [0,5].
        // Translation adds (-3,4,8), volume remains 6*2*5 = 60.
        common::assert_close(springrep::measure::volume(&brep), 60., 1e-7);
        let bounds = springrep::measure::bbox(&brep);
        for (actual, expected) in [
            bounds.min.x,
            bounds.min.y,
            bounds.min.z,
            bounds.max.x,
            bounds.max.y,
            bounds.max.z,
        ]
        .into_iter()
        .zip([-5., 1., 8., 1., 3., 13.])
        {
            common::assert_close(actual, expected, 1e-7);
        }
    }
}

#[test]
fn same_way_world_anchor_with_translated_component_frame() {
    let dir = common::TempDir::new("translation-frames");
    for version in [2, 3] {
        dir.write(
            "prism.part",
            format!(
                r#"partdown {version} part "Prism" {{
            sketch stock on xy {{ body = rect(8,2) }}
            solid = extrude(stock,3)
            frame mount = place(origin:[1,-2,3])
        }}"#
            ),
        );
        let src = format!(
            r#"partdown {version} assembly "Anchored prism" {{
            use prism = part("prism.part")
            frame target = place(origin:[-7,6,11])
            joint seat = fixed(target,prism.mount,same_way:true)
        }}"#
        );
        let path = dir.write("prism.asm", &src);
        let assembly = compile_assembly(&src, &path).unwrap();
        let mount = &assembly.frames["prism.mount"];
        assert_eq!(mount.origin, [-7., 6., 11.]);
        assert_eq!(mount.x, [1., 0., 0.]);
        assert_eq!(mount.z, [0., 0., 1.]);
        // Same-way identity bases give translation (-8,8,8).
        // The 8*2*3 prism spans [-4,4] * [-1,1] * [0,3] locally.
        assert_eq!(assembly.measurements.solids, 1);
        common::assert_close(assembly.measurements.volume, 48., 1e-7);
        for (actual, expected) in assembly
            .measurements
            .bbox_min
            .into_iter()
            .chain(assembly.measurements.bbox_max)
            .zip([-12., 7., 8., -4., 9., 11.])
        {
            common::assert_close(actual, expected, 1e-7);
        }
        let step = assembly.export_step().unwrap();
        assert!(assembly.verify_step_roundtrip(step.as_bytes()).unwrap().0);
    }
}

#[test]
fn malformed_or_unsupported_placement_options_are_located() {
    for version in [2, 3] {
        for args in [
            "origin:[1,2]",
            "origin:[1,2,3],",
            "origin:[1,2,3],x:[1,0,0]",
            "origin:[1,2,3],roll:0",
            "origin:[1,2,3],origin:[0,0,0]",
            "origin:[1,2,3],z:[0,0,1],z:[1,0,0]",
        ] {
            let src = format!(
                r#"partdown {version} part "Invalid" {{
                sketch stock on xy {{ body = rect(2,3) }}
                solid = extrude(stock,4)
                frame mount = place({args})
            }}"#
            );
            let err = parse(&src).unwrap_err();
            assert!(err.location().byte.is_some(), "{args}: {err:?}");
        }
    }
}
