mod common;
use partup::{compile, parse};

#[test]
fn qualified_original_edge_drill_and_frames() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Side specimen" {{
            sketch sketch_a on xy {{ plate=polygon([[-6,-4],[8,-4],[8,5],[-6,5]]) }}
            plate=extrude(sketch_a,7)
            bore=hole(plate.side(plate.edge[2]),at:[2,5,3],d:2)
            frame axis_a=axis(bore,at:plate.side(plate.edge[2]))
            frame seat=place(plate.side(plate.edge[2]),at:[2,5,3])
        }}"#
        );
        let compiled = compile(&parse(&source).unwrap(), &Default::default()).unwrap();
        let m = compiled.model();
        // The rectangular solid is 14*9*7. Through bore is radius 1, length 9.
        common::verify_step_volume(m, 882. - 9. * std::f64::consts::PI, 1e-7);
        assert_eq!(m.frames["seat"].origin, [2., 5., 3.]);
        assert_eq!(m.frames["seat"].z, [0., 1., 0.]);
        assert_eq!(m.frame_sets["axis_a"][0].origin, [2., 5., 3.]);
        assert_eq!(m.frame_sets["axis_a"][0].z, [0., 1., 0.]);
    }
}

#[test]
fn foreign_qualifier_and_invalid_edge_are_diagnostic() {
    for version in [2, 3] {
        for target in [
            "plate.side(other.edge[2])",
            "plate.side(plate.edge[-1])",
            "plate.side(plate.edge[9])",
        ] {
            let src = format!(
                r#"partdown {version} part "Invalid specimen" {{
                sketch sketch_a on xy {{ plate=polygon([[0,0],[8,0],[8,5],[0,5]]) }}
                plate=extrude(sketch_a,7)
                bore=hole({target},at:[2,5,3],d:2)
            }}"#
            );
            let e = match parse(&src) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{e}");
        }
    }
}

#[test]
fn qualified_side_rejects_off_plane_consumed_ambiguous_and_wrong_axis() {
    for version in [2, 3] {
        for tail in [
            "bore=hole(plate.side(plate.edge[2]),at:[2,0,3],d:2)",
            "bore=hole(plate.side(plate.edge[2]),at:[20,5,3],d:2)",
            "sketch trim on xy { p=rect(30,4,center:[0,6]) } trim=cut(trim) bore=hole(plate.side(plate.edge[2]),at:[2,5,3],d:2)",
            "sketch notch on xy { p=rect(2,4,center:[0,5]) } notch=cut(notch) bore=hole(plate.side(plate.edge[2]),at:[3,5,3],d:2)",
            "bore=hole(plate.side(plate.edge[2]),at:[2,5,3],d:2) frame wrong=axis(bore,at:plate.side(plate.edge[0]))",
        ] {
            let src = format!(
                r#"partdown {version} part "Rejected side" {{
                sketch s on xy {{ plate=polygon([[-6,-4],[8,-4],[8,5],[-6,5]]) }} plate=extrude(s,7)
                {tail}
            }}"#
            );
            let e = match parse(&src) {
                Err(e) => e,
                Ok(p) => compile(&p, &Default::default()).unwrap_err(),
            };
            assert!(e.byte_offset().is_some(), "{tail}: {e}");
        }
    }
}

#[test]
fn placed_axis_cannot_claim_remote_qualified_side_or_consumed_entry() {
    for version in [2, 3] {
        let remote = format!(
            r#"partdown {version} part "Separate stock" {{
            sketch a on xy {{ carrier=polygon([[-7,-5],[7,-5],[7,6],[-7,6]]) }} carrier=extrude(a,9)
            sketch b on xy {{ isolated=polygon([[25,-15],[35,-15],[35,-10],[25,-10]]) }} isolated=extrude(b,9)
            drill=hole(place(origin:[-2,6,4],z:[0,1,0],x:[1,0,0]),at:[0,0],d:2)
            frame wrong=axis(drill,at:isolated.side(isolated.edge[0]))
        }}"#
        );
        let err = compile(&parse(&remote).unwrap(), &Default::default()).unwrap_err();
        assert!(err.byte_offset().is_some(), "{err}");
        let consumed = format!(
            r#"partdown {version} part "Consumed entry" {{
            sketch s on xy {{ plate=polygon([[-7,-5],[7,-5],[7,6],[-7,6]]) }} plate=extrude(s,9)
            drill=hole(plate.side(plate.edge[2]),at:[-2,6,4],d:2)
            sketch q on xz {{ p=circle(d:4,center:[-2,4]) }} widen=cut(q)
            frame missing=axis(drill,at:plate.side(plate.edge[2]))
        }}"#
        );
        let err = compile(&parse(&consumed).unwrap(), &Default::default()).unwrap_err();
        assert!(err.byte_offset().is_some(), "{err}");
    }
}

#[test]
fn contextual_edge_and_seg_identifiers_preserve_qualified_pilot() {
    for version in [2, 3] {
        for name in ["edge", "seg"] {
            for (drill, radius) in [("d:2", 1.), ("thread:\"M3\"", 1.25)] {
                let src = format!(
                    r#"partdown {version} part "Contextual side" {{
                    sketch s on xy {{ {name}=polygon([[-7,-5],[7,-5],[7,6],[-7,6]]) }} {name}=extrude(s,9)
                    drill=hole({name}.side({name}.edge[2]),at:[-2,6,4],{drill})
                    frame seat=axis(drill,at:{name}.side({name}.edge[2]))
                    frame place_side=place({name}.side({name}.edge[2]),at:[-2,6,4])
                }}"#
                );
                let c = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
                let m = c.model();
                common::verify_step_volume(
                    m,
                    14. * 11. * 9. - 11. * std::f64::consts::PI * radius * radius,
                    1e-7,
                );
                assert_eq!(m.frame_sets["seat"][0].origin, [-2., 6., 4.]);
                assert_eq!(m.frame_sets["seat"][0].z, [0., 1., 0.]);
                assert_eq!(m.frames["place_side"].origin, [-2., 6., 4.]);
                assert_eq!(
                    m.metadata.threads.get("drill").map(String::as_str),
                    if radius > 1. { Some("M3") } else { None }
                );
            }
        }
    }
}

#[test]
fn shallow_qualified_face_uses_physical_plane() {
    for version in [2, 3] {
        for sign in [-1., 1.] {
            let y = 6. + sign * 0.002;
            let far = 6. + sign * 0.01;
            let src = format!(
                r#"partdown {version} part "Tilted stock" {{
                sketch s on xy {{ edge=polygon([[0,0],[100,0],[100,{far}],[0,6]]) }} edge=extrude(s,8)
                frame seat=place(edge.side(edge.edge[2]),at:[20,{y},4])
            }}"#
            );
            let c = compile(&parse(&src).unwrap(), &Default::default()).unwrap();
            let frame = &c.model().frames["seat"];
            assert!((frame.origin[1] - y).abs() < 1e-10, "{frame:?}");
            assert!((frame.z[0] + sign * 0.0001 / 1.00000001_f64.sqrt()).abs() < 1e-10);
            let pair = src.replace(&format!("[20,{y},4]"), "[-20,4]");
            let err = compile(&parse(&pair).unwrap(), &Default::default()).unwrap_err();
            assert!(err.byte_offset().is_some(), "{err}");
            let drill = src
                .replace("frame seat=place", "bore=hole")
                .replace(&format!("[20,{y},4])"), &format!("[20,{y},4],d:2)"));
            let err = compile(&parse(&drill).unwrap(), &Default::default()).unwrap_err();
            assert!(err.byte_offset().is_some(), "{err}");
        }
    }
}

#[test]
fn qualified_drill_cannot_claim_ordinary_remote_cap() {
    for version in [2, 3] {
        for target in ["isolated.end", "plate.end", "plate.side(plate.edge[0])"] {
            let src = format!(
                r#"partdown {version} part "Separate cap" {{
                sketch s on xy {{ plate=polygon([[3,2],[19,2],[19,15],[3,15]]) }} plate=extrude(s,12)
                sketch k on yz {{ isolated=polygon([[25,25],[35,25],[35,31],[25,31]]) }} isolated=extrude(k,10)
                h=hole(plate.side(plate.edge[3]),at:[3,8,5],d:2)
                frame seat=axis(h,at:{target})
            }}"#
            );
            for erase in [
                "",
                "sketch q on yz { p=circle(d:4,center:[8,5]) } widen=cut(q)",
            ] {
                let specimen = src.replace("frame seat=", &format!("{erase} frame seat="));
                let err = compile(&parse(&specimen).unwrap(), &Default::default()).unwrap_err();
                assert!(err.byte_offset().is_some(), "{err}");
            }
        }
    }
}
