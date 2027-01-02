#![cfg(feature = "ap242")]
mod common;
use haecceity::{geom::Surface, p21::Document, pmi::*, step};
use partup::{Model, evaluate, parse};
const SOLID: &str = "sketch p on xy { r=rect(32,22) } stock=extrude(p,8) sketch g on stock.top { r=rect(3,26) } groove=cut(g,depth:1) holes=hole(stock.top,at:[[-8,0],[8,0]],d:2,depth:4)";
const PMI: &str = r#"datum A=face(stock.top) datum B=face(stock.front) tolerance fit1=size(holes.walls.near([-7,0,6]),fit:"H7") tolerance flat=flatness(stock.top,within:0.12) tolerance position1=position(holes.walls.near([-7,0,6]),within:0.08,from:[A,B])"#;
fn model(version: u8, extra: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Position plate\" {{ {SOLID} {extra} }}"
        ))?,
        &Default::default(),
    )
}
fn anchors(p: &PartPmi, id: FeatureId) -> Vec<usize> {
    let Feature::Items(items) = &p.features[id.0] else {
        panic!("expected one face group")
    };
    items
        .iter()
        .map(|a| {
            let Anchor::Face(i) = a else {
                panic!("expected face")
            };
            i.0
        })
        .collect()
}
#[test]
fn position_retains_selected_bore_order_and_common_plane_groups() {
    for version in [2, 3] {
        let m = model(version, PMI).unwrap();
        assert_eq!(m.pmi.datums.len(), 2);
        assert_eq!(m.pmi.position.as_ref().unwrap().diameter, 0.08);
        assert_eq!(m.pmi.position.as_ref().unwrap().bore_diameter, 2.);
        assert!(m.checks.is_empty());
        let text = partup::export_ap242(&m).unwrap();
        let defs = step::read_part_definitions(text.as_bytes()).unwrap();
        let part = step::read_part(text.as_bytes(), &defs[0]).unwrap();
        let doc = Document::parse(text.into_bytes()).unwrap();
        let read = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(read.findings.is_empty(), "{:?}", read.findings);
        let p = &read.parts[0];
        assert_eq!(p.datums.len(), 2);
        assert_eq!(p.dimensions.len(), 1);
        assert_eq!(p.tolerances.len(), 2);
        let a = anchors(p, p.datums[0].feature().unwrap());
        assert_eq!(a.len(), 2);
        let b = anchors(p, p.datums[1].feature().unwrap());
        assert_eq!(b.len(), 1);
        for i in &a {
            let Surface::Plane { frame } = &part.faces[*i].surface else {
                panic!()
            };
            assert_eq!(frame.origin[2], 8.);
        }
        let Surface::Plane { frame } = &part.faces[b[0]].surface else {
            panic!()
        };
        assert_eq!(frame.origin[1], -11.);
        let dim = &p.dimensions[0];
        let DimensionKind::Size { feature, .. } = dim.kind else {
            panic!()
        };
        let bore = anchors(p, feature);
        assert_eq!(bore.len(), 1);
        let Surface::Cylinder { frame, radius } = &part.faces[bore[0]].surface else {
            panic!()
        };
        assert_eq!([frame.origin[0], frame.origin[1], *radius], [-8., 0., 1.]);
        let pos = p
            .tolerances
            .iter()
            .find(|t| t.kind == ToleranceKind::Position)
            .unwrap();
        assert_eq!(pos.target, ToleranceTarget::Feature(feature));
        assert_eq!(pos.magnitude.as_ref().unwrap().quantity.si(), 0.08);
        assert_eq!(pos.zone.as_ref().unwrap().form, ZoneForm::WithinACylinder);
        let comps = pos.datums.as_ref().unwrap().compartments();
        assert_eq!(comps.len(), 2);
        assert_eq!(comps[0].references, [DatumReference::new(DatumId(0))]);
        assert_eq!(comps[1].references, [DatumReference::new(DatumId(1))]);
        let flat = p
            .tolerances
            .iter()
            .find(|t| t.kind == ToleranceKind::Flatness)
            .unwrap();
        let ToleranceTarget::Feature(flat_id) = flat.target else {
            panic!()
        };
        assert_eq!(anchors(p, flat_id), a);
        assert!(!flat.modifiers.contains(&ToleranceModifier::CommonZone));
        let source = format!(r#"partdown {version} part "Position plate" {{ {SOLID} {PMI} }}"#);
        let compiled = partup::compile(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert!(
            compiled
                .warnings()
                .iter()
                .any(|w| w.message.contains("COMMON_ZONE"))
        );
        // 32×22×8 minus 3×22×1 slot and two radius-one, depth-four bores.
        let volume = 5632. - 66. - 8. * std::f64::consts::PI;
        common::verify_step_text_volume(std::str::from_utf8(doc.bytes()).unwrap(), volume, 1e-7);
        assert!((part.solid_inertia(0).unwrap().volume - volume).abs() < 1e-6);
    }
}

#[test]
fn malformed_position_targets_and_datum_order_are_located() {
    for version in [2, 3] {
        for (old, new) in [
            ("from:[A,B]", "from:[A,A]"),
            ("from:[A,B]", "from:[A,C]"),
            ("from:[A,B]", "from:[A,B,A]"),
            ("within:0.08", "within:0"),
            ("within:0.08", "within:-0.08"),
            (
                "position(holes.walls.near([-7,0,6])",
                "position(holes.walls.near([-7,0,8])",
            ),
            (
                "position(holes.walls.near([-7,0,6])",
                "position(holes.walls.near([0,0,7])",
            ),
            (
                "position(holes.walls.near([-7,0,6])",
                "position(holes.walls",
            ),
        ] {
            let e = model(version, &PMI.replace(old, new)).unwrap_err();
            assert!(e.byte_offset().is_some(), "{new}: {e}");
        }
    }
}

#[test]
fn transverse_named_plane_and_reversed_order_round_trip() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version} part "Transverse plate" {{
            sketch p on xz(7) {{ r=rect(30,20) }} stock=extrude(p,8)
            sketch g on xy(10) {{ r=rect(3,12,center:[0,-11]) }} groove=cut(g,depth:1)
            sketch h on xy(10) {{ a=circle(d:2,center:[-8,-11])+circle(d:2,center:[8,-11]) }} holes=cut(h,depth:3)
            datum A=face(stock.top) datum B=face(stock.front)
            tolerance pos=position(holes.walls.near([-7,-11,9]),within:0.04,from:[B,A])
            tolerance flat=flatness(stock.top,within:0.12)
        }}"#
        );
        let m = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert_eq!(m.pmi.position.as_ref().unwrap().datum, 1);
        assert_eq!(m.pmi.position.as_ref().unwrap().secondary_datum, Some(0));
        assert_eq!(
            m.pmi.position.as_ref().unwrap().witness,
            Some([-7., -11., 9.])
        );
        assert_eq!(m.pmi.datums[0].face_count, 2);
        let t = partup::export_ap242(&m).unwrap();
        let defs = step::read_part_definitions(t.as_bytes()).unwrap();
        let part = step::read_part(t.as_bytes(), &defs[0]).unwrap();
        let doc = Document::parse(t.into_bytes()).unwrap();
        let read = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(read.findings.is_empty());
        let p = &read.parts[0];
        let a = anchors(p, p.datums[0].feature().unwrap());
        for i in a {
            let Surface::Plane { frame } = &part.faces[i].surface else {
                panic!()
            };
            assert!((frame.origin[2] - 10.).abs() < 1e-9);
        }
        let b = anchors(p, p.datums[1].feature().unwrap());
        let Surface::Plane { frame } = &part.faces[b[0]].surface else {
            panic!()
        };
        assert!((frame.origin[1] + 15.).abs() < 1e-9);
        let pos = p
            .tolerances
            .iter()
            .find(|t| t.kind == ToleranceKind::Position)
            .unwrap();
        let comps = pos.datums.as_ref().unwrap().compartments();
        assert_eq!(comps[0].references, [DatumReference::new(DatumId(1))]);
        assert_eq!(comps[1].references, [DatumReference::new(DatumId(0))]);
        let ToleranceTarget::Feature(id) = pos.target else {
            panic!()
        };
        let faces = anchors(p, id);
        assert_eq!(faces.len(), 1);
        let Surface::Cylinder { frame, radius } = &part.faces[faces[0]].surface else {
            panic!()
        };
        assert_eq!([frame.origin[0], frame.origin[1], *radius], [-8., -11., 1.]);
        // 30×20×8 minus 3×8×1 and two radius-one, three-deep holes.
        common::verify_step_text_volume(
            std::str::from_utf8(doc.bytes()).unwrap(),
            4776. - 6. * std::f64::consts::PI,
            1e-7,
        );
    }
}

#[test]
fn consumed_and_noncoplanar_datum_groups_are_rejected() {
    for version in [2, 3] {
        let source =
            |body: &str| format!("partdown {version} part \"Datum controls\" {{ {body} }}");
        for body in [
            "sketch p on xy { r=rect(20,12) } stock=extrude(p,5) sketch g on stock.top { r=rect(30,20) } shave=cut(g,depth:1) datum A=face(stock.top)",
            "sketch p on xy { r=polygon([[0,0],[10,0],[10,3],[16,3],[16,10],[0,10]]) } stock=extrude(p,5) datum A=face(stock.front)",
        ] {
            let e = evaluate(&parse(&source(body)).unwrap(), &Default::default()).unwrap_err();
            assert!(e.byte_offset().is_some(), "{e}");
        }
    }
}

#[test]
fn transverse_plane_aliases_are_compared_by_surviving_face_identity() {
    for version in [2, 3] {
        let source = |extra: &str| {
            format!(
                "partdown {version} part \"Transverse plane roles\" {{ sketch p on xz(4) {{ r=rect(18,12) }} stock=extrude(p,6) {extra} }}"
            )
        };
        let extra = "datum A=face(stock.top) datum B=face(stock.end) datum C=face(stock.bottom) datum D=face(stock.start) tolerance f1=flatness(stock.top,within:0.05) tolerance f2=flatness(stock.end,within:0.05) tolerance f3=flatness(stock.bottom,within:0.05) tolerance f4=flatness(stock.start,within:0.05)";
        let m = evaluate(&parse(&source(extra)).unwrap(), &Default::default()).unwrap();
        let text = partup::export_ap242(&m).unwrap();
        let defs = step::read_part_definitions(text.as_bytes()).unwrap();
        let part = step::read_part(text.as_bytes(), &defs[0]).unwrap();
        let doc = Document::parse(text.into_bytes()).unwrap();
        let parsed = haecceity::pmi::read(&doc, &defs).unwrap();
        assert!(parsed.findings.is_empty());
        let p = &parsed.parts[0];
        let expected = [(2, 6.), (1, -10.), (2, -6.), (1, -4.)];
        let mut seen = std::collections::BTreeSet::new();
        for (datum, (axis, offset)) in p.datums.iter().zip(expected) {
            let ids = anchors(p, datum.feature().unwrap());
            assert_eq!(ids.len(), 1);
            assert!(seen.insert(ids[0]));
            let Surface::Plane { frame } = &part.faces[ids[0]].surface else {
                panic!()
            };
            assert!((frame.origin[axis] - offset).abs() < 1e-9);
        }
        assert_eq!(p.tolerances.len(), 4);
        common::verify_step_text_volume(std::str::from_utf8(doc.bytes()).unwrap(), 1296., 1e-7);
        for extra in [
            "datum A=face(stock.front) datum B=face(stock.end)",
            "datum A=face(stock.end) datum B=face(stock.front)",
        ] {
            let input = source(extra);
            let err = evaluate(&parse(&input).unwrap(), &Default::default()).unwrap_err();
            assert!(err.to_string().contains("duplicate datum face"), "{err}");
            assert_eq!(err.byte_offset(), input.find("datum B"));
        }
        // XY aliases designate the same physical cap and remain duplicates.
        for extra in [
            "datum A=face(stock.top) datum B=face(stock.end)",
            "tolerance f1=flatness(stock.bottom,within:0.05) tolerance f2=flatness(stock.start,within:0.05)",
        ] {
            let input = source(extra).replace("xz(4)", "xy(4)");
            let err = evaluate(&parse(&input).unwrap(), &Default::default()).unwrap_err();
            assert!(err.to_string().contains("duplicate"), "{err}");
            assert_eq!(
                err.byte_offset(),
                input.find(if extra.starts_with("datum") {
                    "datum B"
                } else {
                    "tolerance f2"
                })
            );
        }
    }
}

#[test]
fn front_and_end_duplicate_groups_are_rejected_at_later_alias() {
    for version in [2, 3] {
        let source = format!(
            "partdown {version} part \"Duplicate physical face\" {{ sketch p on xz(4) {{ r=rect(18,12) }} stock=extrude(p,6) datum A=face(stock.front) datum B=face(stock.end) }}"
        );
        let result = evaluate(&parse(&source).unwrap(), &Default::default());
        assert!(
            result.is_err(),
            "front and end must not independently label one physical face"
        );
        let err = result.unwrap_err();
        assert_eq!(err.byte_offset(), source.find("datum B"));
        assert!(err.to_string().contains("duplicate datum face"), "{err}");
    }
}

#[test]
fn stepped_bore_size_and_position_anchor_independent_faces() {
    for version in [2, 3] {
        for (selector, spec, expected_radius) in [
            ("drill.walls.near([7,-1,9])", "fit:\"H7\"", 5.),
            ("drill.walls.near([7.1,-1,9])", "plus:0.04,minus:0.02", 5.),
            ("drill.walls.near([5,-1,3])", "fit:\"H7\"", 3.),
            ("drill.walls", "fit:\"H7\"", 3.),
        ] {
            let source = format!(
                r#"partdown {version} part "Stepped bore" {{
                sketch s on xy {{ p=rect(24,18) }} block=extrude(s,11)
                drill=hole(block.top,at:[2,-1],d:6,counterbore_d:10,counterbore_depth:4)
                datum A=face(block.bottom) tolerance seat=size({selector},{spec})
                tolerance coax=position(drill.walls,within:0.05,from:[A])
            }}"#
            );
            let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
            let text = partup::export_ap242(&model).unwrap();
            let defs = step::read_part_definitions(text.as_bytes()).unwrap();
            let part = step::read_part(text.as_bytes(), &defs[0]).unwrap();
            let doc = Document::parse(text.into_bytes()).unwrap();
            let report = read(&doc, &defs).unwrap();
            assert!(report.findings.is_empty(), "{:?}", report.findings);
            let pmi = &report.parts[0];
            let DimensionKind::Size { feature: size, .. } = pmi.dimensions[0].kind else {
                panic!()
            };
            let pos = pmi
                .tolerances
                .iter()
                .find(|t| t.kind == ToleranceKind::Position)
                .unwrap();
            let ToleranceTarget::Feature(position) = pos.target else {
                panic!()
            };
            for (id, expected) in [(size, expected_radius), (position, 3.)] {
                let ids = anchors(pmi, id);
                assert_eq!(ids.len(), 1);
                let face = &part.faces[ids[0]];
                let Surface::Cylinder { radius, .. } = &face.surface else {
                    panic!()
                };
                assert!(face.reversed);
                assert_eq!(*radius, expected, "{selector}");
            }
            assert_eq!(size == position, expected_radius == 3.);
        }
    }
}

#[test]
fn close_step_cylinders_retain_distinct_nominal_target_identity() {
    for version in [2, 3] {
        for shoulder_d in [7.00008, 7.00012] {
            for named_pilot in [false, true] {
                let r = shoulder_d / 2.;
                let pilot = if named_pilot {
                    "tolerance bore=size(drill.walls,plus:0.04,minus:0.02)"
                } else {
                    ""
                };
                let source = format!(
                    r#"partdown {version} part "Close stepped bore" {{
                    sketch p on xy {{ r=rect(25,19) }} stock=extrude(p,9)
                    drill=hole(stock.top,at:[0,0],d:7,counterbore_d:{shoulder_d},counterbore_depth:3)
                    datum A=face(stock.bottom)
                    tolerance seat=size(drill.walls.near([{r},0,8]),fit:"H7")
                    {pilot}
                    tolerance coax=position(drill.walls,within:0.05,from:[A])
                }}"#
                );
                let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
                let text = partup::export_ap242(&model).unwrap();
                let defs = step::read_part_definitions(text.as_bytes()).unwrap();
                let part = step::read_part(text.as_bytes(), &defs[0]).unwrap();
                let doc = Document::parse(text.into_bytes()).unwrap();
                let report = read(&doc, &defs).unwrap();
                assert!(report.findings.is_empty(), "{:?}", report.findings);
                let pmi = &report.parts[0];
                let pos = pmi
                    .tolerances
                    .iter()
                    .find(|t| t.kind == ToleranceKind::Position)
                    .unwrap();
                let ToleranceTarget::Feature(pos_id) = pos.target else {
                    panic!()
                };
                let radius_for = |id| {
                    let ids = anchors(pmi, id);
                    assert_eq!(ids.len(), 1);
                    let f = &part.faces[ids[0]];
                    let Surface::Cylinder { radius, .. } = &f.surface else {
                        panic!()
                    };
                    assert!(f.reversed);
                    *radius
                };
                assert!((radius_for(pos_id) - 3.5).abs() < 1e-9);
                for (i, d) in pmi.dimensions.iter().enumerate() {
                    let DimensionKind::Size { feature, .. } = d.kind else {
                        panic!()
                    };
                    let expected = if i == 0 { r } else { 3.5 };
                    assert!((radius_for(feature) - expected).abs() < 1e-9);
                    assert_eq!(feature == pos_id, i != 0);
                }
            }
        }
    }
}
