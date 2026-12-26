use partup::{Model, evaluate, export_ap242, export_step, parse};
const SOURCE: &str = include_str!("../examples/bearing.part");
fn model(s: &str) -> Result<Model, String> {
    evaluate(&parse(s)?, &Default::default())
}

#[test]
fn invalid_declarations() {
    for (old, new) in [
        ("bearing.wall", "missing.wall"),
        ("plate.bottom", "plate.wall"),
        ("plate.top", "bearing.top"),
        ("H7", "h7"),
        ("[A]", "[B]"),
        ("0.05", "0"),
        ("5, -3", "29, -3"),
        ("location =", "seat ="),
        ("datum A", "datum A = face(plate.top) datum A"),
    ] {
        assert!(model(&SOURCE.replace(old, new)).is_err(), "{new}");
    }
}
#[cfg(not(feature = "ap242"))]
#[test]
fn cannot_drop_pmi() {
    let m = model(SOURCE).unwrap();
    assert!(export_step(&m).is_err());
    assert!(export_ap242(&m).is_err());
}
#[cfg(feature = "ap242")]
mod enabled {
    use super::*;
    use haecceity::{express, geom::Surface, p21::Document, pmi::*, step};
    #[test]
    fn plain_files() {
        for source in [
            include_str!("../examples/blank.part"),
            include_str!("../examples/pin.part"),
            include_str!("../examples/coupon.part"),
        ] {
            let m = model(source).unwrap();
            assert!(export_step(&m).unwrap().contains("AUTOMOTIVE_DESIGN"));
            let text = export_ap242(&m).unwrap();
            assert!(text.contains("AP242_MANAGED"));
            let part = step::read_step(text.as_bytes()).unwrap();
            let original = step::read_step(export_step(&m).unwrap().as_bytes()).unwrap();
            assert!(
                (part.solid_inertia(0).unwrap().volume - original.solid_inertia(0).unwrap().volume)
                    .abs()
                    < 1e-6
            );
        }
    }
    fn face(p: &PartPmi, id: FeatureId) -> usize {
        let Feature::Items(items) = &p.features[id.0] else {
            panic!()
        };
        let [Anchor::Face(index)] = items.as_slice() else {
            panic!()
        };
        index.0
    }
    #[test]
    fn semantic_round_trip() {
        for (role, z, dia) in [("bottom", 0., 12.), ("top", 10., 16.5)] {
            let src = SOURCE.replace("plate.bottom", &format!("plate.{role}"));
            let m = evaluate(&parse(&src).unwrap(), &[("dia".into(), dia)].into()).unwrap();
            let text = export_step(&m).unwrap();
            assert!(text.contains("ADVANCED_FACE('bearing.wall'"));
            assert!(text.contains(&format!("ADVANCED_FACE('plate.{role}'")));
            let defs = step::read_part_definitions(text.as_bytes()).unwrap();
            let part = step::read_part(text.as_bytes(), &defs[0]).unwrap();
            let doc = Document::parse(text.into_bytes()).unwrap();
            assert!(doc.file_schema().unwrap()[0].starts_with("AP242_"));
            let violations = express::validate_document(&doc);
            assert!(violations.is_empty(), "{violations:?}");
            let read = read(&doc, &defs).unwrap();
            assert!(read.findings.is_empty(), "{:?}", read.findings);
            let p = &read.parts[0];
            assert_eq!(
                (p.datums.len(), p.dimensions.len(), p.tolerances.len()),
                (1, 1, 1)
            );
            let datum = &p.datums[0];
            assert_eq!(datum.label().as_str(), "A");
            let Surface::Plane { frame } = &part.faces[face(p, datum.feature().unwrap())].surface
            else {
                panic!()
            };
            assert_eq!(frame.origin[2], z);
            let dim = &p.dimensions[0];
            let DimTolerance::Fit { class, .. } = &dim.tolerance else {
                panic!()
            };
            assert_eq!(class.to_string(), "H7");
            assert_eq!(dim.nominal.as_ref().unwrap().quantity.si(), dia);
            let DimensionKind::Size {
                feature,
                kind: SizeKind::Diameter,
                ..
            } = dim.kind
            else {
                panic!()
            };
            let Surface::Cylinder { frame, radius } = &part.faces[face(p, feature)].surface else {
                panic!()
            };
            assert_eq!(
                [frame.origin[0], frame.origin[1], *radius],
                [5., -3., dia / 2.]
            );
            let pos = &p.tolerances[0];
            assert_eq!(pos.target, ToleranceTarget::Feature(feature));
            assert_eq!(pos.kind, ToleranceKind::Position);
            assert_eq!(pos.magnitude.as_ref().unwrap().quantity.si(), 0.05);
            assert_eq!(pos.zone.as_ref().unwrap().form, ZoneForm::WithinACylinder);
            assert_eq!(
                pos.datums.as_ref().unwrap().compartments()[0].references,
                [DatumReference::new(DatumId(0))]
            );
            let v = part.solid_inertia(0).unwrap().volume;
            assert!((v - (2400. - std::f64::consts::PI * dia * dia / 4.) * 10.).abs() < 1e-6);
        }
    }
    #[test]
    fn individual_requirements() {
        for (omitted, expected) in [
            ("tolerance location", (1, 1, 0)),
            ("tolerance seat", (1, 0, 1)),
            ("tolerance", (1, 0, 0)),
            ("datum", (0, 1, 0)),
        ] {
            let s = SOURCE
                .lines()
                .filter(|l| {
                    !l.contains(omitted)
                        && !(omitted == "datum" && l.contains("tolerance location"))
                })
                .collect::<Vec<_>>()
                .join("\n");
            let text = export_step(&model(&s).unwrap()).unwrap();
            let defs = step::read_part_definitions(text.as_bytes()).unwrap();
            let doc = Document::parse(text.into_bytes()).unwrap();
            assert!(doc.file_schema().unwrap()[0].starts_with("AP242_"));
            let violations = express::validate_document(&doc);
            assert!(violations.is_empty(), "{omitted}: {violations:?}");
            let read = read(&doc, &defs).unwrap();
            assert!(read.findings.is_empty(), "{omitted}: {:?}", read.findings);
            let p = &read.parts[0];
            assert_eq!(
                (p.datums.len(), p.dimensions.len(), p.tolerances.len()),
                expected,
                "{omitted}"
            );
        }
    }
}
