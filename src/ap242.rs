//! Bridge SpringRep operation names to Haecceity topology, then check the written file.
use crate::{Model, UuidPolicy};
use haecceity::{
    brep::Part,
    brep_write::{self, WriteOptions},
    geom::Surface,
    p21::{Attribute, Document, RawEntity},
    pmi::{self, *},
    step,
};
use std::collections::BTreeMap;
use uuid::Uuid;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn mm(n: f64) -> Result<Value> {
    Ok(Value::new(Quantity::Length(Length::new(
        Decimal::parse(&haecceity::p21::encode_real(n)?)?,
        LengthUnit::Millimetre,
    ))))
}

fn named(part: &Part, doc: &Document, key: &str) -> Result<usize> {
    let mut matches = (0..part.faces.len()).filter(|&i| {
        let Some(src) = part.face_source(i) else {
            return false;
        };
        let Some(RawEntity::Simple {
            name, attributes, ..
        }) = doc.get(src.entity)
        else {
            return false;
        };
        let Some(Attribute::String(names)) = attributes.first() else {
            return false;
        };
        name == "ADVANCED_FACE" && names.split(';').any(|n| n == key)
    });
    let id = matches
        .next()
        .ok_or_else(|| format!("no face named {key}"))?;
    if matches.next().is_some() {
        return Err(format!("ambiguous face {key}").into());
    }
    Ok(id)
}
fn attach(p: &mut PartPmi, index: usize) -> FeatureId {
    let id = FeatureId(p.features.len());
    p.features
        .push(Feature::Items(vec![Anchor::Face(FaceIndex(index))]));
    id
}
fn diameter(m: &Model) -> Result<f64> {
    m.hole
        .as_ref()
        .map(|h| h.diameter)
        .ok_or_else(|| "expected a bore".into())
}
fn author(m: &Model, part: &Part, doc: &Document) -> Result<PartPmi> {
    let mut p = PartPmi::default();
    for face in &m.pmi.datums {
        let label = &face.name;
        let key = format!(
            "{}.{}",
            face.feature,
            if face.cap == crate::ir::Cap::Top {
                "end"
            } else {
                "start"
            }
        );
        let feature = attach(&mut p, named(part, doc, &key)?);
        p.datums
            .push(Datum::new(DatumLabel::new(label)?, Some(feature), vec![])?);
    }
    if m.pmi.h7.is_some() || m.pmi.position.is_some() {
        let name = m
            .hole
            .as_ref()
            .map(|h| &h.name)
            .ok_or("missing named bore")?;
        let wall = attach(&mut p, named(part, doc, &format!("{name}.side"))?);
        if m.pmi.h7.is_some() {
            let class = Iso286Class::new(
                FundamentalDeviation::new(DeviationLetter::H, FitFeature::Hole),
                ToleranceGrade::It7,
            );
            let mut size = Dimension::new(
                DimensionKind::Size {
                    feature: wall,
                    kind: SizeKind::Diameter,
                    path: None,
                    angle: None,
                },
                DimTolerance::Fit {
                    class,
                    limits: None,
                },
            );
            size.nominal = Some(mm(diameter(m)?)?);
            p.dimensions.push(size);
        }
        if let Some(zone) = &m.pmi.position {
            let mut pos =
                GeometricTolerance::new(ToleranceKind::Position, ToleranceTarget::Feature(wall));
            pos.magnitude = Some(mm(zone.diameter)?);
            pos.zone = Some(Zone::new(ZoneForm::WithinACylinder));
            let mut reference = Compartment::default();
            reference
                .references
                .push(DatumReference::new(DatumId(zone.datum)));
            pos.datums = Some(DatumSystem::new(vec![reference])?);
            p.tolerances.push(pos);
        }
    }
    Ok(p)
}

// Track native label support at https://github.com/pzfreo/quiddity/issues/860.
// The geometry writer creates fresh STEP entities. Rebind using the reported
// face order, cross-check against geometry, and label only unambiguous roles.
fn label_faces(
    m: &Model,
    bytes: Vec<u8>,
    original: &Part,
    source: &Document,
    namespace: Option<Uuid>,
    expected: &mut PartPmi,
) -> Result<Vec<u8>> {
    let part = step::read_step(&bytes)?;
    let doc = Document::parse(bytes)?;
    if part.solids.len() != 1 || part.faces.len() != original.faces.len() {
        return Err("AP242 topology changed".into());
    }
    let mut edit = haecceity::p21::Edit::new();
    let mut faces = BTreeMap::<String, Vec<(usize, u64)>>::new();
    let mut label = |index: usize, key: String| -> Result<()> {
        let id = part.face_source(index).ok_or("missing face source")?.entity;
        let mut record = doc.get(id).ok_or("missing face entity")?.clone();
        let RawEntity::Simple {
            name, attributes, ..
        } = &mut record
        else {
            return Err("unexpected complex face".into());
        };
        if name != "ADVANCED_FACE" {
            return Err("expected ADVANCED_FACE".into());
        }
        for role in key.split(';') {
            faces.entry(role.to_owned()).or_default().push((index, id));
        }
        *attributes.first_mut().ok_or("missing name field")? = Attribute::String(key);
        edit.replace(id, record);
        Ok(())
    };
    let mut labels = std::collections::BTreeMap::<usize, Vec<String>>::new();
    for sweep in m.sweeps().filter(|f| f.motion == crate::ir::Motion::Linear) {
        for (suffix, role, z) in [("start", "bottom", 0.), ("end", "top", sweep.height)] {
            let key = format!("{}.{role}", sweep.feature);
            if m.topology.face(&key).is_err() {
                continue;
            }
            let i = named(original, source, &format!("{}.{suffix}", sweep.feature))?;
            let Surface::Plane { frame } = &part.faces[i].surface else {
                return Err("expected planar cap".into());
            };
            if (sweep.plane.local(frame.origin)[2] - (z + sweep.base)).abs() > 1e-7
                || sweep.plane.local(frame.z)[2].abs() < 1. - 1e-9
            {
                return Err("cap geometry mismatch".into());
            }
            labels.entry(i).or_default().push(key);
        }
    }
    for (index, keys) in labels {
        label(index, keys.join(";"))?;
    }
    if let Some(operation) = &m.hole {
        let hole = &operation.name;
        let i = named(original, source, &format!("{hole}.side"))?;
        let face = &part.faces[i];
        let Surface::Cylinder { frame, radius } = &face.surface else {
            return Err("expected cylindrical bore".into());
        };
        if !face.reversed
            || (2. * radius - diameter(m)?).abs() > 1e-7
            || m.first.plane.local(frame.z)[2].abs() < 1. - 1e-9
            || (m.first.plane.local(frame.origin)[0] - operation.center[0]).abs() > 1e-7
            || (m.first.plane.local(frame.origin)[1] - operation.center[1]).abs() > 1e-7
        {
            return Err("bore geometry mismatch".into());
        }
        label(i, format!("{hole}.wall"))?;
    }
    if let Some(ns) = namespace
        && !faces.is_empty()
    {
        add_uuids(&doc, &mut edit, ns, faces, expected)?;
    }
    Ok(doc.apply(&edit)?.bytes)
}
// Permanent identity root. Changing this would invalidate existing exports.
const PARTUP: Uuid = Uuid::from_u128(0xda315302_bd25_49d2_9bee_22462e111705);

fn add_uuids(
    doc: &Document,
    edit: &mut haecceity::p21::Edit,
    ns: Uuid,
    faces: BTreeMap<String, Vec<(usize, u64)>>,
    expected: &mut PartPmi,
) -> Result<()> {
    use haecceity::p21::{Attribute as A, simple};
    let mut shapes = doc.iter().filter_map(|(_, record)| match record {
        RawEntity::Simple {
            name, attributes, ..
        } if name == "SHAPE_DEFINITION_REPRESENTATION" => Some(attributes.as_slice()),
        _ => None,
    });
    let Some([shape, rep]) = shapes.next() else {
        return Err("missing AP242 shape definition".into());
    };
    if shapes.next().is_some() {
        return Err("ambiguous AP242 shape definition".into());
    }
    let attribute = |name: &str, item| {
        simple(
            "V5_UUID_ATTRIBUTE",
            vec![
                A::String(Uuid::new_v5(&ns, name.as_bytes()).to_string()),
                A::Typed {
                    type_name: "UUID_SET_ITEM".into(),
                    value: Box::new(A::List(vec![item])),
                },
            ],
        )
    };
    let mut features = BTreeMap::<&str, std::collections::BTreeSet<(usize, u64)>>::new();
    for (role, ids) in &faces {
        let (feature, _) = role.rsplit_once('.').ok_or("missing AP242 face role")?;
        features.entry(feature).or_default().extend(ids);
        // Never derive an identity from the writer's entity order.
        if let [(_, id)] = ids.as_slice() {
            edit.add(attribute(role, A::EntityRef(*id)));
        }
    }
    for (name, ids) in features {
        let aspect = edit.add(simple(
            "SHAPE_ASPECT",
            vec![
                A::String(name.into()),
                A::String(String::new()),
                shape.clone(),
                A::Enum("T".into()),
            ],
        ));
        edit.add(attribute(name, aspect.to_ref()));
        // Each new shape aspect is a semantic feature on readback.
        expected.features.push(Feature::Items(
            ids.iter()
                .map(|&(i, _)| Anchor::Face(FaceIndex(i)))
                .collect(),
        ));
        for (_, id) in ids {
            edit.add(simple(
                "GEOMETRIC_ITEM_SPECIFIC_USAGE",
                vec![
                    A::String(String::new()),
                    A::String(String::new()),
                    aspect.to_ref(),
                    rep.clone(),
                    A::EntityRef(id),
                ],
            ));
        }
    }
    Ok(())
}

pub(crate) fn convert(m: &Model, source: String, policy: &UuidPolicy) -> crate::Result<String> {
    convert_inner(m, source, policy).map_err(|e| crate::Error::export(e.to_string()))
}

fn convert_inner(m: &Model, source: String, policy: &UuidPolicy) -> Result<String> {
    let namespace = match policy {
        UuidPolicy::PartName => Some(Uuid::new_v5(&PARTUP, m.name.as_bytes())),
        UuidPolicy::Namespace(value) => {
            Some(Uuid::parse_str(value).map_err(|_| "invalid UUID namespace")?)
        }
        UuidPolicy::Disabled => None,
    };
    let original = step::read_step(source.as_bytes())?;
    let doc = Document::parse(source.into_bytes())?;
    let p = author(m, &original, &doc)?;
    let options = WriteOptions::new(&m.name).with_pmi((!m.pmi.is_empty()).then_some(&p));
    let (bytes, report) = brep_write::write_step(&original, &options)?;
    if let Some(carried) = report.pmi
        && !carried.refused.is_empty()
    {
        return Err(format!("PMI refused: {:?}", carried.refused).into());
    }
    if !report.face_order_preserved {
        return Err("cannot establish AP242 face correspondence".into());
    }
    let mut expected = pmi::write::standard_form(&p);
    let bytes = label_faces(m, bytes, &original, &doc, namespace, &mut expected)?;
    let defs = step::read_part_definitions(&bytes)?;
    let out = Document::parse(bytes)?;
    let read = pmi::read(&out, &defs)?;
    if !read.findings.is_empty() {
        return Err(format!("PMI findings on reimport: {:?}", read.findings).into());
    }
    if read.parts.len() != 1 || read.parts[0] != expected {
        return Err(format!(
            "PMI readback mismatch: expected {expected:?}, got {:?}",
            read.parts
        )
        .into());
    }
    Ok(String::from_utf8(out.bytes().to_vec())?)
}
