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

fn named_faces(part: &Part, doc: &Document, key: &str) -> Result<Vec<usize>> {
    let matches: Vec<_> = (0..part.faces.len())
        .filter(|&i| {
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
        })
        .collect();
    if matches.is_empty() {
        return Err(format!("no face named {key}").into());
    }
    Ok(matches)
}

fn named(part: &Part, doc: &Document, key: &str) -> Result<usize> {
    let matches = named_faces(part, doc, key)?;
    let [id] = matches.as_slice() else {
        return Err(format!("ambiguous face {key}").into());
    };
    Ok(*id)
}
fn named_cylinder_faces(
    part: &Part,
    doc: &Document,
    feature: &str,
    diameter: f64,
    internal: bool,
) -> Result<Vec<usize>> {
    let prefix = format!("{feature}.");
    let start_key = format!("{feature}.start");
    let end_key = format!("{feature}.end");
    let mut matches = Vec::new();
    for i in 0..part.faces.len() {
        let Some(src) = part.face_source(i) else {
            continue;
        };
        let Some(RawEntity::Simple {
            name, attributes, ..
        }) = doc.get(src.entity)
        else {
            continue;
        };
        let Some(Attribute::String(names)) = attributes.first() else {
            continue;
        };
        if name != "ADVANCED_FACE" {
            continue;
        }
        let owned = names
            .split(';')
            .any(|n| n.starts_with(&prefix) && n != start_key && n != end_key);
        if !owned {
            continue;
        }
        let face = &part.faces[i];
        let Surface::Cylinder { radius, .. } = &face.surface else {
            continue;
        };
        if face.reversed == internal && (2. * radius - diameter).abs() <= 1e-6 {
            matches.push(i);
        }
    }
    if matches.is_empty() {
        return Err(format!("no cylindrical face for {feature}").into());
    }
    Ok(matches)
}

// A selector witness is resolved on the actual final kernel body. Transfer the
// association through the source writer using a reserved, export-only name.
fn witness_tag(name: &str) -> String {
    format!("partup:size:{name}.face")
}

fn planar_tag(name: &str) -> String {
    format!("partup:plane:{name}.face")
}

fn cap_role(cap: crate::ir::Cap) -> &'static str {
    match cap {
        crate::ir::Cap::Top => "top",
        crate::ir::Cap::Bottom => "bottom",
        crate::ir::Cap::Start => "start",
        crate::ir::Cap::End => "end",
        crate::ir::Cap::Front => "front",
    }
}

fn planar_tag_required(m: &Model, feature: &str, cap: crate::ir::Cap, count: usize) -> bool {
    count > 1
        || cap == crate::ir::Cap::Front
        || matches!(cap, crate::ir::Cap::Top | crate::ir::Cap::Bottom)
            && m.sweeps()
                .any(|f| f.feature == feature && f.plane != crate::ir::Plane::Xy)
}

fn planar_indices(
    m: &Model,
    part: &Part,
    doc: &Document,
    name: &str,
    feature: &str,
    cap: crate::ir::Cap,
    count: usize,
) -> Result<Vec<usize>> {
    let ids = if planar_tag_required(m, feature, cap, count) {
        named_faces(part, doc, &planar_tag(name))?
    } else {
        let suffix = match cap {
            crate::ir::Cap::Top | crate::ir::Cap::End => "end",
            crate::ir::Cap::Bottom | crate::ir::Cap::Start => "start",
            crate::ir::Cap::Front => "front",
        };
        vec![named(part, doc, &format!("{feature}.{suffix}"))?]
    };
    if ids.len() != count {
        return Err(format!("{name}: planar PMI face count changed").into());
    }
    Ok(ids)
}

pub(crate) fn tagged_size_body(
    m: &Model,
    body: &springrep::topo::Brep,
) -> crate::Result<Option<springrep::topo::Brep>> {
    let mut tagged = None;
    for (name, feature, role, point, diameter, internal) in m
        .pmi
        .fits
        .iter()
        .map(|f| {
            (
                &f.name, &f.feature, &f.role, f.witness, f.diameter, f.internal,
            )
        })
        .chain(m.pmi.size_deviations.iter().map(|d| {
            (
                &d.name, &d.feature, &d.role, d.witness, d.diameter, d.internal,
            )
        }))
        .chain(m.pmi.position.iter().map(|z| {
            (
                &z.name,
                &z.feature,
                &z.role,
                z.witness,
                z.bore_diameter,
                true,
            )
        }))
    {
        let Some(point) = point else { continue };
        let (id, selected_diameter, selected_internal) =
            crate::step::select::size_witness(body, name, feature, role, point)?;
        if (selected_diameter - diameter).abs() > 1e-6 || selected_internal != internal {
            return Err(crate::Error::model(format!(
                "{name}: size witness geometry changed"
            )));
        }
        let copy = tagged.get_or_insert_with(|| body.clone());
        let mut names = copy.face(id).names.clone();
        names.insert(springrep::topo::FaceName::new(
            format!("partup:size:{name}"),
            "face",
        ));
        copy.set_face_names(id, names);
    }
    for (name, feature, cap, count) in m
        .pmi
        .datums
        .iter()
        .map(|d| (&d.name, &d.feature, d.cap, d.face_count))
        .chain(
            m.pmi
                .flatness
                .iter()
                .map(|d| (&d.name, &d.feature, d.cap, d.face_count)),
        )
    {
        if !planar_tag_required(m, feature, cap, count) {
            continue;
        }
        let ids = crate::step::select::planar_pmi_faces(body, feature, cap_role(cap))?;
        if ids.len() != count {
            return Err(crate::Error::model(format!(
                "{name}: planar PMI face count changed"
            )));
        }
        let copy = tagged.get_or_insert_with(|| body.clone());
        for id in ids {
            let mut names = copy.face(id).names.clone();
            names.insert(springrep::topo::FaceName::new(
                format!("partup:plane:{name}"),
                "face",
            ));
            copy.set_face_names(id, names);
        }
    }
    Ok(tagged)
}
fn attach(p: &mut PartPmi, index: usize) -> FeatureId {
    attach_many(p, &[index])
}
fn attach_many(p: &mut PartPmi, indices: &[usize]) -> FeatureId {
    let items: Vec<Anchor> = indices
        .iter()
        .map(|&i| Anchor::Face(FaceIndex(i)))
        .collect();
    if let Some(pos) = p
        .features
        .iter()
        .position(|f| matches!(f, Feature::Items(existing) if *existing == items))
    {
        return FeatureId(pos);
    }
    let id = FeatureId(p.features.len());
    p.features.push(Feature::Items(items));
    id
}
// A straight circular cutter can leave multiple disconnected bore segments.
// Connected faces sharing an edge remain one feature (for example a split seam).
fn attach_size(
    m: &Model,
    p: &mut PartPmi,
    part: &Part,
    feature: &str,
    indices: &[usize],
) -> FeatureId {
    let straight_cut = m.sweeps().any(|s| s.feature == feature && s.op == crate::ir::Boolean::Cut && matches!(&s.motion, crate::ir::Motion::Tube { points, spline: false, bend: None, bore: None } if points.len() == 2));
    if !straight_cut || indices.len() < 2 {
        return attach_many(p, indices);
    }
    let mut remaining = indices.to_vec();
    let mut groups = Vec::new();
    while let Some(first) = remaining.first().copied() {
        remaining.remove(0);
        let mut component = vec![first];
        let mut cursor = 0;
        while cursor < component.len() {
            let edges = part.faces[component[cursor]]
                .loops
                .iter()
                .flat_map(|l| l.edges.iter().map(|e| e.0))
                .collect::<std::collections::BTreeSet<_>>();
            remaining.retain(|&candidate| {
                let connected = part.faces[candidate]
                    .loops
                    .iter()
                    .any(|l| l.edges.iter().any(|e| edges.contains(&e.0)));
                if connected {
                    component.push(candidate);
                }
                !connected
            });
            cursor += 1;
        }
        component.sort_unstable();
        groups.push(component);
    }
    if groups.len() == 1 {
        return attach_many(p, indices);
    }
    let members = groups.iter().map(|faces| attach_many(p, faces)).collect();
    let id = FeatureId(p.features.len());
    p.features.push(Feature::Group {
        members,
        kind: GroupKind::PatternOfFeatures,
    });
    id
}

fn parse_iso286_class(class: &str) -> Result<Iso286Class> {
    let split = class
        .find(|c: char| c.is_ascii_digit())
        .ok_or_else(|| format!("invalid ISO 286 fit class {class:?}"))?;
    let (dev, grade) = class.split_at(split);
    Ok(Iso286Class::new(
        FundamentalDeviation::parse(dev)?,
        ToleranceGrade::parse(grade)?,
    ))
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
        let indices = planar_indices(
            m,
            part,
            doc,
            &face.name,
            &face.feature,
            face.cap,
            face.face_count,
        )?;
        let feature = attach_many(&mut p, &indices);
        p.datums
            .push(Datum::new(DatumLabel::new(label)?, Some(feature), vec![])?);
    }
    let mut bore_features = BTreeMap::<String, FeatureId>::new();
    for fit in &m.pmi.fits {
        let indices = if fit.witness.is_some() {
            vec![named(part, doc, &witness_tag(&fit.name))?]
        } else if m.hole.as_ref().is_some_and(|h| h.name == fit.feature) && fit.internal {
            vec![named(part, doc, &format!("{}.side", fit.feature))?]
        } else {
            named_cylinder_faces(part, doc, &fit.feature, fit.diameter, fit.internal)?
        };
        let fid = attach_size(m, &mut p, part, &fit.feature, &indices);
        if fit.internal && fit.witness.is_none() {
            bore_features.insert(fit.feature.clone(), fid);
        }
        let class = parse_iso286_class(&fit.class)?;
        let mut size = Dimension::new(
            DimensionKind::Size {
                feature: fid,
                kind: SizeKind::Diameter,
                path: None,
                angle: None,
            },
            DimTolerance::Fit {
                class,
                limits: None,
            },
        );
        size.nominal = Some(mm(fit.diameter)?);
        p.dimensions.push(size);
    }
    for dev in &m.pmi.size_deviations {
        let indices = if dev.witness.is_some() {
            vec![named(part, doc, &witness_tag(&dev.name))?]
        } else if m.hole.as_ref().is_some_and(|h| h.name == dev.feature) && dev.internal {
            vec![named(part, doc, &format!("{}.side", dev.feature))?]
        } else {
            named_cylinder_faces(part, doc, &dev.feature, dev.diameter, dev.internal)?
        };
        let fid = attach_size(m, &mut p, part, &dev.feature, &indices);
        if dev.internal && dev.witness.is_none() {
            bore_features.entry(dev.feature.clone()).or_insert(fid);
        }
        let upper = if dev.plus == 0.0 { 0.0 } else { dev.plus };
        let lower = if dev.minus == 0.0 { 0.0 } else { -dev.minus };
        let bounds = Bounds::new(mm(upper)?, mm(lower)?)?;
        let mut size = Dimension::new(
            DimensionKind::Size {
                feature: fid,
                kind: SizeKind::Diameter,
                path: None,
                angle: None,
            },
            DimTolerance::Deviations(bounds),
        );
        size.nominal = Some(mm(dev.diameter)?);
        p.dimensions.push(size);
    }
    if m.pmi.fits.is_empty() && m.pmi.h7.is_some() {
        let name = m
            .hole
            .as_ref()
            .map(|h| &h.name)
            .ok_or("missing named bore")?;
        let wall = attach(&mut p, named(part, doc, &format!("{name}.side"))?);
        bore_features.insert(name.clone(), wall);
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
        let bore_name = if !zone.feature.is_empty() {
            zone.feature.as_str()
        } else {
            m.hole
                .as_ref()
                .map(|h| h.name.as_str())
                .ok_or("missing named bore")?
        };
        let wall = if zone.witness.is_some() {
            attach(&mut p, named(part, doc, &witness_tag(&zone.name))?)
        } else if let Some(&existing) = bore_features.get(bore_name) {
            existing
        } else if m.hole.as_ref().is_some_and(|h| h.name == bore_name) {
            attach(&mut p, named(part, doc, &format!("{bore_name}.side"))?)
        } else {
            let indices = named_cylinder_faces(part, doc, bore_name, zone.bore_diameter, true)?;
            attach_many(&mut p, &indices)
        };
        let mut pos =
            GeometricTolerance::new(ToleranceKind::Position, ToleranceTarget::Feature(wall));
        pos.magnitude = Some(mm(zone.diameter)?);
        pos.zone = Some(Zone::new(ZoneForm::WithinACylinder));
        let compartments = std::iter::once(zone.datum)
            .chain(zone.secondary_datum)
            .map(|datum| {
                let mut reference = Compartment::default();
                reference
                    .references
                    .push(DatumReference::new(DatumId(datum)));
                reference
            })
            .collect();
        pos.datums = Some(DatumSystem::new(compartments)?);
        p.tolerances.push(pos);
    }
    for flat in &m.pmi.flatness {
        let indices = planar_indices(
            m,
            part,
            doc,
            &flat.name,
            &flat.feature,
            flat.cap,
            flat.face_count,
        )?;
        let fid = attach_many(&mut p, &indices);
        let mut tol =
            GeometricTolerance::new(ToleranceKind::Flatness, ToleranceTarget::Feature(fid));
        tol.magnitude = Some(mm(flat.within)?);
        p.tolerances.push(tol);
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
    for sweep in m
        .sweeps()
        .filter(|f| f.op == crate::ir::Boolean::Add && f.motion == crate::ir::Motion::Linear)
    {
        let cap_roles = if sweep.plane == crate::ir::Plane::Xy {
            [("start", "bottom", 0.), ("end", "top", sweep.height)]
        } else {
            [("start", "start", 0.), ("end", "end", sweep.height)]
        };
        for (suffix, role, z) in cap_roles {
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
        labels.entry(i).or_default().push(format!("{hole}.wall"));
    }
    for fit in &m.pmi.fits {
        if m.hole.as_ref().is_some_and(|h| {
            fit.witness.is_none()
                && h.name == fit.feature
                && matches!(fit.role.as_str(), "wall" | "walls")
        }) {
            continue;
        }
        let (indices, key) = if fit.witness.is_some() {
            (
                vec![named(original, source, &witness_tag(&fit.name))?],
                format!("{}.size:{}", fit.feature, fit.name),
            )
        } else {
            (
                named_cylinder_faces(original, source, &fit.feature, fit.diameter, fit.internal)?,
                format!("{}.{}", fit.feature, fit.role),
            )
        };
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical fit face".into());
            };
            if face.reversed != fit.internal || (2. * radius - fit.diameter).abs() > 1e-6 {
                return Err("fit face geometry mismatch".into());
            }
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    for dev in &m.pmi.size_deviations {
        if m.hole.as_ref().is_some_and(|h| {
            dev.witness.is_none()
                && h.name == dev.feature
                && matches!(dev.role.as_str(), "wall" | "walls")
        }) {
            continue;
        }
        let (indices, key) = if dev.witness.is_some() {
            (
                vec![named(original, source, &witness_tag(&dev.name))?],
                format!("{}.size:{}", dev.feature, dev.name),
            )
        } else {
            (
                named_cylinder_faces(original, source, &dev.feature, dev.diameter, dev.internal)?,
                format!("{}.{}", dev.feature, dev.role),
            )
        };
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical size tolerance face".into());
            };
            if face.reversed != dev.internal || (2. * radius - dev.diameter).abs() > 1e-6 {
                return Err("size tolerance face geometry mismatch".into());
            }
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    for (name, feature, cap, count) in m
        .pmi
        .datums
        .iter()
        .map(|d| (&d.name, &d.feature, d.cap, d.face_count))
        .chain(
            m.pmi
                .flatness
                .iter()
                .map(|d| (&d.name, &d.feature, d.cap, d.face_count)),
        )
    {
        if !planar_tag_required(m, feature, cap, count) {
            continue;
        }
        let key = format!("{feature}.{}", cap_role(cap));
        for i in planar_indices(m, original, source, name, feature, cap, count)? {
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    if let Some(zone) = &m.pmi.position
        && zone.witness.is_some()
    {
        let i = named(original, source, &witness_tag(&zone.name))?;
        let Surface::Cylinder { radius, .. } = &part.faces[i].surface else {
            return Err("expected cylindrical position face".into());
        };
        if !part.faces[i].reversed || (2. * radius - zone.bore_diameter).abs() > 1e-6 {
            return Err("position face geometry mismatch".into());
        }
        labels
            .entry(i)
            .or_default()
            .push(format!("{}.position:{}", zone.feature, zone.name));
    }
    if let Some(zone) = &m.pmi.position
        && zone.witness.is_none()
        && !zone.feature.is_empty()
        && !m.hole.as_ref().is_some_and(|h| h.name == zone.feature)
        && !m.pmi.fits.iter().any(|f| {
            f.witness.is_none()
                && f.feature == zone.feature
                && matches!(f.role.as_str(), "wall" | "walls")
        })
        && !m.pmi.size_deviations.iter().any(|d| {
            d.witness.is_none()
                && d.feature == zone.feature
                && matches!(d.role.as_str(), "wall" | "walls")
        })
    {
        let indices =
            named_cylinder_faces(original, source, &zone.feature, zone.bore_diameter, true)?;
        let key = format!("{}.wall", zone.feature);
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical bore face".into());
            };
            if !face.reversed || (2. * radius - zone.bore_diameter).abs() > 1e-6 {
                return Err("bore face geometry mismatch".into());
            }
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    for (index, keys) in labels {
        label(index, keys.join(";"))?;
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
