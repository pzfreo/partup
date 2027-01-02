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
use std::collections::{BTreeMap, BTreeSet};
use uuid::Uuid;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn length_mm(n: f64) -> Result<Length> {
    Ok(Length::new(
        Decimal::parse(&haecceity::p21::encode_real(n)?)?,
        LengthUnit::Millimetre,
    ))
}

fn mm(n: f64) -> Result<Value> {
    Ok(Value::new(Quantity::Length(length_mm(n)?)))
}

fn uda_set(
    name: &str,
    on: Option<NoteOwner>,
    items: Vec<(String, AttributeValue)>,
) -> AttributeSet {
    let mut set = AttributeSet::default();
    set.name = name.to_owned();
    set.on = on;
    set.items = items;
    set.description = Some("user defined attribute".to_owned());
    set.general_property = Some(GeneralProperty::new(String::new(), name.to_owned()));
    set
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
fn face_axial_span(part: &Part, face_idx: usize, pa: [f64; 3], da: [f64; 3]) -> Option<[f64; 2]> {
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    let mut push = |p: [f64; 3]| {
        let t = (p[0] - pa[0]) * da[0] + (p[1] - pa[1]) * da[1] + (p[2] - pa[2]) * da[2];
        t_min = t_min.min(t);
        t_max = t_max.max(t);
    };
    let face = &part.faces[face_idx];
    for lp in &face.loops {
        if let Some(v) = lp.vertex {
            push(v);
        }
        for &(ei, _) in &lp.edges {
            let edge = &part.edges[ei];
            push(edge.start);
            push(edge.end);
            for &sp in &edge.samples {
                push(sp);
            }
        }
    }
    (t_min.is_finite() && t_max.is_finite()).then_some([t_min, t_max])
}

fn named_cylinder_faces(
    part: &Part,
    doc: &Document,
    feature: &str,
    diameter: f64,
    internal: bool,
    axis: Option<([f64; 3], [f64; 3])>,
    axial_span: Option<[f64; 2]>,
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
        let Surface::Cylinder { frame, radius } = &face.surface else {
            continue;
        };
        if face.reversed != internal || (2. * radius - diameter).abs() > 1e-4 {
            continue;
        }
        if let Some((pa, da)) = axis {
            let fz = frame.z;
            let cross = [
                fz[1] * da[2] - fz[2] * da[1],
                fz[2] * da[0] - fz[0] * da[2],
                fz[0] * da[1] - fz[1] * da[0],
            ];
            if cross[0].hypot(cross[1]).hypot(cross[2]) > 1e-4 {
                continue;
            }
            let diff = [
                frame.origin[0] - pa[0],
                frame.origin[1] - pa[1],
                frame.origin[2] - pa[2],
            ];
            let dot = diff[0] * da[0] + diff[1] * da[1] + diff[2] * da[2];
            let perp = [
                diff[0] - da[0] * dot,
                diff[1] - da[1] * dot,
                diff[2] - da[2] * dot,
            ];
            if perp[0].hypot(perp[1]).hypot(perp[2]) > 1e-3 {
                continue;
            }
            if let Some([want_min, want_max]) = axial_span {
                let Some([f_min, f_max]) = face_axial_span(part, i, pa, da) else {
                    continue;
                };
                if f_min < want_min - 1e-3 || f_max > want_max + 1e-3 {
                    continue;
                }
            }
        }
        matches.push(i);
    }
    if matches.is_empty() {
        return Err(format!("no cylindrical face for {feature}").into());
    }
    Ok(matches)
}

fn pilot_axial_span_mm(part: &Part, indices: &[usize]) -> Option<f64> {
    let mut groups: Vec<([f64; 3], [f64; 3], f64, f64)> = Vec::new();
    for &i in indices {
        let Surface::Cylinder { frame, .. } = &part.faces[i].surface else {
            continue;
        };
        let da = frame.z;
        let pa = frame.origin;
        let Some([f_min, f_max]) = face_axial_span(part, i, pa, da) else {
            continue;
        };
        let mut merged = false;
        for (gpa, gda, g_min, g_max) in &mut groups {
            let cross = [
                gda[1] * da[2] - gda[2] * da[1],
                gda[2] * da[0] - gda[0] * da[2],
                gda[0] * da[1] - gda[1] * da[0],
            ];
            if cross[0].hypot(cross[1]).hypot(cross[2]) > 1e-4 {
                continue;
            }
            let diff = [pa[0] - gpa[0], pa[1] - gpa[1], pa[2] - gpa[2]];
            let dot = diff[0] * gda[0] + diff[1] * gda[1] + diff[2] * gda[2];
            let perp = [
                diff[0] - gda[0] * dot,
                diff[1] - gda[1] * dot,
                diff[2] - gda[2] * dot,
            ];
            if perp[0].hypot(perp[1]).hypot(perp[2]) <= 1e-3 {
                if let Some([t0, t1]) = face_axial_span(part, i, *gpa, *gda) {
                    *g_min = g_min.min(t0);
                    *g_max = g_max.max(t1);
                }
                merged = true;
                break;
            }
        }
        if !merged {
            groups.push((pa, da, f_min, f_max));
        }
    }
    groups
        .into_iter()
        .map(|(_, _, t0, t1)| (t1 - t0).max(0.0))
        .filter(|&span| span > 1e-6)
        .fold(None, |acc: Option<f64>, s| {
            Some(acc.map_or(s, |a| a.max(s)))
        })
}

fn has_blind_pilot_floor(part: &Part, doc: &Document, feat: &str, indices: &[usize]) -> bool {
    let end_key = format!("{feat}.end");
    let start_key = format!("{feat}.start");
    let mut pilot_edges = BTreeSet::new();
    let mut pilot_cyls = Vec::new();
    for &i in indices {
        let face = &part.faces[i];
        if let Surface::Cylinder { frame, radius } = &face.surface {
            pilot_cyls.push((frame.origin, frame.z, *radius));
        }
        for lp in &face.loops {
            for &(ei, _) in &lp.edges {
                pilot_edges.insert(ei);
            }
        }
    }
    for i in 0..part.faces.len() {
        let face = &part.faces[i];
        if !matches!(face.surface, Surface::Plane { .. }) {
            continue;
        }
        let Some(src) = part.face_source(i) else {
            continue;
        };
        let Some(RawEntity::Simple {
            name, attributes, ..
        }) = doc.get(src.entity)
        else {
            continue;
        };
        if name != "ADVANCED_FACE" {
            continue;
        }
        let Some(Attribute::String(names)) = attributes.first() else {
            continue;
        };
        if !names.split(';').any(|n| n == end_key || n == start_key) {
            continue;
        }
        let mut touches_pilot = false;
        let mut pts = Vec::new();
        for lp in &face.loops {
            for &(ei, _) in &lp.edges {
                if pilot_edges.contains(&ei) {
                    touches_pilot = true;
                }
                let e = &part.edges[ei];
                pts.push(e.start);
                pts.push(e.end);
            }
        }
        if !touches_pilot || pts.is_empty() {
            continue;
        }
        // Distinguish a blind pilot floor (contained within the pilot radius) from an
        // annular counterbore shelf (whose outer boundary exceeds the pilot radius).
        let is_floor = pilot_cyls.iter().any(|&(origin, axis, radius)| {
            pts.iter().all(|&p| {
                let d = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
                let dot = d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2];
                let perp = [
                    d[0] - axis[0] * dot,
                    d[1] - axis[1] * dot,
                    d[2] - axis[2] * dot,
                ];
                perp[0].hypot(perp[1]).hypot(perp[2]) <= radius + 1e-3
            })
        });
        if is_floor {
            return true;
        }
    }
    false
}

fn clamp_blind_depth(nominal: f64, actual_span: Option<f64>) -> Option<f64> {
    let clamped = match actual_span {
        Some(span) if (nominal - span).abs() <= 1e-4 => nominal,
        Some(span) if span < nominal => (span * 1e6).round() / 1e6,
        _ => (nominal * 1e6).round() / 1e6,
    };
    (clamped > 1e-6).then_some(clamped)
}

fn tapped_hole_depth(
    m: &Model,
    part: &Part,
    doc: &Document,
    feat: &str,
    indices: &[usize],
) -> (bool, Option<f64>) {
    if m.hole.as_ref().is_some_and(|h| h.name == feat) {
        return (true, None);
    }
    let actual_span = pilot_axial_span_mm(part, indices);
    for op in &m.following {
        match op {
            crate::ir::Operation::Drill(d) if d.name == feat => {
                return match d.depth {
                    None => (true, None),
                    Some(depth) => {
                        if !has_blind_pilot_floor(part, doc, feat, indices) {
                            return (true, None);
                        }
                        let mut top_clearance = 0.0_f64;
                        if let Some([_, cb_h]) = d.counterbore {
                            top_clearance = top_clearance.max(cb_h);
                        }
                        if let Some(cs_d) = d.countersink {
                            let half = d
                                .countersink_angle_rad
                                .unwrap_or(std::f64::consts::FRAC_PI_2)
                                * 0.5;
                            let sink_depth = (0.5 * cs_d - 0.5 * d.diameter) / half.tan();
                            if sink_depth.is_finite() && sink_depth > 0.0 {
                                top_clearance = top_clearance.max(sink_depth);
                            }
                        }
                        let threaded = (depth - top_clearance).max(0.0);
                        (false, clamp_blind_depth(threaded, actual_span))
                    }
                };
            }
            crate::ir::Operation::Sweep(s) if s.feature == feat => {
                return if matches!(
                    s.motion,
                    crate::ir::Motion::Through | crate::ir::Motion::PlacedThrough(_)
                ) || !has_blind_pilot_floor(part, doc, feat, indices)
                {
                    (true, None)
                } else if s.height > 0.0 {
                    (false, clamp_blind_depth(s.height, actual_span))
                } else {
                    (true, None)
                };
            }
            _ => {}
        }
    }
    (true, None)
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
    for (name, feature, role, point, witness, diameter, internal) in m
        .pmi
        .fits
        .iter()
        .map(|f| {
            (
                &f.name, &f.feature, &f.role, f.near, f.witness, f.diameter, f.internal,
            )
        })
        .chain(m.pmi.size_deviations.iter().map(|d| {
            (
                &d.name, &d.feature, &d.role, d.near, d.witness, d.diameter, d.internal,
            )
        }))
        .chain(m.pmi.position.iter().map(|z| {
            (
                &z.name,
                &z.feature,
                &z.role,
                z.witness,
                z.witness,
                z.bore_diameter,
                true,
            )
        }))
    {
        let Some(point) = point else { continue };
        // Transfer the selected connected face set, not a coaxial carrier
        // that might also contain disconnected fragments of equal axial span.
        let (ids, selected_diameter, selected_internal) = if witness.is_some() {
            let (id, diameter, internal) =
                crate::step::select::size_witness(body, name, feature, role, point)?;
            (vec![id], diameter, internal)
        } else {
            let sense = if internal { "walls" } else { "sides" };
            let cylinder =
                crate::step::resolve_pmi_cylinder(body, feature, Some(sense), Some(point), "")?;
            (cylinder.faces, cylinder.diameter, cylinder.internal)
        };
        if (selected_diameter - diameter).abs() > 1e-6 || selected_internal != internal {
            return Err(crate::Error::model(format!(
                "{name}: size witness geometry changed"
            )));
        }
        let copy = tagged.get_or_insert_with(|| body.clone());
        for id in ids {
            let mut names = copy.face(id).names.clone();
            names.insert(springrep::topo::FaceName::new(
                format!("partup:size:{name}"),
                "face",
            ));
            copy.set_face_names(id, names);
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

fn attach_fresh(p: &mut PartPmi, indices: &[usize]) -> FeatureId {
    let items: Vec<Anchor> = indices
        .iter()
        .map(|&i| Anchor::Face(FaceIndex(i)))
        .collect();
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
    for fit in &m.pmi.fits {
        let (fid, size_kind) = if fit.thickness {
            let start_i = named(part, doc, &format!("{}.start", fit.feature))?;
            let end_i = named(part, doc, &format!("{}.end", fit.feature))?;
            (attach_many(&mut p, &[start_i, end_i]), SizeKind::Thickness)
        } else {
            let indices = if fit.near.is_some() {
                named_faces(part, doc, &witness_tag(&fit.name))?
            } else if m.hole.as_ref().is_some_and(|h| h.name == fit.feature)
                && fit.internal
                && fit.axis.is_none()
            {
                vec![named(part, doc, &format!("{}.side", fit.feature))?]
            } else {
                named_cylinder_faces(
                    part,
                    doc,
                    &fit.feature,
                    fit.diameter,
                    fit.internal,
                    fit.axis,
                    fit.axial_span,
                )?
            };
            let fid = attach_size(m, &mut p, part, &fit.feature, &indices);
            (fid, SizeKind::Diameter)
        };
        let class = parse_iso286_class(&fit.class)?;
        let mut size = Dimension::new(
            DimensionKind::Size {
                feature: fid,
                kind: size_kind,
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
        let (fid, size_kind) = if dev.thickness {
            let start_i = named(part, doc, &format!("{}.start", dev.feature))?;
            let end_i = named(part, doc, &format!("{}.end", dev.feature))?;
            (attach_many(&mut p, &[start_i, end_i]), SizeKind::Thickness)
        } else {
            let indices = if dev.near.is_some() {
                named_faces(part, doc, &witness_tag(&dev.name))?
            } else if m.hole.as_ref().is_some_and(|h| h.name == dev.feature)
                && dev.internal
                && dev.axis.is_none()
            {
                vec![named(part, doc, &format!("{}.side", dev.feature))?]
            } else {
                named_cylinder_faces(
                    part,
                    doc,
                    &dev.feature,
                    dev.diameter,
                    dev.internal,
                    dev.axis,
                    dev.axial_span,
                )?
            };
            let fid = attach_size(m, &mut p, part, &dev.feature, &indices);
            (fid, SizeKind::Diameter)
        };
        let upper = if dev.plus == 0.0 { 0.0 } else { dev.plus };
        let lower = if dev.minus == 0.0 { 0.0 } else { -dev.minus };
        let bounds = Bounds::new(mm(upper)?, mm(lower)?)?;
        let mut size = Dimension::new(
            DimensionKind::Size {
                feature: fid,
                kind: size_kind,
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
        // Resolve independently: another size tolerance on the same owner
        // may describe the larger counterbore or a different wall fragment.
        let wall = if zone.witness.is_some() {
            attach(&mut p, named(part, doc, &witness_tag(&zone.name))?)
        } else if m.hole.as_ref().is_some_and(|h| h.name == bore_name) {
            attach(&mut p, named(part, doc, &format!("{bore_name}.side"))?)
        } else {
            let indices =
                named_cylinder_faces(part, doc, bore_name, zone.bore_diameter, true, None, None)?;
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

    // Part material (and density when declared) via CAx-IF Material Identification and Density.
    if let Some(mat) = &m.metadata.material
        && !mat.name.trim().is_empty()
    {
        let mut pmi_mat = Material::new(mat.name.clone());
        if let Some(d_g_mm3) = mat.density_g_mm3 {
            let raw_g_cm3 = d_g_mm3 * 1000.0;
            if raw_g_cm3.is_finite()
                && raw_g_cm3 > 0.0
                && let Ok(d_g_cm3) = format!("{raw_g_cm3:.12e}").parse::<f64>()
                && d_g_cm3.is_finite()
                && d_g_cm3 > 0.0
            {
                pmi_mat.density = Some(Density::new(
                    Decimal::parse(&haecceity::p21::encode_real(d_g_cm3)?)?,
                    vec![
                        ("gram".to_owned(), Decimal::parse("1.")?),
                        ("centimetre".to_owned(), Decimal::parse("-3.")?),
                    ],
                ));
            }
        }
        p.material = Some(pmi_mat);
    }

    // Part-level attributes (`on: None`) are read back before feature-level attributes by
    // `haecceity::pmi::read`, so emit designation and mass before feature attributes.
    if let Some(desig) = &m.metadata.designation
        && !desig.trim().is_empty()
    {
        p.attributes.push(uda_set(
            "designation",
            None,
            vec![(
                "designation".to_owned(),
                AttributeValue::Text(desig.clone()),
            )],
        ));
    }

    if let Some(mass_g) = m.metadata.mass_g
        && mass_g.is_finite()
        && mass_g > 0.0
    {
        p.attributes.push(uda_set(
            "mass",
            None,
            vec![(
                "mass".to_owned(),
                AttributeValue::OtherMeasure {
                    measure: "mass_measure".to_owned(),
                    value: Decimal::parse(&haecceity::p21::encode_real(mass_g)?)?,
                    unit: "gram".to_owned(),
                },
            )],
        ));
    }

    // Explicit semantic thread callouts (experimental).
    let mut covered_thread_faces: BTreeSet<usize> = BTreeSet::new();
    for tr in &m.pmi.threads {
        let spec = crate::threads::parse_thread_spec(&tr.spec)?;
        let indices = named_cylinder_faces(
            part,
            doc,
            &tr.feature,
            tr.diameter,
            tr.internal,
            tr.axis,
            tr.axial_span,
        )?;
        covered_thread_faces.extend(indices.iter().copied());
        let fid = attach_many(&mut p, &indices);
        // `pmi::write` emits a distinct `Role::AppliedArea` shape_aspect for `partial_area`.
        let partial_fid = attach_fresh(&mut p, &indices);
        let side = if tr.internal {
            ThreadSide::Internal
        } else {
            ThreadSide::External
        };
        let fit_class = tr
            .class
            .clone()
            .unwrap_or_else(|| spec.default_fit_class(tr.internal));
        let hand = if tr.left.unwrap_or(spec.left) {
            Hand::Left
        } else {
            Hand::Right
        };
        let mut thr = Thread::new(
            fid,
            side,
            length_mm(spec.major_mm)?,
            Ratio(Decimal::parse("1.")?),
            spec.form.clone(),
            fit_class,
            hand,
        );
        thr.partial_area = Some(partial_fid);
        thr.minor_diameter = Some(length_mm(spec.minor_diameter_mm)?);
        thr.pitch_diameter = Some(length_mm(spec.pitch_diameter_mm)?);
        thr.qualifier = Some(spec.qualifier.clone());
        p.threads.push(thr);

        let mut items = vec![(
            "pitch".to_owned(),
            AttributeValue::Measure(mm(spec.pitch_mm)?),
        )];
        if let Some(len_mm) = tr.length {
            items.push((
                "thread length".to_owned(),
                AttributeValue::Measure(mm(len_mm)?),
            ));
        }
        p.attributes.push(uda_set(
            "thread manufacturing",
            Some(NoteOwner::Feature(fid)),
            items,
        ));
    }

    // Tapped holes (`hole(..., thread: "...")`): emit AP242 internal Thread + manufacturing attributes.
    for (feat_name, designation) in &m.metadata.threads {
        let spec = crate::threads::parse_thread_spec(designation)?;
        let Ok(mut indices) =
            named_cylinder_faces(part, doc, feat_name, spec.pilot_mm, true, None, None)
        else {
            continue;
        };
        indices.retain(|i| !covered_thread_faces.contains(i));
        if indices.is_empty() {
            continue;
        }
        let fid = attach_many(&mut p, &indices);
        let partial_fid = attach_fresh(&mut p, &indices);
        let hand = if spec.left { Hand::Left } else { Hand::Right };
        let mut thr = Thread::new(
            fid,
            ThreadSide::Internal,
            length_mm(spec.major_mm)?,
            Ratio(Decimal::parse("1.")?),
            spec.form.clone(),
            spec.default_fit_class(true),
            hand,
        );
        thr.partial_area = Some(partial_fid);
        thr.minor_diameter = Some(length_mm(spec.minor_diameter_mm)?);
        thr.pitch_diameter = Some(length_mm(spec.pitch_diameter_mm)?);
        thr.qualifier = Some(spec.qualifier.clone());
        p.threads.push(thr);

        let mut items = vec![(
            "pitch".to_owned(),
            AttributeValue::Measure(mm(spec.pitch_mm)?),
        )];
        let (is_through, blind_depth) = tapped_hole_depth(m, part, doc, feat_name, &indices);
        if is_through {
            items.push((
                "through".to_owned(),
                AttributeValue::Text("true".to_owned()),
            ));
        } else if let Some(depth_mm) = blind_depth {
            items.push((
                "thread length".to_owned(),
                AttributeValue::Measure(mm(depth_mm)?),
            ));
        }
        p.attributes.push(uda_set(
            "thread manufacturing",
            Some(NoteOwner::Feature(fid)),
            items,
        ));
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
    let cap_is_referenced = |feature: &str, suffix: &str| -> bool {
        let is_end = suffix == "end";
        m.pmi.datums.iter().any(|d| {
            d.feature == feature
                && matches!(d.cap, crate::ir::Cap::Top | crate::ir::Cap::End) == is_end
        }) || m.pmi.flatness.iter().any(|f| {
            f.feature == feature
                && matches!(f.cap, crate::ir::Cap::Top | crate::ir::Cap::End) == is_end
        }) || m
            .pmi
            .fits
            .iter()
            .any(|f| f.thickness && f.feature == feature)
            || m.pmi
                .size_deviations
                .iter()
                .any(|d| d.thickness && d.feature == feature)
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
            let referenced = cap_is_referenced(&sweep.feature, suffix);
            let i = match named(original, source, &format!("{}.{suffix}", sweep.feature)) {
                Ok(i) => i,
                Err(e) if referenced => return Err(e),
                Err(_) => continue,
            };
            let Surface::Plane { frame } = &part.faces[i].surface else {
                if referenced {
                    return Err("expected planar cap".into());
                }
                continue;
            };
            if (sweep.plane.local(frame.origin)[2] - (z + sweep.base)).abs() > 1e-7
                || sweep.plane.local(frame.z)[2].abs() < 1. - 1e-9
            {
                if referenced {
                    return Err("cap geometry mismatch".into());
                }
                continue;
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
        if fit.thickness {
            continue;
        }
        if m.hole.as_ref().is_some_and(|h| h.name == fit.feature)
            && fit.internal
            && fit.axis.is_none()
        {
            continue;
        }
        let (indices, key) = if fit.near.is_some() {
            (
                named_faces(original, source, &witness_tag(&fit.name))?,
                format!(
                    "{}.{}",
                    fit.feature,
                    if fit.internal { "wall" } else { "sides" }
                ),
            )
        } else {
            let role_label = if fit.internal { "wall" } else { "sides" };
            (
                named_cylinder_faces(
                    original,
                    source,
                    &fit.feature,
                    fit.diameter,
                    fit.internal,
                    fit.axis,
                    fit.axial_span,
                )?,
                format!("{}.{role_label}", fit.feature),
            )
        };
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical fit face".into());
            };
            if face.reversed != fit.internal || (2. * radius - fit.diameter).abs() > 1e-4 {
                return Err("fit face geometry mismatch".into());
            }
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    for dev in &m.pmi.size_deviations {
        if dev.thickness {
            continue;
        }
        if m.hole.as_ref().is_some_and(|h| h.name == dev.feature)
            && dev.internal
            && dev.axis.is_none()
        {
            continue;
        }
        let (indices, key) = if dev.near.is_some() {
            (
                named_faces(original, source, &witness_tag(&dev.name))?,
                format!(
                    "{}.{}",
                    dev.feature,
                    if dev.internal { "wall" } else { "sides" }
                ),
            )
        } else {
            let role_label = if dev.internal { "wall" } else { "sides" };
            (
                named_cylinder_faces(
                    original,
                    source,
                    &dev.feature,
                    dev.diameter,
                    dev.internal,
                    dev.axis,
                    dev.axial_span,
                )?,
                format!("{}.{role_label}", dev.feature),
            )
        };
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical size tolerance face".into());
            };
            if face.reversed != dev.internal || (2. * radius - dev.diameter).abs() > 1e-4 {
                return Err("size tolerance face geometry mismatch".into());
            }
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    for tr in &m.pmi.threads {
        if m.hole.as_ref().is_some_and(|h| h.name == tr.feature) && tr.internal {
            continue;
        }
        let indices = named_cylinder_faces(
            original,
            source,
            &tr.feature,
            tr.diameter,
            tr.internal,
            tr.axis,
            tr.axial_span,
        )?;
        let role_label = if tr.internal { "wall" } else { "sides" };
        let key = format!("{}.{role_label}", tr.feature);
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical thread face".into());
            };
            if face.reversed != tr.internal || (2. * radius - tr.diameter).abs() > 1e-4 {
                return Err("thread face geometry mismatch".into());
            }
            let entry = labels.entry(i).or_default();
            if !entry.contains(&key) {
                entry.push(key.clone());
            }
        }
    }
    for (feat_name, designation) in &m.metadata.threads {
        if m.hole.as_ref().is_some_and(|h| h.name == *feat_name) {
            continue;
        }
        let spec = crate::threads::parse_thread_spec(designation)?;
        let Ok(indices) =
            named_cylinder_faces(original, source, feat_name, spec.pilot_mm, true, None, None)
        else {
            continue;
        };
        let key = format!("{feat_name}.wall");
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical tapped-hole face".into());
            };
            if !face.reversed || (2. * radius - spec.pilot_mm).abs() > 1e-4 {
                return Err("tapped-hole face geometry mismatch".into());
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
    {
        let indices = named_cylinder_faces(
            original,
            source,
            &zone.feature,
            zone.bore_diameter,
            true,
            None,
            None,
        )?;
        let key = format!("{}.wall", zone.feature);
        for i in indices {
            let face = &part.faces[i];
            let Surface::Cylinder { radius, .. } = &face.surface else {
                return Err("expected cylindrical bore face".into());
            };
            if !face.reversed || (2. * radius - zone.bore_diameter).abs() > 1e-4 {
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
    if let Some(desig) = &m.metadata.designation
        && !desig.trim().is_empty()
    {
        let mut products = doc.iter().filter_map(|(id, record)| match record {
            RawEntity::Simple {
                name, attributes, ..
            } if name == "PRODUCT" && attributes.len() >= 3 => Some((id, record.clone())),
            _ => None,
        });
        if let Some((id, mut record)) = products.next()
            && products.next().is_none()
            && let RawEntity::Simple { attributes, .. } = &mut record
        {
            attributes[2] = Attribute::String(desig.clone());
            edit.replace(id, record);
        }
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
    let has_pmi = !p.datums.is_empty()
        || !p.dimensions.is_empty()
        || !p.tolerances.is_empty()
        || !p.threads.is_empty()
        || !p.attributes.is_empty()
        || p.material.is_some();
    let options = WriteOptions::new(&m.name).with_pmi(has_pmi.then_some(&p));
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
