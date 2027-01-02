//! AP242 semantic PMI extraction, plain-terms formatting, and revision diffing
//! built over `haecceity::pmi`.

use super::{
    PmiDiffItem, PmiDiffReport, PmiReviewItem, SurveyDatum, SurveyPmiItem, SurveyPmiSummary,
};
use haecceity::{
    p21::Document,
    pmi::{
        Anchor, Bounds, Datum, DatumSystem, DimTolerance, Dimension, DimensionKind, Feature,
        FeatureId, GeneralTolerance, GeometricTolerance, Length, LengthUnit, LocationKind,
        NoteOwner, PartPmi, Quantity, SizeKind, TargetShape, ToleranceKind, ToleranceTarget, Value,
        ZoneForm,
    },
    step::PartDefinition,
};
use std::collections::{BTreeMap, BTreeSet};

pub(super) struct ExtractedPmi {
    pub(super) summary: SurveyPmiSummary,
    /// Per-feature attached PMI items keyed by `quiddity` record id (`holes/0`, etc.).
    pub(super) by_feature: BTreeMap<String, Vec<SurveyPmiItem>>,
    /// Normalized semantic PMI entries for diffing.
    pub(super) entries: Vec<PmiEntry>,
}

#[derive(Clone, Debug)]
pub(super) struct PmiEntry {
    /// Specific PMI category including subtype (e.g. `tolerance:position`, `dimension:size`).
    pub(super) kind: String,
    pub(super) key: String,
    pub(super) summary: String,
    pub(super) faces: Vec<usize>,
    /// Faces of datums referenced by a geometric tolerance (for `needs_review`).
    pub(super) datum_faces: Vec<usize>,
    pub(super) feature_ids: Vec<String>,
}

fn fmt_unit_len(u: &LengthUnit) -> &str {
    match u {
        LengthUnit::Millimetre => "mm",
        LengthUnit::Micrometre => "µm",
        LengthUnit::Centimetre => "cm",
        LengthUnit::Metre => "m",
        LengthUnit::Inch => "in",
        LengthUnit::Foot => "ft",
        LengthUnit::Other { name, .. } => name.as_str(),
        _ => "mm",
    }
}

fn fmt_length(l: &Length) -> String {
    let unit = fmt_unit_len(&l.unit);
    if unit == "mm" {
        format!("{} mm", l.value)
    } else {
        format!("{} {unit}", l.value)
    }
}

fn fmt_value(v: &Value) -> String {
    match &v.quantity {
        Quantity::Length(l) => fmt_length(l),
        Quantity::Angle(a) => match &a.unit {
            haecceity::pmi::AngleUnit::Degree => format!("{}°", a.value),
            haecceity::pmi::AngleUnit::Radian => format!("{} rad", a.value),
            haecceity::pmi::AngleUnit::Other { name, .. } => format!("{} {name}", a.value),
            _ => format!("{}", a.value),
        },
        _ => format!("{}", v.decimal()),
    }
}

fn fmt_signed_value(v: &Value) -> String {
    let text = fmt_value(v);
    let raw = v.decimal().as_str();
    let is_zero = v.decimal().to_f64() == 0.0;
    if raw.starts_with('+') || raw.starts_with('-') || is_zero {
        text
    } else {
        format!("+{text}")
    }
}

pub(super) fn fmt_bounds(b: &Bounds, signed: bool) -> String {
    if signed {
        format!(
            "{}/{}",
            fmt_signed_value(b.upper()),
            fmt_signed_value(b.lower())
        )
    } else {
        format!("{}..{}", fmt_value(b.lower()), fmt_value(b.upper()))
    }
}

fn fmt_size_prefix(kind: &SizeKind) -> &'static str {
    match kind {
        SizeKind::Diameter => "Ø",
        SizeKind::SphericalDiameter => "SØ",
        SizeKind::Radius => "R",
        SizeKind::SphericalRadius => "SR",
        SizeKind::ToroidalMinorRadius => "r",
        SizeKind::ToroidalMinorDiameter => "Øminor ",
        SizeKind::ToroidalMajorDiameter => "Ømajor ",
        SizeKind::CurveLength => "L ",
        _ => "",
    }
}

fn fmt_location_kind(kind: &LocationKind) -> &'static str {
    match kind {
        LocationKind::LinearDistance => "distance",
        LocationKind::CurvedDistance => "curved distance",
        _ => "location",
    }
}

fn fmt_tolerance_kind(kind: ToleranceKind) -> &'static str {
    match kind {
        ToleranceKind::Angularity => "angularity",
        ToleranceKind::CircularRunout => "circular runout",
        ToleranceKind::Coaxiality => "coaxiality",
        ToleranceKind::Concentricity => "concentricity",
        ToleranceKind::Cylindricity => "cylindricity",
        ToleranceKind::Flatness => "flatness",
        ToleranceKind::LineProfile => "line profile",
        ToleranceKind::Parallelism => "parallelism",
        ToleranceKind::Perpendicularity => "perpendicularity",
        ToleranceKind::Position => "position",
        ToleranceKind::Roundness => "roundness",
        ToleranceKind::Straightness => "straightness",
        ToleranceKind::SurfaceProfile => "surface profile",
        ToleranceKind::Symmetry => "symmetry",
        ToleranceKind::TotalRunout => "total runout",
        _ => "tolerance",
    }
}

fn fmt_datum_system(pmi: &PartPmi, ds: &DatumSystem) -> (Vec<String>, Vec<usize>) {
    let mut labels = Vec::new();
    let mut ref_faces = BTreeSet::new();
    for comp in ds.compartments() {
        let mut comp_str = comp
            .references
            .iter()
            .map(|r| {
                let mut label = pmi
                    .datums
                    .get(r.datum.0)
                    .map(|d| {
                        resolve_datum_faces(pmi, d, 0, &mut ref_faces);
                        d.label().to_string()
                    })
                    .unwrap_or_else(|| format!("D{}", r.datum.0));
                if !r.modifiers.is_empty() {
                    let mods = r
                        .modifiers
                        .iter()
                        .map(|m| format!("{m:?}"))
                        .collect::<Vec<_>>()
                        .join(",");
                    label.push_str(&format!("[{mods}]"));
                }
                label
            })
            .collect::<Vec<_>>()
            .join("-");
        if !comp.modifiers.is_empty() {
            let mods = comp
                .modifiers
                .iter()
                .map(|m| format!("{m:?}"))
                .collect::<Vec<_>>()
                .join(",");
            comp_str.push_str(&format!("[{mods}]"));
        }
        labels.push(comp_str);
    }
    (labels, ref_faces.into_iter().collect())
}

fn resolve_datum_faces(pmi: &PartPmi, datum: &Datum, depth: usize, out: &mut BTreeSet<usize>) {
    if depth > 16 {
        return;
    }
    if let Some(df) = datum.feature() {
        resolve_feature_faces(pmi, df, depth + 1, out);
    }
    for tid in datum.targets() {
        if let Some(target) = pmi.datum_targets.get(tid.0) {
            match target.shape() {
                TargetShape::Area(fid) | TargetShape::Curve(fid) => {
                    resolve_feature_faces(pmi, *fid, depth + 1, out);
                }
                _ => {}
            }
            if let Some(on_fid) = target.on() {
                resolve_feature_faces(pmi, on_fid, depth + 1, out);
            }
        }
    }
}

/// Resolve all STEP face indices referenced by a PMI `FeatureId`, preventing cycles.
fn resolve_feature_faces(pmi: &PartPmi, fid: FeatureId, depth: usize, out: &mut BTreeSet<usize>) {
    if depth > 16 {
        return;
    }
    let Some(feat) = pmi.features.get(fid.0) else {
        return;
    };
    match feat {
        Feature::Items(anchors) => {
            for a in anchors {
                if let Anchor::Face(idx) = a {
                    out.insert(idx.0);
                }
            }
        }
        Feature::Group { members, .. } => {
            for &m in members {
                resolve_feature_faces(pmi, m, depth + 1, out);
            }
        }
        Feature::Derived { from, geometry, .. } => {
            for &m in from {
                resolve_feature_faces(pmi, m, depth + 1, out);
            }
            if let Some(gid) = geometry
                && let Some(dg) = pmi.derived_geometry.get(gid.0)
            {
                for f in &dg.deriving_faces {
                    out.insert(f.0);
                }
            }
        }
        Feature::Datum(did) => {
            if let Some(d) = pmi.datums.get(did.0) {
                resolve_datum_faces(pmi, d, depth + 1, out);
            }
        }
        _ => {}
    }
}

fn faces_for_feature(pmi: &PartPmi, fid: FeatureId) -> Vec<usize> {
    let mut set = BTreeSet::new();
    resolve_feature_faces(pmi, fid, 0, &mut set);
    set.into_iter().collect()
}

fn faces_for_dimension(pmi: &PartPmi, dim: &Dimension) -> Vec<usize> {
    let mut set = BTreeSet::new();
    match &dim.kind {
        DimensionKind::Size { feature, .. } => resolve_feature_faces(pmi, *feature, 0, &mut set),
        DimensionKind::Location { from, to, .. } => {
            resolve_feature_faces(pmi, *from, 0, &mut set);
            resolve_feature_faces(pmi, *to, 0, &mut set);
        }
        _ => {}
    }
    set.into_iter().collect()
}

fn faces_for_tolerance(pmi: &PartPmi, tol: &GeometricTolerance) -> Vec<usize> {
    let mut set = BTreeSet::new();
    match &tol.target {
        ToleranceTarget::Feature(fid) => resolve_feature_faces(pmi, *fid, 0, &mut set),
        ToleranceTarget::Dimension(did) => {
            if let Some(dim) = pmi.dimensions.get(did.0) {
                for f in faces_for_dimension(pmi, dim) {
                    set.insert(f);
                }
            }
        }
        ToleranceTarget::Relation {
            relating, related, ..
        } => {
            resolve_feature_faces(pmi, *relating, 0, &mut set);
            resolve_feature_faces(pmi, *related, 0, &mut set);
        }
        ToleranceTarget::WholePart | _ => {}
    }
    set.into_iter().collect()
}

fn format_dimension(dim: &Dimension) -> (String, String) {
    let (kind_tag, prefix) = match &dim.kind {
        DimensionKind::Size { kind, .. } => ("size", fmt_size_prefix(kind)),
        DimensionKind::Location { kind, .. } => (fmt_location_kind(kind), ""),
        _ => ("dimension", ""),
    };
    let mut text = String::new();
    if let Some(nom) = &dim.nominal {
        text.push_str(prefix);
        text.push_str(&fmt_value(nom));
    } else {
        text.push_str(kind_tag);
    }
    match &dim.tolerance {
        DimTolerance::None => {}
        DimTolerance::Basic => text.push_str(" (basic)"),
        DimTolerance::Deviations(b) => {
            text.push(' ');
            text.push_str(&fmt_bounds(b, true));
        }
        DimTolerance::Limits(b) => {
            text.push_str(" (");
            text.push_str(&fmt_bounds(b, false));
            text.push(')');
        }
        DimTolerance::Fit { class, limits } => {
            text.push(' ');
            text.push_str(&class.to_string());
            if let Some(b) = limits {
                text.push_str(" (");
                text.push_str(&fmt_bounds(b, false));
                text.push(')');
            }
        }
        _ => {}
    }
    if let Some(q) = &dim.qualifier {
        text.push_str(&format!(" {q:?}"));
    }
    if !dim.modifiers.is_empty() {
        let mods = dim
            .modifiers
            .iter()
            .map(|m| format!("{m:?}"))
            .collect::<Vec<_>>()
            .join(",");
        text.push_str(&format!(" [{mods}]"));
    }
    if let Some(p) = &dim.principle {
        text.push_str(&format!(" ({p:?})"));
    }
    (kind_tag.to_string(), text)
}

fn format_tolerance(
    pmi: &PartPmi,
    tol: &GeometricTolerance,
) -> (String, String, Vec<String>, Vec<usize>) {
    let kind = fmt_tolerance_kind(tol.kind);
    let mut parts = vec![kind.to_string()];
    if let Some(mag) = &tol.magnitude {
        let zone_prefix = tol
            .zone
            .as_ref()
            .map(|z| match z.form {
                ZoneForm::WithinACylinder
                | ZoneForm::WithinACircle
                | ZoneForm::CylindricalOrCircular => "Ø",
                ZoneForm::Spherical | ZoneForm::WithinASphere => "SØ",
                _ => "",
            })
            .unwrap_or("");
        parts.push(format!("{zone_prefix}{}", fmt_value(mag)));
    }
    if let Some(max) = &tol.maximum {
        parts.push(format!("max {}", fmt_value(max)));
    }
    if let Some(uz) = &tol.unequal {
        parts.push(format!("UZ {}", fmt_value(uz)));
    }
    if let Some(ub) = &tol.unit_basis {
        parts.push(format!("/ {ub:?}"));
    }
    if let Some(z) = &tol.zone
        && let Some(proj) = &z.projected
    {
        parts.push(format!("P({proj:?})"));
    }
    if !tol.modifiers.is_empty() {
        let mods = tol
            .modifiers
            .iter()
            .map(|m| format!("{m:?}"))
            .collect::<Vec<_>>()
            .join(",");
        parts.push(format!("[{mods}]"));
    }
    let (datums, datum_faces) = tol
        .datums
        .as_ref()
        .map(|ds| fmt_datum_system(pmi, ds))
        .unwrap_or_default();
    if !datums.is_empty() {
        parts.push(format!("| {}", datums.join(" | ")));
    }
    (kind.to_string(), parts.join(" "), datums, datum_faces)
}

fn format_datum(pmi: &PartPmi, datum: &Datum) -> String {
    let label = datum.label();
    if datum.targets().is_empty() {
        return format!("Datum {label}");
    }
    let targets = datum
        .targets()
        .iter()
        .filter_map(|tid| pmi.datum_targets.get(tid.0))
        .map(|t| format!("{label}{} ({:?})", t.number(), t.shape()))
        .collect::<Vec<_>>()
        .join(", ");
    format!("Datum {label} [targets: {targets}]")
}

fn feature_ids_for_faces(
    faces: &[usize],
    face_to_features: &BTreeMap<usize, Vec<String>>,
) -> Vec<String> {
    let mut ids = BTreeSet::new();
    for f in faces {
        if let Some(list) = face_to_features.get(f) {
            for id in list {
                ids.insert(id.clone());
            }
        }
    }
    ids.into_iter().collect()
}

pub(super) fn extract_pmi_with_defs(
    bytes: &[u8],
    defs: Option<&[PartDefinition]>,
    part_index: Option<usize>,
    face_to_features: &BTreeMap<usize, Vec<String>>,
) -> ExtractedPmi {
    let empty = || ExtractedPmi {
        summary: SurveyPmiSummary::default(),
        by_feature: BTreeMap::new(),
        entries: Vec::new(),
    };
    let (Some(defs), Some(part_index)) = (defs, part_index) else {
        return empty();
    };
    let Ok(doc) = Document::parse(bytes.to_vec()) else {
        return empty();
    };
    extract_pmi_from_doc(&doc, defs, part_index, face_to_features)
}

pub(super) fn extract_pmi_from_doc(
    doc: &Document,
    defs: &[PartDefinition],
    part_index: usize,
    face_to_features: &BTreeMap<usize, Vec<String>>,
) -> ExtractedPmi {
    let mut summary = SurveyPmiSummary::default();
    let mut by_feature: BTreeMap<String, Vec<SurveyPmiItem>> = BTreeMap::new();
    let mut entries = Vec::new();

    let Ok(read) = haecceity::pmi::read(doc, defs) else {
        return ExtractedPmi {
            summary,
            by_feature,
            entries,
        };
    };

    for finding in &read.findings {
        if finding.part.is_none_or(|p| p.0 == part_index) {
            let ids = finding
                .ids
                .iter()
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(", ");
            summary.findings.push(if ids.is_empty() {
                format!("{}: {}", finding.entity, finding.detail)
            } else {
                format!("{} ({ids}): {}", finding.entity, finding.detail)
            });
        }
    }

    let Some(pmi) = read.parts.get(part_index) else {
        return ExtractedPmi {
            summary,
            by_feature,
            entries,
        };
    };

    for std_item in &pmi.standards {
        summary.standards.push(format!("{std_item:?}"));
    }
    if let Some(mat) = &pmi.material {
        let mut text = match &mat.name {
            Some(name) if !name.is_empty() && name != &mat.id => {
                format!("{} ({})", mat.id, name)
            }
            _ => mat.id.clone(),
        };
        if let Some(d) = &mat.density {
            let unit_text = d
                .unit
                .iter()
                .map(|(u, exp)| {
                    if exp.to_f64() == 1.0 {
                        u.clone()
                    } else {
                        format!("{u}^{exp}")
                    }
                })
                .collect::<Vec<_>>()
                .join(" ");
            text.push_str(&format!(" ({} {unit_text})", d.value));
        }
        entries.push(PmiEntry {
            kind: "material".into(),
            key: "material".into(),
            summary: format!("material {text}"),
            faces: Vec::new(),
            datum_faces: Vec::new(),
            feature_ids: Vec::new(),
        });
        summary.material = Some(text);
    }
    for gt in &pmi.general {
        let text = match gt {
            GeneralTolerance::Class { text, .. } => text.clone(),
            GeneralTolerance::Table { name, .. } => format!("table {name}"),
            _ => "general tolerance".into(),
        };
        entries.push(PmiEntry {
            kind: "general_tolerance".into(),
            key: format!("general_tolerance:{text}"),
            summary: format!("general tolerance {text}"),
            faces: Vec::new(),
            datum_faces: Vec::new(),
            feature_ids: Vec::new(),
        });
        summary.general_tolerances.push(text);
    }

    let mut attach = |item: &SurveyPmiItem| {
        for fid in &item.feature_ids {
            by_feature
                .entry(fid.clone())
                .or_default()
                .push(item.clone());
        }
    };

    for datum in &pmi.datums {
        let label = datum.label().to_string();
        let mut face_set = BTreeSet::new();
        resolve_datum_faces(pmi, datum, 0, &mut face_set);
        let faces: Vec<usize> = face_set.into_iter().collect();
        let feature_ids = feature_ids_for_faces(&faces, face_to_features);
        let text = format_datum(pmi, datum);
        let datum_item = SurveyPmiItem {
            kind: "datum".into(),
            summary: text.clone(),
            faces: faces.clone(),
            feature_ids: feature_ids.clone(),
            datums: vec![label.clone()],
        };
        attach(&datum_item);
        entries.push(PmiEntry {
            kind: "datum".into(),
            key: format!("datum:{label}"),
            summary: text.clone(),
            faces: faces.clone(),
            datum_faces: Vec::new(),
            feature_ids: feature_ids.clone(),
        });
        summary.datums.push(SurveyDatum {
            label,
            faces,
            feature_ids,
            summary: text,
        });
    }

    for (idx, dim) in pmi.dimensions.iter().enumerate() {
        let faces = faces_for_dimension(pmi, dim);
        let feature_ids = feature_ids_for_faces(&faces, face_to_features);
        let (subkind, text) = format_dimension(dim);
        let full_kind = format!("dimension:{subkind}");
        let item = SurveyPmiItem {
            kind: full_kind.clone(),
            summary: text.clone(),
            faces: faces.clone(),
            feature_ids: feature_ids.clone(),
            datums: Vec::new(),
        };
        attach(&item);
        entries.push(PmiEntry {
            kind: full_kind,
            key: format!("dimension:{subkind}:{idx}"),
            summary: text,
            faces,
            datum_faces: Vec::new(),
            feature_ids,
        });
        summary.dimensions.push(item);
    }

    for (idx, tol) in pmi.tolerances.iter().enumerate() {
        let faces = faces_for_tolerance(pmi, tol);
        let feature_ids = feature_ids_for_faces(&faces, face_to_features);
        let (subkind, text, datums, datum_faces) = format_tolerance(pmi, tol);
        let full_kind = format!("tolerance:{subkind}");
        let item = SurveyPmiItem {
            kind: full_kind.clone(),
            summary: text.clone(),
            faces: faces.clone(),
            feature_ids: feature_ids.clone(),
            datums,
        };
        attach(&item);
        entries.push(PmiEntry {
            kind: full_kind,
            key: format!("tolerance:{subkind}:{idx}"),
            summary: text,
            faces,
            datum_faces,
            feature_ids,
        });
        summary.tolerances.push(item);
    }

    for (idx, thr) in pmi.threads.iter().enumerate() {
        let faces = faces_for_feature(pmi, thr.feature);
        let feature_ids = feature_ids_for_faces(&faces, face_to_features);
        let side = match thr.side {
            haecceity::pmi::ThreadSide::Internal => "internal",
            haecceity::pmi::ThreadSide::External => "external",
            _ => "thread",
        };
        let hand_suffix = if thr.hand == haecceity::pmi::Hand::Left {
            " LH"
        } else {
            ""
        };
        let text = if let Some(q) = &thr.qualifier {
            format!(
                "{side} {q}-{}{hand_suffix} thread Ø{}",
                thr.fit_class,
                fmt_length(&thr.major_diameter)
            )
        } else {
            format!(
                "{side} {} thread Ø{} ({}){hand_suffix}",
                thr.form,
                fmt_length(&thr.major_diameter),
                thr.fit_class
            )
        };
        let item = SurveyPmiItem {
            kind: "thread".into(),
            summary: text.clone(),
            faces: faces.clone(),
            feature_ids: feature_ids.clone(),
            datums: Vec::new(),
        };
        attach(&item);
        entries.push(PmiEntry {
            kind: "thread".into(),
            key: format!("thread:{idx}"),
            summary: text,
            faces,
            datum_faces: Vec::new(),
            feature_ids,
        });
        summary.threads.push(item);
    }

    for (idx, tex) in pmi.surface_textures.iter().enumerate() {
        let faces = tex
            .on
            .map(|fid| faces_for_feature(pmi, fid))
            .unwrap_or_default();
        let feature_ids = feature_ids_for_faces(&faces, face_to_features);
        let params = tex
            .parameters
            .iter()
            .map(|p| format!("{} {}", p.characteristic, fmt_length(&p.value)))
            .collect::<Vec<_>>()
            .join(", ");
        let text = format!(
            "surface texture {} ({})",
            params,
            tex.material_removal.term()
        );
        let item = SurveyPmiItem {
            kind: "surface_texture".into(),
            summary: text.clone(),
            faces: faces.clone(),
            feature_ids: feature_ids.clone(),
            datums: Vec::new(),
        };
        attach(&item);
        entries.push(PmiEntry {
            kind: "surface_texture".into(),
            key: format!("surface_texture:{idx}"),
            summary: text,
            faces,
            datum_faces: Vec::new(),
            feature_ids,
        });
        summary.surface_textures.push(item);
    }

    for note in &pmi.notes {
        let faces = match note.on {
            Some(NoteOwner::Feature(fid)) => faces_for_feature(pmi, fid),
            Some(NoteOwner::Dimension(did)) => pmi
                .dimensions
                .get(did.0)
                .map(|d| faces_for_dimension(pmi, d))
                .unwrap_or_default(),
            Some(NoteOwner::Tolerance(tid)) => pmi
                .tolerances
                .get(tid.0)
                .map(|t| faces_for_tolerance(pmi, t))
                .unwrap_or_default(),
            _ => Vec::new(),
        };
        let feature_ids = feature_ids_for_faces(&faces, face_to_features);
        let text = if note.kind.is_empty() {
            note.text.clone()
        } else {
            format!("{}: {}", note.kind, note.text)
        };
        let item = SurveyPmiItem {
            kind: "note".into(),
            summary: text.clone(),
            faces: faces.clone(),
            feature_ids: feature_ids.clone(),
            datums: Vec::new(),
        };
        attach(&item);
        entries.push(PmiEntry {
            kind: "note".into(),
            key: format!("note:{}", note.kind),
            summary: text,
            faces,
            datum_faces: Vec::new(),
            feature_ids,
        });
        summary.notes.push(item);
    }

    for attr in &pmi.attributes {
        if attr.on.is_some() {
            continue;
        }
        for (key, value) in &attr.items {
            let formatted = match value {
                haecceity::pmi::AttributeValue::Text(s) => s.clone(),
                haecceity::pmi::AttributeValue::Integer(i) => i.to_string(),
                haecceity::pmi::AttributeValue::Real(d) => d.to_string(),
                haecceity::pmi::AttributeValue::Measure(v) => fmt_value(v),
                haecceity::pmi::AttributeValue::OtherMeasure { value, unit, .. } => {
                    if unit.is_empty() {
                        value.to_string()
                    } else {
                        format!("{value} {unit}")
                    }
                }
                _ => continue,
            };
            let text = if key.is_empty() {
                formatted
            } else {
                format!("{key}: {formatted}")
            };
            let item = SurveyPmiItem {
                kind: "attribute".into(),
                summary: text.clone(),
                faces: Vec::new(),
                feature_ids: Vec::new(),
                datums: Vec::new(),
            };
            entries.push(PmiEntry {
                kind: "attribute".into(),
                key: format!("attribute:{}:{key}", attr.name),
                summary: text,
                faces: Vec::new(),
                datum_faces: Vec::new(),
                feature_ids: Vec::new(),
            });
            summary.notes.push(item);
        }
    }

    summary.has_pmi = !summary.datums.is_empty()
        || !summary.dimensions.is_empty()
        || !summary.tolerances.is_empty()
        || !summary.threads.is_empty()
        || !summary.surface_textures.is_empty()
        || !summary.notes.is_empty()
        || summary.material.is_some()
        || !summary.general_tolerances.is_empty();

    ExtractedPmi {
        summary,
        by_feature,
        entries,
    }
}

/// Compare semantic PMI across two revisions using `quiddity`'s face map and
/// identify requirements whose host feature/face (or referenced datum face) changed.
pub(super) fn diff_pmi(
    old: &ExtractedPmi,
    new: &ExtractedPmi,
    face_map: &[Option<usize>],
    changed_new_features: &BTreeMap<String, String>,
    changed_new_faces: &BTreeMap<usize, String>,
) -> PmiDiffReport {
    let mut added = Vec::new();
    let mut removed = Vec::new();
    let mut changed = Vec::new();
    let mut needs_review = Vec::new();

    let mut matched_old = vec![false; old.entries.len()];
    let mut matched_new = vec![false; new.entries.len()];

    let mapped_old_faces: Vec<BTreeSet<usize>> = old
        .entries
        .iter()
        .map(|oe| {
            oe.faces
                .iter()
                .filter_map(|&f| face_map.get(f).copied().flatten())
                .collect()
        })
        .collect();

    // Pass 1: claim all exact matches (same subtype, identical summary, compatible anchor)
    // before pairing any adapted items so an adapted entry cannot steal an exact match.
    for (i, oe) in old.entries.iter().enumerate() {
        if let Some(j) = new.entries.iter().enumerate().position(|(j, ne)| {
            !matched_new[j]
                && ne.kind == oe.kind
                && ne.summary == oe.summary
                && shares_anchor(oe, &mapped_old_faces[i], ne)
        }) {
            matched_old[i] = true;
            matched_new[j] = true;
        }
    }

    // Pass 2: pair remaining unmatched entries of the exact same subtype sharing an anchor.
    for (i, oe) in old.entries.iter().enumerate() {
        if matched_old[i] {
            continue;
        }
        let adapted_pos = new.entries.iter().enumerate().position(|(j, ne)| {
            !matched_new[j]
                && ne.kind == oe.kind
                && shares_adapted_anchor(oe, &mapped_old_faces[i], ne)
        });
        if let Some(j) = adapted_pos {
            matched_old[i] = true;
            matched_new[j] = true;
            let ne = &new.entries[j];
            changed.push(PmiDiffItem {
                kind: oe.kind.clone(),
                summary: format!("{} -> {}", oe.summary, ne.summary),
                old_summary: Some(oe.summary.clone()),
                new_summary: Some(ne.summary.clone()),
                feature_ids: ne.feature_ids.clone(),
            });
        } else {
            removed.push(PmiDiffItem {
                kind: oe.kind.clone(),
                summary: oe.summary.clone(),
                old_summary: Some(oe.summary.clone()),
                new_summary: None,
                feature_ids: oe.feature_ids.clone(),
            });
        }
    }

    for (j, ne) in new.entries.iter().enumerate() {
        if !matched_new[j] {
            added.push(PmiDiffItem {
                kind: ne.kind.clone(),
                summary: ne.summary.clone(),
                old_summary: None,
                new_summary: Some(ne.summary.clone()),
                feature_ids: ne.feature_ids.clone(),
            });
        }
        // Flag requirements in the new revision anchored to any changed/moved feature,
        // changed face, or changed referenced datum face.
        let mut reason: Option<String> = None;
        for fid in &ne.feature_ids {
            if let Some(r) = changed_new_features.get(fid) {
                reason = Some(r.clone());
                break;
            }
        }
        if reason.is_none() {
            for f in &ne.faces {
                if let Some(r) = changed_new_faces.get(f) {
                    reason = Some(r.clone());
                    break;
                }
            }
        }
        if reason.is_none() {
            for df in &ne.datum_faces {
                if let Some(r) = changed_new_faces.get(df) {
                    reason = Some(format!("referenced datum face changed: {r}"));
                    break;
                }
            }
        }
        if let Some(r) = reason {
            needs_review.push(PmiReviewItem {
                kind: ne.kind.clone(),
                summary: ne.summary.clone(),
                feature_ids: ne.feature_ids.clone(),
                reason: r,
            });
        }
    }

    let has_pmi_changes =
        !added.is_empty() || !removed.is_empty() || !changed.is_empty() || !needs_review.is_empty();

    PmiDiffReport {
        has_pmi_changes,
        added,
        removed,
        changed,
        needs_review,
    }
}

fn shares_anchor(oe: &PmiEntry, mapped_old_faces: &BTreeSet<usize>, ne: &PmiEntry) -> bool {
    if oe.faces.is_empty() && ne.faces.is_empty() {
        return oe.kind == ne.kind
            && (oe.kind == "material" || oe.summary == ne.summary || oe.key == ne.key);
    }
    if oe.faces.is_empty() || ne.faces.is_empty() {
        return false;
    }
    if oe.kind == "datum" && oe.key == ne.key {
        return true;
    }
    ne.faces.iter().any(|f| mapped_old_faces.contains(f))
}

fn shares_adapted_anchor(oe: &PmiEntry, mapped_old_faces: &BTreeSet<usize>, ne: &PmiEntry) -> bool {
    if oe.faces.is_empty() && ne.faces.is_empty() {
        // For part-level items without face anchors, only pair singleton/keyed items
        // like material or general_tolerance — never pair arbitrary part-level notes.
        return matches!(oe.kind.as_str(), "material" | "general_tolerance") && oe.kind == ne.kind;
    }
    shares_anchor(oe, mapped_old_faces, ne)
}
