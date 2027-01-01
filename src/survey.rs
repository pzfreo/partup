//! Feature recognition, plain-terms STEP/part survey, and ranked feature/PMI diffing
//! built on `quiddity` and `haecceity`.

mod diff;
mod pmi;

pub use diff::diff_step_bytes_ranked;

use crate::{Error, Result};
use haecceity::{
    brep::Part,
    step::{self, PartDefinition, StepFile},
};
use quiddity::{
    correspondence,
    recognition::{self, EvidenceStatus, FaceAccounting, RecognitionDocument, Record},
};
use serde_json::Value;
use std::collections::BTreeMap;

/// Plain-terms face accounting breakdown from `quiddity` recognition.
#[derive(Debug, Clone, Default)]
pub struct SurveyFaceAccounting {
    pub feature_faces: usize,
    pub body_faces: usize,
    pub supporting_faces: usize,
    pub refused_faces: usize,
    pub unexplained_faces: usize,
}

/// One semantic AP242 PMI item attached to a feature or part.
#[derive(Debug, Clone)]
pub struct SurveyPmiItem {
    pub kind: String,
    pub summary: String,
    pub faces: Vec<usize>,
    pub feature_ids: Vec<String>,
    pub datums: Vec<String>,
}

/// One AP242 datum declaration.
#[derive(Debug, Clone)]
pub struct SurveyDatum {
    pub label: String,
    pub faces: Vec<usize>,
    pub feature_ids: Vec<String>,
    pub summary: String,
}

/// Structured summary of AP242 semantic PMI present in a STEP file.
#[derive(Debug, Clone, Default)]
pub struct SurveyPmiSummary {
    pub has_pmi: bool,
    pub standards: Vec<String>,
    pub material: Option<String>,
    pub general_tolerances: Vec<String>,
    pub datums: Vec<SurveyDatum>,
    pub dimensions: Vec<SurveyPmiItem>,
    pub tolerances: Vec<SurveyPmiItem>,
    pub threads: Vec<SurveyPmiItem>,
    pub surface_textures: Vec<SurveyPmiItem>,
    pub notes: Vec<SurveyPmiItem>,
    pub findings: Vec<String>,
}

/// One recognized manufacturing feature described in plain engineering terms.
#[derive(Debug, Clone)]
pub struct SurveyFeature {
    pub id: String,
    pub category: String,
    pub family: String,
    pub summary: String,
    pub evidence_status: String,
    pub faces: Vec<usize>,
    pub parameters: Value,
    pub pmi: Vec<SurveyPmiItem>,
}

/// One recognized repeated feature group (pattern or equal-hole set).
#[derive(Debug, Clone)]
pub struct SurveyPattern {
    pub id: String,
    pub kind: String,
    pub count: usize,
    pub summary: String,
    pub members: Vec<String>,
    pub faces: Vec<usize>,
}

/// One grouped summary of recognized holes or slots sharing kind, through/blind status,
/// diameter/width, and axis direction.
#[derive(Debug, Clone, PartialEq)]
pub struct SurveyHoleGroup {
    pub kind: String,
    pub through: Option<bool>,
    pub diameter_mm: Option<f64>,
    pub axis: Option<[f64; 3]>,
    pub count: usize,
    pub feature_ids: Vec<String>,
}

/// Top-level through vs blind hole/slot summary for `partup survey`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SurveyHoleSummary {
    pub through_count: usize,
    pub blind_count: usize,
    pub unknown_count: usize,
    pub groups: Vec<SurveyHoleGroup>,
}

/// Complete plain-terms feature and AP242 PMI survey of a STEP or Partdown solid.
#[derive(Debug, Clone)]
pub struct SurveyReport {
    pub schema_version: String,
    pub name: String,
    pub solids: usize,
    pub faces: usize,
    pub face_accounting: SurveyFaceAccounting,
    pub hole_summary: SurveyHoleSummary,
    pub coaxial_stacks: Vec<crate::CoaxialStack>,
    pub blend_chains: Vec<crate::BlendChain>,
    pub cavity_pairings: Vec<crate::CavityPairing>,
    pub features: Vec<SurveyFeature>,
    pub repeated_features: Vec<SurveyPattern>,
    pub pmi: SurveyPmiSummary,
    pub warnings: Vec<String>,
}

/// One PMI item added, removed, or changed between two STEP revisions.
#[derive(Debug, Clone)]
pub struct PmiDiffItem {
    pub kind: String,
    pub summary: String,
    pub old_summary: Option<String>,
    pub new_summary: Option<String>,
    pub feature_ids: Vec<String>,
}

/// One PMI requirement in the new revision whose host feature or face changed.
#[derive(Debug, Clone)]
pub struct PmiReviewItem {
    pub kind: String,
    pub summary: String,
    pub feature_ids: Vec<String>,
    pub reason: String,
}

/// Semantic AP242 PMI comparison across two revisions.
#[derive(Debug, Clone, Default)]
pub struct PmiDiffReport {
    pub has_pmi_changes: bool,
    pub added: Vec<PmiDiffItem>,
    pub removed: Vec<PmiDiffItem>,
    pub changed: Vec<PmiDiffItem>,
    pub needs_review: Vec<PmiReviewItem>,
}

/// One geometric or feature difference between two models, ordered largest first.
#[derive(Debug, Clone)]
pub struct RankedDifference {
    pub rank: usize,
    pub kind: String,
    pub category: String,
    pub summary: String,
    pub feature_old: Option<String>,
    pub feature_new: Option<String>,
    pub max_deviation_mm: f64,
    pub area_mm2: f64,
    pub location_mm: Option<[f64; 3]>,
    pub changes: Value,
}

/// Feature-, face-, spatial-, and PMI-level revision diff ranked largest first.
#[derive(Debug, Clone)]
pub struct RankedDiffReport {
    pub verdict: String,
    pub aligned: bool,
    pub symmetric_tie: bool,
    pub alignment_note: Option<String>,
    pub max_surface_deviation_mm: f64,
    pub max_deviation_point_mm: Option<[f64; 3]>,
    pub other_faces_context_skipped: usize,
    pub differences: Vec<RankedDifference>,
    pub pmi_diff: PmiDiffReport,
}

pub(super) struct LoadedQuiddityPart {
    pub(super) part: Part,
    /// `Some(idx)` iff `part` was loaded from `part_defs[idx]` so face indices align 1:1
    /// with `haecceity::pmi::read(&doc, defs).parts[idx]`.
    pub(super) pmi_part_index: Option<usize>,
    pub(super) part_defs: Option<Vec<PartDefinition>>,
    pub(super) part_name: Option<String>,
    pub(super) multi_part_flattened: bool,
}

fn is_single_instance(defs: &[PartDefinition]) -> bool {
    defs.len() == 1 && defs[0].placements.len() <= 1
}

pub(super) fn load_quiddity_part(
    bytes: &[u8],
    part_index: Option<usize>,
) -> Result<LoadedQuiddityPart> {
    match StepFile::read(bytes) {
        Ok(file) if !file.parts.is_empty() => {
            if let Some(idx) = part_index {
                if idx >= file.parts.len() {
                    return Err(Error::model(format!(
                        "part index {idx} out of range (file has {} part definition(s))",
                        file.parts.len()
                    )));
                }
                let part = file
                    .part(idx)
                    .map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
                let part_name = Some(file.parts[idx].name.clone());
                return Ok(LoadedQuiddityPart {
                    part,
                    pmi_part_index: Some(idx),
                    part_defs: Some(file.parts),
                    part_name,
                    multi_part_flattened: false,
                });
            }
            if is_single_instance(&file.parts) {
                let part = file
                    .part(0)
                    .map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
                let part_name = Some(file.parts[0].name.clone());
                return Ok(LoadedQuiddityPart {
                    part,
                    pmi_part_index: Some(0),
                    part_defs: Some(file.parts),
                    part_name,
                    multi_part_flattened: false,
                });
            }
            // Multi-part or multi-instance STEP with no explicit `--part N`: read the full
            // placed geometry via `read_step`, and do not guess local `parts[0]` PMI indices.
            let part = step::read_step(bytes)
                .map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
            Ok(LoadedQuiddityPart {
                part,
                pmi_part_index: None,
                part_defs: Some(file.parts),
                part_name: None,
                multi_part_flattened: true,
            })
        }
        Ok(_) | Err(_) if part_index.is_some() => Err(Error::model(
            "STEP file has no selectable part definitions for --part",
        )),
        Ok(_) | Err(_) => {
            let part = step::read_step(bytes)
                .map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
            Ok(LoadedQuiddityPart {
                part,
                pmi_part_index: None,
                part_defs: None,
                part_name: None,
                multi_part_flattened: false,
            })
        }
    }
}

/// Load a pair of STEP files consistently for diffing: if both are single-instance parts,
/// load each via `StepFile::part(0)` for exact 1:1 PMI face alignment; otherwise flatten
/// both with `step::read_step` so both sides share the same placed world frame.
pub(super) fn load_quiddity_pair(
    bytes_a: &[u8],
    bytes_b: &[u8],
) -> Result<(LoadedQuiddityPart, LoadedQuiddityPart)> {
    let file_a = StepFile::read(bytes_a).ok();
    let file_b = StepFile::read(bytes_b).ok();
    let single_a = file_a
        .as_ref()
        .is_some_and(|f| is_single_instance(&f.parts));
    let single_b = file_b
        .as_ref()
        .is_some_and(|f| is_single_instance(&f.parts));

    if single_a && single_b {
        let fa = file_a.unwrap();
        let fb = file_b.unwrap();
        let part_a = fa
            .part(0)
            .map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
        let part_b = fb
            .part(0)
            .map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
        let name_a = Some(fa.parts[0].name.clone());
        let name_b = Some(fb.parts[0].name.clone());
        return Ok((
            LoadedQuiddityPart {
                part: part_a,
                pmi_part_index: Some(0),
                part_defs: Some(fa.parts),
                part_name: name_a,
                multi_part_flattened: false,
            },
            LoadedQuiddityPart {
                part: part_b,
                pmi_part_index: Some(0),
                part_defs: Some(fb.parts),
                part_name: name_b,
                multi_part_flattened: false,
            },
        ));
    }

    let part_a =
        step::read_step(bytes_a).map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
    let part_b =
        step::read_step(bytes_b).map_err(|e| Error::io(format!("STEP read failed: {e:?}")))?;
    Ok((
        LoadedQuiddityPart {
            part: part_a,
            pmi_part_index: None,
            part_defs: file_a.map(|f| f.parts),
            part_name: None,
            multi_part_flattened: !single_a,
        },
        LoadedQuiddityPart {
            part: part_b,
            pmi_part_index: None,
            part_defs: file_b.map(|f| f.parts),
            part_name: None,
            multi_part_flattened: !single_b,
        },
    ))
}

pub(super) fn build_face_to_features(doc: &RecognitionDocument) -> BTreeMap<usize, Vec<String>> {
    let mut map: BTreeMap<usize, Vec<String>> = BTreeMap::new();
    for rec in &doc.records {
        if rec.is_refusal() {
            continue;
        }
        for &f in &rec.faces {
            map.entry(f).or_default().push(rec.id.clone());
        }
    }
    map
}

pub(super) fn family_category(family: &str) -> &'static str {
    match family {
        "holes" | "countersinks" | "double_d_bores" | "modelled_threads" => "hole",
        "hole_patterns"
        | "pocket_patterns"
        | "slot_patterns"
        | "oriented_slot_patterns"
        | "gusset_rib_patterns"
        | "section_recess_patterns"
        | "circular_face_patterns"
        | "repeating_radial_profiles" => "pattern",
        "bosses" | "polygonal_bosses" | "pads" | "gusset_ribs" => "boss",
        "pockets"
        | "prismatic_pockets"
        | "prismatic_through_cuts"
        | "edge_open_circular_pockets"
        | "edge_open_prismatic_recesses"
        | "section_recesses"
        | "section_passages" => "pocket",
        "slots"
        | "oriented_slots"
        | "rectangular_blind_slots"
        | "round_bottom_blind_slots"
        | "semicircular_blind_slots"
        | "rectangular_through_notches" => "slot",
        "channels" | "v_channels" | "grooves" | "annular_grooves" | "face_grooves"
        | "round_grooves" | "v_grooves" | "tapers" => "groove",
        "through_steps"
        | "angled_steps"
        | "oblique_through_steps"
        | "polygonal_oblique_through_steps"
        | "paired_ramp_steps"
        | "circular_blind_steps"
        | "step_levels"
        | "local_steps"
        | "risers" => "step",
        "fillets" | "blends" | "fillet_chains" | "fillet_groups" => "fillet",
        "chamfers" | "oriented_chamfers" | "internal_bevels" => "chamfer",
        "turned_bodies" | "turned_steps" => "turned",
        "plates"
        | "polygonal_stock"
        | "sheet_metal_bodies"
        | "thin_wall_bodies"
        | "flats"
        | "interior_voids"
        | "cylindrical_profiles" => "body",
        "freeform_surfaces" => "freeform",
        "helical_springs" => "spring",
        _ => "other",
    }
}

fn num_param(params: &serde_json::Map<String, Value>, keys: &[&str]) -> Option<f64> {
    for &k in keys {
        if let Some(v) = params.get(k).and_then(Value::as_f64)
            && v.is_finite()
        {
            return Some(v);
        }
    }
    None
}

fn pos_param(params: &serde_json::Map<String, Value>, keys: &[&str]) -> Option<[f64; 3]> {
    for &k in keys {
        if let Some(arr) = params.get(k).and_then(Value::as_array)
            && arr.len() == 3
            && let (Some(x), Some(y), Some(z)) = (arr[0].as_f64(), arr[1].as_f64(), arr[2].as_f64())
            && x.is_finite()
            && y.is_finite()
            && z.is_finite()
        {
            return Some([x, y, z]);
        }
    }
    None
}

fn fmt_mm(x: f64) -> String {
    let rounded = (x * 100.0).round() / 100.0;
    if (rounded - rounded.round()).abs() < 1e-6 {
        format!("{:.0}", rounded)
    } else if ((rounded * 10.0) - (rounded * 10.0).round()).abs() < 1e-6 {
        format!("{:.1}", rounded)
    } else {
        format!("{:.2}", rounded)
    }
}

pub(super) fn describe_record(rec: &Record) -> String {
    let p = &rec.parameters;
    match rec.family.as_str() {
        "holes" => {
            let d = num_param(p, &["diameter"]).map(|v| format!("Ø{}", fmt_mm(v)));
            let depth = num_param(p, &["depth"]).map(|v| format!("{} mm", fmt_mm(v)));
            let bottom = p.get("bottom").and_then(Value::as_str).unwrap_or("hole");
            let mut s = match (d, depth) {
                (Some(d), Some(dep)) => format!("{d} × {dep} {bottom} hole"),
                (Some(d), None) => format!("{d} {bottom} hole"),
                _ => format!("{bottom} hole"),
            };
            if let Some(cb) = p.get("cbore").and_then(Value::as_object)
                && let Some(cd) = num_param(cb, &["diameter"])
            {
                if let Some(cdep) = num_param(cb, &["depth"]) {
                    s.push_str(&format!(" (cbore Ø{} × {} mm)", fmt_mm(cd), fmt_mm(cdep)));
                } else {
                    s.push_str(&format!(" (cbore Ø{})", fmt_mm(cd)));
                }
            }
            if let Some(cs) = p.get("csink").and_then(Value::as_object)
                && let Some(cd) = num_param(cs, &["major_diameter", "diameter", "outer_diameter"])
            {
                s.push_str(&format!(" (csink Ø{})", fmt_mm(cd)));
            }
            if let Some(loc) = pos_param(p, &["location", "origin", "center"]) {
                s.push_str(&format!(
                    " at [{}, {}, {}]",
                    fmt_mm(loc[0]),
                    fmt_mm(loc[1]),
                    fmt_mm(loc[2])
                ));
            }
            s
        }
        "hole_patterns" => {
            let holes_arr = p.get("holes").and_then(Value::as_array);
            let count = if !rec.members.is_empty() {
                rec.members.len()
            } else {
                holes_arr.map_or(0, Vec::len)
            };
            let hole_dia = holes_arr
                .and_then(|arr| arr.first())
                .and_then(Value::as_object)
                .and_then(|h| num_param(h, &["diameter"]));
            let hole_part = match hole_dia {
                Some(d) => format!("{count}× Ø{} mm holes", fmt_mm(d)),
                None => format!("{count}× holes"),
            };
            match rec.record_type.as_str() {
                "BoltCircle" => {
                    if let Some(pcd) = num_param(p, &["diameter"]) {
                        format!("{hole_part} (bolt circle, PCD Ø{} mm)", fmt_mm(pcd))
                    } else {
                        format!("{hole_part} (bolt circle)")
                    }
                }
                "RectGrid" => {
                    let rows = p.get("rows").and_then(Value::as_u64);
                    let cols = p.get("cols").and_then(Value::as_u64);
                    let rp = num_param(p, &["row_pitch"]);
                    let cp = num_param(p, &["col_pitch"]);
                    match (rows, cols, rp, cp) {
                        (Some(r), Some(c), Some(rp), Some(cp)) => format!(
                            "{hole_part} ({r}×{c} grid, pitch {} × {} mm)",
                            fmt_mm(rp),
                            fmt_mm(cp)
                        ),
                        (Some(r), Some(c), _, _) => format!("{hole_part} ({r}×{c} grid)"),
                        _ => format!("{hole_part} (rectangular grid)"),
                    }
                }
                "RectangularHoleSet" => {
                    if let (Some(w), Some(h)) =
                        (num_param(p, &["width"]), num_param(p, &["height"]))
                    {
                        format!("{hole_part} (rectangular {} × {} mm)", fmt_mm(w), fmt_mm(h))
                    } else {
                        format!("{hole_part} (rectangular set)")
                    }
                }
                "LinearArray" => {
                    if let Some(pitch) = num_param(p, &["pitch"]) {
                        format!("{hole_part} (linear array, pitch {} mm)", fmt_mm(pitch))
                    } else {
                        format!("{hole_part} (linear array)")
                    }
                }
                other => format!("{hole_part} ({other})"),
            }
        }
        "bosses" => {
            let d = num_param(p, &["diameter"]).map(|v| format!("Ø{}", fmt_mm(v)));
            let h = num_param(p, &["height"]).map(|v| format!("{} mm", fmt_mm(v)));
            let mut s = match (d, h) {
                (Some(d), Some(h)) => format!("{d} × {h} boss"),
                (Some(d), None) => format!("{d} boss"),
                (None, Some(h)) => format!("{h} tall boss"),
                _ => "boss".into(),
            };
            if let Some(loc) = pos_param(p, &["location", "origin", "center"]) {
                s.push_str(&format!(
                    " at [{}, {}, {}]",
                    fmt_mm(loc[0]),
                    fmt_mm(loc[1]),
                    fmt_mm(loc[2])
                ));
            }
            s
        }
        "polygonal_bosses" | "pads" => {
            if let Some(h) = num_param(p, &["height"]) {
                format!("{} mm tall {}", fmt_mm(h), rec.family.replace('_', " "))
            } else {
                rec.family.replace('_', " ")
            }
        }
        "gusset_ribs" => {
            if let Some(arr) = p.get("thickness_bounds").and_then(Value::as_array)
                && arr.len() == 2
                && let (Some(lo), Some(hi)) = (arr[0].as_f64(), arr[1].as_f64())
                && lo.is_finite()
                && hi.is_finite()
            {
                if (hi - lo).abs() < 1e-3 {
                    format!("{} mm thick gusset rib", fmt_mm(lo))
                } else {
                    format!("{}..{} mm thick gusset rib", fmt_mm(lo), fmt_mm(hi))
                }
            } else if let Some(t) = num_param(p, &["thickness"]) {
                format!("{} mm thick gusset rib", fmt_mm(t))
            } else {
                "gusset rib".into()
            }
        }
        "pockets"
        | "prismatic_pockets"
        | "prismatic_through_cuts"
        | "edge_open_circular_pockets"
        | "edge_open_prismatic_recesses" => {
            let label = rec.family.replace('_', " ");
            if let (Some(l), Some(w), Some(d)) = (
                num_param(p, &["length"]),
                num_param(p, &["width"]),
                num_param(p, &["depth"]),
            ) {
                format!("{} × {} × {} mm {label}", fmt_mm(l), fmt_mm(w), fmt_mm(d))
            } else if let (Some(dia), Some(d)) =
                (num_param(p, &["diameter"]), num_param(p, &["depth"]))
            {
                format!("Ø{} × {} mm {label}", fmt_mm(dia), fmt_mm(d))
            } else if let Some(d) = num_param(p, &["depth"]) {
                format!("{} mm deep {label}", fmt_mm(d))
            } else {
                label
            }
        }
        "slots"
        | "oriented_slots"
        | "rectangular_blind_slots"
        | "round_bottom_blind_slots"
        | "semicircular_blind_slots" => {
            if let (Some(l), Some(w)) = (num_param(p, &["length"]), num_param(p, &["width"])) {
                if let Some(d) = num_param(p, &["depth"]) {
                    format!("{} × {} × {} mm slot", fmt_mm(l), fmt_mm(w), fmt_mm(d))
                } else {
                    format!("{} × {} mm slot", fmt_mm(l), fmt_mm(w))
                }
            } else {
                rec.family.replace('_', " ")
            }
        }
        "fillets" | "blends" | "fillet_chains" | "fillet_groups" => {
            if let Some(r) = num_param(p, &["radius"]) {
                format!("R{} mm {}", fmt_mm(r), rec.family.replace('_', " "))
            } else if !rec.members.is_empty() {
                format!("{}× {}", rec.members.len(), rec.family.replace('_', " "))
            } else {
                rec.family.replace('_', " ")
            }
        }
        "chamfers" | "oriented_chamfers" | "internal_bevels" => {
            let l1 = num_param(p, &["leg1", "width", "leg", "size", "setback"]);
            let l2 = num_param(p, &["leg2"]);
            let ang = num_param(p, &["angle", "angle_deg"]);
            match (l1, l2, ang) {
                (Some(a), Some(b), _) if (a - b).abs() > 1e-3 => {
                    format!("{} × {} mm chamfer", fmt_mm(a), fmt_mm(b))
                }
                (Some(a), _, Some(deg)) => format!("{} mm × {}° chamfer", fmt_mm(a), fmt_mm(deg)),
                (Some(a), _, None) => format!("{} mm chamfer", fmt_mm(a)),
                _ => rec.family.replace('_', " "),
            }
        }
        "plates" => {
            let thick = num_param(p, &["thickness"]).or_else(|| {
                let lo = num_param(p, &["lo"])?;
                let hi = num_param(p, &["hi"])?;
                Some((hi - lo).abs())
            });
            if let Some(t) = thick {
                format!("{} mm thick plate", fmt_mm(t))
            } else {
                "plate".into()
            }
        }
        _ => {
            let label = rec.family.replace('_', " ");
            if !rec.members.is_empty() {
                format!("{}× {label}", rec.members.len())
            } else if let Some(count) = p.get("count").and_then(Value::as_u64) {
                format!("{count}× {label}")
            } else if let Some(d) = num_param(p, &["diameter"]) {
                format!("Ø{} mm {label}", fmt_mm(d))
            } else if let Some(r) = num_param(p, &["radius"]) {
                format!("R{} mm {label}", fmt_mm(r))
            } else if let Some(t) = num_param(p, &["thickness", "depth", "height", "width"]) {
                format!("{} mm {label}", fmt_mm(t))
            } else {
                label
            }
        }
    }
}

fn canonical_axis(v: [f64; 3]) -> Option<[f64; 3]> {
    let norm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if !(norm.is_finite() && norm > 1e-9) {
        return None;
    }
    let mut u = [v[0] / norm, v[1] / norm, v[2] / norm];
    let flip = u
        .iter()
        .find(|&&c| c.abs() > 1e-4)
        .is_some_and(|&c| c < 0.0);
    if flip {
        u = [-u[0], -u[1], -u[2]];
    }
    for c in &mut u {
        if c.abs() < 1e-9 {
            *c = 0.0;
        }
    }
    Some(u)
}

fn axis_from_str(s: &str) -> Option<[f64; 3]> {
    match s.trim().to_ascii_lowercase().as_str() {
        "x" | "+x" | "-x" => Some([1.0, 0.0, 0.0]),
        "y" | "+y" | "-y" => Some([0.0, 1.0, 0.0]),
        "z" | "+z" | "-z" => Some([0.0, 0.0, 1.0]),
        _ => None,
    }
}

fn axis_param(p: &serde_json::Map<String, Value>, keys: &[&str]) -> Option<[f64; 3]> {
    for &k in keys {
        if let Some(v) = pos_param(p, &[k]).and_then(canonical_axis) {
            return Some(v);
        }
        if let Some(s) = p.get(k).and_then(Value::as_str)
            && let Some(v) = axis_from_str(s)
        {
            return Some(v);
        }
    }
    None
}

fn slot_depth_axis(p: &serde_json::Map<String, Value>) -> Option<[f64; 3]> {
    let a = p.get("long_axis").and_then(Value::as_str)?;
    let b = p.get("width_axis").and_then(Value::as_str)?;
    match (a, b) {
        ("x", "y") | ("y", "x") => Some([0.0, 0.0, 1.0]),
        ("x", "z") | ("z", "x") => Some([0.0, 1.0, 0.0]),
        ("y", "z") | ("z", "y") => Some([1.0, 0.0, 0.0]),
        _ => None,
    }
}

fn build_hole_summary(features: &[SurveyFeature]) -> SurveyHoleSummary {
    type Key = (String, u8, Option<i64>, Option<[i64; 3]>);
    let mut through_count = 0usize;
    let mut blind_count = 0usize;
    let mut unknown_count = 0usize;
    let mut grouped: BTreeMap<Key, SurveyHoleGroup> = BTreeMap::new();

    for feat in features {
        if !matches!(feat.category.as_str(), "hole" | "slot") {
            continue;
        }
        // `countersinks` records duplicate parent `holes` records that carry `csink`.
        if feat.family == "countersinks" {
            continue;
        }
        let Some(p) = feat.parameters.as_object() else {
            continue;
        };
        // Skip superseded legacy records (e.g. replaced by annular_grooves) and external threads.
        if p.get("superseded_by").is_some_and(|v| !v.is_null()) {
            continue;
        }
        if feat.family == "modelled_threads"
            && p.get("side").and_then(Value::as_str) != Some("internal")
        {
            continue;
        }
        let through =
            p.get("through")
                .and_then(Value::as_bool)
                .or_else(|| {
                    p.get("bottom").and_then(Value::as_str).and_then(|b| {
                        match b.to_ascii_lowercase().as_str() {
                            "through" => Some(true),
                            "flat" | "drill_point" | "conical" | "blind" | "spherical"
                            | "round" => Some(false),
                            _ => None,
                        }
                    })
                })
                .or(match feat.family.as_str() {
                    "slots" | "oriented_slots" | "rectangular_through_notches" => Some(true),
                    "rectangular_blind_slots"
                    | "round_bottom_blind_slots"
                    | "semicircular_blind_slots" => Some(false),
                    _ => None,
                });
        match through {
            Some(true) => through_count += 1,
            Some(false) => blind_count += 1,
            None => unknown_count += 1,
        }
        let diameter_mm = match feat.family.as_str() {
            "double_d_bores" => num_param(p, &["major_diameter", "diameter"]),
            "round_bottom_blind_slots" => num_param(p, &["width"]).or_else(|| {
                let fw = num_param(p, &["flat_width"])?;
                let r = num_param(p, &["radius"])?;
                Some(fw + 2.0 * r)
            }),
            "semicircular_blind_slots" => {
                num_param(p, &["width"]).or_else(|| num_param(p, &["radius"]).map(|r| 2.0 * r))
            }
            _ if feat.category == "hole" => num_param(p, &["diameter"]),
            _ => {
                num_param(p, &["width"]).or_else(|| num_param(p, &["end_radius"]).map(|r| 2.0 * r))
            }
        };
        let axis = match feat.family.as_str() {
            "semicircular_blind_slots" => axis_param(p, &["opening", "depth_axis", "normal"]),
            "round_bottom_blind_slots" | "rectangular_blind_slots" => {
                axis_param(p, &["depth_axis", "normal"]).or_else(|| slot_depth_axis(p))
            }
            _ if feat.category == "slot" => axis_param(p, &["depth_axis", "normal"])
                .or_else(|| slot_depth_axis(p))
                .or_else(|| axis_param(p, &["axis"])),
            _ => axis_param(p, &["axis", "normal", "depth_axis"]),
        };

        let through_tag = match through {
            Some(true) => 0u8,
            Some(false) => 1u8,
            None => 2u8,
        };
        let dia_key = diameter_mm.map(|d| (d * 1000.0).round() as i64);
        let axis_key = axis.map(|a| {
            [
                (a[0] * 1000.0).round() as i64,
                (a[1] * 1000.0).round() as i64,
                (a[2] * 1000.0).round() as i64,
            ]
        });
        let key: Key = (feat.category.clone(), through_tag, dia_key, axis_key);
        grouped
            .entry(key)
            .and_modify(|g| {
                g.count += 1;
                g.feature_ids.push(feat.id.clone());
            })
            .or_insert_with(|| SurveyHoleGroup {
                kind: feat.category.clone(),
                through,
                diameter_mm,
                axis,
                count: 1,
                feature_ids: vec![feat.id.clone()],
            });
    }

    let mut groups: Vec<SurveyHoleGroup> = grouped.into_values().collect();
    groups.sort_by(|a, b| {
        b.count
            .cmp(&a.count)
            .then_with(|| a.kind.cmp(&b.kind))
            .then_with(|| {
                b.diameter_mm
                    .unwrap_or(-1.0)
                    .total_cmp(&a.diameter_mm.unwrap_or(-1.0))
            })
    });

    SurveyHoleSummary {
        through_count,
        blind_count,
        unknown_count,
        groups,
    }
}

/// Survey a STEP model's recognized features, repeated patterns, and AP242 semantic PMI
/// in plain engineering terms.
pub fn survey_step_bytes(bytes: &[u8], name: &str) -> Result<SurveyReport> {
    survey_step_bytes_part(bytes, name, None)
}

/// Survey a specific part definition (0-indexed) in a STEP file.
pub fn survey_step_bytes_part(
    bytes: &[u8],
    name: &str,
    part_index: Option<usize>,
) -> Result<SurveyReport> {
    let loaded = load_quiddity_part(bytes, part_index)?;
    let rec = correspondence::recognise(&loaded.part);
    let doc = recognition::document(&rec, loaded.part.faces.len());
    let face_to_features = build_face_to_features(&doc);

    let extracted_pmi = pmi::extract_pmi_with_defs(
        bytes,
        loaded.part_defs.as_deref(),
        loaded.pmi_part_index,
        &face_to_features,
    );

    let mut accounting = SurveyFaceAccounting::default();
    if let Some(list) = &doc.face_accounting {
        for entry in list {
            match entry {
                FaceAccounting::Feature { .. } => accounting.feature_faces += 1,
                FaceAccounting::Body { .. } => accounting.body_faces += 1,
                FaceAccounting::Supporting { .. } => accounting.supporting_faces += 1,
                FaceAccounting::Refused { .. } => accounting.refused_faces += 1,
                FaceAccounting::Unexplained => accounting.unexplained_faces += 1,
                _ => {}
            }
        }
    }

    let mut features = Vec::with_capacity(doc.records.len());
    let mut repeated_features = Vec::new();
    let mut unproved_count = 0usize;
    let mut refusal_records = 0usize;

    for record in &doc.records {
        if record.is_refusal() {
            refusal_records += 1;
            continue;
        }
        let cat = family_category(&record.family);
        let summary = describe_record(record);
        let evidence_status = match record.evidence_status {
            EvidenceStatus::Verified => "verified",
            _ => {
                unproved_count += 1;
                "unproved"
            }
        }
        .to_string();
        let attached_pmi = extracted_pmi
            .by_feature
            .get(&record.id)
            .cloned()
            .unwrap_or_default();

        if cat == "pattern" {
            let members = record.members.clone();
            let count = if !members.is_empty() {
                members.len()
            } else {
                record
                    .parameters
                    .get("holes")
                    .and_then(Value::as_array)
                    .map(Vec::len)
                    .or_else(|| {
                        record
                            .parameters
                            .get("count")
                            .and_then(Value::as_u64)
                            .map(|c| c as usize)
                    })
                    .unwrap_or(0)
            };
            repeated_features.push(SurveyPattern {
                id: record.id.clone(),
                kind: record.family.clone(),
                count,
                summary: summary.clone(),
                members,
                faces: record.faces.clone(),
            });
        }

        features.push(SurveyFeature {
            id: record.id.clone(),
            category: cat.to_string(),
            family: record.family.clone(),
            summary,
            evidence_status,
            faces: record.faces.clone(),
            parameters: Value::Object(record.parameters.clone()),
            pmi: attached_pmi,
        });
    }

    for (idx, hs) in doc.hole_sets.iter().enumerate() {
        repeated_features.push(SurveyPattern {
            id: format!("hole_sets/{idx}"),
            kind: "hole_set".into(),
            count: hs.members.len(),
            summary: format!(
                "{}× equal Ø{} mm holes",
                hs.members.len(),
                fmt_mm(hs.diameter)
            ),
            members: hs.members.clone(),
            faces: hs.faces.clone(),
        });
    }

    let mut warnings = Vec::new();
    if loaded.multi_part_flattened {
        warnings.push(
            "multi-part or multi-instance STEP: pass --part N to inspect per-part AP242 PMI".into(),
        );
    }
    if !doc.input_repairs.is_empty() {
        warnings.push(format!(
            "STEP reader repaired {} solid(s): {}",
            doc.input_repairs.len(),
            doc.input_repairs[0]
        ));
    }
    if doc.complete == Some(false) || !doc.failures.is_empty() {
        warnings.push(format!(
            "recognition incomplete ({} family failure(s))",
            doc.failures.len()
        ));
    }
    if refusal_records > 0 {
        warnings.push(format!(
            "{refusal_records} discovery refusal record(s) omitted from recognized features"
        ));
    }
    if accounting.refused_faces > 0 {
        warnings.push(format!(
            "{} face(s) refused during recognition",
            accounting.refused_faces
        ));
    }
    if accounting.unexplained_faces > 0 {
        warnings.push(format!(
            "{} face(s) left unexplained by recognition",
            accounting.unexplained_faces
        ));
    }
    if unproved_count > 0 {
        warnings.push(format!(
            "{unproved_count} recognized record(s) have unproved evidence"
        ));
    }
    if !extracted_pmi.summary.findings.is_empty() {
        warnings.push(format!(
            "{} AP242 PMI finding(s) reported by reader",
            extracted_pmi.summary.findings.len()
        ));
    }

    let resolved_name = loaded
        .part_name
        .filter(|n| !n.is_empty())
        .unwrap_or_else(|| name.to_owned());

    let hole_summary = build_hole_summary(&features);
    let analysis = match springrep::step::read_with(
        bytes,
        &resolved_name,
        &springrep::step::ReadOptions::default().preserve(true),
    ) {
        Ok(import) => {
            if let Some(idx) = part_index {
                let def_count = loaded.part_defs.as_ref().map_or(0, Vec::len);
                if import.bodies.len() == def_count && idx < import.bodies.len() {
                    let (body, _) = import.body(idx);
                    crate::brep_analysis::analyze_brep(&body, true, true, true, None)
                } else {
                    warnings.push(format!(
                        "structural analysis skipped for --part {idx}: STEP body count ({}) differs from part definitions ({def_count})",
                        import.bodies.len()
                    ));
                    Default::default()
                }
            } else {
                crate::brep_analysis::analyze_brep(&import.brep, true, true, true, None)
            }
        }
        Err(e) => {
            warnings.push(format!("structural analysis skipped: {e}"));
            Default::default()
        }
    };

    Ok(SurveyReport {
        schema_version: doc.schema_version,
        name: resolved_name,
        solids: loaded.part.solids.len(),
        faces: loaded.part.faces.len(),
        face_accounting: accounting,
        hole_summary,
        coaxial_stacks: analysis.coaxial_stacks,
        blend_chains: analysis.blend_chains,
        cavity_pairings: analysis.cavity_pairings,
        features,
        repeated_features,
        pmi: extracted_pmi.summary,
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use super::survey_step_bytes;
    use crate::{compile, parse};
    use std::collections::BTreeMap;

    #[test]
    fn survey_recognises_holes_bosses_pockets_patterns_and_chamfers() {
        // Multi-feature plate with 6-hole bolt circle (PCD Ø24, Ø4 holes), cylindrical boss,
        // and blind pocket in non-overlapping zones.
        let part_src = r#"partdown 2
part "SurveyFixture" {
  sketch base on xy { r = rect(80, 50) }
  plate = extrude(base, 10)
  sketch boss_s on plate.top { c = circle(d: 14, center: [28, 0]) }
  boss = extrude(boss_s, 8)
  sketch pock_s on plate.top { p = rect(14, 10, center: [-28, 0]) }
  pocket = cut(pock_s, depth: 4)
  mounts = hole(plate.top, at: ring(center: [0, 0], d: 24, count: 6), d: 4)
}"#;
        let compiled = compile(&parse(part_src).unwrap(), &BTreeMap::new()).unwrap();
        let step = compiled.export_step().unwrap();
        let report = survey_step_bytes(step.as_bytes(), "SurveyFixture").unwrap();

        assert_eq!(report.schema_version, "quiddity-rust/recognition/7");
        assert_eq!(report.solids, 1);
        assert!(
            report
                .features
                .iter()
                .filter(|f| f.category == "hole")
                .count()
                >= 6,
            "expected at least 6 holes, got {:?}",
            report
                .features
                .iter()
                .map(|f| &f.summary)
                .collect::<Vec<_>>()
        );
        assert!(
            report.features.iter().any(|f| f.category == "boss"),
            "expected cylindrical boss in survey"
        );
        assert!(
            report.features.iter().any(|f| f.category == "pocket"),
            "expected blind pocket in survey"
        );
        let pat = report
            .repeated_features
            .iter()
            .find(|p| p.kind == "hole_patterns")
            .expect("expected bolt circle hole_patterns entry");
        assert_eq!(pat.count, 6);
        assert_eq!(pat.members.len(), 6);
        assert!(
            pat.summary.contains("6× Ø4 mm holes") && pat.summary.contains("PCD Ø24 mm"),
            "unexpected bolt-circle summary: {}",
            pat.summary
        );
        // Plate thickness must be read from hi - lo (10 mm).
        if let Some(plate) = report.features.iter().find(|f| f.family == "plates") {
            assert!(
                plate.summary.contains("10 mm"),
                "expected 10 mm plate thickness, got {}",
                plate.summary
            );
        }
    }

    #[cfg(feature = "ap242")]
    #[test]
    fn survey_and_diff_extract_and_compare_ap242_pmi_and_rank_changes() {
        use super::diff_step_bytes_ranked;

        let src_a = r#"partdown 2
part "BearingPlate" {
  sketch s on xy { r = rect(40, 30) }
  plate = extrude(s, 10)
  bore = hole(plate.top, at: [0, 0], d: 8)
  datum A = face(plate.bottom)
  tolerance bore_fit = size(bore.wall, fit: "H7")
  tolerance bore_pos = position(bore.wall, within: 0.1, from: [A])
}"#;
        let src_b = r#"partdown 2
part "BearingPlate" {
  sketch s on xy { r = rect(40, 30) }
  plate = extrude(s, 10)
  bore = hole(plate.top, at: [5, 0], d: 10)
  datum A = face(plate.bottom)
  tolerance bore_fit = size(bore.wall, fit: "H7")
  tolerance bore_pos = position(bore.wall, within: 0.2, from: [A])
}"#;
        let a = compile(&parse(src_a).unwrap(), &BTreeMap::new()).unwrap();
        let b = compile(&parse(src_b).unwrap(), &BTreeMap::new()).unwrap();
        let step_a = a.export_step().unwrap();
        let step_b = b.export_step().unwrap();

        // Survey reads Datum A, Ø8 H7 fit, and position tolerance anchored to the bore hole.
        let survey_a = survey_step_bytes(step_a.as_bytes(), "BearingPlate").unwrap();
        assert!(survey_a.pmi.has_pmi);
        assert!(survey_a.pmi.datums.iter().any(|d| d.label == "A"));
        assert!(
            survey_a
                .pmi
                .dimensions
                .iter()
                .any(|d| d.summary.contains("H7")),
            "expected H7 fit in PMI dimensions: {:?}",
            survey_a.pmi.dimensions
        );
        assert!(
            survey_a
                .pmi
                .tolerances
                .iter()
                .any(|t| t.summary.contains("position") && t.datums.iter().any(|d| d == "A")),
            "expected position tolerance referencing datum A: {:?}",
            survey_a.pmi.tolerances
        );
        let hole = survey_a
            .features
            .iter()
            .find(|f| f.category == "hole")
            .expect("recognized bore hole");
        assert!(
            !hole.pmi.is_empty(),
            "expected semantic PMI attached directly to recognized hole"
        );

        // Diff detects changed bore, ranks largest difference first, and flags PMI changes + review.
        let diff = diff_step_bytes_ranked(step_a.as_bytes(), step_b.as_bytes()).unwrap();
        assert_eq!(diff.verdict, "changed");
        assert!(diff.max_surface_deviation_mm > 1.0);
        assert!(!diff.differences.is_empty());
        assert_eq!(diff.differences[0].rank, 1);
        assert!(diff.pmi_diff.has_pmi_changes);
        assert!(
            !diff.pmi_diff.changed.is_empty() || !diff.pmi_diff.added.is_empty(),
            "expected PMI delta when bore diameter and position tolerance changed: {:?}",
            diff.pmi_diff
        );
        assert!(
            !diff.pmi_diff.needs_review.is_empty(),
            "expected needs_review on PMI anchored to moved/resized hole"
        );

        // Diffing identical AP242 STEP yields unchanged with zero PMI changes.
        let same = diff_step_bytes_ranked(step_a.as_bytes(), step_a.as_bytes()).unwrap();
        assert_ne!(same.verdict, "changed");
        assert!(same.differences.is_empty());
        assert!(!same.pmi_diff.has_pmi_changes);
        assert!(same.max_surface_deviation_mm < 1e-3);
    }

    #[test]
    fn pmi_signed_bounds_and_two_pass_diff_avoid_cross_pairing() {
        use super::pmi::{ExtractedPmi, PmiEntry, diff_pmi, fmt_bounds};
        use crate::SurveyPmiSummary;
        use haecceity::pmi::{Bounds, Decimal, LengthUnit, Value};
        use std::collections::BTreeMap;

        // Negative upper/lower deviations (e.g. g6 shaft) and positive lower/upper (k6 shaft).
        let neg = Bounds::new(
            Value::length(Decimal::parse("-0.005").unwrap(), LengthUnit::Millimetre),
            Value::length(Decimal::parse("-0.014").unwrap(), LengthUnit::Millimetre),
        )
        .unwrap();
        let pos = Bounds::new(
            Value::length(Decimal::parse("0.015").unwrap(), LengthUnit::Millimetre),
            Value::length(Decimal::parse("0.002").unwrap(), LengthUnit::Millimetre),
        )
        .unwrap();
        assert_eq!(fmt_bounds(&neg, true), "-0.005 mm/-0.014 mm");
        assert_eq!(fmt_bounds(&pos, true), "+0.015 mm/+0.002 mm");

        // Two-pass diff preserves exact cylindricity match even when position changed first.
        let old = ExtractedPmi {
            summary: SurveyPmiSummary::default(),
            by_feature: BTreeMap::new(),
            entries: vec![
                PmiEntry {
                    kind: "tolerance:position".into(),
                    key: "tolerance:position:0".into(),
                    summary: "position Ø0.1 mm | A".into(),
                    faces: vec![2],
                    datum_faces: vec![0],
                    feature_ids: vec!["holes/0".into()],
                },
                PmiEntry {
                    kind: "tolerance:cylindricity".into(),
                    key: "tolerance:cylindricity:1".into(),
                    summary: "cylindricity 0.02 mm".into(),
                    faces: vec![2],
                    datum_faces: vec![],
                    feature_ids: vec!["holes/0".into()],
                },
            ],
        };
        let new = ExtractedPmi {
            summary: SurveyPmiSummary::default(),
            by_feature: BTreeMap::new(),
            entries: vec![
                PmiEntry {
                    kind: "tolerance:cylindricity".into(),
                    key: "tolerance:cylindricity:0".into(),
                    summary: "cylindricity 0.02 mm".into(),
                    faces: vec![2],
                    datum_faces: vec![],
                    feature_ids: vec!["holes/0".into()],
                },
                PmiEntry {
                    kind: "tolerance:position".into(),
                    key: "tolerance:position:1".into(),
                    summary: "position Ø0.2 mm | A".into(),
                    faces: vec![2],
                    datum_faces: vec![0],
                    feature_ids: vec!["holes/0".into()],
                },
            ],
        };
        let report = diff_pmi(
            &old,
            &new,
            &[Some(0), Some(1), Some(2)],
            &BTreeMap::new(),
            &BTreeMap::new(),
        );
        assert!(report.added.is_empty());
        assert!(report.removed.is_empty());
        assert_eq!(report.changed.len(), 1);
        assert_eq!(
            report.changed[0].summary,
            "position Ø0.1 mm | A -> position Ø0.2 mm | A"
        );
    }

    #[test]
    fn hole_summary_groups_through_and_blind_openings() {
        let compiled = crate::compile(
            &crate::parse(
                r#"partdown 2 part "HolePlate" {
                    sketch s on xy { o = rect(40, 24) }
                    plate = extrude(s, 8)
                    thru = hole(plate.top, at: [[-10, 0], [0, 0]], d: 4)
                    blind = hole(plate.top, at: [[10, 0]], d: 6, depth: 3)
                    sketch sl on xy { a = slot(from: [-5, 7], to: [5, 7], width: 3) }
                    c = cut(sl)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let report = compiled.survey().unwrap();
        assert_eq!(report.hole_summary.through_count, 3);
        assert_eq!(report.hole_summary.blind_count, 1);
        assert_eq!(report.hole_summary.unknown_count, 0);
        let thru_holes = report
            .hole_summary
            .groups
            .iter()
            .find(|g| g.kind == "hole" && g.through == Some(true))
            .expect("through hole group");
        assert_eq!(thru_holes.count, 2);
        assert!((thru_holes.diameter_mm.unwrap() - 4.0).abs() < 1e-4);
        assert_eq!(thru_holes.axis, Some([0.0, 0.0, 1.0]));
        let blind_holes = report
            .hole_summary
            .groups
            .iter()
            .find(|g| g.kind == "hole" && g.through == Some(false))
            .expect("blind hole group");
        assert_eq!(blind_holes.count, 1);
        assert!((blind_holes.diameter_mm.unwrap() - 6.0).abs() < 1e-4);

        // Countersunk through hole must not be double-counted as an extra unknown hole.
        let csink = crate::compile(
            &crate::parse(
                r#"partdown 2 part "CsinkPlate" {
                    sketch s on xy { o = rect(30, 20) }
                    plate = extrude(s, 8)
                    h = hole(plate.top, at: [[0, 0]], d: 4, countersink_d: 8)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let cs_rep = csink.survey().unwrap();
        assert_eq!(cs_rep.hole_summary.through_count, 1);
        assert_eq!(cs_rep.hole_summary.blind_count, 0);
        assert_eq!(cs_rep.hole_summary.unknown_count, 0);
    }
}
