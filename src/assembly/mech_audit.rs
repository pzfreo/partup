//! Mechanical fit verification (`threaded`) and post-build assembly audit checks
//! (moving-joint shaft/bore clearance, coupled gear-mesh engagement & phase clash),
//! plus density-weighted mass and center-of-mass roll-up (#315).

use super::{FollowerConversion, Frame, Joint, Relationship, Relationships, arr, compose, v};
use crate::audit::{AuditSeverity, AuditWarning};
use crate::{Error, Result};
use springrep::{
    geom::Surface,
    math::{Aabb, Vec3},
    measure,
    overlap::{Meeting, between},
    topo::Brep,
};
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    f64::consts::TAU,
};

/// Parallel-axis tolerance in radians for coaxial cylinders and parallel gear shafts.
const AXIS_PARALLEL_RAD: f64 = 1e-3;
/// Maximum perpendicular axis separation in mm for coaxial cylindrical pairs.
const COAXIAL_DIST_MM: f64 = 0.05;
/// Minimum axial overlap in mm to consider two coaxial cylinders engaged.
const MIN_AXIAL_OVERLAP_MM: f64 = 1e-4;
/// Radial tolerance in mm distinguishing zero-clearance (`|delta_r| <= tol`) from
/// clearance (`> tol`) or interference (`< -tol`) on moving joints.
const ZERO_CLEARANCE_TOL_MM: f64 = 1e-5;
/// Compatible radius-ratio band (`r_shaft / r_bore`) for `fit = threaded(...)`.
const THREADED_RATIO_MIN: f64 = 0.5;
const THREADED_RATIO_MAX: f64 = 1.5;
/// Maximum line-to-line radial slack (mm) accepted by `fit = pressed(...)`.
const PRESS_LINE_TOL_MM: f64 = 0.02;
/// Maximum radial interference ratio (`r_shaft / r_bore`) accepted by `fit = pressed(...)`
/// when `by:` is omitted.
const PRESS_RATIO_MAX: f64 = 1.15;

/// Per-component physical mass contribution recorded during assembly placement.
#[derive(Debug, Clone, PartialEq)]
pub struct ComponentMass {
    pub id: String,
    pub material: Option<String>,
    pub density_g_cm3: Option<f64>,
    pub volume_mm3: f64,
    pub centroid_mm: [f64; 3],
    pub mass_g: Option<f64>,
}

/// Rolled-up density-weighted mass and center-of-mass summary for an [`super::Assembly`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AssemblyMass {
    /// Total assembly mass in grams when every placed component has known mass/density.
    pub mass_g: Option<f64>,
    /// Density-weighted center of mass in mm when every placed component has known mass/density.
    pub center_of_mass_mm: Option<[f64; 3]>,
    /// Sum of mass in grams across components that declare a known mass/density.
    pub known_mass_g: f64,
    /// Number of leaf placed components with known mass/density.
    pub known_components: usize,
    /// Total number of leaf placed components in the assembly.
    pub total_components: usize,
    /// True when some, but not all, placed components declare known mass/density.
    pub partial_coverage: bool,
    /// Leaf component identifiers missing material density / explicit mass.
    pub missing_material_components: Vec<String>,
    /// Per-component mass contributions in placement order.
    pub components: Vec<ComponentMass>,
}

pub(super) fn component_mass_from_part(model: &crate::Model, solid: &Brep) -> ComponentMass {
    let eval_m = model.measurements();
    let (volume_mm3, geom_centroid) = if eval_m.volume.is_finite()
        && eval_m.volume > 0.0
        && eval_m.centroid.iter().all(|c| c.is_finite())
    {
        (eval_m.volume, eval_m.centroid)
    } else {
        let mp = measure::mass_properties(solid);
        (mp.volume, arr(mp.centre))
    };

    let material = model.metadata.material.as_ref().map(|m| m.name.clone());
    let centroid_mm = model
        .metadata
        .center_of_mass_mm
        .filter(|c| c.iter().all(|x| x.is_finite()))
        .unwrap_or(geom_centroid);
    if let Some(density_g_mm3) = model
        .metadata
        .material
        .as_ref()
        .and_then(|m| m.density_g_mm3)
        && density_g_mm3.is_finite()
        && density_g_mm3 > 0.0
        && volume_mm3.is_finite()
        && volume_mm3 > 0.0
    {
        let density_g_cm3 = density_g_mm3 * 1000.0;
        let mass_g = volume_mm3 * density_g_mm3;
        if density_g_cm3.is_finite() && mass_g.is_finite() && mass_g > 0.0 {
            return ComponentMass {
                id: String::new(),
                material,
                density_g_cm3: Some(density_g_cm3),
                volume_mm3,
                centroid_mm,
                mass_g: Some(mass_g),
            };
        }
    }

    if let Some(declared_g) = model.metadata.mass_g
        && declared_g.is_finite()
        && declared_g > 0.0
    {
        return ComponentMass {
            id: String::new(),
            material,
            density_g_cm3: None,
            volume_mm3,
            centroid_mm,
            mass_g: Some(declared_g),
        };
    }

    ComponentMass {
        id: String::new(),
        material,
        density_g_cm3: None,
        volume_mm3,
        centroid_mm,
        mass_g: None,
    }
}

pub(super) fn prefix_mass_entries(
    mut entries: Vec<ComponentMass>,
    prefix: &str,
) -> Vec<ComponentMass> {
    for entry in &mut entries {
        if entry.id.is_empty() {
            entry.id = prefix.to_owned();
        } else {
            entry.id = format!("{prefix}.{}", entry.id);
        }
    }
    entries
}

pub(super) fn transform_mass_entries(
    entries: &mut [ComponentMass],
    f: impl Fn([f64; 3]) -> [f64; 3],
) {
    for entry in entries {
        entry.centroid_mm = f(entry.centroid_mm);
    }
}

pub(super) fn compute_assembly_mass(components: Vec<ComponentMass>) -> AssemblyMass {
    let total_components = components.len();
    let mut known_components = 0usize;
    let mut known_mass_g = 0.0_f64;
    let mut weighted_com = [0.0_f64; 3];
    let mut missing_material_components = Vec::new();

    for c in &components {
        if let Some(m) = c.mass_g
            && m.is_finite()
            && m > 0.0
            && c.centroid_mm.iter().all(|x| x.is_finite())
        {
            known_components += 1;
            known_mass_g += m;
            for (acc, &coord) in weighted_com.iter_mut().zip(&c.centroid_mm) {
                *acc += m * coord;
            }
        } else {
            missing_material_components.push(c.id.clone());
        }
    }

    let complete = total_components > 0
        && known_components == total_components
        && known_mass_g.is_finite()
        && known_mass_g > 0.0;
    let (mass_g, center_of_mass_mm) = if complete {
        let com = [
            clean_zero(weighted_com[0] / known_mass_g),
            clean_zero(weighted_com[1] / known_mass_g),
            clean_zero(weighted_com[2] / known_mass_g),
        ];
        if com.iter().all(|x| x.is_finite()) {
            (Some(known_mass_g), Some(com))
        } else {
            (Some(known_mass_g), None)
        }
    } else {
        (None, None)
    };

    AssemblyMass {
        mass_g,
        center_of_mass_mm,
        known_mass_g,
        known_components,
        total_components,
        partial_coverage: known_components > 0 && known_components < total_components,
        missing_material_components,
        components,
    }
}

/// World-space joint record retained on an [`super::Assembly`] for mechanical audit checks.
#[derive(Clone, Debug)]
pub(super) struct PlacedJoint {
    pub(super) name: String,
    pub(super) kind: &'static str,
    pub(super) parent_component: Option<String>,
    pub(super) child_component: String,
    pub(super) axis_origin: [f64; 3],
    pub(super) axis_dir: [f64; 3],
    pub(super) follows: Option<String>,
    pub(super) ratio: Option<f64>,
}

/// Per-component B-reps and resolved world joints used by [`audit_assembly_mechanics`].
#[derive(Clone, Default)]
pub(super) struct MechAuditData {
    pub(super) solids: BTreeMap<String, Brep>,
    pub(super) joints: Vec<PlacedJoint>,
}

impl MechAuditData {
    pub(super) fn transform_rigid(
        &mut self,
        matrix: [[f64; 3]; 3],
        delta: Vec3,
        rotate: impl Fn(Vec3) -> Vec3,
    ) -> Result<()> {
        for b in self.solids.values_mut() {
            b.transform_similar(matrix, delta)
                .map_err(|e| Error::kernel(e.to_string()))?;
        }
        for j in &mut self.joints {
            j.axis_origin = arr(rotate(v(j.axis_origin)) + delta);
            let dir = rotate(v(j.axis_dir));
            j.axis_dir = arr(dir.unit().unwrap_or(dir));
        }
        Ok(())
    }

    pub(super) fn mirror(
        &mut self,
        matrix: [[f64; 3]; 3],
        reflect: impl Fn([f64; 3]) -> [f64; 3],
        file: &str,
    ) -> Result<()> {
        for b in self.solids.values_mut() {
            b.transform_similar(matrix, Vec3::ZERO)
                .map_err(|e| Error::kernel(e.to_string()).with_file(file))?;
        }
        for j in &mut self.joints {
            j.axis_origin = reflect(j.axis_origin);
            // Right-handed rotation axes are pseudovectors: under reflection (det = -1),
            // M * R(z, +dtheta) * M = R(-M*z, +dtheta).
            let dir = -v(reflect(j.axis_dir));
            j.axis_dir = arr(dir.unit().unwrap_or(dir));
        }
        Ok(())
    }

    pub(super) fn insert_component(&mut self, prefix: &str, solid: &Brep, child: MechAuditData) {
        if child.solids.is_empty() {
            self.solids.insert(prefix.to_owned(), solid.clone());
        } else {
            for (k, b) in child.solids {
                self.solids.insert(format!("{prefix}.{k}"), b);
            }
        }
        for mut j in child.joints {
            j.name = format!("{prefix}.{}", j.name);
            j.parent_component = j.parent_component.map(|p| format!("{prefix}.{p}"));
            j.child_component = format!("{prefix}.{}", j.child_component);
            j.follows = j.follows.map(|f| format!("{prefix}.{f}"));
            self.joints.push(j);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn record_joint(
        &mut self,
        j: &Joint,
        world_parent_frame: &Frame,
        placed_partner_ep: &str,
        child_id: &str,
        joint_name: String,
        travel: f64,
        reversed: bool,
    ) {
        let resolved_target = compose(world_parent_frame, j.offset_a.as_ref());
        let tz = v(resolved_target.z);
        let mut axis_dir_v = tz.unit().unwrap_or(Vec3::Z);
        if reversed {
            axis_dir_v = -axis_dir_v;
        }
        let axis_origin = arr(v(resolved_target.origin) + tz * travel);
        let parent_component = resolve_parent_component(placed_partner_ep, &self.solids);
        let (follows, ratio) = match &j.follower {
            Some(f) => (
                Some(f.driver.clone()),
                match f.conversion {
                    FollowerConversion::Ratio(r) => Some(r),
                    _ => None,
                },
            ),
            None => (None, None),
        };
        self.joints.push(PlacedJoint {
            name: joint_name,
            kind: j.kind,
            parent_component,
            child_component: child_id.to_owned(),
            axis_origin,
            axis_dir: arr(axis_dir_v),
            follows,
            ratio,
        });
    }
}

fn resolve_parent_component(endpoint: &str, solids: &BTreeMap<String, Brep>) -> Option<String> {
    let mut prefix = endpoint;
    while let Some((head, _)) = prefix.rsplit_once('.') {
        if solids.contains_key(head) {
            return Some(head.to_owned());
        }
        prefix = head;
    }
    endpoint
        .split_once('.')
        .map(|(head, _)| head.to_owned())
        .filter(|head| {
            solids.contains_key(head) || solids.keys().any(|k| k.starts_with(&format!("{head}.")))
        })
}

fn clean_zero(x: f64) -> f64 {
    if x == 0.0 { 0.0 } else { x }
}

fn base_component_id(id: &str) -> &str {
    id.split('[').next().unwrap_or(id)
}

#[derive(Clone, Copy)]
struct CylFace {
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    t_lo: f64,
    t_hi: f64,
    convex: bool,
    bbox: Aabb,
}

fn cylinder_is_convex(
    body: &Brep,
    face_id: springrep::topo::FaceId,
    origin: Vec3,
    axis: Vec3,
) -> bool {
    if let Some(&(p, n_out)) = measure::face_samples(body, face_id, 1).first() {
        let q = p - origin;
        let radial = q - axis * q.dot(axis);
        if radial.norm() > 1e-12 {
            return n_out.dot(radial) >= 0.0;
        }
    }
    !body.face(face_id).reversed
}

fn extract_cylinders(body: &Brep) -> Vec<CylFace> {
    let mut out = Vec::new();
    for fid in body.face_ids() {
        let face = body.face(fid);
        let Surface::Cylinder(c) = &face.surface else {
            continue;
        };
        if !c.radius.is_finite() || c.radius <= 1e-6 {
            continue;
        }
        let Some(axis) = c.frame.z.unit() else {
            continue;
        };
        let origin = c.frame.origin - axis * c.frame.origin.dot(axis);
        let (t_lo, t_hi) = measure::face_extent(body, fid, axis);
        if !t_lo.is_finite() || !t_hi.is_finite() || t_hi <= t_lo {
            continue;
        }
        let convex = cylinder_is_convex(body, fid, c.frame.origin, axis);
        let bbox = measure::face_bbox(body, fid);
        out.push(CylFace {
            origin,
            axis,
            radius: c.radius,
            t_lo,
            t_hi,
            convex,
            bbox,
        });
    }
    out
}

fn point_to_line_dist(point: Vec3, line_origin: Vec3, line_dir: Vec3) -> f64 {
    let d = point - line_origin;
    (d - line_dir * d.dot(line_dir)).norm()
}

fn aabb_overlap_with_margin(a: &Aabb, b: &Aabb, margin: f64) -> bool {
    a.max.x + margin >= b.min.x
        && b.max.x + margin >= a.min.x
        && a.max.y + margin >= b.min.y
        && b.max.y + margin >= a.min.y
        && a.max.z + margin >= b.min.z
        && b.max.z + margin >= a.min.z
}

/// Returns `Some((perp_dist, axial_overlap_mm, midpoint_on_axis))` when two cylinders
/// have parallel axes (`cross <= AXIS_PARALLEL_RAD`) and perpendicular offset `<= COAXIAL_DIST_MM`.
fn coaxial_metrics(a: &CylFace, b: &CylFace) -> Option<(f64, f64, Vec3)> {
    if a.axis.cross(b.axis).norm() > AXIS_PARALLEL_RAD {
        return None;
    }
    let perp_dist = point_to_line_dist(b.origin, a.origin, a.axis);
    if perp_dist > COAXIAL_DIST_MM {
        return None;
    }
    let (b_lo, b_hi) = if a.axis.dot(b.axis) >= 0.0 {
        (b.t_lo, b.t_hi)
    } else {
        (-b.t_hi, -b.t_lo)
    };
    let ov_lo = a.t_lo.max(b_lo);
    let ov_hi = a.t_hi.min(b_hi);
    let overlap = ov_hi - ov_lo;
    let mid_t = 0.5 * (ov_lo + ov_hi);
    let mid = a.origin + a.axis * mid_t;
    Some((perp_dist, overlap, mid))
}

fn resolve_component_group(id: &str, components: &BTreeSet<String>) -> Result<Vec<String>> {
    if components.contains(id) {
        return Ok(vec![id.to_owned()]);
    }
    let prefix = format!("{id}[");
    let group: Vec<String> = components
        .iter()
        .filter(|k| k.starts_with(&prefix))
        .cloned()
        .collect();
    if group.is_empty() {
        return Err(Error::model(format!("unknown fit component {id}")));
    }
    Ok(group)
}

/// Verify `fit <name> = threaded(fastener, recipient [, pitch: <len>])` geometrically.
///
/// Supports `copies: N` component groups (verifying every placed fastener copy against
/// the recipient). Preserves symbolic/non-cylindrical placeholder assemblies when neither
/// side contains any cylindrical faces, while enforcing coaxial alignment, axial span
/// overlap, opposing shaft/bore sense, compatible radii (`0.5..=1.5`), and plausible
/// thread pitch whenever cylindrical geometry is present.
pub(super) fn verify_threaded(
    name: &str,
    fastener: &str,
    recipient: &str,
    pitch: Option<f64>,
    components: &BTreeSet<String>,
    placed: &BTreeMap<String, Brep>,
) -> Result<()> {
    if let Some(p) = pitch
        && (!p.is_finite() || p <= 0.0)
    {
        return Err(Error::model(format!(
            "fit {name}: threaded pitch must be a positive finite length"
        )));
    }
    let fastener_ids = resolve_component_group(fastener, components)?;
    let recipient_ids = resolve_component_group(recipient, components)?;
    if base_component_id(fastener) == base_component_id(recipient) {
        return Err(Error::model(format!(
            "fit {name} requires distinct components"
        )));
    }

    let fastener_cyls: Vec<(&str, Vec<CylFace>)> = fastener_ids
        .iter()
        .map(|id| {
            let cyls = placed
                .get(id.as_str())
                .map(extract_cylinders)
                .unwrap_or_default();
            (id.as_str(), cyls)
        })
        .collect();
    let recipient_cyls: Vec<(&str, Vec<CylFace>)> = recipient_ids
        .iter()
        .map(|id| {
            let cyls = placed
                .get(id.as_str())
                .map(extract_cylinders)
                .unwrap_or_default();
            (id.as_str(), cyls)
        })
        .collect();

    let any_fastener_cyl = fastener_cyls.iter().any(|(_, c)| !c.is_empty());
    let any_recipient_cyl = recipient_cyls.iter().any(|(_, c)| !c.is_empty());
    if !any_fastener_cyl && !any_recipient_cyl {
        return Ok(());
    }

    let check_side = |primary: &[(&str, Vec<CylFace>)],
                      partner: &[(&str, Vec<CylFace>)],
                      partner_label: &str,
                      any_partner: bool,
                      primary_is_fastener: bool|
     -> Result<()> {
        for (p_id, p_cyls) in primary {
            if p_cyls.is_empty() {
                let msg = if primary_is_fastener {
                    format!(
                        "fit {name}: fastener '{p_id}' has no cylindrical shank/thread feature to engage '{partner_label}'"
                    )
                } else {
                    format!(
                        "fit {name}: recipient '{p_id}' has no cylindrical bore/pilot hole matching fastener '{partner_label}'"
                    )
                };
                return Err(Error::model(msg));
            }
            if !any_partner {
                let msg = if primary_is_fastener {
                    format!(
                        "fit {name}: recipient '{partner_label}' has no cylindrical bore/pilot hole matching fastener '{p_id}'"
                    )
                } else {
                    format!(
                        "fit {name}: fastener '{partner_label}' has no cylindrical shank/thread feature to engage '{p_id}'"
                    )
                };
                return Err(Error::model(msg));
            }

            let mut matched = false;
            let mut best_ratio_mismatch: Option<(f64, f64, f64)> = None;
            let mut best_pitch_mismatch: Option<(f64, f64)> = None;
            let mut best_axial_gap: Option<f64> = None;
            let mut best_perp_dist: Option<f64> = None;
            let mut saw_opposite_sense = false;

            'search: for (_, q_cyls) in partner {
                for fc in p_cyls {
                    for rc in q_cyls {
                        if fc.convex == rc.convex {
                            continue;
                        }
                        saw_opposite_sense = true;
                        if fc.axis.cross(rc.axis).norm() > AXIS_PARALLEL_RAD {
                            continue;
                        }
                        let perp = point_to_line_dist(rc.origin, fc.origin, fc.axis);
                        if best_perp_dist.is_none_or(|d| perp < d) {
                            best_perp_dist = Some(perp);
                        }
                        let Some((_, overlap, _)) = coaxial_metrics(fc, rc) else {
                            continue;
                        };
                        if overlap <= MIN_AXIAL_OVERLAP_MM {
                            let gap = (-overlap).max(0.0);
                            if best_axial_gap.is_none_or(|g| gap < g) {
                                best_axial_gap = Some(gap);
                            }
                            continue;
                        }
                        let (r_shaft, r_bore) = if fc.convex {
                            (fc.radius, rc.radius)
                        } else {
                            (rc.radius, fc.radius)
                        };
                        let ratio = r_shaft / r_bore;
                        if (THREADED_RATIO_MIN..=THREADED_RATIO_MAX).contains(&ratio) {
                            if let Some(p) = pitch {
                                let max_dia = 2.0 * r_shaft.max(r_bore);
                                if p > max_dia + 1e-3 {
                                    if best_pitch_mismatch.is_none_or(|(_, d)| max_dia > d) {
                                        best_pitch_mismatch = Some((p, max_dia));
                                    }
                                    continue;
                                }
                            }
                            matched = true;
                            break 'search;
                        }
                        let err = (ratio - 1.0).abs();
                        if best_ratio_mismatch.is_none_or(|(sr, br, _)| err < (sr / br - 1.0).abs())
                        {
                            best_ratio_mismatch = Some((r_shaft, r_bore, ratio));
                        }
                    }
                }
            }

            if !matched {
                let reason = if let Some((p, max_dia)) = best_pitch_mismatch {
                    format!(
                        "declared pitch ({p:.3} mm) exceeds mating thread diameter (Ø{max_dia:.2} mm)"
                    )
                } else if let Some((r_shaft, r_bore, ratio)) = best_ratio_mismatch {
                    format!(
                        "coaxial cylinders have incompatible diameters (shaft Ø{:.2} mm vs bore Ø{:.2} mm, ratio {:.2}, expected {:.1}..={:.1})",
                        2.0 * r_shaft,
                        2.0 * r_bore,
                        ratio,
                        THREADED_RATIO_MIN,
                        THREADED_RATIO_MAX
                    )
                } else if let Some(gap) = best_axial_gap {
                    format!(
                        "coaxial cylinders have no axial overlap (axial gap {:.3} mm)",
                        gap
                    )
                } else if let Some(perp) = best_perp_dist {
                    format!(
                        "no coaxial cylindrical bore/shank pair (closest parallel axis offset {:.3} mm > {:.2} mm)",
                        perp, COAXIAL_DIST_MM
                    )
                } else if !saw_opposite_sense {
                    "no mating convex shaft and concave bore cylinders found".to_owned()
                } else {
                    "no parallel coaxial cylindrical pair found".to_owned()
                };
                return Err(Error::model(format!(
                    "fit {name}: threaded engagement between '{p_id}' and '{partner_label}' failed: {reason}"
                )));
            }
        }
        Ok(())
    };

    check_side(
        &fastener_cyls,
        &recipient_cyls,
        recipient,
        any_recipient_cyl,
        true,
    )?;
    if recipient_cyls.len() > 1 {
        check_side(
            &recipient_cyls,
            &fastener_cyls,
            fastener,
            any_fastener_cyl,
            false,
        )?;
    }

    Ok(())
}

/// Verify `fit <name> = pressed(a, b [, by: <len>])` geometrically.
///
/// Supports `copies: N` component groups on either side. Enforces coaxial shaft/bore
/// alignment, positive axial overlap, and line-to-line or interference radial engagement
/// (rejecting loose clearance gaps and grossly oversized interferences).
pub(super) fn verify_pressed(
    name: &str,
    a: &str,
    b: &str,
    by: Option<f64>,
    components: &BTreeSet<String>,
    placed: &BTreeMap<String, Brep>,
) -> Result<()> {
    if let Some(delta) = by
        && (!delta.is_finite() || delta <= 0.0)
    {
        return Err(Error::model(format!(
            "fit {name}: pressed interference 'by' must be a positive finite length"
        )));
    }
    let a_ids = resolve_component_group(a, components)?;
    let b_ids = resolve_component_group(b, components)?;
    if base_component_id(a) == base_component_id(b) {
        return Err(Error::model(format!(
            "fit {name} requires distinct components"
        )));
    }

    let a_cyls: Vec<(&str, Vec<CylFace>)> = a_ids
        .iter()
        .map(|id| {
            let cyls = placed
                .get(id.as_str())
                .map(extract_cylinders)
                .unwrap_or_default();
            (id.as_str(), cyls)
        })
        .collect();
    let b_cyls: Vec<(&str, Vec<CylFace>)> = b_ids
        .iter()
        .map(|id| {
            let cyls = placed
                .get(id.as_str())
                .map(extract_cylinders)
                .unwrap_or_default();
            (id.as_str(), cyls)
        })
        .collect();

    let any_a_cyl = a_cyls.iter().any(|(_, c)| !c.is_empty());
    let any_b_cyl = b_cyls.iter().any(|(_, c)| !c.is_empty());
    if !any_a_cyl && !any_b_cyl {
        return Ok(());
    }

    let check_side = |primary_cyls: &[(&str, Vec<CylFace>)],
                      partner_cyls: &[(&str, Vec<CylFace>)],
                      partner_label: &str,
                      any_partner_cyl: bool|
     -> Result<()> {
        for (p_id, p_cyls) in primary_cyls {
            if p_cyls.is_empty() {
                return Err(Error::model(format!(
                    "fit {name}: component '{p_id}' has no cylindrical shaft or bore feature to press-fit with '{partner_label}'"
                )));
            }
            if !any_partner_cyl {
                return Err(Error::model(format!(
                    "fit {name}: component '{partner_label}' has no cylindrical shaft or bore feature matching '{p_id}'"
                )));
            }

            let mut matched = false;
            let mut best_radial_mismatch: Option<(f64, f64)> = None;
            let mut best_by_exceeded: Option<(f64, f64)> = None;
            let mut best_axial_gap: Option<f64> = None;
            let mut best_perp_dist: Option<f64> = None;
            let mut saw_opposite_sense = false;

            'search: for (_, q_cyls) in partner_cyls {
                for pc in p_cyls {
                    for qc in q_cyls {
                        if pc.convex == qc.convex {
                            continue;
                        }
                        saw_opposite_sense = true;
                        if pc.axis.cross(qc.axis).norm() > AXIS_PARALLEL_RAD {
                            continue;
                        }
                        let perp = point_to_line_dist(qc.origin, pc.origin, pc.axis);
                        if best_perp_dist.is_none_or(|d| perp < d) {
                            best_perp_dist = Some(perp);
                        }
                        let Some((_, overlap, _)) = coaxial_metrics(pc, qc) else {
                            continue;
                        };
                        if overlap <= MIN_AXIAL_OVERLAP_MM {
                            let gap = (-overlap).max(0.0);
                            if best_axial_gap.is_none_or(|g| gap < g) {
                                best_axial_gap = Some(gap);
                            }
                            continue;
                        }
                        let (r_shaft, r_bore) = if pc.convex {
                            (pc.radius, qc.radius)
                        } else {
                            (qc.radius, pc.radius)
                        };
                        if let Some(delta) = by
                            && delta >= r_bore
                        {
                            best_by_exceeded = Some((delta, r_bore));
                            continue;
                        }
                        let r_min = r_bore - PRESS_LINE_TOL_MM;
                        let r_max = match by {
                            Some(delta) => r_bore + delta + PRESS_LINE_TOL_MM,
                            None => r_bore * PRESS_RATIO_MAX + PRESS_LINE_TOL_MM,
                        };
                        if r_shaft >= r_min && r_shaft <= r_max {
                            matched = true;
                            break 'search;
                        }
                        let err = (r_shaft - r_bore).abs();
                        if best_radial_mismatch.is_none_or(|(sr, br)| err < (sr - br).abs()) {
                            best_radial_mismatch = Some((r_shaft, r_bore));
                        }
                    }
                }
            }

            if !matched {
                let reason = if let Some((delta, r_bore)) = best_by_exceeded {
                    format!(
                        "declared press interference ({delta:.3} mm) exceeds bore radius ({r_bore:.3} mm)"
                    )
                } else if let Some((r_shaft, r_bore)) = best_radial_mismatch {
                    if r_shaft < r_bore - PRESS_LINE_TOL_MM {
                        format!(
                            "coaxial cylinders have a loose clearance gap instead of a press fit (shaft Ø{:.2} mm vs bore Ø{:.2} mm)",
                            2.0 * r_shaft,
                            2.0 * r_bore
                        )
                    } else {
                        format!(
                            "coaxial cylinders have excessive radial interference (shaft Ø{:.2} mm vs bore Ø{:.2} mm)",
                            2.0 * r_shaft,
                            2.0 * r_bore
                        )
                    }
                } else if let Some(gap) = best_axial_gap {
                    format!(
                        "coaxial cylinders have no axial overlap (axial gap {:.3} mm)",
                        gap
                    )
                } else if let Some(perp) = best_perp_dist {
                    format!(
                        "no coaxial cylindrical shaft/bore pair (closest parallel axis offset {:.3} mm > {:.2} mm)",
                        perp, COAXIAL_DIST_MM
                    )
                } else if !saw_opposite_sense {
                    "no mating convex shaft and concave bore cylinders found".to_owned()
                } else {
                    "no parallel coaxial cylindrical pair found".to_owned()
                };
                return Err(Error::model(format!(
                    "fit {name}: pressed engagement between '{p_id}' and '{partner_label}' failed: {reason}"
                )));
            }
        }
        Ok(())
    };

    check_side(&a_cyls, &b_cyls, b, any_b_cyl)?;
    if b_cyls.len() > 1 {
        check_side(&b_cyls, &a_cyls, a, any_a_cyl)?;
    }

    Ok(())
}

fn component_matches_leaf(comp: &str, leaf: &str) -> bool {
    leaf == comp
        || leaf
            .strip_prefix(comp)
            .is_some_and(|rest| rest.starts_with('[') || rest.starts_with('.'))
}

/// Returns `true` when two placed leaf instances `(leaf_a, leaf_b)` are paired by a
/// declared, verified `fit = threaded(...)` or `fit = pressed(...)` relationship AND
/// actually engage coaxially with opposing cylindrical shaft/bore geometry (preventing
/// unrelated copies or non-mating sub-assembly leaves from skipping collision checks).
pub(super) fn is_fit_exempt_pair(
    leaf_a: &str,
    body_a: &Brep,
    leaf_b: &str,
    body_b: &Brep,
    relationships: &Relationships,
) -> bool {
    let declared = relationships.values().any(|rel| match rel {
        Relationship::Threaded {
            fastener: a,
            recipient: b,
        }
        | Relationship::Pressed { a, b } => {
            (component_matches_leaf(a, leaf_a) && component_matches_leaf(b, leaf_b))
                || (component_matches_leaf(a, leaf_b) && component_matches_leaf(b, leaf_a))
        }
        _ => false,
    });
    if !declared {
        return false;
    }
    let cyls_a = extract_cylinders(body_a);
    let cyls_b = extract_cylinders(body_b);
    if cyls_a.is_empty() && cyls_b.is_empty() {
        return true;
    }
    for ca in &cyls_a {
        for cb in &cyls_b {
            if ca.convex != cb.convex
                && coaxial_metrics(ca, cb).is_some_and(|(_, ov, _)| ov > MIN_AXIAL_OVERLAP_MM)
            {
                return true;
            }
        }
    }
    false
}

/// Run mechanical assembly audit checks (moving-joint radial clearance and coupled
/// gear-mesh engagement/phase clash) and return structured [`AuditWarning`] findings.
pub(super) fn audit_assembly_mechanics(
    mech: &MechAuditData,
    relationships: &Relationships,
) -> Vec<AuditWarning> {
    let mut warnings = Vec::new();
    audit_moving_joint_clearances(mech, relationships, &mut warnings);
    audit_coupled_gear_meshes(mech, &mut warnings);
    warnings
}

fn collect_component_solids<'a>(
    mech: &'a MechAuditData,
    comp_id: &'a str,
) -> Vec<(&'a str, &'a Brep)> {
    if let Some(b) = mech.solids.get(comp_id) {
        return vec![(comp_id, b)];
    }
    let prefix = format!("{comp_id}.");
    mech.solids
        .iter()
        .filter(|(k, _)| k.starts_with(&prefix))
        .map(|(k, b)| (k.as_str(), b))
        .collect()
}

fn audit_moving_joint_clearances(
    mech: &MechAuditData,
    relationships: &Relationships,
    warnings: &mut Vec<AuditWarning>,
) {
    let mut cyl_cache: BTreeMap<&str, Vec<CylFace>> = BTreeMap::new();
    let mut seen_axes: BTreeSet<(String, String, i64, i64, i64)> = BTreeSet::new();

    for joint in &mech.joints {
        if !matches!(joint.kind, "revolute" | "prismatic" | "cylindrical") {
            continue;
        }
        let Some(joint_z) = v(joint.axis_dir).unit() else {
            continue;
        };
        let joint_o = v(joint.axis_origin);
        let child_solids = collect_component_solids(mech, &joint.child_component);
        if child_solids.is_empty() {
            continue;
        }

        let require_on_joint_axis =
            joint.parent_component.is_none() || matches!(joint.kind, "revolute" | "cylindrical");
        let partner_solids: Vec<(&str, &Brep)> = if let Some(ref parent_id) = joint.parent_component
        {
            if parent_id == &joint.child_component {
                continue;
            }
            collect_component_solids(mech, parent_id)
        } else {
            let child_set: BTreeSet<&str> = child_solids.iter().map(|(id, _)| *id).collect();
            mech.solids
                .iter()
                .filter(|(k, _)| !child_set.contains(k.as_str()))
                .map(|(k, b)| (k.as_str(), b))
                .collect()
        };

        for &(child_id, child_brep) in &child_solids {
            let child_cyls = cyl_cache
                .entry(child_id)
                .or_insert_with(|| extract_cylinders(child_brep))
                .clone();
            if child_cyls.is_empty() {
                continue;
            }
            for &(parent_id, parent_brep) in &partner_solids {
                if parent_id == child_id
                    || is_fit_exempt_pair(
                        child_id,
                        child_brep,
                        parent_id,
                        parent_brep,
                        relationships,
                    )
                {
                    continue;
                }
                let parent_cyls = cyl_cache
                    .entry(parent_id)
                    .or_insert_with(|| extract_cylinders(parent_brep))
                    .clone();
                if parent_cyls.is_empty() {
                    continue;
                }

                struct FitCandidate<'a> {
                    delta_r: f64,
                    r_shaft: f64,
                    r_bore: f64,
                    mid: Vec3,
                    shaft_comp: &'a str,
                    bore_comp: &'a str,
                }
                // Collect candidate coaxial mating shaft/bore pairs along axes parallel to joint_z.
                // Group by discretized axis line to avoid duplicate warnings on split cylinders,
                // keeping the tightest realistic mating pair per coaxial axis.
                let mut per_axis: BTreeMap<(i64, i64, i64), FitCandidate<'_>> = BTreeMap::new();

                for pc in &parent_cyls {
                    if pc.axis.cross(joint_z).norm() > AXIS_PARALLEL_RAD {
                        continue;
                    }
                    if require_on_joint_axis
                        && point_to_line_dist(pc.origin, joint_o, joint_z) > COAXIAL_DIST_MM
                    {
                        continue;
                    }
                    for cc in &child_cyls {
                        if pc.convex == cc.convex {
                            continue;
                        }
                        if cc.axis.cross(joint_z).norm() > AXIS_PARALLEL_RAD {
                            continue;
                        }
                        let Some((_, overlap, mid)) = coaxial_metrics(pc, cc) else {
                            continue;
                        };
                        if overlap <= MIN_AXIAL_OVERLAP_MM {
                            continue;
                        }
                        if !aabb_overlap_with_margin(&pc.bbox, &cc.bbox, COAXIAL_DIST_MM) {
                            continue;
                        }
                        let (r_shaft, r_bore, shaft_comp, bore_comp) = if cc.convex {
                            (cc.radius, pc.radius, child_id, parent_id)
                        } else {
                            (pc.radius, cc.radius, parent_id, child_id)
                        };
                        let delta_r = r_bore - r_shaft;
                        // Ignore distant concentric walls (e.g. outer boss vs inner hollow bore).
                        if delta_r < -ZERO_CLEARANCE_TOL_MM && r_shaft > 1.5 * r_bore {
                            continue;
                        }
                        if delta_r > ZERO_CLEARANCE_TOL_MM && r_bore > 1.5 * r_shaft {
                            continue;
                        }
                        let perp_base = mid - joint_z * mid.dot(joint_z);
                        let axis_key = (
                            (perp_base.x * 10.0).round() as i64,
                            (perp_base.y * 10.0).round() as i64,
                            (perp_base.z * 10.0).round() as i64,
                        );
                        let replace = per_axis
                            .get(&axis_key)
                            .is_none_or(|prev| delta_r.abs() < prev.delta_r.abs());
                        if replace {
                            per_axis.insert(
                                axis_key,
                                FitCandidate {
                                    delta_r,
                                    r_shaft,
                                    r_bore,
                                    mid,
                                    shaft_comp,
                                    bore_comp,
                                },
                            );
                        }
                    }
                }

                let mut shared_checked: Option<bool> = None;
                for (
                    axis_key,
                    FitCandidate {
                        delta_r,
                        r_shaft,
                        r_bore,
                        mid,
                        shaft_comp,
                        bore_comp,
                    },
                ) in per_axis
                {
                    let (a_key, b_key) = if parent_id <= child_id {
                        (parent_id.to_owned(), child_id.to_owned())
                    } else {
                        (child_id.to_owned(), parent_id.to_owned())
                    };
                    let dedup_key = (a_key, b_key, axis_key.0, axis_key.1, axis_key.2);
                    if delta_r.abs() <= ZERO_CLEARANCE_TOL_MM {
                        if !seen_axes.insert(dedup_key) {
                            continue;
                        }
                        warnings.push(AuditWarning {
                            code: "zero_clearance_fit".into(),
                            severity: AuditSeverity::Warning,
                            message: format!(
                                "moving {} joint '{}' has zero radial clearance (0.000 mm) between '{}' and '{}' (shaft Ø{:.3} mm in bore Ø{:.3} mm); add 0.02..0.05 mm radial clearance for machined fits or 0.15..0.25 mm for 3D-printed parts",
                                joint.kind,
                                joint.name,
                                shaft_comp,
                                bore_comp,
                                2.0 * r_shaft,
                                2.0 * r_bore
                            ),
                            count: Some(1),
                            measured_mm: Some(clean_zero(delta_r)),
                            threshold_mm: Some(0.02),
                            location_mm: Some(arr(mid).map(clean_zero)),
                            bbox_mm: None,
                            faces: Vec::new(),
                            edges: Vec::new(),
                            feature: Some(joint.name.clone()),
                        });
                    } else if delta_r < -ZERO_CLEARANCE_TOL_MM {
                        let is_shared = *shared_checked.get_or_insert_with(|| {
                            matches!(between(parent_brep, child_brep), Ok(Meeting::Shared(_)))
                        });
                        if !is_shared || !seen_axes.insert(dedup_key) {
                            continue;
                        }
                        warnings.push(AuditWarning {
                            code: "moving_joint_interference".into(),
                            severity: AuditSeverity::Warning,
                            message: format!(
                                "moving {} joint '{}' has {:.3} mm radial interference between '{}' and '{}' (shaft Ø{:.3} mm exceeds bore Ø{:.3} mm); enlarge bore or reduce shaft diameter with positive running clearance",
                                joint.kind,
                                joint.name,
                                -delta_r,
                                shaft_comp,
                                bore_comp,
                                2.0 * r_shaft,
                                2.0 * r_bore
                            ),
                            count: Some(1),
                            measured_mm: Some(clean_zero(delta_r)),
                            threshold_mm: Some(0.0),
                            location_mm: Some(arr(mid).map(clean_zero)),
                            bbox_mm: None,
                            faces: Vec::new(),
                            edges: Vec::new(),
                            feature: Some(joint.name.clone()),
                        });
                    }
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct GearBand {
    r_root: f64,
    r_tip: f64,
    z_lo: f64,
    z_hi: f64,
}

fn extract_gear_bands(
    body: &Brep,
    axis_origin: Vec3,
    axis_dir: Vec3,
    ref_z: Vec3,
) -> Vec<GearBand> {
    let mut lateral_faces: BTreeSet<springrep::topo::FaceId> = BTreeSet::new();
    for fid in body.face_ids() {
        let face = body.face(fid);
        if let Surface::Plane(p) = &face.surface
            && let Some(n) = p.frame.z.unit()
            && n.dot(axis_dir).abs() > 0.95
        {
            continue;
        }
        lateral_faces.insert(fid);
    }
    if lateral_faces.len() < 20 {
        return Vec::new();
    }

    let mut visited: BTreeSet<springrep::topo::FaceId> = BTreeSet::new();
    let mut bands = Vec::new();

    for &start in &lateral_faces {
        if !visited.insert(start) {
            continue;
        }
        let mut queue = VecDeque::from([start]);
        let mut comp = Vec::new();
        while let Some(fid) = queue.pop_front() {
            comp.push(fid);
            for &lp in &body.face(fid).loops {
                for &co in &body.lp(lp).coedges {
                    if let Some(partner) = body.partner(co) {
                        let nb = body.coedge_face(partner);
                        if lateral_faces.contains(&nb) && visited.insert(nb) {
                            queue.push_back(nb);
                        }
                    }
                }
            }
        }
        if comp.len() < 20 {
            continue;
        }
        let mut r_min = f64::INFINITY;
        let mut r_max = 0.0_f64;
        let mut z_lo = f64::INFINITY;
        let mut z_hi = f64::NEG_INFINITY;
        for &fid in &comp {
            let (flo, fhi) = measure::face_extent(body, fid, ref_z);
            if flo.is_finite() && fhi.is_finite() {
                z_lo = z_lo.min(flo);
                z_hi = z_hi.max(fhi);
            }
            for &lp in &body.face(fid).loops {
                for &co in &body.lp(lp).coedges {
                    let e = body.edge(body.coedge(co).edge);
                    for vid in [e.start, e.end] {
                        let p = body.vertex(vid).point;
                        let r = point_to_line_dist(p, axis_origin, axis_dir);
                        if r.is_finite() {
                            r_min = r_min.min(r);
                            r_max = r_max.max(r);
                        }
                    }
                }
            }
        }
        if r_min.is_finite()
            && r_max.is_finite()
            && r_max > 1e-3
            && (r_max - r_min) > 0.01 * r_max
            && z_lo.is_finite()
            && z_hi > z_lo
        {
            bands.push(GearBand {
                r_root: r_min,
                r_tip: r_max,
                z_lo,
                z_hi,
            });
        }
    }

    bands
}

fn rotation_matrix(u: Vec3, theta: f64) -> [[f64; 3]; 3] {
    let (s, c) = theta.sin_cos();
    let t = 1.0 - c;
    let (x, y, z) = (u.x, u.y, u.z);
    [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]
}

fn mat_mul_vec(m: &[[f64; 3]; 3], p: Vec3) -> Vec3 {
    Vec3::new(
        m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z,
        m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z,
        m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z,
    )
}

fn rotate_brep_copy(body: &Brep, origin: Vec3, axis: Vec3, theta: f64) -> Option<Brep> {
    let mut copy = body.clone();
    if theta.abs() <= 1e-12 {
        return Some(copy);
    }
    let m = rotation_matrix(axis, theta);
    let delta = origin - mat_mul_vec(&m, origin);
    copy.transform_similar(m, delta).ok()?;
    Some(copy)
}

fn audit_coupled_gear_meshes(mech: &MechAuditData, warnings: &mut Vec<AuditWarning>) {
    let by_name: BTreeMap<&str, &PlacedJoint> =
        mech.joints.iter().map(|j| (j.name.as_str(), j)).collect();

    for j in &mech.joints {
        if j.kind != "revolute" {
            continue;
        }
        let (Some(driver_name), Some(ratio)) = (j.follows.as_deref(), j.ratio) else {
            continue;
        };
        if !ratio.is_finite() || ratio == 0.0 {
            continue;
        }
        let Some(driver) = by_name.get(driver_name).copied() else {
            continue;
        };
        if !matches!(driver.kind, "revolute" | "cylindrical") {
            continue;
        }
        if driver.child_component == j.child_component {
            continue;
        }
        let (Some(brep1), Some(brep2)) = (
            mech.solids.get(&driver.child_component),
            mech.solids.get(&j.child_component),
        ) else {
            continue;
        };
        let (Some(z1), Some(z2)) = (v(driver.axis_dir).unit(), v(j.axis_dir).unit()) else {
            continue;
        };
        if z1.dot(z2).abs() < 1.0 - 1e-4 {
            continue;
        }
        let o1 = v(driver.axis_origin);
        let o2 = v(j.axis_origin);
        let delta = o2 - o1;
        let perp = delta - z1 * delta.dot(z1);
        let cd = perp.norm();
        if !cd.is_finite() || cd <= 1e-3 {
            continue;
        }
        let perp_dir = perp * (1.0 / cd);

        let bands1 = extract_gear_bands(brep1, o1, z1, z1);
        let bands2 = extract_gear_bands(brep2, o2, z2, z1);
        if bands1.is_empty() || bands2.is_empty() {
            continue;
        }

        // Select best axially overlapping pair of tooth bands (or largest bands if axially disjoint).
        let mut best_pair: Option<(GearBand, GearBand, f64)> = None;
        for &b1 in &bands1 {
            for &b2 in &bands2 {
                let z_ov = b1.z_hi.min(b2.z_hi) - b1.z_lo.max(b2.z_lo);
                let replace = match best_pair {
                    None => true,
                    Some((pb1, pb2, pov)) => {
                        (z_ov > 1e-3 && pov <= 1e-3)
                            || (z_ov > 1e-3 && pov > 1e-3 && z_ov > pov)
                            || (z_ov <= 1e-3
                                && pov <= 1e-3
                                && (b1.r_tip + b2.r_tip) > (pb1.r_tip + pb2.r_tip))
                    }
                };
                if replace {
                    best_pair = Some((b1, b2, z_ov));
                }
            }
        }
        let Some((b1, b2, z_ov)) = best_pair else {
            continue;
        };

        // Skip internal ring gears (where the smaller gear sits wholly inside the larger gear's root).
        if cd + b1.r_tip < b2.r_root || cd + b2.r_tip < b1.r_root {
            continue;
        }

        let z_mid = if z_ov > 0.0 {
            0.5 * (b1.z_lo.max(b2.z_lo) + b1.z_hi.min(b2.z_hi))
        } else {
            0.5 * (0.5 * (b1.z_lo + b1.z_hi) + 0.5 * (b2.z_lo + b2.z_hi))
        };
        let o1_plane = o1 - z1 * o1.dot(z1) + z1 * z_mid;
        let mesh_pt = o1_plane + perp_dir * (cd * b1.r_tip / (b1.r_tip + b2.r_tip));

        if z_ov <= 1e-3 {
            warnings.push(AuditWarning {
                code: "gear_disengaged".into(),
                severity: AuditSeverity::Warning,
                message: format!(
                    "coupled gear pair '{}' / '{}' (joint '{}' follows '{}') has no axial tooth overlap along rotation axis (axial gap {:.3} mm)",
                    driver.child_component,
                    j.child_component,
                    j.name,
                    driver.name,
                    (-z_ov).max(0.0)
                ),
                count: Some(1),
                measured_mm: Some(clean_zero((-z_ov).max(0.0))),
                threshold_mm: Some(0.0),
                location_mm: Some(arr(mesh_pt).map(clean_zero)),
                bbox_mm: None,
                faces: Vec::new(),
                edges: Vec::new(),
                feature: Some(j.name.clone()),
            });
            continue;
        }

        if b1.r_tip + b2.r_tip <= cd + 1e-3 {
            let gap = cd - (b1.r_tip + b2.r_tip);
            warnings.push(AuditWarning {
                code: "gear_disengaged".into(),
                severity: AuditSeverity::Warning,
                message: format!(
                    "coupled gear pair '{}' / '{}' (joint '{}' follows '{}') is radially disengaged: center distance {:.3} mm >= tip radius sum {:.3} mm (r_tip_1={:.3}, r_tip_2={:.3}, gap {:.3} mm)",
                    driver.child_component,
                    j.child_component,
                    j.name,
                    driver.name,
                    cd,
                    b1.r_tip + b2.r_tip,
                    b1.r_tip,
                    b2.r_tip,
                    gap.max(0.0)
                ),
                count: Some(1),
                measured_mm: Some(clean_zero(gap.max(0.0))),
                threshold_mm: Some(0.0),
                location_mm: Some(arr(mesh_pt).map(clean_zero)),
                bbox_mm: None,
                faces: Vec::new(),
                edges: Vec::new(),
                feature: Some(j.name.clone()),
            });
            continue;
        }

        if cd <= b1.r_root + b2.r_root + 1e-3 {
            let penetration = (b1.r_root + b2.r_root) - cd;
            warnings.push(AuditWarning {
                code: "gear_bottomed_out".into(),
                severity: AuditSeverity::Warning,
                message: format!(
                    "coupled gear pair '{}' / '{}' (joint '{}' follows '{}') is bottomed out: center distance {:.3} mm <= root radius sum {:.3} mm (r_root_1={:.3}, r_root_2={:.3})",
                    driver.child_component,
                    j.child_component,
                    j.name,
                    driver.name,
                    cd,
                    b1.r_root + b2.r_root,
                    b1.r_root,
                    b2.r_root
                ),
                count: Some(1),
                measured_mm: Some(clean_zero(penetration.max(0.0))),
                threshold_mm: Some(0.0),
                location_mm: Some(arr(mesh_pt).map(clean_zero)),
                bbox_mm: None,
                faces: Vec::new(),
                edges: Vec::new(),
                feature: Some(j.name.clone()),
            });
            continue;
        }

        // Estimate driver gear tooth pitch angle and test 3 sub-pitch coupled poses (0, 0.25, 0.5).
        let m_est = ((b1.r_tip - b1.r_root) / 2.25).max(1e-3);
        let r_pitch_est = (b1.r_tip - m_est).max(b1.r_root);
        let z1_est = (2.0 * r_pitch_est / m_est).round().clamp(6.0, 128.0);
        let pitch_step1 = TAU / z1_est;

        for frac in [0.0_f64, 0.25, 0.5] {
            let dtheta1 = frac * pitch_step1;
            let dtheta2 = ratio * dtheta1;
            let meeting = if frac == 0.0 {
                between(brep1, brep2)
            } else {
                let (Some(rot1), Some(rot2)) = (
                    rotate_brep_copy(brep1, o1, z1, dtheta1),
                    rotate_brep_copy(brep2, o2, z2, dtheta2),
                ) else {
                    continue;
                };
                between(&rot1, &rot2)
            };
            if matches!(meeting, Ok(Meeting::Shared(_))) {
                warnings.push(AuditWarning {
                    code: "gear_tooth_clash".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "coupled gear pair '{}' / '{}' (joint '{}' follows '{}' with ratio {:.4}) has tooth interference at {:+.2}° driver offset (cd={:.3} mm); check tooth phase alignment (e.g. turn: 180 deg / z2), center distance, or follower ratio sign",
                        driver.child_component,
                        j.child_component,
                        j.name,
                        driver.name,
                        ratio,
                        dtheta1.to_degrees(),
                        cd
                    ),
                    count: Some(1),
                    measured_mm: Some(clean_zero(cd)),
                    threshold_mm: None,
                    location_mm: Some(arr(mesh_pt).map(clean_zero)),
                    bbox_mm: None,
                    faces: Vec::new(),
                    edges: Vec::new(),
                    feature: Some(j.name.clone()),
                });
                break;
            }
        }
    }
}
