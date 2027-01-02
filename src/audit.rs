//! Post-build geometric quality audit and wall-thickness measurement.
//!
//! Surfaces non-fatal warnings about thin walls, suspect/tiny fillets, sliver
//! faces, vanished finishes, disconnected solids, and B-rep/mesh topology gaps
//! even when a build or STEP import succeeds.

use crate::Model;
use crate::ir::Operation;
use springrep::{
    boolean, check, distance,
    geom::Surface,
    math::{Aabb, Vec3},
    measure, mesh, overlap,
    topo::{Brep, EdgeId, FaceId, ShellId, SolidId, VertexId},
};
use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};

/// Thresholds controlling geometric and manufacturability warnings in [`audit_brep`].
#[derive(Debug, Clone, PartialEq)]
pub struct AuditOptions {
    /// Minimum acceptable wall thickness in mm (values `<= 0` disable thin-wall warnings).
    pub min_wall_mm: f64,
    /// Minimum acceptable fillet/blend radius in mm (values `<= 0` disable tiny-fillet warnings).
    pub min_fillet_mm: f64,
    /// Maximum expected disconnected solids before warning (`Some(1)` by default; `None` disables,
    /// e.g., for multi-component assemblies).
    pub max_solids: Option<usize>,
    /// Check multi-solid models for volumetric interpenetration (clashing solid pairs).
    /// Enabled by default in [`AuditOptions::for_assembly`], disabled in [`AuditOptions::default`].
    pub check_interpenetration: bool,
}

impl Default for AuditOptions {
    fn default() -> Self {
        Self {
            min_wall_mm: 0.8,
            min_fillet_mm: 0.15,
            max_solids: Some(1),
            check_interpenetration: false,
        }
    }
}

impl AuditOptions {
    /// Default thresholds tuned for multi-solid assemblies (`max_solids: None`,
    /// `check_interpenetration: true`).
    pub fn for_assembly() -> Self {
        Self {
            max_solids: None,
            check_interpenetration: true,
            ..Self::default()
        }
    }
}

/// Severity of an [`AuditWarning`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuditSeverity {
    Error,
    Warning,
}

impl AuditSeverity {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
        }
    }
}

/// A single geometric or DFM finding produced by [`audit_brep`].
#[derive(Debug, Clone, PartialEq)]
pub struct AuditWarning {
    pub code: String,
    pub severity: AuditSeverity,
    pub message: String,
    pub count: Option<usize>,
    pub measured_mm: Option<f64>,
    pub threshold_mm: Option<f64>,
    pub location_mm: Option<[f64; 3]>,
    pub bbox_mm: Option<[[f64; 3]; 2]>,
    pub faces: Vec<usize>,
    pub edges: Vec<usize>,
    pub feature: Option<String>,
}

/// Thinnest solid wall measured between two opposing boundary faces.
#[derive(Debug, Clone, PartialEq)]
pub struct WallMeasurement {
    pub min_thickness_mm: f64,
    pub points_mm: [[f64; 3]; 2],
    pub faces: [usize; 2],
    pub method: &'static str,
    /// 0-based solid index in [`TopologySummary::per_solid`] owning this wall.
    pub solid: Option<usize>,
    /// Optional name of the owning solid (e.g. assembly instance path or STEP product name).
    pub solid_name: Option<String>,
}

/// Euler-Poincaré topology summary for one B-rep solid.
#[derive(Debug, Clone, PartialEq)]
pub struct SolidTopology {
    /// Optional solid/component name (e.g. `.asm` instance path or STEP product/occurrence name).
    pub name: Option<String>,
    /// Topological genus (handle / through-tunnel count across closed shells of this solid).
    pub genus: usize,
    /// Number of internal cavity shells belonging to this solid.
    pub voids: usize,
    /// Number of faces belonging to this solid.
    pub faces: usize,
    /// Exact solid volume in mm³.
    pub volume_mm3: f64,
    /// World-space minimum bounding box corner in mm.
    pub bbox_min_mm: [f64; 3],
    /// World-space maximum bounding box corner in mm.
    pub bbox_max_mm: [f64; 3],
}

/// Euler-Poincaré topology summary for a B-rep body (one or more solids).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TopologySummary {
    pub solids: usize,
    /// Total shells across all solids (`solids + voids` for closed solids; orphan shell count if `solids == 0`).
    pub shells: usize,
    /// Total handle / through-tunnel count across all solids.
    pub genus: usize,
    /// Total internal cavity shells across all solids.
    pub voids: usize,
    pub per_solid: Vec<SolidTopology>,
}

impl TopologySummary {
    /// Compact one-line summary for human CLI output.
    pub fn format_short(&self) -> String {
        format!(
            "{} solid{}, genus {}, {} void{}",
            self.solids,
            if self.solids == 1 { "" } else { "s" },
            self.genus,
            self.voids,
            if self.voids == 1 { "" } else { "s" },
        )
    }
}

/// Structured audit report for a compiled Partdown design or loaded STEP file.
#[derive(Debug, Clone, PartialEq)]
pub struct AuditReport {
    /// True iff no warnings or errors were reported.
    pub passed: bool,
    /// True iff B-rep validity, self-crossing, and watertight manifold mesh checks all pass and `solids > 0`.
    pub solid_valid: bool,
    pub solids: usize,
    pub faces: usize,
    pub topology: TopologySummary,
    pub min_wall: Option<WallMeasurement>,
    /// Minimum inter-solid clearance in mm across all unordered pairs of distinct outer solids.
    /// `None` when `solids < 2`; `Some(0.0)` when any pair touches or interferes.
    pub inter_solid_min_clearance_mm: Option<f64>,
    /// Number of unordered solid pairs touching (`0 <= clearance <= 1e-4 mm`, no volumetric overlap > 1e-6 mm³).
    pub touching_pairs: usize,
    /// Number of unordered solid pairs with volumetric interpenetration (`> 1e-6 mm³`).
    pub interfering_pairs: usize,
    pub warnings: Vec<AuditWarning>,
}

impl AuditReport {
    /// Returns true if any finding has [`AuditSeverity::Error`].
    pub fn has_errors(&self) -> bool {
        self.warnings
            .iter()
            .any(|w| w.severity == AuditSeverity::Error)
    }
}

#[derive(Clone, Copy)]
struct Tri {
    v0: Vec3,
    e1: Vec3,
    e2: Vec3,
    normal: Vec3,
    face_idx: usize,
}

struct FaceMeshGroup {
    bb_min: Vec3,
    bb_max: Vec3,
    tris: Vec<Tri>,
}

fn explicit_periodic_rectangle(brep: &Brep, fid: FaceId) -> bool {
    let face = brep.face(fid);
    let [lp] = face.loops.as_slice() else {
        return false;
    };
    let [a, b, c, d] = brep.lp(*lp).coedges.as_slice() else {
        return false;
    };
    let (a, b, c, d) = (
        brep.coedge(*a),
        brep.coedge(*b),
        brep.coedge(*c),
        brep.coedge(*d),
    );
    if a.edge == b.edge
        || a.edge != c.edge
        || b.edge != d.edge
        || a.reversed == c.reversed
        || b.reversed == d.reversed
    {
        return false;
    }
    let (x, y) = (brep.edge(a.edge), brep.edge(b.edge));
    !x.is_degenerate()
        && !y.is_degenerate()
        && x.start == x.end
        && y.start == y.end
        && x.start == y.start
}

fn shell_genus_brep(brep: &Brep, shell_id: ShellId) -> Option<usize> {
    let shell = brep.shell(shell_id);
    if shell.faces.is_empty() {
        return Some(0);
    }
    let mut edge_verts: BTreeSet<VertexId> = BTreeSet::new();
    let mut vloop_verts: BTreeMap<VertexId, usize> = BTreeMap::new();
    let mut edge_uses: BTreeMap<EdgeId, usize> = BTreeMap::new();
    let mut face_chi_sum: isize = 0;
    for &fid in &shell.faces {
        let face = brep.face(fid);
        if face.loops.is_empty() {
            match &face.surface {
                Surface::Sphere(_) => face_chi_sum += 2,
                Surface::Torus(_) => {}
                _ => return None,
            }
            continue;
        }
        // A fully cut-open periodic rectangle with two explicit paired
        // seam edges is an ordinary disk cell in the Euler characteristic.
        // Other doubly periodic trimmed faces can have intrinsic genus;
        // retain their manifold mesh fallback.
        if face.surface.u_period().is_some()
            && face.surface.v_period().is_some()
            && !explicit_periodic_rectangle(brep, fid)
        {
            return None;
        }
        // A genus-0 punctured disk with `b = face.loops.len()` boundary loops has chi = 2 - b.
        face_chi_sum += 2 - face.loops.len() as isize;
        for &lp_id in &face.loops {
            let lp = brep.lp(lp_id);
            if brep.is_vertex_loop(lp_id) {
                let mut seen_in_loop = BTreeSet::new();
                for &co_id in &lp.coedges {
                    let e = brep.edge(brep.coedge(co_id).edge);
                    if seen_in_loop.insert(e.start) {
                        *vloop_verts.entry(e.start).or_insert(0) += 1;
                    }
                }
                continue;
            }
            for &co_id in &lp.coedges {
                let co = brep.coedge(co_id);
                let e = brep.edge(co.edge);
                if e.is_degenerate() {
                    edge_verts.insert(e.start);
                } else {
                    *edge_uses.entry(co.edge).or_insert(0) += 1;
                    edge_verts.insert(e.start);
                    edge_verts.insert(e.end);
                }
            }
        }
    }
    // Every non-degenerate edge in a closed 2-manifold shell must have exactly 2 uses.
    if edge_uses.values().any(|&c| c != 2) {
        return None;
    }
    // A vertex loop whose vertex is shared with another edge or another vertex loop
    // represents a pinch/touch rather than an isolated pole; defer to mesh fallback.
    if vloop_verts
        .iter()
        .any(|(vid, &cnt)| cnt > 1 || edge_verts.contains(vid))
    {
        return None;
    }
    let total_verts = edge_verts.len() + vloop_verts.len();
    let chi = total_verts as isize - edge_uses.len() as isize + face_chi_sum;
    if chi <= 2 && (2 - chi) % 2 == 0 {
        Some(((2 - chi) / 2) as usize)
    } else {
        None
    }
}

fn shell_genus_mesh(brep: &Brep, shell_id: ShellId, cached_mesh: Option<&mesh::Mesh>) -> usize {
    let shell_faces: BTreeSet<FaceId> = brep.shell(shell_id).faces.iter().copied().collect();
    if shell_faces.is_empty() {
        return 0;
    }
    let owned_mesh;
    let m = if let Some(cm) = cached_mesh {
        cm
    } else {
        let bb = measure::bbox(brep);
        let diag = bb.diagonal().max(1.0);
        let opts = mesh::MeshOptions::new((diag / 400.0).max(1e-4), 0.35);
        let faces: Vec<_> = shell_faces.iter().copied().collect();
        match tessellate_complete_faces(brep, &faces, opts) {
            Ok(tm) => {
                owned_mesh = tm;
                &owned_mesh
            }
            Err(_) => return 0,
        }
    };
    let weld_eps = springrep::tol::LINEAR.max(1e-6);
    let weld_eps2 = weld_eps * weld_eps;
    const MAX_CELL_COORD: f64 = 1e15;
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut welded_pos: Vec<Vec3> = Vec::new();
    let mut raw_to_welded: HashMap<u32, usize> = HashMap::new();
    let mut weld_index = |raw: u32| -> Option<usize> {
        if let Some(&id) = raw_to_welded.get(&raw) {
            return Some(id);
        }
        let p = *m.positions.get(raw as usize)?;
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        let fx = (p.x / weld_eps).floor();
        let fy = (p.y / weld_eps).floor();
        let fz = (p.z / weld_eps).floor();
        if fx.abs() > MAX_CELL_COORD || fy.abs() > MAX_CELL_COORD || fz.abs() > MAX_CELL_COORD {
            let id = welded_pos.len();
            welded_pos.push(p);
            raw_to_welded.insert(raw, id);
            return Some(id);
        }
        let (cx, cy, cz) = (fx as i64, fy as i64, fz as i64);
        let mut best: Option<(f64, usize)> = None;
        for dx in -1_i64..=1 {
            for dy in -1_i64..=1 {
                for dz in -1_i64..=1 {
                    let (Some(nx), Some(ny), Some(nz)) =
                        (cx.checked_add(dx), cy.checked_add(dy), cz.checked_add(dz))
                    else {
                        continue;
                    };
                    if let Some(bucket) = grid.get(&(nx, ny, nz)) {
                        for &cand in bucket {
                            let d = welded_pos[cand] - p;
                            let d2 = d.dot(d);
                            if d2 <= weld_eps2 && best.is_none_or(|(bd2, _)| d2 < bd2) {
                                best = Some((d2, cand));
                            }
                        }
                    }
                }
            }
        }
        if let Some((_, cand)) = best {
            raw_to_welded.insert(raw, cand);
            return Some(cand);
        }
        let id = welded_pos.len();
        welded_pos.push(p);
        grid.entry((cx, cy, cz)).or_default().push(id);
        raw_to_welded.insert(raw, id);
        Some(id)
    };

    let mut clean_tris: Vec<[usize; 3]> = Vec::new();
    let mut edge_counts: HashMap<(usize, usize), usize> = HashMap::new();
    let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut vert_tris: HashMap<usize, Vec<usize>> = HashMap::new();

    for &(fid, ref range) in &m.faces {
        if !shell_faces.contains(&fid) {
            continue;
        }
        for tri in &m.triangles[range.clone()] {
            let (Some(a), Some(b), Some(c)) =
                (weld_index(tri[0]), weld_index(tri[1]), weld_index(tri[2]))
            else {
                continue;
            };
            if a == b || b == c || c == a {
                continue;
            }
            let tid = clean_tris.len();
            clean_tris.push([a, b, c]);
            for v in [a, b, c] {
                vert_tris.entry(v).or_default().push(tid);
            }
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let key = if u < v { (u, v) } else { (v, u) };
                *edge_counts.entry(key).or_insert(0) += 1;
                adj.entry(u).or_default().push(v);
                adj.entry(v).or_default().push(u);
            }
        }
    }
    if clean_tris.is_empty() || edge_counts.values().any(|&c| c != 2) {
        return 0;
    }
    // Reject non-manifold vertices whose incident triangles split into > 1 edge-adjacent fan.
    for (&v, tids) in &vert_tris {
        if tids.len() <= 1 {
            continue;
        }
        let mut fan_visited = vec![false; tids.len()];
        let mut queue = VecDeque::new();
        fan_visited[0] = true;
        queue.push_back(0usize);
        let mut seen = 1usize;
        while let Some(cur) = queue.pop_front() {
            let tc = clean_tris[tids[cur]];
            let other_c: Vec<usize> = tc.into_iter().filter(|&x| x != v).collect();
            for (ni, &ntid) in tids.iter().enumerate() {
                if fan_visited[ni] {
                    continue;
                }
                let tn = clean_tris[ntid];
                if other_c.iter().any(|&oc| tn.contains(&oc)) {
                    fan_visited[ni] = true;
                    seen += 1;
                    queue.push_back(ni);
                }
            }
        }
        if seen < tids.len() {
            return 0;
        }
    }
    // Count connected components `C` over vertices actually referenced by clean triangles.
    let mut visited: BTreeSet<usize> = BTreeSet::new();
    let mut components = 0usize;
    for &start in vert_tris.keys() {
        if !visited.insert(start) {
            continue;
        }
        components += 1;
        let mut q = VecDeque::new();
        q.push_back(start);
        while let Some(u) = q.pop_front() {
            if let Some(nbrs) = adj.get(&u) {
                for &w in nbrs {
                    if visited.insert(w) {
                        q.push_back(w);
                    }
                }
            }
        }
    }
    let chi = vert_tris.len() as isize - edge_counts.len() as isize + clean_tris.len() as isize;
    let two_c = 2 * components as isize;
    if chi <= two_c && (two_c - chi) % 2 == 0 {
        ((two_c - chi) / 2) as usize
    } else {
        0
    }
}

/// Count exterior solid bodies in `brep`.
///
/// In `springrep`, each `topo::Solid` stores its `solid.outer` exterior boundary
/// shells first and any interior cavity (void) shells after them (`solid.shells[solid.outer..]`).
/// When two pieces touch along a shared edge or vertex, `springrep` stores both exterior
/// shells in a single `Solid` with `solid.outer == 2` and zero voids; summing
/// `solid.outer.min(solid.shells.len())` across all solids counts the true exterior bodies
/// without misclassifying exterior shells as voids.
pub(crate) fn outer_solid_count(brep: &Brep) -> usize {
    brep.solid_ids()
        .map(|sid| {
            let solid = brep.solid(sid);
            solid.outer.min(solid.shells.len())
        })
        .sum()
}

fn shell_bbox_pair(brep: &Brep, shell_id: ShellId) -> Option<[[f64; 3]; 2]> {
    let mut bb = None;
    for &fid in &brep.shell(shell_id).faces {
        merge_bbox(&mut bb, &measure::face_bbox(brep, fid));
    }
    bb
}

fn bbox_contains_pair(outer: [[f64; 3]; 2], inner: [[f64; 3]; 2]) -> bool {
    const EPS: f64 = 1e-5;
    (0..3).all(|i| outer[0][i] <= inner[0][i] + EPS && outer[1][i] + EPS >= inner[1][i])
}

fn bbox_volume_pair(bb: [[f64; 3]; 2]) -> f64 {
    let dx = (bb[1][0] - bb[0][0]).max(0.0);
    let dy = (bb[1][1] - bb[0][1]).max(0.0);
    let dz = (bb[1][2] - bb[0][2]).max(0.0);
    dx * dy * dz
}

struct OuterSolid {
    solid_id: SolidId,
    /// `shells[0]` is the exterior boundary shell; `shells[1..]` are its hosted void shells.
    shells: Vec<ShellId>,
    /// All faces belonging to this outer solid (outer + hosted voids), in the exact face order
    /// produced by `solids_of` / `outer_parts`.
    faces: Vec<FaceId>,
    volume_mm3: f64,
    bbox_min_mm: [f64; 3],
    bbox_max_mm: [f64; 3],
    /// Single-solid `Brep` when already extracted via `boolean::outer_parts` (`n_outer > 1`).
    extracted: Option<Brep>,
}

fn shell_unsigned_volume(brep: &Brep, shell_id: ShellId, apex: Vec3) -> f64 {
    let sum: f64 = brep
        .shell(shell_id)
        .faces
        .iter()
        .map(|&fid| measure::face_volume(brep, fid, apex))
        .filter(|v| v.is_finite())
        .sum();
    sum.abs()
}

fn partition_outer_solids(brep: &Brep) -> Vec<OuterSolid> {
    let raw_solids = brep.solid_ids().count();
    let mut out = Vec::new();
    for sid in brep.solid_ids() {
        let solid = brep.solid(sid);
        let n_outer = solid.outer.min(solid.shells.len());
        let (outer_shells, void_shells) = solid.shells.split_at(n_outer);
        if n_outer == 1 {
            let shells = solid.shells.clone();
            let faces: Vec<FaceId> = shells
                .iter()
                .flat_map(|&sh_id| brep.shell(sh_id).faces.iter().copied())
                .collect();
            let (volume_mm3, bbox_min_mm, bbox_max_mm, extracted) = if raw_solids == 1 {
                let mp = measure::mass_properties(brep);
                let vol = if mp.volume.is_finite() {
                    clean_zero(mp.volume)
                } else {
                    0.0
                };
                let bb = measure::bbox(brep);
                let (lo, hi) = bbox_pair(&bb).map_or(([0.0; 3], [0.0; 3]), |[lo, hi]| (lo, hi));
                (vol, lo, hi, None)
            } else {
                let part_brep = boolean::solids_of(brep, &[sid]);
                let mp = measure::mass_properties(&part_brep);
                let vol = if mp.volume.is_finite() {
                    clean_zero(mp.volume)
                } else {
                    0.0
                };
                let bb = measure::bbox(&part_brep);
                let (lo, hi) = bbox_pair(&bb).map_or(([0.0; 3], [0.0; 3]), |[lo, hi]| (lo, hi));
                (vol, lo, hi, Some(part_brep))
            };
            out.push(OuterSolid {
                solid_id: sid,
                shells,
                faces,
                volume_mm3,
                bbox_min_mm,
                bbox_max_mm,
                extracted,
            });
        } else if n_outer > 1 {
            if let Ok(parts) = boolean::outer_parts(brep, sid)
                && parts.len() == n_outer
            {
                for (part_idx, (part_brep, orig_faces)) in parts.into_iter().enumerate() {
                    let mut shells = vec![outer_shells[part_idx]];
                    if !void_shells.is_empty() {
                        let orig_set: BTreeSet<FaceId> = orig_faces.iter().copied().collect();
                        for &v_sh in void_shells {
                            if brep
                                .shell(v_sh)
                                .faces
                                .first()
                                .is_some_and(|fid| orig_set.contains(fid))
                            {
                                shells.push(v_sh);
                            }
                        }
                    }
                    let mp = measure::mass_properties(&part_brep);
                    let vol = if mp.volume.is_finite() {
                        clean_zero(mp.volume)
                    } else {
                        0.0
                    };
                    let bb = measure::bbox(&part_brep);
                    let (lo, hi) = bbox_pair(&bb).map_or(([0.0; 3], [0.0; 3]), |[lo, hi]| (lo, hi));
                    out.push(OuterSolid {
                        solid_id: sid,
                        shells,
                        faces: orig_faces,
                        volume_mm3: vol,
                        bbox_min_mm: lo,
                        bbox_max_mm: hi,
                        extracted: Some(part_brep),
                    });
                }
                continue;
            }
            // Fallback if `outer_parts` cannot place a void shell: group voids by tightest outer AABB.
            let outer_bbs: Vec<Option<[[f64; 3]; 2]>> = outer_shells
                .iter()
                .map(|&sh_id| shell_bbox_pair(brep, sh_id))
                .collect();
            let mut shell_groups: Vec<Vec<ShellId>> =
                outer_shells.iter().map(|&sh_id| vec![sh_id]).collect();
            for &v_sh in void_shells {
                let v_bb = shell_bbox_pair(brep, v_sh);
                let host = v_bb
                    .and_then(|vbb| {
                        outer_bbs
                            .iter()
                            .enumerate()
                            .filter_map(|(k, obb)| {
                                let obb = (*obb)?;
                                bbox_contains_pair(obb, vbb).then_some((k, bbox_volume_pair(obb)))
                            })
                            .min_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)))
                            .map(|(k, _)| k)
                    })
                    .unwrap_or(0);
                shell_groups[host].push(v_sh);
            }
            for (k, shells) in shell_groups.into_iter().enumerate() {
                let faces: Vec<FaceId> = shells
                    .iter()
                    .flat_map(|&sh_id| brep.shell(sh_id).faces.iter().copied())
                    .collect();
                let (lo, hi) = outer_bbs[k].map_or(([0.0; 3], [0.0; 3]), |[lo, hi]| (lo, hi));
                let apex = Vec3::new(
                    0.5 * (lo[0] + hi[0]),
                    0.5 * (lo[1] + hi[1]),
                    0.5 * (lo[2] + hi[2]),
                );
                let outer_vol = shell_unsigned_volume(brep, shells[0], apex);
                let void_vol: f64 = shells[1..]
                    .iter()
                    .map(|&v_sh| shell_unsigned_volume(brep, v_sh, apex))
                    .sum();
                let vol = clean_zero((outer_vol - void_vol).max(0.0));
                out.push(OuterSolid {
                    solid_id: sid,
                    shells,
                    faces,
                    volume_mm3: vol,
                    bbox_min_mm: lo,
                    bbox_max_mm: hi,
                    extracted: None,
                });
            }
        }
    }
    out
}

/// Compute exact Euler-Poincaré topology (`genus`, `voids`, `shells`, `per_solid`) for a B-rep.
pub fn topology_of(brep: &Brep) -> TopologySummary {
    topology_of_named(brep, None)
}

pub(crate) fn topology_of_named(
    brep: &Brep,
    solid_names: Option<&[Option<String>]>,
) -> TopologySummary {
    let outer_solids = partition_outer_solids(brep);
    topology_from_outer_solids(brep, &outer_solids, None, solid_names)
}

fn topology_from_outer_solids(
    brep: &Brep,
    outer_solids: &[OuterSolid],
    cached_mesh: Option<&mesh::Mesh>,
    solid_names: Option<&[Option<String>]>,
) -> TopologySummary {
    let shell_genus = |sh_id: ShellId| {
        shell_genus_brep(brep, sh_id).unwrap_or_else(|| shell_genus_mesh(brep, sh_id, cached_mesh))
    };

    let mut per_solid = Vec::with_capacity(outer_solids.len());
    let mut total_genus = 0usize;
    let mut total_voids = 0usize;
    let mut total_shells = 0usize;
    let mut has_solids = false;

    for sid in brep.solid_ids() {
        has_solids = true;
        let solid = brep.solid(sid);
        let n_outer = solid.outer.min(solid.shells.len());
        total_shells += solid.shells.len();
        if n_outer == 0 {
            total_voids += solid.shells.len();
            for &v_sh in &solid.shells {
                total_genus += shell_genus(v_sh);
            }
        }
    }
    for (idx, os) in outer_solids.iter().enumerate() {
        let mut solid_genus = 0usize;
        for &sh_id in &os.shells {
            solid_genus += shell_genus(sh_id);
        }
        let voids = os.shells.len().saturating_sub(1);
        total_genus += solid_genus;
        total_voids += voids;
        let name = solid_names
            .and_then(|names| names.get(idx))
            .cloned()
            .flatten();
        per_solid.push(SolidTopology {
            name,
            genus: solid_genus,
            voids,
            faces: os.faces.len(),
            volume_mm3: os.volume_mm3,
            bbox_min_mm: os.bbox_min_mm,
            bbox_max_mm: os.bbox_max_mm,
        });
    }
    if !has_solids {
        total_shells = brep.shell_ids().count();
    }
    TopologySummary {
        solids: per_solid.len(),
        shells: total_shells,
        genus: total_genus,
        voids: total_voids,
        per_solid,
    }
}

/// Check whether a trimmed face on a degenerate/spindle torus (`minor >= major`) actually
/// crosses or collapses onto the spindle self-intersection (`major + minor * cos(v) == 0`),
/// or has invalid/zero-area UV bounds. Valid outer- or inner-sheet corner blends return `false`.
fn torus_patch_is_self_intersecting(
    brep: &Brep,
    fid: FaceId,
    t: &springrep::geom::Torus,
    area: f64,
) -> bool {
    if !area.is_finite() || area <= 1e-12 {
        return true;
    }
    let (lo, hi) = measure::face_uv_bounds(brep, fid);
    if !(lo.x.is_finite()
        && lo.y.is_finite()
        && hi.x.is_finite()
        && hi.y.is_finite()
        && hi.x > lo.x + 1e-12
        && hi.y > lo.y + 1e-12)
    {
        return true;
    }
    // Spherical limit (`major ≈ 0`): smooth spherical corner patch as long as UV/area are valid.
    if t.major <= 1e-9 {
        return false;
    }
    let pi = std::f64::consts::PI;
    // Horn torus (`minor ≈ major`): pinch singularity occurs at odd multiples of PI (`r(v) == 0`).
    if (t.minor - t.major).abs() <= 1e-9 {
        let k_start = ((lo.y + 1e-5) / pi - 1.0) * 0.5;
        let k = k_start.ceil() as i64;
        let v_pinch = (2 * k + 1) as f64 * pi;
        return v_pinch > lo.y + 1e-5 && v_pinch < hi.y - 1e-5;
    }
    // Spindle torus (`minor > major`): evaluate exact extrema of `r(v) = major + minor * cos(v)`
    // over `[lo.y, hi.y]` (at endpoints and every stationary point `k * PI` inside `(lo.y, hi.y)`).
    let mut r_min = f64::INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    let mut consider = |v: f64| {
        let r = t.major + t.minor * v.cos();
        r_min = r_min.min(r);
        r_max = r_max.max(r);
    };
    consider(lo.y);
    consider(hi.y);
    let k_lo = (lo.y / pi).floor() as i64;
    let k_hi = (hi.y / pi).ceil() as i64;
    for k in k_lo..=k_hi {
        let vk = k as f64 * pi;
        if vk > lo.y && vk < hi.y {
            consider(vk);
        }
    }
    (r_min < -1e-5 && r_max > 1e-5) || (r_max <= 1e-5 && r_min >= -1e-5)
}

fn clean_zero(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v }
}

fn arr_clean(v: Vec3) -> [f64; 3] {
    [clean_zero(v.x), clean_zero(v.y), clean_zero(v.z)]
}

fn bbox_center(bb: &Aabb) -> [f64; 3] {
    arr_clean((bb.min + bb.max) * 0.5)
}

fn bbox_pair(bb: &Aabb) -> Option<[[f64; 3]; 2]> {
    let lo = arr_clean(bb.min);
    let hi = arr_clean(bb.max);
    (lo.iter().all(|v| v.is_finite()) && hi.iter().all(|v| v.is_finite())).then_some([lo, hi])
}

fn expand_bbox(slot: &mut Option<[[f64; 3]; 2]>, p: Vec3) {
    if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
        return;
    }
    let a = arr_clean(p);
    match slot {
        Some([lo, hi]) => {
            for k in 0..3 {
                lo[k] = lo[k].min(a[k]);
                hi[k] = hi[k].max(a[k]);
            }
        }
        None => *slot = Some([a, a]),
    }
}

fn merge_bbox(slot: &mut Option<[[f64; 3]; 2]>, bb: &Aabb) {
    expand_bbox(slot, bb.min);
    expand_bbox(slot, bb.max);
}

fn face_mesh_groups_from_mesh(
    m: &mesh::Mesh,
    face_index: &BTreeMap<FaceId, usize>,
) -> Vec<FaceMeshGroup> {
    let mut groups = Vec::with_capacity(m.faces.len());
    for (fid, range) in &m.faces {
        let Some(&fidx) = face_index.get(fid) else {
            continue;
        };
        let mut bb_min = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut bb_max = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut tris = Vec::with_capacity(range.len());
        for &[i0, i1, i2] in &m.triangles[range.clone()] {
            let v0 = m.positions[i0 as usize];
            let v1 = m.positions[i1 as usize];
            let v2 = m.positions[i2 as usize];
            let e1 = v1 - v0;
            let e2 = v2 - v0;
            let Some(normal) = e1.cross(e2).unit() else {
                continue;
            };
            for v in [v0, v1, v2] {
                bb_min = Vec3::new(bb_min.x.min(v.x), bb_min.y.min(v.y), bb_min.z.min(v.z));
                bb_max = Vec3::new(bb_max.x.max(v.x), bb_max.y.max(v.y), bb_max.z.max(v.z));
            }
            tris.push(Tri {
                v0,
                e1,
                e2,
                normal,
                face_idx: fidx,
            });
        }
        if !tris.is_empty() {
            groups.push(FaceMeshGroup {
                bb_min,
                bb_max,
                tris,
            });
        }
    }
    groups
}

fn build_face_mesh_groups(brep: &Brep, face_index: &BTreeMap<FaceId, usize>) -> Vec<FaceMeshGroup> {
    let diag = measure::bbox(brep).diagonal();
    let tol = (diag * 1e-3).clamp(0.02, 0.25);
    let built = mesh::tessellate(brep, &mesh::MeshOptions::within(tol))
        .or_else(|_| mesh::tessellate(brep, &mesh::MeshOptions::within((tol * 4.0).max(0.25))));
    let Ok(m) = built else {
        return Vec::new();
    };
    face_mesh_groups_from_mesh(&m, face_index)
}

fn ray_hits_aabb(origin: Vec3, dir: Vec3, bb_min: Vec3, bb_max: Vec3, max_t: f64) -> bool {
    let mut tmin = 0.0_f64;
    let mut tmax = max_t;
    for (o, d, lo, hi) in [
        (origin.x, dir.x, bb_min.x, bb_max.x),
        (origin.y, dir.y, bb_min.y, bb_max.y),
        (origin.z, dir.z, bb_min.z, bb_max.z),
    ] {
        if d.abs() < 1e-15 {
            if o < lo - 1e-7 || o > hi + 1e-7 {
                return false;
            }
        } else {
            let inv = 1.0 / d;
            let mut t0 = (lo - o) * inv;
            let mut t1 = (hi - o) * inv;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            tmin = tmin.max(t0);
            tmax = tmax.min(t1);
            if tmax < tmin - 1e-7 {
                return false;
            }
        }
    }
    tmax >= 0.0
}

fn ray_triangle(origin: Vec3, dir: Vec3, tri: &Tri) -> Option<f64> {
    let h = dir.cross(tri.e2);
    let a = tri.e1.dot(h);
    if a.abs() < 1e-12 {
        return None;
    }
    let f = 1.0 / a;
    let s = origin - tri.v0;
    let u = f * s.dot(h);
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = s.cross(tri.e1);
    let v = f * dir.dot(q);
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = f * tri.e2.dot(q);
    (t > 1e-9).then_some(t)
}

/// Deterministic ray-parity point-in-solid test against the tessellated solid.
fn mesh_contains(groups: &[FaceMeshGroup], p: Vec3) -> bool {
    // Two irrational directions; majority/agreement avoids edge grazing anomalies.
    const DIRS: [Vec3; 3] = [
        Vec3 {
            x: 0.819_152_044_288_991_8,
            y: 0.371_390_676_354_103_7,
            z: 0.436_817_816_290_096_9,
        },
        Vec3 {
            x: -0.417_319_487_231_915_2,
            y: 0.785_112_893_124_452_1,
            z: 0.457_648_553_129_187_6,
        },
        Vec3 {
            x: 0.312_487_192_384_112_9,
            y: -0.589_123_784_129_834_2,
            z: 0.745_174_332_184_912_3,
        },
    ];
    let mut inside_votes = 0usize;
    for dir in DIRS {
        let mut hits = Vec::new();
        for g in groups {
            if !ray_hits_aabb(p, dir, g.bb_min, g.bb_max, f64::INFINITY) {
                continue;
            }
            for tri in &g.tris {
                if let Some(t) = ray_triangle(p, dir, tri) {
                    hits.push(t);
                }
            }
        }
        hits.sort_by(|a, b| a.total_cmp(b));
        // Deduplicate hits that land right on a shared triangle edge.
        let mut unique = 0usize;
        let mut last = f64::NEG_INFINITY;
        for t in hits {
            if t - last > 1e-6 {
                unique += 1;
                last = t;
            }
        }
        if unique % 2 == 1 {
            inside_votes += 1;
        }
    }
    inside_votes >= 2
}

fn segment_inside_solid(groups: &[FaceMeshGroup], a: Vec3, b: Vec3) -> bool {
    if groups.is_empty() {
        return false;
    }
    for frac in [0.25, 0.5, 0.75] {
        let pt = a + (b - a) * frac;
        if !mesh_contains(groups, pt) {
            return false;
        }
    }
    true
}

fn face_is_concave_cylinder(brep: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> bool {
    if let Some(&(p, n_out)) = measure::face_samples(brep, fid, 1).first() {
        let q = p - origin;
        let radial = q - axis * q.dot(axis);
        if radial.norm() > 1e-12 {
            return n_out.dot(radial) < 0.0;
        }
    }
    brep.face(fid).reversed
}

fn cylinder_axial_span(brep: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> (f64, f64) {
    let (lo, hi) = measure::face_extent(brep, fid, axis);
    let base = origin.dot(axis);
    (lo - base, hi - base)
}

fn plane_outward_normal(brep: &Brep, fid: FaceId, p: &springrep::geom::Plane) -> Vec3 {
    let raw = if brep.face(fid).reversed {
        -p.frame.z
    } else {
        p.frame.z
    };
    raw.unit().unwrap_or(p.frame.z)
}

struct PlaneFace {
    id: FaceId,
    idx: usize,
    origin: Vec3,
    normal: Vec3,
    bb: Aabb,
    samples: Vec<Vec3>,
}

impl PlaneFace {
    fn may_be_wall_target(&self, brep: &Brep, p: Vec3) -> bool {
        let surface = &brep.face(self.id).surface;
        let uv = surface.project(p);
        let foot = surface.eval(uv.x, uv.y);
        // Identical projection and distance calculation to face_at. If the
        // target cannot meet the caller's distance requirement, its identity
        // in the global nearest-face search cannot make this wall valid.
        foot.dist(p) <= 1e-4
    }
}

struct CylFace {
    id: FaceId,
    idx: usize,
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    span: (f64, f64),
    concave: bool,
}

#[allow(clippy::too_many_arguments)]
fn consider_candidate(
    best: &mut Option<WallMeasurement>,
    thickness: f64,
    a: Vec3,
    b: Vec3,
    fa: usize,
    fb: usize,
    method: &'static str,
    solid: Option<usize>,
    solid_name: Option<&str>,
) {
    if !thickness.is_finite() || thickness <= 1e-5 {
        return;
    }
    if best
        .as_ref()
        .is_none_or(|cur| thickness < cur.min_thickness_mm)
    {
        *best = Some(WallMeasurement {
            min_thickness_mm: thickness,
            points_mm: [arr_clean(a), arr_clean(b)],
            faces: [fa, fb],
            method,
            solid,
            solid_name: solid_name.map(str::to_owned),
        });
    }
}

fn refine_ray_hit(brep: &Brep, fid: FaceId, origin: Vec3, dir: Vec3, t_mesh: f64) -> f64 {
    match &brep.face(fid).surface {
        Surface::Plane(p) => {
            let denom = dir.dot(p.frame.z);
            if denom.abs() > 1e-12 {
                let t = (p.frame.origin - origin).dot(p.frame.z) / denom;
                if t.is_finite() && t > 1e-6 && (t - t_mesh).abs() < 0.5 * t_mesh.max(1.0) {
                    return t;
                }
            }
        }
        Surface::Cylinder(c) => {
            let axis = c.frame.z.unit().unwrap_or(c.frame.z);
            let oc = origin - c.frame.origin;
            let d_perp = dir - axis * dir.dot(axis);
            let oc_perp = oc - axis * oc.dot(axis);
            let a = d_perp.dot(d_perp);
            if a > 1e-12 {
                let b = 2.0 * oc_perp.dot(d_perp);
                let cc = oc_perp.dot(oc_perp) - c.radius * c.radius;
                let disc = b * b - 4.0 * a * cc;
                if disc >= 0.0 {
                    let s = disc.sqrt();
                    let r1 = (-b - s) / (2.0 * a);
                    let r2 = (-b + s) / (2.0 * a);
                    let pick = [r1, r2]
                        .into_iter()
                        .filter(|&t| t.is_finite() && t > 1e-6)
                        .min_by(|x, y| (x - t_mesh).abs().total_cmp(&(y - t_mesh).abs()));
                    if let Some(t) = pick
                        && (t - t_mesh).abs() < 0.5 * t_mesh.max(1.0)
                    {
                        return t;
                    }
                }
            }
        }
        Surface::Sphere(s) => {
            let oc = origin - s.frame.origin;
            let a = dir.dot(dir);
            let b = 2.0 * oc.dot(dir);
            let cc = oc.dot(oc) - s.radius * s.radius;
            let disc = b * b - 4.0 * a * cc;
            if disc >= 0.0 && a > 1e-12 {
                let sq = disc.sqrt();
                let r1 = (-b - sq) / (2.0 * a);
                let r2 = (-b + sq) / (2.0 * a);
                let pick = [r1, r2]
                    .into_iter()
                    .filter(|&t| t.is_finite() && t > 1e-6)
                    .min_by(|x, y| (x - t_mesh).abs().total_cmp(&(y - t_mesh).abs()));
                if let Some(t) = pick
                    && (t - t_mesh).abs() < 0.5 * t_mesh.max(1.0)
                {
                    return t;
                }
            }
        }
        _ => {}
    }
    t_mesh
}

/// Estimate the minimum intra-solid wall thickness of `brep` in mm.
///
/// Combines exact analytic pair checks (opposed parallel planes, concentric
/// cylinders, holes near planar walls, and hole-to-hole webs) with an inward
/// raycast over sampled B-rep faces strictly per outer solid so inter-solid
/// clearance gaps in assemblies are never misreported as thin walls (#336).
pub(crate) fn measure_min_wall(brep: &Brep) -> Option<WallMeasurement> {
    measure_min_wall_named(brep, None)
}

pub(crate) fn measure_min_wall_named(
    brep: &Brep,
    solid_names: Option<&[Option<String>]>,
) -> Option<WallMeasurement> {
    let outer_solids = partition_outer_solids(brep);
    let face_ids: Vec<FaceId> = brep.face_ids().collect();
    let face_index: BTreeMap<FaceId, usize> = face_ids
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();
    let single_breps = extract_single_breps(brep, &outer_solids);
    measure_min_wall_with_solids(
        brep,
        None,
        &outer_solids,
        &single_breps,
        &face_index,
        solid_names,
    )
}

/// Extract one standalone single-solid `Brep` per outer solid when `outer_solids.len() > 1`.
/// Returns an empty `Vec` for single-solid B-reps (which borrow `brep` directly with zero clones).
fn extract_single_breps(brep: &Brep, outer_solids: &[OuterSolid]) -> Vec<Brep> {
    if outer_solids.len() <= 1 {
        return Vec::new();
    }
    outer_solids
        .iter()
        .map(|os| match &os.extracted {
            Some(b) => b.clone(),
            None => boolean::solids_of(brep, &[os.solid_id]),
        })
        .collect()
}

fn measure_min_wall_with_solids(
    brep: &Brep,
    cached_mesh: Option<&mesh::Mesh>,
    outer_solids: &[OuterSolid],
    single_breps: &[Brep],
    face_index: &BTreeMap<FaceId, usize>,
    solid_names: Option<&[Option<String>]>,
) -> Option<WallMeasurement> {
    if outer_solids.is_empty() || brep.face_count() == 0 {
        return None;
    }

    if outer_solids.len() == 1 {
        let face_ids: Vec<FaceId> = brep.face_ids().collect();
        let global_indices: Vec<usize> = (0..face_ids.len()).collect();
        let groups = match cached_mesh {
            Some(m) => face_mesh_groups_from_mesh(m, face_index),
            None => build_face_mesh_groups(brep, face_index),
        };
        let solid_name = solid_names
            .and_then(|ns| ns.first())
            .and_then(|n| n.as_deref());
        let mut best = None;
        measure_min_wall_single_solid(brep, &global_indices, &groups, 0, solid_name, &mut best);
        return best;
    }

    // Tessellate once if no cached mesh was supplied, then slice mesh groups strictly per solid.
    let owned_mesh = if cached_mesh.is_none() {
        let diag = measure::bbox(brep).diagonal();
        let tol = (diag * 1e-3).clamp(0.02, 0.25);
        mesh::tessellate(brep, &mesh::MeshOptions::within(tol))
            .or_else(|_| mesh::tessellate(brep, &mesh::MeshOptions::within((tol * 4.0).max(0.25))))
            .ok()
    } else {
        None
    };
    let mesh_ref = cached_mesh.or(owned_mesh.as_ref());

    let mut best: Option<WallMeasurement> = None;
    for (s_idx, os) in outer_solids.iter().enumerate() {
        let Some(single_brep) = single_breps.get(s_idx) else {
            continue;
        };
        let local_count = single_brep.face_count();
        if local_count == 0 {
            continue;
        }
        let orig_to_local: BTreeMap<FaceId, usize> = os
            .faces
            .iter()
            .enumerate()
            .map(|(lidx, &fid)| (fid, lidx))
            .collect();
        let global_indices: Vec<usize> = if os.faces.len() == local_count {
            os.faces
                .iter()
                .map(|fid| face_index.get(fid).copied().unwrap_or(0))
                .collect()
        } else {
            (0..local_count).collect()
        };
        let groups = match mesh_ref {
            Some(m) if os.faces.len() == local_count => {
                face_mesh_groups_from_mesh(m, &orig_to_local)
            }
            _ => {
                let local_map: BTreeMap<FaceId, usize> = single_brep
                    .face_ids()
                    .enumerate()
                    .map(|(lidx, fid)| (fid, lidx))
                    .collect();
                build_face_mesh_groups(single_brep, &local_map)
            }
        };
        if groups.is_empty() {
            continue;
        }
        let solid_name = solid_names
            .and_then(|ns| ns.get(s_idx))
            .and_then(|n| n.as_deref());
        measure_min_wall_single_solid(
            single_brep,
            &global_indices,
            &groups,
            s_idx,
            solid_name,
            &mut best,
        );
    }
    best
}

fn measure_min_wall_single_solid(
    brep: &Brep,
    global_face_indices: &[usize],
    groups: &[FaceMeshGroup],
    solid_idx: usize,
    solid_name: Option<&str>,
    best: &mut Option<WallMeasurement>,
) {
    if groups.is_empty() || brep.face_count() == 0 {
        return;
    }
    let face_ids: Vec<FaceId> = brep.face_ids().collect();
    let global_of = |local_idx: usize| -> usize {
        global_face_indices
            .get(local_idx)
            .copied()
            .unwrap_or(local_idx)
    };

    let mut planes = Vec::new();
    let mut cyls = Vec::new();
    let mut all_samples: Vec<(usize, Vec<(Vec3, Vec3)>)> = Vec::with_capacity(face_ids.len());

    for (idx, &fid) in face_ids.iter().enumerate() {
        let face = brep.face(fid);
        let samples = measure::face_samples(brep, fid, 6);
        match &face.surface {
            Surface::Plane(p) => {
                let normal = plane_outward_normal(brep, fid, p);
                let mut pts: Vec<Vec3> = samples.iter().map(|&(pt, _)| pt).collect();
                let centroid = measure::face_centroid(brep, fid);
                if centroid.x.is_finite() && centroid.y.is_finite() && centroid.z.is_finite() {
                    pts.push(centroid);
                }
                planes.push(PlaneFace {
                    id: fid,
                    idx: global_of(idx),
                    origin: p.frame.origin,
                    normal,
                    bb: measure::face_bbox(brep, fid),
                    samples: pts,
                });
            }
            Surface::Cylinder(c) => {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let concave = face_is_concave_cylinder(brep, fid, c.frame.origin, axis);
                let span = cylinder_axial_span(brep, fid, c.frame.origin, axis);
                cyls.push(CylFace {
                    id: fid,
                    idx: global_of(idx),
                    origin: c.frame.origin,
                    axis,
                    radius: c.radius,
                    span,
                    concave,
                });
            }
            _ => {}
        }
        all_samples.push((idx, samples));
    }

    // 1. Analytic opposed parallel planar faces.
    for i in 0..planes.len() {
        for j in (i + 1)..planes.len() {
            let a = &planes[i];
            let b = &planes[j];
            if a.normal.dot(b.normal) > -1.0 + 1e-6 {
                continue;
            }
            let thickness = (a.origin - b.origin).dot(a.normal);
            if thickness <= 1e-5
                || best
                    .as_ref()
                    .is_some_and(|cur| thickness >= cur.min_thickness_mm)
            {
                continue;
            }
            // Quick 3D AABB overlap after projecting onto the plane normal.
            let expanded_min = Vec3::new(
                a.bb.min.x.max(b.bb.min.x),
                a.bb.min.y.max(b.bb.min.y),
                a.bb.min.z.max(b.bb.min.z),
            );
            let expanded_max = Vec3::new(
                a.bb.max.x.min(b.bb.max.x),
                a.bb.max.y.min(b.bb.max.y),
                a.bb.max.z.min(b.bb.max.z),
            );
            // Check plane-projected overlap using both sample sets + overlap center.
            let mut verified = None;
            for &pt in &a.samples {
                let other = pt - a.normal * thickness;
                if b.may_be_wall_target(brep, other)
                    && let Some((hit_id, dist)) = measure::face_at(brep, other)
                    && hit_id == b.id
                    && dist <= 1e-4
                    && segment_inside_solid(groups, pt, other)
                {
                    verified = Some((pt, other));
                    break;
                }
            }
            if verified.is_none() {
                for &pt in &b.samples {
                    let other = pt - b.normal * thickness;
                    if a.may_be_wall_target(brep, other)
                        && let Some((hit_id, dist)) = measure::face_at(brep, other)
                        && hit_id == a.id
                        && dist <= 1e-4
                        && segment_inside_solid(groups, other, pt)
                    {
                        verified = Some((other, pt));
                        break;
                    }
                }
            }
            if verified.is_none() {
                let mid_overlap = (expanded_min + expanded_max) * 0.5;
                let pa = mid_overlap - a.normal * (mid_overlap - a.origin).dot(a.normal);
                let pb = pa - a.normal * thickness;
                if a.may_be_wall_target(brep, pa)
                    && b.may_be_wall_target(brep, pb)
                    && let (Some((ha, da)), Some((hb, db))) =
                        (measure::face_at(brep, pa), measure::face_at(brep, pb))
                    && ha == a.id
                    && da <= 1e-4
                    && hb == b.id
                    && db <= 1e-4
                    && segment_inside_solid(groups, pa, pb)
                {
                    verified = Some((pa, pb));
                }
            }
            if let Some((pa, pb)) = verified {
                consider_candidate(
                    best,
                    thickness,
                    pa,
                    pb,
                    a.idx,
                    b.idx,
                    "analytic_plane_pair",
                    Some(solid_idx),
                    solid_name,
                );
            }
        }
    }

    // 2. Analytic concentric cylindrical walls & parallel hole-to-hole webs.
    for i in 0..cyls.len() {
        for j in (i + 1)..cyls.len() {
            let a = &cyls[i];
            let b = &cyls[j];
            let dot = a.axis.dot(b.axis);
            if dot.abs() < 1.0 - 1e-6 {
                continue;
            }
            let axis = a.axis;
            let sign_b = if dot >= 0.0 { 1.0 } else { -1.0 };
            let b_offset = (b.origin - a.origin).dot(axis);
            let b_span = if sign_b > 0.0 {
                (b.span.0 + b_offset, b.span.1 + b_offset)
            } else {
                (-b.span.1 + b_offset, -b.span.0 + b_offset)
            };
            let z_lo = a.span.0.max(b_span.0);
            let z_hi = a.span.1.min(b_span.1);
            if z_hi <= z_lo + 1e-5 {
                continue;
            }
            let delta = b.origin - a.origin;
            let perp = delta - axis * delta.dot(axis);
            let axis_dist = perp.norm();
            let z_mid = 0.5 * (z_lo + z_hi);

            if axis_dist <= 1e-5 && a.concave != b.concave {
                // Concentric inner/outer cylindrical wall (e.g. boss bore or tube).
                let (inner, outer) = if a.concave { (a, b) } else { (b, a) };
                let thickness = outer.radius - inner.radius;
                if thickness <= 1e-5
                    || best
                        .as_ref()
                        .is_some_and(|cur| thickness >= cur.min_thickness_mm)
                {
                    continue;
                }
                let u = axis.any_perpendicular();
                let v = axis.cross(u);
                let center = a.origin + axis * z_mid;
                for k in 0..8 {
                    let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                    let dir = u * ang.cos() + v * ang.sin();
                    let p_in = center + dir * inner.radius;
                    let p_out = center + dir * outer.radius;
                    if let (Some((hi, di)), Some((ho, do_))) =
                        (measure::face_at(brep, p_in), measure::face_at(brep, p_out))
                        && hi == inner.id
                        && di <= 1e-4
                        && ho == outer.id
                        && do_ <= 1e-4
                        && segment_inside_solid(groups, p_in, p_out)
                    {
                        consider_candidate(
                            best,
                            thickness,
                            p_in,
                            p_out,
                            inner.idx,
                            outer.idx,
                            "analytic_concentric_cylinder",
                            Some(solid_idx),
                            solid_name,
                        );
                        break;
                    }
                }
            } else if a.concave && b.concave && axis_dist > 1e-5 {
                // Parallel hole-to-hole web.
                let thickness = axis_dist - a.radius - b.radius;
                if thickness <= 1e-5
                    || best
                        .as_ref()
                        .is_some_and(|cur| thickness >= cur.min_thickness_mm)
                {
                    continue;
                }
                let dir = perp / axis_dist;
                let ca = a.origin + axis * z_mid;
                let cb = ca + perp;
                let pa = ca + dir * a.radius;
                let pb = cb - dir * b.radius;
                if let (Some((ha, da)), Some((hb, db))) =
                    (measure::face_at(brep, pa), measure::face_at(brep, pb))
                    && ha == a.id
                    && da <= 1e-4
                    && hb == b.id
                    && db <= 1e-4
                    && segment_inside_solid(groups, pa, pb)
                {
                    consider_candidate(
                        best,
                        thickness,
                        pa,
                        pb,
                        a.idx,
                        b.idx,
                        "analytic_hole_to_hole",
                        Some(solid_idx),
                        solid_name,
                    );
                }
            }
        }
    }

    // 3. Analytic concave cylinder (hole) to parallel outer planar wall.
    for c in &cyls {
        if !c.concave {
            continue;
        }
        for p in &planes {
            if c.axis.dot(p.normal).abs() > 1e-6 {
                continue;
            }
            let d_plane = (p.origin - c.origin).dot(p.normal);
            let thickness = d_plane - c.radius;
            if thickness <= 1e-5
                || best
                    .as_ref()
                    .is_some_and(|cur| thickness >= cur.min_thickness_mm)
            {
                continue;
            }
            let (p_lo, p_hi) = measure::face_extent(brep, p.id, c.axis);
            let base = c.origin.dot(c.axis);
            let z_lo = c.span.0.max(p_lo - base);
            let z_hi = c.span.1.min(p_hi - base);
            if z_hi <= z_lo + 1e-5 {
                continue;
            }
            let z_mid = 0.5 * (z_lo + z_hi);
            let center = c.origin + c.axis * z_mid;
            let p_cyl = center + p.normal * c.radius;
            let p_wall = center + p.normal * d_plane;
            if let (Some((hc, dc)), Some((hp, dp))) = (
                measure::face_at(brep, p_cyl),
                measure::face_at(brep, p_wall),
            ) && hc == c.id
                && dc <= 1e-4
                && hp == p.id
                && dp <= 1e-4
                && segment_inside_solid(groups, p_cyl, p_wall)
            {
                consider_candidate(
                    best,
                    thickness,
                    p_cyl,
                    p_wall,
                    c.idx,
                    p.idx,
                    "analytic_hole_to_plane",
                    Some(solid_idx),
                    solid_name,
                );
            }
        }
    }

    // 4. General inward-raycast pass over sampled B-rep face points (strictly within this solid).
    let eps = 1e-4;
    for (src_idx, samples) in &all_samples {
        for &(pt, n_out) in samples {
            let Some(n_out) = n_out.unit() else {
                continue;
            };
            let dir = -n_out;
            let origin = pt + dir * eps;
            let mut max_t = best
                .as_ref()
                .map_or(f64::INFINITY, |cur| cur.min_thickness_mm - eps);
            if max_t <= eps {
                continue;
            }
            let mut nearest: Option<(f64, usize, Vec3)> = None;
            for g in groups {
                if !ray_hits_aabb(origin, dir, g.bb_min, g.bb_max, max_t) {
                    continue;
                }
                for tri in &g.tris {
                    if tri.normal.dot(dir) <= 0.0 {
                        continue;
                    }
                    if let Some(t) = ray_triangle(origin, dir, tri)
                        && t > eps
                        && t < max_t
                    {
                        max_t = t;
                        nearest = Some((t, tri.face_idx, tri.normal));
                    }
                }
            }
            if let Some((t_mesh, hit_idx, hit_normal)) = nearest
                && hit_normal.dot(n_out) <= -0.5
                && let Some(&hit_fid) = face_ids.get(hit_idx)
            {
                let t = refine_ray_hit(brep, hit_fid, origin, dir, t_mesh);
                let thickness = t + eps;
                let hit_pt = origin + dir * t;
                if segment_inside_solid(groups, pt, hit_pt) {
                    consider_candidate(
                        best,
                        thickness,
                        pt,
                        hit_pt,
                        global_of(*src_idx),
                        global_of(hit_idx),
                        "inward_raycast",
                        Some(solid_idx),
                        solid_name,
                    );
                }
            }
        }
    }
}

fn format_solid_label(idx: usize, solid_names: Option<&[Option<String>]>) -> String {
    match solid_names
        .and_then(|ns| ns.get(idx))
        .and_then(|n| n.as_deref())
    {
        Some(name) => format!("solid {idx} ('{name}')"),
        None => format!("solid {idx}"),
    }
}

fn aabb_pair_gap(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> f64 {
    let dx = (a_min[0] - b_max[0]).max(b_min[0] - a_max[0]).max(0.0);
    let dy = (a_min[1] - b_max[1]).max(b_min[1] - a_max[1]).max(0.0);
    let dz = (a_min[2] - b_max[2]).max(b_min[2] - a_max[2]).max(0.0);
    dx.hypot(dy).hypot(dz)
}

fn aabb_pair_overlap_box(
    a_min: [f64; 3],
    a_max: [f64; 3],
    b_min: [f64; 3],
    b_max: [f64; 3],
) -> [[f64; 3]; 2] {
    let lo = [
        clean_zero(a_min[0].max(b_min[0])),
        clean_zero(a_min[1].max(b_min[1])),
        clean_zero(a_min[2].max(b_min[2])),
    ];
    let hi = [
        clean_zero(a_max[0].min(b_max[0]).max(lo[0])),
        clean_zero(a_max[1].min(b_max[1]).max(lo[1])),
        clean_zero(a_max[2].min(b_max[2]).max(lo[2])),
    ];
    [lo, hi]
}

struct InterSolidProximity {
    min_clearance_mm: Option<f64>,
    touching_pairs: usize,
    interfering_pairs: usize,
}

fn audit_inter_solid_proximity(
    outer_solids: &[OuterSolid],
    single_breps: &[Brep],
    solid_names: Option<&[Option<String>]>,
    check_interpenetration: bool,
    exempt_pairs: Option<&BTreeSet<(usize, usize)>>,
    warnings: &mut Vec<AuditWarning>,
) -> InterSolidProximity {
    const TOUCH_TOL_MM: f64 = 1e-4;
    const INTERFERENCE_VOL_MM3: f64 = 1e-6;

    let n = outer_solids.len();
    if n < 2 || single_breps.len() != n {
        return InterSolidProximity {
            min_clearance_mm: None,
            touching_pairs: 0,
            interfering_pairs: 0,
        };
    }

    let mut pairs: Vec<(f64, usize, usize)> = Vec::with_capacity(n * (n - 1) / 2);
    for i in 0..n {
        for j in (i + 1)..n {
            let gap = aabb_pair_gap(
                outer_solids[i].bbox_min_mm,
                outer_solids[i].bbox_max_mm,
                outer_solids[j].bbox_min_mm,
                outer_solids[j].bbox_max_mm,
            );
            pairs.push((gap, i, j));
        }
    }
    pairs.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.cmp(&b.1))
            .then_with(|| a.2.cmp(&b.2))
    });

    let mut best_clearance: Option<f64> = None;
    let mut touching_pairs = 0usize;
    let mut interfering_pairs = 0usize;

    let push_interference_warning =
        |i: usize,
         j: usize,
         vol: f64,
         overlap_brep: Option<Brep>,
         warnings: &mut Vec<AuditWarning>| {
            if check_interpenetration && !exempt_pairs.is_some_and(|ex| ex.contains(&(i, j))) {
                let obbox = overlap_brep
                    .and_then(|ob| bbox_pair(&measure::bbox(&ob)))
                    .unwrap_or_else(|| {
                        aabb_pair_overlap_box(
                            outer_solids[i].bbox_min_mm,
                            outer_solids[i].bbox_max_mm,
                            outer_solids[j].bbox_min_mm,
                            outer_solids[j].bbox_max_mm,
                        )
                    });
                let loc = [
                    clean_zero(0.5 * (obbox[0][0] + obbox[1][0])),
                    clean_zero(0.5 * (obbox[0][1] + obbox[1][1])),
                    clean_zero(0.5 * (obbox[0][2] + obbox[1][2])),
                ];
                warnings.push(AuditWarning {
                    code: "solid_interpenetration".into(),
                    severity: AuditSeverity::Error,
                    message: format!(
                        "{} and {} interpenetrate (overlap volume {:.4} mm³)",
                        format_solid_label(i, solid_names),
                        format_solid_label(j, solid_names),
                        vol
                    ),
                    count: Some(1),
                    measured_mm: None,
                    threshold_mm: None,
                    location_mm: Some(loc),
                    bbox_mm: Some(obbox),
                    faces: Vec::new(),
                    edges: Vec::new(),
                    feature: None,
                });
            }
        };

    for (box_gap, i, j) in pairs {
        // Pairs are sorted by AABB lower bound: once `box_gap > TOUCH_TOL_MM` and
        // `box_gap >= best_clearance`, no remaining pair can touch, interfere, or beat `best_clearance`.
        if box_gap > TOUCH_TOL_MM && best_clearance.is_some_and(|best| box_gap >= best - 1e-9) {
            break;
        }
        let a = &single_breps[i];
        let b = &single_breps[j];
        match overlap::between(a, b) {
            Ok(overlap::Meeting::Shared(vol)) if vol.is_finite() && vol > INTERFERENCE_VOL_MM3 => {
                interfering_pairs += 1;
                best_clearance = Some(0.0);
                let overlap_brep = if check_interpenetration
                    && !exempt_pairs.is_some_and(|ex| ex.contains(&(i, j)))
                {
                    boolean::intersection(a, b).ok()
                } else {
                    None
                };
                push_interference_warning(i, j, vol, overlap_brep, warnings);
            }
            Ok(overlap::Meeting::Shared(_) | overlap::Meeting::Touching) => {
                touching_pairs += 1;
                best_clearance = Some(0.0);
            }
            Ok(overlap::Meeting::Apart(gap)) if gap.is_finite() => {
                if gap <= TOUCH_TOL_MM {
                    touching_pairs += 1;
                    best_clearance = Some(0.0);
                } else {
                    let g = clean_zero(gap);
                    best_clearance = Some(best_clearance.map_or(g, |cur| cur.min(g)));
                }
            }
            Ok(overlap::Meeting::Apart(_)) | Err(_) => {
                if box_gap <= TOUCH_TOL_MM
                    && let Ok(inter) = boolean::intersection(a, b)
                {
                    let vol = measure::mass_properties(&inter).volume;
                    if vol.is_finite() && vol > INTERFERENCE_VOL_MM3 {
                        interfering_pairs += 1;
                        best_clearance = Some(0.0);
                        push_interference_warning(i, j, vol, Some(inter), warnings);
                        continue;
                    }
                }
                if let Ok(cl) = distance::closest(
                    a,
                    &distance::Selection::body(a),
                    b,
                    &distance::Selection::body(b),
                ) && cl.distance.is_finite()
                {
                    if cl.distance <= TOUCH_TOL_MM {
                        touching_pairs += 1;
                        best_clearance = Some(0.0);
                    } else {
                        let g = clean_zero(cl.distance);
                        best_clearance = Some(best_clearance.map_or(g, |cur| cur.min(g)));
                    }
                }
            }
        }
    }

    InterSolidProximity {
        min_clearance_mm: best_clearance.map(clean_zero),
        touching_pairs,
        interfering_pairs,
    }
}

fn finish_feature_names(model: &Model) -> Vec<String> {
    let mut out = Vec::new();
    for op in &model.following {
        match op {
            Operation::Finish { name, .. }
            | Operation::EdgeFinish { name, .. }
            | Operation::WallFinish { name, .. }
            | Operation::PointFinish { name, .. }
            | Operation::VariableFillet { name, .. }
            | Operation::FullRound { name, .. }
            | Operation::ChamferAlong { name, .. } => {
                // Split multi-cap finishes emit synthetic `name#i` operations; track the base name.
                let base = name.split('#').next().unwrap_or(name).to_owned();
                if !out.contains(&base) {
                    out.push(base);
                }
            }
            Operation::DeleteFaces { faces, .. } => {
                for target in faces {
                    let feat = match target {
                        crate::ir::FaceTarget::Named { feature, .. }
                        | crate::ir::FaceTarget::Near { feature, .. } => Some(feature.as_str()),
                        _ => None,
                    };
                    if let Some(feat) = feat {
                        out.retain(|f| f != feat);
                    }
                }
            }
            _ => {}
        }
    }
    out
}

fn surface_kind_name(s: &Surface) -> &'static str {
    match s {
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
        Surface::Nurbs(_) => "nurbs",
        Surface::Extrusion(_) => "extrusion",
        Surface::Revolution(_) => "revolution",
        _ => "surface",
    }
}

fn cylinder_arc_sweep_rad(brep: &Brep, fid: FaceId, origin: Vec3, axis: Vec3) -> Option<f64> {
    let u = axis.any_perpendicular();
    let v = axis.cross(u);
    let mut angles = Vec::new();
    for &lp in &brep.face(fid).loops {
        for &co in &brep.lp(lp).coedges {
            let e = brep.edge(brep.coedge(co).edge);
            if let Some(c) = &e.curve {
                for frac in [0.0, 0.25, 0.5, 0.75, 1.0] {
                    let t = e.range.0 + frac * (e.range.1 - e.range.0);
                    let p = c.eval(t) - origin;
                    let r = p - axis * p.dot(axis);
                    if r.norm() > 1e-9 {
                        angles.push(r.dot(v).atan2(r.dot(u)));
                    }
                }
            }
        }
    }
    if angles.len() < 2 {
        return None;
    }
    angles.sort_by(|a, b| a.total_cmp(b));
    let mut max_gap = 0.0_f64;
    for pair in angles.windows(2) {
        max_gap = max_gap.max(pair[1] - pair[0]);
    }
    let wrap_gap = (angles[0] + std::f64::consts::TAU) - *angles.last().unwrap();
    max_gap = max_gap.max(wrap_gap);
    Some((std::f64::consts::TAU - max_gap).max(0.0))
}

#[derive(Default)]
struct MeshTopologyFindings {
    open_edges: usize,
    open_faces: BTreeSet<usize>,
    open_mid: Option<[f64; 3]>,
    open_bbox: Option<[[f64; 3]; 2]>,
    non_manifold_edges: usize,
    non_manifold_edge_faces: BTreeSet<usize>,
    non_manifold_edge_mid: Option<[f64; 3]>,
    non_manifold_edge_bbox: Option<[[f64; 3]; 2]>,
    non_manifold_vertices: usize,
    non_manifold_vertex_faces: BTreeSet<usize>,
    non_manifold_vertex_loc: Option<[f64; 3]>,
    non_manifold_vertex_bbox: Option<[[f64; 3]; 2]>,
}

impl MeshTopologyFindings {
    fn merge(&mut self, other: Self) {
        self.open_edges += other.open_edges;
        self.open_faces.extend(other.open_faces);
        if self.open_mid.is_none() {
            self.open_mid = other.open_mid;
        }
        if let Some([lo, hi]) = other.open_bbox {
            expand_bbox(&mut self.open_bbox, Vec3::new(lo[0], lo[1], lo[2]));
            expand_bbox(&mut self.open_bbox, Vec3::new(hi[0], hi[1], hi[2]));
        }
        self.non_manifold_edges += other.non_manifold_edges;
        self.non_manifold_edge_faces
            .extend(other.non_manifold_edge_faces);
        if self.non_manifold_edge_mid.is_none() {
            self.non_manifold_edge_mid = other.non_manifold_edge_mid;
        }
        if let Some([lo, hi]) = other.non_manifold_edge_bbox {
            expand_bbox(
                &mut self.non_manifold_edge_bbox,
                Vec3::new(lo[0], lo[1], lo[2]),
            );
            expand_bbox(
                &mut self.non_manifold_edge_bbox,
                Vec3::new(hi[0], hi[1], hi[2]),
            );
        }
        self.non_manifold_vertices += other.non_manifold_vertices;
        self.non_manifold_vertex_faces
            .extend(other.non_manifold_vertex_faces);
        if self.non_manifold_vertex_loc.is_none() {
            self.non_manifold_vertex_loc = other.non_manifold_vertex_loc;
        }
        if let Some([lo, hi]) = other.non_manifold_vertex_bbox {
            expand_bbox(
                &mut self.non_manifold_vertex_bbox,
                Vec3::new(lo[0], lo[1], lo[2]),
            );
            expand_bbox(
                &mut self.non_manifold_vertex_bbox,
                Vec3::new(hi[0], hi[1], hi[2]),
            );
        }
    }
}

/// Analyze a triangle soup (one solid or open shell) for open boundary edges,
/// non-manifold edges (shared by > 2 triangles), and non-manifold vertices
/// (incident triangles forming > 1 disconnected edge-adjacent fan).
///
/// Open boundary edges are measured at `springrep::tol::LINEAR` (`1e-7 mm`) so
/// valid micro-edges are never collapsed into false openings. Non-manifold edges
/// and vertices are additionally checked at `PINCH_WELD_EPS = 1e-5 mm` so pinched
/// seams separated by `1e-6..1e-5 mm` on tolerant STEPs are caught cleanly without
/// merging intentional gaps larger than `1e-5 mm`.
fn analyze_mesh_topology(
    positions: &[Vec3],
    tris_with_face: &[([u32; 3], usize)],
) -> MeshTopologyFindings {
    const PINCH_WELD_EPS: f64 = 1e-5;
    let mut out = analyze_mesh_topology_at(positions, tris_with_face, springrep::tol::LINEAR, true);
    let pinch = analyze_mesh_topology_at(positions, tris_with_face, PINCH_WELD_EPS, false);
    if pinch.non_manifold_edges > 0 {
        out.non_manifold_edges = out.non_manifold_edges.max(pinch.non_manifold_edges);
        out.non_manifold_edge_faces
            .extend(pinch.non_manifold_edge_faces);
        if out.non_manifold_edge_mid.is_none() {
            out.non_manifold_edge_mid = pinch.non_manifold_edge_mid;
        }
        if let Some([lo, hi]) = pinch.non_manifold_edge_bbox {
            expand_bbox(
                &mut out.non_manifold_edge_bbox,
                Vec3::new(lo[0], lo[1], lo[2]),
            );
            expand_bbox(
                &mut out.non_manifold_edge_bbox,
                Vec3::new(hi[0], hi[1], hi[2]),
            );
        }
    }
    if pinch.non_manifold_vertices > 0 {
        out.non_manifold_vertices = out.non_manifold_vertices.max(pinch.non_manifold_vertices);
        out.non_manifold_vertex_faces
            .extend(pinch.non_manifold_vertex_faces);
        if out.non_manifold_vertex_loc.is_none() {
            out.non_manifold_vertex_loc = pinch.non_manifold_vertex_loc;
        }
        if let Some([lo, hi]) = pinch.non_manifold_vertex_bbox {
            expand_bbox(
                &mut out.non_manifold_vertex_bbox,
                Vec3::new(lo[0], lo[1], lo[2]),
            );
            expand_bbox(
                &mut out.non_manifold_vertex_bbox,
                Vec3::new(hi[0], hi[1], hi[2]),
            );
        }
    }
    out
}

fn analyze_mesh_topology_at(
    positions: &[Vec3],
    tris_with_face: &[([u32; 3], usize)],
    weld_eps: f64,
    check_open: bool,
) -> MeshTopologyFindings {
    let weld_eps2 = weld_eps * weld_eps;
    let cell = 2.0 * weld_eps;
    const MAX_CELL_COORD: f64 = 1e15;

    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut welded_pos: Vec<Vec3> = Vec::new();
    let mut raw_to_welded: HashMap<u32, usize> = HashMap::new();

    let weld_index = |raw: u32,
                      grid: &mut HashMap<(i64, i64, i64), Vec<usize>>,
                      welded_pos: &mut Vec<Vec3>,
                      raw_to_welded: &mut HashMap<u32, usize>|
     -> Option<usize> {
        if let Some(&id) = raw_to_welded.get(&raw) {
            return Some(id);
        }
        let p = *positions.get(raw as usize)?;
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        let fx = (p.x / cell).floor();
        let fy = (p.y / cell).floor();
        let fz = (p.z / cell).floor();
        if fx.abs() > MAX_CELL_COORD || fy.abs() > MAX_CELL_COORD || fz.abs() > MAX_CELL_COORD {
            // Extreme coordinates bypass the grid safely without i64 overflow.
            let id = welded_pos.len();
            welded_pos.push(p);
            raw_to_welded.insert(raw, id);
            return Some(id);
        }
        let cx = fx as i64;
        let cy = fy as i64;
        let cz = fz as i64;
        let mut best: Option<(f64, usize)> = None;
        for dx in -1_i64..=1 {
            for dy in -1_i64..=1 {
                for dz in -1_i64..=1 {
                    let (Some(nx), Some(ny), Some(nz)) =
                        (cx.checked_add(dx), cy.checked_add(dy), cz.checked_add(dz))
                    else {
                        continue;
                    };
                    if let Some(bucket) = grid.get(&(nx, ny, nz)) {
                        for &cand in bucket {
                            let d = welded_pos[cand] - p;
                            let d2 = d.dot(d);
                            if d2 <= weld_eps2 && best.is_none_or(|(bd2, _)| d2 < bd2) {
                                best = Some((d2, cand));
                            }
                        }
                    }
                }
            }
        }
        if let Some((_, cand)) = best {
            raw_to_welded.insert(raw, cand);
            return Some(cand);
        }
        let id = welded_pos.len();
        welded_pos.push(p);
        grid.entry((cx, cy, cz)).or_default().push(id);
        raw_to_welded.insert(raw, id);
        Some(id)
    };

    let mut clean_tris: Vec<([usize; 3], usize)> = Vec::with_capacity(tris_with_face.len());
    let mut edge_use: HashMap<(usize, usize), (usize, Vec<usize>)> = HashMap::new();

    for &([i0, i1, i2], fidx) in tris_with_face {
        let Some(a) = weld_index(i0, &mut grid, &mut welded_pos, &mut raw_to_welded) else {
            continue;
        };
        let Some(b) = weld_index(i1, &mut grid, &mut welded_pos, &mut raw_to_welded) else {
            continue;
        };
        let Some(c) = weld_index(i2, &mut grid, &mut welded_pos, &mut raw_to_welded) else {
            continue;
        };
        // Keep every triangle with 3 distinct welded vertices so edge pairing stays
        // intact even on valid micro-triangles and pole fans.
        if a == b || b == c || c == a {
            continue;
        }
        clean_tris.push(([a, b, c], fidx));
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            let entry = edge_use.entry(key).or_insert_with(|| (0, Vec::new()));
            entry.0 += 1;
            if !entry.1.contains(&fidx) {
                entry.1.push(fidx);
            }
        }
    }

    let mut out = MeshTopologyFindings::default();
    let mut sorted_edges: Vec<_> = edge_use.into_iter().collect();
    sorted_edges.sort_unstable_by_key(|&(k, _)| k);
    for ((u, v), (count, faces)) in sorted_edges {
        if check_open && count == 1 {
            out.open_edges += 1;
            out.open_faces.extend(faces);
            let pu = welded_pos[u];
            let pv = welded_pos[v];
            if out.open_mid.is_none() {
                out.open_mid = Some(arr_clean((pu + pv) * 0.5));
            }
            expand_bbox(&mut out.open_bbox, pu);
            expand_bbox(&mut out.open_bbox, pv);
        } else if count > 2 {
            out.non_manifold_edges += 1;
            out.non_manifold_edge_faces.extend(faces);
            let pu = welded_pos[u];
            let pv = welded_pos[v];
            if out.non_manifold_edge_mid.is_none() {
                out.non_manifold_edge_mid = Some(arr_clean((pu + pv) * 0.5));
            }
            expand_bbox(&mut out.non_manifold_edge_bbox, pu);
            expand_bbox(&mut out.non_manifold_edge_bbox, pv);
        }
    }

    // Check every welded vertex for > 1 disconnected edge-adjacent triangle fan.
    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); welded_pos.len()];
    for (ti, &(verts, _)) in clean_tris.iter().enumerate() {
        for v in verts {
            vert_tris[v].push(ti);
        }
    }
    for (v, incident) in vert_tris.iter().enumerate() {
        if incident.len() < 2 {
            continue;
        }
        // Two triangles incident to `v` share a spoke edge `(v, u)` iff they both contain `u != v`.
        let mut spoke_map: HashMap<usize, Vec<usize>> = HashMap::new();
        for (local_i, &ti) in incident.iter().enumerate() {
            for u in clean_tris[ti].0 {
                if u != v {
                    spoke_map.entry(u).or_default().push(local_i);
                }
            }
        }
        let has_branch_spoke = spoke_map.values().any(|peers| peers.len() > 2);
        let mut visited = vec![false; incident.len()];
        let mut queue = VecDeque::new();
        let mut fans = 0usize;
        for start in 0..incident.len() {
            if visited[start] {
                continue;
            }
            fans += 1;
            visited[start] = true;
            queue.push_back(start);
            while let Some(cur) = queue.pop_front() {
                let ti = incident[cur];
                for u in clean_tris[ti].0 {
                    if u == v {
                        continue;
                    }
                    if let Some(peers) = spoke_map.get(&u)
                        && peers.len() == 2
                    {
                        for &nbr in peers {
                            if !visited[nbr] {
                                visited[nbr] = true;
                                queue.push_back(nbr);
                            }
                        }
                    }
                }
            }
        }
        if fans > 1 || has_branch_spoke {
            out.non_manifold_vertices += 1;
            for &ti in incident {
                out.non_manifold_vertex_faces.insert(clean_tris[ti].1);
            }
            let p = welded_pos[v];
            if out.non_manifold_vertex_loc.is_none() {
                out.non_manifold_vertex_loc = Some(arr_clean(p));
            }
            expand_bbox(&mut out.non_manifold_vertex_bbox, p);
        }
    }
    out
}

fn parse_named_indices(msg: &str, keyword: &str) -> Vec<usize> {
    let mut out = Vec::new();
    let bytes = msg.as_bytes();
    let kw = keyword.as_bytes();
    let mut i = 0;
    while i + kw.len() < bytes.len() {
        if bytes[i..].starts_with(kw)
            && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric())
            && bytes[i + kw.len()].is_ascii_whitespace()
        {
            let mut j = i + kw.len();
            while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if j < bytes.len() && bytes[j] == b'#' {
                j += 1;
            }
            let start = j;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                j += 1;
            }
            if j > start
                && let Ok(idx) = msg[start..j].parse::<usize>()
                && !out.contains(&idx)
            {
                out.push(idx);
            }
            i = j;
        } else {
            i += 1;
        }
    }
    out
}

struct IssueLocation {
    location_mm: Option<[f64; 3]>,
    bbox_mm: Option<[[f64; 3]; 2]>,
    faces: Vec<usize>,
    edges: Vec<usize>,
}

fn locate_check_issue(
    brep: &Brep,
    msg: &str,
    face_ids: &[FaceId],
    face_index: &BTreeMap<FaceId, usize>,
    edge_ids: &[EdgeId],
    edge_index: &BTreeMap<EdgeId, usize>,
) -> IssueLocation {
    let mut faces = Vec::new();
    let mut edges = Vec::new();
    let mut bbox: Option<[[f64; 3]; 2]> = None;

    for idx in parse_named_indices(msg, "face") {
        if let Some(&fid) = face_ids.get(idx) {
            faces.push(idx);
            merge_bbox(&mut bbox, &measure::face_bbox(brep, fid));
        }
    }
    for idx in parse_named_indices(msg, "edge") {
        if let Some(&eid) = edge_ids.get(idx) {
            edges.push(idx);
            let e = brep.edge(eid);
            expand_bbox(&mut bbox, brep.vertex(e.start).point);
            expand_bbox(&mut bbox, brep.vertex(e.end).point);
            if let Some(c) = &e.curve {
                expand_bbox(&mut bbox, c.eval(0.5 * (e.range.0 + e.range.1)));
            }
            for &co in brep.edge_uses(eid) {
                if let Some(&fidx) = face_index.get(&brep.coedge_face(co))
                    && !faces.contains(&fidx)
                {
                    faces.push(fidx);
                }
            }
        }
    }
    let vert_ids: Vec<_> = brep.vertex_ids().collect();
    for idx in parse_named_indices(msg, "vertex") {
        if let Some(&vid) = vert_ids.get(idx) {
            let p = brep.vertex(vid).point;
            expand_bbox(&mut bbox, p);
            for eid in brep.edge_ids() {
                let e = brep.edge(eid);
                if (e.start == vid || e.end == vid)
                    && let Some(&eidx) = edge_index.get(&eid)
                    && !edges.contains(&eidx)
                {
                    edges.push(eidx);
                }
            }
        }
    }
    if bbox.is_none() {
        let solid_bb = measure::bbox(brep);
        bbox = bbox_pair(&solid_bb);
    }
    let loc = bbox.map(|[lo, hi]| {
        [
            clean_zero(0.5 * (lo[0] + hi[0])),
            clean_zero(0.5 * (lo[1] + hi[1])),
            clean_zero(0.5 * (lo[2] + hi[2])),
        ]
    });
    faces.sort_unstable();
    edges.sort_unstable();
    IssueLocation {
        location_mm: loc,
        bbox_mm: bbox,
        faces,
        edges,
    }
}

#[cfg(any(feature = "ap242", feature = "survey"))]
#[derive(Clone)]
struct BrepGapLocation {
    location_mm: [f64; 3],
    bbox_mm: [[f64; 3]; 2],
    faces: Vec<usize>,
    edges: Vec<usize>,
}

#[cfg(any(feature = "ap242", feature = "survey"))]
fn locate_worst_brep_gaps(
    brep: &Brep,
    face_index: &BTreeMap<FaceId, usize>,
    edge_index: &BTreeMap<EdgeId, usize>,
    solid_filter: Option<&BTreeSet<FaceId>>,
) -> (Option<BrepGapLocation>, Option<BrepGapLocation>) {
    let mut worst_edge: Option<(f64, BrepGapLocation)> = None;
    let mut worst_corner: Option<(f64, BrepGapLocation)> = None;

    for eid in brep.edge_ids() {
        let e = brep.edge(eid);
        if e.is_degenerate() {
            continue;
        }
        let Some(&eidx) = edge_index.get(&eid) else {
            continue;
        };
        let incident_faces: Vec<FaceId> = brep
            .edge_uses(eid)
            .iter()
            .map(|&co| brep.coedge_face(co))
            .collect();
        if let Some(allowed) = solid_filter
            && !incident_faces.iter().any(|fid| allowed.contains(fid))
        {
            continue;
        }
        let mut f_indices: Vec<usize> = incident_faces
            .iter()
            .filter_map(|fid| face_index.get(fid).copied())
            .collect();
        f_indices.sort_unstable();
        f_indices.dedup();

        let p0 = brep.vertex(e.start).point;
        let p1 = brep.vertex(e.end).point;
        let mut ebb = None;
        expand_bbox(&mut ebb, p0);
        expand_bbox(&mut ebb, p1);
        let mut max_edge_gap = brep.edge_tolerance(eid);
        let mut worst_pt = (p0 + p1) * 0.5;
        if let Some(curve) = &e.curve {
            let (t0, t1) = e.range;
            for frac in [0.25, 0.5, 0.75] {
                let pt = curve.eval(t0 + frac * (t1 - t0));
                expand_bbox(&mut ebb, pt);
                for &fid in &incident_faces {
                    let surf = &brep.face(fid).surface;
                    let uv = surf.project(pt);
                    let d = (surf.eval(uv.x, uv.y) - pt).norm();
                    if d.is_finite() && d > max_edge_gap {
                        max_edge_gap = d;
                        worst_pt = pt;
                    }
                }
            }
            for (vid, t_end) in [(e.start, t0), (e.end, t1)] {
                let vp = brep.vertex(vid).point;
                let mut d_corner = brep.vertex_tolerance(vid);
                let dc = (curve.eval(t_end) - vp).norm();
                if dc.is_finite() && dc > d_corner {
                    d_corner = dc;
                }
                for &fid in &incident_faces {
                    let surf = &brep.face(fid).surface;
                    let uv = surf.project(vp);
                    let df = (surf.eval(uv.x, uv.y) - vp).norm();
                    if df.is_finite() && df > d_corner {
                        d_corner = df;
                    }
                }
                if worst_corner.as_ref().is_none_or(|c| d_corner > c.0) {
                    let loc = arr_clean(vp);
                    worst_corner = Some((
                        d_corner,
                        BrepGapLocation {
                            location_mm: loc,
                            bbox_mm: [loc, loc],
                            faces: f_indices.clone(),
                            edges: vec![eidx],
                        },
                    ));
                }
            }
        }
        if let Some(bb) = ebb
            && worst_edge.as_ref().is_none_or(|c| max_edge_gap > c.0)
        {
            worst_edge = Some((
                max_edge_gap,
                BrepGapLocation {
                    location_mm: arr_clean(worst_pt),
                    bbox_mm: bb,
                    faces: f_indices,
                    edges: vec![eidx],
                },
            ));
        }
    }

    (
        worst_edge.map(|(_, loc)| loc),
        worst_corner.map(|(_, loc)| loc),
    )
}

fn faces_with_zero_triangles(m: &mesh::Mesh, face_ids: &[FaceId]) -> BTreeSet<usize> {
    let mut tri_counts: HashMap<FaceId, usize> = HashMap::with_capacity(m.faces.len());
    for (fid, range) in &m.faces {
        let valid = m.triangles[range.clone()]
            .iter()
            .filter(|&&[i0, i1, i2]| {
                if i0 == i1 || i1 == i2 || i2 == i0 {
                    return false;
                }
                let (Some(&p0), Some(&p1), Some(&p2)) = (
                    m.positions.get(i0 as usize),
                    m.positions.get(i1 as usize),
                    m.positions.get(i2 as usize),
                ) else {
                    return false;
                };
                p0.x.is_finite()
                    && p0.y.is_finite()
                    && p0.z.is_finite()
                    && p1.x.is_finite()
                    && p1.y.is_finite()
                    && p1.z.is_finite()
                    && p2.x.is_finite()
                    && p2.y.is_finite()
                    && p2.z.is_finite()
            })
            .count();
        *tri_counts.entry(*fid).or_default() += valid;
    }
    let mut missing = BTreeSet::new();
    for (idx, &fid) in face_ids.iter().enumerate() {
        if tri_counts.get(&fid).copied().unwrap_or(0) == 0 {
            missing.insert(idx);
        }
    }
    missing
}

/// Retain the requested tessellation if all faces are present. Some very
/// narrow periodic faces disappear when their feature width is below the
/// whole-body chord deflection. A bounded finer retry can recover them
/// without weakening the requested error or any subsequent mesh checks.
fn tessellate_complete_faces(
    brep: &Brep,
    face_ids: &[FaceId],
    opts: mesh::MeshOptions,
) -> std::result::Result<mesh::Mesh, springrep::Error> {
    let original = mesh::tessellate(brep, &opts)?;
    if faces_with_zero_triangles(&original, face_ids).is_empty() {
        return Ok(original);
    }
    let mut tolerance = opts.linear;
    for _ in 0..6 {
        tolerance *= 0.5;
        if tolerance < springrep::tol::LINEAR {
            break;
        }
        let finer = mesh::MeshOptions::new(tolerance, opts.angular);
        if let Ok(candidate) = mesh::tessellate(brep, &finer)
            && faces_with_zero_triangles(&candidate, face_ids).is_empty()
        {
            return Ok(candidate);
        }
    }
    // Preserve the original missing-face evidence when no finer mesh works.
    Ok(original)
}

/// Run standard + fine tessellation, untriangulated-face check, and per-solid
/// mesh manifoldness/open-edge analysis. Returns `(cached_std_mesh, has_fatal_mesh_errors, mesh_checked)`.
fn audit_tessellation_and_mesh(
    brep: &Brep,
    face_ids: &[FaceId],
    face_index: &BTreeMap<FaceId, usize>,
    edge_ids: &[EdgeId],
    edge_index: &BTreeMap<EdgeId, usize>,
    warnings: &mut Vec<AuditWarning>,
) -> (Option<mesh::Mesh>, bool, bool) {
    if face_ids.is_empty() {
        return (None, false, false);
    }
    let bb = measure::bbox(brep);
    let diag = bb.diagonal();
    if !(diag.is_finite() && diag > 0.0) {
        return (None, false, false);
    }

    let tol_std = (diag * 1e-3).clamp(0.02, 0.25);
    // Keep <= 0.01 mm deflection for typical parts while scaling with diag * 1e-4
    // on meter-scale parts so springrep's per-face point cap is not tripped spuriously.
    let tol_fine = (diag * 0.002).clamp(1e-4, 0.01).max(diag * 1e-4);

    let std_res = tessellate_complete_faces(brep, face_ids, mesh::MeshOptions::within(tol_std));
    let fine_res = tessellate_complete_faces(brep, face_ids, mesh::MeshOptions::new(tol_fine, 0.2));

    let mut has_fatal = false;
    let mut untriangulated: BTreeSet<usize> = BTreeSet::new();

    if let Ok(ref m_std) = std_res {
        untriangulated.extend(faces_with_zero_triangles(m_std, face_ids));
    }
    match &fine_res {
        Ok(m_fine) => {
            untriangulated.extend(faces_with_zero_triangles(m_fine, face_ids));
        }
        Err(err) => {
            let unsupported_with_std_ok =
                matches!(err, springrep::Error::Unsupported(_)) && std_res.is_ok();
            let msg = err.to_string();
            let loc = locate_check_issue(brep, &msg, face_ids, face_index, edge_ids, edge_index);
            if unsupported_with_std_ok {
                warnings.push(AuditWarning {
                    code: "fine_tessellation_skipped".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "fine tessellation (tol {tol_fine:.4} mm) skipped due to kernel point limit (standard tessellation succeeded): {msg}"
                    ),
                    count: Some(1),
                    measured_mm: None,
                    threshold_mm: Some(tol_fine),
                    location_mm: loc.location_mm,
                    bbox_mm: loc.bbox_mm,
                    faces: loc.faces,
                    edges: loc.edges,
                    feature: None,
                });
            } else {
                has_fatal = true;
                warnings.push(AuditWarning {
                    code: "fine_tessellation_failed".into(),
                    severity: AuditSeverity::Error,
                    message: format!("fine tessellation (tol {tol_fine:.4} mm) failed: {msg}"),
                    count: Some(1),
                    measured_mm: None,
                    threshold_mm: Some(tol_fine),
                    location_mm: loc.location_mm,
                    bbox_mm: loc.bbox_mm,
                    faces: loc.faces,
                    edges: loc.edges,
                    feature: None,
                });
            }
        }
    }

    if let Err(ref err) = std_res
        && fine_res.is_err()
    {
        has_fatal = true;
        let msg = err.to_string();
        let loc = locate_check_issue(brep, &msg, face_ids, face_index, edge_ids, edge_index);
        warnings.push(AuditWarning {
            code: "untriangulated_faces".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "standard tessellation (tol {tol_std:.4} mm) failed across {} face(s): {msg}",
                face_ids.len()
            ),
            count: Some(face_ids.len()),
            measured_mm: None,
            threshold_mm: Some(tol_std),
            location_mm: loc.location_mm,
            bbox_mm: loc.bbox_mm,
            faces: loc.faces,
            edges: loc.edges,
            feature: None,
        });
    } else if !untriangulated.is_empty() {
        has_fatal = true;
        let faces: Vec<usize> = untriangulated.into_iter().collect();
        let mut ubbox: Option<[[f64; 3]; 2]> = None;
        let mut first_loc = None;
        for &idx in &faces {
            let fbb = measure::face_bbox(brep, face_ids[idx]);
            merge_bbox(&mut ubbox, &fbb);
            if first_loc.is_none() {
                let c = bbox_center(&fbb);
                if c.iter().all(|v| v.is_finite()) {
                    first_loc = Some(c);
                }
            }
        }
        warnings.push(AuditWarning {
            code: "untriangulated_faces".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "{} face(s) produced zero triangles during tessellation (faces {:?})",
                faces.len(),
                faces.iter().take(8).collect::<Vec<_>>()
            ),
            count: Some(faces.len()),
            measured_mm: None,
            threshold_mm: None,
            location_mm: first_loc,
            bbox_mm: ubbox,
            faces,
            edges: Vec::new(),
            feature: None,
        });
    }

    // Analyze mesh manifoldness & open edges per solid (so touching assembly solids stay isolated).
    let best_mesh = fine_res.as_ref().ok().or(std_res.as_ref().ok());
    let mesh_checked = best_mesh.is_some();
    if let Some(m) = best_mesh {
        let mut face_to_solid: HashMap<FaceId, usize> = HashMap::new();
        for (s_idx, sid) in brep.solid_ids().enumerate() {
            for fid in brep.solid_faces(sid) {
                face_to_solid.insert(fid, s_idx);
            }
        }
        let mut per_solid: BTreeMap<Option<usize>, Vec<([u32; 3], usize)>> = BTreeMap::new();
        for (fid, range) in &m.faces {
            let Some(&fidx) = face_index.get(fid) else {
                continue;
            };
            let bucket = face_to_solid.get(fid).copied();
            let entry = per_solid.entry(bucket).or_default();
            for &tri in &m.triangles[range.clone()] {
                entry.push((tri, fidx));
            }
        }
        let mut findings = MeshTopologyFindings::default();
        for tris in per_solid.values() {
            findings.merge(analyze_mesh_topology(&m.positions, tris));
        }

        if findings.open_edges > 0 {
            has_fatal = true;
            let faces: Vec<usize> = findings.open_faces.into_iter().collect();
            warnings.push(AuditWarning {
                code: "open_mesh_edges".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "tessellated mesh has {} open boundary edge(s) across {} face(s)",
                    findings.open_edges,
                    faces.len()
                ),
                count: Some(findings.open_edges),
                measured_mm: None,
                threshold_mm: None,
                location_mm: findings.open_mid,
                bbox_mm: findings.open_bbox,
                faces,
                edges: Vec::new(),
                feature: None,
            });
        }
        if findings.non_manifold_edges > 0 {
            has_fatal = true;
            let faces: Vec<usize> = findings.non_manifold_edge_faces.into_iter().collect();
            warnings.push(AuditWarning {
                code: "non_manifold_mesh_edges".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "tessellated mesh has {} non-manifold edge(s) shared by >2 triangles across {} face(s)",
                    findings.non_manifold_edges,
                    faces.len()
                ),
                count: Some(findings.non_manifold_edges),
                measured_mm: None,
                threshold_mm: None,
                location_mm: findings.non_manifold_edge_mid,
                bbox_mm: findings.non_manifold_edge_bbox,
                faces,
                edges: Vec::new(),
                feature: None,
            });
        }
        if findings.non_manifold_vertices > 0 {
            has_fatal = true;
            let faces: Vec<usize> = findings.non_manifold_vertex_faces.into_iter().collect();
            warnings.push(AuditWarning {
                code: "non_manifold_mesh_vertices".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "tessellated mesh has {} non-manifold vertex/vertices with >1 disconnected triangle fan across {} face(s)",
                    findings.non_manifold_vertices,
                    faces.len()
                ),
                count: Some(findings.non_manifold_vertices),
                measured_mm: None,
                threshold_mm: None,
                location_mm: findings.non_manifold_vertex_loc,
                bbox_mm: findings.non_manifold_vertex_bbox,
                faces,
                edges: Vec::new(),
                feature: None,
            });
        }
    }

    (std_res.ok(), has_fatal, mesh_checked)
}

/// Analyze raw STL triangle facets for open boundary edges, non-manifold edges,
/// and non-manifold vertices, returning fatal [`AuditWarning`] entries. When
/// `fallback_reason` is supplied and no topological defect was detected (for
/// example, a self-intersecting or inside-out closed sheet), emits a
/// `solid_invalid` error warning so `audit` never falsely passes.
pub(crate) fn analyze_raw_facets_warnings(
    facets: &[[[f64; 3]; 3]],
    fallback_reason: Option<&str>,
) -> Vec<AuditWarning> {
    let mut warnings = Vec::new();
    if let Some(vert_count) = facets
        .len()
        .checked_mul(3)
        .filter(|&n| u32::try_from(n).is_ok())
    {
        let mut positions = Vec::with_capacity(vert_count);
        let mut tris_with_face = Vec::with_capacity(facets.len());
        for (i, facet) in facets.iter().enumerate() {
            let base = (i * 3) as u32;
            positions.push(Vec3::new(facet[0][0], facet[0][1], facet[0][2]));
            positions.push(Vec3::new(facet[1][0], facet[1][1], facet[1][2]));
            positions.push(Vec3::new(facet[2][0], facet[2][1], facet[2][2]));
            tris_with_face.push(([base, base + 1, base + 2], i));
        }
        let findings = analyze_mesh_topology(&positions, &tris_with_face);
        if findings.open_edges > 0 {
            let faces: Vec<usize> = findings.open_faces.into_iter().take(32).collect();
            warnings.push(AuditWarning {
                code: "open_mesh_edges".into(),
                severity: AuditSeverity::Error,
                message: format!("STL mesh has {} open boundary edge(s)", findings.open_edges),
                count: Some(findings.open_edges),
                measured_mm: None,
                threshold_mm: None,
                location_mm: findings.open_mid,
                bbox_mm: findings.open_bbox,
                faces,
                edges: Vec::new(),
                feature: None,
            });
        }
        if findings.non_manifold_edges > 0 {
            let faces: Vec<usize> = findings
                .non_manifold_edge_faces
                .into_iter()
                .take(32)
                .collect();
            warnings.push(AuditWarning {
                code: "non_manifold_mesh_edges".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "STL mesh has {} non-manifold edge(s) shared by >2 triangles",
                    findings.non_manifold_edges
                ),
                count: Some(findings.non_manifold_edges),
                measured_mm: None,
                threshold_mm: None,
                location_mm: findings.non_manifold_edge_mid,
                bbox_mm: findings.non_manifold_edge_bbox,
                faces,
                edges: Vec::new(),
                feature: None,
            });
        }
        if findings.non_manifold_vertices > 0 {
            let faces: Vec<usize> = findings
                .non_manifold_vertex_faces
                .into_iter()
                .take(32)
                .collect();
            warnings.push(AuditWarning {
                code: "non_manifold_mesh_vertices".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "STL mesh has {} non-manifold vertex/vertices with >1 disconnected triangle fan",
                    findings.non_manifold_vertices
                ),
                count: Some(findings.non_manifold_vertices),
                measured_mm: None,
                threshold_mm: None,
                location_mm: findings.non_manifold_vertex_loc,
                bbox_mm: findings.non_manifold_vertex_bbox,
                faces,
                edges: Vec::new(),
                feature: None,
            });
        }
    }
    if warnings.is_empty()
        && let Some(reason) = fallback_reason
    {
        warnings.push(AuditWarning {
            code: "solid_invalid".into(),
            severity: AuditSeverity::Error,
            message: format!("STL mesh is not a valid closed solid: {reason}"),
            count: Some(1),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
    }
    warnings
}

#[cfg(any(feature = "ap242", feature = "survey"))]
fn audit_step_with_haecceity(
    brep: &Brep,
    face_index: &BTreeMap<FaceId, usize>,
    edge_index: &BTreeMap<EdgeId, usize>,
    bytes: &[u8],
    springrep_mesh_checked: bool,
    warnings: &mut Vec<AuditWarning>,
) -> bool {
    let Ok(part) = haecceity::step::read_step(bytes) else {
        return false;
    };
    let mut fatal = false;
    // Only fall back to haecceity open-edge meshing when springrep::mesh could not
    // produce a mesh; when springrep::mesh already verified a watertight mesh (0 open edges),
    // do not override it with false-positive haecceity open_mesh_edges on tolerant STEP solids.
    if !springrep_mesh_checked {
        let meshes = part.mesh(0.25, 0.35);
        let open = haecceity::mesh::open_edges(&meshes);
        let total_open: usize = open.iter().copied().sum();
        if total_open > 0 {
            fatal = true;
            let affected_faces: Vec<usize> = open
                .iter()
                .enumerate()
                .filter_map(|(i, &count)| (count > 0).then_some(i))
                .collect();
            let mut obbox: Option<[[f64; 3]; 2]> = None;
            for &fi in &affected_faces {
                if let Some(Ok(fm)) = meshes.get(fi) {
                    for &[x, y, z] in &fm.points {
                        expand_bbox(&mut obbox, Vec3::new(x, y, z));
                    }
                }
            }
            let loc = obbox.map(|[lo, hi]| {
                [
                    clean_zero(0.5 * (lo[0] + hi[0])),
                    clean_zero(0.5 * (lo[1] + hi[1])),
                    clean_zero(0.5 * (lo[2] + hi[2])),
                ]
            });
            warnings.push(AuditWarning {
                code: "open_mesh_edges".into(),
                severity: AuditSeverity::Error,
                message: format!(
                    "tessellated STEP shell has {total_open} open boundary edge(s) across {} face(s)",
                    affected_faces.len()
                ),
                count: Some(total_open),
                measured_mm: None,
                threshold_mm: None,
                location_mm: loc,
                bbox_mm: obbox,
                faces: affected_faces,
                edges: Vec::new(),
                feature: None,
            });
        }
    }
    let solid_ids: Vec<_> = brep.solid_ids().collect();
    for s in 0..part.solids.len() {
        if let Some(gaps) = part.solid_gaps(s) {
            let need_edge = gaps.largest_gap.is_some_and(|g| g > 1e-3);
            let need_corner = gaps.largest_corner_gap.is_some_and(|g| g > 1e-3);
            if !need_edge && !need_corner {
                continue;
            }
            let solid_face_filter: Option<BTreeSet<FaceId>> = if part.solids.len() > 1 {
                solid_ids
                    .get(s)
                    .map(|&sid| brep.solid_faces(sid).into_iter().collect())
            } else {
                None
            };
            let (edge_loc, corner_loc) =
                locate_worst_brep_gaps(brep, face_index, edge_index, solid_face_filter.as_ref());
            if let Some(edge_gap) = gaps.largest_gap
                && edge_gap > 1e-3
            {
                let (loc, bb, faces, edges) = edge_loc
                    .map_or((None, None, Vec::new(), Vec::new()), |g| {
                        (Some(g.location_mm), Some(g.bbox_mm), g.faces, g.edges)
                    });
                warnings.push(AuditWarning {
                    code: "edge_gap".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "solid {s} has edge-to-face gap of {edge_gap:.4} mm (> 0.001 mm)"
                    ),
                    count: Some(1),
                    measured_mm: Some(edge_gap),
                    threshold_mm: Some(1e-3),
                    location_mm: loc,
                    bbox_mm: bb,
                    faces,
                    edges,
                    feature: None,
                });
            }
            if let Some(corner_gap) = gaps.largest_corner_gap
                && corner_gap > 1e-3
            {
                let (loc, bb, faces, edges) = corner_loc
                    .map_or((None, None, Vec::new(), Vec::new()), |g| {
                        (Some(g.location_mm), Some(g.bbox_mm), g.faces, g.edges)
                    });
                warnings.push(AuditWarning {
                    code: "corner_gap".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "solid {s} has vertex-to-edge corner gap of {corner_gap:.4} mm (> 0.001 mm)"
                    ),
                    count: Some(1),
                    measured_mm: Some(corner_gap),
                    threshold_mm: Some(1e-3),
                    location_mm: loc,
                    bbox_mm: bb,
                    faces,
                    edges,
                    feature: None,
                });
            }
        }
    }
    fatal
}

/// Returns `true` if any edge or vertex on `brep` carries a non-finite tolerance
/// or a local tolerance strictly greater than `limit_mm`.
#[cfg(any(feature = "ap242", feature = "survey"))]
fn brep_has_tolerance_above(brep: &Brep, limit_mm: f64) -> bool {
    brep.edge_ids().any(|eid| {
        let t = brep.edge_tolerance(eid);
        !t.is_finite() || t > limit_mm
    }) || brep.vertex_ids().any(|vid| {
        let t = brep.vertex_tolerance(vid);
        !t.is_finite() || t > limit_mm
    })
}

/// Optional per-solid naming and fit-exemption metadata supplied by assembly or STEP callers.
#[derive(Default)]
pub(crate) struct AuditContext<'a> {
    pub solid_names: Option<&'a [Option<String>]>,
    pub fit_exempt_pairs: Option<&'a BTreeSet<(usize, usize)>>,
}

/// Audit a B-rep solid (and optional IR model / STEP bytes) for solid validity,
/// mesh manifoldness, untriangulated faces, thin walls, suspect/tiny fillets,
/// sliver faces, and vanished finishes.
pub(crate) fn audit_brep(
    brep: &Brep,
    model: Option<&Model>,
    raw_step: Option<&[u8]>,
    options: &AuditOptions,
) -> AuditReport {
    audit_brep_with_context(
        brep,
        model,
        raw_step,
        || None,
        false,
        &AuditContext::default(),
        options,
    )
}

/// Audit a B-rep solid, only evaluating `lazy_step` and running `haecceity`'s
/// STEP gap / fallback open-mesh checks when `springrep` could not mesh, found
/// B-rep validity issues, carries local tolerances > `1e-3 mm`, or the caller
/// flagged significant readback healing (`force_haecceity_gaps`).
pub(crate) fn audit_brep_with_lazy_step<F>(
    brep: &Brep,
    model: Option<&Model>,
    raw_step: Option<&[u8]>,
    lazy_step: F,
    force_haecceity_gaps: bool,
    options: &AuditOptions,
) -> AuditReport
where
    F: FnOnce() -> Option<Vec<u8>>,
{
    audit_brep_with_context(
        brep,
        model,
        raw_step,
        lazy_step,
        force_haecceity_gaps,
        &AuditContext::default(),
        options,
    )
}

pub(crate) fn audit_brep_with_context<F>(
    brep: &Brep,
    model: Option<&Model>,
    raw_step: Option<&[u8]>,
    lazy_step: F,
    force_haecceity_gaps: bool,
    ctx: &AuditContext<'_>,
    options: &AuditOptions,
) -> AuditReport
where
    F: FnOnce() -> Option<Vec<u8>>,
{
    let mut warnings = Vec::new();
    let raw_solids = brep.solid_ids().count();
    let solids = outer_solid_count(brep);
    let face_ids: Vec<FaceId> = brep.face_ids().collect();
    let faces = face_ids.len();
    let face_index: BTreeMap<FaceId, usize> = face_ids
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();
    let edge_ids: Vec<EdgeId> = brep.edge_ids().collect();
    let edge_index: BTreeMap<EdgeId, usize> = edge_ids
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();

    // 1. Solid count and per-solid B-rep topological/geometric validity.
    // Validate each solid individually when multiple solids share one B-rep (e.g., assemblies
    // or multi-part STEPs) so touching components are not falsely flagged as self-intersecting,
    // and map per-solid issue & crossing locations directly on each solid's own arena before
    // translating face indices back to `brep`'s global numbering.
    struct LocatedCheckIssue {
        message: String,
        location_mm: Option<[f64; 3]>,
        bbox_mm: Option<[[f64; 3]; 2]>,
        faces: Vec<usize>,
        edges: Vec<usize>,
    }
    struct CrossingRecord {
        faces: Vec<usize>,
        at: [f64; 3],
        depth: f64,
    }
    let (located_issues, crossing_records): (Vec<LocatedCheckIssue>, Vec<CrossingRecord>) =
        if raw_solids <= 1 {
            let issues: Vec<LocatedCheckIssue> = check::check(brep)
                .into_iter()
                .map(|issue| {
                    let loc = locate_check_issue(
                        brep,
                        &issue.message,
                        &face_ids,
                        &face_index,
                        &edge_ids,
                        &edge_index,
                    );
                    LocatedCheckIssue {
                        message: issue.to_string(),
                        location_mm: loc.location_mm,
                        bbox_mm: loc.bbox_mm,
                        faces: loc.faces,
                        edges: loc.edges,
                    }
                })
                .collect();
            // On a sound single-shell solid, `check::check` has already run the full
            // crossing and boundary-meeting scan with no inter-shell touching exemption
            // (`b.face(a).shell == b.face(b).shell`), so `self_crossings` is guaranteed
            // empty. Still run `self_crossings` when `issues` is non-empty (structure
            // errors short-circuit `check`'s crossing pass), when `raw_solids == 0`, or when
            // the solid has extra shells (`shell_ids().count() != 1`).
            let recs = if raw_solids == 1 && issues.is_empty() && brep.shell_ids().count() == 1 {
                Vec::new()
            } else {
                check::self_crossings(brep)
                    .into_iter()
                    .map(|c| {
                        let mut fs = Vec::new();
                        if let Some(&ia) = face_index.get(&c.a) {
                            fs.push(ia);
                        }
                        if let Some(&ib) = face_index.get(&c.b)
                            && !fs.contains(&ib)
                        {
                            fs.push(ib);
                        }
                        fs.sort_unstable();
                        CrossingRecord {
                            faces: fs,
                            at: arr_clean(c.at),
                            depth: c.depth,
                        }
                    })
                    .collect()
            };
            (issues, recs)
        } else if brep.shell_ids().count() == raw_solids
            && brep
                .solid_ids()
                .all(|sid| brep.solid(sid).shells.len() == 1)
            && check::check_each(brep).is_empty()
        {
            // Fast path: `check_each` uses the Brep's soundness memo without cloning each
            // solid via `solids_of`. When every solid is single-shell and `check_each` is
            // clean, every per-solid `check` and `self_crossings` is guaranteed empty.
            (Vec::new(), Vec::new())
        } else {
            let mut issues = Vec::new();
            let mut recs = Vec::new();
            for sid in brep.solid_ids() {
                let global_solid_faces: Vec<(usize, Vec3)> = brep
                    .solid_faces(sid)
                    .into_iter()
                    .filter_map(|fid| {
                        let gidx = *face_index.get(&fid)?;
                        let bb = measure::face_bbox(brep, fid);
                        Some((gidx, (bb.min + bb.max) * 0.5))
                    })
                    .collect();
                let single = springrep::boolean::solids_of(brep, &[sid]);
                let s_face_ids: Vec<FaceId> = single.face_ids().collect();
                let s_face_index: BTreeMap<FaceId, usize> = s_face_ids
                    .iter()
                    .enumerate()
                    .map(|(i, &id)| (id, i))
                    .collect();
                let s_edge_ids: Vec<EdgeId> = single.edge_ids().collect();
                let s_edge_index: BTreeMap<EdgeId, usize> = s_edge_ids
                    .iter()
                    .enumerate()
                    .map(|(i, &id)| (id, i))
                    .collect();
                let map_local_face = |local_idx: usize| -> Option<usize> {
                    let lfid = *s_face_ids.get(local_idx)?;
                    let lbb = measure::face_bbox(&single, lfid);
                    let lcenter = (lbb.min + lbb.max) * 0.5;
                    global_solid_faces
                        .iter()
                        .min_by(|(_, a), (_, b)| {
                            let da = *a - lcenter;
                            let db = *b - lcenter;
                            da.dot(da).total_cmp(&db.dot(db))
                        })
                        .map(|&(gidx, _)| gidx)
                };
                let single_issues = check::check(&single);
                let single_clean = single_issues.is_empty();
                for issue in single_issues {
                    let loc = locate_check_issue(
                        &single,
                        &issue.message,
                        &s_face_ids,
                        &s_face_index,
                        &s_edge_ids,
                        &s_edge_index,
                    );
                    let mut g_fs: Vec<usize> =
                        loc.faces.into_iter().filter_map(&map_local_face).collect();
                    g_fs.sort_unstable();
                    g_fs.dedup();
                    issues.push(LocatedCheckIssue {
                        message: issue.to_string(),
                        location_mm: loc.location_mm,
                        bbox_mm: loc.bbox_mm,
                        faces: g_fs,
                        edges: Vec::new(),
                    });
                }
                if !(single_clean && single.shell_ids().count() == 1) {
                    for c in check::self_crossings(&single) {
                        let mut fs = Vec::new();
                        for fid in [c.a, c.b] {
                            if let Some(&lidx) = s_face_index.get(&fid)
                                && let Some(gidx) = map_local_face(lidx)
                                && !fs.contains(&gidx)
                            {
                                fs.push(gidx);
                            }
                        }
                        fs.sort_unstable();
                        recs.push(CrossingRecord {
                            faces: fs,
                            at: arr_clean(c.at),
                            depth: c.depth,
                        });
                    }
                }
            }
            (issues, recs)
        };

    if solids == 0 {
        let solid_bb = measure::bbox(brep);
        let bb = bbox_pair(&solid_bb);
        let loc = bb.map(|[lo, hi]| {
            [
                clean_zero(0.5 * (lo[0] + hi[0])),
                clean_zero(0.5 * (lo[1] + hi[1])),
                clean_zero(0.5 * (lo[2] + hi[2])),
            ]
        });
        warnings.push(AuditWarning {
            code: "empty_solid".into(),
            severity: AuditSeverity::Error,
            message: "geometry contains no closed solids".into(),
            count: Some(1),
            measured_mm: None,
            threshold_mm: None,
            location_mm: loc,
            bbox_mm: bb,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
    } else if let Some(max_solids) = options.max_solids
        && solids > max_solids
    {
        warnings.push(AuditWarning {
            code: "disconnected_solids".into(),
            severity: AuditSeverity::Warning,
            message: format!(
                "geometry contains {solids} disconnected solids (expected at most {max_solids})"
            ),
            count: Some(solids),
            measured_mm: None,
            threshold_mm: None,
            location_mm: None,
            bbox_mm: None,
            faces: Vec::new(),
            edges: Vec::new(),
            feature: None,
        });
    }

    for issue in located_issues.iter().take(8) {
        warnings.push(AuditWarning {
            code: "solid_invalid".into(),
            severity: AuditSeverity::Error,
            message: format!("B-rep validity issue: {}", issue.message),
            count: Some(1),
            measured_mm: None,
            threshold_mm: None,
            location_mm: issue.location_mm,
            bbox_mm: issue.bbox_mm,
            faces: issue.faces.clone(),
            edges: issue.edges.clone(),
            feature: None,
        });
    }
    if !crossing_records.is_empty() {
        let mut cross_faces = BTreeSet::new();
        let mut cross_bbox: Option<[[f64; 3]; 2]> = None;
        let mut max_depth = 0.0_f64;
        for rec in &crossing_records {
            cross_faces.extend(rec.faces.iter().copied());
            expand_bbox(&mut cross_bbox, Vec3::new(rec.at[0], rec.at[1], rec.at[2]));
            if rec.depth.is_finite() && rec.depth > max_depth {
                max_depth = rec.depth;
            }
        }
        let first_at = crossing_records[0].at;
        warnings.push(AuditWarning {
            code: "self_intersection".into(),
            severity: AuditSeverity::Error,
            message: format!(
                "B-rep has {} self-crossing face pair(s)",
                crossing_records.len()
            ),
            count: Some(crossing_records.len()),
            measured_mm: (max_depth > 0.0).then_some(max_depth),
            threshold_mm: None,
            location_mm: Some(first_at),
            bbox_mm: cross_bbox,
            faces: cross_faces.into_iter().collect(),
            edges: Vec::new(),
            feature: None,
        });
    }

    // 2. Standard + fine tessellation, untriangulated face, and mesh manifoldness checks.
    #[cfg_attr(not(any(feature = "ap242", feature = "survey")), allow(unused_mut))]
    let (cached_std_mesh, mut has_fatal_mesh_errors, mesh_checked) = audit_tessellation_and_mesh(
        brep,
        &face_ids,
        &face_index,
        &edge_ids,
        &edge_index,
        &mut warnings,
    );

    // 3. Haecceity edge/corner gap and fallback open-mesh checks.
    // When `springrep::check::check` passed cleanly, `springrep::mesh` verified a
    // watertight fine/standard mesh, and all local edge/vertex tolerances (plus any
    // caller-reported readback healing) stay <= 1e-3 mm, every edge-to-face and
    // corner gap is already guaranteed <= 1e-3 mm — skip re-exporting and running
    // haecceity's slow NURBS gap projection.
    #[cfg(any(feature = "ap242", feature = "survey"))]
    {
        let needs_haecceity = solids == 0
            || !mesh_checked
            || has_fatal_mesh_errors
            || !located_issues.is_empty()
            || !crossing_records.is_empty()
            || force_haecceity_gaps
            || brep_has_tolerance_above(brep, 1e-3);
        if needs_haecceity {
            let owned_step: Option<Vec<u8>> = if raw_step.is_some() {
                None
            } else {
                lazy_step()
            };
            let bytes_opt = raw_step.or(owned_step.as_deref());
            if let Some(bytes) = bytes_opt {
                has_fatal_mesh_errors |= audit_step_with_haecceity(
                    brep,
                    &face_index,
                    &edge_index,
                    bytes,
                    mesh_checked,
                    &mut warnings,
                );
            }
        }
    }
    #[cfg(not(any(feature = "ap242", feature = "survey")))]
    {
        let _ = (raw_step, lazy_step, force_haecceity_gaps, mesh_checked);
    }

    let solid_valid = solids > 0
        && located_issues.is_empty()
        && crossing_records.is_empty()
        && !has_fatal_mesh_errors;

    // 4. Per-face surface, sliver, and fillet checks.
    let defect_faces: BTreeSet<usize> = warnings
        .iter()
        .filter(|w| w.severity == AuditSeverity::Error)
        .flat_map(|w| w.faces.iter().copied())
        .collect();
    let has_unlocated_fatal_error = warnings
        .iter()
        .any(|w| w.severity == AuditSeverity::Error && w.faces.is_empty());
    let finish_names: BTreeSet<String> = model
        .map(|m| finish_feature_names(m).into_iter().collect())
        .unwrap_or_default();
    let mut surviving_finishes: BTreeSet<String> = BTreeSet::new();

    for (idx, &fid) in face_ids.iter().enumerate() {
        let face = brep.face(fid);
        let mut face_finish: Option<String> = None;
        for name in &face.names {
            let base = name.feature.split('#').next().unwrap_or(&name.feature);
            if finish_names.contains(base) {
                surviving_finishes.insert(base.to_owned());
                face_finish.get_or_insert_with(|| base.to_owned());
            }
        }
        let area = measure::face_area(brep, fid).max(0.0);
        let bb = measure::face_bbox(brep, fid);
        let diag = bb.diagonal();
        let center = bbox_center(&bb);
        let fbbox = bbox_pair(&bb);
        let kind = surface_kind_name(&face.surface);

        // Sliver / degenerate face check (report effective width in mm).
        let tiny_area = area < 1e-4;
        let high_aspect = area < 1.0 && diag > 1e-3 && (diag * diag) / area > 250.0;
        if tiny_area || high_aspect {
            let eff_width_mm = if diag > 1e-9 {
                area / diag
            } else {
                area.sqrt()
            };
            let thresh_mm = if tiny_area { 1e-2 } else { diag / 250.0 };
            warnings.push(AuditWarning {
                code: "sliver_face".into(),
                severity: AuditSeverity::Warning,
                message: format!(
                    "face #{idx} ({kind}) is a sliver or near-degenerate patch (area {area:.5} mm², diag {diag:.3} mm, eff width {eff_width_mm:.5} mm)"
                ),
                count: Some(1),
                measured_mm: Some(eff_width_mm),
                threshold_mm: Some(thresh_mm),
                location_mm: Some(center),
                bbox_mm: fbbox,
                faces: vec![idx],
                edges: Vec::new(),
                feature: face_finish.clone(),
            });
        }

        // Suspect / tiny fillet check.
        match &face.surface {
            Surface::Torus(t) => {
                let degenerate_torus = t.minor >= t.major - 1e-6;
                if degenerate_torus
                    && (defect_faces.contains(&idx)
                        || has_unlocated_fatal_error
                        || torus_patch_is_self_intersecting(brep, fid, t, area))
                {
                    warnings.push(AuditWarning {
                        code: "suspect_fillet".into(),
                        severity: AuditSeverity::Error,
                        message: format!(
                            "face #{idx} (torus) is self-intersecting or degenerate (minor radius {:.4} mm >= major radius {:.4} mm)",
                            t.minor, t.major
                        ),
                        count: Some(1),
                        measured_mm: Some(t.minor),
                        threshold_mm: Some(t.major),
                        location_mm: Some(center),
                        bbox_mm: fbbox,
                        faces: vec![idx],
                        edges: Vec::new(),
                        feature: face_finish.clone(),
                    });
                } else if options.min_fillet_mm > 0.0 && t.minor < options.min_fillet_mm {
                    warnings.push(AuditWarning {
                        code: "suspect_fillet".into(),
                        severity: AuditSeverity::Warning,
                        message: format!(
                            "face #{idx} (torus fillet) has tiny radius {:.4} mm (< {:.3} mm)",
                            t.minor, options.min_fillet_mm
                        ),
                        count: Some(1),
                        measured_mm: Some(t.minor),
                        threshold_mm: Some(options.min_fillet_mm),
                        location_mm: Some(center),
                        bbox_mm: fbbox,
                        faces: vec![idx],
                        edges: Vec::new(),
                        feature: face_finish.clone(),
                    });
                }
            }
            Surface::Cylinder(c)
                if options.min_fillet_mm > 0.0 && c.radius < options.min_fillet_mm =>
            {
                let axis = c.frame.z.unit().unwrap_or(c.frame.z);
                let is_partial_blend = face_finish.is_some()
                    || cylinder_arc_sweep_rad(brep, fid, c.frame.origin, axis)
                        .is_some_and(|sweep| sweep < 175.0_f64.to_radians());
                if is_partial_blend {
                    warnings.push(AuditWarning {
                        code: "suspect_fillet".into(),
                        severity: AuditSeverity::Warning,
                        message: format!(
                            "face #{idx} (cylindrical fillet) has tiny radius {:.4} mm (< {:.3} mm)",
                            c.radius, options.min_fillet_mm
                        ),
                        count: Some(1),
                        measured_mm: Some(c.radius),
                        threshold_mm: Some(options.min_fillet_mm),
                        location_mm: Some(center),
                        bbox_mm: fbbox,
                        faces: vec![idx],
                        edges: Vec::new(),
                        feature: face_finish.clone(),
                    });
                }
            }
            _ => {}
        }
    }

    // 5. Vanished finish check (a declared fillet/chamfer with zero surviving faces).
    if let Some(m) = model {
        for fname in finish_feature_names(m) {
            if !surviving_finishes.contains(&fname) {
                warnings.push(AuditWarning {
                    code: "vanished_finish".into(),
                    severity: AuditSeverity::Warning,
                    message: format!(
                        "finish '{fname}' has no surviving faces in the final solid (possibly removed by a later cut)"
                    ),
                    count: Some(1),
                    measured_mm: None,
                    threshold_mm: None,
                    location_mm: None,
                    bbox_mm: None,
                    faces: Vec::new(),
                    edges: Vec::new(),
                    feature: Some(fname),
                });
            }
        }
    }

    // 6. Strictly intra-solid thin-wall check and inter-solid proximity summary (#335, #336).
    let outer_solids = partition_outer_solids(brep);
    let single_breps = extract_single_breps(brep, &outer_solids);
    let min_wall = measure_min_wall_with_solids(
        brep,
        cached_std_mesh.as_ref(),
        &outer_solids,
        &single_breps,
        &face_index,
        ctx.solid_names,
    );
    if options.min_wall_mm > 0.0
        && let Some(ref wall) = min_wall
        && wall.min_thickness_mm + 1e-6 < options.min_wall_mm
    {
        let mid = [
            0.5 * (wall.points_mm[0][0] + wall.points_mm[1][0]),
            0.5 * (wall.points_mm[0][1] + wall.points_mm[1][1]),
            0.5 * (wall.points_mm[0][2] + wall.points_mm[1][2]),
        ];
        let mut wbb = None;
        expand_bbox(
            &mut wbb,
            Vec3::new(
                wall.points_mm[0][0],
                wall.points_mm[0][1],
                wall.points_mm[0][2],
            ),
        );
        expand_bbox(
            &mut wbb,
            Vec3::new(
                wall.points_mm[1][0],
                wall.points_mm[1][1],
                wall.points_mm[1][2],
            ),
        );
        let solid_ctx = match (wall.solid, wall.solid_name.as_deref()) {
            (Some(idx), Some(name)) => format!(" in solid {idx} ('{name}')"),
            (Some(idx), None) if solids > 1 => format!(" in solid {idx}"),
            _ => String::new(),
        };
        warnings.push(AuditWarning {
            code: "thin_wall".into(),
            severity: AuditSeverity::Warning,
            message: format!(
                "minimum wall thickness is {:.4} mm (< {:.3} mm){solid_ctx} between faces #{} and #{}",
                wall.min_thickness_mm, options.min_wall_mm, wall.faces[0], wall.faces[1]
            ),
            count: Some(1),
            measured_mm: Some(wall.min_thickness_mm),
            threshold_mm: Some(options.min_wall_mm),
            location_mm: Some(mid),
            bbox_mm: wbb,
            faces: wall.faces.to_vec(),
            edges: Vec::new(),
            feature: None,
        });
    }

    let proximity = audit_inter_solid_proximity(
        &outer_solids,
        &single_breps,
        ctx.solid_names,
        options.check_interpenetration,
        ctx.fit_exempt_pairs,
        &mut warnings,
    );

    let topology = topology_from_outer_solids(
        brep,
        &outer_solids,
        cached_std_mesh.as_ref(),
        ctx.solid_names,
    );
    let passed = warnings.is_empty();
    AuditReport {
        passed,
        solid_valid,
        solids,
        faces,
        topology,
        min_wall,
        inter_solid_min_clearance_mm: proximity.min_clearance_mm,
        touching_pairs: proximity.touching_pairs,
        interfering_pairs: proximity.interfering_pairs,
        warnings,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compile, parse};

    #[test]
    fn separated_parallel_faces_in_notched_plate() {
        // Six by four plate, 0.7 thick, with a two by two notch from the right:
        // volume = (24 - 4) * 0.7 = 14; opposing plate faces are 0.7 apart.
        let model = compile(
            &parse(
                r#"partdown 2 part "Notched" {
                sketch s on xy { p = rect(6, 4) - rect(4, 2, center:[3,0]) }
                body = extrude(s, 0.7)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert!((measure::volume(model.solid()) - 14.0).abs() < 1e-9);
        let rep = model.audit(&AuditOptions::default());
        let wall = rep.min_wall.unwrap();
        assert_eq!(wall.method, "analytic_plane_pair");
        assert!((wall.min_thickness_mm - 0.7).abs() < 1e-9);
        assert!(((wall.points_mm[0][2] - wall.points_mm[1][2]).abs() - 0.7).abs() < 1e-9);
        assert_eq!(wall.solid, Some(0));
    }

    #[test]
    fn planar_target_prefilter_preserves_exact_search_on_original_plate() {
        let model = compile(
            &parse(
                r#"partdown 2 part "Plate" {
                sketch s on xy { p = rect(6, 4, center:[-3, 2]) }
                body = extrude(s, 0.7)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let brep = model.solid();
        let mut rejected = 0;
        let mut eligible = 0;
        for fid in brep.face_ids() {
            let Surface::Plane(plane) = &brep.face(fid).surface else {
                continue;
            };
            let bb = measure::face_bbox(brep, fid);
            let target = PlaneFace {
                id: fid,
                idx: 0,
                origin: plane.frame.origin,
                normal: plane.frame.z,
                bb,
                samples: Vec::new(),
            };
            let center = measure::face_centroid(brep, fid);
            for u in [-100.0, -4.0, -3.0, -2.0, 0.0, 2.0, 3.0, 4.0, 100.0] {
                for v in [-100.0, -2.0, 0.0, 2.0, 100.0] {
                    for off in [0.0, 1e-8, 1e-4, 2e-4] {
                        let pt =
                            center + plane.frame.x * u + plane.frame.y * v + plane.frame.z * off;
                        let hit = measure::face_at(brep, pt);
                        let old_match = hit.is_some_and(|(id, dist)| id == fid && dist <= 1e-4);
                        if !target.may_be_wall_target(brep, pt) {
                            assert!(!old_match, "rejected exact target: {pt:?}");
                            rejected += 1;
                        }
                        eligible += usize::from(old_match);
                    }
                }
            }
        }
        // Off-plane probes rule out whole-solid searches, while the plate
        // interiors and boundary probes still use the exact lookup.
        assert!(rejected > 200);
        assert!(eligible > 0);
    }

    #[test]
    fn measures_exact_analytic_walls_for_plate_tube_edge_hole_and_web() {
        // 1. Thin plate: 20 x 15 x 0.6 mm -> min_wall = 0.6 mm.
        let plate = compile(
            &parse(r#"partdown 2 part "Plate" { sketch s on xy { p = rect(20, 15) } b = extrude(s, 0.6) }"#).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep = plate.audit(&AuditOptions::default());
        let w = rep.min_wall.as_ref().unwrap();
        assert!(
            (w.min_thickness_mm - 0.6).abs() < 1e-6,
            "expected 0.6 mm plate wall, got {}",
            w.min_thickness_mm
        );
        assert!(rep.warnings.iter().any(|x| x.code == "thin_wall"));

        // 2. Hollow tube: R_out = 10, R_in = 9.5 -> radial wall = 0.5 mm (height 12 mm).
        let tube = compile(
            &parse(r#"partdown 2 part "Tube" { sketch s on xy { p = circle(r: 10) - circle(r: 9.5) } b = extrude(s, 12) }"#).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_t = tube.audit(&AuditOptions::default());
        let wt = rep_t.min_wall.as_ref().unwrap();
        assert!(
            (wt.min_thickness_mm - 0.5).abs() < 1e-6,
            "expected 0.5 mm tube wall, got {}",
            wt.min_thickness_mm
        );
        assert_eq!(wt.method, "analytic_concentric_cylinder");

        // 3. Hole near plate edge: 20 x 20 x 10 block, d=6 hole (r=3) at x=6.4 -> edge wall = 10 - 6.4 - 3 = 0.6 mm.
        let edge_hole = compile(
            &parse(
                r#"partdown 2 part "EdgeHole" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                h = hole(b.top, at: [6.4, 0], d: 6)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_eh = edge_hole.audit(&AuditOptions::default());
        let weh = rep_eh.min_wall.as_ref().unwrap();
        assert!(
            (weh.min_thickness_mm - 0.6).abs() < 1e-6,
            "expected 0.6 mm hole-to-edge wall, got {}",
            weh.min_thickness_mm
        );
        assert_eq!(weh.method, "analytic_hole_to_plane");

        // 4. Two close holes: 30 x 20 x 10 block, d=6 holes at x = -3.25 and +3.25 -> web = 6.5 - 6 = 0.5 mm.
        let two_holes = compile(
            &parse(
                r#"partdown 2 part "Web" {
                sketch s on xy { p = rect(30, 20) }
                b = extrude(s, 10)
                h = hole(b.top, at: [[-3.25, 0], [3.25, 0]], d: 6)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_web = two_holes.audit(&AuditOptions::default());
        let wweb = rep_web.min_wall.as_ref().unwrap();
        assert!(
            (wweb.min_thickness_mm - 0.5).abs() < 1e-6,
            "expected 0.5 mm hole-to-hole web, got {}",
            wweb.min_thickness_mm
        );
        assert_eq!(wweb.method, "analytic_hole_to_hole");

        // 5. Single-face convex pin: d = 0.4 mm, h = 15 mm -> diameter 0.4 mm is detected via inward raycast.
        let pin = compile(
            &parse(
                r#"partdown 2 part "ThinPin" {
                sketch s on xy { p = circle(d: 0.4) }
                b = extrude(s, 15)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_pin = pin.audit(&AuditOptions::default());
        let wpin = rep_pin.min_wall.as_ref().unwrap();
        assert!(
            (wpin.min_thickness_mm - 0.4).abs() < 1e-5,
            "expected 0.4 mm pin diameter, got {}",
            wpin.min_thickness_mm
        );
        assert!(rep_pin.warnings.iter().any(|x| x.code == "thin_wall"));
    }

    #[test]
    fn audit_flags_tiny_fillet_vanished_finish_and_clean_part() {
        // Tiny fillet radius 0.1 mm (< default 0.15 mm) triggers suspect_fillet.
        let tiny_fillet = compile(
            &parse(
                r#"partdown 2 part "TinyFillet" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                f = fillet(edges(b.top, b.sides), 0.1)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep = tiny_fillet.audit(&AuditOptions::default());
        assert!(
            rep.warnings.iter().any(|w| w.code == "suspect_fillet"),
            "expected suspect_fillet warning, got: {:?}",
            rep.warnings
        );

        // Vanished finish: fillet on top cap subsequently shaved off by a top cut.
        let vanished = compile(
            &parse(
                r#"partdown 2 part "Vanished" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                f = fillet(edges(b.top, b.sides), 1)
                sketch shave on xy(11) { q = rect(24, 24) }
                c = cut(shave, depth: 3)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_v = vanished.audit(&AuditOptions::default());
        assert!(
            rep_v
                .warnings
                .iter()
                .any(|w| w.code == "vanished_finish" && w.feature.as_deref() == Some("f")),
            "expected vanished_finish warning, got: {:?}",
            rep_v.warnings
        );

        // Clean thick filleted block passes audit with zero warnings.
        let clean = compile(
            &parse(
                r#"partdown 2 part "Clean" {
                sketch s on xy { p = rect(20, 20) }
                b = extrude(s, 10)
                f = fillet(edges(b.top, b.sides), 1.5)
            }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_c = clean.audit(&AuditOptions::default());
        assert!(
            rep_c.passed,
            "expected clean audit, got: {:?}",
            rep_c.warnings
        );
        assert!(rep_c.solid_valid);
    }

    fn box_tris(
        lo: Vec3,
        hi: Vec3,
        base_pos: &mut Vec<Vec3>,
        face_base: usize,
    ) -> Vec<([u32; 3], usize)> {
        let p = [
            Vec3::new(lo.x, lo.y, lo.z), // 0
            Vec3::new(hi.x, lo.y, lo.z), // 1
            Vec3::new(hi.x, hi.y, lo.z), // 2
            Vec3::new(lo.x, hi.y, lo.z), // 3
            Vec3::new(lo.x, lo.y, hi.z), // 4
            Vec3::new(hi.x, lo.y, hi.z), // 5
            Vec3::new(hi.x, hi.y, hi.z), // 6
            Vec3::new(lo.x, hi.y, hi.z), // 7
        ];
        let o = base_pos.len() as u32;
        base_pos.extend_from_slice(&p);
        let quads: [([u32; 4], usize); 6] = [
            ([0, 3, 2, 1], face_base),     // -Z
            ([4, 5, 6, 7], face_base + 1), // +Z
            ([0, 1, 5, 4], face_base + 2), // -Y
            ([2, 3, 7, 6], face_base + 3), // +Y
            ([0, 4, 7, 3], face_base + 4), // -X
            ([1, 2, 6, 5], face_base + 5), // +X
        ];
        let mut tris = Vec::with_capacity(12);
        for ([a, b, c, d], fidx) in quads {
            tris.push(([o + a, o + b, o + c], fidx));
            tris.push(([o + a, o + c, o + d], fidx));
        }
        tris
    }

    #[test]
    fn mesh_topology_detects_pinched_edge_pinched_vertex_open_shell_and_untriangulated_face() {
        // (a1) Two cubes sharing one edge along x=10, y=10, z in [0,10]: non-manifold edge + vertices.
        let mut pos = Vec::new();
        let mut tris = box_tris(Vec3::new(0., 0., 0.), Vec3::new(10., 10., 10.), &mut pos, 0);
        tris.extend(box_tris(
            Vec3::new(10., 10., 0.),
            Vec3::new(20., 20., 10.),
            &mut pos,
            6,
        ));
        let f_edge = analyze_mesh_topology(&pos, &tris);
        assert_eq!(f_edge.open_edges, 0);
        assert_eq!(f_edge.non_manifold_edges, 1);
        assert_eq!(f_edge.non_manifold_edge_mid, Some([10.0, 10.0, 5.0]));
        assert_eq!(f_edge.non_manifold_vertices, 2);
        assert!(f_edge.non_manifold_vertex_loc.is_some());

        // (a2) Two cubes touching at a single corner vertex (10, 10, 10): non-manifold vertex only.
        let mut pos_v = Vec::new();
        let mut tris_v = box_tris(
            Vec3::new(0., 0., 0.),
            Vec3::new(10., 10., 10.),
            &mut pos_v,
            0,
        );
        tris_v.extend(box_tris(
            Vec3::new(10., 10., 10.),
            Vec3::new(20., 20., 20.),
            &mut pos_v,
            6,
        ));
        let f_vert = analyze_mesh_topology(&pos_v, &tris_v);
        assert_eq!(f_vert.open_edges, 0);
        assert_eq!(f_vert.non_manifold_edges, 0);
        assert_eq!(f_vert.non_manifold_vertices, 1);
        assert_eq!(f_vert.non_manifold_vertex_loc, Some([10.0, 10.0, 10.0]));

        // (b) Cube missing its +Z face (face 1): 4 open boundary edges around z=10.
        let mut pos_o = Vec::new();
        let tris_o: Vec<_> = box_tris(
            Vec3::new(0., 0., 0.),
            Vec3::new(10., 10., 10.),
            &mut pos_o,
            0,
        )
        .into_iter()
        .filter(|&(_, fidx)| fidx != 1)
        .collect();
        let f_open = analyze_mesh_topology(&pos_o, &tris_o);
        assert_eq!(f_open.open_edges, 4);
        assert_eq!(f_open.non_manifold_edges, 0);
        assert_eq!(f_open.non_manifold_vertices, 0);
        let [lo, hi] = f_open.open_bbox.expect("open bbox");
        assert!((lo[2] - 10.0).abs() < 1e-9 && (hi[2] - 10.0).abs() < 1e-9);
        assert!((lo[0] - 0.0).abs() < 1e-9 && (hi[0] - 10.0).abs() < 1e-9);

        // (c) Untriangulated face detection: drop triangles of face #2 from a real cube mesh.
        let block = compile(
            &parse(r#"partdown 2 part "Cube" { sketch s on xy { p = rect(10, 10) } b = extrude(s, 10) }"#).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let brep = block.solid();
        let face_ids: Vec<FaceId> = brep.face_ids().collect();
        let mut m = mesh::tessellate(brep, &mesh::MeshOptions::within(0.1)).unwrap();
        assert!(faces_with_zero_triangles(&m, &face_ids).is_empty());
        // Zero out the triangle range of face #2 to simulate an untriangulated degenerate face.
        let target_fid = face_ids[2];
        for (fid, range) in &mut m.faces {
            if *fid == target_fid {
                *range = 0..0;
            }
        }
        let missing = faces_with_zero_triangles(&m, &face_ids);
        assert_eq!(missing.into_iter().collect::<Vec<_>>(), vec![2]);
    }

    #[test]
    fn pinched_non_manifold_edge_within_10_microns_is_detected_without_merging_wider_gaps() {
        // Two cubes whose shared edge is separated by 5e-6 mm (a pinched tolerant seam):
        // must be flagged as non_manifold_mesh_edges + non_manifold_mesh_vertices with 0 open edges.
        let mut pos_pinch = Vec::new();
        let mut tris_pinch = box_tris(
            Vec3::new(0., 0., 0.),
            Vec3::new(10., 10., 10.),
            &mut pos_pinch,
            0,
        );
        tris_pinch.extend(box_tris(
            Vec3::new(10. + 5e-6, 10., 0.),
            Vec3::new(20. + 5e-6, 20., 10.),
            &mut pos_pinch,
            6,
        ));
        let f_pinch = analyze_mesh_topology(&pos_pinch, &tris_pinch);
        assert_eq!(f_pinch.open_edges, 0);
        assert_eq!(
            f_pinch.non_manifold_edges, 1,
            "expected pinched 5e-6 mm seam to be detected as non-manifold edge"
        );
        assert_eq!(f_pinch.non_manifold_vertices, 2);
        let mid = f_pinch.non_manifold_edge_mid.expect("pinch midpoint");
        assert!((mid[0] - 10.0).abs() < 1e-4);
        assert!((mid[1] - 10.0).abs() < 1e-4);
        assert!((mid[2] - 5.0).abs() < 1e-4);

        // Two cubes separated by 5e-5 mm (> 1e-5 mm intentional clearance):
        // must NOT be falsely merged into a non-manifold edge.
        let mut pos_clear = Vec::new();
        let mut tris_clear = box_tris(
            Vec3::new(0., 0., 0.),
            Vec3::new(10., 10., 10.),
            &mut pos_clear,
            0,
        );
        tris_clear.extend(box_tris(
            Vec3::new(10. + 5e-5, 10., 0.),
            Vec3::new(20. + 5e-5, 20., 10.),
            &mut pos_clear,
            6,
        ));
        let f_clear = analyze_mesh_topology(&pos_clear, &tris_clear);
        assert_eq!(f_clear.open_edges, 0);
        assert_eq!(f_clear.non_manifold_edges, 0);
        assert_eq!(f_clear.non_manifold_vertices, 0);
    }

    #[test]
    fn topology_summary_matches_cube_through_holes_blind_holes_and_voids() {
        // 1. Solid cube: 1 solid, genus 0, 0 voids, 6 faces.
        let cube = compile(
            &parse(
                r#"partdown 2 part "Cube" {
                    sketch s on xy { r = rect(10, 10) }
                    b = extrude(s, 10)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let t_cube = cube.topology();
        assert_eq!(t_cube.solids, 1);
        assert_eq!(t_cube.shells, 1);
        assert_eq!(t_cube.genus, 0);
        assert_eq!(t_cube.voids, 0);
        assert_eq!(t_cube.per_solid.len(), 1);
        assert_eq!(t_cube.per_solid[0].name, None);
        assert_eq!(t_cube.per_solid[0].genus, 0);
        assert_eq!(t_cube.per_solid[0].voids, 0);
        assert_eq!(t_cube.per_solid[0].faces, 6);
        assert!((t_cube.per_solid[0].volume_mm3 - 1000.0).abs() < 1e-6);
        assert_eq!(t_cube.per_solid[0].bbox_min_mm, [-5.0, -5.0, 0.0]);
        assert_eq!(t_cube.per_solid[0].bbox_max_mm, [5.0, 5.0, 10.0]);

        // 2. Plate with 1 through-hole: genus 1, 0 voids.
        let one_hole = compile(
            &parse(
                r#"partdown 2 part "OneHole" {
                    sketch s on xy { r = rect(20, 20) }
                    plate = extrude(s, 6)
                    h = hole(plate.top, at: [[0, 0]], d: 5)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let t_one = one_hole.topology();
        assert_eq!(t_one.solids, 1);
        assert_eq!(t_one.genus, 1);
        assert_eq!(t_one.voids, 0);
        assert_eq!(t_one.per_solid[0].genus, 1);

        // 3. Plate with 3 through-holes + 2 blind holes: genus 3, 0 voids.
        let mixed = compile(
            &parse(
                r#"partdown 2 part "Mixed" {
                    sketch s on xy { r = rect(50, 30) }
                    plate = extrude(s, 8)
                    thru = hole(plate.top, at: [[-15, 0], [0, 0], [15, 0]], d: 4)
                    blind = hole(plate.top, at: [[-10, 8], [10, 8]], d: 5, depth: 4)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let t_mixed = mixed.topology();
        assert_eq!(t_mixed.solids, 1);
        assert_eq!(t_mixed.genus, 3);
        assert_eq!(t_mixed.voids, 0);
        assert_eq!(t_mixed.per_solid[0].genus, 3);

        // 4. Hollow box with internal void: genus 0, voids 1.
        let hollow = compile(
            &parse(
                r#"partdown 2 part "Hollow" {
                    sketch s on xy { r = rect(14, 12) }
                    stock = extrude(s, 10)
                    c = shell(wall: 2)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let t_hollow = hollow.topology();
        assert_eq!(t_hollow.solids, 1);
        assert_eq!(t_hollow.shells, 2);
        assert_eq!(t_hollow.genus, 0);
        assert_eq!(t_hollow.voids, 1);
        assert_eq!(t_hollow.per_solid[0].voids, 1);
        assert_eq!(t_hollow.per_solid[0].genus, 0);
        assert_eq!(t_hollow.per_solid[0].faces, 12);

        // 5. Spherical-limit rolling-ball corner fillet (`corner == fillet_r`, `major == 0`)
        //    must pass audit without false-positive suspect_fillet errors.
        let spherical = compile(
            &parse(
                r#"partdown 2 part "SphereLimit" {
                    sketch s on xy { o = rect(20, 16, corner: 2) }
                    blank = extrude(s, 10)
                    r = fillet(edges(blank.top, blank.sides), 2)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let rep_sph = spherical.audit(&AuditOptions::default());
        assert!(
            rep_sph.passed && !rep_sph.has_errors(),
            "spherical-limit corner fillet should pass audit cleanly: {:?}",
            rep_sph.warnings
        );
    }

    #[test]
    fn valid_degenerate_torus_corner_fillet_passes_audit() {
        // Rounding the top rim of a rounded rectangle with r = 1.5 > corner = 2.0 - 1.5 = 0.5
        // produces valid outer-sheet rolling-ball torus corner patches with major = 0.5 < minor = 1.5.
        let part = compile(
            &parse(
                r#"partdown 2 part "CornerTorus" {
                    sketch s on xy { o = rect(20, 16, corner: 2) }
                    blank = extrude(s, 10)
                    r = fillet(edges(blank.top, blank.sides), 1.5)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let has_deg_torus = part.solid().face_ids().any(|fid| {
            matches!(
                &part.solid().face(fid).surface,
                Surface::Torus(t) if t.minor >= t.major - 1e-6
            )
        });
        assert!(
            has_deg_torus,
            "test fixture must exercise a valid minor >= major torus fillet patch"
        );
        let rep = part.audit(&AuditOptions::default());
        assert!(
            rep.passed,
            "valid rolling-ball corner torus should pass audit cleanly, got warnings: {:?}",
            rep.warnings
        );
        assert!(
            !rep.has_errors(),
            "expected zero error warnings, got: {:?}",
            rep.warnings
        );
    }

    #[test]
    fn audit_skips_lazy_step_on_clean_solid_but_flags_gapped_step() {
        let part = compile(
            &parse(
                r#"partdown 2 part "TightBox" {
                    sketch s on xy { o = rect(20, 10) }
                    b = extrude(s, 6)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();

        let mut lazy_called = false;
        let rep = audit_brep_with_lazy_step(
            part.solid(),
            Some(part.model()),
            None,
            || {
                lazy_called = true;
                part.export_step().ok().map(String::into_bytes)
            },
            false,
            &AuditOptions::default(),
        );
        assert!(rep.passed && rep.solid_valid, "{:?}", rep.warnings);
        assert!(
            !lazy_called,
            "clean exact solid should skip lazy STEP export and haecceity gap projection"
        );

        // Perturb a vertex in exported STEP by 0.005 mm (> 1e-3 mm threshold):
        // LoadedStep::audit must still run gap checks and surface the gap warning.
        let step_text = part.export_step().unwrap();
        let cp_id = step_text
            .lines()
            .find_map(|line| {
                let pos = line.find("VERTEX_POINT(")?;
                let hash = line[pos..].find('#')?;
                let rest = &line[pos + hash..];
                let end = rest.find([')', ',', ' ']).unwrap_or(rest.len());
                Some(rest[..end].to_owned())
            })
            .expect("VERTEX_POINT");
        let prefix = format!("{cp_id}=");
        let mut perturbed = String::with_capacity(step_text.len() + 32);
        let mut done = false;
        for line in step_text.lines() {
            if !done && line.trim_start().starts_with(&prefix) && line.contains("CARTESIAN_POINT") {
                let first = line.find('(').unwrap();
                let second = line[first + 1..].find('(').unwrap();
                let open = first + 1 + second + 1;
                let close = open + line[open..].find(')').unwrap();
                let coords: Vec<f64> = line[open..close]
                    .split(',')
                    .map(|s| s.trim().parse::<f64>().unwrap())
                    .collect();
                perturbed.push_str(&format!(
                    "{}{:.9},{:.9},{:.9}{}\n",
                    &line[..open],
                    coords[0] + 0.005,
                    coords[1],
                    coords[2],
                    &line[close..]
                ));
                done = true;
            } else {
                perturbed.push_str(line);
                perturbed.push('\n');
            }
        }
        assert!(done, "expected VERTEX_POINT CARTESIAN_POINT in STEP");
        let loaded = crate::load_step(perturbed.as_bytes(), "GappedBox").unwrap();
        let rep_gap = loaded.audit(&AuditOptions::default());
        #[cfg(any(feature = "ap242", feature = "survey"))]
        assert!(
            rep_gap
                .warnings
                .iter()
                .any(|w| w.code == "edge_gap" || w.code == "corner_gap"),
            "gapped external STEP must still emit edge_gap/corner_gap warning, got: {:?}",
            rep_gap.warnings
        );
        #[cfg(not(any(feature = "ap242", feature = "survey")))]
        let _ = rep_gap;
    }

    #[test]
    fn topology_distinguishes_outer_shells_voids_and_empty_brep() {
        // 1. Empty B-rep: 0 solids, 0 voids, 0 shells.
        let empty = Brep::default();
        assert_eq!(outer_solid_count(&empty), 0);
        let t_empty = topology_of(&empty);
        assert_eq!(t_empty.solids, 0);
        assert_eq!(t_empty.voids, 0);
        assert_eq!(t_empty.shells, 0);
        assert!(t_empty.per_solid.is_empty());

        // 2. Edge-touching boxes: springrep packs both outer shells into one Solid (`outer == 2`),
        //    which must count as 2 exterior solids and 0 voids (never 1 solid, 1 void).
        let touch = compile(
            &parse(
                r#"partdown 2 part "EdgeTouch" {
                    sketch a on xy { r = rect(10, 10) }
                    one = extrude(a, 10)
                    sketch b on xy { r = move(rect(10, 10), by: [10, 10]) }
                    two = extrude(b, 10)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert_eq!(outer_solid_count(touch.solid()), 2);
        let t_touch = touch.topology();
        assert_eq!(t_touch.solids, 2);
        assert_eq!(t_touch.voids, 0);
        assert_eq!(t_touch.shells, 2);
        assert_eq!(t_touch.per_solid.len(), 2);
        for s in &t_touch.per_solid {
            assert_eq!(s.name, None);
            assert_eq!(s.genus, 0);
            assert_eq!(s.voids, 0);
            assert_eq!(s.faces, 6);
            assert!((s.volume_mm3 - 1000.0).abs() < 1e-6);
        }
    }
}
