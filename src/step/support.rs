//! Intermediate support-solid caching, face topology extraction, and model inspection.
use super::*;

#[derive(Clone, Copy)]
pub(crate) enum DrillPoints<'a> {
    Local(&'a [[f64; 2]]),
    World(&'a [[f64; 3]]),
}

fn face_keys(
    f: &springrep::topo::Face,
    plane: Option<&crate::ir::Frame>,
    m: &Model,
) -> (BTreeSet<String>, Vec<(String, crate::ir::Frame)>) {
    let mut keys = BTreeSet::new();
    let mut revolve_caps = Vec::new();
    for name in &f.names {
        keys.insert(name.to_string());
        let dir = plane.and_then(|p| direction(p.z));
        if let Some(role) = dir {
            keys.insert(format!("{}.{role}", name.feature));
        }
        let alias = match name.face.as_str() {
            "start" if dir.is_none() => Some("bottom"),
            "end" if dir.is_none() => Some("top"),
            "side" => Some("wall"),
            _ => None,
        };
        if let Some(role) = alias {
            keys.insert(format!("{}.{role}", name.feature));
        }
        if let Some(p) = plane
            && let Some(feature) = m.sweeps().find(|s| s.feature == name.feature)
            && let Motion::Revolve {
                direction,
                ref placement,
                ..
            } = feature.motion
        {
            let axis = if let Some(frame) = placement {
                let x = vector(frame.x);
                x * direction[0] + vector(frame.z).cross(x) * direction[1]
            } else {
                vector(feature.plane.world(direction, 0.))
            };
            let dot = axis.dot(vector(p.z));
            if dot.abs() > 1. - 1e-9 {
                let role = dir.unwrap_or(if dot > 0. { "top" } else { "bottom" });
                let key = format!("{}.{role}", name.feature);
                revolve_caps.push((key.clone(), p.clone()));
                keys.insert(key);
            }
        }
    }
    (keys, revolve_caps)
}

struct CoplanarGroup {
    frame: crate::ir::Frame,
    faces: BTreeSet<springrep::topo::FaceId>,
}

fn coplanar_groups(b: &Brep, m: &Model, key: &str) -> Option<Vec<CoplanarGroup>> {
    let mut groups: Vec<CoplanarGroup> = Vec::new();
    let mut matched_any = false;
    for id in b.face_ids() {
        let f = b.face(id);
        let plane = match &f.surface {
            Surface::Plane(p) => Some(crate::ir::Frame {
                origin: array(p.frame.origin),
                x: array(p.frame.x),
                z: array(util::plane_normal(f, p)),
            }),
            _ => None,
        };
        let (keys, _) = face_keys(f, plane.as_ref(), m);
        if !keys.contains(key) {
            continue;
        }
        matched_any = true;
        let frame = plane?;
        let z = vector(frame.z);
        let origin = vector(frame.origin);
        if let Some(group) = groups.iter_mut().find(|g| {
            let gz = vector(g.frame.z);
            (gz - z).norm() <= 1e-12
                && (vector(g.frame.origin) - origin).dot(gz).abs() <= springrep::tol::LINEAR
        }) {
            group.faces.insert(id);
        } else {
            let mut faces = BTreeSet::new();
            faces.insert(id);
            groups.push(CoplanarGroup { frame, faces });
        }
    }
    matched_any.then_some(groups)
}

/// Returns the unique support plane when `b` is a single solid, the named
/// feature is not a subtractive cut/drill (preserving multi-pocket `.floor`
/// sketch ambiguity refusal), and every surviving face fragment matching `key`
/// is planar and coplanar.
pub(super) fn coplanar_support_plane(b: &Brep, m: &Model, key: &str) -> Option<crate::ir::Frame> {
    if b.solid_ids().count() != 1 {
        return None;
    }
    let (feature, _) = key.rsplit_once('.')?;
    let is_subtractive = m.following.iter().any(|op| match op {
        Operation::Sweep(s) => s.feature == feature && s.op == Boolean::Cut,
        Operation::Drill(d) => d.name == feature,
        _ => false,
    });
    if is_subtractive {
        return None;
    }
    let groups = coplanar_groups(b, m, key)?;
    if groups.len() == 1 {
        Some(groups.into_iter().next().unwrap().frame)
    } else {
        None
    }
}

/// Disambiguate a multi-fragment planar support face for drilling by testing
/// which coplanar plane group's trimmed face(s) contain every drill station.
/// When multiple parallel planes with identical outward normal contain all
/// stations on a single solid (e.g. a hollow extrusion whose inner cavity wall
/// shares the same normal direction as the outer wall), select the outermost
/// plane along the outward normal.
fn resolve_drill_plane(
    b: &Brep,
    m: &Model,
    key: &str,
    points: DrillPoints<'_>,
) -> Option<crate::ir::Frame> {
    use crate::ir::Plane;
    if b.solid_ids().count() != 1 {
        return None;
    }
    let count = match points {
        DrillPoints::Local(pts) => pts.len(),
        DrillPoints::World(pts) => pts.len(),
    };
    if count == 0 {
        return None;
    }
    let groups = coplanar_groups(b, m, key)?;
    let mut matching: Vec<&CoplanarGroup> = Vec::new();
    for group in &groups {
        let z = group.frame.z;
        let Some(plane) = [Plane::Xy, Plane::Xz, Plane::Yz]
            .into_iter()
            .find(|p| p.local(z)[2].abs() > 1. - 1e-10)
        else {
            continue;
        };
        let top = plane.local(z)[2] > 0.;
        let w = plane.local(group.frame.origin)[2];
        let all_inside = match points {
            DrillPoints::Local(pts) => pts.iter().all(|&[mut u, mut v]| {
                if !top {
                    if plane == Plane::Xy {
                        v = -v;
                    } else {
                        u = -u;
                    }
                }
                let pt = vector(plane.world([u, v], w));
                measure::face_at(b, pt).is_some_and(|(hit, d)| {
                    d <= springrep::tol::LINEAR && group.faces.contains(&hit)
                })
            }),
            DrillPoints::World(pts) => pts.iter().all(|&p| {
                let [u, v, _] = plane.local(p);
                let pt = vector(plane.world([u, v], w));
                measure::face_at(b, pt).is_some_and(|(hit, d)| {
                    d <= springrep::tol::LINEAR && group.faces.contains(&hit)
                })
            }),
        };
        if all_inside {
            matching.push(group);
        }
    }
    match matching.as_slice() {
        [only] => Some(only.frame.clone()),
        many if many.len() > 1 && b.solid_ids().count() == 1 => {
            let z0 = vector(many[0].frame.z);
            if !many
                .iter()
                .all(|g| (vector(g.frame.z) - z0).norm() <= 1e-12)
            {
                return None;
            }
            let outermost = many.iter().copied().max_by(|a, b_g| {
                vector(a.frame.origin)
                    .dot(z0)
                    .total_cmp(&vector(b_g.frame.origin).dot(z0))
            })?;
            Some(outermost.frame.clone())
        }
        _ => None,
    }
}

fn is_extremity_key(key: &str) -> bool {
    key.ends_with(".top")
        || key.ends_with(".bottom")
        || key.ends_with(".left")
        || key.ends_with(".right")
        || key.ends_with(".front")
        || key.ends_with(".back")
        || key.ends_with(".start")
        || key.ends_with(".end")
}

fn support_model(first: &SweepFeature, following: &[Operation]) -> Model {
    Model {
        first: first.clone(),
        following: following.to_vec(),
        name: String::new(),
        metadata: Default::default(),
        hole: None,
        frames: Default::default(),
        frame_sets: Default::default(),
        parameters: vec![],
        topology: Default::default(),
        evaluated: None,
        pmi: Default::default(),
        checks: Vec::new(),
    }
}
/// Per-compilation cache of already-built sibling `.part` solids so `step::imported`
/// reuses the `Brep` constructed by `Loader::geometry` instead of rebuilding it twice (#206).
#[derive(Default)]
pub(crate) struct SiblingSolids {
    entries: Vec<(u64, Model, Brep, Vec<String>)>,
}

impl SiblingSolids {
    pub(crate) fn insert(&mut self, model: &Model, solid: Brep, warnings: Vec<String>) {
        let hash = crate::cache::model_ir_hash(model);
        if self
            .entries
            .iter()
            .any(|(h, m, _, _)| *h == hash && m == model)
        {
            return;
        }
        self.entries.push((hash, model.clone(), solid, warnings));
    }

    pub(crate) fn get_with_warnings(&self, model: &Model) -> Option<(&Brep, &[String])> {
        let hash = crate::cache::model_ir_hash(model);
        self.entries
            .iter()
            .find(|(h, m, _, _)| *h == hash && m == model)
            .map(|(_, _, b, w)| (b, w.as_slice()))
    }
}

struct CachedPrefix {
    len: usize,
    solid: Brep,
    topology: Option<Topology>,
    scope: crate::cache::CheckpointScope,
    warnings: Vec<(Option<usize>, String)>,
}

/// Caches the intermediate B-rep (and lazily its topology) at a given
/// `following.len()` so consecutive support queries (transverse sketches,
/// drills, ribs) and the final inspection avoid rebuilding the same prefix
/// from scratch. Optionally delegates to an [`IncrementalCache`] for
/// cross-compilation prefix reuse.
pub(crate) struct SupportCache<'a> {
    cached: Option<CachedPrefix>,
    version: crate::LanguageVersion,
    incremental: Option<&'a mut crate::cache::IncrementalCache>,
    pub(crate) siblings: SiblingSolids,
    #[cfg(test)]
    builds: usize,
    #[cfg(test)]
    topo_builds: usize,
}

impl Default for SupportCache<'_> {
    fn default() -> Self {
        Self {
            cached: None,
            version: crate::LanguageVersion::V2,
            incremental: None,
            siblings: SiblingSolids::default(),
            #[cfg(test)]
            builds: 0,
            #[cfg(test)]
            topo_builds: 0,
        }
    }
}

impl<'a> SupportCache<'a> {
    pub(crate) fn with_incremental(
        version: crate::LanguageVersion,
        incremental: Option<&'a mut crate::cache::IncrementalCache>,
    ) -> Self {
        Self {
            cached: None,
            version,
            incremental,
            siblings: SiblingSolids::default(),
            #[cfg(test)]
            builds: 0,
            #[cfg(test)]
            topo_builds: 0,
        }
    }

    pub(crate) fn insert_sibling(&mut self, model: &Model, solid: Brep, warnings: Vec<String>) {
        self.siblings.insert(model, solid, warnings);
    }

    fn ensure_solid(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
    ) -> crate::Result<&Brep> {
        let len = following.len();
        if self.cached.as_ref().is_none_or(|c| c.len != len) {
            let m = support_model(first, following);
            let total = 1 + len;
            let (solid, cached_topo, reused, scope, op_warnings) = build_located_with_cache_opt(
                &m,
                self.version,
                self.incremental.as_deref_mut(),
                false,
                Some(&self.siblings),
            )
            .map_err(|e| e.error)?;
            if let Some(inc) = self.incremental.as_deref_mut() {
                inc.record_support_query(reused == total);
            }
            self.cached = Some(CachedPrefix {
                len,
                solid,
                topology: cached_topo,
                scope,
                warnings: op_warnings,
            });
            #[cfg(test)]
            {
                self.builds += 1;
            }
        }
        Ok(&self.cached.as_ref().unwrap().solid)
    }

    fn ensure_with_topology(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
    ) -> crate::Result<(&Brep, &Topology)> {
        self.ensure_solid(first, following)?;
        let cached = self.cached.as_mut().unwrap();
        if cached.topology.is_none() {
            let m = support_model(first, following);
            let computed = topology(&cached.solid, &m);
            if let Some(inc) = self.incremental.as_deref_mut() {
                inc.attach_topology(self.version, &m, cached.len, cached.scope, &computed);
            }
            cached.topology = Some(computed);
            #[cfg(test)]
            {
                self.topo_builds += 1;
            }
        }
        Ok((&cached.solid, cached.topology.as_ref().unwrap()))
    }

    pub(crate) fn rib_section(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
        plane: crate::ir::Plane,
        mid: f64,
        width: f64,
        ends: [crate::ir::Point; 2],
    ) -> crate::Result<Section> {
        let solid = self.ensure_solid(first, following)?;
        rib::section(solid, plane, mid, width, ends)
    }

    pub(crate) fn unique_plane(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
        key: &str,
    ) -> crate::Result<crate::ir::Frame> {
        let (_, topology) = self.ensure_with_topology(first, following)?;
        topology.face(key).map_err(Error::model)?;
        topology
            .planes
            .get(key)
            .cloned()
            .ok_or_else(|| Error::model(format!("expected planar face {key}")))
    }

    pub(crate) fn plane(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
        key: &str,
        drills: Option<DrillPoints<'_>>,
        witness: Option<[f64; 3]>,
    ) -> crate::Result<crate::ir::Frame> {
        let (solid, t) = self.ensure_with_topology(first, following)?;
        if let Some(pt) = witness {
            return witnessed_plane(solid, key, pt);
        }
        if let Some(&count) = t.faces.get(key)
            && count > 1
        {
            let m = support_model(first, following);
            if let Some(points) = drills {
                if let Some(frame) = resolve_drill_plane(solid, &m, key, points) {
                    return Ok(frame);
                }
            } else if let Some(frame) = coplanar_support_plane(solid, &m, key) {
                return Ok(frame);
            }
        }
        t.face(key).map_err(Error::model)?;
        t.planes
            .get(key)
            .cloned()
            .ok_or_else(|| Error::model(format!("expected planar face {key}")))
    }
    /// Resolve the actual historical face identity of a physical sketch
    /// witness while retaining the independently selected planar frame.
    pub(crate) fn witnessed_sketch_plane(
        &mut self,
        first: &SweepFeature,
        following: &[Operation],
        feature: &str,
        point: [f64; 3],
    ) -> crate::Result<(String, crate::ir::Frame)> {
        let (solid, topology) = self.ensure_with_topology(first, following)?;
        let frame = witnessed_face_plane(solid, feature, None, point)?;
        let (face, _) = measure::face_at(solid, vector(point))
            .ok_or_else(|| Error::model("expected a unique planar sketch support"))?;
        let keys: Vec<_> = solid
            .face(face)
            .names
            .iter()
            .filter(|name| name.feature == feature)
            .map(|name| format!("{feature}.{}", name.face))
            .filter(|key| topology.faces.contains_key(key))
            .collect();
        let [key] = keys.as_slice() else {
            return Err(Error::model(
                "expected a unique planar sketch support identity",
            ));
        };
        Ok((key.clone(), frame))
    }
}

fn face_matches_role(
    face: &springrep::topo::Face,
    p: &springrep::geom::Plane,
    feature: &str,
    role: &str,
    alias: Option<&str>,
) -> bool {
    let normal = array(util::plane_normal(face, p));
    let dir_role = direction(normal);
    let is_directional = matches!(role, "right" | "left" | "front" | "back" | "top" | "bottom");
    face.names.iter().any(|n| {
        if n.feature != feature {
            return false;
        }
        if is_directional {
            dir_role == Some(role) || (dir_role.is_none() && alias.is_some_and(|a| n.face == a))
        } else {
            n.face == role || alias.is_some_and(|a| n.face == a)
        }
    })
}

pub(crate) fn witnessed_face_plane(
    solid: &Brep,
    feature: &str,
    role: Option<&str>,
    point: [f64; 3],
) -> crate::Result<crate::ir::Frame> {
    let p_vec = vector(point);
    let attach = |err: Error| {
        err.with_nearest(crate::inspect::nearest_faces(
            solid,
            point,
            Some(feature),
            5,
        ))
    };
    let (id, d) = measure::face_at(solid, p_vec)
        .ok_or_else(|| attach(Error::model("expected an interior cap witness")))?;
    if d > springrep::tol::LINEAR
        || measure::edge_at(solid, p_vec).is_some_and(|(_, gap)| gap <= springrep::tol::LINEAR)
    {
        return Err(attach(Error::model("expected an interior cap witness")));
    }
    let face = solid.face(id);
    let Surface::Plane(p) = &face.surface else {
        return Err(attach(Error::model("witness is not on a planar face")));
    };
    let matches = match role {
        Some(role) => {
            let alias = match role {
                "top" => Some("end"),
                "bottom" => Some("start"),
                _ => None,
            };
            face_matches_role(face, p, feature, role, alias)
        }
        None => face.names.iter().any(|n| n.feature == feature),
    };
    if !matches {
        return Err(attach(Error::model(if role.is_some() {
            "witness is outside the named cap".to_string()
        } else {
            format!("witness face does not belong to {feature}")
        })));
    }
    Ok(crate::ir::Frame {
        origin: array(p.frame.origin),
        x: array(p.frame.x),
        z: array(util::plane_normal(face, p)),
    })
}

#[derive(Debug, Clone)]
pub(crate) struct ResolvedCylinder {
    pub owner_feature: String,
    pub diameter: f64,
    pub internal: bool,
    pub axis_point: [f64; 3],
    pub axis_dir: [f64; 3],
    pub axial_span: [f64; 2],
    pub faces: Vec<springrep::topo::FaceId>,
}

fn canonical_cylinder_axis(origin: Vec3, axis: Vec3) -> (Vec3, Vec3) {
    let dir = if axis.z < -1e-9
        || (axis.z.abs() <= 1e-9 && axis.y < -1e-9)
        || (axis.z.abs() <= 1e-9 && axis.y.abs() <= 1e-9 && axis.x < 0.0)
    {
        -axis
    } else {
        axis
    };
    let pt = origin - dir * origin.dot(dir);
    (pt, dir)
}

type CylinderKey = (Vec3, Vec3, f64, bool);

fn same_coaxial_cylinder(a: CylinderKey, b: CylinderKey) -> bool {
    let (pa, da, ra, ia) = a;
    let (pb, db, rb, ib) = b;
    if ia != ib || (ra - rb).abs() > 1e-3 || da.cross(db).norm() > 1e-4 {
        return false;
    }
    let diff = pb - pa;
    (diff - da * diff.dot(da)).norm() <= 1e-3
}

fn cylinder_face_axial_span(
    solid: &Brep,
    fid: springrep::topo::FaceId,
    pt: Vec3,
    dir: Vec3,
) -> Option<[f64; 2]> {
    let face = solid.face(fid);
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    for &lp in &face.loops {
        for &co in &solid.lp(lp).coedges {
            let e = solid.edge(solid.coedge(co).edge);
            for vid in [e.start, e.end] {
                let tv = (solid.vertex(vid).point - pt).dot(dir);
                t_min = t_min.min(tv);
                t_max = t_max.max(tv);
            }
            if let Some(curve) = &e.curve {
                let (r0, r1) = e.range;
                for k in 1..4 {
                    let s = r0 + (r1 - r0) * (k as f64 / 4.0);
                    let tv = (curve.eval(s) - pt).dot(dir);
                    t_min = t_min.min(tv);
                    t_max = t_max.max(tv);
                }
            }
        }
    }
    for (sp, _) in measure::face_samples(solid, fid, 16) {
        let tv = (sp - pt).dot(dir);
        t_min = t_min.min(tv);
        t_max = t_max.max(tv);
    }
    (t_min.is_finite() && t_max.is_finite()).then_some([t_min, t_max])
}

fn cylinder_face_distance(solid: &Brep, fid: springrep::topo::FaceId, p: Vec3) -> Option<f64> {
    let face = solid.face(fid);
    let Surface::Cylinder(_) = &face.surface else {
        return None;
    };
    let uv = face.surface.project(p);
    let foot = face.surface.eval(uv.x, uv.y);
    // Cylinders with the same carrier and span can have disjoint angular
    // trims. The orthogonal foot must lie on the actual trimmed face.
    let distance = if matches!(
        measure::face_at(solid, foot),
        Some((hit, gap)) if hit == fid && gap <= springrep::tol::LINEAR
    ) {
        foot.dist(p)
    } else {
        crate::inspect::min_face_loop_edge_dist(solid, fid, p)
    };
    distance.is_finite().then_some(distance)
}

/// Resolve a PMI cylindrical target (named role or `.near([...])` / `.sides.near([...])`)
/// directly against the built B-rep solid.
pub(crate) fn resolve_pmi_cylinder(
    solid: &Brep,
    feature: &str,
    role: Option<&str>,
    near: Option<[f64; 3]>,
    current_body: &str,
) -> crate::Result<ResolvedCylinder> {
    let want_internal = match role {
        Some("wall" | "walls") => Some(true),
        Some("sides") => Some(false),
        _ => None,
    };
    let allow_any_body_feature = near.is_some() && feature == current_body;
    let exact_side_role = role == Some("side");
    let owner_for_face = |fid: springrep::topo::FaceId| -> Option<String> {
        let face = solid.face(fid);
        if allow_any_body_feature {
            if face
                .names
                .iter()
                .any(|n| n.feature == feature && !matches!(n.face.as_str(), "start" | "end"))
            {
                return Some(feature.to_owned());
            }
            face.names
                .iter()
                .find(|n| !matches!(n.face.as_str(), "start" | "end"))
                .map(|n| n.feature.clone())
        } else if face
            .names
            .iter()
            .any(|n| n.feature == feature && !matches!(n.face.as_str(), "start" | "end"))
        {
            Some(feature.to_owned())
        } else {
            None
        }
    };

    let mut candidates = BTreeMap::<springrep::topo::FaceId, (String, CylinderKey)>::new();
    for id in solid.face_ids() {
        let Some(owner) = owner_for_face(id) else {
            continue;
        };
        let face = solid.face(id);
        let Surface::Cylinder(c) = &face.surface else {
            continue;
        };
        let Some(axis) = c.frame.z.unit() else {
            continue;
        };
        let internal = !select::cylinder_outward_sense(solid, id, c.frame.origin, axis);
        if want_internal.is_some_and(|w| internal != w) {
            continue;
        }
        let (pt, dir) = canonical_cylinder_axis(c.frame.origin, axis);
        candidates.insert(id, (owner, (pt, dir, c.radius, internal)));
    }

    // Group coaxial equal-radius faces by shared-edge connectivity so seam-split halves
    // merge into one logical cylinder while collar- or groove-separated journals stay distinct.
    struct CylinderGroup {
        owner: String,
        key: CylinderKey,
        faces: Vec<springrep::topo::FaceId>,
        span: [f64; 2],
    }
    let mut visited = BTreeSet::new();
    let mut groups: Vec<CylinderGroup> = Vec::new();
    for (&seed, (seed_owner, seed_key)) in &candidates {
        if !visited.insert(seed) {
            continue;
        }
        let mut faces = vec![seed];
        let mut queue = std::collections::VecDeque::from([seed]);
        while let Some(cur) = queue.pop_front() {
            for &lp in &solid.face(cur).loops {
                for &co in &solid.lp(lp).coedges {
                    let eid = solid.coedge(co).edge;
                    for &u in solid.edge_uses(eid) {
                        let other = solid.coedge_face(u);
                        if visited.contains(&other) {
                            continue;
                        }
                        let Some((other_owner, other_key)) = candidates.get(&other) else {
                            continue;
                        };
                        if other_owner == seed_owner && same_coaxial_cylinder(*seed_key, *other_key)
                        {
                            visited.insert(other);
                            faces.push(other);
                            queue.push_back(other);
                        }
                    }
                }
            }
        }
        let (pt, dir, _, _) = *seed_key;
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        for &fid in &faces {
            if let Some([f0, f1]) = cylinder_face_axial_span(solid, fid, pt, dir) {
                t_min = t_min.min(f0);
                t_max = t_max.max(f1);
            }
        }
        let span = if t_min.is_finite() && t_max.is_finite() {
            [t_min, t_max]
        } else {
            [0.0, 0.0]
        };
        groups.push(CylinderGroup {
            owner: seed_owner.clone(),
            key: *seed_key,
            faces,
            span,
        });
    }

    let to_resolved = |g: &CylinderGroup| -> ResolvedCylinder {
        let (pt, dir, radius, internal) = g.key;
        ResolvedCylinder {
            owner_feature: g.owner.clone(),
            diameter: 2.0 * radius,
            internal,
            axis_point: array(pt),
            axis_dir: array(dir),
            axial_span: g.span,
            faces: g.faces.clone(),
        }
    };
    let role_suffix = role.map(|r| format!(".{r}")).unwrap_or_default();

    if let Some(point) = near {
        let p = vector(point);
        let attach = |err: Error| {
            err.with_nearest(crate::inspect::nearest_faces(
                solid,
                point,
                (!allow_any_body_feature).then_some(feature),
                5,
            ))
        };
        if let Some((hit_id, dist)) = measure::face_at(solid, p)
            && dist <= springrep::tol::LINEAR
        {
            if let Some(g) = groups.iter().find(|g| g.faces.contains(&hit_id))
                && (!exact_side_role
                    || solid
                        .face(hit_id)
                        .names
                        .iter()
                        .any(|n| n.feature == g.owner && n.face == "side"))
            {
                return Ok(to_resolved(g));
            }
            let hit_face = solid.face(hit_id);
            let belongs =
                allow_any_body_feature || hit_face.names.iter().any(|n| n.feature == feature);
            if belongs {
                if let Surface::Cylinder(c) = &hit_face.surface
                    && let Some(axis) = c.frame.z.unit()
                    && let Some(want) = want_internal
                {
                    let internal =
                        !select::cylinder_outward_sense(solid, hit_id, c.frame.origin, axis);
                    if internal != want {
                        let expected = if want {
                            "an internal bore"
                        } else {
                            "an external shaft"
                        };
                        return Err(attach(Error::model(format!(
                            "{feature}{role_suffix}.near({point:?}) selects a cylindrical face with the wrong sense (expected {expected})"
                        ))));
                    }
                } else if role.is_none() {
                    return Err(attach(Error::model(format!(
                        "{feature}.near({point:?}) does not select a cylindrical face"
                    ))));
                }
            }
        }
        if exact_side_role {
            return Err(attach(Error::model(format!(
                "{feature}.side.near({point:?}) requires an exact witness on the named side"
            ))));
        }
        if groups.is_empty() {
            return Err(attach(Error::model(format!(
                "no surviving cylindrical face for {feature}{role_suffix}"
            ))));
        }
        let mut ranked: Vec<(f64, usize)> = groups
            .iter()
            .enumerate()
            .filter_map(|(idx, g)| {
                let d = g
                    .faces
                    .iter()
                    .filter_map(|&fid| cylinder_face_distance(solid, fid, p))
                    .fold(f64::INFINITY, f64::min);
                d.is_finite().then_some((d, idx))
            })
            .collect();
        ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
        let Some(&(best_d, best_idx)) = ranked.first() else {
            return Err(attach(Error::model(format!(
                "no cylindrical face of {feature}{role_suffix} near {point:?}"
            ))));
        };
        if best_d > 1.0 {
            return Err(attach(Error::model(format!(
                "no cylindrical face of {feature}{role_suffix} near {point:?}"
            ))));
        }
        if let Some(&(second_d, _)) = ranked.get(1)
            && (second_d - best_d).abs() <= 1e-3
        {
            return Err(attach(Error::model(format!(
                "ambiguous cylindrical face of {feature}{role_suffix} near {point:?}"
            ))));
        }
        return Ok(to_resolved(&groups[best_idx]));
    }

    match groups.as_slice() {
        [g] => Ok(to_resolved(g)),
        [] => Err(Error::model(format!(
            "no surviving cylindrical face for {feature}{role_suffix}"
        ))),
        _ => Err(Error::model(format!(
            "ambiguous cylindrical faces for {feature}{role_suffix} (disambiguate with .near([x, y, z]))"
        ))),
    }
}

/// Verify both opposing start/end planar caps of a linear extrusion survive and return
/// their exact perpendicular separation in mm.
pub(crate) fn resolve_extrusion_thickness_caps(
    solid: &Brep,
    feature: &str,
    expected_height: f64,
) -> crate::Result<f64> {
    let find_cap = |suffix: &str| -> crate::Result<(Vec3, Vec3)> {
        let mut found = None;
        for id in solid.face_ids() {
            let face = solid.face(id);
            if !face
                .names
                .iter()
                .any(|n| n.feature == feature && n.face == suffix)
            {
                continue;
            }
            let Surface::Plane(p) = &face.surface else {
                return Err(Error::model(format!(
                    "{feature}.{suffix} is not a planar cap"
                )));
            };
            let n = util::plane_normal(face, p);
            if found.replace((p.frame.origin, n)).is_some() {
                return Err(Error::model(format!("ambiguous face {feature}.{suffix}")));
            }
        }
        found.ok_or_else(|| Error::model(format!("missing face {feature}.{suffix}")))
    };
    let (p_start, n_start) = find_cap("start")?;
    let (p_end, n_end) = find_cap("end")?;
    if n_start.dot(n_end) > -1.0 + 1e-6 {
        return Err(Error::model(format!(
            "{feature}.end caps are not opposing parallel planes"
        )));
    }
    let sep = (p_end - p_start).dot(n_end).abs();
    if !sep.is_finite() || sep <= 0.0 || (sep - expected_height).abs() > 1e-4 {
        return Err(Error::model(format!(
            "{feature}.end cap separation ({sep:.4} mm) does not match extrusion height ({expected_height:.4} mm)"
        )));
    }
    Ok(sep)
}

pub(crate) fn has_surviving_cylinder(
    solid: &Brep,
    feature: &str,
    diameter: f64,
    internal: bool,
) -> bool {
    !surviving_cylinder_faces(solid, feature, diameter, internal).is_empty()
}

pub(crate) fn surviving_cylinder_faces(
    solid: &Brep,
    feature: &str,
    diameter: f64,
    internal: bool,
) -> Vec<springrep::topo::FaceId> {
    solid
        .face_ids()
        .filter(|&id| {
            let face = solid.face(id);
            let owned = face
                .names
                .iter()
                .any(|n| n.feature == feature && !matches!(n.face.as_str(), "start" | "end"));
            if !owned {
                return false;
            }
            let Surface::Cylinder(c) = &face.surface else {
                return false;
            };
            let Some(axis) = c.frame.z.unit() else {
                return false;
            };
            let face_internal = !select::cylinder_outward_sense(solid, id, c.frame.origin, axis);
            face_internal == internal && (c.radius - diameter / 2.).abs() <= springrep::tol::LINEAR
        })
        .collect()
}

fn witnessed_plane(solid: &Brep, key: &str, point: [f64; 3]) -> crate::Result<crate::ir::Frame> {
    let (feature, role) = key
        .rsplit_once('.')
        .ok_or_else(|| Error::model("expected a named face"))?;
    witnessed_face_plane(solid, feature, (role != "near").then_some(role), point)
}

pub(super) fn direction([x, y, z]: [f64; 3]) -> Option<&'static str> {
    let parallel = 1. - 1e-12;
    if x.abs() > parallel {
        Some(if x > 0. { "right" } else { "left" })
    } else if y.abs() > parallel {
        Some(if y > 0. { "back" } else { "front" })
    } else if z.abs() > parallel {
        Some(if z > 0. { "top" } else { "bottom" })
    } else {
        None
    }
}
/// Resolve the whole pattern on the pre-drill solid. A preceding hole in
/// this same pattern must not change the face selected for later centres.
pub(super) fn verify_drill_cap(
    b: &Brep,
    drill: &crate::ir::DrillPattern,
    point: [f64; 3],
    model: &Model,
    op_index: usize,
) -> StepResult<()> {
    use springrep::tol::LINEAR;
    let interior = |p: Vec3| {
        let (id, d) = measure::face_at(b, p)?;
        if d > LINEAR || measure::edge_at(b, p).is_some_and(|(_, gap)| gap <= LINEAR) {
            return None;
        }
        Some(id)
    };
    let (feature, role) = drill
        .support
        .rsplit_once('.')
        .ok_or("expected a cap support")?;
    let selected = interior(vector(point)).ok_or_else(|| {
        Error::kernel("expected an interior cap witness")
            .with_nearest(crate::inspect::nearest_faces(b, point, Some(feature), 5))
    })?;
    let alias = (!drill.coplanar_witness && matches!(role, "top" | "bottom" | "start" | "end"))
        .then_some(if drill.top { "end" } else { "start" });
    let face = b.face(selected);
    let Surface::Plane(p) = &face.surface else {
        return Err(Error::kernel("witness is outside the named cap")
            .with_nearest(crate::inspect::nearest_faces(b, point, Some(feature), 5))
            .into());
    };
    let matches = |f: &springrep::topo::Face, p: &springrep::geom::Plane| {
        if role == "near" {
            f.names.iter().any(|n| n.feature == feature)
        } else {
            face_matches_role(f, p, feature, role, alias)
        }
    };
    if !matches(face, p) {
        return Err(Error::kernel("witness is outside the named cap")
            .with_nearest(crate::inspect::nearest_faces(b, point, Some(feature), 5))
            .into());
    }
    let normal = util::plane_normal(face, p);
    // A named directional support can survive as several disconnected
    // pieces of one physical plane. Historical start/end still match
    // their exact normalized face label, even when the extrusion was
    // reversed. Require the selected identity, not just coplanarity.
    let directional = matches!(role, "top" | "bottom" | "left" | "right" | "front" | "back");
    let selected_role = if face
        .names
        .iter()
        .any(|n| n.feature == feature && n.face == role)
    {
        Some(role)
    } else {
        alias.filter(|&label| {
            face.names
                .iter()
                .any(|n| n.feature == feature && n.face == label)
        })
    };
    let named_fragments = !drill.coplanar_witness
        && (directional || matches!(role, "start" | "end"))
        && drill.centers.len() > 1
        && b.solid_ids().count() == 1;
    let named_matches = |other: &springrep::topo::Face, q: &springrep::geom::Plane| {
        if !named_fragments {
            return false;
        }
        if directional && direction(array(normal)) == Some(role) {
            face_matches_role(other, q, feature, role, None)
        } else {
            selected_role.is_some_and(|role| {
                other
                    .names
                    .iter()
                    .any(|n| n.feature == feature && n.face == role)
            })
        }
    };
    let rejected = || {
        StepError::from(
            Error::kernel("drill centre is outside the selected cap fragment")
                .with_nearest(crate::inspect::nearest_faces(b, point, Some(feature), 5)),
        )
    };
    let hits: Vec<_> = drill
        .centers
        .iter()
        .map(|&center| {
            let center = vector(drill.plane.world(center, drill.start));
            (center, interior(center))
        })
        .collect();
    for &(_, hit) in &hits {
        let same_plane = hit.is_some_and(|id| {
            let other = b.face(id);
            let Surface::Plane(q) = &other.surface else {
                return false;
            };
            let same_identity = if drill.coplanar_witness {
                matches(other, q)
            } else {
                named_matches(other, q)
            };
            same_identity
                && (util::plane_normal(other, q) - normal).norm() <= 1e-12
                && (q.frame.origin - p.frame.origin).dot(normal).abs() <= LINEAR
        });
        if hit != Some(selected) && !same_plane {
            return Err(rejected());
        }
    }
    if named_fragments && hits.iter().any(|&(_, hit)| hit != Some(selected)) {
        if !hits.iter().any(|&(_, hit)| hit == Some(selected)) {
            return Err(rejected());
        }
        // The independently evidenced named pattern crosses distinct
        // original sweep faces. Rebuild the evaluated generating tool
        // on demand, preserving existing behavior for a single face.
        let source = if model.first.feature == feature {
            Some(&model.first)
        } else {
            model.following[..op_index].iter().find_map(|op| match op {
                Operation::Sweep(f) if f.feature == feature => Some(f.as_ref()),
                _ => None,
            })
        }
        .filter(|f| f.op == Boolean::Add && matches!(f.motion, Motion::Linear | Motion::Placed(_)))
        .ok_or_else(rejected)?;
        let stock =
            super::sweep_with_body(source, None, None, None, feature).map_err(|_| rejected())?;
        let original_face = |p: Vec3| {
            let (id, d) = measure::face_at(&stock, p)?;
            let face = stock.face(id);
            let Surface::Plane(plane) = &face.surface else {
                return None;
            };
            (d <= LINEAR
                && !measure::edge_at(&stock, p).is_some_and(|(_, gap)| gap <= LINEAR)
                && (util::plane_normal(face, plane) - normal).norm() <= 1e-12)
                .then_some(id)
        };
        // Require an injective mapping for the entire pattern, not
        // only a pairwise check against the chosen witness. Repeated
        // centers on one final fragment share one original face; two
        // distinct final fragments cannot share the same original face.
        let witness = original_face(vector(point)).ok_or_else(rejected)?;
        let mut original_by_final = BTreeMap::from([(selected, witness)]);
        let mut final_by_original = BTreeMap::from([(witness, selected)]);
        for (center, hit) in hits {
            let final_face = hit.ok_or_else(rejected)?;
            let original = original_face(center).ok_or_else(rejected)?;
            if original_by_final
                .insert(final_face, original)
                .is_some_and(|other| other != original)
                || final_by_original
                    .insert(original, final_face)
                    .is_some_and(|other| other != final_face)
            {
                return Err(rejected());
            }
        }
    }
    Ok(())
}

pub(super) fn topology(b: &Brep, m: &Model) -> Topology {
    let mut t = Topology::default();
    let mut labels = BTreeMap::new();
    let mut parallel_extremes: BTreeMap<String, Option<crate::ir::Frame>> = BTreeMap::new();
    for id in b.face_ids() {
        let f = b.face(id);
        t.face_count += 1;
        if let Surface::Cylinder(c) = &f.surface {
            let z = c.frame.z;
            let q = c.frame.origin - z * c.frame.origin.dot(z);
            t.cylinders.push([c.radius, z.x, z.y, z.z, q.x, q.y, q.z]);
        }
        let plane = if let Surface::Plane(p) = &f.surface {
            Some(crate::ir::Frame {
                origin: array(p.frame.origin),
                x: array(p.frame.x),
                z: array(util::plane_normal(f, p)),
            })
        } else {
            None
        };
        let (keys, revolve_caps) = face_keys(f, plane.as_ref(), m);
        for (key, p) in revolve_caps {
            let entry = t.extremities.entry(key).or_insert_with(|| p.clone());
            if (vector(p.origin) - vector(entry.origin)).dot(vector(p.z)) > 0. {
                *entry = p;
            }
        }
        for key in &keys {
            let count = t.faces.entry(key.clone()).or_default();
            *count += 1;
            // Keep a candidate only as long as every fragment agrees. Once
            // lost, a later plane cannot restore an ambiguous support.
            if *count == 1 {
                if let Some(p) = &plane {
                    t.planes.insert(key.clone(), p.clone());
                    if is_extremity_key(key) {
                        parallel_extremes.insert(key.clone(), Some(p.clone()));
                    }
                }
            } else {
                if let Some(first) = t.planes.get(key)
                    && !plane.as_ref().is_some_and(|p| {
                        let z = vector(first.z);
                        (z - vector(p.z)).norm() <= 1e-12
                            && (vector(first.origin) - vector(p.origin)).dot(z).abs()
                                <= springrep::tol::LINEAR
                    })
                {
                    t.planes.remove(key);
                }
                if let Some(slot) = parallel_extremes.get_mut(key) {
                    match (slot.as_mut(), &plane) {
                        (Some(best), Some(p)) if (vector(best.z) - vector(p.z)).norm() <= 1e-12 => {
                            if (vector(p.origin) - vector(best.origin)).dot(vector(best.z)) > 0. {
                                *best = p.clone();
                            }
                        }
                        _ => *slot = None,
                    }
                }
            }
        }
        labels.insert(id, keys);
    }
    for (key, p) in &t.planes {
        if t.faces[key] > 1
            && (key.ends_with(".top")
                || key.ends_with(".bottom")
                || key.ends_with(".start")
                || key.ends_with(".end"))
        {
            t.extremities
                .entry(key.clone())
                .or_insert_with(|| p.clone());
        }
    }
    if b.solid_ids().count() == 1 {
        for (key, plane) in parallel_extremes {
            if let Some(p) = plane
                && t.faces.get(&key).is_some_and(|&c| c > 1)
            {
                t.extremities.entry(key).or_insert(p);
            }
        }
    }
    t.planes.retain(|k, _| t.faces.get(k) == Some(&1));
    for edge in b.edge_ids() {
        let adjacent: BTreeSet<_> = b
            .edge_uses(edge)
            .iter()
            .map(|c| b.coedge_face(*c))
            .collect();
        let mut pairs = BTreeSet::new();
        for a in &adjacent {
            for z in adjacent.range((std::ops::Bound::Excluded(a), std::ops::Bound::Unbounded)) {
                for x in &labels[a] {
                    for y in &labels[z] {
                        if x != y {
                            pairs.insert((x.min(y).clone(), x.max(y).clone()));
                        }
                    }
                }
            }
        }
        let e = b.edge(edge);
        if e.is_degenerate() {
            continue;
        }
        for key in pairs {
            t.edges
                .entry(key)
                .or_default()
                .push(crate::ir::EdgeLocation {
                    start: array(b.vertex(e.start).point),
                    end: array(b.vertex(e.end).point),
                });
        }
    }
    t
}
#[cfg(test)]
pub(crate) fn inspect(m: &mut Model, cache: SupportCache<'_>) -> Result<Brep, BuildError> {
    inspect_with(m, cache, false).map(|(b, _)| b)
}

pub(crate) type IndexedWarnings = Vec<(Option<usize>, String)>;

pub(crate) fn inspect_with(
    m: &mut Model,
    mut cache: SupportCache<'_>,
    allow_empty: bool,
) -> Result<(Brep, IndexedWarnings), BuildError> {
    let total_steps = 1 + m.following.len();
    let (b, topo, op_warnings) = match cache.cached.take() {
        Some(CachedPrefix {
            len,
            solid,
            topology: cached_topo,
            scope,
            warnings: op_warnings,
        }) if len == m.following.len() && m.hole.is_none() => {
            let topo = cached_topo.unwrap_or_else(|| {
                let t = topology(&solid, m);
                if let Some(inc) = cache.incremental.as_deref_mut() {
                    inc.attach_topology(cache.version, m, len, scope, &t);
                }
                t
            });
            (solid, topo, op_warnings)
        }
        _ => {
            let res = build_located_with_cache_opt(
                m,
                cache.version,
                cache.incremental.as_deref_mut(),
                allow_empty,
                Some(&cache.siblings),
            );
            let (b, cached_topo, _reused, scope, op_warnings) = match res {
                Ok(ok) => ok,
                Err(err) => {
                    if let Some(inc) = cache.incremental.as_deref_mut() {
                        inc.finish_compile(total_steps);
                    }
                    return Err(err);
                }
            };
            let topo = cached_topo.unwrap_or_else(|| {
                let t = topology(&b, m);
                if let Some(inc) = cache.incremental.as_deref_mut() {
                    inc.attach_topology(cache.version, m, m.following.len(), scope, &t);
                }
                t
            });
            (b, topo, op_warnings)
        }
    };
    if let Some(inc) = cache.incremental.as_deref_mut() {
        inc.finish_compile(total_steps);
    }
    m.topology = topo;
    if b.solid_ids().next().is_none() {
        m.evaluated = Some(Measurements {
            dimensions: [0.; 3],
            bbox_min: [0.; 3],
            bbox_max: [0.; 3],
            centroid: [0.; 3],
            volume: 0.,
            solids: 0,
            diameters: Vec::new(),
        });
    } else if !m.following.is_empty()
        || m.first.motion != Motion::Linear
        || crate::audit::outer_solid_count(&b) != 1
        || matches!(
            m.first.section,
            Section::InsetEllipse(..)
                | Section::OrientedEllipses(_)
                | Section::SplinePath(_)
                | Section::PeriodicSpline(_)
                | Section::NotchedRect(..)
                | Section::RectUnion(..)
                | Section::EllipticRegion { .. }
        )
    {
        let bb = measure::bbox(&b);
        let mass = measure::mass_properties(&b);
        m.evaluated = Some(Measurements {
            dimensions: array(bb.max - bb.min),
            bbox_min: array(bb.min),
            bbox_max: array(bb.max),
            centroid: array(mass.centre),
            volume: mass.volume,
            solids: crate::audit::outer_solid_count(&b),
            diameters: Vec::new(),
        });
    }
    Ok((b, op_warnings))
}

#[cfg(test)]
mod support_cache_tests {
    use super::{SupportCache, inspect, support_model};
    use crate::ir::{Boolean, Motion, Operation, Plane, Section, SweepFeature, ThroughHole};
    use springrep::measure;

    fn box_stock() -> SweepFeature {
        SweepFeature {
            feature: "stock".into(),
            sketch: "base".into(),
            profile: "p".into(),
            section: Section::Rectangle {
                width: 20.,
                depth: 10.,
                bore: None,
            },
            plane: Plane::Xy,
            base: 0.,
            height: 6.,
            sweep_dir: 1,
            motion: Motion::Linear,
            op: Boolean::Add,
            support: None,
        }
    }

    fn boss_on_top() -> Operation {
        Operation::Sweep(Box::new(SweepFeature {
            feature: "boss".into(),
            sketch: "top_s".into(),
            profile: "q".into(),
            section: Section::Rectangle {
                width: 6.,
                depth: 6.,
                bore: None,
            },
            plane: Plane::Xy,
            base: 6.,
            height: 4.,
            sweep_dir: 1,
            motion: Motion::Linear,
            op: Boolean::Add,
            support: Some("stock.top".into()),
        }))
    }

    #[test]
    fn reuses_same_prefix_and_invalidates_on_growth() {
        let first = box_stock();
        let mut following = Vec::new();
        let mut cache = SupportCache::default();

        let right = cache
            .plane(&first, &following, "stock.right", None, None)
            .unwrap();
        let left = cache
            .plane(&first, &following, "stock.left", None, None)
            .unwrap();
        let front = cache
            .plane(&first, &following, "stock.front", None, None)
            .unwrap();
        assert_eq!(cache.builds, 1);
        assert!((right.origin[0] - 10.).abs() < 1e-9);
        assert!((left.origin[0] + 10.).abs() < 1e-9);
        assert!((front.origin[1] + 5.).abs() < 1e-9);

        following.push(boss_on_top());
        let boss_right = cache
            .plane(&first, &following, "boss.right", None, None)
            .unwrap();
        let boss_back = cache
            .plane(&first, &following, "boss.back", None, None)
            .unwrap();
        assert_eq!(cache.builds, 2);
        assert!((boss_right.origin[0] - 3.).abs() < 1e-9);
        assert!((boss_back.origin[1] - 3.).abs() < 1e-9);

        // inspect() reuses the cached solid when following.len() matches and hole is None.
        let mut model = support_model(&first, &following);
        let solid = inspect(&mut model, cache).unwrap();
        assert!((measure::volume(&solid) - (20. * 10. * 6. + 6. * 6. * 4.)).abs() < 1e-6);
        assert!(model.topology.face("boss.top").is_ok());
    }

    #[test]
    fn inspect_bypasses_cache_when_hole_present() {
        let first = box_stock();
        let mut cache = SupportCache::default();
        cache.plane(&first, &[], "stock.right", None, None).unwrap();
        assert_eq!(cache.builds, 1);

        let mut model = support_model(&first, &[]);
        model.hole = Some(ThroughHole {
            name: "bore".into(),
            center: [0., 0.],
            diameter: 4.,
        });
        let solid = inspect(&mut model, cache).unwrap();
        let expected = 20. * 10. * 6. - std::f64::consts::PI * 4. * 6.;
        assert!((measure::volume(&solid) - expected).abs() < 1e-4);
        assert!(model.topology.face("bore.wall").is_ok());
    }

    #[test]
    fn rib_section_defers_topology_and_shares_brep_with_plane() {
        let first = box_stock();
        let mut cache = SupportCache::default();

        // A standalone rib query builds the B-rep without computing topology.
        let _ = cache.rib_section(&first, &[], Plane::Yz, 0., 2., [[0., 0.], [2., 2.]]);
        assert_eq!(cache.builds, 1);
        assert_eq!(cache.topo_builds, 0);

        // A subsequent plane query at the same prefix reuses the cached B-rep
        // and computes topology lazily once.
        let right = cache.plane(&first, &[], "stock.right", None, None).unwrap();
        assert_eq!(cache.builds, 1);
        assert_eq!(cache.topo_builds, 1);
        assert!((right.origin[0] - 10.).abs() < 1e-9);
    }

    #[test]
    fn inspect_bypasses_stale_cache_when_following_grows() {
        let first = box_stock();
        let mut cache = SupportCache::default();
        cache.plane(&first, &[], "stock.right", None, None).unwrap();
        assert_eq!(cache.builds, 1);

        let following = vec![boss_on_top()];
        let mut model = support_model(&first, &following);
        let solid = inspect(&mut model, cache).unwrap();
        assert!((measure::volume(&solid) - (20. * 10. * 6. + 6. * 6. * 4.)).abs() < 1e-6);
        assert!(model.topology.face("boss.top").is_ok());
    }
}
