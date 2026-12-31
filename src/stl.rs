//! Direct binary and ASCII STL mesh import and export (#298, #300).

use crate::{
    AuditOptions, AuditReport, ClipAxis, CrossSection, DistanceKind, DistanceQueryReport, Error,
    InspectOptions, InspectReport, RenderOptions, RenderOutput, Result, TopologySummary,
};
use springrep::{math::Vec3, topo::Brep};
use std::{collections::HashMap, fmt::Write as _};

/// Default maximum allowed triangle count when reading an STL mesh (5,000,000 triangles,
/// ~250 MB binary STL). Override via [`StlLoadOptions`], [`crate::CompileOptions`],
/// `--max-triangles`, or `PARTUP_MAX_STL_TRIANGLES`.
pub const DEFAULT_MAX_STL_TRIANGLES: usize = 5_000_000;

/// Options controlling STL mesh parsing and direct loading.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StlLoadOptions {
    /// Maximum allowed triangle count (must be `>= 1`; defaults to
    /// [`DEFAULT_MAX_STL_TRIANGLES`]).
    pub max_triangles: usize,
}

impl Default for StlLoadOptions {
    fn default() -> Self {
        Self {
            max_triangles: DEFAULT_MAX_STL_TRIANGLES,
        }
    }
}

/// Resolve the effective STL triangle limit from an optional explicit override,
/// falling back to `PARTUP_MAX_STL_TRIANGLES` (when set) and then
/// [`DEFAULT_MAX_STL_TRIANGLES`].
pub(crate) fn resolve_max_stl_triangles(explicit: Option<usize>) -> Result<usize> {
    if let Some(limit) = explicit {
        if limit == 0 {
            return Err(Error::usage(
                "maximum STL triangle limit must be a positive integer (>= 1)",
            ));
        }
        return Ok(limit);
    }
    match std::env::var("PARTUP_MAX_STL_TRIANGLES") {
        Ok(raw) => {
            let trimmed = raw.trim();
            let parsed = trimmed
                .parse::<usize>()
                .ok()
                .filter(|&n| n >= 1)
                .ok_or_else(|| {
                    Error::usage(format!(
                        "invalid PARTUP_MAX_STL_TRIANGLES='{raw}': expected a positive integer"
                    ))
                })?;
            Ok(parsed)
        }
        Err(std::env::VarError::NotPresent) => Ok(DEFAULT_MAX_STL_TRIANGLES),
        Err(std::env::VarError::NotUnicode(_)) => Err(Error::usage(
            "invalid PARTUP_MAX_STL_TRIANGLES: value is not valid UTF-8",
        )),
    }
}

fn as_ascii_stl(bytes: &[u8], exact_binary: bool) -> Option<&str> {
    // 1. O(1) prefix check: skip optional UTF-8 BOM and ASCII whitespace, then require
    //    case-insensitive "solid" followed by EOF or ASCII whitespace.
    let mut start = if bytes.starts_with(&[0xEF, 0xBB, 0xBF]) {
        3
    } else {
        0
    };
    while start < bytes.len() && bytes[start].is_ascii_whitespace() {
        start += 1;
    }
    let after = bytes.get(start..)?;
    if after.len() < 5 || !after[..5].eq_ignore_ascii_case(b"solid") {
        return None;
    }
    if after.len() > 5 && !after[5].is_ascii_whitespace() {
        return None;
    }

    // 2. Reject any NUL or non-whitespace C0/DEL control byte, or invalid UTF-8.
    if bytes
        .iter()
        .any(|&b| (b < 0x20 && !matches!(b, b'\t' | b'\n' | b'\r')) || b == 0x7F)
    {
        return None;
    }
    let text = std::str::from_utf8(bytes).ok()?;

    // 3. Disambiguate against binary STLs that happen to start with "solid ".
    if exact_binary {
        let rest = &text[start + 5..];
        for line in rest.split(['\n', '\r']).skip(1) {
            let t = line.trim();
            if t.is_empty() {
                continue;
            }
            let kw = t.split_ascii_whitespace().next().unwrap_or("");
            return (kw.eq_ignore_ascii_case("facet") || kw.eq_ignore_ascii_case("endsolid"))
                .then_some(text);
        }
        return None;
    }
    if bytes.len() < 80 || text.contains(['\n', '\r']) {
        Some(text)
    } else {
        None
    }
}

fn check_triangle_count(count: usize, max_triangles: usize) -> Result<()> {
    if count < 4 {
        return Err(Error::io(format!(
            "STL mesh has {count} triangle(s); a closed 3D solid requires at least 4 triangles"
        )));
    }
    if count > max_triangles {
        return Err(Error::io(format!(
            "STL mesh has {count} triangles, exceeding maximum allowed limit of {max_triangles} triangles (set PARTUP_MAX_STL_TRIANGLES or --max-triangles to increase)"
        )));
    }
    Ok(())
}

fn parse_binary_stl(bytes: &[u8], max_triangles: usize) -> Result<Vec<[[f64; 3]; 3]>> {
    if bytes.len() < 84 {
        return Err(Error::io(format!(
            "invalid binary STL: file is {} bytes (minimum header is 84 bytes)",
            bytes.len()
        )));
    }
    let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    let expected = n.checked_mul(50).and_then(|v| v.checked_add(84));
    let length_ok = expected.is_some_and(|exp| {
        bytes.len() == exp || (bytes.len() > exp && bytes[exp..].iter().all(|&b| b == 0))
    });
    if !length_ok {
        let expected_str = expected
            .map(|e| e.to_string())
            .unwrap_or_else(|| format!("84 + 50 * {n}"));
        return Err(Error::io(format!(
            "invalid binary STL byte length: header declares {n} triangles (expected {expected_str} bytes, got {} bytes)",
            bytes.len()
        )));
    }
    check_triangle_count(n, max_triangles)?;
    let body_end = 84 + 50 * n;
    let mut facets = Vec::with_capacity(n);
    for record in bytes[84..body_end].as_chunks::<50>().0 {
        let mut facet = [[0.0_f64; 3]; 3];
        for (coord, raw) in facet
            .iter_mut()
            .flatten()
            .zip(record[12..48].as_chunks::<4>().0)
        {
            *coord = f32::from_le_bytes(*raw) as f64;
            if !coord.is_finite() {
                return Err(Error::io("invalid STL coordinate (non-finite float)"));
            }
        }
        facets.push(facet);
    }
    Ok(facets)
}

fn parse_ascii_stl(text: &str, max_triangles: usize) -> Result<Vec<[[f64; 3]; 3]>> {
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum State {
        Outside,
        InSolid,
        InFacet,
        InLoop,
        AfterLoop,
    }

    let trimmed = text.trim_start_matches('\u{feff}');
    let mut state = State::Outside;
    let mut saw_solid = false;
    let mut facets: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut total_facets = 0usize;
    let mut cur_verts = [[0.0_f64; 3]; 3];
    let mut vert_idx = 0usize;

    let mut line_no = 0usize;
    let mut rest = trimmed;
    while !rest.is_empty() {
        let (raw_line, next_rest) = match rest.find(['\n', '\r']) {
            Some(pos) => {
                let line = &rest[..pos];
                let after = &rest[pos..];
                let skip = if after.starts_with("\r\n") { 2 } else { 1 };
                (line, &after[skip..])
            }
            None => (rest, ""),
        };
        rest = next_rest;
        line_no += 1;
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        let mut tokens = line.split_ascii_whitespace();
        let kw = tokens.next().unwrap_or("");
        match state {
            State::Outside => {
                if kw.eq_ignore_ascii_case("solid") {
                    saw_solid = true;
                    state = State::InSolid;
                } else {
                    return Err(Error::io(format!(
                        "invalid ASCII STL at line {line_no}: expected 'solid', got '{kw}'"
                    )));
                }
            }
            State::InSolid => {
                if kw.eq_ignore_ascii_case("facet") {
                    if let Some(next_kw) = tokens.next() {
                        if !next_kw.eq_ignore_ascii_case("normal") {
                            return Err(Error::io(format!(
                                "invalid ASCII STL at line {line_no}: expected 'facet normal', got 'facet {next_kw}'"
                            )));
                        }
                        for axis in 0..3 {
                            let tok = tokens.next().ok_or_else(|| {
                                Error::io(format!(
                                    "invalid ASCII STL at line {line_no}: incomplete facet normal (expected 3 coordinates)"
                                ))
                            })?;
                            let val: f64 = tok.parse().map_err(|_| {
                                Error::io(format!(
                                    "invalid ASCII STL at line {line_no}: invalid facet normal coordinate #{}: '{tok}'",
                                    axis + 1
                                ))
                            })?;
                            if !val.is_finite() {
                                return Err(Error::io(format!(
                                    "invalid ASCII STL at line {line_no}: non-finite facet normal coordinate"
                                )));
                            }
                        }
                        if let Some(extra) = tokens.next() {
                            return Err(Error::io(format!(
                                "invalid ASCII STL at line {line_no}: unexpected token '{extra}' after facet normal"
                            )));
                        }
                    }
                    state = State::InFacet;
                } else if kw.eq_ignore_ascii_case("endsolid") {
                    state = State::Outside;
                } else {
                    return Err(Error::io(format!(
                        "invalid ASCII STL at line {line_no}: expected 'facet' or 'endsolid', got '{kw}'"
                    )));
                }
            }
            State::InFacet => {
                let second = tokens.next().unwrap_or("");
                if kw.eq_ignore_ascii_case("outer")
                    && second.eq_ignore_ascii_case("loop")
                    && tokens.next().is_none()
                {
                    vert_idx = 0;
                    state = State::InLoop;
                } else {
                    return Err(Error::io(format!(
                        "invalid ASCII STL at line {line_no}: expected 'outer loop', got '{line}'"
                    )));
                }
            }
            State::InLoop => {
                if kw.eq_ignore_ascii_case("vertex") {
                    if vert_idx >= 3 {
                        return Err(Error::io(format!(
                            "invalid ASCII STL at line {line_no}: facet loop has more than 3 vertices"
                        )));
                    }
                    let mut p = [0.0_f64; 3];
                    for (axis, slot) in p.iter_mut().enumerate() {
                        let tok = tokens.next().ok_or_else(|| {
                            Error::io(format!(
                                "invalid ASCII STL at line {line_no}: incomplete vertex (expected 3 coordinates)"
                            ))
                        })?;
                        let val: f64 = tok.parse().map_err(|_| {
                            Error::io(format!(
                                "invalid ASCII STL at line {line_no}: invalid vertex coordinate #{}: '{tok}'",
                                axis + 1
                            ))
                        })?;
                        if !val.is_finite() {
                            return Err(Error::io(format!(
                                "invalid STL coordinate at line {line_no} (non-finite float)"
                            )));
                        }
                        *slot = val;
                    }
                    if let Some(extra) = tokens.next() {
                        return Err(Error::io(format!(
                            "invalid ASCII STL at line {line_no}: unexpected token '{extra}' after vertex coordinates"
                        )));
                    }
                    cur_verts[vert_idx] = p;
                    vert_idx += 1;
                } else if kw.eq_ignore_ascii_case("endloop") && tokens.next().is_none() {
                    if vert_idx != 3 {
                        return Err(Error::io(format!(
                            "invalid ASCII STL at line {line_no}: expected 3 vertices in facet loop, got {vert_idx}"
                        )));
                    }
                    state = State::AfterLoop;
                } else {
                    return Err(Error::io(format!(
                        "invalid ASCII STL at line {line_no}: expected 'vertex' or 'endloop', got '{kw}'"
                    )));
                }
            }
            State::AfterLoop => {
                if kw.eq_ignore_ascii_case("endfacet") && tokens.next().is_none() {
                    total_facets += 1;
                    if total_facets <= max_triangles {
                        facets.push(cur_verts);
                    }
                    state = State::InSolid;
                } else {
                    return Err(Error::io(format!(
                        "invalid ASCII STL at line {line_no}: expected 'endfacet', got '{line}'"
                    )));
                }
            }
        }
    }

    if !saw_solid || state != State::Outside {
        return Err(Error::io(
            "unexpected end of ASCII STL (missing 'endsolid', 'endfacet', or 'endloop')",
        ));
    }
    check_triangle_count(total_facets, max_triangles)?;
    Ok(facets)
}

/// Parse binary or ASCII STL bytes into triangle facets (`[[f64; 3]; 3]` in mm),
/// disambiguating `"solid "`-prefixed binary headers cleanly and enforcing
/// `4..=max_triangles`.
pub(crate) fn parse_stl_facets(bytes: &[u8], max_triangles: usize) -> Result<Vec<[[f64; 3]; 3]>> {
    if max_triangles == 0 {
        return Err(Error::usage(
            "maximum STL triangle limit must be a positive integer (>= 1)",
        ));
    }
    if bytes.is_empty() {
        return Err(Error::io("empty STL file"));
    }
    let exact_binary = if bytes.len() >= 84 {
        let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        n.checked_mul(50)
            .and_then(|v| v.checked_add(84))
            .is_some_and(|exp| {
                bytes.len() == exp || (bytes.len() > exp && bytes[exp..].iter().all(|&b| b == 0))
            })
    } else {
        false
    };
    if let Some(text) = as_ascii_stl(bytes, exact_binary) {
        return parse_ascii_stl(text, max_triangles);
    }
    parse_binary_stl(bytes, max_triangles)
}

/// An STL mesh (binary or ASCII) loaded directly into a `springrep` B-rep for
/// inspection, measurement, slicing, rendering, auditing, and geometric diffing
/// without writing a wrapper `.part` file (#300).
pub struct LoadedStl {
    name: String,
    measurements: crate::ir::Measurements,
    faces: usize,
    triangles: usize,
    warnings: Vec<String>,
    raw_defects: Vec<crate::AuditWarning>,
    solid: Brep,
}

impl std::fmt::Debug for LoadedStl {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LoadedStl")
            .field("name", &self.name)
            .field("triangles", &self.triangles)
            .field("faces", &self.faces)
            .field("measurements", &self.measurements)
            .finish_non_exhaustive()
    }
}

/// Load a binary or ASCII STL payload directly into a [`LoadedStl`] B-rep using
/// `PARTUP_MAX_STL_TRIANGLES` (when set) or [`DEFAULT_MAX_STL_TRIANGLES`].
pub fn load_stl(bytes: &[u8], name: &str) -> Result<LoadedStl> {
    let max_triangles = resolve_max_stl_triangles(None)?;
    load_stl_with_options(bytes, name, &StlLoadOptions { max_triangles })
}

/// Load a binary or ASCII STL payload directly into a [`LoadedStl`] B-rep with
/// explicit [`StlLoadOptions`].
pub fn load_stl_with_options(
    bytes: &[u8],
    name: &str,
    options: &StlLoadOptions,
) -> Result<LoadedStl> {
    let facets = parse_stl_facets(bytes, options.max_triangles)?;
    let triangles = facets.len();
    let (solid, warnings, raw_defects) = crate::step::mesh_brep_from_facets(&facets)?;
    let measurements = crate::inspect::brep_measurements(&solid)?;
    let faces = solid.face_count();
    Ok(LoadedStl {
        name: name.to_owned(),
        measurements,
        faces,
        triangles,
        warnings,
        raw_defects,
        solid,
    })
}

/// Audit a binary or ASCII STL payload directly, returning a structured [`AuditReport`]
/// even when the mesh is open, non-manifold, or inside-out and cannot form a closed solid.
pub fn audit_stl(bytes: &[u8], options: &AuditOptions) -> Result<AuditReport> {
    let max_triangles = resolve_max_stl_triangles(None)?;
    audit_stl_with_options(bytes, &StlLoadOptions { max_triangles }, options)
}

/// Audit a binary or ASCII STL payload directly with explicit [`StlLoadOptions`]
/// and [`AuditOptions`].
pub fn audit_stl_with_options(
    bytes: &[u8],
    load_options: &StlLoadOptions,
    audit_options: &AuditOptions,
) -> Result<AuditReport> {
    let facets = parse_stl_facets(bytes, load_options.max_triangles)?;
    match crate::step::mesh_brep_direct_only(&facets) {
        Ok(solid) => Ok(crate::audit::audit_brep_with_lazy_step(
            &solid,
            None,
            None,
            || None,
            false,
            audit_options,
        )),
        Err(direct_err) => {
            let warnings = crate::audit::analyze_raw_facets_warnings(&facets, Some(&direct_err));
            Ok(AuditReport {
                passed: false,
                solid_valid: false,
                solids: 0,
                faces: facets.len(),
                topology: TopologySummary::default(),
                min_wall: None,
                inter_solid_min_clearance_mm: None,
                touching_pairs: 0,
                interfering_pairs: 0,
                warnings,
            })
        }
    }
}

impl LoadedStl {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn measurements(&self) -> &crate::ir::Measurements {
        &self.measurements
    }

    pub fn faces(&self) -> usize {
        self.faces
    }

    pub fn triangles(&self) -> usize {
        self.triangles
    }

    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }

    /// Approximate in-memory heap footprint of the loaded B-rep solid in bytes.
    pub fn approx_heap_bytes(&self) -> usize {
        let faces = self.solid.face_ids().count();
        let edges = self.solid.edge_ids().count();
        let verts = self.solid.vertex_ids().count();
        faces
            .saturating_mul(1024)
            .saturating_add(edges.saturating_mul(256))
            .saturating_add(verts.saturating_mul(128))
    }

    /// Tessellate once for repeated views of this solid.
    pub fn prepare_preview(&self) -> Result<crate::Preview> {
        crate::render::tessellate_body_with_fallback(&self.solid)
    }

    /// Export binary STL at default watertight tessellation quality.
    pub fn export_stl(&self) -> Result<StlExport> {
        export_brep_stl(&self.solid, &self.name, &StlOptions::default())
    }

    /// Export binary or ASCII STL with custom tessellation options.
    pub fn export_stl_with(&self, options: &StlOptions) -> Result<StlExport> {
        export_brep_stl(&self.solid, &self.name, options)
    }

    pub fn render_png_with(&self, options: &RenderOptions) -> Result<Vec<u8>> {
        crate::render::render_with(&self.solid, options)
    }

    pub fn render_png_report(&self, options: &RenderOptions) -> Result<RenderOutput> {
        crate::render::render_report(&self.solid, options)
    }

    pub fn slice_profile(&self, axis: ClipAxis, count: usize) -> Result<Vec<CrossSection>> {
        crate::render::slice_profile(&self.solid, axis, count)
    }

    pub fn slice_profile_report(
        &self,
        axis: ClipAxis,
        count: usize,
    ) -> Result<(Vec<CrossSection>, Vec<String>)> {
        crate::render::slice_profile_report(&self.solid, axis, count)
    }

    pub fn inspect(&self, options: &InspectOptions) -> InspectReport {
        crate::inspect::inspect_brep(&self.solid, options)
    }

    /// Run an exact, read-only point-to-edge / point-to-face distance query
    /// over the loaded STL B-rep solid without authoring snap tolerances (#274).
    pub fn exact_distance(
        &self,
        point: [f64; 3],
        radius_mm: f64,
        kind: DistanceKind,
    ) -> DistanceQueryReport {
        crate::distance::query_exact_distance(&self.solid, point, radius_mm, kind)
    }

    /// Compute exact Euler-Poincaré topology (`genus`, `voids`, `shells`, `per_solid`).
    pub fn topology(&self) -> TopologySummary {
        crate::audit::topology_of(&self.solid)
    }

    /// Audit the loaded STL B-rep solid for validity, thin walls, slivers, and mesh gaps.
    pub fn audit(&self, options: &AuditOptions) -> AuditReport {
        if !self.raw_defects.is_empty() {
            return AuditReport {
                passed: false,
                solid_valid: false,
                solids: 0,
                faces: self.triangles,
                topology: TopologySummary::default(),
                min_wall: None,
                inter_solid_min_clearance_mm: None,
                touching_pairs: 0,
                interfering_pairs: 0,
                warnings: self.raw_defects.clone(),
            };
        }
        crate::audit::audit_brep_with_lazy_step(&self.solid, None, None, || None, false, options)
    }

    pub(crate) fn solid(&self) -> &Brep {
        &self.solid
    }
}

/// Options controlling direct STL mesh export.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StlOptions {
    /// Optional chordal/deflection tolerance in mm (`> 0`). `None` uses the
    /// default clean watertight preview tessellation quality.
    pub mesh_tol_mm: Option<f64>,
    /// Emit ASCII STL instead of binary STL (binary is the default).
    pub ascii: bool,
}

/// Encoded binary or ASCII STL output with mesh metadata.
#[derive(Debug, Clone, PartialEq)]
pub struct StlExport {
    /// Encoded binary or ASCII STL payload in mm coordinates.
    pub bytes: Vec<u8>,
    /// Number of triangles written to `bytes`.
    pub triangles: usize,
    /// True iff the exported `f32` mesh is non-empty and every edge is shared
    /// by exactly two triangles with opposite (consistent) winding.
    pub watertight: bool,
    /// Non-fatal tessellation or mesh warnings, if any.
    pub warnings: Vec<String>,
}

#[derive(Clone, Copy)]
struct StlFacet {
    normal: [f32; 3],
    v0: [f32; 3],
    v1: [f32; 3],
    v2: [f32; 3],
}

#[inline]
fn clean_f32(v: f64) -> Option<f32> {
    if !v.is_finite() {
        return None;
    }
    let f = v as f32;
    if !f.is_finite() {
        return None;
    }
    Some(if f == 0.0 { 0.0 } else { f })
}

#[inline]
fn vec3_to_f32(v: Vec3) -> Option<[f32; 3]> {
    Some([clean_f32(v.x)?, clean_f32(v.y)?, clean_f32(v.z)?])
}

#[inline]
fn f32_key(v: [f32; 3]) -> [u32; 3] {
    [v[0].to_bits(), v[1].to_bits(), v[2].to_bits()]
}

fn sanitize_header_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_graphic() || c == ' ' {
                c
            } else {
                '_'
            }
        })
        .collect::<String>()
        .trim()
        .to_owned()
}

fn sanitize_ascii_solid_name(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim_matches('_');
    if trimmed.is_empty() {
        "part".to_owned()
    } else {
        trimmed.to_owned()
    }
}

/// Encode triangle geometry (in mm) directly to binary or ASCII STL and check
/// manifold watertightness on the exact exported `f32` vertices.
pub(crate) fn encode_stl(
    positions: &[Vec3],
    triangles: &[[u32; 3]],
    name: &str,
    ascii: bool,
    base_warnings: &[String],
) -> Result<StlExport> {
    let mut warnings = base_warnings.to_vec();
    let mut facets: Vec<StlFacet> = Vec::with_capacity(triangles.len());
    let mut half_edges: HashMap<([u32; 3], [u32; 3]), u32> =
        HashMap::with_capacity(triangles.len().saturating_mul(3));
    let mut skipped_invalid = 0usize;

    for &[ia, ib, ic] in triangles {
        let (Some(&pa), Some(&pb), Some(&pc)) = (
            positions.get(ia as usize),
            positions.get(ib as usize),
            positions.get(ic as usize),
        ) else {
            skipped_invalid += 1;
            continue;
        };
        let (Some(v0), Some(v1), Some(v2)) = (vec3_to_f32(pa), vec3_to_f32(pb), vec3_to_f32(pc))
        else {
            skipped_invalid += 1;
            continue;
        };
        let k0 = f32_key(v0);
        let k1 = f32_key(v1);
        let k2 = f32_key(v2);
        // Skip triangles collapsed by f64 -> f32 rounding: dropping a collapsed
        // (a, a, c) triangle shrinks an edge to a vertex without opening a hole.
        if k0 == k1 || k1 == k2 || k2 == k0 {
            continue;
        }
        let cross = (pb - pa).cross(pc - pa);
        let len = cross.norm();
        let normal = if len.is_finite() && len > 1e-18 {
            let inv = 1.0 / len;
            [
                clean_f32(cross.x * inv).unwrap_or(0.0),
                clean_f32(cross.y * inv).unwrap_or(0.0),
                clean_f32(cross.z * inv).unwrap_or(0.0),
            ]
        } else {
            [0.0, 0.0, 0.0]
        };
        for edge in [(k0, k1), (k1, k2), (k2, k0)] {
            let count = half_edges.entry(edge).or_insert(0);
            *count = count.saturating_add(1);
        }
        facets.push(StlFacet { normal, v0, v1, v2 });
    }

    if facets.is_empty() {
        return Err(Error::export("cannot export STL: solid has no triangles"));
    }
    if skipped_invalid > 0 {
        warnings.push(format!(
            "STL export skipped {skipped_invalid} triangle(s) with invalid or non-finite vertices"
        ));
    }

    let watertight = skipped_invalid == 0
        && half_edges
            .iter()
            .all(|(&(u, v), &count)| count == 1 && half_edges.get(&(v, u)) == Some(&1));

    let bytes = if ascii {
        encode_ascii_stl(name, &facets)
    } else {
        encode_binary_stl(name, &facets)?
    };

    Ok(StlExport {
        bytes,
        triangles: facets.len(),
        watertight,
        warnings,
    })
}

fn encode_binary_stl(name: &str, facets: &[StlFacet]) -> Result<Vec<u8>> {
    let tri_count = u32::try_from(facets.len())
        .map_err(|_| Error::export("triangle count exceeds binary STL 32-bit limit"))?;
    let total_bytes = facets
        .len()
        .checked_mul(50)
        .and_then(|n| n.checked_add(84))
        .ok_or_else(|| Error::export("binary STL size overflow"))?;
    let mut bytes = Vec::with_capacity(total_bytes);

    // 80-byte header: never start with "solid " so binary/ASCII sniffers always
    // detect binary STL unambiguously.
    let mut header = [0u8; 80];
    let prefix = b"PartUp binary STL (mm)";
    header[..prefix.len()].copy_from_slice(prefix);
    let clean = sanitize_header_name(name);
    if !clean.is_empty() {
        let sep = b": ";
        let start = prefix.len();
        header[start..start + sep.len()].copy_from_slice(sep);
        let body_start = start + sep.len();
        let avail = header.len() - body_start;
        let nb = clean.as_bytes();
        let take = nb.len().min(avail);
        header[body_start..body_start + take].copy_from_slice(&nb[..take]);
    }
    bytes.extend_from_slice(&header);
    bytes.extend_from_slice(&tri_count.to_le_bytes());

    for f in facets {
        for &c in &f.normal {
            bytes.extend_from_slice(&c.to_le_bytes());
        }
        for v in [f.v0, f.v1, f.v2] {
            for &c in &v {
                bytes.extend_from_slice(&c.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&0u16.to_le_bytes());
    }
    Ok(bytes)
}

fn encode_ascii_stl(name: &str, facets: &[StlFacet]) -> Vec<u8> {
    let solid_name = sanitize_ascii_solid_name(name);
    let mut out = String::with_capacity(64 + facets.len().saturating_mul(180));
    let _ = writeln!(out, "solid {solid_name}");
    for f in facets {
        let _ = writeln!(
            out,
            "  facet normal {} {} {}\n    outer loop\n      vertex {} {} {}\n      vertex {} {} {}\n      vertex {} {} {}\n    endloop\n  endfacet",
            f.normal[0],
            f.normal[1],
            f.normal[2],
            f.v0[0],
            f.v0[1],
            f.v0[2],
            f.v1[0],
            f.v1[1],
            f.v1[2],
            f.v2[0],
            f.v2[1],
            f.v2[2],
        );
    }
    let _ = writeln!(out, "endsolid {solid_name}");
    out.into_bytes()
}

/// Tessellate a B-rep solid (without feature-edge extraction) and encode STL.
pub(crate) fn export_brep_stl(body: &Brep, name: &str, options: &StlOptions) -> Result<StlExport> {
    let raw = match options.mesh_tol_mm {
        Some(tol) => crate::render::tessellate_mesh_with_tol(body, tol)?,
        None => crate::render::tessellate_mesh_default(body)?,
    };
    encode_stl(
        &raw.positions,
        &raw.triangles,
        name,
        options.ascii,
        &raw.warnings,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn watertight_detection_on_closed_open_flipped_and_collapsed_meshes() {
        let verts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(0.0, 0.0, 10.0),
        ];
        // Outward-oriented closed tetrahedron:
        let closed_tris = vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        let closed = encode_stl(&verts, &closed_tris, "Tet", false, &[]).unwrap();
        assert!(closed.watertight);
        assert_eq!(closed.triangles, 4);
        assert_eq!(closed.bytes.len(), 84 + 4 * 50);

        // Open shell (missing one face):
        let open = encode_stl(&verts, &closed_tris[..3], "OpenTet", false, &[]).unwrap();
        assert!(!open.watertight);

        // Flipped winding on one face:
        let flipped_tris = vec![[0, 1, 2], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        let flipped = encode_stl(&verts, &flipped_tris, "FlipTet", false, &[]).unwrap();
        assert!(!flipped.watertight);

        // Collapsed f32 micro-edge triangle skipped cleanly without breaking closure:
        let mut verts_micro = verts.clone();
        verts_micro.push(Vec3::new(10.0 + 1e-12, 0.0, 0.0)); // rounds to identical f32 as vertex 1
        // Split vertex 1 into 1 and 4 with a zero-f32-length bridge edge (1, 4):
        let collapsed_tris = vec![
            [0, 2, 1],
            [0, 1, 4], // collapsed in f32
            [0, 4, 3],
            [1, 2, 4], // collapsed in f32
            [4, 2, 3],
            [2, 0, 3],
        ];
        let collapsed = encode_stl(&verts_micro, &collapsed_tris, "Micro", false, &[]).unwrap();
        assert!(collapsed.watertight);
        assert_eq!(collapsed.triangles, 4);

        // Signed-zero / negative subnormal vertices (-0.0, -1e-50) canonicalize to +0.0f32:
        let neg_zero_verts = vec![
            Vec3::new(-0.0, -1e-50, 0.0),
            Vec3::new(10.0, -0.0, 0.0),
            Vec3::new(0.0, 10.0, -0.0),
            Vec3::new(-1e-50, 0.0, 10.0),
            Vec3::new(0.0, 0.0, 0.0), // distinct index with +0.0 matching vertex 0 after f32
        ];
        let neg_zero_tris = vec![[0, 2, 1], [4, 1, 3], [1, 2, 3], [2, 4, 3]];
        let neg_zero = encode_stl(&neg_zero_verts, &neg_zero_tris, "NegZero", false, &[]).unwrap();
        assert!(neg_zero.watertight);
        assert_eq!(neg_zero.triangles, 4);

        // Non-manifold pinch edge shared by two closed tetrahedra (edge (0, 1) used 2x each way):
        let pinch_verts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(0.0, -10.0, 0.0),
            Vec3::new(0.0, 0.0, -10.0),
        ];
        let pinch_tris = vec![
            [0, 2, 1],
            [0, 1, 3],
            [1, 2, 3],
            [2, 0, 3],
            [0, 4, 1],
            [0, 1, 5],
            [1, 4, 5],
            [4, 0, 5],
        ];
        let pinch = encode_stl(&pinch_verts, &pinch_tris, "Pinch", false, &[]).unwrap();
        assert!(!pinch.watertight);
        assert_eq!(pinch.triangles, 8);

        // Binary header must never start with "solid " even if the solid's name starts with it:
        let solid_named = encode_stl(&verts, &closed_tris, "solid tricky", false, &[]).unwrap();
        assert!(solid_named.bytes.starts_with(b"PartUp binary STL (mm)"));
        assert!(!solid_named.bytes.starts_with(b"solid "));

        // ASCII solid name sanitization strips newlines/whitespace and falls back to "part":
        let ascii_tricky =
            encode_stl(&verts, &closed_tris, "My Part\nendsolid x", true, &[]).unwrap();
        let ascii_text = std::str::from_utf8(&ascii_tricky.bytes).unwrap();
        assert!(ascii_text.starts_with("solid My_Part_endsolid_x\n"));
        assert!(ascii_text.ends_with("endsolid My_Part_endsolid_x\n"));

        let ascii_blank = encode_stl(&verts, &closed_tris, "   \t\n ", true, &[]).unwrap();
        let blank_text = std::str::from_utf8(&ascii_blank.bytes).unwrap();
        assert!(blank_text.starts_with("solid part\n"));
        assert!(blank_text.ends_with("endsolid part\n"));
    }

    fn tet_binary_and_ascii() -> (Vec<u8>, Vec<u8>) {
        let verts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(0.0, 0.0, 10.0),
        ];
        let tris = vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        let bin = encode_stl(&verts, &tris, "Tet", false, &[]).unwrap().bytes;
        let asc = encode_stl(&verts, &tris, "Tet", true, &[]).unwrap().bytes;
        (bin, asc)
    }

    #[test]
    fn parse_and_load_binary_ascii_solid_header_and_trailing_nul() {
        let (bin, asc) = tet_binary_and_ascii();
        let expected_vol = 10.0 * 10.0 * 10.0 / 6.0;

        let loaded_bin = load_stl(&bin, "tet_bin").unwrap();
        let loaded_asc = load_stl(&asc, "tet_asc").unwrap();
        assert_eq!(loaded_bin.triangles(), 4);
        assert_eq!(loaded_asc.triangles(), 4);
        assert_eq!(loaded_bin.faces(), 4);
        assert_eq!(loaded_asc.faces(), 4);
        assert!((loaded_bin.measurements().volume - expected_vol).abs() < 1e-4);
        assert!((loaded_asc.measurements().volume - expected_vol).abs() < 1e-4);
        assert_eq!(
            loaded_bin.measurements().bbox_min,
            loaded_asc.measurements().bbox_min
        );
        assert_eq!(
            loaded_bin.measurements().bbox_max,
            loaded_asc.measurements().bbox_max
        );

        // Classic hazard: binary STL whose 80-byte header begins with "solid " (NUL-padded AND space-padded).
        let mut solid_nul = bin.clone();
        solid_nul[..12].copy_from_slice(b"solid tricky");
        let parsed_nul = parse_stl_facets(&solid_nul, DEFAULT_MAX_STL_TRIANGLES).unwrap();
        assert_eq!(parsed_nul.len(), 4);

        let mut solid_spaces = bin.clone();
        solid_spaces[..80].fill(b' ');
        solid_spaces[..12].copy_from_slice(b"solid tricky");
        let parsed_spaces = parse_stl_facets(&solid_spaces, DEFAULT_MAX_STL_TRIANGLES).unwrap();
        assert_eq!(parsed_spaces.len(), 4);

        // Binary STL with trailing NUL padding parses cleanly.
        let mut padded = bin.clone();
        padded.extend_from_slice(&[0u8; 4]);
        assert_eq!(
            parse_stl_facets(&padded, DEFAULT_MAX_STL_TRIANGLES)
                .unwrap()
                .len(),
            4
        );

        // ASCII STL with UTF-8 BOM, CRLF, and uppercase keywords parses cleanly.
        let upper_crlf = format!(
            "\u{feff}{}",
            std::str::from_utf8(&asc)
                .unwrap()
                .to_ascii_uppercase()
                .replace('\n', "\r\n")
        );
        let parsed_upper =
            parse_stl_facets(upper_crlf.as_bytes(), DEFAULT_MAX_STL_TRIANGLES).unwrap();
        assert_eq!(parsed_upper.len(), 4);
    }

    #[test]
    fn parse_stl_errors_and_triangle_limits_are_explicit() {
        let (bin, asc) = tet_binary_and_ascii();

        // Empty file.
        assert!(
            parse_stl_facets(&[], DEFAULT_MAX_STL_TRIANGLES)
                .unwrap_err()
                .message()
                .contains("empty STL")
        );

        // Short binary file (< 84 bytes).
        let short_err = parse_stl_facets(&[0u8; 40], DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            short_err.contains("40 bytes") && short_err.contains("84 bytes"),
            "unexpected short error: {short_err}"
        );

        // Truncated binary STL reports declared triangles, expected bytes, and actual bytes.
        let mut trunc = bin[..180].to_vec();
        trunc[80..84].copy_from_slice(&12u32.to_le_bytes());
        let trunc_err = parse_stl_facets(&trunc, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            trunc_err.contains("12 triangles")
                && trunc_err.contains("684 bytes")
                && trunc_err.contains("180 bytes"),
            "unexpected truncated error: {trunc_err}"
        );

        // Corrupt u32::MAX header fails on byte length without attempting allocation.
        let mut bomb = vec![0u8; 100];
        bomb[80..84].copy_from_slice(&u32::MAX.to_le_bytes());
        let bomb_err = parse_stl_facets(&bomb, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            bomb_err.contains("invalid binary STL byte length"),
            "unexpected bomb error: {bomb_err}"
        );

        // < 4 triangles (binary & ASCII).
        let mut two_tris = vec![0u8; 84 + 2 * 50];
        two_tris[80..84].copy_from_slice(&2u32.to_le_bytes());
        let small_bin_err = parse_stl_facets(&two_tris, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            small_bin_err.contains("2 triangle(s)") && small_bin_err.contains("at least 4"),
            "unexpected <4 binary error: {small_bin_err}"
        );

        let empty_asc = b"solid empty\nendsolid empty\n";
        let small_asc_err = parse_stl_facets(empty_asc, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            small_asc_err.contains("0 triangle(s)") && small_asc_err.contains("at least 4"),
            "unexpected <4 ascii error: {small_asc_err}"
        );

        // > max_triangles reports both actual count and limit on binary & ASCII.
        let bin_lim_err = parse_stl_facets(&bin, 3).unwrap_err().message().to_owned();
        assert!(
            bin_lim_err.contains("4 triangles")
                && bin_lim_err.contains("limit of 3")
                && bin_lim_err.contains("PARTUP_MAX_STL_TRIANGLES"),
            "unexpected binary limit error: {bin_lim_err}"
        );
        let asc_lim_err = parse_stl_facets(&asc, 3).unwrap_err().message().to_owned();
        assert!(
            asc_lim_err.contains("4 triangles")
                && asc_lim_err.contains("limit of 3")
                && asc_lim_err.contains("PARTUP_MAX_STL_TRIANGLES"),
            "unexpected ascii limit error: {asc_lim_err}"
        );

        // > 200,000 triangles (200,004) succeeds with default limit and fails cleanly with lower cap.
        let big_n: u32 = 200_004;
        let mut big = vec![0u8; 84 + 50 * big_n as usize];
        big[..16].copy_from_slice(b"big binary mesh ");
        big[80..84].copy_from_slice(&big_n.to_le_bytes());
        let parsed_big = parse_stl_facets(&big, DEFAULT_MAX_STL_TRIANGLES).unwrap();
        assert_eq!(parsed_big.len(), 200_004);
        let big_cap_err = parse_stl_facets(&big, 100)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            big_cap_err.contains("200004") && big_cap_err.contains("100"),
            "unexpected big cap error: {big_cap_err}"
        );

        // Non-finite binary coordinate rejected.
        let mut nan_bin = bin.clone();
        nan_bin[84 + 12..84 + 16].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(
            parse_stl_facets(&nan_bin, DEFAULT_MAX_STL_TRIANGLES)
                .unwrap_err()
                .message()
                .contains("non-finite")
        );

        // Malformed ASCII rejected with line diagnostic.
        let bad_asc = b"solid bad\n  facet normal 0 0 1\n    outer loop\n      vertex 0 0 0\n      vertex 1 0 0\n    endloop\n  endfacet\nendsolid bad\n";
        let bad_asc_err = parse_stl_facets(bad_asc, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            bad_asc_err.contains("expected 3 vertices"),
            "unexpected bad ascii error: {bad_asc_err}"
        );

        // Truncated/malformed ASCII STL hits ASCII parser diagnostics rather than binary byte-length error.
        let unclosed_asc = b"solid foo\n";
        let unclosed_err = parse_stl_facets(unclosed_asc, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            unclosed_err.contains("ASCII STL"),
            "expected ASCII STL error for 'solid foo\\n', got: {unclosed_err}"
        );

        let bogus_line_asc = b"solid foo\n  bogus_keyword 1 2 3\nendsolid foo\n";
        let bogus_err = parse_stl_facets(bogus_line_asc, DEFAULT_MAX_STL_TRIANGLES)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            bogus_err.contains("ASCII STL at line 2"),
            "expected ASCII line-2 error, got: {bogus_err}"
        );

        // approx_heap_bytes scales with B-rep topology rather than raw binary bytes.
        let loaded = load_stl(&bin, "tet").unwrap();
        assert!(
            loaded.approx_heap_bytes() >= loaded.faces() * 1024,
            "approx_heap_bytes {} too small for {} faces",
            loaded.approx_heap_bytes(),
            loaded.faces()
        );
    }
}
