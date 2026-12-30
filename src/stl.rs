//! Direct binary and ASCII STL mesh export with `f32`-quantized watertightness
//! verification (#298).

use crate::{Error, Result};
use springrep::{math::Vec3, topo::Brep};
use std::{collections::HashMap, fmt::Write as _};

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
}
