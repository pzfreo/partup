//! WebAssembly bindings for running the PartUp compiler inside a browser.
//!
//! Keeps an owned [`partup::IncrementalCache`] and the last compiled B-rep
//! solid in WASM memory so interactive parameter edits reuse unchanged feature
//! prefixes and STEP exports run immediately without recompiling.

use partup::{
    Compiled, DocumentKind, Error, ErrorKind, IncrementalCache, LanguageVersion, SelectorCandidate,
};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use wasm_bindgen::prelude::*;

/// Return the PartUp crate version compiled into this WASM bundle.
#[wasm_bindgen]
pub fn partup_version() -> String {
    env!("CARGO_PKG_VERSION").to_string()
}

/// Output of a single compilation pass: GPU-ready triangle mesh buffers,
/// crisp B-rep feature-edge segments, and a structured JSON report.
#[wasm_bindgen]
pub struct CompileResult {
    positions: Vec<f32>,
    normals: Vec<f32>,
    indices: Vec<u32>,
    edges: Vec<f32>,
    report_json: String,
}

#[wasm_bindgen]
impl CompileResult {
    /// Take ownership of the interleaved vertex positions (`[x, y, z, ...]`).
    pub fn take_positions(&mut self) -> Vec<f32> {
        std::mem::take(&mut self.positions)
    }

    /// Take ownership of the interleaved unit vertex normals (`[nx, ny, nz, ...]`).
    pub fn take_normals(&mut self) -> Vec<f32> {
        std::mem::take(&mut self.normals)
    }

    /// Take ownership of the triangle vertex indices.
    pub fn take_indices(&mut self) -> Vec<u32> {
        std::mem::take(&mut self.indices)
    }

    /// Take ownership of the B-rep feature-edge line-segment endpoints.
    pub fn take_edges(&mut self) -> Vec<f32> {
        std::mem::take(&mut self.edges)
    }

    /// Take ownership of the structured compilation report JSON.
    pub fn take_report_json(&mut self) -> String {
        std::mem::take(&mut self.report_json)
    }

    #[wasm_bindgen(getter)]
    pub fn positions(&self) -> Vec<f32> {
        self.positions.clone()
    }

    #[wasm_bindgen(getter)]
    pub fn normals(&self) -> Vec<f32> {
        self.normals.clone()
    }

    #[wasm_bindgen(getter)]
    pub fn indices(&self) -> Vec<u32> {
        self.indices.clone()
    }

    #[wasm_bindgen(getter)]
    pub fn edges(&self) -> Vec<f32> {
        self.edges.clone()
    }

    #[wasm_bindgen(getter)]
    pub fn report_json(&self) -> String {
        self.report_json.clone()
    }
}

/// Stateful PartUp compiler instance for browser workers.
#[wasm_bindgen]
pub struct PartUpCompiler {
    cache: IncrementalCache,
    last_compiled: Option<Compiled>,
}

impl Default for PartUpCompiler {
    fn default() -> Self {
        Self::new()
    }
}

#[wasm_bindgen]
impl PartUpCompiler {
    /// Create a fresh compiler with a bounded incremental B-rep prefix cache.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        console_error_panic_hook::set_once();
        Self {
            cache: IncrementalCache::new(),
            last_compiled: None,
        }
    }

    /// Clear all cached incremental B-rep checkpoints.
    pub fn clear_cache(&mut self) {
        self.cache.clear();
    }

    /// Compile Partdown source text with optional JSON parameter overrides
    /// (`{"param_name": 26.0}`) and return tessellated 3D geometry + metadata.
    pub fn compile(&mut self, source: &str, overrides_json: &str) -> CompileResult {
        self.compile_internal(source, overrides_json)
    }

    /// Export the most recently compiled solid as ISO 10303-21 AP214 STEP text.
    ///
    /// Semantic AP242 PMI declarations are still parsed and reported in the
    /// compilation metadata, while AP242 file emission requires the native
    /// `partup` CLI (upstream `step-io` reads `SystemTime::now()`, which is
    /// unavailable on `wasm32-unknown-unknown`).
    pub fn export_step(&self) -> std::result::Result<String, JsValue> {
        let Some(compiled) = &self.last_compiled else {
            return Err(JsValue::from_str(
                "No compiled solid available. Fix any Partdown errors before exporting STEP.",
            ));
        };
        compiled
            .export_ap214()
            .map_err(|err| JsValue::from_str(&err.to_string()))
    }
}

impl PartUpCompiler {
    pub fn compile_internal(&mut self, source: &str, overrides_json: &str) -> CompileResult {
        let overrides = match parse_overrides(overrides_json) {
            Ok(map) => map,
            Err(msg) => {
                self.last_compiled = None;
                return error_result(vec![json!({
                    "kind": "usage",
                    "message": msg,
                    "file": Value::Null,
                    "line": Value::Null,
                    "column": Value::Null,
                    "hint": Value::Null,
                    "nearest": [],
                })]);
            }
        };

        if let Ok(header) = partup::document_header(source)
            && header.kind == DocumentKind::Assembly
        {
            self.last_compiled = None;
            return error_result(vec![json!({
                "kind": "model",
                "message": "Assemblies reference sibling .part files on disk, which are not available in the single-file browser playground.",
                "file": Value::Null,
                "line": 1,
                "column": 1,
                "hint": "Edit a standalone `part \"Name\" { ... }` document in the browser, or compile multi-file `.asm` assemblies with the `partup` CLI.",
                "nearest": [],
            })]);
        }

        let part = match partup::parse(source) {
            Ok(part) => part,
            Err(err) => {
                self.last_compiled = None;
                return error_result(vec![format_error(&err.resolve_byte(source))]);
            }
        };

        let version_num = match part.version {
            LanguageVersion::V2 => 2,
            LanguageVersion::V3 => 3,
        };

        let compiled = match self.cache.compile_report(&part, &overrides) {
            Ok(compiled) => compiled,
            Err(err) => {
                self.last_compiled = None;
                return error_result(vec![format_error(&err.resolve_byte(source))]);
            }
        };

        let preview = match compiled.prepare_preview() {
            Ok(preview) => preview,
            Err(err) => {
                self.last_compiled = None;
                return error_result(vec![format_error(&err.resolve_byte(source))]);
            }
        };

        let mesh = preview.mesh();
        let stats = self.cache.last_stats().clone();
        let model = compiled.model();
        let measurements = model.measurements();
        let topology = compiled.topology();

        let density_g_mm3 = model
            .metadata
            .material
            .as_ref()
            .and_then(|m| m.density_g_mm3);
        let mass_g = model
            .metadata
            .mass_g
            .or_else(|| density_g_mm3.map(|d| d * measurements.volume));

        let mut warnings: Vec<Value> = compiled
            .warnings()
            .iter()
            .map(|w| {
                let (line, col) = w
                    .byte
                    .and_then(|b| byte_to_line_col(source, b))
                    .map(|(l, c)| (json!(l), json!(c)))
                    .unwrap_or((Value::Null, Value::Null));
                json!({
                    "message": w.message,
                    "line": line,
                    "column": col,
                })
            })
            .collect();
        for w in &mesh.warnings {
            warnings.push(json!({
                "message": w,
                "line": Value::Null,
                "column": Value::Null,
            }));
        }

        let parameters: Vec<Value> = model
            .parameters
            .iter()
            .map(|p| {
                json!({
                    "name": p.name,
                    "kind": p.kind.as_str(),
                    "default": p.default,
                    "value": p.value,
                    "bounded": p.bounded,
                    "range": p.range,
                    "label": p.label,
                })
            })
            .collect();

        let checks: Vec<Value> = model
            .checks
            .iter()
            .map(|c| {
                let (line, col) = c
                    .byte
                    .and_then(|b| byte_to_line_col(source, b))
                    .map(|(l, c)| (json!(l), json!(c)))
                    .unwrap_or((Value::Null, Value::Null));
                json!({
                    "name": c.name,
                    "kind": c.kind,
                    "passed": c.passed,
                    "measured": c.measured,
                    "limit": c.limit,
                    "unit": c.unit,
                    "detail": c.detail,
                    "line": line,
                    "column": col,
                })
            })
            .collect();

        let mut frames: Vec<Value> = model
            .frames
            .iter()
            .map(|(name, f)| {
                json!({
                    "name": name,
                    "origin": f.origin,
                    "x": f.x,
                    "z": f.z,
                })
            })
            .collect();
        for (name, list) in &model.frame_sets {
            for (idx, f) in list.iter().enumerate() {
                frames.push(json!({
                    "name": format!("{name}[{idx}]"),
                    "origin": f.origin,
                    "x": f.x,
                    "z": f.z,
                }));
            }
        }

        let material_json = model.metadata.material.as_ref().map(|m| {
            json!({
                "name": m.name,
                "density_kg_m3": m.density_g_mm3.map(|d| d * 1_000_000.0),
                "modulus_mpa": m.modulus_mpa,
                "yield_mpa": m.yield_mpa,
                "ultimate_mpa": m.ultimate_mpa,
            })
        });

        let has_pmi = !model.pmi.is_empty();
        let pmi_json = json!({
            "datums": model.pmi.datums.iter().map(|d| json!({
                "name": d.name,
                "feature": d.feature,
                "cap": format!("{:?}", d.cap).to_lowercase(),
            })).collect::<Vec<_>>(),
            "fits": model.pmi.fits.iter().map(|f| json!({
                "name": f.name,
                "feature": f.feature,
                "class": f.class,
                "diameter_mm": f.diameter,
                "internal": f.internal,
            })).collect::<Vec<_>>(),
            "size_deviations": model.pmi.size_deviations.iter().map(|d| json!({
                "name": d.name,
                "feature": d.feature,
                "diameter_mm": d.diameter,
                "plus_mm": d.plus,
                "minus_mm": d.minus,
                "internal": d.internal,
            })).collect::<Vec<_>>(),
            "position": model.pmi.position.as_ref().map(|p| json!({
                "name": p.name,
                "feature": p.feature,
                "diameter_mm": p.diameter,
                "bore_diameter_mm": p.bore_diameter,
                "datum": model.pmi.datums.get(p.datum).map(|d| d.name.as_str()),
            })),
            "flatness": model.pmi.flatness.iter().map(|f| json!({
                "name": f.name,
                "feature": f.feature,
                "cap": format!("{:?}", f.cap).to_lowercase(),
                "within_mm": f.within,
            })).collect::<Vec<_>>(),
        });

        let report = json!({
            "ok": true,
            "name": model.name,
            "partdown_version": version_num,
            "dimensions_mm": measurements.dimensions,
            "bbox_min_mm": measurements.bbox_min,
            "bbox_max_mm": measurements.bbox_max,
            "centroid_mm": measurements.centroid,
            "volume_mm3": measurements.volume,
            "solids": measurements.solids,
            "faces": model.topology.face_count,
            "topology": {
                "solids": topology.solids,
                "shells": topology.shells,
                "genus": topology.genus,
                "voids": topology.voids,
            },
            "mesh": {
                "vertices": mesh.positions.len() / 3,
                "triangles": mesh.indices.len() / 3,
                "edge_segments": mesh.edges.len() / 6,
            },
            "cache": {
                "total_steps": stats.total_steps,
                "reused_steps": stats.reused_steps,
                "executed_steps": stats.executed_steps,
                "fallback_fresh": stats.fallback_fresh,
                "entries": stats.cache_entries,
                "retained_bytes": stats.retained_bytes,
            },
            "material": material_json,
            "mass_g": mass_g,
            "color": model.metadata.color,
            "has_pmi": has_pmi,
            "pmi": pmi_json,
            "frames": frames,
            "parameters": parameters,
            "checks": checks,
            "warnings": warnings,
            "errors": [],
        });

        self.last_compiled = Some(compiled);

        CompileResult {
            positions: mesh.positions,
            normals: mesh.normals,
            indices: mesh.indices,
            edges: mesh.edges,
            report_json: report.to_string(),
        }
    }
}

fn parse_overrides(overrides_json: &str) -> std::result::Result<BTreeMap<String, f64>, String> {
    let trimmed = overrides_json.trim();
    if trimmed.is_empty() || trimmed == "{}" {
        return Ok(BTreeMap::new());
    }
    let val: Value =
        serde_json::from_str(trimmed).map_err(|e| format!("invalid overrides JSON: {e}"))?;
    let Some(obj) = val.as_object() else {
        return Err("parameter overrides must be a JSON object".into());
    };
    let mut map = BTreeMap::new();
    for (k, v) in obj {
        let Some(num) = v.as_f64() else {
            return Err(format!("override '{k}' must be a finite number"));
        };
        if !num.is_finite() {
            return Err(format!("override '{k}' must be finite"));
        }
        map.insert(k.clone(), num);
    }
    Ok(map)
}

fn error_result(errors: Vec<Value>) -> CompileResult {
    let report = json!({
        "ok": false,
        "errors": errors,
        "warnings": [],
    });
    CompileResult {
        positions: Vec::new(),
        normals: Vec::new(),
        indices: Vec::new(),
        edges: Vec::new(),
        report_json: report.to_string(),
    }
}

fn error_kind_str(kind: ErrorKind) -> &'static str {
    match kind {
        ErrorKind::Syntax => "syntax",
        ErrorKind::Model => "model",
        ErrorKind::Kernel => "kernel",
        ErrorKind::Export => "export",
        ErrorKind::Render => "render",
        ErrorKind::Io => "io",
        ErrorKind::FeatureDisabled => "feature_disabled",
        ErrorKind::Usage => "usage",
        _ => "error",
    }
}

fn format_error(err: &Error) -> Value {
    let nearest: Vec<Value> = err
        .nearest()
        .iter()
        .map(|cand| match cand {
            SelectorCandidate::Edge(e) => json!({
                "kind": "edge",
                "id": e.edge_id,
                "distance_mm": e.distance_mm,
                "point_mm": e.midpoint_mm,
                "curve_kind": e.curve_kind,
                "length_mm": e.length_mm,
                "sharp": e.sharp,
            }),
            SelectorCandidate::Face(f) => json!({
                "kind": "face",
                "id": f.face_id,
                "distance_mm": f.distance_mm,
                "point_mm": f.sample_point_mm,
                "surface_kind": f.surface_kind,
                "area_mm2": f.area_mm2,
                "labels": f.labels,
            }),
        })
        .collect();

    json!({
        "kind": error_kind_str(err.kind()),
        "message": err.message(),
        "file": err.file(),
        "line": err.line(),
        "column": err.column(),
        "hint": err.hint(),
        "nearest": nearest,
    })
}

fn byte_to_line_col(source: &str, offset: usize) -> Option<(usize, usize)> {
    let mut clamped = offset.min(source.len());
    while clamped > 0 && !source.is_char_boundary(clamped) {
        clamped -= 1;
    }
    let before = source.get(..clamped)?;
    let line = before.bytes().filter(|&b| b == b'\n').count() + 1;
    let column = before.rsplit('\n').next()?.chars().count() + 1;
    Some((line, column))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compiles_jig_with_overrides_frame_sets_and_exports_step() {
        let source = include_str!("../../../examples/jig.part");
        let mut compiler = PartUpCompiler::new();
        let res = compiler.compile_internal(source, r#"{"pitch": 26}"#);
        let report: Value = serde_json::from_str(&res.report_json).unwrap();
        assert_eq!(report["ok"], true);
        assert_eq!(report["name"], "Drilling jig");
        assert!(!res.positions.is_empty());
        assert!(!res.indices.is_empty());
        assert!(!res.edges.is_empty());
        let dims = report["dimensions_mm"].as_array().unwrap();
        assert!((dims[0].as_f64().unwrap() - 40.0).abs() < 1e-6);
        let frames = report["frames"].as_array().unwrap();
        assert_eq!(frames.len(), 2, "expected frame_sets axes[0..1] in frames");
        assert_eq!(frames[0]["name"], "axes[0]");
        assert_eq!(frames[1]["name"], "axes[1]");

        let step = compiler
            .last_compiled
            .as_ref()
            .unwrap()
            .export_step()
            .unwrap();
        assert!(step.contains("ISO-10303-21;"));
        assert!(step.contains("END-ISO-10303-21;"));
    }

    #[test]
    fn compiles_bearing_plate_with_pmi_metadata_and_ap214_export() {
        let source = include_str!("../../../examples/bearing.part");
        let mut compiler = PartUpCompiler::new();
        let res = compiler.compile_internal(source, "{}");
        let report: Value = serde_json::from_str(&res.report_json).unwrap();
        assert_eq!(report["ok"], true);
        assert_eq!(report["has_pmi"], true);

        let step = compiler
            .last_compiled
            .as_ref()
            .unwrap()
            .export_ap214()
            .unwrap();
        assert!(step.contains("ISO-10303-21;"));
        assert!(step.contains("END-ISO-10303-21;"));
    }

    #[test]
    fn reports_located_syntax_errors_and_rejects_bad_overrides_and_assemblies() {
        let mut compiler = PartUpCompiler::new();
        let res = compiler.compile_internal("partdown 2\npart \"Broken\" {\n  oops\n}", "{}");
        let report: Value = serde_json::from_str(&res.report_json).unwrap();
        assert_eq!(report["ok"], false);
        assert!(!report["errors"].as_array().unwrap().is_empty());

        let bad_ov = compiler.compile_internal("partdown 2\npart \"A\" {}", "[1,2]");
        let bad_ov_rep: Value = serde_json::from_str(&bad_ov.report_json).unwrap();
        assert_eq!(bad_ov_rep["ok"], false);
        assert_eq!(bad_ov_rep["errors"][0]["kind"], "usage");

        let asm = compiler.compile_internal(include_str!("../../../examples/pair.asm"), "{}");
        let asm_rep: Value = serde_json::from_str(&asm.report_json).unwrap();
        assert_eq!(asm_rep["ok"], false);
        assert_eq!(asm_rep["errors"][0]["kind"], "model");
    }

    #[test]
    fn byte_to_line_col_handles_multibyte_and_oob_offsets() {
        let src = "a\nØb";
        // 'Ø' occupies bytes 2..4; byte 3 is mid-character and clamps safely to col 1.
        assert_eq!(byte_to_line_col(src, 3), Some((2, 1)));
        assert_eq!(byte_to_line_col(src, 999), Some((2, 3)));
    }
}
