//! Persistent session engine (`SessionEngine`), stdio JSONL session worker,
//! and optional local Unix-socket daemon shared with `partup mcp` (#243, #256).
//!
//! Kept strictly independent of MCP / JSON-RPC transport:
//! - Explicit `session_id` and monotonic `input_revision` guard against late/stale edits.
//! - Successful revisions are stored as immutable `Arc<StoredRevision>` handles keyed by
//!   `result_id`, separate from session lifetime and from [`partup::IncrementalCache`], under
//!   one unified memory budget (`--max-cache-mb`).
//! - Every revision records its parameter, frame, and imported sibling-file dependencies.

#[cfg(feature = "survey")]
use crate::cli_survey;
use crate::{
    DiffView, LoadedInput, MassInfo, canonical_target, cli_audit, cli_docs, diagnostics,
    diff_payload_json, insert_mass_json, inspect_payload_json, is_step_path, is_stl_path,
    load_stl_cli, mass_from_assembly, mass_from_model, output, read_step_file, read_stl_file,
    stl_error_code, verify_exported_step,
};
use base64::Engine as _;
use partup::ir::Measurements;
use serde_json::{Map, Value, json};
use std::{
    collections::{BTreeMap, BTreeSet, HashSet},
    fs,
    io::{self, BufRead, BufReader, Write},
    path::{Path, PathBuf},
    sync::Arc,
    time::{Instant, UNIX_EPOCH},
};

const MAX_REQUEST_BYTES: usize = 64 * 1024 * 1024;
const MAX_RESPONSE_BYTES: usize = 128 * 1024 * 1024;
const MAX_STEP_CACHE_ENTRIES: usize = 8;
const MAX_STORED_REVISIONS: usize = 16;
const MAX_RENDERS_PER_REQUEST: usize = 32;
const DEFAULT_SESSION_ID: &str = "default";

/// An inline PNG image produced alongside a session JSON payload (used by MCP image blocks
/// or base64-inline session replies).
#[derive(Debug, Clone)]
pub struct InlineImage {
    pub label: String,
    pub png_base64: String,
}

/// Structured response from a [`SessionEngine`] operation.
#[derive(Debug, Clone)]
pub struct SessionReply {
    pub payload: Value,
    pub images: Vec<InlineImage>,
}

enum CachedAsset {
    Step(Arc<partup::LoadedStep>),
    Stl(Arc<partup::LoadedStl>),
}

struct CachedStep {
    path: PathBuf,
    len: u64,
    mtime_nanos: u128,
    content_hash: u64,
    approx_bytes: usize,
    last_used: u64,
    loaded: CachedAsset,
}

#[derive(Debug, Clone)]
struct RevisionParamDep {
    name: String,
    value: f64,
    default: f64,
    overridden: bool,
}

#[derive(Debug, Clone)]
struct RevisionFrameDep {
    name: String,
    origin_mm: [f64; 3],
    x: [f64; 3],
    z: [f64; 3],
}

#[derive(Debug, Clone)]
struct RevisionImportDep {
    file: String,
    bytes: u64,
    content_hash: String,
}

#[derive(Debug, Clone, Default)]
struct RevisionDependencies {
    parameters: Vec<RevisionParamDep>,
    frames: Vec<RevisionFrameDep>,
    imports: Vec<RevisionImportDep>,
}

impl RevisionDependencies {
    fn to_json(&self, compact: bool) -> Value {
        let params: Vec<Value> = self
            .parameters
            .iter()
            .map(|p| {
                if compact {
                    json!({ "name": p.name, "value": p.value, "overridden": p.overridden })
                } else {
                    json!({
                        "name": p.name,
                        "value": p.value,
                        "default": p.default,
                        "overridden": p.overridden,
                    })
                }
            })
            .collect();
        let frames: Vec<Value> = self
            .frames
            .iter()
            .map(|f| {
                if compact {
                    json!({ "name": f.name, "origin_mm": f.origin_mm, "z": f.z })
                } else {
                    json!({
                        "name": f.name,
                        "origin_mm": f.origin_mm,
                        "x": f.x,
                        "z": f.z,
                    })
                }
            })
            .collect();
        let imports: Vec<Value> = self
            .imports
            .iter()
            .map(|i| {
                json!({
                    "file": i.file,
                    "bytes": i.bytes,
                    "content_hash": i.content_hash,
                })
            })
            .collect();
        json!({
            "parameters": params,
            "frames": frames,
            "imports": imports,
        })
    }
}

struct StoredRevision {
    result_id: String,
    session_id: String,
    input_revision: Option<u64>,
    name: String,
    source: String,
    anchor_path: Option<PathBuf>,
    overrides: BTreeMap<String, f64>,
    measurements: Measurements,
    topology: partup::TopologySummary,
    mass: MassInfo,
    faces: usize,
    dependencies: RevisionDependencies,
    loaded: LoadedInput,
    approx_bytes: usize,
}

#[derive(Default)]
struct SessionState {
    latest_input_revision: Option<u64>,
    last_good_id: Option<String>,
    revision_ids: Vec<String>,
    good_revision_ids: Vec<String>,
}

/// Long-lived stateful compilation, inspection, diff, and rendering engine.
///
/// Owns:
/// - a bounded [`partup::IncrementalCache`] for Partdown feature-prefix reuse,
/// - a bounded LRU cache of loaded `.step` files,
/// - a bounded LRU store of immutable [`StoredRevision`] snapshots (separate from session
///   lifetime so agents can compare alternatives and recover after failed edits),
/// - lightweight per-session revision cursors (`session_id` -> `latest_input_revision`,
///   `last_good_id`).
pub struct SessionEngine {
    cache: partup::IncrementalCache,
    component_cache: partup::ComponentCache,
    assembly_baselines: BTreeMap<String, Arc<partup::AssemblyBaseline>>,
    step_cache: Vec<CachedStep>,
    step_cache_bytes: usize,
    max_step_cache_bytes: usize,
    step_tick: u64,
    revisions: Vec<Arc<StoredRevision>>,
    revision_bytes: usize,
    max_revision_bytes: usize,
    next_rev_seq: u64,
    sessions: BTreeMap<String, SessionState>,
    max_import_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
    requests: u64,
}

impl SessionEngine {
    pub fn new(
        max_cache_bytes: usize,
        max_import_bytes: Option<u64>,
        max_stl_triangles: Option<usize>,
    ) -> Self {
        let bounded = max_cache_bytes.max(1024 * 1024);
        let brep_budget = (bounded * 3 / 8).max(384 * 1024);
        let comp_budget = (bounded / 4).max(256 * 1024);
        let remaining = bounded
            .saturating_sub(brep_budget)
            .saturating_sub(comp_budget);
        let step_budget = (remaining / 2).max(192 * 1024);
        let rev_budget = remaining.saturating_sub(step_budget).max(192 * 1024);
        Self {
            cache: partup::IncrementalCache::with_limits(partup::DEFAULT_MAX_ENTRIES, brep_budget),
            component_cache: partup::ComponentCache::with_limits(64, comp_budget),
            assembly_baselines: BTreeMap::new(),
            step_cache: Vec::new(),
            step_cache_bytes: 0,
            max_step_cache_bytes: step_budget,
            step_tick: 0,
            revisions: Vec::new(),
            revision_bytes: 0,
            max_revision_bytes: rev_budget,
            next_rev_seq: 0,
            sessions: BTreeMap::new(),
            max_import_bytes,
            max_stl_triangles,
            requests: 0,
        }
    }

    pub fn dispatch(&mut self, op: &str, params: &Value) -> SessionReply {
        self.requests += 1;
        match op {
            "build_verify_render" => self.op_build_verify_render(params),
            "inspect" => self.op_inspect(params),
            "diff" => self.op_diff(params),
            "docs" => self.op_docs(params),
            "crop_image" => crate::cli_crop::op_crop_image(params),
            "revisions" => self.op_revisions(params),
            "assembly_contract" => self.op_assembly_contract(params),
            "assembly_integrate" => self.op_assembly_integrate(params),
            "scaffold_stubs" => crate::cli_stubs::op_scaffold_stubs(params, self.max_import_bytes),
            "status" => SessionReply {
                payload: json!({
                    "ok": true,
                    "op": "status",
                    "version": env!("CARGO_PKG_VERSION"),
                    "requests": self.requests,
                    "cache_entries": self.cache.entries(),
                    "retained_bytes": self.cache.retained_bytes(),
                    "component_cache_entries": self.component_cache.len(),
                    "component_cache_bytes": self.component_cache.approx_bytes(),
                    "step_cache_entries": self.step_cache.len(),
                    "step_cache_bytes": self.step_cache_bytes,
                    "stored_revisions": self.revisions.len(),
                    "revision_store_bytes": self.revision_bytes,
                    "sessions": self.sessions.len(),
                }),
                images: Vec::new(),
            },
            "clear_cache" => {
                self.clear_all_caches();
                SessionReply {
                    payload: json!({
                        "ok": true,
                        "op": "clear_cache",
                        "cache_entries": 0,
                        "component_cache_entries": 0,
                        "step_cache_entries": 0,
                        "stored_revisions": 0,
                    }),
                    images: Vec::new(),
                }
            }
            other => usage_error(
                other,
                format!(
                    "unknown session operation '{other}'; expected build_verify_render, inspect, diff, docs, crop_image, revisions, assembly_contract, assembly_integrate, scaffold_stubs, status, or clear_cache"
                ),
            ),
        }
    }

    fn clear_all_caches(&mut self) {
        self.cache.clear();
        self.component_cache.clear();
        self.assembly_baselines.clear();
        self.step_cache.clear();
        self.step_cache_bytes = 0;
        self.revisions.clear();
        self.revision_bytes = 0;
        for st in self.sessions.values_mut() {
            st.last_good_id = None;
            st.revision_ids.clear();
            st.good_revision_ids.clear();
        }
    }

    fn compile_opts(&self) -> partup::CompileOptions {
        partup::CompileOptions {
            max_import_bytes: self.max_import_bytes,
            max_stl_triangles: self.max_stl_triangles,
        }
    }

    fn resolve_revision_id(&self, session_id: &str, id_or_alias: &str) -> Result<String, String> {
        if id_or_alias == "last_good" {
            self.sessions
                .get(session_id)
                .and_then(|s| s.last_good_id.clone())
                .ok_or_else(|| {
                    format!("session '{session_id}' has no stored last_good revision yet")
                })
        } else {
            Ok(id_or_alias.to_owned())
        }
    }

    fn get_revision(
        &mut self,
        session_id: &str,
        id_or_alias: &str,
    ) -> Result<Arc<StoredRevision>, String> {
        let target = self.resolve_revision_id(session_id, id_or_alias)?;
        let Some(pos) = self.revisions.iter().position(|r| r.result_id == target) else {
            return Err(format!(
                "revision '{target}' not found (it may have been evicted or never created)"
            ));
        };
        // Update LRU touch by cloning metadata? Keep StoredRevision immutable behind Arc;
        // move touched entry to the end of `self.revisions` so front is LRU.
        let rev = self.revisions.remove(pos);
        self.revisions.push(Arc::clone(&rev));
        Ok(rev)
    }

    fn store_revision(&mut self, rev: StoredRevision) -> Option<String> {
        self.store_revision_with_flag(rev, true)
    }

    fn store_revision_with_flag(
        &mut self,
        rev: StoredRevision,
        update_last_good: bool,
    ) -> Option<String> {
        let id = rev.result_id.clone();
        let approx = rev.approx_bytes;
        let session_id = rev.session_id.clone();

        if approx > self.max_revision_bytes {
            // Exceeds store budget: leave prior session last_good_id intact and omit result_id.
            return None;
        }
        while !self.revisions.is_empty()
            && (self.revisions.len() >= MAX_STORED_REVISIONS
                || self.revision_bytes.saturating_add(approx) > self.max_revision_bytes)
        {
            let evicted = self.revisions.remove(0);
            self.revision_bytes = self.revision_bytes.saturating_sub(evicted.approx_bytes);
            self.assembly_baselines.remove(&evicted.result_id);
            if let Some(st) = self.sessions.get_mut(&evicted.session_id) {
                st.revision_ids.retain(|rid| rid != &evicted.result_id);
                st.good_revision_ids.retain(|rid| rid != &evicted.result_id);
                if st.last_good_id.as_deref() == Some(evicted.result_id.as_str()) {
                    st.last_good_id = st.good_revision_ids.last().cloned();
                }
            }
        }
        self.revision_bytes = self.revision_bytes.saturating_add(approx);
        self.revisions.push(Arc::new(rev));
        let st = self.sessions.entry(session_id).or_default();
        if update_last_good {
            st.last_good_id = Some(id.clone());
            st.good_revision_ids.push(id.clone());
        }
        st.revision_ids.push(id.clone());
        Some(id)
    }

    fn insert_cached_asset(
        &mut self,
        canon: PathBuf,
        len: u64,
        mtime_nanos: u128,
        content_hash: u64,
        approx_bytes: usize,
        loaded: CachedAsset,
    ) {
        if let Some(old) = self.step_cache.iter().position(|e| e.path == canon) {
            let removed = self.step_cache.remove(old);
            self.step_cache_bytes = self.step_cache_bytes.saturating_sub(removed.approx_bytes);
        }
        if approx_bytes <= self.max_step_cache_bytes {
            while !self.step_cache.is_empty()
                && (self.step_cache.len() >= MAX_STEP_CACHE_ENTRIES
                    || self.step_cache_bytes.saturating_add(approx_bytes)
                        > self.max_step_cache_bytes)
            {
                if let Some((evict_idx, _)) = self
                    .step_cache
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, e)| e.last_used)
                {
                    let removed = self.step_cache.remove(evict_idx);
                    self.step_cache_bytes =
                        self.step_cache_bytes.saturating_sub(removed.approx_bytes);
                } else {
                    break;
                }
            }
            self.step_tick += 1;
            self.step_cache_bytes = self.step_cache_bytes.saturating_add(approx_bytes);
            self.step_cache.push(CachedStep {
                path: canon,
                len,
                mtime_nanos,
                content_hash,
                approx_bytes,
                last_used: self.step_tick,
                loaded,
            });
        }
    }

    fn load_step_cached(
        &mut self,
        path: &Path,
        warnings: &mut Vec<String>,
    ) -> Result<Arc<partup::LoadedStep>, Vec<Value>> {
        let canon = fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
        let bytes = read_step_file(&canon, self.max_import_bytes)?;
        let len = bytes.len() as u64;
        let mtime_nanos = fs::metadata(&canon)
            .ok()
            .and_then(|m| m.modified().ok())
            .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let content_hash = fnv1a_64(&bytes);

        if let Some(pos) = self.step_cache.iter().position(|e| {
            e.path == canon
                && e.len == len
                && e.mtime_nanos == mtime_nanos
                && e.content_hash == content_hash
                && matches!(e.loaded, CachedAsset::Step(_))
        }) {
            self.step_tick += 1;
            self.step_cache[pos].last_used = self.step_tick;
            if let CachedAsset::Step(ref loaded) = self.step_cache[pos].loaded {
                for w in loaded.warnings() {
                    warnings.push(w.clone());
                }
                return Ok(Arc::clone(loaded));
            }
        }

        let name = canon.file_stem().and_then(|s| s.to_str()).unwrap_or("step");
        let loaded = Arc::new(
            partup::load_step(&bytes, name)
                .map_err(|e| diagnostics::diagnostic(path, "E_MODEL", e))?,
        );
        for w in loaded.warnings() {
            warnings.push(w.clone());
        }
        let approx_bytes = bytes.len().saturating_mul(2).max(4096);
        self.insert_cached_asset(
            canon,
            len,
            mtime_nanos,
            content_hash,
            approx_bytes,
            CachedAsset::Step(Arc::clone(&loaded)),
        );
        Ok(loaded)
    }

    fn load_stl_cached(
        &mut self,
        path: &Path,
        warnings: &mut Vec<String>,
    ) -> Result<Arc<partup::LoadedStl>, Vec<Value>> {
        let canon = fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
        let bytes = read_stl_file(&canon, self.max_import_bytes)?;
        let len = bytes.len() as u64;
        let mtime_nanos = fs::metadata(&canon)
            .ok()
            .and_then(|m| m.modified().ok())
            .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let content_hash = fnv1a_64(&bytes);

        if let Some(pos) = self.step_cache.iter().position(|e| {
            e.path == canon
                && e.len == len
                && e.mtime_nanos == mtime_nanos
                && e.content_hash == content_hash
                && matches!(e.loaded, CachedAsset::Stl(_))
        }) {
            self.step_tick += 1;
            self.step_cache[pos].last_used = self.step_tick;
            if let CachedAsset::Stl(ref loaded) = self.step_cache[pos].loaded {
                for w in loaded.warnings() {
                    warnings.push(w.clone());
                }
                return Ok(Arc::clone(loaded));
            }
        }

        let name = canon.file_stem().and_then(|s| s.to_str()).unwrap_or("stl");
        let loaded = Arc::new(
            load_stl_cli(&bytes, name, self.max_stl_triangles)
                .map_err(|e| diagnostics::diagnostic(path, stl_error_code(&e), e))?,
        );
        for w in loaded.warnings() {
            warnings.push(w.clone());
        }
        let approx_bytes = loaded.approx_heap_bytes().max(bytes.len()).max(4096);
        self.insert_cached_asset(
            canon,
            len,
            mtime_nanos,
            content_hash,
            approx_bytes,
            CachedAsset::Stl(Arc::clone(&loaded)),
        );
        Ok(loaded)
    }

    fn compile_part_source(
        &mut self,
        source: &str,
        anchor_path: Option<&Path>,
        overrides: &BTreeMap<String, f64>,
        asm_options: Option<&partup::AssemblyOptions>,
        warnings: &mut Vec<String>,
    ) -> Result<(CompiledDocument, Vec<RevisionImportDep>), Vec<Value>> {
        let display_path = anchor_path.unwrap_or_else(|| Path::new("<inline.part>"));
        let doc = partup::document_header(source)
            .map_err(|e| diagnostics::syntax(display_path, source, &e, false))?;
        let geometry = |e: partup::Error| diagnostics::model(display_path, source, &e);
        if doc.kind == partup::DocumentKind::Assembly {
            let Some(asm_path) = anchor_path else {
                return Err(diagnostics::diagnostic(
                    display_path,
                    "E_USAGE",
                    "inline assembly requires 'path' or 'base_dir' to resolve component files",
                ));
            };
            let effective_opts = asm_options.cloned().unwrap_or(partup::AssemblyOptions {
                max_import_bytes: self.max_import_bytes,
                max_stl_triangles: self.max_stl_triangles,
                ..Default::default()
            });
            let a =
                partup::compile_assembly_pose_report(source, asm_path, overrides, &effective_opts)
                    .map_err(geometry)?;
            warnings.extend(a.warnings().iter().cloned());
            let imports = collect_assembly_imports(source, Some(asm_path), self.max_import_bytes);
            return Ok((CompiledDocument::Assembly(Box::new(a)), imports));
        }
        if asm_options
            .is_some_and(|o| o.pose.is_some() || o.check_all_poses || o.sweep_steps.is_some())
        {
            return Err(diagnostics::diagnostic(
                display_path,
                "E_USAGE",
                "'pose', 'check_poses', and 'sweep_steps' are only supported for assembly (.asm) inputs",
            ));
        }
        let part = partup::parse(source)
            .map_err(|e| diagnostics::syntax(display_path, source, &e, true))?;
        if !overrides.is_empty() {
            diagnostics::check_names_for(&part, display_path, overrides)?;
        }
        let compiled = if let Some(path) = anchor_path {
            self.cache
                .compile_at_report_with_options(&part, overrides, path, self.compile_opts())
                .map_err(geometry)?
        } else {
            self.cache
                .compile_report(&part, overrides)
                .map_err(geometry)?
        };
        for w in compiled.warnings() {
            warnings.push(diagnostics::format_warning(display_path, source, w));
        }
        let imports = collect_part_imports(&part, anchor_path, self.max_import_bytes);
        Ok((CompiledDocument::Part(Arc::new(compiled)), imports))
    }

    fn load_input_cached(
        &mut self,
        path: Option<&Path>,
        source: Option<&str>,
        overrides: &BTreeMap<String, f64>,
        pose: Option<&str>,
        warnings: &mut Vec<String>,
    ) -> Result<SessionSolid, Vec<Value>> {
        let asm_opts = pose.map(|p| partup::AssemblyOptions {
            pose: Some(p.to_owned()),
            check_all_poses: false,
            sweep_steps: None,
            max_import_bytes: self.max_import_bytes,
            max_stl_triangles: self.max_stl_triangles,
        });
        if let Some(src) = source {
            let (doc, _) =
                self.compile_part_source(src, path, overrides, asm_opts.as_ref(), warnings)?;
            return Ok(match doc {
                CompiledDocument::Part(compiled) => {
                    SessionSolid::Owned(LoadedInput::Part(compiled))
                }
                CompiledDocument::Assembly(assembly) => {
                    SessionSolid::Owned(LoadedInput::Assembly(assembly))
                }
            });
        }
        let Some(p) = path else {
            return Err(diagnostics::diagnostic(
                Path::new("<session>"),
                "E_USAGE",
                "expected either 'path' or 'source'",
            ));
        };
        if is_step_path(p) {
            if pose.is_some() {
                return Err(diagnostics::diagnostic(
                    p,
                    "E_USAGE",
                    "'pose' is only supported for assembly (.asm) inputs",
                ));
            }
            let loaded = self.load_step_cached(p, warnings)?;
            return Ok(SessionSolid::Step(loaded));
        }
        if is_stl_path(p) {
            if pose.is_some() {
                return Err(diagnostics::diagnostic(
                    p,
                    "E_USAGE",
                    "'pose' is only supported for assembly (.asm) inputs",
                ));
            }
            let loaded = self.load_stl_cached(p, warnings)?;
            return Ok(SessionSolid::Stl(loaded));
        }
        let src = fs::read_to_string(p).map_err(|e| diagnostics::diagnostic(p, "E_INPUT", e))?;
        let (doc, _) =
            self.compile_part_source(&src, Some(p), overrides, asm_opts.as_ref(), warnings)?;
        Ok(match doc {
            CompiledDocument::Part(compiled) => SessionSolid::Owned(LoadedInput::Part(compiled)),
            CompiledDocument::Assembly(assembly) => {
                SessionSolid::Owned(LoadedInput::Assembly(assembly))
            }
        })
    }

    fn op_build_verify_render(&mut self, params: &Value) -> SessionReply {
        let t0 = Instant::now();
        let Some(obj) = params.as_object() else {
            return usage_error("build_verify_render", "params must be a JSON object");
        };
        let session_id = match parse_opt_str(obj, "session_id") {
            Ok(Some(s)) if !s.trim().is_empty() => s.trim().to_owned(),
            Ok(Some(_)) => {
                return usage_error("build_verify_render", "'session_id' must be non-empty");
            }
            Ok(None) => DEFAULT_SESSION_ID.to_owned(),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let input_revision = match parse_opt_u64(obj, "input_revision") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let request_id = match parse_opt_str(obj, "request_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let clear_cache = match parse_opt_bool(obj, "clear_cache") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let compact = match parse_opt_bool(obj, "compact") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let run_audit = match parse_opt_bool(obj, "audit") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let force = match parse_opt_bool(obj, "force") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let ap242 = match parse_opt_bool(obj, "ap242") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let verify_step = match parse_opt_bool(obj, "verify_step") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let min_wall = match parse_opt_nonneg_f64(obj, "min_wall") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let min_fillet = match parse_opt_nonneg_f64(obj, "min_fillet") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let max_solids = match parse_opt_pos_usize(obj, "max_solids") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let assembly_mode = match parse_opt_bool(obj, "assembly") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        if !run_audit && min_fillet.is_some() {
            return usage_error("build_verify_render", "'min_fillet' requires 'audit: true'");
        }
        if !run_audit && min_wall.is_some_and(|w| w <= 0.0) {
            return usage_error(
                "build_verify_render",
                "'min_wall' must be positive when 'audit' is false",
            );
        }
        let overrides = match parse_overrides(obj.get("overrides")) {
            Ok(m) => m,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let pose = match parse_opt_pose(obj) {
            Ok(p) => p,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let check_poses = match parse_opt_bool(obj, "check_poses") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let sweep_steps = match parse_opt_sweep_steps(obj) {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let top_explode = match parse_opt_explode(obj, "explode") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let top_cutouts = match parse_opt_cutouts(obj, "cutouts") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let top_color_by_solid = match parse_opt_bool(obj, "color_by_solid") {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let defaults = RenderDefaults {
            explode: top_explode.unwrap_or(0.0),
            cutouts: top_cutouts.clone().unwrap_or_default(),
            color_by_solid: top_color_by_solid.unwrap_or(false),
        };
        let render_specs = match parse_render_specs(obj.get("renders"), force, &defaults) {
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        if top_explode.is_some_and(|e| e > 0.0) && render_specs.is_empty() {
            return usage_error("build_verify_render", "'explode' requires 'renders'");
        }
        if top_cutouts.as_ref().is_some_and(|c| !c.is_empty()) && render_specs.is_empty() {
            return usage_error("build_verify_render", "'cutouts' requires 'renders'");
        }
        if top_color_by_solid == Some(true) && render_specs.is_empty() {
            return usage_error("build_verify_render", "'color_by_solid' requires 'renders'");
        }
        let diff_against = match parse_opt_str(obj, "diff_against") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let diff_against_result = match parse_opt_str(obj, "diff_against_result") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("build_verify_render", e),
        };
        if diff_against.is_some() && diff_against_result.is_some() {
            return usage_error(
                "build_verify_render",
                "specify at most one of 'diff_against' or 'diff_against_result'",
            );
        }
        let diff_render_spec = match obj.get("diff_render") {
            None | Some(Value::Null) => None,
            Some(v) => {
                match parse_single_render_spec(v, force, false, &RenderDefaults::default()) {
                    Ok(s) => Some(s),
                    Err(e) => return usage_error("build_verify_render", e),
                }
            }
        };
        if diff_render_spec.is_some() && diff_against.is_none() && diff_against_result.is_none() {
            return usage_error(
                "build_verify_render",
                "'diff_render' requires 'diff_against' or 'diff_against_result'",
            );
        }
        let output_step = match parse_opt_str(obj, "output_step") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let output_stl = match parse_opt_str(obj, "output_stl") {
            Ok(Some("")) => {
                return usage_error("build_verify_render", "'output_stl' must be non-empty");
            }
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let mesh_tol_mm = match parse_opt_pos_f64(obj, "mesh_tol_mm") {
            Ok(Some(v)) if !(1e-5..=1e6).contains(&v) => {
                return usage_error(
                    "build_verify_render",
                    "'mesh_tol_mm' must be between 1e-5 and 1e6 mm",
                );
            }
            Ok(v) => v,
            Err(e) => return usage_error("build_verify_render", e),
        };
        let stl_ascii = match parse_opt_bool(obj, "stl_ascii") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("build_verify_render", e),
        };
        if mesh_tol_mm.is_some() && output_stl.is_none() {
            return usage_error("build_verify_render", "'mesh_tol_mm' requires 'output_stl'");
        }
        if stl_ascii && output_stl.is_none() {
            return usage_error(
                "build_verify_render",
                "'stl_ascii: true' requires 'output_stl'",
            );
        }
        if ap242 && output_step.is_none() && !verify_step {
            return usage_error(
                "build_verify_render",
                "'ap242: true' requires 'output_step' or 'verify_step: true'",
            );
        }
        let path_buf = match parse_opt_str(obj, "path") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let base_dir = match parse_opt_str(obj, "base_dir") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let inline_source = match parse_opt_str(obj, "source") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("build_verify_render", e),
        };
        let from_result_id = match parse_opt_str(obj, "from_result_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("build_verify_render", e),
        };
        if from_result_id.is_some() && (path_buf.is_some() || inline_source.is_some()) {
            return usage_error(
                "build_verify_render",
                "'from_result_id' cannot be combined with 'path' or 'source'",
            );
        }
        if base_dir.is_some()
            && (path_buf.is_some() || from_result_id.is_some() || inline_source.is_none())
        {
            return usage_error(
                "build_verify_render",
                "'base_dir' is only valid with inline 'source' (not 'path' or 'from_result_id')",
            );
        }
        if let Some(ref p) = path_buf
            && inline_source.is_none()
            && (is_step_path(p) || is_stl_path(p))
        {
            return usage_error(
                "build_verify_render",
                "build_verify_render expects a .part or .asm file (use 'inspect' or 'diff' for .step or .stl files)",
            );
        }
        if let Some(ref dir) = base_dir
            && !dir.is_dir()
        {
            return usage_error(
                "build_verify_render",
                format!(
                    "'base_dir' is not an existing directory: '{}'",
                    dir.display()
                ),
            );
        }

        // Guard against stale / out-of-order input revisions in the same session.
        let mut prior_last_good_id = self
            .sessions
            .get(&session_id)
            .and_then(|s| s.last_good_id.clone());
        if let Some(rev_num) = input_revision
            && let Some(latest) = self
                .sessions
                .get(&session_id)
                .and_then(|s| s.latest_input_revision)
            && rev_num < latest
        {
            let mut payload = json!({
                "ok": false,
                "op": "build_verify_render",
                "stale": true,
                "session_id": session_id,
                "input_revision": rev_num,
                "superseded_by_revision": latest,
                "last_good_id": prior_last_good_id,
                "errors": [{
                    "file": null,
                    "line": null,
                    "column": null,
                    "code": "E_STALE",
                    "message": format!(
                        "stale input_revision {rev_num} for session '{session_id}' (latest is {latest}); ignoring without overwriting newer state"
                    ),
                }],
                "warnings": [],
            });
            if let Some(ref rid) = request_id {
                payload
                    .as_object_mut()
                    .unwrap()
                    .insert("request_id".into(), json!(rid));
            }
            return SessionReply {
                payload,
                images: Vec::new(),
            };
        }

        // Resolve optional `from_result_id` (e.g. "last_good" or "rev-3") before clear_cache.
        let (effective_overrides, anchor_path, source_owned) = if let Some(ref rid) = from_result_id
        {
            let rev = match self.get_revision(&session_id, rid) {
                Ok(r) => r,
                Err(e) => return usage_error("build_verify_render", e),
            };
            let mut merged_overrides = rev.overrides.clone();
            for (k, v) in overrides {
                merged_overrides.insert(k, v);
            }
            (
                merged_overrides,
                rev.anchor_path.clone(),
                rev.source.clone(),
            )
        } else {
            let anchor: Option<PathBuf> = path_buf.clone().or(base_dir);
            let src = match (inline_source, path_buf.as_deref()) {
                (Some(src), _) => src,
                (None, Some(p)) => match fs::read_to_string(p) {
                    Ok(s) => s,
                    Err(e) => {
                        return session_error_reply(
                            "build_verify_render",
                            p,
                            diagnostics::diagnostic(p, "E_INPUT", e),
                            Vec::new(),
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                },
                (None, None) => {
                    return usage_error(
                        "build_verify_render",
                        "expected 'path', 'source', or 'from_result_id' parameter",
                    );
                }
            };
            (overrides, anchor, src)
        };

        let display_path = anchor_path
            .as_deref()
            .filter(|p| !p.is_dir())
            .unwrap_or_else(|| Path::new("<inline.part>"));

        // Pre-validate all output paths against all inputs, duplicates, and existing non-force files.
        let mut protected_inputs: Vec<&Path> = Vec::new();
        if let Some(ref p) = path_buf {
            protected_inputs.push(p.as_path());
        }
        if let Some(ref r) = diff_against {
            protected_inputs.push(r.as_path());
        }
        let mut requested_outputs: Vec<(&Path, bool)> = Vec::new();
        if let Some(ref out_p) = output_step {
            requested_outputs.push((out_p.as_path(), force));
        }
        if let Some(ref out_p) = output_stl {
            requested_outputs.push((out_p.as_path(), force));
        }
        for spec in &render_specs {
            if let Some(ref out_p) = spec.output {
                requested_outputs.push((out_p.as_path(), spec.force));
            }
        }
        if let Some(ref spec) = diff_render_spec
            && let Some(ref out_p) = spec.output
        {
            requested_outputs.push((out_p.as_path(), spec.force));
        }
        if let Err((code, path, msg)) = validate_output_paths(&requested_outputs, &protected_inputs)
        {
            if let Some(p) = path {
                return session_error_reply(
                    "build_verify_render",
                    display_path,
                    diagnostics::diagnostic(p, code, msg),
                    Vec::new(),
                    &session_id,
                    input_revision,
                    request_id.as_deref(),
                    prior_last_good_id.as_deref(),
                );
            }
            return usage_error("build_verify_render", msg);
        }

        // Resolve `diff_against_result` before any clear_cache wipes it.
        let diff_target_rev = if let Some(ref rid) = diff_against_result {
            match self.get_revision(&session_id, rid) {
                Ok(r) => Some(r),
                Err(e) => return usage_error("build_verify_render", e),
            }
        } else {
            None
        };

        // Snapshot prior good revision; clear it too if `clear_cache` wipes the store.
        let mut prior_good_rev = prior_last_good_id
            .as_deref()
            .and_then(|id| self.revisions.iter().find(|r| r.result_id == id).cloned());
        if clear_cache {
            self.clear_all_caches();
            prior_last_good_id = None;
            prior_good_rev = None;
        }
        if let Some(rev_num) = input_revision {
            let st = self.sessions.entry(session_id.clone()).or_default();
            st.latest_input_revision = Some(rev_num);
        }

        let mut warnings = Vec::new();
        let asm_options = partup::AssemblyOptions {
            pose: pose.clone(),
            check_all_poses: check_poses,
            sweep_steps,
            max_import_bytes: self.max_import_bytes,
            max_stl_triangles: self.max_stl_triangles,
        };
        let (doc, import_deps) = match self.compile_part_source(
            &source_owned,
            anchor_path.as_deref(),
            &effective_overrides,
            Some(&asm_options),
            &mut warnings,
        ) {
            Ok(d) => d,
            Err(errs) => {
                return session_error_reply(
                    "build_verify_render",
                    display_path,
                    errs,
                    warnings,
                    &session_id,
                    input_revision,
                    request_id.as_deref(),
                    prior_last_good_id.as_deref(),
                );
            }
        };

        // Capture primary cache stats immediately (before any diff_against compile).
        let primary_stats = match &doc {
            CompiledDocument::Part(_) => self.cache.last_stats().clone(),
            CompiledDocument::Assembly(_) => partup::BuildStats {
                cache_entries: self.cache.entries(),
                retained_bytes: self.cache.retained_bytes(),
                ..Default::default()
            },
        };

        let mut images = Vec::new();
        let mut design_checks = Vec::new();
        let mut assembly_collisions: Vec<partup::CollisionPair> = Vec::new();
        let mut assembly_poses: Option<BTreeMap<String, BTreeMap<String, f64>>> = None;
        let audit_report: Option<partup::AuditReport>;
        let mut step_audit_report: Option<partup::AuditReport> = None;
        let mut valid_step: Option<bool> = None;
        let mut verify_errors: Vec<Value> = Vec::new();
        let mut staged_outputs: Vec<output::Pending<'_>> = Vec::new();
        let mut rendered_items: Vec<Value> = Vec::new();
        struct SessionStlMeta {
            path: String,
            bytes: usize,
            triangles: usize,
            watertight: bool,
        }
        let mut stl_meta: Option<SessionStlMeta> = None;
        let stl_opts = partup::StlOptions {
            mesh_tol_mm,
            ascii: stl_ascii,
        };

        let mut part_audit_opts = if assembly_mode {
            partup::AuditOptions::for_assembly()
        } else {
            partup::AuditOptions::default()
        };
        if let Some(w) = min_wall {
            part_audit_opts.min_wall_mm = w;
        }
        if let Some(f) = min_fillet {
            part_audit_opts.min_fillet_mm = f;
        }
        if let Some(s) = max_solids {
            part_audit_opts.max_solids = Some(s);
        }
        let check_min_wall = min_wall.filter(|&w| w > 0.0);

        let (name, g, mass, faces, topology, deps, step_bytes_for_diff, loaded_for_diff) = match doc
        {
            CompiledDocument::Part(compiled) => {
                let model = compiled.model();
                design_checks.extend(model.checks.iter().cloned());
                let rep = if run_audit {
                    Some(compiled.audit(&part_audit_opts))
                } else {
                    None
                };
                let direct_wall = if rep.is_none() && check_min_wall.is_some() {
                    compiled.measure_min_wall()
                } else {
                    None
                };
                let wall_ref = rep
                    .as_ref()
                    .and_then(|r| r.min_wall.as_ref())
                    .or(direct_wall.as_ref());
                cli_audit::append_cli_checks(
                    &mut design_checks,
                    compiled.model().measurements().solids,
                    wall_ref,
                    check_min_wall,
                    max_solids,
                );
                audit_report = rep;

                if !render_specs.is_empty() {
                    match compiled.prepare_preview() {
                        Ok(preview) => {
                            for spec in &render_specs {
                                match render_from_preview(
                                    &preview,
                                    spec,
                                    display_path,
                                    &mut warnings,
                                    &mut images,
                                    &mut staged_outputs,
                                ) {
                                    Ok(item) => rendered_items.push(item),
                                    Err(errs) => {
                                        return session_error_reply(
                                            "build_verify_render",
                                            display_path,
                                            errs,
                                            warnings,
                                            &session_id,
                                            input_revision,
                                            request_id.as_deref(),
                                            prior_last_good_id.as_deref(),
                                        );
                                    }
                                }
                            }
                            if let Some(ref stl_path) = output_stl {
                                let stl_res = if stl_opts.mesh_tol_mm.is_none() {
                                    preview.export_stl(&model.name, stl_opts.ascii)
                                } else {
                                    compiled.export_stl_with(&stl_opts)
                                };
                                let stl_exp = match stl_res {
                                    Ok(s) => s,
                                    Err(e) => {
                                        return session_error_reply(
                                            "build_verify_render",
                                            display_path,
                                            diagnostics::diagnostic(display_path, "E_EXPORT", e),
                                            warnings,
                                            &session_id,
                                            input_revision,
                                            request_id.as_deref(),
                                            prior_last_good_id.as_deref(),
                                        );
                                    }
                                };
                                for w in &stl_exp.warnings {
                                    if !warnings.contains(w) {
                                        warnings.push(w.clone());
                                    }
                                }
                                if !stl_exp.watertight {
                                    warnings.push("exported STL mesh is not watertight".into());
                                }
                                let mut pending =
                                    match output::Pending::new(stl_path, display_path, force) {
                                        Ok(p) => p,
                                        Err(errs) => {
                                            return session_error_reply(
                                                "build_verify_render",
                                                display_path,
                                                errs,
                                                warnings,
                                                &session_id,
                                                input_revision,
                                                request_id.as_deref(),
                                                prior_last_good_id.as_deref(),
                                            );
                                        }
                                    };
                                if let Err(errs) = pending.stage(&stl_exp.bytes) {
                                    return session_error_reply(
                                        "build_verify_render",
                                        display_path,
                                        errs,
                                        warnings,
                                        &session_id,
                                        input_revision,
                                        request_id.as_deref(),
                                        prior_last_good_id.as_deref(),
                                    );
                                }
                                staged_outputs.push(pending);
                                stl_meta = Some(SessionStlMeta {
                                    path: stl_path.to_string_lossy().into_owned(),
                                    bytes: stl_exp.bytes.len(),
                                    triangles: stl_exp.triangles,
                                    watertight: stl_exp.watertight,
                                });
                            }
                        }
                        Err(e) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                diagnostics::diagnostic(display_path, "E_RENDER", e),
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    }
                } else if let Some(ref stl_path) = output_stl {
                    let stl_exp = match compiled.export_stl_with(&stl_opts) {
                        Ok(s) => s,
                        Err(e) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                diagnostics::diagnostic(display_path, "E_EXPORT", e),
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    for w in &stl_exp.warnings {
                        warnings.push(w.clone());
                    }
                    if !stl_exp.watertight {
                        warnings.push("exported STL mesh is not watertight".into());
                    }
                    let mut pending = match output::Pending::new(stl_path, display_path, force) {
                        Ok(p) => p,
                        Err(errs) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                errs,
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    if let Err(errs) = pending.stage(&stl_exp.bytes) {
                        return session_error_reply(
                            "build_verify_render",
                            display_path,
                            errs,
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                    staged_outputs.push(pending);
                    stl_meta = Some(SessionStlMeta {
                        path: stl_path.to_string_lossy().into_owned(),
                        bytes: stl_exp.bytes.len(),
                        triangles: stl_exp.triangles,
                        watertight: stl_exp.watertight,
                    });
                }

                let mut step_text: Option<String> = None;
                if output_step.is_some() || verify_step {
                    let mut pending_opt = if let Some(ref out_path) = output_step {
                        match output::Pending::new(out_path, display_path, force) {
                            Ok(p) => Some(p),
                            Err(errs) => {
                                return session_error_reply(
                                    "build_verify_render",
                                    display_path,
                                    errs,
                                    warnings,
                                    &session_id,
                                    input_revision,
                                    request_id.as_deref(),
                                    prior_last_good_id.as_deref(),
                                );
                            }
                        }
                    } else {
                        None
                    };
                    let want_ap242 = ap242 || !model.pmi.is_empty();
                    let exported = if want_ap242 {
                        #[cfg(feature = "ap242")]
                        {
                            compiled.export_ap242_with_uuids(&partup::UuidPolicy::PartName)
                        }
                        #[cfg(not(feature = "ap242"))]
                        {
                            Err(partup::Error::model(
                                "AP242 export requires the `ap242` feature",
                            ))
                        }
                    } else {
                        compiled.export_step()
                    };
                    let data = match exported {
                        Ok(s) => s,
                        Err(e) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                diagnostics::diagnostic(display_path, "E_EXPORT", e),
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    if let Some(ref mut pending) = pending_opt
                        && let Err(errs) = pending.stage(data.as_bytes())
                    {
                        return session_error_reply(
                            "build_verify_render",
                            display_path,
                            errs,
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                    if verify_step {
                        let verify_path = output_step.as_deref().unwrap_or(display_path);
                        let (ok, rep, errs) = verify_exported_step(
                            verify_path,
                            compiled.verify_step_roundtrip(data.as_bytes()),
                        );
                        valid_step = Some(ok);
                        step_audit_report = rep;
                        verify_errors = errs;
                    }
                    if let Some(pending) = pending_opt {
                        staged_outputs.push(pending);
                    }
                    step_text = Some(data);
                }

                let deps = build_dependencies(
                    &model.parameters,
                    &model.frames,
                    &effective_overrides,
                    import_deps,
                );
                let g = model.measurements();
                let mass = mass_from_model(model, g.volume);
                let topology = compiled.topology();
                let faces = model.topology.face_count;
                let name = model.name.clone();
                (
                    name,
                    g,
                    mass,
                    faces,
                    topology,
                    deps,
                    step_text,
                    LoadedInput::Part(compiled),
                )
            }
            CompiledDocument::Assembly(assembly) => {
                if ap242 {
                    return session_error_reply(
                        "build_verify_render",
                        display_path,
                        diagnostics::diagnostic(
                            display_path,
                            "E_EXPORT",
                            "assembly export supports AP214 only",
                        ),
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
                if assembly.has_component_pmi
                    && (output_step.is_some() || output_stl.is_some() || verify_step)
                {
                    warnings.push(partup::COMPONENT_PMI_EXPORT_WARNING.to_owned());
                }
                assembly_collisions = assembly.collisions.clone();
                assembly_poses = Some(assembly.poses.clone());
                design_checks.extend(assembly.checks.iter().cloned());
                let mut asm_audit_opts = partup::AuditOptions::for_assembly();
                if let Some(w) = min_wall {
                    asm_audit_opts.min_wall_mm = w;
                }
                if let Some(f) = min_fillet {
                    asm_audit_opts.min_fillet_mm = f;
                }
                if let Some(s) = max_solids {
                    asm_audit_opts.max_solids = Some(s);
                }
                let rep = if run_audit {
                    Some(assembly.audit(&asm_audit_opts))
                } else {
                    None
                };
                let direct_wall = if rep.is_none() && check_min_wall.is_some() {
                    assembly.measure_min_wall()
                } else {
                    None
                };
                let wall_ref = rep
                    .as_ref()
                    .and_then(|r| r.min_wall.as_ref())
                    .or(direct_wall.as_ref());
                cli_audit::append_cli_checks(
                    &mut design_checks,
                    assembly.measurements.solids,
                    wall_ref,
                    check_min_wall,
                    max_solids,
                );
                audit_report = rep;
                if !render_specs.is_empty() {
                    match assembly.prepare_preview() {
                        Ok(preview) => {
                            for spec in &render_specs {
                                match render_from_preview(
                                    &preview,
                                    spec,
                                    display_path,
                                    &mut warnings,
                                    &mut images,
                                    &mut staged_outputs,
                                ) {
                                    Ok(item) => rendered_items.push(item),
                                    Err(errs) => {
                                        return session_error_reply(
                                            "build_verify_render",
                                            display_path,
                                            errs,
                                            warnings,
                                            &session_id,
                                            input_revision,
                                            request_id.as_deref(),
                                            prior_last_good_id.as_deref(),
                                        );
                                    }
                                }
                            }
                            if let Some(ref stl_path) = output_stl {
                                let stl_res = if stl_opts.mesh_tol_mm.is_none() {
                                    preview.export_stl(&assembly.name, stl_opts.ascii)
                                } else {
                                    assembly.export_stl_with(&stl_opts)
                                };
                                let stl_exp = match stl_res {
                                    Ok(s) => s,
                                    Err(e) => {
                                        return session_error_reply(
                                            "build_verify_render",
                                            display_path,
                                            diagnostics::diagnostic(display_path, "E_EXPORT", e),
                                            warnings,
                                            &session_id,
                                            input_revision,
                                            request_id.as_deref(),
                                            prior_last_good_id.as_deref(),
                                        );
                                    }
                                };
                                for w in &stl_exp.warnings {
                                    if !warnings.contains(w) {
                                        warnings.push(w.clone());
                                    }
                                }
                                if !stl_exp.watertight {
                                    warnings.push("exported STL mesh is not watertight".into());
                                }
                                let mut pending =
                                    match output::Pending::new(stl_path, display_path, force) {
                                        Ok(p) => p,
                                        Err(errs) => {
                                            return session_error_reply(
                                                "build_verify_render",
                                                display_path,
                                                errs,
                                                warnings,
                                                &session_id,
                                                input_revision,
                                                request_id.as_deref(),
                                                prior_last_good_id.as_deref(),
                                            );
                                        }
                                    };
                                if let Err(errs) = pending.stage(&stl_exp.bytes) {
                                    return session_error_reply(
                                        "build_verify_render",
                                        display_path,
                                        errs,
                                        warnings,
                                        &session_id,
                                        input_revision,
                                        request_id.as_deref(),
                                        prior_last_good_id.as_deref(),
                                    );
                                }
                                staged_outputs.push(pending);
                                stl_meta = Some(SessionStlMeta {
                                    path: stl_path.to_string_lossy().into_owned(),
                                    bytes: stl_exp.bytes.len(),
                                    triangles: stl_exp.triangles,
                                    watertight: stl_exp.watertight,
                                });
                            }
                        }
                        Err(e) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                diagnostics::diagnostic(display_path, "E_RENDER", e),
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    }
                } else if let Some(ref stl_path) = output_stl {
                    let stl_exp = match assembly.export_stl_with(&stl_opts) {
                        Ok(s) => s,
                        Err(e) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                diagnostics::diagnostic(display_path, "E_EXPORT", e),
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    for w in &stl_exp.warnings {
                        warnings.push(w.clone());
                    }
                    if !stl_exp.watertight {
                        warnings.push("exported STL mesh is not watertight".into());
                    }
                    let mut pending = match output::Pending::new(stl_path, display_path, force) {
                        Ok(p) => p,
                        Err(errs) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                errs,
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    if let Err(errs) = pending.stage(&stl_exp.bytes) {
                        return session_error_reply(
                            "build_verify_render",
                            display_path,
                            errs,
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                    staged_outputs.push(pending);
                    stl_meta = Some(SessionStlMeta {
                        path: stl_path.to_string_lossy().into_owned(),
                        bytes: stl_exp.bytes.len(),
                        triangles: stl_exp.triangles,
                        watertight: stl_exp.watertight,
                    });
                }
                let mut step_text: Option<String> = None;
                if output_step.is_some() || verify_step {
                    let mut pending_opt = if let Some(ref out_path) = output_step {
                        match output::Pending::new(out_path, display_path, force) {
                            Ok(p) => Some(p),
                            Err(errs) => {
                                return session_error_reply(
                                    "build_verify_render",
                                    display_path,
                                    errs,
                                    warnings,
                                    &session_id,
                                    input_revision,
                                    request_id.as_deref(),
                                    prior_last_good_id.as_deref(),
                                );
                            }
                        }
                    } else {
                        None
                    };
                    let data = match assembly.export_step() {
                        Ok(s) => s,
                        Err(e) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                diagnostics::diagnostic(display_path, "E_EXPORT", e),
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    if let Some(ref mut pending) = pending_opt
                        && let Err(errs) = pending.stage(data.as_bytes())
                    {
                        return session_error_reply(
                            "build_verify_render",
                            display_path,
                            errs,
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                    if verify_step {
                        let verify_path = output_step.as_deref().unwrap_or(display_path);
                        let (ok, rep, errs) = verify_exported_step(
                            verify_path,
                            assembly.verify_step_roundtrip(data.as_bytes()),
                        );
                        valid_step = Some(ok);
                        step_audit_report = rep;
                        verify_errors = errs;
                    }
                    if let Some(pending) = pending_opt {
                        staged_outputs.push(pending);
                    }
                    step_text = Some(data);
                }
                let deps = build_dependencies(
                    &assembly.parameters,
                    &assembly.frames,
                    &effective_overrides,
                    import_deps,
                );
                let g = assembly.measurements.clone();
                let asm_mass = mass_from_assembly(&assembly);
                let topology = assembly.topology();
                let faces = assembly.faces;
                let name = assembly.name.clone();
                (
                    name,
                    g,
                    asm_mass,
                    faces,
                    topology,
                    deps,
                    step_text,
                    LoadedInput::Assembly(assembly),
                )
            }
        };

        // Optional inline diff against a reference file OR an immutable revision ID.
        let mut diff_json: Option<Value> = None;
        let diff_target: Option<(PathBuf, SessionSolid)> = if let Some(ref ref_path) = diff_against
        {
            let empty_overrides = BTreeMap::new();
            match self.load_input_cached(
                Some(ref_path.as_path()),
                None,
                &empty_overrides,
                None,
                &mut warnings,
            ) {
                Ok(s) => Some((ref_path.clone(), s)),
                Err(errs) => {
                    return session_error_reply(
                        "build_verify_render",
                        display_path,
                        errs,
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            }
        } else {
            diff_target_rev.map(|rev| {
                let label = PathBuf::from(&rev.result_id);
                (label, SessionSolid::Revision(rev))
            })
        };

        if let Some((ref_label, ref_solid)) = diff_target {
            let geo_diff = match partup::diff_solids(
                self.as_solid_ref(&ref_solid),
                loaded_for_diff.as_solid_ref(),
            ) {
                Ok(d) => d,
                Err(e) => {
                    return session_error_reply(
                        "build_verify_render",
                        display_path,
                        diagnostics::diagnostic(display_path, "E_MODEL", e),
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            };
            let mut diff_render_out: Option<(PathBuf, partup::RenderOptions)> = None;
            let mut diff_inline_meta: Option<Value> = None;
            if let Some(ref spec) = diff_render_spec {
                let rendered = match partup::render_diff_report(
                    self.as_solid_ref(&ref_solid),
                    loaded_for_diff.as_solid_ref(),
                    &spec.options,
                ) {
                    Ok(r) => r,
                    Err(e) => {
                        return session_error_reply(
                            "build_verify_render",
                            display_path,
                            diagnostics::diagnostic(display_path, "E_RENDER", e),
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                };
                for w in &rendered.warnings {
                    warnings.push(w.clone());
                }
                if let Some(ref out_p) = spec.output {
                    let mut pending = match output::Pending::new(out_p, display_path, spec.force) {
                        Ok(p) => p,
                        Err(errs) => {
                            return session_error_reply(
                                "build_verify_render",
                                display_path,
                                errs,
                                warnings,
                                &session_id,
                                input_revision,
                                request_id.as_deref(),
                                prior_last_good_id.as_deref(),
                            );
                        }
                    };
                    if let Err(errs) = pending.stage(&rendered.png) {
                        return session_error_reply(
                            "build_verify_render",
                            display_path,
                            errs,
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                    staged_outputs.push(pending);
                    diff_render_out = Some((out_p.clone(), spec.options.clone()));
                }
                if spec.inline_base64 {
                    images.push(InlineImage {
                        label: format!("diff:{}", spec.options.view.as_str()),
                        png_base64: base64::engine::general_purpose::STANDARD.encode(&rendered.png),
                    });
                    diff_inline_meta = Some(json!({
                        "view": spec.options.view.as_str(),
                        "bytes": rendered.png.len(),
                        "inline_image_index": images.len() - 1,
                    }));
                }
            }
            #[cfg(feature = "survey")]
            let ranked = {
                let ref_bytes = self.step_bytes_of(&ref_solid);
                let cur_bytes = match step_bytes_for_diff {
                    Some(ref s) => Some(Ok(s.as_bytes().to_vec())),
                    None => loaded_for_diff.step_bytes(),
                };
                match (ref_bytes, cur_bytes) {
                    (Some(Ok(ra)), Some(Ok(cb))) => {
                        match partup::diff_step_bytes_ranked(&ra, &cb) {
                            Ok(r) => Some(r),
                            Err(e) => {
                                warnings.push(format!("ranked feature diff skipped: {e}"));
                                None
                            }
                        }
                    }
                    (Some(Err(e)), _) | (_, Some(Err(e))) => {
                        warnings.push(format!("ranked feature diff skipped: {e}"));
                        None
                    }
                    (None, _) | (_, None) => None,
                }
            };
            #[cfg(not(feature = "survey"))]
            let _ = step_bytes_for_diff;

            let mut dj = diff_payload_json(&DiffView {
                file_a: &ref_label,
                file_b: display_path,
                diff: &geo_diff,
                #[cfg(feature = "survey")]
                ranked: ranked.as_ref(),
                render_output: diff_render_out.as_ref().map(|(p, ro)| (p.as_path(), ro)),
                warnings: &[],
                as_json: true,
                compact,
                limit: None,
            });
            if let Some(meta) = diff_inline_meta
                && let Some(dmap) = dj.as_object_mut()
            {
                dmap.insert("render".into(), meta);
            }
            diff_json = Some(dj);
        }

        let mut all_errors =
            cli_audit::failed_check_diagnostics(display_path, Some(&source_owned), &design_checks);
        all_errors.extend(verify_errors);
        let ok = all_errors.is_empty() && valid_step.unwrap_or(true);

        // Commit staged files atomically ONLY if all checks & verification passed.
        let mut written_step: Option<String> = None;
        let mut written_stl: Option<SessionStlMeta> = None;
        if ok {
            for pending in staged_outputs {
                if let Err(errs) = pending.commit() {
                    return session_error_reply(
                        "build_verify_render",
                        display_path,
                        errs,
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            }
            if let Some(ref out_path) = output_step {
                written_step = Some(out_path.to_string_lossy().into_owned());
            }
            written_stl = stl_meta;
        } else {
            drop(staged_outputs);
            for item in &mut rendered_items {
                if let Some(m) = item.as_object_mut() {
                    m.remove("output");
                }
            }
            if let Some(ref mut dj) = diff_json
                && let Some(dmap) = dj.as_object_mut()
            {
                dmap.remove("render_output");
            }
        }

        // Compute compact summary of what changed since the previous good revision in this session.
        let delta_from_last_good = prior_good_rev.as_ref().map(|prev| {
            let dv = g.volume - prev.measurements.volume;
            let dmin = [
                g.bbox_min[0] - prev.measurements.bbox_min[0],
                g.bbox_min[1] - prev.measurements.bbox_min[1],
                g.bbox_min[2] - prev.measurements.bbox_min[2],
            ];
            let dmax = [
                g.bbox_max[0] - prev.measurements.bbox_max[0],
                g.bbox_max[1] - prev.measurements.bbox_max[1],
                g.bbox_max[2] - prev.measurements.bbox_max[2],
            ];
            let df = faces as i64 - prev.faces as i64;
            let ds = g.solids as i64 - prev.measurements.solids as i64;
            let dg = topology.genus as i64 - prev.topology.genus as i64;
            let unchanged = dv.abs() < 1e-4
                && dmin.iter().all(|v| v.abs() < 1e-4)
                && dmax.iter().all(|v| v.abs() < 1e-4)
                && df == 0
                && ds == 0
                && dg == 0;
            json!({
                "against_result_id": prev.result_id,
                "unchanged": unchanged,
                "delta_volume_mm3": dv,
                "delta_bbox_min_mm": dmin,
                "delta_bbox_max_mm": dmax,
                "delta_faces": df,
                "delta_solids": ds,
                "delta_genus": dg,
            })
        });

        // Store immutable revision on success; keep prior last_good_id untouched on failure.
        let (result_id, last_good_id) = if ok {
            self.next_rev_seq += 1;
            let rid = format!("rev-{}", self.next_rev_seq);
            let approx_bytes = source_owned
                .len()
                .saturating_add(faces.saturating_mul(2048))
                .max(8192);
            let stored_id = self.store_revision(StoredRevision {
                result_id: rid,
                session_id: session_id.clone(),
                input_revision,
                name: name.clone(),
                source: source_owned.clone(),
                anchor_path: anchor_path.clone(),
                overrides: effective_overrides,
                measurements: g.clone(),
                topology: topology.clone(),
                mass,
                faces,
                dependencies: deps.clone(),
                loaded: loaded_for_diff,
                approx_bytes,
            });
            if stored_id.is_none() {
                warnings.push(
                    "revision exceeded revision store budget and was not retained in memory".into(),
                );
            }
            let cur_good = self
                .sessions
                .get(&session_id)
                .and_then(|s| s.last_good_id.clone());
            (stored_id, cur_good)
        } else {
            (None, prior_last_good_id)
        };

        let stats = primary_stats;
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let mut map = Map::new();
        map.insert("ok".into(), json!(ok));
        map.insert("op".into(), json!("build_verify_render"));
        map.insert("session_id".into(), json!(session_id));
        if let Some(rev_num) = input_revision {
            map.insert("input_revision".into(), json!(rev_num));
        }
        if let Some(ref rid) = request_id {
            map.insert("request_id".into(), json!(rid));
        }
        if let Some(ref rid) = result_id {
            map.insert("result_id".into(), json!(rid));
        }
        map.insert("last_good_id".into(), json!(last_good_id));
        map.insert("file".into(), json!(display_path.to_string_lossy()));
        map.insert("name".into(), json!(name));
        map.insert("dimensions_mm".into(), json!(g.dimensions));
        map.insert("bbox_min_mm".into(), json!(g.bbox_min));
        map.insert("bbox_max_mm".into(), json!(g.bbox_max));
        map.insert("volume_mm3".into(), json!(g.volume));
        if !compact {
            map.insert("centroid_mm".into(), json!(g.centroid));
        }
        map.insert("solids".into(), json!(g.solids));
        map.insert("faces".into(), json!(faces));
        map.insert(
            "topology".into(),
            if compact {
                cli_audit::topology_compact_json(&topology)
            } else {
                cli_audit::topology_json(&topology)
            },
        );
        insert_mass_json(&mut map, mass);
        if let Some(out_s) = written_step {
            map.insert("output_step".into(), json!(out_s));
        }
        if let Some(sm) = written_stl {
            map.insert("stl_output".into(), json!(sm.path));
            map.insert("stl_bytes".into(), json!(sm.bytes));
            map.insert("triangles".into(), json!(sm.triangles));
            map.insert("watertight".into(), json!(sm.watertight));
        }
        if let Some(vs) = valid_step {
            map.insert("valid_step".into(), json!(vs));
        }
        if let Some(ref p) = pose {
            map.insert("pose".into(), json!(p));
        }
        if let Some(ref ps) = assembly_poses {
            map.insert("poses".into(), json!(ps));
        }
        if !assembly_collisions.is_empty() {
            map.insert(
                "collisions".into(),
                json!(
                    assembly_collisions
                        .iter()
                        .map(|c| json!({
                            "a": c.a,
                            "b": c.b,
                            "overlap_bbox_min_mm": c.overlap_bbox_min_mm,
                            "overlap_bbox_max_mm": c.overlap_bbox_max_mm,
                            "location_mm": c.location_mm,
                        }))
                        .collect::<Vec<_>>()
                ),
            );
        }
        if !design_checks.is_empty() {
            map.insert(
                "checks".into(),
                if compact {
                    json!(
                        design_checks
                            .iter()
                            .map(cli_audit::check_result_compact_json)
                            .collect::<Vec<_>>()
                    )
                } else {
                    json!(
                        design_checks
                            .iter()
                            .map(|c| cli_audit::check_result_json(c, Some(&source_owned)))
                            .collect::<Vec<_>>()
                    )
                },
            );
        }
        if let Some(ref rep) = audit_report {
            map.insert(
                "audit".into(),
                if compact {
                    cli_audit::audit_report_compact_json(rep)
                } else {
                    cli_audit::audit_report_json(rep)
                },
            );
        }
        if let Some(ref rep) = step_audit_report {
            map.insert(
                "step_audit".into(),
                if compact {
                    cli_audit::audit_report_compact_json(rep)
                } else {
                    cli_audit::audit_report_json(rep)
                },
            );
        }
        if let Some(delta) = delta_from_last_good {
            map.insert("delta_from_last_good".into(), delta);
        }
        map.insert("dependencies".into(), deps.to_json(compact));
        if !rendered_items.is_empty() {
            map.insert("renders".into(), json!(rendered_items));
        }
        if let Some(dj) = diff_json {
            map.insert("diff".into(), dj);
        }
        map.insert(
            "cache".into(),
            json!({
                "total_steps": stats.total_steps,
                "reused_steps": stats.reused_steps,
                "executed_steps": stats.executed_steps,
                "support_cache_hits": stats.support_cache_hits,
                "cache_entries": stats.cache_entries,
                "retained_bytes": stats.retained_bytes,
                "step_cache_bytes": self.step_cache_bytes,
                "revision_store_bytes": self.revision_bytes,
                "elapsed_ms": (elapsed_ms * 100.0).round() / 100.0,
            }),
        );
        map.insert(
            "warnings".into(),
            if compact {
                json!(warnings.iter().take(10).collect::<Vec<_>>())
            } else {
                json!(warnings)
            },
        );
        map.insert("errors".into(), json!(all_errors));

        SessionReply {
            payload: Value::Object(map),
            images,
        }
    }

    fn op_inspect(&mut self, params: &Value) -> SessionReply {
        let Some(obj) = params.as_object() else {
            return usage_error("inspect", "params must be a JSON object");
        };
        let session_id = match parse_opt_str(obj, "session_id") {
            Ok(Some(s)) if !s.trim().is_empty() => s.trim().to_owned(),
            Ok(Some(_)) => return usage_error("inspect", "'session_id' must be non-empty"),
            Ok(None) => DEFAULT_SESSION_ID.to_owned(),
            Err(e) => return usage_error("inspect", e),
        };
        let compact = match parse_opt_bool(obj, "compact") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return usage_error("inspect", e),
        };
        let include_source = match parse_opt_bool(obj, "include_source") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("inspect", e),
        };
        let result_id_req = match parse_opt_str(obj, "result_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("inspect", e),
        };
        let path_buf = match parse_opt_str(obj, "path") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("inspect", e),
        };
        let base_dir = match parse_opt_str(obj, "base_dir") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("inspect", e),
        };
        let inline_source = match parse_opt_str(obj, "source") {
            Ok(v) => v,
            Err(e) => return usage_error("inspect", e),
        };
        if result_id_req.is_some() && (path_buf.is_some() || inline_source.is_some()) {
            return usage_error(
                "inspect",
                "'result_id' cannot be combined with 'path' or 'source'",
            );
        }
        if result_id_req.is_none() && path_buf.is_none() && inline_source.is_none() {
            return usage_error("inspect", "expected 'path', 'source', or 'result_id'");
        }
        if base_dir.is_some()
            && (path_buf.is_some() || result_id_req.is_some() || inline_source.is_none())
        {
            return usage_error(
                "inspect",
                "'base_dir' is only valid with inline 'source' (not 'path' or 'result_id')",
            );
        }
        if let Some(ref dir) = base_dir
            && !dir.is_dir()
        {
            return usage_error(
                "inspect",
                format!(
                    "'base_dir' is not an existing directory: '{}'",
                    dir.display()
                ),
            );
        }
        let overrides = match parse_overrides(obj.get("overrides")) {
            Ok(m) => m,
            Err(e) => return usage_error("inspect", e),
        };
        let pose = match parse_opt_pose(obj) {
            Ok(p) => p,
            Err(e) => return usage_error("inspect", e),
        };
        if pose.is_some() && result_id_req.is_some() {
            return usage_error(
                "inspect",
                "'pose' cannot be used with immutable 'result_id'",
            );
        }
        if pose.is_some()
            && inline_source.is_none()
            && path_buf
                .as_deref()
                .is_some_and(|p| is_step_path(p) || is_stl_path(p))
        {
            return usage_error(
                "inspect",
                "'pose' requires an assembly (.asm) input, not a .step or .stl file",
            );
        }
        if !overrides.is_empty() && result_id_req.is_some() {
            return usage_error(
                "inspect",
                "'overrides' cannot be used with immutable 'result_id'",
            );
        }
        if !overrides.is_empty()
            && inline_source.is_none()
            && path_buf
                .as_deref()
                .is_some_and(|p| is_step_path(p) || is_stl_path(p))
        {
            return usage_error(
                "inspect",
                "'overrides' require a .part or .asm input, not a .step or .stl file",
            );
        }
        let mut inspect_opts = partup::InspectOptions {
            planes: match parse_opt_bool(obj, "planes") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            cylinders: match parse_opt_bool(obj, "cylinders") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            cones: match parse_opt_bool(obj, "cones") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            tori: match parse_opt_bool(obj, "tori") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            edges: match parse_opt_bool(obj, "edges") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            stacks: match parse_opt_bool(obj, "stacks") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            blends: match parse_opt_bool(obj, "blends") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            cavities: match parse_opt_bool(obj, "cavities") {
                Ok(v) => v.unwrap_or(false),
                Err(e) => return usage_error("inspect", e),
            },
            near: None,
            min_radius_mm: match obj.get("min_radius_mm").filter(|v| !v.is_null()) {
                Some(v) => match v.as_f64().filter(|n| n.is_finite() && *n >= 0.0) {
                    Some(n) => Some(if n == 0.0 { 0.0 } else { n }),
                    None => {
                        return usage_error(
                            "inspect",
                            "'min_radius_mm' must be a non-negative finite number",
                        );
                    }
                },
                None => None,
            },
            min_area_mm2: match obj.get("min_area_mm2").filter(|v| !v.is_null()) {
                Some(v) => match v.as_f64().filter(|n| n.is_finite() && *n >= 0.0) {
                    Some(n) => Some(if n == 0.0 { 0.0 } else { n }),
                    None => {
                        return usage_error(
                            "inspect",
                            "'min_area_mm2' must be a non-negative finite number",
                        );
                    }
                },
                None => None,
            },
            sense: match parse_opt_str(obj, "sense") {
                Ok(Some(raw)) => match partup::parse_surface_sense(raw) {
                    Ok(s) => Some(s),
                    Err(e) => return usage_error("inspect", e),
                },
                Ok(None) => None,
                Err(e) => return usage_error("inspect", e),
            },
        };
        let want_exact = match parse_opt_bool(obj, "exact") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("inspect", e),
        };
        let want_faces = match parse_opt_bool(obj, "faces") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("inspect", e),
        };
        let exact_kind_opt = match parse_opt_str(obj, "exact_kind") {
            Ok(Some(raw)) => match partup::DistanceKind::parse(raw) {
                Ok(k) => Some(k),
                Err(e) => return usage_error("inspect", e),
            },
            Ok(None) => None,
            Err(e) => return usage_error("inspect", e),
        };
        if (want_faces || exact_kind_opt.is_some()) && !want_exact {
            return usage_error("inspect", "'faces' and 'exact_kind' require 'exact': true");
        }
        if exact_kind_opt.is_some() && (inspect_opts.edges || want_faces) {
            return usage_error(
                "inspect",
                "'exact_kind' cannot be combined with 'edges' or 'faces'",
            );
        }
        if want_exact
            && (inspect_opts.planes
                || inspect_opts.cylinders
                || inspect_opts.cones
                || inspect_opts.tori
                || inspect_opts.stacks
                || inspect_opts.blends
                || inspect_opts.cavities
                || inspect_opts.min_radius_mm.is_some()
                || inspect_opts.min_area_mm2.is_some()
                || inspect_opts.sense.is_some())
        {
            return usage_error(
                "inspect",
                "'exact': true cannot be combined with summary filters ('planes', 'cylinders', 'cones', 'tori', 'stacks', 'blends', 'cavities', 'min_radius_mm', 'min_area_mm2', 'sense')",
            );
        }
        if !inspect_opts.include_all() {
            let has_radius_or_sense_section = inspect_opts.cylinders
                || inspect_opts.cones
                || inspect_opts.tori
                || inspect_opts.stacks
                || inspect_opts.blends;
            if inspect_opts.min_radius_mm.is_some() && !has_radius_or_sense_section {
                return usage_error(
                    "inspect",
                    "'min_radius_mm' requires 'cylinders', 'cones', 'tori', 'stacks', or 'blends' (or omit section flags)",
                );
            }
            if inspect_opts.sense.is_some() && !has_radius_or_sense_section {
                return usage_error(
                    "inspect",
                    "'sense' requires 'cylinders', 'cones', 'tori', 'stacks', or 'blends' (or omit section flags)",
                );
            }
            let has_area_section = inspect_opts.planes
                || inspect_opts.cylinders
                || inspect_opts.cones
                || inspect_opts.tori;
            if inspect_opts.min_area_mm2.is_some() && !has_area_section {
                return usage_error(
                    "inspect",
                    "'min_area_mm2' requires 'planes', 'cylinders', 'cones', or 'tori' (or omit section flags)",
                );
            }
        }
        let near_val = obj.get("near").filter(|v| !v.is_null());
        let radius_val = obj.get("radius").filter(|v| !v.is_null());
        match (near_val, radius_val) {
            (Some(nv), Some(rv)) => {
                let pt = match parse_vec3_json(nv) {
                    Ok(p) => p,
                    Err(e) => return usage_error("inspect", format!("invalid 'near': {e}")),
                };
                let valid_r =
                    |r: &f64| r.is_finite() && if want_exact { *r >= 0.0 } else { *r > 0.0 };
                let Some(radius) = rv.as_f64().filter(valid_r) else {
                    return usage_error(
                        "inspect",
                        if want_exact {
                            "'near' requires a non-negative finite 'radius' in mm"
                        } else {
                            "'near' requires a positive finite 'radius' in mm"
                        },
                    );
                };
                inspect_opts.near = Some((pt, radius));
            }
            (Some(_), None) => {
                return usage_error("inspect", "'near' requires a finite 'radius' in mm");
            }
            (None, Some(_)) => {
                return usage_error("inspect", "'radius' requires 'near' [x, y, z]");
            }
            (None, None) => {
                if want_exact {
                    return usage_error("inspect", "'exact': true requires 'near' and 'radius'");
                }
            }
        }
        let limit = match parse_opt_u64(obj, "limit") {
            Ok(v) => v.map(|n| n as usize),
            Err(e) => return usage_error("inspect", e),
        };
        let slices_spec = match parse_opt_str(obj, "slices") {
            Ok(Some(spec)) => match partup::parse_slice_spec(spec) {
                Ok(s) => Some(s),
                Err(e) => return usage_error("inspect", e.to_string()),
            },
            Ok(None) => None,
            Err(e) => return usage_error("inspect", e),
        };
        let want_survey = match parse_opt_bool(obj, "survey") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("inspect", e),
        };

        if want_exact && (slices_spec.is_some() || want_survey || limit.is_some()) {
            return usage_error(
                "inspect",
                "'exact': true cannot be combined with 'slices', 'survey', or 'limit'",
            );
        }

        let anchor_path: Option<PathBuf> = path_buf.clone().or(base_dir);
        let mut display_path_buf = anchor_path
            .clone()
            .filter(|p| !p.is_dir())
            .unwrap_or_else(|| PathBuf::from("<inline.part>"));

        if want_survey
            && inline_source.is_none()
            && result_id_req.is_none()
            && path_buf.as_deref().is_some_and(is_stl_path)
        {
            return error_reply(
                "inspect",
                &display_path_buf,
                diagnostics::diagnostic(
                    &display_path_buf,
                    "E_UNSUPPORTED",
                    format!(
                        "survey is not yet supported for STL mesh files ('{}'); omit 'survey' to inspect the mesh",
                        display_path_buf.display()
                    ),
                ),
                Vec::new(),
            );
        }

        #[cfg(not(feature = "survey"))]
        if want_survey {
            return error_reply(
                "inspect",
                &display_path_buf,
                diagnostics::diagnostic(
                    &display_path_buf,
                    "E_MODEL",
                    "survey requires the `survey` Cargo feature",
                ),
                Vec::new(),
            );
        }

        let mut warnings = Vec::new();
        let (solid, rev_meta) = if let Some(ref rid) = result_id_req {
            let rev = match self.get_revision(&session_id, rid) {
                Ok(r) => r,
                Err(e) => return usage_error("inspect", e),
            };
            display_path_buf = PathBuf::from(&rev.result_id);
            let meta = (
                rev.result_id.clone(),
                rev.dependencies.clone(),
                include_source.then(|| rev.source.clone()),
            );
            (SessionSolid::Revision(rev), Some(meta))
        } else {
            let s = match self.load_input_cached(
                anchor_path.as_deref(),
                inline_source,
                &overrides,
                pose.as_deref(),
                &mut warnings,
            ) {
                Ok(s) => s,
                Err(errs) => return error_reply("inspect", &display_path_buf, errs, warnings),
            };
            (s, None)
        };
        let display_path = display_path_buf.as_path();

        if want_exact {
            let (pt, radius) = inspect_opts.near.expect("validated above");
            let kind = exact_kind_opt.unwrap_or(match (inspect_opts.edges, want_faces) {
                (true, false) => partup::DistanceKind::Edge,
                (false, true) => partup::DistanceKind::Face,
                _ => partup::DistanceKind::Both,
            });
            let (name, report) = {
                let sref = self.as_solid_ref(&solid);
                match sref {
                    partup::SolidRef::Part(c) => {
                        (c.model().name.clone(), c.exact_distance(pt, radius, kind))
                    }
                    partup::SolidRef::Assembly(a) => {
                        (a.name.clone(), a.exact_distance(pt, radius, kind))
                    }
                    partup::SolidRef::Step(s) => {
                        (s.name().to_owned(), s.exact_distance(pt, radius, kind))
                    }
                    partup::SolidRef::Stl(s) => {
                        (s.name().to_owned(), s.exact_distance(pt, radius, kind))
                    }
                }
            };
            let mut payload = exact_distance_payload_json(display_path, &name, &report, &warnings);
            if let Some(map) = payload.as_object_mut() {
                map.insert("op".into(), json!("inspect"));
                if let Some(ref p) = pose {
                    map.insert("pose".into(), json!(p));
                }
                if let Some((rid, deps, maybe_src)) = rev_meta {
                    map.insert("result_id".into(), json!(rid));
                    map.insert("dependencies".into(), deps.to_json(compact));
                    if let Some(src) = maybe_src {
                        map.insert("source".into(), json!(src));
                    }
                }
            }
            return SessionReply {
                payload,
                images: Vec::new(),
            };
        }

        let (name, g, mass, topology, report, slice_json, survey_json) = {
            let sref = self.as_solid_ref(&solid);
            let (name, g, mass, topology, report) = match sref {
                partup::SolidRef::Part(c) => {
                    let m = c.model().measurements();
                    (
                        c.model().name.clone(),
                        m.clone(),
                        mass_from_model(c.model(), m.volume),
                        c.topology(),
                        c.inspect(&inspect_opts),
                    )
                }
                partup::SolidRef::Assembly(a) => (
                    a.name.clone(),
                    a.measurements.clone(),
                    mass_from_assembly(a),
                    a.topology(),
                    a.inspect(&inspect_opts),
                ),
                partup::SolidRef::Step(s) => (
                    s.name().to_owned(),
                    s.measurements().clone(),
                    MassInfo::default(),
                    s.topology(),
                    s.inspect(&inspect_opts),
                ),
                partup::SolidRef::Stl(s) => (
                    s.name().to_owned(),
                    s.measurements().clone(),
                    MassInfo::default(),
                    s.topology(),
                    s.inspect(&inspect_opts),
                ),
            };
            let slice_json = if let Some((axis, count)) = slices_spec {
                let res = match sref {
                    partup::SolidRef::Part(c) => c.slice_profile_report(axis, count),
                    partup::SolidRef::Assembly(a) => a.slice_profile_report(axis, count),
                    partup::SolidRef::Step(s) => s.slice_profile_report(axis, count),
                    partup::SolidRef::Stl(s) => s.slice_profile_report(axis, count),
                };
                match res {
                    Ok((stations, sw)) => {
                        warnings.extend(sw);
                        Some(json!({
                            "axis": axis.as_str(),
                            "stations": stations.iter().map(|s| json!({
                                "station_mm": s.station_mm,
                                "area_mm2": s.area_mm2,
                                "extents_mm": s.extents_mm,
                            })).collect::<Vec<_>>(),
                        }))
                    }
                    Err(e) => {
                        return error_reply(
                            "inspect",
                            display_path,
                            diagnostics::diagnostic(display_path, "E_MODEL", e),
                            warnings,
                        );
                    }
                }
            } else {
                None
            };
            #[cfg(feature = "survey")]
            let survey_json = if want_survey {
                match self.step_bytes_of(&solid) {
                    Some(Ok(bytes)) => match partup::survey_step_bytes(&bytes, &name) {
                        Ok(sr) => Some(cli_survey::survey_payload_json(
                            display_path,
                            &sr,
                            &[],
                            compact,
                            limit,
                        )),
                        Err(e) => {
                            warnings.push(format!("survey skipped: {e}"));
                            None
                        }
                    },
                    Some(Err(e)) => {
                        warnings.push(format!("survey skipped: {e}"));
                        None
                    }
                    None => None,
                }
            } else {
                None
            };
            #[cfg(not(feature = "survey"))]
            let survey_json: Option<Value> = {
                let _ = want_survey;
                None
            };
            (name, g, mass, topology, report, slice_json, survey_json)
        };

        let mut payload = inspect_payload_json(
            display_path,
            &name,
            &g,
            &report,
            &warnings,
            compact,
            limit,
            inspect_opts.near.map(|(pt, _)| pt),
        );
        let map = payload.as_object_mut().unwrap();
        map.insert("op".into(), json!("inspect"));
        if let Some(ref p) = pose {
            map.insert("pose".into(), json!(p));
        }
        map.insert(
            "topology".into(),
            if compact {
                cli_audit::topology_compact_json(&topology)
            } else {
                cli_audit::topology_json(&topology)
            },
        );
        insert_mass_json(map, mass);
        if let Some((rid, deps, maybe_src)) = rev_meta {
            map.insert("result_id".into(), json!(rid));
            map.insert("dependencies".into(), deps.to_json(compact));
            if let Some(src) = maybe_src {
                map.insert("source".into(), json!(src));
            }
        }
        if let Some(sl) = slice_json {
            map.insert("slices".into(), sl);
        }
        if let Some(sv) = survey_json {
            map.insert("survey".into(), sv);
        }
        SessionReply {
            payload,
            images: Vec::new(),
        }
    }

    fn op_diff(&mut self, params: &Value) -> SessionReply {
        let Some(obj) = params.as_object() else {
            return usage_error("diff", "params must be a JSON object");
        };
        let session_id = match parse_opt_str(obj, "session_id") {
            Ok(Some(s)) if !s.trim().is_empty() => s.trim().to_owned(),
            Ok(Some(_)) => return usage_error("diff", "'session_id' must be non-empty"),
            Ok(None) => DEFAULT_SESSION_ID.to_owned(),
            Err(e) => return usage_error("diff", e),
        };
        let compact = match parse_opt_bool(obj, "compact") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return usage_error("diff", e),
        };
        let limit = match parse_opt_u64(obj, "limit") {
            Ok(v) => v.map(|n| n as usize),
            Err(e) => return usage_error("diff", e),
        };
        let force = match parse_opt_bool(obj, "force") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("diff", e),
        };
        let overrides = match parse_overrides(obj.get("overrides")) {
            Ok(m) => m,
            Err(e) => return usage_error("diff", e),
        };
        let a_path_opt = match parse_opt_str(obj, "a") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("diff", e),
        };
        let b_path_opt = match parse_opt_str(obj, "b") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("diff", e),
        };
        let a_rev_opt = match parse_opt_str(obj, "a_result_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("diff", e),
        };
        let b_rev_opt = match parse_opt_str(obj, "b_result_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("diff", e),
        };
        if a_path_opt.is_some() == a_rev_opt.is_some() {
            return usage_error("diff", "specify exactly one of 'a' or 'a_result_id'");
        }
        if b_path_opt.is_some() == b_rev_opt.is_some() {
            return usage_error("diff", "specify exactly one of 'b' or 'b_result_id'");
        }
        let a_is_part_file = a_path_opt
            .as_deref()
            .is_some_and(|p| !is_step_path(p) && !is_stl_path(p));
        let b_is_part_file = b_path_opt
            .as_deref()
            .is_some_and(|p| !is_step_path(p) && !is_stl_path(p));
        if !overrides.is_empty() && !a_is_part_file && !b_is_part_file {
            return usage_error(
                "diff",
                "'overrides' require at least one .part or .asm file input",
            );
        }
        let render_spec = match obj.get("render") {
            None | Some(Value::Null) => None,
            Some(v) => {
                match parse_single_render_spec(v, force, false, &RenderDefaults::default()) {
                    Ok(s) => Some(s),
                    Err(e) => return usage_error("diff", e),
                }
            }
        };
        let mut protected_inputs: Vec<&Path> = Vec::new();
        if let Some(ref pa) = a_path_opt {
            protected_inputs.push(pa.as_path());
        }
        if let Some(ref pb) = b_path_opt {
            protected_inputs.push(pb.as_path());
        }
        if let Some(ref spec) = render_spec
            && let Some(ref out_p) = spec.output
            && let Err((code, path, msg)) =
                validate_output_paths(&[(out_p.as_path(), spec.force)], &protected_inputs)
        {
            if let Some(p) = path {
                return error_reply("diff", p, diagnostics::diagnostic(p, code, msg), Vec::new());
            }
            return usage_error("diff", msg);
        }

        let mut warnings = Vec::new();
        let (label_a, solid_a) = if let Some(ref pa) = a_path_opt {
            let s = match self.load_input_cached(
                Some(pa.as_path()),
                None,
                &overrides,
                None,
                &mut warnings,
            ) {
                Ok(s) => s,
                Err(errs) => return error_reply("diff", pa, errs, warnings),
            };
            (pa.clone(), s)
        } else {
            let rid = a_rev_opt.as_deref().unwrap();
            let rev = match self.get_revision(&session_id, rid) {
                Ok(r) => r,
                Err(e) => return usage_error("diff", e),
            };
            (PathBuf::from(&rev.result_id), SessionSolid::Revision(rev))
        };
        let (label_b, solid_b) = if let Some(ref pb) = b_path_opt {
            let s = match self.load_input_cached(
                Some(pb.as_path()),
                None,
                &overrides,
                None,
                &mut warnings,
            ) {
                Ok(s) => s,
                Err(errs) => return error_reply("diff", pb, errs, warnings),
            };
            (pb.clone(), s)
        } else {
            let rid = b_rev_opt.as_deref().unwrap();
            let rev = match self.get_revision(&session_id, rid) {
                Ok(r) => r,
                Err(e) => return usage_error("diff", e),
            };
            (PathBuf::from(&rev.result_id), SessionSolid::Revision(rev))
        };

        let geo_diff =
            match partup::diff_solids(self.as_solid_ref(&solid_a), self.as_solid_ref(&solid_b)) {
                Ok(d) => d,
                Err(e) => {
                    return error_reply(
                        "diff",
                        &label_a,
                        diagnostics::diagnostic(&label_a, "E_MODEL", e),
                        warnings,
                    );
                }
            };

        let mut images = Vec::new();
        let mut render_out: Option<(PathBuf, partup::RenderOptions)> = None;
        let mut inline_render_meta: Option<Value> = None;
        if let Some(ref spec) = render_spec {
            let rendered = match partup::render_diff_report(
                self.as_solid_ref(&solid_a),
                self.as_solid_ref(&solid_b),
                &spec.options,
            ) {
                Ok(r) => r,
                Err(e) => {
                    return error_reply(
                        "diff",
                        &label_a,
                        diagnostics::diagnostic(&label_a, "E_RENDER", e),
                        warnings,
                    );
                }
            };
            for w in &rendered.warnings {
                warnings.push(w.clone());
            }
            if let Some(ref out_p) = spec.output {
                let pending = match output::Pending::new(out_p, &label_a, spec.force) {
                    Ok(p) => p,
                    Err(errs) => return error_reply("diff", &label_a, errs, warnings),
                };
                if let Err(errs) = pending.publish(&rendered.png) {
                    return error_reply("diff", &label_a, errs, warnings);
                }
                render_out = Some((out_p.clone(), spec.options.clone()));
            }
            if spec.inline_base64 {
                images.push(InlineImage {
                    label: format!("diff:{}", spec.options.view.as_str()),
                    png_base64: base64::engine::general_purpose::STANDARD.encode(&rendered.png),
                });
                inline_render_meta = Some(json!({
                    "view": spec.options.view.as_str(),
                    "bytes": rendered.png.len(),
                    "inline_image_index": images.len() - 1,
                }));
            }
        }

        #[cfg(feature = "survey")]
        let ranked = match (self.step_bytes_of(&solid_a), self.step_bytes_of(&solid_b)) {
            (Some(Ok(sa)), Some(Ok(sb))) => match partup::diff_step_bytes_ranked(&sa, &sb) {
                Ok(r) => Some(r),
                Err(e) => {
                    warnings.push(format!("ranked feature diff skipped: {e}"));
                    None
                }
            },
            (Some(Err(e)), _) | (_, Some(Err(e))) => {
                warnings.push(format!("ranked feature diff skipped: {e}"));
                None
            }
            (None, _) | (_, None) => None,
        };

        let mut payload = diff_payload_json(&DiffView {
            file_a: &label_a,
            file_b: &label_b,
            diff: &geo_diff,
            #[cfg(feature = "survey")]
            ranked: ranked.as_ref(),
            render_output: render_out.as_ref().map(|(p, ro)| (p.as_path(), ro)),
            warnings: &warnings,
            as_json: true,
            compact,
            limit,
        });
        let map = payload.as_object_mut().unwrap();
        map.insert("op".into(), json!("diff"));
        if let Some(meta) = inline_render_meta {
            map.insert("render".into(), meta);
        }
        SessionReply { payload, images }
    }

    fn op_revisions(&self, params: &Value) -> SessionReply {
        let session_filter = match params.as_object() {
            Some(obj) => match parse_opt_str(obj, "session_id") {
                Ok(v) => v.map(str::to_owned),
                Err(e) => return usage_error("revisions", e),
            },
            None if params.is_null() => None,
            None => return usage_error("revisions", "params must be a JSON object"),
        };
        let items: Vec<Value> = self
            .revisions
            .iter()
            .filter(|r| {
                session_filter
                    .as_deref()
                    .is_none_or(|sid| r.session_id == sid)
            })
            .map(|r| {
                let is_last_good = self
                    .sessions
                    .get(&r.session_id)
                    .and_then(|s| s.last_good_id.as_deref())
                    == Some(r.result_id.as_str());
                json!({
                    "result_id": r.result_id,
                    "session_id": r.session_id,
                    "input_revision": r.input_revision,
                    "name": r.name,
                    "volume_mm3": r.measurements.volume,
                    "mass_g": r.mass.mass_g,
                    "faces": r.faces,
                    "solids": r.measurements.solids,
                    "genus": r.topology.genus,
                    "is_last_good": is_last_good,
                    "frames": r.dependencies.frames.iter().map(|f| &f.name).collect::<Vec<_>>(),
                })
            })
            .collect();
        SessionReply {
            payload: json!({
                "ok": true,
                "op": "revisions",
                "revisions": items,
                "revision_store_bytes": self.revision_bytes,
            }),
            images: Vec::new(),
        }
    }

    fn op_docs(&self, params: &Value) -> SessionReply {
        let (topic, topics) = match params.as_object() {
            Some(obj) => {
                let topic = match parse_opt_str(obj, "topic") {
                    Ok(t) => t,
                    Err(e) => return usage_error("docs", e),
                };
                let topics = match obj.get("topics") {
                    None | Some(Value::Null) => None,
                    Some(Value::Array(arr)) => {
                        if arr.is_empty() {
                            return usage_error("docs", "'topics' array must not be empty");
                        }
                        if arr.len() > cli_docs::MAX_DOCS_BATCH_TOPICS {
                            return usage_error(
                                "docs",
                                format!(
                                    "'topics' array exceeds maximum of {} items",
                                    cli_docs::MAX_DOCS_BATCH_TOPICS
                                ),
                            );
                        }
                        let mut out = Vec::with_capacity(arr.len());
                        for item in arr {
                            let Some(s) = item.as_str() else {
                                return usage_error("docs", "'topics' elements must be strings");
                            };
                            out.push(s);
                        }
                        Some(out)
                    }
                    Some(_) => {
                        return usage_error("docs", "'topics' must be an array of topic strings");
                    }
                };
                if topic.is_some() && topics.is_some() {
                    return usage_error("docs", "specify either 'topic' or 'topics', not both");
                }
                (topic, topics)
            }
            None if params.is_null() => (None, None),
            None => return usage_error("docs", "params must be a JSON object"),
        };
        let payload_res = if let Some(list) = topics {
            cli_docs::docs_batch_payload_json(&list)
        } else {
            cli_docs::docs_payload_json(topic)
        };
        match payload_res {
            Ok(mut payload) => {
                payload
                    .as_object_mut()
                    .unwrap()
                    .insert("op".into(), json!("docs"));
                SessionReply {
                    payload,
                    images: Vec::new(),
                }
            }
            Err(e) => usage_error("docs", e),
        }
    }

    fn parse_component_overrides(
        &mut self,
        obj: &Map<String, Value>,
        session_id: &str,
    ) -> Result<BTreeMap<String, partup::ComponentOverride>, String> {
        let mut out: BTreeMap<String, partup::ComponentOverride> = BTreeMap::new();
        if let Some(val) = obj.get("component_results").filter(|v| !v.is_null()) {
            let Some(map) = val.as_object() else {
                return Err(
                    "'component_results' must be an object mapping component id/file to result_id"
                        .into(),
                );
            };
            for (key, v) in map {
                partup::validate_override_key(key).map_err(|e| e.to_string())?;
                let Some(rid_raw) = v.as_str() else {
                    return Err(format!(
                        "component_results['{key}'] must be a string result_id"
                    ));
                };
                let rev = self.get_revision(session_id, rid_raw)?;
                let (compiled, is_assembly) = match &rev.loaded {
                    LoadedInput::Part(arc) => {
                        // Only reuse a pre-compiled Arc<Compiled> directly when the revision had no
                        // external sibling file dependencies (which could have changed on disk).
                        let reusable = rev.dependencies.imports.is_empty().then(|| Arc::clone(arc));
                        (reusable, false)
                    }
                    LoadedInput::Assembly(_) => (None, true),
                    LoadedInput::Step(_) | LoadedInput::Stl(_) => {
                        return Err(format!(
                            "component_results['{key}'] refers to a STEP/STL revision, not a Partdown component"
                        ));
                    }
                };
                out.insert(
                    key.clone(),
                    partup::ComponentOverride {
                        source: rev.source.clone(),
                        compiled,
                        compiled_overrides: rev.overrides.clone(),
                        is_assembly,
                        result_id: Some(rev.result_id.clone()),
                    },
                );
            }
        }
        if let Some(val) = obj.get("component_sources").filter(|v| !v.is_null()) {
            let Some(map) = val.as_object() else {
                return Err("'component_sources' must be an object mapping component id/file to Partdown source".into());
            };
            for (key, v) in map {
                partup::validate_override_key(key).map_err(|e| e.to_string())?;
                if out.contains_key(key) {
                    return Err(format!(
                        "component '{key}' cannot appear in both 'component_results' and 'component_sources'"
                    ));
                }
                let Some(src) = v.as_str() else {
                    return Err(format!("component_sources['{key}'] must be a string"));
                };
                let is_assembly = partup::is_assembly(src);
                out.insert(
                    key.clone(),
                    partup::ComponentOverride {
                        source: src.to_owned(),
                        compiled: None,
                        compiled_overrides: BTreeMap::new(),
                        is_assembly,
                        result_id: None,
                    },
                );
            }
        }
        Ok(out)
    }

    fn op_assembly_contract(&mut self, params: &Value) -> SessionReply {
        let Some(obj) = params.as_object() else {
            return usage_error("assembly_contract", "params must be a JSON object");
        };
        let session_id = match parse_opt_str(obj, "session_id") {
            Ok(Some(s)) if !s.trim().is_empty() => s.trim().to_owned(),
            Ok(Some(_)) => {
                return usage_error("assembly_contract", "'session_id' must be non-empty");
            }
            Ok(None) => DEFAULT_SESSION_ID.to_owned(),
            Err(e) => return usage_error("assembly_contract", e),
        };
        let request_id = match parse_opt_str(obj, "request_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("assembly_contract", e),
        };
        let compact = match parse_opt_bool(obj, "compact") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return usage_error("assembly_contract", e),
        };
        let path_buf = match parse_opt_str(obj, "path") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("assembly_contract", e),
        };
        let base_dir = match parse_opt_str(obj, "base_dir") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("assembly_contract", e),
        };
        let source_inline = match parse_opt_str(obj, "source") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("assembly_contract", e),
        };
        let overrides = match parse_overrides(obj.get("overrides")) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_contract", e),
        };
        let component_overrides = match self.parse_component_overrides(obj, &session_id) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_contract", e),
        };
        let (anchor, src) = match (path_buf.as_deref(), source_inline) {
            (Some(p), Some(src)) => (p.to_path_buf(), src),
            (None, Some(src)) => {
                let Some(dir) = base_dir else {
                    return usage_error(
                        "assembly_contract",
                        "inline assembly 'source' requires 'path' or 'base_dir' to resolve components",
                    );
                };
                if !dir.is_dir() {
                    return usage_error(
                        "assembly_contract",
                        format!("'base_dir' is not an existing directory: {}", dir.display()),
                    );
                }
                (dir, src)
            }
            (Some(p), None) => match fs::read_to_string(p) {
                Ok(src) => (p.to_path_buf(), src),
                Err(e) => {
                    return session_error_reply(
                        "assembly_contract",
                        p,
                        diagnostics::diagnostic(p, "E_INPUT", e),
                        Vec::new(),
                        &session_id,
                        None,
                        request_id.as_deref(),
                        None,
                    );
                }
            },
            (None, None) => {
                return usage_error("assembly_contract", "expected 'path' or 'source'");
            }
        };
        let display_path = if anchor.is_dir() {
            Path::new("<inline.asm>")
        } else {
            anchor.as_path()
        };
        match partup::inspect_assembly_contract(
            &src,
            &anchor,
            &overrides,
            &component_overrides,
            self.compile_opts(),
        ) {
            Ok(contract) => {
                let mut payload = contract_to_json(&contract, compact);
                if let Some(map) = payload.as_object_mut() {
                    map.insert("ok".into(), json!(true));
                    map.insert("op".into(), json!("assembly_contract"));
                    map.insert("session_id".into(), json!(session_id));
                    if let Some(ref req) = request_id {
                        map.insert("request_id".into(), json!(req));
                    }
                }
                SessionReply {
                    payload,
                    images: Vec::new(),
                }
            }
            Err(e) => session_error_reply(
                "assembly_contract",
                display_path,
                diagnostics::model(display_path, &src, &e),
                Vec::new(),
                &session_id,
                None,
                request_id.as_deref(),
                None,
            ),
        }
    }

    fn op_assembly_integrate(&mut self, params: &Value) -> SessionReply {
        let t0 = Instant::now();
        let Some(obj) = params.as_object() else {
            return usage_error("assembly_integrate", "params must be a JSON object");
        };
        let session_id = match parse_opt_str(obj, "session_id") {
            Ok(Some(s)) if !s.trim().is_empty() => s.trim().to_owned(),
            Ok(Some(_)) => {
                return usage_error("assembly_integrate", "'session_id' must be non-empty");
            }
            Ok(None) => DEFAULT_SESSION_ID.to_owned(),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let input_revision = match parse_opt_u64(obj, "input_revision") {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let request_id = match parse_opt_str(obj, "request_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let compact = match parse_opt_bool(obj, "compact") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let force = match parse_opt_bool(obj, "force") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let clear_cache = match parse_opt_bool(obj, "clear_cache") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let path_buf = match parse_opt_str(obj, "path") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let base_dir = match parse_opt_str(obj, "base_dir") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let source_inline = match parse_opt_str(obj, "source") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let output_step = match parse_opt_str(obj, "output_step") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let baseline_req = match parse_opt_str(obj, "baseline_result_id") {
            Ok(v) => v.map(str::to_owned),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let overrides = match parse_overrides(obj.get("overrides")) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let pose = match parse_opt_pose(obj) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let check_poses = match parse_opt_bool(obj, "check_poses") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let sweep_steps = match parse_opt_sweep_steps(obj) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let top_explode = match parse_opt_explode(obj, "explode") {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let top_cutouts = match parse_opt_cutouts(obj, "cutouts") {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let top_color_by_solid = match parse_opt_bool(obj, "color_by_solid") {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let defaults = RenderDefaults {
            explode: top_explode.unwrap_or(0.0),
            cutouts: top_cutouts.clone().unwrap_or_default(),
            color_by_solid: top_color_by_solid.unwrap_or(false),
        };
        let render_specs = match parse_render_specs(obj.get("renders"), force, &defaults) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        if top_explode.is_some_and(|e| e > 0.0) && render_specs.is_empty() {
            return usage_error("assembly_integrate", "'explode' requires 'renders'");
        }
        if top_cutouts.as_ref().is_some_and(|c| !c.is_empty()) && render_specs.is_empty() {
            return usage_error("assembly_integrate", "'cutouts' requires 'renders'");
        }
        if top_color_by_solid == Some(true) && render_specs.is_empty() {
            return usage_error("assembly_integrate", "'color_by_solid' requires 'renders'");
        }

        let mut prior_last_good_id = self
            .sessions
            .get(&session_id)
            .and_then(|s| s.last_good_id.clone());

        if let Some(rev_num) = input_revision
            && let Some(latest) = self
                .sessions
                .get(&session_id)
                .and_then(|s| s.latest_input_revision)
            && rev_num < latest
        {
            let mut payload = json!({
                "ok": false,
                "op": "assembly_integrate",
                "session_id": session_id,
                "input_revision": rev_num,
                "superseded_by_revision": latest,
                "stale": true,
                "warnings": [],
                "errors": [{
                    "code": "E_STALE",
                    "message": format!(
                        "input_revision {rev_num} is older than session '{session_id}' latest revision {latest}"
                    ),
                }],
            });
            if let Some(ref req) = request_id {
                payload
                    .as_object_mut()
                    .unwrap()
                    .insert("request_id".into(), json!(req));
            }
            if let Some(ref lg) = prior_last_good_id {
                payload
                    .as_object_mut()
                    .unwrap()
                    .insert("last_good_id".into(), json!(lg));
            }
            return SessionReply {
                payload,
                images: Vec::new(),
            };
        }

        // Resolve component overrides and baseline before any clear_cache wipes stored revisions.
        let component_overrides = match self.parse_component_overrides(obj, &session_id) {
            Ok(v) => v,
            Err(e) => return usage_error("assembly_integrate", e),
        };
        let mut baseline: Option<Arc<partup::AssemblyBaseline>> = if let Some(ref bid) =
            baseline_req
        {
            let resolved = match self.resolve_revision_id(&session_id, bid) {
                Ok(r) => r,
                Err(e) => return usage_error("assembly_integrate", e),
            };
            match self.assembly_baselines.get(&resolved) {
                Some(b) => Some(Arc::clone(b)),
                None => {
                    return usage_error(
                        "assembly_integrate",
                        format!(
                            "baseline_result_id '{resolved}' is not a stored assembly integration"
                        ),
                    );
                }
            }
        } else {
            prior_last_good_id
                .as_deref()
                .and_then(|id| self.assembly_baselines.get(id).cloned())
        };

        let (anchor, src) = match (path_buf.as_deref(), source_inline) {
            (Some(p), Some(src)) => (p.to_path_buf(), src),
            (None, Some(src)) => {
                let Some(dir) = base_dir else {
                    return usage_error(
                        "assembly_integrate",
                        "inline assembly 'source' requires 'path' or 'base_dir' to resolve components",
                    );
                };
                if !dir.is_dir() {
                    return usage_error(
                        "assembly_integrate",
                        format!("'base_dir' is not an existing directory: {}", dir.display()),
                    );
                }
                (dir, src)
            }
            (Some(p), None) => match fs::read_to_string(p) {
                Ok(src) => (p.to_path_buf(), src),
                Err(e) => {
                    return session_error_reply(
                        "assembly_integrate",
                        p,
                        diagnostics::diagnostic(p, "E_INPUT", e),
                        Vec::new(),
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            },
            (None, None) => {
                return usage_error("assembly_integrate", "expected 'path' or 'source'");
            }
        };
        let display_path = if anchor.is_dir() {
            Path::new("<inline.asm>")
        } else {
            anchor.as_path()
        };

        // Protect the assembly file AND every referenced sibling component file against
        // accidental overwrite by output_step or disk render paths.
        let mut protected_owned: Vec<PathBuf> = Vec::new();
        if let Some(ref p) = path_buf {
            protected_owned.push(p.clone());
        }
        if let Some(root) = resolve_anchor_root(Some(&anchor)) {
            for (name, _) in scan_assembly_import_names(&src) {
                let candidate = root.join(&name);
                if candidate.symlink_metadata().is_ok() {
                    protected_owned.push(candidate);
                }
            }
        }
        let protected_inputs: Vec<&Path> = protected_owned.iter().map(PathBuf::as_path).collect();
        let mut requested_outputs: Vec<(&Path, bool)> = Vec::new();
        if let Some(ref out_p) = output_step {
            requested_outputs.push((out_p.as_path(), force));
        }
        for spec in &render_specs {
            if let Some(ref out_p) = spec.output {
                requested_outputs.push((out_p.as_path(), spec.force));
            }
        }
        if let Err((code, path, msg)) = validate_output_paths(&requested_outputs, &protected_inputs)
        {
            if let Some(p) = path {
                return session_error_reply(
                    "assembly_integrate",
                    display_path,
                    diagnostics::diagnostic(p, code, msg),
                    Vec::new(),
                    &session_id,
                    input_revision,
                    request_id.as_deref(),
                    prior_last_good_id.as_deref(),
                );
            }
            return usage_error("assembly_integrate", msg);
        }

        // Advance latest_input_revision only after all request arguments and paths validate cleanly.
        if let Some(rev_num) = input_revision {
            self.sessions
                .entry(session_id.clone())
                .or_default()
                .latest_input_revision = Some(rev_num);
        }

        if clear_cache {
            self.clear_all_caches();
            prior_last_good_id = None;
            if baseline_req.is_none() {
                baseline = None;
            }
        }

        let asm_options = partup::AssemblyOptions {
            pose: pose.clone(),
            check_all_poses: check_poses,
            sweep_steps,
            max_import_bytes: self.max_import_bytes,
            max_stl_triangles: self.max_stl_triangles,
        };
        let report = match partup::integrate_assembly_with_options(
            &src,
            &anchor,
            &overrides,
            &component_overrides,
            baseline.as_deref(),
            &mut self.component_cache,
            &asm_options,
        ) {
            Ok(r) => r,
            Err(e) => {
                return session_error_reply(
                    "assembly_integrate",
                    display_path,
                    diagnostics::model(display_path, &src, &e),
                    Vec::new(),
                    &session_id,
                    input_revision,
                    request_id.as_deref(),
                    prior_last_good_id.as_deref(),
                );
            }
        };

        let mut warnings = Vec::new();
        warnings.extend(report.assembly.warnings().iter().cloned());
        let mut images = Vec::new();
        let mut staged: Vec<output::Pending<'_>> = Vec::new();

        if let Some(ref out_path) = output_step {
            if report.assembly.has_component_pmi {
                warnings.push(partup::COMPONENT_PMI_EXPORT_WARNING.to_owned());
            }
            let mut pending = match output::Pending::new(out_path, display_path, force) {
                Ok(p) => p,
                Err(errs) => {
                    return session_error_reply(
                        "assembly_integrate",
                        display_path,
                        errs,
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            };
            let data = match report.assembly.export_step() {
                Ok(s) => s,
                Err(e) => {
                    return session_error_reply(
                        "assembly_integrate",
                        display_path,
                        diagnostics::diagnostic(display_path, "E_EXPORT", e),
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            };
            if let Err(errs) = pending.stage(data.as_bytes()) {
                return session_error_reply(
                    "assembly_integrate",
                    display_path,
                    errs,
                    warnings,
                    &session_id,
                    input_revision,
                    request_id.as_deref(),
                    prior_last_good_id.as_deref(),
                );
            }
            staged.push(pending);
        }

        let mut render_results = Vec::new();
        if !render_specs.is_empty() {
            let preview = match report.assembly.prepare_preview() {
                Ok(p) => p,
                Err(e) => {
                    return session_error_reply(
                        "assembly_integrate",
                        display_path,
                        diagnostics::diagnostic(display_path, "E_RENDER", e),
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            };
            for spec in &render_specs {
                match render_from_preview(
                    &preview,
                    spec,
                    display_path,
                    &mut warnings,
                    &mut images,
                    &mut staged,
                ) {
                    Ok(meta) => render_results.push(meta),
                    Err(errs) => {
                        return session_error_reply(
                            "assembly_integrate",
                            display_path,
                            errs,
                            warnings,
                            &session_id,
                            input_revision,
                            request_id.as_deref(),
                            prior_last_good_id.as_deref(),
                        );
                    }
                }
            }
        }

        // Commit disk outputs atomically only when all declared assembly checks pass;
        // when checks fail, drop staged disk files (leaving inline PNG renders intact).
        let committed_disk_outputs = report.passed;
        if committed_disk_outputs {
            for pending in staged {
                if let Err(errs) = pending.commit() {
                    return session_error_reply(
                        "assembly_integrate",
                        display_path,
                        errs,
                        warnings,
                        &session_id,
                        input_revision,
                        request_id.as_deref(),
                        prior_last_good_id.as_deref(),
                    );
                }
            }
        } else {
            drop(staged);
            for item in &mut render_results {
                if let Some(m) = item.as_object_mut() {
                    m.remove("output");
                }
            }
        }

        let poses_json = json!(report.assembly.poses);
        let g = report.assembly.measurements.clone();
        let topology = report.assembly.topology();
        let faces = report.assembly.faces;
        let name = report.assembly.name.clone();
        let checks_json: Vec<Value> = report
            .assembly
            .checks
            .iter()
            .map(|c| {
                let mut m = Map::new();
                m.insert("name".into(), json!(c.name));
                m.insert("kind".into(), json!(c.kind));
                m.insert("passed".into(), json!(c.passed));
                if let Some(v) = c.measured {
                    m.insert("measured".into(), json!(v));
                }
                if let Some(v) = c.limit {
                    m.insert("limit".into(), json!(v));
                }
                if let Some(ref u) = c.unit {
                    m.insert("unit".into(), json!(u));
                }
                m.insert("detail".into(), json!(c.detail));
                if let Some(loc) = c.location_mm {
                    m.insert("location_mm".into(), json!(loc));
                }
                Value::Object(m)
            })
            .collect();

        let overridden_files: BTreeSet<&str> = report
            .components
            .iter()
            .filter(|c| c.overridden)
            .map(|c| c.file.as_str())
            .collect();
        let mut imports: Vec<RevisionImportDep> =
            collect_assembly_imports(&src, Some(&anchor), self.max_import_bytes)
                .into_iter()
                .filter(|d| !overridden_files.contains(d.file.as_str()))
                .collect();
        for c in &report.components {
            if c.overridden && !imports.iter().any(|d| d.file == c.file) {
                imports.push(RevisionImportDep {
                    file: c.file.clone(),
                    bytes: 0,
                    content_hash: c.source_hash.clone(),
                });
            }
        }
        let deps = RevisionDependencies {
            parameters: report
                .assembly
                .parameters
                .iter()
                .map(|p| {
                    let overridden = overrides.contains_key(&p.name);
                    RevisionParamDep {
                        name: p.name.clone(),
                        value: overrides.get(&p.name).copied().unwrap_or(p.default),
                        default: p.default,
                        overridden,
                    }
                })
                .collect(),
            frames: report
                .assembly
                .frames
                .iter()
                .map(|(fnm, fr)| RevisionFrameDep {
                    name: fnm.clone(),
                    origin_mm: fr.origin,
                    x: fr.x,
                    z: fr.z,
                })
                .collect(),
            imports,
        };

        let passed = report.passed;
        let snapshot_fingerprint = report.snapshot_fingerprint;
        let baseline_arc = Arc::new(report.baseline);
        let components_json: Vec<Value> = report
            .components
            .iter()
            .map(|c| {
                if compact {
                    json!({
                        "id": c.id,
                        "file": c.file,
                        "bbox_min_mm": c.bbox_min_mm,
                        "bbox_max_mm": c.bbox_max_mm,
                        "source_hash": c.source_hash,
                        "result_id": c.result_id,
                        "reused_from_cache": c.reused_from_cache,
                        "overridden": c.overridden,
                    })
                } else {
                    json!({
                        "id": c.id,
                        "file": c.file,
                        "bbox_min_mm": c.bbox_min_mm,
                        "bbox_max_mm": c.bbox_max_mm,
                        "source_hash": c.source_hash,
                        "result_id": c.result_id,
                        "reused_from_cache": c.reused_from_cache,
                        "overridden": c.overridden,
                        "frames": c.world_frames.keys().collect::<Vec<_>>(),
                    })
                }
            })
            .collect();

        let interface_changes_json: Vec<Value> = report
            .interface_changes
            .iter()
            .map(|ic| {
                let moved: Vec<Value> = ic
                    .moved_frames
                    .iter()
                    .map(|d| {
                        json!({
                            "name": d.name,
                            "origin_delta_mm": d.origin_delta_mm,
                            "axis_angle_deg": d.axis_angle_deg,
                            "required": d.required,
                        })
                    })
                    .collect();
                json!({
                    "component": ic.component,
                    "added_frames": ic.added_frames,
                    "removed_frames": ic.removed_frames,
                    "moved_frames": moved,
                    "required_frames_unchanged": ic.required_frames_unchanged,
                })
            })
            .collect();

        let collisions_json: Vec<Value> = report
            .collisions
            .iter()
            .map(|c| {
                json!({
                    "a": c.a,
                    "b": c.b,
                    "overlap_bbox_min_mm": c.overlap_bbox_min_mm,
                    "overlap_bbox_max_mm": c.overlap_bbox_max_mm,
                    "location_mm": c.location_mm,
                })
            })
            .collect();

        // Store the integrated assembly revision so agents can inspect/render/diff it;
        // only advance `last_good_id` when all declared assembly checks passed.
        self.next_rev_seq += 1;
        let rid = format!("rev-{}", self.next_rev_seq);
        let approx_bytes = src
            .len()
            .saturating_add(faces.saturating_mul(2048))
            .max(8192);
        let asm_mass = mass_from_assembly(&report.assembly);
        let stored_id = self.store_revision_with_flag(
            StoredRevision {
                result_id: rid,
                session_id: session_id.clone(),
                input_revision,
                name: name.clone(),
                source: src,
                anchor_path: Some(anchor),
                overrides,
                measurements: g.clone(),
                topology: topology.clone(),
                mass: asm_mass,
                faces,
                dependencies: deps,
                loaded: LoadedInput::Assembly(Box::new(report.assembly)),
                approx_bytes,
            },
            passed,
        );
        if let Some(ref sid) = stored_id {
            self.assembly_baselines
                .insert(sid.clone(), Arc::clone(&baseline_arc));
        } else {
            warnings.push(format!(
                "integrated assembly revision exceeded revision store budget ({} bytes); result_id omitted",
                self.max_revision_bytes
            ));
        }
        let last_good_id = self
            .sessions
            .get(&session_id)
            .and_then(|s| s.last_good_id.clone());

        let mut payload = json!({
            "ok": true,
            "op": "assembly_integrate",
            "passed": passed,
            "session_id": session_id,
            "result_id": stored_id,
            "last_good_id": last_good_id,
            "snapshot_fingerprint": snapshot_fingerprint,
            "name": name,
            "elapsed_ms": t0.elapsed().as_secs_f64() * 1000.0,
            "components": components_json,
            "changed_components": report.changed_components,
            "moved_components": report.moved_components,
            "reused_components": report.reused_components,
            "interface_changes": interface_changes_json,
            "spatially_affected_pairs": report.spatially_affected_pairs,
            "collisions": collisions_json,
            "checks": checks_json,
            "rechecked_pairs": report.rechecked_pairs,
            "reused_clean_pairs": report.reused_clean_pairs,
            "affected_components": report.affected_components,
            "measurements": {
                "dimensions_mm": g.dimensions,
                "bbox_min_mm": g.bbox_min,
                "bbox_max_mm": g.bbox_max,
                "volume_mm3": g.volume,
                "centroid_mm": g.centroid,
                "solids": g.solids,
                "faces": faces,
            },
            "topology": {
                "solids": topology.solids,
                "genus": topology.genus,
                "voids": topology.voids,
            },
            "warnings": warnings,
        });
        let map = payload.as_object_mut().unwrap();
        insert_mass_json(map, asm_mass);
        map.insert("poses".into(), poses_json);
        if let Some(ref p) = pose {
            map.insert("pose".into(), json!(p));
        }
        if let Some(rev_num) = input_revision {
            map.insert("input_revision".into(), json!(rev_num));
        }
        if let Some(ref req) = request_id {
            map.insert("request_id".into(), json!(req));
        }
        if committed_disk_outputs && let Some(ref out_p) = output_step {
            map.insert("output_step".into(), json!(out_p.display().to_string()));
        }
        if !render_results.is_empty() {
            map.insert("renders".into(), Value::Array(render_results));
        }
        SessionReply { payload, images }
    }

    fn as_solid_ref<'a>(&self, solid: &'a SessionSolid) -> partup::SolidRef<'a> {
        match solid {
            SessionSolid::Owned(l) => l.as_solid_ref(),
            SessionSolid::Step(s) => partup::SolidRef::Step(s),
            SessionSolid::Stl(s) => partup::SolidRef::Stl(s),
            SessionSolid::Revision(r) => r.loaded.as_solid_ref(),
        }
    }

    #[cfg(feature = "survey")]
    fn step_bytes_of(&self, solid: &SessionSolid) -> Option<partup::Result<Vec<u8>>> {
        match solid {
            SessionSolid::Owned(l) => l.step_bytes(),
            SessionSolid::Step(s) => Some(Ok(s.raw_step().to_vec())),
            SessionSolid::Stl(_) => None,
            SessionSolid::Revision(r) => r.loaded.step_bytes(),
        }
    }
}

enum CompiledDocument {
    Part(Arc<partup::Compiled>),
    Assembly(Box<partup::Assembly>),
}

pub(crate) fn exact_distance_payload_json(
    file: &Path,
    name: &str,
    report: &partup::DistanceQueryReport,
    warnings: &[String],
) -> Value {
    let edges: Vec<Value> = report
        .edges
        .iter()
        .map(|e| {
            json!({
                "edge_id": e.edge_id,
                "distance_mm": e.distance_mm,
                "closest_point_mm": e.closest_point_mm,
                "parameter": e.parameter,
                "midpoint_mm": e.midpoint_mm,
                "start_mm": e.start_mm,
                "end_mm": e.end_mm,
                "curve_kind": e.curve_kind,
                "sharp": e.sharp,
                "selectable": e.selectable,
                "adjacent_face_ids": e.adjacent_face_ids,
            })
        })
        .collect();
    let faces: Vec<Value> = report
        .faces
        .iter()
        .map(|f| {
            json!({
                "face_id": f.face_id,
                "distance_mm": f.distance_mm,
                "closest_point_mm": f.closest_point_mm,
                "uv": f.uv,
                "interior_point_mm": f.interior_point_mm,
                "on_boundary": f.on_boundary,
                "surface_kind": f.surface_kind,
                "feature_names": f.feature_names,
                "face_tags": f.face_tags,
            })
        })
        .collect();
    json!({
        "ok": true,
        "mode": "exact",
        "file": file.display().to_string(),
        "name": name,
        "status": report.status.as_str(),
        "reasons": report.reasons,
        "kind": report.kind.as_str(),
        "point_mm": report.point_mm,
        "radius_mm": report.radius_mm,
        "tie_tolerance_mm": report.tie_tolerance_mm,
        "edge_count": edges.len(),
        "face_count": faces.len(),
        "nearest_edge_distance_mm": report.nearest_edge_distance_mm,
        "nearest_edge_ids": report.nearest_edge_ids,
        "edge_tie": report.edge_tie,
        "nearest_face_distance_mm": report.nearest_face_distance_mm,
        "nearest_face_ids": report.nearest_face_ids,
        "face_tie": report.face_tie,
        "edges": edges,
        "faces": faces,
        "warnings": warnings,
    })
}

pub(crate) fn contract_to_json(c: &partup::AssemblyContract, compact: bool) -> Value {
    let params: Vec<Value> = c
        .parameters
        .iter()
        .map(|p| {
            json!({
                "name": p.name,
                "default": p.default,
                "label": p.label,
            })
        })
        .collect();
    let components: Vec<Value> = c
        .components
        .iter()
        .map(|comp| {
            let pub_params: Vec<Value> = comp
                .published_parameters
                .iter()
                .map(|p| {
                    if compact {
                        json!(p.name)
                    } else {
                        json!({
                            "name": p.name,
                            "type": format!("{:?}", p.kind),
                            "label": p.label,
                        })
                    }
                })
                .collect();
            let mut m = Map::new();
            m.insert("id".into(), json!(comp.id));
            m.insert("file".into(), json!(comp.file));
            if !compact || comp.nested {
                m.insert("nested".into(), json!(comp.nested));
            }
            if !compact || comp.copies != 1 {
                m.insert("copies".into(), json!(comp.copies));
            }
            if let Some(ref mir) = comp.mirror {
                m.insert("mirror".into(), json!(mir));
            }
            if let Some(ref h) = comp.source_hash {
                m.insert("source_hash".into(), json!(h));
            }
            if comp.overridden {
                m.insert("overridden".into(), json!(true));
            }
            m.insert("passed_parameters".into(), json!(comp.passed_parameters));
            m.insert("published_parameters".into(), Value::Array(pub_params));
            m.insert("required_frames".into(), json!(comp.required_frames));
            m.insert("published_frames".into(), json!(comp.published_frames));
            m.insert(
                "missing_required_frames".into(),
                json!(comp.missing_required_frames),
            );
            m.insert("connected_joints".into(), json!(comp.connected_joints));
            m.insert(
                "referenced_by_checks".into(),
                json!(comp.referenced_by_checks),
            );
            if let Some(ref err) = comp.error {
                m.insert("error".into(), json!(err));
            }
            Value::Object(m)
        })
        .collect();
    let joints: Vec<Value> = c
        .joints
        .iter()
        .map(|j| {
            json!({
                "name": j.name,
                "kind": j.kind,
                "parent": j.parent,
                "child": j.child,
                "parent_component": j.parent_component,
                "parent_frame": j.parent_frame,
                "child_component": j.child_component,
                "child_frame": j.child_frame,
                "same_way": j.same_way,
                "angle_deg": j.angle_deg,
                "travel_mm": j.travel_mm,
            })
        })
        .collect();
    let checks: Vec<Value> = c
        .checks
        .iter()
        .map(|chk| {
            json!({
                "kind": chk.kind,
                "components": chk.components,
                "min_mm": chk.min_mm,
            })
        })
        .collect();
    let missing_total: usize = c
        .components
        .iter()
        .map(|comp| comp.missing_required_frames.len())
        .sum();
    json!({
        "name": c.name,
        "version": match c.version {
            partup::LanguageVersion::V2 => 2,
            partup::LanguageVersion::V3 => 3,
        },
        "parameters": params,
        "assembly_frames": c.assembly_frames,
        "poses": c.poses,
        "components": components,
        "joints": joints,
        "checks": checks,
        "missing_required_frames_total": missing_total,
    })
}

enum SessionSolid {
    Owned(LoadedInput),
    Step(Arc<partup::LoadedStep>),
    Stl(Arc<partup::LoadedStl>),
    Revision(Arc<StoredRevision>),
}

struct RenderSpec {
    options: partup::RenderOptions,
    output: Option<PathBuf>,
    inline_base64: bool,
    force: bool,
}

fn build_dependencies(
    parameters: &[partup::Parameter],
    frames: &BTreeMap<String, partup::ir::Frame>,
    overrides: &BTreeMap<String, f64>,
    imports: Vec<RevisionImportDep>,
) -> RevisionDependencies {
    let params = parameters
        .iter()
        .map(|p| RevisionParamDep {
            name: p.name.clone(),
            value: p.value,
            default: p.default,
            overridden: overrides.contains_key(&p.name),
        })
        .collect();
    let frame_deps = frames
        .iter()
        .map(|(name, f)| RevisionFrameDep {
            name: name.clone(),
            origin_mm: f.origin,
            x: f.x,
            z: f.z,
        })
        .collect();
    RevisionDependencies {
        parameters: params,
        frames: frame_deps,
        imports,
    }
}

fn fingerprint_sibling(
    root: &Path,
    file: &str,
    allow_txt_fallback: bool,
    max_import_bytes: Option<u64>,
) -> Option<(RevisionImportDep, PathBuf)> {
    use std::io::Read;
    if file.contains(['/', '\\', ':']) {
        return None;
    }
    let direct = root.join(file);
    let candidate = if direct.exists() {
        direct
    } else if allow_txt_fallback {
        let with_txt = root.join(format!("{file}.txt"));
        if with_txt.exists() {
            with_txt
        } else {
            return None;
        }
    } else {
        return None;
    };
    let canon = candidate.canonicalize().ok()?;
    if canon.parent() != Some(root) || !canon.is_file() {
        return None;
    }
    let meta_len = canon.metadata().ok()?.len();
    if let Some(limit) = max_import_bytes
        && meta_len > limit
    {
        return None;
    }
    let f = fs::File::open(&canon).ok()?;
    let mut reader: Box<dyn Read> = match max_import_bytes {
        Some(limit) => Box::new(f.take(limit.saturating_add(1))),
        None => Box::new(f),
    };
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut total: u64 = 0;
    let mut buf = [0u8; 64 * 1024];
    loop {
        let n = reader.read(&mut buf).ok()?;
        if n == 0 {
            break;
        }
        total = total.saturating_add(n as u64);
        if let Some(limit) = max_import_bytes
            && total > limit
        {
            return None;
        }
        for &b in &buf[..n] {
            h ^= b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    Some((
        RevisionImportDep {
            file: file.to_owned(),
            bytes: total,
            content_hash: format!("{h:016x}"),
        },
        canon,
    ))
}

fn resolve_anchor_root(anchor: Option<&Path>) -> Option<PathBuf> {
    let p = anchor?;
    if let Ok(canon) = p.canonicalize() {
        return if canon.is_dir() {
            Some(canon)
        } else {
            canon.parent().map(Path::to_path_buf)
        };
    }
    let parent = match p.parent() {
        Some(dir) if !dir.as_os_str().is_empty() => dir,
        _ => Path::new("."),
    };
    parent.canonicalize().ok()
}

fn collect_transform_imports(tr: &partup::ast::Transform, out: &mut BTreeSet<(String, bool)>) {
    use partup::ast::Transform;
    match tr {
        Transform::Spread { field, .. } => collect_profile_imports(field, out),
        Transform::Choice(items, _) | Transform::LiteralChoice(items, _) => {
            for item in items {
                collect_transform_imports(item, out);
            }
        }
        Transform::Mirrored(inner, _) => collect_transform_imports(inner, out),
        _ => {}
    }
}

fn collect_sculpt_imports(item: &partup::ast::SculptItem, out: &mut BTreeSet<(String, bool)>) {
    use partup::ast::SculptItem;
    match item {
        SculptItem::Slab(slab) => {
            for (_, prof) in &slab.outline.profiles {
                collect_profile_imports(prof, out);
            }
        }
        SculptItem::Group(items, ..) => {
            for sub in items {
                collect_sculpt_imports(sub, out);
            }
        }
        SculptItem::SharpCut(item, _) => collect_sculpt_imports(item, out),
        _ => {}
    }
}

fn collect_expr_imports(expr: &partup::ast::Expr, out: &mut BTreeSet<(String, bool)>) {
    use partup::ast::ExprKind;
    match &expr.kind {
        ExprKind::Formula(_, prof) => collect_profile_imports(prof, out),
        ExprKind::Pattern(tr) => collect_transform_imports(tr, out),
        ExprKind::Function(_, body) => collect_expr_imports(body, out),
        ExprKind::List(items) | ExprKind::Call(_, items) => {
            for e in items {
                collect_expr_imports(e, out);
            }
        }
        ExprKind::Select(items, idx) => {
            for e in items {
                collect_expr_imports(e, out);
            }
            collect_expr_imports(idx, out);
        }
        ExprKind::Pair(pair) => {
            collect_expr_imports(&pair[0], out);
            collect_expr_imports(&pair[1], out);
        }
        ExprKind::Triple(tri) => {
            for e in tri.iter() {
                collect_expr_imports(e, out);
            }
        }
        ExprKind::IndexComponent(_, index, axis) => {
            collect_expr_imports(index, out);
            collect_expr_imports(axis, out);
        }
        ExprKind::Negate(inner) | ExprKind::Index(_, inner) => collect_expr_imports(inner, out),
        ExprKind::Binary(a, _, b) => {
            collect_expr_imports(a, out);
            collect_expr_imports(b, out);
        }
        _ => {}
    }
}

fn collect_profile_imports(profile: &partup::ast::Profile, out: &mut BTreeSet<(String, bool)>) {
    use partup::ast::Profile;
    match profile {
        Profile::Import { file, .. } => {
            out.insert((file.clone(), false));
        }
        Profile::Combine(a, _, b) => {
            collect_profile_imports(a, out);
            collect_profile_imports(b, out);
        }
        Profile::Offset(inner, _) | Profile::Round(inner, _) => {
            collect_profile_imports(inner, out);
        }
        Profile::Transform(inner, tr) => {
            collect_profile_imports(inner, out);
            collect_transform_imports(tr, out);
        }
        Profile::SculptGroup(item) => collect_sculpt_imports(item, out),
        _ => {}
    }
}

pub(crate) fn collect_part_ast_names(
    part: &partup::ast::Part,
    names: &mut BTreeSet<(String, bool)>,
) {
    use partup::ast::{PartRef, Statement};
    for imp in &part.imports {
        names.insert((imp.file.clone(), true));
    }
    for b in &part.bindings {
        collect_expr_imports(&b.value, names);
    }
    for stmt in &part.history {
        match stmt {
            Statement::Import {
                source: PartRef::File(file),
                ..
            }
            | Statement::CutTool {
                source: PartRef::File(file),
                ..
            } => {
                names.insert((file.clone(), true));
            }
            Statement::Tool(_, file, _) => {
                names.insert((file.clone(), true));
            }
            Statement::StepStock { path, .. } | Statement::Mesh { path, .. } => {
                names.insert((path.clone(), false));
            }
            #[cfg(feature = "experimental")]
            Statement::StepFile(_, path, _) => {
                names.insert((path.clone(), false));
            }
            Statement::Sketch(sk) => {
                for (_, prof) in &sk.profiles {
                    collect_profile_imports(prof, names);
                }
            }
            Statement::Sculpt(_, sc) => {
                for (_, prof) in &sc.outline.profiles {
                    collect_profile_imports(prof, names);
                }
            }
            Statement::Limbs(_, items, _, slab) => {
                for item in items {
                    collect_sculpt_imports(item, names);
                }
                if let Some(s) = slab {
                    for (_, prof) in &s.outline.profiles {
                        collect_profile_imports(prof, names);
                    }
                }
            }
            Statement::Drill { at, .. } => collect_transform_imports(at, names),
            Statement::Mass(expr) => collect_expr_imports(expr, names),
            _ => {}
        }
    }
}

fn collect_transitive_imports(
    root: &Path,
    initial: BTreeSet<(String, bool)>,
    max_import_bytes: Option<u64>,
) -> Vec<RevisionImportDep> {
    let mut queue: Vec<(String, bool)> = initial.into_iter().collect();
    let mut visited_files: BTreeSet<String> = BTreeSet::new();
    let mut deps: Vec<RevisionImportDep> = Vec::new();
    const MAX_TRACKED_IMPORTS: usize = 64;

    while let Some((file, allow_txt)) = queue.pop() {
        if deps.len() >= MAX_TRACKED_IMPORTS || !visited_files.insert(file.clone()) {
            continue;
        }
        let Some((dep, canon)) = fingerprint_sibling(root, &file, allow_txt, max_import_bytes)
        else {
            continue;
        };
        if allow_txt
            && file.ends_with(".part")
            && dep.bytes <= 2 * 1024 * 1024
            && let Ok(src) = fs::read_to_string(&canon)
            && let Ok(sub_part) = partup::parse(&src)
        {
            let mut sub_names = BTreeSet::new();
            collect_part_ast_names(&sub_part, &mut sub_names);
            for item in sub_names {
                if !visited_files.contains(&item.0) {
                    queue.push(item);
                }
            }
        } else if allow_txt
            && file.ends_with(".asm")
            && dep.bytes <= 2 * 1024 * 1024
            && let Ok(src) = fs::read_to_string(&canon)
        {
            for item in scan_assembly_import_names(&src) {
                if !visited_files.contains(&item.0) {
                    queue.push(item);
                }
            }
        }
        deps.push(dep);
    }
    deps.sort_by(|a, b| a.file.cmp(&b.file));
    deps
}

fn collect_part_imports(
    part: &partup::ast::Part,
    anchor: Option<&Path>,
    max_import_bytes: Option<u64>,
) -> Vec<RevisionImportDep> {
    let Some(root) = resolve_anchor_root(anchor) else {
        return Vec::new();
    };
    let mut names: BTreeSet<(String, bool)> = BTreeSet::new();
    collect_part_ast_names(part, &mut names);
    collect_transitive_imports(&root, names, max_import_bytes)
}

/// Extract quoted sibling paths specifically inside `part("...")` / `assembly("...")` calls,
/// ignoring `//` line comments and header names like `assembly "Foo"`.
fn scan_assembly_import_names(source: &str) -> BTreeSet<(String, bool)> {
    let mut names = BTreeSet::new();
    for raw_line in source.lines() {
        let line = match raw_line.find("//") {
            Some(pos) => &raw_line[..pos],
            None => raw_line,
        };
        let bytes = line.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            let matched_kw = if line[i..].starts_with("part")
                && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_')
            {
                Some(4usize)
            } else if line[i..].starts_with("assembly")
                && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_')
            {
                Some(8usize)
            } else {
                None
            };
            if let Some(kw_len) = matched_kw {
                let mut j = i + kw_len;
                while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j < bytes.len() && bytes[j] == b'(' {
                    j += 1;
                    while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                        j += 1;
                    }
                    if j < bytes.len() && bytes[j] == b'"' {
                        let start = j + 1;
                        j += 1;
                        while j < bytes.len() && bytes[j] != b'"' {
                            if bytes[j] == b'\\' && j + 1 < bytes.len() {
                                j += 2;
                            } else {
                                j += 1;
                            }
                        }
                        if j < bytes.len()
                            && let Ok(lit) = std::str::from_utf8(&bytes[start..j])
                        {
                            if lit.ends_with(".part") || lit.ends_with(".asm") {
                                names.insert((lit.to_owned(), true));
                            } else if lit.ends_with(".step")
                                || lit.ends_with(".stp")
                                || lit.ends_with(".stl")
                            {
                                names.insert((lit.to_owned(), false));
                            }
                        }
                        i = j + 1;
                        continue;
                    }
                }
            }
            i += 1;
        }
    }
    names
}

fn collect_assembly_imports(
    source: &str,
    anchor: Option<&Path>,
    max_import_bytes: Option<u64>,
) -> Vec<RevisionImportDep> {
    let Some(root) = resolve_anchor_root(anchor) else {
        return Vec::new();
    };
    let names = scan_assembly_import_names(source);
    collect_transitive_imports(&root, names, max_import_bytes)
}

pub(crate) fn validate_output_paths<'a>(
    outputs: &[(&'a Path, bool)],
    inputs: &[&Path],
) -> Result<(), (&'static str, Option<&'a Path>, String)> {
    let mut seen: HashSet<PathBuf> = HashSet::new();
    let canonical_inputs: Vec<PathBuf> = inputs
        .iter()
        .map(|p| canonical_target(p).unwrap_or_else(|| p.to_path_buf()))
        .collect();
    for &(out_path, force) in outputs {
        let canon_out = canonical_target(out_path).unwrap_or_else(|| out_path.to_path_buf());
        if canonical_inputs.iter().any(|inp| inp == &canon_out) {
            return Err((
                "E_USAGE",
                None,
                format!(
                    "output path '{}' collides with an input file path",
                    out_path.display()
                ),
            ));
        }
        if !seen.insert(canon_out) {
            return Err((
                "E_USAGE",
                None,
                format!(
                    "duplicate output path '{}' in the same request",
                    out_path.display()
                ),
            ));
        }
        if !force && out_path.symlink_metadata().is_ok() {
            return Err((
                "E_EXISTS",
                Some(out_path),
                "file already exists (set force: true to replace)".into(),
            ));
        }
    }
    Ok(())
}

fn render_from_preview<'a>(
    preview: &partup::Preview,
    spec: &'a RenderSpec,
    source_path: &Path,
    warnings: &mut Vec<String>,
    images: &mut Vec<InlineImage>,
    staged: &mut Vec<output::Pending<'a>>,
) -> Result<Value, Vec<Value>> {
    let rendered = preview
        .render_png_report(&spec.options)
        .map_err(|e| diagnostics::diagnostic(source_path, "E_RENDER", e))?;
    for w in &rendered.warnings {
        warnings.push(w.clone());
    }
    let mut item = Map::new();
    item.insert("view".into(), json!(spec.options.view.as_str()));
    item.insert("bytes".into(), json!(rendered.png.len()));
    if !spec.options.clips.is_empty() {
        item.insert(
            "clips".into(),
            json!(
                spec.options
                    .clips
                    .iter()
                    .map(|c| c.to_spec())
                    .collect::<Vec<_>>()
            ),
        );
    }
    if !spec.options.cutouts.is_empty() {
        item.insert(
            "cutouts".into(),
            json!(
                spec.options
                    .cutouts
                    .iter()
                    .map(|c| c.to_spec())
                    .collect::<Vec<_>>()
            ),
        );
    }
    if let Some(mpp) = spec.options.mm_per_px {
        item.insert("mm_per_px".into(), json!(mpp));
    }
    if spec.options.explode > 0.0 {
        item.insert("explode".into(), json!(spec.options.explode));
    }
    if spec.options.color_by_solid {
        item.insert("color_by_solid".into(), json!(true));
    }
    if let Some(ref out_path) = spec.output {
        let mut pending = output::Pending::new(out_path, source_path, spec.force)?;
        pending.stage(&rendered.png)?;
        staged.push(pending);
        item.insert("output".into(), json!(out_path.to_string_lossy()));
    }
    if spec.inline_base64 {
        let b64 = base64::engine::general_purpose::STANDARD.encode(&rendered.png);
        images.push(InlineImage {
            label: spec.options.view.as_str().to_owned(),
            png_base64: b64,
        });
        item.insert("inline_image_index".into(), json!(images.len() - 1));
    }
    Ok(Value::Object(item))
}

fn parse_opt_bool(map: &Map<String, Value>, key: &str) -> Result<Option<bool>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(b)) => Ok(Some(*b)),
        Some(_) => Err(format!("'{key}' must be a boolean")),
    }
}

fn parse_opt_str<'a>(map: &'a Map<String, Value>, key: &str) -> Result<Option<&'a str>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.as_str())),
        Some(_) => Err(format!("'{key}' must be a string")),
    }
}

fn parse_opt_pose(map: &Map<String, Value>) -> Result<Option<String>, String> {
    match parse_opt_str(map, "pose")? {
        None => Ok(None),
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err("'pose' must be non-empty".into());
            }
            if trimmed == "all" {
                return Err("use 'check_poses': true to verify all declared poses".into());
            }
            Ok(Some(trimmed.to_owned()))
        }
    }
}

fn parse_opt_sweep_steps(map: &Map<String, Value>) -> Result<Option<usize>, String> {
    let Some(v) = map.get("sweep_steps").filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(n) = v.as_u64().and_then(|u| usize::try_from(u).ok()) else {
        return Err("'sweep_steps' must be an integer in 2..=128".into());
    };
    if !(2..=128).contains(&n) {
        return Err("'sweep_steps' must be between 2 and 128".into());
    }
    Ok(Some(n))
}

fn parse_opt_u64(map: &Map<String, Value>, key: &str) -> Result<Option<u64>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => match v.as_u64() {
            Some(n) => Ok(Some(n)),
            None => Err(format!("'{key}' must be a non-negative integer")),
        },
    }
}

fn parse_overrides(val: Option<&Value>) -> Result<BTreeMap<String, f64>, String> {
    let mut out = BTreeMap::new();
    let Some(v) = val.filter(|v| !v.is_null()) else {
        return Ok(out);
    };
    let Some(map) = v.as_object() else {
        return Err("'overrides' must be a JSON object of { name: number }".into());
    };
    for (k, raw) in map {
        let Some(n) = raw.as_f64().filter(|x| x.is_finite()) else {
            return Err(format!("override '{k}' must be a finite number"));
        };
        out.insert(k.clone(), n);
    }
    Ok(out)
}

fn parse_opt_nonneg_f64(map: &Map<String, Value>, key: &str) -> Result<Option<f64>, String> {
    let Some(v) = map.get(key).filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(n) = v.as_f64().filter(|x| x.is_finite() && *x >= 0.0) else {
        return Err(format!("'{key}' must be a non-negative finite number"));
    };
    Ok(Some(n))
}

fn parse_opt_pos_f64(map: &Map<String, Value>, key: &str) -> Result<Option<f64>, String> {
    let Some(v) = map.get(key).filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(n) = v.as_f64().filter(|x| x.is_finite() && *x > 0.0) else {
        return Err(format!("'{key}' must be a positive finite number"));
    };
    Ok(Some(n))
}

fn parse_opt_pos_usize(map: &Map<String, Value>, key: &str) -> Result<Option<usize>, String> {
    let Some(v) = map.get(key).filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(n) = v.as_u64().and_then(|u| usize::try_from(u).ok()) else {
        return Err(format!("'{key}' must be a positive integer"));
    };
    if n < 1 {
        return Err(format!("'{key}' must be >= 1"));
    }
    Ok(Some(n))
}

fn parse_vec3_json(val: &Value) -> Result<[f64; 3], String> {
    let Some(arr) = val.as_array() else {
        return Err("expected [x, y, z] array".into());
    };
    if arr.len() != 3 {
        return Err("expected exactly 3 coordinates".into());
    }
    let mut out = [0.0; 3];
    for (slot, item) in out.iter_mut().zip(arr) {
        let Some(n) = item.as_f64().filter(|x| x.is_finite()) else {
            return Err("coordinates must be finite numbers".into());
        };
        *slot = n;
    }
    Ok(out)
}

fn parse_opt_explode(map: &Map<String, Value>, key: &str) -> Result<Option<f64>, String> {
    let Some(v) = map.get(key).filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(n) = v
        .as_f64()
        .filter(|x| x.is_finite() && (0.0..=10.0).contains(x))
    else {
        return Err(format!("'{key}' must be a finite number in 0.0..=10.0"));
    };
    Ok(Some(if n == 0.0 { 0.0 } else { n }))
}

#[derive(Default)]
struct RenderDefaults {
    explode: f64,
    cutouts: Vec<partup::Cutout>,
    color_by_solid: bool,
}

fn parse_opt_cutouts(
    map: &Map<String, Value>,
    key: &str,
) -> Result<Option<Vec<partup::Cutout>>, String> {
    let Some(cv) = map.get(key).filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(arr) = cv.as_array() else {
        return Err(format!("'{key}' must be an array of strings"));
    };
    let mut cutouts = Vec::new();
    for item in arr {
        let Some(s) = item.as_str() else {
            return Err("each cutout entry must be a string".into());
        };
        let cutout = partup::Cutout::parse(s).map_err(|e| e.to_string())?;
        if !cutouts.contains(&cutout) {
            cutouts.push(cutout);
        }
    }
    Ok(Some(cutouts))
}

fn parse_render_specs(
    val: Option<&Value>,
    default_force: bool,
    defaults: &RenderDefaults,
) -> Result<Vec<RenderSpec>, String> {
    let Some(v) = val.filter(|v| !v.is_null()) else {
        return Ok(Vec::new());
    };
    let Some(arr) = v.as_array() else {
        return Err("'renders' must be an array of render objects".into());
    };
    if arr.len() > MAX_RENDERS_PER_REQUEST {
        return Err(format!(
            "'renders' exceeds maximum of {MAX_RENDERS_PER_REQUEST} views per request"
        ));
    }
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        out.push(parse_single_render_spec(
            item,
            default_force,
            true,
            defaults,
        )?);
    }
    Ok(out)
}

fn parse_single_render_spec(
    val: &Value,
    default_force: bool,
    allow_line_art: bool,
    defaults: &RenderDefaults,
) -> Result<RenderSpec, String> {
    let Some(map) = val.as_object() else {
        return Err("render spec must be a JSON object".into());
    };
    let view = match parse_opt_str(map, "view")? {
        Some(s) => partup::RenderView::parse(s).map_err(|e| e.to_string())?,
        None => partup::RenderView::default(),
    };
    let mut clips = Vec::new();
    if let Some(cv) = map.get("clips").filter(|v| !v.is_null()) {
        let Some(arr) = cv.as_array() else {
            return Err("'clips' must be an array of strings".into());
        };
        for item in arr {
            let Some(s) = item.as_str() else {
                return Err("each clip entry must be a string".into());
            };
            let clip = partup::ClipPlane::parse(s).map_err(|e| e.to_string())?;
            if !clips.contains(&clip) {
                clips.push(clip);
            }
        }
    }
    let cutouts = parse_opt_cutouts(map, "cutouts")?.unwrap_or_else(|| defaults.cutouts.clone());
    let focus_val = map.get("focus").filter(|v| !v.is_null());
    let radius_val = map.get("radius").filter(|v| !v.is_null());
    let box_val = map.get("box").filter(|v| !v.is_null());
    if box_val.is_some() && (focus_val.is_some() || radius_val.is_some()) {
        return Err("'box' cannot be combined with 'focus' or 'radius'".into());
    }
    let focus = match (focus_val, radius_val, box_val) {
        (Some(fv), Some(rv), None) => {
            let center = parse_vec3_json(fv)?;
            let Some(r) = rv.as_f64().filter(|x| x.is_finite() && *x > 0.0) else {
                return Err("'focus' requires a positive finite 'radius' in mm".into());
            };
            Some(partup::RenderFocus::point_radius(center, r).map_err(|e| e.to_string())?)
        }
        (Some(_), None, None) => {
            return Err("'focus' requires a positive finite 'radius' in mm".into());
        }
        (None, Some(_), None) => {
            return Err("'radius' requires 'focus' [x, y, z]".into());
        }
        (None, None, Some(bv)) => {
            let Some(arr) = bv.as_array() else {
                return Err("'box' must be [x0, y0, z0, x1, y1, z1]".into());
            };
            if arr.len() != 6 {
                return Err("'box' must have 6 coordinates".into());
            }
            let mut nums = [0.0; 6];
            for (slot, item) in nums.iter_mut().zip(arr) {
                let Some(n) = item.as_f64().filter(|x| x.is_finite()) else {
                    return Err("'box' coordinates must be finite numbers".into());
                };
                *slot = n;
            }
            let spec = format!(
                "{},{},{},{},{},{}",
                nums[0], nums[1], nums[2], nums[3], nums[4], nums[5]
            );
            Some(partup::RenderFocus::parse_box(&spec).map_err(|e| e.to_string())?)
        }
        (None, None, None) => None,
        _ => unreachable!(),
    };
    let edges = parse_opt_bool(map, "edges")?;
    let hidden_lines = parse_opt_bool(map, "hidden_lines")?.unwrap_or(false);
    let line_art = parse_opt_bool(map, "line_art")?.unwrap_or(false);
    if line_art && !allow_line_art {
        return Err("'line_art' is not supported on visual diff renders".into());
    }
    let grid = parse_opt_bool(map, "grid")?.unwrap_or(false);
    let mm_per_px = match map.get("mm_per_px").filter(|v| !v.is_null()) {
        Some(v) => {
            let Some(n) = v
                .as_f64()
                .filter(|x| x.is_finite() && (1e-9..=1e9).contains(x))
            else {
                return Err("'mm_per_px' must be a finite number in 1e-9..=1e9".into());
            };
            Some(n)
        }
        None => None,
    };
    let explode_opt = parse_opt_explode(map, "explode")?;
    if explode_opt.is_some() && !allow_line_art {
        return Err("'explode' is not supported on visual diff renders".into());
    }
    let explode = explode_opt.unwrap_or(defaults.explode);
    let color_by_solid_opt = parse_opt_bool(map, "color_by_solid")?;
    if color_by_solid_opt == Some(true) && !allow_line_art {
        return Err("'color_by_solid' is not supported on visual diff renders".into());
    }
    let color_by_solid = color_by_solid_opt.unwrap_or(defaults.color_by_solid);
    let output = parse_opt_str(map, "output")?.map(PathBuf::from);
    let inline_base64 = parse_opt_bool(map, "inline_base64")?.unwrap_or(output.is_none());
    let force = parse_opt_bool(map, "force")?.unwrap_or(default_force);

    Ok(RenderSpec {
        options: partup::RenderOptions {
            view,
            clips,
            cutouts,
            focus,
            edges,
            hidden_lines,
            line_art,
            grid,
            mm_per_px,
            explode,
            color_by_solid,
        },
        output,
        inline_base64,
        force,
    })
}

fn usage_error(op: &str, message: impl ToString) -> SessionReply {
    SessionReply {
        payload: json!({
            "ok": false,
            "op": op,
            "errors": [{
                "file": null,
                "line": null,
                "column": null,
                "code": "E_USAGE",
                "message": message.to_string(),
            }],
            "warnings": [],
        }),
        images: Vec::new(),
    }
}

fn error_reply(op: &str, file: &Path, errors: Vec<Value>, warnings: Vec<String>) -> SessionReply {
    SessionReply {
        payload: json!({
            "ok": false,
            "op": op,
            "file": file.to_string_lossy(),
            "errors": errors,
            "warnings": warnings,
        }),
        images: Vec::new(),
    }
}

#[allow(clippy::too_many_arguments)]
fn session_error_reply(
    op: &str,
    file: &Path,
    errors: Vec<Value>,
    warnings: Vec<String>,
    session_id: &str,
    input_revision: Option<u64>,
    request_id: Option<&str>,
    last_good_id: Option<&str>,
) -> SessionReply {
    let mut payload = json!({
        "ok": false,
        "op": op,
        "session_id": session_id,
        "last_good_id": last_good_id,
        "file": file.to_string_lossy(),
        "errors": errors,
        "warnings": warnings,
    });
    let map = payload.as_object_mut().unwrap();
    if let Some(rev) = input_revision {
        map.insert("input_revision".into(), json!(rev));
    }
    if let Some(rid) = request_id {
        map.insert("request_id".into(), json!(rid));
    }
    SessionReply {
        payload,
        images: Vec::new(),
    }
}

fn fnv1a_64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// Read one newline-terminated line with a hard byte ceiling and EINTR retry.
pub(crate) fn read_bounded_line<R: BufRead>(
    reader: &mut R,
    max_bytes: usize,
) -> io::Result<Option<String>> {
    read_bounded_line_labeled(reader, max_bytes, "request")
}

fn read_bounded_line_labeled<R: BufRead>(
    reader: &mut R,
    max_bytes: usize,
    label: &str,
) -> io::Result<Option<String>> {
    let mut buf = Vec::new();
    loop {
        let avail = match reader.fill_buf() {
            Ok(b) => b,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        };
        if avail.is_empty() {
            if buf.is_empty() {
                return Ok(None);
            }
            break;
        }
        if let Some(pos) = avail.iter().position(|&b| b == b'\n') {
            if buf.len().saturating_add(pos + 1) > max_bytes {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("{label} line exceeds maximum allowed size"),
                ));
            }
            buf.extend_from_slice(&avail[..=pos]);
            reader.consume(pos + 1);
            break;
        }
        let n = avail.len();
        if buf.len().saturating_add(n) > max_bytes {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("{label} line exceeds maximum allowed size"),
            ));
        }
        buf.extend_from_slice(avail);
        reader.consume(n);
    }
    String::from_utf8(buf)
        .map(Some)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

/// Process one JSONL request line against `engine`. Returns `(response_json, should_shutdown)`.
fn handle_jsonl_line(engine: &mut SessionEngine, line: &str) -> (Value, bool) {
    let req: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(e) => {
            return (
                json!({
                    "id": null,
                    "ok": false,
                    "error": {
                        "code": "E_USAGE",
                        "message": format!("invalid JSON request: {e}"),
                    }
                }),
                false,
            );
        }
    };
    let id = req.get("id").cloned().unwrap_or(Value::Null);
    let Some(op) = req.get("op").and_then(Value::as_str) else {
        return (
            json!({
                "id": id,
                "ok": false,
                "error": {
                    "code": "E_USAGE",
                    "message": "request must include string field 'op'",
                }
            }),
            false,
        );
    };
    if op == "shutdown" {
        return (
            json!({
                "id": id,
                "ok": true,
                "result": { "ok": true, "op": "shutdown" }
            }),
            true,
        );
    }
    let params = req
        .get("params")
        .cloned()
        .unwrap_or_else(|| Value::Object(Map::new()));
    let mut reply = engine.dispatch(op, &params);
    if !reply.images.is_empty()
        && let Some(map) = reply.payload.as_object_mut()
    {
        map.insert(
            "inline_images".into(),
            json!(
                reply
                    .images
                    .iter()
                    .map(|img| json!({
                        "label": img.label,
                        "mime_type": "image/png",
                        "base64": img.png_base64,
                    }))
                    .collect::<Vec<_>>()
            ),
        );
    }
    let ok = reply.payload["ok"].as_bool().unwrap_or(false);
    (
        json!({
            "id": id,
            "ok": ok,
            "result": reply.payload,
        }),
        false,
    )
}

/// Run an interactive persistent JSONL session over stdin/stdout (`partup session`).
pub fn run_stdio_session(
    max_cache_bytes: usize,
    max_import_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
) -> Result<(), String> {
    let mut engine = SessionEngine::new(max_cache_bytes, max_import_bytes, max_stl_triangles);
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut reader = BufReader::new(stdin.lock());
    let mut writer = stdout.lock();

    while let Some(line) =
        read_bounded_line(&mut reader, MAX_REQUEST_BYTES).map_err(|e| e.to_string())?
    {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let (resp, shutdown) = handle_jsonl_line(&mut engine, trimmed);
        writeln!(writer, "{resp}").map_err(|e| e.to_string())?;
        writer.flush().map_err(|e| e.to_string())?;
        if shutdown {
            break;
        }
    }
    Ok(())
}

/// Default private per-user Unix socket path for `partup daemon`.
///
/// Prefers `$XDG_RUNTIME_DIR/partup/daemon.sock` when available, otherwise places
/// the socket inside a private `0700` per-user subdirectory under `temp_dir()`.
#[cfg(unix)]
pub fn default_daemon_socket_path() -> PathBuf {
    if let Ok(xdg) = std::env::var("XDG_RUNTIME_DIR")
        && !xdg.trim().is_empty()
    {
        return PathBuf::from(xdg).join("partup").join("daemon.sock");
    }
    let user = std::env::var("USER")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .or_else(|| {
            std::env::var("LOGNAME")
                .ok()
                .filter(|s| !s.trim().is_empty())
        })
        .unwrap_or_else(|| format!("pid-{}", std::process::id()));
    let clean: String = user
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let suffix = if clean.is_empty() {
        format!("pid-{}", std::process::id())
    } else {
        clean
    };
    std::env::temp_dir()
        .join(format!("partup-daemon-{suffix}"))
        .join("daemon.sock")
}

#[cfg(unix)]
struct SocketGuard {
    path: PathBuf,
    dev_ino: (u64, u64),
}

#[cfg(unix)]
impl Drop for SocketGuard {
    fn drop(&mut self) {
        use std::os::unix::fs::{FileTypeExt, MetadataExt};
        if let Ok(meta) = fs::symlink_metadata(&self.path)
            && meta.file_type().is_socket()
            && (meta.dev(), meta.ino()) == self.dev_ino
        {
            let _ = fs::remove_file(&self.path);
        }
    }
}

#[cfg(unix)]
struct StageDirGuard(PathBuf);

#[cfg(unix)]
impl Drop for StageDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// Verify in safe Rust (`unsafe_code = "forbid"`) that `dir` is owned by the current effective UID.
#[cfg(unix)]
fn verify_dir_owned_by_current_user(dir: &Path) -> Result<(), String> {
    use std::os::unix::fs::MetadataExt;
    let dmeta = fs::symlink_metadata(dir).map_err(|e| {
        format!(
            "failed to inspect socket directory '{}': {e}",
            dir.display()
        )
    })?;
    if dmeta.file_type().is_symlink() || !dmeta.is_dir() {
        return Err(format!(
            "refusing to use unsafe socket directory '{}'",
            dir.display()
        ));
    }
    // Create a fresh probe file in temp_dir to read our own effective UID without unsafe libc.
    let probe = std::env::temp_dir().join(format!(".partup-uid-probe-{}", std::process::id()));
    let _ = fs::remove_file(&probe);
    let f = fs::File::create_new(&probe).map_err(|e| format!("uid probe failed: {e}"))?;
    let my_uid = f
        .metadata()
        .map_err(|e| format!("uid probe metadata failed: {e}"))?
        .uid();
    drop(f);
    let _ = fs::remove_file(&probe);
    if dmeta.uid() != my_uid {
        return Err(format!(
            "refusing to use socket directory '{}' owned by uid {} (expected {})",
            dir.display(),
            dmeta.uid(),
            my_uid
        ));
    }
    Ok(())
}

/// Bind a Unix listener with zero `bind`-to-`chmod(0600)` TOCTOU window by binding inside
/// a private `0700` staging directory, setting `0600`, and atomically renaming into place.
#[cfg(unix)]
fn bind_private_socket(
    socket_path: &Path,
) -> Result<(std::os::unix::net::UnixListener, SocketGuard), String> {
    use std::os::unix::fs::{DirBuilderExt, MetadataExt, PermissionsExt};
    use std::os::unix::net::UnixListener;

    let parent = match socket_path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let stage_dir = parent.join(format!(".partup-bind-{}", std::process::id()));
    let _ = fs::remove_dir_all(&stage_dir);
    let stage_sock = stage_dir.join("s");
    // macOS `sun_path` limit is 104 bytes; only stage via subdir when it fits comfortably.
    let use_stage = stage_sock.as_os_str().len() < 100
        && fs::DirBuilder::new().mode(0o700).create(&stage_dir).is_ok();
    let listener = if use_stage {
        let _stage_guard = StageDirGuard(stage_dir.clone());
        let listener = UnixListener::bind(&stage_sock)
            .map_err(|e| format!("failed to bind socket '{}': {e}", socket_path.display()))?;
        fs::set_permissions(&stage_sock, fs::Permissions::from_mode(0o600)).map_err(|e| {
            format!(
                "failed to set permissions on '{}': {e}",
                socket_path.display()
            )
        })?;
        fs::rename(&stage_sock, socket_path)
            .map_err(|e| format!("failed to publish socket '{}': {e}", socket_path.display()))?;
        listener
    } else {
        let listener = UnixListener::bind(socket_path)
            .map_err(|e| format!("failed to bind socket '{}': {e}", socket_path.display()))?;
        fs::set_permissions(socket_path, fs::Permissions::from_mode(0o600)).map_err(|e| {
            let _ = fs::remove_file(socket_path);
            format!(
                "failed to set permissions on '{}': {e}",
                socket_path.display()
            )
        })?;
        listener
    };
    let meta = fs::symlink_metadata(socket_path).map_err(|e| {
        format!(
            "failed to stat published socket '{}': {e}",
            socket_path.display()
        )
    })?;
    let guard = SocketGuard {
        path: socket_path.to_path_buf(),
        dev_ino: (meta.dev(), meta.ino()),
    };
    Ok((listener, guard))
}

/// Run a persistent local Unix-socket daemon (`partup daemon`) sharing one [`SessionEngine`].
#[cfg(unix)]
pub fn run_unix_daemon(
    socket_path: &Path,
    idle_secs: u64,
    max_cache_bytes: usize,
    max_import_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
) -> Result<(), String> {
    use std::os::unix::fs::{DirBuilderExt, FileTypeExt, PermissionsExt};
    use std::os::unix::net::UnixStream;
    use std::time::Duration;

    if let Some(parent) = socket_path.parent()
        && !parent.as_os_str().is_empty()
    {
        match fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(parent)
        {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {}
            Err(e) => {
                return Err(format!(
                    "failed to create socket directory '{}': {e}",
                    parent.display()
                ));
            }
        }
        // If using our default private subdirectory, verify ownership, non-symlink & 0700 perms.
        if socket_path == default_daemon_socket_path() {
            verify_dir_owned_by_current_user(parent)?;
            let pmeta = fs::symlink_metadata(parent).map_err(|e| {
                format!(
                    "failed to inspect socket directory '{}': {e}",
                    parent.display()
                )
            })?;
            if (pmeta.permissions().mode() & 0o077) != 0 {
                fs::set_permissions(parent, fs::Permissions::from_mode(0o700)).map_err(|e| {
                    format!(
                        "failed to secure socket directory '{}': {e}",
                        parent.display()
                    )
                })?;
            }
        }
    }
    if let Ok(meta) = fs::symlink_metadata(socket_path) {
        if !meta.file_type().is_socket() {
            return Err(format!(
                "refusing to replace non-socket path '{}'",
                socket_path.display()
            ));
        }
        match UnixStream::connect(socket_path) {
            Ok(_) => {
                return Err(format!(
                    "another partup daemon is already listening on '{}'",
                    socket_path.display()
                ));
            }
            Err(e) if e.kind() == io::ErrorKind::ConnectionRefused => {
                fs::remove_file(socket_path).map_err(|e| {
                    format!(
                        "failed to remove stale socket '{}': {e}",
                        socket_path.display()
                    )
                })?;
            }
            Err(e) => {
                return Err(format!(
                    "refusing to remove socket '{}' because probe failed: {e}",
                    socket_path.display()
                ));
            }
        }
    }

    let (listener, _guard) = bind_private_socket(socket_path)?;
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("failed to configure daemon listener: {e}"))?;

    let mut engine = SessionEngine::new(max_cache_bytes, max_import_bytes, max_stl_triangles);
    let mut last_activity = Instant::now();
    let idle_limit = Duration::from_secs(idle_secs.max(1));

    loop {
        match listener.accept() {
            Ok((stream, _)) => {
                last_activity = Instant::now();
                let _ = stream.set_nonblocking(false);
                let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
                let _ = stream.set_write_timeout(Some(Duration::from_secs(30)));
                let Ok(write_stream) = stream.try_clone() else {
                    continue;
                };
                let mut reader = BufReader::new(stream);
                let mut writer = write_stream;
                let mut shutdown = false;
                let mut consecutive_blanks: usize = 0;
                loop {
                    match read_bounded_line(&mut reader, MAX_REQUEST_BYTES) {
                        Ok(Some(line)) => {
                            let trimmed = line.trim();
                            if trimmed.is_empty() {
                                consecutive_blanks += 1;
                                if consecutive_blanks >= 4 || last_activity.elapsed() >= idle_limit
                                {
                                    break;
                                }
                                continue;
                            }
                            consecutive_blanks = 0;
                            last_activity = Instant::now();
                            let (resp, want_stop) = handle_jsonl_line(&mut engine, trimmed);
                            if writeln!(writer, "{resp}").is_err() || writer.flush().is_err() {
                                break;
                            }
                            if want_stop {
                                shutdown = true;
                                break;
                            }
                        }
                        Ok(None) => break,
                        Err(e) if e.kind() == io::ErrorKind::InvalidData => {
                            let err_json = json!({
                                "id": null,
                                "ok": false,
                                "error": {
                                    "code": "E_USAGE",
                                    "message": e.to_string(),
                                }
                            });
                            let _ = writeln!(writer, "{err_json}");
                            let _ = writer.flush();
                            break;
                        }
                        Err(_) => break,
                    }
                }
                if shutdown {
                    break;
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::Interrupted
                        | io::ErrorKind::ConnectionAborted
                        | io::ErrorKind::ConnectionReset
                ) =>
            {
                if last_activity.elapsed() >= idle_limit {
                    break;
                }
                if e.kind() == io::ErrorKind::WouldBlock {
                    std::thread::sleep(Duration::from_millis(25));
                }
            }
            Err(e) => return Err(format!("daemon accept failed: {e}")),
        }
    }
    Ok(())
}

/// Forward JSONL requests from stdin to a running `partup daemon` over a Unix socket.
///
/// Opens a clean connection per request line so idle interactive clients never starve
/// concurrent sessions or get dropped during long pauses between turns.
#[cfg(unix)]
pub fn run_unix_client(socket_path: &Path) -> Result<(), String> {
    use std::os::unix::net::UnixStream;

    // Probe connectivity upfront so missing/unreachable daemon fails immediately.
    drop(UnixStream::connect(socket_path).map_err(|e| {
        format!(
            "failed to connect to partup daemon at '{}': {e}",
            socket_path.display()
        )
    })?);

    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut in_reader = BufReader::new(stdin.lock());
    let mut out_writer = stdout.lock();

    while let Some(line) =
        read_bounded_line(&mut in_reader, MAX_REQUEST_BYTES).map_err(|e| e.to_string())?
    {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let is_shutdown = serde_json::from_str::<Value>(trimmed)
            .ok()
            .and_then(|v| v.get("op").and_then(Value::as_str).map(|s| s == "shutdown"))
            .unwrap_or(false);
        let stream = UnixStream::connect(socket_path).map_err(|e| {
            format!(
                "failed to connect to partup daemon at '{}': {e}",
                socket_path.display()
            )
        })?;
        let mut sock_writer = stream
            .try_clone()
            .map_err(|e| format!("socket clone failed: {e}"))?;
        let mut sock_reader = BufReader::new(stream);

        writeln!(sock_writer, "{trimmed}").map_err(|e| e.to_string())?;
        sock_writer.flush().map_err(|e| e.to_string())?;
        let Some(resp) =
            read_bounded_line_labeled(&mut sock_reader, MAX_RESPONSE_BYTES, "response")
                .map_err(|e| e.to_string())?
        else {
            return Err("daemon closed connection before replying".into());
        };
        if !resp.ends_with('\n') {
            return Err("daemon closed connection mid-response".into());
        }
        write!(out_writer, "{resp}").map_err(|e| e.to_string())?;
        out_writer.flush().map_err(|e| e.to_string())?;
        if is_shutdown {
            break;
        }
    }
    Ok(())
}

#[cfg(not(unix))]
pub fn default_daemon_socket_path() -> PathBuf {
    PathBuf::from("partup-daemon.sock")
}

#[cfg(not(unix))]
pub fn run_unix_daemon(
    _socket_path: &Path,
    _idle_secs: u64,
    _max_cache_bytes: usize,
    _max_import_bytes: Option<u64>,
    _max_stl_triangles: Option<usize>,
) -> Result<(), String> {
    Err("`partup daemon` requires Unix domain sockets; use `partup session` or `partup mcp` on this platform".into())
}

#[cfg(not(unix))]
pub fn run_unix_client(_socket_path: &Path) -> Result<(), String> {
    Err("`partup session --socket` requires Unix domain sockets; use `partup session` or `partup mcp` on this platform".into())
}
