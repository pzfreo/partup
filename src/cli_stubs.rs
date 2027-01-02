//! Contract-to-stub scaffolding (`partup new --stubs`, session/MCP `scaffold_stubs`)
//! and COTS STEP frame wrapper generation (`partup new OUT.part --wrap COTS.step`) (#314).

use crate::{
    cli_session::SessionReply,
    cli_style::Style,
    diagnostics::{self, Failure, diagnostic},
    output::Pending,
    read_step_file,
};
use partup::{
    AssemblyContract, CompileOptions, InspectOptions, LanguageVersion, PassedParameter,
    ir::ParameterType,
};
use serde_json::{Map, Value, json};
use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsStr,
    fmt::Write as _,
    fs,
    io::ErrorKind,
    path::{Component, Path, PathBuf},
};

const MAX_PLANAR_FRAMES: usize = 6;
const MAX_CYLINDER_FRAMES: usize = 8;

/// Validate that `file` is a single safe sibling filename ending in one of `extensions`
/// (no path separators, drive/colon prefixes, `..`, or control characters).
pub(crate) fn validate_sibling_filename(file: &str, extensions: &[&str]) -> bool {
    if file.is_empty()
        || file == "."
        || file == ".."
        || file.contains(['/', '\\', ':', '\0'])
        || file.bytes().any(|b| b.is_ascii_control())
        || !extensions.iter().any(|ext| file.ends_with(ext))
    {
        return false;
    }
    let mut comps = Path::new(file).components();
    matches!(
        (comps.next(), comps.next()),
        (Some(Component::Normal(name)), None) if name == OsStr::new(file)
    )
}

fn title_from_filename(file: &str) -> String {
    let raw = Path::new(file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Component")
        .trim();
    let cleaned: String = raw
        .chars()
        .map(|c| {
            if c.is_control() || matches!(c, '_' | '-' | '"' | '\\') {
                ' '
            } else {
                c
            }
        })
        .collect();
    let collapsed = cleaned.split_whitespace().collect::<Vec<_>>().join(" ");
    let mut chars = collapsed.chars();
    match chars.next() {
        Some(first) => format!("{}{}", first.to_uppercase(), chars.as_str()),
        None => "Component".to_owned(),
    }
}

fn format_num(v: f64) -> String {
    let v = if v.abs() < 1e-12 || !v.is_finite() {
        0.0
    } else {
        v
    };
    let rounded = v.round();
    if (v - rounded).abs() < 1e-9 && rounded.abs() <= 9_007_199_254_740_991.0 {
        return format!("{}", rounded as i64);
    }
    let s = format!("{v:.6}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" || trimmed.is_empty() {
        "0".to_owned()
    } else {
        trimmed.to_owned()
    }
}

fn format_vec3(v: [f64; 3]) -> String {
    format!(
        "[{}, {}, {}]",
        format_num(v[0]),
        format_num(v[1]),
        format_num(v[2])
    )
}

fn format_mm_vec3(v: [f64; 3]) -> String {
    format!(
        "[{} mm, {} mm, {} mm]",
        format_num(v[0]),
        format_num(v[1]),
        format_num(v[2])
    )
}

fn clean_vec3(v: [f64; 3]) -> [f64; 3] {
    v.map(|c| if c.abs() < 1e-9 { 0.0 } else { c })
}

fn unit3(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = v[0].hypot(v[1]).hypot(v[2]);
    if n < 1e-12 || !n.is_finite() {
        return None;
    }
    Some(clean_vec3([v[0] / n, v[1] / n, v[2] / n]))
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn ortho_x_for_z(z: [f64; 3]) -> [f64; 3] {
    let z = unit3(z).unwrap_or([0.0, 0.0, 1.0]);
    let reference = if z[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let d = dot3(reference, z);
    let proj = [
        reference[0] - d * z[0],
        reference[1] - d * z[1],
        reference[2] - d * z[2],
    ];
    unit3(proj).unwrap_or([1.0, 0.0, 0.0])
}

fn sanitize_comment_text(raw: &str) -> String {
    raw.chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect::<String>()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

#[derive(Debug, Clone)]
struct MergedParam {
    kind: ParameterType,
    value: f64,
    explicit_type: bool,
    has_fractional: bool,
}

impl MergedParam {
    fn from_passed(p: &PassedParameter) -> Self {
        Self {
            kind: p.kind,
            value: p.value,
            explicit_type: p.explicit_type,
            has_fractional: p.value.fract() != 0.0,
        }
    }

    fn merge(&mut self, incoming: &PassedParameter) {
        self.has_fractional |= incoming.value.fract() != 0.0;
        if !self.explicit_type && incoming.explicit_type {
            self.kind = incoming.kind;
            self.value = incoming.value;
            self.explicit_type = true;
        }
        // Promote Count -> Ratio when any shared use passes a fractional value or Ratio.
        if self.kind == ParameterType::Count
            && (self.has_fractional || incoming.kind == ParameterType::Ratio)
        {
            self.kind = ParameterType::Ratio;
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) struct GeneratedStub {
    pub(crate) file: String,
    pub(crate) components: Vec<String>,
    pub(crate) parameters: Vec<String>,
    pub(crate) frames: Vec<String>,
    pub(crate) source: String,
}

fn format_param_decl(version: LanguageVersion, name: &str, p: &MergedParam) -> String {
    let val = format_num(p.value);
    match (version, p.kind) {
        (LanguageVersion::V3, ParameterType::Length) => format!("  param {name} = {val} mm"),
        (LanguageVersion::V2, ParameterType::Length) => {
            format!("  param {name}: length = {val} mm")
        }
        (LanguageVersion::V3, ParameterType::Angle) => format!("  param {name} = {val} deg"),
        (LanguageVersion::V2, ParameterType::Angle) => {
            format!("  param {name}: angle = {val} deg")
        }
        (_, ParameterType::AngularSpeed) => {
            // A canonical numeric default is unambiguous even when a generated
            // parameter named s is earlier in the stub. Preserve rate precision.
            format!("  param {name}: angular_speed = {}", p.value)
        }
        (LanguageVersion::V3, ParameterType::Mass) => format!("  param {name} = {val} g"),
        (LanguageVersion::V2, ParameterType::Mass) => format!("  param {name}: mass = {val} g"),
        (LanguageVersion::V3, ParameterType::Area) => format!("  param {name} = {} mm2", p.value),
        (LanguageVersion::V2, ParameterType::Area) => {
            format!("  param {name}: area = {} mm2", p.value)
        }
        (LanguageVersion::V3, ParameterType::Volume) => format!("  param {name} = {val} mm3"),
        (LanguageVersion::V2, ParameterType::Volume) => {
            format!("  param {name}: volume = {val} mm3")
        }
        (_, ParameterType::Count) => {
            let int_val = p.value.round() as i64;
            format!("  param {name}: count = {int_val}")
        }
        (_, ParameterType::Ratio) => format!("  param {name}: ratio = {val}"),
    }
}

fn unique_ident(base: &str, reserved: &BTreeSet<String>) -> String {
    if !reserved.contains(base) {
        return base.to_owned();
    }
    for i in 1..10_000 {
        let cand = format!("{base}_{i}");
        if !reserved.contains(&cand) {
            return cand;
        }
    }
    format!("{base}_stub")
}

/// Generate minimal, compilable `.part` stub sources for all non-nested `.part`
/// components referenced by `contract`.
pub(crate) fn generate_stub_sources(
    contract: &AssemblyContract,
    asm_display_path: &Path,
) -> Result<(Vec<GeneratedStub>, Vec<String>), Failure> {
    // Map component base id -> copies so we can detect parent frame sets required by `copies: N`
    // or indexed frame references (`comp.mounts[0]`).
    let mut comp_copies: BTreeMap<String, usize> = BTreeMap::new();
    let mut comp_file: BTreeMap<String, String> = BTreeMap::new();
    for c in &contract.components {
        comp_copies.insert(c.id.clone(), c.copies);
        if !c.nested {
            comp_file.insert(c.id.clone(), c.file.clone());
        }
    }

    // Track per-file frame-set sizes needed by joints (e.g., `parent.mounts` for `copies: 4`
    // or explicit `parent.mounts[2]`).
    let mut frame_set_counts: BTreeMap<(String, String), usize> = BTreeMap::new();
    for j in &contract.joints {
        if let (Some(pc), Some(pf)) = (&j.parent_component, &j.parent_frame) {
            let base_pc = pc.split('[').next().unwrap_or(pc);
            if let Some(file) = comp_file.get(base_pc) {
                if let Some((fname, idx_rest)) = pf.split_once('[') {
                    if let Some(idx_str) = idx_rest.strip_suffix(']')
                        && let Ok(idx) = idx_str.parse::<usize>()
                    {
                        let entry = frame_set_counts
                            .entry((file.clone(), fname.to_owned()))
                            .or_insert(0);
                        *entry = (*entry).max(idx + 1);
                    }
                } else {
                    let child_base = j
                        .child_component
                        .split('[')
                        .next()
                        .unwrap_or(&j.child_component);
                    let indexed_child = j.child_component.contains('[');
                    if !indexed_child
                        && let Some(&copies) = comp_copies.get(child_base)
                        && copies > 1
                    {
                        let entry = frame_set_counts
                            .entry((file.clone(), pf.clone()))
                            .or_insert(0);
                        *entry = (*entry).max(copies);
                    }
                }
            }
        }
        // Also inspect indexed child frame references (e.g. `lid.holes[0]`).
        let child_base = j
            .child_component
            .split('[')
            .next()
            .unwrap_or(&j.child_component);
        if let Some(file) = comp_file.get(child_base)
            && let Some((fname, idx_rest)) = j.child_frame.split_once('[')
            && let Some(idx_str) = idx_rest.strip_suffix(']')
            && let Ok(idx) = idx_str.parse::<usize>()
        {
            let entry = frame_set_counts
                .entry((file.clone(), fname.to_owned()))
                .or_insert(0);
            *entry = (*entry).max(idx + 1);
        }
    }

    struct FileBucket {
        file: String,
        components: Vec<String>,
        params: BTreeMap<String, MergedParam>,
        frames: BTreeSet<String>,
    }

    let mut order: Vec<String> = Vec::new();
    let mut buckets: BTreeMap<String, FileBucket> = BTreeMap::new();
    let mut skipped_nested: Vec<String> = Vec::new();

    for c in &contract.components {
        if c.nested {
            skipped_nested.push(c.file.clone());
            continue;
        }
        if !validate_sibling_filename(&c.file, &[".part"]) {
            return Err(diagnostic(
                asm_display_path,
                "E_INPUT",
                format!(
                    "refusing unsafe sibling component path '{}' (expected a sibling .part filename in the same directory)",
                    c.file
                ),
            ));
        }
        if !buckets.contains_key(&c.file) {
            order.push(c.file.clone());
            buckets.insert(
                c.file.clone(),
                FileBucket {
                    file: c.file.clone(),
                    components: Vec::new(),
                    params: BTreeMap::new(),
                    frames: BTreeSet::new(),
                },
            );
        }
        let bucket = buckets.get_mut(&c.file).unwrap();
        bucket.components.push(c.id.clone());
        for f in &c.required_frames {
            bucket.frames.insert(f.clone());
        }
        for p in &c.passed_parameter_values {
            bucket
                .params
                .entry(p.name.clone())
                .and_modify(|existing| existing.merge(p))
                .or_insert_with(|| MergedParam::from_passed(p));
        }
    }

    let ver_num = match contract.version {
        LanguageVersion::V2 => 2,
        LanguageVersion::V3 => 3,
    };

    let mut stubs = Vec::with_capacity(order.len());
    for file in order {
        let bucket = buckets.remove(&file).unwrap();
        let mut reserved: BTreeSet<String> = BTreeSet::new();
        for k in bucket.params.keys() {
            reserved.insert(k.clone());
        }
        for f in &bucket.frames {
            reserved.insert(f.clone());
        }
        let sketch_name = unique_ident("stub_s", &reserved);
        reserved.insert(sketch_name.clone());
        let profile_name = unique_ident("outline", &reserved);
        reserved.insert(profile_name.clone());
        let body_name = unique_ident("stub_body", &reserved);

        let title = title_from_filename(&bucket.file);
        let mut src = String::new();
        let asm_label = sanitize_comment_text(&contract.name);
        let _ = writeln!(src, "partdown {ver_num}");
        let _ = writeln!(
            src,
            "// Contract stub for assembly \"{asm_label}\" (component(s): {})",
            bucket.components.join(", ")
        );
        let _ = writeln!(src, "part \"{title}\" {{");

        if !bucket.params.is_empty() {
            for (name, p) in &bucket.params {
                let _ = writeln!(src, "{}", format_param_decl(contract.version, name, p));
            }
            src.push('\n');
        }

        let _ = writeln!(
            src,
            "  // Placeholder solid — replace with actual component geometry."
        );
        let _ = writeln!(src, "  sketch {sketch_name} on xy {{");
        let _ = writeln!(src, "    {profile_name} = rect(10 mm, 10 mm)");
        let _ = writeln!(src, "  }}");
        let _ = writeln!(src, "  {body_name} = extrude({sketch_name}, 10 mm)");

        if !bucket.frames.is_empty() {
            src.push('\n');
            let _ = writeln!(
                src,
                "  // Required interface frames from assembly contract:"
            );
            for fname in &bucket.frames {
                if let Some(&count) = frame_set_counts.get(&(bucket.file.clone(), fname.clone())) {
                    let _ = writeln!(
                        src,
                        "  frame {fname} = spin(place(origin: [5 mm, 0 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0]), count: {count}, about: z)"
                    );
                } else {
                    let _ = writeln!(
                        src,
                        "  frame {fname} = place(origin: [0 mm, 0 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0])"
                    );
                }
            }
        }
        let _ = writeln!(src, "}}");

        stubs.push(GeneratedStub {
            file: bucket.file,
            components: bucket.components,
            parameters: bucket.params.keys().cloned().collect(),
            frames: bucket.frames.into_iter().collect(),
            source: src,
        });
    }

    Ok((stubs, skipped_nested))
}

#[derive(Debug)]
struct WrittenStubSummary {
    created: Vec<String>,
    overwritten: Vec<String>,
    skipped: Vec<String>,
    statuses: Vec<(&'static str, GeneratedStub, PathBuf)>,
}

fn write_stubs_to_dir(
    stubs: Vec<GeneratedStub>,
    dir: &Path,
    source_asm: &Path,
    force: bool,
) -> Result<WrittenStubSummary, Failure> {
    let root = dir
        .canonicalize()
        .map_err(|e| diagnostic(dir, "E_OUTPUT", e))?;
    if !root.is_dir() {
        return Err(diagnostic(
            dir,
            "E_OUTPUT",
            "target stub directory is not a directory",
        ));
    }
    let asm_canon = source_asm.canonicalize().ok();

    // Pre-validate every target before writing anything.
    let mut plan: Vec<(GeneratedStub, PathBuf, bool)> = Vec::with_capacity(stubs.len());
    for stub in stubs {
        if !validate_sibling_filename(&stub.file, &[".part"]) {
            return Err(diagnostic(
                source_asm,
                "E_INPUT",
                format!("refusing unsafe sibling component path '{}'", stub.file),
            ));
        }
        let target = root.join(&stub.file);
        if let Some(ref asm_c) = asm_canon
            && target.canonicalize().ok().as_ref() == Some(asm_c)
        {
            return Err(diagnostic(
                &target,
                "E_OUTPUT",
                "refusing to overwrite source assembly file",
            ));
        }
        let exists_regular = match target.symlink_metadata() {
            Ok(meta) => {
                if !meta.is_file() {
                    return Err(diagnostic(
                        &target,
                        "E_OUTPUT",
                        "refusing to replace symlink or non-regular file",
                    ));
                }
                true
            }
            Err(e) if e.kind() == ErrorKind::NotFound => false,
            Err(e) => return Err(diagnostic(&target, "E_OUTPUT", e)),
        };
        plan.push((stub, target, exists_regular));
    }

    let mut created = Vec::new();
    let mut overwritten = Vec::new();
    let mut skipped = Vec::new();
    let mut statuses = Vec::with_capacity(plan.len());

    // Two-phase stage-then-commit so any staging failure cleans up all temp files
    // without leaving a half-written directory.
    enum PlannedAction<'a> {
        Skip(GeneratedStub, PathBuf),
        Write(Pending<'a>, bool, GeneratedStub, PathBuf),
    }

    // Store target paths first so `Pending<'_>` can borrow them cleanly across both phases.
    let target_paths: Vec<PathBuf> = plan.iter().map(|(_, t, _)| t.clone()).collect();
    let mut actions: Vec<PlannedAction<'_>> = Vec::with_capacity(plan.len());

    for ((stub, target, exists_regular), target_ref) in plan.into_iter().zip(&target_paths) {
        if exists_regular && !force {
            actions.push(PlannedAction::Skip(stub, target));
            continue;
        }
        let mut pending = Pending::new_source(target_ref, source_asm, force)?;
        pending.stage(stub.source.as_bytes())?;
        actions.push(PlannedAction::Write(pending, exists_regular, stub, target));
    }

    for action in actions {
        match action {
            PlannedAction::Skip(stub, target) => {
                skipped.push(stub.file.clone());
                statuses.push(("skipped", stub, target));
            }
            PlannedAction::Write(pending, exists_regular, stub, target) => {
                pending.commit()?;
                if exists_regular {
                    overwritten.push(stub.file.clone());
                    statuses.push(("overwritten", stub, target));
                } else {
                    created.push(stub.file.clone());
                    statuses.push(("created", stub, target));
                }
            }
        }
    }

    Ok(WrittenStubSummary {
        created,
        overwritten,
        skipped,
        statuses,
    })
}

/// CLI entry point for `partup new --stubs <FILE.asm> [--force] [--json] [--compact]`.
pub(crate) fn run_new_stubs(
    asm_path: &Path,
    force: bool,
    as_json: bool,
    compact: bool,
    max_import_bytes: Option<u64>,
) -> Result<(), Failure> {
    let source = fs::read_to_string(asm_path).map_err(|e| diagnostic(asm_path, "E_INPUT", e))?;
    if !partup::is_assembly(&source) {
        return Err(diagnostic(
            asm_path,
            "E_INPUT",
            "expected a Partdown assembly (.asm) file for --stubs",
        ));
    }
    let opts = CompileOptions {
        max_import_bytes,
        ..Default::default()
    };
    let contract = partup::inspect_assembly_contract(
        &source,
        asm_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        opts,
    )
    .map_err(|e| diagnostics::model(asm_path, &source, &e))?;

    let (stubs, skipped_nested) = generate_stub_sources(&contract, asm_path)?;
    let dir = match asm_path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let summary = write_stubs_to_dir(stubs, dir, asm_path, force)?;

    if as_json {
        let stub_items: Vec<Value> = summary
            .statuses
            .iter()
            .map(|(status, stub, path)| {
                if compact {
                    json!({
                        "file": stub.file,
                        "status": status,
                        "parameters": stub.parameters,
                        "frames": stub.frames,
                    })
                } else {
                    json!({
                        "file": stub.file,
                        "path": path.to_string_lossy(),
                        "status": status,
                        "components": stub.components,
                        "parameters": stub.parameters,
                        "frames": stub.frames,
                    })
                }
            })
            .collect();
        let payload = json!({
            "ok": true,
            "command": "new",
            "mode": "stubs",
            "assembly": asm_path.to_string_lossy(),
            "version": match contract.version {
                LanguageVersion::V2 => 2,
                LanguageVersion::V3 => 3,
            },
            "created": summary.created,
            "overwritten": summary.overwritten,
            "skipped": summary.skipped,
            "skipped_nested": skipped_nested,
            "stubs": stub_items,
            "warnings": [],
        });
        println!("{payload}");
        return Ok(());
    }

    let style = Style::stdout();
    for (status, stub, _) in &summary.statuses {
        match *status {
            "created" => println!(
                "{} {} ({} param(s), {} frame(s))",
                style.bold_green("created"),
                stub.file,
                stub.parameters.len(),
                stub.frames.len()
            ),
            "overwritten" => println!(
                "{} {} ({} param(s), {} frame(s))",
                style.bold_cyan("overwritten"),
                stub.file,
                stub.parameters.len(),
                stub.frames.len()
            ),
            _ => println!(
                "{} {} (already exists; use --force to overwrite)",
                style.dim("skipped"),
                stub.file
            ),
        }
    }
    if summary.statuses.is_empty() {
        println!(
            "no non-nested .part components referenced in {}",
            asm_path.display()
        );
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Session & MCP operation: `scaffold_stubs`
// ---------------------------------------------------------------------------

fn stub_usage_error(msg: impl Into<String>, request_id: Option<&str>) -> SessionReply {
    let mut payload = json!({
        "ok": false,
        "op": "scaffold_stubs",
        "warnings": [],
        "errors": [{
            "file": Value::Null,
            "code": "E_USAGE",
            "message": msg.into(),
            "line": Value::Null,
            "column": Value::Null,
        }],
    });
    if let Some(req) = request_id
        && let Some(m) = payload.as_object_mut()
    {
        m.insert("request_id".into(), json!(req));
    }
    SessionReply {
        payload,
        images: Vec::new(),
    }
}

fn stub_failure_reply(errors: Failure, request_id: Option<&str>) -> SessionReply {
    let mut payload = json!({
        "ok": false,
        "op": "scaffold_stubs",
        "warnings": [],
        "errors": errors,
    });
    if let Some(req) = request_id
        && let Some(m) = payload.as_object_mut()
    {
        m.insert("request_id".into(), json!(req));
    }
    SessionReply {
        payload,
        images: Vec::new(),
    }
}

fn parse_opt_str<'a>(map: &'a Map<String, Value>, key: &str) -> Result<Option<&'a str>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.as_str())),
        Some(_) => Err(format!("'{key}' must be a string")),
    }
}

fn parse_opt_bool(map: &Map<String, Value>, key: &str) -> Result<Option<bool>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(b)) => Ok(Some(*b)),
        Some(_) => Err(format!("'{key}' must be a boolean")),
    }
}

fn parse_overrides(val: Option<&Value>) -> Result<BTreeMap<String, f64>, String> {
    let mut out = BTreeMap::new();
    let Some(v) = val else { return Ok(out) };
    if v.is_null() {
        return Ok(out);
    }
    let Some(obj) = v.as_object() else {
        return Err("'overrides' must be a JSON object mapping parameter names to numbers".into());
    };
    for (k, val) in obj {
        let Some(n) = val.as_f64().filter(|n| n.is_finite()) else {
            return Err(format!("override '{k}' must be a finite number"));
        };
        out.insert(k.clone(), n);
    }
    Ok(out)
}

/// Session and MCP handler for `scaffold_stubs`.
pub(crate) fn op_scaffold_stubs(params: &Value, max_import_bytes: Option<u64>) -> SessionReply {
    let Some(obj) = params.as_object() else {
        return stub_usage_error("params must be a JSON object", None);
    };
    let request_id = match parse_opt_str(obj, "request_id") {
        Ok(v) => v.map(str::to_owned),
        Err(e) => return stub_usage_error(e, None),
    };
    let req_ref = request_id.as_deref();
    let path_buf = match parse_opt_str(obj, "path") {
        Ok(v) => v.map(PathBuf::from),
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let source_inline = match parse_opt_str(obj, "source") {
        Ok(v) => v.map(str::to_owned),
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let directory = match parse_opt_str(obj, "directory") {
        Ok(Some(d)) => Some(PathBuf::from(d)),
        Ok(None) => match parse_opt_str(obj, "base_dir") {
            Ok(v) => v.map(PathBuf::from),
            Err(e) => return stub_usage_error(e, req_ref),
        },
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let dry_run_opt = match parse_opt_bool(obj, "dry_run") {
        Ok(v) => v,
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let write_opt = match parse_opt_bool(obj, "write") {
        Ok(v) => v,
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let force = match parse_opt_bool(obj, "force") {
        Ok(v) => v.unwrap_or(false),
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let compact = match parse_opt_bool(obj, "compact") {
        Ok(v) => v.unwrap_or(true),
        Err(e) => return stub_usage_error(e, req_ref),
    };
    let overrides = match parse_overrides(obj.get("overrides")) {
        Ok(v) => v,
        Err(e) => return stub_usage_error(e, req_ref),
    };

    if let (Some(dr), Some(wr)) = (dry_run_opt, write_opt)
        && dr == wr
    {
        return stub_usage_error(
            "'dry_run' and 'write' cannot both be set to the same value",
            req_ref,
        );
    }
    let do_write = match (write_opt, dry_run_opt) {
        (Some(wr), _) => wr,
        (None, Some(dr)) => !dr,
        (None, None) => false, // safe default: dry-run returning generated `{ file, source }`
    };

    let (anchor, src, display_path, target_dir) = match (path_buf.as_deref(), source_inline) {
        (Some(p), Some(src)) => {
            let dir = directory.clone().unwrap_or_else(|| {
                p.parent()
                    .filter(|d| !d.as_os_str().is_empty())
                    .unwrap_or_else(|| Path::new("."))
                    .to_path_buf()
            });
            (p.to_path_buf(), src, p.to_path_buf(), Some(dir))
        }
        (Some(p), None) => match fs::read_to_string(p) {
            Ok(src) => {
                let dir = directory.clone().unwrap_or_else(|| {
                    p.parent()
                        .filter(|d| !d.as_os_str().is_empty())
                        .unwrap_or_else(|| Path::new("."))
                        .to_path_buf()
                });
                (p.to_path_buf(), src, p.to_path_buf(), Some(dir))
            }
            Err(e) => return stub_failure_reply(diagnostic(p, "E_INPUT", e), req_ref),
        },
        (None, Some(src)) => {
            let dir = directory.clone();
            if do_write && dir.is_none() {
                return stub_usage_error(
                    "writing stubs from inline 'source' requires 'directory' (or 'base_dir')",
                    req_ref,
                );
            }
            if let Some(ref d) = dir
                && !d.is_dir()
            {
                return stub_usage_error(
                    format!("'directory' is not an existing directory: {}", d.display()),
                    req_ref,
                );
            }
            let anchor = dir.clone().unwrap_or_else(std::env::temp_dir);
            (anchor, src, PathBuf::from("<inline.asm>"), dir)
        }
        (None, None) => return stub_usage_error("expected 'path' or 'source'", req_ref),
    };

    if !partup::is_assembly(&src) {
        return stub_failure_reply(
            diagnostic(
                &display_path,
                "E_INPUT",
                "expected a Partdown assembly (.asm) document for scaffold_stubs",
            ),
            req_ref,
        );
    }

    let contract = match partup::inspect_assembly_contract(
        &src,
        &anchor,
        &overrides,
        &BTreeMap::new(),
        CompileOptions {
            max_import_bytes,
            ..Default::default()
        },
    ) {
        Ok(c) => c,
        Err(e) => {
            return stub_failure_reply(diagnostics::model(&display_path, &src, &e), req_ref);
        }
    };

    let (stubs, skipped_nested) = match generate_stub_sources(&contract, &display_path) {
        Ok(s) => s,
        Err(errs) => return stub_failure_reply(errs, req_ref),
    };

    let version_num = match contract.version {
        LanguageVersion::V2 => 2,
        LanguageVersion::V3 => 3,
    };

    if !do_write {
        let stub_items: Vec<Value> = stubs
            .iter()
            .map(|s| {
                if compact {
                    json!({
                        "file": s.file,
                        "parameters": s.parameters,
                        "frames": s.frames,
                        "source": s.source,
                    })
                } else {
                    json!({
                        "file": s.file,
                        "components": s.components,
                        "parameters": s.parameters,
                        "frames": s.frames,
                        "source": s.source,
                    })
                }
            })
            .collect();
        let mut payload = json!({
            "ok": true,
            "op": "scaffold_stubs",
            "assembly": display_path.to_string_lossy(),
            "version": version_num,
            "dry_run": true,
            "created": [],
            "overwritten": [],
            "skipped": [],
            "skipped_nested": skipped_nested,
            "stubs": stub_items,
            "warnings": [],
        });
        if let Some(req) = req_ref
            && let Some(m) = payload.as_object_mut()
        {
            m.insert("request_id".into(), json!(req));
        }
        return SessionReply {
            payload,
            images: Vec::new(),
        };
    }

    let Some(dir) = target_dir else {
        return stub_usage_error("missing target 'directory' for writing stubs", req_ref);
    };
    let source_anchor = path_buf.as_deref().unwrap_or(display_path.as_path());
    let summary = match write_stubs_to_dir(stubs, &dir, source_anchor, force) {
        Ok(s) => s,
        Err(errs) => return stub_failure_reply(errs, req_ref),
    };

    let stub_items: Vec<Value> = summary
        .statuses
        .iter()
        .map(|(status, s, path)| {
            if compact {
                json!({
                    "file": s.file,
                    "status": status,
                    "parameters": s.parameters,
                    "frames": s.frames,
                })
            } else {
                json!({
                    "file": s.file,
                    "path": path.to_string_lossy(),
                    "status": status,
                    "components": s.components,
                    "parameters": s.parameters,
                    "frames": s.frames,
                    "source": s.source,
                })
            }
        })
        .collect();
    let mut payload = json!({
        "ok": true,
        "op": "scaffold_stubs",
        "assembly": display_path.to_string_lossy(),
        "directory": dir.to_string_lossy(),
        "version": version_num,
        "dry_run": false,
        "created": summary.created,
        "overwritten": summary.overwritten,
        "skipped": summary.skipped,
        "skipped_nested": skipped_nested,
        "stubs": stub_items,
        "warnings": [],
    });
    if let Some(req) = req_ref
        && let Some(m) = payload.as_object_mut()
    {
        m.insert("request_id".into(), json!(req));
    }
    SessionReply {
        payload,
        images: Vec::new(),
    }
}

// ---------------------------------------------------------------------------
// COTS STEP wrapper generation: `partup new OUT.part --wrap COTS.step`
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct MergedCylinder {
    center_mm: [f64; 3],
    axis: [f64; 3],
    radius_mm: f64,
    axial_span_mm: [f64; 2],
    area_mm2: f64,
    sense: &'static str,
}

fn point_to_axis_dist(p: [f64; 3], q: [f64; 3], axis: [f64; 3]) -> f64 {
    let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    let proj = dot3(d, axis);
    let perp = [
        d[0] - proj * axis[0],
        d[1] - proj * axis[1],
        d[2] - proj * axis[2],
    ];
    perp[0].hypot(perp[1]).hypot(perp[2])
}

/// Merge split coaxial cylindrical faces (e.g. two 180° half-cylinders of a single
/// bore or shaft) into one deterministic cylinder entry.
fn merge_cylinders(raw: &[partup::CylinderInfo]) -> Vec<MergedCylinder> {
    let mut merged: Vec<MergedCylinder> = Vec::new();
    for cyl in raw {
        let axis = unit3(cyl.axis).unwrap_or([0.0, 0.0, 1.0]);
        let mut matched = false;
        for existing in &mut merged {
            let dot = dot3(existing.axis, axis);
            if existing.sense != cyl.sense
                || (existing.radius_mm - cyl.radius_mm).abs() > 1e-3
                || dot.abs() < 1.0 - 1e-4
                || point_to_axis_dist(existing.center_mm, cyl.center_mm, existing.axis) > 1e-3
            {
                continue;
            }
            // Express incoming axial span along `existing.axis` even if `axis` is antiparallel.
            let span = if dot < 0.0 {
                [-cyl.axial_span_mm[1], -cyl.axial_span_mm[0]]
            } else {
                cyl.axial_span_mm
            };
            if span[0] > existing.axial_span_mm[1] + 1e-2
                || span[1] < existing.axial_span_mm[0] - 1e-2
            {
                continue;
            }
            existing.area_mm2 += cyl.area_mm2;
            existing.axial_span_mm[0] = existing.axial_span_mm[0].min(span[0]);
            existing.axial_span_mm[1] = existing.axial_span_mm[1].max(span[1]);
            // Recompute midpoint along canonical axis.
            let proj = dot3(existing.center_mm, existing.axis);
            let base = [
                existing.center_mm[0] - proj * existing.axis[0],
                existing.center_mm[1] - proj * existing.axis[1],
                existing.center_mm[2] - proj * existing.axis[2],
            ];
            let mid_t = 0.5 * (existing.axial_span_mm[0] + existing.axial_span_mm[1]);
            existing.center_mm = clean_vec3([
                base[0] + existing.axis[0] * mid_t,
                base[1] + existing.axis[1] * mid_t,
                base[2] + existing.axis[2] * mid_t,
            ]);
            matched = true;
            break;
        }
        if !matched {
            merged.push(MergedCylinder {
                center_mm: clean_vec3(cyl.center_mm),
                axis,
                radius_mm: cyl.radius_mm,
                axial_span_mm: cyl.axial_span_mm,
                area_mm2: cyl.area_mm2,
                sense: cyl.sense,
            });
        }
    }
    merged.sort_by(|a, b| {
        b.area_mm2
            .total_cmp(&a.area_mm2)
            .then_with(|| b.radius_mm.total_cmp(&a.radius_mm))
            .then_with(|| a.sense.cmp(b.sense))
            .then_with(|| a.center_mm[0].total_cmp(&b.center_mm[0]))
            .then_with(|| a.center_mm[1].total_cmp(&b.center_mm[1]))
            .then_with(|| a.center_mm[2].total_cmp(&b.center_mm[2]))
    });
    merged.truncate(MAX_CYLINDER_FRAMES);
    merged
}

fn cardinal_plane_name(normal: [f64; 3]) -> Option<&'static str> {
    const EPS: f64 = 1e-3;
    if (normal[2] + 1.0).abs() < EPS && normal[0].abs() < EPS && normal[1].abs() < EPS {
        Some("mount_bottom")
    } else if (normal[2] - 1.0).abs() < EPS && normal[0].abs() < EPS && normal[1].abs() < EPS {
        Some("mount_top")
    } else if (normal[0] + 1.0).abs() < EPS && normal[1].abs() < EPS && normal[2].abs() < EPS {
        Some("mount_left")
    } else if (normal[0] - 1.0).abs() < EPS && normal[1].abs() < EPS && normal[2].abs() < EPS {
        Some("mount_right")
    } else if (normal[1] + 1.0).abs() < EPS && normal[0].abs() < EPS && normal[2].abs() < EPS {
        Some("mount_front")
    } else if (normal[1] - 1.0).abs() < EPS && normal[0].abs() < EPS && normal[2].abs() < EPS {
        Some("mount_back")
    } else {
        None
    }
}

/// CLI entry point for `partup new <OUT.part> --wrap <COTS.step> [--v3] [--force] [--json] [--compact]`.
pub(crate) fn run_new_wrap(
    out_path: &Path,
    step_path: &Path,
    v3: bool,
    force: bool,
    as_json: bool,
    compact: bool,
    max_import_bytes: Option<u64>,
) -> Result<(), Failure> {
    let out_lower = out_path.to_string_lossy().to_ascii_lowercase();
    if !(out_lower.ends_with(".part") || out_lower.ends_with(".part.txt")) {
        return Err(diagnostic(
            out_path,
            "E_INPUT",
            "output file for `partup new --wrap` must have a .part extension",
        ));
    }

    let out_dir_raw = match out_path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let out_dir = out_dir_raw
        .canonicalize()
        .map_err(|e| diagnostic(out_path, "E_OUTPUT", e))?;
    if !out_dir.is_dir() {
        return Err(diagnostic(
            out_path,
            "E_OUTPUT",
            "output parent path is not a directory",
        ));
    }

    let step_canon = step_path
        .canonicalize()
        .map_err(|e| diagnostic(step_path, "E_INPUT", e))?;
    if !step_canon.is_file() {
        return Err(diagnostic(
            step_path,
            "E_INPUT",
            "STEP path is not a regular file",
        ));
    }
    let step_dir = step_canon
        .parent()
        .ok_or_else(|| diagnostic(step_path, "E_INPUT", "missing STEP parent directory"))?;
    let step_file_name = step_path
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| diagnostic(step_path, "E_INPUT", "invalid UTF-8 STEP filename"))?;

    let sibling_matches =
        out_dir.join(step_file_name).canonicalize().ok().as_ref() == Some(&step_canon);
    if step_dir != out_dir || !sibling_matches {
        return Err(diagnostic(
            step_path,
            "E_INPUT",
            format!(
                "Partdown import(\"...\") requires the STEP file to be a sibling in the same directory as '{}'. Copy '{}' into '{}' first, or write the wrapper inside '{}'.",
                out_path.display(),
                step_path.display(),
                out_dir.display(),
                step_dir.display(),
            ),
        ));
    }
    if !validate_sibling_filename(step_file_name, &[".step", ".stp"])
        || step_file_name.contains(['"', '\\'])
    {
        return Err(diagnostic(
            step_path,
            "E_INPUT",
            format!(
                "invalid sibling STEP filename '{step_file_name}' (Partdown import requires a lowercase '.step' or '.stp' filename in the same directory without quotes or path separators)"
            ),
        ));
    }

    // Check output collision/overwrite early before loading heavy STEP geometry.
    let pending = Pending::new_source(out_path, step_path, force)?;

    let bytes = read_step_file(step_path, max_import_bytes)?;
    let loaded = partup::load_step(&bytes, step_file_name)
        .map_err(|e| diagnostic(step_path, "E_MODEL", e))?;
    let meas = loaded.measurements();
    let report = loaded.inspect(&InspectOptions {
        planes: true,
        cylinders: true,
        ..Default::default()
    });

    let mut planes = report.planes.unwrap_or_default();
    planes.sort_by(|a, b| {
        b.total_area_mm2
            .total_cmp(&a.total_area_mm2)
            .then_with(|| a.normal[2].total_cmp(&b.normal[2]))
            .then_with(|| a.normal[1].total_cmp(&b.normal[1]))
            .then_with(|| a.normal[0].total_cmp(&b.normal[0]))
            .then_with(|| a.offset_mm.total_cmp(&b.offset_mm))
    });
    planes.truncate(MAX_PLANAR_FRAMES);

    let cylinders = merge_cylinders(&report.cylinders.unwrap_or_default());

    let ver_num = if v3 { 3 } else { 2 };
    let title = title_from_filename(
        out_path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("Component"),
    );

    let mut src = String::new();
    let mut frame_records: Vec<Value> = Vec::new();

    let _ = writeln!(src, "partdown {ver_num}");
    let _ = writeln!(
        src,
        "// COTS STEP wrapper for \"{step_file_name}\" (bbox: {} x {} x {} mm, {} face(s), {} solid(s))",
        format_num(meas.dimensions[0]),
        format_num(meas.dimensions[1]),
        format_num(meas.dimensions[2]),
        loaded.faces(),
        meas.solids,
    );
    let _ = writeln!(
        src,
        "// BBox min: {}  max: {}",
        format_mm_vec3(meas.bbox_min),
        format_mm_vec3(meas.bbox_max)
    );
    let _ = writeln!(src, "part \"{title}\" {{");
    let _ = writeln!(src, "  stock = import(\"{step_file_name}\")");
    src.push('\n');

    // 1. Origin frame
    let _ = writeln!(src, "  // Component origin frame");
    let _ = writeln!(
        src,
        "  frame origin_frame = place(origin: [0 mm, 0 mm, 0 mm], z: [0, 0, 1], x: [1, 0, 0])"
    );
    frame_records.push(json!({
        "name": "origin_frame",
        "kind": "origin",
        "origin_mm": [0.0, 0.0, 0.0],
        "z": [0.0, 0.0, 1.0],
        "x": [1.0, 0.0, 0.0],
    }));

    // 2. Dominant planar mounting faces
    let mut used_names: BTreeSet<String> = BTreeSet::from(["origin_frame".to_owned()]);
    let mut extra_plane_idx = 0usize;
    if !planes.is_empty() {
        src.push('\n');
        let _ = writeln!(
            src,
            "  // Dominant planar mounting faces (outward +Z normal):"
        );
        for p in &planes {
            let n = unit3(p.normal).unwrap_or([0.0, 0.0, 1.0]);
            let mid = [
                0.5 * (p.bbox_min_mm[0] + p.bbox_max_mm[0]),
                0.5 * (p.bbox_min_mm[1] + p.bbox_max_mm[1]),
                0.5 * (p.bbox_min_mm[2] + p.bbox_max_mm[2]),
            ];
            let delta = p.offset_mm - dot3(mid, n);
            let origin = clean_vec3([
                mid[0] + n[0] * delta,
                mid[1] + n[1] * delta,
                mid[2] + n[2] * delta,
            ]);
            let x = ortho_x_for_z(n);

            let name = if let Some(cardinal) = cardinal_plane_name(n)
                && used_names.insert(cardinal.to_owned())
            {
                cardinal.to_owned()
            } else {
                loop {
                    extra_plane_idx += 1;
                    let cand = format!("mount_face_{extra_plane_idx}");
                    if used_names.insert(cand.clone()) {
                        break cand;
                    }
                }
            };

            let _ = writeln!(
                src,
                "  // Plane: outward normal {}, area {:.2} mm²",
                format_vec3(n),
                p.total_area_mm2
            );
            let _ = writeln!(
                src,
                "  frame {name} = place(origin: {}, z: {}, x: {})",
                format_mm_vec3(origin),
                format_vec3(n),
                format_vec3(x)
            );
            frame_records.push(if compact {
                json!({
                    "name": name,
                    "kind": "plane",
                    "origin_mm": origin,
                    "z": n,
                    "area_mm2": (p.total_area_mm2 * 100.0).round() / 100.0,
                })
            } else {
                json!({
                    "name": name,
                    "kind": "plane",
                    "origin_mm": origin,
                    "z": n,
                    "x": x,
                    "area_mm2": p.total_area_mm2,
                })
            });
        }
    }

    // 3. Dominant cylindrical bores and shafts
    if !cylinders.is_empty() {
        src.push('\n');
        let _ = writeln!(src, "  // Dominant cylindrical bores and shafts:");
        let mut bore_idx = 0usize;
        let mut shaft_idx = 0usize;
        for c in &cylinders {
            let is_bore = c.sense == "concave";
            let name = loop {
                let cand = if is_bore {
                    bore_idx += 1;
                    format!("bore_{bore_idx}")
                } else {
                    shaft_idx += 1;
                    format!("shaft_{shaft_idx}")
                };
                if used_names.insert(cand.clone()) {
                    break cand;
                }
            };
            let x = ortho_x_for_z(c.axis);
            let diameter = 2.0 * c.radius_mm;
            let span_len = (c.axial_span_mm[1] - c.axial_span_mm[0]).abs();
            let kind_label = if is_bore {
                "Concave bore"
            } else {
                "Convex shaft"
            };
            let _ = writeln!(
                src,
                "  // {kind_label}: Ø{} mm, axial span [{}, {}] mm (len {} mm)",
                format_num(diameter),
                format_num(c.axial_span_mm[0]),
                format_num(c.axial_span_mm[1]),
                format_num(span_len),
            );
            let _ = writeln!(
                src,
                "  frame {name} = place(origin: {}, z: {}, x: {})",
                format_mm_vec3(c.center_mm),
                format_vec3(c.axis),
                format_vec3(x)
            );
            frame_records.push(if compact {
                json!({
                    "name": name,
                    "kind": if is_bore { "bore" } else { "shaft" },
                    "origin_mm": c.center_mm,
                    "z": c.axis,
                    "diameter_mm": (diameter * 1000.0).round() / 1000.0,
                    "axial_span_mm": c.axial_span_mm,
                })
            } else {
                json!({
                    "name": name,
                    "kind": if is_bore { "bore" } else { "shaft" },
                    "origin_mm": c.center_mm,
                    "z": c.axis,
                    "x": x,
                    "diameter_mm": diameter,
                    "axial_span_mm": c.axial_span_mm,
                    "area_mm2": c.area_mm2,
                    "sense": c.sense,
                })
            });
        }
    }

    let _ = writeln!(src, "}}");

    pending.publish(src.as_bytes())?;

    if as_json {
        let payload = json!({
            "ok": true,
            "command": "new",
            "mode": "wrap",
            "output": out_path.to_string_lossy(),
            "step_file": step_file_name,
            "version": ver_num,
            "dimensions_mm": meas.dimensions,
            "bbox_min_mm": meas.bbox_min,
            "bbox_max_mm": meas.bbox_max,
            "solids": meas.solids,
            "faces": loaded.faces(),
            "frames": frame_records,
            "warnings": loaded.warnings(),
        });
        println!("{payload}");
        return Ok(());
    }

    let style = Style::stdout();
    println!(
        "{} {} (wrapping \"{}\", {} frame(s): 1 origin, {} plane(s), {} cylinder(s))",
        style.bold_green("created"),
        out_path.display(),
        step_file_name,
        frame_records.len(),
        planes.len(),
        cylinders.len()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merge_cylinders_handles_antiparallel_split_halves() {
        let half_a = partup::CylinderInfo {
            face_id: 0,
            center_mm: [10.0, 0.0, 5.0],
            axis: [0.0, 0.0, 1.0],
            radius_mm: 4.0,
            axial_span_mm: [0.0, 10.0],
            area_mm2: 125.0,
            bbox_min_mm: [6.0, -4.0, 0.0],
            bbox_max_mm: [14.0, 4.0, 10.0],
            sense: "concave",
        };
        let half_b = partup::CylinderInfo {
            face_id: 1,
            center_mm: [10.0, 0.0, 7.0],
            axis: [0.0, 0.0, -1.0],
            radius_mm: 4.0,
            axial_span_mm: [-12.0, -2.0], // same world z=[2, 12] along -Z
            area_mm2: 125.0,
            bbox_min_mm: [6.0, -4.0, 2.0],
            bbox_max_mm: [14.0, 4.0, 12.0],
            sense: "concave",
        };
        let merged = merge_cylinders(&[half_a, half_b]);
        assert_eq!(merged.len(), 1, "antiparallel coaxial halves must merge");
        assert!((merged[0].axial_span_mm[0] - 0.0).abs() < 1e-9);
        assert!((merged[0].axial_span_mm[1] - 12.0).abs() < 1e-9);
        assert!((merged[0].center_mm[2] - 6.0).abs() < 1e-9);
        assert!((merged[0].area_mm2 - 250.0).abs() < 1e-9);
    }
}
