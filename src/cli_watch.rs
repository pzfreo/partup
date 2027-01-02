//! `partup new` project scaffolding and `--watch` incremental live-rebuild mode.

use crate::{
    BuildFormat, MassInfo, Options, audit_options_from, cli_audit,
    cli_style::{Style, did_you_mean_suffix},
    diagnostics::{self, Failure, diagnostic},
    is_step_path, is_stl_path, mass_from_assembly, mass_from_model, output, read_step_file,
    read_stl_file, verify_exported_step,
};
use serde_json::json;
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    fs,
    io::{ErrorKind, Read, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

const DEFAULT_POLL_INTERVAL: Duration = Duration::from_millis(250);
const MAX_HASH_FILE_BYTES: u64 = 2 * 1024 * 1024;
const MAX_WATCHED_FILES: usize = 64;
static NEW_STAGE_SEQ: AtomicU64 = AtomicU64::new(0);

const FACETS_WARNING: &str = "faceted geometry. Sculpts and reconstructed STL surfaces are approximate. Check fits and small features before manufacture.";

fn title_from_path(path: &Path) -> String {
    let raw = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Part")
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
        None => "Part".to_owned(),
    }
}

fn starter_template_v2(title: &str) -> String {
    format!(
        "partdown 2\n\
         part \"{title}\" {{\n\
             param width: length = 40 in 16..200 \"Width\"\n\
             param height: length = 24 in 12..120 \"Height\"\n\
             param thick: length = 6 in 2..40 \"Thickness\"\n\
             param hole_d: length = 5 in 2..12 \"Hole diameter\"\n\
         \n\
             let pitch = width - 14\n\
             let holes = [[-pitch / 2, 0], [pitch / 2, 0]]\n\
         \n\
             sketch base on xy {{\n\
                 outline = rect(width, height, corner: 3)\n\
             }}\n\
             body = extrude(base, thick)\n\
             bores = hole(body.top, at: holes, d: hole_d)\n\
             edge_break = fillet(edges(body.top), 0.8)\n\
         }}\n"
    )
}

fn starter_template_v3(title: &str) -> String {
    format!(
        "partdown 3\n\
         part \"{title}\" {{\n\
             param width = 40 mm in 16..200 mm \"Width\"\n\
             param height = 24 mm in 12..120 mm \"Height\"\n\
             param thick = 6 mm in 2..40 mm \"Thickness\"\n\
             param hole_d = 5 mm in 2..12 mm \"Hole diameter\"\n\
         \n\
             material \"6061-T6\" (density: 2.7 g/cm3)\n\
         \n\
             let pitch = width - 14 mm\n\
             let holes = [[-pitch / 2, 0], [pitch / 2, 0]]\n\
         \n\
             sketch base on xy {{\n\
                 outline = rect(width, height, corner: 3 mm)\n\
             }}\n\
             body = extrude(base, thick)\n\
             bores = hole(body.top, at: holes, d: hole_d)\n\
             edge_break = fillet(edges(body.top), 0.8 mm)\n\
             check size.x <= 200 mm\n\
             check min_wall >= 2 mm\n\
         }}\n"
    )
}

/// Write a new starter `.part` file (or bundled `.part`/`.asm` example with sibling
/// `.part` dependencies) safely without overwriting existing files unless `force` is set.
pub fn run_new(
    path: &Path,
    v3: bool,
    from_example: Option<&str>,
    examples: &[(&str, &str)],
    force: bool,
    as_json: bool,
) -> Result<(), Failure> {
    let lower_out = path.to_string_lossy().to_ascii_lowercase();
    if [".step", ".stp", ".stl"]
        .iter()
        .any(|ext| lower_out.ends_with(ext))
    {
        return Err(diagnostic(
            path,
            "E_OUTPUT",
            "refusing to write a Partdown file over a STEP/STL geometry asset",
        ));
    }
    let out_is_asm = lower_out.ends_with(".asm") || lower_out.ends_with(".asm.txt");
    let out_is_part = lower_out.ends_with(".part") || lower_out.ends_with(".part.txt");

    let (contents, example_is_asm) = if let Some(example_name) = from_example {
        let Some((_, source)) = examples.iter().find(|(n, _)| *n == example_name) else {
            let names: Vec<&str> = examples.iter().map(|(n, _)| *n).collect();
            let suggestion = did_you_mean_suffix(example_name, names.iter().copied());
            return Err(diagnostic(
                path,
                "E_INPUT",
                format!(
                    "unknown example '{example_name}'{suggestion}. Run 'partup example' to list names"
                ),
            ));
        };
        let is_asm = partup::is_assembly(source);
        if is_asm && out_is_part {
            return Err(diagnostic(
                path,
                "E_INPUT",
                format!(
                    "example '{example_name}' is an assembly (.asm) and cannot be written to a .part file; use a .asm output path"
                ),
            ));
        }
        if !is_asm && out_is_asm {
            return Err(diagnostic(
                path,
                "E_INPUT",
                format!(
                    "example '{example_name}' is a part (.part) and cannot be written to an .asm file; use a .part output path"
                ),
            ));
        }
        ((*source).to_owned(), is_asm)
    } else {
        if out_is_asm {
            return Err(diagnostic(
                path,
                "E_INPUT",
                "starter templates are .part files; use a .part path or `--from <assembly_example>` for .asm files",
            ));
        }
        let title = title_from_path(path);
        let src = if v3 {
            starter_template_v3(&title)
        } else {
            starter_template_v2(&title)
        };
        (src, false)
    };

    match path.symlink_metadata() {
        Ok(meta) => {
            // Check non-regular files (directories, symlinks, FIFOs) BEFORE suggesting --force.
            if !meta.is_file() {
                return Err(diagnostic(
                    path,
                    "E_OUTPUT",
                    "refusing to replace non-regular file",
                ));
            }
            if !force {
                return Err(diagnostic(
                    path,
                    "E_EXISTS",
                    "file already exists (use --force to replace)",
                ));
            }
        }
        Err(e) if e.kind() == ErrorKind::NotFound => {}
        Err(e) => return Err(diagnostic(path, "E_OUTPUT", e)),
    }

    // If scaffolding a bundled assembly example, resolve any bundled sibling `.part`
    // files referenced by its contract and stage them atomically into the same directory.
    let mut sibling_targets: Vec<(String, PathBuf, &str, bool)> = Vec::new();
    let mut siblings_skipped: Vec<String> = Vec::new();
    if example_is_asm {
        let parent_dir = match path.parent() {
            Some(p) if !p.as_os_str().is_empty() => p,
            _ => Path::new("."),
        };
        let root = parent_dir
            .canonicalize()
            .map_err(|e| diagnostic(path, "E_OUTPUT", e))?;
        if let Ok(contract) = partup::inspect_assembly_contract(
            &contents,
            &root,
            &BTreeMap::new(),
            &BTreeMap::new(),
            partup::CompileOptions::default(),
        ) {
            let mut seen = BTreeSet::new();
            for comp in &contract.components {
                if comp.nested || !seen.insert(comp.file.clone()) {
                    continue;
                }
                let Some(stem) = comp.file.strip_suffix(".part") else {
                    continue;
                };
                if !crate::cli_stubs::validate_sibling_filename(&comp.file, &[".part"]) {
                    continue;
                }
                let Some((_, sib_src)) = examples.iter().find(|(n, _)| *n == stem) else {
                    continue;
                };
                let sib_path = root.join(&comp.file);
                match sib_path.symlink_metadata() {
                    Ok(meta) => {
                        if !meta.is_file() {
                            return Err(diagnostic(
                                &sib_path,
                                "E_OUTPUT",
                                "refusing to replace symlink or non-regular sibling file",
                            ));
                        }
                        if !force {
                            siblings_skipped.push(comp.file.clone());
                            continue;
                        }
                        sibling_targets.push((comp.file.clone(), sib_path, *sib_src, true));
                    }
                    Err(e) if e.kind() == ErrorKind::NotFound => {
                        sibling_targets.push((comp.file.clone(), sib_path, *sib_src, false));
                    }
                    Err(e) => return Err(diagnostic(&sib_path, "E_OUTPUT", e)),
                }
            }
        }
    }

    // Two-phase stage sibling `.part` files first so any failure rolls back before writing `path`.
    let sib_paths: Vec<PathBuf> = sibling_targets
        .iter()
        .map(|(_, p, _, _)| p.clone())
        .collect();
    let mut staged_siblings: Vec<(output::Pending<'_>, String)> =
        Vec::with_capacity(sibling_targets.len());
    for ((file, _, sib_src, _), sib_path_ref) in sibling_targets.iter().zip(&sib_paths) {
        let mut pending = output::Pending::new_source(sib_path_ref, path, force)?;
        pending.stage(sib_src.as_bytes())?;
        staged_siblings.push((pending, file.clone()));
    }

    if force {
        // Stage beside target and rename atomically.
        let mut staged = None;
        for _ in 0..64 {
            let seq = NEW_STAGE_SEQ.fetch_add(1, Ordering::Relaxed);
            let tmp = path.with_file_name(format!(".partup-new-{}-{seq}.tmp", std::process::id()));
            if tmp == path {
                continue;
            }
            match fs::File::create_new(&tmp) {
                Ok(mut f) => {
                    if let Err(e) = f.write_all(contents.as_bytes()).and_then(|_| f.sync_all()) {
                        let _ = fs::remove_file(&tmp);
                        return Err(diagnostic(path, "E_OUTPUT", e));
                    }
                    staged = Some(tmp);
                    break;
                }
                Err(e) if e.kind() == ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(diagnostic(path, "E_OUTPUT", e)),
            }
        }
        let Some(tmp) = staged else {
            return Err(diagnostic(path, "E_OUTPUT", "cannot stage new file"));
        };
        if let Err(e) = fs::rename(&tmp, path) {
            let _ = fs::remove_file(&tmp);
            return Err(diagnostic(path, "E_OUTPUT", e));
        }
    } else {
        let mut f = fs::File::create_new(path).map_err(|e| {
            if e.kind() == ErrorKind::AlreadyExists {
                diagnostic(
                    path,
                    "E_EXISTS",
                    "file already exists (use --force to replace)",
                )
            } else {
                diagnostic(path, "E_OUTPUT", e)
            }
        })?;
        if let Err(e) = f.write_all(contents.as_bytes()).and_then(|_| f.sync_all()) {
            drop(f);
            let _ = fs::remove_file(path);
            return Err(diagnostic(path, "E_OUTPUT", e));
        }
    }

    let mut siblings_created: Vec<String> = Vec::with_capacity(staged_siblings.len());
    for (pending, file) in staged_siblings {
        pending.commit()?;
        siblings_created.push(file);
    }

    if as_json {
        let mode = if from_example.is_some() {
            "example"
        } else {
            "starter"
        };
        let payload = json!({
            "ok": true,
            "command": "new",
            "mode": mode,
            "output": path.to_string_lossy(),
            "version": if v3 { 3 } else { 2 },
            "example": from_example,
            "siblings_created": siblings_created,
            "siblings_skipped": siblings_skipped,
            "warnings": [],
        });
        println!("{payload}");
        return Ok(());
    }

    let style = Style::stdout();
    let badge = if style.is_colored() {
        format!("{} ", style.bold_green("✓"))
    } else {
        String::new()
    };
    let kind = if let Some(ex) = from_example {
        format!("from example '{ex}'")
    } else if v3 {
        "Partdown 3 starter".to_owned()
    } else {
        "Partdown 2 starter".to_owned()
    };
    println!(
        "{badge}Created {} ({kind})",
        style.bold(&path.display().to_string())
    );
    if !siblings_created.is_empty() {
        println!(
            "  {} {}",
            style.dim("Siblings:"),
            siblings_created.join(", ")
        );
    }
    if !siblings_skipped.is_empty() {
        println!(
            "  {} {} (already exist; use --force to overwrite)",
            style.dim("Skipped:"),
            siblings_skipped.join(", ")
        );
    }
    println!(
        "  {} partup check {} --watch",
        style.dim("Next:"),
        path.display()
    );
    println!("  {} partup build {}", style.dim("     "), path.display());
    Ok(())
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum FileStamp {
    Missing,
    Present {
        len: u64,
        mtime_nanos: u128,
        /// Content hash for small text files; `None` for large or binary CAD assets
        /// so polling never reads tens/hundreds of megabytes into RAM every 250 ms.
        hash: Option<u64>,
    },
}

fn is_binary_cad_asset(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|ext| {
            ext.eq_ignore_ascii_case("step")
                || ext.eq_ignore_ascii_case("stp")
                || ext.eq_ignore_ascii_case("stl")
        })
}

fn stream_fnv1a_64(path: &Path, limit: u64) -> Option<u64> {
    let file = fs::File::open(path).ok()?;
    let mut reader = file.take(limit.saturating_add(1));
    let mut buf = [0u8; 16 * 1024];
    let mut hash: u64 = 0xcbf29ce484222325;
    let mut total = 0u64;
    loop {
        let n = reader.read(&mut buf).ok()?;
        if n == 0 {
            break;
        }
        total += n as u64;
        if total > limit {
            return None;
        }
        for &b in &buf[..n] {
            hash ^= u64::from(b);
            hash = hash.wrapping_mul(0x100000001b3);
        }
    }
    Some(hash)
}

fn stamp_file(path: &Path) -> FileStamp {
    let Ok(meta) = fs::metadata(path) else {
        return FileStamp::Missing;
    };
    if !meta.is_file() {
        return FileStamp::Missing;
    }
    let len = meta.len();
    let mtime_nanos = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_nanos());
    let hash = if len <= MAX_HASH_FILE_BYTES && !is_binary_cad_asset(path) {
        stream_fnv1a_64(path, MAX_HASH_FILE_BYTES)
    } else {
        None
    };
    FileStamp::Present {
        len,
        mtime_nanos,
        hash,
    }
}

/// Transitively discover the primary file plus any local sibling files referenced via
/// `import(...)` or assembly components (sandboxed to single normal filenames, bounded).
fn discover_watched_paths(root: &Path) -> Vec<PathBuf> {
    let mut paths = vec![root.to_path_buf()];
    if is_step_path(root) || is_stl_path(root) {
        return paths;
    }
    let mut visited = BTreeSet::new();
    let mut queue = VecDeque::new();
    visited.insert(root.to_path_buf());
    queue.push_back(root.to_path_buf());

    while let Some(current) = queue.pop_front() {
        if paths.len() >= MAX_WATCHED_FILES {
            break;
        }
        let Ok(meta) = fs::metadata(&current) else {
            continue;
        };
        if !meta.is_file() || meta.len() > MAX_HASH_FILE_BYTES || is_binary_cad_asset(&current) {
            continue;
        }
        let Ok(source) = fs::read_to_string(&current) else {
            continue;
        };
        let parent = current.parent().unwrap_or_else(|| Path::new("."));
        let Ok(header) = partup::document_header(&source) else {
            continue;
        };

        let mut discovered: Vec<(String, bool)> = Vec::new();
        if header.kind == partup::DocumentKind::Assembly {
            if let Ok(contract) = partup::inspect_assembly_contract(
                &source,
                &current,
                &BTreeMap::new(),
                &BTreeMap::new(),
                partup::CompileOptions {
                    max_import_bytes: Some(MAX_HASH_FILE_BYTES),
                    ..Default::default()
                },
            ) {
                for comp in contract.components {
                    discovered.push((comp.file, true));
                }
            }
        } else if let Ok(part) = partup::parse(&source) {
            let mut names = BTreeSet::new();
            crate::cli_session::collect_part_ast_names(&part, &mut names);
            discovered.extend(names);
        }

        for (file, allow_txt) in discovered {
            if paths.len() >= MAX_WATCHED_FILES {
                break;
            }
            if !diagnostics::is_single_normal_filename(&file) {
                continue;
            }
            let direct = parent.join(&file);
            let candidate = if direct.is_file() || !allow_txt {
                direct
            } else {
                let txt = parent.join(format!("{file}.txt"));
                if txt.is_file() { txt } else { direct }
            };
            if visited.insert(candidate.clone()) {
                paths.push(candidate.clone());
                if !is_binary_cad_asset(&candidate) {
                    queue.push_back(candidate);
                }
            }
        }
    }
    paths
}

fn snapshot_files(paths: &[PathBuf]) -> BTreeMap<PathBuf, FileStamp> {
    paths.iter().map(|p| (p.clone(), stamp_file(p))).collect()
}

fn utc_hms() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let h = (secs / 3600) % 24;
    let m = (secs / 60) % 60;
    let s = secs % 60;
    format!("{h:02}:{m:02}:{s:02}")
}

struct WatchStlMeta {
    path: PathBuf,
    bytes: usize,
    triangles: usize,
    watertight: bool,
}

struct CycleOutcome {
    ok: bool,
    summary: String,
    cache_note: Option<String>,
    reused_steps: usize,
    total_steps: usize,
    elapsed_ms: u64,
    stl_meta: Option<WatchStlMeta>,
    collisions: Vec<partup::CollisionPair>,
    warnings: Vec<String>,
    errors: Vec<serde_json::Value>,
    checks: Vec<partup::CheckResult>,
    source: Option<String>,
}

fn execute_watch_cycle(
    o: &Options,
    cache: &mut partup::IncrementalCache,
    force_output: bool,
) -> CycleOutcome {
    let started = Instant::now();
    let compile_opts = partup::CompileOptions {
        max_import_bytes: o.max_import_bytes,
        max_stl_triangles: o.max_triangles,
    };
    let ro = o.render_options();
    let mut warnings = Vec::new();

    if is_step_path(&o.input) || is_stl_path(&o.input) {
        let kind_label = if is_stl_path(&o.input) { "STL" } else { "STEP" };
        if o.cmd != "render" {
            let err = diagnostic(
                &o.input,
                "E_INPUT",
                format!(
                    "direct {kind_label} input is not supported for {} --watch",
                    o.cmd
                ),
            );
            return CycleOutcome {
                ok: false,
                summary: String::new(),
                cache_note: None,
                reused_steps: 0,
                total_steps: 0,
                elapsed_ms: started.elapsed().as_millis() as u64,
                stl_meta: None,
                collisions: Vec::new(),
                warnings,
                errors: err,
                checks: Vec::new(),
                source: None,
            };
        }
        let res: Result<(), Failure> = (|| {
            let name = o
                .input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or(if is_stl_path(&o.input) { "stl" } else { "step" });
            let rendered = if is_stl_path(&o.input) {
                let bytes = read_stl_file(&o.input, o.max_import_bytes)?;
                let loaded = crate::load_stl_cli(&bytes, name, o.max_triangles)
                    .map_err(|e| diagnostic(&o.input, crate::stl_error_code(&e), e))?;
                warnings.extend(loaded.warnings().iter().cloned());
                loaded
                    .render_png_report(&ro)
                    .map_err(|e| diagnostic(&o.input, "E_RENDER", e))?
            } else {
                let bytes = read_step_file(&o.input, o.max_import_bytes)?;
                let loaded = partup::load_step(&bytes, name)
                    .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?;
                warnings.extend(loaded.warnings().iter().cloned());
                loaded
                    .render_png_report(&ro)
                    .map_err(|e| diagnostic(&o.input, "E_RENDER", e))?
            };
            warnings.extend(rendered.warnings);
            if let Some(out_path) = &o.output {
                let pending = output::Pending::new(out_path, &o.input, force_output)?;
                pending.publish(&rendered.png)?;
            }
            Ok(())
        })();
        if let Err(errors) = res {
            return CycleOutcome {
                ok: false,
                summary: String::new(),
                cache_note: None,
                reused_steps: 0,
                total_steps: 0,
                elapsed_ms: started.elapsed().as_millis() as u64,
                stl_meta: None,
                collisions: Vec::new(),
                warnings,
                errors,
                checks: Vec::new(),
                source: None,
            };
        }
        return CycleOutcome {
            ok: true,
            summary: o
                .output
                .as_ref()
                .map(|p| format!("Rendered {}", p.display()))
                .unwrap_or_else(|| "Rendered".to_owned()),
            cache_note: None,
            reused_steps: 0,
            total_steps: 0,
            elapsed_ms: started.elapsed().as_millis() as u64,
            stl_meta: None,
            collisions: Vec::new(),
            warnings,
            errors: Vec::new(),
            checks: Vec::new(),
            source: None,
        };
    }

    let source = match fs::read_to_string(&o.input) {
        Ok(s) => s,
        Err(e) => {
            return CycleOutcome {
                ok: false,
                summary: String::new(),
                cache_note: None,
                reused_steps: 0,
                total_steps: 0,
                elapsed_ms: started.elapsed().as_millis() as u64,
                stl_meta: None,
                collisions: Vec::new(),
                warnings,
                errors: diagnostic(&o.input, "E_INPUT", e),
                checks: Vec::new(),
                source: None,
            };
        }
    };

    let doc = match partup::document_header(&source) {
        Ok(d) => d,
        Err(e) => {
            return CycleOutcome {
                ok: false,
                summary: String::new(),
                cache_note: None,
                reused_steps: 0,
                total_steps: 0,
                elapsed_ms: started.elapsed().as_millis() as u64,
                stl_meta: None,
                collisions: Vec::new(),
                warnings,
                errors: diagnostics::syntax(&o.input, &source, &e, false),
                checks: Vec::new(),
                source: Some(source),
            };
        }
    };

    let ap242 = o.ap242 || matches!(o.uuids, partup::UuidPolicy::Namespace(_));
    let geometry = |e: partup::Error| diagnostics::model(&o.input, &source, &e);
    let export = |e: partup::Error| diagnostic(&o.input, "E_EXPORT", e);
    let render_err = |e: partup::Error| diagnostic(&o.input, "E_RENDER", e);

    let mut design_checks: Vec<partup::CheckResult> = Vec::new();
    let mut assembly_collisions: Vec<partup::CollisionPair> = Vec::new();
    let mut verify_errors: Vec<serde_json::Value> = Vec::new();
    let mut valid_step: Option<bool> = None;
    let mut stl_meta: Option<WatchStlMeta> = None;
    let stl_opts = o.stl_options();
    let mut reused_steps = 0usize;
    let mut total_steps = 0usize;
    let mut cache_note = None;

    let build_res: Result<(String, partup::ir::Measurements, MassInfo, usize), Failure> = if doc
        .kind
        == partup::DocumentKind::Assembly
    {
        if ap242 {
            Err(diagnostic(
                &o.input,
                "E_EXPORT",
                "assembly export supports AP214 only",
            ))
        } else {
            let asm_opts = o.assembly_options();
            let a = if o.cmd == "check" {
                partup::compile_assembly_pose_report(&source, &o.input, &o.overrides, &asm_opts)
            } else {
                partup::compile_assembly_pose(&source, &o.input, &o.overrides, &asm_opts)
            }
            .map_err(geometry);
            match a {
                Err(e) => Err(e),
                Ok(a) => {
                    assembly_collisions = a.collisions.clone();
                    warnings.extend(a.warnings().iter().cloned());
                    if a.uses_facets {
                        warnings.push(FACETS_WARNING.to_owned());
                    }
                    if o.cmd == "check" {
                        design_checks = a.checks.clone();
                        if o.audit {
                            let rep = a.audit(&audit_options_from(o, true));
                            for w in &rep.warnings {
                                warnings.push(format!("[{}] {}", w.code, w.message));
                            }
                            cli_audit::append_cli_checks(
                                &mut design_checks,
                                a.measurements.solids,
                                rep.min_wall.as_ref(),
                                o.min_wall,
                                o.max_solids,
                            );
                        } else {
                            let wall = o.min_wall.and_then(|_| a.measure_min_wall());
                            cli_audit::append_cli_checks(
                                &mut design_checks,
                                a.measurements.solids,
                                wall.as_ref(),
                                o.min_wall,
                                o.max_solids,
                            );
                        }
                    }
                    let mut io_res = Ok(());
                    if let Some(out_path) = &o.output {
                        io_res = (|| -> Result<(), Failure> {
                            let mut out = output::Pending::new(out_path, &o.input, force_output)?;
                            let mut stl_pending = o
                                .stl_output
                                .as_ref()
                                .map(|p| output::Pending::new(p, &o.input, force_output))
                                .transpose()?;
                            let mut render_pending = o
                                .render_output
                                .as_ref()
                                .map(|p| output::Pending::new(p, &o.input, force_output))
                                .transpose()?;
                            if o.cmd == "render" {
                                let rendered = a.render_png_report(&ro).map_err(render_err)?;
                                warnings.extend(rendered.warnings);
                                out.publish(&rendered.png)?;
                            } else if o.primary_format() == BuildFormat::Stl {
                                if let Some(ref p) = a.active_pose {
                                    warnings.push(format!(
                                        "exporting all solids in pose '{p}' without assembly hierarchy, joints or metadata"
                                    ));
                                } else {
                                    warnings.push(
                                        "exporting all solids in the declared pose without assembly hierarchy, joints or metadata".to_owned(),
                                    );
                                }
                                if a.has_component_pmi {
                                    warnings.push(partup::COMPONENT_PMI_EXPORT_WARNING.to_owned());
                                }
                                let (stl_exp, png_data) = if render_pending.is_some()
                                    && stl_opts.mesh_tol_mm.is_none()
                                {
                                    let preview = a.prepare_preview().map_err(render_err)?;
                                    let stl_exp = preview
                                        .export_stl(&a.name, stl_opts.ascii)
                                        .map_err(export)?;
                                    let png = preview.render_png_with(&ro).map_err(render_err)?;
                                    warnings.extend(stl_exp.warnings.iter().cloned());
                                    (stl_exp, Some(png))
                                } else {
                                    let stl_exp = a.export_stl_with(&stl_opts).map_err(export)?;
                                    warnings.extend(stl_exp.warnings.iter().cloned());
                                    let png = if render_pending.is_some() {
                                        let rendered =
                                            a.render_png_report(&ro).map_err(render_err)?;
                                        warnings.extend(rendered.warnings);
                                        Some(rendered.png)
                                    } else {
                                        None
                                    };
                                    (stl_exp, png)
                                };
                                if !stl_exp.watertight {
                                    warnings.push("exported STL mesh is not watertight".to_owned());
                                }
                                out.stage(&stl_exp.bytes)?;
                                if let (Some(rp), Some(png)) =
                                    (render_pending.as_mut(), png_data.as_deref())
                                {
                                    rp.stage(png)?;
                                }
                                out.commit()?;
                                if let Some(rp) = render_pending {
                                    rp.commit()?;
                                }
                                stl_meta = Some(WatchStlMeta {
                                    path: out_path.clone(),
                                    bytes: stl_exp.bytes.len(),
                                    triangles: stl_exp.triangles,
                                    watertight: stl_exp.watertight,
                                });
                            } else {
                                if let Some(ref p) = a.active_pose {
                                    warnings.push(format!(
                                        "exporting assembly in pose '{p}' without joint kinematics or manufacturing metadata"
                                    ));
                                } else {
                                    warnings.push(
                                        "exporting assembly in the declared pose without joint kinematics or manufacturing metadata".to_owned(),
                                    );
                                }
                                if a.has_component_pmi {
                                    warnings.push(partup::COMPONENT_PMI_EXPORT_WARNING.to_owned());
                                }
                                let step_data = a.export_step().map_err(export)?;
                                let (stl_exp, png_data) = if stl_pending.is_some()
                                    && render_pending.is_some()
                                    && stl_opts.mesh_tol_mm.is_none()
                                {
                                    let preview = a.prepare_preview().map_err(render_err)?;
                                    let stl_exp = preview
                                        .export_stl(&a.name, stl_opts.ascii)
                                        .map_err(export)?;
                                    let png = preview.render_png_with(&ro).map_err(render_err)?;
                                    warnings.extend(stl_exp.warnings.iter().cloned());
                                    (Some(stl_exp), Some(png))
                                } else {
                                    let stl_exp = if stl_pending.is_some() {
                                        let s = a.export_stl_with(&stl_opts).map_err(export)?;
                                        warnings.extend(s.warnings.iter().cloned());
                                        Some(s)
                                    } else {
                                        None
                                    };
                                    let png = if render_pending.is_some() {
                                        let rendered =
                                            a.render_png_report(&ro).map_err(render_err)?;
                                        warnings.extend(rendered.warnings);
                                        Some(rendered.png)
                                    } else {
                                        None
                                    };
                                    (stl_exp, png)
                                };
                                if let Some(ref s) = stl_exp
                                    && !s.watertight
                                {
                                    warnings.push("exported STL mesh is not watertight".to_owned());
                                }
                                out.stage(step_data.as_bytes())?;
                                if let (Some(sp), Some(s)) = (stl_pending.as_mut(), &stl_exp) {
                                    sp.stage(&s.bytes)?;
                                }
                                if let (Some(rp), Some(png)) =
                                    (render_pending.as_mut(), png_data.as_deref())
                                {
                                    rp.stage(png)?;
                                }
                                if o.verify {
                                    let (ok, _, errs) = verify_exported_step(
                                        out_path,
                                        a.verify_step_roundtrip(step_data.as_bytes()),
                                    );
                                    valid_step = Some(ok);
                                    verify_errors = errs;
                                }
                                if valid_step.unwrap_or(true) {
                                    out.commit()?;
                                    if let Some(sp) = stl_pending {
                                        sp.commit()?;
                                    }
                                    if let Some(rp) = render_pending {
                                        rp.commit()?;
                                    }
                                    if let Some(s) = stl_exp {
                                        stl_meta = Some(WatchStlMeta {
                                            path: o.stl_output.clone().unwrap(),
                                            bytes: s.bytes.len(),
                                            triangles: s.triangles,
                                            watertight: s.watertight,
                                        });
                                    }
                                }
                            }
                            Ok(())
                        })();
                    }
                    let asm_mass = mass_from_assembly(&a);
                    io_res.map(|()| (a.name, a.measurements, asm_mass, a.faces))
                }
            }
        }
    } else if o.pose.is_some() {
        Err(diagnostic(
            &o.input,
            "E_USAGE",
            "--pose is only supported for assembly (.asm) files",
        ))
    } else {
        let parsed =
            partup::parse(&source).map_err(|e| diagnostics::syntax(&o.input, &source, &e, true));
        match parsed {
            Err(e) => Err(e),
            Ok(part) => {
                let check_names_res = if !o.overrides.is_empty() {
                    diagnostics::check_names(&part, o)
                } else {
                    Ok(())
                };
                match check_names_res {
                    Err(e) => Err(e),
                    Ok(()) => {
                        let compiled = cache
                            .compile_at_report_with_options(
                                &part,
                                &o.overrides,
                                &o.input,
                                compile_opts,
                            )
                            .map_err(geometry);
                        let stats = cache.last_stats().clone();
                        reused_steps = stats.reused_steps;
                        total_steps = stats.total_steps;
                        if stats.reused_steps > 0 && stats.total_steps > 0 {
                            cache_note = Some(format!(
                                "cache: {}/{} steps reused",
                                stats.reused_steps, stats.total_steps
                            ));
                        }
                        match compiled {
                            Err(e) => Err(e),
                            Ok(compiled) => {
                                let model = compiled.model();
                                for w in compiled.warnings() {
                                    warnings
                                        .push(diagnostics::format_warning(&o.input, &source, w));
                                }
                                if model.uses_facets() {
                                    warnings.push(FACETS_WARNING.to_owned());
                                }
                                design_checks = model.checks.clone();
                                if o.cmd == "check" {
                                    let m = model.measurements();
                                    if o.audit {
                                        let rep = compiled.audit(&audit_options_from(o, false));
                                        for w in &rep.warnings {
                                            warnings.push(format!("[{}] {}", w.code, w.message));
                                        }
                                        cli_audit::append_cli_checks(
                                            &mut design_checks,
                                            m.solids,
                                            rep.min_wall.as_ref(),
                                            o.min_wall,
                                            o.max_solids,
                                        );
                                    } else {
                                        let wall =
                                            o.min_wall.and_then(|_| compiled.measure_min_wall());
                                        cli_audit::append_cli_checks(
                                            &mut design_checks,
                                            m.solids,
                                            wall.as_ref(),
                                            o.min_wall,
                                            o.max_solids,
                                        );
                                    }
                                }
                                let checks_passed = design_checks.iter().all(|c| c.passed);
                                if o.cmd != "check" && !checks_passed {
                                    // Never write STEP/PNG when declared design checks fail.
                                    Err(cli_audit::failed_check_diagnostics(
                                        &o.input,
                                        Some(&source),
                                        &design_checks,
                                    ))
                                } else {
                                    let mut io_res = Ok(());
                                    if let Some(out_path) = &o.output {
                                        io_res = (|| -> Result<(), Failure> {
                                            let mut out = output::Pending::new(
                                                out_path,
                                                &o.input,
                                                force_output,
                                            )?;
                                            let mut stl_pending = o
                                                .stl_output
                                                .as_ref()
                                                .map(|p| {
                                                    output::Pending::new(p, &o.input, force_output)
                                                })
                                                .transpose()?;
                                            let mut render_pending = o
                                                .render_output
                                                .as_ref()
                                                .map(|p| {
                                                    output::Pending::new(p, &o.input, force_output)
                                                })
                                                .transpose()?;
                                            if o.cmd == "render" {
                                                let rendered = compiled
                                                    .render_png_report(&ro)
                                                    .map_err(render_err)?;
                                                warnings.extend(rendered.warnings);
                                                out.publish(&rendered.png)?;
                                            } else if o.primary_format() == BuildFormat::Stl {
                                                if model.metadata != Default::default()
                                                    || !model.pmi.is_empty()
                                                    || !model.frames.is_empty()
                                                    || !model.frame_sets.is_empty()
                                                {
                                                    warnings.push(
                                                        "manufacturing metadata, PMI, colour and named frames are retained in the IR only and omitted from STL".to_owned(),
                                                    );
                                                }
                                                let (stl_exp, png_data) = if render_pending
                                                    .is_some()
                                                    && stl_opts.mesh_tol_mm.is_none()
                                                {
                                                    let preview = compiled
                                                        .prepare_preview()
                                                        .map_err(render_err)?;
                                                    let stl_exp = preview
                                                        .export_stl(&model.name, stl_opts.ascii)
                                                        .map_err(export)?;
                                                    let png = preview
                                                        .render_png_with(&ro)
                                                        .map_err(render_err)?;
                                                    warnings
                                                        .extend(stl_exp.warnings.iter().cloned());
                                                    (stl_exp, Some(png))
                                                } else {
                                                    let stl_exp = compiled
                                                        .export_stl_with(&stl_opts)
                                                        .map_err(export)?;
                                                    warnings
                                                        .extend(stl_exp.warnings.iter().cloned());
                                                    let png = if render_pending.is_some() {
                                                        let rendered = compiled
                                                            .render_png_report(&ro)
                                                            .map_err(render_err)?;
                                                        warnings.extend(rendered.warnings);
                                                        Some(rendered.png)
                                                    } else {
                                                        None
                                                    };
                                                    (stl_exp, png)
                                                };
                                                if !stl_exp.watertight {
                                                    warnings.push(
                                                        "exported STL mesh is not watertight"
                                                            .to_owned(),
                                                    );
                                                }
                                                out.stage(&stl_exp.bytes)?;
                                                if let (Some(rp), Some(png)) =
                                                    (render_pending.as_mut(), png_data.as_deref())
                                                {
                                                    rp.stage(png)?;
                                                }
                                                out.commit()?;
                                                if let Some(rp) = render_pending {
                                                    rp.commit()?;
                                                }
                                                stl_meta = Some(WatchStlMeta {
                                                    path: out_path.clone(),
                                                    bytes: stl_exp.bytes.len(),
                                                    triangles: stl_exp.triangles,
                                                    watertight: stl_exp.watertight,
                                                });
                                            } else {
                                                let will_be_ap242 =
                                                    ap242 || compiled.uses_ap242_for_step();
                                                if let Some(msg) =
                                                    crate::step_omitted_metadata_warning(
                                                        model,
                                                        will_be_ap242,
                                                    )
                                                {
                                                    warnings.push(msg);
                                                }
                                                let data = if ap242 || !model.pmi.is_empty() {
                                                    compiled.export_ap242_with_uuids(&o.uuids)
                                                } else {
                                                    compiled.export_step_with_uuids(&o.uuids)
                                                }
                                                .map_err(export)?;
                                                let (stl_exp, png_data) = if stl_pending.is_some()
                                                    && render_pending.is_some()
                                                    && stl_opts.mesh_tol_mm.is_none()
                                                {
                                                    let preview = compiled
                                                        .prepare_preview()
                                                        .map_err(render_err)?;
                                                    let stl_exp = preview
                                                        .export_stl(&model.name, stl_opts.ascii)
                                                        .map_err(export)?;
                                                    let png = preview
                                                        .render_png_with(&ro)
                                                        .map_err(render_err)?;
                                                    warnings
                                                        .extend(stl_exp.warnings.iter().cloned());
                                                    (Some(stl_exp), Some(png))
                                                } else {
                                                    let stl_exp = if stl_pending.is_some() {
                                                        let s = compiled
                                                            .export_stl_with(&stl_opts)
                                                            .map_err(export)?;
                                                        warnings.extend(s.warnings.iter().cloned());
                                                        Some(s)
                                                    } else {
                                                        None
                                                    };
                                                    let png = if render_pending.is_some() {
                                                        let rendered = compiled
                                                            .render_png_report(&ro)
                                                            .map_err(render_err)?;
                                                        warnings.extend(rendered.warnings);
                                                        Some(rendered.png)
                                                    } else {
                                                        None
                                                    };
                                                    (stl_exp, png)
                                                };
                                                if let Some(ref s) = stl_exp
                                                    && !s.watertight
                                                {
                                                    warnings.push(
                                                        "exported STL mesh is not watertight"
                                                            .to_owned(),
                                                    );
                                                }
                                                out.stage(data.as_bytes())?;
                                                if let (Some(sp), Some(s)) =
                                                    (stl_pending.as_mut(), &stl_exp)
                                                {
                                                    sp.stage(&s.bytes)?;
                                                }
                                                if let (Some(rp), Some(png)) =
                                                    (render_pending.as_mut(), png_data.as_deref())
                                                {
                                                    rp.stage(png)?;
                                                }
                                                if o.verify {
                                                    let (ok, _, errs) = verify_exported_step(
                                                        out_path,
                                                        compiled
                                                            .verify_step_roundtrip(data.as_bytes()),
                                                    );
                                                    valid_step = Some(ok);
                                                    verify_errors = errs;
                                                }
                                                if valid_step.unwrap_or(true) {
                                                    out.commit()?;
                                                    if let Some(sp) = stl_pending {
                                                        sp.commit()?;
                                                    }
                                                    if let Some(rp) = render_pending {
                                                        rp.commit()?;
                                                    }
                                                    if let Some(s) = stl_exp {
                                                        stl_meta = Some(WatchStlMeta {
                                                            path: o.stl_output.clone().unwrap(),
                                                            bytes: s.bytes.len(),
                                                            triangles: s.triangles,
                                                            watertight: s.watertight,
                                                        });
                                                    }
                                                }
                                            }
                                            Ok(())
                                        })();
                                    }
                                    let g = model.measurements();
                                    let mass = mass_from_model(model, g.volume);
                                    io_res.map(|()| {
                                        (model.name.clone(), g, mass, model.topology.face_count)
                                    })
                                }
                            }
                        }
                    }
                }
            }
        }
    };

    let elapsed_ms = started.elapsed().as_millis() as u64;
    match build_res {
        Err(errors) => CycleOutcome {
            ok: false,
            summary: String::new(),
            cache_note,
            reused_steps,
            total_steps,
            elapsed_ms,
            stl_meta: None,
            collisions: assembly_collisions,
            warnings,
            errors,
            checks: design_checks,
            source: Some(source),
        },
        Ok((name, g, mass, faces)) => {
            let mut errors =
                cli_audit::failed_check_diagnostics(&o.input, Some(&source), &design_checks);
            errors.extend(verify_errors);
            let ok = errors.is_empty() && valid_step.unwrap_or(true);
            let [w, d, h] = g.dimensions;
            let mass_str = mass
                .mass_g
                .map(|mg| format!(", {mg:.2} g"))
                .unwrap_or_default();
            let summary = if valid_step == Some(false) {
                "STEP verification failed (output not written)".to_owned()
            } else {
                match (&o.output, &o.stl_output, &o.render_output) {
                    (Some(out_p), Some(stl_p), Some(rp)) => format!(
                        "Wrote {}, {}, and {} ({w:.2} × {d:.2} × {h:.2} mm{mass_str})",
                        out_p.display(),
                        stl_p.display(),
                        rp.display()
                    ),
                    (Some(out_p), Some(stl_p), None) => format!(
                        "Wrote {} and {} ({w:.2} × {d:.2} × {h:.2} mm{mass_str})",
                        out_p.display(),
                        stl_p.display()
                    ),
                    (Some(out_p), None, Some(rp)) => format!(
                        "Wrote {} and {} ({w:.2} × {d:.2} × {h:.2} mm{mass_str})",
                        out_p.display(),
                        rp.display()
                    ),
                    (Some(out_p), None, None) => format!(
                        "Wrote {} ({w:.2} × {d:.2} × {h:.2} mm{mass_str})",
                        out_p.display()
                    ),
                    (None, _, _) => format!(
                        "{name}: {w} x {d} x {h} mm ({} solid{}, {faces} faces{mass_str})",
                        g.solids,
                        if g.solids == 1 { "" } else { "s" }
                    ),
                }
            };
            CycleOutcome {
                ok,
                summary,
                cache_note,
                reused_steps,
                total_steps,
                elapsed_ms,
                stl_meta,
                collisions: assembly_collisions,
                warnings,
                errors,
                checks: design_checks,
                source: Some(source),
            }
        }
    }
}

fn emit_cycle(o: &Options, cycle: usize, outcome: &CycleOutcome) {
    if o.json {
        let mut payload = if o.compact {
            json!({
                "event": "rebuild",
                "cycle": cycle,
                "ok": outcome.ok,
                "command": o.cmd,
                "file": o.input.to_string_lossy(),
                "output": o.output.as_ref().map(|p| p.to_string_lossy()),
                "elapsed_ms": outcome.elapsed_ms,
                "reused_steps": outcome.reused_steps,
                "total_steps": outcome.total_steps,
                "warning_count": outcome.warnings.len(),
                "error_count": outcome.errors.len(),
                "warnings": outcome.warnings.iter().take(10).collect::<Vec<_>>(),
                "errors": outcome.errors.iter().take(10).collect::<Vec<_>>(),
            })
        } else {
            json!({
                "event": "rebuild",
                "cycle": cycle,
                "ok": outcome.ok,
                "command": o.cmd,
                "file": o.input.to_string_lossy(),
                "output": o.output.as_ref().map(|p| p.to_string_lossy()),
                "render_output": o.render_output.as_ref().map(|p| p.to_string_lossy()),
                "summary": outcome.summary,
                "elapsed_ms": outcome.elapsed_ms,
                "reused_steps": outcome.reused_steps,
                "total_steps": outcome.total_steps,
                "warnings": outcome.warnings,
                "errors": outcome.errors,
            })
        };
        if let Some(ref p) = o.pose {
            payload
                .as_object_mut()
                .unwrap()
                .insert("pose".into(), json!(p));
        }
        if !outcome.collisions.is_empty() {
            payload.as_object_mut().unwrap().insert(
                "collisions".into(),
                json!(
                    outcome
                        .collisions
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
        if let Some(ref sm) = outcome.stl_meta {
            let map = payload.as_object_mut().unwrap();
            map.insert("stl_output".into(), json!(sm.path.to_string_lossy()));
            map.insert("stl_bytes".into(), json!(sm.bytes));
            map.insert("triangles".into(), json!(sm.triangles));
            map.insert("watertight".into(), json!(sm.watertight));
        }
        if !outcome.checks.is_empty() {
            let checks_val = if o.compact {
                json!(
                    outcome
                        .checks
                        .iter()
                        .map(cli_audit::check_result_compact_json)
                        .collect::<Vec<_>>()
                )
            } else {
                json!(
                    outcome
                        .checks
                        .iter()
                        .map(|c| cli_audit::check_result_json(c, outcome.source.as_deref()))
                        .collect::<Vec<_>>()
                )
            };
            payload
                .as_object_mut()
                .unwrap()
                .insert("checks".into(), checks_val);
        }
        println!("{payload}");
        let _ = std::io::stdout().flush();
        return;
    }

    if outcome.ok {
        let style = Style::stdout();
        let err_style = Style::stderr();
        let ts = style.dim(&format!("[{}]", utc_hms()));
        let timing = style.dim(&format!("in {} ms", outcome.elapsed_ms));
        let cache = outcome
            .cache_note
            .as_ref()
            .map(|n| format!("  {}", style.cyan(&format!("[{n}]"))))
            .unwrap_or_default();
        let badge = style.bold_green("✓");
        println!("{ts} {badge} {} {timing}{cache}", outcome.summary);
        for w in &outcome.warnings {
            eprintln!("  {} {w}", err_style.bold_yellow("warning:"));
        }
        cli_audit::print_checks_human(&outcome.checks, outcome.source.as_deref());
    } else {
        let style = Style::stderr();
        let ts = style.dim(&format!("[{}]", utc_hms()));
        let timing = style.dim(&format!("in {} ms", outcome.elapsed_ms));
        let cache = outcome
            .cache_note
            .as_ref()
            .map(|n| format!("  {}", style.cyan(&format!("[{n}]"))))
            .unwrap_or_default();
        let badge = style.bold_red("✗");
        eprintln!("{ts} {badge} {} failed {timing}{cache}", o.input.display());
        for w in &outcome.warnings {
            eprintln!("  {} {w}", style.bold_yellow("warning:"));
        }
        let loaded = outcome.source.as_deref().map(|s| (o.input.as_path(), s));
        for err in &outcome.errors {
            diagnostics::print_error_human_with_source(err, loaded);
        }
    }
    let _ = std::io::stdout().flush();
    let _ = std::io::stderr().flush();
}

/// Validate preconditions that cannot be resolved by waiting for file edits
/// (such as direct STEP input on `check`/`build`, or refusing to overwrite a
/// pre-existing output file when `--force` was not passed).
fn validate_watch_preconditions(o: &Options) -> Result<(), Failure> {
    if o.pose.is_some() && (is_step_path(&o.input) || is_stl_path(&o.input)) {
        return Err(diagnostic(
            &o.input,
            "E_USAGE",
            "--pose requires an assembly (.asm) input",
        ));
    }
    if (is_step_path(&o.input) || is_stl_path(&o.input)) && o.cmd != "render" {
        let kind_label = if is_stl_path(&o.input) { "STL" } else { "STEP" };
        return Err(diagnostic(
            &o.input,
            "E_INPUT",
            format!(
                "direct {kind_label} input is not supported for {} --watch",
                o.cmd
            ),
        ));
    }
    if let Some(out_path) = &o.output {
        // Creating and dropping Pending checks source-extension protection,
        // non-regular files, and E_EXISTS (when !o.force) before entering the loop.
        let _ = output::Pending::new(out_path, &o.input, o.force)?;
    }
    if let Some(stl_path) = &o.stl_output {
        let _ = output::Pending::new(stl_path, &o.input, o.force)?;
    }
    if let Some(render_path) = &o.render_output {
        let _ = output::Pending::new(render_path, &o.input, o.force)?;
    }
    Ok(())
}

/// Run `--watch` live rebuild loop until interrupted (Ctrl-C).
pub fn run_watch(o: &Options) -> Result<bool, Failure> {
    run_watch_with(o, DEFAULT_POLL_INTERVAL, None)
}

pub(crate) fn run_watch_with(
    o: &Options,
    poll_interval: Duration,
    max_cycles: Option<usize>,
) -> Result<bool, Failure> {
    validate_watch_preconditions(o)?;

    let mut cache = partup::IncrementalCache::new();
    let mut watched = discover_watched_paths(&o.input);
    let mut prev_snapshot = snapshot_files(&watched);

    if !o.json {
        let style = Style::stdout();
        let deps = watched.len().saturating_sub(1);
        let dep_note = if deps > 0 {
            format!(
                " (+ {deps} imported file{})",
                if deps == 1 { "" } else { "s" }
            )
        } else {
            String::new()
        };
        println!(
            "{} {}{dep_note} {}",
            style.bold_cyan("Watching"),
            style.bold(&o.input.display().to_string()),
            style.dim("— press Ctrl-C to stop")
        );
        let _ = std::io::stdout().flush();
    }

    let mut cycle = 1usize;
    let first = execute_watch_cycle(o, &mut cache, o.force);
    let mut last_ok = first.ok;
    emit_cycle(o, cycle, &first);

    if max_cycles.is_some_and(|limit| cycle >= limit) {
        return Ok(last_ok);
    }

    // Track whether we already own the outputs (from --force or from a successful write).
    let mut owns_outputs = o.force || first.ok;
    let mut missing_ticks = 0u8;
    loop {
        thread::sleep(poll_interval);
        let current_snapshot = snapshot_files(&watched);
        if current_snapshot == prev_snapshot {
            missing_ticks = 0;
            continue;
        }
        // Editors often save via rename (brief NotFound window). Wait two ticks before treating
        // a disappearance as a real change so atomic saves don't flash spurious errors.
        let primary_missing = matches!(
            current_snapshot.get(&o.input),
            Some(FileStamp::Missing) | None
        );
        if primary_missing && missing_ticks < 2 {
            missing_ticks += 1;
            continue;
        }
        missing_ticks = 0;

        watched = discover_watched_paths(&o.input);
        prev_snapshot = snapshot_files(&watched);
        cycle += 1;
        let outcome = execute_watch_cycle(o, &mut cache, owns_outputs);
        if outcome.ok {
            owns_outputs = true;
        }
        last_ok = outcome.ok;
        emit_cycle(o, cycle, &outcome);

        if max_cycles.is_some_and(|limit| cycle >= limit) {
            return Ok(last_ok);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starter_templates_parse_and_compile_cleanly() {
        for (label, src) in [
            ("v2", starter_template_v2("Test Bracket")),
            ("v3", starter_template_v3("Test Bracket")),
        ] {
            let part = partup::parse(&src)
                .unwrap_or_else(|e| panic!("{label} template failed to parse: {e}"));
            let compiled = partup::compile_report(&part, &BTreeMap::new())
                .unwrap_or_else(|e| panic!("{label} template failed to compile: {e}"));
            let model = compiled.model();
            assert_eq!(model.name, "Test Bracket");
            assert!(
                model.checks.iter().all(|c| c.passed),
                "{label} template checks failed: {:?}",
                model.checks
            );
            let audit = compiled.audit(&partup::AuditOptions::default());
            assert!(audit.solid_valid, "{label} template invalid solid");
        }
    }

    #[test]
    fn title_from_path_sanitizes_control_and_special_chars() {
        assert_eq!(title_from_path(Path::new("my_bracket.part")), "My bracket");
        assert_eq!(title_from_path(Path::new("dir/end-cap.part")), "End cap");
        assert_eq!(title_from_path(Path::new("bad\x1b\"name.part")), "Bad name");
    }
}
