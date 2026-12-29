//! `partup new` project scaffolding and `--watch` incremental live-rebuild mode.

use crate::{
    MassInfo, Options, audit_options_from, cli_audit,
    cli_style::{Style, did_you_mean_suffix},
    diagnostics::{self, Failure, diagnostic},
    is_step_path, mass_from_model, output, read_step_file, verify_exported_step,
};
use serde_json::json;
use std::{
    collections::BTreeMap,
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

const DEFAULT_POLL_INTERVAL: Duration = Duration::from_millis(250);
static NEW_STAGE_SEQ: AtomicU64 = AtomicU64::new(0);

fn title_from_path(path: &Path) -> String {
    let raw = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Part")
        .trim();
    let cleaned: String = raw
        .chars()
        .map(|c| match c {
            '_' | '-' => ' ',
            '"' | '\\' | '\n' | '\r' | '\t' => ' ',
            other => other,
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

/// Write a new starter `.part` file safely without overwriting existing files unless `force` is set.
pub fn run_new(
    path: &Path,
    v3: bool,
    from_example: Option<&str>,
    examples: &[(&str, &str)],
    force: bool,
) -> Result<(), Failure> {
    let contents = if let Some(example_name) = from_example {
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
        (*source).to_owned()
    } else {
        let title = title_from_path(path);
        if v3 {
            starter_template_v3(&title)
        } else {
            starter_template_v2(&title)
        }
    };

    match path.symlink_metadata() {
        Ok(meta) => {
            if !force {
                return Err(diagnostic(
                    path,
                    "E_EXISTS",
                    "file already exists (use --force to replace)",
                ));
            }
            if !meta.is_file() {
                return Err(diagnostic(
                    path,
                    "E_OUTPUT",
                    "refusing to replace non-regular file",
                ));
            }
        }
        Err(e) if e.kind() == ErrorKind::NotFound => {}
        Err(e) => return Err(diagnostic(path, "E_OUTPUT", e)),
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
        f.write_all(contents.as_bytes())
            .and_then(|_| f.sync_all())
            .map_err(|e| diagnostic(path, "E_OUTPUT", e))?;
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
        hash: u64,
    },
}

fn fnv1a_64(bytes: &[u8]) -> u64 {
    let mut hash: u64 = 0xcbf29ce484222325;
    for &b in bytes {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(0x100000001b3);
    }
    hash
}

fn stamp_file(path: &Path) -> FileStamp {
    let Ok(meta) = fs::metadata(path) else {
        return FileStamp::Missing;
    };
    let mtime_nanos = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_nanos());
    let Ok(bytes) = fs::read(path) else {
        return FileStamp::Missing;
    };
    FileStamp::Present {
        len: meta.len(),
        mtime_nanos,
        hash: fnv1a_64(&bytes),
    }
}

/// Discover the primary file plus any local sibling files referenced via `import(...)`
/// or assembly component declarations so edits to dependencies also trigger rebuilds.
fn discover_watched_paths(root: &Path) -> Vec<PathBuf> {
    let mut paths = vec![root.to_path_buf()];
    if is_step_path(root) {
        return paths;
    }
    let Ok(source) = fs::read_to_string(root) else {
        return paths;
    };
    let parent = root.parent().unwrap_or_else(|| Path::new("."));
    let Ok(header) = partup::document_header(&source) else {
        return paths;
    };
    if header.kind == partup::DocumentKind::Assembly {
        if let Ok(contract) = partup::inspect_assembly_contract(
            &source,
            root,
            &BTreeMap::new(),
            &BTreeMap::new(),
            partup::CompileOptions::default(),
        ) {
            for comp in contract.components {
                let candidate = parent.join(&comp.file);
                if !paths.contains(&candidate) {
                    paths.push(candidate);
                }
            }
        }
        return paths;
    }
    if let Ok(part) = partup::parse(&source) {
        let mut names = std::collections::BTreeSet::new();
        crate::cli_session::collect_part_ast_names(&part, &mut names);
        for (file, _) in names {
            let candidate = parent.join(&file);
            if !paths.contains(&candidate) {
                paths.push(candidate);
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

struct CycleOutcome {
    ok: bool,
    summary: String,
    cache_note: Option<String>,
    reused_steps: usize,
    total_steps: usize,
    elapsed_ms: u64,
    warnings: Vec<String>,
    errors: Vec<serde_json::Value>,
    checks: Vec<partup::CheckResult>,
    source: Option<String>,
}

fn execute_watch_cycle(o: &Options, cache: &mut partup::IncrementalCache) -> CycleOutcome {
    let started = Instant::now();
    let compile_opts = partup::CompileOptions {
        max_import_bytes: o.max_import_bytes,
    };
    let ro = o.render_options();
    let mut warnings = Vec::new();

    if is_step_path(&o.input) {
        if o.cmd != "render" {
            let err = diagnostic(
                &o.input,
                "E_INPUT",
                format!("direct STEP input is not supported for {} --watch", o.cmd),
            );
            return CycleOutcome {
                ok: false,
                summary: String::new(),
                cache_note: None,
                reused_steps: 0,
                total_steps: 0,
                elapsed_ms: started.elapsed().as_millis() as u64,
                warnings,
                errors: err,
                checks: Vec::new(),
                source: None,
            };
        }
        let bytes = match read_step_file(&o.input, o.max_import_bytes) {
            Ok(b) => b,
            Err(errors) => {
                return CycleOutcome {
                    ok: false,
                    summary: String::new(),
                    cache_note: None,
                    reused_steps: 0,
                    total_steps: 0,
                    elapsed_ms: started.elapsed().as_millis() as u64,
                    warnings,
                    errors,
                    checks: Vec::new(),
                    source: None,
                };
            }
        };
        let step_name = o
            .input
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("step");
        let loaded = match partup::load_step(&bytes, step_name) {
            Ok(l) => l,
            Err(e) => {
                return CycleOutcome {
                    ok: false,
                    summary: String::new(),
                    cache_note: None,
                    reused_steps: 0,
                    total_steps: 0,
                    elapsed_ms: started.elapsed().as_millis() as u64,
                    warnings,
                    errors: diagnostic(&o.input, "E_MODEL", e),
                    checks: Vec::new(),
                    source: None,
                };
            }
        };
        warnings.extend(loaded.warnings().iter().cloned());
        if let Some(out_path) = &o.output {
            let res = (|| -> Result<(), Failure> {
                let pending = output::Pending::new(out_path, &o.input, true)?;
                let rendered = loaded
                    .render_png_report(&ro)
                    .map_err(|e| diagnostic(&o.input, "E_RENDER", e))?;
                warnings.extend(rendered.warnings);
                pending.publish(&rendered.png)
            })();
            if let Err(errors) = res {
                return CycleOutcome {
                    ok: false,
                    summary: String::new(),
                    cache_note: None,
                    reused_steps: 0,
                    total_steps: 0,
                    elapsed_ms: started.elapsed().as_millis() as u64,
                    warnings,
                    errors,
                    checks: Vec::new(),
                    source: None,
                };
            }
            return CycleOutcome {
                ok: true,
                summary: format!("Rendered {}", out_path.display()),
                cache_note: None,
                reused_steps: 0,
                total_steps: 0,
                elapsed_ms: started.elapsed().as_millis() as u64,
                warnings,
                errors: Vec::new(),
                checks: Vec::new(),
                source: None,
            };
        }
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
    let mut verify_errors: Vec<serde_json::Value> = Vec::new();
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
                "assembly export supports the declared pose and AP214 only",
            ))
        } else {
            let a = if o.cmd == "check" {
                partup::compile_assembly_report_with_options(
                    &source,
                    &o.input,
                    &o.overrides,
                    compile_opts,
                )
            } else {
                partup::compile_assembly_with_options(&source, &o.input, &o.overrides, compile_opts)
            }
            .map_err(geometry);
            match a {
                Err(e) => Err(e),
                Ok(a) => {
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
                            let mut out = output::Pending::new(out_path, &o.input, true)?;
                            let mut render_pending = o
                                .render_output
                                .as_ref()
                                .map(|p| output::Pending::new(p, &o.input, true))
                                .transpose()?;
                            if o.cmd == "render" {
                                let rendered = a.render_png_report(&ro).map_err(render_err)?;
                                warnings.extend(rendered.warnings);
                                out.publish(&rendered.png)?;
                            } else {
                                let step_data = a.export_step().map_err(export)?;
                                let png_data = if render_pending.is_some() {
                                    let rendered = a.render_png_report(&ro).map_err(render_err)?;
                                    warnings.extend(rendered.warnings);
                                    Some(rendered.png)
                                } else {
                                    None
                                };
                                out.stage(step_data.as_bytes())?;
                                if let (Some(rp), Some(png)) =
                                    (render_pending.as_mut(), png_data.as_deref())
                                {
                                    rp.stage(png)?;
                                }
                                let mut ok_step = true;
                                if o.verify {
                                    let (ok, _, errs) = verify_exported_step(
                                        out_path,
                                        step_data.as_bytes(),
                                        &a.name,
                                    );
                                    ok_step = ok;
                                    verify_errors = errs;
                                }
                                if ok_step {
                                    out.commit()?;
                                    if let Some(rp) = render_pending {
                                        rp.commit()?;
                                    }
                                }
                            }
                            Ok(())
                        })();
                    }
                    io_res.map(|()| (a.name, a.measurements, MassInfo::default(), a.faces))
                }
            }
        }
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
                                if o.cmd == "check" {
                                    design_checks = model.checks.clone();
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
                                let mut io_res = Ok(());
                                if let Some(out_path) = &o.output {
                                    io_res = (|| -> Result<(), Failure> {
                                        let mut out =
                                            output::Pending::new(out_path, &o.input, true)?;
                                        let mut render_pending = o
                                            .render_output
                                            .as_ref()
                                            .map(|p| output::Pending::new(p, &o.input, true))
                                            .transpose()?;
                                        if o.cmd == "render" {
                                            let rendered = compiled
                                                .render_png_report(&ro)
                                                .map_err(render_err)?;
                                            warnings.extend(rendered.warnings);
                                            out.publish(&rendered.png)?;
                                        } else {
                                            let data = if ap242 || !model.pmi.is_empty() {
                                                compiled.export_ap242_with_uuids(&o.uuids)
                                            } else {
                                                compiled.export_step()
                                            }
                                            .map_err(export)?;
                                            let png_data = if render_pending.is_some() {
                                                let rendered = compiled
                                                    .render_png_report(&ro)
                                                    .map_err(render_err)?;
                                                warnings.extend(rendered.warnings);
                                                Some(rendered.png)
                                            } else {
                                                None
                                            };
                                            out.stage(data.as_bytes())?;
                                            if let (Some(rp), Some(png)) =
                                                (render_pending.as_mut(), png_data.as_deref())
                                            {
                                                rp.stage(png)?;
                                            }
                                            let mut ok_step = true;
                                            if o.verify {
                                                let (ok, _, errs) = verify_exported_step(
                                                    out_path,
                                                    data.as_bytes(),
                                                    &model.name,
                                                );
                                                ok_step = ok;
                                                verify_errors = errs;
                                            }
                                            if ok_step {
                                                out.commit()?;
                                                if let Some(rp) = render_pending {
                                                    rp.commit()?;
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
            warnings,
            errors,
            checks: design_checks,
            source: Some(source),
        },
        Ok((name, g, mass, faces)) => {
            let mut errors =
                cli_audit::failed_check_diagnostics(&o.input, Some(&source), &design_checks);
            errors.extend(verify_errors);
            let ok = errors.is_empty();
            let [w, d, h] = g.dimensions;
            let mass_str = mass
                .mass_g
                .map(|mg| format!(", {mg:.2} g"))
                .unwrap_or_default();
            let summary = match (&o.output, &o.render_output) {
                (Some(out_p), Some(rp)) => format!(
                    "Wrote {} and {} ({w:.2} × {d:.2} × {h:.2} mm{mass_str})",
                    out_p.display(),
                    rp.display()
                ),
                (Some(out_p), None) => format!(
                    "Wrote {} ({w:.2} × {d:.2} × {h:.2} mm{mass_str})",
                    out_p.display()
                ),
                (None, _) => format!(
                    "{name}: {w} x {d} x {h} mm ({} solid{}, {faces} faces{mass_str})",
                    g.solids,
                    if g.solids == 1 { "" } else { "s" }
                ),
            };
            CycleOutcome {
                ok,
                summary,
                cache_note,
                reused_steps,
                total_steps,
                elapsed_ms,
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
        let payload = json!({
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
        });
        println!("{payload}");
        let _ = std::io::stdout().flush();
        return;
    }

    let style = Style::stdout();
    let ts = style.dim(&format!("[{}]", utc_hms()));
    let timing = style.dim(&format!("in {} ms", outcome.elapsed_ms));
    let cache = outcome
        .cache_note
        .as_ref()
        .map(|n| format!("  {}", style.cyan(&format!("[{n}]"))))
        .unwrap_or_default();

    if outcome.ok {
        let badge = style.bold_green("✓");
        println!("{ts} {badge} {} {timing}{cache}", outcome.summary);
        for w in &outcome.warnings {
            eprintln!("  {} {w}", style.bold_yellow("warning:"));
        }
        cli_audit::print_checks_human(&outcome.checks, outcome.source.as_deref());
    } else {
        let badge = style.bold_red("✗");
        eprintln!("{ts} {badge} {} failed {timing}{cache}", o.input.display());
        cli_audit::print_checks_human(&outcome.checks, outcome.source.as_deref());
        for err in &outcome.errors {
            diagnostics::print_error_human(err);
        }
    }
    let _ = std::io::stdout().flush();
    let _ = std::io::stderr().flush();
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
    let first = execute_watch_cycle(o, &mut cache);
    let mut last_ok = first.ok;
    emit_cycle(o, cycle, &first);

    if max_cycles.is_some_and(|limit| cycle >= limit) {
        return Ok(last_ok);
    }

    let mut missing_ticks = 0u8;
    loop {
        thread::sleep(poll_interval);
        let current_snapshot = snapshot_files(&watched);
        if current_snapshot == prev_snapshot {
            missing_ticks = 0;
            continue;
        }
        // Editors often save via rename (brief NotFound window). Wait one tick before treating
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
        let outcome = execute_watch_cycle(o, &mut cache);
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
    fn title_from_path_formats_cleanly() {
        assert_eq!(title_from_path(Path::new("my_bracket.part")), "My bracket");
        assert_eq!(title_from_path(Path::new("dir/end-cap.part")), "End cap");
    }
}
