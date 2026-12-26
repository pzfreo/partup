use partup::ir::{Measurements, Parameter};
use serde_json::json;
use std::{collections::BTreeMap, env, fs, path::PathBuf, process::ExitCode};

const USAGE: &str = "PartUp  |  Partdown 2 and Partdown 3 preview to STEP

Usage: partup <command> [options]

  example  List bundled designs or print their source
  check    Validate a design and show dimensions
  info     Inspect parameters, ranges and geometry
  build    Write a STEP file
  render   Write a PNG preview

Quick start
  partup example jig > jig.part
  partup info jig.part
  partup build jig.part --set pitch=26 -o wide.step

Use partup <command> --help for options, or --version for the version.";
const EXAMPLES: &[(&str, &str)] = &[
    ("blank", include_str!("../examples/blank.part")),
    ("jig", include_str!("../examples/jig.part")),
    ("bearing", include_str!("../examples/bearing.part")),
    ("hub", include_str!("../examples/hub.part")),
    ("roller", include_str!("../examples/roller.part")),
    ("flange", include_str!("../examples/flange.part")),
    ("elbow", include_str!("../examples/elbow.part")),
    ("bushing", include_str!("../examples/bushing.part")),
    ("coupon", include_str!("../examples/coupon.part")),
    ("mount", include_str!("../examples/mount.part")),
    ("rail", include_str!("../examples/rail.part")),
    ("fin", include_str!("../examples/fin.part")),
    ("pin", include_str!("../examples/pin.part")),
];
fn help(cmd: &str) -> Result<(), String> {
    match cmd {
        "check" => println!(
            "Usage: partup check FILE [--json] [--set NAME=VALUE]...\n\nBuild the model in memory and print dimensions in mm. No file is written."
        ),
        "render" => println!(
            "Usage: partup render FILE [-o OUTPUT.png] [--view VIEW] [--clip SPEC]... [--json] [--force] [--set NAME=VALUE]...\n\nWrite a 768 × 768 orthographic preview. Use --force to replace an existing output.\n  --view VIEW          Camera preset: iso (default), iso-back, iso-bottom, front, back, right, left, top, bottom, sheet\n  --clip SPEC          Section half-space clip [+-]x|y|z[=<mm>] (repeatable; defaults to keeping <= offset)"
        ),
        "info" => println!(
            "Usage: partup info FILE [--slices AXIS[:COUNT]] [--set NAME=VALUE]... [--json]\n\nShow the resolved dimensions, bounding box, volume, solid count, parameters and ranges.\n  --slices AXIS[:COUNT]  Sample cross-section areas along x, y, or z (default {} stations)\n  --json                 Emit machine-readable output.",
            partup::DEFAULT_SLICE_COUNT
        ),
        "build" => println!(
            "Usage: partup build FILE [--json] [--force] [-o OUTPUT.step] [--set NAME=VALUE]... [--ap242] [--no-uuids | --uuid-namespace UUID]\n\n  -o, --output PATH    Write to PATH (default: FILE with .step extension)\n  --ap242              Request AP242 even without manufacturing data\n  --no-uuids           Omit stable AP242 identifiers\n  --uuid-namespace UUID  Use this part namespace and select AP242\n\nUse --force to replace an existing output after success. Geometry defaults to AP214. PMI selects AP242.\nAssembly files produce a flat AP214 snapshot of the declared pose."
        ),
        "example" => {
            println!(
                "Usage: partup example [NAME]\n\nList examples or write one to stdout.\n  partup example bearing > plate.part"
            );
            return Ok(());
        }
        _ => return Err(format!("unknown command '{cmd}'")),
    }
    if cmd != "info" {
        println!("  --json               Write one JSON result with warnings and located errors");
    }
    println!(
        "  --set NAME=VALUE     Override a parameter. Repeat for multiple values.\n                       Lengths use mm and angles use degrees."
    );
    Ok(())
}
#[derive(Default)]
struct Options {
    cmd: String,
    ap242: bool,
    uuids: partup::UuidPolicy,
    json: bool,
    force: bool,
    view: Option<partup::RenderView>,
    clips: Vec<partup::ClipPlane>,
    slices: Option<(partup::ClipAxis, usize)>,
    input: PathBuf,
    output: Option<PathBuf>,
    overrides: BTreeMap<String, f64>,
}
fn options() -> Result<Option<Options>, String> {
    let mut args = env::args_os().skip(1).peekable();
    let Some(cmd) = args.next() else {
        return Err(USAGE.into());
    };
    let cmd = cmd.into_string().map_err(|_| "invalid command")?;
    match cmd.as_str() {
        "-h" | "--help" => {
            println!("{USAGE}");
            return Ok(None);
        }
        "-V" | "--version" => {
            println!("partup {}", env!("CARGO_PKG_VERSION"));
            return Ok(None);
        }
        "help" => {
            if let Some(topic) = args.next() {
                help(topic.to_str().ok_or("invalid command")?)?;
            } else {
                println!("{USAGE}");
            }
            return Ok(None);
        }
        "example" | "render" | "build" | "check" | "info" => {}
        _ => return Err(format!("unknown command '{cmd}'")),
    }
    let mut o = Options {
        cmd,
        ..Default::default()
    };
    let mut positional = false;
    while let Some(arg) = args.next() {
        let flag = arg.to_string_lossy();
        match if positional { "" } else { &flag } {
            "--" => positional = true,
            "-h" | "--help" => {
                help(&o.cmd)?;
                return Ok(None);
            }
            "--ap242" if o.cmd == "build" && !o.ap242 => o.ap242 = true,
            "--no-uuids" | "--uuid-namespace" if o.cmd == "build" => {
                if o.uuids != partup::UuidPolicy::PartName {
                    return Err("specify only one UUID option".into());
                }
                o.uuids = if flag == "--no-uuids" {
                    partup::UuidPolicy::Disabled
                } else {
                    let value = args.next().ok_or("expected UUID after --uuid-namespace")?;
                    partup::UuidPolicy::Namespace(value.into_string().map_err(|_| "invalid UUID")?)
                };
            }
            "--force" if matches!(o.cmd.as_str(), "build" | "render") && !o.force => o.force = true,
            "--view" if o.cmd == "render" && o.view.is_none() => {
                let value = args.next().ok_or("expected view preset after --view")?;
                let spec = value.to_str().ok_or("invalid view preset")?;
                o.view = Some(partup::RenderView::parse(spec)?);
            }
            "--clip" if o.cmd == "render" => {
                let value = args.next().ok_or("expected clip spec after --clip")?;
                let spec = value.to_str().ok_or("invalid clip spec")?;
                let clip = partup::ClipPlane::parse(spec)?;
                if !o.clips.contains(&clip) {
                    o.clips.push(clip);
                }
            }
            "--slices" if o.cmd == "info" && o.slices.is_none() => {
                let value = args.next().ok_or("expected AXIS[:COUNT] after --slices")?;
                let spec = value.to_str().ok_or("invalid slices spec")?;
                o.slices = Some(partup::parse_slice_spec(spec)?);
            }
            "--json" if o.cmd != "example" && !o.json => o.json = true,
            "-o" | "--output"
                if matches!(o.cmd.as_str(), "build" | "render") && o.output.is_none() =>
            {
                o.output = Some(args.next().ok_or("expected an output path")?.into())
            }
            "--set" if o.cmd != "example" => {
                let pair = args.next().ok_or("expected NAME=VALUE after --set")?;
                let (name, n) = pair
                    .to_str()
                    .and_then(|p| p.split_once('='))
                    .ok_or("expected NAME=VALUE after --set")?;
                let n = n
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite())
                    .ok_or_else(|| format!("expected a finite number for '{name}'"))?;
                if name.is_empty() || o.overrides.insert(name.into(), n).is_some() {
                    return Err(format!("empty or duplicate parameter '{name}'"));
                }
            }
            f if f.starts_with('-') => {
                return Err(format!("unknown or repeated option '{f}' for {}", o.cmd));
            }
            _ if o.input.as_os_str().is_empty() => o.input = arg.into(),
            _ => return Err(format!("unexpected argument '{flag}'")),
        }
    }
    if o.cmd == "example" {
        if o.input.as_os_str().is_empty() {
            for (name, _) in EXAMPLES {
                println!("{name}");
            }
        } else {
            let (_, source) = EXAMPLES
                .iter()
                .find(|(name, _)| o.input.as_os_str() == *name)
                .ok_or("unknown example. Run 'partup example' to list names")?;
            print!("{source}");
        }
        return Ok(None);
    }
    if o.input.as_os_str().is_empty() {
        return Err(format!("missing input file for {}", o.cmd));
    }
    if matches!(o.cmd.as_str(), "build" | "render") && o.output.is_none() {
        o.output = Some(
            o.input
                .with_extension(if o.cmd == "build" { "step" } else { "png" }),
        );
    }
    Ok(Some(o))
}
struct InfoReport<'a> {
    version: partup::LanguageVersion,
    name: &'a str,
    measurements: &'a Measurements,
    faces: usize,
    parameters: &'a [Parameter],
    pmi: bool,
    slices: Option<(partup::ClipAxis, &'a [partup::CrossSection])>,
    as_json: bool,
}

fn info(r: InfoReport<'_>) {
    let g = r.measurements;
    if r.as_json {
        let parameters = r
            .parameters
            .iter()
            .map(|p| {
                json!({
                    "name": p.name,
                    "label": p.label,
                    "kind": format!("{:?}", p.kind),
                    "default": p.default,
                    "value": p.value,
                    "range": p.bounded.then_some(p.range),
                })
            })
            .collect::<Vec<_>>();
        let mut payload = json!({
            "partdown_version": r.version as u8,
            "name": r.name,
            "dimensions_mm": g.dimensions,
            "bbox_min_mm": g.bbox_min,
            "bbox_max_mm": g.bbox_max,
            "volume_mm3": g.volume,
            "centroid_mm": g.centroid,
            "solids": g.solids,
            "faces": r.faces,
            "parameters": parameters,
            "has_pmi": r.pmi,
        });
        if let Some((axis, sections)) = r.slices {
            let map = payload.as_object_mut().unwrap();
            map.insert("slice_axis".into(), json!(axis.as_str()));
            map.insert(
                "slices".into(),
                json!(
                    sections
                        .iter()
                        .map(|s| json!({
                            "station_mm": s.station_mm,
                            "area_mm2": s.area_mm2,
                            "extents_mm": s.extents_mm,
                        }))
                        .collect::<Vec<_>>()
                ),
            );
        }
        println!("{payload}");
        return;
    }
    let [x, y, z] = g.dimensions;
    let [x0, y0, z0] = g.bbox_min;
    let [x1, y1, z1] = g.bbox_max;
    println!(
        "{}\n  Size     {x:.3} × {y:.3} × {z:.3} mm\n  Bounds   [{x0:.3}, {y0:.3}, {z0:.3}] .. [{x1:.3}, {y1:.3}, {z1:.3}] mm\n  Volume   {:.3} mm³\n  Solids   {}\n  Faces    {}",
        r.name, g.volume, g.solids, r.faces
    );
    if let Some((axis, sections)) = r.slices {
        let [u_ax, v_ax] = axis.plane_axes();
        println!(
            "\nCross-sections along {} (mm | area mm² | {u_ax} × {v_ax} mm)",
            axis.as_str()
        );
        for s in sections {
            println!(
                "  {:>8.3}   {:>10.3}   {:.3} × {:.3}",
                s.station_mm, s.area_mm2, s.extents_mm[0], s.extents_mm[1]
            );
        }
    }
    if !r.parameters.is_empty() {
        println!("\nParameters (override with --set NAME=VALUE)");
    }
    for p in r.parameters {
        let bounds = if p.bounded {
            format!("   range {}..{}", p.range[0], p.range[1])
        } else {
            String::new()
        };
        println!(
            "  {} = {}   {:?}   default {}{bounds}",
            p.name, p.value, p.kind, p.default
        );
    }
}
mod diagnostics;
mod output;
use diagnostics::{Failure, diagnostic};

fn run(o: &Options) -> Result<(), Failure> {
    let output = o
        .output
        .as_ref()
        .map(|p| output::Pending::new(p, &o.input, o.force))
        .transpose()?;
    let source = fs::read_to_string(&o.input).map_err(|e| diagnostic(&o.input, "E_INPUT", e))?;
    let ap242 = o.ap242 || matches!(o.uuids, partup::UuidPolicy::Namespace(_));
    let doc = partup::document_header(&source)
        .map_err(|e| diagnostics::syntax(&o.input, &source, e, false))?;
    let mut warnings = vec![];
    let mut warn = |s: &str| {
        if !o.json || o.cmd == "info" {
            eprintln!("warning: {s}")
        }
        warnings.push(s.to_owned());
    };
    let facets = "faceted geometry. Sculpts and reconstructed STL surfaces are approximate. Check fits and small features before manufacture.";
    let geometry = |e: String| diagnostics::model(&o.input, &source, e);
    let export = |e: String| diagnostic(&o.input, "E_EXPORT", e);
    let render = |e: String| diagnostic(&o.input, "E_RENDER", e);
    let (name, g, version) = if doc.kind == partup::DocumentKind::Assembly {
        if ap242 {
            return Err(export(
                "assembly export supports the declared pose and AP214 only".into(),
            ));
        }
        let a = partup::compile_assembly_with(&source, &o.input, &o.overrides).map_err(geometry)?;
        if a.uses_facets {
            warn(facets)
        }
        if o.cmd == "info" {
            let sliced = o
                .slices
                .map(|(axis, count)| a.slice_profile(axis, count).map(|s| (axis, s)))
                .transpose()
                .map_err(geometry)?;
            info(InfoReport {
                version: a.version,
                name: &a.name,
                measurements: &a.measurements,
                faces: a.faces,
                parameters: &a.parameters,
                pmi: false,
                slices: sliced.as_ref().map(|(ax, s)| (*ax, s.as_slice())),
                as_json: o.json,
            });
            return Ok(());
        }
        if let Some(out) = output {
            if o.cmd == "render" {
                let ro = partup::RenderOptions {
                    view: o.view.unwrap_or_default(),
                    clips: o.clips.clone(),
                };
                out.publish(&a.render_png_with(&ro).map_err(render)?)?
            } else {
                warn(
                    "exporting all solids in the declared pose without assembly hierarchy, joints or metadata",
                );
                out.publish(a.export_step().map_err(export)?.as_bytes())?
            }
        }
        (a.name, a.measurements, a.version)
    } else {
        let part =
            partup::parse(&source).map_err(|e| diagnostics::syntax(&o.input, &source, e, true))?;
        if o.cmd != "info" && !o.overrides.is_empty() {
            diagnostics::check_names(&part, o)?;
        }
        let compiled = partup::compile_at(&part, &o.overrides, &o.input).map_err(geometry)?;
        let model = compiled.model();
        if model.uses_facets() {
            warn(facets)
        }
        if o.cmd == "info" {
            let sliced = o
                .slices
                .map(|(axis, count)| compiled.slice_profile(axis, count).map(|s| (axis, s)))
                .transpose()
                .map_err(geometry)?;
            let measurements = model.measurements();
            info(InfoReport {
                version: part.version,
                name: &model.name,
                measurements: &measurements,
                faces: model.topology.face_count,
                parameters: &model.parameters,
                pmi: !model.pmi.is_empty(),
                slices: sliced.as_ref().map(|(ax, s)| (*ax, s.as_slice())),
                as_json: o.json,
            });
            return Ok(());
        }
        if let Some(out) = output {
            if o.cmd == "render" {
                let ro = partup::RenderOptions {
                    view: o.view.unwrap_or_default(),
                    clips: o.clips.clone(),
                };
                out.publish(&compiled.render_png_with(&ro).map_err(render)?)?
            } else {
                if model.metadata != Default::default()
                    || !model.frames.is_empty()
                    || !model.frame_sets.is_empty()
                {
                    warn(
                        "manufacturing metadata, colour and named frames are retained in the IR only and omitted from STEP",
                    );
                }
                let data = if ap242 || !model.pmi.is_empty() {
                    compiled.export_ap242_with_uuids(&o.uuids)
                } else {
                    compiled.export_step()
                }
                .map_err(|e| export(e.to_string()))?;
                out.publish(data.as_bytes())?
            }
        }
        let g = model.measurements();
        (model.name.clone(), g, part.version)
    };
    if o.json {
        let mut payload = json!({"ok":true,"command":o.cmd,"file":o.input.to_string_lossy(),"partdown_version":version as u8,"name":name,"dimensions_mm":g.dimensions,"volume_mm3":g.volume,"solids":g.solids,"output":o.output.as_ref().map(|p|p.to_string_lossy()),"warnings":warnings,"errors":[]});
        if o.cmd == "render" {
            let map = payload.as_object_mut().unwrap();
            map.insert("view".into(), json!(o.view.unwrap_or_default().as_str()));
            if !o.clips.is_empty() {
                map.insert(
                    "clips".into(),
                    json!(o.clips.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
                );
            }
        }
        println!("{payload}");
    } else if let Some(path) = &o.output {
        println!("Wrote {}", path.display())
    } else {
        let [w, d, h] = g.dimensions;
        println!("{name}: {w} x {d} x {h} mm");
    }
    Ok(())
}

fn main() -> ExitCode {
    let o = match options() {
        Ok(Some(o)) => o,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            let cmd = env::args_os().nth(1).unwrap_or_default();
            if matches!(cmd.to_str(), Some("check" | "build" | "render"))
                && env::args_os()
                    .skip(2)
                    .take_while(|x| x != "--")
                    .any(|x| x == "--json")
            {
                println!(
                    "{}",
                    json!({"ok":false,"command":cmd.to_string_lossy(),"errors":[{"file":null,"line":null,"column":null,"message":e,"code":"E_USAGE"}],"warnings":[]})
                );
            } else {
                eprintln!("error: {e}\nRun 'partup --help' for usage.")
            }
            return ExitCode::from(2);
        }
    };
    match run(&o) {
        Ok(()) => ExitCode::SUCCESS,
        Err(errors) => {
            if o.json && o.cmd != "info" {
                println!(
                    "{}",
                    json!({"ok":false,"command":o.cmd,"file":o.input.to_string_lossy(),"errors":errors,"warnings":[]})
                );
            } else {
                for d in errors {
                    let file = d["file"].as_str().unwrap_or_default();
                    let message = d["message"].as_str().unwrap_or_default();
                    if d["line"].is_null() {
                        eprintln!("error: {file}: {message}")
                    } else {
                        eprintln!("error: {file}:{}:{}: {message}", d["line"], d["column"])
                    }
                }
            }
            ExitCode::FAILURE
        }
    }
}
