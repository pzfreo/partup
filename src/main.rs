use partup::ir::{Measurements, Parameter};
use serde_json::json;
use std::{collections::BTreeMap, env, fs, io::Write, path::PathBuf, process::ExitCode};

const USAGE: &str = "PartUp  |  Partdown 2 and Partdown 3 preview to STEP

Usage: partup <command> [options]

  example  List bundled designs or print their source
  check    Validate a design and show dimensions
  info     Inspect parameters, ranges and geometry
  build    Write a new STEP file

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
            "Usage: partup check FILE [--set NAME=VALUE]...\n\nBuild the model in memory and print dimensions in mm. No file is written."
        ),
        "info" => println!(
            "Usage: partup info FILE [--set NAME=VALUE]... [--json]\n\nShow the resolved dimensions, volume, solid count, parameters and ranges.\n  --json    Emit machine-readable output."
        ),
        "build" => println!(
            "Usage: partup build FILE [-o OUTPUT.step] [--set NAME=VALUE]... [--ap242] [--no-uuids | --uuid-namespace UUID]\n\n  -o, --output PATH    Write to PATH (default: FILE with .step extension)\n  --ap242              Request AP242 even without manufacturing data\n  --no-uuids           Omit stable AP242 identifiers\n  --uuid-namespace UUID  Use this part namespace and select AP242\n\nExisting files are never replaced. Geometry defaults to AP214. PMI selects AP242.\nAssembly files produce a flat AP214 snapshot of the declared pose."
        ),
        "example" => {
            println!(
                "Usage: partup example [NAME]\n\nList examples or write one to stdout.\n  partup example bearing > plate.part"
            );
            return Ok(());
        }
        _ => return Err(format!("unknown command '{cmd}'")),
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
        "example" | "build" | "check" | "info" => {}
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
            "--json" if o.cmd == "info" && !o.json => o.json = true,
            "-o" | "--output" if o.cmd == "build" && o.output.is_none() => {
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
    if o.cmd == "build" && o.output.is_none() {
        o.output = Some(o.input.with_extension("step"));
    }
    Ok(Some(o))
}
fn info(
    version: partup::LanguageVersion,
    name: &str,
    g: &Measurements,
    faces: usize,
    parameters: &[Parameter],
    pmi: bool,
    as_json: bool,
) {
    if as_json {
        let parameters=parameters.iter().map(|p|json!({"name":p.name,"label":p.label,"kind":format!("{:?}",p.kind),"default":p.default,"value":p.value,"range":p.bounded.then_some(p.range)})).collect::<Vec<_>>();
        println!(
            "{}",
            json!({"partdown_version":version as u8,"name":name,"dimensions_mm":g.dimensions,"volume_mm3":g.volume,"centroid_mm":g.centroid,"solids":g.solids,"faces":faces,"parameters":parameters,"has_pmi":pmi})
        );
        return;
    }
    let [x, y, z] = g.dimensions;
    println!(
        "{}\n  Size     {x:.3} × {y:.3} × {z:.3} mm\n  Volume   {:.3} mm³\n  Solids   {}\n  Faces    {}",
        name, g.volume, g.solids, faces
    );
    if !parameters.is_empty() {
        println!("\nParameters (override with --set NAME=VALUE)");
    }
    for p in parameters {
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
fn run(o: Options) -> Result<(), Box<dyn std::error::Error>> {
    let source = fs::read_to_string(&o.input).map_err(|e| format!("{}: {e}", o.input.display()))?;
    let ap242 = o.ap242 || matches!(o.uuids, partup::UuidPolicy::Namespace(_));
    let doc = partup::document_header(&source).map_err(|e| format!("{}:{e}", o.input.display()))?;
    if doc.kind == partup::DocumentKind::Assembly {
        if ap242 {
            return Err("assembly export supports the declared pose and AP214 only".into());
        }
        let a = partup::compile_assembly_with(&source, &o.input, &o.overrides)?;
        if a.uses_facets {
            warn_facets();
        }
        if o.cmd == "info" {
            info(
                a.version,
                &a.name,
                &a.measurements,
                a.faces,
                &a.parameters,
                false,
                o.json,
            )
        } else if let Some(path) = o.output {
            eprintln!(
                "warning: exporting all solids in the declared pose without assembly hierarchy, joints or metadata"
            );
            write_step(path, &a.export_step()?)?;
        } else {
            let [w, d, h] = a.measurements.dimensions;
            println!("{}: {w} x {d} x {h} mm", a.name);
        }
        return Ok(());
    }
    let part = partup::parse(&source).map_err(|e| format!("{}:{e}", o.input.display()))?;
    let model = partup::evaluate_at(&part, &o.overrides, &o.input)
        .map_err(|e| format!("{}:{e}", o.input.display()))?;
    if model.uses_facets() {
        warn_facets();
    }
    if o.cmd == "info" {
        info(
            part.version,
            &model.name,
            &model.measurements(),
            model.topology.face_count,
            &model.parameters,
            !model.pmi.is_empty(),
            o.json,
        );
    } else if let Some(path) = o.output {
        if model.metadata != Default::default()
            || !model.frames.is_empty()
            || !model.frame_sets.is_empty()
        {
            eprintln!(
                "warning: manufacturing metadata, colour and named frames are retained in the IR only and omitted from STEP"
            );
        }
        let data = if ap242 || !model.pmi.is_empty() {
            partup::export_ap242_with_uuids(&model, &o.uuids)?
        } else {
            partup::export_step(&model)?
        };
        write_step(path, &data)?;
    } else {
        let [w, d, h] = model.dimensions();
        println!("{}: {w} x {d} x {h} mm", model.name);
    }
    Ok(())
}

fn main() -> ExitCode {
    let o = match options() {
        Ok(Some(o)) => o,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}\nRun 'partup --help' for usage.");
            return ExitCode::from(2);
        }
    };
    match run(o) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn write_step(path: std::path::PathBuf, data: &str) -> Result<(), Box<dyn std::error::Error>> {
    let mut file = fs::File::create_new(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Err(e) = file.write_all(data.as_bytes()) {
        drop(file);
        let _ = fs::remove_file(&path);
        return Err(e.into());
    }
    println!("Wrote {}", path.display());
    Ok(())
}

fn warn_facets() {
    eprintln!(
        "warning: faceted geometry. Sculpts and reconstructed STL surfaces are approximate. Check fits and small features before manufacture."
    );
}
