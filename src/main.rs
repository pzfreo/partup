use std::{collections::BTreeMap, env, fs, io::Write, path::PathBuf, process::ExitCode};
const USAGE: &str = "Usage: partwright check FILE [--set NAME=VALUE]...\n       partwright build FILE -o OUTPUT.step [--ap242] [--set NAME=VALUE]...";
struct Options {
    ap242: bool,
    input: PathBuf,
    output: Option<PathBuf>,
    overrides: BTreeMap<String, f64>,
}
fn options() -> Option<Options> {
    let mut args = env::args_os().skip(1);
    let build = match args.next()?.to_str()? {
        "check" => false,
        "build" => true,
        _ => return None,
    };
    let input = args.next()?.into();
    let mut ap242 = false;
    let mut output = None;
    let mut overrides = BTreeMap::new();
    while let Some(flag) = args.next() {
        if build && flag == "--ap242" && !ap242 {
            ap242 = true;
            continue;
        }
        let value = args.next()?;
        match flag.to_str()? {
            "-o" if build && output.is_none() => output = Some(value.into()),
            "--set" => {
                let (key, n) = value.to_str()?.split_once('=')?;
                if key.is_empty() || overrides.insert(key.into(), n.parse().ok()?).is_some() {
                    return None;
                }
            }
            _ => return None,
        }
    }
    if build && output.is_none() {
        return None;
    }
    Some(Options {
        ap242,
        input,
        output,
        overrides,
    })
}
fn run(o: Options) -> Result<(), Box<dyn std::error::Error>> {
    let source = fs::read_to_string(&o.input).map_err(|e| format!("{}: {e}", o.input.display()))?;
    let model = partwright::parse(&source)
        .and_then(|p| partwright::evaluate(&p, &o.overrides))
        .map_err(|e| format!("{}:{e}", o.input.display()))?;
    if let Some(path) = o.output {
        if model.metadata != Default::default()
            || !model.frames.is_empty()
            || !model.frame_sets.is_empty()
        {
            eprintln!(
                "warning: manufacturing metadata, colour and named frames are retained in the IR only and omitted from STEP"
            );
        }
        let data = if o.ap242 {
            partwright::export_ap242(&model)?
        } else {
            partwright::export_step(&model)?
        };
        let mut file =
            fs::File::create_new(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        if let Err(e) = file.write_all(data.as_bytes()) {
            drop(file);
            let _ = fs::remove_file(&path);
            return Err(e.into());
        }
        println!("Wrote {}", path.display());
    } else {
        let [w, d, h] = model.dimensions();
        println!("{}: {w} x {d} x {h} mm", model.name);
    }
    Ok(())
}
fn main() -> ExitCode {
    if env::args_os().nth(1).is_some_and(|v| v == "--help") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let Some(o) = options() else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    match run(o) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
