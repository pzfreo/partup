use std::{env, fs, process::ExitCode};

fn main() -> ExitCode {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if args.len() != 2 || args[0] != "check" {
        eprintln!("Usage: partwright check FILE");
        return if args.len() == 1 && args[0] == "--help" {
            ExitCode::SUCCESS
        } else {
            ExitCode::from(2)
        };
    }
    let path = std::path::Path::new(&args[1]);
    match fs::read_to_string(path)
        .map_err(|e| e.to_string())
        .and_then(|s| partwright::parse_blank(&s))
    {
        Ok(part) => {
            let [w, d, h] = part.dimensions;
            println!("{}: {w} x {d} x {h} mm", part.name);
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{}:{e}", path.display());
            ExitCode::FAILURE
        }
    }
}
