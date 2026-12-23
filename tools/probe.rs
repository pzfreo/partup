//! One process per untrusted input. Output is a stage name and optional
//! analytic reference measurements for the independent verifier.
use partwright::{Section, check_preamble, evaluate, export_step, parse};
use std::{env, f64::consts::PI, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let input = fs::read_to_string(args.next().unwrap()).unwrap();
    let output = args.next().unwrap();
    let preamble = check_preamble(&input).is_ok();
    let ast = match parse(&input) {
        Ok(ast) => ast,
        Err(e) => {
            eprintln!("{e}");
            println!("{}", if preamble { "preamble" } else { "input" });
            return;
        }
    };
    let model = match evaluate(&ast, &Default::default()) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("{e}");
            println!("parsed");
            return;
        }
    };
    let data = match export_step(&model) {
        Ok(data) => data,
        Err(e) => {
            eprintln!("{e}");
            println!("evaluated");
            return;
        }
    };
    fs::write(output, data).unwrap();
    let [w, d, h] = model.dimensions();
    let (area, bore) = match model.section {
        Section::Rectangle { bore, .. } => (w * d, bore.unwrap_or(0.)),
        Section::Circle { diameter } => (PI * diameter.powi(2) / 4., 0.),
    };
    let (diameter, [x, y]) = model
        .hole
        .as_ref()
        .map_or((bore, [0., 0.]), |op| (op.diameter, op.center));
    let removed = PI * diameter.powi(2) / 4.;
    let volume = (area - removed) * h;
    let scale = -removed / (area - removed);
    println!(
        "exported {w} {d} {h} {volume} {} {} {} {diameter}",
        x * scale,
        y * scale,
        h / 2.
    );
}
