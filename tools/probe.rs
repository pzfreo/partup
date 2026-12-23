//! One process per untrusted input. Output is a stage name and optional
//! analytic reference measurements for the independent verifier.
use partwright::{check_preamble, evaluate, export_step, parse};
use std::{env, fs};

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
            println!(
                "{}",
                if e.starts_with("kernel:") {
                    "kernel"
                } else {
                    "parsed"
                }
            );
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
    let m = model.measurements();
    let [w, d, h] = m.dimensions;
    let [x, y, z] = m.centroid;
    let axis = model
        .plane
        .world([0., 0.], 1.)
        .iter()
        .position(|v| *v != 0.)
        .unwrap();
    print!("exported {w} {d} {h} {} {x} {y} {z} {}", m.volume, m.solids);
    if model.evaluated.is_some() {
        print!(" brep {}", model.topology.face_count);
        for values in &model.topology.cylinders {
            for n in values {
                print!(" {n}");
            }
        }
    } else {
        print!(" {axis}");
        for diameter in m.diameters {
            print!(" {diameter}");
        }
    }
    println!();
}
