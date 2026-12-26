//! One process per untrusted input. Output is a stage name and optional
//! analytic reference measurements for the independent verifier.
use partup::{ErrorKind, check_preamble, compile_at, parse};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let path = std::path::PathBuf::from(args.next().unwrap());
    let input = fs::read_to_string(&path).unwrap();
    let output = args.next().unwrap();
    if partup::is_assembly(&input) {
        let a = match partup::compile_assembly(&input, &path) {
            Ok(a) => a,
            Err(e) => {
                eprintln!("{e}");
                println!("input");
                return;
            }
        };
        match a.export_step() {
            Ok(data) => fs::write(output, data).unwrap(),
            Err(e) => {
                eprintln!("{e}");
                println!("evaluated");
                return;
            }
        }
        let m = a.measurements;
        let [w, d, h] = m.dimensions;
        let [x, y, z] = m.centroid;
        print!(
            "exported {w} {d} {h} {} {x} {y} {z} {} brep {}",
            m.volume, m.solids, a.faces
        );
        for n in a.cylinders.iter().flatten() {
            print!(" {n}");
        }
        println!();
        return;
    }
    let preamble = check_preamble(&input).is_ok();
    let ast = match parse(&input) {
        Ok(ast) => ast,
        Err(e) => {
            eprintln!("{e}");
            println!("{}", if preamble { "preamble" } else { "input" });
            return;
        }
    };
    let compiled = match compile_at(&ast, &Default::default(), &path) {
        Ok(c) => c,
        Err(e) => {
            if e.kind() == ErrorKind::Kernel {
                eprintln!("kernel: {}", e.message());
                println!("kernel");
            } else {
                eprintln!("{}", e.message());
                println!("parsed");
            }
            return;
        }
    };
    let data = match compiled.export_step() {
        Ok(data) => data,
        Err(e) => {
            eprintln!("{e}");
            println!("evaluated");
            return;
        }
    };
    let model = compiled.into_model();
    fs::write(output, data).unwrap();
    let m = model.measurements();
    let [w, d, h] = m.dimensions;
    let [x, y, z] = m.centroid;
    let axis = model
        .first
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
