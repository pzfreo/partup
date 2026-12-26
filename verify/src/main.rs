//! Independent black-box check of the CLI. Run from the project root.
use quiddity::{correspondence, kernel, recognition};
use std::{f64::consts::PI, fs, process::Command};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-6 + expected.abs() * 1e-10,
        "expected {expected}, got {actual}"
    );
}

enum Detail {
    Through(usize, Vec<f64>),
    Boundary(usize, Vec<[f64; 7]>),
}
fn inspect(
    path: &std::path::Path,
    [w, d, h]: [f64; 3],
    volume: f64,
    centroid: [f64; 3],
    solids: usize,
    detail: Detail,
) {
    let part = conformance::load(path).unwrap();
    assert_eq!(part.solids.len(), solids);
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut total = 0.;
    let mut moment = [0.; 3];
    for i in 0..solids {
        let mass = part.solid_inertia(i).unwrap();
        assert!(mass.volume > 0.);
        total += mass.volume;
        let bounds = part.solid_bounds(i);
        for k in 0..3 {
            lo[k] = lo[k].min(bounds.min[k]);
            hi[k] = hi[k].max(bounds.max[k]);
            moment[k] += mass.centroid[k] * mass.volume;
        }
    }
    near(total, volume);
    let dims = [w, d, h];
    for k in 0..3 {
        near(hi[k] - lo[k], dims[k]);
        near(moment[k] / total, centroid[k]);
    }
    let (normal, mut bores) = match detail {
        Detail::Through(axis, holes) => (axis, holes),
        Detail::Boundary(count, mut cylinders) => {
            assert_eq!(part.faces.len(), count, "face count changed");
            for face in &part.faces {
                if let kernel::geom::Surface::Cylinder { frame, radius } = &face.surface {
                    let z = frame.z;
                    let p = frame.origin;
                    let along: f64 = (0..3).map(|i| p[i] * z[i]).sum();
                    let matches = |c: &[f64; 7]| {
                        let dot: f64 = (0..3).map(|i| z[i] * c[i + 1]).sum();
                        (radius - c[0]).abs() < 1e-6
                            && (dot.abs() - 1.).abs() < 1e-9
                            && (0..3).all(|i| (p[i] - along * z[i] - c[4 + i]).abs() < 1e-6)
                    };
                    let i = cylinders
                        .iter()
                        .position(matches)
                        .expect("unexpected cylinder radius or axis");
                    cylinders.swap_remove(i);
                }
            }
            assert!(cylinders.is_empty(), "missing cylinder surfaces");
            return;
        }
    };
    let recognition = correspondence::recognise(&part);
    let doc = recognition::document(&recognition, part.faces.len());
    let mut holes: Vec<_> = doc.records.iter().filter(|r| r.family == "holes").collect();
    assert_eq!(holes.len(), bores.len());
    holes.sort_by(|a, b| {
        a.parameters["diameter"]
            .as_f64()
            .unwrap()
            .total_cmp(&b.parameters["diameter"].as_f64().unwrap())
    });
    bores.sort_by(f64::total_cmp);
    for (record, diameter) in holes.into_iter().zip(bores) {
        let hole = &record.parameters;
        assert!(matches!(
            record.evidence_status,
            recognition::EvidenceStatus::Verified
        ));
        assert_eq!(hole["bottom"], "through");
        near(hole["diameter"].as_f64().unwrap(), diameter);
        near(hole["depth"].as_f64().unwrap(), dims[normal]);
        near(hole["axis"][normal].as_f64().unwrap().abs(), 1.);
    }
}
mod conformance;
fn main() {
    if matches!(
        std::env::args_os()
            .nth(1)
            .as_deref()
            .and_then(|s| s.to_str()),
        Some("--audit" | "--compare")
    ) {
        if let Err(e) = conformance::run() {
            eprintln!("{e}");
            std::process::exit(1);
        }
        return;
    }
    if std::env::args_os().nth(1).as_deref() == Some(std::ffi::OsStr::new("--inspect")) {
        let path = std::env::args_os().nth(2).unwrap();
        let mut args = std::env::args().skip(3);
        let [w, d, h, volume, x, y, z] =
            std::array::from_fn(|_| args.next().unwrap().parse::<f64>().unwrap());
        let count = args.next().unwrap().parse().unwrap();
        let mode = args.next().unwrap();
        let detail = if mode == "brep" {
            let faces = args.next().unwrap().parse().unwrap();
            let data: Vec<f64> = args.map(|s| s.parse().unwrap()).collect();
            let (chunks, remainder) = data.as_chunks::<7>();
            assert!(
                remainder.is_empty(),
                "expected 7 values per cylinder surface, got {} values",
                data.len()
            );
            Detail::Boundary(faces, chunks.to_vec())
        } else {
            Detail::Through(
                mode.parse().unwrap(),
                args.map(|s| s.parse().unwrap()).collect(),
            )
        };
        inspect(
            std::path::Path::new(&path),
            [w, d, h],
            volume,
            [x, y, z],
            count,
            detail,
        );
        return;
    }

    let cli = std::env::args_os()
        .nth(1)
        .expect("pass path to partup executable");
    let dir = std::env::temp_dir().join(format!("partup-verify-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    for (name, settings, [w, d, h], volume, bore) in [
        ("blank", &[][..], [32., 18.5, 4.], 2368., None),
        ("pin", &[][..], [6., 6., 15.], 135. * PI, None),
        (
            "coupon",
            &[][..],
            [40., 20., 5.],
            4000. - 80. * PI,
            Some(8.),
        ),
        (
            "coupon",
            &["span=50", "bore=10"][..],
            [50., 25., 6.],
            7500. - 150. * PI,
            Some(10.),
        ),
        (
            "bearing",
            &[][..],
            [60., 40., 10.],
            24000. - 360. * PI,
            Some(12.),
        ),
    ] {
        let path = dir.join(format!("{name}.step"));
        let mut cmd = Command::new(&cli);
        cmd.arg("build")
            .arg(format!("examples/{name}.part"))
            .arg("-o")
            .arg(&path);
        for s in settings {
            cmd.args(["--set", *s]);
        }
        assert!(cmd.status().unwrap().success());
        let centroid = if name == "bearing" {
            let ratio = 360. * PI / volume;
            [-5. * ratio, 3. * ratio, h / 2.]
        } else {
            [0., 0., h / 2.]
        };
        inspect(
            &path,
            [w, d, h],
            volume,
            centroid,
            1,
            Detail::Through(2, bore.into_iter().collect()),
        );
        println!(
            "{name} {settings:?}: {:.6} mm³, {} holes",
            volume,
            usize::from(bore.is_some())
        );
        fs::remove_file(path).unwrap();
    }
    fs::remove_dir(dir).unwrap();
}
