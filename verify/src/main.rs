//! Independent black-box check of the CLI. Run from the project root.
use quiddity::{correspondence, kernel, recognition};
use std::{f64::consts::PI, fs, process::Command};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-6,
        "expected {expected}, got {actual}"
    );
}

fn inspect(
    path: &std::path::Path,
    [w, d, h]: [f64; 3],
    volume: f64,
    centroid: [f64; 3],
    bore: Option<f64>,
) {
    let part = kernel::read_step(&fs::read(path).unwrap()).unwrap();
    assert_eq!(part.solids.len(), 1);
    let mass = part.solid_inertia(0).unwrap();
    near(mass.volume, volume);
    let bounds = part.solid_bounds(0);
    for (axis, size) in [w, d, h].into_iter().enumerate() {
        near(bounds.max[axis] - bounds.min[axis], size);
        near(mass.centroid[axis], centroid[axis]);
    }
    let recognition = correspondence::recognise(&part);
    let doc = recognition::document(&recognition, part.faces.len());
    let holes: Vec<_> = doc.records.iter().filter(|r| r.family == "holes").collect();
    assert_eq!(holes.len(), usize::from(bore.is_some()));
    if let Some(diameter) = bore {
        let hole = &holes[0].parameters;
        assert!(matches!(
            holes[0].evidence_status,
            recognition::EvidenceStatus::Verified
        ));
        assert_eq!(hole["bottom"], "through");
        near(hole["diameter"].as_f64().unwrap(), diameter);
        near(hole["depth"].as_f64().unwrap(), h);
        near(hole["axis"][2].as_f64().unwrap().abs(), 1.);
    }
}
fn main() {
    if std::env::args_os().nth(1).as_deref() == Some(std::ffi::OsStr::new("--inspect")) {
        let path = std::env::args_os().nth(2).unwrap();
        let [w, d, h, volume, x, y, z, bore]: [f64; 8] = std::env::args()
            .skip(3)
            .map(|s| s.parse().unwrap())
            .collect::<Vec<_>>()
            .try_into()
            .unwrap();
        inspect(
            std::path::Path::new(&path),
            [w, d, h],
            volume,
            [x, y, z],
            (bore > 0.).then_some(bore),
        );
        return;
    }

    let cli = std::env::args_os()
        .nth(1)
        .expect("pass path to partwright executable");
    let dir = std::env::temp_dir().join(format!("partwright-verify-{}", std::process::id()));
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
        inspect(&path, [w, d, h], volume, centroid, bore);
        println!(
            "{name} {settings:?}: {:.6} mm³, {} holes",
            volume,
            usize::from(bore.is_some())
        );
        fs::remove_file(path).unwrap();
    }
    fs::remove_dir(dir).unwrap();
}
