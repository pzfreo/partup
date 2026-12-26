#![allow(dead_code)]

use partup::{Model, export_step};
use springrep::topo::Brep;
use std::{
    fs,
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

static COUNTER: AtomicU64 = AtomicU64::new(0);

/// Unique temporary directory removed automatically on drop without panicking.
pub struct TempDir(PathBuf);

impl TempDir {
    pub fn new(label: &str) -> Self {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        for _ in 0..1024 {
            let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
            let path = base.join(format!("partup-{label}-{pid}-{seq}"));
            match fs::create_dir(&path) {
                Ok(()) => return Self(path),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => panic!("failed to create temp dir {}: {e}", path.display()),
            }
        }
        panic!("could not allocate unique temp dir for {label}");
    }

    pub fn path(&self) -> &Path {
        &self.0
    }

    pub fn join(&self, rel: impl AsRef<Path>) -> PathBuf {
        self.0.join(rel)
    }

    pub fn write(&self, rel: impl AsRef<Path>, content: impl AsRef<[u8]>) -> PathBuf {
        let path = self.0.join(rel);
        fs::write(&path, content).unwrap();
        path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

pub fn assert_close(actual: f64, expected: f64, tol: f64) {
    assert!(
        (actual - expected).abs() < tol,
        "{actual} differs from {expected} (tol {tol})"
    );
}

pub fn read_valid_step(data: &str) -> Brep {
    let read = springrep::step::read(data.as_bytes(), "roundtrip").unwrap();
    assert!(
        read.rejected.is_empty(),
        "rejected STEP entities: {:?}",
        read.rejected
    );
    assert!(
        read.brep.solid_ids().next().is_some(),
        "STEP readback produced no solids"
    );
    let issues = springrep::check::check(&read.brep);
    assert!(issues.is_empty(), "invalid B-rep topology: {issues:?}");
    read.brep
}

pub fn verify_step_text_volume(data: &str, expected_volume: f64, tol: f64) -> Brep {
    let brep = read_valid_step(data);
    assert_close(springrep::measure::volume(&brep), expected_volume, tol);
    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(data.as_bytes()).unwrap();
        assert_eq!(part.solids.len(), brep.solid_ids().count());
        let v: f64 = (0..part.solids.len())
            .map(|i| part.solid_inertia(i).unwrap().volume)
            .sum();
        assert_close(v, expected_volume, tol);
    }
    brep
}

pub fn verify_step_volume(model: &Model, expected_volume: f64, tol: f64) -> Brep {
    assert_close(model.measurements().volume, expected_volume, tol);
    let data = export_step(model).unwrap();
    verify_step_text_volume(&data, expected_volume, tol)
}
