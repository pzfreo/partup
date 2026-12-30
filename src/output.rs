use crate::diagnostics::{Failure, diagnostic};
use std::{
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

static STAGE_SEQ: AtomicU64 = AtomicU64::new(0);

/// Stage output beside the target. Linking commits a new file without racing
/// another writer. Replacement is a single rename after successful encoding.
pub struct Pending<'a> {
    path: &'a Path,
    temp: PathBuf,
    file: Option<fs::File>,
    force: bool,
}
impl<'a> Pending<'a> {
    pub fn new(path: &'a Path, input: &Path, force: bool) -> Result<Self, Failure> {
        if [".part", ".asm", ".part.txt", ".asm.txt"]
            .iter()
            .any(|ext| path.to_string_lossy().to_ascii_lowercase().ends_with(ext))
        {
            return Err(diagnostic(
                path,
                "E_OUTPUT",
                "refusing to replace input, source or non-regular file",
            ));
        }
        Self::new_inner(path, input, force)
    }

    /// Stage a generated `.part` source file (`partup new --stubs` / `--wrap`),
    /// refusing `.asm`/STEP/STL paths, symlinks, non-regular files, and overwriting `input`.
    pub fn new_source(path: &'a Path, input: &Path, force: bool) -> Result<Self, Failure> {
        let lower = path.to_string_lossy().to_ascii_lowercase();
        if [".asm", ".asm.txt", ".step", ".stp", ".stl"]
            .iter()
            .any(|ext| lower.ends_with(ext))
        {
            return Err(diagnostic(
                path,
                "E_OUTPUT",
                "refusing to replace assembly or geometry asset with a generated .part file",
            ));
        }
        Self::new_inner(path, input, force)
    }

    fn new_inner(path: &'a Path, input: &Path, force: bool) -> Result<Self, Failure> {
        match path.symlink_metadata() {
            Ok(m) => {
                if !m.is_file()
                    || matches!(
                        (path.canonicalize(), input.canonicalize()),
                        (Ok(a), Ok(b)) if a == b
                    )
                {
                    return Err(diagnostic(
                        path,
                        "E_OUTPUT",
                        "refusing to replace input, source or non-regular file",
                    ));
                }
                if !force {
                    return Err(diagnostic(
                        path,
                        "E_EXISTS",
                        "file already exists (use --force to replace)",
                    ));
                }
            }
            Err(e) if e.kind() == ErrorKind::NotFound => {}
            Err(e) => return Err(diagnostic(path, "E_OUTPUT", e)),
        }
        for _ in 0..64 {
            let seq = STAGE_SEQ.fetch_add(1, Ordering::Relaxed);
            let temp = path.with_file_name(format!(".partup-{}-{seq}.tmp", std::process::id()));
            if temp == path {
                continue;
            }
            match fs::File::create_new(&temp) {
                Ok(file) => {
                    return Ok(Self {
                        path,
                        temp,
                        file: Some(file),
                        force,
                    });
                }
                Err(e) if e.kind() == ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(diagnostic(path, "E_OUTPUT", e)),
            }
        }
        Err(diagnostic(path, "E_OUTPUT", "cannot stage output"))
    }
    pub fn stage(&mut self, data: &[u8]) -> Result<(), Failure> {
        let err = |e| diagnostic(self.path, "E_OUTPUT", e);
        let mut file = self.file.take().unwrap();
        file.write_all(data)
            .and_then(|_| file.sync_all())
            .map_err(err)?;
        drop(file);
        Ok(())
    }
    pub fn commit(mut self) -> Result<(), Failure> {
        let err = |e| diagnostic(self.path, "E_OUTPUT", e);
        if self.force {
            fs::rename(&self.temp, self.path).map_err(err)?;
            self.temp.clear();
        } else {
            fs::hard_link(&self.temp, self.path).map_err(|e| {
                if e.kind() == ErrorKind::AlreadyExists {
                    diagnostic(
                        self.path,
                        "E_EXISTS",
                        "file already exists (use --force to replace)",
                    )
                } else {
                    err(e)
                }
            })?;
        }
        Ok(())
    }
    pub fn publish(mut self, data: &[u8]) -> Result<(), Failure> {
        self.stage(data)?;
        self.commit()
    }
}
impl Drop for Pending<'_> {
    fn drop(&mut self) {
        drop(self.file.take());
        if !self.temp.as_os_str().is_empty() {
            let _ = fs::remove_file(&self.temp);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static SEQ: AtomicU64 = AtomicU64::new(0);

    struct Dir(PathBuf);
    impl Dir {
        fn new() -> Self {
            let base = std::env::temp_dir();
            let pid = std::process::id();
            for _ in 0..1024 {
                let id = SEQ.fetch_add(1, Ordering::Relaxed);
                let dir = base.join(format!("partup-out-test-{pid}-{id}"));
                match fs::create_dir(&dir) {
                    Ok(()) => return Self(dir),
                    Err(e) if e.kind() == ErrorKind::AlreadyExists => continue,
                    Err(e) => panic!("failed to create temp dir: {e}"),
                }
            }
            panic!("could not allocate unique temp dir");
        }
    }
    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn stages_new_and_forced_outputs_and_cleans_up_on_drop() {
        let dir = Dir::new();
        let input = dir.0.join("design.part");
        let output = dir.0.join("design.step");
        fs::write(&input, "part").unwrap();

        // Dropping without publish cleans up the staged temporary file.
        {
            let _pending = Pending::new(&output, &input, false).unwrap();
            assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 2);
        }
        assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);

        // Fresh publish creates the target file and cleans up the staging file.
        Pending::new(&output, &input, false)
            .unwrap()
            .publish(b"v1")
            .unwrap();
        assert_eq!(fs::read(&output).unwrap(), b"v1");
        assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 2);

        // Refuses overwrite without --force.
        let err = Pending::new(&output, &input, false).err().unwrap();
        assert_eq!(err[0]["code"], "E_EXISTS");

        // Replaces atomically with --force and leaves no staging file behind.
        Pending::new(&output, &input, true)
            .unwrap()
            .publish(b"v2")
            .unwrap();
        assert_eq!(fs::read(&output).unwrap(), b"v2");
        assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 2);

        // Refuses to overwrite source input even with --force.
        let err = Pending::new(&input, &input, true).err().unwrap();
        assert_eq!(err[0]["code"], "E_OUTPUT");

        // Refuses source file extensions even when the target does not exist yet.
        for name in [
            "new.part",
            "new.asm",
            "new.part.txt",
            "new.asm.txt",
            "NEW.PART",
        ] {
            let err = Pending::new(&dir.0.join(name), &input, false)
                .err()
                .unwrap();
            assert_eq!(err[0]["code"], "E_OUTPUT", "{name}");
        }

        // Non-existent input path must not match a regular target via None == None.
        let missing_input = dir.0.join("missing.part");
        Pending::new(&output, &missing_input, true)
            .unwrap()
            .publish(b"v3")
            .unwrap();
        assert_eq!(fs::read(&output).unwrap(), b"v3");

        // Race where target is created after Pending::new maps to E_EXISTS.
        let raced = dir.0.join("raced.step");
        let mut pending = Pending::new(&raced, &input, false).unwrap();
        pending.stage(b"ours").unwrap();
        fs::write(&raced, b"other").unwrap();
        let err = pending.commit().unwrap_err();
        assert_eq!(err[0]["code"], "E_EXISTS");
        assert_eq!(fs::read(&raced).unwrap(), b"other");

        // Pending::new_source allows staging generated .part files while refusing
        // overwrites without --force and refusing to replace the input file.
        let stub = dir.0.join("stub.part");
        Pending::new_source(&stub, &input, false)
            .unwrap()
            .publish(b"partdown 2\n")
            .unwrap();
        assert_eq!(fs::read(&stub).unwrap(), b"partdown 2\n");
        let err = Pending::new_source(&stub, &input, false).err().unwrap();
        assert_eq!(err[0]["code"], "E_EXISTS");
        Pending::new_source(&stub, &input, true)
            .unwrap()
            .publish(b"partdown 3\n")
            .unwrap();
        assert_eq!(fs::read(&stub).unwrap(), b"partdown 3\n");
        let err = Pending::new_source(&input, &input, true).err().unwrap();
        assert_eq!(err[0]["code"], "E_OUTPUT");
        for forbidden in [
            "sys.asm",
            "sys.asm.txt",
            "cots.step",
            "cots.stp",
            "mesh.stl",
        ] {
            let err = Pending::new_source(&dir.0.join(forbidden), &input, true)
                .err()
                .unwrap();
            assert_eq!(err[0]["code"], "E_OUTPUT", "{forbidden}");
        }
    }
}
