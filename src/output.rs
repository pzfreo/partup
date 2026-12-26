use crate::diagnostics::{Failure, diagnostic};
use std::{
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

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
        match path.symlink_metadata() {
            Ok(m) => {
                if !force {
                    return Err(diagnostic(
                        path,
                        "E_EXISTS",
                        "file already exists (use --force to replace)",
                    ));
                }
                if !m.is_file()
                    || path.canonicalize().ok() == input.canonicalize().ok()
                    || [".part", ".asm", ".part.txt", ".asm.txt"]
                        .iter()
                        .any(|ext| path.to_string_lossy().to_ascii_lowercase().ends_with(ext))
                {
                    return Err(diagnostic(
                        path,
                        "E_OUTPUT",
                        "refusing to replace input, source or non-regular file",
                    ));
                }
            }
            Err(e) if e.kind() == ErrorKind::NotFound => {}
            Err(e) => return Err(diagnostic(path, "E_OUTPUT", e)),
        }
        for i in 0..32 {
            let temp = path.with_file_name(format!(".partup-{}-{i}.tmp", std::process::id()));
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
            fs::hard_link(&self.temp, self.path).map_err(err)?;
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
    }
}
