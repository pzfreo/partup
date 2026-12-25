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
    pub fn publish(mut self, data: &[u8]) -> Result<(), Failure> {
        let err = |e| diagnostic(self.path, "E_OUTPUT", e);
        let mut file = self.file.take().unwrap();
        file.write_all(data)
            .and_then(|_| file.sync_all())
            .map_err(err)?;
        drop(file);
        if self.force {
            fs::rename(&self.temp, self.path).map_err(err)?;
            self.temp.clear();
        } else {
            fs::hard_link(&self.temp, self.path).map_err(err)?;
        }
        Ok(())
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
