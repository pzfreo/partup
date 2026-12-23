//! Read numeric declarations only. Imports never execute another compiler.
use super::*;
use std::{collections::BTreeSet, fs, path::Path};

/// Resolve declarations in sibling .part files relative to the root design.
pub fn evaluate_at(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
) -> Result<Model, String> {
    if part.imports.is_empty() {
        return evaluate(part, overrides);
    }
    let src = source.canonicalize().map_err(|e| e.to_string())?;
    let root = src.parent().ok_or("missing design directory")?;
    let mut loader = Loader {
        root,
        stack: BTreeSet::from([src.clone()]),
        remaining: 64,
    };
    resolve(part, overrides, loader.imports(&part.imports)?)
}
struct Loader<'a> {
    root: &'a Path,
    stack: BTreeSet<std::path::PathBuf>,
    remaining: usize,
}
impl Loader<'_> {
    fn imports(&mut self, list: &[(String, String)]) -> Result<Env, String> {
        let mut env = Env::new();
        for (id, file) in list {
            if self.stack.len() > 16 || self.remaining == 0 {
                return Err("part dependency limit".into());
            }
            self.remaining -= 1;
            if file.contains(['/', '\\', ':']) || !file.ends_with(".part") {
                return Err(format!("expected sibling .part file: {file}"));
            }
            let mut path = self.root.join(file);
            if !path.exists() {
                path = self.root.join(format!("{file}.txt"));
            }
            let path = path.canonicalize().map_err(|e| format!("{file}: {e}"))?;
            if path.parent() != Some(self.root)
                || !path.is_file()
                || path.metadata().map_err(|e| e.to_string())?.len() > 1_048_576
            {
                return Err(format!("invalid dependency {file}"));
            }
            if !self.stack.insert(path.clone()) {
                return Err(format!("cyclic dependency {file}"));
            }
            let text = fs::read_to_string(&path).map_err(|e| e.to_string())?;
            let (children, items) =
                crate::parser::declarations_of(&text).map_err(|e| format!("{file}: {e}"))?;
            let inherited = self.imports(&children)?;
            let (values, _, _) = bindings(&items, &Default::default(), inherited)
                .map_err(|e| format!("{file}: {e}"))?;
            for (name, value) in values {
                if !name.contains('.') {
                    env.insert(format!("{id}.{name}"), value);
                }
            }
            self.stack.remove(&path);
        }
        Ok(env)
    }
}
