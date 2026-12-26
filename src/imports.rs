//! Resolve sibling declarations and geometry inputs within the design directory.
use super::*;
use std::{collections::BTreeSet, fs, path::Path};

/// Resolve declarations in sibling .part files relative to the root design.
pub fn evaluate_at(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
) -> Result<Model, String> {
    compile_at(part, overrides, source).map(crate::Compiled::into_model)
}

/// Evaluate a part with sibling imports and retain its built B-rep solid.
pub fn compile_at(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
) -> Result<crate::Compiled, String> {
    compile_component(part, &numeric_overrides(overrides), source)
}

pub(crate) fn compile_component(
    part: &Part,
    overrides: &Overrides,
    source: &Path,
) -> Result<crate::Compiled, String> {
    if part.imports.is_empty()
        && !part.history.iter().any(|s| match s {
            Statement::Tool(..)
            | Statement::Mesh(..)
            | Statement::StepStock(..)
            | Statement::Import(_, PartRef::File(_))
            | Statement::CutTool(_, PartRef::File(_), _) => true,
            #[cfg(feature = "experimental")]
            Statement::StepFile(..) => true,
            _ => false,
        })
    {
        return resolve(part, overrides, Env::new(), None);
    }
    let src = source.canonicalize().map_err(|e| e.to_string())?;
    let root = src.parent().ok_or("missing design directory")?;
    let mut loader = Loader {
        root,
        stack: BTreeSet::from([src.clone()]),
        remaining: 64,
    };
    loader.compiled(part, overrides)
}
pub(super) fn sibling(root: &Path, file: &str) -> Result<std::path::PathBuf, String> {
    if file.contains(['/', '\\', ':']) || !file.ends_with(".part") {
        return Err(format!("expected sibling .part file: {file}"));
    }
    let mut path = root.join(file);
    if !path.exists() {
        path = root.join(format!("{file}.txt"));
    }
    let path = path.canonicalize().map_err(|e| format!("{file}: {e}"))?;
    if path.parent() != Some(root)
        || !path.is_file()
        || path.metadata().map_err(|e| e.to_string())?.len() > 1_048_576
    {
        return Err(format!("invalid dependency {file}"));
    }
    Ok(path)
}
pub(super) struct Loader<'a> {
    pub(super) root: &'a Path,
    stack: BTreeSet<std::path::PathBuf>,
    remaining: usize,
}
impl Loader<'_> {
    fn open(&mut self, file: &str) -> Result<(std::path::PathBuf, String), String> {
        if self.stack.len() > 16 || self.remaining == 0 {
            return Err("part dependency limit".into());
        }
        self.remaining -= 1;
        let path = sibling(self.root, file)?;
        if !self.stack.insert(path.clone()) {
            return Err(format!("cyclic dependency {file}"));
        }
        let text = fs::read_to_string(&path).map_err(|e| e.to_string())?;
        Ok((path, text))
    }

    fn compiled(&mut self, part: &Part, overrides: &Overrides) -> Result<crate::Compiled, String> {
        let env = self.imports(&part.imports, &part.import_spans, &part.bindings, overrides)?;
        resolve(part, overrides, env, Some(self))
    }

    pub(super) fn geometry(&mut self, file: &str, overrides: &Overrides) -> Result<Model, String> {
        let (path, text) = self.open(file)?;
        let part = crate::parse(&text).map_err(|e| format!("{file}: {e}"))?;
        let result = self
            .compiled(&part, overrides)
            .map(crate::Compiled::into_model);
        self.stack.remove(&path);
        result.map_err(|e| format!("{file}: {}", resolve_byte_to_line_col(&text, e)))
    }

    fn imports(
        &mut self,
        list: &[Import],
        spans: &[usize],
        parent: &[Binding],
        overrides: &Overrides,
    ) -> Result<Env, String> {
        let mut env = Env::new();
        for (idx, import) in list.iter().enumerate() {
            let span = spans.get(idx).copied();
            let (id, file) = (&import.alias, &import.file);
            let mut args = BTreeMap::new();
            if !import.arguments.is_empty() {
                let prefix = parent
                    .get(..import.preceding)
                    .ok_or_else(|| prefix_byte("invalid argument scope".into(), span))?;
                let supplied = overrides
                    .iter()
                    .filter(|(k, _)| prefix.iter().any(|b| &b.name == *k))
                    .map(|(k, v)| (k.clone(), *v))
                    .collect();
                let (scope, ..) =
                    bindings(prefix, &supplied, env.clone()).map_err(|e| prefix_byte(e, span))?;
                for (k, e) in &import.arguments {
                    let arg = scope.argument(e).map_err(|err| prefix_byte(err, span))?;
                    if args.insert(k.clone(), arg).is_some() {
                        return Err(prefix_byte("duplicate import argument".into(), span));
                    }
                }
            }
            let (path, text) = self.open(file).map_err(|e| match span {
                Some(offset) => format!("byte {offset}: {e}"),
                None => e,
            })?;
            let (children, items) =
                crate::parser::declarations_of(&text).map_err(|e| format!("{file}: {e}"))?;
            let inherited = self
                .imports(&children, &[], &items, &args)
                .map_err(|e| format!("{file}: {}", resolve_byte_to_line_col(&text, e)))?;
            let (values, _, _) = bindings(&items, &args, inherited)
                .map_err(|e| format!("{file}: {}", resolve_byte_to_line_col(&text, e)))?;
            env.arguments.insert(id.clone(), args);
            for (name, value) in values.values {
                if !name.contains('.')
                    || name
                        .split_once('.')
                        .is_some_and(|(_, s)| matches!(s, "x" | "y"))
                {
                    env.insert(format!("{id}.{name}"), value);
                }
            }
            self.stack.remove(&path);
        }
        Ok(env)
    }
}

pub(super) fn stl(root: &Path, file: &str) -> Result<Vec<[[f64; 3]; 3]>, String> {
    use base64::Engine;
    if file.contains(['/', ':', '\\']) || !file.ends_with(".stl") {
        return Err("expected sibling STL file".into());
    }
    let mut p = root.join(file);
    let encoded = !p.exists();
    if encoded {
        p = root.join(format!("{file}.txt"))
    }
    let path = p.canonicalize().map_err(|e| e.to_string())?;
    if path.parent() != Some(root)
        || !path.is_file()
        || path.metadata().map_err(|e| e.to_string())?.len() > 16_777_216
    {
        return Err("invalid mesh dependency".into());
    }
    let mut data = fs::read(path).map_err(|e| e.to_string())?;
    if encoded {
        data.retain(|b| !b.is_ascii_whitespace());
        data = base64::engine::general_purpose::STANDARD
            .decode(data)
            .map_err(|e| e.to_string())?;
    }
    let n = u32::from_le_bytes(data.get(80..84).ok_or("short STL")?.try_into().unwrap()) as usize;
    if !(4..=200000).contains(&n) || data.len() != 84 + 50 * n {
        return Err("invalid binary STL length".into());
    }
    let mut facets = Vec::with_capacity(n);
    for record in data[84..].as_chunks::<50>().0 {
        let mut facet = [[0.; 3]; 3];
        for (x, bytes) in facet
            .iter_mut()
            .flatten()
            .zip(record[12..48].as_chunks::<4>().0)
        {
            *x = f32::from_le_bytes(*bytes) as f64;
            if !x.is_finite() {
                return Err("invalid STL coordinate".into());
            }
        }
        facets.push(facet);
    }
    Ok(facets)
}

pub(super) fn step_file(root: &Path, file: &str) -> Result<std::sync::Arc<[u8]>, String> {
    if file.contains(['/', ':', '\\']) || !(file.ends_with(".step") || file.ends_with(".stp")) {
        return Err("expected sibling STEP file".into());
    }
    let path = root.join(file).canonicalize().map_err(|e| e.to_string())?;
    if path.parent() != Some(root)
        || !path.is_file()
        || path.metadata().map_err(|e| e.to_string())?.len() > 16_777_216
    {
        return Err("invalid STEP dependency".into());
    }
    fs::read(path).map(Into::into).map_err(|e| e.to_string())
}
