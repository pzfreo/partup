//! Resolve sibling declarations and geometry inputs within the design directory.
use super::*;
use std::{collections::BTreeSet, fs, path::Path};

/// Options controlling file-backed Partdown compilation.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CompileOptions {
    /// Optional maximum byte size for imported STEP, STL, and SVG files (`None` = unlimited).
    pub max_import_bytes: Option<u64>,
    /// Optional maximum triangle count for imported STL files (`None` = `PARTUP_MAX_STL_TRIANGLES`
    /// or [`crate::DEFAULT_MAX_STL_TRIANGLES`]).
    pub max_stl_triangles: Option<usize>,
}

/// Resolve declarations in sibling .part files relative to the root design.
pub fn evaluate_at(part: &Part, overrides: &BTreeMap<String, f64>, source: &Path) -> Result<Model> {
    compile_at(part, overrides, source).map(crate::Compiled::into_model)
}

/// Evaluate a part with sibling imports and retain its built B-rep solid.
pub fn compile_at(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
) -> Result<crate::Compiled> {
    compile_at_with_options(part, overrides, source, CompileOptions::default())
}

/// Evaluate a part with sibling imports and explicit [`CompileOptions`].
pub fn compile_at_with_options(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
    options: CompileOptions,
) -> Result<crate::Compiled> {
    compile_component_inner(
        part,
        &numeric_overrides(overrides),
        source,
        true,
        options,
        None,
    )
}

/// Evaluate a part with sibling imports without short-circuiting on failing
/// design-stated checks so callers can inspect `compiled.model().checks`.
pub fn compile_at_report(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
) -> Result<crate::Compiled> {
    compile_at_report_with_options(part, overrides, source, CompileOptions::default())
}

/// Evaluate a part with sibling imports and explicit [`CompileOptions`] without
/// short-circuiting on failing design-stated checks.
pub fn compile_at_report_with_options(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
    options: CompileOptions,
) -> Result<crate::Compiled> {
    compile_component_inner(
        part,
        &numeric_overrides(overrides),
        source,
        false,
        options,
        None,
    )
}

pub(crate) fn compile_at_with_cache(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
    cache: &mut crate::cache::IncrementalCache,
) -> Result<crate::Compiled> {
    cache.begin_compile();
    let res = compile_component_inner(
        part,
        &numeric_overrides(overrides),
        source,
        true,
        CompileOptions::default(),
        Some(cache),
    );
    cache.ensure_finished();
    res
}

pub(crate) fn compile_at_report_with_cache(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
    cache: &mut crate::cache::IncrementalCache,
) -> Result<crate::Compiled> {
    compile_at_report_with_cache_options(part, overrides, source, CompileOptions::default(), cache)
}

pub(crate) fn compile_at_report_with_cache_options(
    part: &Part,
    overrides: &BTreeMap<String, f64>,
    source: &Path,
    options: CompileOptions,
    cache: &mut crate::cache::IncrementalCache,
) -> Result<crate::Compiled> {
    cache.begin_compile();
    let res = compile_component_inner(
        part,
        &numeric_overrides(overrides),
        source,
        false,
        options,
        Some(cache),
    );
    cache.ensure_finished();
    res
}

pub(crate) fn compile_component(
    part: &Part,
    overrides: &Overrides,
    source: &Path,
    options: CompileOptions,
) -> Result<crate::Compiled> {
    compile_component_inner(part, overrides, source, true, options, None)
}

/// Resolve scalar exports using the existing sibling declaration evaluator.
pub(crate) fn component_scalars(
    root: &Path,
    file: &str,
    supplied_source: Option<&str>,
    overrides: &Overrides,
) -> Result<BTreeMap<String, Value>> {
    let mut loader = Loader {
        root,
        stack: BTreeSet::new(),
        remaining: MAX_SIBLING_READS,
        max_import_bytes: None,
        max_stl_triangles: None,
    };
    let text = match supplied_source {
        Some(text) => text.to_owned(),
        None => loader.open(file)?.1,
    };
    let result = (|| {
        let crate::parser::Declarations {
            imports: children,
            bindings: items,
            guards,
            scalar_members,
            ..
        } = crate::parser::declarations_of(&text, &[], &[])?;
        let ordered = ordered_import_count(&items, &guards, &children);
        let inherited = loader.imports(
            &children,
            &[],
            &items,
            overrides,
            ordered,
            (&[], &scalar_members),
        )?;
        let (values, ..) = bindings_with_guards(
            &items, &guards, &children, overrides, inherited, true, false,
        )?;
        Ok(values
            .values
            .into_iter()
            .filter(|(name, _)| !name.contains('.'))
            .collect())
    })();
    result.map_err(|e: Error| e.in_file(file, &text))
}

type RequestedMembers<'a> = (&'a [(String, String)], &'a [(String, String, usize)]);

const MAX_DEPENDENCY_DEPTH: usize = 16;
const MAX_SIBLING_READS: usize = 1024;

fn profile_has_svg_import(p: &Profile) -> bool {
    match p {
        Profile::Import { .. } => true,
        Profile::Combine(a, _, b) => profile_has_svg_import(a) || profile_has_svg_import(b),
        Profile::Offset(a, _) | Profile::Round(a, _) => profile_has_svg_import(a),
        Profile::Transform(a, t) => {
            profile_has_svg_import(a)
                || matches!(t.as_ref(), Transform::Spread { field, .. } if profile_has_svg_import(field))
        }
        Profile::SculptGroup(item) => sculpt_item_has_svg_import(item),
        _ => false,
    }
}

fn sculpt_item_has_svg_import(item: &SculptItem) -> bool {
    match item {
        SculptItem::Slab(slab) => slab
            .outline
            .profiles
            .iter()
            .any(|(_, p)| profile_has_svg_import(p)),
        SculptItem::Group(items, ..) => items.iter().any(sculpt_item_has_svg_import),
        SculptItem::SharpCut(item, _) => sculpt_item_has_svg_import(item),
        _ => false,
    }
}

fn compile_component_inner(
    part: &Part,
    overrides: &Overrides,
    source: &Path,
    enforce_checks: bool,
    options: CompileOptions,
    incremental: Option<&mut crate::cache::IncrementalCache>,
) -> Result<crate::Compiled> {
    let has_formula_svg = part.bindings.iter().any(
        |b| matches!(&b.value.kind, ExprKind::Formula(_, body) if profile_has_svg_import(body)),
    );
    if part.imports.is_empty()
        && !has_formula_svg
        && !part.history.iter().any(|s| match s {
            Statement::Tool(..)
            | Statement::Mesh { .. }
            | Statement::StepStock { .. }
            | Statement::Import {
                source: PartRef::File(_),
                ..
            }
            | Statement::CutTool {
                source: PartRef::File(_),
                ..
            } => true,
            Statement::Sketch(sk) => sk.profiles.iter().any(|(_, p)| profile_has_svg_import(p)),
            Statement::Let(_, expr) => {
                matches!(&expr.kind, ExprKind::Formula(_, body) if profile_has_svg_import(body))
            }
            Statement::Sculpt(_, d) => d
                .outline
                .profiles
                .iter()
                .any(|(_, p)| profile_has_svg_import(p)),
            Statement::Limbs(_, items, _, seed) => {
                items.iter().any(sculpt_item_has_svg_import)
                    || seed.as_ref().is_some_and(|slab| {
                        slab.outline
                            .profiles
                            .iter()
                            .any(|(_, p)| profile_has_svg_import(p))
                    })
            }
            #[cfg(feature = "experimental")]
            Statement::StepFile(..) => true,
            _ => false,
        })
    {
        return resolve(
            part,
            overrides,
            Env::new(),
            None,
            enforce_checks,
            incremental,
            false,
        );
    }
    let (root, stack) = match source.canonicalize() {
        Ok(src) if src.is_dir() => (src, BTreeSet::new()),
        Ok(src) => {
            let root = src
                .parent()
                .ok_or_else(|| Error::io("missing design directory"))?
                .to_path_buf();
            (root, BTreeSet::from([src]))
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            let parent = match source.parent() {
                Some(p) if !p.as_os_str().is_empty() => p,
                _ => Path::new("."),
            };
            let root = parent.canonicalize()?;
            (root, BTreeSet::new())
        }
        Err(e) => return Err(e.into()),
    };
    let mut loader = Loader {
        root: &root,
        stack,
        remaining: MAX_SIBLING_READS,
        max_import_bytes: options.max_import_bytes,
        max_stl_triangles: options.max_stl_triangles,
    };
    loader.compiled_inner(part, overrides, enforce_checks, incremental, false)
}
pub(crate) fn validate_sibling_name(file: &str, extensions: &[&str]) -> bool {
    !file.contains(['/', '\\', ':']) && extensions.iter().any(|ext| file.ends_with(ext))
}

pub(crate) fn resolve_sibling_file(
    root: &Path,
    file: &str,
    allow_txt_fallback: bool,
    max_bytes: Option<u64>,
    invalid_msg: &str,
) -> Result<(std::path::PathBuf, bool)> {
    let mut path = root.join(file);
    let used_txt = allow_txt_fallback && !path.exists();
    if used_txt {
        path = root.join(format!("{file}.txt"));
    }
    let path = path.canonicalize()?;
    if path.parent() != Some(root) || !path.is_file() {
        return Err(Error::io(invalid_msg));
    }
    if let Some(limit) = max_bytes {
        let len = path.metadata()?.len();
        if len > limit {
            return Err(Error::io(format!(
                "{invalid_msg}: '{file}' is {len} bytes (exceeds limit of {limit} bytes)"
            )));
        }
    }
    Ok((path, used_txt))
}

pub(super) fn sibling(root: &Path, file: &str) -> Result<std::path::PathBuf> {
    if !validate_sibling_name(file, &[".part"]) {
        return Err(Error::io(format!("expected sibling .part file: {file}")));
    }
    let invalid = format!("invalid dependency {file}");
    resolve_sibling_file(root, file, true, Some(1_048_576), &invalid)
        .map(|(path, _)| path)
        .map_err(|e| {
            if e.message() == invalid {
                e
            } else {
                e.context(file)
            }
        })
}
fn ordered_import_count(items: &[Binding], guards: &[ScalarGuard], imports: &[Import]) -> usize {
    let mass = items
        .iter()
        .position(|b| matches!(b.kind, BindingKind::Mass));
    let mass_imports = mass.map_or(0, |index| imports.partition_point(|i| i.preceding <= index));
    mass_imports.max(guards.last().map_or(0, |guard| guard.preceding_imports))
}

pub(super) struct Loader<'a> {
    pub(super) root: &'a Path,
    stack: BTreeSet<std::path::PathBuf>,
    remaining: usize,
    pub(super) max_import_bytes: Option<u64>,
    pub(super) max_stl_triangles: Option<usize>,
}
impl Loader<'_> {
    fn open(&mut self, file: &str) -> Result<(std::path::PathBuf, String)> {
        if self.stack.len() > MAX_DEPENDENCY_DEPTH {
            return Err(Error::model(format!(
                "part dependency depth limit exceeded (maximum {MAX_DEPENDENCY_DEPTH})"
            )));
        }
        if self.remaining == 0 {
            return Err(Error::model(format!(
                "part dependency limit exceeded (maximum {MAX_SIBLING_READS} sibling reads)"
            )));
        }
        self.remaining -= 1;
        let path = sibling(self.root, file)?;
        if !self.stack.insert(path.clone()) {
            return Err(Error::model(format!("cyclic dependency {file}")));
        }
        let text = fs::read_to_string(&path)?;
        Ok((path, text))
    }

    fn compiled_inner(
        &mut self,
        part: &Part,
        overrides: &Overrides,
        enforce_checks: bool,
        incremental: Option<&mut crate::cache::IncrementalCache>,
        allow_empty: bool,
    ) -> Result<crate::Compiled> {
        let ordered_imports = if part.has_late_mass() {
            part.imports.len()
        } else {
            ordered_import_count(&part.bindings, &part.scalar_guards, &part.imports)
        };
        let env = self.imports(
            &part.imports,
            &part.import_spans,
            &part.bindings,
            overrides,
            ordered_imports,
            (
                &part.qualified_placement_members,
                &part.qualified_scalar_members,
            ),
        )?;
        resolve(
            part,
            overrides,
            env,
            Some(self),
            enforce_checks,
            incremental,
            allow_empty,
        )
    }

    pub(super) fn svg_file(&mut self, file: &str) -> Result<String> {
        if self.remaining == 0 {
            return Err(Error::model(format!(
                "part dependency limit exceeded (maximum {MAX_SIBLING_READS} sibling reads)"
            )));
        }
        self.remaining -= 1;
        if !validate_sibling_name(file, &[".svg", ".SVG"]) {
            return Err(Error::io(format!("expected sibling .svg file: {file}")));
        }
        let invalid = format!("invalid SVG dependency {file}");
        let (path, _) =
            resolve_sibling_file(self.root, file, false, self.max_import_bytes, &invalid)?;
        let text = fs::read_to_string(&path)?;
        Ok(text)
    }

    pub(super) fn geometry(
        &mut self,
        file: &str,
        overrides: &Overrides,
    ) -> Result<crate::Compiled> {
        let (path, text) = self.open(file)?;
        let part = crate::parse(&text).map_err(|e| e.in_file(file, &text))?;
        let result = self.compiled_inner(&part, overrides, true, None, true);
        self.stack.remove(&path);
        result.map_err(|e| e.in_file(file, &text))
    }

    fn imports(
        &mut self,
        list: &[Import],
        spans: &[usize],
        parent: &[Binding],
        overrides: &Overrides,
        ordered_imports: usize,
        requested_members: RequestedMembers<'_>,
    ) -> Result<Env> {
        let (placement_members, scalar_members) = requested_members;
        let mut env = Env::new();
        for (idx, import) in list.iter().enumerate() {
            let span = spans.get(idx).copied();
            let ordered = idx < ordered_imports;
            let (id, file) = (&import.alias, &import.file);
            let mut args = BTreeMap::new();
            if !import.arguments.is_empty() {
                let prefix = parent
                    .get(..import.preceding)
                    .ok_or_else(|| Error::model("invalid argument scope").with_byte_opt(span))?;
                let supplied = overrides
                    .iter()
                    .filter(|(k, _)| prefix.iter().any(|b| &b.name == *k))
                    .map(|(k, v)| (k.clone(), *v))
                    .collect();
                let scope = if ordered {
                    let (scope, ..) = bindings_with_guards(
                        prefix,
                        &[],
                        &list[..idx],
                        &supplied,
                        env.clone(),
                        false,
                        true,
                    )
                    .map_err(|e| e.with_byte_opt(span))?;
                    scope
                } else {
                    let (scope, ..) = bindings(prefix, &supplied, env.clone())
                        .map_err(|e| e.with_byte_opt(span))?;
                    scope
                };
                for (k, e) in &import.arguments {
                    let arg = scope.argument(e).map_err(|err| err.with_byte_opt(span))?;
                    if args.insert(k.clone(), arg).is_some() {
                        return Err(Error::model("duplicate import argument").with_byte_opt(span));
                    }
                }
            }
            let requested: Vec<_> = placement_members
                .iter()
                .filter(|(alias, _)| alias == id)
                .map(|(_, member)| member.as_str())
                .collect();
            let requested_scalars: Vec<_> = scalar_members
                .iter()
                .filter(|(alias, _, _)| alias == id)
                .map(|(_, member, _)| member.as_str())
                .collect();
            let values = self
                .declarations(file, &args, ordered, &requested, &requested_scalars)
                .map_err(|e| e.with_byte_opt(span))?;
            env.arguments.insert(id.clone(), args);
            for (name, value) in values.values {
                if !name.contains('.')
                    || name.split_once('.').is_some_and(|(_, s)| {
                        matches!(s, "x" | "y") || s.starts_with('$') || point_list_field(s)
                    })
                {
                    env.insert(format!("{id}.{name}"), value);
                }
            }
        }
        Ok(env)
    }

    /// Evaluate declarations without constructing sibling geometry, including
    /// when a source-ordered tool alias is used in a placement expression.
    fn declarations(
        &mut self,
        file: &str,
        args: &Overrides,
        ordered: bool,
        requested_points: &[&str],
        requested_scalars: &[&str],
    ) -> Result<Env> {
        let (path, text) = self.open(file)?;
        let result = (|| {
            let crate::parser::Declarations {
                imports: children,
                bindings: items,
                guards,
                scalar_members,
                ordered_scalar,
            } = crate::parser::declarations_of(&text, requested_points, requested_scalars)?;
            let ordered = ordered || ordered_scalar;
            let child_ordered_imports = if ordered {
                children.len()
            } else {
                ordered_import_count(&items, &guards, &children)
            };
            let inherited = self.imports(
                &children,
                &[],
                &items,
                args,
                child_ordered_imports,
                (&[], &scalar_members),
            )?;
            let (values, _, _, _) =
                bindings_with_guards(&items, &guards, &children, args, inherited, true, ordered)?;
            Ok(values)
        })();
        self.stack.remove(&path);
        result.map_err(|e: Error| e.in_file(file, &text))
    }

    pub(super) fn placement_declarations(
        &mut self,
        alias: &str,
        file: &str,
        args: &Overrides,
        env: &mut Env,
        requested: &[&str],
    ) -> Result<()> {
        let values = self.declarations(file, args, false, requested, &[])?;
        for (name, value) in values.values {
            if let Some((_, suffix)) = name.split_once('.')
                && point_list_field(suffix)
            {
                env.insert(format!("{alias}.{name}"), value);
            }
        }
        Ok(())
    }
}

fn point_list_field(suffix: &str) -> bool {
    suffix
        .split_once('.')
        .is_some_and(|(index, axis)| index.parse::<usize>().is_ok() && matches!(axis, "x" | "y"))
}

pub(super) fn stl(
    root: &Path,
    file: &str,
    max_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
) -> Result<Vec<[[f64; 3]; 3]>> {
    use base64::Engine;
    if file.contains(['/', '\\', ':'])
        || file.len() < 4
        || !file.as_bytes()[file.len() - 4..].eq_ignore_ascii_case(b".stl")
    {
        return Err(Error::io("expected sibling STL file"));
    }
    let (path, encoded) =
        resolve_sibling_file(root, file, true, max_bytes, "invalid mesh dependency")?;
    let mut data = fs::read(path)?;
    if encoded {
        data.retain(|b| !b.is_ascii_whitespace());
        data = base64::engine::general_purpose::STANDARD
            .decode(data)
            .map_err(|e| Error::io(e.to_string()))?;
    }
    let limit = crate::stl::resolve_max_stl_triangles(max_stl_triangles)?;
    crate::stl::parse_stl_facets(&data, limit)
}

pub(super) fn step_file(
    root: &Path,
    file: &str,
    max_bytes: Option<u64>,
) -> Result<std::sync::Arc<[u8]>> {
    if !validate_sibling_name(file, &[".step", ".stp"]) {
        return Err(Error::io("expected sibling STEP file"));
    }
    let (path, _) = resolve_sibling_file(root, file, false, max_bytes, "invalid STEP dependency")?;
    Ok(fs::read(path)?.into())
}

#[cfg(test)]
mod tests {
    use super::resolve_sibling_file;
    use std::fs;

    #[test]
    fn resolve_sibling_file_allows_unlimited_and_reports_configured_limit() {
        let dir = std::env::temp_dir().join(format!(
            "partup_import_limit_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let root = dir.canonicalize().unwrap();
        let sample = root.join("sample.step");
        fs::write(&sample, vec![b'X'; 4096]).unwrap();

        // None (default for STEP/STL) imposes no size limit.
        let (resolved, used_txt) =
            resolve_sibling_file(&root, "sample.step", false, None, "invalid STEP dependency")
                .unwrap();
        assert_eq!(resolved, sample);
        assert!(!used_txt);

        // Some(limit) below actual file size reports actual size and limit cleanly.
        let err = resolve_sibling_file(
            &root,
            "sample.step",
            false,
            Some(1024),
            "invalid STEP dependency",
        )
        .unwrap_err();
        let msg = err.to_string();
        assert!(msg.contains("4096"), "expected actual size in error: {msg}");
        assert!(msg.contains("1024"), "expected limit in error: {msg}");

        // Some(limit) at or above actual file size succeeds.
        assert!(
            resolve_sibling_file(
                &root,
                "sample.step",
                false,
                Some(4096),
                "invalid STEP dependency",
            )
            .is_ok()
        );

        let _ = fs::remove_dir_all(&dir);
    }
}
