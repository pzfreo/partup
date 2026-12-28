use serde_json::{Value, json};
use std::path::Path;
pub type Failure = Vec<Value>;
pub fn diagnostic(file: &Path, code: &str, message: impl ToString) -> Failure {
    vec![
        json!({"file":file.to_string_lossy(),"code":code,"message":message.to_string(),"line":null,"column":null}),
    ]
}
fn is_single_normal_filename(name: &str) -> bool {
    let mut components = Path::new(name).components();
    matches!(components.next(), Some(std::path::Component::Normal(_)))
        && components.next().is_none()
}
fn from_error(file: &Path, source: &str, code: &str, err: &partup::Error) -> Value {
    let mut path = file.to_owned();
    let position = if let Some(sibling) = err.file() {
        if is_single_normal_filename(sibling) {
            path.set_file_name(sibling);
        }
        err.line().zip(err.column())
    } else {
        err.location().resolve_line_col(source)
    };
    if let Some((line, column)) = position {
        json!({"file":path.to_string_lossy(),"code":code,"line":line,"column":column,"message":err.message()})
    } else {
        diagnostic(&path, code, err.message()).remove(0)
    }
}
pub fn format_warning(file: &Path, source: &str, warning: &partup::BuildWarning) -> String {
    let pos = warning.byte.and_then(|b| {
        partup::Error::model("")
            .with_byte(b)
            .location()
            .resolve_line_col(source)
    });
    if let Some((line, col)) = pos {
        format!("{}:{line}:{col}: {}", file.display(), warning.message)
    } else {
        format!("{}: {}", file.display(), warning.message)
    }
}

pub fn model(file: &Path, source: &str, error: &partup::Error) -> Failure {
    let code = if error.kind() == partup::ErrorKind::Syntax {
        "E_SYNTAX"
    } else {
        "E_MODEL"
    };
    vec![from_error(file, source, code, error)]
}
/// Recover only across independent single-line declarations. Never evaluate or
/// export a repaired design. Keep byte offsets stable and bound reparsing cost.
pub fn syntax(file: &Path, source: &str, error: &partup::Error, recover: bool) -> Failure {
    let mut errors = vec![from_error(file, source, "E_SYNTAX", error)];
    if !recover || source.len() > 1_000_000 {
        return errors;
    }
    let mut copy = source.to_owned();
    while errors.len() < 16 {
        let Some(line) = errors.last().unwrap()["line"].as_u64() else {
            break;
        };
        let Some(text) = copy.split('\n').nth((line as usize).saturating_sub(1)) else {
            break;
        };
        if !text.contains('=') || text.contains(['{', '}']) {
            break;
        }
        let start = text.as_ptr() as usize - copy.as_ptr() as usize;
        let len = text.len();
        copy.replace_range(start..start + len, &" ".repeat(len));
        let Err(next) = partup::parse(&copy) else {
            break;
        };
        let d = from_error(file, source, "E_SYNTAX", &next);
        if d["line"].as_u64().is_none_or(|l| {
            l <= line
                || !copy
                    .lines()
                    .nth(l.saturating_sub(1) as usize)
                    .is_some_and(|s| s.contains('='))
        }) || d["message"]
            .as_str()
            .is_some_and(|s| s.contains("unknown sketch"))
        {
            break;
        }
        errors.push(d);
    }
    errors
}

pub(super) fn check_names(part: &partup::ast::Part, o: &crate::Options) -> Result<(), Failure> {
    check_names_for(part, &o.input, &o.overrides)
}

pub(super) fn check_names_for(
    part: &partup::ast::Part,
    input: &Path,
    overrides: &std::collections::BTreeMap<String, f64>,
) -> Result<(), Failure> {
    use partup::ast::{BindingKind, Statement};
    let names = part
        .bindings
        .iter()
        .chain(part.history.iter().filter_map(|s| match s {
            Statement::Parameter(b) => Some(b.as_ref()),
            _ => None,
        }))
        .filter(|b| matches!(b.kind, BindingKind::Parameter { .. }))
        .map(|b| &b.name)
        .collect::<std::collections::BTreeSet<_>>();
    let errors: Failure = overrides
        .keys()
        .filter(|name| !names.contains(name))
        .take(16)
        .flat_map(|name| diagnostic(input, "E_MODEL", format!("unknown parameter {name}")))
        .collect();
    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_error_resolves_line_column_byte_offsets_and_siblings() {
        let src = "partdown 2\npart \"Ø\" {\n  x = 1\n}";
        let d = from_error(
            Path::new("root.part"),
            src,
            "E_SYNTAX",
            &partup::Error::syntax("bad token").at_offset(src, src.find("part \"").unwrap()),
        );
        assert_eq!(d["file"], "root.part");
        assert_eq!(d["line"], 2);
        assert_eq!(d["column"], 1);
        assert_eq!(d["message"], "bad token");

        // Byte offset on the same line past multi-byte UTF-8 'Ø' reports character column (10, not byte 11).
        let offset = src.find('{').unwrap();
        let d = from_error(
            Path::new("root.part"),
            src,
            "E_MODEL",
            &partup::Error::model("invalid").with_byte(offset),
        );
        assert_eq!(d["line"], 2);
        assert_eq!(d["column"], 10);
        assert_eq!(d["message"], "invalid");

        // Sibling file attribution updates reported file path across all supported source extensions.
        let root = Path::new("dir").join("root.part");
        for sibling in ["child.part", "child.part.txt", "sub.asm", "sub.asm.txt"] {
            let expected_child = Path::new("dir").join(sibling);
            let child_err = partup::Error::model("missing binding")
                .with_byte(offset)
                .in_file(sibling, src);
            let d = from_error(&root, src, "E_MODEL", &child_err);
            assert_eq!(d["file"], expected_child.to_string_lossy().as_ref());
            assert_eq!(d["line"], 2);
            assert_eq!(d["column"], 10);
            assert_eq!(d["message"], "missing binding");
        }
    }

    #[test]
    fn syntax_recovers_independent_single_line_errors() {
        let src = "partdown 2\npart \"Bad\" {\n  a = wobble(1)\n  b = wobble(2)\n}";
        let first = partup::parse(src).unwrap_err();
        let errs = syntax(Path::new("bad.part"), src, &first, true);
        assert_eq!(errs.len(), 2);
        assert_eq!(errs[0]["line"], 3);
        assert_eq!(errs[1]["line"], 4);
    }
}
