use serde_json::{Value, json};
use std::path::Path;
pub type Failure = Vec<Value>;
pub fn diagnostic(file: &Path, code: &str, message: impl ToString) -> Failure {
    vec![
        json!({"file":file.to_string_lossy(),"code":code,"message":message.to_string(),"line":null,"column":null}),
    ]
}
pub(crate) fn is_single_normal_filename(name: &str) -> bool {
    let mut components = Path::new(name).components();
    matches!(components.next(), Some(std::path::Component::Normal(_)))
        && components.next().is_none()
}
fn candidate_json(candidate: &partup::SelectorCandidate) -> Value {
    match candidate {
        partup::SelectorCandidate::Edge(e) => json!({
            "kind": "edge",
            "edge_id": e.edge_id,
            "distance_mm": e.distance_mm,
            "midpoint_mm": e.midpoint_mm,
            "start_mm": e.start_mm,
            "end_mm": e.end_mm,
            "length_mm": e.length_mm,
            "curve_kind": e.curve_kind,
            "radius_mm": e.radius_mm,
            "dihedral_deg": e.dihedral_deg,
            "sharp": e.sharp,
            "adjacent_face_ids": e.adjacent_face_ids,
        }),
        partup::SelectorCandidate::Face(f) => json!({
            "kind": "face",
            "face_id": f.face_id,
            "distance_mm": f.distance_mm,
            "sample_point_mm": f.sample_point_mm,
            "surface_kind": f.surface_kind,
            "normal": f.normal,
            "area_mm2": f.area_mm2,
            "labels": f.labels,
        }),
    }
}

/// Return a compact one-line canonical Partdown 2/3 syntax or remediation hint for common errors.
pub fn diagnostic_hint(code: &str, message: &str) -> Option<&'static str> {
    let m = message.to_ascii_lowercase();
    if m.contains("expected partdown") || m.contains("unsupported partdown version") {
        return Some(
            "start the file with `partdown 2` or `partdown 3`, followed by `part \"Name\" { ... }` or `assembly \"Name\" { ... }`",
        );
    }
    if m.contains("unequal arc radii") {
        return Some(
            "for `arc(end, center: [cx, cy], way: cw|ccw)`, start and end must have equal distance to center; or use `arc(end, radius: R, way: cw|ccw)` / `arc(end, through: [mx, my])`",
        );
    }
    if m.contains("expected through, center or radius") {
        return Some(
            "canonical arc forms: `arc([x, y], radius: R, way: cw|ccw)`, `arc([x, y], through: [mx, my])`, or `arc([x, y], center: [cx, cy], way: cw|ccw)`",
        );
    }
    if code == "E_SYNTAX" {
        return Some(
            "run `partup docs` for canonical Partdown 2/3 syntax topics (e.g. `partup docs sketch`, `partup docs extrude`, `partup docs edges`)",
        );
    }
    if m.contains("no edge at") || m.contains("ambiguous edge at") {
        return Some(
            "run `partup inspect FILE --edges --near X,Y,Z --radius R` to inspect edge midpoints, or pick a midpoint from `nearest` for `edges(near: [x, y, z])`",
        );
    }
    if m.contains("no matching edges") {
        return Some(
            "check feature/face names and convexity (`convex`/`concave`), or run `partup inspect FILE --edges` (`partup docs edges`)",
        );
    }
    if m.contains("no trimmed face at")
        || m.contains("ambiguous face selection")
        || m.contains("does not belong to")
        || m.contains("interior cap witness")
        || m.contains("outside the named cap")
        || m.contains("drill centre is outside")
        || m.contains("planar shell opening")
        || m.contains("shell witness")
    {
        return Some(
            "pass an interior point on the target face (not on an edge) via `feature.near([x, y, z])`, using a `sample_point_mm` from `nearest` or `partup inspect FILE --near X,Y,Z --radius R`",
        );
    }
    if m.contains("unknown sketch") || m.contains("expected sketch") {
        return Some(
            "declare sketches with `sketch s on xy { profile = ... }` (or `xz`, `yz`, `feat.top`, `place(...)`) before referencing them (`partup docs sketch`)",
        );
    }
    if m.contains("missing face") || m.contains("unknown face") || m.contains("ambiguous face") {
        return Some(
            "reference faces with `feat.top`, `feat.bottom`, `feat.start`, `feat.end`, `feat.sides`, or `feat.near([x, y, z])` (`partup docs faces`)",
        );
    }
    if m.contains("unknown parameter") {
        return Some(
            "declare parameters with `param name: length = 10 mm` (or `param name = 10 mm` in Partdown 3) before passing `--set name=value`",
        );
    }
    if m.contains("expected planar face") || m.contains("not on a planar face") {
        return Some(
            "sketches and planar caps require a flat face or datum plane (`xy`, `xz`, `yz`, or `place(origin: ..., z: ...)`); see `partup docs place`",
        );
    }
    if m.contains("sections do not fit within the tolerance")
        || m.contains("ball's centre does not settle")
    {
        return Some(
            "rolling-ball fillet could not fit across the varying curvature at this curved junction; try a smaller fillet radius or simplify the intersecting surfaces",
        );
    }
    if m.contains("fillet") || m.contains("chamfer") || m.contains("blend") {
        return Some(
            "try a smaller radius/distance, pick edges with `edges(near: [x, y, z])`, or inspect edges via `partup inspect FILE --edges` (`partup docs fillet`)",
        );
    }
    if m.contains("removed all material")
        || m.contains("removes all material")
        || m.contains("empty solid")
        || m.contains("no intersection")
    {
        return Some(
            "check sketch plane placement (`on xy(z)`, `place(...)`) and feature direction/depth (`down: true`, `both: true`, or omit `depth:` for through cut)",
        );
    }
    None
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
    let mut obj = if let Some((line, column)) = position {
        json!({"file":path.to_string_lossy(),"code":code,"line":line,"column":column,"message":err.message()})
    } else {
        diagnostic(&path, code, err.message()).remove(0)
    };
    let map = obj.as_object_mut().unwrap();
    if let Some(hint) = err.hint().or_else(|| diagnostic_hint(code, err.message())) {
        map.insert("hint".into(), json!(hint));
    }
    if !err.nearest().is_empty() {
        map.insert(
            "nearest".into(),
            json!(err.nearest().iter().map(candidate_json).collect::<Vec<_>>()),
        );
    }
    obj
}

pub fn print_error_human(d: &Value) {
    print_error_human_with_source(d, None);
}

pub fn print_error_human_with_source(d: &Value, loaded_source: Option<(&Path, &str)>) {
    let style = crate::cli_style::Style::stderr();
    let file = d["file"].as_str().unwrap_or_default();
    let message = d["message"].as_str().unwrap_or_default();
    let err_label = style.bold_red("error:");
    if d["line"].is_null() {
        eprintln!("{err_label} {file}: {message}");
    } else {
        let loc = format!("{file}:{}:{}", d["line"], d["column"]);
        eprintln!("{err_label} {}: {message}", style.bold(&loc));
        if let (Some(line), Some(col)) = (d["line"].as_u64(), d["column"].as_u64()) {
            let file_path = Path::new(file);
            let snippet = match loaded_source {
                Some((loaded_path, src)) if loaded_path == file_path => {
                    crate::cli_style::format_source_snippet_from_str(
                        src,
                        line as usize,
                        col as usize,
                        style,
                    )
                }
                _ => crate::cli_style::format_source_snippet(
                    file_path,
                    line as usize,
                    col as usize,
                    style,
                ),
            };
            if let Some(snippet) = snippet {
                eprintln!("{snippet}");
            }
        }
    }
    if let Some(nearest) = d.get("nearest").and_then(|v| v.as_array()) {
        for cand in nearest.iter().take(3) {
            match cand["kind"].as_str() {
                Some("edge") => {
                    let id = cand["edge_id"].as_u64().unwrap_or(0);
                    let kind = cand["curve_kind"].as_str().unwrap_or("edge");
                    let dist = cand["distance_mm"].as_f64().unwrap_or(0.0);
                    let mid = cand["midpoint_mm"].as_array();
                    let len = cand["length_mm"].as_f64().unwrap_or(0.0);
                    let dihedral = cand["dihedral_deg"]
                        .as_f64()
                        .map_or(String::new(), |a| format!(", dihedral={a:.1}°"));
                    let rad = cand["radius_mm"]
                        .as_f64()
                        .map_or(String::new(), |r| format!(", r={r:.3}"));
                    if let Some(m) = mid
                        && m.len() == 3
                    {
                        eprintln!(
                            "  nearest edge #{id} ({kind}{rad}, dist={dist:.3} mm, mid=[{:.3}, {:.3}, {:.3}], len={len:.3} mm{dihedral})",
                            m[0].as_f64().unwrap_or(0.0),
                            m[1].as_f64().unwrap_or(0.0),
                            m[2].as_f64().unwrap_or(0.0),
                        );
                    }
                }
                Some("face") => {
                    let id = cand["face_id"].as_u64().unwrap_or(0);
                    let kind = cand["surface_kind"].as_str().unwrap_or("face");
                    let dist = cand["distance_mm"].as_f64().unwrap_or(0.0);
                    let pt = cand["sample_point_mm"].as_array();
                    let labels: Vec<&str> = cand["labels"]
                        .as_array()
                        .map(|a| a.iter().filter_map(|v| v.as_str()).collect())
                        .unwrap_or_default();
                    let label_str = if labels.is_empty() {
                        String::new()
                    } else {
                        format!(", labels=[{}]", labels.join(", "))
                    };
                    if let Some(p) = pt
                        && p.len() == 3
                    {
                        eprintln!(
                            "  nearest face #{id} ({kind}, dist={dist:.3} mm, sample=[{:.3}, {:.3}, {:.3}]{label_str})",
                            p[0].as_f64().unwrap_or(0.0),
                            p[1].as_f64().unwrap_or(0.0),
                            p[2].as_f64().unwrap_or(0.0),
                        );
                    }
                }
                _ => {}
            }
        }
    }
    if let Some(hint) = d.get("hint").and_then(|v| v.as_str()) {
        eprintln!("  {} {hint}", style.bold_cyan("hint:"));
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
    let code = match error.kind() {
        partup::ErrorKind::Syntax => "E_SYNTAX",
        partup::ErrorKind::Usage => "E_USAGE",
        _ => "E_MODEL",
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
    let candidate_names: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
    let errors: Failure = overrides
        .keys()
        .filter(|name| !names.contains(name))
        .take(16)
        .map(|name| {
            let suggestion =
                crate::cli_style::did_you_mean_suffix(name, candidate_names.iter().copied());
            from_error(
                input,
                "",
                "E_MODEL",
                &partup::Error::model(format!("unknown parameter {name}{suggestion}")),
            )
        })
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
