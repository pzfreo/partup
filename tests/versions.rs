use partup::{
    DocumentKind, LanguageVersion, check_preamble, compile_assembly, document_header, evaluate,
    evaluate_at, is_assembly, parse,
};
use std::{collections::BTreeMap, fs, process::Command};

// Exercise the exact mixed-version files from the preview guide.
fn designs() -> (&'static str, &'static str) {
    let mut files = include_str!("../docs/guide/partdown-3/index.md")
        .split("```text")
        .skip(1)
        .map(|block| block.split_once("```").unwrap().0);
    (files.next().unwrap(), files.next().unwrap())
}

#[test]
fn version_tokens_and_body_kind_are_independent() {
    let (block, _) = designs();
    for (tag, version) in [("2", LanguageVersion::V2), ("3", LanguageVersion::V3)] {
        let s = format!("// partdown 9\npartdown // version\n{tag} assembly \"Links\" {{}}");
        let h = document_header(&s).unwrap();
        assert_eq!(h.kind, DocumentKind::Assembly);
        assert_eq!(h.version, version);
        assert!(is_assembly(&s));
        assert!(parse(&s).is_err());
    }
    for invalid in ["1", "4", "20", "30", "03", "3.1", "3beta", ""] {
        let s = block.replace("partdown 3", &format!("partdown {invalid}"));
        assert!(document_header(&s).is_err(), "{invalid}");
        assert!(parse(&s).is_err());
    }
    assert!(
        document_header("// title\npartdown 42 part")
            .unwrap_err()
            .contains("2:10: unsupported Partdown version")
    );
}

#[test]
fn explicit_and_inferred_lengths_share_geometry_and_range_checks() {
    let (block, _) = designs();
    let old = block.replace("partdown 3", "partdown 2");
    assert!(parse(&old).is_err());
    assert!(check_preamble(&old).is_err());
    check_preamble(block).unwrap();
    let v2 = parse(&old.replace("width =", "width: length =")).unwrap();
    let v3 = parse(block).unwrap();
    for part in [v2, v3] {
        let m = evaluate(&part, &BTreeMap::from([("width".into(), 9.)])).unwrap();
        assert_eq!(m.dimensions(), [9., 5., 2.]);
        assert!((m.measurements().volume - 90.).abs() < 1e-9);
        assert!(evaluate(&part, &BTreeMap::from([("width".into(), 13.)])).is_err());
    }
    for value in ["8", "4 + 4", "8 inch"] {
        assert!(parse(&block.replace("8 mm", value)).is_err());
    }
    assert!(check_preamble(&block.replace("12 mm", "12 deg")).is_err());
}

#[test]
fn siblings_choose_their_own_versions() {
    let dir = std::env::temp_dir().join(format!("partup-versions-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let path = dir.join("holder.part");
    let child = dir.join("pad.part");
    let (block, root) = designs();
    fs::write(&path, root).unwrap();
    fs::write(&child, block).unwrap();
    let part = parse(root).unwrap();
    let load = || evaluate_at(&part, &Default::default(), &path);
    assert_eq!(load().unwrap().dimensions(), [10., 5., 2.]);
    let info = Command::new(env!("CARGO_BIN_EXE_partup"))
        .arg("info")
        .arg(&child)
        .arg("--json")
        .output()
        .unwrap();
    assert!(info.status.success());
    let data: serde_json::Value = serde_json::from_slice(&info.stdout).unwrap();
    assert_eq!(data["partdown_version"], 3);
    fs::write(&child, block.replace("partdown 3", "partdown 9")).unwrap();
    let error = load().unwrap_err();
    assert!(
        error.contains("pad.part") && error.contains("unsupported Partdown version"),
        "{error}"
    );
    fs::write(&child, block.replace("partdown 3", "partdown 2")).unwrap();
    assert!(load().is_err());
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn v3_assembly_can_use_v2_parts() {
    let source = include_str!("../examples/pair.asm")
        .replace("partdown 2", "partdown 3")
        .replace(
            "use base = part(\"link.part\")",
            "param size = 6 mm use base = part(\"link.part\",span:size)",
        );
    let a = compile_assembly(&source, std::path::Path::new("examples/pair.asm")).unwrap();
    assert_eq!(a.measurements.solids, 2);
    assert!((a.measurements.volume - 20.).abs() < 1e-9);
}
