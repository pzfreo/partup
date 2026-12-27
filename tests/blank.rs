use partup::parse_blank;
use std::process::Command;
const SAMPLE: &str = include_str!("../examples/blank.part");

#[test]
fn dimensions_and_metadata() {
    let part = parse_blank(SAMPLE).unwrap();
    assert_eq!(part.dimensions, [32., 18.5, 4.]);
    assert_eq!(part.parameters[0].range, [12., 65.]);
    assert_eq!(part.parameters[1].label, "Depth");
}
#[test]
fn comments_and_unicode() {
    let source = SAMPLE.replace("Gauge blank", "Ø // 黄銅") + "//end";
    assert_eq!(parse_blank(&source).unwrap().name, "Ø // 黄銅");
}
#[test]
fn inclusive_range() {
    for n in ["12", "65"] {
        assert!(parse_blank(&SAMPLE.replace("32 in", &format!("{n} in"))).is_ok());
    }
}
#[test]
fn rejects_invalid_and_unsupported() {
    for (before, after) in [
        ("32 in", "66 in"),
        ("param depth", "param width"),
        ("rect(width", "rect(missing"),
        ("footprint,", "other,"),
        ("18.5", "18."),
        ("12..65", "12.65"),
        ("rect(", "circle("),
        ("partdown", "partdownX"),
        ("4)", "0)"),
        ("blank =", "@"),
        ("Gauge blank\"", "missing"),
    ] {
        assert!(
            parse_blank(&SAMPLE.replace(before, after)).is_err(),
            "{after}"
        );
    }
    assert!(parse_blank(&(SAMPLE.to_owned() + "garbage")).is_err());
}
#[test]
fn cli() {
    for (args, code) in [
        (vec!["check", "examples/blank.part"], 0),
        (vec!["check", "Cargo.toml"], 1),
        (vec![], 2),
    ] {
        let out = Command::new(env!("CARGO_BIN_EXE_partup"))
            .args(args)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(code));
        if code == 0 {
            assert_eq!(
                String::from_utf8(out.stdout).unwrap().trim(),
                "Gauge blank: 32 x 18.5 x 4 mm\ntopology: 1 solid, genus 0, 0 voids"
            );
        }
    }
}
