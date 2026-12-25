#![cfg(feature = "ap242")]
use haecceity::p21::{Attribute as A, Document, RawEntity};
use std::{collections::BTreeMap, fs, process::Command};
use uppart::{UuidPolicy, evaluate, export_ap242_with_uuids, parse};

const SOURCE: &str = include_str!("../examples/bearing.part");
const NS: &str = "550e8400-e29b-41d4-a716-446655440000";

fn read(text: String) -> BTreeMap<String, String> {
    let doc = Document::parse(text.into_bytes()).unwrap();
    let errors = haecceity::express::validate_document(&doc);
    assert!(errors.is_empty(), "{errors:?}");
    let mut ids = BTreeMap::new();
    for (_, record) in doc.iter() {
        let RawEntity::Simple {
            name, attributes, ..
        } = record
        else {
            continue;
        };
        if name != "V5_UUID_ATTRIBUTE" {
            continue;
        }
        let [A::String(uuid), A::Typed { type_name, value }] = attributes.as_slice() else {
            panic!()
        };
        assert_eq!(type_name, "UUID_SET_ITEM");
        let A::List(items) = value.as_ref() else {
            panic!()
        };
        let [A::EntityRef(id)] = items.as_slice() else {
            panic!()
        };
        let RawEntity::Simple {
            name, attributes, ..
        } = doc.get(*id).unwrap()
        else {
            panic!()
        };
        let A::String(key) = &attributes[0] else {
            panic!()
        };
        assert_eq!(
            name,
            if key.contains('.') {
                "ADVANCED_FACE"
            } else {
                "SHAPE_ASPECT"
            }
        );
        assert!(ids.insert(key.clone(), uuid.clone()).is_none());
    }
    ids
}

fn ids(source: &str, policy: UuidPolicy) -> BTreeMap<String, String> {
    let m = evaluate(&parse(source).unwrap(), &Default::default()).unwrap();
    read(export_ap242_with_uuids(&m, &policy).unwrap())
}

#[test]
fn stable_named_items() {
    let src = SOURCE.replace("dia", "pitch");
    let base = ids(&src, UuidPolicy::PartName);
    // Independent Python uuid.uuid5 vectors for "Bearing plate".
    assert_eq!(base.len(), 5);
    assert_eq!(base["plate"], "94817ee0-a4bb-51fc-b198-8f9504d4abd6");
    assert_eq!(base["plate.top"], "fb987a08-a2cd-5e78-9620-2c32909d0738");
    assert_eq!(base["plate.bottom"], "97952114-4623-56d9-b307-ae56a014505e");
    assert_eq!(base["bearing"], "57382ba0-471d-5013-aa72-27d9428e4cd3");
    assert_eq!(base["bearing.wall"], "019260d5-813b-568c-94d9-6ac5296f5a46");
    assert_eq!(
        base,
        ids(
            &src.replace("= 12", "= 14").replace("5, -3", "2, 1"),
            UuidPolicy::PartName
        )
    );
    let renamed = ids(&src.replace("bearing", "bore"), UuidPolicy::PartName);
    assert_eq!(renamed.len(), 5);
    for (name, id) in &base {
        assert_eq!(
            id == &renamed[&name.replace("bearing", "bore")],
            name.starts_with("plate")
        );
    }
}

#[test]
fn part_namespace_override() {
    let renamed = SOURCE.replace("Bearing plate", "Bracket");
    let custom = UuidPolicy::Namespace(NS.into());
    let a = ids(SOURCE, custom.clone());
    assert_eq!(a["plate"], "ab6c7f03-e442-5211-b335-7560bb950512");
    assert_eq!(a, ids(&renamed, custom));
    assert_ne!(
        ids(&renamed, UuidPolicy::PartName)["plate"],
        "94817ee0-a4bb-51fc-b198-8f9504d4abd6"
    );
}

#[test]
fn cli_defaults_and_opt_out() {
    let dir = std::env::temp_dir().join(format!("uppart-uuid-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let output = dir.join("model.step");
    let build = |file: &str, flags: &[&str]| {
        let result = Command::new(env!("CARGO_BIN_EXE_uppart"))
            .args(["build", file, "-o"])
            .arg(&output)
            .args(flags)
            .output()
            .unwrap();
        if !result.status.success() {
            assert!(!output.exists());
            return Err(String::from_utf8(result.stderr).unwrap());
        }
        let text = fs::read_to_string(&output).unwrap();
        fs::remove_file(&output).unwrap();
        Ok(text)
    };
    let blank = "examples/blank.part";
    let bearing = "examples/bearing.part";
    let plain = build(blank, &[]).unwrap();
    assert!(plain.contains("AUTOMOTIVE_DESIGN") && !plain.contains("UUID_ATTRIBUTE"));
    assert_eq!(read(build(blank, &["--ap242"]).unwrap()).len(), 3);
    assert_eq!(read(build(bearing, &[]).unwrap()).len(), 5);
    let off = build(bearing, &["--no-uuids"]).unwrap();
    assert!(off.contains("AP242_MANAGED") && !off.contains("UUID_ATTRIBUTE"));
    assert_eq!(
        read(build(bearing, &["--uuid-namespace", NS]).unwrap())["plate"],
        "ab6c7f03-e442-5211-b335-7560bb950512"
    );
    assert!(
        build(blank, &["--uuid-namespace", "bad"])
            .unwrap_err()
            .contains("invalid UUID")
    );
    assert!(build(blank, &["--no-uuids", "--uuid-namespace", NS]).is_err());
    fs::remove_dir(dir).unwrap();
}
