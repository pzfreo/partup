mod common;
use common::{TempDir, assert_close};
use partup::{compile, compile_at, compile_report, parse};
use std::collections::BTreeMap;

const CONTROL: &str = r#"partdown 3
part "Scalar control" {
  param travel: length = 11 mm in 1..30 mm
  let total = travel + 7 mm
  check total <= 19 mm
  let width = 3 mm
  sketch p on xy { box = rect(width, 4 mm) }
  stock = extrude(p, 5 mm)
  check size.z <= 5 mm
}"#;

#[test]
fn parameter_guard_and_report() {
    let part = parse(CONTROL).unwrap();
    for (travel, passed) in [(11., true), (12., true), (13., false)] {
        let overrides = BTreeMap::from([("travel".to_owned(), travel)]);
        let report = compile_report(&part, &overrides).unwrap();
        let model = report.model();
        // The check depends on the parameter, independently of the 3×4×5 box.
        assert_close(model.measurements().volume, 60., 1e-7);
        assert_eq!(model.measurements().dimensions, [3., 4., 5.]);
        assert_eq!(model.measurements().solids, 1);
        assert_eq!(model.checks.len(), 2);
        let check = &model.checks[0];
        assert_eq!(check.measured, Some(travel + 7.));
        assert_eq!(check.limit, Some(19.));
        assert_eq!(check.passed, passed);
        assert_eq!(check.unit.as_deref(), Some("mm"));
        assert_eq!(check.byte, CONTROL.find("check total"));
        assert!(model.checks[1].passed);
        assert_eq!(compile(&part, &overrides).is_ok(), passed);
    }
}

#[test]
fn sibling_declaration_guard() {
    let d = TempDir::new("scalar_guard");
    d.write("control.part", CONTROL);
    for (travel, passed) in [(12, true), (13, false)] {
        let source = format!(
            r#"partdown 3 part "Sibling" {{
          use cfg = part("control.part", travel: {travel} mm)
          sketch p on xy {{ box = rect(cfg.width, 2 mm) }}
          stock = extrude(p, 6 mm)
        }}"#
        );
        let path = d.write("sibling.part", &source);
        let result = compile_at(&parse(&source).unwrap(), &Default::default(), &path);
        assert_eq!(result.is_ok(), passed);
        if let Ok(compiled) = result {
            assert_close(compiled.model().measurements().volume, 36., 1e-7);
        }
    }
}

#[test]
fn scalar_guard_errors_are_located() {
    for declaration in [
        "check unknown <= 19 mm",
        "check total <= 19 g",
        "check total <= 1 mm / 0",
        "check width <= 19 mm",
        "check total < 19 mm",
    ] {
        let source = CONTROL.replace("check total <= 19 mm", declaration);
        let error = match parse(&source) {
            Err(error) => error,
            Ok(part) => compile(&part, &Default::default()).err().unwrap(),
        };
        let byte = error.byte_offset().unwrap();
        let start = source.find(declaration).unwrap();
        assert!(
            (start..=start + declaration.len()).contains(&byte),
            "{error:?}"
        );
    }
}

#[test]
fn guard_keeps_pre_geometry_order_and_legacy_lengths() {
    let source = r#"partdown 2 part "Ordered" {
      let shift = -2 mm
      check shift <= -2 mm
      let next = shift + 5 mm
      check next <= 3 mm
      sketch p on yz { box = rect(2, 3) }
      stock = extrude(p, 4)
    }"#;
    let model = compile(&parse(source).unwrap(), &Default::default()).unwrap();
    assert_close(model.model().measurements().volume, 24., 1e-7);
    assert_eq!(model.model().checks.len(), 2);
    assert!(model.model().checks.iter().all(|check| check.passed));
    let source = source.replace("check shift <= -2 mm", "check shift <= next");
    let err = compile(&parse(&source).unwrap(), &Default::default())
        .err()
        .unwrap();
    assert!(err.to_string().contains("unknown binding next"));
}

#[test]
fn guard_can_read_an_earlier_import_only() {
    let d = TempDir::new("scalar_guard_scope");
    d.write(
        "values.part",
        "partdown 3 part \"Values\" { let allowance = 9 mm }",
    );
    let run = |header: &str| {
        let source = format!(
            r#"partdown 3 part "Scoped" {{
          let travel = 8 mm
          {header}
          sketch p on xy {{ box = rect(1 mm, 2 mm) }}
          stock = extrude(p, 3 mm)
        }}"#
        );
        let path = d.write("scoped.part", &source);
        compile_at(&parse(&source).unwrap(), &Default::default(), &path)
    };
    assert!(run("use cfg = part(\"values.part\") check travel <= cfg.allowance").is_ok());
    let err = run("check travel <= cfg.allowance use cfg = part(\"values.part\")")
        .err()
        .unwrap();
    assert!(err.to_string().contains("unknown binding cfg.allowance"));
}

#[test]
fn scalar_guard_cli_and_step_verification() {
    let d = TempDir::new("scalar_guard_cli");
    let path = d.write("control.part", CONTROL);
    let run = |args: &[&str]| {
        std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
            .args(args)
            .current_dir(d.path())
            .output()
            .unwrap()
    };
    let name = path.file_name().unwrap().to_str().unwrap();
    let fail = run(&["check", name, "--set", "travel=13", "--json"]);
    assert!(!fail.status.success());
    let report: serde_json::Value = serde_json::from_slice(&fail.stdout).unwrap();
    assert_eq!(report["checks"][0]["passed"], false);
    assert_eq!(report["checks"][0]["kind"], "scalar_max");
    assert_eq!(report["checks"][0]["measured"], 20.);
    assert_eq!(report["checks"][0]["limit"], 19.);
    assert_eq!(report["checks"][0]["line"], 5);
    assert_eq!(report["checks"][1]["passed"], true);
    let success = run(&[
        "build",
        name,
        "--verify",
        "--set",
        "travel=12",
        "-o",
        "control.step",
        "--json",
    ]);
    assert!(
        success.status.success(),
        "{}",
        String::from_utf8_lossy(&success.stdout)
    );
    let step = std::fs::read_to_string(d.join("control.step")).unwrap();
    common::verify_step_text_volume(&step, 60., 1e-7);
}

#[test]
fn enforcing_compile_stops_at_a_failed_guard_before_geometry() {
    let source = CONTROL.replace("rect(width, 4 mm)", "rect(width, -4 mm)");
    let part = parse(&source).unwrap();
    let err = compile(&part, &BTreeMap::from([("travel".to_owned(), 13.)]))
        .err()
        .unwrap();
    assert!(err.to_string().contains("total"));
    assert_eq!(err.byte_offset(), source.find("check total"));
    let source = CONTROL.replace("<= 19 mm", "<= 17 mm");
    assert!(partup::check_preamble(&source).is_err());
}

#[test]
fn guards_respect_transitive_import_order_and_formula_capture() {
    let d = TempDir::new("ordered_guard_captures");
    d.write(
        "dimensions.part",
        "partdown 3 part \"Dimensions\" { let height = 14 mm }",
    );
    let run = |header: &str| {
        let source = format!(
            r#"partdown 3 part "Probe" {{
          {header}
          sketch p on xy {{ box = rect(2 mm, 3 mm) }}
          stock = extrude(p, 4 mm)
        }}"#
        );
        let path = d.write("probe.part", &source);
        compile_at(&parse(&source).unwrap(), &Default::default(), &path)
    };
    for header in [
        "let measured = cfg.height check measured <= 15 mm use cfg = part(\"dimensions.part\")",
        "let bound = formula(x, is: x + cfg.height) let measured = 12 mm check measured <= bound(1 mm) use cfg = part(\"dimensions.part\")",
        "let bound = formula(x, is: x + cfg.height) use cfg = part(\"dimensions.part\") let measured = 12 mm check measured <= bound(1 mm)",
    ] {
        let error = run(header).err().unwrap();
        assert!(
            error.to_string().contains("unknown binding cfg.height"),
            "{error}"
        );
        assert!(error.byte_offset().is_some());
    }
    assert!(run("use cfg = part(\"dimensions.part\") let bound = formula(x, is: x + cfg.height) let measured = 12 mm check measured <= bound(1 mm)").is_ok());
    // Preserve the previously available legacy preloading behavior for parts without guards.
    assert!(run("let measured = cfg.height use cfg = part(\"dimensions.part\")").is_ok());
}

#[test]
fn subsequent_import_remains_available_to_geometry() {
    let d = TempDir::new("guard_then_import");
    d.write(
        "dimensions.part",
        "partdown 3 part \"Dimensions\" { let height = 14 mm }",
    );
    let source = r#"partdown 3 part "Probe" {
      let travel = 8 mm
      check travel <= 10 mm
      use cfg = part("dimensions.part")
      sketch p on xy { box = rect(2 mm, 3 mm) }
      stock = extrude(p, cfg.height)
    }"#;
    let path = d.write("probe.part", source);
    let model = compile_at(&parse(source).unwrap(), &Default::default(), &path).unwrap();
    assert_close(model.model().measurements().volume, 84., 1e-7);
    let source = source.replace(
        "check travel <= 10 mm\n      use cfg = part(\"dimensions.part\")",
        "use cfg = part(\"dimensions.part\")\n      check travel <= 10 mm\n      let later = 2 mm",
    );
    assert!(partup::check_preamble(&source).is_ok());
}

#[test]
fn guard_import_arguments_preserve_earlier_formula_scope() {
    let d = TempDir::new("guard_import_arguments");
    d.write(
        "metrics.part",
        "partdown 3 part \"Metrics\" { let extent = 16 mm }",
    );
    d.write(
        "bounds.part",
        "partdown 3 part \"Bounds\" { param upper: length = 2 mm }",
    );
    let run = |header: &str| {
        let source = format!(
            r#"partdown 3 part "Probe" {{
          {header}
          let travel = 13 mm
          check travel <= limits.upper
          sketch p on xy {{ box = rect(2 mm, 3 mm) }}
          stock = extrude(p, 4 mm)
        }}"#
        );
        let path = d.write("probe.part", &source);
        compile_at(&parse(&source).unwrap(), &Default::default(), &path)
    };
    let error = run("let increase = formula(x,is:x+cfg.extent) use cfg = part(\"metrics.part\") use limits = part(\"bounds.part\", upper: increase(1 mm))").err().unwrap();
    assert!(error.to_string().contains("unknown binding cfg.extent"));
    assert!(error.byte_offset().is_some());
    assert!(run("use cfg = part(\"metrics.part\") let increase = formula(x,is:x+cfg.extent) use limits = part(\"bounds.part\", upper: increase(1 mm))").is_ok());
}

#[test]
fn guard_import_alias_does_not_overwrite_local_components() {
    let d = TempDir::new("guard_import_collision");
    d.write(
        "coordinates.part",
        "partdown 3 part \"Coordinates\" { let x = 12 mm }",
    );
    let source = r#"partdown 3 part "Probe" {
      let data = [3 mm, 4 mm]
      use data = part("coordinates.part")
      let travel = 8 mm
      check travel <= data[0]
      sketch p on xy { box = rect(2 mm, 3 mm) }
      stock = extrude(p, 4 mm)
    }"#;
    let path = d.write("probe.part", source);
    let error = compile_at(&parse(source).unwrap(), &Default::default(), &path)
        .err()
        .unwrap();
    assert!(error.to_string().contains("duplicate binding data"));
    assert!(error.byte_offset().is_some());
    let legacy = source.replace("check travel <= data[0]", "");
    assert!(compile_at(&parse(&legacy).unwrap(), &Default::default(), &path).is_err());
}

#[test]
fn guard_dependencies_preserve_order_across_sibling_boundaries() {
    let d = TempDir::new("guard_nested_scope");
    d.write(
        "source.part",
        "partdown 3 part \"Source\" { let span = 13 mm }",
    );
    let source = r#"partdown 3 part "Probe" {
      use limits = part("limits.part")
      let travel = 11 mm
      check travel <= limits.upper
      sketch p on xy { box = rect(2 mm, 3 mm) }
      stock = extrude(p, 4 mm)
    }"#;
    let path = d.write("probe.part", source);
    d.write(
        "limits.part",
        "partdown 3 part \"Limits\" { let upper = data.span use data = part(\"source.part\") }",
    );
    let error = compile_at(&parse(source).unwrap(), &Default::default(), &path)
        .err()
        .unwrap();
    assert!(error.to_string().contains("unknown binding data.span"));
    d.write(
        "limits.part",
        "partdown 3 part \"Limits\" { use data = part(\"source.part\") let upper = data.span }",
    );
    assert!(compile_at(&parse(source).unwrap(), &Default::default(), &path).is_ok());
}
