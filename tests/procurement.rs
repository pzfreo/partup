use partup::{evaluate, parse};

fn source(version: u8, declarations: &str) -> String {
    format!(
        "partdown {version}\npart \"Procurement control\" {{\n{declarations}\n    sketch plan on xy {{ profile = rect(7, 4) }}\n    body = extrude(plan, 2)\n}}"
    )
}

fn metadata(version: u8, declarations: &str) -> partup::ir::Metadata {
    let model = evaluate(
        &parse(&source(version, declarations)).unwrap(),
        &Default::default(),
    )
    .unwrap();
    // A 7 × 4 × 2 rectangular solid has volume 56 and these centred bounds.
    let g = model.measurements();
    assert_eq!(g.solids, 1);
    assert!((g.volume - 56.).abs() < 1e-8);
    assert_eq!(g.bbox_min, [-3.5, -2., 0.]);
    assert_eq!(g.bbox_max, [3.5, 2., 2.]);
    model.metadata
}

#[test]
fn purchased_components() {
    let m = metadata(3, "made bought");
    assert!(m.bought && !m.alternative_bought && m.routes.is_empty());
    let m = metadata(
        3,
        "bought \"Spare item in cabinet\"\ndesignation \"Workshop item\"",
    );
    assert!(m.bought && !m.alternative_bought && m.routes.is_empty());
    assert_eq!(m.designation.as_deref(), Some("Workshop item"));
    assert_eq!(m.procurement_note.as_deref(), Some("Spare item in cabinet"));
}

#[test]
fn bought_stock_is_fabricated() {
    let m = metadata(
        3,
        "made by mill then polish\nbought\ndesignation \"Workshop item\"",
    );
    assert!(m.bought && !m.alternative_bought && m.bought_stock);
    assert_eq!(m.routes.len(), 1);
    assert_eq!(m.routes[0].steps[0].name, "mill");
    assert_eq!(m.routes[0].steps[1].name, "polish");
    assert_eq!(m.designation.as_deref(), Some("Workshop item"));
}

#[test]
fn prior_procurement_and_invalid_forms() {
    for version in [2, 3] {
        let m = metadata(version, "bought\nor made by mill");
        assert!(m.bought && !m.alternative_bought && !m.bought_stock);
        assert_eq!(m.routes[0].steps[0].name, "mill");
        let m = metadata(version, "made by mill\nor bought");
        assert!(!m.bought && m.alternative_bought);
        for invalid in [
            "bought\nbought",
            "bought\nmade by mill",
            "made by mill\nor bought\nbought",
            "or bought",
            "made bought extra",
            "bought \"unterminated",
        ] {
            let error = parse(&source(version, invalid)).unwrap_err();
            assert!(error.byte_offset().is_some(), "{invalid}: {error}");
        }
    }
    for invalid in ["made bought", "bought \"note\"", "made by mill\nbought"] {
        assert!(parse(&source(2, invalid)).is_err(), "{invalid}");
    }
}

mod common;

#[test]
fn procurement_json_and_step_warning() {
    let dir = common::TempDir::new("procurement-control");
    let run = |args: &[&str]| {
        let out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
            .current_dir(dir.path())
            .args(args)
            .arg("--json")
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        serde_json::from_slice::<serde_json::Value>(&out.stdout).unwrap()
    };
    dir.write(
        "stock.part",
        source(
            3,
            "made by mill then polish\nbought\nor made by print(walls: 3, infill: 27)",
        ),
    );
    for args in [
        &["check", "stock.part"][..],
        &["info", "stock.part"],
        &["build", "stock.part", "--verify"],
    ] {
        let report = run(args);
        let m = &report["procurement"];
        assert_eq!(m["bought_stock"], true);
        assert_eq!(m["routes"][0]["primary"], true);
        assert_eq!(m["routes"][1]["primary"], false);
        assert_eq!(m["routes"][1]["steps"][0]["walls"], 3);
        assert_eq!(m["routes"][1]["steps"][0]["infill_percent"], 27.0);
        if args[0] == "build" {
            assert!(
                report["warnings"]
                    .to_string()
                    .contains("stock.part:4:1: procurement intent")
            );
        }
    }
    dir.write(
        "component.part",
        source(
            3,
            "bought \"Reserve item\"\ndesignation \"Control component\"\nor made by mill",
        ),
    );
    let m = &run(&["check", "component.part"])["procurement"];
    assert_eq!(m["bought"], true);
    assert_eq!(m["bought_stock"], false);
    assert_eq!(m["note"], "Reserve item");
    assert_eq!(m["designation"], "Control component");
    assert_eq!(m["routes"][0]["primary"], false);
    dir.write(
        "assembly.asm",
        "partdown 3\nassembly \"Control assembly\" {\n  use item = part(\"component.part\")\n}",
    );
    let report = run(&["build", "assembly.asm"]);
    assert!(
        report["warnings"]
            .to_string()
            .contains("component.part:3:1: procurement intent")
    );
    assert!((report["volume_mm3"].as_f64().unwrap() - 56.0).abs() < 1e-8);
}

#[test]
fn only_primary_fabrication_route_supplies_color() {
    let png = |version, declarations: &str| {
        let parsed = parse(&source(version, declarations)).unwrap();
        let compiled = partup::compile(&parsed, &Default::default()).unwrap();
        compiled.render_png().unwrap()
    };
    // The declared route colour applies to the current part only when fabrication
    // is primary. Procurement and alternate fabrication have no geometry effect.
    let plain = png(3, "");
    let green = png(3, "color \"#229944\"");
    assert!(plain != green);
    for declarations in [
        "made bought\nor made by grind, color \"#229944\"",
        "bought \"Stored spare\"\nor made by grind, color \"#229944\"",
        "bought\nor made by grind, color \"#229944\"",
    ] {
        assert!(
            png(3, declarations) == plain,
            "alternative color: {declarations}"
        );
    }
    assert!(png(2, "bought\nor made by grind, color \"#229944\"") == png(2, ""));
    assert!(png(3, "made by grind, color \"#229944\"\nbought") == green);
    assert!(png(3, "made by grind, color \"#229944\"\nor bought") == green);
    assert!(
        png(
            3,
            "color \"#229944\"\nmade bought\nor made by grind, color \"#993322\""
        ) == green
    );
}

#[test]
fn assembly_color_follows_primary_route() {
    let dir = common::TempDir::new("procurement-assembly-color");
    let assembly =
        "partdown 3\nassembly \"Control assembly\" {\n use item = part(\"component.part\")\n}";
    let run = |declarations| {
        dir.write("component.part", source(3, declarations));
        let compiled = partup::compile_assembly(assembly, &dir.join("main.asm")).unwrap();
        (
            compiled.render_png().unwrap(),
            compiled.export_step().unwrap(),
        )
    };
    let plain = run("");
    let green = run("color \"#229944\"");
    let alternative = run("made bought\nor made by grind, color \"#229944\"");
    let stock = run("made by grind, color \"#229944\"\nbought");
    assert!(plain.0 != green.0);
    assert!(alternative.0 == plain.0);
    assert!(stock.0 == green.0);
    // The same component-color resolution drives AP214 assembly styling.
    let styles = |step: &str| {
        step.lines()
            .filter(|line| line.contains("COLOUR_RGB"))
            .map(|line| line.split_once('=').unwrap().1.to_owned())
            .collect::<Vec<_>>()
    };
    assert_ne!(styles(&plain.1), styles(&green.1));
    assert_eq!(styles(&alternative.1), styles(&plain.1));
    assert_eq!(styles(&stock.1), styles(&green.1));
}

#[test]
fn sheet_route_thickness_is_structured_and_does_not_resize_geometry() {
    let dir = common::TempDir::new("sheet-route-thickness");
    let run = |args: &[&str]| {
        let out = std::process::Command::new(env!("CARGO_BIN_EXE_partup"))
            .current_dir(dir.path())
            .args(args)
            .arg("--json")
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        serde_json::from_slice::<serde_json::Value>(&out.stdout).unwrap()
    };
    dir.write("panel.part",source(3,"material \"Aluminium\"\nmade by print, material \"Nylon\", sheet 0.4 cm\nor made by laser, material \"Acrylic\", sheet 0.125 inch"));
    for args in [
        &["check", "panel.part"][..],
        &["info", "panel.part"],
        &["build", "panel.part", "--verify"],
    ] {
        let r = run(args);
        let routes = &r["procurement"]["routes"];
        assert_eq!(routes[0]["primary"], true);
        assert_eq!(routes[0]["material"]["name"], "Nylon");
        assert_eq!(routes[0]["sheet_thickness_mm"], 4.);
        assert_eq!(routes[1]["primary"], false);
        assert_eq!(routes[1]["material"]["name"], "Acrylic");
        assert_eq!(routes[1]["sheet_thickness_mm"], 3.175);
        assert_eq!(r["solids"], 1);
        assert!((r["volume_mm3"].as_f64().unwrap() - 56.).abs() < 1e-8);
        if args[0] != "info" {
            assert!(
                r["warnings"]
                    .to_string()
                    .contains("panel.part:4:1: procurement intent is retained in the IR and omitted from STEP exports")
            );
        }
    }
}

#[test]
fn invalid_sheet_quantities_are_located() {
    for version in [2, 3] {
        for suffix in [
            "0 mm",
            "-1 mm",
            "2",
            "1 deg",
            "1 mm2",
            "1 kg",
            "2 mm, sheet 1 mm",
            "1e308 m",
            "1 mm + 2 mm",
        ] {
            let decl = format!("made by print\nor made by laser, sheet {suffix}");
            let error = parse(&source(version, &decl)).unwrap_err();
            assert!(error.byte_offset().is_some(), "{suffix}");
        }
    }
}

#[test]
fn sheet_route_metadata_is_independent_of_material_and_primary_route() {
    for version in [2, 3] {
        let m = metadata(
            version,
            "material \"Aluminium\"\nmade by mill\nor made by laser, sheet 0.002 m, material \"Cork\"",
        );
        assert_eq!(m.material.as_ref().unwrap().name, "Aluminium");
        assert_eq!(m.primary_route().unwrap().sheet_thickness_mm, None);
        assert_eq!(m.routes[1].sheet_thickness_mm, Some(2.));
        assert_eq!(m.routes[1].material.as_ref().unwrap().name, "Cork");
    }
}
