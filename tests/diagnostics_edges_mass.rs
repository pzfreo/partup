mod common;

use common::TempDir;
use serde_json::Value;
use std::process::Command;

fn run_cli(dir: &TempDir, args: &[&str]) -> (i32, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(dir.path())
        .args(args)
        .output()
        .unwrap();
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

fn run_json(dir: &TempDir, args: &[&str], expected_code: i32) -> Value {
    let mut full = args.to_vec();
    full.push("--json");
    let (code, stdout, stderr) = run_cli(dir, &full);
    assert_eq!(
        code, expected_code,
        "args={full:?}\nstdout={stdout}\nstderr={stderr}"
    );
    assert!(stderr.is_empty(), "unexpected stderr: {stderr}");
    serde_json::from_str(&stdout).unwrap_or_else(|e| panic!("invalid json: {e}\n{stdout}"))
}

#[test]
fn missed_and_ambiguous_edge_selectors_report_nearest_edges_and_hint() {
    let dir = TempDir::new("nearest-edges");
    // 20 x 10 x 6 mm box centered in XY (x in [-10, 10], y in [-5, 5], z in [0, 6]).
    dir.write(
        "miss.part",
        r#"partdown 2
part "BoxMiss" {
  sketch s on xy { a = rect(20, 10) }
  body = extrude(s, 6)
  f = fillet(edges(near: [10, 0, 5.5]), 1)
}"#,
    );

    let r = run_json(&dir, &["check", "miss.part"], 1);
    assert_eq!(r["ok"], false);
    let err = &r["errors"][0];
    assert_eq!(err["code"], "E_MODEL");
    assert_eq!(err["line"], 5);
    assert!(err["hint"].as_str().is_some_and(|h| h.contains("--edges")));
    let nearest = err["nearest"].as_array().expect("nearest edges array");
    assert_eq!(nearest.len(), 5);
    let first = &nearest[0];
    assert_eq!(first["kind"], "edge");
    assert!((first["distance_mm"].as_f64().unwrap() - 0.5).abs() < 1e-6);
    assert_eq!(first["curve_kind"], "line");
    assert!((first["length_mm"].as_f64().unwrap() - 10.0).abs() < 1e-6);
    assert!((first["dihedral_deg"].as_f64().unwrap() - 90.0).abs() < 1e-4);
    assert_eq!(first["sharp"], true);
    assert_eq!(first["adjacent_face_ids"].as_array().unwrap().len(), 2);
    let mid = first["midpoint_mm"].as_array().unwrap();
    assert!((mid[0].as_f64().unwrap() - 10.0).abs() < 1e-6);
    assert!((mid[1].as_f64().unwrap() - 0.0).abs() < 1e-6);
    assert!((mid[2].as_f64().unwrap() - 6.0).abs() < 1e-6);
    // Monotonically non-decreasing distances.
    for pair in nearest.windows(2) {
        assert!(
            pair[0]["distance_mm"].as_f64().unwrap()
                <= pair[1]["distance_mm"].as_f64().unwrap() + 1e-12
        );
    }

    // Human stderr displays nearest candidates and hint.
    let (code, _stdout, stderr) = run_cli(&dir, &["check", "miss.part"]);
    assert_eq!(code, 1);
    assert!(stderr.contains("nearest edge #"), "stderr={stderr}");
    assert!(stderr.contains("hint:"), "stderr={stderr}");

    // Ambiguous corner witness reports nearest incident edges.
    dir.write(
        "corner.part",
        r#"partdown 2
part "Corner" {
  sketch s on xy { a = rect(20, 10) }
  body = extrude(s, 6)
  f = fillet(edges(near: [10, 5, 6]), 1)
}"#,
    );
    let r = run_json(&dir, &["check", "corner.part"], 1);
    let err = &r["errors"][0];
    assert!(err["message"].as_str().unwrap().contains("ambiguous edge"));
    let nearest = err["nearest"].as_array().unwrap();
    assert!(nearest.len() >= 3);
    for cand in &nearest[..3] {
        assert!(cand["distance_mm"].as_f64().unwrap() < 1e-6);
    }

    // Circular edge miss reports curve_kind = "circle" and radius_mm.
    dir.write(
        "cyl.part",
        r#"partdown 2
part "CylMiss" {
  sketch s on xy { a = circle(d: 10) }
  body = extrude(s, 8)
  f = fillet(edges(near: [5, 0, 7.5]), 1)
}"#,
    );
    let r = run_json(&dir, &["check", "cyl.part"], 1);
    let first = &r["errors"][0]["nearest"][0];
    assert_eq!(first["kind"], "edge");
    assert_eq!(first["curve_kind"], "circle");
    assert!((first["radius_mm"].as_f64().unwrap() - 5.0).abs() < 1e-6);
    assert!((first["distance_mm"].as_f64().unwrap() - 0.5).abs() < 1e-6);
}

#[test]
fn missed_face_selector_reports_nearest_interior_sample_that_succeeds() {
    let dir = TempDir::new("nearest-faces");
    dir.write(
        "miss_face.part",
        r#"partdown 2
part "FaceMiss" {
  sketch s on xy { a = rect(20, 10) }
  body = extrude(s, 6)
  sh = shell(open: body.near([0, 0, 6.8]), wall: 1)
}"#,
    );
    let r = run_json(&dir, &["check", "miss_face.part"], 1);
    let err = &r["errors"][0];
    assert_eq!(err["code"], "E_MODEL");
    assert!(err["hint"].as_str().is_some());
    let nearest = err["nearest"].as_array().expect("nearest faces array");
    assert!(!nearest.is_empty());
    let first = &nearest[0];
    assert_eq!(first["kind"], "face");
    assert_eq!(first["surface_kind"], "plane");
    assert!((first["distance_mm"].as_f64().unwrap() - 0.8).abs() < 1e-5);
    let pt = first["sample_point_mm"].as_array().unwrap();
    let (x, y, z) = (
        pt[0].as_f64().unwrap(),
        pt[1].as_f64().unwrap(),
        pt[2].as_f64().unwrap(),
    );
    assert!(
        (z - 6.0).abs() < 1e-5,
        "expected top face sample, got {pt:?}"
    );

    // Plugging the reported sample_point_mm directly back into `.near(...)` compiles cleanly.
    dir.write(
        "fixed_face.part",
        format!(
            r#"partdown 2
part "FaceFixed" {{
  sketch s on xy {{ a = rect(20, 10) }}
  body = extrude(s, 6)
  sh = shell(open: body.near([{x}, {y}, {z}]), wall: 1)
}}"#
        ),
    );
    let ok = run_json(&dir, &["check", "fixed_face.part"], 0);
    assert_eq!(ok["ok"], true);
}

#[test]
fn inspect_edges_filters_analytic_filleted_and_spline_models() {
    let dir = TempDir::new("inspect-edges");
    dir.write(
        "box.part",
        r#"partdown 2
part "Box" {
  sketch s on xy { a = rect(20, 10) }
  body = extrude(s, 6)
}"#,
    );

    // Default inspect stays backward-compatible (omits `edges`), while exposing `total_edges`.
    let default_rep = run_json(&dir, &["inspect", "box.part"], 0);
    assert_eq!(default_rep["total_edges"], 12);
    assert!(default_rep.get("edges").is_none());

    // `--edges` returns all 12 sharp line edges of the box.
    let all_edges = run_json(&dir, &["inspect", "box.part", "--edges"], 0);
    let edges = all_edges["edges"].as_array().unwrap();
    assert_eq!(edges.len(), 12);
    assert!(all_edges.get("planes").is_none());
    for e in edges {
        assert_eq!(e["curve_kind"], "line");
        assert_eq!(e["sharp"], true);
        assert!((e["dihedral_deg"].as_f64().unwrap() - 90.0).abs() < 1e-4);
        assert_eq!(e["adjacent_face_ids"].as_array().unwrap().len(), 2);
        assert_eq!(e["adjacent_normals"].as_array().unwrap().len(), 2);
    }

    // Spatial `--near` + `--radius` narrows to the single target edge, on both `.part` and `.step`.
    let near_part = run_json(
        &dir,
        &[
            "inspect", "box.part", "--edges", "--near", "10,0,6", "--radius", "0.5",
        ],
        0,
    );
    let near_edges = near_part["edges"].as_array().unwrap();
    assert_eq!(near_edges.len(), 1);
    assert!((near_edges[0]["length_mm"].as_f64().unwrap() - 10.0).abs() < 1e-6);

    run_json(&dir, &["build", "box.part", "-o", "box.step"], 0);
    let near_step = run_json(
        &dir,
        &[
            "inspect", "box.step", "--edges", "--near", "10,0,6", "--radius", "0.5",
        ],
        0,
    );
    assert_eq!(near_step["edges"].as_array().unwrap().len(), 1);

    // Filleted box has both smooth tangent edges (`sharp: false`) and circular arc edges.
    dir.write(
        "fillet.part",
        r#"partdown 2
part "Filleted" {
  sketch s on xy { a = rect(20, 10) }
  body = extrude(s, 6)
  f = fillet(edges(near: [10, 0, 6]), 2)
}"#,
    );
    let filleted = run_json(&dir, &["inspect", "fillet.part", "--edges"], 0);
    let f_edges = filleted["edges"].as_array().unwrap();
    assert!(
        f_edges
            .iter()
            .any(|e| e["sharp"] == false && e["dihedral_deg"].as_f64().unwrap() < 1.0)
    );
    assert!(f_edges.iter().any(|e| {
        e["curve_kind"] == "circle" && (e["radius_mm"].as_f64().unwrap() - 2.0).abs() < 1e-5
    }));

    // Spline extrusion reports bspline/nurbs edges with finite positive arc length.
    dir.write(
        "spline.part",
        r#"partdown 2
part "Spline" {
  sketch s on xy {
    p = path([0, 0], spline([[10, 4], [20, -2], [30, 0]]), line([30, 10]), line([0, 10]))
  }
  body = extrude(s, 5)
}"#,
    );
    let spl = run_json(&dir, &["inspect", "spline.part", "--edges"], 0);
    let spl_edges = spl["edges"].as_array().unwrap();
    assert!(spl_edges.iter().any(|e| {
        matches!(e["curve_kind"].as_str(), Some("bspline" | "nurbs"))
            && e["length_mm"].as_f64().unwrap() > 30.0
    }));

    // Human mode prints an Edges section.
    let (code, stdout, stderr) = run_cli(&dir, &["inspect", "box.part", "--edges"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("Edges (12)"), "stdout={stdout}");
}

#[test]
fn docs_subcommand_and_syntax_hints() {
    let dir = TempDir::new("docs-and-hints");

    // List topics in JSON and human mode.
    let list = run_json(&dir, &["docs"], 0);
    assert_eq!(list["ok"], true);
    assert_eq!(list["command"], "docs");
    let topics = list["topics"].as_array().unwrap();
    assert!(topics.len() >= 15);
    assert!(topics.iter().any(|t| t["topic"] == "fillet"));
    assert!(topics.iter().any(|t| t["topic"] == "edges"));

    let (code, stdout, stderr) = run_cli(&dir, &["docs", "fillet"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("fillet(edges("), "stdout={stdout}");

    let topic_json = run_json(&dir, &["docs", "edges"], 0);
    assert_eq!(topic_json["topic"], "edges");
    assert!(topic_json["syntax"].as_str().unwrap().contains("near:"));

    let bad = run_json(&dir, &["docs", "nonexistent_topic"], 2);
    assert_eq!(bad["ok"], false);
    assert_eq!(bad["errors"][0]["code"], "E_USAGE");

    // Syntax error gets an inline canonical hint.
    dir.write(
        "bad_syntax.part",
        "partdown 2\npart \"Bad\" {\n  x = wobble(1)\n}",
    );
    let syn = run_json(&dir, &["check", "bad_syntax.part"], 1);
    assert_eq!(syn["errors"][0]["code"], "E_SYNTAX");
    assert!(syn["errors"][0]["hint"].as_str().is_some());
}

#[test]
fn computed_physical_mass_from_material_density_and_declared_mass() {
    let dir = TempDir::new("mass");
    // 10 x 10 x 10 mm = 1000 mm^3 = 1 cm^3; 2.7 g/cm3 -> 2.7 g, 2700 kg/m3.
    dir.write(
        "alu.part",
        r#"partdown 2
part "AluCube" {
  material "6061-T6" (density: 2.7 g/cm3)
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 10)
}"#,
    );

    let expected_lb = 2.7 / 453.592_37;
    for args in [
        vec!["info", "alu.part"],
        vec!["check", "alu.part"],
        vec!["build", "alu.part", "-o", "alu.step"],
    ] {
        let r = run_json(&dir, &args, 0);
        assert!((r["density_kg_m3"].as_f64().unwrap() - 2700.0).abs() < 1e-9);
        assert!((r["mass_g"].as_f64().unwrap() - 2.7).abs() < 1e-6);
        assert!((r["mass_lb"].as_f64().unwrap() - expected_lb).abs() < 1e-9);
    }

    // Human `info` and `check` show mass.
    let (code, info_out, _) = run_cli(&dir, &["info", "alu.part"]);
    assert_eq!(code, 0);
    assert!(info_out.contains("2.700 g"), "info={info_out}");
    let (code, check_out, _) = run_cli(&dir, &["check", "alu.part"]);
    assert_eq!(code, 0);
    assert!(check_out.contains("2.700 g"), "check={check_out}");

    // kg/m3 input unit.
    dir.write(
        "steel.part",
        r#"partdown 2
part "SteelCube" {
  material "1018" (density: 7850 kg/m3)
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 10)
}"#,
    );
    let steel = run_json(&dir, &["info", "steel.part"], 0);
    assert!((steel["density_kg_m3"].as_f64().unwrap() - 7850.0).abs() < 1e-9);
    assert!((steel["mass_g"].as_f64().unwrap() - 7.85).abs() < 1e-6);

    // No material density -> fields omitted for backward compatibility.
    dir.write(
        "plain.part",
        r#"partdown 2
part "Plain" {
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 10)
}"#,
    );
    let plain = run_json(&dir, &["info", "plain.part"], 0);
    assert!(plain.get("mass_g").is_none());
    assert!(plain.get("mass_lb").is_none());
    assert!(plain.get("density_kg_m3").is_none());

    // Declared `mass 42 g` without material density reports mass_g and mass_lb, omitting density_kg_m3.
    dir.write(
        "declared_mass.part",
        r#"partdown 2
part "DeclaredMass" {
  mass 42 g
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 10)
}"#,
    );
    let dm = run_json(&dir, &["info", "declared_mass.part"], 0);
    assert!(dm.get("density_kg_m3").is_none());
    assert!((dm["mass_g"].as_f64().unwrap() - 42.0).abs() < 1e-9);
    assert!((dm["mass_lb"].as_f64().unwrap() - 42.0 / 453.592_37).abs() < 1e-9);
}

#[test]
fn compact_json_mode_shrinks_payloads_and_requires_json() {
    let dir = TempDir::new("compact-json");
    dir.write(
        "plate.part",
        r#"partdown 2
part "Plate" {
  material "6061-T6" (density: 2.7 g/cm3)
  param w: length = 30 in 20..50 "Plate width"
  sketch s on xy { a = rect(w, 20) }
  body = extrude(s, 8)
  holes = hole(body.top, at: [[-8, 0], [8, 0]], d: 4)
  check size.x <= 60
}"#,
    );
    dir.write(
        "plate_b.part",
        r#"partdown 2
part "Plate" {
  sketch s on xy { a = rect(34, 20) }
  body = extrude(s, 8)
  holes = hole(body.top, at: [[-8, 0], [8, 0]], d: 4)
}"#,
    );

    // `--compact` without `--json` is an E_USAGE error (exit 2).
    let (code, _out, err) = run_cli(&dir, &["check", "plate.part", "--compact"]);
    assert_eq!(code, 2);
    assert!(err.contains("--compact requires --json"), "stderr={err}");

    let compare = |base_args: &[&str]| -> (Value, Value) {
        let (c1, full_s, e1) = {
            let mut a = base_args.to_vec();
            a.push("--json");
            run_cli(&dir, &a)
        };
        assert_eq!(c1, 0, "full failed for {base_args:?}: {e1}");
        let (c2, comp_s, e2) = {
            let mut a = base_args.to_vec();
            a.push("--json");
            a.push("--compact");
            run_cli(&dir, &a)
        };
        assert_eq!(c2, 0, "compact failed for {base_args:?}: {e2}");
        assert!(
            comp_s.len() < full_s.len(),
            "expected compact ({}) < full ({}) for {base_args:?}",
            comp_s.len(),
            full_s.len()
        );
        (
            serde_json::from_str(&full_s).unwrap(),
            serde_json::from_str(&comp_s).unwrap(),
        )
    };

    let (_full, comp) = compare(&["check", "plate.part", "--audit"]);
    assert_eq!(comp["ok"], true);
    assert!(comp["mass_g"].as_f64().unwrap() > 0.0);
    assert_eq!(comp["topology"]["genus"], 2);
    assert!(comp["topology"].get("per_solid").is_none());

    let (_full, comp) = compare(&["info", "plate.part"]);
    assert_eq!(comp["name"], "Plate");
    assert!(comp["mass_g"].as_f64().unwrap() > 0.0);
    assert!(comp.get("centroid_mm").is_none());

    let (_full, comp) = compare(&["build", "plate.part", "-o", "plate.step", "--force"]);
    assert_eq!(comp["ok"], true);
    assert!(comp["mass_g"].as_f64().unwrap() > 0.0);

    let (_full, comp) = compare(&["audit", "plate.part"]);
    assert_eq!(comp["ok"], true);
    assert!(comp.get("warning_count").is_some());

    let (_full, comp) = compare(&["inspect", "plate.part", "--edges"]);
    assert_eq!(comp["ok"], true);
    assert!(!comp["edges"].as_array().unwrap().is_empty());
    assert!(comp["edges"][0].get("adjacent_normals").is_none());

    let (_full, comp) = compare(&["diff", "plate.part", "plate_b.part"]);
    assert_eq!(comp["ok"], true);
    assert_eq!(comp["unchanged"], false);
    assert!(comp.get("added_surface_count").is_some());

    #[cfg(feature = "survey")]
    {
        let (_full, comp) = compare(&["survey", "plate.part"]);
        assert_eq!(comp["ok"], true);
        assert_eq!(comp["hole_summary"]["through_count"], 2);
    }

    // Failing check + `--json --compact` preserves `ok: false`, `error_count`, and failing check.
    dir.write(
        "fail_check.part",
        r#"partdown 2
part "TooWide" {
  sketch s on xy { a = rect(100, 20) }
  body = extrude(s, 8)
  check size.x <= 50
}"#,
    );
    let fail = run_json(&dir, &["check", "fail_check.part", "--compact"], 1);
    assert_eq!(fail["ok"], false);
    assert_eq!(fail["error_count"], 1);
    assert_eq!(fail["checks"][0]["passed"], false);

    // `info --json --compact` on `.step` and `diff --json --compact` on identical files.
    let step_info = run_json(&dir, &["info", "plate.step", "--compact"], 0);
    assert_eq!(step_info["name"], "plate");
    assert!(step_info.get("mass_g").is_none());
    let same_diff = run_json(&dir, &["diff", "plate.part", "plate.part", "--compact"], 0);
    assert_eq!(same_diff["ok"], true);
    assert_eq!(same_diff["unchanged"], true);
}

#[test]
fn annular_hole_and_boundary_face_misses_return_strictly_interior_samples() {
    let dir = TempDir::new("annular-and-edge-face");
    // Washer with center hole: querying inside the hole at [0, 0, 6] must return a strictly
    // interior point on the annular top face (not the centroid inside the hole!).
    dir.write(
        "washer_miss.part",
        r#"partdown 2
part "Washer" {
  sketch s on xy { a = rect(20, 20) - circle(d: 10) }
  body = extrude(s, 6)
  sh = shell(open: body.near([0, 0, 6]), wall: 1)
}"#,
    );
    let r = run_json(&dir, &["check", "washer_miss.part"], 1);
    let nearest = r["errors"][0]["nearest"].as_array().expect("nearest faces");
    assert!(!nearest.is_empty());
    let first = &nearest[0];
    assert_eq!(first["kind"], "face");
    // Distance from [0, 0, 6] to the inner circle rim of radius 5 is 5.0 mm (not 0.0!).
    assert!(
        (first["distance_mm"].as_f64().unwrap() - 5.0).abs() < 1e-4,
        "unexpected distance: {first}"
    );
    let pt = first["sample_point_mm"].as_array().unwrap();
    let (x, y, z) = (
        pt[0].as_f64().unwrap(),
        pt[1].as_f64().unwrap(),
        pt[2].as_f64().unwrap(),
    );
    // Plugging the returned sample_point_mm back into `.near(...)` succeeds cleanly.
    dir.write(
        "washer_fixed.part",
        format!(
            r#"partdown 2
part "Washer" {{
  sketch s on xy {{ a = rect(20, 20) - circle(d: 10) }}
  body = extrude(s, 6)
  sh = shell(open: body.near([{x}, {y}, {z}]), wall: 1)
}}"#
        ),
    );
    let ok = run_json(&dir, &["check", "washer_fixed.part"], 0);
    assert_eq!(ok["ok"], true);

    // Witness directly on a boundary edge of a box reports nearest interior face sample.
    dir.write(
        "on_edge_face.part",
        r#"partdown 2
part "EdgeFace" {
  sketch s on xy { a = rect(20, 10) }
  body = extrude(s, 6)
  frame f = place(body.near([10, 0, 6]), at: [0, 0])
}"#,
    );
    let r = run_json(&dir, &["check", "on_edge_face.part"], 1);
    let err = &r["errors"][0];
    assert!(err["hint"].as_str().is_some());
    let first = &err["nearest"][0];
    assert_eq!(first["kind"], "face");
    let pt = first["sample_point_mm"].as_array().unwrap();
    let (fx, fy, fz) = (
        pt[0].as_f64().unwrap(),
        pt[1].as_f64().unwrap(),
        pt[2].as_f64().unwrap(),
    );
    dir.write(
        "on_edge_face_fixed.part",
        format!(
            r#"partdown 2
part "EdgeFace" {{
  sketch s on xy {{ a = rect(20, 10) }}
  body = extrude(s, 6)
  frame f = place(body.near([{fx}, {fy}, {fz}]), at: [0, 0])
}}"#
        ),
    );
    let ok = run_json(&dir, &["check", "on_edge_face_fixed.part"], 0);
    assert_eq!(ok["ok"], true);
}

#[test]
fn inspect_edges_cylinder_seam_exclusion_and_radius_edge_cases() {
    let dir = TempDir::new("cyl-edges");
    dir.write(
        "cyl.part",
        r#"partdown 2
part "Cyl" {
  sketch s on xy { a = circle(d: 10) }
  body = extrude(s, 8)
}"#,
    );
    // Cylinder has exactly 2 physical edges (top & bottom circles); UV seam is excluded.
    let rep = run_json(&dir, &["inspect", "cyl.part", "--edges"], 0);
    assert_eq!(rep["total_edges"], 2);
    let edges = rep["edges"].as_array().unwrap();
    assert_eq!(edges.len(), 2);
    for e in edges {
        assert_eq!(e["curve_kind"], "circle");
        assert!((e["radius_mm"].as_f64().unwrap() - 5.0).abs() < 1e-6);
        assert!((e["length_mm"].as_f64().unwrap() - std::f64::consts::TAU * 5.0).abs() < 1e-5);
        let s = e["start_mm"].as_array().unwrap();
        let en = e["end_mm"].as_array().unwrap();
        for k in 0..3 {
            assert!(
                (s[k].as_f64().unwrap() - en[k].as_f64().unwrap()).abs() < 1e-12,
                "start={s:?} end={en:?}"
            );
        }
    }

    // `--radius 0` exact point on top circle matches 1 edge; far point matches 0.
    let exact = run_json(
        &dir,
        &[
            "inspect", "cyl.part", "--edges", "--near", "5,0,8", "--radius", "0",
        ],
        0,
    );
    assert_eq!(exact["edges"].as_array().unwrap().len(), 1);
    let none = run_json(
        &dir,
        &[
            "inspect",
            "cyl.part",
            "--edges",
            "--near",
            "100,100,100",
            "--radius",
            "1",
        ],
        0,
    );
    assert_eq!(none["edges"].as_array().unwrap().len(), 0);

    // Negative `--radius` exits 2 (E_USAGE).
    let neg = run_json(
        &dir,
        &[
            "inspect", "cyl.part", "--edges", "--near", "5,0,8", "--radius", "-1",
        ],
        2,
    );
    assert_eq!(neg["errors"][0]["code"], "E_USAGE");
}

#[test]
fn diagnostic_hints_for_unknown_param_removed_material_and_docs_cli_edges() {
    let dir = TempDir::new("hints-and-docs-edges");
    dir.write(
        "box.part",
        r#"partdown 2
part "Box" {
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 5)
}"#,
    );
    // `--set unknown=1` emits hint about declaring `param`.
    let unk = run_json(&dir, &["check", "box.part", "--set", "unknown=1"], 1);
    assert!(
        unk["errors"][0]["hint"]
            .as_str()
            .is_some_and(|h| h.contains("param")),
        "missing param hint: {unk}"
    );

    // Complete material removal emits direction/placement hint.
    dir.write(
        "wipe.part",
        r#"partdown 2
part "Wipe" {
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 5)
  sketch c on xy { b = rect(20, 20) }
  gone = cut(c)
}"#,
    );
    let wipe = run_json(&dir, &["check", "wipe.part"], 1);
    assert!(
        wipe["errors"][0]["hint"]
            .as_str()
            .is_some_and(|h| h.contains("sketch plane placement")),
        "missing removed-all-material hint: {wipe}"
    );

    // Syntax error mentioning `fillet` gets syntax hint, not geometric radius hint.
    dir.write(
        "syn_fillet.part",
        "partdown 2\npart \"Bad\" {\n  sketch s on xy { a = rect(10, 10) }\n  b = extrude(s, 5)\n  f = fillet(edges(b.top)\n}",
    );
    let sf = run_json(&dir, &["check", "syn_fillet.part"], 1);
    assert_eq!(sf["errors"][0]["code"], "E_SYNTAX");
    assert!(
        sf["errors"][0]["hint"]
            .as_str()
            .is_some_and(|h| h.contains("partup docs")),
        "expected syntax hint, got: {sf}"
    );

    // `partup docs --help` exits 0; unknown flag and extra arg exit 2.
    let (code, stdout, stderr) = run_cli(&dir, &["docs", "--help"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("Usage: partup docs"), "stdout={stdout}");
    let (code, _, _) = run_cli(&dir, &["docs", "--bogus"]);
    assert_eq!(code, 2);
    let (code, _, _) = run_cli(&dir, &["docs", "fillet", "extra"]);
    assert_eq!(code, 2);

    // `g/mm3` density unit & `mass ... kg` declared mass.
    dir.write(
        "g_mm3.part",
        r#"partdown 2
part "Gmm3" {
  material "Brass" (density: 0.0085 g/mm3)
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 10)
}"#,
    );
    let gmm = run_json(&dir, &["info", "g_mm3.part"], 0);
    assert!((gmm["density_kg_m3"].as_f64().unwrap() - 8500.0).abs() < 1e-6);
    assert!((gmm["mass_g"].as_f64().unwrap() - 8.5).abs() < 1e-6);

    dir.write(
        "mass_kg.part",
        r#"partdown 2
part "MassKg" {
  mass 0.5 kg
  sketch s on xy { a = rect(10, 10) }
  body = extrude(s, 10)
}"#,
    );
    let mkg = run_json(&dir, &["info", "mass_kg.part"], 0);
    assert!(mkg.get("density_kg_m3").is_none());
    assert!((mkg["mass_g"].as_f64().unwrap() - 500.0).abs() < 1e-6);
}
