mod common;

use serde_json::Value;
use std::path::Path;
use std::process::Command;

struct CliDir(common::TempDir);

impl CliDir {
    fn new(tag: &str) -> Self {
        Self(common::TempDir::new(tag))
    }

    fn path(&self) -> &Path {
        self.0.path()
    }

    fn write(&self, name: &str, body: impl AsRef<[u8]>) -> std::path::PathBuf {
        self.0.write(name, body)
    }

    fn run_json(&self, args: &[&str], expected_code: i32) -> Value {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_partup"));
        cmd.current_dir(self.path()).args(args).arg("--json");
        let out = cmd.output().unwrap();
        assert_eq!(
            out.status.code(),
            Some(expected_code),
            "args={args:?}\nstdout={}\nstderr={}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        serde_json::from_slice(&out.stdout).unwrap_or_else(|e| {
            panic!(
                "invalid json for {args:?}: {e}\nstdout={}",
                String::from_utf8_lossy(&out.stdout)
            )
        })
    }
}

fn export_box_step(w: f64, d: f64, h: f64) -> String {
    let src = format!(
        r#"partdown 2
part "Box" {{
  sketch s on xy {{ p = rect({w}, {d}) }}
  b = extrude(s, {h})
}}"#
    );
    partup::compile(&partup::parse(&src).unwrap(), &Default::default())
        .unwrap()
        .export_step()
        .unwrap()
}

/// Replace the first matching `VERTEX_POINT` coordinate by adding `dx` to its X value.
fn perturb_first_vertex_x(step_text: &str, dx: f64) -> String {
    // Find the first VERTEX_POINT('', #N) entity reference, then shift that CARTESIAN_POINT's X.
    let mut target_cp: Option<String> = None;
    for line in step_text.lines() {
        if let Some(pos) = line.find("VERTEX_POINT(")
            && let Some(hash) = line[pos..].find('#')
        {
            let rest = &line[pos + hash..];
            let end = rest.find([')', ',', ' ']).unwrap_or(rest.len());
            target_cp = Some(rest[..end].to_owned());
            break;
        }
    }
    let cp_id = target_cp.expect("expected VERTEX_POINT in STEP");
    let prefix = format!("{cp_id}=");
    let mut out = String::with_capacity(step_text.len() + 32);
    let mut replaced = false;
    for line in step_text.lines() {
        if !replaced && line.trim_start().starts_with(&prefix) && line.contains("CARTESIAN_POINT") {
            // Format: #N=CARTESIAN_POINT('',(x,y,z));
            let open = line
                .find("((")
                .map(|i| i + 2)
                .or_else(|| {
                    let first = line.find('(')?;
                    let second = line[first + 1..].find('(')?;
                    Some(first + 1 + second + 1)
                })
                .expect("cartesian point coords");
            let close = line[open..].find(')').expect("closing paren") + open;
            let coords: Vec<f64> = line[open..close]
                .split(',')
                .map(|s| s.trim().parse::<f64>().unwrap())
                .collect();
            assert_eq!(coords.len(), 3);
            let shifted = format!(
                "{}{:.9},{:.9},{:.9}{}",
                &line[..open],
                coords[0] + dx,
                coords[1],
                coords[2],
                &line[close..]
            );
            out.push_str(&shifted);
            out.push('\n');
            replaced = true;
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    assert!(replaced, "failed to perturb {cp_id}");
    out
}

/// Drop the last face reference from the first `CLOSED_SHELL` in a STEP file.
fn drop_one_face_from_closed_shell(step_text: &str) -> String {
    let mut out = String::with_capacity(step_text.len());
    let mut dropped = false;
    for line in step_text.lines() {
        if !dropped && line.contains("CLOSED_SHELL(") {
            let start = line.find("(#").expect("face list start");
            let end = line[start..].find(')').expect("face list end") + start;
            let items: Vec<&str> = line[start + 1..end].split(',').collect();
            assert!(items.len() >= 6);
            let kept = items[..items.len() - 1].join(",");
            out.push_str(&line[..start + 1]);
            out.push_str(&kept);
            out.push_str(&line[end..]);
            out.push('\n');
            dropped = true;
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    assert!(dropped, "expected CLOSED_SHELL");
    out
}

/// Build an unsewn STEP file consisting of 6 independent planar ADVANCED_FACEs
/// of a 20 x 10 x 6 box, with each face owning its own vertices/edges and
/// the top face shifted upward by `gap_z` mm (within sewing tolerance).
fn unsewn_box_step(gap_z: f64) -> String {
    let x0 = -10.0;
    let x1 = 10.0;
    let y0 = -5.0;
    let y1 = 5.0;
    let z0 = 0.0;
    let z1 = 6.0;
    type QuadFace = ([f64; 3], [f64; 3], [[f64; 3]; 4]);
    // 6 quads with outward normals:
    let faces: &[QuadFace] = &[
        // bottom -Z
        (
            [0., 0., -1.],
            [1., 0., 0.],
            [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]],
        ),
        // top +Z (shifted by gap_z to leave an open boundary seam)
        (
            [0., 0., 1.],
            [1., 0., 0.],
            [
                [x0, y0, z1 + gap_z],
                [x1, y0, z1 + gap_z],
                [x1, y1, z1 + gap_z],
                [x0, y1, z1 + gap_z],
            ],
        ),
        // front -Y
        (
            [0., -1., 0.],
            [1., 0., 0.],
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        ),
        // back +Y
        (
            [0., 1., 0.],
            [-1., 0., 0.],
            [[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
        ),
        // left -X
        (
            [-1., 0., 0.],
            [0., -1., 0.],
            [[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
        ),
        // right +X
        (
            [1., 0., 0.],
            [0., 1., 0.],
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
        ),
    ];

    let mut id = 100usize;
    let mut next = || {
        let cur = id;
        id += 1;
        cur
    };
    let mut body = String::new();
    let mut face_ids = Vec::new();

    for &(n, rx, pts) in faces {
        let p_origin = next();
        let d_z = next();
        let d_x = next();
        let ax = next();
        let pl = next();
        body.push_str(&format!(
            "#{p_origin}=CARTESIAN_POINT('',({:.6},{:.6},{:.6}));\n",
            pts[0][0], pts[0][1], pts[0][2]
        ));
        body.push_str(&format!(
            "#{d_z}=DIRECTION('',({:.6},{:.6},{:.6}));\n",
            n[0], n[1], n[2]
        ));
        body.push_str(&format!(
            "#{d_x}=DIRECTION('',({:.6},{:.6},{:.6}));\n",
            rx[0], rx[1], rx[2]
        ));
        body.push_str(&format!(
            "#{ax}=AXIS2_PLACEMENT_3D('',#{p_origin},#{d_z},#{d_x});\n"
        ));
        body.push_str(&format!("#{pl}=PLANE('',#{ax});\n"));

        let mut v_ids = Vec::new();
        for p in pts {
            let cp = next();
            let vp = next();
            body.push_str(&format!(
                "#{cp}=CARTESIAN_POINT('',({:.6},{:.6},{:.6}));\n",
                p[0], p[1], p[2]
            ));
            body.push_str(&format!("#{vp}=VERTEX_POINT('',#{cp});\n"));
            v_ids.push((cp, vp));
        }

        let mut oe_ids = Vec::new();
        for i in 0..4 {
            let j = (i + 1) % 4;
            let a = pts[i];
            let b = pts[j];
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let dz = b[2] - a[2];
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            let dir = next();
            let vec = next();
            let line = next();
            let ec = next();
            let oe = next();
            body.push_str(&format!(
                "#{dir}=DIRECTION('',({:.9},{:.9},{:.9}));\n",
                dx / len,
                dy / len,
                dz / len
            ));
            body.push_str(&format!("#{vec}=VECTOR('',#{dir},1.0);\n"));
            body.push_str(&format!("#{line}=LINE('',#{},#{vec});\n", v_ids[i].0));
            body.push_str(&format!(
                "#{ec}=EDGE_CURVE('',#{},#{},#{line},.T.);\n",
                v_ids[i].1, v_ids[j].1
            ));
            body.push_str(&format!("#{oe}=ORIENTED_EDGE('',*,*,#{ec},.T.);\n"));
            oe_ids.push(oe);
        }
        let el = next();
        let fb = next();
        let af = next();
        body.push_str(&format!(
            "#{el}=EDGE_LOOP('',(#{},#{},#{},#{}));\n",
            oe_ids[0], oe_ids[1], oe_ids[2], oe_ids[3]
        ));
        body.push_str(&format!("#{fb}=FACE_OUTER_BOUND('',#{el},.T.);\n"));
        body.push_str(&format!("#{af}=ADVANCED_FACE('',(#{fb}),#{pl},.T.);\n"));
        face_ids.push(af);
    }

    let flist: String = face_ids
        .iter()
        .map(|f| format!("#{f}"))
        .collect::<Vec<_>>()
        .join(",");
    format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Unsewn box'),'2;1');
FILE_NAME('unsewn.step','2026-01-01T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));
ENDSEC;
DATA;
#1=APPLICATION_CONTEXT('automotive design');
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);
#3=PRODUCT_CONTEXT('',#1,'mechanical');
#4=PRODUCT('unsewn','unsewn','',(#3));
#5=PRODUCT_DEFINITION_FORMATION('','',#4);
#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#7=PRODUCT_DEFINITION('design','',#5,#6);
#8=PRODUCT_DEFINITION_SHAPE('','',#7);
#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#11=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#12=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#9,'distance_accuracy_value','');
#13=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12))GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11))REPRESENTATION_CONTEXT('Context3D',''));
#14=CARTESIAN_POINT('',(0.,0.,0.));
#15=DIRECTION('',(0.,0.,1.));
#16=DIRECTION('',(1.,0.,0.));
#17=AXIS2_PLACEMENT_3D('',#14,#15,#16);
{body}#20=OPEN_SHELL('',({flist}));
#21=SHELL_BASED_SURFACE_MODEL('',(#20));
#22=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('unsewn',(#21,#17),#13);
#23=SHAPE_DEFINITION_REPRESENTATION(#8,#22);
ENDSEC;
END-ISO-10303-21;
"#
    )
}

#[test]
fn large_step_import_is_unlimited_by_default_and_honors_max_import_bytes() {
    let d = CliDir::new("large_step_import");
    let base_step = export_box_step(20.0, 10.0, 6.0);
    // Pad the valid STEP file with ISO 10303-21 comments to > 16 MiB (17.2 MiB).
    let pad_line = "/* 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef */\n";
    let target_bytes = 17_200_000usize;
    let mut big = String::with_capacity(target_bytes + base_step.len() + 128);
    let data_marker = "DATA;\n";
    let pos = base_step.find(data_marker).unwrap() + data_marker.len();
    big.push_str(&base_step[..pos]);
    while big.len() < target_bytes {
        big.push_str(pad_line);
    }
    big.push_str(&base_step[pos..]);
    assert!(big.len() > 16_777_216);

    d.write("big.step", &big);
    d.write(
        "wrap.part",
        r#"partdown 2
part "BigWrap" {
  stock = import("big.step")
  sketch s on xy { p = circle(d: 4) }
  bore = cut(s)
}"#,
    );

    // 1. Unlimited by default: succeeds cleanly on > 16 MiB STEP import inside .part.
    let built = d.run_json(&["build", "wrap.part", "-o", "out.step", "--verify"], 0);
    assert_eq!(built["ok"], true);
    assert_eq!(built["valid_step"], true);
    let expected_vol = 20.0 * 10.0 * 6.0 - std::f64::consts::PI * 4.0 * 6.0;
    assert!((built["volume_mm3"].as_f64().unwrap() - expected_vol).abs() < 1e-3);

    // 2. Explicit --max-import-bytes rejects > 16 MiB sibling STEP and reports actual size & limit.
    let blocked = d.run_json(&["check", "wrap.part", "--max-import-bytes", "16777216"], 1);
    assert_eq!(blocked["ok"], false);
    let err_msg = blocked["errors"][0]["message"].as_str().unwrap();
    assert!(
        err_msg.contains(&big.len().to_string()) && err_msg.contains("16777216"),
        "expected actual size and limit in error: {err_msg}"
    );

    // 3. Explicit --max-import-bytes also guards direct .step CLI commands.
    let direct_blocked = d.run_json(&["audit", "big.step", "--max-import-bytes", "1048576"], 1);
    assert_eq!(direct_blocked["ok"], false);
    let direct_msg = direct_blocked["errors"][0]["message"].as_str().unwrap();
    assert!(
        direct_msg.contains(&big.len().to_string()) && direct_msg.contains("1048576"),
        "expected actual size and limit in direct STEP error: {direct_msg}"
    );
}

#[test]
fn direct_step_commands_surface_real_springrep_rejection_errors() {
    let d = CliDir::new("real_step_errors");
    let good = export_box_step(20.0, 10.0, 6.0);
    // Perturb a vertex by 5.0 mm (well past MAX_HEAL = 0.05 mm) so springrep rejects the solid.
    let bad = perturb_first_vertex_x(&good, 5.0);
    d.write("good.step", &good);
    d.write("bad.step", &bad);

    for args in [
        &["inspect", "bad.step"][..],
        &["render", "bad.step", "-o", "bad.png"][..],
        &["audit", "bad.step", "--strict"][..],
        &["diff", "bad.step", "good.step"][..],
    ] {
        let out = d.run_json(args, 1);
        assert_eq!(out["ok"], false);
        let msg = out["errors"][0]["message"].as_str().unwrap();
        assert!(
            !msg.contains("STEP file contains no readable faces"),
            "args={args:?} collapsed real springrep error into generic message: {msg}"
        );
        assert!(
            msg.contains("rejected"),
            "args={args:?} expected springrep rejection detail, got: {msg}"
        );
    }

    // `info` prints errors on stderr (not JSON), verify stderr carries the real error too.
    let info_out = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(d.path())
        .args(["info", "bad.step", "--json"])
        .output()
        .unwrap();
    assert_eq!(info_out.status.code(), Some(1));
    let stderr = String::from_utf8_lossy(&info_out.stderr);
    assert!(
        !stderr.contains("STEP file contains no readable faces") && stderr.contains("rejected"),
        "expected real springrep error in info stderr, got: {stderr}"
    );
}

#[test]
fn audit_strict_and_build_verify_on_clean_open_and_pinched_steps() {
    let d = CliDir::new("audit_verify");
    d.write(
        "clean.part",
        r#"partdown 2
part "CleanBlock" {
  sketch s on xy { p = rect(24, 16) }
  b = extrude(s, 10)
  f = fillet(edges(b.top, b.sides), 1.5)
}"#,
    );

    // 1. `build --verify` writes STEP, round-trips it, and reports valid_step: true.
    let built = d.run_json(&["build", "clean.part", "-o", "clean.step", "--verify"], 0);
    assert_eq!(built["ok"], true);
    assert_eq!(built["valid_step"], true);
    assert_eq!(built["audit"]["solid_valid"], true);
    assert_eq!(built["audit"]["passed"], true);

    // 2. Direct `audit clean.step --strict --json` passes cleanly.
    let aud_clean = d.run_json(&["audit", "clean.step", "--strict"], 0);
    assert_eq!(aud_clean["ok"], true);
    assert_eq!(aud_clean["solid_valid"], true);

    // 3. Open shell / missing face in CLOSED_SHELL fails `audit --strict` with real error.
    let box_step = export_box_step(20.0, 10.0, 6.0);
    let missing_face_step = drop_one_face_from_closed_shell(&box_step);
    d.write("missing_face.step", &missing_face_step);
    let aud_missing = d.run_json(&["audit", "missing_face.step", "--strict"], 1);
    assert_eq!(aud_missing["ok"], false);
    assert!(!aud_missing["errors"].as_array().unwrap().is_empty());

    // 4. Non-manifold pinched edge in a single solid (two cubes sharing edge x=10, y=10, z in [0,10]):
    //    `partup` union of externally touching boxes produces 1 solid with 2 shells sharing edge (10,10,0..10).
    d.write(
        "pinched.part",
        r#"partdown 2
part "Pinched" {
  sketch s1 on xy { p = rect(10, 10, center: [5, 5]) }
  a = extrude(s1, 10)
  sketch s2 on xy { q = rect(10, 10, center: [15, 15]) }
  b = extrude(s2, 10)
  u = union(a, b)
}"#,
    );
    let aud_pinched = d.run_json(&["audit", "pinched.part", "--strict"], 1);
    assert_eq!(aud_pinched["ok"], false);
    assert_eq!(aud_pinched["solid_valid"], false);
    let warnings = aud_pinched["warnings"].as_array().unwrap();
    let nm_edge = warnings
        .iter()
        .find(|w| w["code"] == "non_manifold_mesh_edges")
        .unwrap_or_else(|| panic!("expected non_manifold_mesh_edges, got: {warnings:?}"));
    let loc = nm_edge["location_mm"].as_array().unwrap();
    assert!((loc[0].as_f64().unwrap() - 10.0).abs() < 1e-4);
    assert!((loc[1].as_f64().unwrap() - 10.0).abs() < 1e-4);
    assert!(nm_edge["bbox_mm"].is_array());
    assert!(!nm_edge["faces"].as_array().unwrap().is_empty());
    assert!(
        warnings
            .iter()
            .any(|w| w["code"] == "non_manifold_mesh_vertices" && w["location_mm"].is_array()),
        "expected non_manifold_mesh_vertices with 3D location: {warnings:?}"
    );
}

#[test]
fn heal_cli_covers_clean_gapped_unsewn_and_unhealable_steps() {
    let d = CliDir::new("heal_cli");
    let clean_step = export_box_step(20.0, 10.0, 6.0);
    d.write("clean.step", &clean_step);

    // 1. Clean STEP input: clean: true, changed: false, max_displacement_mm == 0.0, same volume/bbox.
    let h1 = d.run_json(
        &["heal", "clean.step", "-o", "clean_out.step", "--strict"],
        0,
    );
    assert_eq!(h1["ok"], true);
    assert_eq!(h1["clean"], true);
    assert_eq!(h1["changed"], false);
    assert_eq!(h1["max_displacement_mm"].as_f64().unwrap(), 0.0);
    assert_eq!(h1["delta_volume_mm3"].as_f64().unwrap(), 0.0);
    assert_eq!(h1["delta_bbox_mm"], serde_json::json!([0.0, 0.0, 0.0]));
    assert!(h1["actions"].as_array().unwrap().is_empty());
    assert_eq!(h1["defects_after"]["fatal_count"], 0);

    // Overwrite protection: refuses to overwrite without --force, succeeds with --force.
    let no_force = d.run_json(&["heal", "clean.step", "-o", "clean_out.step"], 1);
    assert_eq!(no_force["ok"], false);
    let with_force = d.run_json(
        &[
            "heal",
            "clean.step",
            "-o",
            "clean_out.step",
            "--force",
            "--strict",
        ],
        0,
    );
    assert_eq!(with_force["ok"], true);

    // 2. STEP with small vertex gap (0.005 mm): Pass 1 heals it, defects_before -> empty defects_after.
    let gapped_step = perturb_first_vertex_x(&clean_step, 0.005);
    d.write("gapped.step", &gapped_step);
    let h2 = d.run_json(
        &["heal", "gapped.step", "-o", "gapped_out.step", "--strict"],
        0,
    );
    assert_eq!(h2["ok"], true);
    assert_eq!(h2["clean"], true);
    assert_eq!(h2["changed"], true);
    assert!(h2["defects_before"]["fatal_count"].as_u64().unwrap() >= 1);
    assert_eq!(h2["defects_after"]["fatal_count"], 0);
    let disp = h2["max_displacement_mm"].as_f64().unwrap();
    assert!(
        disp > 1e-4 && disp <= 0.05,
        "expected small positive healing displacement, got {disp}"
    );
    assert!(
        h2["actions"]
            .as_array()
            .unwrap()
            .iter()
            .any(|a| a == "step_heal"),
        "expected step_heal action: {:?}",
        h2["actions"]
    );

    // Tight --max-move (0.001 mm < 0.005 mm gap) refuses the move cleanly!
    let h2_tight = d.run_json(
        &[
            "heal",
            "gapped.step",
            "-o",
            "gapped_tight.step",
            "--max-move",
            "0.001",
            "--strict",
        ],
        1,
    );
    assert_eq!(h2_tight["ok"], false);

    // 3. Unsewn open-shell faces with 0.0005 mm boundary seam -> Pass 2 sews into valid closed solid!
    let unsewn = unsewn_box_step(0.0005);
    d.write("unsewn.step", &unsewn);
    let h3 = d.run_json(
        &[
            "heal",
            "unsewn.step",
            "-o",
            "sewn_out.step",
            "--tolerance",
            "0.001",
            "--strict",
        ],
        0,
    );
    assert_eq!(h3["ok"], true);
    assert_eq!(h3["clean"], true);
    assert_eq!(h3["changed"], true);
    assert_eq!(h3["metrics_after"]["solids"], 1);
    assert!(
        (h3["metrics_after"]["volume_mm3"].as_f64().unwrap() - 1200.0).abs() < 1.0,
        "unexpected sewn volume: {}",
        h3["metrics_after"]["volume_mm3"]
    );
    assert!(
        h3["actions"].as_array().unwrap().iter().any(|a| a == "sew"),
        "expected sew action: {:?}",
        h3["actions"]
    );
    assert_eq!(h3["defects_after"]["fatal_count"], 0);

    // 4. Unhealable deeply self-intersecting single-solid STEP:
    //    Take a 20x10x10 block with a 6x6 blind pocket of depth 4 mm (floor at z=6) and shift
    //    the pocket floor + its 4 vertices down to z=-2 so the pocket pierces 2 mm through the
    //    z=0 outer bottom face (0 mm edge/vertex gaps, deep 2 mm self-intersection).
    let pocket_src = r#"partdown 2
part "PocketBlock" {
  sketch s0 on xy { p = rect(20, 10) }
  b = extrude(s0, 10)
  sketch s1 on b.top { q = rect(6, 6) }
  p = cut(s1, depth: 4)
}"#;
    let pocket_step = partup::compile(&partup::parse(pocket_src).unwrap(), &Default::default())
        .unwrap()
        .export_step()
        .unwrap();
    let mut self_intersecting = String::with_capacity(pocket_step.len());
    let mut moved_pts = 0usize;
    for line in pocket_step.lines() {
        if line.contains("CARTESIAN_POINT(")
            && let Some(open) = line.find("((").map(|i| i + 2).or_else(|| {
                let first = line.find('(')?;
                let second = line[first + 1..].find('(')?;
                Some(first + 1 + second + 1)
            })
            && let Some(close_rel) = line[open..].find(')')
        {
            let close = open + close_rel;
            let coords: Vec<f64> = line[open..close]
                .split(',')
                .filter_map(|s| s.trim().parse::<f64>().ok())
                .collect();
            if coords.len() == 3 && (coords[2] - 6.0).abs() < 1e-6 {
                self_intersecting.push_str(&format!(
                    "{}{:.9},{:.9},-2.0{}\n",
                    &line[..open],
                    coords[0],
                    coords[1],
                    &line[close..]
                ));
                moved_pts += 1;
                continue;
            }
        }
        self_intersecting.push_str(line);
        self_intersecting.push('\n');
    }
    assert!(
        moved_pts >= 5,
        "expected pocket floor points moved, got {moved_pts}"
    );
    d.write("self_intersect.step", &self_intersecting);

    let h4 = d.run_json(
        &[
            "heal",
            "self_intersect.step",
            "-o",
            "self_intersect_healed.step",
            "--strict",
        ],
        1,
    );
    assert_eq!(h4["ok"], false);
    assert_eq!(h4["clean"], false);
    assert!(h4["delta_volume_mm3"].as_f64().unwrap().abs() < 1e-3);
    assert!(h4["defects_after"]["fatal_count"].as_u64().unwrap() >= 1);
    let after_defects = h4["defects_after"]["defects"].as_array().unwrap();
    let defect = after_defects
        .iter()
        .find(|x| x["kind"] == "self_intersection")
        .unwrap_or_else(|| {
            panic!("expected self_intersection in defects_after: {after_defects:?}")
        });
    assert!(defect["count"].as_u64().unwrap() >= 1);
    assert!(!defect["face_ids"].as_array().unwrap().is_empty());
    let loc = defect["location_mm"].as_array().unwrap();
    assert!(
        loc[0].as_f64().unwrap().abs() <= 3.1
            && loc[1].as_f64().unwrap().abs() <= 3.1
            && loc[2].as_f64().unwrap().abs() <= 0.1,
        "expected crossing location on z=0 pocket intersection ring, got {loc:?}"
    );
    assert!(defect["bbox_mm"].is_array());
}
