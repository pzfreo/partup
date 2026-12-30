mod common;
use common::TempDir;
use serde_json::Value;
use std::{fs, process::Command};

struct Dir(TempDir);
impl Dir {
    fn new(label: &str) -> Self {
        Self(TempDir::new(&format!("agent-{label}")))
    }
    fn write(&self, path: &str, s: &str) {
        self.0.write(path, s);
    }
    fn run(&self, args: &[&str], status: i32) -> Value {
        let out = Command::new(env!("CARGO_BIN_EXE_partup"))
            .current_dir(self.0.path())
            .args(args)
            .arg("--json")
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(status), "{out:?}");
        assert!(out.stderr.is_empty(), "{out:?}");
        serde_json::from_slice(&out.stdout).unwrap()
    }
}
const STOCK: &str = r#"partdown 2 part "Block" {
 sketch s on xy { a=rect(10,8) }
 b=extrude(s,6)
}"#;
#[test]
fn diagnostics_and_atomic_output() {
    let d = Dir::new("errors");
    d.write(
        "a.part",
        "partdown 2\npart \"Broken\" {\n  first = wobble(1)\n  second = wobble(2)\n}",
    );
    d.write("a.step", "keep");
    for cmd in ["check", "build"] {
        let r = d.run(
            &[cmd, "a.part", "--force"]
                .into_iter()
                .take(if cmd == "check" { 2 } else { 3 })
                .collect::<Vec<_>>(),
            1,
        );
        let errors = r["errors"].as_array().unwrap();
        assert_eq!(errors.len(), 2);
        assert_eq!(errors[0]["code"], "E_SYNTAX");
        assert_eq!(errors[0]["file"], "a.part");
        assert_eq!(errors[0]["line"], 3);
        assert_eq!(errors[0]["column"], 11);
        assert_eq!(errors[1]["line"], 4);
    }
    assert_eq!(
        d.run(&["build", "a.part"], 1)["errors"][0]["code"],
        "E_EXISTS"
    );
    assert_eq!(fs::read_to_string(d.0.join("a.step")).unwrap(), "keep");
    assert_eq!(fs::read_dir(d.0.path()).unwrap().count(), 2);
    assert_eq!(
        d.run(&["build", "a.part", "-o", "no/out.step"], 1)["errors"][0]["code"],
        "E_OUTPUT"
    );
    d.write("a.part", STOCK);
    assert_eq!(
        d.run(&["build", "a.part", "--force"], 0)["output"],
        "a.step"
    );
    assert!(
        fs::read_to_string(d.0.join("a.step"))
            .unwrap()
            .starts_with("ISO-10303-21")
    );
    d.run(&["build", "a.part", "--force", "-o", "a.part"], 1);
    assert_eq!(
        d.run(&["check", "a.part", "--force"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
}
#[test]
fn png_preview() {
    use std::io::Read;
    let d = Dir::new("render");
    d.write("block.part", STOCK);
    assert_eq!(d.run(&["render", "block.part"], 0)["ok"], true);
    let png = fs::read(d.0.join("block.png")).unwrap();
    assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
    let mut cursor = 8;
    let mut idat = Vec::new();
    let mut saw_ihdr = false;
    let mut saw_iend = false;
    while cursor + 12 <= png.len() {
        let len = u32::from_be_bytes(png[cursor..cursor + 4].try_into().unwrap()) as usize;
        let kind = &png[cursor + 4..cursor + 8];
        let payload_end = cursor
            .checked_add(8)
            .and_then(|s| s.checked_add(len))
            .unwrap();
        let chunk_end = payload_end.checked_add(4).unwrap();
        assert!(chunk_end <= png.len());
        let payload = &png[cursor + 8..payload_end];
        let crc = u32::from_be_bytes(png[payload_end..chunk_end].try_into().unwrap());
        assert_eq!(crc, crc32fast::hash(&png[cursor + 4..payload_end]));
        match kind {
            b"IHDR" => {
                assert_eq!(cursor, 8);
                assert!(!saw_ihdr);
                assert_eq!(len, 13);
                assert_eq!(u32::from_be_bytes(payload[0..4].try_into().unwrap()), 768);
                assert_eq!(u32::from_be_bytes(payload[4..8].try_into().unwrap()), 768);
                assert_eq!(&payload[8..13], &[8, 2, 0, 0, 0]);
                saw_ihdr = true;
            }
            b"IDAT" => idat.extend_from_slice(payload),
            b"IEND" => {
                assert_eq!(len, 0);
                saw_iend = true;
                cursor = chunk_end;
                break;
            }
            _ => {}
        }
        cursor = chunk_end;
    }
    assert!(saw_ihdr && saw_iend && cursor == png.len());
    let mut raw = vec![];
    flate2::read::ZlibDecoder::new(idat.as_slice())
        .read_to_end(&mut raw)
        .unwrap();
    assert_eq!(raw.len(), 768 * (768 * 3 + 1));
    assert_ne!(raw[1], raw[384 * (768 * 3 + 1) + 384 * 3 + 1]);
    assert_eq!(
        d.run(&["render", "block.part"], 1)["errors"][0]["code"],
        "E_EXISTS"
    );
}
#[test]
fn quoted_parts_and_step_attachment() {
    let d = Dir::new("imports");
    d.write("base.part", STOCK);
    d.write("die.part", &STOCK.replace("10,8", "2,4"));
    d.write(
        "edit.part",
        r#"partdown 2 part "Frame" { x=import("base.part") y=cut(import:"die.part") }"#,
    );
    let edit = d.run(&["build", "edit.part"], 0);
    assert!((edit["volume_mm3"].as_f64().unwrap() - 432.).abs() < 1e-7);
    for (origin, z) in [
        ("", 3.),
        (",origin:[0,0,2]", 1.),
        (",origin:place(origin:[0,0,2],z:[0,0,1],x:[0,1,0])", 1.),
    ] {
        d.write(
            "stock.part",
            &format!(r#"partdown 2 part "Stock" {{ a=import("edit.step"{origin}) }}"#),
        );
        let info = d.run(&["info", "stock.part"], 0);
        assert!((info["centroid_mm"][2].as_f64().unwrap() - z).abs() < 1e-7);
        assert!((info["volume_mm3"].as_f64().unwrap() - 432.).abs() < 1e-7);
        if origin.contains("place") {
            assert!((info["dimensions_mm"][0].as_f64().unwrap() - 8.).abs() < 1e-7)
        }
    }
    d.write(
        "bad.part",
        r#"partdown 2 part "Bad" { a=import("../edit.step") }"#,
    );
    d.run(&["check", "bad.part"], 1);
}
fn assert_volume(source: &str, expected: f64) {
    let part = partup::parse(source).unwrap();
    let model = partup::evaluate(&part, &Default::default()).unwrap();
    let data = partup::export_step(&model).unwrap();
    let b = springrep::step::read_part(data.as_bytes(), "verify").unwrap();
    assert!(springrep::check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    assert!((springrep::measure::volume(&b) - expected).abs() < 1e-7);
}
#[test]
fn wall_override() {
    let src = STOCK.replace(
        "\n}",
        "\ncase1=shell(open:b.end,wall:1,except:[[b.start,2]])\n}",
    );
    assert_volume(&src, 480. - 8. * 6. * 4.);
    assert_volume(&src.replace("wall:1", "wall:1.5"), 480. - 7. * 5. * 4.);
    assert_volume(&src.replace("start,2", "start,3"), 480. - 8. * 6. * 3.);
    for bad in ["b.end,2", "b.start,0", "b.start,2],[b.start,3", "b.start,7"] {
        let p = partup::parse(&src.replace("b.start,2", bad)).unwrap();
        assert!(partup::evaluate(&p, &Default::default()).is_err(), "{bad}");
    }
}
#[test]
fn partial_face_offsets() {
    let src = r#"partdown 2 part "Detail" {
 sketch s on xy { skin = path([0,0],line([10,0]),line([10,8]),line([0,8])) }
 barrel = extrude(s,6)
 sketch mask on xy { a = rect(4,4,center:[10,4]) }
 relief = offset(barrel.side(skin.seg[1]), by:1, within:mask, down:false)
}"#;
    assert_volume(src, 480. + 4. * 6.);
    assert_volume(
        &src.replace("mask on xy", "mask on xy(3)")
            .replace("down:false", "down:true"),
        492.,
    );
    assert_volume(
        &src.replace(
            "[10,0]),line([10,8]),line([0,8]",
            "[0,8]),line([10,8]),line([10,0]",
        )
        .replace("seg[1]", "seg[2]"),
        504.,
    );
    assert_volume(
        &src.replace("), by:1", ").near([10,4,3]), by:-1"),
        480. - 4. * 6.,
    );
    assert_volume(&src.replace("by:1", "by:0"), 480.);
}

#[test]
fn radial_step_has_opposed_tangent_rounds() {
    let p=partup::parse(r#"partdown 2
part "Radial" {
 sketch s on xy {
  edge = path([0,-10],arc([10,0],center:[0,0],way:ccw),line([11,0]),arc([0,11],center:[0,0],way:ccw),line([0,5]),arc([0,-5],center:[0,0],way:cw))
  ring = round(edge,0.65)
 }
 body = extrude(s,2)
}"#).unwrap();
    let m = partup::evaluate(&p, &Default::default()).unwrap();
    let partup::Section::Contours(islands) = &m.first.section else {
        panic!()
    };
    let mut signs = vec![];
    for edge in &islands[0][0] {
        if let partup::ir::Edge::Arc {
            center: [x, y],
            radius,
            sweep,
            ..
        } = edge
            && (radius - 0.5).abs() < 1e-9
        {
            assert!((x.hypot(*y) - 10.5).abs() < 1e-9 && (y.abs() - 0.5).abs() < 1e-9);
            signs.push(sweep.signum());
        }
    }
    assert_eq!(signs.len(), 2);
    assert_eq!(signs[0], -signs[1]);
}

#[test]
fn parameter_diagnostics() {
    let d = Dir::new("params");
    d.write("j.part", include_str!("../examples/jig.part"));
    let r = d.run(
        &[
            "check", "j.part", "--set", "left=1", "--set", "right=4", "--set", "pitch=24",
        ],
        1,
    );
    assert_eq!(r["errors"].as_array().unwrap().len(), 2);
    let r = d.run(&["check", "j.part", "--set", "pitch=40"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert!(r["errors"][0]["line"].as_u64().is_some());
}

#[test]
fn plain_step_stock_preserves_area_and_volume() {
    let d = Dir::new("plain");
    d.write(
        "blank.part",
        &STOCK.replace("10,8", "8,6").replace("s,6", "s,4"),
    );
    d.run(&["build", "blank.part"], 0);
    d.write(
        "loaded.part",
        r#"partdown 2 part "Loaded" { stock=import("blank.step") }"#,
    );
    d.run(&["build", "loaded.part"], 0);
    let data = fs::read(d.0.join("loaded.step")).unwrap();
    let b = springrep::step::read_part(&data, "check").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(springrep::check::check(&b).is_empty());
    assert!((springrep::measure::volume(&b) - 192.).abs() < 1e-7);
    assert!((springrep::measure::area(&b) - 208.).abs() < 1e-7);
}

#[test]
fn offset_band_on_revolved_sleeve() {
    // A mask wider than the entire sleeve makes a complete two-mm band.
    let s = r#"partdown 2 part "Band" {
        sketch plan on xz { rim=path([3,0],line([5,0]),line([5,9]),line([3,9])) }
        shell1=revolve(plan,axis:y)
        sketch band on xz(12) { patch=rect(20,2,center:[0,4]) }
        detail=offset(shell1.side(rim.seg[1]),by:1,within:band,down:true)
    }"#;
    assert_volume(
        s,
        (9. * (25. - 9.) + 2. * (36. - 25.)) * std::f64::consts::PI,
    );
    assert_volume(
        &s.replace("by:1", "by:-1"),
        (9. * (25. - 9.) - 2. * (25. - 16.)) * std::f64::consts::PI,
    );
}

#[test]
fn imported_cut_owns_the_shared_edge() {
    let d = Dir::new("cut-owner");
    // The cutter's internal name deliberately collides with the main blank.
    d.write(
        "cap.part",
        r#"partdown 2 part "Plane cutter" {
        sketch s on xy(5) { patch=rect(20,20) }
        blank=extrude(s,6)
    }"#,
    );
    for (source, selector) in [
        (r#""cap.part""#, "lid,side"),
        ("tool", "side,lid"),
        (
            "tool,origin:place(origin:[0,0,0],z:[0,0,1],x:[0,1,0])",
            "lid,side",
        ),
        (r#""cap.part""#, "near:[0,3,5]"),
    ] {
        d.write(
            "cut.part",
            &format!(
                r#"partdown 2 part "Bevel" {{
            use tool=part("cap.part")
            sketch s on xy {{ stock=rect(10,8) }}
            blank=extrude(s,9)
            lid=cut(import:{source})
            sketch strip on xy(10) {{ strip1=rect(16,4,center:[0,5]) }}
            side=cut(strip,depth:12)
            bevel=chamfer(edges({selector}),0.5)
        }}"#
            ),
        );
        d.run(&["build", "cut.part", "--force"], 0);
        let bytes = fs::read(d.0.join("cut.step")).unwrap();
        let b = springrep::step::read_part(&bytes, "check").unwrap();
        assert!(springrep::check::check(&b).is_empty());
        assert_eq!(b.solid_ids().count(), 1);
        let volume = 10. * (7. * 5. - 0.5 * 0.5 / 2.);
        let area = 2. * (70. + 50. + 35.) - 2. * 10. * 0.5 - 0.5 * 0.5 + 10. * 0.5 * 2f64.sqrt();
        assert!((springrep::measure::volume(&b) - volume).abs() < 1e-7);
        assert!((springrep::measure::area(&b) - area).abs() < 1e-7);
    }
}

#[test]
fn v2_step_attachment_and_inverse_are_rigid() {
    use springrep::{check, math::Vec3, measure, step, tol::LINEAR};
    use std::f64::consts::PI;
    let dir = Dir::new("roundtrip");
    dir.write(
        "start.part",
        r#"partdown 2 part "Eccentric plate" {
        sketch s on xy(1) { a=rect(12,8,center:[2,1]) }
        blank=extrude(s,5)
        port=hole(blank.top,at:[[4,2]],d:2)
    }"#,
    );
    let build = |name: &str| {
        dir.run(&["build", &format!("{name}.part")], 0);
        let data = fs::read(dir.0.join(format!("{name}.step"))).unwrap();
        let body = step::read_part(&data, "stage").unwrap();
        assert_eq!(body.solid_ids().count(), 1);
        assert!(check::check(&body).is_empty());
        assert!((measure::volume(&body) - 5. * (96. - PI)).abs() < LINEAR);
        assert!((measure::area(&body) - (392. + 8. * PI)).abs() < LINEAR);
        body
    };
    let start = build("start");
    // Source-frame change of coordinates q = R^T (p-o).
    // The inverse attachment has axes R^T and origin -R^T o.
    for (name, frame, inverse) in [
        (
            "cycle",
            "[0,8,0],z:[0,1,0],x:[0,0,1]",
            "[0,0,-8],z:[1,0,0],x:[0,1,0]",
        ),
        (
            "oblique",
            "[5,-10,2],z:[0,0,1],x:[0.6,0.8,0]",
            "[5,10,-2],z:[0,0,1],x:[0.6,-0.8,0]",
        ),
    ] {
        let import = |stock: &str, axes: &str| {
            format!(
                r#"partdown 2 part "Placed" {{ copy=import("{stock}.step",origin:place(origin:{axes})) }}"#
            )
        };
        dir.write(&format!("{name}.part"), &import("start", frame));
        let moved = build(name);
        let back = format!("{name}_back");
        dir.write(&format!("{back}.part"), &import(name, inverse));
        let returned = build(&back);
        let transform = |p: Vec3| {
            if name == "cycle" {
                Vec3::new(p.z, p.x, p.y - 8.)
            } else {
                Vec3::new(
                    0.6 * p.x + 0.8 * p.y + 5.,
                    -0.8 * p.x + 0.6 * p.y + 10.,
                    p.z - 2.,
                )
            }
        };
        let verify = |p: Vec3| {
            for (b, q) in [(&start, p), (&moved, transform(p)), (&returned, p)] {
                assert!(measure::face_at(b, q).unwrap().1 < LINEAR, "{name}: {q:?}");
            }
        };
        for x in [-4., 8.] {
            for y in [-3., 5.] {
                for z in [1., 6.] {
                    verify(Vec3::new(x, y, z));
                }
            }
        }
        for i in 0..8 {
            let a = i as f64 * PI / 4.;
            verify(Vec3::new(4. + a.cos(), 2. + a.sin(), 3.5));
        }
        let center = Vec3::new(
            (192. - 4. * PI) / (96. - PI),
            (96. - 2. * PI) / (96. - PI),
            3.5,
        );
        assert!(
            measure::mass_properties(&moved)
                .centre
                .dist(transform(center))
                < LINEAR
        );
        assert!(measure::mass_properties(&returned).centre.dist(center) < LINEAR);
    }
}

#[test]
fn render_views_and_clips_cli() {
    let d = Dir::new("render_views");
    d.write(
        "asym.part",
        r#"partdown 2
part "Asym" {
  sketch s0 on xy { r = rect(20, 12) }
  base = extrude(s0, 6)
  sketch s1 on base.top { b = circle(d: 5, center: [6, 3]) }
  boss = extrude(s1, 6)
}"#,
    );
    let iso = d.run(&["render", "asym.part", "-o", "iso.png"], 0);
    assert_eq!(iso["ok"], true);
    assert_eq!(iso["view"], "iso");
    assert!(iso.get("clips").is_none());

    let front = d.run(
        &["render", "asym.part", "--view", "front", "-o", "front.png"],
        0,
    );
    assert_eq!(front["view"], "front");

    let bottom = d.run(
        &[
            "render",
            "asym.part",
            "--view",
            "bottom",
            "-o",
            "bottom.png",
        ],
        0,
    );
    assert_eq!(bottom["view"], "bottom");

    let sheet = d.run(
        &["render", "asym.part", "--view", "sheet", "-o", "sheet.png"],
        0,
    );
    assert_eq!(sheet["view"], "sheet");

    let clipped = d.run(
        &[
            "render",
            "asym.part",
            "--clip",
            "x=0",
            "--clip",
            "y=0",
            "-o",
            "cut.png",
        ],
        0,
    );
    assert_eq!(clipped["ok"], true);
    assert_eq!(clipped["clips"], serde_json::json!(["x", "y"]));

    let iso_bytes = fs::read(d.0.join("iso.png")).unwrap();
    let front_bytes = fs::read(d.0.join("front.png")).unwrap();
    let bottom_bytes = fs::read(d.0.join("bottom.png")).unwrap();
    let sheet_bytes = fs::read(d.0.join("sheet.png")).unwrap();
    let cut_bytes = fs::read(d.0.join("cut.png")).unwrap();
    for b in [
        &iso_bytes,
        &front_bytes,
        &bottom_bytes,
        &sheet_bytes,
        &cut_bytes,
    ] {
        assert_eq!(&b[..8], b"\x89PNG\r\n\x1a\n");
    }
    assert_ne!(iso_bytes, front_bytes);
    assert_ne!(iso_bytes, bottom_bytes);
    assert_ne!(iso_bytes, sheet_bytes);
    assert_ne!(iso_bytes, cut_bytes);

    // Duplicate clips are deduplicated in JSON and rendering.
    let dup_clip = d.run(
        &[
            "render",
            "asym.part",
            "--clip",
            "x=0",
            "--clip",
            "+x=0",
            "-o",
            "dup.png",
        ],
        0,
    );
    assert_eq!(dup_clip["clips"], serde_json::json!(["x"]));

    // Invalid view, repeated view, malformed/missing clip, and wrong command report E_USAGE (exit 2).
    let bad_view = d.run(&["render", "asym.part", "--view", "bogus"], 2);
    assert_eq!(bad_view["errors"][0]["code"], "E_USAGE");
    let repeated_view = d.run(
        &["render", "asym.part", "--view", "iso", "--view", "top"],
        2,
    );
    assert_eq!(repeated_view["errors"][0]["code"], "E_USAGE");
    let missing_view = d.run(&["render", "asym.part", "--view"], 2);
    assert_eq!(missing_view["errors"][0]["code"], "E_USAGE");
    let bad_clip = d.run(&["render", "asym.part", "--clip", "w=1"], 2);
    assert_eq!(bad_clip["errors"][0]["code"], "E_USAGE");
    let missing_clip = d.run(&["render", "asym.part", "--clip"], 2);
    assert_eq!(missing_clip["errors"][0]["code"], "E_USAGE");
    let wrong_cmd_view = d.run(&["check", "asym.part", "--view", "top"], 2);
    assert_eq!(wrong_cmd_view["errors"][0]["code"], "E_USAGE");
    let wrong_cmd_clip = d.run(&["build", "asym.part", "--clip", "x=0"], 2);
    assert_eq!(wrong_cmd_clip["errors"][0]["code"], "E_USAGE");

    // Clipping away all geometry reports E_RENDER (exit 1).
    let empty = d.run(
        &["render", "asym.part", "--clip", "z=-50", "-o", "empty.png"],
        1,
    );
    assert_eq!(empty["errors"][0]["code"], "E_RENDER");
    assert!(!d.0.join("empty.png").exists());

    // Assembly rendering also supports --view and --clip.
    d.write("link.part", include_str!("../examples/link.part"));
    d.write("pair.asm", include_str!("../examples/pair.asm"));
    let asm_sheet = d.run(
        &[
            "render",
            "pair.asm",
            "--view",
            "sheet",
            "--clip",
            "x=2",
            "-o",
            "pair_sheet.png",
        ],
        0,
    );
    assert_eq!(asm_sheet["ok"], true);
    assert_eq!(asm_sheet["view"], "sheet");
    assert_eq!(
        &fs::read(d.0.join("pair_sheet.png")).unwrap()[..8],
        b"\x89PNG\r\n\x1a\n"
    );
}

#[test]
fn e_model_diagnostics_include_line_and_column() {
    let d = Dir::new("model_spans");

    // 1. Failing selector: .floor on a through cut (evaluation error on line 6, col 3).
    d.write(
        "floor_on_through.part",
        "partdown 2\npart \"FloorErr\" {\n  sketch s0 on xy { r = rect(20, 20) }\n  stock = extrude(s0, 10)\n  sketch s1 on stock.top { c = circle(d: 6) }\n  bore = cut(s1)\n  sketch s2 on bore.floor { p = circle(d: 2) }\n  boss = extrude(s2, 2)\n}\n",
    );
    let r = d.run(&["check", "floor_on_through.part"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["line"], 7);
    assert_eq!(r["errors"][0]["column"], 3);

    // Also verify human stderr emits file:line:col: message.
    let human = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(d.0.path())
        .args(["check", "floor_on_through.part"])
        .output()
        .unwrap();
    assert_eq!(human.status.code(), Some(1));
    let stderr = String::from_utf8(human.stderr).unwrap();
    assert!(
        stderr.contains("floor_on_through.part:7:3:"),
        "expected file:line:col in stderr, got: {stderr}"
    );

    // 2. Kernel error: no matching edges on a finish (line 5, col 3).
    d.write(
        "no_edges.part",
        "partdown 2\npart \"NoEdges\" {\n  sketch s0 on xy { r = rect(20, 20) }\n  stock = extrude(s0, 10)\n  r1 = fillet(edges(near: [100, 100, 100]), 1)\n}\n",
    );
    let r = d.run(&["check", "no_edges.part"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["line"], 5);
    assert_eq!(r["errors"][0]["column"], 3);
    assert!(
        r["errors"][0]["message"]
            .as_str()
            .unwrap()
            .contains("no edge")
    );

    // 2b. Kernel error: face-pair finish with no matching edges (line 5, col 3).
    d.write(
        "no_matching_edges.part",
        "partdown 2\npart \"NoMatching\" {\n  sketch s0 on xy { r = rect(20, 20) }\n  stock = extrude(s0, 10)\n  r1 = fillet(edges(stock.top, stock.bottom), 1)\n}\n",
    );
    let r = d.run(&["check", "no_matching_edges.part"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["line"], 5);
    assert_eq!(r["errors"][0]["column"], 3);
    assert!(
        r["errors"][0]["message"]
            .as_str()
            .unwrap()
            .contains("no matching edges")
    );

    // 3. Kernel boolean failure: cut removes all material (line 6, col 3).
    d.write(
        "empty_cut.part",
        "partdown 2\npart \"EmptyCut\" {\n  sketch s0 on xy { r = rect(10, 10) }\n  stock = extrude(s0, 5)\n  sketch s1 on stock.top { r = rect(20, 20) }\n  gone = cut(s1)\n}\n",
    );
    let r = d.run(&["check", "empty_cut.part"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["line"], 6);
    assert_eq!(r["errors"][0]["column"], 3);

    // 4. Imported sibling attribution preserves sibling filename and sibling line/column.
    d.write(
        "bad_tool.part",
        "partdown 2\npart \"BadTool\" {\n  sketch s0 on xy { r = rect(10, 10) }\n  stock = extrude(s0, 5)\n  r1 = fillet(edges(near: [99, 99, 99]), 1)\n}\n",
    );
    d.write(
        "parent.part",
        "partdown 2\npart \"Parent\" {\n  use tool = part(\"bad_tool.part\")\n  sketch s0 on xy { r = rect(20, 20) }\n  body = extrude(s0, 10)\n  c = cut(import: tool)\n}\n",
    );
    let r = d.run(&["check", "parent.part"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["file"], "bad_tool.part");
    assert_eq!(r["errors"][0]["line"], 5);
    assert_eq!(r["errors"][0]["column"], 3);

    // 5. Assembly failure carries line and column of failing statement (line 5, col 3).
    d.write("link.part", include_str!("../examples/link.part"));
    d.write(
        "bad.asm",
        "partdown 2\nassembly \"Bad\" {\n  use a = part(\"link.part\")\n  use b = part(\"link.part\")\n  joint j = fixed(a.tip, b.missing_frame)\n}\n",
    );
    let r = d.run(&["check", "bad.asm"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["line"], 5);
    assert_eq!(r["errors"][0]["column"], 3);

    // 6. Nested assembly parse/binding error resolves sibling line/column (no raw `byte N:`).
    d.write(
        "sub.asm",
        "partdown 2\nassembly \"Sub\" {\n  use a = part(\"link.part\")\n  frame bad = place(origin: [0, 0, 0], z: [0, 0, 1], x: [0, 0, 1])\n}\n",
    );
    d.write(
        "top.asm",
        "partdown 2\nassembly \"Top\" {\n  use s = assembly(\"sub.asm\")\n}\n",
    );
    let r = d.run(&["check", "top.asm"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["file"], "sub.asm");
    assert_eq!(r["errors"][0]["line"], 4);
    assert_eq!(r["errors"][0]["column"], 3);
    assert!(
        !r["errors"][0]["message"]
            .as_str()
            .unwrap()
            .contains("byte ")
    );

    // 7. Header `use` import failure attaches line and column (line 3, col 3).
    d.write(
        "missing_use.part",
        "partdown 2\npart \"MissingUse\" {\n  use ghost = part(\"does_not_exist.part\")\n  sketch s0 on xy { r = rect(10, 10) }\n  b = extrude(s0, 5)\n}\n",
    );
    let r = d.run(&["check", "missing_use.part"], 1);
    assert_eq!(r["errors"][0]["code"], "E_MODEL");
    assert_eq!(r["errors"][0]["line"], 3);
    assert_eq!(r["errors"][0]["column"], 3);
}

#[test]
fn info_bbox_bounds_and_slices() {
    let d = Dir::new("info_slices");

    // 1. Stepped cylinder shifted to [3, -4]:
    //    lower d=20, z in [0, 6] => area = 100*pi; upper d=10, z in [6, 12] => area = 25*pi.
    d.write(
        "stepped.part",
        r#"partdown 2
part "Stepped" {
  sketch s0 on xy { c = circle(d: 20, center: [3, -4]) }
  lower = extrude(s0, 6)
  sketch s1 on lower.top { c = circle(d: 10, center: [3, -4]) }
  upper = extrude(s1, 6)
}"#,
    );
    let base_info = d.run(&["info", "stepped.part"], 0);
    assert!(base_info.get("slices").is_none());
    assert!(base_info.get("slice_axis").is_none());
    for (k, expected) in [-7., -14., 0.].into_iter().enumerate() {
        assert!((base_info["bbox_min_mm"][k].as_f64().unwrap() - expected).abs() < 1e-6);
    }
    for (k, expected) in [13., 6., 12.].into_iter().enumerate() {
        assert!((base_info["bbox_max_mm"][k].as_f64().unwrap() - expected).abs() < 1e-6);
    }

    let sliced = d.run(&["info", "stepped.part", "--slices", "z:6"], 0);
    assert_eq!(sliced["slice_axis"], "z");
    let slices = sliced["slices"].as_array().unwrap();
    assert_eq!(slices.len(), 6);
    for s in slices {
        let z = s["station_mm"].as_f64().unwrap();
        let area = s["area_mm2"].as_f64().unwrap();
        let ext_x = s["extents_mm"][0].as_f64().unwrap();
        let ext_y = s["extents_mm"][1].as_f64().unwrap();
        if z < 6. {
            assert!(
                (area - 100. * std::f64::consts::PI).abs() < 2.0,
                "z={z}, area={area}"
            );
            assert!((ext_x - 20.).abs() < 0.1 && (ext_y - 20.).abs() < 0.1);
        } else {
            assert!(
                (area - 25. * std::f64::consts::PI).abs() < 1.0,
                "z={z}, area={area}"
            );
            assert!((ext_x - 10.).abs() < 0.1 && (ext_y - 10.).abs() < 0.1);
        }
    }

    // 2. Hollow box 20x12x10 with 8x6 through pocket => exact 192 mm² at every Z station.
    d.write(
        "hollow.part",
        r#"partdown 2
part "Hollow" {
  sketch s0 on xy { outer = rect(20, 12) }
  block = extrude(s0, 10)
  sketch s1 on block.top { inner = rect(8, 6) }
  pocket = cut(s1)
}"#,
    );
    let hollow = d.run(&["info", "hollow.part", "--slices", "z"], 0);
    assert_eq!(hollow["slice_axis"], "z");
    let slices = hollow["slices"].as_array().unwrap();
    assert_eq!(slices.len(), partup::DEFAULT_SLICE_COUNT);
    for (k, expected) in [-10., -6., 0.].into_iter().enumerate() {
        assert!((hollow["bbox_min_mm"][k].as_f64().unwrap() - expected).abs() < 1e-6);
    }
    for (k, expected) in [10., 6., 10.].into_iter().enumerate() {
        assert!((hollow["bbox_max_mm"][k].as_f64().unwrap() - expected).abs() < 1e-6);
    }
    for s in slices {
        let area = s["area_mm2"].as_f64().unwrap();
        assert!((area - 192.).abs() < 1e-5, "expected 192, got {area}");
        assert!((s["extents_mm"][0].as_f64().unwrap() - 20.).abs() < 1e-5);
        assert!((s["extents_mm"][1].as_f64().unwrap() - 12.).abs() < 1e-5);
    }

    // 3. Human output shows Bounds and Cross-sections table.
    let human = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(d.0.path())
        .args(["info", "hollow.part", "--slices", "z:3"])
        .output()
        .unwrap();
    assert!(human.status.success());
    let stdout = String::from_utf8(human.stdout).unwrap();
    assert!(stdout.contains("Bounds"));
    assert!(stdout.contains("Cross-sections along z"));

    // 4. Invalid --slices specs exit with code 2.
    for bad in ["w", "z:0", "z:999", "z:abc"] {
        let out = Command::new(env!("CARGO_BIN_EXE_partup"))
            .current_dir(d.0.path())
            .args(["info", "hollow.part", "--slices", bad])
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2), "{bad}");
    }

    // 5. Assembly info supports bbox bounds and --slices.
    d.write("link.part", include_str!("../examples/link.part"));
    d.write("pair.asm", include_str!("../examples/pair.asm"));
    let asm_info = d.run(&["info", "pair.asm", "--slices", "z:3"], 0);
    assert_eq!(asm_info["slice_axis"], "z");
    assert_eq!(asm_info["slices"].as_array().unwrap().len(), 3);
    assert!(asm_info["bbox_min_mm"].is_array());
    assert!(asm_info["bbox_max_mm"].is_array());
}

#[test]
fn direct_step_inspect_diff_and_single_pass_build_render() {
    let d = Dir::new("agent_steer");
    d.write(
        "base.part",
        r#"partdown 2
part "Base" {
  sketch s0 on xy { r = rect(30, 20) }
  base = extrude(s0, 10)
  sketch s1 on base.top { b = circle(d: 8, center: [8, 0]) }
  boss = extrude(s1, 6)
  bore = hole(base.top, at: [-8, 0], d: 6, countersink_d: 10)
  r1 = fillet(edges(boss.top), 1)
}"#,
    );
    d.write(
        "edited.part",
        r#"partdown 2
part "Edited" {
  sketch s0 on xy { r = rect(30, 20) }
  base = extrude(s0, 10)
  sketch s1 on base.top { b = circle(d: 8, center: [8, 0]) }
  boss = extrude(s1, 6)
  bore = hole(base.top, at: [-8, 0], d: 6, countersink_d: 10)
  extra = hole(base.top, at: [0, 5], d: 4)
  r1 = fillet(edges(boss.top), 1)
}"#,
    );

    // 1. Single-pass build --render writes both STEP and PNG, and includes full geometry fields.
    let built = d.run(
        &[
            "build",
            "base.part",
            "-o",
            "base.step",
            "--render",
            "base_sheet.png",
            "--view",
            "sheet",
            "--clip",
            "z=8",
        ],
        0,
    );
    assert_eq!(built["ok"], true);
    assert_eq!(built["output"], "base.step");
    assert_eq!(built["render_output"], "base_sheet.png");
    assert_eq!(built["view"], "sheet");
    assert_eq!(built["clips"], serde_json::json!(["z=8"]));
    assert!(built["bbox_min_mm"].is_array());
    assert!(built["bbox_max_mm"].is_array());
    assert!(built["centroid_mm"].is_array());
    assert!(built["faces"].as_u64().unwrap() >= 10);
    assert!(d.0.join("base.step").is_file());
    assert_eq!(
        &fs::read(d.0.join("base_sheet.png")).unwrap()[..8],
        b"\x89PNG\r\n\x1a\n"
    );

    // check --json also includes bbox_min_mm, bbox_max_mm, centroid_mm, and faces.
    let checked = d.run(&["check", "base.part"], 0);
    assert_eq!(checked["bbox_min_mm"], built["bbox_min_mm"]);
    assert_eq!(checked["bbox_max_mm"], built["bbox_max_mm"]);
    assert_eq!(checked["faces"], built["faces"]);

    // --view / --clip on build without --render, and aliased STEP/PNG output paths are E_USAGE (exit 2).
    let bad_build = d.run(&["build", "base.part", "--view", "top"], 2);
    assert_eq!(bad_build["errors"][0]["code"], "E_USAGE");
    let same_path = d.run(
        &[
            "build",
            "base.part",
            "-o",
            "same.step",
            "--render",
            "./same.step",
            "--force",
        ],
        2,
    );
    assert_eq!(same_path["errors"][0]["code"], "E_USAGE");

    // Existing PNG without --force reports E_EXISTS and writes no STEP file.
    let existing_png = d.run(
        &[
            "build",
            "base.part",
            "-o",
            "should_not_exist.step",
            "--render",
            "base_sheet.png",
        ],
        1,
    );
    assert_eq!(existing_png["errors"][0]["code"], "E_EXISTS");
    assert!(!d.0.join("should_not_exist.step").exists());

    // Render failure during build --render reports E_RENDER and writes no STEP file.
    let render_fail = d.run(
        &[
            "build",
            "base.part",
            "-o",
            "no_partial.step",
            "--render",
            "no_partial.png",
            "--clip",
            "z=-999",
        ],
        1,
    );
    assert_eq!(render_fail["errors"][0]["code"], "E_RENDER");
    assert!(!d.0.join("no_partial.step").exists());
    assert!(!d.0.join("no_partial.png").exists());

    // Corrupt STEP file fails cleanly on inspect/diff, and --set on two STEP files is E_USAGE.
    d.write("corrupt.step", "not a step file");
    assert_eq!(
        d.run(&["inspect", "corrupt.step"], 1)["errors"][0]["code"],
        "E_MODEL"
    );
    assert_eq!(
        d.run(&["diff", "base.step", "base.step", "--set", "x=1"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(
            &["inspect", "base.step", "--near", "0,0,0", "--radius", "-1"],
            2
        )["errors"][0]["code"],
        "E_USAGE"
    );

    // 2. Direct .step input works for info (including --slices), render, inspect, and diff.
    let step_info = d.run(&["info", "base.step", "--slices", "z:4"], 0);
    assert!(step_info["partdown_version"].is_null());
    assert_eq!(step_info["slices"].as_array().unwrap().len(), 4);
    assert!((step_info["bbox_max_mm"][2].as_f64().unwrap() - 16.0).abs() < 1e-5);

    let step_render = d.run(
        &[
            "render",
            "base.step",
            "--view",
            "bottom",
            "--clip",
            "z=8",
            "-o",
            "step_bottom.png",
        ],
        0,
    );
    assert_eq!(step_render["ok"], true);
    assert_eq!(step_render["view"], "bottom");
    assert_eq!(
        &fs::read(d.0.join("step_bottom.png")).unwrap()[..8],
        b"\x89PNG\r\n\x1a\n"
    );

    // Direct .step is rejected on check/build, and --set is rejected on .step.
    let bad_step_check = d.run(&["check", "base.step"], 1);
    assert_eq!(bad_step_check["errors"][0]["code"], "E_INPUT");
    let bad_step_set = d.run(&["inspect", "base.step", "--set", "x=1"], 2);
    assert_eq!(bad_step_set["errors"][0]["code"], "E_USAGE");

    // 3. partup inspect on .step and .part with type filters and --near/--radius.
    let inspected = d.run(&["inspect", "base.step"], 0);
    assert_eq!(inspected["ok"], true);
    assert!(inspected["planes"].as_array().unwrap().len() >= 6);
    assert!(inspected["cylinders"].as_array().unwrap().len() >= 2);
    assert!(!inspected["cones"].as_array().unwrap().is_empty());
    assert!(!inspected["tori"].as_array().unwrap().is_empty());

    let near_boss = d.run(
        &[
            "inspect",
            "base.step",
            "--cylinders",
            "--near",
            "8,0,13",
            "--radius",
            "5",
        ],
        0,
    );
    assert!(near_boss.get("planes").is_none());
    let near_cyls = near_boss["cylinders"].as_array().unwrap();
    assert!(
        near_cyls.iter().any(
            |c| (c["radius_mm"].as_f64().unwrap() - 4.0).abs() < 1e-4 && c["sense"] == "convex"
        )
    );
    assert!(
        !near_cyls
            .iter()
            .any(|c| (c["radius_mm"].as_f64().unwrap() - 3.0).abs() < 1e-4)
    );

    // --near without --radius (and vice versa) is E_USAGE.
    assert_eq!(
        d.run(&["inspect", "base.step", "--near", "0,0,0"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(&["inspect", "base.step", "--radius", "5"], 2)["errors"][0]["code"],
        "E_USAGE"
    );

    // 4. partup diff detects unchanged STEP vs STEP (and part vs part), and reports exact changes on edited.part.
    d.run(&["build", "base.part", "-o", "base_copy.step"], 0);
    let same_step = d.run(&["diff", "base.step", "base_copy.step"], 0);
    assert_eq!(same_step["ok"], true);
    assert_eq!(same_step["unchanged"], true);
    assert!(same_step["changed_region_bbox_mm"].is_null());
    assert!(same_step["added_surfaces"].as_array().unwrap().is_empty());
    assert!(same_step["removed_surfaces"].as_array().unwrap().is_empty());

    let same_part = d.run(&["diff", "base.part", "base.part"], 0);
    assert_eq!(same_part["unchanged"], true);

    let diffed = d.run(&["diff", "base.step", "edited.part"], 0);
    assert_eq!(diffed["ok"], true);
    assert_eq!(diffed["unchanged"], false);
    let expected_dv = -std::f64::consts::PI * 4.0 * 10.0;
    assert!((diffed["delta_volume_mm3"].as_f64().unwrap() - expected_dv).abs() < 1e-3);
    assert!(diffed["changed_region_bbox_mm"].is_array());
    assert!(
        diffed["added_surfaces"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s["kind"] == "cylinder" && s["sense"] == "concave")
    );
}

#[cfg(feature = "survey")]
#[test]
fn survey_and_ranked_diff_cli() {
    let d = Dir::new("survey_diff");
    d.write(
        "fixture.part",
        r#"partdown 2
part "SurveyFixture" {
  sketch base on xy { r = rect(60, 40) }
  plate = extrude(base, 10)
  sketch boss_s on plate.top { c = circle(d: 14, center: [16, 0]) }
  boss = extrude(boss_s, 8)
  sketch pock_s on plate.top { p = rect(14, 10, center: [-16, 0]) }
  pocket = cut(pock_s, depth: 4)
  mounts = hole(plate.top, at: ring(center: [0, 0], d: 28, count: 4), d: 5)
}"#,
    );
    d.run(&["build", "fixture.part", "-o", "fixture.step"], 0);

    // 1. partup survey --json works directly on .step and on .part.
    let s_step = d.run(&["survey", "fixture.step"], 0);
    assert_eq!(s_step["ok"], true);
    assert_eq!(s_step["command"], "survey");
    assert_eq!(s_step["schema_version"], "quiddity-rust/recognition/7");
    let feats = s_step["features"].as_array().unwrap();
    assert!(feats.iter().filter(|f| f["category"] == "hole").count() >= 4);
    assert!(feats.iter().any(|f| f["category"] == "boss"));
    assert!(feats.iter().any(|f| f["category"] == "pocket"));
    assert!(!s_step["repeated_features"].as_array().unwrap().is_empty());

    let s_part = d.run(&["survey", "fixture.part"], 0);
    assert_eq!(s_part["ok"], true);
    assert_eq!(s_part["features"].as_array().unwrap().len(), feats.len());

    // Human output prints plain-terms sections.
    let human = Command::new(env!("CARGO_BIN_EXE_partup"))
        .current_dir(d.0.path())
        .args(["survey", "fixture.step"])
        .output()
        .unwrap();
    assert!(human.status.success());
    let stdout = String::from_utf8(human.stdout).unwrap();
    assert!(stdout.contains("Holes"));
    assert!(stdout.contains("Bosses"));
    assert!(stdout.contains("Pockets"));
    assert!(stdout.contains("Repeated features"));

    // 2. Ranked diff lists larger geometric difference strictly ahead of smaller one.
    d.write(
        "ref_plate.part",
        r#"partdown 2
part "Plate" {
  sketch s on xy { r = rect(60, 40) }
  plate = extrude(s, 10)
  big = hole(plate.top, at: [-15, 0], d: 8)
  small = hole(plate.top, at: [15, 0], d: 4)
}"#,
    );
    d.write(
        "mod_plate.part",
        r#"partdown 2
part "Plate" {
  sketch s on xy { r = rect(60, 40) }
  plate = extrude(s, 10)
  big = hole(plate.top, at: [-15, 0], d: 14)
  small = hole(plate.top, at: [15, 0], d: 4.5)
}"#,
    );
    d.run(&["build", "ref_plate.part", "-o", "ref_plate.step"], 0);
    let ranked_diff = d.run(&["diff", "ref_plate.step", "mod_plate.part"], 0);
    assert_eq!(ranked_diff["ok"], true);
    assert_eq!(ranked_diff["unchanged"], false);
    let analysis = &ranked_diff["analysis"];
    assert_eq!(analysis["verdict"], "changed");
    assert!(analysis["max_surface_deviation_mm"].as_f64().unwrap() > 2.5);
    let diffs = analysis["differences"].as_array().unwrap();
    assert!(
        diffs.len() >= 2,
        "expected at least 2 ranked diffs: {diffs:?}"
    );
    assert_eq!(diffs[0]["rank"], 1);
    assert!(
        diffs[0]["max_deviation_mm"].as_f64().unwrap()
            > diffs[1]["max_deviation_mm"].as_f64().unwrap(),
        "expected largest difference ranked first: {diffs:?}"
    );
    assert!(
        diffs[0]["summary"].as_str().unwrap().contains("14"),
        "expected larger Ø14 hole change first, got {}",
        diffs[0]["summary"]
    );

    // 3. AP242 PMI survey and PMI-only diff detection (requires both survey and ap242).
    #[cfg(feature = "ap242")]
    {
        d.write(
            "pmi_a.part",
            r#"partdown 2
part "PmiPlate" {
  sketch s on xy { r = rect(40, 30) }
  plate = extrude(s, 10)
  bore = hole(plate.top, at: [0, 0], d: 8)
  datum A = face(plate.bottom)
  tolerance bore_fit = size(bore.wall, fit: "H7")
  tolerance bore_pos = position(bore.wall, within: 0.1, from: [A])
}"#,
        );
        d.write(
            "pmi_b.part",
            r#"partdown 2
part "PmiPlate" {
  sketch s on xy { r = rect(40, 30) }
  plate = extrude(s, 10)
  bore = hole(plate.top, at: [0, 0], d: 8)
  datum A = face(plate.bottom)
  tolerance bore_fit = size(bore.wall, fit: "H7")
  tolerance bore_pos = position(bore.wall, within: 0.2, from: [A])
}"#,
        );
        d.run(&["build", "pmi_a.part", "-o", "pmi_a.step"], 0);
        d.run(&["build", "pmi_b.part", "-o", "pmi_b.step"], 0);

        let pmi_survey = d.run(&["survey", "pmi_a.step"], 0);
        assert_eq!(pmi_survey["pmi"]["has_pmi"], true);
        assert_eq!(pmi_survey["pmi"]["datums"][0]["label"], "A");

        let pmi_diff = d.run(&["diff", "pmi_a.step", "pmi_b.step"], 0);
        assert_eq!(pmi_diff["unchanged"], false);
        assert_eq!(pmi_diff["analysis"]["pmi_diff"]["has_pmi_changes"], true);
        assert!(
            !pmi_diff["analysis"]["pmi_diff"]["changed"]
                .as_array()
                .unwrap()
                .is_empty()
        );
    }

    // 4. Out-of-range --part fails cleanly with E_MODEL; --part on .part and --set on STEP are E_USAGE.
    assert_eq!(
        d.run(&["survey", "fixture.step", "--part", "99"], 1)["errors"][0]["code"],
        "E_MODEL"
    );
    assert_eq!(
        d.run(&["survey", "fixture.part", "--part", "0"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(&["survey", "fixture.step", "--set", "x=1"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
}

#[test]
fn audit_and_design_checks_cli() {
    let d = Dir::new("audit_checks");

    // 1. Thin-walled part with tiny fillet: `audit` warns and exits 0, `--strict` exits 1,
    //    direct STEP audit catches the same thin wall.
    d.write(
        "thin.part",
        r#"partdown 2
part "ThinBracket" {
  sketch s on xy { p = rect(20, 20) }
  b = extrude(s, 0.5)
  f = fillet(edges(b.top, b.sides), 0.1)
}"#,
    );
    d.run(&["build", "thin.part", "-o", "thin.step"], 0);

    let aud = d.run(&["audit", "thin.part"], 0);
    assert_eq!(aud["ok"], true);
    assert_eq!(aud["passed"], false);
    assert_eq!(aud["solid_valid"], true);
    assert!((aud["min_wall"]["min_thickness_mm"].as_f64().unwrap() - 0.5).abs() < 1e-4);
    let codes: Vec<&str> = aud["warnings"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|w| w["code"].as_str())
        .collect();
    assert!(codes.contains(&"thin_wall"), "missing thin_wall: {codes:?}");
    assert!(
        codes.contains(&"suspect_fillet"),
        "missing suspect_fillet: {codes:?}"
    );

    let aud_strict = d.run(&["audit", "thin.part", "--strict"], 1);
    assert_eq!(aud_strict["ok"], false);
    assert!(!aud_strict["errors"].as_array().unwrap().is_empty());

    let aud_step = d.run(&["audit", "thin.step"], 0);
    assert_eq!(aud_step["ok"], true);
    assert_eq!(aud_step["passed"], false);
    assert!((aud_step["min_wall"]["min_thickness_mm"].as_f64().unwrap() - 0.5).abs() < 1e-4);

    // Relaxed thresholds make `audit --strict` pass cleanly.
    let aud_relaxed = d.run(
        &[
            "audit",
            "thin.part",
            "--min-wall",
            "0.4",
            "--min-fillet",
            "0.05",
            "--strict",
        ],
        0,
    );
    assert_eq!(aud_relaxed["ok"], true);
    assert_eq!(aud_relaxed["passed"], true);

    // 2. Design-stated checks: `check size.x <= ...`, `check size.y <= ...`, `check min_wall >= ...`.
    //    `partup check` evaluates ALL checks without short-circuiting and reports exact lines/columns.
    d.write(
        "checked.part",
        r#"partdown 2
part "CheckedPlate" {
  param w: length = 30
  param t: length = 1.0
  sketch s on xy { p = rect(w, 20) }
  plate = extrude(s, t)
  check size.x <= 40
  check size.y <= 15
  check min_wall >= 1.5
}"#,
    );
    let chk_fail = d.run(&["check", "checked.part"], 1);
    assert_eq!(chk_fail["ok"], false);
    let checks = chk_fail["checks"].as_array().unwrap();
    assert_eq!(checks.len(), 3, "must evaluate all 3 checks: {checks:?}");
    assert_eq!(checks[0]["passed"], true);
    assert_eq!(checks[0]["kind"], "size_max");
    assert_eq!(checks[1]["passed"], false);
    assert_eq!(checks[1]["line"], 8);
    assert_eq!(checks[2]["passed"], false);
    assert_eq!(checks[2]["kind"], "min_wall");
    assert_eq!(checks[2]["line"], 9);
    assert!((checks[2]["measured"].as_f64().unwrap() - 1.0).abs() < 1e-4);
    assert_eq!(chk_fail["errors"].as_array().unwrap().len(), 2);

    // `build` still rejects a failing `check min_wall >= ...` with E_MODEL.
    let build_fail = d.run(&["build", "checked.part", "-o", "checked.step"], 1);
    assert_eq!(build_fail["errors"][0]["code"], "E_MODEL");

    // Passing parameter override satisfies all checks (with --set and --audit).
    d.write(
        "passing.part",
        r#"partdown 2
part "PassingPlate" {
  param t: length = 2.0
  sketch s on xy { p = rect(30, 12) }
  plate = extrude(s, t)
  check size.x <= 40
  check min_wall >= 1.5
}"#,
    );
    let chk_pass = d.run(
        &[
            "check",
            "passing.part",
            "--min-wall",
            "1.8",
            "--max-solids",
            "1",
            "--audit",
        ],
        0,
    );
    assert_eq!(chk_pass["ok"], true);
    assert_eq!(chk_pass["checks"].as_array().unwrap().len(), 4);
    assert!(
        chk_pass["checks"]
            .as_array()
            .unwrap()
            .iter()
            .all(|c| c["passed"] == true)
    );
    assert_eq!(chk_pass["audit"]["passed"], true);

    // 3. Assembly checks evaluate all declared checks without short-circuiting.
    d.write(
        "block.part",
        r#"partdown 2 part "Block" {
  sketch s on xy { p = rect(10, 10) }
  b = extrude(s, 10)
  frame a = place(origin: [0, 0, 0], z: [0, 0, 1])
}"#,
    );
    d.write(
        "pair.asm",
        r#"partdown 2 assembly "Pair" {
  use b1 = part("block.part")
  use b2 = part("block.part")
  frame f1 = place(origin: [0, 0, 0], z: [0, 0, 1])
  frame f2 = place(origin: [11, 0, 0], z: [0, 0, 1])
  joint j1 = fixed(f1, b1.a)
  joint j2 = fixed(f2, b2.a)
  check no_collisions()
  check clearance(b1, b2) >= 2
}"#,
    );
    let asm_chk = d.run(&["check", "pair.asm"], 1);
    assert_eq!(asm_chk["ok"], false);
    let asm_checks = asm_chk["checks"].as_array().unwrap();
    assert_eq!(asm_checks.len(), 2);
    assert_eq!(asm_checks[0]["kind"], "no_collisions");
    assert_eq!(asm_checks[0]["passed"], true);
    assert_eq!(asm_checks[1]["kind"], "clearance");
    assert_eq!(asm_checks[1]["passed"], false);
    assert!((asm_checks[1]["measured"].as_f64().unwrap() - 1.0).abs() < 1e-4);

    // Auditing a multi-solid assembly validates each solid independently without false
    // disconnected_solids warnings, and reflects failing declared checks in `passed`.
    let asm_aud = d.run(&["audit", "pair.asm"], 0);
    assert_eq!(asm_aud["ok"], true);
    assert_eq!(asm_aud["solid_valid"], true);
    assert_eq!(asm_aud["passed"], false);
    assert!(
        asm_aud["warnings"].as_array().unwrap().is_empty(),
        "expected no false assembly audit warnings, got: {:?}",
        asm_aud["warnings"]
    );
    let asm_aud_strict = d.run(&["audit", "pair.asm", "--strict"], 1);
    assert_eq!(asm_aud_strict["ok"], false);
    assert_eq!(asm_aud_strict["passed"], false);

    // Usage errors on bad audit/check flags and --set on STEP input.
    assert_eq!(
        d.run(&["check", "passing.part", "--min-fillet", "0.2"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(&["audit", "passing.part", "--min-wall", "-1"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(&["audit", "thin.step", "--set", "x=1"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
}

#[test]
fn cli_topology_survey_hole_summary_and_focus_render() {
    let d = Dir::new("topo_focus");
    d.write(
        "plate.part",
        r#"partdown 2
part "Plate" {
  sketch s on xy { o = rect(40, 24) }
  base = extrude(s, 8)
  thru = hole(base.top, at: [[-10, 0], [0, 0]], d: 4)
  blind = hole(base.top, at: [[10, 0]], d: 6, depth: 3)
}
"#,
    );

    // 1. info, check, and audit all emit topology with genus 2, 0 voids.
    for cmd in ["info", "check", "audit"] {
        let out = d.run(&[cmd, "plate.part"], 0);
        let topo = &out["topology"];
        assert_eq!(topo["solids"], 1, "{cmd}: {topo}");
        assert_eq!(topo["genus"], 2, "{cmd}: {topo}");
        assert_eq!(topo["voids"], 0, "{cmd}: {topo}");
        assert_eq!(topo["per_solid"][0]["genus"], 2, "{cmd}: {topo}");
    }

    // 2. survey emits top-level hole_summary with through_count=2 and blind_count=1.
    #[cfg(feature = "survey")]
    {
        let sv = d.run(&["survey", "plate.part"], 0);
        assert_eq!(sv["hole_summary"]["through_count"], 2);
        assert_eq!(sv["hole_summary"]["blind_count"], 1);
        assert!(!sv["hole_summary"]["groups"].as_array().unwrap().is_empty());
    }

    // 3. render --focus/--radius/--edges and --box write valid PNGs.
    let r1 = d.run(
        &[
            "render",
            "plate.part",
            "--view",
            "top",
            "--focus",
            "10,0,4",
            "--radius",
            "6",
            "--edges",
            "-o",
            "closeup.png",
            "--force",
        ],
        0,
    );
    assert_eq!(r1["ok"], true);
    let png1 = fs::read(d.0.join("closeup.png")).unwrap();
    assert!(png1.starts_with(b"\x89PNG\r\n\x1a\n"));

    let r2 = d.run(
        &[
            "render",
            "plate.part",
            "--view",
            "front",
            "--box",
            "5,-5,0,15,5,8",
            "-o",
            "boxed.png",
            "--force",
        ],
        0,
    );
    assert_eq!(r2["ok"], true);
    let png2 = fs::read(d.0.join("boxed.png")).unwrap();
    assert!(png2.starts_with(b"\x89PNG\r\n\x1a\n"));
    assert_ne!(png1, png2);

    // Bad focus flag combinations fail with E_USAGE (exit code 2).
    assert_eq!(
        d.run(&["render", "plate.part", "--focus", "0,0,0"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(
            &[
                "render",
                "plate.part",
                "--focus",
                "0,0,0",
                "--radius",
                "5",
                "--box",
                "0,0,0,1,1,1"
            ],
            2
        )["errors"][0]["code"],
        "E_USAGE"
    );
}

#[test]
fn inspect_cylinders_sorted_largest_first_and_filtered() {
    let d = Dir::new("inspect_cyl_sort");
    // 55 small R1 holes (exceeding the default 50-item compact cap) + 2 major bores (R8, R12) + R6 boss.
    let mut holes = String::new();
    for row in 0..5 {
        for col in 0..11 {
            let x = -50 + col * 10;
            let y = -40 + row * 10;
            holes.push_str(&format!(
                "  h_{row}_{col} = hole(plate.top, at: [{x}, {y}], d: 2)\n"
            ));
        }
    }
    let src = format!(
        r#"partdown 2
part "ManyHoles" {{
  sketch base on xy {{ r = rect(140, 120) }}
  plate = extrude(base, 12)
{holes}  bore_big = hole(plate.top, at: [-30, 35], d: 24)
  bore_med = hole(plate.top, at: [10, 35], d: 16)
  sketch boss_sk on plate.top {{ c = circle(d: 12, center: [45, 35]) }}
  boss = extrude(boss_sk, 8)
}}"#
    );
    d.write("many.part", &src);

    // Compact inspect truncates at 50, yet major R12/R8/R6 cylinders MUST appear first.
    let compact = d.run(&["inspect", "many.part", "--cylinders", "--compact"], 0);
    assert_eq!(compact["truncated"], true);
    assert_eq!(compact["cylinders_returned"], 50);
    assert_eq!(compact["cylinders_total"], 58);
    let cyls = compact["cylinders"].as_array().unwrap();
    let radii: Vec<f64> = cyls
        .iter()
        .map(|c| c["radius_mm"].as_f64().unwrap())
        .collect();
    assert!(radii.windows(2).all(|w| w[0] >= w[1]));
    assert!((radii[0] - 12.0).abs() < 1e-4);
    assert!((radii[1] - 8.0).abs() < 1e-4);
    assert!((radii[2] - 6.0).abs() < 1e-4);

    // --min-radius + --sense filters return exact functional bores without truncation.
    let bores = d.run(
        &[
            "inspect",
            "many.part",
            "--cylinders",
            "--min-radius",
            "5",
            "--sense",
            "concave",
            "--compact",
        ],
        0,
    );
    assert_eq!(bores["truncated"], false);
    let bore_list = bores["cylinders"].as_array().unwrap();
    assert_eq!(bore_list.len(), 2);
    assert!((bore_list[0]["radius_mm"].as_f64().unwrap() - 12.0).abs() < 1e-4);
    assert!((bore_list[1]["radius_mm"].as_f64().unwrap() - 8.0).abs() < 1e-4);
    assert!(bore_list.iter().all(|c| c["sense"] == "concave"));

    let bosses = d.run(
        &[
            "inspect",
            "many.part",
            "--cylinders",
            "--sense",
            "convex",
            "--compact",
        ],
        0,
    );
    let boss_list = bosses["cylinders"].as_array().unwrap();
    assert_eq!(boss_list.len(), 1);
    assert!((boss_list[0]["radius_mm"].as_f64().unwrap() - 6.0).abs() < 1e-4);

    // --min-area filters planes cleanly.
    let planes = d.run(
        &[
            "inspect",
            "many.part",
            "--planes",
            "--min-area",
            "5000",
            "--compact",
        ],
        0,
    );
    let plane_list = planes["planes"].as_array().unwrap();
    assert_eq!(plane_list.len(), 2);

    // Invalid filter values and combinations return E_USAGE.
    assert_eq!(
        d.run(&["inspect", "many.part", "--sense", "sideways"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(&["inspect", "many.part", "--min-radius", "-1"], 2)["errors"][0]["code"],
        "E_USAGE"
    );
    assert_eq!(
        d.run(
            &[
                "inspect",
                "many.part",
                "--exact",
                "--near",
                "0,0,0",
                "--radius",
                "5",
                "--min-radius",
                "2"
            ],
            2
        )["errors"][0]["code"],
        "E_USAGE"
    );
}
