//! Built-in canonical Partdown 2/3 syntax reference for `partup docs [TOPIC]`.

use serde_json::json;

pub struct DocTopic {
    pub topic: &'static str,
    pub summary: &'static str,
    pub syntax: &'static str,
    pub example: &'static str,
    pub notes: &'static str,
}

const TOPICS: &[DocTopic] = &[
    DocTopic {
        topic: "sketch",
        summary: "2D sketches on principal planes, named faces, or explicit frames",
        syntax: "sketch <name> on (xy|xz|yz[(offset)] | <feat>.<face> | <frame> | place(...)) { <id> = <profile> }",
        example: "partdown 2\npart \"Plate\" {\n  sketch base on xy {\n    outer = rect(60, 40)\n    bore = circle(d: 12)\n    plate = outer - bore\n  }\n  body = extrude(base, 10)\n}",
        notes: "2D profiles combine with `+` (union), `-` (difference), and `&` (intersection). Primitives: rect, circle(d:|r:), ellipse, ngon, polygon, slot, path, stroke, text, gear, import(\"file.svg\").",
    },
    DocTopic {
        topic: "path",
        summary: "2D closed/open paths with line, arc, and spline segments",
        syntax: "path([x0, y0], line([x, y]) | arc([x, y], through: [mx, my] | radius: r, way: cw|ccw | center: [cx, cy], way: cw|ccw) | spline([[x, y], ...]), ...)",
        example: "partdown 2\npart \"Cam\" {\n  sketch s on xy {\n    p = path([0, 0], line([30, 0]), arc([30, 20], radius: 10, way: ccw), line([0, 20]))\n  }\n  body = extrude(s, 5)\n}",
        notes: "Use `through:` (not `via:`) for three-point arcs. `radius:` and `center:` require `way: cw` or `way: ccw`. For `center:`, start and end must lie at equal distance from center.",
    },
    DocTopic {
        topic: "extrude",
        summary: "Linear extrusion of a 2D sketch profile",
        syntax: "<name> = extrude(<sketch>, [height:] <length>[, from: <len>][, down: true | both: true][, draft: <angle>])",
        example: "partdown 2\npart \"Block\" {\n  sketch plan on xy { a = rect(40, 20) }\n  body = extrude(plan, 10, draft: 5 deg)\n}",
        notes: "Use positive height with `down: true` or `both: true`. Named caps: `<feat>.start`, `<feat>.end`, `<feat>.top`, `<feat>.bottom`, `<feat>.sides`.",
    },
    DocTopic {
        topic: "cut",
        summary: "Subtractive extrude, revolve, loft, sweep, tube, skin, or imported tool",
        syntax: "<name> = cut(<sketch>[, depth: <len>][, from: <len>][, down: true | both: true][, draft: <angle>][, outside: true])",
        example: "partdown 2\npart \"Pocket\" {\n  sketch plan on xy { a = rect(40, 20) }\n  body = extrude(plan, 10)\n  sketch p on body.top { s = rect(16, 10) }\n  pocket = cut(p, depth: 5)\n}",
        notes: "Omit `depth:` for a through cut. Also supports `cut(loft: [...])`, `cut(along: ..., d: ...)`, `cut(import: \"tool.part\")`, `cut(above: xy(5))`, and `outside: true` to keep the intersection.",
    },
    DocTopic {
        topic: "revolve",
        summary: "Axisymmetric solid or cut of revolution",
        syntax: "<name> = revolve(<sketch>, axis: x|y|[dx, dy][, at: <len>][, angle: <angle>])",
        example: "partdown 2\npart \"Hub\" {\n  sketch prof on xz {\n    p = move(rect(10, 20), by: [15, 10])\n  }\n  hub = revolve(prof, axis: y)\n}",
        notes: "Profile must lie on one side of the revolution axis. Omit `angle:` for a full 360 deg turn.",
    },
    DocTopic {
        topic: "loft",
        summary: "Multi-section solid loft between two or more sketches",
        syntax: "<name> = loft([<sketch0>, <sketch1>, ...])",
        example: "partdown 2\npart \"Taper\" {\n  sketch a on xy { c = circle(d: 20) }\n  sketch b on xy(12) { c = circle(d: 10) }\n  body = loft([a, b])\n}",
        notes: "Two coaxial circular sections build an exact cylinder or cone; 3+ circular sections build a smooth rational C² NURBS surface with planar start/end caps.",
    },
    DocTopic {
        topic: "sweep",
        summary: "Sweep a 2D sketch along a 3D spine path, spatial spline, or helix",
        syntax: "<name> = sweep(<sketch>, along: [[x, y, z], ...][, bend: <r>])\n<name> = sweep(<sketch>, along: spline([[x, y, z], ...]))",
        example: "partdown 2\npart \"Rail\" {\n  sketch sec on xy { bar = rect(6, 3) }\n  rail = sweep(sec, along: [[0, 0, 0], [0, 0, 30], [24, 0, 30]], bend: 8)\n}",
        notes: "For circular pipes or helical coils, `tube(along: ..., d: ..., bend: ..., wall: ...)` is often more concise.",
    },
    DocTopic {
        topic: "tube",
        summary: "Circular pipe, bent tube, or helical spring along a 3D path",
        syntax: "<name> = tube(along: [[x, y, z], ...] | spline([...]) | helix(d: D, pitch: P, turns: N[, about: ...][, hand: left|right]), d: <diam>[, bend: <r>][, wall: <t>])",
        example: "partdown 2\npart \"Coil\" {\n  coil = tube(along: helix(d: 20, pitch: 5, turns: 4), d: 2)\n}",
        notes: "Add `wall:` for a hollow tube (non-helical). Use `cut(along: ..., d: ...)` to subtract a tubular channel.",
    },
    DocTopic {
        topic: "hole",
        summary: "Drilled, counterbored, or countersunk hole patterns on a planar face",
        syntax: "<name> = hole(<face>, at: [x, y] | [[x, y], ...] | row(...) | grid(...) | ring(...), d: <diam>[, depth: <len>][, counterbore_d: D, counterbore_depth: H][, countersink_d: D[, countersink_angle: A]])",
        example: "partdown 2\npart \"Flange\" {\n  sketch s on xy { disk = circle(d: 60) }\n  body = extrude(s, 10)\n  bolts = hole(body.top, at: ring(center: [0, 0], d: 40, count: 6), d: 5, counterbore_d: 9, counterbore_depth: 4)\n}",
        notes: "Omit `depth:` for a through-hole. Coordinates in `at:` are in the support face's 2D sketch frame.",
    },
    DocTopic {
        topic: "shell",
        summary: "Hollow a solid with constant normal wall thickness",
        syntax: "<name> = shell([open: <opening>[ + <opening>...], ]wall: <thickness>)",
        example: "partdown 2\npart \"Cup\" {\n  sketch s on xy { box = rect(40, 30) }\n  body = extrude(s, 20)\n  enclosure = shell(open: body.top, wall: 2)\n}",
        notes: "Omit `open:` for a closed hollow cavity. On conical and drafted walls, wall thickness is measured normal to the surface.",
    },
    DocTopic {
        topic: "fillet",
        summary: "Constant-radius, variable-radius, or full-round edge blends",
        syntax: "<name> = fillet(edges(<selector>), <radius>)\n<name> = fillet(edges(<selector>), [r0, r1], at: [p0, p1])\n<name> = fillet(between: [f1, f2], full: f_mid)",
        example: "partdown 2\npart \"Rounded\" {\n  sketch s on xy { a = rect(20, 10) }\n  body = extrude(s, 6)\n  f1 = fillet(edges(body.top), 1.5)\n}",
        notes: "Use `partup inspect FILE --edges --near X,Y,Z --radius R` to discover exact edge midpoints for `edges(near: ...)`. Inline indexed scalar sizes like `[1, 2][style]` are supported. Variable `[r0, r1], at: [p0, p1]` applies a linear law when `[p0, p1]` match an open edge's endpoints and piecewise stations otherwise (on a closed rim, `[r, r]` succeeds while unequal radii report unsupported piecewise arc blends).",
    },
    DocTopic {
        topic: "chamfer",
        summary: "Equal-distance, two-distance, or distance-angle edge chamfers",
        syntax: "<name> = chamfer(edges(<selector>), <dist>)\n<name> = chamfer(edges(<selector>), [d1, d2], along: <face>)\n<name> = chamfer(edges(<selector>), <dist>, angle: <angle>, along: <face>)",
        example: "partdown 2\npart \"Beveled\" {\n  sketch s on xy { a = rect(20, 10) }\n  body = extrude(s, 6)\n  c1 = chamfer(edges(body.top), 1)\n}",
        notes: "Combine edge sets with `+`, e.g. `let e = edges(a.top) + edges(b.top)`. Inline indexed scalar sizes like `[1, 2][style]` are supported.",
    },
    DocTopic {
        topic: "draft",
        summary: "Draft faces relative to a declared reference frame",
        syntax: "<name> = draft(<face>[ + <face>...], angle: <angle>, from: <frame_name>)",
        example: "partdown 2\npart \"Drafted\" {\n  sketch s on xy { a = rect(20, 10) }\n  body = extrude(s, 8)\n  frame neutral = place(origin: [0, 0, 0], z: [0, 0, 1])\n  d1 = draft(body.near([10, 0, 4]), angle: 3 deg, from: neutral)\n}",
        notes: "For drafted extrusions, you can also pass `draft: <angle>` directly to `extrude(...)` or `cut(...)`.",
    },
    DocTopic {
        topic: "place",
        summary: "Explicit 3D coordinate frames for sketches, imports, and drafts",
        syntax: "place(origin: [x, y, z], z: [nx, ny, nz][, x: [xx, xy, xz]])\nframe <name> = place(<face>, at: [u, v][, x: [xx, xy, xz]])",
        example: "partdown 2\npart \"Angled\" {\n  sketch s on place(origin: [0, 0, 10], z: [0, 1, 1], x: [1, 0, 0]) {\n    pad = circle(d: 12)\n  }\n  body = extrude(s, 6)\n}",
        notes: "`z:` defines the plane normal; optional `x:` defines local +X (projected orthogonal to `z`).",
    },
    DocTopic {
        topic: "edges",
        summary: "Edge selectors for fillet and chamfer operations",
        syntax: "edges(<feat>.<face> | <feat> | <feat>, circular | <feat_a>, <feat_b>[, convex|concave] | near: [x, y, z])",
        example: "partdown 2\npart \"EdgePick\" {\n  sketch s on xy { a = rect(20, 10) }\n  body = extrude(s, 6)\n  f = fillet(edges(near: [10, 0, 6]), 1)\n}",
        notes: "Selector misses report the 5 nearest edges with exact midpoints, curve kinds, lengths, and dihedral angles.",
    },
    DocTopic {
        topic: "faces",
        summary: "Named and witness-based face references",
        syntax: "<feat>.(top|bottom|start|end|right|left|front|back|sides|walls|floor)\n<feat>.near([x, y, z])\n<feat>.side(<profile>.<side>)",
        example: "partdown 2\npart \"FacePick\" {\n  sketch s on xy { a = rect(20, 10) }\n  body = extrude(s, 6)\n  sh = shell(open: body.near([0, 0, 6]), wall: 1.5)\n}",
        notes: "Points passed to `.near([x, y, z])` must lie strictly inside a single face (not on an edge). Missed `.near(...)` errors return nearest interior sample points.",
    },
    DocTopic {
        topic: "patterns",
        summary: "2D and 3D linear, circular, mirror, and grid patterns",
        syntax: "row(from: [x0, y0], to: [x1, y1], count: N)\ngrid(center: [x, y], count: [nx, ny], step: [dx, dy])\nring(center: [x, y], d: D, count: N[, start: A][, step: A])\nrepeat(<feat>, count: N, by: [dx, dy, dz])\nspin(<feat>, count: N, about: x|y|z[, step: A])\nmirror(<feat>, across: xy|xz|yz)",
        example: "partdown 2\npart \"Fins\" {\n  sketch base on xy { c = circle(d: 20) }\n  hub = extrude(base, 8)\n  sketch f on xy { fin = move(rect(8, 2), by: [12, 0]) }\n  blade = extrude(f, 8)\n  fins = spin(blade, count: 6, about: z)\n}",
        notes: "In sketches, use `repeat(shape, at: grid(...)|row(...)|ring(...))`, `move(shape, by: [dx, dy])`, `turn(shape, angle)`, and `mirror(shape, across: x|y)`.",
    },
    DocTopic {
        topic: "spread",
        summary: "Fill a 2D boundary region with a repeated pattern of shapes",
        syntax: "repeat(<shape>, at: spread(<boundary>, step: <len>[, margin: <len>][, stagger: true][, center: [x, y]]))",
        example: "partdown 2\npart \"Vent\" {\n  sketch vent on xy {\n    plate = rect(80, 50)\n    field = rect(70, 40)\n    holes = repeat(circle(d: 4), at: spread(field, step: 8, margin: 2, stagger: true))\n    out = plate - holes\n  }\n  body = extrude(vent, 3)\n}",
        notes: "Boundary can be any closed 2D profile expression (`rect`, `circle`, `path`, booleans, etc.). Also usable as `hole(..., at: spread(...))`.",
    },
    DocTopic {
        topic: "import",
        summary: "Import sibling .part, .step/.stp, .stl solids or .svg 2D profiles",
        syntax: "<name> = import(\"file.part\"[, params...][, origin: ...][, scale: s|[sx, sy, sz]])\n<name> = import(\"file.step\"[, thick: <len>[, side: inside|outside|both]][, origin: ...][, scale: s|[sx, sy, sz]])\n<profile> = import(\"logo.svg\"[, width: W | height: H][, at: [x, y]][, turn: A])",
        example: "partdown 2\npart \"Machined\" {\n  stock = import(\"blank.step\")\n  cutout = cut(import: \"tool.part\")\n}",
        notes: "Use `cut(import: \"tool.part\", outside: true)` to keep the intersection with an imported tool. Open STEP surface sheets can be thickened with `thick:` and optional `side: inside|outside|both`.",
    },
    DocTopic {
        topic: "skin",
        summary: "Thickened freeform surface skin over a point grid",
        syntax: "<name> = skin(<grid_points>, thick: <length>[, side: inside])",
        example: "partdown 3\npart \"Panel\" {\n  let g = [[[0, 0, 0], [10, 0, 0]], [[0, 10, 0], [10, 10, 0]]]\n  panel = skin(g, thick: 2 mm, side: inside)\n}",
        notes: "Supports planar parallelogram and smooth curved B-spline rectangular grids plus subsequent boolean cuts and holes. `side: inside` is supported on Partdown 3 planar skins.",
    },
    DocTopic {
        topic: "sculpt",
        summary: "Smooth SDF-blended organic solids (faceted output)",
        syntax: "<name> = sculpt([<primitive>, ...][, blend: <r>], detail: <h>)",
        example: "partdown 2\npart \"Organic\" {\n  body = sculpt([ball([0, 0, 0], d: 20), ball([14, 0, 0], d: 14)], blend: 3, detail: 2)\n}",
        notes: "Primitives include `ball([x, y, z], d: D)`, `limb([[x, y, z], ...], d: [...])`, and `slab(profile, h, on: xy[, round: r])`. Sculpts produce approximate faceted geometry.",
    },
    DocTopic {
        topic: "material",
        summary: "Part material, density, color, and manufacturing route metadata",
        syntax: "material \"<name>\" [(density: <val> (kg/m3|g/cm3|g/mm3), modulus: <val> (MPa|GPa), yield: <val> MPa, ultimate: <val> MPa)]\nmade by <process>(...)[ or made by <process>(...)]",
        example: "partdown 2\npart \"Bracket\" {\n  material \"6061-T6\" (density: 2.7 g/cm3, yield: 276 MPa)\n  made by machine\n  sketch s on xy { a = rect(20, 10) }\n  body = extrude(s, 5)\n}",
        notes: "Declaring `density:` enables automatic `density_kg_m3`, `mass_g`, and `mass_lb` reporting in `partup check`, `info`, and `build`.",
    },
    DocTopic {
        topic: "checks",
        summary: "Inline design assertions checked by `partup check` and `partup audit`",
        syntax: "check size.(x|y|z) <= <length>\ncheck min_wall >= <length>",
        example: "partdown 2\npart \"Guarded\" {\n  sketch s on xy { a = rect(40, 20) }\n  body = extrude(s, 10)\n  check size.x <= 100 mm\n  check min_wall >= 1.5 mm\n}",
        notes: "Also enforce thresholds from CLI with `partup check FILE --min-wall 1.5 --max-solids 1`.",
    },
    DocTopic {
        topic: "assembly",
        summary: "Multi-part assemblies with frames, joints, and relationships",
        syntax: "partdown 2\nassembly \"<name>\" {\n  use <inst> = part(\"file.part\"[, param: val][, copies: N][, mirror: xy|xz|yz])\n  frame <f> = place(origin: [x, y, z], z: [nx, ny, nz])\n  joint <j> = fixed|revolute|prismatic|cylindrical(parent, child[, same_way: true])\n}",
        example: "partdown 2\nassembly \"Demo\" {\n  use a = part(\"base.part\")\n  use b = part(\"lid.part\")\n  joint seat = fixed(a.mount, b.foot, same_way: true)\n}",
        notes: "Assemblies export a flat AP214 STEP snapshot in the declared pose.",
    },
    DocTopic {
        topic: "cli",
        summary: "High-leverage PartUp CLI commands, persistent session/daemon, and native MCP server",
        syntax: "partup check|info|inspect|survey|audit|heal|diff|build|render|session|daemon|mcp|docs ...",
        example: "partup build part.part --verify --render preview.png --view sheet --json --compact\npartup inspect part.part --edges --near 10,0,5 --radius 3 --json\npartup mcp\npartup session",
        notes: "Use `--json --compact` on one-shot commands for token-lean output, or use `partup mcp` (native stdio MCP) / `partup session` / `partup daemon` to keep incremental B-rep and STEP caches warm across edits.",
    },
];

pub fn topic_names() -> Vec<&'static str> {
    TOPICS.iter().map(|t| t.topic).collect()
}

pub fn find_topic(name: &str) -> Option<&'static DocTopic> {
    TOPICS
        .iter()
        .find(|t| t.topic.eq_ignore_ascii_case(name.trim()))
}

pub fn docs_payload_json(topic: Option<&str>) -> Result<serde_json::Value, String> {
    if let Some(name) = topic {
        let Some(entry) = find_topic(name) else {
            return Err(format!(
                "unknown docs topic '{name}'. Available topics: {}",
                topic_names().join(", ")
            ));
        };
        return Ok(json!({
            "ok": true,
            "command": "docs",
            "topic": entry.topic,
            "summary": entry.summary,
            "syntax": entry.syntax,
            "example": entry.example,
            "notes": entry.notes,
        }));
    }
    Ok(json!({
        "ok": true,
        "command": "docs",
        "topics": TOPICS.iter().map(|t| json!({
            "topic": t.topic,
            "summary": t.summary,
        })).collect::<Vec<_>>(),
    }))
}

pub fn print_docs(topic: Option<&str>, as_json: bool) -> Result<(), String> {
    if as_json {
        let payload = docs_payload_json(topic)?;
        println!("{payload}");
        return Ok(());
    }
    if let Some(name) = topic {
        let Some(entry) = find_topic(name) else {
            return Err(format!(
                "unknown docs topic '{name}'. Available topics: {}",
                topic_names().join(", ")
            ));
        };
        println!("{} — {}\n", entry.topic, entry.summary);
        println!("Syntax:\n  {}\n", entry.syntax.replace('\n', "\n  "));
        println!("Example:\n  {}\n", entry.example.replace('\n', "\n  "));
        println!("Notes:\n  {}", entry.notes);
        return Ok(());
    }
    println!("PartUp canonical Partdown 2/3 syntax topics (run `partup docs <TOPIC>`):\n");
    for t in TOPICS {
        println!("  {:<10} {}", t.topic, t.summary);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_partdown_doc_examples_parse_and_compile_cleanly() {
        for entry in TOPICS {
            if entry.topic == "cli" {
                continue;
            }
            let header = partup::document_header(entry.example)
                .unwrap_or_else(|e| panic!("topic '{}' header failed: {e}", entry.topic));
            if header.kind == partup::DocumentKind::Part {
                let parsed = partup::parse(entry.example)
                    .unwrap_or_else(|e| panic!("topic '{}' parse failed: {e}", entry.topic));
                if entry.topic != "import" {
                    partup::compile(&parsed, &Default::default())
                        .unwrap_or_else(|e| panic!("topic '{}' compile failed: {e}", entry.topic));
                }
            } else if header.kind == partup::DocumentKind::Assembly {
                // Create minimal sibling parts in a temp dir so the assembly doc example compiles end-to-end.
                let dir = std::env::temp_dir().join(format!(
                    "partup-cli-docs-asm-{}-{}",
                    std::process::id(),
                    entry.topic
                ));
                let _ = std::fs::remove_dir_all(&dir);
                std::fs::create_dir_all(&dir).unwrap();
                std::fs::write(
                    dir.join("base.part"),
                    "partdown 2\npart \"Base\" {\n  sketch s on xy { a = rect(10, 10) }\n  b = extrude(s, 5)\n  frame mount = place(b.top, at: [0, 0])\n}\n",
                )
                .unwrap();
                std::fs::write(
                    dir.join("lid.part"),
                    "partdown 2\npart \"Lid\" {\n  sketch s on xy { a = rect(10, 10) }\n  b = extrude(s, 2)\n  frame foot = place(b.bottom, at: [0, 0])\n}\n",
                )
                .unwrap();
                let asm_path = dir.join("demo.asm");
                std::fs::write(&asm_path, entry.example).unwrap();
                let res = partup::compile_assembly(entry.example, &asm_path);
                let _ = std::fs::remove_dir_all(&dir);
                res.unwrap_or_else(|e| {
                    panic!("topic '{}' assembly compile failed: {e}", entry.topic)
                });
            }
        }
    }
}
