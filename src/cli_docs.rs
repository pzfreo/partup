//! Built-in canonical Partdown 2/3 syntax reference for `partup docs [TOPIC]`.

use serde_json::json;

pub struct DocTopic {
    pub topic: &'static str,
    pub summary: &'static str,
    pub syntax: &'static str,
    pub example: &'static str,
    pub notes: &'static str,
}

pub const MAX_DOCS_BATCH_TOPICS: usize = 32;

/// Compact canonical Partdown 2/3 quick-reference embedded in MCP `initialize.result.instructions` (#267).
pub const MCP_QUICK_REFERENCE: &str = "\
PartUp Partdown 2/3 CAD MCP server (persistent B-rep prefix, component & STEP caches).
Tools: build_verify_render | inspect | diff | docs | crop_image | assembly_contract | assembly_integrate | scaffold_stubs.
Ref: docs(topic: \"cheatsheet\"|\"mechanisms\") or docs(topics: [\"fillet\", \"edges\"]).

STRUCTURE & METADATA (comments use `//`)
  partdown 2   // or `partdown 3` (unit-inferred params, `inch`, inline `skin(..., side: inside)`)
  part \"Name\" {
    param w: length = 40 in 10..200   let r = w / 4   // units: mm,cm,m,deg,rad,g,kg (V3: inch)
    material \"6061-T6\" (density: 2.7 g/cm3, yield: 276 MPa)
    check size.x <= 100 mm   check min_wall >= 1.5 mm
  }

SKETCH & 2D PATHS
  sketch s on xy|xz|yz(off)|feat.top|place(origin:[x,y,z], z:[nx,ny,nz][, x:[...]]) {
    a = rect(40, 20)  b = circle(d: 12)  c = ellipse(20, 10)  d = ngon(6, across: 14)
    e = slot(from: [-6, 0], to: [6, 0], width: 6)
    p = path([0,0], line([20,0]), arc([20,10], radius: 5, way: ccw), arc([0,10], through: [10,14]))
    out = (a + b) - c & d    // + union, - diff, & intersection; move/turn/mirror/repeat
  }

3D OPERATIONS & FINISHES
  extrude(s, h[, from: z0][, down: true|both: true][, draft: 3 deg])
  cut(s[, depth: d][, from: z0][, down: true|both: true][, outside: true])  // omit depth = through
  revolve(s, axis: x|y[, at: pos][, angle: a])   loft([s0, s1, ...])
  sweep(s, along: [[x,y,z],...]|spline([...])[, bend: r])  tube(along: ..., d: D[, bend: r][, wall: t])
  hole(feat.top, at: [x,y]|ring(...)|grid(...)|row(...), d: D[, depth: H][, counterbore_d: ..., counterbore_depth: ...])
  shell([open: feat.top + ..., ]wall: t)   draft(feat.near([...]), angle: a, from: frame_name)
  fillet(edges(sel), r)   chamfer(edges(sel), d)   repeat/spin/mirror(feat, ...)   import(\"a.part\"|\"a.step\")

SELECTORS
  Faces: feat.top|bottom|start|end|sides|walls|floor | feat.near([x,y,z]) | feat.side(prof.top|edge[0])
  Edges: edges(feat.top | feat | feat, circular | feat_a, feat_b[, convex|concave] | near: [x,y,z])

TOP 5 GOTCHAS
  1. 3-pt arcs use `through:` (NOT `via:`); `radius:`/`center:` need `way: cw|ccw`.
  2. 2D intersection is `&` (NOT `*`); comments are `//` (NOT `#`).
  3. Omit `depth:` for through-cuts/holes; use positive heights with `down: true`/`both: true`.
  4. `.near([x,y,z])` must lie inside one face; use inspect(edges:true, near:...) for midpoints.
  5. Use `crop_image` (`box_norm` + `grid_overlay: true`) to zoom into dense renders.";

const TOPICS: &[DocTopic] = &[
    DocTopic {
        topic: "cheatsheet",
        summary: "Compact canonical Partdown 2/3 syntax cheatsheet (~95% of everyday modeling)",
        syntax: "\
// 1. DOCUMENT HEADER, PARAMETERS & METADATA
partdown 2                          // or `partdown 3` (adds unit-inferred params, `inch`, inline skin/cut(skin:), tube(spline))
part \"PartName\" {
  param w: length = 60 in 20..200   // Partdown 2: typed param with optional `in min..max`
  // Partdown 3 also accepts: param w = 60 mm in 20..200 mm (units: mm, cm, m, inch, deg, rad, g, kg)
  let half = w / 2                  // local binding (math: +, -, *, /, sin, cos, sqrt, abs, min, max)
  material \"6061-T6\" (density: 2.7 g/cm3, modulus: 69 GPa, yield: 276 MPa)
  made by machine                   // or: made by laser_cut then bend then weld or made by stamp then coat
  check size.x <= 120 mm            // inline design assertions verified by check/audit/MCP
  check min_wall >= 1.5 mm
}

// 2. FRAMES & SKETCH PLANES
frame f = place(origin: [0, 0, 10], z: [0, 0, 1], x: [1, 0, 0])
frame g = place(body.top, at: [10, 0])
sketch s on xy { ... }              // planes: xy, xz, yz, xy(15), body.top, f, place(...)

// 3. 2D SKETCH PRIMITIVES, PATHS & TRANSFORMS
rect(w, h[, corner: r])             circle(d: 20)  |  circle(r: 10)
ellipse(w, h)                       ngon(6, across: 16)
slot(from: [-6, 0], to: [6, 0], width: 6)
polygon([[0,0], [20,0], [10,15]])   stroke([[0,0], [20,0], [20,10]], width: 3)
text(\"A1\", height: 8, font: sans, at: [0, 0], align: center)
import(\"logo.svg\", width: 20, at: [0, 0], turn: 0 deg)
path([x0, y0],
  line([x1, y1]),
  arc([x2, y2], through: [mx, my]),             // 3-point arc (use `through:`, NOT `via:`)
  arc([x3, y3], radius: 6, way: ccw),           // radius arc (requires `way: cw|ccw`)
  arc([x4, y4], center: [cx, cy], way: cw),     // center arc (equal start/end radius)
  spline([[x5, y5], [x6, y6]])
)
move(p, by: [dx, dy])   turn(p, 45 deg)   mirror(p, across: x|y)
repeat(p, at: row(from: [0,0], to: [30,0], count: 4))
repeat(p, at: grid(center: [0,0], count: [3,2], step: [12,10]))
repeat(p, at: ring(center: [0,0], d: 40, count: 6, start: 0 deg))
repeat(p, at: spread(boundary, step: 8, margin: 2, stagger: true))
out = (a + b) - c & d               // + union, - difference, & intersection (NOT *)

// 4. 3D SOLID FEATURES & CUTS
body  = extrude(s, 12[, from: 2][, down: true | both: true][, draft: 5 deg])
pock  = cut(s[, depth: 5][, from: 0][, down: true | both: true][, draft: 3 deg][, outside: true])
hub   = revolve(s, axis: x|y|[dx,dy][, at: 0][, angle: 360 deg])
taper = loft([s0, s1, s2])          // 2 coaxial circles = exact cone/cyl; 3+ = smooth C2 NURBS
rail  = sweep(s, along: [[0,0,0], [0,0,20], [20,0,20]], bend: 6)
curve = sweep(s, along: spline([[0,0,0], [0,5,15], [10,0,30]]))
pipe  = tube(along: [[0,0,0], [0,0,25], [20,0,25]], d: 8, bend: 6, wall: 1.5)
coil  = tube(along: helix(d: 20, pitch: 5, turns: 4), d: 2)
bolts = hole(body.top, at: ring(center: [0,0], d: 36, count: 6), d: 4.5,
             depth: 10, counterbore_d: 8, counterbore_depth: 4)
cup   = shell(open: body.top, wall: 2)          // omit `open:` for closed internal cavity
panel = skin(grid_3d, thick: 2 mm)              // Partdown 3 also accepts `, side: inside`
stock = import(\"blank.step\"[, scale: 1][, origin: ...])
sub   = cut(import: \"tool.part\"[, outside: true])

// 5. FINISHES, DRAFT & 3D PATTERNS
f1 = fillet(edges(body.top), 1.5)
f2 = fillet(edges(near: [10, 0, 12]), [1, 2], at: [[10, -5, 12], [10, 5, 12]])
f3 = fillet(between: [f_left, f_right], full: f_top)
c1 = chamfer(edges(body.bottom), 1)             // or [d1, d2], along: face | d, angle: A, along: face
d1 = draft(body.near([20, 0, 6]), angle: 3 deg, from: f)
p1 = repeat(fin, count: 4, by: [10, 0, 0])
p2 = spin(fin, count: 6, about: z[, step: 60 deg])
p3 = mirror(lug, across: yz)

// 6. FACE & EDGE SELECTORS
Faces: feat.top | .bottom | .start | .end | .right | .left | .front | .back | .sides | .walls | .floor
       feat.near([x, y, z])   (point strictly inside one face)    feat.side(profile.top | profile.edge[0])
Edges: edges(feat.top) | edges(feat) | edges(feat, vertical|horizontal|circular) | edges(a, b, convex|concave)
       edges(near: [x, y, z])   |   combine with `+`: edges(a.top) + edges(b.top)

// 7. ASSEMBLIES
assembly \"Unit\" {
  use base = part(\"base.part\", w: 60)
  use lid  = part(\"lid.part\", mirror: yz)       // add `copies: N` with a frame set (e.g. `base.mounts`)
  joint j1 = fixed(base.mount, lid.foot, same_way: true)
}

// 8. COMMON GOTCHAS
- 3-point arc uses `through:` (not `via:`); `radius:` / `center:` require `way: cw|ccw`.
- 2D intersection is `&` (not `*`); comments are `//` (not `#`).
- Omit `depth:` on `cut(...)` and `hole(...)` for through features.
- `.near([x,y,z])` must avoid edges/vertices; query `inspect --edges --near X,Y,Z --radius R`.
- Batch multiple cards: `partup docs fillet edges shell` or MCP `docs(topics: [\"fillet\", \"edges\"])`.",
        example: "partdown 2\npart \"Bracket\" {\n  param w: length = 50 in 30..100\n  material \"6061-T6\" (density: 2.7 g/cm3)\n  sketch base on xy {\n    outer = rect(w, 30)\n    slot_cut = slot(from: [-6, 0], to: [6, 0], width: 6)\n    prof = outer - slot_cut\n  }\n  body = extrude(base, 10)\n  bolts = hole(body.top, at: row(from: [-18, 0], to: [18, 0], count: 2), d: 5)\n  r1 = fillet(edges(body.top), 1.5)\n  check size.x <= 100 mm\n  check min_wall >= 2 mm\n}",
        notes: "Use `partup docs <TOPIC>` or MCP `docs(topics: [...])` for detailed examples of any individual feature.",
    },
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
        notes: "Profile must lie on one side of the revolution axis. Omit `angle:` for a full 360 deg turn. A translated in-plane line `axis: [[u0,v0],[u1,v1]]` supports full turns only, without a separate `at:`.",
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
        notes: "Omit `depth:` for a through-hole. Coordinates in `at:` are in the support face's 2D sketch frame. Use `thread: \"M4\"` (ISO metric coarse `M1`–`M64`, metric fine `M<D>x<P>`, or Unified fractional e.g. `1/4-20`, `3/4-16`, with optional class/hand suffixes) in place of `d:` for tapping-drill pilots and AP242 semantic thread export.",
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
        syntax: "edges(<feat>.<face> | <feat> | <feat>, vertical|horizontal|circular | <feat_a>, <feat_b>[, convex|concave] | near: [x, y, z])",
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
        notes: "Assemblies export a flat AP214 STEP snapshot in the declared pose. See `partup docs mechanisms` for gears, frame normals, leadscrews, and pin-slot closures.",
    },
    DocTopic {
        topic: "mechanisms",
        summary: "AI recipe card for multi-part mechanisms: contracts, frame normals, gears, leadscrews, and pin-slots",
        syntax: "\
// 1. TOP-DOWN .ASM-FIRST CONTRACT WORKFLOW
//   a) Author sys.asm with master params, `use` components, joints/closures, and checks.
//   b) Inspect contract: `partup inspect sys.asm --contract --json` (or MCP `assembly_contract`).
//   c) Generate compiling stubs: `partup new --stubs sys.asm` (or MCP `scaffold_stubs`).
//   d) Wrap COTS STEP parts with mounting/bore/shaft frames: `partup new m.part --wrap m.step`.
//   e) Replace each stub with feature-anchored geometry; iterate via `assembly_integrate` / `check`.
//
// 2. `same_way` FRAME-NORMAL RULE (MOST COMMON ASSEMBLY BUG)
//   Feature frames (`body.top`, `body.bottom`, `axis(bore, at: plate.top)`) point +Z OUTWARD
//   from solid material into free space.
//   - Flush face-to-face mating (e.g. lid.bottom onto box.top): normals OPPOSE -> `same_way: false` (default).
//   - Coaxial stacking in the same axial direction (shaft in bore, gear on pin, hinge stack):
//     normals ALIGN -> `same_way: true`.
//
// 3. FEATURE-ANCHORED FRAMES (AVOID MAGIC COORDINATES)
//   frame seat   = place(body.top, at: [x, y])       // single frame anchored to face +Z normal
//   frame bore_f = axis(bore, at: plate.top)         // single frame for sketch-cut bore;
//                                                    // indexed set `part.bore_f[0]` (or `copies: N`)
//                                                    // when `bore` is a `hole(...)` feature
//
// 4. EXTERNAL SPUR-GEAR MESHING & UNIVERSAL TOOTH PHASE ALIGNMENT
//   Pitch radius: r = m * z / 2    Center distance: cd = m * (z1 + z2) / 2
//   `gear(z, module: m[, backlash: b][, pressure_angle: a][, turn: t][, shift: x][, cone: c][, arcs: true|false])`
//   - `arcs: true` (default in Partdown 3; opt-in in Partdown 2) emits exact circular tip/root arcs and
//     4-arc G1 involute flanks (supporting 3..=128 teeth including low-tooth pinions).
//   - `arcs: false` (default in Partdown 2) emits polygonal chords with undercut limit
//     z * sin(pressure_angle)^2 >= 2*(1-x) (z >= 18 at default 20 deg; z >= 12 at 25 deg).
//   `gear(...)` centers tooth 0 on +X and valley 0 at +180 deg / z.
//   To place valley 0 on world -X facing gear 1's tooth 0 (+X) for BOTH even and odd `z2`,
//   set `phase_b = 180 deg + 180 deg / z2` via `offset_b` on the follower joint:
//     let phase_b = 180 deg + 180 deg / z2
//     joint drive  = revolute(carrier.shaft_a, g1.hub, same_way: true, limit: 0..360 deg, at: 0 deg)
//     joint driven = revolute(carrier.shaft_b, g2.hub, same_way: true,
//       follows: drive, ratio: -z1 / z2,
//       offset_b: place(origin: [0, 0, 0], z: [0, 0, 1], x: [cos(phase_b), sin(phase_b), 0]))
//
// 5. ROTARY<->LINEAR, HELICAL & PIN-SLOT CLOSURES
//   Leadscrew / rack-and-pinion:
//     joint slide = prismatic(base.rail, nut.seat, same_way: true, follows: drive, per_turn: 4 mm)
//   Helical screw motion:
//     joint screw = cylindrical(base.boss, bolt.shank, same_way: true, pitch: 2 mm, at: 180 deg)
//   Pin-in-slot closure (verified geometrically after joint tree solves):
//     close guide = pin_slot(lever.slot_f, carriage.pin_f, same_way: true)
//     // Requires a through-slot aligned on `slot_f.x` straddling origin and a convex cylindrical pin on `pin_f.z`.
//
// 6. EXPLICIT RUNNING CLEARANCES & ASSERTIONS
//   Radial/axial running gaps: 0.15..0.25 mm (3D print), 0.02..0.05 mm (machined).
//   Offset gears/levers axially off carrier plates (`offset_a: place(origin: [0, 0, gap], ...)`)
//   so parts clear both radially and axially:
//     check no_collisions()
//     check clearance(carrier, g1) >= 0.2 mm
//     check clearance(g1, g2) >= 0.05 mm",
        example: "partdown 2\nassembly \"GearPair\" {\n  param m: length = 2 in 1..4\n  param z1: count = 18 in 18..40\n  param z2: count = 24 in 18..60\n  param gap: length = 0.25 in 0.1..0.5\n  let cd = m * (z1 + z2) / 2\n  let phase_b = 180 deg + 180 deg / z2\n  use carrier = part(\"gear_carrier.part\", cd: cd)\n  use g1 = part(\"spur_gear.part\", teeth: z1, m: m)\n  use g2 = part(\"spur_gear.part\", teeth: z2, m: m)\n  joint drive = revolute(carrier.shaft_a, g1.hub, same_way: true,\n    offset_a: place(origin: [0, 0, gap], z: [0, 0, 1], x: [1, 0, 0]),\n    limit: 0..360 deg, at: 15 deg)\n  joint driven = revolute(carrier.shaft_b, g2.hub, same_way: true,\n    offset_a: place(origin: [0, 0, gap], z: [0, 0, 1], x: [1, 0, 0]),\n    offset_b: place(origin: [0, 0, 0], z: [0, 0, 1], x: [cos(phase_b), sin(phase_b), 0]),\n    follows: drive, ratio: -z1 / z2)\n  check no_collisions()\n}",
        notes: "See bundled working examples `examples/gear_stage.asm` and `examples/actuator.asm`. Use `partup new --stubs FILE.asm` to scaffold missing `.part` contracts and `partup new OUT.part --wrap COTS.step` for off-the-shelf STEP parts.",
    },
    DocTopic {
        topic: "edit",
        summary: "Direct face editing: offset, move, and delete faces on solids or imported STEPs",
        syntax: "<name> = offset(<face>[ + <face>...], by: <length>)\n<name> = move(<face>[ + <face>...], by: [dx, dy, dz])\n<name> = delete(<face>[ + <face>...])",
        example: "partdown 2\npart \"Edited\" {\n  sketch s on xy { a = rect(30, 20) }\n  body = extrude(s, 10)\n  grown = offset(body.top, by: 4)\n}",
        notes: "Use `.near([x, y, z])` to target individual faces of imported STEP solids (query coordinates with `partup inspect FILE --planes --cylinders`). `delete(...)` removes a feature's faces (such as a boss, pocket, or fillet) and heals surrounding faces.",
    },
    DocTopic {
        topic: "cli",
        summary: "High-leverage PartUp CLI commands, watch mode, shell completions, and native MCP server",
        syntax: "partup new|check|info|inspect|survey|audit|heal|diff|build|render|completions|session|daemon|mcp|docs ...",
        example: "partup new bracket.part\npartup check bracket.part --watch\npartup build part.part --verify --out sheet:sheet.png --out lineart:lineart.png --json --compact\npartup render model.step --out sheet:s.png --out bottom:b.png --info --audit --json --compact\npartup completions zsh\npartup mcp",
        notes: "All `--json` commands accept `--compact` and `--flag=value` syntax. Use `--limit N` on `inspect`/`survey`/`diff`, repeatable `--out VIEW:PATH` on `render`/`build` for single-pass multi-view output, `--watch` on `check`/`build`/`render`, or `partup mcp`/`session`/`daemon` for warm caches.",
    },
];

const TOPIC_ALIASES: &[(&str, &str)] = &[
    ("delete", "edit"),
    ("move", "edit"),
    ("offset", "edit"),
    ("face_edit", "edit"),
    ("direct", "edit"),
    ("mirror", "patterns"),
    ("repeat", "patterns"),
    ("spin", "patterns"),
    ("pattern", "patterns"),
    ("array", "patterns"),
    ("grid", "patterns"),
    ("ring", "patterns"),
    ("row", "patterns"),
    ("sweeps", "sweep"),
    ("pipe", "sweep"),
    ("holes", "hole"),
    ("bore", "hole"),
    ("thread", "hole"),
    ("counterbore", "hole"),
    ("countersink", "hole"),
    ("fillets", "fillet"),
    ("round", "fillet"),
    ("blend", "fillet"),
    ("chamfers", "chamfer"),
    ("bevel", "chamfer"),
    ("sketches", "sketch"),
    ("profile", "sketch"),
    ("rect", "sketch"),
    ("circle", "sketch"),
    ("slot", "sketch"),
    ("arc", "path"),
    ("face", "faces"),
    ("edge", "edges"),
    ("check", "checks"),
    ("frame", "place"),
    ("frames", "place"),
    ("imports", "import"),
    ("step", "import"),
    ("svg", "import"),
    ("stl", "import"),
    ("assemblies", "assembly"),
    ("joint", "assembly"),
    ("joints", "assembly"),
    ("mechanism", "mechanisms"),
    ("gears", "mechanisms"),
    ("gearbox", "mechanisms"),
    ("linkages", "mechanisms"),
    ("linkage", "mechanisms"),
    ("actuators", "mechanisms"),
    ("materials", "material"),
    ("density", "material"),
    ("mass", "material"),
    ("cheat", "cheatsheet"),
    ("reference", "cheatsheet"),
    ("syntax", "cheatsheet"),
    ("quick", "cheatsheet"),
];

pub fn topic_names() -> Vec<&'static str> {
    TOPICS.iter().map(|t| t.topic).collect()
}

pub fn find_topic(name: &str) -> Option<&'static DocTopic> {
    let trimmed = name.trim();
    if let Some(entry) = TOPICS
        .iter()
        .find(|t| t.topic.eq_ignore_ascii_case(trimmed))
    {
        return Some(entry);
    }
    let canonical = TOPIC_ALIASES
        .iter()
        .find(|(alias, _)| alias.eq_ignore_ascii_case(trimmed))
        .map(|(_, target)| *target)?;
    TOPICS.iter().find(|t| t.topic == canonical)
}

pub fn docs_payload_json(topic: Option<&str>) -> Result<serde_json::Value, String> {
    if let Some(name) = topic {
        let Some(entry) = find_topic(name) else {
            let names = topic_names();
            let suggestion = crate::cli_style::did_you_mean_suffix(name, names.iter().copied());
            return Err(format!(
                "unknown docs topic '{name}'{suggestion}. Available topics: {}",
                names.join(", ")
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

pub fn resolve_topics(names: &[&str]) -> Result<Vec<&'static DocTopic>, String> {
    if names.len() > MAX_DOCS_BATCH_TOPICS {
        return Err(format!(
            "too many docs topics requested ({}; max {MAX_DOCS_BATCH_TOPICS})",
            names.len()
        ));
    }
    let mut entries = Vec::with_capacity(names.len());
    for &raw in names {
        let Some(entry) = find_topic(raw) else {
            let all = topic_names();
            let suggestion = crate::cli_style::did_you_mean_suffix(raw, all.iter().copied());
            return Err(format!(
                "unknown docs topic '{raw}'{suggestion}. Available topics: {}",
                all.join(", ")
            ));
        };
        if !entries.iter().any(|e: &&DocTopic| e.topic == entry.topic) {
            entries.push(entry);
        }
    }
    Ok(entries)
}

pub fn docs_batch_payload_json(topics: &[&str]) -> Result<serde_json::Value, String> {
    if topics.is_empty() {
        return docs_payload_json(None);
    }
    let entries = resolve_topics(topics)?;
    Ok(json!({
        "ok": true,
        "command": "docs",
        "topics": entries.iter().map(|entry| json!({
            "topic": entry.topic,
            "summary": entry.summary,
            "syntax": entry.syntax,
            "example": entry.example,
            "notes": entry.notes,
        })).collect::<Vec<_>>(),
    }))
}

pub fn print_docs(topics: &[&str], as_json: bool) -> Result<(), String> {
    if as_json {
        let payload = match topics {
            [] => docs_payload_json(None)?,
            [single] => docs_payload_json(Some(single))?,
            many => docs_batch_payload_json(many)?,
        };
        println!("{payload}");
        return Ok(());
    }
    let style = crate::cli_style::Style::stdout();
    if topics.is_empty() {
        println!(
            "{}\n",
            style.bold(
                "PartUp canonical Partdown 2/3 syntax topics (run `partup docs <TOPIC>...`):"
            )
        );
        for t in TOPICS {
            println!(
                "  {} {}",
                style.cyan(&format!("{:<12}", t.topic)),
                t.summary
            );
        }
        return Ok(());
    }
    let entries = resolve_topics(topics)?;
    for (idx, entry) in entries.iter().enumerate() {
        if idx > 0 {
            println!("\n{}\n", style.dim(&"─".repeat(60)));
        }
        println!("{} — {}\n", style.bold_cyan(entry.topic), entry.summary);
        println!(
            "{}\n  {}\n",
            style.bold("Syntax:"),
            entry.syntax.replace('\n', "\n  ")
        );
        println!(
            "{}\n  {}\n",
            style.bold("Example:"),
            entry.example.replace('\n', "\n  ")
        );
        println!("{}\n  {}", style.bold("Notes:"), entry.notes);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mcp_quick_reference_is_compact_and_complete() {
        assert!(
            MCP_QUICK_REFERENCE.len() >= 1000 && MCP_QUICK_REFERENCE.len() < 2500,
            "expected MCP_QUICK_REFERENCE between 1000 and 2500 bytes, got {}",
            MCP_QUICK_REFERENCE.len()
        );
        for needle in [
            "partdown 2",
            "cheatsheet",
            "through:",
            "way: cw|ccw",
            "crop_image",
            "edges(",
            ".near(",
            "check min_wall",
        ] {
            assert!(
                MCP_QUICK_REFERENCE.contains(needle),
                "MCP_QUICK_REFERENCE missing '{needle}'"
            );
        }
    }

    #[test]
    fn docs_batch_and_cheatsheet_resolve_cleanly() {
        let sheet = docs_payload_json(Some("cheatsheet")).expect("cheatsheet topic");
        assert_eq!(sheet["topic"], "cheatsheet");
        assert!(sheet["syntax"].as_str().unwrap().lines().count() >= 50);

        let batch =
            docs_batch_payload_json(&["fillet", "edges", "FILLET", "shell"]).expect("batch docs");
        let arr = batch["topics"].as_array().unwrap();
        assert_eq!(arr.len(), 3, "duplicates should be collapsed in order");
        assert_eq!(arr[0]["topic"], "fillet");
        assert_eq!(arr[1]["topic"], "edges");
        assert_eq!(arr[2]["topic"], "shell");
        assert!(arr[0]["syntax"].is_string());

        let err = docs_batch_payload_json(&["fillet", "nope"]).unwrap_err();
        assert!(err.contains("unknown docs topic 'nope'"));
    }

    #[test]
    fn docs_aliases_are_unique_disjoint_and_deduplicated() {
        use std::collections::HashSet;
        let canonical: HashSet<&str> = topic_names().into_iter().collect();
        let mut seen = HashSet::new();
        for &(alias, target) in TOPIC_ALIASES {
            assert!(
                seen.insert(alias),
                "duplicate alias '{alias}' in TOPIC_ALIASES"
            );
            assert!(
                !canonical.contains(alias),
                "alias '{alias}' collides with canonical topic name"
            );
            assert!(
                canonical.contains(target),
                "alias '{alias}' points to unknown target '{target}'"
            );
            let resolved = find_topic(alias).expect("alias resolves");
            assert_eq!(resolved.topic, target);
        }
        assert_eq!(find_topic("arc").unwrap().topic, "path");
        let dedup = resolve_topics(&["delete", "move", "offset", "edit"]).unwrap();
        assert_eq!(dedup.len(), 1);
        assert_eq!(dedup[0].topic, "edit");
    }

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
                std::fs::write(
                    dir.join("gear_carrier.part"),
                    "partdown 2\npart \"Carrier\" {\n  param cd: length = 42\n  sketch s on xy { p = move(rect(cd + 16, 16), by: [cd / 2, 0]) }\n  plate = extrude(s, 4)\n  frame shaft_a = place(plate.top, at: [0, 0])\n  frame shaft_b = place(plate.top, at: [cd, 0])\n}\n",
                )
                .unwrap();
                std::fs::write(
                    dir.join("spur_gear.part"),
                    "partdown 2\npart \"Gear\" {\n  param teeth: count = 18\n  param m: length = 2\n  sketch s on xy { g = gear(teeth, module: m, backlash: 0.2) - circle(d: 6) }\n  body = extrude(s, 6)\n  frame hub = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])\n}\n",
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
