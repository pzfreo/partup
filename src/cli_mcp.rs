//! Native zero-dependency stdio MCP (Model Context Protocol) server (`partup mcp`)
//! backed by [`crate::cli_session::SessionEngine`] (#243).

use crate::cli_session::{SessionEngine, read_bounded_line};
use serde_json::{Value, json};
use std::io::{self, BufRead, BufReader, Read, Write};

const MAX_MCP_FRAME_BYTES: usize = 64 * 1024 * 1024;
const MAX_HEADER_LINES: usize = 32;
const DEFAULT_PROTOCOL_VERSION: &str = "2024-11-05";
const SUPPORTED_PROTOCOL_VERSIONS: &[&str] = &["2024-11-05"];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Framing {
    Newline,
    ContentLength,
}

fn is_header_line(trimmed: &str) -> bool {
    if trimmed.starts_with('{') || trimmed.starts_with('[') {
        return false;
    }
    let Some((name, _)) = trimmed.split_once(':') else {
        return false;
    };
    !name.is_empty()
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
}

fn parse_content_length_value(val: &str) -> io::Result<usize> {
    let n: usize = val.trim().parse().map_err(|_| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid Content-Length header value",
        )
    })?;
    if n > MAX_MCP_FRAME_BYTES {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "MCP Content-Length exceeds maximum frame size",
        ));
    }
    Ok(n)
}

fn read_mcp_message<R: BufRead>(reader: &mut R) -> io::Result<Option<(String, Framing)>> {
    loop {
        let Some(first) = read_bounded_line(reader, MAX_MCP_FRAME_BYTES)? else {
            return Ok(None);
        };
        let trimmed = first.trim();
        if trimmed.is_empty() {
            continue;
        }
        // Support optional LSP/Content-Length framing (with headers in any order)
        // as well as standard MCP newline-delimited JSON.
        if is_header_line(trimmed) {
            let mut content_len: Option<usize> = None;
            if let Some(rest) = strip_ascii_prefix_ignore_case(trimmed, "content-length:") {
                content_len = Some(parse_content_length_value(rest)?);
            }
            let mut header_count = 1usize;
            loop {
                let Some(hdr) = read_bounded_line(reader, 8192)? else {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "unexpected EOF inside MCP headers",
                    ));
                };
                let h = hdr.trim();
                if h.is_empty() {
                    break;
                }
                header_count += 1;
                if header_count > MAX_HEADER_LINES {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "too many MCP header lines",
                    ));
                }
                if let Some(val) = strip_ascii_prefix_ignore_case(h, "content-length:") {
                    if content_len.is_some() {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "duplicate Content-Length header",
                        ));
                    }
                    content_len = Some(parse_content_length_value(val)?);
                }
            }
            let Some(len) = content_len else {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "missing Content-Length header",
                ));
            };
            // Grow incrementally so a spoofed header cannot allocate 64 MiB upfront.
            let mut body = Vec::new();
            reader.by_ref().take(len as u64).read_to_end(&mut body)?;
            if body.len() != len {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "unexpected EOF inside MCP message body",
                ));
            }
            let text = String::from_utf8(body)
                .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
            return Ok(Some((text, Framing::ContentLength)));
        }
        return Ok(Some((trimmed.to_owned(), Framing::Newline)));
    }
}

fn strip_ascii_prefix_ignore_case<'a>(s: &'a str, prefix: &str) -> Option<&'a str> {
    debug_assert!(prefix.is_ascii());
    if s.as_bytes()
        .get(..prefix.len())
        .is_some_and(|b| b.eq_ignore_ascii_case(prefix.as_bytes()))
    {
        Some(&s[prefix.len()..])
    } else {
        None
    }
}

fn write_mcp_message<W: Write>(
    writer: &mut W,
    payload: &Value,
    framing: Framing,
) -> io::Result<()> {
    let encoded = serde_json::to_string(payload)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    match framing {
        Framing::Newline => {
            writeln!(writer, "{encoded}")?;
        }
        Framing::ContentLength => {
            write!(
                writer,
                "Content-Length: {}\r\n\r\n{}",
                encoded.len(),
                encoded
            )?;
        }
    }
    writer.flush()
}

fn tool_definitions() -> Value {
    let render_item_schema = json!({
        "type": "object",
        "properties": {
            "view": { "type": "string", "description": "iso, iso-back, iso-bottom, front, back, right, left, top, bottom, or sheet." },
            "clips": { "type": "array", "items": { "type": "string" }, "description": "Half-space section clips e.g. ['z=5', '-x=0']." },
            "cutouts": { "type": "array", "items": { "type": "string" }, "description": "Subtractive 3/4 quadrant or 7/8 octant cutaway wedges e.g. ['+x,-y'] or ['+x,-y,+z=30']." },
            "focus": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
            "radius": { "type": "number" },
            "box": { "type": "array", "items": { "type": "number" }, "minItems": 6, "maxItems": 6 },
            "edges": { "type": "boolean" },
            "hidden_lines": { "type": "boolean" },
            "line_art": { "type": "boolean" },
            "grid": { "type": "boolean" },
            "mm_per_px": { "type": "number" },
            "explode": { "type": "number", "minimum": 0.0, "maximum": 10.0, "description": "Visual exploded-view separation factor for assemblies (0.0..=10.0; affects rendered PNGs only)." },
            "color_by_solid": { "type": "boolean", "description": "Colour uncolored disconnected outer solids distinctly when rendering multi-solid models." },
            "output": { "type": "string", "description": "Optional path to save the rendered PNG." },
            "inline_base64": { "type": "boolean", "description": "Return PNG as an inline MCP image content block (defaults true when output is omitted)." },
            "force": { "type": "boolean" }
        }
    });
    let build_verify_render = json!({
        "name": "build_verify_render",
        "description": "Compile a Partdown 2/3 .part or .asm file (or inline source) with persistent B-rep prefix DAG caching, evaluate design checks and geometric quality audit, optionally export AP214/AP242 STEP (with optional round-trip verification) and/or binary/ASCII STL, render one or more views (sheet, iso, orthographic, line-art, hidden-lines, grid, section clips, close-up focus) from a single shared tessellation, and optionally diff against a reference STEP/part or immutable revision ID. Returns compact JSON with dimensions, bbox, volume, topology (genus/voids), computed mass (mass_g/mass_lb when material density is declared), STL metadata (stl_output/stl_bytes/triangles/watertight), dependencies (parameters/frames/imports), immutable result_id/last_good_id, cache reuse stats, and optional inline PNG image blocks.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "session_id": { "type": "string", "description": "Optional session identifier (default 'default') tracking latest input_revision and last_good_id." },
                "input_revision": { "type": "integer", "description": "Optional monotonic input revision per session; older/late revisions are rejected as stale without overwriting newer state." },
                "request_id": { "type": "string", "description": "Optional caller correlation ID echoed in the reply." },
                "path": { "type": "string", "description": "Path to a .part or .asm file (or sibling anchor path when 'source' is also supplied)." },
                "source": { "type": "string", "description": "Optional inline Partdown 2/3 source text to evaluate in memory." },
                "from_result_id": { "type": "string", "description": "Optional immutable revision ID (e.g. 'rev-1' or 'last_good') to restore or re-evaluate from." },
                "base_dir": { "type": "string", "description": "Optional directory for sibling imports when evaluating inline 'source'." },
                "overrides": { "type": "object", "additionalProperties": { "type": "number" }, "description": "Parameter overrides (lengths in mm, angles in degrees, masses in grams)." },
                "pose": { "type": "string", "description": "Optional declared pose name to activate for an assembly (.asm) input." },
                "check_poses": { "type": "boolean", "default": false, "description": "For an assembly (.asm), also verify declared checks and pin_slot closures across the default pose and every declared pose." },
                "sweep_steps": { "type": "integer", "minimum": 2, "maximum": 128, "description": "For an assembly (.asm), sweep bounded non-follower driver joints across their declared finite limits (2..=128 steps per axis)." },
                "audit": { "type": "boolean", "default": true, "description": "Run B-rep/mesh/wall/fillet/sliver quality audit." },
                "assembly": { "type": "boolean", "default": false, "description": "Treat input as a multi-solid assembly during audit (disable single-solid limit and check inter-solid interpenetration)." },
                "min_wall": { "type": "number", "description": "Minimum wall thickness check/audit threshold in mm." },
                "min_fillet": { "type": "number", "description": "Minimum fillet radius audit threshold in mm." },
                "max_solids": { "type": "integer", "description": "Maximum allowed disconnected solid count." },
                "output_step": { "type": "string", "description": "Optional destination path to write AP214/AP242 STEP." },
                "output_stl": { "type": "string", "description": "Optional destination path to write watertight binary (or ASCII) STL, reusing the shared render tessellation when mesh_tol_mm is omitted." },
                "mesh_tol_mm": { "type": "number", "description": "Optional positive chordal deflection tolerance in mm for output_stl." },
                "stl_ascii": { "type": "boolean", "default": false, "description": "Emit ASCII STL instead of binary STL when output_stl is set." },
                "ap242": { "type": "boolean", "default": false, "description": "Force AP242 STEP export even without PMI." },
                "verify_step": { "type": "boolean", "default": false, "description": "Run strict STEP round-trip readback verification after export." },
                "force": { "type": "boolean", "default": false, "description": "Allow replacing existing regular output files." },
                "explode": { "type": "number", "minimum": 0.0, "maximum": 10.0, "default": 0.0, "description": "Optional default visual exploded-view separation factor for assembly renders (0.0..=10.0; never mutates STEP/STL)." },
                "cutouts": { "type": "array", "items": { "type": "string" }, "description": "Optional default subtractive cutaway wedges for renders[] e.g. ['+x,-y'] or ['+x,-y,+z=30']." },
                "color_by_solid": { "type": "boolean", "default": false, "description": "Optional default flag colouring uncolored disconnected outer solids distinctly across renders[]." },
                "renders": {
                    "type": "array",
                    "description": "Zero or more diagnostic PNG views rendered from one shared tessellation.",
                    "items": render_item_schema.clone()
                },
                "diff_against": { "type": "string", "description": "Optional reference .step, .stl, or .part path to diff against." },
                "diff_against_result": { "type": "string", "description": "Optional immutable revision ID (e.g. 'rev-1' or 'last_good') to diff against in memory." },
                "diff_render": { "type": "object", "description": "Optional visual diff render spec (same fields as renders[])." },
                "compact": { "type": "boolean", "default": true, "description": "Emit token-lean structured JSON." },
                "clear_cache": { "type": "boolean", "default": false, "description": "Clear cached prefixes, STEP files, and stored revisions before compiling." }
            }
        }
    });
    let inspect = json!({
        "name": "inspect",
        "description": "Inspect analytic B-rep surfaces (planes, cylinders, cones, tori), B-rep feature edges (midpoints, endpoints, lengths, curve kinds, radii, dihedral angles, sharp/smooth), structural summaries (coaxial stacks, blend chains, cavity pairings), optional cross-section slice profiles, and optional feature/PMI survey on a cached .step, .stl, .part, or .asm file.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "session_id": { "type": "string", "description": "Optional session identifier (default 'default') used when resolving 'last_good'." },
                "result_id": { "type": "string", "description": "Optional immutable revision ID (e.g. 'rev-1' or 'last_good') to inspect directly in memory." },
                "include_source": { "type": "boolean", "default": false, "description": "When inspecting a stored 'result_id', include its original Partdown source." },
                "path": { "type": "string", "description": "Path to a .step, .stp, .stl, .part, or .asm file." },
                "source": { "type": "string", "description": "Optional inline Partdown 2/3 source." },
                "base_dir": { "type": "string", "description": "Optional directory for sibling imports when inspecting inline 'source'." },
                "overrides": { "type": "object", "additionalProperties": { "type": "number" } },
                "pose": { "type": "string", "description": "Optional declared pose name to activate for an assembly (.asm) input." },
                "planes": { "type": "boolean" },
                "cylinders": { "type": "boolean" },
                "cones": { "type": "boolean" },
                "tori": { "type": "boolean" },
                "edges": { "type": "boolean" },
                "faces": { "type": "boolean", "description": "With exact: true, restrict exact trimmed distance query to faces." },
                "exact": { "type": "boolean", "default": false, "description": "Run an exact read-only point-to-edge/face distance query over the trimmed B-rep (requires 'near' and non-negative 'radius')." },
                "exact_kind": { "type": "string", "enum": ["edge", "face", "both"], "description": "Optional explicit entity kind for exact distance query." },
                "stacks": { "type": "boolean" },
                "blends": { "type": "boolean" },
                "cavities": { "type": "boolean" },
                "near": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                "radius": { "type": "number" },
                "min_radius_mm": { "type": "number", "minimum": 0, "description": "Keep only cylinders/cones/tori (minor radius for tori)/stacks/blends with radius >= min_radius_mm." },
                "min_area_mm2": { "type": "number", "minimum": 0, "description": "Keep only planes/cylinders/cones/tori with area >= min_area_mm2." },
                "sense": { "type": "string", "enum": ["concave", "convex"], "description": "Keep only curved analytic faces, stacks, and blends with matching curvature sense ('concave' or 'convex')." },
                "limit": { "type": "integer", "minimum": 0, "description": "Maximum items returned per list (0 = unlimited; default 50 with compact: true when near is omitted)." },
                "slices": { "type": "string", "description": "Optional cross-section profile spec e.g. 'z' or 'z:11'." },
                "survey": { "type": "boolean", "default": false, "description": "Also run feature recognition and AP242 PMI survey." },
                "compact": { "type": "boolean", "default": true }
            }
        }
    });
    let diff = json!({
        "name": "diff",
        "description": "Compare two .step, .stl, .part, .asm files or immutable revision IDs (reusing cached builds), reporting volume/bbox/face/solid deltas, changed region bbox, added/removed surfaces, ranked feature/spatial/PMI differences (largest first, skipped for .stl meshes), and optional visual diff PNG.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "session_id": { "type": "string", "description": "Optional session identifier (default 'default') for resolving 'last_good'." },
                "a": { "type": "string", "description": "Baseline .step, .stl, .part, or .asm path." },
                "a_result_id": { "type": "string", "description": "Baseline immutable revision ID (e.g. 'rev-1' or 'last_good')." },
                "b": { "type": "string", "description": "Candidate .step, .stl, .part, or .asm path." },
                "b_result_id": { "type": "string", "description": "Candidate immutable revision ID (e.g. 'rev-2' or 'last_good')." },
                "overrides": { "type": "object", "additionalProperties": { "type": "number" } },
                "render": { "type": "object", "description": "Optional visual diff render spec (view, output, inline_base64, clips, cutouts, focus/radius/box, edges, hidden_lines, grid, mm_per_px, force)." },
                "force": { "type": "boolean", "default": false },
                "limit": { "type": "integer", "minimum": 0, "description": "Maximum surface and ranked differences returned (0 = unlimited; default 10 with compact: true)." },
                "compact": { "type": "boolean", "default": true }
            }
        }
    });
    let docs = json!({
        "name": "docs",
        "description": "Look up built-in canonical Partdown 2/3 syntax cards and examples by topic. Pass `topic: \"cheatsheet\"` for the full single-call reference, `topics: [\"fillet\", \"edges\", ...]` to fetch multiple cards in one call, or omit both to list all topics.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "topic": { "type": "string", "description": "Optional single topic name e.g. 'cheatsheet', 'fillet', 'shell', 'loft', 'path', 'edges', 'faces', 'place'." },
                "topics": {
                    "type": "array",
                    "items": { "type": "string" },
                    "minItems": 1,
                    "maxItems": 32,
                    "description": "Optional list of topic names to fetch in a single call (mutually exclusive with 'topic')."
                }
            }
        }
    });
    let crop_image = json!({
        "name": "crop_image",
        "description": "Pure-Rust image cropping, upscaling, and normalized coordinate grid overlay for inspecting dense engineering drawings, PDF-exported page images, and diagnostic renders (PNG, JPEG, WebP). Returns an inline PNG image block and crop metadata without external dependencies.",
        "inputSchema": {
            "type": "object",
            "required": ["path"],
            "properties": {
                "path": { "type": "string", "description": "Path to a PNG, JPEG, or WebP image file." },
                "box_norm": {
                    "type": "array",
                    "items": { "type": "number" },
                    "minItems": 4,
                    "maxItems": 4,
                    "description": "Normalized crop box [x0, y0, x1, y1] in 0.0..=1.0 (top-left origin; mutually exclusive with box_px and quadrant)."
                },
                "box_px": {
                    "type": "array",
                    "items": { "type": "integer", "minimum": 0 },
                    "minItems": 4,
                    "maxItems": 4,
                    "description": "Pixel crop box [x0, y0, x1, y1] (top-left origin; mutually exclusive with box_norm and quadrant)."
                },
                "quadrant": {
                    "type": "string",
                    "enum": ["top_left", "top_right", "bottom_left", "bottom_right", "center"],
                    "description": "Named quadrant preset (mutually exclusive with box_norm and box_px)."
                },
                "grid_overlay": {
                    "type": "boolean",
                    "default": false,
                    "description": "Draw a calibrated 0.0-1.0 normalized coordinate grid with tick labels over the output image."
                },
                "scale": {
                    "type": "number",
                    "minimum": 0.25,
                    "maximum": 4.0,
                    "default": 1.0,
                    "description": "Output scale factor (0.25..=4.0) for zooming into fine dimensions/callouts."
                },
                "output": { "type": "string", "description": "Optional path to save the cropped PNG." },
                "force": { "type": "boolean", "default": false, "description": "Allow replacing an existing regular output file." },
                "inline_base64": { "type": "boolean", "description": "Return PNG as an inline MCP image content block (defaults true when output is omitted)." }
            }
        }
    });
    let assembly_contract = json!({
        "name": "assembly_contract",
        "description": "Extract a Partdown assembly's machine-readable interface contract without building 3D geometry: published parameters, required frames per component (from joints and pin_slots), published frames, missing required frames, joint graph, and collision/clearance check bindings.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "session_id": { "type": "string", "description": "Optional session identifier (default 'default') used when resolving 'last_good' inside component_results." },
                "request_id": { "type": "string", "description": "Optional caller correlation ID echoed back in the response." },
                "path": { "type": "string", "description": "Path to a Partdown assembly file (.asm or .part)." },
                "source": { "type": "string", "description": "Optional inline Partdown assembly source." },
                "base_dir": { "type": "string", "description": "Optional directory for sibling components when using inline 'source'." },
                "overrides": { "type": "object", "additionalProperties": { "type": "number" }, "description": "Optional assembly parameter overrides." },
                "component_results": { "type": "object", "additionalProperties": { "type": "string" }, "description": "Map of component id or sibling filename to an immutable stored result_id (cross-session)." },
                "component_sources": { "type": "object", "additionalProperties": { "type": "string" }, "description": "Map of component id or sibling filename to candidate inline Partdown source." },
                "compact": { "type": "boolean", "default": true }
            }
        }
    });
    let assembly_integrate = json!({
        "name": "assembly_integrate",
        "description": "Integrate a Partdown assembly against pinned in-memory component revisions (result_id or inline source) using cached component B-reps and selective pairwise collision/clearance validation. Reports reused vs changed/moved components, interface frame drift, spatially affected pairs (even when mounting frames do not move), all 3D collision locations, affected components to notify, and stores an immutable integrated result_id.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "session_id": { "type": "string", "description": "Optional coordinator session identifier (default 'default')." },
                "input_revision": { "type": "integer", "minimum": 0, "description": "Optional monotonic caller revision counter (rejects stale edits with E_STALE)." },
                "request_id": { "type": "string", "description": "Optional caller correlation ID echoed back in the response." },
                "path": { "type": "string", "description": "Path to a Partdown assembly file (.asm or .part)." },
                "source": { "type": "string", "description": "Optional inline Partdown assembly source." },
                "base_dir": { "type": "string", "description": "Optional directory for sibling components when using inline 'source'." },
                "overrides": { "type": "object", "additionalProperties": { "type": "number" } },
                "pose": { "type": "string", "description": "Optional declared pose name to activate for this integration." },
                "check_poses": { "type": "boolean", "default": false, "description": "Also verify declared checks and pin_slot closures across the default pose and every declared pose." },
                "sweep_steps": { "type": "integer", "minimum": 2, "maximum": 128, "description": "Sweep bounded non-follower driver joints across their declared finite limits (2..=128 steps per axis)." },
                "component_results": { "type": "object", "additionalProperties": { "type": "string" }, "description": "Map of component id or sibling filename to an immutable stored result_id from any session." },
                "component_sources": { "type": "object", "additionalProperties": { "type": "string" }, "description": "Map of component id or sibling filename to inline candidate Partdown source." },
                "baseline_result_id": { "type": "string", "description": "Optional previous integrated assembly result_id (or 'last_good') for selective validation and interface drift diffing." },
                "output_step": { "type": "string", "description": "Optional path to write the integrated AP214 assembly STEP." },
                "explode": { "type": "number", "minimum": 0.0, "maximum": 10.0, "default": 0.0, "description": "Optional default visual exploded-view separation factor for assembly renders (0.0..=10.0; never mutates STEP)." },
                "cutouts": { "type": "array", "items": { "type": "string" }, "description": "Optional default subtractive cutaway wedges for renders[] e.g. ['+x,-y'] or ['+x,-y,+z=30']." },
                "color_by_solid": { "type": "boolean", "default": false, "description": "Optional default flag colouring uncolored disconnected outer solids distinctly across renders[]." },
                "renders": {
                    "type": "array",
                    "description": "Optional diagnostic PNG views rendered from the integrated assembly.",
                    "items": render_item_schema
                },
                "force": { "type": "boolean", "default": false },
                "compact": { "type": "boolean", "default": true },
                "clear_cache": { "type": "boolean", "default": false }
            }
        }
    });
    let scaffold_stubs = json!({
        "name": "scaffold_stubs",
        "description": "Generate minimal, valid, compilable .part component stubs directly from a Partdown assembly's interface contract (inferred parameters and required joint/pin_slot frames). Defaults to dry_run: true returning { file, source } stubs in JSON without writing to disk; pass write: true to atomically write missing sibling .part files into 'directory' (or the .asm parent directory) without overwriting existing files unless force: true.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "request_id": { "type": "string", "description": "Optional caller correlation ID echoed back in the response." },
                "path": { "type": "string", "description": "Path to a Partdown assembly (.asm) file." },
                "source": { "type": "string", "description": "Optional inline Partdown assembly (.asm) source." },
                "directory": { "type": "string", "description": "Optional target directory for resolving/writing sibling .part stubs (alias: base_dir)." },
                "base_dir": { "type": "string", "description": "Alias for 'directory'." },
                "dry_run": { "type": "boolean", "description": "When true (default when write is omitted), return generated { file, source } stubs without writing to disk." },
                "write": { "type": "boolean", "description": "When true, atomically write missing .part stubs to disk (existing files are skipped unless force: true)." },
                "force": { "type": "boolean", "default": false, "description": "With write: true, overwrite existing regular .part files (never overwrites symlinks or the source .asm)." },
                "overrides": { "type": "object", "additionalProperties": { "type": "number" }, "description": "Optional assembly parameter overrides used when inferring default stub values." },
                "compact": { "type": "boolean", "default": true }
            }
        }
    });
    Value::Array(vec![
        build_verify_render,
        inspect,
        diff,
        docs,
        crop_image,
        assembly_contract,
        assembly_integrate,
        scaffold_stubs,
    ])
}

fn jsonrpc_result(id: Value, result: Value) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "result": result,
    })
}

fn jsonrpc_error(id: Value, code: i64, message: impl Into<String>) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message.into(),
        }
    })
}

fn handle_mcp_request(engine: &mut SessionEngine, raw: &str) -> Option<Value> {
    let msg: Value = match serde_json::from_str(raw) {
        Ok(v) => v,
        Err(e) => {
            return Some(jsonrpc_error(
                Value::Null,
                -32700,
                format!("parse error: {e}"),
            ));
        }
    };
    let Some(obj) = msg.as_object() else {
        return Some(jsonrpc_error(
            Value::Null,
            -32600,
            "invalid JSON-RPC request: expected object",
        ));
    };
    if let Some(ver) = obj.get("jsonrpc")
        && ver.as_str() != Some("2.0")
    {
        return Some(jsonrpc_error(
            Value::Null,
            -32600,
            "invalid JSON-RPC 'jsonrpc': expected \"2.0\"",
        ));
    }
    let id = match obj.get("id") {
        None => None,
        Some(v) if v.is_string() || v.is_number() => Some(v.clone()),
        Some(_) => {
            return Some(jsonrpc_error(
                Value::Null,
                -32600,
                "invalid JSON-RPC 'id': expected string or number",
            ));
        }
    };
    let Some(method) = obj.get("method").and_then(Value::as_str) else {
        return Some(jsonrpc_error(
            id.unwrap_or(Value::Null),
            -32600,
            "missing string 'method'",
        ));
    };

    // Notifications (no `id` field) must not produce a JSON-RPC response.
    let req_id = id?;

    match method {
        "initialize" => {
            let requested = obj
                .get("params")
                .and_then(|p| p.get("protocolVersion"))
                .and_then(Value::as_str);
            let protocol = requested
                .and_then(|v| {
                    SUPPORTED_PROTOCOL_VERSIONS
                        .iter()
                        .copied()
                        .find(|&s| s == v)
                })
                .unwrap_or(DEFAULT_PROTOCOL_VERSION);
            Some(jsonrpc_result(
                req_id,
                json!({
                    "protocolVersion": protocol,
                    "capabilities": {
                        "tools": {}
                    },
                    "serverInfo": {
                        "name": "partup",
                        "version": env!("CARGO_PKG_VERSION")
                    },
                    "instructions": crate::cli_docs::MCP_QUICK_REFERENCE
                }),
            ))
        }
        "ping" => Some(jsonrpc_result(req_id, json!({}))),
        "tools/list" => Some(jsonrpc_result(
            req_id,
            json!({ "tools": tool_definitions() }),
        )),
        "tools/call" => {
            let Some(params) = obj.get("params").and_then(Value::as_object) else {
                return Some(jsonrpc_error(
                    req_id,
                    -32602,
                    "tools/call requires object params",
                ));
            };
            let Some(tool_name) = params.get("name").and_then(Value::as_str) else {
                return Some(jsonrpc_error(
                    req_id,
                    -32602,
                    "tools/call requires string params.name",
                ));
            };
            if !matches!(
                tool_name,
                "build_verify_render"
                    | "inspect"
                    | "diff"
                    | "docs"
                    | "crop_image"
                    | "assembly_contract"
                    | "assembly_integrate"
                    | "scaffold_stubs"
            ) {
                return Some(jsonrpc_error(
                    req_id,
                    -32602,
                    format!("unknown tool '{tool_name}'"),
                ));
            }
            let args = match params.get("arguments") {
                None | Some(Value::Null) => json!({}),
                Some(v) if v.is_object() => v.clone(),
                Some(_) => {
                    return Some(jsonrpc_error(
                        req_id,
                        -32602,
                        "tools/call params.arguments must be a JSON object",
                    ));
                }
            };
            let reply = engine.dispatch(tool_name, &args);
            let is_error = !reply.payload["ok"].as_bool().unwrap_or(false);
            let text = serde_json::to_string(&reply.payload).unwrap_or_else(|_| "{}".into());
            let mut content = Vec::with_capacity(1 + reply.images.len());
            content.push(json!({
                "type": "text",
                "text": text,
            }));
            for img in reply.images {
                content.push(json!({
                    "type": "image",
                    "data": img.png_base64,
                    "mimeType": "image/png",
                }));
            }
            Some(jsonrpc_result(
                req_id,
                json!({
                    "content": content,
                    "isError": is_error,
                }),
            ))
        }
        "resources/list" => Some(jsonrpc_result(req_id, json!({ "resources": [] }))),
        "prompts/list" => Some(jsonrpc_result(req_id, json!({ "prompts": [] }))),
        other => Some(jsonrpc_error(
            req_id,
            -32601,
            format!("method not found: '{other}'"),
        )),
    }
}

/// Run the native stdio MCP server (`partup mcp`).
pub fn run_mcp_stdio(
    max_cache_bytes: usize,
    max_import_bytes: Option<u64>,
    max_stl_triangles: Option<usize>,
) -> Result<(), String> {
    let mut engine = SessionEngine::new(max_cache_bytes, max_import_bytes, max_stl_triangles);
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut reader = BufReader::new(stdin.lock());
    let mut writer = stdout.lock();

    while let Some((raw, framing)) = read_mcp_message(&mut reader).map_err(|e| e.to_string())? {
        if let Some(reply) = handle_mcp_request(&mut engine, &raw) {
            write_mcp_message(&mut writer, &reply, framing).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}
