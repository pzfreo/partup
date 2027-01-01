use partup::ir::{Measurements, Parameter};
use serde_json::json;
use std::{
    collections::BTreeMap,
    env,
    ffi::OsString,
    fs,
    path::{Path, PathBuf},
    process::ExitCode,
};

const EXAMPLES: &[(&str, &str)] = &[
    ("blank", include_str!("../examples/blank.part")),
    ("jig", include_str!("../examples/jig.part")),
    ("bearing", include_str!("../examples/bearing.part")),
    ("hub", include_str!("../examples/hub.part")),
    ("roller", include_str!("../examples/roller.part")),
    ("flange", include_str!("../examples/flange.part")),
    ("elbow", include_str!("../examples/elbow.part")),
    ("bushing", include_str!("../examples/bushing.part")),
    ("coupon", include_str!("../examples/coupon.part")),
    ("mount", include_str!("../examples/mount.part")),
    ("rail", include_str!("../examples/rail.part")),
    ("fin", include_str!("../examples/fin.part")),
    ("pin", include_str!("../examples/pin.part")),
    ("link", include_str!("../examples/link.part")),
    ("pair", include_str!("../examples/pair.asm")),
    (
        "gear_carrier",
        include_str!("../examples/gear_carrier.part"),
    ),
    ("spur_gear", include_str!("../examples/spur_gear.part")),
    ("gear_stage", include_str!("../examples/gear_stage.asm")),
    (
        "actuator_base",
        include_str!("../examples/actuator_base.part"),
    ),
    ("leadscrew", include_str!("../examples/leadscrew.part")),
    (
        "leadscrew_carriage",
        include_str!("../examples/leadscrew_carriage.part"),
    ),
    (
        "slotted_lever",
        include_str!("../examples/slotted_lever.part"),
    ),
    ("actuator", include_str!("../examples/actuator.asm")),
];

fn help(cmd: &str) -> Result<(), String> {
    match cmd {
        "new" => {
            println!(
                "Usage:\n  partup new FILE [--v3 | --from EXAMPLE] [--force] [--json] [--compact]\n  partup new --stubs ASSEMBLY.asm [--force] [--json] [--compact]\n  partup new OUT.part --wrap COTS.step [--v3] [--force] [--json] [--compact] [--max-import-bytes N]\n\nScaffold a starter .part file, generate missing component stubs from an assembly contract, or wrap a sibling COTS STEP file with mounting/bore/shaft frames.\n  --v3            Generate a Partdown 3 starter or STEP wrapper\n  --from EXAMPLE  Initialize from a bundled example (run `partup example` to list names)\n  --stubs         Generate minimal valid .part stubs for missing components in ASSEMBLY.asm\n  --wrap STEP     Generate a frame-annotated wrapper .part for a sibling .step/.stp file\n  --force         Replace existing regular files\n  --json          Emit structured JSON output\n  --compact       With --json, emit token-lean structured output"
            );
            return Ok(());
        }
        "completions" => {
            println!(
                "Usage: partup completions <bash|zsh|fish|powershell>\n\nPrint a shell completion script to stdout (includes dynamic `--set` parameter completion).\n\nInstall examples:\n  Zsh:        eval \"$(partup completions zsh)\"\n  Bash:       eval \"$(partup completions bash)\"\n  Fish:       partup completions fish > ~/.config/fish/completions/partup.fish\n  PowerShell: partup completions powershell | Out-String | Invoke-Expression"
            );
            return Ok(());
        }
        "check" => println!(
            "Usage: partup check FILE [--pose NAME|all] [-w|--watch] [--min-wall MM] [--max-solids N] [--audit] [--min-fillet MM] [--json] [--compact] [--set NAME=VALUE]...\n\nBuild the model in memory, evaluate all declared and CLI checks, and print dimensions in mm. No file is written.\n  --pose NAME|all      Activate a declared assembly pose, or `all` to verify default + every declared pose\n  -w, --watch          Watch input (and imported files) and incrementally rebuild on save\n  --min-wall MM        Require minimum wall thickness >= MM\n  --max-solids N       Require at most N disconnected solids\n  --audit              Also run geometric quality audit and include warnings\n  --min-fillet MM      Minimum fillet radius threshold when --audit is set (default 0.15)\n  --compact            With --json, emit token-lean structured output"
        ),
        "audit" => println!(
            "Usage: partup audit FILE [--pose NAME] [--assembly] [--min-wall MM] [--min-fillet MM] [--max-solids N] [--strict] [--json] [--compact] [--set NAME=VALUE]...\n\nAudit a .part, .asm, .step, or .stl solid for B-rep/mesh validity, intra-solid thin walls, inter-solid proximity/clashes, tiny/suspect fillets, sliver faces, vanished finishes, and assembly mechanical fits/gears.\n  --pose NAME          Activate a declared assembly pose (.asm only)\n  --assembly           Treat input as a multi-solid assembly (disable single-solid limit and enable inter-solid clash check)\n  --min-wall MM        Warn when minimum intra-solid wall thickness < MM (default 0.8; 0 disables)\n  --min-fillet MM      Warn when fillet/blend radius < MM (default 0.15; 0 disables)\n  --max-solids N       Warn when solid count exceeds N (default 1 for single parts; automatic for .asm and multi-product .step)\n  --strict             Exit non-zero if any audit warning or check failure is found\n  --compact            With --json, emit token-lean structured output"
        ),
        "heal" => println!(
            "Usage: partup heal INPUT.step -o OUTPUT.step [--force] [--json] [--compact] [--tolerance MM] [--max-move MM] [--strict] [--max-import-bytes N]\n\nRun opt-in geometric/topological STEP repair passes, write a healed AP214 STEP file, and report before/after audit results.\n  -o, --output PATH      Destination path for the healed AP214 STEP file (required)\n  --force                Replace an existing regular output file after success\n  --tolerance MM         Initial sewing tolerance for open-shell fallback (default 0.001 mm)\n  --max-move MM          Maximum allowed geometric displacement in mm (default 0.5 mm)\n  --strict               Exit non-zero if post-export round-trip audit still finds fatal defects\n  --compact              With --json, emit token-lean structured output"
        ),
        "render" => println!(
            "Usage: partup render FILE [-o OUTPUT.png] [--out VIEW:PATH]... [--pose NAME] [-w|--watch] [--view VIEW] [--clip SPEC]... [--cutout PLANES]... [--focus X,Y,Z --radius R | --box X0,Y0,Z0,X1,Y1,Z1] [--edges | --no-edges] [--hidden-lines] [--line-art] [--grid] [--mm-per-px VAL] [--explode FACTOR] [--color-by-solid] [--info] [--audit [--min-wall MM] [--min-fillet MM] [--max-solids N]] [--json] [--compact] [--force] [--set NAME=VALUE]...\n\nWrite one or more 768 × 768 orthographic previews for a .part, .asm, .step, or .stl file from a single tessellation pass. Use --force to replace existing outputs.\n  --out VIEW:PATH      Additional multi-view output (repeatable; VIEW accepts any --view preset or `lineart`)\n  --pose NAME          Activate a declared assembly pose (.asm only)\n  -w, --watch          Watch input (and imported files) and overwrite output PNG on every save\n  --view VIEW          Camera preset: iso (default), iso-back, iso-bottom, front, back, right, left, top, bottom, sheet\n  --clip SPEC          Section half-space clip [+-]x|y|z[=<mm>] (repeatable; defaults to keeping <= offset)\n  --cutout PLANES      Subtractive 3/4 quadrant or 7/8 octant cutaway e.g. +x,-y or +x,-y,+z=30 (repeatable)\n  --focus X,Y,Z        Frame tightly around [X,Y,Z] within --radius R (with ~15% padding)\n  --radius R           Half-extent radius in mm for --focus (positive)\n  --box X0,Y0,Z0,X1,Y1,Z1\n                       Frame tightly around an explicit 3D bounding box (with ~15% padding)\n  --edges / --no-edges Show or hide visible B-rep feature-edge overlays (default on for orthographic/sheet/line-art/hidden-lines views)\n  --hidden-lines       Draw occluded B-rep feature edges as dashed hidden lines\n  --line-art           White-background technical line-art mode (silhouettes and feature edges without shaded fill)\n  --grid               Draw calibrated world-space orthographic grid and scale bar\n  --mm-per-px VAL      Lock exact orthographic scale in mm per output pixel (and draw scale bar)\n  --explode FACTOR     Visual exploded-view separation factor for assemblies in 0..=10 (rendered PNGs only)\n  --color-by-solid     Colour uncolored disconnected solids distinctly when rendering multi-solid models\n  --info               Include resolved dimensions, bounding box, volume, and topology summary\n  --audit              Also run geometric quality audit on the loaded solid\n  --compact            With --json, emit token-lean structured output"
        ),
        "info" => println!(
            "Usage: partup info FILE [--pose NAME] [--slices AXIS[:COUNT]] [--set NAME=VALUE]... [--json] [--compact]\n\nShow the resolved dimensions, bounding box, volume, mass & center of mass (when material density is declared), solid count, parameters, ranges, and assembly poses for a .part, .asm, .step, or .stl file.\n  --pose NAME            Activate a declared assembly pose (.asm only)\n  --slices AXIS[:COUNT]  Sample cross-section areas along x, y, or z (default {} stations)\n  --json                 Emit machine-readable output.\n  --compact              With --json, emit token-lean structured output.",
            partup::DEFAULT_SLICE_COUNT
        ),
        "inspect" => println!(
            "Usage: partup inspect FILE [--pose NAME] [--planes] [--cylinders] [--cones] [--tori] [--edges] [--stacks] [--blends] [--cavities] [--contract] [--exact [--edges] [--faces]] [--near X,Y,Z --radius R] [--min-radius MM] [--min-area MM2] [--sense concave|convex] [--limit N] [--info] [--audit [--min-wall MM] [--min-fillet MM] [--max-solids N]] [--set NAME=VALUE]... [--json] [--compact]\n\nSummarize analytic B-rep surfaces, edges, and structural geometry (planes, cylinders, cones, tori, edges, coaxial stacks, blend chains, cavity pairings) for a .step, .stl, .part, or .asm file, extract an assembly's interface contract, or run an exact trimmed point-to-edge/face distance query.\n  --pose NAME          Activate a declared assembly pose (.asm only)\n  --planes             Include grouped planar faces\n  --cylinders          Include cylindrical faces (sorted largest radius first) with axial span and convex/concave sense\n  --cones              Include conical faces (sorted largest radius first)\n  --tori               Include toroidal faces (sorted largest minor radius first)\n  --edges              Include B-rep feature edges (or restrict --exact to edges)\n  --faces              With --exact, restrict exact distance query to trimmed faces\n  --exact              Exact read-only trimmed point-to-edge/face distance query (requires --near and --radius)\n  --stacks             Include coaxial stepped-bore and shaft stacks\n  --blends             Include tangent constant-radius fillet/round chains\n  --cavities           Include boss/wall over interior pocket/cavity pairings\n  --contract           Extract an assembly's published/required frames, parameters, joints, poses, and check contract without building 3D geometry\n  --near X,Y,Z         Filter and sort faces/edges/structures within --radius R of [X,Y,Z]\n  --radius R           Search radius in mm (requires --near; 0 allowed)\n  --min-radius MM      Keep only cylinders/cones/tori/stacks/blends with radius >= MM (minor radius for tori)\n  --min-area MM2       Keep only planes/cylinders/cones/tori with area >= MM2\n  --sense KIND         Keep only curved analytic faces/stacks/blends with sense 'concave' or 'convex'\n  --limit N            Maximum items returned per list (0 = unlimited; default 50 with --compact without --near)\n  --info               Include full bounding box, volume, centroid, mass, and topology summary\n  --audit              Also run geometric quality audit on the loaded solid\n  --compact            With --json, emit token-lean structured output"
        ),
        "survey" => println!(
            "Usage: partup survey FILE [--part N] [--limit N] [--set NAME=VALUE]... [--json] [--compact]\n\nRecognize holes, bosses, pockets, slots, fillets, chamfers, repeated patterns and AP242 semantic PMI in plain terms for a .step, .part, or .asm file (not yet supported for .stl meshes).\n  --part N             Select 0-based part definition in a multi-part STEP file\n  --limit N            Maximum features/patterns returned (0 = unlimited; default 50 with --compact)\n  --compact            With --json, emit token-lean structured output"
        ),
        "diff" => println!(
            "Usage: partup diff FILE_A FILE_B [--render OUTPUT.png] [--view VIEW] [--clip SPEC]... [--cutout PLANES]... [--focus X,Y,Z --radius R | --box X0,Y0,Z0,X1,Y1,Z1] [--edges | --no-edges] [--hidden-lines] [--grid] [--mm-per-px VAL] [--force] [--limit N] [--set NAME=VALUE]... [--json] [--compact]\n\nCompare volume, bounding box, analytic surfaces, ranked feature/spatial differences (largest first), and AP242 PMI between two .step, .stl, .part, or .asm files.\n  --render PATH        Write a visual geometric diff PNG (unchanged gray, added green, removed red)\n  --view VIEW          Camera preset for --render (default: iso; supports sheet, front, top, right, etc.)\n  --clip SPEC          Section clip for --render (repeatable)\n  --cutout PLANES      Subtractive 3/4 quadrant or 7/8 octant cutaway for --render e.g. +x,-y (repeatable)\n  --focus X,Y,Z        Close-up focus center for --render (requires --radius R)\n  --radius R           Half-extent radius in mm for --focus\n  --box X0,Y0,Z0,X1,Y1,Z1\n                       Close-up 3D bounding box for --render\n  --edges / --no-edges Toggle B-rep feature-edge overlay for --render\n  --hidden-lines       Draw occluded B-rep feature edges as dashed hidden lines in --render\n  --grid               Draw calibrated orthographic grid and scale bar in --render\n  --mm-per-px VAL      Lock exact orthographic scale in mm/px for --render\n  --force              Replace an existing regular --render output file\n  --limit N            Maximum surface/ranked differences returned (0 = unlimited; default 10 with --compact)\n  --compact            With --json, emit token-lean structured output"
        ),
        "build" => println!(
            "Usage: partup build FILE [--pose NAME] [-w|--watch] [--json] [--compact] [--force] [-o OUTPUT] [--format step|stl] [--stl OUTPUT.stl] [--mesh-tol MM] [--ascii] [--verify] [--audit [--min-wall MM] [--min-fillet MM] [--max-solids N]] [--info] [--render OUTPUT.png] [--out VIEW:PATH]... [--view VIEW] [--clip SPEC]... [--cutout PLANES]... [--focus X,Y,Z --radius R | --box X0,Y0,Z0,X1,Y1,Z1] [--edges | --no-edges] [--hidden-lines] [--line-art] [--grid] [--mm-per-px VAL] [--explode FACTOR] [--color-by-solid] [--max-import-bytes N] [--set NAME=VALUE]... [--ap242] [--no-uuids | --uuid-namespace UUID]\n\n  -o, --output PATH      Write STEP or STL to PATH (default: FILE with .step or .stl extension)\n  --pose NAME            Activate a declared assembly pose (.asm only)\n  --format step|stl      Output format (auto-selected as stl when -o ends in .stl)\n  --stl PATH             Also write STL to PATH alongside STEP in a single pass\n  --mesh-tol MM          Chordal deflection tolerance in mm for STL export (positive)\n  --ascii                Emit ASCII STL instead of binary STL\n  -w, --watch            Watch input (and imported files) and rebuild output on every save\n  --verify               Round-trip readback and strict B-rep/mesh validity audit of the exported STEP\n  --audit                Also run geometric quality audit on the built B-rep\n  --info                 Include structured geometry summary in output\n  --render PATH          Also write a PNG preview from the same built B-rep\n  --out VIEW:PATH        Additional multi-view PNG preview from the same tessellation (repeatable; supports `lineart`)\n  --view VIEW            Camera preset for --render\n  --clip SPEC            Section clip for --render (repeatable)\n  --cutout PLANES        Subtractive 3/4 quadrant or 7/8 octant cutaway for --render/--out (repeatable)\n  --focus X,Y,Z          Close-up focus center for --render (requires --radius R)\n  --radius R             Half-extent radius in mm for --focus\n  --box X0,Y0,Z0,X1,Y1,Z1\n                         Close-up 3D bounding box for --render\n  --edges / --no-edges   Toggle B-rep feature-edge overlay for --render\n  --hidden-lines         Draw occluded B-rep feature edges as dashed hidden lines in --render\n  --line-art             White-background technical line-art mode for --render\n  --grid                 Draw calibrated orthographic grid and scale bar in --render\n  --mm-per-px VAL        Lock exact orthographic scale in mm/px for --render\n  --explode FACTOR       Visual exploded-view separation factor for assembly --render/--out (0..=10; never mutates STEP/STL)\n  --color-by-solid       Colour uncolored disconnected solids distinctly in --render/--out\n  --ap242                Request AP242 even without manufacturing data\n  --no-uuids             Omit stable AP242 identifiers\n  --uuid-namespace UUID  Use this part namespace and select AP242\n  --compact              With --json, emit token-lean structured output\n\nUse --force to replace an existing output after success. Geometry defaults to AP214 STEP; -o *.stl or --format stl writes binary STL.\nPMI selects AP242 for STEP. Assembly files export an AP214 STEP assembly hierarchy at the active pose."
        ),
        "example" => {
            println!(
                "Usage: partup example [NAME]\n\nList examples or write one to stdout.\n  partup example bearing > plate.part"
            );
            return Ok(());
        }
        "docs" => {
            println!(
                "Usage: partup docs [TOPIC...] [--json] [--compact]\n\nList built-in canonical Partdown 2/3 syntax topics, print `cheatsheet`, or print one or more topics (aliases like `delete`, `move`, `offset`, `mirror`, `sweeps` are accepted).\n  partup docs\n  partup docs cheatsheet\n  partup docs fillet edges shell --json --compact"
            );
            return Ok(());
        }
        "mcp" => {
            println!(
                "Usage: partup mcp [--max-cache-mb N] [--max-import-bytes N] [--max-triangles N]\n\nRun a native zero-dependency stdio MCP server exposing build_verify_render, inspect, diff, docs, crop_image, assembly_contract, assembly_integrate, and scaffold_stubs over JSON-RPC 2.0 with persistent in-memory incremental B-rep, component, and STEP/STL caches.\n  --max-cache-mb N       Maximum in-memory cache budget in MiB (default 64)\n  --max-import-bytes N   Optional maximum byte size for imported STEP/STL files (unlimited by default)\n  --max-triangles N      Optional maximum triangle count for STL files (default {})",
                partup::DEFAULT_MAX_STL_TRIANGLES
            );
            return Ok(());
        }
        "session" => {
            println!(
                "Usage: partup session [--socket PATH] [--max-cache-mb N] [--max-import-bytes N] [--max-triangles N]\n\nRun a persistent newline-delimited JSON session over stdin/stdout (operations: build_verify_render, inspect, diff, docs, crop_image, revisions, assembly_contract, assembly_integrate, scaffold_stubs, status, clear_cache, shutdown). Pass --socket PATH to forward requests to a running `partup daemon`.\n  --socket PATH          Forward JSONL requests to a running daemon Unix socket\n  --max-cache-mb N       Maximum in-memory cache budget in MiB (default 64; local stdio mode only)\n  --max-import-bytes N   Optional maximum byte size for imported STEP/STL files (local stdio mode only)\n  --max-triangles N      Optional maximum triangle count for STL files (default {}; local stdio mode only)",
                partup::DEFAULT_MAX_STL_TRIANGLES
            );
            return Ok(());
        }
        "daemon" => {
            println!(
                "Usage: partup daemon [--socket PATH] [--idle-secs N] [--max-cache-mb N] [--max-import-bytes N] [--max-triangles N]\n\nRun a persistent local Unix-socket daemon serving the same JSONL protocol as `partup session` while keeping incremental B-rep and STEP/STL caches warm across separate CLI calls.\n  --socket PATH          Unix socket path (default: private per-user runtime/temp socket)\n  --idle-secs N          Exit automatically after N idle seconds (default 900)\n  --max-cache-mb N       Maximum in-memory cache budget in MiB (default 64)\n  --max-import-bytes N   Optional maximum byte size for imported STEP/STL files (unlimited by default)\n  --max-triangles N      Optional maximum triangle count for STL files (default {})",
                partup::DEFAULT_MAX_STL_TRIANGLES
            );
            return Ok(());
        }
        "help" => {
            println!(
                "{}",
                cli_completions::format_usage(cli_style::Style::stdout())
            );
            return Ok(());
        }
        _ => {
            let suggestion = cli_style::did_you_mean_suffix(cmd, cli_completions::command_names());
            return Err(format!("unknown command '{cmd}'{suggestion}"));
        }
    }
    if cmd != "info" {
        println!("  --json                 Write one JSON result with warnings and located errors");
    }
    println!(
        "  --max-import-bytes N   Optional maximum byte size for imported STEP/STL files (unlimited by default)\n  --max-triangles N      Optional maximum triangle count for STL files (default {}; or PARTUP_MAX_STL_TRIANGLES)\n  --set NAME=VALUE       Override a parameter. Repeat for multiple values.\n                         Lengths use mm, angles use degrees, and masses use grams.",
        partup::DEFAULT_MAX_STL_TRIANGLES
    );
    Ok(())
}

#[derive(Clone, Debug)]
pub(crate) struct RenderOutSpec {
    pub(crate) label: String,
    pub(crate) view: partup::RenderView,
    pub(crate) line_art: bool,
    pub(crate) hidden_lines: bool,
    pub(crate) grid: bool,
    pub(crate) path: PathBuf,
}

fn parse_render_out_spec(spec: &str) -> Result<RenderOutSpec, String> {
    let sep = spec.find([':', '=']).ok_or_else(|| {
        format!("invalid --out spec '{spec}' (expected VIEW:PATH, e.g. sheet:preview.png or lineart:lines.png)")
    })?;
    let raw_view = spec[..sep].trim();
    let raw_path = spec[sep + 1..].trim();
    if raw_view.is_empty() || raw_path.is_empty() {
        return Err(format!(
            "invalid --out spec '{spec}' (expected VIEW:PATH with non-empty view and path)"
        ));
    }
    if raw_view.eq_ignore_ascii_case("lineart") || raw_view.eq_ignore_ascii_case("line-art") {
        return Ok(RenderOutSpec {
            label: "lineart".into(),
            view: partup::RenderView::Sheet,
            line_art: true,
            hidden_lines: true,
            grid: true,
            path: PathBuf::from(raw_path),
        });
    }
    let view = partup::RenderView::parse(raw_view).map_err(|_| {
        format!(
            "unknown view '{raw_view}' in --out '{spec}' (expected iso, iso-back, iso-bottom, front, back, right, left, top, bottom, sheet, or lineart)"
        )
    })?;
    Ok(RenderOutSpec {
        label: view.as_str().to_owned(),
        view,
        line_art: false,
        hidden_lines: false,
        grid: false,
        path: PathBuf::from(raw_path),
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BuildFormat {
    Step,
    Stl,
}

#[derive(Default)]
pub(crate) struct Options {
    pub(crate) cmd: String,
    pub(crate) build_format: Option<BuildFormat>,
    pub(crate) stl_output: Option<PathBuf>,
    pub(crate) mesh_tol: Option<f64>,
    pub(crate) stl_ascii: bool,
    pub(crate) ap242: bool,
    pub(crate) uuids: partup::UuidPolicy,
    pub(crate) json: bool,
    pub(crate) compact: bool,
    pub(crate) force: bool,
    pub(crate) watch: bool,
    pub(crate) new_v3: bool,
    pub(crate) new_from: Option<String>,
    pub(crate) new_stubs: bool,
    pub(crate) new_wrap: Option<PathBuf>,
    pub(crate) view: Option<partup::RenderView>,
    pub(crate) clips: Vec<partup::ClipPlane>,
    pub(crate) cutouts: Vec<partup::Cutout>,
    pub(crate) focus_point: Option<[f64; 3]>,
    pub(crate) focus_box: Option<partup::RenderFocus>,
    pub(crate) render_focus: Option<partup::RenderFocus>,
    pub(crate) render_edges: Option<bool>,
    pub(crate) render_hidden_lines: bool,
    pub(crate) render_line_art: bool,
    pub(crate) render_grid: bool,
    pub(crate) render_mm_per_px: Option<f64>,
    pub(crate) render_explode: Option<f64>,
    pub(crate) render_color_by_solid: bool,
    pub(crate) render_output: Option<PathBuf>,
    pub(crate) render_outputs: Vec<RenderOutSpec>,
    pub(crate) slices: Option<(partup::ClipAxis, usize)>,
    pub(crate) inspect: partup::InspectOptions,
    pub(crate) inspect_contract: bool,
    pub(crate) inspect_exact: bool,
    pub(crate) inspect_faces: bool,
    pub(crate) near_point: Option<[f64; 3]>,
    pub(crate) near_radius: Option<f64>,
    pub(crate) limit: Option<usize>,
    pub(crate) part_index: Option<usize>,
    pub(crate) info: bool,
    pub(crate) audit: bool,
    pub(crate) assembly_mode: bool,
    pub(crate) strict: bool,
    pub(crate) verify: bool,
    pub(crate) heal_tolerance: Option<f64>,
    pub(crate) heal_max_move: Option<f64>,
    pub(crate) max_import_bytes: Option<u64>,
    pub(crate) max_triangles: Option<usize>,
    pub(crate) max_cache_mb: Option<usize>,
    pub(crate) socket: Option<PathBuf>,
    pub(crate) idle_secs: Option<u64>,
    pub(crate) min_wall: Option<f64>,
    pub(crate) min_fillet: Option<f64>,
    pub(crate) max_solids: Option<usize>,
    pub(crate) input: PathBuf,
    pub(crate) input_b: Option<PathBuf>,
    pub(crate) doc_topics: Vec<String>,
    pub(crate) output: Option<PathBuf>,
    pub(crate) pose: Option<String>,
    pub(crate) overrides: BTreeMap<String, f64>,
}

fn parse_point3(spec: &str) -> Result<[f64; 3], String> {
    let parts: Vec<&str> = spec.split(',').collect();
    if parts.len() != 3 {
        return Err(format!("expected X,Y,Z coordinates, got '{spec}'"));
    }
    let mut out = [0.0; 3];
    for (slot, part) in out.iter_mut().zip(parts) {
        let n = part
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|n| n.is_finite())
            .ok_or_else(|| format!("invalid coordinate '{part}' in '{spec}'"))?;
        *slot = n;
    }
    Ok(out)
}

pub(crate) fn is_step_path(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"))
}

pub(crate) fn is_stl_path(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("stl"))
}

pub(crate) fn canonical_target(path: &Path) -> Option<PathBuf> {
    if let Ok(canon) = path.canonicalize() {
        return Some(canon);
    }
    let name = path.file_name()?;
    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    Some(parent.canonicalize().ok()?.join(name))
}

enum CliOutcome {
    Run(Box<Options>),
    Done,
    Usage,
}

fn options() -> Result<CliOutcome, String> {
    let mut args = env::args_os().skip(1).peekable();
    let Some(cmd) = args.next() else {
        return Ok(CliOutcome::Usage);
    };
    let cmd = cmd.into_string().map_err(|_| "invalid command")?;
    match cmd.as_str() {
        "-h" | "--help" => {
            println!(
                "{}",
                cli_completions::format_usage(cli_style::Style::stdout())
            );
            return Ok(CliOutcome::Done);
        }
        "-V" | "--version" => {
            println!("partup {}", env!("CARGO_PKG_VERSION"));
            return Ok(CliOutcome::Done);
        }
        "help" => {
            if let Some(topic) = args.next() {
                help(topic.to_str().ok_or("invalid command")?)?;
            } else {
                println!(
                    "{}",
                    cli_completions::format_usage(cli_style::Style::stdout())
                );
            }
            return Ok(CliOutcome::Done);
        }
        "__complete-params" => {
            let mut path: Option<PathBuf> = None;
            let mut names_only = false;
            for arg in args {
                if arg == "--names-only" {
                    names_only = true;
                } else if path.is_none() {
                    path = Some(arg.into());
                }
            }
            if let Some(p) = path {
                cli_completions::print_param_completions(&p, names_only);
            }
            return Ok(CliOutcome::Done);
        }
        "__complete-poses" => {
            let mut path: Option<PathBuf> = None;
            let mut names_only = false;
            let mut include_all = false;
            for arg in args {
                if arg == "--names-only" {
                    names_only = true;
                } else if arg == "--include-all" {
                    include_all = true;
                } else if path.is_none() {
                    path = Some(arg.into());
                }
            }
            if let Some(p) = path {
                cli_completions::print_pose_completions(&p, names_only, include_all);
            }
            return Ok(CliOutcome::Done);
        }
        "new" | "completions" | "example" | "docs" | "render" | "build" | "check" | "audit"
        | "heal" | "info" | "inspect" | "survey" | "diff" | "mcp" | "session" | "daemon" => {}
        _ => {
            let suggestion = cli_style::did_you_mean_suffix(&cmd, cli_completions::command_names());
            return Err(format!("unknown command '{cmd}'{suggestion}"));
        }
    }
    let mut o = Options {
        cmd,
        ..Default::default()
    };
    let mut positional = false;
    while let Some(arg) = args.next() {
        let (flag_name, mut inline_val): (String, Option<OsString>) = if positional {
            (String::new(), None)
        } else if let Some(s) = arg.to_str() {
            if let Some(rest) = s.strip_prefix("--")
                && let Some((name, val)) = rest.split_once('=')
                && !name.is_empty()
            {
                (format!("--{name}"), Some(OsString::from(val)))
            } else if let Some(val) = s.strip_prefix("-o=") {
                ("-o".into(), Some(OsString::from(val)))
            } else {
                (s.to_owned(), None)
            }
        } else {
            (arg.to_string_lossy().into_owned(), None)
        };
        let has_inline = inline_val.is_some();
        let mut take_val = |err: &str| -> Result<OsString, String> {
            inline_val
                .take()
                .or_else(|| args.next())
                .ok_or_else(|| err.to_owned())
        };
        match if positional { "" } else { flag_name.as_str() } {
            "--" => positional = true,
            "-h" | "--help" if !has_inline => {
                help(&o.cmd)?;
                return Ok(CliOutcome::Done);
            }
            "--ap242" if o.cmd == "build" && !o.ap242 => o.ap242 = true,
            "--format" if o.cmd == "build" && o.build_format.is_none() => {
                let value = take_val("expected 'step' or 'stl' after --format")?;
                let spec = value.to_str().ok_or("invalid --format value")?;
                o.build_format = Some(match spec.trim().to_ascii_lowercase().as_str() {
                    "step" => BuildFormat::Step,
                    "stl" => BuildFormat::Stl,
                    _ => {
                        return Err(format!(
                            "expected 'step' or 'stl' after --format, got '{spec}'"
                        ));
                    }
                });
            }
            "--stl" if o.cmd == "build" && o.stl_output.is_none() => {
                let p: PathBuf = take_val("expected output STL path after --stl")?.into();
                if p.as_os_str().is_empty() {
                    return Err("expected non-empty output STL path after --stl".into());
                }
                o.stl_output = Some(p);
            }
            "--mesh-tol" if o.cmd == "build" && o.mesh_tol.is_none() => {
                let value = take_val("expected positive length in mm after --mesh-tol")?;
                let spec = value.to_str().ok_or("invalid --mesh-tol value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && (1e-5..=1e6).contains(n))
                    .ok_or_else(|| {
                        format!(
                            "expected positive finite --mesh-tol in 1e-5..=1e6 mm, got '{spec}'"
                        )
                    })?;
                o.mesh_tol = Some(v);
            }
            "--ascii" if o.cmd == "build" && !o.stl_ascii => o.stl_ascii = true,
            "--no-uuids" | "--uuid-namespace" if o.cmd == "build" => {
                if o.uuids != partup::UuidPolicy::PartName {
                    return Err("specify only one UUID option".into());
                }
                o.uuids = if flag_name == "--no-uuids" {
                    partup::UuidPolicy::Disabled
                } else {
                    let value = take_val("expected UUID after --uuid-namespace")?;
                    partup::UuidPolicy::Namespace(value.into_string().map_err(|_| "invalid UUID")?)
                };
            }
            "--render"
                if matches!(o.cmd.as_str(), "build" | "diff") && o.render_output.is_none() =>
            {
                let v = take_val("expected output PNG path after --render")?;
                if v.is_empty() {
                    return Err("expected non-empty output PNG path after --render".into());
                }
                o.render_output = Some(v.into());
            }
            "--out" if matches!(o.cmd.as_str(), "render" | "build") => {
                let value = take_val("expected VIEW:PATH after --out")?;
                let spec = value.to_str().ok_or("invalid --out value")?;
                o.render_outputs.push(parse_render_out_spec(spec)?);
            }
            "--pose"
                if matches!(
                    o.cmd.as_str(),
                    "check" | "build" | "render" | "info" | "inspect" | "audit"
                ) && o.pose.is_none() =>
            {
                let value = take_val("expected pose name after --pose")?;
                let spec = value.to_str().ok_or("invalid --pose value")?.trim();
                if spec.is_empty() {
                    return Err("expected non-empty pose name after --pose".into());
                }
                if o.cmd != "check" && spec == "all" {
                    return Err("--pose all is only supported on check".into());
                }
                o.pose = Some(spec.to_owned());
            }
            "--force"
                if matches!(o.cmd.as_str(), "new" | "build" | "render" | "heal" | "diff")
                    && !o.force =>
            {
                o.force = true
            }
            "-w" | "--watch"
                if matches!(o.cmd.as_str(), "check" | "build" | "render") && !o.watch =>
            {
                o.watch = true
            }
            "--v3" if o.cmd == "new" && !o.new_v3 => o.new_v3 = true,
            "--from" if o.cmd == "new" && o.new_from.is_none() => {
                let value = take_val("expected example name after --from")?;
                o.new_from = Some(value.into_string().map_err(|_| "invalid example name")?);
            }
            "--stubs" if o.cmd == "new" && !o.new_stubs => o.new_stubs = true,
            "--wrap" if o.cmd == "new" && o.new_wrap.is_none() => {
                let value = take_val("expected STEP file path after --wrap")?;
                if value.is_empty() {
                    return Err("expected non-empty STEP file path after --wrap".into());
                }
                o.new_wrap = Some(value.into());
            }
            "--view"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff") && o.view.is_none() =>
            {
                let value = take_val("expected view preset after --view")?;
                let spec = value.to_str().ok_or("invalid view preset")?;
                o.view = Some(partup::RenderView::parse(spec).map_err(|e| e.to_string())?);
            }
            "--clip" if matches!(o.cmd.as_str(), "render" | "build" | "diff") => {
                let value = take_val("expected clip spec after --clip")?;
                let spec = value.to_str().ok_or("invalid clip spec")?;
                let clip = partup::ClipPlane::parse(spec).map_err(|e| e.to_string())?;
                if !o.clips.contains(&clip) {
                    o.clips.push(clip);
                }
            }
            "--cutout" if matches!(o.cmd.as_str(), "render" | "build" | "diff") => {
                let value = take_val("expected cutout spec after --cutout (e.g. +x,-y)")?;
                let spec = value.to_str().ok_or("invalid cutout spec")?;
                let cutout = partup::Cutout::parse(spec).map_err(|e| e.to_string())?;
                if !o.cutouts.contains(&cutout) {
                    o.cutouts.push(cutout);
                }
            }
            "--slices" if o.cmd == "info" && o.slices.is_none() => {
                let value = take_val("expected AXIS[:COUNT] after --slices")?;
                let spec = value.to_str().ok_or("invalid slices spec")?;
                o.slices = Some(partup::parse_slice_spec(spec).map_err(|e| e.to_string())?);
            }
            "--planes" if o.cmd == "inspect" && !o.inspect.planes => o.inspect.planes = true,
            "--cylinders" if o.cmd == "inspect" && !o.inspect.cylinders => {
                o.inspect.cylinders = true
            }
            "--cones" if o.cmd == "inspect" && !o.inspect.cones => o.inspect.cones = true,
            "--tori" if o.cmd == "inspect" && !o.inspect.tori => o.inspect.tori = true,
            "--stacks" if o.cmd == "inspect" && !o.inspect.stacks => o.inspect.stacks = true,
            "--blends" if o.cmd == "inspect" && !o.inspect.blends => o.inspect.blends = true,
            "--cavities" if o.cmd == "inspect" && !o.inspect.cavities => o.inspect.cavities = true,
            "--edges" if o.cmd == "inspect" && !o.inspect.edges => o.inspect.edges = true,
            "--faces" if o.cmd == "inspect" && !o.inspect_faces => o.inspect_faces = true,
            "--exact" if o.cmd == "inspect" && !o.inspect_exact => o.inspect_exact = true,
            "--contract" if o.cmd == "inspect" && !o.inspect_contract => {
                o.inspect_contract = true;
            }
            "--focus"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff")
                    && o.focus_point.is_none() =>
            {
                let value = take_val("expected X,Y,Z after --focus")?;
                let spec = value.to_str().ok_or("invalid --focus coordinates")?;
                o.focus_point = Some(parse_point3(spec)?);
            }
            "--box"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff")
                    && o.focus_box.is_none() =>
            {
                let value = take_val("expected X0,Y0,Z0,X1,Y1,Z1 after --box")?;
                let spec = value.to_str().ok_or("invalid --box coordinates")?;
                o.focus_box =
                    Some(partup::RenderFocus::parse_box(spec).map_err(|e| e.to_string())?);
            }
            "--edges"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff")
                    && o.render_edges.is_none() =>
            {
                o.render_edges = Some(true);
            }
            "--no-edges"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff")
                    && o.render_edges.is_none() =>
            {
                o.render_edges = Some(false);
            }
            "--hidden-lines"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff")
                    && !o.render_hidden_lines =>
            {
                o.render_hidden_lines = true;
            }
            "--line-art" if matches!(o.cmd.as_str(), "render" | "build") && !o.render_line_art => {
                o.render_line_art = true;
            }
            "--grid" if matches!(o.cmd.as_str(), "render" | "build" | "diff") && !o.render_grid => {
                o.render_grid = true;
            }
            "--mm-per-px"
                if matches!(o.cmd.as_str(), "render" | "build" | "diff")
                    && o.render_mm_per_px.is_none() =>
            {
                let value = take_val("expected positive mm/px scale after --mm-per-px")?;
                let spec = value.to_str().ok_or("invalid --mm-per-px value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && (1e-9..=1e9).contains(n))
                    .ok_or_else(|| {
                        format!(
                            "expected finite scale within 1e-9..=1e9 after --mm-per-px, got '{spec}'"
                        )
                    })?;
                o.render_mm_per_px = Some(v);
            }
            "--explode"
                if matches!(o.cmd.as_str(), "render" | "build") && o.render_explode.is_none() =>
            {
                let value = take_val("expected explode factor in 0..=10 after --explode")?;
                let spec = value.to_str().ok_or("invalid --explode value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && (0.0..=10.0).contains(n))
                    .ok_or_else(|| {
                        format!(
                            "expected finite explode factor within 0..=10 after --explode, got '{spec}'"
                        )
                    })?;
                o.render_explode = Some(if v == 0.0 { 0.0 } else { v });
            }
            "--color-by-solid"
                if matches!(o.cmd.as_str(), "render" | "build")
                    && !o.render_color_by_solid
                    && !has_inline =>
            {
                o.render_color_by_solid = true;
            }
            "--near" if o.cmd == "inspect" && o.near_point.is_none() => {
                let value = take_val("expected X,Y,Z after --near")?;
                let spec = value.to_str().ok_or("invalid --near coordinates")?;
                o.near_point = Some(parse_point3(spec)?);
            }
            "--radius"
                if matches!(o.cmd.as_str(), "inspect" | "render" | "build" | "diff")
                    && o.near_radius.is_none() =>
            {
                let value = take_val("expected radius in mm after --radius")?;
                let spec = value.to_str().ok_or("invalid --radius value")?;
                let r = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n >= 0.0)
                    .ok_or_else(|| format!("expected nonnegative finite radius, got '{spec}'"))?;
                o.near_radius = Some(r);
            }
            "--min-radius" if o.cmd == "inspect" && o.inspect.min_radius_mm.is_none() => {
                let value = take_val("expected nonnegative radius in mm after --min-radius")?;
                let spec = value.to_str().ok_or("invalid --min-radius value")?;
                let r = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n >= 0.0)
                    .ok_or_else(|| format!("expected nonnegative finite radius, got '{spec}'"))?;
                o.inspect.min_radius_mm = Some(if r == 0.0 { 0.0 } else { r });
            }
            "--min-area" if o.cmd == "inspect" && o.inspect.min_area_mm2.is_none() => {
                let value = take_val("expected nonnegative area in mm^2 after --min-area")?;
                let spec = value.to_str().ok_or("invalid --min-area value")?;
                let a = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n >= 0.0)
                    .ok_or_else(|| format!("expected nonnegative finite area, got '{spec}'"))?;
                o.inspect.min_area_mm2 = Some(if a == 0.0 { 0.0 } else { a });
            }
            "--sense" if o.cmd == "inspect" && o.inspect.sense.is_none() => {
                let value = take_val("expected 'concave' or 'convex' after --sense")?;
                let spec = value.to_str().ok_or("invalid --sense value")?;
                o.inspect.sense = Some(partup::parse_surface_sense(spec)?);
            }
            "--limit"
                if matches!(o.cmd.as_str(), "inspect" | "survey" | "diff") && o.limit.is_none() =>
            {
                let value = take_val("expected non-negative integer after --limit")?;
                let spec = value.to_str().ok_or("invalid --limit value")?;
                let n = spec.trim().parse::<usize>().map_err(|_| {
                    format!("expected non-negative integer after --limit, got '{spec}'")
                })?;
                o.limit = Some(n);
            }
            "--part" if o.cmd == "survey" && o.part_index.is_none() => {
                let value = take_val("expected part index after --part")?;
                let spec = value.to_str().ok_or("invalid --part index")?;
                let idx = spec.trim().parse::<usize>().map_err(|_| {
                    format!("expected non-negative integer after --part, got '{spec}'")
                })?;
                o.part_index = Some(idx);
            }
            "--info" if matches!(o.cmd.as_str(), "render" | "build" | "inspect") && !o.info => {
                o.info = true
            }
            "--audit"
                if matches!(o.cmd.as_str(), "check" | "render" | "build" | "inspect")
                    && !o.audit =>
            {
                o.audit = true
            }
            "--assembly"
                if matches!(
                    o.cmd.as_str(),
                    "audit" | "check" | "render" | "build" | "inspect"
                ) && !o.assembly_mode =>
            {
                o.assembly_mode = true
            }
            "--strict" if matches!(o.cmd.as_str(), "audit" | "heal") && !o.strict => {
                o.strict = true
            }
            "--tolerance" if o.cmd == "heal" && o.heal_tolerance.is_none() => {
                let value = take_val("expected positive length in mm after --tolerance")?;
                let spec = value.to_str().ok_or("invalid --tolerance value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n > 0.0)
                    .ok_or_else(|| {
                        format!("expected positive finite length after --tolerance, got '{spec}'")
                    })?;
                o.heal_tolerance = Some(v);
            }
            "--max-move" if o.cmd == "heal" && o.heal_max_move.is_none() => {
                let value = take_val("expected nonnegative length in mm after --max-move")?;
                let spec = value.to_str().ok_or("invalid --max-move value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n >= 0.0)
                    .ok_or_else(|| {
                        format!("expected nonnegative finite length after --max-move, got '{spec}'")
                    })?;
                o.heal_max_move = Some(v);
            }
            "--verify" if o.cmd == "build" && !o.verify => o.verify = true,
            "--max-import-bytes"
                if !matches!(o.cmd.as_str(), "completions" | "example" | "docs")
                    && o.max_import_bytes.is_none() =>
            {
                let value = take_val("expected positive byte count after --max-import-bytes")?;
                let spec = value.to_str().ok_or("invalid --max-import-bytes value")?;
                let n = spec
                    .trim()
                    .parse::<u64>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| {
                        format!("expected positive integer after --max-import-bytes, got '{spec}'")
                    })?;
                o.max_import_bytes = Some(n);
            }
            "--max-triangles"
                if !matches!(
                    o.cmd.as_str(),
                    "completions" | "example" | "docs" | "new" | "heal"
                ) && o.max_triangles.is_none() =>
            {
                let value = take_val("expected positive triangle count after --max-triangles")?;
                let spec = value.to_str().ok_or("invalid --max-triangles value")?;
                let n = spec
                    .trim()
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| {
                        format!("expected positive integer after --max-triangles, got '{spec}'")
                    })?;
                o.max_triangles = Some(n);
            }
            "--min-wall"
                if matches!(
                    o.cmd.as_str(),
                    "audit" | "check" | "render" | "build" | "inspect"
                ) && o.min_wall.is_none() =>
            {
                let value = take_val("expected length in mm after --min-wall")?;
                let spec = value.to_str().ok_or("invalid --min-wall value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n >= 0.0)
                    .ok_or_else(|| {
                        format!("expected nonnegative finite length after --min-wall, got '{spec}'")
                    })?;
                if o.cmd == "check" && v <= 0.0 {
                    return Err("expected positive length after --min-wall for check".into());
                }
                o.min_wall = Some(v);
            }
            "--min-fillet"
                if matches!(
                    o.cmd.as_str(),
                    "audit" | "check" | "render" | "build" | "inspect"
                ) && o.min_fillet.is_none() =>
            {
                let value = take_val("expected radius in mm after --min-fillet")?;
                let spec = value.to_str().ok_or("invalid --min-fillet value")?;
                let v = spec
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite() && *n >= 0.0)
                    .ok_or_else(|| {
                        format!(
                            "expected nonnegative finite radius after --min-fillet, got '{spec}'"
                        )
                    })?;
                o.min_fillet = Some(v);
            }
            "--max-solids"
                if matches!(
                    o.cmd.as_str(),
                    "audit" | "check" | "render" | "build" | "inspect"
                ) && o.max_solids.is_none() =>
            {
                let value = take_val("expected positive integer after --max-solids")?;
                let spec = value.to_str().ok_or("invalid --max-solids value")?;
                let n = spec
                    .trim()
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| {
                        format!("expected positive integer after --max-solids, got '{spec}'")
                    })?;
                o.max_solids = Some(n);
            }
            "--max-cache-mb"
                if matches!(o.cmd.as_str(), "mcp" | "session" | "daemon")
                    && o.max_cache_mb.is_none() =>
            {
                let value = take_val("expected positive MiB count after --max-cache-mb")?;
                let spec = value.to_str().ok_or("invalid --max-cache-mb value")?;
                let n = spec
                    .trim()
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| {
                        format!("expected positive integer MiB after --max-cache-mb, got '{spec}'")
                    })?;
                o.max_cache_mb = Some(n);
            }
            "--socket" if matches!(o.cmd.as_str(), "session" | "daemon") && o.socket.is_none() => {
                let v = take_val("expected socket path after --socket")?;
                if v.is_empty() {
                    return Err("expected non-empty socket path after --socket".into());
                }
                o.socket = Some(v.into());
            }
            "--idle-secs" if o.cmd == "daemon" && o.idle_secs.is_none() => {
                let value = take_val("expected positive seconds after --idle-secs")?;
                let spec = value.to_str().ok_or("invalid --idle-secs value")?;
                let n = spec
                    .trim()
                    .parse::<u64>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| {
                        format!("expected positive integer seconds after --idle-secs, got '{spec}'")
                    })?;
                o.idle_secs = Some(n);
            }
            "--json"
                if !matches!(
                    o.cmd.as_str(),
                    "completions" | "example" | "mcp" | "session" | "daemon"
                ) && !o.json =>
            {
                o.json = true
            }
            "--compact"
                if !matches!(
                    o.cmd.as_str(),
                    "completions" | "example" | "mcp" | "session" | "daemon"
                ) && !o.compact =>
            {
                o.compact = true;
            }
            "-o" | "--output"
                if matches!(o.cmd.as_str(), "build" | "render" | "heal") && o.output.is_none() =>
            {
                let v = take_val("expected an output path")?;
                if v.is_empty() {
                    return Err("expected a non-empty output path".into());
                }
                o.output = Some(v.into());
            }
            "--set"
                if !matches!(
                    o.cmd.as_str(),
                    "new"
                        | "completions"
                        | "example"
                        | "docs"
                        | "heal"
                        | "mcp"
                        | "session"
                        | "daemon"
                ) =>
            {
                let pair = take_val("expected NAME=VALUE after --set")?;
                let (name, n) = pair
                    .to_str()
                    .and_then(|p| p.split_once('='))
                    .ok_or("expected NAME=VALUE after --set")?;
                let n = n
                    .parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite())
                    .ok_or_else(|| format!("expected a finite number for '{name}'"))?;
                if name.is_empty() || o.overrides.insert(name.into(), n).is_some() {
                    return Err(format!("empty or duplicate parameter '{name}'"));
                }
            }
            f if f.starts_with('-') => {
                let valid = cli_completions::flags_for(&o.cmd);
                let suggestion = if valid.contains(&f) {
                    String::new()
                } else {
                    cli_style::did_you_mean_suffix(f, valid)
                };
                return Err(format!(
                    "unknown or repeated option '{f}' for {}{suggestion}",
                    o.cmd
                ));
            }
            _ if o.cmd == "docs" => {
                let topic = arg.into_string().map_err(|_| "invalid docs topic")?;
                o.doc_topics.push(topic);
            }
            _ if o.input.as_os_str().is_empty() => o.input = arg.into(),
            _ if o.cmd == "diff" && o.input_b.is_none() => o.input_b = Some(arg.into()),
            _ => return Err(format!("unexpected argument '{}'", arg.to_string_lossy())),
        }
        if inline_val.is_some() {
            return Err(format!("option '{flag_name}' does not take a value"));
        }
    }
    if o.cmd == "completions" {
        if o.input.as_os_str().is_empty() {
            return Err(format!(
                "missing shell for completions (expected one of: {})",
                cli_completions::SHELLS.join(", ")
            ));
        }
        let shell = o.input.to_str().ok_or("invalid shell name")?;
        let example_names: Vec<&str> = EXAMPLES.iter().map(|(n, _)| *n).collect();
        let docs_topics = cli_docs::topic_names();
        let script = cli_completions::generate_completion(shell, &example_names, &docs_topics)?;
        print!("{script}");
        return Ok(CliOutcome::Done);
    }
    if o.cmd == "new" {
        if o.compact && !o.json {
            return Err("--compact requires --json".into());
        }
        if o.input.as_os_str().is_empty() {
            return Err(if o.new_stubs {
                "missing assembly file path for `partup new --stubs` (e.g. `partup new --stubs sys.asm`)".into()
            } else {
                "missing output file path for new (e.g. `partup new bracket.part`)".into()
            });
        }
        if o.new_stubs && o.new_wrap.is_some() {
            return Err("--stubs cannot be combined with --wrap".into());
        }
        if o.new_stubs && o.new_from.is_some() {
            return Err("--stubs cannot be combined with --from".into());
        }
        if o.new_stubs && o.new_v3 {
            return Err(
                "--stubs cannot be combined with --v3 (version is inferred from the .asm file)"
                    .into(),
            );
        }
        if o.new_wrap.is_some() && o.new_from.is_some() {
            return Err("--wrap cannot be combined with --from".into());
        }
        if o.max_import_bytes.is_some() && o.new_wrap.is_none() {
            return Err("--max-import-bytes on `new` requires --wrap".into());
        }
        if o.new_v3 && o.new_from.is_some() {
            return Err("--v3 cannot be combined with --from".into());
        }
        if let Some(ex) = &o.new_from
            && !EXAMPLES.iter().any(|(name, _)| name == ex)
        {
            let names: Vec<&str> = EXAMPLES.iter().map(|(n, _)| *n).collect();
            let suggestion = cli_style::did_you_mean_suffix(ex, names.iter().copied());
            return Err(format!(
                "unknown example '{ex}'{suggestion}. Run 'partup example' to list names"
            ));
        }
        return Ok(CliOutcome::Run(Box::new(o)));
    }
    if o.cmd == "example" {
        if o.input.as_os_str().is_empty() {
            for (name, _) in EXAMPLES {
                println!("{name}");
            }
        } else {
            let requested = o.input.to_string_lossy();
            let (_, source) = EXAMPLES
                .iter()
                .find(|(name, _)| o.input.as_os_str() == *name)
                .ok_or_else(|| {
                    let names: Vec<&str> = EXAMPLES.iter().map(|(n, _)| *n).collect();
                    let suggestion =
                        cli_style::did_you_mean_suffix(&requested, names.iter().copied());
                    format!(
                        "unknown example '{requested}'{suggestion}. Run 'partup example' to list names"
                    )
                })?;
            print!("{source}");
        }
        return Ok(CliOutcome::Done);
    }
    if o.compact && !o.json {
        return Err("--compact requires --json".into());
    }
    if o.cmd == "docs" {
        let refs: Vec<&str> = o.doc_topics.iter().map(String::as_str).collect();
        cli_docs::print_docs(&refs, o.json)?;
        return Ok(CliOutcome::Done);
    }
    if matches!(o.cmd.as_str(), "mcp" | "session" | "daemon") {
        if !o.input.as_os_str().is_empty() {
            return Err(format!(
                "unexpected positional argument '{}' for {}",
                o.input.display(),
                o.cmd
            ));
        }
        if o.cmd == "session"
            && o.socket.is_some()
            && (o.max_cache_mb.is_some()
                || o.max_import_bytes.is_some()
                || o.max_triangles.is_some())
        {
            return Err(
                "--max-cache-mb, --max-import-bytes, and --max-triangles apply to the daemon, not `partup session --socket`"
                    .into(),
            );
        }
        return Ok(CliOutcome::Run(Box::new(o)));
    }
    if o.input.as_os_str().is_empty() {
        return Err(format!("missing input file for {}", o.cmd));
    }
    if o.cmd == "diff" && o.input_b.is_none() {
        return Err("missing second input file for diff".into());
    }
    if o.cmd == "heal" {
        if !is_step_path(&o.input) {
            return Err("heal requires a .step or .stp input file".into());
        }
        if o.output.is_none() {
            return Err("heal requires -o OUTPUT.step".into());
        }
    }
    if o.watch && !o.render_outputs.is_empty() {
        return Err("--out cannot be combined with --watch".into());
    }
    if o.watch && (o.info || (o.audit && o.cmd != "check")) {
        return Err(format!(
            "--info and --audit cannot be combined with --watch on {}",
            o.cmd
        ));
    }
    if matches!(o.cmd.as_str(), "build" | "diff")
        && o.render_output.is_none()
        && o.render_outputs.is_empty()
        && (o.view.is_some()
            || !o.clips.is_empty()
            || !o.cutouts.is_empty()
            || o.focus_point.is_some()
            || o.focus_box.is_some()
            || o.near_radius.is_some()
            || o.render_edges.is_some()
            || o.render_hidden_lines
            || o.render_line_art
            || o.render_grid
            || o.render_mm_per_px.is_some()
            || o.render_explode.is_some()
            || o.render_color_by_solid
            || (o.cmd == "diff" && o.force))
    {
        return Err(format!(
            "render options on {} require --render PATH{}",
            o.cmd,
            if o.cmd == "build" {
                " or --out VIEW:PATH"
            } else {
                ""
            }
        ));
    }
    if o.cmd == "inspect" {
        if o.inspect_faces && !o.inspect_exact {
            return Err("--faces on inspect requires --exact".into());
        }
        if o.inspect_contract && o.pose.is_some() {
            return Err("--pose cannot be combined with --contract".into());
        }
        if o.inspect_contract
            && (o.inspect.planes
                || o.inspect.cylinders
                || o.inspect.cones
                || o.inspect.tori
                || o.inspect.edges
                || o.inspect.stacks
                || o.inspect.blends
                || o.inspect.cavities
                || o.inspect_exact
                || o.inspect_faces
                || o.near_point.is_some()
                || o.near_radius.is_some()
                || o.inspect.min_radius_mm.is_some()
                || o.inspect.min_area_mm2.is_some()
                || o.inspect.sense.is_some()
                || o.info
                || o.audit
                || o.limit.is_some())
        {
            return Err(
                "--contract cannot be combined with B-rep geometry filters (--planes, --cylinders, --cones, --tori, --edges, --faces, --exact, --stacks, --blends, --cavities, --near, --radius, --min-radius, --min-area, --sense, --limit, --info, --audit)"
                    .into(),
            );
        }
        if o.inspect_exact
            && (o.inspect.planes
                || o.inspect.cylinders
                || o.inspect.cones
                || o.inspect.tori
                || o.inspect.stacks
                || o.inspect.blends
                || o.inspect.cavities
                || o.inspect.min_radius_mm.is_some()
                || o.inspect.min_area_mm2.is_some()
                || o.inspect.sense.is_some()
                || o.info
                || o.audit
                || o.limit.is_some())
        {
            return Err(
                "--exact cannot be combined with summary filters (--planes, --cylinders, --cones, --tori, --stacks, --blends, --cavities, --min-radius, --min-area, --sense, --limit, --info, --audit); use --edges and/or --faces"
                    .into(),
            );
        }
        if !o.inspect.include_all() {
            let has_radius_or_sense_section = o.inspect.cylinders
                || o.inspect.cones
                || o.inspect.tori
                || o.inspect.stacks
                || o.inspect.blends;
            if o.inspect.min_radius_mm.is_some() && !has_radius_or_sense_section {
                return Err(
                    "--min-radius requires --cylinders, --cones, --tori, --stacks, or --blends (or omit section flags)"
                        .into(),
                );
            }
            if o.inspect.sense.is_some() && !has_radius_or_sense_section {
                return Err(
                    "--sense requires --cylinders, --cones, --tori, --stacks, or --blends (or omit section flags)"
                        .into(),
                );
            }
            let has_area_section =
                o.inspect.planes || o.inspect.cylinders || o.inspect.cones || o.inspect.tori;
            if o.inspect.min_area_mm2.is_some() && !has_area_section {
                return Err(
                    "--min-area requires --planes, --cylinders, --cones, or --tori (or omit section flags)"
                        .into(),
                );
            }
        }
        match (o.near_point, o.near_radius) {
            (Some(pt), Some(r)) => o.inspect.near = Some((pt, r)),
            (Some(_), None) => return Err("--near requires --radius R".into()),
            (None, Some(_)) => return Err("--radius requires --near X,Y,Z".into()),
            (None, None) => {
                if o.inspect_exact {
                    return Err("--exact requires --near X,Y,Z and --radius R".into());
                }
            }
        }
    } else if matches!(o.cmd.as_str(), "render" | "build" | "diff") {
        if o.focus_box.is_some() && (o.focus_point.is_some() || o.near_radius.is_some()) {
            return Err("--box cannot be combined with --focus or --radius".into());
        }
        match (o.focus_point, o.near_radius, o.focus_box) {
            (Some(pt), Some(r), None) => {
                o.render_focus =
                    Some(partup::RenderFocus::point_radius(pt, r).map_err(|e| e.to_string())?);
            }
            (Some(_), None, None) => return Err("--focus requires --radius R".into()),
            (None, Some(_), None) => return Err("--radius requires --focus X,Y,Z".into()),
            (None, None, Some(b)) => o.render_focus = Some(b),
            (None, None, None) => {}
            _ => unreachable!(),
        }
    }
    if o.cmd == "survey" && o.part_index.is_some() && !is_step_path(&o.input) {
        return Err("--part requires a .step or .stp input".into());
    }
    if o.cmd == "check" && (o.min_fillet.is_some() || o.assembly_mode) && !o.audit {
        return Err("--min-fillet and --assembly on check require --audit".into());
    }
    if matches!(o.cmd.as_str(), "render" | "build" | "inspect")
        && !o.audit
        && (o.min_wall.is_some()
            || o.min_fillet.is_some()
            || o.max_solids.is_some()
            || o.assembly_mode)
    {
        return Err(format!(
            "--min-wall, --min-fillet, --max-solids, and --assembly on {} require --audit",
            o.cmd
        ));
    }
    if o.pose.is_some() && (is_step_path(&o.input) || is_stl_path(&o.input)) {
        return Err("--pose requires an assembly (.asm) input".into());
    }
    if matches!(
        o.cmd.as_str(),
        "info" | "render" | "inspect" | "survey" | "audit"
    ) && (is_step_path(&o.input) || is_stl_path(&o.input))
        && !o.overrides.is_empty()
    {
        return Err("--set overrides require a .part or .asm input".into());
    }
    if o.cmd == "diff"
        && (is_step_path(&o.input) || is_stl_path(&o.input))
        && o.input_b
            .as_ref()
            .is_some_and(|p| is_step_path(p) || is_stl_path(p))
        && !o.overrides.is_empty()
    {
        return Err("--set overrides require at least one .part or .asm input".into());
    }
    if o.cmd == "build" {
        if o.build_format == Some(BuildFormat::Step) && o.output.as_deref().is_some_and(is_stl_path)
        {
            return Err(
                "--format step conflicts with .stl output path; omit --format or use --stl PATH"
                    .into(),
            );
        }
        if o.build_format == Some(BuildFormat::Stl) && o.output.as_deref().is_some_and(is_step_path)
        {
            return Err(
                "--format stl conflicts with .step/.stp output path; use --stl PATH to export both STEP and STL"
                    .into(),
            );
        }
        if o.output.is_none() {
            let ext = if o.build_format == Some(BuildFormat::Stl) {
                "stl"
            } else {
                "step"
            };
            o.output = Some(o.input.with_extension(ext));
        }
        if o.primary_format() == BuildFormat::Stl {
            if o.stl_output.is_some() {
                return Err(
                    "--stl cannot be combined with --format stl or a .stl -o path (use -o OUT.step --stl OUT.stl to export both)"
                        .into(),
                );
            }
            if o.verify {
                return Err(
                    "--verify checks exported STEP round-trip and cannot be used on STL-only builds (use -o OUT.step --stl OUT.stl --verify for both)"
                        .into(),
                );
            }
            if o.ap242 || o.uuids != partup::UuidPolicy::PartName {
                return Err(
                    "--ap242, --no-uuids, and --uuid-namespace apply only to STEP export".into(),
                );
            }
        }
        if !o.wants_stl() {
            if o.mesh_tol.is_some() {
                return Err(
                    "--mesh-tol requires STL export (-o *.stl, --format stl, or --stl PATH)".into(),
                );
            }
            if o.stl_ascii {
                return Err(
                    "--ascii requires STL export (-o *.stl, --format stl, or --stl PATH)".into(),
                );
            }
        }
    }
    if o.cmd == "render" && o.output.is_none() && o.render_outputs.is_empty() {
        o.output = Some(o.input.with_extension("png"));
    }
    if matches!(o.cmd.as_str(), "build" | "render") {
        let same = |a: &Path, b: &Path| {
            a == b
                || matches!(
                    (canonical_target(a), canonical_target(b)),
                    (Some(ca), Some(cb)) if ca == cb
                )
        };
        let mut seen: Vec<&Path> = Vec::new();
        if let Some(p) = o.output.as_deref() {
            seen.push(p);
        }
        if let Some(p) = o.stl_output.as_deref() {
            if seen.iter().any(|&s| same(s, p)) {
                return Err("--stl path must differ from STEP output path".into());
            }
            seen.push(p);
        }
        if let Some(p) = o.render_output.as_deref() {
            if seen.iter().any(|&s| same(s, p)) {
                return Err("--render path must differ from output / --stl path".into());
            }
            seen.push(p);
        }
        for spec in &o.render_outputs {
            if seen.iter().any(|&s| same(s, &spec.path)) {
                return Err(format!(
                    "duplicate output path '{}' across --out / -o / --stl / --render",
                    spec.path.display()
                ));
            }
            seen.push(&spec.path);
        }
    }
    if o.cmd == "diff"
        && let Some(render_out) = &o.render_output
    {
        let same_path = |target: &Path| {
            render_out == target
                || matches!(
                    (canonical_target(render_out), canonical_target(target)),
                    (Some(a), Some(b)) if a == b
                )
        };
        if same_path(&o.input) || o.input_b.as_deref().is_some_and(same_path) {
            return Err("--render path must differ from input file paths".into());
        }
    }
    Ok(CliOutcome::Run(Box::new(o)))
}

impl Options {
    pub(crate) fn primary_format(&self) -> BuildFormat {
        if let Some(fmt) = self.build_format {
            return fmt;
        }
        if self.output.as_deref().is_some_and(is_stl_path) {
            BuildFormat::Stl
        } else {
            BuildFormat::Step
        }
    }

    pub(crate) fn wants_stl(&self) -> bool {
        self.cmd == "build"
            && (self.primary_format() == BuildFormat::Stl || self.stl_output.is_some())
    }

    pub(crate) fn stl_options(&self) -> partup::StlOptions {
        partup::StlOptions {
            mesh_tol_mm: self.mesh_tol,
            ascii: self.stl_ascii,
        }
    }

    pub(crate) fn assembly_options(&self) -> partup::AssemblyOptions {
        if self.cmd == "check" && self.pose.as_deref() == Some("all") {
            partup::AssemblyOptions {
                pose: None,
                check_all_poses: true,
                sweep_steps: None,
                max_import_bytes: self.max_import_bytes,
                max_stl_triangles: self.max_triangles,
            }
        } else {
            partup::AssemblyOptions {
                pose: self.pose.clone(),
                check_all_poses: false,
                sweep_steps: None,
                max_import_bytes: self.max_import_bytes,
                max_stl_triangles: self.max_triangles,
            }
        }
    }

    pub(crate) fn render_options(&self) -> partup::RenderOptions {
        partup::RenderOptions {
            view: self.view.unwrap_or_default(),
            clips: self.clips.clone(),
            cutouts: self.cutouts.clone(),
            focus: self.render_focus,
            edges: self.render_edges,
            hidden_lines: self.render_hidden_lines,
            line_art: self.render_line_art,
            grid: self.render_grid,
            mm_per_px: self.render_mm_per_px,
            explode: self.render_explode.unwrap_or(0.0),
            color_by_solid: self.render_color_by_solid,
        }
    }

    pub(crate) fn render_options_for(&self, spec: &RenderOutSpec) -> partup::RenderOptions {
        partup::RenderOptions {
            view: spec.view,
            clips: self.clips.clone(),
            cutouts: self.cutouts.clone(),
            focus: self.render_focus,
            edges: self.render_edges,
            hidden_lines: self.render_hidden_lines || spec.hidden_lines,
            line_art: self.render_line_art || spec.line_art,
            grid: self.render_grid || spec.grid,
            mm_per_px: self.render_mm_per_px,
            explode: self.render_explode.unwrap_or(0.0),
            color_by_solid: self.render_color_by_solid,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct MassInfo {
    pub(crate) density_kg_m3: Option<f64>,
    pub(crate) mass_g: Option<f64>,
    pub(crate) mass_lb: Option<f64>,
    pub(crate) center_of_mass_mm: Option<[f64; 3]>,
    pub(crate) known_mass_g: Option<f64>,
    pub(crate) known_components: usize,
    pub(crate) total_components: usize,
}

const GRAMS_PER_LB: f64 = 453.592_37;

pub(crate) fn mass_from_model(model: &partup::Model, volume_mm3: f64) -> MassInfo {
    if let Some(density_g_mm3) = model
        .metadata
        .material
        .as_ref()
        .and_then(|m| m.density_g_mm3)
        && density_g_mm3.is_finite()
        && density_g_mm3 > 0.0
        && volume_mm3.is_finite()
        && volume_mm3 >= 0.0
    {
        let density_kg_m3 = density_g_mm3 * 1e6;
        let mass_g = volume_mm3 * density_g_mm3;
        let mass_lb = mass_g / GRAMS_PER_LB;
        if density_kg_m3.is_finite() && mass_g.is_finite() && mass_lb.is_finite() {
            return MassInfo {
                density_kg_m3: Some(density_kg_m3),
                mass_g: Some(mass_g),
                mass_lb: Some(mass_lb),
                ..MassInfo::default()
            };
        }
    }
    if let Some(declared_g) = model.metadata.mass_g
        && declared_g.is_finite()
        && declared_g >= 0.0
    {
        let mass_lb = declared_g / GRAMS_PER_LB;
        if mass_lb.is_finite() {
            return MassInfo {
                density_kg_m3: None,
                mass_g: Some(declared_g),
                mass_lb: Some(mass_lb),
                ..MassInfo::default()
            };
        }
    }
    MassInfo::default()
}

pub(crate) fn mass_from_assembly(assembly: &partup::Assembly) -> MassInfo {
    if let Some(mass_g) = assembly.mass.mass_g
        && mass_g.is_finite()
        && mass_g > 0.0
    {
        let mass_lb = mass_g / GRAMS_PER_LB;
        if mass_lb.is_finite() {
            return MassInfo {
                density_kg_m3: None,
                mass_g: Some(mass_g),
                mass_lb: Some(mass_lb),
                center_of_mass_mm: assembly.mass.center_of_mass_mm,
                known_mass_g: None,
                known_components: assembly.mass.known_components,
                total_components: assembly.mass.total_components,
            };
        }
    }
    if assembly.mass.partial_coverage {
        return MassInfo {
            known_mass_g: Some(assembly.mass.known_mass_g),
            known_components: assembly.mass.known_components,
            total_components: assembly.mass.total_components,
            ..MassInfo::default()
        };
    }
    MassInfo::default()
}

pub(crate) fn insert_mass_json(
    map: &mut serde_json::Map<String, serde_json::Value>,
    mass: MassInfo,
) {
    if let Some(rho) = mass.density_kg_m3 {
        map.insert("density_kg_m3".into(), json!(rho));
    }
    if let Some(g) = mass.mass_g {
        map.insert("mass_g".into(), json!(g));
    }
    if let Some(lb) = mass.mass_lb {
        map.insert("mass_lb".into(), json!(lb));
    }
    if let Some(com) = mass.center_of_mass_mm {
        map.insert("center_of_mass_mm".into(), json!(com));
    }
    if let Some(known_g) = mass.known_mass_g {
        map.insert(
            "mass_coverage".into(),
            json!({
                "complete": false,
                "known_components": mass.known_components,
                "total_components": mass.total_components,
                "known_mass_g": known_g,
            }),
        );
    }
}

fn procurement_json(m: &partup::ir::Metadata) -> Option<serde_json::Value> {
    if !m.bought && !m.alternative_bought && m.routes.is_empty() && m.designation.is_none() {
        return None;
    }
    let material_json = |m: &partup::ir::Material| {
        json!({
            "name": m.name, "density_g_mm3": m.density_g_mm3, "modulus_mpa": m.modulus_mpa,
            "yield_mpa": m.yield_mpa, "ultimate_mpa": m.ultimate_mpa,
        })
    };
    let routes = m
        .routes
        .iter()
        .enumerate()
        .map(|(index, route)| {
            let mut value = json!({
                "primary": index == 0 && m.primary_route().is_some(),
                "steps": route.steps.iter().map(|step| json!({
                    "name": step.name, "stock": step.stock, "supports": step.supports,
                    "multicolor": step.multicolor, "in_place": step.in_place, "piece": step.piece,
                    "process": step.process, "walls": step.walls, "infill_percent": step.infill_percent,
                    "layer_mm": step.layer_mm,
                })).collect::<Vec<_>>(),
                "label": route.label, "warning": route.warning, "color": route.color,
                "material": route.material.as_ref().map(material_json),
                "planned_material": route.planned_material.as_ref().map(material_json),
            });
            if let Some(sheet) = route.sheet_thickness_mm {
                value["sheet_thickness_mm"] = json!(sheet);
            }
            value
        })
        .collect::<Vec<_>>();
    Some(json!({
        "bought": m.bought, "bought_stock": m.bought_stock,
        "alternative_bought": m.alternative_bought, "note": m.procurement_note,
        "designation": m.designation, "routes": routes,
    }))
}

struct InfoReport<'a> {
    version: Option<partup::LanguageVersion>,
    name: &'a str,
    measurements: &'a Measurements,
    mass: MassInfo,
    procurement: Option<serde_json::Value>,
    angular_speeds_deg_per_s: Option<&'a BTreeMap<String, f64>>,
    faces: usize,
    topology: &'a partup::TopologySummary,
    parameters: &'a [Parameter],
    poses: Option<&'a BTreeMap<String, BTreeMap<String, f64>>>,
    active_pose: Option<&'a str>,
    pmi: bool,
    slices: Option<(partup::ClipAxis, &'a [partup::CrossSection])>,
    as_json: bool,
    compact: bool,
}

fn info(r: InfoReport<'_>) {
    let g = r.measurements;
    if r.as_json {
        let mut payload = if r.compact {
            let parameters = r
                .parameters
                .iter()
                .map(|p| {
                    let mut entry = json!({
                        "name": p.name,
                        "kind": p.kind.as_str(),
                        "value": p.value,
                    });
                    if p.bounded {
                        entry
                            .as_object_mut()
                            .unwrap()
                            .insert("range".into(), json!(p.range));
                    }
                    entry
                })
                .collect::<Vec<_>>();
            json!({
                "name": r.name,
                "dimensions_mm": g.dimensions,
                "bbox_min_mm": g.bbox_min,
                "bbox_max_mm": g.bbox_max,
                "volume_mm3": g.volume,
                "solids": g.solids,
                "faces": r.faces,
                "topology": cli_audit::topology_compact_json(r.topology),
                "parameters": parameters,
                "has_pmi": r.pmi,
            })
        } else {
            let parameters = r
                .parameters
                .iter()
                .map(|p| {
                    json!({
                        "name": p.name,
                        "label": p.label,
                        "kind": p.kind.as_str(),
                        "default": p.default,
                        "value": p.value,
                        "range": p.bounded.then_some(p.range),
                    })
                })
                .collect::<Vec<_>>();
            json!({
                "partdown_version": r.version.map(|v| v as u8),
                "name": r.name,
                "dimensions_mm": g.dimensions,
                "bbox_min_mm": g.bbox_min,
                "bbox_max_mm": g.bbox_max,
                "volume_mm3": g.volume,
                "centroid_mm": g.centroid,
                "solids": g.solids,
                "faces": r.faces,
                "topology": cli_audit::topology_json(r.topology),
                "parameters": parameters,
                "has_pmi": r.pmi,
            })
        };
        insert_mass_json(payload.as_object_mut().unwrap(), r.mass);
        if let Some(procurement) = r.procurement {
            payload
                .as_object_mut()
                .unwrap()
                .insert("procurement".into(), procurement);
        }
        if let Some(rates) = r.angular_speeds_deg_per_s.filter(|rates| !rates.is_empty()) {
            payload
                .as_object_mut()
                .unwrap()
                .insert("angular_speeds_deg_per_s".into(), json!(rates));
        }
        if let Some(poses) = r.poses {
            payload
                .as_object_mut()
                .unwrap()
                .insert("poses".into(), json!(poses));
        }
        if let Some(p) = r.active_pose {
            payload
                .as_object_mut()
                .unwrap()
                .insert("pose".into(), json!(p));
        }
        if let Some((axis, sections)) = r.slices {
            let map = payload.as_object_mut().unwrap();
            map.insert("slice_axis".into(), json!(axis.as_str()));
            map.insert(
                "slices".into(),
                json!(
                    sections
                        .iter()
                        .map(|s| json!({
                            "station_mm": s.station_mm,
                            "area_mm2": s.area_mm2,
                            "extents_mm": s.extents_mm,
                        }))
                        .collect::<Vec<_>>()
                ),
            );
        }
        println!("{payload}");
        return;
    }
    let [x, y, z] = g.dimensions;
    let [x0, y0, z0] = g.bbox_min;
    let [x1, y1, z1] = g.bbox_max;
    println!(
        "{}\n  Size     {x:.3} × {y:.3} × {z:.3} mm\n  Bounds   [{x0:.3}, {y0:.3}, {z0:.3}] .. [{x1:.3}, {y1:.3}, {z1:.3}] mm\n  Volume   {:.3} mm³\n  Solids   {}\n  Faces    {}\n  Topology {}",
        r.name,
        g.volume,
        g.solids,
        r.faces,
        r.topology.format_short()
    );
    if let (Some(mass_g), Some(mass_lb)) = (r.mass.mass_g, r.mass.mass_lb) {
        if let Some(rho) = r.mass.density_kg_m3 {
            println!("  Mass     {mass_g:.3} g ({mass_lb:.4} lb) @ {rho:.1} kg/m³");
        } else {
            println!("  Mass     {mass_g:.3} g ({mass_lb:.4} lb)");
        }
    } else if let Some(known_g) = r.mass.known_mass_g {
        println!(
            "  Mass     incomplete ({}/{} components with density, {known_g:.3} g known)",
            r.mass.known_components, r.mass.total_components
        );
    }
    if let Some([cx, cy, cz]) = r.mass.center_of_mass_mm {
        println!("  CoM      [{cx:.3}, {cy:.3}, {cz:.3}] mm");
    }
    if let Some(p) = r.active_pose {
        println!("  Pose     {p}");
    }
    if let Some((axis, sections)) = r.slices {
        let [u_ax, v_ax] = axis.plane_axes();
        println!(
            "\nCross-sections along {} (mm | area mm² | {u_ax} × {v_ax} mm)",
            axis.as_str()
        );
        for s in sections {
            println!(
                "  {:>8.3}   {:>10.3}   {:.3} × {:.3}",
                s.station_mm, s.area_mm2, s.extents_mm[0], s.extents_mm[1]
            );
        }
    }
    if let Some(rates) = r.angular_speeds_deg_per_s {
        for (name, rate) in rates {
            println!("  {name} = {rate} deg/s");
        }
    }
    if !r.parameters.is_empty() {
        println!("\nParameters (override with --set NAME=VALUE)");
    }
    for p in r.parameters {
        let bounds = if p.bounded {
            format!("   range {}..{}", p.range[0], p.range[1])
        } else {
            String::new()
        };
        println!(
            "  {} = {}   {}   default {}{bounds}",
            p.name,
            p.value,
            p.kind.as_str(),
            p.default
        );
    }
    if let Some(poses) = r.poses
        && !poses.is_empty()
    {
        println!("\nPoses (activate with --pose NAME)");
        for (name, coords) in poses {
            let axes = coords
                .iter()
                .map(|(k, v)| format!("{k}: {v}"))
                .collect::<Vec<_>>()
                .join(", ");
            println!("  {name} = [{axes}]");
        }
    }
}

const DEFAULT_COMPACT_INSPECT_LIMIT: usize = 50;

fn dist2_pt(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

fn bbox_center(lo: [f64; 3], hi: [f64; 3]) -> [f64; 3] {
    [
        0.5 * (lo[0] + hi[0]),
        0.5 * (lo[1] + hi[1]),
        0.5 * (lo[2] + hi[2]),
    ]
}

fn point_to_aabb_dist2(pt: [f64; 3], lo: [f64; 3], hi: [f64; 3]) -> f64 {
    let mut sum = 0.0;
    for i in 0..3 {
        let clamped = pt[i].clamp(lo[i], hi[i]);
        let d = pt[i] - clamped;
        sum += d * d;
    }
    sum
}

fn sorted_indices<T>(
    items: &[T],
    near: Option<[f64; 3]>,
    pos: impl Fn(&T) -> [f64; 3],
) -> Vec<usize> {
    let mut idxs: Vec<usize> = (0..items.len()).collect();
    if let Some(pt) = near {
        idxs.sort_by(|&a, &b| {
            dist2_pt(pos(&items[a]), pt)
                .total_cmp(&dist2_pt(pos(&items[b]), pt))
                .then_with(|| a.cmp(&b))
        });
    }
    idxs
}

fn sorted_indices_aabb<T>(
    items: &[T],
    near: Option<[f64; 3]>,
    aabb: impl Fn(&T) -> ([f64; 3], [f64; 3]),
    rep: impl Fn(&T) -> [f64; 3],
) -> Vec<usize> {
    let mut idxs: Vec<usize> = (0..items.len()).collect();
    if let Some(pt) = near {
        idxs.sort_by(|&a, &b| {
            let (alo, ahi) = aabb(&items[a]);
            let (blo, bhi) = aabb(&items[b]);
            point_to_aabb_dist2(pt, alo, ahi)
                .total_cmp(&point_to_aabb_dist2(pt, blo, bhi))
                .then_with(|| dist2_pt(rep(&items[a]), pt).total_cmp(&dist2_pt(rep(&items[b]), pt)))
                .then_with(|| a.cmp(&b))
        });
    }
    idxs
}

fn merge_audit_reports(
    mut quality: partup::AuditReport,
    verify: Option<partup::AuditReport>,
) -> partup::AuditReport {
    if let Some(v) = verify {
        quality.passed &= v.passed;
        quality.solid_valid &= v.solid_valid;
        for w in v.warnings {
            if !quality
                .warnings
                .iter()
                .any(|existing| existing.code == w.code && existing.message == w.message)
            {
                quality.warnings.push(w);
            }
        }
    }
    quality
}

fn inspect_effective_limit(
    compact: bool,
    limit: Option<usize>,
    near: Option<[f64; 3]>,
) -> Option<usize> {
    match limit {
        Some(0) => None,
        Some(n) => Some(n),
        None if compact && near.is_none() => Some(DEFAULT_COMPACT_INSPECT_LIMIT),
        None => None,
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn inspect_payload_json(
    file: &Path,
    name: &str,
    g: &Measurements,
    report: &partup::InspectReport,
    warnings: &[String],
    compact: bool,
    limit: Option<usize>,
    near: Option<[f64; 3]>,
) -> serde_json::Value {
    let cap = inspect_effective_limit(compact, limit, near);
    let mut any_truncated = false;
    let mut payload = if compact {
        json!({
            "ok": true,
            "command": "inspect",
            "file": file.to_string_lossy(),
            "name": name,
            "dimensions_mm": g.dimensions,
            "total_faces": report.total_faces,
            "matched_faces": report.matched_faces,
            "total_edges": report.total_edges,
            "counts": {
                "planes": report.counts.planes,
                "cylinders": report.counts.cylinders,
                "cones": report.counts.cones,
                "tori": report.counts.tori,
                "spheres": report.counts.spheres,
                "other": report.counts.other,
            },
            "warnings": warnings.iter().take(10).collect::<Vec<_>>(),
            "errors": [],
        })
    } else {
        json!({
            "ok": true,
            "command": "inspect",
            "file": file.to_string_lossy(),
            "name": name,
            "dimensions_mm": g.dimensions,
            "bbox_min_mm": g.bbox_min,
            "bbox_max_mm": g.bbox_max,
            "volume_mm3": g.volume,
            "centroid_mm": g.centroid,
            "solids": g.solids,
            "total_faces": report.total_faces,
            "matched_faces": report.matched_faces,
            "total_edges": report.total_edges,
            "counts": {
                "planes": report.counts.planes,
                "cylinders": report.counts.cylinders,
                "cones": report.counts.cones,
                "tori": report.counts.tori,
                "spheres": report.counts.spheres,
                "other": report.counts.other,
            },
            "warnings": warnings,
            "errors": [],
        })
    };
    let map = payload.as_object_mut().unwrap();
    let mut record_cap =
        |map: &mut serde_json::Map<String, serde_json::Value>, key: &str, total: usize| -> usize {
            let shown = cap.map_or(total, |c| total.min(c));
            if shown < total {
                any_truncated = true;
            }
            if compact || shown < total {
                map.insert(format!("{key}_total"), json!(total));
                map.insert(format!("{key}_returned"), json!(shown));
            }
            shown
        };
    if let Some(planes) = &report.planes {
        let order = sorted_indices_aabb(
            planes,
            near,
            |p| (p.bbox_min_mm, p.bbox_max_mm),
            |p| bbox_center(p.bbox_min_mm, p.bbox_max_mm),
        );
        let shown = record_cap(map, "planes", planes.len());
        map.insert(
            "planes".into(),
            if compact {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let p = &planes[i];
                            json!({
                                "normal": p.normal,
                                "offset_mm": p.offset_mm,
                                "face_count": p.face_count,
                                "total_area_mm2": p.total_area_mm2,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            } else {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let p = &planes[i];
                            json!({
                                "normal": p.normal,
                                "offset_mm": p.offset_mm,
                                "face_count": p.face_count,
                                "face_ids": p.face_ids,
                                "total_area_mm2": p.total_area_mm2,
                                "bbox_min_mm": p.bbox_min_mm,
                                "bbox_max_mm": p.bbox_max_mm,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            },
        );
    }
    if let Some(cylinders) = &report.cylinders {
        let order = sorted_indices_aabb(
            cylinders,
            near,
            |c| (c.bbox_min_mm, c.bbox_max_mm),
            |c| c.center_mm,
        );
        let shown = record_cap(map, "cylinders", cylinders.len());
        map.insert(
            "cylinders".into(),
            if compact {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let c = &cylinders[i];
                            json!({
                                "face_id": c.face_id,
                                "center_mm": c.center_mm,
                                "axis": c.axis,
                                "radius_mm": c.radius_mm,
                                "axial_span_mm": c.axial_span_mm,
                                "sense": c.sense,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            } else {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let c = &cylinders[i];
                            json!({
                                "face_id": c.face_id,
                                "center_mm": c.center_mm,
                                "axis": c.axis,
                                "radius_mm": c.radius_mm,
                                "axial_span_mm": c.axial_span_mm,
                                "area_mm2": c.area_mm2,
                                "bbox_min_mm": c.bbox_min_mm,
                                "bbox_max_mm": c.bbox_max_mm,
                                "sense": c.sense,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            },
        );
    }
    if let Some(cones) = &report.cones {
        let order = sorted_indices_aabb(
            cones,
            near,
            |c| (c.bbox_min_mm, c.bbox_max_mm),
            |c| c.origin_mm,
        );
        let shown = record_cap(map, "cones", cones.len());
        map.insert(
            "cones".into(),
            if compact {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let c = &cones[i];
                            json!({
                                "face_id": c.face_id,
                                "origin_mm": c.origin_mm,
                                "axis": c.axis,
                                "radius_mm": c.radius_mm,
                                "half_angle_deg": c.half_angle_deg,
                                "sense": c.sense,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            } else {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let c = &cones[i];
                            json!({
                                "face_id": c.face_id,
                                "origin_mm": c.origin_mm,
                                "axis": c.axis,
                                "radius_mm": c.radius_mm,
                                "half_angle_deg": c.half_angle_deg,
                                "axial_span_mm": c.axial_span_mm,
                                "area_mm2": c.area_mm2,
                                "bbox_min_mm": c.bbox_min_mm,
                                "bbox_max_mm": c.bbox_max_mm,
                                "sense": c.sense,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            },
        );
    }
    if let Some(tori) = &report.tori {
        let order = sorted_indices_aabb(
            tori,
            near,
            |t| (t.bbox_min_mm, t.bbox_max_mm),
            |t| t.center_mm,
        );
        let shown = record_cap(map, "tori", tori.len());
        map.insert(
            "tori".into(),
            if compact {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let t = &tori[i];
                            json!({
                                "face_id": t.face_id,
                                "center_mm": t.center_mm,
                                "major_radius_mm": t.major_radius_mm,
                                "minor_radius_mm": t.minor_radius_mm,
                                "sense": t.sense,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            } else {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let t = &tori[i];
                            json!({
                                "face_id": t.face_id,
                                "center_mm": t.center_mm,
                                "axis": t.axis,
                                "major_radius_mm": t.major_radius_mm,
                                "minor_radius_mm": t.minor_radius_mm,
                                "axial_span_mm": t.axial_span_mm,
                                "area_mm2": t.area_mm2,
                                "bbox_min_mm": t.bbox_min_mm,
                                "bbox_max_mm": t.bbox_max_mm,
                                "sense": t.sense,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            },
        );
    }
    if let Some(edges) = &report.edges {
        let order = sorted_indices(edges, near, |e| e.midpoint_mm);
        let shown = record_cap(map, "edges", edges.len());
        map.insert(
            "edges".into(),
            if compact {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let e = &edges[i];
                            json!({
                                "edge_id": e.edge_id,
                                "midpoint_mm": e.midpoint_mm,
                                "length_mm": e.length_mm,
                                "curve_kind": e.curve_kind,
                                "radius_mm": e.radius_mm,
                                "dihedral_deg": e.dihedral_deg,
                                "sharp": e.sharp,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            } else {
                json!(
                    order
                        .into_iter()
                        .take(shown)
                        .map(|i| {
                            let e = &edges[i];
                            json!({
                                "edge_id": e.edge_id,
                                "midpoint_mm": e.midpoint_mm,
                                "start_mm": e.start_mm,
                                "end_mm": e.end_mm,
                                "length_mm": e.length_mm,
                                "curve_kind": e.curve_kind,
                                "radius_mm": e.radius_mm,
                                "dihedral_deg": e.dihedral_deg,
                                "sharp": e.sharp,
                                "adjacent_face_ids": e.adjacent_face_ids,
                                "adjacent_normals": e.adjacent_normals,
                            })
                        })
                        .collect::<Vec<_>>()
                )
            },
        );
    }
    if let Some(stacks) = &report.coaxial_stacks {
        let order = sorted_indices(stacks, near, |s| s.axis_origin_mm);
        let shown = record_cap(map, "coaxial_stacks", stacks.len());
        let sliced: Vec<_> = order
            .into_iter()
            .take(shown)
            .map(|i| stacks[i].clone())
            .collect();
        map.insert(
            "coaxial_stacks".into(),
            if compact {
                json!(
                    sliced
                        .iter()
                        .map(|s| json!({
                            "axis_origin_mm": s.axis_origin_mm,
                            "axis": s.axis,
                            "kind": s.kind,
                            "through": s.through,
                            "axial_span_mm": s.axial_span_mm,
                            "segment_count": s.segments.len(),
                        }))
                        .collect::<Vec<_>>()
                )
            } else {
                coaxial_stacks_json(&sliced)
            },
        );
    }
    if let Some(blends) = &report.blend_chains {
        let order = sorted_indices(blends, near, |c| c.centroid_mm);
        let shown = record_cap(map, "blend_chains", blends.len());
        let sliced: Vec<_> = order
            .into_iter()
            .take(shown)
            .map(|i| blends[i].clone())
            .collect();
        map.insert(
            "blend_chains".into(),
            if compact {
                json!(
                    sliced
                        .iter()
                        .map(|c| json!({
                            "radius_mm": c.radius_mm,
                            "sense": c.sense,
                            "face_count": c.face_ids.len(),
                            "centroid_mm": c.centroid_mm,
                        }))
                        .collect::<Vec<_>>()
                )
            } else {
                blend_chains_json(&sliced)
            },
        );
    }
    if let Some(cavities) = &report.cavity_pairings {
        let order = sorted_indices_aabb(
            cavities,
            near,
            |p| (p.overlap_bbox_min_mm, p.overlap_bbox_max_mm),
            |p| bbox_center(p.overlap_bbox_min_mm, p.overlap_bbox_max_mm),
        );
        let shown = record_cap(map, "cavity_pairings", cavities.len());
        let sliced: Vec<_> = order
            .into_iter()
            .take(shown)
            .map(|i| cavities[i].clone())
            .collect();
        map.insert(
            "cavity_pairings".into(),
            if compact {
                json!(
                    sliced
                        .iter()
                        .map(|p| json!({
                            "axis_normal": p.axis_normal,
                            "cap_thickness_mm": p.cap_thickness_mm,
                            "outer_kind": p.outer_kind,
                            "inner_kind": p.inner_kind,
                        }))
                        .collect::<Vec<_>>()
                )
            } else {
                cavity_pairings_json(&sliced)
            },
        );
    }
    if compact || any_truncated {
        map.insert("truncated".into(), json!(any_truncated));
    }
    if any_truncated {
        map.insert(
            "hint".into(),
            json!("Pass --near X,Y,Z --radius R or --limit 0 for full list"),
        );
    }
    payload
}

struct InspectPrint<'a> {
    file: &'a Path,
    name: &'a str,
    pose: Option<&'a str>,
    g: &'a Measurements,
    mass: MassInfo,
    faces: usize,
    topology: &'a partup::TopologySummary,
    report: &'a partup::InspectReport,
    warnings: &'a [String],
    as_json: bool,
    compact: bool,
    limit: Option<usize>,
    near: Option<[f64; 3]>,
    include_info: bool,
    audit_report: Option<&'a partup::AuditReport>,
}

fn info_summary_json(
    name: &str,
    g: &Measurements,
    mass: MassInfo,
    faces: usize,
    topology: &partup::TopologySummary,
    compact: bool,
) -> serde_json::Value {
    let mut obj = json!({
        "name": name,
        "dimensions_mm": g.dimensions,
        "bbox_min_mm": g.bbox_min,
        "bbox_max_mm": g.bbox_max,
        "volume_mm3": g.volume,
        "solids": g.solids,
        "faces": faces,
        "topology": if compact {
            cli_audit::topology_compact_json(topology)
        } else {
            cli_audit::topology_json(topology)
        },
    });
    let map = obj.as_object_mut().unwrap();
    if !compact {
        map.insert("centroid_mm".into(), json!(g.centroid));
    }
    insert_mass_json(map, mass);
    obj
}

fn print_inspect(p: &InspectPrint<'_>) {
    let InspectPrint {
        file,
        name,
        pose,
        g,
        mass,
        faces,
        topology,
        report,
        warnings,
        as_json,
        compact,
        limit,
        near,
        include_info,
        audit_report,
    } = *p;
    if as_json {
        let mut payload =
            inspect_payload_json(file, name, g, report, warnings, compact, limit, near);
        let map = payload.as_object_mut().unwrap();
        if let Some(p) = pose {
            map.insert("pose".into(), json!(p));
        }
        if include_info {
            map.insert(
                "info".into(),
                info_summary_json(name, g, mass, faces, topology, compact),
            );
        }
        if let Some(rep) = audit_report {
            map.insert(
                "audit".into(),
                if compact {
                    cli_audit::audit_report_compact_json(rep)
                } else {
                    cli_audit::audit_report_json(rep)
                },
            );
        }
        println!("{payload}");
        return;
    }
    let cap = inspect_effective_limit(false, limit, near);
    let take_n = |total: usize| cap.map_or(total, |c| total.min(c));
    println!(
        "{name} ({} matched / {} total faces, {} edges: {} planes, {} cylinders, {} cones, {} tori, {} spheres, {} other)",
        report.matched_faces,
        report.total_faces,
        report.total_edges,
        report.counts.planes,
        report.counts.cylinders,
        report.counts.cones,
        report.counts.tori,
        report.counts.spheres,
        report.counts.other
    );
    if let Some(planes) = &report.planes
        && !planes.is_empty()
    {
        let order = sorted_indices_aabb(
            planes,
            near,
            |p| (p.bbox_min_mm, p.bbox_max_mm),
            |p| bbox_center(p.bbox_min_mm, p.bbox_max_mm),
        );
        let shown = take_n(planes.len());
        println!("\nPlanes");
        for i in order.into_iter().take(shown) {
            let p = &planes[i];
            println!(
                "  n=[{:.3},{:.3},{:.3}] offset={:.3} mm  faces={}  area={:.2} mm²",
                p.normal[0], p.normal[1], p.normal[2], p.offset_mm, p.face_count, p.total_area_mm2
            );
        }
        if shown < planes.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                planes.len()
            );
        }
    }
    if let Some(cylinders) = &report.cylinders
        && !cylinders.is_empty()
    {
        let order = sorted_indices_aabb(
            cylinders,
            near,
            |c| (c.bbox_min_mm, c.bbox_max_mm),
            |c| c.center_mm,
        );
        let shown = take_n(cylinders.len());
        println!("\nCylinders");
        for i in order.into_iter().take(shown) {
            let c = &cylinders[i];
            println!(
                "  #{} {} r={:.3} mm  center=[{:.2},{:.2},{:.2}]  axis=[{:.3},{:.3},{:.3}]  span=[{:.2},{:.2}]",
                c.face_id,
                c.sense,
                c.radius_mm,
                c.center_mm[0],
                c.center_mm[1],
                c.center_mm[2],
                c.axis[0],
                c.axis[1],
                c.axis[2],
                c.axial_span_mm[0],
                c.axial_span_mm[1],
            );
        }
        if shown < cylinders.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                cylinders.len()
            );
        }
    }
    if let Some(cones) = &report.cones
        && !cones.is_empty()
    {
        let order = sorted_indices_aabb(
            cones,
            near,
            |c| (c.bbox_min_mm, c.bbox_max_mm),
            |c| c.origin_mm,
        );
        let shown = take_n(cones.len());
        println!("\nCones");
        for i in order.into_iter().take(shown) {
            let c = &cones[i];
            println!(
                "  #{} {} r={:.3} mm  half_angle={:.2}°  span=[{:.2},{:.2}]",
                c.face_id,
                c.sense,
                c.radius_mm,
                c.half_angle_deg,
                c.axial_span_mm[0],
                c.axial_span_mm[1],
            );
        }
        if shown < cones.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                cones.len()
            );
        }
    }
    if let Some(tori) = &report.tori
        && !tori.is_empty()
    {
        let order = sorted_indices_aabb(
            tori,
            near,
            |t| (t.bbox_min_mm, t.bbox_max_mm),
            |t| t.center_mm,
        );
        let shown = take_n(tori.len());
        println!("\nTori");
        for i in order.into_iter().take(shown) {
            let t = &tori[i];
            println!(
                "  #{} {} R={:.3} mm  r={:.3} mm  center=[{:.2},{:.2},{:.2}]",
                t.face_id,
                t.sense,
                t.major_radius_mm,
                t.minor_radius_mm,
                t.center_mm[0],
                t.center_mm[1],
                t.center_mm[2],
            );
        }
        if shown < tori.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                tori.len()
            );
        }
    }
    if let Some(edges) = &report.edges
        && !edges.is_empty()
    {
        let order = sorted_indices(edges, near, |e| e.midpoint_mm);
        let shown = take_n(edges.len());
        println!("\nEdges ({})", edges.len());
        for i in order.into_iter().take(shown) {
            let e = &edges[i];
            let rad = e.radius_mm.map_or(String::new(), |r| format!(" r={r:.3}"));
            let dih = e
                .dihedral_deg
                .map_or(String::new(), |d| format!(" dihedral={d:.1}°"));
            let kind_tag = if e.sharp { "sharp" } else { "smooth" };
            println!(
                "  #{} {}{} {kind_tag} len={:.3} mm  mid=[{:.3},{:.3},{:.3}]{dih}  faces={:?}",
                e.edge_id,
                e.curve_kind,
                rad,
                e.length_mm,
                e.midpoint_mm[0],
                e.midpoint_mm[1],
                e.midpoint_mm[2],
                e.adjacent_face_ids,
            );
        }
        if shown < edges.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                edges.len()
            );
        }
    }
    if let Some(stacks) = &report.coaxial_stacks
        && !stacks.is_empty()
    {
        let order = sorted_indices(stacks, near, |s| s.axis_origin_mm);
        let shown = take_n(stacks.len());
        let sliced: Vec<_> = order
            .into_iter()
            .take(shown)
            .map(|i| stacks[i].clone())
            .collect();
        println!("\nCoaxial stacks");
        print_coaxial_stacks_human(&sliced);
        if shown < stacks.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                stacks.len()
            );
        }
    }
    if let Some(blends) = &report.blend_chains
        && !blends.is_empty()
    {
        let order = sorted_indices(blends, near, |c| c.centroid_mm);
        let shown = take_n(blends.len());
        let sliced: Vec<_> = order
            .into_iter()
            .take(shown)
            .map(|i| blends[i].clone())
            .collect();
        println!("\nBlend chains");
        print_blend_chains_human(&sliced);
        if shown < blends.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                blends.len()
            );
        }
    }
    if let Some(cavities) = &report.cavity_pairings
        && !cavities.is_empty()
    {
        let order = sorted_indices_aabb(
            cavities,
            near,
            |p| (p.overlap_bbox_min_mm, p.overlap_bbox_max_mm),
            |p| bbox_center(p.overlap_bbox_min_mm, p.overlap_bbox_max_mm),
        );
        let shown = take_n(cavities.len());
        let sliced: Vec<_> = order
            .into_iter()
            .take(shown)
            .map(|i| cavities[i].clone())
            .collect();
        println!("\nCavity pairings");
        print_cavity_pairings_human(&sliced);
        if shown < cavities.len() {
            println!(
                "  ... (showing {shown} of {}; pass --limit 0 for all)",
                cavities.len()
            );
        }
    }
}

pub(crate) fn coaxial_stacks_json(stacks: &[partup::CoaxialStack]) -> serde_json::Value {
    json!(
        stacks
            .iter()
            .map(|s| json!({
                "axis_origin_mm": s.axis_origin_mm,
                "axis": s.axis,
                "kind": s.kind,
                "through": s.through,
                "axial_span_mm": s.axial_span_mm,
                "segments": s.segments.iter().map(|seg| json!({
                    "face_ids": seg.face_ids,
                    "surface_kind": seg.surface_kind,
                    "sense": seg.sense,
                    "diameter_mm": seg.diameter_mm,
                    "axial_span_mm": seg.axial_span_mm,
                    "role": seg.role,
                    "transition_to_next": seg.transition_to_next,
                })).collect::<Vec<_>>(),
            }))
            .collect::<Vec<_>>()
    )
}

pub(crate) fn blend_chains_json(chains: &[partup::BlendChain]) -> serde_json::Value {
    json!(
        chains
            .iter()
            .map(|c| json!({
                "radius_mm": c.radius_mm,
                "sense": c.sense,
                "face_ids": c.face_ids,
                "bbox_min_mm": c.bbox_min_mm,
                "bbox_max_mm": c.bbox_max_mm,
                "centroid_mm": c.centroid_mm,
                "side_normal": c.side_normal,
                "adjacent_face_ids": c.adjacent_face_ids,
            }))
            .collect::<Vec<_>>()
    )
}

pub(crate) fn cavity_pairings_json(pairings: &[partup::CavityPairing]) -> serde_json::Value {
    json!(
        pairings
            .iter()
            .map(|p| json!({
                "axis_normal": p.axis_normal,
                "outer_face_id": p.outer_face_id,
                "inner_face_id": p.inner_face_id,
                "outer_offset_mm": p.outer_offset_mm,
                "inner_offset_mm": p.inner_offset_mm,
                "cap_thickness_mm": p.cap_thickness_mm,
                "overlap_bbox_min_mm": p.overlap_bbox_min_mm,
                "overlap_bbox_max_mm": p.overlap_bbox_max_mm,
                "outer_kind": p.outer_kind,
                "inner_kind": p.inner_kind,
            }))
            .collect::<Vec<_>>()
    )
}

pub(crate) fn print_coaxial_stacks_human(stacks: &[partup::CoaxialStack]) {
    for s in stacks {
        let through = match s.through {
            Some(true) => " through",
            Some(false) => " blind",
            None => "",
        };
        println!(
            "  {}{} axis=[{:.3},{:.3},{:.3}] origin=[{:.2},{:.2},{:.2}] span=[{:.2},{:.2}] ({} segments)",
            s.kind,
            through,
            s.axis[0],
            s.axis[1],
            s.axis[2],
            s.axis_origin_mm[0],
            s.axis_origin_mm[1],
            s.axis_origin_mm[2],
            s.axial_span_mm[0],
            s.axial_span_mm[1],
            s.segments.len()
        );
        for seg in &s.segments {
            let tr = seg
                .transition_to_next
                .map_or(String::new(), |t| format!(" -> {t}"));
            println!(
                "    {} Ø[{:.2}..{:.2}] mm span=[{:.2},{:.2}] faces={:?}{tr}",
                seg.role,
                seg.diameter_mm[0],
                seg.diameter_mm[1],
                seg.axial_span_mm[0],
                seg.axial_span_mm[1],
                seg.face_ids
            );
        }
    }
}

pub(crate) fn print_blend_chains_human(chains: &[partup::BlendChain]) {
    for c in chains {
        let side = c.side_normal.map_or(String::new(), |n| {
            format!(" side=[{:.2},{:.2},{:.2}]", n[0], n[1], n[2])
        });
        println!(
            "  {} R={:.3} mm  {} face(s) {:?}  centroid=[{:.2},{:.2},{:.2}]{side}  adj={:?}",
            c.sense,
            c.radius_mm,
            c.face_ids.len(),
            c.face_ids,
            c.centroid_mm[0],
            c.centroid_mm[1],
            c.centroid_mm[2],
            c.adjacent_face_ids
        );
    }
}

pub(crate) fn print_cavity_pairings_human(pairings: &[partup::CavityPairing]) {
    for p in pairings {
        println!(
            "  {} #{} ({:.2}) over {} #{} ({:.2})  thickness={:.3} mm  n=[{:.2},{:.2},{:.2}]",
            p.outer_kind,
            p.outer_face_id,
            p.outer_offset_mm,
            p.inner_kind,
            p.inner_face_id,
            p.inner_offset_mm,
            p.cap_thickness_mm,
            p.axis_normal[0],
            p.axis_normal[1],
            p.axis_normal[2]
        );
    }
}

fn surface_change_json(c: &partup::SurfaceChange) -> serde_json::Value {
    json!({
        "kind": c.kind,
        "summary": c.summary,
        "area_mm2": c.area_mm2,
        "bbox_min_mm": c.bbox_min_mm,
        "bbox_max_mm": c.bbox_max_mm,
        "sense": c.sense,
    })
}

struct DiffView<'a> {
    file_a: &'a Path,
    file_b: &'a Path,
    diff: &'a partup::DiffReport,
    #[cfg(feature = "survey")]
    ranked: Option<&'a partup::RankedDiffReport>,
    render_output: Option<(&'a Path, &'a partup::RenderOptions)>,
    warnings: &'a [String],
    as_json: bool,
    compact: bool,
    limit: Option<usize>,
}

pub(crate) fn diff_payload_json(v: &DiffView<'_>) -> serde_json::Value {
    let DiffView {
        file_a,
        file_b,
        diff,
        #[cfg(feature = "survey")]
        ranked,
        render_output,
        warnings,
        as_json: _,
        compact,
        limit,
    } = *v;
    #[cfg(feature = "survey")]
    let unchanged = diff.unchanged
        && !ranked.is_some_and(|r| r.verdict == "changed" || r.pmi_diff.has_pmi_changes);
    #[cfg(not(feature = "survey"))]
    let unchanged = diff.unchanged;

    let cap = match limit {
        Some(0) => None,
        Some(n) => Some(n),
        None if compact => Some(10),
        None => None,
    };
    let added_shown = cap.map_or(diff.added_surfaces.len(), |c| {
        diff.added_surfaces.len().min(c)
    });
    let removed_shown = cap.map_or(diff.removed_surfaces.len(), |c| {
        diff.removed_surfaces.len().min(c)
    });
    let surface_truncated =
        added_shown < diff.added_surfaces.len() || removed_shown < diff.removed_surfaces.len();
    #[cfg(feature = "survey")]
    let analysis_json = ranked.map(|r| {
        if compact {
            cli_survey::ranked_diff_compact_json(r, limit)
        } else {
            cli_survey::ranked_diff_json(r, limit)
        }
    });
    #[cfg(feature = "survey")]
    let analysis_truncated = analysis_json
        .as_ref()
        .is_some_and(|a| a["truncated"].as_bool().unwrap_or(false));
    #[cfg(not(feature = "survey"))]
    let analysis_truncated = false;
    let truncated = surface_truncated || analysis_truncated;

    let mut payload = if compact {
        json!({
            "ok": true,
            "command": "diff",
            "file_a": file_a.to_string_lossy(),
            "file_b": file_b.to_string_lossy(),
            "unchanged": unchanged,
            "delta_volume_mm3": diff.delta_volume_mm3,
            "delta_bbox_min_mm": diff.delta_bbox_min_mm,
            "delta_bbox_max_mm": diff.delta_bbox_max_mm,
            "delta_faces": diff.delta_faces,
            "delta_solids": diff.delta_solids,
            "changed_region_bbox_mm": diff.changed_region_bbox_mm,
            "added_surface_count": diff.added_surfaces.len(),
            "removed_surface_count": diff.removed_surfaces.len(),
            "added_surfaces_returned": added_shown,
            "removed_surfaces_returned": removed_shown,
            "added_surfaces": diff.added_surfaces.iter().take(added_shown).map(|s| &s.summary).collect::<Vec<_>>(),
            "removed_surfaces": diff.removed_surfaces.iter().take(removed_shown).map(|s| &s.summary).collect::<Vec<_>>(),
            "warnings": warnings.iter().take(10).collect::<Vec<_>>(),
            "errors": [],
        })
    } else {
        json!({
            "ok": true,
            "command": "diff",
            "file_a": file_a.to_string_lossy(),
            "file_b": file_b.to_string_lossy(),
            "unchanged": unchanged,
            "delta_volume_mm3": diff.delta_volume_mm3,
            "delta_bbox_min_mm": diff.delta_bbox_min_mm,
            "delta_bbox_max_mm": diff.delta_bbox_max_mm,
            "delta_faces": diff.delta_faces,
            "delta_solids": diff.delta_solids,
            "changed_region_bbox_mm": diff.changed_region_bbox_mm,
            "added_surfaces": diff.added_surfaces.iter().take(added_shown).map(surface_change_json).collect::<Vec<_>>(),
            "removed_surfaces": diff.removed_surfaces.iter().take(removed_shown).map(surface_change_json).collect::<Vec<_>>(),
            "warnings": warnings,
            "errors": [],
        })
    };
    let map = payload.as_object_mut().unwrap();
    #[cfg(feature = "survey")]
    if let Some(analysis) = analysis_json {
        map.insert("analysis".into(), analysis);
    }
    if compact || truncated {
        map.insert("truncated".into(), json!(truncated));
    }
    if truncated {
        map.insert("hint".into(), json!("Pass --limit 0 for full list"));
    }
    if let Some((path, ro)) = render_output {
        map.insert("render_output".into(), json!(path.to_string_lossy()));
        map.insert("view".into(), json!(ro.view.as_str()));
        if !ro.clips.is_empty() {
            map.insert(
                "clips".into(),
                json!(ro.clips.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
            );
        }
        if !ro.cutouts.is_empty() {
            map.insert(
                "cutouts".into(),
                json!(ro.cutouts.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
            );
        }
        if let Some(mpp) = ro.mm_per_px {
            map.insert("mm_per_px".into(), json!(mpp));
        }
    }
    payload
}

fn print_diff(v: &DiffView<'_>) {
    let DiffView {
        file_a,
        file_b,
        diff,
        #[cfg(feature = "survey")]
        ranked,
        render_output,
        warnings: _,
        as_json,
        compact: _,
        limit,
    } = *v;
    #[cfg(feature = "survey")]
    let unchanged = diff.unchanged
        && !ranked.is_some_and(|r| r.verdict == "changed" || r.pmi_diff.has_pmi_changes);
    #[cfg(not(feature = "survey"))]
    let unchanged = diff.unchanged;

    if as_json {
        let payload = diff_payload_json(v);
        println!("{payload}");
        return;
    }
    if unchanged {
        println!("Unchanged ({} vs {})", file_a.display(), file_b.display());
        if let Some((path, _)) = render_output {
            println!("Wrote {}", path.display());
        }
        return;
    }
    let cap = match limit {
        Some(0) | None => None,
        Some(n) => Some(n),
    };
    println!(
        "Diff {} -> {}\n  Delta volume  {:+.3} mm³\n  Delta faces   {:+}\n  Delta solids  {:+}",
        file_a.display(),
        file_b.display(),
        diff.delta_volume_mm3,
        diff.delta_faces,
        diff.delta_solids
    );
    if let Some([lo, hi]) = diff.changed_region_bbox_mm {
        println!(
            "  Changed bbox  [{:.3}, {:.3}, {:.3}] .. [{:.3}, {:.3}, {:.3}] mm",
            lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]
        );
    }
    #[cfg(feature = "survey")]
    if let Some(r) = ranked {
        cli_survey::print_ranked_diff_human(r, limit);
    }
    if !diff.removed_surfaces.is_empty() {
        let total = diff.removed_surfaces.len();
        let shown = cap.map_or(total, |c| total.min(c));
        println!("  Removed ({total}):");
        for s in diff.removed_surfaces.iter().take(shown) {
            println!("    - {}", s.summary);
        }
        if shown < total {
            println!("    ... (showing {shown} of {total}; pass --limit 0 for all)");
        }
    }
    if !diff.added_surfaces.is_empty() {
        let total = diff.added_surfaces.len();
        let shown = cap.map_or(total, |c| total.min(c));
        println!("  Added ({total}):");
        for s in diff.added_surfaces.iter().take(shown) {
            println!("    + {}", s.summary);
        }
        if shown < total {
            println!("    ... (showing {shown} of {total}; pass --limit 0 for all)");
        }
    }
    if let Some((path, _)) = render_output {
        println!("Wrote {}", path.display());
    }
}

enum LoadedInput {
    Part(std::sync::Arc<partup::Compiled>),
    Assembly(Box<partup::Assembly>),
    Step(Box<partup::LoadedStep>),
    Stl(Box<partup::LoadedStl>),
}

impl LoadedInput {
    fn as_solid_ref(&self) -> partup::SolidRef<'_> {
        match self {
            Self::Part(c) => partup::SolidRef::Part(c),
            Self::Assembly(a) => partup::SolidRef::Assembly(a),
            Self::Step(s) => partup::SolidRef::Step(s),
            Self::Stl(s) => partup::SolidRef::Stl(s),
        }
    }

    fn name(&self) -> &str {
        match self {
            Self::Part(c) => &c.model().name,
            Self::Assembly(a) => &a.name,
            Self::Step(s) => s.name(),
            Self::Stl(s) => s.name(),
        }
    }

    fn measurements(&self) -> Measurements {
        match self {
            Self::Part(c) => c.model().measurements(),
            Self::Assembly(a) => a.measurements.clone(),
            Self::Step(s) => s.measurements().clone(),
            Self::Stl(s) => s.measurements().clone(),
        }
    }

    fn mass(&self) -> MassInfo {
        match self {
            Self::Part(c) => {
                let model = c.model();
                mass_from_model(model, model.measurements().volume)
            }
            Self::Assembly(a) => mass_from_assembly(a),
            Self::Step(_) | Self::Stl(_) => MassInfo::default(),
        }
    }

    fn faces(&self) -> usize {
        match self {
            Self::Part(c) => c.model().topology.face_count,
            Self::Assembly(a) => a.faces,
            Self::Step(s) => s.faces(),
            Self::Stl(s) => s.faces(),
        }
    }

    fn topology(&self) -> partup::TopologySummary {
        match self {
            Self::Part(c) => c.topology(),
            Self::Assembly(a) => a.topology(),
            Self::Step(s) => s.topology(),
            Self::Stl(s) => s.topology(),
        }
    }

    fn is_assembly(&self) -> bool {
        match self {
            Self::Assembly(_) => true,
            Self::Step(s) => s.is_assembly(),
            Self::Part(_) | Self::Stl(_) => false,
        }
    }

    fn audit(&self, options: &partup::AuditOptions) -> partup::AuditReport {
        match self {
            Self::Part(c) => c.audit(options),
            Self::Assembly(a) => a.audit(options),
            Self::Step(s) => s.audit(options),
            Self::Stl(s) => s.audit(options),
        }
    }

    fn inspect(&self, options: &partup::InspectOptions) -> partup::InspectReport {
        match self {
            Self::Part(c) => c.inspect(options),
            Self::Assembly(a) => a.inspect(options),
            Self::Step(s) => s.inspect(options),
            Self::Stl(s) => s.inspect(options),
        }
    }

    fn exact_distance(
        &self,
        point: [f64; 3],
        radius_mm: f64,
        kind: partup::DistanceKind,
    ) -> partup::DistanceQueryReport {
        match self {
            Self::Part(c) => c.exact_distance(point, radius_mm, kind),
            Self::Assembly(a) => a.exact_distance(point, radius_mm, kind),
            Self::Step(s) => s.exact_distance(point, radius_mm, kind),
            Self::Stl(s) => s.exact_distance(point, radius_mm, kind),
        }
    }

    #[cfg(feature = "survey")]
    fn step_bytes(&self) -> Option<partup::Result<Vec<u8>>> {
        match self {
            Self::Part(c) => Some(c.export_step().map(String::into_bytes)),
            Self::Assembly(a) => Some(a.export_step().map(String::into_bytes)),
            Self::Step(s) => Some(Ok(s.raw_step().to_vec())),
            Self::Stl(_) => None,
        }
    }
}

fn read_cad_file(
    path: &Path,
    label: &str,
    max_import_bytes: Option<u64>,
) -> Result<Vec<u8>, Failure> {
    if let Some(limit) = max_import_bytes {
        use std::io::Read;
        let meta = fs::metadata(path).map_err(|e| diagnostic(path, "E_INPUT", e))?;
        let meta_len = meta.len();
        if meta_len > limit {
            return Err(diagnostic(
                path,
                "E_INPUT",
                format!(
                    "{label} file '{}' is {meta_len} bytes (exceeds --max-import-bytes limit of {limit} bytes)",
                    path.display()
                ),
            ));
        }
        let file = fs::File::open(path).map_err(|e| diagnostic(path, "E_INPUT", e))?;
        let mut buf = Vec::new();
        file.take(limit.saturating_add(1))
            .read_to_end(&mut buf)
            .map_err(|e| diagnostic(path, "E_INPUT", e))?;
        if buf.len() as u64 > limit {
            return Err(diagnostic(
                path,
                "E_INPUT",
                format!(
                    "{label} file '{}' is >{limit} bytes (exceeds --max-import-bytes limit of {limit} bytes)",
                    path.display()
                ),
            ));
        }
        return Ok(buf);
    }
    fs::read(path).map_err(|e| diagnostic(path, "E_INPUT", e))
}

pub(crate) fn read_step_file(
    path: &Path,
    max_import_bytes: Option<u64>,
) -> Result<Vec<u8>, Failure> {
    read_cad_file(path, "STEP", max_import_bytes)
}

pub(crate) fn read_stl_file(
    path: &Path,
    max_import_bytes: Option<u64>,
) -> Result<Vec<u8>, Failure> {
    read_cad_file(path, "STL", max_import_bytes)
}

pub(crate) fn stl_error_code(e: &partup::Error) -> &'static str {
    match e.kind() {
        partup::ErrorKind::Usage => "E_USAGE",
        _ => "E_MODEL",
    }
}

pub(crate) fn load_stl_cli(
    bytes: &[u8],
    name: &str,
    max_triangles: Option<usize>,
) -> partup::Result<partup::LoadedStl> {
    match max_triangles {
        Some(limit) => partup::load_stl_with_options(
            bytes,
            name,
            &partup::StlLoadOptions {
                max_triangles: limit,
            },
        ),
        None => partup::load_stl(bytes, name),
    }
}

fn audit_stl_cli(
    bytes: &[u8],
    max_triangles: Option<usize>,
    audit_options: &partup::AuditOptions,
) -> partup::Result<partup::AuditReport> {
    match max_triangles {
        Some(limit) => partup::audit_stl_with_options(
            bytes,
            &partup::StlLoadOptions {
                max_triangles: limit,
            },
            audit_options,
        ),
        None => partup::audit_stl(bytes, audit_options),
    }
}

fn load_any(
    path: &Path,
    overrides: &BTreeMap<String, f64>,
    compile_opts: partup::CompileOptions,
    pose: Option<&str>,
    warnings: &mut Vec<String>,
    quiet_warnings: bool,
) -> Result<LoadedInput, Failure> {
    let mut emit_warn = |s: &str| {
        if !quiet_warnings {
            eprintln!("warning: {s}");
        }
        warnings.push(s.to_owned());
    };
    if is_step_path(path) {
        if pose.is_some() {
            return Err(diagnostic(
                path,
                "E_USAGE",
                "--pose is only supported for assembly (.asm) files",
            ));
        }
        let bytes = read_step_file(path, compile_opts.max_import_bytes)?;
        let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("step");
        let loaded = partup::load_step(&bytes, name).map_err(|e| diagnostic(path, "E_MODEL", e))?;
        for w in loaded.warnings() {
            emit_warn(w);
        }
        return Ok(LoadedInput::Step(Box::new(loaded)));
    }
    if is_stl_path(path) {
        if pose.is_some() {
            return Err(diagnostic(
                path,
                "E_USAGE",
                "--pose is only supported for assembly (.asm) files",
            ));
        }
        let bytes = read_stl_file(path, compile_opts.max_import_bytes)?;
        let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("stl");
        let loaded = load_stl_cli(&bytes, name, compile_opts.max_stl_triangles)
            .map_err(|e| diagnostic(path, stl_error_code(&e), e))?;
        for w in loaded.warnings() {
            emit_warn(w);
        }
        return Ok(LoadedInput::Stl(Box::new(loaded)));
    }
    let source = fs::read_to_string(path).map_err(|e| diagnostic(path, "E_INPUT", e))?;
    let doc = partup::document_header(&source)
        .map_err(|e| diagnostics::syntax(path, &source, &e, false))?;
    let geometry = |e: partup::Error| diagnostics::model(path, &source, &e);
    if doc.kind == partup::DocumentKind::Assembly {
        let asm_opts = partup::AssemblyOptions {
            pose: pose.map(str::to_owned),
            check_all_poses: false,
            sweep_steps: None,
            max_import_bytes: compile_opts.max_import_bytes,
            max_stl_triangles: compile_opts.max_stl_triangles,
        };
        let a =
            partup::compile_assembly_pose(&source, path, overrides, &asm_opts).map_err(geometry)?;
        Ok(LoadedInput::Assembly(Box::new(a)))
    } else {
        if pose.is_some() {
            return Err(diagnostic(
                path,
                "E_USAGE",
                "--pose is only supported for assembly (.asm) files",
            ));
        }
        let part =
            partup::parse(&source).map_err(|e| diagnostics::syntax(path, &source, &e, true))?;
        if !overrides.is_empty() {
            diagnostics::check_names_for(&part, path, overrides)?;
        }
        let compiled = partup::compile_at_with_options(&part, overrides, path, compile_opts)
            .map_err(geometry)?;
        for w in compiled.warnings() {
            emit_warn(&diagnostics::format_warning(path, &source, w));
        }
        Ok(LoadedInput::Part(std::sync::Arc::new(compiled)))
    }
}

mod cli_audit;
mod cli_completions;
mod cli_crop;
mod cli_docs;
mod cli_mcp;
mod cli_session;
mod cli_stubs;
mod cli_style;
#[cfg(feature = "survey")]
mod cli_survey;
mod cli_watch;
mod diagnostics;
mod output;
use diagnostics::{Failure, diagnostic};

pub(crate) fn audit_options_from(o: &Options, is_assembly: bool) -> partup::AuditOptions {
    let mut ao = if is_assembly || o.assembly_mode {
        partup::AuditOptions::for_assembly()
    } else {
        partup::AuditOptions::default()
    };
    if let Some(w) = o.min_wall {
        ao.min_wall_mm = w;
    }
    if let Some(f) = o.min_fillet {
        ao.min_fillet_mm = f;
    }
    if let Some(s) = o.max_solids {
        ao.max_solids = Some(s);
    }
    ao
}

fn audit_options_with_expected(
    o: &Options,
    is_assembly: bool,
    expected_solids: usize,
) -> partup::AuditOptions {
    let mut ao = audit_options_from(o, is_assembly);
    if is_assembly && !o.assembly_mode && o.max_solids.is_none() && expected_solids > 0 {
        ao.max_solids = Some(expected_solids);
    }
    ao
}

pub(crate) fn verify_exported_step(
    path: &Path,
    result: partup::Result<(bool, partup::AuditReport, Option<partup::HealMetrics>)>,
) -> (bool, Option<partup::AuditReport>, Vec<serde_json::Value>) {
    let (clean, report, _) = match result {
        Ok(res) => res,
        Err(e) => {
            return (
                false,
                None,
                vec![json!({
                    "file": path.to_string_lossy(),
                    "code": "E_VERIFY",
                    "line": null,
                    "column": null,
                    "message": format!("STEP round-trip readback failed: {e}"),
                })],
            );
        }
    };
    let mut errs = Vec::new();
    for w in &report.warnings {
        if w.severity == partup::AuditSeverity::Error {
            errs.push(json!({
                "file": path.to_string_lossy(),
                "code": "E_VERIFY",
                "line": null,
                "column": null,
                "message": format!("[{}] {}", w.code, w.message),
                "location_mm": w.location_mm,
                "bbox_mm": w.bbox_mm,
                "faces": w.faces,
                "edges": w.edges,
            }));
        }
    }
    if !clean && errs.is_empty() {
        errs.push(json!({
            "file": path.to_string_lossy(),
            "code": "E_VERIFY",
            "line": null,
            "column": null,
            "message": "exported STEP failed strict round-trip verification",
        }));
    }
    (clean && errs.is_empty(), Some(report), errs)
}

fn run(o: &Options) -> Result<bool, Failure> {
    let compile_opts = partup::CompileOptions {
        max_import_bytes: o.max_import_bytes,
        max_stl_triangles: o.max_triangles,
    };
    if o.cmd == "heal" {
        let out_path = o.output.as_ref().unwrap();
        let pending = output::Pending::new(out_path, &o.input, o.force)?;
        let bytes = read_step_file(&o.input, o.max_import_bytes)?;
        let name = o
            .input
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("healed");
        let defaults = partup::HealOptions::default();
        let ho = partup::HealOptions {
            tolerance_mm: o.heal_tolerance.unwrap_or(defaults.tolerance_mm),
            max_move_mm: o.heal_max_move.unwrap_or(defaults.max_move_mm),
        };
        let report =
            partup::heal_step(&bytes, name, &ho).map_err(|e| diagnostic(&o.input, "E_MODEL", e))?;
        pending.publish(report.step_output.as_bytes())?;
        return Ok(cli_audit::print_heal(
            &o.input, out_path, &report, o.strict, o.json, o.compact,
        ));
    }
    if o.cmd == "audit" {
        let mut load_warnings = Vec::new();
        if is_stl_path(&o.input) {
            let ao = audit_options_from(o, false);
            let bytes = read_stl_file(&o.input, o.max_import_bytes)?;
            let name = o
                .input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("stl");
            let report = audit_stl_cli(&bytes, o.max_triangles, &ao)
                .map_err(|e| diagnostic(&o.input, stl_error_code(&e), e))?;
            return Ok(cli_audit::print_audit(&cli_audit::AuditView {
                file: &o.input,
                name,
                report: &report,
                checks: &[],
                source: None,
                load_warnings: &load_warnings,
                strict: o.strict,
                as_json: o.json,
                compact: o.compact,
            }));
        }
        if is_step_path(&o.input) {
            let loaded = load_any(
                &o.input,
                &o.overrides,
                compile_opts,
                None,
                &mut load_warnings,
                o.json,
            )?;
            let ao =
                audit_options_with_expected(o, loaded.is_assembly(), loaded.measurements().solids);
            let report = loaded.audit(&ao);
            return Ok(cli_audit::print_audit(&cli_audit::AuditView {
                file: &o.input,
                name: loaded.name(),
                report: &report,
                checks: &[],
                source: None,
                load_warnings: &load_warnings,
                strict: o.strict,
                as_json: o.json,
                compact: o.compact,
            }));
        }
        let source =
            fs::read_to_string(&o.input).map_err(|e| diagnostic(&o.input, "E_INPUT", e))?;
        let doc = partup::document_header(&source)
            .map_err(|e| diagnostics::syntax(&o.input, &source, &e, false))?;
        let geometry = |e: partup::Error| diagnostics::model(&o.input, &source, &e);
        if doc.kind == partup::DocumentKind::Assembly {
            let asm_opts = o.assembly_options();
            let a =
                partup::compile_assembly_pose_report(&source, &o.input, &o.overrides, &asm_opts)
                    .map_err(geometry)?;
            let ao = audit_options_with_expected(o, true, a.measurements.solids);
            let report = a.audit(&ao);
            return Ok(cli_audit::print_audit(&cli_audit::AuditView {
                file: &o.input,
                name: &a.name,
                report: &report,
                checks: &a.checks,
                source: Some(&source),
                load_warnings: &load_warnings,
                strict: o.strict,
                as_json: o.json,
                compact: o.compact,
            }));
        }
        if o.pose.is_some() {
            return Err(diagnostic(
                &o.input,
                "E_USAGE",
                "--pose is only supported for assembly (.asm) files",
            ));
        }
        let ao = audit_options_from(o, false);
        let part =
            partup::parse(&source).map_err(|e| diagnostics::syntax(&o.input, &source, &e, true))?;
        if !o.overrides.is_empty() {
            diagnostics::check_names(&part, o)?;
        }
        let compiled =
            partup::compile_at_report_with_options(&part, &o.overrides, &o.input, compile_opts)
                .map_err(geometry)?;
        for w in compiled.warnings() {
            let msg = diagnostics::format_warning(&o.input, &source, w);
            if !o.json {
                eprintln!("warning: {msg}");
            }
            load_warnings.push(msg);
        }
        let report = compiled.audit(&ao);
        return Ok(cli_audit::print_audit(&cli_audit::AuditView {
            file: &o.input,
            name: &compiled.model().name,
            report: &report,
            checks: &compiled.model().checks,
            source: Some(&source),
            load_warnings: &load_warnings,
            strict: o.strict,
            as_json: o.json,
            compact: o.compact,
        }));
    }
    if o.cmd == "survey" {
        if is_stl_path(&o.input) {
            return Err(diagnostic(
                &o.input,
                "E_UNSUPPORTED",
                format!(
                    "survey is not yet supported for STL mesh files ('{}'); use 'partup info' or 'partup inspect' instead",
                    o.input.display()
                ),
            ));
        }
        #[cfg(not(feature = "survey"))]
        {
            return Err(diagnostic(
                &o.input,
                "E_MODEL",
                "survey requires PartUp built with the `survey` Cargo feature",
            ));
        }
        #[cfg(feature = "survey")]
        {
            let mut warnings = Vec::new();
            let report = if is_step_path(&o.input) {
                let bytes = read_step_file(&o.input, o.max_import_bytes)?;
                let name = o
                    .input
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("step");
                partup::survey_step_bytes_part(&bytes, name, o.part_index)
                    .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?
            } else {
                let loaded = load_any(
                    &o.input,
                    &o.overrides,
                    compile_opts,
                    None,
                    &mut warnings,
                    true,
                )?;
                let bytes = loaded
                    .step_bytes()
                    .transpose()
                    .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?
                    .ok_or_else(|| {
                        diagnostic(
                            &o.input,
                            "E_UNSUPPORTED",
                            format!(
                                "survey is not yet supported for '{}'; use 'partup info' or 'partup inspect' instead",
                                o.input.display()
                            ),
                        )
                    })?;
                partup::survey_step_bytes_part(&bytes, loaded.name(), o.part_index)
                    .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?
            };
            cli_survey::print_survey(&o.input, &report, &warnings, o.json, o.compact, o.limit);
            return Ok(true);
        }
    }
    if o.cmd == "diff" {
        let mut warnings = Vec::new();
        let b_path = o.input_b.as_ref().unwrap();
        let ro = o.render_options();
        let render_pending = o
            .render_output
            .as_ref()
            .map(|p| output::Pending::new(p, &o.input, o.force))
            .transpose()?;
        let a = load_any(
            &o.input,
            &o.overrides,
            compile_opts,
            None,
            &mut warnings,
            o.json,
        )?;
        let b = load_any(
            b_path,
            &o.overrides,
            compile_opts,
            None,
            &mut warnings,
            o.json,
        )?;
        let diff = partup::diff_solids(a.as_solid_ref(), b.as_solid_ref())
            .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?;
        if let Some(pending) = render_pending {
            let rendered = partup::render_diff_report(a.as_solid_ref(), b.as_solid_ref(), &ro)
                .map_err(|e| diagnostic(&o.input, "E_RENDER", e))?;
            for w in &rendered.warnings {
                if !o.json {
                    eprintln!("warning: {w}");
                }
                warnings.push(w.clone());
            }
            pending.publish(&rendered.png)?;
        }
        #[cfg(feature = "survey")]
        let ranked = match (a.step_bytes(), b.step_bytes()) {
            (Some(Ok(sa)), Some(Ok(sb))) => match partup::diff_step_bytes_ranked(&sa, &sb) {
                Ok(r) => Some(r),
                Err(e) => {
                    let msg = format!("ranked feature diff skipped: {e}");
                    if !o.json {
                        eprintln!("warning: {msg}");
                    }
                    warnings.push(msg);
                    None
                }
            },
            (Some(Err(e)), _) | (_, Some(Err(e))) => {
                let msg = format!("ranked feature diff skipped: {e}");
                if !o.json {
                    eprintln!("warning: {msg}");
                }
                warnings.push(msg);
                None
            }
            (None, _) | (_, None) => None,
        };
        print_diff(&DiffView {
            file_a: &o.input,
            file_b: b_path,
            diff: &diff,
            #[cfg(feature = "survey")]
            ranked: ranked.as_ref(),
            render_output: o.render_output.as_deref().map(|p| (p, &ro)),
            warnings: &warnings,
            as_json: o.json,
            compact: o.compact,
            limit: o.limit,
        });
        return Ok(true);
    }
    if o.cmd == "inspect" {
        if o.inspect_contract {
            if is_step_path(&o.input) || is_stl_path(&o.input) {
                return Err(diagnostic(
                    &o.input,
                    "E_INPUT",
                    "inspect --contract requires a Partdown assembly file (.asm or .part)",
                ));
            }
            let src =
                fs::read_to_string(&o.input).map_err(|e| diagnostic(&o.input, "E_INPUT", e))?;
            let contract = partup::inspect_assembly_contract(
                &src,
                &o.input,
                &o.overrides,
                &BTreeMap::new(),
                compile_opts,
            )
            .map_err(|e| diagnostics::model(&o.input, &src, &e))?;
            if o.json {
                let mut payload = cli_session::contract_to_json(&contract, o.compact);
                if let Some(map) = payload.as_object_mut() {
                    map.insert("ok".into(), serde_json::json!(true));
                    map.insert("command".into(), serde_json::json!("inspect"));
                    map.insert(
                        "file".into(),
                        serde_json::json!(o.input.display().to_string()),
                    );
                }
                println!("{payload}");
            } else {
                println!(
                    "Assembly contract: {} ({} components, {} joints, {} poses, {} checks)",
                    contract.name,
                    contract.components.len(),
                    contract.joints.len(),
                    contract.poses.len(),
                    contract.checks.len()
                );
                for c in &contract.components {
                    println!(
                        "  {} ({}): required=[{}] published=[{}]{}",
                        c.id,
                        c.file,
                        c.required_frames.join(", "),
                        c.published_frames.join(", "),
                        if c.missing_required_frames.is_empty() {
                            String::new()
                        } else {
                            format!(" MISSING=[{}]", c.missing_required_frames.join(", "))
                        }
                    );
                }
                if !contract.poses.is_empty() {
                    let names: Vec<&str> = contract.poses.keys().map(String::as_str).collect();
                    println!("  poses: [{}]", names.join(", "));
                }
            }
            return Ok(true);
        }
        let mut warnings = Vec::new();
        let loaded = load_any(
            &o.input,
            &o.overrides,
            compile_opts,
            o.pose.as_deref(),
            &mut warnings,
            o.json,
        )?;
        if o.inspect_exact {
            let (pt, radius) = o
                .inspect
                .near
                .expect("--exact requires --near and --radius");
            let kind = match (o.inspect.edges, o.inspect_faces) {
                (true, false) => partup::DistanceKind::Edge,
                (false, true) => partup::DistanceKind::Face,
                _ => partup::DistanceKind::Both,
            };
            let report = loaded.exact_distance(pt, radius, kind);
            if o.json {
                let mut payload = cli_session::exact_distance_payload_json(
                    &o.input,
                    loaded.name(),
                    &report,
                    &warnings,
                );
                if let Some(map) = payload.as_object_mut() {
                    map.insert("command".into(), serde_json::json!("inspect"));
                    if let Some(ref p) = o.pose {
                        map.insert("pose".into(), serde_json::json!(p));
                    }
                }
                println!("{payload}");
            } else {
                println!(
                    "Exact distance query: {} ({}) status={} point=[{:.6}, {:.6}, {:.6}] radius={:.9} mm",
                    loaded.name(),
                    report.kind.as_str(),
                    report.status.as_str(),
                    report.point_mm[0],
                    report.point_mm[1],
                    report.point_mm[2],
                    report.radius_mm
                );
                if !report.reasons.is_empty() {
                    for r in &report.reasons {
                        println!("  indeterminate: {r}");
                    }
                }
                if report.kind.include_edges() {
                    println!(
                        "  edges: {} hit(s){}",
                        report.edges.len(),
                        if report.edge_tie { " [TIE]" } else { "" }
                    );
                    for e in &report.edges {
                        println!(
                            "    edge #{} ({}) d={:.9} mm closest=[{:.6}, {:.6}, {:.6}] mid=[{:.6}, {:.6}, {:.6}] t={:.6} adj={:?}",
                            e.edge_id,
                            e.curve_kind,
                            e.distance_mm,
                            e.closest_point_mm[0],
                            e.closest_point_mm[1],
                            e.closest_point_mm[2],
                            e.midpoint_mm[0],
                            e.midpoint_mm[1],
                            e.midpoint_mm[2],
                            e.parameter,
                            e.adjacent_face_ids
                        );
                    }
                }
                if report.kind.include_faces() {
                    println!(
                        "  faces: {} hit(s){}",
                        report.faces.len(),
                        if report.face_tie { " [TIE]" } else { "" }
                    );
                    for f in &report.faces {
                        println!(
                            "    face #{} ({}) d={:.9} mm closest=[{:.6}, {:.6}, {:.6}] uv=[{:.6}, {:.6}] boundary={}",
                            f.face_id,
                            f.surface_kind,
                            f.distance_mm,
                            f.closest_point_mm[0],
                            f.closest_point_mm[1],
                            f.closest_point_mm[2],
                            f.uv[0],
                            f.uv[1],
                            f.on_boundary
                        );
                    }
                }
            }
            return Ok(true);
        }
        let g = loaded.measurements();
        let mass = loaded.mass();
        let faces = loaded.faces();
        let topology = loaded.topology();
        let report = loaded.inspect(&o.inspect);
        let audit_report = o.audit.then(|| {
            loaded.audit(&audit_options_with_expected(
                o,
                loaded.is_assembly(),
                g.solids,
            ))
        });
        print_inspect(&InspectPrint {
            file: &o.input,
            name: loaded.name(),
            pose: o.pose.as_deref(),
            g: &g,
            mass,
            faces,
            topology: &topology,
            report: &report,
            warnings: &warnings,
            as_json: o.json,
            compact: o.compact,
            limit: o.limit,
            near: o.near_point,
            include_info: o.info,
            audit_report: audit_report.as_ref(),
        });
        if !o.json {
            if o.info {
                let [w, d, h] = g.dimensions;
                println!(
                    "\nInfo: {w:.3} x {d:.3} x {h:.3} mm, volume={:.3} mm³, {}",
                    g.volume,
                    topology.format_short()
                );
            }
            if let Some(ref rep) = audit_report {
                println!(
                    "Audit: {} ({} warning(s), {} error(s))",
                    if rep.passed { "PASSED" } else { "WARNINGS" },
                    rep.warnings.len(),
                    rep.warnings
                        .iter()
                        .filter(|w| w.severity == partup::AuditSeverity::Error)
                        .count()
                );
            }
        }
        return Ok(true);
    }
    if is_step_path(&o.input) && !matches!(o.cmd.as_str(), "info" | "render") {
        return Err(diagnostic(
            &o.input,
            "E_INPUT",
            format!(
                "direct STEP input is supported for info, inspect, audit, heal, survey, render, and diff (not {})",
                o.cmd
            ),
        ));
    }
    if is_stl_path(&o.input) && !matches!(o.cmd.as_str(), "info" | "render") {
        return Err(diagnostic(
            &o.input,
            "E_INPUT",
            format!(
                "direct STL input is supported for info, inspect, audit, render, and diff (not {})",
                o.cmd
            ),
        ));
    }
    let ro = o.render_options();
    let mut primary_output = if o.cmd == "build" {
        o.output
            .as_ref()
            .map(|p| output::Pending::new(p, &o.input, o.force))
            .transpose()?
    } else {
        None
    };
    let mut stl_pending = o
        .stl_output
        .as_ref()
        .map(|p| output::Pending::new(p, &o.input, o.force))
        .transpose()?;
    let mut render_targets: Vec<(String, PathBuf, output::Pending, partup::RenderOptions)> =
        Vec::new();
    if o.cmd == "render" {
        if let Some(p) = &o.output {
            render_targets.push((
                ro.view.as_str().to_owned(),
                p.clone(),
                output::Pending::new(p, &o.input, o.force)?,
                ro.clone(),
            ));
        }
    } else if o.cmd == "build"
        && let Some(p) = &o.render_output
    {
        render_targets.push((
            ro.view.as_str().to_owned(),
            p.clone(),
            output::Pending::new(p, &o.input, o.force)?,
            ro.clone(),
        ));
    }
    for spec in &o.render_outputs {
        render_targets.push((
            spec.label.clone(),
            spec.path.clone(),
            output::Pending::new(&spec.path, &o.input, o.force)?,
            o.render_options_for(spec),
        ));
    }

    let mut warnings = vec![];
    let mut warn = |s: &str| {
        if !o.json || o.cmd == "info" {
            eprintln!("warning: {s}")
        }
        warnings.push(s.to_owned());
    };
    let render_err = |e: partup::Error| diagnostic(&o.input, "E_RENDER", e);

    let stage_views =
        |preview: &partup::Preview,
         targets: &mut [(String, PathBuf, output::Pending, partup::RenderOptions)],
         warn: &mut dyn FnMut(&str)|
         -> Result<usize, Failure> {
            let mut warned = false;
            let mut preview_warn_count = 0usize;
            for (_, _, pending, target_ro) in targets.iter_mut() {
                let rendered = preview.render_png_report(target_ro).map_err(render_err)?;
                if !warned {
                    preview_warn_count = rendered.warnings.len();
                    for w in &rendered.warnings {
                        warn(w);
                    }
                    warned = true;
                }
                pending.stage(&rendered.png)?;
            }
            Ok(preview_warn_count)
        };

    if is_step_path(&o.input) || is_stl_path(&o.input) {
        enum DirectAsset {
            Step(partup::LoadedStep),
            Stl(partup::LoadedStl),
        }
        let asset = if is_stl_path(&o.input) {
            let bytes = read_stl_file(&o.input, o.max_import_bytes)?;
            let stl_name = o
                .input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("stl");
            let loaded = load_stl_cli(&bytes, stl_name, o.max_triangles)
                .map_err(|e| diagnostic(&o.input, stl_error_code(&e), e))?;
            for w in loaded.warnings() {
                warn(w);
            }
            DirectAsset::Stl(loaded)
        } else {
            let bytes = read_step_file(&o.input, o.max_import_bytes)?;
            let step_name = o
                .input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("step");
            let loaded = partup::load_step(&bytes, step_name)
                .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?;
            for w in loaded.warnings() {
                warn(w);
            }
            DirectAsset::Step(loaded)
        };
        let (asset_name, g, asset_faces, topology) = match &asset {
            DirectAsset::Step(l) => (l.name(), l.measurements().clone(), l.faces(), l.topology()),
            DirectAsset::Stl(l) => (l.name(), l.measurements().clone(), l.faces(), l.topology()),
        };
        if o.cmd == "info" {
            let sliced = o
                .slices
                .map(|(axis, count)| {
                    let res = match &asset {
                        DirectAsset::Step(l) => l.slice_profile_report(axis, count),
                        DirectAsset::Stl(l) => l.slice_profile_report(axis, count),
                    };
                    res.map(|(s, sw)| {
                        for w in sw {
                            warn(&w);
                        }
                        (axis, s)
                    })
                })
                .transpose()
                .map_err(|e| diagnostic(&o.input, "E_MODEL", e))?;
            info(InfoReport {
                version: None,
                name: asset_name,
                measurements: &g,
                mass: MassInfo::default(),
                procurement: None,
                angular_speeds_deg_per_s: None,
                faces: asset_faces,
                topology: &topology,
                parameters: &[],
                poses: None,
                active_pose: None,
                pmi: false,
                slices: sliced.as_ref().map(|(ax, s)| (*ax, s.as_slice())),
                as_json: o.json,
                compact: o.compact,
            });
            return Ok(true);
        }
        if !render_targets.is_empty() {
            let preview = match &asset {
                DirectAsset::Step(l) => l.prepare_preview(),
                DirectAsset::Stl(l) => l.prepare_preview(),
            }
            .map_err(render_err)?;
            stage_views(&preview, &mut render_targets, &mut warn)?;
            for (_, _, pending, _) in render_targets.drain(..) {
                pending.commit()?;
            }
        }
        let audit_report = o.audit.then(|| {
            let is_asm = matches!(&asset, DirectAsset::Step(l) if l.is_assembly());
            let ao = audit_options_with_expected(o, is_asm, g.solids);
            match &asset {
                DirectAsset::Step(l) => l.audit(&ao),
                DirectAsset::Stl(l) => l.audit(&ao),
            }
        });
        let rendered_list: Vec<(String, PathBuf)> = {
            let mut list = Vec::new();
            if let Some(p) = &o.output {
                list.push((ro.view.as_str().to_owned(), p.clone()));
            }
            for spec in &o.render_outputs {
                list.push((spec.label.clone(), spec.path.clone()));
            }
            list
        };
        if o.json {
            let mut payload = if o.compact {
                json!({
                    "ok": true,
                    "command": o.cmd,
                    "file": o.input.to_string_lossy(),
                    "name": asset_name,
                    "dimensions_mm": g.dimensions,
                    "bbox_min_mm": g.bbox_min,
                    "bbox_max_mm": g.bbox_max,
                    "volume_mm3": g.volume,
                    "solids": g.solids,
                    "faces": asset_faces,
                    "topology": cli_audit::topology_compact_json(&topology),
                    "output": o.output.as_ref().map(|p| p.to_string_lossy()),
                    "view": ro.view.as_str(),
                    "warning_count": warnings.len(),
                    "warnings": warnings.iter().take(10).collect::<Vec<_>>(),
                    "errors": [],
                })
            } else {
                json!({
                    "ok": true,
                    "command": o.cmd,
                    "file": o.input.to_string_lossy(),
                    "partdown_version": null,
                    "name": asset_name,
                    "dimensions_mm": g.dimensions,
                    "bbox_min_mm": g.bbox_min,
                    "bbox_max_mm": g.bbox_max,
                    "centroid_mm": g.centroid,
                    "volume_mm3": g.volume,
                    "solids": g.solids,
                    "faces": asset_faces,
                    "topology": cli_audit::topology_json(&topology),
                    "output": o.output.as_ref().map(|p| p.to_string_lossy()),
                    "view": ro.view.as_str(),
                    "warnings": warnings,
                    "errors": [],
                })
            };
            let map = payload.as_object_mut().unwrap();
            if !o.render_outputs.is_empty() {
                map.insert(
                    "outputs".into(),
                    json!(
                        rendered_list
                            .iter()
                            .map(|(v, p)| json!({ "view": v, "path": p.to_string_lossy() }))
                            .collect::<Vec<_>>()
                    ),
                );
            }
            if !ro.clips.is_empty() {
                map.insert(
                    "clips".into(),
                    json!(ro.clips.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
                );
            }
            if !ro.cutouts.is_empty() {
                map.insert(
                    "cutouts".into(),
                    json!(ro.cutouts.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
                );
            }
            if let Some(mpp) = ro.mm_per_px {
                map.insert("mm_per_px".into(), json!(mpp));
            }
            if ro.explode > 0.0 {
                map.insert("explode".into(), json!(ro.explode));
            }
            if ro.color_by_solid {
                map.insert("color_by_solid".into(), json!(true));
            }
            if o.info {
                map.insert(
                    "info".into(),
                    info_summary_json(
                        asset_name,
                        &g,
                        MassInfo::default(),
                        asset_faces,
                        &topology,
                        o.compact,
                    ),
                );
            }
            if let Some(ref rep) = audit_report {
                map.insert(
                    "audit".into(),
                    if o.compact {
                        cli_audit::audit_report_compact_json(rep)
                    } else {
                        cli_audit::audit_report_json(rep)
                    },
                );
            }
            println!("{payload}");
        } else {
            if !rendered_list.is_empty() {
                let paths: Vec<String> = rendered_list
                    .iter()
                    .map(|(_, p)| p.display().to_string())
                    .collect();
                println!("Wrote {}", paths.join(", "));
            }
            if o.info {
                let [w, d, h] = g.dimensions;
                println!(
                    "Info: {w:.3} x {d:.3} x {h:.3} mm, volume={:.3} mm³, {}",
                    g.volume,
                    topology.format_short()
                );
            }
            if let Some(ref rep) = audit_report {
                println!(
                    "Audit: {} ({} warning(s), {} error(s))",
                    if rep.passed { "PASSED" } else { "WARNINGS" },
                    rep.warnings.len(),
                    rep.warnings
                        .iter()
                        .filter(|w| w.severity == partup::AuditSeverity::Error)
                        .count()
                );
            }
        }
        return Ok(true);
    }

    let source = fs::read_to_string(&o.input).map_err(|e| diagnostic(&o.input, "E_INPUT", e))?;
    let ap242 = o.ap242 || matches!(o.uuids, partup::UuidPolicy::Namespace(_));
    let doc = partup::document_header(&source)
        .map_err(|e| diagnostics::syntax(&o.input, &source, &e, false))?;
    let facets = "faceted geometry. Sculpts and reconstructed STL surfaces are approximate. Check fits and small features before manufacture.";
    let geometry = |e: partup::Error| diagnostics::model(&o.input, &source, &e);
    let export = |e: partup::Error| diagnostic(&o.input, "E_EXPORT", e);

    struct StlMeta {
        path: PathBuf,
        bytes: usize,
        triangles: usize,
        watertight: bool,
    }
    let mut design_checks: Vec<partup::CheckResult> = Vec::new();
    let mut assembly_collisions: Vec<partup::CollisionPair> = Vec::new();
    let mut audit_report: Option<partup::AuditReport> = None;
    let mut valid_step: Option<bool> = None;
    let mut verify_errors: Vec<serde_json::Value> = Vec::new();
    let mut stl_meta: Option<StlMeta> = None;
    let stl_opts = o.stl_options();

    let mut procurement = None;
    let mut angular_speeds_deg_per_s = BTreeMap::new();
    let (name, g, mass, faces, version, topology) = if doc.kind == partup::DocumentKind::Assembly {
        if ap242 {
            return Err(diagnostic(
                &o.input,
                "E_EXPORT",
                "assembly export supports AP214 only",
            ));
        }
        let asm_opts = o.assembly_options();
        let a = if o.cmd == "check" {
            partup::compile_assembly_pose_report(&source, &o.input, &o.overrides, &asm_opts)
                .map_err(geometry)?
        } else {
            partup::compile_assembly_pose(&source, &o.input, &o.overrides, &asm_opts)
                .map_err(geometry)?
        };
        assembly_collisions = a.collisions.clone();
        for w in a.warnings() {
            warn(w);
        }
        if a.uses_facets {
            warn(facets)
        }
        if o.cmd == "check" {
            design_checks = a.checks.clone();
            if o.audit {
                let rep = a.audit(&audit_options_from(o, true));
                for w in &rep.warnings {
                    warn(&format!("[{}] {}", w.code, w.message));
                }
                cli_audit::append_cli_checks(
                    &mut design_checks,
                    a.measurements.solids,
                    rep.min_wall.as_ref(),
                    o.min_wall,
                    o.max_solids,
                );
                audit_report = Some(rep);
            } else {
                let wall = o.min_wall.and_then(|_| a.measure_min_wall());
                cli_audit::append_cli_checks(
                    &mut design_checks,
                    a.measurements.solids,
                    wall.as_ref(),
                    o.min_wall,
                    o.max_solids,
                );
            }
        }
        if o.cmd == "info" {
            let sliced = o
                .slices
                .map(|(axis, count)| {
                    a.slice_profile_report(axis, count).map(|(s, sw)| {
                        for w in sw {
                            warn(&w);
                        }
                        (axis, s)
                    })
                })
                .transpose()
                .map_err(geometry)?;
            let topology = a.topology();
            info(InfoReport {
                version: Some(a.version),
                name: &a.name,
                measurements: &a.measurements,
                mass: mass_from_assembly(&a),
                procurement: None,
                angular_speeds_deg_per_s: None,
                faces: a.faces,
                topology: &topology,
                parameters: &a.parameters,
                poses: Some(&a.poses),
                active_pose: a.active_pose.as_deref(),
                pmi: a.has_component_pmi,
                slices: sliced.as_ref().map(|(ax, s)| (*ax, s.as_slice())),
                as_json: o.json,
                compact: o.compact,
            });
            return Ok(true);
        }
        if o.cmd == "render" {
            if !render_targets.is_empty() {
                let preview = a.prepare_preview().map_err(render_err)?;
                stage_views(&preview, &mut render_targets, &mut warn)?;
                for (_, _, pending, _) in render_targets.drain(..) {
                    pending.commit()?;
                }
            }
            if o.audit {
                audit_report = Some(a.audit(&audit_options_from(o, true)));
            }
        } else if let Some(mut out) = primary_output.take() {
            if o.primary_format() == BuildFormat::Stl {
                if let Some(ref p) = a.active_pose {
                    warn(&format!(
                        "exporting all solids in pose '{p}' without assembly hierarchy, joints or metadata"
                    ));
                } else {
                    warn(
                        "exporting all solids in the declared pose without assembly hierarchy, joints or metadata",
                    );
                }
                if a.has_component_pmi {
                    warn(partup::COMPONENT_PMI_EXPORT_WARNING);
                }
                let stl_exp = if !render_targets.is_empty() && stl_opts.mesh_tol_mm.is_none() {
                    let preview = a.prepare_preview().map_err(render_err)?;
                    let preview_warns = stage_views(&preview, &mut render_targets, &mut warn)?;
                    let s = preview
                        .export_stl(&a.name, stl_opts.ascii)
                        .map_err(export)?;
                    for w in s.warnings.iter().skip(preview_warns) {
                        warn(w);
                    }
                    s
                } else {
                    let s = a.export_stl_with(&stl_opts).map_err(export)?;
                    for w in &s.warnings {
                        warn(w);
                    }
                    if !render_targets.is_empty() {
                        let preview = a.prepare_preview().map_err(render_err)?;
                        stage_views(&preview, &mut render_targets, &mut warn)?;
                    }
                    s
                };
                if !stl_exp.watertight {
                    warn("exported STL mesh is not watertight");
                }
                out.stage(&stl_exp.bytes)?;
                if o.audit {
                    audit_report = Some(a.audit(&audit_options_from(o, true)));
                }
                out.commit()?;
                for (_, _, pending, _) in render_targets.drain(..) {
                    pending.commit()?;
                }
                stl_meta = Some(StlMeta {
                    path: o.output.clone().unwrap(),
                    bytes: stl_exp.bytes.len(),
                    triangles: stl_exp.triangles,
                    watertight: stl_exp.watertight,
                });
            } else {
                if let Some(ref p) = a.active_pose {
                    warn(&format!(
                        "exporting assembly in pose '{p}' without joint kinematics or manufacturing metadata"
                    ));
                } else {
                    warn(
                        "exporting assembly in the declared pose without joint kinematics or manufacturing metadata",
                    );
                }
                if a.has_component_pmi {
                    warn(partup::COMPONENT_PMI_EXPORT_WARNING);
                }
                let step_data = a.export_step().map_err(export)?;
                out.stage(step_data.as_bytes())?;
                let stl_exp = if stl_pending.is_some()
                    && !render_targets.is_empty()
                    && stl_opts.mesh_tol_mm.is_none()
                {
                    let preview = a.prepare_preview().map_err(render_err)?;
                    let preview_warns = stage_views(&preview, &mut render_targets, &mut warn)?;
                    let s = preview
                        .export_stl(&a.name, stl_opts.ascii)
                        .map_err(export)?;
                    for w in s.warnings.iter().skip(preview_warns) {
                        warn(w);
                    }
                    Some(s)
                } else {
                    let s = if stl_pending.is_some() {
                        let s = a.export_stl_with(&stl_opts).map_err(export)?;
                        for w in &s.warnings {
                            warn(w);
                        }
                        Some(s)
                    } else {
                        None
                    };
                    if !render_targets.is_empty() {
                        let preview = a.prepare_preview().map_err(render_err)?;
                        stage_views(&preview, &mut render_targets, &mut warn)?;
                    }
                    s
                };
                if let Some(ref s) = stl_exp
                    && !s.watertight
                {
                    warn("exported STL mesh is not watertight");
                }
                if let (Some(sp), Some(s)) = (stl_pending.as_mut(), &stl_exp) {
                    sp.stage(&s.bytes)?;
                }
                if o.verify {
                    let target_path = o.output.as_deref().unwrap_or(&o.input);
                    let (ok, rep, errs) = verify_exported_step(
                        target_path,
                        a.verify_step_roundtrip(step_data.as_bytes()),
                    );
                    valid_step = Some(ok);
                    verify_errors = errs;
                    audit_report = if o.audit {
                        Some(merge_audit_reports(
                            a.audit(&audit_options_from(o, true)),
                            rep,
                        ))
                    } else {
                        rep
                    };
                } else if o.audit {
                    audit_report = Some(a.audit(&audit_options_from(o, true)));
                }
                if valid_step.unwrap_or(true) {
                    out.commit()?;
                    if let Some(sp) = stl_pending {
                        sp.commit()?;
                    }
                    for (_, _, pending, _) in render_targets.drain(..) {
                        pending.commit()?;
                    }
                    if let Some(s) = stl_exp {
                        stl_meta = Some(StlMeta {
                            path: o.stl_output.clone().unwrap(),
                            bytes: s.bytes.len(),
                            triangles: s.triangles,
                            watertight: s.watertight,
                        });
                    }
                }
            }
        }
        let topology = a.topology();
        let asm_mass = mass_from_assembly(&a);
        (
            a.name,
            a.measurements,
            asm_mass,
            a.faces,
            a.version,
            topology,
        )
    } else {
        if o.pose.is_some() {
            return Err(diagnostic(
                &o.input,
                "E_USAGE",
                "--pose is only supported for assembly (.asm) files",
            ));
        }
        let part =
            partup::parse(&source).map_err(|e| diagnostics::syntax(&o.input, &source, &e, true))?;
        if o.cmd != "info" && !o.overrides.is_empty() {
            diagnostics::check_names(&part, o)?;
        }
        let compiled = if o.cmd == "check" {
            partup::compile_at_report_with_options(&part, &o.overrides, &o.input, compile_opts)
                .map_err(geometry)?
        } else {
            partup::compile_at_with_options(&part, &o.overrides, &o.input, compile_opts)
                .map_err(geometry)?
        };
        let model = compiled.model();
        procurement = procurement_json(&model.metadata);
        angular_speeds_deg_per_s = model.metadata.angular_speeds_deg_per_s.clone();
        for w in compiled.warnings() {
            warn(&diagnostics::format_warning(&o.input, &source, w));
        }
        if model.uses_facets() {
            warn(facets)
        }
        if o.cmd == "check" {
            design_checks = model.checks.clone();
            let m = model.measurements();
            if o.audit {
                let rep = compiled.audit(&audit_options_from(o, false));
                for w in &rep.warnings {
                    warn(&format!("[{}] {}", w.code, w.message));
                }
                cli_audit::append_cli_checks(
                    &mut design_checks,
                    m.solids,
                    rep.min_wall.as_ref(),
                    o.min_wall,
                    o.max_solids,
                );
                audit_report = Some(rep);
            } else {
                let wall = o.min_wall.and_then(|_| compiled.measure_min_wall());
                cli_audit::append_cli_checks(
                    &mut design_checks,
                    m.solids,
                    wall.as_ref(),
                    o.min_wall,
                    o.max_solids,
                );
            }
        }
        if o.cmd == "info" {
            let sliced = o
                .slices
                .map(|(axis, count)| {
                    compiled.slice_profile_report(axis, count).map(|(s, sw)| {
                        for w in sw {
                            warn(&w);
                        }
                        (axis, s)
                    })
                })
                .transpose()
                .map_err(geometry)?;
            let measurements = model.measurements();
            let mass = mass_from_model(model, measurements.volume);
            let topology = compiled.topology();
            info(InfoReport {
                version: Some(part.version),
                name: &model.name,
                measurements: &measurements,
                mass,
                procurement: procurement_json(&model.metadata),
                angular_speeds_deg_per_s: Some(&model.metadata.angular_speeds_deg_per_s),
                faces: model.topology.face_count,
                topology: &topology,
                parameters: &model.parameters,
                poses: None,
                active_pose: None,
                pmi: !model.pmi.is_empty(),
                slices: sliced.as_ref().map(|(ax, s)| (*ax, s.as_slice())),
                as_json: o.json,
                compact: o.compact,
            });
            return Ok(true);
        }
        if o.cmd == "render" {
            if !render_targets.is_empty() {
                let preview = compiled.prepare_preview().map_err(render_err)?;
                stage_views(&preview, &mut render_targets, &mut warn)?;
                for (_, _, pending, _) in render_targets.drain(..) {
                    pending.commit()?;
                }
            }
            if o.audit {
                audit_report = Some(compiled.audit(&audit_options_from(o, false)));
            }
        } else if let Some(mut out) = primary_output.take() {
            if o.primary_format() == BuildFormat::Stl {
                if model.metadata != Default::default()
                    || !model.pmi.is_empty()
                    || !model.frames.is_empty()
                    || !model.frame_sets.is_empty()
                {
                    warn(
                        "manufacturing metadata, PMI, colour and named frames are retained in the IR only and omitted from STL",
                    );
                }
                let stl_exp = if !render_targets.is_empty() && stl_opts.mesh_tol_mm.is_none() {
                    let preview = compiled.prepare_preview().map_err(render_err)?;
                    let preview_warns = stage_views(&preview, &mut render_targets, &mut warn)?;
                    let s = preview
                        .export_stl(&model.name, stl_opts.ascii)
                        .map_err(export)?;
                    for w in s.warnings.iter().skip(preview_warns) {
                        warn(w);
                    }
                    s
                } else {
                    let s = compiled.export_stl_with(&stl_opts).map_err(export)?;
                    for w in &s.warnings {
                        warn(w);
                    }
                    if !render_targets.is_empty() {
                        let preview = compiled.prepare_preview().map_err(render_err)?;
                        stage_views(&preview, &mut render_targets, &mut warn)?;
                    }
                    s
                };
                if !stl_exp.watertight {
                    warn("exported STL mesh is not watertight");
                }
                out.stage(&stl_exp.bytes)?;
                if o.audit {
                    audit_report = Some(compiled.audit(&audit_options_from(o, false)));
                }
                out.commit()?;
                for (_, _, pending, _) in render_targets.drain(..) {
                    pending.commit()?;
                }
                stl_meta = Some(StlMeta {
                    path: o.output.clone().unwrap(),
                    bytes: stl_exp.bytes.len(),
                    triangles: stl_exp.triangles,
                    watertight: stl_exp.watertight,
                });
            } else {
                let will_be_ap242 = ap242 || compiled.uses_ap242_for_step();
                if let Some(msg) = step_omitted_metadata_warning(model, will_be_ap242) {
                    warn(&msg);
                }
                let data = if ap242 || !model.pmi.is_empty() {
                    compiled.export_ap242_with_uuids(&o.uuids)
                } else {
                    compiled.export_step_with_uuids(&o.uuids)
                }
                .map_err(export)?;
                out.stage(data.as_bytes())?;
                let stl_exp = if stl_pending.is_some()
                    && !render_targets.is_empty()
                    && stl_opts.mesh_tol_mm.is_none()
                {
                    let preview = compiled.prepare_preview().map_err(render_err)?;
                    let preview_warns = stage_views(&preview, &mut render_targets, &mut warn)?;
                    let s = preview
                        .export_stl(&model.name, stl_opts.ascii)
                        .map_err(export)?;
                    for w in s.warnings.iter().skip(preview_warns) {
                        warn(w);
                    }
                    Some(s)
                } else {
                    let s = if stl_pending.is_some() {
                        let s = compiled.export_stl_with(&stl_opts).map_err(export)?;
                        for w in &s.warnings {
                            warn(w);
                        }
                        Some(s)
                    } else {
                        None
                    };
                    if !render_targets.is_empty() {
                        let preview = compiled.prepare_preview().map_err(render_err)?;
                        stage_views(&preview, &mut render_targets, &mut warn)?;
                    }
                    s
                };
                if let Some(ref s) = stl_exp
                    && !s.watertight
                {
                    warn("exported STL mesh is not watertight");
                }
                if let (Some(sp), Some(s)) = (stl_pending.as_mut(), &stl_exp) {
                    sp.stage(&s.bytes)?;
                }
                if o.verify {
                    let target_path = o.output.as_deref().unwrap_or(&o.input);
                    let (ok, rep, errs) = verify_exported_step(
                        target_path,
                        compiled.verify_step_roundtrip(data.as_bytes()),
                    );
                    valid_step = Some(ok);
                    verify_errors = errs;
                    audit_report = if o.audit {
                        Some(merge_audit_reports(
                            compiled.audit(&audit_options_from(o, false)),
                            rep,
                        ))
                    } else {
                        rep
                    };
                } else if o.audit {
                    audit_report = Some(compiled.audit(&audit_options_from(o, false)));
                }
                if valid_step.unwrap_or(true) {
                    out.commit()?;
                    if let Some(sp) = stl_pending {
                        sp.commit()?;
                    }
                    for (_, _, pending, _) in render_targets.drain(..) {
                        pending.commit()?;
                    }
                    if let Some(s) = stl_exp {
                        stl_meta = Some(StlMeta {
                            path: o.stl_output.clone().unwrap(),
                            bytes: s.bytes.len(),
                            triangles: s.triangles,
                            watertight: s.watertight,
                        });
                    }
                }
            }
        }
        let g = model.measurements();
        let mass = mass_from_model(model, g.volume);
        let topology = compiled.topology();
        (
            model.name.clone(),
            g,
            mass,
            model.topology.face_count,
            part.version,
            topology,
        )
    };
    let mut all_errors =
        cli_audit::failed_check_diagnostics(&o.input, Some(&source), &design_checks);
    all_errors.extend(verify_errors);
    let checks_ok = all_errors.is_empty() && valid_step.unwrap_or(true);
    if o.json {
        let mut payload = if o.compact {
            json!({
                "ok": checks_ok,
                "command": o.cmd,
                "file": o.input.to_string_lossy(),
                "name": name,
                "dimensions_mm": g.dimensions,
                "bbox_min_mm": g.bbox_min,
                "bbox_max_mm": g.bbox_max,
                "volume_mm3": g.volume,
                "solids": g.solids,
                "faces": faces,
                "topology": cli_audit::topology_compact_json(&topology),
                "output": o.output.as_ref().map(|p| p.to_string_lossy()),
                "warning_count": warnings.len(),
                "error_count": all_errors.len(),
                "warnings": warnings.iter().take(10).collect::<Vec<_>>(),
                "errors": all_errors.iter().take(10).collect::<Vec<_>>(),
            })
        } else {
            json!({
                "ok": checks_ok,
                "command": o.cmd,
                "file": o.input.to_string_lossy(),
                "partdown_version": version as u8,
                "name": name,
                "dimensions_mm": g.dimensions,
                "bbox_min_mm": g.bbox_min,
                "bbox_max_mm": g.bbox_max,
                "centroid_mm": g.centroid,
                "volume_mm3": g.volume,
                "solids": g.solids,
                "faces": faces,
                "topology": cli_audit::topology_json(&topology),
                "output": o.output.as_ref().map(|p| p.to_string_lossy()),
                "warnings": warnings,
                "errors": all_errors,
            })
        };
        let map = payload.as_object_mut().unwrap();
        insert_mass_json(map, mass);
        if !angular_speeds_deg_per_s.is_empty() {
            map.insert(
                "angular_speeds_deg_per_s".into(),
                json!(angular_speeds_deg_per_s),
            );
        }
        if let Some(procurement) = procurement {
            map.insert("procurement".into(), procurement);
        }
        if let Some(ref p) = o.pose {
            map.insert("pose".into(), json!(p));
        }
        if !assembly_collisions.is_empty() {
            map.insert(
                "collisions".into(),
                json!(
                    assembly_collisions
                        .iter()
                        .map(|c| json!({
                            "a": c.a,
                            "b": c.b,
                            "overlap_bbox_min_mm": c.overlap_bbox_min_mm,
                            "overlap_bbox_max_mm": c.overlap_bbox_max_mm,
                            "location_mm": c.location_mm,
                        }))
                        .collect::<Vec<_>>()
                ),
            );
        }
        if let Some(vs) = valid_step {
            map.insert("valid_step".into(), json!(vs));
        }
        if let Some(ref sm) = stl_meta {
            map.insert("stl_output".into(), json!(sm.path.to_string_lossy()));
            map.insert("stl_bytes".into(), json!(sm.bytes));
            map.insert("triangles".into(), json!(sm.triangles));
            map.insert("watertight".into(), json!(sm.watertight));
        }
        if !design_checks.is_empty() {
            map.insert(
                "checks".into(),
                if o.compact {
                    json!(
                        design_checks
                            .iter()
                            .map(cli_audit::check_result_compact_json)
                            .collect::<Vec<_>>()
                    )
                } else {
                    json!(
                        design_checks
                            .iter()
                            .map(|c| cli_audit::check_result_json(c, Some(&source)))
                            .collect::<Vec<_>>()
                    )
                },
            );
        }
        if let Some(ref rep) = audit_report {
            map.insert(
                "audit".into(),
                if o.compact {
                    cli_audit::audit_report_compact_json(rep)
                } else {
                    cli_audit::audit_report_json(rep)
                },
            );
        }
        if o.info {
            map.insert(
                "info".into(),
                info_summary_json(&name, &g, mass, faces, &topology, o.compact),
            );
        }
        if o.cmd == "render" || o.render_output.is_some() || !o.render_outputs.is_empty() {
            if let Some(rp) = &o.render_output {
                map.insert("render_output".into(), json!(rp.to_string_lossy()));
            }
            if !o.render_outputs.is_empty() {
                let mut list = Vec::new();
                if o.cmd == "render"
                    && let Some(p) = &o.output
                {
                    list.push(json!({ "view": ro.view.as_str(), "path": p.to_string_lossy() }));
                } else if o.cmd == "build"
                    && let Some(p) = &o.render_output
                {
                    list.push(json!({ "view": ro.view.as_str(), "path": p.to_string_lossy() }));
                }
                for spec in &o.render_outputs {
                    list.push(json!({ "view": spec.label, "path": spec.path.to_string_lossy() }));
                }
                map.insert(
                    if o.cmd == "render" {
                        "outputs".into()
                    } else {
                        "render_outputs".into()
                    },
                    json!(list),
                );
            }
            map.insert("view".into(), json!(ro.view.as_str()));
            if !ro.clips.is_empty() {
                map.insert(
                    "clips".into(),
                    json!(ro.clips.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
                );
            }
            if !ro.cutouts.is_empty() {
                map.insert(
                    "cutouts".into(),
                    json!(ro.cutouts.iter().map(|c| c.to_spec()).collect::<Vec<_>>()),
                );
            }
            if let Some(mpp) = ro.mm_per_px {
                map.insert("mm_per_px".into(), json!(mpp));
            }
            if ro.explode > 0.0 {
                map.insert("explode".into(), json!(ro.explode));
            }
            if ro.color_by_solid {
                map.insert("color_by_solid".into(), json!(true));
            }
        }
        println!("{payload}");
    } else if o.output.is_some() || !o.render_outputs.is_empty() {
        let style = cli_style::Style::stdout();
        let badge = if style.is_colored() {
            format!("{} ", style.bold_green("✓"))
        } else {
            String::new()
        };
        if valid_step.unwrap_or(true) {
            let mut written: Vec<String> = Vec::new();
            if let Some(path) = &o.output {
                if o.primary_format() == BuildFormat::Stl
                    && let Some(ref sm) = stl_meta
                {
                    let wt = if sm.watertight {
                        "watertight"
                    } else {
                        "non-watertight"
                    };
                    written.push(format!(
                        "{} ({} triangles, {wt})",
                        path.display(),
                        sm.triangles
                    ));
                } else {
                    written.push(path.display().to_string());
                }
            }
            if o.primary_format() != BuildFormat::Stl
                && let Some(ref sm) = stl_meta
            {
                let wt = if sm.watertight {
                    "watertight"
                } else {
                    "non-watertight"
                };
                written.push(format!(
                    "{} ({} triangles, {wt})",
                    sm.path.display(),
                    sm.triangles
                ));
            }
            if let Some(rp) = &o.render_output {
                written.push(rp.display().to_string());
            }
            for spec in &o.render_outputs {
                written.push(spec.path.display().to_string());
            }
            if !written.is_empty() {
                println!("{badge}Wrote {}", written.join(", "));
            }
        }
        if o.info {
            let [w, d, h] = g.dimensions;
            println!(
                "Info: {w:.3} x {d:.3} x {h:.3} mm, volume={:.3} mm³, {}",
                g.volume,
                topology.format_short()
            );
        }
        if let Some(vs) = valid_step {
            if vs {
                if let Some(ref rep) = audit_report {
                    println!(
                        "{badge}Verified STEP: valid ({} solid(s), {} face(s))",
                        rep.solids, rep.faces
                    );
                } else {
                    println!("{badge}Verified STEP: valid");
                }
            } else {
                let err_style = cli_style::Style::stderr();
                let err_label = err_style.bold_red("error:");
                let target = o.output.as_deref().unwrap_or(&o.input);
                for d in &all_errors {
                    let message = d["message"].as_str().unwrap_or_default();
                    eprintln!("{err_label} {}: {message}", target.display());
                }
            }
        }
        if o.audit
            && let Some(ref rep) = audit_report
        {
            println!(
                "Audit: {} ({} warning(s), {} error(s))",
                if rep.passed { "PASSED" } else { "WARNINGS" },
                rep.warnings.len(),
                rep.warnings
                    .iter()
                    .filter(|w| w.severity == partup::AuditSeverity::Error)
                    .count()
            );
        }
    } else {
        let style = cli_style::Style::stdout();
        let badge = if style.is_colored() {
            if checks_ok {
                format!("{} ", style.bold_green("✓"))
            } else {
                format!("{} ", style.bold_red("✗"))
            }
        } else {
            String::new()
        };
        let [w, d, h] = g.dimensions;
        println!("{badge}{name}: {w} x {d} x {h} mm");
        println!("topology: {}", topology.format_short());
        if let (Some(mass_g), Some(mass_lb)) = (mass.mass_g, mass.mass_lb) {
            println!("mass: {mass_g:.3} g ({mass_lb:.4} lb)");
        }
        if let Some([cx, cy, cz]) = mass.center_of_mass_mm {
            println!("center_of_mass: [{cx:.3}, {cy:.3}, {cz:.3}] mm");
        }
        cli_audit::print_checks_human(&design_checks, Some(&source));
        if !checks_ok {
            for d in &all_errors {
                diagnostics::print_error_human_with_source(d, Some((&o.input, &source)));
            }
        }
    }
    Ok(checks_ok)
}

fn main() -> ExitCode {
    let o = match options() {
        Ok(CliOutcome::Run(o)) => o,
        Ok(CliOutcome::Done) => return ExitCode::SUCCESS,
        Ok(CliOutcome::Usage) => {
            eprintln!(
                "{}",
                cli_completions::format_usage(cli_style::Style::stderr())
            );
            return ExitCode::from(2);
        }
        Err(e) => {
            let cmd = env::args_os().nth(1).unwrap_or_default();
            if matches!(
                cmd.to_str(),
                Some(
                    "check"
                        | "audit"
                        | "heal"
                        | "build"
                        | "render"
                        | "inspect"
                        | "survey"
                        | "diff"
                        | "docs"
                )
            ) && env::args_os()
                .skip(2)
                .take_while(|x| x != "--")
                .any(|x| x == "--json")
            {
                println!(
                    "{}",
                    json!({"ok":false,"command":cmd.to_string_lossy(),"errors":[{"file":null,"line":null,"column":null,"message":e,"code":"E_USAGE"}],"warnings":[]})
                );
            } else {
                let style = cli_style::Style::stderr();
                eprintln!(
                    "{} {e}\nRun 'partup --help' for usage.",
                    style.bold_red("error:")
                );
            }
            return ExitCode::from(2);
        }
    };
    if o.cmd == "new" {
        let res = if o.new_stubs {
            cli_stubs::run_new_stubs(&o.input, o.force, o.json, o.compact, o.max_import_bytes)
        } else if let Some(ref step_path) = o.new_wrap {
            cli_stubs::run_new_wrap(
                &o.input,
                step_path,
                o.new_v3,
                o.force,
                o.json,
                o.compact,
                o.max_import_bytes,
            )
        } else {
            cli_watch::run_new(
                &o.input,
                o.new_v3,
                o.new_from.as_deref(),
                EXAMPLES,
                o.force,
                o.json,
            )
        };
        return match res {
            Ok(()) => ExitCode::SUCCESS,
            Err(errors) => {
                if o.json {
                    println!(
                        "{}",
                        json!({"ok":false,"command":"new","file":o.input.to_string_lossy(),"errors":errors,"warnings":[]})
                    );
                } else {
                    for d in errors {
                        diagnostics::print_error_human(&d);
                    }
                }
                ExitCode::FAILURE
            }
        };
    }
    if o.watch {
        return match cli_watch::run_watch(&o) {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(errors) => {
                if o.json {
                    println!(
                        "{}",
                        json!({"ok":false,"command":o.cmd,"file":o.input.to_string_lossy(),"errors":errors,"warnings":[]})
                    );
                } else {
                    for d in errors {
                        diagnostics::print_error_human(&d);
                    }
                }
                ExitCode::FAILURE
            }
        };
    }
    if matches!(o.cmd.as_str(), "mcp" | "session" | "daemon") {
        let max_cache_bytes = o
            .max_cache_mb
            .map(|mb| mb.saturating_mul(1024 * 1024))
            .unwrap_or(partup::DEFAULT_MAX_BYTES);
        let res = match o.cmd.as_str() {
            "mcp" => cli_mcp::run_mcp_stdio(max_cache_bytes, o.max_import_bytes, o.max_triangles),
            "session" => {
                if let Some(sock) = &o.socket {
                    cli_session::run_unix_client(sock)
                } else {
                    cli_session::run_stdio_session(
                        max_cache_bytes,
                        o.max_import_bytes,
                        o.max_triangles,
                    )
                }
            }
            "daemon" => {
                let sock = o
                    .socket
                    .clone()
                    .unwrap_or_else(cli_session::default_daemon_socket_path);
                let idle_secs = o.idle_secs.unwrap_or(900);
                cli_session::run_unix_daemon(
                    &sock,
                    idle_secs,
                    max_cache_bytes,
                    o.max_import_bytes,
                    o.max_triangles,
                )
            }
            _ => unreachable!(),
        };
        return match res {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        };
    }
    match run(&o) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(errors) => {
            if o.json && o.cmd != "info" {
                println!(
                    "{}",
                    json!({"ok":false,"command":o.cmd,"file":o.input.to_string_lossy(),"errors":errors,"warnings":[]})
                );
            } else {
                for d in errors {
                    diagnostics::print_error_human(&d);
                }
            }
            ExitCode::FAILURE
        }
    }
}

pub(crate) fn step_omitted_metadata_warning(
    model: &partup::Model,
    is_ap242: bool,
) -> Option<String> {
    let m = &model.metadata;
    let has_material_mech = m.material.as_ref().is_some_and(|mat| {
        mat.modulus_mpa.is_some() || mat.yield_mpa.is_some() || mat.ultimate_mpa.is_some()
    });
    let mat_exported = is_ap242
        && m.material
            .as_ref()
            .is_some_and(|mat| !mat.name.trim().is_empty());
    let desig_exported = is_ap242 && m.designation.as_ref().is_some_and(|d| !d.trim().is_empty());
    let mass_exported = is_ap242 && m.mass_g.is_some_and(|g| g.is_finite() && g > 0.0);
    let has_unexported_meta = !m.tracks.is_empty()
        || !m.lettering.is_empty()
        || m.planned_material.is_some()
        || has_material_mech
        || m.center_of_mass_mm.is_some()
        || m.bought
        || m.alternative_bought
        || !m.routes.is_empty()
        || (!is_ap242 && !m.threads.is_empty())
        || (m.material.is_some() && !mat_exported)
        || (m.designation.is_some() && !desig_exported)
        || (m.mass_g.is_some() && !mass_exported);
    let has_color =
        m.color.is_some() || !m.targeted_colors.is_empty() || !m.color_points_mm.is_empty();
    let has_frames = !model.frames.is_empty() || !model.frame_sets.is_empty();
    let mut parts = Vec::new();
    if has_unexported_meta {
        parts.push("manufacturing metadata");
    }
    if has_color {
        parts.push("colour");
    }
    if has_frames {
        parts.push("named frames");
    }
    match parts.as_slice() {
        [] => None,
        [a] => Some(format!(
            "{a} is retained in the IR only and omitted from STEP"
        )),
        [a, b] => Some(format!(
            "{a} and {b} are retained in the IR only and omitted from STEP"
        )),
        [a, b, c] => Some(format!(
            "{a}, {b} and {c} are retained in the IR only and omitted from STEP"
        )),
        _ => unreachable!(),
    }
}
