# PartUp

**Compile Partdown text into STEP solids on your own machine.** PartUp is an independent Rust compiler for parametric parts and static assemblies. Change a dimension in a text file or on the command line, inspect the resulting geometry, and export a CAD model. Compilation runs locally without a cloud service.

[**Documentation**](https://pzfreo.github.io/partup/) · [**Live playground**](https://pzfreo.github.io/partup/playground/) · [Partdown 2 reference](https://pzfreo.github.io/partup/partdown-2/reference/) · [Partdown 3 preview](docs/guide/partdown-3/index.md) · [Printable PDF](https://pzfreo.github.io/partup/partdown-2/partdown-2.pdf) · [124 runnable examples (ZIP)](https://pzfreo.github.io/partup/partdown-2/reference/examples.zip)

[![Rust CI](https://github.com/pzfreo/partup/actions/workflows/ci.yml/badge.svg)](https://github.com/pzfreo/partup/actions/workflows/ci.yml)
[![PyPI](https://img.shields.io/pypi/v/partup)](https://pypi.org/project/partup/)
[![Licence](https://img.shields.io/badge/licence-Apache--2.0-blue)](LICENSE)

[Browser playground](#try-it-in-your-browser) · [Install and build](#try-it-locally) · [Agents and automation](#agents-and-automation) · [Supported features](#what-can-i-build) · [Limits](#limits) · [Development](#development)

## Try it in your browser

Open the [**PartUp Live Playground**](https://pzfreo.github.io/partup/playground/) to write and compile Partdown 2 & 3 models directly in your browser — no install or backend server required:

- **100% client-side Rust → WebAssembly compilation** using PartUp's B-rep kernel and incremental prefix cache.
- **Interactive WebGL2 3D viewport** with smooth shading, crisp B-rep feature edges, X-Ray, technical line art, live X/Y/Z section cuts, and orthographic/perspective views.
- **Live parameter sliders** auto-generated from `param` declarations, 12 curated Partdown 2 & 3 examples, structured diagnostics, and **one-click ISO 10303-21 STEP export**.
- **WebMCP support** (`document.modelContext` / `navigator.modelContext`) exposing 10 typed CAD tools to browser-integrated AI agents.

To build or serve the playground locally, see [web/README.md](web/README.md).

## Try it locally

### Install from PyPI

PartUp is published on [PyPI](https://pypi.org/project/partup/) with prebuilt native wheels for macOS (Apple Silicon & Intel), Linux (`x86_64` & `aarch64`), and Windows (`x64`) — no Rust toolchain required:

```sh
pip install partup
```

You can also install it into an isolated CLI environment with `uv tool install partup` or `pipx install partup`. New releases publish automatically to PyPI on every tagged release.

<details>
<summary>Other installation methods (GitHub Releases, source, Cargo)</summary>

- **GitHub Releases wheel:** Download a `.whl` from [GitHub Releases](https://github.com/pzfreo/partup/releases/latest) or a [CLI wheels run](https://github.com/pzfreo/partup/actions/workflows/wheels.yml) and run `python -m pip install path/to/file.whl`.
- **Python from Git source:** With Python 3.9+, Git, and stable Rust, run `python -m pip install "git+https://github.com/pzfreo/partup.git"`.
- **Cargo:** With stable Rust, run `cargo install --locked --git https://github.com/pzfreo/partup.git partup`.

</details>

### Getting started

Run these commands in an empty directory. The first writes a bundled [drilling jig](examples/jig.part) to a file; the rest validate it, inspect its measurements, render a preview sheet, and export two STEP variants.

```sh
partup --version
partup example jig > jig.part
partup check jig.part
partup info jig.part --json
partup build jig.part -o jig.step --render jig.png --view sheet
partup build jig.part --set pitch=26 -o wide-jig.step
```

The plate grows from **34 × 18 × 6 mm** to **40 × 18 × 6 mm**. The hole centres stay 7 mm from each end. Open the STEP files in a CAD viewer to inspect the two Ø4 mm bores and Ø8 mm countersinks.

![Illustration of the same jig at 20 mm and 26 mm pitch. The plate grows from 34 to 40 mm wide while the end margins stay fixed.](https://raw.githubusercontent.com/pzfreo/partup/main/docs/jig.svg)

```text
partdown 2
part "Drilling jig" {
    param pitch: length = 20 in 16..30
    let blank = formula(w, is: rect(w, 18, corner: 2))
    let stations = [[-pitch / 2, 0], [pitch / 2, 0]]
    sketch face on xy { outline = blank(pitch + 14) }
    plate = extrude(face, 6)
    bores = hole(plate.top, at: stations, d: 4, countersink_d: 8)
    frame axes = axis(bores, at: plate.top)
}
```

The pitch range is inclusive. Try `partup check jig.part --set pitch=32` to see a range error. Run `partup example` to list all 13 bundled parts or [build a simpler spacer](https://pzfreo.github.io/partup/partdown-2/).

### Scaffolding, watch mode, and shell completions

Start a new parametric design, rebuild incrementally on every save, and enable tab completion (including dynamic `--set <TAB>` parameter names parsed from your `.part` or `.asm` file):

```sh
partup new bracket.part                  # Partdown 2 starter (--v3 or --from jig also supported)
partup check bracket.part --watch        # Incremental rebuild on save (also works on build and render)
partup build bracket.part --watch -o bracket.step

# Shell completions (bash, zsh, fish, powershell)
eval "$(partup completions zsh)"         # Zsh (add to ~/.zshrc)
eval "$(partup completions bash)"        # Bash (add to ~/.bashrc)
partup completions fish > ~/.config/fish/completions/partup.fish
# PowerShell: partup completions powershell | Out-String | Invoke-Expression
```

## Agents and automation

Use the [versioned language reference](https://pzfreo.github.io/partup/partdown-2/reference/) for syntax and the [Markdown source](docs/guide/partdown-2/reference/index.md) for local lookup. Partdown 2 is the established target. PartUp 0.2.4 adds a [Partdown 3 preview](docs/guide/partdown-3/index.md). The current preview also supports [two-distance chamfers](docs/guide/partdown-3/index.md#two-distance-chamfers) with the first setback on the named cap and [closed inward shells](docs/guide/partdown-3/index.md#closed-shells). Each part and assembly declares its own language version, including imported files. Preserve those headers. Imported parts and assemblies check the units and ranges of overrides against the receiving declaration, including parameters declared after a sketch. The CLI version is separate.

| Task | Command | Result |
| --- | --- | --- |
| Identify the executable | `partup --version` | Package version. Record the Git revision or wheel hash separately. |
| Validate a model | `partup check jig.part` | Resolves names and builds geometry in memory without writing STEP. |
| Inspect a variant | `partup info jig.part --set pitch=26 --json` | JSON on standard output, including the root file’s `partdown_version`, parameters and measurements. |
| Export that variant | `partup build jig.part --set pitch=26 -o variant.step` | A new STEP file. Pass `--force` to replace an existing output. |
| Discover flags | `partup build --help` | Supported export options for the installed binary. |

Repeat `--set NAME=VALUE` for multiple parameters. Use millimetres for lengths and degrees for angles. Overrides apply to one invocation. Keep stderr separate from JSON and surface warnings about omitted data. Exit codes are **0** for success, **1** for input, modelling or I/O errors, and **2** for incorrect CLI usage.

### Agent commands on main

These commands require PartUp 0.2.5 or later. Check `partup build --help` for `--force`.

```sh
partup check jig.part --audit --min-wall 1.2 --json
partup audit jig.step --min-wall 0.8 --min-fillet 0.15 --json
partup heal dirty.step -o clean.step --strict --json
partup info jig.part --slices z:11 --json
partup inspect jig.step --planes --cylinders --near 0,0,3 --radius 15 --json
partup inspect jig.part --edges --near 10,0,6 --radius 3 --json
partup inspect jig.part --exact --faces --near 1,1,4 --radius 0.000001 --json
partup inspect motor_mount.asm --contract --json
partup survey jig.step --json
partup diff before.step after.part --json
partup build jig.part --json --compact -o jig.step --render jig.png --view sheet
partup render jig.step --view bottom --clip z=3 --json -o cut.png --force
partup docs cheatsheet
partup docs fillet edges shell --json
partup mcp
partup session
partup daemon --idle-secs 900
```

Read one JSON object from stdout. On success, `ok` is true, `errors` is empty and the result includes `dimensions_mm`, `bbox_min_mm`, `bbox_max_mm`, `centroid_mm`, `volume_mm3`, `solids`, `faces`, output paths and warnings (plus `density_kg_m3`, `mass_g`, and `mass_lb` when `material "..." (density: ...)` is declared, or `mass_g` and `mass_lb` when an explicit `mass` is declared). Pass `--compact` with `--json` on `check`, `info`, `build`, `audit`, `inspect`, `survey`, or `diff` for token-lean output. On failure, read every entry in `errors`. Each has `file`, one-based `line` and `column` (including `E_MODEL` statement and kernel failures), `code`, `message`, an optional one-line canonical `hint`, and—for missed or ambiguous edge/face witness selectors—a `nearest` array of up to 5 closest B-rep edges or faces with exact midpoints/interior sample points, distances, curve/surface kinds, lengths, and dihedral angles. Missing locations are null. Codes are `E_USAGE`, `E_INPUT`, `E_SYNTAX`, `E_MODEL`, `E_EXISTS`, `E_OUTPUT`, `E_EXPORT`, `E_RENDER`, `E_AUDIT`, `E_VERIFY` and `E_HEAL`. Independent one-line syntax errors or unknown parameter names can yield up to 16 diagnostics. Evaluation stops at the first modelling failure.

- **`check`** evaluates all design-stated checks (`check size.x|y|z <= <length>`, `check min_wall >= <length>`, assembly `check no_collisions()` and `check clearance(a, b) >= <length>`) plus optional CLI checks (`--min-wall MM`, `--max-solids N`) without short-circuiting, reporting `topology` (`solids`, `shells`, `genus`, `voids`, `per_solid`) and every check's pass/fail status, measured value, limit, and source line/column in `checks[]` (and optional `--audit` warnings).
- **`audit`** inspects a `.part`, `.asm`, or `.step` solid for B-rep/mesh validity, Euler-Poincaré `topology` (`genus`, `voids`), open boundary edges, non-manifold mesh edges/vertices, untriangulated or fine-tessellation-failed faces, edge/corner gaps, disconnected solids, sliver faces, tiny or self-intersecting fillets (allowing valid trimmed outer/inner sheets on degenerate rolling-ball tori), vanished finishes, and thin walls (`--min-wall`, `--min-fillet`, `--max-solids`), reporting 3D coordinates, bboxes, and face/edge IDs and exiting `0` with warnings unless `--strict` is passed.
- **`heal`** runs an opt-in multi-pass STEP repair pipeline (`partup heal INPUT.step -o OUTPUT.step [--force] [--tolerance MM] [--max-move MM] [--strict] [--json]`) — standard geometric/topological healing, progressive open-shell sewing, and targeted local pcurve/micro-edge cleanup — guarded by `--max-move` and verified by post-export AP214 round-trip audit.
- **`build`** supports single-pass `--render PATH` (with `--view`, `--clip`, `--focus`/`--radius`, `--box`, `--edges`, `--hidden-lines`, `--line-art`, `--grid`, and `--mm-per-px`), round-trip STEP verification (`--verify`, reporting `"valid_step"` and audit findings in `--json`), and optional `--max-import-bytes N` (STEP/STL imports are unlimited by default).
- **`info`** accepts `.part`, `.asm`, or direct `.step`/`.stp` inputs. It reports `bbox_min_mm`, `bbox_max_mm`, and Euler-Poincaré `topology` (`solids`, `shells`, `genus`, `voids`, `per_solid`) alongside existing measurements, and supports optional `--slices AXIS[:COUNT]` cross-section area profiles along `x`, `y`, or `z`.
- **`inspect`** summarizes analytic B-rep surfaces (`--planes`, `--cylinders`, `--cones`, `--tori`) with trimmed bounds, axial spans, and `convex`/`concave` sense, B-rep feature edges (`--edges`, reporting midpoints, endpoints, lengths, curve kinds, radii, dihedral angles, sharp/smooth classification, and adjacent faces/normals), plus structural summaries (`--stacks` coaxial stepped-bore/shaft stacks, `--blends` connected tangent fillet/round chains with `side_normal` and adjacent face IDs, `--cavities` boss/exterior face over blind interior pocket/cavity wall thickness pairings) and optional spatial filtering (`--near X,Y,Z --radius R`), for `.step`, `.part`, and `.asm` files.
- **`docs`** (`partup docs [TOPIC...] [--json]`) lists or prints compact, built-in canonical Partdown 2/3 syntax reference cards by topic — including the dense single-call `cheatsheet` card and multi-topic batching (`partup docs fillet edges shell --json`, or MCP `docs(topics: [...])`).
- **`survey`** uses `quiddity` (`recognition/7`), `haecceity` AP242 PMI, and `springrep` structural analysis to list holes, bosses, pockets, slots, fillets, chamfers, repeated patterns, face accounting, top-level `hole_summary` (`through_count`, `blind_count`, and grouped diameters/axes), `coaxial_stacks`, `blend_chains`, `cavity_pairings`, and attached datums/fits/tolerances/notes in plain terms for `.step`, `.part`, and `.asm` files (`--part N` selects a part definition in multi-part STEPs).
- **`diff`** compares any two `.step`, `.part`, or `.asm` files and reports `unchanged`, volume/bbox/face/solid deltas, `changed_region_bbox_mm`, added/removed analytic surfaces, optional visual geometric diff rendering (`--render PATH [--view sheet|iso|front|top|right|...] [--clip ...] [--focus ... --radius ... | --box ...] [--edges | --no-edges] [--hidden-lines] [--grid] [--mm-per-px VAL] [--force]` highlighting added material in green, removed material in coral-red, and unchanged surfaces in neutral gray), and (with the default `survey` feature) an `analysis` section with rigid-motion alignment, largest-first ranked feature/face/spatial differences (`max_surface_deviation_mm`), and semantic AP242 PMI diffs (`added`, `removed`, `changed`, `needs_review`).
- **`render`** (and single-pass **`build --render PATH`**) supports camera presets (`--view iso|iso-back|iso-bottom|front|back|right|left|top|bottom|sheet`), repeatable half-space section clips (`--clip [+-]x|y|z[=<mm>]`), close-up framing (`--focus X,Y,Z --radius R` or `--box X0,Y0,Z0,X1,Y1,Z1`), visible B-rep feature-edge overlays (`--edges` / `--no-edges`, enabled by default on orthographic, `sheet`, `--line-art`, and `--hidden-lines` views), dashed occluded feature lines (`--hidden-lines`), white-background technical line-art mode (`--line-art`), calibrated world-space orthographic grid and scale bar (`--grid`), exact pixel scaling (`--mm-per-px VAL`), direct `.step` inputs, and automatic coarse/per-face tessellation fallback with warnings if a complex imported face fails fine triangulation.
- **`mcp`** (`partup mcp [--max-cache-mb N] [--max-import-bytes N]`) runs a native zero-dependency stdio MCP server over JSON-RPC 2.0 (supporting both newline-delimited and `Content-Length:` framing, and embedding a compact Partdown 2/3 quick-reference directly in `initialize.result.instructions`) exposing 7 focused tools — `build_verify_render`, `inspect`, `diff`, `docs`, `crop_image`, `assembly_contract`, and `assembly_integrate` — backed by an MCP-independent `SessionEngine` with bounded `IncrementalCache` feature-prefix reuse, `ComponentCache` assembly component reuse, LRU `.step` caching, explicit `session_id` / monotonic `input_revision` stale guards, immutable `result_id` / `last_good_id` revision snapshots (compare alternatives, combine multi-agent component revisions, or restore after a failed edit), selective pairwise collision/clearance validation with spatial-overlap impact detection, parameter/frame/import dependency tracking, pure-Rust PNG/JPEG/WebP cropping/upscaling/grid-overlay (`crop_image`), and optional native `image/png` base64 content blocks from one shared tessellation.
- **`session`** and **`daemon`** (`partup session [--socket PATH]`, `partup daemon [--socket PATH] [--idle-secs N] [--max-cache-mb N]`) expose the exact same persistent `SessionEngine` over newline-delimited JSON on stdin/stdout or a private `0600` Unix domain socket so shell-based agents and scripts share warm incremental B-rep, component, STEP, and immutable revision caches across separate CLI invocations (operations: `build_verify_render`, `inspect`, `diff`, `revisions`, `docs`, `crop_image`, `assembly_contract`, `assembly_integrate`, `status`, `clear_cache`, `shutdown`).

Build and render check the destination before compiling. They stage output in the destination directory. New files require hard-link support. With `--force`, a successful write replaces a regular file by rename. Source files and symbolic links are protected. Rendering uses a headless 768 × 768 orthographic camera and defaults to the input basename with a `.png` suffix.

See [STEP stock and quoted siblings](docs/guide/partdown-2/reference/imports.md) and [variable shell walls and local offsets](docs/guide/partdown-2/reference/drilling.md) for the new editing examples.

### Reuse a preview in Rust

On main, call `prepare_preview()` on a `Compiled`, `Assembly` or `LoadedStep` to tessellate once for several views. Each report includes the PNG bytes and any tessellation warnings.

```rust
fn views(part: &partup::Compiled) -> partup::Result<Vec<partup::RenderOutput>> {
    use partup::{RenderOptions, RenderView};
    let preview = part.prepare_preview()?;
    [RenderView::Iso, RenderView::Front, RenderView::Top]
        .into_iter()
        .map(|view| preview.render_png_report(&RenderOptions {
            view, ..Default::default()
        }))
        .collect()
}
```

Each preview owns a snapshot of one mesh. Prepare a new preview after editing the design. Dropping the old preview frees its mesh. Separate CLI invocations do not share previews.

### Incremental prefix caching in Rust

In long-lived workflows (editors, agents, servers), reuse an `IncrementalCache` across edits so unchanged feature prefixes are not rebuilt:

```rust
let mut cache = partup::IncrementalCache::new();
let v1 = cache.compile_at(&part_v1, &overrides, path)?;
let v2 = cache.compile_at(&part_v2, &overrides, path)?;
let stats = cache.last_stats();
```

`IncrementalCache` is caller-owned (no global state), bounded by entry count (`64` by default) and approximate heap bytes (`64 MiB` by default, configurable via `IncrementalCache::with_limits`), verifies exact resolved IR equality (language version, parameters, sibling imports, placements, feature names, and fallback scopes), and falls back to a fresh build whenever validity is uncertain.

### Verify before export

This Python example uses only the standard library and the installed CLI. It runs in a fresh temporary directory, checks the requested variant and prints the retained output path.

```python
import json
import math
import subprocess
import tempfile
from pathlib import Path

work = Path(tempfile.mkdtemp(prefix="partup-"))
source = work / "jig.part"
source.write_bytes(subprocess.check_output(["partup", "example", "jig"]))
variant = [str(source), "--set", "pitch=26"]
model = json.loads(subprocess.check_output(["partup", "info", *variant, "--json"]))
size = model["dimensions_mm"]
expected = [40, 18, 6]
if model["solids"] != 1 or len(size) != 3 or not all(
    math.isclose(a, b, abs_tol=1e-6) for a, b in zip(size, expected)
):
    raise ValueError(f"Unexpected geometry: {model}")
output = work / "jig.step"
subprocess.run(["partup", "build", *variant, "-o", str(output)], check=True, stdout=subprocess.DEVNULL)
print(output)
```

For parts, inspect `volume_mm3`, `centroid_mm`, `faces`, `has_pmi` and `parameters` as needed. Parameter records include the name, kind, default, effective value, label and range. Use tolerances for floating-point comparisons. These measurements describe the in-memory model. Read the STEP back independently when transfer fidelity matters.

### Pin a compiler revision

For a repeatable source install, replace the revision below with the full commit you intend to run. The example pins a known revision with the same compiler source as the reference. The Python distribution installs the `partup` command. Invoke it as a subprocess.

```sh
python -m pip install "git+https://github.com/pzfreo/partup.git@8d54b21dac1190cb108a3429941eeaec4cbc8c89"
```

Use `partup` as the executable name. The optional [STEP wrapper](tools/partup_split.py) reads `PARTUP` for a custom executable path and accepts the legacy environment variable.

For a binary-only workflow, retain the matching wheel and its SHA-256 with your build record. GitHub Actions artifacts expire. Record the input files, overrides and output hash too.

## What is Partdown?

Partdown is the text-based CAD language used by Claude’s 3D Builds. A part contains an ordered history of sketches and operations. An assembly places components using named coordinate frames and joints. PartUp implements a documented subset independently. Keep sibling files together when you move a design.

## What can I build?

The [reference index](https://pzfreo.github.io/partup/partdown-2/reference/) covers 11 chapters with complete files. Extract the [example ZIP](https://pzfreo.github.io/partup/partdown-2/reference/examples.zip) into one directory. Run `partup build named.part -o named.step` for imported stock and a cutter, or `partup build twins.asm -o twins.step` for a plate with two pegs.

| Design task | Reference | Start from |
| --- | --- | --- |
| Drive dimensions with parameters, units, pitch ratios and rounding | [Expressions](https://pzfreo.github.io/partup/partdown-2/reference/expressions/) | [Coupon](examples/coupon.part) |
| Draw profiles, tangent splines, slots and repeated holes | [Profiles](https://pzfreo.github.io/partup/partdown-2/reference/profiles/) · [Paths and patterns](https://pzfreo.github.io/partup/partdown-2/reference/paths/) | [Flange](examples/flange.part) |
| Extrude, revolve, cut and combine solids | [Solid operations](https://pzfreo.github.io/partup/partdown-2/reference/features/) | [Hub](examples/hub.part) · [Roller](examples/roller.part) |
| Drill M3–M12 pilots, shell, fillet and chamfer | [Holes and shells](https://pzfreo.github.io/partup/partdown-2/reference/drilling/) · [Edge selection](https://pzfreo.github.io/partup/partdown-2/reference/finishes/) | [Bushing](examples/bushing.part) |
| Create rails, parallel-frame lofts, skew planar grids, helical sweeps and sculpted forms | [Sweeps](https://pzfreo.github.io/partup/partdown-2/reference/sweeps/) · [Surfaces](https://pzfreo.github.io/partup/partdown-2/reference/surfaces/) | [Rail](examples/rail.part) · [Elbow](examples/elbow.part) |
| Import sibling parts or connect components | [Imports](https://pzfreo.github.io/partup/partdown-2/reference/imports/) · [Assemblies](https://pzfreo.github.io/partup/partdown-2/reference/assemblies/) | [Two links](examples/pair.asm) and [their part](examples/link.part) |
| Attach a datum, fit and position tolerance | [Manufacturing](https://pzfreo.github.io/partup/partdown-2/reference/materials/) | [Bearing plate](examples/bearing.part) |

### Manufacturing data in STEP

Geometry defaults to AP214. Supported product and manufacturing information (PMI) selects AP242 automatically. Try these commands from the repository root.

```sh
partup build examples/bearing.part -o bearing.step
partup build examples/blank.part --ap242 -o plate.step
```

The bearing plate declares a Ø12 H7 bore, datum A and a Ø0.05 mm position tolerance. A single datum plane leaves the XY position underconstrained. Check the receiving CAD system for semantic PMI support.

AP242 includes stable identifiers by default. Use `--no-uuids` to omit them. Supply `--uuid-namespace UUID` to distinguish unrelated designs sharing a name, then reuse that value across revisions. The override selects AP242. See the [identity rules](docs/compatibility.md#ap242-identifiers). Building without default features disables AP242. Rust callers can pass `UuidPolicy::Disabled` or `UuidPolicy::Namespace` to `export_ap242_with_uuids`.

## Limits

- Native [smooth rim transitions](docs/compatibility.md#small-rotations-and-smooth-rim-transitions) cover near-aligned elliptical recesses, joined cubic walls and two-arc convex spline pockets.

- Sketch helices can exceed 100 turns subject to a [geometry budget](docs/compatibility.md#file-dependencies-and-resource-limits). A single spline cannot form a periodic loop by repeating the first point.

- Assemblies export a flat AP214 snapshot. Joint motion and hierarchy are omitted. Component volumes include overlaps.
- [Assembly relationships](docs/compatibility.md#assembly-relationships) retain threaded fit intent and verify pin travel in a straight through slot at the active pose.
- Preserve a revolute motor reference, planned material and route-specific colour as metadata. These leave explicit pose and mass unchanged.
- [Clip a sketch to a cap](docs/compatibility.md#supported-outlines-and-drilling-witnesses) with `outline()` or select a drilling fragment with `base.top.near([x,y,z])` (and `bottom`, `start`, `end`, `right`, `left`, `front`, `back`).
- [Add a straight rib](docs/compatibility.md#straight-ribs) across a right-angle corner on an offset principal plane.
- For a positive quarter-turn about local Y, a positive X radius turns toward the sketch normal. Recheck partial turns and cuts that compensated for the old sign outside XZ.
- Check the active assembly pose in Partdown 2 and 3 with `check no_collisions()` and `check clearance(a,b) >= 2 mm`. See [static checks](docs/guide/partdown-2/reference/assemblies.md#static-assembly-checks).
- [Draft existing vertical caps](docs/guide/partdown-3/index.md#draft-on-an-existing-solid) about an XY plane in Partdown 3. For a rigid move across STEP files, see [source-frame placement](docs/compatibility.md#rigid-placement-of-imported-step-in-partdown-2).
- Use [Partdown 3 inch literals](docs/guide/partdown-3/index.md#inch-lengths-and-tapered-walls) in dimensions and parameter ranges. CLI length overrides remain in millimetres.
- Direct face editing (`offset(face, by: d)`, `move(faces, by: [dx,dy,dz])`, `delete(faces)`), `let`-bound edge sets, variable-radius and full-round fillets (`fillet(edges(...), [r0,r1], at: [p0,p1])`, `fillet(between: [f1,f2], full: f_mid)`), two-distance and distance-angle chamfers (`along:`), frame-based `draft(..., from: frame)`, closed `shell(wall: t)` (including multi-arc revolutions) and trimming-split `shell(open: rim.floor, wall: t)`, point-witness frames (`place(feat.near([x,y,z]), at: ...)`), ISO 286 hole/shaft size fits (`H7`, `m6`, etc.) on compound bores and cylindrical `sides`, general `ellipse(...)` 2D Booleans (`+`, `-`, `&`) in both `extrude` and `revolve` (preserving exact analytic `ELLIPSE` STEP geometry on standalone/analytic pairs and falling back to `G¹` circular biarcs for compound combinations), mixed `line`/`arc`/`spline` closed `path(...)` outlines (standalone, revolved, transformed, and Boolean-combined), full standard math functions (`sqrt`, `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `abs`, `min`, `max`, `round`, `floor`, `pi`) inside `formula(...)`, and `import(..., origin: ..., scale: s | [sx,sy,sz], thick: t, side: inside|outside|both)` (with `thick:` on open STEP surface sheets) are supported in both Partdown 2 and Partdown 3 with independently derived geometric semantics (see [PROVENANCE.md](PROVENANCE.md) and [docs/compatibility.md](docs/compatibility.md)).
- [Place a Partdown 3 skin](docs/guide/partdown-3/index.md#skin-samples-and-thickness) with the grid on the exposed face (including `side: inside` and `cut(skin: ..., thick: ..., side: inside)`). Partdown 2 keeps the grid at mid-thickness. Both `skin` and `cut(surface: ..., toward: ...)` support planar parallelograms (exact analytic faces) and smooth non-planar rectangular grids (clamped not-a-knot B-spline interpolation).
- Solid `repeat(body, at: ...)` accepts both inline `[[x, y, z], ...]` lists and `let`-bound world-point list identifiers.
- Additive multi-section circular `loft([s0, s1, ...])` builds smooth `C²` rational B-spline walls with exact planar caps, while coaxial two-section circular lofts export exact analytic cylinders and cones with constant-normal-thickness `shell` walls; `shell(open: f1 + f2, wall: t)` supports multi-feature openings, two-end open lofted/stacked sleeves, and `.near(...)` witnesses on planar caps with ellipse or spline trims. Multi-segment `stroke` polylines use flat butt caps and mitered corners; `round(...)` skips already-tangent joins. Dedicated native sheet-metal `flange` commands remain unsupported.
- Preserve [tangent cylindrical cavities](docs/compatibility.md#tangent-cavities-and-closed-faces) in single-cut (`cut(...)` or `cut(import: ...)`) subtractions, and preserve closed shells on [exterior line-contact unions](docs/compatibility.md#exterior-line-contact-unions). Contact remains singular and some readers may reject it.
- [Round a cross-drilled post at its foot](docs/compatibility.md#foot-rounds-beside-transverse-bores-105) with a point-selected fillet after a transverse tube cut or imported tube cut.
- Round sharp ridges of a 45° end bevel where they meet two planar walls. This includes inward corners on stepped plates. See [trim geometry and limits](docs/compatibility.md#bevel-ridges-on-stepped-plates).
- Round the complete wall rim or both rims of a single end chamfer on a convex extrusion with tangent straight and circular sides. The two rounds need room for a flat bevel between them.
- In 0.2.6, named Boolean chains may pass through an empty set. Shell openings accept interior points on planar faces with circular trims.
- Sculpt with XY, XZ or YZ slabs, balls and limbs. `sculpt([...], detail: ...)` may omit `blend:` (defaulting to sharp union `0`) or supply `blend:` and `detail:` in either order; `slab(...)` accepts optional `round:` (default `0`), `turn: [rx, ry, rz]`, `at: [x, y, z]`, `pair:`, and `blend:`, including exact 2D signed distance on elliptic slabs. Interleave slabs, use rotated rectangular cutting tools and add extrusions on principal planes after a brush sculpt. A formula can return a translated group of slabs and brushes. PartUp interprets `pair:true` as reflection across YZ.
- A standalone `spline(plot(...))` (inline or via `let`) forms a closed periodic centripetal C² cubic spline; non-plot `spline(samples)` closes with a straight chord between distinct endpoints. See [spline samples](docs/guide/partdown-2/reference/paths.md#named-spline-samples) and [closed `spline(plot(...))` sections](docs/compatibility.md#closed-splineplot-sections).
- Colour targets such as `color hub.near([4,0,h]) "#408080"` retain evaluated world coordinates in metadata.
- Materials, colours, manufacturing routes and frames remain in the intermediate representation. Check export warnings. Inspect critical fits separately, especially for sculpted surfaces, reconstructed meshes and approximated ellipse offsets.
- Imported cuts expose their local feature name to [shared-edge selectors](docs/compatibility.md#imported-cutters-and-selectors) and support `outside: true` intersection alongside single-section point-apex loft cuts `cut(loft: [s], to: [x,y,z])`.
- [Circular tracks](docs/guide/partdown-2/reference/drilling.md#circular-tracks) retain a sketch circle in model metadata without defining a fixed pose.
- Use `edges(near:[x,y,z])` for an unambiguously nearest point on an edge (accepting rounded coordinates within `1e-3 mm` while rejecting ambiguous vertices and distant points), and `body.side(profile.member)` on extruded or cut profiles (including contributing primitive profiles in joined/combined sketches). Whole-feature `edges(name)` skips smooth straight joins between planar, cylindrical and conical faces. Explicit binary Booleans (`union(a,b)`, `difference(a,b)`, `intersection(a,b)`), sketch `*` shape intersection, the list form `edges(at:…)`, `precisionSweep`, `directEdit` and `readStep` are [experimental](docs/compatibility.md#experimental-modelling-commands) and disabled by default; standard Partdown uses `&` for sketch intersection and combines sibling solids with `import("b.part")`, `cut(import: "b.part")`, and `cut(import: "b.part", outside: true)`.
- See the [compatibility notes](docs/compatibility.md) for [file limits](docs/compatibility.md#file-dependencies-and-resource-limits), [drafted blind cuts, floor selectors and patterned cutters](docs/compatibility.md#patterned-cutters-and-placed-drafts), and [shells and masked offsets on paths and polygons](docs/compatibility.md#shell-witnesses-and-parallel-geometry). The [language audit](docs/language-audit.md) distinguishes observed syntax from inferred behaviour.

## Verification

The 124 original teaching examples are separate from the [100 pinned public designs](tools/designs.tsv). The latter include 93 parts and seven assemblies that passed independent STEP readback. This measures transfer on a fixed sample. A successful round trip alone cannot prove the intended shape.

<details>
<summary>Development method, source breakdown and historical results</summary>

## How we built an independent implementation

We started with a question. Could someone take a publicly shared Partdown design, edit it and generate a usable solid without access to the system that created it?

Our clean-room approach used **public design files as language evidence**. Some designs may themselves have been generated by Claude. We did not invoke Claude or ShapeKit, inspect extracted application bundles or use another Partdown compiler’s implementation as source material. OpenAI Codex wrote the initial Rust implementation and original fixtures. [PROVENANCE.md](PROVENANCE.md) records the research boundaries, sources and decisions. “Clean-room” describes the development method. We have no formal certification.

1. **Observe the language.** Read public designs and record recurring constructs in independent notes. Distinguish syntax visible in the files from behaviour we have to infer.
2. **Write a small original test.** Reduce a feature to geometry we can check independently. For example, a circular chamfer can be checked by adding the volumes of a cylinder and two truncated cones.
3. **Implement the general rule in Rust.** Parse into a typed syntax tree, check dimensions and lower the design into a kernel-independent model. SpringRep builds the solid. Haecceity handles semantic AP242 data.
4. **Run the unchanged designs again.** Identify each file’s first failure, add support for the next common feature and raise the per-file minimum in CI once the result is verified.

PartUp defaults to a 90° included angle for countersinks and accepts an optional `countersink_angle:` strictly between `0 deg` and `180 deg` (matching public MIT-licensed usage in `YiannisBourkelis/autoptis` `R104`). The [public hub geometry](PROVENANCE.md#additional-public-pairs) supports the 90° default for through holes. [Analytic tests](tests/spread.rs) check the volume removed, custom countersink cone angles, ring and row placement, drilling repeated circular seats, general `spread` fields (inline/named rects, circles, polygons, and holed booleans with optional `margin`, `stagger`, and `center`), and [SVG 2D profile import](tests/svg_import.rs) (`import("file.svg", width:, height:, at:, turn:)`).

## The 100-design corpus

The [manifest](tools/designs.tsv) pins each input to a repository revision and a SHA-256 digest. It includes public designs for a needle valve, a dragonfly mechanism, printed fixtures and much larger assemblies. CI downloads the inputs into a temporary directory. The repository contains our own examples and tests.

| Public source | Parts | Assemblies | Verified STEP |
|---|---:|---:|---:|
| [TurkisiEngineering/turkisi-cad-hub](https://github.com/TurkisiEngineering/turkisi-cad-hub) | 39 | 1 | 40 |
| [makesgamessteve-hash/fukuruma](https://github.com/makesgamessteve-hash/fukuruma) | 29 | 4 | 33 |
| [Tom0Brien/evin](https://github.com/Tom0Brien/evin) | 15 | 0 | 15 |
| [bmelton/chambermaid](https://github.com/bmelton/chambermaid) | 9 | 1 | 10 |
| [elkuku/watch-arm](https://github.com/elkuku/watch-arm) | 0 | 1 | 1 |
| [YiannisBourkelis/autoptis](https://github.com/YiannisBourkelis/autoptis) | 1 | 0 | 1 |
| **Total** | **93** | **7** | **100** |

The verified count rose from **8** with planar sketches (M5) to **47** with ordered solid features (M6), **65** with edge finishing and advanced sweeps (M7), then **80** with formulas, patterned drilling and oriented frames (M8). Spline outlines, profile sweeps, gears and linked declarations took M9 to **86**. M10 reached **100** with assembly placement, imported tools, plotted surfaces, wraps and sculpting.

These numbers describe this fixed sample. They do not predict the success rate for all Partdown files. A separate [dependency manifest](tools/dependencies.tsv) tracks 30 referenced files, of which 29 pass STEP readback. The duck head supplies declarations to another design but cannot yet compile independently. The [mesh asset](tools/assets.tsv) is also pinned and excluded from the score. Neither these files nor the eleven original positive controls add to the score.

### What counts as verified?

A separate [Rust verifier](verify/src/main.rs) opens the exported STEP with Haecceity. It checks topology, face validity, solid count, dimensions, volume and centroid. For simple extrusions the expected measurements come from the resolved profiles, and Quiddity checks round through-holes. For complex parts the verifier compares the imported geometry with SpringRep’s measurements before export, including face counts and cylindrical surfaces.

These checks can catch geometry lost or changed during export. A mistaken interpretation of a Partdown feature can survive a perfect round trip. We use original tests with known answers to check those decisions. Public Partdown parts, assemblies and matching publisher STEP files may be read for evidence unless applicable terms prohibit that use. A missing licence alone does not prevent inspection. Link to the originals and write independent tests. Do not copy the designs or STEP data. Record links, commit, access date and licence under the [public evidence policy](CLEAN_ROOM.md#public-evidence). Private test results and output from any compiler we run ourselves are excluded as language evidence.

For a stricter audit or a comparison with independently produced STEP files, see [Comparing STEP boundaries](docs/conformance.md). The tests allow different face splits and check both directions for surface deviations.

The [Springcraft STEP reader checks](docs/springrep.md#partup-file-results) passed **100/100** exports with a 600-second limit per call. At the default 120 seconds, 99 passed and the watch arm timed out. The [standard kernel benchmark](docs/springrep.md#local-baseline-on-23-december-2026) scores SpringRep separately.

### Historical comparison results

The [original Springcraft judge](https://github.com/pzfreo/partdown-conformance/tree/main/results/combined) passed **3,011 of 5,217 cases (57.72%)** with native PartUp and syntax observed in public designs. That includes 2,999 strict geometry passes and 12 permitted refusals. A full case can require several builds, measurements and transformations. The separate program scores below measure individual files.

The full run retained all 2,793 prior passes and added 218, including all 180 wins from the first three [family trials](https://github.com/pzfreo/partdown-conformance/tree/main/observed/families). The [new samples](https://github.com/pzfreo/partdown-conformance/tree/main/observed/families/sections) passed one of three each for lofts, variable or noncircular blends and corner transitions. Those three wins remain separate.

The native Rust writer passes **5,452 of 5,452 expanded programs** and **387 of 387 shared programs** in the [evidence-track benchmark](https://github.com/pzfreo/partdown-conformance/tree/main/evidence). The overlapping suites are reported separately. Expanded includes 5,393 STEP checks and 59 required rejections. [Periodic face partitioning](docs/compatibility.md#native-periodic-step-export) runs inside the Rust writer with no Open Cascade dependency. The 65 inferred programs still need independent language evidence. See the [original benchmark](https://github.com/pzfreo/partdown-conformance/tree/main/results) for earlier measurements on different input files.

See the [387 examples using observed syntax](https://github.com/pzfreo/partdown-conformance/tree/main/examples). [Experimental trials](https://github.com/pzfreo/partdown-conformance/tree/main/experimental) are excluded from the Partdown score.

</details>

## Development

Read [AGENTS.md](AGENTS.md) and the [clean-room policy](CLEAN_ROOM.md) before contributing. From the repository root, run the local checks with stable Rust and Python 3.12.

```sh
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked
cargo test --locked --no-default-features
cargo build --locked
python3 -B tools/test_downloads.py
python3 tools/check_reference.py target/debug/partup
```

The reference checker builds the 108 parts and 10 assemblies from the published Markdown, checks for solid STEP output and verifies the ZIP contents. [Documentation maintenance](HANDOVER.md#partdown-2-reference) covers regenerating the example archive and PDF. To preview the versioned site, install the [MkDocs requirements](docs/requirements.txt) in a virtual environment and run `mkdocs serve`.

<details>
<summary>Run the separate public design corpus and STEP verifier</summary>

The last command downloads pinned public inputs unless you supply an offline directory. Transient download errors use bounded retries. A missing input or mismatched checksum fails the check.

```sh
cargo run --locked --manifest-path verify/Cargo.toml -- target/debug/partup
cargo build --release --locked --example probe
cargo build --release --locked --manifest-path verify/Cargo.toml
python3 tools/compatibility.py
```

Use `python3 tools/compatibility.py --offline DIR` with files numbered 0 through 99 for designs and 100 through 129 for dependencies, each in manifest order, plus 130 for the encoded STL to reuse a local copy. [CI](https://github.com/pzfreo/partup/actions/workflows/ci.yml) tracks each file separately, so a newly supported part cannot hide a regression in another. Changed inputs, unavailable sources, crashes and failed readbacks also fail the run.

</details>

CI checks the Rust library on `wasm32-unknown-unknown` with and without AP242. For an interactive browser playground with a WebGL2 3D viewport, live parameter sliders, and client-side STEP export, see [web/README.md](web/README.md).

For library use, start with [`parse`, `evaluate`, `export_step`, `export_ap242` and `Preview::mesh`](src/lib.rs). The [partup-ir crate](ir/src/lib.rs) holds the evaluated model and has no kernel dependencies.

### Contributing

A useful compatibility report includes a small original design, the command you ran and the geometry you expected. Please keep [the implementation independent](AGENTS.md) and distinguish observed syntax from proposed semantics.

PartUp is an independent project, unaffiliated with Anthropic. [Apache-2.0](LICENSE).

PartUp includes two [lettering faces](https://pzfreo.github.io/partup/partdown-2/reference/profiles/#raised-and-engraved-lettering) derived from DejaVu. Their [font licence](fonts/LICENSE.txt) accompanies the distribution.
