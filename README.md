# PartUp

**Local-first parametric CAD for humans and AI agents.** Built in pure Rust on the [SpringRep](https://github.com/pzfreo/springrep) B-rep kernel, PartUp compiles [Partdown](https://pzfreo.github.io/partup/partdown-2/) 2 & 3 designs to verified AP214/AP242 STEP solids, audits and heals geometry, renders technical views, and exposes a warm incremental MCP server for closed-loop AI CAD authoring — in your terminal or directly in the browser (WebAssembly).

[![Rust CI](https://github.com/pzfreo/partup/actions/workflows/ci.yml/badge.svg)](https://github.com/pzfreo/partup/actions/workflows/ci.yml)
[![PyPI](https://img.shields.io/pypi/v/partup)](https://pypi.org/project/partup/)
[![Live Playground](https://img.shields.io/badge/playground-try%20in%20browser-0ea5e9)](https://pzfreo.github.io/partup/playground/)
[![Licence](https://img.shields.io/badge/licence-Apache--2.0-blue)](https://github.com/pzfreo/partup/blob/main/LICENSE)

[**Live Playground**](https://pzfreo.github.io/partup/playground/) · [**Documentation**](https://pzfreo.github.io/partup/) · [Adoption](https://pzfreo.github.io/partup/adoption/) · [Partdown 2 Reference](https://pzfreo.github.io/partup/partdown-2/reference/) · [Partdown 3 Preview](https://github.com/pzfreo/partup/blob/main/docs/guide/partdown-3/index.md) · [Printable PDF](https://pzfreo.github.io/partup/partdown-2/partdown-2.pdf) · [124 Examples (ZIP)](https://pzfreo.github.io/partup/partdown-2/reference/examples.zip)

---

### Why PartUp?

- **Built for Partdown — text-first, human- and AI-readable CAD:** Designed by Anthropic for Claude's 3D Builds, [Partdown](https://pzfreo.github.io/partup/partdown-2/) expresses parametric geometry, named frames, and design intent as concise, diffable plain text rather than opaque binary files or brittle GUI histories. PartUp is an independent open-source implementation that runs Partdown locally.
- **Pure Rust, zero external CAD stack:** Runs natively on macOS, Linux, Windows, and WebAssembly with no cloud service and no OpenCASCADE install.
- **Closed-loop AI CAD authoring:** Native zero-dependency stdio **`partup mcp`**, persistent **`session`/`daemon`**, and browser **WebMCP** — backed by warm incremental B-rep/component caching, structured `--json` diagnostics with exact `nearest` edge/face hints, visual zoom (`crop_image`), and multi-agent assembly interface contracts.
- **Verification built in:** Inline design `check` assertions (`size`, `min_wall`, `capacity`, `no_collisions`, `clearance`), geometric `audit`, opt-in STEP `heal`, round-trip `--verify`, analytic B-rep `inspect`, feature `survey`, and visual/ranked `diff` — working on `.part`, `.asm`, `.step`, and `.stl` files alike (`survey` and `heal` remain B-rep/STEP only).
- **Fast daily workflow:** `partup new` scaffolding, live `-w`/`--watch` incremental rebuilds, shell completions with dynamic `--set <TAB>` parameter names, headless orthographic/section/line-art PNG renders, and an interactive 3D browser playground.

### What Partdown looks like

A Partdown part is an ordered history of sketches, solid features, and checks; an assembly connects parts via named coordinate frames and joints:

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

Override `pitch` on the command line (or drag the slider in the browser) and the plate grows from **34 × 18 × 6 mm** to **40 × 18 × 6 mm** while keeping the 7 mm end margins fixed:

![Illustration of the same jig at 20 mm and 26 mm pitch. The plate grows from 34 to 40 mm wide while the end margins stay fixed.](https://raw.githubusercontent.com/pzfreo/partup/main/docs/jig.svg)

---

## Try it now

### In your browser (no install)

Open the [**PartUp Live Playground**](https://pzfreo.github.io/partup/playground/) to edit and compile Partdown 2 & 3 models 100% client-side in Rust → WebAssembly — featuring an interactive WebGL2 3D viewport (smooth shading, crisp B-rep feature edges, X-Ray, line art, live X/Y/Z section cuts), auto-generated parameter sliders, 12 curated examples, 1-click `#code=...` shareable links, one-click STEP export, and **WebMCP** (`document.modelContext` / `navigator.modelContext`).

### In GitHub Actions (zero-config CAD CI)

Drop `pzfreo/partup@v0` into any Partdown repository to automatically build `.step`/`.stl`/`.3mf` files, render orthographic/cutaway/exploded views, run geometric audits & parameter-bound checks, diff PR changes with `partup diff` & `specify-pmi diff`, and post a sticky PR comment with a BOM and 1-click 3D playground links:

```yaml
permissions:
  contents: write
  pull-requests: write

steps:
  - uses: actions/checkout@v4
  - uses: pzfreo/partup@v0
```

See [docs/github-action.md](https://github.com/pzfreo/partup/blob/main/docs/github-action.md) for all inputs, outputs, private-repo notes, `commit-outputs: true` (for GitHub's native 3D STL viewer), and tag release bundles.

### Install the CLI

Prebuilt native wheels are published on [PyPI](https://pypi.org/project/partup/) for macOS (Apple Silicon & Intel), Linux (`x86_64` & `aarch64`), and Windows (`x64`) — no Rust toolchain required:

```sh
pip install partup
```

You can also install into an isolated CLI environment with `uv tool install partup` or `pipx install partup`.

<details>
<summary>Other installation methods (Cargo, Git source, GitHub Releases)</summary>

- **Cargo (stable Rust):** `cargo install --locked --git https://github.com/pzfreo/partup.git partup`
- **Python from Git source (Python 3.9+, Git, stable Rust):** `python -m pip install "git+https://github.com/pzfreo/partup.git"`
- **Prebuilt wheel download:** Download a `.whl` from [GitHub Releases](https://github.com/pzfreo/partup/releases) or a [CLI wheels workflow run](https://github.com/pzfreo/partup/actions/workflows/wheels.yml) and run `python -m pip install path/to/file.whl`.

</details>

### 60-second quickstart

```sh
# 1. Start a new parametric part (or try: partup new jig.part --from jig)
partup new bracket.part

# 2. Live incremental checks as you edit (also works on `build` and `render`)
partup check bracket.part --watch

# 3. Export STEP + orthographic technical sheet, overriding any parameter
partup build bracket.part --set width=60 -o wide.step --render wide.png --view sheet

# 4. Enable shell completions (includes dynamic `--set <TAB>` parameter names)
eval "$(partup completions zsh)"     # Zsh (add to ~/.zshrc)
eval "$(partup completions bash)"    # Bash (add to ~/.bashrc)
# Fish:       partup completions fish > ~/.config/fish/completions/partup.fish
# PowerShell: partup completions powershell | Out-String | Invoke-Expression
```

Run `partup example` to list all 23 bundled designs, or `partup docs cheatsheet` for a compact offline Partdown 2/3 syntax card.

---

## CLI at a glance

Run `partup <command> --help` for full options. All inspection and build commands accept `--set NAME=VALUE` (lengths in mm, angles in degrees, angular rates in degrees per second, masses in grams) and `--json` (plus `--compact` for token-lean output).

| Group | Command | What it does |
| --- | --- | --- |
| **Author & Build** | `new` | Scaffold a starter Partdown 2/`--v3` file, copy `--from EXAMPLE`, generate assembly `--stubs`, or `--wrap` a sibling COTS `.step` |
| | `check` | Validate syntax, build in memory, run declared & CLI checks (`--pose NAME\|all`, `--min-wall`, `--audit`, `--watch`) |
| | `build` | Export AP214/AP242 STEP (including hierarchical AP214 assembly STEP with per-instance placements & `COLOUR_RGB`) and/or watertight binary/ASCII STL (`--pose NAME`, `-o *.stl`, `--format stl`, `--stl PATH`, `--mesh-tol`, `--ascii`), with optional `--verify`, single-pass `--render` (`--explode`, `--cutout`, `--color-by-solid`), and `--watch` |
| | `render` | Headless 768×768 PNG previews (`--pose NAME`, `--explode FACTOR`, IR/STEP solid & face colours (including indexed polygon/path side and wall selectors and explicit mirror descendant sides in PartUp previews), `--color-by-solid`, `--view sheet\|iso\|front\|...`, `--clip`, `--cutout`, `--focus`, `--line-art`, `--grid`, `--watch`) |
| **Inspect & Verify** | `info` | Dimensions, bounding box, volume, mass & density-weighted assembly center of mass, Euler-Poincaré topology (including per-solid volume, bbox, and component names), parameters, declared assembly poses (`--pose NAME`), and `--slices` cross-sections (`.part`, `.asm`, `.step`, binary/ASCII `.stl`) |
| | `inspect` | Analytic B-rep surfaces (`--planes`, `--cylinders`, `--cones`, `--tori`, sorted largest-first), `--min-radius`/`--min-area`/`--sense` filters, `--edges`, `--stacks`, `--blends`, `--cavities`, `--exact` distances, `--pose NAME`, and assembly `--contract` (`.step`, `.stl`, `.part`, `.asm`) |
| | `survey` | Manufacturing feature & pattern recognition (holes, bosses, pockets, slots, fillets) + AP242 PMI via `quiddity` & `haecceity` (`.step`, `.part`, `.asm`; returns `E_UNSUPPORTED` on `.stl`) |
| | `audit` | Check B-rep/mesh validity, intra-solid thin walls, inter-solid proximity & clashes, tiny/suspect fillets, slivers, open shells, vanished finishes, and assembly moving-joint clearances & coupled gear meshes (`--pose NAME`, `--assembly`, `--strict`; `.part`, `.asm`, `.step`, `.stl`) |
| | `heal` | Opt-in multi-pass STEP repair guarded by `--max-move` with before/after round-trip audit |
| | `diff` | Compare volume, bbox, surfaces, ranked features, and PMI between two `.step`/`.stl`/`.part`/`.asm` files (with `--render` visual diff) |
| **Agents & Automation** | `mcp` | Native zero-dependency stdio MCP server with warm incremental caches |
| | `session` | Persistent JSONL session worker over stdio or `--socket` to a daemon |
| | `daemon` | Local Unix-socket daemon sharing warm B-rep/STEP caches across CLI calls |
| **Reference & Shell** | `example` | List or print the 23 bundled parametric examples (parts & multi-part mechanisms) |
| | `docs` | Built-in canonical Partdown 2/3 syntax reference (`cheatsheet`, `mechanisms`, or batched topics) |
| | `completions` | Generate `bash`, `zsh`, `fish`, or `powershell` completions with dynamic `--set` param lookup |

---

## AI agents & MCP

PartUp is designed so coding and CAD agents can iterate on exact B-rep geometry without guessing blindly or paying cold-build latency on every edit.

### Connect via MCP

**Claude Code:**

```sh
claude mcp add partup -- partup mcp
```

**Claude Desktop / Cursor / generic MCP clients:**

```json
{
  "mcpServers": {
    "partup": {
      "command": "partup",
      "args": ["mcp"]
    }
  }
}
```

`partup mcp` speaks JSON-RPC 2.0 over stdio (zero external dependencies), embeds a compact Partdown 2/3 quick-reference directly in `initialize.result.instructions`, and exposes 8 tools backed by a bounded LRU `IncrementalCache` (prefix reuse), `ComponentCache`, STEP cache, and immutable revision snapshots (`result_id` / `last_good_id`):

- **`build_verify_render`** — compile, verify checks/audit/STEP round-trip (including assembly `pose`, `check_poses`, `sweep_steps`, and mechanical fit/gear audit), optionally export hierarchical AP214/AP242 STEP and/or binary/ASCII STL (`output_stl`, `mesh_tol_mm`), and render inline PNGs (including `--explode` views) from one shared tessellation.
- **`inspect`** — query analytic surfaces, feature edges, coaxial stacks, blend chains, cavity pairings, or exact trimmed point-to-edge/face distances (with optional assembly `pose`).
- **`diff`** — compute volume/surface/ranked-feature/PMI diffs and visual diff overlays between files or cached revisions.
- **`docs`** — fetch `cheatsheet`, `mechanisms`, or batch multiple canonical Partdown 2/3 syntax cards in one call.
- **`crop_image`** — pure-Rust PNG/JPEG/WebP zoom/crop with normalized coordinate grid overlays for inspecting dense renders or drawings.
- **`assembly_contract`** & **`assembly_integrate`** — extract frame/joint/parameter/pose contracts without 3D builds and run selective pairwise collision/clearance integration, multi-pose/sweep verification, and exploded renders across multi-agent component revisions.
- **`scaffold_stubs`** — generate minimal, compilable `.part` component stubs (inferred parameters and required joint/`pin_slot` frames) directly from an assembly contract (`dry_run: true` by default, or `write: true` to stage atomically).

### Shell scripting & structured diagnostics

- **Warm CLI sessions:** Run `partup session` (stdio JSONL) or `partup daemon --idle-secs 900` + `partup session --socket ...` to share the same warm caches across shell invocations.
- **Self-correcting errors:** Pass `--json` (and `--compact` for token-lean responses) on CLI commands. Every error carries `code` (`E_USAGE`, `E_INPUT`, `E_UNSUPPORTED`, `E_SYNTAX`, `E_MODEL`, `E_EXISTS`, `E_OUTPUT`, `E_EXPORT`, `E_RENDER`, `E_AUDIT`, `E_VERIFY`, `E_HEAL`), 1-based `line`/`column`, an actionable `hint`, and — when an edge or face witness misses — up to 5 `nearest` B-rep candidates with exact midpoints/interior points, normals, and distances.
- **Predictable contracts:** Exit codes are **0** (success), **1** (input, modelling, check, or I/O error), and **2** (CLI usage error). Outputs are atomically staged beside the target and refuse to overwrite existing files without `--force`; source files and symlinks are protected.

---

## What you can build

The [Partdown 2 reference](https://pzfreo.github.io/partup/partdown-2/reference/) covers 11 chapters with [124 runnable examples](https://pzfreo.github.io/partup/partdown-2/reference/examples.zip), and each `.part`/`.asm` file declares its own language version (`partdown 2` or `partdown 3`, including imported siblings).

| Design task | Reference | Example |
| --- | --- | --- |
| Parameters, units (including `mm2` areas and `deg/s` scalar rates), formulas (scalar, profile, planar and three-coordinate point returns, named planar pair results, spatial station-list results in tube splines), pitch ratios, scalar `floor`/`ceil`/`round`, contextual pitch quantization with `floor`, contextual squared-length terms under `sqrt` and common-binding length quotients, and pre-geometry scalar length guards (`check name <= limit`) | [Expressions](https://pzfreo.github.io/partup/partdown-2/reference/expressions/) | [coupon.part](https://github.com/pzfreo/partup/blob/main/examples/coupon.part) |
| Sketches (including exact repeated unrounded polygon stations), projected physical planar sketch supports, gears (`arcs:`/`shift:`/`cone:`, conceptual low-tooth V3 spur gears), ellipses, splines, slots, independent local paired sketch rounds, convex inset arc collapse, positional or named planar move vectors, planar text advance alignment and filled glyph silhouettes and precomposed Ć/Ń/Ś lettering, SVG imports, and patterns with ratio- or angle-valued plot bounds | [Profiles](https://pzfreo.github.io/partup/partdown-2/reference/profiles/) · [Paths & patterns](https://pzfreo.github.io/partup/partdown-2/reference/paths/) | [flange.part](https://github.com/pzfreo/partup/blob/main/examples/flange.part) |
| Extrude, revolve (including full circular disc diameter), cut (including above a named explicit plane), explicit-pitch thread pilots, contextual `mass`, `frame` and `warning` feature identifiers, cylindrical `wrap:`, helical `thread` and sweeps about inline explicit axes, loft (including ordered placed nonparallel polygons), additive solid mirror lists, direct face edits, implicit lateral blends across smooth generator seams, and Booleans | [Solid operations](https://pzfreo.github.io/partup/partdown-2/reference/features/) | [hub.part](https://github.com/pzfreo/partup/blob/main/examples/hub.part) · [roller.part](https://github.com/pzfreo/partup/blob/main/examples/roller.part) |
| M1–M64 metric coarse, explicit fine metric and Unified tapped-hole pilots, placed and point-selected planar holes (including named coplanar cap fragments and occupied-side plain depthless drills), mixed named and literal drilling pairs, counterbores/countersinks, indexed counterbore floor and repeated planar near-witness axes (inferred frame basis), planar named-side shells, fillets, and planar chamfers with bounded prior-round terminations | [Holes & shells](https://pzfreo.github.io/partup/partdown-2/reference/drilling/) · [Finishes](https://pzfreo.github.io/partup/partdown-2/reference/finishes/) | [bushing.part](https://github.com/pzfreo/partup/blob/main/examples/bushing.part) |
| Spatial spline sweeps (including directed-start centered rectangular paths), tubes (including closed periodic circular spline rails), helices, skins, closed smooth parallel section and sharp radial rectangular sew grids, and sculpts with sampled material/void shells, closed spline slabs, zero-blend single-brush cuts, single-axis sculpt group rotations, and uniform scalar or axis-triple limbs | [Sweeps](https://pzfreo.github.io/partup/partdown-2/reference/sweeps/) · [Surfaces](https://pzfreo.github.io/partup/partdown-2/reference/surfaces/) | [rail.part](https://github.com/pzfreo/partup/blob/main/examples/rail.part) · [elbow.part](https://github.com/pzfreo/partup/blob/main/examples/elbow.part) |
| Sibling `.part`/`.step` imports, assemblies (`threaded`/`pressed` fits, loop closures), and mechanisms | [Imports](https://pzfreo.github.io/partup/partdown-2/reference/imports/) · [Assemblies](https://pzfreo.github.io/partup/partdown-2/reference/assemblies/) | [pair.asm](https://github.com/pzfreo/partup/blob/main/examples/pair.asm) · [gear_stage.asm](https://github.com/pzfreo/partup/blob/main/examples/gear_stage.asm) · [actuator.asm](https://github.com/pzfreo/partup/blob/main/examples/actuator.asm) |
| Materials, ISO 286 fits, datums, and AP242 semantic PMI | [Manufacturing](https://pzfreo.github.io/partup/partdown-2/reference/materials/) | [bearing.part](https://github.com/pzfreo/partup/blob/main/examples/bearing.part) |

### AP214 & AP242 STEP export

Plain geometry defaults to **AP214**. Declared semantic PMI (including datums, ISO 286 fits, signed size deviations, witnessed cylindrical faces, straight-cut bore groups, thickness, position and flatness) uses **AP242**. Supported single-solid, nonfaceted parts with tapped-hole threads, material and density, designation or declared mass also upgrade automatically. Explicit `--ap242` / `--uuid-namespace UUID` selects AP242, and `--no-uuids` omits stable entity UUIDs. See the [identity rules](https://github.com/pzfreo/partup/blob/main/docs/compatibility.md#ap242-identifiers).

```sh
partup build examples/bearing.part -o bearing.step   # Auto-selects AP242 (Ø12 H7 bore, datum A, Ø0.05 position tol)
partup build examples/blank.part --ap242 -o plate.step
```

---

## Rust & Python integration

<details>
<summary>Rust library API: incremental prefix caching & multi-view previews</summary>

Start with [`parse`, `evaluate`, `export_step`, `export_ap242`, `IncrementalCache`, and `Preview::mesh`](https://github.com/pzfreo/partup/blob/main/src/lib.rs). The [`partup-ir`](https://github.com/pzfreo/partup/blob/main/ir/src/lib.rs) crate holds the evaluated IR with zero geometry-kernel dependencies.

```rust
// Reuse unchanged B-rep feature prefixes across edits (caller-owned, bounded LRU cache)
let mut cache = partup::IncrementalCache::new();
let v1 = cache.compile_at(&part_v1, &overrides, path)?;
let v2 = cache.compile_at(&part_v2, &overrides, path)?;
let stats = cache.last_stats();

// Tessellate once and render multiple camera views from the same mesh snapshot
let preview = v2.prepare_preview()?;
let views: partup::Result<Vec<_>> = [
    partup::RenderView::Iso,
    partup::RenderView::Front,
    partup::RenderView::Top,
]
.into_iter()
.map(|view| preview.render_png_report(&partup::RenderOptions { view, ..Default::default() }))
.collect();
```

</details>

<details>
<summary>Python automation: verify dimensions in memory before exporting STEP</summary>

Pin an exact release with `pip install partup==0.2.25` for repeatable pipelines, then invoke the native `partup` binary via `subprocess`:

```python
import json, math, subprocess, tempfile
from pathlib import Path

work = Path(tempfile.mkdtemp(prefix="partup-"))
source = work / "jig.part"
source.write_bytes(subprocess.check_output(["partup", "example", "jig"]))
variant = [str(source), "--set", "pitch=26"]

model = json.loads(subprocess.check_output(["partup", "info", *variant, "--json"]))
assert model["solids"] == 1
assert all(math.isclose(a, b, abs_tol=1e-6) for a, b in zip(model["dimensions_mm"], [40, 18, 6]))

out = work / "jig.step"
subprocess.run(["partup", "build", *variant, "--verify", "-o", str(out)], check=True)
print(out)
```

</details>

---

## Known limits

PartUp implements a documented clean-room subset of Partdown 2 and a growing Partdown 3 preview. Key boundaries to be aware of:

- **Translation-only explicit frames:** `place(origin: [x,y,z])` uses the world-axis basis at the translated origin in Partdown 2 and 3.
- **Partdown 3 inch units:** `in` and `inch` are equivalent length suffixes with exact conversion to 25.4 mm, including literal parameter inference, ranges (`in 0.2..0.6 in`), geometry, assembly overrides, and print layer metadata.
- **Assembly scalar references:** File-backed Partdown 2 and 3 assemblies can access earlier component parameters and scalar lets using `alias.member`, including values derived from instance overrides.
- **Hierarchical AP214 assembly STEP & static pose export:** Explicit world and assembly-frame anchors can coexist with one implicit native root when the first declared single instance is undriven. Assemblies support `fixed`, `revolute`, `prismatic`, `cylindrical`, `planar`, and `pin_slot` joints, `close = revolute(...)` / `close = pin_slot(...)` kinematic loop closure over passive/`free: true` linkages, qualified sub-assembly `pose` coordinates (`sub.joint`), declarative `physics = friction(...) / spring(...)` metadata (`N`, `Nm`, `N/mm`, `N/m`, `Nm/deg`, `Nm/rad`), and `m`/`cm` length units; exports produce a hierarchical AP214 STEP assembly (`NEXT_ASSEMBLY_USAGE_OCCURRENCE` per-instance placements, deduplicated prototypes, and `COLOUR_RGB` styling) or a static STL mesh snapshot at the active pose (activate declared poses with `--pose NAME`, verify all poses with `check --pose all`, run a static collision check for a fixed direct-part Partdown 2 assembly via `check no_collisions(sweep: [])`, or sweep joint limits via Partdown 3 `check no_collisions(sweep: [...])` and MCP `check_poses`/`sweep_steps`); joint kinematics, physics metadata, and component-level PMI are omitted from assembly STEP export with a warning.
- **IR-only metadata:** Declared part and face colours (plus STEP `STYLED_ITEM`/`COLOUR_RGB` colours) are rendered across `.part`, `.asm`, and `.step` previews, and component colours are exported as `COLOUR_RGB` in hierarchical AP214 assembly STEP; materials (used for density-weighted mass and center-of-mass roll-up), manufacturing routes, and named frames are retained in the IR and JSON reports (and omitted from STEP with a warning). Named drilling axis sets may combine distinct patterns on the same direct planar entry cap in source order. Individual drilling axes accept an explicit orthogonal X direction. Face placement frames support ordered local point lists and row/grid generators on existing principal planar supports. Spun named frame sets accept an explicit angle step, preserving ordered origins and axes. Partdown 2 and 3 accept calculated positive `mass` expressions with canonical grams, including parameter overrides and sibling values. Partdown 2 and 3 support witnessed cylindrical position PMI with ordered datum references and coplanar planar datum and flatness groups. Partdown 2 and 3 support zero-based selection of scalar lists by count-valued expressions. Face-color near selectors also accept indexed alternatives of three-coordinate world points. Partdown 3 also supports selected coordinate rows, explicit placement alternatives and sibling scalar-list aliases. Partdown 2 and 3 support qualified sibling planar point lists and row patterns in repeat and hole placements. Ring patterns accept an omitted center, using the local origin. Partdown 3 procurement accepts `made bought`, `bought "note"`, and standalone `bought` after a primary fabrication route, preserving acquisition, the procurement note, and primary versus alternative routes. Fabrication routes retain positive explicit sheet-stock thickness in millimetres in IR and procurement JSON.
- **Faceted geometry & STL input:** Sculpted forms and imported binary/ASCII `.stl` meshes are approximate faceted surfaces — inspect critical fits carefully before manufacture. Direct `.stl` input is supported on `info`, `inspect`, `audit`, `render`, and `diff` (and `session`/`mcp` `inspect`/`diff`), defaulting to a 5,000,000-triangle limit configurable via `--max-triangles`, `PARTUP_MAX_STL_TRIANGLES`, `StlLoadOptions`, or `CompileOptions`; `survey` is not yet supported for `.stl` meshes (`E_UNSUPPORTED`).
- **Unsupported sheet-metal `flange`:** Dedicated native sheet-metal `flange` commands are not yet supported.
- **Experimental extensions off by default:** Non-standard extensions (explicit binary Booleans `union`/`difference`/`intersection`, sketch `*`, `edges(at: ...)`, `precisionSweep`, `directEdit`, `readStep`) require the `experimental` Cargo feature.
- **Full compatibility matrix:** For detailed edge cases, resource budgets, and observed vs. inferred behaviour, see [docs/compatibility.md](https://github.com/pzfreo/partup/blob/main/docs/compatibility.md) and [docs/language-audit.md](https://github.com/pzfreo/partup/blob/main/docs/language-audit.md).

---

## Verification & clean-room provenance

Alongside unit, integration, and reference tests (124 original teaching examples), PartUp is continuously verified in CI against a [100-design pinned public corpus](https://github.com/pzfreo/partup/blob/main/tools/designs.tsv) (93 parts and 7 assemblies) — all **100/100** pass independent STEP readback and geometric verification.

<details>
<summary>Clean-room method, 100-design corpus breakdown, and historical benchmarks</summary>

### Independent clean-room methodology

PartUp was developed using **public Partdown designs and matching publisher STEP files as language evidence**, without invoking Claude or ShapeKit, inspecting extracted application bundles, or using another Partdown compiler's implementation. [PROVENANCE.md](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md) and [CLEAN_ROOM.md](https://github.com/pzfreo/partup/blob/main/CLEAN_ROOM.md) record all sources, boundaries, and decisions.

1. **Observe syntax & geometry** from public designs and separate observed syntax from inferred semantics.
2. **Write minimal original tests** with independently verified analytic answers (volumes, areas, distances, topology).
3. **Implement in pure Rust** (`partup-ir` kernel-independent IR → `springrep` B-rep → `haecceity` AP242 PMI / `quiddity` recognition).
4. **Verify against the pinned corpus** via an independent [Rust STEP verifier](https://github.com/pzfreo/partup/blob/main/verify/src/main.rs).

### The 100-design public corpus

The [manifest](https://github.com/pzfreo/partup/blob/main/tools/designs.tsv) pins each design to a repository commit and SHA-256 digest (downloaded by CI at test time; never checked into this repository):

| Public source | Parts | Assemblies | Verified STEP |
| --- | ---: | ---: | ---: |
| [TurkisiEngineering/turkisi-cad-hub](https://github.com/TurkisiEngineering/turkisi-cad-hub) | 39 | 1 | 40 |
| [makesgamessteve-hash/fukuruma](https://github.com/makesgamessteve-hash/fukuruma) | 29 | 4 | 33 |
| [Tom0Brien/evin](https://github.com/Tom0Brien/evin) | 15 | 0 | 15 |
| [bmelton/chambermaid](https://github.com/bmelton/chambermaid) | 9 | 1 | 10 |
| [elkuku/watch-arm](https://github.com/elkuku/watch-arm) | 0 | 1 | 1 |
| [YiannisBourkelis/autoptis](https://github.com/YiannisBourkelis/autoptis) | 1 | 0 | 1 |
| **Total** | **93** | **7** | **100** |

A separate [dependency manifest](https://github.com/pzfreo/partup/blob/main/tools/dependencies.tsv) tracks 30 referenced files (29 pass standalone STEP readback; one supplies declarations only). See [docs/conformance.md](https://github.com/pzfreo/partup/blob/main/docs/conformance.md) and [docs/springrep.md](https://github.com/pzfreo/partup/blob/main/docs/springrep.md) for boundary comparisons and historical benchmark scores (`5,452/5,452` expanded and `387/387` shared evidence-track programs in [partdown-conformance](https://github.com/pzfreo/partdown-conformance/tree/main/evidence)).

</details>

---

## Development & contributing

Read [AGENTS.md](https://github.com/pzfreo/partup/blob/main/AGENTS.md) and [CLEAN_ROOM.md](https://github.com/pzfreo/partup/blob/main/CLEAN_ROOM.md) before contributing. With stable Rust and Python 3.12:

```sh
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked
cargo test --locked --no-default-features
python3 tools/check_reference.py target/debug/partup
```

To build or serve the WebAssembly browser playground locally, see [web/README.md](https://github.com/pzfreo/partup/blob/main/web/README.md). To preview the MkDocs site locally, install [docs/requirements.txt](https://github.com/pzfreo/partup/blob/main/docs/requirements.txt) and run `mkdocs serve`.

<details>
<summary>Run the pinned 100-design corpus verifier locally</summary>

```sh
cargo run --locked --manifest-path verify/Cargo.toml -- target/debug/partup
cargo build --release --locked --example probe
cargo build --release --locked --manifest-path verify/Cargo.toml
python3 tools/compatibility.py
```

Pass `--offline DIR` to reuse a local mirror of the pinned manifest files.

</details>

### Credits & licence

The Partdown language was designed by Anthropic for Claude's 3D Builds; PartUp is an independent open-source clean-room implementation, unaffiliated with Anthropic. Licensed under [Apache-2.0](https://github.com/pzfreo/partup/blob/main/LICENSE). Included [lettering faces](https://pzfreo.github.io/partup/partdown-2/reference/profiles/#raised-and-engraved-lettering) derived from DejaVu are distributed under their [font licence](https://github.com/pzfreo/partup/blob/main/fonts/LICENSE.txt).
