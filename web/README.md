# PartUp Browser Demonstration

Run the **Partdown 2 & 3** CAD language and **PartUp** Rust compiler directly in your browser using WebAssembly — with zero backend server, zero external CDN dependencies, an interactive WebGL2 3D viewport, live parameter sliders, and instant AP214 STEP export.

## Features

- **100% client-side Rust → WebAssembly compilation**: Runs `partup` (including the SpringRep B-rep kernel) inside a dedicated Web Worker with `IncrementalCache` feature-prefix reuse.
- **Interactive WebGL2 3D CAD viewport**:
  - Smooth per-face studio shading with crisp B-rep feature edges
  - Shaded, Smooth, X-Ray, and Technical Line Art display modes
  - Perspective / Orthographic toggle and camera presets (`Iso`, `Front`, `Right`, `Top`, `Fit`) + 3D XYZ orientation gizmo
  - Live X / Y / Z half-space section plane clipping with cut-face tinting
  - Adaptive millimeter ground grid, 3D bounding box, and named `frame` triads
- **Live Partdown editor & parametric sliders**: Syntax highlighting, error/warning line markers with click-to-jump diagnostics, nearest B-rep edge/face witness hints, auto-generated sliders from `param` declarations, and an insertable Partdown 2/3 syntax guide.
- **STEP Export & Inspection**: One-click download or in-browser ISO 10303-21 AP214 STEP preview. Parts that declare semantic PMI (datums, ISO 286 fits, positional tolerances) parse and display their PMI metadata in the browser while exporting AP214 geometry; use the native `partup` CLI to emit AP242 files with embedded semantic PMI (upstream `step-io 0.4.0` calls `SystemTime::now()`, which is unavailable on `wasm32-unknown-unknown`).
- **WebMCP (Web Model Context Protocol) support**: Automatically feature-detects `document.modelContext` (W3C WebML CG draft) with fallback to `navigator.modelContext` (Chrome early preview), registering 10 typed JSON-Schema tools (`list_examples`, `load_example`, `get_current_model`, `compile_partdown`, `set_parameters`, `set_viewport`, `capture_viewport`, `export_step`, `partdown_reference`, `clear_compiler_cache`) with `annotations.readOnlyHint` and `AbortSignal` cleanup. Click the **WebMCP** button in the top bar to inspect tool schemas, run local test invocations, or monitor live agent activity.

## Build, Test, and Run

Prerequisites: stable Rust with the `wasm32-unknown-unknown` target, `wasm-bindgen-cli` (`0.2.130`), Python 3, and Node.js (for automated verification).

```sh
rustup target add wasm32-unknown-unknown
./web/build.sh
node web/test_wasm.mjs
node web/test_webmcp.mjs
node web/test_share.mjs
python3 web/serve.py --port 8080
```

Then open [http://127.0.0.1:8080/](http://127.0.0.1:8080/) in a WebGL2-capable browser.

## GitHub Pages Deployment

The [Documentation workflow](../.github/workflows/pages.yml) builds the MkDocs site into `site/`, compiles and verifies `web/pkg/` with `./web/build.sh`, `node web/test_wasm.mjs`, `node web/test_webmcp.mjs`, and `node web/test_share.mjs`, and stages the runtime playground files into `site/playground/` via `./web/stage_pages.sh` so the playground deploys alongside the Partdown docs at `https://pzfreo.github.io/partup/playground/`.
