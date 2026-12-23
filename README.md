# Partwright

Compile a small subset of Partdown 2 mechanical designs to STEP solids with Rust, SpringRep and Haecceity.

## Try it

From the repository root with stable Rust:

```sh
cargo run --locked -- check examples/blank.part
# Gauge blank: 32 x 18.5 x 4 mm
cargo run --locked -- build examples/coupon.part -o coupon.step
cargo run --locked -- build examples/coupon.part --set span=50 --set bore=10 -o wide.step
```

The [coupon](examples/coupon.part) starts at 40 × 20 × 5 mm with a central Ø8 through-hole. Changing the span to 50 updates the dependent depth and height to 25 and 6 mm. Output files must be new. Exit codes are 0 for success, 1 for input, build or I/O errors and 2 for incorrect usage.

## AP242 and manufacturing requirements

```sh
cargo run --locked -- build examples/bearing.part -o bearing.step
cargo run --locked -- build examples/blank.part --ap242 -o plate.step
```

The [bearing example](examples/bearing.part) has a named Ø12 H7 through-hole, datum A on the lower face and a Ø0.05 mm position zone relative to A. This example illustrates semantic PMI exchange. A single plane leaves the XY location underconstrained.

PMI selects AP242 automatically. Geometry alone defaults to AP214 unless you pass `--ap242`. The library provides `export_step` and `export_ap242`. The default Cargo feature `ap242` enables Haecceity. With `--no-default-features`, only SpringRep is required and exporting PMI fails explicitly.

## What works

Build ordered features with sketches on XY, XZ, YZ or supported planar caps. Extrude, revolve, cut and combine named solids. The [stepped hub](examples/hub.part) builds a boss on a flange and cuts through both. The [grooved roller](examples/roller.part) revolves a section about the sketch Y axis.

```sh
cargo run --locked -- build examples/hub.part --set bore=5 -o hub.step
cargo run --locked -- build examples/roller.part -o roller.step
```

M7 adds fillets and chamfers, straight and bent round sweeps, helical cuts, ruled lofts, mirrors and planar shells. Try the [bushing](examples/bushing.part) and [bent rod](examples/elbow.part).

```sh
cargo run --locked -- build examples/bushing.part -o bushing.step
cargo run --locked -- build examples/elbow.part --set radius=4 -o elbow.step
```

Use [the drilling jig](examples/jig.part) to try a reusable profile, a named point array, countersinks and a group of hole axes. Change the spacing with `cargo run --locked -- build examples/jig.part --set pitch=26 -o jig.step`. Sketches also accept explicitly oriented planes for finite linear sweeps. Solid patterns can rotate one or more additive features around a world axis.

Use optional offsets and forward, reverse or symmetric extrusion. Compose named regions from rectangles, circles, polygons, rounded corners, slots, strokes and line/arc paths. Combine regions with planar booleans, transforms and patterns. Disconnected profiles can produce multiple STEP solids. One named through-hole is supported on a plain rectangular plate.

Try `cargo run --locked -- build examples/flange.part -o flange.step` for an offset [slotted flange](examples/flange.part) with grid-patterned holes.

Typed length, angle, count and ratio parameters, optional ranges, explicit units, arithmetic, trigonometry, material and procurement metadata, manufacturing alternatives and named frames. Unsupported syntax, including assemblies and free-form splines, produces an error.

The library exposes `parse` for the typed syntax tree, `evaluate` for dimensional checks and override resolution, and `export_step` for SpringRep. The CLI's `check` builds the geometry and resolves named references without writing STEP. See [compatibility](docs/compatibility.md) and [provenance](PROVENANCE.md).

## Kernel-independent IR

`evaluate` lowers syntax to `partwright::ir::Model`. The [partwright-ir crate](ir/src/lib.rs) has no dependencies. SpringRep and Haecceity consume the same resolved geometry, named features and PMI. The [locator block](examples/mount.part) demonstrates M4. Try `cargo run --locked -- check examples/mount.part --set angle=45`. Manufacturing metadata, appearance and frames are IR-only. The CLI warns when STEP export omits them.

## Public compatibility tests

On pushes and pull requests, CI verifies [100 pinned design files](tools/designs.tsv) from six repositories. The manifest stores a minimum stage, SHA-256 and URL per file. Designs are downloaded into a temporary directory and never committed. The sample has 93 parts and seven assemblies. The files are observations of syntax with no independent certification of validity.

The M8 baseline requires 89 designs to pass the declaration check, 82 to parse completely and 80 to pass independent STEP readback (up from 65 in M7). The report separates language and evaluation errors, kernel and STEP errors, independent verification errors and infrastructure failures. CI enforces each file's minimum stage and flags crashes, unavailable or changed inputs and failed verification. Nine original positive controls run separately.

## Development

```sh
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked
cargo build --locked
cargo run --locked --manifest-path verify/Cargo.toml -- target/debug/partwright
cargo build --locked --example probe
python3 tools/compatibility.py
```

The verify package builds an independent Rust verifier. It runs the CLI on five cases, reopens each STEP with Haecceity and checks solid count, dimensions, volume and centroid. Quiddity checks through-hole classification, diameter, direction and depth. The verifier has its own lockfile. Quiddity is only used for verification. The Python standard-library runner orchestrates downloads and Rust subprocesses. Use `--offline DIR` with files numbered 0 through 99 in manifest order to repeat the same checks locally. For simple extrusions the probe computes reference measurements from the IR. For complex histories it measures the SpringRep solid before export and checks the independently imported geometry against those measurements. Haecceity also compares semantic PMI on AP242 readback. These checks test internal consistency, not equivalence with another compiler.

Independent project, unaffiliated with Anthropic. [Apache-2.0](LICENSE).
