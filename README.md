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

One sketch on XY, XZ or YZ with optional offset and forward, reverse or symmetric extrusion. Compose named regions from rectangles, circles, polygons, rounded corners, slots, strokes and line/arc paths. Combine regions with planar booleans, transforms and patterns. Disconnected profiles can produce multiple STEP solids. One named through-hole is supported on a plain rectangular plate.

Try `cargo run --locked -- build examples/flange.part -o flange.step` for an offset [slotted flange](examples/flange.part) with grid-patterned holes.

Typed length, angle, count and ratio parameters, optional ranges, explicit units, arithmetic, trigonometry, material and procurement metadata, manufacturing alternatives and named frames. Unsupported syntax, including assemblies, fillets and multiple extrusions, produces an error.

The library exposes `parse` for the typed syntax tree, `evaluate` for dimensional checks and override resolution, and `export_step` for SpringRep. The CLI's `check` resolves planar geometry and stops before solid generation. See [compatibility](docs/compatibility.md) and [provenance](PROVENANCE.md).

## Kernel-independent IR

`evaluate` lowers syntax to `partwright::ir::Model`. The [partwright-ir crate](ir/src/lib.rs) has no dependencies. SpringRep and Haecceity consume the same resolved geometry, named features and PMI. The [locator block](examples/mount.part) demonstrates M4. Try `cargo run --locked -- check examples/mount.part --set angle=45`. Manufacturing metadata, appearance and frames are IR-only. The CLI warns when STEP export omits them.

## Public compatibility tests

On pushes and pull requests, CI verifies [100 pinned design files](tools/designs.tsv) from six repositories. The manifest stores a minimum stage, SHA-256 and URL per file. Designs are downloaded into a temporary directory and never committed. The sample has 93 parts and seven assemblies. The files are observations of syntax with no independent certification of validity.

The M5 baseline validates declarations through the first sketch keyword for 80 parts. Eight complete designs must pass independent STEP readback, up from zero in M4. They cover a valve stem, a connecting rod, a carbon-fibre base, two wing inserts, a fan rotor, paired headlights and a lock nut. CI reports full parsing, evaluation, export and verification separately. Unsupported input is expected at the recorded stage. Failures include per-file regression, compiler crash, unavailable input, changed content or failed verification. Raise each minimum after reviewing improvements. Four original positive controls exercise all stages outside the sample.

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

The verify package builds an independent Rust verifier. It runs the CLI on five cases, reopens each STEP with Haecceity and checks solid count, dimensions, volume and centroid. Quiddity checks through-hole classification, diameter, direction and depth. The verifier has its own lockfile. Quiddity is only used for verification. The Python standard-library runner orchestrates downloads and Rust subprocesses. Use `--offline DIR` with files numbered 0 through 99 in manifest order to repeat the same checks locally. The probe computes reference measurements from the IR. Haecceity also compares semantic PMI on AP242 readback. These checks test internal consistency, not equivalence with another compiler.

Independent project, unaffiliated with Anthropic. [Apache-2.0](LICENSE).
