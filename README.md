# Partwright

Compile a small subset of Partdown 2 mechanical designs to STEP AP214 solids with Rust and SpringRep.

## Try it

From the repository root with stable Rust:

```sh
cargo run --locked -- check examples/blank.part
# Gauge blank: 32 x 18.5 x 4 mm
cargo run --locked -- build examples/coupon.part -o coupon.step
cargo run --locked -- build examples/coupon.part --set span=50 --set bore=10 -o wide.step
```

The [coupon](examples/coupon.part) starts at 40 × 20 × 5 mm with a central Ø8 through-hole. Changing the span to 50 updates the dependent depth and height to 25 and 6 mm. Output files must be new. Exit codes are 0 for success, 1 for input, build or I/O errors and 2 for incorrect usage.

## What works

One XY sketch containing a centred rectangle, a [circle](examples/pin.part), or a rectangle minus a concentric circle. One positive extrusion along +Z. Ranged length parameters, let bindings, arithmetic and parentheses. Unsupported syntax, including assemblies, fillets and multiple extrusions, produces an error.

The library exposes `parse` for the typed syntax tree, `evaluate` for dimensional checks and override resolution, and `export_step` for SpringRep. The CLI's `check` stops before modelling. See [compatibility](docs/compatibility.md) and [provenance](PROVENANCE.md).

## Development

```sh
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
cargo build --locked
cargo run --locked --manifest-path verify/Cargo.toml -- target/debug/partwright
```

The last command builds an independent Rust verifier. It runs the CLI on four cases, reopens each STEP with Haecceity and checks solid count, dimensions, volume and centroid. Quiddity checks through-hole classification, diameter, direction and depth. The verifier has its own lockfile and stays out of the compiler dependency graph.

Independent project, unaffiliated with Anthropic. [Apache-2.0](LICENSE).
