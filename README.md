# Partwright

An independent Rust project working towards a command-line compiler for Partdown 2 mechanical designs.

The first milestone checks a rectangular blank and reports its nominal dimensions. It does not generate geometry or STEP files yet.

## Try it

From the repository root with stable Rust installed:

```sh
cargo run --locked -- check examples/blank.part
# Gauge blank: 32 x 18.5 x 4 mm
```

The [sample](examples/blank.part) uses two adjustable dimensions. Change the width default to 50 to see the result, or 70 to trigger a range error. The CLI returns 0 on success, 1 for file or input errors and 2 for incorrect usage.

## Current subset

The library entry point is `partwright::parse_blank`. It accepts one named part, optional ranged length parameters with labels, one rectangle on XY and one positive extrusion. Dimensions are unsigned decimal literals or references to parameters. Bare dimensions are interpreted as millimetres. Comments start with `//` outside strings.

Other constructs, including metadata, arithmetic, cuts and assemblies, are outside this subset. Rejection here says nothing about whether a different Partdown implementation accepts a file.

## Development

```sh
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
```

Next steps are to preserve source spans and expressions in a typed model, evaluate a Rust geometry backend such as SpringRep, and verify STEP exports against independent measurements. The initial reader uses only the Rust standard library.

See [compatibility notes](docs/compatibility.md) and [provenance](PROVENANCE.md). Independent project, unaffiliated with Anthropic. [Apache-2.0](LICENSE).
