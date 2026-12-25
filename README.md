# PartUp

[PartUp documentation](https://pzfreo.github.io/partup/) · [Partdown 2 language reference](docs/guide/partdown-2/reference/index.md) · [100 examples](docs/guide/partdown-2/reference/examples.zip) · [Printable reference](docs/guide/partdown-2/partdown-2.pdf)

**An independent, clean-room Rust compiler for Partdown 2.** Turn a text description of a mechanical part into a STEP solid on your own machine. No Claude account, ShapeKit installation or cloud service is required.

[![Rust CI](https://github.com/pzfreo/partup/actions/workflows/ci.yml/badge.svg)](https://github.com/pzfreo/partup/actions/workflows/ci.yml)
[![Licence](https://img.shields.io/badge/licence-Apache--2.0-blue)](LICENSE)

**100 of 100 public designs** compile unchanged and pass independent STEP readback. The [test corpus](#the-100-design-corpus) includes 93 parts and seven assemblies. Assemblies export as static sets of solids. Some surfaces are approximate. This measures STEP transfer, not agreement with another compiler.

The [original Springcraft judge](https://github.com/pzfreo/partdown-conformance/tree/main/results/combined) passed **3,011 of 5,217 cases (57.72%)** with native PartUp and syntax observed in public designs. That includes 2,999 strict geometry passes and 12 permitted refusals. A full case can require several builds, measurements and transformations. The separate program scores below measure individual files.

The full run retained all 2,793 prior passes and added 218, including all 180 wins from the first three [family trials](https://github.com/pzfreo/partdown-conformance/tree/main/observed/families). The [new samples](https://github.com/pzfreo/partdown-conformance/tree/main/observed/families/sections) passed one of three each for lofts, variable or noncircular blends and corner transitions. Those three wins remain separate.

The native Rust writer passes **5,452 of 5,452 expanded programs** and **387 of 387 shared programs** in the [evidence-track benchmark](https://github.com/pzfreo/partdown-conformance/tree/main/evidence). The overlapping suites are reported separately. Expanded includes 5,393 STEP checks and 59 required rejections. [Periodic face partitioning](docs/compatibility.md#native-periodic-step-export) runs inside the Rust writer with no Open Cascade dependency. The 65 inferred programs still need independent language evidence. See the [original benchmark](https://github.com/pzfreo/partdown-conformance/tree/main/results) for earlier measurements on different input files.

See the [387 examples using observed syntax](https://github.com/pzfreo/partdown-conformance/tree/main/examples). [Experimental trials](https://github.com/pzfreo/partdown-conformance/tree/main/experimental) are excluded from the Partdown score.

## What is Partdown?

Partdown is the text-based CAD format used by Claude’s 3D Builds. A design can describe how to make a part, from a dimension or a sketch through to the features cut into it. It can also name faces and specify manufacturing requirements such as a bore fit.

That makes the design easy to review in a diff. With PartUp you can keep the source in Git, change a parameter from the command line and rebuild the solid in CI.

Here’s a [drilling jig](examples/jig.part). The hole spacing is a parameter called `pitch`. The plate width is `pitch + 14`, so the hole centres always stay 7 mm from the ends.

![Illustration of the same jig at 20 mm and 26 mm pitch. The plate grows from 34 to 40 mm wide while the end margins stay fixed.](docs/jig.svg)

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

## Upgrading

The CLI is `partup`. Existing installations keep their original executable until upgraded. The STEP wrapper reads `PARTUP` first and still accepts the legacy environment variable. The AP242 UUID namespace is unchanged.

## Try it locally

Install the CLI with Python 3.9+, Git and stable Rust. This builds the native executable from source. PartUp is not published to PyPI.

```sh
python -m pip install "git+https://github.com/pzfreo/partup.git"
partup --help
partup example jig > jig.part
partup check jig.part
partup info jig.part --json
partup build jig.part
partup build jig.part --set pitch=26 -o wide-jig.step
```

For an install without Rust, download a matching artifact from [CLI wheels](https://github.com/pzfreo/partup/actions/workflows/wheels.yml), unzip it and run `python -m pip install` with the path to the wheel. Pushes build Linux wheels. Manual and version-tag builds also target macOS and Windows.

Use `partup example` to list bundled designs and `partup help build` for export options. Run `partup info jig.part` for parameter bounds, dimensions, volume and centroid. By default, `build` writes a new STEP file beside the input and refuses to overwrite existing files.

### Run directly with Cargo

```sh
git clone https://github.com/pzfreo/partup.git partup
cd partup
cargo run --locked -- check examples/jig.part
cargo run --locked -- build examples/jig.part -o jig.step
cargo run --locked -- build examples/jig.part --set pitch=26 -o wide-jig.step
```

Open the two STEP files in a CAD viewer. The plate grows from 34 × 18 × 6 mm to 40 × 18 × 6 mm. Both have two Ø4 mm through-holes with Ø8 mm countersinks. Try `--set pitch=32` to see the declared range enforced.

`check` builds the geometry and resolves named references without writing a file. `build` requires a new output path. The CLI returns 0 for success, 1 for input, build or I/O errors and 2 for incorrect usage.

## What can I build?

| Start with | What it demonstrates |
|---|---|
| [Parametric coupon](examples/coupon.part) | Change width and bore diameter together with `--set span=50 --set bore=10`. Dependent dimensions update automatically. |
| [Slotted flange](examples/flange.part) | Combine planar regions, cut slots and repeat holes on a grid. |
| [Stepped hub](examples/hub.part) | Sketch on an existing face, add a boss and bore through both features. |
| [Grooved roller](examples/roller.part) | Revolve a section around a sketch axis. Explicitly placed sketches can also turn around their own local axes. |
| [Lead-in bushing](examples/bushing.part) | Select inner and outer rims by name and chamfer both ends. |
| [Bent rod](examples/elbow.part) | Sweep a round section along a three-dimensional path with tangent bends. |
| [Bent rail](examples/rail.part) | Sweep a rectangular profile around a bend. |
| [Fin](examples/fin.part) | Extrude a smooth interpolating spline outlined by a list of points. |
| [Bearing plate](examples/bearing.part) | Export a datum, H7 fit and positional tolerance as semantic STEP AP242 data. |

PartUp also supports typed parameters, units, arithmetic and trigonometry, reusable profile formulas, oriented sketch planes, solid booleans, combined edge selections for fillets and chamfers, equal-setback chamfers across a change in slope on a bilinear face, planar rectangular skins, helical cuts and sweeps with placed sections, ellipses with optional elliptical openings and rectangular clips, inline spline point lists, ruled lofts, shells with planar or curved walls, mirrors and circular arrays. Disconnected parts can be exported as multiple STEP solids.

The [public design extensions](docs/compatibility.md#public-design-extensions) include scalar formulas, signed offsets, placed through cuts, draft, wire springs, patterned tools and parameterized static assemblies. The [geometry tests](tests/public_forms.rs) show small examples and their expected measurements.

Default builds reject four locally designed forms. To try the [experimental proposals](docs/compatibility.md#experimental-modelling-commands), build with `cargo build --release --locked --features experimental`. This enables `precisionSweep`, `directEdit`, `readStep` and `edges(at:…)`.

Select [edges](docs/compatibility.md#edge-sets-on-the-current-solid) by feature, shared faces, pocket floor or a unique point such as `edges(near:[0,-10,6])`. Reserve the list form such as `rim = chamfer(edges(at:[[0,2,8]]),1)` for experiments.

Use `stock = import("core.part")` to start from a sibling part and `opening = cut(import: "numerals.part")` to subtract one. A quoted file uses its parameter defaults. Use a named `use` declaration for overrides.

Try a [two-link assembly](examples/pair.asm) with a cylindrical joint using `partup build examples/pair.asm -o pair.step`. PartUp resolves sibling parts, applies component parameters and places each solid at its declared joint position.

**Current limits.** Assembly STEP files flatten the hierarchy and omit motion. Sculpted and reconstructed mesh surfaces are faceted approximations. Verify critical fits separately. Booleans on spline profiles and some complex surface operations remain unsupported. Unsupported geometry produces an error. Materials, manufacturing routes, colours and named frames remain in the intermediate representation. The CLI warns when export omits them. See the [compatibility notes](docs/compatibility.md) for exact syntax, limits and interpretation choices.

Decimal exponents such as `1e-3`, `floor(t/4)` in point plots and escaped quotes such as `1\"` in parameter labels are supported. A named through-hole on a rounded plate keeps its axis frames and must clear the curved perimeter.

In a line-and-arc sketch, independent patterns contribute together. Named regions used to construct another region remain available for reuse without adding their outlines back into the result.

Check the [orientation notes](docs/compatibility.md#published-geometry-checks--2026-12-25) when upgrading a design with hexagonal sockets or partial XZ turns about local y.

You can drill a single hole and keep machining the part. A named frame also supports plain through-holes and blind counterbores. For reversed extrusions, `start` and `end` follow the direction of travel. See the [language audit](docs/language-audit.md) for the dimensions behind these decisions and the rules that remain uncertain.

### Manufacturing data in STEP

```sh
cargo run --locked -- build examples/bearing.part -o bearing.step
cargo run --locked -- build examples/blank.part --ap242 -o plate.step
```

The bearing plate carries a Ø12 H7 bore, datum A on the lower face and a Ø0.05 mm positional tolerance relative to A. PartUp reads back the semantic product and manufacturing information (PMI) and checks its association with the geometry. This is an exchange example. A single datum plane leaves the bore’s XY position underconstrained.

PMI selects AP242 automatically. Geometry alone defaults to AP214. Use `--ap242` to request AP242 explicitly. Building with `--no-default-features` disables AP242 and makes PMI export fail explicitly.

AP242 includes stable UUIDs for named features and faces by default. Use
`--no-uuids` to omit them. The part name determines the default namespace.
For independent designs with the same name, supply a distinct UUID for each
design and reuse it across revisions. This override also selects AP242.

```sh
partup build examples/bearing.part --no-uuids -o legacy.step
partup build examples/blank.part --uuid-namespace 550e8400-e29b-41d4-a716-446655440000 -o blank.step
```

Library callers can use `export_ap242_with_uuids` with `UuidPolicy::Disabled`
or `UuidPolicy::Namespace`. See [identity rules](docs/compatibility.md#ap242-identifiers).

## How we built an independent implementation

We started with a question. Could someone take a publicly shared Partdown design, edit it and generate a usable solid without access to the system that created it?

Our clean-room approach used **public design files as language evidence**. Some designs may themselves have been generated by Claude. We did not invoke Claude or ShapeKit, inspect extracted application bundles or use another Partdown compiler’s implementation as source material. OpenAI Codex wrote the initial Rust implementation and original fixtures. [PROVENANCE.md](PROVENANCE.md) records the research boundaries, sources and decisions. “Clean-room” describes the development method. We have no formal certification.

1. **Observe the language.** Read public designs and record recurring constructs in independent notes. Distinguish syntax visible in the files from behaviour we have to infer.
2. **Write a small original test.** Reduce a feature to geometry we can check independently. For example, a circular chamfer can be checked by adding the volumes of a cylinder and two truncated cones.
3. **Implement the general rule in Rust.** Parse into a typed syntax tree, check dimensions and lower the design into a kernel-independent model. SpringRep builds the solid. Haecceity handles semantic AP242 data.
4. **Run the unchanged designs again.** Identify each file’s first failure, add support for the next common feature and raise the per-file minimum in CI once the result is verified.

One example of inference is the countersink on the jig. The design specifies the mouth and bore diameters. PartUp assumes a 90° included angle. We document the assumption and [test the volume removed](tests/m8.rs), so readers can see exactly what the compiler does.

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

These checks can catch geometry lost or changed during export. A mistaken interpretation of a Partdown feature can survive a perfect round trip. We use original tests with known answers to check those decisions. Public Partdown files and the matching STEP files published with them may inform compiler and conformance work. Record links, commit, access date and licence under the [public evidence policy](CLEAN_ROOM.md#public-evidence). Private test results and output from any compiler we run ourselves are excluded as language evidence.

For a stricter audit or a comparison with independently produced STEP files, see [Comparing STEP boundaries](docs/conformance.md). The tests allow different face splits and check both directions for surface deviations.

The [Springcraft STEP reader checks](docs/springrep.md#partup-file-results) passed **100/100** exports with a 600-second limit per call. At the default 120 seconds, 99 passed and the watch arm timed out. The [standard kernel benchmark](docs/springrep.md#local-baseline-on-23-december-2026) scores SpringRep separately.

## Development

The compiler and verifier are Rust. Python’s standard library orchestrates the public corpus run. From the repository root, run the same checks locally.

```sh
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked
cargo test --locked --no-default-features
cargo build --locked
cargo run --locked --manifest-path verify/Cargo.toml -- target/debug/partup
cargo build --release --locked --example probe
cargo build --release --locked --manifest-path verify/Cargo.toml
python3 tools/compatibility.py
```

Use `python3 tools/compatibility.py --offline DIR` with files numbered 0 through 99 for designs and 100 through 129 for dependencies, each in manifest order, plus 130 for the encoded STL to reuse a local copy. [CI](https://github.com/pzfreo/partup/actions/workflows/ci.yml) tracks each file separately, so a newly supported part cannot hide a regression in another. Changed inputs, unavailable sources, crashes and failed readbacks also fail the run.

CI checks the Rust library on `wasm32-unknown-unknown` with and without AP242. A browser API is not packaged yet.

For library use, start with [`parse`, `evaluate`, `export_step` and `export_ap242`](src/lib.rs). The [partup-ir crate](ir/src/lib.rs) holds the evaluated model and has no kernel dependencies.

### Contributing

A useful compatibility report includes a small original design, the command you ran and the geometry you expected. Please keep [the implementation independent](AGENTS.md) and distinguish observed syntax from proposed semantics.

PartUp is an independent project, unaffiliated with Anthropic. [Apache-2.0](LICENSE).

### Nested part files and limits

Imported solids and cutters may use sibling part files themselves.
Keep their dependencies together in the design directory.
See [file dependencies and resource limits](docs/compatibility.md#file-dependencies-and-resource-limits)
for history counting, helix turns and import bounds.

Placed sketches support single-direction drafted extrusions. Imported
cutters retain their subtractive action in patterns and mirrors. See
[patterned cutters and placed drafts](docs/compatibility.md#patterned-cutters-and-placed-drafts).

See [shell witnesses and parallel geometry](docs/compatibility.md#shell-witnesses-and-parallel-geometry)
for point-selected shell openings, conical wall thickness, disappearing
offset edges, ellipse parallels and fillets meeting at corners.
