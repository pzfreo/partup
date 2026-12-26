# Comparing STEP boundaries

This test takes STEP files from two producers. It runs offline with Quiddity and Haecceity. The verifier crate has no dependency on PartUp. Keep external production and its credentials outside the compiler workspace. Only use exports you have permission to test. Do not commit the public inputs or third-party exports. For read-only inspection of public Partdown designs and publisher STEP files, follow the [public evidence policy](../CLEAN_ROOM.md#public-evidence). Missing licence metadata alone does not bar inspection. Check for restrictions before reading and keep external designs at their source.

## Session boundary

Follow the [clean-room policy](../CLEAN_ROOM.md). Compiler sessions may run local controls and audit PartUp outputs. For private comparisons, transfer only frozen verifier binaries, the standalone comparison scripts and candidate outputs into a separate validation environment. Keep private reference paths, reports and diagnostics there. Never stage them here. Publicly paired files may be studied directly under the [public evidence policy](../CLEAN_ROOM.md#public-evidence).

## Reproduce a run

From the repository root, build the probe and independent verifier. The controls also need the PartUp CLI with its default features.

```sh
cargo build --release --locked
cargo build --release --locked --example probe
cargo build --release --locked --manifest-path verify/Cargo.toml
python3 tools/conformance.py --controls target/release/partup
python3 tools/compatibility.py --keep-steps /tmp/partup-steps
python3 tools/conformance.py /tmp/partup-steps > audit.jsonl
```

Only in the separate validation workspace with frozen tools and the same relative tool paths, run

```sh
python3 tools/conformance.py /tmp/partup-steps /tmp/reference-steps > comparison.jsonl
```

Use a new directory for each production run. Both directories use 0.step through 99.step, in [manifest](../tools/designs.tsv) order. Use the pinned sources and dependencies, default parameters, declared poses, millimetres and the same world coordinates. Record the producer versions and settings alongside the results. The reported SHA-256 identifies the expected design source. The runner cannot authenticate how an external export was produced.

Each JSON line reports one input and its first failing check. Missing files, unreadable geometry and timeouts fail the run. For a single pair, run `verify/target/release/partup-verify --compare a.step b.step`. Use `--audit a.step` to check one file alone.

## What passes

1. Each input must contain solids, have no unresolved faces, pass the reader's topology and geometric validity checks and yield positive finite volumes and finite centroids.
2. Solids must pair one-to-one. The matching permits different orders and repeated components. Splitting or fusing solids changes the contract.
3. Each pair must agree in world bounding corners and centroid within 0.01 mm. Volume and area must agree within 0.01% of the larger magnitude plus 0.000001 in cubic or square millimetres.
4. Sample both boundaries at 0.005 mm deflection. For each sample require a witness within 0.01 mm on the opposite boundary. Try nearby samples first and then query candidate trimmed faces. Repeat in reverse. Face numbering and the number of faces can differ.

These are initial engineering thresholds. Finite samples can miss small discrepancies. Planar faces are sampled on their boundaries. The test establishes neither exact geometric equality nor manufacturing fitness. It does not compare history, PMI, materials or joint semantics. Faceted surfaces are held to the same thresholds, so approximation errors can register as differences.

The positive controls compare a drilled plate in AP214 and AP242 and a six-face box against its twelve-triangle equivalent. The negative control reflects the two holes onto the opposite diagonal. Volume, surface area, centroid, outside dimensions and hole diameters stay the same. The boundary check must catch the change.

## Initial PartUp audit

The [M10 compiler](https://github.com/pzfreo/partup/commit/07e8a6187ec5e691bbd82ce50ffbcb4c675b3d75) produced the following results at default parameters. Each design is counted independently, including solids appearing again in assemblies.

| Inputs | Passed audit | Solids | Faces |
|---|---:|---:|---:|
| Parts | 93/93 | 331 | 49,839 |
| Assemblies | 7/7 | 979 | 89,444 |
| Total | 100/100 | 1,310 | 139,283 |

The watch-arm snapshot has 5 solids and 65,476 faces. Its reconstructed rim and sampled limbs particularly warrant comparison with an external reference. No cross-compiler results are available yet.
