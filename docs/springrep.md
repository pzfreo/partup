# Springcraft B-rep conformance

The [upstream suite](https://github.com/springcraft-ai/brep-conformance/tree/a3d86dc4fd5d0bc3cbc825b92bcbac8c15006269) scores the **kernel**. UpPart uses SpringRep. The registered [SpringRep adapter](https://github.com/springcraft-ai/brep-conformance-springrep/tree/85cb562bb85ca872ea63cfc8dfcd6ce261533275) executes kernel operations directly. Compiling Partdown is outside the adapter contract.

## Reproduce both runs

Use the manual [GitHub workflow](../.github/workflows/springrep.yml) or the following commands on Linux. The workflow retains the two JSON reports even on failure. Use a fresh working directory for the outputs.

```sh
git clone https://github.com/springcraft-ai/brep-conformance upstream/suite
git -C upstream/suite checkout --detach a3d86dc4fd5d0bc3cbc825b92bcbac8c15006269
git clone https://github.com/springcraft-ai/brep-conformance-springrep upstream/adapter
git -C upstream/adapter checkout --detach 85cb562bb85ca872ea63cfc8dfcd6ce261533275
cargo +stable build --locked --release --manifest-path upstream/suite/Cargo.toml -p brep-conformance --bin brep-conformance
cargo +stable build --locked --release --manifest-path upstream/adapter/Cargo.toml
python3 upstream/suite/nist/fetch.py
suite=upstream/suite/target/release/brep-conformance
adapter=upstream/adapter/target/release/springrep-adapter
python3 tools/springrep_conformance.py --suite "$suite" --adapter "$adapter" \
  --nist upstream/suite/nist --out springrep-standard.json

cargo build --release --locked --example probe
cargo build --release --locked --manifest-path verify/Cargo.toml
python3 tools/compatibility.py --keep-steps target/exports
python3 tools/springrep_conformance.py --suite "$suite" --adapter "$adapter" \
  --steps target/exports --out uppart-read.json
```

### Standard run

Suite 3.1.1, default seed 1, 5,184 generated cases plus 33 NIST files. The gate requires the full case count and every outcome to pass. The upstream process can exit successfully on failed cases, so the wrapper inspects its report. This is a local benchmark using the adapter command. Only the upstream project can publish official scores.

### UpPart exports

A separate custom run uses the same file-driven test (`step/read-nist`) with 100 UpPart files **in place of** NIST data. The name comes from the upstream runner. Each file must pass Q1 (read) and Q2 (kernel checker). These clauses do not compare the result to any reference model. UpPart's [independent checks](conformance.md) still apply separately.

The adapter calls `springrep::step::read_part`. It attempts to fuse every body in a multi-solid file. This can be expensive and can expose near-coincident surfaces. The original assembly still contains distinct bodies. The union's volume can differ from their sum.

The runner expects exactly 0.step through 99.step in [design manifest](../tools/designs.tsv) order. Reports use zero-padded filenames. A second producer's STEP directory can be checked with the same command without running that producer here.

## Local baseline on 23 December 2026

The local build used the pinned suite and adapter Rust source, with the published brep-protocol 2.0.1 crate. Both source trees were staged outside UpPart. Local build manifests used the published protocol in place of the sibling path and omitted the adapter's development-only git dependency. The workflow uses the upstream lockfiles. No upstream test or adapter logic was changed.

The standard run with five workers passed 5,207 of 5,217 cases including 33/33 NIST files. Three checks failed and seven worker processes received SIGKILL. This environment had about 10 GB of RAM and other local geometry jobs running. The signal alone does not establish the cause. The following rerun used a single suite worker and the same default per-call limit. The columns report separate runs. A passing rerun does not replace the first outcome.

| Test family | First pass count | Rerun pass count |
|---|---:|---:|
| Scale, cone and cylinder | 10/11 | 10/11 |
| Scale, spheres | 3/5 | 4/5 |
| Spline prisms of degree one and two | 8/9 | 9/9 |
| Heavily twisted sweep | 2/8 | 2/8 |

The repeatable B0 failures are surface area discrepancies on `sweeps-twisted-f6b672962792792d` and `sweeps-twisted-e08ee35339a1d05b`. Both missed by about 0.001118 mm² against a 0.0003062 mm² allowance. Another sweep, `sweeps-twisted-a158abdd2ac83a75`, lost its worker on the first run and missed by 0.02873 mm² against a 0.001209 mm² allowance on the rerun. Five workers were killed on the rerun, during mesh and section area calls. The spline classification failure did not recur. None of these tests invokes UpPart.

To reproduce the four families alone, use the paths above and run

```sh
"$suite" --adapter "$adapter" --skip-nist --threads 1 --out focused.json \
  --family booleans/scale/microns-to-metres-cone-and-cylinder,booleans/scale/microns-to-metres-spheres,constructions/spline-prism-of-degree-one-and-two,constructions/sweep-heavily-twisted
```

## UpPart file results

The [per-file results](springrep-readback.tsv) include SHA-256 hashes of the STEP exports and elapsed case times from two complete local runs with [this compiler revision](https://github.com/pzfreo/uppart/commit/02e372bab6acf4cdf042fc74f41b182b8ba78a50). Both used one worker and identical files.

| Limit per call | Passed | Timeout | Total elapsed |
|---|---:|---:|---:|
| 120 s (upstream default) | 99/100 | Watch arm (63) | 245.6 s |
| 600 s | 100/100 | None | 262.6 s |

The watch arm took 151.4 s in the extended run. All 100 files passed both Q1 and Q2 with zero checker issues. Timings depend on available CPU and memory. For a separate slower run, append `--step-timeout 600` to the custom command and use a fresh report path. The workflow's timeout choice applies to the custom run only. Neither mode changes the 1e-7 mm kernel tolerance.

The orbital harbour (91) initially failed on union of the core and armour. The [numerical conventions](compatibility.md#numerical-conventions-for-assemblies) address rounded polygon rails and radial frames. The revised export contains 894 solids and passed both the independent readback and upstream Q1/Q2 checks. Omitting optional pcurves reduced the watch-arm snapshot from 116 MiB to 54 MiB while retaining its five solids and 65,476 faces.
