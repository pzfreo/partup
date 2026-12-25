# Public Partdown 2 audit · 25 December 2026

**Two orientation errors can survive successful export and volume checks.** The default hexagonal nut pocket is rotated by 30° in the rear glass plate. A positive quarter-turn on XZ about local y occupies the wrong half-space for the published outside corner. Prioritise these ahead of adding syntax that currently fails explicitly.

This review asks whether [PartUp at adfc2b4](https://github.com/pzfreo/uppart/tree/adfc2b46e11f44c875d9085e5f0c1171394edba7) preserves the intended part, its adjustable dimensions, checks and downstream references. It distinguishes published usage from proven geometry. A public example is evidence of what the author wrote. A matching export can distinguish particular readings at one parameter setting. Neither establishes a complete language specification.

## Scope and repeatability

The [design inventory](public-audit.tsv) records 5,405 paths across 50 public repositories and 72 revision identifiers. It combines language-sources.tsv, remaining-sources.tsv, dec24-designs.tsv, the December 25 design index in PROVENANCE.md and additional design files found at those revisions. It includes 3,211 distinct source byte sequences. Repeated paths across revisions and duplicate designs count separately only in the syntax inventory. It is a bounded sample. It excludes comparison repositories, other compiler implementations, private results and unrelated files. No designs were uploaded to modelling services.

- Reproduce from the publisher links. Verify SHA-256, restore the revision’s relative paths, and remove only a trailing `.txt` from design filenames. The inventory IDs are local to this audit. Preserve siblings at their own revision. Missing assets or code paths involving external imports can block later checks.
- On Linux x86-64 use `cargo build --release --locked` with default features. Use `partup::is_assembly` to route assemblies, then `partup::parse` on each part. The assembly marker records routing only. On each representative, run `target/release/partup build <design> -o <fresh-path>.step`. No experimental features. A second locked release build from an isolated copy gave the same part parser outcomes and the same 59 candidate build outcomes.
- The representative column identifies the first identical source. Only that row carries the broad build result. The same text can import different siblings across revisions. The separate STEP screen runs each candidate with its own siblings. A dash means unmeasured. The broad screen allowed 1.5 seconds per build, with five seconds for the last 15 paths. A timeout is inconclusive. The 59 candidates had 25 seconds each and 30 seconds on recheck.
- Open Cascade via OCP 7.8.1.1 read exports using STEPControl_Reader and checked for solids and BRepCheck validity. For the focused comparisons use BRepBndLib.AddOptimal without triangulation or shape tolerance, BRepGProp volume integration with epsilon 1e−9 and face geometry where needed. Reported values are rounded. No PartUp check or tolerance changed.

| Stage | Parts | Assemblies |
| --- | ---: | ---: |
| Indexed paths | 5,136 | 269 |
| Parsed as parts | 4,723 | — |
| Part syntax diagnostics | 413 | — |
| Unique source texts | 3,029 | 182 |
| Exported in broad screen | 2,161 | 22 |
| Stopped with diagnostics, including dependencies | 548 | 113 |
| Time limit | 320 | 47 |

All 2,183 completed exports in this screen contained solids and passed the reader's shape check. That check cannot establish positioning, dimensions, parameter dependencies, fit, metadata or the absence of unwanted internal solids. Of the 548 part diagnostics, 306 occurred in parsing. First diagnostics hide subsequent problems. An error or a missing asset is not automatically a compiler defect.

## Evidence from published STEP

The [STEP inventory](public-step-audit.tsv) records source and STEP hashes, labels for pairing quality and the measurements made. Candidate selection used a common revision, related directories and source filenames or product titles. Differently versioned products with similar filenames were excluded. The table includes 59 screened candidates plus the two design and STEP links from [#24](https://github.com/pzfreo/uppart/issues/24) and [#25](https://github.com/pzfreo/uppart/issues/25). Of the 61 rows, 39 part builds stopped with diagnostics, six assembly pairings remain unverified, two names matched different products, and 14 have measurements on both sides. The latter include repeated revisions. **Do not interpret 14 as a pass count.** Published measurements on unmatched candidates are descriptive only.

### Geometry that discriminates between readings

1. **Nut orientation** · [#31](https://github.com/pzfreo/uppart/issues/31). The [rear plate](https://github.com/YiannisBourkelis/autoptis/blob/e80df6249f36489d956e4a683973fff606d60412/hardware/case/source/rear_glass_plate.part.txt#L28-L31) and [published solid](https://github.com/YiannisBourkelis/autoptis/blob/e80df6249f36489d956e4a683973fff606d60412/hardware/case/step/rear_glass_plate.step) have the same name, 60 × 40 mm plate, 5.3 mm pin hole and 8.2 mm across-flats pocket. The six flat centres include (Y,Z) = (0, ±4.1) mm in the publisher’s file and (±4.1, 0) in PartUp. The [hood](https://github.com/YiannisBourkelis/autoptis/blob/e80df6249f36489d956e4a683973fff606d60412/hardware/case/source/hood.part.txt#L137-L140) and its [two pockets](https://github.com/YiannisBourkelis/autoptis/blob/e80df6249f36489d956e4a683973fff606d60412/hardware/case/step/hood.step) corroborate flats at Z = 68.4048 ± 4.1 mm. PartUp starts the vertices at π/n. A regular hexagon with a vertex along +u would put the flats at ±v. The rear plate volumes are 9,238.518899 and 9,238.565526 mm³ respectively. The small residual is a separate observation near the rounded ear faces. Rotating an isolated regular hexagon does not explain a volume difference. Test planes, centroids and physical seating. Do not generalise the phase to all polygons.
2. **Quarter-turn direction** · [#36](https://github.com/pzfreo/uppart/issues/36). The [outside corner](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/source/hip.part#L25-L33) places the floor at positive X and negative Y. Its [second sweep and slots](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/source/hip.part#L69-L80) and [STEP](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/step/outside-corner.step) place the curved wall there too. Published bounds are X −7..207, Y −207..0 and Z 0..81.2 mm. The source checks Y size ≤208. PartUp reports 333. A separate quadrant of radius 10 and height 4 has volume 100π either way. Its centroid Y should be −40/(3π) for the evidenced direction. The exported sector gives +40/(3π). Other axes and arbitrary placements need independent evidence.
3. **Units** · [#35](https://github.com/pzfreo/uppart/issues/35). The [ramp](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/source/ramp.part.txt#L8-L23) and [STEP](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/exports/step/ramp.step) give width 880, effective run 299, thickness 12, taper 60 and toe 3.5 mm. The sloped bottom cancels when integrating the section. The volume is 880 × (299 × 12 − 60 × (12 − 3.5)/2) = 2,933,040 mm³. PartUp rejects the dimension arithmetic. A separate triangle isolates the role of a literal rise versus a typed length.
4. **Named holes** · [#33](https://github.com/pzfreo/uppart/issues/33). The [bar foot](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/source/foot.part.txt#L13-L20) has four radius-5 corners and a centred drill at the world origin, offset from the footprint centre. The [STEP](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/exports/step/bar-foot.step) measures 100,253.844 mm³, agreeing with 30 × (90 × 38 − 25(4 − π) − π × 4.25²). A plain-rectangle requirement blocks this case.

### Useful controls and false positives

- The [rubber strip](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/source/strip.part.txt#L8-L15) defaults to 980 × 60. Its [assembly instance](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/source/platform.asm.txt#L42) requests 880 × 40. With `--set length=880 --set width=40`, the [publisher's export](https://github.com/matthewyongenwang-coder/fence-without-barriers/blob/f144b2e71330b144dd697f866331652602d22a59/cad/exports/step/ramp-rubber-strip.step) and PartUp agree at 351,690.973355 mm³, as does 10 × (880 × 40 − 36(4 − π)). Comparing defaults would have reported a spurious 236,000 mm³ error.
- The bar cover, floor key, connector, fit ring, foot pad, ramp support, side guide and knob show close agreement in the measured aggregate quantities. In the tray linked from [#25](https://github.com/pzfreo/uppart/issues/25), both solids are valid and the volumes differ by about 0.0000012 mm³. Aggregate agreement leaves local features unverified. The fascia and butter candidates name different products and supply no geometric expectation.
- Original reproductions for [#24](https://github.com/pzfreo/uppart/issues/24) and [#25](https://github.com/pzfreo/uppart/issues/25) now export one valid solid each. The first has a 21/3 mm toroidal root, the second two 45° cones. Independent volumes are 60,548.338429 and 4,266.171148 mm³. Both issues were closed after checking main. The full pedestal still stops at planned material. The original examples in [#20](https://github.com/pzfreo/uppart/issues/20), [#21](https://github.com/pzfreo/uppart/issues/21), [#22](https://github.com/pzfreo/uppart/issues/22), [#26](https://github.com/pzfreo/uppart/issues/26), [#27](https://github.com/pzfreo/uppart/issues/27) and [#30](https://github.com/pzfreo/uppart/issues/30) still fail. Those remain tracked separately.

## What this means for interchange

A design author needs a parameter change to propagate through expressions, patterns, features, named faces and assembly constraints. A solid at one setting cannot certify that chain. Keep syntax, evaluation, geometric construction and export diagnostics separate. Prioritise silent geometric changes first, then expressions and references that block entire design families. Test features against original analytic constructions. Treat text metrics, thread defaults, low-tooth-count gears, partial sweeps on unobserved axes and motion laws as unsettled where the evidence does not distinguish alternatives.

The STEP target records a solved configuration. Manufacturing alternatives, constraints and editable relationships need explicit retention in the design representation and an honest statement of what each exporter carries. For [#28](https://github.com/pzfreo/uppart/issues/28) and [#29](https://github.com/pzfreo/uppart/issues/29), test edits after export. A static body with a parameter list cannot demonstrate regeneration. The same principle applies to assembly snapshots and joint closure.

## Issue index

- [#31](https://github.com/pzfreo/uppart/issues/31) · Hexagon phase
- [#32](https://github.com/pzfreo/uppart/issues/32) · Named profile sides
- [#33](https://github.com/pzfreo/uppart/issues/33) · Named bore on a rounded rectangle
- [#34](https://github.com/pzfreo/uppart/issues/34) · Frames on coplanar fragments
- [#35](https://github.com/pzfreo/uppart/issues/35) · Slope and unit inference
- [#36](https://github.com/pzfreo/uppart/issues/36) · Direction of partial turns
- [#37](https://github.com/pzfreo/uppart/issues/37) · Indexed points and qualified values
- [#38](https://github.com/pzfreo/uppart/issues/38) · Scientific notation
- [#39](https://github.com/pzfreo/uppart/issues/39) · Pattern counts derived from lengths
- [#40](https://github.com/pzfreo/uppart/issues/40) · floor in expressions
- [#41](https://github.com/pzfreo/uppart/issues/41) · Scalloped rim chamfers
- [#42](https://github.com/pzfreo/uppart/issues/42) · Nested plots and surface cuts
- [#43](https://github.com/pzfreo/uppart/issues/43) · Text profiles
- [#44](https://github.com/pzfreo/uppart/issues/44) · Thread and fit declarations
- [#45](https://github.com/pzfreo/uppart/issues/45) · Pin-slot closures
- [#46](https://github.com/pzfreo/uppart/issues/46) · Nested imports
- [#47](https://github.com/pzfreo/uppart/issues/47) · Escaped quotes in labels
- [#48](https://github.com/pzfreo/uppart/issues/48) · Witness points after loft trimming
- [#49](https://github.com/pzfreo/uppart/issues/49) · Rolling fillet endpoints
- [#50](https://github.com/pzfreo/uppart/issues/50) · Wall thickness exceptions
- [#51](https://github.com/pzfreo/uppart/issues/51) · Gear arcs and low tooth counts
- [#52](https://github.com/pzfreo/uppart/issues/52) · Sculpt composition
- [#53](https://github.com/pzfreo/uppart/issues/53) · Remaining published forms
- [#54](https://github.com/pzfreo/uppart/issues/54) · Spline endpoint continuity
