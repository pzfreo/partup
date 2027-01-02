# PartUp releases

## 0.2.35

- Expanded independently evidenced Partdown 2 and 3 public-design coverage across scalar expressions, dimensions and units, indexed point lists, sibling bindings, scalar and point-valued formulas, assembly parameter references and placement collections. Added source-ordered scalar guards, calculated mass, sheet-stock procurement intent and contextual feature names.
- Added locally supported planar sketch projection, closed spline slab contours, periodic circular spline tubes, centered rectangular directed-start sweeps, nonparallel polygon lofts, smooth closed and sharp rectangular sew grids, convex inset collapse, diameter-disc sphere revolutions, and bounded local rounds and bevel terminations. Improved sampled material and cavity ownership, unioned overlapping filled text glyphs and added explicit text alignment and three precomposed accented letters.
- Added uniform sculpt limb diameters, direct zero-blend brush subtraction, single-axis sculpt group rotations, inline helical axes, explicit mirror lists, named-plane cuts, and planar side shell openings. Added indexed counterbore and repeated planar witness axes, combined drilling axis sets, occupied-side plain placed through-drills, and explicit frame spin steps and orthogonal orientations.
- Reconciled the 0.2.34 curved-gear and AP242 improvements with reviewed public-design evidence. Omitted Partdown 3 zero-cone spur profiles below the rack-undercut limit retain the evidenced chordal tooth construction. Other omitted Partdown 3 profiles use the inferred curved default. Both explicit gear modes and the Partdown 2 default retain their rules. Exact nominal-minus-pitch pilot diameters retain upstream standard thread parsing and metadata.
- Preserved precise cylindrical PMI targets across size, position and grouped bore declarations, including disconnected coaxial face fragments and separate pilot/counterbore associations. Composite planar datums and ordered positional datums retain their surviving face associations. Indexed and mirrored side appearance is retained in the IR and previews, with explicit warnings for omitted STEP appearance or unresolved manufacturing semantics.

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off. The public corpus effort expands the supported subset with original tests and linked evidence in PROVENANCE.md and docs/compatibility.md. Unsupported or unresolved geometry retains explicit diagnostics.

## 0.2.34

- Exported tapped-hole `hole(..., thread: ...)` internal threads as ISO 10303-242 `THREAD` entities (size, ISO 68-1 minor/pitch diameters, default `6H`/`2B` fit class, hand, qualifier, and `thread manufacturing` `pitch` + `through` / clamped blind `thread length`), expanded `hole(..., thread: ...)` across ISO 261/724/2306 metric coarse (`M1`–`M64`, preserving `M2`–`M12` pilots bit-for-bit), metric fine (`M<D>x<P>`), and Unified fractional (`<num>/<den>-<tpi>`) designations, exported declared `material` (+ density), `designation` (CAx-IF UDA + `PRODUCT.description`), and `mass` (`mass_measure`) into AP242 STEP while keeping plain parts without threads, metadata, or PMI byte-for-byte unchanged on AP214 and narrowing CLI STEP metadata omission warnings, supported signed `plus:`/`minus:` size bands below or above nominal plus `.near([...])` / `.sides.near([...])` / `.walls.near([...])` (with BFS journal disambiguation) and inferred `size(<extrusion>.end, ...)` thickness inside `size(...)`, and added experimental `tolerance <id> = thread(...)` external/internal thread callouts behind `--features experimental` ([#351](https://github.com/pzfreo/partup/issues/351), [#355](https://github.com/pzfreo/partup/pull/355)).
- Added $G^1$ circular-arc external involute gear profiles (`gear(..., arcs: true|false)`) with coaxial circular addendum/dedendum arcs and 4 inward-fitted $G^1$ circular flank arcs per side (eliminating the ~`0.0054 mm` flat-tip sagitta on module-1 gears and supporting `3..=128`-tooth pinions, 2D Booleans, and helical/bevel lofts), defaulting omitted `arcs:` to `true` in Partdown 3 while preserving Partdown 2 omitted-`arcs:` polygonal output bit-for-bit ([#51](https://github.com/pzfreo/partup/issues/51), [#353](https://github.com/pzfreo/partup/issues/353), [#354](https://github.com/pzfreo/partup/pull/354)).
- Hardened OpenCASCADE STEP round-trip preservation via `pzfreo/springrep@7df267f5` (always running local bowtie/strip boundary repairs under `preserve(true)`, bounding analytic-surface `PCURVE` uncertainty via `pcurve_face_cap`, and respecting coarse stated header uncertainties via `preserve_tolerance_cap`) and added a permanent `occt` (`OCP`) CI regression gate ([#349](https://github.com/pzfreo/partup/pull/349)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.33

- Preserved untouched imported STEP faces, 3D edge curves (including full unsplit B-spline/NURBS knot domains), 2D trimming `PCURVE`s (`Spline`, `Rational`, and `Affine` across freeform `Nurbs` and analytic/swept/revolved surfaces, normalizing $\pm 2\pi$-shifted `Sphere` latitude `PCURVE`s), and vertex coordinates verbatim across zero-edit re-saves and selective feature edits (`ReadOptions::default().preserve(true)` via `pzfreo/springrep@3a534722` / `pzfreo/springrep#2`, skipping post-Boolean periodic face partitioning on untouched periodic faces and separating boundary-to-surface tolerance offsets from interior surface sag during meshing), while prioritizing in-place parameter splitting (`0.0 mm` curve movement) before bounded local refitting, emitting located `BuildWarning`s naming any refitted STEP `#edge_id` and its movement in `mm` across `.part` builds (`IncrementalCache` checkpoint `0`), sibling `.part` imports, `.asm` assemblies (`Assembly::warnings()`), and `load_step`, and keeping explicit `partup heal` tight (`preserve: false`) ([#348](https://github.com/pzfreo/partup/pull/348)).
- Shaded declared `.part` colors, `.step` solid/face `STYLED_ITEM`/`OVERRIDING_STYLED_ITEM` colors, and `.asm` component colors in `render` by default (with darkened, saturation-boosted section caps), added `--color-by-solid` and repeatable `--cutout` (subtractive 3/4 quadrant and 7/8 octant wedge cutaways with verified internal re-entrant crease lines) across `render`, `build --render`, `diff --render`, `--watch`, `session`/`mcp`, and shell completions, enriched `topology.per_solid` with `name`, `volume_mm3`, and `bbox_min_mm`/`bbox_max_mm` plus opposite-normal air-cut hints, and scoped `partup audit` `min_wall` intra-solid while adding inter-solid proximity (`inter_solid_min_clearance_mm`, `touching_pairs`, `interfering_pairs`) and `--assembly` interpenetration checks ([#333](https://github.com/pzfreo/partup/issues/333), [#334](https://github.com/pzfreo/partup/issues/334), [#335](https://github.com/pzfreo/partup/issues/335), [#336](https://github.com/pzfreo/partup/issues/336), [#339](https://github.com/pzfreo/partup/pull/339)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.32

- Expanded Partdown 2 & 3 language, solid, PMI, and kinematic assembly coverage across public designs: added ISO 2306 `M2`/`M2.5` thread pilots, `in_place` and `%` `infill` print metadata, top-level part `warning "<text>"` diagnostics, `font: sans` lettering, inline placed `hole(place(...), ...)`, singular `.wall` in `edges(...)` and plural `.walls` in `size(...)`/`position(...)`, volume units (`mm3`/`cm3`/`mL`/`L`, `: volume`) and 3D cavity-draining `check capacity(<face>) >= <volume>`, AP242 `flatness(<cap>, within:)` and `size(<cyl>, plus:, minus:)` PMI, subtractive `C⁶` NURBS helical `thread(...)` (`pitch:`, `from:`, `hand:`, `depth:`, `angle:`, `root:`, `turns:`, `starts:`) with `.side(...)`/`.wall(...)` face targets, exact isometric cylindrical `wrap:` on `extrude(...)` and `cut(..., depth:)`, assembly `fit = threaded(..., pitch:)` and `fit = pressed(..., by:)` with collision/audit fit exemptions and empty `check no_collisions(sweep: [])`, bounded Levenberg-Marquardt loop-closure solving (`close = revolute` and `close = pin_slot`), `joint = planar(...)` and `joint = pin_slot(...)` with bidirectional placement trees and trailing-unit ranges, qualified sub-assembly `<sub_asm>.<joint>` poses (enforcing child `check`s), declarative `physics` (`friction` and `spring` with 4D force/torque/stiffness units), `gear(..., shift:, cone:)` profile-shifted and straight-bevel lofted gears, and combined/rounded/stroked nonlinear spline paths and periodic spline regions ([#326](https://github.com/pzfreo/partup/issues/326), [#327](https://github.com/pzfreo/partup/issues/327), [#328](https://github.com/pzfreo/partup/issues/328), [#329](https://github.com/pzfreo/partup/issues/329), [#330](https://github.com/pzfreo/partup/issues/330), [#331](https://github.com/pzfreo/partup/issues/331), [#338](https://github.com/pzfreo/partup/pull/338)).
- Added direct binary and ASCII `.stl` input across `info`, `render` (`--watch`), `audit`, `inspect`, `diff`, `session`/`mcp` (`LoadedStl`, `load_stl`, `audit_stl`), and Bash/Zsh/Fish/PowerShell completions, backed by a unified header-disambiguated STL parser (`"solid "`-prefixed binary safe) and a configurable `5,000,000`-triangle default cap (`--max-triangles`, `PARTUP_MAX_STL_TRIANGLES`) ([#300](https://github.com/pzfreo/partup/issues/300), [#325](https://github.com/pzfreo/partup/pull/325)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.31

- Fixed non-watertight / null-triangulation STEP exports on edited B-spline solids by rebasing `springrep` onto `springcraft-ai/springrep@14a5cd5` (`pzfreo/springrep@05910738`, picking up merged upstream `#1137` full-range pcurve refitting, `#1139`, `#1141`, `#1146`/`#1150` thin-lens-below-cap edges, and `#1148` boss-foot fillets), integrating `PCurve::Rational` into 4-D homogeneous `trim_pcurve_spline` + `projected_coedge_uvs` refit fallback, adding an unanchored `fitted(...)` fallback in `step::write::pcurve`, fixing `sub_edge_gap` split-piece pcurve evaluation in `step::heal`, and adding fatal `step_roundtrip_volume_drift` (`> 0.1%`, `> 1e-6 mm³`) verification to `verify_brep_step_roundtrip` ([#310](https://github.com/pzfreo/partup/issues/310), [#324](https://github.com/pzfreo/partup/pull/324)).
- Fixed outer-shell vs void counting (`solid.outer` exterior shells vs `shells[solid.outer..]` interior void cavities via `outer_solid_count`) so edge/vertex-touching or disjoint exterior bodies report `solids: 2, voids: 0` instead of `solids: 1, voids: 1`, and updated `--verify` (`Compiled::verify_step_roundtrip`, `Assembly::verify_step_roundtrip`, `build --verify`, `--watch --verify`, and `session`/`mcp` `verify_step: true`) to audit the built B-rep alongside STEP read-back and fail with `step_topology_drift` if `(solids, voids)` changes across export/read-back ([#307](https://github.com/pzfreo/partup/issues/307), [#323](https://github.com/pzfreo/partup/pull/323)).
- Automated GitHub Releases on `v*` tag pushes in `.github/workflows/wheels.yml` using `tools/extract_changelog.py` (gating `publish-pypi` on valid `CHANGELOG.md` release notes across Linux, macOS, and Windows and attaching all built platform wheels and `sdist`) ([#308](https://github.com/pzfreo/partup/issues/308), [#323](https://github.com/pzfreo/partup/pull/323)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.30

- Added end-to-end assemblies and AI-authored mechanism workflows across Partdown 2 and 3: multi-pose activation (`--pose <NAME|all>` across `check`, `build`, `render`, `info`, `inspect`, `audit`, and `--watch`, plus dynamic `__complete-poses` completions), `kinematic_sweep` over bounded joint ranges and Partdown 3 `check no_collisions(sweep: [...])`, non-fatal component PMI pass-through and pairwise leaf-solid collision/clearance diagnostics with 3D `location_mm` and `overlap_bbox`, deterministic per-component colour-coded renders & `--clip` section caps plus `--explode <FACTOR>`, hierarchical AP214 STEP assembly export via `springrep::step::write_assembly_with` (`PRODUCT_DEFINITION`, `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, `COLOUR_RGB`, prototype deduplication, and right-handed `mirror` conjugation), contract-to-stub scaffolding (`partup new --stubs FILE.asm`, MCP `scaffold_stubs`) and COTS STEP frame wrappers (`partup new OUT.part --wrap COTS.step`), mechanical fit & gear-mesh `audit` (`zero_clearance_fit`, `moving_joint_interference`, `gear_disengaged`, `gear_bottomed_out`, `gear_tooth_clash`), geometric `fit = threaded(...)`, pose-aware density-weighted assembly `mass_g` & `center_of_mass_mm` roll-up, `partup docs mechanisms`, and bundled `examples/gear_stage.asm` & `examples/actuator.asm` mechanisms ([#311](https://github.com/pzfreo/partup/issues/311), [#312](https://github.com/pzfreo/partup/issues/312), [#313](https://github.com/pzfreo/partup/issues/313), [#314](https://github.com/pzfreo/partup/issues/314), [#315](https://github.com/pzfreo/partup/issues/315), [#316](https://github.com/pzfreo/partup/issues/316), [#318](https://github.com/pzfreo/partup/issues/318), [#321](https://github.com/pzfreo/partup/pull/321)).
- Sorted `partup inspect` cylindrical, conical (by trimmed frustum max radius across `[t0, t1]`, including apex-origin `CONICAL_SURFACE`s), and toroidal (by minor radius) lists largest-first while preserving `--near` distance precedence, and added `--min-radius MM`, `--min-area MM2`, and `--sense concave|convex` filters across CLI, `session`/`mcp`, and Bash/Zsh/Fish/PowerShell completions ([#309](https://github.com/pzfreo/partup/issues/309), [#319](https://github.com/pzfreo/partup/pull/319)).
- Fixed non-watertight STEP exports on split-seam closed spherical/revolved faces by updating `springrep` to `pzfreo/springrep@ca0cf98e` (`pzfreo/springrep#1`), rotating non-slit pole-omitted `EDGE_LOOP`s to start right after a degenerate pole edge and ordering `SEAM_CURVE` pcurves consistently forward-then-reversed ([#320](https://github.com/pzfreo/partup/pull/320)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.29

- Added direct binary and ASCII STL mesh export across the Rust library (`Compiled`, `Assembly`, `LoadedStep`, and zero-re-tessellation `Preview::export_stl`), `partup build` (auto-selected on `-o *.stl` or `--format stl`, single-pass dual STEP+STL export via `--stl PATH`, bounded `--mesh-tol 1e-5..=1e6` mm, `--ascii`, `--watch` parity, omitted-PMI/metadata warnings, and JSON `stl_output`/`stl_bytes`/`triangles`/`watertight` reporting), `partup session`/`partup mcp` `build_verify_render` (`output_stl`, `mesh_tol_mm`, `stl_ascii` with shared preview reuse and atomic rollback), and Bash/Zsh/Fish/PowerShell completions, backed by an exact `f32`-quantized directed half-edge manifold watertightness verifier; also fixed a `usize` underflow in `SessionEngine`'s `delta_genus` calculation ([#298](https://github.com/pzfreo/partup/issues/298), [#306](https://github.com/pzfreo/partup/pull/306)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.28

- Fixed under-covering 2D spline `PCURVE` emission on STEP export by updating `springrep` to `pzfreo/springrep@bd605822`: `step::write::trim_pcurve_spline` now returns `None` when a stored `PCurve::Spline` or `PCurve::Rational`'s knot domain `[a, b]` fails to cover `edge.range` within `1e-7 * (b - a).abs().max(1.0)`, eliminating the remaining OCCT open mesh edges on complex BSpline STEP passthroughs, and added clean-room STEP round-trip regression tests covering `#302` and `#290` ([#290](https://github.com/pzfreo/partup/issues/290), [#304](https://github.com/pzfreo/partup/pull/304), [#305](https://github.com/pzfreo/partup/pull/305)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.27

- Fixed the `v0.2.26` tolerant STEP import and zero-edit round-trip regression by updating `springrep` to `pzfreo/springrep@29df2e29`: restored multi-round tolerant micro-edge collapse, vertex/pole snapping, degenerate strip collapse (with face name and `turned` bound remapping via `Tolerated::face_origin`), planar tangent cusp repair, crossed face-tip zipping, and single-loop inverted `same_sense` repair alongside upstream `#1109`/`#1110`/`#1115`, preserved midpoint-aligned shifted pcurves on tolerant periodic NURBS `face_form::kept` fallbacks, unified variant/remapped `pcurve_gaps` filtering against edge tolerance `t`, and recognized tolerant closed B-spline rings in `no_length` ([#302](https://github.com/pzfreo/partup/issues/302), [#303](https://github.com/pzfreo/partup/pull/303)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.26

- Added uniform `--compact` across all `--json`-capable subcommands, uniform `--flag=value` (and `-o=PATH`) parsing, `edit` docs topic and topic aliases (`delete`/`move`/`offset`, `mirror`, `sweeps`, etc.), bounded compact JSON output with `--limit N` and AABB-aware `--near` sorting on `inspect`/`survey`/`diff` (plus session/MCP `inspect` & `diff`), single-pass multi-view `--out VIEW:PATH` (including `lineart`) and `--info`/`--audit` on `render`/`build`/`inspect`, and synced `springrep` to `pzfreo/springrep@b4a774c1` atop upstream `springcraft-ai/springrep@main` ([#293](https://github.com/pzfreo/partup/issues/293), [#295](https://github.com/pzfreo/partup/issues/295), [#297](https://github.com/pzfreo/partup/issues/297), [#299](https://github.com/pzfreo/partup/pull/299)).
- Preserved rational 2D `PCURVE`s across `INTERSECTION_CURVE`, `TRIMMED_CURVE`, multi-item `DEFINITIONAL_REPRESENTATION`, and analytic/swept/revolved surfaces, and stabilized tolerant NURBS STEP round-trips with smooth corner UV anchoring and trimmed-UV movement bounds ([#290](https://github.com/pzfreo/partup/issues/290), [#291](https://github.com/pzfreo/partup/pull/291)).
- Added Chrome WebMCP Origin Trial token and late-host reconnect support in the browser playground ([#289](https://github.com/pzfreo/partup/pull/289)) and refreshed `README.md` with local-first human & AI CAD positioning and MCP setup ([#288](https://github.com/pzfreo/partup/pull/288)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.25

- Added zero-dependency CLI shell completions (`partup completions <bash|zsh|fish|powershell>`) with dynamic `--set <TAB>` parameter name completion (`partup __complete-params`), live incremental `-w`/`--watch` rebuild mode on `check`, `build`, and `render` (transitive local import watching, persistent `IncrementalCache`, initial `--force` and declared-`check` enforcement, and `--json --watch` NDJSON streaming), `partup new FILE [--v3 | --from EXAMPLE] [--force]` project scaffolding, grouped `--help`, TTY-aware styling (`IsTerminal`/`NO_COLOR`/`CLICOLOR_FORCE`), rustc-style line-gutter + caret source snippets on located errors, and Damerau-Levenshtein typo suggestions ([#287](https://github.com/pzfreo/partup/pull/287)).
- Expanded the browser playground default Drilling jig with live `depth` and `holed` parameter sliders, updated `README.md` and `docs/guide/index.md` with interactive playground links and PyPI getting-started instructions, and added CI path filters to skip Rust/wheel builds on docs-only PRs ([#285](https://github.com/pzfreo/partup/pull/285)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.24

- Preserved 3D and 2D `RATIONAL_B_SPLINE_CURVE` entities, `PCURVE` / `SURFACE_CURVE` trims on tolerant edges, and curved `B_SPLINE_SURFACE_WITH_KNOTS` shell geometry across STEP round-trips via `springrep@9d8041db` (`PCurve::Rational`, interior 9×9 NURBS healing movement guard, true-foot tolerant pcurve fitting with wrong-sheet guard), guarded `partition::partition` against splitting tolerant solids, and skipped geometry-only partitioning on zero-edit STEP passthroughs while keeping sibling `.part` wrapper partitioning intact ([#282](https://github.com/pzfreo/partup/issues/282), [#286](https://github.com/pzfreo/partup/pull/286)).
- Eliminated direct face `offset(...)` hangs on high-face-count imported STEP solids by preserving untouched vertex/edge tolerances, pcurves, and `FaceMemo`s, validating only modified faces and AABB-overlapping pairs (`check_modified_to_first_in`), replacing `O(F²)`/`O(E²)` `through` scans with local `dirty` tracking and bounded collapse rounds, and wrapping `offset_faces` in a `12s` wall-clock deadline (`PARTUP_OFFSET_TIMEOUT_MS`, `wasm32`-clean) returning an explicit `E_MODEL` diagnostic suggesting `extrude(...)` or `cut(...)` on timeout ([#283](https://github.com/pzfreo/partup/issues/283), [#286](https://github.com/pzfreo/partup/pull/286)).
- Fixed bounded NURBS/ruled face merging on cut and unioned multi-section lofts (`#278`), matched published STEP geometry for smooth multi-section cornered lofts, Partdown 2 path splines, flat-capped mitered strokes, and polygonal external spur gears (`#279`), added the WebAssembly browser playground with WebGL2 3D viewport, STEP export, WebMCP tools, and GitHub Pages hosting (`#281`), and configured automated cross-platform `manylinux`/macOS/Windows wheel + `sdist` PyPI publishing via Trusted Publishing (`#284`) ([#278](https://github.com/pzfreo/partup/pull/278), [#279](https://github.com/pzfreo/partup/pull/279), [#281](https://github.com/pzfreo/partup/pull/281), [#284](https://github.com/pzfreo/partup/pull/284)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.23

- Added local sharp-straight `edges(near:)` continuation recovery (`1.0 mm` endpoint overrun guard separate from `10 * tol::LINEAR` line precision) with located warnings reporting source `line:col`, requested coordinates, finite miss distance, edge ID/endpoints, and suggested on-edge midpoint across `fillet`, `chamfer`, variable fillets, asymmetric chamfers, and seam/prism fallbacks while keeping finite hits first and refusing off-line, smooth-seam, distant, and ambiguous collinear picks ([#273](https://github.com/pzfreo/partup/issues/273), [#277](https://github.com/pzfreo/partup/pull/277)).
- Added exact, read-only point-to-edge and point-to-face distance queries over trimmed B-rep solids (`Compiled::exact_distance`, `LoadedStep::exact_distance`, `Assembly::exact_distance`, `partup inspect FILE --exact [--edges] [--faces] --near X,Y,Z --radius R [--json]`, and session/MCP `inspect` with `"exact": true`) respecting endpoints, outer loops, inner holes, curved/freeform trimmed faces, `status: "complete" | "indeterminate"`, `1e-9 mm` nearest-tie detection, and resolved usable addresses ([#274](https://github.com/pzfreo/partup/issues/274), [#277](https://github.com/pzfreo/partup/pull/277)).
- Added chunked spatial spline sweeps along interior `C²` knots, coplanar multi-fragment planar face resolution and outermost-wall parallel tie breaking, `edges(feature, horizontal)` plus overlapping-circle / pre-cut / spline cap-finish fallbacks, and ISO 2306 metric coarse thread pilots `M3`–`M12` ([#276](https://github.com/pzfreo/partup/pull/276)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.22

- Cut curved-junction rolling-ball NURBS `audit` (`21.7s -> 0.38s`) and `verify_step_roundtrip` (`22.6s -> 0.92s`) latency by gating `haecceity` STEP re-parse and gap projection lazily behind B-rep/mesh validity and `> 1e-3 mm` tolerance/healing checks, added closed-cycle and interior rolling-ball fallback bailouts (`8×–24×` faster failure bailout while preserving `RimOther::Extend` on rim-spill loops), and added `Segment::Ellipse` support to `along_path` polyline+bend sweeps ([#268](https://github.com/pzfreo/partup/issues/268), [#275](https://github.com/pzfreo/partup/pull/275)).
- Clarified Partdown 2 reference documentation (`drilling.md`, `examples.zip`) to scope `within:` masks strictly to `offset(feature.side(...), by: d, within: mask)` and separately document unmasked `offset(feature.near(point)|named, by: d)` with runnable example `face-offset.part` ([#270](https://github.com/pzfreo/partup/issues/270), [#272](https://github.com/pzfreo/partup/pull/272)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.21

- Added section sweeps along spatial splines (`sweep(section, along: spline([...]))`) with `C²` natural cubic interpolation, straight normal-span lowering to exact analytic `extrude` prisms, and collinear self-reversal rejection on both `sweep` and `tube` ([#264](https://github.com/pzfreo/partup/issues/264), [#265](https://github.com/pzfreo/partup/pull/265)).
- Added multi-agent assembly interface contracts (`partup inspect --contract`, `assembly_contract`), bounded LRU `ComponentCache`, cross-session revision pinning (`assembly_integrate`), local interface frame drift reporting, spatial-overlap collision detection, selective pairwise collision/clearance caching, and transitive `affected_components` ([#256](https://github.com/pzfreo/partup/issues/256), [#266](https://github.com/pzfreo/partup/pull/266)).
- Embedded a compact (< 2.5 KB) canonical Partdown 2/3 quick-reference in `partup mcp` `initialize.result.instructions`, added the dense `"cheatsheet"` topic and multi-topic batching to `docs` / `partup docs`, and added the pure-Rust `crop_image` MCP/session tool (`png`/`jpeg`/`webp`, `box_norm`/`box_px`/`quadrant`, adaptive `grid_overlay`, `scale`, atomic staged output, and inline PNG image blocks) ([#267](https://github.com/pzfreo/partup/issues/267), [#269](https://github.com/pzfreo/partup/issues/269), [#271](https://github.com/pzfreo/partup/pull/271)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.20

- Generalized sketch `spread` fields (`rect`, `circle`, `slot`, `polygon`) and added pure-Rust SVG 2D profile import (`import("logo.svg", ...)` with viewBox/unit conversion, transforms, compound path holes, cubic/quadratic Beziers, arcs, and security caps) ([#53](https://github.com/pzfreo/partup/issues/53), [#248](https://github.com/pzfreo/partup/pull/248)).
- Added nearest edge/face selector candidate hints on lookup errors, `partup inspect --edges`, `partup docs [TOPIC]`, physical mass estimates (`density_kg_m3`, `mass_g`, `mass_lb`), and `--compact` JSON output ([#243](https://github.com/pzfreo/partup/issues/243), [#245](https://github.com/pzfreo/partup/issues/245), [#249](https://github.com/pzfreo/partup/pull/249)).
- Added general `ellipse(...)` 2D Booleans, mixed `arc` + `spline` closed/open `path(...)` curves, and standard math functions plus variadic `min`/`max` in `formula(...)` ([#244](https://github.com/pzfreo/partup/issues/244), [#251](https://github.com/pzfreo/partup/pull/251)).
- Fixed `partup diff` symmetric-tie rigid alignment vs file-frame preference and alignment notes, and restored rejection of simultaneous overlapping fillets/chamfers exceeding half a shared width ([#250](https://github.com/pzfreo/partup/issues/250), [#252](https://github.com/pzfreo/partup/pull/252), [#253](https://github.com/pzfreo/partup/issues/253), [#254](https://github.com/pzfreo/partup/pull/254)).
- Extended `shell(...)` to multi-feature solids, curved-boundary planar witness faces, and two-end open / stacked lofts; added loft micro-sliver cleanup and curved-junction fillet bailouts ([#246](https://github.com/pzfreo/partup/issues/246), [#255](https://github.com/pzfreo/partup/pull/255)).
- Added an MCP-independent stateful `SessionEngine`, persistent `partup session` / `partup daemon` (`--socket` over private `0600` Unix sockets), and a native zero-dependency stdio MCP server (`partup mcp`) with incremental feature-prefix caching, immutable `result_id`/`last_good_id` revisions, `input_revision` stale-edit guards (`E_STALE`), dependency hashing, and atomic staged output commits ([#243](https://github.com/pzfreo/partup/issues/243), [#247](https://github.com/pzfreo/partup/issues/247), [#262](https://github.com/pzfreo/partup/pull/262)).
- Fixed inline indexed scalar finish sizes (`[a, b, ...][idx]`) in `fillet` and `chamfer`, switched spatial spline tubes (`tube(along: spline([...]), d: ...)`) to chord-length `C²` natural cubic B-spline interpolation (`S''(t_0) = S''(t_n) = 0`), and documented the closed circular rim variable-fillet boundary vs `--features experimental` `directEdit(fillet_variable, ...)` ([#259](https://github.com/pzfreo/partup/issues/259), [#260](https://github.com/pzfreo/partup/issues/260), [#261](https://github.com/pzfreo/partup/issues/261), [#263](https://github.com/pzfreo/partup/pull/263)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.19

- Added named 3D world-point lists in solid `repeat(body, at: points)`, curved tensor-product B-spline `skin(...)` and `cut(surface: ..., toward: ...)` on non-planar rectangular grids (clamped not-a-knot interpolation with averaged chord-length fallback, single-pass thickening, and watertight 6-face swept curved cutters), omitted `blend:` default (`0`) and flexible option ordering on `sculpt([...], ...)`, turned/placed/paired `slab(...)` options, and exact analytical 2D ellipse signed distance in `sculpt` ([#52](https://github.com/pzfreo/partup/issues/52), [#53](https://github.com/pzfreo/partup/issues/53), [#240](https://github.com/pzfreo/partup/pull/240)).
- Added fast conservative `step::hull_bbox` for internal tool sizing and broadphase culling, avoiding repeated nonlinear NURBS surface extrema searches while preserving exact `measure::bbox` for measurements, public IR, and geometric contact guards ([#241](https://github.com/pzfreo/partup/pull/241)).
- Added contributing profile side provenance (`body.side(profile.member)`) across joined and combined sketches (`+`, `-`, `&`, `round`, implicit unions, `outline()`, interior hole loops, blind and through cuts, and mirrored face-supported sketches) in finishing selectors such as `edges(body.side(rest.edge[1]), body.side(foot.top))`, while rejecting fully consumed sides, duplicated/patterned profile instances, multi-island collisions, and post-extrusion splits ([#32](https://github.com/pzfreo/partup/issues/32), [#242](https://github.com/pzfreo/partup/pull/242)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.18

- Added closed `shell(wall: ...)` support on full-turn line-and-arc revolutions (including tangent two-arc pointed-pole profiles), mixed `line`/`arc`/`spline` closed `path(...)` outlines preserving exact circular arcs and arc tangents, thickened open STEP surface imports `import("surface.step", thick: <len>[, side: inside|outside|both])` (`OPEN_SHELL` / `SHELL_BASED_SURFACE_MODEL`), exact power-of-two working-scale retry for grazing stroke unions, and sequential single-solid folding fallback for multi-solid spline-tube Booleans ([#211](https://github.com/pzfreo/partup/issues/211), [#219](https://github.com/pzfreo/partup/issues/219), [#227](https://github.com/pzfreo/partup/issues/227), [#228](https://github.com/pzfreo/partup/issues/228), [#229](https://github.com/pzfreo/partup/issues/229), [#237](https://github.com/pzfreo/partup/pull/237)).
- Aligned named-face sketch local coordinate frames (`bottom`, `left`, `back`) to right-handed outward-normal coordinates matching `hole(...)` across all six cardinal faces in Partdown 2 and Partdown 3, and added nonfatal located `file:line:col` build warnings when a sketch cut misses stock completely ([#235](https://github.com/pzfreo/partup/issues/235), [#236](https://github.com/pzfreo/partup/issues/236), [#238](https://github.com/pzfreo/partup/pull/238)).
- Added structural B-rep analyzers (`coaxial_stacks` / `--stacks`, `blend_chains` / `--blends`, `cavity_pairings` / `--cavities`) in `partup inspect` and `partup survey` (pure `springrep`, compatible with `wasm32` and `--no-default-features`), and added exact-geometry blend-option and vertex-connected sequential component fallbacks for `fillet(...)`/`chamfer(...)` on complex and imported STEP edge sets ([#208](https://github.com/pzfreo/partup/issues/208), [#239](https://github.com/pzfreo/partup/pull/239)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.17

- Added technical line-art (`--line-art`), dashed hidden lines (`--hidden-lines`), calibrated world-space orthographic grids and scale bars (`--grid`), exact locked pixel scaling (`--mm-per-px`), and shared-camera pixel-exact Z-buffer visual diff rendering (`partup diff A B --render PATH`) ([#208](https://github.com/pzfreo/partup/issues/208), [#232](https://github.com/pzfreo/partup/pull/232)).
- Added `modulus: N GPa` material conversion, explicit `mm`/`inch` units and `piece: "<label>"` metadata on `made by print(...)`, `ParameterType::Mass` (`: mass`, `g`/`kg` units, 3-axis dimensional math, v3 length/angle/mass literal inference, and bare lower-bound range unit inheritance), arbitrary argument ordering for `grid(...)` and `tube(along: helix(...))`, explicit `bend: 0` on two-point straight tubes, named helix axes (`x`/`y`/`z`/frame) and `hand: left|right`, and piecewise constant helix `pitch:`/`turns:` lists ([#212](https://github.com/pzfreo/partup/issues/212), [#213](https://github.com/pzfreo/partup/issues/213), [#214](https://github.com/pzfreo/partup/issues/214), [#215](https://github.com/pzfreo/partup/issues/215), [#221](https://github.com/pzfreo/partup/issues/221), [#222](https://github.com/pzfreo/partup/issues/222), [#223](https://github.com/pzfreo/partup/issues/223), [#230](https://github.com/pzfreo/partup/issues/230), [#233](https://github.com/pzfreo/partup/pull/233)).
- Added ISO 286 shaft size fits on cylindrical `sides` (`m6`, etc.) and compound-stock bore fits/positions (`H7`, `position`) with verified AP242 semantic PMI readback and surviving-face checks, unified world-`±Z` `top`/`bottom` face resolution across extrusion planes and revolution planar caps, added point-witness planar frames (`place(feature.near([x, y, z]), at: ...)`), uniform scalar `scale:` on imports, identity `origin:`/`scale:` acceptance on `.stl` imports, and `shell(open: rim.floor, wall: ...)` on trimming split and blind-cut floors ([#216](https://github.com/pzfreo/partup/issues/216), [#217](https://github.com/pzfreo/partup/issues/217), [#218](https://github.com/pzfreo/partup/issues/218), [#220](https://github.com/pzfreo/partup/issues/220), [#224](https://github.com/pzfreo/partup/issues/224), [#225](https://github.com/pzfreo/partup/issues/225), [#226](https://github.com/pzfreo/partup/issues/226), [#231](https://github.com/pzfreo/partup/issues/231), [#234](https://github.com/pzfreo/partup/pull/234)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.16

- Fixed `edges(near: [x, y, z])` to accept unambiguous rounded 3D witnesses within `1e-3 mm` (with `10×` disambiguation against ties and near-vertex points, rejecting points `> 1e-3 mm` cleanly) ([#201](https://github.com/pzfreo/partup/issues/201), [#207](https://github.com/pzfreo/partup/pull/207)).
- Unified lower-cap local coordinate negation across `Statement::Drill`, `circular_floors`, and `Placement::Face` so holes on transverse `xz`/`yz` start and reversed end caps orient consistently with `back`, `left`, `bottom`, and `floor` ([#202](https://github.com/pzfreo/partup/issues/202), [#207](https://github.com/pzfreo/partup/pull/207)).
- Added optional `countersink_angle: <angle>` (strictly in `(0, 180) deg`, defaulting to `90 deg`, requiring `countersink_d:`, mutually exclusive with counterbores) on `hole(...)` with exact cone depth and blind-depth validation ([#203](https://github.com/pzfreo/partup/issues/203), [#207](https://github.com/pzfreo/partup/pull/207)).
- Eliminated closing sliver line segments on `path(...)` ending with `arc(end, center: ...)` within `1e-7 mm` radius tolerance via perpendicular-bisector center projection and aligned implicit closing threshold ([#205](https://github.com/pzfreo/partup/issues/205), [#209](https://github.com/pzfreo/partup/pull/209)).
- Added compact C⁶ degree-`(7, 2)` rational NURBS helical sweeps (`helix::try_circle_helix`) for multi-turn single-circle profiles (~12× smaller STEP and control-point count on 128-turn coils, with coil self-intersection guards and cap frame parity) and per-compile `SiblingSolids` caching so imported `.part` solids are built once ([#206](https://github.com/pzfreo/partup/issues/206), [#209](https://github.com/pzfreo/partup/pull/209)).
- Fixed double-cover `Surface::Revolution` projection normal flips in `coaxial_congruent_boolean` via `Surface::project_near` with off-axis interior UV hints, and added coedge-UV `has_off_seam_revolution` guards across `boolean_result_inner`, `recover_revolution_boolean`, `coaxial_congruent_boolean`, and `try_difference_all` so coincident tilted spheroid unions/intersections export valid aligned seams ([#200](https://github.com/pzfreo/partup/issues/200), [#210](https://github.com/pzfreo/partup/pull/210)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.15

- Added analytic degree-`(5, 2)` rational NURBS rolling-ball fillets on extruded elliptic-wall-to-plane loops (boss foot, through-hole rim, boss top rim, blind pocket floor, simultaneous multi-loop and opposing-end blends, non-XY/placed frames, and periodic or seam-split walls) preserving analytic elliptic extrusion walls and enforcing strict wall-height, inward minimum-curvature-radius, and adaptive 2D clearance checks ([#198](https://github.com/pzfreo/partup/issues/198), [#204](https://github.com/pzfreo/partup/pull/204)).
- Preserved empty sibling solids across `Loader::geometry` and `step::imported` so parent additive `import(...)` and subtractive `cut(import: ...)` operations (including scaled, posed, nested, patterned, and mirrored siblings) retain parent stock, while standalone builds, assembly components, and parent-terminal empty intersections fail explicitly in the offending file ([#199](https://github.com/pzfreo/partup/issues/199), [#204](https://github.com/pzfreo/partup/pull/204)).
- Resolved congruent coaxial full-turn axisymmetric revolution Booleans analytically without coincident-seam SSI corruption (preserving merged face names across union and intersection in either operand order) and added non-coincident seam-rotation recovery with validity and volume guards for failed or invalid revolution Booleans ([#200](https://github.com/pzfreo/partup/issues/200), [#204](https://github.com/pzfreo/partup/pull/204)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.14

- Gated non-standard PartUp extensions — explicit binary Booleans (`union(a, b)`, `difference(a, b)`, `intersection(a, b)`, `R076`) and `*` between sketch shapes (`R054`; standard Partdown uses `&`) — behind `--features experimental` in both parser and backend IR execution, rejecting them with `ErrorKind::FeatureDisabled` in default builds ([#196](https://github.com/pzfreo/partup/pull/196)).
- Supported additive sibling `import("b.part")`, `import(alias)`, and `import("b.step")` (with optional `origin:` / `scale:`) on non-empty stock, extended `cavity::write` to `cut(import: ...)`, `reseamed_drill` to standard tube and imported-tube cuts, and `reseamed_cylinder_union` to single-cylinder imported parts, and refreshed the Partdown 2 reference guide (`123` examples) ([#193](https://github.com/pzfreo/partup/issues/193), [#196](https://github.com/pzfreo/partup/pull/196)).
- Aligned sibling `cut(import: ...)` with regularized Boolean semantics so subtracting a disjoint or face-touching imported tool leaves stock unchanged, while terminal empty `cut(import: ..., outside: true)` intersections report `boolean removed all material` ([#194](https://github.com/pzfreo/partup/issues/194), [#196](https://github.com/pzfreo/partup/pull/196)).
- Raised the flat sibling dependency read budget from `64` to `1,024` (matching `HISTORY_LIMIT`) while preserving the `16`-level nesting depth guard with distinct diagnostics, and batched consecutive pairwise-apart imported cuts (`cut(import: ...)`) with an `O(N)` fallback watermark ([#195](https://github.com/pzfreo/partup/issues/195), [#197](https://github.com/pzfreo/partup/pull/197)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.13

- Added exact Euler-Poincaré topology reporting (`solids`, `shells`, `genus`, `voids`, `per_solid`) in `partup info`, `partup check`, `partup audit`, and direct-STEP `partup render` (additive JSON `"topology"` object + compact text summary), plus top-level `"hole_summary"` (`through_count`, `blind_count`, `unknown_count`, grouped diameters/axes) in `partup survey` ([#192](https://github.com/pzfreo/partup/pull/192)).
- Fixed false-positive `suspect_fillet` audit errors on valid smooth outer/inner-sheet rolling-ball corner fillets (`minor >= major` tori) by checking exact trimmed UV bounds via `springrep::measure::face_uv_bounds`, keeping genuine self-intersecting/pinched/defective torus patches as errors ([#192](https://github.com/pzfreo/partup/pull/192)).
- Added close-up framing (`--focus X,Y,Z --radius R`, `--box X0,Y0,Z0,X1,Y1,Z1`) and depth-tested B-rep feature-edge overlays (`--edges` / `--no-edges`, on by default for orthographic and `sheet` views; default `iso` unchanged) to `partup render` and `partup build --render` ([#192](https://github.com/pzfreo/partup/pull/192)).
- Improved sketch and parser diagnostics: `unequal arc radii` now reports computed `r_start`, `r_end`, `delta_mm`, and `radius:`/`through:` hints; `arc(..., via: ...)` hints to use `through:`; and `expected ")"` / `expected ","` errors include the enclosing construct name ([#192](https://github.com/pzfreo/partup/pull/192)).
- Updated the `springrep` patch revision to `881daa98` (planar tangent circle-circle cusp resolution on STEP write + near-pole vertex snapping on STEP read) ([#192](https://github.com/pzfreo/partup/pull/192)).
- Preserved exact analytic `Segment::Ellipse` profiles on standalone, rotated, unioned, notched, and clipped ellipses so extrusions emit closed periodic `Surface::Extrusion(Curve::Ellipse)` walls and `delete(...)` heals planar-trimmed elliptic cylinders cleanly, and documented/tested Partdown 3 outer-rim selectors on downward `xz` extrusions after blind pockets ([#180](https://github.com/pzfreo/partup/issues/180), [#190](https://github.com/pzfreo/partup/issues/190), [#191](https://github.com/pzfreo/partup/pull/191)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.12

- Added Partdown 2 and Partdown 3 direct face editing (`offset(<faces>, by: d)`, `move(<faces>, by: [dx, dy, dz])`, `delete(<faces>)`) with `<feature>.near([x, y, z])` and named face selectors, enforcing boundary-edge ambiguity checks (while allowing cylindrical/conical seam interiors), feature ownership checks, and solid-count integrity ([#189](https://github.com/pzfreo/partup/pull/189)).
- Added reusable `let <id> = edges(...) + ...` edge-set bindings (with expansion cap and cross-namespace binding checks), variable-radius fillets `fillet(edges(...), [r0, r1, ...], at: [p0, p1, ...])` with strict endpoint matching, full-round fillets `fillet(between: [f1, f2], full: f_mid)`, and Partdown 2/3 two-distance `chamfer(<edges>, [d1, d2], along: <face>)` and distance-angle `chamfer(<edges>, d, angle: <expr>, along: <face>)` ([#189](https://github.com/pzfreo/partup/pull/189)).
- Added Partdown 2 and Partdown 3 `draft(<faces>, angle: <expr>, from: <frame | xy(z)>)`, closed `shell(wall: <expr>)`, and `import(..., origin: [x, y, z] | place(...), scale: [sx, sy, sz])` affine placement/scaling on `.part`, alias, and `.step` imports with deterministic cache hashing and audit tracking ([#189](https://github.com/pzfreo/partup/pull/189)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.11

- Added smooth multi-section circular lofts (`C²` degree-`(2, 3)` rational not-a-knot B-spline walls with exact circular cross-sections, zero-twist parallel transport, planar caps, and station-interval waist/shell guards) and lowered coaxial two-section circular lofts to exact analytic cylinders and cones with constant-normal-thickness `shell` walls ([#114](https://github.com/pzfreo/partup/issues/114), [#188](https://github.com/pzfreo/partup/pull/188)).
- Added flat butt-capped, miter-joined multi-segment `stroke` polylines (preserving round caps for 2-point slots and arc strokes), tangent-join skipping in `round(...)`, Partdown 3 `skin(..., side: inside)` and `cut(skin: ..., thick: ..., side: inside)` on planar parallelogram grids, and explicit unsupported-PMI diagnostics for `size(..., plus:, minus:)` tolerances ([#188](https://github.com/pzfreo/partup/pull/188)).
- Localized multi-solid Booleans to touched solids, batched pairwise-apart drills, patterns, mirrors, and consecutive independent pure-Add/pure-Cut sweeps, and used `springrep::check::check_each` and cached soundness checks to eliminate redundant per-solid cloning in `src/step.rs` and `partup audit` ([#187](https://github.com/pzfreo/partup/pull/187)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off.

## 0.2.10

- Preserved clean non-overlapping closed shells across exterior-contact multi-solid STEP imports (`import("pair.step")`) and exported multi-wall enclosed tangent cylindrical cavities as `BREP_WITH_VOIDS` with strict cap-enclosure and volume/area conservation ([#113](https://github.com/pzfreo/partup/issues/113), [#186](https://github.com/pzfreo/partup/pull/186)).
- Recovered skew spline-prism Booleans (both overlapping prisms with disjoint cubic walls and transversely crossing cubic walls) across `union`, `difference` and `intersection` via exact bounded degree-`(deg, 1)` NURBS walls ([#174](https://github.com/pzfreo/partup/issues/174), [#178](https://github.com/pzfreo/partup/issues/178), [#185](https://github.com/pzfreo/partup/pull/185)).
- Added mitered pocket-rim fillets where two smooth convex C² cubic walls meet at sharp tips (blind and through pockets, single- and multi-span splines, arbitrary planes, with `IncrementalCache` scope isolation from toroidal corner smoothing) ([#171](https://github.com/pzfreo/partup/issues/171), [#184](https://github.com/pzfreo/partup/pull/184)).
- Recovered parallel-axis cubic-spline prism differences (including rejected transverse corners and dropped overlap bands) via exact 2D planar Booleans, and added distinct `gear(...)` diagnostics for boolean `arcs:` and `inside:` options ([#51](https://github.com/pzfreo/partup/issues/51), [#168](https://github.com/pzfreo/partup/issues/168), [#169](https://github.com/pzfreo/partup/issues/169), [#183](https://github.com/pzfreo/partup/pull/183)).
- Added Partdown 3 centripetal not-a-knot interpolation for unconstrained open path splines (`n >= 4`), exact C² multi-span cubic spline joining, shared cubic support recovery for split sweep walls, and explicit `offset mask misses the added|removed layer` diagnostics ([#170](https://github.com/pzfreo/partup/issues/170), [#172](https://github.com/pzfreo/partup/issues/172), [#173](https://github.com/pzfreo/partup/issues/173), [#175](https://github.com/pzfreo/partup/issues/175), [#176](https://github.com/pzfreo/partup/issues/176), [#182](https://github.com/pzfreo/partup/pull/182)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off. Rust library callers constructing `ir::PathRun` directly should review the new `centripetal` field.

## 0.2.9

- Added `partup heal <INPUT.step> -o <OUTPUT.step>` for opt-in geometric/topological STEP repair with displacement guardrails and post-export AP214 round-trip verification, plus `partup build --verify` and extended `partup audit` mesh/tessellation checks (`open_mesh_edges`, `non_manifold_mesh_edges`, `non_manifold_mesh_vertices`, `untriangulated_faces`, `fine_tessellation_failed` with 3D coordinates and `1e-5 mm` pinched-seam detection) ([#179](https://github.com/pzfreo/partup/pull/179), [#181](https://github.com/pzfreo/partup/pull/181)).
- Removed the hard-coded 16 MiB STEP/STL import cap (exposing optional `--max-import-bytes <N>`), propagated real `springrep` STEP import diagnostics on direct `.step` CLI inputs, and patched `springrep` to `2bf1498` for tolerant short-edge/micro-edge STEP healing ([#179](https://github.com/pzfreo/partup/pull/179), [#181](https://github.com/pzfreo/partup/pull/181)).
- Added `partup survey` and upgraded `partup diff` using `quiddity` `0.7.4` for feature/pattern recognition, ranked surface-deviation correspondence and AP242 semantic PMI diffing ([#162](https://github.com/pzfreo/partup/pull/162)).
- Added post-build geometric/DFM auditing (`partup audit`) and design-stated `check min_wall >= <length>` validation with structured `partup check` reporting ([#166](https://github.com/pzfreo/partup/pull/166)).
- Added caller-owned bounded `partup::IncrementalCache` / `BuildStats` for fast prefix reuse across iterative edits ([#156](https://github.com/pzfreo/partup/issues/156)) and `prepare_preview()` for immutable preview mesh reuse across camera/clip changes ([#155](https://github.com/pzfreo/partup/issues/155)).
- Added imported overlap cuts (`cut(import: ..., outside: true)`), single-section point-apex loft cuts (`cut(loft: ..., to: [x, y, z])`), 4-point centripetal open path splines, point-qualified directional hole witnesses, equal-section ruled loft exactness, separated skew spline prism Boolean recovery and Partdown 2/3 reference guide examples ([#141](https://github.com/pzfreo/partup/issues/141)–[#143](https://github.com/pzfreo/partup/issues/143), [#145](https://github.com/pzfreo/partup/issues/145), [#146](https://github.com/pzfreo/partup/issues/146), [#149](https://github.com/pzfreo/partup/issues/149), [#150](https://github.com/pzfreo/partup/issues/150), [#157](https://github.com/pzfreo/partup/issues/157), [#158](https://github.com/pzfreo/partup/issues/158), [#160](https://github.com/pzfreo/partup/issues/160), [#167](https://github.com/pzfreo/partup/issues/167)).

The default CLI includes AP242 and `survey` (`quiddity` `0.7.4`) and keeps experimental features off. Rust library callers should review the new `IncrementalCache`, `AuditReport`, `HealReport`, `SurveyReport` and `CompileOptions` APIs.

## 0.2.8

- Added closed `spline(plot(...))` periodic centripetal (α = 0.5) C² cubic loft and sweep sections (`Section::PeriodicSpline`) built as two simple-knot clamped cubic B-spline halves ([#137](https://github.com/pzfreo/partup/issues/137)).
- Preserved individually valid closed shells (including chained unions and single-shell follow-on cuts) on pure exterior line-contact `union(a, b)` operations instead of emitting retraced planar inner wires (progress on [#113](https://github.com/pzfreo/partup/issues/113)).
- Made circular hub fillets seam-invariant via `reseamed_cylinder_union` ([#135](https://github.com/pzfreo/partup/issues/135)) and preserved real kernel diagnostics when finish fallbacks reject an inapplicable pattern ([#126](https://github.com/pzfreo/partup/issues/126)).
- Accelerated ordinary and section-clipped preview renders and `partup info --slices` profiles with conservative triangle row bounds, cut-segment interval indexing and axial station range accumulation ([#152](https://github.com/pzfreo/partup/issues/152), [#153](https://github.com/pzfreo/partup/issues/153), [#154](https://github.com/pzfreo/partup/issues/154)).
- Fixed core IR, geometry, CLI atomic output, diagnostic span, watertight sculpt rasterization and tooling/verifier bugs ([#116](https://github.com/pzfreo/partup/issues/116)–[#123](https://github.com/pzfreo/partup/issues/123)).
- Replaced stringly-typed compiler errors with structured `partup::Error`, `ErrorKind` and `Location` ([#125](https://github.com/pzfreo/partup/issues/125)), enforced clean parser/eval/step module boundaries ([#127](https://github.com/pzfreo/partup/issues/127), [#130](https://github.com/pzfreo/partup/issues/130)) and tightened Rust library ergonomics ([#131](https://github.com/pzfreo/partup/issues/131)).

The default CLI includes AP242 and keeps experimental features off. Rust library callers should note the structured `partup::Error` return type, `#[non_exhaustive]` IR enums, removal of `Deref` on `Model`/`Env` and the new `Section::PeriodicSpline` variant.

## 0.2.7

- Added `partup inspect` (`--planes`, `--cylinders`, `--cones`, `--tori`, `--near X,Y,Z --radius R`) and `partup diff` for structured analytic B-rep inspection and geometric before/after verification across `.step`, `.part` and `.asm` inputs.
- Added direct `.step`/`.stp` support for `partup info`, `partup inspect`, `partup render` and `partup diff`, plus single-pass `partup build --render PATH` and bounding-box/centroid/face fields across `check`, `build` and `render` JSON output.
- Extended `partup render` with multi-view camera presets (`--view iso|iso-back|iso-bottom|front|back|right|left|top|bottom|sheet`), repeatable half-space section clips (`--clip [+-]x|y|z[=<mm>]`) with solid cut-cap shading, and coarse/per-face preview tessellation fallback with warnings.
- Extended `partup info` with `bbox_min_mm`, `bbox_max_mm` and optional `--slices AXIS[:COUNT]` cross-section area profiles.
- Propagated source line and column spans onto `E_MODEL` evaluation, import, assembly and kernel diagnostics (`line`/`column` in JSON and `file:line:col:` on stderr).
- Eliminated redundant B-rep rebuilds via `partup::Compiled` and intermediate support caching ([#124](https://github.com/pzfreo/partup/issues/124)), capped voxel memory on `wasm32`, and accelerated local and CI builds ([#128](https://github.com/pzfreo/partup/issues/128), [#129](https://github.com/pzfreo/partup/issues/129)).

The default CLI includes AP242 and keeps experimental features off. Rust clients constructing `ast::Part` or `ir::Measurements` records directly should review the new span and bounding-box fields.

## 0.2.6

- Check collisions and clearance in static assemblies, validate pin travel in straight slots and retain threaded fits and revolute motor references.
- Clip sketches to intact caps with `outline()`, select drilling fragments by point and add straight ribs at right-angle corners. Standalone spline profiles close with a straight chord.
- Compose translated sculpt groups with slab, ball and limb brushes. Group formulas now accept arguments. Retain planned materials and route colours separately.
- Fixed decimal sweep tangency, shell opening selection, empty intermediate Boolean results and several fillet and bevel terminations. Proven interior arc crossings now report invalid input.
- The Partdown 3 preview adds inch lengths, named cap draft about XY planes and normal offsets for supported planar skins.

The default CLI includes AP242 and keeps experimental features off. Multiple tangent cavity contacts can still prevent STEP export ([#113](https://github.com/pzfreo/partup/issues/113)). Rust clients constructing AST or IR records directly should review the new assembly, sculpt and drilling fields.

## 0.2.5

- Import a sibling STEP solid with `import("blank.step")` using the native reader. Shell wall exceptions and bounded face offsets support local edits. The [Switch tray](https://github.com/pzfreo/partup/blob/v0.2.5/docs/tray-reader.md) still exceeds the reader’s repair limit.
- Use JSON diagnostics with `check` and `build`, or create a PNG with `partup render`. **Existing outputs now require `--force`**. Update scripts that reuse output filenames.
- Corrected signed partial turns and cuts about local Y on rotated frames ([#95](https://github.com/pzfreo/partup/issues/95)), recessed bores, ellipse intersections, named side selections, split loft rims and bevel rounds. Recheck models that compensated for the old partial-turn direction.
- Added centred lettering with bundled bold and serif fonts, M4 and M5 pilots, planar grid cuts, mirrored sculpt groups and parameterized colour points. Compound fillets and mixed sculpt lists still have limits.
- The [Partdown 3 preview](https://pzfreo.github.io/partup/partdown-3/) accepts positional spline tubes. The default build includes AP242 and keeps experimental features disabled.

Rust callers constructing AST or IR values directly should review the new profile, colour and sculpt fields. The CLI remains the supported wheel interface.

## 0.2.4

- Added a [Partdown 3 preview](https://pzfreo.github.io/partup/partdown-3/). Each part and assembly reads its own version header. A literal millimetre default can supply a parameter’s type in version 3. Partdown 2 still requires explicit types. Use `partup info --json` to see the root file’s `partdown_version`.
- Fixed parameter overrides across imports and assemblies. PartUp rejects incompatible units, supports parameters declared after sketches and points inference errors at the offending default. Recheck designs that previously passed angles as lengths.
- Extended sketch helix sweeps beyond 100 turns within a geometry budget ([#72](https://github.com/pzfreo/partup/issues/72)). The separate wire coil limit remains 100 turns.
- Clarified why repeating the first sample cannot make a single open spline periodic ([#71](https://github.com/pzfreo/partup/issues/71)).

Partdown 3 support is partial. The default build includes AP242 and keeps experimental syntax disabled. Rust callers constructing `ast::Part` literals must supply the new `version` field.

## 0.2.3

- UpPart is now **PartUp**. Use the `partup` command, Python distribution and Rust crate. Update scripts that call `uppart`. The repository is now [pzfreo/partup](https://github.com/pzfreo/partup).
- Fill rectangular sketch fields with `repeat(..., at: spread(...))`, including staggered rows. Drill repeated circular pocket floors and anchor axis frames at their seats.
- Use quoted sibling filenames in `import("core.part")` and `cut(import: "numerals.part")`.
- Fixed shell selection, offset transitions, loft seams and rolling corner geometry (#64–70).
- Published a [Partdown 2 reference](https://pzfreo.github.io/partup/partdown-2/reference/) with 102 runnable examples and a printable guide.

The default build includes AP242 and keeps experimental syntax disabled. Spread currently requires an axis-aligned rectangle with uniform corners. Minimum wall checks remain unsupported.

## 0.2.2

- Fixed imported cutters in patterns and mirrors (#62). Earlier versions could silently leave holes missing or add material. Rebuild affected designs and check the resulting solids.
- Preserved the sketch frame for single-direction drafted extrusions, including reversed pulls (#63).
- Kept sibling file resolution and parameter overrides through nested solid imports and cutters (#46, #61).
- Fixed a seam-dependent first cut on a full revolution with a parabolic profile (#56).
- Clarified diagnostics for the existing limits of 100 helix turns and 1,024 history entries (#57, #60). Added regression coverage for spinning a named loft cut (#59).

The default build includes AP242 and keeps experimental syntax disabled.

## 0.2.1

- Fixed combined start and end chamfers on stepped parts and equal-setback chamfers across slope reversals.
- Kept independent sketch regions while excluding construction inputs (#58). Fixed named bores and axis frames on rounded stock (#33).
- Corrected default hex socket orientation (#31) and partial XZ turns about local Y (#36). Check any manual rotations or reversed angles used to compensate for earlier versions.
- Added decimal exponents, scalar `floor()` and escaped quotes in labels (#38, #40, #47).
- Extended profile support, tool patterns, placed sweeps, directional supports and static assemblies.

The default build includes AP242 and keeps experimental syntax disabled.

## 0.2.0

- AP242 output ([#2](https://github.com/pzfreo/partup/issues/2)). Named features and faces now receive stable UUIDv5 identifiers by default. Use `--no-uuids` for the previous output. Use `--uuid-namespace UUID` to distinguish unrelated designs with the same part name. Geometry-only output still defaults to AP214.
- Added elliptical openings and rectangular clips with exact rational curves, additive helical sweeps and inline spline point lists.
- Expanded edge selection for fillets, including near points, feature pairs and pocket rims.
- Fixed placed full-turn unions, face-contact unions with short flats and horn cuts.

The default build includes AP242 and keeps experimental syntax disabled.
