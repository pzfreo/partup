# Language versions

`document_header` returns the file's language version and document kind before geometry evaluation. The CLI, part reader, assembly reader and sibling loaders use the same header grammar. An unsupported version fails at its token. The root language appears as a number in `partup info --json`. It does not identify the versions of dependencies.

The [Partdown 3 preview](guide/partdown-3/index.md) uses the shared operations below. It additionally lowers an untyped parameter with a literal millimetre or inch default (`inch` or `in`, both exactly 25.4 mm per inch) to a length binding, including bounds and overrides. In `param span = 0.4 in in 0.2..0.6 in`, the first `in` is a length unit and the second introduces the range. Existing explicit typed numeric defaults followed by a range retain their previous meaning. For an explicitly typed default, a viable legacy range starting with an earlier binding named `in` takes precedence. A scalar binding cannot be called as a function; a scalar function call needs its declared argument count. Untyped literal defaults use the unit interpretation when followed by a separate range keyword. Comments and whitespace between a following assignment identifier and its assignment punctuation retain the legacy grammar. Use an attached suffix (`0.4in`) or `inch` to resolve the overlap. An attached suffix always denotes a quantity and requires its own range keyword before bounds. An incomplete range may report its missing `..` separator at the next declaration. This is deliberately narrow. An untyped bare number could mean a count or ratio. PartUp refuses to guess. Version 2 still requires explicit types. Mixed-version imports and assemblies are a PartUp compatibility choice.

Source arguments keep their dimensions through sibling imports, imported tools and nested assembly instances. PartUp checks compatibility at the receiving declaration. Bare numeric overrides retain their contextual units. In a supported sibling, a parameter may follow a sketch and refer to preceding bindings. Reading declarations does not build the sibling solid. For a body that cannot be parsed, only the existing limited declaration scan is available.

Rust callers can read `ast::Part::version` and `Assembly::version`. Code constructing a `Part` using a struct literal must now provide its language version.

## AP242 semantic threads, part metadata, signed size limits, and `.near(...)` size targets (#351)

- **Expanded `hole(..., thread: ...)` designations**: Supports ISO 261 / ISO 724 / ISO 2306 metric coarse (`M1`–`M64`, preserving existing `M2`–`M12` tapping-drill pilot diameters and continuing to reject non-standard designations such as `M7`, `M99`, and bare `UNC`), metric fine (`M<D>x<P>`, `pilot = D - P`), and Unified fractional (`<num>/<den>-<tpi>` with optional `UNC`/`UNF`/`UN`, `pilot = major_mm - 25.4 / tpi`), plus optional fit class (`-6H`, `-7H`, `-2B`, ...) and hand (`LH`/`RH`) suffixes.
- **AP242 semantic thread & part metadata export**: Exporting AP242 (or auto-upgrading single-solid parts in `export_step` / `partup build` when `ap242` is enabled) writes:
  - Internal `haecceity::pmi::Thread` entities for surviving tapped-hole pilot cylinders (excluding counterbore walls, countersink cones, and bottom caps) with major/minor/pitch diameters, form, fit class (default `6H` metric / `2B` Unified), hand, qualifier, and `thread manufacturing` attributes (`pitch` plus `through` or `thread length`), verified via `haecceity::pmi::read`.
  - Declared `material` (name and optional density in `g/cm³` per CAx-IF Material Identification and Density §4.1–4.2), `designation` (CAx-IF user-defined attribute and `PRODUCT.description`), and declared `mass` (`mass_measure` in grams).
  - Plain files without threads, designation, material, declared mass, or PMI remain byte-for-byte unchanged on the default AP214 path. The CLI omission warning only fires for IR items still omitted from STEP (manufacturing routes, colour, named frames, etc.).
- **Signed `plus:` / `minus:` size deviations**: `size(..., plus:, minus:)` accepts tolerance bands wholly below or above nominal (for example `plus: -0.022 mm, minus: 0.162 mm` -> upper `-0.022 mm`, lower `-0.162 mm`) whenever `plus + minus > 0` and the physical lower size limit `nominal - minus > 0`.
- **`.near(...)` / `.sides.near(...)` / `.walls.near(...)` and inferred `.end` thickness in `size(...)`**: `size(...)` resolves cylindrical faces picked by `<feat>.near(<point>)` (including 3D point formulas) and `<feat>.(sides|walls|wall).near(<point>)` directly on the built B-rep solid. On linear additive extrusions, `size(<feat>.end, ...)` is **inferred** as extrusion thickness between the surviving opposing start and end planar caps (AP242 `SizeKind::Thickness`).
- **Experimental shaft/bore thread PMI (`--features experimental`)**: `tolerance <id> = thread(<cyl_target>, "<spec>" [, class: "<class>"] [, hand: right|left] [, length: <len>])` is a PartUp extension gated behind `--features experimental` (default class `6g` external metric / `2A` external Unified) that emits AP242 semantic `Thread` data onto external shafts or internal bores.

## Preserving untouched imported STEP geometry and forced-refit warnings

- **Untouched faces, edges, `PCURVE`s, and vertices**: Importing a `.step`/`.stp` solid via `import("file.step")` (as well as `partup::load_step`, `inspect`, `audit`, `render`, and `survey`) uses geometry-preserving tolerant STEP reading (`springrep::step::ReadOptions::default().preserve(true)`). Faces and edges untouched by downstream Partdown operations write back with their original surfaces, 3D edge curves, freeform `Surface::Nurbs` 2D trimming `PCURVE`s (`Spline`, `Rational`, and `Affine`), exact `PCurve::Rational` and `PCurve::Affine` trims on analytic/swept/revolved surfaces (projecting polynomial `PCurve::Spline` approximations onto analytic surfaces and bounding retained `PCURVE` 3D error by `pcurve_face_cap` so inaccurate 2D trims do not inflate file-wide STEP `UNCERTAINTY_MEASURE_WITH_UNIT`), and vertex coordinates rather than being silently tightened to `1e-7 mm`, and periodic faces on models containing STEP imports skip post-Boolean periodic face partitioning unless touched by an operation.
- **Local boundary defect repair, selective local refits, and located warnings**: `preserve(true)` always repairs pre-existing UV bowtie self-crossings (`zip_crossed_face_tips`) and zero-area two-edge needle strips (`collapse_degenerate_strip_faces`), and honours explicit coarse header uncertainties (`>= 1e-2 mm`, such as `0.01` or `0.02 mm`) while allowing up to `0.05 mm` when the header writes a nominal fine default (`< 1e-2 mm`). When an imported edge exceeds that bound or conflicts with an adjacent short edge or nearby same-shell vertex under local tolerances, the reader first attempts in-place parameter splitting (`0.0 mm` geometric drift) and refits only the conflicting edge when required for B-rep validity. Any edge moved or collapsed by more than `1e-7 mm` produces a located warning naming the feature, STEP `#edge_id`, transformed 3D endpoints, movement in `mm`, and reason (retained across incremental caches, sibling `.part` imports, and `.asm` assembly components).
- **Explicit `partup heal`**: `partup heal` continues to run tight surface/edge healing (`preserve: false`) when the user explicitly asks to repair and tighten a loose STEP file.

## December 31, 2026 public-repository syntax & diagnostics coverage (Epic #331: #326, #327, #328, #329, #330)

- **`M2` and `M2.5` thread pilot holes (`#326`)**: `hole(..., thread: "...")` supports ISO 2306 metric coarse tapping-drill pilot diameters `M2` (`1.6 mm`) and `M2.5` (`2.05 mm`) alongside `M3`–`M12`.
- **Manufacturing & part metadata (`#326`)**: `made by print(...)` accepts `in_place: true|false` (`ir::Process.in_place`) and an optional `%` suffix on `infill:` (`0..=100`). Top-level `warning "<text>"` declarations inside `part "..." { ... }` are preserved in `ir::Metadata.warnings` and surfaced through `Compiled::warnings()` (with source spans) across CLI `check`, `info`, `build`, `render`, `watch`, and `session`/`mcp`.
- **`font: sans` in `text(...)` (`#326`)**: Regular sans-serif ASCII outlines (`fonts/sans.json`, DejaVu Sans 2.37 via `tools/font_outlines.py`) are embedded alongside `bold` and `serif`.
- **Inline `hole(place(...), ...)` (`#326`)**: `hole(...)` accepts an inline `place(origin:, z: [, x:])` frame as its support plane (matching declared `frame` drilling along `-z`, with optional `depth:`, `countersink_d:`, `countersink_angle:`, `counterbore_d:`, and `counterbore_depth:`).
- **Cap-wall edge selection (`edges(bore.wall, body.bottom)`, `#326`)**: Face groups in `edges(...)` accept singular `.wall` alongside `.walls` and `.sides` in either argument order and with `+`-summed cap groups (`edges(bore.wall, ring.top + ring.bottom)`).
- **Volume units and `check capacity(<face>) >= <volume>` (`#326`)**: First-class volume units `mm3` (`1`), `cm3`/`mL` (`1000`), and `L` (`1_000_000` in canonical `mm³`), `ParameterType::Volume` (`: volume` and Partdown 3 unit inference), and exact dimensional algebra (`Length^3 == Volume`, `Volume / Area == Length`, `Volume / Volume == Ratio`). `check capacity(<face_target>) >= <volume>` resolves the planar rim face (including caps opened by `shell(open: ...)`) and integrates enclosed 3D-connected liquid capacity below the rim plane using Gauss-Legendre quadrature across horizontal-face slabs (subtracting internal bosses/fins, capping at spill openings, draining through bottom holes or open through-tubes to `0`, and excluding sealed internal voids).
- **AP242 PMI extensions (`flatness`, asymmetric `size(..., plus:, minus:)`, plural `.walls`, `#326`)**: `tolerance <id> = flatness(<planar_cap>, within: <len>)` emits AP242 `ToleranceKind::Flatness`; `tolerance <id> = size(<cyl>, plus: <len>, minus: <len>)` (non-negative `plus`/`minus`, `plus + minus > 0`) emits AP242 `DimTolerance::Deviations(Bounds::new(+plus, -minus))`; and `.walls` is accepted alongside `.wall` on single cylindrical bores (both `hole(...)` and circular `cut(...)`) in `position(...)` and `size(...)`.
- **Helical `thread(...)` groove cutting (`#329`)**: `id = thread(<target_face>, pitch: <len> [, from: <face_target>] [, hand: right|left] [, depth: <len>] [, angle: <angle>] [, root: <len>] [, turns: <ratio>] [, starts: <count>])` cuts a real helical B-rep thread groove into any cylindrical wall face (or coaxial seam-split cylindrical face set of one feature) selected via `.wall`, `.walls`, `.sides`, `.near([x, y, z])`, `.side(edge[k])`, `.side(<profile>.edge[k])`, `.wall(edge[k])`, or `.wall(<profile>.edge[k])` (supporting both extruded and revolved profiles). External shafts cut inward from major radius $R$ to $R - d$; internal bores cut outward from minor radius $R$ to $R + d$. When omitted, flank angle defaults to $60^\circ$, radial depth defaults to ISO 68-1 $5 P / (16 \tan(\alpha / 2))$ ($\approx 0.5413 P$ at $60^\circ$), and root flat defaults to $P / 8$ clamped below adjacent-turn overlap; open tips and chamfered mouths extend cleanly into air while shoulders, raised-band steps, and blind floors inset inside the cylindrical span (compact `C⁶` degree-`(7, 1)` NURBS helical solid guarded at `<= 128` total turn-starts).
- **Assembly `fit = threaded(..., pitch:)`, `fit = pressed(..., by:)`, and empty `check no_collisions(sweep: [])` (`#329`)**: `fit <id> = threaded(a, b [, pitch: <len>])` validates positive finite `pitch` against mating diameters on both nominal cylinders and real `thread(...)`-cut solids; `fit <id> = pressed(a, b [, by: <len>])` (supporting `copies: N`) verifies coaxial shaft/bore axial overlap and line-to-line or interference radial fit while rejecting loose clearance gaps and excessive interference. Verified coaxial `threaded` and `pressed` pairs are exempted from false radial-overlap failures in `check no_collisions()` and `Assembly::audit` moving-joint clearance warnings while third-party and cross-copy pairs remain checked. In Partdown 3, empty `check no_collisions(sweep: [])` sweeps all bounded movable driver joints (up to 8 simultaneous axes, with per-axis 1D sweep fallback above 8) or runs static `no_collisions()` when none exist. Partdown 2 accepts the empty list for assemblies using direct parts and only fixed joints, invoking the same static check. Nonempty lists, movable joints and active nested assemblies in the V2 empty-sweep form are diagnosed. See [publisher evidence](../PROVENANCE.md#partdown-2-fixed-assembly-empty-collision-sweep-2027-01-02).
- **Cylindrical `wrap:` on `extrude(...)` and `cut(...)` (`#327`)**: Both Partdown 2 and Partdown 3 accept `extrude(<sketch>, <height>, wrap: <target>)` and `cut(<sketch>, depth: <depth>, wrap: <target>)` across `<feat>.sides`, `<feat>.wall`, `<feat>.walls`, `<feat>.near([x, y, z])`, `<feat>.side(...)`, and `<feat>.wall(...)` (preserving legacy spherical wrap on `Surface::Sphere`). The sketch plane must be parallel to the cylinder axis (`|n_s · a| <= 1e-6`), anchored where the face's outward normal aligns with `n_s` (`r0 = +n_s` external, `r0 = -n_s` internal, `t0 = a × n_s`, `theta = s / R`), constructing watertight B-rep islands with analytic `Surface::Cylinder` caps, `Surface::Plane` meridian/annular walls, and radial ruled degree-`(3, 1)` `Surface::Nurbs` walls while rejecting self-referential targets, incompatible options, `depth >= R`, `>= 2πR` spans, and cross-island circumferential overlaps with `E_MODEL`.
- **Kinematic closures, `joint = planar` / `pin_slot`, sub-assembly `pose`, and `physics` (`#328`)**: Assemblies accept `close <id> = revolute(a, b [, same_way: bool])` and `close <id> = pin_slot(slot, pin [, same_way: bool])` (omitted `same_way` defaults to `false`), solving passive non-pinned `free: true` loop joints and unpinned `joint = pin_slot` slide DOFs per connected component via bounded projected Levenberg-Marquardt (`<= 64` iterations, `||r|| <= 1e-11`, origin gap `<= 1e-4 mm`, Z-axis alignment `<= 1e-7`, excluding passive loop DOFs from automatic `sweep_steps`). `joint <id> = planar(parent, child, ...)` models 3-DOF XY translation + Z rotation (`<id>`, `<id>.x`, `<id>.y` in `pose`/`sweep`) with trailing-unit range propagation (`mm`/`cm`/`m`/`deg`/`rad`); `joint <id> = pin_slot(slot, pin, ...)` and all joints traverse placement trees bidirectionally; parent `pose` declarations accept qualified `<sub_asm>.<joint>` paths (with strict `[idx]` bounds); and `physics <id> = friction(...) / spring(...)` parses physical units (`N`, `Nm`, `N/mm`, `N/m`, `Nm/deg`, `Nm/rad`) onto `Assembly::physics`.

## General ellipse 2D Booleans, mixed arc+spline paths, and formula math (#244)

- **General `ellipse(...)` 2D Booleans**: Exact analytic `ELLIPSE` STEP geometry is preserved for standalone ellipses and analytic pairs (`ellipse & rect`, `rect + ellipse`, `rect - ellipse`, strictly nested `ellipse - ellipse`, and `offset(ellipse)`). General combinations outside that narrow subset (such as `ellipse - rect`, `(ellipse & rect) + rect`, `(ellipse & rect) - (ellipse & rect)`, `ellipse - circle`, crossing `ellipse - ellipse`, `ellipse & polygon`, transformed `move`/`turn(ellipse)`, and `formula`-returned ellipses) lower cleanly to symmetric quadrant-adaptive exact-tangent `G¹` circular biarcs (`< 1e-5 mm` radial accuracy) inside the 2D region engine and support `extrude`, `revolve`, and polyline+bend `sweep(section, along: [...], bend: R)` (`#268`, which also supports exact analytic `Segment::Ellipse` sections on both `+normal` and `-normal` sketch planes).
- **Mixed `arc` + `spline`, nonlinear spline paths, and periodic `spline(...)` outlines (`#244`, `#330`)**: Standalone closed `path(...)` sketches mixing `line`, `arc`, and `spline` and standalone periodic `spline([[...]])` / `spline(plot(...))` outlines preserve exact `CIRCLE` and `B_SPLINE_CURVE` geometry for both `extrude` and `revolve`; transformed (`move`/`turn`/`mirror`/`spin`/`repeat`), 2D Boolean-combined (`+`/`-`/`&`), `offset(...)`, `round(...)`, and stroked `stroke(..., spline(...), width: w)` nonlinear or `smooth:`-constrained spline paths (including cyclic offset-loop closed mixed strokes) and non-standalone periodic `spline(...)` regions lower cleanly through `step::smooth::interpolate_runs` / `periodic_centripetal` with bounded adaptive knot-span flattening (`<= 5e-4 mm` chordal deflection), skipping smooth interior chord joints and periodic seams via sketch-unique run tags during `round(...)` while rejecting invalid open-end `smooth:` neighbours, repeated periodic endpoints, and self-intersecting outlines.
- **Standard math functions in `formula(...)`**: Known math built-ins (`sqrt`, `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `abs`, `min`, `max`, `floor`, `ceil`) parse directly as scalar functions inside `formula(...)`, 1-argument scalar `round(x)` is disambiguated from 2-argument profile `round(shape, r)`, and `min`/`max` accept two or more arguments. Unary `ceil(x)` returns the least integer greater than or equal to a scalar, with the same contextual bare-literal and dimensionless ratio rules as `floor(x)`. Partdown 3 publisher sources and the independently measured angular spacing establish positive ceiling. Negative and integral inputs follow its mathematical definition, and Partdown 2 support follows the existing shared scalar evaluator. Explicit physical dimensions and invalid arities produce located errors. See [evidence](../PROVENANCE.md#scalar-ceiling-2027-01-01).

## Partdown 3 metadata, parameter units, grid order, and helical tube arguments (#212, #213, #214, #215, #221, #222, #223, #230)

- **Material modulus in `GPa` (`#212`)**: `material ... (modulus: N GPa)` converts `N * 1000` to `modulus_mpa` (preserving `N × 10⁹ Pa`).
- **Print route `layer:` units and `piece:` labels (`#213`, `#214`)**: `made by print(...)` accepts an optional `mm` unit (and `inch` or `in` in Partdown 3, converted by `25.4`) on `layer:` while diagnosing unsupported units explicitly, and retains `piece: "<label>"` on `ir::Process`.
- **Partdown 3 `angle` and `mass` parameter inference (`#215`)**: Untyped Partdown 3 `param` declarations infer `ParameterType::Angle` from `deg`/`rad` literals and `ParameterType::Mass` from `g`/`kg` literals (canonical IR mass unit is grams, `1 kg = 1000 g`), and explicit `: mass` declarations are accepted with consistent dimensional range checking.
- **Named-argument ordering for `grid(...)` (`#230`)**: `grid(center:, count:, step:)` accepts its three required named arguments in any order.
- **Straight two-point `tube(..., bend: 0)` (`#221`)**: A two-point straight tube has no interior corner and treats explicit `bend: 0` identically to omitting `bend`; negative bends and `bend: 0` on multi-segment paths remain rejected.
- **Flexible `tube(along: helix(...))` arguments (`#222`, `#223`)**: `helix(...)` inside `tube(along: ...)` accepts `d:`, `pitch:`, `turns:`, optional `about:`, and optional `hand: left|right` in any order. `about:` accepts an explicit `place(...)` frame, a declared explicit `frame` name, or a principal axis shorthand (`x` -> `z=[1,0,0], x=[0,1,0]`; `y` -> `z=[0,1,0], x=[1,0,0]`; `z` -> `z=[0,0,1], x=[1,0,0]`). Piecewise constant `pitch: [p, ...]` and `turns: [t, ...]` lists reduce to exact total turns at constant pitch `p`; varying piecewise pitch is diagnosed explicitly as unsupported pending an evidenced interpolation rule.

## Closing path arcs and compact multi-turn helical sweeps (#205, #206)

- **Closing `path(...)` arcs (`#205`)**: When `arc(end, center: ...)` has a start/end radius mismatch within the accepted `1e-7 mm` tolerance (`0 < |r_start - r_end| <= 1e-7`), PartUp projects the center onto the chord's perpendicular bisector (when the center shift stays within `1e-6 mm`) so the arc hits its endpoint to machine precision, and avoids appending a degenerate closing line when the final step explicitly closes onto the start point within `1e-7 mm`.
- **Compact multi-turn circular helical sweeps and sibling `Brep` reuse (`#206`)**: Multi-turn (`turns >= 2`) circular helical sweeps construct three 120° degree-`(7, 2)` clamped simple-knot rational NURBS patches fitted via banded Greville collocation to `< tol::LINEAR * 0.1` (~12× fewer control points and ~12× smaller STEP exports on long coils), and per-compilation sibling `Brep` caching avoids rebuilding imported `.part` files twice during `compile_at`.

## Edge witnesses, transverse start-cap drilling, and countersink angles (#201, #202, #203)

- **`edges(near: [x, y, z])` precision and trimmed straight-edge continuation (`#201`, `#273`)**: Witness points rounded to 3–6 decimal places within `1e-3 mm` of a single physical edge resolve silently to that edge when no second edge lies within `10 × d + tol::LINEAR`. On a true finite miss (never overriding an ambiguous hit), PartUp checks eligible sharp manifold straight edges whose supporting line contains the witness within `10 × tol::LINEAR` (`1e-6 mm`) and whose nearer endpoint lies within the `1.0 mm` local overrun guard (`NEAR_EDGE_CONTINUATION_MAX_OVERRUN_MM`, an engineering guard separate from numerical precision); a unique match is recovered with a located warning reporting the requested coordinates, finite miss distance, edge ID/endpoints, and suggested on-edge midpoint, while off-line, distant, smooth-seam, or ambiguous continuations remain refused. Face selectors (`.near(...)`) remain separate and do not use edge continuation.
- **Exact trimmed-entity distance queries (`#274`)**: `partup inspect FILE --exact [--edges] [--faces] --near X,Y,Z --radius R --json` (also available via `Compiled::exact_distance`, `LoadedStep::exact_distance`, `Assembly::exact_distance`, and session/MCP `inspect` with `"exact": true`) computes read-only minimum Euclidean distances to bounded curves and trimmed faces (respecting endpoints, outer loops, and inner holes) with zero hidden snap or extension tolerance, returning `status: "complete"` or `"indeterminate"` with explicit reasons, all in-band hits, nearest-tie detection, and resolved usable addresses (`midpoint_mm` / `interior_point_mm`). Ordinary `partup inspect` behavior is unchanged.
- **Transverse start-cap drilling (`#202`)**: Lower-cap local coordinate negation in `hole(...)` follows the resolved support plane (`plane == Plane::Xy` negates local `v`, whereas `Plane::Xz` and `Plane::Yz` negate local `u`), so `hole(body.start, ...)` and reversed `hole(body.end, ...)` on `xz`/`yz` extrusions agree with `body.back` and `body.left`.
- **Optional `countersink_angle:` (`#203`)**: `hole(..., countersink_d: D, countersink_angle: A)` accepts any included angle strictly between `0 deg` and `180 deg` (defaulting to `90 deg` when omitted, with cone depth `(D - d) / (2 * tan(A / 2))`), requiring `countersink_d:` and validating blind hole depth against the cone depth.

## Elliptic-wall rolling-ball fillets, empty sibling solids, and coaxial revolution Booleans (#198, #199, #200)

- **Elliptic rolling-ball fillets (`#198`)**: When `springrep::blend::fillet_edges` rejects an eccentric extruded elliptic wall meeting a perpendicular planar face, PartUp constructs exact degree-`(5, 2)` rational NURBS rolling-ball patches (preserving exact circular cross-sections of radius $r$, analytic `SURFACE_OF_LINEAR_EXTRUSION(ELLIPSE)` walls, and planar caps) across boss feet, through-hole rims, boss top rims, blind pocket floors, simultaneous opposing ends, and non-XY/placed frames. Radii exceeding wall height, supporting-face clearance, adjacent features, or the inward minimum curvature radius $\min(a,b)^2 / \max(a,b)$ fail explicitly with `E_MODEL`.
- **Empty sibling imports (`#199`)**: When an imported sibling `.part` evaluates to an empty solid (for example via a disjoint `cut(import: ..., outside: true)`), the empty solid propagates to the parent operation so additive `import(...)` and subtractive `cut(import: ...)` retain parent stock, while a parent operation whose own result is terminal-empty fails in the parent file. Direct builds of an empty part and empty assembly components continue to fail explicitly.
- **Coaxial full-turn revolution Booleans (`#200`)**: Congruent coaxial full-turn solids of revolution (such as coincident oblate spheroids differing only in starting meridian frame) resolve analytically for union, intersection, and difference without coincident-seam SSI distortion; other revolution Booleans that fail or emit an invalid B-rep retry by rotating an axisymmetric operand's invariant seam.

## Direct face edits, variable/full-round fillets, angled chamfers, frame drafts, and scaled imports

Following the owner-approved `theironchef/cads-last-stand` (`adapters/threedbuilds.py`, commit `2c47b14d`, Apache-2.0) syntax evidence recorded in `PROVENANCE.md` (with geometric semantics derived independently and marked **inferred** where the adapter text does not settle them):

- **Direct face editing**: `offset(<face> [+ <face>...], by: <length>)`, `move(<face> [+ <face>...], by: [dx, dy, dz])`, and `delete(<face> [+ <face>...])` accept `+`-summed `<feature>.near([x, y, z])` or named cap references (`start`, `end`, `top`, `bottom`, etc.). `offset` shifts planar faces along their outward normal (and shifts curved faces along their outward solid normal), `move` rigidly translates faces and extends/trims neighbours, and `delete` removes faces and heals the solid by extending adjacent surfaces. The existing masked-side `offset(feat.side(...), by: d, within: mask)` form remains unchanged.
- **Edge-set `let` bindings, variable-radius fillets, and full-round fillets**: `let g = edges(...) + ...` binds reusable edge-set groups usable in `fillet` and `chamfer`. Inline indexed scalar sizes such as `[1, 2][style]` are also accepted in both `fillet` and `chamfer` (`#260`). `fillet(edges(...), [r0, r1], at: [p0, p1])` constructs linear-by-arc-length circular cross-sections square to an open edge whose endpoints match `[p0, p1]` (falling back to rolling-ball variable fillets if needed, or piecewise stations for interior points / `>= 3` stations). On a closed circular rim (`start == end`) with distinct stations, equal radii `[r, r]` succeed as a constant-radius torus while unequal radii report `unsupported: a piecewise fillet with varying radius on an arc`; Partdown 2/3 has no established standard syntax for a single-start-reference whole-chain linear radius law on a closed circular rim (`#259`), which is available only as the `--features experimental` extension `directEdit(fillet_variable, at: [edge_pt, start_pt], values: [r0, r1])` (where unequal end radii on a closed chain are refused as an inconsistent radius law). `fillet(between: [f1, f2], full: f_mid)` replaces `f_mid` with a full-round blend tangent to both flanking faces.
- **Spatial spline tubes (`#261`)**: `tube(along: spline([...]), d: ...)` (and `cut(along: spline([...]), d: ...)`, plus Partdown 3 positional `tube(spline([...]), d: ...)` — evidenced in Partdown 2, shared/inferred for Partdown 3) interpolates 3D centrelines with a chord-length-parameterized `C²` natural cubic B-spline (`S''(t_0) = S''(t_n) = 0`), preserving exact end-cap normal axes perpendicular to the natural cubic end tangents (distinct from planar 2D path splines in `#175`).
- **Two-distance and distance-angle chamfers**: Both Partdown 2 and Partdown 3 accept `chamfer(<edges>, [d1, d2], along: <face>)` and `chamfer(<edges>, d, angle: <angle>, along: <face>)` with `<feature>.near([x, y, z])` or named face references (measuring `d1`/`d` and `angle` from the `along:` face).
- **Frame-based drafts and closed shells**: Both Partdown 2 and Partdown 3 accept `draft(<face> [+ <face>...], angle: <angle>, from: <frame_or_xy_plane>)` (supporting explicit named `place(...)` frames and `.near(...)` faces) and wall-only closed `shell(wall: <length>)`.
- **Origin placement and scaling on `import(...)`**: Both `.part` (and `use`-aliased) and `.step`/`.stp` imports accept optional `origin: ([x, y, z] | place(...))` and `scale: [sx, sy, sz]` (positive dimensionless factors), applying $\mathbf{x}' = \operatorname{diag}(s_x, s_y, s_z)\,R(\mathbf{x} - \mathbf{p})$ via `springrep::edit::affine`.

## Smooth circular lofts and Partdown 3 sheet/shell profiles (#114)

- **Multi-section smooth lofts (`#114`, 2026-12-29)**: Both additive `loft([s0, s1, ...])` and subtractive `cut(loft: [...])` through three or more sections interpolate smoothly along the span. Circular multi-section lofts construct three 120° degree-`(2, p_v)` rational NURBS patches (`p_v = (n - 1).min(3)`, circumferential weights `[1, 0.5, 1]`, `C²` clamped not-a-knot cubic for `n >= 4`, quadratic Bézier for `n = 3`) with rotation-minimizing parallel transport. Multi-section polygonal and rounded-corner lofts (`n >= 3`) use normalized axial plane-offset parameterization on parallel planes (centroid chord length fallback for tilted planes), clamped not-a-knot degree-`min(n - 1, 3)` NURBS skinning (`n >= 5` built directly with exact degree-3 not-a-knot `v`-knots; `n = 3, 4` via `springrep::loft::loft_with`), direct segment-index (`j -> j`) correspondence across matched sections, and 3D surface-normal cavity offsetting when opened by `shell(...)`. Standalone literal `spline([[...]])` regions lower to closed periodic centripetal (`α = 0.5`) cubic splines matching `spline(plot(...))`.
- **Exact analytic two-section circular lofts and conical shells**: Coaxial circular lofts with equal or linearly varying radii lower directly to exact analytic `CYLINDRICAL_SURFACE` or `CONICAL_SURFACE` primitives with `start`/`end`/`side` names, and `shell(...)` offsets analytic conical lofts directly via `springrep::edit::shell` with constant normal wall thickness `wall` (radial separation `wall * sqrt(1 + slope^2)`).
- **Stroked profiles and tangent-skipping `round(...)`**: All `stroke(...)` forms (2-point lines, multi-point polylines, single arcs, and mixed line+arc chains, including self-crossing chains) produce flat butt-capped, miter-joined constant-width strips (`slot(...)` retains round-capped capsules). `round(profile, r)` skips already-tangent (`C¹` smooth) vertices such as smooth `circle + stroke` joins while filleting sharp corners.
- **Polygonal external spur and bevel gears (`#114`, `#330`)**: The polygonal mode of `gear(teeth, module:, backlash:, pressure_angle:, turn:, shift:, cone:, arcs: false)` generates a chordal tooth outline (`4` uniform involute-parameter chords per flank, straight tip and root chords, and radial relief below the base circle when `root < base`, giving `12` edges/tooth when `root < base` and `10` edges/tooth when `root >= base`) with default `backlash = 0.01 * module`, `shift = 0`, and `cone = 0 deg` when omitted. Optional dimensionless `shift:` applies standard ISO 53 profile shift ($r_a = r_p + (1 + x)m$, $r_f = r_p - (1.25 - x)m$, $s_p = \frac{\pi m}{2} + 2 x m \tan\alpha_0 - b$, enabling positive-shifted low-tooth pinions without undercut while rejecting pointed or degenerate teeth). Optional `cone:` in $[0^\circ, 90^\circ)$ applies an **inferred** Tredgold back-cone transverse projection ($r_a = r_p + (1 + x)m\cos\delta$, $r_f = r_p - (1.25 - x)m\cos\delta$, virtual tooth count $z / \cos\delta$, back-cone involute angle scaled by $1/\cos\delta$) so parallel planar sections loft 1:1 into straight bevel gears (`loft([big, small])`; source-only evidence, no publisher STEP). `shift:` and `cone:` parse in any keyword order alongside `#51` `inside:`/`arcs:` while preserving the unsupported internal gear diagnostic. Partdown 3 external spur polygons with omitted `arcs:` and zero cone also permit geometrically valid low-tooth profiles below the manufacturing rack undercut threshold. Explicit arc choices retain the upstream mode and validity rules. This follows exact publisher polygon evidence with shifted and unshifted low-tooth parts. The tooth count remains 3–128, backlash remains nonnegative, and invalid radii, pointed teeth, collapsed gaps and degenerate flanks remain errors. See the [independent publisher gear evidence](../PROVENANCE.md#partdown-3-conceptual-low-tooth-spur-polygons-2027-01-01).
- **Partdown 3 `skin` direction and plus/minus size tolerances**: In Partdown 3, `skin(..., thick: t, side: inside)` and `cut(skin: ..., thick: t, side: inside)` accept `side: inside` on planar parallelogram grids while explicitly rejecting unsupported `side:` values and warped non-planar grids. `tolerance <name> = size(<face>, plus: <expr>, minus: <expr>)` (or `minus:` then `plus:`) emits AP242 `DimTolerance::Deviations` on cylindrical bores and shafts (`#326`). Native sheet-metal `flange` syntax remains unsupported.

## Parallel-axis spline prism differences and gear option diagnostics (#168, #169, #51, #353)

- When subtracting two parallel-axis linear extrusions whose walls include cubic B-splines and whose 2D boundaries cross transversely (such as a `1e-6` rad relative rotation), PartUp recovers both failed 3D Booleans (#169) and silent overlap-band drops (#168) by solving `P_a \ P_b` and `P_a ∩ P_b` directly in the perpendicular plane, verifying exact 2D area and 3D volume conservation, and sewing the stepped walls and caps with preserved face names.
- External `gear(..., arcs: true|false)` is supported in both Partdown 2 and Partdown 3 (`#353`); internal `inside: true|false` remains explicitly rejected (`unsupported internal gear option`, or `unsupported internal gear arcs convention` when combined with `arcs: true, inside: true`, `#51`).

## Partdown 3 open path splines, C² multi-span joins and offset mask diagnostics (#173, #175, #176)

- In both Partdown 2 and Partdown 3, unconstrained open `spline(...)` path runs with four or more stations use centripetal (`α = 0.5`) not-a-knot cubic interpolation (`BSpline::interpolate_at`). Closed `spline(...)` regions (`spline(plot(...))` and literal `spline([[...]])`), spatial `tube(spline(...))` (natural cubic), and `smooth:`-constrained runs remain separate.
- Extending `#170`/`#172`, linear extrusions, placed extrusions and revolutions also join consecutive clamped cubic spline runs meeting with `C²` continuity within `tol::LINEAR` via exact cubic knot removal (`s = 3 -> 2 -> 1`, retaining a simple interior knot when third derivatives differ), preserving all merged curve aliases and never collapsing a closed all-spline loop below two edges.
- In the supported Partdown 2 subset, `offset(side, by: ..., within: mask)` always requires a `within:` mask whose projected volume intersects the proposed offset layer; when the mask misses or only touches the layer, PartUp reports `<name>: offset mask misses the added|removed layer`.

## Split cubic profiles (#170, #172)

For linear extrusions and revolutions, PartUp can join a pair of adjacent four-station splines with unconstrained endpoints when subdivision of one cubic reproduces both control polygons to roundoff. Both curve names identify the resulting wall. This allows a fillet or chamfer to cross a redundant join and keeps the full wall within the spline domain after union. Matching tangents alone do not qualify.

## Separated spline prisms (#167)

If a Boolean fails on skew spline prisms, PartUp checks for a separating plane parallel to both extrusion directions. It bounds the projections of both solids using vertices and all spline control points. With a proven gap beyond the linear tolerance, addition keeps both bodies, subtraction keeps the stock and intersection is empty. Touching or overlapping intervals leave the original diagnostic intact.

## Partdown 2 cut examples (#142, #143, #150)

The [single-section loft cut](guide/partdown-2/reference/sweeps.md#cut-from-one-section-to-a-point) uses a world-space apex. For [partial turns](guide/partdown-2/reference/features.md#keep-or-remove-a-major-sector), the angle is measured in the placed sketch frame. In both cases `outside:true` keeps the intersection. The [spun depth cut](guide/partdown-2/reference/features.md#spin-a-named-depth-cut) counts the original station and traverses the full depth, including gaps between walls.

## Partdown 2 profile examples (#157, #158)

The [four-station path](guide/partdown-2/reference/paths.md#four-stations-between-lines) uses the preceding endpoint and three supplied pairs. The [signed offsets](guide/partdown-2/reference/profiles.md#convex-arcs-and-inward-corners) illustrate surviving convex arcs and an inset at a sharp reentrant corner. These examples cover planar regions without vanishing edges. They do not establish rules for smoothing constraints or general solid offsets.

## Reusing preview meshes

Rust callers can prepare one preview per solid with `prepare_preview()` and change cameras or clipping planes on each render. Geometry changes require a fresh preview. Tessellation settings are fixed at preparation time. No mesh is stored globally or shared between CLI processes.

## Cross-section profiles

For `info --slices`, a triangle contributes only at stations strictly above its minimum and at or below its maximum along the chosen axis. This preserves the limit from the negative side at steps and coincident faces. Measurements still use the preview mesh and retain its approximation warnings.

## Preview rendering performance

Preview rendering uses conservative triangle row bounds and a bounded section index. These only skip candidates. Sample positions, depth tests, winding, clipping and tessellation settings remain unchanged.

## Partdown 2 subset

Experimental rules for PartUp. No claim of complete Partdown compatibility.

The [language audit](language-audit.md) distinguishes observed rules from assumptions, with [pinned designs](language-sources.tsv) and [searches by rule](language-search.tsv). The grammar below is a sketch. The audit covers additional accepted forms and records evidence for the specific readings. The [follow-up on explicit cut starts](cut-from.md) resolves R070 for ordinary depth cuts.

```ebnf
file   = "partdown" "2" "part" string "{" { param | binding | metadata | frame } (sketch | id "=" tube) { sketch | binding | param | solid | metadata | frame | sizecheck } [ hole ] { metadata | frame | datum | size | position } "}" EOF ;
param  = "param" id ":" ("length" | "angle" | "ratio" | "count") "=" expr [ "in" expr ".." expr ] [ string ] ;
binding = "let" id "=" (expr | "formula" "(" { id "," } "is" ":" (profile | expr) ")") ;
sketch = "sketch" id "on" (("xy" | "xz" | "yz") [ "(" expr ")" ] | id "." id | placement) "{" id "=" profile { id "=" profile } "}" ;
profile = primitive | id | id "(" [expr {"," expr}] ")" | transform | "(" profile ")" | profile ("+" | "-" | "&") profile ;
solid  = id "=" ( "extrude" "(" id "," expr options ")" | ("revolve" | "cut") "(" id options ")" | drill | spin | repeat | finish | tube | loft | mirror | shell | pathcut | helical | skin | import ) ;
drill = "hole" "(" (cap | id | ("xy" | "yz" | "xz") "(" expr ")") "," "at" ":" pattern "," "d" ":" expr { "," ("depth" | "countersink_d" | "countersink_angle" | "counterbore_d" | "counterbore_depth") ":" expr } ")" ;
spin = "spin" "(" id { "+" id } "," "count" ":" expr "," [ "step" ":" expr "," ] "about" ":" ("x" | "y" | "z") [ "," "step" ":" expr ] ")" ;
repeat = "repeat" "(" id { "+" id } "," "count" ":" expr "," "by" ":" triple ")" ;
sizecheck = "check" ( "size" "." ("x" | "y" | "z") "<=" expr | "min_wall" ">=" expr ) ;
placement = "place" "(" "origin" ":" triple "," "z" ":" triple [ "," "x" ":" triple ] ")" ;
finish = ("fillet" | "chamfer") "(" "edges" "(" selector ")" "," expr ")" ;
selector = cap | id "," "circular" | cap { "+" cap } "," id "." "sides" | id | "near" ":" triple | id "." "floor" "," id "." "walls" | (id "," id | id "." "sides" "," id "." "walls") [ "," ("convex" | "concave") ] ;
cap = id "." ("top" | "bottom" | "start" | "end" | "right" | "left" | "front" | "back") ;
tube = "tube" pathargs ;
pathcut = "cut" pathargs ;
pathargs = "(" "along" ":" (path | "spline" "(" path ")" | coil) "," "d" ":" expr { "," ("bend" | "wall") ":" expr } ")" ;
path = "[" triple { "," triple } "]" ;
coil = "helix" "(" "d" ":" expr "," "pitch" ":" expr "," "turns" ":" expr [ "," "about" ":" placement ] ")" ;
triple = "[" expr "," expr "," expr "]" ;
skin = "skin" "(" id "," "thick" ":" expr ")" ;
helical = ("cut" | "sweep") "(" id "," "along" ":" "helix" "(" "pitch" ":" expr "," "turns" ":" expr "," "about" ":" (id | placement) [ "," "hand" ":" ("left" | "right") ] ")" ")" ;
loft = "loft" "(" "[" id { "," id } "]" ")" ;
mirror = "mirror" "(" (id { "+" id } | "[" id { "," id } "]") "," "across" ":" ("xy" | "xz" | "yz") ")" ;
shell = "shell" "(" "open" ":" opening { "+" opening } "," "wall" ":" expr ")" ;
opening = cap | id "." "near" "(" "[" expr "," expr "," expr "]" ")" ;
options = { "," id ":" (expr | "true" | "false" | "[" expr "," expr "]") } ;
expr   = term { ("+" | "-") term } ;
term   = unary { ("*" | "/") unary } ;
unary  = "-" unary | number [ unit ] | id [ "(" expr { "," expr } ")" ] | "(" expr ")" | "[" expr { "," expr } "]" "[" expr "]" ;
```

Names use ASCII letters, digits and underscores and cannot start with a digit. Strings are double quoted and single line. Use `\"` for a literal quotation mark. Other escapes are rejected. Use decimal numbers with digits before and after any decimal point. An optional exponent consists of `e` or `E`, an optional sign and at least one digit. Values must be finite. Whitespace and // line comments separate tokens. Expression spans use zero-based UTF-8 byte offsets. Syntax errors use one-based line and column positions.

## Local semantics

- Resolve unique bindings in source order. A parameter default and its override must each satisfy the inclusive range computed with earlier overrides. Only parameters can be overridden.
- Arithmetic uses finite f64 values. A bare numeric expression can supply millimetres where a length is required. In multiplication or division with a dimensioned operand a bare number acts as a scalar. Track integer powers of length and angle and reject incompatible additions, dimensional mismatches and division by zero. Binary operations at equal precedence associate left.
- Dimensions are strictly positive. Ellipses, circles and rectangles default to the sketch origin. A bore must be strictly smaller than both rectangle dimensions. Its cutter extends 1 mm beyond both end faces. The extrusion must reference the declared sketch.
- The front end limits expression recursion and operator counts. Unrecognised constructs fail the entire input. The older parse_blank entry point accepts plain rectangular profiles only.

## M4 declarations and local conventions

See [the locator block](../examples/mount.part). The IR is an evaluated feature history. Its dimensions and frames use millimetres and its angles use degrees. Parameters keep the evaluated default, effective value, type, bounds and label. Missing bounds use an unbounded interval with `bounded = false`. Omitted labels default to the identifier. CLI overrides are numeric in the canonical units.

- Length literals accept `mm`, `cm`, `m` and angle literals accept `deg`, `rad`, with optional whitespace after a decimal number. The keyword `in` introduces a parameter range. Count parameters accept exact signed integers within ±(2^53 − 1). Ratio and count are dimensionless.
- Functions include `sin`, `cos`, `tan` (bare angles in degrees), `asin`, `acos`, `atan` (degrees out), `abs`, `floor` for dimensionless arguments (toward negative infinity), binary `min` and `max`, and `sqrt` for nonnegative quantities with even dimension powers. Inline numeric lists support zero-based integer selection. All entries must evaluate and have compatible dimensions. General vector arithmetic and scalar formula declarations are unsupported.
- Metadata accepts one `material "name"` with optional positive literal properties `density` in g/mm3 and `modulus` and `ultimate` in MPa, a part-wide `color "#RRGGBB"`, positive `mass` expression in g or kg, `bought` and `designation "text"`. Targeted colour declarations are retained as metadata (see M7).
- Use `planned material "Cork"` to retain future material intent separately from the current material. A route can supply its own plan, as in `or made by print, material "Resin", planned material "Nylon", color "#7766ff"`. PartUp retains explicit mass in grams. It does not calculate mass from either density.
- A primary route may be bought or made. Alternatives start with `or made by` or `or bought`. Steps are identifiers or quoted names joined by `then`. Options are `process` (string), `walls` (positive integer), `layer` (positive mm) and `infill` (0 to 100 percent). Routes can carry comma-prefixed material overrides, planned materials, colours and warning strings and a final `as` label. Routes describe intent only.
- Partdown 3 accepts `made bought` as a purchased component and `bought "note"` as a purchased component with a literal procurement note separate from its designation. A standalone `bought` following a primary `made by` route records acquisition of stock in addition to fabrication. It preserves the primary route and its options, unlike `or bought`, which declares an alternative. Procurement has no geometric effect. Part `check`, `build` and `info` JSON reports contain a `procurement` object with `bought`, `bought_stock`, `alternative_bought`, `note`, `designation` and route entries (including `primary`, ordered steps and route options). No publisher evidence establishes a normative AP242 representation; part and assembly compilation emit a located procurement omission warning. Only a primary fabrication route supplies the fallback part colour, including bought stock requiring fabrication. A purchased component with alternative fabrication does not inherit the alternative route colour. An explicit part colour takes precedence. The V2 syntax forms are unchanged. Reversed declaration order, a quoted stock-acquisition note, duplicate or conflicting procurement declarations and `or made bought` are unsupported. See the public Partdown 3 procurement entries in PROVENANCE.md.
- A translation-only explicit placement `place(origin: [x,y,z])` supplies world +Z and +X as its normal and local X. This inferred default keeps the existing explicit-placement semantics in parts and assemblies. An explicit X still requires an explicit Z, and option order and validation follow the existing grammar. See the translation-only evidence in `PROVENANCE.md`.
- Named frames resolve after geometry. Explicit `place(origin: [x,y,z], z: [a,b,c], x: [u,v,w])` normalises Z and projects X perpendicular to it. Omitted X uses global X or global Y near the X axis. Zero and parallel directions fail. Y is Z cross X. `place(body.bottom, at: [x,y])` uses cap coordinates, reversing the second coordinate for the lower face. Three-coordinate anchors project onto the plane along its normal. Frame supports accept top, bottom, start and end. Reversing a linear sweep changes which cap is the start. `axis(hole, at: body.top)` uses the named hole centre on that cap.
- Metadata and frames can precede the sketch or follow the extrusion. STEP carries geometry and supported semantic PMI. Other M4 declarations remain available in the IR. The CLI warns on export. A named through-hole remains separate from a sketch subtraction in the IR.

## M5 sketches and sweeps

These are PartUp conventions inferred from designs or chosen for the local subset. See [flange.part](../examples/flange.part) and [the M5 tests](../tests/m5.rs).

- A sketch uses a right-handed basis. Local (u,v,w) maps to (u,v,w) on XY, (u,−w,v) on XZ and (w,u,v) on YZ. An optional plane offset is signed along the normal. The extrusion distance is total thickness. With offset c and thickness h, the default interval is [c,c+h], `down: true` selects [c−h,c], and `both: true` selects [c−h/2,c+h/2]. For linear sweeps, `start` is the source cap and `end` is the destination cap (a centred sweep uses the lower cap as `start`). Cardinal directional face roles (`right`/`left`, `back`/`front`, `top`/`bottom`) select the unique surviving planar face whose outward normal points along ±X, ±Y, or ±Z independently of the extrusion plane (so `top`/`bottom` select ±Z longitudinal sides on `yz`/`xz` extrusions and axial caps on `xy` extrusions and `z`-axis revolutions). See R028–R029 and `#217`/`#218` for scope. Only one direction flag is accepted.
- For line-and-arc regions, combine all named results that are not referenced by another expression in the sketch. A referenced region is construction geometry and remains available for reuse. Analytic ellipse combinations still use their final result. Forward references and duplicate names fail. A point is a pair of lengths or a named pair declared by `let`. Scalar expressions and point pairs are distinct.
- `rect(w,h)`, `ngon(n, across: d)` and `polygon([[x,y],...])` allow a centre translation, rotation via `turn` and a common `corner` radius or list in vertex order. For a regular polygon d is twice the apothem. A hexagon starts at +u with opposite flats at ±v. Other side counts retain the inferred flat facing +u. `circle(d: d)` or `circle(r: r)` accepts an optional `center`.
- A slot joins two round ends with straight common tangents. Supply `from`, `to`, `width` and optionally `end_width`. A stroke sweeps a round pen along a point list or a sequence of line and arc steps. A path closes with a straight line if needed. Use `line([x,y])` or `arc([x,y], through: [a,b])`. Arcs using `center` or `radius` require `way: cw` or `way: ccw`. A radius selects the minor arc.
- Use `+` for union, `-` for subtraction and `&` for intersection (`*` between sketch shapes is a PartUp extension requiring `--features experimental`). Intersection binds more tightly. Operations at equal precedence associate left. Parentheses group regions. The legacy plain rectangle minus concentric circle requires a strictly contained bore.
- `move(region, by: [x,y])` or `move(region, [x,y])`, `turn(region, angle)` (alias `rotate`) and `mirror(region, across: x)` or `y` apply local transforms. Both move spellings use the same local length-typed planar pair ([pinned public evidence](../PROVENANCE.md#positional-planar-move-vector-2027-01-02)). Positive angles turn counterclockwise. `spin(region, count: n)` unions n evenly rotated copies about the origin. `repeat(region, at: ...)` translates copies without rotation. Positions may be a list, an inclusive `row(from: a, to: b, count: n)`, a centred `grid(center: c, count: [nx,ny], step: [dx,dy])` or `ring(center: c, d: diameter, count: n)` with optional start and step angles. Omitting ring center uses the local origin `[0,0]` in repeat and face-hole placements (both versions; [public evidence](../PROVENANCE.md#ring-default-center)).
- Planar operations use SpringRep's line and circular arc regions. Resolved boundaries in the IR have no kernel references. Disconnected islands produce separate solids in one AP214 file. AP242 labelling requires a single solid. Empty results, invalid corners and unsupported curves fail. Patterns are limited to 1024 copies and 8192 input edges per expansion. Splines and assemblies are outside this subset.

## M6 feature history

See the [hub](../examples/hub.part), [roller](../examples/roller.part) and [regression tests](../tests/m6.rs). The grammar above sketches the structure. The following local rules constrain operation order and options.

- Start with an additive sweep. Sketches and local bindings resolve in source order. Later extrusions and revolutions add material to the running body. A sketch such as `sketch t on plate.top` requires a unique surviving supported plane at that step. A bottom support reverses the outward direction. The history limit is 1,024 statements.
- `cut(t)` or `cut(t,both:true)` extends through the body's bounds with a 1 mm margin on each end. `cut(t, depth: 3)` goes inward. An ordinary finite cut measures `from` and `depth` in that same inward direction. With outward unit normal n and sketch point P the interval runs from P − n × from to P − n × (from + depth). Omitted `from` defaults to zero. Negative values start outside the plane. Additive extrusion offsets still follow the outward normal. See R071 for the unresolved combinations with true direction or intersection flags. The linear direction flags are `down` and `both`. A cut with `outside: true` keeps the intersection.
- `revolve(s, axis: y, at: 2, angle: 180 deg)` rotates around the local line x = 2. For axis x, the offset specifies y. For a nonzero direction vector [u,v], the signed offset follows the normal [−v,u] divided by the vector length. Omitted offsets are zero. Signed turns must have magnitude greater than zero and at most 360 degrees. The default is a full turn. On XZ, positive partial turns about local y move a +u point toward negative world Y. Use `cut(s, axis: y)` for a revolved cutter.
- **Requires the experimental feature** — PartUp also accepts explicit `union(a,b)`, `difference(a,b)` and `intersection(a,b)`. Operands name individual sweep tools or previous explicit boolean results, and the result replaces the running body. Default builds reject them during parsing (`--features experimental` enables them). Standard Partdown combines separate solids via additive `import("b.part")` (or `import("b.step")`), subtractive `cut(import: "b.part")`, and intersection `cut(import: "b.part", outside: true)`.
- In Rust, `model.topology.face(key)` checks a surviving face name. Raw topology labels use the stored positive-height sweep, so their start/end aliases can differ from the directed references in Partdown. `model.topology.edge(a,b)` finds a unique edge shared by two named faces and returns its endpoints. Missing or ambiguous matches fail. These references depend on surviving generating names. They cannot recover an arbitrary face after a split or deletion.
- A terminal named through-hole (or single-center named hole) can cut a multi-feature body and retain ISO 286 hole fits (`size(bore.wall, fit: "H7")`, etc.) and positional tolerances (`position(bore.wall, within: ..., from: [A])`). External cylindrical shafts (straight two-point `tube(...)` or additive circular extrusions) accept lowercase ISO 286 shaft fits (`size(rod.sides, fit: "m6")`, etc.) against their nominal diameter. A planar datum can reference a surviving linear extrusion cap (`top`, `bottom`, `start`, or `end`). AP242 requires one solid.
- A size tolerance may select a cylindrical face using `size(feature.near([x,y,z]), fit: "H7")` or `size(feature.walls.near([x,y,z]), plus: ..., minus: ...)` (the `.side`, `.sides`, and `.wall` role spellings are also accepted). An exact world-space point on a surviving interior cylindrical face retains its precise association. A unique approximate locator uses the upstream 1 mm distance and ambiguity bounds on the actual trimmed cylinder faces, including off-surface points close to two cylinders. Singular `.side.near` retains the historical exact named-side witness and requires that face label. Connected fragments of one cylinder share a target; disconnected coaxial fragments with identical radii and axial spans remain distinct. A second size declaration on any overlapping physical face set is rejected. Exact hits at trim boundaries or on unrelated surfaces, noncylindrical selections and ambiguous or duplicate cylinder declarations are diagnosed. A `.wall` or `.walls` selector always requires an internal cylinder, including a signed size band. Exact `.sides.near` witnesses may identify the independently evidenced inner side of an annular section. A named current-body alias can resolve the actual owning feature. Fit class case must match the selected cylinder's internal/external orientation. Straight two-point circular subtraction `cut(along: [A,B], d: D)` supports `size(cut.walls, ...)` on its surviving internal cylinder fragments, including multiple coaxial fragments with one nominal diameter. Disconnected bore segments are exported as an AP242 pattern of features with individual member associations; connected surface fragments remain one feature. The AP242 export retains the explicit face associations and the nominal geometry. Observed in Partdown 3, extended consistently to Partdown 2. See [public provenance](../PROVENANCE.md#cylindrical-size-witnesses-and-straight-path-cuts-2027-01-01) and [original controls](../tests/size_pmi_witness.rs).
- `place(feature.near([x,y,z]), at: ...)` and `place(feature.role.near([x,y,z]), at: ...)` resolve a named frame on the unique planar face selected by the interior witness point (3D `at: [x,y,z]` also projects orthogonally onto oblique planar faces; 2D `at: [u,v]` requires a principal planar face).
- `import(..., scale: s)` accepts either a positive dimensionless scalar (expanded uniformly to `[s, s, s]`) or a 3-element `[sx, sy, sz]` vector. STL mesh imports accept an identity `origin:` frame/point or identity `scale:` and reject non-identity transforms.
- `shell(open: stock.side(edge[n]), wall: ...)` and explicit profile-qualified sides select a unique surviving planar extrusion side, including after finishing other edges. Ambiguous, consumed and nonplanar named openings are diagnosed. Where the ordinary inward shell cannot offset collapsed rounded supports, a single convex linear extrusion with one named side opening can recover an exact cavity using retained inward halfplanes, positive concentric inward radii, and provably redundant collapsed convex corners. A preceding orthogonal cap-to-retained-side chamfer is allowed only when its inward bevel support is redundant at the specified wall thickness. The unsupported cases retain their existing diagnostic. Both versions use the shared named-side grammar, with exact bounded integer selector indices.

- `frame entries = axis(holes, at: stock.top.near([x,y,z]))` and unqualified `stock.near(...)` repeat the hole declaration's exact resolved historical planar support witness and preserve every original ordered center at its entry plane. The witness can have been removed by drilling. The source-observed directional V3 form is corroborated by native entry geometry; the ordered frame basis, V2 and feature-only forms reuse prior axis and hole-near rules by geometric composition. All actual circular entries must survive, with the expected hole radius and outward common-plane support; unrelated witnesses, noncoplanar, consumed or unresolved fragmented entries are diagnosed. Counterbore floor axes remain a separate selector.
- `frame seats = axis(holes, at: holes[0].counterbore_floor)` selects the common surviving planar annular counterbore floor and produces the ordered frame set for every original drilling center. The same-feature unindexed `holes.counterbore_floor` spelling has identical behavior for this common-plane scope. Frames use the drilling's outward axis and face-local tangent basis, translated inward by the counterbore depth. Lower principal XZ/YZ supports reverse the local U direction, consistent with their existing drilling coordinate mapping; lower XY reverses V. Explicit placed drills retain their specified basis. Missing, unrelated, malformed, noncoplanar, fragmented or consumed floor selectors are diagnosed.
- `shell(open: rim.floor, wall: ...)` opens the unique planar floor left by a `cut(above: ...)` / `cut(below: ...)` trimming split or a blind cut (cross-feature openings/exceptions still require sharing one feature).

## M7 edge finishing and sweeps

These rules describe PartUp's implementation. See [the M7 tests](../tests/m7.rs) for independent volume calculations and rejection cases.

- **Requires the experimental feature** — `round = fillet(edges(at:[[5,6,1],[-5,-6,4]]),1)` selects two edges by position. The same selector works with `chamfer`. Each triple contains three world-space length expressions. Supply 1–256 points lying on edges of the current body. Each must match exactly one trimmed edge within 10⁻⁷ mm. Seams and degenerate edges are ignored. Vertices shared by several physical edges and missing edges fail. Several points on the same edge select it once, in first occurrence order. Selection happens before the edit. Subsequent commands see the modified geometry. For portability use named selectors where possible.
- The [bushing](../examples/bushing.part) demonstrates cap selection. `edges(sleeve.top + sleeve.bottom, sleeve.sides)` selects surviving edges shared by those caps and the lateral faces of that feature, including inside rims. `edges(pin, circular)` selects circular curves incident to the named feature. The size argument is a positive equal-distance setback for a chamfer or a radius for a fillet. Empty selections and unmatched caps fail. SpringRep determines which blends it can construct.
- The [bent rod](../examples/elbow.part) uses a solid circular cross section with diameter `d`. A tube can start the part. `cut(along: [[0,0,0],[4,5,6]], d: 1)` uses that same sweep as a cutter. Both use 2 to 256 world points in millimetres and stop at the endpoints. Corners use mitres by default. A specified bend radius must exceed the section radius. A turn through angle θ trims each adjoining straight by R tan(θ/2) for the tangent arc. Overlapping trims fail.
- A standalone `ellipse(width,height,center:[x,y])` uses full dimensions on the sketch axes. The centre is optional. Extrusion retains exact analytic `ELLIPSE` curves and `SURFACE_OF_LINEAR_EXTRUSION` walls. Subtracting a strictly nested ellipse produces a through opening. For offset centres, the distance between centres in outer unit-circle coordinates plus the larger inner-to-outer radius ratio must be less than one. This conservative test can reject some contained offsets.
- An ellipse or elliptical band may intersect one axis-aligned, square-cornered `rect` using `&` in either order (or `*` under `--features experimental`). For example, `(ellipse(14,10) - ellipse(10,6)) & rect(16,2)` produces two disjoint pieces. Clipping retains exact analytic ellipse arcs (so downstream operations such as `delete(...)` can run the analytic elliptic cylinder across a removed planar trim). Crossing ellipses and other ellipse booleans remain unsupported.
- An additive `sweep(s,along:helix(pitch:3,turns:2,about:x))` uses the same rigid screw motion as a helical cut. It accepts an explicit frame or a world axis x, y or z through the origin. A named frame takes precedence. The transport follows PartUp's helical cut convention. A section kept perpendicular to the path tangent would generally give a different volume.
- `let net = [[[0,0,0],[4,0,0]],[[0,3,0],[4,3,0]]]` supplies a row grid to `plate = skin(net,thick:2)`. Each triple contains lengths. The supported subset is a planar parallelogram grid in any orientation with at least two rows and two columns and at most 16,384 samples. The grid is the midplane of a slab of positive total thickness by local convention. Each row uses the same increasing column positions and each column uses the same increasing row positions. Uneven spacing and skew axes are allowed. Repeated stations, folds and curved surfaces fail.
- A helical section on `place(...)` starts in its full sketch frame, including its origin and any offset. The named spindle axis stays in world coordinates.
- A helical cut sweeps a sketch about an explicit frame's Z axis. Pitch is the positive advance per right-handed turn. Fractional turn counts up to 100 are supported. The resulting threads are modelled geometry. No thread designation or tolerance is inferred.
- A loft joins 2 to 128 named sketches on parallel principal planes in list order with ruled sides. Each section must have one island. A mirror reflects a named sweep tool or a sum of like tools across a principal plane through the origin, repeating their additive or subtractive action. `shell(open: block.top, wall: 1)` opens one cap and offsets inward. Curved walls are supported when the kernel can construct the offset. See M10 for the limited loft extension.
- Solid `mirror([a, b], across: yz)` also accepts a nonempty list of distinct prior additive sweep tools or additive patterns/reflections. It uses the existing additive mirror action. Mixed and subtractive lists, duplicate names, and lists of arbitrary body edits are unsupported. Partdown 2 spelling and singleton lists are inferred. See [public evidence](../PROVENANCE.md#additive-mirror-operand-lists-2027-01-01).
- `color case.sides + case.end "#aabbcc"` and whole-feature colours retain the selectors and RGB value in the IR. Ordinary role selectors validate the generating feature name and resolve against surviving preview faces. Indexed `color body.side(edge[1]) "#aabbcc"` and `color body.side(profile.seg[1]) "#aabbcc"` retain the original target and resolve its zero-based source side labels through the indexed-side provenance mechanism. A bare member requires exactly one source profile of the corresponding polygon or path kind; qualify the profile when multiple candidates exist, including profiles named edge or seg. Indexes are unsigned decimal integer literals from 0 through 1023. Missing or ambiguous surviving sides fail with a located diagnostic. PartDown 2 and qualified color spellings are inferred. The preview applies these colors to the resolved faces; STEP face appearance is omitted with a located warning. See [public evidence](../PROVENANCE.md#indexed-side-colors-2027-01-01).
- `color reflected.child.sides "#aabbcc"` selects the surviving side faces generated by a direct operand of a solid mirror. The direct child name must appear in that mirror's operand list, and its reflected side group must survive. Ordinary mirror labels are preserved alongside direct child membership and the target and RGB are retained in the IR. Preview declarations apply in the existing declaration order. Automatic inheritance and arbitrary nested paths are unevidenced. Other descendant face roles remain unsupported. Partdown 2 spelling is inferred. STEP export omits the face appearance with a located warning. See [public evidence](../PROVENANCE.md#explicit-mirror-descendant-side-colors-2027-01-01).

## M8 formulas, patterns and placement

See the [drilling jig](../examples/jig.part) and [M8 tests](../tests/m8.rs).

- Profile formulas capture earlier numeric bindings. For example, `let bar = formula(w, is: rect(w, 4))` defines a reusable region. Parameters are positional, evaluated in the caller, and local to the body. Calls may use earlier formulas. Forward references and recursion are unsupported. Each sketch allows 1024 expansions.
- Select a named pair's components with literal indices 0 and 1. Named arrays of pairs work in `repeat` and `hole`. Other placement patterns are explicit lists, rows, grids and rings. Pattern coordinates use the original sketch axes, reversing the second axis on the bottom face. An individual through-hole on `top` may precede other features. In that case it is an ordered drill. A final simple top hole retains its dedicated representation for PMI. Features still cannot follow a datum or tolerance.
- Patterned holes are ordered cuts on linear caps. Depth is positive and measured inward. Omission drills through the body in that direction. The countersink diameter sets the mouth of a locally assumed 90-degree included cone. Overlapping footprints and cutters missing the solid fail. The IR records all centres and stores patterned `axis` declarations as ordered groups in `model.frame_sets`. A blind pattern also accepts `at: holes.floor` for axes at the nominal depth. These groups are separate from scalar frames.
- For placement on a revolved top or bottom, use the outermost planar support in the axial direction. This resolves a plane for a frame even when several faces share the same height. Geometry and datum consumers still reject ambiguous face references.
- Sketches can use an explicit placement with an origin, normal and optional X direction. This supports linear sweeps, through cuts and revolutions. Revolution axes and offsets are local to the placed sketch. A point on the axis transforms with the sketch origin, and the axis direction rotates with its basis. The IR carries the orthonormal frame in `Motion::Placed` for an extrusion and in `Motion::Revolve` for a turn. A solid `spin` repeats one or more like sweep tools around a principal world axis through the origin. The integer count (2–256) includes the original. Copies default to even spacing over one turn.

## M9 profiles and linked declarations

See the [fin](../examples/fin.part), [rail](../examples/rail.part) and [M9 tests](../tests/m9.rs).

- As the only profile of a sketch, `spline(samples)` uses the first sample as its start, interpolates the remaining samples and closes with a straight line. This uses the existing open path convention. It requires at least three points with distinct endpoints. Clipping a spline against another region remains unsupported.
- A path segment `spline(edge)` interpolates the current point and at least two further points from a named list of pairs or an inline list such as `spline([[8,2],[8,4],[8,6]])`. An unconstrained four-station open segment (current point plus three supplied points) uses centripetal (`α = 0.5`) not-a-knot cubic interpolation; longer or `smooth:`-constrained segments use a SpringRep Bessel cubic B-spline. A single line/spline outline closes automatically. Planar boolean operations on these curves are unsupported.
- `sweep(section, along: [[0,0,0], [0,0,30], [24,0,30]], bend: 8)` accepts a single region bounded by lines and circular arcs. The path has 2 to 256 points. It starts in the section plane and leaves along either normal. Offset sections keep their displacement. A zero bend gives sharp mitres and a positive radius rounds the corners. `sweep(section, along: spline([[x,y,z], ...]))` sweeps a single planar region along a chord-length `C²` natural cubic B-spline through 2 to 256 stations using rotation-minimizing parallel transport (inferred for curved and oblique spans; straight normal spans in either `+normal` or `-normal` direction build exact analytic prisms, preserving sketch displacement; non-normal initial tangents are permitted as long as the starting tangent does not lie in the sketch plane, keeping the start cap on the sketch plane; collinear self-reversals and `bend:` are rejected). Ruled lofts also accept sections on successively offset parallel principal planes.
- A grid, row or ring can be bound with `let`. World-space triples in drilling lists project onto the selected cap.
- An explicit frame can replace a cap in `hole`. Use local pairs or a pattern. The drill starts at the frame plane and travels along negative frame Z. Plain holes can be blind or through. A blind hole may also take `counterbore_d` and `counterbore_depth`. The head recess starts on the same plane, must be wider than the pilot and must end before its floor. Frame countersinks and through counterbores are supported. World triples on frames remain unsupported. In the Rust IR, `DrillPattern.placement` holds an explicit frame for the new forms and is `None` on a cap. Plain blind frame holes still lower to placed sweeps.
- `gear(n, module: m, backlash: b, turn: a)` sketches a conceptual external spur gear with up to 128 teeth. Partdown 2 defaults to the polygonal profile. Partdown 3 defaults to the curved profile except for the independently evidenced zero-cone spur range below the rack-undercut limit, which retains its conceptual chord polygon. Explicit `arcs: true` selects the curved profile in either version and accepts geometrically admissible low-tooth pinions; explicit `arcs: false` selects the polygonal profile with the rack-undercut guard. We assume 20° pressure by default, addendum m and dedendum 1.25m. Backlash reduces tooth thickness at the pitch circle by b. The polygonal version uses four equal involute-parameter chords per flank, straight chords joining tips and adjacent roots, and two radial relief edges when the root radius is below the base circle (12 edges per tooth, or 10 without relief). The curved version uses four fitted circular flank arcs, circular root and tip arcs, and radial relief where required. These are conceptual profiles.
- Use `use alias = part("other.part")` in the header and refer to `alias.name`. The CLI and Rust `evaluate_at` read scalar defaults and bindings from sibling .part or .part.txt files. The declaration prefix suffices for header bindings. See M10 for geometry imports and later point literals. Resolution rejects cycles and limits file size to 1 MiB, nesting depth to 16 and sibling reads to 1,024.

## Measurement references

Reference volumes in cubic millimetres are 2368 for the blank, 135π for the pin, 4000 − 80π for the coupon and 7500 − 150π for the wider coupon. Centroids are at half height on Z. The independent verifier allows 1e-6 absolute plus 1e-10 relative error. For single linear sweeps the probe integrates triangles and circular segments on the IR boundaries. Haecceity recomputes mass properties and world bounds from STEP. Quiddity checks the number, diameter, depth and axis of round through-holes. For complex histories, the probe records SpringRep measurements before export. Haecceity reads the STEP independently and compares bounds, volume, centroid, solid and face counts, and cylindrical radii and axis lines. This checks the transfer of geometry. It does not establish that another compiler would interpret the design identically.

## Named hole and semantic PMI

After the extrusion, the reader also accepts an optional hole and then zero or more declarations. See [bearing.part](../examples/bearing.part).

```ebnf
hole = id "=" "hole" "(" id "." "top" "," "at" ":" "[" expr "," expr "]" "," "d" ":" expr ")" ;
datum = "datum" id "=" "face" "(" id "." ("bottom" | "top") ")" ;
wall = id "." "wall" ;
size = "tolerance" id "=" "size" "(" wall "," "fit" ":" '"H7"' ")" ;
position = "tolerance" id "=" "position" "(" wall "," "within" ":" expr "," "from" ":" "[" id "]" ")" ;
```

A single named hole passes through a rectangular plate or a single unperforated line-and-arc contour along the sketch normal. Its centre is in sketch coordinates. The entire circle must lie strictly inside the plate, clear of every boundary segment including rounded corners. The compiler resolves the extrusion's top and bottom and the named hole's wall. Named declaration IDs must be unique within the requirements. Tolerance names are source identifiers only.

A datum attaches to one planar cap. A position declaration references one previously declared datum and applies a cylindrical zone to the bore, with the stated diameter in mm. H7 is encoded as an ISO 286 hole class on a diameter dimension. No numeric limits, basic locating dimensions or extra datums are inferred. The example demonstrates data exchange and does not fully constrain the bore's XY position. Graphical callouts are outside this milestone.

SpringRep names identify source faces. Haecceity writes semantic PMI and PartUp then labels the supported faces in the emitted Part 21 document. Export fails on missing or ambiguous names, changed face order, unexpected cap or bore geometry, refused items or readback differences. See [Quiddity #860](https://github.com/pzfreo/quiddity/issues/860). The resulting geometry and PMI are read back with Haecceity, so this check does not establish compatibility with other CAD readers.

### AP242 identifiers

Both explicit AP242 and automatic PMI exports write `V5_UUID_ATTRIBUTE` with
a singleton `UUID_SET_ITEM` for each named feature and unambiguous face.
A named `SHAPE_ASPECT` groups the feature's labelled faces through
`GEOMETRIC_ITEM_SPECIFIC_USAGE`. Each named face has its own identifier on
the `ADVANCED_FACE`. Coverage follows the existing cap and bore labels.
Unnamed faces and repeated ambiguous roles get no individual UUID.
STEP instance numbers and traversal order never determine identity.

1. Compute UUIDv5 of the exact UTF-8 part name under the permanent root
   `da315302-bd25-49d2-9bee-22462e111705`. An explicit `--uuid-namespace UUID`
   replaces this computed part namespace directly and selects AP242.
2. Compute UUIDv5 under the part namespace for each exact UTF-8 name,
   such as `plate`, `plate.bottom` or `bearing.wall`.

Changing dimensions or position preserves IDs while the names remain.
Renaming a feature changes its ID and those of its named faces. Renaming
the part changes all default IDs. Keep the same explicit namespace to
preserve them across a part rename. Same-named parts with matching item
names share IDs by default. Use distinct overrides when they are unrelated.
`--no-uuids` omits the extra aspects and identifiers and cannot be combined
with the override. AP214 remains unchanged.

## M10 static assemblies and advanced features

The [pair](../examples/pair.asm) uses two instances of the [link](../examples/link.part). Run `partup build examples/pair.asm -o pair.step`. The [M10 tests](../tests/m10.rs) check placement, limits, mass properties and rejection of invalid references.

- Resolve sibling parts and assemblies from the input directory, optionally with a .txt suffix. Bind numeric overrides per instance. Anchor to world, explicit assembly frames or the first undriven component. With explicit assembly or world anchors, the first declared undriven single instance may also retain its native identity placement if no forward or inverse explicit joint can resolve it. This supports mixed explicit and one implicit grounded group. A later unrelated use and an implicitly grounded indexed copy remain unsupported; multiple independent undriven groups and unknown frames are rejected. Without explicit anchors, the first undriven component remains the root even when a driven component is declared earlier. See the grounded assembly publisher pairs in PROVENANCE.md for the independently matched occurrence transforms. A joint aligns X, opposes Z by default and preserves Z with `same_way: true`. Rotate about parent Z in degrees and translate along it in mm. Fixed, revolute, prismatic and cylindrical joints support a static snapshot. Alternate pose coordinates are checked against the declared axes and limits. There is no motion solver or pose selection. Copies require a matching frame set or individual indexed joints. Mirroring reverses the attached frame's local Y.
- AP214 contains the transformed solids together. Mass properties sum all instances, including any overlaps. Export does not preserve hierarchy, alternate poses, joints, materials or component PMI. Assemblies with PMI and AP242 assembly requests are rejected.
- The declaration loader also recognises standalone literal point pairs after the header. A sibling part can be imported as stock or positioned as a subtractive tool with numeric overrides. Geometry imports require a standalone part. Other additions include point formulas, indexed points, sketches on named frames, rectangular island unions, counterbores, combined cap selections and clipping by principal planes. When the original stock roof is trimmed away, a finite cut can use its highest surviving horizontal roof. A prismatic start bevel can use a loft to an inward offset.
- Plotted strips sample a formula uniformly and join interpolated boundaries with caps. Spherical wraps project polygon vertices along great circles and clip radial walls to an outer sphere. Two coaxial circular sections use the normal wall thickness and an axial floor. Other loft shells inset individual sections and shorten the cavity at the closed end, approximating wall thickness on slopes.
- Sculpts use sampled signed fields at the specified detail in mm. Supported forms include a rounded slab with an ellipsoid, and variable-radius limbs with blended unions and local raises. Limbs interpolate ellipsoid stations along line segments. Raises use smooth falloff. Loft cutters interpolate section distances. These are inferred geometric rules.
- Binary STL stock can also be supplied as base64 in a sibling .stl.txt file. If direct solid construction fails, the fallback samples nonzero winding along Y at a spacing of the bounding diagonal divided by 450 and smooths the field. Open scan columns fail. The rim uses this reconstruction because its triangles intersect.
- Limb and reconstructed mesh surfaces resolve ambiguous grid faces, smooth dual vertices and simplify by plane error with connectivity and normal checks. SpringRep validates the resulting triangle solid. This creates a faceted B-rep. Grid spacing is not a bound on final surface error. Small features, clearances, and thread or mating fits need separate checks. A STEP readback pass measures transfer of the resulting geometry only.

### Numerical conventions for assemblies

- For a mitered profile sweep along a regular polygon in a horizontal plane centred on the Z axis, PartUp can recover a common integer apothem and equally spaced tangent directions. This requires at least three legs, a whole number of sides from 3 through 4096, and a correction of at most 0.0000001 mm at **every** station. End legs may be partial. Otherwise the supplied polyline is used.
- For an explicit frame on a radius from the Z axis, a horizontal tangential X axis and outward Z axis can specify a simple slope. PartUp uses a rise and run of at most 64 each only when all six direction cosines round back to the supplied values at seven decimal places. The origin never moves. This is an inference about source precision. Other explicit frames use normalisation and orthogonalisation.
- AP214 assembly snapshots containing faceted geometry omit optional pcurves. The 3D edge and face geometry is retained. Readers reconstruct curves in surface coordinates on import.

### Empty sweep results and sketch contacts

- A finite sweep cut or intersection can leave no stock. Named Boolean expressions preserve empty operands for subsequent expressions. Subtracting an empty tool leaves the stock unchanged. Later independent sweep tools are still evaluated. Further cuts and intersections leave the set empty and a subsequent addition can restore material. An empty final result, through cut on empty stock, wrap or request for a supporting face still fails.
- For a convex polygon with exactly two adjacent equal positive corner radii, the fillets may consume the edge between them. PartUp rounds the intersection of the two flanking lines only if the tangent disk lies inside all original half-planes. Unequal radii and nonconvex profiles use the usual individual corner operations.
- A single untransformed polygon written with direct coordinates can contain two strictly convex loops with the same winding and one repeated vertex. PartUp requires the contact to be unrounded and the loops to lie on opposite sides of a separating line through that vertex. They become separate profile islands. The extruded solids can touch along an edge. General crossings and overlapping loops remain unsupported.

- A circular hole tangent at one point can be recovered when the planar subtraction embeds one clockwise full turn in a simple perimeter. PartUp separates the loops and leaves contact validation to the sweep. Linear extrusion and full revolution are tested. The contact can create non-manifold geometry that other STEP readers reject.

### Very thin Boolean results

SpringRep 2.6.1 has an absolute linear tolerance of 1e-7 mm. When subtraction or intersection returns an empty body, PartUp retries plane-only operands at 2¹⁷ scale, or planes and cylinders at 2⁵ scale. The smaller factor limits numerical error in curved intersections. This is a numerical heuristic. The large working size can exceed the kernel’s nominal 1,000 mm scale. A retry must pass the kernel checker at working scale and have finite positive volume after conversion back to millimetres. If it fails, the original empty result stands. Kernel errors on the original subtraction or intersection still propagate.

For a failed union of two single solids, the same scaling can separate
nearby vertices at a shared interface. The retry requires axis-aligned
bounding boxes that meet exactly on one coordinate and overlap strictly
on both others. This excludes positive-volume overlap and makes volume
additive. The retry must produce one solid, pass the kernel checker at both
scales and recover the volume sum within the kernel linear tolerance times
exterior area. Otherwise PartUp returns the original error. Successful
unions are unchanged. An oblique interface can fall outside this test.

This can preserve slivers thinner than a receiving CAD system's sewing tolerance. A successful export does not guarantee that another kernel will keep them. The retry does not repair a partially lost feature when the original result is already nonempty.

## Explicit frames in finite sweeps

[Placement evidence](place.md) separates the observed orthonormal frame and finite linear operations (R030a and R031a) from the remaining frame policies. The implementation already agrees with this evidence.

### Full-turn rotary operations

For explicit orthonormal X and Z, a full turn around local y at a uses the line O + aX + t(Z × X). A later revolution adds to stock. A rotary cut subtracts unless outside is true, which keeps only the common volume. See [rotary evidence](rotary.md) for the separate observations, their composition and the unresolved direction of partial sweeps. The full-turn findings do not resolve finite linear outside cuts.

### Paired rims and mixed paths

The [finishing review](finishing.md) supports fillet radius, paired cap perimeters on a plain extrusion and absolute line endpoints with through arcs. Selection of inner boundaries, meeting rounds, rejection policy and chamfer conventions retain their earlier status.

## Tangent cavities and closed faces

A cylinder can lie inside a polyhedron while touching a planar wall along one generator. The kernel can encode the contact as an inner loop of two straight edges that double back on the same segment. This creates a slit of zero area. For a single cylindrical subtraction we check that the two opposite uses meet the same inward cylinder, that the stock is convex and planar, and that both circular caps are contained in every stock half-space. We then emit the original shells as BREP_WITH_VOIDS with the tool shell reversed. This leaves the contact in place. A cut through the wall still uses the Boolean boundary. A tangent solid remains singular at contact and other CAD systems may impose stricter manifold requirements.

With two or four tangent walls, separate inward patches meet along the contact generators. A section perpendicular to each generator has two wedges that meet only at their tips. PartUp refuses the retraced wire. Replacing it with touching shells also fails native solid validation after readback. See [#113](https://github.com/pzfreo/partup/issues/113) and the clearance controls in tests/m6.rs.

The same checks apply to a sibling-imported cut `cut(import: "tool.part")` (and under `--features experimental`, a named `difference(stock, tool)` of two independent sweeps). PartUp uses the original operands. It never moves the cavity away from the wall. If a part or assembly still contains a planar inner wire made of two straight edges doubling back between the same vertices, the STEP writer reports an error. This includes later operations for which writing only the original two shells could discard a feature.

### Native periodic STEP export

The Rust writer can divide a trimmed periodic face so readers see smaller parameter domains. This runs after modelling. It leaves feature selection, measurement and later Boolean operations unchanged. No extra tool or CLI flag is required.

For a torus with at least two seam edges and a trim shared with another face, the plane passes through the centre perpendicular to the rotation axis. For a circular meridian with a pole, seam and shared trim, a plane through the rotation axis divides the turn at right angles to the meridian plane. The face must span both sides of the circle centre along that axis. This keeps small tip caps intact.

The writer works on each single-shell solid separately and chooses at most one plane per solid. SpringRep splits the solid into complementary halves. Imprinting aligns the subdivisions of matching cut faces. The writer discards both copies of each contact and sews the remaining faces with their original names. This can split neighbouring faces and repeat names. PMI-bearing models retain their original topology so a manufacturing reference can still identify a unique face.

Sewing must succeed at the kernel's normal linear resolution. The writer checks the component, tunnel and cavity counts, face name set, bounding corners, centroid, area and volume. For area and volume it scales the linear resolution by the bounding diagonal and original surface area, respectively. If partition or validation fails the writer keeps the original geometry. These checks constrain a representation change and do not alter the independent scorer. They cannot guarantee equivalence for every possible trim.

### Optional split-face STEP export

The legacy Python helper remains available for separate experiments. The native benchmark uses the Rust executable directly.

Some readers fail to integrate a trimmed surface of revolution at a pole or disagree on point containment across a doubly periodic trim. Removing optional parameter curves did not resolve the failures. An Open Cascade read and write alone recovered mass on four affected exports, but left the six point discrepancies. Dividing closed faces before writing recovered the point checks too. This comparison isolates a sensitivity to representation. It does not establish a unique defect in either kernel.

For geometry transfer, build the release CLI and install the optional dependency in a Python 3.12 virtual environment. From the repository root run

```sh
cargo build --release --locked
python -m pip install --only-binary=:all: cadquery-ocp==7.8.1.1.post1
export PARTUP="$PWD/target/release/partup"
python -B tools/test_partup_split.py
tools/partup_split.py build examples/coupon.part -o coupon.step
```

The wrapper accepts an explicit output path and repeated `--set` options. It invokes the native compiler locally and never overwrites an existing file. The Open Cascade rewrite is geometry-only. It can change names, face counts, file metadata and numerical rounding. Keep the native writer when face identity matters. The helper passes through AP242. No verifier or benchmark data is used during export.

Only trimmed surfaces of revolution with a seam and trimmed tori with at least two seams trigger the rewrite. The helper divides closed faces across the part, retains the native 1e−7 mm STEP uncertainty and reads the result again. Invalid topology or a changed solid count causes a warning and preserves the native file. This matters for very small caps. These checks are necessary but do not prove geometric equivalence.

## Experimental modelling commands

These proposals, the coordinate selector `edges(at:…)`, explicit binary Booleans (`union(a,b)`, `difference(a,b)`, `intersection(a,b)`), and `*` between sketch shapes require `cargo build --locked --features experimental`. Default builds reject them during parsing, before any STEP dependency is opened. The [trial inputs](https://github.com/pzfreo/partdown-conformance/tree/main/experimental) illustrate possible feedback for language designers. They provide no independent language evidence.

The three commands below (`precisionSweep`, `directEdit`, `readStep`) are PartUp extensions with no status in the public language audit. They use millimetres and radians for raw geometry. The explicit control data is literal. Edit values may also use scalar expressions. Explicit binary Booleans (`union(a,b)`, `difference(a,b)`, `intersection(a,b)`, R076) and `*` between sketch shapes (R054) are likewise gated behind `--features experimental`.

```
partdown 2
part "Rounded rail" {
  stock = precisionSweep(extrude,origin:[0,0,0],z:[0,0,1],x:[1,0,0],[[arc([0,0],2,0,6.283185307179586)]],7)
  wider = directEdit(affine,at:[],values:[2,0,0,0,0,1,0,0,0,0,1,0])
}
```

### precisionSweep

The initial arguments are a form name and a frame given by origin, z axis and x hint as above. A profile is a list of loops, outer loop first. Each loop consists of explicit segments in sketch coordinates. Use `line(a,b)`, `arc(center,radius,start,sweep)`, `conic(a,apex,b,weight)`, `smooth(a,apex,b,order,weight)` or `bspline(degree,knots,controls)`. A sole spline of degree one through three must be periodic with repeated knots and control points spanning its seam. Higher degrees use a unit-weight NURBS. All lists are nonempty, up to 4096 entries each.

| Form | Remaining arguments |
| --- | --- |
| sphere | radius about the frame origin |
| extrude | profile, distance along z |
| turn | radial/axial profile, angle about z |
| screw | radial/axial profile, rise per radian, angle |
| path | profile, list of straight(length) and bend(radius,angle) legs beginning along z and turning about y |
| rail | profile, local 3D bspline, twist in radians |
| ruled, loft | list of section(height,profile) entries for ruled or smooth interpolation |
| slab | size pair, u knots, v knots, rectangular grid of bicubic height coefficients |

As with other additive sweeps, a later sweep adds to current stock. Named Boolean operands refer to the individual tools.

### directEdit

The edit applies to the current body. Supply `at` as a list of world-space witness triples and `values` as a list of scalars. Both lists have a limit of 256. Edges must resolve uniquely on the trimmed physical boundary. Use face interiors for face selections. A matrix is three consecutive rows of four numbers, including translation.

| Action | Selection | Values |
| --- | --- | --- |
| offset | none | signed distance |
| shell | open faces, possibly none | inward thickness |
| offset_faces, thicken | faces | signed distance |
| delete_faces | faces | empty |
| move_faces | faces | rigid matrix |
| draft | faces | neutral origin xyz, pull xyz, angle |
| affine, move, affine_join | none | affine, rigid or affine matrix respectively. The last joins a transformed copy |
| fillet_radii, chamfer_distances | edges | one value per witness |
| fillet_faces, full_round | two faces or side, middle, side | radius or empty respectively |
| chamfer_two | edge then reference face | two distances |
| fillet_variable | edge then start vertex | initial and final radius |
| fillet_conic, fillet_g2 | edges | setback and rho, or offset and centre radius |
| fillet_setback, fillet_setback_g2 | edges | radius and setback |
| split_positive, split_negative | none | plane origin xyz, normal xyz. Empty results cannot be exported |
| exchange | none | empty. Write and reimport STEP in memory |

### readStep

Use `stock = readStep("stock.step")` as the initial solid. Add `sew:0.001` after the file name to sew loose faces at that explicit distance. Only a sibling .step or .stp file up to 16 MiB is accepted. The compiler resolves it against the design directory. STEP parsing uses SpringRep. Importing a model for further editing does not promise retention of metadata, PMI or assembly identity.

Original controls in tests/extensions.rs cover volume, missing and escaping dependencies, malformed inputs, a periodic section and exchange. Consult the sibling conformance repository's supplement for the case inventory. File coverage and passing the upstream checks are separate measures.

## December 24 follow-up

The [38 additional designs](loft-evidence.md) support the additive loft list form. PartUp already accepts that syntax. Ruled interpolation between curved profiles remains an implementation choice. No third-party design files were copied into this repository.

An independent rotated-box control reproduced an empty cut that regained stock during the scaled retry for thin material. A conservative half-space check now skips recovery only when a planar cutter with six quadrilateral faces strictly encloses a polyhedral stock. The roundoff margin makes containment harder to certify. It does not change tolerances for any measured geometry or judge check. The existing thin overlap and contact controls still apply.

### Short axial lines in placed turns

A straight segment parallel to the local turn axis sweeps a cylinder even
when it joins two tangent arcs. Construct placed turns in sketch coordinates
and apply the sketch's rigid placement, including its normal offset, before
combining solids. This preserves the local axis, angle and offset without
using differences of translated world coordinates to classify the segment.
A full turn is invariant under changing the meridian about its axis. This
invariance does not apply to a partial turn.

### Edge sets on the current solid

- `edges(partName)` selects nondegenerate edges between distinct faces
  both carrying the feature name. Periodic seams are excluded.
- `edges(a,b)` selects shared edges. `edges(a.sides,b.walls)` restricts
  both sides to lateral faces. An optional final `convex` or `concave`
  filters by the solid's dihedral sense and excludes tangent junctions.
- `edges(cutName.floor,cutName.walls)` selects the perimeter of the
  terminal cap of a finite linear cut, accounting for sweep direction.
- `edges(near:[x,y,z])` requires one trimmed edge within the linear
  tolerance of the world-space point. Ambiguous and missing points fail.
  The experimental list form `edges(at:...)` still requires opt-in.

- In a fillet or chamfer, `edges(near:[...]) + edges(near:[...])` resolves
  each operand on the original solid and blends the union once. Duplicate
  edges count once. Up to 256 point, whole-feature or shared-feature sets
  can be combined. The separate cap and circular grammars are unchanged.

### Horn torus cut in the meridian plane

If the first cut of a single full horn torus fails, a convex six-face
tool can be retried as a partial turn of the original profile. One tool
plane must coincide with the generating sketch plane through the axis,
including placed meridians. A second perpendicular plane through the axis
can restrict the removed region to a quadrant. For each remaining plane,
the torus support measured from its centre along outward unit normal n is
major radius times |n × axis| plus minor radius. Its half-space must
contain the whole torus. The retained half or three quarters must start
on the original meridian, have the correct centroid signs, pass topology
checks and match the analytic sector volume. Otherwise the original
failure propagates. The fallback leaves the throat exactly on the axis.

### Chamfer across a change of convexity

When an ordinary chamfer fails on one straight edge between a planar
quadrilateral and a bilinear quadrilateral, PartUp can construct an
equal-setback transition. The slope across the edge must change sign.
The end rulings must be perpendicular to the seam, and the bilinear
patch must have constant projected width. Both setbacks must fit. The
other faces must be planar with simple straight-edged boundaries.
The transition joins corresponding contact points with straight lines,
even at the interior station where the two supports share a tangent.
This construction does not cover curved seams or simultaneous blends.

## Public design extensions

[Source IDs and limits](../PROVENANCE.md#public-syntax-review-december-2026)
refer to published design text. The following interpretations are local
where the source leaves a convention open. See the
[analytic tests](../tests/public_forms.rs) for executable examples.

### Expressions and declarations

- Scalar formulas bind positional arguments in the caller and capture
  preceding declarations. Expansion is bounded by depth 24 and 65,536
  calls per shared numeric environment. `atan2(y,x)` returns degrees.
  Literal indices on named lists are zero-based. An indexed choice of
  placement patterns produces only the chosen set.
- Part parameters can appear after earlier features. Their values become
  available in source order. `check size.x <= 100` constrains the final
  geometric bounds. The Y and Z forms work the same way.
- Sibling declarations and imported stock use the same supplied parameter
  values. A header import can use earlier bindings in its arguments.
  The existing sibling file, traversal, recursion and size checks apply.
- Metadata retains centre of mass in mm, material yield strength in MPa,
  stock and printing options, and alternative procurement routes. A declared
  mass centre does not change geometric measurements or inertia. Density
  in g/cm3 or kg/m3 converts to g/mm3.

### Profiles and sweeps

- A signed `offset` grows a planar region for a positive distance and
  shrinks it for a negative one. Plots use uniformly spaced samples including
  endpoints when there are at least two. A stroke joins consecutive samples
  with round-ended strips. Reflection in X changes Y and vice versa.
- Rigid placement and separated patterns of standalone ellipses transform
  the control points of exact rational quadrants. Multiple copies require
  disjoint bounding circles. General conic Boolean operations remain limited.
- Positive extrusion draft narrows the material along the direction of
  travel from the sketch. Negative draft widens it. Only one-sided linear
  pulls are supported. A placed through cut projects all bounding-box
  extrema onto the tool normal, including for mixed-sign components.
- For wire on a helix, `d` inside `helix` is the centreline diameter.
  The outer `d` is the wire diameter. The section starts on local +X,
  normal to the tangent of a right-handed helix. Spline tube paths use
  Bessel interpolation. `wall` subtracts a concentric bore from a
  non-helical tube. Closed or self-intersecting rail solutions are not
  guaranteed.
- Solid `repeat` translates the seed by integer multiples of `by`.
  `spin` accepts an explicit angular step. Counts include the seed.
  Mirrored and patterned cuts retain their subtractive action. Mixed
  additive and subtractive pattern inputs are rejected.
- For the unshifted full-depth spur gear the no-undercut condition is
  `n sin²(pressure_angle) >= 2`. This follows from limiting rack addendum
  to the pitch radius times sin² of the pressure angle. Positive profile
  shift `x` reduces the right side to `2 max(0,1-x)`, and the inferred
  nonzero cone model uses virtual tooth count `n/cos(cone)`. The previous
  rack limit for nonpositive shift is retained in polygonal mode. The
  default pressure angle remains 20 degrees. Explicit `arcs: false`
  and omitted `arcs:` in Partdown 2 enforce the corresponding rack
  minimum. Explicit `arcs: true` accepts geometrically valid teeth
  under the arc-mode guards without the rack minimum. Partdown 3 omitted
  `arcs:` uses the inferred curved default outside the independently
  native-evidenced zero-cone spur regime below the rack limit, which
  uses the chordal construction and independent geometric validity
  guards.

### Topology and assembly

- Direction names use world normals. Right is +X, left is −X, front is −Y,
  back is +Y. A directional sketch uses the projected principal-plane
  coordinates. Its normal points out of the material. A blind pocket floor
  uses the far tool cap. A single support must resolve uniquely. Shell
  openings can combine distinct faces of the same feature.
- Grouped edge selectors test the two adjacent faces in both orders.
  Plus denotes a union. Vertical selects straight edges parallel to world Z.
  The existing convexity filter still excludes smooth transitions.
- Assembly `param` values accept CLI overrides. Static placement supports
  indexed copies, reflected frames, prismatic travel, local joint offsets
  and follower coordinates. A zero copy count disables that instance.
  The driver must precede its follower. Use a ratio for like coordinates,
  or signed length per turn to convert between degrees and distance.
  The declared configuration is evaluated once. Alternate poses do not
  drive a simulation. A spun frame set rotates both its origin and basis. An explicit `step:` angle in `frame ... = spin(place(...), count: N, step: A, about: z)` advances each successive frame by A about the principal world axis. `about:` and `step:` may be written in either order. The omitted step preserves the existing evenly spaced full circle. Count and angle typing and unique options apply. See [publisher evidence](../PROVENANCE.md#explicit-frame-spin-angle-steps-2027-01-02).
- Unsupported inputs still include font-dependent text profiles, thread
  shorthand without explicit drill geometry, many sculpt combinations,
  some near-face and named-side selectors, general closure constraints,
  and several rounding and shell configurations. Passing a build alone
  establishes neither geometric fidelity nor language-wide compatibility.

## Published geometry checks · 2026-12-25

The [public audit](public-audit.md) describes the pre-fix compiler at adfc2b4.

- **R040**. Two YZ nut-pocket designs establish hexagonal flats at ±v.
  The same phase applies in local coordinates on all sketch planes.
  The phase for other side counts remains inferred. Existing designs
  that compensated for the old default should review their explicit turn.
  See [#31](https://github.com/pzfreo/partup/issues/31).
- **Partial turns**. The outside corner STEP confirms negative world Y for
  a positive quarter-turn of a positive-X profile on XZ about local y.
  PartUp applies this rule in sketch coordinates on every plane and explicit
  frame. A positive quarter-turn about local +Y sends +X to the sketch normal.
  Reversing the axis or angle reverses the sweep. The same rule applies to cuts.
  Recheck models that compensated for the previous sign outside XZ.
  Full turns and axes other than local ±Y are unchanged.
  See [#36](https://github.com/pzfreo/partup/issues/36) and
  [#95](https://github.com/pzfreo/partup/issues/95).

### Separated cap bevels

If a simultaneous chamfer fails, a terminal union of a linear base start
and separated end caps can use the existing inset loft at the start.
This requires a single base profile without a bore, later parallel sweeps
clear of the bevel, and remote caps more than two setbacks from the start.
Mixed or filtered selections do not use this fallback.

### File dependencies and resource limits

- Both `stock = import("core.part")` and `opening = cut(import: "numerals.part")`
  accept a quoted sibling in place of a `use` alias. A subsequent `added = import("extra.part")` (or `import("extra.step")`) joins the imported solid into the running body under its local feature name. These read the child's
  defaults independently of overrides on aliases of the same file. A cut
  still accepts `origin: place(...)`. Quoted `.stl` stock uses the mesh loader.
- Nested solid imports and imported cutting tools resolve beside the original
  file. Each child receives its own argument overrides and declarations.
  The loader checks canonical paths, rejects cycles and permits 16 dependency
  levels and 1,024 sibling reads per evaluation. Declaration and geometry reads
  both use this budget. A missing `.part` can resolve to a sibling `.part.txt`.
- A part can have 1,024 history entries. Each sketch and each extrusion
  uses one, so 512 sketch/extrusion pairs fit. The 513th sketch is entry
  1,025. Other operations, late bindings and late tool declarations also
  consume entries. A finish expanded into multiple operations counts once
  per operation. Header declarations, frames, metadata and size checks do
  not consume entries. Profile elements inside a sketch are separate from
  the history count.
- For a sketch swept or cut along a helix, pitch must be positive and turns
  must be positive and finite. Fractional turns are allowed. Above 100
  turns the turn count times the total number of boundary segments across
  all regions and holes must fit within 1,024. A one-segment circle can
  therefore sweep 128 turns. A four-line rectangle can sweep 256. PartUp
  rejects excess work and nonfinite travel before building the sweep.
  The separate diameter-based wire coil still allows up to 100 turns.
  These budgets are PartUp implementation choices.
- A single interpolating spline that returns to its first sample does not
  specify periodic interpolation. PartUp requires a periodic curve for a
  one-segment loop and reports this limitation. Multiple spline segments
  interpolate independently and may have different curvature at joins.

A failed first cut on a full revolution with a revolution surface and no
secondary hole can retry with the stock seam rotated by 90 degrees.
Partial turns and already edited stock are excluded.

### Patterned cutters and placed drafts

A one-sided finite cut accepts a draft angle strictly between −90° and 90°. The entry profile includes the start offset. A circular section of entry radius r has radius r − h tan(angle) at depth h. Through cuts, two-sided cuts and intersections reject draft. A finite cut’s floor can select the intersection with a different feature’s sides. The selector still requires surviving edges.

A named imported cut retains its subtractive action when patterned or
mirrored. Each copy uses the positioned tool, including any part outside
the original stock. A single linear extrusion on a placed sketch can
use draft in either pull direction. The sketch plane stays neutral and
the pull follows its local normal. Two-sided draft and draft angles
with magnitude at least 90° remain unsupported.

### Shell witnesses and parallel geometry

- `shell(open:base.near([-3,0,2]),wall:1)` selects a unique planar
  face (bounded by lines, circular arcs, ellipses, or splines) on the named feature using a world-space point. The point must
  lie in its trimmed interior. Boundary points, duplicate openings and
  points in holes fail. Witnesses may be combined with named openings and may span multiple upstream features on the same solid (`open: base.bottom + top.top`).
- Both one-end and two-end open shells are supported on ruled/rounded lofts, smooth circular lofts, and continuous stacked `extrude + loft + extrude` chains (using exact meridian-normal insets on coaxial circular lofts and extending open cavity ends past the stock cap before subtraction).
- For two concentric circular loft sections of radii a and b separated
  by h, the inset is wall × hypot(h,b−a)/h. The floor thickness stays
  axial. This correction is specific to straight conical meridians.
- A convex polygon inset may discard redundant supports. A positive
  offset can remove a concave tangent round between straight edges once
  the offset reaches the radius. These fallback constructions require
  a single simple loop.
- For a single ellipse, an inset or drafted pull uses four piecewise
  quintic curves per section. Each quarter has 64 spans. Intermediate
  samples are checked against the analytic normal displacement. Inward
  displacement must stay below the minimum radius of curvature. Large
  or eccentric curves may exceed the interpolation budget.
- On a witnessed fillet following a circular loft cut, a common quarter
  turn of the section seams can avoid a periodic trim failure. The edge
  witnesses are resolved again on the rebuilt cut.
- Equal-radius fillets meeting on a convex, straight-edged solid can use
  the inward parallel planes of the selected faces. This fallback needs
  three incident planes per vertex, all shared edges between selected
  supports, perpendicular end faces and an unchanged inset incidence
  graph. It checks the sewn solid before accepting it.

## Spread and repeated seats

The [Jetson cover](../PROVENANCE.md#additional-public-pairs) establishes the staggered pitch and row offsets in one rounded rectangle. See [the runnable example](guide/partdown-2/reference/paths.md#filling-a-rectangular-field). PartUp treats the earlier named field as construction geometry. For width W, height H, step S and margin M it uses floor((W − 2M)/S) + 1 columns. Staggered rows have pitch P = S√3/2 and count 2 floor((H/2 − M)/P) + 1. Odd-index rows lose one column. Both axes centre on the field. Rectangular spacing uses the column rule on both axes. These count rules, centre clearance at rounded corners, unstaggered mode and enumeration order are implementation choices. Other field shapes and rotations remain unsupported.

Local drills on a repeated blind cut can resolve several complete coplanar circular floors when every centre has a unique containing disk. Frames anchored to that floor use the drill entry height. Split faces, missing matches and ambiguous sketch supports still fail. [Regression tests](../tests/spread.rs) check analytic volumes, STEP topology, centres and failure cases.

## STEP stock and localized edits

- Quoted sibling parts already work as stock and cutters. Native STEP import reads a solid sibling and treats an optional origin as a source attachment frame, like an imported cutter. This frame interpretation is inferred. The original round-trip test uses a rectangular frame of volume 432 mm³.
- The [published tray](https://github.com/avramce/switch-case-airtag-tray/tree/296ec1342782168dcbd7c2d1cb5787c9e107ad17/source) exceeds the native reader’s healing limit before any edit. Import remains unsupported for this file. The limit is unchanged.
- The working interpretation of shell exceptions is absolute inward thickness per retained planar wall. A local offset sweeps the selected side along its outward normal by the signed amount and clips that layer to a directional sketch prism. Path segments and polygon edges use zero-based source order, including clockwise outlines. On a loft the first section supplies edge identity. When moving a whole planar side would collapse another corner, a positive pad can use the space between two parallel planes. This requires outward projection, a unique source side and one selected face per mask region. PartUp rejects an exposed pad base. The default direction follows the sketch normal. A near witness should lie in the selected face. These interpretations are tested on original analytic examples and remain provisional.

## Small rotations and smooth rim transitions

These native constructions apply when the general boolean or finishing operation fails. They retain the existing kernel validation and tolerances.

- **Elliptical recess.** A placed copy of an axis-aligned ellipse, concentric and rotated in XY, can cut a blind recess from above. Equal radial distances occur on the two axis bisectors. Exact rational arcs between consecutive intersections bound the floor and the two remaining upper regions. The intact base joins them into one solid.
- **Adjacent spline walls.** A witnessed chamfer or fillet can cross a smooth join in a vertical prism. PartUp projects the ruled walls into the cap plane and checks that each trim is a cubic. Removing the redundant boundary must yield a single cubic spline with a simple knot. Reinserting the knot must reproduce both spans. The finish can then follow the wall across the original join. This case covers a single pair of cubic trims with straight sides and two unperforated caps.
- **Convex lens pocket.** Select both spline edges of a blind pocket in an XY rectangular plate. For two convex cubic arcs with sharp ends, the rolling section consists of a quarter circle along each wall and a horn torus sector at each tip. The offset rails use piecewise quintic Hermite interpolation, checked against the normal offset. Clearance to the plate edges and a positive straight wall height are required. This construction does not cover arbitrary concave spline chains.

### Imported cutters and selectors

A sibling tool used by `lid = cut(import:"cap.part")` contributes faces under the local name `lid`. A later chamfer can select a shared edge using `edges(lid,side)` or `edges(side,lid)`. Internal sibling feature names stay local to the sibling even if they match the caller’s names.

### Recessed bores, cap filters and dimensional expressions

A plain blind hole on a frame clears material outward to the exterior across any gaps. Its floor is one depth inward from the datum. This rule does not change stepped seats or ordinary cuts. The circular filter on a sum of extrusion caps selects incident circles, including inner rims. A bare length quotient such as `span/20` can denote a count when integral, while `span/2` can still denote a length. A bare rise divided by a length can form a slope. Unary `round` accepts scalar non-ties. Exact half-integers report an error pending evidence.

### Parallel sections and profile choices

Independent loft sketches may use parallel explicit frames with matching normals. Section order follows the signed projection of each origin onto the common axis. Face-supported sections and tilted normals remain unsupported. A placement can use a cap split into coplanar fragments with matching normals, including a point in a gap. Operations requiring one face still require a unique match.

An axis-aligned four-corner polygon can clip an ellipse in either winding. Rectangle subtraction retains the reversed ellipse arcs inside the rectangle and the straight intervals outside the opening. Indexed point literals use the same checked index for both coordinates. Sibling pairs expose components 0 and 1 through the existing scoped import evaluator.

### Spline constraints and stopped edge finishes

In mixed paths, `smooth:start`, `smooth:end` and `smooth:both` align the requested spline derivatives with adjoining straight runs, including a closing line. The interpolation keeps chord parameters and the endpoint speeds of the ordinary cubic. A requested spline-to-spline transition reports an error. Region operations can use a spline that advances strictly along one straight chord. General curved spline clipping remains unsupported.

For explicit edge sets such as `edges(near:[9,7,3])`, fillet and chamfer accept `run_on:false` at sharp stops. An unselected tangent or shallow continuation produces a diagnostic because the native finish could otherwise propagate.

### Named sides and scalloped bevels

For an extruded or cut profile—including contributing primitive profiles (`rect`, `polygon`, `path`, `slot`) combined via sketch booleans (`+`, `-`, `&`) or `round(...)` (**inferred** for joined-sketch provenance; #32)—use `edges(base.end, base.side(outline.left))`, `edges(body.side(rest.edge[1]), body.side(foot.top))`, or an indexed polygon/path member such as `base.side(outline.edge[0])` or `base.side(outline.seg[0])`. Segment provenance survives splitting and collinear merges on single-island contours while rejecting fully consumed sides, multi-island collisions, duplicated/patterned profile instances, and faces split by subsequent 3D cuts. The parser retains `hole(stock.side(edge[6]),...)` but evaluation diagnoses the unresolved drilling frame. No top-facing default is assumed.

A top bevel on a circular plate with disjoint scallops can be constructed from opposed cones when the ordinary edge construction fails. The radius of the parent disk decreases by the axial setback while each notch radius increases by the same amount. Overlapping expanded cutters and setbacks reaching the base are excluded from this construction.

### Complete turns and smooth prism joins

When a witnessed finish on the union of two complete turns fails, PartUp can rotate each starting meridian by half a turn about the same axis, rebuild the union and resolve the same world points. This retry excludes partial turns, extra edits and secondary holes. Upright chamfer contacts can cross two cubic spans when the prisms satisfy the existing C² join checks.

### Nested samples and brush diameters

A nested `plot` may supply the rows of a planar `skin` grid. Row and column variables are local to the sample expressions. The same planar grid checks apply as for literals. A ball accepts a scalar diameter, including a named length, or three diameters. Mesh sampling and the existing sculpt approximation warning are unchanged.

### Thread pilots and world offsets

`hole(..., thread: "M3"|"M4"|"M5"|"M6"|"M8"|"M10"|"M12")` cuts ISO 2306 metric coarse tapping-drill pilot diameters (`M3` -> 2.5 mm, `M4` -> 3.3 mm, `M5` -> 4.2 mm, `M6` -> 5.0 mm, `M8` -> 6.8 mm, `M10` -> 8.5 mm, all directly verified against publisher STEP files; `M12` -> 10.2 mm, inferred from the same ISO 2306 table for source-only evidence). PartUp stores the designation in `model.metadata.threads` under the feature name. STEP contains a plain cylindrical pilot; no helical thread or automatic thread PMI is emitted. Unverified thread designations still fail explicitly.

### Split-face disambiguation, horizontal edge selection, chunked spline sweeps, and cap-finish fallbacks

- **Multi-fragment planar faces**: On a single solid, if every surviving fragment of a named planar face is coplanar (same outward normal and offset within linear tolerance), sketches and subsequent extrusions/cuts resolve that unique support plane while `Topology::face` still rejects multi-fragment ambiguity and 2-solid splits remain errors. For `hole(feat.face, at: ...)` on a multi-fragment planar face, PartUp groups matching faces by support plane and selects the unique plane group whose trimmed faces contain every drill station (or, when parallel walls sharing the same outward normal on a single solid—such as a hollow tube's outer and inner cavity walls—all contain every station, selects the outermost wall along the outward normal). Single-solid `place(feat.<dir>, at: ...)` similarly records the outermost parallel planar extremity across all six cardinal directions and `start`/`end`.
- **`edges(feature, horizontal)`**: Selects edges belonging to `feature` that lie in horizontal (constant world-Z) planes (verified against published STEP geometry).
- **Long spatial spline sweeps**: When `springrep::sweep::along_curve` / `along_curve_with` hits its single-patch fit limit on a long multi-turn natural cubic `BSpline`, PartUp recursively splits the exact same `BSpline` at interior knots, propagates the exact end-cap frame across chunks, drops interior abutting caps, and sews the walls and outer caps into one validated solid.
- **Cap-finish fallbacks**: On linear extrusions, PartUp supports (1) overlapping-circle union cap fillets/chamfers by unioning individually blended cylinders when `R == ⋃ C_k` is verified strictly (verified against published STEP geometry), (2) pre-cut cap finish commutation (`blend(A) \ C`) when intervening pure subtractions clip the cap face inside the blend setback while still rejecting radii that do not fit on `A` itself (inferred from exact set difference), and (3) 45° planar/ruled NURBS cap chamfers on mixed line+spline vertical extrusions with sharp convex or reflex corners (derived from exact geometry). See `tests/public_scan_rules.rs` and `tests/thread_pilots.rs`.

`repeat(block,at:[[0,0,0],[5,0,2],[0,8,4]])` uses world translation offsets. The seed already exists, so a single zero offset adds no new copy. Duplicate offsets are rejected. As with counted patterns, a group must have one common Boolean operation.

### Finish witnesses and gear limits

A witness must lie on a unique surviving edge. Rounding adjacent edges can shorten the interval that accepts a witness. The wedge and turning rim tests cover simple cases only. Compound blend endpoints remain under investigation (#48 and #49). Polygonal gear profiles selected by `arcs: false` retain the rack-undercut guard, as does the Partdown 2 polygonal default. Omitted Partdown 3 zero-cone spur profiles below that limit use the independently evidenced conceptual chord polygons. Other omitted Partdown 3 profiles use the inferred curved default; explicit `arcs: true` selects the fitted circular form in either version.

### Mixed sculpt brushes

XY, XZ and YZ slabs can interleave with limb and ball brushes in the outer list, and `sculpt([...], detail: ...)` may omit `blend:` (defaulting to `0`, an inferred sharp union that preserves nominal dimensions) or supply `blend:` and `detail:` in either order. Each slab’s midplane is at zero before optional `turn: [rx, ry, rz]` (fixed-axis X, then Y, then Z rotation, inferred to match sculpt cut tools) and `at: [x, y, z]` translation, with optional `round:` (default `0`, at most half the thickness), `pair:`, and `blend:`, including exact 2D signed distance on elliptic slabs. PartUp samples the slab and brushes on the same grid. Reduce `detail` to study sampling error. A formula may return nested groups of slabs, balls and limbs. Arguments evaluate in the caller and the group body uses its captured bindings. A group translation `at:[x,y,z]` applies to the combined children before any group reflection. Nested translations add. For example, `let pad=formula(z,is:group([slab(rect(6,4),2,on:xy,round:0)],at:[0,0,z]))` places a 48 mm³ pad with `pad(3)`. See tests/mixed_sculpt.rs for the volume and first moments of translated groups. Each group folds the smooth union in source order with its blend as the child default. Explicit child blends override it. The group joins its parent with its own blend. PartUp interprets `pair:true` as the union of the entire brush or group and its reflection through YZ before blending into the parent. These are inferred conventions. Only zero blend guarantees order independence. Nested pairing and grouped raises remain unsupported.

A sculpt `group` may specify a single-axis `turn: [rx, ry, rz]` and optional `at`. The group evaluates its existing child field at the inverse rigidly transformed point, rotating about the group-local origin and then translating. The group blend and ordered child operations are preserved. This convention is independently inferred from pinned public clock and furniture sources. Nonzero multi-axis turns, a rotated group with `pair:true`, and paired descendants of a rotated group remain unsupported with located diagnostics. An unrotated outer group can pair a previously rotated child using the existing outer reflection of the resulting local field.

A closed sampled surface is partitioned into edge-connected oriented material sheets and separately owned inward cavity shells. A completely separated component, including material inside a closed cavity, remains a distinct solid. Unresolved nonmanifold sample connectivity gives a located sampling-detail diagnostic. The shape continues to approximate the existing sampled field; reduce detail to evaluate features below the grid spacing. See the [independent mesh topology controls](../PROVENANCE.md#sampled-surface-material-and-void-shell-ownership-2027-01-01).

A sampled slab may use a closed planar outline containing the existing cubic spline and line or arc profile segments. Each exact cubic span is subdivided into chords with a bounded error relative to local curve size and requested sampling detail. Slab extents include that error before transforms. Existing inferred spline interpolation, outline crossing checks, placement, rounding and blending rules apply. Unsupported rational or higher-degree spline segments and unresolvable subdivision produce a diagnostic. The publisher evidence is source-only. See the [pinned spline slab sources and mathematics](../PROVENANCE.md#closed-spline-sampled-slab-outlines-2027-01-01).

An outer sculpt cut subtracts rectangular slabs in list order. PartUp interprets each XY box as centred at the local origin, rotated about fixed X, Y and Z in that order, then translated to `at`. Pairing reflects the placed tool across YZ. The cut blend smooths the difference against the running field. These transform and smoothing rules are inferred. They do not establish how a slab could be rounded beyond half its thickness. The torso example in #52 requests 3 mm on a 5 mm slab and still fails that check. The numerical grid limit remains in effect. The arms and jaw designs in #52 build. After a brush sculpt, independent linear extrusions on XY, XZ and YZ extend the sampling grid in all three dimensions. They are added in source order with no smoothing at the join. As with other sampled operations, inspect small details at the chosen spacing. A slab with no interior grid sample is an error.

An outer `cut(ball(...), blend:0)`, `cut(limb(...), blend:0)` or `cut(slab(...), blend:0)` subtracts a direct sharp brush in list order. The cut blend may be omitted where the surrounding sculpt explicitly evaluates to zero. The slab cutter scope is rectangular or circular outlines with the existing slab placement options. The existing paired-brush convention also applies. Positive or unestablished inherited cut blend, grouped cutter subtraction, and raised cutters remain diagnosed. Sharp sampled cuts may use finer spacing than requested to cover small cutters or independently provable clearances, with bounded retries and the existing voxel resource limit. Remote or redundant circular cutters retain the geometry of the preceding material. An unresolved cut intersection or nonmanifold sampled boundary yields a located diagnostic. As with all sampled fields, verify critical dimensions at smaller detail. See [source scope and independent mathematics](../PROVENANCE.md#sharp-single-brush-sculpt-cuts-explicit-zero-scope-2027-01-01).

An explicit list such as `at:[spots[0],spots[1]]` selects individual points by zero-based index. A list of bare array names followed by an index still selects a whole array.

Colour declarations accept a feature's `near([x,y,z])` target (#53). The IR stores the evaluated world point in millimetres by targeted declaration and target index. PartUp checks feature names and coordinates. It makes no face selection for colour and emits no STEP face styling.

### Crossed sketch boundaries

When a single sketch outline fails the simplicity check, PartUp reports `invalid input` for a strict interior crossing between two lines, a line and a circular arc, or arcs on distinct circles. For distinct circles, PartUp checks both ends of the common chord against both finite arcs. The chord must be transverse and the intersection must lie clear of the endpoints of both segments. For two arcs on the same circle, a shared angular interval longer than twice the linear tolerance also proves invalid input. The reported point lies inside the overlap.

For shallow crossings, each finite arc must also pass from strictly inside to strictly outside the other circle or vice versa. Both radial gaps must exceed the kernel linear tolerance. Tangencies, near contacts and unresolved cases retain the kernel diagnostic. Both categories fail the build without writing a solid. In JSON, both retain the model error code. The message distinguishes `invalid input:` from `unsupported:`.

### Straight spline stations and ruled loft rims

A path made entirely of lines and unconstrained spline runs whose samples advance strictly along their chords uses the ordinary polygon construction. Adjacent collinear edges merge before drafting or revolving. The rule does not flatten a curved spline. Drafting a genuinely curved spline face remains unsupported.

PartUp can finish a witnessed cap rim split across two parabolic loft faces on a centred cut with parallel side planes. The join requires aligned rulings and matching quadratic sections over the full clipped width. PartUp checks the reconstructed stock, retains the original face names, and resolves the witness again. A shared tangent alone is insufficient. Other lofts still use the existing finish operations.

### Surface cuts, curved skins, and Partdown 3 tubes

`cut(surface: net, toward: [0,0,1])` and `skin(net, thick: ...)` accept both planar parallelogram grids (lowered to exact analytic planes) and smooth non-planar rectangular grids (interpolated with an inferred clamped not-a-knot tensor-product B-spline surface of degree `min(3, n-1)` per axis, exact for polynomials up to degree 3, with averaged chord-length fallback for strongly non-uniform sample spacing). `cut(surface: ...)` removes the side indicated by `toward` and rejects zero, tangent, or turning-back cut directions, while degenerate or folded grids remain errors. Partdown 3 `skin` offsets from the sampled surface along `−t normalize(U × V)` (matching `side: inside`), and Partdown 2 centres the thickness symmetrically across the surface.

Partdown 3 supports both positional and named spatial spline paths for `tube`. Partdown 2 still requires `along:`. Both use chord-length-parameterized `C²` natural cubic B-spline interpolation (`S''(t_0) = S''(t_n) = 0`, evidenced in Partdown 2 and inferred for Partdown 3) while inward wall calculation is unchanged.

### Ellipse unions

Sketch addition joins an axis-aligned ellipse to an axis-aligned rectangle in either order. Intersections split both boundaries. Only the parts outside the other operand survive. Equally sized axes work as well. The operation does not extend to arbitrary pairs of ellipses.

### Lettering

PartUp supports centred, baseline-anchored text with a length for cap height. The [lettering reference](guide/partdown-2/reference/profiles.md#raised-and-engraved-lettering) details the two bundled faces. These font choices, cap metric and spacing are PartUp conventions. Direct sketch text retains its literal and face in `model.metadata.lettering`. STEP represents the resulting geometry. Curved strokes are subdivided into straight chords with at most two design units of deviation from the original quadratic (1493 units per capital H). The profile does not add support for wrapping arbitrary lettering onto curved surfaces.

### Lip witness investigation

In [#48](https://github.com/pzfreo/partup/issues/48), the upper lip ends at the rail gap before either round. On the positive side the sloping plane gives x = 46 − y tan(8°) + z − 11.5. At y = −13.5 the gap ends at x = 46.6, so the edge spans z = 9.9 to 10.20269873 mm. The root and knee rounds preserve those limits. At y = 2.5 the interval starts at 9.9 and ends at 11.5 before and after the root round, then 11.03233814 after the knee round. Reflection gives the same intervals on the opposite lips.

The specified z = 10.7 is on the lower edges only. The upper points are on the sloping face beyond the gap edge. Selecting the closest edge would change the operation and can select a knee boundary after rounding. PartUp continues to require a unique edge through the witness. The separate gap regression checks the finite interval and rejects a point on its extension.

### Compound blend limits

PartUp can round the complete wall rim or both rims of a 45° chamfer on the first extrusion. The cross-section must be one convex contour of tangent lines and arcs. It checks the selected edges against both actual rims before building planes, cylinders, cones and toroidal patches. Each round of radius *r* consumes *r* tan(π/8) along the bevel. The two trims must leave positive clearance. Tight bends requiring horn or spindle tori are outside this construction.

The [#49](https://github.com/pzfreo/partup/issues/49) feature bisections found three remaining stops on 25 December 2026. Each preceding prefix built as one solid and passed the native solid check after STEP readback.

| Part | Last successful operation | First failing operation | Remaining geometry |
| --- | --- | --- | --- |
| Pod shell | Eye round (line 39) | Round on lug ends (40) | Miter beside a cylindrical wall |
| Cord anchor | Eye round (33) | Round on lug ends (34) | Turning chain and vanishing contact |
| Rear mount | Bed bevel (23) | Round on bevel edges (24) | Multiple faces meeting at the end of a rolling fillet |

For `edges(feature)`, a straight seam between planar, cylindrical or conical faces with the same outward normal has no corner to round. Each surface has a constant normal along that line. Whole-feature selection omits those seams and still requires at least one edge. Explicit point selection retains its usual checks.

Simple turning rims and trihedral corners have independent tests in tests/finish_controls.rs. They do not cover these compound cases.

### General `spread(...)` fields and SVG 2D profile import (#53)

`spread(field, step: S[, margin: M][, stagger: true|false][, center: [x, y]])` accepts any closed planar sketch profile expression (named construction region, inline `rect`/`circle`/`polygon`, formula call, or boolean region with holes), with options in any order (`margin` defaults to `0`, `stagger` defaults to `false`; **inferred** for general shapes and omitted options). Candidates are clipped by exact boundary clearance `>= margin` (`distance <= 1e-9 || contains(p)` when `margin == 0`). When `center:` is given, the lattice phase locks to that anchor; otherwise the lattice centres on the field's exact bounding box using the existing column/staggered-row rules. PartUp caps each axis at 1,024 candidate positions, candidate × segment count at 1,048,576, and output count at 1,024. The unconfirmed `jitter:` option is rejected explicitly. See `tests/spread.rs`.

Sketch `import("file.svg"[, width: W][, height: H][, at: [x, y]][, turn: A])` (**inferred** for `viewBox`/Y-flip/fill-rule semantics) imports closed geometric SVG elements (`<rect>` with optional `rx`/`ry`, `<circle>`, `<ellipse>`, `<polygon>`, closed `<polyline>`, and `<path>` with `M/L/H/V/C/S/Q/T/A/Z`, nested `<g transform="...">`, inline `style="..."` cascading over presentation attributes, and `evenodd`/`nonzero` compound-path holes/overlaps) from a sibling `.svg` file, honouring sibling-path restrictions, `--max-import-bytes`, and XXE/complexity guards. Reference bounds use `<svg viewBox>`, then `<svg width/height>` (96 CSS px/in), then tight shape bounds; artwork is centred at `at` (default `[0, 0]`) with SVG's Y-down axis flipped to sketch `+Y` (when both `width:` and `height:` are omitted, explicit physical `mm`/`cm`/`in`/`pt`/`pc` dimensions on `<svg>` are honoured, otherwise 1 user unit = 1 mm). Lines and uniformly scaled circular arcs remain exact `Geom::Line`/`Geom::Arc`; Beziers and ellipses flatten adaptively in physical millimetres. `<style>` CSS class selectors are not evaluated, and visible unsupported elements (`<text>`, `<image>`, `<use>`, nested `<svg>`, open `<line>`/`<polyline>`) and empty SVGs fail explicitly. See `tests/svg_import.rs`.

### Two-distance bevels (Partdown 3 preview)

For `chamfer(edges(...),[a,b],along:block.top)`, PartUp sets back a on the named cap and b on the other incident face. This convention is provisional. The cap must identify exactly one current face shared by all selected edges. A single selector can pick a full rim or an individual edge. Missing, unrelated or ambiguous caps fail. The two-distance call has no equal-distance fallback. See the [example and limits](guide/partdown-3/index.md#two-distance-chamfers).

### Closed shells (Partdown 3 preview)

The [wall-only form](guide/partdown-3/index.md#closed-shells) applies the existing inward shell operation to current stock with no openings. The resulting body count must be unchanged, with a new closed cavity on each solid. An offset that consumes its cavity fails. The Partdown 2 opening requirement and wall exception syntax are unchanged.

### Finished caps and tangent endpoints

A shell point on the immediately preceding edge finish selects from its finished body, including inherited caps. Earlier feature references keep their provenance filter. Trims, holes and boundary checks still apply. A circular bend can consume an entire straight segment, including the last. The sweep omits a zero-length line. When decimal station subtraction and setback arithmetic leave a residual of either sign within floating-point roundoff, PartUp treats it as zero. Larger overruns still fail. See [the decimal and crossing controls](../tests/evidence_controls.rs). See [the independent controls](../tests/parallels.rs).

### Circular tracks (#53)

`frame rail = track(race)` stores the original principal-plane circle in `model.metadata.tracks["rail"]`. The entry records the sketch name, world centre in mm, plane normal and radius in mm. A later cut or chamfer does not redefine the track. A track has no fixed pose. Using it as a static sketch or joint frame fails. Noncircular profiles and moving follower constraints are outside this subset. STEP export omits the track.

### Partdown 2 audit checklist

[Issue #53](https://github.com/pzfreo/partup/issues/53) links the source leads. These results describe independent controls in this repository. A passing control covers only the stated operation. It does not certify every operation in the linked design.

| Form | Verified scope and regression file |
| --- | --- |
| Cut floor against stock sides | A blind groove open at both ends exposes straight floor edges at the stock boundary in either direction. See `tests/public_forms.rs`. |
| Track frame | A circle on a principal plane supplies a world-space locus. See `tests/public_forms.rs`. |
| Solid repeat | Explicit inline or `let`-named 3D world offsets translate the seed. See `tests/solid_offsets.rs`. |
| Spread | Inline or named closed planar fields (rects, circles, polygons, holed booleans), optional `margin` (default `0`) and `stagger` (default `false`), and anchored `center:` placement (`jitter:` rejected). See `tests/spread.rs`. |
| SVG profile import | Sibling `.svg` closed shapes (`rect`, `circle`, `ellipse`, `polygon`, `path`, compound `evenodd`/`nonzero` holes, transforms) with `width:`, `height:`, `at:`, `turn:` (**inferred**). See `tests/svg_import.rs`. |
| Named side offset | A bounded mask can pad a planar loft side. See `tests/named_sides.rs`. |
| Draft cut | One-sided finite circular cuts follow the frustum volume law. See `tests/public_forms.rs`. |
| Symmetric through cut | A stock-spanning cut works from an off-centre or tilted plane. See `tests/public_forms.rs`. |
| Quoted import tool | A sibling part can cut stock. Parent traversal fails. See `tests/public_forms.rs`. |
| Skin | Planar parallelograms (including unequal station spacing) lower to exact planes; smooth non-planar grids use clamped not-a-knot B-spline interpolation. See `tests/grid_tubes.rs`. |
| Face colour | The IR preserves the feature and evaluated world point. See `tests/m7.rs`. |

The [read-only follow-up](../PROVENANCE.md#public-evidence-recheck-2026-12-26) confirmed that the linked V2 face plate has a warped grid. The planar control does not cover it. The following forms still need evidence before the compiler can give them a reliable meaning.

| Form | Missing rule or control |
| --- | --- |
| Clipped spline region | A verified intersection rule for a spline and a rectangle |
| Spline in a stroke | A parallel curve with measured width through a bend and defined end caps |
| Indexed counterbore floor | Which step the index denotes and the resulting frame origin and normal |
| Wrapped cut | Mapping and depth direction on the observed revolved support |
| Rides closure | How the stated radius relates to contact and travel at a specified pose |

### Bevel ridges on stepped plates

A 45° chamfer around the end of a stepped plate creates short diagonal ridges. Select one by a point on it, or use `fillet(edges(bevel),r)` for the sharp ridges shared by chamfer faces. A line between tangent faces contributes no ridge.

PartUp can now round an isolated straight ridge between two planar chamfer faces even when the far end meets two different walls. Each wall must be perpendicular to the cap. The ball centre travels along the intersection of the two offset planes, outside the stock at an inward corner and inside at an outward corner. The cap trims the cylinder in one ellipse arc. The two wall trims meet on the wall intersection. The construction rejects consumed contact edges, conflicting endpoints and invalid shells.

In the independent stepped plate in `tests/finish_controls.rs`, the inset ridge follows (7+h,14+h,h) from h=0 to h=2. A radius r places each tangent line r/√2 away on the horizontal slice. The wall junction moves by r(√2−√1.5) towards the cap at the inward corner and away at the outward corner. Both orientations are checked after STEP readback.

The rear mount in [#49](https://github.com/pzfreo/partup/issues/49) still includes a curved support. The other reductions involve a cylindrical wall beside a miter and a chain that loses contact at a rounded foot.

### Static assembly checks, multi-pose activation, sweeps, and component PMI (#104, #311, #312)

Both language versions support [collision and clearance checks](guide/partdown-2/reference/assemblies.md#static-assembly-checks). Checks run once all joints in this assembly have been solved. `no_collisions()` reports all colliding leaf component pairs (including qualified leaf paths across nested `.asm` subassemblies such as `sub.arm`) together with 3D overlap AABBs and midpoints, while `clearance(a, b) >= gap` accepts either a nested assembly id or a qualified leaf path. Partdown 2 accepts `check no_collisions(sweep: [])` for fixed direct-part assemblies. Partdown 3 also accepts this spelling (all bounded movable driver joints, or the active pose when none exist) and bounded kinematic sweeps `check no_collisions(sweep: [joint])` / `check no_collisions(sweep: [joint: lo..hi, ...])` across declared movable driver joints (sampling endpoints and uniform interior positions on a bounded grid of up to 256 poses, recomputing dependent `follows:` followers and helical `pitch` travel, verifying `pin_slot` closures, and reporting the first failing coordinate).

Declared `pose`s are retained in the assembly model, contract, and `partup info --json`, and can be activated via `--pose NAME` (`check`, `build`, `render`, `inspect`, `--watch`, and session/MCP `pose`), verified across default + all declared poses via `check --pose all` or session/MCP `check_poses: true`, or swept across bounded driver joints via session/MCP `sweep_steps` (`2..=128`) without recompiling child parts. Component `.part` files carrying semantic PMI (`datum`, `tolerance`) are allowed inside assemblies; exporting the assembly to AP214 STEP or STL emits a non-fatal warning that component-level PMI is retained in the IR only and omitted from assembly export.

PartUp interprets touching as zero clearance, accepts equality and rejects shared material even at zero required clearance. Negative thresholds, missing or disabled components, and self-comparisons are errors. Indexed copies are separate instances. Sampling densities and multi-pose activation are PartUp tooling interpretations built on the declared joint limits and follower rules.

### Foot rounds beside transverse bores (#105)

A rolling ball can touch a drilled rim where the cylindrical wall has ended. A periodic seam through the contact interval can prevent the native kernel from joining the trim loops. For a point-selected fillet immediately after a transverse solid circular tube cut (`cut(along: ..., d: ...)`, `cut(import: ...)`, or experimental `difference` with a straight tube), PartUp can reconstruct the tool with its seam a quarter turn away. It keeps the axis, endpoints, diameter and stock fixed, repeats the subtraction, resolves the selection again and runs the same fillet and validity checks. Failure preserves the original diagnostic.

For a 9 mm post radius, bore bottom 1 mm above the plate and 2 mm foot radius, the ball at the mouth has centre (9+√3,0,2) mm. Its contact with the rim lies at (9,0,1) mm. Raising the bore bottom to 3 mm restores ordinary contact at (9,0,2) mm. The independent test in `tests/finish_controls.rs` checks both mouths and casts rays through the exported solid.

### Partdown 3 skin placement

[The preview guide](guide/partdown-3/index.md#skin-samples-and-thickness) describes the version-specific placement. A supported Partdown 3 grid lies on the exposed face. With increasing outer and inner directions U and V, the opposite surface moves by −t normalize(U × V). An independent corner check corroborates this index order for one published Partdown 3 design. Partdown 2 continues to centre the panel symmetrically across the grid. Non-planar rectangular grids use inferred clamped not-a-knot tensor-product B-spline interpolation (`src/step/skin.rs`) while planar parallelograms keep exact analytic faces.

### Rigid placement of imported STEP in Partdown 2

[Two published designs](../PROVENANCE.md#partdown-2-rigid-step-placement-2026-12-26) use a placed import. PartUp reads `origin` as a **source frame**. With origin o and orthonormal columns R = [x, z × x, z], a source point p becomes Rᵀ(p − o). To request an active move p ↦ A p + t, supply R = Aᵀ and o = −Aᵀt. To undo that move on a second import, supply R = A and o = t. Both frames must be right-handed.

A STEP round trip can check rigid geometry if the intermediate solid is tested against the requested move and the final solid against the original. An inverse alone could cancel a mistaken convention. This exercise crosses file boundaries and makes no promise about feature history, entity numbers or assembly metadata. It cannot establish support for a native move operation, scaling or mirroring.

### Assembly relationships

In `joint crank = revolute(hub.tip, lever.pivot, motor:hub)`, the motor identifies the placed parent component. PartUp records both components under the joint name. The angle still comes from the normal revolute pose. No torque, speed or motion is inferred. Other motor locations, joint types and combinations with `follows` are unsupported.

`fit fastening = threaded(screws, housing)` records a fastener and recipient. Both must resolve to distinct component uses. A group name covers its active copies, and an index selects a placed copy. This declaration neither cuts a pilot nor certifies mating dimensions. No diameter, pitch or engagement depth is inferred. Use an explicit diameter when a pilot default is unknown.

`close guide = pin_slot(rail.track, peg.axis_ref, same_way:true)` checks the pose determined by the joints. The slot frame's X axis follows the straight centreline and its origin projects between the two end centres. The pin frame's Z axis must coincide with a full external cylindrical surface's axis. The two Z directions must agree for `true` and oppose for `false`. Supply the flag explicitly. Both endpoint frames must belong to separate placed components.

PartUp recognises a through slot with two straight walls and two semicircular ends joining the same pair of parallel faces. The pin must overlap the plate axially and stay on the centreline. Beyond an end centre the extra travel is at most the slot radius minus the pin radius. For example, a Ø3 pin in a 4 mm wide slot with ends at ±5 mm can reach ±5.5 mm. These are static checks. They do not position disconnected components, solve a mechanism, animate motion or check unrelated collisions. Ambiguous geometry and unsupported slots fail explicitly.

Rust callers can inspect `Assembly.relationships` by declaration name, including qualified names in nested assemblies. The flat STEP snapshot carries geometry only. See [the original controls](https://github.com/pzfreo/partup/blob/main/tests/relationships.rs).

### Supported outlines and drilling witnesses

In a sketch on the unmodified cap of the first linear extrusion, `mark = band & outline()` clips a region to the cap in sketch coordinates. The section must have one boundary of lines and circular arcs or be a disk. A matching principal face such as `front` on an XZ extrusion also works. A side wall, previously edited stock, islands or holes need separate projection or loop-selection rules and give an error.

For `hole(base.top.near([-8,0,5]), at:[[-6,3],[-6,-3]], d:2)` and directional faces such as `hole(boss.right.near([5,2,4]), at:[0,0], d:2)`, the 3D witness must be inside the named face on the solid immediately before drilling. The point selects a single surviving planar fragment (including split caps or walls) while `at:` remains the separate drilling coordinate in that face's plane. All drilling centres must project onto the interior of that same fragment. Edges, witnesses away from the surface, mismatched face roles, and patterns spanning fragments fail. The check applies to `top`, `bottom`, `start`, `end`, `right`, `left`, `front`, and `back`.

`hole(feature.near([x,y,z]), at: ..., d: ...)` and `hole(feature.floor.near([x,y,z]), at: ..., d: ...)` resolve the witness on the current solid to a principal planar face of the named feature (or the terminal floor of a blind linear cut). The point chooses the entry plane. Every projected drill centre must be interior to a coplanar fragment of that feature with the same outward normal; the pattern may span separately trimmed, coplanar fragments. Local pairs use the existing principal face orientation, and world triples project orthogonally to the selected entry plane. The same depth, pattern and countersink/counterbore rules apply. Off-surface or edge witnesses, curved or oblique support planes, wrong-feature centres and centres in gaps fail with diagnostics. See [public evidence](../PROVENANCE.md#direct-planar-hole-witnesses-and-coplanar-patterns-2027-01-01).

For [Partdown 3 hole entry](guide/partdown-3/index.md#select-the-entry-side-of-a-hole) on an ascending XY extrusion, the bottom frame reverses the second local coordinate and the top frame preserves it.

For [Partdown 3 outer rims after a pocket cut](guide/partdown-3/index.md#named-outer-rims-after-a-pocket-cut), a downward `xz` extrusion (`down: true`) followed by a blind pocket keeps the original extrusion's `sides` group distinct from the pocket's side walls, so separate `chamfer(edges(body.start, body.sides), ...)` and `chamfer(edges(body.end, body.sides), ...)` operations bevel only the `start` (`y = 0`) and `end` outer rims while leaving the pocket opening sharp. See `tests/versions.rs`.

The [independent tests](https://github.com/pzfreo/partup/blob/main/tests/support_outline.rs) integrate a band across a triangle, repeat the integral with corner rounds and measure two cylindrical bores on a grooved deck after STEP transfer.

### Straight ribs

`gusset = rib([[1,6],[7,-2]], on:yz(2), thickness:2)` adds a brace between two perpendicular planar faces. The segment uses plane coordinates. Thickness is centred on the specified plane. The exposed diagonal stops at stock or at a line perpendicular to the segment through each end. For a wall at local X = 0 and a floor at local Y = 0 the example reaches the wall at 5.25 mm and the floor at 5.5 mm. Its added volume is 38.25 mm³.

PartUp checks for a unique inside corner with two clear contact strips. Use a principal plane normal to the corner edge. The whole thickness must fit strictly inside the edge span. Oblique walls, interrupted contacts, unsupported trims and ambiguous corners give errors. Circular trims use conservative bounding boxes. See [the bracket tests](https://github.com/pzfreo/partup/blob/main/tests/ribs.rs).

### Point-grid sewing

The [reported solid form](language-audit.md#point-grid-sewing) `sew([rings])` remains unsupported. Keep it separate from `cut(sew: ...)` and STEP import options. The reported calls provide no numerical construction rule.

### Closed `spline(plot(...))` sections

`spline(plot(...))` (inline or bound via `let pts = plot(...)`) interprets its cyclic 2D stations as a closed periodic centripetal (`α = 0.5`) C² cubic spline, split into two smooth clamped cubic B-spline edges for loft and sweep profiles. The plot must have at least three distinct cyclic stations and must not repeat its first point at the end (repeated endpoints fail explicitly). Unconstrained four-station open `spline(...)` runs — both inside `path(..., spline(...))` and as a four-point standalone `spline([[...]])` outline — use centripetal (`α = 0.5`) not-a-knot cubic interpolation; longer open lists and `smooth:`-constrained runs keep their existing Bessel interpolation rules. See `tests/profile_forms.rs`.

### Equal-section ruled lofts

When a ruled `loft([...])` repeats an identical section on parallel frames translated monotonically along their shared normal, PartUp lowers it directly to an exact analytic extrusion (preserving `start`, `end`, and `side` face names) so curved corners stay exact cylinders rather than rational ruled NURBS patches. On multi-section ruled lofts with identical collinear interior sections, strictly redundant interior stations are dropped before skinning. This preserves exact surface area across Boolean unions and STEP round-trips. See `tests/profile_forms.rs`.

### Imported overlaps, point-apex loft cuts, and partial revolved cuts

- `cut(import: tool, outside: true)` intersects the current stock with an imported Partdown part (`use` alias or quoted sibling filename, optionally combined with `origin: place(...)`), retaining the overlap and reporting `boolean removed all material` when the terminal intersection is empty (zero-volume contact or disjoint gap; an intermediate empty intersection may feed a later additive sweep or import). `outside: false` (default) subtracts the tool under regularized Boolean semantics, leaving the stock unchanged when the overlap has zero volume (#194). A subsequent additive `import("b.part")` / `import(alias)` / `import("b.step")` unions the imported solid into existing stock (#193).
- `cut(loft: [section], to: [x, y, z])` and `cut(loft: [section], to: [x, y, z], outside: true)` build a ruled single-section pyramid/cone to a world-space 3D apex (on principal or inclined `place(...)` frames) and either subtract it from or intersect it with the stock. The section must have no holes and the apex must lie strictly off the section plane. Multi-section `cut(loft: [s0, s1, ...], outside: true)` is also supported.
- Partial revolved cuts `cut(sketch, axis: ..., angle: ..., outside: true)` support major sweeps (> 180°) on both principal and placed rotated sketches, retaining the swept sector (`outside: true`) or subtracting it (default).
- `spin(bore, count: n, about: axis)` repeats named subtractive depth cuts (including cuts traversing separated lugs/walls) with `count` including the original station.
- A convex single planar outline with tangent convex circular corner arcs can be inset past or exactly to a corner radius. Each collapsed arc is replaced by the intersection of its two shifted straight supports; surviving arcs retain their concentric reduced radius. The restricted local construction preserves positive carrier spans and rejects unsupported mixed concave or consumed contours. Existing ordinary inset behavior remains.

- `round(profile, r)` retains the requested radius wherever the existing tangent construction succeeds. An isolated conflicting pair sharing a straight edge can use the greatest common radius on an inferred decimal lattice with strictly positive tangent remainder, while all other requested corners retain their original radius. Independently matched examples establish a 0.1 mm lattice for equal-radius feasibility bounds strictly between 1 and 10 mm (including feasible radii of exactly 1 mm); outside this demonstrated decade, the established 0.01 mm behavior is retained. Exact-touch uncertainty is assessed when choosing a reduced radius on the applicable lattice. A feasible explicitly requested radius, including a valid semicircular fillet, remains unchanged. This is independently evidenced for line/line and external line/circle local joins. Multiple independent conflicting pairs may each use that radius rule when every other carrier retains ordered requested trims and the filled region is simple. A linked component of exactly two straight carriers sharing one convex corner, with external concave joins to the same circle on both outer ends, first fixes the uniquely smaller equal-radius pair and solves the remaining neighbor with that shared radius held. Equal-priority and exact-touch ties, longer or other linked graphs, and unsupported carrier branches retain the original diagnostic. This local ordering is inferred from the matched hip product. The 0.1 mm lattice is independently established for equal-radius pairs only; the asymmetric held-corner successor retains the previously established 0.01 mm behavior. See the [pinned local-radius evidence](../PROVENANCE.md#isolated-shared-line-sketch-rounding-constraints-2027-01-01).
- Signed 2D sketch offsets `offset(shape, d)` preserve concentric convex arcs (`r -> r + d`) and round sharp reentrant corners into circular arcs of radius `|d|` centered at the corner.
- On `bottom` caps (including Partdown 3 `hole(base.bottom.near(...), ...)`), local Y is negated while local X is preserved. See `tests/public_forms.rs` and `tests/support_outline.rs`.

### Exterior line-contact unions

When an additive union (e.g. a later `extrude`, `tube`, `import("b.part")`, or experimental `union(a, b)`) combines individually valid solids that touch only externally along a zero-area line or point (`Meeting::Touching` with `area(union) == area(a) + area(b)` and `volume(union) == volume(a) + volume(b)`) and the Boolean union introduces a retraced planar inner wire, PartUp preserves the closed shells directly so the exported STEP contains no self-intersecting trimming wires and retains exact total volume and area. Re-importing such multi-solid STEP files (`import("pair.step")`) likewise preserves the clean non-overlapping shells without re-introducing retraced planar slit wires (`src/step.rs::read_step_part`). Enclosed cylindrical cavities tangent along one or more generator lines to the planar walls of a convex polyhedron (with both end caps strictly inside the polyhedron and exact volume/area conservation) are exported as `BREP_WITH_VOIDS` (`src/step/cavity.rs`) with zero retraced planar inner wires and survive STEP round-trip re-import. Chained exterior line-contact unions and follow-on cuts touching one shell work on the preserved multi-shell body; follow-on features after an unrepaired slit remain rejected. See `tests/m6.rs`.

### Design-stated checks and post-build audit

- Parts accept `check size.x|y|z <= <length>` and `check min_wall >= <length>`. Assemblies accept `check no_collisions()` and `check clearance(a, b) >= <length>`.
- `partup check` evaluates every declared check (and optional CLI `--min-wall MM`, `--max-solids N`, `--audit` checks) without short-circuiting, reporting each check's pass/fail status, measured value, limit, and source line/column in human output and `--json` (`checks[]`). `partup build` continues to reject any failing declared check with `E_MODEL`.
- `partup audit <FILE.part | FILE.asm | FILE.step>` reports non-fatal warnings (or exits non-zero with `--strict`) for B-rep validity issues, self-intersections, open mesh edges, non-manifold mesh edges and vertices, untriangulated or fine-tessellation-failed faces, edge/corner gaps, disconnected solids, sliver faces, tiny or self-intersecting fillets, vanished finishes, and thin walls, with 3D `location_mm`, `bbox_mm`, `faces`, and `edges`. `partup build --verify` runs round-trip STEP readback and strict B-rep/mesh validity auditing on the exported STEP (`valid_step`). `partup heal <INPUT.step> -o <OUTPUT.step>` provides opt-in STEP healing (standard healing, open-shell sewing within `--tolerance`, and targeted local cleanup guarded by `--max-move`) with before/after round-trip audit reports. STEP and STL imports are unlimited in size by default and can be capped explicitly with `--max-import-bytes <N>` or `CompileOptions::max_import_bytes`. See `src/audit.rs`, `src/heal.rs`, and `tests/step_heal_audit.rs`.

### Incremental prefix compilation

`partup::IncrementalCache` caches built feature-prefix checkpoints `(LanguageVersion, first, hole, following[..k])` across successive edits in long-lived Rust workflows (`compile`, `compile_at`, `compile_report`, `compile_at_report`), bounded by entry count (`DEFAULT_MAX_ENTRIES = 64`) and approximate retained memory (`DEFAULT_MAX_BYTES = 64 MiB`) with LRU eviction. Every hit checks exact resolved IR equality (parameters, language version, sibling imports, placements, feature names, required `named` operands, and terminal vs. non-terminal fallback scope isolation) and falls back to a fresh build on sculpt/limb/mesh stocks or whenever equivalence is uncertain. `IncrementalCache::last_stats()` reports `BuildStats` (`total_steps`, `reused_steps`, `executed_steps`, `support_cache_hits`, `support_cache_misses`, `fallback_fresh`, `cache_entries`, `retained_bytes`). See `src/cache.rs` and `tests/incremental.rs`.

### Mitered pocket-rim fillets on convex cubic walls

When a simultaneous rim `fillet(...)` selects both edges of a blind or through pocket bounded by two smooth convex C² cubic walls meeting at sharp tips on a planar face (for example via `cut(import: "lens.part")`, `cut(...)`, or experimental `difference`/`intersection`), `src/step/miter.rs` trims the two rolling-ball rounds to each other along exact sharp 3D miter creases by analytically continuing the end-span wall offsets past each tip and fitting each round to `< LINEAR / 2` perpendicular rolling-ball error. Radii that exceed pocket depth, consume a wall, or violate outer-loop / sibling-hole clearance fail explicitly with `E_MODEL`. Single-cut `cut(spline_path, depth: ...)` toroidal corner smoothing (`src/step/lens.rs`) remains unchanged. See `tests/smooth_rims.rs`.

### Skew spline-prism Boolean recovery

When a Boolean union, difference, or intersection fails on operands carrying unbounded `Surface::Extrusion(BSpline | Nurbs)` walls (for example overlapping skew prisms with disjoint cubic walls or transversely crossing cubic walls), `src/step/separated.rs::recover_bounded_boolean` converts those extrusion walls into mathematically identical bounded degree-`(deg, 1)` `Surface::Nurbs` patches spanning each face's trimmed axial range (preserving face names, exact volume, and multi-solid structure) and retries the Boolean with full `springrep::check::check` validation. See `tests/m6.rs` and `src/step/separated.rs`.

### Mixed arc/spline paths, closed revolution shells, thickened STEP surfaces, and multi-solid spline junctions

- Closed `path(...)` outlines may combine `line(...)`, `arc(...)`, and nonlinear `spline(...)` segments (including `smooth: start` / `smooth: end` tangent matching against adjacent arcs), retaining analytic cylindrical extrusion walls for arcs alongside cubic B-spline walls (#219).
- Multi-piece 2D `stroke(...)` / pattern unions that fail on sub-micron grazing arc/line intersections retry the full union at exact power-of-two working scales (`16..1024`, zero IEEE-754 mantissa rounding) and validate the unscaled result with `check_simple()` (#228).
- Closed `shell(wall: ...)` on full-turn line-and-arc revolutions (including tangent multi-arc ogive/egg profiles meeting at pointed poles) falls back to subtracting the revolved exact inward-parallel 2D meridian cavity when direct face offsetting cannot close at a pole (#211).
- `import("surface.step", thick: <length>[, side: inside|outside|both])` imports open STEP surface sheets (`OPEN_SHELL` / `SHELL_BASED_SURFACE_MODEL`, when built with the default `ap242` or `survey` feature) and thickens them via `springrep::sheet::thicken` (`outside`: front `t`, `inside`: back `t`, `both`/default: `t/2` each side; closed solids and non-uniform scales are rejected explicitly) (#227).
- When a Boolean involving multi-solid operands fails (such as a spline branch tube bridging disjoint flange pads and a curved spline header tube), PartUp falls back to folding single-solid Booleans sequentially using exact set-algebra associativity/distributivity with full validity checks (#229). See `tests/curves_shells_thicken.rs`.

### Named-face sketch coordinates and disjoint cut warnings

- Sketches placed on named planar faces (`sketch s on body.<face>`) use the same right-handed outward-normal local coordinates as `hole(body.<face>, ...)` across all six cardinal faces: `top` `(+X, +Y)`, `bottom` `(+X, -Y)`, `right` `(+Y, +Z)`, `left` `(-Y, +Z)`, `front` `(+X, +Z)`, and `back` `(-X, +Z)` (#235). This applies consistently to cuts, additions, `outline()` boundaries, and face-sketch revolutions in both Partdown 2 and Partdown 3.
- When an ordinary subtractive sketch `cut(...)` is strictly disjoint from stock and removes no material, compilation succeeds (exit `0`) and emits a nonfatal warning (`Compiled::warnings()`, stderr `warning:`, and JSON `warnings[]`) naming the cut and its source `file:line:col` (#236). See `tests/face_frames_and_warnings.rs`.

### Structural B-rep inspection and multi-rim edge-finish robustness

- `partup inspect` (flags `--stacks`, `--blends`, `--cavities`, plus `--near X,Y,Z --radius R`) and `partup survey` report additive `coaxial_stacks` (stepped/chamfered/counterbored/countersunk bores and stepped shafts with axial spans, transitions, and through/blind status), `blend_chains` (connected tangent constant-radius convex/concave blends with outward `side_normal` and adjacent face IDs), and `cavity_pairings` (boss/exterior caps over blind interior pockets/cavities with exact `cap_thickness_mm`) (#208).
- When `fillet(...)` or `chamfer(...)` fails on multi-rim selections or imported STEP edges, PartUp tries exact-geometry `springrep::blend` option fallbacks (`OntoSame::Roll`, `FilletEnd::Blend`, `RimOther::Extend`, `chain_angle(0.0)`, `Corner::Flat`/`Point`) and sequential vertex-connected component blending (re-locating remaining components by interior edge midpoint and curve kind, failing closed if any edge cannot be re-located or fails solid validity checks) (#208). See `tests/inspection_and_edge_finish.rs`.

### Scalar length guard declarations

`check name <= <length expression>` in the pre-geometry declarations compares
an earlier named numeric length with a length limit using inclusive `<=` in
canonical millimetres. A guard evaluates at its declared binding position with
parameter overrides. Imports become visible in declaration order through the
last guard, including values obtained through earlier bindings and the captured
environments of scalar formulas. Import argument expressions in that prefix
and their declaration-only dependencies use the same ordered visibility. A
sibling alias cannot overwrite an earlier local binding. The legacy declaration
loader remains available for parts outside a guarded declaration dependency.
Normal compilation and declaration-only
sibling reads require a passing result. The report compilation path retains a `scalar_max`
check with the measured value, limit, `mm` unit, pass state and source byte,
and continues to the ordinary geometric checks. It has no geometric witness.
Dimensions and malformed references use the usual located expression errors.
The [pinned source and limits](../PROVENANCE.md#scalar-length-upper-bound-guards-before-geometry-2027-01-01)
establish the V3 length upper-bound case. The local V2 extension uses the
existing quantity conventions. Other operators, dimension classes, arbitrary
left-hand expressions and post-geometry scalar guards remain outside the subset.

Sibling files are still loaded before final guard reporting, so a missing
later sibling may surface before a failed guard. The existing diagnostic for
a duplicate local `let` can lack a source byte in both guarded and unguarded
parts. A collision between a local binding and a sibling alias in a guarded
scope has a located diagnostic.

### Angular speed declarations (2027-01-01)

Partdown 3 source evidence establishes scalar `let` declarations with `deg/s`; see the [pinned publisher evidence](../PROVENANCE.md#angular-speed-scalar-declarations-2027-01-01). PartUp stores the distinct angle/time dimension and canonical values in degrees per second. Arithmetic uses the existing compatible-dimension and product/quotient rules. The exact compound suffix precedes arithmetic when no scalar `s` resolves in the lexical environment. If `s` resolves, the complete preceding ordinary division parse (including operator association) takes precedence, preserving the earlier grammar and zero-division diagnostics. Spaced `deg / s`, qualified references and indexed references remain ordinary division. Parser lookahead retains the leading operand in both readings, including `in` bindings and callable `in` range bounds alongside Partdown 3 inch units. V2 shares this evaluator. V3 literal parameter inference and the explicit PartUp `angular_speed` parameter type are inferred from shared physical-quantity support; ranges and numeric overrides follow the same rules as other physical parameters.

Part-level scalar `let` values of angular-rate dimension appear in `Model.metadata.angular_speeds_deg_per_s` and in `info`, `check` and `build` JSON under the same unit-bearing field. Angular-rate parameters report kind `AngularSpeed` and value in degrees per second via existing parameter reports. Generated component stubs use explicit `angular_speed` parameters with canonical numeric defaults so a sibling parameter named `s` cannot affect their interpretation. Part shell completions omit scope-dependent defaults and ranges, as they do with other nonliteral expressions. Ordinary scalar declarations keep their existing scope. STEP export retains its existing metadata omission warning: a scalar rate is design metadata with no established geometric tolerance or AP242 association. No time literal, additional rate suffix or motion solver interpretation is implied by these declarations.

a duplicate local `let` can lack a source byte in ordinary unguarded parts.
In ordered declaration scope duplicate local bindings and collisions with
sibling aliases have a located diagnostic.


## Calculated mass and scalar-list selections

A `mass` declaration in Partdown 2 or 3 can use a finite positive
mass-dimensional expression evaluated with the parameter defaults or supplied
overrides, earlier scalar bindings and earlier sibling declarations. A mass
literal still parses into the same metadata field. A calculated declaration
retains source order, including earlier formula captures and import arguments.
Calculated mass after geometry uses the same ordered preamble and
declaration-only sibling scope.
Within that scope, local declarations cannot reuse an imported alias, including
late scalar or parameter declarations. Reached late scalar bindings remain
available and validated in declaration-only sibling reads whenever a calculated
mass or scalar guard establishes ordered declaration scope, including header
declarations. A late mass declaration reached by the
parser retains its own syntax diagnostics during declaration-only sibling
reads. Supported late mass or parameter declarations reached before later
unsupported geometry remain in the validated prefix and are evaluated in
source order. A malformed token at statement depth, including an unknown
spaced unit suffix, is diagnosed. Sibling bodies are parsed consistently without searching source comments for
keywords. A closed header-only sibling or fully parsed body checks for trailing
input. Once a mass or late typed declaration has been reached, parser fallback
is reserved for explicitly unsupported geometry constructs. A missing member name
or malformed known statement retains its syntax diagnostic. Header mass
initializes the same strict sibling validation before the first-body stock
gate. Genuine unknown first operations retain unsupported fallback; malformed
known operations and recognized but disallowed first stock forms retain
syntax errors. Standalone and preamble validation keep the established
first-operation restriction. Required extrusion height, whether supplied
positionally or by name, participates in the same duplicate-option checking
as the remaining sweep arguments; a duplicate retains its syntax diagnostic. Scalar parameter defaults always use
scalar quantity validation. When earlier genuinely unsupported geometry
prevents reaching later declarations, the loader retains its prior fallback,
including the existing self-contained literal numeric point-pair scan. Late
mass and parameter declarations beyond that point are outside the validated
prefix.
Resolved IR mass remains in grams and uses the same JSON/assembly reporting
and STEP metadata omission policy as literal declared mass. Material density
retains existing priority for reporting when both density and mass are present.

In Partdown 3, scalar list bindings can be selected by a count-valued expression
in brackets, and sibling scalar lists support the same index. Indexing begins
at zero and is bounded by the list size. The selected quantity retains its
physical dimension, with compatibility checked across the list as for scalar
literal-list selection. Initializers evaluate all entries before exposing the
list binding. Gram and kilogram suffixes in mass expressions retain the legacy
whitespace and line-comment handling. Existing numeric coordinate access
retains its interpretation. The later list-selection extension below also covers selected coordinate rows. Non-mass,
non-finite, nonpositive or malformed mass expressions return located errors.

See the [pinned publisher evidence and limits](../PROVENANCE.md#calculated-mass-and-scalar-list-selections-2027-01-01).

### Explicit square millimetre quantities

The [pinned source evidence](../PROVENANCE.md#explicit-square-millimetre-quantities-2027-01-01) establishes Partdown 3 scalar quantity literals written `mm2`, including their use in volume/area quotients and square roots. Values carry length exponent two in canonical square millimetres. Existing arithmetic retains this dimension through multiplication, division, compatible addition, and square root. An area is incompatible with length, and negative square roots remain errors. V2 quantity literals, explicit `: area` parameters, V3 literal inference and canonical square-millimetre numeric overrides follow shared PartUp conventions. Parameter reports use `Area`. Additional area units and general exponent suffix syntax are unsupported.

A separated `mm2` identifier followed by an assignment or other identifier-use token after whitespace or comments retains its existing grammar. Generated component stubs retain round-trippable canonical area defaults, including submicrometre-square values.

An attached `mm2` suffix is an explicit quantity token, including before an assignment delimiter. A malformed attached quantity cannot turn into a feature declaration.

### Uniform limb station diameters

A scalar `d:diameter` supplies the same full diameter at every centre of a limb. A list containing exactly one three-axis diameter `d:[[dx,dy,dz]]` supplies that ellipsoid at each centre. These forms resolve to the same station data as explicitly repeating the diameter or triple for each centre. Flat lists remain per-station scalar diameters and require the same number of entries as centres. The published source establishes the uniform syntax; Partdown 2 support, existing sampled-field interpolation, and sampling accuracy are inferred. See the pinned uniform limb station sources in PROVENANCE.md.
### Assembly component scalar references

In Partdown 2 and 3, a file-backed assembly may refer to scalar declarations
of an earlier `use alias = part(...)` in expressions such as instance
arguments, assembly lets, frame coordinates and joint options. The
declaration-only sibling loader uses the instance's actual arguments and
preserves units and derived values. Each use has its own scalar namespace;
repeated copies share the declared values. Geometry placement does not
alter these values. A referenced provider is loaded lazily; unused
components retain existing loading and diagnostic behavior, including
zero-copy uses. Forward references, nested assembly scalar exports,
non-scalar members and ambiguous indexed component overrides are
unsupported. Pathless pose inspection has no sibling file context.
See the 18 pinned source pairs in PROVENANCE.md; no publisher STEP pairing
is claimed for this lexical rule.

## Dynamic and nested list selection

Partdown 2 and 3 accept count expressions in named scalar-list indices. A coordinate component can contain its own scalar-list selection. In Partdown 3, a literal list of scalar rows may select a row for a binding, a declared point list may select a point or a point component, and explicit planar placement alternatives may have different lengths. A sibling scalar-list alias preserves the selected import instance’s evaluated components. Negative, fractional, dimensioned and out-of-range indices fail. Signed zero is the first index. Literal list alternatives evaluate atomically and must have compatible dimensions in corresponding components. Named dynamic point selection uses the same dimensional checks. Newly supported explicit planar placement alternatives validate each choice before selecting a pattern; the existing named-pattern choice resolves only the selected pattern. Ordinary comments and whitespace can separate any collection expression from its index. Imported namespace collisions fail with a located duplicate-binding diagnostic. The existing literal coordinate access convention remains available. Vector arithmetic and arbitrary vector-valued formula results remain outside this subset. See the [pinned source evidence](../PROVENANCE.md#dynamic-and-nested-list-selection-2027-01-01).

The opposed-plane wall audit checks the prospective target plane's projected
surface distance before running the full nearest-face search. The existing
0.0001 mm matching condition and exact nearest-face and material-segment
checks are retained. This optimization adds no language coverage or inferred
geometry semantics.


## Qualified sibling planar placement declarations

A sibling import alias can qualify a declared 2D point list or row used by
`repeat(..., at: sibling.points)` or `hole(..., at: sibling.points)`.
The receiving operation interprets the same ordered coordinates in its local
plane. The provider's geometry need not be built. Parameter overrides use the
existing per-instance declaration evaluator. Reached point-list declarations
after stock features can be exported with preceding declaration values.
Unknown aliases and members and non-planar lists yield located diagnostics.
The declaration-only parser retains its previous fallback for unsupported body
constructs, so a point list beyond an unparsed body is unavailable. The
[public evidence](../PROVENANCE.md#qualified-sibling-planar-placements-2027-01-01)
establishes explicit pairs and rows. No geometry transform or 3D collection
semantics are inferred.


A source-ordered `use` after stock can supply qualified placements to subsequent
operations using that statement's actual arguments. Earlier operations cannot
resolve the late alias. The existing lazy behavior of geometry-only late use
declarations remains available. A complete `hole` on a qualified rectangular
profile side, such as `stock.side(profile.bottom)`, has an explicit unsupported
support diagnostic. A sibling declaration read may retain a valid reached
prefix when that unsupported operation is encountered. Malformed known
selectors and hole arguments remain errors.

Once a requested late planar point-list declaration is reached, later declaration statements
remain subject to the same validation as earlier declarations. Duplicate
bindings, malformed known geometry syntax and malformed list initializers
retain their diagnostics. Prefix fallback applies to explicitly unsupported
geometry, with reached declarations retained in source order.
A complete face frame placement with an explicit array of world-coordinate
triples has an unsupported face frame array diagnostic after syntax validation.
Its earlier reached declarations remain available to the sibling loader;
malformed coordinates and options retain syntax errors.
A complete sketch on a witnessed side group (`feature.sides.near([x,y,z])`)
has an unsupported witnessed sketch support diagnostic after the witness and
profile body parse successfully. Invalid witness coordinates and malformed
profiles retain their syntax diagnostics.
The same validation applies when the requested point-list member occurs in
the declaration preamble. The importer identifies the actual alias/member
pair for preamble and late declarations, and ordinary scalar-only declaration reads retain their existing
scope and fallback behavior.

### Three-coordinate formula returns (2027-01-01)

Partdown 2 and 3 accept a formula body consisting of three coordinate expressions and positional calls in existing triple contexts, including explicit placement origins, world hole lists and sampled point grids. Each component uses the earlier captured numeric environment and caller-evaluated arguments, as with existing planar point formulas. The consuming feature enforces length or direction dimensions. A three-coordinate formula fails in planar-only coordinate contexts. General tuple expressions, vector arithmetic and new sewing forms remain unsupported. See [pinned source evidence](../PROVENANCE.md#three-coordinate-formula-returns-2027-01-01).

### Angular plot bounds

In Partdown 2 and the shared Partdown 3 evaluator, `plot` accepts ratio or angle bounds and retains that dimension in the sample variable, including when passed to a formula. Untyped bounds take the context of the other bound. Explicitly incompatible dimensions fail at the bound. Inclusive interpolation, count limits and ordering requirements depend on the existing planar, grid or sewn-rail consumer. V2 planar angular bounds are independently observed in the [pinned sources](../PROVENANCE.md#angle-valued-plot-bounds-2027-01-01); the other consumers reuse the same dimensional rule.

### Named pair-valued formula results (2027-01-01)

Partdown 2 and 3 support `let f = formula(a,b,is:[a+2 mm,b-1 mm])` followed by `let point = f(5 mm,4 mm)`. The resulting ordered coordinates are 7 mm and 3 mm, with the existing named-pair field and zero-based index access. Each component uses the captured numeric environment and caller-evaluated positional arguments. Both components are evaluated before insertion. The existing consuming feature checks dimensions. Unknown calls, incorrect arity, incompatible dimensions in arithmetic, invalid indices and duplicate pair declarations remain located errors. This extension is scoped to calls of existing two-coordinate formulas as complete `let` values. See the [pinned source evidence](../PROVENANCE.md#named-pair-valued-formula-results-2027-01-01).

A scalar formal in the shared scalar-component call scope hides captured indexed and qualified members of the same name. The formal's ordinary scalar value remains available; attempts to use it as a captured pair produce located errors. This follows the local-formal convention for existing scalar formulas.

### Spatial station-list formula returns (2027-01-01)

A formula with a body consisting of an ordered list of coordinate triples can be called as the complete `spline(...)` station-list argument of a `tube`. For example, `let stations = formula(h,is:[[0 mm,0 mm,h],[5 mm,0 mm,h]])` and `wire = tube(along:spline(stations(2 mm)),d:2 mm)` define a straight 5 mm tube at elevation 2 mm. Partdown 2 and 3 share this evaluation; the Partdown 3 positional tube spelling also accepts the call. Scalar arguments evaluate in the caller; the body uses the captured environment with scalar formals bound locally. All three coordinates of each station are checked as lengths and retained in order. The existing tube limit of 256 stations and minimum of two apply. Existing spline interpolation and tube options are unchanged. See the [pinned source evidence](../PROVENANCE.md#spatial-station-list-formula-returns-2027-01-01).

### Sheet-stock thickness on fabrication routes (2027-01-01)

A route accepts the comma-separated `sheet` property with a positive explicit literal length. For example, `made by print` followed by `or made by laser, material "Acrylic", sheet 3 mm` assigns a 3 mm stock thickness to the alternative route. The typed IR field `Route::sheet_thickness_mm` and the optional per-route procurement JSON `sheet_thickness_mm` preserve the value in millimetres. Existing literal length unit conversions apply (`mm`, `cm`, `m`, and Partdown 3 inch spellings). The primary and alternative route identities, route material, part material, and geometry retain their existing meaning. Duplicate, dimensionless, nonpositive, incompatible-unit and overflowing quantities are diagnosed. Check/build emits the existing located procurement intent warning; STEP omits this metadata. Partdown 2 uses the shared metadata route parser. [Pinned source evidence](../PROVENANCE.md#route-sheet-stock-thickness-2027-01-01).

### Contextual floor length quotient (2027-01-01)

The existing contextual pitch flag allows a length divided by an untyped scalar to serve as a dimensionless count. Partdown 2 and 3 now also accept this pitch at `floor`. For instance `floor((37 mm - 3 mm)/8)` equals 4 and agrees with the explicit 8 mm denominator. Outside a pitch-consuming context the same quotient retains its ordinary length dimension. A direct length argument to floor, explicitly dimensioned incompatible denominators, and division by zero continue to fail; ceiling keeps its existing scalar requirements. See the [pinned native station evidence](../PROVENANCE.md#contextual-floor-length-quotient-2027-01-01).

As with explicit length division, flooring uses the represented floating-point quotient (for example, `floor(0.3 mm/0.1)` and `floor(0.3 mm/0.1 mm)` both yield 2). Subsequent multiplication of a contextual quotient retains ordinary dimensional rules rather than propagating its pitch flag.

### Contextual mass and frame feature names (2027-01-01)

The statement-initial `mass` and `frame` identifiers name geometric features when followed by the assignment token `=`. For example `mass = extrude(plan, 4 mm)` is a feature assignment; `mass 8 g` remains physical mass metadata. `frame = extrude(plan, 4 mm)` names a geometric feature, while `frame mount = place(...)` remains a placement declaration. Both versions use the same statement dispatch. References such as `mass.top` or `frame.end`, duplicate features and malformed declarations follow existing rules. See [pinned public source evidence](../PROVENANCE.md#contextual-mass-and-frame-feature-identifiers-2027-01-01).

- `frame seats = axis(holes, at: holes[0].counterbore_floor)` selects the common surviving planar annular counterbore floor and produces the ordered frame set for every original drilling center. The same-feature unindexed `holes.counterbore_floor` spelling has identical behavior for this common-plane scope. Frames use the drilling's outward axis and face-local tangent basis, translated inward by the counterbore depth. Lower principal XZ/YZ supports reverse the local U direction, consistent with their existing drilling coordinate mapping; lower XY reverses V. Explicit placed drills retain their specified basis. Missing, unrelated, malformed, noncoplanar, fragmented or consumed floor selectors are diagnosed.

### Contextual squared-length term under square root (2027-01-01)

Within the direct two-term sum or difference under `sqrt`, an explicitly squared-length term can supply area context to a direct product of a length and an untyped literal or reference. For example, with `r` a typed 3 mm length and `R = 4`, `sqrt(r*r + 2*r*R)` returns sqrt(33) mm, equal to using `R = 4 mm`. Outside this context the ordinary product still scales the length. Explicit incompatible dimensions, negative radicands and odd-dimensional roots remain errors. This narrowly inferred shared V2/V3 rule is corroborated by [pinned circle tangencies](../PROVENANCE.md#contextual-squared-length-term-under-square-root-2027-01-01).

### Contextual common-binding length quotient (2027-01-02)

A product of two direct named bindings divided by the sum or difference of that same pair offers a length alternative where one binding is a length and the other is untyped. With `let a = 6 mm` and `let b = 3`, `a*b/(a+b)` retains the scalar quotient 2 and can supply a 2 mm contact offset to an existing length context, consistently interpreting the bare radius as length where it is added to the typed radius. Product ordering and binding names do not matter. Explicit dimensional mismatches, differing named denominators, ordinary length scaling and unrelated quotients retain existing rules. See the [native contact evidence](../PROVENANCE.md#contextual-common-binding-length-quotient-2027-01-02).

The contextual length interpretation is consumed directly by a length context, including a typed length binding or addition/subtraction with a length. Existing scalar alternatives retain priority and ordinary products and divisions do not propagate this new interpretation.

### Cut above an explicit named plane

`cut(above:frame_name)` accepts a previously declared explicit `place(origin:...,z:...,x:...)` frame and keeps the material on the nonpositive side of its plane. The plane normal is the normalized frame Z. This supports analytic stock, including supported imported solids. The existing principal-plane directions and offsets retain their earlier meanings. Named below/split, nonexplicit placements, sampled sculpt-stock cuts and new oblique floor selectors remain outside the verified subset. See the named explicit-frame halfspace provenance and `tests/named_plane_cut.rs`.

### Mixed coordinate pairs in drilling

A drilling `at:` list in Partdown 2 and 3 may mix previously bound scalar coordinate pairs with explicit `[u,v]` pairs, or contain a single named pair. Each entry produces one point in the selected local drilling frame in its source order. Existing length typing applies to both components. A name must resolve to exactly two scalar components; unknown names, scalars, triples and nested lists fail. The added syntax is limited to drilling and leaves ambiguous scalar coordinates and indexed placement alternatives on their existing paths. See [pinned publisher evidence](../PROVENANCE.md#ordered-named-and-literal-drilling-pairs-2027-01-02).

### Closed spatial spline circular tubes

For a circular `tube(along: spline([...]), d: ...)` whose final 3D station exactly repeats its first, the distinct stations determine a periodic chord-length C² cubic rail. The closed circular sweep includes a periodic return correction in its transported section frame so no terminal caps occur. Existing open spline tubes use their previous natural cubic interpolation. This support covers a circular solid tube on a regular embedded rail; hollow or arbitrary asymmetric closed profiles and self-intersection regularization remain unsupported. Continuous conservative cubic-span bounds certify the normal sections are disjoint, including through the periodic seam. Unresolved clearance, excessive local curvature or actual intersecting sections are diagnosed. See the pinned periodic tube provenance and `tests/closed_spline_tube.rs`.

Partdown 2 publisher sources directly establish the same repeated-station closure syntax, while periodic chord-length interpolation law for them is inferred from matched Partdown 3 native geometry. Both versions share the implementation and independent original controls.
### Nonparallel explicit polygon lofts

An additive `loft([...])` through four or more independently placed straight-edge polygons supports nonparallel section frames with a common principal in-plane Y direction, one loop and matching ordered edge counts. The shared normalized parameter uses cumulative chord length of the world bounding-box midpoints, which must agree with mapped local bounding-box midpoints; the section centers must advance consistently. Each corresponding ordered vertex follows cubic not-a-knot interpolation, and each transverse edge is linearly ruled between its vertex rails. A shared source polygon triangulation and continuous cubic Jacobian orientation certificate reject folded or unresolved section trajectories; separated nonadjacent projected control hulls are required. Invalid correspondence, unsupported profile arrangements, insufficient clearance evidence and invalid solid constructions diagnose. Existing parallel and circular loft conventions remain unchanged. See independently pinned nonparallel polygon loft evidence and `tests/nonparallel_loft.rs`.

### Inline explicit helical sweep axis

The existing `sweep` and `cut` helical forms accept an inline `about:place(origin:...,z:...,x:...)` in place of a named axis. The origin and normalized Z direction define the screw axis, with the explicit frame basis validated using the existing frame rules. Positive pitch and turn count advance along the positive axis for both angular hands; `hand:left` reverses rotation. Independently pinned source and native right-hand control establish the narrow semantics. Named and principal axes retain their existing behavior. Both supported versions share the grammar.

### Indexed color-near points

Partdown 2 and 3 accept `color feature.near([first, second, third][index])` when the alternatives each resolve to exactly three world-coordinate scalar components. Explicit triple alternatives are also accepted. The index is the existing zero-based count expression, and each coordinate uses the existing length context. All alternatives must have the right arity and compatible dimensions. The evaluated point reaches the existing color-specific face resolver as an ordinary witness, and declarations retain their existing paint order. See [publisher evidence](../PROVENANCE.md#indexed-world-coordinate-color-witnesses-2027-01-02).

### Combined drilling axis frame sets

Partdown 2 and 3 accept `frame seats = axis(first + second, at: stock.bottom)` for distinct named drilling patterns sharing the same surviving direct planar entry cap. The resulting set concatenates each operand's existing axis frames in source order, preserving its internal center order and orientation. Explicit placed or witnessed supports, indexed counterbore selectors, different entry caps, missing patterns and duplicate operands remain diagnosed in this form. See [pinned source and native assembly evidence](../PROVENANCE.md#ordered-combined-drilling-axis-frame-sets-2027-01-02).

### Indexed cut-wall color

Partdown 2 and 3 accept `color cut_feature.wall(profile.seg[n]) "#RRGGBB"` and the existing indexed edge spelling. The `wall` alias uses the same exact source-profile identity and surviving-face checks as `side`, preserves the supplied wall selector spelling, including leading-zero indices, in the evaluated metadata, and retains declaration-order painting in the preview. Consumed, missing and ambiguous faces or malformed indices remain errors. STEP face appearance retains its existing omission warning. See [pinned publisher evidence](../PROVENANCE.md#indexed-cut-wall-color-selector-2027-01-02).
### Tangent generators in implicit lateral blends

An implicit `edges(feature.walls, other.sides)` selection over two distinct lateral groups excludes a straight shared generator between an analytic plane and cylinder when its direction and surface membership establish continuously coincident outward normals. Such a smooth junction is not a physical sharp edge for a blend. The narrow exclusion preserves sharp convex and concave edges, explicit near picks, and existing diagnostics on unsupported or empty selections. Exact source and publisher native rack rolling trims establish this rule.
### Exact repeated polygon stations

An unrounded polygon may contain adjacent exactly equal evaluated coordinates, including a repeated final closing station. Zero-length source edges from these repeats are skipped without changing the other original edge indices. Selecting a skipped edge remains a located missing-side diagnostic. The existing simplicity, nonzero edge, finite coordinate and vertex-limit checks are retained. Near-distinct points are not merged, and polygon corner-radius options retain their existing requirements.

### Explicit-pitch thread pilots

A `hole` thread designation such as `M14x1.5` or `3/4-16` supplies an explicit nominal size and pitch. The independently evidenced pilot diameter is nominal diameter minus pitch in millimetres. Metric decimal designations use lowercase `x`; fractional-inch nominal sizes use positive integer numerator/denominator and threads per inch, with exact positive rational difference calculated before millimetre conversion. The original designation remains IR thread metadata. Standardized metric coarse, fine metric, and Unified designation parsing also supports recognized fit class, series and handedness suffixes. Explicit pilot geometry uses the unrounded difference, while semantic thread metadata retains the existing dimensional conventions. Existing M2–M12 coarse pilot sizes are unchanged. Malformed, nonstandard and physically invalid designations are diagnosed.


### Local face placement point collections

Partdown 2 and 3 accept `frame seats = place(stock.top, at: [[2,3],[-4,5]])`, a named local pair list, or an existing row/grid generator. Every point uses the same principal-cap projection and orientation as an individual place call, preserving order, duplicates, and collection cardinality even for one point. A bound single pair remains an ordinary frame. The existing near witness identifies the support without shifting the listed coordinates. A common named counterbore floor requires all annular floors to survive and share the original drill support. The optional x direction applies to all frames. The new collection forms and bound single pairs require a cardinal plane, including a direct transverse-normal check against the existing angular tolerance and each projected origin against the selected plane within the existing linear tolerance. Malformed and wrong-dimensional entries, unsupported support identities, genuinely oblique collection supports and world-point arrays remain diagnosed. See [pinned public evidence](../PROVENANCE.md#local-face-placement-point-collections-2027-01-02).


### Full diameter disc revolution

A whole single circular disc in Partdown 2 or 3 can be revolved a full turn around an exactly coincident local principal diameter or an axis whose point is exactly the circle center. The exact spherical solid is the revolution of its radial semicircle; existing named circle identity is retained. The same operation is available for subtractive revolution, and ordinary patterns may transform the resulting solid. Off-diameter, partial crossing and other unsupported profiles follow existing validation. See [pinned source evidence and mathematics](../PROVENANCE.md#full-circular-disc-revolution-about-an-exact-diameter-2027-01-02).


### Planar text alignment

In Partdown 2 and 3, the existing explicit-font `text(...,height:h,font:face,at:point)` accepts optional `align:left`, `align:center` or `align:right`, with left if omitted. The anchor is the advance-cell edge or midpoint at the existing baseline. Current bundled glyph metrics, cap-height scaling and supported faces remain as before. Exact native fonts and default/stroke forms are unresolved. See [pinned evidence](../PROVENANCE.md#planar-text-advance-alignment-2027-01-02).
### Explicit drilling axis X direction

Partdown 2 and 3 accept `frame seats = axis(holes, at: stock.top, x: [0,2,0])` for an otherwise supported individual drilling axis. The explicit world direction is normalized and must be orthogonal to the selected outward Z within the existing angular tolerance. Native evidence directly establishes +X in Partdown 3; other orthogonal directions, normalization and Partdown 2 follow the shared frame conventions and original tests. The existing frame origins, normals, support and order are retained; X is applied to each frame, with Y given by Z×X. Omitted X follows the existing basis rule. Parallel, genuinely skew or malformed directions remain diagnosed, and combined-axis explicit X is unsupported. See [pinned native and source evidence](../PROVENANCE.md#explicit-orthogonal-x-direction-on-a-drilling-axis-2027-01-02).
### Directed-start rectangular spatial spline sweeps

For a centered rectangular section whose first rail chord is skew to its section normal, with at least three noncollinear distinct stations, the spatial sweep uses a cumulative chord-length cubic with its initial derivative of unit magnitude directed along the section normal toward the first chord and zero terminal second derivative. Source and publisher shoulder carrier geometry independently establish this boundary condition. Existing rotation-minimizing frame transport and fit validation are unchanged. Other spatial spline sweeps retain their existing natural interpolation. Straight rails retain their existing behavior; the two-station directed-start case is described below.

The centered rectangular-section recognition for this directed-start sweep uses joint coordinate rounding-cell feasibility, not a tolerance-scaled estimate of edge perpendicularity. In principal planes it requires one common center with the projected rail point and a nondegenerate orthogonal pair of half-edges consistent with every original corner. For a nonprincipal plane the represented rail point is projected exactly for a conservative center condition. Original section vertices, orientation, topology checks and other spline laws remain as before.
### Plain through holes on explicit placed frames

For Partdown 2 and 3, a plain depthless hole on an explicit placed frame can cut the positive-normal half-ray where the historical negative-normal cutter has no stock intersection. Each station retains its specified axis and diameter, and the through cutter reaches all stock on its selected side. If the negative-normal cutter intersects material or the intersection cannot be resolved, the historical direction remains. Named cap and principal-plane station support, explicit depth and counterbore/countersink semantics are unchanged. True misses remain errors. See [pinned evidence](../PROVENANCE.md#one-sided-placed-depthless-drilling-2027-01-02).

### Filled lettering silhouettes

For the existing bundled text faces, each glyph is validated as its own filled planar region. Placed glyph regions use material union where they overlap, retaining actual holes and preserving the specified advance alignment, cap-height convention and existing font assets. Genuinely disjoint glyph loops retain their previous geometry. Exact native font shapes and unavailable faces remain separate unresolved topics. See [pinned evidence and local mathematical validation](../PROVENANCE.md#filled-silhouette-union-for-embedded-lettering-2027-01-02).
### Witnessed position PMI and coplanar plane groups

Partdown 2 and 3 accept `tolerance pos = position(holes.walls.near([x,y,z]), within: 0.05 mm, from: [A,B])` using a surviving exact interior cylindrical witness, and the existing unqualified single-bore form. One or two earlier distinct datum names retain their declared precedence. AP242 emits the selected internal cylindrical face, diameter-zone magnitude and separate ordered datum compartments, sharing the same feature association as a size fit on that exact face. The unqualified bore position retains its pilot target even when a nearby size declaration selects the distinct counterbore. Final cylindrical targets carry their actual face sets through export, preserving distinct pilot and counterbore radii even when their separation is smaller than older broad diameter matching bounds. Named front datum and physical top/bottom planes of an XZ linear sweep are supported with surviving coplanar, consistently oriented face validation. Composite planar datum and flatness groups retain all selected fragments in AP242. Duplicate datum or flatness declarations are checked against the resolved physical face sets, preserving distinct named world and sweep faces even on transverse planes. Composite flatness emits a located warning that COMMON_ZONE modifier semantics are unresolved. The native upper and lower groups differ in that modifier although their source spelling is the same. These declarations supply semantic PMI, without measuring or certifying geometric tolerance compliance. See [pinned native AP242 evidence](../PROVENANCE.md#witnessed-position-tolerance-ordered-datums-and-coplanar-pmi-groups-2027-01-02).

### Two-station skew rectangular spline sweep

A two-station spline with the independently evidenced nondegenerate centered rectangular section and skew first chord uses the same directed-normal clamped initial derivative and natural terminal condition as the supported longer spatial spline. The chord-length cubic interpolates its two endpoints and retains the existing rotation-minimizing frame transport. Aligned spline sweeps, ordinary straight paths and other profile families retain existing behavior.

The two-station centered rectangular cubic additionally checks the continuous minimum bend radius analytically against the actual section's in-plane normal support. A fold or numerically unresolved equality is diagnosed; dimensions orthogonal to the bend plane do not contribute to inward support.
### Physical planar sketch projection

A sketch on a resolved physical planar face may use an explicit three-coordinate world anchor, projected orthogonally onto that face. A zero planar pair is equivalent to the existing principal-face origin. Nonprincipal end/floor supports without an explicit anchor project the world origin onto the resolved plane, retaining the established oriented feature tangent basis. Near witnesses select an actual surviving plane independently of the anchor. Named side supports use original indexed profile identity; an oblique lateral tangent is supported where a principal extrusion establishes the horizontal axis. Existing principal handed conventions are retained. Explicit placed frame sketches keep their explicit origin. Unsupported nonplanar/ambiguous supports, nonzero pair anchors and invalid dimensions remain diagnosed. See [pinned native and source evidence](../PROVENANCE.md#physical-planar-sketch-support-projection-2027-01-02).

Anchored chronological `start`/`end` resolve the existing reversed-cap identity exactly once. Cardinal projection preserves the known support coordinate directly, including distant anchors. Oblique anchors whose represented projection cannot resolve the physical plane within the existing linear geometry precision are diagnosed.

### Closed sampled ring sew grids

`name = sew([grid])` and `name = cut(sew:[grid])` accept a single bounded rectangular grid of ordered closed world-coordinate rings on parallel principal planes. Longitudinal and transverse parameter increments sum square-root Euclidean chord distances over the full grid, including the repeated closing sample for longitudinal weights. The cubic tensor has clamped endpoints, simple interior sample knots, not-a-knot longitudinal conditions and periodic transverse first/second derivatives. Exact planar end caps enclose the continuous ring surface. A full-turn plotted expression must have independently proven repeating endpoint dependence before a floating seam residual is normalized. Literal rings must close exactly. A conservative monotonic axial and star-shaped radial certificate diagnoses folds or unresolved crossings. Nonparallel smooth and multi-range grids remain separate unsupported cases; previous ruled-strip cutters retain their accepted behavior. A narrow sharp-marker rule follows below.

A named planar cap or directional side witness also supports a drill pattern whose centers lie strictly inside distinct surviving fragments of the same historical named role and signed plane on one connected stock solid. Normalized chronological start/end labels and outward directional aliases retain their existing meanings. Unrelated, displaced, opposite-facing, curved, boundary-only or missing support remains diagnosed. Existing `feature.near` and blind-floor witnesses retain their supported behavior. The earlier named-fragment-restriction negative control is superseded by exact positive volume/bounds/readback for the independently evidenced case.

Cross-fragment named drilling requires a multi-center pattern anchored in its witnessed fragment and an additive linear or placed generating sweep. Each distinct selected final fragment must map to a distinct original generating sweep face, with strict interior membership and the same signed plane. This applies independently of witness and station order. A later split of a previously continuous face retains the existing cross-fragment diagnostic.

### Precomposed accented lettering

In Partdown 2 and 3, the existing explicit-face `text` repertoire includes printable ASCII and the three precomposed uppercase characters Ć, Ń and Ś. The existing bundled bold, sans and serif DejaVu subsets use unchanged cap scaling, advances, polygon tolerance and limits. Detached acute marks are positive ink regions. Unrecognized codepoints, including decomposed combining sequences, retain the unsupported-character diagnostic. The native source directly evidences bold and detached acute marks. The two other bundled faces use their corresponding existing DejaVu outlines as an implementation inference. Exact publisher font outlines and general Unicode shaping remain unresolved. See [pinned evidence](../PROVENANCE.md#precomposed-accented-lettering-2027-01-02).

### Contextual warning feature name

Partdown 2 and 3 accept `warning = extrude(...)` as a normal feature assignment. Quoted `warning "message"` statements retain their metadata and diagnostics, as do procurement-route warnings. The equals token (including intervening whitespace or comments) distinguishes the feature assignment. Native evidence directly establishes the feature in Partdown 3; shared syntax supports the Partdown 2 inference. See [pinned source and publisher STEP](../PROVENANCE.md#contextual-warning-feature-identifier-2027-01-02).

### Sharp radial rectangular sew sections

A solid `sew([plot(...,at:[...] )])` accepts an ordered grid of four vertical radial rectangle corners, each exactly repeated twice with an exact repeated first pair at the closing seam. The same evaluated marker grid may be named. Longitudinal knot weights sum square-root Euclidean station distances over the four distinct corners, excluding marker duplicates. A clamped cubic not-a-knot longitudinal interpolant and linear transverse cubic controls form four distinct sharp side patches, with planar end caps. Each section has a positive radial width and height. Continuous Bernstein bounds on increasing polar angle and ordered radial coordinate certify the ruled horizontal strip and its vertical extrusion between lower and upper sections; the unwrapped angular range stays below a whole turn. Unresolvable rectangles, crossings, mixed markers and multiple ranges retain diagnostics. Both-version support is inferred from the shared grid operation; the matched native examples are V3.

### Planar bevels terminated by prior cylindrical rounds

An equal-setback chamfer on a straight convex extreme edge may terminate at the miter of two perpendicular equal-radius cylindrical prior round surfaces at each end. Require one connected stock, cardinal orthogonal planar support faces, genuine straight selected edges, matching positive prior-radius endpoint normals and axes, a setback strictly smaller than the prior radius, and conservative bounds proving no unrelated face enters the removed wedge. Under these conditions the exact bevel plane intersects the two original plane supports with the requested equal setback and trims the adjacent cylinders along elliptical curves. One or two disjoint opposite wedges may use this construction. Explicit near and the existing implicit cap selector use the same geometric check. Other multi-face terminations, unequal/unresolved radii, nonextreme edges and overlapping wedges retain existing diagnostics.


### Translated two-point planar revolution axes

In Partdown 2 or 3, a complete additive revolution or subtractive revolved cut can specify `axis:[[u0,v0],[u1,v1]]` using two distinct finite length-coordinate points in its sketch plane. The two points establish the line position and direction in the existing local revolution basis. A profile-local projected anchor and a canonical full-turn direction are calculated from the exact represented coordinates to avoid cancellation when endpoints are distant. Full turns in either direction and equivalent reversed or translated endpoints preserve the solid. Existing vector, indexed vector and principal axis forms keep their previous parsing and behavior. An additional `at:` with two points, coincident points and partial turns are outside the evidenced form and receive a located diagnostic. V3 and oblique in-plane uses reuse the established oriented local axis transform.
### Requested late qualified scalar exports

Partdown 2 and 3 sibling qualified references can use an explicitly reached ordinary scalar `let` after geometry. The provider must parse completely to enable a previously unavailable late scalar export, with a unique requested name across earlier and later declarations. Existing ordered declaration and requested-point prefix support is preserved. The evaluator then uses the declaration prefix through the requested binding and its preceding dependencies with existing source-order and typed override rules. A header-only caller retains its existing declaration fallback. Existing literal point pairs remain available in mixed late-scalar and point requests even when the point occurs after the last requested scalar, without evaluating the intervening declarations. Scalar export classification follows the parsed expression form, including scalar-valued list selection; a confirmed literal pair retains its established declaration-only fallback. Later geometry need not build, and unknown, cyclic, forward, duplicate or incompatible-dimensional values remain diagnosed. Malformed and unsupported provider syntax is reported at its original location for a reached requested late declaration. See [pinned source and native geometry evidence](../PROVENANCE.md#requested-late-qualified-scalar-exports-2027-01-02).
### Sampled sharp ellipsoid tunnel fallback

The explicit sharp subtraction of one axis-aligned ellipsoid from a single axis-aligned ellipsoid may encounter a nonmanifold vertex in the sampled boundary. Previously valid meshes and their existing bounded refinement path retain priority. For a previously unresolved disconnected vertex-fan error and an independently certified transverse through tunnel, alternate conforming tetrahedral samples or separate opposite-corner crossing patches may recover the boundary. The alternate result must have one connected solid, one shell, genus one and no enclosed void, and satisfy the existing mesh checks. Other brush histories or unresolved intersections retain their prior diagnostics. Faceted geometry and warning-only approximation limits remain explicit.

### Same-feature qualified original polygon edge drilling and frames

Partdown 2 and 3 accept the same-feature qualified `plate.side(plate.edge[2])` for a through hole at explicit world points, its repeated axis support and planar face placement when the original polygon has the matching profile name and one surviving principal planar drilling side. Historical profile provenance determines the canonical side label, and final axes require complete surviving original entry circles adjacent to that named physical face. Both the drilling declaration and axis target must repeat the same qualified original side. A qualified drill cannot claim an ordinary cap, nor can an ordinary drill claim a qualified side. Qualified face placement projects explicit world triples onto the actual surviving plane; oblique pairs or point collections and oblique drilling supports are diagnosed. A numerically rotated principal drill whose evaluated normal is not exact cardinal is conservatively diagnosed, including a 90-degree turn with residual noncardinal components; explicit world-point placement can still use the projected support. Explicit placed drilling cannot establish this historical support. The existing through threaded pilot and thread metadata are retained. Foreign, consumed, ambiguous or nonplanar supports and off-plane drilling locations remain diagnosed. Other qualified forms and drill options retain their existing support limits. See [pinned source and native evidence](../PROVENANCE.md#same-feature-qualified-original-polygon-edge-for-drilling-and-frames-2027-01-02).
