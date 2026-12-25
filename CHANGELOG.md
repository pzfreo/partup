# PartUp releases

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
