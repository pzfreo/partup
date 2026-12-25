# UpPart releases

## 0.2.1

- Fixed combined start and end chamfers on stepped parts and equal-setback chamfers across slope reversals.
- Kept independent sketch regions while excluding construction inputs (#58). Fixed named bores and axis frames on rounded stock (#33).
- Corrected default hex socket orientation (#31) and partial XZ turns about local Y (#36). Check any manual rotations or reversed angles used to compensate for earlier versions.
- Added decimal exponents, scalar `floor()` and escaped quotes in labels (#38, #40, #47).
- Extended profile support, tool patterns, placed sweeps, directional supports and static assemblies.

The default build includes AP242 and keeps experimental syntax disabled.

## 0.2.0

- AP242 output ([#2](https://github.com/pzfreo/uppart/issues/2)). Named features and faces now receive stable UUIDv5 identifiers by default. Use `--no-uuids` for the previous output. Use `--uuid-namespace UUID` to distinguish unrelated designs with the same part name. Geometry-only output still defaults to AP214.
- Added elliptical openings and rectangular clips with exact rational curves, additive helical sweeps and inline spline point lists.
- Expanded edge selection for fillets, including near points, feature pairs and pocket rims.
- Fixed placed full-turn unions, face-contact unions with short flats and horn cuts.

The default build includes AP242 and keeps experimental syntax disabled.
