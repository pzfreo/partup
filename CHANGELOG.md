# UpPart releases

## 0.2.0

- AP242 output ([#2](https://github.com/pzfreo/uppart/issues/2)). Named features and faces now receive stable UUIDv5 identifiers by default. Use `--no-uuids` for the previous output. Use `--uuid-namespace UUID` to distinguish unrelated designs with the same part name. Geometry-only output still defaults to AP214.
- Added elliptical openings and rectangular clips with exact rational curves, additive helical sweeps and inline spline point lists.
- Expanded edge selection for fillets, including near points, feature pairs and pocket rims.
- Fixed placed full-turn unions, face-contact unions with short flats and horn cuts.

The default build includes AP242 and keeps experimental syntax disabled.
