# Export and limits

## Geometry and manufacturing data

A normal part build writes STEP AP214. Supported product and manufacturing information (PMI) selects AP242. A datum identifies a reference for a tolerance. A hole diameter describes nominal geometry. The fit adds manufacturing information without changing the nominal diameter.

```text
partdown 2
part "Bearing seat" {
  sketch plan on xy { outline = rect(50, 30) }
  plate = extrude(plan, 8)
  bore = hole(plate.top, at:[0,0], d:12)
  datum A = face(plate.bottom)
  tolerance seat = size(bore.wall, fit:"H7")
  tolerance location = position(bore.wall, within:0.05, from:[A])
}
```

Keep this form to one solid with a named through bore. AP242 support is limited to specific feature and tolerance combinations. PartUp emits stable identifiers by default. Use `--no-uuids` to omit them or `--uuid-namespace` to supply a namespace. Check the receiving CAD system for PMI support.

## Diagnose a failed build

- **Syntax.** Start at the reported line and column. Check the comma before a named argument and the closing delimiter of the preceding call.
- **Dimensions.** Confirm that overrides are within range. Check whether the expression requires a scalar, length, angle or whole count.
- **Selection.** Inspect the body immediately before the failing feature. A face may have disappeared. A point at a shared vertex can pick several edges.
- **Geometry.** Check whether a rounding radius fits, whether a cut reaches stock and whether a profile crosses itself. An ellipse inset must stay below the minimum radius of curvature.
- **Export.** Use a fresh output path. For assemblies expect a static AP214 file. Check dimensions, volume and solid count before relying on the result.

## How to interpret this guide

The examples use the default compiler. Experimental operations such as `directEdit`, `precisionSweep` and `readStep` are outside its scope. Some geometry is approximate, including regular ellipse offsets. Accepted syntax alone cannot guarantee a valid solid for every parameter value.

The [language audit](https://github.com/pzfreo/partup/blob/main/docs/language-audit.md) marks rules observed in public designs and those inferred by PartUp. The [compatibility notes](https://github.com/pzfreo/partup/blob/main/docs/compatibility.md) give a partial grammar, feature restrictions and numerical conventions. The [source register](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md) records the evidence behind those choices.
