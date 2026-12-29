# Partdown 2 language reference

Find a construct by name or search for an argument such as `counterbore_depth`. Every example is a complete file for PartUp with default features. New to Partdown? [Build a spacer](../index.md) first.

[Live browser playground](https://pzfreo.github.io/partup/playground/) · [Download all 124 examples and their dependencies](examples.zip) · [Printable reference](../partdown-2.pdf)

## Construct index

| Chapter | Look up |
| --- | --- |
| [Names, types and expressions](expressions.md) | `param`, `let`, `formula`, `check` |
| [Sketch profiles and region operators](profiles.md) | `rect`, `circle`, `ellipse`, `ngon`, `polygon`, `slot`, `text`, `gear`, `round`, `offset` |
| [Paths, strokes and placement patterns](paths.md) | `path`, `stroke`, `spline`, `move`, `turn`, `mirror`, `repeat`, `spread`, `spin`, `plot` |
| [Planes and solid operations](features.md) | `extrude`, `cut`, `revolve`, `split` |
| [Holes, frames and shells](drilling.md) | `hole`, `frame`, `axis`, `place`, `shell`, `offset` |
| [Edge selection and finishing](finishes.md) | `edges`, `fillet`, `chamfer` |
| [Lofts, tubes and sweeps](sweeps.md) | `loft`, `sweep`, `tube`, `helix` |
| [Surface features and sculpting](surfaces.md) | `skin`, `sew`, `wrap`, `sculpt`, `group`, `slab`, `limb`, `ball`, `raise` |
| [Sibling files and mesh stock](imports.md) | `use`, `import`, `cut(import:…)` |
| [Assemblies and joint coordinates](assemblies.md) | `assembly`, `joint`, `fixed`, `revolute`, `prismatic`, `cylindrical`, `pose` |
| [Materials, manufacturing and tolerances](materials.md) | `material`, `color`, `mass`, `com`, `designation`, `made by`, `bought`, `datum`, `tolerance` |

## Reading the signatures

A signature describes one family of calls. Names such as `length` indicate a value to supply. A vertical bar separates alternatives. Square brackets around optional clauses indicate omission. Keep literal brackets around lists and points, as shown in the working files. Ellipses mean repetition. Some options are mutually exclusive. Follow the argument order in each example.

Each file begins with `partdown 2` and declares one named part or assembly. Braces group statements. Use `=` to bind a name and `:` to label an argument. A pair is a local point or vector such as `[3,4]`. A triple such as `[3,4,5]` gives three coordinates. Boolean flags take `true` or `false`.

## Running an example

Extract the archive into one directory so related files stay together. Run these commands there with the [PartUp CLI](https://github.com/pzfreo/partup#try-it-locally). Choose a fresh output path for each build.

```sh
partup info units.part --set rows=3
partup build named.part -o named.step
partup build twins.asm -o twins.step
```

The first command changes a parameter for one invocation. The second imports stock and cuts it with a sibling part. The third places two pins on a plate. The [example checker](https://github.com/pzfreo/partup/blob/main/tools/check_reference.py) builds every named design in a fresh directory. A successful STEP export checks that the example runs. It cannot establish every geometric interpretation.

## Scope and evidence

This is an independent reference for the default-feature language implemented by [PartUp](https://github.com/pzfreo/partup/tree/dfd2b81d5b76cc301f9c7501d28f29fa466da1c5). It describes supported construct families and their working forms. Geometry, operation order and option combinations can restrict individual calls. The [language audit](https://github.com/pzfreo/partup/blob/main/docs/language-audit.md) distinguishes observed syntax from PartUp conventions. The [export guide](../export.md) explains diagnostics and limitations.

The optional `union`, `difference`, `intersection`, sketch `*` intersection, `precisionSweep`, `directEdit`, `readStep` and `edges(at:…)` extensions are outside this reference. The standard point selector is [`edges(near:…)`](finishes.md#multiple-point-selectors).
