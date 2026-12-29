# Partdown 2 language guide

Partdown describes a mechanical part as a sequence of named operations. Draw a region on a plane, give it thickness, then use its faces to locate the next operation. PartUp reads that history and builds a STEP model.

This guide covers the core language accepted by [PartUp at 75c507e](https://github.com/pzfreo/partup/tree/75c507e29c75df9c87db1ed3a616362c7b1c04ef) with default features. It is an independent implementation guide. Public designs establish many spellings. Where several readings are possible, the rules below describe PartUp's choices.

## Make a spacer

Save this file as `spacer.part`. The rectangle and circle share a centre. Subtracting the circle before extrusion leaves a through bore.

```text
partdown 2
part "Spacer" {
  param bore: length = 8 in 4..12
  sketch plan on xy {
    ring = rect(40, 20) - circle(d: bore)
  }
  body = extrude(plan, 5)
}
```

With [PartUp installed](https://github.com/pzfreo/partup#try-it-locally), inspect the default part, then make a version with a 10 mm bore — or paste the spacer straight into the [live browser playground](https://pzfreo.github.io/partup/playground/) to inspect it in 3D and export STEP with no installation.

```sh
partup check spacer.part
partup info spacer.part
partup build spacer.part --set bore=10 -o wide.step
```

Both versions measure 40 × 20 × 5 mm. Check the volume to tell them apart. The default removes a cylinder of radius 4 mm, leaving 4000 − 80π ≈ 3748.67 mm³. The wider bore leaves 4000 − 125π ≈ 3607.30 mm³. Choose a new output name for each build. PartUp refuses to overwrite a file.

## Where to go next

[Look up a construct](reference/index.md) or [download all 124 examples](reference/examples.zip).

- [Values and sketches](sketches.md) covers units, expressions, profiles and patterns.
- [Solids and placement](solids.md) explains directions, face names, cuts and finishing.
- [Files and assemblies](files.md) shows how to reuse a part and connect two components.
- [Export and limits](export.md) covers tolerances, evidence and diagnostics.

[Download the printable guide and reference](partdown-2.pdf)
