# PartUp documentation

PartUp turns a text description of a mechanical part or assembly into a STEP file. Choose the guide that matches the first line of your design. The language version in the file is independent of the compiler version printed by `partup --version`.

## Partdown 2

[Language reference](partdown-2/reference/index.md) · [Download 124 examples](partdown-2/reference/examples.zip)

If your file starts with `partdown 2`, [build your first part](partdown-2/index.md) or [download the printable guide and reference](partdown-2/partdown-2.pdf).

| What you want to do | Where to start |
| --- | --- |
| Change a dimension or draw a profile | [Values and sketches](partdown-2/sketches.md) |
| Place a sketch, cut a pocket or round an edge | [Solids and placement](partdown-2/solids.md) |
| Import another part or connect two components | [Files and assemblies](partdown-2/files.md) |
| Add a tolerance or diagnose a build | [Export and limits](partdown-2/export.md) |

## Partdown 3 preview

[Try a Partdown 3 part and a mixed-version project](partdown-3/index.md). PartUp 0.2.4 and later read each file's header independently. Keep existing Partdown 2 files on version 2.

## Try PartUp

Open the [**Live browser playground**](https://pzfreo.github.io/partup/playground/) to edit Partdown 2 and 3 models, drag live parameter sliders, inspect the interactive 3D B-rep view, and export STEP directly in your browser via WebAssembly (with WebMCP tool support).

For local CLI use, install prebuilt native wheels from [PyPI](https://pypi.org/project/partup/) (no Rust toolchain needed; see [other install options](https://github.com/pzfreo/partup#try-it-locally)), then generate a drilling jig from the bundled examples:

```sh
pip install partup
partup example jig > jig.part
partup info jig.part
partup build jig.part -o jig.step --render jig.png --view sheet
```

See the [example library](https://github.com/pzfreo/partup/tree/main/examples) for parts you can adapt.

See [Adoption and ecosystem](adoption.md) for public projects built with or inspired by PartUp.
