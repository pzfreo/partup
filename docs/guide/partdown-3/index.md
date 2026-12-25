# Partdown 3 preview

PartUp reads the language version from each file. This preview is available in development builds after 0.2.3. Use it to try designs and check the resulting geometry before relying on it.

## Try a part

Save this as `pad.part`. The millimetre literal gives `width` its length type. The lower bound is 4 mm and the upper bound is 12 mm.

```text
partdown 3
part "Pad" {
  param width = 8 mm in 4..12 mm
  sketch base on xy { outline = rect(width, 5 mm) }
  pad = extrude(base, 2 mm)
}
```

```sh
partup info pad.part --json
partup build pad.part --set width=9 -o pad.step
```

The default volume is 80 mm³. The override gives 90 mm³. A width of 13 fails the range check. JSON reports the root document's language as `"partdown_version": 3`. Run `partup --version` for the version of the compiler itself.

## Mix versions in one project

Save this Partdown 2 file as `holder.part` beside the pad. Run `partup check holder.part`. You should see a 10 × 5 × 2 mm solid.

```text
partdown 2
part "Holder" {
  use p = part("pad.part", width:10)
  stock = import(p)
}
```

Each imported part or nested assembly keeps its own header. The parent can override a parameter without changing the child's language. A Partdown 2 parameter still needs a type, for example `param width: length = 8 mm`. Changing just the version header can change what a file means.

### Override a dimension safely

Try changing `width:10` to `width:1 cm` in the holder. Both set the pad width to 10 mm. An angle such as `width:10 deg` fails before export. PartUp checks the argument against the parameter type and range in the receiving file, including parameters declared after a sketch. This applies to assembly components too. A bare command-line override uses the receiving parameter's native units.

## Scope of the preview

PartUp shares its existing [part and assembly operations](../partdown-2/reference/index.md) across versions. The preview uses the same geometry rules where no separate version rule has been established. This is a compatibility choice. It does not establish that every shared form has identical meaning in both languages.

- Omit the parameter type only for a literal in `mm`, including a signed literal. Use an explicit type for expressions, counts, angles and ratios.
- Continue to write lengths with units. PartUp still accepts contextual bare numbers in shared syntax.
- Scaled imports, variable-pitch helix lists, modelled threads, nested plot grids and inch literals remain unsupported. The existing gear undercut check still applies.
- Unknown versions fail at the header. PartUp never retries a failed document in another language version.

See the [pinned public syntax observations](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#partdown-3-source-observations) for the evidence behind this preview.
