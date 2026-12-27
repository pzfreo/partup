# Sibling files and mesh stock

Keep these files in the same directory. A part dependency ends in `.part`. If it is missing, the loader also tries `.part.txt`. Nested dependencies resolve beside the root design. The loader rejects directory traversal and cycles. PartUp limits part dependencies to 1 MiB each, 16 levels and 1,024 reads per evaluation.

```ebnf
use alias = part("name.part" [, parameter: value ...])
import(alias | "name.part" | "name.step") | import("name.stl")
cut(import: alias | "name.part" [, origin: place(...)] [, outside: bool])
```

## Stock with a parameter

A sibling can provide scalar declarations, frames and geometry. This block doubles as the base for the assembly examples. The two seats rotate together with their local axes.

**`block.part`**

```text
partdown 2
part "Stock with a parameter" {
  param width: length = 24 in 16..32
  let height = 4
  sketch plan on xy { blank = rect(width,16) }
  plate = extrude(plan,height)
  frame base = place(origin:[0,0,0],z:[0,0,1])
  frame top = place(plate.top,at:[0,0],x:[1,0,0])
  frame seats = spin(place(origin:[6,0,4],z:[0,0,1]),count:2,about:z)
}
```

## Tool or component

The peg extends from its base frame along local Z. Its diameter is overridable. It can also serve as a subtractive tool.

**`peg.part`**

```text
partdown 2
part "Tool or component" {
  param dia: length = 4 in 2..6
  sketch p on xy { disk = circle(d:dia) }
  pin = extrude(p,8)
  frame foot = place(origin:[0,0,0],z:[0,0,1])
  frame tip = place(origin:[0,0,8],z:[0,0,1])
}
```

## Quoted filenames

`import` as the first feature loads solid stock, and a later `import` unions another sibling part into the running body. In a cut the same filename syntax subtracts a tool (or intersects it with `outside:true`). A quoted file uses its default parameters. Save `block.part` and `peg.part` first.

**`literal.part`**

```text
partdown 2
part "Quoted filenames" {
  stock = import("block.part")
  bore = cut(import:"peg.part")
}
```

**`join_import.part`**

```text
partdown 2
part "Join imported solid" {
  stock = import("block.part")
  pin = import("peg.part")
}
```

**`overlap_import.part`**

```text
partdown 2
part "Intersect imported solid" {
  stock = import("block.part")
  common = cut(import:"peg.part",outside:true)
}
```

## Aliases and placed cutters

Declare a header alias to override parameters and read its values through dotted names. A later `use` can supply a cutter. Place the tool origin so that it crosses the entire plate. This example needs `block.part` and `peg.part`.

**`named.part`**

```text
partdown 2
part "Aliases and placed cutters" {
  let span = 28
  use slab = part("block.part",width:span)
  let x = slab.width / 4
  stock = import(slab)
  use die = part("peg.part",dia:3)
  bore = cut(import:die,origin:place(origin:[x,0,-1],z:[0,0,1]))
}
```

## Binary STL

`import("tetra.stl")` loads a sibling binary STL. If absent, PartUp reads Base64 from `tetra.stl.txt`. Save the data below under that exact name. It encodes four outward-facing triangles of a tetrahedron with three 6 mm legs. Imported meshes can be faceted or reconstructed. Check small features carefully.

**`mesh.part`**

```text
partdown 2
part "Binary STL" {
  stock = import("tetra.stl")
}
```

**`tetra.stl.txt`**

```text
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAEAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAwEAAAAAAAADAQAAAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAMBAAAAAAAAAAAAAAAAAAAAAAAAAwEAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADAQAAAAAAAAMBAAAAAAAAAAAAAAAAA
AAAAAAAAAADAQAAAAAAAAAAAAAAAAAAAwEAAAAAAAAAAAAAAAAAAAMBAAAA=
```

## STEP stock

Build `block.part` from this page with `partup build block.part`. Save the following design in the same folder as `block.step`. The centre of the imported block becomes the local origin.

```partdown
partdown 2
part "Centred block" {
  stock = import("block.step",origin:[0,0,2])
  sketch pilot on xy { bore = circle(r:2) }
  hole1 = cut(pilot)
}
```

Omit `origin` to keep file coordinates. Use `origin:place(origin:[0,0,2],z:[0,0,1],x:[0,1,0])` to express the stock in a rotated source frame. A `.step` or `.stp` import can supply the initial stock or join into existing stock and carries no parameter history.

The native STEP reader rejects stock that cannot be validated within its healing limits. The published AirTag tray currently reaches this limit before its first cut.
