# Holes, frames and shells

A hole uses an existing support, a point or point pattern, and a diameter. Supply a positive depth for a blind hole. Frame definitions expose local coordinates to later operations and assemblies.

```ebnf
hole(support, at: pointOrPattern, d: length [, depth: length] [, entry])
entry = countersink_d: length | counterbore_d: length, counterbore_depth: length
frame name = place(origin: triple, z: triple [, x: triple])
frame name = place(face, at: pair|triple [, x: triple])
frame name = axis(holeName, at: face)
frame name = spin(place(...), count: integer, about: x|y|z)
shell(open: opening [+ opening ...], wall: length)
opening = feature.face | feature.near(triple)
```

A hole accepts a local pair, a world triple on a principal cap or a list. Use local pairs for explicit frames. A frame drill travels along negative frame Z. Countersinks and counterbores are alternative entries. In a shell, select distinct openings on one feature. See [spun frame sets](imports.md#stock-with-a-parameter) for circular placement.

## Through holes and countersinks

`at` accepts a pair, a list or a placement pattern. The larger entry diameter defines a 90 degree countersink. The frame set has one axis per station.

**`holes.part`**

```text
partdown 2
part "Through holes and countersinks" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  bores = hole(plate.top,at:row(from:[-6,0],to:[6,0],count:2),
    d:3,countersink_d:6)
  frame seats = axis(bores,at:plate.top)
}
```

## Counterbores and face frames

`place(face,at:pair)` uses local face coordinates. A triple projects a world point onto the face. Use an explicit frame for the drill. A counterbore needs both the larger diameter and its depth.

**`counterbore.part`**

```text
partdown 2
part "Counterbores and face frames" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  frame entry = place(origin:[0,0,6],z:[0,0,1])
  frame top = place(plate.top,at:[0,0])
  frame base = place(plate.bottom,at:[2,3,8])
  bore = hole(entry,at:[0,0],d:2,counterbore_d:5,counterbore_depth:2)
}
```

## Blind holes and floor axes

Depth is measured inward. Reference the hole floor for a frame at the blind end. A bottom face reverses the local Y direction on this plate.

**`blind.part`**

```text
partdown 2
part "Blind holes and floor axes" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  blind = hole(plate.bottom,at:[3,2],d:4,depth:3)
  frame end = axis(blind,at:blind.floor)
}
```

## Plane-supported drilling

A principal plane with a signed offset can locate a hole without a named cap.

**`planehole.part`**

```text
partdown 2
part "Plane-supported drilling" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  bore = hole(xy(6),at:[0,0],d:3)
}
```

## Open shells

`shell(open:faces,wall:thickness)` removes openings and leaves an inward wall. Combine named openings and world-space points with `+`. A point must identify one trimmed planar polygon interior. Boundaries, holes and duplicates fail.

**`cup.part`**

```text
partdown 2
part "Open shells" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  tray = shell(open:plate.top+plate.near([12,0,3]),wall:1)
}
```

## Loft shells

`loft` joins compatible sections on parallel planes in list order. For two concentric circles, PartUp measures the side wall normal to the cone and the closed floor axially. Other loft walls can be approximate.

**`cone.part`**

```text
partdown 2
part "Loft shells" {
  sketch a on xy { r = circle(r:6) }
  sketch b on xy(4) { r = circle(r:3) }
  stock = loft([a,b])
  cup = shell(open:stock.end,wall:1)
}
```

## World-space hole stations

For a principal cap, triples are projected onto its plane. Unlike local pairs on a bottom cap, world triples keep their world positions. The final coordinate of each station is discarded on XY.

**`world.part`**

```text
partdown 2
part "World-space hole stations" {
  let points = [[-5,2,8],[5,2,8]]
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  bores = hole(plate.bottom,at:points,d:2)
}
```

## Drilling repeated circular seats

A blind cut can leave several complete circular floors in one plane. Each local drill centre must fall strictly inside one disk. Use the same floor for the axis frames to put their origins at the seats, here 4 mm above the base. A sketch still requires a unique support.

**`seats.part`**

```text
partdown 2
part "Recessed fasteners" {
  let stations = [[-7,2],[5,2]]
  sketch stock on xy { outline = rect(40,30) }
  plate = extrude(stock,6)
  sketch seats on xy(6) { pads = repeat(circle(r:3),at:stations) }
  pockets = cut(seats,depth:2)
  holes = hole(pockets.floor,at:stations,d:2)
  frame axes = axis(holes,at:pockets.floor)
}
```
