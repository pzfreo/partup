# Holes, frames and shells

A hole uses an existing support, a point or point pattern, and a diameter. Supply a positive depth for a blind hole. Frame definitions expose local coordinates to later operations and assemblies.

```ebnf
hole(support, at: pointOrPattern, d: length [, depth: length] [, entry])
entry = countersink_d: length [, countersink_angle: angle] | counterbore_d: length, counterbore_depth: length
frame name = place(origin: triple, z: triple [, x: triple])
frame name = place(face, at: pair|triple [, x: triple])
frame name = axis(holeName, at: face)
frame name = track(sketch)
frame name = spin(place(...), count: integer, about: x|y|z)
shell(open: opening [+ opening ...], wall: length)
opening = feature.face | feature.near(triple)
offset(faceTarget [+ faceTarget ...], by: length)
offset(feature.side(profile.seg[i]|edge[i])[.near(triple)], by: length, within: sketch [, down: bool])
faceTarget = feature.face | feature.near(triple)
```

A hole accepts a local pair, a world triple on a principal cap or a list. Use local pairs for explicit frames. A frame drill travels along negative frame Z. Countersinks and counterbores are alternative entries. In a shell, select distinct openings on one feature. See [spun frame sets](imports.md#stock-with-a-parameter) for circular placement.

## Through holes and countersinks

`at` accepts a pair, a list or a placement pattern. The larger entry diameter defines a countersink that defaults to a 90 degree included angle (overridable via `countersink_angle: <angle>` strictly between 0 and 180 degrees). The frame set has one axis per station.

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

`shell(open:faces,wall:thickness)` removes openings and leaves an inward wall. Combine named openings and world-space points with `+`. A point must lie inside one planar face bounded by lines, circular arcs or circles. For a tray with rounded edges, use the immediately preceding finish name in `rounded.near([0,0,6])` if the point lies inside the surviving cap. A bore elsewhere on the cap is fine. Points inside holes, on boundaries or selecting duplicate openings fail.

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

## Vary the wall thickness

Each `except` entry pairs a retained planar face with its total inward thickness in mm. Use distinct faces of the same feature. An opening cannot also be a wall. Here the bottom is 2 mm thick and the four sides are 1 mm thick. The cavity measures 8 × 6 × 4 mm.

**`uneven-shell.part`**

```text
partdown 2
part "Small bin" {
  sketch base on xy { outline = rect(10,8) }
  stock = extrude(base,6)
  bin = shell(open:stock.end,wall:1,except:[[stock.start,2]])
}
```

## Raise or recess part of a side

Use `seg[i]` for a path and `edge[i]` for a polygon. Indices start at zero in source order. A loft uses the first section’s outline. An optional `.near([x,y,z])` after `side(...)` identifies a current face by a world point. Choose a point inside the target face. The projection starts at the independent mask plane and follows its positive normal unless `down:true` reverses it. Positive `by` adds material and negative values remove it. Zero leaves the solid unchanged.

**`side-detail.part`**

```text
partdown 2
part "Side detail" {
  sketch s on xy {
    skin = path([0,0],line([10,0]),line([10,8]),line([0,8]))
  }
  body = extrude(s,6)
  sketch zone on xy(3) { patch = rect(4,4,center:[10,4]) }
  tab = offset(body.side(skin.seg[1]).near([10,4,2]),by:1,within:zone,down:true)
}
```

The tab adds 4 × 3 × 1 mm. For the `feature.side(...)` form, `offset(...)` always requires a `within:` mask whose projected volume intersects the proposed added (for positive `by`) or removed (for negative `by`) side layer; omitting `within:` from a `feature.side(...)` offset fails with `expected "," in offset(...)`. A mask that only touches or misses the layer fails with an explicit offset-mask diagnostic. Every intersection in the mask's projection direction participates, including the far side of a continuous revolved face. Use a single path or polygon outline and a coordinate plane for the mask. Ambiguous selections and unsupported face offsets fail. To offset an entire face without a mask, use the separate unmasked `offset(feature.near(...), by: ...)` form below.

For a plain blind hole on a recessed frame, measure depth inward from the frame. The tool clears material outward to the exterior, including intervening walls across air gaps.

## Offset a sloping polygon side

Edge 1 joins the second vertex to the third. The wall follows x = 10 − 3z/4. A normal offset of 1 mm moves its intersection with a horizontal line by 1.25 mm. The 4 × 2 mm window therefore adds 10 mm³. Use `by:-1` to recess the same area.

**`wedge-pad.part`**

```text
partdown 2
part "Sloping pad" {
  let lower = [[-10,-6],[10,-6],[10,6],[-10,6]]
  let upper = [[-10,-6],[4,-6],[4,6],[-10,6]]
  sketch a on xy { outline = polygon(lower) }
  sketch b on xy(8) { outline = polygon(upper) }
  wedge = loft([a,b])
  sketch window on yz { patch = rect(4,2,center:[0,4]) }
  pad = offset(wedge.side(outline.edge[1]),by:1,within:window)
}
```

## Offset a whole face

To shift one or more complete faces along their outward normals without a mask, select faces with `feature.near([x,y,z])` or a named face selector (such as `feature.top` or `feature.end`), combined with `+` when editing several faces together. Positive `by` moves the face outward and extends adjacent surfaces; negative `by` moves it inward; zero leaves the solid unchanged. This form does not take `within:` — adding `within:` to a plain `feature.near(...)` or named face offset fails with `expected ")" in offset(...)`. Offsetting an entire solid uniformly (whole-solid dilation) is a separate operation not covered by face `offset`.

**`face-offset.part`**

```text
partdown 2
part "Whole face offset" {
  sketch base on xy { outline = rect(16,10) }
  block = extrude(base,6)
  extended = offset(block.near([8,0,3]),by:1)
}
```

The 16 × 10 × 6 mm block starts at 960 mm³. Offsetting the `+X` face outward by 1 mm shifts the entire 10 × 6 mm face, adding 60 mm³ for a final volume of 1,020 mm³. By contrast, `offset(feature.side(...), by: 1, within: mask)` only displaces the patch clipped by `mask`.

## Thread pilots

Replace `d:3.3` with `thread:"M4"` to record a tapped-hole designation and drill a 3.3 mm pilot. Supported ISO metric coarse tapping-drill pilots are `"M3"` (2.5 mm), `"M4"` (3.3 mm), `"M5"` (4.2 mm), `"M6"` (5.0 mm), `"M8"` (6.8 mm), `"M10"` (8.5 mm), and `"M12"` (10.2 mm). Add `depth:5` for a blind 5 mm bore. The STEP shape contains only the pilot and the designation stays in the evaluated model. Other thread sizes require an explicit pilot diameter instead of shorthand.

**`thread-pilots.part`**

```text
partdown 2
part "Pilot pair" {
  sketch base on xy { outline = rect(30,18) }
  stock = extrude(base,9)
  tapped = hole(stock.top,at:[-6,0],thread:"M4",depth:5)
  through = hole(stock.top,at:[6,0],thread:"M5")
}
```

## Circular tracks

A track names a circle in an earlier sketch on XY, XZ or YZ. Here the centre is (3, −2, −1) mm in world coordinates. The sketch lies at Y = −2 mm because the XZ normal points toward −Y.

**`track.part`**

```text
partdown 2
part "Eccentric disk" {
  sketch race on xz(2) { rim = circle(r:4,center:[3,-1]) }
  disk = extrude(race,6,both:true)
  frame rail = track(race)
}
```

The model retains the original circle in `metadata.tracks`. It supplies no fixed attachment pose or follower motion. STEP contains the disk alone.
