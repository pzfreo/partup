# Planes and solid operations

A solid feature names an operation in an ordered history. Start with material. Later additive operations join the running body, while cuts remove only their intersection with it. A reference to an earlier feature identifies its geometry or surviving faces.

```ebnf
xy|xz|yz [(offset)] | face | frameName | place(origin: triple, z: triple [, x: triple])
extrude(sketch, [height:] length [, from: length] [, down: bool | both: bool] [, draft: angle])
cut(sketch [, depth: length] [, from: length] [, outside: bool] [, down: bool | both: bool])
cut(sketch, depth: length [, from: length] [, down: bool], draft: angle)
revolve(sketch, axis: x|y|pair [, at: length] [, angle: angle])
cut(sketch, axis: x|y|pair [, at: length] [, angle: angle] [, outside: bool])
union|difference|intersection(first, second)
principal = (xy | xz | yz) [(offset)]
split(by: principal, half: 0|1)
cut(above: principal) | cut(below: principal)
repeat(features, count: integer, by: triple)
repeat(features, at: [triple, ...])
spin(features, count: integer, about: x|y|z [, step: angle])
mirror(features, across: xy|xz|yz)
```

A part allows 1,024 history entries. Sketches and operations each consume an entry. Use a positive height or depth. Omitted depth makes a through cut. The ordinary inward `from` rule applies to finite cuts without direction or intersection flags. For a downward extrusion on XY the source is the top cap. Positive draft narrows a one-sided pull, negative draft widens it. Keep turn magnitude above zero and at most 360 degrees. Pattern inputs must have the same additive or subtractive action.

## Linear extrusion

`extrude(sketch,height)` accepts a positional distance or `height:`. The normal of `xy` is +Z, `xz` is −Y and `yz` is +X. A plane offset follows its normal. `from` moves the start. A centred extrusion splits the full height across the plane. Use only one direction flag.

**`directions.part`**

```text
partdown 2
part "Linear extrusion" {
  sketch p on xz(2) { r = rect(10,6) }
  plate = extrude(p,4,both:true)
  sketch q on yz { disk = circle(r:1,center:[-2,0]) }
  pin = extrude(q,8,from:1,down:true)
}
```

## Draft and ellipse parallels

For a one-sided blind cut such as `cut(p,depth:2,draft:10deg)`, the entry profile is at the start after applying any `from` offset. Positive draft shrinks the section away from the entry plane. The normal displacement at distance h is h times the tangent of the angle. A downward pull reverses travel. Use a named ellipse before applying an inset. Both operations require a regular parallel.

**`draft.part`**

```text
partdown 2
part "Draft and ellipse parallels" {
  sketch p on xy { e = ellipse(12,8) }
  taper = extrude(p,2,draft:10 deg,down:true)
}
```

## Inset ellipse

Keep the inward distance below the square of the minor semiaxis divided by the major semiaxis. Offsetting an ellipse differs from subtracting the same distance from both radii.

**`parallel.part`**

```text
partdown 2
part "Inset ellipse" {
  sketch p on xy {
    oval = ellipse(10,6)
    rim = offset(oval,-0.5)
  }
  blank = extrude(p,2)
}
```

## Explicit and named planes

`place(origin:…,z:…,x:…)` sets world coordinates. PartUp normalises Z and projects X perpendicular to it. Y is Z cross X. Omit X for a default reference direction. A named frame can also support a sketch. A plain cut spans the stock.

**`frames.part`**

```text
partdown 2
part "Explicit and named planes" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  frame drill = place(origin:[0,0,3],z:[-0.6,0,0.8],x:[0,1,0])
  sketch q on drill { bit = circle(r:1) }
  port = cut(q)
}
```

## Face supports and finite cuts

On a block use `top`, `bottom`, `left`, `right`, `front` or `back`. Travel distinguishes `start` from `end`. A blind cut creates a `floor`. For outward normal n, ordinary cuts go from P − n × from to P − n × (from + depth). This pocket starts 1 mm outside the face and removes 3 mm.

**`face.part`**

```text
partdown 2
part "Face supports and finite cuts" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on plate.back { notch = rect(6,4,center:[0,3]) }
  pocket = cut(q,from:-1,depth:4)
  sketch seat on pocket.floor { disk = circle(r:1,center:[0,3]) }
  boss = extrude(seat,2)
}
```

## Intersection cut

`outside:true` discards material outside the cutting volume. A through cutter keeps the full height here.

**`trim.part`**

```text
partdown 2
part "Intersection cut" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on xy { keep = circle(r:7) }
  trimmed = cut(q,outside:true)
}
```

## Additive and subtractive turns

`revolve(sketch,axis:y,at:k)` rotates around local x = k. Local Y in an XZ sketch points along world Z. For axis X the offset sets y. Omit `angle` for 360 degrees. About local +Y, a positive quarter-turn carries the positive X radius toward the sketch normal. A negative one takes it the other way. The same rule applies after placement and to cuts. Do not combine an axis with linear depth or direction flags. Use `cut` with an axis to remove a turned tool.

**`turn.part`**

```text
partdown 2
part "Additive and subtractive turns" {
  sketch p on xz { section = rect(4,8,center:[4,0]) }
  hub = revolve(p,axis:y,at:0)
  sketch q on xz { groove = rect(2,2,center:[6,0]) }
  relief = cut(q,axis:y,angle:180 deg)
}
```

### Keep or remove a major sector

The axis belongs to the cutting sketch. With `axis:x` and no offset, the axis runs along local X through the sketch origin. A positive angle carries the positive local Y radius toward the sketch normal. A negative angle reverses the turn. An angle greater than 180 degrees sweeps the long way around.

**`sector_mask.part`**

```text
partdown 2
part "Three quarters" {
  sketch bar on xy { wall = rect(4,3,center:[0,6.5]) }
  sleeve = revolve(bar,axis:x)
  sketch mask on place(origin:[0,0,0],z:[0,-1,0],x:[1,0,0]) {
    band = rect(6,5,center:[0,6.5])
  }
  retained = cut(mask,axis:x,angle:270 deg,outside:true)
}
```

Here local X is world +X, local Y is world +Z and the sketch normal is world −Y. Starting at +Z, the cutter passes −Y and −Z before reaching +Y. With `outside:true`, the cut keeps the overlap, a 270 degree sector of volume 117π mm³. Omit `outside:true` to remove that sector and leave the 90 degree quadrant with positive Y and Z, of volume 39π mm³.

## Vector axis

A nonzero local direction [u,v] defines a line through the sketch origin. A signed offset uses the unit direction parallel to [−v,u]. The example turns half a ring around local X.

**`axis.part`**

```text
partdown 2
part "Vector axis" {
  sketch p on xy { bar = rect(6,2,center:[0,5]) }
  arc = revolve(p,axis:[1,0],angle:-180 deg)
}
```

## Union of named solids

Combine both tools. Explicit Boolean calls take two feature names and replace the running body. The two blocks overlap by 2 × 4 × 2 mm.

**`union.part`**

```text
partdown 2
part "Union of named solids" {
  sketch a on xy { r = rect(6,4) }
  left = extrude(a,2)
  sketch b on xy { r = rect(6,4,center:[4,0]) }
  right = extrude(b,2)
  result = union(left,right)
}
```

## Difference of named solids

Remove the second tool from the first. Explicit Boolean calls take two feature names and replace the running body. The two blocks overlap by 2 × 4 × 2 mm.

**`difference.part`**

```text
partdown 2
part "Difference of named solids" {
  sketch a on xy { r = rect(6,4) }
  left = extrude(a,2)
  sketch b on xy { r = rect(6,4,center:[4,0]) }
  right = extrude(b,2)
  result = difference(left,right)
}
```

## Intersection of named solids

Keep their common volume. An empty result can feed another named Boolean or an independent sweep. Union with an empty operand retains the other operand. A final empty solid or a request for a face on empty stock is an error. Explicit Boolean calls take two feature names and replace the running body. The two blocks overlap by 2 × 4 × 2 mm.

**`intersection.part`**

```text
partdown 2
part "Intersection of named solids" {
  sketch a on xy { r = rect(6,4) }
  left = extrude(a,2)
  sketch b on xy { r = rect(6,4,center:[4,0]) }
  right = extrude(b,2)
  result = intersection(left,right)
}
```

## Plane clipping

Only `xy`, `xz` and `yz` with an optional signed length offset work in these three operations. Named frames, face references and `place(...)` are unavailable here. The offset defaults to zero and follows the plane normal (+Z for XY, −Y for XZ, +X for YZ).

`half:1` and `cut(below:...)` keep the positive side. For example, `split(by:xz(3),half:1)` keeps Y ≤ −3 mm. Both `half:0` and `cut(above:...)` keep the negative side. The example below retains Z between 2 and 4 mm.

**`clip.part`**

```text
partdown 2
part "Plane clipping" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  lower = split(by:xy(1),half:1)
  upper = cut(above:xy(4))
  trim = cut(below:xy(2))
}
```

## Repeat and mirror features

Use `count` including the original and `by` for a world-space translation per step. `mirror` reflects the selected tools across a principal plane. Combine inputs with `+`. A repeated cutter still subtracts material.

**`pattern.part`**

```text
partdown 2
part "Repeat and mirror features" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on plate.top { bit = circle(r:1,center:[6,0]) }
  port = cut(q,depth:2)
  row = repeat(port,count:3,by:[0,3,0])
  other = mirror(port + row,across:yz)
}
```

## Spin a feature

`spin` rotates about a world axis through the origin. Omit `step` to distribute the copies over a full turn. Here the seed and two more stations cover a half turn.

**`spin.part`**

```text
partdown 2
part "Spin a feature" {
  sketch p on xy { disk = circle(d:2,center:[5,0]) }
  pin = extrude(p,3)
  pins = spin(pin,count:3,step:90 deg,about:z)
}
```

### Spin a named depth cut

Pass the cut feature to `spin` to repeat the holes it makes. The count includes the original position. Without an explicit step, four positions are spaced 90 degrees apart.

**`radial_ports.part`**

```text
partdown 2
part "Nested frames" {
  sketch plan on xy {
    outer = rect(32,32) - rect(26,26)
    inner = rect(20,20) - rect(14,14)
    frames = outer + inner
  }
  stock = extrude(plan,8)
  sketch tool on yz(17) { port = circle(r:1,center:[0,4]) }
  bore = cut(tool,depth:11)
  ports = spin(bore,count:4,about:z)
}
```

The first tool starts at X = 17 mm and travels 11 mm toward −X. It crosses the outer frame from X = 16 to 13 mm, passes through air, then crosses the inner frame from X = 10 to 7 mm. The gap counts toward the depth. Each station cuts two 3 mm walls, giving eight bore walls across the two separate frames. The total removed volume is 24π mm³.

## Inline sketch placement

The explicit origin anchors local [0,0]. Local Z gives the normal and X fixes rotation in the plane. In this example the profile centre is 10 mm from the world origin.

**`placed.part`**

```text
partdown 2
part "Inline sketch placement" {
  sketch p on place(origin:[10,0,0],z:[1,0,1],x:[0,1,0]) {
    face = rect(4,6)
  }
  block = extrude(p,2,both:true)
}
```

## Centred cut

`both:true` centres a finite cut on the sketch plane, dividing the requested depth equally between directions. The cutter below spans the whole plate. Without a depth, `cut(q,both:true)` is equivalent to `cut(q)`. Both extend through all the stock, even when the sketch plane is off centre. Supply a depth to use `from` or `down`.

**`centred.part`**

```text
partdown 2
part "Centred cut" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on xy(3) { tool = circle(d:4) }
  port = cut(q,depth:8,both:true)
}
```

## Unequal spacing

`repeat(stud,at:[[0,0,0],[8,1,0],[12,4,2]])` keeps the original stud and places two more using world offsets from the original. The zero offset is optional. Copies of cuts subtract material.

**`unequal-spacing.part`**

```text
partdown 2
part "Unequal spacing" {
  sketch plan on xy { pin = circle(r:1) }
  stud = extrude(plan,4)
  pins = repeat(stud,at:[[0,0,0],[8,1,0],[12,4,2]])
}
```
