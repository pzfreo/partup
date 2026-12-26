# Surface features and sculpting

These features have narrower geometry requirements than simple prismatic stock. Inspect the exported shape at the intended scale. Sample spacing is not a bound on surface error.

```ebnf
skin(grid, thick: length)
cut(surface: grid, toward: triple)
cut(sew: [[railA,railB], ..., [railN,railA]])
extrude(sketch, length, wrap: sphere.sides)
sculpt([brush, ...], blend: length, detail: length)
sculpt([slab(region, thickness, on: xy|xz|yz, round: radius), brush, ...],
       blend: length, detail: length)
ball(centre, d: length|triple [, pair: bool] [, blend: length])
limb(centres, d: diameters [, pair: bool] [, blend: length])
group([brush, ...] [, at: triple] [, pair: bool] [, blend: length])
cut([slab(rect(w,d), h, on: xy, turn: triple, at: triple [, pair: bool]), ...],
    blend: length)
raise(brush, by: length [, blend: length])
group([slab(region, thickness, on: xy, round: radius)], at: triple)
```

A group can mix slabs, balls and limbs. Its `at` translation moves all members together before pairing. In a raise, put the optional `turn` triple inside the ball call and `by` outside it. These are sampled or interpolated models. The [compatibility notes](https://github.com/pzfreo/partup/blob/main/docs/compatibility.md) describe PartUp’s geometric assumptions.

## Thickened grid

`skin(grid,thick:h)` takes a named grid of coplanar spatial points. The grid below lies in the XZ plane. PartUp thickens it symmetrically.

**`skin.part`**

```text
partdown 2
part "Thickened grid" {
  let net = [[[1,2,4],[4,2,4],[7,2,4]],
             [[1,2,9],[4,2,9],[7,2,9]]]
  panel = skin(net,thick:2)
}
```

## Unevenly spaced grids

The two grid directions can meet at an oblique angle. Each row must repeat the same column spacing, and each column must repeat the same row spacing. Points must advance in order. Curved or folded grids fail.

**`skew-sheet.part`**

```text
partdown 2
part "Skew sheet" {
  let net = [[[0,0,0],[3,0,4],[12,0,16]],
             [[3,6,4],[6,6,8],[15,6,20]]]
  panel = skin(net,thick:2)
}
```

The first row is 20 mm long. The second row shifts 5 mm along the first and 6 mm across it. The area is 120 mm² and the volume is 240 mm³.

## Sewn cutting strips

A plot formula returns a spatial rail. Pair consecutive rails to form ruled strips, closing the last strip against the first. Use 3 to 16 strips with matching sample counts of 4 to 512. This tool has a square cross-section.

**`sew.part`**

```text
partdown 2
part "Sewn cutting strips" {
  let rail = formula(x,y,is:plot(t,from:0,to:1,count:5,
    at:[x,y,8*t-1]))
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  opening = cut(sew:[
    [rail(-2,-2),rail(2,-2)],
    [rail(2,-2),rail(2,2)],
    [rail(2,2),rail(-2,2)],
    [rail(-2,2),rail(-2,-2)]])
}
```

## Spherical wrap

A full turn of a semicircle supplies a sphere. The polygon sketch plane must pass through its centre. PartUp projects the straight-sided outline onto the sphere and adds radial thickness. Keep the patch small and free of holes.

**`wrap.part`**

```text
partdown 2
part "Spherical wrap" {
  sketch p on xz {
    half = path([0,-10],arc([0,10],through:[10,0]))
  }
  globe = revolve(p,axis:y)
  sketch badge on xy { rim = polygon([[-2,-1],[2,-1],[0,2]]) }
  patch = extrude(badge,1,wrap:globe.sides)
}
```

## Limb, ball and local raise

`limb` pairs a sequence of centres with diameters. A triple gives the three diameters of an ellipsoid. `raise` changes the surface locally. The outer blend is the default smoothing distance. Smaller `detail` requests finer sampling and can cost much more memory.

**`brush.part`**

```text
partdown 2
part "Limb, ball and local raise" {
  body = sculpt([
    limb([[0,0,0],[0,0,5]],d:[4,4]),
    ball([0,0,5],d:[5,5,4],blend:0.4),
    raise(ball([2,0,3],d:[2,2,3],turn:[0,0,0]),by:0.4)
  ],blend:0.2,detail:0.4)
}
```

## Rounded slab and ellipsoid

The grouped form positions a rounded XY slab and blends it with one ellipsoid. Keep the slab round no larger than half its thickness. This form has a specific brush order.

**`group.part`**

```text
partdown 2
part "Rounded slab and ellipsoid" {
  body = sculpt([group([slab(rect(10,8),3,on:xy,round:1)],
    at:[0,0,0]),ball([0,0,3],d:[5,5,5])],blend:0.5,detail:0.5)
}
```

## Variable limb stations

A diameter triple at each centre varies the cross-section in three directions. This two-station limb grows wider toward the upper end.

**`limb.part`**

```text
partdown 2
part "Variable limb stations" {
  body = sculpt([limb([[0,0,0],[0,0,6]],
    d:[[3,4,3],[5,6,5]])],blend:0,detail:0.5)
}
```

## Sample an inclined sheet

A nested plot supplies rows to `skin`. For example, `let rows=plot(v,from:0,to:1,count:3,at:plot(u,from:0,to:1,count:4,at:[12*u,6*v,5*u]))` followed by `sheet=skin(rows,thick:2)` gives a 13 × 6 mm sheet with a 5 mm rise. Each plot variable remains local. The same planar grid constraints apply as for literal grids.

**`inclined-sheet.part`**

```text
partdown 2
part "Inclined sheet" {
  let rows = plot(v,from:0,to:1,count:3,
    at:plot(u,from:0,to:1,count:4,at:[12*u,6*v,5*u]))
  sheet = skin(rows,thick:2)
}
```

## Slab with posts

Place slabs on XY, XZ or YZ anywhere in the outer list of balls and limbs. Each slab is centred on its plane. The round radius can range from zero to half the thickness. Subsequent limbs and balls use world coordinates. A zero blend joins the sampled shapes without smoothing the junction.

**`twin-posts.part`**

```text
partdown 2
part "Twin posts" {
  body = sculpt([
    slab(rect(10,6),2,on:xy,round:0.5),
    limb([[-2,0,-2],[-2,0,2]],d:[2,2]),
    limb([[2,0,2],[2,0,-2]],d:[2,2])
  ],blend:0,detail:0.15)
}
```

## Cut toward one side of a plane

Use the same planar grid as for `skin`. The direction selects the side to remove. It must have a nonzero component normal to the grid. The cutter extends from the finite parallelogram past the stock along that normal. Reversing the sample order preserves the selected side.

**`inclined-cut.part`**

```text
partdown 2
part "Sloping roof" {
  sketch s on xy { a = rect(8,6) }
  stock = extrude(s,10)
  let net = plot(v,from:-1,to:1,count:3,
    at:plot(u,from:-1,to:1,count:4,at:[9*u,6*v,4+3*u]))
  slope = cut(surface:net,toward:[0,0,1])
}
```

The roof rises with X and has mean height 4 mm. The remaining volume is 192 mm³. Reversing the direction leaves 288 mm³.

## Mirrored brush group

A group formula can take arguments. For example, `let knob=formula(x,is:group([ball([0,0,0],d:4)],at:[x,0,0]))` places a ball with `knob(3)`. PartUp reflects the whole group across YZ before joining it to the rest. Here the spheres overlap. The group blend also supplies the default for its children. With smoothing, order can matter. Nested pairs and grouped raises are unsupported.

**`paired-spheres.part`**

```text
partdown 2
part "Mirrored brush group" {
  param sizeD:length = 4
  let lobes = formula(is:group([
    ball([1,0,0],d:sizeD)
  ],pair:true))
  body = sculpt([lobes()],blend:0,detail:0.2)
}
```

## Cut a pair of slots

This form requires a build after PartUp 0.2.5. The first slab spans Z from −1 to 1. Turning a 4 mm tool through 90 degrees about Y makes it pass through the plate. PartUp applies turns about X, Y and Z in order before translation. Pairing reflects the placed tool across YZ. With no smoothing, the target volume is 96 − 2 × 4 = 88 mm³ before sampling.

**`paired-slots.part`**

```text
partdown 2
part "Cut a pair of slots" {
  plate = sculpt([
    slab(rect(8,6),2,on:xy,round:0),
    cut([slab(rect(4,2),1,on:xy,turn:[0,90 deg,0],
              at:[2,0,0],pair:true)],blend:0)
  ],blend:0,detail:0.125)
}
```
