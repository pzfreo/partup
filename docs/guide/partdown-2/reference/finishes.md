# Edge selection and finishing

`fillet(edges(...),radius)` rolls a round along the selected edges. `chamfer(edges(...),distance)` cuts a bevel. The current body determines which edges survive. Choose a radius that fits every selected edge. Each example below starts from fresh stock.

```ebnf
fillet|chamfer(edges(selector) [+ edges(selector) ...], length)
selector = feature | feature, vertical | feature, horizontal | feature, circular | near: triple
selector = faceGroup [, faceGroup] [, convex|concave]
faceGroup = feature[.role] [+ feature[.role] ...]
selector = pocket.floor, pocket.walls
```

Face roles include `start`, `end`, `top`, `bottom`, `left`, `right`, `front`, `back`, `sides`, `walls` and `floor`. For a blind groove open at the ends, `edges(groove.floor,stock.sides)` selects where its floor meets the stock sides. Left and right follow world −X and +X. Front and back follow −Y and +Y. Vertical means parallel to world Z; horizontal means lying in a plane of constant world Z. A face group names a union of faces. An edge shared by two groups can match in either order. Smooth seams do not count as convex or concave.

## Every edge of a feature

Both incident faces must belong to the named feature. Smooth straight seams between planes, cylinders or cones are skipped. A feature with only those seams has no edges to finish.

**`all.part`**

```text
partdown 2
part "Every edge of a feature" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  finish = fillet(edges(plate),1)
}
```

## Vertical edges

Select the upright edges of this plate, leaving its cap perimeters sharp.

**`vertical.part`**

```text
partdown 2
part "Vertical edges" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  finish = fillet(edges(plate,vertical),1)
}
```

## Circular edges

Select the circular rims of a cylinder.

**`circ.part`**

```text
partdown 2
part "Circular edges" {
  sketch p on xy { blank = circle(d:10) }
  post = extrude(p,6)
  finish = chamfer(edges(post,circular),1)
}
```

## One cap

Limit the bevel to the top perimeter.

**`cap.part`**

```text
partdown 2
part "One cap" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  finish = chamfer(edges(plate.top),1)
}
```

## Caps and sides

Join cap names with `+` before intersecting them with the side faces. Directed `start` and `end` can also identify caps.

**`rims.part`**

```text
partdown 2
part "Caps and sides" {
  sketch p on xy { blank = circle(d:10) }
  post = extrude(p,6)
  finish = fillet(edges(post.start + post.end,post.sides),1)
}
```

## Directional face

Select the common edges of one side and the lateral faces.

**`side.part`**

```text
partdown 2
part "Directional face" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  finish = chamfer(edges(plate.right,plate.sides),1)
}
```

## Multiple point selectors

Give a world point on each edge. Avoid endpoints, seams and shared vertices. Combine selections before editing so all points refer to the same body.

**`witness.part`**

```text
partdown 2
part "Multiple point selectors" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  finish = fillet(edges(near:[0,-10,6])+edges(near:[0,10,6]),1)
}
```

## Feature pairs

Select the common edge of two features. Optional `concave` or `convex` filters by the local material angle. The base of this post is concave.

**`boss.part`**

```text
partdown 2
part "Feature pairs" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on plate.top { disk = circle(d:8) }
  boss = extrude(q,4)
  finish = fillet(edges(plate,boss,concave),1)
}
```

## Pocket floor

The intersection of a blind pocket floor and its walls gives the inner rim.

**`floor.part`**

```text
partdown 2
part "Pocket floor" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on xy(6) { disk = circle(d:8) }
  dish = cut(q,depth:4)
  finish = fillet(edges(dish.floor,dish.walls),1)
}
```

## Side and wall intersection

Restrict a notch edit to convex edges between original sides and cut walls.

**`walls.part`**

```text
partdown 2
part "Side and wall intersection" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on xy(6) { notch = rect(8,10,center:[0,9]) }
  trim = cut(q,depth:6)
  finish = fillet(edges(plate.sides,trim.walls,convex),1)
}
```

## Bottom rim of a through cut

Intersect the stock bottom with the walls of a through cutter to bevel only its exit.

**`lower.part`**

```text
partdown 2
part "Bottom rim of a through cut" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch q on xy { disk = circle(d:8) }
  port = cut(q)
  finish = chamfer(edges(plate.bottom,port.walls),0.5)
}
```

## Groups of faces

A plus inside a selector joins face groups. The comma selects intersections between the two groups. This selects the plate edges along the front and back of the top cap.

**`faces.part`**

```text
partdown 2
part "Groups of faces" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  finish = fillet(edges(plate.top,plate.front + plate.back),1)
}
```

Use `edges(tube.top + tube.bottom, circular)` to select the inner and outer circular rims of both caps of an extruded tube.

## Select a profile side

For a rectangular profile named `outline`, `chamfer(edges(base.end,base.side(outline.left)),1)` bevels only the left end edge in the sketch frame. A polygon can use `base.side(outline.edge[0])` for its first input edge, and a closed path can use `base.side(outline.seg[0])`. When a sketch combines named primitive profiles (such as `outline = foot + rest`), contributing side identities survive onto the extruded boundary so `edges(body.side(rest.edge[1]), body.side(foot.top))` selects their shared wall edge. A fully consumed side, duplicated/patterned profile instance, or face split by a later 3D cut is an error.

Use `fillet(edges(near:[9,7,3]),2,run_on:false)` to require a sharp stop. PartUp reports an unsupported continuation if an unselected tangent or shallow edge could extend the chain.

**`named-side.part`**

```text
partdown 2
part "One edge" {
  sketch plan on xy { outline = rect(20,14) }
  base = extrude(plan,5)
  bevel = chamfer(edges(base.end,base.side(outline.left)),1)
}
```
