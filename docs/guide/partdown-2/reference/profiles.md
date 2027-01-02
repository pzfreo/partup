# Sketch profiles and region operators

Declare `sketch name on plane { profile = expression }`. Use pairs of local lengths. Refer only to earlier profiles. For line and arc regions, referenced profiles serve as construction geometry and unused results combine. For clarity give the final region a name. Ellipse combinations have narrower support.

```ebnf
sketch name on support { name = region ... }
rect(width, height [, center: pair] [, turn: angle] [, corner: radii])
circle(d: diameter | r: radius [, center: pair])
ellipse(width, height [, center: pair])
ngon(count, across: width [, center: pair] [, turn: angle] [, corner: radii])
polygon(points [, center: pair] [, turn: angle] [, corner: radii])
slot(from: pair, to: pair, width: length [, end_width: length])
round(region, radius) | offset(region, signedDistance)
gear(teeth, module: length [, pressure_angle: angle] [, backlash: length] [, turn: angle] [, shift: ratio] [, cone: angle] [, arcs: bool])
```

## Rectangles, circles and region algebra

`rect(width,height)` and `circle(r:radius)` or `circle(d:diameter)` default to the origin. Add with `+`, subtract with `-`, intersect with `&`. Intersection binds first. Equal precedence associates left. The rectangular clipping region limits the added disk before the bore is removed.

**`regions.part`**

```text
partdown 2
part "Rectangles, circles and region algebra" {
  sketch plan on xy {
    base = rect(16,10,corner:1)
    ear = circle(r:4,center:[8,0])
    clip = rect(22,12)
    outline = ((base + ear) & clip) - circle(d:3)
  }
  plate = extrude(plan,2)
}
```

## Regular polygons

`ngon(count,across:width)` uses distance across flats. For a hexagon the first vertex faces local +X before rotation. `center` translates the centre and `turn` rotates in degrees.

**`hex.part`**

```text
partdown 2
part "Regular polygons" {
  sketch plan on xy {
    outline = ngon(6,across:12,center:[2,1],turn:30 deg)
  }
  body = extrude(plan, 2)
}
```

## Polygon vertices and corner radii

`polygon(points)` closes the boundary. A scalar `corner` applies to each vertex. A list follows vertex order. Keep adjacent rounds small enough to fit.

**`corners.part`**

```text
partdown 2
part "Polygon vertices and corner radii" {
  sketch plan on xy {
    outline = polygon([[0,0],[12,0],[12,7],[0,7]],corner:[1,2,1,0])
  }
  body = extrude(plan, 2)
}
```

## Ellipses and clipping

`ellipse(width,height)` uses full diameters. A concentric elliptical band can be clipped by an axis-aligned rectangle. Here the result is two disconnected solids.

**`oval.part`**

```text
partdown 2
part "Ellipses and clipping" {
  sketch plan on xy {
    outline = (ellipse(14,10) - ellipse(10,6)) & rect(16,2)
  }
  body = extrude(plan, 2)
}
```

## Rotated ellipses

Supply a centre and an in-plane turn. Ellipse intersections with arbitrary profiles have restrictions.

**`tilt.part`**

```text
partdown 2
part "Rotated ellipses" {
  sketch plan on xy {
    outline = turn(ellipse(12,6,center:[1,2]),25 deg)
  }
  body = extrude(plan, 2)
}
```

## Slots

`from` and `to` locate the centres of the round ends. `width` is the full starting diameter. Omit `end_width` for parallel sides.

**`slot.part`**

```text
partdown 2
part "Slots" {
  sketch plan on xy {
    outline = slot(from:[0,0],to:[9,0],width:4,end_width:2)
  }
  body = extrude(plan, 2)
}
```

## Rounding a sketch

`round(region,radius)` changes corners in the plane before the extrusion. It affects the complete height of the new feature.

**`rounding.part`**

```text
partdown 2
part "Rounding a sketch" {
  sketch plan on xy {
    outline = round(rect(12,8),1)
  }
  body = extrude(plan, 2)
}
```

## Parallel offsets

`offset(region,distance)` expands for positive distances and shrinks for negative ones. An inset may consume an edge. An empty result fails. An ellipse inset uses an approximated normal parallel and must stay below its minimum radius of curvature.

**`inset.part`**

```text
partdown 2
part "Parallel offsets" {
  sketch plan on xy {
    outline = offset(rect(10,6),-0.5)
  }
  body = extrude(plan, 2)
}
```

### Convex arcs and inward corners

A positive offset moves a surviving convex circular arc outwards, keeping its centre. Here both semicircles grow from radius 3 to 4 mm. Their centres remain (0, 0) and (10, 0).

**`round_ends.part`**

```text
partdown 2
part "Round ends" {
  sketch plan on xy(2) {
    track = path([0,-3],line([10,-3]),arc([10,3],through:[13,0]),
                 line([0,3]),arc([0,-3],through:[-3,0]))
    outer = offset(track,1)
  }
  pad = extrude(plan,5)
}
```

A negative offset moves the boundary into the material. At the sharp reentrant corner of this L, the inset follows a quarter circle of radius 1 mm centred at the original corner (6, 6). It joins (6, 5) to (5, 6) tangentially.

**`inside_elbow.part`**

```text
partdown 2
part "Inside elbow" {
  sketch plan on xy(2) {
    angle = polygon([[0,0],[14,0],[14,6],[6,6],[6,12],[0,12]])
    inset = offset(angle,-1)
  }
  pad = extrude(plan,5)
}
```

Both sketches start at Z = 2 mm and both extrusions finish at Z = 7 mm. The signed distance changes only the planar boundary. These examples keep every edge. Larger offsets can change which edges survive.

## Gear outlines

`gear(teeth,module:value)` uses a length for module. Backlash changes tooth clearance, pressure angle controls the flank, `turn` sets orientation, dimensionless `shift` applies ISO 53 profile shift, and `cone` in [0, 90) degrees projects a transverse bevel section. Use a pressure angle strictly between 0 and 90 degrees and nonnegative backlash. In Partdown 2, `arcs` defaults to `false` (polygonal chords, at most 128 teeth, satisfying z_v × sin²(pressure angle) ≥ 2 × (1 − max(shift, 0)), which requires at least 18 teeth at 20 degrees with zero shift and cone). Passing `arcs: true` emits exact circular tip and root arcs joined by four G¹-continuous circular flank arcs per side and accepts 3 to 128 teeth under exact geometric validity guards. The inferred Partdown 3 curved default applies to omitted `arcs:` except for zero-cone spur gears below the rack undercut limit, where native publisher geometry establishes chordal teeth. Explicit arc mode and polygon mode retain their geometric guards. Internal ring gears (`inside`) remain unsupported and fail with explicit diagnostics. Inspect the geometry before using a gear pair.

**`gear.part`**

```text
partdown 2
part "Gear outlines" {
  sketch plan on xy {
    outline = gear(20,module:1,pressure_angle:20 deg,backlash:0.1,turn:5 deg)
  }
  body = extrude(plan, 2)
}
```

## Point formulas in a polygon

A point formula can generate vertices directly. A named pair can also be used as a point. The final boundary closes from the fourth corner back to the origin.

**`vertices.part`**

```text
partdown 2
part "Point formulas in a polygon" {
  let edge = formula(n,is:[n*3,6])
  let start = [0,0]
  let bottom = [[0,0],[9,0]]
  sketch p on xy {
    rim = polygon([start,bottom[1],edge(2),edge(1)])
  }
  body = extrude(p,2)
}
```

## Polygon from a point list

Bind an ordered list before the sketch. An index after a corner list selects one radius for all vertices. Reversing the vertex order reverses the traversal. A self-crossing list cannot define a simple polygon.

**`bound.part`**

```text
partdown 2
part "Polygon from a point list" {
  let vertices = [[0,0],[8,0],[4,6]]
  sketch p on xy { triangle = polygon(vertices,corner:[0,1][0]) }
  body = extrude(p,2)
}
```

## Repeated ellipses

Keep copies separated. PartUp checks disjoint bounding circles for this pattern. Each copy keeps the specified turn.

**`copies.part`**

```text
partdown 2
part "Repeated ellipses" {
  sketch plan on xy {
    outline = repeat(turn(ellipse(6,2),30 deg),at:[[-6,0],[6,0]])
  }
  body = extrude(plan, 2)
}
```

## Join an ellipse to a rectangle

Use `+` in either order with an axis-aligned ellipse and an axis-aligned rectangle. PartUp keeps the exposed rim and removes the chord inside the union. This example adds a left half ellipse of area 6π mm² to a 56 mm² rectangle.

**`elliptical-tab.part`**

```text
partdown 2
part "Elliptical tab" {
  sketch plan on xy {
    pad = rect(7,8,center:[3.5,0])
    nose = ellipse(6,8)
    outline = pad + nose
  }
  tab = extrude(plan,2)
}
```

## Raised and engraved lettering

Use `text("A",height:cap,font:bold,at:[x,y],align:center)` in a sketch. A positive length sets the capital H height. The point is the horizontal centre of the advance widths on the baseline. Text runs along local +X and ascends toward +Y. Spaces count toward alignment. Glyphs use proportional advances without kerning. Enclosed spaces in letters stay open.

**`badge.part`**

```text
partdown 2
part "Badge" {
  param cap: length = 6
  sketch plate on xy { base = rect(22,14) }
  blank = extrude(plate,3)
  sketch label on xy(3) {
    word = text("A",height:cap,font:bold,at:[0,-3],align:center)
  }
  relief = extrude(label,1)
}
```

Replace the relief line with `relief = cut(label,depth:1)` to engrave. Choose `bold` for PartUp Bold (DejaVu Sans Bold outlines) or `serif` for PartUp Serif (DejaVu Serif outlines). Both are built in and independent of installed fonts. Use printable ASCII or the precomposed characters Ć, Ń and Ś on one line, up to 64 characters and 4096 outline segments. Curves are polygonal. The compiler rejects unknown faces and unsupported characters.
