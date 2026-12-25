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
gear(teeth, module: length [, pressure_angle: angle] [, backlash: length] [, turn: angle])
```

## Rectangles, circles and region algebra

`rect(width,height)` and `circle(r:radius)` or `circle(d:diameter)` default to the origin. Add with `+`, subtract with `-`, intersect with `*` or `&`. Intersection binds first. Equal precedence associates left. The rectangular clipping region limits the added disk before the bore is removed.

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
    outline = (ellipse(14,10) - ellipse(10,6)) * rect(16,2)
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

## Gear outlines

`gear(teeth,module:value)` uses a length for module. Backlash changes tooth clearance, pressure angle controls the flank and turn sets orientation. Use a pressure angle strictly between 0 and 90 degrees and nonnegative backlash. Use at most 128 teeth and satisfy n × sin²(pressure angle) ≥ 2. The default 20 degree angle requires at least 18 teeth. Inspect the geometry before using a gear pair.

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

Replace the relief line with `relief = cut(label,depth:1)` to engrave. Choose `bold` for PartUp Bold (DejaVu Sans Bold outlines) or `serif` for PartUp Serif (DejaVu Serif outlines). Both are built in and independent of installed fonts. Use printable ASCII on one line, up to 64 characters and 4096 outline segments. Curves are polygonal. The compiler rejects unknown faces and unsupported characters.
