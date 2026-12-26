# Paths, strokes and placement patterns

A path starts at a local point. Each segment begins at the last endpoint. PartUp closes a remaining gap with a straight edge. A stroke follows an open centreline with a round pen.

```ebnf
path(start, segment, ...)
line(end) | spline(points [, smooth: start|end|both])
arc(end, through: pair)
arc(end, center: pair | radius: length, way: cw|ccw)
stroke(points, width: length) | stroke(start, segment, ..., width: length)
move(region, by: pair) | mirror(region, across: x|y)
turn(region, angle) | rotate(region, angle)
spin(region, count: integer [, step: angle]) | repeat(region, at: pattern)
spread(field, step: length, margin: length, stagger: true|false)
spread(field, step: length, margin: length, center: pair)
row(from: pair, to: pair, count: integer)
grid(center: pair, count: pair, step: pair)
ring(center: pair, d: length, count: integer [, start: angle] [, step: angle])
mirrored(points, across: x|y|both)
plot(variable, from: scalar, to: scalar, count: integer, at: pair)
```

## Line and three-point arc

`arc(end,through:point)` chooses the arc through an intermediate point. The end appears first. The final line back to the start is implicit.

**`arc.part`**

```text
partdown 2
part "Line and three-point arc" {
  sketch plan on xy {
    outline = path([0,-3],line([8,-3]),
      arc([8,3],through:[11,0]),line([0,3]))
  }
  body = extrude(plan, 2)
}
```

## Arc by centre

For `arc(end,center:point,way:ccw)` both endpoints must lie at the same radius. Direction is clockwise or counterclockwise viewed from positive local Z.

**`centre.part`**

```text
partdown 2
part "Arc by centre" {
  sketch plan on xy {
    outline = path([0,0],line([4,0]),arc([0,4],center:[0,0],way:ccw))
  }
  body = extrude(plan, 2)
}
```

## Arc by radius and stroke

`stroke(start,steps...,width:w)` takes a full width. A radius must span at least half the chord and selects the minor arc. Use `way:cw` or `way:ccw`.

**`pen.part`**

```text
partdown 2
part "Arc by radius and stroke" {
  sketch plan on xy {
    outline = stroke([0,4],arc([4,0],radius:4,way:cw),width:1)
  }
  body = extrude(plan, 2)
}
```

## Interpolating splines

`spline(points)` continues from the previous endpoint through the supplied samples. The last sample is the new endpoint. Supply at least two further points. A named list also works.

Use `smooth:end` before a straight run to match its direction. For example, `spline([[2,3],[4,4]],smooth:end),line([8,4])` leaves the spline horizontally. Use `smooth:start` for the preceding line and `smooth:both` for a line at each end. A Boolean clip can use strictly advancing collinear spline stations. Curved spline clipping remains unsupported.

**`curve.part`**

```text
partdown 2
part "Interpolating splines" {
  sketch plan on xy {
    outline = path([0,0],line([8,0]),
      spline([[9,2],[9,4],[8,6]]),line([0,6]))
  }
  body = extrude(plan, 2)
}
```

### Four stations between lines

Count the endpoint of the preceding line as the first station. For an open run with exactly four stations and no `smooth` option, PartUp fits one cubic through all four. It uses centripetal spacing. Each parameter interval is proportional to the square root of the distance between successive stations.

**`arch.part`**

```text
partdown 2
part "Arch" {
  sketch plan on xy {
    outline = path([0,-2],line([0,0]),spline([[4,3],[15.25,3],[19.25,0]]),
                   line([19.25,-2]))
  }
  pad = extrude(plan,3)
}
```

The first line ends at (0, 0). The three chords have lengths 5, 11.25 and 5 mm, so their parameter intervals are in the ratio 2 to 3 to 2. Using parameters 0, 2, 5 and 7, the curve peaks at (9.625, 3.675) when the parameter is 3.5. It rises above the two inner stations even though both have Y = 3 mm. The neighbouring lines do not impose tangents. This four-point rule does not describe longer lists, explicit smoothing or closed periodic plots.

## Move, mirror and turn

`move` adds a local displacement. `mirror` reflects across one local axis. `turn` and `rotate` rotate about the origin, positive counterclockwise. Nested calls apply from inside out.

**`shift.part`**

```text
partdown 2
part "Move, mirror and turn" {
  sketch plan on xy {
    outline = move(mirror(turn(rect(4,2,center:[3,0]),90 deg),
      across:x),by:[1,2])
  }
  body = extrude(plan, 2)
}
```

## Rotated copies

`spin` includes the seed in the count and rotates the shape itself. The optional step replaces the equal full-turn spacing.

**`radial.part`**

```text
partdown 2
part "Rotated copies" {
  sketch plan on xy {
    outline = spin(rotate(rect(3,1,center:[6,0]),10 deg),count:4,step:80 deg)
  }
  body = extrude(plan, 2)
}
```

## Linear rows

Include both endpoints in the total count. Use the pattern after `at:` in a sketch repeat.

**`row.part`**

```text
partdown 2
part "Linear rows" {
  sketch plan on xy {
    outline = repeat(circle(r:1),at:
      row(from:[-4,0],to:[4,0],count:3))
  }
  body = extrude(plan, 2)
}
```

## Rectangular grids

The two counts and pitches follow local X and Y. Use the pattern after `at:` in a sketch repeat.

**`grid.part`**

```text
partdown 2
part "Rectangular grids" {
  sketch plan on xy {
    outline = repeat(circle(r:1),at:
      grid(center:[0,0],count:[3,2],step:[4,5]))
  }
  body = extrude(plan, 2)
}
```

## Circular stations

The ring diameter locates centres. Start and step are angles. Each copy keeps its local orientation. Use the pattern after `at:` in a sketch repeat.

**`ring.part`**

```text
partdown 2
part "Circular stations" {
  sketch plan on xy {
    outline = repeat(circle(r:1),at:
      ring(center:[0,0],d:12,count:4,start:15 deg,step:90 deg))
  }
  body = extrude(plan, 2)
}
```

## Reflected stations

Reflect a list about `x`, `y` or `both`. Avoid coincident instances on a mirror axis. Use the pattern after `at:` in a sketch repeat.

**`mirrorpoints.part`**

```text
partdown 2
part "Reflected stations" {
  sketch plan on xy {
    outline = repeat(circle(r:1),at:
      mirrored([[3,2]],across:both))
  }
  body = extrude(plan, 2)
}
```

## Indexed patterns

Select a pattern with a zero-based index. Use the pattern after `at:` in a sketch repeat.

**`choice.part`**

```text
partdown 2
part "Indexed patterns" {
  sketch plan on xy {
    outline = repeat(circle(r:1),at:
      [row(from:[0,0],to:[4,0],count:2),
      row(from:[0,0],to:[8,0],count:3)][1])
  }
  body = extrude(plan, 2)
}
```

## Plotted points

`plot(variable,from:a,to:b,count:n,at:pair)` samples the interval including its endpoints. A list or a named point pattern also works as a stroke centreline.

**`plot.part`**

```text
partdown 2
part "Plotted points" {
  let pts = plot(i,from:0,to:3,count:4,at:[3*i,i*2])
  sketch p on xy { ribbon = stroke(pts,width:1) }
  body = extrude(p,2)
}
```

## Named spline samples

As the sole profile, `p=spline([[-2,0],[0,3],[2,0]])` traces a parabolic arch and closes along its base. The area is 8 mm². Use distinct endpoints and at least three samples. A spline step inside a path also accepts a named list. Use a line for a straight closing segment. Here the spline passes through the sampled points before the straight top edge.

**`sample.part`**

```text
partdown 2
part "Named spline samples" {
  let samples = [[3,1],[6,4],[7,8],[6,10]]
  sketch p on xy {
    edge = path([0,0],spline(samples),line([0,10]))
  }
  fin = extrude(p,1)
}
```

## Filling a rectangular field

Use `spread` inside `repeat`. Name an earlier axis-aligned rectangle in the same sketch. It sets the field and contributes no solid area of its own. A uniform corner radius is allowed. The positive step measures centre spacing. The nonnegative margin constrains centres, so allow room for the full profile.

With staggering, PartUp centres an odd number of rows at vertical pitch step × √3 / 2. Starting with a full row, alternate rows have one fewer position and shift by half a step. Without staggering, both pitches equal the step. PartUp omits centres outside the inset rounded boundary. This panel has rows of four, three and four openings.

**`spread.part`**

```text
partdown 2
part "Vent panel" {
  sketch stock on xy { outline = rect(40,30) }
  plate = extrude(stock,6)
  sketch mesh on xy(6) {
    field = rect(16,12,center:[2,1],corner:2)
    vents = repeat(ngon(6,across:2),at:
      spread(field,step:4,margin:1,stagger:true))
  }
  openings = cut(mesh,depth:6)
}
```

## Anchoring a grid in a polygon

Use `center` to fix one point of a square grid. PartUp keeps grid points inside a single straight-edged outline at least `margin` from every boundary segment. Moving the anchor by whole steps leaves the pattern unchanged. In this example the diagonal excludes points on the line x + y = −2 because their clearance is only √2 mm. Six wells remain.

**`anchored.part`**

```text
partdown 2
part "Six wells" {
  sketch base on xy { outline = rect(24,24) }
  plate = extrude(base,6)
  sketch wells on plate.top {
    field = polygon([[-9,-9],[9,-9],[-9,9]])
    dots = repeat(circle(r:1),at:
      spread(field,step:4,margin:1.5,center:[1,1]))
  }
  pockets = cut(wells,depth:2)
}
```
