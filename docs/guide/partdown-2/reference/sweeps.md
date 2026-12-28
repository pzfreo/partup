# Lofts, tubes and sweeps

Use a loft to change the cross-section, a sweep to carry a sketch, or a tube to specify a circular section directly. Points along a spatial path are world triples. Leave room for the section to turn without crossing itself.

```ebnf
loft([section, section, ...])
cut(loft: [section, section, ...] [, outside: bool])
cut(loft: [section], to: triple [, outside: bool])
tube|cut(along: path, d: length [, bend: length] [, wall: length])
path = triples | spline(triples) | helix(d: length, pitch: length, turns: number [, about: place(...)])
sweep(section, along: triples [, bend: length])
sweep(section, along: spline(triples))
sweep|cut(section, along: helix(pitch: length, turns: number, about: axis [, hand: left|right]))
```

A polyline or spline path has 2 to 256 stations. Bend radius applies to polyline corners only (`bend:` is disallowed on `spline(...)` paths). Hollow walls apply to non-helical tubes. The helix for a section uses the sketch offset and a principal or named axis. A wire helix instead takes a diameter and an optional explicit placement.

## Additive loft

Write the sections in order. For a predictable result use simple profiles with matching edges and parallel planes. The upper square is narrower than the lower one.

Independent `place(...)` frames can define parallel loft sections. Each section keeps its own origin and local X direction. All normals must agree and the origins must advance monotonically along the normal.

**`loft.part`**

```text
partdown 2
part "Additive loft" {
  sketch a on xy { square = rect(12,12) }
  sketch b on xy(8) { square = rect(6,6) }
  taper = loft([a,b])
}
```

## Lofted cut

Use `cut(loft:[...])` for a tapered or changing cutter. Extending the cutter past both caps makes a through opening.

**`funnel.part`**

```text
partdown 2
part "Lofted cut" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  sketch a on xy(-1) { r = circle(r:2) }
  sketch b on xy(7) { r = circle(r:4) }
  port = cut(loft:[a,b])
}
```

### Cut from one section to a point

On main, give `loft:` a list containing one sketch and supply `to:` as a world XYZ point off its plane. The sketch placement moves the base. It does not transform the target.

**`point_mask.part`**

```text
partdown 2
part "Oblique pyramid" {
  sketch box on xy(-10) { outline = rect(20,20) }
  stock = extrude(box,20)
  sketch base on place(origin:[1,0,-2],z:[0,0.8,0.6],x:[1,0,0]) {
    foot = rect(6,4)
  }
  retained = cut(loft:[base],to:[3,6,0],outside:true)
}
```

The base centre is (1, 0, −2) mm. The vector to the apex is (2, 6, 2) mm. Its dot product with the unit normal (0, 0.8, 0.6) gives a perpendicular height of 6 mm. The rectangular pyramid fits inside the stock.

- `cut(loft:[base],to:[3,6,0],outside:true)` keeps the overlap. Its volume is 6 × 4 × 6 / 3 = 48 mm³.
- `cut(loft:[base],to:[3,6,0])` removes the pyramid, leaving an enclosed cavity and 7952 mm³ of material.

## Hollow tube

`d` sets the outside diameter. `wall` gives the radial wall thickness and must be less than the radius. Omit it for a solid rod.

**`pipe.part`**

```text
partdown 2
part "Hollow tube" {
  pipe = tube(along:[[1,2,0],[1,2,7]],d:6,wall:1)
}
```

## Bend radius

`bend` rounds a change of path direction. The adjacent straight segments must reach the tangent points. An endpoint can coincide with a tangent point. For a right angle with a 5 mm bend radius, a 5 mm final segment ends exactly on the arc.

**`bend.part`**

```text
partdown 2
part "Bend radius" {
  elbow = tube(along:[[0,0,0],[12,0,0],[12,10,0]],d:2,bend:3)
}
```

## Spatial spline

`spline` supplies interpolation points rather than sharp line junctions. The path must have a well-defined tangent.

**`spline.part`**

```text
partdown 2
part "Spatial spline" {
  rod = tube(along:spline([[0,0,0],[2,0,4],[5,0,8],
    [9,0,12]]),d:1)
}
```

## Circular helical path

Inside the helix call `d` sets the centreline diameter. The outer `d` sets the wire diameter. Pitch is axial advance per complete turn. An optional explicit placement sets the axis.

**`coil.part`**

```text
partdown 2
part "Circular helical path" {
  spring = tube(along:helix(d:10,pitch:4,turns:2,
    about:place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])),d:1)
}
```

## Section along a polyline

Start the path at the sketch and point its first segment along the sketch normal. Here a rectangular rail bends from +Z to +X.

**`rail.part`**

```text
partdown 2
part "Section along a polyline" {
  sketch p on xy { bar = rect(6,3) }
  rail = sweep(p,along:[[0,0,0],[0,0,30],[24,0,30]],bend:8)
}
```

## Path cut

The diameter of the cutting tube sets the width of this transverse channel.

**`cross.part`**

```text
partdown 2
part "Path cut" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  channel = cut(along:[[-14,0,3],[14,0,3]],d:2)
}
```

## Helical section sweep

Here the cross-section sets the wire shape and its offset sets the winding radius. PartUp rotates and translates the section together. `about` accepts a named frame or principal axis.

**`helical.part`**

```text
partdown 2
part "Helical section sweep" {
  sketch p on xz { disk = circle(d:1,center:[0,4]) }
  wire = sweep(p,along:helix(pitch:3,turns:2,about:x))
}
```

## Helical section cut

A named frame locates the spindle. `hand:left` reverses the default right-handed winding. Do not mix this helix call with linear depth options.

**`groove.part`**

```text
partdown 2
part "Helical section cut" {
  sketch p on xy { blank = circle(d:10) }
  post = extrude(p,6)
  frame spindle = place(origin:[0,0,0],z:[0,0,1])
  sketch q on xz { tip = rect(1,0.4,center:[5,2]) }
  thread = cut(q,along:helix(pitch:2,turns:0.5,about:spindle,hand:left))
}
```

## Helical path cutter

Give the helix axis an explicit location when the cutter is offset from the world origin. Diameter inside the helix locates the path. Diameter outside sizes the cutter.

**`offaxis.part`**

```text
partdown 2
part "Helical path cutter" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  groove = cut(along:helix(d:8,pitch:4,turns:2,
    about:place(origin:[1,0,-1],z:[0,0,1])),d:1)
}
```
