# Solids and placement

## Choose the sketch plane

A point in a sketch has two local coordinates. The third direction is the plane normal. On `xy` the axes are X and Y with normal +Z. On `xz` they are X and Z with normal −Y. On `yz` they are Y and Z with normal +X. Thus `xz(3)` lies at world Y = −3 mm.

For an inclined plane use `place(origin:[0,0,2], z:[0,1,1], x:[1,0,0])`. PartUp normalises Z, projects X perpendicular to Z, and sets Y to Z cross X. Use nonzero, nonparallel directions.

## Follow the feature history

```text
partdown 2
part "Tab" {
  sketch outline on xy {
    rim = path([0,-5], line([16,-5]),
      arc([16,5], through:[21,0]), line([0,5]))
  }
  pad = extrude(outline, 4)
  sketch recess on pad.top {
    disk = circle(r:3, center:[16,0])
  }
  pocket = cut(recess, depth:2)
}
```

Each path step starts where the preceding step ended. The arc names its end first and passes through the point on the right. The closing straight edge returns to the start. The pocket leaves a 2 mm floor.

Later extrusions and revolutions add to the current body. An extrusion of height 4 runs from 0 to 4 along the local normal. With `down:true` it runs to −4. With `both:true` it spans −2 to 2. The distance always specifies total thickness. The `.top` cap has the higher normal coordinate. On a downward extrusion the `.end` cap is the bottom.

A plain `cut(recess)` passes through the body. A finite cut goes inward. With `from:1, depth:2` it starts 1 mm inside and ends 3 mm inside. A negative start moves outside the sketch plane.

## Turn, join and finish

`revolve(plan, axis:y, at:2)` turns a section about local x = 2. Omit the angle for a full turn or supply `angle:90 deg`. Use `cut(plan, axis:y)` for a rotary cut. A loft such as `loft([lower,upper])` joins compatible sections in order. A sweep carries a section along a path.

`fillet(edges(near:[8,-5,4]), 1)` rounds the straight top edge of the tab. Choose a point on one current edge, away from vertices. A chamfer makes a bevel. For a simple box, `shell(open:pad.top, wall:1)` removes the top and hollows the body. An earlier face name can fail after a cut removes or splits the face.
