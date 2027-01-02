# Partdown 3 preview

PartUp reads the language version from each file. This preview is available starting with PartUp 0.2.4. Use it to try designs and check the resulting geometry before relying on it, or experiment with Partdown 3 examples directly in the [live browser playground](https://pzfreo.github.io/partup/playground/).

## Try a part

Save this as `pad.part`. The millimetre literal gives `width` its length type. The lower bound is 4 mm and the upper bound is 12 mm.

```text
partdown 3
part "Pad" {
  param width = 8 mm in 4..12 mm
  sketch base on xy { outline = rect(width, 5 mm) }
  pad = extrude(base, 2 mm)
}
```

```sh
partup info pad.part --json
partup build pad.part --set width=9 -o pad.step
```

The default volume is 80 mm³. The override gives 90 mm³. A width of 13 fails the range check. JSON reports the root document's language as `"partdown_version": 3`. Run `partup --version` for the version of the compiler itself.

## Mix versions in one project

Save this Partdown 2 file as `holder.part` beside the pad. Run `partup check holder.part`. You should see a 10 × 5 × 2 mm solid.

```text
partdown 2
part "Holder" {
  use p = part("pad.part", width:10)
  stock = import(p)
}
```

Each imported part or nested assembly keeps its own header. The parent can override a parameter without changing the child's language. A Partdown 2 parameter still needs a type, for example `param width: length = 8 mm`. Changing just the version header can change what a file means.

### Override a dimension safely

Try changing `width:10` to `width:1 cm` in the holder. Both set the pad width to 10 mm. An angle such as `width:10 deg` fails before export. PartUp checks the argument against the parameter type and range in the receiving file, including parameters declared after a sketch. This applies to assembly components too. A bare command-line override uses the receiving parameter's native units.

## Scope of the preview

PartUp shares its existing [part and assembly operations](../partdown-2/reference/index.md) across versions. The preview uses the same geometry rules where no separate version rule has been established. This is a compatibility choice. It does not establish that every shared form has identical meaning in both languages.

- Omit the parameter type only for a literal with a length (`mm`, `cm`, `m`, `inch`), angle (`deg`, `rad`), or mass (`g`, `kg`) unit, including a signed literal. Use an explicit type (`: length`, `: angle`, `: mass`, `: count`, `: ratio`) for bare numbers or expressions.
- Continue to write lengths with units. PartUp still accepts contextual bare numbers in shared syntax.
- Scaled imports on `.part` and `.step` files accept `origin:` and `scale: [sx, sy, sz]` (positive dimensionless factors). Constant-pitch piecewise helix lists (`pitch: [p, ...]`, `turns: [...]`) flatten to their total turns, while varying-pitch helix lists remain unsupported. External `gear(...)` outlines use the inferred G¹ circular-arc default except for omitted-arc zero-cone spur profiles below the rack undercut limit, where paired native evidence establishes conceptual chordal teeth. Explicit `arcs: true` supports 3 to 128 teeth under geometric validity guards; explicit `arcs: false` selects polygonal chords with the standard rack undercut check.
- Unknown versions fail at the header. PartUp never retries a failed document in another language version.

See the [pinned public syntax observations](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#partdown-3-source-observations) for the evidence behind this preview.

## Partdown 3 dimension reports

[Issue #84](https://github.com/pzfreo/partup/issues/84) and [issue #85](https://github.com/pzfreo/partup/issues/85) describe three RAVEN-AMPS designs at revision `55382f33c08f02253f73a452b16b0f205963dd6b` from 24 December 2026. The reports describe [reserved hardware rights](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/LICENSE). These are links and attributed observations only. PartUp did not retrieve or reproduce the files for this update.

### Repeated flute cuts

The [knob](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/cad/source/knob.part) and [export](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/cad/step/knob.step) reportedly have a radius 18 mm stock surface and thirty radius 1.6 mm flute surfaces. These match the specified 36 and 3.2 mm diameters and the count. The count leaves the starting angle and cutter order undetermined. The independent control subtracts six disjoint circular lenses from a disk and checks all six roots and the volume.

### Flush walls and centred holes

The [tray](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/cad/source/tray.part#L9-L50) and [export](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/cad/step/tray.step) constrain several dimensions in this example.

- The reported heights of 116 and 25 mm include the 1.5 mm base. The wall thickness lies inside the original footprint. A 14 mm inset shortens each end of a 222 mm attachment edge, leaving endpoints at ±97 mm. The paired radii of 3 and 1.5 mm do not establish a general bend allowance.
- The two 2 × 2 grids use centre ± half the step on each axis. For example, centre (125, 10) and steps (70, 120) give x values 90 and 160 and y values −50 and 70. The reported bore radius is 1.75 mm for diameter 3.5 mm.

The wall control constructs the straight section explicitly. PartUp does not yet implement a general flange operation.

### Stroke width

The [power key](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/cad/source/power_key.part#L17-L20) and [export](https://github.com/HermiTech-L3C/RAVEN-AMPS/blob/55382f33c08f02253f73a452b16b0f205963dd6b/cad/step/power_key.step) show a reported 1.2 mm stroke around a 4.2 mm arc. Its radii are 3.6 and 4.8 mm. A second arc through three points has a slightly displaced centre near (0.0002143, 0.0002143) mm. Offsetting by 0.6 mm preserves that centre. The slot end centres coincide with its path endpoints, extending the total length by one stroke width. Other joins and caps remain unproven.

[Independent PartUp tests](https://github.com/pzfreo/partup/blob/main/tests/evidence_controls.rs) check different dimensions, including the two offsets of a three-point arc and the overall extent of a round-ended slot.

## Select the entry side of a hole

Use `pad.top.near([x,y,z])` or `pad.bottom.near([x,y,z])` to select a named cap by a world point. Choose a point strictly inside the surviving face. Supply the drilling centres separately with `at`. All centres must lie on the same selected fragment.

```text
partdown 3
part "Socket" {
  sketch face on xy { outline=rect(26 mm,18 mm) }
  pad=extrude(face,8 mm)
  ports=hole(pad.bottom.near([0 mm,0 mm,0 mm]),at:[[-7 mm,3 mm],[4 mm,-5 mm]],d:2 mm,depth:3 mm)
}
```

For this ascending XY extrusion, the bottom frame preserves X and reverses Y. The two holes enter at (−7, −3, 0) and (4, 5, 0) mm and end at Z = 3 mm. To drill from the top instead, replace the receiver with `pad.top.near([0 mm,0 mm,8 mm])`. With the same local pairs the entries become (−7, 3, 8) and (4, −5, 8) mm and the floors lie at Z = 5 mm. Both variants remove 6π mm³.

## Tubes in Partdown 3

Use `tube(spline([[0,0,0],[1,0,5],[3,0,10],[6,0,15]]),d:2)` for a solid rod or add `wall:0.4` for a hollow tube. PartUp also accepts `along:spline(...)`. The listed positions are interpolation points. The outside radius is half the diameter and the inside radius is the outside radius minus the wall thickness.

[Issue #90](https://github.com/pzfreo/partup/issues/90) reports that the [far](https://github.com/sergiudanstan/pneumatic-02-destacking/blob/f3f9104603b46b094f876801b814159f68cc3f69/model/hose_far.part.txt#L7-L8) and [near](https://github.com/sergiudanstan/pneumatic-02-destacking/blob/f3f9104603b46b094f876801b814159f68cc3f69/model/hose_near.part.txt#L7-L8) centrelines pass through all nine and seven points in the [assembly](https://github.com/sergiudanstan/pneumatic-02-destacking/blob/f3f9104603b46b094f876801b814159f68cc3f69/destacking.step). The [glue hose](https://github.com/sergiudanstan/pneumatic-38-glueing/blob/5be600619a31dbc11d49cfe82249323c7207a10e/model/hose.part.txt#L7-L8) and [export](https://github.com/sergiudanstan/pneumatic-38-glueing/blob/5be600619a31dbc11d49cfe82249323c7207a10e/glueing.step) give radii 7 and 5.2 mm for diameter 14 and wall 1.8. These constraints leave the interpolation algorithm and sweep frame open. Chord fractions need not equal the exported surface parameters.

For a placed helix, `d` inside `helix` denotes the centreline diameter. The enclosing tube diameter sets the wire thickness. Start on the placement's positive X axis, rotate from X toward Y and advance by the pitch per turn along Z. A fractional turn ends partway around the circle.

[Issue #91](https://github.com/pzfreo/partup/issues/91) reports a [compensator](https://github.com/sergiudanstan/pneumatic-02-destacking/blob/f3f9104603b46b094f876801b814159f68cc3f69/model/compensator.part.txt#L16) and [export](https://github.com/sergiudanstan/pneumatic-02-destacking/blob/f3f9104603b46b094f876801b814159f68cc3f69/destacking.step) with diameter 14, wire diameter 2.2 and pitch 5.5 mm. A 4.2-turn path therefore starts 7 mm from the axis and rises 23.1 mm. Its endpoint is 72 degrees past the start direction.

These observations were reported on 25 December 2026 for the pinned revisions of pneumatic-02-destacking and pneumatic-38-glueing. No root licences were identified in the reports. PartUp used the issue descriptions only. [Original tests](https://github.com/pzfreo/partup/blob/main/tests/grid_tubes.rs) check spline stations, an annular bore and a 1.25-turn wire.

## Involute sampling and backlash

[Issue #93](https://github.com/pzfreo/partup/issues/93) reports measurements from the [sun](https://github.com/sergiudanstan/robotic-gripper/blob/9b884be1c850bbd46358aa21b575eabab88762df/model/sun.part.txt#L9), [planet](https://github.com/sergiudanstan/robotic-gripper/blob/9b884be1c850bbd46358aa21b575eabab88762df/model/planet.part.txt#L9), [internal ring](https://github.com/sergiudanstan/robotic-gripper/blob/9b884be1c850bbd46358aa21b575eabab88762df/model/ring_gear.part.txt#L9) and [assembly](https://github.com/sergiudanstan/robotic-gripper/blob/9b884be1c850bbd46358aa21b575eabab88762df/robotic-gripper.step) at revision `9b884be1c850bbd46358aa21b575eabab88762df` on 25 December 2026. No root licence was reported. Only the issue description was used here.

| Gear | Teeth | Reported radial limits (mm) | Vertices per tooth |
| --- | ---: | ---: | ---: |
| Sun | 12 | 4.75 to 7 | 12 |
| Planet | 18 | 7.75 to 10 | 12 |
| Internal ring | 48 | 23 to 25.25 | 10 |

For the two external gears the reported stations fit a 20° involute. With pitch radius R, base radius B = R cos α and roll parameter t, the radius is B√(1 + t²). The angle from a tooth centre in radians is π/(2n) + tan α − α − (t − atan t) − backlash/(2R). The example uses a 1 mm module and 0.08 mm backlash. Five evenly spaced roll parameters per flank extend from zero to the tip. A further station lies at the root on each side.

Those earlier vertex-only measurements constrained vertices without settling the connecting curves or low-tooth construction. Subsequent public Partdown 2 paired evidence (`sin1n24/electronic-parts-3d`, CC BY 4.0) established external `gear(..., arcs: true)` as coaxial tip and root arcs joined by four G¹-continuous circular flank arcs per side (with low-tooth pinions down to 3..=128 teeth under exact geometric validity guards). PartUp now supports `arcs: true | false` in both versions, defaulting to `arcs: false` in Partdown 2 (preserving polygonal output and the standard rack undercut check) and using the inferred curved default in Partdown 3, except for omitted-arc zero-cone spur profiles below the rack undercut limit where paired native evidence establishes chordal teeth. Explicit `arcs: false` uses polygonal chords and the rack undercut check. Internal `inside:` gears remain unsupported.

The ring's 3.75° turn is half a tooth pitch. Reversing the involute term alone with the same backlash deduction leaves a reported 0.02073704375° discrepancy. PartUp does not apply an empirical correction or infer a general internal gear convention from this one observation.

## Two-distance chamfers

The PartUp preview measures the **first distance on the face named by `along`** and the second on the other face of each selected edge. [Issue #99](https://github.com/pzfreo/partup/issues/99) reports this syntax. The ordering is a PartUp interpretation pending independent dimensional evidence.

```text
partdown 3
part "Cover" {
  sketch p on xy { blank = rect(20 mm,14 mm) }
  block = extrude(p,9 mm)
  rim = chamfer(edges(block.top,block.sides),[1 mm,4 mm],along:block.top)
}
```

The top shrinks to 18 × 12 mm. The walls stay vertical for the first 5 mm. To bevel just the right edge, use `edges(near:[10,0,9])` in the same call. Both distances must be positive lengths. Use a reference face (`block.top` or `block.near([x,y,z])`) incident to the selected edges. Distance-angle `chamfer(..., d, angle: ..., along: ...)` and two-distance chamfers are available in both Partdown 2 and Partdown 3.

## Named outer rims after a pocket cut

When a downward extrusion on `xz` (`down: true`, advancing along `+Y` from `y = 0`) is followed by a blind pocket cut into `start`, the original extrusion's `sides` group stays distinct from the later pocket wall. Separate single-distance chamfers on `edges(body.start, body.sides)` and `edges(body.end, body.sides)` bevel only the two outer rims and leave the pocket boundary sharp.

```text
partdown 3
part "Pocketed frame" {
  sketch blank on xz { outer = round(rect(40 mm, 24 mm), 4 mm) }
  body = extrude(blank, 6 mm, down: true)
  sketch recess on body.start { well = round(rect(32 mm, 16 mm), 2 mm) }
  pocket = cut(recess, depth: 0.8 mm)
  front_rim = chamfer(edges(body.start, body.sides), 0.4 mm)
  back_rim = chamfer(edges(body.end, body.sides), 0.3 mm)
}
```

The `start` rim at `y = 0` takes the 0.4 mm setback, the `end` rim at `y = 6 mm` takes the 0.3 mm setback, and the pocket opening at `y = 0..0.8 mm` remains unchamfered. See [the CERN-OHL-P-2.0 chassis evidence](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#partdown-3-named-outer-rims-after-a-pocket-cut-180-2026-12-27); this observation covers single-distance outer-rim selection only and does not settle two unequal setbacks on one edge, a face by point, or a solid offset.

## Closed shells

In the Partdown 3 preview, `shell(wall: thickness)` hollows the current solid **inward** without removing an outside face. This follows PartUp’s existing wall direction. [Issue #100](https://github.com/pzfreo/partup/issues/100) reports the syntax. The source alone does not establish the direction.

```text
partdown 3
part "Sealed case" {
  sketch plan on xy { outline = rect(12 mm,10 mm) }
  stock = extrude(plan,8 mm)
  case = shell(wall:1 mm)
}
```

The 12 × 10 × 8 mm exterior encloses a 10 × 8 × 6 mm cavity. The material occupies 480 mm³. The kernel must construct an enclosed cavity in each solid. Use the open form with an explicit `open` face for a lidless box or to supply wall exceptions. Closed `shell(wall: ...)` is available in both Partdown 2 and Partdown 3.

## Skin samples and thickness

For `skin(grid,thick:t)`, use a named grid or put the nested list directly in the call. Give points on the exposed face in **outer then inner list order**. PartUp supports planar parallelogram grids. Spacing can vary, provided each row and column uses the same increasing stations as its neighbours.

```text
partdown 3
part "Inclined cover" {
  let grid = [
    [[0,0,0],[0,2,0],[0,6,0]],
    [[3,0,4],[3,2,4],[3,6,4]],
    [[12,0,16],[12,2,16],[12,6,16]]
  ]
  panel = skin(grid,thick:5 mm)
}
```

The first direction advances by (3,0,4) and the second by (0,1,0) per unit. Their normalized cross product is (−0.8,0,0.6). The opposite face lies 5 mm along the negative normal. The corner at the origin therefore moves to (4,0,−3) mm. The panel measures 20 × 6 × 5 mm and occupies 600 mm³. Reversing either list direction flips the side that receives the material. Partdown 2 retains its centred thickness.

### Evidence and limits

[Issue #107](https://github.com/pzfreo/partup/issues/107) reports four curved surfaces with 7 × 3 samples each. Evaluating their bicubic 9 × 5 control nets at the distinct knot pairs reproduced all 84 input points. This is evidence for interpolation. Treating the supplied points as spline control vertices would generally produce a different surface. The 16 reported corner offsets followed the negative unit normal by 0.03 inch (0.762 mm), including lateral displacement.

[An independent check](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#partdown-3-skin-placement-2026-12-26) confirmed all 21 samples and one corner of the outer bract. PartUp uses that interpretation for the planar case above. The sample coordinates alone do not establish how to choose knots, constrain the spline at the edges or approximate a curved interior offset. The preview rejects warped grids. It does not infer a separate horizontal floor.


## Collision sweeps

The preview accepts `check no_collisions(sweep: [])` (active pose only) as well as bounded kinematic sweeps such as `check no_collisions(sweep: [hinge])` or `check no_collisions(sweep: [hinge: 0..90 deg])`. Sweeping a named movable driver joint samples endpoints and uniform interior positions across its finite `limit` / `limit_z` (or explicit subrange within limits), recomputing dependent follower joints and helical `pitch` travel at each sample, verifying `pin_slot` closures, and reporting the first colliding coordinate with 3D overlap locations. See [static checks](../partdown-2/reference/assemblies.md#static-assembly-checks) for clearance and contact.

## Inch lengths and tapered walls

One `inch` is 25.4 mm. Use the singular suffix, with or without a space. The range keyword `in` retains its existing meaning. Numeric CLI overrides of a length parameter are in millimetres.

```text
partdown 3
part "Tapered socket" {
  param height = 1 inch in 0.75 inch..2 inch
  sketch base on xy { disk = circle(d:1 inch) }
  sketch opening on xy(height) { rim = circle(d:2.5 inch) }
  socket = loft([base, opening])
  cup = shell(open:socket.top, wall:0.1 inch)
}
```

At the default height, the radius grows by 0.75 inch per inch of rise. The wall is 0.1 inch thick **perpendicular to the slope**. The radial gap at equal heights is 0.1 × √(1 + 0.75²) = 0.125 inch. The floor is 0.1 inch thick.

A positive draft narrows a downward extrusion as it travels away from the sketch. At depth h each straight side moves inward by h tan(angle). Rounded corner radii decrease by the same amount while the corners survive. See [the measurements behind this rule](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#downward-draft-and-tapered-walls-2026-12-26).

## Draft on an existing solid

[Published hood measurements](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#partdown-3-selected-face-draft-2026-12-26) show a separate operation on the two end faces of an existing extrusion. Above the neutral plane, the observed half-width is 55 − (z − 26) tan(7°) mm. Apply `draft` after extrusion to tilt just the named faces.

```text
partdown 3
part "Riser" {
  sketch profile on yz { p = rect(12,10,center:[0,5]) }
  blank = extrude(profile,18,both:true)
  lean = draft(blank.start + blank.end,angle:12 deg,from:xy(3 mm))
}
```

The riser stays 18 mm wide at z = 3 mm. The top narrows by 14 tan(12°) mm across both faces. The base widens by 6 tan(12°) mm. Below-plane continuation is a PartUp interpretation. Select only `blank.end` to keep the start cap vertical.

Use unique planar or cylindrical faces selected by cap name or `.near([x, y, z])`, a nonzero angle below 90° and either an XY neutral plane (`xy(z)`) or a named `place(...)` frame (`from: datum`). Both Partdown 2 and Partdown 3 support post-extrusion `draft`. The separate extrusion option `draft:` changes a profile as it travels along its extrusion direction.

## Open path splines in Partdown 3

In Partdown 3, unconstrained open `spline(...)` path runs with four or more stations (counting the preceding path point) use **centripetal (`α = 0.5`) not-a-knot cubic interpolation**: parameter intervals scale with the square root of each chord length and third derivatives remain continuous across the first and last interior stations.

```text
partdown 3
part "Uneven arch" {
  sketch panel on xy {
    outline = path([0, 0], line([24 mm, 0]), line([24 mm, 3 mm]),
      spline([[22 mm, 6 mm], [17 mm, 7 mm], [14 mm, 9 mm], [11 mm, 10 mm],
              [8 mm, 8 mm], [5 mm, 7 mm], [1 mm, 6 mm], [0, 4 mm]]))
  }
  rib = extrude(panel, 2 mm)
}
```

This 2 mm extrusion measures 355.246710825 mm³. Closed `spline(plot(...))` profiles, spatial `tube(spline(...))` paths, `smooth:`-constrained joins and Partdown 2 multi-station (five or more stations) open splines keep their separate rules. See [the CC BY 4.0 shelf measurements](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#partdown-3-open-path-splines-175) for the published evidence behind this rule.

## Multi-section circular lofts, stroked sheets and `skin(..., side: inside)`

- Ordinary additive `loft([s0, s1, ...])` through three or more circular sketches builds a smooth `C²` rational cubic B-spline surface (degree 2 around the circumference with exact circular cross-sections, degree 3 not-a-knot along the span for 4+ sections) with planar end caps and zero-twist frame alignment. Coaxial two-section circular lofts emit exact analytic cylinders or cones whose `shell(...)` maintains constant normal wall thickness (`wall * sqrt(1 + slope²)` radially). Polygonal lofts remain distinct.
- Multi-segment line `stroke([[p0], [p1], [p2], ...], width: t)` profiles use flat butt end caps and mitered corners; `round(..., r)` fillets sharp corners to analytic circular arcs while skipping already-tangent `C¹` joins (such as `round(circle(...) + stroke(...), r)`). Two-point straight slots and arc strokes keep round end caps.
- `skin(grid, thick: t, side: inside)` and `cut(skin: grid, thick: t, side: inside)` accept explicit `side: inside` on planar parallelogram grids (offsetting along the negative grid normal). Warped non-planar grids, non-`inside` `side:` values, AP242 export of `size(..., plus:, minus:)` tolerances, and dedicated native sheet-metal `flange` commands remain unsupported with explicit diagnostics. See [PROVENANCE.md](https://github.com/pzfreo/partup/blob/main/PROVENANCE.md#smooth-multi-section-circular-lofts-and-evidenced-partdown-3-sheetshell-features-114-2026-12-27).
