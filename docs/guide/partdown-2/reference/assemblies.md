# Assemblies and joint coordinates

Use `partdown 2 assembly "Name" { ... }` in a `.asm` file. Save [block.part and peg.part](imports.md) beside each example. The first endpoint of a joint is the parent, the second is the child. Anchor to `world`, an explicit frame or a single undriven component. A static snapshot exports every component as a distinct solid in AP214.

```ebnf
use name = part|assembly("file" [, parameter: value ...] [, copies: count] [, mirror: plane])
frame name = place(origin: triple, z: triple [, x: triple])
joint name = fixed|revolute|prismatic|cylindrical(parent, child [, options ...])
pose name = [joint: value, ...]
check no_collisions()
check clearance(component, component) >= length
```

Joint options shared across joint types are `same_way`, `offset_a` and `offset_b`. Revolute angles default to zero, as does prismatic travel. Use `at` for the active coordinate and `limit:low..high` for its inclusive range. A cylindrical joint has a second length coordinate `joint.z`. Use `at_z` and `limit_z` for that coordinate, or couple it with `pitch`. Instances default to one copy. The loader has a shared budget of 128 component instances, including nested loads.

## Fixed placement and offsets

Assembly parameters and local expressions can set instance options. A fixed joint aligns frame origins. By default the Z axes oppose one another. `same_way:true` aligns them. The two offsets act in the respective endpoint frames. Here the peg starts 2 mm along parent X.

**`mount.asm`**

```text
partdown 2
assembly "Fixed placement and offsets" {
  param size: length = 4 in 2..6
  let shift = size/2
  use pin = part("peg.part",dia:size)
  frame mount = place(origin:[0,0,4],z:[0,0,1])
  joint seat = fixed(mount,pin.foot,same_way:true,
    offset_a:place(origin:[shift,0,0],z:[0,0,1]),
    offset_b:place(origin:[0,0,0],z:[0,0,1]))
}
```

## Frame sets and copies

`copies` requests as many instances as there are target frames. The two spun seats on the plate carry the two pegs. Setting a count to zero disables that instance. Instance mirrors use the XY, XZ or YZ plane.

**`twins.asm`**

```text
partdown 2
assembly "Frame sets and copies" {
  use slab = part("block.part")
  use pins = part("peg.part",copies:2,mirror:yz)
  use spare = part("peg.part",copies:0)
  joint pair = fixed(slab.seats,pins.foot,same_way:true)
  joint parked = fixed(world,spare.foot)
}
```

## Static assembly checks

Checks run after placement in the active pose. `no_collisions()` rejects shared material between any two leaf component instances (reporting all colliding pairs with 3D overlap coordinates, including qualified leaf paths across nested assemblies such as `sub.arm`). Touching is allowed. `clearance(a,b) >= gap` requires two distinct placed instances (either top-level components, nested assemblies, or qualified leaf children), no shared material and at least the specified nonnegative distance between them. Coordinates and gaps use millimetres. Activate declared poses with `--pose NAME`, verify all declared poses with `partup check --pose all`, or sweep movable joint limits in Partdown 3 with `check no_collisions(sweep: [...])`.

## Individual copy indices

Number copies and frame set members from zero. If driving copies individually, supply a joint for each one. Two 4 mm pins with centres 12 mm apart leave 8 mm between their walls. Each foot touches the slab.

**`indexed.asm`**

```text
partdown 2
assembly "Individual copy indices" {
  use slab = part("block.part")
  use pins = part("peg.part",copies:2)
  joint first = fixed(slab.seats[0],pins[0].foot,same_way:true)
  joint second = fixed(slab.seats[1],pins[1].foot,same_way:true)
  check no_collisions()
  check clearance(pins[0],pins[1]) >= 8 mm
}
```

## Revolute and prismatic joints

`revolute` turns about Z in degrees. `prismatic` travels along Z in millimetres. The driver precedes its follower. Here a quarter turn at 12 mm per turn yields 3 mm. `free` is accepted as a flag and does not initiate a simulation.

**`slide.asm`**

```text
partdown 2
assembly "Revolute and prismatic joints" {
  use slab = part("block.part")
  use pin = part("peg.part")
  joint turn = revolute(world,slab.base,same_way:true,
    limit:0..180 deg,at:90 deg,free:true)
  joint slide = prismatic(slab.top,pin.foot,same_way:true,
    follows:turn,per_turn:12,limit:0..6)
}
```

## Ratio followers

Use `ratio` for two angular or two linear coordinates. A signed `per_turn` converts between angle and travel in either direction. A child moves relative to its parent.

**`coupled.asm`**

```text
partdown 2
assembly "Ratio followers" {
  use a = part("peg.part")
  use b = part("peg.part")
  joint lead = prismatic(world,a.foot,same_way:true,at:2)
  joint follow = prismatic(a.tip,b.foot,same_way:true,
    follows:lead,ratio:0.5)
}
```

## Cylindrical joints and poses

`at` sets angular position and `at_z` sets axial travel. The corresponding limits are inclusive. A named pose checks alternate coordinates (and dependent follower/pitch limits) against the limits and can be activated via `--pose NAME` or verified together with `partup check --pose all`. Without `--pose`, builds use the joint declarations.

**`cylinder.asm`**

```text
partdown 2
assembly "Cylindrical joints and poses" {
  use a = part("block.part")
  use b = part("peg.part")
  joint turn = cylindrical(a.top,b.foot,same_way:true,
    limit:0..90 deg,at:45 deg,limit_z:0..5,at_z:2)
  pose extended = [turn:90 deg,turn.z:5]
}
```

## Pitch coupling

Set a nonzero pitch instead of `at_z`. Travel equals angle times pitch divided by 360. This joint advances 1 mm.

**`screw.asm`**

```text
partdown 2
assembly "Pitch coupling" {
  use pin = part("peg.part")
  joint screw = cylindrical(world,pin.foot,same_way:true,
    pitch:4,at:90 deg)
}
```

## Nested assemblies

Save `twins.asm` and its two part dependencies first. A nested assembly exposes component frames through qualified names. This assembly uses the nested unit as its root.

**`nested.asm`**

```text
partdown 2
assembly "Nested assemblies" {
  use unit = assembly("twins.asm")
}
```

## Rotary follower

Use a negative ratio to rotate the follower in the opposite direction relative to its parent. The joint angle follows the earlier driver, even though the peg has rotational symmetry.

**`turns.asm`**

```text
partdown 2
assembly "Rotary follower" {
  use a = part("peg.part")
  use b = part("peg.part")
  joint drive = revolute(world,a.foot,same_way:true,at:30 deg)
  joint driven = revolute(a.tip,b.foot,same_way:true,
    follows:drive,ratio:-2)
}
```

## Linear to rotary conversion

A linear driver can turn a revolute joint. With 8 mm per turn, 2 mm of travel produces 90 degrees of rotation.

**`travel.asm`**

```text
partdown 2
assembly "Linear to rotary conversion" {
  use a = part("peg.part")
  use b = part("peg.part")
  joint lead = prismatic(world,a.foot,same_way:true,at:2)
  joint turn = revolute(a.tip,b.foot,same_way:true,
    follows:lead,per_turn:8)
}
```
