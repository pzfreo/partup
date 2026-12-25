# Files and assemblies

## Reuse a solid

Save this as `link.part`. Each frame names an origin and two directions that another component can use for alignment.

```text
partdown 2
part "Link" {
  param span: length = 12 in 8..24
  sketch outline on xy {
    bar = rect(span, 4, center:[span / 2, 0])
  }
  body = extrude(outline, 2)
  frame pivot = place(origin:[0,0,0], z:[0,0,1], x:[1,0,0])
  frame tip = place(origin:[span,0,0], z:[0,0,1], x:[1,0,0])
}
```

In another part, `stock = import("link.part")` starts with the default link. For a longer link, declare `use long = part("link.part", span:18)` before the first operation and write `stock = import(long)`. The expression `long.span` reads the supplied length.

Use `opening = cut(import:"die.part")` after creating stock to subtract a sibling solid. The tool can also be a declared alias. Add `origin:place(origin:[3,0,0], z:[0,0,1], x:[1,0,0])` as a second argument to position it.

Keep dependencies beside the root design. PartUp tries the literal filename first, then a suffix such as `link.part.txt`. A quoted reference uses the child's defaults. Directory traversal and dependency cycles fail.

## Connect two components

Save this as `pair.asm` beside the link, then run `partup build pair.asm -o pair.step`.

```text
partdown 2
assembly "Two links" {
  use base = part("link.part")
  use arm = part("link.part", span:18)
  joint hinge = cylindrical(base.tip, arm.pivot, same_way:true,
    limit:0..90 deg, at:90 deg, limit_z:1..5, at_z:2)
}
```

The base stays fixed. The joint aligns the arm's pivot to the tip, turns the arm 90 degrees and shifts it 2 mm along the joint axis. The two link volumes add to (12 + 18) × 4 × 2 = 240 mm³.

PartUp exports the declared pose as a flat set of solids. The STEP file does not retain the joint or solve for motion. Overlapping components count separately in assembly volume.
