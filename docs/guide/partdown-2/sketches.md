# Values and sketches

## Reading a file

Start with `partdown 2`, then one `part "Name" { ... }` or `assembly "Name" { ... }`. Braces group declarations. Parentheses supply arguments. Square brackets hold points and lists. Use `//` for a comment to the end of a line.

Names start with an ASCII letter or underscore and can also contain digits. Use double quotes for single-line strings and `\"` for an embedded quote. Write decimals as `0.5`. Scientific notation such as `2e-3` is valid.

## Parameters and expressions

`param` exposes an input. Give its type, default, optional inclusive range and optional label. The types are `length`, `angle`, `ratio` and integer `count`. Only parameters accept command-line overrides. A `let` binding computes a value from earlier declarations.

```text
partdown 2
part "Bridge" {
  param pitch: length = 24 mm in 16..36 "Hole spacing"
  let width = pitch + 12 mm
  let stations = [[-pitch / 2, 0], [pitch / 2, 0]]
  sketch plan on xy { blank = rect(width, 14) }
  plate = extrude(plan, 4)
  bolts = hole(plate.top, at: stations, d: 5)
}
```

The two centres stay 6 mm from the ends as pitch changes. A bare length means millimetres. Explicit units include `mm`, `cm` and `m`. Angles default to degrees and accept `deg` or `rad`. The word `in` introduces a range.

Multiplication and division bind before addition and subtraction. Group expressions with parentheses. A bare multiplier acts as a scalar. Functions include `sqrt`, `abs`, `min`, `max`, `sin`, `cos` and `atan2(y,x)`. Inverse trigonometric functions return degrees. Literal list indices start at zero.

## Drawing regions

Use `rect(40,20)` for width and height, `circle(r:4)` for radius, `circle(d:8)` for diameter and `ellipse(10,6)` for full axis lengths. These shapes default to the sketch origin. A slot such as `slot(from:[-5,0], to:[5,0], width:4)` joins two round ends.

Within a sketch, `+` joins regions, `-` removes material and `*` or `&` takes the intersection. Intersection binds first. For line and arc profiles, referenced names serve as construction geometry. PartUp combines the remaining unreferenced regions. Name the final result explicitly to make the intended outline clear.

Use `move(a, by:[4,0])`, `turn(a, 30 deg)` or `mirror(a, across:y)` to transform a region. For a pattern, try `repeat(circle(r:1), at:[[0,0],[5,0]])`. The [flange example](https://github.com/pzfreo/partup/blob/main/examples/flange.part) uses a rectangular grid.
