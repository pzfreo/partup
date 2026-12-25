# Names, types and expressions

Read declarations in source order. A name must start with an ASCII letter or underscore. Subsequent characters may also be digits. A period selects a member. Use `//` for line comments and `\"` for a quote inside a single-line string.

```ebnf
param name: length|angle|count|ratio = value [in low..high] ["label"]
let name = expression
let name = formula(argument, ..., is: expression)
check size.x|y|z <= length
```

## Parameter types and ranges

`param name: type = default in low..high "Label"` exposes an input. The inclusive range and label are optional. Defaults and overrides must fit the effective range. Override with `partup info units.part --set rows=3`. Only parameters accept overrides. A `let` stores a computed value.

**`units.part`**

```text
partdown 2
part "Parameter types and ranges" {
  param pitch: length = 2 cm in 15 mm..25 mm "Spacing"
  param rows: count = 2 in 1..4
  param angle: angle = 30 deg
  param scale: ratio = 0.5
  let width = rows * pitch
  let height = pitch * sin(angle)
  sketch plan on xy { blank = rect(width, pitch) }
  pad = extrude(plan, height * scale)
  check size.y <= 25 mm
}
```

| Type | Read as | Examples |
| --- | --- | --- |
| `length` | Millimetres when bare | `12`, `12 mm`, `1.2 cm`, `0.012 m` |
| `angle` | Degrees when bare | `90 deg`, `1.570796 rad` |
| `count` | Integer | `3`, `1 + 2` |
| `ratio` | Dimensionless scalar | `0.75`, `1e-3` |

Use finite decimal numbers with digits on both sides of a decimal point. Unary minus binds before `*` and `/`, then `+` and `-`. Equal precedence associates left. Group with parentheses. A bare multiplier is dimensionless. Add compatible dimensions. `check size.x <= limit` tests the final bounding box along X, with equivalent Y and Z checks.

## Arithmetic and functions

`pi` is the circle constant. Trigonometric inputs default to degrees. Inverse functions return degrees and `atan2(y,x)` preserves the quadrant. `floor` rounds a scalar toward negative infinity. Keep square roots nonnegative and inverse sine and cosine inputs in [−1, 1]. Multiplying the dimensionless result by 1 mm gives a length.

**`maths.part`**

```text
partdown 2
part "Arithmetic and functions" {
  let a = abs(-3) + floor(2.8)
  let b = max(2,min(10,sqrt(64)))
  let phase = atan2(1,1)
  let wave = sin(phase) + cos(phase) + tan(45 deg)
  let alpha = asin(0.5) + acos(0.5)
  let beta = atan(1)
  let perimeter = 2 * pi * a
  sketch p on xy { box = rect(a,b) }
  solid = extrude(p, wave * 1 mm)
}
```

## Formulas, lists and point values

`formula(args, is: expression)` captures earlier declarations. Arguments bind by position. A formula can return a scalar, a point or a profile. Pairs are sketch coordinates and triples are spatial coordinates. Index lists from zero. This plate uses a profile formula and two holes at opposite coordinates.

**`formulas.part`**

```text
partdown 2
part "Formulas, lists and point values" {
  let dims = [18,10]
  let twice = formula(x, is:x*2)
  let station = formula(x, is:[x,0])
  let blank = formula(w, is:rect(w,dims[1]))
  let pts = [[-4,0],station(4)]
  let anchor = [0,0,3]
  let level = anchor.z
  sketch plan on xy { base = blank(dims[0]) }
  plate = extrude(plan, height:twice(level/2))
  holes = hole(plate.top, at:pts, d:2)
  frame seat = place(origin:anchor,z:[0,0,1])
}
```

## Late bindings and units

Use `factors[0]` for the first named list entry, or `[1,2,3][0]` to select from a literal. A parameter declared after a sketch can drive a later operation. This example converts metres and radians, then constrains all three final dimensions. The height is 2 mm because the sine of a quarter turn is one.

**`late.part`**

```text
partdown 2
part "Late bindings and units" {
  let length = 0.012 m
  let phase = 1.5707963267948966 rad
  sketch p on xy { bar = rect(length,6) }
  param height: length = 2 in 1..5
  let factors = [1,2,3,4]
  let rise = height * sin(phase) * factors[0]
  pad = extrude(p,rise)
  check size.x <= 12
  check size.y <= 6
  check size.z <= 5
}
```

## Function lookup

| Call | Result | Input rule |
| --- | --- | --- |
| `abs(x)` | Magnitude | Preserves dimension |
| `min(a,b)`, `max(a,b)` | Smaller or larger value | Compatible dimensions |
| `floor(x)` | Integer at or below x | Scalar only |
| `round(x)` | Nearest integer | Scalar only. Exact half-integers are unsupported |
| `sqrt(x)` | Positive root or zero | Nonnegative, even dimension powers |
| `sin(a)`, `cos(a)`, `tan(a)` | Scalar | Tangent excludes odd multiples of 90° |
| `asin(x)`, `acos(x)` | Angle | Scalar between −1 and 1 inclusive |
| `atan(x)` | Angle | Scalar |
| `atan2(y,x)` | Directed angle | Compatible values, not both zero |

Keep scalar formula expansion within 24 levels and 65,536 calls per numeric environment. Use a computed length where a feature expects a distance. For example, multiplying a trigonometric result by a length retains the length dimension.

A bare pitch in `span/20` can supply millimetres when the result is a count. Fractional counts still fail. In a length context `span/2` remains half the span. A bare rise divided by a length can also express a dimensionless slope.
