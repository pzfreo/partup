# Single-extrusion subset

Experimental rules for Partwright. No claim of complete Partdown compatibility.

```ebnf
file   = "partdown" "2" "part" string "{" { param | binding } sketch solid "}" EOF ;
param  = "param" id ":" "length" "=" expr "in" expr ".." expr string ;
binding = "let" id "=" expr ;
sketch = "sketch" id "on" "xy" "{" id "=" profile "}" ;
profile = circle | "rect" "(" expr "," expr ")" [ "-" circle ] ;
circle = "circle" "(" "d" ":" expr ")" ;
solid  = id "=" "extrude" "(" id "," expr ")" ;
expr   = term { ("+" | "-") term } ;
term   = unary { ("*" | "/") unary } ;
unary  = "-" unary | number | id | "(" expr ")" ;
```

Names use ASCII letters, digits and underscores and cannot start with a digit. Strings are double quoted, single line and unescaped. Use decimal numbers with digits before and after any decimal point. Whitespace and // line comments separate tokens. Expression spans use zero-based UTF-8 byte offsets. Syntax errors use one-based line and column positions.

## Local semantics

- Resolve unique bindings in source order. A parameter default and its override must each satisfy the inclusive range computed with earlier overrides. Only parameters can be overridden.
- Arithmetic uses finite f64 values. A bare numeric expression can supply millimetres where a length is required. In multiplication or division with a dimensioned operand a bare number acts as a scalar. Track integer powers of length and reject incompatible additions, dimensional mismatches and division by zero. Binary operations at equal precedence associate left. Explicit unit suffixes are unsupported.
- Dimensions are strictly positive. Profiles are centred at the origin. A bore must be strictly smaller than both rectangle dimensions. Its cutter extends 1 mm beyond both end faces. The extrusion must reference the declared sketch.
- The front end limits expression recursion and operator counts. Unrecognised constructs fail the entire input. The older parse_blank entry point accepts plain rectangular profiles only.

## Measurement references

Reference volumes in cubic millimetres are 2368 for the blank, 135π for the pin, 4000 − 80π for the coupon and 7500 − 150π for the wider coupon. Centroids are at half height on Z. The independent verifier compares absolute errors against 1e-6 in each measured unit. These checks cover the examples and local rules only.

## Named hole and semantic PMI

After the extrusion, the reader also accepts an optional hole and then zero or more declarations. See [bearing.part](../examples/bearing.part).

```ebnf
hole = id "=" "hole" "(" id "." "top" "," "at" ":" "[" expr "," expr "]" "," "d" ":" expr ")" ;
datum = "datum" id "=" "face" "(" id "." ("bottom" | "top") ")" ;
wall = id "." "wall" ;
size = "tolerance" id "=" "size" "(" wall "," "fit" ":" '"H7"' ")" ;
position = "tolerance" id "=" "position" "(" wall "," "within" ":" expr "," "from" ":" "[" id "]" ")" ;
```

A single named hole passes through a plain rectangular plate along Z. Its centre is in the original XY coordinates. The entire circle must lie inside the plate. The compiler resolves the extrusion's top and bottom and the named hole's wall. Named declaration IDs must be unique within the requirements. Tolerance names are source identifiers only.

A datum attaches to one planar cap. A position declaration references one previously declared datum and applies a cylindrical zone to the bore, with the stated diameter in mm. H7 is encoded as an ISO 286 hole class on a diameter dimension. No numeric limits, basic locating dimensions or extra datums are inferred. The example demonstrates data exchange and does not fully constrain the bore's XY position. Graphical callouts are outside this milestone.

SpringRep names identify source faces. Haecceity writes semantic PMI and Partwright then labels the supported faces in the emitted Part 21 document. Export fails on missing or ambiguous names, changed face order, unexpected cap or bore geometry, refused items or readback differences. See [Quiddity #860](https://github.com/pzfreo/quiddity/issues/860). The resulting geometry and PMI are read back with Haecceity, so this check does not establish compatibility with other CAD readers.
