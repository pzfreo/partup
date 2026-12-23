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
