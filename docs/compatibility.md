# Rectangular blank profile

This grammar describes Partwright's first experiment. It makes no claim to define the entire language.

```ebnf
file   = "partdown" "2" "part" string "{" { param } sketch solid "}" EOF ;
param  = "param" id ":" "length" "=" number "in" number ".." number string ;
sketch = "sketch" id "on" "xy" "{" id "=" "rect" "(" dim "," dim ")" "}" ;
solid  = id "=" "extrude" "(" id "," dim ")" ;
dim    = number | id ;
```

Identifiers begin with an ASCII letter or underscore and continue with ASCII letters, digits or underscores. Numbers have an integer part and optional decimal fraction. Strings are double quoted, single line and unescaped. Whitespace and line comments may separate tokens.

Local decisions pending interoperability tests:

- Parameter names are unique and default values must lie within inclusive bounds.
- Use finite f64 values in mm. Only positive resolved dimensions are accepted.
- The first extrusion argument must match the sketch name. Profile and solid assignment names are consumed but discarded.
- Return width, depth and extrusion distance. No orientation, placement or topology is inferred.

For a future STEP backend, the original example has a nominal volume of 2368 mm³. Test its three extents as well as volume. Verify a parameter change independently before extending the geometry subset.
