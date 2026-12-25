# Materials, manufacturing and tolerances

Metadata records design intent. PartUp keeps material, colour and process choices in its intermediate representation. The STEP exporter warns when it omits them. A stated mass does not change the solid.

```ebnf
designation "identifier" | color [targets] "#RRGGBB"
material "name" [(property: value, ...)]
mass number g|kg | com triple
bought | made by step [then step ...] [as "label"] [, material ...] [, warning "message"]
or bought | or made by ...
datum name = face(feature.role)
tolerance name = size(hole.wall, fit: "H7")
tolerance name = position(hole.wall, within: length, from: [datumName])
```

Supply positive literal properties, a positive integer wall count, a positive layer height in millimetres and infill between 0 and 100 percent. Route labels and warnings are strings. The semantic tolerance subset is restricted to supported planar datums and named bore walls.

## Physical properties and colours

`density` accepts g/mm3, g/cm3 or kg/m3. Modulus, yield and ultimate strength use MPa. Use g or kg for mass and a world triple for the centre of mass. A six-digit RGB colour can apply to the part or named faces. A near target records a world point in millimetres. It does not validate a face hit or colour STEP faces.

**`stock.part`**

```text
partdown 2
part "Physical properties and colours" {
  designation "PL-12"
  material "Steel" (density:7850 kg/m3,modulus:210000 MPa,
    yield:250 MPa,ultimate:400 MPa)
  mass 22.6 g
  com [0,0,3]
  color "#406070"
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  color plate.top + plate.sides "#408080"
  color plate.near([0,0,6]) "#604020"
}
```

## Making and buying

Name the primary process with `made by`. Join steps with `then` and introduce alternatives with `or`. Print settings include a wall count, layer height, infill percentage, process label and Boolean flags. A route can have a quoted label, material and warning.

**`routes.part`**

```text
partdown 2
part "Making and buying" {
  made by cut from sheet then machine
  or made by print(process:"FDM",walls:3,layer:0.2,infill:35,
    supports:true,multicolor:false) as "Trial",
    material "Resin" (density:1.2 g/cm3), warning "Check shrinkage"
  or bought
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
}
```

## Purchased component

`bought` declares a purchased primary item. An alternative process can follow it.

**`catalogue.part`**

```text
partdown 2
part "Purchased component" {
  designation "P-10"
  bought
  or made by "Turn on lathe"
  sketch p on xy { blank = circle(d:10) }
  post = extrude(p,6)
}
```

## Datum and hole tolerances

A datum names a surviving planar face. A size tolerance specifies a fit on the bore wall. Position uses a tolerance and datum list. The nominal tool stays 8 mm in diameter. Use a single solid and a named through hole for this supported AP242 case.

**`tolerance.part`**

```text
partdown 2
part "Datum and hole tolerances" {
  sketch p on xy { blank = rect(24,20) }
  plate = extrude(p,6)
  bore = hole(plate.top,at:[0,0],d:8)
  datum A = face(plate.bottom)
  tolerance fit = size(bore.wall,fit:"H7")
  tolerance location = position(bore.wall,within:0.05,from:[A])
}
```
