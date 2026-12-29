// Original Partdown 2 & 3 demonstration parts (from PartUp's bundled examples
// plus original Partdown 3 showcases).

export const EXAMPLES = [
  {
    id: "jig",
    category: "Partdown 2 — Parametric Basics",
    title: "Drilling Jig",
    subtitle: "Parametric formula, countersunk holes & axis frame",
    source: `partdown 2
part "Drilling jig" {
    param pitch: length = 20 in 16..30 "Hole pitch"
    param depth: length = 6 in 5..40 "Depth"
    param holed: length = 4 in 1..6 "Hole Diameter"
    let blank = formula(w, is: rect(w, max(18, 2 * holed), corner: 2))
    let stations = [[-pitch / 2, 0], [pitch / 2, 0]]
    sketch face on xy { outline = blank(pitch + 14) }
    plate = extrude(face, depth)
    bores = hole(plate.top, at: stations, d: holed, countersink_d: 2 * holed)
    frame axes = axis(bores, at: plate.top)
}`,
  },
  {
    id: "flange",
    category: "Partdown 2 — Parametric Basics",
    title: "Slotted Flange",
    subtitle: "2×2 bolt grid, mirrored slots & symmetric extrude",
    source: `partdown 2
part "Slotted flange" {
    param pitch: length = 40 in 36..46 "Bolt pitch"
    param bore: length = 16 in 10..20 "Centre bore"
    sketch plan on xz(3) {
        stock = rect(64, 56, corner: 6)
        bolts = repeat(circle(r: 2), at: grid(center: [0, 0], count: [2, 2], step: [pitch, pitch]))
        vent = slot(from: [15, -5], to: [15, 5], width: 3)
        outline = stock - circle(d: bore) - bolts - vent - mirror(vent, across: y)
    }
    flange = extrude(plan, 5, both: true)
}`,
  },
  {
    id: "hub",
    category: "Partdown 2 — Parametric Basics",
    title: "Stepped Hub",
    subtitle: "Face-mounted boss sketch & through bore cut",
    source: `partdown 2
part "Stepped hub" {
    param flange: length = 16 in 12..20 "Flange diameter"
    param bore: length = 4 in 2..6 "Bore diameter"
    sketch flange_plan on xy { disk = circle(d: flange) }
    plate = extrude(flange_plan, 2)
    sketch boss_plan on plate.top { disk = circle(d: 8) }
    boss = extrude(boss_plan, 5)
    sketch bore_plan on boss.top { tool = circle(d: bore) }
    spindle = cut(bore_plan)
    frame seat = place(plate.bottom, at: [0,0])
}`,
  },
  {
    id: "bushing",
    category: "Partdown 2 — Finishes & Revolves",
    title: "Lead-in Bushing",
    subtitle: "Hollow sleeve with top & bottom edge chamfers",
    source: `partdown 2
part "Lead-in bushing" {
    param outer_d: length = 16 in 12..24 "Outer diameter"
    param inner_d: length = 10 in 6..12 "Inner diameter"
    param height: length = 12 in 6..24 "Sleeve height"
    sketch plan on xy { ring = circle(d: outer_d) - circle(d: inner_d) }
    sleeve = extrude(plan, height)
    lead = chamfer(edges(sleeve.top + sleeve.bottom, sleeve.sides), 0.5)
}`,
  },
  {
    id: "roller",
    category: "Partdown 2 — Finishes & Revolves",
    title: "Grooved Roller",
    subtitle: "360° solid revolution from a meridian polygon",
    source: `partdown 2
part "Grooved roller" {
    sketch meridian on xz {
        rim = polygon([[2,0],[6,0],[6,2],[5,3],[6,4],[6,6],[2,6]])
    }
    wheel = revolve(meridian, axis: y)
}`,
  },
  {
    id: "rail",
    category: "Partdown 2 — Sweeps & Curves",
    title: "Bent Rectangular Rail",
    subtitle: "3D polyline sweep with corner bend radius",
    source: `partdown 2
part "Bent rectangular rail" {
    param run: length = 30 in 15..70 "Vertical run"
    param bend_r: length = 8 in 4..14 "Bend radius"
    sketch section on xy { bar = rect(6, 3) }
    rail = sweep(section, along: [[0,0,0], [0,0,run], [24,0,run]], bend: bend_r)
}`,
  },
  {
    id: "fin",
    category: "Partdown 2 — Sweeps & Curves",
    title: "Spline Fin",
    subtitle: "Smooth cubic B-spline profile path",
    source: `partdown 2
part "Fin" {
    let edge = [[3,1], [6,4], [7,8], [6,10]]
    sketch plan on xy {
        outline = path([0,0], spline(edge), line([0,10]))
    }
    skin = extrude(plan, 1)
}`,
  },
  {
    id: "bearing",
    category: "Partdown 2 — AP242 PMI & Materials",
    title: "Bearing Plate (AP242 PMI)",
    subtitle: "Datum A, ISO H7 fit & Ø0.05 position tolerance",
    source: `partdown 2
part "Bearing plate" {
    param dia: length = 12 in 8..20 "Bore diameter"
    sketch plan on xy { outline = rect(60, 40) }
    plate = extrude(plan, 10)
    bearing = hole(plate.top, at: [5, -3], d: dia)
    datum A = face(plate.bottom)
    tolerance seat = size(bearing.wall, fit: "H7")
    tolerance location = position(bearing.wall, within: 0.05, from: [A])
}`,
  },
  {
    id: "mount",
    category: "Partdown 2 — AP242 PMI & Materials",
    title: "Locator Block (Steel + Mass)",
    subtitle: "Material density, mass, color, routes, frames & PMI",
    source: `partdown 2
part "Locator block" {
    material "Tool steel" (density: 0.0078 g/mm3, modulus: 210000 MPa, ultimate: 900 MPa)
    color "#416276"
    made by saw then machine
    or made by print(process: "SLM"), material "Stainless" as "Prototype"

    param pitch: length = 2 cm in 15 mm..25 mm "Pitch"
    param rows: count = 2 in 1..4 "Rows"
    param angle: angle = 30 deg "Slope angle"
    param factor: ratio = 0.5 "Hole offset ratio"
    let height = pitch * sin(angle)
    sketch plan on xy { stock = rect(rows * pitch, pitch) }
    body = extrude(plan, height)
    pilot = hole(body.top, at: [pitch * factor, 0], d: 4 mm)
    frame mount = axis(pilot, at: body.top)
    frame bed = place(body.bottom, at: [0, 0])
    frame reference = place(origin: [0, 0, height], z: [0, 0, 2], x: [2, 0, 0])
    datum A = face(body.bottom)
    tolerance fit = size(pilot.wall, fit: "H7")
    tolerance location = position(pilot.wall, within: 0.1 mm, from: [A])
}`,
  },
  {
    id: "enclosure",
    category: "Partdown 3 — Modern Features & Checks",
    title: "Shelled Housing (Partdown 3)",
    subtitle: "Unit-inferred params, shell cavity, fillets & live checks",
    source: `partdown 3
part "Sensor housing" {
    material "6061-T6 Aluminum" (density: 2.7 g/cm3, modulus: 69 GPa, yield: 276 MPa)
    color "#3b7ea1"

    param width = 56 mm in 36..88 mm "Housing width"
    param depth = 40 mm in 28..64 mm "Housing depth"
    param height = 22 mm in 14..38 mm "Housing height"
    param wall = 2.5 mm in 1.2..5.0 mm "Wall thickness"

    sketch footprint on xy {
        outline = rect(width, depth, corner: 6 mm)
    }
    body = extrude(footprint, height)
    bottom_round = fillet(edges(body.bottom), 2 mm)
    cavity = shell(open: body.top, wall: wall)
    ports = hole(
        body.front,
        at: [[-width / 4, height / 2], [width / 4, height / 2]],
        d: 6 mm,
        depth: wall + 2 mm
    )

    // Drag width > 80 mm or wall < 1.5 mm to see live design checks react!
    check size.x <= 80 mm
    check min_wall >= 1.5 mm
}`,
  },
  {
    id: "nozzle",
    category: "Partdown 3 — Modern Features & Checks",
    title: "Lofted Venturi Nozzle",
    subtitle: "Smooth C² 3-section circular loft, dual-open shell & flange",
    source: `partdown 3
part "Venturi nozzle" {
    material "316L Stainless" (density: 8.0 g/cm3, yield: 205 MPa)
    color "#5a7d95"

    param inlet_d = 32 mm in 24..44 mm "Inlet diameter"
    param throat_d = 18 mm in 12..24 mm "Throat diameter"
    param outlet_d = 26 mm in 18..36 mm "Outlet diameter"
    param length = 42 mm in 28..60 mm "Nozzle length"
    param wall = 2.0 mm in 1.2..3.5 mm "Wall thickness"

    sketch s0 on xy(0 mm) { c = circle(d: inlet_d) }
    sketch s1 on xy(length * 0.45) { c = circle(d: throat_d) }
    sketch s2 on xy(length) { c = circle(d: outlet_d) }
    nozzle = loft([s0, s1, s2])
    bore = shell(open: nozzle.bottom + nozzle.top, wall: wall)

    sketch flange_sk on xy(0 mm) {
        plate = circle(d: inlet_d + 16 mm) - circle(d: inlet_d - 2 * wall)
        bolts = repeat(circle(d: 4.5 mm), at: ring(center: [0, 0], d: inlet_d + 9 mm, count: 4))
        outline = plate - bolts
    }
    flange = extrude(flange_sk, 4 mm)
}`,
  },
  {
    id: "spring",
    category: "Partdown 3 — Modern Features & Checks",
    title: "Helical Coil Spring",
    subtitle: "Parametric helical tube sweep along a 3D helix",
    source: `partdown 3
part "Compression spring" {
    material "Music wire" (density: 7.85 g/cm3, modulus: 207 GPa)
    color "#6d889c"

    param coil_d = 22 mm in 14..36 mm "Mean coil diameter"
    param wire_d = 2.6 mm in 1.5..4.5 mm "Wire diameter"
    param pitch = 6.5 mm in 4.5..12 mm "Helix pitch"
    param turns: count = 4 in 2..7 "Active turns"

    coil = tube(along: helix(d: coil_d, pitch: pitch, turns: turns), d: wire_d)
}`,
  },
];

export const SYNTAX_CARDS = [
  {
    title: "Document & Parameters",
    desc: "Declare the Partdown version (2 or 3), typed parameters with slider bounds, local formulas, material density, and design checks.",
    snippet: `partdown 3
part "Bracket" {
    material "6061-T6" (density: 2.7 g/cm3)
    param w = 48 mm in 24..96 mm "Width"
    let half = w / 2
    check size.x <= 100 mm
}`,
  },
  {
    title: "2D Sketches & Booleans",
    desc: "Draw on xy, xz, yz, offset planes like xy(10), or any planar face (plate.top). Combine profiles with + (union), - (difference), and & (intersection).",
    snippet: `    sketch plan on xy {
        base = rect(50, 30, corner: 4)
        holes = repeat(circle(d: 5), at: grid(center: [0, 0], count: [2, 2], step: [34, 16]))
        vent = slot(from: [-8, 0], to: [8, 0], width: 6)
        outline = base - holes - vent
    }`,
  },
  {
    title: "Paths, Arcs & Splines",
    desc: "Build custom contours with line, 3-point arc (through:), radius arc (radius:, way: cw|ccw), and smooth cubic splines.",
    snippet: `    sketch cam on xy {
        outline = path([0, 0],
            line([24, 0]),
            arc([24, 16], radius: 8, way: ccw),
            spline([[12, 20], [0, 14]])
        )
    }`,
  },
  {
    title: "3D Operations",
    desc: "Extrude, cut (omit depth for through-cuts), revolve, loft multi-section profiles, sweep along polylines or splines, and build helical tubes.",
    snippet: `    body = extrude(plan, 12, draft: 2 deg)
    pocket = cut(cavity_sk, depth: 6)
    hub = revolve(meridian, axis: y)
    taper = loft([s0, s1, s2])
    coil = tube(along: helix(d: 20, pitch: 5, turns: 4), d: 2)`,
  },
  {
    title: "Holes, Shells & Finishes",
    desc: "Drill countersunk/counterbored/threaded holes, hollow solids with shell, and apply fillets or chamfers via semantic edge selectors.",
    snippet: `    bores = hole(body.top, at: ring(center: [0, 0], d: 30, count: 6), d: 4.5, countersink_d: 8)
    hollow = shell(open: body.top, wall: 2)
    smooth = fillet(edges(body.top), 1.5)
    bevel = chamfer(edges(body.bottom), 1.0)`,
  },
  {
    title: "AP242 Semantic PMI & Frames",
    desc: "Declare coordinate frames, datums, ISO 286 size fits (H7, m6, ...), and positional tolerances. The browser playground parses and displays PMI metadata while exporting AP214 geometry; the native PartUp CLI emits full AP242 STEP files.",
    snippet: `    frame mount = axis(bores, at: body.top)
    datum A = face(body.bottom)
    tolerance fit = size(bores.wall, fit: "H7")
    tolerance loc = position(bores.wall, within: 0.05, from: [A])`,
  },
];
