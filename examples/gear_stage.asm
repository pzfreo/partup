partdown 2
// Parametric external spur-gear reduction stage demonstrating:
// - Top-down shared parameters (`m`, `z1`, `z2`, `gap`)
// - Center distance `cd = m * (z1 + z2) / 2`
// - Universal driven-tooth phase alignment (`180 deg + 180 deg / z2`) via `offset_b`
//   (aligns valley 0 at -X for both even and odd `z2`)
// - Coupled follower rotation (`follows: drive, ratio: -z1 / z2`)
// - Explicit radial & axial running clearances verified by checks.
assembly "Spur Gear Stage" {
  param m: length = 2 in 1..4 "Gear module"
  param z1: count = 18 in 18..40 "Drive pinion teeth"
  param z2: count = 24 in 18..60 "Driven gear teeth"
  param face_w: length = 8 in 4..20 "Gear face width"
  param shaft_d: length = 8 in 4..16 "Carrier shaft diameter"
  param gap: length = 0.25 in 0.1..0.5 "Running clearance"
  param backlash: length = 0.2 in 0.05..0.5 "Tooth backlash"

  let cd = m * (z1 + z2) / 2
  let bore_d = shaft_d + 2 * gap
  let phase_b = 180 deg + 180 deg / z2

  use carrier = part("gear_carrier.part", cd: cd, shaft_d: shaft_d, shaft_h: face_w + 2)
  use drive_gear = part("spur_gear.part", teeth: z1, m: m, face_w: face_w, bore_d: bore_d, backlash: backlash)
  use driven_gear = part("spur_gear.part", teeth: z2, m: m, face_w: face_w, bore_d: bore_d, backlash: backlash)

  joint drive = revolute(carrier.shaft_a, drive_gear.hub, same_way: true,
    offset_a: place(origin: [0, 0, gap], z: [0, 0, 1], x: [1, 0, 0]),
    limit: 0..360 deg, at: 15 deg)

  joint driven = revolute(carrier.shaft_b, driven_gear.hub, same_way: true,
    offset_a: place(origin: [0, 0, gap], z: [0, 0, 1], x: [1, 0, 0]),
    offset_b: place(origin: [0, 0, 0], z: [0, 0, 1], x: [cos(phase_b), sin(phase_b), 0]),
    follows: drive, ratio: -z1 / z2)

  pose home = [drive: 0 deg]
  pose quarter = [drive: 90 deg]

  check no_collisions()
  check clearance(carrier, drive_gear) >= 0.2 mm
  check clearance(carrier, driven_gear) >= 0.2 mm
  check clearance(drive_gear, driven_gear) >= 0.05 mm
}
