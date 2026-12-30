partdown 2
// Leadscrew-driven slotted-guide linear actuator demonstrating:
// - Rotary-to-linear coupling (`prismatic(..., follows: drive, per_turn: lead)`)
// - Flush face-to-face mating (`same_way: false`) vs coaxial alignment (`same_way: true`)
// - Geometric pin-in-slot closure (`close guide = pin_slot(...)`)
// - Multi-pose checkpoints and explicit running clearance checks.
assembly "Leadscrew Actuator" {
  param stroke: length = 24 in 12..60 "Total slot travel"
  param lead: length = 4 in 2..10 "Travel per screw revolution"
  param shaft_d: length = 5 in 3..10 "Leadscrew shaft diameter"
  param pin_d: length = 6 in 4..10 "Guide pin diameter"
  param gap: length = 0.25 in 0.1..0.5 "Radial running clearance"

  let bore_d = shaft_d + 2 * gap
  let slot_w = pin_d + 2 * gap
  let screw_len = stroke + 40

  use base = part("actuator_base.part", stroke: stroke, bore_d: bore_d)
  use screw = part("leadscrew.part", shaft_d: shaft_d, shaft_len: screw_len)
  use carriage = part("leadscrew_carriage.part", bore_d: bore_d, pin_d: pin_d)
  use guide_bar = part("slotted_lever.part", stroke: stroke, slot_w: slot_w)

  joint drive = revolute(base.screw_mount, screw.mount, same_way: true,
    limit: -720..720 deg, at: 360 deg)

  joint slide = prismatic(base.rail, carriage.slide_f, same_way: true,
    follows: drive, per_turn: lead, limit: -12..12 mm)

  // Flush face-to-face seating: base posts.top (+Z) meets guide_bar.bottom (-Z) -> same_way: false.
  joint mount_guide = fixed(base.guide_seat, guide_bar.seat, same_way: false)

  // Geometric pin-in-slot closure verified after joint tree placement.
  close guide = pin_slot(guide_bar.slot_f, carriage.pin_f, same_way: true)

  pose retracted = [drive: -720 deg]
  pose center = [drive: 0 deg]
  pose extended = [drive: 720 deg]

  check no_collisions()
  check clearance(base, carriage) >= 0.2 mm
  check clearance(base, screw) >= 0.2 mm
  check clearance(screw, carriage) >= 0.2 mm
  check clearance(carriage, guide_bar) >= 0.2 mm
}
