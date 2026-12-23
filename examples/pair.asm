partdown 2
assembly "Two links" {
  use base = part("link.part")
  use arm = part("link.part")
  joint hinge = cylindrical(base.tip, arm.pivot, same_way: true,
    limit: 0..90 deg, at: 90 deg, limit_z: 1..5, at_z: 1)
  pose folded = [hinge: 0 deg, hinge.z: 3]
}
