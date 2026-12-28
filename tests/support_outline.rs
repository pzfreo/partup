use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};

fn build(text: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(text)?, &Default::default())
}

const SOURCE: &str = r#"partdown 2 part "Gauge" {
    sketch s on xz { p=polygon([[0,0],[12,0],[0,12]]) }
    base=extrude(s,2)
    sketch marks on base.front {
        mask=rect(2,14,center:[4,6])
        tick=mask & outline()
    }
    ink=extrude(marks,0.5)
}"#;

#[test]
fn clip_to_support() {
    let input = "polygon([[0,0],[12,0],[0,12]])";
    let pi = std::f64::consts::PI;
    // Integrate 12-x from x=3 to x=5. Rounding the corners
    // by 0.5 leaves that band clear of all three tangency points.
    let area = 72.;
    let rounded = area - 0.25 * (1. + 2. * (1. + 2f64.sqrt()) - pi);
    for (src, expected) in [
        (SOURCE.to_owned(), area * 2. + 16. * 0.5),
        (
            SOURCE.replace(input, "polygon([[0,0],[12,0],[0,12]],corner:0.5)"),
            rounded * 2. + 16. * 0.5,
        ),
        (
            SOURCE
                .replace(input, "rect(8,10)")
                .replace("xz", "xy")
                .replace("base.front", "base.top"),
            80. * 2. + 6. * 0.5,
        ),
        (
            SOURCE
                .replace(input, "circle(r:4)")
                .replace("rect(2,14,center:[4,6])", "rect(6,12,center:[3,0])"),
            16. * pi * 2. + 8. * pi * 0.5,
        ),
    ] {
        let m = build(&src).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "mark").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(check::check(&b).is_empty());
        assert!(
            (measure::volume(&b) - expected).abs() < 1e-7,
            "{} vs {expected}",
            measure::volume(&b)
        );
    }
}
#[test]
fn ambiguous_outline_is_not_guessed() {
    for src in [
        SOURCE.replace("base.front", "xz"),
        SOURCE.replace("polygon([[0,0],[12,0],[0,12]])", "rect(20,20)-circle(r:1)"),
        SOURCE
            .replace(
                "polygon([[0,0],[12,0],[0,12]])",
                "rect(2,2) q=rect(3,3,center:[5,0])",
            )
            .replace("xz", "xy")
            .replace("base.front", "base.top"),
    ] {
        assert!(build(&src).err().unwrap().to_string().contains("outline()"));
    }
}

#[test]
fn named_cap_fragment_before_drilling() {
    let text = r#"partdown 2 part "Split deck" {
        sketch s on xy { stock=rect(24,16) }
        base=extrude(s,5)
        sketch t on base.top { groove=rect(4,20) }
        channel=cut(t,depth:2)
        holes=hole(base.top.near([-8,0,2+3]),at:[[-6,3],[-6,-3]],d:2)
    }"#;
    let m = build(text).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "slot").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(check::check(&b).is_empty());
    let expected = 24. * 16. * 5. - 4. * 16. * 2. - 10. * std::f64::consts::PI;
    assert!((measure::volume(&b) - expected).abs() < 1e-7);
    for point in ["8,0,5", "-2,0,5", "0,0,3", "-8,0,0", "-8,0,5.001"] {
        assert!(build(&text.replace("-8,0,2+3", point)).is_err(), "{point}");
    }
    assert!(build(&text.replace("[-6,-3]", "[6,-3]")).is_err());
    assert!(build(&text.replace("[[-6,3],[-6,-3]]", "[6,0]")).is_err());
}

#[test]
fn point_qualified_directional_hole_targets() {
    // Issue #146: Partdown 2 hole on a point-qualified right cap of a symmetric YZ extrusion.
    // Witness [5, 2, 4] selects the cap at x = 5 while `at: [0, 0]` drills along the X axis.
    let right_src = r#"partdown 2
part "Side drilling block-2" {
  sketch section on yz { outline = rect(16, 12) }
  boss = extrude(section, 10, both: true)
  bore = hole(boss.right.near([5, 2, 4]), at: [0, 0], d: 2)
}"#;
    let m = build(right_src).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "right_bore").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(check::check(&b).is_empty());
    let expected_vol = 1920. - 10. * std::f64::consts::PI;
    let expected_area = 944. + 18. * std::f64::consts::PI;
    assert!(
        (measure::volume(&b) - expected_vol).abs() < 1e-6,
        "vol {}",
        measure::volume(&b)
    );
    assert!(
        (measure::area(&b) - expected_area).abs() < 1e-6,
        "area {}",
        measure::area(&b)
    );
    let c = measure::mass_properties(&b).centre;
    assert!(c.x.abs() < 1e-6 && c.y.abs() < 1e-6 && c.z.abs() < 1e-6);

    // Opposite face `left.near([-5, 2, 4])` and XZ `front.near` / `back.near` also work.
    let left_src = right_src.replace("boss.right.near([5, 2, 4])", "boss.left.near([-5, 2, 4])");
    let m_left = build(&left_src).unwrap();
    assert!((m_left.measurements().volume - expected_vol).abs() < 1e-6);

    // Non-zero `at:` coordinates on `left.near` keep the exact same face-local frame as `left`.
    let left_offset_plain = r#"partdown 2
part "Left offset plain" {
  sketch section on yz { outline = rect(16, 12) }
  boss = extrude(section, 10, both: true)
  bore = hole(boss.left, at: [2, 3], d: 2)
}"#;
    let left_offset_near = left_offset_plain.replace("boss.left,", "boss.left.near([-5, 0, 0]),");
    let m_lo_plain = build(left_offset_plain).unwrap();
    let m_lo_near = build(&left_offset_near).unwrap();
    for i in 0..3 {
        assert!(
            (m_lo_plain.measurements().centroid[i] - m_lo_near.measurements().centroid[i]).abs()
                < 1e-9
        );
    }

    let front_src = r#"partdown 2
part "Front drilling" {
  sketch section on xz { outline = rect(16, 12) }
  boss = extrude(section, 10, both: true)
  bore = hole(boss.front.near([3, -5, 2]), at: [0, 0], d: 2)
}"#;
    let m_front = build(front_src).unwrap();
    assert!((m_front.measurements().volume - expected_vol).abs() < 1e-6);

    let back_src = front_src.replace("boss.front.near([3, -5, 2])", "boss.back.near([3, 5, 2])");
    let m_back = build(&back_src).unwrap();
    assert!((m_back.measurements().volume - expected_vol).abs() < 1e-6);

    // Non-cap lateral face of an XY extrusion (`plate.right.near(...)`).
    let xy_side = r#"partdown 2
part "Lateral right bore" {
  sketch s on xy { p = rect(10, 16) }
  plate = extrude(s, 12)
  bore = hole(plate.right.near([5, 2, 6]), at: [0, 6], d: 2)
}"#;
    let m_xy_side = build(xy_side).unwrap();
    assert!((m_xy_side.measurements().volume - expected_vol).abs() < 1e-6);

    // Split `right` cap (grooved into two fragments) selects the witnessed fragment cleanly.
    let split_right = r#"partdown 2
part "Split right cap" {
  sketch section on yz { outline = rect(20, 14) }
  boss = extrude(section, 10, both: true)
  sketch groove on boss.right { slot = rect(4, 16) }
  cut_slot = cut(groove, depth: 2)
  bore = hole(boss.right.near([5, 6, 0]), at: [6, 0], d: 2)
}"#;
    let m_split = build(split_right).unwrap();
    let expected_split = 20. * 14. * 10. - 4. * 14. * 2. - 10. * std::f64::consts::PI;
    assert!((m_split.measurements().volume - expected_split).abs() < 1e-5);

    // Witness on wrong face (`left` when `right` is named) or off the cap fails explicitly.
    assert!(
        build(&right_src.replace("[5, 2, 4]", "[-5, 2, 4]")).is_err(),
        "witness on opposite face must fail"
    );
    assert!(
        build(&right_src.replace("[5, 2, 4]", "[5.5, 2, 4]")).is_err(),
        "witness off cap must fail"
    );
    assert!(
        build(&split_right.replace("at: [6, 0]", "at: [-6, 0]")).is_err(),
        "drill centre on other fragment must fail"
    );
    let bad_split_witness = build(&split_right.replace("[5, 6, 0]", "[-5, 6, 0]"))
        .unwrap_err()
        .to_string();
    assert!(
        bad_split_witness.contains("witness"),
        "expected witness error on split cap, got: {bad_split_witness}"
    );
}

#[test]
fn partdown_3_point_refined_top_and_bottom_holes_preserve_bottom_y_reversal() {
    // Issue #145: Partdown 3 point-refined top and bottom hole targets with counterbore/countersink
    // preserve X and negate local Y on bottom caps.
    let src = r#"partdown 3
part "Bottom and top bores" {
  sketch s on xy { p = rect(80, 50) }
  plate = extrude(s, 10)
  top_cb = hole(plate.top.near([0, 0, 10]), at: [10, -5], d: 4, counterbore_d: 8, counterbore_depth: 2)
  bot_cb = hole(plate.bottom.near([0, 0, 0]), at: [[-20, -10], [20, -10]], d: 4, counterbore_d: 8, counterbore_depth: 2)
  bot_cs = hole(plate.bottom.near([0, 0, 0]), at: [[30, 12], [-30, -12]], d: 4, countersink_d: 8)
}"#;
    let m = build(src).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "v3_holes").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(check::check(&b).is_empty());

    // Collect distinct (x, y) cylinder axes for r = 2 mm (pilot) and r = 4 mm (counterbore).
    let mut cb_axes = Vec::new();
    let mut cs_axes = Vec::new();
    for id in b.face_ids() {
        match &b.face(id).surface {
            springrep::geom::Surface::Cylinder(c) if (c.radius - 4.).abs() < 1e-6 => {
                cb_axes.push((c.frame.origin.x, c.frame.origin.y));
            }
            springrep::geom::Surface::Cone(c) => {
                cs_axes.push((c.frame.origin.x, c.frame.origin.y));
            }
            _ => {}
        }
    }
    let has_pt = |pts: &[(f64, f64)], x: f64, y: f64| {
        pts.iter()
            .any(|&(px, py)| (px - x).abs() < 1e-6 && (py - y).abs() < 1e-6)
    };
    // Top counterbore stays at (10, -5).
    assert!(
        has_pt(&cb_axes, 10., -5.),
        "missing top counterbore at (10, -5): {cb_axes:?}"
    );
    // Bottom counterbores negate local Y while keeping X: (-20, +10) and (+20, +10).
    assert!(
        has_pt(&cb_axes, -20., 10.),
        "missing bottom counterbore at (-20, 10): {cb_axes:?}"
    );
    assert!(
        has_pt(&cb_axes, 20., 10.),
        "missing bottom counterbore at (20, 10): {cb_axes:?}"
    );
    // Bottom countersinks negate local Y while keeping X: (30, -12) and (-30, +12).
    assert!(
        has_pt(&cs_axes, 30., -12.),
        "missing bottom countersink at (30, -12): {cs_axes:?}"
    );
    assert!(
        has_pt(&cs_axes, -30., 12.),
        "missing bottom countersink at (-30, 12): {cs_axes:?}"
    );
}

#[test]
fn start_and_reversed_end_holes_on_xz_and_yz_match_back_and_left() {
    // Issue #202: `hole(body.start, ...)` (and `body.end` on reversed extrusions) on `xz`
    // and `yz` extrusions must negate axis 0 (`u`), matching `body.back` and `body.left`,
    // while `xy` lower caps continue negating axis 1 (`v`).
    let expected_vol = 20. * 10. * 6. - 6. * std::f64::consts::PI * 4.;

    // 1. Ascending xz: body.start == body.back (+Y face) -> negates X.
    let xz_start = build(
        r#"partdown 2 part "xz_start" {
  sketch s on xz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6)
  h = hole(body.start, at: [-15, 0], d: 4)
}"#,
    )
    .unwrap();
    let xz_back = build(
        r#"partdown 2 part "xz_back" {
  sketch s on xz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6)
  h = hole(body.back, at: [-15, 0], d: 4)
}"#,
    )
    .unwrap();
    assert!((xz_start.measurements().volume - expected_vol).abs() < 1e-5);
    assert!((xz_back.measurements().volume - expected_vol).abs() < 1e-5);
    for i in 0..3 {
        assert!(
            (xz_start.measurements().centroid[i] - xz_back.measurements().centroid[i]).abs() < 1e-6
        );
    }
    assert!(
        build(
            r#"partdown 2 part "xz_miss" {
  sketch s on xz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6)
  h = hole(body.start, at: [15, 0], d: 4)
}"#
        )
        .is_err()
    );

    // 2. Ascending yz: body.start == body.left (-X face) -> negates local u (Y).
    let yz_start = build(
        r#"partdown 2 part "yz_start" {
  sketch s on yz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6)
  h = hole(body.start, at: [-15, 0], d: 4)
}"#,
    )
    .unwrap();
    let yz_left = build(
        r#"partdown 2 part "yz_left" {
  sketch s on yz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6)
  h = hole(body.left, at: [-15, 0], d: 4)
}"#,
    )
    .unwrap();
    assert!((yz_start.measurements().volume - expected_vol).abs() < 1e-5);
    assert!((yz_left.measurements().volume - expected_vol).abs() < 1e-5);
    for i in 0..3 {
        assert!(
            (yz_start.measurements().centroid[i] - yz_left.measurements().centroid[i]).abs() < 1e-6
        );
    }

    // 3. Reversed (descending) xz and yz extrusions: body.end is the lower cap -> negates u.
    let xz_rev_end = build(
        r#"partdown 2 part "xz_rev_end" {
  sketch s on xz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6, down: true)
  h = hole(body.end, at: [-15, 0], d: 4)
}"#,
    )
    .unwrap();
    assert!((xz_rev_end.measurements().volume - expected_vol).abs() < 1e-5);
    let yz_rev_end = build(
        r#"partdown 2 part "yz_rev_end" {
  sketch s on yz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6, down: true)
  h = hole(body.end, at: [-15, 0], d: 4)
}"#,
    )
    .unwrap();
    assert!((yz_rev_end.measurements().volume - expected_vol).abs() < 1e-5);

    // 4. Ascending xy: body.start == body.bottom (-Z face) still negates axis 1 (Y).
    let xy_start = build(
        r#"partdown 2 part "xy_start" {
  sketch s on xy { r = rect(10, 20, center: [0, 15]) }
  body = extrude(s, 6)
  h = hole(body.start, at: [0, -15], d: 4)
}"#,
    )
    .unwrap();
    let xy_bottom = build(
        r#"partdown 2 part "xy_bottom" {
  sketch s on xy { r = rect(10, 20, center: [0, 15]) }
  body = extrude(s, 6)
  h = hole(body.bottom, at: [0, -15], d: 4)
}"#,
    )
    .unwrap();
    assert!((xy_start.measurements().volume - expected_vol).abs() < 1e-5);
    for i in 0..3 {
        assert!(
            (xy_start.measurements().centroid[i] - xy_bottom.measurements().centroid[i]).abs()
                < 1e-6
        );
    }

    // 5. World-space coordinates on xz body.start are NOT negated, and `frame place(body.start)`
    //    matches `place(body.back)` / `place(body.left)`.
    let xz_world_and_frames = build(
        r#"partdown 2 part "xz_world_frames" {
  sketch s on xz { r = rect(20, 10, center: [15, 0]) }
  body = extrude(s, 6)
  h = hole(body.start.near([15, 0, 0]), at: [[15, 0, 0]], d: 4)
  frame f_start = place(body.start, at: [-15, 2])
  frame f_back = place(body.back, at: [-15, 2])
}"#,
    )
    .unwrap();
    assert!((xz_world_and_frames.measurements().volume - expected_vol).abs() < 1e-5);
    assert_eq!(xz_world_and_frames.frames["f_start"].origin, [15., 0., 2.]);
    assert_eq!(
        xz_world_and_frames.frames["f_start"].origin,
        xz_world_and_frames.frames["f_back"].origin
    );

    // 6. Repeated circular blind pockets cut upward from `xy` bottom: both `sketch on plate.bottom`
    //    and `hole(wells.floor, ...)` use local `(+X, -Y)` (#235).
    let up_pockets = build(
        r#"partdown 2 part "up_pockets" {
  sketch s on xy { r = rect(40, 30) }
  plate = extrude(s, 10)
  sketch p on plate.bottom {
    c1 = circle(d: 8, center: [-10, 6])
    c2 = circle(d: 8, center: [10, 6])
    both = c1 + c2
  }
  wells = cut(p, depth: 3)
  bores = hole(wells.floor, at: [[-10, 6], [10, 6]], d: 4)
}"#,
    )
    .unwrap();
    let expected_up =
        40. * 30. * 10. - 2. * (3. * std::f64::consts::PI * 16. + 7. * std::f64::consts::PI * 4.);
    assert!(
        (up_pockets.measurements().volume - expected_up).abs() < 1e-4,
        "upward xy circular_floors: expected {expected_up:.6}, got {:.6}",
        up_pockets.measurements().volume
    );
}
