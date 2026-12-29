use std::io::Write;
use std::process::{Command, Stdio};

use partup::{DistanceKind, QueryStatus, compile, load_step, parse};

fn build_part(src: &str) -> partup::Result<partup::Compiled> {
    let parsed = parse(src)?;
    compile(&parsed, &Default::default())
}

// =========================================================================
// Issue #273: edges(near:) unique local sharp-straight continuation + warning
// =========================================================================

#[test]
fn issue_273_trimmed_diagonal_recovers_with_warning_and_matches_control() {
    let recovered_src = r#"partdown 2
part "Trimmed pick" {
  sketch plan on xy(0) {
    loop = polygon([[0,0],[3.7,0],[3.7,1.7],[4,2],[4,6],[0,6]])
  }
  base = extrude(plan, 5)
  end_round = fillet(edges(near: [4.5,2.5,5]), 0.1)
}
"#;
    let control_src = r#"partdown 2
part "Trimmed pick control" {
  sketch plan on xy(0) {
    loop = polygon([[0,0],[3.7,0],[3.7,1.7],[4,2],[4,6],[0,6]])
  }
  base = extrude(plan, 5)
  end_round = fillet(edges(near: [3.85,1.85,5]), 0.1)
}
"#;
    let recovered = build_part(recovered_src).expect("continuation pick should recover diagonal");
    let control = build_part(control_src).expect("on-edge control pick should succeed");

    // Control pick must be completely silent.
    assert!(
        control.warnings().is_empty(),
        "on-edge control pick should not warn, got {:?}",
        control.warnings()
    );

    // Recovered pick must emit a located warning naming coordinates, miss distance, edge, and midpoint.
    assert_eq!(recovered.warnings().len(), 1);
    let w = &recovered.warnings()[0];
    assert!(w.byte.is_some(), "warning must carry source byte offset");
    assert!(
        w.message.contains("4.500000") && w.message.contains("2.500000"),
        "warning must include requested coordinates: {}",
        w.message
    );
    assert!(
        w.message.contains("0.707107 mm"),
        "warning must report exact finite miss distance: {}",
        w.message
    );
    assert!(
        w.message.contains("3.850000, 1.850000, 5.000000"),
        "warning must suggest on-edge midpoint: {}",
        w.message
    );

    // Recovered solid must match the control pick's volume (proving it filleted the
    // diagonal edge, NOT the closer neighbouring x=4 edge at 0.5 mm!).
    let v_rec = recovered.model().measurements().volume;
    let v_ctl = control.model().measurements().volume;
    assert!(
        (v_rec - v_ctl).abs() < 1e-6,
        "recovered volume {v_rec} should match diagonal control volume {v_ctl}"
    );
    let step = recovered.export_step().expect("STEP export should succeed");
    let loaded = load_step(step.as_bytes(), "recovered").expect("STEP reload should succeed");
    assert!((loaded.measurements().volume - v_ctl).abs() < 1e-4);
}

#[test]
fn issue_273_refuses_off_line_distant_ambiguous_and_box_center_picks() {
    let base = r#"partdown 2
part "Guards" {
  sketch plan on xy(0) {
    loop = polygon([[0,0],[3.7,0],[3.7,1.7],[4,2],[4,6],[0,6]])
  }
  base = extrude(plan, 5)
"#;

    // Off supporting line (even though diagonal midpoint is nearest): must refuse.
    let off_line = format!("{base}  f = fillet(edges(near: [4.5, 2.6, 5]), 0.1)\n}}\n");
    assert!(
        build_part(&off_line).is_err(),
        "pick off every supporting line must be refused"
    );

    // On supporting line, but > 1.0 mm past endpoint (sqrt(2) ≈ 1.414 mm): must refuse.
    let too_far = format!("{base}  f = fillet(edges(near: [5.0, 3.0, 5]), 0.1)\n}}\n");
    assert!(
        build_part(&too_far).is_err(),
        "pick > 1.0 mm beyond endpoint must be refused"
    );

    // Box top center (no supporting edge line passes through it; opposite edges tie): must refuse.
    let box_center_fillet = r#"partdown 2
part "BoxCenter" {
  sketch s on xy(0) { a = rect(10, 10) }
  stock = extrude(s, 6)
  f = fillet(edges(near: [0, 0, 6]), 0.5)
}
"#;
    assert!(build_part(box_center_fillet).is_err());

    let box_center_chamfer = r#"partdown 2
part "BoxCenterChamfer" {
  sketch s on xy(0) { a = rect(10, 10) }
  stock = extrude(s, 6)
  c = chamfer(edges(near: [0, 0, 6]), 0.5)
}
"#;
    assert!(build_part(box_center_chamfer).is_err());

    // Face offset above top face must still refuse (face selectors remain separate).
    let face_miss = r#"partdown 2
part "FaceMiss" {
  sketch s on xy(0) { a = rect(10, 10) }
  stock = extrude(s, 6)
  r = offset(stock.near([0, 0, 7]), by: 1)
}
"#;
    assert!(build_part(face_miss).is_err());
}

#[test]
fn issue_273_ambiguous_collinear_tabs_refuse() {
    // Two disjoint tabs along y = 0, z = 4: tab1 x in [0, 4], tab2 x in [5.2, 9.2].
    // Pick at [4.6, 0, 4] lies on the supporting line of BOTH top-front edges, 0.6 mm <= 1.0 mm past each.
    let src = r#"partdown 2
part "CollinearTabs" {
  sketch s on xy(0) {
    a = polygon([[0,0],[4,0],[4,2],[5.2,2],[5.2,0],[9.2,0],[9.2,6],[0,6]])
  }
  base = extrude(s, 4)
  f = fillet(edges(near: [4.6, 0, 4]), 0.2)
}
"#;
    let err = build_part(src).expect_err("ambiguous collinear continuations must refuse");
    assert!(
        err.message().contains("ambiguous"),
        "expected ambiguous edge error, got: {}",
        err.message()
    );
}

#[test]
fn issue_273_grouped_picks_warn_each_and_verify_all_before_filleting() {
    // Symmetric pair of trimmed diagonals: both picks recover and warn.
    let good_pair = r#"partdown 2
part "Pair" {
  sketch plan on xy(0) {
    loop = polygon([
      [-4,6],[-4,2],[-3.7,1.7],[-3.7,0],
      [3.7,0],[3.7,1.7],[4,2],[4,6]
    ])
  }
  base = extrude(plan, 5)
  ends = fillet(edges(near: [4.5,2.5,5]) + edges(near: [-4.5,2.5,5]), 0.1)
}
"#;
    let compiled = build_part(good_pair).expect("both symmetric continuations should succeed");
    assert_eq!(compiled.warnings().len(), 2);

    // If one pick in the group is invalid, the entire operation fails cleanly before filleting.
    let bad_pair = r#"partdown 2
part "BadPair" {
  sketch plan on xy(0) {
    loop = polygon([
      [-4,6],[-4,2],[-3.7,1.7],[-3.7,0],
      [3.7,0],[3.7,1.7],[4,2],[4,6]
    ])
  }
  base = extrude(plan, 5)
  ends = fillet(edges(near: [4.5,2.5,5]) + edges(near: [-4.5,2.6,5]), 0.1)
}
"#;
    assert!(build_part(bad_pair).is_err());
}

// =========================================================================
// Issue #274: Exact trimmed edge/face distance queries at 10·ε = 1e-6 mm
// =========================================================================

#[test]
fn issue_274_tri_prism_part_and_step_exact_queries_at_ten_eps() {
    let src = r#"partdown 2
part "Tri" {
  sketch plan on xy(0) { a = polygon([[0,0],[10,0],[0,10]]) }
  stock = extrude(plan, 4)
}
"#;
    let compiled = build_part(src).expect("tri prism builds");
    let step_text = compiled.export_step().expect("STEP exports");
    let loaded = load_step(step_text.as_bytes(), "tri").expect("STEP reloads");

    let eps10 = 1e-6;

    // Test identically on both the Partdown compiled solid and its STEP round-trip.
    for (label, is_part) in [("part", true), ("step", false)] {
        let query = |pt: [f64; 3], r: f64, kind: DistanceKind| {
            if is_part {
                compiled.exact_distance(pt, r, kind)
            } else {
                loaded.exact_distance(pt, r, kind)
            }
        };

        // (9, 9, 4): on z=4 plane & inside diagonal AABB, but outside trimmed triangle!
        let q_out = query([9.0, 9.0, 4.0], eps10, DistanceKind::Both);
        assert_eq!(
            q_out.status,
            QueryStatus::Complete,
            "{label} (9,9,4) status"
        );
        assert!(q_out.edges.is_empty(), "{label} (9,9,4) must have 0 edges");
        assert!(q_out.faces.is_empty(), "{label} (9,9,4) must have 0 faces");

        // (1, 1, 4): strictly inside top cap, far from diagonal side face.
        let q_in = query([1.0, 1.0, 4.0], eps10, DistanceKind::Both);
        assert_eq!(q_in.status, QueryStatus::Complete, "{label} (1,1,4) status");
        assert!(q_in.edges.is_empty(), "{label} (1,1,4) must have 0 edges");
        assert_eq!(
            q_in.faces.len(),
            1,
            "{label} (1,1,4) must hit exactly top cap"
        );
        assert!(!q_in.face_tie);
        let top = &q_in.faces[0];
        assert!(top.distance_mm <= 1e-12);
        assert!(!top.on_boundary);
        assert_eq!(top.surface_kind, "plane");
        assert_eq!(top.interior_point_mm, Some([1.0, 1.0, 4.0]));
        if is_part {
            assert_eq!(top.feature_names, vec!["stock".to_owned()]);
        }

        // Edge control: (1, 0, 4.0000009) hits top-front edge (and ties top+front faces).
        let q_hit = query([1.0, 0.0, 4.0000009], eps10, DistanceKind::Both);
        assert_eq!(q_hit.status, QueryStatus::Complete, "{label} hit status");
        assert_eq!(q_hit.edges.len(), 1, "{label} edge hit count");
        assert!(!q_hit.edge_tie);
        assert!((q_hit.edges[0].distance_mm - 9e-7).abs() < 1e-12);
        assert_eq!(q_hit.edges[0].adjacent_face_ids.len(), 2);
        assert_eq!(
            q_hit.faces.len(),
            2,
            "{label} near shared edge must report both adjacent faces"
        );
        assert!(q_hit.face_tie, "{label} shared edge must flag face_tie");
        assert_eq!(q_hit.nearest_face_ids.len(), 2);
        for f in &q_hit.faces {
            assert!(f.on_boundary);
            assert!(
                f.interior_point_mm.is_some(),
                "{label} boundary face hit must still provide a verified interior address"
            );
        }

        // Edge control: (1, 0, 4.0000011) misses strictly at 10·ε.
        let q_miss = query([1.0, 0.0, 4.0000011], eps10, DistanceKind::Both);
        assert_eq!(q_miss.status, QueryStatus::Complete, "{label} miss status");
        assert!(q_miss.edges.is_empty(), "{label} 1.1e-6 must miss edges");
        assert!(q_miss.faces.is_empty(), "{label} 1.1e-6 must miss faces");
    }
}

#[test]
fn issue_274_respects_holes_curved_surfaces_ties_and_usable_addresses() {
    let src = r#"partdown 2
part "HoledPlate" {
  sketch s on xy(0) {
    plate = rect(40, 40)
    bore = circle(d: 12)
    out = plate - bore
  }
  stock = extrude(s, 6)
}
"#;
    let compiled = build_part(src).expect("holed plate builds");
    let eps10 = 1e-6;

    // Hole center on z=6 plane must NOT hit top face.
    let q_hole_center = compiled.exact_distance([0.0, 0.0, 6.0], eps10, DistanceKind::Both);
    assert_eq!(q_hole_center.status, QueryStatus::Complete);
    assert!(q_hole_center.faces.is_empty());
    assert!(q_hole_center.edges.is_empty());

    // Circular hole rim at (6, 0, 6): 1 circular edge, 2 faces (top plane + hole cylinder) tied.
    let q_rim = compiled.exact_distance([6.0, 0.0, 6.0], eps10, DistanceKind::Both);
    assert_eq!(q_rim.status, QueryStatus::Complete);
    assert_eq!(q_rim.edges.len(), 1);
    assert_eq!(q_rim.edges[0].curve_kind, "circle");
    assert_eq!(q_rim.faces.len(), 2);
    assert!(q_rim.face_tie);

    // Cylindrical wall interior at (6, 0, 3): 1 cylinder face, 0 edges; 9e-7 hits, 1.1e-6 misses.
    let q_cyl_hit = compiled.exact_distance([6.0000009, 0.0, 3.0], eps10, DistanceKind::Both);
    assert_eq!(q_cyl_hit.status, QueryStatus::Complete);
    assert!(q_cyl_hit.edges.is_empty());
    assert_eq!(q_cyl_hit.faces.len(), 1);
    assert_eq!(q_cyl_hit.faces[0].surface_kind, "cylinder");
    assert!(!q_cyl_hit.faces[0].on_boundary);
    assert!((q_cyl_hit.faces[0].distance_mm - 9e-7).abs() < 1e-12);

    let q_cyl_miss = compiled.exact_distance([6.0000011, 0.0, 3.0], eps10, DistanceKind::Both);
    assert_eq!(q_cyl_miss.status, QueryStatus::Complete);
    assert!(q_cyl_miss.faces.is_empty());

    // Box corner (20, 20, 6): 3 edges tied, 3 faces tied.
    let q_corner = compiled.exact_distance([20.0, 20.0, 6.0], eps10, DistanceKind::Both);
    assert_eq!(q_corner.status, QueryStatus::Complete);
    assert_eq!(q_corner.edges.len(), 3);
    assert!(q_corner.edge_tie);
    assert_eq!(q_corner.faces.len(), 3);
    assert!(q_corner.face_tie);

    // Resolved interior_point_mm from a shared-edge hit is directly usable in `offset(stock.near(...))`.
    let q_shared = compiled.exact_distance([20.0, 0.0, 6.0], eps10, DistanceKind::Face);
    assert_eq!(q_shared.faces.len(), 2);
    let top_hit = q_shared
        .faces
        .iter()
        .find(|f| f.face_tags.iter().any(|t| t == "stock.end"))
        .expect("top cap face hit (tagged stock.end)");
    let ip = top_hit
        .interior_point_mm
        .expect("verified interior point on top face");
    let edit_src = format!(
        r#"partdown 2
part "EditedPlate" {{
  sketch s on xy(0) {{
    plate = rect(40, 40)
    bore = circle(d: 12)
    out = plate - bore
  }}
  stock = extrude(s, 6)
  raised = offset(stock.near([{}, {}, {}]), by: 2)
}}
"#,
        ip[0], ip[1], ip[2]
    );
    let edited = build_part(&edit_src).expect("resolved interior address works in face edit");
    assert!(
        (edited.model().measurements().bbox_max[2] - 8.0).abs() < 1e-6,
        "offsetting top face by 2 mm should raise z max to 8 mm"
    );

    // Non-finite point or negative radius returns Indeterminate (never false Complete).
    let q_nan = compiled.exact_distance([f64::NAN, 0.0, 0.0], eps10, DistanceKind::Both);
    assert_eq!(q_nan.status, QueryStatus::Indeterminate);
    assert!(!q_nan.reasons.is_empty());
    let q_neg = compiled.exact_distance([0.0, 0.0, 0.0], -1e-6, DistanceKind::Both);
    assert_eq!(q_neg.status, QueryStatus::Indeterminate);
    assert!(!q_neg.reasons.is_empty());
}

#[test]
fn issue_274_conical_and_filleted_torus_surfaces() {
    let cone_src = r#"partdown 2
part "Cone" {
  sketch a on xy(0) { c = circle(d: 20) }
  sketch b on xy(10) { c = circle(d: 10) }
  body = loft([a, b])
}
"#;
    let cone = build_part(cone_src).expect("cone builds");
    // Cone surface at z=5 has radius 7.5 mm.
    let q_cone_hit = cone.exact_distance([7.5, 0.0, 5.0], 1e-6, DistanceKind::Both);
    assert_eq!(q_cone_hit.status, QueryStatus::Complete);
    assert!(q_cone_hit.edges.is_empty());
    assert_eq!(q_cone_hit.faces.len(), 1);
    assert_eq!(q_cone_hit.faces[0].surface_kind, "cone");
    assert!(q_cone_hit.faces[0].distance_mm <= 1e-9);

    let q_cone_miss = cone.exact_distance([7.501, 0.0, 5.0], 1e-6, DistanceKind::Both);
    assert_eq!(q_cone_miss.status, QueryStatus::Complete);
    assert!(q_cone_miss.faces.is_empty());

    // Filleted box (toroidal corner + cylindrical fillet patches): test interior hit and off-surface miss.
    let filleted_src = r#"partdown 2
part "Filleted" {
  sketch s on xy(0) { a = rect(20, 20) }
  body = extrude(s, 10)
  f = fillet(edges(body.top), 2)
}
"#;
    let filleted = build_part(filleted_src).expect("filleted box builds");
    // On the cylindrical top-right fillet at y = 0, center is (8, 0, 8), radius 2:
    // 45-degree point is (8 + sqrt(2), 0, 8 + sqrt(2)).
    let s2 = std::f64::consts::SQRT_2;
    let q_fillet = filleted.exact_distance([8.0 + s2, 0.0, 8.0 + s2], 1e-6, DistanceKind::Both);
    assert_eq!(q_fillet.status, QueryStatus::Complete);
    assert!(q_fillet.edges.is_empty());
    assert_eq!(q_fillet.faces.len(), 1);
    assert_eq!(q_fillet.faces[0].surface_kind, "cylinder");
    assert!(q_fillet.faces[0].distance_mm <= 1e-9);

    // On the smooth tangent seam edge line extension (x = 8, y = 10.4, z = 10):
    // must NOT be recovered by #273 continuation because the edge is smooth, not sharp.
    let smooth_seam_src = r#"partdown 2
part "SmoothSeamGuard" {
  sketch s on xy(0) { a = rect(20, 20) }
  body = extrude(s, 10)
  f = fillet(edges(near: [10, 0, 10]), 2)
  g = fillet(edges(near: [8, 10.4, 10]), 0.5)
}
"#;
    assert!(
        build_part(smooth_seam_src).is_err(),
        "smooth tangent fillet seam extension must not be recovered"
    );
}

#[test]
fn issue_274_review_regressions_untrimmed_continuation_near_rim_and_freeform() {
    let eps10 = 1e-6;

    // 1. Regression for untrimmed curved-surface continuation hitting another face:
    // A plate (z in [0, 6]) with a d=12 boss on top (z in [6, 12]). Querying [6, 0, 0]
    // on the bottom planar face lies on the infinite cylinder continuation of the boss,
    // and MUST return Complete with ONLY the bottom planar face (never Indeterminate).
    let boss_plate = build_part(
        r#"partdown 2
part "BossPlate" {
  sketch base on xy(0) { p = rect(30, 30) }
  plate = extrude(base, 6)
  sketch top on plate.top { b = circle(d: 12) }
  boss = extrude(top, 6)
}
"#,
    )
    .expect("boss plate builds");
    let q_bottom = boss_plate.exact_distance([6.0, 0.0, 0.0], eps10, DistanceKind::Both);
    assert_eq!(q_bottom.status, QueryStatus::Complete);
    assert!(q_bottom.reasons.is_empty());
    assert!(q_bottom.edges.is_empty());
    assert_eq!(q_bottom.faces.len(), 1);
    assert_eq!(q_bottom.faces[0].surface_kind, "plane");
    assert!(q_bottom.faces[0].distance_mm <= 1e-12);

    // 2. Regression for near-rim interior point (< tol::LINEAR from rim) at 10*eps and radius = 0:
    let holed = build_part(
        r#"partdown 2
part "HoledNearRim" {
  sketch s on xy(0) {
    plate = rect(40, 40)
    bore = circle(d: 12)
    out = plate - bore
  }
  stock = extrude(s, 6)
}
"#,
    )
    .expect("holed plate builds");
    // Inside the bore (r = 6 - 9.99e-7, 9e-8 below rim): true distance to cylinder is
    // 9.99e-7 <= 1e-6 while distance to top plane (via rim) is hypot(9.99e-7, 9e-8) = 1.003e-6 > 1e-6.
    let q_near_rim_in =
        holed.exact_distance([5.999999001, 0.0, 5.99999991], eps10, DistanceKind::Face);
    assert_eq!(q_near_rim_in.status, QueryStatus::Complete);
    assert_eq!(
        q_near_rim_in.faces.len(),
        1,
        "in-band cylinder point 9e-8 mm below rim must not be dropped"
    );
    assert_eq!(q_near_rim_in.faces[0].surface_kind, "cylinder");
    assert!((q_near_rim_in.faces[0].distance_mm - 9.99e-7).abs() < 1e-11);

    // Just outside the bore (r = 6 + 9.99e-7, 9e-8 below top face): BOTH top plane (9e-8)
    // and cylinder (9.99e-7) are in-band, sorted strictly with no false tie.
    let q_near_rim_out =
        holed.exact_distance([6.000000999, 0.0, 5.99999991], eps10, DistanceKind::Face);
    assert_eq!(q_near_rim_out.status, QueryStatus::Complete);
    assert_eq!(q_near_rim_out.faces.len(), 2);
    assert!(!q_near_rim_out.face_tie);
    assert_eq!(q_near_rim_out.faces[0].surface_kind, "plane");
    assert!((q_near_rim_out.faces[0].distance_mm - 9e-8).abs() < 1e-11);
    assert_eq!(q_near_rim_out.faces[1].surface_kind, "cylinder");
    assert!((q_near_rim_out.faces[1].distance_mm - 9.99e-7).abs() < 1e-11);

    let q_zero_r = holed.exact_distance([6.0, 0.0, 5.99999995], 0.0, DistanceKind::Face);
    assert_eq!(q_zero_r.status, QueryStatus::Complete);
    assert_eq!(q_zero_r.faces.len(), 1);
    assert_eq!(q_zero_r.faces[0].surface_kind, "cylinder");

    // 3. Elliptical extrusion (closed Curve::Ellipse seam near t=0/TAU + Surface::Extrusion)
    // and smooth multi-section circular loft (Surface::Nurbs):
    let ell = build_part(
        r#"partdown 2
part "EllBoss" {
  sketch s on xy(0) { e = ellipse(20, 10) }
  body = extrude(s, 8)
}
"#,
    )
    .expect("ellipse boss builds");
    let q_ell_edge_hit = ell.exact_distance([10.0, 0.0, 8.0000009], eps10, DistanceKind::Edge);
    assert_eq!(q_ell_edge_hit.status, QueryStatus::Complete);
    assert_eq!(q_ell_edge_hit.edges.len(), 1);
    assert_eq!(q_ell_edge_hit.edges[0].curve_kind, "ellipse");
    assert!((q_ell_edge_hit.edges[0].distance_mm - 9e-7).abs() < 1e-11);

    let q_ell_edge_miss = ell.exact_distance([10.0, 0.0, 8.0000011], eps10, DistanceKind::Edge);
    assert_eq!(q_ell_edge_miss.status, QueryStatus::Complete);
    assert!(q_ell_edge_miss.edges.is_empty());

    let q_ell_wall = ell.exact_distance([10.0, 0.0, 4.0], eps10, DistanceKind::Face);
    assert_eq!(q_ell_wall.status, QueryStatus::Complete);
    assert_eq!(q_ell_wall.faces.len(), 1);
    assert!(q_ell_wall.faces[0].distance_mm <= 1e-12);

    let loft = build_part(
        r#"partdown 2
part "SmoothLoft" {
  sketch a on xy(0) { c = circle(d: 20) }
  sketch b on xy(10) { c = circle(d: 14) }
  sketch c on xy(20) { c = circle(d: 20) }
  body = loft([a, b, c])
}
"#,
    )
    .expect("smooth circular loft builds");
    // At theta = 0 deg, two 120-degree NURBS patches meet along their shared edge (2 tied faces).
    let q_loft_seam = loft.exact_distance([7.0, 0.0, 10.0], eps10, DistanceKind::Face);
    assert_eq!(q_loft_seam.status, QueryStatus::Complete);
    assert_eq!(q_loft_seam.faces.len(), 2);
    assert!(q_loft_seam.face_tie);
    assert!(q_loft_seam.faces.iter().all(|f| f.surface_kind == "nurbs"));

    // At theta = 60 deg (interior of one 120-degree patch), exactly 1 NURBS face hits.
    let q_loft_hit =
        loft.exact_distance([3.5, 3.5 * 3.0_f64.sqrt(), 10.0], eps10, DistanceKind::Face);
    assert_eq!(q_loft_hit.status, QueryStatus::Complete);
    assert_eq!(q_loft_hit.faces.len(), 1);
    assert!(!q_loft_hit.face_tie);
    assert_eq!(q_loft_hit.faces[0].surface_kind, "nurbs");
    assert!(q_loft_hit.faces[0].distance_mm <= 1e-9);

    let q_loft_miss = loft.exact_distance([7.01, 0.0, 10.0], eps10, DistanceKind::Face);
    assert_eq!(q_loft_miss.status, QueryStatus::Complete);
    assert!(q_loft_miss.faces.is_empty());
}

#[test]
fn issue_273_and_274_cli_and_session_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_partup");
    let dir = std::env::temp_dir().join(format!("partup-273-274-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // 1. CLI build for #273 miss.part emits located warning in JSON.
    let miss_part = dir.join("miss.part");
    let miss_step = dir.join("miss.step");
    std::fs::write(
        &miss_part,
        r#"partdown 2
part "Trimmed pick" {
  sketch plan on xy(0) {
    loop = polygon([[0,0],[3.7,0],[3.7,1.7],[4,2],[4,6],[0,6]])
  }
  base = extrude(plan, 5)
  end_round = fillet(edges(near: [4.5,2.5,5]), 0.1)
}
"#,
    )
    .unwrap();
    let out = Command::new(bin)
        .args([
            "build",
            miss_part.to_str().unwrap(),
            "-o",
            miss_step.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run partup build");
    assert!(
        out.status.success(),
        "build failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let build_json: serde_json::Value =
        serde_json::from_slice(&out.stdout).expect("valid build json");
    assert_eq!(build_json["ok"], true);
    let warns = build_json["warnings"].as_array().expect("warnings array");
    assert_eq!(warns.len(), 1);
    let w0 = warns[0].as_str().unwrap();
    assert!(
        w0.contains(":7:") && w0.contains("0.707107 mm"),
        "expected located warning on line 7, got: {w0}"
    );

    // 2. CLI inspect --exact for #274 on both tri.part and tri.step.
    let tri_part = dir.join("tri.part");
    let tri_step = dir.join("tri.step");
    std::fs::write(
        &tri_part,
        r#"partdown 2
part "Tri" {
  sketch plan on xy(0) { a = polygon([[0,0],[10,0],[0,10]]) }
  stock = extrude(plan, 4)
}
"#,
    )
    .unwrap();
    let b_tri = Command::new(bin)
        .args([
            "build",
            tri_part.to_str().unwrap(),
            "-o",
            tri_step.to_str().unwrap(),
        ])
        .output()
        .expect("build tri.step");
    assert!(b_tri.status.success());

    for path in [&tri_part, &tri_step] {
        let out_miss = Command::new(bin)
            .args([
                "inspect",
                path.to_str().unwrap(),
                "--exact",
                "--near",
                "9,9,4",
                "--radius",
                "0.000001",
                "--json",
            ])
            .output()
            .expect("inspect exact miss");
        assert!(out_miss.status.success());
        let j: serde_json::Value = serde_json::from_slice(&out_miss.stdout).unwrap();
        assert_eq!(j["ok"], true);
        assert_eq!(j["mode"], "exact");
        assert_eq!(j["status"], "complete");
        assert_eq!(j["edge_count"], 0);
        assert_eq!(j["face_count"], 0);

        let out_face = Command::new(bin)
            .args([
                "inspect",
                path.to_str().unwrap(),
                "--exact",
                "--faces",
                "--near",
                "1,1,4",
                "--radius",
                "0.000001",
                "--json",
            ])
            .output()
            .expect("inspect exact face");
        assert!(out_face.status.success());
        let jf: serde_json::Value = serde_json::from_slice(&out_face.stdout).unwrap();
        assert_eq!(jf["status"], "complete");
        assert_eq!(jf["kind"], "face");
        assert_eq!(jf["face_count"], 1);
        assert_eq!(jf["face_tie"], false);

        let out_edge = Command::new(bin)
            .args([
                "inspect",
                path.to_str().unwrap(),
                "--exact",
                "--edges",
                "--near",
                "1,0,4.0000009",
                "--radius",
                "0.000001",
                "--json",
            ])
            .output()
            .expect("inspect exact edge");
        assert!(out_edge.status.success());
        let je: serde_json::Value = serde_json::from_slice(&out_edge.stdout).unwrap();
        assert_eq!(je["status"], "complete");
        assert_eq!(je["kind"], "edge");
        assert_eq!(je["edge_count"], 1);
    }

    // 3. Persistent session `inspect` with `exact: true`.
    let mut child = Command::new(bin)
        .arg("session")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn partup session");
    {
        let stdin = child.stdin.as_mut().unwrap();
        writeln!(
            stdin,
            "{}",
            serde_json::json!({
                "id": 1,
                "op": "inspect",
                "params": {
                    "path": tri_part.to_str().unwrap(),
                    "exact": true,
                    "near": [1.0, 0.0, 4.0000009],
                    "radius": 0.000001
                }
            })
        )
        .unwrap();
        writeln!(
            stdin,
            "{}",
            serde_json::json!({"id": 2, "op": "shutdown", "params": {}})
        )
        .unwrap();
    }
    let sess_out = child.wait_with_output().expect("session wait");
    assert!(sess_out.status.success());
    let first_line = String::from_utf8_lossy(&sess_out.stdout)
        .lines()
        .next()
        .expect("first reply")
        .to_owned();
    let reply: serde_json::Value = serde_json::from_str(&first_line).unwrap();
    assert_eq!(reply["ok"], true);
    assert_eq!(reply["result"]["mode"], "exact");
    assert_eq!(reply["result"]["status"], "complete");
    assert_eq!(reply["result"]["edge_count"], 1);
    assert_eq!(reply["result"]["face_count"], 2);
    assert_eq!(reply["result"]["face_tie"], true);

    let _ = std::fs::remove_dir_all(&dir);
}
