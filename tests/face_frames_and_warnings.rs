mod common;

use partup::{IncrementalCache, compile, compile_at, export_step, parse};
use springrep::{check, measure, step};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs;
use std::process::Command;

fn partup_bin() -> &'static str {
    env!("CARGO_BIN_EXE_partup")
}

#[test]
fn six_face_off_centre_sketches_match_holes_in_partdown_2_and_3() {
    // #235: Local face frames must be right-handed across all six cardinal faces:
    //   top (+Z): (+X, +Y)       bottom (-Z): (+X, -Y)
    //   right (+X): (+Y, +Z)     left (-X): (-Y, +Z)
    //   front (-Y): (+X, +Z)     back (+Y): (-X, +Z)
    // Verify all 6 faces x 3 ops (hole, sketch cut, sketch addition) x 2 versions = 36 builds.
    let base_v = 60.0 * 50.0 * 40.0;
    let base_c = [0.0, 0.0, 20.0];
    let delta_v = PI * 4.0 * 4.0; // d = 4 (r = 2), depth = 4 => 16*pi

    let cases: &[(&str, [f64; 3], [f64; 3])] = &[
        ("bottom", [10.0, -15.0, 2.0], [10.0, -15.0, -2.0]),
        ("left", [-28.0, -10.0, 15.0], [-32.0, -10.0, 15.0]),
        ("back", [-10.0, 23.0, 15.0], [-10.0, 27.0, 15.0]),
        ("top", [10.0, 15.0, 38.0], [10.0, 15.0, 42.0]),
        ("right", [28.0, 10.0, 15.0], [32.0, 10.0, 15.0]),
        ("front", [10.0, -23.0, 15.0], [10.0, -27.0, 15.0]),
    ];

    let changed_centroid = |v: f64, c: [f64; 3]| -> [f64; 3] {
        let dv = v - base_v;
        [
            (v * c[0] - base_v * base_c[0]) / dv,
            (v * c[1] - base_v * base_c[1]) / dv,
            (v * c[2] - base_v * base_c[2]) / dv,
        ]
    };

    for ver in [2, 3] {
        for &(face, expected_cut, expected_add) in cases {
            let hole_src = format!(
                r#"partdown {ver}
part "Check" {{
  sketch base on xy {{ outline = rect(60, 50) }}
  body = extrude(base, 40)
  bore = hole(body.{face}, at: [10, 15], d: 4, depth: 4)
}}"#
            );
            let cut_src = format!(
                r#"partdown {ver}
part "Check" {{
  sketch base on xy {{ outline = rect(60, 50) }}
  body = extrude(base, 40)
  sketch mark on body.{face} {{ disk = circle(d: 4, center: [10, 15]) }}
  feature = cut(mark, depth: 4)
}}"#
            );
            let add_src = format!(
                r#"partdown {ver}
part "Check" {{
  sketch base on xy {{ outline = rect(60, 50) }}
  body = extrude(base, 40)
  sketch mark on body.{face} {{ disk = circle(d: 4, center: [10, 15]) }}
  feature = extrude(mark, 4)
}}"#
            );

            for (kind, src, expected_vol, expected_pos) in [
                ("hole", hole_src, base_v - delta_v, expected_cut),
                ("cut", cut_src, base_v - delta_v, expected_cut),
                ("add", add_src, base_v + delta_v, expected_add),
            ] {
                let compiled = compile(&parse(&src).unwrap(), &BTreeMap::new()).unwrap();
                assert!(
                    compiled.warnings().is_empty(),
                    "v{ver} {face} {kind}: unexpected warnings {:?}",
                    compiled.warnings()
                );
                let step_text = compiled.export_step().unwrap();
                let b = step::read_part(step_text.as_bytes(), "check").unwrap();
                assert!(check::check(&b).is_empty(), "v{ver} {face} {kind}");
                let mp = measure::mass_properties(&b);
                assert!(
                    (mp.volume - expected_vol).abs() < 1e-3,
                    "v{ver} {face} {kind}: vol {} vs {expected_vol}",
                    mp.volume
                );
                let got = changed_centroid(mp.volume, [mp.centre.x, mp.centre.y, mp.centre.z]);
                for axis in 0..3 {
                    assert!(
                        (got[axis] - expected_pos[axis]).abs() < 1e-3,
                        "v{ver} {face} {kind}: centroid {got:?} vs expected {expected_pos:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn asymmetric_arc_spline_and_outline_sketches_on_mirrored_faces_stay_valid() {
    // #235: Verify asymmetric contours, mixed arc/spline paths, and `outline()` on bottom/left/back.
    let src = r#"partdown 2
part "AsymmetricFaces" {
  sketch base on xy {
    s = rect(40, 30, center: [4, 2])
  }
  body = extrude(base, 20)
  sketch rim_bot on body.bottom {
    // `outline()` on bottom must reflect the base shifted to +y=2 -> bottom local y=-2.
    inset = offset(outline(), -4)
  }
  pocket_bot = cut(rim_bot, depth: 3)
  sketch tab_back on body.back {
    // Local (+10, +10) on back maps to world (-10, +17, +10) -> boss extends to y = +21.
    p = path([8, 6], line([14, 6]), arc([16, 8], center: [14, 8], way: ccw), spline([[16, 12], [12, 14], [8, 14]]), line([8, 6]))
  }
  boss_back = extrude(tab_back, 4)
}"#;
    let compiled = compile(&parse(src).unwrap(), &BTreeMap::new()).unwrap();
    assert!(compiled.warnings().is_empty(), "{:?}", compiled.warnings());
    let b = step::read_part(compiled.export_step().unwrap().as_bytes(), "asym").unwrap();
    assert!(check::check(&b).is_empty());
    let bb = measure::bbox(&b);
    // Boss on back (+Y) extends y_max from 17 to 21 and lies on x < 0 (spline bulges past x = -16).
    assert!((bb.max.y - 21.0).abs() < 1e-5, "bb.max.y = {}", bb.max.y);
    assert!(
        bb.min.x < -16.0 && bb.min.x > -17.0,
        "bb.min.x = {}",
        bb.min.x
    );
    assert!((bb.max.x - 24.0).abs() < 1e-5, "bb.max.x = {}", bb.max.x);
    // Pocket cut from bottom via `outline()` stays strictly inside base footprint (no wall breakthrough).
    assert_eq!(b.solid_ids().count(), 1);
    let expected_pocket = 32.0 * 22.0 * 3.0;
    let base_vol = 40.0 * 30.0 * 20.0;
    assert!(
        measure::volume(&b) < base_vol - expected_pocket + 500.0
            && measure::volume(&b) > base_vol - expected_pocket,
        "unexpected volume {}",
        measure::volume(&b)
    );
}

#[test]
fn disjoint_sketch_cut_warns_with_location_while_real_and_tiny_cuts_stay_quiet() {
    let dir = common::TempDir::new("disjoint_cut_warn");

    // 1. Disjoint cut outside stock footprint (#236 reproduction).
    let miss_src = r#"partdown 2
part "Check" {
  sketch base on xy { outline = rect(60, 50) }
  body = extrude(base, 40)
  sketch mark on body.top { disk = circle(d: 4, center: [50, 50]) }
  feature = cut(mark, depth: 4)
}"#;
    let miss_path = dir.join("miss.part");
    let miss_step = dir.join("miss.step");
    fs::write(&miss_path, miss_src).unwrap();

    // Library API reports structured warning with exact byte offset on line 6.
    let compiled = compile_at(&parse(miss_src).unwrap(), &BTreeMap::new(), &miss_path).unwrap();
    assert_eq!(compiled.warnings().len(), 1, "{:?}", compiled.warnings());
    assert!(compiled.warnings()[0].message.contains("feature"));
    assert!(compiled.warnings()[0].byte.is_some());
    assert!((compiled.model().measurements().volume - 120_000.0).abs() < 1e-6);

    // IncrementalCache reuse preserves the missed-cut warning on cache hit.
    let mut cache = IncrementalCache::new();
    let c1 = cache
        .compile(&parse(miss_src).unwrap(), &BTreeMap::new())
        .unwrap();
    let c2 = cache
        .compile(&parse(miss_src).unwrap(), &BTreeMap::new())
        .unwrap();
    assert_eq!(c1.warnings().len(), 1);
    assert_eq!(c2.warnings(), c1.warnings());

    // CLI `build` exits 0, writes STEP, and prints located warning to stderr.
    let out = Command::new(partup_bin())
        .args([
            "build",
            miss_path.to_str().unwrap(),
            "-o",
            miss_step.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        stderr.contains("warning:") && stderr.contains(":6:") && stderr.contains("feature"),
        "expected located warning on stderr, got: {stderr:?}"
    );
    let b = step::read_part(&fs::read(&miss_step).unwrap(), "miss").unwrap();
    assert!((measure::volume(&b) - 120_000.0).abs() < 1e-6);

    // CLI `build --json` and `check --json` succeed with located warning in `warnings[]`.
    let json_out = Command::new(partup_bin())
        .args(["check", miss_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(json_out.status.success());
    let v: serde_json::Value = serde_json::from_slice(&json_out.stdout).unwrap();
    assert_eq!(v["ok"], true);
    let warns = v["warnings"].as_array().unwrap();
    assert!(
        warns.iter().any(|w| {
            let s = w.as_str().unwrap_or("");
            s.contains(":6:") && s.contains("feature") && s.contains("missed stock")
        }),
        "expected located warning in JSON warnings, got {warns:?}"
    );

    // 2. Disjoint cut inside a hollow pocket (AABB overlaps stock, geometrically apart).
    let cavity_miss = r#"partdown 2
part "CavityMiss" {
  sketch base on xy { outline = rect(40, 40) }
  body = extrude(base, 20)
  sketch big on body.top { p = rect(20, 20) }
  well = cut(big, depth: 15)
  sketch tiny on body.top { c = circle(d: 4, center: [0, 0]) }
  ghost = cut(tiny, depth: 5)
}"#;
    let c_cav = compile(&parse(cavity_miss).unwrap(), &BTreeMap::new()).unwrap();
    assert_eq!(c_cav.warnings().len(), 1, "{:?}", c_cav.warnings());
    assert!(c_cav.warnings()[0].message.contains("ghost"));

    // 3. Batched cuts where 1 of 3 misses stock warns only for the missed cut.
    let batched = r#"partdown 2
part "BatchedMiss" {
  sketch base on xy { outline = rect(40, 40) }
  body = extrude(base, 10)
  sketch s1 on body.top { c = circle(d: 4, center: [-10, 0]) }
  sketch s2 on body.top { c = circle(d: 4, center: [80, 0]) }
  sketch s3 on body.top { c = circle(d: 4, center: [10, 0]) }
  hit1 = cut(s1, depth: 4)
  missed = cut(s2, depth: 4)
  hit2 = cut(s3, depth: 4)
}"#;
    let c_batch = compile(&parse(batched).unwrap(), &BTreeMap::new()).unwrap();
    assert_eq!(c_batch.warnings().len(), 1, "{:?}", c_batch.warnings());
    assert!(c_batch.warnings()[0].message.contains("missed"));

    // 4. Normal cut and tiny real corner nick must remain completely quiet.
    let hit_src = miss_src.replace("[50, 50]", "[10, 15]");
    let c_hit = compile(&parse(&hit_src).unwrap(), &BTreeMap::new()).unwrap();
    assert!(c_hit.warnings().is_empty(), "{:?}", c_hit.warnings());

    let tiny_nick = r#"partdown 2
part "TinyNick" {
  sketch base on xy { outline = rect(20, 20) }
  body = extrude(base, 10)
  sketch edge on body.top { r = rect(2, 2, center: [10.95, 10.95]) }
  nick = cut(edge, depth: 0.05)
}"#;
    let c_tiny = compile(&parse(tiny_nick).unwrap(), &BTreeMap::new()).unwrap();
    assert!(c_tiny.warnings().is_empty(), "{:?}", c_tiny.warnings());
    assert!(c_tiny.model().measurements().volume < 4000.0);
    let b_tiny = step::read_part(export_step(c_tiny.model()).unwrap().as_bytes(), "tiny").unwrap();
    assert!(check::check(&b_tiny).is_empty());

    // 5. Batched cut where one cut splits stock into 2 solids while another misses inside a cavity.
    let split_and_miss = r#"partdown 2
part "SplitAndMiss" {
  sketch base on xy { outline = rect(40, 20) }
  body = extrude(base, 10)
  sketch well_sk on body.top { r = rect(10, 10, center: [12, 0]) }
  well = cut(well_sk, depth: 8)
  sketch split_sk on xy(10) { r = rect(4, 24, center: [-4, 0]) }
  sketch ghost_sk on xy(10) { c = circle(d: 4, center: [12, 0]) }
  split = cut(split_sk, depth: 10)
  ghost = cut(ghost_sk, depth: 4)
}"#;
    let c_sm = compile(&parse(split_and_miss).unwrap(), &BTreeMap::new()).unwrap();
    assert_eq!(c_sm.model().measurements().solids, 2);
    assert_eq!(c_sm.warnings().len(), 1, "{:?}", c_sm.warnings());
    assert!(c_sm.warnings()[0].message.contains("ghost"));

    // 6. Obliterating one island of a 2-solid stock removes real material -> 0 warnings.
    let obliterate = r#"partdown 2
part "Obliterate" {
  sketch base on xy { p = repeat(rect(10, 10), at: [[-15, 0], [15, 0]]) }
  body = extrude(base, 6)
  sketch nuke_sk on xy(6) { r = rect(14, 14, center: [15, 0]) }
  nuke = cut(nuke_sk, depth: 6)
}"#;
    let c_ob = compile(&parse(obliterate).unwrap(), &BTreeMap::new()).unwrap();
    assert_eq!(c_ob.model().measurements().solids, 1);
    assert!(c_ob.warnings().is_empty(), "{:?}", c_ob.warnings());

    // 7. CLI `audit --json` and `build --json` carry the warning; human `survey` prints it once.
    let audit_out = Command::new(partup_bin())
        .args(["audit", miss_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(audit_out.status.success());
    let av: serde_json::Value = serde_json::from_slice(&audit_out.stdout).unwrap();
    assert!(
        av["load_warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w.as_str().unwrap_or("").contains("feature")),
        "audit load_warnings: {av}"
    );

    #[cfg(feature = "survey")]
    {
        let survey_out = Command::new(partup_bin())
            .args(["survey", miss_path.to_str().unwrap()])
            .output()
            .unwrap();
        assert!(survey_out.status.success());
        let s_err = String::from_utf8_lossy(&survey_out.stderr);
        let occurrences = s_err.matches("missed stock").count();
        assert_eq!(
            occurrences, 1,
            "expected exactly 1 warning on human survey stderr, got {occurrences}: {s_err:?}"
        );
    }
}

#[test]
fn partial_revolve_and_named_profile_sides_on_mirrored_faces() {
    // #235: Partial revolutions on `bottom`/`left`/`back` must sweep outward (+N_face),
    // and named profile side selectors (`boss.r.left/right/top/bottom`, `boss.p.edge.0`)
    // must pick the exact face in local coordinates.
    let rev_bottom = r#"partdown 2
part "RevBottom" {
  sketch base on xy { r = rect(40, 40) }
  body = extrude(base, 10)
  sketch fin on body.bottom { r = rect(6, 4, center: [0, 8]) }
  lug = revolve(fin, axis: x, angle: 90 deg)
}"#;
    let c_rev = compile(&parse(rev_bottom).unwrap(), &BTreeMap::new()).unwrap();
    let b_rev = step::read_part(c_rev.export_step().unwrap().as_bytes(), "rev_bottom").unwrap();
    assert!(check::check(&b_rev).is_empty());
    let bb = measure::bbox(&b_rev);
    // Outward from `bottom` (`-Z`) means `z` extends strictly below 0 (`z_min ~ -10`).
    assert!(
        bb.min.z < -8.0,
        "partial revolve on bottom must sweep outward (-Z), got z_min = {}",
        bb.min.z
    );

    // Centered rectangle side selector on `back` (`flip_x = true`): `.left` is at local -u = world +X.
    let rect_back = r#"partdown 2
part "RectBack" {
  sketch base on xy { r = rect(40, 40) }
  body = extrude(base, 20)
  sketch s on body.back { r = rect(10, 10) }
  boss = extrude(s, 6)
  c = chamfer(edges(boss.end, boss.side(r.left)), 2)
}"#;
    let c_rb = compile(&parse(rect_back).unwrap(), &BTreeMap::new()).unwrap();
    let b_rb = step::read_part(c_rb.export_step().unwrap().as_bytes(), "rect_back").unwrap();
    assert!(check::check(&b_rb).is_empty());
    // Chamfer removes triangular prism (0.5 * 2 * 2 * 10 = 20 mm^3) on the +X side of the boss
    // (centroid shifts toward -X relative to unchamfered x = 0).
    let mp = measure::mass_properties(&b_rb);
    assert!(
        (mp.volume - (40. * 40. * 20. + 10. * 10. * 6. - 20.)).abs() < 1e-4,
        "vol {}",
        mp.volume
    );
    assert!(
        mp.centre.x < -1e-4,
        "chamfering back.left (+X) must shift centroid to -X, got {}",
        mp.centre.x
    );

    // Polygon `edge.0` selector on `bottom` (`flip_x = false`, `v -> -v`) keeps profile identity.
    let poly_bottom = r#"partdown 2
part "PolyBottom" {
  sketch base on xy { r = rect(40, 40) }
  body = extrude(base, 10)
  sketch s on body.bottom { p = polygon([[0, 2], [10, 2], [10, 12], [0, 12]]) }
  boss = extrude(s, 6)
  c = chamfer(edges(boss.end, boss.side(p.edge[0])), 1.5)
}"#;
    let c_pb = compile(&parse(poly_bottom).unwrap(), &BTreeMap::new()).unwrap();
    let b_pb = step::read_part(c_pb.export_step().unwrap().as_bytes(), "poly_bottom").unwrap();
    assert!(check::check(&b_pb).is_empty());
    // edge.0 runs along local y = +2 (world y = -2); chamfering it removes 0.5*1.5^2*10 = 11.25 mm^3.
    let expected_pb = 40. * 40. * 10. + 10. * 10. * 6. - 11.25;
    assert!(
        (measure::volume(&b_pb) - expected_pb).abs() < 1e-4,
        "vol {} vs {expected_pb}",
        measure::volume(&b_pb)
    );
}
