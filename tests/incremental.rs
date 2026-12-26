mod common;

use partup::{AuditOptions, Compiled, IncrementalCache, compile, compile_at, parse};
use springrep::{check, measure, step};
use std::collections::BTreeMap;

fn assert_equivalent_to_fresh(inc: &Compiled, fresh: &Compiled) {
    let mi = inc.model().measurements();
    let mf = fresh.model().measurements();
    assert_eq!(mi.solids, mf.solids);
    assert!(
        (mi.volume - mf.volume).abs() < 1e-9,
        "{} vs {}",
        mi.volume,
        mf.volume
    );
    for k in 0..3 {
        assert!((mi.dimensions[k] - mf.dimensions[k]).abs() < 1e-9);
        assert!((mi.bbox_min[k] - mf.bbox_min[k]).abs() < 1e-9);
        assert!((mi.bbox_max[k] - mf.bbox_max[k]).abs() < 1e-9);
        assert!((mi.centroid[k] - mf.centroid[k]).abs() < 1e-9);
    }
    assert_eq!(
        inc.model().topology.face_count,
        fresh.model().topology.face_count
    );
    assert_eq!(inc.model().topology.faces, fresh.model().topology.faces);
    assert_eq!(inc.model().checks, fresh.model().checks);

    let step_i = inc.export_step().unwrap();
    let step_f = fresh.export_step().unwrap();
    let ri = step::read(step_i.as_bytes(), "inc").unwrap();
    let rf = step::read(step_f.as_bytes(), "fresh").unwrap();
    assert!(ri.rejected.is_empty());
    assert!(rf.rejected.is_empty());
    assert!(check::check(&ri.brep).is_empty());
    assert_eq!(ri.brep.solid_ids().count(), rf.brep.solid_ids().count());
    assert_eq!(ri.brep.face_count(), rf.brep.face_count());
    assert!((measure::volume(&ri.brep) - measure::volume(&rf.brep)).abs() < 1e-7);
    assert!((measure::area(&ri.brep) - measure::area(&rf.brep)).abs() < 1e-7);

    let ai = inc.audit(&AuditOptions::default());
    let af = fresh.audit(&AuditOptions::default());
    assert_eq!(ai.passed, af.passed);
    assert_eq!(ai.warnings.len(), af.warnings.len());
}

fn fixture_source(w: f64, fillet_r: f64) -> String {
    format!(
        r#"partdown 2
part "IncrementalMount" {{
  param width: length = {w}
  sketch base on xy {{ p = rect(width, 32, corner: 4) }}
  stock = extrude(base, 12)
  pocket = cut(import: "pocket.part")
  sketch shelf on stock.top {{ q = rect(width - 14, 16) }}
  recess = cut(shelf, depth: 3)
  bores = hole(recess.floor, at: [[-10, 0], [10, 0]], d: 4)
  rim = fillet(edges(stock.top, stock.sides), {fillet_r})
  check size.x <= 80
}}"#
    )
}

fn pocket_source(pw: f64) -> String {
    format!(
        r#"partdown 2
part "PocketTool" {{
  sketch s on xy(8) {{ p = rect({pw}, 10) }}
  body = extrude(s, 6)
}}"#
    )
}

#[test]
fn incremental_workflow_reuses_prefixes_and_matches_fresh_across_all_edits() {
    let dir = common::TempDir::new("incremental_156");
    dir.write("pocket.part", pocket_source(14.0));
    let main_path = dir.write("mount.part", fixture_source(48.0, 0.8));

    let mut cache = IncrementalCache::new();
    let empty = BTreeMap::new();

    // 1. Cold build: 5 geometry steps (stock, pocket, recess, bores, rim).
    let src_v1 = fixture_source(48.0, 0.8);
    let p1 = parse(&src_v1).unwrap();
    let inc1 = cache.compile_at(&p1, &empty, &main_path).unwrap();
    let fresh1 = compile_at(&p1, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc1, &fresh1);
    let s1 = cache.last_stats().clone();
    assert_eq!(s1.total_steps, 5);
    assert_eq!(s1.executed_steps, 5);
    assert!(!s1.fallback_fresh);
    assert!(cache.entries() >= 5);
    assert!(cache.retained_bytes() > 0);

    // 2. Edit only the finish (`fillet` radius 0.8 -> 1.4): reuses 4 prefix steps, runs only 1!
    let src_v2 = fixture_source(48.0, 1.4);
    let p2 = parse(&src_v2).unwrap();
    let inc2 = cache.compile_at(&p2, &empty, &main_path).unwrap();
    let fresh2 = compile_at(&p2, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc2, &fresh2);
    let s2 = cache.last_stats().clone();
    assert_eq!(s2.total_steps, 5);
    assert_eq!(s2.reused_steps, 4);
    assert_eq!(s2.executed_steps, 1);
    assert!(s2.support_cache_hits >= 1);

    // 3. Revert edit back to 0.8: reuses all 5 steps (0 geometry ops executed!).
    let inc3 = cache.compile_at(&p1, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc3, &fresh1);
    let s3 = cache.last_stats().clone();
    assert_eq!(s3.total_steps, 5);
    assert_eq!(s3.reused_steps, 5);
    assert_eq!(s3.executed_steps, 0);

    // 4. Change stock dimensions via parameter override: invalidates stock and rebuilds all 5.
    let wide = BTreeMap::from([("width".into(), 56.0)]);
    let inc4 = cache.compile_at(&p1, &wide, &main_path).unwrap();
    let fresh4 = compile_at(&p1, &wide, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc4, &fresh4);
    let s4 = cache.last_stats().clone();
    assert_eq!(s4.total_steps, 5);
    assert_eq!(s4.reused_steps, 0);
    assert_eq!(s4.executed_steps, 5);

    // 5. Change imported sibling (`pocket.part`) on disk: reuses stock (step 0), rebuilds steps 1..5.
    dir.write("pocket.part", pocket_source(18.0));
    let inc5 = cache.compile_at(&p1, &empty, &main_path).unwrap();
    let fresh5 = compile_at(&p1, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc5, &fresh5);
    let s5 = cache.last_stats().clone();
    assert_eq!(s5.total_steps, 5);
    assert_eq!(
        s5.reused_steps, 1,
        "expected stock prefix reuse only: {s5:?}"
    );
    assert_eq!(s5.executed_steps, 4);

    // 6. Failed edit (impossible fillet radius 50) followed by recovery:
    //    exact diagnostic & line/column match fresh build, and recovery reuses prefix.
    let src_bad = fixture_source(48.0, 50.0);
    let p_bad = parse(&src_bad).unwrap();
    let err_inc = cache
        .compile_at(&p_bad, &empty, &main_path)
        .unwrap_err()
        .resolve_byte(&src_bad);
    let err_fresh = compile_at(&p_bad, &empty, &main_path)
        .unwrap_err()
        .resolve_byte(&src_bad);
    assert_eq!(err_inc.kind(), err_fresh.kind());
    assert_eq!(err_inc.message(), err_fresh.message());
    assert_eq!(err_inc.line(), err_fresh.line());
    assert_eq!(err_inc.column(), err_fresh.column());
    assert!(err_inc.line().is_some());
    assert_eq!(cache.last_stats().executed_steps, 1);

    // Recovering to a new valid radius (1.1) reuses all 4 prefix steps!
    let src_rec = fixture_source(48.0, 1.1);
    let p_rec = parse(&src_rec).unwrap();
    let inc_rec = cache.compile_at(&p_rec, &empty, &main_path).unwrap();
    let fresh_rec = compile_at(&p_rec, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc_rec, &fresh_rec);
    assert_eq!(cache.last_stats().reused_steps, 4);
    assert_eq!(cache.last_stats().executed_steps, 1);
}

#[test]
fn incremental_cache_tracks_version_named_operands_and_bounds() {
    let mut cache = IncrementalCache::new();
    let empty = BTreeMap::new();

    // 1. Language version change invalidates cached prefix.
    let v2 = parse(
        r#"partdown 2 part "Ver" {
            sketch s on xy { p = rect(20, 12) }
            b = extrude(s, 8)
        }"#,
    )
    .unwrap();
    let v3 = parse(
        r#"partdown 3 part "Ver" {
            sketch s on xy { p = rect(20, 12) }
            b = extrude(s, 8)
        }"#,
    )
    .unwrap();
    let _ = cache.compile(&v2, &empty).unwrap();
    assert_eq!(cache.last_stats().executed_steps, 1);
    let _ = cache.compile(&v3, &empty).unwrap();
    assert_eq!(
        cache.last_stats().reused_steps,
        0,
        "language version change must not reuse v2 checkpoint"
    );

    // 2. Adding a downstream `spin` referencing an earlier feature whose `named` operand
    //    was not retained during an earlier compile rebuilds cleanly and matches fresh build.
    let base_src = r#"partdown 2 part "NamedCheck" {
        sketch s on xy { p = rect(30, 30) }
        plate = extrude(s, 6)
        sketch b on plate.top { d = circle(r: 2, center: [8, 0]) }
        hole1 = cut(b, depth: 6)
    }"#;
    let spun_src = r#"partdown 2 part "NamedCheck" {
        sketch s on xy { p = rect(30, 30) }
        plate = extrude(s, 6)
        sketch b on plate.top { d = circle(r: 2, center: [8, 0]) }
        hole1 = cut(b, depth: 6)
        ring = spin(hole1, count: 4, about: z)
    }"#;
    let p_base = parse(base_src).unwrap();
    let p_spun = parse(spun_src).unwrap();
    let _ = cache.compile(&p_base, &empty).unwrap();
    let inc_spun = cache.compile(&p_spun, &empty).unwrap();
    let fresh_spun = compile(&p_spun, &empty).unwrap();
    assert_equivalent_to_fresh(&inc_spun, &fresh_spun);

    // 3. Sculpt falls back cleanly to fresh build.
    let sculpt_src = parse(
        r#"partdown 2 part "Sculpt" {
            blob = sculpt([slab(rect(10, 6), 2, on: xy, round: 0), limb([[-2, 0, -2], [-2, 0, 2]], d: [2, 2])], blend: 0, detail: 0.4)
        }"#,
    )
    .unwrap();
    let inc_sc = cache.compile(&sculpt_src, &empty).unwrap();
    let fresh_sc = compile(&sculpt_src, &empty).unwrap();
    assert!(cache.last_stats().fallback_fresh);
    assert!(
        (inc_sc.model().measurements().volume - fresh_sc.model().measurements().volume).abs()
            < 1e-6
    );

    // 4. Bounded entry-count and byte-budget LRU eviction stays strictly within limits.
    let mut tiny = IncrementalCache::with_limits(2, 64 * 1024 * 1024);
    for h in [6.0, 8.0, 10.0, 12.0] {
        let p = parse(&format!(
            r#"partdown 2 part "Tiny" {{
                sketch s on xy {{ p = rect(20, 12) }}
                b = extrude(s, {h})
                f = fillet(edges(b.top, b.sides), 0.5)
            }}"#
        ))
        .unwrap();
        let _ = tiny.compile(&p, &empty).unwrap();
        assert!(tiny.entries() <= 2);
    }

    let mut zero_budget = IncrementalCache::with_limits(8, 128);
    let _ = zero_budget.compile(&v2, &empty).unwrap();
    assert_eq!(zero_budget.entries(), 0);
    assert_eq!(zero_budget.retained_bytes(), 0);

    // 5. Feature rename and placement change invalidate affected steps cleanly.
    let renamed = parse(
        r#"partdown 2 part "Ver" {
            sketch s on xy { p = rect(20, 12) }
            body = extrude(s, 8)
        }"#,
    )
    .unwrap();
    let _ = cache.compile(&renamed, &empty).unwrap();
    assert_eq!(cache.last_stats().reused_steps, 0);

    let placed_a = parse(
        r#"partdown 2 part "Placed" {
            sketch s on place(origin: [0, 0, 0], z: [0, 0, 1]) { p = rect(20, 12) }
            b = extrude(s, 8)
        }"#,
    )
    .unwrap();
    let placed_b = parse(
        r#"partdown 2 part "Placed" {
            sketch s on place(origin: [0, 0, 2], z: [0, 0, 1]) { p = rect(20, 12) }
            b = extrude(s, 8)
        }"#,
    )
    .unwrap();
    let _ = cache.compile(&placed_a, &empty).unwrap();
    let inc_pb = cache.compile(&placed_b, &empty).unwrap();
    let fresh_pb = compile(&placed_b, &empty).unwrap();
    assert_eq!(cache.last_stats().reused_steps, 0);
    assert_equivalent_to_fresh(&inc_pb, &fresh_pb);

    // 6. `compile_report` through cache preserves all failing & passing design checks.
    let checked_part = parse(
        r#"partdown 2 part "Checked" {
            sketch s on xy { p = rect(20, 12) }
            b = extrude(s, 8)
            check size.x <= 30
            check size.y <= 10
        }"#,
    )
    .unwrap();
    let inc_rep = cache.compile_report(&checked_part, &empty).unwrap();
    let fresh_rep = partup::compile_report(&checked_part, &empty).unwrap();
    assert_eq!(inc_rep.model().checks, fresh_rep.model().checks);
    assert_eq!(inc_rep.model().checks.len(), 2);
    assert!(inc_rep.model().checks[0].passed);
    assert!(!inc_rep.model().checks[1].passed);
}

#[test]
fn cut_tool_feature_kinds_survive_alternating_pattern_inputs() {
    let dir = common::TempDir::new("incremental_cut_tool_kinds");
    dir.write(
        "notch.part",
        r#"partdown 2
part "Notch" {
  sketch s on xy { p = rect(6, 6, center: [10, 0]) }
  body = extrude(s, 10)
}"#,
    );
    let pat_cut_src = r#"partdown 2
part "Plate" {
  sketch s on xy { p = rect(36, 36) }
  stock = extrude(s, 8)
  c = cut(import: "notch.part")
  ring = spin(c, count: 4, about: z)
}"#;
    let pat_stock_src = r#"partdown 2
part "Plate" {
  sketch s on xy { p = rect(36, 36) }
  stock = extrude(s, 8)
  c = cut(import: "notch.part")
  dup = repeat(stock, count: 2, by: [40, 0, 0])
}"#;
    let main_path = dir.write("plate.part", pat_cut_src);
    let empty = BTreeMap::new();
    let mut cache = IncrementalCache::new();

    let p_cut = parse(pat_cut_src).unwrap();
    let p_stock = parse(pat_stock_src).unwrap();

    // 1. Build with spin(c): caches prefix with named={"c"}, feature_kinds={"c": Cut}.
    let inc1 = cache.compile_at(&p_cut, &empty, &main_path).unwrap();
    let fresh_cut = compile_at(&p_cut, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc1, &fresh_cut);

    // 2. Switch trailing op to repeat(stock): rebuilds prefix with needed={"stock"} and
    //    updates entry in place; must NOT wipe feature_kinds["c"] = Cut.
    let inc2 = cache.compile_at(&p_stock, &empty, &main_path).unwrap();
    let fresh_stock = compile_at(&p_stock, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc2, &fresh_stock);

    // 3. Revert to spin(c): reuses prefix and must still subtract (Cut), never add!
    let inc3 = cache.compile_at(&p_cut, &empty, &main_path).unwrap();
    assert_equivalent_to_fresh(&inc3, &fresh_cut);
}

#[test]
fn failed_multi_step_builds_do_not_overcount_reused_steps() {
    let empty = BTreeMap::new();
    let mut cache = IncrementalCache::new();

    // Cold 4-step part failing at step 1 (hole misses stock): 0 steps reused from prior builds.
    let fail_early = parse(
        r#"partdown 2
part "FailEarly" {
  sketch s on xy { p = rect(20, 20) }
  stock = extrude(s, 8)
  miss = hole(stock.top, at: [[50, 0]], d: 4)
  f1 = fillet(edges(stock.top, stock.sides), 0.5)
  f2 = chamfer(edges(stock.bottom, stock.sides), 0.5)
}"#,
    )
    .unwrap();
    assert!(cache.compile(&fail_early, &empty).is_err());
    let stats = cache.last_stats().clone();
    assert_eq!(
        stats.reused_steps, 0,
        "cold failure must not count unexecuted tail as reused: {stats:?}"
    );
    assert_eq!(stats.executed_steps, 2);

    // Warm cache now holds `stock` (step 0). Re-running the same failing part reuses ONLY step 0 (1 step),
    // executes step 1 (which fails), and must NOT count unexecuted steps 2 and 3 as reused.
    assert!(cache.compile(&fail_early, &empty).is_err());
    let stats2 = cache.last_stats().clone();
    assert_eq!(
        stats2.reused_steps, 1,
        "warm failure must report only genuinely reused prefix: {stats2:?}"
    );
    assert_eq!(stats2.executed_steps, 1);
}

#[test]
#[ignore = "manual release-mode benchmark for issue #156"]
fn benchmark_incremental_scenarios() {
    use std::time::Instant;

    let dir = common::TempDir::new("incremental_bench_156");
    dir.write("pocket.part", pocket_source(14.0));
    let main_path = dir.write("mount.part", fixture_source(48.0, 0.8));
    let empty = BTreeMap::new();
    let iters = 15usize;

    let p_v1 = parse(&fixture_source(48.0, 0.8)).unwrap();
    let p_v2 = parse(&fixture_source(48.0, 1.4)).unwrap();
    let wide = BTreeMap::from([("width".into(), 56.0)]);

    // Fresh baseline timing.
    let t0 = Instant::now();
    for _ in 0..iters {
        let _ = compile_at(&p_v1, &empty, &main_path).unwrap();
    }
    let fresh_ms = t0.elapsed().as_secs_f64() * 1000.0 / iters as f64;

    // 1. Cold incremental build.
    let mut cache = IncrementalCache::new();
    let t0 = Instant::now();
    let _ = cache.compile_at(&p_v1, &empty, &main_path).unwrap();
    let cold_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let cold_stats = cache.last_stats().clone();

    // 2. Edit only finish (oscillate across fresh radii so each edit runs the finish step).
    let t0 = Instant::now();
    let mut finish_stats = None;
    for i in 0..iters {
        let r = 0.6 + 0.05 * (i as f64);
        let p = parse(&fixture_source(48.0, r)).unwrap();
        let _ = cache.compile_at(&p, &empty, &main_path).unwrap();
        finish_stats = Some(cache.last_stats().clone());
    }
    let finish_ms = t0.elapsed().as_secs_f64() * 1000.0 / iters as f64;
    let finish_stats = finish_stats.unwrap();

    // 3. Revert to v1 (full cache hit, 0 geometry ops).
    let _ = cache.compile_at(&p_v2, &empty, &main_path).unwrap();
    let t0 = Instant::now();
    for _ in 0..iters {
        let _ = cache.compile_at(&p_v1, &empty, &main_path).unwrap();
    }
    let revert_ms = t0.elapsed().as_secs_f64() * 1000.0 / iters as f64;
    let revert_stats = cache.last_stats().clone();

    // 4. Stock dimension change (full rebuild).
    let t0 = Instant::now();
    let _ = cache.compile_at(&p_v1, &wide, &main_path).unwrap();
    let stock_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let stock_stats = cache.last_stats().clone();

    // 5. Imported sibling change (reuses stock, rebuilds sibling cut + bores + finish).
    dir.write("pocket.part", pocket_source(18.0));
    let t0 = Instant::now();
    let _ = cache.compile_at(&p_v1, &empty, &main_path).unwrap();
    let sibling_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let sibling_stats = cache.last_stats().clone();

    println!(
        "=== Issue #156 Release Measurement (5-step mount with sibling cut, recess, bores, fillet) ==="
    );
    println!("Fresh build avg ({iters}x):       {fresh_ms:.2} ms (5 ops + support prefix rebuild)");
    println!(
        "Cold incremental build:          {cold_ms:.2} ms | ops={}/{} reused={} entries={} bytes={}",
        cold_stats.executed_steps,
        cold_stats.total_steps,
        cold_stats.reused_steps,
        cold_stats.cache_entries,
        cold_stats.retained_bytes
    );
    println!(
        "Edit finish only avg ({iters}x):  {finish_ms:.2} ms | ops={}/{} reused={} support_hits={} bytes={}",
        finish_stats.executed_steps,
        finish_stats.total_steps,
        finish_stats.reused_steps,
        finish_stats.support_cache_hits,
        finish_stats.retained_bytes
    );
    println!(
        "Revert edit avg ({iters}x):       {revert_ms:.2} ms | ops={}/{} reused={} support_hits={} bytes={}",
        revert_stats.executed_steps,
        revert_stats.total_steps,
        revert_stats.reused_steps,
        revert_stats.support_cache_hits,
        revert_stats.retained_bytes
    );
    println!(
        "Stock dimension edit:            {stock_ms:.2} ms | ops={}/{} reused={} bytes={}",
        stock_stats.executed_steps,
        stock_stats.total_steps,
        stock_stats.reused_steps,
        stock_stats.retained_bytes
    );
    println!(
        "Imported sibling edit:           {sibling_ms:.2} ms | ops={}/{} reused={} bytes={}",
        sibling_stats.executed_steps,
        sibling_stats.total_steps,
        sibling_stats.reused_steps,
        sibling_stats.retained_bytes
    );
}
