//! Clean-room integration tests verifying that untouched faces, 3D edge curves,
//! 2D trimming `PCURVE`s, and vertices of imported STEP files are preserved
//! verbatim across zero-edit re-saves and selective feature edits, while forced
//! edge refits emit named distance warnings and explicit `partup heal` still
//! tightens loose boundaries on request.

use partup::{
    CompileOptions, ComponentCache, HealOptions, IncrementalCache, compile_assembly, compile_at,
    heal_step, integrate_assembly, load_step, parse,
};
use springrep::{
    geom::{Curve, NurbsSurface},
    math::{Frame, Vec3},
    sew::{Piece, Span, sew},
    step,
    topo::PCurve,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

fn temp_test_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "partup_untouched_edges_{tag}_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// Build an external STEP solid (`20 x 20 x 10 mm`) via public `springrep::sew` + Part 21
/// text construction with:
/// - a bilinear NURBS top face (`z = 10`) and bilinear NURBS front face (`y = 0`),
/// - a loose vertex at `(-0.022, 0.014, 10.018)` (`~0.032 mm` off `(0, 0, 10)`),
/// - a quadratic 3D `B_SPLINE_CURVE` front-top edge bowing `~0.018 mm` off both NURBS surfaces,
/// - explicit 2D quadratic `B_SPLINE_CURVE_WITH_KNOTS` trimming `PCURVE`s on both NURBS faces,
/// - under either a `1.E-7` (unstated) or `0.045` global STEP uncertainty header.
fn make_loose_freeform_step(tight_header_uncertainty: bool) -> (String, Vec3, [Vec3; 3]) {
    let top_surf = NurbsSurface::new(
        (1, 1),
        (vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]),
        (2, 2),
        vec![
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(0.0, 20.0, 10.0),
            Vec3::new(20.0, 0.0, 10.0),
            Vec3::new(20.0, 20.0, 10.0),
        ],
        None,
    )
    .unwrap();
    // Choose control net order so `S_u x S_v = (+X) x (-Z) = +Y` or `(-Z) x (+X)` — `sew` orients
    // closed shell faces outward automatically.
    let front_surf = NurbsSurface::new(
        (1, 1),
        (vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]),
        (2, 2),
        vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(20.0, 0.0, 0.0),
            Vec3::new(20.0, 0.0, 10.0),
        ],
        None,
    )
    .unwrap();

    let p000 = Vec3::new(0.0, 0.0, 0.0);
    let p100 = Vec3::new(20.0, 0.0, 0.0);
    let p110 = Vec3::new(20.0, 20.0, 0.0);
    let p010 = Vec3::new(0.0, 20.0, 0.0);
    let p001 = Vec3::new(0.0, 0.0, 10.0);
    let p101 = Vec3::new(20.0, 0.0, 10.0);
    let p111 = Vec3::new(20.0, 20.0, 10.0);
    let p011 = Vec3::new(0.0, 20.0, 10.0);

    let quad = |a, b, c, d, name| {
        Piece::planar(
            vec![vec![
                Span::line(a, b).unwrap(),
                Span::line(b, c).unwrap(),
                Span::line(c, d).unwrap(),
                Span::line(d, a).unwrap(),
            ]],
            name,
        )
        .unwrap()
    };
    let pieces = vec![
        Piece::whole(top_surf, "top").unwrap(),
        Piece::whole(front_surf, "front").unwrap(),
        quad(p000, p010, p110, p100, "bot"),
        quad(p100, p110, p111, p101, "right"),
        quad(p110, p010, p011, p111, "back"),
        quad(p010, p000, p001, p011, "left"),
    ];
    let exact_brep = sew(&pieces, 1e-6, "stock").unwrap();
    let step_text = step::write(&exact_brep, "loose_stock")
        .unwrap()
        .replace("'springrep'", "'external-cad-exporter'");

    // Parse simple Part 21 entities so we can nudge vertex `(0, 0, 10)` and swap the front-top
    // `(0, 0, 10) <-> (20, 0, 10)` 3D curve and 2D PCURVEs for loose quadratic B-splines.
    let mut points_3d: BTreeMap<u64, Vec3> = BTreeMap::new();
    let mut vpoints: BTreeMap<u64, u64> = BTreeMap::new();
    let mut bspline_surfs: Vec<(u64, bool)> = Vec::new(); // (surf_id, is_top)
    let mut pcurve_map: BTreeMap<u64, (u64, u64)> = BTreeMap::new(); // pc_id -> (surf_id, def_rep_id)
    let mut max_id = 0u64;

    for line in step_text.lines() {
        let Some(rest) = line.strip_prefix('#') else {
            continue;
        };
        let Some((id_s, rhs)) = rest.split_once('=') else {
            continue;
        };
        let Ok(id) = id_s.trim().parse::<u64>() else {
            continue;
        };
        max_id = max_id.max(id);
        if let Some(cp_body) = rhs.strip_prefix("CARTESIAN_POINT('',(")
            && let Some((coords, _)) = cp_body.split_once("))")
        {
            let nums: Vec<f64> = coords
                .split(',')
                .filter_map(|s| s.trim().parse::<f64>().ok())
                .collect();
            if nums.len() == 3 {
                points_3d.insert(id, Vec3::new(nums[0], nums[1], nums[2]));
            }
        } else if let Some(vp_body) = rhs.strip_prefix("VERTEX_POINT('',#")
            && let Some((pid_s, _)) = vp_body.split_once(')')
            && let Ok(pid) = pid_s.trim().parse::<u64>()
        {
            vpoints.insert(id, pid);
        } else if let Some(pc_body) = rhs.strip_prefix("PCURVE('',#")
            && let Some((sid_s, tail)) = pc_body.split_once(",#")
            && let Some((dr_s, _)) = tail.split_once(')')
            && let (Ok(sid), Ok(dr_id)) = (sid_s.trim().parse::<u64>(), dr_s.trim().parse::<u64>())
        {
            pcurve_map.insert(id, (sid, dr_id));
        }
    }

    for line in step_text.lines() {
        let Some(rest) = line.strip_prefix('#') else {
            continue;
        };
        let Some((id_s, rhs)) = rest.split_once('=') else {
            continue;
        };
        let Ok(id) = id_s.trim().parse::<u64>() else {
            continue;
        };
        if rhs.contains("B_SPLINE_SURFACE") {
            // Check referenced control points: top surface has all z == 10.0; front has y == 0.0.
            let refs: Vec<u64> = rhs
                .split('#')
                .skip(1)
                .filter_map(|seg| {
                    let digits: String = seg.chars().take_while(|c| c.is_ascii_digit()).collect();
                    digits.parse::<u64>().ok()
                })
                .collect();
            let all_z10 = !refs.is_empty()
                && refs
                    .iter()
                    .filter_map(|r| points_3d.get(r))
                    .all(|p| (p.z - 10.0).abs() < 1e-6);
            bspline_surfs.push((id, all_z10));
        }
    }
    let top_sid = bspline_surfs
        .iter()
        .find(|&&(_, is_top)| is_top)
        .map(|&(id, _)| id)
        .expect("top B_SPLINE_SURFACE");
    let front_sid = bspline_surfs
        .iter()
        .find(|&&(_, is_top)| !is_top)
        .map(|&(id, _)| id)
        .expect("front B_SPLINE_SURFACE");

    // Find the VERTEX_POINT referencing `(0, 0, 10)`'s CARTESIAN_POINT (so we give only the
    // VERTEX_POINT its own loose CARTESIAN_POINT without mutating shared LINE/AXIS2 origins!).
    let corner_cp_id = points_3d
        .iter()
        .find(|(_, p)| p.dist(p001) < 1e-6)
        .map(|(&id, _)| id)
        .expect("corner (0, 0, 10) CARTESIAN_POINT");
    let corner_vp_ids: Vec<u64> = vpoints
        .iter()
        .filter(|&(_, &pid)| pid == corner_cp_id)
        .map(|(&vid, _)| vid)
        .collect();
    assert!(!corner_vp_ids.is_empty(), "corner VERTEX_POINT");

    let mut sc_info: BTreeMap<u64, (u64, Vec<u64>)> = BTreeMap::new();
    for line in step_text.lines() {
        let Some(rest) = line.strip_prefix('#') else {
            continue;
        };
        let Some((id_s, rhs)) = rest.split_once('=') else {
            continue;
        };
        let Ok(id) = id_s.trim().parse::<u64>() else {
            continue;
        };
        if let Some(sc_body) = rhs.strip_prefix("SURFACE_CURVE('',#")
            && let Some((c_s, tail)) = sc_body.split_once(",(")
            && let Some((pcs_s, _)) = tail.split_once(')')
            && let Ok(cid) = c_s.trim().parse::<u64>()
        {
            let pcs: Vec<u64> = pcs_s
                .split(',')
                .filter_map(|s| s.trim().trim_start_matches('#').parse::<u64>().ok())
                .collect();
            sc_info.insert(id, (cid, pcs));
        }
    }

    let mut target_edge = None;
    for line in step_text.lines() {
        let Some(rest) = line.strip_prefix('#') else {
            continue;
        };
        let Some((id_s, rhs)) = rest.split_once('=') else {
            continue;
        };
        let Ok(_ec_id) = id_s.trim().parse::<u64>() else {
            continue;
        };
        if let Some(ec_body) = rhs.strip_prefix("EDGE_CURVE('',") {
            let parts: Vec<&str> = ec_body.split(',').collect();
            if parts.len() >= 3
                && let (Ok(v1), Ok(v2), Ok(gid)) = (
                    parts[0].trim().trim_start_matches('#').parse::<u64>(),
                    parts[1].trim().trim_start_matches('#').parse::<u64>(),
                    parts[2].trim().trim_start_matches('#').parse::<u64>(),
                )
                && let (Some(&p1_id), Some(&p2_id)) = (vpoints.get(&v1), vpoints.get(&v2))
                && let (Some(&p1), Some(&p2)) = (points_3d.get(&p1_id), points_3d.get(&p2_id))
                && ((p1.dist(p001) < 1e-6 && p2.dist(p101) < 1e-6)
                    || (p1.dist(p101) < 1e-6 && p2.dist(p001) < 1e-6))
            {
                target_edge = Some((gid, p1.dist(p101) < 1e-6));
                break;
            }
        }
    }
    let (sc_id, rev) = target_edge.expect("front-top SURFACE_CURVE");
    let (_, pc_ids) = sc_info.get(&sc_id).expect("SURFACE_CURVE entry").clone();

    // Find the 2D `REPRESENTATION_CONTEXT('2D SPACE',...)` id from one of the existing DEFINITIONAL_REPRESENTATIONs.
    let mut ctx_2d_id = None;
    for line in step_text.lines() {
        if let Some(rest) = line.strip_prefix('#')
            && let Some((_, rhs)) = rest.split_once('=')
            && let Some(dr_body) = rhs.strip_prefix("DEFINITIONAL_REPRESENTATION('',")
            && let Some((_, ctx_tail)) = dr_body.rsplit_once(",#")
            && let Some((cid_s, _)) = ctx_tail.split_once(')')
            && let Ok(cid) = cid_s.trim().parse::<u64>()
        {
            ctx_2d_id = Some(cid);
            break;
        }
    }
    let ctx_2d = ctx_2d_id.expect("2D representation context");
    let _ = pc_ids;

    let v4_pt = Vec3::new(-0.022, 0.014, 10.018);
    let loose_ctrl = if rev {
        [
            Vec3::new(20.0, 0.0, 10.0),
            Vec3::new(10.0, 0.024, 10.020),
            Vec3::new(-0.008, 0.009, 10.007),
        ]
    } else {
        [
            Vec3::new(-0.008, 0.009, 10.007),
            Vec3::new(10.0, 0.024, 10.020),
            Vec3::new(20.0, 0.0, 10.0),
        ]
    };
    let (top_u0, top_u2) = if rev {
        ("1.,0.", "0.,0.")
    } else {
        ("0.,0.", "1.,0.")
    };
    let (fr_u0, fr_u2) = if rev {
        ("1.,1.", "0.,1.")
    } else {
        ("0.,1.", "1.,1.")
    };

    let c0 = max_id + 1;
    let c1 = max_id + 2;
    let c2 = max_id + 3;
    let bs3d = max_id + 4;
    let t0 = max_id + 5;
    let t1 = max_id + 6;
    let t2 = max_id + 7;
    let bs_top = max_id + 8;
    let dr_top = max_id + 9;
    let pc_top = max_id + 10;
    let f0 = max_id + 11;
    let f1 = max_id + 12;
    let f2 = max_id + 13;
    let bs_fr = max_id + 14;
    let dr_fr = max_id + 15;
    let pc_fr = max_id + 16;
    let v_cp = max_id + 17;

    let extra = format!(
        "#{v_cp}=CARTESIAN_POINT('',({:.6},{:.6},{:.6}));\n\
         #{c0}=CARTESIAN_POINT('',({:.6},{:.6},{:.6}));\n\
         #{c1}=CARTESIAN_POINT('',({:.6},{:.6},{:.6}));\n\
         #{c2}=CARTESIAN_POINT('',({:.6},{:.6},{:.6}));\n\
         #{bs3d}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{c0},#{c1},#{c2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
         #{t0}=CARTESIAN_POINT('',({top_u0}));\n\
         #{t1}=CARTESIAN_POINT('',(0.5,0.0008));\n\
         #{t2}=CARTESIAN_POINT('',({top_u2}));\n\
         #{bs_top}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{t0},#{t1},#{t2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
         #{dr_top}=DEFINITIONAL_REPRESENTATION('',(#{bs_top}),#{ctx_2d});\n\
         #{pc_top}=PCURVE('',#{top_sid},#{dr_top});\n\
         #{f0}=CARTESIAN_POINT('',({fr_u0}));\n\
         #{f1}=CARTESIAN_POINT('',(0.5,0.9985));\n\
         #{f2}=CARTESIAN_POINT('',({fr_u2}));\n\
         #{bs_fr}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{f0},#{f1},#{f2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
         #{dr_fr}=DEFINITIONAL_REPRESENTATION('',(#{bs_fr}),#{ctx_2d});\n\
         #{pc_fr}=PCURVE('',#{front_sid},#{dr_fr});\n\
         ENDSEC;",
        v4_pt.x,
        v4_pt.y,
        v4_pt.z,
        loose_ctrl[0].x,
        loose_ctrl[0].y,
        loose_ctrl[0].z,
        loose_ctrl[1].x,
        loose_ctrl[1].y,
        loose_ctrl[1].z,
        loose_ctrl[2].x,
        loose_ctrl[2].y,
        loose_ctrl[2].z,
    );

    let mut mutated = String::with_capacity(step_text.len() + extra.len());
    for line in step_text.lines() {
        if let Some(&vp_id) = corner_vp_ids
            .iter()
            .find(|&&vid| line.starts_with(&format!("#{vid}=VERTEX_POINT(")))
        {
            mutated.push_str(&format!("#{vp_id}=VERTEX_POINT('',#{v_cp});\n"));
        } else if line.starts_with(&format!("#{sc_id}=SURFACE_CURVE(")) {
            mutated.push_str(&format!(
                "#{sc_id}=SURFACE_CURVE('',#{bs3d},(#{pc_top},#{pc_fr}),.CURVE_3D.);\n"
            ));
        } else if !tight_header_uncertainty && line.contains("UNCERTAINTY_MEASURE_WITH_UNIT(") {
            mutated.push_str(&line.replace("LENGTH_MEASURE(1.E-7)", "LENGTH_MEASURE(0.045)"));
            mutated.push('\n');
        } else {
            mutated.push_str(line);
            mutated.push('\n');
        }
    }
    let end_pos = mutated.rfind("ENDSEC;").unwrap();
    mutated.replace_range(end_pos..end_pos + "ENDSEC;".len(), &extra);

    (mutated, v4_pt, loose_ctrl)
}

fn assert_untouched_edge_and_pcurves_preserved(
    step_bytes: &[u8],
    v4_pt: Vec3,
    loose_ctrl: &[Vec3; 3],
) {
    let reread = step::read_with(
        step_bytes,
        "reread",
        &step::ReadOptions::default().preserve(true),
    )
    .unwrap();
    assert!(
        reread.rejected.is_empty(),
        "rejected: {:?}",
        reread.rejected
    );
    assert!(
        reread.refitted_edges.is_empty(),
        "unexpected refits on reread: {:?}",
        reread.refitted_edges
    );
    assert!(
        reread
            .brep
            .vertex_ids()
            .any(|vid| reread.brep.vertex(vid).point.dist(v4_pt) <= 1e-12),
        "untouched loose vertex moved on STEP output"
    );
    let kept_edge = reread
        .brep
        .edge_ids()
        .find(|&eid| match reread.brep.edge(eid).curve.as_ref() {
            Some(Curve::Nurbs(n)) => {
                n.degree() == 2
                    && n.control_points().len() == 3
                    && n.control_points()
                        .iter()
                        .zip(loose_ctrl)
                        .all(|(a, b)| a.dist(*b) <= 1e-12)
            }
            Some(Curve::BSpline(s)) => {
                s.degree() == 2
                    && s.control_points().len() == 3
                    && s.control_points()
                        .iter()
                        .zip(loose_ctrl)
                        .all(|(a, b)| a.dist(*b) <= 1e-12)
            }
            _ => false,
        })
        .expect("untouched 3D B-spline edge control points must be preserved verbatim");
    assert_eq!(reread.brep.edge(kept_edge).range, (0.0, 1.0));
    let uses = reread.brep.edge_uses(kept_edge);
    assert_eq!(uses.len(), 2);
    let has_pc_top = uses
        .iter()
        .any(|&cid| match &reread.brep.coedge(cid).pcurve {
            PCurve::Spline { uv } => {
                uv.control_points()[1].dist(Vec3::new(0.5, 0.0008, 0.0)) <= 1e-12
            }
            _ => false,
        });
    let has_pc_front = uses
        .iter()
        .any(|&cid| match &reread.brep.coedge(cid).pcurve {
            PCurve::Spline { uv } => {
                uv.control_points()[1].dist(Vec3::new(0.5, 0.9985, 0.0)) <= 1e-12
            }
            _ => false,
        });
    assert!(
        has_pc_top && has_pc_front,
        "2D trimming pcurves on untouched edge must be preserved verbatim"
    );

    #[cfg(any(feature = "ap242", feature = "survey"))]
    {
        let h_part = haecceity::step::read_step(step_bytes).unwrap();
        let meshes = h_part.mesh(0.25, 0.35);
        let open: usize = haecceity::mesh::open_edges(&meshes).iter().copied().sum();
        assert_eq!(open, 0, "exported STEP must mesh watertight in haecceity");
    }
}

#[test]
fn zero_edit_step_import_preserves_loose_edges_pcurves_and_vertices_verbatim() {
    for tight_unc in [false, true] {
        let dir = temp_test_dir(if tight_unc { "zero_1e7" } else { "zero_45e3" });
        let (input_step, v4_pt, loose_ctrl) = make_loose_freeform_step(tight_unc);
        fs::write(dir.join("input.step"), &input_step).unwrap();
        let part_path = dir.join("model.part");
        let part_src = "partdown 2\npart \"Baseline\" {\n  stock = import(\"input.step\")\n}\n";
        fs::write(&part_path, part_src).unwrap();

        let ast = parse(part_src).unwrap();
        let compiled = compile_at(&ast, &BTreeMap::new(), &part_path).unwrap();
        assert!(
            compiled.warnings().is_empty(),
            "clean preserve import should emit zero warnings: {:?}",
            compiled.warnings()
        );
        let out_step = compiled.export_step().unwrap();
        assert_untouched_edge_and_pcurves_preserved(out_step.as_bytes(), v4_pt, &loose_ctrl);

        let (rt_clean, rt_report, _) = compiled.verify_step_roundtrip(out_step.as_bytes()).unwrap();
        assert!(rt_clean, "verify_step_roundtrip failed: {rt_report:?}");

        let loaded = load_step(out_step.as_bytes(), "Baseline").unwrap();
        assert!(loaded.warnings().is_empty(), "{:?}", loaded.warnings());
        let audit = loaded.audit(&Default::default());
        assert!(audit.solid_valid && !audit.has_errors(), "{audit:?}");

        let _ = fs::remove_dir_all(&dir);
    }
}

#[test]
fn selective_feature_edits_leave_distant_imported_edges_pcurves_and_vertices_unmoved() {
    let dir = temp_test_dir("selective_edits");
    let (input_step, v4_pt, loose_ctrl) = make_loose_freeform_step(true);
    fs::write(dir.join("input.step"), &input_step).unwrap();

    let edits = [
        (
            "pocket_and_hole",
            r#"partdown 2
part "EditedPocket" {
  stock = import("input.step")
  sketch pocket_sk on xy(10) {
    r = rect(5, 5, center: [14, 14])
  }
  pocket = cut(pocket_sk, depth: 3, down: true)
  h = hole(place(origin: [14, 6, 10], z: [0, 0, 1], x: [1, 0, 0]), at: [[0, 0]], d: 3, depth: 4)
}
"#,
        ),
        (
            "boss_on_right",
            r#"partdown 2
part "EditedBoss" {
  stock = import("input.step")
  sketch boss_sk on yz(20) {
    c = circle(d: 4, center: [12, 5])
  }
  boss = extrude(boss_sk, 3)
}
"#,
        ),
        (
            "fillet_back_bottom",
            r#"partdown 2
part "EditedFillet" {
  stock = import("input.step")
  f = fillet(edges(near: [10, 20, 0]), 1.5)
}
"#,
        ),
    ];

    for (label, src) in edits {
        let part_path = dir.join(format!("{label}.part"));
        fs::write(&part_path, src).unwrap();
        let ast = parse(src).unwrap();
        let compiled = compile_at(&ast, &BTreeMap::new(), &part_path).unwrap();
        assert!(
            compiled.warnings().is_empty(),
            "{label}: unexpected warnings: {:?}",
            compiled.warnings()
        );
        let out_step = compiled.export_step().unwrap();
        assert_untouched_edge_and_pcurves_preserved(out_step.as_bytes(), v4_pt, &loose_ctrl);
        let (rt_clean, rt_report, _) = compiled.verify_step_roundtrip(out_step.as_bytes()).unwrap();
        assert!(
            rt_clean,
            "{label}: verify_step_roundtrip failed: {rt_report:?}"
        );
    }

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn forced_edge_refit_emits_warning_naming_edge_and_distance_and_survives_cache() {
    let dir = temp_test_dir("forced_refit");
    // Stepped block with a 0.04 mm short top edge `(0, 0, 5) -> (0, 0.04, 5)` meeting a 10 mm
    // edge `(0, 0.04, 5) -> (10, 0.04, 5)` whose 3D curve bows 0.020 mm in +Y (`1.5 * 0.020 =
    // 0.030 mm > 0.25 * 0.04 = 0.010 mm`), forcing `preserve(true)` to refit that single edge.
    let base = springrep::primitive::block(&Frame::WORLD, Vec3::new(10.0, 10.0, 5.0), "b").unwrap();
    let step_cut = springrep::primitive::block(
        &Frame::new(Vec3::new(-1.0, 0.04, 2.5), Vec3::Z, Vec3::X).unwrap(),
        Vec3::new(12.0, 12.0, 5.0),
        "c",
    )
    .unwrap();
    let stepped = springrep::boolean::difference(&base, &step_cut).unwrap();
    let step_text = step::write(&stepped, "stepped")
        .unwrap()
        .replace("'springrep'", "'external-exporter'");

    let mut points: BTreeMap<u64, Vec3> = BTreeMap::new();
    let mut vpoints: BTreeMap<u64, u64> = BTreeMap::new();
    let mut max_id = 0u64;
    for line in step_text.lines() {
        if let Some(rest) = line.strip_prefix('#')
            && let Some((id_s, rhs)) = rest.split_once('=')
            && let Ok(id) = id_s.trim().parse::<u64>()
        {
            max_id = max_id.max(id);
            if let Some(cp_body) = rhs.strip_prefix("CARTESIAN_POINT('',(")
                && let Some((coords, _)) = cp_body.split_once("))")
            {
                let nums: Vec<f64> = coords
                    .split(',')
                    .filter_map(|s| s.trim().parse::<f64>().ok())
                    .collect();
                if nums.len() == 3 {
                    points.insert(id, Vec3::new(nums[0], nums[1], nums[2]));
                }
            } else if let Some(vp_body) = rhs.strip_prefix("VERTEX_POINT('',#")
                && let Some((pid_s, _)) = vp_body.split_once(')')
                && let Ok(pid) = pid_s.trim().parse::<u64>()
            {
                vpoints.insert(id, pid);
            }
        }
    }
    let mut surface_curves: BTreeMap<u64, u64> = BTreeMap::new();
    for line in step_text.lines() {
        if let Some(rest) = line.strip_prefix('#')
            && let Some((id_s, rhs)) = rest.split_once('=')
            && let Ok(id) = id_s.trim().parse::<u64>()
            && let Some(sc_body) = rhs.strip_prefix("SURFACE_CURVE('',#")
            && let Some((cid_s, _)) = sc_body.split_once(',')
            && let Ok(cid) = cid_s.trim().parse::<u64>()
        {
            surface_curves.insert(id, cid);
        }
    }
    let a = Vec3::new(0.0, 0.04, 5.0);
    let z = Vec3::new(10.0, 0.04, 5.0);
    let mut found = None;
    for line in step_text.lines() {
        if let Some(rest) = line.strip_prefix('#')
            && let Some((id_s, rhs)) = rest.split_once('=')
            && let Ok(ec_id) = id_s.trim().parse::<u64>()
            && let Some(ec_body) = rhs.strip_prefix("EDGE_CURVE('',")
        {
            let parts: Vec<&str> = ec_body.split(',').collect();
            if parts.len() >= 3
                && let (Ok(v1), Ok(v2), Ok(gid)) = (
                    parts[0].trim().trim_start_matches('#').parse::<u64>(),
                    parts[1].trim().trim_start_matches('#').parse::<u64>(),
                    parts[2].trim().trim_start_matches('#').parse::<u64>(),
                )
                && let (Some(&p1_id), Some(&p2_id)) = (vpoints.get(&v1), vpoints.get(&v2))
                && let (Some(&p1), Some(&p2)) = (points.get(&p1_id), points.get(&p2_id))
                && ((p1.dist(a) < 1e-6 && p2.dist(z) < 1e-6)
                    || (p1.dist(z) < 1e-6 && p2.dist(a) < 1e-6))
            {
                let c3d = surface_curves.get(&gid).copied().unwrap_or(gid);
                found = Some((ec_id, c3d, p1.dist(z) < 1e-6));
                break;
            }
        }
    }
    let (ec_id, c3d_id, rev) = found.expect("expected 10 mm top fin edge");
    let (p_start, p_end) = if rev {
        ("10.,0.04,5.", "0.,0.06,5.")
    } else {
        ("0.,0.06,5.", "10.,0.04,5.")
    };
    let extra = format!(
        "#{p0}=CARTESIAN_POINT('',({p_start}));\n\
         #{p1}=CARTESIAN_POINT('',(5.,0.06,5.));\n\
         #{p2}=CARTESIAN_POINT('',({p_end}));\n\
         #{bs}=B_SPLINE_CURVE_WITH_KNOTS('',2,(#{p0},#{p1},#{p2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
         ENDSEC;",
        p0 = max_id + 1,
        p1 = max_id + 2,
        p2 = max_id + 3,
        bs = max_id + 4,
    );
    let mut mutated = step_text.replace(&format!(",#{c3d_id},"), &format!(",#{},", max_id + 4));
    let end_pos = mutated.rfind("ENDSEC;").unwrap();
    mutated.replace_range(end_pos..end_pos + "ENDSEC;".len(), &extra);

    let step_path = dir.join("forced.step");
    fs::write(&step_path, &mutated).unwrap();

    // Direct `load_step` must report the refitted edge and distance moved.
    let loaded = load_step(mutated.as_bytes(), "forced").unwrap();
    assert_eq!(loaded.warnings().len(), 1, "{:?}", loaded.warnings());
    assert!(
        loaded.warnings()[0].contains(&format!("edge #{ec_id}"))
            && loaded.warnings()[0].contains("0.0200 mm"),
        "expected edge id and movement in warning, got: {}",
        loaded.warnings()[0]
    );

    // Compiling `.part` with IncrementalCache must attach source byte span on initial build AND
    // retain that warning when checkpoint 0 is reused on an edited suffix.
    let part_path = dir.join("forced.part");
    let src1 = "partdown 2\npart \"Forced\" {\n  stock = import(\"forced.step\")\n}\n";
    fs::write(&part_path, src1).unwrap();
    let mut cache = IncrementalCache::new();
    let ast1 = parse(src1).unwrap();
    let compiled1 = cache
        .compile_at(&ast1, &BTreeMap::new(), &part_path)
        .unwrap();
    assert_eq!(compiled1.warnings().len(), 1, "{:?}", compiled1.warnings());
    let w1 = &compiled1.warnings()[0];
    assert!(w1.byte.is_some(), "warning must carry source byte span");
    assert!(
        src1[w1.byte.unwrap()..].starts_with("stock"),
        "warning span should point to stock statement: {:?}",
        &src1[w1.byte.unwrap()..]
    );
    assert!(
        w1.message.contains("STEP import 'stock' refitted")
            && w1.message.contains(&format!("edge #{ec_id}"))
            && w1.message.contains("0.0200 mm"),
        "unexpected warning message: {}",
        w1.message
    );
    let out1 = compiled1.export_step().unwrap();
    let (rt_clean, rt_rep, _) = compiled1.verify_step_roundtrip(out1.as_bytes()).unwrap();
    assert!(rt_clean, "{rt_rep:?}");

    // Suffix edit reusing cached checkpoint 0 must retain the STEP import refit warning!
    let src2 = "partdown 2\npart \"Forced\" {\n  stock = import(\"forced.step\")\n  h = hole(place(origin: [5, 5, 2.5], z: [0, 0, 1], x: [1, 0, 0]), at: [[0, 0]], d: 2, depth: 1.5)\n  frame mount = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])\n}\n";
    fs::write(&part_path, src2).unwrap();
    let ast2 = parse(src2).unwrap();
    let compiled2 = cache
        .compile_at(&ast2, &BTreeMap::new(), &part_path)
        .unwrap();
    assert_eq!(cache.last_stats().reused_steps, 1);
    assert_eq!(compiled2.warnings().len(), 1, "{:?}", compiled2.warnings());
    assert!(compiled2.warnings()[0].message.contains("0.0200 mm"));

    // Parent `.part` importing a sibling `.part` with `scale:` must prefix the child warning with
    // the parent feature name and component-local coordinate note.
    let parent_part_path = dir.join("parent.part");
    let parent_src =
        "partdown 2\npart \"Parent\" {\n  sub = import(\"forced.part\", scale: 2)\n}\n";
    fs::write(&parent_part_path, parent_src).unwrap();
    let parent_ast = parse(parent_src).unwrap();
    let parent_compiled = compile_at(&parent_ast, &BTreeMap::new(), &parent_part_path).unwrap();
    assert_eq!(
        parent_compiled.warnings().len(),
        1,
        "{:?}",
        parent_compiled.warnings()
    );
    let pw = &parent_compiled.warnings()[0];
    assert!(pw.byte.is_some(), "parent warning must carry byte span");
    assert!(
        pw.message
            .starts_with("in imported part 'sub' (component-local coordinates): ")
            && pw.message.contains("STEP import 'stock' refitted")
            && pw.message.contains(&format!("edge #{ec_id}")),
        "unexpected parent import warning: {}",
        pw.message
    );

    // Assembly using `forced.part` must propagate its located component STEP refit warnings
    // across both `compile_assembly` and `integrate_assembly`.
    let asm_path = dir.join("forced.asm");
    let asm_src = "partdown 2\nassembly \"ForcedAsm\" {\n  use item = part(\"forced.part\")\n  joint base = fixed(world, item.mount)\n}\n";
    fs::write(&asm_path, asm_src).unwrap();
    let asm = compile_assembly(asm_src, &asm_path).unwrap();
    assert_eq!(asm.warnings().len(), 1, "{:?}", asm.warnings());
    assert!(
        asm.warnings()[0].contains("forced.part:")
            && asm.warnings()[0].contains("STEP import 'stock' refitted")
            && asm.warnings()[0].contains(&format!("edge #{ec_id}"))
            && asm.warnings()[0].contains("0.0200 mm"),
        "unexpected assembly warning: {}",
        asm.warnings()[0]
    );
    let integration_report = integrate_assembly(
        asm_src,
        &asm_path,
        &BTreeMap::new(),
        &BTreeMap::new(),
        None,
        &mut ComponentCache::default(),
        CompileOptions::default(),
    )
    .unwrap();
    assert!(
        integration_report
            .assembly
            .warnings()
            .iter()
            .any(|w| w.contains("STEP import 'stock' refitted")
                && w.contains(&format!("edge #{ec_id}"))),
        "integrate_assembly must surface component STEP refit warnings: {:?}",
        integration_report.assembly.warnings()
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn explicit_partup_heal_tightens_loose_edges_while_build_keeps_them() {
    let (input_step, v4_pt, _) = make_loose_freeform_step(true);
    let healed = heal_step(
        input_step.as_bytes(),
        "loose_stock",
        &HealOptions::default(),
    )
    .unwrap();
    assert!(healed.clean, "heal_step should produce a clean solid");
    assert!(
        healed.max_displacement_mm > 0.015,
        "explicit partup heal should tighten the ~0.032 mm loose corner, got {}",
        healed.max_displacement_mm
    );
    let healed_read = step::read_with(
        healed.step_output.as_bytes(),
        "healed",
        &step::ReadOptions::default().strict(true),
    )
    .unwrap();
    assert!(healed_read.rejected.is_empty());
    assert!(
        healed_read
            .brep
            .vertex_ids()
            .all(|vid| healed_read.brep.vertex(vid).point.dist(v4_pt) > 0.02),
        "explicit partup heal should move loose corner onto exact surface intersection"
    );
}
