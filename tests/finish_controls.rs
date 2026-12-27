mod common;
use partup::{IncrementalCache, evaluate, evaluate_at, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
use std::f64::consts::PI;
fn body(src: &str) -> partup::Result<Brep> {
    let p = parse(&format!("partdown 2 part \"Trial\" {{ {src} }}"))?;
    let m = evaluate(&p, &Default::default())?;
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "control").unwrap();
    assert_eq!(b.solid_ids().count(), 1);
    assert!(check::check(&b).is_empty());
    Ok(b)
}
#[test]
fn sloped_lip_interval() {
    let wedge = "sketch a on xy { base=rect(20,14) }
 sketch b on xy(6) { cap=rect(14,14,center:[3,0]) }
 stock=loft([a,b])";
    let roots = format!("{wedge} roots=fillet(edges(near:[-10,0,0])+edges(near:[-4,0,6]),1)");
    // The two roots have included angles 45 and 135 degrees. Trim
    // distances on the slope are cot(theta/2), projected onto Z.
    let dz = 1. / 2_f64.sqrt();
    for (src, lo, hi) in [(wedge, 0., 6.), (roots.as_str(), 1. + dz, 6. - (1. - dz))] {
        let b = body(src).unwrap();
        let (edge, dist) = measure::edge_at(&b, Vec3::new(-7., 7., 3.)).unwrap();
        assert!(dist < LINEAR);
        let e = b.edge(edge);
        let a = b.vertex(e.start).point.z;
        let c = b.vertex(e.end).point.z;
        assert!(
            (a.min(c) - lo).abs() < LINEAR && (a.max(c) - hi).abs() < LINEAR,
            "{a} {c}"
        );
    }
    let before = body(&roots).unwrap();
    let lip = format!("{roots} lip=fillet(edges(near:[-7,7,3]),0.5)");
    let after = body(&lip).unwrap();
    assert!(measure::volume(&after) < measure::volume(&before));
    // Rounding the convex lip removes the sharp edge at (-7, 7, 3).
    assert!(measure::edge_at(&after, Vec3::new(-7., 7., 3.)).unwrap().1 > LINEAR);
    for outside in ["-9,7,1", "-7,7.1,3", "10,7,6"] {
        assert!(body(&lip.replace("-7,7,3", outside)).is_err());
    }
}
#[test]
fn three_face_corner() {
    let b = body("sketch s on xy {p=rect(20,14)} stock=extrude(s,6) rim=fillet(edges(stock),1)")
        .unwrap();
    // A box enlarged by a unit ball adds face slabs, quarter cylinders
    // and eight octants. The inner box is 18 by 12 by 4.
    let volume = 18. * 12. * 4.
        + 2. * (18. * 12. + 18. * 4. + 12. * 4.)
        + PI * (18. + 12. + 4.)
        + 4. * PI / 3.;
    assert!(
        (measure::volume(&b) - volume).abs() < 1e-7,
        "{}",
        measure::volume(&b)
    );
}
#[test]
fn turning_rim() {
    for corner in [0., 2.] {
        let shape = if corner == 0. {
            "rect(20,14)"
        } else {
            "rect(20,14,corner:2)"
        };
        let src = format!(
            "sketch s on xy {{p={shape}}} stock=extrude(s,6) rim=fillet(edges(stock.top,stock.sides),1)"
        );
        let b = body(&src).unwrap();
        for angle in [0., PI / 4., PI / 2.] {
            let setback = 1. - angle.cos();
            let z = 5. + angle.sin();
            let p = Vec3::new(10. - setback, 0., z);
            assert!(measure::face_at(&b, p).unwrap().1 < LINEAR);
            if corner > 0. {
                let d = (corner - setback) / 2_f64.sqrt();
                let p = Vec3::new(8. + d, 5. + d, z);
                assert!(measure::face_at(&b, p).unwrap().1 < LINEAR);
            }
        }
        assert!(body(&src.replace("sides),1", "sides),9")).is_err());
    }
}

// A gap can remove part of a lip before either neighbouring edge is rounded.
#[test]
fn gap_limits_lip() {
    let src = "sketch base on xy {p=rect(10,10,center:[5,0])}
 block=extrude(base,6)
 sketch gap on xy(7) {q=rect(8,6,center:[2,3])}
 notch=cut(gap,depth:8)
 sketch lo on xy(-1) {a=rect(10,12,center:[-1.5,0])}
 sketch hi on xy(7) {b=rect(10,12,center:[2.5,0])}
 slope=cut(loft:[lo,hi])";
    let b = body(src).unwrap();
    // x=4+z/2 intersects x=6 at z=4. Above that height the
    // continuation lies on a face shared across y=0, not on an edge.
    let (id, d) = measure::edge_at(&b, Vec3::new(5., 0., 2.)).unwrap();
    assert!(d < LINEAR);
    let e = b.edge(id);
    let (a, c) = (b.vertex(e.start).point.z, b.vertex(e.end).point.z);
    assert!(a.min(c).abs() < LINEAR && (a.max(c) - 4.).abs() < LINEAR);
    let p = Vec3::new(6.5, 0., 5.);
    assert!(measure::face_at(&b, p).unwrap().1 < LINEAR);
    assert!(measure::edge_at(&b, p).unwrap().1 > LINEAR);
    let err = body(&format!("{src} rim=fillet(edges(near:[6.5,0,5]),0.2)"))
        .err()
        .unwrap();
    assert!(err.to_string().contains("no edge"), "{err}");
}

// Sum horizontal slices of a rounded rectangle. Its 16 x 10 core is
// unchanged, with a variable-radius parallel body around it.
fn bevel_volume(both: bool) -> f64 {
    let area = |q: f64| 160. + 52. * q + PI * q * q;
    let integral = |a: f64, b: f64, f: &dyn Fn(f64) -> f64| {
        let step = (b - a) / 512.;
        (0..512)
            .map(|i| {
                let x = a + i as f64 * step;
                (f(x) + 4. * f(x + step / 2.) + f(x + step)) * step / 6.
            })
            .sum::<f64>()
    };
    let angle = PI / 4.;
    let setback = 2. * (angle / 2.).tan();
    let shoulder = 7. - setback;
    let mut volume = area(6.) * shoulder;
    volume += integral(0., angle, &|a| area(4. + 2. * a.cos()) * 2. * a.cos());
    let stop = if both { 9. - setback * angle.sin() } else { 9. };
    volume += integral(shoulder + 2. * angle.sin(), stop, &|z| area(13. - z));
    if both {
        volume += integral(angle, 2. * angle, &|a| {
            area(4. - setback + 2. * a.cos()) * 2. * a.cos()
        });
    }
    volume
}
#[test]
fn rounded_bevel_rims() {
    use springrep::geom::Surface;
    for (plane, cap) in [("xy", "end"), ("xz", "start")] {
        let stock = format!(
            "sketch s on {plane}(3) {{ p=rect(28,22,corner:6) }} stock=extrude(s,9) bevel=chamfer(edges(stock.{cap},stock.sides),2)"
        );
        for (target, both) in [("stock", true), ("stock.sides", false)] {
            let b = body(&format!("{stock} f=fillet(edges(bevel,{target}),2)")).unwrap();
            let expected = bevel_volume(both);
            let actual = measure::volume(&b);
            assert!(
                (actual - expected).abs() < 1e-7,
                "{plane} {cap} {both}: {actual} vs {expected}"
            );
            // Wall contact sits one setback below the original bevel.
            let z = 7. - 2. * (PI / 8.).tan();
            let p = if cap == "end" {
                Vec3::new(14., 0., 3. + z)
            } else {
                Vec3::new(14., -(12. - z), 0.)
            };
            assert!(measure::edge_at(&b, p).unwrap().1 < LINEAR);
            let mut rounds = 0;
            for id in b.face_ids() {
                if let Surface::Torus(t) = &b.face(id).surface {
                    assert!((t.minor - 2.).abs() < LINEAR);
                    rounds += 1;
                }
            }
            assert_eq!(rounds, if both { 8 } else { 4 });
        }
        // Two setbacks of 4*tan(pi/8) cannot fit on the bevel.
        let err = body(&format!("{stock} f=fillet(edges(bevel,stock),4)"))
            .err()
            .unwrap();
        assert!(
            err.to_string().contains("overlapping tangencies"),
            "expected domain rejection from bevel::finish, got: {err}"
        );
    }
}

#[test]
fn whole_feature_rounds_skip_smooth_generators() {
    let stock = "sketch s on xy { outline=rect(24,18,corner:4) } blank=extrude(s,10)";
    let b = body(&format!("{stock} trim=fillet(edges(blank),1)")).unwrap();
    // A 16 x 10 core with parallel radius 4 in the middle 8 mm.
    // Over each end millimetre q=3+sqrt(1-u²), integrate 160+52q+πq².
    let middle = 160. + 52. * 4. + PI * 16.;
    let end = 160. + 52. * (3. + PI / 4.) + PI * (9. + 6. * PI / 4. + 2. / 3.);
    assert!((measure::volume(&b) - (8. * middle + 2. * end)).abs() < 1e-7);
    for z in [1., 9.] {
        assert!(measure::edge_at(&b, Vec3::new(12., 0., z)).unwrap().1 < LINEAR);
    }
    // An explicit request for just the tangent seam must still fail.
    assert!(body(&format!("{stock} trim=fillet(edges(near:[12,5,5]),1)")).is_err());
    let bevel = format!("{stock} bevel=chamfer(edges(blank.top,blank.sides),2)");
    assert!(body(&format!("{bevel} trim=fillet(edges(bevel),1)")).is_err());
}

#[test]
fn mixed_bevel_keeps_the_two_sharp_ridges() {
    let src = "sketch s on xy { p=polygon([[0,0],[24,0],[24,18],[0,18]],corner:[0,0,4,4]) }
        blank=extrude(s,10)
        bevel=chamfer(edges(blank.top,blank.sides),2)
        trim=fillet(edges(bevel),1)";
    let b = body(src).unwrap();
    // The left ridge joins x=z-8 to y=z-8. The unit roll centre
    // follows x=y=z-8+sqrt(2). Offset along either plane normal
    // gives the two tangent lines on that cylinder.
    let d = 1. / 2_f64.sqrt();
    for z in [9., 10.] {
        let t = z - 8.;
        for (x, y) in [(t, t + d), (t + d, t)] {
            for u in [x, 24. - x] {
                assert!(measure::edge_at(&b, Vec3::new(u, y, z)).unwrap().1 < LINEAR);
            }
        }
    }
}

#[test]
fn bevel_ridge_terminates_on_two_walls() {
    let plate = "sketch s on xy { a=rect(40,32,corner:7) b=rect(18,20,center:[0,20]) face=a+b }
        base=extrude(s,5)";
    for (cap, flip) in [("start", false), ("end", true)] {
        let z = |h| if flip { 5. - h } else { h };
        let stock = format!("{plate} bevel=chamfer(edges(base.{cap},base.sides),2)");
        let initial = measure::volume(&body(&stock).unwrap());
        for r in [0.75, 1.5] {
            let d = r / 2_f64.sqrt();
            let drop = r * (2_f64.sqrt() - 1.5_f64.sqrt());
            let one = body(&format!(
                "{stock} f=fillet(edges(near:[8,15,{}]),{r})",
                z(1.)
            ))
            .unwrap();
            assert!(measure::volume(&one) > initial);
            let both = body(&format!("{stock} f=fillet(edges(bevel),{r})")).unwrap();
            for (shape, count) in [(&one, 1), (&both, 4)] {
                let rounds = shape.face_ids().filter(|&f| {
                    let springrep::geom::Surface::Cylinder(c) = &shape.face(f).surface else {
                        return false;
                    };
                    (c.radius - r).abs() < LINEAR
                        && (c.frame.z.z.abs() - 1. / 3_f64.sqrt()).abs() < LINEAR
                });
                assert_eq!(rounds.count(), count);
            }
            // At depth h the ridge is x=7+h, y=14+h. The centre
            // line is offset by sqrt(2)*r in each coordinate. Its
            // projection on either bevel gives a setback r/sqrt(2).
            for (b, sign) in [(&one, 1.), (&both, 1.), (&both, -1.)] {
                for h in [0., 1., 2.] {
                    for (x, y) in [(7. + h + d, 14. + h), (7. + h, 14. + h + d)] {
                        assert!(
                            measure::edge_at(b, Vec3::new(sign * x, y, z(h))).unwrap().1 < LINEAR
                        );
                    }
                }
                // Distance from the wall line at (9,16) to the axis
                // along (1,1,1) equals r at this trim vertex.
                assert!(b.vertex_ids().any(|v| b.vertex(v).point.dist(Vec3::new(
                    sign * 9.,
                    16.,
                    z(2. - drop)
                )) < LINEAR));
            }
            for sign in [-1., 1.] {
                assert!(
                    both.vertex_ids()
                        .any(|v| both.vertex(v).point.dist(Vec3::new(
                            sign * 9.,
                            30.,
                            z(2. + drop)
                        )) < LINEAR)
                );
            }
        }
        let err = body(&format!("{stock} f=fillet(edges(bevel),16)"))
            .err()
            .unwrap();
        assert!(
            err.to_string().contains("invalid contact trim")
                || err.to_string().contains("spent ridge"),
            "expected domain rejection from ridge::finish, got: {err}"
        );
    }
}

#[test]
fn transverse_drill_preserves_open_rim_at_the_foot() {
    use springrep::rays::Rays;
    for (height, low) in [(3, true), (5, false)] {
        let b = body(&format!(
            "
            sketch p on xy(-4) {{ disk=circle(r:15) }} flange=extrude(p,4)
            post=tube(along:[[0,0,0],[0,0,11]],d:18)
            cross=cut(along:[[-13,0,{height}],[13,0,{height}]],d:4)
            root=fillet(edges(near:[0,9,0]),2)"
        ))
        .unwrap();
        // At the low bore's mouth (9,0,1) a radius-2 ball on the floor
        // has one mm of vertical separation and sqrt(3) horizontally.
        // When raised, the mouth clears the ordinary post contact.
        let center = if low { 9. + 3_f64.sqrt() } else { 11. };
        for sign in [-1., 1.] {
            let contact = Vec3::new(sign * 9., 0., if low { 1. } else { 2. });
            assert!(measure::face_at(&b, contact).unwrap().1 < LINEAR);
            for a in [0., std::f64::consts::FRAC_PI_6] {
                let p = Vec3::new(sign * (center - 2. * a.sin()), 0., 2. - 2. * a.cos());
                assert!(measure::face_at(&b, p).unwrap().1 < LINEAR);
            }
        }
        let rays = Rays::new(&b).unwrap();
        for y in [-1., 0., 1.] {
            assert!(
                rays.cast(Vec3::new(-14., y, height as f64), Vec3::X, (0., 28.))
                    .unwrap()
                    .is_empty()
            );
        }
        assert_eq!(
            rays.cast(Vec3::new(-14., 0., 9.), Vec3::X, (0., 28.))
                .unwrap()
                .len(),
            2
        );
    }

    // Sibling imported tube cutter (`cut(import: "drill.part")`) and IncrementalCache hit right
    // before the fillet (`DrillStock::Prefix` fallback when `prev_solid` is None).
    let tmp = common::TempDir::new("transverse-drill");
    tmp.write(
        "drill.part",
        r#"partdown 2 part "Drill" { d = tube(along: [[-13, 0, 3], [13, 0, 3]], d: 4) }"#,
    );
    let prefix_src = r#"partdown 2 part "Post" {
        sketch p on xy(-4) { disk = circle(r: 15) }
        flange = extrude(p, 4)
        post = tube(along: [[0, 0, 0], [0, 0, 11]], d: 18)
        cross = cut(import: "drill.part")
    }"#;
    let full_src = r#"partdown 2 part "Post" {
        sketch p on xy(-4) { disk = circle(r: 15) }
        flange = extrude(p, 4)
        post = tube(along: [[0, 0, 0], [0, 0, 11]], d: 18)
        cross = cut(import: "drill.part")
        root = fillet(edges(near: [0, 9, 0]), 2)
    }"#;
    let post_path = tmp.write("post.part", prefix_src);
    let mut cache = IncrementalCache::new();
    let _ = cache
        .compile_at(&parse(prefix_src).unwrap(), &Default::default(), &post_path)
        .unwrap();
    tmp.write("post.part", full_src);
    let cached = cache
        .compile_at(&parse(full_src).unwrap(), &Default::default(), &post_path)
        .unwrap();
    assert!(cache.last_stats().reused_steps >= 2);
    let b_imp = step::read_part(cached.export_step().unwrap().as_bytes(), "imp").unwrap();
    assert_eq!(b_imp.solid_ids().count(), 1);
    assert!(check::check(&b_imp).is_empty());
    assert!(measure::face_at(&b_imp, Vec3::new(9., 0., 1.)).unwrap().1 < LINEAR);
}

#[test]
fn crowned_bar_rounds_independent_of_hub_parametrization() {
    let base_bar = "
        sketch section on place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0]) {
            outline = path([-1.5, 0], line([1.5, 0]), line([1.5, 5.098076211353316]), arc([-1.5, 5.098076211353316], through: [0, 5.5]))
        }
        bar = extrude(section, 16)
    ";
    let rounds = "
        endRound = fillet(edges(near: [16, 0, 5.5]), 0.8)
        sides = fillet(edges(near: [8, 1.5, 5.098076211353316]) + edges(near: [8, -1.5, 5.098076211353316]), 0.8)
    ";
    let reference = body(&format!(
        "{base_bar}
         sketch disk on xy(0) {{ profile = circle(r: 4, center: [0, 0]) }}
         hub = extrude(disk, 3)
         {rounds}"
    ))
    .unwrap();
    let ref_vol = measure::volume(&reference);
    let ref_area = measure::area(&reference);
    let ref_faces = reference.face_ids().count();

    for (label, hub_def) in [
        ("tube", "hub = tube(along: [[0, 0, 0], [0, 0, 3]], d: 8)"),
        (
            "extrude_y_seam",
            "sketch disk on place(origin: [0, 0, 0], z: [0, 0, 1], x: [0, 1, 0]) { profile = circle(r: 4, center: [0, 0]) } hub = extrude(disk, 3)",
        ),
        (
            "extrude_negx_seam",
            "sketch disk on place(origin: [0, 0, 0], z: [0, 0, 1], x: [-1, 0, 0]) { profile = circle(r: 4, center: [0, 0]) } hub = extrude(disk, 3)",
        ),
    ] {
        let actual = body(&format!("{base_bar} {hub_def} {rounds}")).expect(label);
        assert_eq!(actual.face_ids().count(), ref_faces, "{label}");
        assert!((measure::volume(&actual) - ref_vol).abs() < 1e-6, "{label}");
        assert!((measure::area(&actual) - ref_area).abs() < 1e-6, "{label}");
    }

    // With an intervening junction round between bar and hub, tube and extruded
    // disk must also produce identical valid solids.
    let with_junction = |hub_def: &str| {
        body(&format!(
            "{base_bar} {hub_def}
             junc = fillet(edges(near: [3.7080992435478315, 1.5, 1.5]) + edges(near: [3.7080992435478315, -1.5, 1.5]), 0.5)
             endRound = fillet(edges(near: [16, 0, 5.5]), 0.8)
             sides = fillet(edges(near: [8, 1.5, 5.098076211353316]) + edges(near: [8, -1.5, 5.098076211353316]), 0.8)"
        ))
        .unwrap()
    };
    let junc_extrude = with_junction(
        "sketch disk on xy(0) { profile = circle(r: 4, center: [0, 0]) } hub = extrude(disk, 3)",
    );
    let junc_tube = with_junction("hub = tube(along: [[0, 0, 0], [0, 0, 3]], d: 8)");
    assert!((measure::volume(&junc_tube) - measure::volume(&junc_extrude)).abs() < 1e-6);

    // Bar oriented along +Y (90 deg rotated) with xy extruded hub (exposed +X seam).
    let y_bar = body(
        "sketch section on place(origin: [0, 0, 0], z: [0, 1, 0], x: [-1, 0, 0]) {
            outline = path([-1.5, 0], line([1.5, 0]), line([1.5, 5.098076211353316]), arc([-1.5, 5.098076211353316], through: [0, 5.5]))
         }
         bar = extrude(section, 16)
         sketch disk on xy(0) { profile = circle(r: 4, center: [0, 0]) }
         hub = extrude(disk, 3)
         endRound = fillet(edges(near: [0, 16, 5.5]), 0.8)
         sides = fillet(edges(near: [-1.5, 8, 5.098076211353316]) + edges(near: [1.5, 8, 5.098076211353316]), 0.8)",
    )
    .unwrap();
    assert!((measure::volume(&y_bar) - ref_vol).abs() < 1e-6);

    // Hub first, then bar exercises left_is_cyl == true without experimental `union()`.
    let hub_first = body(&format!(
        "hub = tube(along: [[0, 0, 0], [0, 0, 3]], d: 8)
         {base_bar}
         endRound = fillet(edges(near: [16, 0, 5.5]), 0.8)
         sides = fillet(edges(near: [8, 1.5, 5.098076211353316]) + edges(near: [8, -1.5, 5.098076211353316]), 0.8)"
    ))
    .unwrap();
    assert!((measure::volume(&hub_first) - ref_vol).abs() < 1e-6);

    #[cfg(feature = "experimental")]
    {
        // Reversed explicit union operand order (`union(hub, bar)`) exercises left_is_cyl == true.
        let reversed_union = body(&format!(
            "{base_bar}
             hub = tube(along: [[0, 0, 0], [0, 0, 3]], d: 8)
             body = union(hub, bar)
             endRound = fillet(edges(near: [16, 0, 5.5]), 0.8)
             sides = fillet(edges(near: [8, 1.5, 5.098076211353316]) + edges(near: [8, -1.5, 5.098076211353316]), 0.8)"
        ))
        .unwrap();
        assert!((measure::volume(&reversed_union) - ref_vol).abs() < 1e-6);
    }

    // Additive imported cylinder (`hub = import("hub.part")`) unwraps `Motion::Imported`
    // in `reseamed_cylinder_union` and matches the reference volume.
    let tmp = common::TempDir::new("crowned-hub-import");
    tmp.write(
        "hub.part",
        r#"partdown 2 part "Hub" { h = tube(along: [[0, 0, 0], [0, 0, 3]], d: 8) }"#,
    );
    let imp_src =
        format!(r#"partdown 2 part "Trial" {{ {base_bar} hub = import("hub.part") {rounds} }}"#);
    let imp_path = tmp.write("main.part", &imp_src);
    let imp_m = evaluate_at(&parse(&imp_src).unwrap(), &Default::default(), &imp_path).unwrap();
    let imp_b = step::read_part(export_step(&imp_m).unwrap().as_bytes(), "imp_hub").unwrap();
    assert_eq!(imp_b.solid_ids().count(), 1);
    assert!(check::check(&imp_b).is_empty());
    assert!((measure::volume(&imp_b) - ref_vol).abs() < 1e-6);

    // Off-center rotated circle extrusion on Motion::Placed verifies frame origin projection.
    let off_center = body(&format!(
        "{base_bar}
         sketch disk on place(origin: [0, -1, 0], z: [0, 0, 1], x: [0, 1, 0]) {{ profile = circle(r: 4, center: [1, 0]) }}
         hub = extrude(disk, 3)
         {rounds}"
    ))
    .unwrap();
    assert!((measure::volume(&off_center) - ref_vol).abs() < 1e-6);

    // Genuinely impossible radius on the same topology still fails explicitly.
    assert!(
        body(&format!(
            "{base_bar} hub = tube(along: [[0, 0, 0], [0, 0, 3]], d: 8) {}",
            rounds.replace("0.8)", "5)")
        ))
        .is_err()
    );
}
