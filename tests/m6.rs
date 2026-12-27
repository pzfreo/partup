mod common;
use partup::{
    Model, evaluate, export_step,
    ir::{Boolean, Motion, Operation},
    parse,
};
use std::f64::consts::PI;

fn model(body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "Fixture" {{ {body} }}"#))?,
        &Default::default(),
    )
}
fn near(a: f64, b: f64) {
    common::assert_close(a, b, 1e-6);
}
fn verify(m: &Model, volume: f64) {
    common::verify_step_volume(m, volume, 1e-6);
}
// Singular tangent inner voids intentionally touch the outer shell along a generator,
// so SpringRep's self-intersection check flags the contact even though the two shells are valid.
fn verify_tangent_cavity(m: &Model, volume: f64) {
    near(m.measurements().volume, volume);
    let data = export_step(m).unwrap();
    let read = springrep::step::read(data.as_bytes(), "m6").unwrap();
    assert!(read.rejected.is_empty());
    near(springrep::measure::volume(&read.brep), volume);
    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(data.as_bytes()).unwrap();
        let v = (0..part.solids.len())
            .map(|i| part.solid_inertia(i).unwrap().volume)
            .sum();
        near(v, volume);
    }
}
#[test]
fn history_and_surviving_intersections() {
    let source = include_str!("../examples/hub.part");
    let m = evaluate(&parse(source).unwrap(), &Default::default()).unwrap();
    assert_eq!(
        m.sweeps().map(|f| f.feature.as_str()).collect::<Vec<_>>(),
        ["plate", "boss", "spindle"]
    );
    assert!(
        matches!(&m.following[1],Operation::Sweep(s) if s.op==Boolean::Cut&&s.motion==Motion::Through)
    );
    verify(&m, (128. + 80. - 28.) * PI);
    m.topology.face("boss.top").unwrap();
    let rim = m.topology.edge("boss.top", "spindle.wall").unwrap();
    near(rim.start[2], 7.);
    near(rim.start[0].hypot(rim.start[1]), 2.);
    assert_eq!(m.frames["seat"].z, [0., 0., -1.]);
    assert!(m.topology.edge("plate.bottom", "boss.top").is_err());
}
#[test]
fn revolution_and_revolved_cut() {
    let m = model("sketch s on xz(3) { ring=rect(2,4,center:[5,1]) } a=revolve(s,axis:y,at:1)")
        .unwrap();
    verify(&m, 64. * PI);
    for (a, b) in m.measurements().centroid.into_iter().zip([1., -3., 1.]) {
        near(a, b);
    }
    let m =
        model("sketch s on yz { p=rect(4,2,center:[0,4]) } a=revolve(s,axis:x,at:1,angle:180 deg)")
            .unwrap();
    verify(&m, 24. * PI);
    let m =
        model("sketch s on xy { p=circle(d:2,center:[3,-3]) } a=revolve(s,axis:[1,1])").unwrap();
    verify(&m, 2. * PI * PI * 18f64.sqrt());
    let m=model("sketch s on xz { p=rect(3,4,center:[1.5,0]) } a=revolve(s,axis:y) sketch t on xz { p=rect(1,6,center:[0.5,0]) } b=cut(t,axis:y)").unwrap();
    verify(&m, 32. * PI);
}
const BASE: &str = "sketch s on xy {p=rect(10,8)} stock=extrude(s,4)";
#[test]
fn blind_and_through() {
    for (support, args, volume) in [
        ("stock.top", ",depth:1", 316.),
        ("stock.bottom", ",depth:1", 316.),
        ("xy(4)", ",depth:1", 316.),
        ("xy(4)", ",depth:1,from:2", 316.),
        ("xy(20)", "", 304.),
        ("xy", ",outside:true", 16.),
    ] {
        let s = format!("{BASE} let w=2 sketch t on {support} {{p=rect(w,w)}} pocket=cut(t{args})");
        verify(&model(&s).unwrap(), volume);
    }
}
#[cfg(feature = "experimental")]
#[test]
fn named_boolean_operands() {
    for (op, v) in [
        ("union", 480.),
        ("difference", 160.),
        ("intersection", 160.),
    ] {
        let m=model(&format!("{BASE} sketch t on xy {{p=rect(10,8,center:[5,0])}} other=extrude(t,4) result={op}(stock,other)")).unwrap();
        verify(&m, v);
    }
}
#[test]
fn split_and_deleted_faces() {
    let split = format!("{BASE} sketch t on xy {{p=rect(1,10)}} gap=cut(t)");
    let m = model(&split).unwrap();
    assert_eq!(m.measurements().solids, 2);
    assert!(
        m.topology
            .face("stock.top")
            .unwrap_err()
            .contains("ambiguous")
    );
    assert!(
        m.topology
            .edge("stock.top", "stock.v_min")
            .unwrap_err()
            .contains("ambiguous")
    );
    let deleted = format!("{BASE} sketch t on xy(4) {{p=rect(12,10)}} trim=cut(t,depth:1)");
    assert!(model(&deleted).unwrap().topology.face("stock.top").is_err());
    for s in [split, deleted] {
        assert!(
            model(&format!(
                "{s} sketch a on stock.top {{p=circle(d:1)}} post=extrude(a,2)"
            ))
            .is_err()
        );
    }
}
#[test]
fn reject_invalid_history() {
    for s in [
        "a=cut(s)",
        "a=revolve(s,axis:[0,0])",
        "a=revolve(s,axis:y,angle:361 deg)",
        "a=revolve(s,axis:x)",
        "a=extrude(s,2) a=extrude(s,3)",
        #[cfg(feature = "experimental")]
        "a=extrude(s,1) b=union(a,missing)",
        "a=extrude(s,1) b=cut(s,depth:0)",
        "a=extrude(s,1) b=extrude(t,1)",
        "a=extrude(s,1) sketch t on absent.top {p=rect(2,2)} b=cut(t)",
    ] {
        assert!(
            model(&format!("sketch s on xy {{p=rect(4,4)}} {s}")).is_err(),
            "{s}"
        );
    }
}
#[cfg(feature = "ap242")]
#[test]
fn datum_tracks_later_boss_after_cut() {
    let s = include_str!("../examples/hub.part")
        .replace("frame seat", "datum A = face(boss.top) frame seat");
    let m = evaluate(&parse(&s).unwrap(), &Default::default()).unwrap();
    let text = export_step(&m).unwrap();
    assert!(text.contains("AP242_MANAGED"));
    assert!(text.contains("ADVANCED_FACE('boss.top'"));
    assert!(
        model(&format!(
            "{BASE} sketch t on xy(4) {{p=rect(12,10)}} trim=cut(t,depth:1) datum A=face(stock.top)"
        ))
        .is_err()
    );
}
#[test]
fn local_binding_after_revolve() {
    let m=model("sketch s on xz {p=rect(1,4,center:[2,0])} rim=revolve(s,axis:y) let width=1 mm + 1 * tan(45 deg) sketch t on xy {p=rect(width,2)} bar=extrude(t,2)").unwrap();
    verify(&m, 16. * PI + 8.);
}

#[test]
fn placed_revolution_uses_local_axis_and_offset() {
    // Local y is world z. Turning the rectangle around x=1 gives a tube.
    let m = model("sketch s on place(origin:[10,20,30],z:[0,-1,0],x:[1,0,0]) { p=rect(2,5,center:[3,2.5]) } tube1=revolve(s,axis:y,at:1)").unwrap();
    verify(&m, 40. * PI);
    let read = springrep::step::read(export_step(&m).unwrap().as_bytes(), "tube").unwrap();
    let bb = springrep::measure::bbox(&read.brep);
    near(bb.min.x, 8.);
    near(bb.max.x, 14.);
    near(bb.min.z, 30.);
    near(bb.max.z, 35.);
}

#[test]
fn oblique_revolution_and_cut_share_a_frame() {
    let m=model("sketch s on place(origin:[7,9,-4],z:[0,-1,1],x:[1,0,0]) { p=rect(3,4,center:[1.5,2]) } stock=revolve(s,axis:y)
        sketch t on place(origin:[7,9,-4],z:[0,-1,1],x:[1,0,0]) { q=rect(1,6,center:[0.5,2]) } hole1=cut(t,axis:y)").unwrap();
    verify(&m, 32. * PI);
}

#[test]
fn intermediate_empty_stock_can_receive_a_new_sweep() {
    let empty = "sketch a on xy {p=rect(2,2)} first=extrude(a,2)
        sketch far on xy {p=rect(2,2,center:[10,0])}
        gone=cut(far,from:0,depth:2,outside:true)";
    assert!(
        model(empty)
            .err()
            .unwrap()
            .to_string()
            .contains("removed all material")
    );
    let m = model(&format!(
        "{empty} another=cut(a,from:0,depth:2)
        sketch b on xy {{p=rect(2,3,center:[7,0])}} last=extrude(b,4)"
    ))
    .unwrap();
    verify(&m, 24.);
    near(m.measurements().centroid[0], 7.);
    assert!(model(&format!("{empty} missing=cut(a) last=extrude(a,4)")).is_err());
    assert!(model(&format!("{empty} bad=cut(a,depth:0) last=extrude(a,4)")).is_err());
}

#[test]
fn cut_start_follows_the_inward_axis() {
    // The stock spans X = -10..10. Reflection gives the same volume,
    // so check the first moment as well as the STEP volume.
    for (from, center) in [(-10., 8.), (6., -8.)] {
        let m = model(&format!(
            "sketch s on yz(-10) {{p=rect(8,6)}} block=extrude(s,20)
             sketch drill on yz {{p=rect(2,2)}}
             pocket=cut(drill,from:{from},depth:4)"
        ))
        .unwrap();
        verify(&m, 960. - 16.);
        near(m.measurements().centroid[0], -16. * center / 944.);
    }
}

#[test]
fn explicit_zero_and_negative_lead_in_keep_the_cut_inward() {
    for (from, removed) in [(0, 12.), (-1, 8.)] {
        let m = model(&format!(
            "{BASE} sketch t on xy(4) {{p=rect(2,2)}}
             recess=cut(t,depth:3,from:{from})"
        ))
        .unwrap();
        verify(&m, 320. - removed);
    }
}

#[test]
fn cut_from_a_placed_plane_uses_its_local_normal() {
    let m = model(&format!(
        "{BASE} sketch t on place(origin:[0,-4,2],z:[0,-1,0],x:[1,0,0]) {{p=rect(2,2)}}
         recess=cut(t,depth:4,from:-1)"
    ))
    .unwrap();
    verify(&m, 320. - 12.);
    near(m.measurements().centroid[1], 30. / 308.);
}

#[test]
fn thin_box_remainders_are_measured_in_original_units() {
    let stock = "sketch a on xy {p=rect(6,3)} stock=extrude(a,2)";
    for (center, width, outside) in [("0.00000001", "6", "false"), ("3.99999995", "2", "true")] {
        let m = model(&format!(
            "{stock} sketch b on xy {{p=rect({width},3,center:[{center},0])}}
          trim=cut(b,from:{},depth:2,outside:{outside})",
            if outside == "true" { "0" } else { "-2" }
        ))
        .unwrap();
        let expected = if outside == "true" { 3e-7 } else { 6e-8 };
        let text = export_step(&m).unwrap();
        assert!((m.measurements().volume / expected - 1.).abs() < 1e-5);
        #[cfg(feature = "ap242")]
        {
            let part = haecceity::step::read_step(text.as_bytes()).unwrap();
            assert!((part.solid_inertia(0).unwrap().volume / expected - 1.).abs() < 1e-5);
        }
        assert!(text.contains("MANIFOLD_SOLID_BREP"));
    }
    assert!(
        model(&format!("{stock} gone=cut(a,from:-2,depth:2)"))
            .unwrap_err()
            .to_string()
            .contains("removed all material")
    );
}

#[test]
fn thin_crossed_cylinders_preserve_overlap_but_not_contact() {
    let intersect = |x: &str| {
        model(&format!(
            "sketch a on xy(-4) {{p=circle(r:2)}} stock=extrude(a,8)
        sketch b on xz(-4) {{p=circle(r:1,center:[{x},0])}}
        common=cut(b,from:0,depth:8,outside:true)"
        ))
    };
    assert!(intersect("3").is_err());
    let m = intersect("2.99999995").unwrap();
    // Leading volume of the gap between two perpendicular osculating paraboloids.
    let expected = PI * 2_f64.sqrt() * (5e-8_f64).powi(2);
    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(export_step(&m).unwrap().as_bytes()).unwrap();
        assert!((part.solid_inertia(0).unwrap().volume / expected - 1.).abs() < 1e-4);
    }
    assert!((m.measurements().volume / expected - 1.).abs() < 1e-4);
}

#[test]
fn a_circular_hole_can_touch_one_straight_side() {
    let sketch = "sketch s on xz {p=polygon([[2,0],[9,0],[9,6],[2,6]])-circle(r:1,center:[3,2])}";
    let bar = model(&format!("{sketch} bar=extrude(s,3)")).unwrap();
    verify(&bar, 3. * (42. - PI));
    let ring = model(&format!("{sketch} ring=revolve(s,axis:y,at:0)")).unwrap();
    verify(&ring, PI * (81. - 4.) * 6. - 6. * PI * PI);
    assert!(
        model("sketch s on xy {p=polygon([[0,0],[5,4],[0,4],[3,0]])} bar=extrude(s,2)").is_err()
    );
}

#[test]
fn tilted_rotary_tools_trim_and_bore_a_later_boss() {
    // X=(.8,0,.6), local Y=(-.6,0,.8). An independent axial extrusion
    // runs from station 0 to 3, then the larger boss spans 2 to 6.
    let frame = "place(origin:[7,1,-3],z:[0,-1,0],x:[0.8,0,0.6])";
    let m = model(&format!(
        "sketch a on place(origin:[7,1,-3],z:[-0.6,0,0.8],x:[0.8,0,0.6]) {{ p=circle(r:2) }}
         base=extrude(a,3)
         sketch b on {frame} {{ p=rect(4,4,center:[2,4]) }}
         boss=revolve(b,axis:y)
         sketch c on {frame} {{ p=rect(3,7,center:[1.5,2.5]) }}
         trim=cut(c,axis:y,at:0,outside:true)
         sketch d on {frame} {{ p=rect(1,8,center:[0.5,3]) }}
         bore=cut(d,axis:y)"
    ))
    .unwrap();
    verify(&m, (2. * (4. - 1.) + 4. * (9. - 1.)) * PI);
}

#[test]
fn tangent_blind_cavity_uses_two_closed_shells() {
    for (x, void) in [(-4., true), (-3., true), (-5., false)] {
        let m = model(&format!(
            "sketch block on xy {{p=rect(12,10)}} base=extrude(block,8)
            sketch tool on xy(2) {{c=circle(r:2,center:[{x},0])}}
            pocket=cut(tool,from:-4,depth:4)"
        ))
        .unwrap();
        let text = export_step(&m).unwrap();
        assert_eq!(text.contains("BREP_WITH_VOIDS"), void);
        if void {
            if x == -4. {
                verify_tangent_cavity(&m, 960. - 16. * PI);
            } else {
                verify(&m, 960. - 16. * PI);
            }
        }
    }
}

#[test]
fn clipped_ring_preserves_separate_solids_and_trim() {
    let ring = "sketch s on xz { p=circle(r:2,center:[5,0]) } ring=revolve(s,axis:y)";
    let full = export_step(&model(ring).unwrap()).unwrap();
    assert_eq!(full.matches("TOROIDAL_SURFACE(").count(), 1);
    let m = model(&format!(
        "{ring}
        sketch clip on xy(3) {{ p=rect(6,16,center:[-6,0]) }}
        slot=cut(clip,depth:6)
        sketch pad on xy {{ p=rect(2,2,center:[12,0]) }}
        half=extrude(pad,2)"
    ))
    .unwrap();
    let data = export_step(&m).unwrap();
    assert_eq!(data.matches("ADVANCED_FACE('ring.side'").count(), 2);
    assert!(data.contains("ADVANCED_FACE('half.start'"));
    let read = springrep::step::read(data.as_bytes(), "ring").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 2);
    near(
        springrep::measure::volume(&read.brep),
        m.measurements().volume,
    );
    #[cfg(feature = "ap242")]
    {
        use haecceity::classify::{Classifier, State};
        let part = haecceity::step::read_step(data.as_bytes()).unwrap();
        let classifier = Classifier::new(&part);
        for z in [-1., 1.] {
            for (x, y, want) in [
                (5., 0., State::In),
                (-5., 0., State::Out),
                (0., 5., State::In),
                (0., 0., State::Out),
            ] {
                assert_eq!(classifier.classify([x, y, z]), want);
            }
        }
    }
}

#[test]
fn spindle_partition_preserves_integrated_volume_and_leaves_tip_alone() {
    let spindle = "sketch s on xz { p=path([0,-6],arc([0,6],through:[3,0])) }
        spindle=revolve(s,axis:y)";
    let cut = model(&format!(
        "{spindle}
        sketch trim on xy(7) {{p=rect(10,10)}} slot=cut(trim,depth:2)"
    ))
    .unwrap();
    let data = export_step(&cut).unwrap();
    assert_eq!(data.matches("SURFACE_OF_REVOLUTION(").count(), 2);
    // Integrate pi * (sqrt(7.5^2 - z^2) - 4.5)^2 from -6 to 5.
    let primitive = |z: f64| {
        let r2 = 7.5_f64.powi(2);
        PI * ((r2 + 4.5_f64.powi(2)) * z
            - z.powi(3) / 3.
            - 4.5 * (z * (r2 - z * z).sqrt() + r2 * (z / 7.5).asin()))
    };
    verify(&cut, primitive(5.) - primitive(-6.));
    let tip = model(&format!(
        "{spindle}
        sketch trim on xy(5.99) {{p=rect(10,10)}} slot=cut(trim,depth:13)"
    ))
    .unwrap();
    let data = export_step(&tip).unwrap();
    assert_eq!(data.matches("SURFACE_OF_REVOLUTION(").count(), 1);
}

#[test]
fn enclosing_cut_must_stay_empty_after_a_change_of_units() {
    // The two origins differ by ten units along the common normal.
    // In cutter coordinates the stock spans [10,14] inside [0,1000000].
    let axes = "z:[0.2672612419124244,-0.5345224838248488,0.8017837257372732],x:[-0.8944271909999159,-0.4472135954999579,0]";
    let body = format!(
        "sketch a on place(origin:[-29055,-11923,24682],{axes}) {{p=rect(6,8)}}
         stock=extrude(a,4)
         sketch b on place(origin:[-29057.672612419123,-11917.65477516175,24673.982162742628],{axes}) {{p=rect(2000000,2000000)}}
         gone=cut(b,from:-1000000,depth:1000000)"
    );
    assert!(
        model(&body)
            .unwrap_err()
            .to_string()
            .contains("removed all material")
    );
}

#[cfg(feature = "experimental")]
#[test]
fn empty_named_boolean_operands() {
    let start = "sketch left on xy {a=rect(4,3,center:[-8,1])} l=extrude(left,2)
        sketch right on xy {b=rect(4,3,center:[8,1])} r=extrude(right,2)
        empty=intersection(l,r)";
    assert!(
        model(start)
            .unwrap_err()
            .to_string()
            .contains("empty: boolean removed all material")
    );
    let add = "sketch last on xy(4) {c=circle(r:3,center:[2,1])} top=extrude(last,2)";
    for chain in [
        "ans=union(empty,top)",
        "ans=union(top,empty)",
        "ans=difference(top,empty)",
        "gone=difference(empty,top) ans=union(gone,top)",
        "gone=intersection(top,empty) ans=union(top,gone)",
        "gone=union(empty,empty) ans=union(top,gone)",
    ] {
        let m = model(&format!("{start} {add} {chain}")).unwrap();
        verify(&m, 18. * PI);
        let b =
            springrep::step::read_part(export_step(&m).unwrap().as_bytes(), "cylinder").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(springrep::check::check(&b).is_empty());
        near(springrep::measure::area(&b), 30. * PI);
        let c = springrep::measure::mass_properties(&b).centre;
        near(c.x, 2.);
        near(c.y, 1.);
        near(c.z, 5.);
    }
    verify(&model(&format!("{start} ans=union(empty,r)")).unwrap(), 24.);
    assert!(
        model(&format!("{start} broken=difference(empty,r)"))
            .unwrap_err()
            .to_string()
            .contains("broken: boolean removed all material")
    );
}

#[test]
fn named_difference_does_not_double_back_on_a_tangent_plane() {
    // A radius-1.5 cavity is tangent to either Y wall of a 14 by 10 block.
    // The wall still has its full rectangular boundary, and the cavity
    // contributes two cap disks and a cylinder independently of the offset.
    for y in [-3.5_f64, 3.5, 2.75] {
        let m = model(&format!(
            "sketch s on xy {{ a=rect(14,10) }} stock=extrude(s,9)
            sketch p on xy(6) {{ disk=circle(r:1.5,center:[1,{y}]) }}
            cavity=cut(p,depth:5)"
        ))
        .unwrap();
        if y.abs() == 3.5 {
            verify_tangent_cavity(&m, 1260. - 11.25 * PI);
        } else {
            verify(&m, 1260. - 11.25 * PI);
        }
        let data = export_step(&m).unwrap();
        assert!(data.contains("BREP_WITH_VOIDS"));
        let b = springrep::step::read_part(data.as_bytes(), "check").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        let mut planes = 0;
        for id in b.face_ids() {
            let f = b.face(id);
            if matches!(f.surface, springrep::geom::Surface::Plane(_)) {
                planes += 1;
                assert_eq!(f.loops.len(), 1);
            }
        }
        assert_eq!(planes, 8);
        near(
            springrep::measure::area(&b),
            2. * (140. + 126. + 90.) + 19.5 * PI,
        );
    }
}

#[test]
fn later_features_cannot_export_an_unrepaired_slit() {
    // Replacing the entire history with just the base and tool here would
    // silently discard the raised pad.
    let m = model(
        "sketch s on xy { a=rect(18,12) } stock=extrude(s,10)
        sketch p on xy(7) { disk=circle(r:2,center:[-7,0]) }
        cavity=cut(p,depth:4)
        sketch top on xy(10) { patch=rect(4,3) } pad=extrude(top,1)",
    )
    .unwrap();
    assert!(
        export_step(&m)
            .unwrap_err()
            .to_string()
            .contains("retraced planar inner wire")
    );
}

#[test]
fn multiple_tangent_generators() {
    for width in [8., 12.] {
        let stock = width * 8. * 10.;
        let cavity = |r: f64| {
            model(&format!(
                "sketch s on xy {{p=rect({width},8)}} base=extrude(s,10)
            hollow=cut(along:[[0,0,2],[0,0,6]],d:{})",
                2. * r
            ))
            .unwrap()
        };
        // Two or four lines of contact have zero volume. Export as a clean
        // BREP_WITH_VOIDS without retracing any planar inner wire, matching
        // exact volume, area, centroid, and STEP readback.
        let tangent = cavity(4.);
        let expected_vol = stock - 64. * PI;
        let expected_area = 2. * (width * 8. + (width + 8.) * 10.) + 2. * PI * 4. * (4. + 4.);
        verify_tangent_cavity(&tangent, expected_vol);
        let tangent_step = export_step(&tangent).unwrap();
        assert!(tangent_step.contains("BREP_WITH_VOIDS"));
        let tangent_read = springrep::step::read(tangent_step.as_bytes(), "tangent").unwrap();
        assert_eq!(tangent_read.brep.solid_ids().count(), 1);
        assert_eq!(tangent_read.brep.shell_ids().count(), 2);
        near(springrep::measure::area(&tangent_read.brep), expected_area);
        let t_centre = springrep::measure::mass_properties(&tangent_read.brep).centre;
        near(t_centre.x, 0.);
        near(t_centre.y, 0.);
        near(t_centre.z, (stock * 5. - 64. * PI * 4.) / expected_vol);
        for fid in tangent_read.brep.face_ids() {
            let f = tangent_read.brep.face(fid);
            if matches!(f.surface, springrep::geom::Surface::Plane(_)) {
                assert_eq!(f.loops.len(), 1);
            }
        }
        let r = 3.99;
        let clear = cavity(r);
        let removed = 4. * PI * r * r;
        verify(&clear, stock - removed);
        let text = export_step(&clear).unwrap();
        let b = springrep::step::read_part(text.as_bytes(), "hollow").unwrap();
        assert_eq!(b.solid_ids().count(), 1);
        assert!(springrep::check::check(&b).is_empty());
        near(
            springrep::measure::area(&b),
            2. * (width * 8. + (width + 8.) * 10.) + 2. * PI * r * (r + 4.),
        );
        let centre = springrep::measure::mass_properties(&b).centre;
        near(centre.x, 0.);
        near(centre.y, 0.);
        near(centre.z, (stock * 5. - removed * 4.) / (stock - removed));
    }
}

#[test]
fn exterior_line_contact_union_avoids_retraced_planar_wire() {
    // Cylinder resting tangentially along x in [-3, 3], y = 0, z = 2 on top of an 8x6x2 plate.
    let resting = model(
        "sketch base on xy { plate = rect(8, 6) }
         block = extrude(base, 2)
         roller = tube(along: [[-3, 0, 3], [3, 0, 3]], d: 2)",
    )
    .unwrap();
    let expected_vol = 96. + 6. * PI;
    let expected_area = 152. + 14. * PI;
    near(resting.measurements().volume, expected_vol);
    let data = export_step(&resting).unwrap();
    // Two tangent closed shells touch along a generator line, so SpringRep's cross-shell
    // self-intersection check flags the contact (just like `verify_tangent_cavity`), while
    // each solid is individually valid with zero retraced planar inner wires.
    let read = springrep::step::read(data.as_bytes(), "resting").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 2);
    near(springrep::measure::volume(&read.brep), expected_vol);
    near(springrep::measure::area(&read.brep), expected_area);
    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(data.as_bytes()).unwrap();
        assert_eq!(part.solids.len(), 2);
        let v: f64 = (0..part.solids.len())
            .map(|i| part.solid_inertia(i).unwrap().volume)
            .sum();
        near(v, expected_vol);
    }
    for id in read.brep.face_ids() {
        let f = read.brep.face(id);
        if matches!(f.surface, springrep::geom::Surface::Plane(_)) {
            assert_eq!(
                f.loops.len(),
                1,
                "planar face must have no retraced inner wire"
            );
        }
    }

    // Reversed feature order (roller first, then block) is symmetric.
    let reversed = model(
        "roller = tube(along: [[-3, 0, 3], [3, 0, 3]], d: 2)
         sketch base on xy { plate = rect(8, 6) }
         block = extrude(base, 2)",
    )
    .unwrap();
    near(reversed.measurements().volume, expected_vol);
    let rev_step = export_step(&reversed).unwrap();
    let rev_read = springrep::step::read(rev_step.as_bytes(), "reversed").unwrap();
    assert!(rev_read.rejected.is_empty());
    assert_eq!(rev_read.brep.solid_ids().count(), 2);
    near(springrep::measure::volume(&rev_read.brep), expected_vol);
    near(springrep::measure::area(&rev_read.brep), expected_area);

    // Chained exterior line-contact unions (two tangent rollers on one plate) and a
    // follow-on cut touching only the plate stay valid with zero retraced inner wires.
    let chained = model(
        "sketch base on xy { plate = rect(12, 8) }
         block = extrude(base, 2)
         r1 = tube(along: [[-4, -2, 3], [4, -2, 3]], d: 2)
         r2 = tube(along: [[-4, 2, 3], [4, 2, 3]], d: 2)
         sketch cut_s on xy(1) { pocket = rect(2, 2, center: [5, 0]) }
         final_part = cut(cut_s, depth: 1)",
    )
    .unwrap();
    let chained_vol = 192. + 16. * PI - 4.;
    near(chained.measurements().volume, chained_vol);
    let chained_step = export_step(&chained).unwrap();
    let chained_read = springrep::step::read(chained_step.as_bytes(), "chained").unwrap();
    assert!(chained_read.rejected.is_empty());
    assert_eq!(chained_read.brep.solid_ids().count(), 3);
    near(springrep::measure::volume(&chained_read.brep), chained_vol);
    for id in chained_read.brep.face_ids() {
        let f = chained_read.brep.face(id);
        if matches!(f.surface, springrep::geom::Surface::Plane(_)) {
            assert_eq!(f.loops.len(), 1);
        }
    }

    // Slightly overlapping cylinder (z = 2.9) fuses into one valid solid.
    let fused = model(
        "sketch base on xy { plate = rect(8, 6) }
         block = extrude(base, 2)
         roller = tube(along: [[-3, 0, 2.9], [3, 0, 2.9]], d: 2)",
    )
    .unwrap();
    let fused_step = export_step(&fused).unwrap();
    let fused_read = springrep::step::read(fused_step.as_bytes(), "fused").unwrap();
    assert!(fused_read.rejected.is_empty());
    assert!(springrep::check::check(&fused_read.brep).is_empty());
    assert_eq!(fused_read.brep.solid_ids().count(), 1);
}

#[test]
fn named_difference_keeps_disjoint_spline_stock() {
    let m = model(
        "sketch p on place(origin:[0,0,0],z:[-0.8,0.6,0],x:[0.6,0.8,0]) {
        a=path([-1.5,0],spline([[-0.5,1],[0.5,2],[1.5,1]]),line([1.5,-2]),line([-1.5,-2])) }
        stock=extrude(p,12,both:true)
        sketch q on place(origin:[3,4,0],z:[0,0,1],x:[0.6,0.8,0]) {
        b=path([-1.5,0],spline([[-0.5,1],[0.5,0],[1.5,1]]),line([1.5,-4]),line([-1.5,-4])) }
        result=cut(q,depth:12,both:true)",
    )
    .unwrap();
    // The common local x intervals are [-1.5,1.5] and [3.5,6.5].
    // Integrate the stock cubic at its four equally spaced stations.
    let area = 3. * (2. + 3. * 3. + 3. * 4. + 3.) / 8.;
    let read = common::verify_step_volume(&m, 12. * area, 1e-7);
    assert_eq!(read.solid_ids().count(), 1);
}

// x(t) = 6 - t²/16. On each span choose successive dt proportional
// to hypot(1, (t_i + t_{i+1})/16), so sqrt(chord) is proportional to dt.
#[test]
fn finish_across_redundant_parabola_join() {
    let rim = "path([5.4375,-3],
        spline([[5.776843557515577,-1.8895774870988389],[5.958730298254443,-0.8125978266823772],[5.99609375,0.25]]),
        spline([[5.993057184254661,0.3332942422626321],[5.989151498064659,0.4166245683651529],[5.984375,0.5]]),
        line([0,0.5]),line([0,-3]))";
    // The R=0.5 round is centred at (5.5,0). Both finishes contact
    // the parabola at t=0, across the join at t=1/4 from the cap.
    let base = 36. * 3. - 12. * 27. / 48. + 243. / 1280.;
    let round = 5.5 * 5.5 / 2. + 11. * PI / 16. + 1. / 12.;
    let d = 0.5_f64.hypot(1. / 64.);
    let top = 5.984375 - d;
    let bevel = (36. + 6. * top + top * top) / 6.;
    for (op, r, extra) in [("fillet", 0.5, round), ("chamfer", d, bevel)] {
        let m = model(&format!(
            "sketch plan on place(origin:[0,0,0],z:[0,-1,0],x:[1,0,0]) {{ rim={rim} }}
            base=revolve(plan,axis:y,at:0)
            cut={op}(edges(near:[5.984375,0,0.5]),{r})"
        ))
        .unwrap();
        verify(&m, PI * (base + extra));
    }
    let m = model(&format!(
        "sketch plan on xy {{ rim={rim} }}
        base=extrude(plan,4)
        cut=fillet(edges(near:[5.984375,0.5,2]),0.5)"
    ))
    .unwrap();
    verify(&m, 4. * (18. - 27. / 48. + 5.5 / 2. + PI / 16.));
}

#[test]
fn joined_parabola_covers_entire_boss_after_union() {
    let m=model("sketch floor on xy(-3) { plate=rect(18,12) }
        block=extrude(floor,3)
        sketch plan on xy(-1) { rim=path([5.4375,-3],
        spline([[5.833055856299692,-1.6343519508370674],[5.993879253437124,-0.31294080112061606],[5.9375,1.0]]),
        spline([[5.828929234796652,1.6544280713447668],[5.6637019893005505,2.319648286096666],[5.4375,3]])) }
        boss=extrude(plan,4)").unwrap();
    // Integrate (9-t²)/16 between -3 and 3 above the plate.
    let read = common::verify_step_volume(&m, 18. * 12. * 3. + 3. * 36. / 16., 1e-7);
    assert_eq!(read.solid_ids().count(), 1);
    let data = export_step(&m).unwrap();
    assert!(data.contains("boss.curve_0;boss.curve_1"));
    // A reader that extrapolates beyond the knots can return the right
    // volume even when the bounded surface covers only the first span.
    let wall = read
        .face_ids()
        .find_map(|id| match &read.face(id).surface {
            springrep::geom::Surface::Extrusion(e) => Some(e),
            _ => None,
        })
        .unwrap();
    let (lo, hi) = wall.curve.domain();
    near((wall.curve.eval(hi).y - wall.curve.eval(lo).y).abs(), 6.);
    near(wall.curve.eval((lo + hi) / 2.).x, 6.);
}

#[test]
fn slightly_rotated_spline_prism_difference_preserves_upper_regions() {
    // Issue #168: 1e-6 rad rotation between two identical four-station parabolic lenses
    // (x = 100(31t - t³)/12, y = ±50(9 - t²), cross-section area 768,000 mm²) leaves two
    // upper crescents of exact area ½ θ (r_max² - r_min²) = 0.5e-6 * (550² - 450²) = 0.05 mm²
    // each over z in [2, 8], for total volume 2 * 768,000 + 6 * 0.1 = 1,536,000.6 mm³.
    for sign in [1.0_f64, -1.0_f64] {
        let sin_t = sign * 1e-6;
        let cos_t = (1. - sin_t * sin_t).sqrt();
        let src = format!(
            r#"
            sketch basePlan on xy {{
                a = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
            }}
            stock = extrude(basePlan, 8)
            sketch toolPlan on place(origin: [0,0,2], z: [0,0,1], x: [{cos_t:.17},{sin_t:.17},0]) {{
                b = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
            }}
            tool = cut(toolPlan, depth: 8, down: true)
        "#
        );
        let m = model(&src).unwrap();
        let read = common::verify_step_volume(&m, 1_536_000.6, 1e-4);
        assert_eq!(read.solid_ids().count(), 1);
        let bb = springrep::measure::bbox(&read);
        assert!((bb.max.z - 8.).abs() < springrep::tol::LINEAR);
        assert!((bb.min.z - 0.).abs() < springrep::tol::LINEAR);
        // Verify the surviving upper column at (-450, sign * 249.99994, 8) lands on the top cap.
        let top_pt = springrep::math::Vec3::new(-450., sign * 249.99994, 8.);
        let (fid, dist) = springrep::measure::face_at(&read, top_pt).unwrap();
        assert!(
            dist < springrep::tol::LINEAR,
            "top point missed solid: dist={dist}"
        );
        assert!(
            matches!(&read.face(fid).surface, springrep::geom::Surface::Plane(p) if (p.frame.origin.z - 8.).abs() < springrep::tol::LINEAR),
            "expected top cap face at z=8"
        );
    }

    // Bottom recess (z in [-2, 6]) and through cut (z in [-1, 9]) on the same 1e-6 rad pair.
    let bottom_recess = r#"
        sketch basePlan on xy {
            a = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        stock = extrude(basePlan, 8)
        sketch toolPlan on place(origin: [0,0,-2], z: [0,0,1], x: [0.9999999999995,0.000001,0]) {
            b = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        tool = cut(toolPlan, depth: 8, down: true)
    "#;
    let m_bot = model(bottom_recess).unwrap();
    let read_bot = common::verify_step_volume(&m_bot, 1_536_000.6, 1e-4);
    assert_eq!(read_bot.solid_ids().count(), 1);
    assert!((springrep::measure::bbox(&read_bot).min.z - 0.).abs() < springrep::tol::LINEAR);
    let bot_step = export_step(&m_bot).unwrap();
    assert!(bot_step.contains("stock.start") && bot_step.contains("stock.end"));
    assert!(bot_step.contains("tool.end"));

    let through_cut = r#"
        sketch basePlan on xy {
            a = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        stock = extrude(basePlan, 8)
        sketch toolPlan on place(origin: [0,0,-1], z: [0,0,1], x: [0.9999999999995,0.000001,0]) {
            b = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        tool = cut(toolPlan, depth: 10, down: true)
    "#;
    let m_thru = model(through_cut).unwrap();
    let read_thru = common::verify_step_volume(&m_thru, 0.8, 1e-4);
    assert_eq!(read_thru.solid_ids().count(), 2);
    let thru_step = export_step(&m_thru).unwrap();
    assert!(thru_step.contains("stock.start") && thru_step.contains("stock.end"));

    // Non-Z extrusion axis (`xz`, extruding along -Y): same 1e-6 rad rotation preserves full -Y extent.
    let xz_recess = r#"
        sketch basePlan on xz {
            a = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        stock = extrude(basePlan, 8)
        sketch toolPlan on place(origin: [0,-2,0], z: [0,-1,0], x: [0.9999999999995,0,0.000001]) {
            b = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        tool = cut(toolPlan, depth: 8, down: true)
    "#;
    let m_xz = model(xz_recess).unwrap();
    let read_xz = common::verify_step_volume(&m_xz, 1_536_000.6, 1e-4);
    assert_eq!(read_xz.solid_ids().count(), 1);
    assert!((springrep::measure::bbox(&read_xz).min.y - (-8.)).abs() < springrep::tol::LINEAR);

    // Negative control: when the upper tool genuinely covers the entire stock cross-section,
    // only the lower [0, 2] slab remains.
    let enclosed = r#"
        sketch basePlan on xy {
            a = path([550,0], spline([[250,400],[-250,400],[-550,0]]), spline([[-250,-400],[250,-400],[550,0]]))
        }
        stock = extrude(basePlan, 8)
        sketch cover on xy(2) { b = rect(1400, 1200) }
        tool = cut(cover, depth: 8, down: true)
    "#;
    let m_enc = model(enclosed).unwrap();
    let read_enc = common::verify_step_volume(&m_enc, 1_536_000., 1e-3);
    assert!((springrep::measure::bbox(&read_enc).max.z - 2.).abs() < springrep::tol::LINEAR);
}

#[test]
fn slightly_rotated_spline_wedges_preserve_transverse_corner() {
    // Issue #169: 1e-6 rad rotation between two extruded spline wedges produces a valid
    // transverse corner at (4.103006392, -3.071010575, 2.0) without self-intersection.
    let src = r#"
        sketch basePlan on xy {
            leftSide = path([1.53,-4.34], spline([[2.58,-4.08],[3.49,-3.64],[4.14,-3.02]]), line([0,0]))
        }
        stock = extrude(basePlan, 8)
        sketch toolPlan on place(origin: [0,0,2], z: [0,0,1], x: [0.9999999999995,0.000001,0]) {
            rightSide = path([1.53,-4.34], spline([[2.58,-4.08],[3.49,-3.64],[4.14,-3.02]]), line([0,1]))
        }
        tool = cut(toolPlan, depth: 8, down: true)
    "#;
    let m = model(src).unwrap();
    let step_data = export_step(&m).unwrap();
    let read = springrep::step::read(step_data.as_bytes(), "wedge_corner").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&read.brep).is_empty());
    let bb = springrep::measure::bbox(&read.brep);
    assert!((bb.max.z - 8.).abs() < springrep::tol::LINEAR);
    // Confirm the transverse corner vertex (4.103006392, -3.071010575, 2.0) is present.
    let corner = springrep::math::Vec3::new(4.103006392, -3.071010575, 2.0);
    let min_v = read
        .brep
        .vertex_ids()
        .map(|vid| read.brep.vertex(vid).point.dist(corner))
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_v < 1e-6,
        "missing transverse corner vertex, nearest dist={min_v}"
    );
    // Volume must exceed the intact lower 2 mm slab and stay strictly below the full 8 mm stock.
    let stock_only = model(
        r#"
        sketch basePlan on xy {
            leftSide = path([1.53,-4.34], spline([[2.58,-4.08],[3.49,-3.64],[4.14,-3.02]]), line([0,0]))
        }
        stock = extrude(basePlan, 8)
    "#,
    )
    .unwrap();
    let v_stock = stock_only.measurements().volume;
    let v_diff = springrep::measure::volume(&read.brep);
    assert!(
        v_diff > v_stock * 0.25 && v_diff < v_stock * 0.5,
        "unexpected diff vol {v_diff} vs stock {v_stock}"
    );
}

#[test]
fn overlapping_skew_spline_prisms_with_disjoint_walls() {
    // Original minimal overlapping skew wedges whose cubic walls are separated along
    // n = unit(z0 x z1) while their triangular interiors overlap strictly.
    let left = r#"
        sketch leftPlan on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
            leftEdge = path([-2, 2], spline([[-0.7, 2.6], [0.7, 2.6], [2, 2]]), line([0, -2]))
        }
        stock = extrude(leftPlan, 10)
    "#;
    let right_sk = r#"
        sketch rightPlan on place(origin: [-4, -1, 5], z: [0.8, 0.6, 0], x: [0, 0, 1]) {
            rightEdge = path([-2, -2], spline([[-0.7, -2.6], [0.7, -2.6], [2, -2]]), line([0, 2.2]))
        }
    "#;
    let right = format!("{right_sk}\ntool = extrude(rightPlan, 12)");
    let pair = format!("{left}\n{right}");
    let v_stock = model(left).unwrap().measurements().volume;
    let v_tool = model(&right).unwrap().measurements().volume;

    let m_union = model(&pair).unwrap();
    let m_diff = model(&format!(
        "{left}\n{right_sk}\nresult = cut(rightPlan, depth: 12, down: true)"
    ))
    .unwrap();
    let m_inter = model(&format!(
        "{left}\n{right_sk}\ncommon = cut(rightPlan, depth: 12, down: true, outside: true)"
    ))
    .unwrap();

    let b_u = common::verify_step_volume(&m_union, m_union.measurements().volume, 1e-5);
    let b_d = common::verify_step_volume(&m_diff, m_diff.measurements().volume, 1e-5);
    let b_i = common::verify_step_volume(&m_inter, m_inter.measurements().volume, 1e-5);
    assert_eq!(b_u.solid_ids().count(), 1);
    assert_eq!(b_d.solid_ids().count(), 1);
    assert_eq!(b_i.solid_ids().count(), 1);

    let (vu, vd, vi) = (
        springrep::measure::volume(&b_u),
        springrep::measure::volume(&b_d),
        springrep::measure::volume(&b_i),
    );
    assert!(vi > 0.5 && vd > 0.5 && vd < v_stock);
    assert!(((vd + vi) - v_stock).abs() < 1e-5, "vd+vi={}", vd + vi);
    assert!(
        ((vu + vi) - (v_stock + v_tool)).abs() < 1e-5,
        "vu+vi={}",
        vu + vi
    );
}

#[test]
fn transversely_crossing_skew_spline_prisms() {
    // Original minimal skew prisms whose cubic spline walls cross transversely in 3D.
    let first = r#"
        sketch firstPlan on place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0]) {
            wall0 = path([-3, 1], spline([[-1, 1.8], [1, 1.8], [3, 1]]), line([0, -2]))
        }
        a = extrude(firstPlan, 10)
    "#;
    let second_sk = r#"
        sketch secondPlan on place(origin: [-6, 0.5, 5], z: [0.96, 0.28, 0], x: [0, 0, 1]) {
            wall1 = path([-2.5, 0.6], spline([[-0.8, 1.4], [0.8, 1.4], [2.5, 0.6]]), line([0, -2]))
        }
    "#;
    let second = format!("{second_sk}\nb = extrude(secondPlan, 12)");
    let pair = format!("{first}\n{second}");
    let v0 = model(first).unwrap().measurements().volume;
    let v1 = model(&second).unwrap().measurements().volume;

    let m_union = model(&pair).unwrap();
    let m_inter = model(&format!(
        "{first}\n{second_sk}\nb = cut(secondPlan, depth: 12, down: true, outside: true)"
    ))
    .unwrap();
    let m_diff = model(&format!(
        "{first}\n{second_sk}\nb = cut(secondPlan, depth: 12, down: true)"
    ))
    .unwrap();

    let b_u = common::verify_step_volume(&m_union, m_union.measurements().volume, 1e-5);
    let b_i = common::verify_step_volume(&m_inter, m_inter.measurements().volume, 1e-5);
    let b_d = common::verify_step_volume(&m_diff, m_diff.measurements().volume, 1e-5);
    assert_eq!(b_u.solid_ids().count(), 1);
    assert_eq!(b_i.solid_ids().count(), 1);
    assert_eq!(b_d.solid_ids().count(), 1);

    let (vu, vi, vd) = (
        springrep::measure::volume(&b_u),
        springrep::measure::volume(&b_i),
        springrep::measure::volume(&b_d),
    );
    assert!(vi > 0.5 && vi < v1);
    assert!(((vd + vi) - v0).abs() < 1e-5, "vd+vi={}", vd + vi);
    assert!(((vu + vi) - (v0 + v1)).abs() < 1e-5, "vu+vi={}", vu + vi);

    // Face names survive bounded NURBS conversion across the Boolean.
    let step_text = export_step(&m_inter).unwrap();
    assert!(step_text.contains("a."));
    assert!(step_text.contains("b."));
}

#[test]
fn exterior_contact_and_enclosed_tangent_cavity_step_roundtrip() {
    let tmp = common::TempDir::new("m6-contact");
    let dir = tmp.path();

    // 1. Export an exterior line-contact union (2 MANIFOLD_SOLID_BREP shells), re-import it,
    //    and apply a follow-on pocket cut on one shell.
    let contact = model(
        "sketch p on xy { border = rect(8, 6) }
         plate = extrude(p, 2)
         rod = tube(along: [[-2, 0, 3], [2, 0, 3]], d: 2)",
    )
    .unwrap();
    let pair_step = export_step(&contact).unwrap();
    std::fs::write(dir.join("pair.step"), &pair_step).unwrap();

    let reimport_src = r#"partdown 2 part "Read" { stock = import("pair.step") }"#;
    let read_part = dir.join("read.part");
    std::fs::write(&read_part, reimport_src).unwrap();
    let reimported = partup::evaluate_at(
        &parse(reimport_src).unwrap(),
        &Default::default(),
        &read_part,
    )
    .unwrap();
    let expected_pair_vol = 96. + 4. * PI;
    near(reimported.measurements().volume, expected_pair_vol);
    let again_step = export_step(&reimported).unwrap();
    let again_read = springrep::step::read(again_step.as_bytes(), "again").unwrap();
    assert!(again_read.rejected.is_empty());
    assert_eq!(again_read.brep.solid_ids().count(), 2);
    near(
        springrep::measure::volume(&again_read.brep),
        expected_pair_vol,
    );
    for id in again_read.brep.face_ids() {
        let f = again_read.brep.face(id);
        if matches!(f.surface, springrep::geom::Surface::Plane(_)) {
            assert_eq!(f.loops.len(), 1);
        }
    }

    let cut_reimport_src = r#"partdown 2 part "ReadCut" {
        stock = import("pair.step")
        sketch s on xy(1) { q = rect(2, 2, center: [3, 0]) }
        notch = cut(s, depth: 1)
    }"#;
    let cut_part = dir.join("read_cut.part");
    std::fs::write(&cut_part, cut_reimport_src).unwrap();
    let reimported_cut = partup::evaluate_at(
        &parse(cut_reimport_src).unwrap(),
        &Default::default(),
        &cut_part,
    )
    .unwrap();
    near(reimported_cut.measurements().volume, expected_pair_vol - 4.);
    let cut_read =
        springrep::step::read(export_step(&reimported_cut).unwrap().as_bytes(), "cut").unwrap();
    assert!(cut_read.rejected.is_empty());
    assert_eq!(cut_read.brep.solid_ids().count(), 2);

    // 2. Negative controls for `read_step_part`: genuinely overlapping and face-to-face
    //    multi-solid STEPs must still merge into 1 solid rather than staying unmerged.
    let write_two_solid_step = |path: &std::path::Path, shift: [f64; 3]| {
        let a = partup::compile(
            &parse(
                r#"partdown 2 part "A" { sketch s on xy { p = rect(4, 4) } a = extrude(s, 4) }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let b = partup::compile(
            &parse(&format!(
                r#"partdown 2 part "B" {{ sketch s on xy({}) {{ p = rect(4, 4, center: [{}, {}]) }} b = extrude(s, 4) }}"#,
                shift[2], shift[0], shift[1]
            ))
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let mut both =
            springrep::step::read_part(a.export_step().unwrap().as_bytes(), "a").unwrap();
        both.append(&springrep::step::read_part(b.export_step().unwrap().as_bytes(), "b").unwrap());
        std::fs::write(path, springrep::step::write(&both, "two").unwrap()).unwrap();
    };
    write_two_solid_step(&dir.join("overlap.step"), [2., 0., 0.]);
    let ov_src = r#"partdown 2 part "Ov" { stock = import("overlap.step") }"#;
    let ov_part = dir.join("ov.part");
    std::fs::write(&ov_part, ov_src).unwrap();
    let ov_m = partup::evaluate_at(&parse(ov_src).unwrap(), &Default::default(), &ov_part).unwrap();
    near(ov_m.measurements().volume, 96.);
    let ov_read = springrep::step::read(export_step(&ov_m).unwrap().as_bytes(), "ov").unwrap();
    assert_eq!(ov_read.brep.solid_ids().count(), 1);

    write_two_solid_step(&dir.join("face_touch.step"), [4., 0., 0.]);
    let ft_src = r#"partdown 2 part "Ft" { stock = import("face_touch.step") }"#;
    let ft_part = dir.join("ft.part");
    std::fs::write(&ft_part, ft_src).unwrap();
    let ft_m = partup::evaluate_at(&parse(ft_src).unwrap(), &Default::default(), &ft_part).unwrap();
    near(ft_m.measurements().volume, 128.);
    let ft_read = springrep::step::read(export_step(&ft_m).unwrap().as_bytes(), "ft").unwrap();
    assert_eq!(ft_read.brep.solid_ids().count(), 1);
    near(springrep::measure::area(&ft_read.brep), 160.);

    // 3. Horizontal 4-wall enclosed tangent cylinder (axis along X) exports as BREP_WITH_VOIDS
    //    and survives STEP import round-trip with exact volume and area.
    let horiz = model(
        "sketch base on xy { square = rect(5, 6) }
         block = extrude(base, 6)
         cutout = cut(along: [[-1.5, 0, 3], [1.5, 0, 3]], d: 6)",
    )
    .unwrap();
    let expected_h_vol = 180. - 27. * PI;
    let expected_h_area = 2. * (30. + 30. + 36.) + 36. * PI;
    verify_tangent_cavity(&horiz, expected_h_vol);
    let horiz_step = export_step(&horiz).unwrap();
    assert!(horiz_step.contains("BREP_WITH_VOIDS"));
    std::fs::write(dir.join("inside.step"), &horiz_step).unwrap();

    let read_in_src = r#"partdown 2 part "ReadIn" { stock = import("inside.step") }"#;
    let read_in_part = dir.join("read_in.part");
    std::fs::write(&read_in_part, read_in_src).unwrap();
    let reimport_in = partup::evaluate_at(
        &parse(read_in_src).unwrap(),
        &Default::default(),
        &read_in_part,
    )
    .unwrap();
    near(reimport_in.measurements().volume, expected_h_vol);
    let again_in = export_step(&reimport_in).unwrap();
    let again_in_read = springrep::step::read(again_in.as_bytes(), "again_in").unwrap();
    assert!(again_in_read.rejected.is_empty());
    near(
        springrep::measure::volume(&again_in_read.brep),
        expected_h_vol,
    );
    near(
        springrep::measure::area(&again_in_read.brep),
        expected_h_area,
    );

    // 4. Negative controls for enclosed tangent cavities:
    //    (a) Flush-cap cylinder touching 4 walls + top cap is an open pocket (NOT BREP_WITH_VOIDS).
    let flush = model(
        "sketch base on xy { square = rect(6, 6) }
         block = extrude(base, 5)
         pocket = cut(along: [[0, 0, 1], [0, 0, 5]], d: 6)",
    )
    .unwrap();
    let flush_step = export_step(&flush).unwrap();
    assert!(!flush_step.contains("BREP_WITH_VOIDS"));
    near(flush.measurements().volume, 180. - 36. * PI);

    //    (b) Multi-wall tangent cavity followed by a later feature must not drop the later feature.
    let trailing = model(
        "sketch base on xy { square = rect(6, 6) }
         block = extrude(base, 5)
         cutout = cut(along: [[0, 0, 1], [0, 0, 4]], d: 6)
         sketch top on xy(5) { p = rect(2, 2) }
         pad = extrude(top, 1)",
    )
    .unwrap();
    assert!(
        export_step(&trailing)
            .unwrap_err()
            .to_string()
            .contains("retraced planar inner wire")
    );

    //    (c) Two distinct tangent cylinders on different axes are rejected by `cavity::write`.
    let two_cyl = model(
        "sketch base on xy { square = rect(10, 6) }
         block = extrude(base, 5)
         c1 = cut(along: [[-2, 0, 1], [-2, 0, 4]], d: 6)
         c2 = cut(along: [[2, 0, 1], [2, 0, 4]], d: 6)",
    )
    .unwrap();
    assert!(
        export_step(&two_cyl)
            .unwrap_err()
            .to_string()
            .contains("retraced planar inner wire")
    );

    //    (d) Tangent cylindrical cavity cut via `cut(import: "pin.part")` also exports clean BREP_WITH_VOIDS.
    let pin_src = r#"partdown 2 part "Pin" {
        pin = tube(along: [[-1.5, 0, 3], [1.5, 0, 3]], d: 6)
    }"#;
    std::fs::write(dir.join("pin.part"), pin_src).unwrap();
    let cut_imp_src = r#"partdown 2 part "CutImpCavity" {
        sketch base on xy { square = rect(5, 6) }
        block = extrude(base, 6)
        cutout = cut(import: "pin.part")
    }"#;
    let cut_imp_path = dir.join("cut_imp_cavity.part");
    std::fs::write(&cut_imp_path, cut_imp_src).unwrap();
    let cut_imp = partup::evaluate_at(
        &parse(cut_imp_src).unwrap(),
        &Default::default(),
        &cut_imp_path,
    )
    .unwrap();
    verify_tangent_cavity(&cut_imp, expected_h_vol);
    assert!(export_step(&cut_imp).unwrap().contains("BREP_WITH_VOIDS"));
}
