use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn model(body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "Edges" {{ {body} }}"#))?,
        &Default::default(),
    )
}

fn verify(body: &str, volume: f64) -> Model {
    let m = model(body).unwrap();
    assert_eq!(m.measurements().solids, 1);
    let near = |v: f64| assert!((v - volume).abs() < 1e-6, "{v} vs {volume}");
    near(m.measurements().volume);
    let step = export_step(&m).unwrap();
    assert_eq!(step.matches("CLOSED_SHELL(").count(), 1);
    let read = springrep::step::read(step.as_bytes(), "test").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&read.brep).is_empty());
    near(springrep::measure::volume(&read.brep));
    m
}

const BLOCK: &str = "sketch p on xy {r=rect(24,20)} slab=extrude(p,6)";
fn finish(base: &str, selection: &str) -> String {
    format!("{base} round=fillet(edges({selection}),1)")
}

#[test]
fn boss_root() {
    let post = "sketch p on xy {r=rect(24,20)} slab=extrude(p,4)
        sketch q on xy(4) {c=circle(d:8)} boss=extrude(q,8)";
    let v = 1920. + 128. * PI + 2. * PI * (29. / 6. - 5. * PI / 4.);
    for s in ["slab,boss,concave", "boss,slab"] {
        verify(&finish(post, s), v);
    }
    assert!(model(&finish(post, "slab,boss,convex")).is_err());
}

#[test]
fn blind_floor() {
    let dish = format!("{BLOCK} sketch bore on xy(6) {{c=circle(d:10)}} dish=cut(bore,depth:4)");
    let v = 2880. - 100. * PI + 2. * PI * (25. / 6. - PI);
    verify(&finish(&dish, "dish.floor,dish.walls"), v);
    assert!(model(&finish(BLOCK, "slab.floor,slab.walls")).is_err());
    assert!(model(&finish(&dish, "dish.floor,slab.walls")).is_err());
}

#[test]
fn full_box() {
    // Dilate the inset box by a unit ball, including eight spherical octants.
    let v = 22. * 18. * 4.
        + 2. * (22. * 18. + 22. * 4. + 18. * 4.)
        + PI * (22. + 18. + 4.)
        + 4. * PI / 3.;
    verify(&finish(BLOCK, "slab"), v);
    verify(
        &finish(
            &BLOCK.replace("on xy", "on place(origin:[3,5,7],z:[0,1,0],x:[1,0,0])"),
            "slab",
        ),
        v,
    );
}

#[test]
fn unique_witness() {
    let m = verify(
        &finish(BLOCK, "near:[0,-10,6]"),
        2880. - 24. * (1. - PI / 4.),
    );
    assert!(m.measurements().centroid[1] > 0. && m.measurements().centroid[2] < 3.);
    for s in ["near:[12,-10,6]", "near:[40,-10,6]"] {
        assert!(model(&finish(BLOCK, s)).is_err());
    }
    let cylinder = "sketch disk on xy {c=circle(d:10)} post=extrude(disk,6)";
    let witness = model(&finish(cylinder, "near:[0,5,6]")).unwrap();
    let cap = model(&finish(cylinder, "post.top,post.sides")).unwrap();
    assert!((witness.measurements().volume - cap.measurements().volume).abs() < 1e-8);
}

#[test]
fn slot_lips() {
    let slot = format!(
        "{BLOCK} sketch notch on xy(6) {{o=rect(8,10,center:[0,9])}} trim=cut(notch,depth:6)"
    );
    verify(
        &finish(&slot, "slab.sides,trim.walls,convex"),
        6. * (480. - 48. - 2. * (1. - PI / 4.)),
    );
    assert!(model(&finish(&slot, "slab.sides,trim.walls,concave")).is_err());
}

#[test]
fn horn_meridian() {
    let ring = "sketch disk on xz {p=path([0,0],arc([8,0],through:[4,-4]),arc([0,0],through:[4,4]))} ring=revolve(disk,axis:y,at:0)";
    let cut = "sketch trim on xy {t=rect(20,10,center:[0,-5])} half=cut(trim,from:-6,depth:12)";
    let v = 64. * PI * PI;
    let body = format!("{ring} {cut}");
    for (s, sign) in [(body.clone(), 1.), (body.replace("-5]", "5]"), -1.)] {
        let m = verify(&s, v);
        assert!((m.measurements().centroid[1] - sign * 10. / PI).abs() < 1e-7);
        let data = export_step(&m).unwrap();
        assert!(data.contains("TOROIDAL_SURFACE"));
        let read = springrep::step::read(data.as_bytes(), "horn").unwrap();
        assert!(
            read.brep
                .vertex_ids()
                .any(|id| read.brep.vertex(id).point.norm() < 1e-10)
        );
    }
    // A short tool leaves material on both sides of the meridian.
    let short = body.replace("20,10", "20,2").replace("0,-5", "0,-1");
    if let Ok(part) = model(&short) {
        assert!(part.measurements().volume > v);
    }
    assert!((model(ring).unwrap().measurements().volume - 2. * v).abs() < 1e-6);
    verify(
        &body
            .replace("[0,0]", "[1,0]")
            .replace("[8,0]", "[9,0]")
            .replace("[4,", "[5,"),
        80. * PI * PI,
    );
    // Tiny floating-point drift on the meridian plane is tolerated by horn::sector.
    let drifted = body.replace("[0,-5]", "[0,-5 + 1e-9]");
    verify(&drifted, v);
}

#[test]
fn combined_witnesses() {
    let a = "edges(near:[-12,-10,3])";
    let b = "edges(near:[12,-10,3])";
    let c = "edges(near:[12,10,3])";
    // The three deleted sections are disjoint unit squares less quarter disks.
    let m = verify(
        &format!("{BLOCK} f=fillet({a}+{b}+{c},1)"),
        2880. - 18. * (1. - PI / 4.),
    );
    assert!(m.measurements().centroid[0] < 0. && m.measurements().centroid[1] > 0.);
    for pair in [format!("{a}+{b}"), format!("{b}+{a}+{b}")] {
        verify(&format!("{BLOCK} f=chamfer({pair},1)"), 2880. - 6.);
    }
    assert!(model(&format!("{BLOCK} f=fillet({a}+edges(near:[12,10,6]),1)")).is_err());
}

#[test]
fn placed_horn_sectors() {
    // For radius 3 the volume per radian is 27π. The radial second
    // moment divided by the first is 15/4, averaged over the retained arc.
    for plane in ["xz", "place(origin:[0,0,0],z:[0,-1,0],x:[1,0,0])"] {
        for (rect, span, dx, dy) in [
            ("16,8,center:[0,-4]", PI, 0., 2.),
            ("8,8,center:[4,-4]", 1.5 * PI, -1., 1.),
        ] {
            let body=format!("sketch s on {plane} {{p=path([0,0],arc([6,0],through:[3,-3]),arc([0,0],through:[3,3]))}} ring=revolve(s,axis:y,at:0)
            sketch q on xy {{r=rect({rect})}} trim=cut(q,from:-5,depth:10)");
            let m = verify(&body, 27. * PI * span);
            for (actual, k) in m.measurements().centroid.into_iter().zip([dx, dy, 0.]) {
                assert!((actual - k * 3.75 / span).abs() < 1e-7);
            }
            let step = export_step(&m).unwrap();
            let read = springrep::step::read(step.as_bytes(), "sector").unwrap();
            assert!(
                read.brep
                    .vertex_ids()
                    .any(|i| read.brep.vertex(i).point.norm() < 1e-10)
            );
        }
    }
}

#[test]
fn changing_convexity_chamfer() {
    use springrep::math::Vec3;
    let wedge = "sketch a on yz {p=polygon([[-5,0],[5,0],[5,6],[-5,6]])}
        sketch b on yz(8) {p=polygon([[-5,0],[5,0],[5,8],[-5,4]])}
        ramp=loft([a,b])
        sketch c on yz(-7) {p=rect(10,6,center:[0,3])}
        block=extrude(c,7)";
    for y in [-3, 3] {
        let body = format!("{wedge} bevel=chamfer(edges(near:[0,{y},6]),1.5)");
        // Slope m=y/20. The signed triangle area d²m/(2√(1+m²))
        // is odd, so independently check both setback rails after export.
        let model = verify(&body, 15. * 10. * 6.);
        let data = export_step(&model).unwrap();
        let read = springrep::step::read(data.as_bytes(), "transition").unwrap();
        let b = &read.brep;
        let on_edge = |p: Vec3| {
            b.edge_ids().any(|id| {
                let e = b.edge(id);
                let Some(c) = &e.curve else { return false };
                let (lo, hi) = e.range;
                c.eval(c.project(p, lo.min(hi), lo.max(hi))).dist(p) < 1e-7
            })
        };
        for y in [-4., -1., 0., 2., 4.] {
            let m: f64 = y / 20.;
            let x = 1.5 / m.hypot(1.);
            assert!(on_edge(Vec3::new(-1.5, y, 6.)));
            assert!(on_edge(Vec3::new(x, y, 6. + m * x)));
            assert!(!on_edge(Vec3::new(0., y, 6.)));
        }
    }
}

#[test]
fn near_edge_accepts_rounded_unambiguous_witness_and_rejects_ambiguous_or_far() {
    // Issue #201: exact radius 2.8538925 -> 6-decimal witness [0, -2.853892, 5] is 5e-7 mm off.
    let base = "sketch base_plan on xy { outline = rect(20, 20) }
        base = extrude(base_plan, 5)
        sketch bore_plan on xy(5) { outline = circle(d: 5.707785, center: [0, 0]) }
        bore = cut(bore_plan)";
    let r_bore = 5.707785 / 2.;
    let r_fil = 0.5_f64;
    // Quarter-torus ring volume removed around a circular hole rim of radius r_bore.
    let fillet_removed = 2. * PI * r_fil * r_fil * (1. - PI / 4.) * r_bore
        + PI * r_fil * r_fil * r_fil * (5. / 3. - PI / 2.);
    let expected = 20. * 20. * 5. - 5. * PI * r_bore * r_bore - fillet_removed;

    // 6-decimal witness (5e-7 mm off) and 4-decimal witness (9.25e-5 mm off) both resolve cleanly.
    for y in ["-2.853892", "-2.8538"] {
        verify(
            &format!("{base} rounds = fillet(edges(near: [0, {y}, 5]), 0.5)"),
            expected,
        );
    }

    // Rounded witness near a multi-edge vertex still fails as ambiguous.
    let amb = model(&format!(
        "{base} rounds = fillet(edges(near: [10.0000005, 10.0000005, 5]), 0.5)"
    ))
    .unwrap_err()
    .to_string();
    assert!(
        amb.contains("ambiguous edge"),
        "expected ambiguous edge, got: {amb}"
    );

    // Witness with `d < 1e-3`, `second > 1e-3`, and `second <= 10 * d + LINEAR` is rejected
    // as ambiguous (specifically exercising the 10x disambiguation margin near a corner).
    let near_corner_amb = model(&format!(
        "{base} rounds = fillet(edges(near: [10.0004, 9.9985, 5]), 0.5)"
    ))
    .unwrap_err()
    .to_string();
    assert!(
        near_corner_amb.contains("ambiguous edge"),
        "expected 10x-margin ambiguous edge, got: {near_corner_amb}"
    );

    // Exact midpoint between two parallel edges separated by 1e-3 mm is rejected as ambiguous.
    let thin_amb = model(
        "sketch s on xy { r = rect(10, 10) }
        a = extrude(s, 0.001)
        f = fillet(edges(near: [5, 0, 0.0005]), 0.0002)",
    )
    .unwrap_err()
    .to_string();
    assert!(
        thin_amb.contains("ambiguous edge"),
        "expected parallel-tie ambiguous edge, got: {thin_amb}"
    );

    // Witness 0.01 mm off the edge or far away still fails with `no edge`.
    for bad in ["[0, -2.863892, 5]", "[100, 100, 100]"] {
        let err = model(&format!("{base} rounds = fillet(edges(near: {bad}), 0.5)"))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("no edge"),
            "for {bad}, expected no edge, got: {err}"
        );
    }
}
