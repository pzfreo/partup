use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
use std::f64::consts::PI;
fn solid(version: u8, body: &str) -> partup::Result<Brep> {
    let src = format!("partdown {version} part \"Control\" {{ {body} }}");
    let model = evaluate(&parse(&src)?, &Default::default())?;
    let b = step::read_part(export_step(&model).unwrap().as_bytes(), "control").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    Ok(b)
}
fn volume(b: &Brep, v: f64) {
    assert!(
        (measure::volume(b) - v).abs() < 1e-7,
        "{} vs {v}",
        measure::volume(b)
    );
}
fn on(b: &Brep, p: [f64; 3]) {
    assert!(
        measure::face_at(b, Vec3::new(p[0], p[1], p[2])).unwrap().1 < LINEAR,
        "{p:?}"
    );
}
#[test]
fn crossing_or_touch() {
    let make = |path: &str| {
        solid(
            2,
            &format!("sketch a on xy {{p=path([0,0],line([6,0]),{path})}} stock=extrude(a,3)"),
        )
        .err()
        .unwrap()
    };
    // Diagonals of a 6 by 4 rectangle cross at their common midpoint.
    assert!(
        make("line([0,4]),line([6,4])")
            .to_string()
            .contains("invalid input: the region crosses itself near (3.000000, 2.000000)")
    );
    for y in ["0", "0.00000001"] {
        let e = make(&format!("line([6,4]),line([3,{y}]),line([0,4])"));
        assert!(e.to_string().contains("unsupported:"), "{e}");
    }
    let b = solid(
        2,
        "sketch a on xy {p=path([0,0],line([6,0]),line([6,4]),line([0,4]))} stock=extrude(a,3)",
    )
    .unwrap();
    volume(&b, 72.);
    assert!((measure::area(&b) - 108.).abs() < 1e-7);
}
#[test]
fn inward_and_start() {
    let cup = solid(
        2,
        "sketch a on xy {p=rect(16,12)} block=extrude(a,9) cup=shell(open:block.top,wall:2)",
    )
    .unwrap();
    volume(&cup, 16. * 12. * 9. - 12. * 8. * 7.);
    for p in [[0., 0., 2.], [6., 0., 7.], [0., 4., 6.], [7., 0., 9.]] {
        on(&cup, p);
    }
    let rim=solid(2,"sketch a on xy {p=circle(r:6)} pin=extrude(a,8) bevel=chamfer(edges(pin.start,pin.sides),1)").unwrap();
    volume(&rim, PI * (7. * 36. + (25. + 30. + 36.) / 3.));
    for p in [[5.5, 0., 0.5], [6., 0., 7.5]] {
        on(&rim, p);
    }
}
#[test]
fn boss_foot() {
    let b=solid(2,"sketch a on xy {p=rect(40,32)} plate=extrude(a,6) sketch b on xy(6) {q=circle(r:7)} boss=extrude(b,9) root=fillet(edges(near:[0,7,6]),2) rim=fillet(edges(near:[0,16,6]),3)").unwrap();
    let d = 2f64.sqrt();
    on(&b, [0., 9. - d, 8. - d]);
    on(&b, [0., 13. + 3. / d, 3. + 3. / d]);
}
#[test]
fn v3_flutes() {
    // Disk overlap of two circles of radii 10 and 2 at centre distance 10.
    let b=solid(3,"sketch a on xy {p=circle(r:10)} blank=extrude(a,4) sketch b on xy(4) {q=circle(r:2,center:[10,0])} flute=cut(b,depth:4) rest=spin(flute,count:6,about:z)").unwrap();
    let lens = 100. * 0.98f64.acos() + 4. * 0.1f64.acos() - 2. * 99f64.sqrt();
    volume(&b, 4. * (100. * PI - 6. * lens));
    for i in 0..6 {
        let a = i as f64 * PI / 3.;
        on(&b, [8. * a.cos(), 8. * a.sin(), 2.]);
    }
}
#[test]
fn v3_grid_and_strokes() {
    let b=solid(3,"sketch a on xy {p=rect(22,18)} plate=extrude(a,2) holes=hole(plate.top,at:grid(center:[2,1],count:[2,2],step:[10,6]),d:2)").unwrap();
    volume(&b, 2. * (396. - 4. * PI));
    for x in [-3., 7.] {
        for y in [-2., 4.] {
            on(&b, [x + 1., y, 1.]);
        }
    }
    let slot = solid(
        3,
        "sketch a on xy {p=stroke([[0,0],[0,7]],width:2)} pin=extrude(a,3)",
    )
    .unwrap();
    volume(&slot, 3. * (14. + PI));
    on(&slot, [0., -1., 1.]);
    on(&slot, [0., 8., 1.]);
    let arc = solid(
        3,
        "sketch a on xy {p=stroke([6,1],arc([1,6],through:[4,5]),width:2)} ring=extrude(a,2)",
    )
    .unwrap();
    volume(&arc, 2. * (5. * PI + PI));
    on(&arc, [3.4, 4.2, 1.]);
    on(&arc, [4.6, 5.8, 1.]);
}

// Before trimming, the two independently constructed rounds meet the
// plate on a circle of radius 9 and a line at y=8. This tests their
// common contact locus without assuming a particular transition patch.
#[test]
fn intersecting_contact_loci() {
    let plate = "sketch a on xy {p=rect(36,22)} plate=extrude(a,6)";
    let root=solid(2,&format!("{plate} sketch b on xy(6) {{q=circle(r:7)}} boss=extrude(b,9) root=fillet(edges(near:[0,7,6]),2)")).unwrap();
    let rim = solid(2, &format!("{plate} rim=fillet(edges(near:[0,11,6]),3)")).unwrap();
    for x in [-17f64.sqrt(), 17f64.sqrt()] {
        for b in [&root, &rim] {
            let (_, d) = measure::edge_at(b, Vec3::new(x, 8., 6.)).unwrap();
            assert!(d < LINEAR);
        }
    }
}
#[test]
fn v3_straight_wall_dimensions() {
    // Construct the straight wall explicitly, with no bend allowance.
    // Thickness 2 inside the footprint, total height 9, inset 4 per end.
    let b=solid(3,"sketch a on xy {p=rect(28,20)} base=extrude(a,2) sketch s on xy(2) {q=rect(2,12,center:[13,0])} wall=extrude(s,7)").unwrap();
    volume(&b, 28. * 20. * 2. + 2. * 12. * 7.);
    for x in [12., 14.] {
        for y in [-6., 6.] {
            assert!(
                b.vertex_ids()
                    .any(|id| b.vertex(id).point.dist(Vec3::new(x, y, 9.)) < LINEAR)
            );
        }
    }
}

#[test]
fn circular_crossings_and_retraces() {
    let test = |path: &str| {
        solid(
            2,
            &format!("sketch a on xy {{p=path({path})}} stock=extrude(a,2)"),
        )
    };
    // A horizontal chord at height 3 on a radius-5 semicircle
    // intersects at x = ±4. The vertical sides are outside the disk.
    for path in [
        "[-5,0],arc([5,0],through:[0,5]),line([6,3]),line([-6,3])",
        "[-6,3],line([6,3]),line([5,0]),arc([-5,0],through:[0,5])",
    ] {
        let e = test(path).err().unwrap();
        assert!(
            e.to_string().contains("invalid input:")
                && e.to_string().contains("4.000000, 3.000000"),
            "{e}"
        );
    }
    for height in ["5", "4.99999999"] {
        let e = test(&format!(
            "[-5,0],arc([5,0],through:[0,5]),line([6,{height}]),line([-6,{height}])"
        ))
        .err()
        .unwrap();
        assert!(e.to_string().contains("unsupported:"), "{e}");
    }
    // Close carriers that share endpoints need not overlap.
    let near = test("[2,-7],arc([2,5],through:[8,-1]),arc([2,-7],through:[8.00000001,-1]),arc([2,5],through:[7.99999999,-1])")
        .err()
        .unwrap();
    assert!(near.to_string().contains("unsupported:"), "{near}");
    // Three traversals of the right semicircle straddle the angle seam.
    let e = test(
        "[2,-7],arc([2,5],through:[8,-1]),arc([2,-7],through:[8,-1]),arc([2,5],through:[8,-1])",
    )
    .err()
    .unwrap();
    assert!(e.to_string().contains("invalid input:"), "{e}");
    volume(
        &test("[2,-7],arc([2,5],through:[8,-1]),arc([2,-7],through:[-4,-1])").unwrap(),
        72. * PI,
    );
    let simple = test("[-5,0],arc([5,0],through:[0,-5]),line([6,3]),line([-6,3])").unwrap();
    volume(&simple, 66. + 25. * PI);
}

#[test]
fn decimal_tangent_endpoint() {
    // A 4:3 right triangle gives tan(theta/2)=1/2. The centred
    // rectangular section has area 0.48 and inner radius 0.7.
    for (z, end) in [("3.1", "3.4"), ("3.4", "3.7")] {
        let rail = |radius: &str| {
            solid(
                2,
                &format!(
                    "sketch s on xy {{p=rect(0.6,0.8)}} elbow=sweep(s,along:[[0,0,0],[0,0,{z}],[-0.4,0,{end}]],bend:{radius})"
                ),
            )
        };
        let length = z.parse::<f64>().unwrap() - 0.5 + 4_f64.atan2(3.);
        volume(&rail("1").unwrap(), 0.48 * length);
        assert!(
            rail("1.0000000001")
                .err()
                .unwrap()
                .to_string()
                .contains("exceeds straight run")
        );
        let r = 0.99;
        volume(
            &rail("0.99").unwrap(),
            0.48 * (z.parse::<f64>().unwrap() + 0.5 - r + r * 4_f64.atan2(3.)),
        );
    }
}

#[test]
fn crossing_distinct_circles() {
    // Radii 5 around (0,+/-3) intersect at (+/-4,0). Only +4 is
    // shared by construction. Reversing the loop must not change the proof.
    for sign in [-1, 1] {
        let e=solid(2,&format!("sketch s on xy {{p=path([4,0],arc([-3,{}],through:[0,{}]),arc([-3,{}],through:[-3.5,0]),arc([4,0],through:[0,{}]))}} block=extrude(s,3)",-sign,8*sign,sign,-8*sign)).err().unwrap();
        assert!(
            e.to_string()
                .contains("invalid input: the region crosses itself near (-4.000000,"),
            "{e}"
        );
    }
}

#[test]
fn shallow_arcs_must_change_sides() {
    // The centres are (a, ±2a) from the 6-8-10 endpoints. Subtract
    // squared distances at the upper witness and start to obtain a.
    let classify = |y: f64| {
        let path = format!(
            "path([10,0],arc([-6,-8],through:[0,{y}]),arc([-6,8],through:[-10,0]),arc([10,0],through:[0,-{y}]))"
        );
        solid(2, &format!("sketch s on xy {{p={path}}} body=extrude(s,1)"))
            .err()
            .unwrap()
    };
    let y = 9.999998;
    let a = (100. - y * y) / (2. * (10. + 2. * y));
    let e = classify(y);
    assert!(
        e.to_string().contains(&format!(
            "invalid input: the region crosses itself near ({:.6},",
            2. * a - 10.
        )),
        "{e}"
    );
    let unresolved = classify(9.999999999);
    assert!(
        unresolved.to_string().contains("unsupported:"),
        "{unresolved}"
    );
}
