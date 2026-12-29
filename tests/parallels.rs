use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn model(body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "Fixture" {{ {body} }}"#))?,
        &Default::default(),
    )
}
fn close(x: f64, y: f64) {
    assert!((x - y).abs() < 1e-6, "{x} vs {y}");
}
fn check(body: &str, volume: f64) {
    let m = model(body).unwrap();
    close(m.measurements().volume, volume);
    let step = export_step(&m).unwrap();
    let read = springrep::step::read(step.as_bytes(), "roundtrip").unwrap();
    assert!(read.rejected.is_empty());
    assert_eq!(read.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&read.brep).is_empty());
    close(springrep::measure::volume(&read.brep), volume);
}

#[test]
fn shell_witness() {
    let housing = |selector: &str| {
        format!(
            "sketch p on xy(1) {{ r=rect(10,8) }} pad=extrude(p,6) cup=shell(open:{selector},wall:1)"
        )
    };
    check(&housing("pad.near([5,0,4])"), 480. - 9. * 6. * 4.);
    check(&housing("pad.near([5,0,4])+pad.top"), 480. - 9. * 6. * 5.);
    for invalid in [
        "pad.near([5,4,4])",
        "pad.near([5,5,4])",
        "pad.near([5,0,4])+pad.right",
    ] {
        assert!(model(&housing(invalid)).is_err());
    }
}

#[test]
fn uniform_cone_wall() {
    let volume = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
    // 3:4 slope makes the normal-to-radial conversion 5/4.
    let stock =
        "sketch a on xy { r=circle(r:6) } sketch b on xy(4) { t=circle(r:3) } body=loft([a,b])";
    for (cap, lower, upper) in [("top", 5.25, 3.), ("bottom", 6., 3.75)] {
        check(
            &format!("{stock} cup=shell(open:body.{cap},wall:1)"),
            volume(6., 3., 4.) - volume(lower - 1.25, upper - 1.25, 3.),
        );
    }
}

#[test]
fn redundant_bevels() {
    // Both clipped corners have positive clearance after a unit inset.
    let stock = "sketch p on xy { a=path([0,0],line([12,0]),line([12,5.75]),line([11.75,6]),line([0.25,6]),line([0,5.75])) b=offset(a,-1) } solid=extrude(p,2)";
    check(stock, 10. * 4. * 2.);
    assert!(model(&stock.replace("a,-1", "a,-4")).is_err());
}

#[test]
fn vanished_internal_round() {
    // 8 by 7 less a 4 by 4 corner. The five convex quarter disks are
    // disjoint. One square of the two advancing strips overlaps.
    for d in [1., 1.5] {
        check(
            &format!(
                "sketch p on xy {{ a=path([0,0],line([8,0]),line([8,3]),line([5,3]),arc([4,4],through:[4.292893218813452,3.292893218813452]),line([4,7]),line([0,7])) b=offset(a,{d}) }} solid=extrude(p,2)"
            ),
            2. * (40. + 30. * d + (5. * PI / 4. - 1.) * d * d),
        );
    }
}

#[test]
fn elliptic_parallels() {
    let (a, b) = (5., 3.);
    // Midpoint quadrature of speed over a full period, independent of
    // the piecewise polynomial representation of an offset.
    let dt = 2. * PI / 4096.;
    let length: f64 = (0..4096)
        .map(|i| {
            let (s, c) = ((i as f64 + 0.5) * dt).sin_cos();
            (a * s).hypot(b * c) * dt
        })
        .sum();
    let area = PI * a * b;
    check(
        "sketch p on xy { e=ellipse(10,6) rim=offset(e,-0.5) } body=extrude(p,2)",
        2. * (area - length / 2. + PI / 4.),
    );
    check(
        "sketch p on xy { e=ellipse(10,6) } body=extrude(p,1,draft:45 deg)",
        area - length / 2. + PI / 3.,
    );
    assert!(
        model("sketch p on xy { e=ellipse(10,6) rim=offset(e,-2) } body=extrude(p,2)").is_err()
    );
}

#[test]
fn clipped_corner_ball_network() {
    // Unit-radius core inside a 10 cube. The four shifted upper planes
    // remove a tetrahedron of leg sqrt(3). Vertex cones tile an octant.
    let l = 9.;
    let d = 3_f64.sqrt();
    let core = l * l * l - d * d * d / 6.;
    let flats = 3. * (l * l - d * d / 2.) + d * d * d / 2.;
    let sectors = 3. * (l - d) * PI / 4. + 3. * 2_f64.sqrt() * d * (1. / d).acos() / 2.;
    check("sketch p on xy { r=rect(10,10,center:[5,5]) } block=extrude(p,10)
        sketch q on place(origin:[9,9,9],z:[-1,-1,-1],x:[1,-1,0]) { r=rect(40,40) }
        clip=cut(q,depth:8)
        round=fillet(edges(near:[3,10,10])+edges(near:[10,3,10])+edges(near:[10,10,3])+edges(near:[10,9,8])+edges(near:[8,10,9])+edges(near:[9,8,10]),1)",
        core+flats+sectors+PI/6.);
}

#[test]
fn shoulder_reflection() {
    // Two abutting 2-section lofts form a cylinder on one side of z=0 and a slanted frustum
    // on the other, meeting at a sharp shoulder. Swapping ends reflects the cut and tangent ball.
    let side = |lower, upper| {
        let m = model(&format!(
            "sketch p on xy(-1) {{ r=rect(12,10) }} plate=extrude(p,2)
            sketch a on xy(-2) {{ c={lower} }}
            sketch b on xy {{ c=circle(r:2,center:[1,1]) }}
            sketch c on xy(2) {{ rim={upper} }}
            hole1=cut(loft:[a,b])
            hole2=cut(loft:[b,c])
            round=fillet(edges(near:[-0.2,-0.6,0]),0.25)"
        ))
        .unwrap();
        assert_eq!(m.measurements().solids, 1);
        m.measurements()
    };
    let big = "circle(r:2,center:[1,1])";
    let small = "circle(r:1)";
    let a = side(big, small);
    let b = side(small, big);
    close(a.volume, b.volume);
    close(a.centroid[0], b.centroid[0]);
    close(a.centroid[1], b.centroid[1]);
    close(a.centroid[2], -b.centroid[2]);
}

#[test]
fn shell_witness_on_curved_trims() {
    let cup = |pt: &str| {
        format!(
            "sketch p on xy {{ r=rect(18,12,corner:4) }} pad=extrude(p,7) cup=shell(open:pad.near([{pt}]),wall:1)"
        )
    };
    let area = |w: f64, d: f64, r: f64| w * d - (4. - std::f64::consts::PI) * r * r;
    // (8,4.5) is inside the arc at (5,2) but beyond its chord.
    for pt in ["0,0,7", "8,4.5,7", "-8,-4.5,7", "0,0,0"] {
        check(&cup(pt), 7. * area(18., 12., 4.) - 6. * area(16., 10., 3.));
    }
    for pt in ["7.4,5.2,7", "8,5,7", "9,2,7", "0,0,6.99"] {
        assert!(model(&cup(pt)).is_err(), "{pt}");
    }
    let disk = "sketch s on xy {r=circle(r:5)} stock=extrude(s,8) cup=shell(open:stock.near([0,0,8]),wall:1)";
    check(disk, (25. * 8. - 16. * 7.) * std::f64::consts::PI);
    assert!(
        model(&disk.replace("r=circle(r:5)", "r=circle(r:5)-circle(r:2)"))
            .unwrap_err()
            .to_string()
            .contains("missing planar shell opening")
    );
}

#[test]
fn shell_witness_on_bored_and_finished_caps() {
    let bored = "sketch p on xy { area=rect(24,18)-circle(r:3) }
        blank=extrude(p,8) tray=shell(open:blank.near([7,0,8]),wall:2)";
    check(
        bored,
        8. * (24. * 18. - 9. * PI) - 6. * (20. * 14. - 25. * PI),
    );
    for pt in ["0,0,8", "3,0,8", "12,0,8"] {
        assert!(model(&bored.replace("7,0,8", pt)).is_err());
    }
    let rounded = "sketch p on xy { area=rect(24,18) }
        blank=extrude(p,8) corners=fillet(edges(blank,vertical),3)
        tray=shell(open:corners.near([0,0,8]),wall:2)";
    check(
        rounded,
        8. * (24. * 18. - 9. * (4. - PI)) - 6. * (20. * 14. - (4. - PI)),
    );
    for pt in ["12,9,8", "12,6,8", "0,0,7"] {
        assert!(model(&rounded.replace("0,0,8", pt)).is_err());
    }
}

#[test]
fn exact_tangent_sweeps_omit_zero_length_legs() {
    let path = |start: f64, x: f64, dz: f64, r: f64| {
        format!(
            "sketch p on xy {{ disk=circle(r:0.75) }}
        tube1=sweep(p,along:[[0,0,0],[0,0,{start}],[{x},0,{}]],bend:{r})",
            start + dz
        )
    };
    // Outgoing direction (3,0,4)/5 has tan(theta/2) = 1/3.
    let arc = 15. * 3_f64.atan2(4.);
    for (body, length) in [
        (path(12., 3., 4., 15.), 7. + arc),
        (path(12., 6., 8., 15.), 12. + arc),
        (path(5., 3., 4., 15.), arc),
        (path(7., 7., 0., 7.), 7. * PI / 2.),
    ] {
        check(&body, PI * 0.75 * 0.75 * length);
    }
    for bad in [
        path(12., 3., 4., 15.001),
        path(4.99, 3., 4., 15.),
        path(7., 6.99, 0., 7.),
    ] {
        assert!(model(&bad).is_err());
    }
}
