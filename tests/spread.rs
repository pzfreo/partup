use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn model(body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "Panel" {{ {body} }}"#))?,
        &Default::default(),
    )
}

fn verify(m: &Model, volume: f64) {
    let data = export_step(m).unwrap();
    let step = springrep::step::read(data.as_bytes(), "panel").unwrap();
    assert!(step.rejected.is_empty());
    assert_eq!(step.brep.solid_ids().count(), 1);
    assert!(springrep::check::check(&step.brep).is_empty());
    for v in [
        m.measurements().volume,
        springrep::measure::volume(&step.brep),
    ] {
        assert!((v - volume).abs() < 1e-7, "{v} vs {volume}");
    }
}

const PANEL: &str = "sketch stock on xy { outline=rect(40,30) } plate=extrude(stock,6)";
const GRID: &str = "sketch mesh on xy(6) {
  field=rect(16,12,center:[2,1],corner:2)
  vents=repeat(ngon(6,across:2),at:spread(field,step:4,margin:1,stagger:true))
} open=cut(mesh,depth:6)";

#[test]
fn staggered_hexagons_remove_only_the_copies() {
    // Four, three, four. Each regular hexagon has unit apothem.
    let m = model(&format!("{PANEL} {GRID}")).unwrap();
    let removed = 11. * 2. * 3f64.sqrt() * 6.;
    verify(&m, 7200. - removed);
    let data = export_step(&m).unwrap();
    let b = springrep::step::read(data.as_bytes(), "vents")
        .unwrap()
        .brep;
    let dy = 2. * 3f64.sqrt();
    for (y, xs) in [
        (1. - dy, &[-4., 0., 4., 8.][..]),
        (1., &[-2., 2., 6.][..]),
        (1. + dy, &[-4., 0., 4., 8.][..]),
    ] {
        for &x in xs {
            let vertices = b
                .vertex_ids()
                .filter(|&id| {
                    let p = b.vertex(id).point;
                    (p.z - 6.).abs() < 1e-8
                        && ((p.x - x).hypot(p.y - y) - 2. / 3f64.sqrt()).abs() < 1e-8
                })
                .count();
            assert_eq!(vertices, 6);
        }
    }
    let c = m.measurements().centroid;
    assert!((c[0] + 2. * removed / (7200. - removed)).abs() < 1e-8);
    assert!((c[1] + removed / (7200. - removed)).abs() < 1e-8);
}

#[test]
fn rounded_field_clips_the_four_corner_centres() {
    let grid = GRID.replace("16,12", "14,14").replace("true", "false");
    verify(
        &model(&format!("{PANEL} {grid}")).unwrap(),
        7200. - 12. * 2. * 3f64.sqrt() * 6.,
    );
}

#[test]
fn spread_rejects_bad_fields_and_excessive_counts() {
    for grid in [
        GRID.replace("spread(field", "spread(missing"),
        GRID.replace("step:4", "step:0"),
        GRID.replace("step:4", "step:0.001"),
        GRID.replace("margin:1", "margin:-1"),
        GRID.replace("margin:1", "margin:7"),
        GRID.replace("true", "1"),
        GRID.replace("rect(16,12,center:[2,1],corner:2)", "circle(d:12)"),
    ] {
        assert!(model(&format!("{PANEL} {grid}")).is_err(), "{grid}");
    }
}

#[test]
fn disjoint_drill_seats_require_a_disk_at_each_position() {
    let wells = format!(
        "{PANEL} let pts=[[-7,2],[5,2]]
    sketch seats on xy(6) {{ pads=repeat(circle(r:3),at:pts) }}
    pockets=cut(seats,depth:2)"
    );
    let drill = "holes=hole(pockets.floor,at:pts,d:2)";
    let m = model(&format!(
        "{wells} {drill} frame axes=axis(holes,at:pockets.floor)"
    ))
    .unwrap();
    verify(&m, 7200. - 2. * PI * (9. * 2. + 4.));
    assert_eq!(m.frame_sets["axes"][1].origin, [5., 2., 4.]);
    for invalid in [
        "holes=hole(pockets.floor,at:[[0,0]],d:2)",
        "sketch s on pockets.floor { a=circle(r:1) } boss=extrude(s,1)",
    ] {
        assert!(
            model(&format!("{wells} {invalid}"))
                .unwrap_err()
                .to_string()
                .contains("ambiguous")
        );
    }
}

#[test]
fn row_endpoints_ring_phase_and_start_face_sink() {
    let m = model(&format!(
        "{PANEL}
    holes=hole(plate.start,at:row(from:[-8,9],to:[8,9],count:3),d:2,countersink_d:4)
    bolts=hole(plate.end,at:ring(center:[0,0],d:10,count:3,start:30 deg),d:2)
    frame row_axes=axis(holes,at:plate.start)
    frame ring_axes=axis(bolts,at:plate.end)"
    ))
    .unwrap();
    // One millimetre frustum from radius two to one, five millimetres of pilot.
    verify(&m, 7200. - 3. * PI * (7. / 3. + 5. + 6.));
    for x in [-8., 0., 8.] {
        assert!(
            m.frame_sets["row_axes"]
                .iter()
                .any(|f| f.origin == [x, -9., 0.])
        );
    }
    let x = 2.5 * 3f64.sqrt();
    for [u, v] in [[x, 2.5], [-x, 2.5], [0., -5.]] {
        assert!(
            m.frame_sets["ring_axes"]
                .iter()
                .any(|f| (f.origin[0] - u).hypot(f.origin[1] - v) < 1e-10)
        );
    }
}

#[test]
fn anchored_spread_clips_by_perpendicular_distance() {
    // Centres -7,-3,1,5 on each axis. Against x+y=0 the row at
    // x+y=-2 has clearance sqrt(2), leaving rows of 3, 2 and 1.
    let body = format!(
        "{PANEL}
        let triangle=formula(is:polygon([[-9,-9],[9,-9],[-9,9]]))
        sketch grid on xy(6) {{
            field=triangle()
            holes=repeat(circle(r:1),at:spread(field,step:4,margin:1.5,center:[1,1]))
        }}
        wells=cut(grid,depth:2)"
    );
    let removed = 6. * 2. * PI;
    for anchor in ["[1,1]", "[13,-11]"] {
        let m = model(&body.replace("[1,1]", anchor)).unwrap();
        verify(&m, 7200. - removed);
        for c in &m.measurements().centroid[..2] {
            assert!((*c - (13. / 3.) * removed / (7200. - removed)).abs() < 1e-8);
        }
    }
    for bad in [
        body.replace("step:4", "step:0.0001"),
        body.replace("margin:1.5", "margin:-1"),
        body.replace("margin:1.5", "margin:20"),
        body.replace("field=triangle()", "field=circle(r:8)"),
    ] {
        assert!(model(&bad).is_err());
    }
}
