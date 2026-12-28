mod common;
use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn make(plane: &str, profile: &str, flags: &str) -> partup::Result<Model> {
    let source = format!(
        r#"partdown 2 part "Test" {{
        sketch plan on {plane} {{ outline = {profile} }}
        body = extrude(plan, 2{flags})
    }}"#
    );
    evaluate(&parse(&source)?, &Default::default())
}
fn close(x: f64, y: f64) {
    common::assert_close(x, y, 1e-7);
}
fn check(profile: &str, area: f64) -> Model {
    let m = make("xy", profile, "").unwrap();
    common::verify_step_volume(&m, area * 2., 1e-7);
    m
}
#[test]
fn signed_planes_and_symmetric_thickness() {
    for (plane, flag, dims, centroid) in [
        ("xy(4)", ", down: true", [6., 4., 2.], [3., 5., 3.]),
        ("xz(4)", ", both: true", [6., 2., 4.], [3., -4., 5.]),
        ("yz(-4)", "", [2., 6., 4.], [-3., 3., 5.]),
    ] {
        let m = make(plane, "rect(6,4, center: [3,5])", flag).unwrap();
        assert_eq!(m.dimensions(), dims);
        assert_eq!(m.measurements().centroid, centroid);
        let data = export_step(&m).unwrap();
        let brep = common::read_valid_step(&data);
        let mass = springrep::measure::mass_properties(&brep);
        for (actual, expected) in [mass.centre.x, mass.centre.y, mass.centre.z]
            .into_iter()
            .zip(centroid)
        {
            close(actual, expected);
        }
        #[cfg(feature = "ap242")]
        {
            let part = haecceity::step::read_step(data.as_bytes()).unwrap();
            let mass = part.solid_inertia(0).unwrap();
            for (actual, expected) in mass.centroid.into_iter().zip(centroid) {
                close(actual, expected)
            }
        }
    }
}
#[test]
fn curved_regions() {
    check("rect(10,4,corner:1)", 36. + PI);
    check(
        "polygon([[0,0],[4,0],[4,4],[0,4]],corner:[0,1,0,1])",
        14. + PI / 2.,
    );
    check("ngon(6,across:6)-circle(r:1)", 18. * 3f64.sqrt() - PI);
    check("slot(from:[-2,0],to:[2,0],width:2)", 8. + PI);
    let tapered = check(
        "slot(from:[0,0],to:[2,0],width:4,end_width:2)",
        3. * 3f64.sqrt() + 3. * PI,
    );
    assert_eq!(tapered.dimensions(), [5., 4., 2.]);
    check("stroke([[0,0],[0,3]],width:2)", 6. + PI);
    check(
        "stroke([2,0],arc([0,2],radius:2,way:ccw),width:1)",
        PI + PI / 4.,
    );
    check(
        "path([0,0],line([2,0]),arc([0,2],center:[0,0],way:ccw))",
        PI,
    );
    check("path([-1,0],arc([1,0],through:[0,1]))", PI / 2.);
}
#[test]
fn patterns_and_transforms() {
    let m = check(
        "move(mirror(turn(rect(4,2,center:[3,0]),90 deg),across:x),by:[1,2])",
        8.,
    );
    let center = m.measurements().centroid;
    close(center[0], 1.);
    close(center[1], -1.);
    for (pattern, n) in [
        ("spin(circle(d:1,center:[3,0]),count:4)", 4),
        ("repeat(circle(d:1),at:[[2,0],[-2,0]])", 2),
        (
            "repeat(circle(d:1),at:row(from:[-4,0],to:[4,0],count:3))",
            3,
        ),
        (
            "repeat(circle(d:1),at:grid(center:[0,0],count:[2,3],step:[2,2]))",
            6,
        ),
        (
            "repeat(circle(d:1),at:ring(center:[0,0],d:6,count:4,start:45 deg,step:90 deg))",
            4,
        ),
    ] {
        let m = check(pattern, n as f64 * PI / 4.);
        assert_eq!(m.measurements().solids, n);
        for n in &m.measurements().centroid[..2] {
            close(*n, 0.);
        }
    }
}
#[test]
fn booleans_and_references() {
    check("rect(6,4) & rect(4,6)", 16.);
    check("rect(6,4) + rect(4,6)", 32.);
    check(
        "rect(20,10) holes = repeat(circle(r:1),at:grid(center:[0,0],count:[2,2],step:[6,4])) result = outline - holes",
        200. - 4. * PI,
    );
}
#[test]
fn reject_unsupported_or_degenerate() {
    for p in [
        "circle(r:-2)",
        "rect(1,1,corner:2)",
        "polygon([[0,0],[2,2],[0,2],[2,0]])",
        "slot(from:[0,0],to:[0,0],width:1)",
        "path([0,0],arc([4,0],radius:1,way:cw))",
        "spin(rect(3,2),count:1025)",
        "rect(4,4)-rect(4,4)",
        "unknown + rect(3,3)",
        "rect(2,3) outline = circle(d:1)",
        "turn(rect(1,1),3 mm)",
        "rect(3,3) + typo()",
    ] {
        assert!(make("xy", p, "").is_err(), "{p}");
    }
    assert!(make("yz(1 deg)", "rect(6,4)", "").is_err());
    assert!(make("xy", "rect(6,4)", ", down:true,both:true").is_err());
}
#[cfg(feature = "ap242")]
#[test]
fn transformed_pmi() {
    let s = include_str!("../examples/mount.part")
        .replace("on xy", "on yz(7)")
        .replace("body.top", "body.end")
        .replace("body.bottom", "body.start");
    let m = evaluate(&parse(&s).unwrap(), &Default::default()).unwrap();
    assert_eq!(m.frames["mount"].origin, [17., 10., 0.]);
    assert_eq!(m.frames["bed"].z, [-1., 0., 0.]);
    let text = export_step(&m).unwrap();
    assert!(text.contains("AP242_MANAGED"));
    let defs = haecceity::step::read_part_definitions(text.as_bytes()).unwrap();
    let doc = haecceity::p21::Document::parse(text.into_bytes()).unwrap();
    assert!(haecceity::express::validate_document(&doc).is_empty());
    let read = haecceity::pmi::read(&doc, &defs).unwrap();
    assert!(read.findings.is_empty(), "{:?}", read.findings);
    assert_eq!(read.parts.len(), 1);
    assert_eq!(read.parts[0].datums.len(), 1);
    assert_eq!(read.parts[0].dimensions.len(), 1);
    assert_eq!(read.parts[0].tolerances.len(), 1);
}

#[test]
fn adjacent_rounds_can_consume_a_bevel() {
    // A unit round on a clipped 8 by 6 rectangle fits behind the bevel.
    let area = 48. - 1. + PI / 4.;
    for profile in [
        "polygon([[0,0],[8,0],[8,6],[0.1,6],[0,5.9]],corner:[0,0,0,1,1])",
        "polygon([[0.1,6],[8,6],[8,0],[0,0],[0,5.9]],corner:[1,0,0,0,1])",
    ] {
        check(profile, area);
    }
    // A longer bevel still has a straight section between the two arcs.
    check(
        "polygon([[0,0],[8,0],[8,6],[2,6],[0,4]],corner:[0,0,0,1,1])",
        46. - 2. * ((PI / 8.).tan() - PI / 8.),
    );
    assert!(
        make(
            "xy",
            "polygon([[0,0],[8,0],[8,6],[0.1,6],[0,5.9]],corner:[0,0,0,1,2])",
            ""
        )
        .is_err()
    );
}

#[test]
fn contact_at_one_vertex_preserves_both_islands() {
    let m = check(
        "polygon([[0,0],[3,0],[3,2],[5,2],[5,4],[3,4],[3,2],[0,2]],corner:[1,0,0,0,0,0,0,0])",
        10. - 1. + PI / 4.,
    );
    assert_eq!(m.measurements().solids, 2);
    for p in [
        "polygon([[0,0],[3,0],[3,2],[5,2],[5,4],[3,4],[3,2],[0,2]],corner:[0,0,1,0,0,0,0,0])",
        "polygon([[0,0],[4,0],[4,4],[0,4],[0,0],[2,1],[1,2]])",
    ] {
        assert!(make("xy", p, "").is_err(), "{p}");
    }
}
