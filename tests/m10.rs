mod common;
use partup::{compile_assembly, evaluate, parse};
const PAIR: &str = include_str!("../examples/pair.asm");
fn assembly(s: &str) -> partup::Result<partup::Assembly> {
    compile_assembly(s, std::path::Path::new("examples/pair.asm"))
}
fn model(src: &str) -> partup::Result<partup::Model> {
    evaluate(&parse(src)?, &Default::default())
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} vs {b}")
}
#[test]
fn placed_pair() {
    let pair = assembly(PAIR).unwrap();
    let m = &pair.measurements;
    assert_eq!(m.solids, 2);
    close(m.volume, 16.);
    for (a, b) in m.centroid.into_iter().zip([3., 1., 1.]) {
        close(a, b)
    }
    for (a, b) in m.dimensions.into_iter().zip([5., 5., 2.]) {
        close(a, b)
    }
    let step = pair.export_step().unwrap();
    let read = springrep::step::read(step.as_bytes(), "pair").unwrap();
    assert!(read.rejected.is_empty());
    let solids: Vec<_> = read.brep.solid_ids().collect();
    assert_eq!(solids.len(), 2);
    for id in solids {
        let single = springrep::boolean::solids_of(&read.brep, &[id]);
        assert!(springrep::check::check(&single).is_empty());
    }
    close(springrep::measure::volume(&read.brep), 16.);
    let longer = assembly(&PAIR.replace(
        "arm = part(\"link.part\")",
        "arm = part(\"link.part\", span: 6)",
    ))
    .unwrap();
    close(longer.measurements.volume, 20.);
}
#[test]
fn bad_assemblies() {
    for (a, b) in [
        ("at_z: 1", "at_z: 8"),
        ("hinge.z: 3", "hinge.z: 9"),
        ("hinge: 0", "other: 0"),
        ("link.part", "../link.part"),
        ("base.tip", "arm.tip"),
        ("arm.pivot", "arm.missing"),
        ("at: 90", "at: 100"),
    ] {
        assert!(assembly(&PAIR.replace(a, b)).is_err(), "{b}");
    }
}
#[test]
fn loft_shell() {
    let src = r#"partdown 2 part "Open box" {
sketch a on xy {p=rect(10,10)}
sketch b on xy(10) {p=rect(10,10)}
stock=loft([a,b])
open_box=shell(open:stock.start,wall:1)
}"#;
    let m = model(src).unwrap();
    let brep = common::verify_step_volume(&m, 424., 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
    assert!(model(&src.replace("wall:1", "wall:10")).is_err());
}
#[test]
fn rectangular_islands() {
    let src = r#"partdown 2 part "Tabs" {
sketch s on xy {a=rect(2,3) b=rect(2,3,center:[5,0])}
t=extrude(s,2)
}"#;
    let m = model(src).unwrap();
    let brep = common::verify_step_volume(&m, 24., 1e-6);
    assert_eq!(brep.solid_ids().count(), 2);
    assert_eq!(m.measurements().solids, 2);
}
#[test]
fn sampled_capsule() {
    let s = r#"partdown 2 part "Capsule" {
body=sculpt([limb([[0,0,0],[0,0,4]],d:[4,4])],blend:0,detail:0.25)
seam=cut(below:xy(0))
frame seat=place(seam.floor,at:[0,0])
}"#;
    let m = model(s).unwrap();
    let expected = std::f64::consts::PI * (16. + 16. / 3.);
    assert!((m.measurements().volume / expected - 1.).abs() < 0.03);
    assert_eq!(m.frames["seat"].z, [0., 0., -1.]);
    assert!(model(&s.replace("d:[4,4]", "d:[4]")).is_err());
    assert!(model(&s.replace("detail:0.25", "detail:0.00001")).is_err());
}

#[test]
fn static_pair_checks() {
    // The two links occupy [0,4] × [-1,1] × [0,1] and its translate.
    // At (7,6,0) the nearest edges are 3 and 4 mm apart along X and Y.
    for version in [2, 3] {
        let pair = |x: i32, y: i32, checks: &str| {
            assembly(&format!(
                r#"partdown {version}
        assembly "Rails" {{
            let gap=0.5 cm
            use a=part("link.part")
            use b=part("link.part")
            frame base=place(origin:[{x},{y},0],z:[0,0,1])
            joint first=fixed(world,a.pivot,same_way:true)
            joint second=fixed(base,b.pivot,same_way:true)
            {checks}
        }}"#
            ))
        };
        let empty = "check no_collisions(sweep:[])";
        pair(7, 6, empty).unwrap();
        assert!(
            pair(2, 0, empty)
                .err()
                .unwrap()
                .to_string()
                .contains("share material")
        );
        if version == 3 {
            assert!(
                pair(7, 6, "check no_collisions(sweep:[first])")
                    .err()
                    .unwrap()
                    .to_string()
                    .contains("requires a declared movable joint")
            );
        } else {
            assert!(
                pair(7, 6, "check no_collisions(sweep:[first])")
                    .err()
                    .unwrap()
                    .to_string()
                    .contains("requires an empty list")
            );
        }
        let clear = "check no_collisions() check clearance(b,a)>=gap";
        let good = pair(7, 6, clear).unwrap();
        close(good.measurements.volume, 16.);
        let read =
            springrep::step::read_part(good.export_step().unwrap().as_bytes(), "rails").unwrap();
        assert!(springrep::check::check(&read).is_empty());
        assert_eq!(read.solid_ids().count(), 2);
        assert!(
            pair(7, 6, "check clearance(a,b)>=5.001")
                .err()
                .unwrap()
                .to_string()
                .contains("clearance failed")
        );
        let contact = "check no_collisions() check clearance(a,b)>=0";
        pair(4, 0, contact).unwrap();
        assert!(pair(4, 0, "check clearance(a,b)>=0.1").is_err());
        for x in [0, 2] {
            pair(x, 0, "").unwrap();
            assert!(
                pair(x, 0, contact)
                    .err()
                    .unwrap()
                    .to_string()
                    .contains("a and b share material")
            );
            assert!(
                pair(x, 0, "check clearance(b,a)>=0")
                    .err()
                    .unwrap()
                    .to_string()
                    .contains("share material")
            );
        }
        for bad in [
            "clearance(a,a)>=1",
            "clearance(a,c)>=1",
            "clearance(a,b)>=-1",
            "clearance(a,b)>=1 deg",
            "clearance(a,b)>1",
            "no_collisions(a)",
            "unknown()",
        ] {
            assert!(pair(7, 6, &format!("check {bad}")).is_err(), "{bad}");
        }
    }
}

#[test]
fn collision_checks_use_placed_copies() {
    let src = r#"partdown 2 assembly "Array" {
        use links=part("link.part",copies:2)
        frame lift=place(origin:[0,0,3],z:[0,0,1])
        joint first=fixed(world,links[0].pivot,same_way:true)
        joint second=fixed(lift,links[1].pivot,same_way:true)
        check no_collisions()
        check clearance(links[0],links[1])>=2
    }"#;
    assembly(src).unwrap();
    assert!(
        assembly(&src.replace("0,0,3", "0,0,0.5"))
            .err()
            .unwrap()
            .to_string()
            .contains("links[0] and links[1]")
    );
}

#[test]
fn closed_shell_cavity_and_follower_tolerance() {
    // Closed shell succeeds when a valid cavity survives and fails when wall consumes it.
    let closed = r#"partdown 3 part "Hollow" {
        sketch s on xy { p = rect(10, 10) }
        body = extrude(s, 10)
        hollow = shell(wall: 1 mm)
    }"#;
    let m = model(closed).unwrap();
    let brep = common::verify_step_volume(&m, 1000. - 512., 1e-6);
    assert_eq!(brep.solid_ids().count(), 1);
    let collapsed = model(&closed.replace("wall: 1 mm", "wall: 5 mm")).unwrap_err();
    assert!(
        collapsed.to_string().contains("surviving cavity"),
        "unexpected error: {collapsed}"
    );

    // Follower joint accepts floating-point equivalent `at` within tolerance and rejects real mismatch.
    let follower_ok = r#"partdown 2 assembly "Follower" {
        use base = part("link.part")
        use mid = part("link.part")
        use tip = part("link.part")
        joint a = revolute(world, base.pivot, at: 100 / 3)
        joint b = revolute(base.tip, mid.pivot, follows: a, ratio: 0.3, at: 10)
        joint c = prismatic(mid.tip, tip.pivot, same_way: true, follows: b, per_turn: 36, at: 0.1 + 0.2 + 0.7)
    }"#;
    assembly(follower_ok).unwrap();
    let follower_bad = follower_ok.replace("at: 10", "at: 11");
    assert!(
        assembly(&follower_bad)
            .err()
            .unwrap()
            .to_string()
            .contains("inconsistent follower position")
    );
}
