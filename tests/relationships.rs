use partup::{Relationship, compile_assembly};
use std::{fs, path::Path};

#[test]
fn threaded_intent_survives_nesting_without_cutting() {
    let pair = include_str!("../examples/pair.asm");
    let path = Path::new("examples/pair.asm");
    let src = pair.replace('}', "fit fastening = threaded(arm, base) }");
    let a = compile_assembly(&src, path).unwrap();
    assert_eq!(
        a.relationships["fastening"],
        Relationship::Threaded {
            fastener: "arm".into(),
            recipient: "base".into()
        }
    );
    assert!((a.measurements.volume - 2. * 4. * 2. * 1.).abs() < 1e-8);
    for invalid in ["arm, absent", "arm, arm", "arm.tip, base", "arm[1], base"] {
        assert!(compile_assembly(&src.replace("arm, base", invalid), path).is_err());
    }
    let d = temp("fit");
    fs::write(d.join("child.asm"), src).unwrap();
    fs::copy("examples/link.part", d.join("link.part")).unwrap();
    let top = r#"partdown 2 assembly "Parent" { use sub = assembly("child.asm") }"#;
    fs::write(d.join("top.asm"), top).unwrap();
    let a = compile_assembly(top, &d.join("top.asm")).unwrap();
    assert_eq!(
        a.relationships["sub.fastening"],
        Relationship::Threaded {
            fastener: "sub.arm".into(),
            recipient: "sub.base".into()
        }
    );
    fs::remove_dir_all(d).unwrap();
}

fn temp(name: &str) -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("partup-{name}-{}", std::process::id()));
    fs::create_dir_all(&d).unwrap();
    d
}

#[test]
fn static_pin_in_finite_slot() {
    let d = temp("slot");
    fs::write(d.join("plate.part"),r#"partdown 2 part "Plate" {
        sketch s on xy { blank=rect(24,12) void_slot=slot(from:[-5,0],to:[5,0],width:4) outline=blank-void_slot }
        body=extrude(s,3)
        frame track=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
    }"#).unwrap();
    fs::write(
        d.join("pin.part"),
        r#"partdown 2 part "Pin" {
        param radius:length=1.5 in 1..3 "Radius"
        sketch s on xy { disk=circle(r:radius) }
        body=extrude(s,4)
        frame axis_ref=place(origin:[0,0,0],z:[0,0,1],x:[1,0,0])
    }"#,
    )
    .unwrap();
    let src = r#"partdown 2 assembly "Slide" {
        use rail=part("plate.part")
        use peg=part("pin.part")
        joint drive=fixed(rail.track,peg.axis_ref,same_way:true,offset_a:place(origin:[5.5,0,0],z:[0,0,1],x:[1,0,0]))
        close guide=pin_slot(rail.track,peg.axis_ref,same_way:true)
    }"#;
    let path = d.join("slide.asm");
    fs::write(&path, src).unwrap();
    let run = |s: &str| compile_assembly(s, &path);
    let a = run(src).unwrap();
    let pi = std::f64::consts::PI;
    assert!(
        (a.measurements.volume - ((24. * 12. - 10. * 4. - 4. * pi) * 3. + 9. * pi)).abs() < 1e-7
    );
    assert_eq!(
        a.relationships["guide"],
        Relationship::PinSlot {
            slot: "rail.track".into(),
            pin: "peg.axis_ref".into(),
            same_way: true
        }
    );
    for x in ["0", "-5.5", "4"] {
        run(&src.replace("5.5", x)).unwrap();
    }
    for (from, to, why) in [
        ("5.5,0,0", "5.5001,0,0", "travel"),
        ("5.5,0,0", "-5.6,0,0", "travel"),
        ("5.5,0,0", "0,0.1,0", "centreline"),
        ("5.5,0,0", "0,0,3", "engagement"),
        ("same_way:true)", "same_way:false)", "direction"),
        (
            "peg.axis_ref,same_way:true)",
            "peg.missing,same_way:true)",
            "missing frame",
        ),
        ("\"pin.part\"", "\"pin.part\",radius:2.1", "width"),
    ] {
        let err = run(&src.replace(from, to)).err().expect(why);
        assert!(err.contains(why), "{err}");
    }
    let flipped = src
        .replace("5.5,0,0", "0,0,3")
        .replace("same_way:true", "same_way:false");
    run(&flipped).unwrap();
    let disconnected = src
        .lines()
        .filter(|line| !line.contains("joint drive"))
        .collect::<Vec<_>>()
        .join("\n");
    assert!(run(&disconnected).err().unwrap().contains("disconnected"));
    let plate = fs::read_to_string(d.join("plate.part")).unwrap();
    fs::write(
        d.join("plate.part"),
        plate.replace("x:[1,0,0]", "x:[0,1,0]"),
    )
    .unwrap();
    assert!(run(src).err().unwrap().contains("through slot"));
    fs::remove_dir_all(d).unwrap();
}

#[test]
fn named_motor_preserves_revolute_pose() {
    let src = r#"partdown 2 assembly "Pivot" {
        use hub=part("link.part")
        use lever=part("link.part")
        joint crank=revolute(hub.tip,lever.pivot,same_way:true,at:90 deg,motor:hub)
    }"#;
    let path = Path::new("examples/pair.asm");
    let run = |s: &str| compile_assembly(s, path);
    let driven = run(src).unwrap();
    let passive = run(&src.replace(",motor:hub", "")).unwrap();
    assert_eq!(
        driven.relationships["crank"],
        Relationship::Motor {
            drive: "hub".into(),
            driven: "lever".into()
        }
    );
    assert_eq!(driven.frames, passive.frames);
    for (v, expected) in driven.frames["lever.tip"].origin.iter().zip([4., 4., 0.]) {
        assert!((v - expected).abs() < 1e-8);
    }
    for bad in ["lever", "missing", "hub,motor:hub"] {
        assert!(run(&src.replace("motor:hub", &format!("motor:{bad}"))).is_err());
    }
    assert!(run(&src.replace("revolute", "fixed").replace(",at:90 deg", "")).is_err());
}
