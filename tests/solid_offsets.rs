use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};
#[test]
fn world_copies() {
    let src = "partdown 2 part \"Steps\" { sketch s on xy { p=rect(2,3) } stock=extrude(s,4) row=repeat(stock,at:[[0,0,0],[6,1,2],[-7,2,4]]) }";
    for source in [src.to_string(), src.replace("[0,0,0],", "")] {
        let m = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        let b = step::read_part(export_step(&m).unwrap().as_bytes(), "offsets").unwrap();
        assert!(check::check(&b).is_empty());
        assert_eq!(b.solid_ids().count(), 3);
        assert!((measure::volume(&b) - 72.).abs() < 1e-7);
        let bb = measure::bbox(&b);
        assert_eq!([bb.min.x, bb.max.x, bb.min.z, bb.max.z], [-8., 7., 0., 8.]);
    }
    let dup = src.replace("[-7,2,4]", "[6,1,2]");
    assert!(evaluate(&parse(&dup).unwrap(), &Default::default()).is_err());
}

#[test]
fn named_world_copies() {
    use std::f64::consts::PI;

    // Partdown 3 named 3D point list including explicit [0, 0, 0] seed identity.
    let v3 = r#"
partdown 3
part "NamedRepeat" {
  let points = [[0 mm, 0, 0], [10 mm, 0, 0]]
  sketch plan on xy { outline = circle(d: 4) }
  body = extrude(plan, 5)
  result = repeat(body, at: points)
}
"#;
    let m = evaluate(&parse(v3).unwrap(), &Default::default()).unwrap();
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "named_v3").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 2);
    assert!((measure::volume(&b) - 40. * PI).abs() < 1e-6);
    let bb = measure::bbox(&b);
    assert!((bb.min.x - (-2.)).abs() < 1e-6);
    assert!((bb.max.x - 12.).abs() < 1e-6);

    // Partdown 2 named 3D point list without [0, 0, 0] preserves seed + both offsets.
    let v2 = r#"
partdown 2
part "NamedRepeatV2" {
  let offsets = [[6, 1, 2], [-7, 2, 4]]
  sketch s on xy { p = rect(2, 3) }
  stock = extrude(s, 4)
  row = repeat(stock, at: offsets)
}
"#;
    let m2 = evaluate(&parse(v2).unwrap(), &Default::default()).unwrap();
    let b2 = step::read_part(export_step(&m2).unwrap().as_bytes(), "named_v2").unwrap();
    assert!(check::check(&b2).is_empty());
    assert_eq!(b2.solid_ids().count(), 3);
    assert!((measure::volume(&b2) - 72.).abs() < 1e-7);

    // Negative controls: unknown name, duplicate offset, and identity-only list.
    for bad in [
        v3.replace("at: points", "at: missing"),
        v3.replace("[10 mm, 0, 0]", "[0 mm, 0, 0]"),
        v3.replace("[[0 mm, 0, 0], [10 mm, 0, 0]]", "[[0 mm, 0, 0]]"),
    ] {
        assert!(evaluate(&parse(&bad).unwrap(), &Default::default()).is_err());
    }

    // 256-entry boundary: 256 offsets without [0,0,0] -> 256 non-identity copies (>= 256 -> err);
    // 257 entries with [0,0,0] -> exceeds 256 limit -> err;
    // IncrementalCache invalidates when a named world-point value changes.
    let pts_256_no_zero: Vec<String> = (1..=256).map(|i| format!("[{}, 0, 0]", i * 5)).collect();
    let over_no_zero = format!(
        "partdown 3 part \"Limit\" {{ let pts = [{}] sketch s on xy {{ p = rect(1, 1) }} b = extrude(s, 1) r = repeat(b, at: pts) }}",
        pts_256_no_zero.join(", ")
    );
    assert!(evaluate(&parse(&over_no_zero).unwrap(), &Default::default()).is_err());

    let pts_257: Vec<String> = (0..=256).map(|i| format!("[{}, 0, 0]", i * 5)).collect();
    let over_257 = format!(
        "partdown 3 part \"Limit\" {{ let pts = [{}] sketch s on xy {{ p = rect(1, 1) }} b = extrude(s, 1) r = repeat(b, at: pts) }}",
        pts_257.join(", ")
    );
    assert!(evaluate(&parse(&over_257).unwrap(), &Default::default()).is_err());

    let mut cache = partup::IncrementalCache::default();
    let a1 = parse(v3).unwrap();
    let a2 = parse(&v3.replace("[10 mm, 0, 0]", "[15 mm, 0, 0]")).unwrap();
    let c1 = cache.compile(&a1, &Default::default()).unwrap();
    let c2 = cache.compile(&a2, &Default::default()).unwrap();
    assert!((c1.model().measurements().bbox_max[0] - 12.).abs() < 1e-6);
    assert!((c2.model().measurements().bbox_max[0] - 17.).abs() < 1e-6);
}
