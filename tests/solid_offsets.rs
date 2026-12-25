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
