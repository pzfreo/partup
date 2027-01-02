use partup::{compile, parse};

fn source(version: u8, body: &str) -> String {
    format!(
        r#"partdown {version} part "List reflection" {{
        sketch a on xy {{ p=rect(2,3,center:[3,0]) }}
        block=extrude(a,4)
        sketch b on xy {{ p=rect(1,2,center:[6.5,0]) }}
        pin=extrude(b,3)
        {body}
    }}"#
    )
}

#[test]
fn mirror_list_disjoint_boxes() {
    for version in [2, 3] {
        let part = compile(
            &parse(&source(version, "reflected=mirror([block,pin], across:yz)")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        let m = part.model().measurements();
        // Two original boxes and two reflections: 2*(2*3*4 + 1*2*3) = 60.
        // Original X intervals [2,4] and [6,7] reflect to [-4,-2] and [-7,-6].
        assert_eq!(m.solids, 4);
        assert!((m.volume - 60.).abs() < 1e-8);
        assert_eq!(m.dimensions, [14., 3., 4.]);
        assert_eq!(m.bbox_min, [-7., -1.5, 0.]);
        assert_eq!(m.bbox_max, [7., 1.5, 4.]);
        let mut intervals: Vec<_> = part
            .topology()
            .per_solid
            .iter()
            .map(|solid| [solid.bbox_min_mm[0], solid.bbox_max_mm[0]])
            .collect();
        intervals.sort_by(|a, b| a[0].total_cmp(&b[0]));
        assert_eq!(intervals, [[-7., -6.], [-4., -2.], [2., 4.], [6., 7.]]);
        let sum = compile(
            &parse(&source(version, "reflected=mirror(block+pin, across:yz)")).unwrap(),
            &Default::default(),
        )
        .unwrap();
        assert_eq!(sum.model().measurements(), m);
        assert!(
            part.verify_step_roundtrip(part.export_step().unwrap().as_bytes())
                .unwrap()
                .0
        );
    }
}

#[test]
fn mirror_list_additive_pattern() {
    let part = compile(
        &parse(&source(
            3,
            "pins=repeat(pin,count:2,by:[3,0,0]) reflected=mirror([pin,pins],across:yz)",
        ))
        .unwrap(),
        &Default::default(),
    )
    .unwrap();
    let m = part.model().measurements();
    // The repeated pin is at X=9..10. The block is unchanged and the
    // pin pair is reflected. Five distinct boxes, total 24+2*(6+6).
    assert_eq!(m.solids, 5);
    assert!((m.volume - 48.).abs() < 1e-8);
    assert_eq!(m.dimensions, [20., 3., 4.]);
}

#[test]
fn mirror_list_rejects_ambiguous_operands() {
    for version in [2, 3] {
        for body in [
            "reflected=mirror([],across:yz)",
            "reflected=mirror([block,unknown],across:yz)",
            "reflected=mirror([block,block],across:yz)",
            "reflected=mirror([block+pin],across:yz)",
            "reflected=mirror([block,pin]+pin,across:yz)",
            "sketch hole on xy { p=circle(d:1,center:[3,0]) } removed=cut(hole) reflected=mirror([removed],across:yz)",
            "sketch hole on xy { p=circle(d:1,center:[3,0]) } removed=cut(hole) reflected=mirror([pin,removed],across:yz)",
            "sketch hole on xy { p=circle(d:1,center:[3,0]) } removed=cut(hole) copies=repeat(removed,count:2,by:[0,1,0]) reflected=mirror([copies],across:yz)",
        ] {
            let err = parse(&source(version, body))
                .and_then(|p| compile(&p, &Default::default()))
                .err()
                .unwrap();
            assert!(err.byte_offset().is_some(), "{body}: {err}");
        }
    }
}
