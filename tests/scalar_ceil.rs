use partup::{evaluate, parse};

#[test]
fn ceiling_expressions_define_rectangular_dimensions() {
    for version in [2, 3] {
        let source = format!(
            r#"partdown {version}
part "Ceiling probe" {{
    let count_up = formula(n, is: ceil(n))
    let width = 2mm * count_up(13mm / 5mm)
    let depth = 1mm * (7 + ceil(-2.125) + ceil(0) + ceil(2))
    sketch p on xy {{ a = rect(width, depth) }}
    block = extrude(p, 3mm)
}}"#
        );
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        // ceil(2.6)=3, ceil(-2.125)=-2, ceil(0)=0, ceil(2)=2.
        // The resulting centred rectangle measures 6 × 7 × 3 mm.
        let m = model.measurements();
        assert_eq!(m.solids, 1);
        assert!((m.volume - 126.).abs() < 1e-7);
        assert_eq!(m.bbox_min, [-3., -3.5, 0.]);
        assert_eq!(m.bbox_max, [3., 3.5, 3.]);
        let step = partup::export_step(&model).unwrap();
        let read = springrep::step::read(step.as_bytes(), "probe").unwrap();
        assert!(read.rejected.is_empty());
        assert!(springrep::check::check(&read.brep).is_empty());
        assert_eq!(read.brep.solid_ids().count(), 1);
        assert!((springrep::measure::volume(&read.brep) - 126.).abs() < 1e-7);
    }
}

#[test]
fn ceiling_rejects_invalid_inputs_with_locations() {
    for version in [2, 3] {
        for (expression, expected) in [
            ("ceil(3mm)", "ceil requires a scalar"),
            ("ceil(4deg)", "ceil requires a scalar"),
            ("ceil(12mm / 3)", "ceil requires a scalar"),
            ("ceil([1,2])", "expected scalar expression"),
            ("ceil()", "unknown function or wrong argument count: ceil"),
            (
                "ceil(1,2)",
                "unknown function or wrong argument count: ceil",
            ),
            ("ceil(1/0)", "division by zero"),
        ] {
            let source = format!(
                "partdown {version} part \"Invalid\" {{ let n = {expression} sketch p on xy {{ a = rect(4,5) }} block = extrude(p,2) }}"
            );
            let error = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap_err();
            assert!(error.message().contains(expected), "{expression}: {error}");
            assert!(error.byte_offset().is_some(), "{expression}: {error}");
        }
    }
}
