use partup::{evaluate, parse};

const RING: &str = r#"partdown 3
part "Annulus control" {
  sketch section on xz { p = polygon([[2,0],[5,0],[5,7],[2,7]]) }
  stock = revolve(section, axis: y)
  tolerance inside = size(stock.near([0,2,3]), fit: "H7")
  tolerance outside = size(stock.near([0,5,3]), fit: "h6")
}"#;
const STEPPED: &str = r#"partdown 3
part "Two step control" {
  sketch section on xz { p = polygon([[0,0],[3,0],[3,4],[5,4],[5,10],[0,10]]) }
  stock = revolve(section, axis: y)
  tolerance small = size(stock.near([0,3,2]), fit: "k6")
  tolerance large = size(stock.sides.near([0,5,7]), fit: "m5")
}"#;
const CROSS: &str = r#"partdown 3
part "Cross drill control" {
  sketch s on xy { p = rect(10,12) }
  stock = extrude(s,8)
  bore = cut(along: [[-8,0,4],[8,0,4]],d:4)
  tolerance seat = size(bore.walls,plus:0.05,minus:0.02)
}"#;

// The stock is a 14 x 12 rectangle minus a 6 x 9 central notch, pulled 8.
// Drilling along X removes two 4-mm-long cylinders of radius 2.
const WINGS: &str = r#"partdown 3
part "Separated bore faces" {
  sketch s on xy { p = polygon([[-7,-6],[-3,-6],[-3,3],[3,3],[3,-6],[7,-6],[7,6],[-7,6]]) }
  stock = extrude(s,8)
  bore = cut(along: [[-9,0,4],[9,0,4]],d:4)
  tolerance seat = size(bore.walls,plus:0.05,minus:0.02)
}"#;

// Two separate cylinders of the same radius in a single feature. A witness
// along the first circumference selects only that bore (not its twin).
const TWIN: &str = r#"partdown 3
part "Twin bore control" {
  sketch s on xy { p = rect(20,12) }
  stock = extrude(s,5)
  sketch holes on stock.top { a = circle(d:3,center:[-5,0]) b = circle(d:3,center:[5,0]) }
  bore = cut(holes,depth:5)
  tolerance seat = size(bore.walls.near([-5,1.5,2]),fit:"H8")
}"#;

// A placed annular extrusion along positive world Y, centered at x=-4, z=-2.
const ROTATED: &str = r#"partdown 2
part "Translated collar" {
  frame base = place(origin: [-4,-8,-2], z:[0,1,0], x:[1,0,0])
  sketch section on base { p = circle(d:10)-circle(d:6) }
  stock = extrude(section,6)
  tolerance bore = size(stock.sides.near([-4,-5,1]),fit:"H8")
  tolerance outside = size(stock.sides.near([-4,-5,3]),plus:0.05,minus:0.02)
}"#;

#[test]
fn cylindrical_requirements() {
    for (source, volume, bounds, expected) in [
        (
            RING,
            147.0 * std::f64::consts::PI,
            ([-5., -5., 0.], [5., 5., 7.]),
            vec![(4., true), (10., false)],
        ),
        (
            STEPPED,
            186.0 * std::f64::consts::PI,
            ([-5., -5., 0.], [5., 5., 10.]),
            vec![(6., false), (10., false)],
        ),
        (
            CROSS,
            960. - 40. * std::f64::consts::PI,
            ([-5., -6., 0.], [5., 6., 8.]),
            vec![(4., true)],
        ),
        (
            WINGS,
            912. - 32. * std::f64::consts::PI,
            ([-7., -6., 0.], [7., 6., 8.]),
            vec![(4., true)],
        ),
        (
            TWIN,
            1200. - 22.5 * std::f64::consts::PI,
            ([-10., -6., 0.], [10., 6., 5.]),
            vec![(3., true)],
        ),
        (
            ROTATED,
            96. * std::f64::consts::PI,
            ([-9., -8., -7.], [1., -2., 3.]),
            vec![(6., true), (10., false)],
        ),
    ] {
        let m = evaluate(&parse(source).unwrap(), &Default::default()).unwrap();
        assert!((m.measurements().volume - volume).abs() < 1e-6);
        assert_eq!(m.measurements().solids, 1);
        for (actual, expected) in m
            .measurements()
            .bbox_min
            .into_iter()
            .zip(bounds.0)
            .chain(m.measurements().bbox_max.into_iter().zip(bounds.1))
        {
            assert!((actual - expected).abs() < 1e-6);
        }
        let actual = m
            .pmi
            .fits
            .iter()
            .map(|f| (f.diameter, f.internal))
            .chain(
                m.pmi
                    .size_deviations
                    .iter()
                    .map(|d| (d.diameter, d.internal)),
            )
            .collect::<Vec<_>>();
        assert_eq!(actual, expected);
    }
}

#[test]
fn approximate_witnesses_use_the_unique_upstream_near_cylinder() {
    // The upstream near resolver admits a unique cylinder within its
    // existing distance bound. Exact interior and boundary picks are
    // still distinguished by the trimmed-face resolver.
    for (source, diameter) in [
        (RING.replace("[0,2,3]", "[0,3,3]"), 4.),
        (TWIN.replace("[-5,1.5,2]", "[-5,2,2]"), 3.),
    ] {
        let m = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert!(m.pmi.fits[0].internal);
        assert_eq!(m.pmi.fits[0].diameter, diameter);
        assert!(m.pmi.fits[0].witness.is_none());
    }
}

#[test]
fn signed_size_wall_role_cannot_select_an_external_cylinder() {
    // The requested role is an internal wall independently of tolerance
    // class or whether the locator lands exactly on the cylinder.
    for version in [2, 3] {
        for role in ["wall", "walls"] {
            for x in [7., 7.01] {
                let source = format!(
                    "partdown {version} part \"Role control\" {{ sketch s on xy {{ p=circle(d:14) }} shaft=extrude(s,9) tolerance bore=size(shaft.{role}.near([{x},0,4]),plus:0.07,minus:0.02) }}"
                );
                let error = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap_err();
                assert!(error.location().byte.is_some());
            }
        }
    }
}

#[test]
fn invalid_witnesses() {
    for source in [
        RING.replace("[0,2,3]", "[0,2,0]"),
        RING.replace("\"H7\"", "\"h7\""),
        STEPPED.replace("[0,5,7]", "[0,3,2]"),
        CROSS.replace("minus:0.02", "minus:-1"),
        TWIN.replace("[-5,1.5,2]", "[-5,1.5,5]"),
        TWIN.replace("bore.walls.near", "stock.sides.near"),
        ROTATED
            .replace("minus:0.02", "minus:0")
            .replace("plus:0.05", "plus:0"),
        CROSS.replace("bore.walls", "stock.walls"),
    ] {
        let err = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap_err();
        let pos = err.location().byte.expect("located size error");
        let line_start = source[..pos].rfind('\n').map_or(0, |i| i + 1);
        assert!(source[line_start..].trim_start().starts_with("tolerance"));
    }
}

#[cfg(feature = "ap242")]
#[test]
fn semantic_dimensions_and_attachments() {
    use haecceity::{geom::Surface, p21::Document, pmi::*, step};
    for (src, expected) in [
        (RING, vec![(4., true, 1, "H7"), (10., false, 1, "h6")]),
        (STEPPED, vec![(6., false, 1, "k6"), (10., false, 1, "m5")]),
        (CROSS, vec![(4., true, 1, "")]),
        (WINGS, vec![(4., true, 2, "")]),
        (TWIN, vec![(3., true, 1, "H8")]),
        (ROTATED, vec![(6., true, 1, "H8"), (10., false, 1, "")]),
    ] {
        let m = evaluate(&parse(src).unwrap(), &Default::default()).unwrap();
        let text = partup::export_step(&m).unwrap();
        let defs = step::read_part_definitions(text.as_bytes()).unwrap();
        let part = step::read_part(text.as_bytes(), &defs[0]).unwrap();
        let doc = Document::parse(text.into_bytes()).unwrap();
        let report = read(&doc, &defs).unwrap();
        assert!(report.findings.is_empty(), "{:?}", report.findings);
        let pmi = &report.parts[0];
        assert_eq!(pmi.dimensions.len(), expected.len());
        for (dim, (diameter, internal, count, fit)) in pmi.dimensions.iter().zip(expected) {
            assert_eq!(dim.nominal.as_ref().unwrap().quantity.si(), diameter);
            let DimensionKind::Size {
                feature,
                kind: SizeKind::Diameter,
                ..
            } = dim.kind
            else {
                panic!()
            };
            let items = if src == WINGS {
                let Feature::Group {
                    members,
                    kind: GroupKind::PatternOfFeatures,
                } = &pmi.features[feature.0]
                else {
                    panic!("expected separately toleranced bore segments")
                };
                assert_eq!(members.len(), 2);
                members
                    .iter()
                    .map(|id| {
                        let Feature::Items(anchors) = &pmi.features[id.0] else {
                            panic!()
                        };
                        assert_eq!(anchors.len(), 1);
                        &anchors[0]
                    })
                    .collect::<Vec<_>>()
            } else {
                let Feature::Items(items) = &pmi.features[feature.0] else {
                    panic!()
                };
                items.iter().collect()
            };
            assert_eq!(items.len(), count);
            for item in items {
                let Anchor::Face(index) = item else { panic!() };
                let face = &part.faces[index.0];
                let Surface::Cylinder { radius, frame } = &face.surface else {
                    panic!()
                };
                assert!((radius * 2. - diameter).abs() < 1e-6);
                assert_eq!(face.reversed, internal);
                if src == TWIN {
                    assert!((frame.origin[0] + 5.).abs() < 1e-6);
                }
            }
            match &dim.tolerance {
                DimTolerance::Fit { class, .. } => assert_eq!(class.to_string(), fit),
                DimTolerance::Deviations(bounds) => {
                    assert_eq!(fit, "");
                    assert_eq!(bounds.upper().quantity.si(), 0.05);
                    assert_eq!(bounds.lower().quantity.si(), -0.02);
                }
                _ => panic!(),
            }
        }
        assert_eq!(part.solids.len(), 1);
        assert!((part.solid_inertia(0).unwrap().volume - m.measurements().volume).abs() < 1e-6);
    }
}

#[test]
fn disconnected_coaxial_fragments_are_independent_near_targets() {
    for version in [2, 3] {
        let source = |left: f64, right: f64| {
            format!(
                r#"partdown {version} part "Separated cylinder faces" {{
            sketch base on xy {{ p=rect(26,23) }} plate=extrude(base,3)
            sketch s on plate.top {{ p=circle(d:14) }} shaft=extrude(s,9)
            sketch gap on shaft.top {{ p=rect(4,17) }} split=cut(gap,depth:9)
            tolerance left=size(shaft.sides.near([{left},0,7]),fit:"h7")
            tolerance right=size(shaft.sides.near([{right},0,7]),plus:0.04,minus:0.02)
        }}"#
            )
        };
        for (left, right) in [(-7., 7.), (-7.1, 7.1), (-7., 7.1)] {
            let m = evaluate(&parse(&source(left, right)).unwrap(), &Default::default()).unwrap();
            assert_eq!(m.pmi.fits.len(), 1);
            assert_eq!(m.pmi.size_deviations.len(), 1);
            #[cfg(feature = "ap242")]
            {
                use haecceity::{p21::Document, pmi::*, step};
                let text = partup::export_ap242(&m).unwrap();
                let defs = step::read_part_definitions(text.as_bytes()).unwrap();
                let doc = Document::parse(text.into_bytes()).unwrap();
                let report = read(&doc, &defs).unwrap();
                assert!(report.findings.is_empty(), "{:?}", report.findings);
                let pmi = &report.parts[0];
                let faces = pmi
                    .dimensions
                    .iter()
                    .map(|d| {
                        let DimensionKind::Size { feature, .. } = d.kind else {
                            panic!()
                        };
                        let Feature::Items(items) = &pmi.features[feature.0] else {
                            panic!()
                        };
                        assert_eq!(items.len(), 1);
                        let Anchor::Face(index) = items[0] else {
                            panic!()
                        };
                        index.0
                    })
                    .collect::<Vec<_>>();
                assert_ne!(faces[0], faces[1]);
            }
        }
        for (left, right) in [(-7., -7.1), (-7.1, -7.), (-7., -7.)] {
            let e =
                evaluate(&parse(&source(left, right)).unwrap(), &Default::default()).unwrap_err();
            assert!(e.message().contains("duplicate size"), "{e}");
            assert!(e.byte_offset().is_some());
        }
        let overlapping = source(-7., 7.).replace("shaft.sides.near([7,0,7])", "shaft.sides");
        let e = evaluate(&parse(&overlapping).unwrap(), &Default::default()).unwrap_err();
        assert!(e.message().contains("duplicate size"), "{e}");
    }
}

#[test]
fn near_role_and_exactness_matrix_preserves_historical_faces() {
    for version in [2, 3] {
        for plane in ["xy", "xz"] {
            for role in ["", ".side", ".sides", ".wall", ".walls"] {
                for (inner, radius) in [(true, 4.), (false, 6.)] {
                    for exact in [false, true] {
                        for specification in [
                            if inner { "fit:\"H7\"" } else { "fit:\"h7\"" },
                            "plus:0.02,minus:0.03",
                        ] {
                            let r = radius + if exact { 0. } else { 0.1 };
                            let point = if plane == "xy" {
                                format!("[{r},0,3]")
                            } else {
                                format!("[{r},-3,0]")
                            };
                            let source = format!(
                                r#"partdown {version} part "Annular size role" {{
                                sketch s on {plane} {{ p=circle(d:12)-circle(d:8) }}
                                shell=extrude(s,7)
                                tolerance probe=size(shell{role}.near({point}),{specification})
                            }}"#
                            );
                            let result = evaluate(&parse(&source).unwrap(), &Default::default());
                            let allowed = match role {
                                "" => true,
                                ".sides" => !inner || exact,
                                ".wall" | ".walls" => inner,
                                ".side" => false,
                                _ => unreachable!(),
                            };
                            assert_eq!(result.is_ok(), allowed, "{source}: {result:?}");
                            match result {
                                Ok(model) => {
                                    let (diameter, internal) =
                                        if let Some(fit) = model.pmi.fits.first() {
                                            (fit.diameter, fit.internal)
                                        } else {
                                            let dev = &model.pmi.size_deviations[0];
                                            (dev.diameter, dev.internal)
                                        };
                                    assert_eq!((diameter, internal), (radius * 2., inner));
                                    #[cfg(feature = "ap242")]
                                    {
                                        use haecceity::{
                                            geom::Surface, p21::Document, pmi::*, step,
                                        };
                                        let text = partup::export_ap242(&model).unwrap();
                                        let defs =
                                            step::read_part_definitions(text.as_bytes()).unwrap();
                                        let part =
                                            step::read_part(text.as_bytes(), &defs[0]).unwrap();
                                        let doc = Document::parse(text.into_bytes()).unwrap();
                                        let report = read(&doc, &defs).unwrap();
                                        assert!(report.findings.is_empty());
                                        let pmi = &report.parts[0];
                                        let DimensionKind::Size { feature, .. } =
                                            pmi.dimensions[0].kind
                                        else {
                                            panic!()
                                        };
                                        let Feature::Items(anchors) = &pmi.features[feature.0]
                                        else {
                                            panic!()
                                        };
                                        assert_eq!(anchors.len(), 1);
                                        let Anchor::Face(i) = anchors[0] else {
                                            panic!()
                                        };
                                        let face = &part.faces[i.0];
                                        let Surface::Cylinder { radius: got, .. } = &face.surface
                                        else {
                                            panic!()
                                        };
                                        assert_eq!((*got, face.reversed), (radius, inner));
                                    }
                                }
                                Err(e) => assert!(e.byte_offset().is_some()),
                            }
                        }
                    }
                }
            }
        }
        let shaft = |r| {
            format!(
                r#"partdown {version} part "Simple shaft" {{
            sketch s on xy {{ p=circle(d:12) }} shaft=extrude(s,7)
            tolerance probe=size(shaft.side.near([{r},0,3]),plus:0.02,minus:0.03)
        }}"#
            )
        };
        assert!(evaluate(&parse(&shaft(6.)).unwrap(), &Default::default()).is_ok());
        let e = evaluate(&parse(&shaft(6.1)).unwrap(), &Default::default()).unwrap_err();
        assert!(e.byte_offset().is_some());
        let thin = |r| {
            format!(
                r#"partdown {version} part "Thin annulus" {{
            sketch s on xy {{ p=circle(d:8.002)-circle(d:8) }} shell=extrude(s,7)
            tolerance probe=size(shell.near([{r},0,3]),plus:0.02,minus:0.03)
        }}"#
            )
        };
        for radius in [4., 4.001] {
            assert!(evaluate(&parse(&thin(radius)).unwrap(), &Default::default()).is_ok());
        }
        let e = evaluate(&parse(&thin(4.0005)).unwrap(), &Default::default()).unwrap_err();
        assert!(e.message().contains("ambiguous"), "{e}");
        assert!(e.byte_offset().is_some());
    }
}
