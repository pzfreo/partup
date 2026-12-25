use partup::{Model, evaluate, export_step, parse};
use std::f64::consts::PI;

fn model(body: &str) -> Result<Model, String> {
    evaluate(
        &parse(&format!(r#"partdown 2 part "M7" {{ {body} }}"#))?,
        &Default::default(),
    )
}
fn volume(m: Model, expected: f64) {
    let near = |v: f64| assert!((v - expected).abs() < 1e-6, "{v} vs {expected}");
    near(m.measurements().volume);
    let data = export_step(&m).unwrap();
    #[cfg(feature = "ap242")]
    {
        let p = haecceity::step::read_step(data.as_bytes()).unwrap();
        near(
            (0..p.solids.len())
                .map(|i| p.solid_inertia(i).unwrap().volume)
                .sum(),
        );
    }
    assert!(data.contains("MANIFOLD_SOLID_BREP"));
}
const PIN: &str = "sketch s on xy { p=circle(d:8) } pin=extrude(s,10)";
#[test]
fn circular_chamfer_and_cap_aliases() {
    for selector in [
        "pin, circular",
        "pin.top + pin.bottom, pin.sides",
        "pin.start + pin.end, pin.sides",
    ] {
        let m = model(&format!("{PIN} ends=chamfer(edges({selector}),1)")).unwrap();
        volume(m, PI * (8. * 16. + 2. * (16. + 12. + 9.) / 3.));
    }
}
#[test]
fn fillet_and_targeted_colours() {
    let m = model(&format!(
        r##"{PIN} rim=fillet(edges(pin.end,pin.sides),1) color pin.sides + pin.end "#102030" "##
    ))
    .unwrap();
    assert_eq!(m.metadata.targeted_colors[0].0, ["pin.sides", "pin.end"]);
    // Integrate pi * (3 + sqrt(1 - z^2))^2 over the final millimetre.
    volume(m, PI * (144. + 9. + 1.5 * PI + 2. / 3.));
}
#[test]
fn bent_rod_and_directional_bore() {
    let m = evaluate(
        &parse(include_str!("../examples/elbow.part")).unwrap(),
        &Default::default(),
    )
    .unwrap();
    volume(m, PI * (16. + 1.5 * PI));
    let m = model(
        "sketch s on xy {p=rect(8,6)} stock=extrude(s,4) bore=cut(along:[[-5,0,2],[5,0,2]],d:2)",
    )
    .unwrap();
    volume(m, 192. - 8. * PI);
}
#[test]
fn loft_and_mirror() {
    let m=model("sketch s on xy {p=rect(4,4,center:[6,0])} sketch t on xy(3) {q=rect(2,2,center:[6,0])} taper=loft([s,t]) other=mirror(taper,across:yz)").unwrap();
    assert_eq!(m.measurements().solids, 2);
    volume(m, 56.);
}
#[test]
fn mirror_cut_preserves_sign() {
    let m=model("sketch s on xy {p=rect(10,6)} stock=extrude(s,2) sketch t on xy {q=circle(d:2,center:[3,0])} a=cut(t) b=mirror(a,across:yz)").unwrap();
    volume(m, 120. - 4. * PI);
}
#[test]
fn open_shell() {
    let m =
        model("sketch s on xy {p=rect(8,6)} stock=extrude(s,4) cup=shell(open:stock.top,wall:1)")
            .unwrap();
    volume(m, 192. - 72.);
}
#[test]
fn reject_invalid_operations() {
    for item in [
        "a=chamfer(edges(pin.start,pin.sides),0)",
        "a=fillet(edges(absent,circular),1)",
        "a=loft([s])",
        "a=tube(along:[[0,0,0],[0,0,0]],d:1)",
        "a=tube(along:[[0,0,0],[1,0,0],[1,1,0]],d:1,bend:2)",
        "a=cut(s,along:helix(pitch:1,turns:1,about:missing))",
        "a=mirror(missing,across:xy)",
        "color missing.end \"#decade\"",
    ] {
        assert!(model(&format!("{PIN} {item}")).is_err(), "{item}");
    }
}

#[test]
fn helical_groove_removes_material() {
    let m=model(&format!("{PIN} frame spindle=place(origin:[0,0,0], z:[0,0,1]) sketch tooth on xz {{p=rect(1,0.4,center:[4,2])}} thread=cut(tooth,along:helix(pitch:2,turns:0.5,about:spindle))")).unwrap();
    // A half turn removes a 0.4 mm thick strip between radii 3.5 and 4.
    volume(m, 160. * PI - 0.2 * PI * (16. - 3.5 * 3.5));
}

#[test]
fn shell_with_cylindrical_wall() {
    let cup = model(&format!("{PIN} cup=shell(open:pin.top,wall:1)")).unwrap();
    volume(cup, (16. * 10. - 9. * 9.) * PI);
    assert!(model(&format!("{PIN} cup=shell(open:pin.top,wall:5)")).is_err());
}

#[test]
fn bounded_long_history() {
    let declarations = |n: usize| {
        (0..n)
            .map(|i| format!("sketch s{i} on xy {{ p=rect(1,1) }} f{i}=extrude(s{i},1) "))
            .collect::<String>()
    };
    let source = |n| format!(r#"partdown 2 part "History" {{ {} }}"#, declarations(n));
    assert!(parse(&source(401)).is_ok());
    assert!(parse(&source(512)).is_ok());
    assert!(
        parse(&source(513))
            .unwrap_err()
            .to_string()
            .contains("feature history limit exceeded (1025 entries, maximum 1024)")
    );
}

#[test]
fn paired_rims_use_the_specified_radius() {
    // Each rim loses a square minus a quarter disk in meridian section.
    // Integrate 2π times radial distance over that removed area.
    let m = model(&format!(
        "{PIN} rims=fillet(edges(pin.start + pin.end,pin.sides),1)"
    ))
    .unwrap();
    let removed = 2. * PI * (3. * (1. - PI / 4.) + 0.5 - 1. / 3.);
    volume(m, 160. * PI - 2. * removed);
}

#[test]
fn radial_line_joins_two_concentric_quadrants() {
    let m = model(
        "sketch s on xy { p=path([5,0],arc([0,5],through:[3,4]),line([0,10]),arc([10,0],through:[6,8])) }
         sector=extrude(s,4)",
    )
    .unwrap();
    volume(m, 75. * PI);
}

#[test]
fn color_points_follow_parameters_without_cutting_the_solid() {
    let src = format!(
        r##"partdown 2 part "Pin" {{
        param drop:length=2
        {PIN}
        color "#010203"
        color pin.start + pin.near([0,0,10-drop]) "#123456"
        color pin.near([-4,0,drop]) "#654321"
    }}"##
    );
    let part = parse(&src).unwrap();
    for drop in [2., 7.] {
        let m = evaluate(&part, &[("drop".to_string(), drop)].into()).unwrap();
        assert_eq!(m.metadata.targeted_colors[0].0, ["pin.start", "pin.near"]);
        assert_eq!(
            m.metadata.color_points_mm,
            [((0, 1), [0., 0., 10. - drop]), ((1, 0), [-4., 0., drop])].into()
        );
        volume(m, 160. * PI);
    }
    for bad in [
        "missing.near([0,0,0])",
        "pin.near([0,0,missing])",
        "pin.near([0,0])",
    ] {
        assert!(model(&format!(r##"{PIN} color {bad} "#012345" "##)).is_err());
    }
}
