mod common;
use partup::{evaluate, parse};

#[test]
fn rotating_vertical_polygon_sections_interpolate_cubic_vertex_rails() {
    // Let t=0,1/3,2/3,1. Rectangle vertices are
    // (±a(t), ±2, 12t ± b(t)), a=3+2t², b=t.
    // Section world AABB centers are (0,0,12t), so common chord parameters
    // are precisely t. Not-a-knot cubic interpolates these polynomials.
    // With cross-section coordinates s∈[-1,1], y∈[-2,2],
    // x=a(t)s, z=12t+b(t)s, J=12a+s(a b'-a'b).
    // Integration over symmetric s eliminates the second term:
    // V=4⋅2⋅12⋅∫₀¹(3+2t²)dt=352 mm³.
    for version in [2, 3] {
        let mut source = format!("partdown {version} part \"Rotating polygons\" {{ ");
        for i in 0..4 {
            let t = f64::from(i) / 3.;
            let a = 3. + 2. * t * t;
            let b = t;
            let h = a.hypot(b);
            source.push_str(&format!(
                "frame f{i}=place(origin:[0,0,{}],z:[{},0,{a}],x:[{a},0,{b}]) sketch p{i} on f{i} {{ ring=polygon([[{},-2],[{h},-2],[{h},2],[{},2]]) }} ",
                12.*t, -b, -h, -h
            ));
        }
        source.push_str("body=loft([p0,p1,p2,p3]) }");
        let model = evaluate(&parse(&source).unwrap(), &Default::default()).unwrap();
        assert!((model.measurements().bbox_max[0] - 5.).abs() < 1e-7);
        assert!((model.measurements().bbox_max[2] - 13.).abs() < 1e-7);
        let brep = common::verify_step_volume(&model, 352., 1e-4);
        assert_eq!(brep.solid_ids().count(), 1);
    }
}

#[test]
fn invalid_rotated_polygon_correspondences_are_diagnosed() {
    let normal = "[[-3,-2],[3,-2],[3,2],[-3,2]]";
    let different_count = "[[-3,-2],[3,-2],[0,2]]";
    let twisted_correspondence = "[[3,2],[-3,2],[-3,-2],[3,-2]]";
    // Rotating the index order by two vertices in only one rectangle
    // causes both vertical connecting edges to pass through zero length
    // at an intermediate station, because their oriented y spans change
    // sign continuously.
    for variant in [different_count, twisted_correspondence] {
        let source = format!(
            "partdown 3 part \"Invalid loft\" {{
            frame f0=place(origin:[0,0,0],z:[0,0,3],x:[3,0,0])
            frame f1=place(origin:[0,0,4],z:[-1,0,3],x:[3,0,1])
            frame f2=place(origin:[0,0,8],z:[-2,0,3],x:[3,0,2])
            frame f3=place(origin:[0,0,12],z:[-3,0,3],x:[3,0,3])
            sketch a on f0 {{ p=polygon({normal}) }}
            sketch b on f1 {{ p=polygon({variant}) }}
            sketch c on f2 {{ p=polygon({normal}) }}
            sketch d on f3 {{ p=polygon({normal}) }}
            body=loft([a,b,c,d]) }}"
        );
        assert!(
            evaluate(&parse(&source).unwrap(), &Default::default()).is_err(),
            "{variant}"
        );
    }
}

#[test]
fn nonparallel_polygon_lofts_reject_unestablished_station_geometry() {
    let profile = "[[-2,-1],[2,-1],[2,1],[-2,1]]";
    for (last_origin, last_z, last_x, list) in [
        ("[0,0,8]", "[-3,0,4]", "[4,0,3]", "[a,b,c,d]"),
        ("[0,0,12]", "[-3,0,4]", "[4,1,3]", "[a,b,c,d]"),
        ("[0,0,12]", "[-3,0,4]", "[4,0,3]", "[a,b,d]"),
    ] {
        let source = format!(
            "partdown 3 part \"Unsupported stations\" {{
            frame f0=place(origin:[0,0,0],z:[0,0,4],x:[4,0,0])
            frame f1=place(origin:[0,0,4],z:[-1,0,4],x:[4,0,1])
            frame f2=place(origin:[0,0,8],z:[-2,0,4],x:[4,0,2])
            frame f3=place(origin:{last_origin},z:{last_z},x:{last_x})
            sketch a on f0 {{ face=polygon({profile}) }}
            sketch b on f1 {{ face=polygon({profile}) }}
            sketch c on f2 {{ face=polygon({profile}) }}
            sketch d on f3 {{ face=polygon({profile}) }}
            body=loft({list}) }}"
        );
        assert!(evaluate(&parse(&source).unwrap(), &Default::default()).is_err());
    }
}

#[test]
fn cubic_vertex_rails_must_not_retrace_between_sections() {
    for curvature in [3.8_f64, 4.08] {
        let mut source = "partdown 3 part \"Edge advance\" { ".to_owned();
        for i in 0..4 {
            let t = f64::from(i) / 3.;
            let b = curvature * t * t * t;
            let h = 5_f64.hypot(b);
            source.push_str(&format!(
                "frame f{i}=place(origin:[0,0,{}],z:[{},0,5],x:[5,0,{b}]) sketch p{i} on f{i} {{ ring=polygon([[{},-2],[{h},-2],[{h},2],[{},2]]) }} ",
                12.*t,-b,-h,-h
            ));
        }
        source.push_str("body=loft([p0,p1,p2,p3]) }");
        let result = evaluate(&parse(&source).unwrap(), &Default::default());
        // The left edge has z(t)=12t−k t³ and derivative 12−3k t².
        // k=3.8 remains positive, k=4.08 turns strictly backwards near t=1.
        if curvature == 3.8 {
            let model = result.unwrap();
            common::verify_step_volume(&model, 480., 1e-4);
        } else {
            assert!(result.is_err());
        }
    }
}
