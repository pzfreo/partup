use partup::{evaluate, export_step, parse};
use springrep::{check, math::Vec3, measure, step, tol::LINEAR, topo::Brep};
use std::f64::consts::PI;
fn read(v: u8, body: &str) -> Result<Brep, String> {
    let p = parse(&format!("partdown {v} part \"Projection\" {{ {body} }}"))?;
    let m = evaluate(&p, &Default::default())?;
    let b = step::read_part(export_step(&m).unwrap().as_bytes(), "check").unwrap();
    assert!(check::check(&b).is_empty());
    assert_eq!(b.solid_ids().count(), 1);
    Ok(b)
}
fn surface(b: &Brep, p: [f64; 3]) {
    let d = measure::face_at(b, Vec3::new(p[0], p[1], p[2])).unwrap().1;
    assert!(d < LINEAR, "{p:?} {d}");
}
#[test]
fn cut_direction() {
    let src = "sketch s on xy {a=rect(8,6)} stock=extrude(s,10)
 let net=plot(v,from:-1,to:1,count:3,at:plot(u,from:-1,to:1,count:4,at:[9*u,6*v,4+3*u]))
 slope=cut(surface:net,toward:[0,0,1])";
    // Height 4+x/3 averages to 4. First x moment is
    // 6 * integral(x²/3,-4,4) = 256/3.
    for (dir, h, sign) in [("1", 4., 1.), ("-1", 6., -1.)] {
        for reverse in [false, true] {
            let mut part = src.replace("0,0,1", &format!("0,0,{dir}"));
            if reverse {
                part = part.replacen("from:-1,to:1", "from:1,to:-1", 1);
            }
            let b = read(2, &part).unwrap();
            assert!((measure::volume(&b) - 48. * h).abs() < 1e-7);
            for p in [[-3., 0., 3.], [0., 0., 4.], [3., 0., 5.]] {
                surface(&b, p);
            }
            for x in [-4., 4.] {
                for y in [-3., 3.] {
                    let corner = Vec3::new(x, y, 4. + x / 3.);
                    assert!(
                        b.vertex_ids()
                            .any(|id| b.vertex(id).point.dist(corner) < LINEAR)
                    );
                }
            }
            let m = evaluate(
                &parse(&format!("partdown 2 part \"Moment\" {{ {part} }}")).unwrap(),
                &Default::default(),
            )
            .unwrap()
            .measurements();
            assert!((m.centroid[0] * m.volume - sign * 256. / 3.).abs() < 1e-7);
        }
    }
    for bad in ["0,0,0", "3,0,1", "0,1,0"] {
        assert!(read(2, &src.replace("0,0,1", bad)).is_err());
    }
    for (a, b) in [
        ("4+3*u", "4+3*u*u"),
        ("count:4", "count:4+v"),
        ("9*u,6*v,4", "9*u,0,4"),
    ] {
        assert!(read(2, &src.replace(a, b)).is_err());
    }
}
#[test]
fn spatial_tube() {
    let body = "hose=tube(spline([[0,0,0],[0,0,3],[0,0,9],[0,0,12]]),d:4,wall:0.5)";
    assert!(read(2, body).is_err());
    for src in [body.to_string(), body.replace("tube(", "tube(along:")] {
        let b = read(3, &src).unwrap();
        assert!((measure::volume(&b) - 12. * PI * (4. - 2.25)).abs() < 1e-7);
        for z in [3., 9.] {
            for x in [1.5, 2.] {
                surface(&b, [x, 0., z]);
            }
        }
    }
    let b = read(
        3,
        "hose=tube(spline([[0,0,0],[1,0,5],[3,0,10],[6,0,15]]),d:2)",
    )
    .unwrap();
    // The Y vector is perpendicular to every tangent of this XZ path.
    for [x, z] in [[1., 5.], [3., 10.]] {
        for y in [-1., 1.] {
            surface(&b, [x, y, z]);
        }
    }
}
#[test]
fn fractional_coil() {
    let b=read(3,"wire=tube(along:helix(d:8,pitch:4,turns:1.25,about:place(origin:[1,2,3],z:[0,0,1],x:[1,0,0])),d:1)").unwrap();
    // One turn plus a quarter ends at +Y, five units higher.
    surface(&b, [5., 2., 3.]);
    surface(&b, [1., 6., 8.]);
    let length = 1.25 * (8. * PI).hypot(4.);
    assert!((measure::volume(&b) - length * PI / 4.).abs() < 1e-6);
}
