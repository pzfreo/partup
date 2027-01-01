mod common;
use partup::{Model, evaluate, parse};

fn compile(version: u8, body: &str) -> partup::Result<Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Stations\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

#[test]
fn angular_stations_in_formula_and_repeat() {
    for version in [2, 3] {
        let body = "let f=formula(a,is:[7 mm*cos(a),7 mm*sin(a)]) let pts=plot(a,from:0 deg,to:3*90 deg,count:4,at:f(a)) sketch s on xy { disks=repeat(circle(r:1 mm),at:pts) } stock=extrude(s,2 mm)";
        let model = compile(version, body).unwrap();
        assert_eq!(model.measurements().solids, 4);
        let brep = common::verify_step_volume(&model, 8. * std::f64::consts::PI, 1e-7);
        let b = springrep::measure::bbox(&brep);
        for (actual, expected) in [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
            .into_iter()
            .zip([-8., -8., 0., 8., 8., 2.])
        {
            common::assert_close(actual, expected, 1e-7);
        }
        assert!(compile(version, &body.replace("3*90 deg", "270 mm")).is_err());
    }
}

#[test]
fn angular_grid_and_legacy_ratio_equivalence() {
    for version in [2, 3] {
        // Angular quotients map the two axes independently to a 6 by 4 sheet.
        let body = "let g=plot(v,from:-90 deg,to:90 deg,count:3,at:plot(u,from:0 deg,to:180 deg,count:4,at:[6 mm*u/180 deg,4 mm*v/180 deg,0 mm])) sheet=skin(g,thick:2 mm)";
        let model = compile(version, body).unwrap();
        let brep = common::verify_step_volume(&model, 48., 1e-7);
        assert_eq!(brep.solid_ids().count(), 1);
        let ratio = body
            .replace("-90 deg", "-90")
            .replace("90 deg", "90")
            .replace("180 deg", "180")
            .replace("0 deg", "0");
        let legacy = compile(version, &ratio).unwrap();
        assert_eq!(
            partup::export_step(&model).unwrap(),
            partup::export_step(&legacy).unwrap()
        );
        assert!(compile(version, &body.replace("to:180 deg", "to:180 mm")).is_err());
        assert!(compile(version, &body.replace("count:4", "count:4 deg")).is_err());
    }
}

#[test]
fn angular_sewn_rails() {
    for version in [2, 3] {
        // Triangular hole with legs 3 and 4 through an 8 by 10 by 4 block.
        let body = "let r=formula(x,y,is:plot(t,from:-90 deg,to:450 deg,count:4,at:[x,y,1 mm*t/90 deg])) sketch s on xy { p=rect(8 mm,10 mm) } stock=extrude(s,4 mm) opening=cut(sew:[[r(-1,-1),r(2,-1)],[r(2,-1),r(-1,3)],[r(-1,3),r(-1,-1)]])";
        let model = compile(version, body).unwrap();
        let brep = common::verify_step_volume(&model, 296., 1e-7);
        assert_eq!(brep.solid_ids().count(), 1);
        assert!(compile(version, &body.replace("450 deg", "450 mm")).is_err());
        assert!(compile(version, &body.replace("count:4", "count:3")).is_err());
    }
}
