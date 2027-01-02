mod common;
use partup::{compile, parse};

fn band(version: u8, before: &str, end: &str) -> String {
    format!(
        r#"partdown {version}
part "Original radial band" {{
  let corner=formula(a,r,z,is:[r*cos(a),r*sin(a),z])
  {before}
  body=sew([plot(a,from:0 deg,to:{end},count:4,at:[
    corner(a,2 mm,1 mm),corner(a,2 mm,1 mm),
    corner(a,4 mm,1 mm),corner(a,4 mm,1 mm),
    corner(a,4 mm,4 mm),corner(a,4 mm,4 mm),
    corner(a,2 mm,4 mm),corner(a,2 mm,4 mm),
    corner(a,2 mm,1 mm),corner(a,2 mm,1 mm)])])
}}"#
    )
}

#[test]
fn four_radial_corners_are_sharp_and_have_exact_cubic_volume() {
    // Radius 2..4 and height 3. At evenly spaced 0,30,60,90 degree
    // stations the shared centripetal parameters are 0,1/3,2/3,1.
    // Cubic interpolation of cosine and sine gives integral of the
    // signed angular determinant 1.5732695154586733. Volume is
    // 3*(4²−2²)/2 times that integral.
    for version in [2, 3] {
        for angle in ["90 deg", "-90 deg"] {
            let model = compile(
                &parse(&band(version, "", angle)).unwrap(),
                &Default::default(),
            )
            .unwrap();
            assert_eq!(model.topology().solids, 1);
            let volume = 28.31885127825612;
            common::assert_close(model.model().measurements().volume, volume, 1e-7);
            common::verify_step_text_volume(&model.export_step().unwrap(), volume, 1e-7);
        }
    }
}

#[test]
fn malformed_sharp_grids_retain_located_errors() {
    let source = band(3, "", "90 deg");
    for invalid in [
        source.replacen(
            "corner(a,2 mm,1 mm),corner(a,2 mm,1 mm)",
            "corner(a,2 mm,1 mm)",
            1,
        ),
        source.replace("4 mm,4 mm", "4 mm,1 mm"),
        source.replace("2 mm,4 mm", "2 mm,1 mm"),
        band(3, "", "360 deg"),
    ] {
        let error = match parse(&invalid) {
            Ok(ast) => compile(&ast, &Default::default()).unwrap_err(),
            Err(error) => error,
        };
        assert!(error.byte_offset().is_some(), "{error}");
    }
}
