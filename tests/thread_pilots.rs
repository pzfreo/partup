use partup::{evaluate, export_step, parse};
use springrep::{check, measure, step};
#[test]
fn internal_pilots() {
    for (designation, d, depth) in [
        ("M3", 2.5, 9.),
        ("M4", 3.3, 9.),
        ("M5", 4.2, 9.),
        ("M6", 5.0, 9.),
        ("M8", 6.8, 9.),
        ("M10", 8.5, 9.),
        ("M12", 10.2, 9.),
        ("M4", 3.3, 4.),
        ("M3", 2.5, 3.5),
    ] {
        let option = if depth == 9. {
            String::new()
        } else {
            format!(",depth:{depth}")
        };
        let decl = format!("thread:\"{designation}\"");
        let src = format!(
            "partdown 2 part \"Nut\" {{sketch s on xy {{p=rect(24,22)}} stock=extrude(s,9) tapping=hole(stock.top,at:[1,2],{decl}{option})}}"
        );
        for (source, threaded) in [
            (&src, true),
            (&src.replace(&decl, &format!("d:{d}")), false),
        ] {
            let m = evaluate(&parse(source).unwrap(), &Default::default()).unwrap();
            assert_eq!(
                m.metadata.threads.get("tapping").map(String::as_str),
                threaded.then_some(designation)
            );
            let b = step::read_part(export_step(&m).unwrap().as_bytes(), "pilot").unwrap();
            assert_eq!(b.solid_ids().count(), 1);
            assert!(check::check(&b).is_empty());
            assert!(
                (measure::volume(&b) - (4752. - std::f64::consts::PI * d * d * depth / 4.)).abs()
                    < 1e-7
            );
        }
        for unknown in ["M7", "M99", "UNC"] {
            assert!(parse(&src.replace(designation, unknown)).is_err());
        }
    }
}
