use springrep::{geom::Surface, math::Vec3};
use std::f64::consts::PI;

const CORNER: &str = include_str!("fixtures/Corner.part");

fn check_corner(source: &str) {
    let model = partup::evaluate(&partup::parse(source).unwrap(), &Default::default()).unwrap();
    // Each axial slice includes a rectangle and the three quarters of
    // the disk outside it. The straight band contributes to both terms.
    let r: f64 = 2.99999;
    let d = 6. - 2. * r;
    let expected = 12. * (PI * r * r / 2. + d * r) + 0.75 * PI * (4. * r.powi(3) / 3. + d * r * r);
    let m = model.measurements();
    assert_eq!(m.solids, 1);
    assert!((m.volume - expected).abs() < 1e-8, "{}", m.volume);

    let step = partup::export_step(&model).unwrap();
    assert_eq!(step.matches("CLOSED_SHELL(").count(), 1);
    let read = springrep::step::read(step.as_bytes(), "corner").unwrap();
    assert!(read.rejected.is_empty());
    let b = &read.brep;
    assert_eq!(b.solid_ids().count(), 1);
    assert!(springrep::check::check(b).is_empty());
    for id in b.edge_ids().filter(|&id| !b.edge(id).is_degenerate()) {
        assert_eq!(b.edge_uses(id).len(), 2);
    }
    let volume = springrep::measure::volume(b);
    assert!((volume - expected).abs() < 1e-8, "{volume}");

    #[cfg(feature = "ap242")]
    {
        let part = haecceity::step::read_step(step.as_bytes()).unwrap();
        assert_eq!(part.solids.len(), 1);
        let volume = part.solid_inertia(0).unwrap().volume;
        assert!((volume - expected).abs() < 1e-8, "{volume}");
    }

    // Recover the axial limits of the turned cylinder from its trim vertices.
    let y = Vec3::new(-0.64, 0.48, -0.6);
    let origin = Vec3::new(-4., 24., -46.);
    let mut limits = (f64::INFINITY, f64::NEG_INFINITY);
    for id in b.face_ids() {
        let face = b.face(id);
        if let Surface::Cylinder(c) = &face.surface
            && c.frame.z.dot(y).abs() > 1. - 1e-12
        {
            assert!((c.radius - r).abs() < 1e-10);
            for &lp in &face.loops {
                for &edge in &b.lp(lp).coedges {
                    let h = (b.vertex(b.coedge_start(edge)).point - origin).dot(y);
                    limits = (limits.0.min(h), limits.1.max(h));
                }
            }
        }
    }
    assert!((limits.0 - r).abs() < 1e-10, "{limits:?}");
    assert!((limits.1 - (r + d)).abs() < 1e-10, "{limits:?}");
}

#[test]
fn rotated_full_turn() {
    check_corner(CORNER);
}

#[test]
fn aligned_full_turn() {
    let mut frames = CORNER
        .lines()
        .filter_map(|line| line.split_once(" on place").map(|(_, f)| f));
    let first = frames.next().unwrap();
    check_corner(&CORNER.replace(frames.next().unwrap(), first));
}
