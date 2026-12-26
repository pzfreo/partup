//! Conservative separation test for skew spline prisms.
use super::*;
use springrep::{geom::Curve, tol::LINEAR};

fn cap_axis(b: &Brep) -> Option<Vec3> {
    b.face_ids().find_map(|i| {
        let f = b.face(i);
        let Surface::Plane(p) = &f.surface else {
            return None;
        };
        f.names
            .iter()
            .any(|n| matches!(n.face.as_str(), "start" | "end"))
            .then_some(p.frame.z)
    })
}

// On both planes and extrusions, a straight ruling through any interior
// point reaches the boundary in both directions. A linear projection is
// therefore bounded by the edges. Include all spline poles, not just the
// vertices: the curve may bulge past the chord.
fn interval(b: &Brep, n: Vec3) -> Option<(f64, f64)> {
    if !b.face_ids().all(|id| {
        matches!(
            b.face(id).surface,
            Surface::Plane(_) | Surface::Extrusion(_)
        )
    }) {
        return None;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut include = |p: Vec3| {
        let d = p.dot(n);
        let err = 64. * f64::EPSILON * (1. + p.norm());
        if !d.is_finite() || !err.is_finite() {
            return None;
        }
        lo = lo.min(d - err);
        hi = hi.max(d + err);
        Some(())
    };
    for id in b.vertex_ids() {
        include(b.vertex(id).point)?;
    }
    let mut curved = false;
    for id in b.edge_ids() {
        let edge = b.edge(id);
        let curve = edge.curve.as_ref()?;
        match curve {
            Curve::Line(_) => {}
            Curve::BSpline(s) => {
                let (l, h) = curve.domain();
                if !(edge.range.0 >= l && edge.range.1 <= h && edge.range.0 <= edge.range.1) {
                    return None;
                }
                for &p in s.control_points() {
                    include(p)?;
                }
                curved = true;
            }
            _ => return None,
        }
    }
    (curved && lo <= hi).then_some((lo, hi))
}

pub(super) fn recover(a: &Brep, b: &Brep, op: Boolean) -> Option<Brep> {
    let axis = cap_axis(a)?.cross(cap_axis(b)?).unit()?;
    let (a0, a1) = interval(a, axis)?;
    let (b0, b1) = interval(b, axis)?;
    if !(a0 - b1 > LINEAR || b0 - a1 > LINEAR)
        || !springrep::check::check(a).is_empty()
        || !springrep::check::check(b).is_empty()
    {
        return None;
    }
    Some(match op {
        Boolean::Cut => a.clone(),
        Boolean::Intersect => Brep::new(),
        Boolean::Add => {
            let mut joined = a.clone();
            joined.append(b);
            joined
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn prism(origin: [f64; 3], z: [f64; 3], profile: &str) -> crate::Compiled {
        let source = format!(
            r#"partdown 2 part "Skew" {{
            sketch p on place(origin:{origin:?},z:{z:?},x:[0.6,0.8,0]) {{
                rim = {profile}
            }}
            stock = extrude(p,12,both:true)
        }}"#
        );
        crate::compile(&crate::parse(&source).unwrap(), &Default::default()).unwrap()
    }

    #[test]
    fn skew_prisms_with_overlapping_world_boxes() {
        let rim =
            "path([-1.5,0],spline([[-0.5,1],[0.5,0],[1.5,1]]),line([1.5,-4]),line([-1.5,-4]))";
        let stock = prism([0.; 3], [-0.8, 0.6, 0.], rim);
        let tool = prism([3., 4., 0.], [0., 0., 1.], rim);
        let (a, b) = (stock.solid(), tool.solid());
        // Equal chord lengths give equally spaced cubic stations and linear x.
        // The 3/8 rule integrates the height above y = -4 exactly.
        let volume = 12. * 3. * (4. + 3. * 5. + 3. * 4. + 5.) / 8.;
        for (op, count) in [
            (Boolean::Add, 2),
            (Boolean::Cut, 1),
            (Boolean::Intersect, 0),
        ] {
            let result = recover(a, b, op).unwrap();
            assert_eq!(result.solid_ids().count(), count);
            if count > 0 {
                assert!(springrep::check::check(&result).is_empty());
                assert!((measure::volume(&result) - count as f64 * volume).abs() < 1e-7);
            }
        }
        let touching = prism([1.8, 2.4, 0.], [0., 0., 1.], rim);
        assert!(recover(a, touching.solid(), Boolean::Cut).is_none());
    }

    #[test]
    fn spline_bulge_blocks_separation_between_stations() {
        // Equal chords. x(t) = 4.5 t (1-t) reaches 1.125 between x=1 samples.
        let stock = prism(
            [0.; 3],
            [-0.8, 0.6, 0.],
            "path([0,0],spline([[1,1],[1,2.414213562373095],[0,3.414213562373095]]),line([-1,0]))",
        );
        let (_, hi) = interval(stock.solid(), Vec3::new(0.6, 0.8, 0.)).unwrap();
        assert!(hi >= 1.125);
        let tool = prism(
            [0.; 3],
            [0., 0., 1.],
            "path([1.1,0],spline([[2,1],[2,2],[1.1,3]]),line([1.1,1]))",
        );
        assert!(recover(stock.solid(), tool.solid(), Boolean::Cut).is_none());
    }
}
