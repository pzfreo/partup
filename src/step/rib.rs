//! A straight brace in a right-angle corner. The two end planes are
//! perpendicular to the segment. The stock clips the remaining sides.
use super::{Brep, Surface, array, vector};
use crate::ir::{Edge, Plane, Point, Section};
use springrep::{
    geom::Curve,
    measure,
    tol::{ANGULAR, LINEAR},
    topo::{EdgeId, FaceId},
};

fn normal(b: &Brep, id: FaceId, plane: Plane) -> Option<[f64; 3]> {
    let face = b.face(id);
    let Surface::Plane(p) = &face.surface else {
        return None;
    };
    Some(plane.local(array(if face.reversed { -p.frame.z } else { p.frame.z })))
}

struct Corner {
    plane: Plane,
    origin: Point,
    sign: Point,
    mid: f64,
    half: f64,
}
impl Corner {
    fn local(&self, p: Point) -> Point {
        std::array::from_fn(|i| (p[i] - self.origin[i]) * self.sign[i])
    }
    fn world(&self, p: Point) -> Point {
        std::array::from_fn(|i| self.origin[i] + p[i] * self.sign[i])
    }
    // Verify a rectangular contact strip. Its midpoint must lie in the
    // face and no trim except the shared corner may enter the strip.
    fn contact(&self, b: &Brep, face: FaceId, shared: EdgeId, axis: usize, reach: f64) -> bool {
        let mut p = [0.; 2];
        p[axis] = reach * 0.5;
        let probe = vector(self.plane.world(self.world(p), self.mid));
        if !matches!(measure::face_at(b,probe),Some((id,d)) if id==face && d<=LINEAR) {
            return false;
        }
        for &lp in &b.face(face).loops {
            for &co in &b.lp(lp).coedges {
                let id = b.coedge(co).edge;
                if id == shared {
                    continue;
                }
                let e = b.edge(id);
                let project = |pt| {
                    let q = self.plane.local(array(pt));
                    [
                        (q[axis] - self.origin[axis]) * self.sign[axis],
                        q[2] - self.mid,
                    ]
                };
                let ([x, y], [u, v]) = match &e.curve {
                    Some(Curve::Line(_)) => (
                        project(b.vertex(e.start).point),
                        project(b.vertex(e.end).point),
                    ),
                    Some(Curve::Circle(c)) => {
                        let [x, y] = project(c.frame.origin);
                        let r = c.radius;
                        ([x - r, y - r], [x + r, y + r])
                    }
                    _ => return false,
                };
                if x.min(u) < reach + LINEAR
                    && x.max(u) > -LINEAR
                    && y.min(v) < self.half + LINEAR
                    && y.max(v) > -self.half - LINEAR
                {
                    return false;
                }
            }
        }
        true
    }
    fn polygon(&self, ends: [Point; 2]) -> Option<(Vec<Point>, Point)> {
        // Work in the empty quadrant with a falling diagonal from left
        // to right. The corner must project strictly between the ends.
        let [mut a, mut b] = ends.map(|p| self.local(p));
        if a[0] > b[0] {
            std::mem::swap(&mut a, &mut b)
        }
        let dx = b[0] - a[0];
        let dy = a[1] - b[1];
        if dx <= LINEAR || dy <= LINEAR {
            return None;
        }
        let height = a[1] + a[0] * dy / dx;
        let width = b[0] + b[1] * dx / dy;
        let wall = if a[0] > 0. {
            a[1] - a[0] * dx / dy
        } else {
            height
        };
        let floor = if b[1] > 0. {
            b[0] - b[1] * dy / dx
        } else {
            width
        };
        if wall <= LINEAR || floor <= LINEAR || !wall.is_finite() || !floor.is_finite() {
            return None;
        }
        let mut points = vec![[0., 0.], [floor, 0.]];
        if b[1] > 0. {
            points.push(b)
        }
        if a[0] > 0. {
            points.push(a)
        }
        points.push([0., wall]);
        if self.sign[0] != self.sign[1] {
            points.reverse()
        }
        Some((
            points.into_iter().map(|p| self.world(p)).collect(),
            [floor, wall],
        ))
    }
}

pub(crate) fn section(
    b: &Brep,
    plane: Plane,
    mid: f64,
    width: f64,
    ends: [Point; 2],
) -> crate::Result<Section> {
    let mut result = None;
    for co in b.coedge_ids() {
        let edge = b.coedge(co).edge;
        let e = b.edge(edge);
        if !matches!(e.curve, Some(Curve::Line(_))) {
            continue;
        }
        let Some(other) = b.partner(co) else { continue };
        let wall = b.coedge_face(co);
        let floor = b.coedge_face(other);
        let (Some(n), Some(m)) = (normal(b, wall, plane), normal(b, floor, plane)) else {
            continue;
        };
        if n[1].hypot(n[2]) > ANGULAR || m[0].hypot(m[2]) > ANGULAR {
            continue;
        }
        let [x, y, z] = plane.local(array(b.vertex(e.start).point));
        let w = plane.local(array(b.vertex(e.end).point))[2];
        let half = width / 2.;
        if mid - half <= z.min(w) + LINEAR || mid + half >= z.max(w) - LINEAR {
            continue;
        }
        let corner = Corner {
            plane,
            origin: [x, y],
            sign: [n[0].signum(), m[1].signum()],
            mid,
            half,
        };
        let Some((points, [u, v])) = corner.polygon(ends) else {
            continue;
        };
        if !corner.contact(b, floor, edge, 0, u) || !corner.contact(b, wall, edge, 1, v) {
            continue;
        }
        let boundary = points
            .iter()
            .zip(points.iter().cycle().skip(1))
            .map(|(&a, &b)| Edge::Line(a, b))
            .collect();
        if result
            .replace(Section::Contours(vec![vec![boundary]]))
            .is_some()
        {
            return Err(crate::Error::model("ambiguous rib corner"));
        }
    }
    result.ok_or_else(|| crate::Error::model("rib needs two clear perpendicular support faces"))
}
