//! Exact recognition of a centered rectangular section from rounded
//! input coordinates. The actual profile vertices are never changed.
use super::{Frame, Vec2, Vec3};
use num_rational::BigRational as Rational;

fn integer(n: i32) -> Rational {
    Rational::from_integer(n.into())
}

#[derive(Clone)]
struct Interval {
    low: Rational,
    high: Rational,
    low_closed: bool,
    high_closed: bool,
}

impl Interval {
    fn point(value: Rational) -> Self {
        Self {
            low: value.clone(),
            high: value,
            low_closed: true,
            high_closed: true,
        }
    }

    fn cell(value: f64) -> Option<Self> {
        let q = Rational::from_float(value)?;
        let low = (Rational::from_float(value.next_down())? + &q) / integer(2);
        let high = (Rational::from_float(value.next_up())? + q) / integer(2);
        // Midpoints are included precisely when the stored significand
        // is even (round-to-nearest, ties-to-even). Signed zero has the
        // same geometric cell as zero.
        let closed = value.to_bits() & 1 == 0;
        Some(Self {
            low,
            high,
            low_closed: closed,
            high_closed: closed,
        })
    }

    fn negate(self) -> Self {
        Self {
            low: -self.high,
            high: -self.low,
            low_closed: self.high_closed,
            high_closed: self.low_closed,
        }
    }

    fn contains_zero(&self) -> bool {
        let zero = integer(0);
        (self.low < zero || self.low == zero && self.low_closed)
            && (self.high > zero || self.high == zero && self.high_closed)
    }
}

#[derive(Clone, PartialEq, Eq)]
struct Point {
    u: Rational,
    v: Rational,
}

impl Point {
    fn along(&self, other: &Self, t: &Rational) -> Self {
        Self {
            u: &self.u + (&other.u - &self.u) * t,
            v: &self.v + (&other.v - &self.v) * t,
        }
    }

    fn product(&self) -> Rational {
        &self.u * &self.v
    }
}

struct Constraint {
    a: i32,
    b: i32,
    limit: Rational,
    closed: bool,
}

impl Constraint {
    fn includes(&self, p: &Point, closure: bool) -> bool {
        let value = &p.u * integer(self.a) + &p.v * integer(self.b);
        value < self.limit || value == self.limit && (closure || self.closed)
    }

    fn intersection(&self, other: &Self) -> Option<Point> {
        let determinant = self.a * other.b - self.b * other.a;
        (determinant != 0).then(|| Point {
            u: (&self.limit * integer(other.b) - &other.limit * integer(self.b))
                / integer(determinant),
            v: (&other.limit * integer(self.a) - &self.limit * integer(other.a))
                / integer(determinant),
        })
    }
}

struct AxisProducts {
    interval: Interval,
    u_nonzero: bool,
    v_nonzero: bool,
}

// For each coordinate, the corners are c +/- u +/- v. Eliminate c,
// including the rail point's cell with coefficients zero. The pairwise
// lower/upper inequalities are necessary and sufficient for a common c.
fn axis_products(cells: [Interval; 5]) -> Option<AxisProducts> {
    let signs = [(-1, -1), (1, -1), (1, 1), (-1, 1), (0, 0)];
    let mut constraints: Vec<Constraint> = Vec::new();
    for (i, lower) in cells.iter().enumerate() {
        for (j, upper) in cells.iter().enumerate() {
            let (a, b) = (signs[j].0 - signs[i].0, signs[j].1 - signs[i].1);
            let limit = &upper.high - &lower.low;
            let closed = lower.low_closed && upper.high_closed;
            // Keep only the tightest inequality of each direction.
            if let Some(existing) = constraints.iter_mut().find(|c| c.a == a && c.b == b) {
                if limit < existing.limit || limit == existing.limit && !closed {
                    *existing = Constraint {
                        a,
                        b,
                        limit,
                        closed,
                    };
                }
            } else {
                constraints.push(Constraint {
                    a,
                    b,
                    limit,
                    closed,
                });
            }
        }
    }

    let includes = |p: &Point, closure| constraints.iter().all(|c| c.includes(p, closure));
    let mut vertices = Vec::new();
    for (i, a) in constraints.iter().enumerate() {
        for b in &constraints[i + 1..] {
            if let Some(p) = a.intersection(b)
                && includes(&p, true)
                && !vertices.contains(&p)
            {
                vertices.push(p);
            }
        }
    }
    // The half-edge constraints bound both coordinates. The centroid
    // of all closure vertices is in the relative interior, including
    // for a segment or a point. It detects empty open-cell regions.
    if vertices.is_empty() {
        return None;
    }
    let n = integer(vertices.len() as i32);
    let center = Point {
        u: vertices.iter().map(|p| &p.u).sum::<Rational>() / &n,
        v: vertices.iter().map(|p| &p.v).sum::<Rational>() / n,
    };
    if !includes(&center, false) {
        return None;
    }
    let zero = integer(0);
    let u_nonzero = vertices.iter().all(|p| p.u > zero) || vertices.iter().all(|p| p.u < zero);
    let v_nonzero = vertices.iter().all(|p| p.v > zero) || vertices.iter().all(|p| p.v < zero);

    // The continuous image uv of a convex feasible region is an
    // interval. Extrema occur at a vertex, a stationary point of a
    // boundary edge, or the origin. All vertex chords lie in the
    // region and include every boundary edge, so no hull sort is needed.
    let mut interval = Interval::point(center.product());
    let mut consider = |p: &Point| {
        let value = p.product();
        let closed = includes(p, false);
        if value < interval.low {
            interval.low = value.clone();
            interval.low_closed = closed;
        } else if value == interval.low {
            interval.low_closed |= closed;
        }
        if value > interval.high {
            interval.high = value;
            interval.high_closed = closed;
        } else if value == interval.high {
            interval.high_closed |= closed;
        }
    };
    let half = integer(1) / integer(2);
    for (i, p) in vertices.iter().enumerate() {
        consider(p);
        for q in &vertices[i + 1..] {
            // Midpoints also track whether a constant-product edge
            // attains its extreme when its endpoints are open.
            consider(&p.along(q, &half));
            let du = &q.u - &p.u;
            let dv = &q.v - &p.v;
            if du != zero && dv != zero {
                let t = -(&p.u * &dv + &p.v * &du) / (integer(2) * du * dv);
                if t > zero && t < integer(1) {
                    consider(&p.along(q, &t));
                }
            }
        }
    }
    let origin = Point {
        u: zero.clone(),
        v: zero,
    };
    if includes(&origin, true) {
        consider(&origin);
    }
    Some(AxisProducts {
        interval,
        u_nonzero,
        v_nonzero,
    })
}

// In a principal plane, the two independent world-coordinate cells
// project exactly into independent local cells. For a nonprincipal
// basis use the exact projection of the represented rail point. This
// conservative singleton avoids claiming independence for correlated
// projections of a world-coordinate rounding box.
fn rail_cell(point: Vec3, origin: Vec3, axis: Vec3) -> Option<Interval> {
    let terms = [
        (point.x, origin.x, axis.x),
        (point.y, origin.y, axis.y),
        (point.z, origin.z, axis.z),
    ];
    if let Some(&(p, o, a)) = terms.iter().find(|(_, _, a)| a.abs() == 1.)
        && terms.iter().filter(|(_, _, a)| *a != 0.).count() == 1
    {
        let offset = Rational::from_float(o)?;
        let mut cell = Interval::cell(p)?;
        cell.low -= &offset;
        cell.high -= offset;
        return Some(if a < 0. { cell.negate() } else { cell });
    }
    let mut value = integer(0);
    for (p, o, a) in terms {
        value += (Rational::from_float(p)? - Rational::from_float(o)?) * Rational::from_float(a)?;
    }
    Some(Interval::point(value))
}

pub(super) fn centered(corners: [Vec2; 4], frame: &Frame, point: Vec3) -> bool {
    let solve = || -> Option<bool> {
        let axis = |values: [f64; 4], direction| {
            axis_products([
                Interval::cell(values[0])?,
                Interval::cell(values[1])?,
                Interval::cell(values[2])?,
                Interval::cell(values[3])?,
                rail_cell(point, frame.origin, direction)?,
            ])
        };
        let x = axis(corners.map(|p| p.x), frame.x)?;
        let y = axis(corners.map(|p| p.y), frame.y)?;
        // Every permissible half-edge must be nonzero in at least one
        // component. The two independent product intervals can then
        // achieve orthogonality exactly iff their sum contains zero.
        let dot = Interval {
            low: &x.interval.low + &y.interval.low,
            high: &x.interval.high + &y.interval.high,
            low_closed: x.interval.low_closed && y.interval.low_closed,
            high_closed: x.interval.high_closed && y.interval.high_closed,
        };
        Some((x.u_nonzero || y.u_nonzero) && (x.v_nonzero || y.v_nonzero) && dot.contains_zero())
    };
    solve().unwrap_or(false)
}
