//! Continuous separation of the normal disks of a closed cubic rail.
use super::StepResult;
use springrep::{geom::BSpline, math::Vec3};

#[derive(Clone, Copy)]
struct Span {
    p: [Vec3; 4],
    a: f64,
    b: f64,
}

impl Span {
    fn split(self) -> [Self; 2] {
        let [p, q, r, s] = self.p;
        let u = (p + q) * 0.5;
        let v = (q + r) * 0.5;
        let w = (r + s) * 0.5;
        let x = (u + v) * 0.5;
        let y = (v + w) * 0.5;
        let m = (x + y) * 0.5;
        let t = self.a + (self.b - self.a) * 0.5;
        [
            Self {
                p: [p, u, x, m],
                a: self.a,
                b: t,
            },
            Self {
                p: [m, y, w, s],
                a: t,
                b: self.b,
            },
        ]
    }

    fn derivatives(self) -> [Vec3; 3] {
        std::array::from_fn(|i| (self.p[i + 1] - self.p[i]) * 3.)
    }

    fn length_bound(self, error: f64) -> f64 {
        self.p.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>() + 6. * error
    }

    fn curvature_bound(self, error: f64) -> Option<f64> {
        let dir = (self.p[3] - self.p[0]).unit()?;
        let d = self.derivatives();
        // The derivative lies in the quadratic control hull. Projection
        // onto the chord gives a lower bound on speed.
        let speed = d.iter().map(|v| v.dot(dir)).fold(f64::INFINITY, f64::min) - 8. * error;
        if speed <= 0. {
            return None;
        }
        // Curvature ≤ |C''|/|C'|²; C'' lies in its linear control hull.
        let second = ((d[1] - d[0]).norm().max((d[2] - d[1]).norm())) * 2. + 24. * error;
        Some(second / (speed * speed))
    }

    fn projection(self, dir: Vec3, radius: f64, error: f64) -> (f64, f64) {
        let lo = self
            .p
            .iter()
            .map(|p| p.dot(dir))
            .fold(f64::INFINITY, f64::min);
        let hi = self
            .p
            .iter()
            .map(|p| p.dot(dir))
            .fold(f64::NEG_INFINITY, f64::max);
        let d = self.derivatives();
        let max_speed = d.iter().map(|d| d.norm()).fold(0., f64::max) + 8. * error;
        let min_dot = d.iter().map(|d| d.dot(dir)).fold(f64::INFINITY, f64::min);
        let max_dot = d
            .iter()
            .map(|d| d.dot(dir))
            .fold(f64::NEG_INFINITY, f64::max);
        // Every normal disk's support along dir is bounded by
        // r*sqrt(1-(T·dir)²). A sign-consistent derivative control
        // projection provides a conservative lower bound on |T·dir|.
        let cosine = ((min_dot.max(-max_dot) - 8. * error) / max_speed).clamp(0., 1.);
        let support = radius * (1. - cosine * cosine).max(0.).sqrt() + error;
        (lo - support, hi + support)
    }
}

/// For a contiguous regular arc of length L, curvature ≤K and rK<1,
/// L*K<π proves pairwise disjoint normal disks. Project onto the tangent at
/// the arc-length midpoint: the chord contributes at least
/// 2*sin(Kℓ/2)/K and the two disks contribute at most 2*r*sin(Kℓ/2)
/// for any distinct pair whose arc separation ℓ≤L.
fn locally_clear(spans: &[Span], radius: f64, error: f64) -> bool {
    let mut k: f64 = 0.;
    let mut length = 0.;
    for span in spans {
        let Some(bound) = span.curvature_bound(error) else {
            return false;
        };
        k = k.max(bound);
        length += span.length_bound(error);
    }
    k * (radius + error) < 1. && k * length < std::f64::consts::PI
}

fn partition(
    span: Span,
    radius: f64,
    error: f64,
    depth: u32,
    out: &mut Vec<Span>,
) -> StepResult<()> {
    if out.len() >= 4096 || depth >= 24 {
        return Err("closed tube curvature or local clearance cannot be resolved".into());
    }
    if locally_clear(&[span], radius, error) {
        out.push(span);
    } else {
        for child in span.split() {
            partition(child, radius, error, depth + 1, out)?;
        }
    }
    Ok(())
}

fn separate(a: Span, b: Span, dir: Vec3, radius: f64, error: f64) -> bool {
    let (alo, ahi) = a.projection(dir, radius, error);
    let (blo, bhi) = b.projection(dir, radius, error);
    ahi < blo || bhi < alo
}

fn pair_clear(
    a: Span,
    b: Span,
    period: (f64, f64),
    radius: f64,
    error: f64,
    depth: u32,
    budget: &mut usize,
) -> bool {
    if *budget == 0 {
        return false;
    }
    *budget -= 1;
    let adjacent = a.b == b.a
        || b.b == a.a
        || (a.a == period.0 && b.b == period.1)
        || (b.a == period.0 && a.b == period.1);
    if adjacent && locally_clear(&[a, b], radius, error) {
        return true;
    }

    // The choices of directions are heuristics only. A strict disjoint
    // projection is a proof for all curve points and disks in both spans.
    let directions = [
        Some(Vec3::X),
        Some(Vec3::Y),
        Some(Vec3::Z),
        (a.p[3] - a.p[0]).unit(),
        (b.p[3] - b.p[0]).unit(),
        ((b.p[0] + b.p[3]) - (a.p[0] + a.p[3])).unit(),
    ];
    if directions
        .into_iter()
        .flatten()
        .any(|d| separate(a, b, d, radius, error))
    {
        return true;
    }
    if depth >= 28 {
        return false;
    }
    if a.length_bound(error) >= b.length_bound(error) {
        a.split()
            .into_iter()
            .all(|child| pair_clear(child, b, period, radius, error, depth + 1, budget))
    } else {
        b.split()
            .into_iter()
            .all(|child| pair_clear(a, child, period, radius, error, depth + 1, budget))
    }
}

pub(super) fn validate(curve: &BSpline, radius: f64) -> StepResult<()> {
    let period = curve.domain();
    let origin = curve.eval(period.0);
    let error = curve
        .control_points()
        .iter()
        .map(|p| p.norm())
        .fold(0., f64::max)
        * (64. * f64::EPSILON)
        + springrep::tol::LINEAR / 32.;
    let mut params = vec![period.0];
    params.extend(curve.breakpoints(period.0, period.1));
    params.push(period.1);
    let mut spans = Vec::new();
    for pair in params.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let [pa, da, _] = curve.eval_ders(a, 1);
        let [pb, db, _] = curve.eval_ders(b, 1);
        let span = Span {
            p: [
                pa - origin,
                pa - origin + da * ((b - a) / 3.),
                pb - origin - db * ((b - a) / 3.),
                pb - origin,
            ],
            a,
            b,
        };
        partition(span, radius, error, 0, &mut spans)?;
    }
    let mut budget = 1_000_000;
    // Each partitioned span has already certified its own local clearance.
    // Test every pair, including the periodically adjacent endpoint pair.
    // A local proof or strict separation certifies the entire product of
    // parameter intervals; subdivision refines any uncertain hull bounds.
    for (i, &a) in spans.iter().enumerate() {
        for &b in &spans[i + 1..] {
            if !pair_clear(a, b, period, radius, error, 0, &mut budget) {
                return Err(
                    "closed spline tube has intersecting or unresolved normal sections".into(),
                );
            }
        }
    }
    Ok(())
}
