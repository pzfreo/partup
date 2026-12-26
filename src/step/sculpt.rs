//! Sample the complete sculpt and its subsequent prismatic features as
//! one implicit solid. Surface nets use one dual vertex per crossing cell.
use super::*;
use crate::ir::{BoxTool, Plane, SculptOp};
use springrep::profile::region::Region;
fn regions(s: &Section) -> StepResult<Vec<Region>> {
    profiles_for(s)?
        .iter()
        .map(|p| Ok(Region::of(p)?))
        .collect()
}
// Include the entire supporting circle for arcs so no extremum is lost.
fn extent_points(shapes: &[Region]) -> impl Iterator<Item = Vec2> + '_ {
    shapes
        .iter()
        .flat_map(|region| region.segs())
        .flat_map(|seg| match seg.geom {
            springrep::profile::region::Geom::Line { a, b } => [a, b],
            springrep::profile::region::Geom::Arc { c, r, .. } => {
                [c - Vec2::new(r, r), c + Vec2::new(r, r)]
            }
        })
}
fn distance(shapes: &[Region], p: Vec2) -> f64 {
    shapes
        .iter()
        .map(|r| {
            let d = r
                .segs()
                .map(|s| s.geom.closest(p).0)
                .fold(f64::INFINITY, f64::min);
            if r.contains(p) { -d } else { d }
        })
        .fold(f64::INFINITY, f64::min)
}
fn box_distance(a: f64, b: f64) -> f64 {
    a.max(0.).hypot(b.max(0.)) + a.max(b).min(0.)
}
pub(super) fn build(m: &Model) -> StepResult<Brep> {
    let Motion::Sculpt {
        origin,
        radius,
        center,
        diameters,
        blend,
        detail,
    } = m.first.motion
    else {
        unreachable!()
    };
    if m.hole.is_some() {
        return Err("named holes on sculpts unsupported".into());
    }
    let slab = regions(&m.first.section)?;
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut extend = |q: [f64; 3]| {
        for k in 0..3 {
            low[k] = low[k].min(q[k]);
            high[k] = high[k].max(q[k]);
        }
    };
    let radii = diameters.map(|d| d / 2.);
    let shortest = radii.into_iter().fold(f64::INFINITY, f64::min);
    for sign in [-1., 1.] {
        extend(std::array::from_fn(|k| center[k] + sign * radii[k]));
    }
    let mut bounds =
        |regions: &[Region], plane: crate::ir::Plane, base: f64, height: f64, shift: [f64; 3]| {
            for p in extent_points(regions) {
                for w in [base, base + height] {
                    extend(array(vector(shift) + vector(plane.world([p.x, p.y], w))));
                }
            }
        };
    bounds(
        &slab,
        m.first.plane,
        -m.first.height / 2.,
        m.first.height,
        origin,
    );
    let mut ops = vec![];
    for op in &m.following {
        let Operation::Sweep(f) = op else {
            return Err("sculpt requires prismatic tools".into());
        };
        if !matches!(f.motion, Motion::Linear | Motion::Through) {
            return Err("unsupported sculpt tool".into());
        }
        let shapes = regions(&f.section)?;
        if f.op == Boolean::Add {
            bounds(&shapes, f.plane, f.base, f.height, [0.; 3]);
        }
        ops.push((f, shapes));
    }
    let field = |q: [f64; 3]| {
        let p = array(vector(q) - vector(origin));
        let slab_d = box_distance(
            distance(&slab, Vec2::new(p[0], p[1])) + radius,
            p[2].abs() - m.first.height / 2. + radius,
        ) - radius;
        let ball =
            (vector(std::array::from_fn(|k| (q[k] - center[k]) / radii[k])).norm() - 1.) * shortest;
        let mut d = slab_d.min(ball);
        if blend > 0. {
            d -= (blend - (slab_d - ball).abs()).max(0.).powi(2) / (4. * blend);
        }
        for (f, shapes) in &ops {
            if d > detail * 2. && f.op != Boolean::Add {
                continue;
            }
            let [x, y, w] = f.plane.local(q);
            let z = if f.motion == Motion::Through {
                f64::NEG_INFINITY
            } else {
                (f.base - w).max(w - f.base - f.height)
            };
            let tool = box_distance(distance(shapes, Vec2::new(x, y)), z);
            d = match f.op {
                Boolean::Cut => d.max(-tool),
                Boolean::Add => d.min(tool),
                Boolean::Intersect => d.max(tool),
            };
        }
        d
    };
    let padding = blend + 2.317 * detail;
    nets(
        low.map(|x| x - padding),
        high.map(|x| x + padding),
        detail,
        field,
    )
}
fn nets(lo: [f64; 3], hi: [f64; 3], h: f64, field: impl Fn([f64; 3]) -> f64) -> StepResult<Brep> {
    let [nx, ny, nz] = std::array::from_fn(|i| ((hi[i] - lo[i]) / h).ceil() as usize);
    let n = nx.saturating_mul(ny).saturating_mul(nz);
    if n > 4_000_000 || nx < 3 || ny < 3 || nz < 3 {
        return Err("sculpt sampling limit".into());
    }
    let pos = |i: usize| {
        [
            lo[0] + (i % nx) as f64 * h,
            lo[1] + (i / nx % ny) as f64 * h,
            lo[2] + (i / (nx * ny)) as f64 * h,
        ]
    };
    let values = (0..n).map(|i| field(pos(i))).collect::<Vec<_>>();
    surface(lo, [nx, ny, nz], h, values, false)
}
fn surface(
    lo: [f64; 3],
    [nx, ny, nz]: [usize; 3],
    h: f64,
    values: Vec<f64>,
    reduce: bool,
) -> StepResult<Brep> {
    let n = values.len();
    let strides = [1, nx, nx * ny];
    let pos = |i: usize| {
        [
            lo[0] + (i % nx) as f64 * h,
            lo[1] + (i / nx % ny) as f64 * h,
            lo[2] + (i / (nx * ny)) as f64 * h,
        ]
    };
    let mut ids = vec![u32::MAX; n];
    let mut points = vec![];
    let mut faces = vec![];
    for z in 1..nz {
        for y in 1..ny {
            for x in 1..nx {
                let i = x + y * nx + z * nx * ny;
                let mut total = Vec3::ZERO;
                let mut count = 0;
                for (k, &s) in strides.iter().enumerate() {
                    let a = strides[(k + 1) % 3];
                    let b = strides[(k + 2) % 3];
                    for j in [i, i - a, i - b, i - a - b] {
                        let (p, q) = (values[j], values[j - s]);
                        if (p < 0.) == (q < 0.) {
                            continue;
                        }
                        total +=
                            vector(pos(j)) + (vector(pos(j - s)) - vector(pos(j))) * (p / (p - q));
                        count += 1;
                    }
                }
                if count == 0 {
                    continue;
                }
                ids[i] = points.len() as u32;
                points.push(total * (1. / count as f64));
                for (k, &s) in strides.iter().enumerate() {
                    let a = strides[(k + 1) % 3];
                    let b = strides[(k + 2) % 3];
                    let j = i - a - b;
                    if (values[j] < 0.) == (values[j - s] < 0.) {
                        continue;
                    }
                    let mut quad = [ids[j], ids[i - b], ids[i], ids[i - a]];
                    if quad.contains(&u32::MAX) {
                        return Err("sculpt surface reaches sampling boundary".into());
                    }
                    if values[j] < 0. {
                        quad.reverse();
                    }
                    let [a, b, c, d] = quad;
                    faces.extend([[a, b, c], [a, c, d]]);
                }
            }
        }
    }
    if reduce {
        let mut sums = vec![(Vec3::ZERO, 0usize); points.len()];
        for face in &faces {
            for k in 0..3 {
                let (s, n) = &mut sums[face[k] as usize];
                *s += points[face[(k + 1) % 3] as usize];
                *n += 1;
            }
        }
        for (p, (s, n)) in points.iter_mut().zip(sums) {
            if n > 0 {
                *p = *p * 0.55 + s * (0.45 / n as f64);
            }
        }
        simplify::reduce(&points, &mut faces, h);
    }
    Ok(springrep::mesh::solid(&points, &faces)?)
}

// Evaluate a swept, variable-radius ellipsoid in coordinates scaled by
// the mean segment radii. A single station represents an ellipsoid.
type P = [f64; 3];
fn union_distance(d: f64, shape: f64, blend: f64) -> f64 {
    d.min(shape) - (blend - (d - shape).abs()).max(0.).powi(2) / (4. * blend.max(1e-9))
}
// Build each planar distance field once, even for paired or nested groups.
struct Prepared<'a> {
    source: &'a crate::ir::Brush,
    slab: Option<SlabField>,
    sampled: std::cell::Cell<bool>,
    children: Vec<Prepared<'a>>,
}
impl<'a> Prepared<'a> {
    fn new(source: &'a crate::ir::Brush) -> StepResult<Self> {
        let slab = source
            .slab
            .as_ref()
            .map(|s| SlabField::new(&s.section, s.plane, s.height, s.radius, source.blend))
            .transpose()?;
        let children = source
            .children
            .iter()
            .map(Self::new)
            .collect::<StepResult<_>>()?;
        Ok(Self {
            source,
            slab,
            children,
            sampled: Default::default(),
        })
    }
    fn complete(&self) -> bool {
        (self.slab.is_none() || self.sampled.get()) && self.children.iter().all(Self::complete)
    }
}
fn brush(b: &Prepared, p: P) -> f64 {
    let d = single(b, p);
    if b.source.pair {
        d.min(single(b, [-p[0], p[1], p[2]]))
    } else {
        d
    }
}
// Invert the X, then Y, then Z rotations about the tool centre.
fn local_point(mut p: P, turn: P) -> P {
    for k in (0..3).rev() {
        let (s, t) = turn[k].sin_cos();
        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
        (p[i], p[j]) = (p[i] * t + p[j] * s, p[j] * t - p[i] * s);
    }

    p
}
fn single(node: &Prepared, mut p: P) -> f64 {
    let b = node.source;
    if !node.children.is_empty() {
        for (x, t) in p.iter_mut().zip(b.origin) {
            *x -= t;
        }
        return node.children.iter().fold(f64::INFINITY, |d, c| {
            union_distance(d, brush(c, p), c.source.blend)
        });
    }
    if let Some(s) = &node.slab {
        let [u, v, w] = s.axes;
        let d = distance(&s.shapes, Vec2::new(p[u], p[v])) + s.radius;
        let field = box_distance(d, p[w].abs() - s.half + s.radius) - s.radius;
        if field < 0. {
            node.sampled.set(true);
        }
        return field;
    }
    let mut best = f64::INFINITY;
    if b.stations.len() == 1 {
        let (c, r) = b.stations[0];
        for k in 0..3 {
            p[k] -= c[k];
        }
        return ellipsoid(local_point(p, b.turn), r);
    }
    for pair in b.stations.windows(2) {
        let [(a, r), (c, u)] = [pair[0], pair[1]];
        let mut numerator = 0.;
        let mut denominator = 0.;
        for k in 0..3 {
            let scale = (r[k] + u[k]).recip();
            let delta = (c[k] - a[k]) * scale;
            numerator += (p[k] - a[k]) * delta * scale;
            denominator += delta * delta;
        }
        let t = (numerator / denominator.max(1e-20)).clamp(0., 1.);
        best = best.min(ellipsoid(
            std::array::from_fn(|k| p[k] - a[k] - t * (c[k] - a[k])),
            std::array::from_fn(|k| r[k] + t * (u[k] - r[k])),
        ));
    }
    best
}
fn ellipsoid(p: P, r: P) -> f64 {
    let v = vector(std::array::from_fn(|i| p[i] / r[i]));
    let n = v.norm();
    if n < 1e-9 {
        return -r.into_iter().fold(f64::INFINITY, f64::min);
    }
    n * (n - 1.) / vector(std::array::from_fn(|i| p[i] / (r[i] * r[i]))).norm()
}
fn bounds(node: &Prepared) -> (P, P) {
    let b = node.source;
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for (c, r) in &b.stations {
        for k in 0..3 {
            let radius = if b.turn == [0.; 3] {
                r[k]
            } else {
                vector(*r).norm()
            };
            let pad = radius + b.blend + b.by.unwrap_or(0.).abs();
            low[k] = low[k].min(c[k] - pad);
            high[k] = high[k].max(c[k] + pad);
        }
    }
    if let Some(s) = &node.slab {
        s.extend(&mut low, &mut high);
    }
    for child in &node.children {
        let (a, c) = bounds(child);
        for k in 0..3 {
            low[k] = low[k].min(a[k] - b.blend);
            high[k] = high[k].max(c[k] + b.blend);
        }
    }
    for k in 0..3 {
        low[k] += b.origin[k];
        high[k] += b.origin[k];
    }
    if b.pair {
        high[0] = high[0].max(-low[0]);
        low[0] = -high[0];
    }
    (low, high)
}
struct SlabField {
    shapes: Vec<Region>,
    axes: [usize; 3],
    middle: f64,
    half: f64,
    radius: f64,
    blend: f64,
}
impl SlabField {
    fn new(
        section: &Section,
        plane: Plane,
        height: f64,
        radius: f64,
        blend: f64,
    ) -> StepResult<Self> {
        // Centred slabs are invariant under reversal of their plane normal.
        let axes = match plane {
            Plane::Xy => [0, 1, 2],
            Plane::Yz => [1, 2, 0],
            Plane::Xz => [0, 2, 1],
        };
        Ok(Self {
            shapes: regions(section)?,
            axes,
            middle: 0.,
            half: height / 2.,
            radius,
            blend,
        })
    }
    fn extend(&self, a: &mut P, c: &mut P) {
        let [u, v, w] = self.axes;
        for p in extent_points(&self.shapes) {
            a[u] = a[u].min(p.x - self.blend);
            a[v] = a[v].min(p.y - self.blend);
            c[u] = c[u].max(p.x + self.blend);
            c[v] = c[v].max(p.y + self.blend);
        }
        a[w] = a[w].min(self.middle - self.half - self.blend);
        c[w] = c[w].max(self.middle + self.half + self.blend);
    }
    fn paint(&self, grid: &mut Grid) -> StepResult<()> {
        let mut sampled = false;
        let [u, v, w] = self.axes;
        let [nx, ny, _] = grid.size;
        let stride = [1, nx, nx * ny];
        let r = self.radius;
        for y in 0..grid.size[v] {
            for x in 0..grid.size[u] {
                let p = Vec2::new(
                    grid.lo[u] + x as f64 * grid.h,
                    grid.lo[v] + y as f64 * grid.h,
                );
                let d = distance(&self.shapes, p) + r;
                for z in 0..grid.size[w] {
                    let normal = grid.lo[w] + z as f64 * grid.h - self.middle;
                    let field = box_distance(d, normal.abs() - self.half + r) - r;
                    let cell = &mut grid.v[x * stride[u] + y * stride[v] + z * stride[w]];
                    sampled |= field < 0.;
                    *cell = union_distance(*cell, field, self.blend);
                }
            }
        }
        if !sampled {
            return Err("no slab interior at this sampling detail".into());
        }
        Ok(())
    }
}
struct Grid {
    lo: P,
    h: f64,
    size: [usize; 3],
    v: Vec<f64>,
}
impl Grid {
    fn new(low: P, high: P, h: f64) -> StepResult<Self> {
        // Bound peak voxel memory tightly on 32-bit WASM targets.
        const MAX_VOXELS: usize = if cfg!(target_arch = "wasm32") {
            4_000_000
        } else {
            48_000_000
        };
        let lo = low.map(|x| x - 3.317 * h);
        let size = std::array::from_fn(|k| ((high[k] - lo[k]) / h + 6.) as usize);
        let n = size.into_iter().fold(1usize, usize::saturating_mul);
        if n > MAX_VOXELS || size.iter().any(|s| *s < 5) {
            return Err("sampling limit".into());
        }
        Ok(Self {
            lo,
            h,
            size,
            v: vec![f64::INFINITY; n],
        })
    }
    fn range(&self, k: usize, a: f64, b: f64) -> std::ops::Range<usize> {
        (((a - self.lo[k]) / self.h) as usize)
            ..(((b - self.lo[k]) / self.h + 2.) as usize).min(self.size[k])
    }
    fn paint(&mut self, node: &Prepared) -> StepResult<()> {
        let b = node.source;
        let (a, c) = bounds(node);
        let [nx, ny, _] = self.size;
        for z in self.range(2, a[2], c[2]) {
            for y in self.range(1, a[1], c[1]) {
                for x in self.range(0, a[0], c[0]) {
                    let p = std::array::from_fn(|i| self.lo[i] + [x, y, z][i] as f64 * self.h);
                    let d = &mut self.v[x + nx * (y + ny * z)];
                    let shape = brush(node, p);
                    if let Some(by) = b.by {
                        let t = (1. - shape.max(0.) / b.blend.max(1e-9)).clamp(0., 1.);
                        *d -= by * t * t * (3. - 2. * t);
                    } else {
                        *d = union_distance(*d, shape, b.blend);
                    }
                }
            }
        }
        if !node.complete() {
            return Err("no slab interior at this sampling detail".into());
        }
        Ok(())
    }
    fn subtract_boxes(&mut self, tools: &[BoxTool], blend: f64) {
        let [nx, ny, _] = self.size;
        for tool in tools {
            let radius = vector(tool.half).norm() + blend + 2. * self.h;
            let distance = |p: P| {
                let q = local_point(std::array::from_fn(|i| p[i] - tool.at[i]), tool.turn);
                let [x, y, z]: P = std::array::from_fn(|i| q[i].abs() - tool.half[i]);
                box_distance(box_distance(x, y), z)
            };
            let [cx, cy, cz] = tool.at;
            let lo = if tool.pair { -cx.abs() } else { cx };
            let hi = if tool.pair { cx.abs() } else { cx };
            for z in self.range(2, cz - radius, cz + radius) {
                for y in self.range(1, cy - radius, cy + radius) {
                    for x in self.range(0, lo - radius, hi + radius) {
                        let cell = &mut self.v[x + nx * (y + ny * z)];
                        if *cell > blend + 2. * self.h {
                            continue;
                        }
                        let p: P =
                            std::array::from_fn(|i| self.lo[i] + [x, y, z][i] as f64 * self.h);
                        let mut d = distance(p);
                        if tool.pair {
                            d = d.min(distance([-p[0], p[1], p[2]]));
                        }
                        *cell = -union_distance(-*cell, d, blend);
                    }
                }
            }
        }
    }
    fn cut(&mut self, op: &Operation) -> StepResult<()> {
        let [nx, ny, _] = self.size;
        let mut changed = false;
        let tool = match op {
            Operation::Sweep(f) if f.op == Boolean::Cut => Some(match &f.motion {
                Motion::PlacedBore(_) => (f.base, f64::INFINITY, regions(&f.section)?, None),
                Motion::Linear | Motion::Placed(_) => {
                    (f.base, f.base + f.height, regions(&f.section)?, None)
                }
                Motion::Loft { sections } if sections.len() == 2 => (
                    sections[0].0,
                    sections[1].0,
                    regions(&sections[0].1)?,
                    Some(regions(&sections[1].1)?),
                ),
                _ => return Err("unsupported sculpt sweep".into()),
            }),
            Operation::Split { .. } => None,
            _ => return Err("unsupported sculpt operation".into()),
        };
        for (i, d) in self.v.iter_mut().enumerate() {
            if *d > self.h * 2. {
                continue;
            }
            let p = std::array::from_fn(|k| {
                self.lo[k] + [i % nx, i / nx % ny, i / nx / ny][k] as f64 * self.h
            });
            let cut = match (op, &tool) {
                (
                    Operation::Split {
                        plane,
                        positive,
                        at,
                        ..
                    },
                    _,
                ) => (plane.local(p)[2] - at) * if *positive { 1. } else { -1. },
                (Operation::Sweep(f), Some((a, b, r, s))) => {
                    let [x, y, w] =
                        if let Motion::Placed(frame) | Motion::PlacedBore(frame) = &f.motion {
                            let q = vector(p) - vector(frame.origin);
                            let z = vector(frame.z);
                            let u = vector(frame.x);
                            [q.dot(u), q.dot(z.cross(u)), q.dot(z)]
                        } else {
                            f.plane.local(p)
                        };
                    let end = (a.min(*b) - w).max(w - a.max(*b));
                    if end > self.h * 2. {
                        continue;
                    }
                    let q = Vec2::new(x, y);
                    let mut dist = distance(r, q);
                    if let Some(top) = s {
                        dist += ((w - a) / (b - a)).clamp(0., 1.) * (distance(top, q) - dist);
                    }
                    box_distance(dist, end)
                }
                _ => unreachable!(),
            };
            changed |= *d < 0. && cut < 0.;
            *d = d.max(-cut);
        }
        if !changed {
            return Err(format!(
                "sampled tool misses stock: {}",
                match op {
                    Operation::Sweep(f) => &f.feature,
                    _ => "split",
                }
            )
            .into());
        }
        Ok(())
    }
}
pub(super) fn sample(m: &Model) -> StepResult<Brep> {
    if m.hole.is_some() {
        return Err("unsupported sampled hole".into());
    }
    let mut additions = BTreeMap::new();
    let mut grid = match &m.first.motion {
        Motion::Limbs(ops, h, round) => {
            let mut a = [f64::INFINITY; 3];
            let mut c = [f64::NEG_INFINITY; 3];
            let seed = round
                .map(|r| SlabField::new(&m.first.section, m.first.plane, m.first.height, r, 0.))
                .transpose()?;
            if let Some(s) = &seed {
                s.extend(&mut a, &mut c);
            }
            let mut slabs = Vec::new();
            let mut brushes = Vec::new();
            for op in ops {
                match op {
                    SculptOp::Paint(b) => {
                        let prepared = Prepared::new(b)?;
                        let (l, u) = bounds(&prepared);
                        brushes.push(prepared);
                        for k in 0..3 {
                            a[k] = a[k].min(l[k]);
                            c[k] = c[k].max(u[k]);
                        }
                    }
                    SculptOp::Slab {
                        section,
                        plane,
                        height,
                        radius,
                        blend,
                    } => {
                        let slab = SlabField::new(section, *plane, *height, *radius, *blend)?;
                        slab.extend(&mut a, &mut c);
                        slabs.push(slab);
                    }
                    SculptOp::Cut(..) => {}
                    _ => return Err("unsupported sculpt operation".into()),
                }
            }
            // An independent extrusion can extend past the brush bounds.
            // Size the shared grid first, then apply each tool in history order.
            for (i, op) in m.following.iter().enumerate() {
                if let Operation::Sweep(f) = op
                    && f.op == Boolean::Add
                    && f.motion == Motion::Linear
                    && f.support.is_none()
                {
                    let mut field = SlabField::new(&f.section, f.plane, f.height.abs(), 0., 0.)?;
                    field.middle = f.plane.world([0., 0.], f.base + f.height / 2.)[field.axes[2]];
                    field.extend(&mut a, &mut c);
                    additions.insert(i, field);
                }
            }
            let mut grid = Grid::new(a, c, *h)?;
            if let Some(s) = seed {
                s.paint(&mut grid)?;
            }
            let mut fields = slabs.into_iter();
            let mut brushes = brushes.into_iter();
            for op in ops {
                match op {
                    SculptOp::Paint(_) => {
                        grid.paint(&brushes.next().ok_or("missing brush field")?)?
                    }
                    SculptOp::Slab { .. } => fields
                        .next()
                        .ok_or("missing slab field")?
                        .paint(&mut grid)?,
                    SculptOp::Cut(tools, blend) => grid.subtract_boxes(tools, *blend),
                    _ => return Err("unsupported sculpt operation".into()),
                }
            }
            grid
        }
        Motion::Mesh(facets) => raster(facets)?,
        _ => unreachable!(),
    };
    for (i, op) in m.following.iter().enumerate() {
        if let Some(field) = additions.get(&i) {
            field.paint(&mut grid)?;
        } else {
            grid.cut(op)?;
        }
    }
    for v in &mut grid.v {
        *v = v.clamp(-grid.h * 2., grid.h * 2.);
    }
    grid.resolve_saddles();
    surface(grid.lo, grid.size, grid.h, grid.v, true)
}
// Watertight 2D point-in-triangle test via symbolic perturbation p -> p + (ε, ε²).
// Canonicalizing each edge by endpoint order guarantees exact anti-symmetry across
// shared edges even with floating-point rounding.
fn edge_positive_ccw(p: [f64; 2], u: [f64; 2], v: [f64; 2]) -> bool {
    let (a, b, flipped) = match u[0].total_cmp(&v[0]).then_with(|| u[1].total_cmp(&v[1])) {
        std::cmp::Ordering::Less => (u, v, false),
        std::cmp::Ordering::Greater => (v, u, true),
        std::cmp::Ordering::Equal => return false,
    };
    let e = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    let pos = if e != 0. {
        e > 0.
    } else if a[1] != b[1] {
        a[1] > b[1]
    } else {
        b[0] > a[0]
    };
    pos ^ flipped
}

fn contains_xz(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2], det: f64) -> bool {
    let (v0, v1, v2) = if det > 0. { (a, b, c) } else { (a, c, b) };
    edge_positive_ccw(p, v0, v1) && edge_positive_ccw(p, v1, v2) && edge_positive_ccw(p, v2, v0)
}

// Scan Y crossings of the projected triangles using nonzero winding.
fn raster(facets: &[[P; 3]]) -> StepResult<Grid> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in facets.iter().flatten() {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    const RASTER_STEPS: f64 = if cfg!(target_arch = "wasm32") {
        190.
    } else {
        450.
    };
    let h = (vector(hi) - vector(lo)).norm() / RASTER_STEPS;
    let mut g = Grid::new(lo, hi, h)?;
    let [nx, ny, nz] = g.size;
    let mut rays = vec![vec![]; nx * nz];
    for &[a, b, c] in facets {
        let det = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
        if !det.is_finite() || det.abs() < 1e-14 {
            continue;
        }
        let pa = [a[0], a[2]];
        let pb = [b[0], b[2]];
        let pc = [c[0], c[2]];
        let range = |i: usize| g.range(i, a[i].min(b[i]).min(c[i]), a[i].max(b[i]).max(c[i]));
        for z in range(2) {
            let pz = g.lo[2] + z as f64 * h;
            for x in range(0) {
                let px = g.lo[0] + x as f64 * h;
                if contains_xz([px, pz], pa, pb, pc, det) {
                    let dx = px - a[0];
                    let dz = pz - a[2];
                    let t = (dx * (c[2] - a[2]) - dz * (c[0] - a[0])) / det;
                    let u = (dz * (b[0] - a[0]) - dx * (b[2] - a[2])) / det;
                    rays[x + nx * z].push((
                        a[1] + t * (b[1] - a[1]) + u * (c[1] - a[1]),
                        det.signum() as i32,
                    ));
                }
            }
        }
    }
    for (i, ray) in rays.iter_mut().enumerate() {
        ray.sort_by(|a, b| a.0.total_cmp(&b.0));
        if ray.iter().map(|v| v.1).sum::<i32>() != 0 {
            return Err("open STL winding".into());
        }
        for y in 0..ny {
            let w = g.lo[1] + h * y as f64;
            let mut winding = 0;
            let mut d = h;
            for &(hit, sign) in ray.iter() {
                if hit < w {
                    winding += sign;
                }
                d = d.min((hit - w).abs());
            }
            g.v[i % nx + nx * (y + ny * (i / nx))] = if winding == 0 { d } else { -d };
        }
    }
    let old = g.v.clone();
    for z in 1..nz - 1 {
        for y in 1..ny - 1 {
            for x in 1..nx - 1 {
                let i = x + nx * (y + ny * z);
                g.v[i] = (old[i] * 4.
                    + [1, nx, nx * ny]
                        .iter()
                        .map(|s| old[i - s] + old[i + s])
                        .sum::<f64>())
                    / 10.;
            }
        }
    }
    Ok(g)
}

mod simplify;
impl Grid {
    // Resolve ambiguous checkerboard faces before making dual edges.
    // Erode the shallower interior sample. Each change removes one
    // negative sample, so subsequent passes cannot oscillate.
    fn resolve_saddles(&mut self) {
        let [nx, ny, nz] = self.size;
        for _ in 0..8 {
            let mut dirty = false;
            for z in 1..nz {
                for y in 1..ny {
                    for x in 1..nx {
                        let i = x + nx * (y + ny * z);
                        for (a, b) in [(1, nx), (nx, nx * ny), (1, nx * ny)] {
                            let ids = [i, i - a, i - b, i - a - b];
                            let [p, q, r, s] = ids.map(|k| self.v[k] < 0.);
                            if p == s && q == r && p != q {
                                let [u, v] = if p { [i, i - a - b] } else { [i - a, i - b] };
                                let k = if self.v[u] > self.v[v] { u } else { v };
                                self.v[k] = self.h * 0.2;
                                dirty = true;
                            }
                        }
                    }
                }
            }
            if !dirty {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_facets(lo: P, hi: P) -> Vec<[P; 3]> {
        let [x0, y0, z0] = lo;
        let [x1, y1, z1] = hi;
        // Outward-oriented closed axis-aligned box (12 triangles).
        vec![
            // -Y face (y = y0, outward normal -Y)
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1]],
            [[x0, y0, z0], [x1, y0, z1], [x0, y0, z1]],
            // +Y face (y = y1, outward normal +Y), split along the opposite diagonal
            // (x0, z1)-(x1, z0) so rays on x == z hit the -Y diagonal edge while crossing
            // the interior of one +Y triangle.
            [[x0, y1, z0], [x0, y1, z1], [x1, y1, z0]],
            [[x1, y1, z0], [x0, y1, z1], [x1, y1, z1]],
            // -X face
            [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x0, y1, z1], [x0, y1, z0]],
            // +X face
            [[x1, y0, z0], [x1, y1, z1], [x1, y0, z1]],
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1]],
            // -Z face
            [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0]],
            [[x0, y0, z0], [x1, y1, z0], [x1, y0, z0]],
            // +Z face
            [[x0, y0, z1], [x1, y1, z1], [x0, y1, z1]],
            [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1]],
        ]
    }

    #[test]
    fn contains_xz_is_watertight_on_shared_edges_and_vertices() {
        // Two CCW triangles covering [0, 10] x [0, 10] split along diagonal (0,0)-(10,10).
        let t1 = ([0., 0.], [10., 0.], [10., 10.]);
        let t2 = ([0., 0.], [10., 10.], [0., 10.]);
        let det1 =
            (t1.1[0] - t1.0[0]) * (t1.2[1] - t1.0[1]) - (t1.2[0] - t1.0[0]) * (t1.1[1] - t1.0[1]);
        let det2 =
            (t2.1[0] - t2.0[0]) * (t2.2[1] - t2.0[1]) - (t2.2[0] - t2.0[0]) * (t2.1[1] - t2.0[1]);
        // Every interior point on the shared diagonal belongs to exactly one triangle.
        for k in 1..10 {
            let p = [k as f64, k as f64];
            let hits = usize::from(contains_xz(p, t1.0, t1.1, t1.2, det1))
                + usize::from(contains_xz(p, t2.0, t2.1, t2.2, det2));
            assert_eq!(hits, 1, "shared diagonal point {p:?} hit {hits} triangles");
        }
        // Origin vertex (0,0) belongs to exactly one triangle (perturbed into (+eps, +eps^2) -> t1).
        let origin_hits = usize::from(contains_xz([0., 0.], t1.0, t1.1, t1.2, det1))
            + usize::from(contains_xz([0., 0.], t2.0, t2.1, t2.2, det2));
        assert_eq!(origin_hits, 1);
    }

    #[test]
    fn raster_handles_rays_landing_on_shared_edges_and_vertices() {
        // Cube [0, 10]^3 has top and bottom faces meeting along diagonal x == z.
        // Because lo[0] == lo[2] and h is identical on X and Z, every diagonal grid
        // sample (x == z) lands directly on the shared diagonal edge and vertices.
        let facets = box_facets([0., 0., 0.], [10., 10., 10.]);
        let grid = raster(&facets).expect("watertight cube must rasterize cleanly");
        let [nx, ny, nz] = grid.size;
        let center = grid.v[(nx / 2) + nx * ((ny / 2) + ny * (nz / 2))];
        assert!(center < 0., "center sample should be inside: {center}");
        assert!(grid.v[0] > 0., "corner sample should be outside");
    }
}
