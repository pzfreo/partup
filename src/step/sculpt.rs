//! Sample the complete sculpt and its subsequent prismatic features as
//! one implicit solid. Surface nets ordinarily use one dual vertex per
//! crossing cell; a sharp-cut retry separates opposite-corner patches.
use super::*;
use crate::ir::{BoxTool, Plane, SculptOp};
use springrep::profile::region::Region;
mod sharp_cut;
mod spline_region;

enum SculptShape {
    Regions(Vec<Region>, f64),
    Ellipses(Vec<(Vec2, [f64; 2], f64)>),
}

fn ellipse_signed_distance(p: Vec2, center: Vec2, radii: [f64; 2], turn: f64) -> f64 {
    let d = p - center;
    let (s, c) = turn.sin_cos();
    let lx = d.x * c + d.y * s;
    let ly = -d.x * s + d.y * c;
    let (mut qx, mut qy) = (lx.abs(), ly.abs());
    let (mut a, mut b) = (radii[0], radii[1]);
    if (a - b).abs() <= 1e-12 * a.max(b).max(1.0) {
        return qx.hypot(qy) - a;
    }
    if b > a {
        std::mem::swap(&mut a, &mut b);
        std::mem::swap(&mut qx, &mut qy);
    }
    let (ex, ey) = if qy <= 1e-15 * b.max(1.0) {
        let a2_minus_b2 = a * a - b * b;
        let focus_x = a2_minus_b2 / a;
        if qx < focus_x {
            let ex = a * a * qx / a2_minus_b2;
            let u = (ex / a).clamp(-1.0, 1.0);
            (ex, b * (1.0 - u * u).max(0.0).sqrt())
        } else {
            (a, 0.0)
        }
    } else {
        // Solve g(s) = (a*qx / (s + (a^2 - b^2)))^2 + (b*qy / s)^2 - 1 = 0 in s = t + b^2 > 0
        // so both denominators are strictly positive and free of catastrophic cancellation.
        let a2 = a * a;
        let b2 = b * b;
        let a2_minus_b2 = a2 - b2;
        let mut lo = b * qy;
        let mut hi = (a * qx).hypot(b * qy);
        let mut s = 0.5 * (lo + hi);
        for _ in 0..48 {
            if (hi - lo) <= 1e-14 * hi {
                break;
            }
            let da = s + a2_minus_b2;
            let db = s;
            let rx = a * qx / da;
            let ry = b * qy / db;
            let g = rx * rx + ry * ry - 1.0;
            if g.abs() <= 1e-15 {
                break;
            }
            if g > 0.0 {
                lo = s;
            } else {
                hi = s;
            }
            let dg = -2.0 * (rx * rx / da + ry * ry / db);
            let next = s - g / dg;
            s = if next > lo && next < hi {
                next
            } else {
                0.5 * (lo + hi)
            };
        }
        (a2 * qx / (s + a2_minus_b2), b2 * qy / s)
    };
    let dist = (qx - ex).hypot(qy - ey);
    if (qx / a).powi(2) + (qy / b).powi(2) < 1.0 {
        -dist
    } else {
        dist
    }
}

fn approximate_ellipses(profile: &springrep::profile::Profile) -> springrep::profile::Profile {
    use springrep::profile::{NamedSegment, Profile, ProfileLoop, Segment};
    let mut has_ellipse = false;
    for lp in &profile.loops {
        if lp
            .segments
            .iter()
            .any(|seg| matches!(seg.segment, Segment::Ellipse { .. }))
        {
            has_ellipse = true;
            break;
        }
    }
    if !has_ellipse {
        return profile.clone();
    }
    let loops = profile
        .loops
        .iter()
        .map(|lp| {
            let mut segments = Vec::with_capacity(lp.segments.len());
            for ns in &lp.segments {
                if let Segment::Ellipse {
                    center,
                    major,
                    minor,
                    rotation,
                    start,
                    sweep,
                } = ns.segment
                {
                    let closed = (sweep.abs() - std::f64::consts::TAU).abs() < 1e-12;
                    let approx_len = sweep.abs() * 0.5 * (major + minor);
                    let max_steps = ((approx_len / (10.0 * springrep::tol::LINEAR)).floor()
                        as usize)
                        .clamp(1, 128);
                    let min_steps = if closed { 12.min(max_steps) } else { 1 };
                    let steps = ((sweep.abs() / std::f64::consts::TAU * 96.0).ceil() as usize)
                        .clamp(min_steps, max_steps);
                    let (sa, ca) = rotation.sin_cos();
                    let eval = |th: f64| {
                        let lx = major * th.cos();
                        let ly = minor * th.sin();
                        Vec2::new(center.x + lx * ca - ly * sa, center.y + lx * sa + ly * ca)
                    };
                    let start_pt = eval(start);
                    let mut prev = start_pt;
                    for i in 1..=steps {
                        let next = if closed && i == steps {
                            start_pt
                        } else {
                            eval(start + sweep * (i as f64 / steps as f64))
                        };
                        segments.push(NamedSegment::line(prev, next, "ellipse"));
                        prev = next;
                    }
                } else {
                    segments.push(ns.clone());
                }
            }
            ProfileLoop { segments }
        })
        .collect();
    Profile { loops }
}

fn regions(s: &Section) -> StepResult<SculptShape> {
    regions_with_splines(s, None)
}

fn regions_with_splines(s: &Section, detail: Option<f64>) -> StepResult<SculptShape> {
    if let Section::Ellipse { center, radii } = *s {
        return Ok(SculptShape::Ellipses(vec![(
            Vec2::new(center[0], center[1]),
            radii,
            0.0,
        )]));
    }
    if let Section::OrientedEllipses(items) = s
        && !items.is_empty()
    {
        return Ok(SculptShape::Ellipses(
            items
                .iter()
                .map(|(o, angle)| (Vec2::new(o.center[0], o.center[1]), o.radii, *angle))
                .collect(),
        ));
    }
    let mut shapes = Vec::new();
    let mut padding = 0.0_f64;
    for p in profiles_for(s)? {
        let profile = approximate_ellipses(&p);
        let (profile, error) = if let Some(detail) = detail {
            spline_region::approximate(profile, detail)?
        } else {
            (profile, 0.)
        };
        padding = padding.max(error);
        shapes.push(Region::of(&profile)?);
    }
    Ok(SculptShape::Regions(shapes, padding))
}
// Include the entire supporting circle for arcs so no extremum is lost.
fn extent_points(shape: &SculptShape) -> Vec<Vec2> {
    match shape {
        SculptShape::Ellipses(items) => items
            .iter()
            .flat_map(|&(center, radii, turn)| {
                let (s, c) = turn.sin_cos();
                let ex = (radii[0] * c).hypot(radii[1] * s);
                let ey = (radii[0] * s).hypot(radii[1] * c);
                [
                    Vec2::new(center.x - ex, center.y - ey),
                    Vec2::new(center.x + ex, center.y + ey),
                ]
            })
            .collect(),
        SculptShape::Regions(shapes, padding) => {
            let points = shapes
                .iter()
                .flat_map(|region| region.segs())
                .flat_map(|seg| match seg.geom {
                    springrep::profile::region::Geom::Line { a, b } => [a, b],
                    springrep::profile::region::Geom::Arc { c, r, .. } => {
                        [c - Vec2::new(r, r), c + Vec2::new(r, r)]
                    }
                });
            if *padding == 0. {
                points.collect()
            } else {
                let pad = Vec2::new(*padding, *padding);
                points.flat_map(|p| [p - pad, p + pad]).collect()
            }
        }
    }
}
fn distance(shape: &SculptShape, p: Vec2) -> f64 {
    match shape {
        SculptShape::Ellipses(items) => items
            .iter()
            .map(|&(center, radii, turn)| ellipse_signed_distance(p, center, radii, turn))
            .fold(f64::INFINITY, f64::min),
        SculptShape::Regions(shapes, _) => shapes
            .iter()
            .map(|r| {
                let d = r
                    .segs()
                    .map(|s| s.geom.closest(p).0)
                    .fold(f64::INFINITY, f64::min);
                if r.contains(p) { -d } else { d }
            })
            .fold(f64::INFINITY, f64::min),
    }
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
    let slab = regions_with_splines(&m.first.section, Some(detail))?;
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
    let mut bounds = |regions: &SculptShape,
                      plane: crate::ir::Plane,
                      base: f64,
                      height: f64,
                      shift: [f64; 3]| {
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
    surface(lo, [nx, ny, nz], h, &values, false, false)
}
// For opposite body-diagonal minority corners, every crossing edge
// belongs to precisely one of two disjoint local patches. No cube face
// has an ambiguous checkerboard, so patch membership is unambiguous.
fn diagonal_minority(values: &[f64], i: usize, strides: [usize; 3]) -> Option<[usize; 2]> {
    let corners = std::array::from_fn::<_, 8, _>(|mask| {
        i - (0..3)
            .filter(|&k| mask & (1 << k) != 0)
            .map(|k| strides[k])
            .sum::<usize>()
    });
    let negative = corners.iter().filter(|&&j| values[j] < 0.).count();
    if negative != 2 && negative != 6 {
        return None;
    }
    let sign = negative == 2;
    for k in 0..4 {
        if (values[corners[k]] < 0.) == sign && (values[corners[k ^ 7]] < 0.) == sign {
            return Some([corners[k], corners[k ^ 7]]);
        }
    }
    None
}

fn surface(
    lo: [f64; 3],
    [nx, ny, nz]: [usize; 3],
    h: f64,
    values: &[f64],
    reduce: bool,
    split_diagonals: bool,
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
    // Only exceptional cells need a second vertex and its owner corner.
    let mut split = BTreeMap::<usize, (u32, usize)>::new();
    let mut points = vec![];
    let mut faces = vec![];
    for z in 1..nz {
        for y in 1..ny {
            for x in 1..nx {
                let i = x + y * nx + z * nx * ny;
                let minority = if split_diagonals {
                    diagonal_minority(values, i, strides)
                } else {
                    None
                };
                let mut total = Vec3::ZERO;
                let mut count = 0;
                let mut other_total = Vec3::ZERO;
                let mut other_count = 0;
                for (k, &s) in strides.iter().enumerate() {
                    let a = strides[(k + 1) % 3];
                    let b = strides[(k + 2) % 3];
                    for j in [i, i - a, i - b, i - a - b] {
                        let (p, q) = (values[j], values[j - s]);
                        if (p < 0.) == (q < 0.) {
                            continue;
                        }
                        let crossing =
                            vector(pos(j)) + (vector(pos(j - s)) - vector(pos(j))) * (p / (p - q));
                        if minority.is_some_and(|[_, corner]| j == corner || j - s == corner) {
                            other_total += crossing;
                            other_count += 1;
                        } else {
                            total += crossing;
                            count += 1;
                        }
                    }
                }
                if count == 0 {
                    continue;
                }
                ids[i] = points.len() as u32;
                points.push(total * (1. / count as f64));
                if let Some([_, corner]) = minority {
                    debug_assert_eq!((count, other_count), (3, 3));
                    split.insert(i, (points.len() as u32, corner));
                    points.push(other_total * (1. / other_count as f64));
                }
                for (k, &s) in strides.iter().enumerate() {
                    let a = strides[(k + 1) % 3];
                    let b = strides[(k + 2) % 3];
                    let j = i - a - b;
                    if (values[j] < 0.) == (values[j - s] < 0.) {
                        continue;
                    }
                    let vertex = |cell| {
                        if let Some(&(id, corner)) = split.get(&cell)
                            && (j == corner || j - s == corner)
                        {
                            return id;
                        }
                        ids[cell]
                    };
                    let mut quad = [j, i - b, i, i - a].map(vertex);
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
    if split_diagonals && split.is_empty() {
        return Err("no opposite-corner sculpt patches to separate".into());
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
    super::sampled_mesh_solid(&points, &faces)
}

// A conforming tetrahedral subdivision of the cubic sample lattice.
// All cubes use the same six tetrahedra along the body diagonal, so
// shared triangular faces agree. Intersections are identified by the
// two global lattice endpoints, including the shared diagonal edges.
fn tetra_surface(grid: &Grid) -> StepResult<Brep> {
    const TETRAHEDRA: [[usize; 4]; 6] = [
        [0, 1, 3, 7],
        [0, 1, 5, 7],
        [0, 2, 3, 7],
        [0, 2, 6, 7],
        [0, 4, 5, 7],
        [0, 4, 6, 7],
    ];
    let [nx, ny, nz] = grid.size;
    let strides = [1, nx, nx * ny];
    let offsets: [usize; 8] = std::array::from_fn(|mask| {
        (0..3)
            .filter(|&k| mask & (1 << k) != 0)
            .map(|k| strides[k])
            .sum()
    });
    let pos = |i: usize| {
        vector([
            grid.lo[0] + (i % nx) as f64 * grid.h,
            grid.lo[1] + (i / nx % ny) as f64 * grid.h,
            grid.lo[2] + (i / (nx * ny)) as f64 * grid.h,
        ])
    };
    let mut ids = BTreeMap::new();
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    for z in 0..nz - 1 {
        for y in 0..ny - 1 {
            for x in 0..nx - 1 {
                let i = x + y * nx + z * nx * ny;
                let corners = offsets.map(|offset| i + offset);
                let signs = corners.map(|j| grid.v[j] < 0.);
                if signs.iter().all(|&negative| negative == signs[0]) {
                    continue;
                }
                for tet in TETRAHEDRA {
                    let mut negative = [0; 4];
                    let mut positive = [0; 4];
                    let (mut nn, mut np) = (0, 0);
                    for k in tet {
                        if signs[k] {
                            negative[nn] = corners[k];
                            nn += 1;
                        } else {
                            positive[np] = corners[k];
                            np += 1;
                        }
                    }
                    if nn == 0 || np == 0 {
                        continue;
                    }
                    let mut crossing = |a: usize, b: usize| {
                        let key = if grid.v[a] == 0. {
                            (a, a)
                        } else if grid.v[b] == 0. {
                            (b, b)
                        } else {
                            (a.min(b), a.max(b))
                        };
                        *ids.entry(key).or_insert_with(|| {
                            let [p, q] = [grid.v[key.0], grid.v[key.1]];
                            let hit = if key.0 == key.1 {
                                pos(key.0)
                            } else {
                                pos(key.0) + (pos(key.1) - pos(key.0)) * (p / (p - q))
                            };
                            let id = points.len() as u32;
                            points.push(hit);
                            id
                        })
                    };
                    let mut patch = [[0; 3]; 2];
                    let count = match nn {
                        1 => {
                            patch[0] = [0, 1, 2].map(|k| crossing(negative[0], positive[k]));
                            1
                        }
                        3 => {
                            patch[0] = [0, 1, 2].map(|k| crossing(negative[k], positive[0]));
                            1
                        }
                        _ => {
                            let a = crossing(negative[0], positive[0]);
                            let b = crossing(negative[0], positive[1]);
                            let c = crossing(negative[1], positive[1]);
                            let d = crossing(negative[1], positive[0]);
                            patch = [[a, b, c], [a, c, d]];
                            2
                        }
                    };
                    let outward = pos(positive[0]) - pos(negative[0]);
                    for mut face in patch.into_iter().take(count) {
                        if face[0] == face[1] || face[1] == face[2] || face[2] == face[0] {
                            continue;
                        }
                        let [a, b, c] = face.map(|id| points[id as usize]);
                        if (b - a).cross(c - a).dot(outward) < 0. {
                            face.swap(1, 2);
                        }
                        triangles.push(face);
                    }
                }
            }
        }
    }
    // The unreduced piecewise-linear field is the reference. The
    // existing simplifier may be used only if all normal mesh and
    // independently certified tunnel topology checks still pass.
    let mut reduced = triangles.clone();
    simplify::reduce(&points, &mut reduced, grid.h);
    super::sampled_mesh_solid(&points, &reduced)
        .and_then(check_tunnel)
        .or_else(|_| super::sampled_mesh_solid(&points, &triangles).and_then(check_tunnel))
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
    fn new(source: &'a crate::ir::Brush, detail: f64) -> StepResult<Self> {
        let slab = source
            .slab
            .as_ref()
            .map(|s| {
                SlabField::new(
                    &s.section,
                    s.plane,
                    s.height,
                    s.radius,
                    source.blend,
                    detail,
                )
            })
            .transpose()?;
        let children = source
            .children
            .iter()
            .map(|child| Self::new(child, detail))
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
// Apply X, then Y, then Z rotations about the tool centre (exact inverse of `local_point`).
fn world_point(mut p: P, turn: P) -> P {
    for (k, &angle) in turn.iter().enumerate() {
        let (s, t) = angle.sin_cos();
        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
        (p[i], p[j]) = (p[i] * t - p[j] * s, p[j] * t + p[i] * s);
    }
    p
}
// Groups support a single right-handed local rotation. Exact cardinal
// angles retain the precise coordinate swaps of an explicitly placed brush.
fn group_point(mut p: P, turn: P, inverse: bool) -> P {
    let Some((axis, &angle)) = turn.iter().enumerate().find(|(_, a)| **a != 0.) else {
        return p;
    };
    let a = if inverse { -angle } else { angle };
    let cardinal = a.rem_euclid(std::f64::consts::TAU);
    let quarter = std::f64::consts::FRAC_PI_2;
    let (s, c) = if cardinal == 0. {
        (0., 1.)
    } else if cardinal == quarter {
        (1., 0.)
    } else if cardinal == std::f64::consts::PI {
        (0., -1.)
    } else if cardinal == 3. * quarter {
        (-1., 0.)
    } else {
        a.sin_cos()
    };
    let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
    (p[i], p[j]) = (p[i] * c - p[j] * s, p[j] * c + p[i] * s);
    p
}

fn single(node: &Prepared, mut p: P) -> f64 {
    let b = node.source;
    if !node.children.is_empty() {
        for (x, t) in p.iter_mut().zip(b.origin) {
            *x -= t;
        }
        let local = group_point(p, b.turn, true);
        return node.children.iter().fold(f64::INFINITY, |d, c| {
            union_distance(d, brush(c, local), c.source.blend)
        });
    }
    if let Some(s) = &node.slab {
        for (x, t) in p.iter_mut().zip(b.origin) {
            *x -= t;
        }
        let q = local_point(p, b.turn);
        let [u, v, w] = s.axes;
        let d = distance(&s.shapes, Vec2::new(q[u], q[v])) + s.radius;
        let field = box_distance(d, q[w].abs() - s.half + s.radius) - s.radius;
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
        s.extend_turned(b.turn, &mut low, &mut high);
    }
    for child in &node.children {
        let (a, c) = bounds(child);
        for k in 0..3 {
            low[k] = low[k].min(a[k] - b.blend);
            high[k] = high[k].max(c[k] + b.blend);
        }
    }
    if !node.children.is_empty() && b.turn != [0.; 3] {
        let (lo, hi) = (low, high);
        low = [f64::INFINITY; 3];
        high = [f64::NEG_INFINITY; 3];
        for &x in &[lo[0], hi[0]] {
            for &y in &[lo[1], hi[1]] {
                for &z in &[lo[2], hi[2]] {
                    let p = group_point([x, y, z], b.turn, false);
                    for k in 0..3 {
                        low[k] = low[k].min(p[k]);
                        high[k] = high[k].max(p[k]);
                    }
                }
            }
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
    shapes: SculptShape,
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
        detail: f64,
    ) -> StepResult<Self> {
        // Centred slabs are invariant under reversal of their plane normal.
        let axes = match plane {
            Plane::Xy => [0, 1, 2],
            Plane::Yz => [1, 2, 0],
            Plane::Xz => [0, 2, 1],
        };
        Ok(Self {
            shapes: regions_with_splines(section, Some(detail))?,
            axes,
            middle: 0.,
            half: height / 2.,
            radius,
            blend,
        })
    }
    fn extend(&self, a: &mut P, c: &mut P) {
        self.extend_turned([0.; 3], a, c);
    }
    fn extend_turned(&self, turn: P, a: &mut P, c: &mut P) {
        let [u, v, w] = self.axes;
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in extent_points(&self.shapes) {
            lo[u] = lo[u].min(p.x);
            lo[v] = lo[v].min(p.y);
            hi[u] = hi[u].max(p.x);
            hi[v] = hi[v].max(p.y);
        }
        lo[w] = self.middle - self.half;
        hi[w] = self.middle + self.half;
        if turn == [0.; 3] {
            for k in 0..3 {
                a[k] = a[k].min(lo[k] - self.blend);
                c[k] = c[k].max(hi[k] + self.blend);
            }
            return;
        }
        for &x in &[lo[0], hi[0]] {
            for &y in &[lo[1], hi[1]] {
                for &z in &[lo[2], hi[2]] {
                    let q = world_point([x, y, z], turn);
                    for k in 0..3 {
                        a[k] = a[k].min(q[k] - self.blend);
                        c[k] = c[k].max(q[k] + self.blend);
                    }
                }
            }
        }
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
    fn paint(&mut self, node: &Prepared, halo: f64) -> StepResult<()> {
        let b = node.source;
        let (mut a, mut c) = bounds(node);
        let extra = (halo - b.blend).max(0.);
        if extra > 0. {
            for k in 0..3 {
                a[k] -= extra;
                c[k] += extra;
            }
        }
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
// In stock-normalized coordinates the stock is a unit ball. A
// strictly interior projected cutter ellipse and a transverse
// intersection certify a single through tunnel: extending the cutter
// along its longitudinal axis preserves transversality and deforms
// the remaining material to the corresponding cylindrical bore.
fn certified_ellipsoid_tunnel(m: &Model) -> bool {
    let Motion::Limbs(ops, _, None) = &m.first.motion else {
        return false;
    };
    let [SculptOp::Paint(stock), SculptOp::SharpCut(cutter)] = ops.as_slice() else {
        return false;
    };
    if !m.following.is_empty() || m.hole.is_some() {
        return false;
    }
    for b in [stock, cutter] {
        if b.pair
            || b.by.is_some()
            || b.blend != 0.
            || b.turn != [0.; 3]
            || b.slab.is_some()
            || !b.children.is_empty()
        {
            return false;
        }
    }
    let ([(center, radius)], [(tool_center, tool_radius)]) =
        (stock.stations.as_slice(), cutter.stations.as_slice())
    else {
        return false;
    };
    if radius
        .iter()
        .chain(tool_radius)
        .any(|r| !r.is_finite() || *r <= 0.)
    {
        return false;
    }
    let offset: [f64; 3] = std::array::from_fn(|k| (tool_center[k] - center[k]).abs());
    // Keep the proof away from its floating point boundary. All quantities
    // below are dimensionless nonnegative bounds.
    let margin = 256. * f64::EPSILON;
    (0..3).any(|axis| {
        let u = (axis + 1) % 3;
        let v = (axis + 2) % 3;
        let r = (tool_radius[u] / radius[u]).max(tool_radius[v] / radius[v]);
        let rho = (offset[u] / radius[u]).hypot(offset[v] / radius[v]) + r;
        let b = radius[axis] / tool_radius[axis];
        let d = b + offset[axis] / tool_radius[axis];
        if rho >= 1. - margin || d >= 1. - margin {
            return false;
        }
        let lhs = ((1. - d * d) * (1. - rho * rho)).sqrt();
        let rhs = r * b * d * rho;
        lhs - rhs > margin
    })
}

fn check_tunnel(brep: Brep) -> StepResult<Brep> {
    let topology = crate::audit::topology_of(&brep);
    if topology.solids != 1 || topology.shells != 1 || topology.genus != 1 || topology.voids != 0 {
        return Err("sampled ellipsoid tunnel has unresolved component topology".into());
    }
    Ok(brep)
}

pub(super) fn sample(m: &Model) -> StepResult<Brep> {
    let ordinary = sample_with_detail(m, None, false);
    // Preserve all previously representable meshes, including successful
    // finer-detail retries, before attempting the alternate cell topology.
    if ordinary
        .as_ref()
        .is_err_and(|err| err.to_string().contains("disconnected triangle fan"))
        && certified_ellipsoid_tunnel(m)
    {
        return sample_with_detail(m, None, true).or(ordinary);
    }
    ordinary
}

fn sample_with_detail(
    m: &Model,
    retry_detail: Option<(f64, u8)>,
    repair_fans: bool,
) -> StepResult<Brep> {
    let retry_count = retry_detail.map_or(0, |(_, count)| count);
    let has_sharp = matches!(&m.first.motion, Motion::Limbs(ops, _, _) if ops.iter().any(|op| matches!(op, SculptOp::SharpCut(_))));
    if m.hole.is_some() {
        return Err("unsupported sampled hole".into());
    }
    let mut additions = BTreeMap::new();
    let mut grid = match &m.first.motion {
        Motion::Limbs(ops, h, round) => {
            let requested = retry_detail.map_or(*h, |(detail, _)| detail).min(*h);
            let seed_preview = if has_sharp {
                round
                    .map(|r| {
                        SlabField::new(
                            &m.first.section,
                            m.first.plane,
                            m.first.height,
                            r,
                            0.,
                            requested,
                        )
                    })
                    .transpose()?
            } else {
                None
            };
            let sharp_stock = if ops.iter().all(|op| matches!(op, SculptOp::SharpCut(_))) {
                seed_preview.as_ref().and_then(sharp_cut::rectangular_stock)
            } else {
                None
            };
            let detail = if has_sharp {
                sharp_cut::sampling_detail(ops, requested, seed_preview.as_ref(), sharp_stock)?
            } else {
                requested
            };
            let mut a = [f64::INFINITY; 3];
            let mut c = [f64::NEG_INFINITY; 3];
            let seed = round
                .map(|r| {
                    SlabField::new(
                        &m.first.section,
                        m.first.plane,
                        m.first.height,
                        r,
                        0.,
                        detail,
                    )
                })
                .transpose()?;
            if let Some(s) = &seed {
                s.extend(&mut a, &mut c);
            }
            let mut slabs = Vec::new();
            let mut brushes = Vec::new();
            let mut cutters = Vec::new();
            for op in ops {
                match op {
                    SculptOp::Paint(b) => {
                        let prepared = Prepared::new(b, detail)?;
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
                        let slab =
                            SlabField::new(section, *plane, *height, *radius, *blend, detail)?;
                        slab.extend(&mut a, &mut c);
                        slabs.push(slab);
                    }
                    SculptOp::Cut(..) => {}
                    SculptOp::SharpCut(b) => cutters.push(Prepared::new(b, detail)?),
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
                    let mut field =
                        SlabField::new(&f.section, f.plane, f.height.abs(), 0., 0., detail)?;
                    field.middle = f.plane.world([0., 0.], f.base + f.height / 2.)[field.axes[2]];
                    field.extend(&mut a, &mut c);
                    additions.insert(i, field);
                }
            }
            let mut max_blend = 0.0_f64;
            fn brush_max_blend(b: &crate::ir::Brush) -> f64 {
                b.children
                    .iter()
                    .map(brush_max_blend)
                    .fold(b.blend, f64::max)
            }
            for op in ops {
                match op {
                    SculptOp::Paint(b) => max_blend = max_blend.max(brush_max_blend(b)),
                    SculptOp::Slab { blend, .. } | SculptOp::Cut(_, blend) => {
                        max_blend = max_blend.max(*blend);
                    }
                    _ => {}
                }
            }
            let mut grid = Grid::new(a, c, detail)?;
            let mut active = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            if let Some(s) = seed {
                if has_sharp {
                    s.extend(&mut active.0, &mut active.1);
                }
                s.paint(&mut grid)?;
            }
            let mut fields = slabs.into_iter();
            let mut brushes = brushes.into_iter();
            let mut cutters = cutters.into_iter();
            let mut prior_cuts = Vec::new();
            let stock_sphere = sharp_cut::stock_sphere(ops, round.is_some());
            for op in ops {
                match op {
                    SculptOp::Paint(_) => {
                        let brush = brushes.next().ok_or("missing brush field")?;
                        if has_sharp {
                            sharp_cut::extend_material(
                                &mut active,
                                bounds(&brush),
                                sharp_cut::brush_blend_bound(brush.source),
                            );
                            prior_cuts.clear();
                        }
                        grid.paint(&brush, max_blend)?;
                    }
                    SculptOp::Slab { .. } => {
                        let slab = fields.next().ok_or("missing slab field")?;
                        if has_sharp {
                            let mut range = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
                            slab.extend(&mut range.0, &mut range.1);
                            sharp_cut::extend_material(&mut active, range, slab.blend);
                            prior_cuts.clear();
                        }
                        slab.paint(&mut grid)?;
                    }
                    SculptOp::Cut(tools, blend) => grid.subtract_boxes(tools, *blend),
                    SculptOp::SharpCut(b) => {
                        let cutter = cutters.next().ok_or("missing sharp cut field")?;
                        if !sharp_cut::disjoint_sphere(stock_sphere, b)
                            && !prior_cuts
                                .iter()
                                .any(|&previous| sharp_cut::dominated(previous, b))
                        {
                            if let Err(err) = grid.subtract_sharp(&cutter, max_blend, active) {
                                if retry_count < 2 {
                                    return sample_with_detail(
                                        m,
                                        Some((detail / 2., retry_count + 1)),
                                        repair_fans,
                                    )
                                    .or(Err(err));
                                }
                                return Err(err);
                            }
                            prior_cuts.push(b);
                        }
                    }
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
    if repair_fans && let Ok(brep) = tetra_surface(&grid) {
        return Ok(brep);
    }
    grid.resolve_saddles();
    let spacing = grid.h;
    let mut result = surface(grid.lo, grid.size, spacing, &grid.v, true, false);
    if repair_fans
        && result
            .as_ref()
            .is_err_and(|err| err.to_string().contains("disconnected triangle fan"))
    {
        // A body-diagonal minority pair cannot share a dual vertex.
        // Retry on the identical samples, without eroding either patch.
        // If reduction collapses the repaired local connectivity, the
        // unreduced surface must satisfy the same strict mesh checks.
        result = surface(grid.lo, grid.size, spacing, &grid.v, true, true)
            .and_then(check_tunnel)
            .or_else(|_| {
                surface(grid.lo, grid.size, spacing, &grid.v, false, true).and_then(check_tunnel)
            })
            .or(result);
    } else if repair_fans {
        result = result.and_then(check_tunnel);
    }
    if result.is_err() && has_sharp && retry_count < 2 {
        // Up to two bounded finer retries are confined to the new explicit sharp
        // cutting path. If it cannot be represented, retain the located
        // original failure rather than exporting an unresolved boundary.
        drop(grid);
        return sample_with_detail(m, Some((spacing / 2., retry_count + 1)), repair_fans)
            .or(result);
    }
    result
}

/// Reconstruct a closed B-rep solid from raw triangle facets via voxel
/// winding-number rasterization when direct mesh-to-B-rep conversion fails.
pub(crate) fn reconstruct_mesh(facets: &[[P; 3]]) -> StepResult<Brep> {
    let mut grid = raster(facets)?;
    for v in &mut grid.v {
        *v = v.clamp(-grid.h * 2., grid.h * 2.);
    }
    grid.resolve_saddles();
    surface(grid.lo, grid.size, grid.h, &grid.v, true, false)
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

fn contains_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2], det: f64) -> bool {
    let (v0, v1, v2) = if det > 0. { (a, b, c) } else { (a, c, b) };
    edge_positive_ccw(p, v0, v1) && edge_positive_ccw(p, v1, v2) && edge_positive_ccw(p, v2, v0)
}

// Verify ray-crossing winding closure along an arbitrary projection plane `(ax_u, ax_v)`
// so missing walls parallel to the primary Y-ray axis (e.g. missing ±X or ±Z faces) are
// rejected just as reliably as missing ±Y faces.
fn verify_axis_winding_closure(
    g: &Grid,
    facets: &[[P; 3]],
    ax_u: usize,
    ax_v: usize,
) -> StepResult<()> {
    let nu = g.size[ax_u];
    let nv = g.size[ax_v];
    let h = g.h;
    let mut sums = vec![0i32; nu * nv];
    for &[a, b, c] in facets {
        let det =
            (b[ax_u] - a[ax_u]) * (c[ax_v] - a[ax_v]) - (c[ax_u] - a[ax_u]) * (b[ax_v] - a[ax_v]);
        if !det.is_finite() || det.abs() < 1e-14 {
            continue;
        }
        let sign = det.signum() as i32;
        let pa = [a[ax_u], a[ax_v]];
        let pb = [b[ax_u], b[ax_v]];
        let pc = [c[ax_u], c[ax_v]];
        let u_range = g.range(
            ax_u,
            a[ax_u].min(b[ax_u]).min(c[ax_u]),
            a[ax_u].max(b[ax_u]).max(c[ax_u]),
        );
        let v_range = g.range(
            ax_v,
            a[ax_v].min(b[ax_v]).min(c[ax_v]),
            a[ax_v].max(b[ax_v]).max(c[ax_v]),
        );
        for iv in v_range {
            let pv = g.lo[ax_v] + iv as f64 * h;
            let row = nu * iv;
            for iu in u_range.clone() {
                let pu = g.lo[ax_u] + iu as f64 * h;
                if contains_2d([pu, pv], pa, pb, pc, det) {
                    sums[iu + row] += sign;
                }
            }
        }
    }
    if sums.iter().any(|&s| s != 0) {
        return Err("open STL winding".into());
    }
    Ok(())
}

// Scan Y crossings of the projected triangles using nonzero winding, verifying
// axis-symmetric winding closure across all 3 coordinate axes (X, Y, and Z).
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
    // Check X-ray (YZ projection) and Z-ray (XY projection) winding closure before building
    // the Y-ray signed-distance field so missing faces on any axis fail symmetrically.
    verify_axis_winding_closure(&g, facets, 1, 2)?;
    verify_axis_winding_closure(&g, facets, 0, 1)?;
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
                if contains_2d([px, pz], pa, pb, pc, det) {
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
    #[test]
    fn opposite_corner_patches_are_identified_under_all_cube_symmetries() {
        use super::diagonal_minority;
        for first in 0..4 {
            for sign in [-1., 1.] {
                let mut values = [-sign; 8];
                values[first] = sign;
                values[first ^ 7] = sign;
                let pair = diagonal_minority(&values, 7, [1, 2, 4]).unwrap();
                assert_eq!(
                    [pair[0].min(pair[1]), pair[0].max(pair[1])],
                    [first, first ^ 7]
                );
            }
        }
        // A face diagonal or an adjacent edge is not a body-diagonal pair.
        for second in [1, 2, 3, 4, 5, 6] {
            let mut values = [1.; 8];
            values[0] = -1.;
            values[second] = -1.;
            assert!(diagonal_minority(&values, 7, [1, 2, 4]).is_none());
        }
    }

    #[test]
    fn tunnel_certificate_requires_strict_transversality_and_scope() {
        use super::*;
        let source = "partdown 3 part \"Certificate control\" { body=sculpt([ball([0,0,0],d:[4,4,4]),cut(ball([0,0,0],d:[1,8,1]))],blend:0,detail:0.3) }";
        let base = crate::evaluate(&crate::parse(source).unwrap(), &Default::default()).unwrap();
        assert!(certified_ellipsoid_tunnel(&base));
        let altered = |center, radii, turn| {
            let mut m = base.clone();
            let Motion::Limbs(ops, _, _) = &mut m.first.motion else {
                unreachable!()
            };
            let SculptOp::SharpCut(tool) = &mut ops[1] else {
                unreachable!()
            };
            tool.stations = vec![(center, radii)];
            tool.turn = turn;
            m
        };
        // Stock radius 2. Projected radius .5 plus offset 1.5 is exact
        // tangency, even though the cutter is sufficiently long.
        assert!(!certified_ellipsoid_tunnel(&altered(
            [1.5, 0., 0.],
            [0.5, 4., 0.5],
            [0.; 3],
        )));
        // Enclosed void, and a cutter whose end is not outside the stock.
        assert!(!certified_ellipsoid_tunnel(&altered(
            [0.; 3],
            [0.5, 1., 0.5],
            [0.; 3],
        )));
        assert!(!certified_ellipsoid_tunnel(&altered(
            [0., 2., 0.],
            [0.5, 3., 0.5],
            [0.; 3],
        )));
        assert!(!certified_ellipsoid_tunnel(&altered(
            [0.; 3],
            [0.5, 4., 0.5],
            [0., 0., 0.1],
        )));
    }

    #[test]
    fn group_rotation_preserves_the_child_distance_field() {
        use super::*;
        let ball = |center, radius| crate::ir::Brush {
            origin: [0.; 3],
            slab: None,
            pair: false,
            children: vec![],
            stations: vec![(center, [radius; 3])],
            turn: [0.; 3],
            by: None,
            blend: 0.,
        };
        let angle = std::f64::consts::PI / 6.;
        let (s, c) = angle.sin_cos();
        let placed = |[x, y, z]: P| [6. + x * c + z * s, 5. + y, 3. + z * c - x * s];
        let group = crate::ir::Brush {
            origin: [6., 5., 3.],
            slab: None,
            pair: false,
            children: vec![ball([-3., 1., 0.], 0.65), ball([2., -1., 1.], 0.9)],
            stations: vec![],
            turn: [0., angle, 0.],
            by: None,
            blend: 0.,
        };
        let a = ball(placed([-3., 1., 0.]), 0.65);
        let b = ball(placed([2., -1., 1.]), 0.9);
        let (group, a, b) = (
            Prepared::new(&group, 0.04).unwrap(),
            Prepared::new(&a, 0.04).unwrap(),
            Prepared::new(&b, 0.04).unwrap(),
        );
        for x in 1..11 {
            for y in 1..10 {
                for z in 0..8 {
                    let p = [
                        f64::from(x) * 0.89,
                        f64::from(y) * 0.97,
                        f64::from(z) * 0.73,
                    ];
                    assert!((brush(&group, p) - brush(&a, p).min(brush(&b, p))).abs() < 1e-12);
                }
            }
        }
    }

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
            let hits = usize::from(contains_2d(p, t1.0, t1.1, t1.2, det1))
                + usize::from(contains_2d(p, t2.0, t2.1, t2.2, det2));
            assert_eq!(hits, 1, "shared diagonal point {p:?} hit {hits} triangles");
        }
        // Origin vertex (0,0) belongs to exactly one triangle (perturbed into (+eps, +eps^2) -> t1).
        let origin_hits = usize::from(contains_2d([0., 0.], t1.0, t1.1, t1.2, det1))
            + usize::from(contains_2d([0., 0.], t2.0, t2.1, t2.2, det2));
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

    #[test]
    fn ellipse_signed_distance_is_exact_near_axes_evolute_and_large_radii() {
        // Large ellipse (a=100, b=50) with sub-ULP qy = 2e-15 must never divide by zero or lose accuracy.
        let d_axis = ellipse_signed_distance(Vec2::new(0.0, 2e-15), Vec2::ZERO, [100.0, 50.0], 0.0);
        assert!(
            d_axis.is_finite() && (d_axis - (-50.0)).abs() < 1e-11,
            "d_axis={d_axis}"
        );
        // Inside evolute (qx = 10 < (100^2 - 50^2)/100 = 75): exact closest point has
        // ex = 100^2 * 10 / 7500 = 40/3, ey = 50 * sqrt(1 - (40/300)^2).
        let ex_want: f64 = 10000.0 * 10.0 / 7500.0;
        let ey_want = 50.0 * (1.0 - (ex_want / 100.0).powi(2)).sqrt();
        let want_evolute = -(10.0 - ex_want).hypot(0.0 - ey_want);
        let d_evolute =
            ellipse_signed_distance(Vec2::new(10.0, 2e-15), Vec2::ZERO, [100.0, 50.0], 0.0);
        assert!(
            d_evolute.is_finite() && (d_evolute - want_evolute).abs() < 1e-10,
            "d_evolute={d_evolute} vs {want_evolute}"
        );
        // Outside evolute along major axis (qx = 85 > 75): closest point is (100, 0), dist = -15.
        let d_out_ev =
            ellipse_signed_distance(Vec2::new(85.0, 0.0), Vec2::ZERO, [100.0, 50.0], 0.0);
        assert!((d_out_ev - (-15.0)).abs() < 1e-12, "d_out_ev={d_out_ev}");

        // b > a swap and rotated ellipse (90 deg turn swaps axes back to [10, 4]).
        let d_tall = ellipse_signed_distance(Vec2::new(6.0, 0.0), Vec2::ZERO, [4.0, 10.0], 0.0);
        assert!((d_tall - 2.0).abs() < 1e-12, "d_tall={d_tall}");
        let d_rot = ellipse_signed_distance(
            Vec2::new(0.0, 12.0),
            Vec2::ZERO,
            [10.0, 4.0],
            std::f64::consts::FRAC_PI_2,
        );
        assert!((d_rot - 2.0).abs() < 1e-12, "d_rot={d_rot}");
        // Circle fast path.
        let d_circ = ellipse_signed_distance(Vec2::new(3.0, 4.0), Vec2::ZERO, [2.0, 2.0], 0.5);
        assert!((d_circ - 3.0).abs() < 1e-12, "d_circ={d_circ}");
    }
}
