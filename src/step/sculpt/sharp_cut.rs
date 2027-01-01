//! Sharp single-brush subtraction and sampling bounds for its new syntax.
use super::*;

fn gap(a: (P, P), b: (P, P)) -> f64 {
    vector(std::array::from_fn(|i| {
        (a.0[i] - b.1[i]).max(b.0[i] - a.1[i]).max(0.)
    }))
    .norm()
}

// A centreline's nearest lattice vertex is at most sqrt(3)*h/2 away.
// At a simultaneous Voronoi boundary crossing the tied vertices are joined
// by lattice edges. The tighter h <= r gives an interior connected corridor
// for a circular capsule. For varying ellipsoids, the weighted projection
// in single() can amplify distance by a ratio of mean to endpoint radii.
fn interior_step(node: &Prepared) -> StepResult<f64> {
    if let Some(slab) = &node.slab {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for p in extent_points(&slab.shapes) {
            for (i, x) in [p.x, p.y].into_iter().enumerate() {
                lo[i] = lo[i].min(x);
                hi[i] = hi[i].max(x);
            }
        }
        return Ok(slab
            .half
            .min((hi[0] - lo[0]) / 2.)
            .min((hi[1] - lo[1]) / 2.));
    }
    let b = node.source;
    let mut step = b
        .stations
        .iter()
        .flat_map(|(_, r)| r)
        .copied()
        .fold(f64::INFINITY, f64::min);
    for pair in b.stations.windows(2) {
        let [(_, a), (_, b)] = [pair[0], pair[1]];
        let mean = std::array::from_fn::<_, 3, _>(|i| a[i] + b[i]);
        let least = mean.into_iter().fold(f64::INFINITY, f64::min);
        let ratio = (0..3).map(|i| mean[i] / a[i].min(b[i])).fold(0., f64::max);
        step = step.min(least / ratio);
    }
    if !step.is_finite() || step <= 0. {
        return Err("invalid sharp cutter sampling dimension".into());
    }
    Ok(step)
}

struct Rail {
    points: Vec<Vec3>,
    radius: f64,
}

fn circular_rails(b: &crate::ir::Brush) -> Vec<Rail> {
    let Some((_, first)) = b.stations.first() else {
        return vec![];
    };
    let radius = first[0];
    if b.stations.iter().any(|(_, r)| *r != [radius; 3]) {
        return vec![];
    }
    let mut points: Vec<_> = b.stations.iter().map(|(p, _)| vector(*p)).collect();
    if points.len() == 1 {
        points.push(points[0]);
    }
    let mut rails = vec![Rail { points, radius }];
    if b.pair {
        rails.push(Rail {
            points: rails[0]
                .points
                .iter()
                .map(|p| Vec3::new(-p.x, p.y, p.z))
                .collect(),
            radius,
        });
    }
    rails
}

fn point_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    let t = if d.dot(d) > 0. {
        ((p - a).dot(d) / d.dot(d)).clamp(0., 1.)
    } else {
        0.
    };
    p.dist(a + d * t)
}

// A capsule is the union of equal-radius balls along a segment. The
// distance to a fixed segment is convex, so both endpoint distances
// plus the smaller radius bound the whole inner swept field. A strictly
// containing outer cutter dominates the inner signed distance everywhere.
pub(super) fn dominated(previous: &crate::ir::Brush, current: &crate::ir::Brush) -> bool {
    if previous == current {
        return true;
    }
    let old = circular_rails(previous);
    let new = circular_rails(current);
    !old.is_empty()
        && !new.is_empty()
        && new.iter().all(|inside| {
            inside.points.windows(2).all(|seg| {
                old.iter().any(|outer| {
                    outer.points.windows(2).any(|rail| {
                        let far = point_segment(seg[0], rail[0], rail[1])
                            .max(point_segment(seg[1], rail[0], rail[1]));
                        far + inside.radius + springrep::tol::LINEAR < outer.radius
                    })
                })
            })
        })
}

pub(super) fn stock_sphere(ops: &[SculptOp], has_seed: bool) -> Option<(Vec3, f64)> {
    if has_seed {
        return None;
    }
    let [SculptOp::Paint(b), rest @ ..] = ops else {
        return None;
    };
    if b.pair
        || b.by.is_some()
        || !b.children.is_empty()
        || b.slab.is_some()
        || !rest.iter().all(|op| matches!(op, SculptOp::SharpCut(_)))
    {
        return None;
    }
    let [(centre, radius)] = b.stations.as_slice() else {
        return None;
    };
    (*radius == [radius[0]; 3]).then_some((vector(*centre), radius[0]))
}

fn rail_near(rail: &Rail, centre: Vec3) -> f64 {
    rail.points
        .windows(2)
        .map(|seg| point_segment(centre, seg[0], seg[1]))
        .fold(f64::INFINITY, f64::min)
}

pub(super) fn disjoint_sphere(stock: Option<(Vec3, f64)>, cutter: &crate::ir::Brush) -> bool {
    let Some((centre, radius)) = stock else {
        return false;
    };
    let rails = circular_rails(cutter);
    !rails.is_empty()
        && rails
            .iter()
            .all(|rail| rail_near(rail, centre) > radius + rail.radius + springrep::tol::LINEAR)
}

// For spherical stock and circular cutter rails, containment and clearance
// follow from the extremal distance to the centre along each segment.
fn sphere_step(step: &mut f64, stock: (Vec3, f64), cutter: &Rail) -> StepResult<bool> {
    let (centre, radius) = stock;
    let near = rail_near(cutter, centre);
    let outside = near - radius - cutter.radius;
    if outside > springrep::tol::LINEAR {
        return Ok(false);
    }
    let far = cutter
        .points
        .iter()
        .map(|p| p.dist(centre))
        .fold(0., f64::max);
    let wall = radius - far - cutter.radius;
    if wall.abs() <= springrep::tol::LINEAR || outside.abs() <= springrep::tol::LINEAR {
        return Err("tangent sharp cutter and spherical stock have unresolved topology".into());
    }
    if wall > 0. {
        separate_step(step, wall)?;
    } else {
        // Strict overlap of the two balls at the closest rail point.
        *step = step.min((-outside / 2.).min(radius).min(cutter.radius));
    }
    Ok(true)
}

fn segment_distance(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Option<f64> {
    let mut best = point_segment(a, c, d)
        .min(point_segment(b, c, d))
        .min(point_segment(c, a, b))
        .min(point_segment(d, a, b));
    if let (Some(u), Some(v)) = ((b - a).unit(), (d - c).unit()) {
        let dot = u.dot(v);
        let denominator = u.cross(v).dot(u.cross(v));
        if denominator > 1e-12 {
            let w = a - c;
            let s = (dot * v.dot(w) - u.dot(w)) / denominator;
            let t = (v.dot(w) - dot * u.dot(w)) / denominator;
            if s >= 0. && s <= a.dist(b) && t >= 0. && t <= c.dist(d) {
                best = best.min((a + u * s).dist(c + v * t));
            }
        } else if denominator != 0. {
            return None;
        }
    }
    best.is_finite().then_some(best)
}

fn rail_distance(a: &Rail, b: &Rail, budget: &mut usize) -> StepResult<Option<f64>> {
    let mut d = f64::INFINITY;
    for p in a.points.windows(2) {
        for q in b.points.windows(2) {
            *budget = budget.checked_sub(1).ok_or("sharp cut relation limit")?;
            let Some(dist) = segment_distance(p[0], p[1], q[0], q[1]) else {
                return Ok(None);
            };
            d = d.min(dist);
        }
    }
    Ok(Some(d))
}

fn separate_step(step: &mut f64, distance: f64) -> StepResult<()> {
    if distance > 0. {
        // Distinct cutter interiors cannot occupy adjacent grid corners
        // when their separation exceeds the complete grid cell diameter.
        *step = step.min(distance / 2.);
    }
    if !step.is_finite() || *step <= 0. {
        return Err("unresolved sharp cut sampling detail".into());
    }
    Ok(())
}

// Only an axis-aligned, unrounded rectangle supplies exact stock planes.
pub(super) fn rectangular_stock(seed: &SlabField) -> Option<(P, P)> {
    if seed.radius != 0. {
        return None;
    }
    let SculptShape::Regions(regions, padding) = &seed.shapes else {
        return None;
    };
    if *padding != 0. || regions.len() != 1 || regions[0].loops.len() != 1 {
        return None;
    }
    let segments = &regions[0].loops[0].segs;
    if segments.len() != 4 {
        return None;
    }
    for seg in segments {
        let springrep::profile::region::Geom::Line { a, b } = seg.geom else {
            return None;
        };
        if (a.x == b.x) == (a.y == b.y) {
            return None;
        }
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    seed.extend(&mut lo, &mut hi);
    Some((lo, hi))
}

// Each smooth additive union can expand a prior field by at most its
// blend. Accumulate a conservative envelope for remote-cutter decisions.
pub(super) fn extend_material(active: &mut (P, P), range: (P, P), blend: f64) {
    for i in 0..3 {
        active.0[i] = (active.0[i] - blend).min(range.0[i] - blend);
        active.1[i] = (active.1[i] + blend).max(range.1[i] + blend);
    }
}

pub(super) fn brush_blend_bound(b: &crate::ir::Brush) -> f64 {
    b.blend + b.children.iter().map(brush_blend_bound).sum::<f64>()
}

pub(super) fn sampling_detail(
    ops: &[SculptOp],
    requested: f64,
    seed: Option<&SlabField>,
    stock: Option<(P, P)>,
) -> StepResult<f64> {
    let sphere = stock_sphere(ops, seed.is_some());
    let mut active = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    if let Some(seed) = seed {
        seed.extend(&mut active.0, &mut active.1);
    }
    let mut step = requested;
    let mut ranges = Vec::new();
    let mut rails = Vec::new();
    let mut budget = 1_000_000;
    let mut prior_cuts = Vec::new();
    for op in ops {
        let tool = match op {
            SculptOp::Paint(b) => {
                prior_cuts.clear();
                extend_material(
                    &mut active,
                    bounds(&Prepared::new(b, requested)?),
                    brush_blend_bound(b),
                );
                continue;
            }
            SculptOp::Slab {
                section,
                plane,
                height,
                radius,
                blend,
            } => {
                prior_cuts.clear();
                let field = SlabField::new(section, *plane, *height, *radius, *blend, requested)?;
                let mut range = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
                field.extend(&mut range.0, &mut range.1);
                extend_material(&mut active, range, *blend);
                continue;
            }
            SculptOp::SharpCut(b) => {
                if prior_cuts.iter().any(|&previous| dominated(previous, b)) {
                    continue;
                }
                Prepared::new(b, requested)?
            }
            _ => continue,
        };
        let range = bounds(&tool);
        // An independently disjoint cutter cannot change the material.
        // Its radius must not force refinement of an unrelated solid.
        if gap(range, active) > 0. || disjoint_sphere(sphere, tool.source) {
            continue;
        }
        if let Some(stock) = stock {
            let inside = (0..3).all(|i| range.0[i] >= stock.0[i] && range.1[i] <= stock.1[i]);
            // A curved cutter touching only the stock plane is an
            // unresolved non-manifold cavity boundary (unlike a planar
            // slab face removed flush against the stock).
            if inside
                && tool.slab.is_none()
                && (0..3).any(|i| range.0[i] == stock.0[i] || range.1[i] == stock.1[i])
            {
                return Err("sharp cutter touches stock boundary without clearance".into());
            }
            for i in 0..3 {
                separate_step(&mut step, range.0[i] - stock.0[i])?;
                separate_step(&mut step, stock.1[i] - range.1[i])?;
            }
        }
        prior_cuts.push(tool.source);
        step = step.min(interior_step(&tool)?);
        for previous in &ranges {
            separate_step(&mut step, gap(*previous, range))?;
        }
        ranges.push(range);
        for rail in circular_rails(tool.source) {
            if let Some(stock) = sphere
                && !sphere_step(&mut step, stock, &rail)?
            {
                continue;
            }
            rails.push(rail);
        }
    }
    for (i, a) in rails.iter().enumerate() {
        for b in &rails[i + 1..] {
            let Some(d) = rail_distance(a, b, &mut budget)? else {
                continue;
            };
            let clearance = d - a.radius - b.radius;
            if clearance.abs() <= springrep::tol::LINEAR {
                return Err("tangent sharp cutters have unresolved topology".into());
            }
            if clearance > 0. {
                separate_step(&mut step, clearance)?;
            } else {
                // The two swept balls at closest rail points contain a
                // common ball, whose centre has this interior clearance.
                step = step.min((-clearance / 2.).min(a.radius).min(b.radius));
            }
        }
    }
    Ok(step)
}

impl Grid {
    // A shallow cutter can move a material boundary without containing
    // an interior lattice vertex. Certify a moved zero crossing and a
    // point between the crossings inside both old sampled material and
    // the actual cutter. Changing a negative distance alone is insufficient.
    fn sharp_cut_witness(&self, tool: &Prepared, lo: P, hi: P, pad: f64) -> bool {
        let [nx, ny, _] = self.size;
        let stride = [1, nx, nx * ny];
        let field = |value: f64| value.clamp(-2. * self.h, 2. * self.h);
        for z in self.range(2, lo[2] - pad, hi[2] + pad) {
            for y in self.range(1, lo[1] - pad, hi[1] + pad) {
                for x in self.range(0, lo[0] - pad, hi[0] + pad) {
                    let ix = x + nx * (y + ny * z);
                    let a = self.v[ix];
                    if a >= 0. {
                        continue;
                    }
                    let index = [x, y, z];
                    let p = std::array::from_fn(|i| self.lo[i] + index[i] as f64 * self.h);
                    let cut = brush(tool, p);
                    if cut < 0. {
                        return true;
                    }
                    let after = field(a.max(-cut));
                    let a = field(a);
                    for k in 0..3 {
                        for delta in [-1, 1] {
                            let Some(neighbor) = index[k].checked_add_signed(delta) else {
                                continue;
                            };
                            if neighbor >= self.size[k] {
                                continue;
                            }
                            let j = if delta < 0 {
                                ix - stride[k]
                            } else {
                                ix + stride[k]
                            };
                            let b = self.v[j];
                            if b < 0. {
                                continue;
                            }
                            let mut q = p;
                            q[k] = self.lo[k] + neighbor as f64 * self.h;
                            let after_b = if b <= pad {
                                field(b.max(-brush(tool, q)))
                            } else {
                                field(b)
                            };
                            let b = field(b);
                            let old_t = -a / (b - a);
                            let new_t = -after / (after_b - after);
                            if (old_t - new_t) * self.h > springrep::tol::LINEAR {
                                let along = (old_t + new_t) / 2.;
                                q[k] = p[k] + (q[k] - p[k]) * along;
                                if brush(tool, q) < 0. {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }
        }
        false
    }

    pub(super) fn subtract_sharp(
        &mut self,
        tool: &Prepared,
        halo: f64,
        stock: (P, P),
    ) -> StepResult<()> {
        let (lo, hi) = bounds(tool);
        if gap((lo, hi), stock) > 0. {
            return Ok(());
        }
        let pad = halo + 2. * self.h;
        if !self.sharp_cut_witness(tool, lo, hi, pad) {
            return Err("no resolved sharp cutter intersection at this sampling detail".into());
        }
        let [nx, ny, _] = self.size;
        for z in self.range(2, lo[2] - pad, hi[2] + pad) {
            for y in self.range(1, lo[1] - pad, hi[1] + pad) {
                for x in self.range(0, lo[0] - pad, hi[0] + pad) {
                    let cell = &mut self.v[x + nx * (y + ny * z)];
                    if *cell > pad {
                        continue;
                    }
                    let p = std::array::from_fn(|i| self.lo[i] + [x, y, z][i] as f64 * self.h);
                    let d = brush(tool, p);
                    *cell = cell.max(-d);
                }
            }
        }
        if !tool.complete() {
            return Err("no resolved sharp cutter interior at this sampling detail".into());
        }
        Ok(())
    }
}
