//! Simplify the surface net using plane quadrics and endpoint collapses.
//! Disjoint one-rings per batch keep link and orientation tests valid.
use super::Vec3;
#[derive(Clone, Copy, Default)]
struct Quad([f64; 10]);
impl Quad {
    fn add(&mut self, q: Self) {
        for (x, y) in self.0.iter_mut().zip(q.0) {
            *x += y;
        }
    }
    fn error(self, p: Vec3) -> f64 {
        let [a, b, c, d, e, f, g, h, i, j] = self.0;
        let Vec3 { x, y, z } = p;
        x * (a * x + 2. * (b * y + c * z + d))
            + y * (e * y + 2. * (f * z + g))
            + z * (h * z + 2. * i)
            + j
    }
}
pub(super) fn reduce(points: &[Vec3], faces: &mut Vec<[u32; 3]>, step: f64) {
    let normal = |face: [u32; 3]| {
        let [a, b, c] = face.map(|k| points[k as usize]);
        (b - a).cross(c - a)
    };
    let mut q = vec![Quad::default(); points.len()];
    for &face in faces.iter() {
        let n = normal(face);
        let l = n.norm();
        if l < 1e-12 {
            continue;
        }
        let p = n * (1. / l);
        let Vec3 { x, y, z } = p;
        let d = -p.dot(points[face[0] as usize]);
        let plane = Quad([
            x * x,
            x * y,
            x * z,
            x * d,
            y * y,
            y * z,
            y * d,
            z * z,
            z * d,
            d * d,
        ]);
        for i in face {
            q[i as usize].add(plane);
        }
    }
    let mut adjacent = vec![Vec::new(); points.len()];
    let mut changed = vec![false; points.len()];
    let mut map: Vec<_> = (0..points.len() as u32).collect();
    let mut candidates = vec![];
    while faces.len() > 10000 {
        for a in &mut adjacent {
            a.clear()
        }
        changed.fill(false);
        candidates.clear();
        for (i, &f) in faces.iter().enumerate() {
            for j in 0..3 {
                let a = f[j] as usize;
                let b = f[(j + 1) % 3] as usize;
                adjacent[a].push(i);
                let cost = q[a].error(points[b]);
                if cost < step * step * 0.5 {
                    candidates.push((
                        cost.max(0.) + 1e-5 * (points[b] - points[a]).dot(points[b] - points[a]),
                        a,
                        b,
                    ));
                }
            }
        }
        candidates.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut collapsed = 0;
        for &(_, a, b) in &candidates {
            if changed[a] || changed[b] {
                continue;
            }
            let mut common = 0;
            let mut links = 0;
            let mut ok = true;
            for &i in &adjacent[a] {
                let f = faces[i];
                let next = f[(f.iter().position(|&id| id as usize == a).unwrap() + 1) % 3];
                if next as usize != b && adjacent[b].iter().any(|&j| faces[j].contains(&next)) {
                    common += 1
                }
                if f.contains(&(b as u32)) {
                    links += 1;
                    continue;
                }
                let old = normal(f);
                let new = normal(f.map(|id| if id as usize == a { b as u32 } else { id }));
                if new.norm() < 1e-8 || old.dot(new) <= 0.65 * old.norm() * new.norm() {
                    ok = false;
                    break;
                }
            }
            if !ok || common != 2 || links != 2 {
                continue;
            }
            map[a] = b as u32;
            let qa = q[a];
            q[b].add(qa);
            collapsed += 1;
            for &i in adjacent[a].iter().chain(&adjacent[b]) {
                for k in faces[i] {
                    changed[k as usize] = true;
                }
            }
            if faces.len() - collapsed * 2 <= 10000 {
                break;
            }
        }
        if collapsed == 0 {
            break;
        }
        faces.retain_mut(|f| {
            *f = f.map(|i| map[i as usize]);
            f[0] != f[1] && f[1] != f[2] && f[2] != f[0]
        });
    }
}
