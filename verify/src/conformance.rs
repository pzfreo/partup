//! Producer-independent checks on external STEP files. No compiler linkage.
use quiddity::kernel::{Part, read_step};
use std::{fs, path::Path};
pub(super) fn load(path: &Path) -> Result<Part, String> {
    let bytes = fs::read(path).map_err(|e| e.to_string())?;
    let part = read_step(&bytes).map_err(|e| format!("{e:?}"))?;
    if part.solids.is_empty() || !part.unresolved_faces().is_empty() {
        return Err("empty or unresolved geometry".into());
    }
    for i in 0..part.solids.len() {
        if !part.solid_is_geometrically_valid(i) {
            return Err(format!(
                "solid {i}: topology valid={}, bad faces {:?}",
                part.solid_is_valid(i),
                part.bad_faces(i)
            ));
        }
        let mass = part
            .solid_inertia(i)
            .ok_or_else(|| format!("solid {i}: mass unavailable"))?;
        if !mass.volume.is_finite()
            || mass.volume <= 0.
            || mass.centroid.iter().any(|x| !x.is_finite())
        {
            return Err(format!("solid {i}: invalid mass"));
        }
    }
    Ok(part)
}
pub fn run() -> Result<(), String> {
    let args = std::env::args_os().skip(1).collect::<Vec<_>>();
    if args[0] == "--audit" && args.len() == 2 {
        let part = load(Path::new(&args[1]))?;
        println!("{} solids, {} faces", part.solids.len(), part.faces.len());
        return Ok(());
    }
    if args[0] == "--compare" && args.len() == 3 {
        let a = load(Path::new(&args[1])).map_err(|e| format!("first: {e}"))?;
        let b = load(Path::new(&args[2])).map_err(|e| format!("second: {e}"))?;
        compare(&a, &b)?;
        println!(
            "sampled match: {} solids, {} vs {} faces",
            a.solids.len(),
            a.faces.len(),
            b.faces.len()
        );
        return Ok(());
    }
    Err("expected --audit file.step or --compare a.step b.step".into())
}

use quiddity::kernel::{
    cloud::{FaceProbe, KdTree},
    geom::{V3, dist},
};
const MM: f64 = 0.01;
fn samples(p: &Part, i: usize) -> Result<Vec<V3>, String> {
    let mut points = vec![];
    for &f in &p.solids[i].faces {
        let cloud = p.face_cloud(f, MM / 2.);
        if cloud.is_empty() || cloud.iter().flatten().any(|n| !n.is_finite()) {
            return Err(format!("unsampled face {f}"));
        }
        points.extend(cloud);
    }
    if points.is_empty() {
        return Err("empty boundary".into());
    }
    Ok(points)
}
struct CachedSolid {
    points: Vec<V3>,
    tree: KdTree,
}

fn cached_solid<'a>(
    part: &Part,
    index: usize,
    cache: &'a mut [Option<Result<CachedSolid, String>>],
) -> Result<&'a CachedSolid, String> {
    let slot = cache[index].get_or_insert_with(|| {
        let points = samples(part, index)?;
        let tree = KdTree::new(&points);
        Ok(CachedSolid { points, tree })
    });
    slot.as_ref().map_err(Clone::clone)
}

// A nearby sample is a witness. Where the sampling grids differ, query
// the trimmed faces themselves, building one face probe at a time.
fn directed(from: &[V3], target: &Part, i: usize, tree: &KdTree) -> Result<(), String> {
    let mut pending: Vec<_> = from
        .iter()
        .copied()
        .filter(|q| tree.nearest(*q).1 > MM)
        .collect();
    pending.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]));
    let mut matched = vec![false; pending.len()];
    for &f in &target.solids[i].faces {
        let bb = target.face_bounds(f);
        let mut probe = None;
        let start = pending.partition_point(|p| p[0] < bb.min[0] - MM);
        for (q, found) in pending[start..].iter().zip(&mut matched[start..]) {
            if q[0] > bb.max[0] + MM {
                break;
            }
            if !*found && bb.contains(*q, MM) {
                *found = probe
                    .get_or_insert_with(|| FaceProbe::new(target, f))
                    .distance(*q)
                    <= MM;
            }
        }
    }
    if let Some(k) = matched.iter().position(|ok| !*ok) {
        return Err(format!(
            "boundary sample {:?} outside {MM} mm tolerance",
            pending[k]
        ));
    }
    Ok(())
}
fn pair(
    a: &Part,
    i: usize,
    b: &Part,
    j: usize,
    cache_a: &mut [Option<Result<CachedSolid, String>>],
    cache_b: &mut [Option<Result<CachedSolid, String>>],
) -> Result<(), String> {
    let x = a.solid_bounds(i);
    let y = b.solid_bounds(j);
    if ![dist(x.min, y.min), dist(x.max, y.max)]
        .iter()
        .all(|d| *d <= MM)
    {
        return Err("world bounds differ".into());
    }
    let m = a.solid_inertia(i).ok_or("missing inertia")?;
    let n = b.solid_inertia(j).ok_or("missing inertia")?;
    if dist(m.centroid, n.centroid) > MM {
        return Err("centroids differ".into());
    }
    let rel = |x: f64, y: f64| (x - y).abs() <= 1e-6 + 1e-4 * x.abs().max(y.abs());
    if !rel(m.volume, n.volume) {
        return Err(format!("volume {} vs {} mm^3", m.volume, n.volume));
    }
    let area = a.solid_mass(i).ok_or("missing area")?.1;
    let other = b.solid_mass(j).ok_or("missing area")?.1;
    if !area.is_finite() || !other.is_finite() || area <= 0. || other <= 0. || !rel(area, other) {
        return Err(format!("area {area} vs {other} mm^2"));
    }
    let u = cached_solid(a, i, cache_a)?;
    let v = cached_solid(b, j, cache_b)?;
    directed(&u.points, b, j, &v.tree).map_err(|e| format!("forward: {e}"))?;
    directed(&v.points, a, i, &u.tree).map_err(|e| format!("reverse: {e}"))
}
// Find a bijection even when repeated solids have overlapping tolerance windows.
fn assign(i: usize, edges: &[Vec<usize>], owners: &mut [Option<usize>], seen: &mut [bool]) -> bool {
    for &j in &edges[i] {
        if seen[j] {
            continue;
        }
        seen[j] = true;
        if owners[j].is_none_or(|old| assign(old, edges, owners, seen)) {
            owners[j] = Some(i);
            return true;
        }
    }
    false
}
fn format_candidate_errors(reasons: &[String]) -> String {
    if reasons.is_empty() {
        String::from("world bounds differ")
    } else {
        reasons.join("; ")
    }
}
fn compare(a: &Part, b: &Part) -> Result<(), String> {
    let n = a.solids.len();
    if b.solids.len() != n {
        return Err(format!("solid count {n} vs {}", b.solids.len()));
    }
    let mut cache_a: Vec<Option<Result<CachedSolid, String>>> = (0..n).map(|_| None).collect();
    let mut cache_b: Vec<Option<Result<CachedSolid, String>>> = (0..n).map(|_| None).collect();
    let mut edges = vec![];
    let mut owners = vec![None; n];
    for i in 0..n {
        let mut choices = vec![];
        let mut reasons = vec![];
        for j in 0..n {
            match pair(a, i, b, j, &mut cache_a, &mut cache_b) {
                Ok(()) => choices.push(j),
                Err(e) if e != "world bounds differ" => reasons.push(format!("candidate {j}: {e}")),
                Err(_) => {}
            }
        }
        if choices.is_empty() {
            return Err(format!("solid {i}: {}", format_candidate_errors(&reasons)));
        }
        edges.push(choices);
        if !assign(i, &edges, &mut owners, &mut vec![false; n]) {
            return Err(format!("no unique assignment for solid {i}"));
        }
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn overlapping_candidates() {
        let edges = vec![vec![0, 1], vec![0], vec![1]];
        let mut owners = vec![None; 3];
        assert!(assign(0, &edges, &mut owners, &mut [false; 3]));
        assert!(assign(1, &edges, &mut owners, &mut [false; 3]));
        assert!(!assign(2, &edges, &mut owners, &mut [false; 3]));
    }

    #[test]
    fn augmenting_path_finds_unique_assignment() {
        // Solid 0 initially claims 0; solid 1 forces 0 to move to 1; solid 2 takes 2.
        let edges = vec![vec![0, 1], vec![0], vec![1, 2]];
        let mut owners = vec![None; 3];
        for i in 0..3 {
            assert!(assign(i, &edges, &mut owners, &mut [false; 3]));
        }
        assert_eq!(owners, vec![Some(1), Some(0), Some(2)]);
    }

    #[test]
    fn format_candidate_errors_preserves_all_reasons() {
        assert_eq!(format_candidate_errors(&[]), "world bounds differ");
        let reasons = vec![
            "candidate 0: volume 10 vs 12 mm^3".to_string(),
            "candidate 1: area 24 vs 28 mm^2".to_string(),
        ];
        let joined = format_candidate_errors(&reasons);
        assert!(joined.contains("candidate 0: volume 10 vs 12 mm^3"));
        assert!(joined.contains("candidate 1: area 24 vs 28 mm^2"));
    }
}
