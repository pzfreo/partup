//! Conservative separation test and bounded NURBS recovery for skew spline prisms.
use super::util::{restore_face_names, reverse_span, sew_valid_solid};
use super::*;
use springrep::{
    geom::{Curve, NurbsSurface, Surface},
    sew::{Piece, Span},
    tol::LINEAR,
    topo::FaceName,
};
use std::collections::{BTreeMap, BTreeSet};

struct ExtrudedCurve<'a> {
    deg: usize,
    u_knots: &'a [f64],
    cps: &'a [Vec3],
    weights: Option<&'a [f64]>,
}

fn extruded_spline(surface: &Surface) -> Option<(&springrep::geom::Extrusion, ExtrudedCurve<'_>)> {
    let Surface::Extrusion(ext) = surface else {
        return None;
    };
    if ext.dir.norm() <= 1e-12 {
        return None;
    }
    let curve = match &ext.curve {
        Curve::BSpline(bs) => ExtrudedCurve {
            deg: bs.degree(),
            u_knots: bs.knots(),
            cps: bs.control_points(),
            weights: None,
        },
        Curve::Nurbs(nc) => ExtrudedCurve {
            deg: nc.degree(),
            u_knots: nc.knots(),
            cps: nc.control_points(),
            weights: nc.weights(),
        },
        _ => return None,
    };
    Some((ext, curve))
}

fn bound_single_solid(single: &Brep) -> Option<(Brep, bool)> {
    // Fast-path: leave solids with no spline extrusion walls completely untouched
    // (including multi-shell / void solids like hollow boxes).
    if !single
        .face_ids()
        .any(|fid| extruded_spline(&single.face(fid).surface).is_some())
    {
        return Some((single.clone(), false));
    }
    // `sew_valid_solid` produces a single closed shell; never flatten multi-shell or void solids.
    let sids: Vec<_> = single.solid_ids().collect();
    let &[sid] = sids.as_slice() else {
        return None;
    };
    let body = single.solid(sid);
    if body.shells.len() != 1 || body.outer != 1 || single.shell_ids().count() != 1 {
        return None;
    }

    let mut pieces = Vec::new();
    let mut labels: BTreeMap<String, BTreeSet<FaceName>> = BTreeMap::new();
    for fid in single.face_ids() {
        let f = single.face(fid);
        let spline_ext = extruded_spline(&f.surface);
        let mut loops = Vec::with_capacity(f.loops.len());
        let mut uv_samples: Vec<(f64, f64, Vec3)> = Vec::new();
        let mut has_varying_curved_edge = false;
        let dir_len = spline_ext.as_ref().map_or(1., |(ext, _)| ext.dir.norm());

        for &lp_id in &f.loops {
            let mut spans = Vec::new();
            for &cid in &single.lp(lp_id).coedges {
                let co = single.coedge(cid);
                let edge = single.edge(co.edge);
                let c = edge.curve.as_ref()?;
                let s = Span::new(c.clone(), edge.range.0, edge.range.1);
                spans.push(if co.reversed { reverse_span(&s) } else { s });
                if spline_ext.is_some() {
                    let lo = edge.range.0.min(edge.range.1);
                    let hi = edge.range.0.max(edge.range.1);
                    let mut cuts = vec![lo];
                    let bps = c.breakpoints(lo, hi);
                    let has_bps = !bps.is_empty();
                    cuts.extend(bps);
                    cuts.push(hi);
                    let is_line = matches!(c, Curve::Line(_));
                    let steps = if is_line {
                        1
                    } else if has_bps {
                        16
                    } else {
                        32
                    };
                    let mut ts = Vec::with_capacity((cuts.len() - 1) * (steps + 1));
                    for pair in cuts.windows(2) {
                        for k in 0..=steps {
                            ts.push(pair[0] + (pair[1] - pair[0]) * (k as f64 / steps as f64));
                        }
                    }
                    let uvs = single.coedge_uvs(cid, &ts);
                    if uvs.len() != ts.len() {
                        return None;
                    }
                    let mut e_vmin = f64::INFINITY;
                    let mut e_vmax = f64::NEG_INFINITY;
                    for (&t, uv) in ts.iter().zip(uvs.iter()) {
                        let pt = c.eval(t);
                        if !is_line {
                            e_vmin = e_vmin.min(uv.y);
                            e_vmax = e_vmax.max(uv.y);
                        }
                        uv_samples.push((uv.x, uv.y, pt));
                    }
                    if !is_line && (e_vmax - e_vmin) * dir_len > LINEAR {
                        has_varying_curved_edge = true;
                    }
                }
            }
            loops.push(spans);
        }

        let surface = if let Some((
            ext,
            ExtrudedCurve {
                deg,
                u_knots,
                cps,
                weights,
            },
        )) = spline_ext
        {
            let mut v_min = f64::INFINITY;
            let mut v_max = f64::NEG_INFINITY;
            for &(_, v, _) in &uv_samples {
                v_min = v_min.min(v);
                v_max = v_max.max(v);
            }
            if !v_min.is_finite() || !v_max.is_finite() || (v_max - v_min) * dir_len <= LINEAR {
                return None;
            }
            if has_varying_curved_edge {
                let pad = 0.02 * (v_max - v_min);
                v_min -= pad;
                v_max += pad;
            }
            let v_span = v_max - v_min;
            let mut net = Vec::with_capacity(cps.len() * 2);
            for &p in cps {
                net.push(p + ext.dir * v_min);
                net.push(p + ext.dir * v_max);
            }
            let w_net = weights.map(|ws| {
                let mut out = Vec::with_capacity(ws.len() * 2);
                for &w in ws {
                    out.push(w);
                    out.push(w);
                }
                out
            });
            let ns = NurbsSurface::new(
                (deg, 1),
                (u_knots.to_vec(), vec![0., 0., 1., 1.]),
                (cps.len(), 2),
                net,
                w_net,
            )
            .ok()?;
            // Verify every boundary sample maps directly onto the bounded patch within LINEAR.
            for &(u, v, pt) in &uv_samples {
                let w = ((v - v_min) / v_span).clamp(0., 1.);
                if ns.eval(u, w).dist(pt) > LINEAR {
                    return None;
                }
            }
            Surface::Nurbs(Box::new(ns))
        } else {
            f.surface.clone()
        };
        let lbl = format!("f{}", labels.len());
        labels.insert(lbl.clone(), f.names.clone());
        pieces.push(Piece::bounded(surface, loops, &lbl));
    }

    let mut out = sew_valid_solid(&pieces, "bound", "failed to bound spline extrusions").ok()?;
    restore_face_names(&mut out, &labels);
    if out.face_ids().count() != single.face_ids().count() {
        return None;
    }
    let v_orig = measure::volume(single);
    let v_new = measure::volume(&out);
    if !v_new.is_finite() || (v_new - v_orig).abs() > 1e-6 * v_orig.abs().max(1e-6) {
        return None;
    }
    Some((out, true))
}

/// Replace every `Surface::Extrusion(BSpline | Nurbs)` face in `b` (across all single-shell
/// solids) with an exact mathematically identical bounded `Surface::Nurbs((deg, 1))` spanning
/// only the face's trimmed `v` extent. Returns `None` if no faces were converted or any
/// converted solid fails strict validation.
pub(super) fn bound_spline_extrusions(b: &Brep) -> Option<Brep> {
    let ids: Vec<_> = b.solid_ids().collect();
    if ids.is_empty() {
        return None;
    }
    let mut any_converted = false;
    let mut out = Brep::new();
    for sid in ids {
        let single = boolean::solids_of(b, &[sid]);
        let (part, converted) = bound_single_solid(&single)?;
        any_converted |= converted;
        out.append(&part);
    }
    if !any_converted || !each_solid_valid(&out) {
        return None;
    }
    Some(out)
}

/// Retry a failed Boolean after converting unbounded `Surface::Extrusion(BSpline | Nurbs)`
/// faces on either operand into exact bounded degree-`(deg, 1)` `Surface::Nurbs` patches
/// so surface-surface intersection operates on tight convex hulls (#174, #178).
pub(super) fn recover_bounded_boolean(a: &Brep, b: &Brep, op: Boolean) -> Option<Brep> {
    let ba = bound_spline_extrusions(a);
    let bb = bound_spline_extrusions(b);
    if ba.is_none() && bb.is_none() {
        return None;
    }
    let lhs = ba.as_ref().unwrap_or(a);
    let rhs = bb.as_ref().unwrap_or(b);
    let out = try_boolean(lhs, rhs, op).ok()?;
    let multi_add = op == Boolean::Add && out.solid_ids().count() > 1;
    if op == Boolean::Add
        && (a.solid_ids().next().is_some() || b.solid_ids().next().is_some())
        && out.solid_ids().next().is_none()
    {
        return None;
    }
    if multi_add {
        if !each_solid_valid(&out) {
            return None;
        }
    } else if !springrep::check::check(&out).is_empty() {
        return None;
    }
    Some(out)
}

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

    #[test]
    fn bound_spline_extrusions_preserves_reversed_walls_and_multi_solid() {
        // Blind pocket cut into a box has inward-facing (`reversed`) spline extrusion walls.
        let pocket = crate::compile(
            &crate::parse(
                r#"partdown 2 part "Pocket" {
                    sketch plate on xy { border = rect(20, 16) }
                    block = extrude(plate, 8)
                    sketch s on xy(8) {
                        well = path([5, 0], spline([[0, 2.5], [-5, 0]]), spline([[0, -2.5], [5, 0]]))
                    }
                    recess = cut(s, depth: 4)
                }"#,
            )
            .unwrap(),
            &Default::default(),
        )
        .unwrap();
        let orig = pocket.solid();
        assert!(
            orig.face_ids()
                .any(|id| matches!(orig.face(id).surface, Surface::Extrusion(_)))
        );
        let bounded = bound_spline_extrusions(orig).expect("bound reversed spline walls");
        assert!(
            bounded
                .face_ids()
                .all(|id| !matches!(bounded.face(id).surface, Surface::Extrusion(_)))
        );
        assert!(springrep::check::check(&bounded).is_empty());
        assert_eq!(bounded.solid_ids().count(), 1);
        assert!((measure::volume(&bounded) - measure::volume(orig)).abs() < 1e-7);

        // Multi-solid Brep converts each solid independently and preserves both solids.
        let rim =
            "path([-1.5,0],spline([[-0.5,1],[0.5,0],[1.5,1]]),line([1.5,-4]),line([-1.5,-4]))";
        let a = prism([0.; 3], [-0.8, 0.6, 0.], rim);
        let b = prism([3., 4., 0.], [0., 0., 1.], rim);
        let pair = recover(a.solid(), b.solid(), Boolean::Add).unwrap();
        assert_eq!(pair.solid_ids().count(), 2);
        let bounded_pair = bound_spline_extrusions(&pair).expect("bound multi-solid");
        assert_eq!(bounded_pair.solid_ids().count(), 2);
        assert!(springrep::check::check(&bounded_pair).is_empty());
        assert!((measure::volume(&bounded_pair) - measure::volume(&pair)).abs() < 1e-7);
    }

    #[test]
    fn recover_bounded_boolean_conserves_transverse_skew_prism_volumes() {
        let rim = "path([-2,0],spline([[-0.7,1.2],[0.7,1.2],[2,0]]),line([0,-2]))";
        let a = prism([0., 0., 0.], [0., 0., 1.], rim);
        let b = prism([0., 0.5, 0.], [-0.8, 0.6, 0.], rim);
        let va = measure::volume(a.solid());
        let vb = measure::volume(b.solid());
        let u = recover_bounded_boolean(a.solid(), b.solid(), Boolean::Add).unwrap();
        let i = recover_bounded_boolean(a.solid(), b.solid(), Boolean::Intersect).unwrap();
        let d = recover_bounded_boolean(a.solid(), b.solid(), Boolean::Cut).unwrap();
        let (vu, vi, vd) = (
            measure::volume(&u),
            measure::volume(&i),
            measure::volume(&d),
        );
        assert!(vi > 0.1 && vd > 0.1 && vd < va);
        assert!(((vu + vi) - (va + vb)).abs() < 1e-6);
        assert!(((vd + vi) - va).abs() < 1e-6);
    }

    #[test]
    fn bound_spline_extrusions_handles_voids_neg_v_curved_trims_periodic_and_holes() {
        let compile =
            |src: &str| crate::compile(&crate::parse(src).unwrap(), &Default::default()).unwrap();

        // 1. Pure planar/cylindrical solid returns None (no spline extrusion faces).
        let box_part = compile(
            r#"partdown 2 part "Box" {
                sketch s on xy { p = rect(10, 10) }
                b = extrude(s, 6)
                h = hole(b.top, at: [0, 0], d: 3)
            }"#,
        );
        assert!(bound_spline_extrusions(box_part.solid()).is_none());

        // 2. Hollow spline prism with an interior void (BREP_WITH_VOIDS) is never flattened.
        let hollow_spline = compile(
            r#"partdown 2 part "HollowSpline" {
                sketch s on xy {
                    outer = path([-6, 0], spline([[-2, 5], [2, 5], [6, 0]]), spline([[2, -5], [-2, -5], [-6, 0]]))
                }
                b = extrude(s, 10)
                sketch v on xy(2) { inner = rect(3, 3) }
                c = cut(v, from: -4, depth: 4)
            }"#,
        );
        assert_eq!(hollow_spline.solid().shell_ids().count(), 2);
        assert!(bound_spline_extrusions(hollow_spline.solid()).is_none());

        // 3. Hollow planar box (2 shells, untouched) combined with a skew spline prism keeps BREP_WITH_VOIDS.
        let hollow_box = compile(
            r#"partdown 2 part "HollowBox" {
                sketch s on xy { p = rect(16, 16) }
                b = extrude(s, 12)
                sketch v on xy(2) { inner = rect(4, 4) }
                c = cut(v, from: -4, depth: 4)
            }"#,
        );
        let rim = "path([-2,0],spline([[-0.7,1.2],[0.7,1.2],[2,0]]),line([0,-2]))";
        let skew = prism([8., 0., 6.], [0.8, 0.6, 0.], rim);
        let combined =
            recover_bounded_boolean(hollow_box.solid(), skew.solid(), Boolean::Add).unwrap();
        assert_eq!(combined.shell_ids().count(), 2);
        assert!(springrep::check::check(&combined).is_empty());

        // 4. Negative and straddling v domains (`both: true` and negative offset).
        let neg_v = compile(
            r#"partdown 2 part "NegV" {
                sketch s on xy(-10) {
                    p = path([-3, 0], spline([[-1, 2], [1, 2], [3, 0]]), line([0, -2]))
                }
                b = extrude(s, 5)
            }"#,
        );
        let b_neg = bound_spline_extrusions(neg_v.solid()).unwrap();
        assert!((measure::volume(&b_neg) - measure::volume(neg_v.solid())).abs() < 1e-7);
        let straddle = prism([0.; 3], [0., 0., 1.], rim);
        let b_strad = bound_spline_extrusions(straddle.solid()).unwrap();
        assert!((measure::volume(&b_strad) - measure::volume(straddle.solid())).abs() < 1e-7);

        // 5. Curved v-varying boundary edge (spline prism pre-trimmed by an oblique plane) + drilled circular hole.
        let pre_trimmed = compile(
            r#"partdown 2 part "Trimmed" {
                sketch s on xy {
                    p = path([-4, 0], spline([[-1.5, 3], [1.5, 3], [4, 0]]), line([0, -3]))
                }
                b = extrude(s, 10)
                h = hole(b.top, at: [0, 0], d: 1.5)
                sketch clip on place(origin: [0, 0, 7], z: [0, 0.6, 0.8], x: [1, 0, 0]) {
                    c = rect(20, 20)
                }
                t = cut(clip, depth: 10)
            }"#,
        );
        let b_trim = bound_spline_extrusions(pre_trimmed.solid()).unwrap();
        assert!(springrep::check::check(&b_trim).is_empty());
        assert!((measure::volume(&b_trim) - measure::volume(pre_trimmed.solid())).abs() < 1e-6);

        // 6. Closed periodic spline (`spline(plot(...))`) and multi-span (5-point) cubic spline.
        let periodic = compile(
            r#"partdown 2 part "Periodic" {
                sketch s on xy {
                    p = spline(plot(a, from: 0, to: 330, count: 12, at: [(4 + 0.5 * cos(2 * a * 1 deg)) * cos(a * 1 deg), (4 + 0.5 * cos(2 * a * 1 deg)) * sin(a * 1 deg)]))
                }
                b = extrude(s, 6)
            }"#,
        );
        let b_per = bound_spline_extrusions(periodic.solid()).unwrap();
        assert!(springrep::check::check(&b_per).is_empty());
        assert!((measure::volume(&b_per) - measure::volume(periodic.solid())).abs() < 1e-6);

        let multi_span = compile(
            r#"partdown 2 part "MultiSpan" {
                sketch s on xy {
                    p = path([5, 0], spline([[2.5, 1.875], [0, 2.5], [-2.5, 1.875], [-5, 0]]), line([0, -3]))
                }
                b = extrude(s, 8)
            }"#,
        );
        let b_ms = bound_spline_extrusions(multi_span.solid()).unwrap();
        assert!(springrep::check::check(&b_ms).is_empty());
        assert!((measure::volume(&b_ms) - measure::volume(multi_span.solid())).abs() < 1e-6);
    }
}
