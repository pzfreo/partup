//! Conceptual full-depth external spur and transverse bevel gear profile generator.
use super::*;
use crate::LanguageVersion;

// Conceptual full-depth external spur / bevel gear section.
// Supports both:
// - polygonal outlines (`arcs == false`): 4-segment chordal involute flanks,
//   straight tip and root chords, and radial relief below the base circle when
//   `root < base`;
// - G1 arc-fitted outlines (`arcs == true`): exact circular tip and root arcs
//   paired with 4-arc G1 involute flank splines (fitted inward from a 3-point
//   outer circumcircle through tangent-propagating inner circular arcs) and
//   radial relief below the base circle when `root < base`.
// Supports ISO 53 profile shift (`shift`, dimensionless coefficient x with radial
// shift x*m) and Tredgold back-cone transverse bevel projection (`cone`, pitch-cone
// half-angle in [0, pi/2)).
const INVOLUTE_STEPS: usize = 4;

/// Fit an oriented circular arc from `a` through `mid` to `b`, returning `(geom, end_tangent)`.
/// Places the center directly on the perpendicular bisector of `[a, b]` to avoid chord-parallel
/// cancellation, and falls back to a straight chord if the points are nearly collinear, the
/// radius exceeds `1e7 mm`, or endpoint reconstruction exceeds `1e-8 mm`.
fn circumcircle_arc(a: V, mid: V, b: V) -> (Geom, V) {
    let chord = b - a;
    let chord_len = chord.norm();
    let mid_ab = (a + b) * 0.5;
    let h_vec = chord * 0.5;
    let w = mid - mid_ab;
    let h_perp = h_vec.perp();
    let denom = 2.0 * w.dot(h_perp);
    if !denom.is_finite() || denom.abs() <= 1e-12 * chord_len * chord_len {
        let t = if chord_len > 0.0 {
            chord * (1.0 / chord_len)
        } else {
            V::new(1.0, 0.0)
        };
        return (Geom::Line { a, b }, t);
    }
    let c = mid_ab + h_perp * ((w.dot(w) - h_vec.dot(h_vec)) / denom);
    let r = a.dist(c);
    if !r.is_finite() || r > 1e7 || r <= springrep::tol::LINEAR {
        let t = chord * (1.0 / chord_len);
        return (Geom::Line { a, b }, t);
    }
    let ccw = (mid - a).cross(chord) > 0.0;
    let va = a - c;
    let vb = b - c;
    let sweep = va.cross(vb).atan2(va.dot(vb));
    if !sweep.is_finite()
        || (ccw && sweep <= 1e-12)
        || (!ccw && sweep >= -1e-12)
        || r * sweep.abs() <= springrep::tol::LINEAR
    {
        let t = chord * (1.0 / chord_len);
        return (Geom::Line { a, b }, t);
    }
    let a0 = angle(va);
    let arc = Geom::Arc { c, r, a0, sweep };
    if arc.start().dist(a) > 1e-8 || arc.end().dist(b) > 1e-8 {
        let t = chord * (1.0 / chord_len);
        return (Geom::Line { a, b }, t);
    }
    let bn = vb.norm();
    let end_tangent = if ccw {
        V::new(-vb.y / bn, vb.x / bn)
    } else {
        V::new(vb.y / bn, -vb.x / bn)
    };
    (arc, end_tangent)
}

/// Fit an oriented circular arc from `a` to `b` matching unit `start_tangent` at `a`,
/// returning `(geom, end_tangent)`. Falls back to a straight chord when nearly collinear,
/// the radius exceeds `1e7 mm`, or endpoint reconstruction exceeds `1e-8 mm`.
fn tangent_arc(a: V, b: V, start_tangent: V) -> (Geom, V) {
    let d = b - a;
    let d_len = d.norm();
    let n = start_tangent.perp();
    let denom = 2.0 * d.dot(n);
    if !denom.is_finite() || denom.abs() <= 1e-12 * d_len {
        let t = if d_len > 0.0 {
            d * (1.0 / d_len)
        } else {
            start_tangent
        };
        return (Geom::Line { a, b }, t);
    }
    let s = d.dot(d) / denom;
    let r = s.abs();
    if !r.is_finite() || r > 1e7 || r <= springrep::tol::LINEAR {
        let t = d * (1.0 / d_len);
        return (Geom::Line { a, b }, t);
    }
    let c = a + n * s;
    let ccw = s > 0.0;
    let va = a - c;
    let vb = b - c;
    let sweep = va.cross(vb).atan2(va.dot(vb));
    if !sweep.is_finite()
        || (ccw && sweep <= 1e-12)
        || (!ccw && sweep >= -1e-12)
        || r * sweep.abs() <= springrep::tol::LINEAR
    {
        let t = d * (1.0 / d_len);
        return (Geom::Line { a, b }, t);
    }
    let a0 = angle(va);
    let arc = Geom::Arc { c, r, a0, sweep };
    if arc.start().dist(a) > 1e-8 || arc.end().dist(b) > 1e-8 {
        let t = d * (1.0 / d_len);
        return (Geom::Line { a, b }, t);
    }
    let bn = vb.norm();
    let end_tangent = if ccw {
        V::new(-vb.y / bn, vb.x / bn)
    } else {
        V::new(vb.y / bn, -vb.x / bn)
    };
    (arc, end_tangent)
}

/// Build the 4 G1-continuous circular arc segments for one involute flank traversed inward
/// from `t_4 = hi` down to `t_0 = lo`: `[seg(4->3), seg(3->2), seg(2->1), seg(1->0)]`.
fn involute_flank_arcs_inward(
    flank_at: impl Fn(f64) -> V,
    lo: f64,
    hi: f64,
) -> [Geom; INVOLUTE_STEPS] {
    let ts: [f64; INVOLUTE_STEPS + 1] =
        std::array::from_fn(|k| lo + (hi - lo) * k as f64 / INVOLUTE_STEPS as f64);
    let pts: [V; INVOLUTE_STEPS + 1] = std::array::from_fn(|k| flank_at(ts[k]));
    let outer_mid = flank_at(0.5 * (ts[INVOLUTE_STEPS - 1] + ts[INVOLUTE_STEPS]));
    let (seg3, mut tangent) = circumcircle_arc(pts[4], outer_mid, pts[3]);
    let (seg2, next_t) = tangent_arc(pts[3], pts[2], tangent);
    tangent = next_t;
    let (seg1, next_t) = tangent_arc(pts[2], pts[1], tangent);
    tangent = next_t;
    let (seg0, _) = tangent_arc(pts[1], pts[0], tangent);
    [seg3, seg2, seg1, seg0]
}

#[allow(clippy::too_many_arguments)]
pub(super) fn gear(
    version: LanguageVersion,
    n: usize,
    m: f64,
    backlash: f64,
    pressure: f64,
    phase: f64,
    shift: f64,
    cone: f64,
    requested_arcs: Option<bool>,
) -> R<Region> {
    if !(0. ..PI / 2.).contains(&pressure) || pressure == 0. {
        return Err(Error::model("invalid pressure angle"));
    }
    if !shift.is_finite() {
        return Err(Error::model("invalid gear shift"));
    }
    if !cone.is_finite() || !(0. ..PI / 2.).contains(&cone) {
        return Err(Error::model("invalid gear cone angle"));
    }
    let cos_cone = if cone == 0. { 1. } else { cone.cos() };
    // Full-depth rack undercut limit on Tredgold's virtual spur gear.
    let virtual_teeth = n as f64 / cos_cone;
    let undercut_rhs = if shift > 0. {
        2. * (1. - shift).max(0.)
    } else {
        2.
    };
    let below_rack = virtual_teeth * pressure.sin().powi(2) < undercut_rhs;
    // Native Partdown 3 low-tooth spur products without an arcs option
    // establish chordal conceptual teeth, even below rack undercut. Keep
    // that evidenced default distinct from explicit upstream arc modes
    // and its inferred curved default for other V3 gears.
    let conceptual_low =
        requested_arcs.is_none() && version == LanguageVersion::V3 && cone == 0. && below_rack;
    let arcs = requested_arcs.unwrap_or(version == LanguageVersion::V3 && !conceptual_low);
    if !(3..=128).contains(&n) || backlash < 0. {
        return Err(Error::model(if !arcs && !conceptual_low {
            "expected teeth above the rack undercut limit, at most 128, and nonnegative backlash"
        } else if conceptual_low {
            "expected 3 to 128 teeth and nonnegative backlash"
        } else {
            "expected 3..=128 teeth and nonnegative backlash"
        }));
    }
    if !arcs && !conceptual_low && below_rack {
        return Err(Error::model(
            "expected teeth above the rack undercut limit, at most 128, and nonnegative backlash",
        ));
    }
    let pitch = m * n as f64 / 2.;
    let base = pitch * pressure.cos();
    let tip = if shift == 0. && cone == 0. {
        pitch + m
    } else {
        pitch + (1. + shift) * m * cos_cone
    };
    let root = if shift == 0. && cone == 0. {
        pitch - 1.25 * m
    } else {
        pitch - (1.25 - shift) * m * cos_cone
    };
    if !root.is_finite()
        || !tip.is_finite()
        || root <= springrep::tol::LINEAR
        || tip <= root + springrep::tol::LINEAR
        || tip <= base + springrep::tol::LINEAR
    {
        return Err(Error::model(
            "gear shift or cone leaves invalid tooth radii",
        ));
    }
    let step = TAU / n as f64;
    let half = if shift == 0. && cone == 0. {
        step / 4. - backlash / (2. * pitch) + pressure.tan() - pressure
    } else if cone == 0. {
        step / 4. - backlash / (2. * pitch) + shift * m * pressure.tan() / pitch + pressure.tan()
            - pressure
    } else {
        let half_pitch = step / 4. - backlash / (2. * pitch)
            + if shift == 0. {
                0.
            } else {
                shift * m * pressure.tan() / pitch
            };
        half_pitch + (pressure.tan() - pressure) / cos_cone
    };
    let param = |r: f64| ((r / base).powi(2) - 1.).max(0.).sqrt();
    let lo = param(root);
    let hi = param(tip);
    if hi <= lo + 1e-12 {
        return Err(Error::model("gear shift or cone leaves degenerate flanks"));
    }
    let angle_fn = |t: f64| {
        if cone == 0. {
            half - (t - t.atan())
        } else {
            half - (t - t.atan()) / cos_cone
        }
    };
    let tip_angle = angle_fn(hi);
    let root_angle = angle_fn(lo);
    if !tip_angle.is_finite()
        || !root_angle.is_finite()
        || tip_angle <= 0.
        || root_angle <= 0.
        || root_angle >= step / 2.
        || 2. * tip * tip_angle.sin() <= springrep::tol::LINEAR
        || 2. * root * (step / 2. - root_angle).sin() <= springrep::tol::LINEAR
    {
        return Err(Error::model(
            "gear backlash, shift, or cone leaves invalid teeth",
        ));
    }
    let relief = if shift == 0. && cone == 0. {
        base - root > springrep::tol::LINEAR
    } else {
        // Dimensionless, module-invariant relief decision:
        // (base - root) / m = (1.25 - shift) * cos(cone) - 0.5 * n * (1 - cos(pressure)).
        // Keeps proportionally scaled bevel sections in identical 12- vs 10-edge/tooth
        // topology for 1:1 `loft([big, small])` correspondence.
        let relief_ratio = (1.25 - shift) * cos_cone - 0.5 * (n as f64) * (1.0 - pressure.cos());
        let needs_relief = relief_ratio > 1e-6;
        if needs_relief && base - root <= springrep::tol::LINEAR {
            return Err(Error::model(
                "gear module is too small to resolve radial root relief",
            ));
        }
        needs_relief
    };
    let flank = |tooth: usize, sign: f64, t: f64| {
        let a = phase + tooth as f64 * step;
        polar(a + sign * angle_fn(t)) * (base * t.hypot(1.))
    };
    let root_pt = |tooth: usize, sign: f64| {
        if relief {
            let a = phase + tooth as f64 * step;
            polar(a + sign * half) * root
        } else {
            flank(tooth, sign, lo)
        }
    };
    let root_arc_r = if relief { root } else { base * lo.hypot(1.) };
    let t_at = |k: usize| lo + (hi - lo) * k as f64 / INVOLUTE_STEPS as f64;
    if (0..INVOLUTE_STEPS)
        .any(|k| flank(0, 1., t_at(k)).dist(flank(0, 1., t_at(k + 1))) <= springrep::tol::LINEAR)
    {
        return Err(Error::model(
            "gear shift, cone, or module leaves degenerate flanks",
        ));
    }
    if arcs {
        let sample_flank = involute_flank_arcs_inward(|t| flank(0, 1., t), lo, hi);
        let mut carriers: Vec<(V, f64)> = Vec::with_capacity(INVOLUTE_STEPS);
        for seg in &sample_flank {
            let Geom::Arc { c, r, .. } = *seg else {
                return Err(Error::model(
                    "gear shift, cone, or module leaves degenerate flank arcs",
                ));
            };
            if seg.len() <= springrep::tol::LINEAR {
                return Err(Error::model(
                    "gear shift, cone, or module leaves degenerate flank arcs",
                ));
            }
            carriers.push((c, r));
        }
        let distinct_carriers = |(c1, r1): (V, f64), (c2, r2): (V, f64)| {
            c1.dist(c2) > springrep::tol::LINEAR || (r1 - r2).abs() > springrep::tol::LINEAR
        };
        let adjacent_ok = carriers.windows(2).all(|w| distinct_carriers(w[0], w[1]))
            && distinct_carriers((V::ZERO, tip), carriers[0])
            && (relief || distinct_carriers(*carriers.last().unwrap(), (V::ZERO, root_arc_r)));
        if !adjacent_ok {
            return Err(Error::model(
                "gear shift, cone, or module leaves degenerate flank arcs",
            ));
        }
    }
    let mut edges = Vec::with_capacity(n * if relief { 12 } else { 10 });
    for i in 0..n {
        let a_tooth = phase + i as f64 * step;
        if relief {
            edges.push(Geom::Line {
                a: root_pt(i, -1.),
                b: flank(i, -1., lo),
            });
        }
        if arcs {
            // Left flank traverses outward (p0 -> p4): construct inward for exact symmetry, then reverse.
            let left_inward = involute_flank_arcs_inward(|t| flank(i, -1., t), lo, hi);
            for seg in left_inward.into_iter().rev() {
                edges.push(seg.reversed());
            }
            edges.push(Geom::Arc {
                c: V::ZERO,
                r: tip,
                a0: a_tooth - tip_angle,
                sweep: 2.0 * tip_angle,
            });
            // Right flank traverses inward (p4 -> p0).
            let right_inward = involute_flank_arcs_inward(|t| flank(i, 1., t), lo, hi);
            edges.extend(right_inward);
        } else {
            for j in 0..INVOLUTE_STEPS {
                edges.push(Geom::Line {
                    a: flank(i, -1., t_at(j)),
                    b: flank(i, -1., t_at(j + 1)),
                });
            }
            edges.push(Geom::Line {
                a: flank(i, -1., hi),
                b: flank(i, 1., hi),
            });
            for j in (0..INVOLUTE_STEPS).rev() {
                edges.push(Geom::Line {
                    a: flank(i, 1., t_at(j + 1)),
                    b: flank(i, 1., t_at(j)),
                });
            }
        }
        if relief {
            edges.push(Geom::Line {
                a: flank(i, 1., lo),
                b: root_pt(i, 1.),
            });
        }
        if arcs {
            edges.push(Geom::Arc {
                c: V::ZERO,
                r: root_arc_r,
                a0: a_tooth + root_angle,
                sweep: step - 2.0 * root_angle,
            });
        } else {
            let next = (i + 1) % n;
            edges.push(Geom::Line {
                a: root_pt(i, 1.),
                b: root_pt(next, -1.),
            });
        }
    }
    outline(edges)
}

#[cfg(test)]
mod gear_tests {
    use super::*;

    #[allow(clippy::too_many_arguments)]
    fn gear(
        n: usize,
        m: f64,
        backlash: f64,
        pressure: f64,
        phase: f64,
        shift: f64,
        cone: f64,
        arcs: bool,
    ) -> R<Region> {
        super::gear(
            LanguageVersion::V2,
            n,
            m,
            backlash,
            pressure,
            phase,
            shift,
            cone,
            Some(arcs),
        )
    }

    fn tip_chords(shape: &Region, pitch_r: f64) -> Vec<(V, V)> {
        shape.loops[0]
            .segs
            .iter()
            .filter_map(|edge| match edge.geom {
                Geom::Line { a, b }
                    if a.norm() > pitch_r
                        && b.norm() > pitch_r
                        && (a.norm() - b.norm()).abs() < 1e-9 =>
                {
                    Some((a, b))
                }
                _ => None,
            })
            .collect()
    }

    #[test]
    fn backlash_narrows_the_tip_without_changing_phase() {
        // A tooth loses the backlash distance at the pitch circle.
        // The same angular reduction applies at the outside circle.
        let tips = |gap| {
            let shape = gear(24, 1.5, gap, 20_f64.to_radians(), 0.1, 0., 0., false).unwrap();
            tip_chords(&shape, 18.)
                .into_iter()
                .map(|(a, b)| {
                    let a0 = a.y.atan2(a.x);
                    let mut sweep = b.y.atan2(b.x) - a0;
                    if sweep < 0. {
                        sweep += TAU;
                    }
                    (a0 + sweep / 2., sweep)
                })
                .collect::<Vec<_>>()
        };
        let (full, narrow) = (tips(0.), tips(0.06));
        assert_eq!((full.len(), narrow.len()), (24, 24));
        for ((a, w), (b, t)) in full.into_iter().zip(narrow) {
            assert!((a - b).abs() < 1e-12);
            assert!(((w - t) * 18. - 0.06).abs() < 1e-12);
        }
    }

    #[test]
    fn pitch_phase_and_undercut_boundary() {
        let angle = 20_f64.to_radians();
        let phase = 7_f64.to_radians();
        for n in [12, 17] {
            assert!(
                gear(n, 2., 0., angle, phase, 0., 0., false)
                    .unwrap_err()
                    .message()
                    .contains("undercut")
            );
        }
        for n in [18, 32] {
            let shape = gear(n, 2., 0., angle, phase, 0., 0., false).unwrap();
            // With module 2 the pitch radius equals the tooth count.
            // Each tip chord joins two points one module outside this circle.
            let mut tips = vec![];
            for (a, b) in tip_chords(&shape, n as f64) {
                assert!((a.norm() - (n as f64 + 2.)).abs() < 1e-12);
                assert!((b.norm() - (n as f64 + 2.)).abs() < 1e-12);
                let mid = (a + b) * 0.5;
                tips.push(mid * (1.0 / mid.norm()));
            }
            assert_eq!(tips.len(), n);
            for i in 0..n {
                let expected = polar(phase + TAU * i as f64 / n as f64);
                assert!(tips.iter().any(|v| v.dist(expected) < 1e-12));
            }
        }
    }

    #[test]
    fn polygonal_segment_count_matches_base_circle_regime() {
        // 18 teeth at 20° has root < base (radial relief lines -> 12 edges/tooth).
        let undercut_free = gear(18, 1.0, 0.0, 20_f64.to_radians(), 0.0, 0.0, 0.0, false).unwrap();
        assert_eq!(undercut_free.loops[0].segs.len(), 18 * 12);
        assert!(
            undercut_free.loops[0]
                .segs
                .iter()
                .all(|e| matches!(e.geom, Geom::Line { .. }))
        );

        // 60 teeth at 20° has root > base (no radial relief lines -> 10 edges/tooth).
        let high_teeth = gear(60, 1.0, 0.0, 20_f64.to_radians(), 0.0, 0.0, 0.0, false).unwrap();
        assert_eq!(high_teeth.loops[0].segs.len(), 60 * 10);
        assert!(
            high_teeth.loops[0]
                .segs
                .iter()
                .all(|e| matches!(e.geom, Geom::Line { .. }))
        );
    }

    #[test]
    fn iso53_profile_shift_radii_and_limits() {
        let pa = 20_f64.to_radians();
        // 12-tooth pinion with x = +0.5 avoids undercut and shifts tip/root by +0.5*m.
        let m = 2.0;
        let x = 0.5;
        let pinion = gear(12, m, 0.0, pa, 0.0, x, 0.0, false).unwrap();
        let max_r = pinion.loops[0]
            .segs
            .iter()
            .map(|s| s.geom.start().norm())
            .fold(0.0_f64, f64::max);
        let min_r = pinion.loops[0]
            .segs
            .iter()
            .map(|s| s.geom.start().norm())
            .fold(f64::INFINITY, f64::min);
        assert!((max_r - (12.0 + (1.0 + x) * m)).abs() < 1e-12);
        assert!((min_r - (12.0 - (1.25 - x) * m)).abs() < 1e-12);

        // Negative shift x = -0.5 shifts tip and root inward by 0.5*m.
        let neg = gear(30, m, 0.0, pa, 0.0, -0.5, 0.0, false).unwrap();
        let neg_max = neg.loops[0]
            .segs
            .iter()
            .map(|s| s.geom.start().norm())
            .fold(0.0_f64, f64::max);
        let neg_min = neg.loops[0]
            .segs
            .iter()
            .map(|s| s.geom.start().norm())
            .fold(f64::INFINITY, f64::min);
        assert!((neg_max - (30.0 + 0.5 * m)).abs() < 1e-12);
        assert!((neg_min - (30.0 - 1.75 * m)).abs() < 1e-12);

        // Extreme positive shift (pointed tip) and extreme negative shift (non-positive root / tip <= base) fail.
        assert!(gear(18, 1.0, 0.0, pa, 0.0, 3.0, 0.0, false).is_err());
        assert!(gear(18, 1.0, 0.0, pa, 0.0, -10.0, 0.0, false).is_err());
        assert!(gear(20, 2.0, 0.0, pa, 0.0, -2.0, 0.0, false).is_err());
        assert!(gear(20, 2.0, 0.0, pa, 0.0, f64::NAN, 0.0, false).is_err());
    }

    #[test]
    fn bevel_cone_scales_transverse_tooth_height_and_preserves_similarity() {
        let pa = 20_f64.to_radians();
        let cone = 45_f64.to_radians();
        let big = gear(24, 2.5, 0.15, pa, 0.0, 0.0, cone, false).unwrap();
        let small = gear(24, 1.5, 0.09, pa, 0.0, 0.0, cone, false).unwrap();
        // Same topology (exact vertex/edge count) and exact 0.6x uniform similarity scaling for lofting.
        assert_eq!(big.loops[0].segs.len(), small.loops[0].segs.len());
        for (sb, ss) in big.loops[0].segs.iter().zip(&small.loops[0].segs) {
            assert!(
                (sb.geom.start() * 0.6).dist(ss.geom.start()) < 1e-12,
                "expected exact 0.6x scaling"
            );
        }
        let max_r = big.loops[0]
            .segs
            .iter()
            .map(|s| s.geom.start().norm())
            .fold(0.0_f64, f64::max);
        let min_r = big.loops[0]
            .segs
            .iter()
            .map(|s| s.geom.start().norm())
            .fold(f64::INFINITY, f64::min);
        assert!((max_r - (30.0 + 2.5 * cone.cos())).abs() < 1e-12);
        assert!((min_r - (30.0 - 1.25 * 2.5 * cone.cos())).abs() < 1e-12);

        // Invalid cone angles rejected cleanly.
        assert!(gear(24, 2.0, 0.0, pa, 0.0, 0.0, -0.1, false).is_err());
        assert!(gear(24, 2.0, 0.0, pa, 0.0, 0.0, PI / 2., false).is_err());
        assert!(gear(24, 2.0, 0.0, pa, 0.0, 0.0, 100_f64.to_radians(), false).is_err());
    }

    #[test]
    fn bevel_relief_decision_is_scale_invariant_near_base_root_boundary() {
        let pa = 20_f64.to_radians();
        let cone = 45_f64.to_radians();
        let n = 30;
        let base_drop = 0.5 * (n as f64) * (1.0 - pa.cos());

        // Case 1: `base - root` straddles `tol::LINEAR` across m_big = 2.0 (3e-7) vs m_small = 0.5 (7.5e-8),
        // with dimensionless relief_ratio = 1.5e-7 <= 1e-6 -> both emit identical 10 edges/tooth and 0.25x scaling.
        let shift_below = 1.25 - (base_drop + 1.5e-7) / cone.cos();
        let big_no = gear(n, 2.0, 0.0, pa, 0.0, shift_below, cone, false).unwrap();
        let small_no = gear(n, 0.5, 0.0, pa, 0.0, shift_below, cone, false).unwrap();
        assert_eq!(big_no.loops[0].segs.len(), n * 10);
        assert_eq!(small_no.loops[0].segs.len(), n * 10);
        for (sb, ss) in big_no.loops[0].segs.iter().zip(&small_no.loops[0].segs) {
            assert!((sb.geom.start() * 0.25).dist(ss.geom.start()) < 1e-12);
        }

        // Case 2: dimensionless relief_ratio = 2e-6 > 1e-6 -> both m_big = 2.0 and m_small = 0.5
        // emit identical 12 edges/tooth and exact 0.25x scaling, while a micro-module fails cleanly.
        let shift_above = 1.25 - (base_drop + 2e-6) / cone.cos();
        let big_yes = gear(n, 2.0, 0.0, pa, 0.0, shift_above, cone, false).unwrap();
        let small_yes = gear(n, 0.5, 0.0, pa, 0.0, shift_above, cone, false).unwrap();
        assert_eq!(big_yes.loops[0].segs.len(), n * 12);
        assert_eq!(small_yes.loops[0].segs.len(), n * 12);
        for (sb, ss) in big_yes.loops[0].segs.iter().zip(&small_yes.loops[0].segs) {
            assert!((sb.geom.start() * 0.25).dist(ss.geom.start()) < 1e-12);
        }
        assert!(gear(n, 0.01, 0.0, pa, 0.0, shift_above, cone, false).is_err());
    }

    #[test]
    fn arc_fitted_shifted_pinion_matches_closed_form_g1_radii_and_continuity() {
        // Original clean-room 7-tooth shifted pinion: m = 0.8 mm, pa = 20 deg, x = +0.22, backlash = 0.03 mm.
        let n = 7usize;
        let m = 0.8_f64;
        let backlash = 0.03_f64;
        let pa = 20_f64.to_radians();
        let shift = 0.22_f64;
        let pitch = m * n as f64 / 2.0; // 2.8 mm
        let base = pitch * pa.cos();
        let tip = pitch + (1.0 + shift) * m; // 3.776 mm
        let root = pitch - (1.25 - shift) * m; // 1.976 mm
        let step = TAU / n as f64;
        let half =
            step / 4.0 - backlash / (2.0 * pitch) + shift * m * pa.tan() / pitch + pa.tan() - pa;
        let lo = ((root / base).powi(2) - 1.0).max(0.0).sqrt();
        let hi = ((tip / base).powi(2) - 1.0).sqrt();

        // Independent closed-form derivation of the 4 G1 flank arc radii from involute equations.
        let eval_inv = |t: f64| -> V {
            let ang = half - (t - t.atan());
            polar(ang) * (base * t.hypot(1.0))
        };
        let ts: [f64; 5] = std::array::from_fn(|k| lo + (hi - lo) * k as f64 / 4.0);
        let pts: [V; 5] = std::array::from_fn(|k| eval_inv(ts[k]));
        let p_mid = eval_inv(0.5 * (ts[3] + ts[4]));
        // Circumradius of triangle (p4, p_mid, p3): R = abc / (4 * area).
        let side_a = pts[4].dist(p_mid);
        let side_b = p_mid.dist(pts[3]);
        let side_c = pts[3].dist(pts[4]);
        let area2 = ((p_mid - pts[4]).cross(pts[3] - pts[4])).abs();
        let r3 = (side_a * side_b * side_c) / (2.0 * area2);
        // Solve center and propagate start tangent inward via exact chord reflection.
        let mid_ab = (pts[4] + pts[3]) * 0.5;
        let h_vec = (pts[3] - pts[4]) * 0.5;
        let w = p_mid - mid_ab;
        let h_perp = h_vec.perp();
        let c3 = mid_ab + h_perp * ((w.dot(w) - h_vec.dot(h_vec)) / (2.0 * w.dot(h_perp)));
        let ccw3 = (p_mid - pts[4]).cross(pts[3] - pts[4]) > 0.0;
        let vb3 = pts[3] - c3;
        let mut t_vec = if ccw3 {
            vb3.perp() * (1.0 / vb3.norm())
        } else {
            -vb3.perp() * (1.0 / vb3.norm())
        };
        let mut expected_inward = [r3, 0.0, 0.0, 0.0];
        for (slot, j) in [2usize, 1, 0].into_iter().enumerate() {
            let d = pts[j] - pts[j + 1];
            let n_vec = t_vec.perp();
            let s = d.dot(d) / (2.0 * d.dot(n_vec));
            expected_inward[slot + 1] = s.abs();
            let c_j = pts[j + 1] + n_vec * s;
            let vb = pts[j] - c_j;
            t_vec = if s > 0.0 {
                vb.perp() * (1.0 / vb.norm())
            } else {
                -vb.perp() * (1.0 / vb.norm())
            };
        }
        // Order inner-to-outer: [r0, r1, r2, r3].
        let expected_radii = [
            expected_inward[3],
            expected_inward[2],
            expected_inward[1],
            expected_inward[0],
        ];
        assert!(expected_radii.windows(2).all(|w| w[0] < w[1]));

        let shape = gear(n, m, backlash, pa, 0.0, shift, 0.0, true).unwrap();
        let segs = &shape.loops[0].segs;
        // 7 teeth * (2 radial relief lines + 8 flank arcs + 1 tip arc + 1 root arc) = 84 edges.
        assert_eq!(segs.len(), n * 12);

        let mut tip_arcs = 0usize;
        let mut root_arcs = 0usize;
        let mut relief_lines = 0usize;
        let mut flank_count = 0usize;
        for s in segs {
            match s.geom {
                Geom::Line { .. } => relief_lines += 1,
                Geom::Arc { c, r, sweep, .. } => {
                    assert!(sweep.abs() > 1e-9);
                    if c.norm() < 1e-12 {
                        if (r - tip).abs() < 1e-9 {
                            tip_arcs += 1;
                            assert!(sweep > 0.0, "tip arc must sweep CCW");
                        } else if (r - root).abs() < 1e-9 {
                            root_arcs += 1;
                            assert!(sweep > 0.0, "root arc must sweep CCW");
                        } else {
                            panic!("unexpected origin-centered arc radius {r}");
                        }
                    } else {
                        flank_count += 1;
                    }
                }
            }
        }
        assert_eq!(tip_arcs, n);
        assert_eq!(root_arcs, n);
        assert_eq!(relief_lines, n * 2);
        assert_eq!(flank_count, n * 8);

        // Tooth 0 layout: [relief_l, left_0..=left_3, tip, right_3..=right_0, relief_r, root]
        let tooth0 = &segs[0..12];
        for k in 0..4 {
            let Geom::Arc { r: rl, .. } = tooth0[1 + k].geom else {
                panic!("expected left flank arc at {k}");
            };
            let Geom::Arc { r: rr, .. } = tooth0[9 - k].geom else {
                panic!("expected right flank arc at {k}");
            };
            assert!(
                (rl - expected_radii[k]).abs() < 1e-11,
                "left flank arc {k}: got {rl:.12}, expected {:.12}",
                expected_radii[k]
            );
            assert!(
                (rr - expected_radii[k]).abs() < 1e-11,
                "right flank arc {k}: got {rr:.12}, expected {:.12}",
                expected_radii[k]
            );
            assert!(
                (rl - rr).abs() < 1e-12,
                "left/right flank symmetry mismatch"
            );
        }

        // Check exact G1 tangency (< 1e-12 rad) across all 3 interior flank joints on every tooth.
        for tooth in 0..n {
            let base_idx = tooth * 12;
            for k in 0..3 {
                let t_end = segs[base_idx + 1 + k].geom.tangent(1.0);
                let t_start = segs[base_idx + 2 + k].geom.tangent(0.0);
                let ang_err = t_end.cross(t_start).atan2(t_end.dot(t_start)).abs();
                assert!(
                    ang_err < 1e-12,
                    "tooth {tooth} left flank joint {k} G1 error {ang_err}"
                );
                let r_end = segs[base_idx + 6 + k].geom.tangent(1.0);
                let r_start = segs[base_idx + 7 + k].geom.tangent(0.0);
                let r_err = r_end.cross(r_start).atan2(r_end.dot(r_start)).abs();
                assert!(
                    r_err < 1e-12,
                    "tooth {tooth} right flank joint {k} G1 error {r_err}"
                );
            }
        }
    }

    #[test]
    fn arc_fitted_degenerate_flanks_and_huge_radius_fallback() {
        let pa = 20_f64.to_radians();
        // Near-base tip (1e-7 < tip - base <= 1.6e-6, e.g. shift = -1.603073 -> tip = 9.396927 vs base = 9.3969262)
        // would make inner sub-chord <= tol::LINEAR: must fail cleanly with a degenerate-flank error
        // rather than a bogus self-intersection.
        let err_sub = gear(20, 1.0, 0.01, pa, 0.0, -1.603073, 0.0, true)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            err_sub.contains("degenerate flank"),
            "expected degenerate flank error, got: {err_sub}"
        );

        // Ultra-flat bevel cone (89.99999 deg) would collapse flank carriers under Region::merged():
        // must fail cleanly with a degenerate-flank error.
        let err_cone = gear(20, 1.0, 0.01, pa, 0.0, 0.0, 89.99999_f64.to_radians(), true)
            .unwrap_err()
            .message()
            .to_owned();
        assert!(
            err_cone.contains("degenerate flank"),
            "expected degenerate flank error, got: {err_cone}"
        );

        // Huge-radius nearly straight arc (r ~ 5e7 > 1e7 cap) falls back cleanly to exact chord line.
        let a = V::new(0.0, 0.0);
        let b = V::new(10.0, 0.0);
        let mid = V::new(5.0, 2.5e-7); // sagitta s = 2.5e-7 over chord 10 => R = 10^2 / (8*s) = 5e7
        let (g_cc, _) = circumcircle_arc(a, mid, b);
        assert!(matches!(g_cc, Geom::Line { .. }));
        assert_eq!(g_cc.start(), a);
        assert_eq!(g_cc.end(), b);

        let raw_tan = V::new(1.0, 1e-7);
        let tiny_tan = raw_tan * (1.0 / raw_tan.norm()); // R = 10 / (2 * 1e-7) = 5e7
        let (g_ta, _) = tangent_arc(a, b, tiny_tan);
        assert!(matches!(g_ta, Geom::Line { .. }));
        assert_eq!(g_ta.start(), a);
        assert_eq!(g_ta.end(), b);
    }

    #[test]
    fn arc_fitted_low_tooth_and_high_tooth_regimes() {
        let pa = 20_f64.to_radians();
        for n in [5, 7, 11, 13] {
            let pinion = gear(n, 0.75, 0.03, pa, 0.0, 0.0, 0.0, true).unwrap();
            assert_eq!(pinion.loops[0].segs.len(), n * 12);
        }
        // High tooth count (root > base): 0 straight relief lines, 100% circular arcs.
        let high = gear(60, 1.0, 0.01, pa, 0.0, 0.0, 0.0, true).unwrap();
        assert_eq!(high.loops[0].segs.len(), 60 * 10);
        assert!(
            high.loops[0]
                .segs
                .iter()
                .all(|s| matches!(s.geom, Geom::Arc { .. }))
        );
    }

    #[test]
    fn arc_fitted_bevel_cone_preserves_exact_similarity_scaling() {
        let pa = 20_f64.to_radians();
        let cone = 45_f64.to_radians();
        let big = gear(18, 2.5, 0.15, pa, 0.0, 0.0, cone, true).unwrap();
        let small = gear(18, 1.5, 0.09, pa, 0.0, 0.0, cone, true).unwrap();
        assert_eq!(big.loops[0].segs.len(), small.loops[0].segs.len());
        for (sb, ss) in big.loops[0].segs.iter().zip(&small.loops[0].segs) {
            match (&sb.geom, &ss.geom) {
                (Geom::Line { a: ab, b: bb }, Geom::Line { a: as_, b: bs }) => {
                    assert!(((*ab) * 0.6).dist(*as_) < 1e-12);
                    assert!(((*bb) * 0.6).dist(*bs) < 1e-12);
                }
                (
                    Geom::Arc {
                        c: cb,
                        r: rb,
                        a0: a0b,
                        sweep: swb,
                    },
                    Geom::Arc {
                        c: cs,
                        r: rs,
                        a0: a0s,
                        sweep: sws,
                    },
                ) => {
                    assert!(((*cb) * 0.6).dist(*cs) < 1e-10);
                    assert!((rb * 0.6 - rs).abs() < 1e-10);
                    assert!((a0b - a0s).abs() < 1e-10);
                    assert!((swb - sws).abs() < 1e-10);
                    for t in [0.0, 0.5, 1.0] {
                        assert!((sb.geom.at(t) * 0.6).dist(ss.geom.at(t)) < 1e-12);
                    }
                }
                _ => panic!("mismatched segment types across bevel scale"),
            }
        }
    }
}
