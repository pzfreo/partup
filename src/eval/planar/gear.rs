//! Conceptual full-depth external spur and transverse bevel gear profile generator.
use super::*;
use crate::LanguageVersion;

// Conceptual full-depth external spur / bevel gear section. Polygonal tooth
// outline with 4-segment chordal involute flanks, straight tip and root chords,
// and radial relief below the base circle when `root < base`.
// Supports ISO 53 profile shift (`shift`, dimensionless coefficient x with radial
// shift x*m) and Tredgold back-cone transverse bevel projection (`cone`, pitch-cone
// half-angle in [0, pi/2)).
const INVOLUTE_STEPS: usize = 4;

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
    // Full-depth rack undercut limit on Tredgold's virtual spur gear (z_v = n / cos(cone)),
    // accounting for positive ISO 53 profile shift x: z_v * sin^2(alpha) >= 2 * (1 - x).
    // At cone = 0, shift = 0, pressure = 20 deg, the minimum remains 18.
    let virtual_teeth = if cone == 0. {
        n as f64
    } else {
        n as f64 / cos_cone
    };
    let undercut_rhs = if shift > 0. {
        2. * (1. - shift).max(0.)
    } else {
        2.
    };
    // Partdown 3 publisher spur polygons extend below the manufacturing rack
    // undercut limit. Their finite tip and root-gap geometry is checked below.
    // Keep the existing Partdown 2 and inferred bevel constraints.
    let enforce_rack_limit = version == LanguageVersion::V2 || cone != 0.;
    if !(3..=128).contains(&n)
        || (enforce_rack_limit && virtual_teeth * pressure.sin().powi(2) < undercut_rhs)
        || backlash < 0.
    {
        let message = if enforce_rack_limit {
            "expected teeth above the rack undercut limit, at most 128, and nonnegative backlash"
        } else {
            "expected 3 to 128 teeth and nonnegative backlash"
        };
        return Err(Error::model(message));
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
    let angle = |t: f64| {
        if cone == 0. {
            half - (t - t.atan())
        } else {
            half - (t - t.atan()) / cos_cone
        }
    };
    let tip_angle = angle(hi);
    let root_angle = angle(lo);
    if !tip_angle.is_finite()
        || !root_angle.is_finite()
        || tip_angle <= 0.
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
        polar(a + sign * angle(t)) * (base * t.hypot(1.))
    };
    let root_pt = |tooth: usize, sign: f64| {
        if relief {
            let a = phase + tooth as f64 * step;
            polar(a + sign * half) * root
        } else {
            flank(tooth, sign, lo)
        }
    };
    let t_at = |k: usize| lo + (hi - lo) * k as f64 / INVOLUTE_STEPS as f64;
    let mut edges = Vec::with_capacity(n * if relief { 12 } else { 10 });
    for i in 0..n {
        if relief {
            edges.push(Geom::Line {
                a: root_pt(i, -1.),
                b: flank(i, -1., lo),
            });
        }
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
        if relief {
            edges.push(Geom::Line {
                a: flank(i, 1., lo),
                b: root_pt(i, 1.),
            });
        }
        let next = (i + 1) % n;
        edges.push(Geom::Line {
            a: root_pt(i, 1.),
            b: root_pt(next, -1.),
        });
    }
    outline(edges)
}

#[cfg(test)]
mod gear_tests {
    use super::*;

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
            let shape = gear(
                LanguageVersion::V2,
                24,
                1.5,
                gap,
                20_f64.to_radians(),
                0.1,
                0.,
                0.,
            )
            .unwrap();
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
                gear(LanguageVersion::V2, n, 2., 0., angle, phase, 0., 0.)
                    .unwrap_err()
                    .message()
                    .contains("undercut")
            );
        }
        for n in [18, 32] {
            let shape = gear(LanguageVersion::V2, n, 2., 0., angle, phase, 0., 0.).unwrap();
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
        let undercut_free = gear(
            LanguageVersion::V2,
            18,
            1.0,
            0.0,
            20_f64.to_radians(),
            0.0,
            0.0,
            0.0,
        )
        .unwrap();
        assert_eq!(undercut_free.loops[0].segs.len(), 18 * 12);
        assert!(
            undercut_free.loops[0]
                .segs
                .iter()
                .all(|e| matches!(e.geom, Geom::Line { .. }))
        );

        // 60 teeth at 20° has root > base (no radial relief lines -> 10 edges/tooth).
        let high_teeth = gear(
            LanguageVersion::V2,
            60,
            1.0,
            0.0,
            20_f64.to_radians(),
            0.0,
            0.0,
            0.0,
        )
        .unwrap();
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
        let pinion = gear(LanguageVersion::V2, 12, m, 0.0, pa, 0.0, x, 0.0).unwrap();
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
        let neg = gear(LanguageVersion::V2, 30, m, 0.0, pa, 0.0, -0.5, 0.0).unwrap();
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
        assert!(gear(LanguageVersion::V2, 18, 1.0, 0.0, pa, 0.0, 3.0, 0.0).is_err());
        assert!(gear(LanguageVersion::V2, 18, 1.0, 0.0, pa, 0.0, -10.0, 0.0).is_err());
        assert!(gear(LanguageVersion::V2, 20, 2.0, 0.0, pa, 0.0, -2.0, 0.0).is_err());
        assert!(gear(LanguageVersion::V2, 20, 2.0, 0.0, pa, 0.0, f64::NAN, 0.0).is_err());
    }

    #[test]
    fn bevel_cone_scales_transverse_tooth_height_and_preserves_similarity() {
        let pa = 20_f64.to_radians();
        let cone = 45_f64.to_radians();
        let big = gear(LanguageVersion::V2, 24, 2.5, 0.15, pa, 0.0, 0.0, cone).unwrap();
        let small = gear(LanguageVersion::V2, 24, 1.5, 0.09, pa, 0.0, 0.0, cone).unwrap();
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
        assert!(gear(LanguageVersion::V2, 24, 2.0, 0.0, pa, 0.0, 0.0, -0.1).is_err());
        assert!(gear(LanguageVersion::V2, 24, 2.0, 0.0, pa, 0.0, 0.0, PI / 2.).is_err());
        assert!(
            gear(
                LanguageVersion::V2,
                24,
                2.0,
                0.0,
                pa,
                0.0,
                0.0,
                100_f64.to_radians()
            )
            .is_err()
        );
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
        let big_no = gear(LanguageVersion::V2, n, 2.0, 0.0, pa, 0.0, shift_below, cone).unwrap();
        let small_no = gear(LanguageVersion::V2, n, 0.5, 0.0, pa, 0.0, shift_below, cone).unwrap();
        assert_eq!(big_no.loops[0].segs.len(), n * 10);
        assert_eq!(small_no.loops[0].segs.len(), n * 10);
        for (sb, ss) in big_no.loops[0].segs.iter().zip(&small_no.loops[0].segs) {
            assert!((sb.geom.start() * 0.25).dist(ss.geom.start()) < 1e-12);
        }

        // Case 2: dimensionless relief_ratio = 2e-6 > 1e-6 -> both m_big = 2.0 and m_small = 0.5
        // emit identical 12 edges/tooth and exact 0.25x scaling, while a micro-module fails cleanly.
        let shift_above = 1.25 - (base_drop + 2e-6) / cone.cos();
        let big_yes = gear(LanguageVersion::V2, n, 2.0, 0.0, pa, 0.0, shift_above, cone).unwrap();
        let small_yes = gear(LanguageVersion::V2, n, 0.5, 0.0, pa, 0.0, shift_above, cone).unwrap();
        assert_eq!(big_yes.loops[0].segs.len(), n * 12);
        assert_eq!(small_yes.loops[0].segs.len(), n * 12);
        for (sb, ss) in big_yes.loops[0].segs.iter().zip(&small_yes.loops[0].segs) {
            assert!((sb.geom.start() * 0.25).dist(ss.geom.start()) < 1e-12);
        }
        assert!(
            gear(
                LanguageVersion::V2,
                n,
                0.01,
                0.0,
                pa,
                0.0,
                shift_above,
                cone
            )
            .is_err()
        );
    }
}
