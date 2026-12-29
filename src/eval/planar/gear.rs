//! Conceptual full-depth external spur gear profile generator.
use super::*;

// Conceptual full-depth external spur gear. Polygonal tooth outline with
// 4-segment chordal involute flanks, straight tip and root chords, and
// radial relief below the base circle when `root < base`.
const INVOLUTE_STEPS: usize = 4;

pub(super) fn gear(n: usize, m: f64, backlash: f64, pressure: f64, phase: f64) -> R<Region> {
    // Full-depth rack undercut limit. At 20 degrees the minimum remains 18.
    if !(3..=128).contains(&n) || n as f64 * pressure.sin().powi(2) < 2. || backlash < 0. {
        return Err(Error::model(
            "expected teeth above the rack undercut limit, at most 128, and nonnegative backlash",
        ));
    }
    if !(0. ..PI / 2.).contains(&pressure) || pressure == 0. {
        return Err(Error::model("invalid pressure angle"));
    }
    let pitch = m * n as f64 / 2.;
    let base = pitch * pressure.cos();
    let tip = pitch + m;
    let root = pitch - 1.25 * m;
    let step = TAU / n as f64;
    let half = step / 4. - backlash / (2. * pitch) + pressure.tan() - pressure;
    let param = |r: f64| ((r / base).powi(2) - 1.).max(0.).sqrt();
    let lo = param(root);
    let hi = param(tip);
    let angle = |t: f64| half - (t - t.atan());
    if angle(hi) <= 0. || angle(lo) >= step / 2. {
        return Err(Error::model("gear backlash leaves invalid teeth"));
    }
    let relief = base - root > springrep::tol::LINEAR;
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
            let shape = gear(24, 1.5, gap, 20_f64.to_radians(), 0.1).unwrap();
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
                gear(n, 2., 0., angle, phase)
                    .unwrap_err()
                    .message()
                    .contains("undercut")
            );
        }
        for n in [18, 32] {
            let shape = gear(n, 2., 0., angle, phase).unwrap();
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
        let undercut_free = gear(18, 1.0, 0.0, 20_f64.to_radians(), 0.0).unwrap();
        assert_eq!(undercut_free.loops[0].segs.len(), 18 * 12);
        assert!(
            undercut_free.loops[0]
                .segs
                .iter()
                .all(|e| matches!(e.geom, Geom::Line { .. }))
        );

        // 60 teeth at 20° has root > base (no radial relief lines -> 10 edges/tooth).
        let high_teeth = gear(60, 1.0, 0.0, 20_f64.to_radians(), 0.0).unwrap();
        assert_eq!(high_teeth.loops[0].segs.len(), 60 * 10);
        assert!(
            high_teeth.loops[0]
                .segs
                .iter()
                .all(|e| matches!(e.geom, Geom::Line { .. }))
        );
    }
}
