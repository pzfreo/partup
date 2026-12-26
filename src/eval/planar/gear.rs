//! Conceptual full-depth external spur gear profile generator.
use super::*;

// Conceptual full-depth external spur gear. Circular lands and roots,
// chordal involute flanks and radial relief below the base circle.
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
    let mut edges = vec![];
    for i in 0..n {
        let a = phase + i as f64 * step;
        let flank = |sign: f64, t: f64| polar(a + sign * angle(t)) * (base * t.hypot(1.));
        if root < base {
            edges.push(Geom::Line {
                a: polar(a - half) * root,
                b: flank(-1., lo),
            });
        }
        for j in 0..12 {
            let t = |k: usize| lo + (hi - lo) * k as f64 / 12.;
            edges.push(Geom::Line {
                a: flank(-1., t(j)),
                b: flank(-1., t(j + 1)),
            });
        }
        edges.push(Geom::Arc {
            c: V::ZERO,
            r: tip,
            a0: a - angle(hi),
            sweep: 2. * angle(hi),
        });
        for j in (0..12).rev() {
            let t = |k: usize| lo + (hi - lo) * k as f64 / 12.;
            edges.push(Geom::Line {
                a: flank(1., t(j + 1)),
                b: flank(1., t(j)),
            });
        }
        if root < base {
            edges.push(Geom::Line {
                a: flank(1., lo),
                b: polar(a + half) * root,
            });
        }
        edges.push(Geom::Arc {
            c: V::ZERO,
            r: root,
            a0: a + angle(lo),
            sweep: step - 2. * angle(lo),
        });
    }
    outline(edges)
}

#[cfg(test)]
mod gear_tests {
    use super::*;

    #[test]
    fn backlash_narrows_the_tip_without_changing_phase() {
        // A tooth loses the backlash distance at the pitch circle.
        // The same angular reduction applies at the outside circle.
        let tips = |gap| {
            let shape = gear(24, 1.5, gap, 20_f64.to_radians(), 0.1).unwrap();
            shape.loops[0]
                .segs
                .iter()
                .filter_map(|edge| match edge.geom {
                    Geom::Arc { r, a0, sweep, .. } if r > 18. => Some((a0 + sweep / 2., sweep)),
                    _ => None,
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
            // Each tip land is one module outside this circle.
            let mut tips = vec![];
            for edge in &shape.loops[0].segs {
                if let Geom::Arc { r, a0, sweep, .. } = edge.geom
                    && r > n as f64
                {
                    assert_eq!(r - 2., n as f64);
                    tips.push(polar(a0 + sweep / 2.));
                }
            }
            assert_eq!(tips.len(), n);
            for i in 0..n {
                let expected = polar(phase + TAU * i as f64 / n as f64);
                assert!(tips.iter().any(|v| v.dist(expected) < 1e-12));
            }
        }
    }
}
