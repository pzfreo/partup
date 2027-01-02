mod common;
use partup::{compile, parse};

fn lettering(
    version: u8,
    plane: &str,
    text: &str,
    font: &str,
    align: &str,
) -> partup::Result<partup::Compiled> {
    let src = format!(
        "partdown {version} part \"Letter silhouette\" {{ sketch s on {plane} {{ p=text(\"{text}\",height:10,font:{font},at:[-7,3],align:{align}) }} body=extrude(s,2) }}"
    );
    compile(&parse(&src)?, &Default::default())
}

#[test]
fn overlapping_individually_valid_serif_glyphs_union_their_fill() {
    // Independent exact x-strip polygon integration of the bundled
    // open font. Each A has filled area1264295/2, overlap3392.
    // The union has integer area1260903, two holes, cap1493,
    // advance2958 and centered ink bounds [-1491,0,1499,1493].
    let scale = 10. / 1493.;
    let volume = 1260903. * scale * scale * 2.;
    for version in [2, 3] {
        for (align, shift) in [
            ("center", 0.),
            ("left", 1479. * scale),
            ("right", -1479. * scale),
        ] {
            let m = lettering(version, "xy", "AA", "serif", align).unwrap();
            let bounds = m.model().measurements();
            common::assert_close(bounds.bbox_min[0], -7. + shift - 1491. * scale, 1e-8);
            common::assert_close(bounds.bbox_max[0], -7. + shift + 1499. * scale, 1e-8);
            common::assert_close(bounds.bbox_min[1], 3., 1e-8);
            common::assert_close(bounds.bbox_max[1], 13., 1e-8);
            let b = common::verify_step_volume(m.model(), volume, 1e-6);
            assert_eq!(b.solid_ids().count(), 1);
            assert_eq!(bounds.solids, 1);
            assert_eq!(m.topology().genus, 2);
        }
    }
}

#[test]
fn overlap_with_existing_hole_survives_nonxy_anchor() {
    // Serif RX exact filled areas103090327/128 and699141, overlap3922,
    // union192078359/128. One hole remains, cap1493, advance3000,
    // centered ink bounds [-1387,0,1490,1493].
    let scale = 10. / 1493.;
    let volume = (192078359. / 128.) * scale * scale * 2.;
    let m = lettering(3, "yz(4)", "RX", "serif", "right").unwrap();
    let q = m.model().measurements();
    common::assert_close(q.bbox_min[0], 4., 1e-8);
    common::assert_close(q.bbox_max[0], 6., 1e-8);
    common::assert_close(q.bbox_min[1], -7. - (1500. + 1387.) * scale, 1e-8);
    common::assert_close(q.bbox_max[1], -7. + (1490. - 1500.) * scale, 1e-8);
    common::assert_close(q.bbox_min[2], 3., 1e-8);
    common::assert_close(q.bbox_max[2], 13., 1e-8);
    let b = common::verify_step_volume(m.model(), volume, 1e-6);
    assert_eq!(b.solid_ids().count(), 1);
    assert_eq!(m.topology().genus, 1);
}

#[test]
fn separated_glyphs_retain_original_holes_and_overshoot() {
    // Bold OO disjoint, exact total filled area171375549/64,
    // cap1493 and ink bounds [-1639,-29,1638,1520].
    let scale = 10. / 1493.;
    let volume = (171375549. / 64.) * scale * scale * 2.;
    let m = lettering(2, "xy", "OO", "bold", "center").unwrap();
    let q = m.model().measurements();
    common::assert_close(q.bbox_min[0], -7. - 1639. * scale, 1e-8);
    common::assert_close(q.bbox_max[0], -7. + 1638. * scale, 1e-8);
    common::assert_close(q.bbox_min[1], 3. - 29. * scale, 1e-8);
    common::assert_close(q.bbox_max[1], 3. + 1520. * scale, 1e-8);
    let b = common::verify_step_volume(m.model(), volume, 1e-6);
    assert_eq!(b.solid_ids().count(), 2);
    assert_eq!(m.topology().genus, 2);
}

#[test]
fn unestablished_or_missing_glyphs_keep_their_diagnostics() {
    for (text, font) in [("AA", "mono"), ("中", "serif"), ("   ", "bold")] {
        assert!(lettering(3, "xy", text, font, "center").is_err());
    }
}
