mod common;
use partup::{evaluate, parse};
use std::f64::consts::PI;

fn model(version: u8, body: &str) -> partup::Result<partup::Model> {
    evaluate(
        &parse(&format!(
            "partdown {version} part \"Two tabs\" {{ {body} }}"
        ))?,
        &Default::default(),
    )
}

const BASE: &str = "sketch floor on xy { p=rect(30,16) } base=extrude(floor,2)";
const TABS: &str = "sketch pads on xy(2) { p=rect(7,8,center:[-9,0])+rect(7,8,center:[9,0]) } tabs=extrude(pads,3)";

#[test]
fn named_witness_accepts_all_surviving_fragments_of_same_cap() {
    // Floor 30×16×2 and two 7×8×3 raised rectangles share stock.
    // The two cylindrical cuts have radius 1, depth 2, so V=1296−4π.
    for version in [2, 3] {
        for role in ["top", "end"] {
            let src = format!(
                "{BASE} {TABS} holes=hole(tabs.{role}.near([9,0,5]),at:[[-9,0],[9,0]],d:2,depth:2)"
            );
            let m = model(version, &src).unwrap();
            let b = common::verify_step_volume(&m, 1296. - 4. * PI, 1e-7);
            assert_eq!(b.solid_ids().count(), 1);
        }
        let down = "sketch pads on xy(5) { p=rect(7,8,center:[-9,0])+rect(7,8,center:[9,0]) } tabs=extrude(pads,3,down:true)";
        let src = format!(
            "{BASE} {down} holes=hole(tabs.start.near([9,0,5]),at:[[-9,0],[9,0]],d:2,depth:2)"
        );
        let m = model(version, &src).unwrap();
        common::verify_step_volume(&m, 1296. - 4. * PI, 1e-7);
    }
}

#[test]
fn named_directional_side_can_have_separate_coplanar_fragments() {
    // A joining top plate Z6..8 and two 7×3 XZ rectangles swept
    // 8 along Y. Their Z3 faces are historical directional sides,
    // not the sweep's start/end caps. Both upward blind drills cut
    // radius1 by depth2 into the same generating feature.
    let src = "sketch stock on xy(6) { p=rect(30,16) } base=extrude(stock,2) sketch pads on xz(-4) { p=rect(7,3,center:[-9,4.5])+rect(7,3,center:[9,4.5]) } tabs=extrude(pads,8) holes=hole(tabs.bottom.near([9,0,3]),at:[[-9,0,3],[9,0,3]],d:2,depth:2)";
    let m = model(3, src).unwrap();
    let b = common::verify_step_volume(&m, 1296. - 4. * PI, 1e-7);
    assert_eq!(b.solid_ids().count(), 1);
}

#[test]
fn unrelated_or_absent_cap_fragments_remain_invalid() {
    let separate = "sketch s on xy(2) { p=rect(7,8,center:[9,0]) } tabs=extrude(s,3) sketch t on xy(2) { p=rect(7,8,center:[-9,0]) } unrelated=extrude(t,3)";
    let offset = "sketch s on xy(2) { p=rect(7,8,center:[9,0]) } tabs=extrude(s,3) sketch t on xy(2) { p=rect(7,8,center:[-9,0]) } unrelated=extrude(t,4)";
    for version in [2, 3] {
        for (geometry, witness, points) in [
            (separate, "[9,0,5]", "[[-9,0],[9,0]]"),
            (offset, "[9,0,5]", "[[-9,0],[9,0]]"),
            (TABS, "[9,0,5]", "[[0,0],[9,0]]"),
            (TABS, "[9,0,5]", "[[-5.5,0],[9,0]]"),
            (TABS, "[5.5,0,5]", "[[-9,0],[9,0]]"),
        ] {
            let src = format!(
                "{BASE} {geometry} holes=hole(tabs.top.near({witness}),at:{points},d:2,depth:2)"
            );
            let err = model(version, &src).unwrap_err();
            assert!(err.location().byte.is_some());
        }
    }
}

#[test]
fn historical_faces_distinguish_occlusion_and_subtractive_fragmentation() {
    // A connected floor plus an added central ridge can occlude one
    // original cap. This same-original-face expansion is not supported
    // by the remaining independently permitted evidence.
    let stock = "sketch s on xy { p=rect(28,18) } base=extrude(s,4)";
    let cover = "sketch c on xy(4) { p=rect(6,18) } ridge=extrude(c,3)";
    let holes = "holes=hole(base.top.near([-9,0,4]),at:[[-9,0],[9,0]],d:2,depth:2)";
    assert!(model(3, &format!("{stock} {cover} {holes}")).is_err());
    // A subtractive channel on the same originally continuous face
    // creates new separated trims, whose crossing was never evidenced.
    let groove = "sketch c on base.top { p=rect(6,20) } channel=cut(c,depth:1)";
    let err = model(3, &format!("{stock} {groove} {holes}")).unwrap_err();
    assert!(err.location().byte.is_some());
    // Distinct original tab faces remain distinct even if one is
    // subsequently trimmed by a finite cut remote from both bores.
    let trim = "sketch s on xy(5) { p=rect(1,1,center:[9,2.5]) } notch=cut(s,depth:1)";
    let bores = "holes=hole(tabs.top.near([9,0,5]),at:[[-9,0],[9,0]],d:2,depth:2)";
    let m = model(3, &format!("{BASE} {TABS} {trim} {bores}")).unwrap();
    common::verify_step_volume(&m, 1295. - 4. * PI, 1e-7);
}

#[test]
fn distinct_surviving_fragments_require_injective_original_face_membership() {
    // Two original tabs. A remote groove splits only the right tab's
    // top into two surviving faces. Pairing each right fragment solely
    // against the left witness incorrectly accepts both, despite their
    // sharing the same original raw face. All witnessed fragment choices
    // and input ordering must yield the same diagnostic.
    let cut = "sketch slot on xy(5) { p=rect(8,1,center:[9,0]) } channel=cut(slot,depth:1)";
    for version in [2, 3] {
        for witness in ["[-9,0,5]", "[9,2.5,5]", "[9,-2.5,5]"] {
            for order in ["[[-9,0],[9,2.5],[9,-2.5]]", "[[9,-2.5],[9,2.5],[-9,0]]"] {
                let src = format!(
                    "{BASE} {TABS} {cut} holes=hole(tabs.top.near({witness}),at:{order},d:1,depth:2)"
                );
                let err = model(version, &src).unwrap_err();
                assert!(err.location().byte.is_some());
            }
        }
        // Multiple drills in the same surviving final fragment are
        // allowed, provided the distinct final fragments have distinct
        // original faces. Three R.5 by depth2 bores remove1.5π.
        let src = format!(
            "{BASE} {TABS} holes=hole(tabs.top.near([-9,0,5]),at:[[-9,0],[9,2.5],[9,-2.5]],d:1,depth:2)"
        );
        let m = model(version, &src).unwrap();
        common::verify_step_volume(&m, 1296. - 1.5 * PI, 1e-7);
    }
}
