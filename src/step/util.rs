//! Shared B-rep construction, orientation, validation, and face-naming helpers
//! used across `src/step/` submodules.

use super::StepResult;
use springrep::{
    geom::{Plane, Surface},
    math::Vec3,
    sew::{self, Piece, Span},
    tol::LINEAR,
    topo::{Brep, Face, FaceName},
};
use std::collections::{BTreeMap, BTreeSet};

/// Outward unit normal of a planar `face` whose supporting surface is `plane`.
pub(super) fn plane_normal(face: &Face, plane: &Plane) -> Vec3 {
    if face.reversed {
        -plane.frame.z
    } else {
        plane.frame.z
    }
}

/// Outward unit normal of `face` when its supporting surface is a [`Surface::Plane`].
pub(super) fn outward_plane_normal(face: &Face) -> Option<Vec3> {
    match &face.surface {
        Surface::Plane(p) => Some(plane_normal(face, p)),
        _ => None,
    }
}

/// Reverse the orientation of a boundary [`Span`] without altering its carrier curve.
pub(super) fn reverse_span(span: &Span) -> Span {
    Span::new(span.curve.clone(), span.t1, span.t0)
}

/// Returns `true` when `body` consists of a single closed solid that passes `springrep::check`.
pub(super) fn is_valid_single_solid(body: &Brep) -> bool {
    body.solid_ids().count() == 1 && springrep::check::check(body).is_empty()
}

/// Sew `pieces` into a single validated solid, returning `err_msg` if topology checks fail.
pub(super) fn sew_valid_solid(pieces: &[Piece], name: &str, err_msg: &str) -> StepResult<Brep> {
    let out = sew::sew(pieces, LINEAR, name)?;
    if !is_valid_single_solid(&out) {
        return Err(err_msg.into());
    }
    Ok(out)
}

/// Restore preserved face names from a temporary piece-label map, keeping newly
/// minted face names intact when a label is not in `labels`.
pub(super) fn restore_face_names(out: &mut Brep, labels: &BTreeMap<String, BTreeSet<FaceName>>) {
    out.rename_faces(|f| {
        labels
            .get(&f.face)
            .cloned()
            .unwrap_or_else(|| BTreeSet::from([f.clone()]))
    });
}
