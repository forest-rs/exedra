// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::uv_mapping::UvSet;
use crate::{ChangeSink, CornerId, EditSession};

/// Refusal from a sorted batch of corner attributes. All input checks precede mutation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CornerBatchError {
    /// Corner slots must be strictly ascending and unique.
    UnsortedOrDuplicate,
    /// A corner handle is stale or missing.
    CornerNotLive {
        /// Rejected corner.
        corner: CornerId,
    },
    /// The channel name has incompatible storage or value type.
    IncompatibleLayer,
}
impl core::fmt::Display for CornerBatchError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::UnsortedOrDuplicate => {
                f.write_str("batch corner slots must be sorted and unique")
            }
            Self::CornerNotLive { corner } => write!(f, "batch corner is not live: {corner:?}"),
            Self::IncompatibleLayer => {
                f.write_str("corner channel has incompatible storage or value type")
            }
        }
    }
}
impl core::error::Error for CornerBatchError {}

/// Writes a batch ordered by strictly increasing corner slot index.
///
/// Validates every handle and the target layer before mutation. Sparse values
/// merge in linear time with one capacity growth at most; dense secondary UVs
/// write directly. Unmentioned values survive, and every supplied corner is
/// marked dirty. Values are stored verbatim, like `set_corner_uv`.
/// A newly created secondary channel declares interpolating propagation;
/// existing channel rules are preserved. Empty batches create no layer.
pub fn set_corner_uvs<S: ChangeSink>(
    session: &mut EditSession<'_, S>,
    set: UvSet,
    values: &[(CornerId, [f32; 2])],
) -> Result<(), CornerBatchError> {
    validate_corners(session, values)?;
    let attrs = session.mesh().attrs();
    if attrs
        .layer_kind(set.key().domain(), set.key().name())
        .is_some()
        && attrs.sparse(set.key()).is_none()
        && (set == UvSet::Primary || attrs.dense(set.key()).is_none())
    {
        return Err(CornerBatchError::IncompatibleLayer);
    }
    let propagation =
        (set == UvSet::Secondary).then_some(crate::attributes::Propagation::Interpolate);
    session.set_corner_values_impl(set.key(), values, propagation);
    Ok(())
}

/// Reserve space for additional authored corner normals before streaming
/// them with [`super::set_corner_normal_override()`]. Ascending corner
/// slots append to an empty layer without moving existing entries.
///
/// A positive reservation creates the sparse layer if missing. It changes
/// no values and marks no corners dirty. Zero does nothing.
///
/// # Errors
/// Returns [`CornerBatchError::IncompatibleLayer`] for incompatible storage.
///
/// # Panics
/// Panics if the resulting capacity exceeds the addressable allocation size.
pub fn reserve_corner_normal_overrides<S: ChangeSink>(
    session: &mut EditSession<'_, S>,
    additional: usize,
) -> Result<(), CornerBatchError> {
    if additional == 0 {
        return Ok(());
    }
    let key = crate::attr::CORNER_NORMAL_OVERRIDE;
    let attrs = session.mesh_mut().attrs_mut();
    if attrs.sparse(key).is_none() {
        attrs
            .define_sparse(key)
            .map_err(|_| CornerBatchError::IncompatibleLayer)?;
    }
    attrs
        .sparse_mut(key)
        .expect("checked sparse normal layer")
        .reserve(additional);
    Ok(())
}

/// Writes authored corner normals in strictly increasing corner slot order.
///
/// Values are stored verbatim. The sorted batch merges into the sparse layer
/// with at most one capacity growth. Unmentioned normals survive, each supplied
/// corner is marked dirty, and an empty batch creates no layer. To clear an
/// override, use [`super::set_corner_normal_override()`].
///
/// # Errors
/// Rejects stale handles, duplicate or descending slots, and incompatible
/// storage before changing the mesh or its change sink.
pub fn set_corner_normal_overrides<S: ChangeSink>(
    session: &mut EditSession<'_, S>,
    values: &[(CornerId, [f32; 3])],
) -> Result<(), CornerBatchError> {
    validate_corners(session, values)?;
    let key = crate::attr::CORNER_NORMAL_OVERRIDE;
    let attrs = session.mesh().attrs();
    if attrs.layer_kind(key.domain(), key.name()).is_some() && attrs.sparse(key).is_none() {
        return Err(CornerBatchError::IncompatibleLayer);
    }
    session.set_corner_values_impl(key, values, None);
    Ok(())
}

fn validate_corners<S: ChangeSink, T>(
    session: &EditSession<'_, S>,
    values: &[(CornerId, T)],
) -> Result<(), CornerBatchError> {
    if values
        .windows(2)
        .any(|pair| pair[0].0.index() >= pair[1].0.index())
    {
        return Err(CornerBatchError::UnsortedOrDuplicate);
    }
    for &(corner, _) in values {
        if session.mesh().to_vertex(corner).is_none() {
            return Err(CornerBatchError::CornerNotLive { corner });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::attributes::Propagation;
    use crate::{ChangeSetBuilder, Id, attr, op};
    use core::num::NonZeroU32;
    fn quad_mesh() -> crate::Mesh {
        crate::Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .unwrap()
    }

    #[test]
    fn batch_merge_retains_gaps_updates_values_and_declares_secondary_interpolation() {
        let mut mesh = quad_mesh();
        let mut corners: alloc::vec::Vec<_> =
            mesh.face_loop(mesh.faces().next().unwrap()).collect();
        corners.sort_unstable_by_key(|corner| corner.index());
        let mut edit = mesh.edit();
        op::set_corner_uv(&mut edit, corners[0], [1.0; 2]).unwrap();
        op::set_corner_uv(&mut edit, corners[2], [3.0; 2]).unwrap();
        set_corner_uvs(
            &mut edit,
            UvSet::Primary,
            &[(corners[1], [2.0; 2]), (corners[2], [4.0; 2])],
        )
        .unwrap();
        assert_eq!(edit.corner_uv(corners[0]), Some([1.0; 2]));
        assert_eq!(edit.corner_uv(corners[1]), Some([2.0; 2]));
        assert_eq!(edit.corner_uv(corners[2]), Some([4.0; 2]));
        assert_eq!(edit.corner_uv(corners[3]), None);
        set_corner_uvs(&mut edit, UvSet::Secondary, &[(corners[1], [2.0; 2])]).unwrap();
        let _: () = edit.finish();
        assert_eq!(
            mesh.attrs()
                .propagation(attr::CORNER_UV1.domain(), attr::CORNER_UV1.name()),
            Some(Propagation::Interpolate)
        );
        mesh.set_layer_propagation(attr::CORNER_UV1, Propagation::Copy)
            .unwrap();
        set_corner_uvs(
            &mut mesh.edit(),
            UvSet::Secondary,
            &[(corners[2], [5.0; 2])],
        )
        .unwrap();
        assert_eq!(
            mesh.attrs()
                .propagation(attr::CORNER_UV1.domain(), attr::CORNER_UV1.name()),
            Some(Propagation::Copy)
        );
    }

    #[test]
    fn reserving_normal_storage_preserves_authored_and_missing_corners() {
        let mut mesh = quad_mesh();
        let key = attr::CORNER_NORMAL_OVERRIDE;
        let mut corners = mesh.half_edges();
        let [a, b, c] = core::array::from_fn(|_| corners.next().unwrap());
        drop(corners);
        let mut edit = mesh.edit();
        reserve_corner_normal_overrides(&mut edit, 0).unwrap();
        assert!(edit.mesh().attrs().sparse(key).is_none());
        reserve_corner_normal_overrides(&mut edit, 2).unwrap();
        op::set_corner_normal_override(&mut edit, a, Some([1.; 3])).unwrap();
        op::set_corner_normal_override(&mut edit, c, Some([2.; 3])).unwrap();
        reserve_corner_normal_overrides(&mut edit, 8).unwrap();
        assert_eq!(edit.corner_normal_override(a), Some([1.; 3]));
        assert_eq!(edit.corner_normal_override(b), None);
        assert_eq!(edit.corner_normal_override(c), Some([2.; 3]));
    }

    #[test]
    fn normal_batches_merge_and_reject_invalid_input_atomically() {
        let mut mesh = quad_mesh();
        let mut corners: alloc::vec::Vec<_> =
            mesh.face_loop(mesh.faces().next().unwrap()).collect();
        corners.sort_unstable_by_key(|c| c.index());
        let (a, b, c) = (corners[0], corners[1], corners[2]);
        let stale = CornerId::from(Id::new(999, NonZeroU32::MIN));
        let mut edit = mesh.edit_with(ChangeSetBuilder::new());
        set_corner_normal_overrides(&mut edit, &[]).unwrap();
        for pair in [[a, a], [b, a], [a, stale]] {
            assert!(set_corner_normal_overrides(&mut edit, &pair.map(|id| (id, [1.; 3]))).is_err());
        }
        assert!(
            edit.mesh()
                .attrs()
                .sparse(attr::CORNER_NORMAL_OVERRIDE)
                .is_none()
        );
        assert!(!edit.finish().dirty.has_dirty_corners());

        let mut edit = mesh.edit_with(ChangeSetBuilder::new());
        set_corner_normal_overrides(&mut edit, &[(a, [1.; 3]), (c, [3.; 3])]).unwrap();
        set_corner_normal_overrides(&mut edit, &[(b, [2.; 3]), (c, [4.; 3])]).unwrap();
        assert_eq!(edit.corner_normal_override(a), Some([1.; 3]));
        assert_eq!(edit.corner_normal_override(b), Some([2.; 3]));
        assert_eq!(edit.corner_normal_override(c), Some([4.; 3]));
        assert_eq!(edit.corner_normal_override(corners[3]), None);
        assert!(edit.finish().dirty.has_dirty_corners());
    }

    #[test]
    fn invalid_batches_leave_mesh_and_sink_untouched() {
        let mut mesh = quad_mesh();
        let corner = mesh.face_loop(mesh.faces().next().unwrap()).next().unwrap();
        let stale = CornerId::from(Id::new(999, NonZeroU32::MIN));
        for values in [
            alloc::vec![(corner, [0.0; 2]), (corner, [1.0; 2])],
            alloc::vec![(corner, [0.0; 2]), (stale, [1.0; 2])],
        ] {
            let mut edit = mesh.edit_with(ChangeSetBuilder::new());
            assert!(set_corner_uvs(&mut edit, UvSet::Primary, &values).is_err());
            assert_eq!(edit.corner_uv(corner), None);
            assert!(!edit.finish().dirty.has_dirty_corners());
        }
    }
}
