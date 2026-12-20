// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Counts, Error, SurfaceIndex, TriangleRelation, contact};
use alloc::vec::Vec;
use exedra_mesh::{
    FaceCompactionError, FaceRemoval, IndexedPrepareError, PrepareParams, PreparedPolygons,
    PreparedTriangle, prepare_indexed_polygons,
};

/// Two intersecting pieces of distinct source polygons.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PolygonIntersection {
    /// Earlier face and its three original local corners.
    pub first: PreparedTriangle,
    /// Later face and its three original local corners.
    pub second: PreparedTriangle,
    /// True for positive-area coplanar overlap. Otherwise the polygons cross.
    pub coplanar: bool,
}

/// Counts of intersecting triangle pairs between distinct source polygons.
///
/// One face pair can contribute several pieces. Reordering corners can
/// change triangulation and counts. Use the face offsets in the examples
/// to locate the original data. Zero counts cannot certify a solid.
#[derive(Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct PolygonIntersections {
    /// Noncoplanar crossing segments.
    pub crossings: usize,
    /// Positive-area coplanar overlaps, including duplicate faces.
    pub coplanar_overlaps: usize,
    /// Triangle pairs from distinct faces with overlapping closed boxes.
    pub pairs_examined: usize,
    /// First intersecting pairs in preparation row order, up to the limit.
    pub examples: Vec<PolygonIntersection>,
}

/// Predicted effect of deleting selected faces, with no coordinate edits.
#[derive(Debug)]
#[non_exhaustive]
pub struct PolygonRemovalPreview {
    /// Copy these retained ranges to apply the deletion to packed attributes.
    pub removal: FaceRemoval,
    /// All original triangle pairs, including those removed.
    pub before: PolygonIntersections,
    /// Only pairs with both faces retained. Examples still address the
    /// original input. Use [`FaceRemoval::output_face`] to translate them.
    pub after: PolygonIntersections,
}

/// Failure to prepare or measure an indexed polygon surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PolygonSurfaceError {
    /// Invalid source indices or polygon geometry.
    Prepare(IndexedPrepareError),
    /// Empty surface, invalid generated triangle or insufficient search budget.
    Surface {
        /// Original source offsets when a generated triangle failed.
        source: Option<PreparedTriangle>,
        /// Surface failure. Triangle rows follow preparation order.
        cause: Error,
    },
    /// Invalid selection or packed layout.
    Removal(FaceCompactionError),
}

impl core::fmt::Display for PolygonSurfaceError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Prepare(e) => e.fmt(f),
            Self::Surface { source, cause } => {
                if let Some(row) = source {
                    write!(f, "polygon {} corners {:?}: ", row.face, row.corners)?;
                }
                cause.fmt(f)
            }
            Self::Removal(e) => e.fmt(f),
        }
    }
}
impl core::error::Error for PolygonSurfaceError {}

/// Immutable triangulation and spatial index for one indexed polygon soup.
///
/// Use before topology construction, including on open or disconnected
/// surfaces. The index owns its data. Rebuild when geometry changes.
/// Applying a pure face deletion cannot create new triangle intersections,
/// so a preview can filter a single scan while retaining source offsets.
///
/// ```
/// use exedra_mesh_ops::measure::PolygonSurface;
/// let points = [[0.,0.,0.],[1.,0.,0.],[1.,1.,0.],[0.,1.,0.]];
/// let faces = [[0_i32,1,2,3],[0,1,2,3]];
/// let surface = PolygonSurface::new(&points, &faces, &Default::default())?;
/// let found = surface.interior_intersections(8, 1)?;
/// let pair = found.examples[0];
/// assert_eq!((pair.first.face, pair.second.face), (0, 1));
/// // A caller reviews the attributes and chooses to keep face 1.
/// let preview = surface.preview_removal([pair.first.face], 8, 1)?;
/// assert_eq!(preview.after.coplanar_overlaps, 0);
/// assert_eq!(preview.removal.output_face(1), Some(0));
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
#[derive(Debug)]
pub struct PolygonSurface {
    pub(super) index: SurfaceIndex<'static>,
    prepared: PreparedPolygons,
    diagonals: Vec<u8>,
    counts: Vec<usize>,
}

impl PolygonSurface {
    /// Prepare borrowed signed or unsigned loops and index the resulting
    /// triangles in the original coordinate frame. The input is unchanged.
    /// Peak scratch includes one borrowed slice per face. No converted
    /// index buffer or half-edge mesh is built.
    ///
    /// # Errors
    ///
    /// Reports [`prepare_indexed_polygons`] errors and [`SurfaceIndex`]
    /// geometry refusals, including no triangles remaining after cleanup.
    pub fn new<'a, I: Copy + Into<i64> + 'a, F: AsRef<[I]> + ?Sized + 'a>(
        positions: &[[f32; 3]],
        loops: impl IntoIterator<Item = &'a F>,
        params: &PrepareParams,
    ) -> Result<Self, PolygonSurfaceError> {
        let faces: Vec<_> = loops.into_iter().map(AsRef::as_ref).collect();
        Self::from_faces(positions, &faces, params)
    }

    pub(super) fn from_faces<I: Copy + Into<i64>>(
        positions: &[[f32; 3]],
        faces: &[&[I]],
        params: &PrepareParams,
    ) -> Result<Self, PolygonSurfaceError> {
        let prepared = prepare_indexed_polygons(positions, faces, params)
            .map_err(PolygonSurfaceError::Prepare)?;
        let mut rows = Vec::with_capacity(prepared.triangles.len());
        for t in &prepared.triangles {
            let mut points = [[0.; 3]; 3];
            for (point, corner) in points.iter_mut().zip(t.corners) {
                let index = faces[t.face][corner].into();
                let p = usize::try_from(index)
                    .ok()
                    .and_then(|i| positions.get(i))
                    .ok_or(PolygonSurfaceError::Prepare(
                        IndexedPrepareError::InvalidPositionIndex {
                            face: t.face,
                            corner,
                            index,
                            position_count: positions.len(),
                        },
                    ))?;
                *point = p.map(f64::from);
            }
            rows.push(points);
        }
        let counts = faces.iter().map(|face| face.len()).collect();
        let index = SurfaceIndex::from_owned(rows).map_err(|cause| {
            let source = match cause {
                Error::InvalidCorner { triangle, .. }
                | Error::IllConditioned { triangle, .. }
                | Error::Degenerate { triangle, .. } => Some(prepared.triangles[triangle]),
                _ => None,
            };
            PolygonSurfaceError::Surface { source, cause }
        })?;
        let diagonals = owned_diagonals(&prepared);
        Ok(Self {
            index,
            prepared,
            diagonals,
            counts,
        })
    }

    /// Triangle correspondence and any dropped or projected input rows.
    #[must_use]
    pub fn preparation(&self) -> &PreparedPolygons {
        &self.prepared
    }

    /// Count intersections between distinct source polygons. Shared
    /// boundaries, point contacts and T-junctions are excluded. A crossing
    /// exactly on a planar face's generated diagonal is counted once per
    /// intersecting piece. For projected warped faces only strict triangle
    /// interiors count, so contact confined to their creases is excluded.
    ///
    /// # Errors
    ///
    /// Returns [`Error::SearchLimit`] without a partial report if more
    /// than `max_pairs` candidate pairs need classification.
    pub fn interior_intersections(
        &self,
        max_pairs: usize,
        max_examples: usize,
    ) -> Result<PolygonIntersections, Error> {
        let (before, _) = self.scan(None, max_pairs, max_examples)?;
        Ok(self.report(before))
    }

    /// Preview removing original face offsets, in any order, with repeats
    /// allowed. Both reports come from a single search using one pair
    /// budget. Each retains up to `max_examples` independently. All faces
    /// may be removed. Other consequences such as new open boundaries or
    /// lost material assignments need separate review.
    ///
    /// # Errors
    ///
    /// Reports invalid face selections or exhaustion of the search budget.
    pub fn preview_removal(
        &self,
        remove: impl IntoIterator<Item = usize>,
        max_pairs: usize,
        max_examples: usize,
    ) -> Result<PolygonRemovalPreview, PolygonSurfaceError> {
        // Loops can alias. If their combined packed length overflows,
        // FaceRemoval reports the first face outside the addressable range.
        let length = self.counts.iter().copied().fold(0, usize::saturating_add);
        let removal =
            FaceRemoval::new(&self.counts, length, remove).map_err(PolygonSurfaceError::Removal)?;
        let (before, after) =
            self.scan(Some(&removal), max_pairs, max_examples)
                .map_err(|cause| PolygonSurfaceError::Surface {
                    source: None,
                    cause,
                })?;
        Ok(PolygonRemovalPreview {
            removal,
            before: self.report(before),
            after: self.report(after),
        })
    }

    fn scan(
        &self,
        removal: Option<&FaceRemoval>,
        max_pairs: usize,
        max_examples: usize,
    ) -> Result<(Counts, Counts), Error> {
        let (mut before, mut after) = (Counts::default(), Counts::default());
        let rows = &self.prepared.triangles;
        self.index.overlaps(|i, j, a, b| {
            let (x, y) = (rows[i].face, rows[j].face);
            if x == y {
                return Ok(());
            }
            before.charge(max_pairs)?;
            let kept =
                removal.is_some_and(|r| r.output_face(x).is_some() && r.output_face(y).is_some());
            after.pairs_examined += usize::from(kept);
            if let Some(relation) =
                contact::interior_relation(a, b, [self.diagonals[i], self.diagonals[j]])
            {
                before.record(i, j, relation, max_examples);
                if kept {
                    after.record(i, j, relation, max_examples);
                }
            }
            Ok(())
        })?;
        Ok((before, after))
    }

    fn report(&self, counts: Counts) -> PolygonIntersections {
        let found = counts.finish();
        let rows = &self.prepared.triangles;
        PolygonIntersections {
            crossings: found.crossings,
            coplanar_overlaps: found.coplanar_overlaps,
            pairs_examined: found.pairs_examined,
            examples: found
                .examples
                .into_iter()
                .map(|hit| PolygonIntersection {
                    first: rows[hit.first],
                    second: rows[hit.second],
                    coplanar: hit.relation == TriangleRelation::CoplanarOverlap,
                })
                .collect(),
        }
    }
}

// Every internal edge occurs in opposite directions. Own the descending
// half. The only descending boundary edge closes the loop to corner zero,
// even when intervening coincident source corners have been dropped.
fn owned_diagonals(prepared: &PreparedPolygons) -> Vec<u8> {
    let mut masks = Vec::with_capacity(prepared.triangles.len());
    for face in prepared.triangles.chunk_by(|a, b| a.face == b.face) {
        if face.len() == 1
            || prepared
                .projected_faces
                .binary_search(&face[0].face)
                .is_ok()
        {
            masks.resize(masks.len() + face.len(), 0);
            continue;
        }
        let last = face.iter().flat_map(|t| t.corners).max().unwrap();
        for t in face {
            let mut mask = 0;
            for i in 0..3 {
                let (a, b) = (t.corners[i], t.corners[(i + 1) % 3]);
                if b < a && (a, b) != (last, 0) {
                    mask |= 1 << i;
                }
            }
            masks.push(mask);
        }
    }
    masks
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_mesh::{CoincidentCornerPolicy, WarpedFacePolicy};

    #[test]
    fn generated_diagonals_count_once_even_when_both_faces_follow_the_cut() {
        let points = [
            [-1., 0., 0.],
            [0., 1., 0.],
            [1., 0., 0.],
            [0., -1., 0.],
            [0., 0., 1.],
            [0., 0., -1.],
        ];
        let mut checks = [0; 3];
        for rev in [false, true] {
            for a in 0..4 {
                for b in 0..4 {
                    let mut faces = [[0, 1, 2, 3], [0, 4, 2, 5]];
                    faces[0].rotate_left(a);
                    faces[1].rotate_left(b);
                    if rev {
                        faces[1].reverse();
                    }
                    let surface =
                        PolygonSurface::new(&points, &faces, &PrepareParams::default()).unwrap();
                    let hits = surface.interior_intersections(4, 4).unwrap();
                    let along = surface
                        .preparation()
                        .triangles
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .filter(|rows| {
                            let t = rows[0];
                            let indices = t.corners.map(|i| faces[t.face][i]);
                            indices.contains(&0) && indices.contains(&2)
                        })
                        .count();
                    checks[along] += 1;
                    assert_eq!(hits.crossings, if along == 2 { 1 } else { 2 }, "{faces:?}");
                    assert_eq!(hits.examples.len(), hits.crossings);
                    for hit in hits.examples {
                        assert_eq!(
                            (hit.first.face, hit.second.face, hit.coplanar),
                            (0, 1, false)
                        );
                    }
                }
            }
        }
        assert!(checks.iter().all(|&n| n > 0));
    }

    #[test]
    fn shared_boundary_is_excluded_after_cleanup_and_projection_is_explicit() {
        let points = [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [0., 1., 1.],
        ];
        let faces = [&[0, 0, 1, 2, 3, 0][..], &[3, 0, 4, 5]];
        let params = PrepareParams {
            coincident_corners: CoincidentCornerPolicy::DropConsecutive,
            ..Default::default()
        };
        let surface = PolygonSurface::new(&points, faces, &params).unwrap();
        assert_eq!(surface.preparation().discarded_corners.len(), 2);
        let hits = surface.interior_intersections(4, 4).unwrap();
        assert!(hits.examples.is_empty());
        let warped = [[0, 1, 2, 5]];
        assert!(matches!(
            PolygonSurface::new(&points, &warped, &params),
            Err(PolygonSurfaceError::Prepare(_))
        ));
        let params = PrepareParams {
            warped_faces: WarpedFacePolicy::Project,
            ..params
        };
        let surface = PolygonSurface::new(&points, &warped, &params).unwrap();
        assert_eq!(surface.preparation().projected_faces, [0]);
    }

    #[test]
    fn removal_preview_has_independent_evidence_and_preserves_source_offsets() {
        let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0.25, 0.25, 0.]];
        let indices = [0_i32, 1, 2, 0, 1, 2, 0, 1, 3];
        let faces = indices.as_chunks::<3>().0;
        let surface = PolygonSurface::new(&points, faces, &PrepareParams::default()).unwrap();
        let preview = surface.preview_removal([0, 0], 3, 1).unwrap();
        assert_eq!(
            preview.before,
            surface.interior_intersections(3, 1).unwrap()
        );
        assert_eq!(preview.before.coplanar_overlaps, 3);
        assert_eq!(preview.after.coplanar_overlaps, 1);
        assert_eq!(preview.before.examples[0].first.face, 0);
        let hit = preview.after.examples[0];
        assert!(hit.coplanar);
        assert_eq!((hit.first.face, hit.second.face), (1, 2));
        assert_eq!(
            hit.second.corners.map(|c| indices[3 * hit.second.face + c]),
            [3, 0, 1]
        );
        let retained: Vec<_> = preview
            .removal
            .retained_ranges()
            .flat_map(|(_, r)| indices[r].iter().copied())
            .collect();
        let rebuilt = PolygonSurface::new(
            &points,
            retained.as_chunks::<3>().0,
            &PrepareParams::default(),
        )
        .unwrap();
        let mut after = preview.after;
        for example in &mut after.examples {
            for row in [&mut example.first, &mut example.second] {
                row.face = preview.removal.output_face(row.face).unwrap();
            }
        }
        assert_eq!(after, rebuilt.interior_intersections(1, 1).unwrap());
        let all = surface.preview_removal(0..3, 3, 0).unwrap();
        assert_eq!(all.after.pairs_examined, 0);
        assert_eq!(all.removal.corner_count(), 0);
        assert_eq!(all.before.coplanar_overlaps, 3);
        assert!(all.before.examples.is_empty());
    }

    #[test]
    fn failures_preserve_signed_source_indices_and_refuse_incomplete_previews() {
        let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
        let params = PrepareParams::default();
        let err = PolygonSurface::new(&points, &[[0_i32, -1, 2]], &params).unwrap_err();
        assert!(matches!(
            err,
            PolygonSurfaceError::Prepare(IndexedPrepareError::InvalidPositionIndex {
                index: -1,
                face: 0,
                corner: 1,
                ..
            })
        ));
        let surface = PolygonSurface::new(&points, &[[0_u32, 1, 2]; 2], &params).unwrap();
        assert!(matches!(
            surface.preview_removal([2], 1, 1),
            Err(PolygonSurfaceError::Removal(
                FaceCompactionError::InvalidFace { face: 2, .. }
            ))
        ));
        assert!(matches!(
            surface.preview_removal([1], 0, 1),
            Err(PolygonSurfaceError::Surface {
                cause: Error::SearchLimit { examined: 0 },
                ..
            })
        ));
        let thin = [[0., 0., 0.], [1., 0., 0.], [0., 1e-11, 0.]];
        let err = PolygonSurface::new(&thin, &[[0, 1, 2]], &params).unwrap_err();
        assert!(matches!(
            err,
            PolygonSurfaceError::Surface {
                source: Some(PreparedTriangle { face: 0, .. }),
                cause: Error::IllConditioned { .. }
            }
        ));
    }
}
