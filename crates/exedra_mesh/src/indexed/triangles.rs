// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::IndexedPolygons;
use crate::{IndexedPrepareError, PrepareParams, PreparedPolygons, prepare_indexed_polygons};

/// Source addresses of one triangle, in authored winding.
///
/// Use `face` for material assignments, `corners` for face-varying streams
/// and `vertices` for position-domain streams. All offsets are zero-based.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexedTriangle {
    /// Original polygon offset.
    pub face: usize,
    /// Absolute offsets into the original flat corner buffer, before cleanup.
    pub corners: [usize; 3],
    /// Position indices at those corners.
    pub vertices: [u32; 3],
}

/// A checked triangulation tied to the borrowed buffers it addresses.
///
/// The preparation record is the only stored triangle table. Resolving
/// flat corners and positions requires no copied loops or face offset table.
#[derive(Debug)]
pub struct TriangulatedPolygons<'a, I> {
    pub(super) source: IndexedPolygons<'a, I>,
    prepared: PreparedPolygons,
}

impl<'a, I: Copy + Into<i64>> IndexedPolygons<'a, I> {
    /// Triangulate each face independently, retaining original source addresses.
    ///
    /// Uses [`prepare_indexed_polygons`] with the supplied policy. Faces need
    /// no manifold adjacency or consistent winding across shared edges.
    /// No source values are modified or welded.
    ///
    /// # Errors
    ///
    /// Returns the first preparation failure without a partial result.
    pub fn triangulate(
        &self,
        params: &PrepareParams,
    ) -> Result<TriangulatedPolygons<'a, I>, IndexedPrepareError> {
        Ok(TriangulatedPolygons {
            source: *self,
            prepared: prepare_indexed_polygons(self.positions, self.faces(), params)?,
        })
    }
}

impl<I: Copy + Into<i64>> TriangulatedPolygons<'_, I> {
    /// Local corner offsets, discarded corners, omitted faces and projections.
    #[must_use]
    pub fn preparation(&self) -> &PreparedPolygons {
        &self.prepared
    }

    /// Visit triangles in preparation order. Unlike [`crate::PreparedTriangle`],
    /// the corner offsets span the entire buffer. Each pass takes linear
    /// time in the faces and triangles and constant extra space.
    pub fn triangles(&self) -> impl ExactSizeIterator<Item = IndexedTriangle> + '_ {
        let mut faces = self.source.faces();
        let mut face = 0;
        let mut start = 0;
        self.prepared.triangles.iter().map(move |triangle| {
            while face < triangle.face {
                start += faces
                    .next()
                    .expect("source face in preparation order")
                    .len();
                face += 1;
            }
            let corners = triangle.corners.map(|c| start + c);
            IndexedTriangle {
                face,
                corners,
                vertices: corners.map(|c| {
                    u32::try_from(self.source.indices[c].into()).expect("prepared position")
                }),
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CoincidentCornerPolicy, DegenerateFacePolicy};

    #[test]
    fn dropped_faces_and_corners_do_not_renumber_a_concave_polygon() {
        let points = [
            [0., 0., 0.],
            [2., 0., 0.],
            [2., 2., 0.],
            [1., 1., 0.],
            [0., 2., 0.],
        ];
        let indices = [1_i32, 2, 0, 1, 1, 2, 3, 4, 0, 1, 4];
        let polygons = IndexedPolygons::new(&points, &[2, 6, 3], &indices).unwrap();
        assert!(polygons.triangulate(&PrepareParams::default()).is_err());
        let plan = polygons
            .triangulate(&PrepareParams {
                degenerate_faces: DegenerateFacePolicy::Drop,
                coincident_corners: CoincidentCornerPolicy::DropConsecutive,
                ..Default::default()
            })
            .unwrap();
        assert_eq!(plan.preparation().dropped_faces, [0]);
        assert_eq!(
            plan.preparation().discarded_corners,
            [crate::SourceCorner { face: 1, corner: 2 }]
        );
        assert_eq!(plan.triangles().len(), 4);
        let mut visited = [false; 11];
        for t in plan.triangles() {
            for (c, v) in t.corners.into_iter().zip(t.vertices) {
                assert_eq!(t.face, if c < 8 { 1 } else { 2 });
                assert_eq!(i64::from(indices[c]), i64::from(v));
                visited[c] = true;
            }
        }
        assert_eq!(
            visited,
            [
                false, false, true, true, false, true, true, true, true, true, true
            ]
        );
    }
}
