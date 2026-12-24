// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::PartitionError;

mod render;
pub use render::{PolygonAttribute, PolygonRenderError, PolygonStream, PolygonTangentReport};
mod triangles;
pub use triangles::{IndexedTriangle, TriangulatedPolygons};

/// Borrowed polygon data with one count per face and one vertex index per corner.
///
/// Counts and indices can be signed or unsigned. Construction checks the buffer
/// layout and the source index range, leaving topology and geometry to the
/// operation that consumes the view. Short faces, shared vertices, non-manifold
/// edges, inconsistent winding and nonfinite points remain available for
/// inspection. No vertex or corner is reordered or copied.
#[derive(Clone, Copy, Debug)]
pub struct IndexedPolygons<'a, I> {
    positions: &'a [[f32; 3]],
    counts: &'a [I],
    indices: &'a [I],
}

/// Source location of an invalid counted polygon buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PolygonBufferError {
    /// The count is negative or exceeds the number of remaining indices.
    Count {
        /// Zero-based face offset.
        face: usize,
        /// Original count, including its sign.
        count: i64,
        /// Number of remaining corner indices.
        remaining: usize,
    },
    /// The counts do not consume every corner.
    Trailing {
        /// First unused offset in the index buffer.
        first: usize,
        /// Number of unused corner indices.
        remaining: usize,
    },
    /// A vertex index lies outside the source position buffer.
    Index(PartitionError),
}

impl core::fmt::Display for PolygonBufferError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Count {
                face,
                count,
                remaining,
            } => write!(
                f,
                "face {face} has count {count} with {remaining} indices remaining"
            ),
            Self::Trailing { first, remaining } => {
                write!(f, "{remaining} unused indices starting at corner {first}")
            }
            Self::Index(e) => e.fmt(f),
        }
    }
}

impl core::error::Error for PolygonBufferError {}

impl<'a, I: Copy + Into<i64>> IndexedPolygons<'a, I> {
    /// Validate the layout and source indices in one pass without allocating.
    ///
    /// # Errors
    ///
    /// Returns the first invalid count or index in source order, or the first
    /// unused corner after all faces.
    pub fn new(
        positions: &'a [[f32; 3]],
        counts: &'a [I],
        indices: &'a [I],
    ) -> Result<Self, PolygonBufferError> {
        let mut rest = indices;
        for (face, &raw) in counts.iter().enumerate() {
            let count = raw.into();
            let (row, tail) = usize::try_from(count)
                .ok()
                .and_then(|n| rest.split_at_checked(n))
                .ok_or(PolygonBufferError::Count {
                    face,
                    count,
                    remaining: rest.len(),
                })?;
            for (corner, &value) in row.iter().enumerate() {
                let index = value.into();
                if !usize::try_from(index).is_ok_and(|i| i < positions.len()) {
                    return Err(PolygonBufferError::Index(PartitionError {
                        face,
                        corner,
                        index,
                        vertex_count: positions.len(),
                    }));
                }
            }
            rest = tail;
        }
        if !rest.is_empty() {
            return Err(PolygonBufferError::Trailing {
                first: indices.len() - rest.len(),
                remaining: rest.len(),
            });
        }
        Ok(Self {
            positions,
            counts,
            indices,
        })
    }

    /// Original positions, including unreferenced points.
    #[must_use]
    pub fn positions(&self) -> &'a [[f32; 3]] {
        self.positions
    }

    /// Number of original corners, including short and degenerate loops.
    #[must_use]
    pub fn corner_count(&self) -> usize {
        self.indices.len()
    }

    /// Unit normal from the oriented area of a loop returned by [`Self::faces`].
    /// Uses the same area calculation as [`crate::geometric_face_normal`].
    /// Returns `None` for invalid indices, nonfinite geometry or zero area.
    #[must_use]
    pub fn geometric_normal(&self, face: &[I]) -> Option<[f64; 3]> {
        crate::polygon_area::area_vector(|| {
            face.iter()
                .map(|&i| self.positions.get(usize::try_from(i.into()).ok()?).copied())
        })
        .and_then(exedra_math::normalize)
    }

    /// Face loops in source order. The iterator borrows the original buffers,
    /// so callers can retain individual slices and replay it without copying.
    pub fn faces(&self) -> impl ExactSizeIterator<Item = &'a [I]> + Clone + use<'a, I> {
        let mut rest = self.indices;
        self.counts.iter().map(move |&count| {
            let (row, tail) =
                rest.split_at(usize::try_from(count.into()).expect("validated face count"));
            rest = tail;
            row
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loops_borrow_exact_source_ranges_and_replay() {
        let indices = [0_i32, 1, 2, 3, 0, 1, 2];
        let p = IndexedPolygons::new(&[[0.; 3]; 4], &[4, 0, 3], &indices).unwrap();
        let mut rows = p.faces();
        assert_eq!(rows.len(), 3);
        assert!(core::ptr::eq(rows.next().unwrap(), &indices[..4]));
        assert_eq!(rows.next(), Some([].as_slice()));
        assert!(core::ptr::eq(rows.next().unwrap(), &indices[4..]));
        assert_eq!(p.faces().count(), 3);
    }

    #[test]
    fn bad_counts_and_indices_retain_source_locations() {
        let p = [[0.; 3]; 3];
        for count in [-1, 4] {
            assert_eq!(
                IndexedPolygons::new(&p, &[0, count], &[0, 1, 2]).unwrap_err(),
                PolygonBufferError::Count {
                    face: 1,
                    count: count.into(),
                    remaining: 3
                }
            );
        }
        assert_eq!(
            IndexedPolygons::new(&p, &[2], &[0, 1, 2]).unwrap_err(),
            PolygonBufferError::Trailing {
                first: 2,
                remaining: 1
            }
        );
        for index in [-1, 3] {
            assert_eq!(
                IndexedPolygons::new(&p, &[1, 2], &[0, 1, index]).unwrap_err(),
                PolygonBufferError::Index(PartitionError {
                    face: 1,
                    corner: 1,
                    index: index.into(),
                    vertex_count: 3
                })
            );
        }
        assert!(IndexedPolygons::new(&p, &[u32::MAX], &[]).is_err());
    }
}
