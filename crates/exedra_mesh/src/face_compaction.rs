// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec;
use alloc::vec::Vec;
use core::ops::Range;
use hashbrown::{HashMap, hash_map::Entry};

use crate::SourceCorner;

mod removal;
pub use removal::FaceRemoval;

/// Reusable scratch for extracting selections from packed indexed face loops.
///
/// Create this once for the source topology and call [`Self::compact`] for each
/// selection, such as the slices returned by [`crate::FacePartition::components`].
/// All row offsets refer to the buffers supplied at construction.
///
/// Face order follows the selection, including repeats. Corner order and
/// original vertex identity are preserved, even if the selection came from
/// partitioning by welded labels. Empty and short loops keep their lengths.
/// This operation checks buffer layout and selected indices.
///
/// The compactor stores one boundary per source face plus the final boundary.
/// Vertex lookup uses a table bounded by the source corner count for dense
/// input. For sparse input, lookup grows with distinct vertices in the largest
/// selection. Reset work scales with the number of vertices in a selection.
///
/// ```
/// use exedra_mesh::{FaceCompactor, PartitionIndices, partition_faces};
///
/// let indices = [0_i32, 1, 2, 0, 3, 4];
/// let uv = [[0., 0.], [1., 0.], [0., 1.], [1., 1.], [0., 1.], [1., 0.]];
/// let partition = partition_faces([&indices[..3], &indices[3..]], PartitionIndices::Original(5))?;
/// let mut compactor = FaceCompactor::new(&indices, [3_i32, 3], 5)?;
/// let second = compactor.compact(partition.components().nth(1).unwrap())?;
/// assert_eq!(second.source_faces(), &[1]);
/// assert_eq!(second.source_vertices(), &[0, 3, 4]);
/// assert_eq!(second.indices(), &[0, 1, 2]);
/// let selected_uv: Vec<_> = second.source_corner_ranges().flatten().map(|i| uv[i]).collect();
/// assert_eq!(selected_uv, uv[3..]);
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
pub struct FaceCompactor<'a, I> {
    indices: &'a [I],
    offsets: Vec<usize>,
    vertex_count: usize,
    local: LocalRows,
    rows: Vec<usize>,
}

impl<I> core::fmt::Debug for FaceCompactor<'_, I> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FaceCompactor")
            .field("face_count", &(self.offsets.len() - 1))
            .field("corner_count", &self.indices.len())
            .field("vertex_count", &self.vertex_count)
            .finish_non_exhaustive()
    }
}

/// One compacted selection with correspondence to the original face buffers.
///
/// The source rows borrow the compactor until the result is consumed or
/// dropped. Copy any rows needed by the caller after the next extraction.
#[derive(Debug)]
pub struct CompactedFaces<'a> {
    indices: Vec<u32>,
    source_faces: &'a [usize],
    source_vertices: &'a [usize],
    source_face_offsets: &'a [usize],
}

impl<'a> CompactedFaces<'a> {
    /// Packed corner indices into [`Self::source_vertices`].
    pub fn indices(&self) -> &[u32] {
        &self.indices
    }

    /// Takes ownership of the packed corner indices.
    ///
    /// If the source indices were `i32`, each compact index fits in `i32`.
    pub fn into_indices(self) -> Vec<u32> {
        self.indices
    }

    /// Original face offset for each output face, in caller order.
    pub fn source_faces(&self) -> &'a [usize] {
        self.source_faces
    }

    /// Original row for each output vertex, in first-use order.
    pub fn source_vertices(&self) -> &'a [usize] {
        self.source_vertices
    }

    /// Boundaries of every original face in the packed corner buffer.
    ///
    /// Face `f` uses the half-open range `offsets[f]..offsets[f + 1]`.
    /// The last entry is the length of the source corner buffer.
    pub fn source_face_offsets(&self) -> &'a [usize] {
        self.source_face_offsets
    }

    /// Original corner ranges in output face order.
    ///
    /// Each range length is the corresponding output face size. Flatten the
    /// ranges to gather each face-varying attribute in output corner order.
    pub fn source_corner_ranges(&self) -> impl ExactSizeIterator<Item = Range<usize>> + 'a {
        let offsets = self.source_face_offsets;
        self.source_faces
            .iter()
            .map(move |&face| offsets[face]..offsets[face + 1])
    }
}

/// Input or selection failure from [`FaceCompactor`] or [`FaceRemoval`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum FaceCompactionError {
    /// A face corner count is negative or cannot be represented as a `usize`.
    InvalidCornerCount {
        /// Source face offset.
        face: usize,
    },
    /// The stated face size would read beyond the source index buffer.
    FaceOutsideIndexBuffer {
        /// Source face offset.
        face: usize,
        /// Offset of the face's first corner in the index buffer.
        start: usize,
        /// Stated number of corners for this face.
        corner_count: usize,
        /// Length of the index buffer.
        index_count: usize,
    },
    /// The corner counts leave trailing entries in the index buffer.
    UnusedIndices {
        /// Number of indices covered by the supplied corner counts.
        used: usize,
        /// Length of the index buffer.
        index_count: usize,
    },
    /// A selection entry refers to a missing face.
    InvalidFace {
        /// Offset in the caller's selection.
        selection: usize,
        /// Requested source face offset.
        face: usize,
        /// Number of source faces.
        face_count: usize,
    },
    /// A selected index is negative, exceeds `u32`, or references a missing row.
    InvalidIndex {
        /// Original face and local corner.
        source: SourceCorner,
        /// Exact index supplied, preserving its sign.
        index: i64,
        /// Number of source vertices.
        vertex_count: usize,
    },
    /// Selected corner counts exceed the maximum length of the output buffer.
    CornerLimit,
}

impl core::fmt::Display for FaceCompactionError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "cannot compact selected faces: {self:?}")
    }
}

impl core::error::Error for FaceCompactionError {}

// Validate every packed loop, including faces the caller wants to drop.
fn visit_faces<C: TryInto<usize>>(
    counts: impl Iterator<Item = C>,
    index_count: usize,
    mut visit: impl FnMut(usize, Range<usize>),
) -> Result<(), FaceCompactionError> {
    let mut start = 0_usize;
    for (face, count) in counts.enumerate() {
        let corner_count = count
            .try_into()
            .map_err(|_| FaceCompactionError::InvalidCornerCount { face })?;
        let end = start
            .checked_add(corner_count)
            .filter(|&end| end <= index_count)
            .ok_or(FaceCompactionError::FaceOutsideIndexBuffer {
                face,
                start,
                corner_count,
                index_count,
            })?;
        visit(face, start..end);
        start = end;
    }
    if start != index_count {
        return Err(FaceCompactionError::UnusedIndices {
            used: start,
            index_count,
        });
    }
    Ok(())
}

impl<'a, I: Copy + Into<i64>> FaceCompactor<'a, I> {
    /// Borrows signed or unsigned source indices and validates the packed layout.
    ///
    /// Supply one corner count per source face, in source order. Their sum
    /// must match `indices.len()`. Set `vertex_count` to the number of
    /// original vertex rows available for gathering.
    ///
    /// # Errors
    ///
    /// Reports the first count that is negative, unrepresentable, or extends
    /// past the source buffer. Reports trailing indices after the last count.
    pub fn new<C: TryInto<usize>>(
        indices: &'a [I],
        face_counts: impl IntoIterator<Item = C>,
        vertex_count: usize,
    ) -> Result<Self, FaceCompactionError> {
        let counts = face_counts.into_iter();
        // Reserve once for ordinary packed buffers. Bound speculative storage
        // by the input, even if an invalid iterator claims usize::MAX faces.
        // Empty faces can still grow the table beyond that estimate.
        let mut offsets = Vec::new();
        if let (n, Some(_)) = counts.size_hint() {
            let estimate = n.min(indices.len()).saturating_add(1);
            let _ = offsets.try_reserve_exact(estimate);
        }
        offsets.push(0);
        visit_faces(counts, indices.len(), |_, corners| {
            offsets.push(corners.end);
        })?;
        // Bound the dense table by actual source storage. Sparse input may
        // use large source indices with only a few referenced vertices.
        let local = if vertex_count <= indices.len() && u32::try_from(vertex_count).is_ok() {
            LocalRows::Dense(vec![u32::MAX; vertex_count])
        } else {
            LocalRows::Sparse(HashMap::new())
        };
        Ok(Self {
            indices,
            offsets,
            vertex_count,
            local,
            rows: Vec::new(),
        })
    }

    /// Compacts selected loops and emits source rows in first-use order.
    ///
    /// An empty selection yields empty output. Faces may repeat, with one
    /// output face per occurrence. Each source vertex contributes at most one
    /// row to this output. Shared vertices can contribute to multiple outputs
    /// when compacting separate components. Scratch is reused across calls.
    ///
    /// To preview a winding disagreement found by [`crate::inspect_indexed_edges`],
    /// gather the incident faces using the original indices. Even if the shared
    /// edge exists only under remapping, both sides keep their own vertex rows.
    ///
    /// ```
    /// use exedra_mesh::{FaceCompactor, IndexedEdgeKind, PartitionIndices, inspect_indexed_edges};
    ///
    /// let faces = [[0_i32, 1, 2], [2, 6, 7], [3, 4, 5]];
    /// let labels = [0, 1, 2, 0, 1, 3, 4, 5];
    /// let report = inspect_indexed_edges(&faces, PartitionIndices::Remapped(&labels))?;
    /// let edge = report.edges().find(|e| e.kind == IndexedEdgeKind::SameDirection).unwrap();
    /// let selection: Vec<_> = edge.uses.iter().map(|u| u.source.face).collect();
    /// let mut compactor = FaceCompactor::new(faces.as_flattened(), [3; 3], labels.len())?;
    /// let preview = compactor.compact(&selection)?;
    /// assert_eq!(preview.source_faces(), &[0, 2]);
    /// assert_eq!(preview.source_vertices(), &[0, 1, 2, 3, 4, 5]);
    /// assert!(preview.source_corner_ranges().eq([0..3, 6..9]));
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Checks selection bounds and the output corner limit before visiting
    /// the selected corners in caller order. Each visited index must be
    /// nonnegative, fit in a `u32`, and identify an available vertex row.
    /// A failed selection leaves the compactor ready for another call.
    pub fn compact<'b>(
        &'b mut self,
        source_faces: &'b [usize],
    ) -> Result<CompactedFaces<'b>, FaceCompactionError> {
        self.local.reset(&self.rows);
        self.rows.clear();
        let face_count = self.offsets.len() - 1;
        let mut corner_count = 0_usize;
        for (selection, &face) in source_faces.iter().enumerate() {
            if face >= face_count {
                return Err(FaceCompactionError::InvalidFace {
                    selection,
                    face,
                    face_count,
                });
            }
            let count = self.offsets[face + 1] - self.offsets[face];
            const MAX_CORNERS: usize = isize::MAX as usize / size_of::<u32>();
            corner_count = corner_count
                .checked_add(count)
                .filter(|&n| n <= MAX_CORNERS)
                .ok_or(FaceCompactionError::CornerLimit)?;
        }
        let mut indices = Vec::with_capacity(corner_count);
        for &face in source_faces {
            let range = self.offsets[face]..self.offsets[face + 1];
            for (corner, &index) in self.indices[range].iter().enumerate() {
                let index = index.into();
                let row = u32::try_from(index)
                    .ok()
                    .filter(|&row| usize::try_from(row).is_ok_and(|row| row < self.vertex_count))
                    .ok_or(FaceCompactionError::InvalidIndex {
                        source: SourceCorner { face, corner },
                        index,
                        vertex_count: self.vertex_count,
                    })?;
                indices.push(self.local.intern(row, &mut self.rows));
            }
        }
        Ok(CompactedFaces {
            indices,
            source_faces,
            source_vertices: &self.rows,
            source_face_offsets: &self.offsets,
        })
    }
}

enum LocalRows {
    Dense(Vec<u32>),
    Sparse(HashMap<u32, u32>),
}

impl LocalRows {
    fn reset(&mut self, rows: &[usize]) {
        match self {
            Self::Dense(map) => {
                for &row in rows {
                    map[row] = u32::MAX;
                }
            }
            Self::Sparse(map) => {
                // Clear only touched entries if a previous selection left a
                // large allocation relative to the current selection.
                if map.capacity() <= rows.len().saturating_mul(2) {
                    map.clear();
                } else {
                    for &row in rows {
                        let row = u32::try_from(row).expect("each source row came from u32");
                        map.remove(&row);
                    }
                }
            }
        }
    }

    #[inline]
    fn intern(&mut self, row: u32, rows: &mut Vec<usize>) -> u32 {
        let mut record = || {
            let local =
                u32::try_from(rows.len()).expect("distinct u32 source indices bound local IDs");
            rows.push(row as usize);
            local
        };
        match self {
            Self::Dense(map) => {
                let slot = &mut map[row as usize];
                // At most u32::MAX entries exist in a dense map.
                if *slot == u32::MAX {
                    *slot = record();
                }
                *slot
            }
            Self::Sparse(map) => match map.entry(row) {
                Entry::Occupied(entry) => *entry.get(),
                Entry::Vacant(entry) => *entry.insert(record()),
            },
        }
    }
}

#[cfg(test)]
mod tests;
