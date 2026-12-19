// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Edge-based winding correction for source polygon loops.

mod patches;
pub use patches::{WindingConflict, WindingPatch, WindingPatches};

use alloc::vec::Vec;

use crate::incidence::{IndexedEdgeUse, groups, repeated, sort_edges, visit_loop};
use crate::{PartitionIndices, SourceCorner};

/// Face reversals that make the input winding consistent across shared edges.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedWinding {
    flipped_faces: Vec<usize>,
}

impl IndexedWinding {
    /// Original offsets of faces to reverse, in ascending order.
    ///
    /// Reverse the suffix after corner zero to keep that corner fixed. Apply
    /// the same reversal to each corner attribute on the face. For undirected
    /// edge flags stored at the start of each edge, reverse the whole flag loop.
    pub fn flipped_faces(&self) -> &[usize] {
        &self.flipped_faces
    }
}

/// Invalid input or inconsistent constraints from [`repair_indexed_winding`].
///
/// Source corners on edges refer to each edge's start in its original face
/// loop. Endpoint pairs are sorted by source index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum IndexedWindingError {
    /// A face loop contains fewer than three corners.
    TooFewCorners {
        /// Original face offset.
        face: usize,
        /// Number of corners in the loop.
        corner_count: usize,
    },
    /// A position index is negative, exceeds `u32`, or is out of bounds.
    InvalidIndex {
        /// Location of the invalid source index.
        source: SourceCorner,
        /// Exact value supplied for the index.
        index: i64,
        /// Number of available source vertices.
        vertex_count: usize,
    },
    /// A directed edge starts and ends at the same vertex.
    SelfEdge {
        /// Start of the edge.
        source: SourceCorner,
        /// The shared endpoint.
        index: u32,
    },
    /// A face traverses the same undirected edge more than once.
    RepeatedEdge {
        /// Vertices at either end of the edge.
        endpoints: [u32; 2],
        /// The first two occurrences of the edge within that face.
        uses: [SourceCorner; 2],
    },
    /// An edge is shared by more than two faces.
    NonManifoldEdge {
        /// Vertices at either end of the edge.
        endpoints: [u32; 2],
        /// The first three occurrences of the edge, in source face order.
        uses: [SourceCorner; 3],
        /// Total number of occurrences.
        count: usize,
    },
    /// The two uses of an edge require a reversal that contradicts prior constraints.
    OrientationConflict {
        /// Vertices at either end of the edge.
        endpoints: [u32; 2],
        /// The two occurrences of the edge, in source face order.
        uses: [SourceCorner; 2],
    },
}

impl core::fmt::Display for IndexedWindingError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "cannot repair indexed winding: {self:?}")
    }
}

impl core::error::Error for IndexedWindingError {}

/// Finds a minimum set of face reversals that makes indexed winding consistent.
///
/// Borrow `i32` or `u32` faces directly from existing buffers, as with
/// [`crate::partition_faces`]. Faces and corners are numbered in source order.
/// Edges use source vertex indices, including the closing edge of each loop.
/// Two faces sharing an edge must traverse it in opposite directions after the
/// reversals. Boundary edges and point contacts impose no constraints.
///
/// The fewest faces are reversed independently in each edge-connected
/// component. When the two choices tie, the component's first face keeps its
/// original winding. Isolated faces keep their winding. This uses connectivity
/// alone. Determining outward orientation or validating face geometry and
/// vertex fans requires additional checks. If the first face of a tied
/// component points inward, the whole repaired component will point inward.
///
/// Mirrored halves need shared edges along the seam. Where the seam has
/// separate indices for coincident positions, callers can first use [`crate::weld_positions`]
/// and pass loops of canonical indices for analysis. Apply the resulting
/// reversals to the original face and attribute buffers. Choose the seam
/// deliberately, since coincident surfaces may also be independent parts.
///
/// Temporary storage is linear in faces and corners. The edge scan sorts in
/// place and needs neither a mesh nor a converted copy of the index buffer.
///
/// ```
/// use exedra_mesh::repair_indexed_winding;
///
/// let mut faces = [[0_i32, 1, 2], [0, 1, 3]];
/// let mut uv_indices = [[4, 5, 6], [7, 8, 9]];
/// let repair = repair_indexed_winding(faces.iter(), 4)?;
/// assert_eq!(repair.flipped_faces(), &[1]);
/// for &face in repair.flipped_faces() {
///     faces[face][1..].reverse();
///     uv_indices[face][1..].reverse();
/// }
/// assert_eq!(faces[1], [0, 3, 1]);
/// assert_eq!(uv_indices[1], [7, 9, 8]);
/// assert!(repair_indexed_winding(faces.iter(), 4)?.flipped_faces().is_empty());
/// # Ok::<(), exedra_mesh::IndexedWindingError>(())
/// ```
///
/// # Errors
///
/// Loop length, indices and identical edge endpoints are checked in input
/// order. Each corner index is checked before the edge that ends there.
/// Repeated edges, non-manifold edges, and conflicting constraints are then
/// checked in lexicographic order of sorted endpoint pairs. A repeated edge
/// within one face takes precedence over non-manifold use of that edge.
/// Returns a complete correction only when all checks pass.
pub fn repair_indexed_winding<I: Copy + Into<i64>>(
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
    vertex_count: usize,
) -> Result<IndexedWinding, IndexedWindingError> {
    let mut loops = face_loops.into_iter().peekable();
    let (count, corners) = crate::partition::loop_capacities(&mut loops);
    let mut faces = Vec::with_capacity(count);
    let mut edges = Vec::with_capacity(corners);
    for (face, input) in loops.enumerate() {
        let corners = input.as_ref();
        if corners.len() < 3 {
            return Err(IndexedWindingError::TooFewCorners {
                face,
                corner_count: corners.len(),
            });
        }
        visit_loop(
            corners,
            face,
            PartitionIndices::Original(vertex_count),
            |e| IndexedWindingError::InvalidIndex {
                source: SourceCorner {
                    face: e.face,
                    corner: e.corner,
                },
                index: e.index,
                vertex_count: e.vertex_count,
            },
            |edge| {
                if edge.from == edge.to {
                    return Err(IndexedWindingError::SelfEdge {
                        source: edge.source,
                        index: edge.from,
                    });
                }
                edges.push(edge);
                Ok(())
            },
        )?;
        faces.push(Face::new(face));
    }

    constrain_faces(&mut edges, &mut faces)?;
    drop(edges);
    Ok(IndexedWinding {
        flipped_faces: minimum_flips(&mut faces),
    })
}

fn constrain_faces(
    edges: &mut [IndexedEdgeUse],
    faces: &mut [Face],
) -> Result<(), IndexedWindingError> {
    sort_edges(edges);
    for uses in groups(edges) {
        let [first, second, ..] = uses else { continue };
        let endpoints = first.endpoints();
        if let Some(pair) = repeated(uses) {
            return Err(IndexedWindingError::RepeatedEdge {
                endpoints,
                uses: pair,
            });
        }
        if let Some(third) = uses.get(2) {
            return Err(IndexedWindingError::NonManifoldEdge {
                endpoints,
                uses: [first.source, second.source, third.source],
                count: uses.len(),
            });
        }
        let relative_flip = first.from == second.from;
        if !Face::join(faces, first.source.face, second.source.face, relative_flip) {
            return Err(IndexedWindingError::OrientationConflict {
                endpoints,
                uses: [first.source, second.source],
            });
        }
    }
    Ok(())
}

#[derive(Clone, Copy)]
struct Face {
    parent: usize,
    // Component size when joining faces, then the balance of winding choices.
    weight: isize,
    reversed: bool,
}

impl Face {
    fn new(face: usize) -> Self {
        Self {
            parent: face,
            weight: 1,
            reversed: false,
        }
    }

    fn root(faces: &mut [Self], face: usize) -> (usize, bool) {
        let link = faces[face];
        if link.parent == face {
            return (face, false);
        }
        // Join by size keeps depth logarithmic even before compression.
        let (root, reversed) = Self::root(faces, link.parent);
        faces[face].parent = root;
        faces[face].reversed = link.reversed ^ reversed;
        (root, faces[face].reversed)
    }

    fn join(faces: &mut [Self], a: usize, b: usize, reverse: bool) -> bool {
        let (mut a, reverse_a) = Self::root(faces, a);
        let (mut b, reverse_b) = Self::root(faces, b);
        let reverse_roots = reverse ^ reverse_a ^ reverse_b;
        if a == b {
            return !reverse_roots;
        }
        if faces[a].weight < faces[b].weight {
            core::mem::swap(&mut a, &mut b);
        }
        faces[b].parent = a;
        faces[b].reversed = reverse_roots;
        faces[a].weight += faces[b].weight;
        true
    }
}

// Compress the forest and compute the signed balance of the two choices.
fn balance_faces(faces: &mut [Face]) {
    for face in faces.iter_mut() {
        face.weight = 0;
    }
    for face in 0..faces.len() {
        let (root, reversed) = Face::root(faces, face);
        faces[root].weight += if reversed { -1 } else { 1 };
    }
}

/// Visit in source order so a tie keeps the first face as authored.
fn should_flip(faces: &mut [Face], face: usize) -> bool {
    let link = faces[face];
    let balance = &mut faces[link.parent].weight;
    if *balance == 0 {
        *balance = if link.reversed { -1 } else { 1 };
    }
    link.reversed != (*balance < 0)
}

fn minimum_flips(faces: &mut [Face]) -> Vec<usize> {
    balance_faces(faces);
    let mut flipped = Vec::new();
    for face in 0..faces.len() {
        if should_flip(faces, face) {
            flipped.push(face);
        }
    }
    flipped
}

#[cfg(test)]
mod tests;
