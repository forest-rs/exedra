// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Edge occurrences in indexed polygon loops, including malformed boundaries.

use crate::{PartitionError, PartitionIndices, SourceCorner};
use alloc::vec::Vec;

mod boundary;
mod facts;
mod fans;
mod split;
pub use boundary::{BoundaryEndpoint, IndexedBoundaryPath, IndexedBoundaryPaths};
pub use facts::{IndexedMeshFacts, indexed_mesh_facts};
pub use fans::{IndexedVertexFans, VertexFans};
pub use split::{FanSplit, FanSplitError};

/// One directed use of an edge. Endpoints are labels after optional remapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexedEdgeUse {
    /// Label at the outgoing corner.
    pub from: u32,
    /// Label at the next corner, wrapping to zero for the closing edge.
    pub to: u32,
    /// Original face and local outgoing corner, before any remapping.
    pub source: SourceCorner,
}

impl IndexedEdgeUse {
    pub(crate) fn endpoints(&self) -> [u32; 2] {
        [self.from.min(self.to), self.from.max(self.to)]
    }
}

pub(crate) fn sort_edges(edges: &mut [IndexedEdgeUse]) {
    edges.sort_unstable_by_key(|e| (e.endpoints(), e.source.face, e.source.corner));
}

pub(crate) fn groups(edges: &[IndexedEdgeUse]) -> impl Iterator<Item = &[IndexedEdgeUse]> {
    edges.chunk_by(|a, b| a.endpoints() == b.endpoints())
}

pub(crate) fn repeated(uses: &[IndexedEdgeUse]) -> Option<[SourceCorner; 2]> {
    uses.windows(2)
        .find(|pair| pair[0].source.face == pair[1].source.face)
        .map(|pair| [pair[0].source, pair[1].source])
}

/// Visit outgoing edges in source order, checking indices before label lookup.
/// The closing edge reuses the first validated label.
pub(crate) fn visit_loop<I: Copy + Into<i64>, E>(
    corners: &[I],
    face: usize,
    indices: PartitionIndices<'_>,
    invalid: impl Fn(PartitionError) -> E,
    mut visit: impl FnMut(IndexedEdgeUse) -> Result<(), E>,
) -> Result<(), E> {
    let vertex_count = match indices {
        PartitionIndices::Original(n) => n,
        PartitionIndices::Remapped(labels) => labels.len(),
    };
    let label = |corner: usize, value: I| {
        let index = value.into();
        let i = u32::try_from(index)
            .ok()
            .filter(|&i| usize::try_from(i).is_ok_and(|i| i < vertex_count))
            .ok_or_else(|| {
                invalid(PartitionError {
                    face,
                    corner,
                    index,
                    vertex_count,
                })
            })?;
        Ok(match indices {
            PartitionIndices::Original(_) => i,
            PartitionIndices::Remapped(labels) => labels[i as usize],
        })
    };
    let Some((&start, rest)) = corners.split_first() else {
        return Ok(());
    };
    let first = label(0, start)?;
    let mut from = first;
    for (corner, &raw) in rest.iter().enumerate() {
        let to = label(corner + 1, raw)?;
        visit(IndexedEdgeUse {
            from,
            to,
            source: SourceCorner { face, corner },
        })?;
        from = to;
    }
    visit(IndexedEdgeUse {
        from,
        to: first,
        source: SourceCorner {
            face,
            corner: rest.len(),
        },
    })
}

/// Incidence of one undirected pair of endpoint labels.
///
/// These categories are disjoint. A self edge takes precedence over all
/// other cases, followed by repeated use within a face. The full use list
/// remains available even when multiple conditions hold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IndexedEdgeKind {
    /// The two labels coincide, possibly because of remapping.
    SelfEdge,
    /// At least one face uses this non-self edge more than once.
    Repeated,
    /// A single use. This can be intentional on an open surface.
    Boundary,
    /// Two different faces traverse this edge in opposite directions.
    Opposite,
    /// Two different faces traverse this edge in the same direction.
    SameDirection,
    /// Three or more faces use the edge once each.
    NonManifold,
}

/// An undirected edge with all its original outgoing corners.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexedEdge<'a> {
    /// Endpoint labels in ascending order, after any remapping.
    pub endpoints: [u32; 2],
    /// Classification using the precedence in [`IndexedEdgeKind`].
    pub kind: IndexedEdgeKind,
    /// Nonempty list ordered by source face, then local corner.
    pub uses: &'a [IndexedEdgeUse],
}

/// Counts of distinct undirected label pairs, one category per pair.
/// A self edge used by several faces contributes one to `self_edges`.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexedEdgeCounts {
    /// Pairs with equal labels.
    pub self_edges: usize,
    /// Non-self pairs used repeatedly by the same face.
    pub repeated: usize,
    /// Non-self pairs used once.
    pub boundary: usize,
    /// Oppositely directed pairs of uses by distinct faces.
    pub opposite: usize,
    /// Equally directed pairs of uses by distinct faces.
    pub same_direction: usize,
    /// Pairs used once each by more than two faces.
    pub non_manifold: usize,
}

/// Source occurrences grouped by undirected endpoint labels.
/// Use [`Self::counts`] for a summary and [`Self::edges`] to select witnesses.
/// Equality includes the original vertex count for original-index reports.
/// Remapped reports identify connectivity only and cannot be split directly.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedEdges {
    occurrences: Vec<IndexedEdgeUse>,
    faces: usize,
    short: Vec<usize>,
    original_vertex_count: Option<usize>,
}

impl IndexedEdges {
    /// Number of input faces, including empty loops.
    pub fn face_count(&self) -> usize {
        self.faces
    }

    /// Original offsets of loops with fewer than three source corners.
    /// Remapping does not change loop lengths.
    pub fn short_faces(&self) -> &[usize] {
        &self.short
    }

    /// Visit every pair once in lexicographic order, without allocating.
    /// A fresh iterator sees all uses even after a bounded preview.
    pub fn edges(&self) -> impl Iterator<Item = IndexedEdge<'_>> {
        groups(&self.occurrences).map(|uses| {
            let endpoints = uses[0].endpoints();
            let kind = match uses {
                _ if endpoints[0] == endpoints[1] => IndexedEdgeKind::SelfEdge,
                [_] => IndexedEdgeKind::Boundary,
                _ if repeated(uses).is_some() => IndexedEdgeKind::Repeated,
                [a, b] if a.from == b.from => IndexedEdgeKind::SameDirection,
                [_, _] => IndexedEdgeKind::Opposite,
                _ => IndexedEdgeKind::NonManifold,
            };
            IndexedEdge {
                endpoints,
                kind,
                uses,
            }
        })
    }

    /// Unambiguous links between two distinct faces, in edge order.
    pub(crate) fn paired_edges(&self) -> impl Iterator<Item = [&IndexedEdgeUse; 2]> {
        self.edges().filter_map(|edge| match edge.kind {
            IndexedEdgeKind::SameDirection | IndexedEdgeKind::Opposite => {
                Some([&edge.uses[0], &edge.uses[1]])
            }
            _ => None,
        })
    }

    /// Count all edge classes in one linear pass without allocating.
    pub fn counts(&self) -> IndexedEdgeCounts {
        let mut counts = IndexedEdgeCounts::default();
        for edge in self.edges() {
            match edge.kind {
                IndexedEdgeKind::SelfEdge => counts.self_edges += 1,
                IndexedEdgeKind::Repeated => counts.repeated += 1,
                IndexedEdgeKind::Boundary => counts.boundary += 1,
                IndexedEdgeKind::Opposite => counts.opposite += 1,
                IndexedEdgeKind::SameDirection => counts.same_direction += 1,
                IndexedEdgeKind::NonManifold => counts.non_manifold += 1,
            }
        }
        counts
    }
}

/// Inspect all edge uses in borrowed polygon loops before constructing a mesh.
///
/// Accepts signed or unsigned indices, as in [`crate::partition_faces`]. Every
/// corner contributes its outgoing edge, including the closing edge. Empty
/// loops contribute no edges. Singletons, two-corner loops, collapsed edges
/// and repeated uses remain inspectable. Remapped labels can be sparse.
///
/// The result owns one record per corner and one offset per short loop.
/// Sorting takes O(C log C) time for C corners. Limiting a selection with
/// `take` bounds the selection only. No coordinates are examined. Even if
/// every pair has opposite uses, the surface may have disconnected vertex
/// fans, coincident faces or self-intersections.
///
/// ```
/// use exedra_mesh::{IndexedEdgeKind, PartitionIndices, inspect_indexed_edges};
///
/// let loops = [[0_i32, 1, 2], [0, 1, 3]];
/// let report = inspect_indexed_edges(loops, PartitionIndices::Original(4))?;
/// assert_eq!(report.counts().boundary, 4);
/// let mut conflicts = report.edges().filter(|e| e.kind == IndexedEdgeKind::SameDirection);
/// let first = conflicts.next().unwrap();
/// assert_eq!(first.endpoints, [0, 1]);
/// assert_eq!(first.uses[1].source.face, 1);
/// assert_eq!(first.uses[1].source.corner, 0);
/// # Ok::<(), exedra_mesh::PartitionError>(())
/// ```
///
/// # Errors
///
/// [`PartitionError`] identifies the first negative, out-of-range or wider
/// than `u32` source index, before remapping. No partial result is returned.
pub fn inspect_indexed_edges<I: Copy + Into<i64>>(
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
    indices: PartitionIndices<'_>,
) -> Result<IndexedEdges, PartitionError> {
    let mut loops = face_loops.into_iter().peekable();
    let (_, corners) = crate::partition::loop_capacities(&mut loops);
    let mut occurrences = Vec::with_capacity(corners);
    let mut faces = 0;
    let mut short = Vec::new();
    for (face, input) in loops.enumerate() {
        let items = input.as_ref();
        if items.len() < 3 {
            short.push(face);
        }
        visit_loop(items, face, indices, core::convert::identity, |edge| {
            occurrences.push(edge);
            Ok(())
        })?;
        faces += 1;
    }
    sort_edges(&mut occurrences);
    Ok(IndexedEdges {
        occurrences,
        faces,
        short,
        original_vertex_count: match indices {
            PartitionIndices::Original(count) => Some(count),
            PartitionIndices::Remapped(_) => None,
        },
    })
}

#[cfg(test)]
mod tests;
