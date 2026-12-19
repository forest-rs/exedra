// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{IndexedEdgeKind, IndexedEdges};
use crate::SourceCorner;
use alloc::vec;
use alloc::vec::Vec;
use hashbrown::HashMap;

/// A replacement index buffer and the vertex rows to copy for a fan split.
///
/// Keep all original vertex rows, even unreferenced ones. Face counts, face
/// order and local corner order stay unchanged. Each appended row copies its
/// source position and any other vertex attributes chosen by the caller.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FanSplit {
    /// One vertex index per original corner, flattened in source order.
    pub indices: Vec<u32>,
    /// Original row to copy for each new vertex, in append order.
    /// Empty when every referenced vertex already has a single fan.
    pub appended_sources: Vec<u32>,
}

/// A fan split could not preserve the source vertex or edge correspondence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum FanSplitError {
    /// Inspect the original indices again. Remapped labels may alias different rows.
    RemappedIndices,
    /// A loop has fewer than three corners.
    ShortFace {
        /// Original face offset.
        face: usize,
    },
    /// An edge requires a pairing or cleanup decision before splitting.
    AmbiguousEdge {
        /// Collapsed, repeated or higher-incidence edge class.
        kind: IndexedEdgeKind,
        /// Original indices in ascending order.
        endpoints: [u32; 2],
        /// First outgoing source corner in this group.
        source: SourceCorner,
    },
    /// One face references a vertex more than once.
    RepeatedVertex {
        /// Later occurrence in the same face.
        source: SourceCorner,
        /// Original vertex row.
        vertex: u32,
    },
    /// Another vertex would exceed the index or addressable row range.
    VertexLimit {
        /// First corner needing the unrepresentable new row.
        source: SourceCorner,
    },
}

impl core::fmt::Display for FanSplitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::RemappedIndices => {
                f.write_str("inspect original vertex indices before splitting fans")
            }
            Self::ShortFace { face } => write!(f, "face {face} has fewer than three corners"),
            Self::AmbiguousEdge {
                kind,
                endpoints,
                source,
            } => write!(
                f,
                "cannot split across {kind:?} edge {endpoints:?} at {source:?}"
            ),
            Self::RepeatedVertex { source, vertex } => {
                write!(f, "vertex {vertex} occurs again at {source:?}")
            }
            Self::VertexLimit { source } => {
                write!(f, "cannot append another vertex for {source:?}")
            }
        }
    }
}

impl core::error::Error for FanSplitError {}

impl IndexedEdges {
    /// Split point contacts into distinct vertex rows without moving positions.
    ///
    /// Inspect with [`crate::PartitionIndices::Original`]. For each vertex, the
    /// fan containing its earliest source corner keeps the original index.
    /// Later fans each receive one new row, allocated in order of first source
    /// corner across all vertices. Fans use the same adjacency as [`Self::vertex_fans`],
    /// including shared edges with inconsistent winding. Each shared edge keeps
    /// both of its incident faces. No face or corner attributes need reordering.
    ///
    /// The input remains unchanged. Apply the result only to the source revision
    /// inspected. Rewelding coincident positions can undo the split. This operation
    /// does not repair winding, validate geometry or guarantee a valid solid.
    ///
    /// ```
    /// use exedra_mesh::{PartitionIndices, inspect_indexed_edges};
    /// let faces = [[0_i32,1,2], [3,4,0]];
    /// let mut colors = vec![11,22,33,44,55];
    /// let report = inspect_indexed_edges(faces, PartitionIndices::Original(colors.len()))?;
    /// let split = report.split_vertex_fans()?;
    /// for &row in &split.appended_sources {
    ///     colors.push(colors[row as usize]);
    /// }
    /// assert_eq!(split.indices, [0,1,2,3,4,5]);
    /// assert_eq!(colors[5], colors[0]);
    /// let after = inspect_indexed_edges(split.indices.chunks_exact(3), PartitionIndices::Original(colors.len()))?;
    /// assert!(after.vertex_fans().vertices().all(|v| v.fans().len() == 1));
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Rejects remapped labels, short faces, self edges, repeated or
    /// higher-incidence edges, repeated vertices within a polygon and vertex
    /// index overflow. No partial edit is returned.
    pub fn split_vertex_fans(&self) -> Result<FanSplit, FanSplitError> {
        use FanSplitError as Error;
        let count = self.original_vertex_count.ok_or(Error::RemappedIndices)?;
        if let Some(&face) = self.short_faces().first() {
            return Err(Error::ShortFace { face });
        }
        for edge in self.edges() {
            if matches!(
                edge.kind,
                IndexedEdgeKind::SelfEdge
                    | IndexedEdgeKind::Repeated
                    | IndexedEdgeKind::NonManifold
            ) {
                return Err(Error::AmbiguousEdge {
                    kind: edge.kind,
                    endpoints: edge.endpoints,
                    source: edge.uses[0].source,
                });
            }
        }
        let (offsets, links) = self.fan_links();
        let mut indices = vec![0; links.len()];
        let mut highest = 0;
        for edge in &self.occurrences {
            highest = highest.max(edge.from as usize);
            indices[offsets[edge.source.face] + edge.source.corner] = edge.from;
        }
        // Track the last face using each row. Bound dense storage by the
        // number of corners, independent of unused high-numbered rows.
        let mut dense = if highest < indices.len() {
            vec![usize::MAX; highest + 1]
        } else {
            Vec::new()
        };
        let mut sparse = HashMap::new();
        let mut appended_sources = Vec::new();
        for (face, bounds) in offsets.windows(2).enumerate() {
            for i in bounds[0]..bounds[1] {
                let vertex = indices[i];
                let source = SourceCorner {
                    face,
                    corner: i - bounds[0],
                };
                let previous = if dense.is_empty() {
                    sparse.insert(vertex, face).unwrap_or(usize::MAX)
                } else {
                    core::mem::replace(&mut dense[vertex as usize], face)
                };
                if previous == face {
                    return Err(Error::RepeatedVertex { source, vertex });
                }
                // Union links point to earlier corners. Their output indices
                // already encode the final row, even along a chain of links.
                if links[i] != i {
                    indices[i] = indices[links[i]];
                } else if previous != usize::MAX {
                    let row = count
                        .checked_add(appended_sources.len())
                        .filter(|&row| row < usize::MAX)
                        .and_then(|row| u32::try_from(row).ok())
                        .ok_or(Error::VertexLimit { source })?;
                    appended_sources.push(vertex);
                    indices[i] = row;
                }
            }
        }
        Ok(FanSplit {
            indices,
            appended_sources,
        })
    }
}

#[cfg(test)]
mod tests;
