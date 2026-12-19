// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec;
use alloc::vec::Vec;
use core::ops::Range;

use super::{IndexedEdgeUse, IndexedEdges};
use crate::SourceCorner;
use crate::partition::{label_components, union};

#[derive(Clone, Debug, PartialEq, Eq)]
struct Fan {
    label: u32,
    range: Range<usize>,
}

/// Groups of incident source corners from [`IndexedEdges::vertex_fans`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedVertexFans {
    fans: Vec<Fan>,
    corners: Vec<SourceCorner>,
}

impl IndexedVertexFans {
    /// Visit referenced labels in ascending order without allocating.
    pub fn vertices(&self) -> impl Iterator<Item = VertexFans<'_>> {
        self.fans
            .chunk_by(|a, b| a.label == b.label)
            .map(|fans| VertexFans {
                label: fans[0].label,
                fans,
                corners: &self.corners,
            })
    }
}

/// Incident fans of one original vertex or remapped label.
#[derive(Clone, Copy)]
pub struct VertexFans<'a> {
    /// Vertex label after optional remapping.
    pub label: u32,
    fans: &'a [Fan],
    corners: &'a [SourceCorner],
}

impl core::fmt::Debug for VertexFans<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("VertexFans")
            .field("label", &self.label)
            .field("fan_count", &self.fans.len())
            .finish_non_exhaustive()
    }
}

impl<'a> VertexFans<'a> {
    /// Fans ordered by first source corner. Within each fan the corners
    /// are in source face and local corner order, independent of winding.
    /// This order does not describe a circular walk around the vertex.
    pub fn fans(self) -> impl ExactSizeIterator<Item = &'a [SourceCorner]> + 'a {
        let corners = self.corners;
        self.fans.iter().map(move |fan| &corners[fan.range.clone()])
    }
}

impl IndexedEdges {
    /// Flatten each loop and link each fan to its earliest source corner.
    pub(super) fn fan_links(&self) -> (Vec<usize>, Vec<usize>) {
        // Each outgoing use identifies one corner. Recover the loop boundaries
        // so the incoming endpoint can wrap around to corner zero.
        let mut offsets = vec![0; self.face_count() + 1];
        for edge in &self.occurrences {
            offsets[edge.source.face + 1] += 1;
        }
        for i in 1..offsets.len() {
            offsets[i] += offsets[i - 1];
        }
        let endpoints = |edge: &IndexedEdgeUse| {
            let SourceCorner { face, corner } = edge.source;
            let a = offsets[face] + corner;
            let b = if a + 1 == offsets[face + 1] {
                offsets[face]
            } else {
                a + 1
            };
            if edge.from < edge.to { [a, b] } else { [b, a] }
        };
        let mut links: Vec<_> = (0..self.occurrences.len()).collect();
        for [a, b] in self.paired_edges() {
            let [lo, hi] = endpoints(a);
            let [other_lo, other_hi] = endpoints(b);
            union(&mut links, lo, other_lo);
            union(&mut links, hi, other_hi);
        }
        (offsets, links)
    }

    /// Find disconnected fans at each vertex, including bow ties within a
    /// single edge-connected component.
    ///
    /// Join incident corners across an edge only when two distinct faces
    /// each use it once. Either winding connects the matching endpoints.
    /// Boundary, collapsed, repeated and higher-incidence edges do not join
    /// corners. A face that visits the same label twice contributes two
    /// separate corners. Every source corner occurs once, including those
    /// of short loops. Unreferenced vertices are omitted.
    ///
    /// Several fans can indicate a point contact, an ambiguous edge or a
    /// seam joined by remapping. Check [`Self::edges`] for context. A single
    /// fan alone cannot certify manifoldness. No coordinates are examined.
    ///
    /// Additional storage is linear in faces and corners, independent of
    /// the largest vertex label. Sorting the fan records by label takes
    /// O(F log F) time for F fans and can use a temporary buffer.
    ///
    /// ```
    /// use exedra_mesh::{PartitionIndices, SourceCorner, inspect_indexed_edges};
    ///
    /// let loops = [[0, 1, 2], [2, 1, 3], [2, 3, 4], [4, 3, 0]];
    /// let report = inspect_indexed_edges(loops, PartitionIndices::Original(5))?;
    /// assert_eq!(report.winding_patches().patches().len(), 1);
    /// let result = report.vertex_fans();
    /// let mut split = result.vertices().filter(|v| v.fans().len() > 1);
    /// let vertex = split.next().unwrap();
    /// assert_eq!(vertex.label, 0);
    /// assert_eq!(vertex.fans().nth(1).unwrap(), &[SourceCorner { face: 3, corner: 2 }]);
    /// assert!(split.next().is_none());
    /// # Ok::<(), exedra_mesh::PartitionError>(())
    /// ```
    pub fn vertex_fans(&self) -> IndexedVertexFans {
        let (offsets, mut links) = self.fan_links();
        let sizes = label_components(&mut links);
        let mut start = 0;
        let mut fans: Vec<_> = sizes
            .into_iter()
            .map(|size| {
                let range = start..start;
                start += size;
                Fan { label: 0, range }
            })
            .collect();
        for edge in &self.occurrences {
            let SourceCorner { face, corner } = edge.source;
            fans[links[offsets[face] + corner]].label = edge.from;
        }

        let mut corners = vec![SourceCorner { face: 0, corner: 0 }; links.len()];
        for (face, bounds) in offsets.windows(2).enumerate() {
            for (corner, &id) in links[bounds[0]..bounds[1]].iter().enumerate() {
                let end = &mut fans[id].range.end;
                corners[*end] = SourceCorner { face, corner };
                *end += 1;
            }
        }
        drop(links);
        drop(offsets);
        // Dense fan IDs already follow source order. A stable sort preserves
        // it within each label and benefits from many equal labels.
        fans.sort_by_key(|fan| fan.label);
        IndexedVertexFans { fans, corners }
    }
}

#[cfg(test)]
mod tests;
