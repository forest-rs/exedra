// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{IndexedEdgeCounts, inspect_indexed_edges};
use crate::{DuplicateFace, PartitionError, PartitionIndices, duplicates::visit_duplicates};
use alloc::vec::Vec;

/// Measurements of indexed topology, with bounded source evidence.
///
/// Counts can overlap. For example, two opposite copies of a triangle
/// contribute one reversed duplicate and three opposite edge pairs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct IndexedMeshFacts {
    /// Supplied source point count, including unused points, before remapping.
    pub points: usize,
    /// All input loops, including empty ones.
    pub faces: usize,
    /// Total input corners.
    pub corners: usize,
    /// Loops shorter than three corners.
    pub short_faces: usize,
    /// Other loops containing a repeated label. Like short faces, these
    /// are excluded from duplicate matching but contribute edge uses.
    pub repeated_vertex_faces: usize,
    /// Counts of distinct undirected label pairs, classified by use.
    pub edges: IndexedEdgeCounts,
    /// Labels with more than one disconnected fan, counted once per label.
    /// Ambiguous edges separate fans even if a split would be refused.
    pub split_vertices: usize,
    /// Smallest such label, in the supplied connectivity space.
    pub first_split_vertex: Option<u32>,
    /// Later occurrences of complete loops, in either direction.
    pub duplicate_faces: usize,
    /// Subset of duplicates reversed relative to their first occurrence.
    pub reversed_duplicates: usize,
    /// First later occurrence in source order, with its matching corner.
    pub first_duplicate: Option<DuplicateFace>,
}

/// Measures polygon connectivity without building a mesh or selecting repairs.
///
/// Borrow a slice or provide a replayable iterator. Its clone must yield
/// identical loops in identical order. Two passes keep the scratch space for
/// [`crate::duplicate_faces`] separate from [`inspect_indexed_edges`]. Work
/// storage scales with faces and corners. The return value has fixed size.
///
/// Counts describe the supplied labels. An open boundary can be intentional,
/// and a split vertex count alone cannot establish that a repair is safe.
/// This does not check positions, surface intersections or outward winding.
///
/// ```
/// use exedra_mesh::{PartitionIndices, indexed_mesh_facts};
/// let faces = [[0, 1, 2], [1, 2, 0], [2, 1, 0]];
/// let facts = indexed_mesh_facts(&faces, PartitionIndices::Original(3))?;
/// assert_eq!(facts.duplicate_faces, 2);
/// assert_eq!(facts.reversed_duplicates, 1);
/// assert_eq!(facts.first_duplicate.unwrap().face, 1);
/// # Ok::<(), exedra_mesh::PartitionError>(())
/// ```
///
/// # Errors
///
/// Returns the first invalid source index before remapping. No partial
/// measurements are returned.
pub fn indexed_mesh_facts<I: Copy + Into<i64>>(
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>, IntoIter: Clone>,
    indices: PartitionIndices<'_>,
) -> Result<IndexedMeshFacts, PartitionError> {
    let loops = face_loops.into_iter();
    let mut duplicate_faces = 0;
    let mut reversed_duplicates = 0;
    let mut first_duplicate = None;
    let repeated_vertex_faces = visit_duplicates(loops.clone(), indices, |hit| {
        duplicate_faces += 1;
        reversed_duplicates += usize::from(hit.reversed);
        first_duplicate.get_or_insert(hit);
    })?;
    let survey = inspect_indexed_edges(loops, indices)?;
    let (offsets, links) = survey.fan_links();
    // Each root represents one fan. Sorting just the root labels avoids
    // constructing a source-corner list for every fan in a counts-only pass.
    let mut roots = Vec::new();
    for edge in &survey.occurrences {
        let id = offsets[edge.source.face] + edge.source.corner;
        if links[id] == id {
            roots.push(edge.from);
        }
    }
    drop(links);
    drop(offsets);
    roots.sort_unstable();
    let mut split = roots
        .chunk_by(|a, b| a == b)
        .filter(|group| group.len() > 1);
    let first_split_vertex = split.next().map(|group| group[0]);
    Ok(IndexedMeshFacts {
        points: match indices {
            PartitionIndices::Original(n) => n,
            PartitionIndices::Remapped(labels) => labels.len(),
        },
        faces: survey.face_count(),
        corners: survey.occurrences.len(),
        short_faces: survey.short_faces().len(),
        repeated_vertex_faces,
        edges: survey.counts(),
        split_vertices: usize::from(first_split_vertex.is_some()) + split.count(),
        first_split_vertex,
        duplicate_faces,
        reversed_duplicates,
        first_duplicate,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{PartitionIndices::*, duplicate_faces};

    #[test]
    fn skipped_loops_and_invalid_indices_are_distinguishable() {
        let loops: &[&[i32]] = &[&[], &[1], &[1, 2], &[0, 1, 1], &[0, 1, 2], &[2, 1, 0]];
        let facts = indexed_mesh_facts(loops, Original(6)).unwrap();
        assert_eq!((facts.points, facts.faces, facts.corners), (6, 6, 12));
        assert_eq!((facts.short_faces, facts.repeated_vertex_faces), (3, 1));
        assert_eq!((facts.duplicate_faces, facts.reversed_duplicates), (1, 1));
        assert_eq!(facts.first_duplicate.unwrap().face, 5);
        let err = indexed_mesh_facts([&[0, 1, 2][..], &[1, -1]], Original(3)).unwrap_err();
        assert_eq!((err.face, err.corner, err.index), (1, 1, -1));
    }

    #[test]
    fn totals_and_first_examples_match_full_reports() {
        let faces = [
            [0, 1, 2],
            [2, 1, 0],
            [0, 3, 4],
            [1, 2, 5],
            [2, 0, 1],
            [5, 4, 3],
            [1, 1, 2],
        ];
        for mask in 0..1 << faces.len() {
            let loops = faces
                .iter()
                .enumerate()
                .filter_map(|(i, f)| (mask & (1 << i) != 0).then_some(f));
            for indices in [Original(6), Remapped(&[u32::MAX, 2, 1, 1, 2, u32::MAX])] {
                let facts = indexed_mesh_facts(loops.clone(), indices).unwrap();
                let survey = inspect_indexed_edges(loops.clone(), indices).unwrap();
                let copies = duplicate_faces(loops.clone(), indices).unwrap();
                let fans = survey.vertex_fans();
                let labels: Vec<_> = fans
                    .vertices()
                    .filter(|v| v.fans().len() > 1)
                    .map(|v| v.label)
                    .collect();
                assert_eq!(facts.edges, survey.counts());
                assert_eq!(facts.split_vertices, labels.len());
                assert_eq!(facts.first_split_vertex, labels.first().copied());
                assert_eq!(facts.first_duplicate, copies.first().copied());
                assert_eq!(facts.duplicate_faces, copies.len());
                assert_eq!(
                    facts.reversed_duplicates,
                    copies.iter().filter(|d| d.reversed).count()
                );
            }
        }
    }
}
