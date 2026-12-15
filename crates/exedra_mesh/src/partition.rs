// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec;
use alloc::vec::Vec;
use hashbrown::HashMap;

/// How [`partition_faces`] interprets source vertex indices for edge comparisons.
#[derive(Clone, Copy, Debug)]
pub enum PartitionIndices<'a> {
    /// Match original indices. Supply the number of source vertices for bounds checking.
    Original(usize),
    /// Look up each source index in this slice, e.g. [`crate::WeldedPositions::remap`].
    ///
    /// Its length is the source vertex count. Values are equality labels and
    /// need not be dense or index into the original positions.
    Remapped(&'a [u32]),
}

/// First out-of-bounds corner encountered by [`partition_faces`] in source order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PartitionError {
    /// Original face offset.
    pub face: usize,
    /// Local offset within the original face loop.
    pub corner: usize,
    /// Offending source vertex index, before any remapping.
    pub index: u32,
    /// Number of available source vertices or remap entries.
    pub vertex_count: usize,
}

impl core::fmt::Display for PartitionError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "face {} corner {} references vertex {} with only {} vertices",
            self.face, self.corner, self.index, self.vertex_count
        )
    }
}

impl core::error::Error for PartitionError {}

/// Edge-connected components as one permutation of the original face offsets
/// and one table of component boundaries. Every input face occurs exactly once.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FacePartition {
    faces: Vec<usize>,
    offsets: Vec<usize>,
}

impl FacePartition {
    /// Components in increasing order of first source face. Each slice holds
    /// the component's source face offsets in ascending order.
    ///
    /// Use `.len()` for the component count or `.nth(i)` to select component `i`.
    pub fn components(&self) -> impl ExactSizeIterator<Item = &[usize]> + '_ {
        self.offsets.windows(2).map(|w| &self.faces[w[0]..w[1]])
    }
}

/// Groups indexed face loops by shared undirected boundary edges, including
/// the closing edge. Accepts borrowed triangles, polygon slices or an iterator
/// of loops. Face offsets refer to input iteration order.
///
/// A shared vertex alone never connects faces. All faces on the same edge
/// connect regardless of winding or multiplicity. After optional remapping,
/// a face with fewer than three distinct indices forms its own component.
/// Other loops contribute all edges with unequal endpoints, even if repeated.
/// This is purely combinatorial. Collinearity, crossings and other geometric
/// degeneracies are not tested.
///
/// Every source corner is bounds checked, even on isolated faces. The first
/// invalid reference returns [`PartitionError`] without a partial result.
/// Temporary storage scales with faces and distinct edges. No adjacency lists
/// or per-component meshes are built.
///
/// Use the returned offsets to read original loops and per-face data. Corner
/// order and vertex indices stay intact even across welded seams.
///
/// ```
/// use exedra_mesh::{PartitionIndices, partition_faces, weld_positions};
///
/// let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.],
///               [1., 0., 0.], [0., 0.001, 0.], [1., -1., 0.]];
/// let triangles: &[[u32; 3]] = &[[0, 1, 2], [3, 4, 5]];
/// let original = partition_faces(triangles, PartitionIndices::Original(points.len()))?;
/// assert_eq!(original.components().len(), 2);
///
/// let weld = weld_positions(&points, 0.01)?;
/// let joined = partition_faces(triangles, PartitionIndices::Remapped(weld.remap()))?;
/// let faces = joined.components().next().unwrap();
/// assert_eq!(faces, &[0, 1]);
/// // Read corner zero of the second face using its original vertex and UV indices.
/// let uv_indices = [[0, 1, 2], [7, 8, 9]];
/// let face = faces[1];
/// assert_eq!((triangles[face][0], uv_indices[face][0]), (3, 7));
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
pub fn partition_faces(
    face_loops: impl IntoIterator<Item = impl AsRef<[u32]>>,
    indices: PartitionIndices<'_>,
) -> Result<FacePartition, PartitionError> {
    let vertex_count = match indices {
        PartitionIndices::Original(count) => count,
        PartitionIndices::Remapped(map) => map.len(),
    };
    let label = |&index: &u32| match indices {
        PartitionIndices::Original(_) => index,
        PartitionIndices::Remapped(map) => map[index as usize],
    };

    let loops = face_loops.into_iter();
    let mut parents = Vec::with_capacity(loops.size_hint().0);
    let mut edges = HashMap::new();
    for (face, input) in loops.enumerate() {
        let corners = input.as_ref();
        if let Some(corner) = corners.iter().position(|&i| i as usize >= vertex_count) {
            return Err(PartitionError {
                face,
                corner,
                index: corners[corner],
                vertex_count,
            });
        }
        parents.push(face);
        let vertices = corners.iter().map(label);
        if !has_three_distinct(vertices.clone()) {
            continue;
        }

        // One incident face per edge suffices, including at non-manifold edges.
        let mut prev = label(&corners[corners.len() - 1]);
        for next in vertices {
            if prev != next {
                let edge = (prev.min(next), prev.max(next));
                let other = *edges.entry(edge).or_insert(face);
                if other != face {
                    let a = root(&mut parents, face);
                    let b = root(&mut parents, other);
                    parents[a.max(b)] = a.min(b);
                }
            }
            prev = next;
        }
    }
    drop(edges);
    Ok(group_faces(parents))
}

fn has_three_distinct(mut vertices: impl Iterator<Item = u32>) -> bool {
    let Some(first) = vertices.next() else {
        return false;
    };
    let Some(second) = vertices.find(|&i| i != first) else {
        return false;
    };
    vertices.any(|i| i != first && i != second)
}

fn root(parents: &mut [usize], mut face: usize) -> usize {
    while parents[face] != face {
        parents[face] = parents[parents[face]];
        face = parents[face];
    }
    face
}

fn group_faces(mut parents: Vec<usize>) -> FacePartition {
    // Union always links to an earlier face. By the time we visit a child,
    // its parent's slot already holds the dense component index.
    let mut offsets = Vec::new();
    for face in 0..parents.len() {
        let parent = parents[face];
        let component = if parent == face {
            offsets.push(0);
            offsets.len() - 1
        } else {
            parents[parent]
        };
        parents[face] = component;
        offsets[component] += 1;
    }

    // Convert counts to ends, then scatter backwards to leave start offsets.
    for i in 1..offsets.len() {
        offsets[i] += offsets[i - 1];
    }
    let mut faces = vec![0; parents.len()];
    for (face, component) in parents.into_iter().enumerate().rev() {
        offsets[component] -= 1;
        faces[offsets[component]] = face;
    }
    offsets.push(faces.len());
    FacePartition { faces, offsets }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::weld_positions;

    #[test]
    fn welded_edge_preserves_original_face_and_corner_data() {
        let positions = [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [1.001, 0., 0.],
            [0., 0.001, 0.],
            [1., -1., 0.],
        ];
        let triangles: &[[u32; 3]] = &[[0, 1, 2], [3, 4, 5]];
        let original =
            partition_faces(triangles, PartitionIndices::Original(positions.len())).unwrap();
        assert_eq!(original.components().len(), 2);
        let weld = weld_positions(&positions, 0.01).unwrap();
        let welded = partition_faces(triangles, PartitionIndices::Remapped(weld.remap())).unwrap();
        assert!(
            welded.components().eq([&[0, 1][..]]),
            "the welded edge joins both triangles"
        );
        let uv_indices = [[6, 8, 1], [9, 4, 2]];
        let source: Vec<_> = welded
            .components()
            .flatten()
            .map(|&face| {
                let vertex = triangles[face][0];
                (positions[vertex as usize], uv_indices[face][0])
            })
            .collect();
        assert_eq!(source, [(positions[0], 6), (positions[3], 9)]);
    }

    #[test]
    fn welding_can_collapse_a_triangle_without_losing_its_face() {
        let points = [[0.; 3], [0.001, 0., 0.], [1., 0., 0.], [0., 1., 0.]];
        let triangles = [[0, 1, 2], [0, 2, 3]];
        let original =
            partition_faces(triangles, PartitionIndices::Original(points.len())).unwrap();
        assert_eq!(original.components().len(), 1);
        let weld = weld_positions(&points, 0.01).unwrap();
        let split = partition_faces(triangles, PartitionIndices::Remapped(weld.remap())).unwrap();
        assert_eq!(split.components().collect::<Vec<_>>(), [&[0][..], &[1]]);
    }

    #[test]
    fn point_contact_is_separate_and_a_late_bridge_preserves_order() {
        let loops: &[&[u32]] = &[
            &[0, 1, 2, 3],
            &[0, 8, 9],
            &[4, 5, 6],
            &[9, 8, 10, 11, 12],
            &[3, 0, 4, 5],
        ];
        let partition = partition_faces(loops, PartitionIndices::Original(13)).unwrap();
        // Face 4 joins faces 2 and 0 through the closing edge of face 0.
        assert_eq!(
            partition.components().collect::<Vec<_>>(),
            [&[0, 2, 4][..], &[1, 3]]
        );
    }

    #[test]
    fn any_number_of_faces_can_share_an_edge_in_either_direction() {
        let triangles = [[0, 1, 2], [0, 1, 3], [1, 0, 4], [0, 1, 2]];
        let partition = partition_faces(triangles, PartitionIndices::Original(5)).unwrap();
        assert_eq!(
            partition.components().collect::<Vec<_>>(),
            [&[0, 1, 2, 3][..]]
        );
    }

    #[test]
    fn degenerate_faces_survive_without_joining_neighbors() {
        let loops: &[&[u32]] = &[
            &[0, 1, 2],
            &[0, 1, 3],
            &[1, 1, 0, 4, 1],
            &[],
            &[1],
            &[0, 1],
            &[0, 1, 0, 1],
        ];
        let labels = [u32::MAX, 8, 7, 8, 9];
        let partition = partition_faces(loops, PartitionIndices::Remapped(&labels)).unwrap();
        assert_eq!(
            partition.components().collect::<Vec<_>>(),
            [&[0, 2][..], &[1], &[3], &[4], &[5], &[6]]
        );
    }

    #[test]
    fn empty_input_and_out_of_range_indices() {
        let empty: &[[u32; 3]] = &[];
        assert_eq!(
            partition_faces(empty, PartitionIndices::Original(0))
                .unwrap()
                .components()
                .len(),
            0
        );
        let loops: &[&[u32]] = &[&[2, 1, 0], &[0, 4], &[5]];
        for indices in [
            PartitionIndices::Original(3),
            PartitionIndices::Remapped(&[0, 0, 1]),
        ] {
            assert_eq!(
                partition_faces(loops, indices).unwrap_err(),
                PartitionError {
                    face: 1,
                    corner: 1,
                    index: 4,
                    vertex_count: 3
                }
            );
        }
    }

    #[test]
    fn many_interleaved_islands_are_in_first_face_order() {
        let count = 10_000;
        let triangles = (0..count).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]);
        let loops = triangles.clone().chain(triangles.rev());
        let partition =
            partition_faces(loops, PartitionIndices::Original(3 * count as usize)).unwrap();
        assert_eq!(partition.components().len(), count as usize);
        for (i, component) in partition.components().enumerate() {
            assert_eq!(component, [i, 2 * count as usize - 1 - i]);
        }
    }
}
