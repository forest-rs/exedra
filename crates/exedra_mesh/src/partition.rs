// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec;
use alloc::vec::Vec;
use hashbrown::HashMap;

/// How [`partition_faces`], [`crate::inspect_indexed_edges`] and [`crate::duplicate_faces`] compare vertices.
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

/// First invalid source vertex index encountered while checking indexed face loops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PartitionError {
    /// Original face offset.
    pub face: usize,
    /// Local offset within the original face loop.
    pub corner: usize,
    /// Original source index, preserving negative values and the full `u32` range.
    pub index: i64,
    /// Number of available source vertices or remap entries.
    pub vertex_count: usize,
}

impl core::fmt::Display for PartitionError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "face {} corner {} has invalid vertex index {} ({} source vertices)",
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
/// Borrow `i32` or `u32` loops directly from existing geometry buffers. Formats
/// such as `OpenUSD` store vertex indices as signed integers. No converted copy
/// of the index buffer is needed. The storage type does not affect connectivity,
/// component order or source correspondence.
///
/// A shared vertex alone never connects faces. All faces on the same edge
/// connect regardless of winding or multiplicity. After optional remapping,
/// a face with fewer than three distinct indices forms its own component.
/// Other loops contribute all edges with unequal endpoints, even if repeated.
/// This is purely combinatorial. Collinearity, crossings and other geometric
/// degeneracies are not tested.
///
/// Before remapping, every source index must be non-negative, fit in `u32`
/// and be less than the source vertex count, even on isolated faces.
/// [`PartitionError`] reports the first invalid index with its original value,
/// face offset and local corner offset. No partial result is returned.
///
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
/// let triangles: &[[i32; 3]] = &[[0, 1, 2], [3, 4, 5]];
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
pub fn partition_faces<I: Copy + Into<i64>>(
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
    indices: PartitionIndices<'_>,
) -> Result<FacePartition, PartitionError> {
    let vertex_count = match indices {
        PartitionIndices::Original(count) => count,
        PartitionIndices::Remapped(map) => map.len(),
    };
    // Wider source types must still fit the internal u32 edge labels.
    let limit = u32::try_from(vertex_count).map_or(i64::from(u32::MAX) + 1, i64::from);
    let label = |&raw: &I| {
        let index = u32::try_from(raw.into()).expect("validated source index");
        match indices {
            PartitionIndices::Original(_) => index,
            PartitionIndices::Remapped(map) => map[index as usize],
        }
    };

    let loops = face_loops.into_iter();
    let mut parents = Vec::with_capacity(loops.size_hint().0);
    let mut edges = HashMap::new();
    for (face, input) in loops.enumerate() {
        let corners = input.as_ref();
        if let Some((corner, index)) = corners
            .iter()
            .copied()
            .map(Into::into)
            .enumerate()
            .find(|&(_, index)| !(0..limit).contains(&index))
        {
            return Err(PartitionError {
                face,
                corner,
                index,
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
                    union(&mut parents, face, other);
                }
            }
            prev = next;
        }
    }
    drop(edges);
    Ok(group_faces(parents))
}

/// Initial face and corner capacities for algorithms storing one edge per
/// corner. Estimate uniform triangle and quad buffers without letting a
/// single large first polygon determine storage for every other face.
pub(crate) fn loop_capacities<I>(
    loops: &mut core::iter::Peekable<impl Iterator<Item = impl AsRef<[I]>>>,
) -> (usize, usize) {
    let (count, Some(_)) = loops.size_hint() else {
        return (0, 0);
    };
    let width = loops.peek().map_or(0, |face| face.as_ref().len().min(4));
    // A finite iterator can still advertise more edges than fit in a Vec.
    // Skip the estimate so an early validation error can still be reported.
    if count > isize::MAX as usize / size_of::<crate::IndexedEdgeUse>() / width.max(1) {
        return (0, 0);
    }
    (count, count * width)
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

/// Link the later component to the earlier one, preserving source order.
pub(crate) fn union(parents: &mut [usize], a: usize, b: usize) {
    fn root(parents: &mut [usize], mut index: usize) -> usize {
        while parents[index] != index {
            parents[index] = parents[parents[index]];
            index = parents[index];
        }
        index
    }
    let a = root(parents, a);
    let b = root(parents, b);
    parents[a.max(b)] = a.min(b);
}

fn group_faces(mut parents: Vec<usize>) -> FacePartition {
    let sizes = label_components(&mut parents);
    scatter_faces(sizes, parents.into_iter())
}

/// Replace links from [`union`] with dense IDs in first-use order, returning
/// each component's size. Parents always precede their children.
pub(crate) fn label_components(parents: &mut [usize]) -> Vec<usize> {
    let mut sizes = Vec::new();
    for i in 0..parents.len() {
        let parent = parents[i];
        let component = if parent == i {
            sizes.push(0);
            sizes.len() - 1
        } else {
            parents[parent]
        };
        parents[i] = component;
        sizes[component] += 1;
    }
    sizes
}

/// Group dense component IDs in source order using the size of each component.
pub(crate) fn scatter_faces(
    mut offsets: Vec<usize>,
    components: impl ExactSizeIterator<Item = usize> + DoubleEndedIterator,
) -> FacePartition {
    // Convert counts to ends, then scatter backwards to leave start offsets.
    for i in 1..offsets.len() {
        offsets[i] += offsets[i - 1];
    }
    let mut faces = vec![0; components.len()];
    for (face, component) in components.enumerate().rev() {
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
    fn signed_and_unsigned_polygon_loops_have_identical_partitions() {
        let signed: &[&[i32]] = &[&[0, 1, 2, 3], &[4, 5, 6], &[3, 2, 7, 8, 9]];
        let unsigned: &[&[u32]] = &[&[0, 1, 2, 3], &[4, 5, 6], &[3, 2, 7, 8, 9]];
        let remap = [0, 1, 2, 3, 1, 0, 4, 5, 6, u32::MAX];
        for (indices, expected) in [
            (PartitionIndices::Original(10), 2),
            (PartitionIndices::Remapped(&remap), 1),
        ] {
            let partition = partition_faces(signed, indices).unwrap();
            assert_eq!(partition.components().len(), expected);
            assert_eq!(partition, partition_faces(unsigned, indices).unwrap());
        }
    }

    #[test]
    fn negative_indices_keep_their_value_and_source_corner() {
        use alloc::string::ToString;

        for invalid in [-1, i32::MIN] {
            let loops: &[&[i32]] = &[&[0, 1, 2], &[2, 1, invalid, 0]];
            for indices in [
                PartitionIndices::Original(3),
                PartitionIndices::Remapped(&[0, 0, 1]),
            ] {
                let error = partition_faces(loops, indices).unwrap_err();
                assert_eq!(
                    error,
                    PartitionError {
                        face: 1,
                        corner: 2,
                        index: i64::from(invalid),
                        vertex_count: 3,
                    }
                );
                assert!(
                    error.to_string().contains(&invalid.to_string()),
                    "diagnostics must preserve the sign"
                );
            }
        }
    }

    #[test]
    fn indices_never_wrap_into_the_vertex_range() {
        let indices = PartitionIndices::Original(3);
        let high = partition_faces([[0, 1, u32::MAX]], indices).unwrap_err();
        assert_eq!(high.index, i64::from(u32::MAX));
        let wide = i64::from(u32::MAX) + 1;
        let error =
            partition_faces([[0, 1, wide]], PartitionIndices::Original(usize::MAX)).unwrap_err();
        assert_eq!(error.index, wide);
        if usize::BITS > 32 {
            let faces = [[0, 1, u32::MAX], [1, u32::MAX, 2]];
            let partition = partition_faces(faces, PartitionIndices::Original(usize::MAX)).unwrap();
            assert_eq!(partition.components().len(), 1);
        }
    }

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
