// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::{PartitionIndices, partition_faces};

#[test]
fn caller_order_and_duplicates_keep_each_attribute_domain_aligned() {
    let indices = [0_i32, 1, 2, 1, 3, 4, 2, 4, 3, 5];
    let sizes = [3_i32, 4, 3];
    let mut compactor = FaceCompactor::new(&indices, sizes, 6).unwrap();
    let result = compactor.compact(&[2, 0, 2, 1]).unwrap();
    assert_eq!(result.source_faces(), &[2, 0, 2, 1]);
    assert_eq!(result.source_vertices(), &[4, 3, 5, 0, 1, 2]);
    assert!(result.source_corner_ranges().eq([7..10, 0..3, 7..10, 3..7]));
    assert_eq!(result.source_face_offsets(), &[0, 3, 7, 10]);

    let corner_rows: Vec<_> = result.source_corner_ranges().flatten().collect();
    let round_trip: Vec<_> = result
        .indices()
        .iter()
        .map(|&index| result.source_vertices()[index as usize])
        .collect();
    assert_eq!(
        round_trip,
        corner_rows
            .iter()
            .map(|&i| indices[i] as usize)
            .collect::<Vec<_>>()
    );
    let material = [13, 19, 57];
    let material: Vec<_> = result.source_faces().iter().map(|&f| material[f]).collect();
    assert_eq!(material, [57, 13, 57, 19]);
    let vertex_weight = [10, 11, 12, 13, 14, 15];
    let weights: Vec<_> = result
        .source_vertices()
        .iter()
        .map(|&v| vertex_weight[v])
        .collect();
    assert_eq!(weights, [14, 13, 15, 10, 11, 12]);

    let uv = core::array::from_fn::<_, 10, _>(|i| [i, 2 * i + 1]);
    let alternate_table = [[8, 13], [21, 34], [55, 89]];
    let alternate_indices = [0, 1, 2, 0, 2, 1, 0, 1, 1, 2];
    let gathered_uv: Vec<_> = result
        .source_corner_ranges()
        .flatten()
        .map(|c| uv[c])
        .collect();
    let gathered_alternate: Vec<_> = result
        .source_corner_ranges()
        .flatten()
        .map(|c| alternate_table[alternate_indices[c]])
        .collect();
    let reference_uv = [&uv[7..10], &uv[..3], &uv[7..10], &uv[3..7]].concat();
    let reference_alternate: Vec<_> = [
        &alternate_indices[7..10],
        &alternate_indices[..3],
        &alternate_indices[7..10],
        &alternate_indices[3..7],
    ]
    .into_iter()
    .flatten()
    .map(|&i| alternate_table[i])
    .collect();
    assert_eq!(gathered_uv, reference_uv);
    assert_eq!(gathered_alternate, reference_alternate);
    assert_eq!(
        result.into_indices(),
        [0, 1, 2, 3, 4, 5, 0, 1, 2, 4, 1, 0, 5]
    );
}

#[test]
fn welded_partition_retains_original_vertices_and_duplicates_point_contacts_across_outputs() {
    let loops = [[0_u32, 1, 2], [3, 4, 5], [0, 6, 7]];
    let labels = [0, 1, 2, 1, 0, 3, 4, 5];
    let partition = partition_faces(loops.iter(), PartitionIndices::Remapped(&labels)).unwrap();
    let mut compactor = FaceCompactor::new(loops.as_flattened(), [3; 3], labels.len()).unwrap();
    let mut components = partition.components();
    let first = compactor.compact(components.next().unwrap()).unwrap();
    assert_eq!(first.source_faces(), [0, 1]);
    assert_eq!(first.source_vertices(), [0, 1, 2, 3, 4, 5]);
    assert_eq!(first.into_indices(), [0, 1, 2, 3, 4, 5]);
    let second = compactor.compact(components.next().unwrap()).unwrap();
    assert_eq!(second.source_faces(), [2]);
    assert_eq!(second.source_vertices(), [0, 6, 7]);
    assert_eq!(second.into_indices(), [0, 1, 2]);
    assert!(components.next().is_none());
}

#[test]
fn empty_selections_and_short_loops_preserve_their_shape() {
    let mut compactor = FaceCompactor::new(&[1_u32, 1, 0], [1, 0, 2], 2).unwrap();
    let empty = compactor.compact(&[]).unwrap();
    assert!(empty.indices().is_empty());
    assert!(empty.source_vertices().is_empty());
    assert!(empty.source_faces().is_empty());
    assert!(empty.source_corner_ranges().next().is_none());
    let selected = compactor.compact(&[1, 2, 0, 1]).unwrap();
    assert!(selected.source_corner_ranges().eq([1..1, 1..3, 0..1, 1..1]));
    assert_eq!(selected.source_vertices(), [1, 0]);
    assert_eq!(selected.indices(), [0, 1, 0]);
}

#[test]
fn packed_layout_errors_report_source_faces_and_buffer_lengths() {
    let indices = [0_u32, 1, 2, 3];
    assert_eq!(
        FaceCompactor::new(&indices, [3, -1, 1], 4).err(),
        Some(FaceCompactionError::InvalidCornerCount { face: 1 })
    );
    for corner_count in [2, usize::MAX] {
        assert_eq!(
            FaceCompactor::new(&indices, [3, corner_count], 4).err(),
            Some(FaceCompactionError::FaceOutsideIndexBuffer {
                face: 1,
                start: 3,
                corner_count,
                index_count: 4,
            })
        );
    }
    assert_eq!(
        FaceCompactor::new(&indices, [0, 3], 4).err(),
        Some(FaceCompactionError::UnusedIndices {
            used: 3,
            index_count: 4
        })
    );
}

#[test]
fn failures_keep_dense_and_sparse_scratch_reusable() {
    let input = [0_i32, 1, 2, 2, 1, -1, 1, 0, 2];
    for vertex_count in [3, 100_000] {
        let mut compactor = FaceCompactor::new(&input, [3; 3], vertex_count).unwrap();
        assert_eq!(
            compactor.compact(&[0, 1]).unwrap_err(),
            FaceCompactionError::InvalidIndex {
                source: SourceCorner { face: 1, corner: 2 },
                index: -1,
                vertex_count,
            }
        );
        let recovered = compactor.compact(&[2]).unwrap();
        assert_eq!(recovered.source_vertices(), &[1, 0, 2]);
        assert_eq!(recovered.into_indices(), [0, 1, 2]);
        assert_eq!(
            compactor.compact(&[0, usize::MAX]).unwrap_err(),
            FaceCompactionError::InvalidFace {
                selection: 1,
                face: usize::MAX,
                face_count: 3,
            }
        );
        let recovered = compactor.compact(&[0]).unwrap();
        assert_eq!(recovered.source_vertices(), &[0, 1, 2]);
        assert_eq!(recovered.into_indices(), [0, 1, 2]);
    }
}

#[test]
fn sparse_source_range_supports_high_indices_and_rejects_wider_values() {
    if let Ok(vertex_count) = usize::try_from(i64::from(u32::MAX) + 1) {
        let mut compactor =
            FaceCompactor::new(&[u32::MAX, 42, u32::MAX], [3], vertex_count).unwrap();
        let result = compactor.compact(&[0]).unwrap();
        assert_eq!(result.source_vertices(), &[u32::MAX as usize, 42]);
        assert_eq!(result.into_indices(), [0, 1, 0]);
    }
    let wide = i64::from(u32::MAX) + 2;
    let indices = [1_i64, wide, 2];
    let mut compactor = FaceCompactor::new(&indices, [3], usize::MAX).unwrap();
    assert_eq!(
        compactor.compact(&[0]).unwrap_err(),
        FaceCompactionError::InvalidIndex {
            source: SourceCorner { face: 0, corner: 1 },
            index: wide,
            vertex_count: usize::MAX,
        }
    );
}

#[test]
fn a_large_sparse_selection_and_thousands_of_islands_reuse_the_same_scratch() {
    let loops: Vec<_> = (0..4_000_u32)
        .map(|i| [0, 20 * i + 1, 20 * i + 2])
        .collect();
    let mut compactor = FaceCompactor::new(loops.as_flattened(), [3; 4_000], 80_000).unwrap();
    let all: Vec<_> = (0..loops.len()).rev().collect();
    let together = compactor.compact(&all).unwrap();
    assert_eq!(together.source_vertices().len(), 8_001);
    assert_eq!(together.indices().len(), 12_000);
    for (face, &[a, b, c]) in loops.iter().enumerate() {
        let selection = [face];
        let one = compactor.compact(&selection).unwrap();
        assert_eq!(one.source_vertices(), [a as usize, b as usize, c as usize]);
        assert_eq!(one.into_indices(), [0, 1, 2]);
    }
}

#[test]
fn a_large_count_hint_cannot_hide_a_malformed_first_face() {
    let counts = core::iter::repeat_n(-1, usize::MAX);
    assert_eq!(
        FaceCompactor::new(&[0, 1, 2], counts, 3).unwrap_err(),
        FaceCompactionError::InvalidCornerCount { face: 0 }
    );
}
