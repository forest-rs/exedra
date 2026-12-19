// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use IndexedEdgeKind as Kind;
use alloc::collections::BTreeMap;

#[test]
fn open_strip_and_reversed_faces_have_different_shared_directions() {
    let inspect =
        |faces| inspect_indexed_edges::<i32>(faces, PartitionIndices::Original(5)).unwrap();
    let strip = inspect([[0, 1, 2], [2, 1, 3], [2, 3, 4]]);
    assert_eq!(
        strip.counts(),
        IndexedEdgeCounts {
            boundary: 5,
            opposite: 2,
            ..Default::default()
        }
    );
    let reversed = inspect([[0, 1, 2], [3, 1, 2], [2, 3, 4]]);
    assert_eq!(
        reversed.counts(),
        IndexedEdgeCounts {
            boundary: 5,
            same_direction: 2,
            ..Default::default()
        }
    );
    let conflicts = || reversed.edges().filter(|e| e.kind == Kind::SameDirection);
    let preview: Vec<_> = conflicts().take(1).collect();
    assert_eq!(preview[0].endpoints, [1, 2]);
    assert_eq!(conflicts().count(), 2);
    let closing = conflicts().nth(1).unwrap().uses[0];
    assert_eq!(closing.source, SourceCorner { face: 1, corner: 2 });
    assert_eq!([closing.from, closing.to], [2, 3]);
}

#[test]
fn short_loops_and_repeated_edges_do_not_hide_source_uses() {
    let loops: &[&[i32]] = &[&[], &[0], &[0, 1], &[0, 1, 2], &[1, 0, 3], &[4, 4, 5]];
    let result = inspect_indexed_edges(loops, PartitionIndices::Original(6)).unwrap();
    assert_eq!(result.short_faces(), [0, 1, 2]);
    assert_eq!(result.face_count(), 6);
    assert_eq!(
        result.counts(),
        IndexedEdgeCounts {
            boundary: 4,
            repeated: 2,
            self_edges: 2,
            ..Default::default()
        }
    );
    let edge = result.edges().nth(1).unwrap();
    assert_eq!(edge.endpoints, [0, 1]);
    assert_eq!(edge.kind, Kind::Repeated);
    assert_eq!(edge.uses.len(), 4);
    assert_eq!(edge.uses[1].source, SourceCorner { face: 2, corner: 1 });
    let empty = inspect_indexed_edges(
        core::iter::empty::<[u32; 3]>(),
        PartitionIndices::Original(0),
    )
    .unwrap();
    assert_eq!(empty.counts(), IndexedEdgeCounts::default());
    assert_eq!(empty.face_count(), 0);
}

#[test]
fn remaps_collapse_and_join_without_renumbering_sources() {
    let labels = [u32::MAX, 8, 0, 8, u32::MAX, 23, 8];
    let faces = [[0, 1, 2], [3, 4, 5], [0, 6, 5]];
    let edges = inspect_indexed_edges(faces, PartitionIndices::Remapped(&labels)).unwrap();
    let edge = edges.edges().find(|e| e.kind == Kind::NonManifold).unwrap();
    assert_eq!(edge.endpoints, [8, u32::MAX]);
    assert_eq!(edge.uses[2].source, SourceCorner { face: 2, corner: 0 });
    assert_eq!(
        edges.counts(),
        IndexedEdgeCounts {
            non_manifold: 1,
            opposite: 2,
            boundary: 2,
            ..Default::default()
        }
    );
    let collapsed =
        inspect_indexed_edges([[1, 3, 6]], PartitionIndices::Remapped(&labels)).unwrap();
    let group = collapsed.edges().next().unwrap();
    assert_eq!(group.kind, Kind::SelfEdge);
    assert_eq!(group.uses.len(), 3);
    assert_eq!(collapsed.counts().self_edges, 1);
}

#[test]
fn source_indices_are_checked_even_on_short_loops_before_label_lookup() {
    for index in [-1, 2, i64::from(u32::MAX) + 1] {
        let loops: &[&[i64]] = &[&[], &[1, index]];
        for mode in [
            PartitionIndices::Original(2),
            PartitionIndices::Remapped(&[4, 4]),
        ] {
            assert_eq!(
                inspect_indexed_edges(loops, mode),
                Err(PartitionError {
                    face: 1,
                    corner: 1,
                    index,
                    vertex_count: 2
                })
            );
        }
    }
    let malformed = core::iter::repeat([0, -1, 2]);
    assert_eq!(
        inspect_indexed_edges(
            malformed.clone().take(usize::MAX),
            PartitionIndices::Original(3)
        )
        .unwrap_err()
        .index,
        -1
    );
    assert_eq!(
        inspect_indexed_edges(malformed, PartitionIndices::Original(3))
            .unwrap_err()
            .index,
        -1
    );
}

#[test]
fn generated_soups_match_a_source_order_map() {
    let mut seed = 45_u32;
    let mut next = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed >> 16
    };
    for _ in 0..128 {
        let faces: Vec<Vec<u32>> = (0..next() % 40)
            .map(|_| (0..next() % 8).map(|_| next() % 11).collect())
            .collect();
        let labels: Vec<_> = (0..11).map(|_| next() % 8).collect();
        let mut reference = BTreeMap::<[u32; 2], Vec<IndexedEdgeUse>>::new();
        for (face, row) in faces.iter().enumerate() {
            for (corner, (&a, &b)) in row.iter().zip(row.iter().cycle().skip(1)).enumerate() {
                let (from, to) = (labels[a as usize], labels[b as usize]);
                let mut key = [from, to];
                key.sort();
                reference.entry(key).or_default().push(IndexedEdgeUse {
                    from,
                    to,
                    source: SourceCorner { face, corner },
                });
            }
        }
        let report = inspect_indexed_edges(&faces, PartitionIndices::Remapped(&labels)).unwrap();
        assert_eq!(report.edges().count(), reference.len());
        for (edge, (key, expected)) in report.edges().zip(reference) {
            assert_eq!(edge.endpoints, key);
            assert_eq!(edge.uses, expected);
            let distinct = expected
                .iter()
                .map(|u| u.source.face)
                .collect::<alloc::collections::BTreeSet<_>>()
                .len();
            let kind = if key[0] == key[1] {
                Kind::SelfEdge
            } else if distinct < expected.len() {
                Kind::Repeated
            } else if distinct > 2 {
                Kind::NonManifold
            } else if distinct == 1 {
                Kind::Boundary
            } else if expected[0].to == expected[1].from {
                Kind::Opposite
            } else {
                Kind::SameDirection
            };
            assert_eq!(edge.kind, kind);
        }
    }
}
