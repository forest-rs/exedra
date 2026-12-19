// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::{PartitionIndices, inspect_indexed_edges, partition_faces, repair_indexed_winding};

#[test]
fn an_ambiguous_edge_stops_propagation_without_changing_partitioning() {
    let faces = [[0, 1, 2], [1, 0, 3], [0, 1, 4], [1, 2, 5], [5, 6, 7]];
    let mode = PartitionIndices::Original(8);
    let original = partition_faces(faces, mode).unwrap();
    assert!(original.components().eq([&[0, 1, 2, 3][..], &[4]]));
    let report = inspect_indexed_edges(faces, mode).unwrap();
    let patches = report.winding_patches();
    assert_eq!(patches.patches().len(), 4);
    assert!(
        patches
            .patches()
            .map(|p| p.faces)
            .eq([&[0, 3][..], &[1], &[2], &[4]])
    );
    assert_eq!(
        patches.patches().next().unwrap().flipped_faces,
        Ok(&[3][..])
    );
    assert!(
        patches
            .patches()
            .skip(1)
            .all(|p| p.flipped_faces == Ok(&[]))
    );
    assert!(repair_indexed_winding(faces, 8).is_err());
}

#[test]
fn contradictions_stay_local_even_when_a_later_join_extends_the_patch() {
    // A Möbius strip, an independent mirrored seam, and a triangle joined
    // via [6, 7] after the contradiction at [4, 5].
    let faces: &[&[i32]] = &[
        &[0, 6, 7, 2, 3, 1],
        &[8, 9, 10],
        &[2, 4, 5, 3],
        &[4, 1, 0, 5],
        &[8, 9, 11],
        &[7, 6, 12],
    ];
    let report = inspect_indexed_edges(faces, PartitionIndices::Original(13)).unwrap();
    let patches = report.winding_patches();
    let mut iter = patches.patches();
    let strip = iter.next().unwrap();
    assert_eq!(strip.faces, [0, 2, 3, 5]);
    assert_eq!(
        strip.flipped_faces.unwrap_err(),
        WindingConflict {
            endpoints: [4, 5],
            uses: [
                SourceCorner { face: 2, corner: 1 },
                SourceCorner { face: 3, corner: 3 }
            ],
        }
    );
    assert_eq!(
        iter.next().unwrap(),
        WindingPatch {
            faces: &[1, 4],
            flipped_faces: Ok(&[4])
        }
    );
    assert!(iter.next().is_none());
}

#[test]
fn short_collapsed_and_repeated_uses_do_not_link_unrelated_faces() {
    let faces: &[&[i32]] = &[&[], &[0], &[0, 1], &[1, 0, 2], &[3, 4, 5], &[3, 6, 7]];
    let report =
        inspect_indexed_edges(faces, PartitionIndices::Remapped(&[0, 1, 2, 3, 3, 4, 3, 5]))
            .unwrap();
    assert_eq!(report.short_faces(), [0, 1, 2]);
    assert_eq!(report.counts().self_edges, 2);
    assert_eq!(report.counts().repeated, 3);
    for (i, patch) in report.winding_patches().patches().enumerate() {
        assert_eq!(patch.faces, [i]);
        assert_eq!(patch.flipped_faces, Ok(&[][..]));
    }
    assert_eq!(report.winding_patches().patches().len(), faces.len());
    let empty = inspect_indexed_edges(
        core::iter::empty::<[u32; 3]>(),
        PartitionIndices::Original(0),
    )
    .unwrap();
    assert_eq!(empty.winding_patches().patches().len(), 0);
}

#[test]
fn sparse_labels_connect_a_mirrored_seam_without_rewriting_source_rows() {
    let faces = [[0_i32, 1, 2], [3, 4, 5]];
    let labels = [8, u32::MAX, 42, 13, 8, u32::MAX];
    let report = inspect_indexed_edges(faces, PartitionIndices::Remapped(&labels)).unwrap();
    let patches = report.winding_patches();
    let patch = patches.patches().next().unwrap();
    assert_eq!(patch.faces, [0, 1]);
    let mut corrected = faces;
    for &f in patch.flipped_faces.unwrap() {
        corrected[f][1..].reverse();
    }
    assert_eq!(corrected, [[0, 1, 2], [3, 5, 4]]);
    let checked = inspect_indexed_edges(corrected, PartitionIndices::Remapped(&labels)).unwrap();
    assert_eq!(checked.counts().opposite, 1);
    assert_eq!(checked.counts().same_direction, 0);
}

// Compare to graph reachability and exhaustive flip assignments, without
// union-find, on small soups including repeats, short loops and point contacts.
#[test]
fn generated_patches_match_exhaustive_assignments() {
    let mut state = 105_u32;
    let mut next = || {
        state = state.wrapping_mul(1664525).wrapping_add(1013904223);
        state >> 16
    };
    for _ in 0..512 {
        let loops: Vec<Vec<_>> = (0..1 + next() % 8)
            .map(|_| (0..next() % 7).map(|_| next() % 6).collect())
            .collect();
        let report = inspect_indexed_edges(&loops, PartitionIndices::Original(6)).unwrap();
        let mut graph = vec![Vec::new(); loops.len()];
        for edge in report.edges() {
            if let [a, b] = edge.uses {
                let (u, v) = (a.source.face, b.source.face);
                if u != v && a.from != a.to {
                    graph[u].push((v, a.to == b.to));
                    graph[v].push((u, a.to == b.to));
                }
            }
        }
        let solution = report.winding_patches();
        let mut patches = solution.patches();
        let mut visited = vec![false; loops.len()];
        for start in 0..loops.len() {
            if visited[start] {
                continue;
            }
            let mut members = Vec::new();
            let mut pending = vec![start];
            while let Some(f) = pending.pop() {
                if core::mem::replace(&mut visited[f], true) {
                    continue;
                }
                members.push(f);
                pending.extend(graph[f].iter().map(|&(other, _)| other));
            }
            members.sort_unstable();
            let patch = patches.next().unwrap();
            assert_eq!(patch.faces, members);
            let bit = |m: usize, i| m & (1_usize << i) != 0;
            let best = (0_usize..1 << loops.len())
                .filter(|&m| {
                    members.iter().all(|&f| {
                        graph[f]
                            .iter()
                            .all(|&(g, reverse)| (bit(m, f) ^ bit(m, g)) == reverse)
                    })
                })
                .min_by_key(|&m| (m.count_ones(), bit(m, start)));
            let expected = best.map(|m| {
                members
                    .iter()
                    .copied()
                    .filter(|&f| bit(m, f))
                    .collect::<Vec<_>>()
            });
            assert_eq!(patch.flipped_faces.ok(), expected.as_deref());
        }
        assert!(patches.next().is_none());
    }
}
