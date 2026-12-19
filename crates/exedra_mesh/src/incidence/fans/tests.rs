// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::{PartitionIndices, inspect_indexed_edges};

fn corner(face: usize, corner: usize) -> SourceCorner {
    SourceCorner { face, corner }
}

#[test]
fn two_sheets_can_meet_at_a_point_despite_a_path_between_them() {
    let loops = [[0, 1, 2], [2, 1, 3], [2, 3, 4], [4, 3, 0]];
    let report = inspect_indexed_edges(loops, PartitionIndices::Original(6)).unwrap();
    let result = report.vertex_fans();
    assert!(result.vertices().map(|v| v.label).eq(0..5));
    let mut vertices = result.vertices();
    let split = vertices.next().unwrap();
    assert!(split.fans().eq([&[corner(0, 0)][..], &[corner(3, 2)]]));
    assert!(vertices.all(|v| v.fans().len() == 1));
    assert_eq!(
        result.vertices().flat_map(|v| v.fans()).flatten().count(),
        12
    );
}

#[test]
fn closing_edges_match_both_endpoints_under_either_winding() {
    for (second, end) in [([3, 4, 5], 0), ([4, 3, 5], 1)] {
        let faces = [[0_i32, 1, 2], second];
        let labels = [u32::MAX, 7, 9, u32::MAX, 9, 11];
        let report = inspect_indexed_edges(faces, PartitionIndices::Remapped(&labels)).unwrap();
        let result = report.vertex_fans();
        let mut vertices = result.vertices();
        assert!(vertices.by_ref().map(|v| v.label).eq([7, 9, 11, u32::MAX]));
        let at = |label| {
            result
                .vertices()
                .find(|v| v.label == label)
                .unwrap()
                .fans()
                .next()
                .unwrap()
        };
        assert_eq!(at(9), [corner(0, 2), corner(1, 1 - end)]);
        assert_eq!(at(u32::MAX), [corner(0, 0), corner(1, end)]);
    }
}

#[test]
fn higher_incidence_does_not_create_a_fan_even_with_mixed_directions() {
    let faces = [[0, 1, 2], [1, 0, 3], [0, 1, 4]];
    let report = inspect_indexed_edges(faces, PartitionIndices::Original(5)).unwrap();
    let result = report.vertex_fans();
    assert!(
        result
            .vertices()
            .map(|v| v.fans().len())
            .eq([3, 3, 1, 1, 1])
    );
}

#[test]
fn collapsed_and_repeated_uses_keep_all_original_corner_rows() {
    let faces: &[&[i32]] = &[&[], &[0], &[1, 0], &[], &[0, 2, 0, 1]];
    let report = inspect_indexed_edges(faces, PartitionIndices::Remapped(&[5, 6, 5])).unwrap();
    let result = report.vertex_fans();
    let mut vertices = result.vertices();
    let five = vertices.next().unwrap();
    assert_eq!(five.label, 5);
    assert_eq!(five.fans().len(), 5);
    assert!(five.fans().flatten().copied().eq([
        corner(1, 0),
        corner(2, 1),
        corner(4, 0),
        corner(4, 1),
        corner(4, 2)
    ]));
    assert!(
        vertices
            .next()
            .unwrap()
            .fans()
            .eq([&[corner(2, 0)][..], &[corner(4, 3)]])
    );
    assert!(vertices.next().is_none());
    let empty = inspect_indexed_edges([&[] as &[i32]], PartitionIndices::Original(0)).unwrap();
    assert!(empty.vertex_fans().vertices().next().is_none());
}

#[test]
fn closed_and_open_rings_stay_connected_after_face_reversals() {
    for closed in [false, true] {
        for mask in 0..16 {
            let mut faces = [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]];
            if closed {
                faces[3][2] = 1;
            }
            for (i, face) in faces.iter_mut().enumerate() {
                if mask & (1 << i) != 0 {
                    face.reverse();
                }
            }
            let result = inspect_indexed_edges(faces, PartitionIndices::Original(6))
                .unwrap()
                .vertex_fans();
            let center = result.vertices().next().unwrap();
            assert_eq!(center.fans().len(), 1);
            assert!(
                center
                    .fans()
                    .flatten()
                    .copied()
                    .eq((0..4).map(|i| corner(i, if mask & (1 << i) != 0 { 2 } else { 0 })))
            );
        }
    }
}

// Compare against explicit graph reachability on face-local corners. Construct
// the graph directly from loops to check closing edges and repeated labels.
#[test]
fn generated_fans_match_source_corner_reachability() {
    use alloc::collections::{BTreeMap, BTreeSet};
    type Key = (usize, usize);
    let mut seed = 47_u32;
    let mut next = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed >> 16
    };
    for _ in 0..256 {
        let loops: Vec<Vec<u32>> = (0..next() % 10)
            .map(|_| (0..next() % 8).map(|_| next() % 9).collect())
            .collect();
        let labels: Vec<_> = (0..9).map(|_| next() % 6).collect();
        let mut edges = BTreeMap::<[u32; 2], Vec<[Key; 2]>>::new();
        let mut remaining = BTreeSet::new();
        for (f, row) in loops.iter().enumerate() {
            for c in 0..row.len() {
                let d = (c + 1) % row.len();
                let a = labels[row[c] as usize];
                let b = labels[row[d] as usize];
                remaining.insert((a, (f, c)));
                if a != b {
                    let (key, endpoints) = if a < b {
                        ([a, b], [(f, c), (f, d)])
                    } else {
                        ([b, a], [(f, d), (f, c)])
                    };
                    edges.entry(key).or_default().push(endpoints);
                }
            }
        }
        let mut graph = BTreeMap::<Key, Vec<Key>>::new();
        for uses in edges.values() {
            if let [a, b] = uses.as_slice() {
                if a[0].0 == b[0].0 {
                    continue;
                }
                for i in 0..2 {
                    graph.entry(a[i]).or_default().push(b[i]);
                    graph.entry(b[i]).or_default().push(a[i]);
                }
            }
        }
        let mut expected = Vec::new();
        while let Some(&(label, start)) = remaining.first() {
            let mut pending = vec![start];
            let mut members = BTreeSet::new();
            while let Some(key) = pending.pop() {
                if remaining.remove(&(label, key)) {
                    members.insert(key);
                    pending.extend(graph.get(&key).into_iter().flatten().copied());
                }
            }
            expected.push((
                label,
                members
                    .into_iter()
                    .map(|(f, c)| corner(f, c))
                    .collect::<Vec<_>>(),
            ));
        }
        let result = inspect_indexed_edges(&loops, PartitionIndices::Remapped(&labels))
            .unwrap()
            .vertex_fans();
        let actual: Vec<_> = result
            .vertices()
            .flat_map(|v| v.fans().map(move |fan| (v.label, fan.to_vec())))
            .collect();
        assert_eq!(actual, expected);
    }
}
