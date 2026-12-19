// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::{PartitionIndices, SourceCorner, inspect_indexed_edges};
use alloc::collections::{BTreeMap, BTreeSet};

#[test]
fn a_loop_uses_label_order_and_keeps_authored_edge_directions() {
    let report =
        inspect_indexed_edges([[2, 1, 0], [2, 1, 3]], PartitionIndices::Original(4)).unwrap();
    let paths = report.boundary_paths();
    assert_eq!(paths.paths().len(), 1);
    let path = paths.paths().next().unwrap();
    assert!(path.is_loop());
    assert!(path.labels().eq([0, 1, 3, 2, 0]));
    assert_eq!(
        path.uses[0],
        IndexedEdgeUse {
            from: 1,
            to: 0,
            source: SourceCorner { face: 0, corner: 1 }
        }
    );
    assert_eq!(
        path.uses[1],
        IndexedEdgeUse {
            from: 1,
            to: 3,
            source: SourceCorner { face: 1, corner: 1 }
        }
    );
    assert_eq!(path.start, path.end);
}

#[test]
fn an_interior_seed_waits_for_a_loose_end_and_chains_precede_loops() {
    let faces: &[&[i32]] = &[&[3, 0, 1, 4, 3, 4], &[5, 6, 7]];
    let report = inspect_indexed_edges(faces, PartitionIndices::Original(8)).unwrap();
    let paths = report.boundary_paths();
    let mut iter = paths.paths();
    let chain = iter.next().unwrap();
    assert!(!chain.is_loop());
    assert_eq!((chain.start.degree, chain.end.degree), (1, 1));
    assert!(chain.labels().eq([3, 0, 1, 4]));
    assert!(iter.next().unwrap().labels().eq([5, 6, 7, 5]));
    assert!(iter.next().is_none());
}

#[test]
fn a_return_to_a_branch_still_has_ambiguous_continuation() {
    let faces = [[0_i32, 1, 2], [3, 4, 5]];
    let labels = [u32::MAX, 1, 2, u32::MAX, 4, 5];
    let report = inspect_indexed_edges(faces, PartitionIndices::Remapped(&labels)).unwrap();
    let paths = report.boundary_paths();
    assert_eq!(paths.paths().len(), 2);
    for (path, other) in paths.paths().zip([[1, 2], [4, 5]]) {
        assert!(!path.is_loop());
        assert_eq!(path.start, path.end);
        assert_eq!(
            path.start,
            BoundaryEndpoint {
                label: u32::MAX,
                degree: 4
            }
        );
        assert!(path.labels().eq([u32::MAX, other[0], other[1], u32::MAX]));
    }
}

#[test]
fn three_faces_on_one_edge_form_three_branch_to_branch_chains() {
    let report = inspect_indexed_edges(
        [[0, 1, 2], [0, 1, 3], [1, 0, 4]],
        PartitionIndices::Original(5),
    )
    .unwrap();
    let paths = report.boundary_paths();
    assert_eq!(paths.paths().len(), 3);
    for (i, path) in (2_u32..).zip(paths.paths()) {
        assert_eq!((path.start.degree, path.end.degree), (3, 3));
        assert!(path.labels().eq([0, i, 1]));
    }
}

#[test]
fn closed_and_empty_inputs_have_no_single_use_edges() {
    let faces = [[0, 1, 2], [0, 3, 1], [1, 3, 2], [2, 3, 0]];
    for input in [&faces[..], &faces[..0]] {
        let report = inspect_indexed_edges(input, PartitionIndices::Original(4)).unwrap();
        assert_eq!(report.boundary_paths().paths().len(), 0);
    }
}

#[test]
fn generated_walks_cover_the_boundary_once_and_stop_at_every_branch() {
    let mut seed = 615_u32;
    let mut next = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed >> 16
    };
    for _ in 0..256 {
        let faces: Vec<Vec<_>> = (0..next() % 15)
            .map(|_| (0..next() % 8).map(|_| next() % 12).collect())
            .collect();
        let report = inspect_indexed_edges(&faces, PartitionIndices::Original(12)).unwrap();
        let mut degree = BTreeMap::new();
        let mut remaining = BTreeSet::new();
        for edge in report
            .edges()
            .filter(|e| e.kind == IndexedEdgeKind::Boundary)
        {
            for v in edge.endpoints {
                *degree.entry(v).or_insert(0) += 1;
            }
            remaining.insert(edge.endpoints);
        }
        let result = report.boundary_paths();
        assert_eq!(result, report.boundary_paths());
        for path in result.paths() {
            let labels: Vec<_> = path.labels().collect();
            assert_eq!(labels.len(), path.uses.len() + 1);
            assert_eq!(labels.first(), Some(&path.start.label));
            assert_eq!(labels.last(), Some(&path.end.label));
            for v in [path.start, path.end] {
                assert_eq!(v.degree, degree[&v.label]);
                assert_eq!(path.is_loop(), v.degree == 2);
            }
            if path.is_loop() {
                assert_eq!(path.start, path.end);
            }
            assert!(labels[1..labels.len() - 1].iter().all(|v| degree[v] == 2));
            for (pair, edge) in labels.windows(2).zip(path.uses) {
                let mut key = [pair[0], pair[1]];
                key.sort_unstable();
                assert_eq!(edge.endpoints(), key);
                assert!(remaining.remove(&key));
                let row = &faces[edge.source.face];
                let c = edge.source.corner;
                assert_eq!([edge.from, edge.to], [row[c], row[(c + 1) % row.len()]]);
            }
        }
        assert!(remaining.is_empty());
    }
}
