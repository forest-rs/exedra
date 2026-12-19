// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::{BuildError, BuildParams, Mesh, PartitionIndices, inspect_indexed_edges};
use FanSplitError as Error;
use PartitionIndices::Original;

#[test]
fn split_a_point_contact_then_build_two_boundary_loops() {
    let mut points = vec![
        [0., 0., 0.],
        [-1., 1., 0.],
        [1., 1., 0.],
        [1., -1., 0.],
        [-1., -1., 0.],
    ];
    let faces = [[0, 1, 2], [3, 4, 0]];
    let build = |points: &[[f32; 3]], faces: &[[u32; 3]]| {
        Mesh::from_indexed_triangles(points, faces, &BuildParams::default())
    };
    assert!(matches!(
        build(&points, &faces),
        Err(BuildError::BoundaryStitchFailed { .. })
    ));
    let before = inspect_indexed_edges(faces, Original(points.len())).unwrap();
    assert!(before.boundary_paths().paths().all(|p| p.start.degree == 4));
    let result = before.split_vertex_fans().unwrap();
    assert_eq!(result.appended_sources, [0]);
    points.push(points[0]);
    let (triangles, rest) = result.indices.as_chunks::<3>();
    assert!(rest.is_empty());
    assert_eq!(triangles, [[0, 1, 2], [3, 4, 5]]);
    let mesh = build(&points, triangles).unwrap();
    assert!(mesh.validate_deep().is_empty());
    assert_eq!(mesh.boundary_loops().unwrap().len(), 2);
    let after = inspect_indexed_edges(triangles, Original(points.len())).unwrap();
    assert!(after.boundary_paths().paths().all(|p| p.is_loop()));
    assert_eq!(
        after.split_vertex_fans().unwrap(),
        FanSplit {
            indices: result.indices,
            appended_sources: vec![]
        }
    );
}

#[test]
fn closed_shells_can_need_a_split_even_without_boundary_edges() {
    let faces = [
        [0, 1, 2],
        [0, 3, 1],
        [1, 3, 2],
        [2, 3, 0],
        [0, 4, 5],
        [0, 6, 4],
        [4, 6, 5],
        [5, 6, 0],
    ];
    let report = inspect_indexed_edges(faces, Original(7)).unwrap();
    assert_eq!(report.counts().boundary, 0);
    let split = report.split_vertex_fans().unwrap();
    assert_eq!(split.appended_sources, [0]);
    assert_eq!(&split.indices[12..], [7, 4, 5, 7, 6, 4, 4, 6, 5, 5, 6, 7]);
    let after = inspect_indexed_edges(split.indices.as_chunks::<3>().0, Original(8)).unwrap();
    assert!(after.vertex_fans().vertices().all(|v| v.fans().len() == 1));
    assert_eq!(after.counts(), report.counts());
}

#[test]
fn emission_follows_first_corner_across_vertices_and_preserves_unreferenced_rows() {
    let loops: &[&[i32]] = &[
        &[1, 2, 3],
        &[0, 4, 5, 6],
        &[1, 7, 0, 8],
        &[0, 9, 8],
        &[1, 10, 11],
    ];
    let split = inspect_indexed_edges(loops, Original(15))
        .unwrap()
        .split_vertex_fans()
        .unwrap();
    assert_eq!(split.appended_sources, [1, 0, 1]);
    assert_eq!(
        split.indices,
        [1, 2, 3, 0, 4, 5, 6, 15, 7, 16, 8, 16, 9, 8, 17, 10, 11]
    );
    let empty = inspect_indexed_edges(core::iter::empty::<[i32; 3]>(), Original(0)).unwrap();
    assert_eq!(
        empty.split_vertex_fans().unwrap(),
        FanSplit {
            indices: vec![],
            appended_sources: vec![]
        }
    );
}

#[test]
fn remapping_is_diagnostic_and_cannot_redirect_vertex_rows() {
    let faces = [[0, 1, 2], [3, 4, 5]];
    let report =
        inspect_indexed_edges(faces, PartitionIndices::Remapped(&[0, 1, 2, 0, 4, 5])).unwrap();
    assert_eq!(
        report.vertex_fans().vertices().next().unwrap().fans().len(),
        2
    );
    assert_eq!(report.split_vertex_fans(), Err(Error::RemappedIndices));
    let original = inspect_indexed_edges(faces, Original(6)).unwrap();
    assert!(
        original
            .split_vertex_fans()
            .unwrap()
            .appended_sources
            .is_empty()
    );
}

#[test]
fn malformed_faces_and_ambiguous_edges_are_refused_before_editing() {
    let cases: &[(&[&[i32]], IndexedEdgeKind)] = &[
        (&[&[0, 0, 1, 2]], IndexedEdgeKind::SelfEdge),
        (&[&[0, 1, 0, 2]], IndexedEdgeKind::Repeated),
        (
            &[&[0, 1, 2], &[1, 0, 3], &[0, 1, 4]],
            IndexedEdgeKind::NonManifold,
        ),
    ];
    for &(faces, expected) in cases {
        let report = inspect_indexed_edges(faces, Original(5)).unwrap();
        assert!(
            matches!(report.split_vertex_fans(), Err(Error::AmbiguousEdge{kind, source: SourceCorner{face:0,corner:0}, ..}) if kind == expected)
        );
    }
    let report = inspect_indexed_edges([[0, 1]], Original(2)).unwrap();
    assert_eq!(
        report.split_vertex_fans(),
        Err(Error::ShortFace { face: 0 })
    );
    for high in [4, 400] {
        let report = inspect_indexed_edges([[0, 1, 2, 0, 3, high]], Original(401)).unwrap();
        assert_eq!(
            report.split_vertex_fans(),
            Err(Error::RepeatedVertex {
                source: SourceCorner { face: 0, corner: 3 },
                vertex: 0
            })
        );
    }
}

#[test]
fn sparse_high_rows_and_index_exhaustion_are_checked() {
    let faces = [[0, 1, 2], [0, 3, 4]];
    let report = inspect_indexed_edges(faces, Original(usize::MAX)).unwrap();
    assert_eq!(
        report.split_vertex_fans(),
        Err(Error::VertexLimit {
            source: SourceCorner { face: 1, corner: 0 }
        })
    );
    #[cfg(target_pointer_width = "64")]
    {
        let faces = [[0, 1, u32::MAX - 1], [0, 3, 4]];
        let report = inspect_indexed_edges(faces, Original(u32::MAX as usize)).unwrap();
        let split = report.split_vertex_fans().unwrap();
        assert_eq!(split.indices[3], u32::MAX);
        assert_eq!(split.appended_sources, [0]);
    }
}

// Each triangle is present, reversed or absent. The diagnostic fan groups
// provide the expected equivalence classes without depending on output IDs.
#[test]
fn every_subset_and_orientation_preserves_adjacency_and_is_idempotent() {
    let triangles = [
        [0_u32, 1, 2],
        [0, 2, 3],
        [0, 4, 5],
        [5, 4, 6],
        [3, 2, 6],
        [4, 1, 6],
    ];
    for mut code in 0..3_usize.pow(6) {
        let mut input = Vec::new();
        for mut face in triangles {
            let state = code % 3;
            code /= 3;
            if state == 0 {
                continue;
            }
            if state == 2 {
                face.reverse();
            }
            input.push(face);
        }
        let original = inspect_indexed_edges(&input, Original(7)).unwrap();
        let result = original.split_vertex_fans().unwrap();
        let output = result.indices.as_chunks::<3>().0;
        let after =
            inspect_indexed_edges(output, Original(7 + result.appended_sources.len())).unwrap();
        assert_eq!(after.counts(), original.counts());
        let mut seen = alloc::collections::BTreeSet::new();
        for vertex in original.vertex_fans().vertices() {
            for (id, fan) in vertex.fans().enumerate() {
                let first = fan[0];
                let index = output[first.face][first.corner];
                assert!(seen.insert(index));
                if id == 0 {
                    assert_eq!(index, vertex.label);
                } else {
                    assert_eq!(result.appended_sources[index as usize - 7], vertex.label);
                }
                assert!(fan.iter().all(|c| output[c.face][c.corner] == index));
            }
        }
        assert!(after.vertex_fans().vertices().all(|v| v.fans().len() == 1));
        let again = after.split_vertex_fans().unwrap();
        assert!(again.appended_sources.is_empty());
        assert_eq!(again.indices, result.indices);
    }
}

#[test]
fn unreferenced_rows_affect_append_indices_even_when_edge_uses_agree() {
    let faces = [[0, 1, 2], [0, 3, 4]];
    let a = inspect_indexed_edges(faces, Original(5)).unwrap();
    let b = inspect_indexed_edges(faces, Original(8)).unwrap();
    assert!(a.edges().eq(b.edges()));
    assert_ne!(a, b);
    assert_eq!(a.split_vertex_fans().unwrap().indices[3], 5);
    assert_eq!(b.split_vertex_fans().unwrap().indices[3], 8);
}
