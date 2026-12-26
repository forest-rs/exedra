// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::measure::{SurfaceDistanceError, signed_volume};
use alloc::vec;
use exedra_mesh::{TriMesh, repair_indexed_winding};

const POINTS: [[f32; 3]; 4] = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
const TET: [[i32; 3]; 4] = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];

#[test]
fn every_tetrahedron_orientation_recovers_source_faces_once() {
    for mask in 0..16 {
        let mut faces = TET;
        let mut expected = Vec::new();
        for (i, face) in faces.iter_mut().enumerate() {
            if mask & (1 << i) != 0 {
                face.swap(1, 2);
                expected.push(i);
            }
        }
        let result = orient_indexed_shell(&POINTS, &faces, 6).unwrap();
        assert_eq!(result.flipped_faces, expected);
        assert_eq!(result.pairs_examined, 6);
        for &f in &result.flipped_faces {
            faces[f][1..].reverse();
        }
        assert_eq!(faces, TET);
        let mesh = TriMesh {
            positions: POINTS.to_vec(),
            indices: faces
                .as_flattened()
                .iter()
                .map(|&i| u32::try_from(i).unwrap())
                .collect(),
            ..TriMesh::default()
        };
        assert_eq!(signed_volume(&mesh).unwrap().value, result.volume);
        assert!(
            orient_indexed_shell(&POINTS, &faces, 6)
                .unwrap()
                .flipped_faces
                .is_empty()
        );
    }
}

#[test]
fn reflected_halves_choose_the_same_outside_in_either_source_order() {
    let points = [
        [1., 0., 0.],
        [0., 1., 0.],
        [-1., 0., 0.],
        [0., -1., 0.],
        [0., 0., 0.5],
        [0., 0., -0.5],
    ];
    for first in [4_u32, 5] {
        let faces: Vec<_> = [first, 9 - first]
            .into_iter()
            .flat_map(|tip| (0..4).map(move |i| [i, (i + 1) % 4, tip]))
            .collect();
        assert_eq!(
            repair_indexed_winding(&faces, 6).unwrap().flipped_faces(),
            &[4, 5, 6, 7]
        );
        let plan = orient_indexed_shell(&points, &faces, 28).unwrap();
        assert_eq!(plan.complemented, first == 5);
        for &f in &plan.flipped_faces {
            assert_eq!(faces[f][2], 5);
        }
        assert_eq!(plan.flipped_faces.len(), 4);
        assert_eq!(plan.volume, 2. / 3.);
    }
}

#[test]
fn a_reflected_placement_changes_the_sign_once_without_editing_the_source() {
    let faces = [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ];
    let mut points = [
        [0., 0., 0.],
        [1., 0., 0.],
        [1., 1., 0.],
        [0., 1., 0.],
        [0., 0., 1.],
        [1., 0., 1.],
        [1., 1., 1.],
        [0., 1., 1.],
    ];
    for n in [0, 6, 0] {
        let plan = orient_indexed_shell(&points, &faces, 100).unwrap();
        assert_eq!(plan.flipped_faces.len(), n);
        assert_eq!(plan.volume, 1.);
        points = points.map(|[x, y, z]| [1_000_000. - y, -x, z]);
    }
}

#[test]
fn refuse_incomplete_search_open_seams_and_multiple_shells() {
    assert!(matches!(
        orient_indexed_shell(&POINTS, &TET, 5),
        Err(ShellError::Surface(PolygonSurfaceError::Surface {
            cause: SurfaceDistanceError::SearchLimit { examined: 5 },
            ..
        }))
    ));
    let mut points = POINTS.to_vec();
    points.extend(POINTS);
    let mut split = TET;
    split[0][0] = 4;
    assert!(matches!(
        orient_indexed_shell(&points, &split, 6),
        Err(ShellError::Edge {
            kind: IndexedEdgeKind::Boundary,
            ..
        })
    ));
    let mut faces = TET.to_vec();
    faces.extend(TET.map(|t| t.map(|i| i + 4)));
    assert_eq!(
        orient_indexed_shell(&points, &faces, 100),
        Err(ShellError::Components(2))
    );
    for tri in &mut faces[4..] {
        for v in tri {
            if *v == 4 {
                *v = 0;
            }
        }
    }
    assert_eq!(
        orient_indexed_shell(&points, &faces, 100),
        Err(ShellError::SplitVertex(0))
    );
    split[0][0] = -1;
    assert!(matches!(
        orient_indexed_shell(&points, &split, 6),
        Err(ShellError::Index(PartitionError { index: -1, .. }))
    ));
    assert!(matches!(
        orient_indexed_shell(&points, &[[0, 1, 2], [2, 1, 0]], 1),
        Err(ShellError::Contact {
            relation: TriangleRelation::CoplanarOverlap,
            ..
        })
    ));
}

#[test]
fn refuse_tangencies_crossings_and_uncertain_volume() {
    let mut points = vec![
        [1., 0., 0.],
        [0., 1., 0.],
        [-1., 0., 0.],
        [0., -1., 0.],
        [0., 0., 1.],
        [0., 0., -1.],
    ];
    let faces = [
        [0, 1, 4],
        [1, 2, 4],
        [2, 3, 4],
        [3, 0, 4],
        [1, 0, 5],
        [2, 1, 5],
        [3, 2, 5],
        [0, 3, 5],
    ];
    for p in [[0., 0., 1.], [0.25, 0.25, 0.5], [0.25, 0.25, 1.]] {
        points[5] = p;
        assert!(matches!(
            orient_indexed_shell(&points, &faces, 28),
            Err(ShellError::Contact { .. })
        ));
    }
    let mut thin = POINTS;
    thin[3] = [0.25, 0.25, 1e-15];
    assert!(matches!(
        orient_indexed_shell(&thin, &TET, 6),
        Err(ShellError::UncertainVolume { .. })
    ));
}

#[test]
fn scene_reflections_compose_independently_of_the_local_repair() {
    use exedra_math::Placement3;
    let local = orient_indexed_shell(&POINTS, &TET, 6).unwrap();
    let placed = crate::measure::SignedVolume {
        value: local.volume,
        reference: Some([0.; 3]),
        triangles_examined: 4,
    };
    let mirrored = Placement3::from_axes([0., -1., 0.], [-1., 0., 0.], [0., 0., 1.], [5., 2., 1.]);
    let child = placed.transformed(&mirrored).unwrap();
    assert_eq!(child.value, -local.volume);
    assert_eq!(child.transformed(&mirrored).unwrap().value, local.volume);
    assert!(local.flipped_faces.is_empty());
}

#[test]
fn contact_examples_are_bounded_without_changing_the_search() {
    // Fold both halves of an octahedron onto one another. The two
    // tips occupy exactly the same point but keep distinct identities.
    let points = [
        [1., 0., 0.],
        [0., 1., 0.],
        [-1., 0., 0.],
        [0., -1., 0.],
        [0., 0., 1.],
        [0., 0., 1.],
    ];
    let faces = [
        [0, 1, 4],
        [1, 2, 4],
        [2, 3, 4],
        [3, 0, 4],
        [1, 0, 5],
        [2, 1, 5],
        [3, 2, 5],
        [0, 3, 5],
    ];
    let mut all = Vec::new();
    for limit in [usize::MAX, 0, 1, 5] {
        let ShellInspection::Contacts {
            touches,
            crossings,
            coplanar_overlaps,
            pairs_examined,
            examples,
        } = inspect_indexed_shell(&points, &faces, 28, limit).unwrap()
        else {
            panic!("coincident faces")
        };
        assert_eq!(
            (touches, crossings, coplanar_overlaps, pairs_examined),
            (12, 0, 4, 28)
        );
        if limit == usize::MAX {
            assert_eq!(examples.len(), 16);
            for (i, example) in examples.iter().enumerate() {
                let [a, b] = example.pieces;
                assert_eq!((a.face, b.face), (i / 4, 4 + i % 4));
                assert_eq!(
                    example.relation,
                    if a.face + 4 == b.face {
                        TriangleRelation::CoplanarOverlap
                    } else {
                        TriangleRelation::Touching
                    }
                );
            }
            all = examples;
        } else {
            assert_eq!(examples, all[..limit]);
        }
    }
    assert_eq!(
        orient_indexed_shell(&points, &faces, 28),
        Err(ShellError::Contact {
            pieces: all[0].pieces,
            relation: all[0].relation
        })
    );
    assert!(matches!(
        inspect_indexed_shell(&points, &faces, 27, 8),
        Err(ShellError::Surface(PolygonSurfaceError::Surface {
            cause: SurfaceDistanceError::SearchLimit { examined: 27 },
            ..
        }))
    ));
    let mut crossing = points;
    crossing[5] = [0.25, 0.25, 1.];
    assert!(matches!(
        inspect_indexed_shell(&crossing, &faces, 28, 0),
        Ok(ShellInspection::Contacts { crossings: 1.., .. })
    ));
}
