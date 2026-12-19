// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::{MeshBuilder, NormalWeightMode};

const X: [f32; 3] = [1., 0., 0.];
const Y: [f32; 3] = [0., 1., 0.];
const Z: [f32; 3] = [0., 0., 1.];
const POINTS: [[f32; 3]; 5] = [[0.; 3], X, Y, Z, [0., -1., 0.]];

#[test]
fn matches_mesh_for_concave_polygon_and_transitive_fan() {
    let points = [
        [0., 0., 0.],
        [2., 0., 0.],
        [2., 1., 0.],
        [1., 1., 0.],
        [1., 2., 0.],
        [0., 2., 0.],
        [2., 1.25, 1.],
        [1., 1., 1.],
        [0., 2., 1.],
    ];
    let loops: &[&[u32]] = &[&[0, 1, 2, 3, 4, 5], &[3, 2, 6, 7], &[3, 7, 8]];
    let mut builder = MeshBuilder::new();
    for point in points {
        builder.push_vertex(point);
    }
    for face in loops {
        builder.add_face(face).unwrap();
    }
    let built = builder.build().unwrap();
    for weight_mode in [
        NormalWeightMode::Area,
        NormalWeightMode::Angle,
        NormalWeightMode::AngleArea,
    ] {
        for auto_sharp_angle_degrees in [None, Some(45.), Some(180.)] {
            let normals = NormalParams {
                weight_mode,
                auto_sharp_angle_degrees,
            };
            let params = IndexedNormalParams {
                normals,
                ..IndexedNormalParams::default()
            };
            let actual = indexed_corner_normals(&points, loops.iter().copied(), &params).unwrap();
            let expected = built.mesh.derive_corner_normals(&normals);
            let mut values = Vec::new();
            for edges in &built.face_edge_ids {
                // Mesh corner IDs address the destination of each loop edge.
                for &corner in edges.iter().cycle().skip(edges.len() - 1).take(edges.len()) {
                    values.push(expected.get(corner).unwrap());
                }
            }
            assert_eq!(actual, values, "{normals:?}");
            assert_eq!(
                actual,
                indexed_corner_normals(&points, loops, &params).unwrap()
            );
        }
    }
}

#[test]
fn signed_closing_edge_obeys_either_sharp_flag_and_strict_threshold() {
    let faces: &[[i32; 3]] = &[[1, 2, 0], [1, 0, 3]];
    let mut params = IndexedNormalParams::default();
    let smooth = indexed_corner_normals(&POINTS, faces, &params).unwrap();
    let unsigned: &[[u32; 3]] = &[[1, 2, 0], [1, 0, 3]];
    assert_eq!(
        smooth,
        indexed_corner_normals(&POINTS, unsigned, &params).unwrap()
    );
    assert_eq!(smooth[0], smooth[3]);
    assert_eq!(smooth[2], smooth[4]);
    assert!(
        smooth[0][1] > 0. && smooth[0][2] > 0.,
        "shared edge must smooth"
    );

    params.normals.auto_sharp_angle_degrees = Some(90.);
    assert_eq!(
        indexed_corner_normals(&POINTS, faces, &params).unwrap(),
        smooth
    );
    let flat = [Z, Z, Z, Y, Y, Y];
    params.normals.auto_sharp_angle_degrees = Some(89.);
    assert_eq!(
        indexed_corner_normals(&POINTS, faces, &params).unwrap(),
        flat
    );
    for index in [2, 3] {
        let mut flags = [false; 6];
        flags[index] = true;
        let params = IndexedNormalParams {
            sharp_edges: Some(&flags),
            ..IndexedNormalParams::default()
        };
        assert_eq!(
            indexed_corner_normals(&POINTS, faces, &params).unwrap(),
            flat
        );
    }
}

#[test]
fn point_contacts_inconsistent_winding_and_third_incidence_are_barriers() {
    let derive = |faces: &[[i32; 3]]| {
        indexed_corner_normals(&POINTS, faces, &IndexedNormalParams::default()).unwrap()
    };
    assert_eq!(derive(&[[0, 1, 2], [0, 3, 4]]), [Z, Z, Z, X, X, X]);
    let neg_y = [0., -1., 0.];
    assert_eq!(
        derive(&[[0, 1, 2], [0, 1, 3]]),
        [Z, Z, Z, neg_y, neg_y, neg_y]
    );
    let neg_z = [0., 0., -1.];
    assert_eq!(
        derive(&[[0, 1, 2], [1, 0, 3], [0, 1, 4]]),
        [Z, Z, Z, Y, Y, Y, neg_z, neg_z, neg_z]
    );
}

#[test]
fn labels_match_split_edges_without_changing_area_weights() {
    let points = [[0.; 3], X, Y, Z, [2., 0., 0.], [0.; 3]];
    let faces = [[0, 1, 2], [4, 5, 3]];
    let mut params = IndexedNormalParams::default();
    assert_eq!(
        indexed_corner_normals(&points, faces, &params).unwrap(),
        [Z, Z, Z, Y, Y, Y]
    );
    params.normals.weight_mode = NormalWeightMode::Area;
    params.vertex_labels = Some(&[5, u32::MAX, 3, 4, u32::MAX, 5]);
    let shared = narrow(normalize([0., 2., 1.]).unwrap());
    assert_eq!(
        indexed_corner_normals(&points, faces, &params).unwrap(),
        [shared, shared, Z, shared, shared, Y]
    );
}

#[test]
fn bad_indices_preserve_source_location_and_value() {
    for index in [-1, i64::from(u32::MAX), i64::from(u32::MAX) + 1] {
        let faces = [[0, 1, 2], [0, index, 3]];
        let error =
            indexed_corner_normals(&POINTS, faces, &IndexedNormalParams::default()).unwrap_err();
        assert_eq!(
            error,
            IndexedNormalError::InvalidIndex {
                source: SourceCorner { face: 1, corner: 1 },
                index,
                vertex_count: 5
            }
        );
    }
    let signed = [[0_i32, 1, -4]];
    assert!(
        matches!(
            indexed_corner_normals(&POINTS, signed, &IndexedNormalParams::default()),
            Err(IndexedNormalError::InvalidIndex { index: -4, .. })
        ),
        "negative signed index must fail"
    );
}

#[test]
fn checked_geometry_and_cancelling_normal_errors() {
    let mut points = POINTS;
    points[3] = [f32::NAN, 1., 0.];
    let derive =
        |faces: &[&[i32]]| indexed_corner_normals(&points, faces, &IndexedNormalParams::default());
    assert!(
        derive(&[]).unwrap().is_empty(),
        "empty input has no normals"
    );
    assert_eq!(derive(&[&[0, 1, 2]]).unwrap(), [Z; 3]);
    assert_eq!(
        derive(&[&[0, 1, 3]]),
        Err(IndexedNormalError::NonFinitePosition {
            source: SourceCorner { face: 0, corner: 2 },
            index: 3
        })
    );
    for face in [&[][..], &[1], &[1, 2], &[4, 0, 2]] {
        assert_eq!(
            derive(&[face]),
            Err(IndexedNormalError::DegenerateFace { face: 0 })
        );
    }
    assert_eq!(
        derive(&[&[0, 1, 2, 0]]),
        Err(IndexedNormalError::CoincidentEdge {
            source: SourceCorner { face: 0, corner: 3 }
        })
    );
    assert_eq!(
        derive(&[&[0, 1, 2], &[1, 0, 2]]),
        Err(IndexedNormalError::UndefinedNormal {
            source: SourceCorner { face: 0, corner: 0 }
        })
    );
}

#[test]
fn malformed_options_are_rejected() {
    let derive =
        |params: IndexedNormalParams<'_>| indexed_corner_normals(&POINTS, [[0, 1, 2]], &params);
    let mut params = IndexedNormalParams::default();
    params.normals.auto_sharp_angle_degrees = Some(f32::NAN);
    assert_eq!(derive(params), Err(IndexedNormalError::InvalidSharpAngle));
    params.normals.auto_sharp_angle_degrees = None;
    params.sharp_edges = Some(&[true, false]);
    assert_eq!(
        derive(params),
        Err(IndexedNormalError::SharpEdgeCount {
            expected: 3,
            actual: 2
        })
    );
    params.sharp_edges = None;
    params.vertex_labels = Some(&[1, 2, 3]);
    assert_eq!(
        derive(params),
        Err(IndexedNormalError::VertexLabelCount {
            expected: 5,
            actual: 3
        })
    );
    params.vertex_labels = Some(&[1, 2, 1, 4, 5]);
    assert_eq!(
        derive(params),
        Err(IndexedNormalError::RepeatedLabel {
            source: SourceCorner { face: 0, corner: 2 },
            first: 0,
            label: 1
        })
    );
}

#[test]
fn streaming_loops_keep_source_errors_and_smooth_a_large_fan() {
    let params = IndexedNormalParams::default();
    // An unbounded size hint cannot be a capacity. Stop on the first bad face.
    let malformed = core::iter::repeat([0, 1, -1]);
    assert!(matches!(
        indexed_corner_normals(&POINTS, malformed, &params),
        Err(IndexedNormalError::InvalidIndex {
            source: SourceCorner { face: 0, corner: 2 },
            index: -1,
            ..
        })
    ));
    let mut points = alloc::vec![[0.; 3]];
    points.extend((0..=4096).map(|i| [1., i as f32, 0.]));
    let fan = (1..=4096).map(|i| [0, i, i + 1]);
    let expected = indexed_corner_normals(&points, fan.clone(), &params).unwrap();
    let streaming = indexed_corner_normals(&points, fan.filter(|_| true), &params).unwrap();
    assert_eq!(expected.len(), 4096 * 3);
    assert!(expected.iter().all(|n| *n == Z));
    assert_eq!(streaming, expected);
}
