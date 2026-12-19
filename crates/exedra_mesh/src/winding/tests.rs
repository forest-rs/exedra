// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;

#[test]
fn borrowed_loops_choose_a_minimum_per_component() {
    let flat = [
        0_i32, 1, 2, 3, 10, 11, 12, 6, 7, 8, 2, 0, 3, 6, 7, 9, 3, 0, 4,
    ];
    let ranges = [0..3, 3..7, 7..10, 10..13, 13..16, 16..19];
    let loops = ranges.iter().map(|range| &flat[range.clone()]);
    let winding = repair_indexed_winding(loops, 13).unwrap();
    assert_eq!(winding.flipped_faces(), [0, 4]);
    let unsigned = flat.map(|index| index as u32);
    assert_eq!(
        repair_indexed_winding(ranges.into_iter().map(|range| &unsigned[range]), 13),
        Ok(winding)
    );
    assert!(
        repair_indexed_winding(core::iter::empty::<&[u32]>(), 0)
            .unwrap()
            .flipped_faces()
            .is_empty()
    );
}

#[test]
fn a_tie_uses_the_first_face_even_when_it_joins_a_larger_component() {
    // The shared edges are visited as [0,1], [2,3], then [4,5].
    let faces = [[6, 4, 5, 7], [4, 5, 1, 0], [0, 1, 3, 2], [2, 8, 9, 3]];
    let winding = repair_indexed_winding(faces, 10).unwrap();
    assert_eq!(winding.flipped_faces(), [1, 2]);
}

#[test]
fn every_cube_winding_returns_the_smaller_correction() {
    let cube = [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ];
    let complement = (1_u32 << cube.len()) - 1;
    for mask in 0..=complement {
        let mut faces = cube;
        for (face, indices) in faces.iter_mut().enumerate() {
            if mask & (1 << face) != 0 {
                indices[1..].reverse();
            }
        }
        let expected = if mask.count_ones() > 3 || (mask.count_ones() == 3 && mask & 1 != 0) {
            mask ^ complement
        } else {
            mask
        };
        let repaired = repair_indexed_winding(faces.iter(), 8).unwrap();
        let actual = repaired
            .flipped_faces()
            .iter()
            .fold(0, |result, face| result | (1 << face));
        assert_eq!(actual, expected, "authored reversals {mask:06b}");
        for &face in repaired.flipped_faces() {
            faces[face][1..].reverse();
        }
        assert!(
            repair_indexed_winding(faces, 8)
                .unwrap()
                .flipped_faces()
                .is_empty()
        );
    }
}

#[test]
fn contradictory_cycles_identify_the_edge_whose_constraint_fails() {
    // The three quads form a strip whose ends join with a half twist.
    let mobius = [[0, 2, 3, 1], [2, 4, 5, 3], [4, 1, 0, 5]];
    assert_eq!(
        repair_indexed_winding(mobius, 6),
        Err(IndexedWindingError::OrientationConflict {
            endpoints: [4, 5],
            uses: [
                SourceCorner { face: 1, corner: 1 },
                SourceCorner { face: 2, corner: 3 },
            ],
        })
    );
    // Distinct edges of the same pair of faces can also disagree.
    let faces: [&[u32]; 2] = [&[0, 1, 2, 3], &[0, 1, 4, 3, 2, 5]];
    assert_eq!(
        repair_indexed_winding(faces, 6),
        Err(IndexedWindingError::OrientationConflict {
            endpoints: [2, 3],
            uses: [
                SourceCorner { face: 0, corner: 2 },
                SourceCorner { face: 1, corner: 3 },
            ],
        })
    );
}

#[test]
fn nonmanifold_edges_report_distinct_source_occurrences_and_multiplicity() {
    let faces = [[1, 2, 0], [0, 1, 3], [1, 0, 4], [0, 1, 5]];
    assert_eq!(
        repair_indexed_winding(faces, 6),
        Err(IndexedWindingError::NonManifoldEdge {
            endpoints: [0, 1],
            uses: [
                SourceCorner { face: 0, corner: 2 },
                SourceCorner { face: 1, corner: 0 },
                SourceCorner { face: 2, corner: 0 },
            ],
            count: 4,
        })
    );
}

#[test]
fn repeated_edge_detection_covers_either_direction_and_later_faces() {
    for loop_ in [[0, 1, 3, 0, 1, 4], [0, 1, 3, 1, 0, 4]] {
        let faces: [&[u32]; 3] = [&[1, 0, 2], &[0, 1, 5], &loop_];
        assert_eq!(
            repair_indexed_winding(faces, 6),
            Err(IndexedWindingError::RepeatedEdge {
                endpoints: [0, 1],
                uses: [
                    SourceCorner { face: 2, corner: 0 },
                    SourceCorner { face: 2, corner: 3 },
                ],
            })
        );
    }
}

#[test]
fn malformed_faces_report_where_the_original_loop_failed() {
    for indices in [&[][..], &[0][..], &[0, 1][..]] {
        assert_eq!(
            repair_indexed_winding([&[0, 1, 2][..], indices], 3),
            Err(IndexedWindingError::TooFewCorners {
                face: 1,
                corner_count: indices.len()
            })
        );
    }
    assert_eq!(
        repair_indexed_winding([[0, 1, 2, 0]], 3),
        Err(IndexedWindingError::SelfEdge {
            source: SourceCorner { face: 0, corner: 3 },
            index: 0,
        })
    );
    assert_eq!(
        repair_indexed_winding([[0, 0, -1]], 3),
        Err(IndexedWindingError::SelfEdge {
            source: SourceCorner { face: 0, corner: 0 },
            index: 0,
        })
    );
}

#[test]
fn invalid_index_diagnostics_preserve_signed_and_wide_values() {
    let invalid = |index, vertex_count| IndexedWindingError::InvalidIndex {
        source: SourceCorner { face: 1, corner: 1 },
        index,
        vertex_count,
    };
    for index in [i32::MIN, -1, 3, i32::MAX] {
        assert_eq!(
            repair_indexed_winding([[0, 1, 2], [0, index, 2]], 3),
            Err(invalid(i64::from(index), 3))
        );
    }
    assert_eq!(
        repair_indexed_winding([[0, 1, 2], [0, u32::MAX, 2]], 3),
        Err(invalid(i64::from(u32::MAX), 3))
    );
    let beyond_u32 = i64::from(u32::MAX) + 2;
    assert_eq!(
        repair_indexed_winding([[0, 1, 2], [0, beyond_u32, 2]], usize::MAX),
        Err(invalid(beyond_u32, usize::MAX))
    );
    if let Ok(count) = usize::try_from(i64::from(u32::MAX) + 1) {
        assert_eq!(
            repair_indexed_winding([[0, 2, u32::MAX], [0, 1, u32::MAX]], count)
                .unwrap()
                .flipped_faces(),
            [1]
        );
    }
}

#[test]
fn long_strip_uses_source_offsets_and_keeps_the_majority_winding() {
    let count = 20_000_u32;
    let faces = (0..count).map(|face| {
        let i = 2 * face;
        let mut corners = [i, i + 2, i + 3, i + 1];
        if face % 3 == 0 {
            corners[1..].reverse();
        }
        corners
    });
    let winding = repair_indexed_winding(faces, 2 * count as usize + 2).unwrap();
    assert!(
        winding
            .flipped_faces()
            .iter()
            .copied()
            .eq((0..count as usize).step_by(3))
    );
}

#[test]
fn repair_preserves_corner_and_outgoing_edge_correspondence_for_normals() {
    use crate::{IndexedNormalParams, indexed_corner_normals};
    let positions = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut faces = [[0, 1, 2], [0, 1, 3]];
    let mut flags = [[false; 3], [true, false, false]];
    let repair = repair_indexed_winding(faces.iter(), positions.len()).unwrap();
    for &face in repair.flipped_faces() {
        faces[face][1..].reverse();
        flags[face].reverse();
    }
    let smooth =
        indexed_corner_normals(&positions, faces.iter(), &IndexedNormalParams::default()).unwrap();
    assert_eq!(smooth[0], smooth[3]);
    assert_eq!(smooth[1], smooth[5]);
    let sharp = indexed_corner_normals(
        &positions,
        faces.iter(),
        &IndexedNormalParams {
            sharp_edges: Some(flags.as_flattened()),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sharp[0], [0., 0., 1.]);
    assert_eq!(sharp[3], [0., 1., 0.]);
}

#[test]
fn mirrored_halves_need_a_shared_seam_to_propagate_orientation() {
    // Two open half-boxes. Reflection preserves the copied index order but
    // turns the second half inside out. Each half has its own seam vertices.
    let ring = |x| {
        [
            [x, -1., -0.25],
            [x, 1., -0.25],
            [x, 1., 0.25],
            [x, -1., 0.25],
        ]
    };
    let positions = [ring(0.), ring(1.), ring(-0.), ring(-1.)];
    let positions = positions.as_flattened();
    let half = [
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
        [4, 5, 6, 7],
    ];
    let mut split: Vec<[u32; 4]> = half
        .into_iter()
        .chain(half.map(|face| face.map(|i| i + 8)))
        .collect();
    assert!(
        repair_indexed_winding(&split, positions.len())
            .unwrap()
            .flipped_faces()
            .is_empty()
    );

    // Match the seam for connectivity only. Keep source rows for attributes.
    let weld = crate::weld_positions(positions, 0.0).unwrap();
    let analyze = |faces: &[[u32; 4]]| {
        let joined = faces
            .iter()
            .map(|face| face.map(|i| weld.remap()[i as usize]));
        repair_indexed_winding(joined, weld.representatives().len()).unwrap()
    };
    let repair = analyze(&split);
    assert_eq!(repair.flipped_faces(), [5, 6, 7, 8, 9]);
    for &face in repair.flipped_faces() {
        split[face][1..].reverse();
    }
    assert!(analyze(&split).flipped_faces().is_empty());
    assert_eq!(split[9], [12, 15, 14, 13]);
}
