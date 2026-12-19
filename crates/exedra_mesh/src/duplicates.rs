// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{PartitionError, PartitionIndices, SourceCorner, incidence::visit_loop};
use alloc::vec::Vec;
use core::{hash::BuildHasher, ops::Range};
use hashbrown::{DefaultHashBuilder, HashTable, hash_table::Entry};

/// One later occurrence of a polygon, aligned with its first occurrence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DuplicateFace {
    /// Source face offset of the later loop.
    pub face: usize,
    /// Corner on the earliest matching face that corresponds to corner zero of `face`.
    pub first: SourceCorner,
    /// Walk backward from `first` to follow the later loop, wrapping at the ends.
    /// When false, walk forward.
    pub reversed: bool,
}

/// Finds repeated polygon loops regardless of starting corner or winding.
///
/// Each later occurrence points directly to the first, in input order. Compare
/// the complete cyclic order of labels, including after optional remapping.
/// Different subdivisions or different edge orders through the same vertices
/// do not match. Loops with fewer than three corners or any repeated label
/// are skipped so each matching label identifies exactly one source corner.
///
/// This is a topology check. Positions, material assignments and corner data
/// are left to the caller. Opposite copies may be intentional two-sided faces.
/// Use [`PartitionIndices::Remapped`] with [`crate::WeldedPositions::remap`] to
/// compare across seams while retaining the source face and corner offsets.
///
/// Temporary storage scales with the distinct loops and the longest input loop.
/// No adjacency structure or mesh is required.
///
/// ```
/// use exedra_mesh::{PartitionIndices, duplicate_faces};
///
/// let loops = [[0_i32, 1, 2, 3], [2, 1, 0, 3]];
/// let copies = duplicate_faces(&loops, PartitionIndices::Original(4))?;
/// let copy = copies[0];
/// assert_eq!((copy.face, copy.first.face, copy.first.corner), (1, 0, 2));
/// assert!(copy.reversed);
/// # Ok::<(), exedra_mesh::PartitionError>(())
/// ```
///
/// # Errors
///
/// Returns the first invalid source index in face and corner order, including
/// on skipped loops. Indices must fit in `u32` and be in range before remapping.
pub fn duplicate_faces<I: Copy + Into<i64>>(
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
    indices: PartitionIndices<'_>,
) -> Result<Vec<DuplicateFace>, PartitionError> {
    let mut found = Vec::new();
    visit_duplicates(face_loops, indices, |hit| found.push(hit))?;
    Ok(found)
}

// Count non-short loops excluded by repeated labels. A facts pass can
// retain just the first match even when every face is a copy.
pub(crate) fn visit_duplicates<I: Copy + Into<i64>>(
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
    indices: PartitionIndices<'_>,
    mut hit: impl FnMut(DuplicateFace),
) -> Result<usize, PartitionError> {
    struct First {
        labels: Range<usize>,
        anchor: SourceCorner,
        reversed: bool,
    }

    let mut repeated = 0;
    let mut labels = Vec::new();
    let mut scratch = Vec::new();
    let mut seen = HashTable::<First>::new();
    let hasher = DefaultHashBuilder::default();
    for (face, input) in face_loops.into_iter().enumerate() {
        let start = labels.len();
        visit_loop(
            input.as_ref(),
            face,
            indices,
            core::convert::identity,
            |edge| {
                labels.push(edge.from);
                Ok(())
            },
        )?;
        let ring = &mut labels[start..];
        let n = ring.len();
        if n < 3 || repeats(ring, &mut scratch) {
            repeated += usize::from(n >= 3);
            labels.truncate(start);
            continue;
        }
        // The least label fixes the start. Its smaller neighbor fixes direction.
        let corner = ring.iter().enumerate().min_by_key(|&(_, v)| v).unwrap().0;
        ring.rotate_left(corner);
        let reversed = ring[1] > ring[n - 1];
        if reversed {
            ring[1..].reverse();
        }
        let key = start..labels.len();
        match seen.entry(
            hasher.hash_one(&labels[key.clone()]),
            |other| labels[other.labels.clone()] == labels[key.clone()],
            |other| hasher.hash_one(&labels[other.labels.clone()]),
        ) {
            Entry::Vacant(slot) => {
                slot.insert(First {
                    labels: key,
                    anchor: SourceCorner { face, corner },
                    reversed,
                });
            }
            Entry::Occupied(slot) => {
                let first = slot.get();
                let reversed = reversed != first.reversed;
                // Move from the shared anchor back to the later loop's corner zero.
                let offset = if reversed { corner } else { n - corner };
                hit(DuplicateFace {
                    face,
                    first: SourceCorner {
                        face: first.anchor.face,
                        corner: (first.anchor.corner + offset) % n,
                    },
                    reversed,
                });
                labels.truncate(start);
            }
        }
    }
    Ok(repeated)
}

fn repeats(ring: &[u32], scratch: &mut Vec<u32>) -> bool {
    // Common triangles and quads avoid a search or scratch allocation.
    match ring {
        [a, b, c] => return a == b || a == c || b == c,
        [a, b, c, d] => return a == b || a == c || a == d || b == c || b == d || c == d,
        _ => {}
    }
    if ring.len() <= 8 {
        return ring.iter().enumerate().any(|(i, v)| ring[..i].contains(v));
    }
    scratch.clear();
    scratch.extend_from_slice(ring);
    scratch.sort_unstable();
    scratch.windows(2).any(|pair| pair[0] == pair[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PartitionIndices::{Original, Remapped};
    use alloc::vec;

    #[test]
    fn reversed_twins_can_look_closed_to_an_edge_check() {
        let faces = [[1, 2, 0], [1, 0, 2]];
        let edges = crate::inspect_indexed_edges(faces, Original(3)).unwrap();
        assert_eq!(edges.counts().opposite, 3);
        assert_eq!(
            duplicate_faces(faces, Original(3)).unwrap(),
            [DuplicateFace {
                face: 1,
                first: SourceCorner { face: 0, corner: 0 },
                reversed: true,
            }]
        );
    }

    #[test]
    fn remapped_matches_keep_original_corner_offsets_and_skip_collapsed_faces() {
        let faces: &[&[i32]] = &[
            &[],
            &[0, 1],
            &[0, 1, 2, 3],
            &[4, 5, 6, 7],
            &[7, 6, 5, 4],
            &[0, 1, 4, 2],
            &[0, 1, 4, 2],
        ];
        let labels = [9, u32::MAX, 7, 4, 7, 4, 9, u32::MAX];
        let found = duplicate_faces(faces, Remapped(&labels)).unwrap();
        assert_eq!(
            found,
            [
                DuplicateFace {
                    face: 3,
                    first: SourceCorner { face: 2, corner: 2 },
                    reversed: false
                },
                DuplicateFace {
                    face: 4,
                    first: SourceCorner { face: 2, corner: 1 },
                    reversed: true
                },
            ]
        );
        let original = duplicate_faces(faces, Original(8)).unwrap();
        assert_eq!(
            original.iter().map(|hit| hit.face).collect::<Vec<_>>(),
            [4, 6]
        );
    }

    #[test]
    fn validate_even_short_and_repeated_loops() {
        for (raw, corner) in [
            (vec![-1_i64], 0),
            (vec![1, 1, 4], 2),
            (vec![0, 1, 1_i64 << 32], 2),
        ] {
            let error = duplicate_faces([&[0, 1, 2][..], &raw], Remapped(&[0; 4])).unwrap_err();
            assert_eq!(
                error,
                PartitionError {
                    face: 1,
                    corner,
                    index: raw[corner],
                    vertex_count: 4
                }
            );
        }
    }

    #[test]
    fn long_loops_check_interior_labels_and_repeats() {
        let original: Vec<_> = (0..1024).collect();
        let mut changed = original.clone();
        changed.swap(800, 801);
        let mut repeated = original.clone();
        repeated[801] = 800;
        let mut copy = original.clone();
        copy.rotate_left(999);
        let found = duplicate_faces(
            [&original, &changed, &repeated, &repeated, &copy],
            Original(1024),
        )
        .unwrap();
        assert_eq!(
            found,
            [DuplicateFace {
                face: 4,
                first: SourceCorner {
                    face: 0,
                    corner: 999
                },
                reversed: false
            }]
        );
    }

    #[test]
    fn every_pentagon_order_agrees_with_direct_corner_matching() {
        // Start with a rotated, reversed representative. Interleave all 12
        // distinct cycles, each with ten possible starts and directions.
        let mut faces = Vec::new();
        for mut code in (0..120).rev() {
            let mut face = [4_u32, 1, 3, 0, 2];
            for i in 0..5 {
                face.swap(i, i + code % (5 - i));
                code /= 5 - i;
            }
            faces.push(face);
        }
        let actual = duplicate_faces(&faces, Original(5)).unwrap();
        let mut expected = Vec::new();
        for (face, current) in faces.iter().enumerate() {
            'search: for (first, prior) in faces[..face].iter().enumerate() {
                for corner in 0..5 {
                    for step in [1, 4] {
                        if (0..5).all(|i| current[i] == prior[(corner + step * i) % 5]) {
                            expected.push(DuplicateFace {
                                face,
                                first: SourceCorner {
                                    face: first,
                                    corner,
                                },
                                reversed: step == 4,
                            });
                            break 'search;
                        }
                    }
                }
            }
        }
        assert_eq!(expected.len(), 108);
        assert_eq!(actual, expected);
    }
}
