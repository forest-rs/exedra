// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{FaceCompactionError, Range, Vec, visit_faces};

/// Correspondence for removing explicit source faces from packed polygons.
///
/// Retained faces and corners stay in source order. Copy the same ranges
/// for every buffer in each domain, including independent attribute indices.
/// All point rows, including newly unused points, keep their original indices.
/// Use [`crate::FaceCompactor`] when vertex renumbering is wanted.
///
/// Inspect attributes before choosing which [`crate::duplicate_faces`] to
/// remove. This example keeps an intentional reverse-wound copy.
///
/// ```
/// use exedra_mesh::{FaceRemoval, PartitionIndices, duplicate_faces};
///
/// let faces = [[4_i32, 1, 2], [1, 2, 4], [2, 1, 4]];
/// let copies = duplicate_faces(&faces, PartitionIndices::Original(5))?;
/// let remove = copies.iter().filter(|copy| !copy.reversed).map(|copy| copy.face);
/// let plan = FaceRemoval::new(&[3; 3], faces.as_flattened().len(), remove)?;
/// let mut indices = Vec::with_capacity(plan.corner_count());
/// for (_, corners) in plan.retained_ranges() {
///     indices.extend_from_slice(&faces.as_flattened()[corners]);
/// }
/// assert_eq!(indices, [4, 1, 2, 2, 1, 4]);
/// assert_eq!(plan.output_face(2), Some(1));
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
#[derive(Clone, Debug)]
pub struct FaceRemoval {
    runs: Vec<Run>,
    faces: usize,
    corners: usize,
}

#[derive(Clone, Debug)]
struct Run {
    faces: Range<usize>,
    corners: Range<usize>,
    output_start: usize,
}

impl FaceRemoval {
    /// Plan removal of zero-based source face offsets in any order.
    ///
    /// Repeated requests remove a face once. An empty selection keeps every
    /// face, including empty and short loops. Supply the original corner
    /// counts and packed index buffer length. This checks only the layout,
    /// leaving index values and geometric validity to the caller.
    ///
    /// Construction takes linear time in the face and selection counts,
    /// using a temporary bit per source face. The result stores one entry
    /// per contiguous run of retained faces and borrows no input buffers.
    ///
    /// # Errors
    ///
    /// Reports the first out-of-range selection entry, then checks every
    /// count, including removed faces, against `index_count`.
    pub fn new<C: Copy + TryInto<usize>>(
        face_counts: &[C],
        index_count: usize,
        remove: impl IntoIterator<Item = usize>,
    ) -> Result<Self, FaceCompactionError> {
        let face_count = face_counts.len();
        let mut removed = alloc::vec![0_u64; face_count.div_ceil(64)];
        for (selection, face) in remove.into_iter().enumerate() {
            if face >= face_count {
                return Err(FaceCompactionError::InvalidFace {
                    selection,
                    face,
                    face_count,
                });
            }
            removed[face / 64] |= 1 << (face % 64);
        }
        // Mark padding as removed. Count each retained face preceded by a
        // removal, treating the beginning of the buffer as a removal too.
        // This sizes the run table once even for alternating selections.
        if !face_count.is_multiple_of(64) {
            removed[face_count / 64] |= u64::MAX << (face_count % 64);
        }
        let mut run_count = 0;
        let mut previous = 1;
        for &word in &removed {
            let starts = !word & ((word << 1) | previous);
            run_count += starts.count_ones() as usize;
            previous = word >> 63;
        }
        let mut runs: Vec<Run> = Vec::with_capacity(run_count);
        let mut faces = 0;
        let mut corners = 0;
        visit_faces(face_counts.iter().copied(), index_count, |face, range| {
            if removed[face / 64] & (1 << (face % 64)) != 0 {
                return;
            }
            if let Some(last) = runs.last_mut().filter(|r| r.faces.end == face) {
                last.faces.end += 1;
                last.corners.end = range.end;
            } else {
                runs.push(Run {
                    faces: face..face + 1,
                    corners: range.clone(),
                    output_start: faces,
                });
            }
            faces += 1;
            corners += range.len();
        })?;
        debug_assert_eq!(runs.len(), run_count, "retained face transitions");
        Ok(Self {
            runs,
            faces,
            corners,
        })
    }

    /// Number of retained faces.
    #[must_use]
    pub fn face_count(&self) -> usize {
        self.faces
    }

    /// Number of retained corners.
    #[must_use]
    pub fn corner_count(&self) -> usize {
        self.corners
    }

    /// Maximal contiguous source ranges in output order.
    ///
    /// Each pair contains a nonempty face range for counts and face data,
    /// and the corresponding corner range for indices and corner data.
    /// The latter can be empty when retaining zero-corner faces.
    pub fn retained_ranges(
        &self,
    ) -> impl ExactSizeIterator<Item = (Range<usize>, Range<usize>)> + Clone + '_ {
        self.runs
            .iter()
            .map(|r| (r.faces.clone(), r.corners.clone()))
    }

    /// Translate a source face offset to its retained offset, for example
    /// to update a material subset. Returns `None` for a removed or missing
    /// face. Lookup is logarithmic in the number of retained runs.
    #[must_use]
    pub fn output_face(&self, source: usize) -> Option<usize> {
        let i = self.runs.partition_point(|r| r.faces.end <= source);
        let run = self.runs.get(i)?;
        (source >= run.faces.start).then(|| run.output_start + (source - run.faces.start))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{PartitionIndices, duplicate_faces, indexed_face_quality};

    #[test]
    fn remove_reviewed_copies_and_collapses_while_keeping_the_back_face() {
        let points = [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 0.],
            [1., 1., 0.],
        ];
        let loops = [[0_i32, 1, 2], [1, 2, 0], [0, 3, 4], [2, 1, 0]];
        let labels = PartitionIndices::Original(points.len());
        let copies = duplicate_faces(loops.iter(), labels).unwrap();
        let same = copies
            .iter()
            .filter(|hit| !hit.reversed)
            .map(|hit| hit.face);
        let collapsed = indexed_face_quality(&points, loops.iter())
            .map(Result::unwrap)
            .filter(|q| q.shortest_edge == 0.)
            .map(|q| q.face);
        let plan = FaceRemoval::new(&[3; 4], 12, collapsed.chain(same).chain([2])).unwrap();
        let materials = [10, 10, 10, 20];
        let uv = [5, 8, 1, 1, 3, 2, 4, 5, 6, 9, 8, 7];
        let runs = plan.retained_ranges();
        let kept: Vec<_> = runs.clone().flat_map(|(faces, _)| faces).collect();
        assert_eq!(kept, [0, 3]);
        assert_eq!(
            kept.iter().map(|&i| materials[i]).collect::<Vec<_>>(),
            [10, 20]
        );
        assert_eq!(
            runs.flat_map(|(_, corners)| &uv[corners])
                .copied()
                .collect::<Vec<_>>(),
            [5, 8, 1, 9, 8, 7]
        );
        let remaining = duplicate_faces(kept.iter().map(|&i| loops[i]), labels).unwrap();
        assert_eq!(remaining.len(), 1);
        assert!(remaining[0].reversed);
        assert_eq!(plan.output_face(3), Some(remaining[0].face));
    }

    #[test]
    fn retained_ranges_match_independent_gathers_across_word_boundaries() {
        for n in [0, 1, 63, 64, 65, 127, 128, 129] {
            let counts: Vec<_> = (0..n).map(|i| i % 5).collect();
            let total = counts.iter().sum::<usize>();
            for step in [1, 2, 3, 63, 64, 65, 130] {
                for start in [0, 1, 63, 64, n] {
                    let remove = (start..n).step_by(step);
                    let mut keep = alloc::vec![true;n];
                    for face in remove.clone() {
                        keep[face] = false;
                    }
                    let plan = FaceRemoval::new(&counts, total, remove).unwrap();
                    let mut faces = Vec::new();
                    let mut corners = Vec::new();
                    let mut offset = 0;
                    for (face, &count) in counts.iter().enumerate() {
                        assert_eq!(plan.output_face(face), keep[face].then_some(faces.len()));
                        if keep[face] {
                            faces.push(face);
                            corners.extend(offset..offset + count);
                        }
                        offset += count;
                    }
                    assert_eq!(plan.output_face(n), None);
                    assert_eq!(plan.output_face(usize::MAX), None);
                    assert_eq!(plan.face_count(), faces.len());
                    assert_eq!(plan.corner_count(), corners.len());
                    assert!(plan.retained_ranges().flat_map(|(f, _)| f).eq(faces));
                    assert!(plan.retained_ranges().flat_map(|(_, c)| c).eq(corners));
                    let run_count = keep
                        .iter()
                        .enumerate()
                        .filter(|&(i, &k)| k && (i == 0 || !keep[i - 1]))
                        .count();
                    assert_eq!(plan.retained_ranges().len(), run_count);
                }
            }
        }
    }

    #[test]
    fn invalid_selection_and_removed_counts_retain_source_context() {
        assert_eq!(
            FaceRemoval::new(&[3, 4], 7, [1, 1, 2]).unwrap_err(),
            FaceCompactionError::InvalidFace {
                selection: 2,
                face: 2,
                face_count: 2
            }
        );
        assert_eq!(
            FaceRemoval::new(&[3, -1], 3, [1]).unwrap_err(),
            FaceCompactionError::InvalidCornerCount { face: 1 }
        );
        assert_eq!(
            FaceRemoval::new(&[3, usize::MAX], 3, [1]).unwrap_err(),
            FaceCompactionError::FaceOutsideIndexBuffer {
                face: 1,
                start: 3,
                corner_count: usize::MAX,
                index_count: 3
            }
        );
        assert_eq!(
            FaceRemoval::new(&[3], 4, [0]).unwrap_err(),
            FaceCompactionError::UnusedIndices {
                used: 3,
                index_count: 4
            }
        );
    }
}
