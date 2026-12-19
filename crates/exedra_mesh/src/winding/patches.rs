// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec;
use alloc::vec::Vec;

use super::{Face, balance_faces, should_flip};
use crate::partition::scatter_faces;
use crate::{FacePartition, IndexedEdges, SourceCorner};

/// An edge whose orientation contradicts an earlier path through the patch.
///
/// This is a witness to inconsistent constraints. Any edge on the cycle
/// could be involved in the underlying defect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WindingConflict {
    /// Sorted endpoint labels, after optional remapping.
    pub endpoints: [u32; 2],
    /// Original outgoing corners in source face order.
    pub uses: [SourceCorner; 2],
}

impl core::fmt::Display for WindingConflict {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "winding conflict on edge {:?} between {:?}",
            self.endpoints, self.uses
        )
    }
}

impl core::error::Error for WindingConflict {}

/// One connected set of winding constraints, including isolated faces.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WindingPatch<'a> {
    /// Original face offsets in ascending order.
    pub faces: &'a [usize],
    /// Minimum reversals in source order, or the first contradiction in edge order.
    ///
    /// A tie keeps the earliest face unchanged. Apply the same corner permutations
    /// as for [`crate::IndexedWinding::flipped_faces`]. Success describes only the
    /// two-use constraints, even for a patch containing malformed loops.
    pub flipped_faces: Result<&'a [usize], WindingConflict>,
}

/// Compact result of [`IndexedEdges::winding_patches`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WindingPatches {
    partition: FacePartition,
    flipped: Vec<usize>,
    flip_offsets: Vec<usize>,
    // Both conflict tables stay empty for consistent inputs.
    conflict_ids: Vec<Option<usize>>,
    conflicts: Vec<WindingConflict>,
}

impl WindingPatches {
    /// Visit patches in increasing order of first source face without allocating.
    pub fn patches(&self) -> impl ExactSizeIterator<Item = WindingPatch<'_>> {
        self.partition.components().enumerate().map(|(i, faces)| {
            let flipped_faces = match self.conflict_ids.get(i) {
                Some(Some(id)) => Err(self.conflicts[*id]),
                _ => Ok(&self.flipped[self.flip_offsets[i]..self.flip_offsets[i + 1]]),
            };
            WindingPatch {
                faces,
                flipped_faces,
            }
        })
    }
}

impl IndexedEdges {
    /// Discover where winding can propagate and solve each patch independently.
    ///
    /// Only non-self edges used once by each of two distinct faces constrain
    /// their relative winding. Same-direction uses require opposite flip choices.
    /// Boundary, collapsed, repeated and higher-incidence edges impose no
    /// constraints. Their faces can still connect through other edges. Every
    /// input face occurs once, including empty loops as singleton patches.
    ///
    /// Unlike [`crate::partition_faces`], three faces meeting only along one
    /// edge form three patches. Unlike [`crate::repair_indexed_winding`], a
    /// contradiction suppresses flips only in its own patch. Neither the patch
    /// nor the flip set establishes manifoldness, closure or outward orientation.
    /// Inspect [`Self::short_faces`] and [`Self::edges`] before applying edits.
    ///
    /// Reuses the existing edge ordering without sorting again. Additional
    /// storage is linear in the face count. No source data is modified.
    ///
    /// ```
    /// use exedra_mesh::{PartitionIndices, inspect_indexed_edges};
    ///
    /// let faces = [[0, 1, 2], [1, 0, 3], [0, 1, 4], [1, 2, 5]];
    /// let report = inspect_indexed_edges(faces, PartitionIndices::Original(6))?;
    /// let patches = report.winding_patches();
    /// let mut iter = patches.patches();
    /// assert_eq!(iter.len(), 3);
    /// let first = iter.next().unwrap();
    /// assert_eq!(first.faces, &[0, 3]);
    /// assert_eq!(first.flipped_faces?, &[3]);
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    pub fn winding_patches(&self) -> WindingPatches {
        let mut faces: Vec<_> = (0..self.face_count()).map(Face::new).collect();
        let mut inconsistent = false;
        for [a, b] in self.paired_edges() {
            if !Face::join(&mut faces, a.source.face, b.source.face, a.from == b.from) {
                inconsistent = true;
            }
        }
        balance_faces(&mut faces);

        // Union by size need not choose the earliest source face as root.
        let mut by_root = vec![usize::MAX; faces.len()];
        let mut sizes = Vec::new();
        for face in &faces {
            let patch = &mut by_root[face.parent];
            if *patch == usize::MAX {
                *patch = sizes.len();
                sizes.push(0);
            }
            sizes[*patch] += 1;
        }
        let patch_count = sizes.len();
        let partition = scatter_faces(sizes, faces.iter().map(|f| by_root[f.parent]));
        let mut conflict_ids = Vec::new();
        let mut conflicts = Vec::new();
        if inconsistent {
            conflict_ids.resize(patch_count, None);
            // A rejected join contradicts the spanning forest. Later joins can
            // reverse both ends together but never change their relative parity.
            // Replay after all joins to keep just the first witness per final patch.
            for [first, second] in self.paired_edges() {
                let (a, b) = (first.source.face, second.source.face);
                if (faces[a].reversed ^ faces[b].reversed) != (first.from == second.from) {
                    let id = &mut conflict_ids[by_root[faces[a].parent]];
                    if id.is_none() {
                        *id = Some(conflicts.len());
                        conflicts.push(WindingConflict {
                            endpoints: first.endpoints(),
                            uses: [first.source, second.source],
                        });
                    }
                }
            }
        }
        drop(by_root);

        let mut flipped = Vec::new();
        let mut flip_offsets = Vec::with_capacity(patch_count + 1);
        flip_offsets.push(0);
        for (i, members) in partition.components().enumerate() {
            if !matches!(conflict_ids.get(i), Some(Some(_))) {
                flipped.extend(
                    members
                        .iter()
                        .copied()
                        .filter(|&f| should_flip(&mut faces, f)),
                );
            }
            flip_offsets.push(flipped.len());
        }
        WindingPatches {
            partition,
            flipped,
            flip_offsets,
            conflict_ids,
            conflicts,
        }
    }
}

#[cfg(test)]
mod tests;
