// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Clearance queries on placed render geometry.

mod index;
pub use index::*;

use alloc::vec::Vec;
use core::fmt;

use exedra_constructive::{evaluate::Aabb3, kurbo::Vec2};

use crate::{InstancePath, RenderList};

/// Inclusive work and storage limits for [`RenderList::clearance_candidates`].
/// Zero permits no work of that kind.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ClearanceLimits {
    /// Items plus individual batch placements, including empty bodies and
    /// every emitted level of detail. Bounds the input to grouping and sorting.
    pub max_placed_bodies: usize,
    /// Maximum pairs admitted by the sweep for a three-dimensional box test.
    pub max_pair_tests: usize,
    /// Maximum number of qualifying pairs to retain.
    pub max_candidates: usize,
}

/// Borrowed identity of one placed occurrence, ordered by path then set index.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct ClearanceOccurrence<'a> {
    /// Instance path or the owning placement set's path.
    pub path: &'a InstancePath,
    /// Index in the set, or `None` for an individual instance.
    pub placement: Option<u32>,
}

impl fmt::Display for ClearanceOccurrence<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.path.fmt(f)?;
        if let Some(index) = self.placement {
            write!(f, "#{index}")?;
        }
        Ok(())
    }
}

/// A pair to examine more closely. The two occurrences are distinct.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClearanceCandidate<'a> {
    /// Lexicographically earlier occurrence.
    pub first: ClearanceOccurrence<'a>,
    /// Lexicographically later occurrence.
    pub second: ClearanceOccurrence<'a>,
    /// Conservative lower bound on Euclidean separation of the stored world
    /// boxes in model units. Zero covers touching and overlapping boxes.
    pub distance_lower_bound: f64,
}

/// Complete broad-phase results and work counts for one render list.
#[derive(Clone, Debug, PartialEq)]
pub struct ClearanceReport<'a> {
    /// Number of placed bodies charged against the input limit.
    pub placed_bodies: usize,
    /// Number of distinct occurrences with nonempty base-level bounds.
    pub occurrences: usize,
    /// Pairs admitted to the box distance test, including early axis rejections.
    pub pair_tests: usize,
    /// All qualifying pairs, sorted by `(first, second)`, each appearing once.
    pub candidates: Vec<ClearanceCandidate<'a>>,
}

/// A refused query. No partial candidate list is returned.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ClearanceError {
    /// The requested distance is negative or nonfinite.
    InvalidClearance,
    /// A base-level item has a nonfinite placement or invalid box.
    InvalidItem(usize),
    /// An empty batch, malformed placement or bounds array, or invalid set
    /// index. The payload is the index into [`RenderList::batches`].
    InvalidBatch(usize),
    /// The expanded render list exceeds the placed-body limit.
    PlacedBodyLimit,
    /// Even the least expensive axis would exceed the pair-test budget.
    PairTestLimit {
        /// Tests required before any pair distances are evaluated.
        required: u128,
    },
    /// One more qualifying pair would exceed the result limit.
    CandidateLimit,
}

impl fmt::Display for ClearanceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidClearance => f.write_str("clearance must be finite and nonnegative"),
            Self::InvalidItem(i) => write!(f, "invalid placement or bounds in render item {i}"),
            Self::InvalidBatch(i) => write!(f, "invalid placements or bounds in render batch {i}"),
            Self::PlacedBodyLimit => f.write_str("clearance placed-body limit exceeded"),
            Self::PairTestLimit { required } => {
                write!(f, "clearance requires {required} pair tests")
            }
            Self::CandidateLimit => f.write_str("clearance candidate limit exceeded"),
        }
    }
}

impl core::error::Error for ClearanceError {}

impl RenderList {
    /// Finds occurrence pairs whose world boxes are at most `clearance` apart.
    ///
    /// Supply a nonnegative, finite distance in world model units. The test
    /// includes equality. Arithmetic rounds conservatively, so a diagonal
    /// separation a few rounding steps above the threshold may qualify.
    /// At zero, even a single shared corner qualifies. Include any modeling
    /// tolerance in the requested distance.
    ///
    /// Uses the list's captured [`crate::BoundsPolicy`] results. Each instance
    /// or set placement contributes the union of its nonempty base-level body
    /// boxes. Missing bounds are valid only for bodies without draw ranges.
    /// Coarser LODs are ignored. As with [`crate::flatten()`], paths must
    /// identify occurrences uniquely and bounds must match the placements.
    /// The query cannot recover geometry missing from the list.
    ///
    /// The lower bound applies to enclosed render geometry. Rotations,
    /// disconnected bodies and loose boxes can produce false positives. The
    /// distances use rounded `f64` bounds and arithmetic, with no guarantee
    /// for analytic surfaces, later renderer rounding or exact contact.
    /// Candidates need a separate geometric test to establish actual gaps,
    /// touching or penetration.
    ///
    /// Grouping and choosing the sweep axis take O(n log n) comparisons for
    /// n placed bodies. Pair tests may be quadratic, so their count is checked
    /// before enumeration. Sorting k results takes O(k log k) comparisons.
    /// Auxiliary storage is O(n + k), with paths borrowed throughout.
    ///
    /// # Errors
    ///
    /// Returns [`ClearanceError`] on invalid distance, empty batches, malformed
    /// base-level placements or bounds, or when any limit would be exceeded.
    pub fn clearance_candidates(
        &self,
        clearance: f64,
        limits: ClearanceLimits,
    ) -> Result<ClearanceReport<'_>, ClearanceError> {
        if !clearance.is_finite() || clearance < 0.0 {
            return Err(ClearanceError::InvalidClearance);
        }
        let (placed_bodies, mut boxes) = self.occurrence_boxes(limits.max_placed_bodies)?;
        let (axis, required) = sweep_axis(&mut boxes, clearance);
        let pair_tests = usize::try_from(required)
            .ok()
            .filter(|&count| count <= limits.max_pair_tests)
            .ok_or(ClearanceError::PairTestLimit { required })?;

        let mut candidates = Vec::new();
        for (i, (a, left)) in boxes.iter().enumerate() {
            for (b, right) in &boxes[i + 1..] {
                if right.min[axis] - left.max[axis] > clearance {
                    break;
                }
                if let Some(distance_lower_bound) = nearby_distance(left, right, clearance) {
                    if candidates.len() == limits.max_candidates {
                        return Err(ClearanceError::CandidateLimit);
                    }
                    let (first, second) = if a < b { (*a, *b) } else { (*b, *a) };
                    candidates.push(ClearanceCandidate {
                        first,
                        second,
                        distance_lower_bound,
                    });
                }
            }
        }
        candidates.sort_unstable_by_key(|pair| (pair.first, pair.second));
        Ok(ClearanceReport {
            placed_bodies,
            occurrences: boxes.len(),
            pair_tests,
            candidates,
        })
    }

    fn occurrence_boxes(
        &self,
        limit: usize,
    ) -> Result<(usize, Vec<PlacedBox<'_>>), ClearanceError> {
        let mut count = self.items.len();
        if count > limit {
            return Err(ClearanceError::PlacedBodyLimit);
        }
        let mut boxes = Vec::new();
        for (i, item) in self.items.iter().enumerate() {
            if item.lod.is_some_and(|lod| lod.level != 0) {
                continue;
            }
            if !item.world.is_finite()
                || item.world_bounds.is_some_and(invalid_bounds)
                || (item.world_bounds.is_none() && !item.regions.is_empty())
            {
                return Err(ClearanceError::InvalidItem(i));
            }
            if let Some(bounds) = item.world_bounds {
                let key = ClearanceOccurrence {
                    path: &item.path,
                    placement: None,
                };
                boxes.push((key, bounds));
            }
        }
        for (i, batch) in self.batches.iter().enumerate() {
            if batch.is_empty() {
                return Err(ClearanceError::InvalidBatch(i));
            }
            if batch.len() > limit - count {
                return Err(ClearanceError::PlacedBodyLimit);
            }
            count += batch.len();
            if batch.lod.is_some_and(|lod| lod.level != 0) {
                continue;
            }
            if (batch.world_bounds.is_empty() && !batch.regions.is_empty())
                || (!batch.world_bounds.is_empty() && batch.world_bounds.len() != batch.len())
                || batch.world.iter().any(|world| !world.is_finite())
            {
                return Err(ClearanceError::InvalidBatch(i));
            }
            boxes.reserve(batch.world_bounds.len());
            for (index, &bounds) in batch.world_bounds.iter().enumerate() {
                if invalid_bounds(bounds) {
                    return Err(ClearanceError::InvalidBatch(i));
                }
                let index = u32::try_from(index).map_err(|_| ClearanceError::InvalidBatch(i))?;
                let key = ClearanceOccurrence {
                    path: &batch.path,
                    placement: Some(index),
                };
                boxes.push((key, bounds));
            }
        }
        // Flattening often supplies these in order already. Fold all bodies
        // of one occurrence in place and reuse that storage for the sweep.
        boxes.sort_unstable_by_key(|&(key, _)| key);
        boxes.dedup_by(|(key, bounds), (previous, union)| {
            if key != previous {
                return false;
            }
            union.union(bounds);
            true
        });
        Ok((count, boxes))
    }
}

type PlacedBox<'a> = (ClearanceOccurrence<'a>, Aabb3);

fn invalid_bounds(bounds: Aabb3) -> bool {
    bounds.is_empty() || !bounds.min.into_iter().chain(bounds.max).all(f64::is_finite)
}

// Count the windows without visiting their contents. Even a very long,
// thin assembly can be sparse along its shortest axis.
fn sweep_axis(boxes: &mut [PlacedBox<'_>], clearance: f64) -> (usize, u128) {
    let sort = |boxes: &mut [PlacedBox<'_>], axis: usize| {
        boxes.sort_unstable_by(|a, b| a.1.min[axis].total_cmp(&b.1.min[axis]));
    };
    let mut best = (0, u128::MAX);
    for axis in 0..3 {
        sort(boxes, axis);
        let mut tests = 0_u128;
        for (i, (_, left)) in boxes.iter().enumerate() {
            tests += boxes[i + 1..]
                .partition_point(|(_, right)| right.min[axis] - left.max[axis] <= clearance)
                as u128;
        }
        if tests == 0 {
            return (axis, 0);
        }
        if tests <= best.1 {
            best = (axis, tests);
        }
    }
    if best.0 != 2 {
        sort(boxes, best.0);
    }
    best
}

// Keep the common early axis rejection in the sweep's inner loop.
#[inline]
fn nearby_distance(a: &Aabb3, b: &Aabb3, clearance: f64) -> Option<f64> {
    let mut gaps = [0.0; 3];
    let mut separated_axes = 0;
    for (i, gap) in gaps.iter_mut().enumerate() {
        let lo = a.min[i].max(b.min[i]);
        let hi = a.max[i].min(b.max[i]);
        let d = lo - hi;
        // Rounding is monotone: this also safely rejects overflowing gaps.
        if d > clearance {
            return None;
        }
        if d > 0.0 {
            separated_axes += 1;
            // Recover the subtraction residual with the larger magnitude
            // first (FastTwoSum). Preserve an exactly representable gap.
            let residual = if lo.abs() >= hi.abs() {
                -hi - (d - lo)
            } else {
                lo - (d + hi)
            };
            *gap = if residual < 0.0 { d.next_down() } else { d };
        }
    }
    let [x, y, z] = gaps;
    let scale = x.max(y).max(z);
    if separated_axes <= 1 {
        return Some(scale);
    }
    // Keep the largest component at one before squaring, even for very
    // large or tiny distances. Vec2 provides a no_std hypotenuse.
    let xy = Vec2::new(x / scale, y / scale).hypot();
    // Bound rounding from normalization and two nested hypotenuses.
    // Each hypotenuse rounds squares, a sum and a root. Allow one epsilon
    // per stage, plus one spare. Round down after rescaling to cover
    // subnormal output, keeping the strongest individual axis bound.
    let norm = Vec2::new(xy, z / scale).hypot();
    let bound = scale * (norm * (1.0 - 8.0 * f64::EPSILON));
    // Check before next_down so an overflow cannot qualify at f64::MAX.
    (bound <= clearance).then(|| bound.next_down().max(scale))
}

#[cfg(test)]
mod tests;
