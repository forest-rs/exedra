// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Staged mesh Booleans: broad phase, surface intersections, classification,
//! splitting and stitching, with explicit scratch storage and diagnostics.
//!
//! [`boolean_mesh`] executes the full pipeline. [`preview_intersections`] traces
//! surface curves only. The stages themselves are internal: each relies on
//! operand validation having run first. Supported geometry and typed refusals
//! are documented on [`boolean_mesh`] and [`BooleanError`]; a curve preview
//! does not certify a valid solid.
//!
//! # Rounding
//!
//! Every decision is exact, but constructed intersection points are stored
//! as `f32`. Rounding moves each by up to half an ulp, and on fine or nearly
//! tangent tessellations that can tilt a created face through its neighbour.
//! Such a result is not a valid operand for the next Boolean, so by default
//! [`boolean_mesh`] refuses it ([`RoundingCrossingPolicy::Refuse`]) rather
//! than let a chain fail one step later on a surface it did not make.
//! [`RoundingCrossingPolicy::Accept`] returns it anyway, with the crossings
//! counted and witnessed, for consumers that only render or export; a later
//! Boolean rechecks it only where its own cut reaches. Snap
//! rounding or wider position storage, which keep the crossing from
//! arising, are the planned fix.
//!
//! # Cost
//!
//! On well-shaped operands, time and memory grow near-linearly with the
//! operands plus the cut: `exedra_boolean_bench` measures the time per
//! operand triangle of two overlapping icospheres, and of an icosphere
//! studded with many small spheres, staying roughly flat from tens of
//! thousands to over a million triangles. That holds when vertex valence is
//! bounded, each crossed face is crossed by few cut segments, and
//! classification rays cross few triangles. These are measurements, not
//! worst-case bounds.
//!
//! The broad phase orders each operand's triangles along a Morton curve and
//! re-sorts any run that shares one grid cell over that run's own bounds, so
//! a distant outlier cannot crowd far-apart triangles into one leaf; each
//! re-sort shrinks the run's bounds by the grid resolution, so `f32`
//! coordinates allow only a bounded number of them. Splitting runs in one edit session per operand, whose adjacency index is
//! built once and patched by every local edge split and face refill; an edge
//! lookup costs the smaller endpoint valence, and a patch costs the valence
//! of the vertices it touches. Classification floods faces through dense
//! slot-keyed tables, then casts a ray per clear patch. The first few rays
//! per operand scan the opposing triangle boxes; a cut with more separate
//! patches builds a bounding-box hierarchy over those triangles once, after
//! which a ray visits only the subtrees its path can touch, about
//! logarithmic in the triangle count plus the triangles it passes near.
//! Stitching assembles the result in a single mesh build and writes seam
//! tags in edge order.
//!
//! Outside those assumptions costs grow faster. A cut through one vertex of
//! valence `k` patches that vertex's index entry list `O(k)` times at `O(k)`
//! each, and a face crossed by `k` segments is re-partitioned and its
//! `k`-sided result triangulated in up to `O(k²)`; the benchmark's
//! `fan_bipyramid` scenario, a bipyramid whose apex carries the whole cut,
//! shows this quadratic growth. A ray that passes through many triangles
//! pays for each of them, so many patches lined up behind many layers of
//! the opposing operand cost the product of the two.

use alloc::vec::Vec;

use exedra_math::{add, cross, dot, promote, sub};

use exedra_mesh::{CornerId, FaceId, FaceTriangulation, Mesh, VertexId};

mod attributes;
#[cfg(test)]
mod chain_tests;
mod classify;
mod cleanup;
mod coplanar;
mod diag;
#[cfg(test)]
mod fuzz;
mod graph;
mod narrow;
mod preview;
mod regularize;
mod slot_table;
mod split;
mod stitch;
mod validate;

pub use classify::{ClassifyStats, Patch, PatchClassification, PatchSide};
pub use cleanup::{SeamCleanupPolicy, SeamCleanupStats, cleanup_seams};
pub use diag::{BooleanDiagnostic, BooleanDiagnostics, BooleanFailureKind};
pub use preview::{IntersectionPreview, preview_intersections};
pub use split::MeshSide;

pub use stitch::{
    BooleanError, BooleanOp, BooleanOutput, BooleanOutputFaceIssue, BooleanOutputFaceWitness,
    BooleanParams, BooleanRoundingCrossing, BooleanStats, RoundingCrossingPolicy, boolean_mesh,
};
pub use validate::BooleanOperandIssue;

const LEAF_TRIANGLE_COUNT: usize = 8;

/// Axis-aligned bounding box used by the boolean broad phase.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Aabb {
    /// Minimum coordinate per axis.
    pub min: [f32; 3],
    /// Maximum coordinate per axis.
    pub max: [f32; 3],
}

impl Aabb {
    /// Empty bounds that expand when points or boxes are included.
    pub const EMPTY: Self = Self {
        min: [f32::INFINITY; 3],
        max: [f32::NEG_INFINITY; 3],
    };

    /// Builds bounds covering all provided points.
    #[must_use]
    pub fn from_points(points: &[[f32; 3]]) -> Self {
        let mut bounds = Self::EMPTY;
        for point in points {
            bounds.include_point(*point);
        }
        bounds
    }

    /// Expands this box to include `point`.
    pub fn include_point(&mut self, point: [f32; 3]) {
        for (axis, value) in point.into_iter().enumerate() {
            self.min[axis] = self.min[axis].min(value);
            self.max[axis] = self.max[axis].max(value);
        }
    }

    /// Expands this box to include `other`.
    pub fn include_aabb(&mut self, other: Self) {
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(other.min[axis]);
            self.max[axis] = self.max[axis].max(other.max[axis]);
        }
    }

    /// Returns `true` when two boxes overlap or touch.
    #[must_use]
    pub fn overlaps(self, other: Self) -> bool {
        self.min[0] <= other.max[0]
            && self.max[0] >= other.min[0]
            && self.min[1] <= other.max[1]
            && self.max[1] >= other.min[1]
            && self.min[2] <= other.max[2]
            && self.max[2] >= other.min[2]
    }

    /// The box's midpoint. Halving before adding keeps it finite for any
    /// finite box. Halving is exact unless it underflows, so this matches
    /// `0.5 * (min + max)` wherever that sum neither overflows nor halves
    /// into subnormals.
    fn centroid(self) -> [f32; 3] {
        core::array::from_fn(|axis| 0.5 * self.min[axis] + 0.5 * self.max[axis])
    }
}

/// Stable reference to one triangle enumerated from a mesh face.
///
/// `triangle_index` is the zero-based index into [`Mesh::face_triangles`]
/// for `face` under the [`FaceTriangulation`] strategy passed to the Boolean
/// call that reported it. A triangle index is meaningless without that
/// strategy.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct BooleanTriangleRef {
    /// Source mesh face.
    pub face: FaceId,
    /// Zero-based triangle index within the source face's enumeration.
    pub triangle_index: u32,
}

/// Potentially overlapping triangle pair returned by the broad phase.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub(crate) struct BooleanCandidatePair {
    /// Triangle from the left/input-A hierarchy.
    pub(crate) a: BooleanTriangleRef,
    /// Triangle from the right/input-B hierarchy.
    pub(crate) b: BooleanTriangleRef,
}

/// Deterministic broad-phase counters.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub(crate) struct BooleanBroadPhaseStats {
    /// Number of possible triangle pairs before broad-phase culling.
    pub(crate) total_pairs: u64,
    /// Number of pairs reported after AABB culling.
    pub(crate) candidate_pairs: u64,
    /// Triangle enumeration strategy the queried hierarchies were built
    /// with; triangle indices in the candidate pairs are only meaningful
    /// under this strategy.
    pub(crate) strategy: FaceTriangulation,
}

/// Cumulative scratch-reuse counters (introspection; tenet 4).
///
/// Counters accumulate across calls and survive [`BooleanScratch::clear`]
/// (which resets buffers, not the ledger); read with
/// [`BooleanScratch::counters`], reset with
/// [`BooleanScratch::reset_counters`].
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct BooleanScratchCounters {
    /// Face-triangle enumerations performed into reused buffers.
    pub face_enumerations: u64,
    /// Narrow-phase triangle fetches served from the per-mesh memo
    /// without re-enumerating.
    pub enumeration_cache_hits: u64,
}

/// Reusable temporary storage for the boolean pipeline (broad-phase
/// construction and queries, narrow-phase triangle staging).
///
/// `clear` retains capacity so callers can keep one scratch value per
/// session and avoid repeated temporary allocation across stages and
/// across boolean calls.
#[derive(Clone, Debug, Default)]
pub struct BooleanScratch {
    face_corners: Vec<CornerId>,
    node_pair_stack: Vec<(usize, usize)>,
    bvh_keys: Vec<u64>,
    bvh_triangles: Vec<TriangleEntry>,
    pub(super) face_triangles: Vec<[CornerId; 3]>,
    pub(super) narrow_face_a: Vec<[CornerId; 3]>,
    pub(super) narrow_face_b: Vec<[CornerId; 3]>,
    pub(super) counters: BooleanScratchCounters,
}

impl BooleanScratch {
    /// Creates empty boolean scratch storage.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            face_corners: Vec::new(),
            node_pair_stack: Vec::new(),
            bvh_keys: Vec::new(),
            bvh_triangles: Vec::new(),
            face_triangles: Vec::new(),
            narrow_face_a: Vec::new(),
            narrow_face_b: Vec::new(),
            counters: BooleanScratchCounters {
                face_enumerations: 0,
                enumeration_cache_hits: 0,
            },
        }
    }

    /// Clears temporary buffers while retaining allocated capacity.
    /// Counters are cumulative and survive; see
    /// [`BooleanScratch::reset_counters`].
    pub fn clear(&mut self) {
        self.face_corners.clear();
        self.node_pair_stack.clear();
        self.bvh_keys.clear();
        self.bvh_triangles.clear();
        self.face_triangles.clear();
        self.narrow_face_a.clear();
        self.narrow_face_b.clear();
    }

    /// Cumulative reuse counters.
    #[must_use]
    pub fn counters(&self) -> BooleanScratchCounters {
        self.counters
    }

    /// Resets the cumulative counters to zero.
    pub fn reset_counters(&mut self) {
        self.counters = BooleanScratchCounters::default();
    }
}

/// Owned boolean broad-phase hierarchy.
///
/// Rebuild an existing value with [`BooleanBvh::rebuild`] to retain allocations
/// across repeated boolean operations.
#[derive(Clone, Debug, Default)]
pub(crate) struct BooleanBvh {
    nodes: Vec<BvhNode>,
    triangles: Vec<TriangleEntry>,
    strategy: FaceTriangulation,
    tally: SurfaceTally,
}

/// Whole-surface facts gathered while enumerating an operand's triangles,
/// so operand validation needs no second pass over every triangle.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
struct SurfaceTally {
    /// Six times the signed volume enclosed by the enumerated triangles.
    volume6: f64,
    /// The first face whose triangles all have zero area.
    degenerate_face: Option<FaceId>,
    /// Under [`FaceTriangulation::Fan`], the first face whose fan folds.
    fan_unsafe_face: Option<FaceId>,
}

impl BooleanBvh {
    /// Creates an empty hierarchy.
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self {
            strategy: FaceTriangulation::Fan,
            nodes: Vec::new(),
            triangles: Vec::new(),
            tally: SurfaceTally {
                volume6: 0.0,
                degenerate_face: None,
                fan_unsafe_face: None,
            },
        }
    }

    /// Builds a hierarchy for `mesh` under an explicit triangle
    /// enumeration strategy.
    #[must_use]
    pub(crate) fn build(
        mesh: &Mesh,
        strategy: FaceTriangulation,
        scratch: &mut BooleanScratch,
    ) -> Self {
        let mut bvh = Self::new();
        bvh.rebuild(mesh, strategy, scratch);
        bvh
    }

    /// Rebuilds this hierarchy for `mesh`, retaining existing capacity.
    pub(crate) fn rebuild(
        &mut self,
        mesh: &Mesh,
        strategy: FaceTriangulation,
        scratch: &mut BooleanScratch,
    ) {
        self.nodes.clear();
        self.triangles.clear();
        self.strategy = strategy;
        scratch.clear();

        (self.tally, _) = collect_mesh_triangles(
            mesh,
            mesh.faces(),
            strategy,
            &mut self.triangles,
            &mut scratch.face_triangles,
            &mut scratch.counters,
            false,
        );
        self.order_and_build(scratch);
    }

    /// Builds a robust-triangulated hierarchy over only `faces` of `mesh`,
    /// or reports the first face whose enumeration is not a usable surface.
    fn build_checked_faces(
        mesh: &Mesh,
        faces: impl IntoIterator<Item = FaceId>,
        scratch: &mut BooleanScratch,
    ) -> Result<Self, (FaceId, FaceDefect)> {
        let mut bvh = Self::new();
        bvh.strategy = FaceTriangulation::Robust;
        if let (_, Some(defect)) = collect_mesh_triangles(
            mesh,
            faces,
            FaceTriangulation::Robust,
            &mut bvh.triangles,
            &mut scratch.face_triangles,
            &mut scratch.counters,
            true,
        ) {
            return Err(defect);
        }
        bvh.order_and_build(scratch);
        Ok(bvh)
    }

    /// Orders the collected triangles along a Morton curve and builds the
    /// hierarchy over them.
    fn order_and_build(&mut self, scratch: &mut BooleanScratch) {
        morton_sort(
            &mut self.triangles,
            |triangle| triangle.centroid,
            LEAF_TRIANGLE_COUNT,
            &mut scratch.bvh_keys,
            &mut scratch.bvh_triangles,
        );
        if !self.triangles.is_empty() {
            let len = self.triangles.len();
            let _root = build_node(&self.triangles, &mut self.nodes, 0, len);
            debug_assert_eq!(_root, 0, "root node is inserted first");
        }
    }

    /// Returns `true` when this hierarchy has no triangles.
    #[must_use]
    pub(crate) fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// Appends no data from previous calls, then writes overlapping candidate pairs.
    ///
    /// The output list is sorted by
    /// `(a.face, a.triangle_index, b.face, b.triangle_index)` for
    /// deterministic downstream processing. `scratch` is cleared at entry
    /// and used as traversal stack storage. Both hierarchies must have been
    /// built with the same [`FaceTriangulation`] strategy.
    pub(crate) fn query_overlaps(
        &self,
        other: &Self,
        scratch: &mut BooleanScratch,
        out: &mut Vec<BooleanCandidatePair>,
    ) -> BooleanBroadPhaseStats {
        debug_assert_eq!(
            self.strategy, other.strategy,
            "both hierarchies must use the same triangle enumeration strategy"
        );
        out.clear();
        scratch.node_pair_stack.clear();

        let total_pairs =
            usize_to_u64(self.triangles.len()).saturating_mul(usize_to_u64(other.triangles.len()));
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return BooleanBroadPhaseStats {
                total_pairs,
                candidate_pairs: 0,
                strategy: self.strategy,
            };
        }

        self.for_each_overlapping_leaf_pair(other, &mut scratch.node_pair_stack, |a, b| {
            self.emit_leaf_pairs(other, a, b, out);
        });

        out.sort_unstable();
        BooleanBroadPhaseStats {
            total_pairs,
            candidate_pairs: usize_to_u64(out.len()),
            strategy: self.strategy,
        }
    }

    /// Walks both hierarchies in lockstep and calls `visit` for every pair of
    /// leaves whose boxes overlap. `stack` must start empty.
    fn for_each_overlapping_leaf_pair(
        &self,
        other: &Self,
        stack: &mut Vec<(usize, usize)>,
        mut visit: impl FnMut(BvhNode, BvhNode),
    ) {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return;
        }
        stack.push((0, 0));
        while let Some((a_index, b_index)) = stack.pop() {
            let a = self.nodes[a_index];
            let b = other.nodes[b_index];
            if !a.bounds.overlaps(b.bounds) {
                continue;
            }

            match (a.is_leaf(), b.is_leaf()) {
                (true, true) => visit(a, b),
                (true, false) => {
                    stack.push((a_index, b.left()));
                    stack.push((a_index, b.right()));
                }
                (false, true) => {
                    stack.push((a.left(), b_index));
                    stack.push((a.right(), b_index));
                }
                (false, false) => {
                    stack.push((a.left(), b.left()));
                    stack.push((a.left(), b.right()));
                    stack.push((a.right(), b.left()));
                    stack.push((a.right(), b.right()));
                }
            }
        }
    }

    /// Triangle entries in hierarchy order.
    fn entries(&self) -> &[TriangleEntry] {
        &self.triangles
    }

    /// Visits the entries whose bounds overlap `bounds`, as indices into
    /// [`Self::entries`], until `visit` returns `true`.
    fn for_each_within(&self, bounds: Aabb, mut visit: impl FnMut(usize) -> bool) {
        let mut stack = Vec::new();
        if !self.nodes.is_empty() {
            stack.push(0);
        }
        while let Some(index) = stack.pop() {
            let node = self.nodes[index];
            if !node.bounds.overlaps(bounds) {
                continue;
            }
            if !node.is_leaf() {
                stack.push(node.right());
                stack.push(node.left());
                continue;
            }
            for (entry, triangle) in (node.start()..).zip(&self.triangles[node.start()..node.end()])
            {
                if triangle.bounds.overlaps(bounds) && visit(entry) {
                    return;
                }
            }
        }
    }

    /// Visits every unordered pair of distinct triangles whose bounds overlap,
    /// as indices into [`Self::entries`], until `visit` returns `true`.
    ///
    /// Each node pair is descended once, so the work is that of one
    /// hierarchy-against-itself query without its mirrored duplicates.
    fn for_each_self_overlap(
        &self,
        stack: &mut Vec<(usize, usize)>,
        mut visit: impl FnMut(usize, usize) -> bool,
    ) {
        stack.clear();
        if self.nodes.is_empty() {
            return;
        }
        stack.push((0, 0));
        let side = Side {
            nodes: &self.nodes,
            entries: &self.triangles,
            kept: None,
        };
        while let Some((a_index, b_index)) = stack.pop() {
            if a_index != b_index {
                if descend_pair(side, side, a_index, b_index, stack, &mut visit) {
                    return;
                }
                continue;
            }
            let a = self.nodes[a_index];
            if !a.is_leaf() {
                if self.nodes[a.left()]
                    .bounds
                    .overlaps(self.nodes[a.right()].bounds)
                {
                    stack.push((a.left(), a.right()));
                }
                stack.push((a.right(), a.right()));
                stack.push((a.left(), a.left()));
                continue;
            }
            for (i, left) in (a.start()..).zip(&self.triangles[a.start()..a.end()]) {
                for (j, right) in (i + 1..).zip(&self.triangles[i + 1..a.end()]) {
                    if left.bounds.overlaps(right.bounds) && visit(i, j) {
                        return;
                    }
                }
            }
        }
    }

    /// Like [`Self::for_each_self_overlap`], restricted to pairs with at least
    /// one triangle whose entry is `marked`. The marked triangles are walked
    /// as their own hierarchy, refit to their bounds, against the whole one,
    /// so unmarked regions cost nothing.
    fn for_each_self_overlap_marked(
        &self,
        marked: &[bool],
        stack: &mut Vec<(usize, usize)>,
        mut visit: impl FnMut(usize, usize) -> bool,
    ) {
        let restricted = self.restricted_nodes(marked);
        // A pair of marked triangles is met from both ends; visit it from
        // its lower one.
        self.for_each_pair(&restricted, Some(marked), self, None, stack, |i, j| {
            if i == j || (marked[j] && j < i) {
                return false;
            }
            let (first, second) = if i < j { (i, j) } else { (j, i) };
            visit(first, second)
        });
    }

    /// Visits every pair of triangles, one from each hierarchy, whose bounds
    /// overlap, as indices into the two [`Self::entries`], until `visit`
    /// returns `true`. Only entries of `other` that are `kept` take part.
    fn for_each_overlap(
        &self,
        other: &Self,
        kept: &[bool],
        stack: &mut Vec<(usize, usize)>,
        visit: impl FnMut(usize, usize) -> bool,
    ) {
        let restricted = other.restricted_nodes(kept);
        self.for_each_pair(
            &self.nodes,
            None,
            other,
            Some((&restricted, kept)),
            stack,
            visit,
        );
    }

    /// The hierarchy's nodes with bounds refit to the entries that are
    /// `kept`; a node holding none gets empty bounds, which overlap nothing.
    fn restricted_nodes(&self, kept: &[bool]) -> Vec<BvhNode> {
        let mut nodes = self.nodes.clone();
        // Children follow their parent, so a reverse sweep refits bottom-up.
        for index in (0..nodes.len()).rev() {
            let node = nodes[index];
            nodes[index].bounds = if node.is_leaf() {
                let mut bounds = Aabb::EMPTY;
                for (entry, triangle) in
                    (node.start()..).zip(&self.triangles[node.start()..node.end()])
                {
                    if kept[entry] {
                        bounds.include_aabb(triangle.bounds);
                    }
                }
                bounds
            } else {
                let mut bounds = nodes[node.left()].bounds;
                bounds.include_aabb(nodes[node.right()].bounds);
                bounds
            };
        }
        nodes
    }

    /// Dual traversal of `left_nodes` (this hierarchy's nodes, possibly
    /// refit, with an optional entry filter) against `other`.
    fn for_each_pair(
        &self,
        left_nodes: &[BvhNode],
        left_kept: Option<&[bool]>,
        other: &Self,
        right: Option<(&[BvhNode], &[bool])>,
        stack: &mut Vec<(usize, usize)>,
        mut visit: impl FnMut(usize, usize) -> bool,
    ) {
        stack.clear();
        let (right_nodes, right_kept) = match right {
            Some((nodes, kept)) => (nodes, Some(kept)),
            None => (other.nodes.as_slice(), None),
        };
        if left_nodes.is_empty()
            || right_nodes.is_empty()
            || !left_nodes[0].bounds.overlaps(right_nodes[0].bounds)
        {
            return;
        }
        let left = Side {
            nodes: left_nodes,
            entries: &self.triangles,
            kept: left_kept,
        };
        let right = Side {
            nodes: right_nodes,
            entries: &other.triangles,
            kept: right_kept,
        };
        stack.push((0, 0));
        while let Some((a_index, b_index)) = stack.pop() {
            if descend_pair(left, right, a_index, b_index, stack, &mut visit) {
                return;
            }
        }
    }

    fn emit_leaf_pairs(
        &self,
        other: &Self,
        a: BvhNode,
        b: BvhNode,
        out: &mut Vec<BooleanCandidatePair>,
    ) {
        for a_triangle in &self.triangles[a.start()..a.end()] {
            for b_triangle in &other.triangles[b.start()..b.end()] {
                if a_triangle.bounds.overlaps(b_triangle.bounds) {
                    out.push(BooleanCandidatePair {
                        a: a_triangle.reference,
                        b: b_triangle.reference,
                    });
                }
            }
        }
    }
}

/// One hierarchy taking part in a dual traversal: its nodes (possibly refit),
/// its entries, and an optional filter on which entries take part.
#[derive(Copy, Clone)]
struct Side<'a> {
    nodes: &'a [BvhNode],
    entries: &'a [TriangleEntry],
    kept: Option<&'a [bool]>,
}

/// Handles one node pair of a dual traversal, whose bounds overlap: compares
/// the entries of two leaves, or splits the node with the larger extent (a
/// leaf is never split) and pushes the child pairs that still overlap.
/// Returns `true` when `visit` asks to stop.
fn descend_pair(
    left: Side<'_>,
    right: Side<'_>,
    a_index: usize,
    b_index: usize,
    stack: &mut Vec<(usize, usize)>,
    visit: &mut impl FnMut(usize, usize) -> bool,
) -> bool {
    let (a, b) = (left.nodes[a_index], right.nodes[b_index]);
    let split_left = match (a.is_leaf(), b.is_leaf()) {
        (true, true) => {
            // Only entries reaching into the other leaf's box can pair.
            let mut candidates = [0_usize; LEAF_TRIANGLE_COUNT];
            let mut count = 0;
            for (j, r) in (b.start()..).zip(&right.entries[b.start()..b.end()]) {
                if right.kept.is_none_or(|kept| kept[j]) && r.bounds.overlaps(a.bounds) {
                    candidates[count] = j;
                    count += 1;
                }
            }
            if count == 0 {
                return false;
            }
            for (i, l) in (a.start()..).zip(&left.entries[a.start()..a.end()]) {
                if left.kept.is_some_and(|kept| !kept[i]) || !l.bounds.overlaps(b.bounds) {
                    continue;
                }
                for &j in &candidates[..count] {
                    if l.bounds.overlaps(right.entries[j].bounds) && visit(i, j) {
                        return true;
                    }
                }
            }
            return false;
        }
        (true, false) => false,
        (false, true) => true,
        (false, false) => extent(a.bounds) >= extent(b.bounds),
    };
    if split_left {
        for child in [a.right(), a.left()] {
            if left.nodes[child].bounds.overlaps(b.bounds) {
                stack.push((child, b_index));
            }
        }
    } else {
        for child in [b.right(), b.left()] {
            if a.bounds.overlaps(right.nodes[child].bounds) {
                stack.push((a_index, child));
            }
        }
    }
    false
}

/// Sum of a box's side lengths, used to pick which node to split.
fn extent(bounds: Aabb) -> f32 {
    (0..3).map(|axis| bounds.max[axis] - bounds.min[axis]).sum()
}

#[derive(Copy, Clone, Debug, PartialEq)]
struct TriangleEntry {
    reference: BooleanTriangleRef,
    vertices: [VertexId; 3],
    /// Whether this face's enumeration is a non-overlapping tiling of its
    /// projected polygon: false only when robust triangulation fell back to
    /// the fan. A fan's tiling is checked separately by operand validation.
    tiles_face: bool,
    /// Corner positions, in the winding of `vertices`.
    points: [[f32; 3]; 3],
    bounds: Aabb,
    centroid: [f32; 3],
}

#[derive(Copy, Clone, Debug, PartialEq)]
struct BvhNode {
    bounds: Aabb,
    /// Leaf: first entry. Branch: left child.
    first: u32,
    /// Leaf: entry count. Branch: `u32::MAX`.
    count: u32,
    /// Branch: right child.
    second: u32,
}

impl BvhNode {
    const EMPTY: Self = Self {
        bounds: Aabb::EMPTY,
        first: 0,
        count: 0,
        second: 0,
    };

    fn leaf(bounds: Aabb, start: usize, len: usize) -> Self {
        Self {
            bounds,
            first: usize_to_u32(start),
            count: usize_to_u32(len),
            second: 0,
        }
    }

    fn branch(bounds: Aabb, left: usize, right: usize) -> Self {
        Self {
            bounds,
            first: usize_to_u32(left),
            count: u32::MAX,
            second: usize_to_u32(right),
        }
    }

    fn is_leaf(self) -> bool {
        self.count != u32::MAX
    }

    fn start(self) -> usize {
        self.first as usize
    }

    fn end(self) -> usize {
        self.first as usize + self.count as usize
    }

    fn left(self) -> usize {
        self.first as usize
    }

    fn right(self) -> usize {
        self.second as usize
    }
}

fn collect_mesh_triangles(
    mesh: &Mesh,
    faces: impl IntoIterator<Item = FaceId>,
    strategy: FaceTriangulation,
    triangles: &mut Vec<TriangleEntry>,
    scratch_faces: &mut Vec<[CornerId; 3]>,
    counters: &mut BooleanScratchCounters,
    check: bool,
) -> (SurfaceTally, Option<(FaceId, FaceDefect)>) {
    let mut tally = SurfaceTally::default();
    let mut first_defect = None;
    let mut face_points: Vec<[[f32; 3]; 3]> = Vec::new();
    for face in faces {
        // The kernel-owned enumeration is the single source of truth for
        // triangle indices (ADR-0008); re-deriving fans inline here would
        // silently couple stored references to one strategy. The buffer
        // variant reuses one allocation across every face.
        let fell_back = mesh.face_triangles_into(face, strategy, scratch_faces);
        counters.face_enumerations += 1;
        // A valid polygon can contain collinear seam vertices. Fan
        // triangulation then emits some zero-area triangles even though the
        // face has positive area. They carry no surface and must not poison a
        // later boolean. Keep them only when the entire face is degenerate so
        // the narrow phase still reports genuinely invalid input.
        face_points.clear();
        face_points.extend(
            scratch_faces
                .iter()
                .map(|&corners| triangle_points(mesh, corners)),
        );
        let mut degenerate = 0;
        let mut normal = [0.0_f64; 3];
        let mut zero_area = 0_u64;
        for (index, points) in face_points.iter().enumerate() {
            let [a, b, c] = points.map(promote);
            let area = cross(sub(b, a), sub(c, a));
            if area == [0.0; 3] {
                degenerate += 1;
                zero_area |= 1 << index.min(63);
            }
            normal = add(normal, area);
            tally.volume6 += dot(a, cross(b, c));
        }
        let face_has_area = scratch_faces.len() > 1 && degenerate < scratch_faces.len();
        if degenerate == scratch_faces.len() && tally.degenerate_face.is_none() {
            tally.degenerate_face = Some(face);
        }
        if strategy == FaceTriangulation::Fan
            && scratch_faces.len() > 1
            && tally.fan_unsafe_face.is_none()
            && !fan_tiles(&face_points, normal)
        {
            tally.fan_unsafe_face = Some(face);
        }
        if check && first_defect.is_none() {
            first_defect = if fell_back || scratch_faces.is_empty() {
                Some((face, FaceDefect::NoTiling))
            } else if degenerate > 0 {
                Some((face, FaceDefect::ZeroArea))
            } else {
                None
            };
        }
        for (triangle_index, (corners, points)) in
            scratch_faces.iter().copied().zip(&face_points).enumerate()
        {
            let is_zero = if triangle_index < 63 {
                zero_area & (1 << triangle_index) != 0
            } else {
                triangle_is_degenerate(mesh, corners)
            };
            if face_has_area && is_zero {
                continue;
            }
            let bounds = Aabb::from_points(points);
            triangles.push(TriangleEntry {
                reference: BooleanTriangleRef {
                    face,
                    triangle_index: usize_to_u32(triangle_index),
                },
                vertices: corners.map(|corner| {
                    mesh.to_vertex(corner)
                        .expect("triangulated corner must have a destination vertex")
                }),
                tiles_face: !fell_back,
                points: *points,
                bounds,
                centroid: bounds.centroid(),
            });
        }
    }
    (tally, first_defect)
}

/// Whether a fan's triangles all wind the same nonzero way in the projection
/// that drops the dominant axis of the face's area vector. Equal signs make
/// the signed fan areas sum to the polygon without overlap.
fn fan_tiles(fan: &[[[f32; 3]; 3]], normal: [f64; 3]) -> bool {
    let abs = normal.map(f64::abs);
    let (u, v) = if abs[0] >= abs[1] && abs[0] >= abs[2] {
        (1, 2)
    } else if abs[1] >= abs[2] {
        (2, 0)
    } else {
        (0, 1)
    };
    let mut winding = None;
    for points in fan {
        let [a, b, c] = points.map(|p| [f64::from(p[u]), f64::from(p[v])]);
        let orientation = exedra_math::predicates::orient2d(a, b, c);
        if orientation == exedra_math::predicates::Orientation::Collinear
            || winding.is_some_and(|w| w != orientation)
        {
            return false;
        }
        winding = Some(orientation);
    }
    true
}

fn triangle_points(mesh: &Mesh, corners: [CornerId; 3]) -> [[f32; 3]; 3] {
    corners.map(|corner| {
        *mesh
            .to_vertex(corner)
            .and_then(|vertex| mesh.vertex_position(vertex))
            .expect("live mesh vertex must have a required position")
    })
}

/// Why a face's triangle enumeration is unusable as a stored surface.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum FaceDefect {
    /// The robust triangulator fell back to a fan, or emitted nothing.
    NoTiling,
    /// Some triangle has zero area.
    ZeroArea,
}

fn triangle_is_degenerate(mesh: &Mesh, corners: [CornerId; 3]) -> bool {
    let mut points = [[0.0_f64; 3]; 3];
    for (point, corner) in points.iter_mut().zip(corners) {
        let vertex = mesh
            .to_vertex(corner)
            .expect("triangulated corner must have a destination vertex");
        *point = promote(
            *mesh
                .vertex_position(vertex)
                .expect("live mesh vertex must have a required position"),
        );
    }
    cross(sub(points[1], points[0]), sub(points[2], points[0])) == [0.0; 3]
}

/// Orders `items` along a Morton curve over their centroids.
///
/// Spatially close items become contiguous, so halving the ordered array
/// yields a balanced hierarchy without partitioning every level: the build
/// is a key sort plus a linear pass. Query results do not depend on the
/// hierarchy's shape, because candidates are reported in a canonical order.
///
/// The grid spans the centroid bounds at 1024 cells per axis, so one distant
/// item can squeeze every other centroid into a single cell. A run of items
/// sharing a cell that is longer than `leaf_len` is therefore re-sorted on a
/// grid over its own centroid bounds, until each run fits a leaf or its
/// centroids no longer separate. Each refinement shrinks a run's bounds by
/// the grid resolution, so finite `f32` centroids refine only a bounded
/// number of times. Equal keys keep their prior order, which starts as
/// collection order, so the result is deterministic.
pub(super) fn morton_sort<T: Copy>(
    items: &mut Vec<T>,
    centroid: impl Fn(&T) -> [f32; 3],
    leaf_len: usize,
    keys: &mut Vec<u64>,
    staging: &mut Vec<T>,
) {
    let mut runs = Vec::new();
    // The whole array swaps with its sorted copy; refined runs copy back.
    let separated = order_run(items, &centroid, keys, staging);
    core::mem::swap(items, staging);
    if separated {
        push_crowded_runs(keys, 0, leaf_len, &mut runs);
    }
    while let Some((start, end)) = runs.pop() {
        let separated = order_run(&items[start..end], &centroid, keys, staging);
        items[start..end].copy_from_slice(staging);
        if separated {
            push_crowded_runs(keys, start, leaf_len, &mut runs);
        }
    }
}

/// Writes `run` into `staging` in Morton order over the run's own centroid
/// bounds, leaving the sorted `code << 32 | position` keys in `keys`.
/// Returns whether the run spans more than one grid cell; a run whose keys
/// all agree (coincident centroids, or bounds too wide to subdivide) would
/// only repeat itself if refined.
fn order_run<T: Copy>(
    run: &[T],
    centroid: &impl Fn(&T) -> [f32; 3],
    keys: &mut Vec<u64>,
    staging: &mut Vec<T>,
) -> bool {
    let mut bounds = Aabb::EMPTY;
    for item in run {
        bounds.include_point(centroid(item));
    }
    keys.clear();
    keys.extend(run.iter().enumerate().map(|(index, item)| {
        (morton_code(centroid(item), bounds) << 32) | u64::from(usize_to_u32(index))
    }));
    keys.sort_unstable();
    staging.clear();
    staging.extend(keys.iter().map(|key| run[(key & 0xffff_ffff) as usize]));
    match (keys.first(), keys.last()) {
        (Some(first), Some(last)) => first >> 32 != last >> 32,
        _ => false,
    }
}

/// Queues each run of equal cells in sorted `keys` longer than `leaf_len`,
/// offset by `start`.
fn push_crowded_runs(keys: &[u64], start: usize, leaf_len: usize, runs: &mut Vec<(usize, usize)>) {
    let mut first = 0;
    for index in 1..=keys.len() {
        if index == keys.len() || keys[index] >> 32 != keys[first] >> 32 {
            if index - first > leaf_len {
                runs.push((start + first, start + index));
            }
            first = index;
        }
    }
}

/// 30-bit Morton code of `point` on a 1024-cell grid per axis over `bounds`.
///
/// The grid position is computed in `f64`, where the difference of any two
/// finite `f32` values is finite and exact, so even bounds spanning most of
/// the `f32` range normalize without overflowing.
fn morton_code(point: [f32; 3], bounds: Aabb) -> u64 {
    let mut code = 0_u64;
    for (axis, ((value, low), high)) in point
        .into_iter()
        .zip(bounds.min)
        .zip(bounds.max)
        .enumerate()
    {
        let (value, low, high) = (f64::from(value), f64::from(low), f64::from(high));
        let extent = high - low;
        let cell = if extent > 0.0 {
            grid_cell((value - low) / extent)
        } else {
            0
        };
        code |= spread_bits(cell) << (2 - axis);
    }
    code
}

/// Maps a unit-interval coordinate to one of 1024 Morton grid cells.
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "the saturating cast floors into the grid; rounding past either edge clamps"
)]
fn grid_cell(unit: f64) -> u32 {
    ((unit * 1024.0) as u32).min(1023)
}

/// Spreads the low ten bits of `value` three apart for a Morton key.
fn spread_bits(value: u32) -> u64 {
    let mut bits = u64::from(value & 0x3ff);
    bits = (bits | (bits << 16)) & 0x0300_00ff;
    bits = (bits | (bits << 8)) & 0x0300_f00f;
    bits = (bits | (bits << 4)) & 0x030c_30c3;
    (bits | (bits << 2)) & 0x0924_9249
}

fn build_node(
    triangles: &[TriangleEntry],
    nodes: &mut Vec<BvhNode>,
    start: usize,
    len: usize,
) -> usize {
    let node_index = nodes.len();
    nodes.push(BvhNode::EMPTY);

    if len <= LEAF_TRIANGLE_COUNT {
        let bounds = range_bounds(&triangles[start..start + len]);
        nodes[node_index] = BvhNode::leaf(bounds, start, len);
        return node_index;
    }

    let left_len = len / 2;
    let left = build_node(triangles, nodes, start, left_len);
    let right = build_node(triangles, nodes, start + left_len, len - left_len);
    let mut bounds = nodes[left].bounds;
    bounds.include_aabb(nodes[right].bounds);
    nodes[node_index] = BvhNode::branch(bounds, left, right);
    node_index
}

fn range_bounds(triangles: &[TriangleEntry]) -> Aabb {
    let mut bounds = Aabb::EMPTY;
    for triangle in triangles {
        bounds.include_aabb(triangle.bounds);
    }
    bounds
}

fn usize_to_u32(value: usize) -> u32 {
    u32::try_from(value).expect("fan triangle index overflowed u32")
}

fn usize_to_u64(value: usize) -> u64 {
    u64::try_from(value).unwrap_or(u64::MAX)
}

#[cfg(test)]
mod tests {
    use alloc::vec;
    use alloc::vec::Vec;

    use super::{Aabb, BooleanBvh, BooleanCandidatePair, BooleanScratch, BooleanTriangleRef};
    use exedra_mesh::{BuildParams, FaceId, FaceTriangulation, Mesh};

    fn triangle_mesh(offset_x: f32) -> Mesh {
        Mesh::from_indexed_triangles(
            &[
                [offset_x, 0.0, 0.0],
                [offset_x + 1.0, 0.0, 0.0],
                [offset_x, 1.0, 0.0],
            ],
            &[[0, 1, 2]],
            &BuildParams::default(),
        )
        .expect("triangle mesh should build")
    }

    fn first_face(mesh: &Mesh) -> FaceId {
        mesh.faces().next().expect("mesh should have a face")
    }

    #[test]
    fn aabb_overlap_is_inclusive() {
        let a = Aabb::from_points(&[[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]]);
        let b = Aabb::from_points(&[[1.0, 0.5, 0.5], [2.0, 1.5, 1.5]]);
        let c = Aabb::from_points(&[[2.0, 0.0, 0.0], [3.0, 1.0, 1.0]]);

        assert!(a.overlaps(b), "touching boxes should overlap");
        assert!(!a.overlaps(c), "separated boxes should not overlap");
    }

    #[test]
    fn bvh_builds_fan_triangles_for_polygon_faces() {
        let mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad should build");
        let mut scratch = BooleanScratch::new();
        let bvh = BooleanBvh::build(&mesh, FaceTriangulation::Fan, &mut scratch);

        assert_eq!(bvh.triangles.len(), 2);
        assert!(!bvh.nodes.is_empty());
    }

    #[test]
    fn bvh_omits_zero_area_fan_artifacts_from_valid_faces() {
        // The face walk starts at input vertex 1, and vertices 1..=3 are
        // collinear, so fan triangle 0 carries no surface. The BVH must retain
        // the other two triangles without feeding that artifact downstream.
        let mesh = Mesh::from_polygons(
            &[
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [2.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3, 4]],
        )
        .expect("collinear boundary sample is a valid polygon");
        let mut scratch = BooleanScratch::new();
        let bvh = BooleanBvh::build(&mesh, FaceTriangulation::Fan, &mut scratch);

        assert_eq!(bvh.triangles.len(), 2);
    }

    #[test]
    fn broad_phase_records_its_enumeration_strategy() {
        let a = triangle_mesh(0.0);
        let b = triangle_mesh(0.25);
        let mut scratch = BooleanScratch::new();
        let a_bvh = BooleanBvh::build(&a, FaceTriangulation::Robust, &mut scratch);
        let b_bvh = BooleanBvh::build(&b, FaceTriangulation::Robust, &mut scratch);
        assert_eq!(a_bvh.strategy, FaceTriangulation::Robust);

        let mut out = Vec::new();
        let stats = a_bvh.query_overlaps(&b_bvh, &mut scratch, &mut out);
        assert_eq!(stats.strategy, FaceTriangulation::Robust);
        assert!(stats.candidate_pairs > 0);

        // Triangle-per-triangle meshes enumerate identically under both
        // strategies, so candidates match the fan build exactly.
        let a_fan = BooleanBvh::build(&a, FaceTriangulation::Fan, &mut scratch);
        let b_fan = BooleanBvh::build(&b, FaceTriangulation::Fan, &mut scratch);
        let mut fan_out = Vec::new();
        let fan_stats = a_fan.query_overlaps(&b_fan, &mut scratch, &mut fan_out);
        assert_eq!(out, fan_out);
        assert_eq!(fan_stats.strategy, FaceTriangulation::Fan);
    }

    #[test]
    fn broad_phase_reports_no_candidates_for_disjoint_meshes() {
        let a = triangle_mesh(0.0);
        let b = triangle_mesh(10.0);
        let mut scratch = BooleanScratch::new();
        let a_bvh = BooleanBvh::build(&a, FaceTriangulation::Fan, &mut scratch);
        let b_bvh = BooleanBvh::build(&b, FaceTriangulation::Fan, &mut scratch);
        let mut candidates = Vec::new();

        let stats = a_bvh.query_overlaps(&b_bvh, &mut scratch, &mut candidates);

        assert_eq!(stats.total_pairs, 1);
        assert_eq!(stats.candidate_pairs, 0);
        assert!(candidates.is_empty());
    }

    #[test]
    fn broad_phase_reports_overlapping_triangle_pair() {
        let a = triangle_mesh(0.0);
        let b = triangle_mesh(0.25);
        let a_face = first_face(&a);
        let b_face = first_face(&b);
        let mut scratch = BooleanScratch::new();
        let a_bvh = BooleanBvh::build(&a, FaceTriangulation::Fan, &mut scratch);
        let b_bvh = BooleanBvh::build(&b, FaceTriangulation::Fan, &mut scratch);
        let mut candidates = Vec::new();

        let stats = a_bvh.query_overlaps(&b_bvh, &mut scratch, &mut candidates);

        assert_eq!(stats.total_pairs, 1);
        assert_eq!(stats.candidate_pairs, 1);
        assert_eq!(
            candidates,
            vec![BooleanCandidatePair {
                a: BooleanTriangleRef {
                    face: a_face,
                    triangle_index: 0,
                },
                b: BooleanTriangleRef {
                    face: b_face,
                    triangle_index: 0,
                },
            }]
        );
    }

    #[test]
    fn broad_phase_orders_candidates_deterministically() {
        let a = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [1, 3, 2]],
            &BuildParams::default(),
        )
        .expect("two-triangle mesh should build");
        let b = triangle_mesh(0.25);
        let a_faces = a.faces().collect::<Vec<_>>();
        let b_face = first_face(&b);
        let mut scratch = BooleanScratch::new();
        let a_bvh = BooleanBvh::build(&a, FaceTriangulation::Fan, &mut scratch);
        let b_bvh = BooleanBvh::build(&b, FaceTriangulation::Fan, &mut scratch);
        let mut candidates = Vec::new();

        let stats = a_bvh.query_overlaps(&b_bvh, &mut scratch, &mut candidates);

        assert_eq!(stats.total_pairs, 2);
        assert_eq!(stats.candidate_pairs, 2);
        assert_eq!(
            candidates,
            vec![
                BooleanCandidatePair {
                    a: BooleanTriangleRef {
                        face: a_faces[0],
                        triangle_index: 0,
                    },
                    b: BooleanTriangleRef {
                        face: b_face,
                        triangle_index: 0,
                    },
                },
                BooleanCandidatePair {
                    a: BooleanTriangleRef {
                        face: a_faces[1],
                        triangle_index: 0,
                    },
                    b: BooleanTriangleRef {
                        face: b_face,
                        triangle_index: 0,
                    },
                },
            ]
        );
    }

    #[test]
    fn query_clears_output_and_reuses_scratch() {
        let a = triangle_mesh(0.0);
        let b = triangle_mesh(0.25);
        let mut scratch = BooleanScratch::new();
        let a_bvh = BooleanBvh::build(&a, FaceTriangulation::Fan, &mut scratch);
        let b_bvh = BooleanBvh::build(&b, FaceTriangulation::Fan, &mut scratch);
        let mut candidates = Vec::with_capacity(4);
        candidates.push(BooleanCandidatePair {
            a: BooleanTriangleRef {
                face: FaceId::OUTSIDE,
                triangle_index: 999,
            },
            b: BooleanTriangleRef {
                face: FaceId::OUTSIDE,
                triangle_index: 999,
            },
        });
        let old_capacity = candidates.capacity();

        let stats = a_bvh.query_overlaps(&b_bvh, &mut scratch, &mut candidates);

        assert_eq!(stats.candidate_pairs, 1);
        assert_eq!(candidates.len(), 1);
        assert_eq!(candidates.capacity(), old_capacity);
    }

    /// Disjoint unit triangles `T(x)` in the alternating order
    /// `T(4i + shift), T(4m + 4i + shift)`, then the `distant` triangles.
    fn interleaved_triangles(m: u32, shift: f32, distant: &[[[f32; 3]; 3]]) -> Mesh {
        let mut positions = Vec::new();
        for i in 0..m {
            for x in [4 * i, 4 * m + 4 * i] {
                #[expect(clippy::cast_precision_loss, reason = "small exact integers")]
                let x = x as f32 + shift;
                positions.extend([[x, 0.0, 0.0], [x + 1.0, 0.0, 0.0], [x, 1.0, 0.0]]);
            }
        }
        positions.extend(distant.iter().flatten());
        let count = u32::try_from(positions.len() / 3).expect("small mesh");
        let triangles: Vec<[u32; 3]> = (0..count).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect();
        Mesh::from_indexed_triangles(&positions, &triangles, &BuildParams::default())
            .expect("disjoint triangles build")
    }

    /// A triangle at `x` that is `width` long along x.
    fn sliver(x: f32, width: f32) -> [[f32; 3]; 3] {
        [[x, 0.0, 0.0], [x + width, 0.0, 0.0], [x, 1.0, 0.0]]
    }

    #[test]
    fn distant_outlier_does_not_merge_far_apart_leaves() {
        // Distant triangles squeeze every other centroid into the same
        // Morton cell. The hierarchy must still group the rest spatially,
        // or every leaf spans the whole cluster and overlaps every opposing
        // leaf although no triangle boxes overlap. The later outliers are
        // finite but so large that `f32` centroid sums and coordinate
        // ranges overflow; the ordering must not degrade on them either.
        const M: u32 = 2048;
        let p30 = 1_073_741_824.0_f32;
        let p127 = f32::from_bits(254 << 23);
        let p104 = f32::from_bits(231 << 23);
        type Triangle = [[f32; 3]; 3];
        let outliers: [(&[Triangle], &[Triangle]); 3] = [
            (&[sliver(p30, 256.0)], &[sliver(2.0 * p30, 512.0)]),
            (&[sliver(p127, p104)], &[sliver(1.5 * p127, p104)]),
            (
                &[sliver(-p127, p104), sliver(p127, p104)],
                &[sliver(-1.5 * p127, p104), sliver(1.5 * p127, p104)],
            ),
        ];
        for (far_a, far_b) in outliers {
            let a = interleaved_triangles(M, 0.0, far_a);
            let b = interleaved_triangles(M, 2.0, far_b);
            let mut scratch = BooleanScratch::new();
            let bvh_a = BooleanBvh::build(&a, FaceTriangulation::Fan, &mut scratch);
            let bvh_b = BooleanBvh::build(&b, FaceTriangulation::Fan, &mut scratch);
            let mut pairs = Vec::new();
            let stats = bvh_a.query_overlaps(&bvh_b, &mut scratch, &mut pairs);
            assert_eq!(stats.candidate_pairs, 0);

            let mut leaf_pairs = 0_usize;
            let mut stack = Vec::new();
            bvh_a.for_each_overlapping_leaf_pair(&bvh_b, &mut stack, |_, _| leaf_pairs += 1);
            // Each leaf meets a bounded number of spatial neighbours, plus
            // the few leaves that hold a distant triangle and span everything.
            let triangles = bvh_a.entries().len() + bvh_b.entries().len();
            assert!(
                leaf_pairs <= triangles,
                "{leaf_pairs} overlapping leaf pairs for {triangles} triangles \
                 with outliers {far_a:?}"
            );
        }
    }

    #[test]
    fn morton_sort_refines_points_squeezed_into_one_cell() {
        // Alternating near/far points along x, then an outlier that puts
        // all of them in Morton cell zero of the full bounds.
        let mut points: Vec<[f32; 3]> = (0..64_u8)
            .flat_map(|i| [f32::from(i), 64.0 + f32::from(i)])
            .map(|x| [x, 0.0, 0.0])
            .collect();
        points.push([1.0e9, 0.0, 0.0]);
        super::morton_sort(&mut points, |&p| p, 4, &mut Vec::new(), &mut Vec::new());
        let xs: Vec<f32> = points.iter().map(|p| p[0]).collect();
        assert!(xs.is_sorted(), "refined runs follow the curve: {xs:?}");

        // Coincident points cannot separate; they keep their order.
        let mut same = vec![[1.0_f32, 2.0, 3.0]; 9];
        super::morton_sort(&mut same, |&p| p, 4, &mut Vec::new(), &mut Vec::new());
        assert_eq!(same, vec![[1.0, 2.0, 3.0]; 9]);
    }
}
