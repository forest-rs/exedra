// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Deterministic 2D polygon triangulation for Exedra.
//!
//! The crate owns:
//! - triangulation of simple polygons with holes via ear clipping,
//! - deterministic hole bridging into a single ring,
//! - optional constrained-Delaunay edge legalization,
//! - opt-in, budgeted Delaunay refinement with generated vertices.
//!
//! Its decisions use the exact-sign predicates in
//! [`exedra_math::predicates`].
//!
//! Determinism is the contract: identical input bits produce identical output
//! triangles on every platform, in every build mode. The algorithms use only
//! f64 comparisons and exact-sign predicates — no transcendental functions, no
//! ambient epsilons, no hash-order iteration. The default ear clipper resolves ties by
//! lowest stable input index. Constrained Delaunay can start from a spatial
//! ear order before exact legalization selects the canonical diagonals.
//!
//! The [`triangulate`] entry point never invents points, so callers can carry
//! per-vertex provenance through ordinary triangulation unchanged. [`refine()`]
//! is the explicit point-generating entry point; it returns the extended point
//! list and the origin of every generated vertex.
//!
//! The crate intentionally does not know about meshes, curves, flattening
//! tolerances, or any Exedra ID type. Inputs are coordinate slices; outputs
//! are `u32` indices into the concatenation of those slices.
//!
//! ## Input model
//!
//! [`PolygonInput`] describes one planar polygon: an outer loop and zero or
//! more hole loops. Loops are index-free coordinate slices; the outer loop
//! must wind counter-clockwise and holes clockwise (validated, not assumed).
//! Output triangle indices address the virtual concatenation
//! `outer ++ holes[0] ++ holes[1] ++ …`, in order.
//!
//! # Example
//!
//! ```
//! use exedra_triangulate::{PolygonInput, TriParams, triangulate};
//!
//! let square = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]];
//! let input = PolygonInput {
//!     outer: &square,
//!     holes: &[],
//! };
//! let result = triangulate(&input, &TriParams::default()).expect("simple CCW polygon");
//!
//! assert_eq!(result.len(), 2);
//! assert!(result.triangles.iter().flatten().all(|&index| index < 4));
//! ```

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
extern crate alloc;

mod boundary;
mod bridge;
pub use boundary::{BoundaryContactKind, BoundaryEdge};
mod delaunay;
mod earclip;
mod refine;
mod spatial;
#[cfg(test)]
mod torture;

use alloc::vec::Vec;

use crate::bridge::{bridge_holes, prune_collinear_between};
pub use crate::delaunay::legalize;
use crate::delaunay::legalize_edges;
use crate::earclip::{earclip_ring, len_u32};
use crate::refine::refine_cover;
pub use exedra_math::predicates::MAX_COORDINATE;
use exedra_math::predicates::{Orientation, orient2d};

/// One planar polygon: an outer loop with zero or more hole loops.
///
/// Coordinates are f64 pairs. The outer loop must be a simple polygon in
/// counter-clockwise winding; each hole must be simple, clockwise, and
/// strictly inside the outer loop, and holes must not intersect each other.
/// [`validate`](Self::validate) checks the cheap structural subset of these
/// requirements; full geometric validation happens during triangulation,
/// which reports violations as typed [`TriError`]s rather than producing
/// garbage triangles.
#[derive(Copy, Clone, Debug)]
pub struct PolygonInput<'a> {
    /// Outer loop vertices in counter-clockwise order.
    pub outer: &'a [[f64; 2]],
    /// Hole loops, each in clockwise order.
    pub holes: &'a [&'a [[f64; 2]]],
}

impl PolygonInput<'_> {
    /// Total vertex count across the outer loop and all holes.
    #[must_use]
    pub fn vertex_count(&self) -> usize {
        self.outer.len() + self.holes.iter().map(|h| h.len()).sum::<usize>()
    }

    /// Validates structural requirements: loop sizes, finite coordinates,
    /// and the `u32` index budget.
    ///
    /// This is the cheap prefix of validation; winding, simplicity, and
    /// containment are verified during triangulation.
    ///
    /// # Errors
    ///
    /// Returns the first violation found, scanning the outer loop first and
    /// then holes in order.
    pub fn validate(&self) -> Result<(), TriError> {
        if self.vertex_count() > u32::MAX as usize {
            return Err(TriError::TooManyVertices);
        }
        validate_loop(self.outer, None)?;
        for (index, hole) in self.holes.iter().enumerate() {
            validate_loop(hole, Some(index))?;
        }
        Ok(())
    }
}

fn validate_loop(points: &[[f64; 2]], hole: Option<usize>) -> Result<(), TriError> {
    if points.len() < 3 {
        return Err(TriError::DegenerateLoop { hole });
    }
    validate_coordinates(points, hole)
}

fn validate_coordinates(points: &[[f64; 2]], hole: Option<usize>) -> Result<(), TriError> {
    if points
        .iter()
        .any(|p| !p[0].is_finite() || !p[1].is_finite())
    {
        return Err(TriError::NonFiniteCoordinate { hole });
    }
    if points
        .iter()
        .any(|p| p[0].abs() > MAX_COORDINATE || p[1].abs() > MAX_COORDINATE)
    {
        return Err(TriError::CoordinateOutOfRange { hole });
    }
    Ok(())
}

/// Triangulates one polygon.
///
/// The outer loop must be a simple counter-clockwise polygon; holes must be
/// simple, clockwise, strictly inside the outer loop, and mutually disjoint.
/// Output triangles wind counter-clockwise and index the virtual
/// concatenation `outer ++ holes[0] ++ holes[1] ++ …`.
/// A successful result also preserves the simplified input rings exactly:
/// every boundary edge has one incident triangle and every bridge or interior
/// edge has two. This rules out zero-width bridge corridors, which can have
/// the correct summed area while silently joining two aligned holes.
///
/// Deterministic: identical input bits and parameters produce identical
/// output on every platform. Never panics; every failure is a typed
/// [`TriError`].
///
/// # Errors
///
/// Structural violations are reported by [`PolygonInput::validate`];
/// geometric violations surface as [`TriError::WrongWinding`],
/// [`TriError::HoleOutsideOuter`], and [`TriError::NonSimple`].
/// [`TriError::UnbridgeableHole`] and [`TriError::TriangulationFailed`] report
/// construction failures without claiming the original boundary is invalid.
/// Original boundary contacts are checked before cover construction using a
/// spatial broad phase and exact predicates. A contact reports its original
/// edge pair as [`TriError::BoundaryContact`]. Consecutive coincident samples
/// are ignored for effective adjacency; shared endpoints are allowed, while
/// adjacent backtracking overlaps are refused.
pub fn triangulate(
    input: &PolygonInput<'_>,
    params: &TriParams,
) -> Result<Triangulation, TriError> {
    triangulate_with_stats(input, params).map(|evaluation| evaluation.triangulation)
}

/// Triangulates while retaining distinct collinear boundary samples.
///
/// Like [`triangulate`], output indices address the original input concatenation
/// and no points are generated. Every distinct input boundary sample is retained
/// by splitting the triangles adjacent to samples omitted during ear clipping.
/// Consecutive coincident samples cannot form nonzero boundary edges and may
/// still be omitted; callers that attach attributes to such samples must choose
/// their cleanup policy before calling this function.
///
/// With [`TriStrategy::ConstrainedDelaunay`], legalization runs after restoring
/// the boundary samples, so every emitted diagonal receives the chosen policy
/// without first legalizing a cover that restoration would change.
///
/// # Errors
///
/// Returns the same input and geometry errors as [`triangulate`].
pub fn triangulate_preserving_boundary(
    input: &PolygonInput<'_>,
    params: &TriParams,
) -> Result<Triangulation, TriError> {
    let mut cover = build_ear_cover(input, BridgeOrder::for_strategy(params.strategy))?;
    restore_boundary_samples(input, &mut cover.triangles);
    if params.strategy == TriStrategy::ConstrainedDelaunay {
        legalize_edges(&cover.points, &mut cover.triangles);
    }
    Ok(Triangulation {
        triangles: cover.triangles,
    })
}

/// Triangulates one polygon and reports deterministic strategy work.
///
/// This is the diagnostic form of [`triangulate`]. It produces the same
/// triangles and additionally reports work such as constrained-Delaunay edge
/// flips without using global counters.
///
/// # Errors
///
/// Returns the same typed input and geometry errors as [`triangulate`].
pub fn triangulate_with_stats(
    input: &PolygonInput<'_>,
    params: &TriParams,
) -> Result<TriangulationEvaluation, TriError> {
    let cover = build_cover(input, params.strategy)?;
    Ok(TriangulationEvaluation {
        triangulation: Triangulation {
            triangles: cover.triangles,
        },
        stats: TriangulationStats {
            edge_flips: cover.edge_flips,
        },
    })
}

/// Triangulates one polygon and then inserts deterministic generated
/// vertices until every triangle meets the requested quality bound or a
/// budget stops the work.
///
/// The cover starts as the [`TriStrategy::ConstrainedDelaunay`] result and is
/// refined by inserting triangle circumcenters and boundary-segment
/// midpoints in a fixed worst-first order. Unlike [`triangulate`], the result
/// may contain vertices that are not input vertices; they are appended after
/// the input concatenation and each carries a [`SteinerOrigin`] so callers
/// can extend per-vertex provenance deliberately.
///
/// Refinement is deterministic: identical input bits and parameters produce
/// identical generated coordinates and triangles on every platform. Scaling
/// every coordinate by the same power of two scales the generated
/// coordinates exactly and leaves the triangles unchanged, absent overflow.
/// Every triangle winds counter-clockwise; a candidate insertion that would
/// violate that is declined and counted rather than emitted.
/// After restoring boundary samples when splits are forbidden, a legalized
/// cover that already meets the requested quality bound is returned unchanged:
/// boundary encroachment alone does not request a conforming-Delaunay pass.
///
/// Generated boundary vertices are rounded midpoints, so a split boundary
/// segment becomes two segments that meet within rounding of the original
/// line. Callers that cannot accept new boundary vertices, for example a cap
/// that must share edges with untouched side walls, set
/// [`RefineParams::boundary_splits`] to [`BoundarySplits::Forbidden`]; the
/// initial cover restores distinct collinear input samples so each original
/// boundary edge remains available to such callers. The refiner then declines
/// work that would need a split, which weakens the quality it can reach near
/// the boundary.
///
/// # Errors
///
/// Returns the same typed input and geometry errors as [`triangulate`], and
/// [`TriError::InvalidParams`] when the quality bound is not a finite positive
/// number.
pub fn refine(
    input: &PolygonInput<'_>,
    params: &RefineParams,
) -> Result<RefinedTriangulation, TriError> {
    if !params.max_radius_edge_ratio.is_finite() || params.max_radius_edge_ratio <= 0.0 {
        return Err(TriError::InvalidParams);
    }
    let mut cover = build_ear_cover(input, BridgeOrder::ShortFirst)?;
    if params.boundary_splits == BoundarySplits::Forbidden {
        restore_boundary_samples(input, &mut cover.triangles);
    }
    cover.edge_flips = legalize_edges(&cover.points, &mut cover.triangles);
    let mut points = cover.points;
    let refined = refine_cover(&mut points, cover.triangles, params, cover.edge_flips);
    Ok(RefinedTriangulation {
        triangles: refined.triangles,
        points,
        input_vertex_count: len_u32(input.vertex_count()),
        steiner: refined.origins,
        stats: refined.stats,
    })
}

/// Restores distinct collinear input samples before interior-only refinement.
/// The accepted cover identifies retained samples; ring order identifies each
/// omitted chain, including chains that cross the ring's index-zero seam.
fn restore_boundary_samples(input: &PolygonInput<'_>, triangles: &mut Vec<[u32; 3]>) {
    let mut retained = alloc::vec![false; input.vertex_count()];
    for &vertex in triangles.iter().flatten() {
        retained[vertex as usize] = true;
    }
    if retained.iter().all(|&present| present) {
        return;
    }
    // Only directed ring edges need owners. A vertex has exactly one outgoing
    // boundary edge, so dense input-index tables replace a tree containing all
    // three directed edges of every triangle. Splits update the two local
    // triangles in constant time without allocating tree nodes.
    let mut next = alloc::vec![u32::MAX; input.vertex_count()];
    let mut base = 0_u32;
    for ring in core::iter::once(input.outer).chain(input.holes.iter().copied()) {
        let len = len_u32(ring.len());
        for from in 0..len {
            if !retained[(base + from) as usize] {
                continue;
            }
            let mut to = (from + 1) % len;
            while !retained[(base + to) as usize] {
                to = (to + 1) % len;
            }
            next[(base + from) as usize] = base + to;
        }
        base += len;
    }
    let mut owners = alloc::vec![usize::MAX; input.vertex_count()];
    for (index, &[a, b, c]) in triangles.iter().enumerate() {
        for (from, to) in [(a, b), (b, c), (c, a)] {
            if next[from as usize] == to {
                owners[from as usize] = index;
            }
        }
    }
    let mut base = 0_u32;
    for ring in core::iter::once(input.outer).chain(input.holes.iter().copied()) {
        let len = len_u32(ring.len());
        let start = (0..len)
            .find(|&v| retained[(base + v) as usize])
            .expect("validated cover retains each ring");
        let mut from = start;
        loop {
            let mut to = (from + 1) % len;
            while !retained[(base + to) as usize] {
                to = (to + 1) % len;
            }
            let mut previous = from;
            let mut sample = (from + 1) % len;
            while sample != to {
                // Coincident input samples cannot form a nonzero boundary edge.
                if ring[sample as usize] != ring[previous as usize]
                    && ring[sample as usize] != ring[to as usize]
                {
                    let (a, b, v) = (base + previous, base + to, base + sample);
                    let index = owners[a as usize];
                    assert_ne!(index, usize::MAX, "accepted boundary edge has an owner");
                    let c = *triangles[index]
                        .iter()
                        .find(|&&v| v != a && v != b)
                        .expect("boundary triangle apex");
                    let added = triangles.len();
                    triangles[index] = [a, v, c];
                    triangles.push([v, b, c]);
                    next[a as usize] = v;
                    next[v as usize] = b;
                    for ((from, to), owner) in [
                        ((a, v), index),
                        ((v, c), index),
                        ((c, a), index),
                        ((v, b), added),
                        ((b, c), added),
                        ((c, v), added),
                    ] {
                        if next[from as usize] == to {
                            owners[from as usize] = owner;
                        }
                    }
                    previous = sample;
                }
                sample = (sample + 1) % len;
            }
            from = to;
            if from == start {
                break;
            }
        }
        base += len;
    }
}

/// A validated cover over the materialized input concatenation.
struct Cover {
    points: Vec<[f64; 2]>,
    triangles: Vec<[u32; 3]>,
    edge_flips: usize,
}

#[derive(Copy, Clone)]
enum BridgeOrder {
    StableLabels,
    ShortFirst,
}

impl BridgeOrder {
    fn for_strategy(strategy: TriStrategy) -> Self {
        match strategy {
            TriStrategy::EarClip => Self::StableLabels,
            TriStrategy::ConstrainedDelaunay => Self::ShortFirst,
        }
    }
}

fn build_cover(input: &PolygonInput<'_>, strategy: TriStrategy) -> Result<Cover, TriError> {
    let mut cover = build_ear_cover(input, BridgeOrder::for_strategy(strategy))?;
    if strategy == TriStrategy::ConstrainedDelaunay {
        cover.edge_flips = legalize_edges(&cover.points, &mut cover.triangles);
    }
    Ok(cover)
}

// At the lowest of the leftmost vertices, a simple ring must turn toward
// its interior. The exact turn there gives the winding of the entire ring.
fn ring_winding(points: &[[f64; 2]]) -> Orientation {
    let mut corner = 0;
    for i in 1..points.len() {
        if points[i] < points[corner] {
            corner = i;
        }
    }
    let at = points[corner];
    let mut neighbors = points[corner..].iter().chain(&points[..corner]);
    let next = neighbors.clone().find(|&&p| p != at);
    let previous = neighbors.rfind(|&&p| p != at);
    match (previous, next) {
        (Some(&a), Some(&b)) => orient2d(a, at, b),
        _ => Orientation::Collinear,
    }
}

fn build_ear_cover(input: &PolygonInput<'_>, order: BridgeOrder) -> Result<Cover, TriError> {
    input.validate()?;

    // Materialize the virtual concatenation the output indices address.
    let mut points: Vec<[f64; 2]> = Vec::with_capacity(input.vertex_count());
    points.extend_from_slice(input.outer);
    let mut hole_ranges: Vec<(u32, u32)> = Vec::with_capacity(input.holes.len());
    for hole in input.holes {
        hole_ranges.push((len_u32(points.len()), len_u32(hole.len())));
        points.extend_from_slice(hole);
    }

    if ring_winding(input.outer) != Orientation::Ccw {
        return Err(TriError::WrongWinding { hole: None });
    }
    for (index, hole) in input.holes.iter().enumerate() {
        if ring_winding(hole) != Orientation::Cw {
            return Err(TriError::WrongWinding { hole: Some(index) });
        }
    }

    boundary::validate(input)?;
    let outer_len = len_u32(input.outer.len());

    // EarClip keeps its historical label-first cover. Delaunay's canonical
    // result does not depend on its accepted starting cover, so it can prefer
    // short visible bridges and avoid expensive long initial diagonals.
    let mut attempts = [
        (0, false, false),
        (1, true, false),
        (2, false, true),
        (3, true, true),
    ];
    if matches!(order, BridgeOrder::ShortFirst) {
        attempts.swap(0, 2);
        attempts.swap(1, 3);
    }
    let mut last_error = TriError::TriangulationFailed {
        stage: TriangulationStage::BoundaryIncidence,
    };
    let mut last_rank = 0;
    let mut record_error = |rank, error| {
        // Complete refusal keeps the historical final diagnosis even when
        // successful covers are tried in a different priority order.
        if rank >= last_rank {
            last_rank = rank;
            last_error = error;
        }
    };
    for (rank, descending_y_ties, nearest_candidates) in attempts {
        let composite = match bridge_holes(
            &points,
            (0..outer_len).collect(),
            &hole_ranges,
            descending_y_ties,
            nearest_candidates,
        ) {
            Ok(composite) => composite,
            Err(error) => {
                record_error(rank, error);
                continue;
            }
        };
        let mut triangles = Vec::with_capacity(composite.len().saturating_sub(2));
        let spatial_scan = matches!(order, BridgeOrder::ShortFirst)
            && hole_ranges.is_empty()
            && composite.len() > 4;
        if let Err(error) = earclip_ring(&points, &composite, &mut triangles, spatial_scan) {
            record_error(rank, error);
            continue;
        }
        if !triangulation_preserves_boundaries(
            &points,
            outer_len,
            &hole_ranges,
            &triangles,
            composite,
        ) {
            record_error(
                rank,
                TriError::TriangulationFailed {
                    stage: TriangulationStage::BoundaryIncidence,
                },
            );
            continue;
        }
        return Ok(Cover {
            points,
            triangles,
            edge_flips: 0,
        });
    }
    Err(last_error)
}

/// Checks that triangle edge incidence reproduces exactly the simplified
/// input rings: boundary edges occur once and every bridge/interior edge
/// occurs twice. Area agreement alone cannot detect a zero-width bridge
/// corridor that silently joins two aligned holes.
fn triangulation_preserves_boundaries(
    points: &[[f64; 2]],
    outer_len: u32,
    holes: &[(u32, u32)],
    triangles: &[[u32; 3]],
    mut ring: Vec<u32>,
) -> bool {
    let edge = |a: u32, b: u32| (a.min(b), a.max(b));
    let mut expected = Vec::with_capacity(points.len());
    // Reuse the clipped polygon's storage, but rebuild each ring from
    // the input so the check is independent of the chosen bridges.
    for (base, len) in core::iter::once((0, outer_len)).chain(holes.iter().copied()) {
        ring.clear();
        ring.extend(base..base + len);
        prune_collinear_between(points, &mut ring);
        if ring.len() < 3 {
            return false;
        }
        for index in 0..ring.len() {
            expected.push(edge(ring[index], ring[(index + 1) % ring.len()]));
        }
    }
    expected.sort_unstable();

    // Sorting puts all uses of an edge together. Compare singleton
    // runs directly with the ordered boundary, skipping interior pairs.
    let mut incidence = Vec::with_capacity(3 * triangles.len());
    for &[a, b, c] in triangles {
        incidence.extend([edge(a, b), edge(b, c), edge(c, a)]);
    }
    incidence.sort_unstable();
    let mut boundary = expected.into_iter();
    for uses in incidence.chunk_by(|a, b| a == b) {
        match uses {
            [single] if boundary.next() == Some(*single) => {}
            [_, _] => {}
            _ => return false,
        }
    }
    boundary.next().is_none()
}

/// Triangulation parameters.
///
/// The default configuration is the supported v1 behavior: deterministic ear
/// clipping with hole bridging. [`TriStrategy`] also offers opt-in exact edge
/// legalization; each strategy is independently deterministic.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TriParams {
    /// Triangulation strategy to apply.
    pub strategy: TriStrategy,
}

impl TriParams {
    /// Selects deterministic ear clipping without an edge-quality pass.
    #[must_use]
    pub const fn ear_clip() -> Self {
        Self {
            strategy: TriStrategy::EarClip,
        }
    }

    /// Selects ear clipping followed by constrained-Delaunay legalization.
    #[must_use]
    pub const fn constrained_delaunay() -> Self {
        Self {
            strategy: TriStrategy::ConstrainedDelaunay,
        }
    }
}

/// Selects the triangulation algorithm.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum TriStrategy {
    /// Deterministic ear clipping with hole bridging.
    ///
    /// Ambiguous ear choices resolve by lowest stable input index. Suitable
    /// for the small, well-conditioned loops produced by profile flattening;
    /// O(n³) in the worst case in the bridged ring's vertex count.
    #[default]
    EarClip,
    /// Ear clipping followed by exact constrained-Delaunay edge legalization.
    ///
    /// Polygon and hole boundaries remain fixed. Unconstrained interior edges
    /// are flipped in stable canonical order; exact cocircular ties choose the
    /// lexicographically smaller diagonal. The result uses only input vertices.
    ConstrainedDelaunay,
}

/// Structured triangulation failure.
///
/// Errors distinguish invalid input classes from internal invariant
/// violations so callers can report actionable diagnostics. The triangulator
/// never panics on any input.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum TriError {
    /// A loop has fewer than three vertices. `hole` is the hole index, or
    /// `None` for the outer loop.
    DegenerateLoop {
        /// Index of the offending hole, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// A coordinate is NaN or infinite. `hole` is the hole index, or `None`
    /// for the outer loop.
    NonFiniteCoordinate {
        /// Index of the offending hole, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// A coordinate magnitude exceeds [`MAX_COORDINATE`], the bound that
    /// keeps the exact predicates overflow-free. `hole` is the hole index,
    /// or `None` for the outer loop.
    CoordinateOutOfRange {
        /// Index of the offending hole, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// A loop winds the wrong way: the outer loop must be counter-clockwise
    /// and holes clockwise. `hole` is the hole index, or `None` for the
    /// outer loop.
    WrongWinding {
        /// Index of the offending hole, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// An input loop degenerates to fewer than three vertices after removing
    /// collinear samples. This does not describe an ear-clipping failure on
    /// the composite ring synthesized by hole bridging.
    NonSimple,
    /// A cover could not be constructed or its boundary incidence was wrong.
    /// No crossing/touching input-edge witness was found. This is not proof
    /// that the original input is invalid; do not report it as such.
    TriangulationFailed {
        /// Stage that refused the final deterministic attempt.
        stage: TriangulationStage,
    },
    /// A hole's anchor vertex is not strictly inside the outer loop.
    HoleOutsideOuter {
        /// Index of the offending hole.
        hole: usize,
    },
    /// No admissible bridge was found from this hole's chosen anchor to the
    /// current composite ring. This does not prove the input boundary invalid.
    UnbridgeableHole {
        /// Index of the offending hole.
        hole: usize,
    },
    /// Failed triangulation found crossing or touching nonadjacent input edges.
    /// The edge pair is a geometric witness, not a rejected candidate bridge.
    BoundaryContact {
        /// First edge in original outer-then-hole boundary order.
        first: BoundaryEdge,
        /// Second original edge.
        second: BoundaryEdge,
        /// Exact relationship of these sampled segments.
        kind: BoundaryContactKind,
    },
    /// A triangle supplied to [`legalize`] has invalid indices, winding or edge incidence.
    InvalidTriangle {
        /// Zero-based input triangle offset.
        triangle: usize,
    },
    /// Total vertex count exceeds the `u32` index budget.
    TooManyVertices,
    /// The refinement quality bound is non-finite or not positive.
    InvalidParams,
}

impl core::fmt::Display for TriError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::BoundaryContact {
                first,
                second,
                kind,
            } => {
                let relation = match kind {
                    BoundaryContactKind::Crossing => "crosses",
                    BoundaryContactKind::Touching => "touches or overlaps",
                };
                write!(f, "{first} {relation} {second}")
            }
            Self::DegenerateLoop { hole: None } => {
                write!(f, "outer loop has fewer than three vertices")
            }
            Self::DegenerateLoop { hole: Some(i) } => {
                write!(f, "hole {i} has fewer than three vertices")
            }
            Self::NonFiniteCoordinate { hole: None } => {
                write!(f, "outer loop contains a non-finite coordinate")
            }
            Self::NonFiniteCoordinate { hole: Some(i) } => {
                write!(f, "hole {i} contains a non-finite coordinate")
            }
            Self::CoordinateOutOfRange { hole: None } => {
                write!(
                    f,
                    "outer loop coordinate magnitude exceeds the supported range"
                )
            }
            Self::CoordinateOutOfRange { hole: Some(i) } => {
                write!(
                    f,
                    "hole {i} coordinate magnitude exceeds the supported range"
                )
            }
            Self::WrongWinding { hole: None } => {
                write!(f, "outer loop must wind counter-clockwise")
            }
            Self::WrongWinding { hole: Some(i) } => {
                write!(f, "hole {i} must wind clockwise")
            }
            Self::NonSimple => {
                write!(f, "an input loop degenerates after collinear pruning")
            }
            Self::TriangulationFailed { stage } => {
                let step = match stage {
                    TriangulationStage::EarClipping => "ear clipping",
                    TriangulationStage::BoundaryIncidence => "boundary incidence validation",
                };
                write!(
                    f,
                    "triangulation failed during {step}; input validity is undetermined"
                )
            }
            Self::HoleOutsideOuter { hole } => {
                write!(f, "hole {hole} is not strictly inside the outer loop")
            }
            Self::UnbridgeableHole { hole } => {
                write!(f, "no admissible bridge found for hole {hole}")
            }
            Self::InvalidTriangle { triangle } => write!(
                f,
                "invalid indices, winding or edge incidence at triangle {triangle}"
            ),
            Self::TooManyVertices => write!(f, "total vertex count exceeds u32 indices"),
            Self::InvalidParams => {
                write!(f, "refinement quality bound must be finite and positive")
            }
        }
    }
}

impl core::error::Error for TriError {}

/// Construction stage that failed without a proven input-boundary violation.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TriangulationStage {
    /// The synthesized ring could not be completely clipped into CCW ears.
    EarClipping,
    /// Triangle edges did not reproduce the original simplified boundaries.
    BoundaryIncidence,
}

/// Triangulation output: triangles as indices into the input concatenation.
///
/// Indices address `outer ++ holes[0] ++ holes[1] ++ …` in input order. Every
/// index refers to an input vertex; triangulation never introduces points.
/// Triangle order and vertex order within each triangle are deterministic for
/// fixed input and parameters, and every triangle winds counter-clockwise.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Triangulation {
    /// Triangles in deterministic emission order.
    pub triangles: Vec<[u32; 3]>,
}

impl Triangulation {
    /// Number of triangles.
    #[must_use]
    pub fn len(&self) -> usize {
        self.triangles.len()
    }

    /// Returns true when no triangles were produced.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }
}

/// Triangulation result together with deterministic strategy work.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TriangulationEvaluation {
    /// Resulting input-indexed triangles.
    pub triangulation: Triangulation,
    /// Work performed after the initial ear-clipped cover was built.
    pub stats: TriangulationStats,
}

/// Deterministic work counters for one triangulation.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TriangulationStats {
    /// Number of unconstrained interior edge flips.
    ///
    /// This is zero for [`TriStrategy::EarClip`].
    pub edge_flips: usize,
}

/// Parameters for [`refine()`].
///
/// The quality bound is the maximum allowed ratio of circumradius to
/// shortest edge, `B`. Every triangle meeting it has minimum angle at least
/// `asin(1 / (2B))`: `1.0` allows nothing below 30° and the default
/// `sqrt(2)` nothing below about 20.7°, the classic bound below which
/// Ruppert refinement is proven to terminate for inputs without small
/// angles. Tighter bounds and small input angles make the budget the
/// effective stopping rule; [`RefineStats`] reports which happened.
///
/// Use [`RefineParams::new`] for an explicit quality bound and the `with_*`
/// methods to tune the work and boundary policy.
#[derive(Copy, Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct RefineParams {
    /// Maximum circumradius-to-shortest-edge ratio; finite and positive.
    pub max_radius_edge_ratio: f64,
    /// Hard cap on generated vertices. Zero returns the legalized cover.
    pub max_steiner_points: u32,
    /// Hard cap on attempted candidate insertions after initial triangulation.
    /// Declined candidates count too; zero returns the legalized cover.
    pub max_candidate_insertions: u32,
    /// Whether boundary segments may be split by generated midpoints.
    pub boundary_splits: BoundarySplits,
}

impl RefineParams {
    /// Creates parameters with `max_radius_edge_ratio` and the default vertex
    /// budget and boundary policy.
    ///
    /// Validation is deferred to [`refine()`], which reports
    /// [`TriError::InvalidParams`] for a non-finite or non-positive bound.
    #[must_use]
    pub const fn new(max_radius_edge_ratio: f64) -> Self {
        Self {
            max_radius_edge_ratio,
            max_steiner_points: 1024,
            max_candidate_insertions: 16384,
            boundary_splits: BoundarySplits::Allowed,
        }
    }

    /// Replaces the hard generated-vertex budget.
    #[must_use]
    pub const fn with_max_steiner_points(mut self, max_steiner_points: u32) -> Self {
        self.max_steiner_points = max_steiner_points;
        self
    }

    /// Replaces the candidate-insertion attempt budget. This bounds refinement
    /// iterations, not the work inside one geometric insertion or initial CDT.
    #[must_use]
    pub const fn with_max_candidate_insertions(mut self, maximum: u32) -> Self {
        self.max_candidate_insertions = maximum;
        self
    }

    /// Replaces the boundary-splitting policy.
    #[must_use]
    pub const fn with_boundary_splits(mut self, boundary_splits: BoundarySplits) -> Self {
        self.boundary_splits = boundary_splits;
        self
    }
}

impl Default for RefineParams {
    fn default() -> Self {
        Self::new(core::f64::consts::SQRT_2)
    }
}

/// Whether [`refine()`] may place generated vertices on boundary segments.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum BoundarySplits {
    /// Encroached and blocking segments split at their rounded midpoint.
    #[default]
    Allowed,
    /// Distinct input boundary samples, including collinear ones, are retained.
    /// Work that would need a generated boundary vertex is declined and counted.
    Forbidden,
}

/// Provenance of one generated vertex.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SteinerOrigin {
    /// A point on a boundary segment, splitting the simplified boundary
    /// edge bounded by these two input indices (ascending). The indices are
    /// consecutive ring vertices unless exactly collinear input samples
    /// between them were pruned.
    Boundary {
        /// Input indices bounding the split boundary edge.
        edge: [u32; 2],
    },
    /// A circumcenter strictly inside the polygon.
    Interior,
}

/// Output of [`refine()`]: a CCW cover over the input vertices plus generated
/// vertices.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct RefinedTriangulation {
    /// Counter-clockwise triangles indexing `points`, in canonical order.
    pub triangles: Vec<[u32; 3]>,
    /// The input concatenation `outer ++ holes[0] ++ …` followed by every
    /// generated vertex in insertion order.
    pub points: Vec<[f64; 2]>,
    /// Number of leading input vertices in `points`.
    pub input_vertex_count: u32,
    /// Provenance for `points[input_vertex_count..]`, in the same order.
    pub steiner: Vec<SteinerOrigin>,
    /// Deterministic work and outcome counters.
    pub stats: RefineStats,
}

/// Deterministic work and outcome counters for one [`refine()`] call.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct RefineStats {
    /// Edge flips performed by legalization and by every insertion.
    pub edge_flips: usize,
    /// Generated vertices emitted.
    pub steiner_points: u32,
    /// Generated vertices placed on boundary segments.
    pub boundary_splits: u32,
    /// Generated vertices placed strictly inside the polygon.
    pub interior_insertions: u32,
    /// Candidate insertions declined because they would duplicate a vertex,
    /// produce a non-CCW triangle, need a forbidden boundary split, or could
    /// not be located.
    pub declined_insertions: u32,
    /// Attempted candidate insertions, including declined candidates.
    pub candidate_insertions: u32,
    /// Triangles still violating the quality bound when refinement stopped.
    pub remaining_bad_triangles: usize,
    /// Remaining violations whose smallest angle lies between two boundary
    /// segments. The input fixes that angle, so no insertion can meet the
    /// bound there; these are never chased.
    pub input_limited_triangles: usize,
    /// Whether the configured generated-point or candidate-insertion budget, or the representable
    /// internal index budget stopped refinement with work pending.
    pub budget_exhausted: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::collections::BTreeMap;

    const SQUARE: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

    #[test]
    fn validate_accepts_simple_square() {
        let input = PolygonInput {
            outer: &SQUARE,
            holes: &[],
        };
        assert_eq!(input.validate(), Ok(()));
        assert_eq!(input.vertex_count(), 4);
    }

    #[test]
    fn validate_rejects_short_outer_loop() {
        let input = PolygonInput {
            outer: &SQUARE[..2],
            holes: &[],
        };
        assert_eq!(
            input.validate(),
            Err(TriError::DegenerateLoop { hole: None })
        );
    }

    #[test]
    fn validate_rejects_short_hole_by_index() {
        let hole: [[f64; 2]; 2] = [[0.25, 0.25], [0.5, 0.25]];
        let input = PolygonInput {
            outer: &SQUARE,
            holes: &[&hole],
        };
        assert_eq!(
            input.validate(),
            Err(TriError::DegenerateLoop { hole: Some(0) })
        );
    }

    #[test]
    fn validate_rejects_non_finite_coordinates() {
        let bad: [[f64; 2]; 3] = [[0.0, 0.0], [1.0, f64::NAN], [1.0, 1.0]];
        let input = PolygonInput {
            outer: &bad,
            holes: &[],
        };
        assert_eq!(
            input.validate(),
            Err(TriError::NonFiniteCoordinate { hole: None })
        );
    }

    #[test]
    fn params_default_is_ear_clip() {
        assert_eq!(TriParams::default().strategy, TriStrategy::EarClip);
    }

    fn constrained_delaunay_params() -> TriParams {
        TriParams::constrained_delaunay()
    }

    /// Twice the signed area of the triangle `(a, b, c)` over `points`.
    fn tri_area2(points: &[[f64; 2]], t: [u32; 3]) -> f64 {
        let a = points[t[0] as usize];
        let b = points[t[1] as usize];
        let c = points[t[2] as usize];
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    }

    /// Twice the signed shoelace area of one test ring.
    fn ring_area2(points: &[[f64; 2]]) -> f64 {
        points
            .iter()
            .enumerate()
            .map(|(index, point)| {
                let next = points[(index + 1) % points.len()];
                point[0] * next[1] - next[0] * point[1]
            })
            .sum()
    }

    /// Asserts the invariants every successful triangulation must satisfy:
    /// n-2 triangle count bound, positive (CCW) triangle areas, area sum
    /// matching the polygon, and double-run determinism.
    fn assert_triangulation(outer: &[[f64; 2]], expected_area2: f64) -> Triangulation {
        let input = PolygonInput { outer, holes: &[] };
        let params = TriParams::default();
        let result = triangulate(&input, &params).expect("triangulation must succeed");
        let again = triangulate(&input, &params).expect("second run must succeed");
        assert_eq!(result, again, "triangulation must be deterministic");

        let mut area2 = 0.0;
        for &t in &result.triangles {
            let a2 = tri_area2(outer, t);
            assert!(a2 > 0.0, "triangle {t:?} must wind counter-clockwise");
            area2 += a2;
        }
        let scale = expected_area2.abs().max(1.0);
        assert!(
            (area2 - expected_area2).abs() <= scale * 1e-12,
            "area sum {area2} must match polygon area {expected_area2}"
        );
        result
    }

    #[test]
    fn square_clips_to_two_triangles() {
        let result = assert_triangulation(&SQUARE, 2.0);
        assert_eq!(result.len(), 2);
    }

    #[test]
    fn delaunay_sweeps_across_both_sides_of_a_thin_lens() {
        // Clipping in boundary order fans across the entire lens. Spatial
        // order reaches the same canonical cover with only local flips.
        let height = |x: f64| 2. + x * (64. - x) / 4096.;
        let mut outer: Vec<_> = (0..=64)
            .map(f64::from)
            .map(|x| [x, -height(x)])
            .chain((0..=64).rev().map(f64::from).map(|x| [x, height(x)]))
            .collect();
        for shift in [0, 57, 64] {
            outer.rotate_left(shift);
            let input = PolygonInput {
                outer: &outer,
                holes: &[],
            };
            let mut reference = triangulate(&input, &TriParams::ear_clip())
                .unwrap()
                .triangles;
            let original = legalize_edges(&outer, &mut reference);
            let result =
                triangulate_with_stats(&input, &TriParams::constrained_delaunay()).unwrap();
            assert_eq!(result.triangulation.triangles, reference);
            assert!(result.stats.edge_flips <= outer.len());
            assert!(original > result.stats.edge_flips);
            for point in &mut outer {
                *point = [-point[1], point[0]];
            }
        }
    }

    #[test]
    fn constrained_delaunay_flips_the_choice_driven_quad() {
        // The default ear diagonal is locally illegal, so the opt-in strategy
        // must choose the other diagonal and report exactly one flip.
        let outer = [[4.9, 4.9], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let input = PolygonInput {
            outer: &outer,
            holes: &[],
        };
        let evaluation = triangulate_with_stats(&input, &constrained_delaunay_params())
            .expect("choice-driven quad triangulates");
        assert_eq!(evaluation.stats.edge_flips, 1);
        assert_eq!(evaluation.triangulation.triangles, [[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn constrained_delaunay_cocircular_tie_is_canonical() {
        // An exact square has two Delaunay diagonals; the symbolic tie rule
        // must select the one containing the lowest stable input index.
        let outer = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]];
        let input = PolygonInput {
            outer: &outer,
            holes: &[],
        };
        let first = triangulate_with_stats(&input, &constrained_delaunay_params())
            .expect("cocircular quad triangulates");
        let second = triangulate_with_stats(&input, &constrained_delaunay_params())
            .expect("repeat triangulation succeeds");
        assert_eq!(first, second);
        assert_eq!(first.triangulation.triangles, [[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn a_distant_corner_does_not_reverse_ring_winding() {
        let h = (1_u64 << 56) as f64;
        let mut ring = [[h, h], [0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [3.0, 1.0]];
        let outer = [[-h, -h], [2.0 * h, -h], [2.0 * h, 2.0 * h], [-h, 2.0 * h]];
        for _ in 0..ring.len() {
            let input = PolygonInput {
                outer: &ring,
                holes: &[],
            };
            let cover = triangulate(&input, &TriParams::ear_clip()).unwrap();
            assert_eq!(cover.len(), 3);
            for triangle in cover.triangles {
                let [a, b, c] = triangle.map(|index| ring[index as usize]);
                assert_eq!(orient2d(a, b, c), Orientation::Ccw);
            }
            let hole_input = PolygonInput {
                outer: &outer,
                holes: &[&ring],
            };
            assert_eq!(
                triangulate(&hole_input, &TriParams::ear_clip()),
                Err(TriError::WrongWinding { hole: Some(0) })
            );
            ring.reverse();
            let input = PolygonInput {
                outer: &ring,
                holes: &[],
            };
            assert_eq!(
                triangulate(&input, &TriParams::ear_clip()),
                Err(TriError::WrongWinding { hole: None })
            );
            let hole_input = PolygonInput {
                outer: &outer,
                holes: &[&ring],
            };
            assert_eq!(
                triangulate(&hole_input, &TriParams::ear_clip())
                    .unwrap()
                    .len(),
                9
            );
            ring.reverse();
            ring.rotate_left(1);
        }
    }

    #[test]
    fn concave_l_profile_clips_correctly() {
        // L-shape: 1x1 square with the top-right 0.5 x 0.5 quadrant removed.
        let l: [[f64; 2]; 6] = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 0.5],
            [0.5, 0.5],
            [0.5, 1.0],
            [0.0, 1.0],
        ];
        let result = assert_triangulation(&l, 2.0 * 0.75);
        assert_eq!(result.len(), 4);
    }

    #[test]
    fn spiky_concave_polygon_clips_correctly() {
        // A comb-like profile with deep concavities.
        let comb: [[f64; 2]; 8] = [
            [0.0, 0.0],
            [6.0, 0.0],
            [6.0, 3.0],
            [5.0, 1.0],
            [4.0, 3.0],
            [2.0, 1.0],
            [1.0, 3.0],
            [0.0, 3.0],
        ];
        let result = assert_triangulation(&comb, 26.0);
        assert_eq!(result.len(), comb.len() - 2);
    }

    #[test]
    fn collinear_vertices_are_pruned() {
        // Square with redundant collinear vertices along the bottom edge.
        let redundant: [[f64; 2]; 6] = [
            [0.0, 0.0],
            [0.5, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.5, 1.0],
            [0.0, 1.0],
        ];
        let result = assert_triangulation(&redundant, 2.0);
        // Collinear vertices may be dropped or kept as degenerate-free ears;
        // either way the area invariant above holds and nothing panics.
        assert!(result.len() >= 2, "at least the square itself is covered");
    }

    #[test]
    fn duplicate_consecutive_points_are_pruned() {
        let doubled: [[f64; 2]; 5] = [[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let result = assert_triangulation(&doubled, 2.0);
        assert_eq!(result.len(), 2);
    }

    #[test]
    fn incidence_rejects_overused_interior_edges_even_with_a_complete_outline() {
        let hexagon = [[0., 1.], [1., 0.], [2., 0.], [3., 1.], [2., 2.], [1., 2.]];
        let center = [0, 2, 4];
        let mut triangles = alloc::vec![[0, 1, 2], [2, 3, 4], [4, 5, 0], center];
        let valid = |tris: &[[u32; 3]]| {
            triangulation_preserves_boundaries(&hexagon, 6, &[], tris, Vec::new())
        };
        assert!(valid(&triangles));
        // Repeating the center leaves all six boundary counts unchanged.
        triangles.push(center);
        assert!(!valid(&triangles));
        triangles.push(center);
        assert!(!valid(&triangles));
    }

    #[test]
    fn boundary_preserving_triangulation_restores_outer_and_hole_samples() {
        // Both rings have collinear chains crossing their index-zero seam.
        let outer = [[1.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0], [0.0, 0.0]];
        let hole = [[0.5, 1.0], [0.5, 1.5], [1.5, 1.5], [1.5, 0.5], [0.5, 0.5]];
        let holes = [&hole[..]];
        let input = PolygonInput {
            outer: &outer,
            holes: &holes,
        };
        let points: Vec<_> = outer.into_iter().chain(hole).collect();
        for params in [TriParams::ear_clip(), TriParams::constrained_delaunay()] {
            let result = triangulate_preserving_boundary(&input, &params).unwrap();
            assert_eq!(
                result,
                triangulate_preserving_boundary(&input, &params).unwrap()
            );
            assert_eq!(result.len(), 10);
            let mut area = 0.0;
            let mut edges = BTreeMap::new();
            for &triangle in &result.triangles {
                let signed = tri_area2(&points, triangle);
                assert!(signed > 0.0, "restored triangles have positive area");
                area += signed;
                for i in 0..3 {
                    let (a, b) = (triangle[i], triangle[(i + 1) % 3]);
                    *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
                }
            }
            assert_eq!(area, 6.0);
            for base in [0, 5] {
                for i in 0..5 {
                    let (a, b) = (base + i, base + (i + 1) % 5);
                    assert_eq!(
                        edges[&(a.min(b), a.max(b))],
                        1,
                        "each original boundary segment survives"
                    );
                }
            }
        }
    }

    #[test]
    fn boundary_preservation_omits_only_consecutive_coincidences() {
        let outer = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 0.0],
            [2.0, 0.0],
            [2.0, 2.0],
            [0.0, 2.0],
            [0.0, 0.0],
        ];
        let result = triangulate_preserving_boundary(
            &PolygonInput {
                outer: &outer,
                holes: &[],
            },
            &TriParams::ear_clip(),
        )
        .unwrap();
        assert_eq!(result.len(), 3);
        let used: Vec<_> = result
            .triangles
            .iter()
            .flatten()
            .map(|&i| outer[i as usize])
            .collect();
        for p in outer {
            assert!(used.contains(&p), "every distinct position is retained");
        }
        assert!(
            result.triangles.iter().all(|&t| tri_area2(&outer, t) > 0.0),
            "coincident samples create no zero-area triangles"
        );
    }

    #[test]
    fn clockwise_input_is_rejected() {
        let cw: [[f64; 2]; 4] = [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]];
        let input = PolygonInput {
            outer: &cw,
            holes: &[],
        };
        assert_eq!(
            triangulate(&input, &TriParams::default()),
            Err(TriError::WrongWinding { hole: None })
        );
    }

    #[test]
    fn self_intersecting_bowtie_is_rejected() {
        let bowtie: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 1.0], [1.0, 0.0], [0.0, 1.0]];
        let input = PolygonInput {
            outer: &bowtie,
            holes: &[],
        };
        let result = triangulate(&input, &TriParams::default());
        assert!(
            matches!(
                result,
                Err(TriError::BoundaryContact {
                    kind: BoundaryContactKind::Crossing,
                    ..
                })
            ),
            "bowtie must be rejected, got {result:?}"
        );
    }

    /// Like [`assert_triangulation`] but for inputs with holes.
    fn assert_holed_triangulation(
        outer: &[[f64; 2]],
        holes: &[&[[f64; 2]]],
        expected_area2: f64,
    ) -> Triangulation {
        let input = PolygonInput { outer, holes };
        let params = TriParams::default();
        let result = triangulate(&input, &params).expect("triangulation must succeed");
        let again = triangulate(&input, &params).expect("second run must succeed");
        assert_eq!(result, again, "triangulation must be deterministic");

        let mut points: Vec<[f64; 2]> = outer.to_vec();
        for h in holes {
            points.extend_from_slice(h);
        }
        let mut area2 = 0.0;
        for &t in &result.triangles {
            let a2 = tri_area2(&points, t);
            assert!(a2 > 0.0, "triangle {t:?} must wind counter-clockwise");
            area2 += a2;
        }
        let scale = expected_area2.abs().max(1.0);
        assert!(
            (area2 - expected_area2).abs() <= scale * 1e-12,
            "area sum {area2} must match polygon-minus-holes area {expected_area2}"
        );
        result
    }

    // A 0.2 x 0.2 square hole centered in the unit square, clockwise.
    const SQUARE_HOLE: [[f64; 2]; 4] = [[0.4, 0.4], [0.4, 0.6], [0.6, 0.6], [0.6, 0.4]];

    #[test]
    fn square_with_square_hole() {
        let result = assert_holed_triangulation(&SQUARE, &[&SQUARE_HOLE], 2.0 * (1.0 - 0.04));
        // n + 2h - 2 triangles for n total vertices and h bridged holes.
        assert_eq!(result.len(), 8 + 2 - 2);
    }

    #[test]
    fn constrained_delaunay_preserves_outer_and_hole_boundaries() {
        // Legalization may replace bridge and interior edges, but every edge
        // belonging to either input ring must survive exactly.
        let holes = [&SQUARE_HOLE[..]];
        let input = PolygonInput {
            outer: &SQUARE,
            holes: &holes,
        };
        let first = triangulate_with_stats(&input, &constrained_delaunay_params())
            .expect("holed square triangulates");
        let second = triangulate_with_stats(&input, &constrained_delaunay_params())
            .expect("repeat triangulation succeeds");
        assert_eq!(first, second);

        let mut edges: Vec<[u32; 2]> = first
            .triangulation
            .triangles
            .iter()
            .flat_map(|&[a, b, c]| {
                [
                    [a.min(b), a.max(b)],
                    [b.min(c), b.max(c)],
                    [c.min(a), c.max(a)],
                ]
            })
            .collect();
        edges.sort_unstable();
        for boundary in [
            [0, 1],
            [1, 2],
            [2, 3],
            [0, 3],
            [4, 5],
            [5, 6],
            [6, 7],
            [4, 7],
        ] {
            assert!(edges.contains(&boundary), "missing boundary {boundary:?}");
        }

        let points: Vec<[f64; 2]> = SQUARE.into_iter().chain(SQUARE_HOLE).collect();
        let area2 = first
            .triangulation
            .triangles
            .iter()
            .map(|&triangle| tri_area2(&points, triangle))
            .sum::<f64>();
        assert!((area2 - 1.92).abs() <= 1e-12);
    }

    #[test]
    fn square_with_two_holes() {
        // Two clockwise triangular holes, left and right of center.
        let left: [[f64; 2]; 3] = [[0.1, 0.1], [0.1, 0.3], [0.3, 0.2]];
        let right: [[f64; 2]; 3] = [[0.7, 0.1], [0.7, 0.3], [0.9, 0.2]];
        let hole_area2 = 2.0 * (0.5 * 0.2 * 0.2);
        assert_holed_triangulation(&SQUARE, &[&left, &right], 2.0 - 2.0 * hole_area2);
    }

    #[test]
    fn rectangle_with_four_aligned_rectangular_holes() {
        // Pins the four-cutter cap that used to exhaust ear clipping when
        // collinear samples made several equal-x hole bridges compete.
        let outer = [[0.0, 0.0], [4.0, 0.0], [4.0, 6.0], [0.0, 6.0]];
        let left = [
            [2.3750000430736695, 0.8999999761581421],
            [2.5, 0.8999999761581421],
            [2.5, 0.8250000064726907],
            [2.5, 0.30000001192092896],
            [1.6249999569263305, 0.30000001192092896],
            [1.5, 0.30000001192092896],
            [1.5, 0.3749999816063804],
            [1.5, 0.8999999761581421],
        ];
        let middle_left = [
            [2.3750000430736695, 2.0999999046325684],
            [2.5, 2.0999999046325684],
            [2.5, 2.024999942397695],
            [2.5, 1.5],
            [1.6249999569263305, 1.5],
            [1.5, 1.5],
            [1.5, 1.5749999622348734],
            [1.5, 2.0999999046325684],
        ];
        let middle_right = [
            [2.3750000430736695, 2.700000047683716],
            [1.800000031789144, 2.700000047683716],
            [1.5, 2.700000047683716],
            [1.5, 3.224999990081411],
            [1.5, 3.299999952316284],
            [1.6249999569263305, 3.299999952316284],
            [2.1999999682108564, 3.299999952316284],
            [2.5, 3.299999952316284],
            [2.5, 2.775000009918589],
            [2.5, 2.700000047683716],
        ];
        let right = [
            [1.5, 4.5],
            [2.3750000430736695, 4.5],
            [2.5, 4.5],
            [2.5, 4.425000037765127],
            [2.5, 3.9000000953674316],
            [1.6249999569263305, 3.9000000953674316],
            [1.5, 3.9000000953674316],
            [1.5, 3.975000057602305],
        ];
        let expected = ring_area2(&outer)
            + ring_area2(&left)
            + ring_area2(&middle_left)
            + ring_area2(&middle_right)
            + ring_area2(&right);
        assert_holed_triangulation(
            &outer,
            &[&left, &middle_left, &middle_right, &right],
            expected,
        );
    }

    #[test]
    fn rotated_rectangle_with_four_aligned_rectangular_holes() {
        // Pins the opposite cap from the same boolean: its rotated sampling
        // once returned correct area with a zero-width corridor between two
        // holes, so success must preserve all five boundary components.
        let outer = [[6.0, 0.0], [6.0, 4.0], [0.0, 4.0], [0.0, 0.0]];
        let first = [
            [3.299999952316284, 2.5],
            [3.299999952316284, 2.3749999965075403],
            [3.299999952316284, 1.800000031789144],
            [3.299999952316284, 1.5],
            [2.775000037858262, 1.5],
            [2.700000047683716, 1.5],
            [2.700000047683716, 1.6250000034924597],
            [2.700000047683716, 2.1999999682108564],
            [2.700000047683716, 2.5],
            [3.224999962141738, 2.5],
        ];
        let second = [
            [3.9000000953674316, 2.3749999965075403],
            [3.9000000953674316, 2.5],
            [3.975000085541978, 2.5],
            [4.5, 2.5],
            [4.5, 1.6250000034924597],
            [4.5, 1.5],
            [4.425000009825453, 1.5],
            [3.9000000953674316, 1.5],
        ];
        let third = [
            [0.30000001192092896, 1.5],
            [0.30000001192092896, 2.3749999965075403],
            [0.30000001192092896, 2.5],
            [0.3750000095460563, 2.5],
            [0.8999999761581421, 2.5],
            [0.8999999761581421, 1.6250000034924597],
            [0.8999999761581421, 1.5],
            [0.8249999785330148, 1.5],
        ];
        let fourth = [
            [1.5, 1.5],
            [1.5, 2.3749999965075403],
            [1.5, 2.5],
            [1.5749999901745464, 2.5],
            [2.0999999046325684, 2.5],
            [2.0999999046325684, 1.6250000034924597],
            [2.0999999046325684, 1.5],
            [2.024999914458022, 1.5],
        ];
        let expected = ring_area2(&outer)
            + ring_area2(&first)
            + ring_area2(&second)
            + ring_area2(&third)
            + ring_area2(&fourth);
        assert_holed_triangulation(&outer, &[&first, &second, &third, &fourth], expected);
    }

    #[test]
    fn hole_in_concave_l_profile() {
        // The et-uwtn checkpoint fixture: L-shape with a hole in its foot.
        let l: [[f64; 2]; 6] = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 0.5],
            [0.5, 0.5],
            [0.5, 1.0],
            [0.0, 1.0],
        ];
        let hole: [[f64; 2]; 4] = [[0.1, 0.1], [0.1, 0.4], [0.4, 0.4], [0.4, 0.1]];
        assert_holed_triangulation(&l, &[&hole], 2.0 * 0.75 - 2.0 * 0.09);
    }

    #[test]
    fn counter_clockwise_hole_is_rejected() {
        let ccw_hole: [[f64; 2]; 4] = [[0.4, 0.4], [0.6, 0.4], [0.6, 0.6], [0.4, 0.6]];
        let input = PolygonInput {
            outer: &SQUARE,
            holes: &[&ccw_hole],
        };
        assert_eq!(
            triangulate(&input, &TriParams::default()),
            Err(TriError::WrongWinding { hole: Some(0) })
        );
    }

    #[test]
    fn hole_outside_outer_is_rejected() {
        let outside: [[f64; 2]; 4] = [[2.0, 2.0], [2.0, 2.5], [2.5, 2.5], [2.5, 2.0]];
        let input = PolygonInput {
            outer: &SQUARE,
            holes: &[&outside],
        };
        assert_eq!(
            triangulate(&input, &TriParams::default()),
            Err(TriError::HoleOutsideOuter { hole: 0 })
        );
    }

    #[test]
    fn out_of_range_coordinates_are_rejected() {
        let huge: [[f64; 2]; 3] = [[0.0, 0.0], [1.5e100, 0.0], [0.0, 1.0]];
        let input = PolygonInput {
            outer: &huge,
            holes: &[],
        };
        assert_eq!(
            input.validate(),
            Err(TriError::CoordinateOutOfRange { hole: None })
        );
    }

    #[test]
    fn short_bridge_seed_preserves_the_canonical_cover_after_boundary_restoration() {
        let outer = [
            [0.0, 0.0],
            [20.0, 0.0],
            [40.0, 0.0],
            [40.0, 20.0],
            [40.0, 40.0],
            [0.0, 40.0],
        ];
        let mut holes = Vec::new();
        for x in 0..4 {
            for y in 0..4 {
                let center = [5.0 + 10.0 * f64::from(x), 5.0 + 10.0 * f64::from(y)];
                holes.push(
                    [
                        [-1.0, -2.0],
                        [-2.0, -1.0],
                        [-2.0, 1.0],
                        [-1.0, 2.0],
                        [1.0, 2.0],
                        [2.0, 1.0],
                        [2.0, -1.0],
                        [1.0, -2.0],
                    ]
                    .map(|p| [p[0] + center[0], p[1] + center[1]]),
                );
            }
        }
        let holes: Vec<_> = holes.iter().map(|hole| hole.as_slice()).collect();
        let input = PolygonInput {
            outer: &outer,
            holes: &holes,
        };
        let canonical = |order| {
            let mut cover = build_ear_cover(&input, order).unwrap();
            restore_boundary_samples(&input, &mut cover.triangles);
            legalize_edges(&cover.points, &mut cover.triangles);
            assert_eq!(
                delaunay::illegal_edge_count(&cover.points, &cover.triangles),
                0
            );
            cover.triangles
        };
        assert_eq!(
            canonical(BridgeOrder::ShortFirst),
            canonical(BridgeOrder::StableLabels)
        );
    }

    #[test]
    fn changing_bridge_priority_does_not_accept_crossed_input_boundaries() {
        let original = [
            [0.0, 0.0],
            [6.0, 0.0],
            [8.0, 2.0],
            [8.0, 6.0],
            [6.0, 8.0],
            [2.0, 8.0],
            [0.0, 6.0],
            [-1.0, 2.0],
        ];
        let hole = [[3.75, 3.75], [3.75, 4.25], [4.25, 4.25], [4.25, 3.75]];
        let mut random = 0x51c2_81db_145e_6aa7_u64;
        let mut checked = 0;
        for _ in 0..512 {
            let mut outer = original;
            for i in 0..outer.len() {
                random ^= random << 13;
                random ^= random >> 7;
                random ^= random << 17;
                outer.swap(i, usize::try_from(random % 8).unwrap());
            }
            let holes = [hole.as_slice()];
            let input = PolygonInput {
                outer: &outer,
                holes: &holes,
            };
            if boundary::diagnose(&input).is_none() {
                continue;
            }
            checked += 1;
            for (label, order) in [
                ("historical", BridgeOrder::StableLabels),
                ("short", BridgeOrder::ShortFirst),
            ] {
                assert!(
                    build_ear_cover(&input, order).is_err(),
                    "{label} crossed boundary accepted: {outer:?}"
                );
            }
        }
        assert!(checked > 400);
    }

    #[test]
    fn lowest_index_ear_is_clipped_first() {
        // Regular convex hexagon: every vertex is a valid ear, so the
        // tie-break rule fully determines emission order. The first clipped
        // ear must be vertex 0, emitting triangle (5, 0, 1).
        let hex: [[f64; 2]; 6] = [
            [2.0, 0.0],
            [1.0, 2.0],
            [-1.0, 2.0],
            [-2.0, 0.0],
            [-1.0, -2.0],
            [1.0, -2.0],
        ];
        let input = PolygonInput {
            outer: &hex,
            holes: &[],
        };
        let result = triangulate(&input, &TriParams::default()).expect("hexagon triangulates");
        assert_eq!(result.triangles[0], [5, 0, 1]);
        // After clipping 0, the lowest live valid ear is 1, and so on.
        assert_eq!(result.triangles[1], [5, 1, 2]);
    }
}
