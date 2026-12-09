// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Explicit eager edit scopes and deterministic change summaries.
//!
//! This module owns edit-session hosting, bookkeeping, cache invalidation, and
//! shared mutation plumbing. Public kernel mutation entry points live in
//! [`crate::op`].

use alloc::vec::Vec;
use core::fmt;

use invalidation::{Channel, InvalidationSet};

use crate::{CornerId, FaceId, HalfEdgeId, Id, Mesh, VertexId, attr};

const DIRTY_FACES_CHANNEL: Channel = Channel::new(0);
const DIRTY_VERTICES_CHANNEL: Channel = Channel::new(1);
const DIRTY_CORNERS_CHANNEL: Channel = Channel::new(2);

#[derive(Copy, Clone, Debug)]
pub(crate) struct OutgoingAdj {
    from: VertexId,
    to: VertexId,
    half_edge: HalfEdgeId,
    face: FaceId,
}

impl OutgoingAdj {
    /// Filler for unused bucket capacity; never read as an entry.
    const PLACEHOLDER: Self = Self {
        from: VertexId::INVALID,
        to: VertexId::INVALID,
        half_edge: HalfEdgeId::INVALID,
        face: FaceId::OUTSIDE,
    };
}

#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
struct BoundaryAdj {
    incoming: Option<HalfEdgeId>,
    outgoing: Option<HalfEdgeId>,
}

pub(crate) enum FaceEdgeUse {
    Boundary(HalfEdgeId),
    Occupied,
    Vacant,
}

mod attrs;
pub(crate) use attrs::AttributeWrite;
mod bookkeeping;
mod outgoing;
pub(crate) use outgoing::OutgoingBuckets;
pub(crate) mod propagation;

/// Vertex-position propagation behavior for topology edits.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub enum PositionPropagation {
    /// Compute the new position as the endpoint midpoint.
    Midpoint,
    ///
    /// Edit kernels supply the weights/inputs for this strategy.
    WeightedMidpoint,
}

/// Corner-UV propagation behavior for topology edits.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub enum UvPropagation {
    /// Compute UVs as midpoint/interpolation from source corners.
    Midpoint,
    /// Copy UVs from one source side chosen by the edit primitive.
    CopyFromSide,
}

/// Corner normal-override propagation for topology edits.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub enum NormalOverridePropagation {
    /// Clear authored override so derived normals recompute.
    Clear,
    /// Copy override from one source side chosen by the edit primitive.
    CopyFromSide,
    /// Average source overrides when available.
    ///
    /// Edit kernels define source sampling and weighting details.
    Average,
}

/// Face-domain attribute propagation for topology edits.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub enum FaceAttrPropagation {
    /// Copy source face attributes.
    Copy,
    /// Copy attributes and allow the edit primitive to append metadata/tag.
    ///
    /// Edit kernels supply tag payload details.
    CopyAndTag,
}

/// Edge-domain attribute propagation for topology edits.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub enum EdgeAttrPropagation {
    /// Inherit source edge attributes.
    Inherit,
    /// Clear authored edge attributes on new topology.
    Clear,
    /// Apply subdivision-style decay to edge sharpness on split.
    ///
    /// Current behavior decays by `1.0` and clamps at `0.0`.
    DecayOnSplit,
}

/// Edge-sharpness propagation for the new diagonal inserted by `split_face`.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub enum SplitFaceDiagonalEdgePropagation {
    /// Preserve v0.1 behavior by deriving split-face behavior from
    /// [`PropagatePolicy::edge_attr`].
    ///
    /// With this fallback, [`EdgeAttrPropagation::Inherit`] and
    /// [`EdgeAttrPropagation::Clear`] both produce a smooth diagonal, while
    /// [`EdgeAttrPropagation::DecayOnSplit`] decays the maximum adjacent source
    /// sharpness by `1.0`.
    FromEdgePolicy,
    /// Force the inserted diagonal to be smooth (`0.0` sharpness).
    Smooth,
    /// Copy the maximum authored sharpness from the two split source edges.
    Inherit,
    /// Apply subdivision-style decay to the maximum source sharpness.
    DecayOnSplit,
}

/// Policy controlling attribute/value propagation across topology edits.
///
/// This is designed for edit primitives such as split/collapse/flip operations.
/// v0.1 defines the framework and defaults; individual edit kernels consume the
/// policy as they are implemented.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub struct PropagatePolicy {
    /// Position propagation mode.
    pub position: PositionPropagation,
    /// Corner UV propagation mode.
    pub uv: UvPropagation,
    /// Corner normal-override propagation mode.
    pub normal_override: NormalOverridePropagation,
    /// Face-domain propagation mode.
    pub face_attr: FaceAttrPropagation,
    /// Edge-domain propagation mode.
    pub edge_attr: EdgeAttrPropagation,
    /// Split-face-specific edge propagation for the inserted diagonal.
    pub split_face_diagonal_edge_attr: SplitFaceDiagonalEdgePropagation,
}

impl Default for PropagatePolicy {
    fn default() -> Self {
        Self {
            position: PositionPropagation::Midpoint,
            uv: UvPropagation::Midpoint,
            normal_override: NormalOverridePropagation::Clear,
            face_attr: FaceAttrPropagation::Copy,
            edge_attr: EdgeAttrPropagation::Inherit,
            split_face_diagonal_edge_attr: SplitFaceDiagonalEdgePropagation::FromEdgePolicy,
        }
    }
}

/// Conservative dirty summary for incremental systems.
///
/// This wraps [`invalidation`] primitives while exposing typed Exedra
/// domains. The primary consumption path is deterministic drain operations.
///
/// Most callers consume this via [`ChangeSet::dirty`] after
/// [`EditSession::finish`](crate::EditSession::finish).
#[derive(Clone, Debug, Default)]
pub struct DirtySet {
    inner: InvalidationSet<Id>,
}

impl DirtySet {
    /// Creates an empty dirty set.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns true when no dirty items exist in any channel.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    /// Returns a mutation generation counter from the underlying dirty set.
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.inner.generation()
    }

    /// Returns `true` when the face channel has dirty IDs.
    #[must_use]
    pub fn has_dirty_faces(&self) -> bool {
        self.inner.has_invalidated(DIRTY_FACES_CHANNEL)
    }

    /// Returns `true` when the vertex channel has dirty IDs.
    #[must_use]
    pub fn has_dirty_vertices(&self) -> bool {
        self.inner.has_invalidated(DIRTY_VERTICES_CHANNEL)
    }

    /// Returns `true` when the corner channel has dirty IDs.
    #[must_use]
    pub fn has_dirty_corners(&self) -> bool {
        self.inner.has_invalidated(DIRTY_CORNERS_CHANNEL)
    }

    /// Marks a face as dirty.
    pub fn mark_face(&mut self, face: FaceId) {
        self.inner.mark(face.as_id(), DIRTY_FACES_CHANNEL);
    }

    /// Marks a vertex as dirty.
    pub fn mark_vertex(&mut self, vertex: VertexId) {
        self.inner.mark(vertex.as_id(), DIRTY_VERTICES_CHANNEL);
    }

    /// Marks a corner as dirty.
    pub fn mark_corner(&mut self, corner: CornerId) {
        self.inner.mark(corner.as_id(), DIRTY_CORNERS_CHANNEL);
    }

    /// Drains dirty faces in deterministic ID order into `out`.
    pub fn drain_faces_into(&mut self, out: &mut Vec<FaceId>) {
        drain_sorted_into(&mut self.inner, DIRTY_FACES_CHANNEL, out);
    }

    /// Drains dirty vertices in deterministic ID order into `out`.
    pub fn drain_vertices_into(&mut self, out: &mut Vec<VertexId>) {
        drain_sorted_into(&mut self.inner, DIRTY_VERTICES_CHANNEL, out);
    }

    /// Drains dirty corners in deterministic ID order into `out`.
    pub fn drain_corners_into(&mut self, out: &mut Vec<CornerId>) {
        drain_sorted_into(&mut self.inner, DIRTY_CORNERS_CHANNEL, out);
    }
}

/// Deterministic summary of mesh changes produced by a recorded edit scope.
#[derive(Clone, Debug, Default)]
pub struct ChangeSet {
    /// Conservative invalidation summary.
    pub dirty: DirtySet,
    /// Created vertices in deterministic ID order.
    pub created_vertices: Vec<VertexId>,
    /// Created half-edges in deterministic ID order.
    pub created_half_edges: Vec<HalfEdgeId>,
    /// Created faces in deterministic ID order.
    pub created_faces: Vec<FaceId>,
    /// Deleted vertices in deterministic ID order.
    pub deleted_vertices: Vec<VertexId>,
    /// Deleted half-edges in deterministic ID order.
    pub deleted_half_edges: Vec<HalfEdgeId>,
    /// Deleted faces in deterministic ID order.
    pub deleted_faces: Vec<FaceId>,
    /// Values of caller-defined layers that edits cleared instead of carrying
    /// onto created or rebuilt elements: layers whose rule is
    /// [`Propagation::Unspecified`](crate::attributes::Propagation::Unspecified)
    /// (declare one with
    /// [`Mesh::set_layer_propagation`](crate::Mesh::set_layer_propagation)),
    /// and fused elements whose sources disagreed, such as two faces merged
    /// by [`op::dissolve_edges`](crate::op::dissolve_edges).
    pub unpropagated_attribute_values: u64,
    /// Values of caller-defined layers on deleted slots. Deletion always
    /// clears, so recycled slots never inherit stale values.
    ///
    /// This is a gross count: it includes values a kernel carried onto a
    /// replacement element before deleting their slot, such as the corners
    /// [`op::dissolve_edges`](crate::op::dissolve_edges) restores onto the
    /// merged face. It is not a loss measure;
    /// [`Self::unpropagated_attribute_values`] counts what an edit failed to
    /// carry.
    pub cleared_attribute_values: u64,
}

/// Sink for optional edit-scope change recording.
///
/// [`EditSession`] always mutates the mesh eagerly. A sink controls whether the
/// session also records created/deleted IDs and dirty channels while edits are
/// applied. [`ChangeSetBuilder`] is the standard sink for callers that need an
/// Exedra [`ChangeSet`]; [`DiscardChanges`] is the default no-op sink used by
/// [`Mesh::edit`].
pub trait ChangeSink {
    /// Final output returned by [`EditSession::finish`].
    type Output;

    /// Records one dirty face.
    fn mark_face_dirty(&mut self, _face: FaceId) {}

    /// Records one dirty vertex.
    fn mark_vertex_dirty(&mut self, _vertex: VertexId) {}

    /// Records one dirty corner.
    fn mark_corner_dirty(&mut self, _corner: CornerId) {}

    /// Records one created vertex.
    fn record_created_vertex(&mut self, _vertex: VertexId) {}

    /// Records one created half-edge.
    fn record_created_half_edge(&mut self, _half_edge: HalfEdgeId) {}

    /// Records one created face.
    fn record_created_face(&mut self, _face: FaceId) {}

    /// Records one deleted vertex.
    fn record_deleted_vertex(&mut self, _vertex: VertexId) {}

    /// Records one deleted half-edge.
    fn record_deleted_half_edge(&mut self, _half_edge: HalfEdgeId) {}

    /// Records one deleted face.
    fn record_deleted_face(&mut self, _face: FaceId) {}

    /// Records caller-defined layer values an edit could not carry.
    fn record_unpropagated_attribute_values(&mut self, _count: u64) {}

    /// Records caller-defined layer values cleared with deleted elements.
    fn record_cleared_attribute_values(&mut self, _count: u64) {}

    /// Finalizes the sink and returns its output.
    fn finish(self) -> Self::Output;
}

/// Default no-op change sink used by [`Mesh::edit`].
#[derive(Copy, Clone, Debug, Default)]
pub struct DiscardChanges;

impl ChangeSink for DiscardChanges {
    type Output = ();

    fn finish(self) -> Self::Output {}
}

/// Builder sink that records a deterministic [`ChangeSet`].
#[derive(Clone, Debug, Default)]
pub struct ChangeSetBuilder {
    dirty: DirtySet,
    created_vertices: Vec<VertexId>,
    created_half_edges: Vec<HalfEdgeId>,
    created_faces: Vec<FaceId>,
    deleted_vertices: Vec<VertexId>,
    deleted_half_edges: Vec<HalfEdgeId>,
    deleted_faces: Vec<FaceId>,
    unpropagated_attribute_values: u64,
    cleared_attribute_values: u64,
}

impl ChangeSetBuilder {
    /// Creates an empty change-set builder.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
}

impl ChangeSink for ChangeSetBuilder {
    type Output = ChangeSet;

    fn mark_face_dirty(&mut self, face: FaceId) {
        self.dirty.mark_face(face);
    }

    fn mark_vertex_dirty(&mut self, vertex: VertexId) {
        self.dirty.mark_vertex(vertex);
    }

    fn mark_corner_dirty(&mut self, corner: CornerId) {
        self.dirty.mark_corner(corner);
    }

    fn record_created_vertex(&mut self, vertex: VertexId) {
        self.created_vertices.push(vertex);
    }

    fn record_created_half_edge(&mut self, half_edge: HalfEdgeId) {
        self.created_half_edges.push(half_edge);
    }

    fn record_created_face(&mut self, face: FaceId) {
        self.created_faces.push(face);
    }

    fn record_deleted_vertex(&mut self, vertex: VertexId) {
        self.deleted_vertices.push(vertex);
        self.dirty.mark_vertex(vertex);
    }

    fn record_deleted_half_edge(&mut self, half_edge: HalfEdgeId) {
        self.deleted_half_edges.push(half_edge);
        self.dirty.mark_corner(half_edge);
    }

    fn record_deleted_face(&mut self, face: FaceId) {
        self.deleted_faces.push(face);
        self.dirty.mark_face(face);
    }

    fn record_unpropagated_attribute_values(&mut self, count: u64) {
        self.unpropagated_attribute_values =
            self.unpropagated_attribute_values.saturating_add(count);
    }

    fn record_cleared_attribute_values(&mut self, count: u64) {
        self.cleared_attribute_values = self.cleared_attribute_values.saturating_add(count);
    }

    fn finish(mut self) -> Self::Output {
        sort_dedup(&mut self.created_vertices);
        sort_dedup(&mut self.created_half_edges);
        sort_dedup(&mut self.created_faces);
        sort_dedup(&mut self.deleted_vertices);
        sort_dedup(&mut self.deleted_half_edges);
        sort_dedup(&mut self.deleted_faces);

        ChangeSet {
            dirty: self.dirty,
            created_vertices: self.created_vertices,
            created_half_edges: self.created_half_edges,
            created_faces: self.created_faces,
            deleted_vertices: self.deleted_vertices,
            deleted_half_edges: self.deleted_half_edges,
            deleted_faces: self.deleted_faces,
            unpropagated_attribute_values: self.unpropagated_attribute_values,
            cleared_attribute_values: self.cleared_attribute_values,
        }
    }
}

/// Face-deletion behavior for isolated vertices.
///
/// Passed to [`crate::op::delete_faces`] and [`crate::op::delete_edges`].
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub enum DeletePolicy {
    /// Remove isolated vertices after face deletion.
    #[default]
    CleanupIsolated,
    /// Keep isolated vertices with `out = HalfEdgeId::INVALID`.
    KeepIsolated,
}

/// Structured face-deletion error from [`crate::op::delete_faces`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum DeleteFacesError {
    /// Input face list must be sorted and deduplicated.
    NonCanonicalFaceSet,
    /// `FaceId::OUTSIDE` is not a deletable interior face.
    OutsideFaceNotAllowed,
    /// Face ID is stale/dead.
    FaceNotLive {
        /// Stale face index.
        face: u32,
    },
    /// Post-delete boundary continuation would be ambiguous at a vertex.
    BoundaryContinuationAmbiguous {
        /// Vertex where boundary fan continuity fails.
        vertex: u32,
        /// Number of outgoing boundary candidates after deletion.
        outgoing: usize,
        /// Number of incoming boundary edges after deletion.
        incoming: usize,
    },
}

impl fmt::Display for DeleteFacesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonCanonicalFaceSet => f.write_str("face set must be sorted and deduplicated"),
            Self::OutsideFaceNotAllowed => f.write_str("FaceId::OUTSIDE cannot be deleted"),
            Self::FaceNotLive { face } => write!(f, "face is not live: {face}"),
            Self::BoundaryContinuationAmbiguous {
                vertex,
                outgoing,
                incoming,
            } => write!(
                f,
                "boundary continuation ambiguous at vertex {vertex}: outgoing={outgoing}, incoming={incoming}"
            ),
        }
    }
}

impl core::error::Error for DeleteFacesError {}

/// Structured edge-deletion error from [`crate::op::delete_edges`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum DeleteEdgesError {
    /// Input edge list must be sorted, deduplicated, and canonicalized.
    NonCanonicalEdgeSet,
    /// Half-edge ID is stale/dead or has no live twin.
    HalfEdgeNotLive {
        /// Stale half-edge index.
        half_edge: u32,
    },
    /// Edge does not bound any interior face.
    EdgeHasNoInteriorFace {
        /// Half-edge index.
        half_edge: u32,
    },
    /// Incident-face deletion failed.
    FaceDeleteFailed(DeleteFacesError),
}

impl fmt::Display for DeleteEdgesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonCanonicalEdgeSet => f.write_str(
                "edge set must be sorted, deduplicated, and use canonical undirected edge IDs",
            ),
            Self::HalfEdgeNotLive { half_edge } => {
                write!(f, "half-edge is not live or has no live twin: {half_edge}")
            }
            Self::EdgeHasNoInteriorFace { half_edge } => {
                write!(f, "edge has no interior incident face: {half_edge}")
            }
            Self::FaceDeleteFailed(err) => write!(f, "failed to delete incident faces: {err}"),
        }
    }
}

impl core::error::Error for DeleteEdgesError {}

/// Structured vertex-deletion error from [`crate::op::delete_vertices`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum DeleteVerticesError {
    /// Input vertex list must be sorted and deduplicated.
    NonCanonicalVertexSet,
    /// Vertex ID is stale/dead.
    VertexNotLive {
        /// Stale vertex index.
        vertex: u32,
    },
    /// Vertex still has incident topology.
    VertexNotIsolated {
        /// Vertex index.
        vertex: u32,
    },
}

impl fmt::Display for DeleteVerticesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonCanonicalVertexSet => {
                f.write_str("vertex set must be sorted and deduplicated")
            }
            Self::VertexNotLive { vertex } => write!(f, "vertex is not live: {vertex}"),
            Self::VertexNotIsolated { vertex } => {
                write!(f, "vertex is not isolated: {vertex}")
            }
        }
    }
}

impl core::error::Error for DeleteVerticesError {}

/// Structured edge-dissolve error from [`crate::op::dissolve_edges`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum DissolveEdgesError {
    /// Input edge list must be sorted, deduplicated, and canonicalized.
    NonCanonicalEdgeSet,
    /// Half-edge ID is stale/dead or has no live twin.
    HalfEdgeNotLive {
        /// Stale half-edge index.
        half_edge: u32,
    },
    /// Boundary edges cannot be dissolved into a merged face.
    BoundaryEdgeNotDissolvable {
        /// Half-edge index.
        half_edge: u32,
    },
    /// Multiple selected edges touch the same source face.
    OverlappingEdgeSet,
    /// The merged perimeter would be too short to form a face.
    MergedLoopTooShort {
        /// Half-edge index.
        half_edge: u32,
    },
    /// The merged perimeter repeats a vertex and cannot form one simple face.
    MergedLoopRepeatedVertex {
        /// Half-edge index.
        half_edge: u32,
        /// Repeated vertex index.
        vertex: u32,
    },
    /// Source-face deletion failed.
    FaceDeleteFailed(DeleteFacesError),
    /// Recreating the merged face failed.
    FaceCreateFailed(AddFaceError),
}

impl fmt::Display for DissolveEdgesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonCanonicalEdgeSet => f.write_str(
                "edge set must be sorted, deduplicated, and use canonical undirected edge IDs",
            ),
            Self::HalfEdgeNotLive { half_edge } => {
                write!(f, "half-edge is not live or has no live twin: {half_edge}")
            }
            Self::BoundaryEdgeNotDissolvable { half_edge } => {
                write!(f, "boundary edge cannot be dissolved: {half_edge}")
            }
            Self::OverlappingEdgeSet => {
                f.write_str("dissolve edge set must not contain edges that share a source face")
            }
            Self::MergedLoopTooShort { half_edge } => {
                write!(
                    f,
                    "dissolving edge would not leave a valid face loop: {half_edge}"
                )
            }
            Self::MergedLoopRepeatedVertex { half_edge, vertex } => write!(
                f,
                "dissolving edge {half_edge} would create a repeated-vertex face loop at vertex {vertex}"
            ),
            Self::FaceDeleteFailed(err) => write!(f, "failed to delete source faces: {err}"),
            Self::FaceCreateFailed(err) => write!(f, "failed to create merged face: {err}"),
        }
    }
}

impl core::error::Error for DissolveEdgesError {}

/// Structured vertex-dissolve error from [`crate::op::dissolve_vertices`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum DissolveVerticesError {
    /// Vertex set must be sorted and deduplicated.
    NonCanonicalVertexSet,
    /// Vertex ID is stale or not live.
    VertexNotLive {
        /// Stale vertex index.
        vertex: u32,
    },
    /// Boundary vertices are not supported in v0.1 dissolve.
    BoundaryVertexNotDissolvable {
        /// Boundary vertex index.
        vertex: u32,
    },
    /// Only interior valence-2 vertices are supported in v0.1 dissolve.
    UnsupportedVertexDegree {
        /// Vertex index.
        vertex: u32,
        /// Incident half-edge count observed during preflight.
        degree: usize,
    },
    /// Vertex star topology is not supported for dissolve.
    UnsupportedVertexTopology {
        /// Vertex index.
        vertex: u32,
    },
    /// One affected face would become too small after removing the vertex.
    IncidentFaceTooSmall {
        /// Vertex index.
        vertex: u32,
        /// Face index.
        face: u32,
        /// Face degree before dissolve.
        degree: usize,
    },
    /// Selected vertices must not touch the same source face.
    OverlappingVertexSet,
    /// Deleting the source faces failed.
    FaceDeleteFailed(DeleteFacesError),
    /// Deleting the dissolved vertices failed.
    VertexDeleteFailed(DeleteVerticesError),
    /// Rebuilding one shortened face failed.
    FaceCreateFailed(AddFaceError),
}

impl fmt::Display for DissolveVerticesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonCanonicalVertexSet => {
                f.write_str("vertex set must be sorted and deduplicated")
            }
            Self::VertexNotLive { vertex } => write!(f, "vertex is not live: {vertex}"),
            Self::BoundaryVertexNotDissolvable { vertex } => {
                write!(f, "boundary vertex cannot be dissolved: {vertex}")
            }
            Self::UnsupportedVertexDegree { vertex, degree } => write!(
                f,
                "vertex dissolve requires an interior valence-2 vertex: {vertex} has degree {degree}"
            ),
            Self::UnsupportedVertexTopology { vertex } => {
                write!(
                    f,
                    "vertex dissolve does not support this vertex star: {vertex}"
                )
            }
            Self::IncidentFaceTooSmall {
                vertex,
                face,
                degree,
            } => write!(
                f,
                "dissolving vertex {vertex} would shrink face {face} below a valid polygon (degree {degree})"
            ),
            Self::OverlappingVertexSet => f.write_str(
                "dissolve vertex set must not contain vertices that share a source face",
            ),
            Self::FaceDeleteFailed(err) => write!(f, "failed to delete source faces: {err}"),
            Self::VertexDeleteFailed(err) => {
                write!(f, "failed to delete dissolved vertices: {err}")
            }
            Self::FaceCreateFailed(err) => write!(f, "failed to recreate dissolved face: {err}"),
        }
    }
}

impl core::error::Error for DissolveVerticesError {}

/// Structured edge-split error from [`crate::op::split_edge`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum SplitEdgeError {
    /// Half-edge must be live and have a live twin.
    HalfEdgeNotLive {
        /// Stale or invalid half-edge index.
        half_edge: u32,
    },
}

impl fmt::Display for SplitEdgeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::HalfEdgeNotLive { half_edge } => {
                write!(f, "half-edge is not live or has no live twin: {half_edge}")
            }
        }
    }
}

impl core::error::Error for SplitEdgeError {}

/// Structured face-split error from [`crate::op::split_face`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum SplitFaceError {
    /// Corner ID is stale or not live.
    CornerNotLive {
        /// Stale corner index.
        corner: u32,
    },
    /// Corners must belong to the same interior face.
    CornersNotOnSameFace,
    /// `FaceId::OUTSIDE` cannot be split.
    OutsideFaceNotAllowed,
    /// Corners must be distinct.
    IdenticalCorners,
    /// Adjacent corners cannot form a diagonal.
    AdjacentCorners,
}

impl fmt::Display for SplitFaceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CornerNotLive { corner } => write!(f, "corner is not live: {corner}"),
            Self::CornersNotOnSameFace => f.write_str("corners must belong to the same face"),
            Self::OutsideFaceNotAllowed => f.write_str("FaceId::OUTSIDE cannot be split"),
            Self::IdenticalCorners => f.write_str("corners must be distinct"),
            Self::AdjacentCorners => f.write_str("adjacent corners cannot form a diagonal"),
        }
    }
}

impl core::error::Error for SplitFaceError {}

/// Structured face-creation error from [`crate::op::add_face`].
///
/// This enum is non-exhaustive so topology validation can gain more precise
/// refusal reasons without forcing downstream source breaks. Callers should
/// retain a wildcard arm when matching it.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[non_exhaustive]
pub enum AddFaceError {
    /// Face loop must have at least three vertices.
    LoopTooShort,
    /// Vertex ID is stale or not live.
    VertexNotLive {
        /// Stale vertex index.
        vertex: u32,
    },
    /// Consecutive loop vertices must differ.
    ZeroLengthEdge {
        /// Source vertex index.
        from: u32,
        /// Destination vertex index.
        to: u32,
    },
    /// Loop vertices must be unique.
    RepeatedVertex {
        /// Repeated vertex index.
        vertex: u32,
    },
    /// Adding the face would make an undirected edge non-manifold.
    NonManifoldEdge {
        /// Smaller endpoint index.
        a: u32,
        /// Larger endpoint index.
        b: u32,
    },
    /// Adding the face would give one vertex multiple boundary fans.
    NonManifoldVertex {
        /// Vertex where OUTSIDE boundary continuation would become ambiguous.
        vertex: u32,
    },
}

impl fmt::Display for AddFaceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::LoopTooShort => f.write_str("face loop must contain at least 3 vertices"),
            Self::VertexNotLive { vertex } => write!(f, "vertex is not live: {vertex}"),
            Self::ZeroLengthEdge { from, to } => {
                write!(f, "zero-length edge in face loop: {from}->{to}")
            }
            Self::RepeatedVertex { vertex } => {
                write!(f, "repeated vertex in face loop: {vertex}")
            }
            Self::NonManifoldEdge { a, b } => {
                write!(f, "adding face would create non-manifold edge: ({a}, {b})")
            }
            Self::NonManifoldVertex { vertex } => {
                write!(f, "adding face would create non-manifold vertex: {vertex}")
            }
        }
    }
}

impl core::error::Error for AddFaceError {}

/// Single-writer eager edit scope over a mesh.
///
/// [`EditSession`] owns eager mutation access, optional change recording, cache
/// invalidation, and internal topology helper plumbing.
///
/// For the public kernel operation catalog, use [`crate::op`] and apply
/// mutation functions through an active session. `EditSession` is not a second
/// public mutation catalog.
///
/// Mutations are applied eagerly to the underlying mesh. Dropping a session
/// does not roll back mesh changes; it only discards any accumulated sink
/// state.
///
/// Acquire via [`Mesh::edit`] or [`Mesh::edit_with`], apply mutating operations,
/// then close the scope with [`EditSession::finish`].
#[derive(Debug)]
pub struct EditSession<'a, S: ChangeSink = DiscardChanges> {
    mesh: &'a mut Mesh,
    outgoing_index: OutgoingBuckets,
    boundary_index: Vec<BoundaryAdj>,
    outgoing_index_valid: bool,
    sink: S,
}

impl Mesh {
    /// Begins a new eager edit scope without change recording.
    ///
    /// Mutations performed through the session update the mesh immediately.
    /// Call [`EditSession::finish`] to finalize the scope and bump
    /// [`Mesh::revision`].
    pub fn edit(&mut self) -> EditSession<'_> {
        EditSession {
            mesh: self,
            outgoing_index: OutgoingBuckets::default(),
            boundary_index: Vec::new(),
            outgoing_index_valid: false,
            sink: DiscardChanges,
        }
    }

    /// Begins a new eager edit scope with explicit change recording.
    ///
    /// Use [`ChangeSetBuilder`] when you need a deterministic Exedra
    /// [`ChangeSet`] at the end of the scope.
    pub fn edit_with<S: ChangeSink>(&mut self, sink: S) -> EditSession<'_, S> {
        EditSession {
            mesh: self,
            outgoing_index: OutgoingBuckets::default(),
            boundary_index: Vec::new(),
            outgoing_index_valid: false,
            sink,
        }
    }
}

impl<S: ChangeSink> EditSession<'_, S> {
    pub(crate) fn ensure_outgoing_index(&mut self) -> &OutgoingBuckets {
        if !self.outgoing_index_valid {
            self.outgoing_index = build_outgoing_index(self.mesh);
            self.boundary_index = build_boundary_index(self.mesh, &self.outgoing_index);
            self.outgoing_index_valid = true;
        }
        &self.outgoing_index
    }

    pub(crate) fn invalidate_outgoing_index(&mut self) {
        self.outgoing_index_valid = false;
    }

    /// Updates the index in place after an edit that re-aimed or re-faced
    /// interior half-edges, instead of rebuilding it on the next query.
    ///
    /// `moved` lists each re-aimed half-edge with the vertex it left before
    /// the edit; `changed` lists every half-edge whose ends or face changed,
    /// the moved ones included. None may border `OUTSIDE`, so the boundary
    /// index stands. An index not yet built stays unbuilt.
    pub(crate) fn reindex_interior_half_edges(
        &mut self,
        moved: &[(HalfEdgeId, VertexId)],
        changed: &[HalfEdgeId],
    ) {
        if !self.outgoing_index_valid {
            return;
        }
        self.outgoing_index
            .ensure_slots(self.mesh.vertices.slot_count());
        for &(half_edge, from) in moved {
            let slot = from.index() as usize;
            if let Ok(position) = self
                .outgoing_index
                .get(slot)
                .binary_search_by_key(&half_edge, |candidate| candidate.half_edge)
            {
                let _ = self.outgoing_index.remove(slot, position);
            }
        }
        for &half_edge in changed {
            let face = self
                .mesh
                .half_edges
                .get(half_edge.as_id())
                .expect("reindexed half-edges are live")
                .face;
            debug_assert_ne!(face, FaceId::OUTSIDE, "reindexed half-edges are interior");
            let (from, to) = half_edge_vertices(self.mesh, half_edge)
                .expect("reindexed half-edges are connected");
            let entry = OutgoingAdj {
                from,
                to,
                half_edge,
                face,
            };
            let slot = from.index() as usize;
            match self
                .outgoing_index
                .get(slot)
                .binary_search_by_key(&half_edge, |candidate| candidate.half_edge)
            {
                Ok(position) => self.outgoing_index.get_mut(slot)[position] = entry,
                Err(position) => self.outgoing_index.insert(slot, position, entry),
            }
        }
    }

    /// Patches `changed` into the index when one has been built; an index not
    /// yet built stays unbuilt.
    pub(crate) fn refresh_built_outgoing_index(&mut self, changed: &[HalfEdgeId]) {
        if self.outgoing_index_valid {
            self.refresh_outgoing_index(changed);
        }
    }

    /// Refreshes a small set of topology records without rebuilding the full
    /// outgoing index.
    ///
    /// The index must be valid when the mutation starts; `add_face` and
    /// `delete_faces` preflight through it. `changed` lists every half-edge
    /// that was created or whose destination or face changed; none may have
    /// changed origin. Reused boundary records acquire an interior face, new
    /// edge pairs acquire fresh entries, and re-aimed records are replaced in
    /// their origin's bucket. Updating those records in place avoids sorting
    /// every half-edge again for every triangle in a batch.
    pub(crate) fn refresh_outgoing_index(&mut self, changed: &[HalfEdgeId]) {
        debug_assert!(
            self.outgoing_index_valid,
            "callers must preflight through the outgoing index before refreshing it"
        );
        self.outgoing_index
            .ensure_slots(self.mesh.vertices.slot_count());
        self.boundary_index
            .resize(self.mesh.vertices.slot_count(), BoundaryAdj::default());

        // Remove every old boundary contribution before adding replacements.
        // Around a closing face, one changed edge can replace another at the
        // same destination, and their half-edge ID order is unrelated to that
        // dependency.
        for &half_edge in changed {
            let replacement = self
                .mesh
                .half_edges
                .get(half_edge.as_id())
                .and_then(|edge| {
                    half_edge_vertices(self.mesh, half_edge).map(|(from, to)| OutgoingAdj {
                        from,
                        to,
                        half_edge,
                        face: edge.face,
                    })
                })
                .expect("index refresh receives live half-edges");
            let slot = replacement.from.index() as usize;
            match self
                .outgoing_index
                .get(slot)
                .binary_search_by_key(&half_edge, |candidate| candidate.half_edge)
            {
                Ok(position) => {
                    // Existing records keep their ordered key: a reused
                    // boundary edge gains a face, a split edge re-aims.
                    let previous = self.outgoing_index.get(slot)[position];
                    if previous.face == FaceId::OUTSIDE {
                        let incoming_slot = previous.to.index() as usize;
                        let outgoing_slot = previous.from.index() as usize;
                        debug_assert_eq!(
                            self.boundary_index[incoming_slot].incoming,
                            Some(previous.half_edge),
                            "incoming-boundary cache must name the reused edge"
                        );
                        debug_assert_eq!(
                            self.boundary_index[outgoing_slot].outgoing,
                            Some(previous.half_edge),
                            "outgoing-boundary cache must name the reused edge"
                        );
                        self.boundary_index[incoming_slot].incoming = None;
                        self.boundary_index[outgoing_slot].outgoing = None;
                    }
                    self.outgoing_index.get_mut(slot)[position] = replacement;
                }
                Err(position) => {
                    // Newly allocated half-edges have no existing entry. The
                    // insertion point retains deterministic half-edge order
                    // while moving only this vertex's incident edges.
                    self.outgoing_index.insert(slot, position, replacement);
                }
            }
        }

        for &half_edge in changed {
            let edge = self
                .mesh
                .half_edges
                .get(half_edge.as_id())
                .expect("index refresh receives live half-edges");
            if edge.face == FaceId::OUTSIDE {
                let (from, to) = half_edge_vertices(self.mesh, half_edge)
                    .expect("index refresh receives connected half-edges");
                let incoming_slot = to.index() as usize;
                let outgoing_slot = from.index() as usize;
                debug_assert!(
                    self.boundary_index[incoming_slot].incoming.is_none(),
                    "valid topology has at most one incoming boundary edge per vertex"
                );
                debug_assert!(
                    self.boundary_index[outgoing_slot].outgoing.is_none(),
                    "valid topology has at most one outgoing boundary edge per vertex"
                );
                self.boundary_index[incoming_slot].incoming = Some(half_edge);
                self.boundary_index[outgoing_slot].outgoing = Some(half_edge);
            }
        }
    }

    /// Removes about-to-be-deleted half-edges from the index in place.
    ///
    /// Call while every listed half-edge and its twin are still live, so each
    /// entry's endpoints can be resolved. Deleted OUTSIDE half-edges also
    /// leave the boundary caches at both endpoints. Pair with
    /// [`Self::refresh_outgoing_index`] for the half-edges created afterwards;
    /// together they keep a face deletion proportional to the deleted faces
    /// and the valence of their vertices, whose ordered entry lists shift on
    /// each removal, instead of rebuilding the whole-mesh index.
    pub(crate) fn unindex_half_edges(&mut self, half_edges: &[HalfEdgeId]) {
        let _ = self.ensure_outgoing_index();
        for &half_edge in half_edges {
            let (from, to) = half_edge_vertices(self.mesh, half_edge)
                .expect("unindexed half-edges are live and connected");
            let slot = from.index() as usize;
            let Ok(position) = self
                .outgoing_index
                .get(slot)
                .binary_search_by_key(&half_edge, |candidate| candidate.half_edge)
            else {
                debug_assert!(false, "live half-edges are indexed");
                continue;
            };
            let entry = self.outgoing_index.remove(slot, position);
            if entry.face == FaceId::OUTSIDE {
                let incoming = &mut self.boundary_index[to.index() as usize].incoming;
                debug_assert_eq!(
                    *incoming,
                    Some(half_edge),
                    "incoming-boundary cache must name the deleted edge"
                );
                *incoming = None;
                let outgoing = &mut self.boundary_index[from.index() as usize].outgoing;
                debug_assert_eq!(
                    *outgoing,
                    Some(half_edge),
                    "outgoing-boundary cache must name the deleted edge"
                );
                *outgoing = None;
            }
        }
    }

    /// Checks that deleting faces leaves every affected vertex with either no
    /// boundary edges or exactly one incoming and one outgoing boundary edge.
    ///
    /// `deleted_half_edges` lists every half-edge the deletion removes (sorted),
    /// `boundary_replacements` the surviving interior twins that will receive a
    /// new OUTSIDE twin, and `affected_vertices` the sorted endpoints of all of
    /// them. Vertices outside that set keep their boundary edges, and the
    /// session's boundary cache already proves their continuation, so only the
    /// affected vertices are counted. The first offending vertex in
    /// `VertexId` order is reported.
    pub(crate) fn preflight_boundary_continuation(
        &mut self,
        deleted_half_edges: &[HalfEdgeId],
        boundary_replacements: &[HalfEdgeId],
        affected_vertices: &[VertexId],
    ) -> Result<(), DeleteFacesError> {
        let _ = self.ensure_outgoing_index();
        let mut counts: Vec<(usize, usize)> = affected_vertices
            .iter()
            .map(|vertex| {
                let boundary = self.boundary_index[vertex.index() as usize];
                (
                    usize::from(boundary.outgoing.is_some()),
                    usize::from(boundary.incoming.is_some()),
                )
            })
            .collect();
        let slot = |vertex: VertexId| {
            affected_vertices
                .binary_search(&vertex)
                .expect("deletion endpoints are affected vertices")
        };
        for &half_edge in deleted_half_edges {
            if self.mesh.face(half_edge) != Some(FaceId::OUTSIDE) {
                continue;
            }
            let (from, to) = half_edge_vertices(self.mesh, half_edge)
                .expect("deleted boundary half-edge must be connected");
            counts[slot(from)].0 -= 1;
            counts[slot(to)].1 -= 1;
        }
        for &twin in boundary_replacements {
            let (to, from) =
                half_edge_vertices(self.mesh, twin).expect("replacement twin must be connected");
            counts[slot(from)].0 += 1;
            counts[slot(to)].1 += 1;
        }
        for (&vertex, &(outgoing, incoming)) in affected_vertices.iter().zip(&counts) {
            if (outgoing, incoming) != (0, 0) && (outgoing, incoming) != (1, 1) {
                return Err(DeleteFacesError::BoundaryContinuationAmbiguous {
                    vertex: vertex.index(),
                    outgoing,
                    incoming,
                });
            }
        }
        Ok(())
    }

    pub(crate) fn vertex_has_incident_half_edge(&mut self, vertex: VertexId) -> bool {
        let index = self.ensure_outgoing_index();
        vertex_has_incident_half_edge_in_index(index, vertex)
    }

    pub(crate) fn has_undirected_edge(&mut self, a: VertexId, b: VertexId) -> bool {
        let index = self.ensure_outgoing_index();
        find_edge_in_index(index, a, b).is_some()
    }

    #[cfg(test)]
    pub(crate) fn find_boundary_half_edge(
        &mut self,
        from: VertexId,
        to: VertexId,
    ) -> Option<HalfEdgeId> {
        let index = self.ensure_outgoing_index();
        find_boundary_half_edge_in_index(index, from, to)
    }

    /// Classifies one directed edge requested by `add_face` in a single
    /// adjacency lookup. A matching OUTSIDE half-edge can be reused; any other
    /// orientation or interior use means the undirected edge is occupied.
    pub(crate) fn face_edge_use(&mut self, from: VertexId, to: VertexId) -> FaceEdgeUse {
        let index = self.ensure_outgoing_index();
        let forward = match find_edge_in_index(index, from, to) {
            None => return FaceEdgeUse::Vacant,
            Some(EdgeMatch::Forward(entry)) => Some((entry.half_edge, entry.face)),
            Some(EdgeMatch::Reverse(entry)) => self.mesh.twin(entry.half_edge).and_then(|twin| {
                let edge = self.mesh.half_edges.get(twin.as_id())?;
                Some((twin, edge.face))
            }),
        };
        match forward {
            Some((half_edge, FaceId::OUTSIDE)) => FaceEdgeUse::Boundary(half_edge),
            _ => FaceEdgeUse::Occupied,
        }
    }

    /// Finds an edge joining two live vertices, preferring `from` to `to`.
    ///
    /// The result may be an outside half-edge. Every half-edge has a live
    /// twin, so an existing edge is always returned in the `from` to `to`
    /// direction.
    ///
    /// The first lookup builds a session-local adjacency index in linear time;
    /// subsequent lookups scan only the outgoing edges of whichever endpoint
    /// has fewer, so a lookup costs the smaller endpoint valence. Kernel
    /// mutations maintain this index for the lifetime of the edit session.
    pub fn find_half_edge(&mut self, from: VertexId, to: VertexId) -> Option<HalfEdgeId> {
        let index = self.ensure_outgoing_index();
        match find_edge_in_index(index, from, to)? {
            EdgeMatch::Forward(entry) => Some(entry.half_edge),
            EdgeMatch::Reverse(entry) => self.mesh.twin(entry.half_edge).or(Some(entry.half_edge)),
        }
    }

    /// Finds the first loop vertex whose post-add OUTSIDE fan would not be
    /// zero-or-one incoming edge paired with zero-or-one outgoing edge.
    ///
    /// `add_face` has already rejected repeated vertices and collected the
    /// boundary edge reused by each directed loop edge. On valid input mesh
    /// topology, a boundary vertex starts with one incoming and one outgoing
    /// edge, while an interior vertex starts with neither. At each loop vertex,
    /// reusing an adjacent edge removes one side of that pair and creating an
    /// edge contributes the oppositely directed OUTSIDE twin. Applying those
    /// four local deltas proves the final fan without rescanning the mesh.
    pub(crate) fn first_non_manifold_vertex_after_face(
        &mut self,
        loop_vertices: &[VertexId],
        reused_boundary: &[Option<HalfEdgeId>],
    ) -> Option<VertexId> {
        debug_assert_eq!(
            loop_vertices.len(),
            reused_boundary.len(),
            "add_face records one boundary-reuse decision per loop edge"
        );
        // Building the outgoing index also builds `boundary_index`. Valid
        // manifold topology has either no boundary edge at a vertex or one
        // incoming/outgoing pair, so that slot is the complete initial count.
        // Reusing it avoids scanning incident edges at every corner of every
        // face added by Boolean reconstruction.
        let _ = self.ensure_outgoing_index();
        for i in 0..loop_vertices.len() {
            let vertex = loop_vertices[i];
            let previous = (i + loop_vertices.len() - 1) % loop_vertices.len();
            let initial = usize::from(matches!(
                self.boundary_index.get(vertex.index() as usize),
                Some(BoundaryAdj {
                    incoming: Some(_),
                    outgoing: Some(_),
                })
            ));

            // The current face edge leaves `vertex`; reusing it removes an
            // outgoing boundary edge. A newly created previous face edge gets
            // an OUTSIDE twin that leaves `vertex`.
            let mut outgoing = initial;
            if reused_boundary[i].is_some() {
                let Some(remainder) = outgoing.checked_sub(1) else {
                    return Some(vertex);
                };
                outgoing = remainder;
            }
            outgoing += usize::from(reused_boundary[previous].is_none());

            // The previous face edge enters `vertex`; reusing it removes an
            // incoming boundary edge. A newly created current face edge gets
            // an OUTSIDE twin that enters `vertex`.
            let mut incoming = initial;
            if reused_boundary[previous].is_some() {
                let Some(remainder) = incoming.checked_sub(1) else {
                    return Some(vertex);
                };
                incoming = remainder;
            }
            incoming += usize::from(reused_boundary[i].is_none());

            if outgoing > 1 || incoming > 1 || outgoing != incoming {
                return Some(vertex);
            }
        }
        None
    }

    #[cfg(test)]
    fn assert_outgoing_index_consistent(&mut self) {
        let actual: Vec<_> = self.ensure_outgoing_index().iter().copied().collect();
        let expected = build_outgoing_index(self.mesh);
        let actual_boundary_index = self.boundary_index.clone();
        let expected_boundary_index = build_boundary_index(self.mesh, &expected);
        let expected: Vec<_> = expected.iter().copied().collect();

        assert_eq!(
            actual.len(),
            expected.len(),
            "outgoing index entry count mismatch: actual={}, expected={}",
            actual.len(),
            expected.len()
        );
        for (position, (a, b)) in actual.iter().zip(expected.iter()).enumerate() {
            assert_eq!(
                a.from,
                b.from,
                "outgoing index mismatch at {position}: from actual={} expected={}",
                a.from.index(),
                b.from.index()
            );
            assert_eq!(
                a.to,
                b.to,
                "outgoing index mismatch at {position}: to actual={} expected={}",
                a.to.index(),
                b.to.index()
            );
            assert_eq!(
                a.half_edge,
                b.half_edge,
                "outgoing index mismatch at {position}: half-edge actual={} expected={}",
                a.half_edge.index(),
                b.half_edge.index()
            );
            assert_eq!(
                a.face,
                b.face,
                "outgoing index mismatch at {position}: face actual={} expected={}",
                a.face.index(),
                b.face.index()
            );
        }
        assert_eq!(actual_boundary_index, expected_boundary_index);
    }
}

pub(crate) fn sort_dedup<T: Ord>(values: &mut Vec<T>) {
    values.sort_unstable();
    values.dedup();
}

fn drain_sorted_into<T>(dirty: &mut InvalidationSet<Id>, channel: Channel, out: &mut Vec<T>)
where
    T: From<Id> + Ord,
{
    out.clear();
    out.extend(dirty.drain(channel).map(T::from));
    out.sort_unstable();
}

pub(crate) fn is_canonical_face_set(faces: &[FaceId]) -> bool {
    faces.windows(2).all(|pair| pair[0] < pair[1])
}

pub(crate) fn is_canonical_vertex_set(vertices: &[VertexId]) -> bool {
    vertices.windows(2).all(|pair| pair[0] < pair[1])
}

pub(crate) fn contains_face(faces: &[FaceId], target: FaceId) -> bool {
    faces.binary_search(&target).is_ok()
}

pub(crate) fn collect_half_edge_vertices(
    mesh: &Mesh,
    half_edge: HalfEdgeId,
    out: &mut Vec<VertexId>,
) {
    if let Some((from, to)) = half_edge_vertices(mesh, half_edge) {
        out.push(from);
        out.push(to);
    }
}

fn half_edge_vertices(mesh: &Mesh, half_edge: HalfEdgeId) -> Option<(VertexId, VertexId)> {
    let to = mesh.to_vertex(half_edge)?;
    let twin = mesh.twin(half_edge)?;
    let from = mesh.to_vertex(twin)?;
    Some((from, to))
}

fn vertex_has_incident_half_edge_in_index(
    outgoing_index: &OutgoingBuckets,
    vertex: VertexId,
) -> bool {
    !outgoing_for_vertex(outgoing_index, vertex).is_empty()
}

#[cfg(test)]
fn find_boundary_half_edge_in_index(
    outgoing_index: &OutgoingBuckets,
    from: VertexId,
    to: VertexId,
) -> Option<HalfEdgeId> {
    outgoing_for_vertex(outgoing_index, from)
        .iter()
        .find_map(|entry| {
            (entry.face == FaceId::OUTSIDE && entry.to == to).then_some(entry.half_edge)
        })
}

/// Which direction of a looked-up edge the index matched.
#[derive(Copy, Clone, Debug)]
enum EdgeMatch {
    /// The entry for the half-edge from the first vertex to the second.
    Forward(OutgoingAdj),
    /// The entry for the half-edge from the second vertex back to the first.
    Reverse(OutgoingAdj),
}

/// The one bucket an edge lookup between `from` and `to` scans, and whether
/// it is `to`'s bucket, holding the reverse direction.
///
/// Every indexed half-edge has a live twin that is indexed too, so either
/// bucket alone answers whether the edge exists. Choosing the smaller one
/// keeps a lookup between a high-valence hub and one of its spokes
/// proportional to the spoke's valence rather than the hub's.
#[inline]
fn edge_lookup_bucket(
    outgoing_index: &OutgoingBuckets,
    from: VertexId,
    to: VertexId,
) -> (&[OutgoingAdj], bool) {
    let forward = outgoing_for_vertex(outgoing_index, from);
    let reverse = outgoing_for_vertex(outgoing_index, to);
    if forward.len() <= reverse.len() {
        (forward, false)
    } else {
        (reverse, true)
    }
}

/// Finds the edge joining `from` and `to` by scanning the bucket chosen by
/// [`edge_lookup_bucket`]. The caller recovers the requested direction from
/// a reverse match through its twin.
#[inline]
fn find_edge_in_index(
    outgoing_index: &OutgoingBuckets,
    from: VertexId,
    to: VertexId,
) -> Option<EdgeMatch> {
    let (bucket, reverse) = edge_lookup_bucket(outgoing_index, from, to);
    let target = if reverse { from } else { to };
    let entry = *bucket.iter().find(|entry| entry.to == target)?;
    Some(if reverse {
        EdgeMatch::Reverse(entry)
    } else {
        EdgeMatch::Forward(entry)
    })
}

fn build_outgoing_index(mesh: &Mesh) -> OutgoingBuckets {
    // Keep updates local to one vertex. A globally sorted edge vector requires
    // shifting most of the mesh whenever rounding inserts an interior edge.
    // Count valences first so the pooled buckets are laid out at their size.
    // Resolving an origin reads the twin, a random access, so each origin is
    // resolved once and kept for the fill pass.
    let mut valence = alloc::vec![0_u32; mesh.vertices.slot_count()];
    let mut origins = Vec::with_capacity(mesh.half_edges.len());
    for half_edge in mesh.half_edges.iter().map(|(id, _)| HalfEdgeId::from(id)) {
        let ends = half_edge_vertices(mesh, half_edge);
        if let Some((from, _)) = ends {
            valence[from.index() as usize] += 1;
        }
        origins.push(ends);
    }
    let mut outgoing = OutgoingBuckets::with_capacities(valence.into_iter());
    for ((id, edge), ends) in mesh.half_edges.iter().zip(origins) {
        let half_edge = HalfEdgeId::from(id);
        if let Some((from, to)) = ends {
            outgoing.push_within_capacity(
                from.index() as usize,
                OutgoingAdj {
                    from,
                    to,
                    half_edge,
                    face: edge.face,
                },
            );
        }
    }
    // Arena iteration already orders half-edge IDs within each vertex.
    outgoing
}

fn build_boundary_index(mesh: &Mesh, outgoing_index: &OutgoingBuckets) -> Vec<BoundaryAdj> {
    let mut boundary = alloc::vec![BoundaryAdj::default(); mesh.vertices.slot_count()];
    for entry in outgoing_index.iter() {
        if entry.face != FaceId::OUTSIDE {
            continue;
        }
        let incoming_slot = entry.to.index() as usize;
        let outgoing_slot = entry.from.index() as usize;
        let previous_incoming = boundary[incoming_slot].incoming.replace(entry.half_edge);
        assert!(
            previous_incoming.is_none(),
            "mesh topology corruption: more than one incoming boundary edge at vertex {}",
            entry.to.index()
        );
        let previous_outgoing = boundary[outgoing_slot].outgoing.replace(entry.half_edge);
        assert!(
            previous_outgoing.is_none(),
            "mesh topology corruption: more than one outgoing boundary edge at vertex {}",
            entry.from.index()
        );
    }
    boundary
}

pub(crate) fn find_outgoing_half_edge_linear_scan(
    mesh: &Mesh,
    vertex: VertexId,
) -> Option<HalfEdgeId> {
    mesh.half_edges.iter().find_map(|(id, _)| {
        let half_edge = HalfEdgeId::from(id);
        (half_edge_vertices(mesh, half_edge).is_some_and(|(from, _)| from == vertex))
            .then_some(half_edge)
    })
}

pub(crate) fn find_outgoing_half_edge(
    outgoing_index: &OutgoingBuckets,
    vertex: VertexId,
) -> Option<HalfEdgeId> {
    outgoing_for_vertex(outgoing_index, vertex)
        .first()
        .map(|entry| entry.half_edge)
}

#[inline]
fn outgoing_for_vertex(outgoing_index: &OutgoingBuckets, vertex: VertexId) -> &[OutgoingAdj] {
    let outgoing = outgoing_index.get(vertex.index() as usize);
    // Buckets use arena slots; queries still compare the full generational ID.
    if outgoing.first().is_some_and(|entry| entry.from == vertex) {
        outgoing
    } else {
        &[]
    }
}

pub(crate) fn corner_uv_for_face_to_vertex(
    mesh: &Mesh,
    face: FaceId,
    vertex: VertexId,
) -> Option<[f32; 2]> {
    if face == FaceId::OUTSIDE {
        return None;
    }
    let corner = mesh
        .face_loop(face)
        .find(|&candidate| mesh.to_vertex(candidate) == Some(vertex))?;
    mesh.attrs()
        .sparse(attr::CORNER_UV)
        .and_then(|layer| layer.get(corner.as_id()).copied())
}

pub(crate) fn corner_normal_override_for_face_to_vertex(
    mesh: &Mesh,
    face: FaceId,
    vertex: VertexId,
) -> Option<[f32; 3]> {
    if face == FaceId::OUTSIDE {
        return None;
    }
    let corner = mesh
        .face_loop(face)
        .find(|&candidate| mesh.to_vertex(candidate) == Some(vertex))?;
    mesh.attrs()
        .sparse(attr::CORNER_NORMAL_OVERRIDE)
        .and_then(|layer| layer.get(corner.as_id()).copied())
}

pub(crate) fn clear_deleted_corner_attrs(mesh: &mut Mesh, half_edge: HalfEdgeId) {
    if let Some(layer) = mesh.attrs_mut().sparse_mut(attr::CORNER_UV) {
        let _ = layer.remove(half_edge.as_id());
    }
    if let Some(layer) = mesh.attrs_mut().sparse_mut(attr::CORNER_NORMAL_OVERRIDE) {
        let _ = layer.remove(half_edge.as_id());
    }
    if let Some(layer) = mesh.attrs_mut().sparse_mut(attr::EDGE_SEAM) {
        let _ = layer.remove(half_edge.as_id());
    }
    if let Some(layer) = mesh.attrs_mut().sparse_mut(attr::EDGE_SHARPNESS) {
        let _ = layer.remove(half_edge.as_id());
    }
}

pub(crate) fn stitch_outside_loops_for_vertices<S: ChangeSink>(
    session: &mut EditSession<'_, S>,
    affected_vertices: &[VertexId],
) {
    if affected_vertices.is_empty() {
        return;
    }

    // Callers provide a deduplicated face loop or dirty-vertex frontier, so
    // each boundary link is visited exactly once. Compute one continuation in
    // a shared-borrow scope and apply it immediately afterwards; this avoids
    // allocating an updates vector solely to satisfy the borrow checker.
    for &vertex in affected_vertices {
        let boundary = {
            session.ensure_outgoing_index();
            // Both boundary directions are cached by vertex so stitching needs
            // no incident-edge scan for each corner of a reconstructed face.
            session.boundary_index[vertex.index() as usize]
        };
        if boundary.incoming.is_none() != boundary.outgoing.is_none() {
            // Internal invariant: the caller's topology preflight should
            // prevent user-input ambiguity here. If this trips, topology state
            // is inconsistent.
            panic!(
                "mesh topology corruption: OUTSIDE local stitch failed at vertex {} (incoming={:?}, outgoing={:?})",
                vertex.index(),
                boundary.incoming.map(HalfEdgeId::index),
                boundary.outgoing.map(HalfEdgeId::index),
            );
        }
        if let (Some(incoming), Some(outgoing)) = (boundary.incoming, boundary.outgoing) {
            session
                .mesh_mut()
                .half_edges
                .get_mut(incoming.as_id())
                .expect("boundary half-edge must be live")
                .next = outgoing;
        }
    }
}

#[cfg(test)]
mod tests {
    use alloc::vec;
    use alloc::vec::Vec;
    use core::num::NonZeroU32;

    use crate::{Face, HalfEdge, Id, MeshBuilder, op};

    use super::*;

    trait SessionOpExt {
        fn add_vertex(&mut self, position: [f32; 3]) -> VertexId;
        fn set_vertex_position(
            &mut self,
            vertex: VertexId,
            position: [f32; 3],
        ) -> Result<(), op::SetVertexPositionError>;
        fn set_vertex_sharpness(
            &mut self,
            vertex: VertexId,
            sharpness: f32,
        ) -> Result<(), op::SetVertexSharpnessError>;
        fn set_face_region(
            &mut self,
            face: FaceId,
            region: u32,
        ) -> Result<(), op::SetFaceRegionError>;
        fn set_corner_uv(
            &mut self,
            corner: CornerId,
            uv: [f32; 2],
        ) -> Result<(), op::SetCornerUvError>;
        fn set_edge_seam(
            &mut self,
            half_edge: HalfEdgeId,
            seam: bool,
        ) -> Result<(), op::SetEdgeSeamError>;
        fn set_edge_sharpness(
            &mut self,
            half_edge: HalfEdgeId,
            sharpness: f32,
        ) -> Result<(), op::SetEdgeSharpnessError>;
        fn add_face(&mut self, loop_vertices: &[VertexId]) -> Result<FaceId, AddFaceError>;
        fn split_edge(
            &mut self,
            half_edge: HalfEdgeId,
            policy: &PropagatePolicy,
        ) -> Result<VertexId, SplitEdgeError>;
        fn split_face(
            &mut self,
            corner_a: CornerId,
            corner_b: CornerId,
            policy: &PropagatePolicy,
        ) -> Result<FaceId, SplitFaceError>;
        fn delete_faces(
            &mut self,
            faces: &[FaceId],
            policy: DeletePolicy,
        ) -> Result<(), DeleteFacesError>;
        fn delete_edges(
            &mut self,
            edges: &[HalfEdgeId],
            policy: DeletePolicy,
        ) -> Result<(), DeleteEdgesError>;
        fn dissolve_edges(
            &mut self,
            edges: &[HalfEdgeId],
        ) -> Result<Vec<FaceId>, DissolveEdgesError>;
        fn dissolve_vertices(
            &mut self,
            vertices: &[VertexId],
        ) -> Result<Vec<FaceId>, DissolveVerticesError>;
        fn delete_vertices(&mut self, vertices: &[VertexId]) -> Result<(), DeleteVerticesError>;
    }

    trait MeshOpExt {
        fn delete_faces(
            &mut self,
            faces: &[FaceId],
            policy: DeletePolicy,
        ) -> Result<ChangeSet, DeleteFacesError>;
        fn delete_edges(
            &mut self,
            edges: &[HalfEdgeId],
            policy: DeletePolicy,
        ) -> Result<ChangeSet, DeleteEdgesError>;
        fn dissolve_edges(&mut self, edges: &[HalfEdgeId])
        -> Result<ChangeSet, DissolveEdgesError>;
        fn dissolve_vertices(
            &mut self,
            vertices: &[VertexId],
        ) -> Result<ChangeSet, DissolveVerticesError>;
        fn delete_vertices(
            &mut self,
            vertices: &[VertexId],
        ) -> Result<ChangeSet, DeleteVerticesError>;
    }

    impl<S: ChangeSink> SessionOpExt for EditSession<'_, S> {
        fn add_vertex(&mut self, position: [f32; 3]) -> VertexId {
            op::add_vertex(self, position)
        }

        fn set_vertex_position(
            &mut self,
            vertex: VertexId,
            position: [f32; 3],
        ) -> Result<(), op::SetVertexPositionError> {
            op::set_vertex_position(self, vertex, position)
        }

        fn set_vertex_sharpness(
            &mut self,
            vertex: VertexId,
            sharpness: f32,
        ) -> Result<(), op::SetVertexSharpnessError> {
            op::set_vertex_sharpness(self, vertex, sharpness)
        }

        fn set_face_region(
            &mut self,
            face: FaceId,
            region: u32,
        ) -> Result<(), op::SetFaceRegionError> {
            op::set_face_region(self, face, region)
        }

        fn set_corner_uv(
            &mut self,
            corner: CornerId,
            uv: [f32; 2],
        ) -> Result<(), op::SetCornerUvError> {
            op::set_corner_uv(self, corner, uv)
        }

        fn set_edge_seam(
            &mut self,
            half_edge: HalfEdgeId,
            seam: bool,
        ) -> Result<(), op::SetEdgeSeamError> {
            op::set_edge_seam(self, half_edge, seam)
        }

        fn set_edge_sharpness(
            &mut self,
            half_edge: HalfEdgeId,
            sharpness: f32,
        ) -> Result<(), op::SetEdgeSharpnessError> {
            op::set_edge_sharpness(self, half_edge, sharpness)
        }

        fn add_face(&mut self, loop_vertices: &[VertexId]) -> Result<FaceId, AddFaceError> {
            op::add_face(self, loop_vertices)
        }

        fn split_edge(
            &mut self,
            half_edge: HalfEdgeId,
            policy: &PropagatePolicy,
        ) -> Result<VertexId, SplitEdgeError> {
            op::split_edge(self, half_edge, policy)
        }

        fn split_face(
            &mut self,
            corner_a: CornerId,
            corner_b: CornerId,
            policy: &PropagatePolicy,
        ) -> Result<FaceId, SplitFaceError> {
            op::split_face(self, corner_a, corner_b, policy)
        }

        fn delete_faces(
            &mut self,
            faces: &[FaceId],
            policy: DeletePolicy,
        ) -> Result<(), DeleteFacesError> {
            op::delete_faces(self, faces, policy)
        }

        fn delete_edges(
            &mut self,
            edges: &[HalfEdgeId],
            policy: DeletePolicy,
        ) -> Result<(), DeleteEdgesError> {
            op::delete_edges(self, edges, policy).map(|_| ())
        }

        fn dissolve_edges(
            &mut self,
            edges: &[HalfEdgeId],
        ) -> Result<Vec<FaceId>, DissolveEdgesError> {
            op::dissolve_edges(self, edges)
        }

        fn dissolve_vertices(
            &mut self,
            vertices: &[VertexId],
        ) -> Result<Vec<FaceId>, DissolveVerticesError> {
            op::dissolve_vertices(self, vertices)
        }

        fn delete_vertices(&mut self, vertices: &[VertexId]) -> Result<(), DeleteVerticesError> {
            op::delete_vertices(self, vertices)
        }
    }

    impl MeshOpExt for Mesh {
        fn delete_faces(
            &mut self,
            faces: &[FaceId],
            policy: DeletePolicy,
        ) -> Result<ChangeSet, DeleteFacesError> {
            let mut txn = self.edit_with(ChangeSetBuilder::new());
            op::delete_faces(&mut txn, faces, policy)?;
            Ok(txn.finish())
        }

        fn delete_edges(
            &mut self,
            edges: &[HalfEdgeId],
            policy: DeletePolicy,
        ) -> Result<ChangeSet, DeleteEdgesError> {
            let mut txn = self.edit_with(ChangeSetBuilder::new());
            op::delete_edges(&mut txn, edges, policy)?;
            Ok(txn.finish())
        }

        fn dissolve_edges(
            &mut self,
            edges: &[HalfEdgeId],
        ) -> Result<ChangeSet, DissolveEdgesError> {
            let mut txn = self.edit_with(ChangeSetBuilder::new());
            let _ = op::dissolve_edges(&mut txn, edges)?;
            Ok(txn.finish())
        }

        fn dissolve_vertices(
            &mut self,
            vertices: &[VertexId],
        ) -> Result<ChangeSet, DissolveVerticesError> {
            let mut txn = self.edit_with(ChangeSetBuilder::new());
            let _ = op::dissolve_vertices(&mut txn, vertices)?;
            Ok(txn.finish())
        }

        fn delete_vertices(
            &mut self,
            vertices: &[VertexId],
        ) -> Result<ChangeSet, DeleteVerticesError> {
            let mut txn = self.edit_with(ChangeSetBuilder::new());
            op::delete_vertices(&mut txn, vertices)?;
            Ok(txn.finish())
        }
    }

    fn drained_faces(dirty: &mut DirtySet) -> Vec<FaceId> {
        let mut values = Vec::new();
        dirty.drain_faces_into(&mut values);
        values
    }

    fn drained_vertices(dirty: &mut DirtySet) -> Vec<VertexId> {
        let mut values = Vec::new();
        dirty.drain_vertices_into(&mut values);
        values
    }

    fn drained_corners(dirty: &mut DirtySet) -> Vec<CornerId> {
        let mut values = Vec::new();
        dirty.drain_corners_into(&mut values);
        values
    }

    fn count_boundary_loops(mesh: &Mesh) -> usize {
        let mut visited = vec![false; mesh.half_edges.slot_count()];
        let mut loops = 0_usize;
        for (id, half_edge) in mesh.half_edges.iter() {
            if half_edge.face != FaceId::OUTSIDE || visited[id.index() as usize] {
                continue;
            }
            loops += 1;
            let start = HalfEdgeId::from(id);
            let mut cursor = start;
            loop {
                visited[cursor.index() as usize] = true;
                cursor = mesh.next(cursor).expect("boundary next exists");
                if cursor == start {
                    break;
                }
            }
        }
        loops
    }

    fn closed_box_mesh() -> (Mesh, Vec<FaceId>) {
        let mut builder = MeshBuilder::new();
        for position in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ] {
            let _ = builder.push_vertex(position);
        }
        for loop_indices in [
            [0, 3, 2, 1], // bottom
            [4, 5, 6, 7], // top
            [0, 1, 5, 4], // front
            [1, 2, 6, 5], // right
            [2, 3, 7, 6], // back
            [3, 0, 4, 7], // left
        ] {
            builder.add_face(&loop_indices).expect("box face");
        }
        let built = builder.build().expect("box build");
        (built.mesh, built.face_ids)
    }

    fn two_tri_strip_mesh() -> Mesh {
        Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [2, 1, 3]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("two-triangle strip should build")
    }

    fn three_tri_strip_mesh() -> Mesh {
        Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
                [2.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [2, 1, 3], [2, 3, 4]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("three-triangle strip should build")
    }

    fn two_disjoint_strips_mesh() -> Mesh {
        Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [3.0, 0.0, 0.0],
                [4.0, 0.0, 0.0],
                [4.0, 1.0, 0.0],
                [3.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("two disjoint strips should build")
    }

    fn canonical_interior_edges(mesh: &Mesh) -> Vec<HalfEdgeId> {
        let mut edges = mesh
            .half_edges
            .iter()
            .map(|(id, _)| HalfEdgeId::from(id))
            .filter(|&half_edge| {
                let Some(twin) = mesh.twin(half_edge) else {
                    return false;
                };
                if core::cmp::min(half_edge, twin) != half_edge {
                    return false;
                }
                let Some(face) = mesh.face(half_edge) else {
                    return false;
                };
                let Some(twin_face) = mesh.face(twin) else {
                    return false;
                };
                face != FaceId::OUTSIDE && twin_face != FaceId::OUTSIDE
            })
            .collect::<Vec<_>>();
        edges.sort_unstable();
        edges
    }

    fn canonical_boundary_edge(mesh: &Mesh) -> HalfEdgeId {
        mesh.half_edges
            .iter()
            .map(|(id, _)| HalfEdgeId::from(id))
            .find(|&half_edge| {
                let Some(twin) = mesh.twin(half_edge) else {
                    return false;
                };
                if core::cmp::min(half_edge, twin) != half_edge {
                    return false;
                }
                let Some(face) = mesh.face(half_edge) else {
                    return false;
                };
                let Some(twin_face) = mesh.face(twin) else {
                    return false;
                };
                (face == FaceId::OUTSIDE) != (twin_face == FaceId::OUTSIDE)
            })
            .expect("mesh should have canonical boundary edge")
    }

    #[test]
    fn propagate_policy_defaults_are_sensible() {
        let policy = PropagatePolicy::default();
        assert_eq!(policy.position, PositionPropagation::Midpoint);
        assert_eq!(policy.uv, UvPropagation::Midpoint);
        assert_eq!(policy.normal_override, NormalOverridePropagation::Clear);
        assert_eq!(policy.face_attr, FaceAttrPropagation::Copy);
        assert_eq!(policy.edge_attr, EdgeAttrPropagation::Inherit);
        assert_eq!(
            policy.split_face_diagonal_edge_attr,
            SplitFaceDiagonalEdgePropagation::FromEdgePolicy
        );
    }

    #[test]
    fn per_call_policies_can_mix_within_one_session() {
        let (mut mesh, shared) = split_source_mesh();
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_edge_sharpness(shared, 3.0).is_ok());
            let _ = txn.finish();
        }
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let decay = PropagatePolicy {
            edge_attr: EdgeAttrPropagation::DecayOnSplit,
            ..PropagatePolicy::default()
        };
        let _ = txn
            .split_edge(shared, &decay)
            .expect("split with decay policy should succeed");
        let child_h = txn
            .mesh()
            .next(shared)
            .expect("split child should exist after first split");
        let clear = PropagatePolicy {
            edge_attr: EdgeAttrPropagation::Clear,
            ..PropagatePolicy::default()
        };
        let _ = txn
            .split_edge(child_h, &clear)
            .expect("split with clear policy should succeed");
        let _ = txn.finish();

        let child_t = mesh.next(twin).expect("split child should exist");
        let child_h_twin = mesh.twin(child_h).expect("split child should have twin");
        assert_eq!(mesh.edge_sharpness(shared), Some(2.0));
        assert_eq!(mesh.edge_sharpness(child_t), Some(0.0));
        assert_eq!(mesh.edge_sharpness(child_h), Some(0.0));
        assert_eq!(mesh.edge_sharpness(child_h_twin), Some(0.0));
    }

    #[test]
    fn txn_add_vertex_commits_created_and_dirty() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let vertex = txn.add_vertex([1.0, 2.0, 3.0]);
        let mut changes = txn.finish();

        assert_eq!(changes.created_vertices, vec![vertex]);
        assert_eq!(drained_vertices(&mut changes.dirty), vec![vertex]);
        assert!(drained_faces(&mut changes.dirty).is_empty());
        assert!(drained_corners(&mut changes.dirty).is_empty());
    }

    #[test]
    fn txn_set_vertex_position_marks_vertex_dirty() {
        let mut mesh = Mesh::new();
        let vertex = mesh.add_vertex([0.0, 0.0, 0.0]);
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        assert!(txn.set_vertex_position(vertex, [4.0, 5.0, 6.0]).is_ok());
        let mut changes = txn.finish();

        assert_eq!(drained_vertices(&mut changes.dirty), vec![vertex]);
        assert_eq!(mesh.vertex_position(vertex), Some(&[4.0, 5.0, 6.0]));
    }

    #[test]
    fn txn_set_vertex_sharpness_writes_sparse_layer_and_marks_vertex_dirty() {
        let mut mesh = Mesh::new();
        let smooth_override = mesh.add_vertex([0.0, 0.0, 0.0]);
        let pinned = mesh.add_vertex([1.0, 0.0, 0.0]);

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        assert_eq!(txn.vertex_sharpness(smooth_override), None);
        assert!(txn.set_vertex_sharpness(smooth_override, 0.0).is_ok());
        assert!(txn.set_vertex_sharpness(pinned, f32::INFINITY).is_ok());
        assert_eq!(txn.vertex_sharpness(smooth_override), Some(0.0));
        assert_eq!(txn.vertex_sharpness(pinned), Some(f32::INFINITY));
        let mut changes = txn.finish();

        assert_eq!(
            drained_vertices(&mut changes.dirty),
            vec![smooth_override, pinned]
        );
        assert_eq!(mesh.vertex_sharpness(smooth_override), Some(0.0));
        assert_eq!(mesh.vertex_sharpness(pinned), Some(f32::INFINITY));
        assert_eq!(
            mesh.attrs()
                .sparse(attr::VERTEX_SHARPNESS)
                .expect("vertex sharpness layer should exist")
                .get(smooth_override.as_id())
                .copied(),
            Some(0.0)
        );
    }

    #[test]
    fn txn_set_face_region_marks_face_dirty() {
        let built = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let mut mesh = built;
        let face = mesh.faces().next().expect("face should exist");

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        assert!(txn.set_face_region(face, 9).is_ok());
        let mut changes = txn.finish();

        let region = mesh
            .attrs()
            .dense(attr::FACE_REGION)
            .expect("face region layer should exist")
            .get(face.as_id())
            .copied();
        assert_eq!(region, Some(9));
        assert_eq!(drained_faces(&mut changes.dirty), vec![face]);
    }

    #[test]
    fn txn_set_corner_uv_writes_sparse_layer_and_marks_corner_dirty() {
        let built = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let mut mesh = built;
        let face = mesh.faces().next().expect("face should exist");
        let corner = mesh.face_loop(face).next().expect("corner should exist");

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        assert!(txn.set_corner_uv(corner, [0.25, 0.5]).is_ok());
        assert_eq!(txn.corner_uv(corner), Some([0.25, 0.5]));
        let mut changes = txn.finish();
        assert_eq!(drained_corners(&mut changes.dirty), vec![corner]);
    }

    #[test]
    fn txn_set_edge_seam_round_trips_from_either_half_edge() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [0, 2, 3]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let shared = find_half_edge(&mesh, 0, 2).expect("shared half-edge should exist");
        let shared_twin = mesh.twin(shared).expect("shared edge should have twin");

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        assert_eq!(txn.edge_seam(shared), Some(false));
        assert!(txn.set_edge_seam(shared_twin, true).is_ok());
        assert_eq!(txn.edge_seam(shared), Some(true));
        assert_eq!(txn.edge_seam(shared_twin), Some(true));
        let mut changes = txn.finish();

        let mut corners = drained_corners(&mut changes.dirty);
        corners.sort_unstable();
        let mut expected = vec![shared, shared_twin];
        expected.sort_unstable();
        assert_eq!(corners, expected);
    }

    #[test]
    fn txn_set_edge_sharpness_round_trips_from_either_half_edge() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [0, 2, 3]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let shared = find_half_edge(&mesh, 0, 2).expect("shared half-edge should exist");
        let shared_twin = mesh.twin(shared).expect("shared edge should have twin");

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        assert_eq!(txn.edge_sharpness(shared), Some(0.0));
        assert!(txn.set_edge_sharpness(shared_twin, 2.5).is_ok());
        assert_eq!(txn.edge_sharpness(shared), Some(2.5));
        assert_eq!(txn.edge_sharpness(shared_twin), Some(2.5));
        let mut changes = txn.finish();

        let mut corners = drained_corners(&mut changes.dirty);
        corners.sort_unstable();
        let mut expected = vec![shared, shared_twin];
        expected.sort_unstable();
        assert_eq!(corners, expected);
    }

    #[test]
    fn mesh_is_uv_discontinuous_checks_both_edge_endpoints() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [0, 2, 3]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let shared = find_half_edge(&mesh, 0, 2).expect("shared half-edge should exist");
        assert_eq!(mesh.is_uv_discontinuous(shared), Some(false));

        let h = shared;
        let t = mesh.twin(h).expect("twin should exist");
        let t_next = mesh.next(t).expect("next should exist");
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_corner_uv(h, [0.25, 0.0]).is_ok());
            assert!(txn.set_corner_uv(t_next, [0.75, 0.0]).is_ok());
            let _ = txn.finish();
        }
        assert_eq!(mesh.is_uv_discontinuous(shared), Some(true));
    }

    fn split_source_mesh() -> (Mesh, HalfEdgeId) {
        let mesh = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[[0, 1, 2], [0, 2, 3]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let shared = find_half_edge(&mesh, 0, 2).expect("shared half-edge should exist");
        (mesh, shared)
    }

    #[test]
    fn split_edge_rejects_stale_half_edge() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .split_edge(
                HalfEdgeId::new(99, NonZeroU32::MIN),
                &PropagatePolicy::default(),
            )
            .expect_err("stale half-edge must fail");
        assert_eq!(err, SplitEdgeError::HalfEdgeNotLive { half_edge: 99 });
    }

    #[test]
    fn split_edge_updates_topology_midpoint_and_change_tracking() {
        let (mut mesh, shared) = split_source_mesh();
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        let left_face = mesh.face(shared).expect("shared edge face should exist");
        let right_face = mesh.face(twin).expect("shared twin face should exist");
        let from = mesh
            .from_vertex(shared)
            .expect("shared edge origin should exist");
        let to = mesh
            .to_vertex(shared)
            .expect("shared edge destination should exist");
        let vertices_before = mesh.vertices.len();
        let half_edges_before = mesh.half_edges.len();

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let inserted = txn
            .split_edge(shared, &PropagatePolicy::default())
            .expect("split should succeed");
        let mut changes = txn.finish();

        assert_eq!(mesh.vertices.len(), vertices_before + 1);
        assert_eq!(mesh.half_edges.len(), half_edges_before + 2);
        assert_eq!(
            mesh.faces.get(left_face.as_id()).map(|face| face.degree),
            Some(4)
        );
        assert_eq!(
            mesh.faces.get(right_face.as_id()).map(|face| face.degree),
            Some(4)
        );
        assert_eq!(mesh.vertex_position(inserted), Some(&[0.5, 0.5, 0.0]));
        assert_eq!(mesh.to_vertex(shared), Some(inserted));
        assert_eq!(mesh.to_vertex(twin), Some(inserted));
        let new_out = mesh
            .vertex_out(inserted)
            .expect("newly inserted vertex should have outgoing half-edge");
        let child_h = mesh.next(shared).expect("split child should exist");
        let child_t = mesh.next(twin).expect("split child should exist");
        assert!(new_out == child_h || new_out == child_t);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
        for (id, _) in mesh.half_edges.iter() {
            let half_edge = HalfEdgeId::from(id);
            let twin_of_twin = mesh
                .twin(half_edge)
                .and_then(|candidate| mesh.twin(candidate))
                .expect("live half-edge should have valid twin pair");
            assert_eq!(twin_of_twin, half_edge);
        }

        assert_eq!(changes.created_vertices, vec![inserted]);
        assert_eq!(changes.created_half_edges.len(), 2);
        let mut dirty_vertices = drained_vertices(&mut changes.dirty);
        dirty_vertices.sort_unstable();
        let mut expected_vertices = vec![from, to, inserted];
        expected_vertices.sort_unstable();
        assert_eq!(dirty_vertices, expected_vertices);
        let mut dirty_faces = drained_faces(&mut changes.dirty);
        dirty_faces.sort_unstable();
        let mut expected_faces = vec![left_face, right_face];
        expected_faces.sort_unstable();
        assert_eq!(dirty_faces, expected_faces);
        assert_eq!(drained_corners(&mut changes.dirty).len(), 4);
    }

    #[test]
    fn split_edge_edge_attributes_follow_policy() {
        let (mut mesh, shared) = split_source_mesh();
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_edge_seam(shared, true).is_ok());
            assert!(txn.set_edge_sharpness(shared, 2.5).is_ok());
            let _ = txn.finish();
        }

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn
            .split_edge(shared, &PropagatePolicy::default())
            .expect("split should succeed");
        let _ = txn.finish();
        let child_h = mesh.next(shared).expect("split child should exist");
        let child_t = mesh.next(twin).expect("split child should exist");
        assert_eq!(mesh.edge_seam(shared), Some(true));
        assert_eq!(mesh.edge_seam(child_h), Some(true));
        assert_eq!(mesh.edge_seam(twin), Some(true));
        assert_eq!(mesh.edge_seam(child_t), Some(true));
        assert_eq!(mesh.edge_sharpness(shared), Some(2.5));
        assert_eq!(mesh.edge_sharpness(child_h), Some(2.5));
        assert_eq!(mesh.edge_sharpness(twin), Some(2.5));
        assert_eq!(mesh.edge_sharpness(child_t), Some(2.5));
        assert!(mesh.validate_deep().is_empty());

        let (mut mesh, shared) = split_source_mesh();
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_edge_seam(shared, true).is_ok());
            assert!(txn.set_edge_sharpness(shared, 2.5).is_ok());
            let _ = txn.finish();
        }
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let policy = PropagatePolicy {
            edge_attr: EdgeAttrPropagation::DecayOnSplit,
            ..PropagatePolicy::default()
        };
        let _ = txn
            .split_edge(shared, &policy)
            .expect("split should succeed");
        let _ = txn.finish();
        let child_h = mesh.next(shared).expect("split child should exist");
        let child_t = mesh.next(twin).expect("split child should exist");
        assert_eq!(mesh.edge_sharpness(shared), Some(1.5));
        assert_eq!(mesh.edge_sharpness(child_h), Some(1.5));
        assert_eq!(mesh.edge_sharpness(twin), Some(1.5));
        assert_eq!(mesh.edge_sharpness(child_t), Some(1.5));
        assert!(mesh.validate_deep().is_empty());

        let (mut mesh, shared) = split_source_mesh();
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_edge_seam(shared, true).is_ok());
            assert!(txn.set_edge_sharpness(shared, 2.5).is_ok());
            let _ = txn.finish();
        }
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let policy = PropagatePolicy {
            edge_attr: EdgeAttrPropagation::Clear,
            ..PropagatePolicy::default()
        };
        let _ = txn
            .split_edge(shared, &policy)
            .expect("split should succeed");
        let _ = txn.finish();
        let child_h = mesh.next(shared).expect("split child should exist");
        let child_t = mesh.next(twin).expect("split child should exist");
        assert_eq!(mesh.edge_seam(shared), Some(false));
        assert_eq!(mesh.edge_seam(child_h), Some(false));
        assert_eq!(mesh.edge_seam(twin), Some(false));
        assert_eq!(mesh.edge_seam(child_t), Some(false));
        assert_eq!(mesh.edge_sharpness(shared), Some(0.0));
        assert_eq!(mesh.edge_sharpness(child_h), Some(0.0));
        assert_eq!(mesh.edge_sharpness(twin), Some(0.0));
        assert_eq!(mesh.edge_sharpness(child_t), Some(0.0));
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn split_edge_uvs_follow_policy() {
        let (mut mesh, shared) = split_source_mesh();
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_corner_uv(shared, [0.0, 0.25]).is_ok());
            assert!(txn.set_corner_uv(twin, [1.0, 0.75]).is_ok());
            let _ = txn.finish();
        }

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn
            .split_edge(shared, &PropagatePolicy::default())
            .expect("split should succeed");
        let _ = txn.finish();
        let child_h = mesh.next(shared).expect("split child should exist");
        let child_t = mesh.next(twin).expect("split child should exist");
        let uv_layer = mesh
            .attrs()
            .sparse(attr::CORNER_UV)
            .expect("corner UV layer should exist");
        assert_eq!(uv_layer.get(shared.as_id()).copied(), Some([0.0, 0.125]));
        assert_eq!(uv_layer.get(twin.as_id()).copied(), Some([0.5, 0.375]));
        assert_eq!(uv_layer.get(child_h.as_id()).copied(), Some([0.0, 0.25]));
        assert_eq!(uv_layer.get(child_t.as_id()).copied(), Some([1.0, 0.75]));
        assert!(mesh.validate_deep().is_empty());

        let (mut mesh, shared) = split_source_mesh();
        let twin = mesh.twin(shared).expect("shared edge should have twin");
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_corner_uv(shared, [0.0, 0.25]).is_ok());
            assert!(txn.set_corner_uv(twin, [1.0, 0.75]).is_ok());
            let _ = txn.finish();
        }
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let policy = PropagatePolicy {
            uv: UvPropagation::CopyFromSide,
            ..PropagatePolicy::default()
        };
        let _ = txn
            .split_edge(shared, &policy)
            .expect("split should succeed");
        let _ = txn.finish();
        let child_h = mesh.next(shared).expect("split child should exist");
        let child_t = mesh.next(twin).expect("split child should exist");
        let uv_layer = mesh
            .attrs()
            .sparse(attr::CORNER_UV)
            .expect("corner UV layer should exist");
        assert_eq!(uv_layer.get(shared.as_id()).copied(), Some([0.0, 0.25]));
        assert_eq!(uv_layer.get(twin.as_id()).copied(), Some([1.0, 0.75]));
        assert_eq!(uv_layer.get(child_h.as_id()).copied(), Some([0.0, 0.25]));
        assert_eq!(uv_layer.get(child_t.as_id()).copied(), Some([1.0, 0.75]));
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn split_edge_handles_boundary_edges() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let boundary = find_half_edge(&mesh, 0, 1).expect("boundary edge should exist");
        let twin = mesh
            .twin(boundary)
            .expect("boundary edge should have outside twin");
        let interior_face = mesh.face(boundary).expect("boundary face should exist");
        assert_eq!(mesh.face(twin), Some(FaceId::OUTSIDE));

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let inserted = txn
            .split_edge(boundary, &PropagatePolicy::default())
            .expect("split should succeed");
        let _ = txn.finish();

        assert_eq!(
            mesh.faces
                .get(interior_face.as_id())
                .map(|face| face.degree),
            Some(4)
        );
        assert_eq!(mesh.face(twin), Some(FaceId::OUTSIDE));
        assert!(mesh.vertex_out(inserted).is_some());
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn split_face_quad_inserts_diagonal_and_splits_into_triangles() {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad build should succeed");
        let face = mesh.faces().next().expect("face should exist");
        let corners = mesh.face_loop(face).collect::<Vec<_>>();
        let half_edges_before = mesh.half_edges.len();
        let faces_before = mesh.faces.len();

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let new_face = txn
            .split_face(corners[0], corners[2], &PropagatePolicy::default())
            .expect("split should succeed");
        let mut changes = txn.finish();

        assert_eq!(mesh.faces.len(), faces_before + 1);
        assert_eq!(mesh.half_edges.len(), half_edges_before + 2);
        assert_eq!(
            mesh.faces.get(face.as_id()).map(|record| record.degree),
            Some(3)
        );
        assert_eq!(
            mesh.faces.get(new_face.as_id()).map(|record| record.degree),
            Some(3)
        );
        assert_eq!(changes.created_faces, vec![new_face]);
        assert_eq!(changes.created_half_edges.len(), 2);
        let mut dirty_faces = drained_faces(&mut changes.dirty);
        dirty_faces.sort_unstable();
        assert_eq!(dirty_faces, vec![face, new_face]);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn split_face_rejects_adjacent_corners() {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad build should succeed");
        let face = mesh.faces().next().expect("face should exist");
        let corners = mesh.face_loop(face).collect::<Vec<_>>();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .split_face(corners[0], corners[1], &PropagatePolicy::default())
            .expect_err("adjacent corners must fail");
        assert_eq!(err, SplitFaceError::AdjacentCorners);
    }

    #[test]
    fn split_face_rejects_identical_and_stale_corners() {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad build should succeed");
        let face = mesh.faces().next().expect("face should exist");
        let corners = mesh.face_loop(face).collect::<Vec<_>>();

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .split_face(corners[0], corners[0], &PropagatePolicy::default())
            .expect_err("identical corners must fail");
        assert_eq!(err, SplitFaceError::IdenticalCorners);

        let err = txn
            .split_face(
                corners[0],
                CornerId::new(999, NonZeroU32::MIN),
                &PropagatePolicy::default(),
            )
            .expect_err("stale corner must fail");
        assert_eq!(err, SplitFaceError::CornerNotLive { corner: 999 });
    }

    #[test]
    fn split_face_rejects_outside_and_cross_face_inputs() {
        let mut open = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let boundary_a = find_half_edge(&open, 0, 1).expect("boundary should exist");
        let boundary_b = find_half_edge(&open, 1, 2).expect("boundary should exist");
        let outside_corner_a = open.twin(boundary_a).expect("outside corner should exist");
        let outside_corner_b = open.twin(boundary_b).expect("outside corner should exist");
        let mut txn = open.edit_with(ChangeSetBuilder::new());
        let err = txn
            .split_face(
                outside_corner_a,
                outside_corner_b,
                &PropagatePolicy::default(),
            )
            .expect_err("outside face should fail");
        assert_eq!(err, SplitFaceError::OutsideFaceNotAllowed);

        let (mut closed, _) = closed_box_mesh();
        let faces = closed.faces().collect::<Vec<_>>();
        let f0 = faces[0];
        let f1 = faces[1];
        let c0 = closed.face_loop(f0).next().expect("corner 0");
        let c1 = closed.face_loop(f1).next().expect("corner 1");
        let mut txn = closed.edit_with(ChangeSetBuilder::new());
        let err = txn
            .split_face(c0, c1, &PropagatePolicy::default())
            .expect_err("cross-face split must fail");
        assert_eq!(err, SplitFaceError::CornersNotOnSameFace);
    }

    #[test]
    fn split_face_ngon_and_uv_propagation() {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 1.0, 0.0],
                [1.0, 2.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3, 4]],
        )
        .expect("pentagon build should succeed");
        let face = mesh.faces().next().expect("face should exist");
        let corners = mesh.face_loop(face).collect::<Vec<_>>();
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_corner_uv(corners[0], [0.0, 0.0]).is_ok());
            assert!(txn.set_corner_uv(corners[2], [2.0, 1.0]).is_ok());
            let _ = txn.finish();
        }

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let policy = PropagatePolicy {
            uv: UvPropagation::CopyFromSide,
            ..PropagatePolicy::default()
        };
        let new_face = txn
            .split_face(corners[0], corners[2], &policy)
            .expect("split should succeed");
        let changes = txn.finish();
        assert_eq!(changes.created_faces, vec![new_face]);

        let new_edges = changes.created_half_edges;
        assert_eq!(new_edges.len(), 2);
        let uv_layer = mesh
            .attrs()
            .sparse(attr::CORNER_UV)
            .expect("corner uv layer should exist");
        let uv_values = new_edges
            .iter()
            .map(|edge| uv_layer.get(edge.as_id()).copied().unwrap_or([0.0, 0.0]))
            .collect::<Vec<_>>();
        assert!(uv_values.contains(&[0.0, 0.0]));
        assert!(uv_values.contains(&[2.0, 1.0]));
        assert_eq!(
            mesh.faces.get(face.as_id()).map(|record| record.degree),
            Some(4)
        );
        assert_eq!(
            mesh.faces.get(new_face.as_id()).map(|record| record.degree),
            Some(3)
        );
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn split_face_uv_midpoint_preserves_missingness() {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad build should succeed");
        let face = mesh.faces().next().expect("face should exist");
        let corners = mesh.face_loop(face).collect::<Vec<_>>();
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            assert!(txn.set_corner_uv(corners[0], [0.5, 0.25]).is_ok());
            let _ = txn.finish();
        }

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn
            .split_face(corners[0], corners[2], &PropagatePolicy::default())
            .expect("split should succeed");
        let changes = txn.finish();
        let uv_layer = mesh
            .attrs()
            .sparse(attr::CORNER_UV)
            .expect("corner uv layer should exist");
        for edge in changes.created_half_edges {
            assert!(
                uv_layer.get(edge.as_id()).is_none(),
                "new diagonal corners should stay missing when midpoint inputs are incomplete"
            );
        }
    }

    #[test]
    fn split_face_diagonal_sharpness_is_policy_controlled() {
        fn split_diagonal_sharpness(policy: PropagatePolicy) -> f32 {
            let (mut mesh, _) = closed_box_mesh();
            let face = mesh.faces().next().expect("face should exist");
            let corners = mesh.face_loop(face).collect::<Vec<_>>();
            {
                let mut txn = mesh.edit_with(ChangeSetBuilder::new());
                assert!(txn.set_edge_sharpness(corners[0], 3.0).is_ok());
                assert!(txn.set_edge_sharpness(corners[2], 2.0).is_ok());
                let _ = txn.finish();
            }

            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            let _ = txn
                .split_face(corners[0], corners[2], &policy)
                .expect("split should succeed");
            let changes = txn.finish();
            let diagonal = changes.created_half_edges[0];
            mesh.edge_sharpness(diagonal)
                .expect("diagonal should be live")
        }

        assert_eq!(split_diagonal_sharpness(PropagatePolicy::default()), 0.0);
        assert_eq!(
            split_diagonal_sharpness(PropagatePolicy {
                edge_attr: EdgeAttrPropagation::DecayOnSplit,
                ..PropagatePolicy::default()
            }),
            2.0
        );
        assert_eq!(
            split_diagonal_sharpness(PropagatePolicy {
                edge_attr: EdgeAttrPropagation::DecayOnSplit,
                split_face_diagonal_edge_attr: SplitFaceDiagonalEdgePropagation::Smooth,
                ..PropagatePolicy::default()
            }),
            0.0
        );
        assert_eq!(
            split_diagonal_sharpness(PropagatePolicy {
                split_face_diagonal_edge_attr: SplitFaceDiagonalEdgePropagation::Inherit,
                ..PropagatePolicy::default()
            }),
            3.0
        );
        assert_eq!(
            split_diagonal_sharpness(PropagatePolicy {
                split_face_diagonal_edge_attr: SplitFaceDiagonalEdgePropagation::DecayOnSplit,
                ..PropagatePolicy::default()
            }),
            2.0
        );
    }

    #[test]
    fn add_face_creates_triangle_with_boundary_twins() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let v0 = txn.add_vertex([0.0, 0.0, 0.0]);
        let v1 = txn.add_vertex([1.0, 0.0, 0.0]);
        let v2 = txn.add_vertex([0.0, 1.0, 0.0]);
        let face = txn
            .add_face(&[v0, v1, v2])
            .expect("triangle face creation should succeed");
        let changes = txn.finish();

        assert_eq!(changes.created_faces, vec![face]);
        assert_eq!(changes.created_half_edges.len(), 6);
        assert_eq!(
            mesh.faces.get(face.as_id()).map(|record| record.degree),
            Some(3)
        );
        assert_eq!(
            mesh.half_edges
                .iter()
                .filter(|(_, edge)| edge.face == FaceId::OUTSIDE)
                .count(),
            3
        );
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn add_face_gives_isolated_corners_an_outgoing_half_edge() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let vertices = [
            txn.add_vertex([0.0, 0.0, 0.0]),
            txn.add_vertex([1.0, 0.0, 0.0]),
            txn.add_vertex([0.0, 1.0, 0.0]),
        ];
        assert_eq!(txn.mesh().vertex_out(vertices[0]), None);
        txn.add_face(&vertices).expect("triangle face");
        let _ = txn.finish();
        for vertex in vertices {
            let out = mesh.vertex_out(vertex).expect("connected corner");
            assert_eq!(mesh.from_vertex(out), Some(vertex));
        }
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn refaced_corners_keep_an_outgoing_half_edge() {
        // Replacing a face leaves its corners isolated in between, as the
        // Boolean split and edge rounding do; re-adding faces must restore
        // the stored outgoing half-edges.
        let (mut mesh, faces) = closed_box_mesh();
        let corners: Vec<VertexId> = mesh
            .face_loop(faces[0])
            .filter_map(|half_edge| mesh.to_vertex(half_edge))
            .collect();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        op::delete_faces(&mut txn, &faces[..1], DeletePolicy::KeepIsolated).expect("delete");
        txn.add_face(&corners).expect("re-add");
        let _ = txn.finish();
        assert!(
            mesh.validate_deep().is_empty(),
            "{:?}",
            mesh.validate_deep()
        );
    }

    #[test]
    fn validate_deep_rejects_connected_vertices_without_outgoing_half_edge() {
        let (mut mesh, _) = closed_box_mesh();
        let vertex = mesh.vertices().next().expect("vertex");
        mesh.vertices
            .get_mut(vertex.as_id())
            .expect("live vertex")
            .out = HalfEdgeId::INVALID;
        assert!(
            mesh.validate_deep()
                .contains(&crate::ValidationError::VertexOutMissing {
                    vertex: vertex.index()
                })
        );
    }

    #[test]
    fn add_face_reuses_boundary_half_edges_when_possible() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("source mesh should build");
        let vertices = mesh.vertices().collect::<Vec<_>>();

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let face = txn
            .add_face(&[vertices[0], vertices[2], vertices[1]])
            .expect("reversed triangle should consume existing boundary");
        let changes = txn.finish();

        assert_eq!(changes.created_faces, vec![face]);
        assert!(changes.created_half_edges.is_empty());
        assert_eq!(mesh.faces.len(), 2);
        assert_eq!(
            mesh.half_edges
                .iter()
                .filter(|(_, edge)| edge.face == FaceId::OUTSIDE)
                .count(),
            0
        );
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn add_face_rejects_invalid_input() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let v0 = txn.add_vertex([0.0, 0.0, 0.0]);
        let v1 = txn.add_vertex([1.0, 0.0, 0.0]);
        let v2 = txn.add_vertex([0.0, 1.0, 0.0]);
        let stale = VertexId::from(Id::new(999, NonZeroU32::MIN));

        let err = txn
            .add_face(&[v0, v1, stale])
            .expect_err("stale vertex should fail");
        assert_eq!(err, AddFaceError::VertexNotLive { vertex: 999 });

        let err = txn
            .add_face(&[v0, v1, v2, v1])
            .expect_err("repeated vertex should fail");
        assert_eq!(err, AddFaceError::RepeatedVertex { vertex: v1.index() });
    }

    #[test]
    fn add_face_rejects_non_manifold_edge() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("source mesh should build");
        let vertices = mesh.vertices().collect::<Vec<_>>();
        {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            let _ = txn
                .add_face(&[vertices[0], vertices[2], vertices[1]])
                .expect("second face should close boundary");
            let _ = txn.finish();
        }

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .add_face(&[vertices[0], vertices[1], vertices[2]])
            .expect_err("third face on same edge set should fail");
        assert!(matches!(err, AddFaceError::NonManifoldEdge { .. }));
    }

    #[test]
    fn add_face_rejects_vertex_only_contact_before_mutation() {
        // Two faces that meet only at one vertex would give that vertex two
        // independent OUTSIDE continuations. Public input must be rejected
        // before face or half-edge storage is changed, rather than reaching
        // the stitcher's internal-invariant panic.
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let shared = txn.add_vertex([0.0, 0.0, 0.0]);
        let a = txn.add_vertex([1.0, 0.0, 0.0]);
        let b = txn.add_vertex([0.0, 1.0, 0.0]);
        let c = txn.add_vertex([-1.0, 0.0, 0.0]);
        let d = txn.add_vertex([0.0, -1.0, 0.0]);
        let _ = txn
            .add_face(&[shared, a, b])
            .expect("first triangle should be valid");
        let _ = txn.finish();

        let before = (
            mesh.vertices.len(),
            mesh.faces.len(),
            mesh.half_edges.len(),
            mesh.revision(),
        );
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut txn = mesh.edit();
            txn.add_face(&[shared, c, d])
        }));

        assert!(result.is_ok(), "invalid public input must not panic");
        assert_eq!(
            result.expect("checked above"),
            Err(AddFaceError::NonManifoldVertex {
                vertex: shared.index()
            })
        );
        assert_eq!(
            (
                mesh.vertices.len(),
                mesh.faces.len(),
                mesh.half_edges.len(),
                mesh.revision(),
            ),
            before,
            "failed face insertion must leave mesh state unchanged"
        );
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn outgoing_index_queries_update_after_topology_edits() {
        let mut mesh = Mesh::new();
        let v0 = mesh.add_vertex([0.0, 0.0, 0.0]);
        let v1 = mesh.add_vertex([1.0, 0.0, 0.0]);
        let v2 = mesh.add_vertex([0.0, 1.0, 0.0]);
        let v3 = mesh.add_vertex([1.0, 1.0, 0.0]);

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn.add_face(&[v0, v1, v2]).expect("first face should add");
        txn.assert_outgoing_index_consistent();
        assert!(txn.find_boundary_half_edge(v1, v0).is_some());

        let _ = txn.add_face(&[v1, v3, v2]).expect("second face should add");
        txn.assert_outgoing_index_consistent();
        assert!(txn.find_boundary_half_edge(v1, v2).is_none());

        let shared = find_half_edge(txn.mesh(), v1.index(), v2.index()).expect("shared edge");
        let from = txn
            .mesh()
            .from_vertex(shared)
            .expect("shared edge should have source");
        let to = txn
            .mesh()
            .to_vertex(shared)
            .expect("shared edge should have destination");
        assert!(txn.has_undirected_edge(from, to));
        let _ = txn
            .split_edge(shared, &PropagatePolicy::default())
            .expect("split should succeed");
        assert!(txn.outgoing_index_valid, "a split keeps the index");
        txn.assert_outgoing_index_consistent();
        assert!(!txn.has_undirected_edge(from, to));

        // Splitting an open rim edge moves boundary records to the new vertex.
        let rim = txn.find_boundary_half_edge(v1, v0).expect("rim edge");
        let inserted = txn
            .split_edge(rim, &PropagatePolicy::default())
            .expect("rim split should succeed");
        assert!(txn.outgoing_index_valid, "a rim split keeps the index");
        txn.assert_outgoing_index_consistent();
        assert!(txn.find_boundary_half_edge(v1, inserted).is_some());
        assert!(txn.find_boundary_half_edge(inserted, v0).is_some());
        assert!(txn.mesh().validate_deep().is_empty());
    }

    #[test]
    fn outgoing_index_follows_flips_without_rebuilding() {
        let mut mesh = Mesh::new();
        let a = mesh.add_vertex([0.0, 0.0, 0.0]);
        let b = mesh.add_vertex([1.0, 1.0, 0.0]);
        let c = mesh.add_vertex([0.0, 1.0, 0.0]);
        let d = mesh.add_vertex([1.0, 0.0, 0.0]);
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        txn.add_face(&[a, b, c]).expect("first triangle");
        txn.add_face(&[b, a, d]).expect("second triangle");
        assert!(txn.has_undirected_edge(a, b));
        let diagonal = find_half_edge(txn.mesh(), a.index(), b.index()).expect("diagonal");
        op::flip_edge(&mut txn, diagonal).expect("flip");
        assert!(txn.outgoing_index_valid, "a flip keeps the index");
        txn.assert_outgoing_index_consistent();
        assert!(txn.has_undirected_edge(c, d));
        assert!(!txn.has_undirected_edge(a, b));
        let diagonal = find_half_edge(txn.mesh(), c.index(), d.index()).expect("new diagonal");
        op::flip_edge(&mut txn, diagonal).expect("flip back");
        txn.assert_outgoing_index_consistent();
        assert!(txn.has_undirected_edge(a, b));
    }

    #[test]
    fn outgoing_index_tracks_growing_and_closing_vertex_fan() {
        use crate::math::FloatExt;

        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let center = txn.add_vertex([0.0, 0.0, 0.0]);
        let start = txn.add_vertex([1.0, 0.0, 0.0]);
        txn.assert_outgoing_index_consistent();
        let mut previous = start;
        for i in 1..32 {
            let angle = core::f32::consts::TAU * i as f32 / 32.0;
            let next = txn.add_vertex([angle.cos_ext(), angle.sin_ext(), 0.0]);
            txn.add_face(&[center, previous, next]).expect("grow fan");
            txn.assert_outgoing_index_consistent();
            assert!(txn.mesh().validate_deep().is_empty());
            previous = next;
        }
        let closing = txn.add_face(&[center, previous, start]).expect("close fan");
        txn.assert_outgoing_index_consistent();
        assert!(txn.find_boundary_half_edge(center, start).is_none());
        assert!(txn.mesh().validate_deep().is_empty());

        txn.delete_faces(&[closing], DeletePolicy::KeepIsolated)
            .expect("reopen fan");
        txn.add_face(&[center, previous, start])
            .expect("close with reused slots");
        txn.assert_outgoing_index_consistent();
        assert!(txn.mesh().validate_deep().is_empty());
    }

    #[test]
    fn hub_edge_lookups_answer_in_the_requested_direction() {
        use crate::math::FloatExt;

        // An open fan: the hub's bucket is far larger than any rim vertex's,
        // so lookups from the hub are answered from the rim's reverse entry.
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit();
        let hub = txn.add_vertex([0.0, 0.0, 0.0]);
        let rim: Vec<VertexId> = (0..16)
            .map(|i| {
                let angle = core::f32::consts::PI * i as f32 / 16.0;
                txn.add_vertex([angle.cos_ext(), angle.sin_ext(), 0.0])
            })
            .collect();
        for pair in rim.windows(2) {
            txn.add_face(&[hub, pair[0], pair[1]])
                .expect("fan triangle");
        }
        let directed = |mesh: &Mesh, from: VertexId, to: VertexId| {
            mesh.half_edges().find(|&half_edge| {
                mesh.from_vertex(half_edge) == Some(from) && mesh.to_vertex(half_edge) == Some(to)
            })
        };
        for &spoke in &rim {
            for (from, to) in [(hub, spoke), (spoke, hub)] {
                let expected = directed(txn.mesh(), from, to).expect("spoke edge");
                assert_eq!(txn.find_half_edge(from, to), Some(expected));
                assert!(txn.has_undirected_edge(from, to));
                let boundary = txn.mesh().face(expected) == Some(FaceId::OUTSIDE);
                match txn.face_edge_use(from, to) {
                    FaceEdgeUse::Boundary(half_edge) => {
                        assert!(boundary);
                        assert_eq!(half_edge, expected);
                    }
                    FaceEdgeUse::Occupied => assert!(!boundary),
                    FaceEdgeUse::Vacant => panic!("spoke edges exist"),
                }
            }
        }
        // The open fan's first and last spokes border OUTSIDE.
        assert!(matches!(
            txn.face_edge_use(rim[0], hub),
            FaceEdgeUse::Boundary(_)
        ));
        assert!(matches!(
            txn.face_edge_use(hub, rim[15]),
            FaceEdgeUse::Boundary(_)
        ));
        assert_eq!(txn.find_half_edge(rim[0], rim[2]), None);
        assert!(!txn.has_undirected_edge(rim[0], rim[2]));
        assert!(matches!(
            txn.face_edge_use(rim[0], rim[2]),
            FaceEdgeUse::Vacant
        ));
    }

    #[test]
    fn hub_edge_lookups_scan_only_the_spoke_bucket() {
        use crate::math::FloatExt;

        // Total entries scanned by every hub/spoke lookup, both directions,
        // in an open fan of `spokes` triangles around one hub.
        fn scanned_entries(spokes: u16) -> usize {
            let mut mesh = Mesh::new();
            let mut txn = mesh.edit();
            let hub = txn.add_vertex([0.0, 0.0, 0.0]);
            let rim: Vec<VertexId> = (0..=spokes)
                .map(|i| {
                    let angle = core::f32::consts::PI * f32::from(i) / f32::from(spokes);
                    txn.add_vertex([angle.cos_ext(), angle.sin_ext(), 0.0])
                })
                .collect();
            for pair in rim.windows(2) {
                txn.add_face(&[hub, pair[0], pair[1]])
                    .expect("fan triangle");
            }
            let index = txn.ensure_outgoing_index();
            let mut scanned = 0;
            for &spoke in &rim {
                for (from, to) in [(hub, spoke), (spoke, hub)] {
                    let (bucket, _) = edge_lookup_bucket(index, from, to);
                    // A rim vertex has at most three outgoing edges.
                    assert!(bucket.len() <= 3, "scanned {} entries", bucket.len());
                    scanned += bucket.len();
                }
            }
            scanned
        }

        // Linear in the spoke count; scanning the hub would be quadratic.
        let small = scanned_entries(64);
        let large = scanned_entries(256);
        assert!(large <= 4 * small + 8, "{small} then {large} entries");
    }

    #[test]
    fn outgoing_index_rejects_stale_vertices_after_slot_reuse() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit();
        let positions = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let old = positions.map(|p| txn.add_vertex(p));
        let face = txn.add_face(&old).expect("triangle");
        txn.delete_faces(&[face], DeletePolicy::CleanupIsolated)
            .expect("remove triangle");
        let fresh = positions.map(|p| txn.add_vertex(p));
        txn.add_face(&fresh).expect("triangle with reused slots");
        txn.assert_outgoing_index_consistent();
        for stale in old {
            assert!(
                fresh
                    .iter()
                    .any(|v| v.index() == stale.index() && *v != stale)
            );
            assert!(!txn.vertex_has_incident_half_edge(stale));
            assert_eq!(
                find_outgoing_half_edge(txn.ensure_outgoing_index(), stale),
                None
            );
            assert_eq!(txn.find_half_edge(stale, fresh[0]), None);
        }
        assert!(!txn.vertex_has_incident_half_edge(VertexId::INVALID));
        assert!(txn.mesh().validate_deep().is_empty());
    }

    #[test]
    fn delete_faces_rejects_non_canonical_input() {
        let (mut mesh, faces) = closed_box_mesh();
        let err = mesh
            .delete_faces(&[faces[1], faces[0]], DeletePolicy::CleanupIsolated)
            .expect_err("non-canonical face set must fail");
        assert_eq!(err, DeleteFacesError::NonCanonicalFaceSet);
    }

    #[test]
    fn delete_edges_rejects_stale_half_edge() {
        let mut mesh = two_tri_strip_mesh();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let stale = HalfEdgeId::from(Id::new(999, NonZeroU32::MIN));
        let err = txn
            .delete_edges(&[stale], DeletePolicy::CleanupIsolated)
            .expect_err("stale half-edge should fail");
        assert_eq!(err, DeleteEdgesError::HalfEdgeNotLive { half_edge: 999 });
    }

    #[test]
    fn delete_edges_rejects_non_canonical_orientation() {
        let mut mesh = two_tri_strip_mesh();
        let edge = canonical_interior_edges(&mesh)
            .first()
            .copied()
            .expect("strip should have interior edge");
        let twin = mesh.twin(edge).expect("interior edge should have twin");
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .delete_edges(&[twin], DeletePolicy::CleanupIsolated)
            .expect_err("non-canonical orientation should fail");
        assert_eq!(err, DeleteEdgesError::NonCanonicalEdgeSet);
    }

    #[test]
    fn delete_edges_rejects_non_canonical_order() {
        let mut mesh = three_tri_strip_mesh();
        let edges = canonical_interior_edges(&mesh);
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .delete_edges(&[edges[1], edges[0]], DeletePolicy::CleanupIsolated)
            .expect_err("unsorted edge set should fail");
        assert_eq!(err, DeleteEdgesError::NonCanonicalEdgeSet);
    }

    #[test]
    fn delete_edges_single_interior_edge_deletes_incident_faces() {
        let mut mesh = two_tri_strip_mesh();
        let edge = canonical_interior_edges(&mesh)
            .first()
            .copied()
            .expect("strip should have interior edge");
        let changes = mesh
            .delete_edges(&[edge], DeletePolicy::CleanupIsolated)
            .expect("interior edge delete should succeed");
        assert_eq!(mesh.faces().count(), 0);
        assert_eq!(mesh.half_edges.len(), 0);
        assert_eq!(mesh.vertices().count(), 0);
        assert_eq!(changes.deleted_faces.len(), 2);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn delete_edges_boundary_edge_deletes_single_face() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("triangle mesh should build");
        let edge = canonical_boundary_edge(&mesh);
        let changes = mesh
            .delete_edges(&[edge], DeletePolicy::KeepIsolated)
            .expect("boundary edge delete should succeed");
        assert_eq!(mesh.faces().count(), 0);
        assert_eq!(mesh.half_edges.len(), 0);
        assert_eq!(mesh.vertices().count(), 3);
        assert_eq!(changes.deleted_faces.len(), 1);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn delete_edges_adjacent_multi_edge_deletes_union_of_incident_faces() {
        let mut mesh = three_tri_strip_mesh();
        let edges = canonical_interior_edges(&mesh);
        assert_eq!(edges.len(), 2);
        let changes = mesh
            .delete_edges(&[edges[0], edges[1]], DeletePolicy::CleanupIsolated)
            .expect("multi-edge delete should succeed");
        assert_eq!(mesh.faces().count(), 0);
        assert_eq!(mesh.half_edges.len(), 0);
        assert_eq!(mesh.vertices().count(), 0);
        assert_eq!(changes.deleted_faces.len(), 3);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn dissolve_edges_single_interior_edge_merges_faces() {
        let mut mesh = two_tri_strip_mesh();
        let edge = canonical_interior_edges(&mesh)
            .first()
            .copied()
            .expect("strip should have interior edge");
        let changes = mesh
            .dissolve_edges(&[edge])
            .expect("interior edge dissolve should succeed");
        assert_eq!(mesh.faces().count(), 1);
        assert_eq!(
            mesh.face_loop(mesh.faces().next().expect("merged face"))
                .count(),
            4
        );
        assert_eq!(changes.deleted_faces.len(), 2);
        assert_eq!(changes.created_faces.len(), 1);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn dissolve_edges_session_entry_returns_created_face() {
        let mut mesh = two_tri_strip_mesh();
        let edge = canonical_interior_edges(&mesh)
            .first()
            .copied()
            .expect("strip should have interior edge");
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let created = txn
            .dissolve_edges(&[edge])
            .expect("session dissolve should succeed");
        let changes = txn.finish();
        assert_eq!(created.len(), 1);
        assert_eq!(changes.created_faces, created);
    }

    #[test]
    fn dissolve_edges_rejects_boundary_edge() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("triangle mesh should build");
        let edge = canonical_boundary_edge(&mesh);
        let err = mesh
            .dissolve_edges(&[edge])
            .expect_err("boundary dissolve should fail");
        assert_eq!(
            err,
            DissolveEdgesError::BoundaryEdgeNotDissolvable {
                half_edge: edge.index()
            }
        );
    }

    #[test]
    fn dissolve_edges_rejects_overlapping_edge_set() {
        let mut mesh = three_tri_strip_mesh();
        let edges = canonical_interior_edges(&mesh);
        assert_eq!(edges.len(), 2);
        let err = mesh
            .dissolve_edges(&edges)
            .expect_err("overlapping dissolve set should fail");
        assert_eq!(err, DissolveEdgesError::OverlappingEdgeSet);
    }

    #[test]
    fn dissolve_vertices_split_edge_inverse_restores_valid_strip() {
        let (mut mesh, shared) = split_source_mesh();
        let inserted = {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            let inserted = txn
                .split_edge(shared, &PropagatePolicy::default())
                .expect("split should succeed");
            let _ = txn.finish();
            inserted
        };

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let faces = txn
            .dissolve_vertices(&[inserted])
            .expect("dissolve should succeed");
        let mut changes = txn.finish();

        assert_eq!(faces.len(), 2);
        assert_eq!(mesh.faces().count(), 2);
        assert_eq!(mesh.vertices().count(), 4);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
        assert_eq!(changes.deleted_vertices, vec![inserted]);
        assert_eq!(drained_faces(&mut changes.dirty).len(), 4);
    }

    #[test]
    fn dissolve_vertices_rejects_boundary_vertex() {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad build should succeed");
        let vertex = mesh.vertices().next().expect("vertex should exist");
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let err = txn
            .dissolve_vertices(&[vertex])
            .expect_err("boundary vertex must fail");
        assert_eq!(
            err,
            DissolveVerticesError::BoundaryVertexNotDissolvable {
                vertex: vertex.index()
            }
        );
    }

    #[test]
    fn dissolve_vertices_mesh_entry_tracks_deleted_vertex() {
        let (mut mesh, shared) = split_source_mesh();
        let inserted = {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            let inserted = txn
                .split_edge(shared, &PropagatePolicy::default())
                .expect("split should succeed");
            let _ = txn.finish();
            inserted
        };

        let changes = mesh
            .dissolve_vertices(&[inserted])
            .expect("mesh entry dissolve should succeed");
        assert_eq!(changes.deleted_vertices, vec![inserted]);
        assert_eq!(mesh.vertices().count(), 4);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn dissolve_vertices_accepts_disjoint_batch() {
        let mut mesh = two_disjoint_strips_mesh();
        let edges = canonical_interior_edges(&mesh);
        assert_eq!(edges.len(), 2);
        let inserted = {
            let mut txn = mesh.edit_with(ChangeSetBuilder::new());
            let mut inserted = edges
                .iter()
                .map(|&edge| {
                    txn.split_edge(edge, &PropagatePolicy::default())
                        .expect("split should succeed")
                })
                .collect::<Vec<_>>();
            let _ = txn.finish();
            inserted.sort_unstable();
            inserted
        };

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let faces = txn
            .dissolve_vertices(&inserted)
            .expect("disjoint dissolve batch should succeed");
        let mut changes = txn.finish();

        assert_eq!(faces.len(), 4);
        assert_eq!(mesh.faces().count(), 4);
        assert_eq!(mesh.vertices().count(), 8);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
        assert_eq!(changes.deleted_vertices, inserted);
        assert_eq!(changes.deleted_faces.len(), 4);
        assert_eq!(changes.created_faces.len(), 4);
        assert_eq!(drained_faces(&mut changes.dirty).len(), 8);
    }

    #[test]
    fn delete_vertices_rejects_non_canonical_input() {
        let mut mesh = Mesh::new();
        let v0 = mesh.add_vertex([0.0, 0.0, 0.0]);
        let v1 = mesh.add_vertex([1.0, 0.0, 0.0]);
        let err = mesh
            .delete_vertices(&[v1, v0])
            .expect_err("non-canonical vertex set must fail");
        assert_eq!(err, DeleteVerticesError::NonCanonicalVertexSet);
    }

    #[test]
    fn delete_vertices_rejects_stale_vertex() {
        let mut mesh = Mesh::new();
        let stale = VertexId::from(Id::new(999, NonZeroU32::MIN));
        let err = mesh
            .delete_vertices(&[stale])
            .expect_err("stale vertex must fail");
        assert_eq!(err, DeleteVerticesError::VertexNotLive { vertex: 999 });
    }

    #[test]
    fn delete_vertices_rejects_non_isolated_vertex() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("triangle build should succeed");
        let vertex = mesh.vertices().next().expect("vertex should exist");
        let err = mesh
            .delete_vertices(&[vertex])
            .expect_err("non-isolated vertex must fail");
        assert_eq!(
            err,
            DeleteVerticesError::VertexNotIsolated {
                vertex: vertex.index()
            }
        );
    }

    #[test]
    fn delete_vertices_removes_isolated_vertices_and_tracks_changes() {
        let mut mesh = Mesh::new();
        let v0 = mesh.add_vertex([0.0, 0.0, 0.0]);
        let v1 = mesh.add_vertex([1.0, 0.0, 0.0]);
        let v2 = mesh.add_vertex([2.0, 0.0, 0.0]);
        let changes = mesh
            .delete_vertices(&[v0, v2])
            .expect("isolated vertices should delete");
        assert_eq!(mesh.vertices().count(), 1);
        assert_eq!(mesh.vertices().next(), Some(v1));
        assert_eq!(changes.deleted_vertices, vec![v0, v2]);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn outgoing_index_consistent_after_delete_vertices() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let v0 = txn.add_vertex([0.0, 0.0, 0.0]);
        let v1 = txn.add_vertex([1.0, 0.0, 0.0]);
        let mut vertices = vec![v1, v0];
        vertices.sort_unstable();
        txn.delete_vertices(&vertices)
            .expect("delete_vertices should succeed");
        assert!(
            txn.outgoing_index_valid,
            "isolated deletions keep the index"
        );
        txn.assert_outgoing_index_consistent();

        // Reused slots start with empty buckets.
        let reused = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]].map(|p| txn.add_vertex(p));
        txn.add_face(&reused).expect("face on reused slots");
        txn.assert_outgoing_index_consistent();
    }

    #[test]
    fn delete_single_box_face_creates_one_boundary_loop_and_valid_mesh() {
        let (mut mesh, faces) = closed_box_mesh();
        let deleted = faces[0];
        let changes = mesh
            .delete_faces(&[deleted], DeletePolicy::CleanupIsolated)
            .expect("delete should succeed");

        assert_eq!(changes.deleted_faces, vec![deleted]);
        assert_eq!(mesh.faces.len(), 5);
        assert_eq!(count_boundary_loops(&mesh), 1);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn outgoing_index_consistent_after_delete_faces() {
        // Deleting a face must patch the directional adjacency caches before
        // locally stitching the new opening; this primes the old cache so the
        // test would catch either stale entries or a missed boundary link.
        let (mut mesh, faces) = closed_box_mesh();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn.ensure_outgoing_index();
        txn.delete_faces(&[faces[0]], DeletePolicy::CleanupIsolated)
            .expect("delete_faces should succeed");
        txn.assert_outgoing_index_consistent();
        let errors = txn.mesh().validate_deep();
        assert!(errors.is_empty(), "post-delete mesh: {errors:?}");
    }

    #[test]
    fn outgoing_index_stays_patched_across_delete_and_refill_cycles() {
        // Boolean re-faceting deletes and refills many faces in one session.
        // The index is patched in place by each step, including a rejected
        // deletion, and must always equal a from-scratch rebuild.
        let mut mesh = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 1.0],
                [0.0, 0.0, -1.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
            ],
            &[
                [0, 2, 3],
                [0, 3, 4],
                [0, 4, 5],
                [0, 5, 2],
                [1, 3, 2],
                [1, 4, 3],
                [1, 5, 4],
                [1, 2, 5],
            ],
            &crate::mesh::BuildParams::default(),
        )
        .expect("octahedron build should succeed");
        let faces = mesh.faces().collect::<Vec<_>>();
        let first_loop = mesh
            .face_loop(faces[0])
            .map(|corner| mesh.to_vertex(corner).expect("corner vertex"))
            .collect::<Vec<_>>();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        txn.delete_faces(&[faces[0]], DeletePolicy::KeepIsolated)
            .expect("opening one face succeeds");
        txn.assert_outgoing_index_consistent();

        // `faces[2]` meets the opening only at its apex: a pinched boundary.
        let err = txn
            .delete_faces(&[faces[2]], DeletePolicy::KeepIsolated)
            .expect_err("pinched opening is rejected");
        assert!(matches!(
            err,
            DeleteFacesError::BoundaryContinuationAmbiguous {
                outgoing: 2,
                incoming: 2,
                ..
            }
        ));
        txn.assert_outgoing_index_consistent();

        txn.add_face(&first_loop).expect("refill the opening");
        txn.assert_outgoing_index_consistent();
        txn.delete_faces(&[faces[2]], DeletePolicy::KeepIsolated)
            .expect("an opening away from others succeeds");
        txn.assert_outgoing_index_consistent();
        let errors = txn.mesh().validate_deep();
        assert!(errors.is_empty(), "post-cycle mesh: {errors:?}");
    }

    #[test]
    fn delete_faces_keep_isolated_preserves_lonely_vertices() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &crate::mesh::BuildParams::default(),
        )
        .expect("mesh build should succeed");
        let face = mesh.faces().next().expect("face should exist");
        let vertex_count = mesh.vertices.len();

        let changes = mesh
            .delete_faces(&[face], DeletePolicy::KeepIsolated)
            .expect("delete should succeed");
        assert_eq!(mesh.faces.len(), 0);
        assert_eq!(mesh.vertices.len(), vertex_count);
        assert!(changes.deleted_vertices.is_empty());
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn delete_two_adjacent_box_faces_merges_into_one_opening() {
        let (mut mesh, faces) = closed_box_mesh();
        let changes = mesh
            .delete_faces(&[faces[2], faces[3]], DeletePolicy::CleanupIsolated)
            .expect("delete should succeed");
        assert_eq!(changes.deleted_faces, vec![faces[2], faces[3]]);
        assert_eq!(mesh.faces.len(), 4);
        assert_eq!(count_boundary_loops(&mesh), 1);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn delete_two_non_adjacent_box_faces_creates_two_openings() {
        let (mut mesh, faces) = closed_box_mesh();
        let changes = mesh
            .delete_faces(&[faces[2], faces[4]], DeletePolicy::CleanupIsolated)
            .expect("delete should succeed");
        assert_eq!(changes.deleted_faces, vec![faces[2], faces[4]]);
        assert_eq!(mesh.faces.len(), 4);
        assert_eq!(count_boundary_loops(&mesh), 2);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn delete_faces_rejects_preflight_boundary_ambiguity_without_mutation() {
        let mut mesh = Mesh::from_indexed_triangles(
            &[
                [0.0, 0.0, 1.0],  // 0 top
                [0.0, 0.0, -1.0], // 1 bottom
                [1.0, 0.0, 0.0],  // 2
                [0.0, 1.0, 0.0],  // 3
                [-1.0, 0.0, 0.0], // 4
                [0.0, -1.0, 0.0], // 5
            ],
            &[
                [0, 2, 3],
                [0, 3, 4],
                [0, 4, 5],
                [0, 5, 2],
                [1, 3, 2],
                [1, 4, 3],
                [1, 5, 4],
                [1, 2, 5],
            ],
            &crate::mesh::BuildParams::default(),
        )
        .expect("octahedron build should succeed");
        let faces = mesh.faces().collect::<Vec<_>>();
        let baseline_face_count = mesh.faces.len();
        let baseline_half_edge_count = mesh.half_edges.len();
        let baseline_vertex_count = mesh.vertices.len();
        let baseline_revision = mesh.revision();

        let err = mesh
            .delete_faces(&[faces[0], faces[2]], DeletePolicy::CleanupIsolated)
            .expect_err("preflight ambiguity should fail");
        assert!(matches!(
            err,
            DeleteFacesError::BoundaryContinuationAmbiguous { .. }
        ));
        assert_eq!(mesh.faces.len(), baseline_face_count);
        assert_eq!(mesh.half_edges.len(), baseline_half_edge_count);
        assert_eq!(mesh.vertices.len(), baseline_vertex_count);
        assert_eq!(mesh.revision(), baseline_revision);
        assert!(mesh.validate_fast().is_empty());
        assert!(mesh.validate_deep().is_empty());
    }

    #[test]
    fn finish_sorts_and_dedups_change_lists() {
        let mut mesh = Mesh::new();
        let v0 = mesh.add_vertex([0.0, 0.0, 0.0]);
        let v1 = mesh.add_vertex([1.0, 0.0, 0.0]);
        let v2 = mesh.add_vertex([2.0, 0.0, 0.0]);
        let f0 = FaceId::from(Id::new(3, NonZeroU32::MIN));
        let f1 = FaceId::from(Id::new(1, NonZeroU32::MIN));
        let h0 = HalfEdgeId::from(Id::new(6, NonZeroU32::MIN));
        let h1 = HalfEdgeId::from(Id::new(2, NonZeroU32::MIN));

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        txn.record_deleted_vertex(v2);
        txn.record_deleted_vertex(v0);
        txn.record_deleted_vertex(v2);
        txn.record_created_face(f0);
        txn.record_created_face(f1);
        txn.record_created_face(f1);
        txn.record_created_half_edge(h0);
        txn.record_created_half_edge(h1);
        txn.record_created_half_edge(h1);
        txn.mark_corner_dirty(h1);
        txn.mark_face_dirty(f0);
        let mut changes = txn.finish();

        assert_eq!(changes.deleted_vertices, vec![v0, v2]);
        assert_eq!(changes.created_faces, vec![f1, f0]);
        assert_eq!(changes.created_half_edges, vec![h1, h0]);
        assert_eq!(drained_faces(&mut changes.dirty), vec![f0]);
        assert_eq!(drained_vertices(&mut changes.dirty), vec![v0, v2]);
        assert_eq!(drained_corners(&mut changes.dirty), vec![h1]);

        let _ = v1;
    }

    #[test]
    fn dirty_set_generation_changes_on_marks() {
        let mut dirty = DirtySet::new();
        let initial = dirty.generation();
        let face = FaceId::from(Id::new(0, NonZeroU32::MIN));
        let vertex = VertexId::from(Id::new(1, NonZeroU32::MIN));
        let corner = CornerId::from(Id::new(2, NonZeroU32::MIN));

        dirty.mark_face(face);
        dirty.mark_vertex(vertex);
        dirty.mark_corner(corner);

        assert!(dirty.generation() >= initial + 3);
        assert!(dirty.has_dirty_faces());
        assert!(dirty.has_dirty_vertices());
        assert!(dirty.has_dirty_corners());
        assert_eq!(drained_faces(&mut dirty), vec![face]);
        assert_eq!(drained_vertices(&mut dirty), vec![vertex]);
        assert_eq!(drained_corners(&mut dirty), vec![corner]);
    }

    #[test]
    fn dirty_set_drains_in_deterministic_order_and_consumes() {
        let mut dirty = DirtySet::new();
        let f2 = FaceId::from(Id::new(2, NonZeroU32::MIN));
        let f0 = FaceId::from(Id::new(0, NonZeroU32::MIN));
        let f1 = FaceId::from(Id::new(1, NonZeroU32::MIN));
        dirty.mark_face(f2);
        dirty.mark_face(f0);
        dirty.mark_face(f1);

        assert_eq!(drained_faces(&mut dirty), vec![f0, f1, f2]);
        assert!(drained_faces(&mut dirty).is_empty());
        assert!(!dirty.has_dirty_faces());
    }

    #[test]
    fn txn_mesh_view_reflects_mutations() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn.add_vertex([0.0, 0.0, 0.0]);
        assert_eq!(txn.mesh().vertices().count(), 1);
        let _ = txn.finish();
    }

    #[test]
    fn dropping_edit_scope_keeps_eager_mesh_mutations() {
        let mut mesh = Mesh::new();
        let before = mesh.revision();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let vertex = txn.add_vertex([0.0, 1.0, 2.0]);
        drop(txn);

        assert_eq!(mesh.vertex_position(vertex), Some(&[0.0, 1.0, 2.0]));
        assert_eq!(mesh.revision(), before);
    }

    #[test]
    fn mesh_revision_increments_once_per_finished_edit_scope() {
        let mut mesh = Mesh::new();
        assert_eq!(mesh.revision().value(), 0);

        let _ = mesh.edit_with(ChangeSetBuilder::new()).finish();
        assert_eq!(mesh.revision().value(), 1);

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let _ = txn.add_vertex([1.0, 0.0, 0.0]);
        let _ = txn.finish();
        assert_eq!(mesh.revision().value(), 2);
    }

    #[test]
    fn txn_can_record_deleted_topology_ids() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        let face = FaceId::from(Id::new(5, NonZeroU32::MIN));
        let edge = HalfEdgeId::from(Id::new(6, NonZeroU32::MIN));
        let vertex = VertexId::from(Id::new(7, NonZeroU32::MIN));
        txn.record_deleted_face(face);
        txn.record_deleted_half_edge(edge);
        txn.record_deleted_vertex(vertex);
        let mut changes = txn.finish();

        assert_eq!(changes.deleted_faces, vec![face]);
        assert_eq!(changes.deleted_half_edges, vec![edge]);
        assert_eq!(changes.deleted_vertices, vec![vertex]);
        assert_eq!(drained_faces(&mut changes.dirty), vec![face]);
        assert_eq!(drained_corners(&mut changes.dirty), vec![edge]);
        assert_eq!(drained_vertices(&mut changes.dirty), vec![vertex]);
    }

    #[test]
    fn txn_change_lists_are_deterministic_from_unsorted_records() {
        let mut mesh = Mesh::new();
        let mut txn = mesh.edit_with(ChangeSetBuilder::new());

        let face_a = FaceId::from(Id::new(9, NonZeroU32::MIN));
        let face_b = FaceId::from(Id::new(4, NonZeroU32::MIN));
        let edge_a = HalfEdgeId::from(Id::new(8, NonZeroU32::MIN));
        let edge_b = HalfEdgeId::from(Id::new(1, NonZeroU32::MIN));
        txn.record_created_face(face_a);
        txn.record_created_face(face_b);
        txn.record_created_half_edge(edge_a);
        txn.record_created_half_edge(edge_b);
        let changes = txn.finish();

        assert_eq!(changes.created_faces, vec![face_b, face_a]);
        assert_eq!(changes.created_half_edges, vec![edge_b, edge_a]);
    }

    #[test]
    fn txn_bookkeeping_does_not_require_live_topology_ids() {
        let mut mesh = Mesh::new();
        let face = FaceId::from(mesh.faces.insert(Face {
            edge: HalfEdgeId::INVALID,
            degree: 3,
        }));
        let half_edge = HalfEdgeId::from(mesh.half_edges.insert(HalfEdge {
            to: VertexId::new(0, NonZeroU32::MIN),
            face,
            next: HalfEdgeId::INVALID,
            twin: HalfEdgeId::INVALID,
        }));

        let mut txn = mesh.edit_with(ChangeSetBuilder::new());
        txn.record_created_face(face);
        txn.record_created_half_edge(half_edge);
        let changes = txn.finish();

        assert_eq!(changes.created_faces, vec![face]);
        assert_eq!(changes.created_half_edges, vec![half_edge]);
    }

    fn find_half_edge(mesh: &Mesh, from: u32, to: u32) -> Option<HalfEdgeId> {
        mesh.faces().find_map(|face| {
            mesh.face_loop(face).find(|&half_edge| {
                mesh.from_vertex(half_edge)
                    .is_some_and(|vertex| vertex.index() == from)
                    && mesh
                        .to_vertex(half_edge)
                        .is_some_and(|vertex| vertex.index() == to)
            })
        })
    }
}
