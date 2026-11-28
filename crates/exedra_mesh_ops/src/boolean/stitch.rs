// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Boolean stitch: assembling the result mesh from classified patches.
//!
//! [`boolean_mesh`] runs the whole pipeline — broad phase, narrow phase,
//! coplanar contact detection, intersection graph, splitting,
//! classification, stitching — and returns one watertight result mesh
//! with full provenance. Patch selection per operation:
//!
//! - **Union**: outside patches of both meshes.
//! - **Intersection**: inside patches of both meshes.
//! - **Difference (A − B)**: A's outside patches plus B's inside patches
//!   with their face loops reversed (their outward normals point out of B,
//!   which is *into* the difference solid).
//!
//! Coplanar face-on-face contact regions ([`PatchSide::Boundary`]) follow
//! solid-boundary semantics. With **opposed** outward normals the
//! operands' interiors lie on opposite sides of the contact plane; with
//! **same** normals both interiors lie on the same side. Testing which
//! sides of the region belong to the result gives the selection table
//! (derivation in the ticket notes for `exe-45bt`):
//!
//! | op               | opposed normals | same normals |
//! |------------------|-----------------|--------------|
//! | Union            | drop both       | keep A copy  |
//! | Intersection     | drop both       | keep A copy  |
//! | Difference (A−B) | keep A copy     | drop both    |
//!
//! B's copy is never kept: whenever the region bounds the result, its
//! orientation matches A's copy (Difference would flip B's copy onto A's
//! anyway), so keeping the A copy is the deterministic choice. Union of
//! two solids touching along a shared wall therefore removes the wall
//! entirely; a flush-face difference opens the shared wall into the cut.
//!
//! Welding along the cut curves is identity-based, never positional: a
//! graph vertex materialized on both meshes becomes exactly one output
//! vertex, and every other vertex maps per source mesh. The weld-seam
//! crease policy tags every cut edge with full sharpness and a seam mark —
//! the seam is a real feature line of the new solid.
//! Graph points in one connected seam that narrow to one stored `f32` point
//! are representational aliases, however: they map to the lowest-index
//! component survivor. This is topology-constrained identity recovery, not
//! global coordinate welding; unrelated equal-position seams and shells
//! remain distinct.
//!
//! Zero-area operand contacts are regularized only when the half-edge model
//! can still represent the result. An isolated shared point retains one
//! shell-local vertex per operand, yielding two valid closed shells. A shared
//! edge would put four boundary faces on one edge; the faces are paired by
//! solid wedge and each wedge gets its own copies of the edge's vertices, so
//! the result is closed shells that touch geometrically but not topologically.
//! That holds for every operation and whether the contact is an edge of both
//! operands or an edge of one lying in the other's face (for example a
//! difference that cuts one region into two pieces touching along a line).
//! A contact whose wedges cannot be paired unambiguously is refused as
//! [`BooleanError::NonManifoldContact`] instead of leaking a mesh-builder
//! invariant error.
//!
//! Suspect patches are typed poison: the operation fails with
//! [`BooleanError::SuspectPatches`] rather than emitting geometry that
//! might be wrong. An empty result (for example the intersection of
//! disjoint solids) is *not* an error — it is the true answer.

use alloc::vec::Vec;

use exedra_math::narrow;
use hashbrown::HashMap;

use super::classify::{PatchClassification, PatchSide, classify_patches};
use super::coplanar::{CoplanarContact, collect_coplanar_contacts};
use super::diag::{BooleanDiagnostic, BooleanDiagnostics, BooleanFailureKind};
use super::graph::{IntersectionGraph, MeshAnchor, build_intersection_graph};
use super::narrow::narrow_phase;
use super::regularize::{close_seam_t_junctions, separate_edge_contacts};
use super::slot_table::SlotTable;
use super::split::{MeshSide, MeshSplitOutcome, split_mesh_along_graph};
use super::validate::{CrossedFace, Crossings, UnchangedFaces, check_result, validate_operand};
use super::{BooleanBvh, BooleanScratch, FaceDefect};
use exedra_mesh::{
    BuildError, FaceBuildAttrs, FaceId, FaceTriangulation, HalfEdgeId, Mesh, MeshBuilder, VertexId,
    attr,
    op::{set_edge_seam, set_edge_sharpness},
};

/// The boolean operation to perform.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum BooleanOp {
    /// Everything in either solid.
    Union,
    /// Everything in both solids.
    Intersection,
    /// Everything in A but not in B.
    Difference,
}

/// What to do with a result whose only defect is that it crosses itself
/// once constructed points are rounded to stored `f32` positions.
///
/// Every intersection point is exact until it is stored. Rounding moves it by
/// up to half an ulp, which can tilt nearly coplanar neighbours through each
/// other on finely tessellated or nearly tangent inputs. Such a surface is
/// not a valid operand for the next Boolean, so it is refused by default; the
/// planned fix is snap rounding or wider position storage, which keep the
/// crossing from arising.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub enum RoundingCrossingPolicy {
    /// Refuse the result with [`BooleanError::OutputSurface`] and
    /// [`BooleanOutputFaceIssue::SelfIntersection`].
    #[default]
    Refuse,
    /// Return the result anyway, with the crossings counted in
    /// [`BooleanStats::rounding_crossings`], witnesses in
    /// [`BooleanOutput::rounding_crossings`] and a diagnostic. For consumers
    /// that render or export the result.
    ///
    /// Such a result is not a valid operand. Operand validation looks for
    /// self-intersection only where the other operand meets the surface, so
    /// a later Boolean refuses it only if its cut reaches a crossing; one that
    /// works elsewhere carries the crossing into its own result unreported.
    Accept,
}

/// Parameters of [`boolean_mesh`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct BooleanParams {
    /// How faces are enumerated as triangles for every geometric decision.
    pub triangulation: FaceTriangulation,
    /// What to do with a result that crosses itself only after rounding.
    pub rounding_crossings: RoundingCrossingPolicy,
}

impl BooleanParams {
    /// Parameters with `triangulation` and the default
    /// [`RoundingCrossingPolicy::Refuse`].
    #[must_use]
    pub const fn new(triangulation: FaceTriangulation) -> Self {
        Self {
            triangulation,
            rounding_crossings: RoundingCrossingPolicy::Refuse,
        }
    }
}

/// Two result triangles that cross each other at stored precision, kept under
/// [`RoundingCrossingPolicy::Accept`].
#[derive(Clone, Debug, PartialEq)]
pub struct BooleanRoundingCrossing {
    /// The result faces the triangles belong to; the first was created by
    /// the operation.
    pub faces: [FaceId; 2],
    /// Both triangles' corners as stored, wound as in the result.
    pub triangles: [[[f32; 3]; 3]; 2],
}

/// Deterministic stitch counters.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct BooleanStats {
    /// Narrow-phase segments produced.
    pub segments: u64,
    /// Patches classified across both meshes.
    pub patches: u64,
    /// Faces kept into the output.
    pub kept_faces: u64,
    /// Seam vertex welds performed while assembling the result.
    pub welded_vertices: u64,
    /// Seam edges tagged in the output.
    pub seam_edges: u64,
    /// Output faces whose source face has UVs but an incomplete or non-finite
    /// chart, so their corners carry no UV.
    pub uv_unmapped_faces: u64,
    /// Caller-defined attribute values whose layer has no
    /// [`Propagation`](exedra_mesh::attributes::Propagation) rule, so the
    /// result could not carry them.
    pub unpropagated_attribute_values: u64,
    /// Crossing triangle pairs kept under [`RoundingCrossingPolicy::Accept`];
    /// always zero under [`RoundingCrossingPolicy::Refuse`].
    pub rounding_crossings: u64,
}

/// The stitched boolean result.
#[derive(Clone, Debug)]
pub struct BooleanOutput {
    /// The result mesh, checked for closed boundaries and, on the faces this
    /// operation created, for nondegenerate robust face triangulations and,
    /// unless [`Self::rounding_crossings`] lists some, for not crossing the
    /// rest of the surface at stored precision. Faces carried over unchanged
    /// are as the operands had them: free of crossings when the operands met
    /// the input contract of [`boolean_mesh`].
    pub mesh: Mesh,
    /// `(output face, operand side, original pre-split face)` for every
    /// output face, in face-creation order — composed through the split
    /// stage's origin mapping, so constructive source maps can attribute
    /// boolean faces to operand features.
    pub face_provenance: Vec<(FaceId, MeshSide, FaceId)>,
    /// `(output vertex, operand side, operand vertex)` for every output vertex
    /// that is an original vertex of an operand, mesh A's first, each in
    /// operand vertex order. Welding is identity-based, so this is exact: a
    /// vertex of one operand lying on a face of the other is still that
    /// operand's vertex. A vertex original in both operands (an exact shared
    /// seam point) appears once per operand. Intersection vertices created by
    /// the split have no row.
    pub vertex_provenance: Vec<(VertexId, MeshSide, VertexId)>,
    /// The patch classification the selection was made from.
    pub classification: PatchClassification,
    /// Stitch counters.
    pub stats: BooleanStats,
    /// Up to 16 crossing triangle pairs kept under
    /// [`RoundingCrossingPolicy::Accept`]; [`BooleanStats::rounding_crossings`]
    /// counts them all.
    pub rounding_crossings: Vec<BooleanRoundingCrossing>,
}

/// Typed boolean failure.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum BooleanError {
    /// An operand is not a solid the pipeline can consume. Checked before any
    /// work, so later errors never stand in for malformed input.
    InvalidOperand {
        /// Which operand failed.
        side: MeshSide,
        /// The first contract violation found.
        issue: super::BooleanOperandIssue,
    },
    /// Splitting or classification left unresolved regions; the result would
    /// be unreliable. The diagnostics accumulator holds the details.
    SuspectPatches {
        /// Conservative count of unresolved regions.
        count: u64,
    },
    /// The assembled surface contains a face that cannot represent a valid
    /// solid. The witness identifies the output face and its stored geometry.
    OutputSurface(BooleanOutputFaceWitness),
    /// The operands meet along a zero-area edge whose selected volumetric
    /// boundary would be non-manifold, and whose incident faces cannot be
    /// paired unambiguously into touching shells. Both inputs may be valid
    /// manifold meshes; it is their contact that cannot be represented by
    /// this half-edge result.
    NonManifoldContact,
    /// The operands register a caller-defined layer under one name with
    /// different storage, value type, default or propagation rule, so the
    /// result cannot hold both.
    AttributeLayerConflict,
    /// A pipeline stage diagnosed an internal invariant violation
    /// ([`super::BooleanFailureKind::InternalInvariantViolation`]); the
    /// assembled result would be unreliable, so no geometry is returned.
    InvariantViolation {
        /// Invariant-violation diagnostics recorded during this run.
        count: u64,
    },
}

/// Evidence for an invalid face in the assembled Boolean output.
///
/// Face IDs refer to the withheld output mesh, so they are useful for
/// correlating diagnostics from one run, not persistent model identities.
#[derive(Clone, Debug, PartialEq)]
pub struct BooleanOutputFaceWitness {
    /// Face that failed validation in the temporary output mesh.
    pub face: FaceId,
    /// Why this face cannot be accepted.
    pub issue: BooleanOutputFaceIssue,
    /// Number of corners in the face loop.
    pub corners: usize,
    /// Bounds of the stored face vertices.
    pub bounds: super::Aabb,
    /// First 16 corners in face-loop order at stored mesh precision.
    pub corner_sample: Vec<[f32; 3]>,
    /// Original input face whose selected patch produced this output face.
    pub source: Option<(MeshSide, FaceId)>,
}

/// Failure observed while validating an assembled Boolean face.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum BooleanOutputFaceIssue {
    /// The face has an edge on the outside boundary.
    OpenBoundary,
    /// Robust triangulation failed or returned no triangles.
    Triangulation,
    /// A triangle has zero area at stored mesh precision.
    ZeroAreaTriangle,
    /// A triangle of this face crosses or touches another part of the
    /// surface at stored mesh precision.
    SelfIntersection,
}

impl core::fmt::Display for BooleanError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidOperand { side, issue } => {
                write!(f, "operand {side:?} is not a valid solid: {issue}")
            }
            Self::SuspectPatches { count } => {
                write!(f, "{count} unresolved regions; boolean result withheld")
            }
            Self::OutputSurface(witness) => write!(
                f,
                "invalid assembled face {} ({:?}, {} corners, bounds {:?}); boolean result withheld",
                witness.face.index(),
                witness.issue,
                witness.corners,
                witness.bounds
            ),
            Self::NonManifoldContact => {
                f.write_str("operand edge contact would produce a non-manifold result")
            }
            Self::AttributeLayerConflict => {
                f.write_str("operands register one attribute layer with different types")
            }
            Self::InvariantViolation { count } => {
                write!(
                    f,
                    "{count} internal invariant violations; boolean result withheld"
                )
            }
        }
    }
}

impl core::error::Error for BooleanError {}

/// Runs the full boolean pipeline on two meshes.
///
/// Deterministic for fixed inputs: every stage orders its work canonically
/// and predicates use exact signs for their floating-point inputs. Constructed
/// coordinates are rounded to mesh storage precision. Diagnostics accumulate
/// in `diagnostics`; unresolved classifications and invalid output surfaces
/// fail the operation without returning a mesh.
///
/// Both operands must be closed, manifold, positively oriented solids whose
/// face enumeration under `params.triangulation` tiles every face without self-contact,
/// and whose surfaces do not pass through themselves; see
/// [`super::BooleanOperandIssue`]. Finite positions, closedness, face area and
/// volume are checked everywhere. Pinched vertices and self-intersection are
/// checked only on the faces the other operand meets; elsewhere the operand is
/// trusted, and a violation there passes into the result unreported.
/// [`FaceTriangulation::Robust`] accepts
/// every planar face and is the strategy for chained modeling, whose outputs
/// carry concave faces and collinear seam vertices.
/// [`FaceTriangulation::Fan`] is cheaper but accepts only faces whose fan from
/// the first corner is a proper triangulation.
///
/// # Errors
///
/// [`BooleanError::InvalidOperand`] when an operand violates that contract;
/// [`BooleanError::SuspectPatches`] when the pipeline could not soundly
/// represent or decide every region (deferred splits, exhausted rays,
/// coplanar overlap, stored-position seam collapse, invalid output surface);
/// [`BooleanError::NonManifoldContact`] when the result touches itself along
/// an edge whose incident faces cannot be paired unambiguously into separate
/// shells (an ordinary edge contact is returned as touching shells);
/// [`BooleanError::InvariantViolation`] when any stage diagnosed an
/// internal invariant violation (always a pipeline bug, never an input
/// problem — the result is withheld rather than returned wrong);
/// [`BooleanError::OutputSurface`] when stored output geometry cannot form a
/// closed, nondegenerate solid, or crosses itself after rounding under
/// [`RoundingCrossingPolicy::Refuse`]. Selected faces that cannot be assembled into
/// a half-edge mesh for any other reason are a pipeline bug, reported as
/// [`BooleanError::InvariantViolation`] with a diagnostic.
pub fn boolean_mesh(
    mesh_a: &Mesh,
    mesh_b: &Mesh,
    op: BooleanOp,
    params: BooleanParams,
    scratch: &mut BooleanScratch,
    diagnostics: &mut BooleanDiagnostics,
) -> Result<BooleanOutput, BooleanError> {
    let strategy = params.triangulation;
    // Splitting mutates: the pipeline works on private clones.
    let invariant_baseline = diagnostics.count_of(BooleanFailureKind::InternalInvariantViolation);
    let mut split_a = mesh_a.clone();
    let mut split_b = mesh_b.clone();

    let bvh_a = BooleanBvh::build(&split_a, strategy, scratch);
    let bvh_b = BooleanBvh::build(&split_b, strategy, scratch);
    let mut pairs = Vec::new();
    bvh_a.query_overlaps(&bvh_b, scratch, &mut pairs);
    let mut segments = Vec::new();
    narrow_phase(
        &split_a,
        &split_b,
        &pairs,
        strategy,
        scratch,
        &mut segments,
        diagnostics,
    );
    // Coplanar contacts capture pre-split face polygons; this must run
    // before splitting mutates the meshes.
    let mut contacts = Vec::new();
    collect_coplanar_contacts(
        &split_a,
        &split_b,
        &pairs,
        strategy,
        scratch,
        &mut contacts,
        diagnostics,
    );
    // The faces the operands actually meet in: the region the operation
    // cuts and splits. Both stages above only read the operands.
    let mut reached: [SlotTable<()>; 2] = [SlotTable::default(), SlotTable::default()];
    for segment in &segments {
        reached[0].insert(segment.pair.a.face.index(), ());
        reached[1].insert(segment.pair.b.face.index(), ());
    }
    for contact in &contacts {
        reached[0].insert(contact.face_a.index(), ());
        reached[1].insert(contact.face_b.index(), ());
    }
    for ((side, mesh, bvh), reached) in [
        (MeshSide::A, &split_a, &bvh_a),
        (MeshSide::B, &split_b, &bvh_b),
    ]
    .into_iter()
    .zip(&reached)
    {
        validate_operand(mesh, bvh, reached, scratch, diagnostics)
            .map_err(|issue| BooleanError::InvalidOperand { side, issue })?;
    }
    let graph = build_intersection_graph(&split_a, &split_b, &segments, strategy, diagnostics);
    let outcome_a = split_mesh_along_graph(&mut split_a, &graph, MeshSide::A, diagnostics);
    let outcome_b = split_mesh_along_graph(&mut split_b, &graph, MeshSide::B, diagnostics);
    let classification = classify_patches(
        &split_a,
        &split_b,
        &graph,
        &outcome_a,
        &outcome_b,
        &contacts,
        strategy,
        scratch,
        diagnostics,
    );
    // Invariant-violation diagnostics are always bugs, never input
    // problems: a stage that recorded one has left its mesh in a state the
    // pipeline no longer vouches for, so the result is withheld even when
    // classification looks clean.
    let invariant_now = diagnostics.count_of(BooleanFailureKind::InternalInvariantViolation);
    if invariant_now > invariant_baseline {
        return Err(BooleanError::InvariantViolation {
            count: (invariant_now - invariant_baseline) as u64,
        });
    }
    let unresolved = unresolved_region_count(&outcome_a, &outcome_b, &classification);
    if unresolved > 0 {
        return Err(BooleanError::SuspectPatches { count: unresolved });
    }

    let mut stats = BooleanStats {
        segments: segments.len() as u64,
        patches: classification.patches.len() as u64,
        ..BooleanStats::default()
    };

    match stitch(
        op,
        mesh_a,
        mesh_b,
        &split_a,
        &split_b,
        &graph,
        &outcome_a,
        &outcome_b,
        &contacts,
        &classification,
        &mut stats,
    ) {
        Ok(Stitched {
            mut mesh,
            face_provenance,
            vertex_provenance,
            fresh,
            unchanged,
        }) => {
            let [unchanged_a, unchanged_b] = &unchanged;
            let unchanged = [
                UnchangedFaces {
                    bvh: &bvh_a,
                    faces: unchanged_a,
                    flipped: false,
                },
                UnchangedFaces {
                    bvh: &bvh_b,
                    faces: unchanged_b,
                    flipped: op == BooleanOp::Difference,
                },
            ];
            let crossings = check_output_surface(
                &mesh,
                &fresh,
                unchanged,
                params.rounding_crossings,
                scratch,
                diagnostics,
            )
            .map_err(|error| match error {
                BooleanError::OutputSurface(mut witness) => {
                    witness.source = face_provenance
                        .iter()
                        .find(|(face, _, _)| *face == witness.face)
                        .map(|(_, side, source)| (*side, *source));
                    BooleanError::OutputSurface(witness)
                }
                other => other,
            })?;
            stats.rounding_crossings = crossings.count;
            let rounding_crossings = crossings
                .witnesses
                .into_iter()
                .map(|crossing| BooleanRoundingCrossing {
                    faces: [
                        crossing.face,
                        match crossing.other {
                            CrossedFace::Created(face) => face,
                            // An unchanged face is its own origin.
                            CrossedFace::Unchanged(side, face) => {
                                let side = [MeshSide::A, MeshSide::B][side];
                                let output = face_provenance
                                    .iter()
                                    .find(|&&(_, s, source)| s == side && source == face)
                                    .map(|&(output, _, _)| output);
                                debug_assert!(output.is_some(), "unchanged faces keep provenance");
                                output.unwrap_or(FaceId::OUTSIDE)
                            }
                        },
                    ],
                    triangles: crossing.triangles,
                })
                .collect();
            let carried = super::attributes::carry(
                &mut mesh,
                mesh_a,
                mesh_b,
                &face_provenance,
                &vertex_provenance,
            )
            .map_err(|_| BooleanError::AttributeLayerConflict)?;
            stats.uv_unmapped_faces = carried.uv_unmapped_faces;
            stats.unpropagated_attribute_values = carried.unpropagated_attribute_values;
            Ok(BooleanOutput {
                mesh,
                face_provenance,
                vertex_provenance,
                classification,
                stats,
                rounding_crossings,
            })
        }
        Err(StitchError::NonManifoldContact) => {
            diagnostics.push(BooleanDiagnostic {
                kind: BooleanFailureKind::NonManifoldContact,
                a: None,
                b: None,
                detail: "selected shells share an edge with four incident boundary faces",
            });
            Err(BooleanError::NonManifoldContact)
        }
        Err(StitchError::RepresentationalCollapse) => {
            diagnostics.push(BooleanDiagnostic {
                kind: BooleanFailureKind::NumericalInstability,
                a: None,
                b: None,
                detail: "stored-position seam collapse would make an output edge non-manifold",
            });
            Err(BooleanError::SuspectPatches { count: 1 })
        }
        Err(StitchError::Build) => {
            diagnostics.push(BooleanDiagnostic {
                kind: BooleanFailureKind::InternalInvariantViolation,
                a: None,
                b: None,
                detail: "selected faces do not assemble into a manifold mesh",
            });
            Err(BooleanError::InvariantViolation { count: 1 })
        }
    }
}

/// Rounding during construction must not silently invalidate the solid that
/// the next Boolean receives. Check the actual stored surface before success.
///
/// Every face must be closed. Faces the operation created or re-cornered must
/// also triangulate without degenerate triangles and must not cross the rest
/// of the result; unchanged operand faces already passed operand validation.
fn check_output_surface(
    mesh: &Mesh,
    fresh: &[FaceId],
    unchanged: [UnchangedFaces<'_>; 2],
    policy: RoundingCrossingPolicy,
    scratch: &mut BooleanScratch,
    diagnostics: &mut BooleanDiagnostics,
) -> Result<Crossings, BooleanError> {
    let mut fail = |face, issue, detail| {
        diagnostics.push(BooleanDiagnostic {
            kind: BooleanFailureKind::NumericalInstability,
            a: None,
            b: None,
            detail,
        });
        Err(BooleanError::OutputSurface(output_face_witness(
            mesh, face, issue,
        )))
    };
    for face in mesh.faces() {
        if mesh
            .face_loop(face)
            .any(|edge| mesh.twin(edge).and_then(|twin| mesh.face(twin)) == Some(FaceId::OUTSIDE))
        {
            return fail(
                face,
                BooleanOutputFaceIssue::OpenBoundary,
                "assembled Boolean surface has an open boundary",
            );
        }
    }
    let stop_at_first = policy == RoundingCrossingPolicy::Refuse;
    let crossings = match check_result(mesh, fresh, unchanged, stop_at_first, scratch) {
        Ok(crossings) => crossings,
        Err((face, defect)) => {
            return fail(
                face,
                match defect {
                    FaceDefect::NoTiling => BooleanOutputFaceIssue::Triangulation,
                    FaceDefect::ZeroArea => BooleanOutputFaceIssue::ZeroAreaTriangle,
                },
                "assembled Boolean face has no nondegenerate robust triangulation",
            );
        }
    };
    let Some(first) = crossings.witnesses.first() else {
        return Ok(crossings);
    };
    // Rounding constructed seam points to stored precision can tilt nearly
    // coplanar neighbours through each other. By default the result is
    // refused here, as the next Boolean's operand validation would refuse it,
    // so the failure is attributed to the operation that produced it.
    match policy {
        RoundingCrossingPolicy::Refuse => fail(
            first.face,
            BooleanOutputFaceIssue::SelfIntersection,
            "assembled Boolean surface crosses itself after rounding",
        ),
        RoundingCrossingPolicy::Accept => {
            diagnostics.push(BooleanDiagnostic {
                kind: BooleanFailureKind::NumericalInstability,
                a: None,
                b: None,
                detail: "assembled Boolean surface crosses itself after rounding; kept by policy",
            });
            Ok(crossings)
        }
    }
}

fn output_face_witness(
    mesh: &Mesh,
    face: FaceId,
    issue: BooleanOutputFaceIssue,
) -> BooleanOutputFaceWitness {
    let mut bounds = super::Aabb::EMPTY;
    let mut corners = 0;
    let mut corner_sample = Vec::new();
    for edge in mesh.face_loop(face) {
        let position = *mesh
            .vertex_position(mesh.to_vertex(edge).expect("built corner"))
            .expect("built vertex");
        bounds.include_point(position);
        corners += 1;
        if corner_sample.len() < 16 {
            corner_sample.push(position);
        }
    }
    BooleanOutputFaceWitness {
        face,
        issue,
        corners,
        bounds,
        corner_sample,
        source: None,
    }
}

/// Counts unresolved regions conservatively without double-counting the same
/// failed cut as both a deferred face and its downstream suspect patch.
///
/// Classification normally poisons every patch adjacent to a deferred split,
/// but that reconstruction is intentionally not the safety boundary: if a
/// graph vertex materializes elsewhere, classification may not be able to
/// identify the original unsplit face. Either stage reporting uncertainty is
/// therefore sufficient to withhold geometry.
fn unresolved_region_count(
    outcome_a: &MeshSplitOutcome,
    outcome_b: &MeshSplitOutcome,
    classification: &PatchClassification,
) -> u64 {
    let deferred_faces = outcome_a
        .stats
        .deferred_faces
        .saturating_add(outcome_b.stats.deferred_faces);
    deferred_faces.max(classification.stats.suspect_patches)
}

/// Whether a classified patch is kept, and whether its faces flip.
///
/// `None` drops the patch. Boundary (coplanar contact) patches follow the
/// module-level selection table: only the A copy is ever kept, and never
/// flipped (its outward normal already matches the result).
fn selection(op: BooleanOp, mesh: MeshSide, side: PatchSide) -> Option<bool> {
    match (side, op, mesh) {
        (PatchSide::Outside, BooleanOp::Union, _)
        | (PatchSide::Outside, BooleanOp::Difference, MeshSide::A)
        | (PatchSide::Inside, BooleanOp::Intersection, _) => Some(false),
        (PatchSide::Inside, BooleanOp::Difference, MeshSide::B) => Some(true),
        (PatchSide::Boundary { opposed }, op, MeshSide::A) => {
            let keep = match op {
                BooleanOp::Union | BooleanOp::Intersection => !opposed,
                BooleanOp::Difference => opposed,
            };
            keep.then_some(false)
        }
        _ => None,
    }
}

type Provenance = Vec<(FaceId, MeshSide, FaceId)>;

/// A stitched result plus what output certification needs to know about it.
struct Stitched {
    mesh: Mesh,
    face_provenance: Provenance,
    vertex_provenance: VertexProvenance,
    /// Output faces the operation created or re-cornered.
    fresh: Vec<FaceId>,
    /// Per operand, split-mesh face slots emitted with their original
    /// corners, each with the output face it became.
    unchanged: [SlotTable<FaceId>; 2],
}
type VertexProvenance = Vec<(VertexId, MeshSide, VertexId)>;

enum StitchError {
    /// An exact edge-only operand contact, classified from source topology.
    NonManifoldContact,
    /// Stored-position seam aliases collapse a sliver and would put more than
    /// two selected faces on a neighboring output edge.
    RepresentationalCollapse,
    /// Any rebuild failure not proven to be an operand-contact limitation.
    Build,
}

#[expect(
    clippy::too_many_arguments,
    reason = "internal stage threading fixed pipeline context"
)]
fn stitch(
    op: BooleanOp,
    source_mesh_a: &Mesh,
    source_mesh_b: &Mesh,
    mesh_a: &Mesh,
    mesh_b: &Mesh,
    graph: &IntersectionGraph,
    outcome_a: &MeshSplitOutcome,
    outcome_b: &MeshSplitOutcome,
    contacts: &[CoplanarContact],
    classification: &PatchClassification,
    stats: &mut BooleanStats,
) -> Result<Stitched, StitchError> {
    // Builder positions and face loops are assembled first, so an edge-only
    // contact can be regularized before the half-edge mesh is built.
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let push_vertex = |positions: &mut Vec<[f32; 3]>, position: [f32; 3]| {
        positions.push(position);
        u32::try_from(positions.len() - 1).expect("builder vertex count fits u32")
    };

    // --- Identity-based vertex maps, seam vertices pre-welded. One connected
    // graph component can contain distinct f64 constructions that narrow to
    // one stored f32 point; those representational aliases share one builder
    // identity. Equal positions in unrelated graph components remain distinct.
    // Keyed by split-mesh vertex slot: both split meshes stay unedited here.
    let mut map_a: SlotTable<u32> = SlotTable::default();
    let mut map_b: SlotTable<u32> = SlotTable::default();
    let mut seam_builder_indices: Vec<Option<u32>> = alloc::vec![None; graph.vertices.len()];
    let representatives = canonical_seam_representatives(graph);
    let mut representative_builder_indices: Vec<Option<u32>> =
        alloc::vec![None; graph.vertices.len()];
    let mut representative_positions: Vec<Option<[f32; 3]>> =
        alloc::vec![None; graph.vertices.len()];
    let mut representative_materializations = alloc::vec![0_u32; graph.vertices.len()];
    let mut representative_has_a = alloc::vec![false; graph.vertices.len()];
    let mut representative_has_b = alloc::vec![false; graph.vertices.len()];
    for (index, &representative) in representatives.iter().enumerate() {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "graph vertex indices originate as u32"
        )]
        let graph_index = index as u32;
        let isolated_touch = graph.touch_points.binary_search(&graph_index).is_ok()
            && !graph
                .edges
                .iter()
                .any(|edge| edge.vertices.contains(&graph_index));
        if isolated_touch {
            // A point-only contact is not a seam. Welding it would join two
            // closed shells at one topology vertex and manufacture a
            // non-manifold vertex; the per-side maps below deliberately keep
            // one coincident identity in each regularized shell. Touches at
            // the endpoint of a real graph edge still belong to that edge.
            continue;
        }
        let representative = representative as usize;
        let mut materialized = false;
        if let Some(vertex) = outcome_a.graph_vertices[index]
            && let Some(&position) = mesh_a.vertex_position(vertex)
        {
            record_representative_position(&mut representative_positions[representative], position);
            representative_has_a[representative] = true;
            materialized = true;
        }
        if let Some(vertex) = outcome_b.graph_vertices[index]
            && let Some(&position) = mesh_b.vertex_position(vertex)
        {
            record_representative_position(&mut representative_positions[representative], position);
            representative_has_b[representative] = true;
            materialized = true;
        }
        if materialized {
            representative_materializations[representative] =
                representative_materializations[representative].saturating_add(1);
        }
    }
    for representative in 0..representative_positions.len() {
        let shared_across_operands =
            representative_has_a[representative] && representative_has_b[representative];
        let has_aliases = representative_materializations[representative] > 1;
        if (shared_across_operands || has_aliases)
            && let Some(position) = representative_positions[representative]
        {
            representative_builder_indices[representative] =
                Some(push_vertex(&mut positions, position));
            if shared_across_operands {
                stats.welded_vertices += 1;
            }
        }
    }
    // Every materialized vertex in an alias group maps to its survivor. A and
    // B need not materialize the same graph record: shared stored identity is
    // a property of the entire topology-scoped group.
    for (index, slot) in seam_builder_indices.iter_mut().enumerate() {
        let representative = representatives[index] as usize;
        let Some(builder_index) = representative_builder_indices[representative] else {
            continue;
        };
        let expected_position = representative_positions[representative];
        if let Some(vertex) = outcome_a.graph_vertices[index] {
            debug_assert_eq!(
                mesh_a.vertex_position(vertex).copied(),
                expected_position,
                "collapsed seam component stores one narrowed position"
            );
            map_a.insert(vertex.index(), builder_index);
        }
        if let Some(vertex) = outcome_b.graph_vertices[index] {
            debug_assert_eq!(
                mesh_b.vertex_position(vertex).copied(),
                expected_position,
                "collapsed seam component stores one narrowed position"
            );
            map_b.insert(vertex.index(), builder_index);
        }
        *slot = Some(builder_index);
    }

    // --- Kept faces in deterministic order (classification is already
    // mesh A first, patches in lowest-face order, faces ascending).
    // Captured boundary attributes re-apply after the build.
    let mut sources: Vec<(MeshSide, FaceId)> = Vec::new();
    let mut faces: Vec<(Vec<u32>, Option<u32>)> = Vec::new();
    // Whether each emitted face differs from its operand face: created by
    // the split, or carrying a vertex the operand did not have.
    let mut fresh_flags: Vec<bool> = Vec::new();
    // `(operand, split-mesh face slot, emitted face index)` of faces emitted
    // with their original corners, resolved to output faces after the build.
    let mut unchanged_rows: Vec<(usize, u32, usize)> = Vec::new();
    let mut created: [SlotTable<()>; 2] = [SlotTable::default(), SlotTable::default()];
    // Split vertices are the materialized graph vertices an operand lacks.
    let mut constructed: [SlotTable<()>; 2] = [SlotTable::default(), SlotTable::default()];
    for (slot, outcome, source) in [(0, outcome_a, source_mesh_a), (1, outcome_b, source_mesh_b)] {
        for &(new, _) in &outcome.face_origins {
            created[slot].insert(new.index(), ());
        }
        for vertex in outcome.graph_vertices.iter().flatten() {
            if source.vertex_position(*vertex).is_none() {
                constructed[slot].insert(vertex.index(), ());
            }
        }
    }
    let mut captured_attrs: Vec<(u32, u32, Option<f32>, Option<bool>)> = Vec::new();
    let mut loop_indices: Vec<u32> = Vec::new();
    for patch in &classification.patches {
        let Some(flip) = selection(op, patch.mesh, patch.side) else {
            continue;
        };
        let (mesh, map) = match patch.mesh {
            MeshSide::A => (mesh_a, &mut map_a),
            MeshSide::B => (mesh_b, &mut map_b),
        };
        let side_slot = usize::from(patch.mesh == MeshSide::B);
        for &face in &patch.faces {
            let mut fresh = created[side_slot].contains(face.index());
            let captured_attrs_start = captured_attrs.len();
            loop_indices.clear();
            for half_edge in mesh.face_loop(face) {
                let Some(vertex) = mesh.to_vertex(half_edge) else {
                    continue;
                };
                fresh |= constructed[side_slot].contains(vertex.index());
                let index = map.get_or_insert_with(vertex.index(), || {
                    let position = mesh
                        .vertex_position(vertex)
                        .copied()
                        .unwrap_or([0.0, 0.0, 0.0]);
                    push_vertex(&mut positions, position)
                });
                loop_indices.push(index);
            }
            // Capture boundary sharpness/seams for re-application (loop
            // edge k runs corner k -> corner k+1).
            let count = loop_indices.len();
            for (k, half_edge) in mesh.face_loop(face).enumerate() {
                let sharpness = mesh.edge_sharpness(half_edge).filter(|s| *s != 0.0);
                let seam = mesh.edge_seam(half_edge).filter(|s| *s);
                if sharpness.is_some() || seam.is_some() {
                    // face_loop yields the edge INTO each corner in loop
                    // order aligned with `to_vertex`; the undirected pair
                    // is (previous corner, this corner).
                    let to = loop_indices[k];
                    let from = loop_indices[(k + count - 1) % count];
                    captured_attrs.push((from, to, sharpness, seam));
                }
            }
            // Canonical seam identities can turn a formerly simple source
            // loop into a closed walk which visits the survivor more than
            // once. Split that walk at repeated survivors: each emitted loop
            // remains a simple face, while two-edge and point loops have no
            // representable area and disappear. No new diagonal is invented;
            // the cycles partition the source boundary edges. A walk that is
            // already simple is emitted from the reused buffer.
            let mut pinched_loops;
            let corner_count = loop_indices.len();
            let face_loops: &mut [Vec<u32>] = if normalize_walk(&mut loop_indices) {
                core::slice::from_mut(&mut loop_indices)
            } else {
                pinched_loops = simple_cycles(loop_indices.clone());
                &mut pinched_loops
            };
            // A walk that lost or split corners no longer has the source
            // face's corners. A reversed face keeps them, but a triangulation
            // of the reversed sequence need not mirror the source's, and on a
            // face that is not exactly planar a different diagonal is a
            // different surface; only a triangle is safe.
            fresh |= face_loops.len() != 1
                || face_loops[0].len() != corner_count
                || (flip && corner_count > 3);
            if face_loops.is_empty() {
                // The source face narrowed entirely onto a seam point or
                // segment. Its captured attributes have no surviving edge.
                captured_attrs.truncate(captured_attrs_start);
                continue;
            }
            let region = mesh
                .attrs()
                .dense(attr::FACE_REGION)
                .and_then(|layer| layer.get(face.as_id()).copied());
            for loop_indices in face_loops {
                if flip {
                    loop_indices.reverse();
                } else if !fresh {
                    // The builder starts a face at the edge from its first
                    // listed corner to the second, one corner past where
                    // the source's `to_vertex` walk began. Certification
                    // takes an unchanged face's triangles from its source,
                    // so it must come back with the same starting corner
                    // and therefore the same triangulation.
                    loop_indices.rotate_right(1);
                }
                if !fresh {
                    unchanged_rows.push((side_slot, face.index(), faces.len()));
                }
                faces.push((loop_indices.clone(), region));
                fresh_flags.push(fresh);
                // A pinched source face may become several simple output
                // faces. Repeating its source here preserves one provenance
                // row per emitted face and deterministic encounter order.
                sources.push((patch.mesh, face));
                stats.kept_faces += 1;
            }
        }
    }

    let build = |positions: &[[f32; 3]], faces: &[(Vec<u32>, Option<u32>)]| {
        let mut builder = MeshBuilder::new();
        for &position in positions {
            builder.push_vertex(position);
        }
        for (face_loop, region) in faces {
            builder.add_face_with_attrs(
                face_loop,
                &FaceBuildAttrs {
                    region: *region,
                    ..FaceBuildAttrs::default()
                },
            )?;
        }
        builder.build()
    };
    // Builder vertices that copy an earlier one to separate two shells
    // meeting along an edge; empty unless such a contact was regularized.
    let mut copies: Vec<u32> = Vec::new();
    let result = match build(&positions, &faces) {
        Ok(result) => result,
        Err(error) => {
            match classify_stitch_build_error(
                error,
                op,
                source_mesh_a,
                source_mesh_b,
                mesh_a,
                mesh_b,
                graph,
                contacts,
                classification,
                &map_a,
                &map_b,
                &seam_builder_indices,
            ) {
                StitchError::NonManifoldContact => {
                    let mut loops: Vec<Vec<u32>> = faces
                        .iter()
                        .map(|(face_loop, _)| face_loop.clone())
                        .collect();
                    let original_count = positions.len();
                    let Some(added) = separate_edge_contacts(&mut loops, &mut positions) else {
                        return Err(StitchError::NonManifoldContact);
                    };
                    debug_assert_eq!(
                        positions.len(),
                        original_count + added.len(),
                        "one appended position per copied vertex"
                    );
                    for ((face_loop, _), separated) in faces.iter_mut().zip(loops) {
                        *face_loop = separated;
                    }
                    copies = added;
                    build(&positions, &faces).map_err(|_| StitchError::NonManifoldContact)?
                }
                other => return Err(other),
            }
        }
    };
    // A seam one operand realized along existing collinear boundary
    // vertices leaves the other operand's matching face edge spanning them:
    // a T-junction, and an open boundary in the built mesh. Insert those
    // vertices into the spanning edge and rebuild.
    let result = if result
        .mesh
        .half_edges()
        .any(|half_edge| result.mesh.face(half_edge) == Some(FaceId::OUTSIDE))
    {
        let mut loops: Vec<Vec<u32>> = faces
            .iter()
            .map(|(face_loop, _)| face_loop.clone())
            .collect();
        if close_seam_t_junctions(&mut loops, &positions) {
            for (((face_loop, _), healed), fresh) in
                faces.iter_mut().zip(loops).zip(&mut fresh_flags)
            {
                // A face that gained a seam vertex is re-cornered.
                *fresh |= *face_loop != healed;
                *face_loop = healed;
            }
            build(&positions, &faces).map_err(|_| StitchError::Build)?
        } else {
            result
        }
    } else {
        result
    };
    // The vertices that copy each builder vertex; empty unless a contact
    // was regularized, so the lookups below stay allocation-free.
    let original_count = positions.len() - copies.len();
    let mut copied_by: HashMap<u32, Vec<u32>> = HashMap::new();
    for (offset, &original) in copies.iter().enumerate() {
        let copy = u32::try_from(original_count + offset).expect("builder vertex count fits u32");
        copied_by.entry(original).or_default().push(copy);
    }
    let members = |index: u32| {
        core::iter::once(index).chain(
            copied_by
                .get(&index)
                .map_or(&[][..], Vec::as_slice)
                .iter()
                .copied(),
        )
    };
    let mut mesh = result.mesh;

    // --- Compose provenance through the split stage's origin mapping.
    let origins_a: HashMap<FaceId, FaceId> = outcome_a.face_origins.iter().copied().collect();
    let origins_b: HashMap<FaceId, FaceId> = outcome_b.face_origins.iter().copied().collect();
    let face_provenance: Provenance = sources
        .iter()
        .zip(&result.face_ids)
        .map(|(&(side, face), &output)| {
            let original = match side {
                MeshSide::A => origins_a.get(&face).copied().unwrap_or(face),
                MeshSide::B => origins_b.get(&face).copied().unwrap_or(face),
            };
            (output, side, original)
        })
        .collect();

    // --- Weld-seam crease policy plus captured attribute re-application.
    let vertex_of = |index: u32| result.vertex_ids.get(index as usize).copied();
    // Edge topology stays stable while reapplying attributes. Only seam and
    // captured-attribute endpoints are ever looked up, so index just the face
    // edges between such vertices, read from the build's own per-face
    // half-edge lists, rather than building a whole-mesh adjacency index.
    // Edge attributes live on the undirected edge, so either direction of a
    // pair names the same edge.
    let mut endpoints: SlotTable<()> = SlotTable::default();
    let seam_ends = seam_builder_indices.iter().flatten().copied();
    let captured_ends = captured_attrs
        .iter()
        .flat_map(|&(from, to, _, _)| [from, to]);
    for vertex in seam_ends
        .chain(captured_ends)
        .flat_map(&members)
        .filter_map(vertex_of)
    {
        endpoints.insert(vertex.index(), ());
    }
    let edges = face_edges_between(&mesh, &result.face_edge_ids, &endpoints);
    let find_edge =
        |u: VertexId, v: VertexId| edges.get(&(u, v)).or_else(|| edges.get(&(v, u))).copied();
    // A regularized contact edge exists once per shell, between copies.
    let edges_between = |from: u32, to: u32| {
        members(from).flat_map(move |u| {
            members(to).filter_map(move |v| {
                vertex_of(u)
                    .zip(vertex_of(v))
                    .and_then(|(u, v)| find_edge(u, v))
            })
        })
    };
    // Preallocated seam points can belong exclusively to discarded patches.
    // They are not part of the result and must not inflate its bounds.
    let isolated: Vec<_> = mesh
        .vertices()
        .filter(|&v| mesh.vertex_out(v).is_none())
        .collect();
    {
        // Edge tags live in sparse layers sorted by canonical half-edge. The
        // layers start empty here, so writing in ascending edge order appends
        // instead of shifting the layer once per seam edge. A stable sort
        // keeps every edge's writes in their original order.
        let mut tags: Vec<(u32, HalfEdgeId, EdgeTag)> = Vec::new();
        let mut tag = |half_edge: HalfEdgeId, value: EdgeTag| {
            let edge = mesh.canonical_edge(half_edge).unwrap_or(half_edge);
            tags.push((edge.index(), half_edge, value));
        };
        for polyline in &graph.polylines {
            let count = polyline.vertices.len();
            let edges = if polyline.closed {
                count
            } else {
                count.saturating_sub(1)
            };
            for i in 0..edges {
                let p = polyline.vertices[i] as usize;
                let q = polyline.vertices[(i + 1) % count] as usize;
                let Some((bp, bq)) = seam_builder_indices[p].zip(seam_builder_indices[q]) else {
                    continue;
                };
                for half_edge in edges_between(bp, bq) {
                    tag(half_edge, EdgeTag::Sharpness(1.0));
                    tag(half_edge, EdgeTag::Seam(true));
                    stats.seam_edges += 1;
                }
            }
        }
        for (from, to, sharpness, seam) in captured_attrs {
            for half_edge in edges_between(from, to) {
                if let Some(sharpness) = sharpness {
                    tag(half_edge, EdgeTag::Sharpness(sharpness));
                }
                if let Some(seam) = seam {
                    tag(half_edge, EdgeTag::Seam(seam));
                }
            }
        }
        tags.sort_by_key(|&(edge, _, _)| edge);
        let mut session = mesh.edit();
        for (_, half_edge, value) in tags {
            match value {
                EdgeTag::Sharpness(sharpness) => {
                    let _ = set_edge_sharpness(&mut session, half_edge, sharpness);
                }
                EdgeTag::Seam(seam) => {
                    let _ = set_edge_seam(&mut session, half_edge, seam);
                }
            }
        }
        exedra_mesh::op::delete_vertices(&mut session, &isolated)
            .expect("newly built vertices without outgoing edges are isolated");
        #[expect(unused_must_use, reason = "discard sink output")]
        {
            session.finish();
        }
    }

    // --- Vertex provenance from the identity maps. The split meshes are
    // clones of the operands that only add vertices, so an operand vertex id
    // that is live in the operand names the same original vertex.
    let mut vertex_provenance = VertexProvenance::new();
    // A vertex split by contact regularization names its operand vertex only
    // on the copies that operand's faces use.
    let mut used_by = alloc::vec![[false; 2]; if copies.is_empty() { 0 } else { positions.len() }];
    if !copies.is_empty() {
        for ((face_loop, _), &(side, _)) in faces.iter().zip(&sources) {
            for &index in face_loop {
                used_by[index as usize][usize::from(side == MeshSide::B)] = true;
            }
        }
    }
    for (side, source, map) in [
        (MeshSide::A, source_mesh_a, &map_a),
        (MeshSide::B, source_mesh_b, &map_b),
    ] {
        for vertex in source.vertices() {
            let Some(index) = map.get(vertex.index()) else {
                continue;
            };
            let copied = copied_by.contains_key(&index);
            for member in members(index) {
                if copied && !used_by[member as usize][usize::from(side == MeshSide::B)] {
                    continue;
                }
                // `vertex_position` reads the dense layer and still answers for
                // the isolated vertices deleted above; only vertices that kept
                // an outgoing half-edge are in the output.
                if let Some(output) = vertex_of(member)
                    && mesh.vertex_out(output).is_some()
                {
                    vertex_provenance.push((output, side, vertex));
                }
            }
        }
    }

    let fresh = fresh_flags
        .iter()
        .zip(&result.face_ids)
        .filter_map(|(&fresh, &face)| fresh.then_some(face))
        .collect();
    let mut unchanged: [SlotTable<FaceId>; 2] = [SlotTable::default(), SlotTable::default()];
    for (side, slot, index) in unchanged_rows {
        if !fresh_flags[index] {
            unchanged[side].insert(slot, result.face_ids[index]);
        }
    }
    Ok(Stitched {
        mesh,
        face_provenance,
        vertex_provenance,
        fresh,
        unchanged,
    })
}

/// One edge tag write queued for the stitched output.
#[derive(Copy, Clone, Debug)]
enum EdgeTag {
    Sharpness(f32),
    Seam(bool),
}

/// Face half-edges whose two ends are both in `endpoints`, keyed by their
/// `(from, to)` vertices. `face_edge_ids` lists each face's loop in order, so
/// a half-edge starts where the previous one in its face ends.
fn face_edges_between(
    mesh: &Mesh,
    face_edge_ids: &[Vec<HalfEdgeId>],
    endpoints: &SlotTable<()>,
) -> HashMap<(VertexId, VertexId), HalfEdgeId> {
    let mut edges = HashMap::new();
    for half_edges in face_edge_ids {
        let Some(&last) = half_edges.last() else {
            continue;
        };
        let mut from = mesh.to_vertex(last);
        for &half_edge in half_edges {
            let to = mesh.to_vertex(half_edge);
            if let (Some(a), Some(b)) = (from, to)
                && endpoints.contains(a.index())
                && endpoints.contains(b.index())
            {
                edges.insert((a, b), half_edge);
            }
            from = to;
        }
    }
    edges
}

fn record_representative_position(slot: &mut Option<[f32; 3]>, position: [f32; 3]) {
    if let Some(existing) = slot {
        debug_assert_eq!(
            stored_position_key(*existing),
            stored_position_key(position),
            "one seam-identity group must store one canonical position key"
        );
    } else {
        *slot = Some(position);
    }
}

/// Lowest-index representative for every exact stored position within one
/// connected intersection-graph component.
///
/// Graph provenance intentionally keeps distinct `f64` constructions when
/// their carriers differ. Stitching cannot preserve that distinction within
/// one seam after both points narrow to the same mesh position: adjacent
/// aliases create zero-length edges, while non-adjacent aliases pinch the seam
/// ring. Scoping the coordinate key by graph connectivity retains the
/// provenance fence against unrelated coincident seams and shells.
fn canonical_seam_representatives(graph: &IntersectionGraph) -> Vec<u32> {
    let mut components: Vec<u32> = (0..graph.vertices.len())
        .map(|index| u32::try_from(index).expect("intersection graph vertex count fits u32"))
        .collect();
    for edge in &graph.edges {
        let [a, b] = edge.vertices;
        let root_a = representative(&components, a);
        let root_b = representative(&components, b);
        if root_a != root_b {
            let (survivor, alias) = (root_a.min(root_b), root_a.max(root_b));
            components[alias as usize] = survivor;
        }
    }
    for index in 0..components.len() {
        components[index] = representative(
            &components,
            u32::try_from(index).expect("intersection graph vertex count fits u32"),
        );
    }

    let mut parents: Vec<u32> = (0..graph.vertices.len())
        .map(|index| u32::try_from(index).expect("intersection graph vertex count fits u32"))
        .collect();
    let mut survivors = HashMap::<(u32, [u32; 3]), u32>::new();
    for (index, vertex) in graph.vertices.iter().enumerate() {
        let index = u32::try_from(index).expect("intersection graph vertex count fits u32");
        let key = (
            components[index as usize],
            stored_position_key(narrow(vertex.position)),
        );
        if let Some(&survivor) = survivors.get(&key) {
            parents[index as usize] = survivor;
        } else {
            survivors.insert(key, index);
        }
    }
    parents
}

/// Hashable numerical identity for a stored mesh position.
///
/// Signed zero has two IEEE bit patterns but only one geometric value. Other
/// coordinates retain their exact stored bits; tolerance welding would cross
/// the topology/provenance fence established by the intersection graph.
fn stored_position_key(position: [f32; 3]) -> [u32; 3] {
    position.map(|coordinate| {
        if coordinate == 0.0 {
            0.0_f32.to_bits()
        } else {
            coordinate.to_bits()
        }
    })
}

fn representative(parents: &[u32], mut index: u32) -> u32 {
    while parents[index as usize] != index {
        index = parents[index as usize];
    }
    index
}

/// Decomposes a closed vertex walk into simple cycles after aliases merge.
///
/// Each repeated vertex closes the suffix since its previous visit. Keeping
/// that shared vertex on the remaining prefix preserves all non-degenerate
/// source edges without manufacturing a diagonal. Cycles shorter than three
/// vertices are exact point/segment collapses and cannot be mesh faces.
fn simple_cycles(mut walk: Vec<u32>) -> Vec<Vec<u32>> {
    if normalize_walk(&mut walk) {
        return alloc::vec![walk];
    }
    if walk.len() < 3 {
        return Vec::new();
    }

    let first = walk[0];
    let mut path = alloc::vec![first];
    let mut offsets = HashMap::new();
    offsets.insert(first, 0_usize);
    let mut cycles = Vec::new();
    for vertex in walk.into_iter().skip(1).chain(core::iter::once(first)) {
        if let Some(&start) = offsets.get(&vertex) {
            let cycle = path[start..].to_vec();
            for removed in path.drain(start + 1..) {
                offsets.remove(&removed);
            }
            if cycle.len() >= 3 {
                cycles.push(cycle);
            }
        } else {
            offsets.insert(vertex, path.len());
            path.push(vertex);
        }
    }
    debug_assert_eq!(
        path,
        [first],
        "closing the walk must consume every extracted cycle"
    );
    cycles
}

/// Drops repeated consecutive identities and a closing repeat from a face
/// walk, then reports whether it is one simple loop of at least three
/// identities, which [`simple_cycles`] would return unchanged.
///
/// Nearly every stitched face is already simple. Walks up to
/// [`SHORT_WALK`] identities prove it with a pairwise scan; longer walks
/// report `false` and take the general split, which then returns them whole.
/// Normalizing twice changes nothing: after a closing repeat is popped, the
/// new last identity differs from the first because runs were collapsed.
fn normalize_walk(walk: &mut Vec<u32>) -> bool {
    walk.dedup();
    if walk.len() > 1 && walk.first() == walk.last() {
        walk.pop();
    }
    walk.len() >= 3
        && walk.len() <= SHORT_WALK
        && (1..walk.len()).all(|end| !walk[..end].contains(&walk[end]))
}

/// Longest face walk whose simplicity [`normalize_walk`] checks pairwise.
const SHORT_WALK: usize = 16;

/// Separates a geometric edge-contact refusal from a genuine stitch bug.
///
/// `MeshBuilder` only knows that four selected faces reached one output edge;
/// it cannot know why. Calling every such error an operand limitation would
/// hide classification and stitching defects. We therefore recognize the
/// narrow edge-contact case only when all of the following source facts agree:
///
/// - the failing builder edge is one intersection-graph edge;
/// - that graph edge lies on a real pre-existing mesh edge of at least one
///   operand (both operands for two solids sharing an edge; one operand when
///   its edge lies in the interior of the other's face);
/// - exactly two selected faces from each operand use it, so both sides of
///   the contact survive in each operand and the result is two regions
///   touching along the edge; and
/// - it does not bound a positive-area coplanar contact already handled by
///   the contact-selection table.
///
/// The operation does not matter: a union of solids sharing an edge and a
/// difference that cuts one region into two pieces touching along an edge
/// both put four selected faces on one edge.
///
/// Anything else remains [`StitchError::Build`], an internal invariant
/// violation.
#[expect(
    clippy::too_many_arguments,
    reason = "classification needs the stitch artifacts that prove source ownership"
)]
fn classify_stitch_build_error(
    error: BuildError,
    op: BooleanOp,
    source_mesh_a: &Mesh,
    source_mesh_b: &Mesh,
    mesh_a: &Mesh,
    mesh_b: &Mesh,
    graph: &IntersectionGraph,
    contacts: &[CoplanarContact],
    classification: &PatchClassification,
    map_a: &SlotTable<u32>,
    map_b: &SlotTable<u32>,
    seam_builder_indices: &[Option<u32>],
) -> StitchError {
    let BuildError::NonManifoldEdge { a, b, count } = error else {
        return StitchError::Build;
    };
    let output_edge = [a.min(b), a.max(b)];
    let proven_contact = 'contact: {
        let Some(graph_edge) = graph.edges.iter().find(|edge| {
            let [p, q] = edge.vertices.map(|index| index as usize);
            seam_builder_indices
                .get(p)
                .copied()
                .flatten()
                .zip(seam_builder_indices.get(q).copied().flatten())
                .is_some_and(|(u, v)| [u.min(v), u.max(v)] == output_edge)
        }) else {
            break 'contact false;
        };
        let [p, q] = graph_edge.vertices.map(|index| index as usize);
        let Some((start, end)) = graph.vertices.get(p).zip(graph.vertices.get(q)) else {
            break 'contact false;
        };
        let on_edge_a = anchors_are_one_mesh_edge(source_mesh_a, start.anchor_a, end.anchor_a);
        let on_edge_b = anchors_are_one_mesh_edge(source_mesh_b, start.anchor_b, end.anchor_b);
        if !(on_edge_a || on_edge_b) || contact_bounds_graph_edge(contacts, start, end) {
            break 'contact false;
        }

        let (faces_a, faces_b) = selected_edge_face_counts(
            output_edge,
            mesh_a,
            mesh_b,
            op,
            classification,
            map_a,
            map_b,
        );
        count == 4 && faces_a == 2 && faces_b == 2
    };
    if proven_contact {
        return StitchError::NonManifoldContact;
    }

    // Canonical seam representatives intentionally collapse graph points that
    // are distinct in f64 but identical in the stored f32 mesh. If a failed
    // edge touches a builder identity shared by several such graph points,
    // the non-manifold incidence is a representational sliver collapse—not an
    // unexplained builder invariant. Withhold the result as typed numerical
    // uncertainty; repairing the surface would require local retriangulation.
    let touches_alias = output_edge.iter().any(|&endpoint| {
        seam_builder_indices
            .iter()
            .filter(|builder| **builder == Some(endpoint))
            .take(2)
            .count()
            > 1
    });
    if count > 2 && touches_alias {
        StitchError::RepresentationalCollapse
    } else {
        StitchError::Build
    }
}

/// Returns whether two graph anchors identify the same real mesh edge.
/// `EdgeSpan` can also denote a triangulation diagonal, hence the final
/// topology lookup rather than trusting provenance shape alone.
fn anchors_are_one_mesh_edge(mesh: &Mesh, start: MeshAnchor, end: MeshAnchor) -> bool {
    let carrier = match (start, end) {
        (MeshAnchor::Vertex(a), MeshAnchor::Vertex(b)) if a != b => Some((a, b)),
        (MeshAnchor::Vertex(vertex), MeshAnchor::EdgeSpan(a, b))
        | (MeshAnchor::EdgeSpan(a, b), MeshAnchor::Vertex(vertex))
            if vertex == a || vertex == b =>
        {
            Some((a, b))
        }
        (MeshAnchor::EdgeSpan(a, b), MeshAnchor::EdgeSpan(c, d))
            if sorted_vertex_pair(a, b) == sorted_vertex_pair(c, d) =>
        {
            Some((a, b))
        }
        _ => None,
    };
    carrier.is_some_and(|(a, b)| find_half_edge(mesh, a, b).is_some())
}

fn sorted_vertex_pair(a: VertexId, b: VertexId) -> (VertexId, VertexId) {
    if a.index() <= b.index() {
        (a, b)
    } else {
        (b, a)
    }
}

/// A positive-area coplanar region adjacent to this graph edge means contact
/// selection, rather than edge-only regularization, owns the configuration.
fn contact_bounds_graph_edge(
    contacts: &[CoplanarContact],
    start: &super::graph::GraphVertex,
    end: &super::graph::GraphVertex,
) -> bool {
    contacts.iter().any(|contact| {
        start.faces_a.contains(&contact.face_a)
            && end.faces_a.contains(&contact.face_a)
            && start.faces_b.contains(&contact.face_b)
            && end.faces_b.contains(&contact.face_b)
    })
}

/// Counts selected face loops that use one builder edge, separated by source
/// operand. This recomputes only on the exceptional rebuild path, keeping the
/// ordinary stitch allocation-calm.
fn selected_edge_face_counts(
    output_edge: [u32; 2],
    mesh_a: &Mesh,
    mesh_b: &Mesh,
    op: BooleanOp,
    classification: &PatchClassification,
    map_a: &SlotTable<u32>,
    map_b: &SlotTable<u32>,
) -> (usize, usize) {
    let mut counts = [0_usize; 2];
    for patch in &classification.patches {
        if selection(op, patch.mesh, patch.side).is_none() {
            continue;
        }
        let (mesh, map, side) = match patch.mesh {
            MeshSide::A => (mesh_a, map_a, 0),
            MeshSide::B => (mesh_b, map_b, 1),
        };
        for &face in &patch.faces {
            let indices: Vec<u32> = mesh
                .face_loop(face)
                .filter_map(|half_edge| mesh.to_vertex(half_edge))
                .filter_map(|vertex| map.get(vertex.index()))
                .collect();
            if indices.len() < 2 {
                continue;
            }
            let uses_edge = (0..indices.len()).any(|index| {
                let a = indices[index];
                let b = indices[(index + 1) % indices.len()];
                [a.min(b), a.max(b)] == output_edge
            });
            if uses_edge {
                counts[side] += 1;
            }
        }
    }
    (counts[0], counts[1])
}

/// Finds a half-edge between `from` and `to` in either direction. Linear
/// scan (v1; stitching is a construction stage).
fn find_half_edge(mesh: &Mesh, from: VertexId, to: VertexId) -> Option<HalfEdgeId> {
    for face in mesh.faces() {
        for half_edge in mesh.face_loop(face) {
            let ends = (mesh.from_vertex(half_edge), mesh.to_vertex(half_edge));
            if ends == (Some(from), Some(to)) || ends == (Some(to), Some(from)) {
                return Some(half_edge);
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::super::graph::{GraphEdge, GraphVertex};
    use super::*;
    use alloc::vec;
    use exedra_mesh::op::set_face_region;

    /// Checks every face of `mesh` as freshly created output.
    fn check_whole_surface(
        mesh: &Mesh,
        diagnostics: &mut BooleanDiagnostics,
    ) -> Result<(), BooleanError> {
        check_whole_surface_under(mesh, RoundingCrossingPolicy::Refuse, diagnostics)
    }

    fn check_whole_surface_under(
        mesh: &Mesh,
        policy: RoundingCrossingPolicy,
        diagnostics: &mut BooleanDiagnostics,
    ) -> Result<(), BooleanError> {
        let bvh = BooleanBvh::new();
        let none = SlotTable::default();
        let unchanged = || UnchangedFaces {
            bvh: &bvh,
            faces: &none,
            flipped: false,
        };
        let fresh: Vec<FaceId> = mesh.faces().collect();
        check_output_surface(
            mesh,
            &fresh,
            [unchanged(), unchanged()],
            policy,
            &mut BooleanScratch::default(),
            diagnostics,
        )
        .map(|_| ())
    }

    fn graph_vertex(position: [f64; 3]) -> GraphVertex {
        GraphVertex {
            position,
            anchor_a: MeshAnchor::FaceInterior(FaceId::OUTSIDE),
            anchor_b: MeshAnchor::FaceInterior(FaceId::OUTSIDE),
            faces_a: Vec::new(),
            faces_b: Vec::new(),
        }
    }

    #[test]
    fn seam_identity_merges_non_adjacent_vertices_in_one_component() {
        // Two graph constructions can reach the same stored point through an
        // intervening edge. This also pins f64 narrowing and signed-zero
        // canonicalization: they are one identity because the connected seam
        // would otherwise revisit an indistinguishable stored vertex.
        let graph = IntersectionGraph {
            vertices: vec![
                graph_vertex([1.0, 0.0, 0.0]),
                graph_vertex([2.0, 0.0, 0.0]),
                graph_vertex([1.0 + f64::EPSILON, -0.0, 0.0]),
            ],
            edges: vec![
                GraphEdge {
                    vertices: [0, 1],
                    crossings: Vec::new(),
                },
                GraphEdge {
                    vertices: [1, 2],
                    crossings: Vec::new(),
                },
            ],
            ..IntersectionGraph::default()
        };

        assert_eq!(canonical_seam_representatives(&graph), vec![0, 1, 0]);
    }

    #[test]
    fn seam_identity_keeps_disconnected_coincident_components_distinct() {
        // Equal coordinates do not imply shared topology. Separate seam
        // components (and, by extension, separate shells) retain independent
        // identities even when their f32 positions match exactly.
        let graph = IntersectionGraph {
            vertices: vec![
                graph_vertex([0.0, 0.0, 0.0]),
                graph_vertex([1.0, 0.0, 0.0]),
                graph_vertex([0.0, 0.0, 0.0]),
                graph_vertex([-1.0, 0.0, 0.0]),
            ],
            edges: vec![
                GraphEdge {
                    vertices: [0, 1],
                    crossings: Vec::new(),
                },
                GraphEdge {
                    vertices: [2, 3],
                    crossings: Vec::new(),
                },
            ],
            ..IntersectionGraph::default()
        };

        assert_eq!(canonical_seam_representatives(&graph), vec![0, 1, 2, 3]);
    }

    #[test]
    fn alias_pinches_split_into_simple_face_cycles() {
        // Canonicalizing vertex 1 turns one source boundary into two lobes
        // which share only that survivor. Each lobe must become a simple
        // face; emitting the original walk would violate mesh invariants.
        assert_eq!(
            simple_cycles(vec![0, 1, 2, 3, 1, 4, 5]),
            vec![vec![1, 2, 3], vec![0, 1, 4, 5]]
        );
    }

    fn cube(origin: [f32; 3]) -> Mesh {
        let o = origin;
        let positions = [
            [o[0], o[1], o[2]],
            [o[0] + 1.0, o[1], o[2]],
            [o[0] + 1.0, o[1] + 1.0, o[2]],
            [o[0], o[1] + 1.0, o[2]],
            [o[0], o[1], o[2] + 1.0],
            [o[0] + 1.0, o[1], o[2] + 1.0],
            [o[0] + 1.0, o[1] + 1.0, o[2] + 1.0],
            [o[0], o[1] + 1.0, o[2] + 1.0],
        ];
        let faces: [[u32; 4]; 6] = [
            [3, 2, 1, 0],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(&face).expect("valid cube face");
        }
        builder.build().expect("valid cube").mesh
    }

    #[test]
    fn output_surface_requires_closed_nondegenerate_faces() {
        let mut diagnostics = BooleanDiagnostics::default();
        assert!(check_whole_surface(&Mesh::new(), &mut diagnostics).is_ok());
        assert!(check_whole_surface(&cube([0.0; 3]), &mut diagnostics).is_ok());
        assert!(diagnostics.is_clean());

        let mut open = MeshBuilder::new();
        for point in [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            open.push_vertex(point);
        }
        open.add_face(&[0, 1, 2]).unwrap();
        let Err(BooleanError::OutputSurface(witness)) =
            check_whole_surface(&open.build().unwrap().mesh, &mut diagnostics)
        else {
            panic!("open face must carry an output witness");
        };
        assert_eq!(witness.issue, BooleanOutputFaceIssue::OpenBoundary);
        assert_eq!(witness.corners, 3);
        assert_eq!(witness.corner_sample.len(), 3);
        assert_eq!(witness.bounds.min, [0.0, 0.0, 0.0]);
        assert_eq!(witness.bounds.max, [1.0, 1.0, 0.0]);
        assert_eq!(
            diagnostics.entries().last().unwrap().detail,
            "assembled Boolean surface has an open boundary"
        );

        let mut flat = cube([0.0; 3]);
        let vertices: Vec<_> = flat.vertices().collect();
        for vertex in vertices {
            let [x, y, _] = *flat.vertex_position(vertex).unwrap();
            exedra_mesh::op::set_vertex_position(&mut flat.edit(), vertex, [x, y, 0.0]).unwrap();
        }
        // Connectivity validation alone accepts this closed, flattened cube.
        assert!(flat.validate_deep().is_empty());
        let Err(BooleanError::OutputSurface(witness)) =
            check_whole_surface(&flat, &mut diagnostics)
        else {
            panic!("collapsed face must carry an output witness");
        };
        assert!(matches!(
            witness.issue,
            BooleanOutputFaceIssue::Triangulation | BooleanOutputFaceIssue::ZeroAreaTriangle
        ));
        assert_eq!(witness.corners, 4);
        assert_eq!(witness.corner_sample.len(), 4);
        assert_eq!(
            diagnostics.entries().last().unwrap().detail,
            "assembled Boolean face has no nondegenerate robust triangulation"
        );

        // Accepting rounding crossings accepts nothing else.
        for mesh in [open.build().unwrap().mesh, flat] {
            assert!(matches!(
                check_whole_surface_under(&mesh, RoundingCrossingPolicy::Accept, &mut diagnostics),
                Err(BooleanError::OutputSurface(_))
            ));
        }
    }

    /// A box with a twisted roof whose robust triangulation depends on the
    /// roof's starting corner, and a small box beneath the roof's middle that
    /// the roof clears along one diagonal but not the other.
    fn twisted_roof_over_post() -> Mesh {
        let eighth = 0.125;
        let mut builder = MeshBuilder::new();
        for point in [
            [-1.0, -1.0, -1.0],
            [1.0, -1.0, -1.0],
            [1.0, 1.0, -1.0],
            [-1.0, 1.0, -1.0],
            [-1.0, -1.0, 0.0],
            [1.0, -1.0, 1.0],
            [1.0, 1.0, 0.0],
            [-1.0, 1.0, 1.0],
        ] {
            builder.push_vertex(point);
        }
        for z in [0.25, 1.25] {
            for [x, y] in [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]] {
                builder.push_vertex([x * eighth, y * eighth, z]);
            }
        }
        for base in [0, 8] {
            for face in [
                [0, 3, 2, 1],
                [4, 5, 6, 7],
                [0, 1, 5, 4],
                [1, 2, 6, 5],
                [2, 3, 7, 6],
                [3, 0, 4, 7],
            ] {
                builder
                    .add_face(&face.map(|corner| base + corner))
                    .expect("valid face");
            }
        }
        builder.build().expect("two closed shells").mesh
    }

    #[test]
    fn unchanged_faces_keep_their_triangulation() {
        let roofed = twisted_roof_over_post();
        let mut diagnostics = BooleanDiagnostics::default();
        check_whole_surface(&roofed, &mut diagnostics).expect("the roof clears the post");
        // Every face of the roofed shell is carried into the result unchanged
        // (reversed in the difference). Whatever certification passes must
        // hold for the whole stored surface.
        let enclosure = exedra_testkit::box_at([4.0; 3], [0.0; 3]);
        for (a, b, op) in [
            (&roofed, &Mesh::new(), BooleanOp::Union),
            (&enclosure, &roofed, BooleanOp::Difference),
        ] {
            let result = boolean_mesh(
                a,
                b,
                op,
                BooleanParams::new(FaceTriangulation::Robust),
                &mut BooleanScratch::default(),
                &mut BooleanDiagnostics::default(),
            );
            if let Ok(output) = result {
                assert!(
                    check_whole_surface(&output.mesh, &mut BooleanDiagnostics::default()).is_ok(),
                    "{op:?}: certified result crosses itself"
                );
            }
        }
    }

    #[test]
    fn certification_finds_crossings_along_edges() {
        let crossing = super::super::validate::tests::boxes_crossing_along_edges();
        let mut diagnostics = BooleanDiagnostics::default();
        let Err(BooleanError::OutputSurface(witness)) =
            check_whole_surface(&crossing, &mut diagnostics)
        else {
            panic!("the shells cross along the walls' edges");
        };
        assert_eq!(witness.issue, BooleanOutputFaceIssue::SelfIntersection);
    }

    #[test]
    fn rounding_crossings_are_refused_unless_accepted() {
        let (a, b) = exedra_testkit::rounding_crossing_pair();
        let run = |rounding_crossings| {
            let mut diagnostics = BooleanDiagnostics::default();
            let result = boolean_mesh(
                &a,
                &b,
                BooleanOp::Difference,
                BooleanParams {
                    triangulation: FaceTriangulation::Robust,
                    rounding_crossings,
                },
                &mut BooleanScratch::default(),
                &mut diagnostics,
            );
            (result, diagnostics)
        };

        let (refused, _) = run(RoundingCrossingPolicy::Refuse);
        let Err(BooleanError::OutputSurface(witness)) = refused else {
            panic!("the rounded difference crosses itself: {refused:?}");
        };
        assert_eq!(witness.issue, BooleanOutputFaceIssue::SelfIntersection);

        let (accepted, diagnostics) = run(RoundingCrossingPolicy::Accept);
        let output = accepted.expect("crossings are kept on request");
        let count = output.stats.rounding_crossings;
        assert!(count > 0);
        assert_eq!(
            output.rounding_crossings.len() as u64,
            count.min(super::super::validate::MAX_CROSSING_WITNESSES as u64)
        );
        let faces: Vec<FaceId> = output.mesh.faces().collect();
        for crossing in &output.rounding_crossings {
            assert!(crossing.faces.iter().all(|face| faces.contains(face)));
            assert_ne!(crossing.triangles[0], crossing.triangles[1]);
        }
        assert!(
            output
                .rounding_crossings
                .iter()
                .any(|crossing| crossing.faces[0] == witness.face)
        );
        assert!(output.mesh.validate_deep().is_empty());
        assert!(output.mesh.boundary_loops().unwrap().is_empty());
        assert_eq!(
            diagnostics.entries().last().unwrap().detail,
            "assembled Boolean surface crosses itself after rounding; kept by policy"
        );

        // A result without crossings is unaffected by the policy.
        let mut diagnostics = BooleanDiagnostics::default();
        let clean = boolean_mesh(
            &a,
            &b,
            BooleanOp::Intersection,
            BooleanParams {
                triangulation: FaceTriangulation::Robust,
                rounding_crossings: RoundingCrossingPolicy::Accept,
            },
            &mut BooleanScratch::default(),
            &mut diagnostics,
        )
        .expect("the intersection does not cross itself");
        assert_eq!(clean.stats.rounding_crossings, 0);
        assert!(clean.rounding_crossings.is_empty());
    }

    #[test]
    fn accepted_crossings_are_rechecked_only_where_a_later_cut_reaches() {
        let (a, b) = exedra_testkit::rounding_crossing_pair();
        let accept = BooleanParams {
            triangulation: FaceTriangulation::Robust,
            rounding_crossings: RoundingCrossingPolicy::Accept,
        };
        let accepted = boolean_mesh(
            &a,
            &b,
            BooleanOp::Difference,
            accept,
            &mut BooleanScratch::default(),
            &mut BooleanDiagnostics::default(),
        )
        .expect("crossings are kept on request");
        let run = |tool: &Mesh, params| {
            boolean_mesh(
                &accepted.mesh,
                tool,
                BooleanOp::Union,
                params,
                &mut BooleanScratch::default(),
                &mut BooleanDiagnostics::default(),
            )
        };

        // A tool whose face plane passes through a witnessed crossing reaches
        // it, and the crossing is refused as an operand defect under either
        // policy.
        let [corners, _] = accepted.rounding_crossings[0].triangles;
        let centroid: [f32; 3] = core::array::from_fn(|axis| {
            corners.iter().map(|corner| corner[axis]).sum::<f32>() / 3.0
        });
        let half = 0.01;
        let reaching = exedra_testkit::box_at(
            [2.0 * half; 3],
            [centroid[0] + half, centroid[1], centroid[2]],
        );
        for params in [BooleanParams::new(FaceTriangulation::Robust), accept] {
            let result = run(&reaching, params);
            assert!(
                matches!(
                    result,
                    Err(BooleanError::InvalidOperand {
                        side: MeshSide::A,
                        issue: super::super::BooleanOperandIssue::SelfIntersection { .. },
                    })
                ),
                "{params:?}: {:?}",
                result.map(|output| output.stats)
            );
        }

        // Validation covers the region the operation works in, not the
        // whole operand: a tool far from the crossing carries it through, and
        // the certificate covers only the faces that operation created. This
        // pins the documented scope of `RoundingCrossingPolicy::Accept`.
        let far = exedra_testkit::box_at([1.0; 3], [100.0; 3]);
        for tool in [Mesh::new(), far] {
            let output = run(&tool, BooleanParams::new(FaceTriangulation::Robust))
                .expect("the crossing is outside this operation's region");
            assert_eq!(output.stats.rounding_crossings, 0);
        }
    }

    fn translated_sphere(x: f32, lat_segments: usize, lon_segments: usize) -> Mesh {
        let mut builder = MeshBuilder::new();
        builder.push_vertex([x, 1.0, 0.0]);
        for lat in 1..=lat_segments {
            let phi = (lat as f32) * core::f32::consts::PI / ((lat_segments + 1) as f32);
            let (sin_phi, cos_phi) = fixture_sin_cos(phi);
            for lon in 0..lon_segments {
                let theta = (lon as f32) * core::f32::consts::TAU / (lon_segments as f32);
                let (sin_theta, cos_theta) = fixture_sin_cos(theta);
                builder.push_vertex([x + sin_phi * cos_theta, cos_phi, sin_phi * sin_theta]);
            }
        }
        let bottom = 1 + lat_segments * lon_segments;
        builder.push_vertex([x, -1.0, 0.0]);

        let index = |value: usize| u32::try_from(value).expect("small sphere fixture");
        let ring_start = |ring: usize| 1 + ring * lon_segments;
        for lon in 0..lon_segments {
            let current = ring_start(0) + lon;
            let next = ring_start(0) + ((lon + 1) % lon_segments);
            builder
                .add_face(&[0, index(next), index(current)])
                .expect("valid top fan triangle");
        }
        for band in 0..lat_segments - 1 {
            let upper = ring_start(band);
            let lower = ring_start(band + 1);
            for lon in 0..lon_segments {
                let next = (lon + 1) % lon_segments;
                builder
                    .add_face(&[
                        index(upper + lon),
                        index(upper + next),
                        index(lower + next),
                        index(lower + lon),
                    ])
                    .expect("valid sphere band quad");
            }
        }
        let last_ring = ring_start(lat_segments - 1);
        for lon in 0..lon_segments {
            let current = last_ring + lon;
            let next = last_ring + ((lon + 1) % lon_segments);
            builder
                .add_face(&[index(bottom), index(current), index(next)])
                .expect("valid bottom fan triangle");
        }
        builder.build().expect("valid sphere fixture").mesh
    }

    fn fixture_sin_cos(angle: f32) -> (f32, f32) {
        // `--all-features` enables both math backends; the crate's math
        // helpers prefer libm then, so this input mesh has the same
        // coordinates on every CI host instead of inheriting libc drift.
        use crate::math::FloatExt as _;
        (angle.sin_ext(), angle.cos_ext())
    }

    fn sphere_boolean(
        offset: f32,
        lat_segments: usize,
        lon_segments: usize,
        op: BooleanOp,
        strategy: FaceTriangulation,
        reverse: bool,
    ) -> BooleanOutput {
        let sphere_a = translated_sphere(-offset, lat_segments, lon_segments);
        let sphere_b = translated_sphere(offset, lat_segments, lon_segments);
        let (left, right) = if reverse {
            (&sphere_b, &sphere_a)
        } else {
            (&sphere_a, &sphere_b)
        };
        let mut scratch = BooleanScratch::new();
        let mut diagnostics = BooleanDiagnostics::default();
        let result = boolean_mesh(
            left,
            right,
            op,
            BooleanParams::new(strategy),
            &mut scratch,
            &mut diagnostics,
        );
        assert!(
            result.is_ok(),
            "offset={offset} lat={lat_segments} lon={lon_segments} op={op:?} strategy={strategy:?} reverse={reverse}: {result:?}; diagnostics: {:#?}",
            diagnostics.entries()
        );
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let output = result.expect("checked above");
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        assert_closed(&output.mesh);
        assert_eq!(output.face_provenance.len(), output.mesh.faces().count());
        output
    }

    fn mesh_bounds(mesh: &Mesh) -> super::super::Aabb {
        let points: Vec<_> = mesh
            .vertices()
            .filter_map(|vertex| mesh.vertex_position(vertex).copied())
            .collect();
        super::super::Aabb::from_points(&points)
    }

    fn mesh_snapshot(mesh: &Mesh) -> (Vec<Vec<u32>>, Vec<[u32; 3]>) {
        let faces = mesh
            .faces()
            .map(|face| {
                mesh.face_loop(face)
                    .filter_map(|half_edge| mesh.to_vertex(half_edge))
                    .map(VertexId::index)
                    .collect()
            })
            .collect();
        let positions = mesh
            .vertices()
            .filter_map(|vertex| mesh.vertex_position(vertex))
            .map(|position| position.map(f32::to_bits))
            .collect();
        (faces, positions)
    }

    #[test]
    fn intersecting_curved_closed_meshes_produce_a_closed_lens() {
        // Two overlapping faceted spheres exercise a closed intersection
        // curve spread across many non-coplanar faces. Every per-face chain
        // must connect back to that face's boundary before it can be split.
        // The faceted volume and bounds pin the resulting lens within the
        // input's f32 rounding band, while the analytic sphere lens supplies
        // an independent upper bound.
        let output = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Intersection,
            FaceTriangulation::Robust,
            false,
        );
        let bounds = mesh_bounds(&output.mesh);
        let expected = super::super::Aabb {
            min: [-0.184_807_78, -0.578_686, -0.541_262_45],
            max: [0.184_807_78, 0.578_686, 0.541_262_45],
        };
        for (actual, expected) in bounds
            .min
            .into_iter()
            .chain(bounds.max)
            .zip(expected.min.into_iter().chain(expected.max))
        {
            assert!((actual - expected).abs() < 1.0e-6, "bounds: {bounds:?}");
        }
        let volume = signed_volume(&output.mesh);
        assert!(
            (volume - 0.184_362_121_654_038_54).abs() < 1.0e-8,
            "faceted lens volume: {volume}"
        );
        let center_distance = 1.6_f64;
        let analytic_lens =
            core::f64::consts::PI * (4.0 + center_distance) * (2.0 - center_distance).powi(2)
                / 12.0;
        assert!(volume > 0.0 && volume < analytic_lens);
        assert_eq!(euler_characteristic(&output.mesh), 2);
    }

    #[test]
    fn curved_intersections_cover_offsets_resolutions_and_triangulations() {
        // The incidence repair is not tied to one tessellation: coarse and
        // denser surfaces, deeper and near-tangent overlaps, and both public
        // face-triangulation strategies must all produce closed lenses.
        for (lat_segments, lon_segments) in [(4, 8), (6, 12), (8, 16)] {
            for offset in [0.6, 0.8, 0.9] {
                for strategy in [FaceTriangulation::Fan, FaceTriangulation::Robust] {
                    let output = sphere_boolean(
                        offset,
                        lat_segments,
                        lon_segments,
                        BooleanOp::Intersection,
                        strategy,
                        false,
                    );
                    assert!(signed_volume(&output.mesh) > 0.0);
                    assert_eq!(euler_characteristic(&output.mesh), 2);
                }
            }
        }
    }

    #[test]
    fn curved_intersection_is_deterministic_and_order_symmetric() {
        // Repeating identical input must be bit-identical. Swapping operands
        // may change face order and provenance ownership, but not the lens's
        // bounds, volume, or topology.
        let first = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Intersection,
            FaceTriangulation::Robust,
            false,
        );
        let repeated = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Intersection,
            FaceTriangulation::Robust,
            false,
        );
        let reversed = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Intersection,
            FaceTriangulation::Robust,
            true,
        );

        assert_eq!(mesh_snapshot(&first.mesh), mesh_snapshot(&repeated.mesh));
        assert_eq!(first.face_provenance, repeated.face_provenance);
        assert_eq!(first.stats, repeated.stats);
        assert_eq!(mesh_bounds(&first.mesh), mesh_bounds(&reversed.mesh));
        assert!((signed_volume(&first.mesh) - signed_volume(&reversed.mesh)).abs() < 1.0e-12);
        assert_eq!(euler_characteristic(&reversed.mesh), 2);
    }

    #[test]
    fn curved_boolean_volumes_obey_set_identities() {
        // Union, intersection, and both differences exercise the same seam
        // graph with different patch selections. Their volumes must satisfy
        // inclusion-exclusion for the two source polyhedra.
        let sphere_a = translated_sphere(-0.8, 8, 16);
        let sphere_b = translated_sphere(0.8, 8, 16);
        let intersection = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Intersection,
            FaceTriangulation::Robust,
            false,
        );
        let union = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Union,
            FaceTriangulation::Robust,
            false,
        );
        let difference_a = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Difference,
            FaceTriangulation::Robust,
            false,
        );
        let difference_b = sphere_boolean(
            0.8,
            8,
            16,
            BooleanOp::Difference,
            FaceTriangulation::Robust,
            true,
        );
        let (volume_a, volume_b) = (signed_volume(&sphere_a), signed_volume(&sphere_b));
        let intersection_volume = signed_volume(&intersection.mesh);

        assert!(
            (signed_volume(&union.mesh) + intersection_volume - volume_a - volume_b).abs() < 1.0e-6
        );
        assert!(
            (signed_volume(&difference_a.mesh) + intersection_volume - volume_a).abs() < 1.0e-6
        );
        assert!(
            (signed_volume(&difference_b.mesh) + intersection_volume - volume_b).abs() < 1.0e-6
        );
    }

    fn signed_volume(mesh: &Mesh) -> f64 {
        let mut volume = 0.0;
        for face in mesh.faces() {
            let corners: Vec<[f64; 3]> = mesh
                .face_loop(face)
                .filter_map(|he| mesh.to_vertex(he))
                .filter_map(|v| mesh.vertex_position(v))
                .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
                .collect();
            for i in 1..corners.len().saturating_sub(1) {
                let (a, b, c) = (corners[0], corners[i], corners[i + 1]);
                volume += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        volume / 6.0
    }

    fn zero_area_faces(mesh: &Mesh) -> Vec<(FaceId, Vec<[f32; 3]>)> {
        mesh.faces()
            .filter_map(|face| {
                let points: Vec<[f32; 3]> = mesh
                    .face_loop(face)
                    .filter_map(|half_edge| mesh.to_vertex(half_edge))
                    .filter_map(|vertex| mesh.vertex_position(vertex).copied())
                    .collect();
                let has_area = (1..points.len().saturating_sub(1)).any(|index| {
                    let a = points[0];
                    let b = points[index];
                    let c = points[index + 1];
                    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                    let cross = [
                        ab[1] * ac[2] - ab[2] * ac[1],
                        ab[2] * ac[0] - ab[0] * ac[2],
                        ab[0] * ac[1] - ab[1] * ac[0],
                    ];
                    cross != [0.0; 3]
                });
                (!has_area).then_some((face, points))
            })
            .collect()
    }

    fn run(op: BooleanOp) -> (BooleanOutput, BooleanDiagnostics) {
        let mut mesh_a = cube([0.0, 0.0, 0.0]);
        let mesh_b = cube([0.5, 0.5, 0.5]);
        // Distinct regions on A so survival is observable.
        {
            let mut session = mesh_a.edit();
            let faces: Vec<FaceId> = session.mesh().faces().collect();
            for (index, face) in faces.into_iter().enumerate() {
                let region = u32::try_from(index).expect("small") + 10;
                set_face_region(&mut session, face, region).expect("live face");
            }
            #[expect(unused_must_use, reason = "discard sink output")]
            {
                session.finish();
            }
        }
        let mut scratch = BooleanScratch::new();
        let mut diagnostics = BooleanDiagnostics::default();
        let output = boolean_mesh(
            &mesh_a,
            &mesh_b,
            op,
            BooleanParams::new(FaceTriangulation::Fan),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("two-cube boolean succeeds");
        (output, diagnostics)
    }

    #[test]
    fn union_is_watertight_with_correct_volume() {
        let (output, diagnostics) = run(BooleanOp::Union);
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        // V = 1 + 1 - 0.125.
        let volume = signed_volume(&output.mesh);
        assert!((volume - 1.875).abs() < 1e-6, "union volume {volume}");
        assert!(output.stats.seam_edges >= 6, "hexagonal seam tagged");
    }

    #[test]
    fn intersection_is_watertight_with_correct_volume() {
        let (output, _) = run(BooleanOp::Intersection);
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        let volume = signed_volume(&output.mesh);
        assert!(
            (volume - 0.125).abs() < 1e-6,
            "intersection volume {volume}"
        );
    }

    #[test]
    fn difference_flips_b_and_has_correct_volume() {
        let (output, _) = run(BooleanOp::Difference);
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        // V = 1 - 0.125; positive volume proves B's kept faces flipped.
        let volume = signed_volume(&output.mesh);
        assert!((volume - 0.875).abs() < 1e-6, "difference volume {volume}");
    }

    #[test]
    fn provenance_covers_every_output_face_and_regions_survive() {
        let (output, _) = run(BooleanOp::Union);
        assert_eq!(
            output.face_provenance.len(),
            output.mesh.faces().count(),
            "every output face is attributed"
        );
        // A-side output faces carry their original faces' regions (>= 10).
        let regions = output
            .mesh
            .attrs()
            .dense(attr::FACE_REGION)
            .expect("region layer");
        let mut a_faces = 0;
        for &(face, side, original) in &output.face_provenance {
            if side == MeshSide::A {
                let region = regions.get(face.as_id()).copied().expect("region value");
                assert_eq!(
                    region,
                    10 + original.index(),
                    "region must trace to the original face"
                );
                a_faces += 1;
            }
        }
        assert!(a_faces > 0);
        // Originals are pre-split faces: indices within the original six.
        for &(_, _, original) in &output.face_provenance {
            assert!(original.index() < 6, "original {original:?} is pre-split");
        }
    }

    #[test]
    fn seam_edges_are_tagged_sharp_and_seam() {
        let (output, _) = run(BooleanOp::Union);
        let mesh = &output.mesh;
        let mut tagged = 0;
        for face in mesh.faces() {
            for half_edge in mesh.face_loop(face) {
                if mesh.edge_sharpness(half_edge).unwrap_or(0.0) > 0.5
                    && mesh.edge_seam(half_edge) == Some(true)
                {
                    tagged += 1;
                }
            }
        }
        // Each seam edge is visited from both adjacent faces.
        assert!(tagged >= 12, "seam edges tagged sharp+seam, got {tagged}");
    }

    #[test]
    fn boolean_is_deterministic() {
        let (first, _) = run(BooleanOp::Difference);
        let (second, _) = run(BooleanOp::Difference);
        assert_eq!(first.face_provenance, second.face_provenance);
        assert_eq!(first.stats, second.stats);
        let snapshot = |mesh: &Mesh| {
            let faces: Vec<Vec<u32>> = mesh
                .faces()
                .map(|face| {
                    mesh.face_loop(face)
                        .filter_map(|he| mesh.to_vertex(he))
                        .map(|v| v.index())
                        .collect()
                })
                .collect();
            let positions: Vec<[u32; 3]> = mesh
                .vertices()
                .filter_map(|v| mesh.vertex_position(v))
                .map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()])
                .collect();
            (faces, positions)
        };
        assert_eq!(snapshot(&first.mesh), snapshot(&second.mesh));
    }

    /// Builds an axis-aligned box mesh spanning `min..max` (same face
    /// order as `cube`: -z, +z, -y, +x, +y, -x).
    fn box_mesh(min: [f32; 3], max: [f32; 3]) -> Mesh {
        let positions = [
            [min[0], min[1], min[2]],
            [max[0], min[1], min[2]],
            [max[0], max[1], min[2]],
            [min[0], max[1], min[2]],
            [min[0], min[1], max[2]],
            [max[0], min[1], max[2]],
            [max[0], max[1], max[2]],
            [min[0], max[1], max[2]],
        ];
        let faces: [[u32; 4]; 6] = [
            [3, 2, 1, 0],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(&face).expect("valid box face");
        }
        builder.build().expect("valid box").mesh
    }

    /// Builds the same geometry with the wall-first face order emitted by
    /// `exedra_constructive`'s rectangle extrusion. Face order changes stable
    /// face IDs and therefore deterministic graph labels, so it is part of
    /// this fixture even though the solid is geometrically identical.
    fn extruded_box_mesh(min: [f32; 3], max: [f32; 3]) -> Mesh {
        let positions = [
            [min[0], min[1], min[2]],
            [max[0], min[1], min[2]],
            [max[0], max[1], min[2]],
            [min[0], max[1], min[2]],
            [min[0], min[1], max[2]],
            [max[0], min[1], max[2]],
            [max[0], max[1], max[2]],
            [min[0], max[1], max[2]],
        ];
        let faces: [[u32; 4]; 6] = [
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
            [3, 2, 1, 0],
            [4, 5, 6, 7],
        ];
        let mut builder = MeshBuilder::new();
        for position in positions {
            builder.push_vertex(position);
        }
        for face in faces {
            builder.add_face(&face).expect("valid box face");
        }
        builder.build().expect("valid box").mesh
    }

    fn run_boolean(
        mesh_a: &Mesh,
        mesh_b: &Mesh,
        op: BooleanOp,
    ) -> Result<(BooleanOutput, BooleanDiagnostics), (BooleanError, BooleanDiagnostics)> {
        let mut scratch = BooleanScratch::new();
        let mut diagnostics = BooleanDiagnostics::default();
        match boolean_mesh(
            mesh_a,
            mesh_b,
            op,
            BooleanParams::new(FaceTriangulation::Fan),
            &mut scratch,
            &mut diagnostics,
        ) {
            Ok(output) => Ok((output, diagnostics)),
            Err(error) => Err((error, diagnostics)),
        }
    }

    #[test]
    fn union_of_touching_boxes_removes_the_shared_wall() {
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]);
        let (output, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Union).expect("touching union succeeds");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        let volume = signed_volume(&output.mesh);
        assert!((volume - 2.0).abs() < 1e-6, "union volume {volume}");
        assert_eq!(
            output.mesh.faces().count(),
            10,
            "five faces per box; both wall copies annihilate"
        );
        // The shared wall (A face 3 = +x, B face 5 = -x) is gone.
        assert!(!output.face_provenance.iter().any(|&(_, side, original)| {
            (side == MeshSide::A && original.index() == 3)
                || (side == MeshSide::B && original.index() == 5)
        }));
        // Both contact patches classified as opposed boundary regions.
        for side in [MeshSide::A, MeshSide::B] {
            assert!(
                output
                    .classification
                    .of(side)
                    .any(|p| p.side == PatchSide::Boundary { opposed: true }),
                "{side:?} carries an opposed contact patch"
            );
        }
        // The contact outline is a tagged seam of the merged solid.
        assert!(output.stats.seam_edges >= 4, "{:?}", output.stats);
    }

    #[test]
    fn shared_edge_union_returns_two_touching_shells() {
        // Two otherwise-disjoint boxes share exactly one vertical edge. The
        // regularized union is both boxes, touching along that edge; each
        // shell keeps its own copy of it so the half-edge result is manifold.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 1.0, 0.0], [2.0, 2.0, 1.0]);
        let (output, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Union).expect("regularized union");

        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        assert_eq!(output.mesh.faces().count(), 12);
        assert_eq!(super::super::regularize::shell_count(&output.mesh), 2);
        assert!((signed_volume(&output.mesh) - 2.0).abs() < 1e-6);
        // The contact edge is a seam on both shells.
        assert_eq!(output.stats.seam_edges, 2);
        // Each contact-edge copy names its own operand's vertices.
        for &(vertex, side, source) in &output.vertex_provenance {
            let mesh = match side {
                MeshSide::A => &mesh_a,
                MeshSide::B => &mesh_b,
            };
            assert_eq!(
                output.mesh.vertex_position(vertex),
                mesh.vertex_position(source)
            );
        }
        assert_eq!(output.vertex_provenance.len(), 16);

        // The touching shells are themselves a valid operand.
        let cutter = box_mesh([0.5, 0.5, 0.25], [1.5, 1.5, 0.75]);
        let (chained, diagnostics) = run_boolean(&output.mesh, &cutter, BooleanOp::Difference)
            .expect("touching shells are a valid operand");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(chained.mesh.validate_deep().is_empty());
        assert!((signed_volume(&chained.mesh) - 1.75).abs() < 1e-6);
    }

    #[test]
    fn unproven_non_manifold_rebuild_error_remains_internal() {
        // The contact classifier must not launder an arbitrary builder error
        // into a supported geometric refusal. Without graph/source evidence,
        // the same low-level shape remains an internal stitch failure.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([0.5, 0.5, 0.5], [1.5, 1.5, 1.5]);
        let build = BuildError::NonManifoldEdge {
            a: 0,
            b: 1,
            count: 4,
        };
        let classified = classify_stitch_build_error(
            build,
            BooleanOp::Union,
            &mesh_a,
            &mesh_b,
            &mesh_a,
            &mesh_b,
            &IntersectionGraph::default(),
            &[],
            &PatchClassification::default(),
            &SlotTable::default(),
            &SlotTable::default(),
            &[],
        );

        assert!(matches!(classified, StitchError::Build));
    }

    #[test]
    fn non_manifold_edge_touching_a_seam_alias_is_typed_numerical_uncertainty() {
        // Builder vertex 0 represents two graph vertices after f64-to-f32 seam
        // canonicalization. A four-face edge incident to that identity is a
        // known representational collapse, not an unexplained builder fault.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([0.5, 0.5, 0.5], [1.5, 1.5, 1.5]);
        let classified = classify_stitch_build_error(
            BuildError::NonManifoldEdge {
                a: 0,
                b: 1,
                count: 4,
            },
            BooleanOp::Intersection,
            &mesh_a,
            &mesh_b,
            &mesh_a,
            &mesh_b,
            &IntersectionGraph::default(),
            &[],
            &PatchClassification::default(),
            &SlotTable::default(),
            &SlotTable::default(),
            &[Some(0), Some(0), Some(1)],
        );

        assert!(matches!(classified, StitchError::RepresentationalCollapse));
    }

    #[test]
    fn shared_edge_non_union_ops_keep_their_regularized_volumes() {
        // Edge-only contact between otherwise disjoint solids has no common
        // volume: Intersection is empty and Difference leaves A intact, so
        // neither result touches itself along the edge. Union would retain
        // all four incident faces there and is refused; a result edge contact
        // is refused for any operation that produces one.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 1.0, 0.0], [2.0, 2.0, 1.0]);

        let (intersection, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Intersection).expect("empty intersection");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert_eq!(intersection.mesh.faces().count(), 0);

        let (difference, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Difference).expect("unchanged difference");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(difference.mesh.validate_deep().is_empty());
        assert!((signed_volume(&difference.mesh) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn shared_vertex_union_preserves_two_regularized_shells() {
        // A point contact has zero volume and needs no welded topology. Keeping
        // shell-local vertex identities yields two valid closed components
        // instead of creating a non-manifold vertex in one shell complex.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 1.0, 1.0], [2.0, 2.0, 2.0]);
        let (output, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Union).expect("point contact regularizes");

        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        assert_eq!(output.mesh.faces().count(), 12, "both cube shells survive");
        assert_eq!(
            output
                .mesh
                .vertices()
                .filter(|&vertex| output.mesh.vertex_position(vertex) == Some(&[1.0, 1.0, 1.0]))
                .count(),
            2,
            "the coincident point retains one identity per closed shell"
        );
    }

    #[test]
    fn union_with_partial_face_overlap_is_watertight() {
        // B's smaller wall sits flush on a quadrant of A's wall, sharing
        // part of the wall's boundary (within the v1 splitting envelope).
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 0.0, 0.0], [2.0, 0.5, 0.5]);
        let (output, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Union).expect("partial-overlap union");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        let volume = signed_volume(&output.mesh);
        assert!((volume - 1.25).abs() < 1e-6, "union volume {volume}");
    }

    #[test]
    fn union_with_centered_partial_face_overlap_is_watertight() {
        // A's bottom face is centered within B's top face along X while
        // sharing its full Y span. The two interior contact-boundary edges
        // must separate the shared wall from the exterior surface patch.
        let mesh_a = box_mesh([2.4, -0.1, 1.8], [3.6, 0.7, 3.2]);
        let mesh_b = box_mesh([2.2, -0.1, 1.6], [3.8, 0.7, 1.8]);
        let (output, diagnostics) = run_boolean(&mesh_a, &mesh_b, BooleanOp::Union)
            .expect("centered partial-overlap union");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        let volume = signed_volume(&output.mesh);
        assert!((volume - 1.6).abs() < 1e-5, "union volume {volume}");
    }

    #[test]
    fn panel_wall_union_remains_valid_boolean_input() {
        let run_boolean = |a: &Mesh, b: &Mesh, op| {
            let mut diagnostics = BooleanDiagnostics::default();
            boolean_mesh(
                a,
                b,
                op,
                BooleanParams::new(FaceTriangulation::Robust),
                &mut BooleanScratch::new(),
                &mut diagnostics,
            )
            .map(|output| (output, diagnostics))
        };
        let right = box_mesh([0.582, 0.0, 0.018], [0.6, 0.56, 0.702]);
        let back = box_mesh([0.0, 0.552, 0.018], [0.6, 0.56, 0.702]);
        let (output, diagnostics) = run_boolean(&right, &back, BooleanOp::Union).unwrap();
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let zero = zero_area_faces(&output.mesh);
        assert!(zero.is_empty(), "{zero:?}");
        let shelf = extruded_box_mesh([0.0, 0.0, 0.351], [0.6, 0.56, 0.369]);
        let result = run_boolean(&shelf, &output.mesh, BooleanOp::Difference);
        assert!(result.is_ok(), "{result:?}");
        assert_closed(&result.unwrap().0.mesh);

        // A later contact can span collinear corners left by an earlier cut.
        // It must not manufacture a zero-area face along that boundary.
        let touch = box_mesh([0.0, 0.56, 0.018], [0.6, 0.568, 0.702]);
        let left = box_mesh([0.0, 0.0, 0.018], [0.018, 0.56, 0.702]);
        let mut remainder = shelf;
        for cutter in [&right, &touch, &left] {
            let (next, diagnostics) =
                run_boolean(&remainder, cutter, BooleanOp::Difference).unwrap();
            assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
            assert_closed(&next.mesh);
            assert!(zero_area_faces(&next.mesh).is_empty());
            remainder = next.mesh;
        }
        assert!((signed_volume(&remainder) - 0.564 * 0.56 * 0.018).abs() < 1e-8);
    }

    #[test]
    fn difference_output_is_valid_input_to_another_boolean() {
        // Pins the first stage of a chained difference. A drilled cap may
        // retain collinear seam labels, but it must not emit zero-area faces
        // that the next narrow phase can only reject as degenerate input.
        let host = extruded_box_mesh([0.0, 0.0, 0.0], [6.0, 0.6, 4.0]);
        let cutter = extruded_box_mesh([2.4, -0.1, 1.8], [3.6, 0.7, 3.2]);
        let (output, diagnostics) =
            run_boolean(&host, &cutter, BooleanOp::Difference).expect("first difference");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let zero_area = zero_area_faces(&output.mesh);
        assert!(
            zero_area.is_empty(),
            "zero-area output faces: {zero_area:?}"
        );

        // The follow-up cutter meets the first cut exactly at z=1.8. This
        // exercises the downstream operation as well as inspecting its input.
        let flush_cutter = extruded_box_mesh([2.2, -0.1, 1.6], [3.8, 0.7, 1.8]);
        let (chained, diagnostics) =
            run_boolean(&output.mesh, &flush_cutter, BooleanOp::Difference).unwrap_or_else(
                |(error, diagnostics)| panic!("{error:?}: {:?}", diagnostics.entries()),
            );
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(chained.mesh.validate_deep().is_empty());
    }

    #[test]
    fn chained_flush_cutters_are_order_independent() {
        // The shallow cutter creates a cap that the taller cutter opens on
        // the next step. Reversing the original regression order must retain
        // the same connected void instead of leaving a dangling graph chain.
        let host = extruded_box_mesh([0.0, 0.0, 0.0], [6.0, 0.6, 4.0]);
        let shallow = extruded_box_mesh([2.2, -0.1, 1.6], [3.8, 0.7, 1.8]);
        let (first, diagnostics) =
            run_boolean(&host, &shallow, BooleanOp::Difference).expect("first difference");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());

        let tall = extruded_box_mesh([2.4, -0.1, 1.8], [3.6, 0.7, 3.2]);
        let (output, diagnostics) = run_boolean(&first.mesh, &tall, BooleanOp::Difference)
            .unwrap_or_else(|(error, diagnostics)| {
                panic!("{error:?}: {:?}", diagnostics.entries())
            });
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        let volume = signed_volume(&output.mesh);
        assert!((volume - 13.2).abs() < 1e-5, "difference volume {volume}");
    }

    #[test]
    fn union_of_interpenetrating_aligned_boxes_is_watertight() {
        // Pins the n-ary cutter fold: the short box overlaps the bottom of
        // the tall box, so their coplanar side contacts meet transversal cut
        // chains without corrupting the OUTSIDE half-edge cycle.
        let tall = extruded_box_mesh([2.4, -0.1, 1.8], [3.6, 0.7, 3.2]);
        let short = extruded_box_mesh([2.2, -0.1, 1.6], [3.8, 0.7, 2.0]);
        let (output, diagnostics) =
            run_boolean(&tall, &short, BooleanOp::Union).expect("overlapping cutter union");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        let volume = signed_volume(&output.mesh);
        assert!((volume - 1.664).abs() < 1e-5, "union volume {volume}");
    }

    #[test]
    fn difference_drills_four_disconnected_box_cutters() {
        // Four disjoint cutter components create four cap holes in one pass;
        // every hole boundary must survive triangulation and stitch into one
        // watertight host body with the expected removed volume.
        let host = box_mesh([0.0, 0.0, 0.0], [6.0, 0.6, 4.0]);
        let mut cutter = box_mesh([0.3, -0.1, 1.5], [0.9, 0.7, 2.5]);
        for (min_x, max_x) in [(1.5, 2.1), (2.7, 3.3), (3.9, 4.5)] {
            let next = box_mesh([min_x, -0.1, 1.5], [max_x, 0.7, 2.5]);
            cutter = run_boolean(&cutter, &next, BooleanOp::Union)
                .expect("disjoint cutter union")
                .0
                .mesh;
        }

        let (output, diagnostics) =
            run_boolean(&host, &cutter, BooleanOp::Difference).expect("four-cutter difference");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        let volume = signed_volume(&output.mesh);
        assert!((volume - 12.96).abs() < 1e-5, "difference volume {volume}");
    }

    #[test]
    fn difference_carves_a_face_flush_notch() {
        // The cutter shares three wall planes with the host: a corner
        // notch whose walls open exactly where the flush contact was.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([0.5, 0.0, 0.0], [1.0, 0.5, 0.5]);
        let (output, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Difference).expect("flush notch difference");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        let volume = signed_volume(&output.mesh);
        assert!((volume - 0.875).abs() < 1e-6, "difference volume {volume}");
        // Same-normal contacts drop for Difference: all three flush wall
        // regions open into the notch.
        assert!(
            output
                .classification
                .of(MeshSide::A)
                .filter(|p| p.side == PatchSide::Boundary { opposed: false })
                .count()
                >= 3
        );
    }

    #[test]
    fn difference_of_externally_touching_boxes_keeps_the_wall() {
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]);
        let (output, diagnostics) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Difference).expect("touching difference");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        // A is untouched: the opposed contact region stays A's boundary.
        let volume = signed_volume(&output.mesh);
        assert!((volume - 1.0).abs() < 1e-6, "difference volume {volume}");
        assert_eq!(output.mesh.faces().count(), 6);
    }

    #[test]
    fn intersection_of_touching_boxes_is_empty() {
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]);
        let (output, _) =
            run_boolean(&mesh_a, &mesh_b, BooleanOp::Intersection).expect("touching intersection");
        assert_eq!(
            output.mesh.faces().count(),
            0,
            "a shared wall bounds no common volume"
        );
    }

    #[test]
    fn touching_booleans_are_deterministic() {
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        for other in [
            box_mesh([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]),
            box_mesh([1.0, 0.0, 0.0], [2.0, 0.5, 0.5]),
        ] {
            let (first, _) = run_boolean(&mesh_a, &other, BooleanOp::Union).expect("union");
            let (second, _) = run_boolean(&mesh_a, &other, BooleanOp::Union).expect("union");
            assert_eq!(first.face_provenance, second.face_provenance);
            assert_eq!(first.stats, second.stats);
            let snapshot = |mesh: &Mesh| {
                let faces: Vec<Vec<u32>> = mesh
                    .faces()
                    .map(|face| {
                        mesh.face_loop(face)
                            .filter_map(|he| mesh.to_vertex(he))
                            .map(|v| v.index())
                            .collect()
                    })
                    .collect();
                let positions: Vec<[u32; 3]> = mesh
                    .vertices()
                    .filter_map(|v| mesh.vertex_position(v))
                    .map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()])
                    .collect();
                (faces, positions)
            };
            assert_eq!(snapshot(&first.mesh), snapshot(&second.mesh));
        }
    }

    #[test]
    fn interior_flush_contact_is_typed_or_correct_never_silent() {
        // The contact region lies strictly inside A's wall, so carving it
        // needs interior-loop splitting. Until that lands the pipeline
        // must refuse typed (suspect patches); once it lands the result
        // must be the correct watertight union. Silent wrong geometry is
        // the only unacceptable outcome.
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let mesh_b = box_mesh([1.0, 0.25, 0.25], [2.0, 0.75, 0.75]);
        match run_boolean(&mesh_a, &mesh_b, BooleanOp::Union) {
            Ok((output, _)) => {
                let errors = output.mesh.validate_deep();
                assert!(errors.is_empty(), "{errors:?}");
                let volume = signed_volume(&output.mesh);
                assert!((volume - 1.25).abs() < 1e-6, "union volume {volume}");
            }
            Err((error, diagnostics)) => {
                assert!(
                    matches!(error, BooleanError::SuspectPatches { .. }),
                    "typed refusal expected, got {error:?}"
                );
                assert!(!diagnostics.is_clean(), "refusal carries diagnostics");
            }
        }
    }

    #[test]
    fn deferred_split_with_clean_classification_still_withholds_geometry() {
        // A graph vertex may materialize on another face and hide the original
        // incomplete cut from classification. The split-stage deferral remains
        // independently sufficient to refuse the result.
        let mut outcome_a = MeshSplitOutcome::default();
        outcome_a.stats.deferred_faces = 1;
        let outcome_b = MeshSplitOutcome::default();
        let classification = PatchClassification::default();

        assert_eq!(
            unresolved_region_count(&outcome_a, &outcome_b, &classification),
            1
        );
    }

    #[test]
    fn disjoint_intersection_is_empty_not_an_error() {
        let mesh_a = cube([0.0, 0.0, 0.0]);
        let mesh_b = cube([5.0, 5.0, 5.0]);
        let mut scratch = BooleanScratch::new();
        let mut diagnostics = BooleanDiagnostics::default();
        let output = boolean_mesh(
            &mesh_a,
            &mesh_b,
            BooleanOp::Intersection,
            BooleanParams::new(FaceTriangulation::Fan),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("disjoint intersection is a valid empty result");
        assert_eq!(output.mesh.faces().count(), 0);

        let union = boolean_mesh(
            &mesh_a,
            &mesh_b,
            BooleanOp::Union,
            BooleanParams::new(FaceTriangulation::Fan),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("disjoint union keeps both shells");
        assert_eq!(union.mesh.faces().count(), 12);
        assert!(union.mesh.validate_deep().is_empty());
        let volume = signed_volume(&union.mesh);
        assert!((volume - 2.0).abs() < 1e-6);
    }

    /// A 4 x 4 x 1 box centered at the origin: the drill-through target.
    fn slab() -> Mesh {
        let positions = [
            [-2.0, -2.0, -0.5],
            [2.0, -2.0, -0.5],
            [2.0, 2.0, -0.5],
            [-2.0, 2.0, -0.5],
            [-2.0, -2.0, 0.5],
            [2.0, -2.0, 0.5],
            [2.0, 2.0, 0.5],
            [-2.0, 2.0, 0.5],
        ];
        let faces: [[u32; 4]; 6] = [
            [3, 2, 1, 0],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(&face).expect("valid slab face");
        }
        builder.build().expect("valid slab").mesh
    }

    /// A regular 16-gon prism, radius 0.8, z in [-1.5, 1.5]: pierces the
    /// slab completely so each slab cap sees a closed interior loop.
    fn drill_prism() -> Mesh {
        let n = 16_u32;
        let mut builder = MeshBuilder::new();
        for z in [-1.5_f64, 1.5] {
            for i in 0..n {
                let angle = core::f64::consts::TAU * f64::from(i) / f64::from(n);
                let position = [0.8 * angle.cos(), 0.8 * angle.sin(), z];
                #[expect(clippy::cast_possible_truncation, reason = "test geometry narrowing")]
                builder.push_vertex([position[0] as f32, position[1] as f32, position[2] as f32]);
            }
        }
        let bottom: Vec<u32> = (0..n).rev().collect();
        builder.add_face(&bottom).expect("bottom cap");
        let top: Vec<u32> = (n..2 * n).collect();
        builder.add_face(&top).expect("top cap");
        for i in 0..n {
            let j = (i + 1) % n;
            builder.add_face(&[i, j, n + j, n + i]).expect("side wall");
        }
        builder.build().expect("valid prism").mesh
    }

    /// Exact cross-section area of the drill prism (regular n-gon).
    fn drill_area() -> f64 {
        0.5 * 16.0 * 0.8 * 0.8 * (core::f64::consts::TAU / 16.0).sin()
    }

    fn run_drill(op: BooleanOp) -> (BooleanOutput, BooleanDiagnostics) {
        let mut scratch = BooleanScratch::new();
        let mut diagnostics = BooleanDiagnostics::default();
        let output = boolean_mesh(
            &slab(),
            &drill_prism(),
            op,
            BooleanParams::new(FaceTriangulation::Fan),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("drill boolean succeeds");
        (output, diagnostics)
    }

    /// Euler characteristic over the closed surface (V - E + F): 2 for a
    /// sphere-like shell, 0 for a single through-hole shell.
    fn euler_characteristic(mesh: &Mesh) -> i64 {
        let vertices = i64::try_from(mesh.vertices().count()).expect("small");
        let faces = i64::try_from(mesh.faces().count()).expect("small");
        let half_edges: usize = mesh.faces().map(|face| mesh.face_loop(face).count()).sum();
        let edges = i64::try_from(half_edges).expect("small") / 2;
        vertices - edges + faces
    }

    #[test]
    fn drill_difference_is_a_holed_watertight_solid() {
        let (output, diagnostics) = run_drill(BooleanOp::Difference);
        // The former interior-loop deferral is gone for this shape.
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = output.mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        // V = slab - hole cross-section * thickness.
        let volume = signed_volume(&output.mesh);
        let expected = 16.0 - drill_area();
        assert!(
            (volume - expected).abs() < 1e-3,
            "difference volume {volume}, expected {expected}"
        );
        // Genus 1: a genuine hole through the shell, not a dent.
        assert_eq!(euler_characteristic(&output.mesh), 0, "through-hole shell");
        assert!(output.stats.seam_edges > 0, "hole rims tagged as seams");
    }

    #[test]
    fn drill_union_and_intersection_volumes_match_closed_form() {
        let (union, diagnostics) = run_drill(BooleanOp::Union);
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = union.mesh.validate_deep();
        assert!(errors.is_empty(), "union: {errors:?}");
        let volume = signed_volume(&union.mesh);
        let expected = 16.0 + 2.0 * drill_area();
        assert!(
            (volume - expected).abs() < 1e-3,
            "union volume {volume}, expected {expected}"
        );

        let (intersection, diagnostics) = run_drill(BooleanOp::Intersection);
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        let errors = intersection.mesh.validate_deep();
        assert!(errors.is_empty(), "intersection: {errors:?}");
        let volume = signed_volume(&intersection.mesh);
        let expected = drill_area();
        assert!(
            (volume - expected).abs() < 1e-3,
            "intersection volume {volume}, expected {expected}"
        );
        // The intersection is the prism segment inside the slab: a plain
        // sphere-like shell.
        assert_eq!(euler_characteristic(&intersection.mesh), 2);
    }

    #[test]
    fn drill_provenance_covers_every_output_face() {
        let (output, _) = run_drill(BooleanOp::Difference);
        assert_eq!(
            output.face_provenance.len(),
            output.mesh.faces().count(),
            "every output face is attributed"
        );
        // Originals are pre-split faces of the operands: slab has 6,
        // prism has 18.
        for &(_, side, original) in &output.face_provenance {
            let limit = match side {
                MeshSide::A => 6,
                MeshSide::B => 18,
            };
            assert!(
                original.index() < limit,
                "original {original:?} is pre-split"
            );
        }
    }

    #[test]
    fn drill_boolean_is_deterministic() {
        let (first, _) = run_drill(BooleanOp::Difference);
        let (second, _) = run_drill(BooleanOp::Difference);
        assert_eq!(first.face_provenance, second.face_provenance);
        assert_eq!(first.stats, second.stats);
        let snapshot = |mesh: &Mesh| {
            let faces: Vec<Vec<u32>> = mesh
                .faces()
                .map(|face| {
                    mesh.face_loop(face)
                        .filter_map(|he| mesh.to_vertex(he))
                        .map(|v| v.index())
                        .collect()
                })
                .collect();
            let positions: Vec<[u32; 3]> = mesh
                .vertices()
                .filter_map(|v| mesh.vertex_position(v))
                .map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()])
                .collect();
            (faces, positions)
        };
        assert_eq!(snapshot(&first.mesh), snapshot(&second.mesh));
    }

    // --- Oracle regression fixtures (exe-dnny): rotated convex operands
    // whose intersection once misclassified a through-hole disk patch.
    // Every disk vertex lies on the cut curve, so the patch sample falls
    // back to face geometry; before the largest-triangle rule it sampled a
    // sliver hugging the cut whose f32-narrowed centroid landed a hair
    // outside the other solid, dropping the whole disk and leaving the
    // result an open tube (validate_deep-clean, since boundaries are
    // legal). Expected volumes are exact convex half-space clipping
    // results computed independently of the pipeline.

    fn oracle_5613_prism() -> Mesh {
        let positions: [[f32; 3]; 48] = [
            [-0.14699002, -0.05251341, 1.0170524],
            [-0.23497675, -0.06370783, 1.0291966],
            [-0.32293925, -0.076021835, 1.0179973],
            [-0.40488303, -0.088616244, 0.9842177],
            [-0.47522378, -0.10063277, 0.9301599],
            [-0.52916783, -0.1112525, 0.8595078],
            [-0.56303906, -0.11975173, 0.7770762],
            [-0.5745292, -0.12555124, 0.6884827],
            [-0.56285506, -0.1282558, 0.5997648],
            [-0.5288124, -0.12768112, 0.51696855],
            [-0.47472104, -0.123866335, 0.44573623],
            [-0.40426737, -0.117071435, 0.3909223],
            [-0.32225257, -0.107759476, 0.35626224],
            [-0.23426585, -0.09656506, 0.34411806],
            [-0.14630328, -0.084251046, 0.35531738],
            [-0.0643596, -0.07165665, 0.3890969],
            [0.005981167, -0.05964012, 0.44315472],
            [0.059925232, -0.049020387, 0.5138068],
            [0.09379644, -0.040521163, 0.5962384],
            [0.105286516, -0.034721654, 0.68483186],
            [0.09361242, -0.032017082, 0.7735499],
            [0.05956972, -0.03259178, 0.8563462],
            [0.005478426, -0.036406558, 0.92757845],
            [-0.06497515, -0.043201447, 0.98239225],
            [-0.2667236, 0.8419054, 0.9740307],
            [-0.3547103, 0.830711, 0.9861749],
            [-0.44267285, 0.818397, 0.9749756],
            [-0.5246166, 0.8058026, 0.941196],
            [-0.59495735, 0.79378605, 0.8871382],
            [-0.6489014, 0.78316635, 0.81648606],
            [-0.68277264, 0.7746671, 0.7340545],
            [-0.69426274, 0.7688676, 0.645461],
            [-0.68258864, 0.76616305, 0.55674314],
            [-0.648546, 0.7667377, 0.47394687],
            [-0.59445465, 0.7705525, 0.40271452],
            [-0.52400094, 0.7773474, 0.34790063],
            [-0.44198614, 0.78665936, 0.31324056],
            [-0.35399944, 0.79785377, 0.30109635],
            [-0.26603687, 0.8101678, 0.31229568],
            [-0.18409318, 0.8227622, 0.34607518],
            [-0.11375241, 0.8347787, 0.40013304],
            [-0.059808344, 0.8453984, 0.47078514],
            [-0.02593714, 0.8538977, 0.5532167],
            [-0.0144470595, 0.85969716, 0.6418102],
            [-0.026121158, 0.8624018, 0.7305282],
            [-0.060163856, 0.8618271, 0.81332445],
            [-0.11425515, 0.85801226, 0.8845567],
            [-0.18470873, 0.8512174, 0.9393705],
        ];
        let faces: &[&[u32]] = &[
            &[0, 24, 25, 1],
            &[1, 25, 26, 2],
            &[2, 26, 27, 3],
            &[3, 27, 28, 4],
            &[4, 28, 29, 5],
            &[5, 29, 30, 6],
            &[6, 30, 31, 7],
            &[7, 31, 32, 8],
            &[8, 32, 33, 9],
            &[9, 33, 34, 10],
            &[10, 34, 35, 11],
            &[11, 35, 36, 12],
            &[12, 36, 37, 13],
            &[13, 37, 38, 14],
            &[14, 38, 39, 15],
            &[15, 39, 40, 16],
            &[16, 40, 41, 17],
            &[17, 41, 42, 18],
            &[18, 42, 43, 19],
            &[19, 43, 44, 20],
            &[20, 44, 45, 21],
            &[21, 45, 46, 22],
            &[22, 46, 47, 23],
            &[23, 47, 24, 0],
            &[
                47, 46, 45, 44, 43, 42, 41, 40, 39, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27,
                26, 25, 24,
            ],
            &[
                0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22,
                23,
            ],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(face).expect("valid fixture face");
        }
        builder.build().expect("valid fixture").mesh
    }

    fn oracle_5613_box() -> Mesh {
        let positions: [[f32; 3]; 8] = [
            [0.37568805, -0.12331576, 0.08715004],
            [-0.1828028, 1.547334, 0.42592442],
            [-0.48202243, 1.2288326, 1.5033162],
            [0.07646841, -0.44181708, 1.1645417],
            [-0.9381503, -0.7079079, 0.80409336],
            [-1.496641, 0.9627418, 1.1428677],
            [-1.1974214, 1.2812431, 0.06547603],
            [-0.6389306, -0.3894066, -0.27329835],
        ];
        let faces: &[&[u32]] = &[
            &[0, 1, 2, 3],
            &[4, 5, 6, 7],
            &[6, 5, 2, 1],
            &[7, 0, 3, 4],
            &[4, 3, 2, 5],
            &[7, 6, 1, 0],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(face).expect("valid fixture face");
        }
        builder.build().expect("valid fixture").mesh
    }

    fn oracle_8653_prism() -> Mesh {
        let positions: [[f32; 3]; 48] = [
            [0.4037345, 0.17647406, -1.463111],
            [0.5850749, 0.09759264, -1.5151093],
            [0.7627896, -0.003476948, -1.5186942],
            [0.9247677, -0.11984698, -1.4736214],
            [1.0599706, -0.24358705, -1.3829626],
            [1.1591845, -0.36626446, -1.252896],
            [1.2156479, -0.4795189, -1.0922855],
            [1.2255133, -0.57563233, -0.9120764],
            [1.1881082, -0.6480547, -0.72454965],
            [1.1059816, -0.69185066, -0.54248494],
            [0.9847303, -0.7040355, -0.3782895],
            [0.83261764, -0.68377894, -0.2431532],
            [0.6600096, -0.6324613, -0.1462853],
            [0.47866926, -0.55357987, -0.0942871],
            [0.30095443, -0.45251018, -0.09070227],
            [0.13897654, -0.33614028, -0.13577501],
            [0.003773608, -0.21240018, -0.22643384],
            [-0.09544028, -0.0897228, -0.35650036],
            [-0.15190376, 0.02353162, -0.5171108],
            [-0.16176912, 0.11964503, -0.69731987],
            [-0.12436386, 0.19206755, -0.8848469],
            [-0.042237256, 0.23586345, -1.0669117],
            [0.079013884, 0.24804829, -1.231107],
            [0.23112631, 0.22779171, -1.366243],
            [0.66723746, 0.6317019, -1.2347432],
            [0.8485779, 0.5528205, -1.2867415],
            [1.0262926, 0.45175087, -1.2903264],
            [1.1882707, 0.33538085, -1.2452536],
            [1.3234736, 0.21164079, -1.1545948],
            [1.4226874, 0.088963374, -1.0245281],
            [1.4791509, -0.024291044, -0.8639177],
            [1.4890163, -0.1204045, -0.68370855],
            [1.4516112, -0.19282691, -0.49618185],
            [1.3694847, -0.23662284, -0.31411713],
            [1.2482333, -0.24880768, -0.14992167],
            [1.0961206, -0.2285511, -0.014785381],
            [0.92351264, -0.17723346, 0.082082525],
            [0.74217224, -0.098352045, 0.13408072],
            [0.5644574, 0.0027176458, 0.13766554],
            [0.40247953, 0.11908755, 0.092592806],
            [0.26727661, 0.24282764, 0.0019339791],
            [0.16806272, 0.36550504, -0.12813254],
            [0.11159923, 0.47875947, -0.28874302],
            [0.10173388, 0.57487285, -0.46895206],
            [0.13913913, 0.64729536, -0.6564791],
            [0.22126575, 0.6910913, -0.83854383],
            [0.34251687, 0.70327616, -1.0027391],
            [0.49462932, 0.6830195, -1.1378752],
        ];
        let faces: &[&[u32]] = &[
            &[0, 24, 25, 1],
            &[1, 25, 26, 2],
            &[2, 26, 27, 3],
            &[3, 27, 28, 4],
            &[4, 28, 29, 5],
            &[5, 29, 30, 6],
            &[6, 30, 31, 7],
            &[7, 31, 32, 8],
            &[8, 32, 33, 9],
            &[9, 33, 34, 10],
            &[10, 34, 35, 11],
            &[11, 35, 36, 12],
            &[12, 36, 37, 13],
            &[13, 37, 38, 14],
            &[14, 38, 39, 15],
            &[15, 39, 40, 16],
            &[16, 40, 41, 17],
            &[17, 41, 42, 18],
            &[18, 42, 43, 19],
            &[19, 43, 44, 20],
            &[20, 44, 45, 21],
            &[21, 45, 46, 22],
            &[22, 46, 47, 23],
            &[23, 47, 24, 0],
            &[
                47, 46, 45, 44, 43, 42, 41, 40, 39, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27,
                26, 25, 24,
            ],
            &[
                0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22,
                23,
            ],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(face).expect("valid fixture face");
        }
        builder.build().expect("valid fixture").mesh
    }

    fn oracle_8653_box() -> Mesh {
        let positions: [[f32; 3]; 8] = [
            [1.0313563, 0.53808326, -1.2482872],
            [0.56720525, 0.18406793, -1.6002858],
            [-0.55818754, 0.8418953, -0.7779206],
            [-0.09403643, 1.1959106, -0.42592204],
            [-0.04156279, 0.510798, 0.19392337],
            [-0.50571394, 0.15678261, -0.1580752],
            [0.61967885, -0.5010447, -0.9804404],
            [1.08383, -0.14702936, -0.6284418],
        ];
        let faces: &[&[u32]] = &[
            &[0, 1, 2, 3],
            &[4, 5, 6, 7],
            &[6, 5, 2, 1],
            &[7, 0, 3, 4],
            &[4, 3, 2, 5],
            &[7, 6, 1, 0],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(face).expect("valid fixture face");
        }
        builder.build().expect("valid fixture").mesh
    }

    fn assert_closed(mesh: &Mesh) {
        for face in mesh.faces() {
            for half_edge in mesh.face_loop(face) {
                let neighbor = mesh.twin(half_edge).and_then(|twin| mesh.face(twin));
                assert!(
                    neighbor.is_some_and(|f| f != FaceId::OUTSIDE),
                    "boundary half-edge in a result that must be closed"
                );
            }
        }
    }

    #[test]
    fn oracle_regression_5613_prism_box_intersection_is_closed_and_exact() {
        let a = oracle_5613_prism();
        let b = oracle_5613_box();
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::new(16);
        let output = boolean_mesh(
            &a,
            &b,
            BooleanOp::Intersection,
            BooleanParams::new(FaceTriangulation::Robust),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("intersection succeeds");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        assert_closed(&output.mesh);
        let volume = signed_volume(&output.mesh);
        assert!(
            (volume - 0.322_870_600).abs() < 1.0e-4,
            "intersection volume {volume} vs exact 0.3228706"
        );
    }

    #[test]
    fn oracle_regression_8653_prism_box_intersection_is_closed_and_exact() {
        let a = oracle_8653_prism();
        let b = oracle_8653_box();
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::new(16);
        let output = boolean_mesh(
            &a,
            &b,
            BooleanOp::Intersection,
            BooleanParams::new(FaceTriangulation::Robust),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("intersection succeeds");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        assert_closed(&output.mesh);
        let volume = signed_volume(&output.mesh);
        assert!(
            (volume - 0.495_480_360).abs() < 1.0e-4,
            "intersection volume {volume} vs exact 0.4954804"
        );
    }

    /// A high-resolution drill through a block, rotated 45 degrees off the
    /// axes (exe-lz4w): the rotated f32 lattice makes the cut loop a chain
    /// of near-collinear sliver constructions. Before the largest-triangle
    /// patch sample this misclassified a sliver patch, whose wrongly kept
    /// copy stitched a third face onto existing edges
    /// (`BuildError::NonManifoldEdge`).
    #[test]
    fn rotated_drill_difference_is_a_holed_watertight_solid() {
        let angle = core::f64::consts::FRAC_PI_4;
        let (sin, cos) = (angle.sin(), angle.cos());
        let rotate = |p: [f64; 3]| [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos, p[2]];
        #[expect(clippy::cast_possible_truncation, reason = "test geometry narrowing")]
        let narrow = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];

        // Block: 200 x 100 x 80, corner at the origin.
        let mut builder = MeshBuilder::new();
        for p in [
            [0.0, 0.0, 0.0],
            [200.0, 0.0, 0.0],
            [200.0, 100.0, 0.0],
            [0.0, 100.0, 0.0],
            [0.0, 0.0, 80.0],
            [200.0, 0.0, 80.0],
            [200.0, 100.0, 80.0],
            [0.0, 100.0, 80.0],
        ] {
            builder.push_vertex(narrow(rotate(p)));
        }
        for face in [
            [3_u32, 2, 1, 0],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ] {
            builder.add_face(&face).expect("block face");
        }
        let block = builder.build().expect("valid block").mesh;

        // Drill: 96-gon prism r=30 at (130, 50), through both caps.
        let n = 96_u32;
        let mut builder = MeshBuilder::new();
        for z in [-20.0_f64, 100.0] {
            for i in 0..n {
                let theta = core::f64::consts::TAU * f64::from(i) / f64::from(n);
                let p = [130.0 + 30.0 * theta.cos(), 50.0 + 30.0 * theta.sin(), z];
                builder.push_vertex(narrow(rotate(p)));
            }
        }
        let bottom: Vec<u32> = (0..n).rev().collect();
        builder.add_face(&bottom).expect("bottom cap");
        let top: Vec<u32> = (n..2 * n).collect();
        builder.add_face(&top).expect("top cap");
        for i in 0..n {
            let j = (i + 1) % n;
            builder.add_face(&[i, j, n + j, n + i]).expect("side wall");
        }
        let drill = builder.build().expect("valid drill").mesh;

        let mut scratch = BooleanScratch::new();
        let mut diagnostics = BooleanDiagnostics::default();
        let output = boolean_mesh(
            &block,
            &drill,
            BooleanOp::Difference,
            BooleanParams::new(FaceTriangulation::Robust),
            &mut scratch,
            &mut diagnostics,
        )
        .expect("rotated drill difference succeeds");
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(output.mesh.validate_deep().is_empty());
        assert_closed(&output.mesh);
        assert_eq!(euler_characteristic(&output.mesh), 0, "through-hole shell");
        let volume = signed_volume(&output.mesh);
        let hole = 0.5 * f64::from(n) * 30.0 * 30.0 * (core::f64::consts::TAU / f64::from(n)).sin();
        let expected = 200.0 * 100.0 * 80.0 - hole * 80.0;
        assert!(
            (volume - expected).abs() < 40.0,
            "difference volume {volume}, expected {expected}"
        );
    }
}
