// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Recipe evaluation: walking a frozen [`Recipe`] into tessellated bodies
//! plus an honest [`GeometryReport`].
//!
//! Evaluation is a pure function of `(recipe, policy)`: nodes are visited
//! deterministically, placements compose in f64, and every outcome —
//! including what could *not* be evaluated — lands in the report as typed
//! fidelity and diagnostics rather than silent approximation.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::rc::Rc;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use exedra_mesh::{FaceId, FaceTriangulation, Mesh};
use exedra_mesh_ops::RoundPolicy;
use exedra_mesh_ops::boolean::{
    BooleanDiagnostics, BooleanError, BooleanOp, BooleanParams, BooleanScratch, MeshSide,
    boolean_mesh,
};
use exedra_triangulate::RefineStats;
use hashbrown::HashMap;

use crate::cache::{CacheKey, EvalCache, policy_fingerprint};
use crate::edge_finish::{EdgeSelection, finish_edges};
use crate::ir::{
    BoreEnd, CapMode, CsgOp, ExtrusionEnd, NodeId, NodeKind, Placement3, PolicyId, ProfileId,
    Recipe, SlotId, SourceId,
};
use crate::source_map::SurfaceAncestry;
use crate::tessellate::{
    EvalPolicy, Feature, TessellateError, TessellatedBody, tessellate_extrude,
    tessellate_extrude_with_chart, tessellate_loft, tessellate_loft_with_chart,
    tessellate_planar_face, tessellate_primitive, tessellate_revolve,
    tessellate_revolve_with_chart,
};
use exedra_math::{add, cross, norm, normalize, scale, sub};

/// How faithfully a node's output represents its constructive intent.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fidelity {
    /// The output is the node's exact intent (up to discretization policy).
    Exact,
    /// The output approximates the intent under a named policy; the payload
    /// is an opaque frontend-supplied policy reference.
    PolicyDefined(PolicyId),
    /// The node's specification is contradictory; the payload cites the
    /// opaque issue reference chosen by the frontend.
    Conflicted(SourceId),
    /// Only a bounding envelope is available because an operation refused
    /// unsupported or ambiguous topology.
    EnvelopeOnly,
}

/// Diagnostic severity.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// Informational note.
    Note,
    /// The output differs from intent in a recoverable way.
    Warning,
    /// The node could not be evaluated.
    Error,
}

/// One structured diagnostic.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Diagnostic {
    /// Severity class.
    pub severity: Severity,
    /// Stable machine-readable code (for example `eval.csg.unsupported`).
    pub code: &'static str,
    /// Human-readable detail.
    pub message: String,
    /// The node this concerns, when there is one.
    pub node: Option<NodeId>,
    /// Resolved opaque source reference owned by this diagnostic.
    ///
    /// This is the source bound to [`Self::node`] when the diagnostic was
    /// emitted. Owning the string keeps a detached [`GeometryReport`]
    /// self-describing without retaining its [`Recipe`].
    pub source: Option<String>,
}

/// The exact Boolean fold that withheld a CSG node's geometry.
///
/// Operand indices refer to the CSG node's authored operand list. For a
/// difference, a union of multiple cutters may fail before subtraction.
#[derive(Clone, Debug, PartialEq)]
pub struct CsgFailure {
    /// CSG node whose result was withheld.
    pub node: NodeId,
    /// Whether the failure happened while assembling one operand's bodies or
    /// while applying the authored CSG operation.
    pub stage: CsgFailureStage,
    /// Operation being evaluated when the refusal occurred.
    pub operation: BooleanOp,
    /// Authored operands represented by the left intermediate mesh.
    pub left_operands: Vec<u16>,
    /// Authored operands represented by the right intermediate mesh.
    pub right_operands: Vec<u16>,
    /// Authored operand that produced the invalid output face, if known.
    pub source_operand: Option<u16>,
    /// Typed kernel error, including any output-face witness.
    pub error: BooleanError,
}

/// The CSG evaluation step in which a Boolean refused geometry.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum CsgFailureStage {
    /// Folding multiple bodies emitted by one authored operand.
    OperandAssembly,
    /// Applying the authored CSG operation to its operands.
    Operation,
}

/// Simple axis-aligned bounds in construction space.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Aabb3 {
    /// Minimum corner.
    pub min: [f64; 3],
    /// Maximum corner.
    pub max: [f64; 3],
}

impl Aabb3 {
    /// The canonical empty bounds used to begin a union fold.
    pub const EMPTY: Self = Self {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    };

    fn include(&mut self, p: [f64; 3]) {
        for (axis, &value) in p.iter().enumerate() {
            self.min[axis] = self.min[axis].min(value);
            self.max[axis] = self.max[axis].max(value);
        }
    }

    /// Expands these bounds to include `other`.
    ///
    /// An empty `other` is the identity element, so callers can fold optional
    /// bounds into [`Self::EMPTY`] without special-casing empty inputs.
    pub fn union(&mut self, other: &Self) {
        if other.is_empty() {
            return;
        }
        self.include(other.min);
        self.include(other.max);
    }

    /// Returns `true` when at least one axis has no covered interval.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.min.iter().zip(self.max).any(|(&min, max)| min > max)
    }
}

/// Counters exposed for introspection (tenet: if we cannot measure it, we
/// cannot improve it).
///
/// New work counters may be added as evaluators grow. Construct this
/// non-exhaustive ledger through [`Default`] rather than a struct literal.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct EvalCounters {
    /// Child bodies whose selected UV channel was mapped on a cache miss.
    pub uv_mapping_passes: u32,
    /// Corner UV values authored by retained UV mapping on cache misses.
    pub uv_corners_written: u64,
    /// Faces using a degenerate-normal fallback during UV mapping work.
    pub uv_fallback_faces: u64,
    /// Corners whose angular seam was corrected during mapping work.
    pub uv_seam_corners_adjusted: u64,
    /// Corners whose undefined angular coordinates were recovered from neighbors.
    pub uv_pole_corners_repaired: u64,
    /// Mapped corners already equal to their target values on cache misses.
    pub uv_corners_unchanged: u64,
    /// Bodies in the evaluation output.
    ///
    /// The output counters (`bodies`, `faces`, `vertices`,
    /// `source_map_bytes`) are derived from the emitted bodies once the walk
    /// completes, so geometry consumed by CSG or stretch and definitions
    /// evaluated for instancing never count. The remaining counters are
    /// work counters, incremented as evaluation proceeds.
    pub bodies: u32,
    /// Distinct tessellations performed (instances reuse tessellations).
    pub tessellations: u32,
    /// Faces across the emitted bodies.
    pub faces: u32,
    /// Vertices across the emitted bodies.
    pub vertices: u32,
    /// Nodes reported as envelope-only.
    pub envelope_only: u32,
    /// Nodes skipped as not yet implemented.
    pub unimplemented: u32,
    /// Stretch nodes evaluated through a constructive rewrite.
    pub stretch_exact: u32,
    /// Stretch nodes evaluated through the general closed-mesh path.
    pub stretch_mesh: u32,
    /// Triangle-mesh vertex-displacement passes (zero on cache hits).
    pub vertex_stretch_passes: u32,
    /// Input mesh faces partitioned by stretch section planes.
    pub stretch_faces_split: u64,
    /// Prismatic band faces emitted by mesh-backed expansion.
    pub stretch_band_faces: u64,
    /// Mapped source faces whose stretched UV extension was underdetermined.
    pub stretch_uv_unmapped_faces: u64,
    /// Stretch nodes refused because their topology was not safely evaluable.
    pub stretch_refusals: u32,
    /// Edge-finish topology passes performed (cache hits perform no pass).
    pub edge_finish_passes: u32,
    /// New fillet/chamfer strip and corner faces emitted by those passes.
    pub edge_finish_faces: u64,
    /// Edge-finish nodes refused without emitting a finished body.
    pub edge_finish_refusals: u32,
    /// CSG operand faces where robust triangulation fell back to an unsafe
    /// fan cover; see `eval.csg.fan_unsafe_faces`.
    pub csg_fan_unsafe_faces: u64,
    /// Source-map bytes retained across the emitted bodies.
    pub source_map_bytes: u64,
    /// Bodies reused from the evaluation cache (always zero for the pure
    /// [`evaluate`]).
    pub cache_hits: u32,
    /// Cache lookups that missed (always zero for the pure [`evaluate`]).
    pub cache_misses: u32,
}

/// Evidence from resolving a retained workplane attachment during evaluation.
#[derive(Clone, Debug, PartialEq)]
pub struct AttachmentResolution {
    /// Attachment recipe node.
    pub node: NodeId,
    /// Recipe node supplying the selected body.
    pub support: NodeId,
    /// Orthonormal resolved frame in attachment-node local coordinates.
    pub frame: Placement3,
    /// Number of selected support faces checked for connectedness and planarity.
    pub selected_faces: u32,
    /// Maximum selected-corner deviation in support-local units.
    pub max_plane_deviation: f64,
}

/// The honest ledger of one evaluation.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct GeometryReport {
    /// Attachment resolutions in walk order. Body-cache hits replay resolution;
    /// reused instance definitions share their recorded local resolution.
    /// Frames are evidence for this evaluation, not persistent face identities.
    pub attachments: Vec<AttachmentResolution>,
    /// Per-node fidelity outcomes, in node order (only nodes the walk
    /// visited).
    pub fidelity: Vec<(NodeId, Fidelity)>,
    /// Structured diagnostics, in emission order.
    pub diagnostics: Vec<Diagnostic>,
    /// Failed CSG folds with operand identities and typed kernel errors.
    pub csg_failures: Vec<CsgFailure>,
    /// Envelope bounds recorded for envelope-only nodes.
    pub envelopes: Vec<(NodeId, Aabb3)>,
    /// Policy-defined curve usage: which nodes used which curve policies.
    pub policy_curves: Vec<(NodeId, PolicyId)>,
    /// Refinement work and stopping outcomes, in node order. Entries are
    /// present only for bodies whose policy requested planar or cap
    /// refinement; cache hits replay the outcome stored with the tessellated
    /// body so they cannot hide incomplete quality.
    pub refinements: Vec<(NodeId, RefineStats)>,
    /// Meshing reports of implicit leaves, in node order; cache hits replay
    /// the report stored with the tessellated body.
    pub implicit_meshes: Vec<(NodeId, exedra_isosurface::DelaunayReport)>,
    /// Work counters.
    pub counters: EvalCounters,
    /// The policy evaluation ran under.
    pub policy: EvalPolicy,
    /// The evaluation schema version ([`crate::EVAL_SCHEMA_VERSION`]).
    pub schema_version: u32,
}

impl GeometryReport {
    /// Fidelity recorded for a node, if the walk visited it.
    #[must_use]
    pub fn fidelity_of(&self, node: NodeId) -> Option<Fidelity> {
        self.fidelity
            .iter()
            .find(|(n, _)| *n == node)
            .map(|(_, f)| *f)
    }

    /// Refinement work and stopping outcome recorded for a node, if any.
    #[must_use]
    pub fn refinement_of(&self, node: NodeId) -> Option<RefineStats> {
        self.refinements
            .iter()
            .find(|(n, _)| *n == node)
            .map(|(_, stats)| *stats)
    }

    /// True when no diagnostics of `severity` or higher were emitted.
    #[must_use]
    pub fn clean_at(&self, severity: Severity) -> bool {
        self.diagnostics.iter().all(|d| d.severity < severity)
    }
}

/// One evaluated body with the node that produced it.
///
/// The body is reference-counted so cache hits and repeated instances
/// share one tessellation; consumers read through it transparently.
/// (Single-threaded sharing by design — see cam-ezlm for the threadability
/// model.)
#[derive(Debug)]
pub struct PlacedBody {
    /// The producing node.
    pub node: NodeId,
    /// Default slot for faces without an authored override.
    /// Inherited per occurrence; use [`Self::material_for_face`] for surfaces
    /// of mixed-material bodies. Independent of geometric region numbers.
    pub material: Option<SlotId>,
    /// The tessellated body (already placed in world space).
    pub body: Rc<TessellatedBody>,
}

/// The result of evaluating a recipe.
#[derive(Debug)]
pub struct Evaluation {
    /// Tessellated bodies in deterministic node order.
    pub bodies: Vec<PlacedBody>,
    /// The evaluation report.
    pub report: GeometryReport,
}

impl PlacedBody {
    /// Effective slot of a live face: its authored override, then this
    /// occurrence's default. `None` leaves assembly region/default binding
    /// available as fallback.
    #[must_use]
    pub fn material_for_face(&self, face: FaceId) -> Option<SlotId> {
        self.body
            .face_materials
            .get(&face)
            .copied()
            .or(self.material)
    }
}

mod failure;
pub use failure::{EvalError, LoftSectionContext};

/// Evaluates `recipe` under `policy`.
///
/// Supported nodes include declared box/cylinder primitives, constructive
/// bodies, planar faces, groups, transforms, stretch, retained plane cuts and
/// extrusions to planes, and CSG operations
/// handled by the mesh Boolean pipeline. Refused CSG and stretch operations,
/// and lofts whose sections do not correspond or span no volume, report
/// [`Fidelity::EnvelopeOnly`] with structured diagnostics rather than
/// returning invented geometry.
/// The walk starts at the recipe root and visits children depth-first in
/// operand order.
///
/// # Errors
///
/// Fails when a supported body cannot be tessellated. Bounded CSG refusals and
/// refused operations are recorded in the evaluation report.
pub fn evaluate(recipe: &Recipe, policy: &EvalPolicy) -> Result<Evaluation, EvalError> {
    evaluate_inner(recipe, policy, None)
}

/// Evaluates `recipe` under `policy`, reusing bodies from `cache`.
///
/// Bit-identical to [`evaluate`] by contract: bodies, source maps, and the
/// report agree exactly, except work counters such as
/// [`EvalCounters::tessellations`], [`EvalCounters::stretch_faces_split`],
/// [`EvalCounters::cache_hits`], and [`EvalCounters::cache_misses`], which
/// honestly describe how much work each run actually did. The cache is
/// caller-owned and survives across evaluations; entries key on content
/// fingerprints, so edited recipes re-tessellate exactly their changed nodes.
/// See [`crate::cache`] for the key design.
///
/// # Errors
///
/// Same contract as [`evaluate`].
pub fn evaluate_with_cache(
    recipe: &Recipe,
    policy: &EvalPolicy,
    cache: &mut EvalCache,
) -> Result<Evaluation, EvalError> {
    cache.begin_generation();
    evaluate_inner(recipe, policy, Some(cache))
}

fn evaluate_inner(
    recipe: &Recipe,
    policy: &EvalPolicy,
    cache: Option<&mut EvalCache>,
) -> Result<Evaluation, EvalError> {
    let mut cx = EvalCx {
        recipe,
        policy,
        policy_fp: policy_fingerprint(policy),
        cache,
        instance_cache: HashMap::new(),
        bodies: Vec::new(),
        report: GeometryReport {
            attachments: Vec::new(),
            fidelity: Vec::new(),
            diagnostics: Vec::new(),
            csg_failures: Vec::new(),
            envelopes: Vec::new(),
            policy_curves: Vec::new(),
            refinements: Vec::new(),
            implicit_meshes: Vec::new(),
            counters: EvalCounters::default(),
            policy: *policy,
            schema_version: crate::EVAL_SCHEMA_VERSION,
        },
    };
    cx.walk(recipe.root(), &Placement3::IDENTITY, true, None)
        .map_err(|error| error.with_recipe_context(recipe))?;
    let ambiguous = recipe.ambiguous_sources();
    for placed in &mut cx.bodies {
        if !ambiguous.is_empty() {
            Rc::make_mut(&mut placed.body)
                .source_map
                .set_ambiguous_sources(ambiguous);
        }
    }
    // The output ledger describes what was emitted, not what was visited.
    for placed in &cx.bodies {
        let counters = &mut cx.report.counters;
        counters.bodies += 1;
        counters.faces += crate::len_u32(placed.body.mesh.faces().count());
        counters.vertices += crate::len_u32(placed.body.mesh.vertices().count());
        counters.source_map_bytes += placed.body.source_map.stats().approx_bytes as u64;
    }
    Ok(Evaluation {
        bodies: cx.bodies,
        report: cx.report,
    })
}

struct EvalCx<'a> {
    recipe: &'a Recipe,
    policy: &'a EvalPolicy,
    /// Fingerprint of `policy` (cache key component), computed once.
    policy_fp: u64,
    /// Cross-evaluation body cache, when the caller provided one.
    cache: Option<&'a mut EvalCache>,
    bodies: Vec<PlacedBody>,
    report: GeometryReport,
    /// Local-space evaluations keyed by definition and inherited slot context.
    instance_cache: HashMap<(NodeId, Option<SlotId>), Rc<Vec<PlacedBody>>>,
}

/// Use the same robust enumeration throughout each Boolean. Earlier cuts can
/// leave concave faces, so a fan is not a valid cover even when the original
/// operands were boxes. The split stage resolves skipped collinear boundary
/// corners back onto real mesh edges.
const CSG_TRIANGULATION: FaceTriangulation = FaceTriangulation::Robust;

/// One intermediate CSG mesh with the originating CSG operand for every face.
///
/// Boolean provenance names faces on the immediate left or right mesh. Keeping
/// this ID-keyed table alongside intermediate folds composes that local identity
/// back to the public CSG operand index.
struct CsgMesh {
    mesh: Mesh,
    operands: Vec<u16>,
    face_operands: HashMap<FaceId, u16>,
    surface_origins: BTreeMap<FaceId, SurfaceAncestry>,
    face_materials: BTreeMap<FaceId, SlotId>,
}

impl CsgMesh {
    fn operand(mesh: Mesh, index: usize) -> Self {
        let operand = u16::try_from(index).expect("IR validation bounds CSG operand counts");
        Self {
            operands: vec![operand],
            face_operands: mesh.faces().map(|face| (face, operand)).collect(),
            surface_origins: BTreeMap::new(),
            face_materials: BTreeMap::new(),
            mesh,
        }
    }

    fn combine(
        self,
        other: Self,
        op: BooleanOp,
        scratch: &mut BooleanScratch,
        diagnostics: &mut BooleanDiagnostics,
    ) -> Result<Self, Box<CsgCombineFailure>> {
        let output = boolean_mesh(
            &self.mesh,
            &other.mesh,
            op,
            BooleanParams::new(CSG_TRIANGULATION),
            scratch,
            diagnostics,
        )
        .map_err(|error| {
            Box::new(CsgCombineFailure {
                operation: op,
                left_operands: self.operands.clone(),
                right_operands: other.operands.clone(),
                source_operand: match &error {
                    BooleanError::OutputSurface(witness) => {
                        witness.source.and_then(|(side, face)| {
                            match side {
                                MeshSide::A => self.face_operands.get(&face),
                                MeshSide::B => other.face_operands.get(&face),
                            }
                            .copied()
                        })
                    }
                    _ => None,
                },
                error,
            })
        })?;
        let mut face_operands = HashMap::with_capacity(output.mesh.faces().count());
        let mut surface_origins = BTreeMap::new();
        let mut face_materials = BTreeMap::new();
        for &(face, side, source_face) in &output.face_provenance {
            let source = match side {
                MeshSide::A => &self,
                MeshSide::B => &other,
            };
            let operand = *source
                .face_operands
                .get(&source_face)
                .expect("boolean provenance references an input face");
            face_operands.insert(face, operand);
            if let Some(origin) = source.surface_origins.get(&source_face) {
                surface_origins.insert(face, origin.clone());
            }
            if let Some(slot) = source.face_materials.get(&source_face) {
                face_materials.insert(face, *slot);
            }
        }
        Ok(Self {
            mesh: output.mesh,
            operands: {
                let mut operands = self.operands;
                operands.extend(other.operands);
                operands
            },
            face_operands,
            surface_origins,
            face_materials,
        })
    }
}

#[derive(Debug)]
struct CsgCombineFailure {
    operation: BooleanOp,
    left_operands: Vec<u16>,
    right_operands: Vec<u16>,
    source_operand: Option<u16>,
    error: BooleanError,
}

/// Every operand of one Boolean, collected.
struct CsgOperands {
    /// The operand meshes present, in operand order.
    meshes: Vec<CsgMesh>,
    /// Operands whose subtrees reported a refusal.
    incomplete: Vec<usize>,
    /// Whether every operand produced a mesh.
    all_present: bool,
    /// World bounds of everything the operands evaluated.
    bounds: Aabb3,
}

/// One consumed CSG operand subtree.
struct CsgOperand {
    /// The folded operand mesh; `None` when the subtree emitted no bodies
    /// or its multi-body fold was refused.
    mesh: Option<CsgMesh>,
    /// World bounds of everything the subtree evaluated.
    bounds: Aabb3,
    /// Whether the subtree evaluated without any refusal below it. A
    /// partial subtree is still useful for inspection, but it is never a
    /// complete solid.
    complete: bool,
}

impl EvalCx<'_> {
    /// Walks one node under an accumulated world placement. When `emit` is
    /// false the walk only computes envelopes (used under CSG operands).
    /// Returns the node's world-space bounds, when known.
    fn walk(
        &mut self,
        node_id: NodeId,
        world: &Placement3,
        emit: bool,
        inherited_material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let node = self.recipe.node(node_id).expect("walked ids are validated");
        let material = node.material.or(inherited_material);
        match &node.kind {
            NodeKind::UvMap {
                child,
                mapping,
                options,
            } => {
                self.evaluate_uv_mapping(node_id, *child, *mapping, *options, world, emit, material)
            }
            NodeKind::OnWorkplane {
                support,
                child,
                attachment,
            } => self
                .evaluate_attachment(node_id, *support, *child, attachment, world, emit, material),
            NodeKind::PlaneCut {
                child,
                plane,
                side,
                cap,
            } => {
                self.evaluate_plane_cut(node_id, *child, *plane, *side, *cap, world, emit, material)
            }
            NodeKind::ExtrudeToPlane {
                profile,
                placement,
                plane,
            } => {
                let (profile, placement, plane) = (*profile, *placement, *plane);
                let body = self.body_cached(node_id, &Placement3::IDENTITY, |cx| {
                    crate::extrude::extrude_to_plane(
                        cx.recipe.profile(profile).expect("validated profile id"),
                        &placement,
                        plane,
                        cx.policy,
                        &cx.policy.section,
                    )
                    .map(|result| result.body)
                    .map_err(|error| {
                        EvalError::new(node_id, TessellateError::ExtrudeToPlane(Box::new(error)))
                    })
                })?;
                let body = self.place_body(node_id, body, world)?;
                let fidelity = self.body_fidelity(node_id, &[profile]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Extrude {
                profile,
                placement,
                height,
                caps,
            } => {
                let combined = *world * *placement;
                let (profile, height, caps) = (*profile, *height, *caps);
                let chart = node.surface_chart;
                let body = self.body_cached(node_id, world, |cx| {
                    let profile = cx.recipe.profile(profile).expect("validated profile id");
                    match chart {
                        Some(chart) => tessellate_extrude_with_chart(
                            profile, &combined, height, caps, chart, cx.policy,
                        ),
                        None => tessellate_extrude(profile, &combined, height, caps, cx.policy),
                    }
                    .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[profile]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Revolve {
                profile,
                placement,
                sweep,
                caps,
            } => {
                let combined = *world * *placement;
                let (profile, sweep, caps) = (*profile, *sweep, *caps);
                let chart = node.surface_chart;
                let body = self.body_cached(node_id, world, |cx| {
                    let profile = cx.recipe.profile(profile).expect("validated profile id");
                    match chart {
                        Some(chart) => tessellate_revolve_with_chart(
                            profile, &combined, sweep, caps, chart, cx.policy,
                        ),
                        None => tessellate_revolve(profile, &combined, sweep, caps, cx.policy),
                    }
                    .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[profile]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Loft {
                sections,
                policy: interpolation,
                caps,
            } => {
                let placed: Vec<(Placement3, &crate::profile::Profile2)> = sections
                    .iter()
                    .map(|section| {
                        (
                            *world * section.placement,
                            self.recipe
                                .profile(section.profile)
                                .expect("validated profile id"),
                        )
                    })
                    .collect();
                let caps = *caps;
                let profile_ids: Vec<ProfileId> =
                    sections.iter().map(|section| section.profile).collect();
                let chart = node.surface_chart;
                let body = self.body_cached(node_id, world, |cx| {
                    match chart {
                        Some(chart) => tessellate_loft_with_chart(
                            &placed,
                            *interpolation,
                            caps,
                            chart,
                            cx.policy,
                        ),
                        None => tessellate_loft(&placed, *interpolation, caps, cx.policy),
                    }
                    .map_err(|error| EvalError::new(node_id, error))
                });
                // Ruled loft refusals retain section envelopes. Smooth curves
                // can overshoot those bounds even for coplanar sections, so
                // every smooth refusal must propagate as an evaluation error.
                let body = match body {
                    Ok(body) => body,
                    Err(EvalError {
                        error: TessellateError::SectionMismatch { section },
                        ..
                    }) if *interpolation == crate::ir::LoftPolicy::Ruled => {
                        return Ok(self.record_loft_refusal(
                            node_id,
                            &placed,
                            "eval.loft.section_mismatch",
                            alloc::format!(
                                "loft section {section} does not correspond to section 0; \
                                 sections need the same hole count and the same segment \
                                 count per loop"
                            ),
                        ));
                    }
                    Err(EvalError {
                        error: TessellateError::DegenerateLoft,
                        ..
                    }) if *interpolation == crate::ir::LoftPolicy::Ruled => {
                        return Ok(self.record_loft_refusal(
                            node_id,
                            &placed,
                            "eval.loft.degenerate",
                            String::from("loft sections are coplanar and span no volume"),
                        ));
                    }
                    Err(error) => return Err(error),
                };
                let fidelity = self.body_fidelity(node_id, &profile_ids);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Sweep {
                profile,
                path,
                section,
                caps,
            } => {
                let path = path.clone();
                let section = section.clone();
                let caps = *caps;
                let profile = *profile;
                let chart = node.surface_chart;
                let body = self.body_cached(node_id, world, |cx| {
                    crate::tessellate::tessellate_path_sweep(
                        cx.recipe.profile(profile).expect("validated profile id"),
                        world,
                        &path,
                        &section,
                        caps,
                        chart,
                        cx.policy,
                    )
                    .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[profile]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::PlanarFace { profile, placement } => {
                let combined = *world * *placement;
                let profile = *profile;
                let body = self.body_cached(node_id, world, |cx| {
                    tessellate_planar_face(
                        cx.recipe.profile(profile).expect("validated profile id"),
                        &combined,
                        cx.policy,
                    )
                    .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[profile]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Primitive { spec, placement } => {
                let combined = *world * *placement;
                let spec = *spec;
                let body = self.body_cached(node_id, world, |cx| {
                    tessellate_primitive(spec, &combined, cx.policy)
                        .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Group { children } => {
                let children = children.clone();
                let mut bounds = Aabb3::EMPTY;
                for child in children {
                    let b = self.walk(child, world, emit, material)?;
                    bounds.union(&b);
                }
                Ok(bounds)
            }
            NodeKind::Transform { child, xf } => {
                let combined = *world * *xf;
                let child = *child;
                self.walk(child, &combined, emit, material)
            }
            NodeKind::EdgeFinish {
                child,
                selection,
                policy,
            } => {
                self.evaluate_edge_finish(node_id, *child, selection, policy, world, emit, material)
            }
            NodeKind::Csg { op, operands } => {
                let op = *op;
                let operands = operands.clone();
                self.evaluate_csg(node_id, op, &operands, world, emit, material)
            }
            NodeKind::Pocket {
                base,
                profile,
                end,
                depth,
                tag: _,
            } => {
                let (base, profile, end, depth) = (*base, *profile, *end, *depth);
                self.evaluate_pocket(node_id, base, profile, end, depth, world, emit, material)
            }
            NodeKind::AxialFinish { .. } => {
                let extrusion = crate::ir::finished_extrusion(self.recipe.nodes(), node_id)
                    .expect("validated axial finish base");
                // The finished surfaces remain the extrusion's; an
                // unlabelled extrusion's take the finish's label.
                let label = self.recipe.source_of(extrusion);
                let extrusion = self
                    .recipe
                    .node(extrusion)
                    .expect("validated axial finish base");
                let NodeKind::Extrude {
                    profile,
                    placement,
                    height,
                    ..
                } = extrusion.kind
                else {
                    unreachable!("an axial finish chain ends at an extrusion");
                };
                let (combined, chart) = (*world * placement, extrusion.surface_chart);
                let body = self.body_cached(node_id, world, |cx| {
                    let profile = cx
                        .finished_profile(node_id, profile)
                        .map_err(|error| EvalError::new(node_id, error))?;
                    let mut body = match chart {
                        Some(chart) => tessellate_extrude_with_chart(
                            &profile,
                            &combined,
                            height,
                            CapMode::Both,
                            chart,
                            cx.policy,
                        ),
                        None => tessellate_extrude(
                            &profile,
                            &combined,
                            height,
                            CapMode::Both,
                            cx.policy,
                        ),
                    }
                    .map_err(|error| EvalError::new(node_id, error))?;
                    if let Some(label) = label {
                        body.source_map.bind_source(label);
                    }
                    Ok(body)
                })?;
                let fidelity = self.body_fidelity(node_id, &[profile]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Bore {
                base,
                entry,
                direction,
                steps,
                tag: _,
                clearance: _,
            } => {
                let axis = normalize(*direction).expect("validated direction");
                // Each step from inside the one before, so no two caps
                // coincide; the first from back out of the base.
                let (entry, steps) = (*entry, steps.clone());
                self.evaluate_drilled(node_id, *base, world, emit, material, |reach| {
                    let mut start = -reach(entry, axis, steps[0].radius);
                    let mut cylinders = Vec::with_capacity(steps.len());
                    for (index, step) in steps.iter().enumerate() {
                        let (end, far) = match step.end {
                            BoreEnd::Depth(depth) if index + 1 == steps.len() => {
                                (depth, Some(Feature::BoreFloor))
                            }
                            BoreEnd::Depth(depth) => {
                                let step = u16::try_from(index).expect("at most 256 steps");
                                (depth, Some(Feature::BoreShoulder { step }))
                            }
                            BoreEnd::Through => (reach(entry, axis, step.radius), None),
                        };
                        cylinders.push(Cylinder {
                            point: entry,
                            axis,
                            radius: step.radius,
                            span: [start, end],
                            far,
                        });
                        start = 0.5 * (start.max(0.0) + end);
                    }
                    cylinders
                })
            }
            NodeKind::Passages {
                base,
                passages,
                tag: _,
                clearance: _,
            } => {
                let passages = passages.clone();
                self.evaluate_drilled(node_id, *base, world, emit, material, |reach| {
                    passages
                        .iter()
                        .map(|passage| {
                            let axis = normalize(passage.direction).expect("validated direction");
                            let reach = reach(passage.point, axis, passage.radius);
                            Cylinder {
                                point: passage.point,
                                axis,
                                radius: passage.radius,
                                span: [-reach, reach],
                                far: None,
                            }
                        })
                        .collect()
                })
            }
            NodeKind::GridSurface {
                points,
                rows,
                cols,
                close_u,
                close_w,
                thickness,
                placement,
            } => {
                let combined = *world * *placement;
                let points = points.clone();
                let (rows, cols) = (*rows, *cols);
                let (close_u, close_w, thickness) = (*close_u, *close_w, *thickness);
                let body = self.body_cached(node_id, world, |_| {
                    crate::tessellate::tessellate_grid(
                        &points, rows, cols, close_u, close_w, thickness, &combined,
                    )
                    .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::MeshImport { import, placement } => {
                let placement = *world * *placement;
                let import = *import;
                let body = self.body_cached(node_id, world, |cx| {
                    let source = cx.recipe.import(import).expect("validated import id");
                    let mesh = crate::import_mesh::transform(source, &placement)
                        .map_err(|error| EvalError::new(node_id, error))?;
                    let face_features = alloc::vec![Feature::Imported; mesh.faces().count()];
                    let vertex_features = alloc::vec![Feature::Imported; mesh.vertices().count()];
                    let source_map =
                        crate::source_map::SourceMap::new(&mesh, face_features, vertex_features);
                    Ok(TessellatedBody {
                        mesh,
                        source_map,
                        face_materials: BTreeMap::new(),
                        sweep_checks: None,
                        path_sampling: None,
                        loft_sampling: None,
                        implicit: None,
                        refinement: None,
                    })
                })?;
                let fidelity = self.body_fidelity(node_id, &[]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::Implicit {
                field,
                bounds,
                placement,
            } => {
                let combined = *world * *placement;
                let (field, bounds) = (field.clone(), *bounds);
                let body = self.body_cached(node_id, world, |cx| {
                    crate::implicit::tessellate(&field, bounds, &combined, &cx.policy.implicit)
                        .map_err(|error| EvalError::new(node_id, error))
                })?;
                let fidelity = self.body_fidelity(node_id, &[]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            NodeKind::StretchVertices { child, steps } => {
                self.evaluate_stretch_vertices(node_id, *child, steps, world, emit, material)
            }
            NodeKind::Stretch {
                child,
                plane,
                length,
            } => self.evaluate_stretch(node_id, *child, plane, *length, world, emit, material),
            NodeKind::Mirror { child, plane } => {
                let reflection = reflection_placement(plane);
                let combined = *world * reflection;
                let child = *child;
                // The reflecting placement composes downward; body
                // tessellation detects the negative determinant and
                // reverses face loops to keep outward orientation.
                self.walk(child, &combined, emit, material)
            }
            NodeKind::Instance { of, placement } => {
                let of = *of;
                let placement = *world * *placement;
                let local = if let Some(cached) = self.instance_cache.get(&(of, material)) {
                    Rc::clone(cached)
                } else {
                    // Evaluate the definition once in local space.
                    let taken = core::mem::take(&mut self.bodies);
                    let errors_before = self.error_count();
                    self.walk(of, &Placement3::IDENTITY, true, material)?;
                    let local: Vec<PlacedBody> = core::mem::replace(&mut self.bodies, taken);
                    let rc = Rc::new(local);
                    // A partial definition must replay its refusal on every
                    // occurrence so a consuming Boolean cannot treat it as complete.
                    if self.error_count() == errors_before {
                        self.instance_cache.insert((of, material), Rc::clone(&rc));
                    }
                    rc
                };
                let fidelity = self.body_fidelity(node_id, &[]);
                let mut bounds = Aabb3::EMPTY;
                for source in local.iter() {
                    let body = instantiate(&source.body, &placement)
                        .map_err(|error| EvalError::new(node_id, error))?;
                    let body = Rc::new(body);
                    bounds.union(&mesh_bounds(&body.mesh));
                    self.report.fidelity.push((node_id, fidelity));
                    if emit {
                        self.bodies.push(PlacedBody {
                            node: node_id,
                            material: source.material,
                            body,
                        });
                    }
                }
                Ok(bounds)
            }
        }
    }

    fn evaluate_uv_mapping(
        &mut self,
        node_id: NodeId,
        child: NodeId,
        mapping: crate::ir::UvMapping,
        options: crate::ir::UvMappingOptions,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let taken = core::mem::take(&mut self.bodies);
        let errors_before = self.error_count();
        let envelopes_before = self.report.envelopes.len();
        // Mapping belongs to this local occurrence, never the shared child.
        // Visit the child even on cache hits to retain all child diagnostics.
        let result = self.walk(child, &Placement3::IDENTITY, true, None);
        let collected = core::mem::replace(&mut self.bodies, taken);
        for (_, bounds) in &mut self.report.envelopes[envelopes_before..] {
            *bounds = placed_bounds(*bounds, world);
        }
        result?;
        if self.error_count() != errors_before || collected.is_empty() {
            return Err(EvalError::new(
                node_id,
                TessellateError::IncompleteUvMapping,
            ));
        }
        let key = (collected.len() == 1)
            .then(|| self.cache_key(node_id, &Placement3::IDENTITY))
            .flatten();
        let cached = self.lookup_cached_body(key.as_ref());
        let mut mapped = Vec::with_capacity(collected.len());
        if let Some(body) = cached {
            mapped.push((body, collected[0].material));
        } else {
            let mut scratch = exedra_mesh_ops::uv::UvAuthoringScratch::default();
            for placed in collected {
                let mut body = (*placed.body).clone();
                let mut edit = body.mesh.edit();
                let output = exedra_mesh_ops::uv::map_uvs_with_scratch(
                    &mut edit,
                    &exedra_mesh_ops::uv::UvMappingParams {
                        scope: exedra_mesh_ops::uv::UvScope::WholeMesh,
                        mapping,
                        options,
                        write_missing_only: false,
                    },
                    &mut scratch,
                )
                .map_err(|error| EvalError::new(node_id, TessellateError::UvMapping(error)))?;
                let _: () = edit.finish();
                body.source_map = body.source_map.repinned(&body.mesh);
                self.report.counters.uv_seam_corners_adjusted += output.seam_corners_adjusted;
                self.report.counters.uv_pole_corners_repaired += output.pole_corners_repaired;
                self.report.counters.uv_corners_unchanged += output.corners_unchanged;
                self.report.counters.uv_mapping_passes += 1;
                self.report.counters.uv_corners_written += output.corners_written;
                self.report.counters.uv_fallback_faces += output.fallback_faces.len() as u64;
                mapped.push((Rc::new(body), placed.material));
            }
            if let (Some(cache), Some(key), [(body, _)]) =
                (self.cache.as_deref_mut(), key, mapped.as_slice())
            {
                cache.insert(key, Rc::clone(body));
            }
        }
        let placed = mapped
            .into_iter()
            .map(|(body, child_material)| {
                self.place_body(node_id, body, world)
                    .map(|body| (body, child_material))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let mut bounds = Aabb3::EMPTY;
        for (body, child_material) in placed {
            let fidelity = self.body_fidelity(node_id, &[]);
            bounds.union(&self.finish_body(
                node_id,
                body,
                emit,
                fidelity,
                child_material.or(material),
            ));
        }
        Ok(bounds)
    }

    fn evaluate_edge_finish(
        &mut self,
        node_id: NodeId,
        child: NodeId,
        selection: &EdgeSelection,
        policy: &RoundPolicy,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let taken = core::mem::take(&mut self.bodies);
        let errors_before = self.error_count();
        // Finishing owns local geometry. Ancestor defaults are resolved only
        // after cache lookup, and ancestor placement applies after rounding.
        let child_result = self.walk(child, &Placement3::IDENTITY, true, None);
        let collected = core::mem::replace(&mut self.bodies, taken);
        let local_bounds = child_result?;
        let bounds = placed_bounds(local_bounds, world);
        if self.error_count() != errors_before || collected.len() != 1 {
            return Ok(self.record_edge_finish_refusal(
                node_id,
                bounds,
                "eval.edge_finish.incomplete_child",
                String::from("edge finishing requires exactly one completely evaluated child body"),
            ));
        }
        let key = self.cache_key(node_id, &Placement3::IDENTITY);
        let cached = if let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key.as_ref()) {
            let hit = cache.get(key);
            if hit.is_some() {
                self.report.counters.cache_hits += 1;
            } else {
                self.report.counters.cache_misses += 1;
            }
            hit
        } else {
            None
        };
        let body = if let Some(body) = cached {
            body
        } else {
            let placed = &collected[0];
            let (mut body, stats) = match finish_edges(&placed.body, selection, policy) {
                Ok(result) => result,
                Err(error) => {
                    return Ok(self.record_edge_finish_refusal(
                        node_id,
                        bounds,
                        error.code(),
                        alloc::format!("{error}"),
                    ));
                }
            };
            if let Some(slot) = placed.material {
                for face in body.mesh.faces() {
                    body.face_materials.entry(face).or_insert(slot);
                }
            }
            self.report.counters.edge_finish_passes += 1;
            self.report.counters.edge_finish_faces +=
                u64::from(stats.strip_faces) + u64::from(stats.patch_faces);
            self.report.counters.tessellations += 1;
            let body = Rc::new(body);
            if let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key) {
                cache.insert(key, Rc::clone(&body));
            }
            body
        };
        let body = if *world == Placement3::IDENTITY {
            body
        } else {
            Rc::new(instantiate(&body, world).map_err(|error| EvalError::new(node_id, error))?)
        };
        let fidelity = self.body_fidelity(node_id, &[]);
        Ok(self.finish_body(node_id, body, emit, fidelity, material))
    }

    fn record_edge_finish_refusal(
        &mut self,
        node: NodeId,
        bounds: Aabb3,
        code: &'static str,
        message: String,
    ) -> Aabb3 {
        self.report.counters.edge_finish_refusals += 1;
        self.report.counters.envelope_only += 1;
        self.report.fidelity.push((node, Fidelity::EnvelopeOnly));
        if !bounds.is_empty() {
            self.report.envelopes.push((node, bounds));
        }
        self.push_diagnostic(node, Severity::Error, code, message);
        bounds
    }

    fn evaluate_attachment(
        &mut self,
        node: NodeId,
        support: NodeId,
        child: NodeId,
        attachment: &crate::workplane::WorkplaneAttachment,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let taken = core::mem::take(&mut self.bodies);
        let errors_before = self.error_count();
        let result = self.walk(support, &Placement3::IDENTITY, true, None);
        let collected = core::mem::replace(&mut self.bodies, taken);
        result?;
        let fail = |error| EvalError::new(node, error);
        if self.error_count() != errors_before {
            return Err(fail(TessellateError::IncompleteAttachmentSupport));
        }
        let [support_body] = collected.as_slice() else {
            return Err(fail(TessellateError::AttachmentSupportCount {
                actual: crate::len_u32(collected.len()),
            }));
        };
        if attachment.surface.source().is_some_and(|source| {
            self.recipe
                .ambiguous_sources()
                .iter()
                .any(|label| label == source)
        }) {
            return Err(fail(TessellateError::Attachment(
                crate::workplane::WorkplaneFailure {
                    selection: attachment.surface.selection(),
                    kind: crate::workplane::WorkplaneError::AmbiguousSelection,
                    evidence: crate::workplane::WorkplaneEvidence::DuplicateSource {
                        source: attachment
                            .surface
                            .source()
                            .expect("qualified selector")
                            .into(),
                    },
                },
            )));
        }
        let frame = attachment
            .resolve(&support_body.body, &self.policy.workplane)
            .map_err(|error| fail(TessellateError::Attachment(error)))?;
        let combined = *world * frame.frame();
        self.report.attachments.push(AttachmentResolution {
            node,
            support,
            frame: frame.frame(),
            selected_faces: crate::len_u32(frame.faces().len()),
            max_plane_deviation: frame.max_plane_deviation(),
        });
        let fidelity = self.body_fidelity(node, &[]);
        self.report.fidelity.push((node, fidelity));
        self.walk(child, &combined, emit, material)
    }

    fn place_body(
        &self,
        node: NodeId,
        body: Rc<TessellatedBody>,
        world: &Placement3,
    ) -> Result<Rc<TessellatedBody>, EvalError> {
        if *world == Placement3::IDENTITY {
            Ok(body)
        } else {
            instantiate(&body, world)
                .map(Rc::new)
                .map_err(|error| EvalError::new(node, error))
        }
    }

    fn evaluate_plane_cut(
        &mut self,
        node: NodeId,
        child: NodeId,
        plane: crate::ir::Plane3,
        side: crate::ir::PlaneSide,
        cap: crate::section::CutCap,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        // Evaluate the child locally and without ancestor defaults. Replay its
        // diagnostics even on a cut-cache hit; never turn a partial child into
        // an apparently complete solid.
        let taken = core::mem::take(&mut self.bodies);
        let errors_before = self.error_count();
        let result = self.walk(child, &Placement3::IDENTITY, true, None);
        let collected = core::mem::replace(&mut self.bodies, taken);
        result?;
        if self.error_count() != errors_before {
            return Err(EvalError::new(node, TessellateError::IncompletePlaneCut));
        }
        // The body cache stores one nonempty body. Multi-body and empty cuts
        // still reuse child evaluations but do not masquerade as singleton hits.
        let key = (collected.len() == 1)
            .then(|| self.cache_key(node, &Placement3::IDENTITY))
            .flatten();
        let cached = if let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key.as_ref()) {
            let hit = cache.get(key);
            if hit.is_some() {
                self.report.counters.cache_hits += 1;
            } else {
                self.report.counters.cache_misses += 1;
            }
            hit
        } else {
            None
        };
        let mut bounds = Aabb3::EMPTY;
        for placed in collected {
            let body = if let Some(body) = &cached {
                Some(Rc::clone(body))
            } else {
                let split = crate::section::split_labelled(
                    &placed.body,
                    plane,
                    &self.policy.section,
                    cap,
                    self.recipe.source_of(node),
                )
                .map_err(|error| EvalError::new(node, TessellateError::PlaneCut(error)))?;
                self.report.counters.tessellations += 1;
                match side {
                    crate::ir::PlaneSide::Negative => split.negative,
                    crate::ir::PlaneSide::Positive => split.positive,
                }
                .map(Rc::new)
            };
            if let Some(body) = body {
                if cached.is_none()
                    && let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key)
                {
                    cache.insert(key, Rc::clone(&body));
                }
                let body = self.place_body(node, body, world)?;
                let fidelity = self.body_fidelity(node, &[]);
                bounds.union(&self.finish_body(
                    node,
                    body,
                    emit,
                    fidelity,
                    placed.material.or(material),
                ));
            }
        }
        Ok(bounds)
    }

    fn evaluate_stretch_vertices(
        &mut self,
        node_id: NodeId,
        child: NodeId,
        steps: &[crate::ir::VertexStretchStep],
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        if steps.iter().all(|step| step.length == 0.0) {
            let bounds = self.walk(child, world, emit, material)?;
            let fidelity = self.body_fidelity(node_id, &[]);
            self.report.fidelity.push((node_id, fidelity));
            return Ok(bounds);
        }
        let taken = core::mem::take(&mut self.bodies);
        let errors_before = self.error_count();
        // Revisit the child even on a cache hit to retain its report. Ancestor
        // material defaults belong to this occurrence, not the cached body.
        let envelopes_before = self.report.envelopes.len();
        let child_result = self.walk(child, &Placement3::IDENTITY, true, None);
        let collected = core::mem::replace(&mut self.bodies, taken);
        // Child diagnostics share the local evaluation frame. Place only the
        // newly recorded envelopes, leaving earlier occurrences untouched.
        for (_, bounds) in &mut self.report.envelopes[envelopes_before..] {
            *bounds = placed_bounds(*bounds, world);
        }
        let bounds = placed_bounds(child_result?, world);
        if self.error_count() != errors_before || collected.is_empty() {
            return Ok(self.record_stretch_refusal(
                node_id,
                bounds,
                "eval.stretch_vertices.incomplete_child",
                "vertex stretching requires a completely evaluated nonempty child",
            ));
        }
        let key = (collected.len() == 1)
            .then(|| self.cache_key(node_id, &Placement3::IDENTITY))
            .flatten();
        let cached = self.lookup_cached_body(key.as_ref());
        let mut stretched = Vec::with_capacity(collected.len());
        if let Some(body) = cached {
            stretched.push((body, collected[0].material));
        } else {
            for placed in collected {
                match crate::stretch::stretch_body_vertices(&placed.body, steps) {
                    Ok(body) => {
                        self.report.counters.vertex_stretch_passes += 1;
                        stretched.push((Rc::new(body), placed.material));
                    }
                    Err(error) => {
                        let code = crate::stretch::vertex_refusal_code(error);
                        return Ok(self.record_stretch_refusal(
                            node_id,
                            bounds,
                            code,
                            alloc::format!("{error}"),
                        ));
                    }
                }
            }
            if let (Some(cache), Some(key), [(body, _)]) =
                (self.cache.as_deref_mut(), key, stretched.as_slice())
            {
                cache.insert(key, Rc::clone(body));
            }
        }
        let mut result_bounds = Aabb3::EMPTY;
        // Placement can itself refuse; prepare every body before emitting any.
        let placed = stretched
            .into_iter()
            .map(|(body, material)| {
                self.place_body(node_id, body, world)
                    .map(|body| (body, material))
            })
            .collect::<Result<Vec<_>, _>>()?;
        for (body, child_material) in placed {
            let fidelity = self.body_fidelity(node_id, &[]);
            result_bounds.union(&self.finish_body(
                node_id,
                body,
                emit,
                fidelity,
                child_material.or(material),
            ));
        }
        Ok(result_bounds)
    }

    fn evaluate_stretch(
        &mut self,
        node_id: NodeId,
        child: NodeId,
        plane: &crate::ir::Plane3,
        length: f64,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        if length == 0.0 {
            let bounds = self.walk(child, world, emit, material)?;
            let fidelity = self.body_fidelity(node_id, &[]);
            self.report.fidelity.push((node_id, fidelity));
            return Ok(bounds);
        }
        match crate::stretch::exact_plan(self.recipe, child, plane, length, world) {
            Ok(Some(plan)) => {
                let (profiles, material) = self.record_exact_stretch_child(child, material);
                let body = self.body_cached(node_id, world, |cx| {
                    plan.tessellate(cx.policy)
                        .map_err(|error| EvalError::new(node_id, error))
                })?;
                self.report.counters.stretch_exact += plan.stretch_nodes();
                let fidelity = self.body_fidelity(node_id, &profiles);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            Err(refusal) => self.finish_stretch_refusal(
                node_id,
                child,
                world,
                refusal.code(),
                refusal.message(),
                material,
            ),
            Ok(None) => {
                // General stretch consumes child bodies just like CSG does:
                // their evaluation work and fidelity stay visible, but their
                // pre-deformation meshes are not emitted alongside the result.
                let taken = core::mem::take(&mut self.bodies);
                self.walk(child, world, true, material)?;
                let collected: Vec<PlacedBody> = core::mem::replace(&mut self.bodies, taken);
                let mut bounds = Aabb3::EMPTY;
                for placed in &collected {
                    bounds.union(&mesh_bounds(&placed.body.mesh));
                }
                if collected.is_empty() {
                    return Ok(self.record_stretch_refusal(
                        node_id,
                        bounds,
                        "eval.stretch.empty_child",
                        "the stretch child produced no body",
                    ));
                }

                // UV-extension diagnostics are part of the report while the
                // cache stores only bodies. Keep mapped mesh stretches out of
                // that cache until its value can carry deterministic stats;
                // otherwise a warm run would hide an unmapped-face note.
                let cacheable = collected.len() == 1
                    && collected[0]
                        .body
                        .mesh
                        .attrs()
                        .sparse(exedra_mesh::attr::CORNER_UV)
                        .is_none();
                let key = cacheable.then(|| self.cache_key(node_id, world)).flatten();
                let cached = self.lookup_cached_body(key.as_ref());

                let mut stretched = Vec::with_capacity(collected.len());
                let mut stats = crate::stretch::MeshStretchStats::default();
                if let Some(body) = cached {
                    stretched.push((body, collected[0].material));
                } else {
                    for placed in collected {
                        match crate::stretch::stretch_mesh(
                            &placed.body,
                            plane,
                            length,
                            world,
                            self.policy,
                        ) {
                            Ok((body, body_stats)) => {
                                stats.split_faces += body_stats.split_faces;
                                stats.band_faces += body_stats.band_faces;
                                stats.uv_unmapped_faces += body_stats.uv_unmapped_faces;
                                stretched.push((Rc::new(body), placed.material));
                                self.report.counters.tessellations += 1;
                            }
                            Err(refusal) => {
                                return Ok(self.record_stretch_refusal(
                                    node_id,
                                    bounds,
                                    refusal.code(),
                                    refusal.message(),
                                ));
                            }
                        }
                    }
                    if let (Some(cache), Some(key), [(body, _)]) =
                        (self.cache.as_deref_mut(), key, stretched.as_slice())
                    {
                        cache.insert(key, Rc::clone(body));
                    }
                }
                self.report.counters.stretch_mesh += 1;
                self.report.counters.stretch_faces_split += stats.split_faces;
                self.report.counters.stretch_band_faces += stats.band_faces;
                self.report.counters.stretch_uv_unmapped_faces += stats.uv_unmapped_faces;
                if stats.uv_unmapped_faces > 0 {
                    self.push_diagnostic(
                        node_id,
                        Severity::Note,
                        "eval.stretch.uv_unmapped",
                        alloc::format!(
                            "{} stretched face(s) had no determinate planar UV extension",
                            stats.uv_unmapped_faces
                        ),
                    );
                }
                let mut result_bounds = Aabb3::EMPTY;
                for (body, material) in stretched {
                    let fidelity = self.body_fidelity(node_id, &[]);
                    result_bounds.union(&self.finish_body(node_id, body, emit, fidelity, material));
                }
                Ok(result_bounds)
            }
        }
    }

    /// Replays the fidelity footprint that an exact stretch rewrite bypasses.
    /// Transform nodes do not record their own fidelity in the ordinary walk;
    /// the underlying body does, including any profile policy attribution.
    fn record_exact_stretch_child(
        &mut self,
        child: NodeId,
        inherited: Option<SlotId>,
    ) -> (Vec<ProfileId>, Option<SlotId>) {
        let node = self.recipe.node(child).expect("stretch child is validated");
        let material = node.material.or(inherited);
        match node.kind.clone() {
            NodeKind::Transform { child, .. } => self.record_exact_stretch_child(child, material),
            NodeKind::Stretch {
                child: nested_child,
                ..
            } => {
                let (profiles, material) = self.record_exact_stretch_child(nested_child, material);
                let fidelity = self.body_fidelity(child, &profiles);
                self.report.fidelity.push((child, fidelity));
                (profiles, material)
            }
            kind => {
                let profiles = match kind {
                    NodeKind::Extrude { profile, .. } => alloc::vec![profile],
                    _ => Vec::new(),
                };
                let fidelity = self.body_fidelity(child, &profiles);
                self.report.fidelity.push((child, fidelity));
                (profiles, material)
            }
        }
    }

    fn finish_stretch_refusal(
        &mut self,
        node_id: NodeId,
        child: NodeId,
        world: &Placement3,
        code: &'static str,
        message: &'static str,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let bounds = self.walk(child, world, false, material)?;
        Ok(self.record_stretch_refusal(node_id, bounds, code, message))
    }

    /// Reports a loft the tessellator refused as envelope-only, with the
    /// envelope taken from the placed section rings.
    fn record_loft_refusal(
        &mut self,
        node_id: NodeId,
        sections: &[(Placement3, &crate::profile::Profile2)],
        code: &'static str,
        message: String,
    ) -> Aabb3 {
        let mut bounds = Aabb3::EMPTY;
        for (placement, profile) in sections {
            if let Ok(rings) =
                crate::discretize::discretize_profile(profile, &self.policy.discretize)
            {
                for ring in core::iter::once(&rings.outer).chain(rings.holes.iter()) {
                    for point in &ring.points {
                        let r = &placement.rows;
                        bounds.include([
                            r[0][0] * point[0] + r[0][1] * point[1] + r[0][3],
                            r[1][0] * point[0] + r[1][1] * point[1] + r[1][3],
                            r[2][0] * point[0] + r[2][1] * point[1] + r[2][3],
                        ]);
                    }
                }
            }
        }
        self.report.counters.envelope_only += 1;
        self.report.fidelity.push((node_id, Fidelity::EnvelopeOnly));
        if !bounds.is_empty() {
            self.report.envelopes.push((node_id, bounds));
        }
        self.push_diagnostic(node_id, Severity::Error, code, message);
        bounds
    }

    fn record_stretch_refusal(
        &mut self,
        node_id: NodeId,
        bounds: Aabb3,
        code: &'static str,
        message: impl Into<String>,
    ) -> Aabb3 {
        self.report.counters.envelope_only += 1;
        self.report.counters.stretch_refusals += 1;
        self.report.fidelity.push((node_id, Fidelity::EnvelopeOnly));
        if !bounds.is_empty() {
            self.report.envelopes.push((node_id, bounds));
        }
        self.push_diagnostic(node_id, Severity::Error, code, message.into());
        bounds
    }

    /// Evaluates one operand subtree into its bodies (world-placed),
    /// folding multi-body operands into one mesh by union.
    ///
    /// The subtree's bodies alone do not say whether it evaluated: a group
    /// with one refused child still emits the others. The returned operand
    /// therefore carries an explicit completeness verdict, so a Boolean
    /// never consumes a partial preview as if it were the whole solid.
    fn collect_operand_mesh(
        &mut self,
        node_id: NodeId,
        index: usize,
        operand: NodeId,
        world: &Placement3,
        scratch: &mut BooleanScratch,
        diagnostics: &mut BooleanDiagnostics,
    ) -> Result<CsgOperand, EvalError> {
        let taken = core::mem::take(&mut self.bodies);
        let errors_before = self.error_count();
        // Resolve only assignments inside this subtree. The CSG occurrence's
        // default is applied after the cache lookup, so sharing its geometry
        // under different ancestor materials cannot retain a stale default.
        let bounds = self.walk(operand, world, true, None)?;
        let collected: Vec<PlacedBody> = core::mem::replace(&mut self.bodies, taken);
        // Every refusal below this operand is reported at `Error` severity;
        // none may have appeared for the subtree to count as complete.
        let complete = self.error_count() == errors_before;
        // Shared (cached) bodies clone their mesh for consumption; unshared
        // ones move it out without copying.
        let meshes: Vec<CsgMesh> = collected
            .into_iter()
            .map(|placed| {
                let face_materials = placed
                    .body
                    .mesh
                    .faces()
                    .filter_map(|face| placed.material_for_face(face).map(|slot| (face, slot)))
                    .collect();
                let surface_origins = placed
                    .body
                    .mesh
                    .faces()
                    .filter_map(|face| {
                        placed
                            .body
                            .source_map
                            .surface_ancestry(face)
                            .map(|origin| (face, origin.clone()))
                    })
                    .collect();
                let mesh = match Rc::try_unwrap(placed.body) {
                    Ok(body) => body.mesh,
                    Err(shared) => shared.mesh.clone(),
                };
                let mut mesh = CsgMesh::operand(mesh, index);
                mesh.face_materials = face_materials;
                mesh.surface_origins = surface_origins;
                mesh
            })
            .collect();
        let fan_unsafe: u64 = meshes
            .iter()
            .map(|mesh| fan_unsafe_faces(&mesh.mesh, CSG_TRIANGULATION))
            .sum();
        if fan_unsafe > 0 {
            self.report.counters.csg_fan_unsafe_faces += fan_unsafe;
            self.push_diagnostic(
                node_id,
                Severity::Warning,
                "eval.csg.fan_unsafe_faces",
                alloc::format!(
                    "operand {index} has {fan_unsafe} face(s) whose fan triangulation \
                     overlaps or inverts; the Boolean ran on that cover, so its result \
                     is not verified even where its volume is right"
                ),
            );
        }
        let mut meshes = meshes.into_iter();
        let mut mesh = meshes.next();
        for next in meshes {
            let Some(folded) = mesh else { break };
            mesh = match folded.combine(next, BooleanOp::Union, scratch, diagnostics) {
                Ok(merged) => Some(merged),
                Err(failure) => {
                    self.record_csg_failure(node_id, CsgFailureStage::OperandAssembly, *failure);
                    None
                }
            };
        }
        Ok(CsgOperand {
            mesh,
            bounds,
            complete,
        })
    }

    fn error_count(&self) -> usize {
        self.report
            .diagnostics
            .iter()
            .filter(|d| d.severity >= Severity::Error)
            .count()
    }

    /// Evaluates a CSG node through the mesh boolean pipeline.
    ///
    /// Success reports `Exact` fidelity, including a valid empty mesh. Any
    /// pipeline refusal (such as suspect patches) falls back to the
    /// envelope-only report — typed and visible, never silently wrong geometry.
    fn evaluate_csg(
        &mut self,
        node_id: NodeId,
        op: CsgOp,
        operands: &[NodeId],
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::default();

        // Every operand is walked, whatever the others did, so the report
        // describes the whole subtree exactly once.
        let mut meshes: Vec<CsgMesh> = Vec::with_capacity(operands.len());
        let mut incomplete: Vec<usize> = Vec::new();
        let mut all_present = true;
        let mut bounds = Aabb3::EMPTY;
        for (index, operand) in operands.iter().enumerate() {
            let collected = self.collect_operand_mesh(
                node_id,
                index,
                *operand,
                world,
                &mut scratch,
                &mut diagnostics,
            )?;
            bounds.union(&collected.bounds);
            if !collected.complete {
                incomplete.push(index);
            }
            match collected.mesh {
                Some(mesh) => meshes.push(mesh),
                None => all_present = false,
            }
        }
        self.combine_csg(
            node_id,
            op,
            CsgOperands {
                meshes,
                incomplete,
                all_present,
                bounds,
            },
            world,
            emit,
            material,
            scratch,
            diagnostics,
        )
    }

    /// Combines collected operand meshes, the first minus the rest for a
    /// difference, and emits the result, or the operands' envelope with
    /// the pipeline's diagnostics where they cannot be combined.
    #[expect(
        clippy::too_many_arguments,
        reason = "one evaluation step's context, as its callers hold it"
    )]
    fn combine_csg(
        &mut self,
        node_id: NodeId,
        op: CsgOp,
        operands: CsgOperands,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
        mut scratch: BooleanScratch,
        mut diagnostics: BooleanDiagnostics,
    ) -> Result<Aabb3, EvalError> {
        let CsgOperands {
            meshes,
            incomplete,
            all_present,
            bounds,
        } = operands;
        let operands_complete = incomplete.is_empty();

        // Cache lookup happens after the operand walks so the report is
        // identical either way; the key is content-addressed, so a hit is
        // exactly what the pipeline below would deterministically produce.
        // An incomplete operand never consults the cache: its result is
        // withheld, not looked up.
        let key = self.cache_key(node_id, world).filter(|_| operands_complete);
        let cached = if let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key.as_ref()) {
            let hit = cache.get(key);
            if hit.is_some() {
                self.report.counters.cache_hits += 1;
            } else {
                self.report.counters.cache_misses += 1;
            }
            hit
        } else {
            None
        };

        let combined: Option<Rc<TessellatedBody>> = if let Some(body) = cached {
            Some(body)
        } else if all_present && operands_complete {
            let boolean_op = match op {
                CsgOp::Union => BooleanOp::Union,
                CsgOp::Intersection => BooleanOp::Intersection,
                CsgOp::Difference => BooleanOp::Difference,
            };
            let mut iter = meshes.into_iter();
            let first = iter.next().expect("IR validation requires >= 2 operands");
            let output: Result<CsgMesh, Box<CsgCombineFailure>> = match op {
                CsgOp::Difference => {
                    // Difference is A minus the union of every subtrahend.
                    // A cutter with no positive-volume bounds overlap cannot
                    // remove any solid. Exclude it before the union: unrelated
                    // cutters may otherwise create a non-manifold contact.
                    let first_bounds = mesh_bounds(&first.mesh);
                    let mut cutters = iter.filter(|cutter| {
                        let bounds = mesh_bounds(&cutter.mesh);
                        (0..3).all(|axis| {
                            first_bounds.min[axis] < bounds.max[axis]
                                && bounds.min[axis] < first_bounds.max[axis]
                        })
                    });
                    if let Some(tail) = cutters.next() {
                        cutters
                            .try_fold(tail, |folded, next| {
                                folded.combine(
                                    next,
                                    BooleanOp::Union,
                                    &mut scratch,
                                    &mut diagnostics,
                                )
                            })
                            .and_then(|tail| {
                                first.combine(
                                    tail,
                                    BooleanOp::Difference,
                                    &mut scratch,
                                    &mut diagnostics,
                                )
                            })
                    } else {
                        Ok(first)
                    }
                }
                CsgOp::Union | CsgOp::Intersection => iter.try_fold(first, |folded, next| {
                    folded.combine(next, boolean_op, &mut scratch, &mut diagnostics)
                }),
            };
            let output = output
                .map_err(|failure| {
                    self.record_csg_failure(node_id, CsgFailureStage::Operation, *failure);
                })
                .ok();
            output.map(|output| {
                let mesh = output.mesh;
                // Operand attribution composes through every intermediate;
                // fine detail rides FACE_REGION from the originating face.
                let face_features: Vec<Feature> = mesh
                    .faces()
                    .map(|face| Feature::BooleanFace {
                        operand: *output
                            .face_operands
                            .get(&face)
                            .expect("every boolean output face has provenance"),
                    })
                    .collect();
                // Vertices carry no pipeline provenance of their own, so
                // attribution is derived: a vertex whose incident faces all
                // come from one operand belongs to it, and one where faces
                // of several operands meet lies on a cut curve.
                let mut vertex_operands: HashMap<exedra_mesh::VertexId, Option<u16>> =
                    HashMap::with_capacity(mesh.vertices().count());
                for face in mesh.faces() {
                    let operand = output.face_operands[&face];
                    for vertex in mesh.face_loop(face).filter_map(|he| mesh.to_vertex(he)) {
                        vertex_operands
                            .entry(vertex)
                            .and_modify(|owner| {
                                if *owner != Some(operand) {
                                    *owner = None;
                                }
                            })
                            .or_insert(Some(operand));
                    }
                }
                let vertex_features: Vec<Feature> = mesh
                    .vertices()
                    .map(|vertex| match vertex_operands.get(&vertex) {
                        Some(Some(operand)) => Feature::BooleanFace { operand: *operand },
                        _ => Feature::BooleanSeam,
                    })
                    .collect();
                let origins = mesh
                    .faces()
                    .map(|face| output.surface_origins.get(&face).cloned())
                    .collect();
                let source_map =
                    crate::source_map::SourceMap::new(&mesh, face_features, vertex_features)
                        .with_origins(origins);
                let body = Rc::new(TessellatedBody {
                    mesh,
                    source_map,
                    face_materials: output.face_materials,
                    sweep_checks: None,
                    path_sampling: None,
                    loft_sampling: None,
                    implicit: None,
                    refinement: None,
                });
                self.report.counters.tessellations += 1;
                if let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key) {
                    cache.insert(key, Rc::clone(&body));
                }
                body
            })
        } else {
            None
        };

        match combined {
            Some(body) => {
                let fidelity = self.body_fidelity(node_id, &[]);
                Ok(self.finish_body(node_id, body, emit, fidelity, material))
            }
            None => {
                // Typed fallback: envelope-only, with the pipeline's
                // diagnostics surfaced.
                self.report.counters.envelope_only += 1;
                self.report.fidelity.push((node_id, Fidelity::EnvelopeOnly));
                if !bounds.is_empty() {
                    self.report.envelopes.push((node_id, bounds));
                }
                for entry in diagnostics.entries() {
                    self.push_diagnostic(
                        node_id,
                        Severity::Warning,
                        "eval.csg.pipeline",
                        alloc::format!("{entry}"),
                    );
                }
                for index in incomplete {
                    self.push_diagnostic(
                        node_id,
                        Severity::Error,
                        "eval.csg.incomplete_operand",
                        alloc::format!(
                            "operand {index} did not evaluate completely; its partial \
                             geometry was not used as a Boolean operand"
                        ),
                    );
                }
                self.push_diagnostic(
                    node_id,
                    Severity::Error,
                    "eval.csg.unsupported",
                    String::from(
                        "CSG evaluation fell back to the operand envelope; \
                         see the preceding diagnostics",
                    ),
                );
                Ok(bounds)
            }
        }
    }

    /// Subtracts the pocket's region, extruded from beyond its cap down to
    /// its floor, from the base. The cutter reaches as far past the cap as
    /// the pocket goes in, so the cut never shares the cap's plane.
    #[expect(
        clippy::too_many_arguments,
        reason = "one node's parameters and its evaluation context"
    )]
    fn evaluate_pocket(
        &mut self,
        node_id: NodeId,
        base: NodeId,
        profile: ProfileId,
        end: ExtrusionEnd,
        depth: f64,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
    ) -> Result<Aabb3, EvalError> {
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::default();
        let collected =
            self.collect_operand_mesh(node_id, 0, base, world, &mut scratch, &mut diagnostics)?;
        let (extrusion, height) = crate::ir::pocketed_extrusion(self.recipe.nodes(), base)
            .expect("validated pocket base");
        let NodeKind::Extrude { placement, .. } = self
            .recipe
            .node(extrusion)
            .expect("validated pocket base")
            .kind
        else {
            unreachable!("a pocket chain ends at an extrusion");
        };
        let start = match end {
            ExtrusionEnd::End => height - depth,
            ExtrusionEnd::Start => -depth,
        };
        let cutter = tessellate_extrude(
            self.recipe.profile(profile).expect("validated profile id"),
            &(*world * placement * Placement3::translate(0.0, 0.0, start)),
            2.0 * depth,
            CapMode::Both,
            self.policy,
        )
        .map_err(|error| EvalError::new(node_id, error))?;
        // The cutter's cap at the pocket's depth is the floor; its surfaces
        // belong to the pocket node, so carry its label.
        let floor = match end {
            ExtrusionEnd::End => Feature::CapStart,
            ExtrusionEnd::Start => Feature::CapEnd,
        };
        let source: Option<alloc::sync::Arc<str>> =
            self.recipe.source_of(node_id).map(alloc::sync::Arc::from);
        let surface_origins = cutter
            .mesh
            .faces()
            .filter_map(|face| {
                let mut ancestry = cutter.source_map.surface_ancestry(face)?.clone();
                if ancestry.origin.feature == floor {
                    ancestry.origin.feature = Feature::PocketFloor;
                }
                ancestry.origin.source.clone_from(&source);
                Some((face, ancestry))
            })
            .collect();
        let mut cutter = CsgMesh::operand(cutter.mesh, 1);
        cutter.surface_origins = surface_origins;
        let mut bounds = collected.bounds;
        bounds.union(&mesh_bounds(&cutter.mesh));
        let all_present = collected.mesh.is_some();
        self.combine_csg(
            node_id,
            CsgOp::Difference,
            CsgOperands {
                meshes: collected.mesh.into_iter().chain([cutter]).collect(),
                incomplete: if collected.complete {
                    Vec::new()
                } else {
                    vec![0]
                },
                all_present,
                bounds,
            },
            world,
            emit,
            material,
            scratch,
            diagnostics,
        )
    }

    /// The profile of the extrusion an axial finish chain from `node`
    /// ends at, `profile`, with each finish applied, innermost first.
    fn finished_profile(
        &self,
        node: NodeId,
        profile: ProfileId,
    ) -> Result<crate::profile::Profile2, TessellateError> {
        let mut finishes = Vec::new();
        let mut at = node;
        while let NodeKind::AxialFinish {
            base,
            tag,
            finish,
            transition,
        } = self.recipe.node(at).expect("validated node").kind
        {
            finishes.push((tag, finish, transition));
            at = base;
        }
        let mut profile = self
            .recipe
            .profile(profile)
            .expect("validated profile id")
            .clone();
        for (tag, finish, transition) in finishes.into_iter().rev() {
            profile = crate::axial_finish::treated(
                &profile,
                tag,
                finish,
                transition,
                &self.policy.profile,
            )
            .map_err(TessellateError::AxialFinish)?;
        }
        Ok(profile)
    }

    /// Subtracts from `base` the cylinders `cylinders` lays out, given how
    /// far along an axis from a point a cylinder of some radius must reach
    /// to leave the base's bounds: a bore's steps or a node's passages.
    /// The cylinders' surfaces belong to this node, under its label; a
    /// cylinder's far cap, where it survives, is the feature it names.
    fn evaluate_drilled(
        &mut self,
        node_id: NodeId,
        base: NodeId,
        world: &Placement3,
        emit: bool,
        material: Option<SlotId>,
        cylinders: impl FnOnce(&dyn Fn([f64; 3], [f64; 3], f64) -> f64) -> Vec<Cylinder>,
    ) -> Result<Aabb3, EvalError> {
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::default();
        let collected =
            self.collect_operand_mesh(node_id, 0, base, world, &mut scratch, &mut diagnostics)?;
        let corners: Vec<[f64; 3]> = if collected.bounds.is_empty() {
            Vec::new()
        } else {
            let [lo, hi] = [collected.bounds.min, collected.bounds.max];
            (0..8)
                .map(|k| core::array::from_fn(|i| if k >> i & 1 == 0 { lo[i] } else { hi[i] }))
                .collect()
        };
        // A disk of `radius` about the axis, carried into world space, lies
        // farther from the point than every corner of the bounds once its
        // centre is as far as the farthest corner plus the disk's radius.
        let linear = world.rows.iter().flat_map(|row| &row[..3]);
        let stretch = libm::sqrt(linear.map(|v| v * v).sum::<f64>());
        let reach = |point: [f64; 3], axis: [f64; 3], radius: f64| {
            let origin = world.transform_point(point);
            let farthest = corners
                .iter()
                .map(|&corner| norm(sub(corner, origin)))
                .fold(0.0, f64::max);
            (farthest + stretch * radius) / norm(world.transform_vector(axis)) + radius
        };
        let source: Option<alloc::sync::Arc<str>> =
            self.recipe.source_of(node_id).map(alloc::sync::Arc::from);
        let all_present = collected.mesh.is_some();
        let mut meshes: Vec<_> = collected.mesh.into_iter().collect();
        let mut bounds = collected.bounds;
        for (index, cylinder) in cylinders(&reach).into_iter().enumerate() {
            let [start, end] = cylinder.span;
            if !(start.is_finite() && end.is_finite()) {
                return Err(EvalError::new(node_id, TessellateError::NonFiniteGeometry));
            }
            let seed = if cylinder.axis[0].abs() < 0.8 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            let x = normalize(cross(cylinder.axis, seed)).expect("the seed is off the axis");
            let frame = Placement3::from_axes(
                x,
                cross(cylinder.axis, x),
                cylinder.axis,
                add(cylinder.point, scale(cylinder.axis, start)),
            );
            let disk = crate::builders::circle(cylinder.radius)
                .map_err(|_| EvalError::new(node_id, TessellateError::NonFiniteGeometry))?;
            let cutter = tessellate_extrude(
                &disk,
                &(*world * frame),
                end - start,
                CapMode::Both,
                self.policy,
            )
            .map_err(|error| EvalError::new(node_id, error))?;
            let surface_origins = cutter
                .mesh
                .faces()
                .filter_map(|face| {
                    let mut ancestry = cutter.source_map.surface_ancestry(face)?.clone();
                    if ancestry.origin.feature == Feature::CapEnd
                        && let Some(far) = cylinder.far
                    {
                        ancestry.origin.feature = far;
                    }
                    ancestry.origin.source.clone_from(&source);
                    Some((face, ancestry))
                })
                .collect();
            let mut cutter = CsgMesh::operand(cutter.mesh, index + 1);
            cutter.surface_origins = surface_origins;
            bounds.union(&mesh_bounds(&cutter.mesh));
            meshes.push(cutter);
        }
        self.combine_csg(
            node_id,
            CsgOp::Difference,
            CsgOperands {
                meshes,
                incomplete: if collected.complete {
                    Vec::new()
                } else {
                    vec![0]
                },
                all_present,
                bounds,
            },
            world,
            emit,
            material,
            scratch,
            diagnostics,
        )
    }

    fn record_csg_failure(
        &mut self,
        node: NodeId,
        stage: CsgFailureStage,
        failure: CsgCombineFailure,
    ) {
        self.push_diagnostic(
            node,
            Severity::Error,
            "eval.csg.boolean_refused",
            alloc::format!(
                "{stage:?}: {:?} of operands {:?} and {:?} failed (source operand {:?}): {}",
                failure.operation,
                failure.left_operands,
                failure.right_operands,
                failure.source_operand,
                failure.error
            ),
        );
        self.report.csg_failures.push(CsgFailure {
            node,
            stage,
            operation: failure.operation,
            left_operands: failure.left_operands,
            right_operands: failure.right_operands,
            source_operand: failure.source_operand,
            error: failure.error,
        });
    }

    fn push_diagnostic(
        &mut self,
        node: NodeId,
        severity: Severity,
        code: &'static str,
        message: String,
    ) {
        let source = self.recipe.source_of(node).map(String::from);
        self.report.diagnostics.push(Diagnostic {
            severity,
            code,
            message,
            node: Some(node),
            source,
        });
    }

    /// Records refinement work and makes every incomplete stopping reason
    /// visible in the honest geometry report. The tessellated body carries
    /// the same value, which makes this replayable on cache hits.
    /// Records an implicit leaf's meshing report, warning when it is
    /// incomplete.
    fn record_implicit(&mut self, node: NodeId, report: exedra_isosurface::DelaunayReport) {
        self.report.implicit_meshes.push((node, report));
        if !report.is_complete() {
            self.push_diagnostic(
                node,
                Severity::Warning,
                "eval.implicit.incomplete",
                crate::implicit::incomplete_message(&report),
            );
        }
    }

    fn record_refinement(&mut self, node: NodeId, stats: RefineStats) {
        self.report.refinements.push((node, stats));
        if stats.budget_exhausted {
            self.push_diagnostic(
                node,
                Severity::Warning,
                "eval.refinement.budget_exhausted",
                alloc::format!(
                    "refinement exhausted its generated-point or internal-index budget after {} generated point(s)",
                    stats.steiner_points
                ),
            );
        }
        if stats.declined_insertions > 0 {
            self.push_diagnostic(
                node,
                Severity::Warning,
                "eval.refinement.declined_insertions",
                alloc::format!(
                    "{} refinement insertion(s) were declined",
                    stats.declined_insertions
                ),
            );
        }
        if stats.input_limited_triangles > 0 {
            self.push_diagnostic(
                node,
                Severity::Warning,
                "eval.refinement.input_limited",
                alloc::format!(
                    "{} triangle(s) remain limited by input boundary angles",
                    stats.input_limited_triangles
                ),
            );
        }
        if stats.remaining_bad_triangles > 0 {
            self.push_diagnostic(
                node,
                Severity::Warning,
                "eval.refinement.remaining_violations",
                alloc::format!(
                    "{} triangle(s) remain outside the requested quality bound",
                    stats.remaining_bad_triangles
                ),
            );
        }
    }

    /// Fidelity of a body node: frontend-declared conflicts win, then
    /// policy-defined curves, then exact. Policy usage lands in the report.
    fn body_fidelity(&mut self, node_id: NodeId, profiles: &[ProfileId]) -> Fidelity {
        let mut first_policy = None;
        for profile in profiles {
            let profile = self.recipe.profile(*profile).expect("validated profile id");
            for loop_ in core::iter::once(profile.outer()).chain(profile.holes().iter()) {
                for seg in loop_.segs() {
                    if let crate::profile::SegKind::PolicyTo { policy, .. } = &seg.kind {
                        if !self
                            .report
                            .policy_curves
                            .iter()
                            .any(|(n, p)| *n == node_id && p == policy)
                        {
                            self.report.policy_curves.push((node_id, *policy));
                        }
                        first_policy.get_or_insert(*policy);
                    }
                }
            }
        }
        // Declared spec conflicts win the classification, but policy usage
        // above is still fully attributed in the report.
        if let Some(issue) = self
            .recipe
            .node(node_id)
            .expect("walked ids are validated")
            .issue
        {
            return Fidelity::Conflicted(issue);
        }
        match first_policy {
            Some(policy) => Fidelity::PolicyDefined(policy),
            None => Fidelity::Exact,
        }
    }

    fn lookup_cached_body(&mut self, key: Option<&CacheKey>) -> Option<Rc<TessellatedBody>> {
        let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key) else {
            return None;
        };
        let body = cache.get(key);
        if body.is_some() {
            self.report.counters.cache_hits += 1;
        } else {
            self.report.counters.cache_misses += 1;
        }
        body
    }

    /// Cache key for `node` under `world`, when a cache is attached.
    fn cache_key(&self, node: NodeId, world: &Placement3) -> Option<CacheKey> {
        self.cache.as_ref()?;
        let fingerprint = self.recipe.fingerprint(node)?;
        let mut bits = [0_u64; 12];
        for (i, row) in world.rows.iter().enumerate() {
            for (j, value) in row.iter().enumerate() {
                bits[i * 4 + j] = value.to_bits();
            }
        }
        Some(CacheKey {
            node: fingerprint.0,
            world: bits,
            policy: self.policy_fp,
        })
    }

    /// Runs `build` through the cache: a hit returns the shared body; a
    /// miss builds, counts one tessellation, and (with a cache attached)
    /// stores the result for later evaluations.
    fn body_cached(
        &mut self,
        node_id: NodeId,
        world: &Placement3,
        build: impl FnOnce(&mut Self) -> Result<TessellatedBody, EvalError>,
    ) -> Result<Rc<TessellatedBody>, EvalError> {
        let key = self.cache_key(node_id, world);
        if let Some(body) = self.lookup_cached_body(key.as_ref()) {
            return Ok(body);
        }
        let mut body = build(self)?;
        if let Some(source) = self.recipe.source_of(node_id) {
            body.source_map.bind_source(source);
        }
        let body = Rc::new(body);
        self.report.counters.tessellations += 1;
        if let (Some(cache), Some(key)) = (self.cache.as_deref_mut(), key) {
            cache.insert(key, Rc::clone(&body));
        }
        Ok(body)
    }

    /// Records a successfully tessellated body and returns its bounds.
    fn finish_body(
        &mut self,
        node: NodeId,
        body: Rc<TessellatedBody>,
        emit: bool,
        fidelity: Fidelity,
        material: Option<SlotId>,
    ) -> Aabb3 {
        let mut bounds = Aabb3::EMPTY;
        let mesh = &body.mesh;
        for face in mesh.faces() {
            for he in mesh.face_loop(face) {
                if let Some(p) = mesh.to_vertex(he).and_then(|v| mesh.vertex_position(v)) {
                    bounds.include([f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]);
                }
            }
        }
        if let Some(stats) = body.refinement {
            self.record_refinement(node, stats);
        }
        if let Some(report) = body.implicit {
            self.record_implicit(node, report);
        }
        self.report.fidelity.push((node, fidelity));
        if emit {
            self.bodies.push(PlacedBody {
                node,
                material,
                body,
            });
        }
        bounds
    }
}

/// Faces whose fan from the first corner is not a valid cover: some fan
/// triangle winds against the face's Newell normal (a concave n-gon seen
/// from a reflex-adjacent corner), or the face has no normal at all (a
/// self-intersecting loop). Triangles always pass; collinear fan triangles
/// contribute no area and are tolerated.
fn fan_unsafe_faces(mesh: &Mesh, strategy: FaceTriangulation) -> u64 {
    mesh.faces()
        .filter(|face| {
            !fan_covers_face(mesh, *face)
                && (strategy == FaceTriangulation::Fan
                    || mesh.face_triangles_counted(*face, strategy).1)
        })
        .count() as u64
}

fn fan_covers_face(mesh: &Mesh, face: FaceId) -> bool {
    let points: Vec<[f64; 3]> = mesh
        .face_loop(face)
        .filter_map(|half_edge| mesh.to_vertex(half_edge))
        .filter_map(|vertex| mesh.vertex_position(vertex))
        .map(|point| point.map(f64::from))
        .collect();
    if points.len() <= 3 {
        return true;
    }
    let mut normal = [0.0_f64; 3];
    for (index, a) in points.iter().enumerate() {
        let b = points[(index + 1) % points.len()];
        normal[0] += (a[1] - b[1]) * (a[2] + b[2]);
        normal[1] += (a[2] - b[2]) * (a[0] + b[0]);
        normal[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    if !exedra_math::finite(normal) || normal == [0.0; 3] {
        return false;
    }
    points.windows(2).skip(1).all(|pair| {
        let winding = cross(sub(pair[0], points[0]), sub(pair[1], points[0]));
        exedra_math::dot(winding, normal) >= 0.0
    })
}

/// Reflection across a plane `dot(n, p) = d` as a placement.
fn reflection_placement(plane: &crate::ir::Plane3) -> Placement3 {
    // Every Plane3 enters a Recipe through validation. Keeping normalization
    // there makes a bad plane a typed construction error rather than an
    // evaluation-time NaN that contaminates mesh coordinates.
    let (u, d) = plane
        .normalized()
        .expect("mirror planes are validated at recipe construction");
    let mut rows = [[0.0; 4]; 3];
    for (i, row) in rows.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().take(3).enumerate() {
            let identity = if i == j { 1.0 } else { 0.0 };
            *cell = identity - 2.0 * u[i] * u[j];
        }
        row[3] = 2.0 * d * u[i];
    }
    Placement3 { rows }
}

// Transform a local refusal envelope without materializing a body.
fn placed_bounds(local: Aabb3, world: &Placement3) -> Aabb3 {
    let mut bounds = Aabb3::EMPTY;
    if !local.is_empty() {
        for x in [local.min[0], local.max[0]] {
            for y in [local.min[1], local.max[1]] {
                for z in [local.min[2], local.max[2]] {
                    bounds.include(
                        world
                            .rows
                            .map(|row| row[0] * x + row[1] * y + row[2] * z + row[3]),
                    );
                }
            }
        }
    }
    bounds
}

/// World-space bounds of a mesh (f32 positions promoted).
/// One cylinder a bore or passage subtracts, in its node's coordinates.
struct Cylinder {
    /// A point on the axis.
    point: [f64; 3],
    /// The unit axis.
    axis: [f64; 3],
    radius: f64,
    /// Where it starts and ends, along the axis from `point`.
    span: [f64; 2],
    /// What its far cap is, where that survives.
    far: Option<Feature>,
}

pub(crate) fn mesh_bounds(mesh: &Mesh) -> Aabb3 {
    let mut bounds = Aabb3::EMPTY;
    for vertex in mesh.vertices() {
        if let Some(p) = mesh.vertex_position(vertex) {
            bounds.include([f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]);
        }
    }
    bounds
}

/// Places a local-space body through the shared import transform. A proper
/// placement edits a clone (positions and authored normals move, topology
/// keeps its ids) and re-pins the source map; a reflecting placement
/// rebuilds the mesh with reversed loops, densely renumbered in source
/// iteration order, so provenance is carried over element by element.
fn instantiate(
    source: &TessellatedBody,
    placement: &Placement3,
) -> Result<TessellatedBody, TessellateError> {
    let mesh = crate::import_mesh::transform(&source.mesh, placement)?;
    let source_map = if crate::tessellate::det3(placement) < 0.0 {
        let map = &source.source_map;
        let face_features = source
            .mesh
            .faces()
            .map(|face| map.face_feature(face).expect("every source face is mapped"))
            .collect();
        let vertex_features = source
            .mesh
            .vertices()
            .map(|vertex| {
                map.vertex_feature(vertex)
                    .expect("every source vertex is mapped")
            })
            .collect();
        crate::source_map::SourceMap::new(&mesh, face_features, vertex_features).with_origins(
            source
                .mesh
                .faces()
                .map(|face| map.surface_ancestry(face).cloned())
                .collect(),
        )
    } else {
        source.source_map.repinned(&mesh)
    };
    let face_materials = source
        .mesh
        .faces()
        .zip(mesh.faces())
        .filter_map(|(old, new)| source.face_materials.get(&old).map(|slot| (new, *slot)))
        .collect();
    Ok(TessellatedBody {
        mesh,
        source_map,
        face_materials,
        sweep_checks: None,
        // Face bands still address the original path-local sampling. This
        // provenance survives placement; realized mesh checks do not.
        path_sampling: source.path_sampling.clone(),
        loft_sampling: source.loft_sampling.clone(),
        implicit: source.implicit,
        refinement: source.refinement,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builders;
    use crate::discretize::{DiscretizeError, DiscretizePolicy};
    use crate::ir::LoftSection;
    use crate::ir::{CapMode, CsgOp, Node, Plane3, PrimitiveSpec, RecipeBuilder};
    use alloc::vec;

    #[test]
    fn public_bounds_fold_treats_empty_as_the_identity() {
        // Consumers start a bounds fold at EMPTY. Union must ignore an empty
        // operand in either order and report an inverted interval on any axis
        // as empty rather than relying on the sentinel's X axis alone.
        let occupied = Aabb3 {
            min: [-2.0, 1.0, 4.0],
            max: [3.0, 5.0, 9.0],
        };
        let mut folded = Aabb3::EMPTY;
        assert!(folded.is_empty());
        folded.union(&occupied);
        folded.union(&Aabb3::EMPTY);
        assert_eq!(folded, occupied);
        assert!(!folded.is_empty());
        assert!(
            Aabb3 {
                min: [0.0, 2.0, 0.0],
                max: [1.0, 1.0, 1.0],
            }
            .is_empty()
        );
    }

    fn imported_unit_box() -> Mesh {
        let mut builder = exedra_mesh::MeshBuilder::new();
        for point in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ] {
            builder.push_vertex(point);
        }
        for face in [
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ] {
            builder.add_face(&face).expect("box face is valid");
        }
        builder.build().expect("box mesh is valid").mesh
    }

    fn attributed_imported_unit_box() -> Mesh {
        let mut mesh = imported_unit_box();
        let face = mesh.faces().next().expect("box has a face");
        let corner = mesh
            .face_loop(face)
            .nth(1)
            .expect("box face has a second corner");
        let vertex = mesh
            .to_vertex(corner)
            .expect("box corner has a destination");
        {
            let mut edit = mesh.edit();
            exedra_mesh::op::set_face_region(&mut edit, face, 23).expect("live face");
            exedra_mesh::op::set_edge_seam(&mut edit, corner, true).expect("live edge");
            exedra_mesh::op::set_edge_sharpness(&mut edit, corner, 1.75).expect("live edge");
            exedra_mesh::op::set_vertex_sharpness(&mut edit, vertex, 2.5).expect("live vertex");
            exedra_mesh::op::set_corner_uv(&mut edit, corner, [0.25, 0.75]).expect("live corner");
            exedra_mesh::op::set_corner_normal_override(
                &mut edit,
                corner,
                Some([
                    core::f32::consts::FRAC_1_SQRT_2,
                    core::f32::consts::FRAC_1_SQRT_2,
                    0.0,
                ]),
            )
            .expect("live corner");
            #[expect(unused_must_use, reason = "discard sink output")]
            {
                edit.finish();
            }
        }
        mesh
    }

    fn signed_mesh_volume(mesh: &Mesh) -> f64 {
        let mut six_volume = 0.0;
        for face in mesh.faces() {
            for corners in mesh.face_triangles(face, FaceTriangulation::Fan) {
                let points = corners.map(|corner| {
                    let vertex = mesh.to_vertex(corner).expect("corner has a vertex");
                    mesh.vertex_position(vertex)
                        .expect("vertex has a position")
                        .map(f64::from)
                });
                six_volume += exedra_math::dot(points[0], cross(points[1], points[2]));
            }
        }
        six_volume / 6.0
    }

    fn mirrored_import_recipe(mesh: Mesh) -> Recipe {
        let mut builder = RecipeBuilder::new();
        let import = builder.add_import(mesh).expect("deep-valid import");
        let imported = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::IDENTITY,
            })
            .expect("import node");
        builder
            .finish(imported)
            .expect("valid recipe")
            .mirrored(Plane3 {
                normal: [1.0, 0.0, 0.0],
                distance: 0.0,
            })
            .expect("valid mirror")
    }

    fn extrude_recipe() -> Recipe {
        let mut b = RecipeBuilder::new();
        let p = b.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rect"));
        let e = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 3.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let t = b
            .add_node(NodeKind::Transform {
                child: e,
                xf: Placement3::translate(5.0, 0.0, 0.0),
            })
            .expect("valid");
        b.finish(t).expect("valid recipe")
    }

    fn face_cross_z(mesh: &Mesh, face: FaceId) -> f32 {
        let positions: Vec<[f32; 3]> = mesh
            .face_loop(face)
            .filter_map(|half_edge| mesh.to_vertex(half_edge))
            .filter_map(|vertex| mesh.vertex_position(vertex).copied())
            .collect();
        assert_eq!(positions.len(), 3, "planar faces are triangulated");
        let ab = [
            positions[1][0] - positions[0][0],
            positions[1][1] - positions[0][1],
        ];
        let ac = [
            positions[2][0] - positions[0][0],
            positions[2][1] - positions[0][1],
        ];
        ab[0] * ac[1] - ab[1] * ac[0]
    }

    #[test]
    fn evaluates_transformed_extrude() {
        let recipe = extrude_recipe();
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert!(result.report.clean_at(Severity::Warning));
        assert_eq!(result.report.counters.bodies, 1);
        // The transform moved the body: min x is 5.
        let body = &result.bodies[0].body;
        let min_x = body
            .mesh
            .faces()
            .flat_map(|f| body.mesh.face_loop(f))
            .filter_map(|he| body.mesh.to_vertex(he))
            .filter_map(|v| body.mesh.vertex_position(v))
            .map(|p| p[0])
            .fold(f32::INFINITY, f32::min);
        assert!((min_x - 5.0).abs() < 1e-6);
        // The extrude node reports Exact fidelity.
        assert!(matches!(
            result.report.fidelity_of(recipe.root()),
            None | Some(Fidelity::Exact)
        ));
    }

    #[test]
    fn planar_face_evaluates_as_two_positive_normal_triangles() {
        // PlanarFace is an existing validated recipe node. This trap pins the
        // missing evaluator contract: a square becomes one single-sided open
        // surface, triangulated with winding toward the placement's local +Z.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rectangle"));
        let face = builder
            .add_node(NodeKind::PlanarFace {
                profile,
                placement: Placement3::IDENTITY,
            })
            .expect("the public IR accepts a planar face");
        let recipe = builder.finish(face).expect("valid planar-face recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("face evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(face), Some(Fidelity::Exact));
        assert_eq!(result.report.counters.unimplemented, 0);

        let body = &result.bodies[0].body;
        assert_eq!(body.mesh.faces().count(), 2, "a square has two triangles");
        assert_eq!(
            body.mesh.boundary_loops().expect("boundary is valid").len(),
            1,
            "the surface remains single-sided and open"
        );
        for mesh_face in body.mesh.faces() {
            assert!(
                face_cross_z(&body.mesh, mesh_face) > 0.0,
                "triangle winding faces local +Z"
            );
        }
    }

    #[test]
    fn planar_refinement_stats_and_incomplete_quality_reach_report_and_cache() {
        // A long, thin face with a five-point budget cannot finish its
        // requested quality pass. This trap requires the evaluator to retain
        // generated work, expose the remaining violations, and replay both
        // the stats and warnings when the body comes from the cache.
        use exedra_triangulate::RefineParams;

        let mut builder = RecipeBuilder::new();
        let profile =
            builder.add_profile(builders::rect_from_corner(10.0, 1.0).expect("rectangle"));
        let face = builder
            .add_node(NodeKind::PlanarFace {
                profile,
                placement: Placement3::IDENTITY,
            })
            .expect("planar face");
        let recipe = builder.finish(face).expect("valid planar-face recipe");
        let policy = EvalPolicy::default()
            .with_planar_face_refinement(RefineParams::new(1.0).with_max_steiner_points(5));

        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&recipe, &policy, &mut cache).expect("cold evaluation");
        let stats = cold
            .report
            .refinement_of(face)
            .expect("refinement stats are reported");
        assert_eq!(
            stats.steiner_points, 5,
            "the configured work budget is visible"
        );
        assert!(stats.budget_exhausted, "pending refinement hits the budget");
        assert!(
            stats.remaining_bad_triangles > 0,
            "the report does not claim an incomplete pass is complete"
        );
        for code in [
            "eval.refinement.budget_exhausted",
            "eval.refinement.remaining_violations",
        ] {
            assert!(
                cold.report
                    .diagnostics
                    .iter()
                    .any(|diagnostic| diagnostic.code == code),
                "incomplete refinement explains {code}"
            );
        }
        assert!(!cold.report.clean_at(Severity::Warning));

        let warm = evaluate_with_cache(&recipe, &policy, &mut cache).expect("warm evaluation");
        assert_eq!(warm.report.refinements, cold.report.refinements);
        assert_eq!(warm.report.diagnostics, cold.report.diagnostics);
        assert_eq!(warm.report.counters.tessellations, 0);
        assert_eq!(warm.report.counters.cache_hits, 1);
    }

    #[test]
    fn planar_face_composes_through_transform_mirror_and_instance() {
        // This chain traps all placement-bearing parents at once. The proper
        // instance placement must reuse the reflected definition, while the
        // inner mirror repairs winding and the transform moves the face before
        // reflection; none of those steps may turn it into opaque geometry.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rectangle"));
        let face = builder
            .add_node(NodeKind::PlanarFace {
                profile,
                placement: Placement3::IDENTITY,
            })
            .expect("planar face");
        let transformed = builder
            .add_node(NodeKind::Transform {
                child: face,
                xf: Placement3::rotate_z_then_translate(
                    core::f64::consts::FRAC_PI_2,
                    3.0,
                    0.0,
                    0.0,
                ),
            })
            .expect("transformed face");
        let mirrored = builder
            .add_node(NodeKind::Mirror {
                child: transformed,
                plane: Plane3 {
                    normal: [1.0, 0.0, 0.0],
                    distance: 0.0,
                },
            })
            .expect("mirrored face");
        let instance = builder
            .add_node(NodeKind::Instance {
                of: mirrored,
                placement: Placement3::translate(10.0, 0.0, 0.0),
            })
            .expect("instance");
        let recipe = builder.finish(instance).expect("valid composition");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("composition evaluates");
        assert_eq!(result.bodies.len(), 1);
        let body = &result.bodies[0].body;
        assert_eq!(
            mesh_bounds(&body.mesh),
            Aabb3 {
                min: [7.0, 0.0, 0.0],
                max: [8.0, 2.0, 0.0],
            }
        );
        for mesh_face in body.mesh.faces() {
            assert!(
                face_cross_z(&body.mesh, mesh_face) > 0.0,
                "mirror repairs the reflected triangle winding"
            );
            assert_eq!(
                body.source_map.face_feature(mesh_face),
                Some(Feature::PlanarFace)
            );
        }
    }

    #[test]
    fn stretch_refuses_a_planar_face_crossing_as_an_open_shell() {
        // A surface that crosses the stretch plane has no closed section loop
        // from which to construct a band. PlanarFace must reach the ordinary
        // mesh stretch refusal rather than being mistaken for a solid recipe.
        // Its resolved source must remain available after the recipe is gone.
        let mut builder = RecipeBuilder::new();
        let source = builder.source_ref("o1.o2");
        let profile = builder.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rectangle"));
        let face = builder
            .add_node(NodeKind::PlanarFace {
                profile,
                placement: Placement3::IDENTITY,
            })
            .expect("planar face");
        let stretch = builder
            .add_node(
                Node::new(NodeKind::Stretch {
                    child: face,
                    plane: Plane3 {
                        normal: [1.0, 0.0, 0.0],
                        distance: 1.0,
                    },
                    length: 1.0,
                })
                .with_source(source),
            )
            .expect("stretch node");
        let recipe = builder.finish(stretch).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("refusal is reported");
        drop(recipe);
        assert!(result.bodies.is_empty());
        assert_eq!(
            result.report.fidelity_of(stretch),
            Some(Fidelity::EnvelopeOnly)
        );
        let diagnostic = result
            .report
            .diagnostics
            .iter()
            .find(|diagnostic| diagnostic.code == "eval.stretch.open_shell")
            .expect("typed open-shell refusal");
        assert_eq!(diagnostic.node, Some(stretch));
        assert_eq!(diagnostic.source.as_deref(), Some("o1.o2"));
    }

    #[test]
    fn axis_contact_revolve_evaluates_as_one_exact_body() {
        // This evaluator-level trap complements the topology tests: the
        // supported axis contact must remain an ordinary exact constructive
        // body with placed bounds, not a tessellator-only special case.
        use crate::profile::{Loop2, Profile2, Seg2};

        let outer = Loop2::new(vec![Seg2::arc((0.0, 1.0), 1.0), Seg2::line((0.0, -1.0))])
            .expect("semicircle loop");
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(Profile2::simple(outer).expect("half-disc profile"));
        let revolve = builder
            .add_node(NodeKind::Revolve {
                profile,
                placement: Placement3::translate(5.0, 7.0, 11.0),
                sweep: core::f64::consts::TAU,
                caps: CapMode::Both,
            })
            .expect("valid axis-contact revolve");
        let recipe = builder.finish(revolve).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("revolve evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(revolve), Some(Fidelity::Exact));
        assert!(result.report.clean_at(Severity::Warning));
        assert_eq!(
            mesh_bounds(&result.bodies[0].body.mesh),
            Aabb3 {
                min: [4.0, 6.0, 10.0],
                max: [6.0, 8.0, 12.0],
            }
        );
    }

    #[test]
    fn mirror_over_import_repairs_winding_and_preserves_provenance() {
        // Mirror is the sanctioned recipe-space reflection. Imported geometry
        // must follow the same contract as constructive bodies: positions
        // reflect, loops reverse, and the opaque imported feature survives.
        let mirrored = mirrored_import_recipe(imported_unit_box());

        let result = evaluate(&mirrored, &EvalPolicy::default()).expect("mirror evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert!(result.report.clean_at(Severity::Warning));
        let body = &result.bodies[0].body;
        assert!(body.mesh.validate_deep().is_empty());
        assert_eq!(
            mesh_bounds(&body.mesh),
            Aabb3 {
                min: [-1.0, 0.0, 0.0],
                max: [0.0, 1.0, 1.0],
            }
        );
        assert_eq!(signed_mesh_volume(&body.mesh), 1.0, "winding stays outward");
        assert!(
            body.source_map
                .face_features()
                .iter()
                .all(|feature| *feature == Feature::Imported)
        );
        assert!(
            body.mesh.vertices().all(|vertex| {
                body.source_map.vertex_feature(vertex) == Some(Feature::Imported)
            })
        );
        body.source_map
            .check(&body.mesh)
            .expect("rebuilt provenance is pinned to the output revision");
        assert!(
            body.mesh
                .attrs()
                .sparse(exedra_mesh::attr::CORNER_UV)
                .is_none(),
            "reflection must not invent an unauthored sparse layer"
        );
    }

    #[test]
    fn mirror_over_open_import_preserves_its_boundary() {
        // Reflection repairs orientation without changing dimensionality: an
        // authored single-sided import remains one open face with one boundary
        // loop, rather than being rejected or implicitly solidified.
        let triangle = Mesh::from_polygons(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[&[0, 1, 2]],
        )
        .expect("open triangle is valid");
        let recipe = mirrored_import_recipe(triangle);

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("mirror evaluates");
        assert_eq!(result.bodies.len(), 1);
        let mesh = &result.bodies[0].body.mesh;
        assert!(mesh.validate_deep().is_empty());
        assert_eq!(mesh.faces().count(), 1);
        assert_eq!(mesh.boundary_loops().expect("valid boundary").len(), 1);
        let face = mesh.faces().next().expect("one output face");
        assert!(
            face_cross_z(mesh, face) > 0.0,
            "reversed loop retains the source face's +Z orientation"
        );
    }

    #[test]
    fn reflecting_non_uniform_import_preserves_built_in_attributes() {
        // This traps the full remapping contract rather than only geometry:
        // attributes must follow their face, undirected edge, vertex, or
        // face-corner owner, while normals use inverse-transpose transport.
        let mut builder = RecipeBuilder::new();
        let import = builder
            .add_import(attributed_imported_unit_box())
            .expect("deep-valid attributed import");
        let imported = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::from_axes(
                    [-2.0, 0.0, 0.0],
                    [0.0, 3.0, 0.0],
                    [0.0, 0.0, 4.0],
                    [0.0, 0.0, 0.0],
                ),
            })
            .expect("reflecting scaled import");
        let recipe = builder.finish(imported).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("import evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert!(result.report.clean_at(Severity::Warning));
        let mesh = &result.bodies[0].body.mesh;
        assert!(mesh.validate_deep().is_empty());
        assert_eq!(
            mesh_bounds(mesh),
            Aabb3 {
                min: [-2.0, 0.0, 0.0],
                max: [0.0, 3.0, 4.0],
            }
        );
        assert_eq!(signed_mesh_volume(mesh), 24.0, "winding stays outward");

        let regions = mesh
            .attrs()
            .dense(exedra_mesh::attr::FACE_REGION)
            .expect("built-in regions");
        let tagged_face = mesh
            .faces()
            .find(|face| regions.get((*face).into()) == Some(&23))
            .expect("face region follows its face");
        let uvs = mesh
            .attrs()
            .sparse(exedra_mesh::attr::CORNER_UV)
            .expect("authored UV layer survives");
        let tagged_corner = mesh
            .face_loop(tagged_face)
            .find(|corner| uvs.get((*corner).into()) == Some(&[0.25, 0.75]))
            .expect("UV follows its geometric face corner");
        let tagged_vertex = mesh
            .to_vertex(tagged_corner)
            .expect("tagged corner has a destination");
        assert_eq!(
            mesh.vertex_position(tagged_vertex),
            Some(&[-2.0, 3.0, 0.0]),
            "corner value remains attached to the transformed source vertex"
        );
        assert_eq!(mesh.vertex_sharpness(tagged_vertex), Some(2.5));

        let tagged_edge = mesh
            .faces()
            .flat_map(|face| mesh.face_loop(face))
            .find(|edge| mesh.edge_seam(*edge) == Some(true))
            .expect("seam follows its undirected geometric edge");
        assert_eq!(mesh.edge_sharpness(tagged_edge), Some(1.75));
        let from = mesh
            .from_vertex(tagged_edge)
            .and_then(|vertex| mesh.vertex_position(vertex))
            .copied()
            .expect("tagged edge has an origin");
        let to = mesh
            .to_vertex(tagged_edge)
            .and_then(|vertex| mesh.vertex_position(vertex))
            .copied()
            .expect("tagged edge has a destination");
        assert!(
            [from, to].contains(&[-2.0, 3.0, 0.0]) && [from, to].contains(&[0.0, 3.0, 0.0]),
            "edge values remain attached to the transformed source edge"
        );

        let normals = mesh
            .attrs()
            .sparse(exedra_mesh::attr::CORNER_NORMAL_OVERRIDE)
            .expect("authored normal layer survives");
        let normal = normals
            .get(tagged_corner.into())
            .expect("normal follows its geometric face corner");
        let expected = [-3.0 / 13.0_f32.sqrt(), 2.0 / 13.0_f32.sqrt(), 0.0];
        for axis in 0..3 {
            assert!(
                (normal[axis] - expected[axis]).abs() <= 2.0 * f32::EPSILON,
                "axis {axis}: {normal:?} != {expected:?}"
            );
        }
    }

    #[test]
    fn proper_non_uniform_import_transform_remains_supported() {
        // Supporting sanctioned reflections must not narrow the existing
        // affine-import path: positive-determinant non-uniform transforms
        // still transform the body directly and retain exact fidelity.
        let mut builder = RecipeBuilder::new();
        let import = builder
            .add_import(imported_unit_box())
            .expect("deep-valid import");
        let imported = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::from_axes(
                    [2.0, 0.0, 0.0],
                    [0.0, 3.0, 0.0],
                    [0.0, 0.0, 4.0],
                    [1.0, -2.0, 5.0],
                ),
            })
            .expect("scaled import");
        let recipe = builder.finish(imported).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("import evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(imported), Some(Fidelity::Exact));
        assert_eq!(
            mesh_bounds(&result.bodies[0].body.mesh),
            Aabb3 {
                min: [1.0, -2.0, 5.0],
                max: [3.0, 1.0, 9.0],
            }
        );
    }

    fn imported_face_with_normal(normal: [f32; 3]) -> Mesh {
        let mut mesh = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("open quad is valid");
        let corners: Vec<_> = mesh.faces().flat_map(|face| mesh.face_loop(face)).collect();
        {
            let mut edit = mesh.edit();
            for corner in corners {
                exedra_mesh::op::set_corner_normal_override(&mut edit, corner, Some(normal))
                    .expect("live corner");
            }
            #[expect(unused_must_use, reason = "discard sink output")]
            {
                edit.finish();
            }
        }
        mesh
    }

    fn corner_normals(mesh: &Mesh) -> Vec<[f32; 3]> {
        let layer = mesh
            .attrs()
            .sparse(exedra_mesh::attr::CORNER_NORMAL_OVERRIDE)
            .expect("authored normal layer survives");
        mesh.faces()
            .flat_map(|face| mesh.face_loop(face))
            .map(|corner| {
                *layer
                    .get(corner.into())
                    .expect("every corner keeps its authored normal")
            })
            .collect()
    }

    fn assert_normals_close(actual: &[[f32; 3]], expected: [f32; 3]) {
        assert!(!actual.is_empty());
        for normal in actual {
            for axis in 0..3 {
                assert!(
                    (normal[axis] - expected[axis]).abs() <= 4.0 * f32::EPSILON,
                    "axis {axis}: {normal:?} != {expected:?}"
                );
            }
        }
    }

    #[test]
    fn import_placement_transports_authored_normals() {
        // A quarter turn about +X sends +Z to -Y. Positions alone rotating
        // would leave the authored normal in the source frame, so this pins
        // the normal on both the direct import path and the instance path.
        let quarter_turn =
            Placement3::rotate_x_then_translate(core::f64::consts::FRAC_PI_2, 0.0, 0.0, 0.0);
        let expected = [0.0, -1.0, 0.0];

        let mut builder = RecipeBuilder::new();
        let import = builder
            .add_import(imported_face_with_normal([0.0, 0.0, 1.0]))
            .expect("deep-valid import");
        let direct = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: quarter_turn,
            })
            .expect("rotated import");
        let recipe = builder.finish(direct).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("import evaluates");
        assert_eq!(result.report.fidelity_of(direct), Some(Fidelity::Exact));
        assert_normals_close(&corner_normals(&result.bodies[0].body.mesh), expected);

        let mut builder = RecipeBuilder::new();
        let import = builder
            .add_import(imported_face_with_normal([0.0, 0.0, 1.0]))
            .expect("deep-valid import");
        let definition = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::IDENTITY,
            })
            .expect("local import");
        let instance = builder
            .add_node(NodeKind::Instance {
                of: definition,
                placement: quarter_turn,
            })
            .expect("rotated instance");
        let recipe = builder.finish(instance).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("instance evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_normals_close(&corner_normals(&result.bodies[0].body.mesh), expected);
    }

    #[test]
    fn proper_non_uniform_import_transform_transports_normals_as_covectors() {
        // Non-uniform scale must use the inverse transpose, exactly as the
        // reflecting path already does; the two paths share one contract.
        let mut builder = RecipeBuilder::new();
        let import = builder
            .add_import(attributed_imported_unit_box())
            .expect("deep-valid attributed import");
        let imported = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::from_axes(
                    [2.0, 0.0, 0.0],
                    [0.0, 3.0, 0.0],
                    [0.0, 0.0, 4.0],
                    [0.0, 0.0, 0.0],
                ),
            })
            .expect("scaled import");
        let recipe = builder.finish(imported).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("import evaluates");
        let mesh = &result.bodies[0].body.mesh;
        let normals = mesh
            .attrs()
            .sparse(exedra_mesh::attr::CORNER_NORMAL_OVERRIDE)
            .expect("authored normal layer survives");
        let authored: Vec<[f32; 3]> = mesh
            .faces()
            .flat_map(|face| mesh.face_loop(face))
            .filter_map(|corner| normals.get(corner.into()).copied())
            .collect();
        assert_eq!(authored.len(), 1, "exactly one corner carries an override");
        assert_normals_close(
            &authored,
            [3.0 / 13.0_f32.sqrt(), 2.0 / 13.0_f32.sqrt(), 0.0],
        );
    }

    #[test]
    fn import_placement_refuses_unrepresentable_narrowing() {
        // `check_placement` only proves the matrix finite. Materializing a
        // placement into `f32` mesh coordinates is where representability
        // is decided: an overflow is non-finite, and a finite translation
        // that folds a unit edge onto one `f32` value is a collapse. Both
        // must be typed refusals on the import and the instance path.
        let evaluate_import = |placement: Placement3| {
            let mut builder = RecipeBuilder::new();
            let import = builder
                .add_import(imported_unit_box())
                .expect("deep-valid import");
            let imported = builder
                .add_node(NodeKind::MeshImport { import, placement })
                .expect("finite placement passes IR validation");
            let recipe = builder.finish(imported).expect("valid recipe");
            evaluate(&recipe, &EvalPolicy::default()).map(|_| ())
        };
        let evaluate_instance = |placement: Placement3| {
            let mut builder = RecipeBuilder::new();
            let import = builder
                .add_import(imported_unit_box())
                .expect("deep-valid import");
            let definition = builder
                .add_node(NodeKind::MeshImport {
                    import,
                    placement: Placement3::IDENTITY,
                })
                .expect("local import");
            let instance = builder
                .add_node(NodeKind::Instance {
                    of: definition,
                    placement,
                })
                .expect("finite placement passes IR validation");
            let recipe = builder.finish(instance).expect("valid recipe");
            evaluate(&recipe, &EvalPolicy::default()).map(|_| ())
        };

        let overflow = Placement3::translate(1e40, 0.0, 0.0);
        let collapse = Placement3::translate(1e8, 0.0, 0.0);
        for evaluate_placed in [
            &evaluate_import as &dyn Fn(Placement3) -> Result<(), EvalError>,
            &evaluate_instance,
        ] {
            assert!(matches!(
                evaluate_placed(overflow),
                Err(EvalError {
                    error: TessellateError::NonFiniteGeometry,
                    ..
                })
            ));
            assert!(matches!(
                evaluate_placed(collapse),
                Err(EvalError {
                    error: TessellateError::CollapsedGeometry,
                    ..
                })
            ));
            assert!(evaluate_placed(Placement3::translate(1e6, 0.0, 0.0)).is_ok());
        }
    }

    #[test]
    fn loft_with_mismatched_sections_is_a_typed_refusal() {
        // A rectangle and a triangle have different segment structures, so
        // the tessellator has no correspondence for them. That is a typed
        // refusal: the node reports envelope-only with a loft diagnostic and
        // leaves the rest of the model alive instead of failing the whole
        // evaluation.
        let mut b = RecipeBuilder::new();
        let big = b.add_profile(builders::rect_from_corner(120.0, 120.0).expect("rect"));
        let small = b.add_profile(
            crate::profile::Profile2::simple(
                crate::profile::Loop2::new(vec![
                    crate::profile::Seg2::line((50.0, 0.0)),
                    crate::profile::Seg2::line((0.0, 50.0)),
                    crate::profile::Seg2::line((0.0, 0.0)),
                ])
                .expect("loop"),
            )
            .expect("triangle"),
        );
        let loft = b
            .add_node(NodeKind::Loft {
                sections: vec![
                    LoftSection::new(Placement3::IDENTITY, big),
                    LoftSection::new(Placement3::translate(0.0, 0.0, 120.0), small),
                ],
                policy: crate::ir::LoftPolicy::Ruled,
                caps: CapMode::Both,
            })
            .expect("valid loft");
        let slab = b
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box {
                    size: [10.0, 10.0, 10.0],
                },
                placement: Placement3::translate(200.0, 0.0, 0.0),
            })
            .expect("valid box");
        let root = b
            .add_node(NodeKind::Group {
                children: vec![loft, slab],
            })
            .expect("valid group");
        let recipe = b.finish(root).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("refusal is reported");
        assert_eq!(
            result.report.fidelity_of(loft),
            Some(Fidelity::EnvelopeOnly)
        );
        assert_eq!(result.report.counters.envelope_only, 1);
        assert_eq!(result.bodies.len(), 1, "the slab still evaluates");
        assert_eq!(result.bodies[0].node, slab);
        let refusal = result
            .report
            .diagnostics
            .iter()
            .find(|d| d.code == "eval.loft.section_mismatch")
            .expect("typed loft diagnostic");
        assert_eq!(refusal.severity, Severity::Error);
        assert!(refusal.message.contains("section 1"));
        let envelope = result
            .report
            .envelopes
            .iter()
            .find(|(node, _)| *node == loft)
            .map(|(_, bounds)| *bounds)
            .expect("refused lofts record their envelope");
        for (axis, (min, max)) in [(0.0, 120.0), (0.0, 120.0), (0.0, 120.0)]
            .into_iter()
            .enumerate()
        {
            assert!((envelope.min[axis] - min).abs() < 1e-9, "{envelope:?}");
            assert!((envelope.max[axis] - max).abs() < 1e-9, "{envelope:?}");
        }
    }

    #[test]
    fn mirrored_import_is_bit_identical_across_cache_reuse() {
        // A reflected rebuild is cached under the same content/world/policy
        // contract as other bodies; warm reuse must return identical topology,
        // attributes, and provenance without rebuilding it.
        let recipe = mirrored_import_recipe(attributed_imported_unit_box());
        let policy = EvalPolicy::default();
        let pure = evaluate(&recipe, &policy).expect("pure evaluation");
        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&recipe, &policy, &mut cache).expect("cold evaluation");
        let warm = evaluate_with_cache(&recipe, &policy, &mut cache).expect("warm evaluation");

        let pure_body = &pure.bodies[0].body;
        let cold_body = &cold.bodies[0].body;
        let warm_body = &warm.bodies[0].body;
        assert_eq!(
            exedra_testkit::dump_mesh_topology(&pure_body.mesh),
            exedra_testkit::dump_mesh_topology(&cold_body.mesh)
        );
        assert_eq!(
            exedra_testkit::dump_mesh_topology(&cold_body.mesh),
            exedra_testkit::dump_mesh_topology(&warm_body.mesh)
        );
        assert_eq!(
            exedra_testkit::dump_attributes(&pure_body.mesh),
            exedra_testkit::dump_attributes(&warm_body.mesh)
        );
        assert_eq!(pure_body.source_map, warm_body.source_map);
        assert_eq!(cold.report.counters.cache_misses, 1);
        assert_eq!(warm.report.counters.cache_hits, 1);
        assert_eq!(warm.report.counters.tessellations, 0);
    }

    #[test]
    fn import_fingerprint_covers_attributes() {
        // Two imports that agree on positions and topology but differ only
        // in a corner UV must fingerprint differently, so a warm
        // `evaluate_with_cache` never returns the other import's stale body.
        fn import_recipe(mesh: Mesh) -> Recipe {
            let mut builder = RecipeBuilder::new();
            let import = builder.add_import(mesh).expect("deep-valid import");
            let imported = builder
                .add_node(NodeKind::MeshImport {
                    import,
                    placement: Placement3::IDENTITY,
                })
                .expect("import node");
            builder.finish(imported).expect("valid recipe")
        }

        let recipe_a = import_recipe(attributed_imported_unit_box());

        let mut mesh_b = attributed_imported_unit_box();
        let face = mesh_b.faces().next().expect("box has a face");
        let corner = mesh_b
            .face_loop(face)
            .nth(1)
            .expect("box face has a second corner");
        {
            let mut edit = mesh_b.edit();
            exedra_mesh::op::set_corner_uv(&mut edit, corner, [0.5, 0.5]).expect("live corner");
            #[expect(unused_must_use, reason = "discard sink output")]
            {
                edit.finish();
            }
        }
        let recipe_b = import_recipe(mesh_b);

        assert_ne!(recipe_a.recipe_fingerprint(), recipe_b.recipe_fingerprint());

        let policy = EvalPolicy::default();
        let mut cache = EvalCache::new();
        let warm_a =
            evaluate_with_cache(&recipe_a, &policy, &mut cache).expect("recipe a evaluates");
        assert_eq!(warm_a.report.counters.cache_hits, 0);
        let warm_b =
            evaluate_with_cache(&recipe_b, &policy, &mut cache).expect("recipe b evaluates");
        assert_eq!(
            warm_b.report.counters.cache_hits, 0,
            "distinct import attributes must not share recipe a's cache entry"
        );

        let pure_b = evaluate(&recipe_b, &policy).expect("pure evaluation of recipe b");
        assert_eq!(
            exedra_testkit::dump_mesh_topology(&warm_b.bodies[0].body.mesh),
            exedra_testkit::dump_mesh_topology(&pure_b.bodies[0].body.mesh)
        );
        assert_eq!(
            exedra_testkit::dump_attributes(&warm_b.bodies[0].body.mesh),
            exedra_testkit::dump_attributes(&pure_b.bodies[0].body.mesh)
        );

        let warm_b_mesh = &warm_b.bodies[0].body.mesh;
        let corner_uvs = warm_b_mesh
            .attrs()
            .sparse(exedra_mesh::attr::CORNER_UV)
            .expect("emitted mesh keeps corner UVs");
        let mut found_new_uv = false;
        let mut found_old_uv = false;
        for face in warm_b_mesh.faces() {
            for he in warm_b_mesh.face_loop(face) {
                if let Some(&uv) = corner_uvs.get(he.into()) {
                    found_new_uv |= uv == [0.5, 0.5];
                    found_old_uv |= uv == [0.25, 0.75];
                }
            }
        }
        assert!(found_new_uv, "expected the updated corner UV to survive");
        assert!(!found_old_uv, "the stale corner UV must not survive");
    }

    #[test]
    fn declared_box_primitive_evaluates_as_one_exact_body() {
        // PrimitiveSpec::Box is already accepted by the public IR. This test
        // pins the missing evaluator contract: its minimum corner is the
        // local origin, its placement composes normally, and it must not fall
        // through to `eval.unimplemented` after successful recipe validation.
        let mut builder = RecipeBuilder::new();
        let primitive = builder
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box {
                    size: [2.0, 3.0, 4.0],
                },
                placement: Placement3::translate(5.0, 7.0, 11.0),
            })
            .expect("the public IR accepts a positive finite box");
        let recipe = builder.finish(primitive).expect("valid primitive recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("box evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(primitive), Some(Fidelity::Exact));
        assert_eq!(result.report.counters.unimplemented, 0);
        assert!(result.report.clean_at(Severity::Warning));
        assert_eq!(
            mesh_bounds(&result.bodies[0].body.mesh),
            Aabb3 {
                min: [5.0, 7.0, 11.0],
                max: [7.0, 10.0, 15.0],
            }
        );
    }

    #[test]
    fn declared_cylinder_primitive_uses_the_documented_z_axis() {
        // The public cylinder contract places its base centre at the origin
        // and grows along +Z. A direct primitive backend may use another
        // native axis internally, but that convention must not leak through
        // constructive evaluation.
        let mut builder = RecipeBuilder::new();
        let primitive = builder
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Cylinder {
                    radius: 2.0,
                    height: 5.0,
                    segments: 16,
                },
                placement: Placement3::translate(7.0, 11.0, 13.0),
            })
            .expect("the public IR accepts a positive finite cylinder");
        let recipe = builder.finish(primitive).expect("valid primitive recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("cylinder evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(primitive), Some(Fidelity::Exact));
        assert_eq!(result.report.counters.unimplemented, 0);
        assert!(result.report.clean_at(Severity::Warning));
        let bounds = mesh_bounds(&result.bodies[0].body.mesh);
        for (actual, expected) in bounds.min.into_iter().zip([5.0, 9.0, 13.0]) {
            assert!((actual - expected).abs() < 1.0e-5, "min bound {bounds:?}");
        }
        for (actual, expected) in bounds.max.into_iter().zip([9.0, 13.0, 18.0]) {
            assert!((actual - expected).abs() < 1.0e-5, "max bound {bounds:?}");
        }
    }

    #[test]
    fn tolerance_budget_failure_survives_evaluation_and_cache() {
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::circle(1.0).expect("circle"));
        let node = builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("extrude");
        let recipe = builder.finish(node).expect("recipe");
        let policy = EvalPolicy {
            discretize: DiscretizePolicy {
                chord_tolerance: 1.0e-9,
                min_arc_edges: 1,
                max_segment_edges: 4,
            },
            ..EvalPolicy::default()
        };
        let expected = evaluate(&recipe, &policy).expect_err("budget must fail");
        assert!(matches!(
            &expected,
            EvalError {
                node: failed_node,
                error: TessellateError::Discretize(
                    DiscretizeError::ToleranceBudgetExceeded {
                        required,
                        maximum: 4,
                    }
                ),
                ..
            } if *failed_node == node && *required > 4
        ));

        let mut cache = EvalCache::new();
        assert_eq!(
            evaluate_with_cache(&recipe, &policy, &mut cache).expect_err("cold budget failure"),
            expected
        );
        assert_eq!(
            evaluate_with_cache(&recipe, &policy, &mut cache).expect_err("repeated budget failure"),
            expected
        );
        assert!(cache.is_empty(), "failed bodies never enter the cache");
    }

    #[test]
    fn declared_primitives_participate_in_csg() {
        // Standalone primitive output is insufficient for constructive IR:
        // this through-cut proves primitive meshes reach the ordinary Boolean
        // pipeline with valid closed topology and produce an exact body.
        let mut builder = RecipeBuilder::new();
        let host = builder
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box {
                    size: [4.0, 4.0, 4.0],
                },
                placement: Placement3::IDENTITY,
            })
            .expect("valid host primitive");
        let cutter = builder
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box {
                    size: [1.0, 1.0, 6.0],
                },
                placement: Placement3::translate(1.25, 1.5, -1.0),
            })
            .expect("valid cutter primitive");
        let difference = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Difference,
                operands: vec![host, cutter],
            })
            .expect("valid difference");
        let recipe = builder.finish(difference).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("CSG evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(difference), Some(Fidelity::Exact));
        assert!(result.report.clean_at(Severity::Warning));
        let mesh = &result.bodies[0].body.mesh;
        assert!(mesh.validate_deep().is_empty());
        assert!(
            mesh.attrs().dense(exedra_mesh::attr::FACE_REGION).is_some(),
            "primitive regions must reach the Boolean result"
        );
    }

    #[test]
    fn declared_primitive_reuses_the_incremental_evaluation_cache() {
        // Primitive nodes use the same content/world/policy cache contract as
        // every other body node: a second identical evaluation must reuse the
        // body without performing another tessellation.
        let mut builder = RecipeBuilder::new();
        let primitive = builder
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Cylinder {
                    radius: 2.0,
                    height: 5.0,
                    segments: 16,
                },
                placement: Placement3::translate(3.0, 4.0, 5.0),
            })
            .expect("valid primitive");
        let recipe = builder.finish(primitive).expect("valid recipe");
        let mut cache = EvalCache::new();

        let cold = evaluate_with_cache(&recipe, &EvalPolicy::default(), &mut cache)
            .expect("cold evaluation");
        let warm = evaluate_with_cache(&recipe, &EvalPolicy::default(), &mut cache)
            .expect("warm evaluation");
        assert_eq!(cold.report.counters.tessellations, 1);
        assert_eq!(cold.report.counters.cache_misses, 1);
        assert_eq!(warm.report.counters.tessellations, 0);
        assert_eq!(warm.report.counters.cache_hits, 1);
        assert_eq!(
            mesh_bounds(&cold.bodies[0].body.mesh),
            mesh_bounds(&warm.bodies[0].body.mesh)
        );
    }

    #[test]
    fn csg_difference_emits_exact_geometry() {
        // Two overlapping box extrusions exercise the ordinary CSG path:
        // supported geometry must be emitted as an exact, deeply valid body
        // without the old envelope-only fallback diagnostic.
        let mut b = RecipeBuilder::new();
        let p = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
        let e1 = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let e2 = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::translate(0.5, 0.5, 0.0),
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let csg = b
            .add_node(NodeKind::Csg {
                op: CsgOp::Difference,
                operands: vec![e1, e2],
            })
            .expect("valid");
        let recipe = b.finish(csg).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(csg), Some(Fidelity::Exact));
        assert!(result.bodies[0].body.mesh.validate_deep().is_empty());
        assert!(result.report.clean_at(Severity::Warning));
    }

    #[test]
    fn csg_intersects_overlapping_curved_imports() {
        // Reusing one tessellated sphere import at two placements exercises
        // the constructive path that previously surfaced a dangling-cut
        // refusal. The closed result and clean report pin both the mesh
        // Boolean repair and its diagnostic contract at this layer.
        let mut builder = RecipeBuilder::new();
        let sphere = exedra_primitives::uv_sphere(&exedra_primitives::UvSphereParams::default());
        let import = builder
            .add_import(sphere.mesh)
            .expect("sphere import is deep-valid");
        let left = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::translate(-0.8, 0.0, 0.0),
            })
            .expect("left sphere import");
        let right = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::translate(0.8, 0.0, 0.0),
            })
            .expect("right sphere import");
        let intersection = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Intersection,
                operands: vec![left, right],
            })
            .expect("valid intersection");
        let recipe = builder.finish(intersection).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluation is total");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(
            result.report.fidelity_of(intersection),
            Some(Fidelity::Exact)
        );
        assert!(result.report.clean_at(Severity::Warning));
        let mesh = &result.bodies[0].body.mesh;
        assert!(mesh.validate_deep().is_empty());
        assert!(signed_mesh_volume(mesh) > 0.0);
    }

    #[test]
    fn groups_emit_all_children() {
        let mut b = RecipeBuilder::new();
        let p = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
        let e1 = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let e2 = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::translate(3.0, 0.0, 0.0),
                height: 2.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let g = b
            .add_node(NodeKind::Group {
                children: vec![e1, e2],
            })
            .expect("valid");
        let recipe = b.finish(g).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 2);
        assert_eq!(result.bodies[0].node, e1);
        assert_eq!(result.bodies[1].node, e2);
    }

    #[test]
    fn csg_reports_are_deterministic() {
        let build = || {
            let mut b = RecipeBuilder::new();
            let p = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
            let e1 = b
                .add_node(NodeKind::Extrude {
                    profile: p,
                    placement: Placement3::IDENTITY,
                    height: 1.0,
                    caps: CapMode::Both,
                })
                .expect("valid");
            let e2 = b
                .add_node(NodeKind::Extrude {
                    profile: p,
                    placement: Placement3::translate(0.25, 0.25, 0.25),
                    height: 1.0,
                    caps: CapMode::Both,
                })
                .expect("valid");
            let csg = b
                .add_node(NodeKind::Csg {
                    op: CsgOp::Union,
                    operands: vec![e1, e2],
                })
                .expect("valid");
            b.finish(csg).expect("valid recipe")
        };
        let a = evaluate(&build(), &EvalPolicy::default()).expect("first");
        let b = evaluate(&build(), &EvalPolicy::default()).expect("second");
        assert_eq!(a.report, b.report, "reports must be bit-deterministic");
    }

    #[test]
    fn report_records_policy_and_schema() {
        let recipe = extrude_recipe();
        let policy = EvalPolicy::default();
        let result = evaluate(&recipe, &policy).expect("evaluates");
        assert_eq!(result.report.policy, policy);
        assert_eq!(result.report.schema_version, crate::EVAL_SCHEMA_VERSION);
    }

    #[test]
    fn composed_mirror_preserves_provenance_and_outward_orientation() {
        // Recipe composition must reflect the L-prism without changing its
        // producer identity/source map or turning its closed solid inside out.
        let mut b = RecipeBuilder::new();
        let source = b.source_ref("test:rafter/body");
        let p = b.add_profile(builders::l_profile(1.0, 1.0, 0.5, 0.5).expect("L"));
        let body = b
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile: p,
                    placement: Placement3::IDENTITY,
                    height: 2.0,
                    caps: CapMode::Both,
                })
                .with_source(source),
            )
            .expect("valid");
        let recipe = b.finish(body).expect("valid recipe");
        let original = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        let mirrored = recipe
            .mirrored(Plane3 {
                // Non-unit form of x = 2 also pins normal/distance scaling.
                normal: [2.0, 0.0, 0.0],
                distance: 4.0,
            })
            .expect("valid mirror plane");
        let result = evaluate(&mirrored, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.bodies[0].node, body);
        assert_eq!(mirrored.source(source), Some("test:rafter/body"));
        assert_eq!(
            result.bodies[0].body.source_map.dump(),
            original.bodies[0].body.source_map.dump()
        );
        let mesh = &result.bodies[0].body.mesh;
        let errors = mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        // Volume positive (outward orientation kept under reflection).
        let mut vol = 0.0;
        for face in mesh.faces() {
            let verts: Vec<[f64; 3]> = mesh
                .face_loop(face)
                .filter_map(|he| mesh.to_vertex(he))
                .filter_map(|v| mesh.vertex_position(v))
                .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
                .collect();
            for i in 1..verts.len().saturating_sub(1) {
                let (a, b, c) = (verts[0], verts[i], verts[i + 1]);
                vol += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        vol /= 6.0;
        assert!((vol - 1.5).abs() < 1e-4, "mirrored volume {vol}");
        // Original x=[0, 1] reflected across x=2 becomes x=[3, 4].
        let min_x = mesh
            .vertices()
            .filter_map(|v| mesh.vertex_position(v))
            .map(|p| p[0])
            .fold(f32::INFINITY, f32::min);
        let max_x = mesh
            .vertices()
            .filter_map(|v| mesh.vertex_position(v))
            .map(|p| p[0])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            (min_x - 3.0).abs() <= 1e-6 && (max_x - 4.0).abs() <= 1e-6,
            "mirror reflected across x = 2, x bounds [{min_x}, {max_x}]"
        );
    }

    #[test]
    fn instances_reuse_tessellation() {
        let mut b = RecipeBuilder::new();
        let p = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
        let def = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let i1 = b
            .add_node(NodeKind::Instance {
                of: def,
                placement: Placement3::translate(3.0, 0.0, 0.0),
            })
            .expect("valid");
        let i2 = b
            .add_node(NodeKind::Instance {
                of: def,
                placement: Placement3::translate(6.0, 0.0, 0.0),
            })
            .expect("valid");
        let i3 = b
            .add_node(NodeKind::Instance {
                of: def,
                placement: Placement3::rotate_z_then_translate(0.5, 9.0, 0.0, 0.0),
            })
            .expect("valid");
        let g = b
            .add_node(NodeKind::Group {
                children: vec![i1, i2, i3],
            })
            .expect("valid");
        let recipe = b.finish(g).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 3);
        assert_eq!(
            result.report.counters.tessellations, 1,
            "definition tessellates once; instances clone and transform"
        );
        // Each instance is valid, with an intact (re-pinned) source map.
        for placed in &result.bodies {
            assert!(placed.body.mesh.validate_deep().is_empty());
            placed
                .body
                .source_map
                .check(&placed.body.mesh)
                .expect("re-pinned map is fresh");
        }
        // Instances landed at distinct positions.
        let min_x = |i: usize| {
            let mesh = &result.bodies[i].body.mesh;
            mesh.vertices()
                .filter_map(|v| mesh.vertex_position(v))
                .map(|p| p[0])
                .fold(f32::INFINITY, f32::min)
        };
        assert!((min_x(0) - 3.0).abs() < 1e-5);
        assert!((min_x(1) - 6.0).abs() < 1e-5);
    }

    #[test]
    fn reflecting_instances_mirror_their_definition() {
        // A definition instanced under a reflecting placement, and a Mirror
        // over an instance (the common "mirror this sub-assembly" shape),
        // both produce outward, deep-valid bodies whose provenance is the
        // definition's, element for element.
        let mut b = RecipeBuilder::new();
        let p = b.add_profile(builders::l_profile(2.0, 2.0, 1.0, 1.0).expect("L"));
        let def = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let reflected = b
            .add_node(NodeKind::Instance {
                of: def,
                placement: Placement3::from_axes(
                    [-1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [10.0, 0.0, 0.0],
                ),
            })
            .expect("valid");
        let moved = b
            .add_node(NodeKind::Instance {
                of: def,
                placement: Placement3::translate(0.0, 10.0, 0.0),
            })
            .expect("valid");
        let mirrored = b
            .add_node(NodeKind::Mirror {
                child: moved,
                plane: Plane3 {
                    normal: [0.0, 0.0, 1.0],
                    distance: -5.0,
                },
            })
            .expect("valid");
        let root = b
            .add_node(NodeKind::Group {
                children: vec![def, reflected, moved, mirrored],
            })
            .expect("valid");
        let recipe = b.finish(root).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert!(result.report.clean_at(Severity::Warning));
        assert_eq!(result.bodies.len(), 4);
        // The direct child and the instance definition are separate walks;
        // the three instances themselves clone rather than tessellate.
        assert_eq!(result.report.counters.tessellations, 2);
        let definition = &result.bodies[0].body;
        let reference = signed_mesh_volume(&definition.mesh);
        assert!(reference > 0.0);
        for placed in &result.bodies[1..] {
            let body = &placed.body;
            assert!(body.mesh.validate_deep().is_empty());
            body.source_map.check(&body.mesh).expect("fresh map");
            assert!(
                (signed_mesh_volume(&body.mesh) - reference).abs() < 1e-9,
                "reflected instances stay outward"
            );
            assert_eq!(
                body.source_map.face_features(),
                definition.source_map.face_features(),
                "provenance follows the definition element by element"
            );
        }
        let reflected_bounds = mesh_bounds(&result.bodies[1].body.mesh);
        assert!((reflected_bounds.min[0] - 8.0).abs() < 1e-9);
        assert!((reflected_bounds.max[0] - 10.0).abs() < 1e-9);
        let mirrored_bounds = mesh_bounds(&result.bodies[3].body.mesh);
        assert!((mirrored_bounds.min[2] + 11.0).abs() < 1e-9);
        assert!((mirrored_bounds.max[2] + 10.0).abs() < 1e-9);
    }

    #[test]
    fn policy_curves_downgrade_fidelity_and_land_in_the_report() {
        use crate::profile::{Loop2, Profile2, Seg2, SegKind};
        let mut b = RecipeBuilder::new();
        let policy = b.curve_policy("spec.transition@1");
        // A rect whose top edge is policy-defined, realized as a shallow arc.
        let outer = Loop2::new(vec![
            Seg2::line((2.0, 0.0)),
            Seg2::line((2.0, 1.0)),
            Seg2::policy((0.0, 1.0), policy, SegKind::Arc { bulge: -0.1 }),
            Seg2::line((0.0, 0.0)),
        ])
        .expect("valid loop");
        let p = b.add_profile(Profile2::simple(outer).expect("valid profile"));
        let n = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let recipe = b.finish(n).expect("valid recipe");
        assert_eq!(recipe.policy(PolicyId(0)), Some("spec.transition@1"));

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert!(result.bodies[0].body.mesh.validate_deep().is_empty());
        assert_eq!(
            result.report.fidelity_of(n),
            Some(Fidelity::PolicyDefined(policy)),
            "policy curves must downgrade fidelity from Exact"
        );
        assert_eq!(result.report.policy_curves, vec![(n, policy)]);
    }

    #[test]
    fn declared_issues_report_conflicted() {
        let mut b = RecipeBuilder::new();
        let p = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
        let issue = b.source_ref("spec.issue.nonclosing-profile");
        let n = b
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile: p,
                    placement: Placement3::IDENTITY,
                    height: 1.0,
                    caps: CapMode::Both,
                })
                .with_issue(issue),
            )
            .expect("valid");
        let recipe = b.finish(n).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(
            result.report.fidelity_of(n),
            Some(Fidelity::Conflicted(issue)),
            "declared spec issues must report Conflicted, and still build"
        );
        assert_eq!(
            result.bodies.len(),
            1,
            "conflicted nodes still emit geometry"
        );
    }

    #[test]
    fn unregistered_policies_are_rejected_at_finish() {
        use crate::profile::{Loop2, Profile2, Seg2, SegKind};
        let mut b = RecipeBuilder::new();
        let outer = Loop2::new(vec![
            Seg2::line((1.0, 0.0)),
            Seg2::policy((1.0, 1.0), PolicyId(7), SegKind::Line),
            Seg2::line((0.0, 1.0)),
            Seg2::line((0.0, 0.0)),
        ])
        .expect("valid loop");
        let p = b.add_profile(Profile2::simple(outer).expect("valid profile"));
        let n = b
            .add_node(NodeKind::Extrude {
                profile: p,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        assert!(matches!(
            b.finish(n),
            Err(crate::ir::RecipeError::UnknownPolicy { policy: 7 })
        ));
    }

    #[test]
    fn grid_surface_evaluates_exact_under_transform() {
        let mut b = RecipeBuilder::new();
        let points: Vec<[f64; 3]> = (0..3)
            .flat_map(|r| (0..4).map(move |c| [f64::from(c), f64::from(r), 0.0]))
            .collect();
        let grid = b
            .add_node(NodeKind::GridSurface {
                points,
                rows: 3,
                cols: 4,
                close_u: false,
                close_w: false,
                thickness: Some(0.5),
                placement: Placement3::translate(0.0, 0.0, 1.0),
            })
            .expect("valid");
        let moved = b
            .add_node(NodeKind::Transform {
                child: grid,
                xf: Placement3::rotate_z_then_translate(0.7, 10.0, -2.0, 3.0),
            })
            .expect("valid");
        let recipe = b.finish(moved).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 1);
        assert_eq!(result.report.fidelity_of(grid), Some(Fidelity::Exact));
        let mesh = &result.bodies[0].body.mesh;
        let errors = mesh.validate_deep();
        assert!(errors.is_empty(), "{errors:?}");
        // Rigid motion preserves the slab volume: 3 * 2 * 0.5.
        let mut vol = 0.0;
        for face in mesh.faces() {
            let verts: Vec<[f64; 3]> = mesh
                .face_loop(face)
                .filter_map(|he| mesh.to_vertex(he))
                .filter_map(|v| mesh.vertex_position(v))
                .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
                .collect();
            for i in 1..verts.len().saturating_sub(1) {
                let (a, b, c) = (verts[0], verts[i], verts[i + 1]);
                vol += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        vol /= 6.0;
        assert!((vol - 3.0).abs() < 1e-4, "grid volume {vol}");
    }
}

#[cfg(test)]
mod nary_intersection_regression {
    use alloc::vec;
    use alloc::vec::Vec;

    use exedra_mesh::DeletePolicy;
    use exedra_mesh::op::{add_face, add_vertex, delete_faces};
    use exedra_primitives::{BoxParams, box_primitive};

    use super::*;
    use crate::ir::{
        CapMode, CsgOp, Node, NodeKind, Placement3, Plane3, PrimitiveSpec, RecipeBuilder,
    };
    use crate::tessellate::EvalPolicy;

    fn add_box(builder: &mut RecipeBuilder, min: [f64; 3], max: [f64; 3]) -> NodeId {
        builder
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box {
                    size: core::array::from_fn(|axis| max[axis] - min[axis]),
                },
                placement: Placement3::translate(min[0], min[1], min[2]),
            })
            .expect("valid box")
    }

    fn box_csg(op: CsgOp, boxes: &[([f64; 3], [f64; 3])]) -> (Recipe, NodeId) {
        let mut builder = RecipeBuilder::new();
        let operands = boxes
            .iter()
            .map(|&(min, max)| add_box(&mut builder, min, max))
            .collect();
        let root = builder
            .add_node(NodeKind::Csg { op, operands })
            .expect("valid CSG");
        (builder.finish(root).expect("valid recipe"), root)
    }

    #[test]
    fn operand_refusal_retains_the_boolean_fold() {
        let mut builder = RecipeBuilder::new();
        let solid = add_box(&mut builder, [0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let import = builder
            .add_import(self_intersecting_cubes())
            .expect("valid import");
        let import = builder
            .add_node(NodeKind::MeshImport {
                import,
                placement: Placement3::translate(0.5, 0.5, 0.0),
            })
            .expect("import node");
        let root = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Union,
                operands: vec![solid, import],
            })
            .expect("valid CSG");
        let recipe = builder.finish(root).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("bounded CSG refusal");
        assert!(result.bodies.is_empty());
        let [failure] = result.report.csg_failures.as_slice() else {
            panic!(
                "expected one typed CSG failure: {:?}",
                result.report.csg_failures
            );
        };
        assert_eq!(failure.node, root);
        assert_eq!(failure.stage, CsgFailureStage::Operation);
        assert_eq!(failure.operation, BooleanOp::Union);
        assert_eq!(failure.left_operands, [0]);
        assert_eq!(failure.right_operands, [1]);
        assert_eq!(failure.source_operand, None);
        assert!(matches!(
            failure.error,
            BooleanError::InvalidOperand {
                side: MeshSide::B,
                issue: exedra_mesh_ops::boolean::BooleanOperandIssue::SelfIntersection { .. }
            }
        ));
    }

    /// Two interpenetrating unit cubes stored as one closed mesh. The import is
    /// valid topology, but every Boolean refuses it as a self-intersecting operand.
    fn self_intersecting_cubes() -> Mesh {
        let mut builder = exedra_mesh::MeshBuilder::new();
        for (base, offset) in [(0_u32, 0.0_f32), (8, 0.5)] {
            for z in [0.0, 1.0] {
                for [x, y] in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]] {
                    builder.push_vertex([x + offset, y + offset, z + offset]);
                }
            }
            for face in [
                [0, 3, 2, 1],
                [4, 5, 6, 7],
                [0, 1, 5, 4],
                [1, 2, 6, 5],
                [2, 3, 7, 6],
                [3, 0, 4, 7],
            ] {
                builder
                    .add_face(&face.map(|index| index + base))
                    .expect("cube face");
            }
        }
        builder.build().expect("two closed shells").mesh
    }

    fn add_pairwise_only_prisms(builder: &mut RecipeBuilder) -> [NodeId; 3] {
        use crate::profile::{Loop2, Profile2, Seg2};

        let rectangle_a = add_box(builder, [0.0, -3.0, 0.0], [3.0, 3.0, 2.0]);
        let rectangle_b = add_box(builder, [-3.0, 0.0, -1.0], [3.0, 3.0, 1.0]);
        let triangle = builder.add_profile(
            Profile2::simple(
                Loop2::new(vec![
                    Seg2::line((2.0, -3.0)),
                    Seg2::line((-3.0, 2.0)),
                    Seg2::line((-3.0, -3.0)),
                ])
                .expect("triangle loop"),
            )
            .expect("triangle profile"),
        );
        let triangle = builder
            .add_node(NodeKind::Extrude {
                profile: triangle,
                placement: Placement3::translate(0.0, 0.0, 0.25),
                height: 1.25,
                caps: CapMode::Both,
            })
            .expect("triangle prism");
        [rectangle_a, rectangle_b, triangle]
    }

    fn pairwise_only_prism_csg(operands: &[usize]) -> (Recipe, NodeId) {
        let mut builder = RecipeBuilder::new();
        let nodes = add_pairwise_only_prisms(&mut builder);
        let operands = operands.iter().map(|&index| nodes[index]).collect();
        let root = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Intersection,
                operands,
            })
            .expect("valid intersection");
        (builder.finish(root).expect("valid recipe"), root)
    }

    fn mesh_volume(mesh: &Mesh) -> f64 {
        let mut volume = 0.0;
        for face in mesh.faces() {
            let points: Vec<[f64; 3]> = mesh
                .face_loop(face)
                .filter_map(|half_edge| mesh.to_vertex(half_edge))
                .filter_map(|vertex| mesh.vertex_position(vertex))
                .map(|point| point.map(f64::from))
                .collect();
            for index in 1..points.len().saturating_sub(1) {
                let (a, b, c) = (points[0], points[index], points[index + 1]);
                volume += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        volume / 6.0
    }

    fn assert_bounds(actual: Aabb3, min: [f64; 3], max: [f64; 3]) {
        for axis in 0..3 {
            assert!(
                (actual.min[axis] - min[axis]).abs() < 1.0e-6,
                "min axis {axis}: {actual:?}"
            );
            assert!(
                (actual.max[axis] - max[axis]).abs() < 1.0e-6,
                "max axis {axis}: {actual:?}"
            );
        }
    }

    #[test]
    fn nested_three_way_intersection_is_the_common_volume() {
        let boxes = [
            ([0.0; 3], [10.0; 3]),
            ([1.0; 3], [5.0; 3]),
            ([2.0; 3], [3.0; 3]),
        ];
        let (recipe, root) = box_csg(CsgOp::Intersection, &boxes);
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("intersection evaluates");

        assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
        assert!(result.report.clean_at(Severity::Warning));
        let [body] = result.bodies.as_slice() else {
            panic!("intersection must produce one body");
        };
        let bounds = mesh_bounds(&body.body.mesh);
        assert_bounds(bounds, [2.0; 3], [3.0; 3]);
        assert!((mesh_volume(&body.body.mesh) - 1.0).abs() < 1.0e-6);
    }

    #[test]
    fn non_nested_intersection_lies_in_every_operand_and_keeps_provenance() {
        let boxes = [
            ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
            ([0.5, 0.5, 0.5], [2.5, 2.5, 2.5]),
            ([-1.0, -1.0, 1.0], [3.0, 3.0, 3.0]),
        ];
        let (recipe, root) = box_csg(CsgOp::Intersection, &boxes);
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("intersection evaluates");
        let [body] = result.bodies.as_slice() else {
            panic!(
                "intersection must produce one body: {:?}",
                result.report.diagnostics
            );
        };
        assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
        assert!(result.report.clean_at(Severity::Warning));
        assert_bounds(
            mesh_bounds(&body.body.mesh),
            [0.5, 0.5, 1.0],
            [2.0, 2.0, 2.0],
        );
        assert!((mesh_volume(&body.body.mesh) - 2.25).abs() < 1.0e-6);
        for vertex in body.body.mesh.vertices() {
            let point = body.body.mesh.vertex_position(vertex).expect("vertex");
            for &(min, max) in &boxes {
                assert!(
                    (0..3).all(|axis| {
                        f64::from(point[axis]) >= min[axis] - 1.0e-6
                            && f64::from(point[axis]) <= max[axis] + 1.0e-6
                    }),
                    "vertex {point:?} escaped operand {min:?}..{max:?}"
                );
            }
        }
        for operand in 0..3 {
            assert!(
                body.body.source_map.face_features().iter().any(|feature| {
                    matches!(
                        feature,
                        Feature::BooleanFace { operand: found }
                            if *found == operand
                    )
                }),
                "operand {operand} must retain at least one boundary face"
            );
        }
    }

    #[test]
    fn intersection_permutations_preserve_bounds_and_volume() {
        let boxes = [
            ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
            ([0.5, 0.5, 0.5], [2.5, 2.5, 2.5]),
            ([-1.0, -1.0, 1.0], [3.0, 3.0, 3.0]),
        ];
        for permutation in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            let ordered = permutation.map(|index| boxes[index]);
            let (recipe, root) = box_csg(CsgOp::Intersection, &ordered);
            let result = evaluate(&recipe, &EvalPolicy::default()).expect("intersection evaluates");
            let [body] = result.bodies.as_slice() else {
                panic!(
                    "permutation {permutation:?} must produce one body: {:?}",
                    result.report.diagnostics
                );
            };
            assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
            assert_bounds(
                mesh_bounds(&body.body.mesh),
                [0.5, 0.5, 1.0],
                [2.0, 2.0, 2.0],
            );
            assert!(
                (mesh_volume(&body.body.mesh) - 2.25).abs() < 1.0e-6,
                "permutation {permutation:?}"
            );
        }
    }

    #[test]
    fn pairwise_overlap_without_common_volume_is_exact_empty_geometry() {
        // A occupies x >= 0, B occupies y >= 0, and triangle C occupies
        // x + y <= -1. Every pair shares positive area, but all three cannot.
        let inside_a = |p: [f64; 3]| {
            (0.0..3.0).contains(&p[0]) && (-3.0..3.0).contains(&p[1]) && (0.0..2.0).contains(&p[2])
        };
        let inside_b = |p: [f64; 3]| {
            (-3.0..3.0).contains(&p[0]) && (0.0..3.0).contains(&p[1]) && (-1.0..1.0).contains(&p[2])
        };
        let inside_c = |p: [f64; 3]| {
            p[0] > -3.0 && p[1] > -3.0 && p[0] + p[1] < -1.0 && (0.25..1.5).contains(&p[2])
        };
        let witnesses = [[1.0, 1.0, 0.5], [-2.0, 0.5, 0.5], [0.5, -2.0, 0.5]];
        assert!(inside_a(witnesses[0]) && inside_b(witnesses[0]));
        assert!(inside_b(witnesses[1]) && inside_c(witnesses[1]));
        assert!(inside_c(witnesses[2]) && inside_a(witnesses[2]));

        let (recipe, root) = pairwise_only_prism_csg(&[0, 1, 2]);
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("triple evaluates");
        assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
        assert!(result.report.clean_at(Severity::Warning));
        let [body] = result.bodies.as_slice() else {
            panic!("an exact empty result remains an explicit empty body");
        };
        assert_eq!(body.body.mesh.faces().count(), 0);
        assert_eq!(body.body.mesh.vertices().count(), 0);
        assert_eq!(body.body.source_map.face_count(), 0);
        assert_eq!(result.report.counters.bodies, 1);
        assert_eq!(result.report.counters.envelope_only, 0);
    }

    #[test]
    fn exact_empty_intersection_remains_empty_when_nested() {
        let mut builder = RecipeBuilder::new();
        let operands = add_pairwise_only_prisms(&mut builder);
        let empty = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Intersection,
                operands: operands.to_vec(),
            })
            .expect("inner intersection");
        let enclosing = add_box(&mut builder, [-10.0; 3], [10.0; 3]);
        let root = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Intersection,
                operands: vec![empty, enclosing],
            })
            .expect("outer intersection");
        let recipe = builder.finish(root).expect("valid recipe");
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("nested empty evaluates");

        assert_eq!(result.report.fidelity_of(empty), Some(Fidelity::Exact));
        assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
        assert!(result.report.clean_at(Severity::Warning));
        let [body] = result.bodies.as_slice() else {
            panic!("nested exact empty stays represented as one empty body");
        };
        assert_eq!(body.node, root);
        assert_eq!(body.body.mesh.faces().count(), 0);
    }

    #[test]
    fn csg_withholds_results_built_from_incomplete_operands() {
        // `Difference(A, Group(B, refused))`: the group still emits B, so
        // without a completeness verdict the Boolean would quietly become
        // `A - B` and report it exact.
        let build = |with_refused: bool| {
            let mut builder = RecipeBuilder::new();
            let a = add_box(&mut builder, [0.0; 3], [4.0; 3]);
            let b = add_box(&mut builder, [1.0; 3], [2.0; 3]);
            let mut children = vec![b];
            if with_refused {
                // Stretching an open planar face is a deterministic typed
                // refusal that emits no geometry.
                let sheet =
                    builder.add_profile(crate::builders::rect_from_corner(1.0, 1.0).expect("rect"));
                let face = builder
                    .add_node(NodeKind::PlanarFace {
                        profile: sheet,
                        placement: Placement3::translate(1.0, 1.0, 3.0),
                    })
                    .expect("valid face");
                let refused = builder
                    .add_node(NodeKind::Stretch {
                        child: face,
                        plane: Plane3 {
                            normal: [1.0, 0.0, 0.0],
                            distance: 1.5,
                        },
                        length: 1.0,
                    })
                    .expect("stretch passes IR validation");
                children.push(refused);
            }
            let group = builder
                .add_node(NodeKind::Group { children })
                .expect("valid group");
            let root = builder
                .add_node(NodeKind::Csg {
                    op: CsgOp::Difference,
                    operands: vec![a, group],
                })
                .expect("valid difference");
            (builder.finish(root).expect("valid recipe"), root)
        };

        let (complete, root) = build(false);
        let result = evaluate(&complete, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
        assert!((mesh_volume(&result.bodies[0].body.mesh) - 63.0).abs() < 1e-9);

        let (partial, root) = build(true);
        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&partial, &EvalPolicy::default(), &mut cache)
            .expect("refusals are reported, not raised");
        assert_eq!(cold.report.fidelity_of(root), Some(Fidelity::EnvelopeOnly));
        assert!(cold.bodies.is_empty(), "no partial solid is emitted");
        assert_eq!(
            cold.report.counters.envelope_only, 2,
            "the refused stretch and the withheld difference"
        );
        let codes: Vec<&str> = cold.report.diagnostics.iter().map(|d| d.code).collect();
        assert!(codes.iter().any(|code| code.starts_with("eval.stretch.")));
        assert!(codes.contains(&"eval.csg.incomplete_operand"));
        assert!(codes.contains(&"eval.csg.unsupported"));
        assert_eq!(
            codes
                .iter()
                .filter(|code| code.starts_with("eval.stretch."))
                .count(),
            1,
            "the fallback does not re-walk operands and duplicate diagnostics"
        );
        let envelope = cold
            .report
            .envelopes
            .iter()
            .find(|(node, _)| *node == root)
            .map(|(_, bounds)| *bounds)
            .expect("envelope-only nodes record their bounds");
        assert_bounds(envelope, [0.0; 3], [4.0; 3]);

        // Warm: the operand bodies replay from the cache, the withheld
        // result is never looked up, and the verdict is unchanged.
        let warm = evaluate_with_cache(&partial, &EvalPolicy::default(), &mut cache)
            .expect("refusals are reported, not raised");
        assert_eq!(warm.report.fidelity_of(root), Some(Fidelity::EnvelopeOnly));
        assert_eq!(
            warm.report.counters.cache_hits, 3,
            "both boxes and the refused stretch's planar face replay"
        );
        assert_eq!(
            warm.report.counters.cache_misses, 1,
            "refusals are not cached: the stretch is retried and misses again"
        );
        assert_eq!(warm.report.diagnostics, cold.report.diagnostics);
    }

    #[test]
    fn declared_issues_report_conflicted_on_every_body_path() {
        // `with_issue` promises a conflicted classification. Imports, CSG
        // results, and instances must honor it exactly like profile bodies.
        let mut builder = RecipeBuilder::new();
        let issue = builder.source_ref("spec.issue.contradiction");
        let import = builder
            .add_import(box_primitive(&BoxParams::default()).mesh)
            .expect("deep-valid import");
        let imported = builder
            .add_node(
                Node::new(NodeKind::MeshImport {
                    import,
                    placement: Placement3::IDENTITY,
                })
                .with_issue(issue),
            )
            .expect("valid import node");
        let other = add_box(&mut builder, [0.5; 3], [2.0; 3]);
        let csg = builder
            .add_node(
                Node::new(NodeKind::Csg {
                    op: CsgOp::Union,
                    operands: vec![imported, other],
                })
                .with_issue(issue),
            )
            .expect("valid union");
        let instance = builder
            .add_node(
                Node::new(NodeKind::Instance {
                    of: csg,
                    placement: Placement3::translate(5.0, 0.0, 0.0),
                })
                .with_issue(issue),
            )
            .expect("valid instance");
        let root = builder
            .add_node(NodeKind::Group {
                children: vec![imported, instance],
            })
            .expect("valid group");
        let recipe = builder.finish(root).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 2);
        for node in [imported, csg, instance] {
            assert_eq!(
                result.report.fidelity_of(node),
                Some(Fidelity::Conflicted(issue)),
                "node {node:?}"
            );
        }
    }

    /// A prism over a U-shaped cap, imported with each cap as one concave
    /// octagon. Area 7, height 2, volume 14. A fan from the first cap
    /// vertex covers 11 units of absolute area with inverted triangles.
    fn u_prism_import() -> Mesh {
        let cap = [
            [0.0, 0.0],
            [3.0, 0.0],
            [3.0, 3.0],
            [2.0, 3.0],
            [2.0, 1.0],
            [1.0, 1.0],
            [1.0, 3.0],
            [0.0, 3.0],
        ];
        let mut positions = Vec::new();
        for z in [0.0, 2.0] {
            for [x, y] in cap {
                positions.push([x, y, z]);
            }
        }
        let bottom: Vec<u32> = (0..8).rev().collect();
        let top: Vec<u32> = (8..16).collect();
        let mut loops: Vec<Vec<u32>> = vec![bottom, top];
        for i in 0..8_u32 {
            let j = (i + 1) % 8;
            loops.push(vec![i, j, j + 8, i + 8]);
        }
        let loops: Vec<&[u32]> = loops.iter().map(Vec::as_slice).collect();
        Mesh::from_polygons(&positions, &loops).expect("U prism is valid")
    }

    #[test]
    fn csg_over_concave_faces_uses_robust_triangulation() {
        // A U-shaped cap needs a true triangulation. Cuts through one arm
        // and across both arms must preserve the notch rather than use an
        // overlapping fan cover.
        let evaluate_difference = |mesh: Mesh, cutter: ([f64; 3], [f64; 3])| {
            let mut builder = RecipeBuilder::new();
            let import = builder.add_import(mesh).expect("deep-valid import");
            let prism = builder
                .add_node(NodeKind::MeshImport {
                    import,
                    placement: Placement3::IDENTITY,
                })
                .expect("valid import node");
            let cutter = add_box(&mut builder, cutter.0, cutter.1);
            let root = builder
                .add_node(NodeKind::Csg {
                    op: CsgOp::Difference,
                    operands: vec![prism, cutter],
                })
                .expect("valid difference");
            let recipe = builder.finish(root).expect("valid recipe");
            let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
            let volume = match result.report.fidelity_of(root) {
                Some(Fidelity::Exact) => {
                    let mesh = &result.bodies[0].body.mesh;
                    assert!(mesh.validate_deep().is_empty());
                    Some(mesh_volume(mesh))
                }
                Some(Fidelity::EnvelopeOnly) => {
                    assert!(result.bodies.is_empty());
                    assert!(
                        result
                            .report
                            .diagnostics
                            .iter()
                            .any(|d| d.code == "eval.csg.unsupported")
                    );
                    None
                }
                other => panic!("unexpected fidelity {other:?}"),
            };
            (volume, result.report)
        };
        // Through the left arm only: removes 0.5 x 2.5 x 2.
        let arm = ([0.25, 0.25, -1.0], [0.75, 2.75, 3.0]);
        // Across both arms and the empty notch between them: removes
        // 1 x 1 x 2 from each arm and nothing from the notch, where the fan
        // cover of the caps places overlapping and inverted triangles.
        let across = ([-1.0, 1.5, -1.0], [4.0, 2.5, 3.0]);

        let concave = u_prism_import();
        assert!((mesh_volume(&concave) - 14.0).abs() < 1e-9);
        assert_eq!(
            fan_unsafe_faces(&concave, FaceTriangulation::Fan),
            2,
            "both caps"
        );
        for (cutter, expected) in [(arm, 11.5), (across, 10.0)] {
            let (volume, report) = evaluate_difference(u_prism_import(), cutter);
            let volume = volume.expect("concave input is exact");
            assert!((volume - expected).abs() < 1e-6, "{volume} != {expected}");
            assert_eq!(report.counters.csg_fan_unsafe_faces, 0);
            assert!(report.clean_at(Severity::Note), "{:?}", report.diagnostics);
        }

        let source = u_prism_import();
        let mut triangles = Vec::new();
        for face in source.faces() {
            for corners in source.face_triangles(face, FaceTriangulation::Robust) {
                triangles.push(corners.map(|corner| {
                    source
                        .to_vertex(corner)
                        .expect("corner has a vertex")
                        .index()
                }));
            }
        }
        let positions: Vec<[f32; 3]> = source
            .vertices()
            .map(|vertex| *source.vertex_position(vertex).expect("live vertex"))
            .collect();
        let loops: Vec<&[u32]> = triangles.iter().map(<[u32; 3]>::as_slice).collect();
        let triangulated = Mesh::from_polygons(&positions, &loops).expect("valid triangles");
        assert_eq!(fan_unsafe_faces(&triangulated, FaceTriangulation::Fan), 0);
        for (cutter, expected) in [(arm, 11.5), (across, 10.0)] {
            let (volume, report) = evaluate_difference(triangulated.clone(), cutter);
            let volume = volume.expect("triangulated input is exact");
            assert!((volume - expected).abs() < 1e-6, "{volume} != {expected}");
            assert_eq!(report.counters.csg_fan_unsafe_faces, 0);
            assert!(report.clean_at(Severity::Note));
        }
    }

    #[test]
    fn fan_cover_check_accepts_convex_and_collinear_faces() {
        // Rectangles, rectangles with a collinear seam vertex (what a split
        // leaves behind), and triangles are valid fan covers; a notched
        // rectangle and a bow-tie are not.
        let quad = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [2.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("quad");
        assert_eq!(fan_unsafe_faces(&quad, FaceTriangulation::Fan), 0);
        let seamed = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [2.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3, 4]],
        )
        .expect("seamed quad");
        assert_eq!(fan_unsafe_faces(&seamed, FaceTriangulation::Fan), 0);
        let notched = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [3.0, 0.0, 0.0],
                [3.0, 1.0, 0.0],
                [2.0, 1.0, 0.0],
                [2.0, 0.5, 0.0],
                [1.0, 0.5, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3, 4, 5, 6, 7]],
        )
        .expect("notched quad");
        assert_eq!(fan_unsafe_faces(&notched, FaceTriangulation::Fan), 1);
        let bow_tie = Mesh::from_polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[&[0, 1, 2, 3]],
        )
        .expect("topologically valid quad");
        assert_eq!(fan_unsafe_faces(&bow_tie, FaceTriangulation::Fan), 1);
    }

    #[test]
    fn boolean_vertex_provenance_follows_incident_faces() {
        // Vertices used to be attributed wholesale to operand 0. A vertex
        // that belongs only to the second box must say so, and a vertex on
        // the cut curve of an overlapping union must not claim either box.
        let (recipe, _) = box_csg(
            CsgOp::Union,
            &[([0.0; 3], [1.0; 3]), ([5.0, 0.0, 0.0], [6.0, 1.0, 1.0])],
        );
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("disjoint union");
        let body = &result.bodies[0].body;
        assert_eq!(body.mesh.vertices().count(), 16);
        for vertex in body.mesh.vertices() {
            let x = body.mesh.vertex_position(vertex).expect("live vertex")[0];
            let expected = u16::from(x >= 5.0);
            assert_eq!(
                body.source_map.vertex_feature(vertex),
                Some(Feature::BooleanFace { operand: expected }),
                "vertex at x = {x}"
            );
        }

        let (recipe, _) = box_csg(CsgOp::Union, &[([0.0; 3], [2.0; 3]), ([1.0; 3], [3.0; 3])]);
        let result = evaluate(&recipe, &EvalPolicy::default()).expect("overlapping union");
        let body = &result.bodies[0].body;
        let mut seams = 0;
        for vertex in body.mesh.vertices() {
            let mut owners: Vec<u16> = body
                .mesh
                .vertex_star(vertex)
                .filter_map(|he| body.mesh.face(he))
                .filter(|face| *face != FaceId::OUTSIDE)
                .map(|face| match body.source_map.face_feature(face) {
                    Some(Feature::BooleanFace { operand }) => operand,
                    other => panic!("boolean faces carry operands: {other:?}"),
                })
                .collect();
            owners.sort_unstable();
            owners.dedup();
            let expected = match owners.as_slice() {
                [operand] => Feature::BooleanFace { operand: *operand },
                _ => {
                    seams += 1;
                    Feature::BooleanSeam
                }
            };
            assert_eq!(body.source_map.vertex_feature(vertex), Some(expected));
        }
        assert!(seams > 0, "an overlapping union has cut-curve vertices");
    }

    #[test]
    fn output_counters_describe_emitted_bodies_only() {
        // Two instances of a CSG definition: the operands are consumed, the
        // definition is evaluated in local space and not emitted, and only
        // the two placed instances are output. Every output counter must
        // agree with the emitted bodies, including source-map bytes on the
        // instance path.
        let mut builder = RecipeBuilder::new();
        let a = add_box(&mut builder, [0.0; 3], [2.0; 3]);
        let b = add_box(&mut builder, [1.0; 3], [3.0; 3]);
        let definition = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Union,
                operands: vec![a, b],
            })
            .expect("valid union");
        let instances: Vec<NodeId> = [5.0, 10.0]
            .into_iter()
            .map(|x| {
                builder
                    .add_node(NodeKind::Instance {
                        of: definition,
                        placement: Placement3::translate(x, 0.0, 0.0),
                    })
                    .expect("valid instance")
            })
            .collect();
        let root = builder
            .add_node(NodeKind::Group {
                children: instances,
            })
            .expect("valid group");
        let recipe = builder.finish(root).expect("valid recipe");

        let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
        assert_eq!(result.bodies.len(), 2);
        let counters = result.report.counters;
        assert_eq!(counters.bodies, 2);
        assert_eq!(counters.tessellations, 3, "two boxes and one union");
        let faces: usize = result
            .bodies
            .iter()
            .map(|placed| placed.body.mesh.faces().count())
            .sum();
        let vertices: usize = result
            .bodies
            .iter()
            .map(|placed| placed.body.mesh.vertices().count())
            .sum();
        let map_bytes: usize = result
            .bodies
            .iter()
            .map(|placed| placed.body.source_map.stats().approx_bytes)
            .sum();
        assert_eq!(counters.faces as usize, faces);
        assert_eq!(counters.vertices as usize, vertices);
        assert_eq!(
            counters.source_map_bytes,
            u64::try_from(map_bytes).expect("byte counts fit u64")
        );
        assert!(map_bytes > 0);
    }

    #[test]
    fn intermediate_provenance_handles_sparse_face_ids() {
        let mut sparse = box_primitive(&BoxParams::default()).mesh;
        let removed = sparse.faces().nth(2).expect("box face");
        let loop_vertices: Vec<_> = sparse
            .face_loop(removed)
            .filter_map(|half_edge| sparse.to_vertex(half_edge))
            .collect();
        {
            let mut session = sparse.edit();
            delete_faces(&mut session, &[removed], DeletePolicy::KeepIsolated)
                .expect("remove face");
            let filler_vertices = [
                add_vertex(&mut session, [10.0, 10.0, 10.0]),
                add_vertex(&mut session, [11.0, 10.0, 10.0]),
                add_vertex(&mut session, [10.0, 11.0, 10.0]),
            ];
            let filler =
                add_face(&mut session, &filler_vertices).expect("occupy removed face slot");
            add_face(&mut session, &loop_vertices).expect("restore face");
            delete_faces(&mut session, &[filler], DeletePolicy::CleanupIsolated)
                .expect("remove filler");
            #[expect(
                unused_must_use,
                reason = "the sparse-ID setup needs the edit, not its unit sink output"
            )]
            {
                session.finish();
            }
        }
        assert!(sparse.faces().any(|face| face.index() >= 6));
        assert!(sparse.validate_deep().is_empty());

        let enclosing = box_primitive(&BoxParams {
            size: [3.0; 3],
            ..BoxParams::default()
        })
        .mesh;
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::default();
        let output = CsgMesh::operand(sparse, 7)
            .combine(
                CsgMesh::operand(enclosing, 8),
                BooleanOp::Intersection,
                &mut scratch,
                &mut diagnostics,
            )
            .expect("contained sparse mesh intersects");
        assert_eq!(output.mesh.faces().count(), 6);
        assert!(output.face_operands.values().all(|&operand| operand == 7));
    }

    #[test]
    fn four_way_binary_union_and_multi_subtrahend_semantics_stay_distinct() {
        let nested = [
            ([0.0; 3], [10.0; 3]),
            ([1.0; 3], [7.0; 3]),
            ([2.0; 3], [5.0; 3]),
            ([3.0; 3], [4.0; 3]),
        ];
        for operands in [&nested[..2], &nested[..]] {
            let (recipe, _) = box_csg(CsgOp::Intersection, operands);
            let result = evaluate(&recipe, &EvalPolicy::default()).expect("intersection");
            let mesh = &result.bodies[0].body.mesh;
            let expected_min = if operands.len() == 2 {
                [1.0; 3]
            } else {
                [3.0; 3]
            };
            let expected_max = if operands.len() == 2 {
                [7.0; 3]
            } else {
                [4.0; 3]
            };
            assert_bounds(mesh_bounds(mesh), expected_min, expected_max);
        }

        let (union_recipe, _) = box_csg(CsgOp::Union, &nested[..3]);
        let union = evaluate(&union_recipe, &EvalPolicy::default()).expect("union");
        assert_bounds(mesh_bounds(&union.bodies[0].body.mesh), [0.0; 3], [10.0; 3]);
        assert!((mesh_volume(&union.bodies[0].body.mesh) - 1000.0).abs() < 1.0e-6);

        let difference_boxes = [
            ([0.0; 3], [4.0; 3]),
            ([0.5, 0.5, -1.0], [1.5, 1.5, 5.0]),
            ([2.5, 2.5, -1.0], [3.5, 3.5, 5.0]),
        ];
        let (difference_recipe, root) = box_csg(CsgOp::Difference, &difference_boxes);
        let difference = evaluate(&difference_recipe, &EvalPolicy::default()).expect("difference");
        assert_eq!(difference.report.fidelity_of(root), Some(Fidelity::Exact));
        assert!((mesh_volume(&difference.bodies[0].body.mesh) - 56.0).abs() < 1.0e-6);
    }

    #[test]
    fn nary_intersection_cache_replays_geometry_fidelity_and_empty_results() {
        let boxes = [
            ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
            ([0.5, 0.5, 0.5], [2.5, 2.5, 2.5]),
            ([-1.0, -1.0, 1.0], [3.0, 3.0, 3.0]),
        ];
        let (recipe, root) = box_csg(CsgOp::Intersection, &boxes);
        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&recipe, &EvalPolicy::default(), &mut cache)
            .expect("cold evaluation");
        let warm = evaluate_with_cache(&recipe, &EvalPolicy::default(), &mut cache)
            .expect("warm evaluation");
        assert_eq!(cold.report.fidelity_of(root), Some(Fidelity::Exact));
        assert_eq!(warm.report.fidelity_of(root), Some(Fidelity::Exact));
        assert_eq!(cold.report.counters.cache_misses, 4);
        assert_eq!(warm.report.counters.cache_hits, 4);
        assert_eq!(
            mesh_bounds(&cold.bodies[0].body.mesh),
            mesh_bounds(&warm.bodies[0].body.mesh)
        );
        assert_eq!(
            mesh_volume(&cold.bodies[0].body.mesh).to_bits(),
            mesh_volume(&warm.bodies[0].body.mesh).to_bits()
        );
        assert_eq!(
            cold.bodies[0].body.source_map.face_features(),
            warm.bodies[0].body.source_map.face_features()
        );

        let (empty_recipe, empty_root) = pairwise_only_prism_csg(&[0, 1, 2]);
        let mut empty_cache = EvalCache::new();
        let _ = evaluate_with_cache(&empty_recipe, &EvalPolicy::default(), &mut empty_cache)
            .expect("cold empty evaluation");
        let empty_warm =
            evaluate_with_cache(&empty_recipe, &EvalPolicy::default(), &mut empty_cache)
                .expect("warm empty evaluation");
        assert_eq!(
            empty_warm.report.fidelity_of(empty_root),
            Some(Fidelity::Exact)
        );
        assert_eq!(empty_warm.report.counters.cache_hits, 4);
        assert_eq!(empty_warm.bodies[0].body.mesh.faces().count(), 0);
    }
}

#[cfg(test)]
mod multi_cutter_regression {
    use alloc::format;
    use alloc::vec;
    use alloc::vec::Vec;

    use super::*;
    use crate::builders;
    use crate::ir::{CapMode, CsgOp, NodeKind, Placement3, RecipeBuilder};
    use crate::tessellate::EvalPolicy;

    #[derive(Copy, Clone)]
    struct BoxSpec {
        size: [f64; 3],
        origin: [f64; 3],
    }

    #[derive(Copy, Clone, Debug)]
    enum DifferenceForm {
        Nary,
        Chained,
    }

    fn add_box(builder: &mut RecipeBuilder, size: [f64; 3], origin: [f64; 3]) -> NodeId {
        let profile =
            builder.add_profile(builders::rect_from_corner(size[0], size[1]).expect("valid box"));
        builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::translate(origin[0], origin[1], origin[2]),
                height: size[2],
                caps: CapMode::Both,
            })
            .expect("valid box")
    }

    fn difference_recipe(cutters: &[BoxSpec], form: DifferenceForm, scale: f64) -> Recipe {
        let mut builder = RecipeBuilder::new();
        let base = add_box(
            &mut builder,
            [6.0 * scale, 0.6 * scale, 4.0 * scale],
            [0.0, 0.0, 0.0],
        );
        let cutters: Vec<NodeId> = cutters
            .iter()
            .map(|spec| add_box(&mut builder, spec.size, spec.origin))
            .collect();
        let root = match form {
            DifferenceForm::Nary => {
                let mut operands = Vec::with_capacity(cutters.len() + 1);
                operands.push(base);
                operands.extend(cutters);
                builder
                    .add_node(NodeKind::Csg {
                        op: CsgOp::Difference,
                        operands,
                    })
                    .expect("valid n-ary difference")
            }
            DifferenceForm::Chained => cutters.into_iter().fold(base, |left, right| {
                builder
                    .add_node(NodeKind::Csg {
                        op: CsgOp::Difference,
                        operands: vec![left, right],
                    })
                    .expect("valid chained difference")
            }),
        };
        builder.finish(root).expect("valid recipe")
    }

    /// Computes the exact set-theoretic volume of the axis-aligned fixture by
    /// partitioning at every host/cutter coordinate. This is independent of
    /// both CSG spellings and catches a clean, one-body result with the wrong
    /// retained region.
    fn expected_volume(cutters: &[BoxSpec], scale: f64) -> f64 {
        let host_max = [6.0 * scale, 0.6 * scale, 4.0 * scale];
        let mut coordinates = [
            vec![0.0, host_max[0]],
            vec![0.0, host_max[1]],
            vec![0.0, host_max[2]],
        ];
        for cutter in cutters {
            for axis in 0..3 {
                let min = cutter.origin[axis].clamp(0.0, host_max[axis]);
                let max = (cutter.origin[axis] + cutter.size[axis]).clamp(0.0, host_max[axis]);
                coordinates[axis].extend([min, max]);
            }
        }
        for axis in &mut coordinates {
            axis.sort_by(f64::total_cmp);
            axis.dedup();
        }

        let mut volume = 0.0;
        for x in coordinates[0].windows(2) {
            for y in coordinates[1].windows(2) {
                for z in coordinates[2].windows(2) {
                    let midpoint = [
                        (x[0] + x[1]) * 0.5,
                        (y[0] + y[1]) * 0.5,
                        (z[0] + z[1]) * 0.5,
                    ];
                    let removed = cutters.iter().any(|cutter| {
                        (0..3).all(|axis| {
                            let min = cutter.origin[axis];
                            let max = min + cutter.size[axis];
                            (min..max).contains(&midpoint[axis])
                        })
                    });
                    if !removed {
                        volume += (x[1] - x[0]) * (y[1] - y[0]) * (z[1] - z[0]);
                    }
                }
            }
        }
        volume
    }

    /// Signed volume via the divergence theorem over each planar face fan.
    fn mesh_volume(mesh: &Mesh) -> f64 {
        let mut volume = 0.0;
        for face in mesh.faces() {
            let points: Vec<[f64; 3]> = mesh
                .face_loop(face)
                .filter_map(|half_edge| mesh.to_vertex(half_edge))
                .filter_map(|vertex| mesh.vertex_position(vertex))
                .map(|point| point.map(f64::from))
                .collect();
            for index in 1..points.len().saturating_sub(1) {
                let (a, b, c) = (points[0], points[index], points[index + 1]);
                volume += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        volume / 6.0
    }

    /// Representative unit-scale axis-aligned box cutters remain exact across
    /// two through six cutters, selected operand permutations,
    /// proximity/contact/overlap, and n-ary versus chained CSG spelling.
    #[test]
    fn axis_aligned_multi_cutter_differences_produce_one_body() {
        let well_separated = [
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [0.3, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [1.5, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [2.7, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [3.9, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [5.1, -0.1, 1.5],
            },
        ];
        let six_well_separated = [
            BoxSpec {
                size: [0.4, 0.8, 1.0],
                origin: [0.2, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.4, 0.8, 1.0],
                origin: [1.1, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.4, 0.8, 1.0],
                origin: [2.0, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.4, 0.8, 1.0],
                origin: [2.9, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.4, 0.8, 1.0],
                origin: [3.8, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.4, 0.8, 1.0],
                origin: [4.7, -0.1, 1.5],
            },
        ];
        let flush = [
            BoxSpec {
                size: [1.2, 0.8, 1.4],
                origin: [2.4, -0.1, 1.8],
            },
            BoxSpec {
                size: [1.6, 0.8, 0.2],
                origin: [2.2, -0.1, 1.6],
            },
        ];
        let interpenetrating = [
            BoxSpec {
                size: [1.2, 0.8, 1.4],
                origin: [2.4, -0.1, 1.8],
            },
            BoxSpec {
                size: [1.6, 0.8, 0.4],
                origin: [2.2, -0.1, 1.6],
            },
        ];
        let close_disjoint = [
            BoxSpec {
                size: [1.2, 0.8, 0.5],
                origin: [2.4, -0.1, 0.8],
            },
            BoxSpec {
                size: [1.4, 0.8, 0.5],
                origin: [2.3, -0.1, 1.31],
            },
            BoxSpec {
                size: [1.6, 0.8, 0.5],
                origin: [2.2, -0.1, 1.82],
            },
        ];
        let mut flush_reversed = flush;
        flush_reversed.reverse();
        let mut interpenetrating_reversed = interpenetrating;
        interpenetrating_reversed.reverse();
        let mut close_disjoint_reversed = close_disjoint;
        close_disjoint_reversed.reverse();
        let cases = [
            ("two-well-separated", &well_separated[..2]),
            ("three-well-separated", &well_separated[..3]),
            ("four-well-separated", &well_separated[..4]),
            ("five-well-separated", &well_separated[..]),
            ("six-well-separated", &six_well_separated[..]),
            ("flush", &flush[..]),
            ("flush-reversed", &flush_reversed[..]),
            ("interpenetrating", &interpenetrating[..]),
            ("interpenetrating-reversed", &interpenetrating_reversed[..]),
            ("close-disjoint", &close_disjoint[..]),
            ("close-disjoint-reversed", &close_disjoint_reversed[..]),
        ];

        let mut failures = Vec::new();
        let scale = 1.0;
        for (name, cutters) in cases {
            let expected_volume = expected_volume(cutters, scale);
            for form in [DifferenceForm::Nary, DifferenceForm::Chained] {
                let recipe = difference_recipe(cutters, form, scale);
                let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluates");
                let pipeline_clean = result
                    .report
                    .diagnostics
                    .iter()
                    .all(|diagnostic| diagnostic.code != "eval.csg.pipeline");
                let actual_volume = result
                    .bodies
                    .first()
                    .map_or(f64::NAN, |body| mesh_volume(&body.body.mesh));
                let volume_tolerance = expected_volume.abs() * 1.0e-5 + 1.0e-12;
                if result.bodies.len() != 1
                    || !pipeline_clean
                    || (actual_volume - expected_volume).abs() > volume_tolerance
                {
                    failures.push(format!(
                            "scale={scale} {name}/{form:?}: bodies={}, volume={actual_volume}, expected={expected_volume}, diagnostics={:?}",
                        result.bodies.len(),
                        result.report.diagnostics
                    ));
                }
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// Scale extremes may remain outside the supported boolean envelope, but
    /// they must either produce the exact analytic volume or refuse
    /// explicitly—never panic or return a clean, wrong body.
    #[test]
    fn scale_and_flush_order_stress_is_exact_or_typed() {
        let flush = [
            BoxSpec {
                size: [1.2, 0.8, 1.4],
                origin: [2.4, -0.1, 1.8],
            },
            BoxSpec {
                size: [1.6, 0.8, 0.2],
                origin: [2.2, -0.1, 1.6],
            },
        ];
        let mut flush_reversed = flush;
        flush_reversed.reverse();
        let five = [
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [0.3, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [1.5, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [2.7, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [3.9, -0.1, 1.5],
            },
            BoxSpec {
                size: [0.6, 0.8, 1.0],
                origin: [5.1, -0.1, 1.5],
            },
        ];
        for (name, cutters, scale) in [
            ("milli-flush", &flush[..], 1.0e-3),
            ("milli-flush-reversed", &flush_reversed[..], 1.0e-3),
            ("kilo-five-cutters", &five[..], 1.0e4),
        ] {
            let scaled: Vec<BoxSpec> = cutters
                .iter()
                .map(|cutter| BoxSpec {
                    size: cutter.size.map(|coordinate| coordinate * scale),
                    origin: cutter.origin.map(|coordinate| coordinate * scale),
                })
                .collect();
            let expected_volume = expected_volume(&scaled, scale);
            for form in [DifferenceForm::Nary, DifferenceForm::Chained] {
                let recipe = difference_recipe(&scaled, form, scale);
                let result =
                    evaluate(&recipe, &EvalPolicy::default()).expect("evaluation is total");
                if let [body] = result.bodies.as_slice() {
                    let actual_volume = mesh_volume(&body.body.mesh);
                    let tolerance = expected_volume.abs() * 1.0e-5 + 1.0e-12;
                    assert!(
                        (actual_volume - expected_volume).abs() <= tolerance,
                        "{name}/{form:?}: volume={actual_volume}, expected={expected_volume}"
                    );
                    assert!(
                        result
                            .report
                            .diagnostics
                            .iter()
                            .all(|diagnostic| diagnostic.code != "eval.csg.pipeline"),
                        "{name}/{form:?}: exact geometry carried pipeline diagnostics"
                    );
                } else {
                    assert!(
                        result.bodies.is_empty(),
                        "{name}/{form:?}: partial body set"
                    );
                    assert!(
                        result
                            .report
                            .diagnostics
                            .iter()
                            .any(|diagnostic| diagnostic.code == "eval.csg.unsupported"),
                        "{name}/{form:?}: refusal was not explicit"
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod drill_regression {
    use alloc::vec;

    use super::*;
    use crate::builders;
    use crate::discretize::DiscretizePolicy;
    use crate::ir::{CapMode, CsgOp, NodeKind, Placement3, RecipeBuilder};
    use crate::tessellate::EvalPolicy;

    /// A cylinder drilled through a slab must succeed at every
    /// discretization resolution: cut loops mix exactly-collinear vertices
    /// (wall-triangle diagonals crossing the cap plane), which once left
    /// T-junctions in the re-faced caps and deferred the whole boolean.
    #[test]
    fn drill_succeeds_across_resolutions() {
        for tol in [3.0, 1.0, 0.3, 0.1, 0.03, 0.01] {
            let mut b = RecipeBuilder::new();
            let block = b.add_profile(builders::rect_from_corner(200.0, 100.0).unwrap());
            let drill = b.add_profile(builders::circle(30.0).unwrap());
            let e1 = b
                .add_node(NodeKind::Extrude {
                    profile: block,
                    placement: Placement3::IDENTITY,
                    height: 80.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            let e2 = b
                .add_node(NodeKind::Extrude {
                    profile: drill,
                    placement: Placement3::translate(130.0, 50.0, -20.0),
                    height: 120.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            let csg = b
                .add_node(NodeKind::Csg {
                    op: CsgOp::Difference,
                    operands: vec![e1, e2],
                })
                .unwrap();
            let recipe = b.finish(csg).unwrap();
            let policy = EvalPolicy {
                discretize: DiscretizePolicy {
                    chord_tolerance: tol,
                    ..DiscretizePolicy::default()
                },
                ..EvalPolicy::default()
            };
            let result = evaluate(&recipe, &policy).unwrap();
            assert_eq!(
                result.bodies.len(),
                1,
                "tol={tol}: {:?}",
                result.report.diagnostics
            );
            assert!(
                result.report.diagnostics.is_empty(),
                "tol={tol}: {:?}",
                result.report.diagnostics
            );
            let errors = result.bodies[0].body.mesh.validate_deep();
            assert!(errors.is_empty(), "tol={tol}: {errors:?}");
        }
    }

    /// The drill under rotated placements (exe-lz4w): f32-narrowed rotated
    /// coordinates once drove the stitcher into a non-manifold edge via a
    /// dropped cut-bound patch; the classifier's largest-triangle sampling
    /// fixed it. Guard several non-axis-aligned angles.
    #[test]
    fn rotated_drill_succeeds() {
        for angle in [
            core::f64::consts::FRAC_PI_4,
            core::f64::consts::FRAC_PI_6,
            1.1,
        ] {
            let mut b = RecipeBuilder::new();
            let block = b.add_profile(builders::rect_from_corner(200.0, 100.0).unwrap());
            let drill = b.add_profile(builders::circle(30.0).unwrap());
            let e1 = b
                .add_node(NodeKind::Extrude {
                    profile: block,
                    placement: Placement3::IDENTITY,
                    height: 80.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            let e2 = b
                .add_node(NodeKind::Extrude {
                    profile: drill,
                    placement: Placement3::translate(130.0, 50.0, -20.0),
                    height: 120.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            let csg = b
                .add_node(NodeKind::Csg {
                    op: CsgOp::Difference,
                    operands: vec![e1, e2],
                })
                .unwrap();
            let moved = b
                .add_node(NodeKind::Transform {
                    child: csg,
                    xf: Placement3::rotate_z_then_translate(angle, 50.0, 0.0, 0.0),
                })
                .unwrap();
            let recipe = b.finish(moved).unwrap();
            let result = evaluate(&recipe, &EvalPolicy::default()).unwrap();
            assert_eq!(
                result.bodies.len(),
                1,
                "angle={angle}: {:?}",
                result.report.diagnostics
            );
            assert!(
                result.report.diagnostics.is_empty(),
                "angle={angle}: {:?}",
                result.report.diagnostics
            );
            let errors = result.bodies[0].body.mesh.validate_deep();
            assert!(errors.is_empty(), "angle={angle}: {errors:?}");
        }
    }
}

#[cfg(test)]
mod cache_regression {
    use alloc::vec;
    use alloc::vec::Vec;

    use super::*;
    use crate::builders;
    use crate::cache::EvalCache;
    use crate::discretize::DiscretizePolicy;
    use crate::ir::{CapMode, CsgOp, NodeKind, RecipeBuilder};
    use crate::tessellate::EvalPolicy;

    /// A mixed fixture: extrude, holed extrude, an instanced pair, and a
    /// drilled CSG difference under a transform.
    fn mixed_recipe(drill_radius: f64) -> Recipe {
        let mut b = RecipeBuilder::new();
        let rect = b.add_profile(builders::rect_from_corner(200.0, 100.0).unwrap());
        let ring = b.add_profile(builders::ring(60.0, 30.0).unwrap());
        let drill = b.add_profile(builders::circle(drill_radius).unwrap());
        let slab = b
            .add_node(NodeKind::Extrude {
                profile: rect,
                placement: Placement3::IDENTITY,
                height: 80.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let tube = b
            .add_node(NodeKind::Extrude {
                profile: ring,
                placement: Placement3::translate(400.0, 0.0, 0.0),
                height: 40.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let bit = b
            .add_node(NodeKind::Extrude {
                profile: drill,
                placement: Placement3::translate(130.0, 50.0, -20.0),
                height: 120.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let holed = b
            .add_node(NodeKind::Csg {
                op: CsgOp::Difference,
                operands: vec![slab, bit],
            })
            .unwrap();
        let moved = b
            .add_node(NodeKind::Transform {
                child: holed,
                xf: Placement3::translate(0.0, 300.0, 0.0),
            })
            .unwrap();
        let near = b
            .add_node(NodeKind::Instance {
                of: tube,
                placement: Placement3::translate(0.0, -300.0, 0.0),
            })
            .unwrap();
        let far = b
            .add_node(NodeKind::Instance {
                of: tube,
                placement: Placement3::translate(0.0, -600.0, 0.0),
            })
            .unwrap();
        let root = b
            .add_node(NodeKind::Group {
                children: vec![slab, tube, moved, near, far],
            })
            .unwrap();
        b.finish(root).unwrap()
    }

    fn body_signatures(evaluation: &Evaluation) -> Vec<(NodeId, u64, usize)> {
        evaluation
            .bodies
            .iter()
            .map(|placed| {
                let (tri, _) = placed
                    .body
                    .mesh
                    .to_trimesh(&exedra_mesh::ExtractParams::default());
                (
                    placed.node,
                    exedra_testkit::golden::trimesh_signature(&tri),
                    placed.body.source_map.face_count(),
                )
            })
            .collect()
    }

    fn assert_reports_match_modulo_counters(a: &GeometryReport, b: &GeometryReport) {
        assert_eq!(a.fidelity, b.fidelity, "fidelity entries");
        assert_eq!(a.diagnostics, b.diagnostics, "diagnostics");
        assert_eq!(a.envelopes, b.envelopes, "envelopes");
        assert_eq!(a.policy_curves, b.policy_curves, "policy curves");
        assert_eq!(a.refinements, b.refinements, "refinement outcomes");
        assert_eq!(a.policy, b.policy, "policy");
        assert_eq!(a.schema_version, b.schema_version, "schema version");
        assert_eq!(a.counters.bodies, b.counters.bodies, "bodies counter");
        assert_eq!(a.counters.faces, b.counters.faces, "faces counter");
        assert_eq!(a.counters.vertices, b.counters.vertices, "vertices");
    }

    #[test]
    fn warm_and_cold_evaluations_are_bit_identical() {
        let recipe = mixed_recipe(30.0);
        let policy = EvalPolicy::default();
        let pure = evaluate(&recipe, &policy).unwrap();
        assert_eq!(pure.report.counters.cache_hits, 0);
        assert_eq!(pure.report.counters.cache_misses, 0);

        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&recipe, &policy, &mut cache).unwrap();
        let warm = evaluate_with_cache(&recipe, &policy, &mut cache).unwrap();

        assert_eq!(body_signatures(&pure), body_signatures(&cold), "pure/cold");
        assert_eq!(body_signatures(&cold), body_signatures(&warm), "cold/warm");
        for (a, b) in cold.bodies.iter().zip(&warm.bodies) {
            assert_eq!(a.body.source_map, b.body.source_map, "source maps");
        }
        assert_reports_match_modulo_counters(&pure.report, &cold.report);
        assert_reports_match_modulo_counters(&cold.report, &warm.report);
        // A cold cached run may do LESS work than the pure run: nodes the
        // recipe references twice (the tube is both a group child and an
        // instanced definition) hit their own same-run entry. Every pure
        // tessellation is accounted for as either work or a hit.
        assert_eq!(
            cold.report.counters.tessellations + cold.report.counters.cache_hits,
            pure.report.counters.tessellations,
            "cold work plus same-run reuse covers the pure run's work"
        );
        assert_eq!(
            warm.report.counters.tessellations, 0,
            "unchanged recipe re-tessellates nothing"
        );
        assert_eq!(warm.report.counters.cache_misses, 0);
        assert!(warm.report.counters.cache_hits > 0);
    }

    #[test]
    fn single_node_edit_misses_exactly_that_node() {
        fn many(heights: &[f64]) -> Recipe {
            let mut b = RecipeBuilder::new();
            let mut children = Vec::new();
            for (i, height) in heights.iter().enumerate() {
                let p = b.add_profile(builders::rect_from_corner(100.0, 50.0).unwrap());
                let n = b
                    .add_node(NodeKind::Extrude {
                        profile: p,
                        placement: Placement3::translate(
                            f64::from(u32::try_from(i).unwrap()) * 200.0,
                            0.0,
                            0.0,
                        ),
                        height: *height,
                        caps: CapMode::Both,
                    })
                    .unwrap();
                children.push(n);
            }
            let root = b.add_node(NodeKind::Group { children }).unwrap();
            b.finish(root).unwrap()
        }

        let policy = EvalPolicy::default();
        let mut heights = vec![80.0_f64; 12];
        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&many(&heights), &policy, &mut cache).unwrap();
        assert_eq!(cold.report.counters.tessellations, 12);

        heights[7] = 95.0;
        let edited = many(&heights);
        let warm = evaluate_with_cache(&edited, &policy, &mut cache).unwrap();
        assert_eq!(warm.report.counters.cache_misses, 1, "one edited node");
        assert_eq!(warm.report.counters.cache_hits, 11, "the rest reuse");
        assert_eq!(warm.report.counters.tessellations, 1);

        // The warm result is bit-identical to a fresh evaluation.
        let fresh = evaluate(&edited, &policy).unwrap();
        assert_eq!(body_signatures(&fresh), body_signatures(&warm));
        assert_reports_match_modulo_counters(&fresh.report, &warm.report);
    }

    #[test]
    fn drilled_csg_reuses_the_boolean_result() {
        let recipe = mixed_recipe(30.0);
        let policy = EvalPolicy::default();
        let mut cache = EvalCache::new();
        let _ = evaluate_with_cache(&recipe, &policy, &mut cache).unwrap();
        let warm = evaluate_with_cache(&recipe, &policy, &mut cache).unwrap();
        assert_eq!(
            warm.report.counters.tessellations, 0,
            "the boolean pipeline must not re-run on an unchanged recipe"
        );
        // Editing only the drill radius invalidates the drill body and the
        // CSG node that contains it, nothing else.
        let edited = mixed_recipe(25.0);
        let warm = evaluate_with_cache(&edited, &policy, &mut cache).unwrap();
        assert_eq!(warm.report.counters.cache_misses, 2, "drill bit + csg");
        assert_eq!(warm.report.counters.tessellations, 2);
        let fresh = evaluate(&edited, &policy).unwrap();
        assert_eq!(body_signatures(&fresh), body_signatures(&warm));
    }

    #[test]
    fn policy_changes_reuse_nothing_across_policies() {
        let recipe = mixed_recipe(30.0);
        let coarse = EvalPolicy {
            discretize: DiscretizePolicy {
                chord_tolerance: 1.0,
                ..DiscretizePolicy::default()
            },
            ..EvalPolicy::default()
        };
        // Warm the cache under the default policy, then evaluate coarse:
        // the coarse run must do exactly as much tessellation work as a
        // coarse run on a fresh cache — zero cross-policy reuse (same-run
        // sharing, like the twice-referenced tube, is still allowed).
        let mut shared = EvalCache::new();
        let _ = evaluate_with_cache(&recipe, &EvalPolicy::default(), &mut shared).unwrap();
        let crossed = evaluate_with_cache(&recipe, &coarse, &mut shared).unwrap();
        let mut fresh = EvalCache::new();
        let baseline = evaluate_with_cache(&recipe, &coarse, &mut fresh).unwrap();
        assert_eq!(
            crossed.report.counters.tessellations, baseline.report.counters.tessellations,
            "policy is in the key: nothing from the default run is reusable"
        );
    }

    #[test]
    fn eviction_is_deterministic_and_correct() {
        let policy = EvalPolicy::default();
        let mut cache = EvalCache::with_capacity(2);
        let a = mixed_recipe(30.0);
        let b = mixed_recipe(25.0);
        for _ in 0..3 {
            let ra = evaluate_with_cache(&a, &policy, &mut cache).unwrap();
            let rb = evaluate_with_cache(&b, &policy, &mut cache).unwrap();
            // Outputs stay correct under heavy eviction.
            let fa = evaluate(&a, &policy).unwrap();
            let fb = evaluate(&b, &policy).unwrap();
            assert_eq!(body_signatures(&ra), body_signatures(&fa));
            assert_eq!(body_signatures(&rb), body_signatures(&fb));
        }
        assert!(cache.counters().evictions > 0, "capacity 2 must evict");
        assert!(cache.len() <= 2);
        // Determinism: replaying the same sequence on a fresh cache yields
        // identical counters.
        let mut replay = EvalCache::with_capacity(2);
        for _ in 0..3 {
            let _ = evaluate_with_cache(&a, &policy, &mut replay).unwrap();
            let _ = evaluate_with_cache(&b, &policy, &mut replay).unwrap();
        }
        assert_eq!(cache.counters(), replay.counters());
        assert_eq!(cache.bytes_retained(), replay.bytes_retained());
    }
}
